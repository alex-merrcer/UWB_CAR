from __future__ import annotations

import csv
from dataclasses import dataclass
from math import cos, pi, sin
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from ..controller_twin.config import SimConfig
from ..controller_twin.controller import F103ControllerTwin
from ..protocol.telemetry import TelemetryAck, TelemetryCodec, TelemetryMotion, TelemetryState
from .backend import VirtualF4Backend
from .models import ControllerSnapshot, EncoderObservation, Pose2D, RobotTruthState, SimulationHistory, UwbSolveResult
from .scene import TankScene, UwbAnchorLayout


@dataclass
class DisturbanceState:
    enable_noise: bool = True
    enable_dropout: bool = False
    enable_outlier: bool = False
    left_stall: bool = False
    right_stall: bool = False
    slip_ratio: float = 0.0


class SimulatorEngine:
    def __init__(self, config: Optional[SimConfig] = None, rng_seed: int = 26512):
        self.config = config.clone() if config is not None else SimConfig.default()
        self.rng = np.random.default_rng(rng_seed)
        self.telemetry_codec = TelemetryCodec()
        self.scene = TankScene.default()
        self.backend = VirtualF4Backend(self.config)
        self.controller = F103ControllerTwin(self.config)
        self.disturbance = DisturbanceState(enable_noise=True)
        self.last_uwb_result: Optional[UwbSolveResult] = None
        self.last_state_frame: Optional[TelemetryState] = None
        self.last_motion_frame: Optional[TelemetryMotion] = None
        self.history = SimulationHistory()
        self.refresh_static_components()
        self.reset()

    def refresh_static_components(self) -> None:
        self.scene = TankScene(
            diameter_m=self.config.scene.diameter_m,
            center_x_m=self.config.scene.center_x_m,
            center_y_m=self.config.scene.center_y_m,
            anchors=UwbAnchorLayout.default_cross(self.config.scene.diameter_m),
            origin_xy=(0.0, 0.0),
            start_pose=Pose2D(0.0, 0.0, 90.0),
        )
        self.backend.config = self.config
        self.backend.measurement_model.config = self.config
        self.controller.config = self.config

    def reset(self) -> None:
        self.refresh_static_components()
        self.now_s = 0.0
        self.truth = RobotTruthState(pose=Pose2D(self.scene.start_pose.x_m, self.scene.start_pose.y_m, self.scene.start_pose.yaw_deg))
        self.truth.path_history = [(self.truth.pose.x_m, self.truth.pose.y_m)]
        self.encoder_count_float_left = 0.0
        self.encoder_count_float_right = 0.0
        self.encoder_observation = EncoderObservation(ready=False)
        self.controller.reset()
        self.controller.imu_zero_deg = self.truth.pose.yaw_deg
        self.controller.heading_reference_deg = self.truth.pose.yaw_deg
        self.backend.reset()
        self.history = SimulationHistory()
        self.last_uwb_result = None
        self.last_state_frame = None
        self.last_motion_frame = None

    def _steps_per_meter(self) -> float:
        mech = self.config.mechanical
        return (mech.steps_per_rev * mech.microsteps) / (2.0 * pi * mech.wheel_radius_m)

    def _counts_per_meter(self) -> float:
        return self.config.mechanical.encoder_counts_per_rev / (2.0 * pi * self.config.mechanical.wheel_radius_m)

    def set_target(self, x_m: float, y_m: float) -> bool:
        if not self.scene.contains_point(x_m, y_m):
            return False
        self.controller.set_target(x_m, y_m)
        return True

    def submit_telemetry_command(self, frame: bytes) -> List[bytes]:
        responses: List[bytes] = []
        if len(frame) < 4:
            return responses
        if sum(frame[:-1]) & 0xFF != frame[-1]:
            return responses
        if frame[0] != self.telemetry_codec.RX_HEADER:
            return responses

        command = frame[2]
        payload = frame[3:-1]
        result = 1

        if command == self.telemetry_codec.CMD_PING:
            pass
        elif command == self.telemetry_codec.CMD_STATUS_ONCE:
            pass
        elif command == self.telemetry_codec.CMD_CAL_MODE:
            self.controller.set_calibration_mode(bool(payload[0]))
        elif command == self.telemetry_codec.CMD_ZERO_IMU:
            self.controller.zero_imu()
        elif command == self.telemetry_codec.CMD_RESET_ENCODER:
            self.encoder_count_float_left = 0.0
            self.encoder_count_float_right = 0.0
            self.encoder_observation = EncoderObservation(ready=False)
        elif command == self.telemetry_codec.CMD_MANUAL_DRIVE:
            linear_mps = int.from_bytes(payload[0:2], "big", signed=True) / 1000.0
            angular_rps = int.from_bytes(payload[2:4], "big", signed=True) / 1000.0
            hold_ms = int.from_bytes(payload[4:6], "big", signed=False)
            self.controller.set_manual_override(linear_mps, angular_rps, self.now_s + hold_ms / 1000.0)
        elif command == self.telemetry_codec.CMD_SET_GEOMETRY:
            self.config.mechanical.wheel_radius_m = int.from_bytes(payload[0:2], "big") / 1000.0
            self.config.mechanical.track_width_m = int.from_bytes(payload[2:4], "big") / 1000.0
            self.config.mechanical.encoder_counts_per_rev = int.from_bytes(payload[4:6], "big")
            self.refresh_static_components()
        elif command == self.telemetry_codec.CMD_SET_ENCODER_INV:
            self.config.mechanical.left_encoder_reverse = payload[0] != 0x01
            self.config.mechanical.right_encoder_reverse = payload[1] != 0x01
        elif command == self.telemetry_codec.CMD_SET_WHEEL_PI:
            self.config.wheel.wheel_speed_kp = int.from_bytes(payload[0:2], "big") / 1000.0
            self.config.wheel.wheel_speed_ki = int.from_bytes(payload[2:4], "big") / 1000.0
        else:
            result = 0

        responses.append(self.telemetry_codec.encode_ack(command, result))
        if command == self.telemetry_codec.CMD_STATUS_ONCE and result:
            responses.extend(self._emit_state_frames(force=True))
        return responses

    def _emit_state_frames(self, force: bool = False) -> List[bytes]:
        snapshot = self.controller.get_snapshot()
        if not force and (self.last_state_frame is not None) and (self.now_s - self.last_state_frame.now_ms / 1000.0) < self.config.runtime.telemetry_period_s:
            return []

        safety_mask = 0
        safety_names = ["fault_active", "estop_latched", "uwb_timeout", "uwb_unreliable", "insufficient_anchors", "pose_invalid", "solve_invalid", "motor_stall", "encoder_fault"]
        for bit, name in enumerate(safety_names):
            if snapshot.safety_flags.get(name, False):
                safety_mask |= (1 << bit)

        pose_flags = (1 if snapshot.pose_valid else 0) | (2 if snapshot.yaw_valid else 0)
        target = snapshot.target if snapshot.target is not None else (0.0, 0.0)
        frames = [
            self.telemetry_codec.encode_state(
                now_ms=int(round(self.now_s * 1000.0)),
                nav_state=["INIT", "IDLE", "WAIT_UWB", "ALIGN", "DRIVE", "WAYPOINT_ARRIVED", "MISSION_DONE", "FAULT"].index(snapshot.nav_state if snapshot.nav_state in ["INIT", "IDLE", "WAIT_UWB", "ALIGN", "DRIVE", "WAYPOINT_ARRIVED", "MISSION_DONE", "FAULT"] else "IDLE"),
                calibration_mode=snapshot.calibration_mode,
                route_active=snapshot.route_active,
                route_index=snapshot.route_index,
                route_count=snapshot.route_count,
                valid_mask=snapshot.valid_mask,
                solve_ok=snapshot.solve_ok,
                safety_mask=safety_mask,
                pose_flags=pose_flags,
            ),
            self.telemetry_codec.encode_motion(
                x_m=snapshot.pose_estimate.x_m,
                y_m=snapshot.pose_estimate.y_m,
                yaw_deg=snapshot.pose_estimate.yaw_deg,
                target_x_m=target[0],
                target_y_m=target[1],
                distance_error_m=snapshot.position_error_m,
                heading_error_deg=snapshot.heading_error_deg,
                left_speed_mps=self.encoder_observation.left_speed_mps,
                right_speed_mps=self.encoder_observation.right_speed_mps,
                left_drive_steps_s=snapshot.left_drive_steps_s,
                right_drive_steps_s=snapshot.right_drive_steps_s,
                enabled=abs(snapshot.left_drive_steps_s) > 1e-6 or abs(snapshot.right_drive_steps_s) > 1e-6,
                rotating_only=snapshot.rotating_only,
                left_reverse=snapshot.left_command_steps_s < 0.0,
                right_reverse=snapshot.right_command_steps_s < 0.0,
            ),
        ]

        self.last_state_frame = self.telemetry_codec.decode_frame(frames[0])
        self.last_motion_frame = self.telemetry_codec.decode_frame(frames[1])
        return frames

    def _update_encoder_observation(self, left_mps: float, right_mps: float, dt_s: float) -> None:
        counts_per_meter = self._counts_per_meter()
        steps_per_meter = self._steps_per_meter()
        left_delta_float = left_mps * dt_s * counts_per_meter
        right_delta_float = right_mps * dt_s * counts_per_meter
        self.encoder_count_float_left += left_delta_float
        self.encoder_count_float_right += right_delta_float

        left_delta = int(round(left_delta_float))
        right_delta = int(round(right_delta_float))
        left_count = int(round(self.encoder_count_float_left))
        right_count = int(round(self.encoder_count_float_right))

        if self.config.mechanical.left_encoder_reverse:
            left_delta = -left_delta
        if self.config.mechanical.right_encoder_reverse:
            right_delta = -right_delta

        self.encoder_observation = EncoderObservation(
            left_count=left_count,
            right_count=right_count,
            left_delta=left_delta,
            right_delta=right_delta,
            left_speed_mps=left_mps,
            right_speed_mps=right_mps,
            left_steps_per_s=left_mps * steps_per_meter * (-1.0 if self.config.mechanical.left_encoder_reverse else 1.0),
            right_steps_per_s=right_mps * steps_per_meter * (-1.0 if self.config.mechanical.right_encoder_reverse else 1.0),
            ready=True,
            timestamp_s=self.now_s,
        )

    def _apply_robot_dynamics(self, left_target_mps: float, right_target_mps: float, dt_s: float) -> None:
        steps_per_meter = self._steps_per_meter()
        max_accel_mps2 = self.config.wheel.stepper_accel_steps_s2 / steps_per_meter
        tau_s = max(self.config.runtime.wheel_response_tau_s, 1e-3)

        left_effective = 0.0 if self.disturbance.left_stall else left_target_mps
        right_effective = 0.0 if self.disturbance.right_stall else right_target_mps
        left_delta = (left_effective - self.truth.left_velocity_mps) * min(dt_s / tau_s, 1.0)
        right_delta = (right_effective - self.truth.right_velocity_mps) * min(dt_s / tau_s, 1.0)

        left_delta = max(min(left_delta, max_accel_mps2 * dt_s), -max_accel_mps2 * dt_s)
        right_delta = max(min(right_delta, max_accel_mps2 * dt_s), -max_accel_mps2 * dt_s)

        self.truth.left_velocity_mps += left_delta
        self.truth.right_velocity_mps += right_delta

        v_mps = 0.5 * (self.truth.left_velocity_mps + self.truth.right_velocity_mps)
        omega_rps = (self.truth.right_velocity_mps - self.truth.left_velocity_mps) / max(self.config.mechanical.track_width_m, 1e-6)
        yaw_rad = self.truth.pose.yaw_deg * pi / 180.0
        slip_scale = max(0.0, 1.0 - self.disturbance.slip_ratio)
        self.truth.pose.x_m += v_mps * cos(yaw_rad) * dt_s * slip_scale
        self.truth.pose.y_m += v_mps * sin(yaw_rad) * dt_s * slip_scale
        self.truth.pose.yaw_deg = (self.truth.pose.yaw_deg + omega_rps * dt_s * 180.0 / pi) % 360.0
        self.truth.pose = self.scene.project_pose_inside(self.truth.pose)
        self.truth.path_history.append((self.truth.pose.x_m, self.truth.pose.y_m))

        if len(self.truth.path_history) > int(self.config.runtime.render_history_s / max(dt_s, 1e-6)):
            self.truth.path_history.pop(0)

        self._update_encoder_observation(self.truth.left_velocity_mps, self.truth.right_velocity_mps, dt_s)

    def step(self, dt_s: Optional[float] = None) -> Tuple[ControllerSnapshot, List[bytes]]:
        dt_s = self.config.runtime.step_dt_s if dt_s is None else dt_s
        self.now_s += dt_s

        frames, self.last_uwb_result = self.backend.update(
            now_s=self.now_s,
            true_xy=(self.truth.pose.x_m, self.truth.pose.y_m),
            scene=self.scene,
            rng=self.rng,
            enable_noise=self.disturbance.enable_noise,
            enable_dropout=self.disturbance.enable_dropout,
            enable_outlier=self.disturbance.enable_outlier,
        )
        self.controller.ingest_can_frames(frames, self.now_s)

        imu_noise = self.rng.normal(0.0, self.config.runtime.imu_noise_std_deg)
        imu_yaw_deg = self.truth.pose.yaw_deg + imu_noise
        drive = self.controller.step(self.now_s, imu_yaw_deg, self.encoder_observation)
        self._apply_robot_dynamics(drive["left_drive_mps"], drive["right_drive_mps"], dt_s)

        snapshot = self.controller.get_snapshot()
        uwb_error_m = 0.0
        if self.last_uwb_result is not None and self.last_uwb_result.solve_ok:
            dx = self.last_uwb_result.x_m - self.truth.pose.x_m
            dy = self.last_uwb_result.y_m - self.truth.pose.y_m
            uwb_error_m = float(np.hypot(dx, dy))

        self.history.append(
            time_s=self.now_s,
            true_xy=(self.truth.pose.x_m, self.truth.pose.y_m),
            est_xy=(snapshot.pose_estimate.x_m, snapshot.pose_estimate.y_m),
            target_xy=snapshot.target,
            position_error_m=snapshot.position_error_m,
            heading_error_deg=snapshot.heading_error_deg,
            uwb_error_m=uwb_error_m,
            left_command_steps_s=snapshot.left_command_steps_s,
            right_command_steps_s=snapshot.right_command_steps_s,
            left_feedback_steps_s=self.encoder_observation.left_steps_per_s,
            right_feedback_steps_s=self.encoder_observation.right_steps_per_s,
        )

        telemetry_frames = self._emit_state_frames(force=False)
        return snapshot, telemetry_frames

    def export_history_csv(self, path: Path) -> None:
        with path.open("w", newline="", encoding="utf-8") as fp:
            writer = csv.writer(fp)
            writer.writerow(
                [
                    "time_s",
                    "true_x_m",
                    "true_y_m",
                    "est_x_m",
                    "est_y_m",
                    "target_x_m",
                    "target_y_m",
                    "position_error_m",
                    "heading_error_deg",
                    "uwb_error_m",
                    "left_command_steps_s",
                    "right_command_steps_s",
                    "left_feedback_steps_s",
                    "right_feedback_steps_s",
                ]
            )
            for index, time_s in enumerate(self.history.time_s):
                target = self.history.target_xy[index]
                writer.writerow(
                    [
                        time_s,
                        self.history.true_xy[index][0],
                        self.history.true_xy[index][1],
                        self.history.est_xy[index][0],
                        self.history.est_xy[index][1],
                        "" if target is None else target[0],
                        "" if target is None else target[1],
                        self.history.position_error_m[index],
                        self.history.heading_error_deg[index],
                        self.history.uwb_error_m[index],
                        self.history.left_command_steps_s[index],
                        self.history.right_command_steps_s[index],
                        self.history.left_feedback_steps_s[index],
                        self.history.right_feedback_steps_s[index],
                    ]
                )
