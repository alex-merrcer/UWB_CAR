from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, pi, sin, sqrt
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from ..protocol.can_frames import CanFrame, CanFrameCodec
from ..sim_core.models import ControllerSnapshot, EncoderObservation, Pose2D
from .config import SimConfig


def normalize_angle_deg(angle_deg: float) -> float:
    while angle_deg > 180.0:
        angle_deg -= 360.0
    while angle_deg < -180.0:
        angle_deg += 360.0
    return angle_deg


@dataclass
class PID:
    kp: float
    ki: float
    kd: float
    integral: float = 0.0
    previous_error: Optional[float] = None
    output_min: float = -1e9
    output_max: float = 1e9
    integral_min: float = -1e9
    integral_max: float = 1e9

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error = None

    def update(self, error: float, dt_s: float) -> float:
        self.integral += error * dt_s
        self.integral = min(max(self.integral, self.integral_min), self.integral_max)
        derivative = 0.0 if self.previous_error is None or dt_s <= 0.0 else (error - self.previous_error) / dt_s
        output = self.kp * error + self.ki * self.integral + self.kd * derivative
        self.previous_error = error
        return min(max(output, self.output_min), self.output_max)


class F103ControllerTwin:
    def __init__(self, config: SimConfig):
        self.config = config
        self.codec = CanFrameCodec()
        self.reset()

    def reset(self) -> None:
        self.now_s = 0.0
        self.nav_state = "IDLE"
        self.route: List[Tuple[float, float]] = []
        self.route_index = 0
        self.route_active = False
        self.waypoint_pause_until_s = 0.0
        self.arrival_hold_start_s: Optional[float] = None

        self.calibration_mode = False
        self.manual_override: Optional[Tuple[float, float, float]] = None

        self.raw_imu_yaw_deg = 90.0
        self.imu_zero_deg = 90.0
        self.heading_reference_deg = 90.0
        self.yaw_valid = False
        self.last_yaw_update_s = 0.0
        self.yaw_filter_ready = False
        self.last_raw_yaw_deg = 0.0
        self.yaw_unwrapped_deg = 0.0
        self.yaw_filtered_deg = 0.0
        self.yaw_rate_dps = 0.0

        self.est_x_m = 0.0
        self.est_y_m = 0.0
        self.est_speed_mps = 0.0
        self.position_valid = False
        self.last_position_update_s = 0.0

        self.uwb_dist_mm = [-1, -1, -1, -1]
        self.uwb_x_m = 0.0
        self.uwb_y_m = 0.0
        self.uwb_valid_mask = 0
        self.uwb_solve_ok = False
        self.uwb_seq = 0
        self.uwb_fresh = False
        self.uwb_rx_time_s = 0.0

        self.distance_pid = PID(
            self.config.navigation.distance_pid_kp,
            self.config.navigation.distance_pid_ki,
            self.config.navigation.distance_pid_kd,
            output_min=0.0,
            output_max=self.config.navigation.max_linear_mps,
            integral_min=-0.2,
            integral_max=0.2,
        )
        self.heading_pid = PID(
            self.config.navigation.heading_pid_kp,
            self.config.navigation.heading_pid_ki,
            self.config.navigation.heading_pid_kd,
            output_min=-self.config.navigation.max_angular_rps,
            output_max=self.config.navigation.max_angular_rps,
            integral_min=-0.8,
            integral_max=0.8,
        )
        self.left_wheel_pi = PID(
            self.config.wheel.wheel_speed_kp,
            self.config.wheel.wheel_speed_ki,
            0.0,
            integral_min=-self.config.wheel.wheel_speed_integral_limit,
            integral_max=self.config.wheel.wheel_speed_integral_limit,
        )
        self.right_wheel_pi = PID(
            self.config.wheel.wheel_speed_kp,
            self.config.wheel.wheel_speed_ki,
            0.0,
            integral_min=-self.config.wheel.wheel_speed_integral_limit,
            integral_max=self.config.wheel.wheel_speed_integral_limit,
        )

        self.left_command_steps_s = 0.0
        self.right_command_steps_s = 0.0
        self.left_drive_steps_s = 0.0
        self.right_drive_steps_s = 0.0
        self.left_measured_steps_s = 0.0
        self.right_measured_steps_s = 0.0
        self.stepper_enabled = False

        self.position_error_m = 0.0
        self.heading_error_deg = 0.0
        self.target_heading_deg = 0.0
        self.rotating_only = False
        self.rotating_latched = False
        self.current_target: Optional[Tuple[float, float]] = None

        self.safety_flags: Dict[str, bool] = {
            "fault_active": False,
            "estop_latched": False,
            "uwb_timeout": False,
            "uwb_unreliable": False,
            "insufficient_anchors": False,
            "pose_invalid": False,
            "solve_invalid": False,
            "motor_stall": False,
            "encoder_fault": False,
        }
        self.stall_start_s: Optional[float] = None

    def set_target(self, x_m: float, y_m: float) -> None:
        self.route = [(x_m, y_m)]
        self.route_index = 0
        self.route_active = True
        self.current_target = self.route[0]
        self.nav_state = "WAIT_UWB"
        self.arrival_hold_start_s = None
        self.waypoint_pause_until_s = 0.0

    def set_route(self, points: Sequence[Tuple[float, float]]) -> None:
        self.route = list(points)
        self.route_index = 0
        self.route_active = len(self.route) > 0
        self.current_target = self.route[0] if self.route_active else None
        self.nav_state = "WAIT_UWB" if self.route_active else "IDLE"
        self.arrival_hold_start_s = None
        self.waypoint_pause_until_s = 0.0

    def clear_mission(self) -> None:
        self.route = []
        self.route_index = 0
        self.route_active = False
        self.current_target = None
        self.nav_state = "IDLE"
        self.arrival_hold_start_s = None
        self.waypoint_pause_until_s = 0.0
        self.distance_pid.reset()
        self.heading_pid.reset()

    def set_calibration_mode(self, enabled: bool) -> None:
        self.calibration_mode = enabled
        if enabled:
            self.manual_override = None
            self.left_command_steps_s = 0.0
            self.right_command_steps_s = 0.0
            self.left_drive_steps_s = 0.0
            self.right_drive_steps_s = 0.0

    def zero_imu(self) -> None:
        self.imu_zero_deg = self.raw_imu_yaw_deg
        self.heading_reference_deg = self.raw_imu_yaw_deg
        self.yaw_filter_ready = False

    def set_manual_override(self, linear_mps: float, angular_rps: float, expire_at_s: float) -> None:
        self.manual_override = (linear_mps, angular_rps, expire_at_s)

    def clear_manual_override(self) -> None:
        self.manual_override = None

    def trigger_estop(self) -> None:
        self.safety_flags["estop_latched"] = True

    def clear_estop(self) -> None:
        self.safety_flags["estop_latched"] = False

    def ingest_can_frames(self, frames: Iterable[CanFrame], now_s: float) -> None:
        for frame in frames:
            if frame.can_id == CanFrameCodec.DISTANCE_FRAME_ID and len(frame.data) >= 8:
                self.uwb_dist_mm = list(CanFrameCodec.decode_distance_frame(frame))
            elif frame.can_id == CanFrameCodec.POSE_FRAME_ID and len(frame.data) >= 8:
                tag_addr, valid_mask, x_m, y_m, solve_ok, seq = CanFrameCodec.decode_pose_frame(frame)
                self.uwb_valid_mask = valid_mask
                self.uwb_x_m = x_m
                self.uwb_y_m = y_m
                self.uwb_solve_ok = solve_ok
                self.uwb_seq = seq
                self.uwb_fresh = True
                self.uwb_rx_time_s = now_s

    def _steps_per_meter(self) -> float:
        mech = self.config.mechanical
        return (mech.steps_per_rev * mech.microsteps) / (2.0 * pi * mech.wheel_radius_m)

    def _count_valid_anchors(self, mask: int) -> int:
        return sum(1 for anchor_id in range(4) if mask & (1 << anchor_id))

    def _update_yaw(self, now_s: float, imu_yaw_deg: float) -> None:
        self.raw_imu_yaw_deg = imu_yaw_deg
        relative = normalize_angle_deg(imu_yaw_deg - self.imu_zero_deg)
        if not self.yaw_filter_ready:
            self.last_raw_yaw_deg = relative
            self.yaw_unwrapped_deg = relative
            self.yaw_filtered_deg = relative
            self.yaw_rate_dps = 0.0
            self.yaw_filter_ready = True
        else:
            dt_s = max(now_s - self.last_yaw_update_s, self.config.runtime.step_dt_s)
            raw_delta_deg = normalize_angle_deg(relative - self.last_raw_yaw_deg)
            previous_filtered = self.yaw_filtered_deg
            self.yaw_unwrapped_deg += raw_delta_deg
            alpha = self.config.filters.yaw_alpha
            self.yaw_filtered_deg += alpha * (self.yaw_unwrapped_deg - self.yaw_filtered_deg)
            self.yaw_rate_dps = normalize_angle_deg(self.yaw_filtered_deg - previous_filtered) / dt_s
            self.last_raw_yaw_deg = relative

        self.yaw_valid = True
        self.last_yaw_update_s = now_s

    def _update_pose_estimate(self, now_s: float) -> None:
        self.position_valid = self.position_valid and ((now_s - self.last_position_update_s) <= self.config.filters.pose_hold_valid_s)

        if self.uwb_fresh:
            self.uwb_fresh = False
            if self.uwb_solve_ok and self._count_valid_anchors(self.uwb_valid_mask) >= 3:
                if not self.position_valid:
                    self.est_x_m = self.uwb_x_m
                    self.est_y_m = self.uwb_y_m
                    self.est_speed_mps = 0.0
                    self.position_valid = True
                    self.last_position_update_s = now_s
                else:
                    dt_s = max(now_s - self.last_position_update_s, self.config.runtime.step_dt_s)
                    jump_limit = self.config.filters.jump_base_m + self.config.filters.jump_speed_mps * dt_s
                    dx = self.uwb_x_m - self.est_x_m
                    dy = self.uwb_y_m - self.est_y_m
                    jump_m = sqrt((dx * dx) + (dy * dy))
                    if jump_m <= jump_limit or jump_m <= 0.08:
                        previous_x = self.est_x_m
                        previous_y = self.est_y_m
                        alpha = self.config.filters.position_alpha
                        self.est_x_m += alpha * (self.uwb_x_m - self.est_x_m)
                        self.est_y_m += alpha * (self.uwb_y_m - self.est_y_m)
                        moved = sqrt((self.est_x_m - previous_x) ** 2 + (self.est_y_m - previous_y) ** 2)
                        inst_speed = moved / dt_s
                        self.est_speed_mps += self.config.filters.speed_alpha * (inst_speed - self.est_speed_mps)
                        self.position_valid = True
                        self.last_position_update_s = now_s

    def _update_mission_state(self, now_s: float, navigation_blocked: bool, fault_active: bool) -> None:
        if fault_active:
            self.nav_state = "FAULT"
            return

        if not self.route_active or not self.route:
            self.nav_state = "IDLE"
            self.current_target = None
            return

        if self.waypoint_pause_until_s and now_s < self.waypoint_pause_until_s:
            self.nav_state = "WAYPOINT_ARRIVED"
            return

        if self.waypoint_pause_until_s and now_s >= self.waypoint_pause_until_s:
            self.waypoint_pause_until_s = 0.0
            self.route_index += 1
            if self.route_index >= len(self.route):
                self.route_active = False
                self.current_target = None
                self.nav_state = "MISSION_DONE"
                return
            self.current_target = self.route[self.route_index]

        if navigation_blocked or not self.position_valid or not self.yaw_valid:
            self.nav_state = "WAIT_UWB"
            return

        self.current_target = self.route[self.route_index]
        dx = self.current_target[0] - self.est_x_m
        dy = self.current_target[1] - self.est_y_m
        distance_m = sqrt((dx * dx) + (dy * dy))

        if distance_m <= self.config.navigation.final_accept_radius_m:
            self.waypoint_pause_until_s = now_s + self.config.navigation.waypoint_pause_s
            self.arrival_hold_start_s = None
            self.nav_state = "WAYPOINT_ARRIVED"
            return

        if distance_m <= self.config.navigation.arrival_radius_m:
            if self.arrival_hold_start_s is None:
                self.arrival_hold_start_s = now_s
            elif (now_s - self.arrival_hold_start_s) >= self.config.navigation.arrival_hold_s:
                self.waypoint_pause_until_s = now_s + self.config.navigation.waypoint_pause_s
                self.arrival_hold_start_s = None
                self.nav_state = "WAYPOINT_ARRIVED"
                return
        else:
            self.arrival_hold_start_s = None

        self.nav_state = "DRIVE"

    def _compute_navigation(self, now_s: float) -> Tuple[float, float]:
        if not self.current_target or not self.route_active or self.nav_state not in {"DRIVE", "ALIGN"}:
            self.position_error_m = 0.0
            self.heading_error_deg = 0.0
            self.target_heading_deg = 0.0
            self.rotating_only = False
            self.distance_pid.reset()
            self.heading_pid.reset()
            self.rotating_latched = False
            return 0.0, 0.0

        dx = self.current_target[0] - self.est_x_m
        dy = self.current_target[1] - self.est_y_m
        distance_m = sqrt((dx * dx) + (dy * dy))
        target_heading = normalize_angle_deg((atan2(dy, dx) * 180.0 / pi) - self.heading_reference_deg)
        heading_error = normalize_angle_deg(target_heading - self.yaw_filtered_deg)
        dt_s = max(self.config.runtime.step_dt_s, self.now_s - now_s + self.config.runtime.step_dt_s)

        if abs(heading_error) > self.config.navigation.align_enter_deg:
            self.rotating_latched = True
        elif self.rotating_latched and abs(heading_error) < self.config.navigation.align_exit_deg:
            self.rotating_latched = False

        linear_cmd = self.distance_pid.update(distance_m, self.config.runtime.step_dt_s)
        angular_cmd = self.heading_pid.update(heading_error, self.config.runtime.step_dt_s)

        if distance_m < 0.60:
            linear_cmd = min(linear_cmd, 0.08 + distance_m * 0.35)
        if distance_m < 0.20:
            linear_cmd = min(linear_cmd, 0.03 + distance_m * 0.40)

        if self.rotating_latched:
            linear_cmd = 0.0
            if abs(heading_error) > 4.0 and abs(angular_cmd) < 0.25:
                angular_cmd = 0.25 if heading_error >= 0.0 else -0.25
        elif abs(heading_error) > 20.0:
            linear_cmd *= 0.35

        if distance_m < 0.05:
            linear_cmd = 0.0
            angular_cmd = 0.0

        self.position_error_m = distance_m
        self.heading_error_deg = heading_error
        self.target_heading_deg = target_heading
        self.rotating_only = self.rotating_latched
        self.nav_state = "ALIGN" if self.rotating_latched else "DRIVE"
        return linear_cmd, angular_cmd

    def _update_safety(self, now_s: float, encoder_obs: EncoderObservation) -> None:
        for key in self.safety_flags:
            if key != "estop_latched":
                self.safety_flags[key] = False

        mission_active = self.route_active and not self.calibration_mode
        if mission_active:
            if self.uwb_rx_time_s == 0.0 or (now_s - self.uwb_rx_time_s) > self.config.uwb.fault_timeout_s:
                self.safety_flags["uwb_timeout"] = True
                self.safety_flags["fault_active"] = True
            else:
                if (now_s - self.uwb_rx_time_s) > self.config.uwb.stale_timeout_s:
                    self.safety_flags["uwb_unreliable"] = True
                if not self.uwb_solve_ok:
                    self.safety_flags["solve_invalid"] = True
                if self._count_valid_anchors(self.uwb_valid_mask) < 3:
                    self.safety_flags["insufficient_anchors"] = True
                if not self.position_valid or not self.yaw_valid:
                    self.safety_flags["pose_invalid"] = True

        stepper_enabled = self.stepper_enabled and (abs(self.left_command_steps_s) > 1e-3 or abs(self.right_command_steps_s) > 1e-3)
        if stepper_enabled and not encoder_obs.ready:
            self.safety_flags["encoder_fault"] = True
        if stepper_enabled and encoder_obs.ready:
            left_stalled = (
                abs(self.left_command_steps_s) > self.config.safety.stall_command_steps_s
                and abs(encoder_obs.left_steps_per_s) < self.config.safety.stall_feedback_steps_s
            )
            right_stalled = (
                abs(self.right_command_steps_s) > self.config.safety.stall_command_steps_s
                and abs(encoder_obs.right_steps_per_s) < self.config.safety.stall_feedback_steps_s
            )
            if left_stalled or right_stalled:
                if self.stall_start_s is None:
                    self.stall_start_s = now_s
                elif (now_s - self.stall_start_s) >= self.config.safety.motor_stall_timeout_s:
                    self.safety_flags["motor_stall"] = True
                    self.safety_flags["fault_active"] = True
            else:
                self.stall_start_s = None
        else:
            self.stall_start_s = None

        if self.safety_flags["estop_latched"]:
            self.safety_flags["fault_active"] = True

    def step(self, now_s: float, imu_yaw_deg: float, encoder_obs: EncoderObservation) -> Dict[str, float]:
        self.now_s = now_s
        self._update_yaw(now_s, imu_yaw_deg)
        self._update_pose_estimate(now_s)
        self._update_safety(now_s, encoder_obs)
        self._update_mission_state(
            now_s,
            navigation_blocked=self.calibration_mode or self.safety_flags["estop_latched"] or self.safety_flags["fault_active"],
            fault_active=self.safety_flags["fault_active"],
        )

        linear_cmd = 0.0
        angular_cmd = 0.0
        if self.manual_override is not None:
            linear_cmd, angular_cmd, expire_at_s = self.manual_override
            if now_s >= expire_at_s:
                self.manual_override = None
                linear_cmd = 0.0
                angular_cmd = 0.0
        elif not self.calibration_mode and not self.safety_flags["fault_active"] and not self.safety_flags["estop_latched"]:
            linear_cmd, angular_cmd = self._compute_navigation(now_s)
        else:
            self.rotating_latched = False
            self.rotating_only = False
            self.distance_pid.reset()
            self.heading_pid.reset()

        steps_per_meter = self._steps_per_meter()
        max_steps = self.config.wheel.max_wheel_linear_mps * steps_per_meter
        left_linear = linear_cmd - angular_cmd * (self.config.mechanical.track_width_m * 0.5)
        right_linear = linear_cmd + angular_cmd * (self.config.mechanical.track_width_m * 0.5)
        left_command = max(min(left_linear * steps_per_meter, max_steps), -max_steps)
        right_command = max(min(right_linear * steps_per_meter, max_steps), -max_steps)

        if self.safety_flags["fault_active"] or self.safety_flags["estop_latched"]:
            left_command = 0.0
            right_command = 0.0
            self.left_wheel_pi.reset()
            self.right_wheel_pi.reset()

        self.left_measured_steps_s = encoder_obs.left_steps_per_s
        self.right_measured_steps_s = encoder_obs.right_steps_per_s
        self.left_command_steps_s = left_command
        self.right_command_steps_s = right_command

        if abs(left_command) < 1e-6:
            self.left_wheel_pi.reset()
            self.left_drive_steps_s = 0.0
        else:
            correction = self.left_wheel_pi.update(left_command - self.left_measured_steps_s, self.config.wheel.encoder_sample_period_s)
            self.left_drive_steps_s = max(min(left_command + correction, max_steps), -max_steps)

        if abs(right_command) < 1e-6:
            self.right_wheel_pi.reset()
            self.right_drive_steps_s = 0.0
        else:
            correction = self.right_wheel_pi.update(right_command - self.right_measured_steps_s, self.config.wheel.encoder_sample_period_s)
            self.right_drive_steps_s = max(min(right_command + correction, max_steps), -max_steps)

        self.stepper_enabled = abs(self.left_drive_steps_s) > 1e-6 or abs(self.right_drive_steps_s) > 1e-6

        return {
            "left_drive_mps": self.left_drive_steps_s / steps_per_meter,
            "right_drive_mps": self.right_drive_steps_s / steps_per_meter,
        }

    def get_snapshot(self) -> ControllerSnapshot:
        target = self.current_target if self.current_target is not None else None
        return ControllerSnapshot(
            sim_time_s=self.now_s,
            nav_state=self.nav_state,
            calibration_mode=self.calibration_mode,
            route_active=self.route_active,
            route_index=self.route_index,
            route_count=len(self.route),
            target=target,
            pose_estimate=Pose2D(self.est_x_m, self.est_y_m, self.yaw_filtered_deg),
            pose_valid=self.position_valid,
            yaw_valid=self.yaw_valid,
            position_error_m=self.position_error_m,
            heading_error_deg=self.heading_error_deg,
            target_heading_deg=self.target_heading_deg,
            rotating_only=self.rotating_only,
            valid_mask=self.uwb_valid_mask,
            solve_ok=self.uwb_solve_ok,
            safety_flags=dict(self.safety_flags),
            left_command_steps_s=self.left_command_steps_s,
            right_command_steps_s=self.right_command_steps_s,
            left_drive_steps_s=self.left_drive_steps_s,
            right_drive_steps_s=self.right_drive_steps_s,
            left_measured_steps_s=self.left_measured_steps_s,
            right_measured_steps_s=self.right_measured_steps_s,
        )
