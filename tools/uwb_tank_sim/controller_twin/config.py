from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field, fields
from typing import Dict, Iterable, List, Tuple


@dataclass
class SceneParams:
    diameter_m: float = 4.0
    center_x_m: float = 0.0
    center_y_m: float = 2.0


@dataclass
class MechanicalParams:
    wheel_radius_m: float = 0.034
    track_width_m: float = 0.20
    steps_per_rev: float = 200.0
    microsteps: float = 16.0
    encoder_counts_per_rev: int = 1024
    left_encoder_reverse: bool = False
    right_encoder_reverse: bool = False
    left_motor_reverse: bool = False
    right_motor_reverse: bool = False


@dataclass
class UwbParams:
    update_hz: float = 20.0
    noise_std_m: float = 0.02
    dropout_rate: float = 0.02
    outlier_probability: float = 0.01
    outlier_scale_m: float = 0.15
    stale_timeout_s: float = 0.5
    fault_timeout_s: float = 1.5


@dataclass
class FilterParams:
    position_alpha: float = 0.35
    speed_alpha: float = 0.25
    yaw_alpha: float = 0.18
    jump_base_m: float = 0.45
    jump_speed_mps: float = 1.50
    pose_hold_valid_s: float = 0.6


@dataclass
class NavigationParams:
    distance_pid_kp: float = 0.80
    distance_pid_ki: float = 0.05
    distance_pid_kd: float = 0.0
    heading_pid_kp: float = 0.035
    heading_pid_ki: float = 0.0010
    heading_pid_kd: float = 0.0005
    max_linear_mps: float = 0.35
    max_angular_rps: float = 2.20
    align_enter_deg: float = 35.0
    align_exit_deg: float = 15.0
    arrival_radius_m: float = 0.15
    final_accept_radius_m: float = 0.08
    arrival_hold_s: float = 0.30
    waypoint_pause_s: float = 0.15


@dataclass
class WheelControlParams:
    max_wheel_linear_mps: float = 0.45
    stepper_accel_steps_s2: float = 4800.0
    wheel_speed_kp: float = 0.18
    wheel_speed_ki: float = 0.40
    wheel_speed_integral_limit: float = 1800.0
    encoder_sample_period_s: float = 0.02


@dataclass
class SafetyParams:
    stall_command_steps_s: float = 200.0
    stall_feedback_steps_s: float = 40.0
    motor_stall_timeout_s: float = 1.2


@dataclass
class RuntimeParams:
    step_dt_s: float = 0.02
    telemetry_period_s: float = 0.12
    manual_drive_timeout_s: float = 0.5
    wheel_response_tau_s: float = 0.18
    imu_noise_std_deg: float = 0.4
    render_history_s: float = 30.0
    target_hz: float = 50.0


@dataclass
class DisturbanceParams:
    default_slip_ratio: float = 0.0


@dataclass
class SimConfig:
    scene: SceneParams = field(default_factory=SceneParams)
    mechanical: MechanicalParams = field(default_factory=MechanicalParams)
    uwb: UwbParams = field(default_factory=UwbParams)
    filters: FilterParams = field(default_factory=FilterParams)
    navigation: NavigationParams = field(default_factory=NavigationParams)
    wheel: WheelControlParams = field(default_factory=WheelControlParams)
    safety: SafetyParams = field(default_factory=SafetyParams)
    runtime: RuntimeParams = field(default_factory=RuntimeParams)
    disturbance: DisturbanceParams = field(default_factory=DisturbanceParams)

    @classmethod
    def default(cls) -> "SimConfig":
        return cls()

    def reset_defaults(self) -> None:
        fresh = self.default()
        self.__dict__.update(fresh.__dict__)

    def to_dict(self) -> Dict[str, Dict[str, float]]:
        return asdict(self)

    def save_json(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as fp:
            json.dump(self.to_dict(), fp, indent=2, ensure_ascii=False)

    @classmethod
    def load_json(cls, path: str) -> "SimConfig":
        with open(path, "r", encoding="utf-8") as fp:
            data = json.load(fp)
        config = cls.default()
        config.apply_dict(data)
        return config

    def apply_dict(self, data: Dict[str, Dict[str, float]]) -> None:
        for section_name, values in data.items():
            section = getattr(self, section_name, None)
            if section is None:
                continue
            for field_name, value in values.items():
                if hasattr(section, field_name):
                    setattr(section, field_name, value)

    def section_items(self) -> List[Tuple[str, object]]:
        return [
            ("scene", self.scene),
            ("mechanical", self.mechanical),
            ("uwb", self.uwb),
            ("filters", self.filters),
            ("navigation", self.navigation),
            ("wheel", self.wheel),
            ("safety", self.safety),
            ("runtime", self.runtime),
            ("disturbance", self.disturbance),
        ]

    def update_value(self, section_name: str, field_name: str, raw_value: str) -> None:
        section = getattr(self, section_name)
        current = getattr(section, field_name)
        target_type = type(current)
        normalized = raw_value.strip().lower()

        if target_type is bool:
            true_tokens = {"1", "true", "yes", "on", "开", "启用", "是", "真"}
            false_tokens = {"0", "false", "no", "off", "关", "禁用", "否", "假"}
            if normalized in true_tokens:
                value = True
            elif normalized in false_tokens:
                value = False
            else:
                raise ValueError("布尔参数只能输入 开/关 或 true/false")
        elif target_type is int:
            value = int(float(raw_value))
        else:
            value = float(raw_value)

        setattr(section, field_name, value)

    def clone(self) -> "SimConfig":
        clone = self.default()
        clone.apply_dict(self.to_dict())
        return clone
