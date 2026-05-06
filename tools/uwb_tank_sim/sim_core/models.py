from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Sequence, Tuple


@dataclass
class Pose2D:
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_deg: float = 0.0


@dataclass
class RobotTruthState:
    pose: Pose2D
    left_velocity_mps: float = 0.0
    right_velocity_mps: float = 0.0
    path_history: List[Tuple[float, float]] = field(default_factory=list)


@dataclass
class EncoderObservation:
    left_count: int = 0
    right_count: int = 0
    left_delta: int = 0
    right_delta: int = 0
    left_speed_mps: float = 0.0
    right_speed_mps: float = 0.0
    left_steps_per_s: float = 0.0
    right_steps_per_s: float = 0.0
    ready: bool = False
    timestamp_s: float = 0.0


@dataclass
class UwbSolveResult:
    distances_m: Dict[int, Optional[float]]
    valid_mask: int
    solve_ok: bool
    x_m: float
    y_m: float
    error_m: float
    seq: int


@dataclass
class ControllerSnapshot:
    sim_time_s: float
    nav_state: str
    calibration_mode: bool
    route_active: bool
    route_index: int
    route_count: int
    target: Optional[Tuple[float, float]]
    pose_estimate: Pose2D
    pose_valid: bool
    yaw_valid: bool
    position_error_m: float
    heading_error_deg: float
    target_heading_deg: float
    rotating_only: bool
    valid_mask: int
    solve_ok: bool
    safety_flags: Dict[str, bool]
    left_command_steps_s: float
    right_command_steps_s: float
    left_drive_steps_s: float
    right_drive_steps_s: float
    left_measured_steps_s: float
    right_measured_steps_s: float


@dataclass
class ScenarioDefinition:
    name: str
    targets: Sequence[Tuple[float, float]]
    duration_s: float
    success_error_threshold_m: float = 0.10
    expected_fault: bool = False
    enable_noise: bool = False
    enable_dropout: bool = False
    enable_outlier: bool = False
    left_stall: bool = False
    right_stall: bool = False
    slip_ratio: float = 0.0


@dataclass
class ScenarioResult:
    name: str
    success: bool
    final_position_error_m: float
    max_overshoot_m: float
    settle_time_s: float
    path_length_ratio: float
    heading_oscillations: int
    fault_flags: str


@dataclass
class BatchReport:
    results: List[ScenarioResult]
    success_rate: float
    average_error_m: float
    generated_at: str


@dataclass
class SimulationHistory:
    time_s: List[float] = field(default_factory=list)
    true_xy: List[Tuple[float, float]] = field(default_factory=list)
    est_xy: List[Tuple[float, float]] = field(default_factory=list)
    target_xy: List[Optional[Tuple[float, float]]] = field(default_factory=list)
    position_error_m: List[float] = field(default_factory=list)
    heading_error_deg: List[float] = field(default_factory=list)
    uwb_error_m: List[float] = field(default_factory=list)
    left_command_steps_s: List[float] = field(default_factory=list)
    right_command_steps_s: List[float] = field(default_factory=list)
    left_feedback_steps_s: List[float] = field(default_factory=list)
    right_feedback_steps_s: List[float] = field(default_factory=list)

    def append(
        self,
        time_s: float,
        true_xy: Tuple[float, float],
        est_xy: Tuple[float, float],
        target_xy: Optional[Tuple[float, float]],
        position_error_m: float,
        heading_error_deg: float,
        uwb_error_m: float,
        left_command_steps_s: float,
        right_command_steps_s: float,
        left_feedback_steps_s: float,
        right_feedback_steps_s: float,
    ) -> None:
        self.time_s.append(time_s)
        self.true_xy.append(true_xy)
        self.est_xy.append(est_xy)
        self.target_xy.append(target_xy)
        self.position_error_m.append(position_error_m)
        self.heading_error_deg.append(heading_error_deg)
        self.uwb_error_m.append(uwb_error_m)
        self.left_command_steps_s.append(left_command_steps_s)
        self.right_command_steps_s.append(right_command_steps_s)
        self.left_feedback_steps_s.append(left_feedback_steps_s)
        self.right_feedback_steps_s.append(right_feedback_steps_s)
