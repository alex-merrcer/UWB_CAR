from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime
from math import copysign
from typing import List, Tuple

import numpy as np

from .controller_twin.config import SimConfig
from .sim_core.engine import DisturbanceState, SimulatorEngine
from .sim_core.models import BatchReport, ScenarioDefinition, ScenarioResult

FAULT_LABELS = {
    "fault_active": "故障激活",
    "estop_latched": "急停锁定",
    "uwb_timeout": "UWB超时",
    "uwb_unreliable": "UWB不可靠",
    "insufficient_anchors": "基站不足",
    "pose_invalid": "位姿无效",
    "solve_invalid": "解算失败",
    "motor_stall": "电机卡滞",
    "encoder_fault": "编码器异常",
}


class ScenarioRunner:
    def __init__(self, config: SimConfig):
        self.config = config.clone()

    def _build_engine(self) -> SimulatorEngine:
        return SimulatorEngine(self.config.clone())

    def _measure_result(self, engine: SimulatorEngine, scenario: ScenarioDefinition) -> ScenarioResult:
        target = scenario.targets[-1]
        true_x, true_y = engine.truth.pose.x_m, engine.truth.pose.y_m
        final_error = float(np.hypot(true_x - target[0], true_y - target[1]))
        errors = np.asarray(engine.history.position_error_m, dtype=float)
        heading = np.asarray(engine.history.heading_error_deg, dtype=float)
        path = np.asarray(engine.history.true_xy, dtype=float)

        straight_line = 0.0
        current = np.asarray([0.0, 0.0], dtype=float)
        for waypoint in scenario.targets:
            waypoint_arr = np.asarray(waypoint, dtype=float)
            straight_line += float(np.linalg.norm(waypoint_arr - current))
            current = waypoint_arr

        path_length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))) if len(path) > 1 else 0.0
        path_ratio = path_length / straight_line if straight_line > 1e-6 else 1.0

        entered = np.where(errors <= self.config.navigation.arrival_radius_m)[0]
        overshoot = 0.0
        if len(entered) > 0:
            start = int(entered[0])
            overshoot = float(np.max(errors[start:])) - self.config.navigation.arrival_radius_m
            overshoot = max(overshoot, 0.0)

        settle_threshold = self.config.navigation.final_accept_radius_m
        settle_time = scenario.duration_s
        for idx, value in enumerate(errors):
            if value <= settle_threshold and np.all(errors[idx:] <= settle_threshold + 0.01):
                settle_time = engine.history.time_s[idx]
                break

        oscillations = 0
        if len(heading) > 2:
            signs = np.sign(np.where(np.abs(heading) > 2.0, heading, 0.0))
            for idx in range(1, len(signs)):
                if signs[idx] != 0 and signs[idx - 1] != 0 and signs[idx] != signs[idx - 1]:
                    oscillations += 1

        fault_names = [FAULT_LABELS.get(name, name) for name, enabled in engine.controller.safety_flags.items() if enabled]
        if scenario.expected_fault:
            success = engine.controller.safety_flags["fault_active"]
        else:
            success = final_error < scenario.success_error_threshold_m and not engine.controller.safety_flags["fault_active"]

        return ScenarioResult(
            name=scenario.name,
            success=success,
            final_position_error_m=final_error,
            max_overshoot_m=overshoot,
            settle_time_s=settle_time,
            path_length_ratio=path_ratio,
            heading_oscillations=oscillations,
            fault_flags=",".join(fault_names),
        )

    def run_scenario(self, scenario: ScenarioDefinition) -> ScenarioResult:
        engine = self._build_engine()
        engine.reset()
        engine.disturbance = DisturbanceState(
            enable_noise=scenario.enable_noise,
            enable_dropout=scenario.enable_dropout,
            enable_outlier=scenario.enable_outlier,
            left_stall=scenario.left_stall,
            right_stall=scenario.right_stall,
            slip_ratio=scenario.slip_ratio,
        )
        engine.controller.set_route(scenario.targets)

        max_steps = int(scenario.duration_s / self.config.runtime.step_dt_s)
        for _ in range(max_steps):
            snapshot, _ = engine.step()
            if snapshot.nav_state in {"MISSION_DONE", "FAULT"}:
                break

        return self._measure_result(engine, scenario)

    def run_default_suite(self, random_cases: int = 50) -> BatchReport:
        rng = np.random.default_rng(26512)
        scenarios: List[ScenarioDefinition] = [
            ScenarioDefinition("单点短距离", targets=[(0.0, 1.0)], duration_s=12.0, enable_noise=True, success_error_threshold_m=0.10),
            ScenarioDefinition("单点大角度", targets=[(-1.4, 2.7)], duration_s=16.0, enable_noise=True, success_error_threshold_m=0.10),
            ScenarioDefinition("多点巡航", targets=[(0.8, 0.8), (1.2, 2.4), (-0.8, 3.0)], duration_s=24.0, enable_noise=True, success_error_threshold_m=0.12),
            ScenarioDefinition("UWB丢包", targets=[(1.0, 2.0)], duration_s=18.0, enable_noise=True, enable_dropout=True, success_error_threshold_m=0.14),
            ScenarioDefinition("UWB离群点", targets=[(-1.0, 2.2)], duration_s=18.0, enable_noise=True, enable_outlier=True, success_error_threshold_m=0.14),
            ScenarioDefinition("左轮卡滞故障", targets=[(0.0, 2.0)], duration_s=10.0, enable_noise=True, left_stall=True, expected_fault=True),
        ]

        scene_radius = self.config.scene.diameter_m / 2.0
        for index in range(random_cases):
            angle = rng.uniform(0.15 * np.pi, 0.85 * np.pi)
            radius = rng.uniform(0.25, scene_radius * 0.92)
            x_m = np.cos(angle) * radius
            y_m = self.config.scene.center_y_m + np.sin(angle) * radius
            scenarios.append(
                ScenarioDefinition(
                    name=f"随机目标_{index:02d}",
                    targets=[(float(x_m), float(y_m))],
                    duration_s=16.0,
                    success_error_threshold_m=0.12,
                    enable_noise=True,
                    enable_dropout=(index % 3 == 0),
                    enable_outlier=(index % 4 == 0),
                    slip_ratio=0.05 if index % 5 == 0 else 0.0,
                )
            )

        results = [self.run_scenario(scenario) for scenario in scenarios]
        success_rate = sum(1 for result in results if result.success) / max(len(results), 1)
        average_error = float(np.mean([result.final_position_error_m for result in results])) if results else 0.0
        return BatchReport(
            results=results,
            success_rate=success_rate,
            average_error_m=average_error,
            generated_at=datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        )
