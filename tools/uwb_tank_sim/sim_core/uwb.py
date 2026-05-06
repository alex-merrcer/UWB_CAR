from __future__ import annotations

from dataclasses import dataclass
from math import sqrt
from typing import Dict, Optional, Tuple

import numpy as np
from scipy.optimize import least_squares

from ..controller_twin.config import SimConfig
from .scene import TankScene, UwbAnchorLayout


class UwbMeasurementModel:
    def __init__(self, config: SimConfig):
        self.config = config

    def measure(
        self,
        true_xy: Tuple[float, float],
        anchors: UwbAnchorLayout,
        rng: np.random.Generator,
        enable_noise: bool,
        enable_dropout: bool,
        enable_outlier: bool,
    ) -> Dict[int, Optional[float]]:
        measurements: Dict[int, Optional[float]] = {}
        for anchor_id, (ax, ay) in anchors.items():
            dx = true_xy[0] - ax
            dy = true_xy[1] - ay
            distance = sqrt((dx * dx) + (dy * dy))

            if enable_dropout and rng.random() < self.config.uwb.dropout_rate:
                measurements[anchor_id] = None
                continue

            if enable_noise:
                distance += rng.normal(0.0, self.config.uwb.noise_std_m)

            if enable_outlier and rng.random() < self.config.uwb.outlier_probability:
                distance += rng.normal(self.config.uwb.outlier_scale_m, self.config.uwb.outlier_scale_m * 0.4)

            measurements[anchor_id] = max(distance, 0.0)

        return measurements

    def solve_position(
        self,
        measurements: Dict[int, Optional[float]],
        scene: TankScene,
        previous_estimate: Optional[Tuple[float, float]],
    ) -> Tuple[bool, float, float, int, float]:
        valid_items = [(anchor_id, dist) for anchor_id, dist in measurements.items() if dist is not None]
        valid_mask = 0
        for anchor_id, _ in valid_items:
            valid_mask |= (1 << anchor_id)

        if len(valid_items) < 3:
            return False, 0.0, 0.0, valid_mask, 0.0

        if previous_estimate is None:
            initial = np.array([scene.start_pose.x_m, scene.start_pose.y_m], dtype=float)
        else:
            initial = np.array(previous_estimate, dtype=float)

        def residuals(point: np.ndarray) -> np.ndarray:
            px, py = point
            residual = []
            for anchor_id, distance in valid_items:
                ax, ay = scene.anchors.anchors[anchor_id]
                residual.append(np.hypot(px - ax, py - ay) - float(distance))
            return np.asarray(residual, dtype=float)

        bounds = (
            np.array([scene.center_x_m - scene.radius_m, scene.center_y_m - scene.radius_m]),
            np.array([scene.center_x_m + scene.radius_m, scene.center_y_m + scene.radius_m]),
        )

        result = least_squares(residuals, initial, bounds=bounds, method="trf")
        x_m, y_m = result.x
        x_m, y_m = scene.clamp_point(float(x_m), float(y_m))
        residual_norm = float(np.linalg.norm(residuals(np.array([x_m, y_m]))))
        solve_ok = result.success and scene.contains_point(x_m, y_m)
        return solve_ok, x_m, y_m, valid_mask, residual_norm
