from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

from ..controller_twin.config import SimConfig
from ..protocol.can_frames import CanFrame, CanFrameCodec
from .models import UwbSolveResult
from .scene import TankScene
from .uwb import UwbMeasurementModel


class VirtualF4Backend:
    def __init__(self, config: SimConfig):
        self.config = config
        self.codec = CanFrameCodec()
        self.measurement_model = UwbMeasurementModel(config)
        self.last_emit_s = -1.0
        self.seq = 0
        self.last_result: Optional[UwbSolveResult] = None

    def reset(self) -> None:
        self.last_emit_s = -1.0
        self.seq = 0
        self.last_result = None

    def update(
        self,
        now_s: float,
        true_xy: Tuple[float, float],
        scene: TankScene,
        rng: np.random.Generator,
        enable_noise: bool,
        enable_dropout: bool,
        enable_outlier: bool,
    ) -> Tuple[List[CanFrame], Optional[UwbSolveResult]]:
        period_s = 1.0 / max(self.config.uwb.update_hz, 1.0)
        if self.last_emit_s >= 0.0 and (now_s - self.last_emit_s) < period_s:
            return [], self.last_result

        previous = None if self.last_result is None or not self.last_result.solve_ok else (self.last_result.x_m, self.last_result.y_m)
        measurements = self.measurement_model.measure(true_xy, scene.anchors, rng, enable_noise, enable_dropout, enable_outlier)
        solve_ok, x_m, y_m, valid_mask, residual_norm = self.measurement_model.solve_position(measurements, scene, previous)

        dist_mm = [
            None if measurements.get(anchor_id) is None else int(round(measurements[anchor_id] * 1000.0))
            for anchor_id in range(4)
        ]

        frames = [
            self.codec.encode_distance_frame(dist_mm),
            self.codec.encode_pose_frame(tag_addr=1, valid_mask=valid_mask, x_m=x_m, y_m=y_m, solve_ok=solve_ok, seq=self.seq),
        ]

        self.last_emit_s = now_s
        self.last_result = UwbSolveResult(
            distances_m=measurements,
            valid_mask=valid_mask,
            solve_ok=solve_ok,
            x_m=x_m,
            y_m=y_m,
            error_m=residual_norm,
            seq=self.seq,
        )
        self.seq = (self.seq + 1) & 0xFF
        return frames, self.last_result
