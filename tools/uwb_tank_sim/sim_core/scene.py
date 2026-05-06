from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, sin, sqrt
from typing import Dict, Iterable, Tuple

from .models import Pose2D


@dataclass
class UwbAnchorLayout:
    anchors: Dict[int, Tuple[float, float]]

    @classmethod
    def default_cross(cls, diameter_m: float = 4.0) -> "UwbAnchorLayout":
        radius = diameter_m / 2.0
        center_y = radius
        return cls(
            anchors={
                0: (0.0, 0.0),
                1: (radius, center_y),
                2: (0.0, diameter_m),
                3: (-radius, center_y),
            }
        )

    def items(self) -> Iterable[Tuple[int, Tuple[float, float]]]:
        return self.anchors.items()


@dataclass
class TankScene:
    diameter_m: float
    center_x_m: float
    center_y_m: float
    anchors: UwbAnchorLayout
    origin_xy: Tuple[float, float]
    start_pose: Pose2D

    @classmethod
    def default(cls) -> "TankScene":
        diameter_m = 4.0
        radius = diameter_m / 2.0
        return cls(
            diameter_m=diameter_m,
            center_x_m=0.0,
            center_y_m=radius,
            anchors=UwbAnchorLayout.default_cross(diameter_m),
            origin_xy=(0.0, 0.0),
            start_pose=Pose2D(0.0, 0.0, 90.0),
        )

    @property
    def radius_m(self) -> float:
        return self.diameter_m / 2.0

    def contains_point(self, x_m: float, y_m: float) -> bool:
        dx = x_m - self.center_x_m
        dy = y_m - self.center_y_m
        return (dx * dx) + (dy * dy) <= (self.radius_m * self.radius_m) + 1e-9

    def clamp_point(self, x_m: float, y_m: float) -> Tuple[float, float]:
        dx = x_m - self.center_x_m
        dy = y_m - self.center_y_m
        distance = sqrt((dx * dx) + (dy * dy))

        if distance <= self.radius_m or distance == 0.0:
            return x_m, y_m

        scale = self.radius_m / distance
        return self.center_x_m + (dx * scale), self.center_y_m + (dy * scale)

    def project_pose_inside(self, pose: Pose2D) -> Pose2D:
        clamped_x, clamped_y = self.clamp_point(pose.x_m, pose.y_m)
        return Pose2D(clamped_x, clamped_y, pose.yaw_deg)

    def tangent_heading_deg(self, x_m: float, y_m: float) -> float:
        angle = atan2(y_m - self.center_y_m, x_m - self.center_x_m)
        tangent = angle + (3.141592653589793 / 2.0)
        return tangent * 180.0 / 3.141592653589793
