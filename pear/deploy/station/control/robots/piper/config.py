from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from omegaconf import MISSING

from pear.deploy.station.control.joint.config import ConfigSection, Limits, RobotConfig
from pear.deploy.station.control.robots.yam.layout import LAYOUT

# v188 SDK bounds intersected with those of the six revolute joints in the supplied URDF.
LOWER = np.array([-2.6179938, 0, -2.9670597, -1.7453292, -1.221730, -2.0943951])
UPPER = np.array([2.6179938, 3.1415926, 0, 1.7453292, 1.221730, 2.0943951])


@dataclass
class ArmConfig(ConfigSection):
    joint_offsets: list[float] = MISSING
    gripper_max_m: float = 0.1
    limits: Limits = MISSING

    def __post_init__(self):
        super().__post_init__()
        self.check_length("joint_offsets", 6)
        self.check_range("joint_offsets", at_least=-0.2, at_most=0.2)
        self.check_range("gripper_max_m", above=0, at_most=0.1)
        self.limits.check_lengths(7)
        lower, upper = np.array(self.limits.lower_bounds), np.array(self.limits.upper_bounds)
        if np.any(lower[:6] < np.maximum(LOWER, LOWER + self.joint_offsets)) or np.any(
            upper[:6] > np.minimum(UPPER, UPPER + self.joint_offsets)
        ):
            raise ValueError("Piper limits exceed the URDF or offset-corrected SDK bounds")
        if lower[6] != 0 or upper[6] != 1:
            raise ValueError("Piper limits must include full gripper travel [0, 1]")

    @property
    def task_bounds(self) -> tuple[np.ndarray, np.ndarray]:
        return (
            np.array(self.limits.lower_bounds[:6], dtype=float),
            np.array(self.limits.upper_bounds[:6], dtype=float),
        )


@dataclass
class CameraCrop(ConfigSection):
    x_offset: int = 0
    y_offset: int = 0
    width: int = MISSING
    height: int = MISSING


@dataclass
class CameraConfig(ConfigSection):
    role: str = MISSING
    width: int = 640
    height: int = 480
    rotate_deg: int = 0
    crop: CameraCrop | None = None

    def __post_init__(self):
        super().__post_init__()
        if self.rotate_deg not in (0, 90, 180, 270):
            raise ValueError("Invalid camera rotation")
        if c := self.crop:
            w, h = (self.height, self.width) if self.rotate_deg in (90, 270) else (self.width, self.height)
            if not (0 <= c.x_offset < c.x_offset + c.width <= w and 0 <= c.y_offset < c.y_offset + c.height <= h):
                raise ValueError("Crop outside rotated camera frame")


@dataclass
class CartesianGeometry(ConfigSection):
    base_spacing_m: float | None = None
    workspace_z_min_m: float | None = None
    workspace_bounds_m: list[list[float]] | None = None
    origin_offset_m: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0])
    right_base_delta: list[float] = field(default_factory=lambda: [0.0] * 5)
    tcp_z_offset_m: float = 0.1425
    flange_roll_offset_rad: float = 0
    position_residual_m: float = 0.0005
    rotation_residual_rad: float = 0.005
    max_tilt_adjustment_rad: float = 0.0
    max_rotation_rad: float = math.pi
    collision_margin_m: float = 0.003
    wrist_boxes: dict[str, list[Any]] = field(default_factory=dict)
    obstacles: list[list[Any]] = field(default_factory=list)

    def __post_init__(self):
        super().__post_init__()
        self.check_length("right_base_delta", 5)
        self.check_length("origin_offset_m", 3)
        self.check_range("base_spacing_m", above=0, below=2)
        self.check_range("tcp_z_offset_m", above=0, at_most=0.3)
        self.check_range("position_residual_m", above=0, at_most=0.003)
        self.check_range("rotation_residual_rad", above=0, at_most=0.02)
        self.check_range("max_tilt_adjustment_rad", at_least=0, at_most=math.pi / 2)
        self.check_range("max_rotation_rad", above=0, at_most=math.pi)
        self.check_range("collision_margin_m", at_least=0.001)
        if set(self.wrist_boxes) - set(LAYOUT.arms):
            raise ValueError("Unexpected wrist camera side")
        for box in [*self.wrist_boxes.values(), *self.obstacles]:
            if len(box) != 6 or any(type(value) not in (int, float) for value in box) or min(box[3:]) <= 0:
                raise ValueError("Collision boxes require center xyz and positive dimensions in meters")

    @property
    def unmodeled_wrist_cameras(self):
        return [side for side in LAYOUT.arms if side not in self.wrist_boxes]

    def base_transform(self, arm):
        """Apply the AIO station's right mount translation and fixed-axis roll/pitch."""
        import pinocchio as pin

        position = np.array([0.0, (0.5 - LAYOUT.arms.index(arm)) * self.base_spacing_m, 0.0])
        dx, dy, dz, roll, pitch = self.right_base_delta if arm == "right" else (0.0,) * 5
        return pin.SE3(pin.rpy.rpyToMatrix(roll, pitch, 0.0), position + [dx, dy, dz])

    def require_geometry(self):
        missing = [key for key in ("base_spacing_m", "workspace_z_min_m") if getattr(self, key) is None]
        if missing:
            raise ValueError("Measure the missing geometry fields first: " + ", ".join(missing))


@dataclass
class PiperConfig(RobotConfig):
    LAYOUT = LAYOUT
    arms: dict[str, ArmConfig] = MISSING
    geometry: CartesianGeometry = MISSING
    cameras: list[CameraConfig] = MISSING

    def __post_init__(self):
        super().__post_init__()
        if set(self.arms) != set(LAYOUT.arms):
            raise ValueError("Both arms are required")
        if sorted(c.role for c in self.cameras) != ["left", "right", "top"]:
            raise ValueError("Expected left, right and top cameras")

    def arm_limits(self):
        return {arm: cfg.limits for arm, cfg in self.arms.items()}

    def feeds_velocity(self, arm: str) -> bool:
        return False

    def motion_blockers(self):
        return ["PiPER hardware is controlled exclusively by AIO"]
