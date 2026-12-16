from __future__ import annotations

import math
import re
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from omegaconf import MISSING

from pear.deploy.station.control.joint.config import ConfigSection, Limits, RobotConfig
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.yam.config import YAMHomeConfig

# v188 SDK bounds intersected with those of the six revolute joints in the supplied URDF.
LOWER = np.array([-2.6179938, 0, -2.9670597, -1.7453292, -1.221730, -2.0943951])
UPPER = np.array([2.6179938, 3.1415926, 0, 1.7453292, 1.221730, 2.0943951])


@dataclass
class ServiceConfig(ConfigSection):
    backend: str = "socketcan"
    socket_path: str | None = None
    persistent_connection: bool = True
    auto_enable: bool = False
    auto_resume: bool = False
    control_hz: int = 50
    lease_s: float = 0.5

    def __post_init__(self):
        super().__post_init__()
        if self.socket_path is not None and (not self.socket_path or not self.socket_path.endswith(".sock")):
            raise ValueError("Use a .sock file inside a private directory")
        if self.backend not in ("socketcan", "simulated"):
            raise ValueError("Expected socketcan or simulated backend")
        if self.auto_enable or self.auto_resume or not self.persistent_connection:
            raise ValueError("Requires persistent service, explicit enable and explicit resume")
        self.check_range("control_hz", above=0, at_most=100)
        self.check_range("lease_s", at_least=0.2, at_most=1)


@dataclass
class ArmConfig(ConfigSection):
    channel: str = MISSING
    adapter_serial: str | None = None
    adapter_bus_info: str | None = None
    firmware_version: str = "S-V1.8-8"
    joint_speed_percent: int = 100
    joint_offsets: list[float] = MISSING
    gripper_max_m: float = 0.1
    gripper_force_n: float = 1
    limits: Limits = MISSING

    def __post_init__(self):
        super().__post_init__()
        self.check_length("joint_offsets", 6)
        self.check_range("joint_offsets", at_least=-0.2, at_most=0.2)
        self.check_range("joint_speed_percent", at_least=1, at_most=100)
        self.check_range("gripper_force_n", at_least=0.5, at_most=3)
        self.check_range("gripper_max_m", above=0, at_most=0.1)
        if not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]{0,14}", self.channel):
            raise ValueError("Invalid SocketCAN channel")
        if self.adapter_bus_info is not None and not re.fullmatch(r"\d+-\d+(?:\.\d+)*:\d+\.\d+", self.adapter_bus_info):
            raise ValueError("Expected the USB interface bus-info, including its interface suffix")
        if self.firmware_version != "S-V1.8-8":
            raise ValueError("Only S-V1.8-8 firmware is supported")
        self.limits.check_lengths(7)
        lower, upper = np.array(self.limits.lower_bounds), np.array(self.limits.upper_bounds)
        if np.any(lower[:6] < np.maximum(LOWER, LOWER + self.joint_offsets)) or np.any(
            upper[:6] > np.minimum(UPPER, UPPER + self.joint_offsets)
        ):
            raise ValueError("Piper limits exceed the URDF or offset-corrected SDK bounds")
        if lower[6] != 0 or upper[6] != 1:
            raise ValueError("Piper limits must include full gripper travel [0, 1]")

    @property
    def has_identity(self):
        return bool((self.adapter_serial or "").strip() or self.adapter_bus_info)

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
    serial: str = MISSING
    role: str = MISSING
    fps: int = 30
    exposure: float | None = None
    gain: float | None = None
    rotate_deg: int = 0
    crop: CameraCrop | None = None

    def __post_init__(self):
        super().__post_init__()
        if self.rotate_deg not in (0, 90, 180, 270) or self.fps not in (30, 60):
            raise ValueError("Invalid RealSense rotation or frame rate")
        self.check_range("exposure", above=0)
        self.check_range("gain", at_least=0)
        if self.gain is not None and self.exposure is None:
            raise ValueError("Manual gain requires manual exposure")
        if c := self.crop:
            w, h = (480, 640) if self.rotate_deg in (90, 270) else (640, 480)
            if not (0 <= c.x_offset < c.x_offset + c.width <= w and 0 <= c.y_offset < c.y_offset + c.height <= h):
                raise ValueError("Crop outside rotated camera frame")


@dataclass
class CartesianGeometry(ConfigSection):
    base_spacing_m: float | None = None
    workspace_z_min_m: float | None = None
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

    def require_geometry(self):
        missing = [key for key in ("base_spacing_m", "workspace_z_min_m") if getattr(self, key) is None]
        if missing:
            raise ValueError("Measure the missing geometry fields first: " + ", ".join(missing))


@dataclass
class PiperHomeConfig(YAMHomeConfig):
    pass


@dataclass
class PiperConfig(RobotConfig):
    LAYOUT = LAYOUT
    RELATIVE_PATH_KEYS = ("hardware_service.socket_path",)
    hardware_service: ServiceConfig = MISSING
    arms: dict[str, ArmConfig] = MISSING
    geometry: CartesianGeometry = MISSING
    cameras: list[CameraConfig] = MISSING
    home: PiperHomeConfig | None = None
    gripper_contact_confirm_s: float = 0.25
    gripper_contact_effort_ratio: float = 0.0

    def __post_init__(self):
        super().__post_init__()
        if self.home is None or set(self.arms) != set(LAYOUT.arms):
            raise ValueError("Both arms and zero Home are required")
        self.check_range("gripper_contact_confirm_s", above=0)
        self.check_range("gripper_contact_effort_ratio", at_least=0, at_most=1)
        if sorted(c.role for c in self.cameras) != ["left", "right", "top"]:
            raise ValueError("Expected left, right and top cameras")
        if len({c.serial for c in self.cameras}) != 3 or not all(c.serial.strip() for c in self.cameras):
            raise ValueError("Duplicate or missing camera serial")
        left, right = self.arms["left"], self.arms["right"]
        if left.channel == right.channel or (left.adapter_serial and left.adapter_serial == right.adapter_serial):
            raise ValueError("Duplicate CAN channel or adapter serial")
        if left.adapter_bus_info and left.adapter_bus_info == right.adapter_bus_info:
            raise ValueError("Duplicate CAN USB bus-info")
        for arm, arm_cfg in self.arms.items():
            home_pose = self.home.arm_pose(arm)
            for value, lo, hi in zip(home_pose, arm_cfg.limits.lower_bounds, arm_cfg.limits.upper_bounds):
                if not lo <= value <= hi:
                    raise ValueError(f"{arm}: home pose must lie inside configured position bounds")

    def arm_limits(self):
        return {arm: cfg.limits for arm, cfg in self.arms.items()}

    def feeds_velocity(self, arm: str) -> bool:
        return False

    def motion_blockers(self) -> list[str]:
        blockers = []
        if key := self.first_placeholder():
            blockers.append(f"{key} is a placeholder")
        if self.hardware_service.backend == "socketcan":
            for arm, cfg in self.arms.items():
                if not cfg.has_identity:
                    blockers.append(f"arms.{arm}.adapter_serial or adapter_bus_info is required")
        try:
            self.geometry.require_geometry()
        except ValueError as error:
            blockers.append(str(error))
        return blockers
