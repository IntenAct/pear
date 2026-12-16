"""Convert surveyed millimetres into a candidate station file without connecting to the robot."""

import math
import os
from dataclasses import replace
from pathlib import Path

from pear.deploy.station.control.commands import RobotCommand


def number(value, key):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{key} must be a finite number in mm")
    return float(value)


def box(bounds, key):
    if not isinstance(bounds, list) or len(bounds) != 6:
        raise ValueError(f"{key} requires [xmin, xmax, ymin, ymax, zmin, zmax] in mm")
    lo = [number(v, key) for v in bounds[::2]]
    hi = [number(v, key) for v in bounds[1::2]]
    if any(a >= b for a, b in zip(lo, hi)):
        raise ValueError(f"{key} requires min < max on each axis")
    return [(a + b) / 2000 for a, b in zip(lo, hi)] + [(b - a) / 1000 for a, b in zip(lo, hi)]


def survey(values, geometry):
    required = {"base_spacing_mm", "table_z_mm", "clearance_mm", "obstacles_mm"}
    if not isinstance(values, dict) or not required <= set(values) <= required | {"wrist_bounds_mm"}:
        raise ValueError(
            "Expected base_spacing_mm, table_z_mm, clearance_mm, obstacles_mm and optional wrist_bounds_mm"
        )
    wrists = values.get("wrist_bounds_mm", {})
    if not isinstance(wrists, dict) or set(wrists) - {"left", "right"} or not isinstance(values["obstacles_mm"], list):
        raise ValueError("Expected optional left/right wrist bounds and a list of additional obstacles")
    missing = [key for key in ("base_spacing_mm", "table_z_mm", "clearance_mm") if values[key] is None]
    if missing:
        raise ValueError("Missing measurements: " + ", ".join(missing))

    gap = number(values["clearance_mm"], "clearance_mm")
    if gap < 0:
        raise ValueError("clearance_mm cannot be negative")
    extra = [box(bounds, f"obstacles_mm[{i}]") for i, bounds in enumerate(values["obstacles_mm"])]
    dimensions = {
        "base_spacing_m": number(values["base_spacing_mm"], "base_spacing_mm") / 1000,
        "workspace_z_min_m": (number(values["table_z_mm"], "table_z_mm") + gap) / 1000,
        "wrist_boxes": {
            **geometry.wrist_boxes,
            **{side: box(bounds, f"wrist_bounds_mm.{side}") for side, bounds in wrists.items() if bounds is not None},
        },
        "obstacles": [*geometry.obstacles, *extra],
    }
    replace(geometry, **dimensions).require_geometry()
    return dimensions


class Calibrate(RobotCommand):
    NAME = "calibrate"
    HELP = "Convert measured mm into geometry and check zero Home offline. No control or CAN access."

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--measurements", required=True, type=Path, help="Completed measurements.example.yaml")
        parser.add_argument("--output", type=Path, help="New station YAML beside the original. Never overwritten.")

    def run(self):
        from omegaconf import OmegaConf

        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker
        from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics

        args = self.args
        original = self.new_robot(ActionMode.JOINT).robot_config
        values = OmegaConf.to_container(OmegaConf.load(args.measurements), resolve=False)
        dimensions = survey(values, original.geometry)
        config = replace(original, geometry=replace(original.geometry, **dimensions))
        home = config.LAYOUT.join({side: config.home.arm_pose(side) for side in config.LAYOUT.arms})
        CollisionChecker(config.geometry).check(home)
        state = PiperKinematics(config).quantities(home).model_dump()
        result = {"geometry": dimensions, "home": state, "motion_blockers": config.motion_blockers()}
        if args.output:
            if args.overrides or args.output.parent.resolve() != args.config.parent.resolve():
                raise ValueError("Save beside the original without command-line overrides to keep relative paths valid")
            site = OmegaConf.merge(OmegaConf.load(args.config), {"robot": {"geometry": dimensions}})
            body = OmegaConf.to_yaml(site, resolve=False)
            fd = os.open(args.output, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
            with os.fdopen(fd, "w") as output:
                output.write(body)
            result["candidate"] = str(args.output)
        return result
