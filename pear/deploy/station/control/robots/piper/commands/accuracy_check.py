"""A slow single-arm sweep. External metrology and encoder tracking are reported separately."""

import json
import time
from pathlib import Path

from pear.deploy.station.control.commands import RobotCommand


class PiperAccuracyCheck(RobotCommand):
    NAME = "accuracy-check"
    HELP = "Plan six stops for one arm. --yes moves it. --measurements scores independently measured TCP positions"
    MOVES_ROBOT = HAS_DRY_RUN = True
    POSES = (
        (0.0, 0.10, -0.19, 0.0, 0.092, 0.0),
        (0.0, 0.47, -0.176, 0.0, -0.293, 0.0),
        (0.0, 0.74, -0.40, 0.0, -0.135, 0.0),
        (0.0, 1.12, -1.34, 0.0, 0.30, 0.0),
        (0.0, 0.90, -0.80, 0.0, 0.20, 0.40),
        (-0.15, 1.0, -1.0, 0.12, 0.4, 0.0),
    )

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--side", required=True, choices=("left", "right"))
        parser.add_argument("--yes", action="store_true")
        parser.add_argument("--dwell-s", type=float, default=0.0, help="Additional seconds at each settled pose")
        parser.add_argument(
            "--return-via",
            type=int,
            choices=range(1, len(cls.POSES)),
            help="Revisit a numbered stop before returning to the start",
        )
        parser.add_argument("--measurements", type=Path, help="JSON array of six station-frame [x,y,z] rows in meters")

    @staticmethod
    def return_targets(goals, start, via):
        from pear.deploy.station.control.robots.piper.layout import LAYOUT

        targets = []
        if via is not None:
            if type(via) is not int or not 1 <= via < len(goals):
                raise ValueError("Return waypoint must be an earlier stop")
            targets.append(goals[via - 1]["target"])
        return [*targets, LAYOUT.split(start)]

    @classmethod
    def plan(cls, cfg, side, start, *, return_via=None):
        from pear.deploy.station.control.joint.trajectory import JointMove
        from pear.deploy.station.control.robots.piper.layout import LAYOUT
        from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker
        from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics

        checker = CollisionChecker(cfg.geometry)
        k = PiperKinematics(cfg)
        goals = []
        origin = LAYOUT.vector(start)
        for q in cls.POSES:
            joint = list(q)
            if side == "right":
                joint[0] *= -1
            target = LAYOUT.split(origin)
            target[side] = (*joint, target[side][6])
            move = JointMove.build(
                origin,
                LAYOUT.join(target),
                cfg.joint_limits(),
                LAYOUT,
                caps=cfg.home.limits,
                speed_scale=cfg.home.speed_scale,
            )
            checker.check_move(move)
            goals.append(
                {"target": target, "tcp_m": k.pose(side, joint)[:3, 3].tolist(), "duration_s": move.duration_s}
            )
            origin = move.goal
        # Check every return leg before leaving the start. Never change the route after dispatch.
        for target in cls.return_targets(goals, start, return_via):
            move = JointMove.build(
                origin,
                LAYOUT.join(target),
                cfg.joint_limits(),
                LAYOUT,
                caps=cfg.home.limits,
                speed_scale=cfg.home.speed_scale,
            )
            checker.check_move(move)
            origin = move.goal
        return goals

    def run(self):
        import numpy as np

        from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.layout import LAYOUT
        from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
        from pear.deploy.station.control.robots.piper.robot import PiperRobot

        side = self.args.side
        if not 0 <= self.args.dwell_s <= 60:
            raise ValueError("Expected 0 to 60 seconds of additional dwell per pose")
        robot = PiperRobot(self.load_config(), action_mode=ActionMode.JOINT, sides=(side,))
        cfg = robot.robot_config
        start = LAYOUT.join({arm: cfg.home.arm_pose(arm) for arm in LAYOUT.arms})
        via = self.args.return_via
        goals = self.plan(cfg, side, start, return_via=via)
        result = {
            "side": side,
            "dry_run": not self.args.yes,
            "poses": goals,
            "return_via": via,
            "return_targets": self.return_targets(goals, start, via),
            "external_accuracy_passed": None,
        }
        if self.args.measurements:
            if self.args.yes:
                raise ValueError("Score measurements separately from motion")
            samples = np.asarray(json.loads(self.args.measurements.read_text()), dtype=object)
            if samples.shape != (len(goals), 3) or any(type(s) not in (float, int) for s in samples.flat):
                raise ValueError("Expected six finite measured XYZ rows")
            samples = samples.astype(float)
            if not np.isfinite(samples).all():
                raise ValueError("Expected six finite measured XYZ rows")
            error_mm = 1000 * np.linalg.norm(samples - [g["tcp_m"] for g in goals], axis=1)
            result.update(
                external_error_mm=error_mm.tolist(),
                median_mm=float(np.median(error_mm)),
                max_mm=float(error_mm.max()),
                # Subtracting two station-frame coordinates can cost a few ULPs at the limits.
                external_accuracy_passed=bool(np.median(error_mm) <= 3 + 1e-9 and error_mm.max() <= 6 + 1e-9),
            )
        if self.args.yes:
            k = PiperKinematics(cfg)
            with robot:
                loop = robot.control_loop
                snapshot = robot.wait_settled(5)
                start = SnapshotCheck.target_vector(snapshot)
                goals = self.plan(cfg, side, start, return_via=via)
                result["poses"] = goals
                result["return_targets"] = self.return_targets(goals, start, via)
                for goal in goals:
                    loop.move(goal["target"], speed_scale=cfg.home.speed_scale, caps=cfg.home.limits)
                    reading = robot.wait_settled(40)
                    if not reading["arrival"]["reached"] or reading["motion"]["end_reason"] != "finished":
                        raise RuntimeError("Accuracy move interrupted or outside arrival tolerance")
                    goal["settled_unix_s"] = time.time()
                    if self.args.dwell_s:
                        time.sleep(self.args.dwell_s)
                        after = loop.snapshot()
                        if after["generation"] != reading["generation"] or not after["arrival"]["reached"]:
                            raise RuntimeError("Accuracy hold interrupted during measurement")
                        reading = after
                    goal["departing_unix_s"] = time.time()
                    xyz = k.pose(side, reading["arms"][side]["position"])[:3, 3]
                    goal["encoder_tracking_error_mm"] = float(np.linalg.norm(xyz - goal["tcp_m"]) * 1000)
                for target in result["return_targets"]:
                    loop.move(target, speed_scale=cfg.home.speed_scale, caps=cfg.home.limits)
                    final = robot.wait_settled(40)
                    if not final["arrival"]["reached"] or final["motion"]["end_reason"] != "finished":
                        raise RuntimeError("Accuracy return interrupted or outside arrival tolerance")
                result["returned"] = True
        return result
