"""Reuse bimanual arm/gripper ordering and Home review. Check both complete paths before any dispatch."""

import numpy as np

from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.motion.planning import HomePlanningError
from pear.deploy.station.control.robots.piper.layout import FOLDED_STOP_TOLERANCE_RAD, LAYOUT
from pear.deploy.station.control.robots.piper.motion.actions import ArmQuantities, BimanualDelta
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperIKFailure
from pear.deploy.station.control.robots.yam.motion.planning import YAMPlanning


class PiperPlanning(YAMPlanning):
    @classmethod
    def check_home_bounds(cls, robot_config, move, start, offset):
        """Account for encoder error at the zero stops in both Home review and recheck."""
        if move is None:
            return super().check_home_bounds(robot_config, move, start, offset)

        limits = robot_config.joint_limits()
        limits.check_positions(start + offset, LAYOUT, limits.feedback_tolerance)
        projected = np.array(offset, dtype=float, copy=True)
        # J2 and J3 terminate exactly at opposite stops. A small outward error
        # at the starting hold need not persist past a stop. Keep the actual
        # measurements, command extrema and every other offset unchanged.
        tolerance = min(robot_config.position_tolerance, limits.feedback_tolerance) + limits.EPSILON
        # A nonzero hold can lag within normal tolerance. Preserve the stricter
        # folded-stop rule if the measured joint is already beyond the stop.
        measured = start + offset
        for arm in range(len(LAYOUT.arms)):
            j2 = arm * LAYOUT.coordinate_count + 1
            j3 = j2 + 1
            if (
                move.goal[j2] == 0
                and start[j2] > 0
                and measured[j2] >= -FOLDED_STOP_TOLERANCE_RAD
                and -tolerance <= projected[j2] < 0
            ):
                projected[j2] = 0
            if (
                move.goal[j3] == 0
                and start[j3] < 0
                and measured[j3] <= FOLDED_STOP_TOLERANCE_RAD
                and 0 < projected[j3] <= tolerance
            ):
                projected[j3] = 0
        super().check_home_bounds(robot_config, move, start, projected)

    @classmethod
    def checked_action(cls, robot_config, kinematics, observation, action):
        try:
            result = super().checked_action(robot_config, kinematics, observation, action)
        except PiperIKFailure as error:
            raise cls._checked_rejection(robot_config, kinematics, observation, action, error) from error
        try:
            cls.check_path(robot_config, observation, result.move)
        except CollisionError as error:
            rejection = UnreachablePoseError(str(error))
            rejection.collision = True
            raise rejection from error
        return result

    @classmethod
    def _checked_rejection(cls, config, kinematics, observation, action, error):
        """Preview a replacement from this hold. Never dispatch it or repeat a rejected gripper command."""
        reasons = error.arm_errors
        message = " ".join(f"{arm}_arm: {reason}." for arm, reason in reasons.items())
        deltas, _ = cls.action_parts(action)
        for replacements in error.candidates:
            parts = {"left_gripper": {"width": 0}, "right_gripper": {"width": 0}}
            for arm in LAYOUT.arms:
                delta = replacements.get(arm, deltas.get(arm))
                values = [*delta.delta_position_cm, *delta.delta_rpy_rad] if delta else [0.0] * 6
                parts[arm + "_arm"] = dict(zip(ArmQuantities.model_fields, values, strict=True))
            candidate = BimanualDelta.model_validate(parts)
            try:
                # Re-solve the exact numbers shown to the model, including the other arm's motion.
                plan = super().checked_action(config, kinematics, observation, candidate)
                if plan.move is None:
                    continue
                cls.check_path(config, observation, plan.move)
            except ValueError:
                continue
            same_xyz = all(d.delta_position_cm == deltas[arm].delta_position_cm for arm, d in replacements.items())
            label = "Same XYZ alternative" if same_xyz else "Partial move"
            rejection = UnreachablePoseError(f"{message} {label} (path checked, not executed).")
            rejection.suggested_action = candidate.model_dump(exclude={"type"})
            break
        else:
            rejection = UnreachablePoseError(f"{message} No path-checked alternative found.")
        rejection.arm_errors = reasons
        return rejection

    @classmethod
    def checked_home(cls, control_config, robot_config, observation, side, opens_grippers):
        plan, move = super().checked_home(control_config, robot_config, observation, side, opens_grippers)
        cls.check_home_path(robot_config, observation, move)
        return {**plan, "collision_checked": True}, move

    @classmethod
    def recheck_home_move(cls, robot_config, observation, move):
        super().recheck_home_move(robot_config, observation, move)
        cls.check_home_path(robot_config, observation, move)

    @classmethod
    def check_home_path(cls, config, observation, move):
        try:
            cls.check_path(config, observation, move)
        except CollisionError as error:
            raise HomePlanningError(str(error)) from error

    @staticmethod
    def check_path(config, observation, move):
        checker = CollisionChecker(config.geometry)
        checker.check(observation["joint_positions"])
        if move is not None:
            checker.check_move(move)
