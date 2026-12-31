"""Check both paths before submitting a bimanual action to AIO."""

from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.robots.piper.motion.actions import ArmQuantities, BimanualDelta
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperIKFailure
from pear.deploy.station.control.robots.yam.layout import LAYOUT
from pear.deploy.station.control.robots.yam.motion.planning import YAMPlanning


class PiperPlanning(YAMPlanning):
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

    @staticmethod
    def check_path(config, observation, move):
        checker = CollisionChecker(config.geometry)
        checker.check(observation["joint_positions"])
        if move is not None:
            checker.check_move(move)
