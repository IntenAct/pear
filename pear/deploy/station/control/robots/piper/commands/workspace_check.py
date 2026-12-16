"""Reproducible zero-start planning probes, never a hardware client."""

from pear.deploy.station.control.joint.trajectory import JointMove
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.motion.actions import CartesianDelta
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics


def workspace_check(config):
    kinematics = PiperKinematics(config)
    checker = CollisionChecker(config.geometry)
    start = LAYOUT.vector(LAYOUT.join({arm: config.home.arm_pose(arm) for arm in LAYOUT.arms}))
    checker.check(start)
    cases = []
    for side in LAYOUT.arms:
        for xyz, rpy in [
            ([0, 0, 5], [0, 0, 0]),
            ([5, 0, 5], [0, 0, 0]),
            ([10, 0, 10], [0.3, 0, 0]),
            ([5, 0, 0], [0, 0, 0]),
            ([0, 0, -5], [0, 0, 0]),
            ([0, 0, 0], [1.57, 0, 0]),
            ([5, 2, 5], [0, 0, 0.1]),
            ([5, -2, 5], [0, 0, -0.1]),
        ]:
            delta = CartesianDelta(side=side, delta_position_cm=xyz, delta_rpy_rad=rpy)
            case = delta.model_dump()
            try:
                goal = kinematics.joint_target(start, {side: delta})
                move = JointMove.build(start, goal, config.joint_limits(), LAYOUT)
                checker.check_move(move)
                case.update(reachable=True, goal=LAYOUT.split(goal)[side], duration_s=move.duration_s)
                target = kinematics.target_pose(LAYOUT.split(start)[side], delta)
                adjustment = kinematics.tilt_adjustment(target, kinematics.pose(side, case["goal"]))
                if adjustment:
                    case["adjustment"] = adjustment
            except ValueError as error:
                case.update(reachable=False, reason=str(error))
            cases.append(case)
    return {"home": kinematics.quantities(start).model_dump(), "cases": cases}
