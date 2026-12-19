from dataclasses import replace

import numpy as np
import pytest

from pear.deploy.station.control.joint.trajectory import JointMove
from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.robots.piper.commands.accuracy_check import PiperAccuracyCheck
from pear.deploy.station.control.robots.piper.formats import BIMANUAL_POSE
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.motion.actions import BimanualDelta, CartesianDelta
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
from pear.deploy.station.control.robots.piper.motion.planning import PiperPlanning
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.yam.formats import BIMANUAL_POSE as ORIGINAL
from piper_rigs import HOME, simulation
from stand_in_clients import DemonstrationActions


@pytest.fixture(scope="module")
def kinematics():
    return PiperKinematics(PiperRobot(simulation()).robot_config)


def delta(side, xyz, angles=(0, 0, 0)):
    return CartesianDelta(side=side, delta_position_cm=list(xyz), delta_rpy_rad=list(angles))


def test_visual_joint_angles_mount_and_gripper_opening(kinematics):
    config = kinematics.robot_config
    kin = PiperKinematics(replace(config, geometry=replace(config.geometry, flange_roll_offset_rad=0.4)))
    joints = [0.3, 0.4, -0.5, 0.6, 0.7, -0.8]
    view = kin.arm_view("right", [*joints, 0.25])
    assert view["joints_rad"] == joints
    assert view["mount_rad"] == 0.4
    assert view["opening_m"] == pytest.approx(0.025)
    np.testing.assert_allclose(view["tcp"], kin.pose("right", joints))
    np.testing.assert_allclose(view["points"][-1], kin.data.oMi[6].translation + [0, -0.3, 0])


def test_zero_pose_uses_measured_convention_and_bimanual_schema(kinematics):
    result = kinematics.quantities(HOME).model_dump()
    assert result["left_arm"] == dict(x=19.8, y=30.0, z=22.6, roll=-1.66, pitch=0.0, yaw=1.57)
    assert result["right_arm"] == result["left_arm"] | {"y": -30.0}
    assert result["left_gripper"] == result["right_gripper"] == {"width": 10.0}
    assert BIMANUAL_POSE == replace(
        ORIGINAL, environment_prompt=BIMANUAL_POSE.environment_prompt, result_feedback=BIMANUAL_POSE.result_feedback
    )
    assert "-1.66" in BIMANUAL_POSE.environment_prompt
    pose = kinematics.pose("left", HOME[:6])
    np.testing.assert_allclose(pose[:3, 3], [0.198093, 0.30, 0.225598], atol=1e-6)
    np.testing.assert_allclose(pose[:3, 0], [0, 1, 0], atol=1e-6)


@pytest.mark.parametrize("side", LAYOUT.arms)
@pytest.mark.parametrize("xyz,angles", [((0, 0, 5), (0, 0, 0)), ((5, 0, 5), (0, 0, 0)), ((10, 0, 10), (0.3, 0, 0))])
def test_zero_start_reaches_increments_from_unrounded_pose(kinematics, side, xyz, angles):
    start = np.array(HOME)
    initial = kinematics.pose(side, HOME[:6])
    goal = kinematics.joint_target(start, {side: delta(side, xyz, angles)})
    q = LAYOUT.split(goal)[side]
    actual = kinematics.pose(side, q)
    orientation = kinematics.pin.rpy.rpyToMatrix(*(kinematics.matrix_to_rpy(initial[:3, :3]) + angles))
    assert np.linalg.norm(actual[:3, 3] - initial[:3, 3] - np.array(xyz) / 100) < 0.0005
    assert np.linalg.norm(kinematics.pin.log3(actual[:3, :3] @ orientation.T)) < 0.005
    lo, hi = kinematics.robot_config.arms[side].task_bounds
    assert np.all(lo <= q[:6]) and np.all(q[:6] <= hi) and q[6] == 1
    assert np.max(np.abs(q[3:6])) <= kinematics.MAX_WRIST_CHANGE_RAD
    assert tuple(start) == HOME
    cfg = kinematics.robot_config
    CollisionChecker(cfg.geometry).check_move(JointMove.build(start, goal, cfg.joint_limits(), LAYOUT))
    back = kinematics.joint_target(goal, {side: delta(side, -np.array(xyz), -np.array(angles))})
    np.testing.assert_array_equal(back, start)


def test_right_arm_grasp_uses_full_j5_range(kinematics):
    # Recorded approach to the apple, with a target beyond the former 1.19 rad cap.
    start = np.array(HOME)
    start[7:13] = [0.10932742, 1.21789075, -0.96445149, -0.03488913, 1.14619263, 0.12248721]
    action = delta("right", [0, 8, -5], [0.26, 0, 0])
    target = kinematics.target_pose(start[7:], action)
    goal = kinematics.joint_target(start, {"right": action})
    actual = kinematics.pose("right", goal[7:])
    cfg = kinematics.robot_config
    assert 1.19 < goal[11] <= cfg.arms["right"].limits.upper_bounds[4]
    assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) <= cfg.geometry.position_residual_m
    assert kinematics.rotation_distance(actual[:3, :3], target[:3, :3]) <= cfg.geometry.rotation_residual_rad
    CollisionChecker(cfg.geometry).check_move(JointMove.build(start, goal, cfg.joint_limits(), LAYOUT))


def test_noop_at_boundary_and_both_arms_report_unreachable(kinematics):
    start = np.array(HOME)
    np.testing.assert_array_equal(kinematics.joint_target(start, {"left": delta("left", [0, 0, 0])}), start)
    with pytest.raises(UnreachablePoseError) as error:
        kinematics.joint_target(
            start, {"left": delta("left", [0, 0, 0], [1.57, 0, 0]), "right": delta("right", [0, 0, -50])}
        )
    assert all(item in str(error.value) for item in ("left", "right", "%"))


def test_strict_by_default_and_explicit_tilt_is_bounded(kinematics):
    cfg = kinematics.robot_config
    assert cfg.geometry.max_tilt_adjustment_rad == 0
    geometry = replace(cfg.geometry, max_tilt_adjustment_rad=np.deg2rad(5))
    flexible = PiperKinematics(replace(cfg, geometry=geometry))
    start = np.array(HOME)
    exact = delta("left", [10, 0, 10], [0.95, 0, 0])
    np.testing.assert_array_equal(kinematics._solve_arm(start, exact), flexible._solve_arm(start, exact))

    request = delta("left", [10, 0, 10], [1, 0, 0])
    with pytest.raises(UnreachablePoseError, match="J5 upper limit") as rejection:
        kinematics.joint_target(start, {"left": request})
    assert "Same XYZ alternative" in str(rejection.value) and "IK sample" in str(rejection.value)
    target = kinematics.target_pose(start[:6], request)
    goal = flexible._solve_arm(start, request)
    actual = kinematics.pose("left", goal)
    error = kinematics.rotation_distance(actual[:3, :3], target[:3, :3])
    assert geometry.rotation_residual_rad < error <= geometry.max_tilt_adjustment_rad
    assert np.linalg.norm(actual[:3, 3] - target[:3, 3]) <= cfg.geometry.position_residual_m
    yaw = kinematics.matrix_to_rpy(actual[:3, :3])[2]
    assert yaw == pytest.approx(kinematics.matrix_to_rpy(target[:3, :3])[2], abs=cfg.geometry.rotation_residual_rad)
    assert np.max(np.abs(goal[3::2])) <= kinematics.MAX_WRIST_CHANGE_RAD
    with pytest.raises(UnreachablePoseError, match="J5 upper limit") as exc:
        flexible.joint_target(start, {"left": delta("left", [10, 0, 10], [1.06, 0, 0])})
    assert "Same XYZ" in str(exc.value) and "IK sample" in str(exc.value)
    assert "at most" not in str(exc.value)


def test_pure_rotation_is_strict_even_at_wrist_limit(kinematics):
    start = np.array(HOME)
    start[:6] = kinematics._solve_arm(start, delta("left", [10, 0, 10], [0.95, 0, 0]))
    with pytest.raises(UnreachablePoseError, match="J5"):
        kinematics._solve_arm(start, delta("left", [0, 0, 0], [0.04, 0, 0]))


def test_tilt_solution_is_rejected_if_path_hits_an_obstacle(kinematics):
    cfg = kinematics.robot_config
    geometry = replace(
        cfg.geometry, max_tilt_adjustment_rad=np.deg2rad(5), obstacles=[[0.298, 0.30, 0.326, 0.012, 0.012, 0.012]]
    )
    cfg = replace(cfg, geometry=geometry)
    observation = {
        "joint_positions": HOME,
        "control_snapshot": {"arms": LAYOUT.arms, "targets": LAYOUT.split(HOME)},
    }
    action = delta("left", [10, 0, 10], [1, 0, 0])
    with pytest.raises(UnreachablePoseError, match="obstacle0") as exc:
        PiperPlanning.checked_action(cfg, PiperKinematics(cfg), observation, action)
    assert exc.value.collision


def test_high_approach_from_home_and_checked_ik_retry(kinematics):
    cfg = kinematics.robot_config
    observation = {"joint_positions": HOME, "control_snapshot": {"arms": LAYOUT.arms, "targets": LAYOUT.split(HOME)}}
    # Recorded first approach to the orange. Turning straight down at hover height hits J5.
    with pytest.raises(UnreachablePoseError, match="J5 upper limit") as exc:
        PiperPlanning.checked_action(cfg, kinematics, observation, delta("right", [12, 14, 5], [1.66, 0, 0]))
    suggested = BimanualDelta.model_validate(exc.value.suggested_action)
    assert suggested.right_arm.pitch < 0 and 1 < suggested.right_arm.roll < 1.66
    for action in (suggested, delta("right", [12, 14, 5], [0.87, 0, 0])):
        plan = PiperPlanning.checked_action(cfg, kinematics, observation, action)
        assert plan.gripper_request is None
        shift = kinematics.pose("right", plan.move.goal[7:]) - kinematics.pose("right", HOME[7:])
        np.testing.assert_allclose(shift[:3, 3], [0.12, 0.14, 0.05], atol=cfg.geometry.position_residual_m)


def test_ik_retry_checks_both_arms_together_and_omits_blocked_paths(kinematics):
    cfg = kinematics.robot_config
    observation = {"joint_positions": HOME, "control_snapshot": {"arms": LAYOUT.arms, "targets": LAYOUT.split(HOME)}}
    parts = DemonstrationActions.bimanual_pose(10)
    for arm in LAYOUT.arms:
        parts[arm + "_arm"].update(x=10, roll=1)
    action = BimanualDelta.model_validate(parts)
    with pytest.raises(UnreachablePoseError) as failure:
        PiperPlanning.checked_action(cfg, kinematics, observation, action)
    suggestion = BimanualDelta.model_validate(failure.value.suggested_action)
    assert suggestion.left_arm.roll < 1 and suggestion.right_arm.roll < 1
    PiperPlanning.checked_action(cfg, kinematics, observation, suggestion)

    # Only the left path is blocked. Neither tilt nor the shorter IK sample may be offered.
    obstacle = [0.298, 0.30, 0.326, 0.012, 0.012, 0.012]
    blocked = replace(cfg, geometry=replace(cfg.geometry, obstacles=[obstacle]))
    with pytest.raises(UnreachablePoseError, match="J5 upper limit") as failure:
        PiperPlanning.checked_action(blocked, PiperKinematics(blocked), observation, action)
    assert not getattr(failure.value, "suggested_action", None)


def test_fraction_search_finds_a_second_reachable_interval():
    def probe(fraction):
        if not (fraction <= 0.39 or 0.64 <= fraction <= 0.98):
            raise UnreachablePoseError()

    assert PiperKinematics.reachable_fraction(probe) == 0.98


def test_full_path_rejects_midway_contact_with_clear_endpoints(kinematics):
    cfg = kinematics.robot_config
    geometry = replace(cfg.geometry, obstacles=[[0.195, 0.3, 0.225, 0.02, 0.02, 0.02]])
    checker = CollisionChecker(geometry)
    start, end = np.array(HOME), np.array(HOME)
    start[0], end[0] = -0.8, 0.8
    checker.check(start)
    checker.check(end)
    with pytest.raises(CollisionError, match="obstacle0"):
        checker.check_move(JointMove.build(start, end, cfg.joint_limits(), LAYOUT))


def test_clearance_includes_arm_bodies_table_and_cameras(kinematics):
    geometry = replace(kinematics.robot_config.geometry, wrist_boxes={})
    assert geometry.unmodeled_wrist_cameras == ["left", "right"]
    checker = CollisionChecker(geometry)
    checker.check(HOME)
    assert not any(obj.name.endswith(".camera") for obj in checker.boxes.geometryObjects)
    sag = [0, -0.03632, 0.03742, 0.06484, 0.41331, 0, 0.997, *HOME[7:]]
    with pytest.raises(CollisionError, match="left.shoulder and left.pitch"):
        checker.check(sag)
    checker = CollisionChecker(replace(geometry, base_spacing_m=0.08))
    with pytest.raises(CollisionError, match="right"):
        checker.check(HOME)
    checker = CollisionChecker(replace(geometry, workspace_z_min_m=0.21))
    with pytest.raises(CollisionError, match="table"):
        checker.check(HOME)
    oversized = {**geometry.wrist_boxes, "left": [0.0, -0.45, 0.0, 0.15, 0.45, 0.1]}
    with pytest.raises(CollisionError, match="camera"):
        CollisionChecker(replace(geometry, wrist_boxes=oversized)).check(HOME)


@pytest.mark.parametrize("side", LAYOUT.arms)
def test_six_accuracy_stops_preflight_without_other_arm_motion(kinematics, side):
    poses = PiperAccuracyCheck.plan(kinematics.robot_config, side, HOME)
    assert len(poses) == 6
    other = "left" if side == "right" else "right"
    assert all(p["duration_s"] > 0 and p["target"][other] == HOME[:7] for p in poses)


def test_return_via_checks_both_legs_around_a_center_camera_mast(kinematics):
    geometry = replace(
        kinematics.robot_config.geometry,
        base_spacing_m=0.618,
        wrist_boxes={side: [-0.055, 0, 0.065, 0.19, 0.28, 0.21] for side in LAYOUT.arms},
        obstacles=[[-0.055, 0.010, 0.325, 0.33, 0.28, 0.95]],
    )
    cfg = replace(kinematics.robot_config, geometry=geometry)
    for via in (None, 1, 5):
        with pytest.raises(CollisionError, match="obstacle0"):
            PiperAccuracyCheck.plan(cfg, "left", HOME, return_via=via)
    stops = PiperAccuracyCheck.plan(cfg, "left", HOME, return_via=2)
    assert len(stops) == 6
    assert PiperAccuracyCheck.return_targets(stops, HOME, 2) == [stops[1]["target"], LAYOUT.split(HOME)]
    for bad in (0, 6, -1, True):
        with pytest.raises(ValueError, match="waypoint"):
            PiperAccuracyCheck.return_targets(stops, HOME, bad)
    # A waypoint on the way back cannot excuse an invalid outbound path.
    blocked = replace(geometry, obstacles=[*geometry.obstacles, [0.445, 0, 0.12, 0.36, 1, 0.26]])
    with pytest.raises(CollisionError, match="obstacle1"):
        PiperAccuracyCheck.plan(replace(cfg, geometry=blocked), "left", HOME, return_via=2)


def test_zero_to_top_grasp_rotates_the_pinch_axis_without_moving_the_contact_center(kinematics):
    cfg = kinematics.robot_config
    checker = CollisionChecker(cfg.geometry)
    q = np.array(HOME)
    for xyz, rpy, pinch in [([10, 0, -15], [1.66, 0, 0], [0, 1, 0]), ([0, 0, 0], [0, 0, -1.57], [1, 0, 0])]:
        q_next = kinematics.joint_target(q, {side: delta(side, xyz, rpy) for side in LAYOUT.arms})
        checker.check_move(JointMove.build(q, q_next, cfg.joint_limits(), LAYOUT))
        for side in LAYOUT.arms:
            before = kinematics.pose(side, LAYOUT.split(q)[side])
            after = kinematics.pose(side, LAYOUT.split(q_next)[side])
            np.testing.assert_allclose(after[:3, 3] - before[:3, 3], np.array(xyz) / 100, atol=0.0005)
            np.testing.assert_allclose(after[:3, 0], pinch, atol=0.005)
            np.testing.assert_allclose(-after[:3, 2], [0, 0, -1], atol=0.005)
        q = q_next
