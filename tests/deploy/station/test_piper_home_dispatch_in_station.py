"""Regression cases from the station log. No hardware, sockets or control threads."""

import io
import threading
import time
from unittest.mock import Mock

import pytest

from pear.deploy.station.control.joint.action_guard import ActionGuard
from pear.deploy.station.control.motion.planning import HomePlanningError
from pear.deploy.station.control.robots.piper.layout import BOTH_ARMS, LAYOUT
from pear.deploy.station.control.robots.piper.motion.planning import PiperPlanning
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.piper.service.client import RemoteControlLoop
from pear.deploy.station.control.robots.piper.service.protocol import Connection, HoldNotSettled, encode
from pear.deploy.station.control.robots.piper.service.server import PiperHardwareService
from pear.deploy.station.control.schemas import ControlState
from pear.deploy.station.exceptions import OperatorPaused

HOME = (0.0,) * 6 + (1.0,)


@pytest.fixture
def robot():
    return PiperRobot(
        PiperRobot.load_config(
            PiperRobot.CONFIG_PATH.with_name("station.example.yaml"),
            ["robot.geometry.base_spacing_m=0.618", "robot.geometry.workspace_z_min_m=-0.01"],
        )
    )


@pytest.fixture
def turn37():
    targets = {
        "left": HOME,
        "right": (0.356575056, 2.238721926, -1.772536501, 0.000033329, 1.188666105, 0.357173543, 1.0),
    }
    measured = [0.0] * 6 + [0.997, 0.357199085, 2.238105513, -1.772748375, 0.0, 1.188621580, 0.357059458, 0.996]
    return {"joint_positions": measured, "control_snapshot": {"targets": targets, "arms": LAYOUT.split(measured)}}


def test_zero_home_keeps_exact_goal_and_rechecks_both_stops(robot, turn37):
    cfg = robot.robot_config
    plan, move = PiperPlanning.checked_home(robot.control_config, cfg, turn37, BOTH_ARMS, True)
    assert plan["collision_checked"] and move.goal == HOME * 2
    PiperPlanning.recheck_home_move(cfg, turn37, move)
    turn37["joint_positions"][9] = move.start[9] + 0.018
    turn37["joint_positions"][8] = move.start[8] - 0.018
    PiperPlanning.checked_home(robot.control_config, cfg, turn37, BOTH_ARMS, True)
    PiperPlanning.recheck_home_move(cfg, turn37, move)
    assert move.goal == HOME * 2


@pytest.mark.parametrize("axis,error", [(8, -0.021), (9, 0.021)])
def test_zero_home_rejects_excess_offset_at_review_and_recheck(robot, turn37, axis, error):
    cfg = robot.robot_config
    _, move = PiperPlanning.checked_home(robot.control_config, cfg, turn37, BOTH_ARMS, True)
    turn37["joint_positions"][axis] = move.start[axis] + error
    with pytest.raises(HomePlanningError, match="outside commissioned bounds"):
        PiperPlanning.checked_home(robot.control_config, cfg, turn37, BOTH_ARMS, True)
    with pytest.raises(ValueError, match="outside commissioned bounds"):
        PiperPlanning.recheck_home_move(cfg, turn37, move)


def snapshot(*, settled=True, generation=1, status="HOLD", age=0.01, fault=None):
    targets = LAYOUT.split(HOME * 2)
    return {
        "generation": generation,
        "status": status,
        "fault": fault,
        "targets": targets,
        "arms": {name: {"position": q, "age_seconds": age} for name, q in targets.items()},
        "arrival": {"settled": settled},
    }


@pytest.fixture
def dispatch(robot):
    client = Mock(sides=LAYOUT.arms)
    client.call.return_value = snapshot()
    loop = RemoteControlLoop(client, robot.control_config, robot.robot_config)
    robot._control_loop = loop
    robot.session_id = "test"
    observation = {"session_id": robot.session_id, "control_snapshot": snapshot(), "joint_positions": HOME * 2}
    return loop, ActionGuard(loop, threading.Event()), observation


@pytest.mark.parametrize("kind", ["move", "sequence", "grippers"])
def test_waits_through_local_and_server_window_changes(robot, dispatch, kind):
    loop, guard, obs = dispatch
    loop.client.call.side_effect = [
        snapshot(settled=False),
        snapshot(),
        HoldNotSettled(),
        snapshot(),
        snapshot(generation=2, status="RUNNING"),
    ]
    if kind == "grippers":
        robot.submit_grippers(guard, obs, {"right": True})
    elif kind == "sequence":
        robot.submit_when_settled(guard, loop.start_sequence, [HOME * 2], rate_hz=50, observation=obs, deadline=None)
    else:
        robot.submit_when_settled(guard, loop.dispatch_joint_move, Mock(), obs, deadline=None)
    assert guard.has_dispatched and guard.generation == 2
    assert [call.args[0] for call in loop.client.call.call_args_list[1:]] == [
        "snapshot",
        "snapshot",
        "execute",
        "snapshot",
        "execute",
    ]


@pytest.mark.parametrize(
    "bad,reason",
    [
        (snapshot(generation=2), "invalidated"),
        (snapshot(age=1.0), "Stale"),
        (snapshot(status="FAULT", fault="hardware"), "hardware"),
        (snapshot(status="STOPPING"), "STOPPING"),
    ],
)
def test_invalid_hold_is_not_retried(robot, dispatch, bad, reason):
    loop, guard, obs = dispatch
    loop.client.call.side_effect = [bad]
    with pytest.raises((RuntimeError, ValueError), match=reason):
        robot.submit_when_settled(guard, loop.dispatch_joint_move, Mock(), obs, deadline=None)
    assert not guard.has_dispatched


def test_no_retry_when_execute_result_unknown(robot, dispatch):
    loop, guard, obs = dispatch
    loop.client.call.side_effect = [snapshot(), ConnectionError("lost reply")]
    with pytest.raises(ConnectionError, match="lost reply"):
        robot.submit_when_settled(guard, loop.dispatch_joint_move, Mock(), obs, deadline=None)


def test_timeout_and_pause_while_unsettled_do_not_send(robot, dispatch):
    loop, guard, obs = dispatch
    loop.client.call.return_value = snapshot(settled=False)
    with pytest.raises(TimeoutError, match="No stable window"):
        robot.submit_when_settled(guard, loop.dispatch_joint_move, Mock(), obs, deadline=time.monotonic() + 0.01)
    guard.cancellation.set()
    with pytest.raises(OperatorPaused):
        robot.submit_grippers(guard, obs, {"right": True})
    assert all(call.args[0] != "execute" for call in loop.client.call.call_args_list)


def test_service_only_signals_wait_for_fresh_unsettled_reference(robot):
    service = PiperHardwareService(robot.control_config, robot.robot_config)
    loop = service.loop = Mock(
        lock=threading.RLock(), status=ControlState.HOLD, fault=None, generation=1, targets=LAYOUT.split(HOME * 2)
    )
    loop.driver.sides = LAYOUT.arms
    owner = object()
    token = service.authority.acquire(owner)
    data = {"kind": "grippers", "generation": 1, "directions": {"right": True}, "start": HOME * 2}
    deadline = time.monotonic() + 0.5
    loop.snapshot.return_value = snapshot(settled=False)
    with pytest.raises(HoldNotSettled):
        service.execute(owner, token, data, deadline)
    with pytest.raises(HoldNotSettled):
        service.execute(owner, token, {**data, "start": (5e-10, *data["start"][1:])}, deadline)
    with pytest.raises(ValueError, match="invalidated"):
        service.execute(owner, token, {**data, "start": (2e-9, *data["start"][1:])}, deadline)
    with pytest.raises(ValueError, match="invalidated"):
        service.execute(owner, token, {**data, "generation": 2}, deadline)
    loop.snapshot.return_value = snapshot(settled=False, age=1.0)
    with pytest.raises(RuntimeError, match="Stale"):
        service.execute(owner, token, data, deadline)
    loop.snapshot.return_value = snapshot(settled=False)
    service.authority.cancel.set()
    with pytest.raises(RuntimeError, match="expired Piper control lease"):
        service.execute(owner, token, data, deadline)
    loop.begin_grippers.assert_not_called()


@pytest.mark.parametrize("error", [HoldNotSettled, RuntimeError])
def test_wait_depends_on_typed_reply_not_message_text(error):
    frame = encode({"sequence": 1, "error": error.__name__, "message": "Motion requires settled HOLD"})
    channel = Mock(lock=threading.Lock(), stream=io.BytesIO(frame), sequence=0)
    with pytest.raises(RuntimeError) as caught:
        Connection.call(channel, "execute")
    assert type(caught.value) is error


@pytest.mark.parametrize("side,other", [("left", "right"), ("right", "left")])
def test_shoulder_exemption_only_applies_to_still_folded_peer(robot, side, other):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError

    checker = CollisionChecker(robot.robot_config.geometry)

    def pair(arm):
        return LAYOUT.join({side: arm, other: HOME})

    near = pair((-0.09663888, -0.01108284, 0.00724312, 0.03799582, 0.50134583, 0.07457792, 0.997))
    checker.check_rest_endpoint(near, other, {side})
    with pytest.raises(CollisionError, match="required > 3.000 mm"):
        checker.check_rest_endpoint(near, side, {side})
    with pytest.raises(CollisionError, match="required > 3.000 mm"):
        checker.check(near)
    with pytest.raises(CollisionError, match="required > 3.000 mm"):
        checker.check_rest_endpoint(near, side, {side}, planning=True)


def test_recorded_left_settling_dip_fails_normal_check_but_target_is_clear(robot):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError

    checker = CollisionChecker(robot.robot_config.geometry)
    measured = (0, -0.037943, 0.047229, 0, 0.315992, 0, 1) + HOME
    target = (0, 0, 0, 0, 0.307004, 0, 1) + HOME
    checker.check_rest_endpoint(target, "left", {"left"}, planning=True)
    # Outside recovery, normal check still enforces > 3 mm clearance.
    with pytest.raises(CollisionError, match="required > 3.000 mm"):
        checker.check(measured)


def test_fixed_recovery_still_rejects_colliding_target(robot):
    from math import radians

    from pear.deploy.station.control.robots.piper.hardware.arm_state import bounded_hold
    from pear.deploy.station.control.robots.piper.hardware.rest import recovery_plan
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError

    cfg = robot.robot_config
    right = (*map(radians, (3.733, -2.008, -0.171, -6.178, 33.353, 19.065)), 0.996)
    positions = {"left": (0, 0, 0, 0, radians(23.611), 0, 0.997), "right": right}
    assert bounded_hold(positions, cfg.joint_limits(), recovery=True)["right"] == (right[0], 0, *right[2:])
    with pytest.raises(CollisionError, match="right.shoulder"):
        recovery_plan(cfg, "right", positions, CollisionChecker(cfg.geometry))


@pytest.fixture
def interrupted_service(robot):
    from pear.deploy.station.control.robots.piper.hardware.rest import InterruptedRest

    service = PiperHardwareService(robot.control_config, robot.robot_config)
    service.error = "Inspect hardware after interrupted rest recovery: Insufficient clearance"
    service._interrupted_rest = InterruptedRest(service.error)
    service.hardware.pending_enable = "left"
    return service


def rest_feedback(t, left_codes=(0,) * 7):
    from pear.deploy.station.control.robots.piper.hardware.arm_state import PiperArmState

    # A single timestamp per packet group for deterministic feedback-window tests.
    def state(position, codes):
        return PiperArmState(
            position=position,
            velocity=(0.0,) * 7,
            sampled_monotonic_s=t,
            gripper_stamp=t,
            motor_stamp=t,
            oldest_stamp=t,
            mode=(1, 1) if any(codes) else (0, 0),
            codes=codes,
        )

    return {
        "left": state((-0.00288, 0, 0, -0.13542, 0.30128, 0.26962, 0.997), left_codes),
        "right": state((0.11716, -0.03691, 0.02965, -0.23199, 0.36198, 0.46874, 0.996), (0,) * 7),
    }


def test_power_cycle_logs_once_per_channel_and_outage(interrupted_service, caplog):
    from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError

    svc = interrupted_service

    def stale(channel, age):
        return FeedbackError(f"{channel}: Stale or future feedback, packet ages (ms) {{'joint_12': {age}}}")

    svc.hardware.feedback = Mock(
        side_effect=[stale("fl", 105), stale("fl", 125), stale("fr", 145), rest_feedback(1), stale("fr", 165)]
    )
    for _ in range(5):
        svc.poll_feedback()
    assert svc.hardware.feedback.call_count == 5
    assert svc._idle_outages == 2
    assert svc.error and svc.hardware.pending_enable == "left"
    warnings = [r.message for r in caplog.records if r.message.startswith("Idle feedback unavailable")]
    assert len(warnings) == 3
    assert "'joint_12': 105" in warnings[0]
    assert "'joint_12': 145" in warnings[1]
    assert "'joint_12': 165" in warnings[2]


def test_interrupted_rest_requires_both_arms_disabled_before_monitoring(interrupted_service):
    svc = interrupted_service
    hw = svc.hardware
    powered = rest_feedback(0, (64,) * 7)
    hw.diagnostics = lambda: (powered, {})
    assert svc.status()["motors"] == {"left": "unowned", "right": "disabled"}
    hw.enabled.add("right")
    hw.last_target["right"] = HOME
    for i in range(30):
        svc._observe_interrupted_rest(rest_feedback(i / 50, (64,) * 7))
    assert svc.error and hw.pending_enable == "left"
    for i in range(25):
        svc._observe_interrupted_rest(rest_feedback(1 + i / 50))
    assert svc.error
    svc._observe_interrupted_rest(rest_feedback(1.5))
    assert svc.error is None and svc._interrupted_rest is None
    assert hw.pending_enable is None and not hw.enabled and not hw.last_target
    assert svc.loop is None and not svc.active and svc.authority.owner is None


@pytest.mark.parametrize("block", ["lease", "tx_fault", "partial", "frozen", "other_fault", "gap", "stale"])
def test_interruption_does_not_clear_unsafe_or_unrelated_state(interrupted_service, block):
    svc = interrupted_service
    if block == "lease":
        svc.authority.acquire(object())
    if block == "tx_fault":
        svc.hardware.transmitters["right"] = Mock(fault="CAN write failed")
    if block == "other_fault":
        svc.error = "Control thread terminated"
    for i in range(36):
        t = i / 50
        if block == "stale" and i == 18:
            svc.hardware.feedback = Mock(side_effect=RuntimeError("stale feedback"))
            svc.poll_feedback()
            continue
        if block == "gap" and i >= 18:
            t += 1.0
        if block == "frozen":
            t = 0.0
        codes = (64, 0, 0, 0, 0, 0, 0) if block == "partial" and i == 18 else (0,) * 7
        svc._observe_interrupted_rest(rest_feedback(t, codes))
    assert svc.error and svc.hardware.pending_enable == "left"


@pytest.mark.parametrize("axis,start,error", [(8, 0.01, -0.018), (9, -0.01, 0.018)])
def test_nonzero_hold_tolerance_does_not_allow_measured_pose_past_folded_stop(robot, turn37, axis, start, error):
    import numpy as np

    q = np.array(LAYOUT.join(turn37["control_snapshot"]["targets"]))
    q[axis] = start
    offset = np.zeros_like(q)
    offset[axis] = error
    move = Mock(goal=HOME * 2)
    move.trajectory.position_extrema = [Mock(min=0.0, max=0.0) for _ in q]
    with pytest.raises(ValueError, match="outside commissioned bounds"):
        PiperPlanning.check_home_bounds(robot.robot_config, move, q, offset)
