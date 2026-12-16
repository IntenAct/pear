from contextlib import closing
from dataclasses import replace

import pytest

from control_rig import Ticker
from pear.deploy.station.control.joint.operations import GripperEndpointTimeout
from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError, WriteBlocked
from pear.deploy.station.control.robots.piper.hardware.arms import SimulatedHardware
from pear.deploy.station.control.robots.piper.hardware.driver import PiperDriver
from pear.deploy.station.control.robots.piper.joint.control_loop import PiperControlLoop
from pear.deploy.station.control.robots.piper.joint.grippers import PiperGripperOperation
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from piper_rigs import HOME, simulation


@pytest.fixture
def rig(stand_in_clock):
    robot = PiperRobot(simulation("control.settle_window_s=0.1"))
    hw = SimulatedHardware(robot.control_config, robot.robot_config)
    hw.connect()
    hw.enabled.update(LAYOUT.arms)
    driver = PiperDriver(hw, LAYOUT.arms)
    with closing(PiperControlLoop(driver, hw.control, hw.config)) as loop:
        yield hw, loop, Ticker(loop, stand_in_clock)
    assert hw.connected
    hw.shutdown()


def test_link_loss_suppresses_all_holds_until_explicit_requalification(rig, stand_in_clock):
    hw, loop, ticker = rig
    loop.move(LAYOUT.split((0.5, *HOME[1:])))
    ticker.tick(5)
    writes = hw.writes.copy()
    hw.link_error = "CAN timeout"
    ticker.tick(4)
    assert loop.status == "FAULT" and hw.writes == writes
    assert loop.driver.hold_suppressed
    with pytest.raises(FeedbackError, match="timeout"):
        loop.recover()
    hw.link_error = None
    ticker.tick(40)
    assert loop.status == "FAULT" and hw.writes == writes
    stand_in_clock.control_loop = loop
    snapshot = loop.recover()
    assert snapshot["status"] == "HOLD" and snapshot["motion"]["end_reason"] == "recovered"
    assert 0 < hw.positions["left"][0] < 0.5


def test_tracking_fault_holds_measured_arm_and_keeps_closing_command(rig):
    hw, loop, ticker = rig
    hw.positions["left"] = (0.2, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5)
    ticker.tick()
    assert loop.status == "FAULT"
    assert "tracking" in loop.fault
    assert loop.targets["left"][0] == 0.2
    assert loop.targets["left"][6] == 1
    assert hw.positions["left"] == loop.targets["left"]


def test_fault_in_single_arm_session_keeps_the_other_reference_and_bounds_zero_roundoff(rig):
    hw, loop, ticker = rig
    loop.driver.sides = ("left",)
    hw.positions["left"] = (0.2, -0.001, 0.001, *HOME[3:7])
    hw.positions["right"] = (0.01, *HOME[1:7])
    previous = loop.targets["right"]
    ticker.tick()
    assert loop.status == "FAULT" and loop.targets["left"][1:3] == (0.0, 0.0)
    assert loop.targets["right"] == previous and hw.positions["right"][0] == 0.01


def test_out_of_bounds_command_is_rejected_even_inside_feedback_tolerance(rig):
    hw, loop, _ = rig
    writes = hw.writes.copy()
    targets = list(HOME)
    targets[4] = loop.limits.upper_bounds[4] + 0.001
    loop.driver.read()
    with pytest.raises(ValueError):
        loop.driver.send(LAYOUT.split(targets))
    assert hw.writes == writes


def test_partial_write_failure_is_latched_and_never_retried(rig, monkeypatch):
    hw, loop, ticker = rig
    calls = []

    def fail_write(targets, sides):
        calls.append(targets)
        raise OSError("CAN send failed after first arm")

    monkeypatch.setattr(hw, "write", fail_write)
    loop.move(LAYOUT.split((0.1, *HOME[1:])))
    ticker.tick(10)
    assert loop.status == "FAULT" and loop.driver.write_failed and len(calls) == 1
    with pytest.raises(RuntimeError, match="blocked"):
        loop.recover()
    assert len(calls) == 1


def test_freshness_failure_between_read_and_first_write_allows_only_explicit_recovery(rig, monkeypatch, stand_in_clock):
    hw, loop, ticker = rig
    writes = hw.writes.copy()

    def block(targets, sides):
        raise WriteBlocked("New feedback expired before write")

    with monkeypatch.context() as patch:
        patch.setattr(hw, "write", block)
        loop.move(LAYOUT.split((0.1, *HOME[1:])))
        ticker.tick()
    ticker.tick(20)
    assert hw.writes == writes and loop.status == "FAULT"
    assert loop.driver.hold_suppressed and not loop.driver.write_failed
    stand_in_clock.control_loop = loop
    assert loop.recover()["status"] == "HOLD"
    assert LAYOUT.join(hw.positions) == HOME


def test_controlled_stop_skips_offline_braking_checks_and_does_not_restart(rig, monkeypatch):
    hw, loop, ticker = rig
    checks = []
    validate = loop.driver.checker.check_trajectory

    def checked(trajectory, acceleration):
        checks.append(trajectory.duration)
        validate(trajectory, acceleration)

    monkeypatch.setattr(loop.driver.checker, "check_trajectory", checked)
    loop.move(LAYOUT.split((0.6, *HOME[1:])), speed_scale=0.5)
    ticker.tick(25)
    before = hw.positions["left"][0]
    loop.stop()
    # Emergency braking never runs offline collision checks that could interrupt STOP.
    assert len(checks) == 0 and loop.status == "STOPPING"
    ticker.until_hold()
    assert loop.status == "HOLD" and 0 < before <= hw.positions["left"][0] < 0.6
    after = hw.writes.copy()
    ticker.tick(60)
    assert hw.writes == after


def test_scheduler_pause_does_not_resume_an_old_trajectory_with_new_feedback(rig):
    hw, loop, ticker = rig
    loop.move(LAYOUT.split((0.6, *HOME[1:])))
    ticker.tick(5)
    position = hw.positions.copy()
    with pytest.raises(RuntimeError, match="transfer"):
        loop.begin_handover()
    ticker.tick(period_s=0.2)
    ticker.tick(10)
    assert loop.status == "FAULT" and "stalled" in loop.fault
    assert loop.max_cycle_s == pytest.approx(0.2)
    assert hw.positions == position


def test_resistance_requires_distinct_samples_actual_closing_and_optional_effort(rig):
    hw, loop, _ = rig
    cfg = replace(hw.config, gripper_contact_effort_ratio=0.5)
    state = hw.read()["left"]

    def run(opening, force, repeated=False):
        op = PiperGripperOperation(hw.control, cfg, loop.targets, hw.read(), {"left": False})
        targets = loop.targets
        for i in range(500):
            stamp = i * 0.02
            sample = replace(
                state,
                position=(*state.position[:6], opening),
                effort=(0.0,) * 6 + (force,),
                gripper_stamp=0 if repeated else stamp,
            )
            update = op.advance(stamp, {"left": sample}, targets)
            targets = LAYOUT.split(update.position)
            if update.is_finished:
                assert update.position[6] == 0
                return op
        pytest.fail("Gripper operation did not terminate")

    for width, force, repeated in ((1.0, 1.0, False), (0.4, 1.0, True), (0.4, 0.1, False)):
        with pytest.raises(GripperEndpointTimeout):
            run(width, force, repeated)
    operation = run(0.4, 0.6)
    assert operation.report()["outcomes"] == {"left": "resistance_detected_not_grasp_success"}
    assert operation.blocked_gripper_openings == {"left": 0.4}
    assert run(0.0, 1.0).report()["outcomes"] == {"left": "closed_without_confirmed_object"}
    hw.positions["left"] = (*HOME[:6], 0.4)
    assert run(0.4, 0.6).blocked_gripper_openings == {"left": 0.4}
    with pytest.raises(GripperEndpointTimeout):
        run(0.4, 0.1)


def test_independent_grippers_keep_existing_contact_and_reopen_from_measured_width(rig, monkeypatch):
    hw, loop, ticker = rig
    write = hw.write

    def block_left(targets, sides):
        write(targets, sides)
        arm = hw.positions["left"]
        hw.positions["left"] = (*arm[:6], max(0.4, arm[6]))

    monkeypatch.setattr(hw, "write", block_left)
    op = loop.begin_grippers({"left": False})
    ticker.until_hold()
    assert op.outcomes == {"left": "resistance_detected_not_grasp_success"}
    assert loop.targets["left"][6] == 0 and loop.requested_position()[6] == 0.4
    loop.begin_grippers({"right": False})
    ticker.until_hold()
    assert loop.status == "HOLD" and loop.requested_position()[6] == 0.4
    repeated = loop.begin_grippers({"left": False})
    ticker.until_hold()
    assert repeated.outcomes == op.outcomes
    opened = loop.begin_grippers({"left": True})
    ticker.tick()
    assert 0.4 < loop.targets["left"][6] < 0.401
    ticker.until_hold()
    assert opened.outcomes == {"left": "open"} and loop.requested_position()[6] == 1


def test_expanding_control_preserves_existing_grip_and_sends_no_duplicate_enable_hold(rig):
    hw, previous, _ = rig
    previous.close()
    hw.last_target["left"] = (*HOME[:6], 0.0)
    hw.positions["left"] = (*HOME[:6], 0.4)
    previous._blocked_gripper_openings = {"left": 0.4}
    writes = hw.writes.copy()
    with closing(PiperControlLoop.attach(hw, LAYOUT.arms, lambda: None, previous)) as loop:
        assert loop.targets["left"][6] == 0.0
        assert loop.requested_position()[6] == 0.4
        assert hw.writes == writes


def test_prewrite_hold_rejection_can_requalify_without_retrying_a_can_failure(rig, monkeypatch, stand_in_clock):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionError

    hw, loop, ticker = rig
    initial = hw.writes.copy()
    hw.positions["left"] = (0.2, *HOME[1:7])
    check = loop.driver.checker.check
    calls = 0

    def reject_hold(q):
        nonlocal calls
        calls += 1
        if calls == 2:
            raise CollisionError("Unsafe hold")
        return check(q)

    monkeypatch.setattr(loop.driver.checker, "check", reject_hold)
    ticker.tick()
    assert loop.status == "FAULT" and loop._fault_hold_error == "Unsafe hold"
    assert not loop.driver.write_failed and hw.writes == initial
    stand_in_clock.control_loop = loop
    assert loop.recover()["status"] == "HOLD"


def test_cancelled_repeat_close_preserves_contact_until_new_operation_settles(rig, monkeypatch):
    hw, loop, ticker = rig
    write = hw.write

    def blocked(targets, sides):
        write(targets, sides)
        q = hw.positions["left"]
        hw.positions["left"] = (*q[:6], max(0.4, q[6]))

    monkeypatch.setattr(hw, "write", blocked)
    loop.begin_grippers({"left": False})
    ticker.until_hold()
    loop.begin_grippers({"left": False})
    ticker.tick(3)
    loop.stop()
    ticker.until_hold()
    assert loop.requested_position()[6] == 0.4
    repeated = loop.begin_grippers({"left": False})
    ticker.until_hold()
    assert repeated.blocked_gripper_openings == {"left": 0.4}
