import json
import math
import subprocess
import time
from contextlib import ExitStack
from dataclasses import replace
from types import SimpleNamespace as Packet

import pytest

from pear.deploy.station.control.joint.device_lock import DeviceLock
from pear.deploy.station.control.robots.piper.hardware.arm_state import (
    FeedbackError,
    FeedbackReader,
    PiperArmState,
    bounded_hold,
)
from pear.deploy.station.control.robots.piper.hardware.arms import PiperHardware
from pear.deploy.station.control.robots.piper.hardware.qualification import QuietHold
from pear.deploy.station.control.robots.piper.hardware.startup import LinuxDevices, StartupChecks
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.piper.service.server import PiperHardwareService
from piper_rigs import ARM_HOME, HOME, simulation


@pytest.fixture
def robot():
    return PiperRobot(simulation())


class Frames:
    """Independent time stamps for each SDK cache entry, even when a later aggregate is fresh."""

    def __init__(self, robot):
        stamp = time.time() - 0.01

        def frame(**values):
            return Packet(msg=Packet(**values), timestamp=stamp)

        self.joints = [frame(**{f"joint_{j}": j / 10, f"joint_{j + 1}": (j + 1) / 10}) for j in (1, 3, 5)]
        self._parser = Packet(joint_12=self.joints[0], joint_34=self.joints[1], joint_56=self.joints[2])
        self.motors = [frame(velocity=i / 10, torque=i / 10 + 1) for i in range(6)]
        self.drivers = [frame(foc_status_code=64) for _ in range(6)]
        self.controller = frame(ctrl_mode=1, mode_feedback=1, arm_status=0, err_code=0, teach_status=2)
        self.gripper = frame(mode="width", value=0.055, force=1.0, status_code=64)
        self.reader = FeedbackReader(self, self, robot.robot_config.arms["left"], 0.1)
        self.frames = [*self.joints, *self.motors, *self.drivers, self.controller, self.gripper]

    def is_connected(self):
        return True

    def has_comm_error(self):
        return False

    def get_gripper_status(self):
        return self.gripper

    def get_motor_states(self, index):
        return self.motors[index - 1]

    def get_driver_states(self, index):
        return self.drivers[index - 1]

    def get_arm_status(self):
        return self.controller


def test_every_packet_is_fresh_and_contacts_and_joint_windows_advance_separately(robot):
    f = Frames(robot)
    f.controller.timestamp -= 0.03
    first = f.reader.read()
    first.validate(enabled=True)
    assert first.position == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.55])
    assert first.oldest_stamp < first.sampled_monotonic_s
    assert first.effort == pytest.approx([1, 1.1, 1.2, 1.3, 1.4, 1.5, 1.0])
    assert first.velocity[:6] == pytest.approx([0, 0.1, 0.2, 0.3, 0.4, 0.5])
    assert first.feedback(time.monotonic())["motor_velocity_rad_s"] == first.velocity[:6]
    assert first.motor_stamp == pytest.approx(first.sampled_monotonic_s)
    f.gripper.timestamp += 0.002
    f.gripper.msg.value = 0.054
    f.joints[-1].timestamp += 0.002
    second = f.reader.read()
    assert first.sample_id == second.sample_id and second.gripper_stamp > first.gripper_stamp
    assert second.velocity[-1] == pytest.approx(-5, abs=0.002)
    for packet in f.frames:
        old = packet.timestamp
        packet.timestamp -= 1
        with pytest.raises(FeedbackError, match="Stale"):
            f.reader.read()
        packet.timestamp = old


def test_diagnostics_separate_actuator_and_link_faults_without_masking_other_powered_arm(robot):
    service = PiperHardwareService(robot.control_config, robot.robot_config)
    hw = service.hardware = PiperHardware(robot.control_config, robot.robot_config)
    left, right = Frames(robot), Frames(robot)
    hw.readers = {"left": left.reader, "right": right.reader}
    hw.enabled.update(LAYOUT.arms)
    right.controller.msg.err_code = 1
    status = service.status()
    assert status["state"] == "FAULT" and "right" in status["fault"]
    assert status["motors"] == {"left": "enabled", "right": "unknown"}
    right.controller.msg.err_code = 0
    right.joints[2].timestamp -= 1
    status = service.status()
    assert status["state"] == "LINK_LOST" and status["motors"]["left"] == "enabled"
    with pytest.raises(FeedbackError, match="Stale"):
        hw.read()


@pytest.mark.parametrize(
    "name,value", [("arm_status", 1), ("err_code", 2), ("teach_status", 1), ("ctrl_mode", 2), ("mode_feedback", 0)]
)
def test_controller_faults_block_feedback(robot, name, value):
    f = Frames(robot)
    setattr(f.controller.msg, name, value)
    with pytest.raises(FeedbackError):
        f.reader.read()


def test_reject_invalid_feedback_and_clock_step(robot, monkeypatch):
    f = Frames(robot)
    for obj, key, value in (
        (f.gripper.msg, "mode", "angle"),
        (f.gripper.msg, "value", 0.2),
        (f.gripper.msg, "status_code", 66),
        (f.drivers[-1].msg, "foc_status_code", 65),
        (f.motors[0].msg, "torque", float("nan")),
    ):
        original = getattr(obj, key)
        setattr(obj, key, value)
        with pytest.raises(FeedbackError):
            f.reader.read()
        setattr(obj, key, original)
    f.reader.read()
    f.joints[1].timestamp -= 0.001
    with pytest.raises(FeedbackError, match="Out-of-order"):
        f.reader.read()
    # Smoothly re-anchor on forward and backward NTP wall-clock steps without observer side effects.
    now = time.time()
    for shift in (1.0, -2.0):
        for pkt in f.frames:
            pkt.timestamp = now + shift
        monkeypatch.setattr(time, "time", lambda s=shift: now + s)
        assert f.reader.read(observe=True) is not None
        assert f.reader.read() is not None


def test_observer_does_not_change_control_sample_history(robot):
    f = Frames(robot)
    f.reader.read()
    f.gripper.timestamp += 0.002
    f.gripper.msg.value = 0.054
    assert f.reader.read(observe=True).velocity[-1] == pytest.approx(-5, abs=0.002)
    f.gripper.timestamp += 0.002
    assert f.reader.read().velocity[-1] == pytest.approx(-2.5, abs=0.002)


def test_zero_hold_allows_only_small_endpoint_roundoff(robot):
    q = list(HOME)
    q[1], q[2], q[6] = -0.001, 0.001, 1.002
    q[13] = (100000 * 1e-6) / 0.1
    assert LAYOUT.join(bounded_hold(LAYOUT.split(q), robot.robot_config.joint_limits())) == HOME
    assert q[13] < 1
    assert q[1] == -0.001
    q[1] = -0.002
    with pytest.raises(FeedbackError):
        bounded_hold(LAYOUT.split(q), robot.robot_config.joint_limits())


@pytest.mark.parametrize("recovery", [False, True])
@pytest.mark.parametrize("axis", [0, 1, 2, 3, 4, 5])
def test_hold_uses_feedback_tolerance_away_from_folded_stops(robot, recovery, axis):
    limits = replace(robot.robot_config.joint_limits(), feedback_tolerance=0.002)
    q = list(HOME)
    bound = limits.lower_bounds[axis] if axis == 2 else limits.upper_bounds[axis]
    sign = -1 if axis == 2 else 1
    q[axis] = bound + sign * 0.001
    target = bounded_hold(LAYOUT.split(q), limits, recovery=recovery)
    assert target["left"][axis] == bound
    limits.check_positions(LAYOUT.join(target), LAYOUT)
    q[axis] = bound + sign * 0.003
    with pytest.raises(FeedbackError, match=f"left.J{axis + 1}"):
        bounded_hold(LAYOUT.split(q), limits, recovery=recovery)


def test_advisory_lock_compatible_with_other_controller(robot, monkeypatch, tmp_path):
    import fcntl

    cfg = robot.robot_config
    monkeypatch.setattr(DeviceLock, "DIRECTORY", tmp_path)
    monkeypatch.setattr(StartupChecks, "verify_sdk_revision", lambda: None)
    monkeypatch.setattr(StartupChecks, "can_links", lambda: {})
    monkeypatch.setattr(StartupChecks, "inspect_bus", lambda *_: None)
    monkeypatch.setattr(StartupChecks, "ensure_idle", lambda _: None)
    with open(tmp_path / f"piper-aio-{cfg.arms['left'].channel}.lock", "a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(BlockingIOError), ExitStack() as stack:
            StartupChecks.reserve(cfg, stack)
    with ExitStack() as stack:
        StartupChecks.reserve(cfg, stack)


def test_inspect_requires_adapter_match_and_healthy_link(robot, monkeypatch):
    cfg = robot.robot_config.arms["left"]
    cfg.adapter_serial = "usb"
    monkeypatch.setattr(LinuxDevices, "usb_identity", lambda _: {"serial": "usb"})
    monkeypatch.setattr(StartupChecks, "usb_bus_info", lambda _: "1-11.3.1:1.0")
    data = {"state": "ERROR-ACTIVE", "bittiming": {"bitrate": 1000000}}
    info = dict(flags=["UP"], linkinfo=dict(info_data=data))

    links = {cfg.channel: info}
    assert StartupChecks.inspect_bus(cfg, links)["serial"] == "usb"
    by_path = replace(cfg, adapter_serial=None, adapter_bus_info="1-11.3.1:1.0")
    assert StartupChecks.inspect_bus(by_path, links)["bus_info"] == by_path.adapter_bus_info
    for bad in (
        replace(cfg, adapter_bus_info="1-11.3.3:1.0"),
        replace(by_path, adapter_serial="other"),
        replace(cfg, adapter_serial="other"),
    ):
        with pytest.raises(RuntimeError, match="mismatch"):
            StartupChecks.inspect_bus(bad, links)
    for item in ({"state": "BUS-OFF"}, {"bittiming": {"bitrate": 500000}}):
        info["linkinfo"]["info_data"] = data | item
        with pytest.raises(RuntimeError, match="ERROR-ACTIVE"):
            StartupChecks.inspect_bus(cfg, links)


def test_can_monitor_batches_both_links_and_distinguishes_timeout_from_failure(robot, monkeypatch):
    hw, _, _ = stand_in_pair(robot)
    monkeypatch.setattr(LinuxDevices, "usb_identity", lambda _: {"serial": "usb"})
    monkeypatch.setattr(StartupChecks, "usb_bus_info", lambda _: None)
    entries = []
    for arm in hw.config.arms.values():
        arm.adapter_serial = "usb"
        data = {"state": "ERROR-ACTIVE", "bittiming": {"bitrate": 1000000}}
        entries.append(dict(ifname=arm.channel, flags=["UP"], linkinfo=dict(info_data=data)))
    calls = []
    timeout_next = False

    def ip(args, timeout):
        calls.append(args)
        assert args[-3:] == ["show", "type", "can"] and timeout == 1
        if timeout_next:
            raise subprocess.TimeoutExpired(args, timeout)
        return json.dumps(entries)

    monkeypatch.setattr(subprocess, "check_output", ip)
    hw._refresh_links()
    assert len(calls) == 1 and not hw.link_error
    timeout_next = True
    hw._refresh_links()
    assert all(link["monitor_error"] for link in hw.links.values())
    assert hw.read()
    timeout_next = False
    entries[0]["linkinfo"]["info_data"]["state"] = "BUS-OFF"
    hw._refresh_links()
    with pytest.raises(FeedbackError, match="ERROR-ACTIVE"):
        hw.read()
    timeout_next = True
    hw._refresh_links()
    with pytest.raises(FeedbackError, match="ERROR-ACTIVE"):
        hw.read()
    timeout_next = False
    entries[0]["linkinfo"]["info_data"]["state"] = "ERROR-ACTIVE"
    hw._refresh_links()
    assert hw.read() and all("monitor_error" not in link for link in hw.links.values())
    entries.pop()
    hw._refresh_links()
    with pytest.raises(FeedbackError, match="missing CAN"):
        hw.read()


class StandInArm:
    def __init__(self):
        self._msg_mode = Packet()
        self.OPTIONS = Packet(MOTION_MODE=Packet(J="j"))
        self.log = []
        self.mode = (0, 0)
        self.codes = (0,) * 7
        self.position = (0.15, 0.1, -0.2, 0.0, 0.0, 0.0, 0.65)

    def read(self, *, observe=False):
        now = time.monotonic()
        return PiperArmState(
            self.position,
            (0.0,) * 7,
            now,
            int(now * 1e6),
            codes=self.codes,
            mode=self.mode,
            oldest_stamp=now,
            gripper_stamp=now,
            motor_stamp=now,
        )

    def set_motion_mode(self, mode):
        self.log.append(("mode", mode))
        self.mode = (1, 1)

    def move_j(self, target):
        self.log.append(("target", tuple(target)))

    def enable(self):
        self.log.append("enable")
        self.codes = (64,) * 6 + (0,)

    def move_gripper_m(self, *, value, force):
        self.log.append(("grip", value, force))
        self.codes = (64,) * 7


def stand_in_pair(robot):
    hw = PiperHardware(robot.control_config, robot.robot_config)
    for side in LAYOUT.arms:
        hw.readers[side] = a = StandInArm()
        hw.devices[side] = (a, a)
    return hw, hw.readers["left"], hw.readers["right"]


def test_enable_qualifies_pair_then_overwrites_old_target_before_enabling(robot, stand_in_clock):
    hw, left, right = stand_in_pair(robot)
    checker = Packet(check=lambda _: None)
    hw.enable(["left"], lambda: None, checker)
    assert left.log == [("mode", "j"), ("target", left.position[:6]), "enable", ("grip", 0.065, 1)]
    assert left._msg_mode.move_spd_rate_ctrl == 100
    assert not right.log
    targets = {side: arm.position for side, arm in hw.readers.items()}
    hw.write(targets, ["left"])
    assert len(left.log) == 4 and not right.log
    targets["left"] = ARM_HOME
    hw.write(targets, ["left"])
    assert left.log[-2:] == [("target", ARM_HOME[:6]), ("grip", 0.1, 1)]
    assert not right.log


@pytest.mark.parametrize("powered", [("left",), ("right",), LAYOUT.arms])
def test_startup_adopts_powered_arms_at_measured_positions_without_writes(robot, stand_in_clock, powered):
    hw, left, right = stand_in_pair(robot)
    checker = Packet(check=lambda _: None)
    for side in powered:
        arm = hw.readers[side]
        arm.mode, arm.codes = (1, 1), (64,) * 7
    # Ordinary feedback cannot silently change ownership.
    with pytest.raises(FeedbackError, match="outside this service"):
        hw.read()
    hw.enable(LAYOUT.arms, lambda: None, checker)
    assert hw.enabled == set(LAYOUT.arms)
    assert hw.last_target == {"left": left.position, "right": right.position}
    hw.write(hw.last_target.copy(), LAYOUT.arms)
    for side, arm in hw.readers.items():
        if side in powered:
            assert not arm.log
        else:
            assert arm.log.count("enable") == 1


@pytest.mark.parametrize("invalid", ["partial", "mode", "position", "lease"])
def test_bad_startup_neither_adopts_nor_writes(robot, stand_in_clock, invalid):
    hw, left, right = stand_in_pair(robot)
    right.mode, right.codes = (1, 1), (64,) * 7
    if invalid == "partial":
        right.codes = (64,) * 6 + (0,)
    if invalid == "mode":
        right.mode = (0, 0)
    if invalid == "position":
        right.position = (3.0, *right.position[1:])

    def owner():
        if invalid == "lease":
            raise RuntimeError("expired")

    with pytest.raises((RuntimeError, ValueError)):
        hw.enable(LAYOUT.arms, owner, Packet(check=lambda _: None))
    assert not hw.enabled and not hw.last_target and not left.log and not right.log


def test_moving_second_arm_blocks_ordinary_enable(robot, stand_in_clock):
    hw, left, right = stand_in_pair(robot)
    checker = Packet(check=lambda _: None)

    def drift():
        right.position = (0.19, *right.position[1:])

    with pytest.raises(FeedbackError, match="motion detected"):
        hw.enable(LAYOUT.arms, drift, checker)
    assert not left.log and not right.log


def test_stationary_position_with_nonzero_motor_velocity_cannot_enable(robot, stand_in_clock):
    hw, left, right = stand_in_pair(robot)
    read = right.read
    right.read = lambda **kw: replace(read(**kw), velocity=(0.1, *([0.0] * 6)))
    with pytest.raises(FeedbackError, match="motion detected"):
        hw.enable(["left"], lambda: None, Packet(check=lambda _: None))
    assert not left.log and not right.log


def test_final_enable_leaves_settling_to_control_loop(robot, stand_in_clock):
    hw, left, right = stand_in_pair(robot)
    read = left.read
    spike_times = []

    def sample(**kwargs):
        value = read(**kwargs)
        if value.enabled and not spike_times:
            spike_times.append(time.monotonic())
            return replace(value, velocity=(0, 0, 0, 0, -0.072, 0, 0))
        return value

    left.read = sample
    hw.enable(["left"], lambda: None, Packet(check=lambda _: None))
    assert time.monotonic() == spike_times[0]
    assert left.log.count("enable") == 1 and len(left.log) == 4 and not right.log


@pytest.mark.parametrize("failure", ["speed", "drift", "motor_stamp", "power"])
def test_post_enable_requires_quiet_hold_before_other_arm_can_enable(robot, stand_in_clock, failure):
    hw, left, right = stand_in_pair(robot)
    read = left.read
    first = None

    def sample(**kwargs):
        nonlocal first
        value = read(**kwargs)
        if not value.enabled:
            return value
        if first is None:
            first = time.monotonic()
            return value
        if failure == "speed":
            return replace(value, velocity=(0, 0, 0, 0, 0.128, 0, 0))
        if failure == "drift":
            return replace(value, position=(value.position[0] + 0.03, *value.position[1:]))
        if failure == "motor_stamp":
            return replace(value, motor_stamp=first)
        return replace(value, codes=(0,) * 7)

    left.read = sample
    with pytest.raises(FeedbackError, match="quiet hold|outside enable hold|lost CAN/J"):
        hw.enable(LAYOUT.arms, lambda: None, Packet(check=lambda _: None))
    assert hw.pending_enable == "left" and not hw.enabled
    assert left.log.count("enable") == 1 and len(left.log) == 4
    assert not any(event == "enable" or event[0] == "target" for event in right.log)


def test_quiet_interval_uses_all_three_timestamps():
    quiet = QuietHold(velocity_limit=0.06, max_gap_s=0.1)
    for n in range(26):
        assert not quiet.observe(n / 50, 0, n / 50, [0] * 6)
    assert not quiet.observe(0.6, 0.6, 0.6, [0] * 6)
    for n in range(1, 25):
        stamp = 0.6 + n / 50
        assert not quiet.observe(stamp, stamp, stamp, [0] * 6)
    assert quiet.observe(1.11, 1.11, 1.11, [0] * 6)
    with pytest.raises(ValueError, match="reversed"):
        quiet.observe(1.12, 1.12, 1.1, [0] * 6)
    with pytest.raises(ValueError, match="finite"):
        quiet.observe(1.12, 1.12, 1.12, [float("nan")] * 6)


def test_interrupted_enable_clears_after_confirmed_disabled_feedback(robot, stand_in_clock):
    service = PiperHardwareService(robot.control_config, robot.robot_config)
    service.hardware, left, _ = stand_in_pair(robot)
    service.checker = Packet(check=lambda _: None)
    owner = object()
    token = service.authority.acquire(owner)
    service.authority.cancel.deadline += 2

    def disconnect():
        # A frame may already be on the wire. The latest status still says disabled.
        service.release(owner)

    left.enable = disconnect
    with pytest.raises(RuntimeError, match="expired"):
        service.enable(owner, token, ["left"])
    # No motor enabled and no CAN TX fault: service clears pending_enable cleanly without bricking.
    assert service.status()["motors"]["left"] == "disabled"
    assert service.status()["state"] == "MONITORING"
    assert not any(left.codes)


def test_enable_tolerates_torque_take_up_without_changing_target(robot, stand_in_clock):
    hw, left, right = stand_in_pair(robot)
    read = left.read

    def sample(**kw):
        value = read(**kw)
        return replace(value, position=(0.16, *value.position[1:6], 0.66)) if value.enabled else value

    left.read = sample
    hw.enable(LAYOUT.arms, lambda: None, Packet(check=lambda _: None))
    assert hw.last_target["left"] == left.position
    assert left.log.count("enable") == right.log.count("enable") == 1


def test_last_enable_cannot_use_pre_enable_cached_feedback(robot, stand_in_clock):
    hw, left, _ = stand_in_pair(robot)
    read = left.read
    oldest = time.monotonic()
    left.read = lambda **kw: replace(read(**kw), oldest_stamp=oldest)
    with pytest.raises(FeedbackError, match="fresh feedback"):
        hw.enable(["left"], lambda: None, Packet(check=lambda _: None))
    assert left.log.count("enable") == 1 and hw.pending_enable == "left"


def test_wrong_second_firmware_releases_both_connections_without_any_actuation(robot, monkeypatch):
    import sys
    from unittest.mock import MagicMock

    log = []

    def create(config):
        channel = config["channel"]
        arm = MagicMock(
            spec=[
                "connect",
                "disconnect",
                "set_joint_limits_enabled",
                "get_firmware",
                "init_effector",
                "_msg_mode",
                "OPTIONS",
                "get_context",
            ]
        )
        comm = arm.get_context().get_comm()
        comm.recv_bus = comm.send_bus
        arm.connect.side_effect = lambda: log.append(("connect", channel))
        arm.disconnect.side_effect = lambda: log.append(("disconnect", channel))
        arm.get_firmware.return_value = {"software_version": "S-V1.8-8" if channel == "fl" else "unknown"}
        return arm

    sdk = Packet(AgxArmFactory=Packet(create_arm=create), create_agx_arm_config=lambda **kw: kw)
    monkeypatch.setitem(sys.modules, "pyAgxArm", sdk)
    monkeypatch.setattr(StartupChecks, "reserve", lambda *_: {})
    hardware = PiperHardware(robot.control_config, robot.robot_config)
    with pytest.raises(RuntimeError, match="right: expected S-V1.8-8"):
        hardware.connect()
    assert log == [("connect", "fl"), ("connect", "fr"), ("disconnect", "fr"), ("disconnect", "fl")]
    assert not any(t.counts for t in hardware.transmitters.values())


@pytest.mark.parametrize("receiver", ["fl", "fr", "any"])
def test_existing_receiver_refused_without_inspecting_host_can(receiver, tmp_path, monkeypatch):
    from pathlib import Path

    table = tmp_path / "rcvlist_all"
    monkeypatch.setattr(Path, "glob", lambda *_: [table])
    table.write_text("device can_id filter function userdata matches ident\n  (any: no entry)\n  other 0\n")
    StartupChecks.ensure_idle(["fl", "fr"])
    table.write_text(f"  {receiver} 0x001\n")
    with pytest.raises(RuntimeError, match="Existing CAN receiver"):
        StartupChecks.ensure_idle(["fl", "fr"])


@pytest.fixture
def folded_pair(robot, stand_in_clock):
    service = PiperHardwareService(robot.control_config, robot.robot_config)
    service.hardware, left, right = stand_in_pair(robot)
    for arm in (left, right):
        arm.position = (0.02, -0.035, 0.03, 0, 0, 0, 0.997)
    owner = object()
    token = service.authority.acquire(owner)
    service.authority.cancel.deadline += 20

    def request(side="left", **params):
        from pear.deploy.station.control.robots.piper.service.protocol import VERSION

        return service.request(
            owner,
            dict(
                version=VERSION,
                deadline=time.monotonic() + 0.5,
                op="recover_rest",
                token=token,
                data={"side": side, "confirm": True} | params,
            ),
        )

    return service, left, right, request


def test_recovery_preflight_only_checks_target_and_requires_fresh_feedback(folded_pair, monkeypatch):
    from pear.deploy.station.control.robots.piper.hardware.rest import recovery_plan
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker

    service, left, right, request = folded_pair
    checker = service.checker = CollisionChecker(service.config.geometry)
    check = checker._check
    samples = []

    def record(q, *args, **kwargs):
        samples.append(tuple(q))
        return check(q, *args, **kwargs)

    monkeypatch.setattr(checker, "_check", record)
    positions = {"left": left.position, "right": right.position}
    target = recovery_plan(service.config, "left", positions, checker)
    assert samples == [LAYOUT.join(positions | {"left": target})]
    preview = samples.copy()
    samples.clear()
    read = left.read

    def stale_after_planning(**kwargs):
        if samples:
            raise FeedbackError("Stale after planning")
        return read(**kwargs)

    left.read = stale_after_planning
    with pytest.raises(FeedbackError, match="Stale after planning"):
        request()
    assert samples == preview
    assert not left.log and not right.log and service.hardware.pending_enable is None


def test_recovery_fixed_goal_only_once_with_live_lease(folded_pair):
    service, left, right, request = folded_pair
    read = left.read

    def sample(**kw):
        state = read(**kw)
        if state.enabled:
            # The recorded transient speed would fail an extra immediate quiet check.
            return replace(state, position=(0.02, 0, 0, 0, 0, 0, 0.997), velocity=(0, 0, 0, 0, 0.072, 0, 0))
        return state

    left.read = sample
    for data in (dict(confirm=False), dict(target=[0] * 7), dict(side="invalid")):
        with pytest.raises(ValueError):
            request(**data)
    assert not left.log and not right.log
    report = request()
    assert report["target"] == report["after"] == (0.02, 0, 0, 0, 0, 0, 0.997)
    target = ("target", report["target"][:6])
    assert left.log == [("mode", "j"), target, "enable", ("grip", pytest.approx(0.0997), 1), target]
    service.release(service.authority.owner)
    service.poll_feedback()
    assert not service.error and not right.log and service.hardware.enabled == {"left"}
    left.codes = (0,) * 7
    service.poll_feedback()
    assert "Lost recovered hold" in service.error


@pytest.mark.parametrize("powered", [(), ("left",), ("right",), LAYOUT.arms])
def test_folded_restart_uses_existing_enable_and_never_writes_to_peer(folded_pair, powered):
    service, left, right, request = folded_pair
    hw = service.hardware
    for side, arm in hw.readers.items():
        if side in powered:
            arm.mode, arm.codes = (1, 1), (64,) * 7
        read = arm.read

        def follow(*, arm=arm, read=read, **kw):
            state = read(**kw)
            if arm.log and state.enabled:
                return replace(state, position=(0.02, 0, 0, 0, 0, 0, 0.997))
            return state

        arm.read = follow
    assert request("left")["phase"] == "complete"
    assert not right.log
    service.poll_feedback()
    assert not service.error
    assert request("right")["phase"] == "complete"
    hw.enable(LAYOUT.arms, lambda: None, service.checker)
    for side, arm in hw.readers.items():
        if side in powered:
            assert arm.log == [("target", (0.02, 0, 0, 0, 0, 0))]
        else:
            assert arm.log.count("enable") == 1


@pytest.mark.parametrize("powered", [(), ("left",), ("right",), LAYOUT.arms])
def test_paired_recovery_dispatches_before_waiting_and_commits_together(folded_pair, powered):
    service, left, right, request = folded_pair
    hw = service.hardware
    left.position = (*map(math.radians, (-2.678, -2.086, -1.537, 2.430, 35.583, 4.302)), 0.997)
    right.position = (*map(math.radians, (0.405, -2.167, -2.286, 4.034, 38, -5.225)), 0.996)
    samples = []
    for side in powered:
        hw.readers[side].mode, hw.readers[side].codes = (1, 1), (64,) * 7
    feedback = hw.feedback

    def delayed_right(**kw):
        states = feedback(**kw)
        sent = {k: [item[1] for item in arm.log if item[0] == "target"] for k, arm in hw.readers.items()}
        started = {k for k in LAYOUT.arms if sent[k] and states[k].enabled}
        if started:
            assert started == set(LAYOUT.arms)
            assert not hw.enabled and not hw.last_target and hw.pending_enable == "both"
            for k in LAYOUT.arms:
                if k == "left" or len(samples) >= 3:
                    states[k] = replace(states[k], position=(*sent[k][-1], states[k].position[6]))
            samples.append(states)
        return states

    hw.feedback = delayed_right
    report = request("both")
    assert len(samples) == 4 and report["phase"] == "complete" and report["side"] == "both"
    assert report["after"] == report["target"] == hw.last_target
    assert hw.enabled == set(LAYOUT.arms) and hw.pending_enable is None
    for k, expected in (("left", 33.583), ("right", 36)):
        assert math.degrees(report["target"][k][4]) == pytest.approx(expected)
        events = hw.readers[k].log
        if k in powered:
            assert events == [("target", report["target"][k][:6])]
        else:
            assert events.count("enable") == 1
            assert events.count(("target", report["target"][k][:6])) == 2


def test_paired_recovery_latches_interruption_between_enables(folded_pair):
    service, left, right, request = folded_pair
    enable = left.enable

    def cancel():
        assert left.log[-1][0] == right.log[-1][0] == "target"
        enable()
        service.release(service.authority.owner)

    left.enable = cancel
    with pytest.raises(RuntimeError, match="expired"):
        request("both")
    assert "enable" not in right.log and left.log.count("enable") == 1
    assert service.hardware.pending_enable == "both" and service.error
    assert not service.hardware.enabled and not service.hardware.last_target


def test_paired_recovery_does_not_commit_one_side_when_other_stalls(folded_pair):
    service, left, right, request = folded_pair
    read = left.read

    def follow(**kw):
        state = read(**kw)
        return replace(state, position=(0.02, 0, 0, *left.position[3:])) if state.enabled else state

    left.read = follow
    with pytest.raises(FeedbackError, match="right: no recovery progress"):
        request("both")
    assert left.log.count("enable") == right.log.count("enable") == 1
    assert not service.hardware.enabled and not service.hardware.last_target and service.error
    assert service.status()["motors"] == dict(left="unowned", right="unowned")


def test_paired_recovery_requires_two_folded_arms(folded_pair):
    _, left, right, request = folded_pair
    right.position = ARM_HOME
    with pytest.raises(ValueError, match="right: no folded-stop"):
        request("both")
    assert not left.log and not right.log


def test_paired_recovery_checks_only_joint_target_and_handoff_when_one_arm_lags(folded_pair, monkeypatch):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker

    service, left, right, request = folded_pair
    checker = service.checker = CollisionChecker(service.config.geometry)
    original = checker.pin.computeCollisions
    checked = []

    def record(model, data, boxes, box_data, q, stop):
        checked.append((q[1], q[7]))
        return original(model, data, boxes, box_data, q, stop)

    monkeypatch.setattr(checker.pin, "computeCollisions", record)
    feedback = service.hardware.feedback
    progress = iter([-0.03, -0.015, 0.0])

    def delayed_right(**kw):
        states = feedback(**kw)
        if states["right"].enabled:
            states["left"] = replace(states["left"], position=(0.02, 0, 0, *left.position[3:]))
            states["right"] = replace(states["right"], position=(0.02, next(progress), 0, *right.position[3:]))
        return states

    service.hardware.feedback = delayed_right
    assert request("both")["phase"] == "complete"
    assert checked == [(0, 0), (0, 0)]


@pytest.mark.parametrize("speed", [0.072, 1.1, -1.1])
def test_recovery_does_not_require_static_feedback_or_wait_after_arrival(folded_pair, speed):
    service, left, right, request = folded_pair
    hw = service.hardware
    left.position = hw.last_target["left"] = ARM_HOME
    left.mode, left.codes = (1, 1), (64,) * 7
    hw.enabled.add("left")
    left_read, right_read = left.read, right.read

    def peer(**kw):
        # Above the old 0.1 degree drift and 0.06 rad/s thresholds, still tracking the held goal.
        offset = 0.002 if right.log else 0
        return replace(left_read(**kw), position=(0, 0, 0, 0, offset, 0, 1), velocity=(0, 0, 0, 0, 0.107, 0, 0))

    def recovering(**kw):
        state = replace(right_read(**kw), velocity=(0, 0, 0, 0, speed, 0, 0))
        return replace(state, position=(0.02, 0, 0, 0, 0, 0, 0.997)) if state.enabled else state

    left.read, right.read = peer, recovering
    start = time.monotonic()
    assert request("right")["phase"] == "complete"
    assert time.monotonic() == start
    assert not left.log and right.log.count("enable") == 1


@pytest.mark.parametrize("threshold", ["position_tolerance", "gripper_tolerance"])
def test_recovery_and_recovered_peer_share_configured_hold_tolerances(folded_pair, threshold):
    service, left, right, request = folded_pair
    for arm in (left, right):

        def sample(read=arm.read, **kw):
            value = read(**kw)
            return replace(value, position=(0.03, 0, 0, 0, 0, 0, 0.987)) if value.enabled else value

        arm.read = sample
    assert request("left")["phase"] == "complete"
    assert request("right")["phase"] == "complete"
    service.poll_feedback()
    assert not service.error
    setattr(service.hardware.config, threshold, 0.009)
    service.poll_feedback()
    assert "outside recovered hold" in service.error


def test_recovered_peer_cannot_regain_shoulder_exemption_on_drift(folded_pair):
    service, left, right, request = folded_pair
    hw = service.hardware
    left.position = (0.02, -0.005, 0.0, 0, 0, 0, 0.997)
    left.mode, left.codes = (1, 1), (64,) * 7
    hw.enabled.add("left")
    hw.last_target["left"] = (0.02, 0, 0, 0, 0, 0, 0.997)

    def check_endpoint(position, side, folded, *, planning):
        assert planning and side == "right" and set(folded) == {"right"}
        raise FeedbackError("checked recovered peer")

    service.checker = Packet(check_rest_endpoint=check_endpoint)
    with pytest.raises(FeedbackError, match="checked recovered peer"):
        request("right")
    assert not left.log and not right.log


def test_recovery_rejects_excessive_tracking_error(folded_pair):
    _, left, right, request = folded_pair
    read = right.read

    def drift(**kw):
        state = read(**kw)
        return replace(state, position=(0.15, *state.position[1:])) if right.log else state

    right.read = drift
    with pytest.raises(FeedbackError, match="recovery tracking error"):
        request("right")
    assert not left.log and right.log == [("mode", "j")]


@pytest.mark.parametrize("problem", ["partial", "lost_enable", "mode"])
def test_recovery_still_checks_live_actuators(folded_pair, problem):
    service, left, right, request = folded_pair
    left.mode, left.codes = (1, 1), (64,) * 7
    read = left.read

    def sample(**kw):
        state = read(**kw)
        if problem == "partial":
            return replace(state, codes=(64,) * 6 + (0,))
        if problem == "lost_enable" and right.log:
            return replace(state, codes=(0,) * 7)
        if problem == "mode":
            return replace(state, mode=(0, 0))
        return state

    left.read = sample
    with pytest.raises(FeedbackError):
        request("right")
    assert not left.log and "enable" not in right.log


@pytest.mark.parametrize("problem", ["stalled", "partial", "stale"])
def test_recovery_never_retries_after_a_write(folded_pair, problem):
    service, left, right, request = folded_pair
    if problem == "partial":
        left.move_gripper_m = lambda **kw: None
    elif problem == "stale":
        read = left.read

        def sample(**kw):
            if any(left.codes):
                raise FeedbackError("Missing packet")
            return read(**kw)

        left.read = sample
    with pytest.raises((RuntimeError, TimeoutError)):
        request()
    assert service.error and service.hardware.pending_enable == "left"
    writes = left.log.copy()
    with pytest.raises(RuntimeError):
        request()
    assert left.log == writes and left.log.count("enable") <= 1 and not right.log


@pytest.mark.parametrize(
    "axis,value", [(0, -2.61), (1, -0.053), (2, 0.053), (3, 1.74), (4, float("nan")), (5, 2.09), (6, 1.011)]
)
def test_recovery_rejects_unqualified_peer_without_writes(folded_pair, axis, value):
    service, left, right, request = folded_pair
    q = list(right.position)
    q[axis] = value
    right.position = tuple(q)
    with pytest.raises((ValueError, FeedbackError)):
        request()
    assert not service.error and not left.log and not right.log


@pytest.mark.parametrize(
    "side,rest,held",
    [
        ("left", [-5.527, -2.083, 1.404, 2.421, 27.128, 4.412], [-5.527, 0, 0, 2.421, 27.199, 4.412]),
        ("right", [-2.755, -2.005, 1.643, 4.058, 25.847, -5.416], [-2.755, 0, 0, 4.058, 25.900, -5.416]),
        ("left", [0, -2.081, 2.144, 3.715, 23.681, 0], [0, 0, 0, 3.715, 23.681, 0]),
        ("right", [0, -2.010, 1.820, 0, 25.878, 0], [0, 0, 0, 0, 25.878, 0]),
    ],
)
def test_aio_folded_start_replays_fixed_target_and_restores_clearance(folded_pair, side, rest, held):
    import math

    from pear.deploy.station.control.robots.piper.motion.collision import CollisionError

    service, left, right, request = folded_pair
    arm = service.hardware.readers[side]
    arm.position = (*map(math.radians, rest), 0.997)
    goal = (arm.position[0], 0, 0, *arm.position[3:6])
    reached = (*map(math.radians, held), 0.997)
    read = arm.read

    def sample(**kw):
        state = read(**kw)
        return replace(state, position=reached) if state.enabled else state

    arm.read = sample
    report = request(side)
    assert report["phase"] == "complete" and report["after"] == reached
    assert arm.log == [("mode", "j"), ("target", goal), "enable", ("grip", pytest.approx(0.0997), 1), ("target", goal)]
    assert not (right if side == "left" else left).log
    pair = dict.fromkeys(LAYOUT.arms, ARM_HOME)
    service.checker.check(LAYOUT.join(pair | {side: reached}))
    with pytest.raises(CollisionError, match=f"{side}.shoulder"):
        service.checker.check(LAYOUT.join(pair | {side: arm.position}))


@pytest.mark.parametrize("side", LAYOUT.arms)
@pytest.mark.parametrize("powered", [False, True])
def test_j5_clearance_adjustment_matches_preview_and_only_commands_selected_arm(folded_pair, side, powered):
    from pear.deploy.station.control.robots.piper.hardware.rest import recovery_plan
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker

    service, left, right, request = folded_pair
    arm, peer = (left, right) if side == "left" else (right, left)
    peer.position = ARM_HOME
    arm.position = (*map(math.radians, (-2.678, -2.086, -1.537, 2.430, 35.583, 4.302)), 0.997)
    if powered:
        arm.mode, arm.codes = (1, 1), (64,) * 7
    checker = CollisionChecker(service.config.geometry)
    poses = {"left": left.position, "right": right.position}
    target = recovery_plan(service.config, side, poses, checker)
    assert target == pytest.approx((*map(math.radians, (-2.678, 0, -1.537, 2.430, 33.583, 4.302)), 0.997))
    checker.check(LAYOUT.join(poses | {side: target}))
    read = arm.read

    def follow(**kw):
        state = read(**kw)
        if state.enabled and arm.log:
            return replace(state, position=target)
        return state

    arm.read = follow
    assert request(side)["target"] == target
    assert [event for event in arm.log if event[0] == "target"] == [("target", target[:6])] * (1 if powered else 2)
    assert not peer.log


@pytest.mark.parametrize(
    "side,reason",
    [
        ("left", "left recovery target: .*right.shoulder and right.flange"),
        ("right", "right.shoulder and right.pitch .*no recovery target"),
        ("both", "right.shoulder and right.pitch .*no recovery target"),
    ],
)
def test_recorded_pose_still_requires_clear_recovery_targets(folded_pair, side, reason):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionError

    _, left, right, request = folded_pair
    left.position = (*map(math.radians, (-2.678, -2.086, -1.537, 2.430, 35.583, 4.302)), 0.997)
    right.position = (*map(math.radians, (0.405, -2.167, -2.286, 4.034, 40.912, -5.225)), 0.996)
    with pytest.raises(CollisionError, match=reason):
        request(side)
    assert not left.log and not right.log


@pytest.mark.parametrize("powered", [False, True])
def test_recovery_does_not_recheck_unchanged_start_during_enable(folded_pair, monkeypatch, powered):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker

    service, left, right, request = folded_pair
    left.position = (*map(math.radians, (-2.678, -2.086, -1.537, 2.430, 35.583, 4.302)), 0.997)
    if powered:
        left.mode, left.codes = (1, 1), (64,) * 7
    checker = service.checker = CollisionChecker(service.config.geometry)
    start = left.position + right.position
    checked = []

    def watch(method):
        def record(position, *args, **kwargs):
            assert tuple(position) != start
            checked.append(tuple(position))
            return method(position, *args, **kwargs)

        return record

    monkeypatch.setattr(checker, "_check", watch(checker._check))
    monkeypatch.setattr(checker, "shoulder_pitch_gap", watch(checker.shoulder_pitch_gap))
    read = left.read
    enabled_samples = 0

    def delayed_motion(**kwargs):
        nonlocal enabled_samples
        state = read(**kwargs)
        if state.enabled and left.log:
            enabled_samples += 1
            if enabled_samples > 3:
                goal = next(event[1] for event in left.log if event[0] == "target")
                return replace(state, position=(*goal, left.position[6]))
        return state

    left.read = delayed_motion
    result = request("left")
    assert enabled_samples == 4 and checked.count(result["target"] + right.position) >= 2
    assert not right.log


def test_measured_handoff_collision_prevents_recovery_commit(folded_pair, monkeypatch):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError

    service, left, right, request = folded_pair
    checker = service.checker = CollisionChecker(service.config.geometry)
    check = checker._check
    read = left.read
    reached = (0.021, 0, 0, *left.position[3:])

    def follow(**kw):
        state = read(**kw)
        return replace(state, position=reached) if state.enabled else state

    def obstacle(position, *args, **kwargs):
        if tuple(position) == reached + right.position:
            raise CollisionError("obstacle")
        return check(position, *args, **kwargs)

    left.read = follow
    monkeypatch.setattr(checker, "_check", obstacle)
    with pytest.raises(CollisionError, match="left recovery handoff: obstacle"):
        request()
    assert left.log.count("enable") == 1 and not right.log
    assert service.error and not service.hardware.enabled and not service.hardware.last_target


def test_recorded_pair_with_2mm_margin_skips_j5_path_checks(folded_pair, monkeypatch):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker

    service, left, right, request = folded_pair
    left.position = (*map(math.radians, (-2.678, -2.086, -1.537, 2.430, 35.583, 4.302)), 0.997)
    right.position = (*map(math.radians, (0.405, -2.167, -2.286, 4.034, 40.912, -5.225)), 0.996)
    service.config.geometry.collision_margin_m = 0.002
    checker = service.checker = CollisionChecker(service.config.geometry)
    gap = checker.shoulder_pitch_gap
    feedback = service.hardware.feedback
    progress = iter([0.025, 0.5, 1.0])

    def target_gap(*args):
        assert not left.log and not right.log
        return gap(*args)

    def moving(**kw):
        states = feedback(**kw)
        if states["right"].enabled:
            fraction = next(progress)
            for side, arm in service.hardware.readers.items():
                goal = next(event[1] for event in arm.log if event[0] == "target")
                q = tuple(a + fraction * (b - a) for a, b in zip(arm.position[:6], goal, strict=True))
                states[side] = replace(states[side], position=(*q, arm.position[6]))
        return states

    monkeypatch.setattr(checker, "shoulder_pitch_gap", target_gap)
    service.hardware.feedback = moving
    report = request("both")
    assert report["phase"] == "complete"
    assert math.degrees(report["after"]["right"][4]) == pytest.approx(36.912)


def test_folded_recovery_can_leave_a_positive_submargin_gap_on_both_sides(folded_pair):
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError

    service, left, right, request = folded_pair
    checker = CollisionChecker(service.config.geometry)
    left.position = (0, -0.0218, 0.02245, 0.06484, 0.41331, 0, 0.997)
    right.position = (0, -0.02105, 0.01906, 0, 0.45166, 0, 0.996)
    start = LAYOUT.join({"left": left.position, "right": right.position})
    with pytest.raises(CollisionError, match="left.shoulder"):
        checker.check(start)
    for side, arm in (("left", left), ("right", right)):
        original = arm.read
        q = arm.position

        def read(*, observe=False, original=original, q=q):
            s = original(observe=observe)
            if s.enabled:
                return replace(s, position=(q[0], 0, 0, *q[3:]))
            return s

        arm.read = read
        assert request(side)["phase"] == "complete"
        assert arm.log.count("enable") == 1
        if side == "left":
            assert not right.log
    checker.check(LAYOUT.join(service.hardware.last_target))
    with pytest.raises(CollisionError, match="left.shoulder"):
        service.checker.check(start)


def test_recovery_requires_clear_target_and_handoff(folded_pair):
    from pear.deploy.station.control.robots.piper.hardware.rest import folded_sides
    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError

    service, left, right, _ = folded_pair
    checker = CollisionChecker(service.config.geometry)
    positions = {"left": (0, -0.0218, 0.02245, 0.06484, 0.41331, 0, 0.997), "right": ARM_HOME}
    initial = LAYOUT.join(positions)
    # Normal check rejects the folded pose, and recovery target must clear normal 3 mm margin.
    with pytest.raises(CollisionError, match="left.shoulder"):
        checker.check(initial)
    with pytest.raises(CollisionError, match="left.shoulder"):
        checker.check_rest_endpoint(initial, "left", folded_sides(positions), planning=True)
    with pytest.raises(CollisionError, match="left.shoulder"):
        checker.check_rest_endpoint(initial, "left", folded_sides(positions))
    # Clear target passes.
    checker.check_rest_endpoint(HOME, "left", folded_sides(positions), planning=True)
    assert not left.log and not right.log


@pytest.mark.parametrize("enabled", [True, False])
def test_gripper_homing_flag_never_masks_joint_stall_or_gripper_fault(robot, enabled):
    frames = Frames(robot)
    code = 64 if enabled else 0
    for driver in frames.drivers:
        driver.msg.foc_status_code = code
    if not enabled:
        frames.controller.msg.ctrl_mode = frames.controller.msg.mode_feedback = 0
    frames.gripper.msg.status_code = code | 128
    state = frames.reader.read()
    state.validate(enabled=enabled)
    assert state.enabled == state.powered == enabled
    assert state.codes[-1] == (code | 128)
    frames.gripper.msg.status_code |= 1
    with pytest.raises(FeedbackError, match="fault"):
        frames.reader.read()
    frames.gripper.msg.status_code = code | 128
    frames.drivers[0].msg.foc_status_code |= 128
    with pytest.raises(FeedbackError, match="fault"):
        frames.reader.read()


@pytest.mark.parametrize("shift", [-2, 1, -0.004])
def test_clock_step_with_mixed_cached_packets_keeps_original_age(robot, stand_in_clock, monkeypatch, shift):
    monkeypatch.setattr(time, "time", lambda: stand_in_clock.now + 1000)
    frames = Frames(robot)
    before = frames.reader.read()
    stand_in_clock.sleep(0.02)
    monkeypatch.setattr(time, "time", lambda: stand_in_clock.now + 1000 + shift)
    for pkt in frames.frames:
        if pkt is not frames.joints[0]:
            pkt.timestamp = time.time() - 0.001
    observed = frames.reader.read(observe=True)
    mixed = frames.reader.read()
    assert observed == mixed
    assert mixed.sample_id == before.sample_id
    assert mixed.gripper_stamp > before.gripper_stamp
    stand_in_clock.sleep(0.02)
    frames.joints[0].timestamp = time.time() - 0.001
    assert frames.reader.read().sampled_monotonic_s > mixed.sampled_monotonic_s
    stand_in_clock.sleep(0.11)
    with pytest.raises(FeedbackError, match="Stale"):
        frames.reader.read()


def test_small_future_slack_does_not_create_future_or_renew_frozen_samples(robot, stand_in_clock, monkeypatch):
    monkeypatch.setattr(time, "time", lambda: stand_in_clock.now + 1000)
    frames = Frames(robot)
    for pkt in frames.frames:
        pkt.timestamp = time.time() + 0.004
    first = frames.reader.read()
    assert first.sampled_monotonic_s == time.monotonic()
    stand_in_clock.sleep(0.01)
    assert frames.reader.read().sample_id == first.sample_id
    frames.gripper.timestamp = time.time() + 0.006
    with pytest.raises(FeedbackError, match="future"):
        frames.reader.read()


@pytest.mark.parametrize("recovery", [True, False])
def test_delayed_power_after_cancel_is_latched(folded_pair, stand_in_clock, recovery):
    service, left, right, request = folded_pair
    if not recovery:
        left.position = right.position = ARM_HOME
    read = left.read
    owner, token = service.authority.owner, service.authority.token

    def interrupt_after_send():
        sent = time.monotonic()

        def delayed(**kwargs):
            if time.monotonic() >= sent + 0.025:
                left.codes = (64,) * 6 + (0,)
            return read(**kwargs)

        left.read = delayed
        service.release(owner)

    left.enable = interrupt_after_send
    with pytest.raises(RuntimeError, match="expired"):
        if recovery:
            request()
        else:
            service.enable(owner, token, ["left"])
    assert service.error and service.hardware.pending_enable == "left"
    assert service.status()["motors"]["left"] == "unknown"
    assert not right.log


def test_rest_cancel_before_enable_does_not_latch_power(folded_pair):
    service, left, _, request = folded_pair
    left.set_motion_mode = lambda mode: service.release(service.authority.owner)
    with pytest.raises(RuntimeError, match="expired"):
        request()
    assert service.hardware.pending_enable is None and service.error is None
