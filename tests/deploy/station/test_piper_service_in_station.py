import io
import socket
import threading
import time
from concurrent.futures import ThreadPoolExecutor

import pytest

from pear.deploy.station.control.joint.trajectory import JointMove
from pear.deploy.station.control.robot import ActionMode
from pear.deploy.station.control.robots.piper.hardware.arms import SimulatedHardware
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.piper.service.authority import Authority
from pear.deploy.station.control.robots.piper.service.client import PiperClient, RemoteControlLoop
from pear.deploy.station.control.robots.piper.service.protocol import (
    MAX_BYTES,
    VERSION,
    Connection,
    encode,
    fingerprint,
    prepare_directory,
    read_message,
    socket_path,
)
from piper_rigs import HOME, simulated_station, simulation, wait_for


def test_lease_revokes_once_and_old_heartbeat_cannot_reclaim():
    authority = Authority(0.5)
    stopped = []

    def stop():
        stopped.append(True)

    a, b = object(), object()
    key = authority.acquire(a)
    cancel = authority.cancel
    with pytest.raises(RuntimeError):
        authority.acquire(b)
    with pytest.raises(RuntimeError):
        authority.require(b, key)
    authority.cancel.deadline = 0.0
    assert cancel.is_set()
    with pytest.raises(RuntimeError):
        authority.heartbeat(key)
    authority.expire(stop)
    assert cancel.is_set() and stopped == [True]
    new_key = authority.acquire(b)
    authority.release(a, stop)
    authority.heartbeat(new_key)
    assert not authority.cancel.is_set() and stopped == [True]
    with pytest.raises(RuntimeError):
        authority.heartbeat(key)


def test_local_protocol_bounds_and_directory_permissions(tmp_path):
    with pytest.raises(ValueError):
        encode({"data": "x" * MAX_BYTES})
    with pytest.raises(ValueError):
        encode({"bad": float("nan")})
    for bad in (b"[]\n", b'{"x":NaN}\n', b"{}", b"a" * MAX_BYTES + b"\n"):
        with pytest.raises(ValueError):
            read_message(io.BytesIO(bad))
    folder = tmp_path / "shared"
    folder.mkdir()
    folder.chmod(0o755)
    with pytest.raises(RuntimeError, match="private"):
        prepare_directory(folder / "service.sock")


def test_local_service_rejects_replay_expiry_and_wrong_identity():
    with simulated_station() as (settings, reader):
        path = socket_path(PiperRobot(settings).robot_config.hardware_service)
        assert path.stat().st_mode & 0o777 == 0o600
        with pytest.raises(ValueError, match="differ"):
            reader.call("acquire_control", config_id="other")
        with pytest.raises(RuntimeError, match="confirm"):
            reader.call("shutdown", confirm=False)
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(1)
            sock.connect(str(path))
            frame = encode(dict(op="get_status", version=VERSION, deadline=time.monotonic() - 1, sequence=1, data={}))
            sock.sendall(frame)
            with sock.makefile("rb") as stream:
                assert read_message(stream)["error"] == "ValueError"
                sock.sendall(frame)
                with pytest.raises(EOFError):
                    read_message(stream)
        assert reader.call("get_status")["writes"] == dict(left=0, right=0)


def test_single_arm_authority_is_enforced_before_dispatch_and_expands_only_on_request():
    with simulated_station() as (settings, reader):
        status = reader.call("get_status")
        with PiperRobot(settings, action_mode=ActionMode.JOINT, sides=("left",)) as robot:
            with pytest.raises(RuntimeError, match="Another controller"):
                PiperClient(robot.control_config, robot.robot_config)
            with pytest.raises(RuntimeError, match="Release control"):
                reader.call("shutdown", confirm=True)
            loop = robot.control_loop
            before = loop.snapshot()
            assert reader.call("get_status")["motors"] == dict(left="enabled", right="disabled")
            goal = LAYOUT.split(HOME)
            goal["right"] = (0.04, *goal["right"][1:])
            with pytest.raises(ValueError, match="outside"):
                loop.move(goal)
            with pytest.raises(ValueError, match="outside"):
                loop.begin_grippers({"right": False})
            with pytest.raises(RuntimeError, match="expired"):
                reader.call("interrupt", token="invalid")
            loop.stop()
            with pytest.raises(ValueError, match="invalidated"):
                loop.client.call(
                    "execute", generation=before["generation"], kind="grippers", start=HOME, directions={"left": False}
                )
            assert reader.call("get_status")["writes"]["right"] == 0
        after = reader.call("get_status")
        assert not after["control_claimed"] and after["id"] == status["id"]
        assert after["motors"]["left"] == "enabled" and after["state"] == "HOLD"
        with PiperRobot(settings, action_mode=ActionMode.JOINT) as robot:
            assert robot.status(True)["hardware"]["motors"] == dict(left="enabled", right="enabled")
            assert reader.call("get_status")["id"] == status["id"]


def test_stop_revokes_pending_enable_before_the_control_loop_exists(monkeypatch):
    entered, proceed = threading.Event(), threading.Event()
    enable = SimulatedHardware.enable

    def delayed_enable(hw, sides, check_owner, checker):
        entered.set()
        assert proceed.wait(3)
        enable(hw, sides, check_owner, checker)

    monkeypatch.setattr(SimulatedHardware, "enable", delayed_enable)
    with simulated_station() as (settings, reader), ThreadPoolExecutor(1) as pool:
        robot = PiperRobot(settings, action_mode=ActionMode.JOINT)
        opening = pool.submit(robot.open)
        try:
            assert entered.wait(3)
            assert reader.call("get_status")["control_claimed"]
            robot.stop()
            assert not reader.call("get_status")["control_claimed"]
        finally:
            proceed.set()
        with pytest.raises(RuntimeError, match="expired"):
            opening.result(timeout=3)
        status = reader.call("get_status")
        assert not status["fault"] and status["state"] == "MONITORING"
        assert status["motors"] == dict(left="disabled", right="disabled")
        assert status["writes"] == dict(left=0, right=0)
        with robot:
            assert reader.call("get_status")["state"] == "HOLD"


@pytest.mark.parametrize("disconnect", [True, False])
def test_disconnect_or_silent_lease_expiry_brakes_without_auto_resume(disconnect):
    with simulated_station() as (settings, reader):
        robot = PiperRobot(settings, action_mode=ActionMode.JOINT)
        cfg = robot.robot_config
        with robot:
            pass
        path = socket_path(cfg.hardware_service)
        with Connection(path) as connection:
            token = connection.call("acquire_control", config_id=fingerprint(robot.control_config, cfg))
            snapshot = connection.call("enable", token=token, sides=list(LAYOUT.arms))
            goal = (0.85, *HOME[1:])
            move = JointMove.build(HOME, goal, cfg.joint_limits(), LAYOUT)
            invalid = dict(kind="move", start=HOME, goal=goal, generation=snapshot["generation"])
            with pytest.raises(ValueError, match="caps"):
                connection.call("execute", token=token, motion_caps=[[10] * 14] * 3, **invalid)
            running = connection.call("execute", token=token, motion_caps=move.motion_caps, **invalid)
            assert running["status"] == "RUNNING"
            wait_for(lambda: reader.call("get_state")["left"]["position"][0] > 0)
            if disconnect:
                connection.close()
            wait_for(lambda: not reader.call("get_status")["control_claimed"])
            with pytest.raises(RuntimeError, match="expired"):
                reader.call("heartbeat", token=token)
        wait_for(lambda: reader.call("get_status")["state"] == "HOLD")
        stopped = reader.call("get_state")["left"]["position"]
        assert 0 < stopped[0] < goal[0]
        with robot:
            assert robot.status()["status"] == "READY"
            assert robot.observe()["joint_positions"][0] == stopped[0]
            assert robot.control_loop.snapshot()["motion"]["end_reason"] in ("stopped", "cancelled")
        assert reader.call("get_state")["left"]["position"] == stopped


def test_hardware_identity_includes_control_and_geometry_contract_only():
    def identity(*args):
        robot = PiperRobot(simulation(*args))
        return fingerprint(robot.control_config, robot.robot_config)

    baseline = identity()
    for override in (
        "hardware_service.lease_s=0.8",
        "geometry.tcp_z_offset_m=0.14",
        "geometry.flange_roll_offset_rad=0.1",
        "arms.left.joint_speed_percent=90",
        "arms.right.gripper_force_n=2",
    ):
        assert identity("robot." + override) != baseline
    assert identity("robot.position_tolerance=0.019", "robot.home.speed_scale=0.9") == baseline


def test_config_mismatch_preserves_live_diagnostics():
    with simulated_station() as (settings, _):
        settings.robot.hardware_service.lease_s = 0.8
        status = PiperRobot(settings).status(True)
        assert status["hardware"]["config_mismatch"]
        assert status["hardware"]["motors"] == dict(left="disabled", right="disabled")


def test_cancelled_enable_returns_no_snapshot_and_shutdown_is_idempotent():
    from unittest.mock import Mock

    client = Mock()
    client.call.return_value = dict(generation=1, status="HOLD", targets={}, fault=None)
    client.interrupt.return_value = None
    loop = RemoteControlLoop(client, None, None)
    loop.stop()
    loop.shutdown()
    assert loop.status == "CLOSED"
    client.interrupt.assert_called_once()


def test_interrupted_command_releases_through_independent_connection(monkeypatch):
    with simulated_station() as (settings, reader):
        with PiperRobot(settings, action_mode=ActionMode.JOINT) as robot:
            client = robot.control_loop.client

            def interrupted(*args, **kwargs):
                raise KeyboardInterrupt

            monkeypatch.setattr(client.connection, "call", interrupted)
            with pytest.raises(KeyboardInterrupt):
                client.call("snapshot")
            assert client.done.is_set() and client.revoked
            assert not reader.call("get_status")["control_claimed"]
            assert robot.status(True)["session_closed"]


def test_transient_heartbeat_timeout_reconnects_without_replaying_commands(monkeypatch):
    connections = []
    call = Connection.call
    renewed = threading.Event()

    def flaky(self, op, **kwargs):
        if op == "heartbeat":
            connections.append(self)
            if len(connections) == 1:
                raise TimeoutError("late heartbeat")
            result = call(self, op, **kwargs)
            renewed.set()
            return result
        return call(self, op, **kwargs)

    monkeypatch.setattr(Connection, "call", flaky)
    with simulated_station() as (settings, reader):
        robot = PiperRobot(settings)
        client = PiperClient(robot.control_config, robot.robot_config)
        try:
            assert renewed.wait(2)
            assert connections[0] is not connections[1]
            assert not client.done.is_set() and reader.call("get_status")["control_claimed"]
        finally:
            client.close()


def test_failed_second_enable_resumes_original_loop(monkeypatch):
    with simulated_station() as (settings, reader):
        with PiperRobot(settings, action_mode=ActionMode.JOINT, sides=("left",)):
            pass

        def fail(*args):
            raise RuntimeError("Second arm unavailable")

        monkeypatch.setattr(SimulatedHardware, "enable", fail)
        with pytest.raises(RuntimeError, match="Second arm"):
            PiperRobot(settings, action_mode=ActionMode.JOINT).open()
        assert reader.call("get_status")["state"] == "HOLD"
        with PiperRobot(settings, action_mode=ActionMode.JOINT, sides=("left",)) as robot:
            robot.control_loop.move(LAYOUT.split((0.02, *HOME[1:])))
            assert robot.wait_settled(2)["arrival"]["reached"]


def test_sequence_window_allows_longer_validation_but_still_expires(monkeypatch):
    from pear.deploy.station.control.robots.piper.service.server import PiperHardwareService

    def timeout(self, data, deadline):
        assert 0.5 < deadline - time.monotonic() <= 2.0
        raise TimeoutError("Validation expired")

    monkeypatch.setattr(PiperHardwareService, "_sequence", timeout)
    with simulated_station() as (settings, _), PiperRobot(settings, action_mode=ActionMode.JOINT) as robot:
        client = robot.control_loop.client
        with pytest.raises(TimeoutError, match="Validation expired"):
            client.call("execute", kind="sequence", positions=[HOME], start=HOME)
        assert not client.done.is_set()
        assert client.call("snapshot")["status"] == "HOLD"
