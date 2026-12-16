import json
import sys
from pathlib import Path
from unittest.mock import patch

import pytest

from pear.deploy.station.cli import StationCommand
from pear.deploy.station.control.robots.piper.commands.commands import PiperCommands
from piper_rigs import SIMULATION, simulated_station


def command(*args, overrides=()):
    argv = ["pear-station", "piper", *args, "--config", str(SIMULATION), *overrides]
    with patch.object(sys, "argv", argv):
        return StationCommand.from_command_line().subcommand().command


def test_command_discovery_and_confirmation():
    assert dict(StationCommand.robot_commands())["piper"] is PiperCommands
    assert {c.NAME for c in PiperCommands.COMMAND_CLASSES} == {
        "service",
        "start",
        "cameras",
        "check",
        "calibrate",
        "preflight",
        "pose",
        "snapshot",
        "workspace-check",
        "recover-rest",
        "home",
        "gripper-check",
        "smoke",
        "accuracy-check",
    }
    for args in (["home"], ["smoke", "--side", "left"], ["gripper-check", "right", "open"]):
        with pytest.raises(ValueError, match="--yes"):
            command(*args)
    assert command("check").run() == dict(backend="simulated", sdk=None, motion_blockers=[])


def test_snapshot_writes_all_final_views(tmp_path):
    info = command(
        "snapshot",
        "--frames",
        "2",
        overrides=[
            f"run_dir={tmp_path}",
            "robot.cameras=[{role: left, serial: a, rotate_deg: 90}, {role: top, serial: b}, {role: right, serial: c}]",
        ],
    ).run()
    page = Path(info["index"])
    assert page.is_file()
    assert info["cameras"]["left"]["size"] == (480, 640)
    for role in ["left", "top", "right"]:
        assert f"{role}.png" in page.read_text() and page.with_name(f"{role}.png").is_file()
        assert info["cameras"][role]["samples"] >= 2


def test_accuracy_scoring_is_external_and_offline(tmp_path):
    args = ("accuracy-check", "--side", "left")
    info = command(*args).run()
    assert info["dry_run"] and info["external_accuracy_passed"] is None
    samples = tmp_path / "measurements.json"
    actual = [pose["tcp_m"] for pose in info["poses"]]
    for offsets, passed in (
        ([3.0, 3.0, 3.0, 3.0, 3.0, 6.0], True),
        ([2.0, 2.0, 2.0, 2.0, 2.0, 5.0], True),
        ([2.0, 2.0, 2.0, 2.0, 2.0, 7.0], False),
        ([4.0] * 6, False),
    ):
        samples.write_text(json.dumps([[x + dx / 1000, y, z] for (x, y, z), dx in zip(actual, offsets, strict=True)]))
        result = command(*args, "--measurements", str(samples)).run()
        assert result["external_accuracy_passed"] is passed and result["max_mm"] == pytest.approx(max(offsets))
    samples.write_text("[[1,2,3]]")
    with pytest.raises(ValueError, match="six finite"):
        command(*args, "--measurements", str(samples)).run()
    with pytest.raises(ValueError, match="separately"):
        command(*args, "--yes", "--measurements", str(samples)).run()
    samples.write_text(json.dumps([[0.0, False, 0.1]] * 6))
    with pytest.raises(ValueError, match="six finite"):
        command(*args, "--measurements", str(samples)).run()
    with pytest.raises(ValueError, match="dwell"):
        command(*args, "--dwell-s", "nan").run()


def test_preflight_and_pose_do_not_take_control_and_start_is_idempotent():
    with simulated_station() as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        before = reader.call("get_status")
        assert command("service", "start", overrides=overrides).run()["id"] == before["id"]
        assert command("preflight", overrides=overrides).run()["motors"] == dict(left="disabled", right="disabled")
        assert command("pose", overrides=overrides).run()["model"]["right_arm"]["y"] == -30.0
        preview = command("recover-rest", "--side", "left", overrides=overrides).run()
        assert preview["dry_run"] and "no folded-stop" in preview["motion_blockers"][0]
        with pytest.raises(ValueError, match="--confirm"):
            command("service", "stop", overrides=overrides).run()
        after = reader.call("get_status")
        assert not after["control_claimed"] and after["writes"] == before["writes"]


def test_geometry_changes_require_a_new_service():
    unmeasured = ["robot.geometry.base_spacing_m=null", "robot.geometry.workspace_z_min_m=null"]
    with simulated_station(*unmeasured) as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        before = reader.call("get_status")
        pre = command("preflight", overrides=overrides + unmeasured).run()
        assert pre["at_model_home"] and pre["motion_blockers"]
        local = command("pose", overrides=overrides + unmeasured).run()
        assert local["model"] is None
        assert local["tcp_in_each_base"]["left"]["position_m"][1] == pytest.approx(0, abs=0.001)

        with pytest.raises(ValueError, match="configuration mismatch"):
            command("preflight", overrides=overrides).run()
        with pytest.raises(SystemExit):
            command("service", "commission-geometry", overrides=overrides)
        after = reader.call("get_status")
        assert after["config_id"] == before["config_id"]
        assert not after["control_claimed"] and after["writes"] == dict(left=0, right=0)


def test_preflight_reports_all_excessive_endpoint_offsets_without_arbitrary_clamping(monkeypatch):
    from pear.deploy.station.control.robots.piper.hardware.arms import SimulatedHardware

    original = SimulatedHardware.connect

    def connect(hw):
        original(hw)
        hw.positions.update(left=(0, -0.0363, 0.0212, 0, 0.49, 0, 0.997), right=(0, -0.035, -0.003, 0, 0.58, 0, 0.996))

    monkeypatch.setattr(SimulatedHardware, "connect", connect)
    with simulated_station() as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        report = command("preflight", overrides=overrides).run()
        assert not report["at_model_home"]
        assert all(j in report["motion_blockers"][0] for j in ("left.J2", "left.J3", "right.J2"))
        assert reader.call("get_status")["writes"] == dict(left=0, right=0)


def test_service_status_monitor_cannot_take_control_or_restart(capsys):
    with pytest.raises(ValueError, match="watch-s"):
        command("service", "start", "--watch-s", "5").run()
    with simulated_station() as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        state = reader.call("get_status")
        assert command("service", "status", "--watch-s", "0.05", overrides=overrides).run() is None
        samples = [json.loads(row) for row in capsys.readouterr().out.splitlines()]
        assert len(samples) == 2 and samples[-1]["elapsed_s"] >= 0.05
        for sample in samples:
            assert sample["id"] == state["id"] and not sample["control_claimed"]
            assert sample["writes"] == {"left": 0, "right": 0} and not sample["idle_feedback_outages"]


def test_start_requires_home_before_gui_and_releases_only_the_lease(monkeypatch):
    from pear.deploy.station.cli import GUICommand
    from pear.deploy.station.control.robots.piper.hardware.arms import SimulatedHardware
    from pear.deploy.station.gui.server.launcher import GUILauncher

    original = SimulatedHardware.connect

    def connect(hw):
        original(hw)
        hw.positions["left"] = (0.12, 0.1, -0.1, 0, 0, 0, 0.8)
        hw.positions["right"] = (-0.1, 0.05, -0.05, 0, 0, 0, 1)

    monkeypatch.setattr(SimulatedHardware, "connect", connect)
    monkeypatch.setattr(GUILauncher, "read_health", lambda self: None)
    with simulated_station() as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        before = reader.call("get_status")
        launched = []

        def gui(self):
            status = reader.call("get_status")
            assert status["id"] == before["id"] and status["state"] == "HOLD"
            assert not status["control_claimed"] and set(status["motors"].values()) == {"enabled"}
            for s in reader.call("get_state").values():
                assert s["position"] == pytest.approx([0] * 6 + [1])
            launched.append(self.is_detached)

        monkeypatch.setattr(GUICommand, "run", gui)
        plan = command("start", overrides=overrides).run()
        assert plan["dry_run"] and not plan["motion_blockers"] and not plan["recover_sides"]
        assert plan["home_seconds_estimate"] > 0 and not launched
        assert reader.call("get_status")["writes"] == before["writes"]
        command("start", "--yes", "--detach", overrides=overrides).run()
        assert launched == [True]


@pytest.mark.parametrize("j5, blocked", [(0.53, False), (0.60, True)])
def test_start_checks_recovery_target_and_ownership_before_writes(monkeypatch, j5, blocked):
    from pear.deploy.station.cli import GUICommand
    from pear.deploy.station.control.robots.piper.hardware.arms import SimulatedHardware
    from pear.deploy.station.gui.server.launcher import GUILauncher

    original = SimulatedHardware.connect

    def connect(hw):
        original(hw)
        hw.positions["left"] = (0, -0.035, 0.031, 0, 0, 0, 0.997)
        hw.positions["right"] = (0, -0.035081, 0.031765, 0, j5, 0, 0.996)

    monkeypatch.setattr(SimulatedHardware, "connect", connect)
    monkeypatch.setattr(GUICommand, "run", lambda self: pytest.fail("GUI launched before Home"))
    monkeypatch.setattr(GUILauncher, "read_health", lambda self: None)
    with simulated_station() as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        status = reader.call("get_status")
        token = reader.call("acquire_control", config_id=status["config_id"])
        try:
            with pytest.raises(RuntimeError, match="busy"):
                command("start", "--yes", overrides=overrides).run()
        finally:
            reader.call("release_control", token=token)
        preview = command("start", overrides=overrides).run()
        assert preview["recover_sides"] == ["left", "right"]
        if blocked:
            assert "no recovery target" in preview["motion_blockers"][0]
            with pytest.raises(RuntimeError, match="right.shoulder"):
                command("start", "--yes", overrides=overrides).run()
        else:
            assert not preview["motion_blockers"] and preview["home_seconds_estimate"] > 0
            assert preview["recovery_targets"]["right"][4] < j5
        after = reader.call("get_status")
        assert not after["control_claimed"] and status["writes"] == after["writes"]
        assert set(after["motors"].values()) == {"disabled"}


@pytest.mark.parametrize("fail_first", [False, True])
def test_start_recovers_both_in_one_request_and_does_not_retry(monkeypatch, fail_first):
    from pear.deploy.station.control.robots.piper.commands.start import start_station
    from pear.deploy.station.control.robots.piper.hardware.arm_state import bounded_hold
    from pear.deploy.station.control.robots.piper.hardware.arms import SimulatedHardware
    from pear.deploy.station.control.robots.piper.service.server import PiperHardwareService

    original = SimulatedHardware.connect

    def connect(hw):
        original(hw)
        hw.positions["left"] = (0, -0.03632, 0.03742, 0.06484, 0.41331, 0, 0.997)
        hw.positions["right"] = (0, -0.035081, 0.031765, 0, 0.451656, 0, 0.996)

    requests = []

    def recover(service, owner, token, data):
        service.authority.require(owner, token)
        assert data["confirm"] is True and service.loop is None
        side = data["side"]
        assert side == "both"
        requests.append((side, token))
        if fail_first:
            raise RuntimeError("injected recovery failure")
        hw = service.hardware
        targets = bounded_hold(hw.positions, service.config.joint_limits(), recovery=True)
        hw.positions.update(targets)
        hw.last_target.update(targets)
        hw.enabled.update(targets)
        return {"side": side, "phase": "complete"}

    monkeypatch.setattr(SimulatedHardware, "connect", connect)
    monkeypatch.setattr(PiperHardwareService, "recover_rest", recover)
    with simulated_station() as (settings, reader):
        launched = []
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        pair = command("recover-rest", "--side", "both", overrides=overrides).run()
        preview = command("start", overrides=overrides).run()
        assert pair["dry_run"] and not pair["motion_blockers"]
        assert pair["target"] == preview["recovery_targets"] and set(pair["target"]) == {"left", "right"}
        assert not requests

        def run():
            return start_station(
                settings,
                execute=True,
                start_service=lambda robot: reader.call("get_status"),
                launch_gui=lambda: launched.append(True),
            )

        if fail_first:
            with pytest.raises(RuntimeError, match="injected"):
                run()
            assert len(requests) == 1 and not launched
            assert set(reader.call("get_status")["motors"].values()) == {"disabled"}
        else:
            run()
            assert [k for k, _ in requests] == ["both"]
            assert launched == [True]
            assert reader.call("get_status")["state"] == "HOLD"
        assert not reader.call("get_status")["control_claimed"]


def test_start_and_preflight_allow_empty_wrist_boxes_and_preserve_camera_roles(monkeypatch):
    from pear.deploy.station.control.robots.piper.robot import PiperRobot

    original = PiperRobot.make_configs

    def without_boxes(robot):
        control, cfg = original(robot)
        cfg.geometry.wrist_boxes.clear()
        assert {c.role for c in cfg.cameras} == {"left", "right", "top"}
        return control, cfg

    monkeypatch.setattr(PiperRobot, "make_configs", without_boxes)
    with simulated_station() as (settings, reader):
        overrides = [
            f"robot.hardware_service.socket_path={settings.robot.hardware_service.socket_path}",
            "control.settle_window_s=0.1",
        ]
        for name in ("start", "preflight", "check"):
            info = command(name, overrides=overrides).run()
            assert not info["motion_blockers"]
            assert info["unmodeled_wrist_cameras"] == ["left", "right"]
        assert not reader.call("get_status")["control_claimed"]
        with PiperRobot(settings) as robot:
            assert robot.wait_settled(5)["arrival"]["settled"]


def test_status_after_settings_change_remains_read_only(capsys):
    from pear.deploy.station.control.robots.piper.robot import PiperRobot

    argv = [
        "pear-station",
        "piper",
        "service",
        "status",
        "--config",
        str(PiperRobot.CONFIG_PATH.with_name("station.example.yaml")),
    ]
    with patch.object(sys, "argv", argv):
        status = StationCommand.from_command_line().subcommand().command
    with patch("pear.deploy.station.control.robots.piper.service.protocol.Connection") as connection:
        client = connection.return_value.__enter__.return_value
        client.call.return_value = {"config_id": "old", "state": "FAULT"}
        assert status.run() == client.call.return_value
        assert "Site settings differ" in capsys.readouterr().err
        client.call.assert_called_once_with("get_status")


def test_changed_workspace_does_not_send_shutdown():
    from pear.deploy.station.control.robot import ActionMode
    from pear.deploy.station.control.robots.piper.robot import PiperRobot
    from pear.deploy.station.control.robots.piper.service.protocol import fingerprint

    site = PiperRobot.CONFIG_PATH.with_name("station.example.yaml")
    argv = ["pear-station", "piper", "service", "stop", "--config", str(site), "--confirm"]
    with patch.object(sys, "argv", [*argv, "robot.geometry.workspace_z_min_m=0.010"]):
        old = StationCommand.from_command_line().subcommand().command.new_robot(ActionMode.JOINT)
    with patch.object(sys, "argv", [*argv, "robot.geometry.workspace_z_min_m=-0.010"]):
        stop = StationCommand.from_command_line().subcommand().command
    with patch("pear.deploy.station.control.robots.piper.service.protocol.Connection") as connection:
        client = connection.return_value.__enter__.return_value
        client.call.return_value = {
            "config_id": fingerprint(old.control_config, old.robot_config),
            "control_claimed": False,
            "motors": {"left": "enabled", "right": "enabled"},
        }
        with pytest.raises(ValueError, match="Service configuration mismatch") as mismatch:
            stop.run()
        assert "enabled" in str(mismatch.value) and "without --config" in str(mismatch.value)
        client.call.assert_called_once_with("get_status")
