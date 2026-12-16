"""Process ownership and terminal behaviour of the PiPER experiment entry point."""

import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import Mock, patch

import pytest

from pear.deploy.station.control.robots.piper.commands.foreground import ForegroundService


def test_foreground_child_inherits_terminal_and_is_reaped(capfd):
    owner = ForegroundService()
    process = owner.spawn([sys.executable, "-c", "print('child log')"])
    process.wait(timeout=5)
    owner.finish()
    out, err = capfd.readouterr()
    assert "child log" in out
    assert str(process.pid) in err and "exited (0)" in err


def test_foreground_exit_closes_only_the_spawned_service_with_motors_enabled():
    from pear.deploy.station.control.robot import ActionMode
    from pear.deploy.station.control.robots.piper.commands.commands import Service
    from pear.deploy.station.control.robots.piper.robot import PiperRobot
    from pear.deploy.station.control.robots.piper.service.protocol import Connection
    from piper_rigs import SIMULATION, simulation

    with TemporaryDirectory(prefix="pear-test-") as directory:
        path = Path(directory) / "sim.sock"
        overrides = [f"robot.hardware_service.socket_path={path}"]
        robot = PiperRobot(simulation(*overrides), action_mode=ActionMode.JOINT)
        owner = ForegroundService()
        try:
            status = Service.start(robot, SIMULATION, overrides, foreground=owner)
            assert status["backend"] == "simulated"
            with robot:
                pass
            other = ForegroundService()
            assert Service.start(robot, SIMULATION, overrides, foreground=other)["id"] == status["id"]
            other.finish()
            with Connection(path) as reader:
                state = reader.call("get_status")
                assert state["motors"] == {"left": "enabled", "right": "enabled"}
                assert not state["control_claimed"]
        finally:
            owner.finish()
        assert owner.process.returncode == 0
        assert not path.exists()


def test_gui_exit_releases_piper_without_polling_motor_state():
    from pear.deploy.station.gui.console.console import Console
    from pear.deploy.station.gui.server.server import GUIServer

    console = Mock()
    console.robot.PERSISTENT_HARDWARE = True
    console.worker = None
    assert GUIServer.stop_for_exit(None, console)
    Console.close(console)
    console.robot_status.assert_not_called()
    console.robot.close.assert_called_once()
    console.preview.close.assert_called_once()


@pytest.mark.parametrize("args,code", [(["--help"], 0), (["--unsupported"], 2), (["--status", "--yes"], 2), ([""], 2)])
def test_launcher_never_turns_extra_arguments_into_motion(args, code, tmp_path):
    script = Path(__file__).resolve().parents[3] / "start-piper"
    result = subprocess.run([script, *args], cwd=tmp_path, capture_output=True, timeout=5)
    assert result.returncode == code


def test_shell_launch_resolves_local_station_once(tmp_path):
    import shutil

    script = Path(__file__).resolve().parents[3] / "start-piper"
    home = tmp_path / "workspace with spaces"
    cli = home / ".station/envs/station/bin/pear-station"
    cli.parent.mkdir(parents=True)
    cli.write_text('#!/bin/sh\nprintf "%s\\n" "$WORK_DIR" "$@"\n')
    cli.chmod(0o700)
    shutil.copy2(script, home / script.name)
    for args, operation in [([], ["start"]), (["--status"], ["service", "status"])]:
        output = subprocess.check_output([home / script.name, *args], cwd=tmp_path, text=True, timeout=5)
        assert output.splitlines() == [
            str(home / ".station"),
            "piper",
            *operation,
            "--config",
            str(home / "piper_station.yaml"),
            *([] if args else ["--yes"]),
        ]


def test_occupied_gui_port_stops_before_hardware():
    from pear.deploy.station.cli import StationCommand
    from pear.deploy.station.control.robots.piper.commands.commands import Service
    from pear.deploy.station.control.robots.piper.robot import PiperRobot
    from pear.deploy.station.gui.server.launcher import GUILauncher, ModelsConfig

    argv = [
        "pear-station",
        "piper",
        "start",
        "--config",
        str(PiperRobot.CONFIG_PATH.with_name("station.example.yaml")),
        "--yes",
    ]
    with patch.object(sys, "argv", argv):
        command = StationCommand.from_command_line().subcommand().command
    with (
        patch.object(ModelsConfig, "from_station_config"),
        patch.object(GUILauncher, "read_health", return_value={"pid": 5}),
        patch.object(Service, "start") as start,
    ):
        with pytest.raises(RuntimeError, match="GUI already running"):
            command.run()
        start.assert_not_called()


@pytest.mark.parametrize("right", ["disabled", "unowned"])
def test_restarted_station_accepts_powered_arms_in_monitoring(right):
    from pear.deploy.station.control.robots.piper.commands.start import startup_plan
    from pear.deploy.station.control.robots.piper.robot import PiperRobot
    from piper_rigs import ARM_HOME, simulation

    robot = PiperRobot(simulation())
    reader = Mock(config_id="same")
    status = dict(
        config_id="same",
        id="new",
        state="MONITORING",
        control_claimed=True,
        fault=None,
        motors={"left": "unowned", "right": right},
    )
    folded = (0.02, -0.035, 0.03, 0, 0, 0, 0.997)
    reader.call.side_effect = [status, {"left": {"position": ARM_HOME}, "right": {"position": folded}}]
    plan = startup_plan(robot.control_config, robot.robot_config, reader, claimed=True)
    assert plan["recover_sides"] == ["right"] and not plan["motion_blockers"]


@pytest.mark.parametrize("state,motor", [("MONITORING", "partial"), ("MONITORING", "unknown"), ("HOLD", "unowned")])
def test_invalid_motor_state_is_rejected_before_planning(state, motor):
    from pear.deploy.station.control.robots.piper.commands.start import startup_plan

    reader = Mock(config_id="same")
    reader.call.return_value = dict(
        config_id="same",
        state=state,
        control_claimed=True,
        fault=None,
        motors={"left": "disabled", "right": motor},
    )
    with pytest.raises(RuntimeError, match="Unconfirmed actuator"):
        startup_plan(None, None, reader, claimed=True)
    reader.call.assert_called_once_with("get_status")


@pytest.mark.parametrize("problem", [None, "fault", "home", "handoff"])
def test_foreground_startup_order_and_failures(problem):
    from pear.deploy.station.control.robots.piper.commands import start

    events = []
    state = dict(
        id="same", control_claimed=False, state="HOLD", fault=None, motors={"left": "enabled", "right": "enabled"}
    )

    def service(robot):
        events.append("service")
        return state | {"fault": "fault" if problem == "fault" else None}

    def home(*, approve_plan):
        events.append("home")
        assert approve_plan({"collision_checked": True})
        assert not approve_plan({"collision_checked": False})
        return {"results": {side: {"gripper_open": True, "reached": problem != "home"} for side in ("left", "right")}}

    with patch.object(start, "StartupRobot") as factory, patch.object(start, "Connection") as connection:
        robot = factory.return_value
        robot.robot_config.hardware_service.socket_path = None
        robot.__enter__.side_effect = lambda: events.append("enable")
        robot.__exit__.side_effect = lambda *args: events.append("release")
        robot.home.side_effect = home
        feedback = {"mode": [1, 1], "codes": [64] * 6 + [192], "position": [0] * 6 + [1]}
        connection.return_value.__enter__.return_value.call.side_effect = [
            state | {"control_claimed": problem == "handoff"},
            {"left": feedback, "right": feedback},
        ]

        def launch():
            start.start_station({}, execute=True, start_service=service, launch_gui=lambda: events.append("gui"))

        if problem:
            with pytest.raises(RuntimeError):
                launch()
        else:
            launch()
        expected = ["service"] if problem == "fault" else ["service", "enable", "home", "release"]
        assert events == expected + ([] if problem else ["gui"])


def test_background_sigterm_exits_cleanly_and_unlinks_socket():
    from piper_rigs import SIMULATION, wait_for

    with TemporaryDirectory(prefix="pear-test-") as directory:
        path = Path(directory) / "sim.sock"
        with subprocess.Popen(
            [
                sys.executable,
                "-m",
                "pear.deploy.station.control.robots.piper.service.server",
                str(SIMULATION),
                f"robot.hardware_service.socket_path={path}",
            ]
        ) as process:
            try:
                wait_for(path.exists, timeout=10)
            finally:
                process.terminate()
                assert process.wait(timeout=10) == 0
            assert not path.exists()
