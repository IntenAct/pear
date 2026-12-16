"""Piper maintenance commands. Device access is always through the service except for camera capture."""

import json
import math
import subprocess
import sys
import time
from pathlib import Path

from pear.deploy.station.control.commands import RobotCommand, RobotCommands
from pear.deploy.station.control.robots.piper.commands.accuracy_check import PiperAccuracyCheck
from pear.deploy.station.control.robots.piper.commands.calibrate import Calibrate
from pear.deploy.station.control.robots.piper.layout import BOTH_ARMS, LAYOUT, selected_arms
from pear.deploy.station.control.robots.yam.commands.commands import Cameras


class Service(RobotCommand):
    NAME = "service"
    HELP = "Start, inspect or explicitly stop the persistent local hardware service"
    READS_CONFIG = False

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("operation", choices=["start", "status", "stop"])
        parser.add_argument(
            "--config",
            type=Path,
            help="Status warns on configuration differences. Stop requires a match. "
            "Omit it to address the current user's default service socket.",
        )
        parser.add_argument("--confirm", action="store_true")
        parser.add_argument("--watch-s", type=float, help="For status, stream JSON lines every 5 seconds for this long")
        parser.add_argument("overrides", nargs="*", metavar="key=value")

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.service.protocol import (
            Connection,
            fingerprint,
            socket_path,
        )

        args = self.args
        if args.watch_s is not None and (
            args.operation != "status" or not math.isfinite(args.watch_s) or args.watch_s <= 0
        ):
            raise ValueError("--watch-s requires status and a positive duration")
        robot = self.new_robot(ActionMode.JOINT) if args.config else None
        path = socket_path(robot.robot_config.hardware_service if robot else None)
        if args.operation == "start":
            if not robot:
                raise ValueError("service start requires --config")
            return self.start(robot, args.config, args.overrides)
        try:
            connection = Connection(path)
        except (FileNotFoundError, ConnectionRefusedError):
            if args.operation == "status" and args.watch_s is None:
                return {"state": "OFFLINE", "motors": {"left": "unknown", "right": "unknown"}}
            raise
        with connection as client:
            status = client.call("get_status")
            if robot:
                requested = fingerprint(robot.control_config, robot.robot_config)
                if args.operation == "status" and status["config_id"] != requested:
                    print(
                        "[PiPER] Site settings differ. Showing the running service. Changes apply on next startup.",
                        file=sys.stderr,
                    )
                else:
                    self.check_running_config(status, requested, path)
            if args.operation == "stop":
                if not args.confirm:
                    raise ValueError("Release control, stop motion and use --confirm. Motors may remain powered.")
                return client.call("shutdown", confirm=True)
            if args.watch_s is not None:
                # Keep a single read-only connection. A service restart or a missing
                # response must end the run instead of splicing two sessions together.
                started = time.monotonic()
                identity = status["id"]
                while True:
                    elapsed = time.monotonic() - started
                    print(json.dumps({"observed_unix_s": time.time(), "elapsed_s": elapsed, **status}), flush=True)
                    if elapsed >= args.watch_s:
                        return None
                    time.sleep(min(5.0, args.watch_s - elapsed))
                    status = client.call("get_status")
                    if status["id"] != identity:
                        raise RuntimeError("The service changed during monitoring")
            return status

    @staticmethod
    def check_running_config(status, requested, path, error=ValueError):
        from pear.deploy.station.control.robots.piper.service.protocol import socket_path

        if status["config_id"] == requested:
            return
        hint = (
            "Inspect the default service with 'pear-station piper service status' without --config. "
            if path == socket_path()
            else "Inspect this socket with the original --config and overrides. "
        )
        raise error(
            f"Service configuration mismatch at {path} (running {status['config_id'][:12]}, "
            f"requested {requested[:12]}). Service unchanged. "
            f"Control claimed={status['control_claimed']}, motors={status['motors']}. "
            f"{hint}Release control and wait for motion to stop. Shutdown does not disable motors. "
            "Stop with the running settings before starting with the new settings."
        )

    @staticmethod
    def start(robot, config_path, overrides, *, foreground=None):
        from pear.deploy.station.control.robots.piper.service.protocol import (
            Connection,
            fingerprint,
            prepare_directory,
            socket_path,
        )

        cfg = robot.robot_config
        path = socket_path(cfg.hardware_service)
        if cfg.hardware_service.backend == "socketcan" and any(not a.has_identity for a in cfg.arms.values()):
            raise ValueError("Identify both CAN adapters by serial or USB bus-info first")
        identity = fingerprint(robot.control_config, cfg)
        try:
            with Connection(path) as client:
                current = client.call("get_status")
        except (FileNotFoundError, ConnectionRefusedError):
            current = None
        if current:
            Service.check_running_config(current, identity, path, error=RuntimeError)
            return current
        prepare_directory(path)
        command = [
            sys.executable,
            "-u",
            "-m",
            "pear.deploy.station.control.robots.piper.service.server",
            str(config_path.resolve()),
            *overrides,
        ]
        if foreground is not None:
            process = foreground.spawn(command)
            log = "terminal output"
        else:
            log = path.parent / "piper-service.log"
            with log.open("a") as output:
                process = subprocess.Popen(
                    command, stdin=subprocess.DEVNULL, stdout=output, stderr=subprocess.STDOUT, start_new_session=True
                )
        deadline = time.monotonic() + 20
        while time.monotonic() < deadline and process.poll() is None:
            try:
                with Connection(path, timeout=1) as client:
                    result = client.call("get_status")
                if result["pid"] != process.pid or result["config_id"] != identity:
                    raise RuntimeError("Unexpected service identity")
                # The second adapter can answer the firmware request before its first 40 Hz driver cycle.
                # Wait briefly for a complete initial snapshot, preserving any persistent diagnostic fault.
                if result["uptime_s"] < 1 and result["state"] == "LINK_LOST":
                    time.sleep(0.05)
                    continue
                return result
            except (FileNotFoundError, ConnectionRefusedError, ConnectionResetError, TimeoutError):
                time.sleep(0.1)
        raise RuntimeError(f"Service startup failed or timed out, inspect {log}")


class Start(RobotCommand):
    NAME = "start"
    HELP = "Preview startup. With --yes recover if necessary, enable both arms, open, Home and launch PEAR."
    MOVES_ROBOT = HAS_DRY_RUN = True

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--yes", action="store_true", help="Clear workspace, empty grippers and supervised motion")
        parser.add_argument("--detach", action="store_true", help="Run the GUI in the background after verified Home")

    def run(self):
        from pear.deploy.station.agent_loop.config import ModelsConfig
        from pear.deploy.station.cli import GUICommand
        from pear.deploy.station.control.robots.piper.commands.foreground import ForegroundService
        from pear.deploy.station.control.robots.piper.commands.start import start_station
        from pear.deploy.station.gui.server.launcher import GUILauncher

        args = self.args
        config = self.load_config()
        foreground = None if args.detach or not args.yes else ForegroundService()

        def start_service(robot):
            ModelsConfig.from_station_config(config)
            launcher = GUILauncher(config)
            if launcher.read_health() is not None:
                raise RuntimeError("GUI already running. No startup motion requested.")
            status = Service.start(robot, args.config, args.overrides, foreground=foreground)
            print(f"[PiPER] Service {status['pid']} {status['state']} {status['motors']}", file=sys.stderr)
            return status

        def launch_gui():
            if args.detach:
                return GUICommand(args.config, args.overrides, True).run()
            from pear.deploy.station.gui.server.server import GUIServer

            GUIServer(config, lambda url: print(url, flush=True)).run()

        try:
            return start_station(config, execute=args.yes, start_service=start_service, launch_gui=launch_gui)
        finally:
            if foreground:
                foreground.finish()


class Check(RobotCommand):
    NAME = "check"
    HELP = "Inventory USB and CAN, validate the SDK and list motion blockers"

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.hardware.startup import StartupChecks

        cfg = self.new_robot(ActionMode.JOINT).robot_config
        blockers = cfg.motion_blockers()
        sdk = None
        if cfg.hardware_service.backend != "simulated":
            try:
                sdk = StartupChecks.verify_sdk_revision()
            except (RuntimeError, ImportError) as error:
                blockers.append(str(error))
        inventory = StartupChecks.inventory() if cfg.hardware_service.backend == "socketcan" else {}
        if cfg.geometry.unmodeled_wrist_cameras:
            inventory["unmodeled_wrist_cameras"] = cfg.geometry.unmodeled_wrist_cameras
        return inventory | {"backend": cfg.hardware_service.backend, "sdk": sdk, "motion_blockers": blockers}


class Preflight(RobotCommand):
    NAME = "preflight"
    HELP = "Check live service identity and fresh feedback without enabling any actuator"

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.commands.start import check_motor_state
        from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError, bounded_hold
        from pear.deploy.station.control.robots.piper.service.protocol import Connection, fingerprint, socket_path

        robot = self.new_robot(ActionMode.JOINT)
        cfg = robot.robot_config
        with Connection(socket_path(cfg.hardware_service)) as client:
            status = client.call("get_status")
            if status["config_id"] != fingerprint(robot.control_config, cfg):
                raise ValueError("Service configuration mismatch")
            if status["fault"]:
                raise RuntimeError(status["fault"])
            check_motor_state(status)
            feedback = client.call("get_state")
        positions = {side: values["position"] for side, values in feedback.items()}
        blockers = cfg.motion_blockers()
        try:
            bounded_hold(positions, cfg.joint_limits())
        except (FeedbackError, ValueError) as error:
            blockers.append(str(error))
        import numpy as np

        at_home = all(
            np.all(np.abs(np.subtract(positions[side][:6], cfg.home.arm_pose(side)[:6])) <= cfg.home.joint_tolerance)
            and abs(positions[side][6] - cfg.home.arm_pose(side)[6]) <= cfg.gripper_tolerance
            for side in cfg.LAYOUT.arms
        )
        return {
            **status,
            "feedback": feedback,
            "motion_blockers": blockers,
            "at_model_home": at_home,
            "unmodeled_wrist_cameras": cfg.geometry.unmodeled_wrist_cameras,
        }


class Pose(Preflight):
    NAME = "pose"
    HELP = "Measured joints and model pose via the read-only channel"

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--watch", action="store_true")

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
        from pear.deploy.station.control.robots.piper.service.protocol import Connection, socket_path

        cfg = self.new_robot(ActionMode.JOINT).robot_config
        super().run()
        kinematics = PiperKinematics(cfg)
        with Connection(socket_path(cfg.hardware_service)) as client:
            while True:
                feedback = client.call("get_state")
                joints = {side: values["position"] for side, values in feedback.items()}
                if cfg.geometry.base_spacing_m is None:
                    local = {}
                    for side, q in joints.items():
                        tcp = kinematics.local_pose(side, q)
                        local[side] = {
                            "position_m": tcp[:3, 3].tolist(),
                            "rpy_rad": list(kinematics.matrix_to_rpy(tcp[:3, :3])),
                            "width_m": q[6] * cfg.arms[side].gripper_max_m,
                        }
                    pose = {"joints": joints, "model": None, "tcp_in_each_base": local}
                else:
                    pose = {"joints": joints, "model": kinematics.quantities(cfg.LAYOUT.join(joints)).model_dump()}
                if not self.args.watch:
                    return pose
                print(json.dumps(pose), flush=True)
                time.sleep(0.5)


class Snapshot(RobotCommand):
    NAME = "snapshot"
    HELP = "Save the final oriented and cropped camera views and frame statistics"

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--frames", type=int, default=30)

    def run(self):
        from PIL import Image

        from pear.deploy.station.control.robot import ActionMode

        count = self.args.frames
        if not 1 <= count <= 1800:
            raise ValueError("Expected 1..1800 frames")
        directory = Path(self.load_config().run_dir) / "cameras" / str(time.time_ns())
        directory.mkdir(parents=True)
        cameras = self.new_robot(ActionMode.JOINT).open_cameras()
        seen = {}
        try:
            deadline = time.monotonic() + 20 + count / 10
            while True:
                frames, errors = cameras.read_preview()
                for role, frame in frames.items():
                    seen.setdefault(role, set()).add(frame["frame_number"])
                if not errors and len(seen) == 3 and min(map(len, seen.values())) >= count:
                    frames = cameras.read()
                    break
                if time.monotonic() >= deadline:
                    raise TimeoutError(f"Timed out waiting for camera frames: {errors}")
                time.sleep(0.005)
        finally:
            cameras.close()
        html = ['<!doctype html><meta charset="utf-8"><title>Piper cameras</title>']
        results = {}
        for role in ("top", "left", "right"):
            image = Image.fromarray(frames[role]["rgb"])
            image.save(directory / f"{role}.png")
            ids = seen[role]
            results[role] = {"size": image.size, "samples": len(ids), "missed": max(ids) - min(ids) + 1 - len(ids)}
            html.append(f'<h2>{role}</h2><p>{results[role]}</p><img src="{role}.png" alt="{role}">')
        (directory / "index.html").write_text("\n".join(html))
        return {"index": str(directory / "index.html"), "cameras": results}


class Workspace(RobotCommand):
    NAME = "workspace-check"
    HELP = "Plan representative deltas from zero offline"

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.commands.workspace_check import workspace_check

        return workspace_check(self.new_robot(ActionMode.JOINT).robot_config)


class RecoverRest(RobotCommand):
    NAME = "recover-rest"
    HELP = "Preview folded recovery for one arm or both together. Use --yes to execute."
    MOVES_ROBOT = HAS_DRY_RUN = True

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--side", required=True, choices=(*LAYOUT.arms, BOTH_ARMS))
        parser.add_argument("--yes", action="store_true")

    def run(self):
        from contextlib import closing

        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.commands.start import check_motor_state
        from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError
        from pear.deploy.station.control.robots.piper.hardware.rest import recovery_plan
        from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker
        from pear.deploy.station.control.robots.piper.service.client import PiperClient
        from pear.deploy.station.control.robots.piper.service.protocol import Connection, fingerprint, socket_path

        robot = self.new_robot(ActionMode.JOINT)
        cfg, side = robot.robot_config, self.args.side
        if self.args.yes:
            with closing(PiperClient(robot.control_config, cfg, sides=selected_arms(side))) as client:
                return client.call("recover_rest", side=side, confirm=True)
        with Connection(socket_path(cfg.hardware_service)) as client:
            status = client.call("get_status")
            if status["config_id"] != fingerprint(robot.control_config, cfg):
                raise ValueError("Service configuration mismatch")
            states = client.call("get_state")
        positions = {k: s["position"] for k, s in states.items()}
        blockers = cfg.motion_blockers()
        if status["control_claimed"] or status["state"] != "MONITORING" or status["fault"]:
            blockers.append(status["fault"] or "Service busy")
        try:
            check_motor_state(status)
        except RuntimeError as error:
            blockers.append(str(error))
        target = None
        try:
            target = recovery_plan(cfg, side, positions, CollisionChecker(cfg.geometry))
        except (FeedbackError, ValueError) as error:
            if str(error) not in blockers:
                blockers.append(str(error))
        return dict(
            dry_run=True,
            side=side,
            before=positions if side == BOTH_ARMS else positions[side],
            target=target,
            motion_blockers=blockers,
            unmodeled_wrist_cameras=cfg.geometry.unmodeled_wrist_cameras,
        )


class Home(RobotCommand):
    NAME = "home"
    HELP = "Open both empty grippers and return both arms to zero"
    MOVES_ROBOT = True

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--yes", action="store_true", help="Both grippers can open safely and the path is clear")

    def run(self):
        from pear.deploy.station.control.robot import ActionMode

        with self.new_robot(ActionMode.JOINT) as robot:
            return robot.home(approve_plan=lambda plan: self.args.yes)


class Smoke(RobotCommand):
    NAME = "smoke"
    HELP = "Move J1 on the selected side only and return at reduced speed"
    MOVES_ROBOT = True

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("--side", required=True, choices=("left", "right"))
        parser.add_argument("--yes", action="store_true")

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.robot import PiperRobot

        side = self.args.side
        with PiperRobot(self.load_config(), action_mode=ActionMode.JOINT, sides=(side,)) as robot:
            loop = robot.control_loop
            before = robot.wait_settled(5)["targets"]
            target = {name: list(q) for name, q in before.items()}
            target[side][0] += 0.03 if side == "right" else -0.03
            result = {"before": before[side]}
            for name, goal in (("moved", target), ("returned", before)):
                loop.move(goal, speed_scale=0.25)
                snapshot = robot.wait_settled(15)
                if not snapshot["arrival"]["reached"] or snapshot["motion"]["end_reason"] != "finished":
                    raise RuntimeError("Smoke move interrupted or outside arrival tolerance")
                result[name] = snapshot["arms"][side]["position"]
            return result


class GripperCheck(RobotCommand):
    NAME = "gripper-check"
    HELP = "Move only the selected gripper through its checked endpoint profile"
    MOVES_ROBOT = True

    @classmethod
    def add_arguments(cls, parser):
        parser.add_argument("side", choices=("left", "right"))
        parser.add_argument("endpoint", choices=("open", "close"))
        parser.add_argument("--yes", action="store_true")

    def run(self):
        from pear.deploy.station.control.robot import ActionMode
        from pear.deploy.station.control.robots.piper.motion.actions import GripperAction
        from pear.deploy.station.control.robots.piper.robot import PiperRobot

        side = self.args.side
        with PiperRobot(self.load_config(), sides=(side,), action_mode=ActionMode.CARTESIAN) as robot:
            result = robot.execute(GripperAction(side=side, command=self.args.endpoint))
            if result.error:
                raise RuntimeError(result.error["message"])
            return result.to_record()


class PiperCommands(RobotCommands):
    ROBOT_CLASS_PATH = "pear.deploy.station.control.robots.piper.robot.PiperRobot"
    HELP = "Dual AgileX Piper, persistent direct CAN service"
    CONFIRMATION_REFUSAL = "{command} moves hardware and requires --yes"
    COMMAND_CLASSES = (
        Check,
        Cameras,
        Calibrate,
        Service,
        Start,
        Preflight,
        Pose,
        Snapshot,
        Workspace,
        RecoverRest,
        Smoke,
        GripperCheck,
        Home,
        PiperAccuracyCheck,
    )
