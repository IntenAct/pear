"""Persistent Piper service. A client disconnect releases authority, never the CAN interfaces."""

import argparse
import faulthandler
import fcntl
import logging
import os
import select
import signal
import socket
import socketserver
import stat
import struct
import threading
import time
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

import numpy as np

from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
from pear.deploy.station.control.joint.trajectory import JointMove
from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.robots.piper.hardware.arm_state import ActuatorFault
from pear.deploy.station.control.robots.piper.hardware.arms import PiperHardware, SimulatedHardware
from pear.deploy.station.control.robots.piper.hardware.rest import InterruptedRest, check_held, recover_rest
from pear.deploy.station.control.robots.piper.joint.control_loop import PiperControlLoop
from pear.deploy.station.control.robots.piper.layout import BOTH_ARMS, LAYOUT
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError
from pear.deploy.station.control.robots.piper.service.authority import Authority
from pear.deploy.station.control.robots.piper.service.protocol import (
    VERSION,
    HoldNotSettled,
    command_window,
    encode,
    fingerprint,
    prepare_directory,
    read_message,
    socket_path,
)
from pear.deploy.station.control.robots.piper.service.watchdog import supervise
from pear.deploy.station.control.schemas import ControlState

logger = logging.getLogger(__name__)


class PiperHardwareService:
    def __init__(self, control, config):
        self.config, self.control = config, control
        self.identity = fingerprint(control, config)
        self.id = uuid4().hex
        self.authority = Authority(config.hardware_service.lease_s)
        backend = SimulatedHardware if config.hardware_service.backend == "simulated" else PiperHardware
        self.hardware = backend(control, config)
        self.loop = None
        self.grippers = None
        self.checker = None
        self.starting = False
        self.active = False
        self.error = None
        self._interrupted_rest = None
        self._idle_error = None
        self._idle_outages = 0
        self.started_at = self.watchdog_at = time.monotonic()
        self.done = threading.Event()
        self.request_lock = threading.Lock()

    def _observe_interrupted_rest(self, states):
        with self.authority.lock:
            recovery = self._interrupted_rest
            if recovery is None or self.error != recovery.reason:
                return
            if (
                self.authority.owner is not None
                or self.request_lock.locked()
                or self.starting
                or self.active
                or self.loop is not None
                or self.done.is_set()
            ):
                recovery.reset()
                return
            if not recovery.disabled(self.hardware, states):
                return
            # Both arms are now externally disabled, including a peer that
            # may have completed its recovery before this one failed.
            self.hardware.enabled.clear()
            self.hardware.last_target.clear()
            self.hardware.pending_enable = self.hardware.enable_sent = None
            self._interrupted_rest = None
            self.error = None
            logger.info("Both arms confirmed disabled after rest interruption. Monitoring only.")

    def poll_feedback(self):
        try:
            if isinstance(self.hardware, PiperHardware) and self.hardware.enabled and not self.error:
                # No control loop yet. The firmware is holding the last fixed recovery target.
                with self.authority.lock:
                    if self.starting or self.loop is not None:
                        return
                    try:
                        # A powered peer may still be waiting for its own recovery or first enable request.
                        check_held(self.hardware, self.hardware.read(startup=True))
                    except Exception as error:
                        self.error = f"Lost recovered hold: {error}"
                        raise
            else:
                states = self.hardware.feedback()
                if self._interrupted_rest is not None:
                    self._observe_interrupted_rest(states)
            if self._idle_error is not None:
                logger.info("Idle feedback available on both arms")
                self._idle_error = None
        except Exception as error:
            if self._interrupted_rest is not None:
                self._interrupted_rest.reset()
            if self._idle_error is None:
                self._idle_outages += 1
            # A power cycle changes packet ages on every poll. Only group the
            # terminal messages, keeping the first full report for each channel.
            key = str(error).partition(", packet ages (ms) ")[0]
            if key != self._idle_error:
                self._idle_error = key
                logger.warning("Idle feedback unavailable: %s", error)

    def status(self):
        loop = self.loop
        states, errors = self.hardware.diagnostics()
        feedback_error = ", ".join(f"{name}: {error}" for name, error in errors.items())
        snapshot = loop.snapshot() if loop else None
        now = time.monotonic()
        result = {
            "uptime_s": now - self.started_at,
            "idle_feedback_outages": self._idle_outages,
            "watchdog_age_s": now - self.watchdog_at,
            "control_age_s": now - loop.last_cycle if loop else None,
            "max_control_interval_s": loop.max_cycle_s if loop else None,
            "feedback_age_s": {name: now - state.oldest_stamp for name, state in states.items()},
            "id": self.id,
            "pid": os.getpid(),
            "backend": self.config.hardware_service.backend,
            "config_id": self.identity,
            "can": self.hardware.bus_status(),
            "control_claimed": self.authority.owner is not None,
            "motors": {
                k: (
                    "unknown"
                    if k not in states
                    or (
                        self.hardware.pending_enable in (k, BOTH_ARMS)
                        and not (self._interrupted_rest and states[k].enabled)
                    )
                    else "unowned"
                    if states[k].enabled and k not in self.hardware.enabled
                    else "enabled"
                    if states[k].enabled
                    else "partial"
                    if states[k].powered
                    else "disabled"
                )
                for k in LAYOUT.arms
            },
            "state": snapshot["status"] if snapshot else "MONITORING",
            "fault": self.error or feedback_error or (snapshot and snapshot["fault"]),
        }
        if self.error or errors:
            result["state"] = "FAULT"
        if any(not isinstance(error, ActuatorFault) for error in errors.values()):
            result["state"] = "LINK_LOST"
        if isinstance(self.hardware, SimulatedHardware):
            result["writes"] = self.hardware.writes.copy()
        return result

    def stop(self):
        if self.loop is not None:
            self.loop.stop()
        self.grippers = None

    def clean_up(self):
        self.active = False
        self.stop()

    def release(self, owner):
        self.authority.release(owner, self.clean_up)

    def _interrupted_enable(self, error):
        if not isinstance(self.hardware, PiperHardware):
            return False
        if (
            isinstance(error, ActuatorFault)
            or any(tx.fault for tx in self.hardware.transmitters.values())
            or self.hardware.enable_uncertain()
        ):
            return True
        self.hardware.pending_enable = self.hardware.enable_sent = None
        return False

    def recover_rest(self, owner, token, data):
        if (
            set(data) != {"side", "confirm"}
            or data["confirm"] is not True
            or data["side"] not in (*LAYOUT.arms, BOTH_ARMS)
        ):
            raise ValueError("Confirm recovery for left, right or both arms")
        if not isinstance(self.hardware, PiperHardware):
            raise ValueError("Ideal simulation has no folded-stop startup. Use the virtual SDK pair.")
        with self.authority.lock:
            self.authority.require(owner, token)
            if self.error or self.active or self.loop is not None or self.starting:
                raise RuntimeError(self.error or "Recovery is only available before ordinary control")
            self.starting = True

        def check_owner():
            self.authority.require(owner, token)
            if isinstance(owner, Handler) and select.select([owner.request], [], [], 0)[0]:
                raise RuntimeError("Recovery command connection closed or unexpected input")

        try:
            if self.checker is None:
                self.checker = CollisionChecker(self.config.geometry)
            return recover_rest(self.hardware, data["side"], self.checker, check_owner)
        except Exception as error:
            if self._interrupted_enable(error):
                self.error = (
                    f"Inspect hardware after interrupted rest recovery: {error}. "
                    "Monitoring resumes after control release and confirmed stationary, disabled feedback "
                    "on both arms with no CAN write fault."
                )
                self._interrupted_rest = InterruptedRest(self.error)
            raise
        finally:
            self.starting = False

    def enable(self, owner, token, sides):
        self.config.require_commissioned()
        if self.error or self.active:
            raise RuntimeError(self.error or "Session already enabled")
        if sides not in (["left"], ["right"], ["left", "right"]):
            raise ValueError("Invalid active arm selection")
        self.starting = True
        try:
            if self.checker is None:
                self.checker = CollisionChecker(self.config.geometry)
            previous = self.loop
            if previous is not None:
                with self.authority.lock, previous.lock:
                    self.authority.require(owner, token)
                    snapshot = previous.snapshot()
                    already_enabled = set(sides) <= self.hardware.enabled
                    if previous.status == ControlState.FAULT and not already_enabled:
                        raise RuntimeError("Cannot enable another arm while faulted")
                    if previous.status != ControlState.FAULT and not snapshot["arrival"]["settled"]:
                        raise RuntimeError("Wait for the previous operation to stop")
                    if already_enabled:
                        previous.driver.sides = tuple(sides)
                        self.active = True
                        return snapshot
                    previous.begin_handover()

            def check_owner():
                self.authority.require(owner, token)

            try:
                check_owner()
                self.hardware.enable(sides, check_owner, self.checker)
                check_owner()
                self.loop = PiperControlLoop.attach(self.hardware, sides, check_owner, previous)
            except Exception as error:
                try:
                    if self._interrupted_enable(error):
                        self.error = f"Inspect hardware after interrupted enable: {error}"
                finally:
                    if previous is not None:
                        with previous.lock:
                            previous.handing_over = False
                raise
            if previous is not None:
                previous.close()
            with self.authority.lock:
                check_owner()
                self.active = True
                return self.loop.snapshot()
        finally:
            self.starting = False

    def _validate_sides(self, start, goal):
        for name, q in LAYOUT.split(goal).items():
            previous = LAYOUT.split(start)[name]
            if name not in self.loop.driver.sides and previous != q:
                raise ValueError(f"{name} is outside this control lease")
            if q[6] != previous[6]:
                raise ValueError("Use a gripper operation for width changes")

    def _move(self, data):
        start, goal = LAYOUT.vector(data["start"]), LAYOUT.vector(data["goal"])
        self._validate_sides(start, goal)
        limits = self.config.joint_limits()
        move = JointMove.build(start, goal, limits, LAYOUT)
        caps = np.asarray(data["motion_caps"], dtype=float)
        if caps.shape != (3, 14) or not np.isfinite(caps).all() or (caps <= 0).any() or (caps > move.motion_caps).any():
            raise ValueError("Motion caps exceed service limits")
        move = JointMove(move.start, move.goal, tuple(map(tuple, caps)))
        limits.check_trajectory(move.trajectory, start)
        self.checker.check(goal)
        return move

    def _sequence(self, data, deadline):
        start = LAYOUT.vector(data["start"])
        limits = self.config.joint_limits()
        for row in data["positions"]:
            if self.authority.cancel.is_set() or time.monotonic() >= deadline:
                raise TimeoutError("Sequence expired during validation")
            q = LAYOUT.vector(row)
            self._validate_sides(start, q)
            limits.check_positions(q, LAYOUT)
            self.checker.check(q)

    def execute(self, owner, token, data, deadline):
        kind = data["kind"]
        loop = self.loop
        try:
            if kind == "move":
                move = self._move(data)
            elif kind == "sequence":
                self._sequence(data, deadline)
            elif kind == "grippers":
                if not isinstance(data["directions"], dict) or not set(data["directions"]) <= set(loop.driver.sides):
                    raise ValueError("Gripper outside this control lease")
            else:
                raise ValueError("Unknown operation")
        except CollisionError as error:
            raise UnreachablePoseError(str(error)) from error
        # Planning does not hold the loop lock. Recheck ownership, command expiry and reference at dispatch.
        with self.authority.lock, loop.lock:
            self.authority.require(owner, token)
            if time.monotonic() >= deadline:
                raise TimeoutError("Command expired during validation")
            if loop.status != ControlState.HOLD or loop.fault:
                raise RuntimeError(loop.fault or f"Cannot dispatch during {loop.status}")
            if data["generation"] != loop.generation or not np.allclose(
                LAYOUT.vector(data["start"]), LAYOUT.join(loop.targets), atol=PiperControlLoop.START_EPSILON, rtol=0
            ):
                raise ValueError("Observation invalidated by another operation")
            snapshot = SnapshotCheck.validate_snapshot(loop.snapshot(), self.control, requires_hold=True)
            if not snapshot["arrival"]["settled"]:
                raise HoldNotSettled("Waiting for a stable HOLD before dispatch")
            if kind == "move":
                loop.dispatch_joint_move(move)
            elif kind == "grippers":
                self.grippers = loop.begin_grippers(data["directions"])
            else:
                loop.start_sequence(data["positions"], rate_hz=data["rate_hz"])
            loop.attach_cancellation(self.authority.cancel)
            return loop.snapshot()

    def request(self, owner, message):
        op, token, data = message["op"], message.get("token"), message["data"]
        deadline = message["deadline"]
        if (
            message["version"] != VERSION
            or not isinstance(data, dict)
            or not 0 < deadline - time.monotonic() <= command_window(op, data)
        ):
            raise ValueError("Expired or invalid Piper command")
        if op == "get_status":
            return self.status()
        if op == "get_state":
            states = self.hardware.feedback(observe=True)
            now = time.monotonic()
            return {name: s.feedback(now) for name, s in states.items()}
        if op == "heartbeat":
            if time.monotonic() - self.watchdog_at > self.authority.lease_s:
                raise RuntimeError("Lease supervisor stalled")
            return self.authority.heartbeat(token)
        if op == "interrupt":
            # Permit an authenticated stop on a different connection during a blocking recovery or validation.
            with self.authority.lock:
                self.authority.require(self.authority.owner, token)
                if not self.active or data.get("release") is True:
                    self.release(self.authority.owner)
                    return None
                self.stop()
                return self.loop.snapshot() if self.loop else None
        if op == "acquire_control":
            with self.authority.lock:
                if self.done.is_set() or self.starting or self.error or self.request_lock.locked():
                    raise RuntimeError(self.error or "Service busy")
                if data["config_id"] != self.identity:
                    raise ValueError("Client and service station settings differ")
                return self.authority.acquire(owner)
        if op == "shutdown":
            with self.authority.lock:
                if data.get("confirm") is not True or self.authority.owner or self.request_lock.locked():
                    raise RuntimeError("Release control and explicitly confirm shutdown")
                if self.loop and self.loop.status in (ControlState.RUNNING, ControlState.STOPPING):
                    raise RuntimeError("Motion in progress")
                self.done.set()
                return {"stopping": True}
        self.authority.require(owner, token)
        if op == "release_control":
            return self.release(owner)
        with self.request_lock:
            self.authority.require(owner, token)
            if op == "recover_rest":
                if time.monotonic() >= deadline:
                    raise TimeoutError("Expired recovery request")
                return self.recover_rest(owner, token, data)
            if op == "enable":
                return self.enable(owner, token, data["sides"])
            if not self.active or self.loop is None or self.error:
                raise RuntimeError(self.error or "No active control session")
            if op == "snapshot":
                return self.loop.snapshot()
            if op == "execute":
                return self.execute(owner, token, data, deadline)
            if op == "gripper_report":
                if not self.grippers or data["generation"] != self.loop.generation:
                    raise RuntimeError("Gripper operation no longer current")
                return self.grippers.report()
            if op == "stability":
                return self.loop.stability(**data)
            if op == "recover":
                return self.loop.recover(cancellation=self.authority.cancel, timeout_s=data.get("timeout_s"))
            raise ValueError("Unknown Piper service request")


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        service = self.server.service
        peer = self.request.getsockopt(socket.SOL_SOCKET, socket.SO_PEERCRED, 12)
        if struct.unpack("3i", peer)[1] != os.getuid():
            return
        sequence = 0
        try:
            while not service.done.is_set():
                message = read_message(self.rfile)
                if type(message.get("sequence")) is not int or message["sequence"] != sequence + 1:
                    return
                sequence += 1
                try:
                    result = service.request(self, message)
                    response = encode({"sequence": sequence, "result": result})
                except Exception as error:
                    logger.warning("Piper %s failed: %s", message.get("op"), error)
                    response = encode({"sequence": sequence, "error": type(error).__name__, "message": str(error)})
                self.wfile.write(response)
        except (EOFError, OSError, ValueError, RecursionError):
            pass
        finally:
            service.release(self)


class Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True
    request_queue_size = 16


@contextmanager
def private_socket(path):
    prepare_directory(path)
    with open(path.with_suffix(".lock"), "a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if path.exists():
            if not stat.S_ISSOCK(path.lstat().st_mode):
                raise RuntimeError("Refusing to replace non-socket path")
            path.unlink()
        with Server(str(path), Handler) as server:
            os.chmod(path, 0o600)
            try:
                yield server
            finally:
                path.unlink(missing_ok=True)


def serve(control, config, *, foreground=False):
    exit_requested = False

    def request_exit(signum, frame):
        nonlocal exit_requested
        exit_requested = True

    if threading.current_thread() is threading.main_thread():
        # Both foreground and background services unwind through the same cleanup.
        signal.signal(signal.SIGTERM, request_exit)

    path = socket_path(config.hardware_service)
    service = PiperHardwareService(control, config)
    with private_socket(path) as server:
        server.service = service
        server.timeout = 0.05
        service.hardware.connect()
        service.watchdog_at = time.monotonic()
        monitor = threading.Thread(target=supervise, args=(service, service.done), daemon=True)
        monitor.start()
        try:
            while not exit_requested and not service.done.is_set():
                server.handle_request()
        finally:
            service.done.set()
            service.release(service.authority.owner)
            monitor.join(2)
            # A disconnected startup client may still have a recovery request unwinding.
            with service.request_lock:
                try:
                    if service.loop:
                        if service.loop.status in (ControlState.RUNNING, ControlState.STOPPING):
                            service.loop.shutdown()
                        else:
                            service.loop.close()
                finally:
                    # A loop that could not join its control thread must not disconnect the SDK underneath it.
                    if service.loop is None or service.loop.status == ControlState.CLOSED:
                        service.hardware.shutdown()


def main():
    from pear.deploy.station.control.robots.piper.robot import PiperRobot

    faulthandler.enable()

    parser = argparse.ArgumentParser()
    parser.add_argument("--foreground", action="store_true")
    parser.add_argument("config", type=Path)
    parser.add_argument("overrides", nargs="*")
    args = parser.parse_args()
    robot = PiperRobot(PiperRobot.load_config(args.config, args.overrides))
    # The launcher handles Ctrl+C and releases its control session first.
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    serve(robot.control_config, robot.robot_config, foreground=args.foreground)


if __name__ == "__main__":
    main()
