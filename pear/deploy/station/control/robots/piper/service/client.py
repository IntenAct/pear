"""The station's client. No CAN or pyAgxArm dependency, including on close or a failed open."""

from __future__ import annotations

import logging
import threading

from pear.deploy.station.control.joint.control_loop import JointControlLoop
from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
from pear.deploy.station.control.joint.trajectory import JointMove
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.service.protocol import (
    Connection,
    HoldNotSettled,
    RemoteTimeout,
    fingerprint,
    socket_path,
)
from pear.deploy.station.control.schemas import ControlState
from pear.deploy.station.exceptions import OperatorPaused

logger = logging.getLogger(__name__)


class PiperClient:
    """One command stream and an independent heartbeat channel for long enable and recovery operations."""

    def __init__(self, control, config, *, sides=LAYOUT.arms):
        config.require_commissioned()
        self.config_id = fingerprint(control, config)
        self.path = socket_path(config.hardware_service)
        self.period = config.hardware_service.lease_s / 4
        self.sides = sides
        self.done = threading.Event()
        self.error = None
        self.revoked = False
        self.thread = None
        self.connection = Connection(self.path, timeout=20)
        try:
            self.token = self.connection.call("acquire_control", config_id=self.config_id)
            self.thread = threading.Thread(target=self._heartbeat, daemon=True, name="piper-heartbeat")
            self.thread.start()
        except BaseException:
            self.connection.close()
            raise

    def _heartbeat(self):
        heartbeat = None
        try:
            while not self.done.wait(self.period):
                # A timed-out stream can still contain its late reply. Retry only
                # heartbeats, once on a fresh connection within the four-period lease.
                for attempt in range(2):
                    try:
                        if heartbeat is None:
                            heartbeat = Connection(self.path, timeout=self.period)
                        heartbeat.call("heartbeat", token=self.token)
                        break
                    except OSError:
                        if attempt or self.done.is_set():
                            raise
                        if heartbeat is not None:
                            heartbeat.close()
                            heartbeat = None
        except Exception as error:
            self.error = str(error)
            self.done.set()
        finally:
            if heartbeat is not None:
                heartbeat.close()

    def call(self, op, **data):
        if self.done.is_set():
            raise RuntimeError(self.error or "Piper session closed")
        try:
            return self.connection.call(op, token=self.token, **data)
        except RemoteTimeout:
            raise
        except (OSError, KeyboardInterrupt):
            # The main stream may still contain a reply. Revoke on an independent
            # connection even if enable failed before a RemoteControlLoop existed.
            self.done.set()
            try:
                self.interrupt(release=True)
            except (OSError, RuntimeError, ValueError):
                logger.exception("Control release unconfirmed after interrupted request")
            raise

    def interrupt(self, *, release=False):
        if self.revoked:
            return None
        try:
            with Connection(self.path, timeout=1) as connection:
                snapshot = connection.call("interrupt", token=self.token, release=release)
                if snapshot is None:
                    self.revoked = True
                    self.done.set()
                return snapshot
        except Exception:
            # A failed stop acknowledgement must also stop lease renewal.
            self.done.set()
            raise

    def close(self):
        try:
            if not self.done.is_set():
                self.call("release_control")
        finally:
            self.done.set()
            self.connection.close()
            if self.thread:
                self.thread.join(timeout=1)


class GripperReport:
    def __init__(self, client, generation):
        self.client, self.generation = client, generation

    def report(self):
        return self.client.call("gripper_report", generation=self.generation)


class RemoteControlLoop:
    """ActionGuard's control interface. The service validates the generation again under its own loop lock."""

    GRIPPER_TIMEOUT_S = JointControlLoop.GRIPPER_TIMEOUT_S
    MOVE_MARGIN_S = JointControlLoop.MOVE_MARGIN_S
    SEQUENCE_MARGIN_S = JointControlLoop.SEQUENCE_MARGIN_S
    wait_for_hold = JointControlLoop.wait_for_hold

    @classmethod
    def open(cls, driver, control_config, robot_config):
        try:
            return cls(driver, control_config, robot_config)
        except BaseException:
            driver.close()
            raise

    def __init__(self, client, control, config):
        self.client = client
        self.control_config = self._control_config = control
        self.robot_config = config
        self.lock = threading.RLock()
        self._update(client.call("enable", sides=client.sides))

    def _update(self, snapshot):
        self.generation = snapshot["generation"]
        self.status = ControlState(snapshot["status"])
        self.fault = snapshot["fault"]
        self.targets = snapshot["targets"]
        return snapshot

    def snapshot(self):
        with self.lock:
            return self._update(self.client.call("snapshot"))

    def stability(self, **criteria):
        # A kept gripper in Home has an infinite tolerance locally. Width is always normalized.
        return self.client.call("stability", **criteria)

    def attach_cancellation(self, cancellation):
        # ActionGuard polls the local event on every wait. The server independently watches the control lease.
        OperatorPaused.check_cancelled(cancellation)

    def _execute(self, kind, *, observation=None, **data):
        with self.lock:
            if observation is not None:
                snapshot = SnapshotCheck.validate_snapshot(self.snapshot(), self.control_config, requires_hold=True)
                SnapshotCheck.validate_reference(snapshot, observation)
                if not snapshot["arrival"]["settled"]:
                    return False
            try:
                result = self.client.call("execute", kind=kind, generation=self.generation, **data)
            except HoldNotSettled:
                # The window may change during service-side path validation.
                # Leave generation unchanged so submit_when_settled can poll.
                if observation is None:
                    raise
                return False
            self._update(result)
            return True

    def dispatch_joint_move(self, move, observation=None):
        return self._execute(
            "move", observation=observation, start=move.start, goal=move.goal, motion_caps=move.motion_caps
        )

    def move(self, targets, *, speed_scale=1.0, caps=None):
        with self.lock:
            snapshot = self.snapshot()
            move = JointMove.build(
                SnapshotCheck.target_vector(snapshot),
                LAYOUT.join(targets),
                self.robot_config.joint_limits(),
                LAYOUT,
                speed_scale=speed_scale,
                caps=caps,
            )
        # Direct maintenance moves have no enclosing Execution.submit_when_settled.
        reference = {"control_snapshot": snapshot, "joint_positions": SnapshotCheck.state_vector(snapshot)}
        SnapshotCheck.poll(
            lambda: (self.dispatch_joint_move(move, reference), None),
            self.control_config.control_period_s,
            self.control_config.settle_timeout_s,
            lambda _: TimeoutError("No stable window before the joint move; no new command sent"),
        )

    def start_sequence(self, positions, *, rate_hz, observation):
        return self._execute(
            "sequence",
            observation=observation,
            positions=positions,
            rate_hz=rate_hz,
            start=LAYOUT.join(observation["control_snapshot"]["targets"]),
        )

    def begin_grippers(self, directions):
        self._execute("grippers", directions=directions, start=LAYOUT.join(self.targets))
        return GripperReport(self.client, self.generation)

    def stop(self):
        if self.status == ControlState.CLOSED:
            return
        snapshot = self.client.interrupt()
        with self.lock:
            if snapshot is None:
                self.status = ControlState.CLOSED
            elif self.status != ControlState.CLOSED and snapshot["generation"] >= self.generation:
                self._update(snapshot)

    def recover(self, *, cancellation=None, timeout_s=None):
        OperatorPaused.check_cancelled(cancellation)
        snapshot = self.client.call("recover", timeout_s=timeout_s)
        with self.lock:
            OperatorPaused.check_cancelled(cancellation)
            if snapshot["generation"] < self.generation:
                raise OperatorPaused("Recovery interrupted")
            return self._update(snapshot)

    def shutdown(self):
        with self.lock:
            try:
                self.stop()
                if self.status not in (ControlState.FAULT, ControlState.CLOSED):
                    self.wait_for_hold(JointControlLoop.SHUTDOWN_WAIT_S, label="Stop")
            except (OSError, RuntimeError):
                if not self.client.done.is_set():
                    raise
                logger.exception("No confirmed stop. Releasing local control. Check the service and motors.")
            finally:
                try:
                    self.client.close()
                finally:
                    self.status = ControlState.CLOSED
                    self.generation += 1
