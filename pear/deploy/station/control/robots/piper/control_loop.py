"""Bridge PEAR action guards and joint feedback to the AIO task connection."""

from __future__ import annotations

import logging
import threading

from pear.deploy.station.control.joint.control_loop import JointControlLoop
from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
from pear.deploy.station.control.robots.yam.layout import LAYOUT
from pear.deploy.station.control.schemas import ControlState
from pear.deploy.station.exceptions import OperatorPaused

logger = logging.getLogger(__name__)


class HoldNotSettled(RuntimeError):
    """AIO needs a new observation before dispatch."""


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
        self._update(client.call("monitor"))

    def _update(self, snapshot):
        self.generation = snapshot["generation"]
        self.status = ControlState(snapshot["status"])
        self.fault = snapshot["fault"]
        self.targets = snapshot["targets"]
        return snapshot

    def snapshot(self):
        with self.lock:
            return self._update(self.client.call("snapshot"))

    def attach_cancellation(self, cancellation):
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
