"""Dual Piper station with an external, persistent owner for the physical buses."""

import logging
import threading
import time
from dataclasses import replace
from pathlib import Path

from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
from pear.deploy.station.control.motion.actions import ActionAdapter
from pear.deploy.station.control.motion.kinematics import UnreachablePoseError
from pear.deploy.station.control.motion.results import MotionStatus
from pear.deploy.station.control.robot import ActionMode, BaseRobot
from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.formats import BIMANUAL_POSE, CAMERAS
from pear.deploy.station.control.robots.piper.hardware.cameras import LiveCameras
from pear.deploy.station.control.robots.piper.layout import BOTH_ARMS, LAYOUT
from pear.deploy.station.control.robots.piper.motion.actions import (
    BimanualDelta,
    CartesianDelta,
    GripperAction,
    JointPositions,
)
from pear.deploy.station.control.robots.piper.motion.homing import PiperHoming
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
from pear.deploy.station.control.robots.piper.motion.planner import PlannerProcess
from pear.deploy.station.control.robots.piper.motion.planning import PiperPlanning
from pear.deploy.station.control.robots.piper.motion.results import PiperMotionResult
from pear.deploy.station.control.robots.piper.service.client import PiperClient, RemoteControlLoop
from pear.deploy.station.control.robots.piper.service.protocol import (
    Connection,
    HoldNotSettled,
    fingerprint,
    socket_path,
)
from pear.deploy.station.control.schemas import RobotStatus


class PiperRobot(BaseRobot):
    NAME = "piper"
    TITLE = "AgileX Piper"
    SUBTITLE = "BIMANUAL ROBOTICS"
    ARMS_TEXT = "Both arms"
    CAMERAS = CAMERAS
    ACTION_FORMATS = {BIMANUAL_POSE.name: BIMANUAL_POSE}
    CONFIG_PATH = Path(__file__).with_name("config.yaml")
    ROBOT_CONFIG_CLASS = PiperConfig
    CONTROL_LOOP_CLASS = RemoteControlLoop
    DRIVER_CLASS = PiperClient
    CAMERA_SOURCE_CLASS = LiveCameras
    ACTION_ADAPTER = ActionAdapter(JointPositions, CartesianDelta, BimanualDelta, GripperAction)
    JOINT_ACTION_CLASS = JointPositions
    PERSISTENT_HARDWARE = True

    def __init__(self, config, *, cameras=None, action_mode=ActionMode.CARTESIAN, sides=LAYOUT.arms):
        super().__init__(config, cameras=cameras, action_mode=action_mode)
        self.is_simulated = self._robot_config.hardware_service.backend == "simulated"
        self._health_checked = 0.0
        self._health = None
        self.planner = None
        self._sides = tuple(sides)
        self._cancel_enable = threading.Event()
        self._pending_client = None
        self.DRIVER_CLASS = self._connect

    def _connect(self, control, config):
        client = PiperClient(control, config, sides=self._sides)
        self._pending_client = client
        if self._cancel_enable.is_set():
            client.close()
            raise RuntimeError("Control acquisition interrupted")
        return client

    def make_configs(self):
        control, cfg = super().make_configs()
        if (
            control.rate_hz != cfg.hardware_service.control_hz
            or cfg.gripper_contact_confirm_s >= control.settle_timeout_s
        ):
            raise ValueError("Expected 50 Hz and a contact window shorter than settle_timeout_s")
        return control, cfg

    def open(self):
        with self._lifecycle_lock:
            # Cartesian mode opens the planner first. Joint startup goes straight to
            # PiperClient, which verifies the freshly built config before acquiring control.
            if self.action_mode == ActionMode.CARTESIAN:
                self._robot_config.require_commissioned()
            self._cancel_enable.clear()
            try:
                return super().open()
            finally:
                self._pending_client = None
                self._health_checked = 0.0

    def close(self):
        try:
            super().close()
        finally:
            self._health_checked = 0.0

    def open_cameras(self):
        if self.robot_config.hardware_service.backend == "simulated":
            from pear.deploy.station.control.robots.piper.hardware.cameras import SimulatedCameras

            return SimulatedCameras(self.robot_config)
        return super().open_cameras()

    def open_planner(self):
        if self.planner and not self.planner.is_closed:
            return
        if self.action_mode == ActionMode.CARTESIAN:
            self.kinematics = PiperKinematics(self.robot_config)
        self.planner = PlannerProcess(self.control_config, self.robot_config)

    def close_planner(self):
        if self.planner:
            self.planner.close()
            self.planner = self.kinematics = None

    def plan(self, observation, action, *, deadline):
        with self._lifecycle_lock:
            self.open_planner()
        try:
            result = self.planner.plan(
                self, observation, action, timeout_s=self.remaining_s(deadline, self.PLANNING_TIMEOUT_S)
            )
        except UnreachablePoseError as error:
            self._record_ik(observation, action, error=error)
            raise
        if result.move is not None:
            self._record_ik(observation, action, move=result.move)
        return result

    def _record_ik(self, observation, action, *, move=None, error=None):
        """Show the original increment and only the goal that passed the complete path check."""
        try:
            deltas, _ = PiperPlanning.action_parts(action)
            start = LAYOUT.split(observation["joint_positions"])
            goal = LAYOUT.split(move.goal) if move is not None else None
            arms = {}
            for arm, delta in deltas.items():
                if not (any(delta.delta_position_cm) or any(delta.delta_rpy_rad)):
                    continue
                target = self.kinematics.target_pose(start[arm], delta)
                view = {"target": target.tolist()}
                if goal is not None:
                    view["solution"] = self.kinematics.arm_view(arm, goal[arm])
                    adjustment = self.kinematics.tilt_adjustment(target, self.kinematics.pose(arm, goal[arm]))
                    if adjustment:
                        view["adjustment"] = adjustment
                elif error.arm_errors and arm in error.arm_errors:
                    view["reason"] = error.arm_errors[arm]
                arms[arm] = view
            if arms:
                self.last_ik = {"arms": arms}
                if error is not None:
                    self.last_ik.update(error=str(error), collision=error.collision)
        except Exception:
            # Display diagnostics must never change a plan or mask the planner's original exception.
            logging.exception("Cannot render Piper IK plan")

    def result(self, snapshot, *, status=MotionStatus.COMPLETED, error=None, action=None, gripper_report=None):
        result = PiperMotionResult.from_snapshot(
            snapshot,
            status=status,
            error=error,
            kinematics=self.kinematics,
            gripper_outcomes=gripper_report["outcomes"] if gripper_report else None,
        )
        if status == MotionStatus.REJECTED and getattr(error, "suggested_action", None):
            return replace(result, suggested_action=error.suggested_action)
        if status == MotionStatus.COMPLETED and action is not None and self.last_ik:
            adjustments = {
                arm + "_arm": view["adjustment"] for arm, view in self.last_ik["arms"].items() if "adjustment" in view
            }
            if adjustments:
                return replace(result, ik_adjustments=adjustments)
        return result

    def submit_grippers(self, guard, observation, gripper_request):
        # Opening during Home and standalone gripper actions share this entry point.
        loop = guard.control_loop

        def attempt():
            with loop.lock:
                guard.check()
                if not self.verify_observation(observation)["arrival"]["settled"]:
                    return False, None
                try:
                    return True, guard.submit(loop.begin_grippers, gripper_request)
                except HoldNotSettled:
                    return False, None

        return SnapshotCheck.poll(
            attempt,
            loop.control_config.control_period_s,
            loop.control_config.settle_timeout_s,
            lambda _: TimeoutError("No stable window before the gripper operation; no new command sent"),
        )

    def run_home(self, guard, *, deadline, report_progress, approve_plan):
        if approve_plan is None:
            raise ValueError("Confirm both arms are clear and opening both grippers is safe")
        with self._lifecycle_lock:
            guard.check()
            self.open_planner()
        return PiperHoming(self, guard, report_progress, BOTH_ARMS, True).run(
            approve_plan=approve_plan, deadline=deadline
        )

    def stop(self):
        # BaseRobot only publishes the loop after enable returns. A stop must also reach
        # the service while that blocking request is still qualifying the hardware.
        self._cancel_enable.set()
        pending = self._pending_client
        if pending is not None and self._control_loop is None:
            pending.interrupt()
            return
        try:
            super().stop()
        except (RuntimeError, OSError):
            if self._control_loop is None or not self._control_loop.client.done.is_set():
                raise
            # The lease is no longer renewable. Keep the GUI watchdog alive to report the lost session.
            logging.getLogger(__name__).exception("Stop unconfirmed. Check the service and physical motors.")

    def status(self, with_snapshot=False):
        try:
            result = super().status(with_snapshot)
        except (OSError, RuntimeError) as exc:
            result = {
                "status": RobotStatus.FAULT.value,
                "fault": f"Control connection lost. Stop unconfirmed ({exc})",
                "fault_details": {"code": type(exc).__name__},
                "settled": False,
                "reached": False,
            }
        if with_snapshot:
            loop = self._control_loop
            if loop is not None and loop.client.done.is_set():
                result["session_closed"] = True
            now = time.monotonic()
            if now - self._health_checked >= 0.25:
                try:
                    with Connection(socket_path(self._robot_config.hardware_service), timeout=0.5) as client:
                        health = client.call("get_status")
                    self._health = {
                        key: health[key] for key in ("state", "motors", "backend", "fault", "can", "control_claimed")
                    }
                    if health["config_id"] != fingerprint(self._control_config, self._robot_config):
                        self._health["config_mismatch"] = True
                except (OSError, RuntimeError):
                    self._health = None
                self._health_checked = now
            result["hardware"] = self._health
            kin = self.kinematics
            if kin is not None and "arms" in result and not result.get("session_closed"):
                try:
                    result["ik"] = {
                        "floor": kin.robot_config.geometry.workspace_z_min_m,
                        "arms": {side: kin.arm_view(side, result["arms"][side]["position"]) for side in LAYOUT.arms},
                    }
                except (KeyError, ValueError, RuntimeError, TypeError):
                    # Missing or invalid feedback leaves the view unavailable.
                    pass
        return result
