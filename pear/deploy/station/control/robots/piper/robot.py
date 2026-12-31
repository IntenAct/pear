"""PiPER action planning and model feedback. Device access requires an AIO link."""

from dataclasses import replace
from pathlib import Path

from pear.deploy.station.control.joint.snapshot_checks import SnapshotCheck
from pear.deploy.station.control.motion.actions import ActionAdapter
from pear.deploy.station.control.motion.results import MotionStatus
from pear.deploy.station.control.robot import ActionMode, BaseRobot
from pear.deploy.station.control.robots.piper.config import PiperConfig
from pear.deploy.station.control.robots.piper.control_loop import HoldNotSettled, RemoteControlLoop
from pear.deploy.station.control.robots.piper.formats import BIMANUAL_POSE, CAMERAS
from pear.deploy.station.control.robots.piper.motion.actions import (
    BimanualDelta,
    CartesianDelta,
    GripperAction,
    JointPositions,
)
from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
from pear.deploy.station.control.robots.piper.motion.planner import PlannerProcess
from pear.deploy.station.control.robots.piper.motion.planning import PiperPlanning
from pear.deploy.station.control.robots.piper.motion.results import PiperMotionResult
from pear.deploy.station.control.robots.yam.layout import LAYOUT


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
    ACTION_ADAPTER = ActionAdapter(JointPositions, CartesianDelta, BimanualDelta, GripperAction)
    JOINT_ACTION_CLASS = JointPositions

    @classmethod
    def load_config(cls, config_path, overrides):
        config = super().load_config(config_path, overrides)
        # Accept model profiles saved with a local station. Device settings are owned by AIO.
        robot = config.robot
        for key in ("hardware_service", "home", "gripper_contact_confirm_s", "gripper_contact_effort_ratio"):
            robot.pop(key, None)
        for arm in robot.arms.values():
            for key in (
                "channel",
                "adapter_serial",
                "adapter_bus_info",
                "firmware_version",
                "joint_speed_percent",
                "gripper_force_n",
            ):
                arm.pop(key, None)
        for camera in robot.cameras:
            for key in ("serial", "fps", "exposure", "gain"):
                camera.pop(key, None)
        return config

    def __init__(self, config, *, cameras=None):
        super().__init__(config, cameras=cameras)
        self.planner = None
        self.ik_adjustments = {}

    def open(self):
        raise RuntimeError("Start PiPER tasks from AIO")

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
        self.ik_adjustments = {}
        result = self.planner.plan(
            self, observation, action, timeout_s=self.remaining_s(deadline, self.PLANNING_TIMEOUT_S)
        )
        if result.move is not None:
            deltas, _ = PiperPlanning.action_parts(action)
            start = LAYOUT.split(observation["joint_positions"])
            goal = LAYOUT.split(result.move.goal)
            for arm, delta in deltas.items():
                if not (any(delta.delta_position_cm) or any(delta.delta_rpy_rad)):
                    continue
                target = self.kinematics.target_pose(start[arm], delta)
                adjustment = self.kinematics.tilt_adjustment(target, self.kinematics.pose(arm, goal[arm]))
                if adjustment:
                    self.ik_adjustments[arm + "_arm"] = adjustment
        return result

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
        if status == MotionStatus.COMPLETED and action is not None and self.ik_adjustments:
            return replace(result, ik_adjustments=self.ik_adjustments)
        return result

    def submit_grippers(self, guard, observation, gripper_request):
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
        raise RuntimeError("Use Home in AIO")
