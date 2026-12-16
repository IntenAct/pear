"""Run the same bounded, cancellable planning transport with a hardware-free Piper worker."""

from pear.deploy.station.control.robots.piper.motion.kinematics import PiperKinematics
from pear.deploy.station.control.robots.piper.motion.planning import PiperPlanning
from pear.deploy.station.control.robots.yam.motion.planner import PlannerProcess as BimanualPlanner
from pear.deploy.station.control.robots.yam.motion.planner import (
    PlanningRequest,
    PlanningWorker,
)


class PiperPlanningWorker(PlanningWorker):
    def handle(self, kind, observation, payload):
        if kind == PlanningRequest.HOME:
            return PiperPlanning.checked_home(self.control_config, self.robot_config, observation, *payload)
        if kind == PlanningRequest.HOME_RECHECK:
            return PiperPlanning.recheck_home_move(self.robot_config, observation, payload)
        if kind == PlanningRequest.PLAN:
            if self.kinematics is None:
                self.kinematics = PiperKinematics(self.robot_config)
            return PiperPlanning.checked_action(self.robot_config, self.kinematics, observation, payload)
        raise ValueError(f"Unexpected planner request {kind}")


class PlannerProcess(BimanualPlanner):
    WORKER_CLASS = PiperPlanningWorker
    WORKER_NAME = "piper-planner"
