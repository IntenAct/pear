"""Use the trained model schema and report adjustments to the requested orientation."""

import json
from dataclasses import replace
from pathlib import Path

from pear.deploy.station.control.robots.yam.formats import ARM_QUANTITIES, CAMERAS, DECIMALS
from pear.deploy.station.control.robots.yam.formats import BIMANUAL_POSE as ORIGINAL
from pear.deploy.station.control.robots.yam.formats import BimanualPoseFormat as OriginalFormat


class BimanualPoseFormat(OriginalFormat):
    @classmethod
    def execution_feedback(cls, result, *, is_dispatched):
        if getattr(result, "suggested_action", None):
            value = {
                "status": result.status.value,
                "moved": False,
                "error": {"code": "out_of_reach", "message": "Nothing moved. " + result.error["message"]},
                "suggested_action": result.suggested_action,
            }
            return json.dumps(value, allow_nan=False) + cls.NEXT_OBSERVATION
        if not getattr(result, "ik_adjustments", None):
            return super().execution_feedback(result, is_dispatched=is_dispatched)
        value = {
            "status": result.status.value,
            "execution_requested": is_dispatched,
            "settled": result.is_settled,
            "reached": result.target_reached,
            "ik_adjustments": result.ik_adjustments,
        }
        if result.measured_state:
            value["measured_rpy_rad"] = {
                arm: [pose.roll, pose.pitch, pose.yaw]
                for arm in result.ik_adjustments
                if (pose := getattr(result.measured_state, arm))
            }
        if result.gripper_outcomes:
            value["grippers"] = result.gripper_outcomes
        return json.dumps(value, allow_nan=False) + cls.NEXT_OBSERVATION


BIMANUAL_POSE = replace(
    ORIGINAL,
    environment_prompt=(Path(__file__).parent / "prompts/bimanual_pose.md").read_text().strip(),
    result_feedback=BimanualPoseFormat.execution_feedback,
)

__all__ = ["BIMANUAL_POSE", "BimanualPoseFormat", "CAMERAS", "ARM_QUANTITIES", "DECIMALS"]
