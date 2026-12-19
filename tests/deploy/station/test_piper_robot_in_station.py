import json
import threading
from contextlib import closing
from uuid import uuid4

import numpy as np
import pytest

from pear.deploy.station.agent_loop.action_parser import ActionParser
from pear.deploy.station.agent_loop.agent_loop import StationAgentLoop
from pear.deploy.station.control.motion.homing import HomeFailed
from pear.deploy.station.control.robot import ActionMode
from pear.deploy.station.control.robots.piper.formats import BIMANUAL_POSE
from pear.deploy.station.control.robots.piper.motion.actions import CartesianDelta, GripperAction, JointPositions
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from piper_rigs import HOME, simulated_station
from stand_in_clients import DemonstrationActions, ModelReply, StandInScriptedClient


def step(session):
    return session.step(cancellation=threading.Event(), on_event=lambda kind, data: None, attempt_id=uuid4().hex)


def test_station_loop_from_zero_atomic_rejection_then_measured_lift_and_return(tmp_path):
    unreachable = DemonstrationActions.bimanual_pose(5)
    unreachable["right_arm"]["x"] = 120
    unreachable["left_gripper"]["width"] = -1
    unreachable["right_gripper"]["width"] = -1
    actions = iter([unreachable, DemonstrationActions.bimanual_pose(5), DemonstrationActions.bimanual_pose(-5)])
    client = StandInScriptedClient("system", lambda *_: ModelReply.output(next(actions)), timeout_s=60)
    with (
        simulated_station() as (settings, reader),
        closing(PiperRobot(settings).open_cameras()) as cameras,
        PiperRobot(settings, cameras=cameras) as robot,
    ):
        initial = reader.call("get_status")["writes"]
        with closing(
            StationAgentLoop(
                robot, client, action_format=BIMANUAL_POSE, timeout_s=60, directory=tmp_path, reference_images=()
            )
        ) as session:
            feedback = robot.status(with_snapshot=True)["ik"]
            assert feedback["floor"] == 0.01
            for side, y in (("left", 0.3), ("right", -0.3)):
                arm = feedback["arms"][side]
                assert len(arm["points"]) == 7 and arm["points"][0] == [0, y, 0]
                np.testing.assert_allclose(arm["tcp"], robot.kinematics.pose(side, HOME[:6]))
            rejected = step(session)
            plan = robot.last_ik
            assert plan["error"] == rejected.error["message"] and not plan["collision"]
            assert plan["arms"]["right"]["reason"] == "Pose beyond the arm span"
            assert plan["arms"]["right"]["target"][0][3] == pytest.approx(1.398093, abs=1e-6)
            assert all("solution" not in part for part in plan["arms"].values())
            assert rejected.status == "rejected", rejected
            assert reader.call("get_status")["writes"] == initial
            assert tuple(rejected.measured_position) == HOME
            assert step(session).status == "completed"
            for side, part in robot.last_ik["arms"].items():
                assert part["target"][2][3] == pytest.approx(0.275598, abs=1e-6)
                actual = robot.status(with_snapshot=True)["ik"]["arms"][side]
                np.testing.assert_allclose(actual["tcp"], part["solution"]["tcp"], atol=1e-6)
            assert step(session).status == "completed"
            first, second, third = client.model_inputs
            assert [image.camera_name for image in first.images] == ["head", "left_wrist", "right_wrist"]
            state = json.loads(first.text.splitlines()[0])
            assert state["left_arm"]["roll"] == -1.66
            assert state["right_gripper"] == {"width": 10.0}
            assert "out_of_reach" in second.text and "Nothing moved" in second.text
            assert "suggested_action" in second.text and "Partial move" in second.text
            assert json.loads(third.text.splitlines()[0])["left_arm"]["z"] == 27.6
            assert "out_of_reach" not in third.text
        np.testing.assert_allclose(robot.observe()["joint_positions"], HOME, atol=1e-9)


def test_strict_ik_suggests_an_alternative_without_moving_either_arm_or_gripper():
    with simulated_station() as (settings, reader), PiperRobot(settings) as robot:
        writes = reader.call("get_status")["writes"]
        action = DemonstrationActions.bimanual_pose(5)
        action["right_arm"].update(x=10, z=10, roll=1)
        action["left_gripper"]["width"] = action["right_gripper"]["width"] = -1
        result = robot.execute({"type": "bimanual_delta", **action})
        assert result.status == "rejected"
        assert reader.call("get_status")["writes"] == writes
        assert tuple(result.measured_position) == HOME
        assert all("solution" not in view for view in robot.last_ik["arms"].values())
        assert "ik_adjustments" not in result.to_record()
        message = BIMANUAL_POSE.result_feedback(result, is_dispatched=True)
        assert "out_of_reach" in message and "J5 upper limit" in message
        assert "Same XYZ alternative" in message and "not executed" in message
        feedback, _ = json.JSONDecoder().raw_decode(message)
        suggestion = feedback["suggested_action"]
        assert not feedback["moved"] and suggestion == result.to_record()["suggested_action"]
        assert suggestion["left_arm"] == action["left_arm"]
        assert suggestion["left_gripper"] == suggestion["right_gripper"] == {"width": 0}
        assert suggestion["right_arm"]["x"] == suggestion["right_arm"]["z"] == 10
        # The observed roll is -1.66. The model needs the positive increment, not the absolute tilt.
        assert 0.9 < suggestion["right_arm"]["roll"] < 1
        retry = ActionParser.parse(f"```json\n{json.dumps(suggestion)}\n```", BIMANUAL_POSE)
        completed = robot.execute(retry)
        assert completed.status == "completed" and completed.gripper_outcomes == {}
        assert "suggested_action" not in completed.to_record()


def test_tilt_feedback_distinguishes_planned_and_measured_orientation():
    with (
        simulated_station("robot.geometry.max_tilt_adjustment_rad=0.08726646") as (settings, _),
        PiperRobot(settings) as robot,
    ):
        action = DemonstrationActions.bimanual_pose(0)
        action["right_arm"].update(x=10, z=10, roll=1)
        result = robot.execute({"type": "bimanual_delta", **action})
        assert result.status == "completed", result.error
        adjustment = result.to_record()["ik_adjustments"]["right_arm"]
        assert adjustment == robot.last_ik["arms"]["right"]["adjustment"]
        assert adjustment["requested_rpy_rad"][0] == pytest.approx(-0.65806, abs=1e-4)
        assert adjustment["planned_rpy_rad"][0] == pytest.approx(-0.70247, abs=1e-4)
        feedback = BIMANUAL_POSE.result_feedback(result, is_dispatched=True)
        assert "ik_adjustments" in feedback and "measured_rpy_rad" in feedback
        assert "right_arm" in feedback and "left_arm" not in feedback
        hold = robot.execute({"type": "bimanual_delta", **DemonstrationActions.bimanual_pose(0)})
        assert "ik_adjustments" not in hold.to_record()
        assert BIMANUAL_POSE.result_feedback(hold, is_dispatched=True) is None


def test_home_requires_approval_and_model_can_start_with_closed_gripper(tmp_path):
    with (
        simulated_station() as (settings, reader),
        closing(PiperRobot(settings).open_cameras()) as cameras,
        PiperRobot(settings, cameras=cameras) as robot,
    ):
        result = robot.execute(GripperAction(side="left", command="close"))
        assert result.gripper_outcomes == {"left": "closed_without_confirmed_object"}
        assert "closed_without_confirmed_object" in BIMANUAL_POSE.result_feedback(result, is_dispatched=True)
        # Starting a model turn from a non-zero / closed-gripper settled pose is allowed.
        client = StandInScriptedClient(
            "system", lambda *_: ModelReply.output(DemonstrationActions.bimanual_pose(0)), timeout_s=60
        )
        with closing(
            StationAgentLoop(
                robot, client, action_format=BIMANUAL_POSE, timeout_s=60, directory=tmp_path, reference_images=()
            )
        ) as session:
            turn_result = step(session)
            assert turn_result.status == "completed" and len(client.model_inputs) == 1
            assert robot.last_ik is None
        writes = reader.call("get_status")["writes"]
        with pytest.raises(ValueError, match="Confirm"):
            robot.home()
        with pytest.raises(HomeFailed, match="cancelled"):
            robot.home(approve_plan=lambda _: False)
        assert reader.call("get_status")["writes"] == writes
        result = robot.home(approve_plan=lambda plan: plan["collision_checked"])
        assert all(part["gripper_open"] and part["reached"] for part in result["results"].values())
        np.testing.assert_allclose(robot.observe()["joint_positions"], HOME, atol=1e-9)


def test_joint_sequence_checks_all_rows_and_preserves_hold_on_rejection():
    with simulated_station() as (settings, reader), PiperRobot(settings, action_mode=ActionMode.JOINT) as robot:
        writes = reader.call("get_status")["writes"]
        goal = [0.02, *HOME[1:]]
        invalid = goal.copy()
        invalid[6] = 0
        result = robot.execute(JointPositions(positions=[goal, invalid], rate_hz=25.0))
        assert result.status == "rejected", result
        assert reader.call("get_status")["writes"] == writes
        result = robot.execute(JointPositions(positions=[goal], rate_hz=25.0))
        assert result.status == "completed", result
        np.testing.assert_allclose(result.measured_position, goal, atol=1e-9)


def test_collision_does_not_publish_a_solution_or_leave_a_stale_goal():
    obstacle = "robot.geometry.obstacles=[[0.198,0.3,0.276,0.012,0.012,0.012]]"
    with simulated_station(obstacle) as (settings, reader), PiperRobot(settings) as robot:
        writes = reader.call("get_status")["writes"]
        lift = CartesianDelta(side="left", delta_position_cm=[0, 0, 5], delta_rpy_rad=[0, 0, 0])
        result = robot.execute(lift)
        assert result.status == "rejected" and result.suggested_action is None
        assert robot.last_ik["collision"] and "obstacle0" in robot.last_ik["error"]
        assert set(robot.last_ik["arms"]["left"]) == {"target"}
        assert reader.call("get_status")["writes"] == writes
        assert robot.execute(GripperAction(side="left", command="close")).status == "completed"
        assert robot.last_ik is None
