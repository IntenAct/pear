import time
from dataclasses import replace

import numpy as np
import pytest

from pear.deploy.station.control.robots.piper.config import LOWER, UPPER, CameraConfig, CameraCrop, CartesianGeometry
from pear.deploy.station.control.robots.piper.hardware.cameras import LiveCameras, transform
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from piper_rigs import EXAMPLE, HOME, simulation


def test_piper_uses_compact_recordings_by_default():
    assert PiperRobot.load_config(EXAMPLE, []).compact_recordings is True
    assert PiperRobot.load_config(EXAMPLE, ["compact_recordings=false"]).compact_recordings is False


def test_site_requires_identity_and_measured_geometry_before_even_acquiring_control():
    robot = PiperRobot(PiperRobot.load_config(EXAMPLE, []))
    reasons = " ".join(robot.robot_config.motion_blockers())
    for field in ("left.adapter_serial", "right.adapter_serial", "base_spacing_m", "workspace_z_min_m"):
        assert field in reasons
    assert "wrist_boxes" not in reasons
    with pytest.raises(RuntimeError, match="not commissioned"):
        robot.open()
    assert robot.planner is None
    assert robot.status()["status"] == "OFF"


def test_partial_survey_only_reports_missing_measurements():
    geometry = CartesianGeometry(base_spacing_m=0.618, wrist_boxes={"left": [0, 0, 0, 0.1, 0.1, 0.1]})
    with pytest.raises(ValueError) as error:
        geometry.require_geometry()
    assert "workspace_z_min_m" in str(error.value) and "wrist_boxes" not in str(error.value)
    assert "base_spacing_m" not in str(error.value)
    assert geometry.unmodeled_wrist_cameras == ["right"]
    replace(geometry, workspace_z_min_m=0.01).require_geometry()


def test_zero_home_needs_no_ready_move_and_ik_uses_full_sdk_urdf_intersection():
    robot = PiperRobot(simulation())
    cfg = robot.robot_config
    assert not cfg.motion_blockers()
    assert tuple(cfg.LAYOUT.join({s: cfg.home.arm_pose(s) for s in cfg.arms})) == HOME
    cfg.joint_limits().check_positions(HOME, cfg.LAYOUT)
    for arm in cfg.arms.values():
        lo, hi = arm.task_bounds
        np.testing.assert_array_equal(lo, LOWER)
        np.testing.assert_array_equal(hi, UPPER)
        np.testing.assert_array_equal(arm.limits.lower_bounds, [*LOWER, 0])
        np.testing.assert_array_equal(arm.limits.upper_bounds, [*UPPER, 1])
    custom = PiperRobot(simulation("robot.home.right_pose=[0,0.9,-0.8,0,0,0,1]"))
    assert custom.robot_config.home.right_pose == [0, 0.9, -0.8, 0, 0, 0, 1]
    assert robot.profile()["persistent_hardware"]


@pytest.mark.parametrize(
    "values",
    [
        ["robot.arms.left.channel=fr"],
        ["robot.arms.left.adapter_serial=xyz", "robot.arms.right.adapter_serial=xyz"],
        ["robot.arms.left.adapter_bus_info=1-11.3.1:1.0", "robot.arms.right.adapter_bus_info=1-11.3.1:1.0"],
        ["robot.arms.right.adapter_bus_info=1-11.3.1"],
        ["robot.arms.left.firmware_version=v188"],
        ["robot.arms.left.limits.lower_bounds=[-3,0,-2.93,-1.71,-1.19,-2.06,0]"],
        ["robot.arms.left.joint_offsets=[0,0.02,0,0,0,0]"],
        ["robot.arms.right.gripper_force_n=3.1"],
        ["robot.home.right_pose=[0,3.5,-0.8,0,0,0,1]"],
        ["robot.hardware_service.auto_resume=true"],
        ["robot.hardware_service.auto_enable=true"],
        ["robot.hardware_service.persistent_connection=false"],
        ["control.rate_hz=30"],
        ["robot.geometry.wrist_boxes.left=[1,0,0,0,1,1]"],
        ["robot.geometry.max_tilt_adjustment_rad=-0.01"],
        ["robot.geometry.max_tilt_adjustment_rad=2"],
        ["robot.geometry.obstacles=[[0,1,0,0.1,0.2,.nan]]"],
        ["robot.cameras=[{role: left, serial: a}, {role: right, serial: b}, {role: top, serial: b}]"],
    ],
)
def test_refuse_bad_settings(values):
    with pytest.raises(ValueError):
        PiperRobot(simulation(*values))


def test_mixed_numeric_geometry_accepts_integer_zero_rejects_boolean():
    cfg = PiperRobot(simulation("robot.geometry.obstacles=[[0,1,0,0.1,0.2,0.1]]")).robot_config
    assert cfg.geometry.obstacles[0][0] == 0
    with pytest.raises(ValueError):
        CartesianGeometry(obstacles=[[True, 0, 0, 1, 1, 1]])


def test_rotates_clockwise_before_cropping_and_rejects_out_of_frame():
    rgb = np.arange(4 * 3 * 3, dtype=np.uint8).reshape(4, 3, 3)
    camera = CameraConfig(role="left", serial="abc", rotate_deg=90, crop=CameraCrop(1, 0, 2, 3))
    result = transform(rgb, camera)
    np.testing.assert_array_equal(result, rgb[2:0:-1].transpose(1, 0, 2))
    assert result.flags.c_contiguous
    with pytest.raises(ValueError):
        replace(camera, crop=CameraCrop(20, 0, 461, 480))
    with pytest.raises(ValueError):
        replace(camera, gain=100)


def test_capture_refuses_stale_incomplete_or_skewed_triplets(monkeypatch):
    # Do not construct any camera worker.
    cameras = object.__new__(LiveCameras)
    now = time.monotonic()
    frames = {r: {"received_monotonic_s": now} for r in ("left", "right", "top")}
    monkeypatch.setattr(cameras, "read_preview", lambda: (frames, {}))
    assert cameras.read() == frames
    frames["top"]["received_monotonic_s"] -= 0.15
    with pytest.raises(RuntimeError, match="unsynchronized"):
        cameras.read()
    for frame in frames.values():
        frame["received_monotonic_s"] = now - 0.25
    with pytest.raises(RuntimeError, match="stale"):
        cameras.read()
    del frames["top"]
    with pytest.raises(RuntimeError, match="Incomplete"):
        cameras.read()


def test_wrist_tracking_margin_at_130_ms_movej_lag():
    from pear.deploy.station.control.joint.trajectory import JointMove

    cfg = PiperRobot(simulation()).robot_config
    limits = cfg.joint_limits()
    goal = list(HOME)
    goal[12] = 1.8
    move = JointMove.build(HOME, goal, limits, cfg.LAYOUT)
    trajectory = move.trajectory
    samples = [trajectory.at_time(t)[0][12] for t in np.arange(0, trajectory.duration, 0.01)]
    error = np.subtract(samples[13:], samples[:-13])
    assert max(error) < limits.tracking_error[12] == 0.15
