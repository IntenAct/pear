"""The task server uses AIO for movement and device feedback."""

import pytest


def test_piper_collision_checker_enforces_workspace_bounds():
    import dataclasses

    import numpy as np

    from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker, CollisionError
    from pear.deploy.station.control.robots.piper.robot import PiperRobot
    from piper_rigs import simulation

    geom = PiperRobot(simulation()).robot_config.geometry
    q = np.array([0.0, 1.0, -1.0, 0.0, 0.6, 0.0, 1.0, 0.0, 1.0, -1.0, 0.0, 0.6, 0.0, 1.0])
    checker = CollisionChecker(geom)
    checker.check(q)
    # Tighten workspace Z upper bound well below current TCP so workspace guard rejects it.
    tight = dataclasses.replace(geom, workspace_bounds_m=((-0.1, 0.8), (-0.7, 0.7), (0.02, 0.08)))
    checker2 = CollisionChecker(tight)
    with pytest.raises(CollisionError, match="workspace"):
        checker2.check(q)


def test_pear_aio_device_interrupt_and_unreachable_mapping():
    import threading
    from unittest.mock import Mock

    from pear.deploy.station.aio_server import Device
    from pear.deploy.station.control.robots.piper.motion.kinematics import UnreachablePoseError
    from pear.deploy.station.task_server import UnreachableCallError
    from piper_rigs import simulation

    cfg = simulation()
    link = Mock()
    link.cancelled = threading.Event()
    link.cancelled.set()
    dev = Device(link, cfg.control, [0.2] * 14)
    dev.last_snapshot = {"status": "HOLD", "fault": None, "generation": 1}
    assert dev.interrupt() == {"status": "HOLD", "fault": None, "generation": 1}
    link.call.assert_not_called()

    link2 = Mock()
    link2.cancelled = threading.Event()
    link2.call.side_effect = UnreachableCallError("table collision")
    dev2 = Device(link2, cfg.control, [0.2] * 14)
    with pytest.raises(UnreachablePoseError, match="table collision"):
        dev2.call("execute", kind="move", target=[0.0] * 14)
