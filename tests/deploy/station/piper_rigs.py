"""Fixtures for the in-memory Piper hardware and the independent local service, never SocketCAN."""

import tempfile
import threading
import time
from contextlib import contextmanager
from pathlib import Path

from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.piper.service.protocol import Connection
from pear.deploy.station.control.robots.piper.service.server import serve

SIMULATION = PiperRobot.CONFIG_PATH.with_name("simulated.yaml")
EXAMPLE = PiperRobot.CONFIG_PATH.with_name("station.example.yaml")
ARM_HOME = (0.0,) * 6 + (1.0,)
HOME = ARM_HOME * 2


def simulation(*overrides):
    config = PiperRobot.load_config(SIMULATION, list(overrides))
    if config.robot.hardware_service.backend != "simulated":
        raise ValueError("Physical devices are forbidden in this suite")
    return config


def wait_for(check, timeout=5):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        result = check()
        if result:
            return result
        time.sleep(0.01)
    raise TimeoutError("Piper condition not reached")


@contextmanager
def simulated_station(*overrides):
    # A purpose-made, short and private path also fits Linux's sockaddr_un during xdist runs.
    with tempfile.TemporaryDirectory(prefix="pear-test-") as directory:
        path = Path(directory) / "sim.sock"
        settings = simulation(*overrides, f"robot.hardware_service.socket_path={path}", "control.settle_window_s=0.1")
        robot = PiperRobot(settings)
        worker = threading.Thread(target=serve, args=(robot.control_config, robot.robot_config), daemon=True)
        worker.start()
        wait_for(path.exists)
        with Connection(path) as reader:
            try:
                assert reader.call("get_status")["backend"] == "simulated"
                yield settings, reader
            finally:
                wait_for(lambda: not reader.call("get_status")["control_claimed"])
                wait_for(lambda: reader.call("get_status")["state"] not in ("RUNNING", "STOPPING"))
                reader.call("shutdown", confirm=True)
                worker.join(5)
                assert not worker.is_alive()
                assert not path.exists()
