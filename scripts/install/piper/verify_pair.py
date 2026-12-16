"""Exercise service ownership and two installed pyAgxArm parsers on private in-memory buses only."""

import logging
import sys
import threading
import time
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch
from uuid import uuid4

import can
import numpy as np

from pear.deploy.station.control.joint.trajectory import JointMove
from pear.deploy.station.control.robots.piper.hardware.arms import PiperHardware
from pear.deploy.station.control.robots.piper.hardware.startup import StartupChecks
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from pear.deploy.station.control.robots.piper.service.protocol import VERSION, encode
from pear.deploy.station.control.robots.piper.service.server import PiperHardwareService


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def main(source, *, rest=False):
    StartupChecks.verify_sdk_revision()
    from pyAgxArm import create_agx_arm_config

    sys.path.insert(0, str(source))
    from tests.slaves.piper_can_slave import PiperCanSlave

    class Follower(PiperCanSlave):
        """Echo the joint pair payloads at ideal position, with independent width and enable feedback."""

        def __init__(self, channel):
            super().__init__(channel)
            self._ctrl_mode = self._mode_feedback = 0
            self.position = [bytes(8) for _ in range(3)]
            if rest:
                self.position[0] = bytes(4) + (-2000).to_bytes(4, "big", signed=True)
                self.position[1] = (1400).to_bytes(4, "big") + bytes(4)
            self.gripper = (100000).to_bytes(4, "big") + bytes(4)
            self.pause = threading.Event()
            self.powered = False

        def _apply_host_command(self, aid, data):
            super()._apply_host_command(aid, data)
            with self._state_lock:
                if aid == 0x471:
                    self.powered = True
                if 0x155 <= aid <= 0x157 and (not rest or self.powered):
                    self.position[aid - 0x155] = data
                elif aid == 0x159:
                    self.gripper = data[:6] + bytes([64, 0])

        def _master_feedback_messages(self):
            frames = super()._master_feedback_messages()
            with self._state_lock:
                for frame, data in zip(frames[-3:], self.position, strict=True):
                    frame.data = bytearray(data)
                frames.append(can.Message(arbitration_id=0x2A8, is_extended_id=False, data=self.gripper))
            return frames

        def stream(self):
            while not self._stop.wait(0.012):
                if not self.pause.is_set():
                    for frame in self._standard_feedback_burst():
                        self._send_and_record(frame)

    cfg = PiperRobot.load_config(PiperRobot.CONFIG_PATH.with_name("simulated.yaml"), [])
    require(cfg.robot.hardware_service.backend == "simulated", "Expected the isolated test station")
    robot = PiperRobot(cfg)
    control, config = robot.control_config, robot.robot_config
    devices = {arm: uuid4().hex for arm in LAYOUT.arms}
    channels = {c.channel: devices[arm] for arm, c in config.arms.items()}

    def virtual_spec(*, robot, firmeware_version, interface, channel):
        return create_agx_arm_config(
            robot=robot, firmeware_version=firmeware_version, interface="virtual", channel=channels[channel]
        )

    def virtual_link(arm, snapshot):
        return {"channel": channels[arm.channel], "state": "VIRTUAL"}

    with ExitStack() as stack:
        followers = {arm: Follower(channel) for arm, channel in devices.items()}
        for follower in followers.values():
            follower.start()
            thread = threading.Thread(target=follower.stream, daemon=True)
            thread.start()
            stack.callback(thread.join, 1)
            stack.callback(follower.stop)

        # Exercise production paths through the SDK. No system CAN enumeration or real interfaces.
        stack.enter_context(patch("pyAgxArm.create_agx_arm_config", new=virtual_spec))
        stack.enter_context(patch.object(StartupChecks, "inspect_bus", new=virtual_link))
        stack.enter_context(patch.object(StartupChecks, "can_links", return_value={}))
        links = {name: virtual_link(arm, {}) for name, arm in config.arms.items()}
        stack.enter_context(patch.object(StartupChecks, "reserve", return_value=links))
        service = PiperHardwareService(control, config)
        hw = service.hardware = PiperHardware(control, config)
        hw.connect()
        stack.callback(hw.shutdown)
        time.sleep(0.1)
        first = service.status()
        require(first["motors"] == dict(left="disabled", right="disabled"), first)
        require(all(link["firmware"] == "S-V1.8-8" for link in first["can"].values()), first)
        encode(service.request(None, dict(version=VERSION, op="get_state", deadline=time.monotonic() + 0.5, data={})))
        for tx in hw.transmitters.values():
            require(set(tx.counts) == {0x4AF}, "Unexpected preflight frame")
        owner = object()
        key = service.authority.acquire(owner)
        done = threading.Event()

        def renew():
            while not done.wait(0.1):
                service.authority.heartbeat(key)

        keeper = threading.Thread(target=renew, daemon=True)
        keeper.start()
        stack.callback(keeper.join, 1)
        stack.callback(done.set)
        if rest:
            result = service.request(
                owner,
                dict(
                    version=VERSION,
                    op="recover_rest",
                    deadline=time.monotonic() + 0.5,
                    token=key,
                    data=dict(side="both", confirm=True),
                ),
            )
            require(result["phase"] == "complete" and result["side"] == "both", result)
            for name in LAYOUT.arms:
                require(hw.transmitters[name].counts[0x471] == 1, "Unexpected enable count")
                np.testing.assert_allclose(result["after"][name], result["target"][name], atol=2e-5)
            print("Virtual folded startup verified, both targets reached in one paired recovery.")
        service.enable(owner, key, list(LAYOUT.arms))
        loop = service.loop
        stack.callback(loop.close)
        for follower in followers.values():
            ids = [m.arbitration_id for m in follower.host_frames]
            require(ids.count(0x471) == 1, ids)
            require(ids.index(0x157) < ids.index(0x471) < ids.index(0x159), ids)
        start = LAYOUT.join(loop.targets)
        np.testing.assert_array_equal(start, ((0.0,) * 6 + (1.0,)) * 2)
        before = hw.transmitters["right"].counts.copy()
        move = JointMove.build(start, (0.03, *start[1:]), config.joint_limits(), LAYOUT, speed_scale=0.25)
        service.execute(
            owner,
            key,
            dict(kind="move", generation=loop.generation, start=start, goal=move.goal, motion_caps=move.motion_caps),
            time.monotonic() + 0.5,
        )
        loop.wait_for_hold(8, label="Virtual joint move")
        np.testing.assert_allclose(loop.states["left"].position[0], 0.03, atol=2e-5)
        service.execute(
            owner,
            key,
            dict(
                kind="grippers", generation=loop.generation, start=LAYOUT.join(loop.targets), directions={"left": False}
            ),
            time.monotonic() + 0.5,
        )
        loop.wait_for_hold(8, label="Virtual close")
        require(
            service.grippers.report()["outcomes"] == {"left": "closed_without_confirmed_object"},
            service.grippers.report(),
        )
        require(hw.transmitters["right"].counts == before, "Unrequested right arm writes")
        done.set()
        keeper.join(1)
        service.release(owner)
        status = service.status()
        encode(loop.snapshot())
        require(status["motors"] == dict(left="enabled", right="enabled") and not status["control_claimed"], status)
        require(all(arm.is_connected() for arm, _ in hw.devices.values()), "Client exit closed an SDK connection")
        counts = {k: tx.counts.copy() for k, tx in hw.transmitters.items()}
        # This intentional fault normally logs tracebacks. Assert the result instead.
        with patch.object(logging.getLogger("pear.deploy.station.control.joint.control_loop"), "disabled", True):
            followers["right"].pause.set()
            time.sleep(control.state_timeout_s + 0.2)
        require(loop.status == "FAULT", loop.snapshot())
        require(service.status()["motors"] == dict(left="enabled", right="unknown"), service.status())
        require(counts == {k: tx.counts for k, tx in hw.transmitters.items()}, "Unexpected writes on stale status")
        print(
            "Virtual pair OK. Qualified both arms, held zero, moved only left, released without disconnect, "
            "and latched a stale right bus without writes."
        )


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve(), rest="--rest" in sys.argv[2:])
