"""Exercise the installed pyAgxArm parser using only in-memory python-can and the pinned SDK's test slave."""

import errno
import sys
import threading
import time
from pathlib import Path
from unittest.mock import patch
from uuid import uuid4

import can

from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError, FeedbackReader
from pear.deploy.station.control.robots.piper.hardware.startup import StartupChecks
from pear.deploy.station.control.robots.piper.hardware.transmit import StrictCanSend
from pear.deploy.station.control.robots.piper.robot import PiperRobot


def main(source: Path) -> None:
    print(StartupChecks.verify_sdk_revision())
    from pyAgxArm import AgxArmFactory, create_agx_arm_config

    # The pinned SDK ships its reference simulator in the source tree only.
    sys.path.insert(0, str(source))
    from tests.slaves.piper_can_slave import PiperCanSlave

    config = PiperRobot(PiperRobot.load_config(PiperRobot.CONFIG_PATH.with_name("simulated.yaml"), []))
    arm_config = config.robot_config.arms["left"]
    channel = uuid4().hex
    slave = PiperCanSlave(channel)
    slave._joints_enabled = [True] * 6
    slave.start()
    bus = can.Bus(interface="virtual", channel=channel)
    done = threading.Event()

    def stream():
        while not done.wait(0.015):
            for frame in slave._standard_feedback_burst():
                bus.send(frame)
            bus.send(can.Message(arbitration_id=0x2A8, is_extended_id=False, data=bytes.fromhex("0000c35003e8c000")))

    worker = threading.Thread(target=stream, daemon=True)
    worker.start()
    try:
        spec = create_agx_arm_config(robot="piper", firmeware_version="v188", interface="virtual", channel=channel)
        arm = AgxArmFactory.create_arm(spec)
        try:
            arm._msg_mode.move_spd_rate_ctrl = arm_config.joint_speed_percent
            arm.connect()
            transmitter = StrictCanSend(arm)
            arm.set_joint_limits_enabled(True)
            gripper = arm.init_effector(arm.OPTIONS.EFFECTOR.AGX_GRIPPER)
            firmware = arm.get_firmware(timeout=2.0, min_interval=0.0)
            if not firmware or firmware.get("software_version") != arm_config.firmware_version:
                raise RuntimeError(f"Unexpected virtual firmware {firmware}")
            time.sleep(0.15)
            timeout = config.control_config.state_timeout_s
            reader = FeedbackReader(arm, gripper, arm_config, timeout)
            joint, grip = arm._parser.joint_12, gripper.get_gripper_status()
            stamps = joint.timestamp, grip.timestamp
            time.sleep(0.05)
            if (
                stamps != (joint.timestamp, grip.timestamp)
                or joint is arm._parser.joint_12
                or grip is gripper.get_gripper_status()
            ):
                raise RuntimeError("SDK did not publish independent joint and gripper samples")
            state = reader.read()
            state.validate(enabled=True)
            if any(state.position[:6]) or abs(state.position[-1] - 0.5) > 1e-9 or abs(state.effort[-1] - 1) > 1e-9:
                raise RuntimeError(f"Unexpected virtual feedback {state}")
            if set(transmitter.counts) != {0x4AF}:
                raise RuntimeError(f"Unexpected frame before control {transmitter.counts}")
            arm.move_j([0.0] * 6)
            gripper.move_gripper_m(value=0.05, force=1.0)
            if not {0x155, 0x156, 0x157, 0x159} <= set(transmitter.counts):
                raise RuntimeError(f"Missing joint or gripper command on virtual bus {transmitter.counts}")
            with patch.object(transmitter.bus, "send", side_effect=OSError(errno.ENOBUFS, "virtual queue full")):
                try:
                    gripper.move_gripper_m(value=0.05, force=1.0)
                except RuntimeError:
                    if not transmitter.fault:
                        raise
                else:
                    raise RuntimeError("Virtual send failure was silently ignored")
            done.set()
            worker.join(1)
            time.sleep(timeout + 0.1)
            try:
                reader.read()
            except FeedbackError:
                print(
                    f"Virtual CAN OK. Firmware {firmware['software_version']}, 50 mm opening, stale feedback rejected."
                )
            else:
                raise RuntimeError("Stale feedback was accepted")
        finally:
            arm.disconnect()
    finally:
        done.set()
        worker.join(1)
        bus.shutdown()
        slave.stop()


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
