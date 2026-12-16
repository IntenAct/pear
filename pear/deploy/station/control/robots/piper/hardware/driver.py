"""Last write gate on the service side of the control loop."""

import time

from pear.deploy.station.control.joint.driver import JointDriver
from pear.deploy.station.control.robots.piper.hardware.arm_state import WriteBlocked, bounded_hold
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.piper.motion.collision import CollisionChecker


class PiperDriver(JointDriver):
    def __init__(self, hardware, sides):
        self.hardware, self.sides = hardware, tuple(sides)
        self.checker = CollisionChecker(hardware.config.geometry)
        self.limits = hardware.config.joint_limits()
        self.valid_until = 0.0
        self.write_failed = False
        self.hold_suppressed = False
        self.closed = False

    def read(self):
        self.valid_until = 0.0
        states = self.hardware.read()
        positions = LAYOUT.join({name: s.position for name, s in states.items()})
        self.limits.check_positions(positions, LAYOUT, self.limits.feedback_tolerance)
        self.checker.check(positions)
        self.valid_until = min(s.oldest_stamp for s in states.values()) + self.hardware.control.state_timeout_s
        return states

    def read_for_recovery(self):
        return self.read()

    def send(self, targets, velocities=None):
        self.hold_suppressed = False
        if self.closed or self.write_failed:
            raise RuntimeError("Driver closed or previous CAN write failed")
        if time.monotonic() >= self.valid_until:
            self.hold_suppressed = True
            raise RuntimeError("No valid feedback for a position hold")
        if not self.sides:
            # Attaching to a hardware hold. The service grants writes only after checking the old commands.
            self.checker.check(LAYOUT.join(bounded_hold(targets, self.limits)))
            return
        positions = LAYOUT.join(targets)
        self.limits.check_positions(positions, LAYOUT)
        self.checker.check(positions)
        try:
            self.hardware.write(targets, self.sides)
        except WriteBlocked:
            self.valid_until = 0.0
            self.hold_suppressed = True
            raise
        except Exception:
            # A partial dual write cannot be rolled back by replaying the old targets.
            self.write_failed = True
            raise

    def close(self):
        # The service alone owns the adapter locks and the hardware connections.
        self.closed = True
