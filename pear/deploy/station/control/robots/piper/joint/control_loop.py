"""Service-owned 50 Hz position loop, including braking and a measured-position fault hold."""

import time

from pear.deploy.station.control.joint.control_loop import Braking, JointControlLoop
from pear.deploy.station.control.joint.recovery import MeasuredHoldRecovery
from pear.deploy.station.control.robots.piper.hardware.arm_state import FeedbackError, bounded_hold
from pear.deploy.station.control.robots.piper.hardware.driver import PiperDriver
from pear.deploy.station.control.robots.piper.joint.grippers import PiperGripperOperation
from pear.deploy.station.control.schemas import MOVING_CONTROL_STATES, ControlState


class PiperMeasuredHold(MeasuredHoldRecovery):
    def _measured_targets(self, control_loop):
        # Only change the reference on an arm for which this driver may actually issue a hold.
        measured = super()._measured_targets(control_loop)
        for name in control_loop.layout.arms:
            if name not in control_loop.driver.sides:
                measured[name] = control_loop.targets[name]
        # The measured reading itself remains available in the snapshot, including encoder
        # roundoff against the folded stops. Keep the target identical to the legal command.
        try:
            return bounded_hold(measured, control_loop.limits)
        except (FeedbackError, ValueError):
            # The last write gate rejects an unsafe hold. Do not lose the latched fault.
            return measured


class PiperControlLoop(JointControlLoop):
    GRIPPER_OPERATION_CLASS = PiperGripperOperation
    RECOVERY_POLICY_CLASS = PiperMeasuredHold
    BRAKING = Braking.MOVE_CAPS
    CHECKS_VELOCITY_RMS = True

    def __init__(self, driver, control_config, robot_config):
        super().__init__(driver, control_config, robot_config)
        self.handing_over = False
        self.last_cycle = time.monotonic()
        self.max_cycle_s = self.cycle_s = 0.0

    def step(self):
        with self.lock:
            if self.handing_over or self._exit_event.is_set():
                return
            now = time.monotonic()
            self.cycle_s = now - self.last_cycle
            self.max_cycle_s = max(self.cycle_s, self.max_cycle_s)
            self.last_cycle = now
            super().step()

    def check_tracking(self, feedback):
        # Feedback can be perfectly fresh after a stalled trajectory executor. Latch a fault
        # with the new measured pose before the operation can send its next sample.
        if self.status in MOVING_CONTROL_STATES and self.cycle_s > self._control_config.state_timeout_s:
            raise RuntimeError(f"Control loop stalled for {self.cycle_s:.3f} s")
        super().check_tracking(feedback)

    def begin_handover(self):
        """Under the lock, prevent one last control step racing a handover to both arms."""
        if self.status != ControlState.HOLD or not self._is_settled:
            raise RuntimeError("Cannot transfer a moving or faulted control loop")
        # Hardware.enable owns feedback checks while the peer transitions through partial power.
        self.handing_over = True

    @classmethod
    def attach(cls, hardware, sides, check_owner, previous):
        """Adopt existing commands without sending again, even if an obstructed finger reports a different width."""
        driver = PiperDriver(hardware, ())
        try:
            loop = cls(driver, hardware.control, hardware.config)
            loop.targets = bounded_hold(loop.targets, loop.limits) | hardware.last_target
            if previous is not None:
                loop._blocked_gripper_openings = previous._blocked_gripper_openings
            held = loop.layout.join(loop.targets)
            driver.checker.check(held)
            loop.trajectory.hold(held)
            loop.check_tracking(loop.snapshot())
            check_owner()
            driver.sides = tuple(sides)
            loop.start()
            return loop
        except BaseException:
            driver.close()
            raise

    def begin_grippers(self, gripper_request):
        with self.lock:
            previous = self._blocked_gripper_openings or {}
            operation = super().begin_grippers(gripper_request)
            operation.previously_blocked = previous
            operation.blocked_gripper_openings.update(
                (arm, width) for arm, width in previous.items() if arm not in gripper_request
            )
            # JointControlLoop commits the new map once settling succeeds.
            self._blocked_gripper_openings = previous
            return operation

    def recover(self, **kwargs):
        # A feedback outage permits explicit requalification. A failed write requires inspection.
        with self.lock:
            if (
                self.status == ControlState.FAULT
                and not self.driver.write_failed
                and self._fault_hold_error is not None
            ):
                self.check_states(self.driver.read_for_recovery())
                self.driver.hold_suppressed = False
                self._fault_hold_error = None
        return super().recover(**kwargs)
