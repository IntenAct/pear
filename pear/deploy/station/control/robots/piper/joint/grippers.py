"""Position control with independent, fresh width samples for resistance confirmation."""

import numpy as np

from pear.deploy.station.control.joint.operations import GripperEndpointTimeout, GripperOperation
from pear.deploy.station.control.joint.stability import SampleWindow
from pear.deploy.station.control.joint.trajectory import CommandSample
from pear.deploy.station.control.robots.piper.layout import LAYOUT
from pear.deploy.station.control.robots.yam.joint.grippers import GripperOutcome


class PiperGripperOperation(GripperOperation):
    def __init__(self, control_config, robot_config, targets, states, gripper_request):
        if (
            not gripper_request
            or not set(gripper_request) <= set(LAYOUT.arms)
            or not all(type(value) is bool for value in gripper_request.values())
        ):
            raise ValueError("Expected gripper directions by arm")
        super().__init__(control_config, robot_config, dict(gripper_request))
        self.starts = {k: states[k].position[-1] for k in self.opens_by_arm}
        # A blocked gripper's command can still be zero. Reopening must begin at its measured aperture.
        self.profiles = {
            k: self.new_profile(k, float(np.clip(self.starts[k], 0, 1)) if opens else targets[k][-1])
            for k, opens in self.opens_by_arm.items()
        }
        self.already_closed = {k for k in self.profiles if targets[k][-1] <= robot_config.gripper_tolerance}
        self.previously_blocked = {}
        self.windows = {k: SampleWindow(control_config, robot_config.gripper_contact_confirm_s) for k in self.profiles}
        self.outcomes = {}
        self.end_times = {}
        self.readings = {}
        self.blocked_gripper_openings = {}
        self.count = 0

    def _resistance(self, side, state):
        cfg = self.robot_config
        window = self.windows[side]
        if not window.add(
            state.gripper_stamp, None, (state.position[-1], abs(state.velocity[-1]), abs(state.effort[-1]))
        ):
            return False
        if not SampleWindow.is_complete(window.samples, cfg.gripper_contact_confirm_s, self.control_config.rate_hz):
            return False
        width, velocity, force = np.asarray([s.value for s in window.samples]).T
        threshold = cfg.gripper_contact_effort_ratio * cfg.arms[side].gripper_force_n
        return (
            min(width) > cfg.gripper_tolerance
            and (
                self.starts[side] - max(width) > cfg.gripper_tolerance
                or (
                    (side in self.already_closed or threshold > 0)
                    and max(width) < 1 - cfg.gripper_tolerance
                    and min(force) > 0
                    and min(force) >= threshold
                )
                or (
                    side in self.previously_blocked
                    and max(abs(width - self.previously_blocked[side])) <= cfg.gripper_tolerance
                )
            )
            and np.ptp(width) <= cfg.gripper_tolerance
            and np.mean(velocity) <= cfg.velocity_tolerance
            and np.mean(force) >= threshold
        )

    def advance(self, now, states, targets):
        position = np.array(LAYOUT.join(targets), dtype=float)
        velocity, acceleration = np.zeros_like(position), np.zeros_like(position)
        for side, profile in self.profiles.items():
            if side in self.outcomes:
                continue
            index = LAYOUT.gripper_indices[LAYOUT.arms.index(side)]
            state = states[side]
            width = state.position[-1]
            self.readings[side] = {
                "initial_opening": self.starts[side],
                "final_opening": width,
                "force_n": state.effort[-1],
            }
            if side not in self.end_times:
                value, velocity[index], acceleration[index], done = profile.advance()
                position[index] = profile.endpoint if done else value
                profile.accept(position[index])
                if done:
                    self.end_times[side] = now
                continue
            if abs(width - profile.endpoint) <= self.robot_config.gripper_tolerance:
                outcome = (
                    GripperOutcome.OPEN if self.opens_by_arm[side] else GripperOutcome.CLOSED_WITHOUT_CONFIRMED_OBJECT
                )
            elif not self.opens_by_arm[side] and self._resistance(side, state):
                self.blocked_gripper_openings[side] = width
                outcome = GripperOutcome.RESISTANCE_DETECTED
            elif now - self.end_times[side] > self.control_config.settle_timeout_s:
                raise GripperEndpointTimeout(f"{side}: no confirmed endpoint or moving-to-blocked transition")
            else:
                continue
            self.outcomes[side] = outcome.value
        self.count += 1
        return CommandSample(position, velocity, acceleration, len(self.outcomes) == len(self.profiles), position)

    def report(self):
        return {"outcomes": dict(self.outcomes), "grippers": self.readings, "updates_sent": self.count}
