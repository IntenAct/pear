"""Keep planned tilt adjustments separate from measured TCP feedback."""

from dataclasses import dataclass, field

from pear.deploy.station.control.robots.yam.motion.results import YAMMotionResult


@dataclass(frozen=True)
class PiperMotionResult(YAMMotionResult):
    ik_adjustments: dict[str, dict] = field(default_factory=dict)
    suggested_action: dict[str, dict[str, float]] | None = None

    def to_record(self):
        record = super().to_record()
        if self.ik_adjustments:
            record["ik_adjustments"] = self.ik_adjustments
        if self.suggested_action:
            record["suggested_action"] = self.suggested_action
        return record
