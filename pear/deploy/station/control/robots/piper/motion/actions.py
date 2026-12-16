"""Public bimanual actions use the original model schema. A single-arm delta names this station."""

from typing import Literal

from pear.deploy.station.control.robots.yam.motion.actions import (
    ArmQuantities,
    BimanualDelta,
    GripperAction,
    JointPositions,
    ModelState,
)
from pear.deploy.station.control.robots.yam.motion.actions import CartesianDelta as OriginalDelta


class CartesianDelta(OriginalDelta):
    frame: Literal["piper_station"] = "piper_station"


__all__ = ["ArmQuantities", "BimanualDelta", "CartesianDelta", "GripperAction", "JointPositions", "ModelState"]
