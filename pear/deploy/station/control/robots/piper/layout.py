"""The two robots share the 6+1 per side bimanual coordinate contract."""

import math

from pear.deploy.station.control.robots.yam.layout import BOTH_ARMS, LAYOUT, ArmName

FOLDED_STOP_TOLERANCE_RAD = math.radians(0.1)


def selected_arms(side):
    if side == BOTH_ARMS:
        return LAYOUT.arms
    if side not in LAYOUT.arms:
        raise ValueError("Select left, right or both arms")
    return (side,)


__all__ = ["BOTH_ARMS", "FOLDED_STOP_TOLERANCE_RAD", "LAYOUT", "ArmName", "selected_arms"]
