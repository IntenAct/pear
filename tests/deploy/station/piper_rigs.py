"""Offline PiPER planning fixtures, without a robot service."""

from pear.deploy.station.control.robots.piper.robot import PiperRobot

SIMULATION = PiperRobot.CONFIG_PATH.with_name("simulated.yaml")
ARM_HOME = (0.0,) * 6 + (1.0,)
HOME = ARM_HOME * 2


def simulation(*overrides):
    return PiperRobot.load_config(SIMULATION, list(overrides))
