import sys
from pathlib import Path
from unittest.mock import patch

import pytest
import yaml

from pear.deploy.station.cli import StationCommand
from pear.deploy.station.control.robots.piper.commands.calibrate import survey
from pear.deploy.station.control.robots.piper.robot import PiperRobot
from piper_rigs import EXAMPLE


@pytest.fixture
def measured():
    return {
        "base_spacing_mm": 618,
        "table_z_mm": -10,
        "clearance_mm": 20,
        "wrist_bounds_mm": {arm: [-80, -40, -50, 50, 12, 72] for arm in ("left", "right")},
        "obstacles_mm": [[600, 620, -30, 30, -10, 60]],
    }


def calibrate(station, measurements, output):
    argv = [
        "pear-station",
        "piper",
        "calibrate",
        "--config",
        str(station),
        "--measurements",
        str(measurements),
        "--output",
        str(output),
    ]
    with patch.object(sys, "argv", argv):
        return StationCommand.from_command_line().subcommand().command.run()


def test_survey_converts_signed_boundaries_preserves_existing_obstacles_without_contacting_hardware(tmp_path, measured):
    site, data, out = (tmp_path / f"{name}.yaml" for name in ("site", "measurements", "candidate"))
    config = yaml.safe_load(EXAMPLE.read_text())
    original = [1, 0, 0, 0.01, 0.02, 0.03]
    config["robot"]["geometry"]["obstacles"] = [original]
    site.write_text(yaml.safe_dump(config))
    data.write_text(yaml.safe_dump(measured))
    with patch.object(PiperRobot, "open", side_effect=AssertionError):
        result = calibrate(site, data, out)
        with pytest.raises(FileExistsError):
            calibrate(site, data, out)
    assert result["home"]["left_arm"]["y"] == 30.9
    assert result["home"]["right_arm"]["y"] == -30.9
    assert result["motion_blockers"]  # calibration is independent of adapter identity
    assert Path(result["candidate"]) == out and out.stat().st_mode & 0o077 == 0
    cfg = PiperRobot(PiperRobot.load_config(out, [])).robot_config
    assert cfg.geometry.workspace_z_min_m == pytest.approx(0.010)
    assert cfg.geometry.wrist_boxes["left"] == pytest.approx([-0.06, 0, 0.042, 0.04, 0.1, 0.06])
    assert cfg.geometry.obstacles[0] == original
    assert cfg.geometry.obstacles[1] == pytest.approx([0.61, 0, 0.025, 0.02, 0.06, 0.07])
    assert yaml.safe_load(site.read_text()) == config


@pytest.mark.parametrize(
    ("key", "value"),
    [
        ("base_spacing_mm", 0),
        ("base_spacing_mm", float("nan")),
        ("table_z_mm", None),
        ("clearance_mm", -1),
        ("clearance_mm", True),
        ("wrist_bounds_mm", {"typo": [0, 10] * 3}),
        ("wrist_bounds_mm", {"left": None, "right": []}),
        ("wrist_bounds_mm", {"left": [0, 10] * 3, "right": [20, 1] * 3}),
        ("obstacles_mm", [[0, 0, 1, 2, 3, 4]]),
        ("obstacles_mm", [[0, 1, 0, True, 0, 1]]),
        ("typo", 10),
    ],
)
def test_invalid_survey_has_no_fallbacks(measured, key, value):
    config = PiperRobot(PiperRobot.load_config(EXAMPLE, [])).robot_config
    with pytest.raises(ValueError):
        survey(measured | {key: value}, config.geometry)


def test_survey_refuses_colliding_home_and_does_not_write_partial_files(tmp_path, measured):
    site, data, out = (tmp_path / f"{name}.yaml" for name in ("site", "measurements", "candidate"))
    site.write_text(EXAMPLE.read_text())
    data.write_text(yaml.safe_dump(measured | {"base_spacing_mm": 60}))
    with pytest.raises(ValueError, match="clearance"):
        calibrate(site, data, out)
    assert not out.exists()


def test_wrist_measurements_optional_and_preserve_existing_boxes(measured):
    from dataclasses import replace

    cfg = PiperRobot(PiperRobot.load_config(EXAMPLE, [])).robot_config
    wrists = measured.pop("wrist_bounds_mm")
    assert survey(measured, cfg.geometry)["wrist_boxes"] == {}
    assert survey(measured | {"wrist_bounds_mm": {"left": None, "right": None}}, cfg.geometry)["wrist_boxes"] == {}
    first = survey(measured | {"wrist_bounds_mm": {"left": wrists["left"]}}, cfg.geometry)
    assert set(first["wrist_boxes"]) == {"left"}
    geometry = replace(cfg.geometry, **first)
    second = survey(measured | {"wrist_bounds_mm": {"left": None, "right": wrists["right"]}}, geometry)
    assert second["wrist_boxes"]["left"] == second["wrist_boxes"]["right"] == geometry.wrist_boxes["left"]
