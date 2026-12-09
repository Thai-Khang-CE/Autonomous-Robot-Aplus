"""Expand the actual model to verify the shutdown helper's qualification scope."""
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import xacro


MODEL = Path(__file__).resolve().parents[2] / "src/robot_aplus_simulation/urdf/simulation.urdf.xacro"


@pytest.mark.parametrize("navigation,benchmark,expected", [
    ("false", "false", 0), ("true", "false", 1),
    ("false", "true", 1), ("true", "true", 1),
])
def test_model_has_one_shutdown_helper_only_in_navigation_modes(navigation, benchmark, expected):
    xml = ET.fromstring(xacro.process_file(str(MODEL), mappings={
        "navigation_qualification": navigation, "benchmark_navigation": benchmark,
    }).toxml())
    helper = xml.findall(".//plugin[@name='robot_aplus::FixtureShutdown']")
    assert len(helper) == expected
    assert all(item.attrib["filename"] == "libfixture_shutdown.so" for item in helper)
    assert len(xml.findall(".//plugin[@name='robot_aplus::CommandWatchdog']")) == 1
    drive, = xml.findall(".//plugin[@name='gz::sim::systems::DiffDrive']")
    assert drive.findtext("topic") == "/model/robot_aplus/guarded_cmd_vel"
    assert drive.findtext("max_linear_acceleration") == "0.12"
    assert drive.findtext("max_angular_acceleration") == "0.6"


def test_motion_fixture_does_not_get_duplicate_model_shutdown_helper():
    xml = ET.fromstring(xacro.process_file(str(MODEL), mappings={
        "motion_qualification": "true", "navigation_qualification": "false",
        "benchmark_navigation": "false",
    }).toxml())
    assert not xml.findall(".//plugin[@name='robot_aplus::FixtureShutdown']")
