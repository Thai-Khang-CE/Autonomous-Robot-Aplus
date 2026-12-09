import importlib.util
from pathlib import Path
import sys

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "verify_policy_navigation.py"
sys.path.insert(0, str(SCRIPT.parent))
spec = importlib.util.spec_from_file_location("policy_navigation_probe", SCRIPT)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_latest_incomplete_clock_row_uses_previous_fresh_complete_sample():
    rows = ["wall,sim,epoch", "12.0,8.0,2", "12.1,8.1,"]
    assert module.parse_gazebo_clock_lines(rows, 12.11, True) == {
        "receipt_wall": 12.0, "sim_time": 8.0, "epoch": 2,
    }


@pytest.mark.parametrize("row", ["12.0,8.0,", "12.0,,2", "nan,8.0,2", "12.0,8.0,-1"])
def test_malformed_clock_row_does_not_authorize_a_sample(row):
    with pytest.raises(RuntimeError, match="no complete fresh Gazebo clock sample"):
        module.parse_gazebo_clock_lines(["wall,sim,epoch", row], 12.1, True)


def test_stale_or_future_clock_samples_are_rejected():
    with pytest.raises(RuntimeError, match="no complete fresh Gazebo clock sample"):
        module.parse_gazebo_clock_lines(["wall,sim,epoch", "11.0,8.0,2"], 12.0, True)
    with pytest.raises(RuntimeError, match="no complete fresh Gazebo clock sample"):
        module.parse_gazebo_clock_lines(["wall,sim,epoch", "12.2,8.0,2"], 12.0, True)


def test_stopped_recorder_cannot_provide_a_clock_sample():
    with pytest.raises(RuntimeError, match="recorder unavailable"):
        module.parse_gazebo_clock_lines(["wall,sim,epoch", "12.0,8.0,2"], 12.1, False)
