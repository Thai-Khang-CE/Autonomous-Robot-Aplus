import importlib.util
import json
from pathlib import Path

import pytest

path = Path(__file__).resolve().parents[1] / "scripts/navigation_failure_evidence.py"
spec = importlib.util.spec_from_file_location("watchdog_completion_evidence", path)
helper = importlib.util.module_from_spec(spec)
spec.loader.exec_module(helper)


def evidence(tmp_path, *, force=False, summary=True, dropped=0):
    row = dict(sequence=1, pid=42, boot_id="boot", clock="CLOCK_MONOTONIC")
    (tmp_path / "watchdog.jsonl").write_text(json.dumps(row) + "\n")
    if summary:
        (tmp_path / "watchdog.jsonl.summary.json").write_text(json.dumps(dict(
            pid=42, boot_id="boot", writer_joined=True, dropped=dropped,
            written_through_sequence=1)))
    (tmp_path / "simulation.cleanup.json").write_text(json.dumps(dict(
        signals_sent={"SIGINT": [1], "SIGKILL": [42] if force else []},
        remaining_live_members=[])))


def test_clean_completion_requires_closed_writer_and_verified_identity(tmp_path):
    evidence(tmp_path)
    assert helper.require_completed_watchdog_trace(tmp_path, boot_id="boot", process_id=42)["verified"]


def test_missing_summary_cannot_be_reported_as_completed(tmp_path):
    evidence(tmp_path, summary=False)
    with pytest.raises(RuntimeError, match="incomplete watchdog"):
        helper.require_completed_watchdog_trace(tmp_path, boot_id="boot", process_id=42)


def test_forced_teardown_cannot_be_reported_as_graceful(tmp_path):
    evidence(tmp_path, force=True)
    with pytest.raises(RuntimeError, match="forced teardown"):
        helper.require_completed_watchdog_trace(tmp_path, boot_id="boot", process_id=42)


def test_dropped_trace_records_cannot_pass_acceptance(tmp_path):
    evidence(tmp_path, dropped=1)
    with pytest.raises(RuntimeError, match="completeness failed"):
        helper.require_completed_watchdog_trace(tmp_path, boot_id="boot", process_id=42)


@pytest.mark.parametrize("suffix", ["", "\n"])
def test_trace_requires_correct_sequence_and_complete_framing(tmp_path, suffix):
    evidence(tmp_path)
    path = tmp_path / "watchdog.jsonl"
    row = json.loads(path.read_text())
    if suffix:
        row["sequence"] = 2
    path.write_text(json.dumps(row) + suffix)
    with pytest.raises(RuntimeError, match="completeness failed"):
        helper.require_completed_watchdog_trace(tmp_path, boot_id="boot", process_id=42)
