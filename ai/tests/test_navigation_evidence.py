import csv
import importlib.util
import json
from pathlib import Path

HELPER = Path(__file__).resolve().parents[1] / "scripts" / "navigation_failure_evidence.py"
SPEC = importlib.util.spec_from_file_location("stage_c_failure_evidence", HELPER)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC is not None and SPEC.loader is not None
SPEC.loader.exec_module(MODULE)
write_failure_observation_artifacts = MODULE.write_failure_observation_artifacts


def _write(output, *, odometry_rows=(), final_rows=(), watchdog_rows=(), executor_alive=False):
    return write_failure_observation_artifacts(
        output,
        event_id="failure-1",
        boot_id="boot-1",
        failure_wall_s=12.5,
        executor_thread_alive=executor_alive,
        odometry_rows=odometry_rows,
        final_command_rows=final_rows,
        watchdog_rows=watchdog_rows,
        latest_odometry_velocity=(0.0, 0.0),
        latest_odometry_pose=(1.0, 2.0, 0.0),
        latest_watchdog_state="emergency_stop",
        latest_watchdog_wheel_targets_zero=True,
        latest_watchdog_source_wall_s=12.4,
        latest_simulation_time_s=3.0,
    )


def test_failure_snapshot_and_core_traces_write_when_executor_stopped(tmp_path):
    statuses = _write(
        tmp_path,
        odometry_rows=[(12.1, 2.8, 1.0, 2.0, 0.0, 0.01, 0.0)],
        final_rows=[(12.2, 0.0, 0.0), (12.3, 0.01, 0.0)],
        watchdog_rows=[(12.3, "emergency_stop")],
    )

    assert all(item["status"] == "written" for item in statuses)
    with (tmp_path / "odometry_samples.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.reader(stream))
    assert rows[1][5:] == ["0.01", "0.0"]
    snapshot = json.loads((tmp_path / "exception_stop_observation.json").read_text())
    assert snapshot["executor_thread_alive_at_snapshot"] is False
    assert snapshot["odom_sample_count"] == 1
    assert snapshot["final_nonzero_command_count"] == 1
    assert snapshot["stop_latency_verified"] is False


def test_existing_failure_artifacts_are_preserved(tmp_path):
    existing = tmp_path / "odometry_samples.csv"
    existing.write_text("historical,content\n", encoding="utf-8")

    statuses = _write(tmp_path, odometry_rows=[(1, 2, 3)])

    assert existing.read_text(encoding="utf-8") == "historical,content\n"
    assert {item["path"]: item["status"] for item in statuses}["odometry_samples.csv"] == (
        "preserved_existing"
    )
    assert (tmp_path / "final_commands.csv").exists()
    assert (tmp_path / "exception_stop_observation.json").exists()


def test_one_artifact_error_does_not_hide_remaining_core_traces(tmp_path, monkeypatch):
    create_csv = MODULE._create_csv

    def fail_odometry(path, header, rows):
        if path.name == "odometry_samples.csv":
            raise OSError("injected odometry artifact write failure")
        return create_csv(path, header, rows)

    monkeypatch.setattr(MODULE, "_create_csv", fail_odometry)
    statuses = _write(
        tmp_path,
        odometry_rows=[(1, 2, 3)],
        final_rows=[(1.0, 0.0, 0.0)],
        watchdog_rows=[(1.0, "emergency_stop")],
    )

    by_path = {item["path"]: item for item in statuses}
    assert by_path["odometry_samples.csv"]["status"] == "error"
    assert by_path["final_commands.csv"]["status"] == "written"
    assert by_path["watchdog_status.csv"]["status"] == "written"
    assert by_path["exception_stop_observation.json"]["status"] == "written"
