import json
from threading import Event

import pytest

from robot_aplus_rl import evidence_receipt_writer as module
from robot_aplus_rl import independent_abort


def test_blocked_receipt_does_not_block_heartbeat_or_mutate_snapshot(tmp_path, monkeypatch):
    entered, release = Event(), Event()
    original_write = module.write_json_atomic

    def blocked_write(path, value):
        entered.set()
        assert release.wait(timeout=2)
        original_write(path, value)

    monkeypatch.setattr(module, "write_json_atomic", blocked_write)
    now = 1_000_000_000
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: now)
    heartbeats = []
    monkeypatch.setattr(independent_abort, "write_json_atomic",
                        lambda path, value, **kwargs: heartbeats.append(value))
    writer = module.EvidenceReceiptWriter()
    payload = {"accepted": True, "nested": {"epoch": 2}}
    try:
        writer.submit(tmp_path / "receipt.json", payload)
        assert entered.wait(timeout=1)
        payload["nested"]["epoch"] = 3
        previous = None
        # 330 ms of injected control time while the evidence writer is blocked.
        for _ in range(33):
            now += 10_000_000
            previous = independent_abort.refresh_heartbeat(
                tmp_path / "heartbeat.json", {}, previous, lease_ns=250_000_000)
        assert len(heartbeats) == 33 and not (tmp_path / "receipt.json").exists()
    finally:
        release.set()
        writer.close()
    assert json.loads((tmp_path / "receipt.json").read_text())["nested"]["epoch"] == 2


def test_synchronous_receipt_delay_reproduces_heartbeat_expiration(tmp_path, monkeypatch):
    now = 1_000_000_000
    monkeypatch.setattr(independent_abort, "monotonic_ns", lambda: now)
    monkeypatch.setattr(independent_abort, "write_json_atomic", lambda *args, **kwargs: None)
    previous = independent_abort.refresh_heartbeat(tmp_path / "heartbeat.json", {}, None,
                                                  lease_ns=250_000_000)
    now += 330_000_000  # Reproduce the main-thread pause; never renew a missed lease.
    with pytest.raises(RuntimeError, match="before refresh"):
        independent_abort.refresh_heartbeat(tmp_path / "heartbeat.json", {}, previous,
                                            lease_ns=250_000_000)


def test_existing_receipt_is_preserved_and_export_failure_is_reported(tmp_path):
    path = tmp_path / "existing.json"
    path.write_text("historical evidence")
    writer = module.EvidenceReceiptWriter()
    writer.submit(path, {"replacement": True})
    with pytest.raises(RuntimeError, match="receipt export failed"):
        writer.close()
    assert path.read_text() == "historical evidence"


def test_duplicate_and_closed_receipt_submission_is_rejected(tmp_path):
    writer = module.EvidenceReceiptWriter()
    path = tmp_path / "receipt.json"
    writer.submit(path, {})
    with pytest.raises(FileExistsError, match="duplicate"):
        writer.submit(path, {})
    writer.close()
    with pytest.raises(RuntimeError, match="closed"):
        writer.submit(tmp_path / "late.json", {})
