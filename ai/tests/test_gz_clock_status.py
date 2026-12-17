import json
from time import monotonic_ns

import pytest

from robot_aplus_rl.gz_clock_status import ClockEpochMonitor, parse_clock_status_line


def _row(**changes):
    now_ns = monotonic_ns()
    row = {
        "schema": 1,
        "clock_type": "CLOCK_MONOTONIC",
        "boot_id": "boot-test",
        "pid": 1234,
        "sequence": 1,
        "epoch": 0,
        "received_monotonic_ns": now_ns,
        "emitted_monotonic_ns": now_ns,
        "valid": True,
        "sim_time_ns": 5_000_000_000,
    }
    row.update(changes)
    return row


def _parse(row, *, previous_sequence=0, previous_epoch=0, now_ns=None, require_fresh=True):
    return parse_clock_status_line(
        json.dumps(row),
        expected_boot_id="boot-test",
        expected_pid=1234,
        previous_sequence=previous_sequence,
        previous_epoch=previous_epoch,
        now_ns=monotonic_ns() if now_ns is None else now_ns,
        require_fresh=require_fresh,
    )


def test_clock_status_parser_accepts_fresh_monotonic_sample():
    assert _parse(_row())["sim_time_ns"] == 5_000_000_000


@pytest.mark.parametrize(
    ("changes", "message"),
    [
        ({"boot_id": "old-boot"}, "boot ID"),
        ({"schema": True}, "schema"),
        ({"pid": 1235}, "process identity"),
        ({"clock_type": "CLOCK_REALTIME"}, "incompatible clock"),
        ({"sequence": True}, "sequence"),
        ({"epoch": -1}, "epoch"),
        ({"valid": False}, "must not carry"),
    ],
)
def test_clock_status_parser_rejects_invalid_identity_or_fields(changes, message):
    with pytest.raises(ValueError, match=message):
        _parse(_row(**changes))


def test_clock_status_parser_rejects_replayed_sequence_and_rewound_epoch():
    row = _row(sequence=2, epoch=3)
    with pytest.raises(ValueError, match="sequence did not advance"):
        _parse(row, previous_sequence=2)
    with pytest.raises(ValueError, match="epoch moved backwards"):
        _parse(_row(sequence=2, epoch=2), previous_sequence=1, previous_epoch=3)


def test_clock_status_parser_rejects_stale_or_cross_domain_timestamps():
    old = monotonic_ns() - 300_000_001
    with pytest.raises(ValueError, match="stale"):
        _parse(_row(received_monotonic_ns=old, emitted_monotonic_ns=old))
    now_ns = monotonic_ns()
    with pytest.raises(ValueError, match="timestamp order"):
        _parse(_row(received_monotonic_ns=now_ns + 1, emitted_monotonic_ns=now_ns + 2), now_ns=now_ns)


def test_clock_epoch_monitor_detects_backward_jump_and_invalid_time():
    monitor = ClockEpochMonitor("boot-test", 1234)
    monitor.receive(10, 0, received_ns=100)
    first = monitor.snapshot()
    monitor.receive(11, 0, received_ns=200)
    assert monitor.snapshot()["epoch"] == 0
    monitor.receive(0, 0, received_ns=300)
    rewound = monitor.snapshot()
    assert rewound["epoch"] == 1
    assert rewound["sequence"] == 3
    assert rewound["sim_time_ns"] == 0
    assert rewound["epoch_transition"] == {
        "sequence": 3,
        "epoch": 1,
        "reason": "backward_sample",
        "previous_sim_time_ns": 11_000_000_000,
        "observed_sim_time_ns": 0,
    }
    monitor.receive(12, 0, received_ns=350)
    assert monitor.snapshot()["epoch_transition"] == rewound["epoch_transition"]
    assert first["boot_id"] == "boot-test"
    monitor.receive(-1, 0, received_ns=400)
    invalid = monitor.snapshot()
    assert invalid["epoch"] == 2
    assert invalid["valid"] is False
    assert invalid["sim_time_ns"] is None
    assert invalid["epoch_transition"] == {
        "sequence": 5,
        "epoch": 2,
        "reason": "invalid_timestamp",
        "previous_sim_time_ns": 12_000_000_000,
        "observed_sim_time_ns": None,
    }
    monitor.receive(-1, 0, received_ns=500)
    assert monitor.snapshot()["epoch"] == 2
    monitor.receive(1, 0, received_ns=600)
    recovered = monitor.snapshot()
    assert recovered["epoch"] == 2
    assert recovered["valid"] is True


def test_clock_status_parser_validates_persistent_epoch_transition():
    row = _row(
        sequence=4,
        epoch=1,
        epoch_transition={
            "sequence": 3,
            "epoch": 1,
            "reason": "backward_sample",
            "previous_sim_time_ns": 6_000_000_000,
            "observed_sim_time_ns": 5_000_000_000,
        },
    )
    parsed = _parse(row, previous_sequence=3, previous_epoch=0)
    assert parsed["epoch_transition"]["reason"] == "backward_sample"
    row["epoch_transition"]["observed_sim_time_ns"] = 7_000_000_000
    with pytest.raises(ValueError, match="backward transition timestamps"):
        _parse(row, previous_sequence=3, previous_epoch=0)


def test_stale_backlog_row_can_be_validated_without_becoming_fresh_status():
    old = monotonic_ns() - 500_000_000
    row = _row(sequence=2, received_monotonic_ns=old, emitted_monotonic_ns=old)
    with pytest.raises(ValueError, match="stale"):
        _parse(row, previous_sequence=1)
    parsed = _parse(row, previous_sequence=1, require_fresh=False)
    assert parsed["sequence"] == 2
    assert monotonic_ns() - parsed["received_monotonic_ns"] > 300_000_000
