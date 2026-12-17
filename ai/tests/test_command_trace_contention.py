from queue import Full
from threading import Event, Thread
import pytest
from robot_aplus_rl import command_trace


def configure(monkeypatch, capacity=8192):
    queue = command_trace._TraceQueue(capacity)
    monkeypatch.setattr(command_trace, "_PATH", "/unused/test-trace")
    monkeypatch.setattr(command_trace, "_QUEUE", queue)
    monkeypatch.setattr(command_trace, "_DROPPED", 0)
    return queue


def test_producer_preserves_records_while_consumer_processing_is_blocked(monkeypatch):
    queue = configure(monkeypatch, 128)
    consumed = Event()
    release = Event()
    queue.put_nowait({"event": "first"})
    def consumer():
        queue.get()
        consumed.set()
        release.wait(timeout=2)
    thread = Thread(target=consumer)
    thread.start()
    try:
        assert consumed.wait(timeout=1)
        for sequence in range(100):
            command_trace.trace_event("sample", sequence=sequence)
        assert not release.is_set()
        assert command_trace._DROPPED == 0
        assert [queue.get()["sequence"] for _ in range(100)] == list(range(100))
    finally:
        release.set()
        thread.join(timeout=2)
    assert not thread.is_alive()


def test_full_queue_counts_drop_and_preserves_old_record(monkeypatch):
    queue = configure(monkeypatch, 1)
    command_trace.trace_event("existing")
    command_trace.trace_event("overflow")
    assert command_trace._DROPPED == 1
    assert queue.get()["event"] == "existing"
    command_trace.trace_event("after_consume")
    assert queue.get()["event"] == "after_consume"


def test_shutdown_marker_does_not_evict_records_from_full_queue():
    queue = command_trace._TraceQueue(1)
    queue.put_nowait({"sequence": 1})
    with pytest.raises(Full):
        queue.put_nowait({"sequence": 2})
    queue.close()
    assert queue.get() == {"sequence": 1}
    assert queue.get() is None


def test_concurrent_producers_keep_each_record_once(monkeypatch):
    queue = configure(monkeypatch)
    def produce(producer):
        for sequence in range(1000):
            command_trace.trace_event("sample", producer=producer, sequence=sequence)
    threads = [Thread(target=produce, args=(producer,)) for producer in range(4)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join(timeout=2)
        assert not thread.is_alive()
    records = [queue.get() for _ in range(4000)]
    assert command_trace._DROPPED == 0
    assert {(r["producer"], r["sequence"]) for r in records} == {
        (producer, sequence) for producer in range(4) for sequence in range(1000)
    }
    for producer in range(4):
        assert [r["sequence"] for r in records if r["producer"] == producer] == list(range(1000))


def test_trace_identifies_emitter_separately_from_source_status_payload(monkeypatch):
    import os
    queue = configure(monkeypatch)
    command_trace.trace_event("downstream_status", pid=99999, boot_id="remote",
                              emitter_pid=-1, emitter_boot_id="forged")
    record = queue.get()
    assert record["pid"] == 99999 and record["boot_id"] == "remote"
    assert record["emitter_pid"] == os.getpid()
    assert record["emitter_boot_id"] == command_trace._BOOT
    assert record["clock"] == "CLOCK_MONOTONIC"



def test_minimal_trace_retains_terminal_drain_clock_evidence(monkeypatch):
    queue = configure(monkeypatch)
    monkeypatch.setenv("ROBOT_APLUS_TRACE_MODE", "minimal")
    command_trace.trace_event("timer_start", sequence=1)
    command_trace.trace_event("downstream_status")
    command_trace.trace_event("timer_end", sequence=1, sim_time=4.0)
    queue.close()
    assert queue.get()["sim_time"] == 4.0
    assert queue.get() is None

def test_trace_visibility_barrier_is_fifo_and_names_covered_worker_tick(monkeypatch):
    queue = configure(monkeypatch)
    class RunningWriter:
        @staticmethod
        def is_alive():
            return True
    monkeypatch.setattr(command_trace, "_WRITER", RunningWriter())
    command_trace.trace_event(
        "policy_candidate", tick_started_monotonic_ns=12_000_000_000
    )

    barrier_id = command_trace.trace_visibility_barrier(
        through_tick_started_monotonic_ns=12_000_000_000
    )

    assert isinstance(barrier_id, str) and barrier_id
    assert queue.get()["event"] == "policy_candidate"
    marker = queue.get()
    assert marker["event"] == "trace_visibility_barrier"
    assert marker["barrier_id"] == barrier_id
    assert marker["through_tick_started_monotonic_ns"] == 12_000_000_000


def test_trace_visibility_barrier_fails_closed_when_queue_is_full(monkeypatch):
    queue = configure(monkeypatch, capacity=1)
    class RunningWriter:
        @staticmethod
        def is_alive():
            return True
    monkeypatch.setattr(command_trace, "_WRITER", RunningWriter())
    command_trace.trace_event("queued")

    assert command_trace.trace_visibility_barrier(
        through_tick_started_monotonic_ns=12_000_000_000
    ) is None
    assert command_trace._DROPPED == 1
    assert queue.get()["event"] == "queued"
