from queue import Queue
from threading import Event, Thread
from robot_aplus_rl import command_trace


def test_trace_producer_does_not_wait_for_writer_queue_lock(monkeypatch):
    queue = Queue(maxsize=2)
    monkeypatch.setattr(command_trace, "_PATH", "/unused/test-trace")
    monkeypatch.setattr(command_trace, "_QUEUE", queue)
    monkeypatch.setattr(command_trace, "_DROPPED", 0)
    completed = Event()
    def produce():
        command_trace.trace_event("injected_lock_contention")
        completed.set()
    with queue.mutex:
        producer = Thread(target=produce)
        producer.start()
        completed_while_locked = completed.wait(timeout=0.5)
    producer.join(timeout=2)
    assert completed_while_locked, "trace producer blocked on queue mutex"
    assert command_trace._DROPPED == 1
    assert queue.empty()


def test_trace_queue_full_is_counted_without_overwriting(monkeypatch):
    queue = Queue(maxsize=1)
    queue.put("existing")
    monkeypatch.setattr(command_trace, "_PATH", "/unused/test-trace")
    monkeypatch.setattr(command_trace, "_QUEUE", queue)
    monkeypatch.setattr(command_trace, "_DROPPED", 0)
    command_trace.trace_event("full")
    assert command_trace._DROPPED == 1
    assert queue.get_nowait() == "existing"


def test_trace_success_preserves_event(monkeypatch):
    queue = Queue(maxsize=1)
    monkeypatch.setattr(command_trace, "_PATH", "/unused/test-trace")
    monkeypatch.setattr(command_trace, "_QUEUE", queue)
    monkeypatch.setattr(command_trace, "_DROPPED", 0)
    command_trace.trace_event("sample", sequence=7)
    event = queue.get_nowait()
    assert event["event"] == "sample"
    assert event["sequence"] == 7
    assert command_trace._DROPPED == 0
