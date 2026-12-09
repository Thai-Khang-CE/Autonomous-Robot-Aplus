"""Persist diagnostic receipts outside the Gazebo harness heartbeat thread."""
from copy import deepcopy
from pathlib import Path
from queue import SimpleQueue
from threading import Thread

from .control_handoff_trace import measure_handoff
from .independent_abort import write_json_atomic


class EvidenceReceiptWriter:
    """One writer for a bounded set of receipts; errors fail final acceptance.

    Control files, arm tokens, heartbeats and stop triggers must not use this
    writer. It is for diagnostic duplicates whose native event traces are also
    recorded independently. Completed receipts are durable atomic replacements.
    """

    def __init__(self):
        self._queue = SimpleQueue()
        self._paths = set()
        self._is_closed = False
        self._errors = []
        self.timings = []
        self._thread = Thread(target=self._run, name="evidence-receipt-writer", daemon=True)
        self._thread.start()

    def submit(self, path: Path, value: dict) -> None:
        if self._is_closed:
            raise RuntimeError("receipt writer is closed")
        if path in self._paths:
            raise FileExistsError(f"duplicate diagnostic receipt: {path}")
        payload = deepcopy(value)
        self._paths.add(path)
        self._queue.put((path, payload))

    def _run(self):
        while True:
            item = self._queue.get()
            if item is None:
                return
            path, value = item
            try:
                if path.exists():
                    raise FileExistsError(f"refusing to replace diagnostic receipt: {path}")
                measure_handoff(self.timings, path.name, write_json_atomic, path, value)
            except Exception as exc:
                self._errors.append((str(path), repr(exc)))

    def close(self, timeout_s: float = 2.0) -> None:
        if not self._is_closed:
            self._is_closed = True
            self._queue.put(None)
        self._thread.join(timeout=timeout_s)
        if self._thread.is_alive():
            raise TimeoutError("diagnostic receipt writer did not finish within deadline")
        if self._errors:
            raise RuntimeError(f"diagnostic receipt export failed: {self._errors!r}")
