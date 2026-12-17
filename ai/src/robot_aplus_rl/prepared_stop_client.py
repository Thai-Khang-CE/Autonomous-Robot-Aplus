"""Single-use prepared native stop RPC; no command publisher or arm operation."""
from __future__ import annotations
import json
from pathlib import Path
import re
import subprocess
import time
from .command_owner_identity import is_current_process, process_identity

STOP_REQUEST_TIMEOUT_MS = 1500


def read_stop_events(path: Path) -> list[dict]:
    if not path.exists():
        return []
    data = path.read_text(encoding="utf-8")
    if len(data) > 65536:
        raise RuntimeError("prepared stop trace exceeds its bounded event budget")
    # Only a final incomplete line may still be in progress.
    lines = data.splitlines(keepends=True)
    rows = []
    for index, line in enumerate(lines):
        if not line.endswith("\n") and index == len(lines) - 1:
            break
        try:
            row = json.loads(line)
        except json.JSONDecodeError as exc:
            raise RuntimeError("malformed complete prepared stop event") from exc
        if not isinstance(row, dict) or type(row.get("sequence")) is not int:
            raise RuntimeError("invalid prepared stop event")
        if row["sequence"] != len(rows) + 1:
            raise RuntimeError("prepared stop event sequence is incomplete")
        rows.append(row)
    return rows


def validate_stop_evidence(
    rows: list[dict], *, pid: int, boot_id: str, service: str,
    started_ns: int, observed_ns: int, event_id: str | None = None,
    sent_ns: int | None = None, returncode: int | None = None,
) -> dict:
    expected = ["stop_client_start", "stop_probe_result", "stop_client_ready"]
    if event_id is not None:
        expected += ["stop_request_start", "stop_request_result"]
    if [row.get("event") for row in rows] != expected:
        raise RuntimeError("incomplete or unexpected prepared stop event lifecycle")
    previous = started_ns
    for sequence, row in enumerate(rows, 1):
        timestamp = row.get("monotonic_ns")
        if not all((
            type(row.get("sequence")) is int and row["sequence"] == sequence,
            row.get("clock") == "CLOCK_MONOTONIC",
            row.get("boot_id") == boot_id, row.get("pid") == pid,
            type(row.get("tid")) is int and row["tid"] == pid,
            row.get("service") == service,
            type(row.get("timeout_ms")) is int and row["timeout_ms"] == STOP_REQUEST_TIMEOUT_MS,
            type(timestamp) is int,
        )):
            raise RuntimeError("prepared stop identity or clock mismatch")
        if not previous <= timestamp <= observed_ns:
            raise RuntimeError("prepared stop timestamp boundary mismatch")
        previous = timestamp
    probe = rows[1]
    if not all((
        rows[0].get("single_use") is True,
        probe.get("request_data") == "", probe.get("request_executed") is True,
        probe.get("service_success") is True, probe.get("response_data") == "invalid_stop_event",
        probe.get("ready") is True, probe.get("retry_count") == 0,
        rows[2].get("read_only_probe") is True,
        type(probe.get("started_ns")) is int, type(probe.get("completed_ns")) is int,
    )):
        raise RuntimeError("prepared stop read-only probe rejected")
    if not rows[0]["monotonic_ns"] <= probe["started_ns"] <= probe["completed_ns"] <= probe["monotonic_ns"]:
        raise RuntimeError("prepared stop probe clock boundary mismatch")
    if event_id is None:
        return rows[2]
    request, result = rows[3:]
    if not all((
        returncode == 0, type(sent_ns) is int,
        request.get("event_id") == event_id, result.get("event_id") == event_id,
        result.get("response_data") == event_id,
        result.get("request_executed") is True, result.get("service_success") is True,
        result.get("accepted") is True,
        request.get("retry_count") == 0, result.get("retry_count") == 0,
        type(result.get("started_ns")) is int, type(result.get("completed_ns")) is int,
        type(result.get("latency_ns")) is int,
    )):
        raise RuntimeError("prepared stop matching response rejected")
    if not (
        sent_ns <= result["started_ns"] == request["monotonic_ns"]
        <= result["completed_ns"] == result["monotonic_ns"] <= observed_ns
        and result["latency_ns"] == result["completed_ns"] - result["started_ns"]
    ):
        raise RuntimeError("prepared stop request clock boundary mismatch")
    return result


class PreparedStopClient:
    """Prepare before arm; explicit send is single use and never retried."""

    def __init__(self, executable: Path, service: str, output: Path, env: dict[str, str]):
        self.service = service
        self.boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.trace_path = output / "gazebo_stop_client.jsonl"
        log_path = output / "gazebo_stop_client.log"
        if not executable.is_file() or self.trace_path.exists() or log_path.exists():
            raise RuntimeError("prepared stop executable missing or evidence already exists")
        self.log = log_path.open("x", encoding="utf-8")
        self.sent_ns: int | None = None
        self.event_id: str | None = None
        self.started_ns = time.monotonic_ns()
        try:
            self.process = subprocess.Popen(
                [str(executable), service, str(self.trace_path)], env=env,
                stdin=subprocess.PIPE, text=True, stdout=self.log,
                stderr=subprocess.STDOUT, start_new_session=True,
            )
            self.identity = process_identity(self.process.pid)
        except BaseException:
            if hasattr(self, "process"):
                if self.process.stdin is not None:
                    self.process.stdin.close()
                if self.process.poll() is None:
                    self.process.terminate()
                    try:
                        self.process.wait(timeout=2.0)
                    except subprocess.TimeoutExpired:
                        self.process.kill()
                        self.process.wait(timeout=2.0)
            self.log.close()
            raise

    def ready(self) -> bool:
        if self.process.poll() is not None or not is_current_process(self.process.pid, self.identity):
            raise RuntimeError("prepared stop client exited or changed identity before request")
        rows = read_stop_events(self.trace_path)
        if not any(row.get("event") == "stop_client_ready" for row in rows):
            return False
        validate_stop_evidence(
            rows, pid=self.process.pid, boot_id=self.boot_id, service=self.service,
            started_ns=self.started_ns, observed_ns=time.monotonic_ns(),
        )
        return True

    def send(self, event_id: str) -> None:
        if self.sent_ns is not None:
            raise RuntimeError("prepared stop request is single-use; retry rejected")
        if not isinstance(event_id, str) or re.fullmatch(r"[A-Za-z0-9_-]{1,64}", event_id) is None:
            raise ValueError("invalid correlated stop event ID")
        if not self.ready():
            raise RuntimeError("prepared stop path is not ready")
        # Mark used before writing, including a broken-pipe failure.
        self.sent_ns = time.monotonic_ns()
        self.event_id = event_id
        self.process.stdin.write(event_id + "\n")
        self.process.stdin.flush()
        self.process.stdin.close()

    def result(self) -> dict:
        returncode = self.process.poll()
        if returncode is None or self.sent_ns is None:
            raise RuntimeError("prepared stop result is not complete")
        return validate_stop_evidence(
            read_stop_events(self.trace_path), pid=self.process.pid,
            boot_id=self.boot_id, service=self.service, started_ns=self.started_ns,
            observed_ns=time.monotonic_ns(), event_id=self.event_id,
            sent_ns=self.sent_ns, returncode=returncode,
        )

    def close_pipe_and_log(self) -> None:
        if self.process.stdin is not None and not self.process.stdin.closed:
            self.process.stdin.close()
        self.log.close()
