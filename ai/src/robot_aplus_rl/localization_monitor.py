"""Owned read-only C++ localization monitor with fail-closed pipe validation."""
from collections import deque
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
from threading import Lock, Thread
from time import monotonic

from robot_aplus_rl.command_owner_identity import is_current_process, process_identity
from robot_aplus_rl.command_trace import trace_event


class LocalizationMonitorFault(RuntimeError):
    pass


class LocalizationInputMonitor:
    def __init__(self, executable: Path, *, extra_arguments: tuple[str,...]=()) -> None:
        if not executable.is_file():
            raise FileNotFoundError("build the read-only localization_input_monitor first")
        self._boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self._pending=deque()
        self._lock=Lock()
        self._error=None
        self._sequence=0
        self._is_stopping=False
        self._last_heartbeat=None
        self._seen_stopped=False
        self._stderr=None
        trace_path=os.environ.get("ROBOT_APLUS_TRACE_PATH")
        if trace_path:
            self._stderr=Path(trace_path+".localization_monitor.stderr").open("x",encoding="utf-8")
        self.process=subprocess.Popen(
            [str(executable),*extra_arguments],stdout=subprocess.PIPE,
            stderr=self._stderr or subprocess.DEVNULL,text=True,bufsize=1,
            env={**os.environ,"RCUTILS_LOGGING_USE_STDOUT":"0"},
        )
        self._identity=process_identity(self.process.pid)
        trace_event("localization_monitor_started",monitor_pid=self.process.pid,
                    monitor_identity=self._identity,
                    executable=str(executable),executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest())
        self._thread=Thread(target=self._read,name="localization-input-reader",daemon=True)
        self._thread.start()

    def _read(self) -> None:
        try:
            for line in self.process.stdout:
                value=json.loads(line)
                if (not isinstance(value,dict) or value.get("pid")!=self.process.pid
                        or value.get("boot_id")!=self._boot_id
                        or value.get("clock")!="CLOCK_MONOTONIC"
                        or type(value.get("sequence")) is not int
                        or value["sequence"]!=self._sequence+1
                        or type(value.get("monotonic_ns")) is not int
                        or value["monotonic_ns"]<=0
                        or value.get("event") not in {"monitor_ready","monitor_heartbeat",
                                                     "map_odom_transform","amcl_pose","monitor_stopped"}):
                    raise LocalizationMonitorFault("invalid localization monitor provenance or event sequence")
                self._sequence=value["sequence"]
                if value["event"]=="monitor_stopped":self._seen_stopped=True
                with self._lock:
                    if len(self._pending)>=128:
                        raise LocalizationMonitorFault("localization monitor consumer queue overflow")
                    self._pending.append(value)
                # Make the validated sample available before submitting diagnostics.
                # Preserve its original monotonic receipt time for freshness checks.
                trace_event("localization_input_record",source=value)
            if not self._is_stopping:
                raise LocalizationMonitorFault("localization monitor pipe closed unexpectedly")
        except (ValueError,TypeError,LocalizationMonitorFault) as error:
            with self._lock:self._error=str(error)

    def events(self) -> list[dict]:
        with self._lock:
            values=list(self._pending);self._pending.clear();error=self._error
        if (error or not self._thread.is_alive() or self.process.poll() is not None
                or not is_current_process(self.process.pid,self._identity)):
            raise LocalizationMonitorFault(error or "localization monitor process identity lost")
        now=monotonic()
        for value in values:
            stamp=value["monotonic_ns"]/1e9
            if not 0.0 <= now-stamp:
                raise LocalizationMonitorFault("localization monitor pipe delivered future data")
            # Preserve callback source time on every payload. Old startup records
            # cannot become fresh from pipe receipt; the observation contract
            # validates the selected estimate's actual source age independently.
            self._last_heartbeat=stamp
        if self._last_heartbeat is not None and not 0.0 <= now-self._last_heartbeat<=.300:
            raise LocalizationMonitorFault("localization monitor heartbeat stale")
        return values

    def close(self) -> None:
        self._is_stopping=True
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:self.process.wait(timeout=2.)
            except subprocess.TimeoutExpired:
                self.process.kill();self.process.wait(timeout=2.)
        self._thread.join(timeout=2.)
        if self._stderr is not None:self._stderr.close()
        trace_event("localization_monitor_closed",monitor_pid=self.process.pid,
                    returncode=self.process.returncode,sequence=self._sequence,
                    stopped_record=self._seen_stopped,reader_joined=not self._thread.is_alive(),error=self._error)
        if self._thread.is_alive() or self.process.returncode!=0 or not self._seen_stopped:
            raise LocalizationMonitorFault("localization monitor did not close with a complete stopped record")
