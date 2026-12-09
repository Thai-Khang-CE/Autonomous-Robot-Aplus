"""Opt-in, exact-PID ptrace authorization for bounded runtime diagnostics.

Disabled unless all three ROBOT_APLUS_DIAGNOSTIC_PTRACER_* variables are set.
Never changes the system ptrace policy and never authorizes PR_SET_PTRACER_ANY.
"""
import ctypes
import os
from pathlib import Path

PR_SET_PTRACER = 0x59616D61

_PID_ENV = "ROBOT_APLUS_DIAGNOSTIC_PTRACER_PID"
_START_ENV = "ROBOT_APLUS_DIAGNOSTIC_PTRACER_START_TICKS"
_BOOT_ENV = "ROBOT_APLUS_DIAGNOSTIC_PTRACER_BOOT_ID"


def _boot_id() -> str:
    return Path("/proc/sys/kernel/random/boot_id").read_text(encoding="ascii").strip()


def _start_ticks(pid: int) -> str:
    fields = Path(f"/proc/{pid}/stat").read_text(encoding="ascii").rsplit(")", 1)[1].split()
    if len(fields) <= 19:
        raise RuntimeError(f"cannot read process start time for PID {pid}")
    return fields[19]


def _uids(pid: int) -> tuple[int, ...]:
    for line in Path(f"/proc/{pid}/status").read_text(encoding="ascii").splitlines():
        if line.startswith("Uid:"):
            return tuple(int(value) for value in line.split()[1:])
    raise RuntimeError(f"cannot read UID identity for PID {pid}")


def _set_ptracer(pid: int) -> None:
    libc = ctypes.CDLL(None, use_errno=True)
    prctl = libc.prctl
    prctl.argtypes = (
        ctypes.c_int,
        ctypes.c_ulong,
        ctypes.c_ulong,
        ctypes.c_ulong,
        ctypes.c_ulong,
    )
    prctl.restype = ctypes.c_int
    result = prctl(PR_SET_PTRACER, pid, 0, 0, 0)
    if result != 0:
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error), "PR_SET_PTRACER")


def authorize_optional_ptracer(environ=None):
    """Authorize one validated same-user helper PID, or do nothing when disabled."""
    env = os.environ if environ is None else environ
    supplied = (_PID_ENV in env, _START_ENV in env, _BOOT_ENV in env)
    if not any(supplied):
        return None
    if not all(supplied):
        raise RuntimeError("exact ptracer diagnostics require PID, start ticks, and boot ID")

    try:
        pid = int(env[_PID_ENV], 10)
        expected_start_ticks = str(int(env[_START_ENV], 10))
    except (TypeError, ValueError) as exc:
        raise ValueError("invalid exact ptracer PID or process start time") from exc

    if pid <= 1 or pid == os.getpid():
        raise ValueError("exact ptracer PID must identify a separate live helper process")

    current_boot_id = _boot_id()
    if env[_BOOT_ENV] != current_boot_id:
        raise PermissionError("exact ptracer boot ID does not match this WSL boot")

    actual_start_ticks = _start_ticks(pid)
    if actual_start_ticks != expected_start_ticks:
        raise PermissionError("exact ptracer PID has a different process start time")

    helper_uids = _uids(pid)
    if not helper_uids or any(uid != os.getuid() for uid in helper_uids):
        raise PermissionError("exact ptracer must run under the supervisor's UID")

    _set_ptracer(pid)
    return {
        "ptracer_pid": pid,
        "ptracer_start_ticks": actual_start_ticks,
        "ptracer_boot_id": current_boot_id,
        "ptracer_uid": os.getuid(),
        "ptrace_scope_changed": False,
        "ptracer_any_used": False,
    }