"""Read-only endpoint identity evidence for isolated simulation verification."""
import ctypes
import os
from pathlib import Path


def publisher_gid(publisher) -> str:
    class Gid(ctypes.Structure):
        _fields_ = [("implementation_identifier", ctypes.c_void_p),
                    ("data", ctypes.c_uint8 * 24)]
    rcl = ctypes.CDLL("librcl.so")
    rmw = ctypes.CDLL("librmw_implementation.so")
    rcl.rcl_publisher_get_rmw_handle.argtypes = [ctypes.c_void_p]
    rcl.rcl_publisher_get_rmw_handle.restype = ctypes.c_void_p
    rmw.rmw_get_gid_for_publisher.argtypes = [ctypes.c_void_p, ctypes.POINTER(Gid)]
    rmw.rmw_get_gid_for_publisher.restype = ctypes.c_int
    result = Gid()
    with publisher.handle:
        handle = rcl.rcl_publisher_get_rmw_handle(publisher.handle.pointer)
        if not handle or rmw.rmw_get_gid_for_publisher(handle, ctypes.byref(result)) != 0:
            raise RuntimeError("cannot read publisher endpoint GID")
    raw = bytes(result.data)
    implementation = ctypes.string_at(result.implementation_identifier).decode()
    if "fastrtps" not in implementation or any(raw[16:]):
        raise RuntimeError("unsupported RMW GID representation")
    return raw[:16].hex()


def process_identity(pid: int) -> dict:
    proc = Path("/proc") / str(pid)
    return {
        "pid": pid,
        "start_ticks": proc.joinpath("stat").read_text().rsplit(")", 1)[1].split()[19],
        "boot": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
    }


def is_authorized_endpoint(
    endpoints: list, gid: str, expected_type: str = "geometry_msgs/msg/Twist"
) -> bool:
    return len(endpoints) == 1 and all((
        endpoints[0]["node"] == "command_safety_supervisor",
        endpoints[0]["namespace"] == "/",
        endpoints[0]["type"] == expected_type,
        endpoints[0]["gid"] == gid,
        len(gid) == 32 and gid != "00" * 16,
    ))


def is_authorized_policy_endpoint(endpoints: list, gid: str) -> bool:
    return len(endpoints) == 1 and all((
        endpoints[0]["node"] == "policy_worker",
        endpoints[0]["type"] == "geometry_msgs/msg/TwistStamped",
        endpoints[0]["gid"] == gid,
        len(gid) == 32 and gid != "00" * 16,
    ))


def is_current_process(pid: int, expected: dict) -> bool:
    try:
        actual = process_identity(pid)
    except (OSError, ValueError, IndexError):
        return False
    return all(expected.get(key) == value for key, value in actual.items())
