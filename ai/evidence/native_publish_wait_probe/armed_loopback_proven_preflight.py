"""Preflight only. Match the armed observation from the historical run."""
import os
from pathlib import Path
import sys

BASE = Path(__file__).resolve().parent
HARNESS = BASE.parents[2] / "ai/scripts/verify_policy_navigation.py"
EXPECTED = ["--phase", "preflight", "--verify-zero-arm",
            "--zero-arm-observation-seconds", "1.0", "--output"]
if len(sys.argv) != 8 or sys.argv[1:-1] != EXPECTED:
    raise SystemExit("requires the isolated one-second zero-arm preflight")
library = BASE / "libnative_wait_probe.so"
if not library.is_file() or "LD_PRELOAD" in os.environ:
    raise SystemExit("probe missing or unrelated preload active")
source = HARNESS.read_text(encoding="utf-8")
transport = os.environ.get("APLUS_REPLAY_TRANSPORT", "DEFAULT")
profile = BASE / "supervisor_loopback_udp.xml"
if transport != "UDPv4" or not profile.is_file():
    raise SystemExit("requires the verified loopback UDP profile")
changes = {
    'directory / "supervisor.log", sys.executable,': (
        'directory / "supervisor.log", "/usr/bin/env", '
        f'{("LD_PRELOAD=" + str(library))!r}, "APLUS_NATIVE_WAIT_TRACE=1", '
        '"ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT", '
        f'{("FASTRTPS_DEFAULT_PROFILES_FILE=" + str(profile))!r}, sys.executable,'  
    ),
    'directory / "approved_policy_fixture.json"': 'directory / "diagnostic_fixture_identity.json"',
    '                requested = monotonic()\n                reply = arm_probe.call_async': (
        '                assert not any(row[4] in {"expired", "simulator_stalled", '
        '"invalid_command", "paused", "qualification_boundary"}\n'
        '                               for row in ground_truth(status_log)), (\n'
        '                    "downstream fault before diagnostic arm"\n'
        '                )\n'
        '                requested = monotonic()\n'
        '                reply = arm_probe.call_async'
    ),
}
changes['        owner_at_gate = endpoint_snapshot()'] =     """        owner_at_gate = endpoint_snapshot()
        proc = Path(f"/proc/{supervisor.pid}")
        maps = (proc / "maps").read_text().splitlines()
        transport = os.environ["APLUS_REPLAY_TRANSPORT"]
        shm_maps = [line for line in maps if "/dev/shm/" in line and (
            "fastrtps_" in line or "fastdds_" in line
        )]
        sockets = {link.readlink().name.removeprefix("socket:[").removesuffix("]")
                   for link in (proc / "fd").iterdir() if link.readlink().name.startswith("socket:[")}
        udp_rows = [line.split() for line in (proc / "net/udp").read_text().splitlines()[1:]]
        supervisor_udp = [row[1] for row in udp_rows if row[9] in sockets]
        (directory / "supervisor_transport.json").write_text(json.dumps({
            "supervisor_pid": supervisor.pid,
            "transport": transport,
            "supervisor_udp_ipv4_local_endpoints": supervisor_udp,
            "supervisor_shm_mappings": shm_maps,
            "fast_dds": [line for line in maps if "libfastrtps.so" in line],
        }, indent=2))
        if transport == "UDPv4":
            assert not shm_maps, "supervisor still has Fast DDS shared-memory mappings"
            dds_udp = [endpoint for endpoint in supervisor_udp if endpoint not in {
                "00000000:284D", "00000000:284E"
            }]
            assert dds_udp and all(endpoint.startswith("0100007F:")
                                   for endpoint in dds_udp), (
                "supervisor DDS UDP is not limited to loopback"
            )
"""
for anchor, replacement in changes.items():
    if source.count(anchor) != 1:
        raise SystemExit(f"harness insertion point changed: {anchor}")
    source = source.replace(anchor, replacement)
sys.path.insert(0, str(HARNESS.parent))
__file__ = str(HARNESS)
exec(compile(source, str(HARNESS), "exec"))
