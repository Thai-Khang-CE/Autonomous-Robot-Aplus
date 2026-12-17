"""Verify the actual loader-selected Nav2 lifecycle compatibility library."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys

class Nav2RuntimeError(ValueError):
    """Missing or unverified runtime dependency; launch must remain inhibited."""

def verify_nav2_lifecycle_runtime(expected_sha256: str, *, timeout_s: float = 10.0) -> dict:
    """Probe in an isolated child before Nav2/robot startup.

    CDLL resolves the bare SONAME using the inherited dynamic-loader search path.
    Read the actual process mappings, rather than treating ament package discovery
    as proof of what the loader selected. The probe creates no ROS node.
    """
    if (len(expected_sha256) != 64
            or any(c not in "0123456789abcdef" for c in expected_sha256)):
        raise Nav2RuntimeError("invalid pinned Nav2 lifecycle SHA-256")
    probe = """
import ctypes, json, os
from pathlib import Path
from ament_index_python.packages import get_package_prefix
prefix = get_package_prefix("nav2_lifecycle_manager")
library = ctypes.CDLL("libnav2_lifecycle_manager_core.so")
paths = sorted(set(line.split(None, 5)[-1].strip()
    for line in Path("/proc/self/maps").read_text().splitlines()
    if "libnav2_lifecycle_manager_core.so" in line))
print(json.dumps(dict(prefix=prefix, mappings=paths)), flush=True)
os._exit(0)
"""
    try:
        process = subprocess.run([sys.executable, "-c", probe], capture_output=True,
                                 text=True, timeout=timeout_s, check=False)
        if process.returncode != 0:
            raise Nav2RuntimeError(
                f"Nav2 lifecycle loader probe failed ({process.returncode}): {process.stderr[-1000:]}")
        data = json.loads(process.stdout)
        mappings = data["mappings"]
        if len(mappings) != 1:
            raise Nav2RuntimeError("Nav2 lifecycle loader did not map exactly one library")
        mapped = Path(mappings[0]).resolve(strict=True)
        expected = (Path(data["prefix"]) / "lib/libnav2_lifecycle_manager_core.so").resolve(strict=True)
        if mapped != expected:
            raise Nav2RuntimeError("ament prefix and actual Nav2 lifecycle mapping disagree")
        actual = hashlib.sha256(mapped.read_bytes()).hexdigest()
        if actual != expected_sha256:
            raise Nav2RuntimeError(
                f"unqualified Nav2 lifecycle library: {mapped}; SHA-256 {actual}; "
                "source the verified lifecycle overlay before launch")
    except (OSError, subprocess.TimeoutExpired, KeyError, TypeError, json.JSONDecodeError) as exc:
        raise Nav2RuntimeError(f"cannot verify Nav2 lifecycle runtime: {exc}") from exc
    return {"result": "PASS", "package_prefix": data["prefix"], "mapped_library": str(mapped),
            "sha256": actual, "verification": "isolated_child_actual_loader_mapping"}

def verify_navigation_runtime_dependencies(requirements_path: Path) -> dict:
    """Use the qualification receipt pinned by the Stage C runtime requirements."""
    import yaml
    try:
        requirements = yaml.safe_load(requirements_path.read_text(encoding="utf-8"))
        expected = requirements["lifecycle_library_sha256"]
        receipt = requirements["qualification_evidence"]
        if not isinstance(expected, str) or not isinstance(receipt, str) or not receipt:
            raise ValueError("missing hash or evidence reference")
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        raise Nav2RuntimeError(f"invalid Nav2 runtime requirements: {exc}") from exc
    result = verify_nav2_lifecycle_runtime(expected)
    result["qualification_evidence"] = receipt
    return result


# Legacy public alias retained for recorded verification scripts.
verify_stage_c_nav2_runtime = verify_navigation_runtime_dependencies
