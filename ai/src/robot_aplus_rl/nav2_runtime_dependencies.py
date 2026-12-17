"""Verify the loader-selected Nav2 and AMCL runtime dependencies."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import subprocess
import sys


class Nav2RuntimeError(ValueError):
    """Missing or unverified runtime dependency; launch must remain inhibited."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def verify_nav2_lifecycle_runtime(expected_sha256: str, *, timeout_s: float = 10.0) -> dict:
    """Probe in an isolated child and inspect the actual mapped lifecycle library."""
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
        actual = _sha256(mapped)
        if actual != expected_sha256:
            raise Nav2RuntimeError(
                f"unqualified Nav2 lifecycle library: {mapped}; SHA-256 {actual}; "
                "source the verified lifecycle overlay before launch")
    except (OSError, subprocess.TimeoutExpired, KeyError, TypeError, json.JSONDecodeError) as exc:
        raise Nav2RuntimeError(f"cannot verify Nav2 lifecycle runtime: {exc}") from exc
    return {"result": "PASS", "package_prefix": data["prefix"], "mapped_library": str(mapped),
            "sha256": actual, "verification": "isolated_child_actual_loader_mapping"}


def _workspace_root(requirements_path: Path) -> Path:
    path = requirements_path.resolve()
    if (len(path.parents) < 4 or path.parents[2].name != "ai"
            or path.parents[1].name != "configs"):
        raise Nav2RuntimeError("runtime requirements are outside the expected workspace config tree")
    return path.parents[3]


def verify_amcl_overlay_manifest(requirements_path: Path) -> dict:
    """Verify the pinned AMCL source patch, build manifest, and library bytes."""
    import yaml

    try:
        root = _workspace_root(requirements_path)
        requirements = yaml.safe_load(requirements_path.read_text(encoding="utf-8"))
        expected = requirements["amcl_overlay"]
        if not isinstance(expected, dict):
            raise ValueError("amcl_overlay is not a mapping")
        manifest_ref = expected["manifest_path"]
        manifest_sha = expected["manifest_sha256"]
        patch_ref = expected["patch_path"]
        patch_sha = expected["patch_sha256"]
        source_tag = expected["source_tag"]
        source_commit = expected["source_commit"]
        library_sha = expected["library_sha256"]
        for value, label in ((manifest_sha, "manifest"), (patch_sha, "patch"),
                             (library_sha, "library")):
            if (not isinstance(value, str) or len(value) != 64
                    or any(char not in "0123456789abcdef" for char in value)):
                raise ValueError(f"invalid {label} SHA-256")
        if any(not isinstance(value, str) or not value or Path(value).is_absolute()
               or ".." in Path(value).parts for value in (manifest_ref, patch_ref)):
            raise ValueError("manifest and patch paths must be workspace-relative")
        manifest_path = (root / manifest_ref).resolve(strict=True)
        patch_path = (root / patch_ref).resolve(strict=True)
        if not manifest_path.is_relative_to(root) or not patch_path.is_relative_to(root):
            raise ValueError("manifest or patch path escapes the workspace")
        if _sha256(manifest_path) != manifest_sha:
            raise ValueError("AMCL overlay manifest hash differs from the pin")
        if _sha256(patch_path) != patch_sha:
            raise ValueError("AMCL scan-order patch hash differs from the pin")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        if (manifest.get("source_repository") != expected.get("source_repository")
                or manifest.get("source_tag") != source_tag
                or manifest.get("source_commit") != source_commit
                or manifest.get("patch_sha256") != patch_sha
                or manifest.get("amcl_library_sha256") != library_sha):
            raise ValueError("AMCL overlay manifest identity differs from the frozen requirements")
        library_path = Path(manifest["amcl_library"]).resolve(strict=True)
        if (library_path.name != "libamcl_core.so"
                or _sha256(library_path) != library_sha
                or library_path.stat().st_size != manifest.get("amcl_library_bytes")):
            raise ValueError("built AMCL library bytes differ from the overlay manifest")
    except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError, yaml.YAMLError) as exc:
        raise Nav2RuntimeError(f"invalid or stale AMCL overlay requirements: {exc}") from exc
    return {
        "source_repository": expected["source_repository"],
        "source_tag": source_tag,
        "source_commit": source_commit,
        "patch_path": str(patch_path),
        "patch_sha256": patch_sha,
        "manifest_path": str(manifest_path),
        "manifest_sha256": manifest_sha,
        "library_path": str(library_path),
        "library_sha256": library_sha,
        "library_bytes": library_path.stat().st_size,
    }


def _proc_process_group(stat_text: str) -> int:
    end = stat_text.rfind(")")
    if end < 0:
        raise ValueError("malformed /proc process stat")
    fields = stat_text[end + 1:].split()
    if len(fields) < 3:
        raise ValueError("short /proc process stat")
    return int(fields[2])


def _process_group_library_mappings(proc_root: Path, process_group_id: int) -> dict[int, set[str]]:
    found: dict[int, set[str]] = {}
    try:
        process_dirs = list(proc_root.iterdir())
    except OSError as exc:
        raise Nav2RuntimeError(f"cannot enumerate runtime processes: {exc}") from exc
    for process_dir in process_dirs:
        if not process_dir.name.isdigit():
            continue
        try:
            if _proc_process_group((process_dir / "stat").read_text()) != process_group_id:
                continue
            rows = (process_dir / "maps").read_text().splitlines()
        except (OSError, ValueError):
            continue
        for row in rows:
            fields = row.split(None, 5)
            if len(fields) != 6 or "libamcl_core.so" not in fields[5]:
                continue
            name = fields[5].removesuffix(" (deleted)")
            found.setdefault(int(process_dir.name), set()).add(name)
    return found


def verify_amcl_process_mapping(process_group_leader_pid: int, overlay: dict,
                                *, proc_root: Path = Path("/proc")) -> dict:
    """Prove that exactly one AMCL library instance in the launch group is pinned."""
    try:
        process_group_id = _proc_process_group(
            (proc_root / str(process_group_leader_pid) / "stat").read_text()
        )
        mappings = _process_group_library_mappings(proc_root, process_group_id)
        if len(mappings) != 1:
            raise Nav2RuntimeError(
                f"expected one AMCL process in launch group, observed {len(mappings)}")
        pid, paths = next(iter(mappings.items()))
        if len(paths) != 1:
            raise Nav2RuntimeError("AMCL process maps more than one libamcl_core.so path")
        mapped = Path(next(iter(paths))).resolve(strict=True)
        expected = Path(overlay["library_path"]).resolve(strict=True)
        if mapped != expected:
            raise Nav2RuntimeError("AMCL process loaded a library outside the pinned overlay")
        actual = _sha256(mapped)
        if actual != overlay["library_sha256"]:
            raise Nav2RuntimeError("loaded AMCL library SHA-256 differs from the frozen pin")
    except (OSError, KeyError, TypeError, ValueError) as exc:
        if isinstance(exc, Nav2RuntimeError):
            raise
        raise Nav2RuntimeError(f"cannot verify loaded AMCL process mapping: {exc}") from exc
    return {"result": "PASS", "pid": pid, "process_group_id": process_group_id,
            "mapped_library": str(mapped), "sha256": actual,
            "verification": "live_process_group_proc_maps"}


def verify_navigation_runtime_dependencies(requirements_path: Path) -> dict:
    """Verify lifecycle compatibility and pinned AMCL source/runtime identities."""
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
    if "amcl_overlay" in requirements:
        result["amcl_overlay"] = verify_amcl_overlay_manifest(requirements_path)
    return result


# Legacy public alias retained for recorded verification scripts.
verify_stage_c_nav2_runtime = verify_navigation_runtime_dependencies
