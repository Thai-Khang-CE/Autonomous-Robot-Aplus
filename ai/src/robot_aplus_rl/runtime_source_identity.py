"""Capture a content-addressed identity of the navigation runtime source tree."""

from __future__ import annotations

import hashlib
import json
import subprocess
import time
from pathlib import Path
from typing import Any


SOURCE_PATHS = (".gitattributes", "ai/configs", "ai/src", "ai/scripts", "src")


def _git(root: Path, *args: str) -> bytes:
    completed = subprocess.run(
        ["git", *args], cwd=root, check=True, stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    return completed.stdout


def _sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def capture_runtime_source_identity(workspace_root: Path | None = None) -> dict[str, Any]:
    """Hash runtime-relevant tracked and untracked files before Gazebo launch.

    Evidence output directories are deliberately outside SOURCE_PATHS, so adding
    a run's own logs cannot change the captured source identity.
    """
    root = (workspace_root or Path.cwd()).resolve()
    if not (root / ".git").exists() and not (root / ".git").is_file():
        raise RuntimeError(f"not a Git worktree: {root}")
    git_head = _git(root, "rev-parse", "HEAD").decode().strip()
    status = _git(root, "status", "--porcelain=v1", "--untracked-files=all", "--", *SOURCE_PATHS)
    diff = _git(root, "diff", "--binary", "HEAD", "--", *SOURCE_PATHS)
    raw_paths = _git(root, "ls-files", "--cached", "--others", "--exclude-standard", "-z", "--", *SOURCE_PATHS)
    paths = sorted({item.decode() for item in raw_paths.split(b"\0") if item})
    files: list[dict[str, str]] = []
    excluded_parts = {"__pycache__", ".pytest_cache", "build", "install", "log"}
    excluded_suffixes = {".pyc", ".pyo"}
    for name in paths:
        entry = root / name
        target = entry.resolve()
        if not target.is_relative_to(root) or not target.is_file():
            continue
        if (excluded_parts.intersection(entry.relative_to(root).parts)
                or excluded_parts.intersection(target.relative_to(root).parts)
                or entry.suffix in excluded_suffixes or target.suffix in excluded_suffixes):
            continue
        row = {"path": name, "sha256": _sha256_file(target)}
        if entry.is_symlink():
            row["resolved_target"] = target.relative_to(root).as_posix()
        files.append(row)
    if not files:
        raise RuntimeError("Stage C source identity contains no runtime source files")
    canonical = json.dumps(files, sort_keys=True, separators=(",", ":")).encode()
    snapshot = hashlib.sha256(b"stage-c-source-v1\0" + git_head.encode() + b"\0" + canonical).hexdigest()
    patch = hashlib.sha256(b"stage-c-dirty-source-patch-v1\0" + diff + b"\0" + canonical).hexdigest()
    boot_path = Path("/proc/sys/kernel/random/boot_id")
    if not boot_path.is_file():
        raise RuntimeError("Linux boot ID is unavailable for Stage C source identity")
    return {
        "clock": "CLOCK_MONOTONIC",
        "boot_id": boot_path.read_text(encoding="ascii").strip(),
        "captured_monotonic_ns": time.monotonic_ns(),
        "capture_phase": "before_simulator_launch",
        "git_head": git_head,
        "source_paths": list(SOURCE_PATHS),
        "source_file_count": len(files),
        "source_files": files,
        "working_tree_source_sha256": snapshot,
        "dirty_patch_sha256": patch,
        "source_tree_dirty": bool(status.strip()),
        "source_status_sha256": hashlib.sha256(status).hexdigest(),
        "tracked_patch_sha256": hashlib.sha256(diff).hexdigest(),
    }


# Legacy public alias retained for recorded verification scripts.
capture_stage_c_source_identity = capture_runtime_source_identity
