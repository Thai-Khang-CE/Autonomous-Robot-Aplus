"""Offline ingestion of completed attempts from raw and archived evidence."""
from contextlib import contextmanager
from collections.abc import Iterator
import fcntl
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from robot_aplus_rl.benchmark_archive_restore import restore
from robot_aplus_rl.benchmark_archive_verification import verify_attempt_archive
from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger, require_complete_plan_ledger
from robot_aplus_rl.navigation_benchmark_plan import load_benchmark_plan, sha256_file


def _verify_archive_receipt(
    archive_root: Path, plan_path: Path, entry_id: str, state: dict
) -> None:
    event = state.get("archive")
    if not event:
        return
    output_root = plan_path.resolve(strict=True).parent
    canonical_root = output_root / "attempt_archives"
    if archive_root.resolve(strict=True) != canonical_root:
        raise ValueError("ledger-backed archive must use the canonical plan-local archive root")
    payload = event.get("payload", {})
    expected_path = f"attempt_archives/{entry_id}.tar.xz"
    archive = canonical_root / f"{entry_id}.tar.xz"
    if (payload.get("archive_path") != expected_path or archive.is_symlink()
            or not archive.is_file() or not archive.resolve().is_relative_to(canonical_root.resolve())
            or archive.stat().st_size != payload.get("archive_bytes")
            or sha256_file(archive) != payload.get("archive_sha256")):
        raise ValueError(f"archive receipt identity or digest differs for {entry_id}")
    try:
        verify_attempt_archive(
            archive, payload["archive_member_sha256"], max_members=256,
            max_payload_bytes=256_000_000, max_decoded_bytes=258_000_000,
            exact_members=True,
        )
    except (OSError, ValueError, KeyError) as error:
        raise ValueError(f"archive receipt verification failed for {entry_id}: {error}") from error


@contextmanager
def archived_runs(workspace: Path, plan_path: Path, archive_root: Path, *,
                  ledger_backed_partial: bool = False) -> Iterator[Iterator[Path]]:
    """Use retained raw attempts or materialize one archive at a time under the runtime lock."""
    plan_path = plan_path.resolve(strict=True)
    archive_root = archive_root.resolve(strict=True)
    if not archive_root.is_dir():
        raise ValueError("archive root must be a directory")
    lock_path = workspace.resolve(strict=True) / "ai/evidence/.navigation-benchmark-runtime.lock"
    with lock_path.open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise ValueError("another benchmark executor owns this workspace runtime") from error
        plan = load_benchmark_plan(plan_path)
        ledger_path = plan_path.parent / "attempts.jsonl"
        original = ledger_path.read_bytes() if ledger_path.exists() else None
        ledger = read_attempt_ledger(ledger_path, plan["plan_sha256"])
        if not ledger_backed_partial:
            require_complete_plan_ledger(plan, ledger)
        if plan.get("adopted_prior_results"):
            raise ValueError("ingestion with an archive root requires current-plan results for every entry")
        attempts = plan_path.parent / "attempts"
        if attempts.resolve() != attempts or not attempts.is_dir():
            raise ValueError("ingestion with an archive root requires an existing canonical attempts directory")
        entry_ids = {entry["entry_id"] for entry in plan["entries"]}
        unexpected = sorted(path.name for path in attempts.iterdir() if path.name not in entry_ids)
        if unexpected:
            raise ValueError(f"unexpected raw attempt paths: {unexpected}")
        if archive_root.is_relative_to(attempts):
            raise ValueError("archive root cannot be inside the attempts directory")

        def generate() -> Iterator[Path]:
            for entry in plan["entries"]:
                key = entry["entry_id"]
                raw = attempts / key
                archive = archive_root / (key + ".tar.xz")
                state = ledger["states"].get(key, {})
                payload = state.get("finish", {}).get("payload", {})
                _verify_archive_receipt(archive_root, plan_path, key, state)
                if ledger_backed_partial:
                    if os.path.lexists(archive) and payload.get("result_status") != "PASS":
                        raise ValueError(f"archive lacks a terminal PASS ledger entry for {key}")
                    if not state.get("finished"):
                        continue
                if os.path.lexists(raw):
                    if raw.is_symlink() or not raw.is_dir():
                        raise ValueError(f"invalid raw attempt path for {key}")
                    if (not ledger_backed_partial or payload.get("result_status") == "PASS"
                            or os.path.lexists(raw / "result.json")):
                        yield raw
                    continue
                if ledger_backed_partial and not os.path.lexists(archive):
                    continue
                if archive.is_symlink() or not archive.is_file():
                    raise ValueError(f"missing regular archive for {key}")
                with TemporaryDirectory(prefix=".archive-analysis-", dir=plan_path.parent) as scratch:
                    path = restore(archive, attempts, key, payload, max_members=256,
                                   max_payload_bytes=256_000_000, max_decoded_bytes=258_000_000)
                    try:
                        yield path
                    finally:
                        path.rename(Path(scratch) / "restored")

        iterator = generate()
        try:
            yield iterator
        finally:
            iterator.close()
            current = ledger_path.read_bytes() if ledger_path.exists() else None
            if current != original:
                raise ValueError("ledger changed during archive analysis")
