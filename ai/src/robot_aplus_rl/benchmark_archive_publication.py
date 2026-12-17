"""Pack one completed attempt without overwriting an archive or deleting the source."""
from hashlib import file_digest
import os
from pathlib import Path
import stat
import tarfile
from tempfile import TemporaryDirectory

from robot_aplus_rl.benchmark_archive_verification import verify_attempt_archive
from robot_aplus_rl.navigation_benchmark_ledger import read_attempt_ledger


def _raise_walk_error(error: OSError) -> None:
    raise error


def _source_members(source: Path, max_members: int, max_payload_bytes: int):
    """Enumerate bounded regular files without following directory links."""
    count = size = 0
    for directory, dirs, files in os.walk(source, followlinks=False, onerror=_raise_walk_error):
        dirs.sort()
        for child in dirs:
            if not stat.S_ISDIR((Path(directory) / child).lstat().st_mode):
                raise ValueError("archive input contains a non-directory entry")
        for name in sorted(files):
            path = Path(directory) / name
            info = path.lstat()
            if not stat.S_ISREG(info.st_mode):
                raise ValueError("archive input contains a non-regular file")
            count += 1
            size += info.st_size
            if count > max_members or size > max_payload_bytes:
                raise ValueError("attempt archive budget exceeded")
            yield path, info


def pack(plan_dir: Path, plan_sha256: str, entry_id: str, archive_root: Path, *,
         max_members: int, max_payload_bytes: int, max_decoded_bytes: int, preset: int = 1) -> dict:
    if Path(entry_id).name != entry_id or entry_id in {"", ".", ".."}:
        raise ValueError("invalid attempt ID")
    plan_dir = plan_dir.resolve(strict=True)
    archive_root = archive_root.resolve(strict=True)
    source = plan_dir / "attempts" / entry_id
    if source.resolve(strict=True) != source or not source.is_dir():
        raise ValueError("attempt source must be a real canonical run directory")
    if archive_root.is_relative_to(source):
        raise ValueError("archive cannot live inside its source")
    ledger_path = plan_dir / "attempts.jsonl"
    ledger = read_attempt_ledger(ledger_path, plan_sha256)
    finish = ledger["states"].get(entry_id, {}).get("finish", {})
    payload = finish.get("payload", {})
    expected = payload.get("evidence_sha256")
    if (payload.get("result_status") != "PASS" or payload.get("run_directory") != str(source)
            or not isinstance(expected, dict) or not expected.get("result.json")
            or expected["result.json"] != payload.get("result_json_sha256")):
        raise ValueError("no successful attempt with exact evidence hashes")
    destination = archive_root / (entry_id + ".tar.xz")
    if os.path.lexists(destination):
        raise FileExistsError(destination)
    with TemporaryDirectory(prefix=".packing-", dir=archive_root) as temp:
        staging = Path(temp) / destination.name
        with staging.open("xb") as output:
            with tarfile.open(fileobj=output, mode="w:xz", preset=preset) as bundle:
                for path, before in _source_members(source, max_members, max_payload_bytes):
                    with path.open("rb") as stream:
                        started = os.fstat(stream.fileno())
                        if (started.st_dev, started.st_ino) != (before.st_dev, before.st_ino):
                            raise ValueError("archive input changed before copying")
                        member = bundle.gettarinfo(str(path), arcname=path.relative_to(source).as_posix())
                        if not member.isfile():
                            raise ValueError("archive input changed type")
                        bundle.addfile(member, stream)
                        after = os.fstat(stream.fileno())
                        if (started.st_size, started.st_ctime_ns) != (after.st_size, after.st_ctime_ns):
                            raise ValueError("archive input changed while copying")
            output.flush()
            os.fsync(output.fileno())
        def inventory():
            hashes = {}
            for path, _ in _source_members(source, max_members, max_payload_bytes):
                with path.open("rb") as stream:
                    hashes[path.relative_to(source).as_posix()] = file_digest(stream, "sha256").hexdigest()
            return hashes

        captured = inventory()
        if any(captured.get(name) != digest for name, digest in expected.items()):
            raise ValueError("current source evidence differs from ledger")
        checked = verify_attempt_archive(staging, captured, max_members=max_members,
                                         max_payload_bytes=max_payload_bytes, max_decoded_bytes=max_decoded_bytes,
                                         exact_members=True)
        if inventory() != captured:
            raise ValueError("source inventory changed before archive publication")
        checked["all_member_hashes_verified"] = checked["ledger_hashes_verified"]
        checked["ledger_hashes_verified"] = len(expected)
        if read_attempt_ledger(ledger_path, plan_sha256)["last_hash"] != ledger["last_hash"]:
            raise ValueError("ledger changed during archiving")
        with staging.open("rb") as stream:
            digest = file_digest(stream, "sha256").hexdigest()
        os.link(staging, destination)
        fd = os.open(archive_root, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    return {"archive": str(destination), "archive_sha256": digest, "archive_bytes": destination.stat().st_size,
            "entry_id": entry_id, "plan_sha256": plan_sha256,
            "finish_event_sha256": finish["event_sha256"], "ledger_head_sha256": ledger["last_hash"],
            "archive_member_sha256": captured, **checked}
