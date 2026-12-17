"""Stage one verified result on the same filesystem and publish without overwriting."""
from hashlib import file_digest
import ctypes
import os
from pathlib import Path, PurePosixPath
import shutil
import tarfile
import lzma
from tempfile import TemporaryDirectory


from robot_aplus_rl.benchmark_archive_verification import DecodedBudgetReader


def _publish_without_replace(source: Path, target: Path) -> None:
    renameat2 = ctypes.CDLL(None, use_errno=True).renameat2
    renameat2.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint]
    renameat2.restype = ctypes.c_int
    if renameat2(-100, os.fsencode(source), -100, os.fsencode(target), 1) != 0:
        code = ctypes.get_errno()
        raise OSError(code, os.strerror(code), str(target))


def restore(archive: Path, attempts_root: Path, entry_id: str, payload: dict, *,
            max_members: int, max_payload_bytes: int, max_decoded_bytes: int) -> Path:
    if Path(entry_id).name != entry_id or entry_id in {"", ".", ".."}:
        raise ValueError("invalid attempt identity")
    target = attempts_root.resolve(strict=True) / entry_id
    expected = payload.get("evidence_sha256")
    if (payload.get("result_status") != "PASS" or payload.get("run_directory") != str(target)
            or not isinstance(expected, dict) or not expected.get("result.json")
            or expected["result.json"] != payload.get("result_json_sha256")):
        raise ValueError("attempt is not backed by matching successful ledger evidence")
    if os.path.lexists(target):
        raise FileExistsError(target)
    with TemporaryDirectory(prefix=".restore-", dir=target.parent) as temp:
        staged = Path(temp) / "attempt"
        staged.mkdir()
        try:
            with lzma.LZMAFile(archive, "rb", format=lzma.FORMAT_XZ) as decoder:
                decoded = DecodedBudgetReader(decoder, max_decoded_bytes)
                with tarfile.open(fileobj=decoded, mode="r|") as bundle:
                    seen = set()
                    size = 0
                    for index, member in enumerate(bundle, 1):
                        name = PurePosixPath(member.name)
                        if (not name.parts or name.is_absolute() or ".." in name.parts
                                or name.as_posix() != member.name or "\\" in member.name
                                or not member.isfile() or member.issparse() or name in seen):
                            raise ValueError("unsafe or repeated archive member")
                        seen.add(name)
                        size += member.size
                        if index > max_members or size > max_payload_bytes:
                            raise ValueError("archive restore budget exceeded")
                        destination = staged / name
                        destination.parent.mkdir(parents=True, exist_ok=True)
                        stream = bundle.extractfile(member)
                        if stream is None:
                            raise ValueError("missing archive member bytes")
                        with stream, destination.open("xb") as output:
                            shutil.copyfileobj(stream, output)
                            output.flush()
                            os.fsync(output.fileno())
                while decoded.read(1 << 20):
                    pass
        except (EOFError, lzma.LZMAError, tarfile.TarError) as error:
            raise ValueError("incomplete or unreadable XZ/tar stream during restore") from error
        for name, digest in expected.items():
            if Path(name).name != name or not (staged / name).is_file():
                raise ValueError("missing or invalid ledger evidence name")
            with (staged / name).open("rb") as content:
                if file_digest(content, "sha256").hexdigest() != digest:
                    raise ValueError("restored evidence differs from ledger")
        _publish_without_replace(staged, target)
        fd = os.open(target.parent, os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    return target
