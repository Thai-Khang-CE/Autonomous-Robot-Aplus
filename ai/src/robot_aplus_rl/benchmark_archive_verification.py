"""Verify archived evidence and its XZ footer using the same decoded stream."""
import lzma
from hashlib import file_digest
from pathlib import Path, PurePosixPath
import tarfile


class ArchiveError(ValueError):
    pass


class DecodedBudgetReader:
    def __init__(self, stream: lzma.LZMAFile, limit: int):
        self.stream = stream
        self.remaining = limit

    def read(self, size: int) -> bytes:
        data = self.stream.read(min(size, self.remaining + 1))
        self.remaining -= len(data)
        if self.remaining < 0:
            raise ValueError("decoded archive limit exceeded")
        return data


def verify_attempt_archive(archive: Path, expected: dict[str, str], *,
                           max_members: int, max_payload_bytes: int,
                           max_decoded_bytes: int, exact_members: bool = False) -> dict[str, int]:
    if not expected or "result.json" not in expected:
        raise ArchiveError("missing ledger result identity")
    if min(max_members, max_payload_bytes, max_decoded_bytes) <= 0:
        raise ArchiveError("invalid archive inspection budget")
    seen = set()
    hashes = {}
    payload = 0
    try:
        with lzma.LZMAFile(archive, "rb", format=lzma.FORMAT_XZ) as stream:
            decoded = DecodedBudgetReader(stream, max_decoded_bytes)
            with tarfile.open(fileobj=decoded, mode="r|") as bundle:
                for index, member in enumerate(bundle, 1):
                    if index > max_members:
                        raise ArchiveError("archive member limit exceeded")
                    name = PurePosixPath(member.name)
                    if (not name.parts or name.is_absolute() or ".." in name.parts
                            or name.as_posix() != member.name or "\\" in member.name):
                        raise ArchiveError("unsafe or noncanonical archive member")
                    if name in seen:
                        raise ArchiveError("duplicate archive member")
                    seen.add(name)
                    if not member.isfile() or member.issparse():
                        raise ArchiveError("archive requires regular non-sparse members")
                    payload += member.size
                    if payload > max_payload_bytes:
                        raise ArchiveError("archive payload limit exceeded")
                    stream = bundle.extractfile(member)
                    if stream is None:
                        raise ArchiveError("archive member cannot be read")
                    with stream:
                        digest = file_digest(stream, "sha256").hexdigest()
                    if member.name in expected:
                        hashes[member.name] = digest
            # Tar can finish at its end markers before XZ has checked its footer.
            while decoded.read(1 << 20):
                pass
    except (EOFError, lzma.LZMAError, tarfile.TarError) as error:
        raise ArchiveError("incomplete or unreadable XZ/tar stream") from error
    if exact_members and seen != {PurePosixPath(name) for name in expected}:
        raise ArchiveError("archived member list differs from source inventory")
    if hashes != expected:
        raise ArchiveError("archived evidence differs from ledger")
    return {"members": len(seen), "payload_bytes": payload, "ledger_hashes_verified": len(hashes)}
