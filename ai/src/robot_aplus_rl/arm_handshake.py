"""Publish a complete, session-local token for the prepared native arm client."""
import os
from pathlib import Path


def publish_arm_token(path: Path) -> None:
    """Atomic visibility, without persisting authorization across a power loss.

    The caller verifies the live client, boot, epoch, fresh inputs and explicit
    supervisor authorization. Every run uses a new output directory and client.
    Diagnostic receipts are persisted independently; this token is live control
    state, like the abort heartbeat, and has no recovery semantics after reboot.
    """
    if path.exists():
        raise FileExistsError("arm token already exists")
    temporary = path.with_name(path.name + ".tmp")
    fd = os.open(temporary, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    try:
        if os.write(fd, b"arm\n") != 4:
            raise OSError("incomplete arm token")
    finally:
        os.close(fd)
    if path.exists():
        raise FileExistsError("arm token appeared before publication")
    os.replace(temporary, path)
