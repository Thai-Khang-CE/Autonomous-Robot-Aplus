import pytest

from robot_aplus_rl import arm_handshake as handshake


def test_arm_token_is_complete_at_visibility_without_fsync(tmp_path, monkeypatch):
    path = tmp_path / "arm.txt"
    original_replace = handshake.os.replace
    def replace(temporary, target):
        assert not path.exists()
        assert temporary.read_bytes() == b"arm\n"
        original_replace(temporary, target)
    def unexpected_fsync(_):
        raise AssertionError("live authorization must not wait for disk durability")
    monkeypatch.setattr(handshake.os, "replace", replace)
    monkeypatch.setattr(handshake.os, "fsync", unexpected_fsync)
    handshake.publish_arm_token(path)
    assert path.read_bytes() == b"arm\n"
    assert not path.with_name("arm.txt.tmp").exists()


def test_existing_token_is_rejected_and_preserved(tmp_path):
    path = tmp_path / "arm.txt"
    path.write_bytes(b"historical")
    with pytest.raises(FileExistsError, match="already exists"):
        handshake.publish_arm_token(path)
    assert path.read_bytes() == b"historical"


def test_incomplete_write_cannot_become_an_arm_token(tmp_path, monkeypatch):
    path = tmp_path / "arm.txt"
    original_write = handshake.os.write
    monkeypatch.setattr(handshake.os, "write", lambda fd, value: original_write(fd, value[:2]))
    with pytest.raises(OSError, match="incomplete arm token"):
        handshake.publish_arm_token(path)
    assert not path.exists()
    assert path.with_name("arm.txt.tmp").read_bytes() == b"ar"
