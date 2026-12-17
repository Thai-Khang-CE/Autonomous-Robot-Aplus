from pathlib import Path
import subprocess

from robot_aplus_rl.runtime_source_identity import capture_runtime_source_identity


def _git(root: Path, *args: str) -> None:
    subprocess.run(["git", *args], cwd=root, check=True, stdout=subprocess.PIPE)


def test_source_identity_hashes_untracked_source_but_ignores_run_evidence(tmp_path: Path):
    _git(tmp_path, "init", "-q")
    _git(tmp_path, "config", "user.email", "robot-test@example.invalid")
    _git(tmp_path, "config", "user.name", "Robot Test")
    source = tmp_path / "ai" / "scripts" / "runner.py"
    source.parent.mkdir(parents=True)
    source.write_text("print('one')\n", encoding="utf-8")
    _git(tmp_path, "add", "ai/scripts/runner.py")
    _git(tmp_path, "commit", "-qm", "fixture")

    before = capture_runtime_source_identity(tmp_path)
    evidence = tmp_path / "ai" / "evidence" / "run" / "result.json"
    evidence.parent.mkdir(parents=True)
    evidence.write_text("{}\n", encoding="utf-8")
    after_evidence = capture_runtime_source_identity(tmp_path)
    assert after_evidence["working_tree_source_sha256"] == before["working_tree_source_sha256"]

    source.write_text("print('two')\n", encoding="utf-8")
    after_source_change = capture_runtime_source_identity(tmp_path)
    assert after_source_change["working_tree_source_sha256"] != before["working_tree_source_sha256"]
    assert after_source_change["dirty_patch_sha256"] != before["dirty_patch_sha256"]
    assert after_source_change["source_tree_dirty"] is True



def test_source_identity_keeps_file_alias_and_target_as_distinct_sorted_paths(tmp_path: Path):
    _git(tmp_path, "init", "-q")
    _git(tmp_path, "config", "user.email", "robot-test@example.invalid")
    _git(tmp_path, "config", "user.name", "Robot Test")
    launch = tmp_path / "src" / "robot_aplus_simulation" / "launch"
    launch.mkdir(parents=True)
    target = launch / "a_navigation.launch.py"
    target.write_text("print('fixture')\\n", encoding="utf-8")
    alias = launch / "z_legacy.launch.py"
    alias.symlink_to(target.name)
    _git(tmp_path, "add", "src")
    _git(tmp_path, "commit", "-qm", "fixture")

    before = capture_runtime_source_identity(tmp_path)
    original, legacy = before["source_files"]
    assert original["path"] == target.relative_to(tmp_path).as_posix()
    assert legacy["path"] == alias.relative_to(tmp_path).as_posix()
    assert legacy["resolved_target"] == original["path"]
    assert legacy["sha256"] == original["sha256"]

    other = launch / "b_navigation.launch.py"
    other.write_bytes(target.read_bytes())
    with_other = capture_runtime_source_identity(tmp_path)
    alias.unlink()
    alias.symlink_to(other.name)
    after_retarget = capture_runtime_source_identity(tmp_path)
    assert with_other["working_tree_source_sha256"] != after_retarget["working_tree_source_sha256"]
    assert before["source_file_count"] == 2
    assert after_retarget["source_files"][-1]["resolved_target"] == other.relative_to(tmp_path).as_posix()
