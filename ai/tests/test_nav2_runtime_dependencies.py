from pathlib import Path
from types import SimpleNamespace
import hashlib
import json
import pytest

from robot_aplus_rl.nav2_runtime_dependencies import (
    Nav2RuntimeError, verify_nav2_lifecycle_runtime, verify_navigation_runtime_dependencies,
)

def _probe(monkeypatch, tmp_path, *, mapped=None, returncode=0):
    prefix = tmp_path / "overlay"
    library = prefix / "lib/libnav2_lifecycle_manager_core.so"
    library.parent.mkdir(parents=True)
    library.write_bytes(b"qualified")
    data = {"prefix": str(prefix), "mappings": [str(mapped or library)]}
    monkeypatch.setattr("robot_aplus_rl.nav2_runtime_dependencies.subprocess.run",
                        lambda *a, **k: SimpleNamespace(returncode=returncode,
                            stdout=json.dumps(data), stderr="probe failure"))
    return library, hashlib.sha256(b"qualified").hexdigest()

def test_ament_prefix_does_not_authorize_different_loaded_library(monkeypatch, tmp_path):
    other = tmp_path / "stock.so"
    other.write_bytes(b"qualified")
    _, digest = _probe(monkeypatch, tmp_path, mapped=other)
    with pytest.raises(Nav2RuntimeError, match="mapping disagree"):
        verify_nav2_lifecycle_runtime(digest)

def test_rejects_stock_hash_even_when_graph_prefix_is_consistent(monkeypatch, tmp_path):
    _, digest = _probe(monkeypatch, tmp_path)
    with pytest.raises(Nav2RuntimeError, match="unqualified"):
        verify_nav2_lifecycle_runtime("0" * 64)

def test_accepts_actual_mapping_with_qualified_hash(monkeypatch, tmp_path):
    library, digest = _probe(monkeypatch, tmp_path)
    result = verify_nav2_lifecycle_runtime(digest)
    assert result["result"] == "PASS"
    assert result["mapped_library"] == str(library)

def test_failed_probe_is_fail_closed(monkeypatch, tmp_path):
    _, digest = _probe(monkeypatch, tmp_path, returncode=-11)
    with pytest.raises(Nav2RuntimeError, match="probe failed"):
        verify_nav2_lifecycle_runtime(digest)

@pytest.mark.parametrize("value", ["", "A"*64, "f"*63])
def test_invalid_requirement_hash_is_rejected_before_probe(value):
    with pytest.raises(Nav2RuntimeError, match="invalid pinned"):
        verify_nav2_lifecycle_runtime(value)

def test_missing_requirements_fail_closed(tmp_path):
    with pytest.raises(Nav2RuntimeError, match="invalid Nav2 runtime requirements"):
        verify_navigation_runtime_dependencies(tmp_path/"missing.yaml")


def test_amcl_overlay_manifest_is_pinned_to_source_patch_and_binary(tmp_path):
    import yaml
    from robot_aplus_rl.nav2_runtime_dependencies import verify_amcl_overlay_manifest

    root = tmp_path
    config = root / "ai/configs/navigation_benchmark/nav2_runtime_requirements.yaml"
    config.parent.mkdir(parents=True)
    patch = root / "ai/scripts/amcl.patch"
    patch.parent.mkdir(parents=True)
    patch.write_bytes(b"pinned patch")
    library = root / "overlay/install/nav2_amcl/lib/libamcl_core.so"
    library.parent.mkdir(parents=True)
    library.write_bytes(b"pinned AMCL library")
    manifest = root / "ai/evidence/overlay.json"
    manifest.parent.mkdir(parents=True)
    manifest_doc = {
        "source_repository": "https://example.invalid/navigation2.git",
        "source_tag": "1.3.14",
        "source_commit": "a" * 40,
        "patch_sha256": hashlib.sha256(patch.read_bytes()).hexdigest(),
        "amcl_library": str(library),
        "amcl_library_sha256": hashlib.sha256(library.read_bytes()).hexdigest(),
        "amcl_library_bytes": library.stat().st_size,
    }
    manifest.write_text(json.dumps(manifest_doc))
    overlay = {
        "source_repository": manifest_doc["source_repository"],
        "source_tag": manifest_doc["source_tag"],
        "source_commit": manifest_doc["source_commit"],
        "patch_path": "ai/scripts/amcl.patch",
        "patch_sha256": manifest_doc["patch_sha256"],
        "manifest_path": "ai/evidence/overlay.json",
        "manifest_sha256": hashlib.sha256(manifest.read_bytes()).hexdigest(),
        "library_sha256": manifest_doc["amcl_library_sha256"],
    }
    config.write_text(yaml.safe_dump({"amcl_overlay": overlay}))

    identity = verify_amcl_overlay_manifest(config)
    assert identity["library_sha256"] == manifest_doc["amcl_library_sha256"]
    assert identity["source_commit"] == manifest_doc["source_commit"]

    patch.write_bytes(b"changed patch")
    with pytest.raises(Nav2RuntimeError, match="patch hash"):
        verify_amcl_overlay_manifest(config)


def test_live_amcl_process_mapping_requires_exact_library_and_single_process(tmp_path):
    from robot_aplus_rl.nav2_runtime_dependencies import verify_amcl_process_mapping

    proc = tmp_path / "proc"
    proc.mkdir()
    library = tmp_path / "overlay/libamcl_core.so"
    library.parent.mkdir()
    library.write_bytes(b"amcl")
    sha = hashlib.sha256(library.read_bytes()).hexdigest()
    leader = proc / "100"
    leader.mkdir()
    (leader / "stat").write_text("100 (launch parent) S 1 100 100 0 0 0")
    amcl = proc / "101"
    amcl.mkdir()
    (amcl / "stat").write_text("101 (component container) S 100 100 100 0 0 0")
    (amcl / "maps").write_text(
        f"7f000000-7f001000 r-xp 00000000 00:00 0 {library}\n")
    identity = {"library_path": str(library), "library_sha256": sha}

    receipt = verify_amcl_process_mapping(100, identity, proc_root=proc)
    assert receipt["result"] == "PASS"
    assert receipt["pid"] == 101
    assert receipt["process_group_id"] == 100

    extra = proc / "102"
    extra.mkdir()
    (extra / "stat").write_text("102 (second amcl) S 100 100 100 0 0 0")
    (extra / "maps").write_text(
        f"7f000000-7f001000 r-xp 00000000 00:00 0 {library}\n")
    with pytest.raises(Nav2RuntimeError, match="one AMCL process"):
        verify_amcl_process_mapping(100, identity, proc_root=proc)
