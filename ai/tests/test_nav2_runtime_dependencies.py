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
