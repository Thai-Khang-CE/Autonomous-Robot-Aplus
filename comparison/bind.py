"""Relocate the pinned AMCL manifest without changing any library identity."""
import json
from pathlib import Path
import yaml
from robot_aplus_rl.navigation_benchmark_plan import sha256_file, LIFECYCLE_REQUIREMENTS
from robot_aplus_rl.nav2_runtime_dependencies import verify_navigation_runtime_dependencies

config = Path(LIFECYCLE_REQUIREMENTS)
req = yaml.safe_load(config.read_bytes())
pin = req["amcl_overlay"]
library = Path("comparison/local/amcl/nav2_amcl/lib/libamcl_core.so").resolve(strict=True)
if sha256_file(library) != pin["library_sha256"] or sha256_file(Path(pin["patch_path"])) != pin["patch_sha256"]:
    raise SystemExit("AMCL binary or patch identity mismatch")
manifest = Path("comparison/local/overlay_manifest.json")
record = {k: pin[k] for k in ("source_repository", "source_tag", "source_commit", "patch_sha256")}
record.update(amcl_library=str(library), amcl_library_bytes=library.stat().st_size,
              amcl_library_sha256=pin["library_sha256"])
data = json.dumps(record, indent=2)
if manifest.exists() and manifest.read_text() != data:
    raise SystemExit("Checkout moved or overlay manifest changed. Use a fresh checkout.")
manifest.write_text(data)
pin.update(manifest_path=str(manifest), manifest_sha256=sha256_file(manifest))
config.write_text(yaml.safe_dump(req, sort_keys=False))
print(verify_navigation_runtime_dependencies(config))
