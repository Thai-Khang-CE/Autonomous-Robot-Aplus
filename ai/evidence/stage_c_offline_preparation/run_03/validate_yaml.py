from pathlib import Path
import yaml

root = Path("/home/nvviet05/robot_aplus_ws/repo")
protocol = yaml.safe_load((root / "ai/configs/stage_c/experiment_protocol.template.yaml").read_text(encoding="utf-8"))
manifest = yaml.safe_load((root / "ai/configs/stage_c/scenario_manifest.template.yaml").read_text(encoding="utf-8"))
assert protocol["motion_authorized"] is False
assert protocol["approval"]["source"] is None
assert manifest["scenarios"] == []
assert manifest["manifest_status"] == "template_not_frozen"
print("YAML PASS: protocol draft, motion disabled, manifest empty")
