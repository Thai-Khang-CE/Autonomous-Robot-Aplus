from pathlib import Path
import re
import yaml

root = Path("/home/nvviet05/robot_aplus_ws/repo")
protocol_path = root / "ai/configs/stage_c/experiment_protocol.template.yaml"
manifest_path = root / "ai/configs/stage_c/scenario_manifest.template.yaml"
protocol = yaml.safe_load(protocol_path.read_text(encoding="utf-8"))
manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
assert protocol["protocol_status"] == "draft_not_approved"
assert protocol["official_acceptance_specification"] == "unverified"
assert protocol["motion_authorized"] is False
assert protocol["approval"]["source"] is None
assert manifest["manifest_status"] == "template_not_frozen"
assert manifest["scenarios"] == []

new_files = [
    "ai/src/robot_aplus_rl/gazebo_benchmark_metrics.py",
    "ai/tests/test_gazebo_benchmark_metrics.py",
    "ai/docs/stage_c_protocol/README.md",
    "ai/docs/stage_c_protocol/metric_definitions.md",
    "ai/docs/stage_c_offline_preparation_report.md",
    "ai/configs/stage_c/experiment_protocol.template.yaml",
    "ai/configs/stage_c/scenario_manifest.template.yaml",
]
for relative in new_files:
    text = (root / relative).read_text(encoding="utf-8")
    for number, line in enumerate(text.splitlines(), 1):
        assert line == line.rstrip(" \t"), f"trailing whitespace: {relative}:{number}"

for relative in (
    "ai/docs/stage_c_protocol/README.md",
    "ai/docs/stage_c_protocol/metric_definitions.md",
    "ai/docs/stage_c_offline_preparation_report.md",
):
    doc = root / relative
    text = doc.read_text(encoding="utf-8")
    for target in re.findall(r"\[[^\]]+\]\(([^)]+)\)", text):
        if "://" in target or target.startswith("#"):
            continue
        target_path = target.split("#", 1)[0]
        if target_path:
            assert (doc.parent / target_path).exists(), f"broken link in {relative}: {target}"

print("PASS: YAML draft guardrails, UTF-8 read, whitespace, and local links")
