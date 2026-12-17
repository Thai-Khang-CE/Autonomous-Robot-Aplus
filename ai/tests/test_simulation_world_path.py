from __future__ import annotations

import ast
from pathlib import Path

import pytest


LAUNCH_FILE = (
    Path(__file__).resolve().parents[2]
    / "src/robot_aplus_simulation/launch/simulation.launch.py"
)


def load_world_path_helpers():
    tree = ast.parse(LAUNCH_FILE.read_text(encoding="utf-8"))
    selected = []
    for node in tree.body:
        if isinstance(node, ast.Assign):
            names = {
                target.id for target in node.targets if isinstance(target, ast.Name)
            }
            if names & {"BUILT_IN_WORLD_NAMES", "GENERATED_WORLD_ROOTS"}:
                selected.append(node)
        elif isinstance(node, ast.FunctionDef) and node.name in {
            "_is_generated_world", "resolve_world_path",
        }:
            selected.append(node)
    namespace = {"Path": Path}
    module = ast.Module(body=selected, type_ignores=[])
    exec(compile(module, str(LAUNCH_FILE), "exec"), namespace)
    return namespace["resolve_world_path"]


resolve_world_path = load_world_path_helpers()


@pytest.mark.parametrize(
    "world",
    [
        "stage_c_generated/open_validation_00",
        "stage_c_generated_unique_v3/open_validation_00",
    ],
)
def test_resolve_allowed_generated_world_path(world: str, tmp_path: Path) -> None:
    relative = Path(world)
    world_file = tmp_path / "worlds" / relative.parts[0] / (relative.name + ".sdf")
    world_file.parent.mkdir(parents=True)
    world_file.write_text("<sdf/>", encoding="utf-8")

    resolved = resolve_world_path(tmp_path, world)

    assert resolved == world_file.resolve()


@pytest.mark.parametrize(
    "world",
    [
        "../baseline",
        "/tmp/robot.sdf",
        "stage_c_generated_unique_v3/../baseline",
        "stage_c_generated_unique_v3/nested/world",
        "stage_c_generated_unique_v3/world.sdf",
        "unlisted_generated_root/world",
    ],
)
def test_reject_unsafe_or_unlisted_generated_world_path(
    world: str, tmp_path: Path,
) -> None:
    with pytest.raises(ValueError):
        resolve_world_path(tmp_path, world)


def test_dynamic_demos_resolve_outside_generated_benchmark_namespace():
    package = LAUNCH_FILE.parents[1]
    worlds = sorted((package / "worlds").glob("dynamic_*.sdf"))
    expected_demos = {
        "dynamic_bottleneck",
        "dynamic_four_quadrant_patrols",
        "dynamic_island_detours",
        "dynamic_loading_bays",
        "dynamic_mixed_speed_lanes",
        "dynamic_offset_doorways",
        "dynamic_parallel_crossings",
        "dynamic_perimeter_patrol",
        "dynamic_retail_cross_aisles",
        "dynamic_single_crossing",
        "dynamic_staggered_crossings",
        "dynamic_warehouse_aisles",
    }
    assert expected_demos <= {world.stem for world in worlds}
    is_generated_world = resolve_world_path.__globals__["_is_generated_world"]
    for world in worlds:
        assert resolve_world_path(package, world.stem) == world.resolve()
        assert not is_generated_world(world.stem)
