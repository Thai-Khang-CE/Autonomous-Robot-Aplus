from __future__ import annotations

import copy
import random
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


SCRIPT_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))

import generate_navigation_scenarios as generator
from robot_aplus_rl.navigation_benchmark_plan import CONFIGS


def test_narrow_world_has_a_footprint_feasible_route_through_both_passages() -> None:
    root = generator._narrow_world(-2.0, 2.0)
    boxes = generator._boxes(root)
    length = generator._route((-4.0, 0.0), (4.0, 0.0), boxes)
    assert length is not None
    assert length >= 8.0


def test_contact_sensor_is_added_for_each_non_ground_obstacle_collision() -> None:
    root = generator._open_world(random.Random(5))
    generator._add_contacts(root)
    world = root.find("world")
    assert world is not None
    sensors = [
        sensor for model in world.findall("model") if model.get("name") != "floor"
        for link in model.findall("link") for sensor in link.findall("sensor")
        if sensor.get("type") == "contact"
    ]
    collisions = [
        collision for model in world.findall("model") if model.get("name") != "floor"
        for link in model.findall("link") for collision in link.findall("collision")
    ]
    assert len(sensors) == len(collisions)
    assert all(sensor.findtext("contact/collision") for sensor in sensors)
    assert all(sensor.findtext("contact/topic", "").startswith("/stage_c/contact/")
               for sensor in sensors)


def test_indoor_patrol_obstacles_are_frozen_and_patrol_plugins_removed() -> None:
    root = generator._indoor_world(random.Random(17))
    world = root.find("world")
    assert world is not None
    for name in ("crossing_obstacle", "patrol_obstacle"):
        model = next(m for m in world.findall("model") if m.get("name") == name)
        assert model.findtext("static") == "true"
        assert not model.findall("joint")
        assert not any("obstacle_patrol" in plugin.get("filename", "")
                       for plugin in model.findall("plugin"))


def test_layout_map_records_obstacles_in_free_and_occupied_cells(tmp_path: Path) -> None:
    root = generator._narrow_world(-1.0, 1.0)
    image_hash, yaml_hash = generator._write_map(root, tmp_path / "narrow_test")
    image = (tmp_path / "narrow_test.pgm").read_text(encoding="ascii")
    assert image.startswith("P2\n100 80\n255\n")
    assert "0" in image and "254" in image
    assert len(image_hash) == 64
    assert len(yaml_hash) == 64
    assert (tmp_path / "narrow_test.map.yaml").is_file()


def test_generator_emits_unique_layouts_with_resolvable_world_paths(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(generator, "SPLITS", (("validation", 2, 1_000_000),))
    monkeypatch.setattr(generator, "CATEGORIES", ("open",))
    monkeypatch.setattr(generator, "EPISODES_PER_LAYOUT", 1)
    manifest_path = tmp_path / "scenario_manifest.yaml"
    worlds_dir = tmp_path / "worlds" / "stage_c_generated"

    manifest = generator.generate(manifest_path, worlds_dir)

    assert manifest["layout_counts"] == {"validation": 2}
    assert manifest["scenario_counts"] == {"validation": 2}
    assert manifest["protocol"] == CONFIGS["protocol"]
    layouts = manifest["layouts"]
    assert len({layout["world_sha256"] for layout in layouts}) == 2
    assert all(Path(layout["world_file"]).is_file() for layout in layouts)
    assert all(Path(row["world_file"]).is_file() for row in manifest["scenarios"])


def test_generator_fails_closed_when_it_cannot_create_a_unique_layout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    original_open_world = generator._open_world

    monkeypatch.setattr(generator, "SPLITS", (("validation", 2, 1_000_000),))
    monkeypatch.setattr(generator, "CATEGORIES", ("open",))
    monkeypatch.setattr(generator, "EPISODES_PER_LAYOUT", 1)
    monkeypatch.setattr(
        generator, "_open_world",
        lambda _rng: original_open_world(random.Random(7)),
    )

    with pytest.raises(RuntimeError, match="could not construct feasible layout"):
        generator.generate(
            tmp_path / "scenario_manifest.yaml",
            tmp_path / "worlds" / "stage_c_generated",
        )


def test_package_world_paths_are_relative_to_the_installed_share_directory() -> None:
    package_world = (
        generator.SIMULATION_PACKAGE / "worlds" / "navigation_scenarios_unique_v3"
        / "open_validation_00.sdf"
    )
    assert generator._package_share_path(package_world) == (
        "worlds/navigation_scenarios_unique_v3/open_validation_00.sdf"
    )


@pytest.mark.parametrize("step", [0, -0.001, float("nan"), float("inf"),
                                 -float("inf"), True, "0.002", 0.003])
def test_invalid_physics_step_fails_before_creating_outputs(tmp_path: Path, step) -> None:
    with pytest.raises(ValueError, match="physics step|reviewed physics"):
        generator.generate(tmp_path / "manifest.yaml", tmp_path / "worlds", physics_step_s=step)
    assert not list(tmp_path.iterdir())


def test_profiles_preserve_scenarios_geometry_and_maps_and_validate_written_hashes(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(generator, "SPLITS", (("validation", 2, 1_000_000),
                                             ("held_out_test", 2, 2_000_000)))
    monkeypatch.setattr(generator, "EPISODES_PER_LAYOUT", 1)
    manifests = []
    for name, step in (("legacy", None), ("one", 0.001), ("two", 0.002), ("repeat", 0.002)):
        manifests.append(generator.generate(tmp_path / name / "manifest.yaml",
                                            tmp_path / name / "worlds", physics_step_s=step))
    legacy, one, two, repeat = manifests
    assert "physics_profile" not in legacy
    assert one["physics_profile"]["profile_id"] == "gazebo_1ms_v1"
    assert two["physics_profile"] == {
        "profile_id": "gazebo_2ms_v1", "max_step_size_s": 0.002,
        "sdf_name": "2ms", "sdf_type": "ignored", "real_time_factor": 1.0,
    }
    for candidate in manifests[1:]:
        generator.validate_generated_physics(candidate)
        for old, new in zip(legacy["scenarios"], candidate["scenarios"], strict=True):
            assert {k: v for k, v in old.items() if k not in (
                "world_file", "world_sha256", "map_yaml",
            )} == {k: v for k, v in new.items() if k not in (
                "world_file", "world_sha256", "map_yaml",
            )}
        for old, new in zip(legacy["layouts"], candidate["layouts"], strict=True):
            assert Path(old["map_image"]).read_bytes() == Path(new["map_image"]).read_bytes()
            assert Path(old["map_yaml"]).read_bytes() == Path(new["map_yaml"]).read_bytes()
            a, b = ET.parse(old["world_file"]).getroot(), ET.parse(new["world_file"]).getroot()
            assert generator._boxes(a) == generator._boxes(b)
            a.find("world").remove(a.find("world/physics"))
            b.find("world").remove(b.find("world/physics"))
            assert ET.tostring(a) == ET.tostring(b)
    assert [r["world_sha256"] for r in legacy["layouts"]] == [r["world_sha256"] for r in one["layouts"]]
    assert [r["world_sha256"] for r in two["layouts"]] == [r["world_sha256"] for r in repeat["layouts"]]
    assert all(a["world_sha256"] != b["world_sha256"]
               for a, b in zip(legacy["layouts"], two["layouts"], strict=True))

    for field, value in (("profile_id", "gazebo_2ms_v2"), ("max_step_size_s", float("nan")),
                         ("max_step_size_s", 0.003), ("sdf_name", "1ms")):
        invalid = copy.deepcopy(two)
        invalid["physics_profile"][field] = value
        with pytest.raises(ValueError):
            generator.validate_generated_physics(invalid)
    invalid = copy.deepcopy(two)
    invalid["scenarios"][0]["world_sha256"] = legacy["scenarios"][0]["world_sha256"]
    with pytest.raises(ValueError, match="scenario/layout"):
        generator.validate_generated_physics(invalid)

    world = Path(two["layouts"][0]["world_file"])
    world.write_bytes(world.read_bytes().replace(b">0.002<", b">0.001<"))
    with pytest.raises(ValueError, match="content hash"):
        generator.validate_generated_physics(two)
    invalid = copy.deepcopy(two)
    invalid["layouts"][0]["world_sha256"] = generator.sha256_bytes(world.read_bytes())
    with pytest.raises(ValueError, match="physics differs"):
        generator.validate_generated_physics(invalid)


@pytest.mark.parametrize("replace", [False, True])
def test_existing_manifest_is_preserved_even_with_legacy_replace_switch(
    tmp_path: Path, replace: bool,
) -> None:
    manifest = tmp_path / "manifest.yaml"
    manifest.write_bytes(b"historical manifest\n")
    with pytest.raises((FileExistsError, ValueError)):
        generator.generate(manifest, tmp_path / "worlds", replace, physics_step_s=0.002)
    assert manifest.read_bytes() == b"historical manifest\n"
    assert not (tmp_path / "worlds").exists()


def test_existing_world_directory_and_map_files_are_preserved(tmp_path: Path) -> None:
    worlds = tmp_path / "worlds"
    worlds.mkdir()
    old = worlds / "old.sdf"
    old.write_bytes(b"historical world\n")
    with pytest.raises(FileExistsError):
        generator.generate(tmp_path / "manifest.yaml", worlds, physics_step_s=0.002)
    assert old.read_bytes() == b"historical world\n"
    assert not (tmp_path / "manifest.yaml").exists()
    for suffix in (".pgm", ".map.yaml"):
        base = tmp_path / suffix.removeprefix(".")
        path = base.with_suffix(suffix)
        path.write_bytes(b"historical map\n")
        with pytest.raises(FileExistsError):
            generator._write_map(generator._new_empty_world(), base)
        assert path.read_bytes() == b"historical map\n"


@pytest.mark.parametrize("args", [
    ["--physics-step-s", "0.002"], ["--physics-step-s", "nan"],
    ["--physics-step-s", "inf"], ["--physics-step-s", "0"],
    ["--physics-step-s", "0.003"], ["--replace-manifest"],
])
def test_cli_rejects_unsafe_or_incomplete_requests_before_generation(
    monkeypatch: pytest.MonkeyPatch, args: list[str],
) -> None:
    monkeypatch.setattr(sys, "argv", ["generate_navigation_scenarios.py", *args])
    def unexpected_generation(*_args, **_kwargs):
        pytest.fail("invalid CLI request reached generation")
    monkeypatch.setattr(generator, "generate", unexpected_generation)
    with pytest.raises(SystemExit) as exc:
        generator.main()
    assert exc.value.code == 2
