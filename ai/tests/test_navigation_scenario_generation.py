from __future__ import annotations

import random
import sys
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest


SCRIPT_DIR = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPT_DIR))

import generate_navigation_scenarios as generator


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
