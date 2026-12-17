#!/usr/bin/env python3
"""Generate deterministic, footprint-feasible Stage C Gazebo layouts and scenarios."""
from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass
import hashlib
import heapq
import math
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import yaml


REPOSITORY = Path(__file__).resolve().parents[2]
DEFAULT_PROTOCOL_REFERENCE = "ai/configs/stage_c/experiment_protocol.runtime_v5.yaml"
SIMULATION_PACKAGE = REPOSITORY / "src/robot_aplus_simulation"
WORLD_SOURCE = SIMULATION_PACKAGE / "worlds/aplus_indoor_world.sdf"
LAYOUT_OUTPUT = SIMULATION_PACKAGE / "worlds/navigation_scenarios"
MANIFEST_OUTPUT = REPOSITORY / "ai/configs/navigation_benchmark/scenario_manifest.generated.yaml"
ROBOT_DESCRIPTION = REPOSITORY / "src/robot_aplus_description/urdf/mobile_robot.urdf.xacro"
SIMULATION_DESCRIPTION = SIMULATION_PACKAGE / "urdf/simulation.urdf.xacro"

WORLD_X = (-5.0, 5.0)
WORLD_Y = (-4.0, 4.0)
ROBOT_RADIUS_M = 0.208
PLANNING_MARGIN_M = 0.05
GRID_RESOLUTION_M = 0.10
MIN_ROUTE_LENGTH_M = 3.0
EPISODES_PER_LAYOUT = 10
SPLITS = (("validation", 3, 1_000_000), ("held_out_test", 10, 2_000_000))
CATEGORIES = ("open", "indoor", "narrow")
LAYOUT_SEED_BASE = {"validation": 41_000, "held_out_test": 84_000}

# These versioned profiles describe generation only, not runtime qualification.
PHYSICS_PROFILES = {
    0.001: {"profile_id": "gazebo_1ms_v1", "max_step_size_s": 0.001,
            "sdf_name": "1ms", "sdf_type": "ignored", "real_time_factor": 1.0},
    0.002: {"profile_id": "gazebo_2ms_v1", "max_step_size_s": 0.002,
            "sdf_name": "2ms", "sdf_type": "ignored", "real_time_factor": 1.0},
}


def _physics_profile(step_s: float) -> dict:
    if (isinstance(step_s, bool) or not isinstance(step_s, (int, float))
            or not math.isfinite(step_s) or step_s <= 0):
        raise ValueError("physics step must be a finite positive SI value in seconds")
    if step_s not in PHYSICS_PROFILES:
        raise ValueError("only reviewed physics steps 0.001 s and 0.002 s are supported")
    return dict(PHYSICS_PROFILES[step_s])


def _apply_physics_profile(root: ET.Element, profile: dict) -> None:
    physics_nodes = root.findall("world/physics")
    if len(physics_nodes) != 1:
        raise ValueError("generated world must contain exactly one physics element")
    physics = physics_nodes[0]
    physics.set("name", profile["sdf_name"])
    physics.set("type", profile["sdf_type"])
    physics.find("max_step_size").text = str(profile["max_step_size_s"])
    physics.find("real_time_factor").text = f"{profile['real_time_factor']:g}"


def validate_generated_physics(manifest: dict) -> None:
    """Check an explicitly profiled candidate's written worlds and row identities.

    Historical manifests without this optional extension are left unchanged.
    This is an offline bundle check, not benchmark/freeze acceptance.
    """
    if "physics_profile" not in manifest:
        return
    profile = manifest["physics_profile"]
    if (not isinstance(profile, dict)
            or profile != _physics_profile(profile.get("max_step_size_s"))):
        raise ValueError("unrecognized or inconsistent versioned physics profile")
    layouts = {row["layout_id"]: row for row in manifest["layouts"]}
    if len(layouts) != len(manifest["layouts"]):
        raise ValueError("duplicate layout identity")
    for layout in layouts.values():
        path = SIMULATION_PACKAGE / layout["world_file"]
        data = path.read_bytes()
        if sha256_bytes(data) != layout["world_sha256"]:
            raise ValueError("generated world content hash mismatch")
        nodes = ET.fromstring(data).findall("world/physics")
        if (len(nodes) != 1
                or nodes[0].attrib != {"name": profile["sdf_name"], "type": profile["sdf_type"]}
                or float(nodes[0].findtext("max_step_size")) != profile["max_step_size_s"]
                or float(nodes[0].findtext("real_time_factor")) != profile["real_time_factor"]):
            raise ValueError("generated world physics differs from manifest profile")
    for row in manifest["scenarios"]:
        layout = layouts.get(row["layout_id"])
        if layout is None or any(row[key] != layout[key] for key in (
            "world_file", "world_sha256", "map_yaml", "map_yaml_sha256",
        )):
            raise ValueError("generated scenario/layout identity mismatch")


@dataclass(frozen=True)
class Box:
    x: float
    y: float
    half_x: float
    half_y: float
    name: str


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _manifest_path(path: Path) -> str:
    try:
        return path.resolve().relative_to(REPOSITORY).as_posix()
    except ValueError:
        return str(path.resolve())


def _package_share_path(path: Path) -> str:
    try:
        return path.resolve().relative_to(SIMULATION_PACKAGE.resolve()).as_posix()
    except ValueError:
        return str(path.resolve())


def _pose_values(element: ET.Element | None) -> list[float]:
    if element is None or not (element.text or "").strip():
        return [0.0] * 6
    values = [float(value) for value in element.text.split()]
    return (values + [0.0] * 6)[:6]


def _format_pose(values: list[float]) -> str:
    return " ".join(f"{value:.6f}" for value in values)


def _add_plugin(parent: ET.Element, filename: str, name: str) -> None:
    ET.SubElement(parent, "plugin", {"filename": filename, "name": name})


def _add_box_model(
    world: ET.Element, name: str, x: float, y: float, z: float,
    size_x: float, size_y: float, size_z: float,
) -> None:
    model = ET.SubElement(world, "model", {"name": name})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = _format_pose([x, y, z, 0.0, 0.0, 0.0])
    link = ET.SubElement(model, "link", {"name": "body"})
    collision = ET.SubElement(link, "collision", {"name": "collision"})
    geometry = ET.SubElement(collision, "geometry")
    box = ET.SubElement(geometry, "box")
    ET.SubElement(box, "size").text = f"{size_x:.6f} {size_y:.6f} {size_z:.6f}"
    visual = ET.SubElement(link, "visual", {"name": "visual"})
    visual_geometry = ET.SubElement(visual, "geometry")
    visual_box = ET.SubElement(visual_geometry, "box")
    ET.SubElement(visual_box, "size").text = f"{size_x:.6f} {size_y:.6f} {size_z:.6f}"


def _new_empty_world() -> ET.Element:
    root = ET.Element("sdf", {"version": "1.9"})
    world = ET.SubElement(root, "world", {"name": "aplus"})
    ET.SubElement(world, "gravity").text = "0 0 -9.81"
    physics = ET.SubElement(world, "physics", {"name": "1ms", "type": "ignored"})
    ET.SubElement(physics, "max_step_size").text = "0.001"
    ET.SubElement(physics, "real_time_factor").text = "1"
    _add_plugin(world, "gz-sim-physics-system", "gz::sim::systems::Physics")
    _add_plugin(world, "gz-sim-user-commands-system", "gz::sim::systems::UserCommands")
    _add_plugin(world, "gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster")
    _add_plugin(world, "gz-sim-contact-system", "gz::sim::systems::Contact")
    light = ET.SubElement(world, "light", {"name": "sun", "type": "directional"})
    ET.SubElement(light, "pose").text = "0 0 8 0 0 0"
    ET.SubElement(light, "diffuse").text = "0.9 0.9 0.9 1"
    ET.SubElement(light, "specular").text = "0.2 0.2 0.2 1"
    ET.SubElement(light, "direction").text = "-0.5 0.3 -1"
    floor = ET.SubElement(world, "model", {"name": "floor"})
    ET.SubElement(floor, "static").text = "true"
    floor_link = ET.SubElement(floor, "link", {"name": "floor_link"})
    floor_collision = ET.SubElement(floor_link, "collision", {"name": "floor_collision"})
    floor_geometry = ET.SubElement(floor_collision, "geometry")
    plane = ET.SubElement(floor_geometry, "plane")
    ET.SubElement(plane, "normal").text = "0 0 1"
    ET.SubElement(plane, "size").text = "12 10"
    floor_visual = ET.SubElement(floor_link, "visual", {"name": "floor_visual"})
    floor_visual_geometry = ET.SubElement(floor_visual, "geometry")
    floor_visual_plane = ET.SubElement(floor_visual_geometry, "plane")
    ET.SubElement(floor_visual_plane, "normal").text = "0 0 1"
    ET.SubElement(floor_visual_plane, "size").text = "12 10"
    _add_box_model(world, "north_wall", 0, 4, 0.5, 10.2, 0.2, 1.0)
    _add_box_model(world, "south_wall", 0, -4, 0.5, 10.2, 0.2, 1.0)
    _add_box_model(world, "east_wall", 5, 0, 0.5, 0.2, 8.0, 1.0)
    _add_box_model(world, "west_wall", -5, 0, 0.5, 0.2, 8.0, 1.0)
    sensors = ET.SubElement(world, "plugin", {
        "filename": "gz-sim-sensors-system",
        "name": "gz::sim::systems::Sensors",
    })
    ET.SubElement(sensors, "render_engine").text = "ogre2"
    return root


def _add_contacts(root: ET.Element) -> None:
    world = root.find("world")
    assert world is not None
    for model in world.findall("model"):
        name = model.get("name", "unnamed")
        if name == "floor":
            continue
        for link_index, link in enumerate(model.findall("link")):
            for collision_index, collision in enumerate(link.findall("collision")):
                collision_name = collision.get("name") or f"collision_{collision_index}"
                already = False
                for sensor in link.findall("sensor"):
                    target = sensor.findtext("contact/collision")
                    if target == collision_name:
                        already = True
                        break
                if already:
                    continue
                sensor_name = f"stage_c_contact_{link_index}_{collision_index}"
                sensor = ET.SubElement(link, "sensor", {"name": sensor_name, "type": "contact"})
                ET.SubElement(sensor, "always_on").text = "true"
                ET.SubElement(sensor, "update_rate").text = "100"
                contact = ET.SubElement(sensor, "contact")
                ET.SubElement(contact, "collision").text = collision_name
                ET.SubElement(contact, "topic").text = (
                    f"/stage_c/contact/{name}/{link_index}/{collision_index}"
                )


def _boxes(root: ET.Element) -> list[Box]:
    world = root.find("world")
    assert world is not None
    result: list[Box] = []
    for model in world.findall("model"):
        model_name = model.get("name", "unnamed")
        if model_name == "floor":
            continue
        model_pose = _pose_values(model.find("pose"))
        for link_index, link in enumerate(model.findall("link")):
            for collision_index, collision in enumerate(link.findall("collision")):
                box_element = collision.find("geometry/box")
                if box_element is None:
                    continue
                size_text = box_element.findtext("size")
                if not size_text:
                    continue
                sx, sy, _ = (float(v) for v in size_text.split()[:3])
                local = _pose_values(collision.find("pose"))
                x = model_pose[0] + local[0]
                y = model_pose[1] + local[1]
                yaw = model_pose[5] + local[5]
                c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
                half_x = c * sx / 2 + s * sy / 2
                half_y = s * sx / 2 + c * sy / 2
                result.append(Box(
                    x, y, half_x, half_y,
                    f"{model_name}/{link_index}/{collision_index}",
                ))
    return result


def _physical_free(x: float, y: float, boxes: list[Box]) -> bool:
    for box in boxes:
        dx = max(abs(x - box.x) - box.half_x, 0.0)
        dy = max(abs(y - box.y) - box.half_y, 0.0)
        if dx * dx + dy * dy < 1e-8:
            return False
    return True


def _configuration_free(x: float, y: float, boxes: list[Box]) -> bool:
    clearance = ROBOT_RADIUS_M + PLANNING_MARGIN_M
    for box in boxes:
        dx = max(abs(x - box.x) - box.half_x, 0.0)
        dy = max(abs(y - box.y) - box.half_y, 0.0)
        if dx * dx + dy * dy < clearance * clearance:
            return False
    return (
        WORLD_X[0] + clearance <= x <= WORLD_X[1] - clearance
        and WORLD_Y[0] + clearance <= y <= WORLD_Y[1] - clearance
    )


def _grid(boxes: list[Box]):
    x_min, x_max = -4.8, 4.8
    y_min, y_max = -3.8, 3.8
    nx = round((x_max - x_min) / GRID_RESOLUTION_M)
    ny = round((y_max - y_min) / GRID_RESOLUTION_M)
    cells = set()
    points = {}
    for i in range(nx):
        x = x_min + (i + 0.5) * GRID_RESOLUTION_M
        for j in range(ny):
            y = y_min + (j + 0.5) * GRID_RESOLUTION_M
            if _configuration_free(x, y, boxes):
                cells.add((i, j))
                points[(i, j)] = (x, y)
    return cells, points, nx, ny, x_min, y_min


def _route(start, goal, boxes: list[Box]):
    cells, points, nx, ny, x_min, y_min = _grid(boxes)
    start_cell = min(cells, key=lambda cell: math.dist(points[cell], start))
    goal_cell = min(cells, key=lambda cell: math.dist(points[cell], goal))
    # Do not silently snap an unsafe pose to a distant free point.
    if math.dist(points[start_cell], start) > GRID_RESOLUTION_M * 0.75:
        return None
    if math.dist(points[goal_cell], goal) > GRID_RESOLUTION_M * 0.75:
        return None
    offsets = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)),
        (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2)),
    ]
    distances = {start_cell: 0.0}
    previous = {}
    queue = [(0.0, start_cell)]
    while queue:
        dist, cell = heapq.heappop(queue)
        if cell == goal_cell:
            break
        if dist != distances.get(cell):
            continue
        i, j = cell
        for di, dj, step in offsets:
            neighbor = (i + di, j + dj)
            if neighbor not in cells:
                continue
            if di and dj and ((i + di, j) not in cells or (i, j + dj) not in cells):
                continue
            new_dist = dist + step * GRID_RESOLUTION_M
            if new_dist < distances.get(neighbor, math.inf):
                distances[neighbor] = new_dist
                previous[neighbor] = cell
                heapq.heappush(queue, (new_dist, neighbor))
    if goal_cell not in distances:
        return None
    route = [goal_cell]
    while route[-1] != start_cell:
        route.append(previous[route[-1]])
    route.reverse()
    length = math.dist(start, points[start_cell]) + distances[goal_cell]
    length += math.dist(points[goal_cell], goal)
    if length < MIN_ROUTE_LENGTH_M:
        return None
    return length


def _add_layout_obstacle(root: ET.Element, rng: random.Random, index: int) -> None:
    x = rng.uniform(-1.2, 1.2)
    y = rng.uniform(-1.0, 1.0)
    width = rng.uniform(0.25, 0.42)
    length = rng.uniform(0.25, 0.42)
    _add_box_model(root.find("world"), f"open_obstacle_{index}", x, y, 0.25,
                   width, length, 0.5)


def _open_world(rng: random.Random) -> ET.Element:
    root = _new_empty_world()
    _add_layout_obstacle(root, rng, 0)
    return root


def _narrow_world(gap_a: float, gap_b: float) -> ET.Element:
    root = _new_empty_world()
    wall_x = (-1.7, 1.7)
    gap_width = 0.90
    y_min, y_max = -3.9, 3.9
    for index, (x, gap_center) in enumerate(zip(wall_x, (gap_a, gap_b))):
        lower_end = gap_center - gap_width / 2
        upper_start = gap_center + gap_width / 2
        lower_length = lower_end - y_min
        upper_length = y_max - upper_start
        if lower_length > 0.1:
            _add_box_model(root.find("world"), f"barrier_{index}_lower",
                           x, (y_min + lower_end) / 2, 0.5,
                           0.18, lower_length, 1.0)
        if upper_length > 0.1:
            _add_box_model(root.find("world"), f"barrier_{index}_upper",
                           x, (upper_start + y_max) / 2, 0.5,
                           0.18, upper_length, 1.0)
    return root


def _indoor_world(rng: random.Random) -> ET.Element:
    root = ET.parse(WORLD_SOURCE).getroot()
    world = root.find("world")
    assert world is not None
    # Convert the existing patrol obstacles to static fixtures for repeatable episodes.
    for name, candidates in (
        ("crossing_obstacle", ((2.4, -1.6), (2.6, 0.0), (2.2, 1.5), (3.0, -0.5))),
        ("patrol_obstacle", ((-2.5, -2.8), (-2.2, 0.8), (-3.0, 2.7), (-2.0, 2.6))),
    ):
        model = next((item for item in world.findall("model") if item.get("name") == name), None)
        if model is None:
            raise ValueError(f"indoor world missing expected obstacle model {name}")
        x, y = rng.choice(candidates)
        pose = _pose_values(model.find("pose"))
        pose[0], pose[1] = x, y
        model.find("pose").text = _format_pose(pose)
        model.find("static").text = "true"
        for joint in list(model.findall("joint")):
            model.remove(joint)
        for plugin in list(model.findall("plugin")):
            if "obstacle_patrol" in plugin.get("filename", ""):
                model.remove(plugin)
    return root


def _write_world(root: ET.Element, path: Path) -> tuple[str, list[Box]]:
    _add_contacts(root)
    data = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("xb") as stream:
        stream.write(data)
    return sha256_bytes(data), _boxes(root)


def _world_signature(root: ET.Element) -> str:
    candidate = copy.deepcopy(root)
    _add_contacts(candidate)
    return sha256_bytes(ET.tostring(candidate, encoding="utf-8", xml_declaration=True))


def _write_map(root: ET.Element, base_path: Path) -> tuple[str, str]:
    boxes = _boxes(root)
    width = round((WORLD_X[1] - WORLD_X[0]) / GRID_RESOLUTION_M)
    height = round((WORLD_Y[1] - WORLD_Y[0]) / GRID_RESOLUTION_M)
    pixels = []
    for row in range(height - 1, -1, -1):
        y = WORLD_Y[0] + (row + 0.5) * GRID_RESOLUTION_M
        for col in range(width):
            x = WORLD_X[0] + (col + 0.5) * GRID_RESOLUTION_M
            pixels.append("0" if not _physical_free(x, y, boxes) else "254")
    image_path = base_path.with_suffix(".pgm")
    yaml_path = base_path.with_suffix(".map.yaml")
    if any(path.exists() or path.is_symlink() for path in (image_path, yaml_path)):
        raise FileExistsError(f"refusing to overwrite generated map: {base_path}")
    image_data = f"P2\n{width} {height}\n255\n" + "\n".join(
        " ".join(pixels[row * width:(row + 1) * width]) for row in range(height)
    ) + "\n"
    with image_path.open("x", encoding="ascii") as stream:
        stream.write(image_data)
    map_config = {
        "image": image_path.name,
        "mode": "trinary",
        "resolution": GRID_RESOLUTION_M,
        "origin": [WORLD_X[0], WORLD_Y[0], 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
    }
    with yaml_path.open("x", encoding="utf-8") as stream:
        stream.write(yaml.safe_dump(map_config, sort_keys=False))
    return sha256_bytes(image_data.encode("ascii")), sha256_bytes(
        yaml_path.read_bytes()
    )


def _sample_pairs(boxes: list[Box], category: str, rng: random.Random, count: int):
    cells, points, _, _, _, _ = _grid(boxes)
    free_points = list(points.values())
    if len(free_points) < 2:
        raise RuntimeError("layout has fewer than two footprint-free grid cells")
    pairs = []
    attempts = 0
    while len(pairs) < count and attempts < count * 500:
        attempts += 1
        if category == "narrow":
            start_pool = [p for p in free_points if -4.5 < p[0] < -2.5]
            goal_pool = [p for p in free_points if 2.5 < p[0] < 4.5]
            if not start_pool or not goal_pool:
                break
            start = rng.choice(start_pool)
            goal = rng.choice(goal_pool)
        else:
            start, goal = rng.sample(free_points, 2)
        if math.dist(start, goal) < MIN_ROUTE_LENGTH_M:
            continue
        route_length = _route(start, goal, boxes)
        if route_length is None:
            continue
        yaw = rng.uniform(-math.pi, math.pi)
        pairs.append((start, goal, yaw, route_length))
    if len(pairs) != count:
        raise RuntimeError(f"could only sample {len(pairs)}/{count} feasible routes")
    return pairs


def generate(
    output_manifest: Path, worlds_dir: Path, replace_manifest: bool = False, *,
    physics_step_s: float | None = None,
) -> dict:
    profile = None if physics_step_s is None else _physics_profile(physics_step_s)
    if replace_manifest:
        raise ValueError("manifest replacement is disabled; select a new separate bundle")
    if worlds_dir.exists() and any(worlds_dir.iterdir()):
        raise FileExistsError(f"refusing to overwrite nonempty generated world directory: {worlds_dir}")
    if output_manifest.exists() or output_manifest.is_symlink():
        raise FileExistsError(f"refusing to overwrite manifest: {output_manifest}")
    worlds_dir.mkdir(parents=True, exist_ok=True)
    package_worlds = (SIMULATION_PACKAGE / "worlds").resolve()
    try:
        world_directory = worlds_dir.resolve().relative_to(package_worlds).as_posix()
    except ValueError:
        world_directory = str(worlds_dir.resolve())
    if not world_directory or Path(world_directory).is_absolute() and not worlds_dir.is_relative_to(package_worlds):
        if worlds_dir.is_relative_to(package_worlds):
            raise ValueError(f"invalid generated world directory: {worlds_dir}")
    scenarios = []
    layout_records = []
    seen_world_signatures: dict[tuple[str, str], set[str]] = {}
    geometry_hash = sha256_bytes(
        ROBOT_DESCRIPTION.read_bytes() + SIMULATION_DESCRIPTION.read_bytes()
    )
    for split, layout_count, seed_base in SPLITS:
        for category_index, category in enumerate(CATEGORIES):
            for layout_index in range(layout_count):
                layout_seed = LAYOUT_SEED_BASE[split] + category_index * 10_000 + layout_index
                rng = random.Random(layout_seed)
                root = None
                boxes = None
                pairs = None
                selected_signature = None
                signature_key = (split, category)
                for retry in range(100):
                    layout_rng = random.Random(layout_seed + retry * 7919)
                    if category == "open":
                        root = _open_world(layout_rng)
                    elif category == "indoor":
                        root = _indoor_world(layout_rng)
                    else:
                        gaps = (-2.0, -1.0, 0.0, 1.0, 2.0)
                        gap_a = layout_rng.choice(gaps)
                        gap_b = layout_rng.choice(gaps)
                        if abs(gap_a - gap_b) < 0.9:
                            gap_b = gaps[(gaps.index(gap_b) + 2) % len(gaps)]
                        root = _narrow_world(gap_a, gap_b)
                    if profile is not None:
                        _apply_physics_profile(root, profile)
                    signature = _world_signature(root)
                    if signature in seen_world_signatures.get(signature_key, set()):
                        continue
                    temporary_boxes = _boxes(root)
                    try:
                        pairs = _sample_pairs(
                            temporary_boxes, category, random.Random(layout_seed + 100_000 + retry),
                            EPISODES_PER_LAYOUT,
                        )
                    except RuntimeError:
                        continue
                    boxes = temporary_boxes
                    selected_signature = signature
                    break
                if root is None or boxes is None or pairs is None or selected_signature is None:
                    raise RuntimeError(f"could not construct feasible layout {split}/{category}/{layout_index}")
                layout_id = f"{category}-{split}-{layout_index:02d}"
                world_name = f"{category}_{split}_{layout_index:02d}.sdf"
                world_path = worlds_dir / world_name
                world_digest, boxes = _write_world(root, world_path)
                map_base = worlds_dir / f"{category}_{split}_{layout_index:02d}"
                map_image_digest, map_yaml_digest = _write_map(root, map_base)
                layout_records.append({
                    "layout_id": layout_id,
                    "category": category,
                    "split": split,
                    "layout_seed": layout_seed,
                    "world_file": _package_share_path(world_path),
                    "world_sha256": world_digest,
                    "map_image": _package_share_path(map_base.with_suffix(".pgm")),
                    "map_image_sha256": map_image_digest,
                    "map_yaml": _package_share_path(map_base.with_suffix(".map.yaml")),
                    "map_yaml_sha256": map_yaml_digest,
                    "robot_geometry_sha256": geometry_hash,
                })
                seen_world_signatures.setdefault(signature_key, set()).add(world_digest)
                for index, (start, goal, yaw, route_length) in enumerate(pairs):
                    scenario_seed = seed_base + category_index * 100_000 + layout_index * 100 + index
                    scenarios.append({
                        "scenario_id": f"{category}-{split}-{layout_index:02d}-{index:02d}",
                        "layout_id": layout_id,
                        "category": category,
                        "split": split,
                        "world_sha256": world_digest,
                        "world_file": _package_share_path(world_path),
                        "map_yaml": _package_share_path(map_base.with_suffix(".map.yaml")),
                        "map_yaml_sha256": map_yaml_digest,
                        "robot_geometry_sha256": geometry_hash,
                        "scenario_seed": scenario_seed,
                        "start_pose": {
                            "x": round(start[0], 3), "y": round(start[1], 3),
                            "yaw": round(yaw, 6),
                        },
                        "goal_pose": {"x": round(goal[0], 3), "y": round(goal[1], 3)},
                        "feasible_reference_path_m": round(route_length, 3),
                        "goal_tolerance_m": 0.25,
                        "timeout_sim_s": 120.0,
                        "path_reference_method": "8-connected A-star at 0.10m grid with circular footprint 0.208m plus 0.05m margin",
                    })
    manifest = {
        "manifest_version": 1,
        "manifest_status": "generated_candidate_not_frozen",
        "generated_by": "ai/scripts/generate_navigation_scenarios.py",
        "protocol": DEFAULT_PROTOCOL_REFERENCE,
        "package_world_directory": (
            world_directory if not Path(world_directory).is_absolute() else worlds_dir.name
        ),
        "world_bounds_m": {"x": list(WORLD_X), "y": list(WORLD_Y)},
        "robot_radius_m": ROBOT_RADIUS_M,
        "planning_margin_m": PLANNING_MARGIN_M,
        "grid_resolution_m": GRID_RESOLUTION_M,
        "layout_counts": {
            split: sum(layout["split"] == split for layout in layout_records)
            for split, _, _ in SPLITS
        },
        "scenario_counts": {
            split: sum(scenario["split"] == split for scenario in scenarios)
            for split, _, _ in SPLITS
        },
        "layouts": layout_records,
        "scenarios": scenarios,
    }
    if profile is not None:
        manifest["physics_profile"] = profile
        validate_generated_physics(manifest)
    output_manifest.parent.mkdir(parents=True, exist_ok=True)
    with output_manifest.open("x", encoding="utf-8") as stream:
        stream.write(yaml.safe_dump(manifest, sort_keys=False, allow_unicode=True))
    return manifest


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=MANIFEST_OUTPUT)
    parser.add_argument("--worlds-dir", type=Path, default=LAYOUT_OUTPUT)
    parser.add_argument("--replace-manifest", action="store_true")
    parser.add_argument(
        "--physics-step-s", type=float, metavar="SECONDS",
        help="explicit reviewed SI step (0.001 or 0.002 s); records a versioned profile; "
             "omitting this preserves legacy output bytes",
    )
    args = parser.parse_args()
    if args.physics_step_s is not None:
        try:
            _physics_profile(args.physics_step_s)
        except ValueError as exc:
            parser.error(str(exc))
        if args.manifest == MANIFEST_OUTPUT or args.worlds_dir == LAYOUT_OUTPUT:
            parser.error("an explicit physics profile requires --manifest and --worlds-dir for a new separate bundle")
    if args.replace_manifest:
        parser.error("--replace-manifest is disabled; select a new separate bundle")
    result = generate(args.manifest, args.worlds_dir, physics_step_s=args.physics_step_s)
    print(yaml.safe_dump({
        "manifest": str(args.manifest),
        "layouts": len(result["layouts"]),
        "scenarios": result["scenario_counts"],
        "manifest_status": result["manifest_status"],
    }, sort_keys=False))


if __name__ == "__main__":
    main()
