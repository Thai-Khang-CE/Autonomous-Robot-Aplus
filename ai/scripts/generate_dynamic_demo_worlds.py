#!/usr/bin/env python3
"""Generate the standalone Gazebo dynamic-obstacle demonstration worlds."""

from copy import deepcopy
from dataclasses import dataclass
from itertools import combinations
import math
from pathlib import Path
import xml.etree.ElementTree as ET


@dataclass(frozen=True)
class Patrol:
    name: str
    x: float
    y: float
    axis: str
    amplitude: float
    period: float

    def envelope(self):
        # Include the physical joint travel limit, the obstacle half-width and 5 cm clearance.
        half_width = 0.225 + 0.05
        half_x = half_width + (self.amplitude + 0.05 if self.axis == "x" else 0)
        half_y = half_width + (self.amplitude + 0.05 if self.axis == "y" else 0)
        return self.x - half_x, self.y - half_y, self.x + half_x, self.y + half_y


PROFILES = {
    "dynamic_single_crossing": ((), (Patrol("crossing", 1.7, 0, "y", 1.4, 32),)),
    "dynamic_parallel_crossings": ((), (
        Patrol("west_crossing", -1.7, 0, "y", 1.3, 32),
        Patrol("east_crossing", 1.7, 0, "y", 1.0, 43),
    )),
    "dynamic_perimeter_patrol": ((), (
        Patrol("south_patrol", 0, -2.5, "x", 2.1, 48),
        Patrol("north_patrol", 0, 2.5, "x", 1.8, 40),
    )),
    "dynamic_bottleneck": (((1.5, -2.65, 0.22, 2.2), (1.5, 2.65, 0.22, 2.2)), (
        Patrol("doorway_crossing", 1.5, 0, "y", 1.05, 30),
    )),
    "dynamic_warehouse_aisles": (((-2.0, -2.0, 1.2, 1.2), (-2.0, 2.0, 1.2, 1.2),
                                  (2.0, -2.0, 1.2, 1.2), (2.0, 2.0, 1.2, 1.2)), (
        Patrol("central_aisle", 0.8, 0, "y", 2.2, 50),
        Patrol("east_aisle", 3.5, 0, "y", 1.8, 47),
    )),
    "dynamic_staggered_crossings": ((), (
        Patrol("west_upper", -2.9, 1.65, "x", 1.15, 37),
        Patrol("central_crossing", 1.05, 0, "y", 1.75, 46),
        Patrol("east_lower", 3.5, -1.65, "y", 1.1, 34),
    )),
    "dynamic_four_quadrant_patrols": ((), (
        Patrol("southwest_lane", -2.7, -1.8, "x", 1.45, 39),
        Patrol("northwest_lane", -2.7, 1.8, "x", 1.4, 37),
        Patrol("southeast_lane", 2.7, -1.8, "y", 1.3, 36),
        Patrol("northeast_lane", 2.7, 1.8, "y", 1.25, 34),
    )),
    "dynamic_offset_doorways": (((-1.7, -2.5, 0.22, 2.5), (-1.7, 2.85, 0.22, 1.6),
                                 (1.7, -2.85, 0.22, 1.6), (1.7, 2.5, 0.22, 2.5)), (
        Patrol("west_doorway", -1.7, 0.4, "y", 0.9, 28),
        Patrol("east_doorway", 1.7, -0.4, "y", 0.9, 31),
    )),
    "dynamic_island_detours": (((-2.2, 0, 1.2, 1.3), (2.2, 0, 1.2, 1.3)), (
        Patrol("north_detour", 0, 1.65, "x", 2.0, 47),
        Patrol("south_detour", 0, -1.65, "x", 1.8, 42),
    )),
    "dynamic_mixed_speed_lanes": ((), (
        Patrol("slow_west", -3.4, 0, "y", 2.0, 65),
        Patrol("quick_midwest", -1.6, 0, "y", 1.65, 36),
        Patrol("slow_mideast", 1.6, 0, "y", 1.85, 55),
        Patrol("quick_east", 3.4, 0, "y", 1.5, 33),
    )),
    "dynamic_retail_cross_aisles": (((-2.8, -1.9, 1.1, 0.9), (-2.8, 1.9, 1.1, 0.9),
                                     (2.8, -1.9, 1.1, 0.9), (2.8, 1.9, 1.1, 0.9)), (
        Patrol("west_inner_aisle", -1.15, 0, "y", 1.5, 38),
        Patrol("east_inner_aisle", 1.15, 0, "y", 1.5, 41),
        Patrol("north_cross_aisle", 0, 3.05, "x", 3.55, 80),
    )),
    "dynamic_loading_bays": (((-2.4, 2.55, 2.4, 0.8), (2.4, 2.55, 2.4, 0.8)), (
        Patrol("west_bay_approach", -2.4, 0, "y", 1.45, 38),
        Patrol("east_bay_approach", 2.4, 0, "y", 1.45, 43),
        Patrol("south_service_lane", 0, -2.75, "x", 2.6, 61),
    )),
}

WALLS = {"floor", "north_wall", "south_wall", "east_wall", "west_wall"}


def box_bounds(x, y, width, depth):
    return x - width / 2, y - depth / 2, x + width / 2, y + depth / 2


def overlaps(first, second):
    return (first[0] <= second[2] and second[0] <= first[2]
            and first[1] <= second[3] and second[1] <= first[3])


def check_layout(name, obstacles, patrols):
    boxes = [box_bounds(*box) for box in obstacles]
    swept = [patrol.envelope() for patrol in patrols]
    bounds = (*boxes, *swept)
    if any(x0 <= -4.9 or y0 <= -3.9 or x1 >= 4.9 or y1 >= 3.9
           for x0, y0, x1, y1 in bounds):
        raise ValueError(f"{name}: model envelope reaches the perimeter walls")
    if any(overlaps(a, b) for a, b in combinations(bounds, 2)):
        raise ValueError(f"{name}: model envelopes overlap")
    if any(overlaps(bounds_, (-0.3, -0.3, 0.3, 0.3)) for bounds_ in bounds):
        raise ValueError(f"{name}: default robot spawn has insufficient clearance")
    if any(2 * math.pi * patrol.amplitude / patrol.period > 0.30 for patrol in patrols):
        raise ValueError(f"{name}: patrol exceeds the declared joint velocity at its peak")


def make_patrol(template, patrol):
    model = deepcopy(template)
    model.set("name", patrol.name)
    model.find("pose").text = f"{patrol.x:g} {patrol.y:g} 0.26 0 0 0"
    model.find("link/sensor/contact/topic").text = f"/{patrol.name}/contact"
    axis = model.find("joint/axis")
    axis.find("xyz").text = "1 0 0" if patrol.axis == "x" else "0 1 0"
    axis.find("limit/lower").text = f"{-(patrol.amplitude + 0.05):g}"
    axis.find("limit/upper").text = f"{patrol.amplitude + 0.05:g}"
    model.find("plugin/amplitude").text = f"{patrol.amplitude:g}"
    model.find("plugin/period").text = f"{patrol.period:g}"
    return model


def make_static_box(template, index, box):
    x, y, width, depth = box
    model = deepcopy(template)
    model.set("name", f"partition_{index}")
    model.find("pose").text = f"{x:g} {y:g} 0.5 0 0 0"
    for size in model.findall("link/*/geometry/box/size"):
        size.text = f"{width:g} {depth:g} 1"
    return model


def main():
    directory = Path(__file__).resolve().parents[2] / "src/robot_aplus_simulation/worlds"
    source = ET.parse(directory / "aplus_indoor_world.sdf").getroot()
    world = source.find("world")
    patrol_template = world.find("model[@name='crossing_obstacle']")
    alternate_patrol = world.find("model[@name='patrol_obstacle']")
    static_template = world.find("model[@name='north_wall']")
    for model in world.findall("model"):
        if model.get("name") not in WALLS:
            world.remove(model)
    for name, (obstacles, patrols) in PROFILES.items():
        check_layout(name, obstacles, patrols)
        root = deepcopy(source)
        scene = root.find("world")
        for index, obstacle in enumerate(obstacles, start=1):
            scene.append(make_static_box(static_template, index, obstacle))
        for index, patrol in enumerate(patrols):
            template = patrol_template if index % 2 == 0 else alternate_patrol
            scene.append(make_patrol(template, patrol))
        ET.indent(root, space="  ")
        (directory / f"{name}.sdf").write_text(
            '<?xml version="1.0" encoding="utf-8"?>\n'
            '<!-- Generated by ai/scripts/generate_dynamic_demo_worlds.py. -->\n'
            + ET.tostring(root, encoding="unicode") + "\n", encoding="utf-8",
        )


if __name__ == "__main__":
    main()
