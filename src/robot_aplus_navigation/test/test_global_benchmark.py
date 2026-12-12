"""Regression checks for the two independent global-planner campaigns."""

import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

TOOLS = Path(__file__).resolve().parents[1] / "tools" / "global_planner"
sys.path.insert(0, str(TOOLS))

from analyze_results import join
from audit import check_requests, write
from prepare_scenarios import prepare
from verify_report import normalized


def test_reject_missing_or_duplicate_measurements():
    info = dict(
        world="test", runs=2, warmup=0, cases=[dict(name="route", start=[0, 0], goal=[1, 0])]
    )
    rows = [
        dict(case="route", phase="measured", run=k, planner=p)
        for k in range(2)
        for p in ("Dijkstra", "AStar")
    ]
    check_requests(info, rows)
    for bad in (rows[:-1], rows[:-1] + rows[:1], rows + [dict(rows[0], phase="warmup")]):
        with pytest.raises(AssertionError):
            check_requests(info, bad)


def test_merge_by_route_with_independent_counts(tmp_path):
    base = dict(world="open", case="route_01", split="test", matched=29, first_matched_run=0)
    counter = dict(world="open", case="route_01", split="test", matched=28, first_run=1)
    write(tmp_path / "baseline", "routes.csv", [base])
    write(tmp_path / "expanded_nodes", "routes.csv", [counter])
    (merged,) = join(tmp_path, "routes.csv", ("world", "case"))
    assert (merged["baseline_matched"], merged["expanded_nodes_matched"]) == ("29", "28")
    assert (merged["first_matched_run"], merged["expanded_nodes_first_run"]) == ("0", "1")
    for rows in (
        [counter, counter],
        [dict(counter, case="route_02")],
        [dict(counter, split="validation")],
    ):
        write(tmp_path / "expanded_nodes", "routes.csv", rows)
        with pytest.raises(ValueError):
            join(tmp_path, "routes.csv", ("world", "case"))


def test_sampling_is_reproducible_and_preserves_inputs(tmp_path):
    source = tmp_path / "maps"
    source.mkdir()
    for i, family in enumerate(("open", "indoor", "narrow")):
        name = family + "_held_out_test_00"
        image = np.full((80, 100), 254, dtype=np.uint8)
        image[10:24, 24 + i] = 0
        Image.fromarray(image).save(source / (name + ".pgm"))
        spec = dict(image=name + ".pgm", resolution=0.1, origin=[-5, -4, 0])
        (source / (name + ".map.yaml")).write_text(yaml.safe_dump(spec))
        (source / (name + ".sdf")).write_text("<sdf/>")
    one, two = tmp_path / "one", tmp_path / "two"
    for root in (one, two):
        root.mkdir()
        prepare(root, source, 3)
    with pytest.raises(FileExistsError):
        prepare(one, source, 3)
    for f in one.rglob("*"):
        if f.is_file():
            assert f.read_bytes() == (two / f.relative_to(one)).read_bytes()
    for file in one.rglob("cases.yaml"):
        cases = yaml.safe_load(file.read_text())["cases"]
        assert len({tuple(c["start"] + c["goal"]) for c in cases}) == 3


def test_svg_comparison_preserves_geometry(tmp_path):
    path = tmp_path / "image.svg"
    path.write_text('<path id="m0123456789" d="M 5 2"/>')
    expected = normalized(path)
    path.write_text('<path id="m753159abcd" d="M 5 2"/>')
    assert normalized(path) == expected
    path.write_text('<path id="m753159abcd" d="M 5 3"/>')
    assert normalized(path) != expected
