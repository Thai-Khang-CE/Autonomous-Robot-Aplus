"""Regression checks for the two independent global-planner campaigns."""

import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from PIL import Image

TOOLS = Path(__file__).resolve().parents[1] / "tools" / "global_planner"
sys.path.insert(0, str(TOOLS))

from audit import check_requests, write
from prepare_scenarios import prepare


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
