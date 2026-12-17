"""Verify exact per-call NavFn input, processed cells, and uninstrumented replay."""

import hashlib
import io
import os
import json

from statistics import median
import subprocess

import numpy as np

from audit import FAMILIES, PLANNERS, read, write, check_requests


def digest(a):
    return hashlib.sha256(a.tobytes()).hexdigest()


def check_replay(replay, headers, grids, info, records, cases):
    batch = b"".join(h.tobytes() + g.tobytes() for h, g in zip(headers, grids))
    env = dict(os.environ, LD_LIBRARY_PATH="/opt/ros/jazzy/lib:" + os.getenv("LD_LIBRARY_PATH", ""))
    result = subprocess.run([str(replay)], input=batch, stdout=subprocess.PIPE, check=True, env=env)
    stream = io.BytesIO(result.stdout)
    for i, r in enumerate(records):
        n = int.from_bytes(stream.read(4), "little")
        assert n == int(r["poses"]), (i, n, r["poses"])
        cells = np.frombuffer(stream.read(8 * n), dtype="<f4").reshape(2, n).T[::-1]
        xy = (
            np.asarray(info["costmap"]["origin"])
            + cells.astype(float) * info["costmap"]["resolution"]
        )
        # NavfnPlanner replaces the last point when it is within 1 mm of the goal.
        goal = cases[r["case"]]["goal"][:2]
        assert np.linalg.norm(xy[-1] - goal) < 0.001
        xy[-1] = goal
        assert digest(xy.round(7)) == r["path_hash"], (info["world"], i, r["path_hash"])


def one_world(root, replay, spec):
    name = spec["world"]
    src = root / "raw" / "expanded_nodes" / name
    baseline = root / "raw" / "baseline" / name
    info = json.loads((src / "manifest.json").read_text())
    reference = json.loads((baseline / "manifest.json").read_text())
    assert info["navfn_version"] == "1.3.14" and info["cases_sha256"] == reference["cases_sha256"]
    assert info["world"] == name and info["navfn_version"] == reference["navfn_version"]
    assert info["cases"] == reference["cases"] and info["state"] == "complete"
    assert info["scans_during_requests"] > 0 and info["clock_end"] > info["clock_start"]
    assert info["max_odom_distance_m"] < 0.01 and "controller_server" not in info["nodes"]
    assert info["costmap_parameters"]["obstacle_layer.enabled"]
    assert info["costmap"] == reference["costmap"]
    for p in PLANNERS:
        for k in ("plugin", "allow_unknown", "tolerance", "use_astar"):
            key = p + "." + k
            assert info["planner_parameters"][key] == reference["planner_parameters"][key]
    cases = {r["name"]: r for r in info["cases"]}
    rows = read(src / "metrics.csv")
    with np.load(src / "trace.npz") as data:
        h, g, v = data["header"], data["grid"], data["visits"]
    assert (info["runs"], info["warmup"]) == (reference["runs"], reference["warmup"])
    check_requests(info, rows)
    assert len(rows) == len(h) == len(g) == len(v)
    assert np.all(h[:, 0] == 1) and np.all(h[:, 2:4] == [100, 80])
    assert np.all(h[:, 8] == v.sum(axis=(1, 2))) and np.all(v.max(axis=(1, 2)) > 0)
    assert not np.any((v > 0) & (g >= 253))
    check_replay(replay, h, g, info, rows, cases)
    split = "overlap" if spec["same_map_as"] else spec["split"]
    world = dict(world=name, family=name.split("_")[0], split=split)
    indexed = {}
    for i, r in enumerate(rows):
        case = cases[r["case"]]
        assert r["planner"] == PLANNERS[h[i, 1]]
        assert r["status"] == "4" and r["error"] == "0" and r["path_valid"] == "True"
        cells = (
            np.array([case["start"][:2], case["goal"][:2]]) - info["costmap"]["origin"]
        ) / info["costmap"]["resolution"]
        assert np.array_equal(cells.round().ravel(), h[i, 4:8])
        n = int(np.count_nonzero(v[i]))
        visits = int(h[i, 8])
        key = (r["case"], r["phase"], int(r["run"]), r["planner"])
        assert key not in indexed and visits >= n
        indexed[key] = dict(
            **world,
            case=r["case"],
            phase=r["phase"],
            run=int(r["run"]),
            planner=r["planner"],
            trace_index=i,
            expanded_nodes=n,
            cell_visits=visits,
            repeat_visits=visits - n,
            input_sha256=digest(g[i]),
            path_hash=r["path_hash"],
        )
    routes = []
    excluded = []
    for case in cases:
        pairs = []
        for k in range(info["runs"]):
            pair = [indexed[case, "measured", k, p] for p in PLANNERS]
            equal = pair[0]["input_sha256"] == pair[1]["input_sha256"]
            for item in pair:
                item["matched"] = equal
            if equal:
                pairs.append(pair)
            else:
                excluded.append(
                    dict(
                        **world,
                        case=case,
                        run=k,
                        dijkstra_grid=pair[0]["input_sha256"],
                        astar_grid=pair[1]["input_sha256"],
                    )
                )
        if not pairs:
            raise ValueError(f"No equal input grids for {name}/{case}")
        row = dict(**world, case=case, matched=len(pairs), first_run=pairs[0][0]["run"])
        for j, p in enumerate(PLANNERS):
            row[p + "_index"] = pairs[0][j]["trace_index"]
            for field in ["expanded_nodes", "cell_visits", "repeat_visits"]:
                row[p + "_" + field] = median(pair[j][field] for pair in pairs)
        for field in ["expanded_nodes", "cell_visits"]:
            row[field + "_reduction_pct"] = 100 * (
                1 - row["AStar_" + field] / row["Dijkstra_" + field]
            )
        routes.append(row)
    return routes, [r for r in indexed.values() if r["phase"] == "measured"], excluded


def summary(routes):
    for split in ["test", "validation", "overlap", "all"]:
        for family in (*FAMILIES, "all"):
            sub = [
                r for r in routes if split in ("all", r["split"]) and family in ("all", r["family"])
            ]
            if not sub:
                continue
            line = dict(
                split=split,
                family=family,
                worlds=len({r["world"] for r in sub}),
                routes=len(sub),
                matched_pairs=sum(r["matched"] for r in sub),
            )
            for field in ("expanded_nodes", "cell_visits"):
                for p in PLANNERS:
                    line[p + "_" + field] = median(r[p + "_" + field] for r in sub)
                diffs = [r[field + "_reduction_pct"] for r in sub]
                line[field + "_reduction_pct"] = median(diffs)
                line[field + "_astar_fewer"] = sum(x > 0 for x in diffs)
                line[field + "_equal"] = sum(x == 0 for x in diffs)
            yield line


def analyze(root, replay):
    routes, samples, excluded = [], [], []
    for spec in read(root / "worlds.csv"):
        a, b, c = one_world(root, replay, spec)
        print(spec["world"], len(b), len(c), flush=True)
        routes.extend(a)
        samples.extend(b)
        excluded.extend(c)
    assert sum(r["matched"] for r in routes) + len(excluded) == len(samples) // 2
    folder = root / "metrics" / "expanded_nodes"
    write(folder, "routes.csv", routes)
    write(folder, "measured.csv", samples)
    write(folder, "summary.csv", list(summary(routes)))
    write(
        folder,
        "excluded_pairs.csv",
        excluded,
        "world family split case run dijkstra_grid astar_grid".split(),
    )
