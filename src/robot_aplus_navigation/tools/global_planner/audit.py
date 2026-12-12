"""Verify the recorded runs and compute paired route summaries."""

import csv
from itertools import groupby, zip_longest
import hashlib
import json
from statistics import median
import numpy as np


PLANNERS = ("Dijkstra", "AStar")
FAMILIES = ("open", "indoor", "narrow")


def read(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write(folder, name, rows, fields=None):
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / name
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields or list(rows[0]), lineterminator=chr(10))
        w.writeheader()
        w.writerows(rows)
    tmp.replace(path)


def check_requests(info, rows):
    cases = info["cases"]
    runs, warmup = info["runs"], info["warmup"]
    assert cases and runs >= 1 and warmup >= 0
    assert len({tuple(c["start"] + c["goal"]) for c in cases}) == len(cases)
    expected = {
        (c["name"], phase, k, p)
        for c in cases
        for p in PLANNERS
        for phase, count in [("warmup", warmup), ("measured", runs)]
        for k in range(count)
    }
    keys = {(r["case"], r["phase"], int(r["run"]), r["planner"]) for r in rows}
    assert len(rows) == len(expected) and keys == expected, info["world"]


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(root):
    folder = root / "metrics" / "baseline"
    worlds = read(root / "worlds.csv")
    routes, checks, skipped, all_samples = [], [], [], []
    for spec in worlds:
        w = spec["world"]
        src = root / "raw" / "baseline" / w
        inputs = root / "inputs" / w.split("_")[0] / w
        info = json.loads((src / "manifest.json").read_text())
        assert info["state"] == "complete" and info["world"] == w
        assert checksum(inputs / (w + ".pgm")) == spec["map_sha256"]
        assert checksum(inputs / (w + ".sdf")) == spec["sdf_sha256"]
        assert checksum(inputs / "cases.yaml") == info["cases_sha256"]
        assert "controller_server" not in info["nodes"] and "planner_server" in info["nodes"]
        assert info["scans_during_requests"] > 0 and info["clock_end"] > info["clock_start"]
        assert info["odom_samples"] > 0 and info["max_odom_distance_m"] < 0.01
        assert info["costmap_parameters"]["obstacle_layer.enabled"]
        assert info["costmap_parameters"]["obstacle_layer.scan.topic"] == "/scan"
        assert np.isfinite(np.load(src / "scan.npy")).sum() > 0
        launch = (
            (src / "launch.log")
            .read_text(errors="replace")
            .split("user interrupted with ctrl-c")[0]
        )
        assert "Entity creation successful" in launch and "Subscribed to Topics: scan" in launch
        raw = read(src / "metrics.csv")
        measured = [r for r in raw if r["phase"] == "measured"]
        check_requests(info, raw)
        runs = info["runs"]
        assert all(float(r["time_ms"]) > 0 for r in measured if r["path_valid"] == "True")
        indexed = {(r["case"], r["planner"], int(r["run"])): r for r in measured}
        split = "overlap" if spec["same_map_as"] else spec["split"]
        keys = dict(world=w, family=w.split("_")[0], split=split)
        for r in measured:
            all_samples.append(dict(**keys, **r))
        checks.append(
            dict(
                **keys,
                scans=info["scans_during_requests"],
                odom_samples=info["odom_samples"],
                max_odom_m=info["max_odom_distance_m"],
                clock_delta_s=info["clock_end"] - info["clock_start"],
                pre_request_grids=len({r["grid_hash"] for r in measured}),
                warnings=launch.count("Warning ["),
                errors=launch.count("[ERROR]"),
                valid=sum(r["path_valid"] == "True" for r in measured),
                circle_certified=sum(r["circle_ok"] == "True" for r in measured),
            )
        )
        for case in info["cases"]:
            name = case["name"]
            pairs = []
            for k in range(runs):
                d, a = [indexed[name, p, k] for p in PLANNERS]
                if d["path_valid"] != "True" or a["path_valid"] != "True":
                    reason = "invalid_path"
                elif d["grid_hash"] != a["grid_hash"]:
                    reason = "grid_changed"
                else:
                    pairs.append((d, a))
                    continue
                skipped.append(
                    dict(
                        **keys,
                        case=name,
                        run=k,
                        reason=reason,
                        dijkstra_hash=d["grid_hash"],
                        astar_hash=a["grid_hash"],
                    )
                )
            if not pairs:
                raise ValueError((w, name, "no matched samples"))
            route = dict(
                **keys,
                case=name,
                start_x=case["start"][0],
                start_y=case["start"][1],
                goal_x=case["goal"][0],
                goal_y=case["goal"][1],
                distance_m=case["direct_distance_m"],
                restricted_line=case["direct_clearance_below_025"],
                matched=len(pairs),
                first_matched_run=pairs[0][0]["run"],
            )
            for i, p in enumerate(PLANNERS):
                data = [indexed[name, p, k] for k in range(runs)]
                route[p + "_valid"] = sum(r["path_valid"] == "True" for r in data)
                route[p + "_paths"] = len({r["path_hash"] for r in data if r["path_hash"]})
                for metric in [
                    "time_ms",
                    "length_m",
                    "clearance_lb_m",
                    "latency_ms",
                    "cost_integral",
                ]:
                    route[p + "_" + metric] = median(float(v[i][metric]) for v in pairs)
            for metric in ["time_ms", "length_m"]:
                route["AStar_change_pct_" + metric] = 100 * (
                    route["AStar_" + metric] / route["Dijkstra_" + metric] - 1
                )
            routes.append(route)
    write(folder, "world_audit.csv", checks)
    write(folder, "routes.csv", routes)
    write(folder, "measured.csv", all_samples)
    write(
        folder,
        "excluded_pairs.csv",
        skipped,
        "world family split case run reason dijkstra_hash astar_hash".split(),
    )
    summary = []
    for split in ["test", "validation", "overlap", "all"]:
        for category in [*FAMILIES, "all"]:
            sub = [
                r
                for r in routes
                if split in ("all", r["split"]) and category in ("all", r["family"])
            ]
            if not sub:
                continue
            line = dict(
                split=split,
                family=category,
                worlds=len({r["world"] for r in sub}),
                routes=len(sub),
                matched_pairs=sum(r["matched"] for r in sub),
            )
            for p in PLANNERS:
                line[p + "_valid"] = sum(r[p + "_valid"] for r in sub)
                for metric in [
                    "time_ms",
                    "length_m",
                    "clearance_lb_m",
                    "latency_ms",
                    "cost_integral",
                ]:
                    line[p + "_" + metric] = median(r[p + "_" + metric] for r in sub)
            for metric in ["time_ms", "length_m"]:
                key = "AStar_change_pct_" + metric
                line[key] = median(r[key] for r in sub)
            line["AStar_faster"] = sum(r["AStar_time_ms"] < r["Dijkstra_time_ms"] for r in sub)
            summary.append(line)
    write(folder, "summary.csv", summary)
    for s in summary[:4]:
        print(s)
    print(len(skipped), "excluded pairs", sum(c["errors"] for c in checks), "runtime errors")


def key(row):
    return tuple(row[k] for k in ("case", "phase", "run", "planner"))


def check_paths(root, source):
    total = 0
    for folder in sorted((root / "raw" / source).iterdir()):
        metrics = read(folder / "metrics.csv")
        with (folder / "paths.csv").open() as stream:
            by_request = groupby(csv.DictReader(stream), key=key)
            for m, (request, rows) in zip_longest(metrics, by_request):
                assert key(m) == request
                points = []
                for i, v in enumerate(rows):
                    assert v["frame"] == "map" and int(v["i"]) == i
                    points.append([float(v["x"]), float(v["y"])])
                assert len(points) == int(m["poses"])
                arr = np.asarray(points)
                assert hashlib.sha256(arr.round(7).tobytes()).hexdigest() == m["path_hash"]
                length = np.linalg.norm(np.diff(arr, axis=0), axis=1).sum()
                assert abs(length - float(m["length_m"])) < 1e-9
                total += 1
    print(source, total, "paths checked including warm-up")
