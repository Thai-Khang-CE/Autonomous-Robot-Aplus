"""Consolidate the two datasets without treating separate runs as paired observations."""

import json
from audit import audit, read, write, check_paths
from expanded_nodes.analyze import analyze

SOURCES = ("baseline", "expanded_nodes")


def indexed(rows, fields):
    by_key = {tuple(r[k] for k in fields): r for r in rows}
    if len(by_key) != len(rows):
        raise ValueError(f"Duplicate key in {fields}")
    return by_key


def join(metrics, name, fields):
    baseline, counter = [indexed(read(metrics / s / name), fields) for s in SOURCES]
    if baseline.keys() != counter.keys():
        raise ValueError(f"Source groups do not match in {name}")
    merged = []
    for key, left in baseline.items():
        right = counter[key]
        row = dict(left)
        for field, value in right.items():
            if field in ("matched", "matched_pairs"):
                row["baseline_" + field] = row.pop(field)
                row["expanded_nodes_" + field] = value
            elif field in ("first_run", "Dijkstra_index", "AStar_index"):
                row["expanded_nodes_" + field] = value
            elif field in left and left[field] != value:
                raise ValueError(f"Inconsistent {field} in {name}: {key}")
            else:
                row[field] = value
        merged.append(row)
    return merged


def analyze_results(root, replay):
    audit(root)
    analyze(root, replay)
    for source in SOURCES:
        check_paths(root, source)
    metrics = root / "metrics"
    first = read(root / "worlds.csv")[0]["world"]
    runs = json.loads((root / "raw" / "baseline" / first / "manifest.json").read_text())["runs"]
    routes = join(metrics, "routes.csv", ("world", "case"))
    summary = join(metrics, "summary.csv", ("split", "family"))
    samples, excluded, checks = [], [], []
    for source in SOURCES:
        directory = metrics / source
        rejected = read(directory / "excluded_pairs.csv")
        bad = {(r["world"], r["case"], r["run"]) for r in rejected}
        for r in rejected:
            excluded.append(
                dict(
                    source=source,
                    world=r["world"],
                    family=r["family"],
                    split=r["split"],
                    case=r["case"],
                    run=r["run"],
                    reason=r.get("reason", "input_grid_changed"),
                    dijkstra_hash=r.get("dijkstra_hash", r.get("dijkstra_grid")),
                    astar_hash=r.get("astar_hash", r.get("astar_grid")),
                )
            )
        rows = read(directory / "measured.csv")
        indexed(rows, ("world", "case", "run", "planner"))
        if len(rows) != len(routes) * 2 * runs:
            raise ValueError(f"Incomplete run set: {source}")
        for row in rows:
            valid = str((row["world"], row["case"], row["run"]) not in bad)
            if row.get("matched", valid) != valid:
                raise ValueError("Pair filter mismatch")
            row["matched"] = valid
            samples.append(dict(source=source, **row))
        for item in read(metrics / "baseline" / "world_audit.csv"):
            if source == "baseline":
                checks.append(dict(source=source, **item))
            else:
                folder = root / "raw" / source / item["world"]
                manifest = json.loads((folder / "manifest.json").read_text())
                log = (
                    (folder / "launch.log")
                    .read_text(errors="replace")
                    .split("user interrupted with ctrl-c")[0]
                )
                checks.append(
                    dict(
                        source=source,
                        world=item["world"],
                        family=item["family"],
                        split=item["split"],
                        scans=manifest["scans_during_requests"],
                        odom_samples=manifest["odom_samples"],
                        max_odom_m=manifest["max_odom_distance_m"],
                        clock_delta_s=manifest["clock_end"] - manifest["clock_start"],
                        valid=sum(r["world"] == item["world"] for r in rows),
                        warnings=log.count("Warning ["),
                        errors=log.count("[ERROR]"),
                    )
                )
    for name, data in [
        ("routes", routes),
        ("summary", summary),
        ("measured", samples),
        ("excluded_pairs", excluded),
        ("world_audit", checks),
    ]:
        fields = list(dict.fromkeys(key for row in data for key in row))
        if name == "excluded_pairs" and not fields:
            fields = "source world family split case run reason dijkstra_hash astar_hash".split()
        write(metrics, name + ".csv", data, fields)
        print(name, len(data))
