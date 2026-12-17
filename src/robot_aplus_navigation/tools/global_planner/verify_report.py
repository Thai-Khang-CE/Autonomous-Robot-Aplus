"""Check local report links, charts, and embedded path counts."""

import argparse
from pathlib import Path
import re
from collections import Counter, defaultdict
from statistics import median
from audit import read, PLANNERS
from html.parser import HTMLParser
import json
from xml.etree import ElementTree
from PIL import Image


class Report(HTMLParser):
    def __init__(self):
        super().__init__()
        self.links = set()
        self.ids = set()
        self.tags = Counter()

    def handle_starttag(self, tag, attrs):
        self.tags[tag] += 1
        for key, value in attrs:
            if key == "id":
                self.ids.add(value)
            if key in ("href", "src"):
                self.links.add(value)


def verify(root):
    worlds = read(root / "worlds.csv")
    manifests = [
        json.loads((root / "raw" / "baseline" / w["world"] / "manifest.json").read_text())
        for w in worlds
    ]
    runs = manifests[0]["runs"]
    assert all(m["runs"] == runs for m in manifests)
    n = sum(len(m["cases"]) for m in manifests)
    details = sum((len(m["cases"]) + 1) // 2 for m in manifests)
    report = Report()
    report.feed((root / "report.html").read_text())
    missing = [
        v
        for v in report.links
        if not (v[1:] in report.ids if v.startswith("#") else (root / v).is_file())
    ]
    assert not missing, missing
    assert (report.tags["figure"], report.tags["details"], report.tags["article"]) == (
        8,
        len(worlds),
        n,
    )
    assert (report.tags["svg"], report.tags["polyline"]) == (3 * n, 4 * n)
    print(len(report.links), "links verified")
    overview = root / "figures/overview"
    detail = root / "figures/detailed"
    for ext in ("pdf", "svg", "png"):
        files = list(detail.glob("*/*/navfn_thesis_*." + ext))
        assert len(files) == details and len({p.parent for p in files}) == len(worlds)
        main = [p for p in overview.glob("[0-9][0-9]_*." + ext) if not p.stem.endswith("_preview")]
        assert sorted(p.name[:2] for p in main) == [f"{i:02d}" for i in range(1, 9)]
        files.extend(main)
        if ext == "pdf":
            files.append(overview / "global_planners.pdf")
        for file in files:
            if ext == "svg":
                ElementTree.parse(file)
            if ext == "png":
                with Image.open(file) as image:
                    assert all(abs(d - 600) < 0.1 for d in image.info["dpi"]), file
                    image.verify()
            if ext == "pdf":
                assert file.read_bytes().rstrip().endswith(b"%%EOF")
        print(len(files), ext, "files verified")

    metrics = root / "metrics"
    fields = {
        "baseline": ("time_ms", "length_m", "clearance_lb_m", "cost_integral"),
        "expanded_nodes": ("expanded_nodes", "cell_visits"),
    }
    groups = defaultdict(dict)
    for row in read(metrics / "measured.csv"):
        assert row["phase"] == "measured"
        key = (row["world"], row["case"], row["source"])
        k = (row["planner"], int(row["run"]))
        assert k not in groups[key]
        groups[key][k] = row
        if row["source"] == "baseline":
            assert float(row["cost_integral"]) == float(row["mean_raw"]) * float(row["length_m"])
        else:
            assert int(row["expanded_nodes"]) + int(row["repeat_visits"]) == int(row["cell_visits"])
    routes = read(metrics / "routes.csv")
    assert len(routes) == n and len(groups) == 2 * n
    excluded = set()
    for r in routes:
        for source, columns in fields.items():
            samples = groups.pop((r["world"], r["case"], source))
            assert len(samples) == 2 * runs
            grid = "grid_hash" if source == "baseline" else "input_sha256"
            keep = []
            for run in range(runs):
                d, a = [samples[p, run] for p in PLANNERS]
                valid = (
                    d[grid] == a[grid]
                    and d.get("path_valid", "True") != "False"
                    and a.get("path_valid", "True") != "False"
                )
                assert d["matched"] == a["matched"] == str(valid)
                if valid:
                    keep.append(run)
                else:
                    excluded.add((source, r["world"], r["case"], str(run)))
            assert len(keep) == int(r[source + "_matched"])
            for p in PLANNERS:
                for field in columns:
                    assert float(r[p + "_" + field]) == median(
                        float(samples[p, n][field]) for n in keep
                    )
                if source == "baseline":
                    assert int(r[p + "_valid"]) == sum(
                        samples[p, n]["path_valid"] == "True" for n in range(runs)
                    )
    assert excluded == {
        (v["source"], v["world"], v["case"], v["run"]) for v in read(metrics / "excluded_pairs.csv")
    }
    for s in read(metrics / "summary.csv"):
        part = [
            r
            for r in routes
            if s["split"] in ("all", r["split"]) and s["family"] in ("all", r["family"])
        ]
        assert len(part) == int(s["routes"])
        for source, columns in fields.items():
            assert sum(int(r[source + "_matched"]) for r in part) == int(
                s[source + "_matched_pairs"]
            )
            for p in PLANNERS:
                assert int(s[p + "_valid"]) == sum(int(r[p + "_valid"]) for r in part)
                for field in columns:
                    key = p + "_" + field
                    assert float(s[key]) == median(float(r[key]) for r in part)
        for k in (
            "AStar_change_pct_time_ms",
            "expanded_nodes_reduction_pct",
            "cell_visits_reduction_pct",
        ):
            assert float(s[k]) == median(float(r[k]) for r in part)
    print(
        f"Verified {len(routes) * runs * 4:,} measurements, {len(routes)} routes, 7 metrics and",
        len(excluded),
        "excluded pairs",
    )


def normalized(file):
    """Ignore only PDF creation dates and SVG timestamps/generated identifiers."""
    content = file.read_bytes()
    if file.suffix == ".pdf":
        return re.sub(rb"/CreationDate \(D:[^)]+\)", b"/CreationDate", content)
    if file.suffix == ".svg":
        content = re.sub(rb"<dc:date>[^<>]+</dc:date>", b"", content)
        identifiers = {}

        def rename(match):
            key = match.group()
            return identifiers.setdefault(key, key[:1] + str(len(identifiers)).encode())

        return re.sub(rb"\b[mph][0-9a-f]{10}\b", rename, content)
    return content


def compare(root, reference):
    """Verify reproduction from the same raw inputs, not two independent timings."""
    for name in ("inputs", "raw", "metrics", "figures"):

        def files(base):
            return {p.relative_to(base) for p in (base / name).rglob("*") if p.is_file()}

        current, expected = files(root), files(reference)
        if not expected or current != expected:
            raise ValueError(f"File list mismatch in {name}: {current ^ expected}")
        for path in sorted(current):
            if normalized(root / path) != normalized(reference / path):
                raise ValueError(f"Contents differ: {path}")
        print(name, len(current), "files matched")
    for name in ("worlds.csv", "captions.txt", "report.html"):
        if (root / name).read_bytes() != (reference / name).read_bytes():
            raise ValueError(f"Contents differ: {name}")
    print("World index, captions and HTML matched")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument(
        "--reference", type=Path, help="Compare to a report made from the same measurements"
    )
    args = parser.parse_args()
    if not __debug__:
        parser.error("Disable Python optimization for verification")
    verify(args.input)
    if args.reference:
        compare(args.input, args.reference)
