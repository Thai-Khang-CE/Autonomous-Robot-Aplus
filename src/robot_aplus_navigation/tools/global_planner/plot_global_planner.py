#!/usr/bin/env python3
"""Render the global-planner benchmark from two independent recorded experiments."""

import argparse
import csv
import json
import os
import re
from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from html import escape
from statistics import median
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
from matplotlib.ticker import MaxNLocator, NullLocator, PercentFormatter, StrMethodFormatter
import numpy as np

PLANNERS = ("Dijkstra", "AStar")
COLORS = ("#114D78", "#BD5213")
STYLES = ("-", (0, (4, 2)))
MARKERS = ("o", "^")


FAMILIES = ("open", "indoor", "narrow")
LABELS = ("Dijkstra", "A*")
FILLS = ("#95c7e2", "#f4bf92")
INK = "#122734"
BLOCKED = "#484f57"


def number(x):
    return f"{x:,.0f}" if x == int(x) else f"{x:,.1f}"


ENVIRONMENTS = ("Open", "Indoor", "Narrow")
STYLE = {
    "font.family": ["Liberation Serif", "DejaVu Serif"],
    "font.size": 10,
    "pdf.fonttype": 42,
    "svg.fonttype": "path",
    "axes.linewidth": 0.65,
    "xtick.major.width": 0.6,
    "ytick.major.width": 0.6,
}


def read(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def measured(path):
    with path.open(newline="") as stream:
        for row in csv.DictReader(stream):
            if row["phase"] == "measured":
                yield row


def label(case):
    return {"straight": "Straight path", "wall_detour": "Wall detour"}.get(
        case, case.replace("_", " ").capitalize()
    )


def timing(ax, cases, groups):
    times = [
        np.sort([float(r["time_ms"]) for r in groups[case, p] if r["path_valid"] == "True"])
        for case in cases
        for p in PLANNERS
    ]
    samples = np.concatenate(times)
    if not np.isfinite(samples).all() or (samples < 0).any():
        raise ValueError("Invalid planning duration")
    log = samples.min() > 0
    if log:
        ax.set_yscale("log")
        lo, hi = samples.min(), samples.max()
        span = max(np.log(hi / lo), 1.5)
        low, high = lo * np.exp(-0.22 * span), hi * np.exp(0.1 * span)
        ticks = [
            m * 10.0**k
            for k in range(int(np.floor(np.log10(low))), int(np.ceil(np.log10(high))) + 1)
            for m in (1, 2, 5)
            if low < m * 10.0**k < high
        ]
        ticks = ticks[:: max(1, int(np.ceil(len(ticks) / 7)))]
        ax.set_yticks(ticks, labels=[f"{v:g}" for v in ticks])
        ax.yaxis.set_minor_locator(NullLocator())
        ax.set_ylim(low, high)
    else:
        ax.set_ylim(0, max(0.001, samples.max() * 1.2))
    ax.set_ylabel("Planning time (ms, log scale)" if log else "Planning time (ms)")
    ax.set_xlim(-0.65, 3 * len(cases) - 1.35)
    labels = [label(c) if len(label(c)) <= 13 else f"Case {i + 1}" for i, c in enumerate(cases)]
    ax.set_xticks([0.5 + 3 * i for i in range(len(cases))], labels=labels)
    ax.tick_params(axis="x", length=0, pad=5)
    ax.grid(axis="y", lw=0.45, color="#CFD5DA")
    ax.set_axisbelow(True)
    if len(cases) == 2:
        ax.axvline(2, lw=0.55, color="#CFD5DA")
    for i, t in enumerate(times):
        k = i % 2
        x = 3 * (i // 2) + k
        c = COLORS[k]
        ax.boxplot(
            t,
            positions=[x - 0.175],
            widths=0.34,
            manage_ticks=False,
            patch_artist=True,
            showfliers=False,
            whis=1.5,
            boxprops=dict(facecolor=c + "22", edgecolor=c, lw=0.9),
            whiskerprops=dict(color=c, lw=0.9),
            capprops=dict(color=c, lw=0.9),
            medianprops=dict(color="black", lw=1.15, zorder=5),
        )
        jitter = ((np.arange(len(t)) * 0.61803399) % 1 - 0.5) * 0.29
        ax.scatter(
            x + 0.22 + jitter,
            t,
            s=6,
            marker=MARKERS[k],
            linewidths=0.48,
            facecolor="white" if k else c,
            edgecolor=c,
            alpha=0.85,
            zorder=3,
        )
        ax.annotate(
            f"{np.median(t):.3f}",
            (x, t.min() if log else t.max()),
            xytext=(0, -4 if log else 4),
            textcoords="offset points",
            ha="center",
            va="top" if log else "bottom",
            fontsize=8.6,
            color=c,
        )
    return labels


def overlay(ax, grid, meta, paths):
    x, y = meta["origin"]
    r = meta["resolution"]
    if grid.shape != (meta["height"], meta["width"]):
        raise ValueError("Occupancy and costmap dimensions differ")
    ax.set_facecolor("#F8F9FA")
    for mask, color in [(grid < 0, "#CCCFD2"), (grid > 0, "#616A72")]:
        cells = [np.asarray(rect) * r + [x, y] for rect in masks(mask)]
        ax.add_collection(
            PolyCollection(cells, facecolors=color, edgecolors="none", antialiased=False)
        )
    points = np.concatenate(paths)
    center = (points.min(axis=0) + points.max(axis=0)) / 2
    size = max(0.8, np.ptp(points, axis=0).max() * 1.48)
    for i, xy in enumerate(paths):
        step = max(1, len(xy) // 6)
        ax.plot(
            *xy.T,
            color=COLORS[i],
            lw=1.55,
            ls=STYLES[i],
            marker=MARKERS[i],
            markevery=(step // 3 + i * step // 3, step),
            mfc=COLORS[i] if not i else "white",
            ms=3.7,
            mew=0.8,
        )
    for point, text, marker in zip(paths[0][[0, -1]], ["Start", "Goal"], ["o", "D"]):
        ax.scatter(*point, s=26, marker=marker, color="black", edgecolor="white", lw=0.65, zorder=5)
        ax.annotate(
            text,
            point,
            xytext=(0, 6),
            textcoords="offset points",
            ha="center",
            bbox=dict(facecolor="white", alpha=0.85, edgecolor="none", pad=0.4),
        )
    ax.set(
        xlim=center[0] + size * np.array([-0.5, 0.5]),
        ylim=center[1] + size * np.array([-0.475, 0.475]),
        xlabel="x (m)",
        ylabel="y (m)",
        aspect="equal",
    )
    ax.xaxis.set_major_locator(MaxNLocator(4))
    ax.yaxis.set_major_locator(MaxNLocator(4))
    ax.xaxis.labelpad = 0
    ax.yaxis.labelpad = 1


def masks(mask):
    # Merge identical adjacent scan lines into rectangles for vector exports.
    edges = np.flatnonzero(np.r_[True, (mask[1:] != mask[:-1]).any(axis=1), True])
    for a, b in zip(edges, edges[1:]):
        for left, right in np.flatnonzero(np.diff(np.r_[False, mask[a], False])).reshape(-1, 2):
            yield [(left, a), (right, a), (right, b), (left, b)]


def legend(fig, lines=False):
    handles = [
        Line2D(
            [],
            [],
            lw=1.5,
            ls=STYLES[i] if lines else "none",
            color=c,
            marker=MARKERS[i],
            mfc=c if not i else "white",
            ms=5.2,
            label=LABELS[i],
        )
        for i, c in enumerate(COLORS)
    ]
    fig.legend(
        handles=handles,
        loc="upper center",
        bbox_to_anchor=(0.53, 1.01),
        ncol=2,
        frameon=False,
        handlelength=2.8 if lines else 1.0,
        columnspacing=2.2,
        fontsize=10.5,
    )


def distribution(groups, field, ylabel):
    nodes = field == "expanded_nodes"
    fig = plt.figure(figsize=(155 / 25.4, 88 / 25.4))
    ax = fig.add_axes([0.139, 0.165, 0.845, 0.70])
    legend(fig)
    all_values = np.array(
        [float(r[p + "_" + field]) for rows in groups for r in rows for p in PLANNERS]
    )
    hi = all_values.max()
    ax.set_ylim(0, hi * 1.18 if hi else 1)
    if nodes:
        ax.yaxis.set_major_formatter(StrMethodFormatter("{x:,.0f}"))
    for j, rows in enumerate(groups):
        if j:
            ax.axvline(j - 0.5, lw=0.6, color="#D4DADF")
        for i, p in enumerate(PLANNERS):
            color = COLORS[i]
            pos = j + (i - 0.5) * 0.39
            v = np.sort([float(r[p + "_" + field]) for r in rows])
            ax.boxplot(
                v,
                positions=[pos - 0.068],
                widths=0.115,
                manage_ticks=False,
                showfliers=False,
                whis=1.5,
                patch_artist=True,
                boxprops=dict(facecolor=color + "20", edgecolor=color, lw=1),
                whiskerprops=dict(color=color, lw=0.9),
                capprops=dict(color=color, lw=0.9),
                medianprops=dict(color="#141719", lw=1.25),
            )
            x = pos + 0.086 + ((np.arange(len(v)) * 0.61803399) % 1 - 0.5) * 0.105
            ax.scatter(
                x,
                v,
                s=6.3,
                marker=MARKERS[i],
                linewidths=0.5,
                edgecolors=color,
                facecolors="white" if i else color,
                alpha=0.73,
            )
            value = np.median(v)
            ax.text(
                pos,
                0.931,
                number(value) if nodes else f"{value:.3f}",
                ha="center",
                va="center",
                fontsize=10.2,
                transform=ax.get_xaxis_transform(),
                color=color,
                weight="bold",
                bbox=dict(fc="white", ec="none", pad=1.3),
            )
    ax.set_xticks(
        range(3), [f"{label}\n({len(rows)} routes)" for label, rows in zip(ENVIRONMENTS, groups)]
    )
    ax.tick_params(axis="x", length=0, pad=5)
    ax.set_xlim(-0.5, 2.5)
    ax.set_ylabel(ylabel)
    ax.yaxis.set_major_locator(MaxNLocator(6))
    ax.set_axisbelow(True)
    ax.grid(axis="y", lw=0.45, color="#CFD5DA")
    return fig


def success(groups, runs):
    fig = plt.figure(figsize=(155 / 25.4, 67 / 25.4))
    ax = fig.add_axes([0.117, 0.162, 0.85, 0.66])
    legend(fig)
    for j, rows in enumerate(groups):
        for i, p in enumerate(PLANNERS):
            n = sum(int(r[p + "_valid"]) for r in rows)
            total = runs * len(rows)
            x = j + (i - 0.5) * 0.42
            y = n / total
            ax.bar(
                x,
                y,
                width=0.375,
                facecolor=COLORS[i] + "25",
                edgecolor=COLORS[i],
                hatch="///" if i else None,
                linewidth=0.9,
            )
            ax.text(x, y + 0.033, f"{n:,}/{total:,}", ha="center", fontsize=9.3, color=COLORS[i])
    ax.set(
        xlim=(-0.5, 2.5),
        ylim=(0, 1.12),
        xticks=range(3),
        xticklabels=ENVIRONMENTS,
        ylabel="Valid path rate",
        yticks=np.arange(0, 1.01, 0.25),
    )
    ax.yaxis.set_major_formatter(PercentFormatter(1, 0))
    ax.grid(axis="y", lw=0.45, color="#CFD5DA")
    ax.set_axisbelow(True)
    return fig


def paired(groups):
    fig = plt.figure(figsize=(155 / 25.4, 85 / 25.4))
    ax = fig.add_axes([0.13, 0.17, 0.83, 0.68])
    for j, rows in enumerate(groups):
        v = np.sort([float(r["AStar_change_pct_time_ms"]) for r in rows])
        y = np.arange(1, len(v) + 1) / len(v)
        ax.step(
            v,
            y,
            where="post",
            lw=1.45,
            color=["#114D78", "#BD5213", "#297363"][j],
            ls=["-", "--", "-."][j],
            label=ENVIRONMENTS[j],
        )
    ax.set_ylim(0, 1.02)
    ax.axvline(0, color="#444444", lw=0.85)
    ax.set_ylabel("Cumulative share of routes")
    ax.set_xlabel("Change in median planning time relative to Dijkstra (%)")
    ax.yaxis.set_major_formatter(PercentFormatter(1, 0))
    ax.set_axisbelow(True)
    ax.grid(lw=0.45, color="#CFD5DA")
    ax.legend(loc="lower center", bbox_to_anchor=(0.5, 1), ncol=3, frameon=False)
    return fig


def path_maps(examples):
    fig = plt.figure(figsize=(170 / 25.4, 71 / 25.4))
    legend(fig, True)
    for i, (grid, meta, paths, _, _, _) in enumerate(examples):
        ax = fig.add_axes([0.067 + i * 0.321, 0.295, 0.28, 0.515])
        overlay(ax, grid, meta, paths)
        ax.set(xlim=(-5.5, 5.5), ylim=(-4.5, 4.9), xticks=[-4, 0, 4], yticks=[-4, 0, 4])
        ax.tick_params(labelsize=8.5, pad=2)
        ax.set_ylabel("y (m)" if not i else "", fontsize=9)
        ax.set_xlabel("x (m)", fontsize=9)
        for text in ax.texts:
            text.set_fontsize(8.2)
            x, y = text.xy
            text.set_position((0, 5 if y < 3.1 else -11))
        fig.text(
            0.207 + i * 0.321, 0.055, f"({'abc'[i]})  {ENVIRONMENTS[i]}", ha="center", weight="bold"
        )
    return fig


def search_maps(examples):
    fig = plt.figure(figsize=(155 / 25.4, 194 / 25.4))
    for j, family in enumerate(FAMILIES):
        _, _, _, grid, visits, xy = examples[j]
        for i, label in enumerate(LABELS):
            ax = fig.add_axes([0.078 + i * 0.485, 0.688 - j * 0.299, 0.406, 0.263])
            for mask, color in [(visits[i] > 0, FILLS[i]), (grid >= 253, BLOCKED)]:
                ax.add_collection(
                    PolyCollection(
                        list(masks(mask)), facecolors=color, edgecolors="none", antialiased=False
                    )
                )
            ax.plot(*xy[i].T, color=COLORS[i], lw=1.5)
            for point, marker in zip(xy[i][[0, -1]], ["o", "D"]):
                ax.scatter(
                    *point,
                    marker=marker,
                    facecolor=INK if marker == "o" else "white",
                    s=24,
                    edgecolor=INK,
                    lw=0.9,
                    zorder=4,
                )
            ax.set(xlim=(0, 100), ylim=(0, 80), aspect="equal", xticks=[], yticks=[])
            ax.set_title(
                f"{label}   ·   {np.count_nonzero(visits[i]):,} cells",
                fontsize=10,
                weight="bold",
                color=COLORS[i],
                pad=5,
            )
            if not i:
                ax.set_ylabel(family.title(), weight="bold", labelpad=7)
    handles = [Patch(fc=FILLS[i], label=LABELS[i] + " search") for i in range(2)]
    handles += [
        Patch(fc=BLOCKED, label="Blocked"),
        Line2D([], [], marker="o", ls="none", color=INK, ms=5, label="Start"),
        Line2D([], [], marker="D", ls="none", mfc="white", color=INK, ms=5, label="Goal"),
    ]
    fig.legend(
        handles=handles,
        loc="lower center",
        bbox_to_anchor=(0.52, 0.024),
        ncol=5,
        frameon=False,
        handlelength=1.2,
        handletextpad=0.45,
        columnspacing=1.2,
        fontsize=9.5,
    )
    return fig


def area(mask, color):
    d = "".join(f"M{a} {b}H{x}V{y}H{a}Z" for (a, b), _, (x, y), _ in masks(mask))
    return f'<path d="{d}" fill="{color}"/>'


def selected_paths(src, runs):
    points = defaultdict(list)
    for v in measured(src / "paths.csv"):
        if runs.get(v["case"]) == v["run"]:
            points[v["case"], v["planner"]].append((float(v["x"]), float(v["y"])))
    if any(not points[name, p] for name in runs for p in PLANNERS):
        raise ValueError(f"Missing selected paths in {src}")
    return {name: [np.asarray(points[name, p]) for p in PLANNERS] for name in runs}


def load_world(root, rows):
    """Select independently matched samples. Never join runs across experiments."""
    world = rows[0]["world"]
    base = root / "raw" / "baseline" / world
    counter = root / "raw" / "expanded_nodes" / world
    info, other = [json.loads((folder / "manifest.json").read_text()) for folder in (base, counter)]
    if (
        info["cases"] != other["cases"]
        or info["costmap"] != other["costmap"]
        or any(m["state"] != "complete" or m["world"] != world for m in (info, other))
    ):
        raise ValueError(f"Inconsistent manifests for {world}")
    meta = info["costmap"]
    selected = {r["case"]: r for r in rows}
    if len(selected) != len(rows) or set(selected) != {c["name"] for c in info["cases"]}:
        raise ValueError(f"Missing or duplicate routes in {world}")
    groups = defaultdict(list)
    by_key = {(r["case"], r["planner"], int(r["run"])): r for r in measured(base / "metrics.csv")}
    count = info["runs"]
    if len(by_key) != len(rows) * len(PLANNERS) * count:
        raise ValueError(f"Invalid measurement count for {world}")
    for case, row in selected.items():
        for n in range(count):
            pair = [by_key[case, p, n] for p in PLANNERS]
            if (
                all(v["path_valid"] == "True" for v in pair)
                and pair[0]["grid_hash"] == pair[1]["grid_hash"]
            ):
                for v in pair:
                    groups[case, v["planner"]].append(v)
        for p in PLANNERS:
            values = groups[case, p]
            if (
                not values
                or len(values) != int(row["baseline_matched"])
                or values[0]["run"] != row["first_matched_run"]
                or median(float(v["time_ms"]) for v in values) != float(row[p + "_time_ms"])
            ):
                raise ValueError(f"Outdated timing summary: {world}/{case}/{p}")
    baseline_paths = selected_paths(base, {k: r["first_matched_run"] for k, r in selected.items()})
    search_paths = selected_paths(
        counter, {k: r["expanded_nodes_first_run"] for k, r in selected.items()}
    )
    grid = np.load(base / "occupancy.npy")
    trace_rows = read(counter / "metrics.csv")
    samples = {}
    with np.load(counter / "trace.npz") as z:
        grids, visits = z["grid"], z["visits"]
        for case, row in selected.items():
            indices = [int(row["expanded_nodes_" + p + "_index"]) for p in PLANNERS]
            for idx, p in zip(indices, PLANNERS):
                v = trace_rows[idx]
                if (v["case"], v["planner"], v["phase"], v["run"]) != (
                    case,
                    p,
                    "measured",
                    row["expanded_nodes_first_run"],
                ):
                    raise ValueError(f"Misaligned trace: {world}/{case}/{p}")
            if not np.array_equal(*grids[indices]):
                raise ValueError(f"Unmatched NavFn grids: {world}/{case}")
            # Index zero lies at the center of the first raster cell in the search plot.
            xy = [(a - meta["origin"]) / meta["resolution"] + 0.5 for a in search_paths[case]]
            samples[case] = (
                grid,
                meta,
                baseline_paths[case],
                grids[indices[0]].copy(),
                visits[indices],
                xy,
            )
    return samples, groups


def save(fig, out, name, book=None):
    try:
        if book is not None:
            book.savefig(fig)
            fig.savefig(out / f"{name}_preview.png", dpi=165)
        for ext in ["pdf", "svg", "png"]:
            fig.savefig(out / f"{name}.{ext}", dpi=600)
    finally:
        plt.close(fig)


def detail(out, index, pair, sample, grouped):
    grid, meta, paths = sample[:3]
    fig = plt.figure(figsize=(155 / 25.4, 83 / 25.4))
    legend(fig, True)
    names = timing(fig.add_axes([0.105, 0.205, 0.398, 0.666]), pair, grouped)
    overlay(fig.add_axes([0.615, 0.205, 0.375, 0.666]), grid, meta, paths)
    for x, title in [(0.302, "(a)   Planning time"), (0.802, "(b)   " + names[-1])]:
        fig.text(x, 0.025, title, ha="center", va="bottom", weight="bold", fontsize=10)
    save(fig, out, f"navfn_thesis_{index:02d}")


def draw_world(job):
    root, out, rows, runs = job
    family, world = rows[0]["family"], rows[0]["world"]
    samples, grouped = load_world(root, rows)
    folder = out / "detailed" / family / world
    folder.mkdir(parents=True, exist_ok=True)
    cases = list(samples)
    with plt.rc_context({**STYLE, "font.size": 9.5}):
        for i in range(0, len(cases), 2):
            pair = cases[i : i + 2]
            detail(folder, i // 2 + 1, pair, samples[pair[-1]], grouped)
    return gallery(rows, samples, runs), samples.get(
        "route_10", samples[cases[-1]]
    ) if world == family + "_held_out_test_00" else None


FIGURES = [
    (
        "01_planning_time",
        "Planning time",
        "Each point shows the median planning time reported by the Nav2 server for one route.",
    ),
    (
        "02_path_length",
        "Path length",
        "Sum of the distances between consecutive waypoints in the map frame.",
    ),
    (
        "03_clearance",
        "Minimum clearance",
        "Lower bound on the distance from the path centerline to occupied or unknown cells and the map boundary.",
    ),
    (
        "04_valid_path_rate",
        "Valid path rate",
        "Geometric path validation across all measured baseline requests.",
    ),
    (
        "05_path_overlays",
        "Paths on the map",
        "Route 10 in test world 00 of each environment. Paths come from the first valid baseline pair with matching grids.",
    ),
    (
        "06_paired_time_change",
        "Change in planning time by route",
        "Negative values favor A*. At 0%, the vertical axis shows the fraction of routes where A* was at least as fast as Dijkstra.",
    ),
    (
        "07_expanded_nodes",
        "Expanded cells",
        "Each request counts a cell once, even when NavFn updates it repeatedly.",
    ),
    (
        "08_search_areas",
        "Search coverage",
        "Route 10 in test world 00 during the cell-counting experiment. Light shading marks processed cells. Solid lines show the paths from the same trial.",
    ),
]


def overview(out, rows, examples, runs):
    out.mkdir(parents=True, exist_ok=True)
    groups = [[r for r in rows if r["family"] == f and r["split"] == "test"] for f in FAMILIES]
    if not all(groups) or len(examples) != 3:
        raise ValueError("Expected all three environments with held-out world 00")
    maps = [examples[f] for f in FAMILIES]
    builders = [
        lambda: distribution(groups, "time_ms", "Median planning time per route (ms)"),
        lambda: distribution(groups, "length_m", "Path length (m)"),
        lambda: distribution(groups, "clearance_lb_m", "Minimum clearance lower bound (m)"),
        lambda: success(groups, runs),
        lambda: path_maps(maps),
        lambda: paired(groups),
        lambda: distribution(groups, "expanded_nodes", "Expanded nodes (unique grid cells)"),
        lambda: search_maps(maps),
    ]
    with plt.rc_context(STYLE), PdfPages(out / "global_planners.pdf") as book:
        for (name, _, _), build in zip(FIGURES, builders, strict=True):
            save(build(), out, name, book)


def map_svg(mask, paths, index=None):
    height, width = mask.shape
    content = [
        f'<svg viewBox="0 0 {width} {height}" role="img" aria-label="NavFn paths">',
        f'<g transform="translate(0 {height}) scale(1 -1)">',
    ]
    if index is not None:
        i, visited = index
        content.append(area(visited > 0, FILLS[i]))
    content.append(area(mask, BLOCKED))
    for j, points in enumerate(paths):
        color = COLORS[j if index is None else i]
        dash = "2 1" if j else "none"
        coords = " ".join(f"{x:.3f},{y:.3f}" for x, y in points)
        content.append(
            f'<polyline points="{coords}" stroke="{color}" stroke-width=".72" stroke-dasharray="{dash}" fill="none"/>'
        )
    x, y = paths[0][0]
    content.append(f'<circle cx="{x}" cy="{y}" r="1.45" fill="{INK}"/>')
    x, y = paths[0][-1]
    content.append(
        f'<path d="M{x} {y - 1.6}l1.6 1.6 -1.6 1.6 -1.6 -1.6Z" stroke="{INK}" stroke-width=".55" fill="white"/></g></svg>'
    )
    return "".join(content)


def downloads(stem):
    return " · ".join(f'<a href="{stem}.{fmt}">{fmt.upper()}</a>' for fmt in ["pdf", "svg", "png"])


def gallery(rows, samples, runs):
    first = rows[0]
    name = first["world"]
    parts = [f"<details><summary>{name}</summary>"]
    for j, r in enumerate(rows):
        key = r["case"]
        grid, meta, paths, cost, visits, xy = samples[key]
        world_paths = [(p - meta["origin"]) / meta["resolution"] for p in paths]
        stem = f"detailed/{first['family']}/{name}/navfn_thesis_{j // 2 + 1:02d}"
        parts.append(f"""<article><h4>{label(key)} &nbsp; ({r["start_x"]}, {r["start_y"]}) → ({r["goal_x"]}, {r["goal_y"]}) m</h4>
        <section><div>Baseline · Path overlay{map_svg(grid != 0, world_paths)}</div>""")
        for i, title in enumerate(LABELS):
            parts.append(
                f"<div>{title} · {np.count_nonzero(visits[i]):,} cells{map_svg(cost >= 253, [xy[i]], (i, visits[i]))}</div>"
            )
        parts.append("""</section><aside><table><tr><th>Planner</th><th>Valid paths</th><th>Time (ms)</th><th>Length (m)</th>
        <th>Clearance (m)</th><th>Cost × m</th><th>Expanded</th><th>Visits</th></tr>""")
        for p, title in zip(PLANNERS, LABELS):
            cells = "".join(
                f"<td>{float(r[p + '_' + k]):.3f}</td>"
                for k in ["time_ms", "length_m", "clearance_lb_m", "cost_integral"]
            )
            parts.append(f"""<tr><td>{title}</td><td>{r[p + "_valid"]}/{runs}</td>{cells}<td>{number(float(r[p + "_expanded_nodes"]))}</td>
            <td>{number(float(r[p + "_cell_visits"]))}</td></tr>""")
        parts.append(f"""</table></aside><p>Matched pairs in the baseline run {r["baseline_matched"]} · cell-counting run {r["expanded_nodes_matched"]} ·
        Timing plot for routes {j // 2 * 2 + 1:02d}–{min(j // 2 * 2 + 2, len(rows)):02d} &nbsp; {downloads(stem)}</p></article>""")

    return "".join(parts) + "</details>"


def dataset(root):
    rows = read(root / "metrics/routes.csv")
    worlds = defaultdict(list)
    for row in rows:
        name = row["world"]
        if (
            row["family"] not in FAMILIES
            or row["split"] not in ("test", "validation", "overlap")
            or not re.fullmatch(row["family"] + r"_(validation|held_out_test)_\d+", name)
            or not re.fullmatch(r"route_\d+", row["case"])
        ):
            raise ValueError(f"Unexpected route ID: {name}/{row['case']}")
        worlds[name].append(row)
    expected = {
        w["world"]: ("overlap" if w["same_map_as"] else w["split"])
        for w in read(root / "worlds.csv")
    }
    if set(expected) != set(worlds) or any(expected[r["world"]] != r["split"] for r in rows):
        raise ValueError("Dataset split mismatch")
    counts = {
        json.loads((root / "raw" / "baseline" / w / "manifest.json").read_text())["runs"]
        for w in worlds
    }
    if len(counts) != 1:
        raise ValueError("Expected a common run count")
    return rows, worlds, counts.pop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True, help="Evaluation_GPL directory")
    parser.add_argument("--output", type=Path, help="Figure directory (default: INPUT/figures)")
    parser.add_argument("--jobs", type=int, default=3, help="Parallel world renderers")
    parser.add_argument(
        "--overview-only", action="store_true", help="Only export the eight overview figures"
    )
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("jobs must be positive")
    root = args.input.resolve()
    out = (args.output or root / "figures").resolve()
    rows, worlds, runs = dataset(root)
    examples = {}
    pages = {}
    if args.overview_only:
        for family in FAMILIES:
            samples, _ = load_world(root, worlds[family + "_held_out_test_00"])
            examples[family] = samples.get("route_10", list(samples.values())[-1])
    else:
        jobs = [(root, out, group, runs) for group in worlds.values()]
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            for (_, _, group, _), (page, example) in zip(
                jobs, pool.map(draw_world, jobs), strict=True
            ):
                pages[group[0]["world"]] = page
                if example is not None:
                    examples[group[0]["family"]] = example
                print(f"Rendered {len(pages)}/{len(jobs)} worlds", flush=True)
    overview(out / "overview", rows, examples, runs)
    if pages:
        report(root, out, rows, pages, runs)
    print(out / "overview/global_planners.pdf")


HEADER = """<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Dijkstra and A* in Gazebo</title>
<style>
body{margin:auto;padding:3vw 5vw 8vw;max-width:1040px;color:#142c3f;font:16px/1.58 system-ui,sans-serif}
h1,h2,h3{font-family:Georgia,serif;line-height:1.24}h1{font-size:clamp(31px,4vw,49px);margin:16px 0}
h2{margin-top:2em;border-top:2px solid #143d55;padding-top:14px}h3{font-size:23px}
a{color:#065e91;text-underline-offset:3px}p{max-width:870px}
small{color:#426379;font-weight:600;letter-spacing:.06em}nav{display:flex;gap:20px;flex-wrap:wrap}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
td,th{border-bottom:1px solid #ccd6dd;text-align:right;padding:9px 6px}th{background:#edf3f7}
td:first-child,th:first-child{text-align:left}img{display:block;width:100%;max-width:765px;margin:18px auto}
figure{margin:26px 0 44px;break-inside:avoid}figcaption{max-width:820px;margin:auto;color:#344f62}
details{border-top:1px solid #ccd6dd;padding:9px 0}summary{font-weight:600;cursor:pointer}
section{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,245px),1fr));gap:20px}
article{padding:16px;background:#f5f8fa;font-size:14px;break-inside:avoid}
article svg{display:block;width:100%;background:white}article th{background:#e6eff3}
article p{margin:5px 0}aside{overflow:auto}.d{color:#114D78}.a{color:#ab440a}
@media print{nav,details:not([open]){display:none}body{font-size:12px}figure{page-break-inside:avoid}}
</style><body>
<small>ROBOT APLUS &nbsp; / &nbsp; GAZEBO HARMONIC &nbsp; / &nbsp; NAV2 NAVFN 1.3.14</small>
<h1>Dijkstra and A* across three environments</h1>
"""


def report(root, out, rows, pages, runs):
    home = root if out == root / "figures" else out
    prefix = "figures/" if home == root else ""
    metrics = escape(os.path.relpath(root / "metrics", home))
    captions = escape(os.path.relpath(root / "captions.txt", home))
    summaries = [r for r in read(root / "metrics/summary.csv") if r["split"] == "test"]
    total = next(r for r in summaries if r["family"] == "all")
    n = int(total["routes"])
    if n != sum(r["split"] == "test" for r in rows):
        raise ValueError("Unexpected number of test routes")
    items = [
        HEADER,
        f"""<nav><a href="#results">Results</a><a href="#charts">8 overview figures</a>
    <a href="#maps">Browse {len(rows)} routes</a><a href="#method">Methods</a>
    <a href="{prefix}overview/global_planners.pdf">Download figures as PDF</a></nav>
    <h2 id="results">{total["worlds"]} test worlds · {n} routes</h2>
    <p>A* planned faster on <b>{total["AStar_faster"]}/{n} routes</b>
    and expanded fewer cells on <b>{total["expanded_nodes_astar_fewer"]}/{n} routes</b>.
    Separate experiments measured the two metrics on the same start and goal pairs.</p>
    <aside><table><tr><th>Environment</th><th>Routes</th><th>Dijkstra (ms)</th><th>A* (ms)</th>
    <th>Δ time</th><th>Dijkstra (cells)</th><th>A* (cells)</th><th>Δ cells</th></tr>""",
    ]
    for s in summaries:
        items.append(f"""<tr><td>{s["family"].title()}</td><td>{s["routes"]}</td>
        <td>{float(s["Dijkstra_time_ms"]):.3f}</td><td>{float(s["AStar_time_ms"]):.3f}</td>
        <td>{float(s["AStar_change_pct_time_ms"]):+.1f}%</td>
        <td>{number(float(s["Dijkstra_expanded_nodes"]))}</td><td>{number(float(s["AStar_expanded_nodes"]))}</td>
        <td>{-float(s["expanded_nodes_reduction_pct"]):+.1f}%</td></tr>""")
    items.append("""</table></aside><p>The table shows medians across routes. For each route, we calculate
    100 × (A* / Dijkstra − 1) before taking the median. Negative values indicate less time or fewer cells for A*.</p><nav>""")
    for name, title in [
        ("summary", "Summary"),
        ("routes", "Routes"),
        ("measured", "Trials"),
        ("excluded_pairs", "Excluded pairs"),
        ("world_audit", "Gazebo audit"),
    ]:
        items.append(f'<a href="{metrics}/{name}.csv">{title} CSV</a>')
    items.append(f"""<a href="{captions}">Figure captions</a></nav>
    <h2 id="charts">Overview figures</h2>
    <p>In Figures 1–3 and 7, boxes span the first to third quartiles. The center line marks the median.
    Whiskers extend to the most extreme observations within 1.5 interquartile ranges of the box. Each marker represents one route.</p>""")
    spec = json.loads((root / "raw" / "baseline" / rows[0]["world"] / "manifest.json").read_text())
    jobs = spec.get("jobs", 3)
    warmup = spec["warmup"]
    selected = min(10, len(spec["cases"]))
    for i, (name, title, desc) in enumerate(FIGURES, 1):
        desc = desc.replace("Route 10", f"Route {selected:02d}")
        stem = prefix + "overview/" + name
        items.append(
            f'<figure><h3>{i}. {title}</h3><img src="{stem}_preview.png" alt="{title}"><figcaption>{desc} &nbsp; {downloads(stem)}</figcaption></figure>'
        )
    items.append("""<h2 id="maps">Route details</h2>
    <p>Open a world to view paths, search coverage and metrics. Each image uses the first grid-matched pair
    in its experiment. Valid paths include all baseline measurements. Other metrics use medians of matched pairs.
    Circles mark starts and diamonds mark goals. Coordinates are in meters.</p>""")
    for split, title in [
        ("test", "Test"),
        ("validation", "Validation"),
        ("overlap", "Validation overlap"),
    ]:
        items.append(f"<h3>{title}</h3>")
        for name in sorted({r["world"] for r in rows if r["split"] == split}):
            items.append(pages[name].replace('href="detailed/', f'href="{prefix}detailed/'))
    items.append(f"""<h2 id="method">Methods and limitations</h2>
    <p>NavFn 1.3.14 ran with the robot stationary at the Gazebo origin. The LiDAR observed the scene from that point.
    ComputePathToPose received each start and goal directly. The experiment evaluated global planning only, with no local controller.</p>
    <p>Each planner ran {warmup} warm-up and {runs} measured requests per route. Each experiment included {n * runs:,} test pairs.
    The baseline used {int(total["baseline_matched_pairs"]):,} pairs with identical hashes for the latest ROS grid before each request.
    That grid may differ from the internal grid NavFn used during planning.
    The cell-counting experiment used {int(total["expanded_nodes_matched_pairs"]):,} pairs with matching internal NavFn grids.
    The valid path rate includes all measured baseline requests.</p>
    <p>Timing uses Nav2 planning_time and depends on host load with {jobs} simulation workers.
    Integrated cost approximates the distance integral of raw costmap values along the path. NavFn uses a separate internal potential.
    Expanded counts distinct cells. Visits includes repeated processing.</p></body></html>""")
    html = chr(10).join(items)
    (home / "report.html").write_text(html, encoding="utf-8")
    if home == root:
        write_captions(root, rows, runs, total, selected, jobs, warmup)


def write_captions(root, rows, runs, total, selected, jobs, warmup):
    counts = sorted({int(row["baseline_matched"]) for row in rows if row["split"] == "test"})
    matched = (
        " or ".join(map(str, counts)) if len(counts) <= 2 else f"{min(counts)} to {max(counts)}"
    )
    template = (
        "1. Global planning time by environment. Each point represents the median Nav2 "
        "planning time for one start–goal pair, based on {matched} matched requests per "
        "planner. Boxes span the interquartile range (IQR), horizontal lines mark medians, "
        "and whiskers extend to the most extreme observations within 1.5 IQR of the "
        "quartiles. Numbers above each group denote medians across routes.\n"
        "\n"
        "2. Global path length by environment. Each point is the median polyline length for "
        "one start–goal pair. Boxes and labels follow the conventions in Figure 1. Both "
        "planners were evaluated on the same routes.\n"
        "\n"
        "3. Lower bound on minimum path clearance by environment. Each point is the "
        "route-level median of the estimated minimum distance from the path centerline to "
        "occupied cells, unknown cells, or the map boundary. The robot radius has not been "
        "subtracted.\n"
        "\n"
        "4. Valid path rate by environment. Counts above the bars show valid global paths "
        "divided by all measured planning requests. All endpoints were sampled from "
        "connected free space. This metric does not measure physical goal attainment.\n"
        "\n"
        "5. Dijkstra and A* paths on representative Gazebo occupancy maps. Panels (a), (b), "
        "and (c) show route {selected:02d} in held-out world 00 of the open, indoor, and "
        "narrow families, respectively. The first valid pair with matching pre-request grid "
        "hashes is shown at equal spatial scale.\n"
        "\n"
        "6. Empirical cumulative distributions of relative planning time changes. For each "
        "route, the percentage change equals 100 times the ratio of median A* time to "
        "median Dijkstra time minus 100. Negative values indicate shorter planning times "
        "for A*.\n"
        "\n"
        "Protocol for Figures 1–6. Nav2 NavFn 1.3.14 was evaluated with a stationary Gazebo "
        "robot using {routes} start–goal pairs on {worlds} held-out maps. Each planner "
        "received {warmup} and {runs} measured requests per route. Of {pairs:,} measured "
        "pairs, {kept:,} had matching pre-request costmap hashes. All requests were "
        "included in the validity analysis. Planning times reflect {concurrency} on the "
        "same host. No local controller was active.\n"
        "\n"
        "Figure 7. Unique grid cells processed by NavFn during Dijkstra and A* propagation. "
        "Each marker represents a route-level median over paired requests with identical "
        "input grids. The boxes span the interquartile range (IQR), the central lines show "
        "medians, and whiskers extend to the most extreme observations within 1.5 IQR of "
        "the quartiles. Numbers above the boxes are medians across routes. The held-out set "
        "comprises {routes} routes on {worlds} maps.\n"
        "\n"
        "Figure 8. NavFn search areas for route {selected:02d} on held-out map 00 in each "
        "environment. The left and right columns show Dijkstra and A*, respectively. "
        "Shading indicates unique cells processed during propagation. Dark gray represents "
        "blocked cells, and solid lines show the resulting paths. Circles mark starts and "
        "diamonds mark goals. Each row shows the first matched pair of measured requests on "
        "a 100 × 80 grid with 0.1 m cells.\n"
        "\n"
        "Measurement protocol. An expanded node is a distinct cell index passed to NavFn's "
        "updateCell or updateCellAstar during a planning request. Repeated processing of "
        "the same cell counts once in the expansion metric and multiple times in the "
        "cell-visit metric. Initializing the source alone does not count as processing it. "
        "The two algorithms were run in a separate instrumented experiment using the "
        "original start and goal coordinates. Timing results from this experiment were "
        "excluded from the baseline timing analysis.\n"
    )
    text = template.format(
        matched=matched,
        selected=selected,
        routes=int(total["routes"]),
        worlds=int(total["worlds"]),
        warmup="one warm-up" if warmup == 1 else f"{warmup} warm-ups",
        runs=runs,
        pairs=int(total["routes"]) * runs,
        kept=int(total["baseline_matched_pairs"]),
        concurrency="three concurrent simulation instances"
        if jobs == 3
        else (
            "one simulation instance" if jobs == 1 else f"{jobs} concurrent simulation instances"
        ),
    )
    (root / "captions.txt").write_text(text, encoding="utf-8")


if __name__ == "__main__":
    main()
