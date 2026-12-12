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
