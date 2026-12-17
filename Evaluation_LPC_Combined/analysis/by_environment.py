from pathlib import Path
import csv, itertools, json
from collections import Counter, defaultdict
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

root = Path(__file__).resolve().parents[1]
output = Path(__file__).resolve().parent
data = root / "metrics/combined840"

def read(name):
    with (data / name).open() as file:
        return list(csv.DictReader(file))

def write(name, rows):
    with (output / name).open("w") as file:
        writer = csv.DictWriter(file, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

def key(row):
    return row["route"], row["mode"]

rows = read("trials.csv")
motion = {key(row): row for row in read("smoothness.csv")}
routes = defaultdict(dict)
modes = ["dwb", "mppi", "rpp"]
families = ["indoor", "narrow", "open"]
for row in rows:
    row.update({k:motion[key(row)][k] for k in ("spin_s", "small_s", "wide_s", "common")})
    routes[row["route"]][row["mode"]] = row
assert len(rows) == 840 and len(routes) == 280
for trio in routes.values():
    assert set(trio) == set(modes)
    assert len({tuple(r[k] for k in ("seed", "path_sha256", "timeout", "start", "goal"))
                for r in trio.values()}) == 1
    assert all((r["common"] == "1") == all(x["outcome"] == "success" for x in trio.values())
               for r in trio.values())

fields = ("elapsed", "goal_cm", "yaw_deg", "rmse_cm", "actual_jerk_rms",
          "actual_angular_jerk_rms", "cpu_pct", "spin_s", "gap_min_cm",
          "amcl_rmse_cm", "length_ratio", "rtf", "avg_mps")
rng = np.random.default_rng(84016)
stats, effects, outcomes = [], [], []
for family in families:
    trios = [r for r in routes.values() if r["dwb"]["family"] == family]
    common = [r for r in trios if r["dwb"]["common"] == "1"]
    worlds = sorted({r["dwb"]["world"] for r in trios})
    print(family, "worlds", len(worlds), "common", len(common), "routes", len(trios))
    length = np.array([float(t["dwb"]["length_ref"]) for t in trios])
    print("path_length", np.mean(length), np.median(length), np.percentile(length, 95))
    for mode in modes:
        group = [t[mode] for t in trios]
        shared = [t[mode] for t in common]
        counts = Counter(r["outcome"] for r in group)
        strict = sum(r["outcome"] == "success" and float(r["goal_cm"]) <= 5 and
                     abs(float(r["yaw_rad"])) <= .08 for r in group)
        diagnostics = dict(near=sum(int(r["near"]) for r in group),
                           min_gap=min(float(r["gap_min_cm"]) for r in group),
                           misses=sum(int(r["misses"]) for r in group),
                           warned=sum(int(r["misses"])>0 for r in group),
                           wide_total=sum(float(r["wide_s"]) for r in group),
                           small_total=sum(float(r["small_s"]) for r in group))
        print(mode, counts, "strict",strict,diagnostics)
        outcomes.append(dict(environment=family, controller=mode, trials=len(group),
                             common_routes=len(shared), success=counts["success"], strict=strict,
                             stuck=counts["stuck"], timeout=counts["timeout"],
                             contacts=sum(int(r["contacts"]) for r in group), **diagnostics))
        for field in fields:
            values = np.array([float(r[field]) for r in shared])
            stats.append(dict(environment=family, controller=mode, metric=field, n=len(values),
                              mean=values.mean(), median=np.median(values), p95=np.percentile(values,95)))
        print("means", {k:round(np.mean([float(r[k]) for r in shared]),3) for k in fields})
    for a,b in itertools.combinations(modes,2):
        for field in ("success","strict",*fields):
            pool = trios if field in ("success","strict") else common
            blocks = defaultdict(list)
            def value(row):
                if field == "success": return int(row["outcome"] == "success")
                if field == "strict": return int(row["outcome"] == "success" and
                    float(row["goal_cm"]) <= 5 and abs(float(row["yaw_rad"]))<=.08)
                return float(row[field])
            for r in pool:
                blocks[r[a]["world"]].append(value(r[a])-value(r[b]))
            buckets = list(blocks.values())
            draws = rng.integers(0,len(buckets),(10000,len(buckets)))
            sims = np.array([sum(x) for x in buckets])[draws].sum(1) / np.array([len(x) for x in buckets])[draws].sum(1)
            low,high = np.quantile(sims,[.025,.975])
            effects.append(dict(environment=family,metric=field,a=a,b=b,n=len(pool),
                worlds=len(buckets),difference=sum(sum(v) for v in buckets)/len(pool),ci_low=low,ci_high=high))
write("environment_outcomes.csv",outcomes)
write("environment_metrics.csv",stats)
write("environment_paired.csv",effects)

labels = {"dwb":"DWB V3C-E","mppi":"MPPI","rpp":"RPP V2"}
colors = ["#16519E","#B44D18","#00846D"]
fig, axes = plt.subplots(2,3,figsize=(13.3,7.4),layout=None)
titles = [("elapsed","Completion time (s)"),("rmse_cm","Path RMSE (cm)"),
          ("goal_cm","Final position error (cm)"),("yaw_deg","Final yaw error (°)"),
          ("actual_jerk_rms","Linear jerk RMS (m/s³)"),("cpu_pct","CPU (% of one core)")]
axes = axes.ravel()
for ax, (field,title) in zip(axes,titles):
    for i,mode in enumerate(modes):
        values = [next(x["mean"] for x in stats if x["environment"]==env and x["controller"]==mode and x["metric"]==field) for env in families]
        bars = ax.bar(np.arange(3)+(i-1)*.24,values,.22,color=colors[i],label=labels[mode])
        ax.bar_label(bars,fmt="%.1f" if field in ("elapsed","cpu_pct") else "%.2f",fontsize=8,padding=2)
    ax.set_title(title,loc="left",fontweight="bold")
    ax.set_xticks(range(3),[f.title() for f in families])
    ax.set_ylim(0,ax.get_ylim()[1]*1.16)
    ax.spines[["right","top"]].set_visible(False)
    ax.set_axisbelow(True)
    ax.grid(axis="y",alpha=.18)
fig.suptitle("Controller performance by environment",fontweight="bold",fontsize=16)
handles, lab = axes[0].get_legend_handles_labels()
fig.subplots_adjust(left=.065,right=.99,bottom=.13,top=.88,wspace=.28,hspace=.38)
fig.legend(handles,lab,loc="lower center",ncol=3,frameon=False)
for suffix in ("pdf","png"):
    fig.savefig(output/("environment_comparison."+suffix),dpi=190)
