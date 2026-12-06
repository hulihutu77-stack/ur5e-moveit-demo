#!/usr/bin/env python3
"""Plot a benchmark CSV produced by ur_demo/benchmark.py.

Usage:
    python3 plot_benchmark.py                      # newest results/benchmark_*.csv
    python3 plot_benchmark.py path/to/file.csv     # a specific file

Writes a PNG next to the CSV (same name, .png).
"""
import csv
import glob
import os
import random
import sys
from statistics import median

import matplotlib
matplotlib.use("Agg")  # no window needed, just write the file
import matplotlib.pyplot as plt

# ---- colors (validated categorical slots 1 and 2, light mode) ----
TASK_COLORS = {"free_space": "#257de0", "around_pillar": "#f47230"}
TEXT = "#191919"
TEXT_2 = "#666666"
GRID = "#e6e6e6"

HARD_TASK = "around_pillar"   # success bars of this task get value labels


def find_csv():
    if len(sys.argv) > 1:
        return sys.argv[1]
    here = os.path.dirname(os.path.abspath(__file__))
    files = sorted(glob.glob(os.path.join(here, "..", "results", "benchmark_*.csv")))
    if not files:
        sys.exit("No results/benchmark_*.csv found. Pass a CSV path as an argument.")
    return files[-1]


def load_rows(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            r["success"] = r["success"] == "True"
            r["plan_time"] = float(r["plan_time"])
            r["direct_dist"] = float(r["direct_dist"])
            r["path_length"] = float(r["path_length"]) if r["path_length"] else None
            rows.append(r)
    return rows


def ordered_unique(values):
    seen = []
    for v in values:
        if v not in seen:
            seen.append(v)
    return seen


def style_axis(ax, title):
    ax.set_title(title, loc="left", fontsize=11, color=TEXT, pad=10)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(GRID)
    ax.tick_params(colors=TEXT_2, labelsize=9, length=0)
    ax.yaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def main():
    path = find_csv()
    rows = load_rows(path)
    tasks = ordered_unique(r["task"] for r in rows)
    planners = ordered_unique(r["planner"] for r in rows)
    reps = max(int(r["rep"]) for r in rows) + 1

    def select(task, planner, only_ok=False):
        return [r for r in rows if r["task"] == task and r["planner"] == planner
                and (r["success"] or not only_ok)]

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.6))
    fig.patch.set_facecolor("white")
    x = list(range(len(planners)))
    n_tasks = len(tasks)
    width = 0.8 / n_tasks
    rng = random.Random(0)  # fixed jitter so the figure is reproducible

    # ---------- 1. success rate ----------
    ax = axes[0]
    for i, task in enumerate(tasks):
        rates = [100 * len(select(task, p, True)) / max(1, len(select(task, p)))
                 for p in planners]
        offs = [xi + (i - (n_tasks - 1) / 2) * width for xi in x]
        ax.bar(offs, rates, width=width, color=TASK_COLORS.get(task, "#999999"),
               edgecolor="white", linewidth=2, label=task)
        if task == HARD_TASK:  # label only the bars that differ
            for xo, v in zip(offs, rates):
                ax.text(xo, v + 2, f"{v:.0f}%", ha="center", va="bottom",
                        fontsize=8, color=TEXT)
    ax.set_ylim(0, 112)
    ax.set_ylabel("success rate (%)", color=TEXT_2, fontsize=9)
    style_axis(ax, f"Success rate ({reps} runs each)")

    # ---------- 2. planning time (successful plans, log scale) ----------
    ax = axes[1]
    for i, task in enumerate(tasks):
        for xi, p in zip(x, planners):
            ok = select(task, p, True)
            center = xi + (i - (n_tasks - 1) / 2) * width
            if not ok:
                continue
            xs = [center + rng.uniform(-width * 0.3, width * 0.3) for _ in ok]
            ys = [r["plan_time"] for r in ok]
            ax.scatter(xs, ys, s=18, color=TASK_COLORS.get(task, "#999999"),
                       edgecolors="white", linewidths=0.8, alpha=0.9, zorder=3)
            m = median(ys)
            ax.plot([center - width * 0.4, center + width * 0.4], [m, m],
                    color=TEXT, linewidth=2, zorder=4)
    ax.set_yscale("log")
    ax.set_ylabel("planning time (s, log scale)", color=TEXT_2, fontsize=9)
    style_axis(ax, "Planning time of successful plans (bar = median)")

    for ax in axes:
        ax.set_xticks(x)
        ax.set_xticklabels(planners, color=TEXT, fontsize=9)
        ax.set_xlim(-0.6, len(planners) - 0.4)

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncol=len(tasks), frameon=False,
               fontsize=9, labelcolor=TEXT)
    fig.suptitle("UR5e motion planner comparison (simulation, 1 obstacle)",
                 x=0.01, ha="left", fontsize=13, color=TEXT)
    fig.tight_layout(rect=(0, 0, 1, 0.93))

    out = os.path.splitext(path)[0] + ".png"
    fig.savefig(out, dpi=150)
    print(f"Saved {out}")


if __name__ == "__main__":
    main()