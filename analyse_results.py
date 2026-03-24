"""
analyse_results.py
------------------
Standalone post-experiment analysis.  No ROS or hardware required.

Reads metrics_log.csv and produces:
  1. Terminal summary table grouped by planner
  2. results_figure.png  — 4-subplot bar chart
  3. results_summary.txt — numbers formatted for paper tables

Usage:
    python analyse_results.py
    python analyse_results.py --input metrics_log.csv --output results_figure.png
"""

import argparse
import csv
import os
from collections import defaultdict

# matplotlib is optional; if absent, the chart is skipped and a warning printed
try:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _HAS_MPL = True
except ImportError:
    _HAS_MPL = False

# ── CLI ───────────────────────────────────────────────────────────────────
_parser = argparse.ArgumentParser()
_parser.add_argument("--input",  default="metrics_log.csv",  help="Input CSV file")
_parser.add_argument("--output", default="results_figure.png", help="Output figure path")
_args = _parser.parse_args()

# ── Planner display order and colours ────────────────────────────────────
PLANNER_ORDER = ["classical_apf", "dwa", "traversability_apf"]
PLANNER_LABEL = {
    "classical_apf":      "Classical APF",
    "dwa":                "DWA",
    "traversability_apf": "Traversability APF\n(Proposed)",
}
PLANNER_COLOR = {
    "classical_apf":      "#d62728",   # red
    "dwa":                "#ff7f0e",   # orange
    "traversability_apf": "#2ca02c",   # green
}

# ── Load CSV ──────────────────────────────────────────────────────────────
if not os.path.isfile(_args.input):
    print(f"[error] Input file not found: {_args.input}")
    raise SystemExit(1)

rows = []
with open(_args.input, newline="") as f:
    reader = csv.DictReader(f)
    if reader.fieldnames is None:
        # No header — use positional names from CLAUDE_CODE_CONTEXT
        f.seek(0)
        reader = csv.reader(f)
        for row in reader:
            if len(row) >= 8:
                rows.append({
                    "trial_id":          row[0].strip(),
                    "planner_name":      row[1].strip(),
                    "corridor_type":     row[2].strip(),
                    "success":           row[3].strip(),
                    "time_to_goal_s":    row[4].strip(),
                    "oscillation_count": row[5].strip(),
                    "stall_count":       row[6].strip(),
                    "min_clearance_cm":  row[7].strip(),
                })
    else:
        for row in reader:
            rows.append(row)

if not rows:
    print("[error] CSV is empty.")
    raise SystemExit(1)

# ── Aggregate per (planner, corridor_type) ───────────────────────────────
# Data structure: data[planner][corridor] = list of metric dicts
data = defaultdict(lambda: defaultdict(list))
for r in rows:
    planner  = r.get("planner_name", "").strip()
    corridor = r.get("corridor_type", "").strip()
    try:
        data[planner][corridor].append({
            "success":     int(r.get("success", 0)),
            "time":        float(r.get("time_to_goal_s", -1)),
            "oscillation": int(r.get("oscillation_count", 0)),
            "stall":       int(r.get("stall_count", 0)),
            "clearance":   float(r.get("min_clearance_cm", -1)),
        })
    except (ValueError, KeyError):
        pass   # skip malformed rows

all_planners  = sorted(data.keys(),
                       key=lambda p: PLANNER_ORDER.index(p)
                       if p in PLANNER_ORDER else 99)
all_corridors = sorted({c for p in data for c in data[p]})


def _safe_mean(values, exclude=lambda v: v < 0):
    """Mean of values, excluding sentinels (failed runs marked -1)."""
    valid = [v for v in values if not exclude(v)]
    return sum(valid) / len(valid) if valid else float("nan")


def _pct(values):
    return 100.0 * sum(values) / len(values) if values else float("nan")


# ── Terminal summary ──────────────────────────────────────────────────────
SEP = "=" * 72

print(f"\n{SEP}")
print("EXPERIMENT SUMMARY — Narrow Passage Traversal Under Competing Planners")
print(SEP)

# Per-planner overall summary
print(f"\n{'Planner':<25} {'Trials':>6} {'Success%':>9} {'Time(s)':>9} "
      f"{'Osc':>6} {'Stalls':>7} {'Clr(cm)':>9}")
print("-" * 72)

for planner in all_planners:
    all_trials = [m for c in data[planner].values() for m in c]
    n          = len(all_trials)
    succ_pct   = _pct([m["success"]     for m in all_trials])
    avg_time   = _safe_mean([m["time"]        for m in all_trials])
    avg_osc    = _safe_mean([m["oscillation"] for m in all_trials], exclude=lambda v: False)
    avg_stall  = _safe_mean([m["stall"]       for m in all_trials], exclude=lambda v: False)
    avg_clr    = _safe_mean([m["clearance"]   for m in all_trials])
    label      = PLANNER_LABEL.get(planner, planner)
    print(f"{label:<25} {n:>6} {succ_pct:>8.0f}% "
          f"{avg_time if not __import__('math').isnan(avg_time) else 'N/A':>9} "
          f"{avg_osc:>6.1f} {avg_stall:>7.1f} "
          f"{avg_clr if not __import__('math').isnan(avg_clr) else 'N/A':>9}")

# Per-corridor breakdown
print(f"\n\n{'Corridor':<22} {'Planner':<25} {'N':>3} {'Success%':>9} "
      f"{'Time(s)':>9} {'Osc':>6} {'Stalls':>7} {'Clr(cm)':>9}")
print("-" * 82)

for corridor in all_corridors:
    for planner in all_planners:
        trials = data[planner].get(corridor, [])
        if not trials:
            continue
        n        = len(trials)
        succ_pct = _pct([m["success"] for m in trials])
        avg_time = _safe_mean([m["time"]        for m in trials])
        avg_osc  = _safe_mean([m["oscillation"] for m in trials], exclude=lambda v: False)
        avg_stall= _safe_mean([m["stall"]       for m in trials], exclude=lambda v: False)
        avg_clr  = _safe_mean([m["clearance"]   for m in trials])
        label    = PLANNER_LABEL.get(planner, planner)
        t_str    = f"{avg_time:.1f}" if not __import__("math").isnan(avg_time) else "N/A"
        c_str    = f"{avg_clr:.1f}"  if not __import__("math").isnan(avg_clr)  else "N/A"
        print(f"{corridor:<22} {label:<25} {n:>3} {succ_pct:>8.0f}% "
              f"{t_str:>9} {avg_osc:>6.1f} {avg_stall:>7.1f} {c_str:>9}")

print(f"\n{SEP}\n")

# ── Write results_summary.txt ─────────────────────────────────────────────
summary_path = os.path.join(os.path.dirname(_args.output) or ".", "results_summary.txt")
with open(summary_path, "w") as sf:
    sf.write("Narrow Passage Traversal — Comparison Results\n")
    sf.write("=" * 60 + "\n\n")
    sf.write(f"{'Planner':<30} {'Success%':>9} {'Time(s)':>9} "
             f"{'Osc':>6} {'Stalls':>7} {'Clr(cm)':>9}\n")
    sf.write("-" * 60 + "\n")
    for planner in all_planners:
        all_trials = [m for c in data[planner].values() for m in c]
        if not all_trials:
            continue
        succ_pct  = _pct([m["success"]     for m in all_trials])
        avg_time  = _safe_mean([m["time"]        for m in all_trials])
        avg_osc   = _safe_mean([m["oscillation"] for m in all_trials], exclude=lambda v: False)
        avg_stall = _safe_mean([m["stall"]       for m in all_trials], exclude=lambda v: False)
        avg_clr   = _safe_mean([m["clearance"]   for m in all_trials])
        import math as _m
        label     = PLANNER_LABEL.get(planner, planner).replace("\n", " ")
        t_str     = f"{avg_time:.1f}" if not _m.isnan(avg_time) else "N/A"
        c_str     = f"{avg_clr:.1f}"  if not _m.isnan(avg_clr)  else "N/A"
        sf.write(f"{label:<30} {succ_pct:>8.0f}% {t_str:>9} "
                 f"{avg_osc:>6.1f} {avg_stall:>7.1f} {c_str:>9}\n")
    sf.write("\n")

    # Per-corridor table
    sf.write("\nPer-corridor breakdown\n" + "-" * 60 + "\n")
    for corridor in all_corridors:
        sf.write(f"\n  {corridor}\n")
        for planner in all_planners:
            trials = data[planner].get(corridor, [])
            if not trials:
                continue
            import math as _m
            n        = len(trials)
            succ_pct = _pct([m["success"] for m in trials])
            avg_time = _safe_mean([m["time"]        for m in trials])
            avg_osc  = _safe_mean([m["oscillation"] for m in trials], exclude=lambda v: False)
            avg_stall= _safe_mean([m["stall"]       for m in trials], exclude=lambda v: False)
            avg_clr  = _safe_mean([m["clearance"]   for m in trials])
            label    = PLANNER_LABEL.get(planner, planner).replace("\n", " ")
            t_str    = f"{avg_time:.1f}" if not _m.isnan(avg_time) else "N/A"
            c_str    = f"{avg_clr:.1f}"  if not _m.isnan(avg_clr)  else "N/A"
            sf.write(f"    {label:<28} success={succ_pct:.0f}%  "
                     f"time={t_str}s  osc={avg_osc:.1f}  "
                     f"stalls={avg_stall:.1f}  clr={c_str}cm\n")

print(f"[info] Summary written to {summary_path}")

# ── Bar chart ─────────────────────────────────────────────────────────────
if not _HAS_MPL:
    print("[warning] matplotlib not available — skipping figure generation.")
    raise SystemExit(0)

import math as _m

metrics_cfg = [
    ("success",     "Passage Success Rate (%)",     "Success Rate (%)",        False),
    ("time",        "Time to Goal (s)",              "Time (s)",                True),
    ("oscillation", "Oscillations / Stalls",         "Count",                   False),
    ("clearance",   "Minimum Clearance (cm)",        "Clearance (cm)",          True),
]

fig, axes = plt.subplots(1, 4, figsize=(16, 5))
fig.suptitle(
    "Narrow Passage Traversal: Comparison of Local Planners\n"
    "(Parallel, Converging, and Diverging Corridor Geometries)",
    fontsize=12, fontweight="bold",
)

bar_width = 0.6
planners_present = [p for p in all_planners if p in data]

for ax, (metric_key, title, ylabel, exclude_neg) in zip(axes, metrics_cfg):
    values = []
    colours = []
    labels  = []

    for planner in planners_present:
        trials = [m for c in data[planner].values() for m in c]
        if not trials:
            continue
        raw = [m[metric_key] for m in trials]
        if metric_key == "success":
            val = _pct(raw)
        elif exclude_neg:
            val = _safe_mean(raw)
        else:
            val = _safe_mean(raw, exclude=lambda v: False)

        values.append(val)
        colours.append(PLANNER_COLOR.get(planner, "#888888"))
        labels.append(PLANNER_LABEL.get(planner, planner).replace("\n", "\n"))

    x = range(len(values))
    bars = ax.bar(x, values, width=bar_width, color=colours, edgecolor="black", linewidth=0.8)

    # Value labels on bars
    for bar, val in zip(bars, values):
        if _m.isnan(val):
            continue
        ax.text(
            bar.get_x() + bar.get_width() / 2.0,
            bar.get_height() + 0.5,
            f"{val:.1f}",
            ha="center", va="bottom", fontsize=9, fontweight="bold",
        )

    ax.set_title(title, fontsize=10, fontweight="bold")
    ax.set_ylabel(ylabel, fontsize=9)
    ax.set_xticks(list(x))
    ax.set_xticklabels(labels, fontsize=8)
    ax.set_ylim(bottom=0)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.yaxis.grid(True, linestyle="--", alpha=0.5)
    ax.set_axisbelow(True)

plt.tight_layout()
plt.savefig(_args.output, dpi=150, bbox_inches="tight")
print(f"[info] Figure saved to {_args.output}")
