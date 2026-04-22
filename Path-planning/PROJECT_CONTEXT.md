# Project Context — Traversability-Aware APF Navigation
*Last updated: 2026-04-22*

---

## 1. What This Project Is

An IEEE conference paper on robot navigation through narrow corridors.
The core claim: a **Traversability-Aware APF** outperforms Classical APF and DWA in narrow/unknown-width corridors by estimating passage width and switching Q* (repulsion radius) and η (repulsion strength) accordingly.

---

## 2. Hardware

| Component | Spec |
|---|---|
| Robot | Yahboom ROSMASTER R2 (4-wheel Ackermann steering) |
| Computer | NVIDIA Jetson Orin NX |
| LiDAR | YDLIDAR TG30 — 2D, 15 Hz scan rate, 20K sample/s |
| Control | Python 3, NO ROS 2 — bare serial via Rosmaster_Lib |
| Steering | Single servo (PWM) — 0°=hard left, 90°=straight, 180°=hard right |
| Motors | 4-wheel drive — `bot.set_motor(0, speed, 0, speed)` |
| Robot width | 0.19 m (half-width = 0.095 m) |

**LiDAR angle convention**: `angle = 180°` = robot forward (+Y in world frame).
Angles `105°–255°` = the forward cone used for corridor sensing.

**Two USB devices on the Jetson**:
- `/dev/ttyUSB0` or similar, vendor `10c4` (Silicon Labs CP2102) = YDLidar TG30
- The other USB, vendor `1a86` (CH340) = Rosmaster base controller

---

## 3. File Map

```
Path-planning/
├── traversability_runner.py   ← PROPOSED METHOD (main contribution)
├── original_apf.py            ← Baseline 1: Classical APF (fixed Q*)
├── dwa_runner.py              ← Baseline 2: DWA planner
├── apf.py                     ← Shared APF math (attractive + repulsive)
├── metrics_recorder.py        ← Passive metrics logger (shared by all 3)
├── metrics_log.csv            ← Fresh CSV (archived old on 2026-04-21)
├── analyse_results.py         ← Post-experiment bar chart + summary
├── scan_plot.py               ← LiDAR scan → PNG visualiser (diagnostic)
├── test_log_estimation.py     ← LoG width estimator tester (diagnostic)
├── CHANGES.md                 ← Dated parameter change log
├── deadreckoning.py           ← Odometry utilities
├── viz_server.py / viz_plot.py← Live telemetry display
└── Archive/
    ├── narrow.py              ← LoG edge detector + get_scan_data()
    └── ydlidar_width.py       ← Original simple corner-detector (superseded)
```

---

## 4. How the Proposed Method Works

### APF Core (`apf.py`)
- **Attractive force**: pulls robot toward goal, capped at `d_star_goal=0.8m`
- **Repulsive force**: pushes robot away from any obstacle within `Q*` metres
- DBSCAN clusters raw LiDAR points → picks closest point per cluster → `repulsive_formal()`
- Output: resultant vector → magnitude (motor speed, clamped 0–35) + angle → servo

### Traversability Switch (`traversability_runner.py`)
```
estimate_corridor_width(scan)
    → collect points in ±35° forward window (145°–215°)
    → DBSCAN cluster in Cartesian space (eps=0.15m, min_samples=3)
    → nearest cluster per side = corridor entrance walls
    → entrance width  : trimmed mean (Law of Cosines + Chord + Cartesian) on cluster centroids
    → bottleneck width: trimmed mean on furthest-forward (max y_robot) point per cluster
    → final width = min(entrance, bottleneck)
    → rolling average over 10 samples

get_effective_params(width)
    → width > TRAVERSE_THRESHOLD (0.24 m):  Q*=0.20m, η=2   (WIDE mode)
    → width ≤ TRAVERSE_THRESHOLD:           Q*=0.35m, η=9   (NARROW mode)
    → once NARROW fires, LATCHED for rest of trial
```

### Parameter Values (current)
| Parameter | Value | Meaning |
|---|---|---|
| `Q_STAR_WIDE` | 0.20 m | Repulsion radius in traversable corridors |
| `Q_STAR_NARROW` | 0.35 m | Repulsion radius in blocked/narrow corridors |
| `ETA_WIDE` | 2 | Repulsion strength in traversable corridors |
| `ETA_NARROW` | 9 | Repulsion strength in narrow/blocked corridors |
| `TRAVERSE_THRESHOLD` | 0.24 m | Paper value: robot_width + 0.05m |
| `DBSCAN_EPS` | 0.15 m | Cluster radius for wall detection |
| `DBSCAN_MIN_PTS` | 3 | Min points per cluster |
| `ANGLE_HALF_WIN` | 35.0° | ±35° detection window around forward |
| `ROBOT_WIDTH_M` | 0.19 m | Physical robot width |
| `SAFETY_MARGIN` | 0.05 m | Paper's 5cm buffer |

**TRAVERSE_THRESHOLD restored to paper's 0.24 m** (was 0.40 m as LoG workaround).
DBSCAN bottleneck method measured +0.4% error on parallel_50cm — accurate enough to use paper threshold directly.

---

## 5. The Core Problem We Are Investigating

### Problem Statement
The robot starts **100 cm from the corridor entrance**. Before entering, we need to estimate whether the corridor is wide enough to traverse.

### What We Know Works (from experiments)
- LoG width estimator works correctly **inside** the corridor (0–50 cm from entrance) — this is what the paper validated
- **Classical APF** with η=9 makes more forward progress through narrow/converging corridors than traversability APF because oscillating servo still moves the robot forward
- Min-range-per-side detection correctly identifies corridor entrance walls from 100 cm outside

### What Does NOT Work
**LoG from 100 cm outside the corridor entrance is fundamentally broken:**
- Corridor entrance walls are only 1–2 LiDAR samples wide at 1 m distance
- Gaussian smoothing (even σ=0.5) merges these thin features into noise
- Room walls at ~156° and ~201° always produce larger depth transitions → LoG selects them, not the corridor walls
- Increasing σ (tried 2.0, 3.0) makes it WORSE — creates MORE false zero-crossings
- This is a geometry constraint, not a tuning problem. Confirmed across 87+ scans.

**Reference test run (test_log_estimation.py, 4 iterations):**
- Run 1 (threshold=0.05, no window): 59 edges/scan, +236% width error
- Run 2 (threshold=0.5, no window): 5.2 edges/scan, +226% error — room walls dominate
- Run 3 (threshold=0.5, ±25° window): +170% error — left locked at 157° (room wall)
- Run 4 (nearest-range cluster): +149% error — left NEVER detected at expected 166°

### The Width Estimation Gap
| Location | LoG works? | Min-range works? |
|---|---|---|
| Inside corridor (0–50 cm) | Yes | Not tested |
| At entrance (0 cm out) | Yes | Not tested |
| 100 cm outside entrance | **NO** | **Yes** |

---

## 6. Identified Solution (Min-Range for Pre-Entry Detection)

Instead of LoG, find the **minimum-range point per side** within ±35° of forward (145°–215°):
- Left wall: minimum range in 145°–180°
- Right wall: minimum range in 180°–215°
- Width: Law of Cosines between the two min-range points

**Why it works**: corridor entrance walls are always the CLOSEST surface on each side from 1 m outside. Room walls behind them are further away. Min-range naturally selects the right feature without relying on depth transitions.

**Previous result** (scan_plot.py min-range run):
- Left wall detected at 166.66° (expected ~166°) ✓
- Width estimated at 0.707 m for 0.50 m corridor (+41% error)
- Error source: robot was off-center (not a method flaw)

---

## 7. Experiment Plan

### Corridors (tunnel = 182 cm long, robot starts 100 cm from entrance, goal at y=2.5 m)
| # | Corridor | Width | Purpose |
|---|---|---|---|
| 1 | `parallel_50cm` | 50 cm | Baseline traversable |
| 2 | `parallel_70cm` | 70 cm | Wide traversable |
| 3 | `parallel_30cm` | 30 cm | Narrow traversable |
| 4 | `converging_60to30` | 60→30 cm | Converging — robot must navigate through |
| 5 | `converging_50to20` | 50→20 cm | Impassable — robot should detect and avoid |
| 6 | `diverging_by_15` | diverging | Wide exit — should traverse easily |

### "Choose Another Way" (corridor 5)
For `converging_50to20`: the corridor narrows below robot width (0.19 m). Expected behaviour:
- Width estimate falls below threshold → NARROW mode latches → η=9, Q*=0.35m
- Strong repulsion from corridor walls pushes robot back
- Robot is 100 cm away — has open space to redirect via APF physics
- No explicit reverse command needed

### Per-Corridor Protocol
- 3 trials per planner per corridor
- Planners: `traversability_runner.py`, `original_apf.py`, `dwa_runner.py`
- Results append to `metrics_log.csv`
- Run `python analyse_results.py` after all trials

---

## 8. What We Know From the Codebase

### apf.py
- `repulsive_formal()` sums repulsion across ALL obstacle cluster representatives simultaneously — so if both corridor walls enter Q*, their forces add up (bidirectional)
- DBSCAN `eps=0.1, min_samples=5` — needs at least 5 points within 10 cm to form a cluster; sparse acrylic returns may fall below this
- `vector_to_servo()` maps result angle relative to robot heading — already heading-compensated before sending to servo
- `tunnel()` function exists but is commented out — unused

### traversability_runner.py
- Width estimation uses `get_scan_data()` from `Archive/narrow.py` — this filters to ±75° cone (105°–255°), returns per-angle average
- The latch (`_q_star_latched`) is one-way — once NARROW fires it never resets mid-trial
- LoG uses `sigma=0.5, threshold=0.05` — DIFFERENT from scan_plot.py's current `sigma=3.0, threshold=0.5`
- Both Q* and η switch together (paper Eq. 5)

### narrow.py (Archive)
- `get_scan_data()` re-runs the scan loop internally — **double-scanning** issue: traversability_runner.py calls `laser.doProcessSimple(scan)` once then passes the same scan object to `get_scan_data()` which iterates `scan.points` again — this is fine since it reads the already-captured scan object
- `compute_log_edge_detection()` default `sigma=1.1, threshold=0.05`

### metrics_recorder.py
- Tracks: success, time_to_goal, oscillation_count (servo reversals), stall_count, min_clearance_cm
- `oscillation_count` increments when servo direction reverses — APF oscillation signature
- All three runners write to same CSV format

---

## 9. Open Questions / Next Steps

1. **TRAVERSE_THRESHOLD validation on other corridors**: Confirmed 0.24m correct for parallel_50cm. Need to verify DBSCAN bottleneck readings for parallel_30cm (~0.30m expected → > 0.24m → WIDE ✓), parallel_20cm (~0.20m expected → < 0.24m → NARROW ✓), and converging corridors before running full trials.

2. **Acrylic corridor walls**: If walls are reflective/transparent to LiDAR IR, DBSCAN may not form clusters (< 3 points with DBSCAN_MIN_PTS=3) → no clusters found → `_last_width` returned → stale estimate. Always use brown paper covering on acrylic.

3. **Experiment validation sequence**: Run `python scan_plot.py --out scan_plot_<corridor>.png` at start position for each corridor before full trials — verify entrance/bottleneck readings are sensible.

4. **DBSCAN on converging corridors**: Bottleneck method picks max-y point per cluster. In a converging corridor the max-y point is the narrow end. This is the intended behaviour — needs real-world validation.

---

## 10. Key Numbers to Remember

| Thing | Value |
|---|---|
| Robot width | 0.19 m |
| Robot half-width | 0.095 m |
| Paper traversability threshold | robot_width + 0.05 = 0.24 m |
| Actual TRAVERSE_THRESHOLD in code | 0.40 m (raised due to LoG overestimate) |
| LoG overestimate for 30 cm corridor | 0.28–0.38 m (measured) |
| Min-range error for 50 cm corridor | +41% (0.707 m estimated vs 0.50 m actual — off-center robot) |
| Tunnel length | 182 cm |
| Robot start distance from entrance | 100 cm |
| Goal position | y = 2.5 m |
| LiDAR forward cone | 105°–255° (±75° around 180°) |
| Window used for wall detection | 145°–215° (±35° around 180°) |
| LiDAR sample rate | 20K/s at 15 Hz → ~1333 points/scan |
