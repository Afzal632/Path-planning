# Session Handoff — Path Planning Project

This file covers everything accumulated across multiple sessions so a new Claude
session can pick up immediately without re-deriving context.

---

## Hardware

- **Robot**: Rosmaster X3 (4WD Mecanum), controlled via `rosmaster` Python lib
- **LiDAR**: YDLiDAR (ydlidar Python lib), 360° scan, ±180° range
- **Steering**: single PWM servo (channel 1), 0°=full left, 90°=straight, 180°=full right
- **Robot half-width**: 0.095 m (physical), 0.19 m total width
- **Dead-reckoning**: encoder + IMU yaw integration in `deadreckoning()` inside each runner
- **Working directory**: `/home/jetson/Desktop/Senior_project/Path-planning/`
- **Run commands**: see `/home/jetson/Desktop/Senior_project/run.txt`

---

## Project Goal

Compare three planners on corridor navigation:
1. `traversability_apf` — our proposed method (traversability-aware APF)
2. `classical_apf` — baseline, standard APF with fixed parameters
3. `dwa` — baseline, Dynamic Window Approach

Corridor types tested so far:
- `parallel_50cm`, `parallel_30cm`, `parallel_70cm` — straight parallel walls
- `parallel_40cm` — narrow straight (traversability_apf succeeds; others fail)
- `converging_60to30` — walls narrow from 60cm to 30cm over ~2.5m
- `bend_130deg` — 130° interior angle bend (50° turn), 1.22m segments
- `bend_150deg` — 150° interior angle bend (30° turn), 1.22m segments (NEW — not yet run)

Results are logged to `Path-planning/metrics_log.csv`.

---

## File Map

| File | Role |
|------|------|
| `traversability_runner.py` | Proposed method — APF with traversability switch |
| `original_apf.py` | Classical APF baseline |
| `dwa_runner.py` | DWA baseline |
| `apf.py` | Shared APF math (attractive + repulsive forces, DBSCAN clustering) |
| `metrics_recorder.py` | Records per-trial CSV row (success, time, oscillations, stalls) |
| `viz_plot.py` | Live visualiser — receives UDP from runner, writes `run_log.jsonl` |
| `metrics_log.csv` | All trial results |
| `run_log.jsonl` | Per-tick telemetry from last run (written by viz_plot.py, gitignored) |
| `CHANGES.md` | Timestamped log of every parameter change with before/after/why |
| `analyse_results.py` | Prints summary table, saves `results_figure.png` |

---

## Key Code Concepts

### apf.py — shared math

```python
db = DBSCAN(eps=0.1, min_samples=5)   # clusters raw LiDAR repulsion points

def get_obstacles(repulse_cloud):
    # returns ONE closest point per DBSCAN cluster (NOT one per raw point)
    # so 400 raw points → 2-3 cluster representatives → force summed across reps

def repulsive_formal(obstacles, q_star, repulse_strength):
    # F = eta * (1/Q* - 1/d) * (1/d^2) * (r/d)   per cluster
    # (1/Q* - 1/d) is negative when d < Q* → pushes robot AWAY (correct sign)
    # forces from all clusters are SUMMED

def vector_to_servo(angle):
    # servo = 180 - angle
    # servo=0   → full left
    # servo=90  → straight
    # servo=180 → full right
```

### LiDAR filter (same in all three runners)

```python
if point_range < 0.09 or -0.7 < point_angle < 0.7:
    continue
# Excludes: points < 9cm (robot body), and ±40° dead zone directly in front/behind
# Side walls are visible; near-forward obstacles are NOT included in repulsion cloud
```

### traversability_runner.py — traversability switch

```python
Q_STAR_WIDE        = 0.20   # m — repulsion influence radius in traversable mode
Q_STAR_NARROW      = 0.35   # m — repulsion influence radius in blocked mode
ETA_WIDE           = 2      # repulsion strength in traversable mode
ETA_NARROW         = 9      # repulsion strength in blocked mode
TRAVERSE_THRESHOLD = 0.40   # m — LoG width below this → narrow-latch fires → ETA=9
                             # (raised from 0.24 on 2026-04-21 so LoG overestimates
                             #  of 0.28-0.38m for 30cm corridor fall below threshold)
_q_star_latched    = False   # one-way latch: once fired, stays at NARROW for the trial

def get_effective_params(width) -> (q_star, eta):
    if _q_star_latched:          return Q_STAR_NARROW, ETA_NARROW
    if width is None or width > TRAVERSE_THRESHOLD:
                                 return Q_STAR_WIDE,   ETA_WIDE
    _q_star_latched = True;      return Q_STAR_NARROW, ETA_NARROW
```

### LoG corridor width estimator

- Laplacian-of-Gaussian applied to LiDAR scan to detect corridor walls
- **Known issue**: consistently OVERESTIMATES width by ~50-100%
  - 30cm corridor → LoG reads 0.28–0.38m
  - 50cm corridor → LoG reads higher (exact value unknown, expected > 0.40m)
- With old TRAVERSE_THRESHOLD=0.24m: latch NEVER fired (all LoG readings above it)
- With new TRAVERSE_THRESHOLD=0.40m: latch fires in narrow sections (LoG < 0.40m)

### Waypoint system (all three runners)

```bash
--waypoints "[[x1,y1],[x2,y2]]"  # JSON array of intermediate + final goals
--timeout 45                      # seconds before marking trial as failed
```

- Goal starts at WAYPOINTS[0]. When robot comes within GOAL_THRESHOLD=0.30m, advances to next waypoint.
- Final waypoint reached → success=True, trial ends.

---

## Corridor Geometry Reference

All coordinates are dead-reckoning from robot start [0, 0], robot faces +y.

### Converging 60→30cm
- Robot drives 2.5m straight through narrowing corridor
- No waypoints needed: `python traversability_runner.py --trial 1 --corridor converging_60to30`

### 130° bend (interior 130°, turn 50° right)
- Each segment = 1.22m, 1.00m open approach before entrance
- Corner at [0, 2.22], final goal [0.93, 3.01]
- `--waypoints "[[0.0, 1.9], [0.93, 3.01]]" --timeout 45`

### 150° bend (interior 150°, turn 30° right) ← NOT YET RUN
- Each segment = 1.22m, 1.00m open approach before entrance
- Corner at [0, 2.22], final goal [0.61, 3.28]
  - x = 1.22 × sin(30°) = 0.61
  - y = 2.22 + 1.22 × cos(30°) = 3.28
- `--waypoints "[[0.0, 1.9], [0.61, 3.28]]" --timeout 45`

---

## Current Experiment Status

### Completed (clean dataset)

| Corridor | traversability_apf | classical_apf | DWA |
|----------|-------------------|---------------|-----|
| parallel_70cm | 5/5, avg 8.95s, 0 osc | 5/5, avg 9.15s, 0 osc | 5/5, avg 10.36s |
| parallel_50cm | 5/5, avg 7.77s, 1 osc | 0/5, all stall | 4/5 |
| parallel_30cm | 5/5, avg 9.78s, 0 osc | 3/5 | 2/5 |
| converging_60to30 | 5/5, avg 12.98s, 3.8 osc | 1/5 | 3/5 |

### In progress / failing

| Corridor | traversability_apf | classical_apf | DWA | Status |
|----------|-------------------|---------------|-----|--------|
| parallel_40cm | 1/6 (trials 100-105, only 105 succeeded) | — | — | needs re-run |
| bend_130deg | 0/9 (all fail, stall at y≈1.45m) | 0/5 (best: y≈1.85m, trial 100) | 0/5 | active |
| bend_150deg | not started | not started | not started | next |

### CSV excluded rows (trial IDs ≥ 100)
- `converging_60to30, traversability_apf, trial 100`: Q_STAR_WIDE was 0.085m (bug, pre-fix)
- `converging_60to30, traversability_apf, trial 101`: ETA_WIDE=9 caused 9 oscillations
- `converging_60to30, dwa, trial 100`: extra 6th trial, excluded for balance
- `bend_130deg, traversability_apf, trials 100-104`: pre-fix runs
- `bend_130deg, classical_apf, trial 100`: latest classical run (almost reached corner)

---

## Parameter Change History Summary

See `Path-planning/CHANGES.md` for full before/after/why on every change.

| Date | Parameter | Before | After | Reason |
|------|-----------|--------|-------|--------|
| 2026-04-14 | Q_STAR_WIDE | 0.085m | 0.20m | 0.085 < robot half-width, repulsion never fired in 30cm corridor |
| 2026-04-14 | η (split) | fixed=9 | ETA_WIDE=2, ETA_NARROW=9 | η=9 with Q*=0.20m caused 9 oscillations (force overwhelmed attraction) |
| 2026-04-20 | ETA_WIDE | 2 | 1 | bend_130 trial 1: 218 pts at boundary caused servo slam to 180° |
| 2026-04-20 | Q_STAR_WIDE | 0.20m | 0.25m | bend_130 trial 2: repulsion fired AFTER wall contact, not before |
| 2026-04-20 | ETA_WIDE | 1 | 0 | bend_130 trial 3: both walls inside Q*=0.25m → oscillation → stall |
| 2026-04-20 | REVERT | all bend changes | Q*=0.20m, ETA=2 | ETA=0 still failed; reverted to converging-corridor state |
| 2026-04-21 | TRAVERSE_THRESHOLD | 0.24m | 0.40m | LoG reads 0.28-0.38m for 30cm corridor; old threshold never triggered latch |

---

## Known Failure Modes

### APF oscillation in narrow corridors
Both walls inside Q* simultaneously → symmetric forces cancel when centred, but ANY
drift causes asymmetric response that overshoots → robot bounces wall-to-wall →
servo maxes at 0° or 180° → physical wall contact → motor stall.
**Fix**: lower ETA so each bounce is gentler.

### Servo lock (no recovery)
ETA_WIDE=2 produces too little force to escape once servo locks at 180°.
Robot presses against wall, 0 oscillations, immediate stall. Classical_apf (eta=9)
oscillates 9 times and gets 37cm further because strong repulsion keeps flipping servo.
**Fix**: raise TRAVERSE_THRESHOLD so ETA_NARROW=9 fires in narrow section (done 2026-04-21).

### DWA clearance check
`MIN_CLEARANCE_M = 0.12m` — DWA refuses to enter any corridor where projected
clearance < 12cm. In tight corridors (30cm wide, robot 19cm wide → 5.5cm each side)
DWA stops at entrance. Not a bug — it's the baseline's known limitation.

### LoG width overestimation
LoG consistently reads 0.28–0.38m for a 30cm physical corridor. Cause: LoG detects
wall edges at an offset. Cannot be trusted as an absolute width measurement; only
useful as a relative threshold trigger.

### Dead-reckoning position jump
When servo is at 180° (max right) for many ticks, the heading integration can produce
a large single-tick position jump (seen as ~0.3-0.5m jump in run_log). This is an
odometry artefact from rapid heading change, not physical movement.

---

## GitHub

- Repo: https://github.com/Afzal632/Path-planning
- Branch with current state: `2026-04-20`
- `run_log.jsonl` is gitignored (large, regenerated each run)
- To push new changes: work from `/home/jetson/Desktop/Senior_project/Path-planning/`
  which is already a git repo with remote set.

---

## Immediate Next Steps

1. **Run bend_130deg with new TRAVERSE_THRESHOLD=0.40m** — expect latch to fire in
   the narrow section → ETA switches to 9 → robot should oscillate (not lock) and
   make more progress. Watch `eta` field in viz_plot.
   ```bash
   cd Path-planning
   python traversability_runner.py --trial 1 --corridor bend_130deg \
       --waypoints "[[0.0, 1.9], [0.93, 3.01]]" --timeout 45
   ```

2. **Run bend_150deg** (shallower 30° turn, should be easier than 130°):
   ```bash
   python traversability_runner.py --trial 1 --corridor bend_150deg \
       --waypoints "[[0.0, 1.9], [0.61, 3.28]]" --timeout 45
   python original_apf.py --trial 1 --corridor bend_150deg \
       --waypoints "[[0.0, 1.9], [0.61, 3.28]]" --timeout 45
   python dwa_runner.py --trial 1 --corridor bend_150deg \
       --waypoints "[[0.0, 1.9], [0.61, 3.28]]" --timeout 45
   ```

3. **Analyse**: after 5 trials each, run `python analyse_results.py`

4. **If bend_130deg still failing after TRAVERSE_THRESHOLD fix**: consider raising
   TRAVERSE_THRESHOLD further to 0.50m (if LoG reads > 0.40m at the 50cm entrance).
   Check the `width` field in viz_plot during a run to see what LoG is returning.
