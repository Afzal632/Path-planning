# Next Steps — Traversability-Aware APF

## Current State of the Code

| File | Status | Purpose |
|---|---|---|
| `remote_slam.py` | Working | Classical APF baseline — runs on robot as-is |
| `apf.py` | Working | APF math library (attractive + repulsive forces, DBSCAN) |
| `Archive/narrow.py` | Working standalone | Corridor width estimator via LoG edge detection |
| `traversability_runner.py` | Written, not yet tested | **Our contribution** — connects narrow.py to apf.py |
| `deadreckoning.py` | Working | Encoder-based odometry |

---

## Step 1 — Test traversability_runner.py on the Robot

Run `traversability_runner.py` instead of `remote_slam.py` and point the robot at a
narrow corridor.

Watch the terminal output:
```
corridor width: 0.412 m | repulse_strength: 0.0    ← passage detected, repulsion OFF
corridor width: 0.412 m | repulse_strength: 0.0    ← still traversable
corridor width: unknown  | repulse_strength: 9.0   ← no edges yet, safe default
```

**What to verify:**
- [ ] Width estimate appears when robot faces the corridor entrance
- [ ] `repulse_strength` drops to 0.0 when robot is close enough for edges to be detected
- [ ] Robot drives through the corridor without stalling
- [ ] After passing through, repulsion returns to 9.0 in open space

**Parameters to tune if needed (top of traversability_runner.py):**
```python
ROBOT_WIDTH_M = 0.33   # increase slightly if robot clips walls
WIDTH_WINDOW  = 10     # reduce (e.g. 5) for faster response
LOG_SIGMA     = 0.5    # increase if too many false edges
LOG_THRESHOLD = 0.05   # increase if too many false edges
DISTANCE_MAX  = 3.0    # reduce if width is detected too far away
```

---

## Step 2 — Run the Comparison Experiment

The professor requires: **one comparison experiment** showing our method succeeds where
standard planners fail or stall.

### Methods to compare (choose from these, 2 baselines + ours = 3 total)

**Baseline A — Classical APF** (already exists):
- File: `remote_slam.py`
- Fixed `repulse_strength = 9`, no traversability check
- Expected: stalls / oscillates at corridor entrance

**Baseline B — Adaptive APF** (to be written — simple):
- Same as `remote_slam.py` but `repulse_strength` scales with distance to nearest obstacle
- `effective_repulse = repulse_strength * (distance / q_star)` — weaker near walls
- Expected: hesitates / oscillates (continuous, never makes a binary decision)

**Our method — Traversability-Aware APF**:
- File: `traversability_runner.py`
- Binary switch based on measured corridor width
- Expected: clean traversal

### Corridor setups to test (professor's requirement — "more shapes")

Run each method through all 3:
1. **Parallel corridor** — straight walls, constant width (~40 cm)
2. **Converging corridor** — walls angle inward (gets narrower toward exit)
3. **Diverging corridor** — walls angle outward (gets wider toward exit)

Same start position, same goal position for every run.

---

## Step 3 — Record These 4 Metrics Per Run

| Metric | How to measure |
|---|---|
| **Passage success (%)** | Did robot reach goal? Yes / No |
| **Time to goal (s)** | Stopwatch from start to goal crossing |
| **Stalls / oscillations** | Count visually or from terminal speed output |
| **Min clearance (cm)** | Smallest LiDAR reading during passage (printed in terminal) |

Run each method **3 times** per corridor type. Record in a table.

### Expected results (what reviewers want to see)

| Method | Parallel | Converging | Diverging |
|---|---|---|---|
| Classical APF | Stall / fail | Stall / fail | Stall / fail |
| Adaptive APF | Oscillate | Oscillate | Marginal |
| **Our method** | **Pass** | **Pass** | **Pass** |

---

## Step 4 — What to Bring Back for the Paper

After running experiments, collect:
1. **One trajectory figure** per corridor type — plot x/y path of robot (from dead-reckoning `position` logs)
2. **One photo sequence** — 3-4 photos showing the robot entering and exiting the corridor
3. **The filled-in metrics table** — numbers from Step 3
4. **The terminal logs** — corridor width readings during traversal (copy-paste from terminal)

---

## Adaptive APF — Quick Implementation

Add this function to `remote_slam.py` (or copy `remote_slam.py` → `adaptive_runner.py`):

```python
def get_adaptive_repulse(repulse_cloud, q_star, repulse_strength_max):
    """
    Adaptive APF: repulsive gain scales with distance to nearest obstacle.
    Weaker when far, stronger when close. No binary decision — always smooth.
    """
    if repulse_cloud.size == 0:
        return repulse_strength_max

    distances = np.sqrt(repulse_cloud[0]**2 + repulse_cloud[1]**2)
    min_dist = np.min(distances)

    # Linear taper: full strength at contact, zero at q_star boundary
    scale = 1.0 - (min_dist / q_star)
    scale = max(0.0, min(1.0, scale))
    return repulse_strength_max * scale
```

Then in the main loop replace:
```python
# old
resultant_magnitude, resultant_angle = apf(..., repulse_strength)

# new
effective_repulse = get_adaptive_repulse(repulse_cloud, q_star, repulse_strength)
resultant_magnitude, resultant_angle = apf(..., effective_repulse)
```

---

## Robot Setup Checklist

- [ ] `ydlidar` Python library installed
- [ ] `Rosmaster_Lib` / `Transbot_Lib` installed
- [ ] `sklearn` installed (`pip install scikit-learn`)
- [ ] `scipy` installed (`pip install scipy`)
- [ ] LiDAR port is `/dev/ydlidar` (check with `ls /dev/`)
- [ ] Encoder calibration: `encoder_to_meter = 1 / (2 * pi * 0.03) * 850`
  adjust wheel radius (0.03 m) if robot drifts
- [ ] Robot width measured: update `ROBOT_WIDTH_M` in `traversability_runner.py`

---

## File to Run for Each Method

```bash
# Classical APF (Baseline A)
python3 remote_slam.py

# Traversability-Aware APF (Our contribution)
python3 traversability_runner.py

# Adaptive APF (Baseline B) — after implementing per instructions above
python3 adaptive_runner.py
```
