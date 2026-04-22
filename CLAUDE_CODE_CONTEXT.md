# PROJECT CONTEXT — Traversability-Aware APF Navigation
## Gap 1: Baseline Comparison Experiment

---

## What This Project Is

A mobile robot navigation system. The core problem it solves: standard Artificial Potential Field (APF) navigation fails in narrow corridors because repulsive forces from both walls cancel the attractive force toward the goal, causing the robot to stall at the entrance.

---

## How the Existing System Works

1. Takes a 2D LIDAR scan from `/scan`
2. Applies Laplacian of Gaussian (LoG) edge detection on the polar range array to find corridor wall edges
3. Estimates corridor width using three geometric methods in parallel:
   - Law of Cosines: `w = sqrt(rL² + rR² - 2·rL·rR·cos(θR − θL))`
   - Chord Length: `w = 2·r̄·sin((θR − θL)/2)` where `r̄ = (rL + rR)/2`
   - Cartesian Distance: `w = ||(xL, yL) − (xR, yR)||₂`
4. Trimmed mean: drops the most extreme of the three estimates, averages the remaining two
5. Compares estimated width against `robot_chassis_width + 0.05m`
6. Binary Q* decision:
   - Wide enough → `Q* = Qmin` (reduce repulsion, robot pulled through by attractive force)
   - Too narrow → `Q* = Qmax` (treat gap as solid obstacle, robot goes around)
7. An attraction point is placed at the tunnel entrance when the passage is deemed traversable

---

## Important Clarification

**The 95% figure in the paper = corridor width estimation accuracy.**
It measures how accurately the three geometric methods measure the physical corridor width.
It is not navigation success rate. Navigation success rate has never been formally logged.

---

## Hardware

| Component | Details |
|-----------|---------|
| Robot | Yahboom ROSMASTER R2 — differential drive |
| Processor | NVIDIA Jetson Orin NX |
| LIDAR | YDLIDAR TG30 — 2D, 360°, 15 Hz |
| ROS version | ROS 2 |
| Language | Python 3 |

---

## ROS 2 Topics

| Topic | Message Type | Key Fields |
|-------|-------------|------------|
| `/scan` | `sensor_msgs/LaserScan` | `ranges[]`, `angle_min`, `angle_increment` |
| `/odom` | `nav_msgs/Odometry` | `pose.pose.position.x/y` |
| `/cmd_vel` | `geometry_msgs/Twist` | `linear.x`, `angular.z` |

LIDAR ranges always contain `inf` and `nan` for out-of-range readings — filter before use:
```python
ranges = [r for r in msg.ranges if not math.isnan(r) and not math.isinf(r) and r > 0.05]
```

---

## Tuned Parameters (do not change)

| Parameter | Value |
|-----------|-------|
| LoG threshold | 0.05 m⁻¹ |
| Gaussian sigma | 0.3 |
| Safety margin | 0.05 m |
| Robot half-width | confirm from existing code |

---

## What Needs to Be Built

### 1. `metrics_recorder.py`
A passive ROS 2 node that runs alongside any planner and records four metrics per trial:

- **Passage success rate** — did the robot reach the goal within 60 seconds
- **Time to goal** — seconds from first movement to goal reached (successful runs only, -1 if failed)
- **Oscillation count** — number of sign reversals in `cmd_vel.linear.x`
- **Stall count** — number of times `linear.x < 0.01 m/s` sustained for more than 2 seconds

Saves results to `metrics_log.csv`, appending one row per trial. Also prints a summary to terminal after each trial.

CSV columns:
```
trial_id, planner_name, corridor_type, success, time_to_goal_s, oscillation_count, stall_count, min_clearance_cm
```

`min_clearance_cm` = minimum LIDAR range during the run minus robot half-width, converted to cm.

Launched with ROS 2 parameters: `planner_name`, `corridor_type`, `goal_x`, `goal_y`, `trial_id`, `robot_half_width`, `output_file`.

---

### 2. `classical_apf_node.py`
The existing APF node with the traversability logic disabled — LoG detection, width estimation, and Q* switching all bypassed. `Q*` hardcoded to `Qmax` at all times. Everything else (attractive force, goal seeking, movement) unchanged. This is the Classical APF baseline.

---

### 3. `analyse_results.py`
Standalone Python script (no ROS). Reads `metrics_log.csv` and produces:
- Terminal summary table grouped by planner
- 4-subplot bar chart saved as `results_figure.png` (success rate, time to goal, oscillations, clearance)
- `results_summary.txt` with numbers formatted for the paper

Colors: green = traversability_apf, red = classical_apf, orange = dwa.

---

## Corridor Geometries for Testing

| Type | Description |
|------|-------------|
| Parallel | Fixed width: 20 cm, 40 cm, 60 cm |
| Converging | Narrows from 50 cm to 24 cm |
| Diverging | Widens from 18 cm to 50 cm |

Run 10 trials per planner per corridor.

---

## What Not to Modify

- Existing APF node logic (LoG, width estimation, trimmed mean, Q* threshold)
- The 0.05 m safety margin
- The binary Q* switching design
- Any existing launch files
