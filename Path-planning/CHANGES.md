# Parameter & Code Change Log

Each entry records what was changed, what it was before, what it is now, and why.

---

## 2026-04-22

### All runners — default goal raised 2.5 → 3.5 m

**Files:** `traversability_runner.py`, `original_apf.py`, `dwa_runner.py`
**Parameter:** `--waypoints` default
**Before:** `[[0.0, 2.5]]`
**After:** `[[0.0, 3.5]]`

**Why:** Goal at 2.5m lands inside the 182cm tunnel (robot starts 100cm from entrance → 100 + 150 = 250cm = 2.5m is ~83% through corridor). Robot was reaching the goal before exiting, recording success mid-corridor. New goal at 3.5m is 68cm past the tunnel exit (100 + 182 = 282cm exit point), ensuring the robot fully traverses and exits before success is recorded.

**metrics_log.csv:** One partial trial result (trial 1, traversability_apf, parallel_50cm, success=1, 9.57s) removed — robot reached old goal mid-corridor. CSV reset to header-only for clean re-run.

---

### traversability_runner.py — LoG estimator replaced with DBSCAN bottleneck method

**Files changed:** `traversability_runner.py`

**What was removed:**
- `sys.path.insert(0, "Archive")` + `from narrow import channel_width, compute_log_edge_detection, get_scan_data`
- `LOG_SIGMA = 0.5`, `LOG_THRESHOLD = 0.05` parameters
- `_law_of_cosines()`, `_chord_length()`, `_cartesian_distance()`, `_trimmed_mean()` helper functions
- Old `estimate_corridor_width()` — LoG-based, selected strongest edge per side

**What was added:**
- `from sklearn.cluster import DBSCAN`
- `DBSCAN_EPS = 0.15`, `DBSCAN_MIN_PTS = 3`, `ANGLE_HALF_WIN = 35.0` parameters
- `_width_trimmed(r1, a1_deg, r2, a2_deg)` — combined three-equation helper (Law of Cosines + Chord + Cartesian, drop largest, average remaining two)
- New `estimate_corridor_width()` — DBSCAN-based, computes both entrance and bottleneck width

**New estimation logic:**
1. Collect all scan points in ±35° forward window (145°–215°)
2. DBSCAN clusters in Cartesian space (eps=0.15m, min_samples=3)
3. Nearest cluster per side = corridor entrance walls
4. Entrance width: trimmed mean of three equations using cluster centroids
5. Bottleneck width: trimmed mean using furthest-forward (max y_robot) point per cluster — correctly reports narrowest point of converging corridors
6. Final width = min(entrance, bottleneck); rolling average over 10 samples

**TRAVERSE_THRESHOLD change:**
- Before: `0.40 m` (inflated workaround for LoG overestimation of 0.28–0.38m)
- After: `0.24 m` (paper value: robot_width + 0.05m = 0.19 + 0.05)
- Why: DBSCAN bottleneck method is accurate (~0.4% error on parallel_50cm). Threshold reverted to paper-specified value.

**Why LoG was replaced:**
LoG fundamentally cannot detect corridor entrance walls from 1m outside. Corridor entrance walls are 1–2 LiDAR samples wide at that distance — Gaussian smoothing merges them. Room walls at ~156°/201° always produce stronger transitions. Confirmed across 87+ test scans (see 2026-04-21 entries). DBSCAN nearest-cluster correctly selects entrance walls because they are spatially the closest cluster to the robot.

**Validation (scan_plot.py tests, parallel_50cm corridor):**
- DBSCAN entrance: 0.682m (nearest centroid, +36% — robot off-center)
- DBSCAN bottleneck: 0.502m (+0.4% error — accurate)
- Final (min): 0.502m ✓

---

### scan_plot.py — DBSCAN bottleneck visualiser added

**File:** `scan_plot.py`

**What changed:**
- Removed LoG + NMS detection code
- Added DBSCAN bottleneck detection matching traversability_runner.py logic
- Plot now shows two width lines:
  - Green solid = entrance width (nearest centroid)
  - Orange dashed = bottleneck width (furthest-forward point)
  - Purple label = final width (min of above)
- Output: `scan_plot_bottleneck.png`

---

## 2026-04-21

### test_log_estimation.py — iterative parameter tuning (3 runs)

**File:** `test_log_estimation.py`

**Run 1 — LOG_THRESHOLD=0.05, no angle window:**
Result: 59 edges/scan, mean estimate 1.68m (+236% error). Threshold too low —
picking up every noise spike and room-wall feature across the full 105°–255° sweep.

**Run 2 — LOG_THRESHOLD raised 0.05→0.5, no angle window:**
Result: 5.2 edges/scan but still +226% error. Room walls at 156° (left) and
217–251° (right) are the strongest edges; corridor entrance walls at ~166°/194°
lost to room features.

**Run 3 — LOG_THRESHOLD=0.5, ±25° angle window, angular clustering (closest to forward):**
Result: still +170% error. Left locked at ~157°, right at ~202°.

**Run 4 — Same as Run 3 but cluster picks nearest range instead of closest angle:**
Result: still +149% error. Left angle/range IDENTICAL to all previous runs
(156-158°, 1.26m). The LoG never detected an edge at the expected 166°/1.03m
in any of the 87 scans.

**CONCLUSION — LoG cannot estimate width from 1m outside the corridor.**
Root cause: corridor entrance walls are 1-2 LiDAR samples wide from 1m back.
Gaussian smoothing merges these samples into surrounding transitions — they
never survive as detectable zero-crossings. Room walls at 156° and 201° always
dominate. This is a geometry constraint, not a tuning problem.
The paper validated the LoG estimator from 0m and 0.5m (inside/at entrance)
only — it works correctly there. For pre-entry "choose another way" detection
from 1m, a different approach (direct gap scan) is required.

---

### test_log_estimation.py — new diagnostic script added

**File:** `test_log_estimation.py` (new)
**Action:** Created stand-alone LoG width-estimation tester.

**Why:**
Before modifying any traversability logic, we need to verify the LoG edge detector
is reading the correct physical width from the robot's start position (100 cm from
tunnel entrance). The script runs the exact same LoG pipeline as traversability_runner.py
(LOG_SIGMA=0.5, LOG_THRESHOLD=0.05, three-method estimation, trimmed mean, rolling avg)
but with no robot motion and verbose output per scan. Also prints the traversability
decision (Q_min vs Q_max) using the paper's threshold (w_robot + 0.05m = 0.24m) so
we can confirm the binary switch fires at the right corridors.

**Usage:**
```
python test_log_estimation.py --known_width 0.50 --corridor parallel_50cm
```
Results saved to `log_test_results.csv` with per-scan error percentages.

---

### metrics_log.csv — reset to fresh file; old log archived

**File:** `metrics_log.csv`
**Action:** Old file renamed to `metrics_log_archived_2026-04-21.csv`; new empty `metrics_log.csv` created with header row only.

**Why:**
Starting a clean dataset for the next experimental phase (bend_130deg re-runs with TRAVERSE_THRESHOLD=0.40m, bend_150deg, parallel_40cm re-runs). The archived file preserves all prior trial results. All three runners (`traversability_runner.py`, `original_apf.py`, `dwa_runner.py`) default to `--output metrics_log.csv` and will automatically write to the new file — no code changes required.

---

## 2026-04-14

### traversability_runner.py — `Q_STAR_WIDE` raised 0.085 → 0.20 m

**File:** `traversability_runner.py`
**Parameter:** `Q_STAR_WIDE`
**Before:** `0.085` m
**After:** `0.20` m

**Why the old value failed:**
Run log analysis (2026-04-14 trial, 30cm corridor) showed the robot stalled at
y = 1.434 m with zero repulsion points active for the entire 241-tick run.
Root cause: Q_STAR_WIDE = 0.085 m is smaller than the robot's half-width (0.095 m),
so an obstacle would need to be inside the robot's own body to enter the repulsion
zone. Walls at 0.15 m from center (30cm corridor) were always outside Q* → no
centering correction was ever applied. The robot accumulated 4.4° yaw drift over
1.43 m, putting its right edge at 15.1 cm from center (wall at 15.0 cm) →
physical wall contact → motor stall.

**Why 0.20 m works:**
- 30cm corridor: walls at 0.15 m < 0.20 m → repulsion fires → centres robot ✓
- 50cm corridor: walls at 0.25 m > 0.20 m → no repulsion in clear passage ✓
- 70cm corridor: walls at 0.35 m > 0.20 m → no repulsion ✓
- Drifted robot (5.6 cm right): right wall at 0.094 m from centre → well inside
  0.20 m → repulsion pushes robot back to centre ✓

**Note on the latch:** The LoG width estimator reads 0.28–0.38 m for a 30 cm
corridor (overestimate). TRAVERSE_THRESHOLD = 0.24 m is below those readings,
so the latch to Q_STAR_NARROW still does not engage. With Q_STAR_WIDE = 0.20 m
this is now acceptable — the WIDE value itself provides enough centering that
the latch is not needed for corridor navigation. To also make the latch fire,
raise TRAVERSE_THRESHOLD to ~0.45 m (separate change, not yet made).

---

### traversability_runner.py — η split into ETA_WIDE=2 / ETA_NARROW=9, get_effective_params()

**File:** `traversability_runner.py`
**Parameters:** `repulse_strength` (was fixed=9) → split into `ETA_WIDE = 2`, `ETA_NARROW = 9`
**Before:** single `repulse_strength = 9` applied in all modes
**After:** `ETA_WIDE = 2` in traversable corridors, `ETA_NARROW = 9` when blocked

**Why the old value caused oscillation:**
Post-change run log (2026-04-14, converging corridor) showed 9 servo oscillations
in the narrow section (y=1.31-1.93m). With Q_STAR_WIDE=0.20m, both walls of a
30cm corridor entered the repulsion zone simultaneously, firing up to 487 LiDAR
points at once. eta=9 applied to all of them produced a combined repulsive force
that overwhelmed the attractive force — servo swung between 0 and 180 degrees
repeatedly. Robot still succeeded (success=1, 11.39s) but oscillation count of 9.

**Why ETA_WIDE=2 fixes it:**
- Reduces repulsive force by 4.5x in traversable mode — centering correction is
  proportional, not violent.
- eta=2 with 487 points still provides meaningful wall-avoidance; it just won't
  flip the servo to extremes when both walls fire at once.
- ETA_NARROW=9 unchanged — strong avoidance still applied when latch fires.

**Code change:**
- get_effective_q_star(width) -> float renamed to
  get_effective_params(width) -> (float, float) returning (q_star, eta)
- Main loop now unpacks both: eff_q_star, eff_eta = get_effective_params(width)
- apf() call passes eff_eta instead of hardcoded repulse_strength
- Telemetry payload gains "eta" field for run_log diagnostics

---

## 2026-04-20

### traversability_runner.py — ETA_WIDE reduced 2 → 1

**File:** `traversability_runner.py`
**Parameter:** `ETA_WIDE`
**Before:** `2`
**After:** `1`

**Why:**
bend_130deg trial 1 (2026-04-20) failed — robot stalled at y=1.514m (0.51m into
first segment). The 130deg bend corridor converges from 50cm to 30cm, so at the
stall point the width is ~41.6cm (walls at 20.8cm from center). Robot drifted 0.8cm
left → left wall at 20.0cm, exactly at Q_STAR_WIDE=0.20m boundary. 218 repulsion
points fired simultaneously. ETA_WIDE=2 applied to 218 points produced enough force
to slam servo to 180deg (max right) → front wheels pressed against right wall →
physical motor stall for the remaining 38s of the timeout.

ETA_WIDE=1 halves the force per point so the servo response stays proportional when
boundary-zone walls barely enter Q*. The centering correction is still present but
won't max out the servo in a corridor that converges through the Q* boundary.

**Note:** Q_STAR_WIDE=0.20m is still correct for this geometry:
- 50cm entrance (walls at 25cm): outside Q* → no repulsion in open section
- 30cm exit (walls at 15cm): inside Q* → centering fires at the narrow end
The issue was ETA, not Q*.

---

### traversability_runner.py — Q_STAR_WIDE raised 0.20 → 0.25 m

**File:** `traversability_runner.py`
**Parameter:** `Q_STAR_WIDE`
**Before:** `0.20` m
**After:** `0.25` m

**Why:**
bend_130deg trial 2 (2026-04-20) failed with same stall at y≈1.514m.
User confirmed: "wheels only changed direction after hitting the wall."
This means repulsion fired AFTER physical contact, not before.

Root cause: corridor converges from 50cm to 30cm. At stall point (~43cm wide),
walls are 21.5cm from robot centre. Q_STAR_WIDE=0.20m only fires when walls are
within 20cm — so repulsion was inactive until the robot physically touched the wall
(wall at ~12cm = robot half-width). At contact, DBSCAN clusters the wall points
and repulsive_formal computes ~300 units/cluster × 3 clusters = ~900 units vs
attractive force of ~40 units → servo maxes at 180° → robot wedged, cannot escape.

Fix: Q_STAR=0.25m fires in a 43cm corridor even when robot is centred (walls at
21.5cm < 25cm). Continuous gentle centering (ETA_WIDE=1) keeps robot from drifting
into the wall in the first place. Force profile:
- 50cm entrance: walls at 25cm → exactly at boundary → near-zero repulsion
- 43cm mid-section: walls at 21.5cm → 3.5cm inside Q* → gentle centering active
- 30cm exit: walls at 15cm → 10cm inside Q* → stronger centering

---

### traversability_runner.py — ETA_WIDE reduced 1 → 0 (pure attractive in traversable mode)

**File:** `traversability_runner.py`
**Parameter:** `ETA_WIDE`
**Before:** `1`
**After:** `0`

**Why:**
bend_130deg trial 3 (2026-04-20, Q*=0.25m, ETA=1) stalled at y=1.532m.
Run log analysis showed textbook APF oscillation:
  tick 75: robot +6mm right → 166 RIGHT wall pts → servo=83° (steers left)
  tick 82: robot at centre  → both walls firing → servo=93° (neutral)
  tick 88: robot -9mm left  → 293 LEFT pts       → servo=108° (steers right)
  tick 90: robot -11mm left → 373 LEFT pts at 18cm → servo=180° → STALL

Root cause: Q*=0.25m > half-corridor-width (~22cm) so BOTH corridor walls are
always inside the repulsion zone. Any drift causes asymmetric wall repulsion that
overshoots, the robot swings into the opposite wall, that wall fires back harder,
servo maxes, physical stall.

Fix: ETA_WIDE=0 — no repulsion force in traversable corridors. Robot navigates on
pure attractive force + waypoints. This matches the behaviour of ALL successful
parallel-corridor experiments (Q*=0.085m era, where repulsion never fired).
Repulsion (ETA_NARROW=9) still engages if the LoG narrow-latch fires.

---

### traversability_runner.py — REVERTED bend-corridor changes back to converging-corridor state

**Reverted parameters:**
- `Q_STAR_WIDE`: 0.25 → **0.20** m
- `ETA_WIDE`: 0 → **2**

All three bend-corridor modifications (ETA 2→1, Q* 0.20→0.25, ETA 1→0) were
unsuccessful — the robot stalled each time before the corner, either from wall
contact (pre-emptive repulsion missing) or APF oscillation (both walls inside Q*).

The corridor geometry (50→30cm converging + 130° bend) is fundamentally
challenging for APF centering. Reverted to the state that worked for the
converging_60to30 corridor (Q*=0.20m, ETA_WIDE=2).

---

---

## 2026-04-21

### traversability_runner.py — TRAVERSE_THRESHOLD raised 0.24 → 0.40 m

**File:** `traversability_runner.py`
**Parameter:** `TRAVERSE_THRESHOLD`
**Before:** `ROBOT_WIDTH_M + SAFETY_MARGIN` = `0.24` m
**After:** `0.40` m

**Why the old value failed (bend_130deg corridor):**
Run log analysis (2026-04-21, classical_apf trial 100) showed classical_apf reaching
y=1.846m (0.37m before the bend corner) with 9 oscillations — much further than
traversability_apf (trial 100, oscillation_count=0, immediate stall). Root cause:

- traversability_apf uses ETA_WIDE=2 in WIDE mode. With weak repulsion, servo locks
  at 180° and never escapes → 0 oscillations, immediate physical stall.
- classical_apf uses fixed eta=9. Strong repulsion keeps flipping the servo back and
  forth (9 oscillations) → robot makes forward progress toward the corner.
- TRAVERSE_THRESHOLD=0.24m is below all LoG readings (0.28–0.38m for 30cm corridor),
  so the narrow-latch NEVER fires → ETA_NARROW=9 is never used → we're stuck in WIDE
  mode with ETA=2 for the entire run.

**Why 0.40m works:**
LoG consistently overestimates narrow corridors at 0.28–0.38m. Setting
TRAVERSE_THRESHOLD=0.40m means those readings fall BELOW the threshold → latch fires
→ ETA_NARROW=9 activates in the narrow/converging section of the bend corridor.
In the 50cm entrance section, LoG returns higher values (expected > 0.40m) →
latch does not fire prematurely → ETA_WIDE=2 still used at entry.

This makes the traversability switch work as designed: detect corridor narrowing and
automatically increase avoidance strength. Mirrors what classical_apf does implicitly
with a fixed eta=9.

**Risk:** If LoG overestimates the 50cm entrance above 0.40m is not guaranteed.
If latch fires at entry, it behaves identically to classical_apf (eta=9 everywhere).
Still an improvement over the current state (eta=2 everywhere, immediate stall).
