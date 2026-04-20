# Parameter & Code Change Log

Each entry records what was changed, what it was before, what it is now, and why.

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
