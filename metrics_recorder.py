"""
metrics_recorder.py
-------------------
Passive metrics recorder for APF navigation comparison experiments.

Import and use in any planner (traversability_runner.py, original_apf.py, etc.)

Usage
-----
    from metrics_recorder import MetricsRecorder

    recorder = MetricsRecorder(
        trial_id=1,
        planner_name="traversability_apf",
        corridor_type="parallel_40cm",
        robot_half_width=0.095,        # metres  (half of 0.19 m chassis)
        output_file="metrics_log.csv",
        timeout=60.0,                  # seconds before trial is marked failed
    )

    # inside control loop:
    recorder.update(resultant_magnitude, scan)
    if recorder.timed_out():
        recorder.finish(success=False)
        break

    # when goal reached:
    recorder.finish(success=True)

CSV columns
-----------
    trial_id, planner_name, corridor_type, success,
    time_to_goal_s, oscillation_count, stall_count, min_clearance_cm

Metric definitions (literature-aligned)
----------------------------------------
Oscillation  — two sub-types, both increment the same counter:
               (a) Speed oscillation: magnitude drops below OSCILLATION_THRESHOLD
                   then recovers above it.  Threshold = 3.0 (0-35 scale).
               (b) Angular oscillation: servo angle crosses SERVO_DEADBAND (10°)
                   from one side to the other (left→right or right→left).
                   Captures wild turns that stay at high speed.

Stall        — magnitude stays below OSCILLATION_THRESHOLD continuously for
               >= STALL_DURATION seconds.  Each such episode = one stall.
               A stall is counted once per continuous low-speed episode,
               regardless of how long it persists.

Min clearance — minimum (LIDAR range - robot_half_width) seen across all valid
                scan points during the trial, reported in centimetres.
"""

import csv
import math
import os
import time


class MetricsRecorder:

    OSCILLATION_THRESHOLD = 3.0   # APF magnitude below this = "not moving meaningfully"
    STALL_DURATION        = 2.0   # seconds continuously below threshold = one stall
    SERVO_NEUTRAL         = 90    # degrees — straight ahead
    SERVO_DEADBAND        = 10    # degrees — ignore small steering corrections

    # ── Construction ──────────────────────────────────────────────────────
    def __init__(
        self,
        trial_id,
        planner_name,
        corridor_type,
        robot_half_width,
        output_file="metrics_log.csv",
        timeout=60.0,
    ):
        self.trial_id         = trial_id
        self.planner_name     = planner_name
        self.corridor_type    = corridor_type
        self.robot_half_width = robot_half_width
        self.output_file      = output_file
        self.timeout          = timeout

        self._trial_start     = time.monotonic()
        self._move_start      = None   # set on first meaningful movement

        # counters
        self._oscillation_count = 0
        self._stall_count       = 0
        self._min_clearance_m   = float("inf")

        # oscillation state — tracks one complete dip-and-recover cycle
        self._was_below = False

        # angular oscillation state — tracks servo direction reversals
        self._servo_dir = None   # last confirmed direction: 'L' | 'R' | None

        # stall state — APF magnitude dip
        self._below_since   = None   # monotonic time when we dropped below threshold
        self._stall_counted = False  # True once the current episode is already counted

        # position-freeze stall state — robot physically not moving
        self._last_pos           = None   # (x, y) at last check
        self._pos_freeze_since   = None   # monotonic time freeze started
        self._pos_stall_counted  = False  # avoid double-counting one continuous freeze

    # ── Called once per control loop tick ─────────────────────────────────
    def update(self, magnitude, scan, pos_xy=None, servo_angle=None):
        """
        Parameters
        ----------
        magnitude : float
            APF resultant_magnitude (0-35 scale) for this tick.
            For DWA, pass motor_mag (already on the same 0-35 scale).
        scan : ydlidar.LaserScan
            Raw scan object; .points iterable with .range attribute.
        pos_xy : (float, float) or None
            Current (x, y) position in metres from dead reckoning.
            When supplied, a position-freeze stall is detected if the robot
            does not move more than 1 cm for >= STALL_DURATION seconds.
        servo_angle : float or None
            Servo angle in degrees (0-180, 90 = straight ahead).
            When supplied, direction reversals beyond SERVO_DEADBAND are
            counted as angular oscillations (captures wild turns at speed).
        """
        now   = time.monotonic()
        below = magnitude < self.OSCILLATION_THRESHOLD

        # --- First movement ---
        if self._move_start is None and not below:
            self._move_start = now

        # --- Speed oscillation ---
        # A full speed oscillation = was below → now above (one dip completed)
        if self._was_below and not below:
            self._oscillation_count += 1
        self._was_below = below

        # --- Angular oscillation (servo direction reversal) ---
        if servo_angle is not None:
            if servo_angle > self.SERVO_NEUTRAL + self.SERVO_DEADBAND:
                cur_dir = 'L'
            elif servo_angle < self.SERVO_NEUTRAL - self.SERVO_DEADBAND:
                cur_dir = 'R'
            else:
                cur_dir = None  # within deadband — straight-ish, ignore
            if cur_dir is not None:
                if self._servo_dir is not None and cur_dir != self._servo_dir:
                    self._oscillation_count += 1
                self._servo_dir = cur_dir

        # --- Stall ---
        if below:
            if self._below_since is None:
                self._below_since   = now
                self._stall_counted = False
            elif (not self._stall_counted
                  and (now - self._below_since) >= self.STALL_DURATION):
                self._stall_count  += 1
                self._stall_counted = True
        else:
            # Robot moving again — reset stall window
            self._below_since   = None
            self._stall_counted = False

        # --- Position-freeze stall ---
        if pos_xy is not None:
            x, y = pos_xy[0], pos_xy[1]
            if self._last_pos is None:
                self._last_pos          = (x, y)
                self._pos_freeze_since  = now
                self._pos_stall_counted = False
            else:
                moved = math.hypot(x - self._last_pos[0], y - self._last_pos[1])
                if moved > 0.01:          # moved more than 1 cm — reset freeze window
                    self._last_pos          = (x, y)
                    self._pos_freeze_since  = now
                    self._pos_stall_counted = False
                elif (not self._pos_stall_counted
                      and (now - self._pos_freeze_since) >= self.STALL_DURATION):
                    self._stall_count      += 1
                    self._pos_stall_counted = True

        # --- Min clearance ---
        _min_r = self.robot_half_width + 0.01   # exclude robot body returns
        for point in scan.points:
            r = point.range
            if _min_r < r < 32.0:
                clearance = r - self.robot_half_width
                if clearance < self._min_clearance_m:
                    self._min_clearance_m = clearance

    # ── Timeout check — call this each tick ───────────────────────────────
    def timed_out(self):
        """Returns True when the trial has exceeded the timeout duration."""
        return (time.monotonic() - self._trial_start) >= self.timeout

    # ── Call when trial ends (goal reached or timed out) ──────────────────
    def finish(self, success):
        """
        Appends one row to the CSV and prints a terminal summary.

        Parameters
        ----------
        success : bool
            True if the robot reached the goal within the timeout.
        """
        now = time.monotonic()

        if success and self._move_start is not None:
            time_to_goal = round(now - self._move_start, 2)
        else:
            time_to_goal = -1.0

        if self._min_clearance_m != float("inf"):
            min_clearance_cm = round(self._min_clearance_m * 100.0, 1)
        else:
            min_clearance_cm = -1.0

        row = {
            "trial_id":          self.trial_id,
            "planner_name":      self.planner_name,
            "corridor_type":     self.corridor_type,
            "success":           1 if success else 0,
            "time_to_goal_s":    time_to_goal,
            "oscillation_count": self._oscillation_count,
            "stall_count":       self._stall_count,
            "min_clearance_cm":  min_clearance_cm,
        }

        # Append to CSV (write header only if file is new)
        fieldnames = list(row.keys())
        file_exists = os.path.isfile(self.output_file)
        with open(self.output_file, "a", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            if not file_exists:
                writer.writeheader()
            writer.writerow(row)

        # Terminal summary
        sep = "=" * 52
        print(f"\n{sep}")
        print(f"[metrics] Trial {self.trial_id} | {self.planner_name} | {self.corridor_type}")
        print(f"  Success          : {'YES' if success else 'NO'}")
        if success:
            print(f"  Time to goal     : {time_to_goal:.2f} s")
        else:
            print(f"  Time to goal     : N/A (failed or timed out)")
        print(f"  Oscillations     : {self._oscillation_count}")
        print(f"  Stalls           : {self._stall_count}")
        print(f"  Min clearance    : {min_clearance_cm:.1f} cm")
        print(f"  Saved to         : {self.output_file}")
        print(f"{sep}\n")
