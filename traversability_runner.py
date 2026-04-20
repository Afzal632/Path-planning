"""
traversability_runner.py
------------------------
Traversability-Aware APF — main control loop.

What changed vs remote_slam.py:
  - laser.doProcessSimple(scan) is called ONCE per loop tick, then the
    same scan object is passed to BOTH:
      1. process_lidar()          → point_cloud / repulse_cloud for APF
      2. estimate_corridor_width() → LoG-based passage width (narrow.py)
  - get_repulse_strength() applies the binary switch:
      width > ROBOT_WIDTH  →  effective repulse_strength = 0   (pass through)
      otherwise            →  effective repulse_strength = default (avoid)
  - Everything else (dead-reckoning, APF math, robot commands) is
    identical to remote_slam.py.
"""

import argparse
import json
import math
import os
import socket as _socket
import subprocess as _viz_sp
import sys
import time

import numpy as np
import ydlidar
from Rosmaster_Lib import Rosmaster

from apf import apf
from metrics_recorder import MetricsRecorder

# ── CLI arguments ─────────────────────────────────────────────────────────
_parser = argparse.ArgumentParser()
_parser.add_argument("--trial",     type=int,   default=1,                    help="Trial number")
_parser.add_argument("--corridor",  type=str,   default="unknown",            help="Corridor type e.g. parallel_40cm")
_parser.add_argument("--output",    type=str,   default="metrics_log.csv",    help="CSV output file")
_parser.add_argument("--waypoints", type=str,   default="[[0.0, 2.5]]",
                     help='JSON list of [x,y] waypoints e.g. \'[[0,1.1],[1.5,1.5]]\'')
_parser.add_argument("--timeout",   type=float, default=30.0,                 help="Trial timeout in seconds")
_args = _parser.parse_args()

# ── Live visualiser (viz_plot.py) — launched automatically ────────────────────
_viz_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viz_plot.py")
_viz_proc = _viz_sp.Popen([sys.executable, _viz_script])

# narrow.py lives in Archive/
sys.path.insert(0, "Archive")
from narrow import channel_width, compute_log_edge_detection, get_scan_data

# ── Lidar setup ───────────────────────────────────────────────────────────
# Pick the port whose USB chip is Silicon Labs CP2102 (vendor 10c4) —
# that is the YDLidar TG30.  The CH340 device (vendor 1a86) is the
# Rosmaster base controller and must NOT be used here.
import glob as _glob, subprocess as _sp

def _find_lidar_port():
    for dev in sorted(_glob.glob("/dev/ttyUSB*")):
        try:
            info = _sp.check_output(["udevadm", "info", dev], text=True)
            if "10c4" in info:   # Silicon Labs CP2102 = YDLidar TG30
                return dev
        except Exception:
            pass
    # Fallback: use ydlidar's own scanner, skip the Rosmaster port
    _ports = ydlidar.lidarPortList()
    _port = "/dev/ttyUSB0"
    for _, v in _ports.items():
        if v != "/dev/myserial" and "ttyUSB1" not in v and v.startswith("/dev/tty"):
            _port = v
    return _port

port = _find_lidar_port()

laser = ydlidar.CYdLidar()
laser.setlidaropt(ydlidar.LidarPropSerialPort, port)
laser.setlidaropt(ydlidar.LidarPropSerialBaudrate, 512000)
laser.setlidaropt(ydlidar.LidarPropLidarType, ydlidar.TYPE_TOF)
laser.setlidaropt(ydlidar.LidarPropDeviceType, ydlidar.YDLIDAR_TYPE_SERIAL)
laser.setlidaropt(ydlidar.LidarPropScanFrequency, 15.0)
laser.setlidaropt(ydlidar.LidarPropSampleRate, 20)
laser.setlidaropt(ydlidar.LidarPropSingleChannel, False)
laser.setlidaropt(ydlidar.LidarPropMaxAngle, 180.0)
laser.setlidaropt(ydlidar.LidarPropMinAngle, -180.0)
laser.setlidaropt(ydlidar.LidarPropMaxRange, 32.0)
laser.setlidaropt(ydlidar.LidarPropMinRange, 0.01)
scan = ydlidar.LaserScan()
lidar_init = laser.initialize() and laser.turnOn()

# ── Robot setup ───────────────────────────────────────────────────────────
bot = Rosmaster()
bot.create_receive_threading()

# ── Telemetry socket (viz_server.py listens on UDP :5001) ─────────────────
_viz_sock = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)

position = np.array([0.0, 0.0, 90.0])  # [x, y, yaw]

bot.get_motor_encoder()
time.sleep(1)
_, prev_left_encoder, _, prev_right_encoder = bot.get_motor_encoder()

encoder_to_meter: float = 1 / (2 * math.pi * 0.03) * 850
_, _, yaw = bot.get_imu_attitude_data()

fix_angel_drift: float = yaw - 90
robot_running: bool    = False
yaw_final              = yaw
yaw_init               = yaw

# ── APF parameters ────────────────────────────────────────────────────────
# Both Q* and η (repulse_strength) are switched by the traversability logic.
#
# WIDE mode  (traversable corridor, width > TRAVERSE_THRESHOLD):
#   Q_STAR_WIDE = 0.20 m  — walls within 20cm trigger repulsion (provides
#                           centering in 30cm corridors where walls are at 15cm).
#   ETA_WIDE    = 2       — gentle η so 300+ wall points don't overwhelm
#                           attraction; corrects drift without oscillation.
#
# NARROW mode (blocked / impassable):
#   Q_STAR_NARROW = 0.35 m — walls repel from farther away.
#   ETA_NARROW    = 9      — strong η keeps robot away from tight gaps.
Q_STAR_WIDE         = 0.20   # metres — reverted to pre-bend-corridor value (2026-04-20)
Q_STAR_NARROW       = 0.35   # metres — impassable / unknown
ETA_WIDE            = 2      # η in traversable corridor — reverted to pre-bend-corridor value (2026-04-20)
ETA_NARROW          = 9      # η when passage is blocked — strong avoidance
q_star              = Q_STAR_NARROW   # initialise to safe default
_q_star_latched     = False           # once True, stays at Q_STAR_NARROW for the rest of the trial
d_star_goal         = 0.8
attractive_strength = 100
# ── Waypoint-based navigation ─────────────────────────────────────────────
# Pass --waypoints '[[0.0,1.1],[1.5,1.5]]' for bend corridors.
# Single-waypoint default keeps straight-corridor behaviour unchanged.
WAYPOINTS         = json.loads(_args.waypoints)  # list of [x, y]
_current_wp_idx   = 0
goal_position     = list(WAYPOINTS[0])           # mutable — updated as waypoints advance
GOAL_THRESHOLD    = 0.30  # metres — also used as inter-waypoint acceptance radius

# ── Traversability parameters ─────────────────────────────────────────────
ROBOT_WIDTH_M = 0.19   # physical robot width in metres
SAFETY_MARGIN = 0.05   # 5 cm buffer (paper: w_robot + 0.05 m)
TRAVERSE_THRESHOLD = ROBOT_WIDTH_M + SAFETY_MARGIN  # 0.24 m
WIDTH_WINDOW  = 10     # rolling average window (same as narrow.py default)
LOG_SIGMA     = 0.5    # LoG smoothing sigma
LOG_THRESHOLD = 0.05   # LoG edge strength threshold (paper value)
DISTANCE_MAX  = 3.0    # max range considered for width estimation (metres)

_width_history: list = []
_last_width = None

FORWARD_ANGLE_DEG = 180.0   # LIDAR angle=180° is robot forward


# ── Three independent width estimators ───────────────────────────────────
def _law_of_cosines(left_edge, right_edge):
    la, lr, _ = left_edge
    ra, rr, _ = right_edge
    delta = math.radians(ra - la)
    return math.sqrt(lr**2 + rr**2 - 2 * lr * rr * math.cos(delta))


def _chord_length(left_edge, right_edge):
    la, lr, _ = left_edge
    ra, rr, _ = right_edge
    r_avg = (lr + rr) / 2
    delta = abs(math.radians(ra) - math.radians(la))
    return 2 * r_avg * math.sin(delta / 2)


def _cartesian_distance(left_edge, right_edge):
    la, lr, _ = left_edge
    ra, rr, _ = right_edge
    lx = lr * math.cos(math.radians(la))
    ly = lr * math.sin(math.radians(la))
    rx = rr * math.cos(math.radians(ra))
    ry = rr * math.sin(math.radians(ra))
    return math.hypot(lx - rx, ly - ry)


def _trimmed_mean(w1, w2, w3):
    """Drop the estimate furthest from the median; average the remaining two."""
    s = sorted([w1, w2, w3])
    if (s[1] - s[0]) >= (s[2] - s[1]):
        return (s[1] + s[2]) / 2   # low outlier dropped
    else:
        return (s[0] + s[1]) / 2   # high outlier dropped


# ── Width estimation ──────────────────────────────────────────────────────
def estimate_corridor_width(scan):
    """
    Estimate corridor width from the current scan.

    Fixes vs original:
      1. Edges are split into left-of-forward (<180°) and right-of-forward
         (>180°) groups. The strongest edge from each side is selected,
         guaranteeing one wall per side (prevents two edges from the same wall
         producing a near-zero width reading).
      2. Width is computed by all three methods (Law of Cosines, chord length,
         Cartesian distance) and combined via trimmed mean, matching the paper.

    Returns a rolling-average width in metres, or None when not enough
    edge data is available (open space, sensor noise, first N ticks).
    """
    global _width_history, _last_width

    angles, distances = get_scan_data(scan, distance_max=DISTANCE_MAX)

    if len(angles) < 3:
        return _last_width

    _, _, edges = compute_log_edge_detection(
        angles, distances, sigma=LOG_SIGMA, threshold=LOG_THRESHOLD
    )

    if len(edges) < 2:
        return _last_width

    # ── Split edges by which side of forward (180°) they fall on ──────────
    left_candidates  = [e for e in edges if e[0] < FORWARD_ANGLE_DEG]
    right_candidates = [e for e in edges if e[0] > FORWARD_ANGLE_DEG]

    if not left_candidates or not right_candidates:
        return _last_width  # can't see both walls

    # Strongest edge from each side
    left_edge  = max(left_candidates,  key=lambda e: e[2])
    right_edge = max(right_candidates, key=lambda e: e[2])

    # ── Three independent width estimates + trimmed mean ───────────────────
    try:
        w_cos   = _law_of_cosines(left_edge, right_edge)
        w_chord = _chord_length(left_edge, right_edge)
        w_cart  = _cartesian_distance(left_edge, right_edge)
    except Exception:
        return _last_width

    if any(w <= 0 or w > 5.0 for w in (w_cos, w_chord, w_cart)):
        return _last_width  # sanity check — discard physically impossible values

    w = _trimmed_mean(w_cos, w_chord, w_cart)

    _width_history.append(w)
    if len(_width_history) > WIDTH_WINDOW:
        _width_history.pop(0)

    _last_width = sum(_width_history) / len(_width_history)
    return _last_width


# ── Binary traversability switch (matches paper Eq. 5) ────────────────────
def get_effective_params(width):
    """
    Binary switch on both Q* and η — matches paper Eq. 5.

      Traversable (width > TRAVERSE_THRESHOLD):
        Q* = Q_STAR_WIDE (0.20 m), η = ETA_WIDE (2)
        Gentle centering: walls in narrow corridors push robot to centre
        without overwhelming the attractive force.

      Not traversable / unknown:
        Q* = Q_STAR_NARROW (0.35 m), η = ETA_NARROW (9)
        Strong avoidance: robot steers away from tight gaps.

    Once narrow corridor detected, latched at NARROW for the rest of trial.
    """
    global _q_star_latched
    if _q_star_latched:
        return Q_STAR_NARROW, ETA_NARROW
    if width is None or width > TRAVERSE_THRESHOLD:
        return Q_STAR_WIDE, ETA_WIDE    # open / traversable
    _q_star_latched = True
    return Q_STAR_NARROW, ETA_NARROW


# ── LiDAR → APF arrays ───────────────────────────────────────────────────
def process_lidar(scan, q_star_val):
    """
    Convert an already-captured scan into point_cloud and repulse_cloud.

    q_star_val is passed explicitly so the repulse_cloud filter threshold
    always matches the Q* used in apf() — same pattern as dynamic_q.py.
    """
    angle_list   = []
    range_list   = []
    repulse_list = []

    for point in scan.points:
        point_range = point.range
        point_angle = point.angle

        if point_range < 0.09 or -0.7 < point_angle < 0.7:
            continue

        angle_list.append(-point.angle - math.pi / 2)
        range_list.append(point_range)
        repulse_list.append(point_range < q_star_val)

    if not angle_list:
        return None, None

    angle_arr  = np.array(angle_list)
    range_arr  = np.array(range_list)
    pos_angle  = math.radians(position[2] - 90)
    angle_arr -= pos_angle

    x = np.cos(angle_arr) * range_arr
    y = np.sin(angle_arr) * range_arr

    point_cloud   = np.array([x, y])
    repulse_cloud = np.array([x[repulse_list], y[repulse_list]])

    return point_cloud, repulse_cloud


# ── Dead reckoning (identical to remote_slam.py) ─────────────────────────
def deadreckoning() -> None:
    global prev_left_encoder, prev_right_encoder, fix_angel_drift
    global yaw, robot_running, yaw_init, yaw_final, position

    _, current_left_encoder, _, current_right_encoder = bot.get_motor_encoder()

    left_encoder_diff  = current_left_encoder  - prev_left_encoder
    right_encoder_diff = current_right_encoder - prev_right_encoder
    ave_encoder_diff   = (left_encoder_diff + right_encoder_diff) / 2

    if ave_encoder_diff != 0:
        if not robot_running:
            robot_running = True
            _, _, yaw_final = bot.get_imu_attitude_data()
            fix_angel_drift += yaw_final - yaw_init

        _, _, yaw  = bot.get_imu_attitude_data()
        real_angle = yaw - fix_angel_drift
        distance   = ave_encoder_diff / encoder_to_meter

        position[0] += math.cos(math.radians(real_angle)) * distance
        position[1] += math.sin(math.radians(real_angle)) * distance
        position[2]  = real_angle
    else:
        if robot_running:
            robot_running = False
            _, _, yaw_init = bot.get_imu_attitude_data()

    prev_left_encoder  = current_left_encoder
    prev_right_encoder = current_right_encoder


# ── Metrics recorder ──────────────────────────────────────────────────────
recorder = MetricsRecorder(
    trial_id         = _args.trial,
    planner_name     = "traversability_apf",
    corridor_type    = _args.corridor,
    robot_half_width = ROBOT_WIDTH_M / 2,
    output_file      = _args.output,
    timeout          = _args.timeout,
)

# ── Main control loop ─────────────────────────────────────────────────────
_trial_finished = False   # guard so finish() is never called twice

try:
    while True:
        # Acquire ONE scan — shared by both APF and width estimator
        if not laser.doProcessSimple(scan):
            continue

        # --- Traversability-aware Q* and η decision ---
        width                  = estimate_corridor_width(scan)
        eff_q_star, eff_eta    = get_effective_params(width)

        point_cloud, repulse_cloud = process_lidar(scan, eff_q_star)
        if point_cloud is None:
            continue

        w_str = f"{width:.3f} m" if width is not None else "unknown"
        print(f"corridor width: {w_str} | q_star: {eff_q_star:.2f} m | eta: {eff_eta}")

        # --- APF with binary-switched Q* and η ---
        resultant_magnitude, resultant_angle = apf(
            goal_position,
            position,
            point_cloud,
            repulse_cloud,
            d_star_goal,
            attractive_strength,
            eff_q_star,   # switched: WIDE=0.20m / NARROW=0.35m
            eff_eta,      # switched: WIDE=2 (gentle) / NARROW=9 (strong)
        )

        deadreckoning()

        # --- Metrics update ---
        recorder.update(resultant_magnitude, scan, pos_xy=position, servo_angle=resultant_angle)

        # --- Timeout check ---
        if recorder.timed_out():
            print("[timeout] 30 s elapsed — marking trial as failed.")
            recorder.finish(success=False)
            _trial_finished = True
            break

        # --- Waypoint / goal check ---
        dist_to_goal = math.hypot(goal_position[0] - position[0],
                                  goal_position[1] - position[1])
        if dist_to_goal < GOAL_THRESHOLD:
            if _current_wp_idx < len(WAYPOINTS) - 1:
                _current_wp_idx += 1
                goal_position[:] = WAYPOINTS[_current_wp_idx]
                print(f"[wp] Waypoint reached — advancing to [{goal_position[0]:.2f}, {goal_position[1]:.2f}]")
            else:
                print(f"[goal] Reached final goal (distance: {dist_to_goal:.3f} m) — stopping.")
                recorder.finish(success=True)
                _trial_finished = True
                break

        bot.set_motor(0, resultant_magnitude, 0, resultant_magnitude)
        bot.set_pwm_servo(1, resultant_angle)

        # ── Send telemetry to viz_server.py (fire-and-forget, never blocks loop) ──
        try:
            _rep_x = repulse_cloud[0].tolist() if repulse_cloud.size > 0 else []
            _rep_y = repulse_cloud[1].tolist() if repulse_cloud.size > 0 else []
            _payload = json.dumps({
                "scan_x": point_cloud[0].tolist(),
                "scan_y": point_cloud[1].tolist(),
                "rep_x":  _rep_x,
                "rep_y":  _rep_y,
                "pos":    position.tolist(),
                "goal":   goal_position,
                "width":  width,
                "q_star": float(eff_q_star),
                "eta":    float(eff_eta),
                "mag":    float(resultant_magnitude),
                "servo":  float(resultant_angle),
            }).encode()
            _viz_sock.sendto(_payload, ("127.0.0.1", 5001))
        except Exception:
            pass  # viz is optional — never interrupt the control loop

except KeyboardInterrupt:
    print("\n[stop] Ctrl+C received — stopping robot.")
    if not _trial_finished:
        recorder.finish(success=False)
        _trial_finished = True

finally:
    # ── Cleanup ───────────────────────────────────────────────────────────
    bot.set_motor(0, 0, 0, 0)       # all motors off
    bot.set_pwm_servo(1, 90)        # servo to centre (straight)
    print("[stop] Motors off, servo centred.")
    laser.turnOff()
    laser.disconnecting()
    _viz_proc.terminate()
