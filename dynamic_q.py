"""
traversability_runner_dynamic_q.py
-----------------------------------
Traversability-Aware APF with dynamic Q* — main control loop.

What changed vs traversability_runner.py:
  - The binary repulse_strength switch (0 or 9) is REMOVED.
  - repulse_strength is fixed at 9 (calibrated obstacle-avoidance gain).
  - Instead, Q* (the repulsive influence radius) is computed dynamically
    each tick from the estimated corridor width via harmonic interpolation:

      Q*(ŵ) = 1 / (1/Q_STAR_MAX + (1/Q_STAR_MIN - 1/Q_STAR_MAX) · α(ŵ))
      α(ŵ)  = clamp((ŵ - PSI_MIN) / (PSI_MAX - PSI_MIN), 0, 1)

    Narrow corridor (ŵ ≤ PSI_MIN = 0.24 m) → Q* = Q_STAR_MAX = 0.35 m
    Wide corridor   (ŵ ≥ PSI_MAX = 0.60 m) → Q* = Q_STAR_MIN = 0.15 m
    Unknown width   (ŵ = None)             → Q* = Q_STAR_MAX (safe default)

  - Loop order: scan → estimate_width → compute_q_star →
    process_lidar(q_star) → apf(q_star, fixed repulse_strength)
    process_lidar receives q_star as a parameter so the repulse_cloud
    filter threshold always matches the APF influence radius.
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
_parser.add_argument("--trial",    type=int,   default=1,                    help="Trial number")
_parser.add_argument("--corridor", type=str,   default="unknown",            help="Corridor type e.g. parallel_40cm")
_parser.add_argument("--output",   type=str,   default="metrics_log.csv",    help="CSV output file")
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
repulse_strength    = 9      # fixed η — no longer switched to 0
d_star_goal         = 0.8
attractive_strength = 100
goal_position       = [0.0, 2.5]
GOAL_THRESHOLD      = 0.15  # metres — robot stops when within this distance

# ── Traversability / width-estimation parameters ──────────────────────────
ROBOT_WIDTH_M = 0.19   # physical robot width in metres
SAFETY_MARGIN = 0.05   # 5 cm buffer (paper: w_robot + 0.05 m)
WIDTH_WINDOW  = 10     # rolling average window (same as narrow.py default)
LOG_SIGMA     = 0.5    # LoG smoothing sigma  (matches narrow.py)
LOG_THRESHOLD = 0.05   # LoG edge strength threshold (matches narrow.py)
DISTANCE_MAX  = 3.0    # max range considered for width estimation (metres)

# ── Dynamic Q* parameters (harmonic interpolation) ────────────────────────
Q_STAR_MIN = 0.15   # influence radius in wide-open space (safety net only)
Q_STAR_MAX = 0.35   # influence radius in untransversable corridor (full avoidance)
PSI_MIN    = 0.24   # corridor width at which Q* = Q_STAR_MAX  (= robot + 5 cm margin)
PSI_MAX    = 0.60   # corridor width at which Q* = Q_STAR_MIN  (clearly open)

_width_history: list = []
_last_width = None


# ── Width estimation ──────────────────────────────────────────────────────
def estimate_corridor_width(scan):
    """
    Estimate corridor width from the current scan using narrow.py functions.

    Returns a rolling-average width in metres, or None when not enough
    edge data is available (open space, sensor noise, first N ticks).
    """
    global _width_history, _last_width

    angles, distances = get_scan_data(scan, distance_max=DISTANCE_MAX)

    if len(angles) < 3:
        return _last_width  # not enough points in forward cone

    _, _, edges = compute_log_edge_detection(
        angles, distances, sigma=LOG_SIGMA, threshold=LOG_THRESHOLD
    )

    if len(edges) < 2:
        return _last_width  # no clear edges detected

    # Take the two strongest edges, then order them left → right by angle
    top2 = sorted(edges, key=lambda e: e[2], reverse=True)[:2]
    top2 = sorted(top2, key=lambda e: e[0])

    left_edge, right_edge = top2[0], top2[1]

    w = channel_width(left_edge, right_edge)
    if w is None:
        return _last_width

    _width_history.append(w)
    if len(_width_history) > WIDTH_WINDOW:
        _width_history.pop(0)

    _last_width = sum(_width_history) / len(_width_history)
    return _last_width


# ── Dynamic Q* (harmonic interpolation) ───────────────────────────────────
def compute_dynamic_q_star(width):
    """
    Return Q* (repulsive influence radius) as a function of corridor width.

    Uses harmonic interpolation in 1/Q* space so that equal increments in
    corridor width produce equal increments in the APF potential barrier:

      Q*(ŵ) = 1 / (1/Q_STAR_MAX + (1/Q_STAR_MIN - 1/Q_STAR_MAX) · α(ŵ))
      α(ŵ)  = clamp((ŵ - PSI_MIN) / (PSI_MAX - PSI_MIN), 0, 1)

    ŵ = None (no edge data) → safe default Q_STAR_MAX.
    """
    if width is None:
        return Q_STAR_MAX
    alpha = max(0.0, min(1.0, (width - PSI_MIN) / (PSI_MAX - PSI_MIN)))
    inv_q = (1.0 / Q_STAR_MAX) + (1.0 / Q_STAR_MIN - 1.0 / Q_STAR_MAX) * alpha
    return 1.0 / inv_q


# ── LiDAR → APF arrays ───────────────────────────────────────────────────
def process_lidar(scan, q_star):
    """
    Convert an already-captured scan into point_cloud and repulse_cloud.

    q_star is passed explicitly (dynamic each tick) so the repulse_cloud
    filter threshold always matches the influence radius used in apf().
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
        repulse_list.append(point_range < q_star)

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
    planner_name     = "traversability_apf_dynamic_q",
    corridor_type    = _args.corridor,
    robot_half_width = ROBOT_WIDTH_M / 2,
    output_file      = _args.output,
    timeout          = 30.0,
)

# ── Main control loop ─────────────────────────────────────────────────────
_trial_finished = False   # guard so finish() is never called twice

try:
    while True:
        # Acquire ONE scan — shared by both APF and width estimator
        if not laser.doProcessSimple(scan):
            continue

        # 1. Estimate corridor width from scan edges
        width = estimate_corridor_width(scan)

        # 2. Compute dynamic Q* from width (harmonic interpolation)
        q_star = compute_dynamic_q_star(width)

        # 3. Build point/repulse clouds using the same q_star as filter threshold
        point_cloud, repulse_cloud = process_lidar(scan, q_star)
        if point_cloud is None:
            continue

        w_str = f"{width:.3f} m" if width is not None else "unknown"
        print(f"corridor width: {w_str} | q_star: {q_star:.3f} m")

        # 4. APF with dynamic Q*, fixed repulse_strength
        resultant_magnitude, resultant_angle = apf(
            goal_position,
            position,
            point_cloud,
            repulse_cloud,
            d_star_goal,
            attractive_strength,
            q_star,
            repulse_strength,
        )

        deadreckoning()

        # --- Metrics update ---
        recorder.update(resultant_magnitude, scan, pos_xy=position)

        # --- Timeout check ---
        if recorder.timed_out():
            print("[timeout] 30 s elapsed — marking trial as failed.")
            recorder.finish(success=False)
            _trial_finished = True
            break

        # --- Goal reached check ---
        dist_to_goal = math.hypot(goal_position[0] - position[0],
                                  goal_position[1] - position[1])
        if dist_to_goal < GOAL_THRESHOLD:
            print(f"[goal] Reached goal (distance: {dist_to_goal:.3f} m) — stopping.")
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
                "q_star": float(q_star),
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
