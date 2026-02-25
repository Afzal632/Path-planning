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

import math
import sys
import time

import numpy as np
import ydlidar
from Rosmaster_Lib import Rosmaster

from apf import apf

# narrow.py lives in Archive/
sys.path.insert(0, "Archive")
from narrow import channel_width, compute_log_edge_detection, get_scan_data

# ── Lidar setup ───────────────────────────────────────────────────────────
ports = ydlidar.lidarPortList()
port = "/dev/ydlidar"
for key, value in ports.items():
    port = value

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

# ── APF parameters (same as remote_slam.py) ───────────────────────────────
q_star              = 0.8
repulse_strength    = 9
d_star_goal         = 0.8
attractive_strength = 100
goal_position       = [0.0, 1.5]

# ── Traversability parameters ─────────────────────────────────────────────
ROBOT_WIDTH_M = 0.33   # physical robot width in metres — adjust if needed
WIDTH_WINDOW  = 10     # rolling average window (same as narrow.py default)
LOG_SIGMA     = 0.5    # LoG smoothing sigma  (matches narrow.py)
LOG_THRESHOLD = 0.05   # LoG edge strength threshold (matches narrow.py)
DISTANCE_MAX  = 3.0    # max range considered for width estimation (metres)

_width_history: list = []
_last_width: float | None = None


# ── Width estimation ──────────────────────────────────────────────────────
def estimate_corridor_width(scan) -> float | None:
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


# ── Binary traversability switch ──────────────────────────────────────────
def get_repulse_strength(width: float | None) -> float:
    """
    Binary switch — the core contribution.

      Traversable (width > robot width) → repulsion OFF  → robot drives through
      Not traversable or unknown        → repulsion ON   → robot avoids

    There is no continuous gain tuning here; the decision is discrete.
    """
    if width is not None and width > ROBOT_WIDTH_M:
        return 0.0           # passage is safe: disable wall repulsion
    return repulse_strength  # obstacle / too narrow / no data: full repulsion


# ── LiDAR → APF arrays ───────────────────────────────────────────────────
def process_lidar(scan):
    """
    Convert an already-captured scan into point_cloud and repulse_cloud.

    Separated from doProcessSimple so the same scan object can be reused
    by estimate_corridor_width() without capturing a new scan.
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


# ── Main control loop ─────────────────────────────────────────────────────
while True:
    # Acquire ONE scan — shared by both APF and width estimator
    if not laser.doProcessSimple(scan):
        continue

    point_cloud, repulse_cloud = process_lidar(scan)
    if point_cloud is None:
        continue

    # --- Traversability-aware decision ---
    width             = estimate_corridor_width(scan)
    effective_repulse = get_repulse_strength(width)

    w_str = f"{width:.3f} m" if width is not None else "unknown"
    print(f"corridor width: {w_str} | repulse_strength: {effective_repulse:.1f}")

    # --- APF with binary-switched repulsion ---
    resultant_magnitude, resultant_angle = apf(
        goal_position,
        position,
        point_cloud,
        repulse_cloud,
        d_star_goal,
        attractive_strength,
        q_star,
        effective_repulse,      # <-- this is the only change vs remote_slam.py
    )

    deadreckoning()

    bot.set_motor(0, resultant_magnitude, 0, resultant_magnitude)
    bot.set_pwm_servo(1, resultant_angle)

# ── Cleanup ───────────────────────────────────────────────────────────────
laser.turnOff()
laser.disconnecting()
