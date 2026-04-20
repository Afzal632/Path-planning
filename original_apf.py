"""
original_apf.py
---------------
Classical Artificial Potential Field (APF) — no traversability logic.

Identical behaviour to remote_slam.py but with:
  - Improved LiDAR port detection (Silicon Labs CP2102 vs CH340)
  - try/except/finally cleanup block
  - Goal-reached check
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

# ── Lidar setup ───────────────────────────────────────────────────────────
import glob as _glob, subprocess as _sp

def _find_lidar_port():
    for dev in sorted(_glob.glob("/dev/ttyUSB*")):
        try:
            info = _sp.check_output(["udevadm", "info", dev], text=True)
            if "10c4" in info:   # Silicon Labs CP2102 = YDLidar TG30
                return dev
        except Exception:
            pass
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
q_star              = 0.3 #0.8
repulse_strength    = 9
d_star_goal         = 0.8
attractive_strength = 100
ROBOT_HALF_WIDTH    = 0.095 # metres (half of 0.19 m chassis)

# ── Waypoint-based navigation ─────────────────────────────────────────────
WAYPOINTS         = json.loads(_args.waypoints)
_current_wp_idx   = 0
goal_position     = list(WAYPOINTS[0])
GOAL_THRESHOLD    = 0.30  # metres — also used as inter-waypoint acceptance radius


# ── Metrics recorder ──────────────────────────────────────────────────────
recorder = MetricsRecorder(
    trial_id         = _args.trial,
    planner_name     = "classical_apf",
    corridor_type    = _args.corridor,
    robot_half_width = ROBOT_HALF_WIDTH,
    output_file      = _args.output,
    timeout          = _args.timeout,
)

# ── LiDAR → APF arrays ───────────────────────────────────────────────────
def process_lidar(scan):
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


# ── Dead reckoning ────────────────────────────────────────────────────────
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
_trial_finished = False   # guard so finish() is never called twice

try:
    while True:
        if not laser.doProcessSimple(scan):
            continue

        point_cloud, repulse_cloud = process_lidar(scan)
        if point_cloud is None:
            continue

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
                "mag":    float(resultant_magnitude),
                "servo":  float(resultant_angle),
            }).encode()
            _viz_sock.sendto(_payload, ("127.0.0.1", 5001))
        except Exception:
            pass

except KeyboardInterrupt:
    print("\n[stop] Ctrl+C received — stopping robot.")
    if not _trial_finished:
        recorder.finish(success=False)
        _trial_finished = True

finally:
    bot.set_motor(0, 0, 0, 0)
    bot.set_pwm_servo(1, 90)
    print("[stop] Motors off, servo centred.")
    laser.turnOff()
    laser.disconnecting()
    _viz_proc.terminate()
