"""
dwa_runner.py
-------------
Dynamic Window Approach (DWA) local planner — baseline comparison.

DWA samples (v, ω) pairs within the dynamic window (velocity constraints),
simulates short trajectories, and rejects any trajectory whose minimum
clearance to any obstacle falls below MIN_CLEARANCE_M.

At narrow corridor entrances all forward trajectories violate the clearance
threshold, so the planner outputs v=0 and the robot stalls.  This is the
expected baseline failure mode documented in the comparison experiment.

Parameters here match conservative ROS navigation stack defaults.

Run:
    python dwa_runner.py --trial 1 --corridor parallel_40cm
    python dwa_runner.py --trial 1 --corridor converging --output metrics_log.csv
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

from metrics_recorder import MetricsRecorder

# ── CLI ───────────────────────────────────────────────────────────────────
_parser = argparse.ArgumentParser()
_parser.add_argument("--trial",     type=int,   default=1,                 help="Trial number")
_parser.add_argument("--corridor",  type=str,   default="unknown",         help="Corridor type")
_parser.add_argument("--output",    type=str,   default="metrics_log.csv", help="CSV output file")
_parser.add_argument("--waypoints", type=str,   default="[[0.0, 2.5]]",
                     help='JSON list of [x,y] waypoints e.g. \'[[0,1.1],[1.5,1.5]]\'')
_parser.add_argument("--timeout",   type=float, default=30.0,              help="Trial timeout in seconds")
_args = _parser.parse_args()

# ── Live visualiser (viz_plot.py) — launched automatically ───────────────
_viz_script = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viz_plot.py")
_viz_proc   = _viz_sp.Popen([sys.executable, _viz_script])

# ── LiDAR port detection (same logic as traversability_runner.py) ─────────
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
laser.setlidaropt(ydlidar.LidarPropSerialPort,       port)
laser.setlidaropt(ydlidar.LidarPropSerialBaudrate,   512000)
laser.setlidaropt(ydlidar.LidarPropLidarType,        ydlidar.TYPE_TOF)
laser.setlidaropt(ydlidar.LidarPropDeviceType,       ydlidar.YDLIDAR_TYPE_SERIAL)
laser.setlidaropt(ydlidar.LidarPropScanFrequency,    15.0)
laser.setlidaropt(ydlidar.LidarPropSampleRate,       20)
laser.setlidaropt(ydlidar.LidarPropSingleChannel,    False)
laser.setlidaropt(ydlidar.LidarPropMaxAngle,         180.0)
laser.setlidaropt(ydlidar.LidarPropMinAngle,        -180.0)
laser.setlidaropt(ydlidar.LidarPropMaxRange,         32.0)
laser.setlidaropt(ydlidar.LidarPropMinRange,         0.01)
scan = ydlidar.LaserScan()
lidar_init = laser.initialize() and laser.turnOn()

# ── Robot ─────────────────────────────────────────────────────────────────
bot = Rosmaster()
bot.create_receive_threading()

# ── Dead-reckoning state (identical to original_apf.py) ──────────────────
position = np.array([0.0, 0.0, 90.0])   # [x, y, yaw_degrees]

bot.get_motor_encoder()
time.sleep(1)
_, prev_left_encoder, _, prev_right_encoder = bot.get_motor_encoder()

encoder_to_meter: float = 1 / (2 * math.pi * 0.03) * 850
_, _, yaw = bot.get_imu_attitude_data()

fix_angel_drift: float = yaw - 90
robot_running: bool    = False
yaw_final              = yaw
yaw_init               = yaw

# ── Robot geometry ────────────────────────────────────────────────────────
ROBOT_HALF_WIDTH = 0.095   # metres  (half of 0.19 m chassis)
WHEELBASE_M      = 0.17    # metres  (Yahboom R2 approximate wheelbase)

# ── Goal / Waypoints ──────────────────────────────────────────────────────
WAYPOINTS         = json.loads(_args.waypoints)
_current_wp_idx   = 0
goal_position     = list(WAYPOINTS[0])
GOAL_THRESHOLD    = 0.40   # metres — larger than APF planners (0.30 m) because DWA
                           #           stops MIN_CLEARANCE_M short of the exit wall and
                           #           accumulates more x-drift during steering corrections

# ──────────────────────────────────────────────────────────────────────────
# DWA parameters  (conservative defaults — match ROS navigation stack)
# ──────────────────────────────────────────────────────────────────────────
MAX_V_MS     = 0.30    # m/s   maximum forward speed
MIN_V_MS     = 0.00    # m/s   no reverse
MAX_OMEGA    = 1.0     # rad/s maximum angular velocity
MAX_ACCEL    = 0.50    # m/s²  linear acceleration limit per control step
MAX_ALPHA    = 1.50    # rad/s² angular acceleration limit per control step

SIM_DT       = 0.10    # s     simulation timestep
PREDICT_TIME = 1.50    # s     trajectory look-ahead horizon

V_SAMPLES    = 5       # number of linear velocity samples in window
W_SAMPLES    = 11      # number of angular velocity samples in window

# Minimum clearance to any obstacle along a candidate trajectory.
# Conservative default: robot inscribed radius + 0.10 m inflation buffer.
# At a 24 cm corridor the side-wall clearance from robot centre is only
# ~12 cm; all forward trajectories fail this check → DWA stalls.
MIN_CLEARANCE_M = 0.12  # metres

# Scoring weights (heading alignment, obstacle clearance, forward speed)
W_HEADING   = 0.8
W_CLEARANCE = 0.2
W_SPEED     = 0.1

# Motor / servo scale factors
MOTOR_SCALE  = 35.0 / MAX_V_MS   # map m/s → APF magnitude (0-35)
SERVO_GAIN   = 2.0                # degrees of servo per degree of steering angle

# ── Telemetry socket (viz_plot.py listens on UDP :5001) ──────────────────
_viz_sock = _socket.socket(_socket.AF_INET, _socket.SOCK_DGRAM)

# ── Velocity state (current commanded velocities) ─────────────────────────
_cur_v = 0.0
_cur_w = 0.0


# ── Dead reckoning (identical to original_apf.py) ─────────────────────────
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


# ── LiDAR → obstacle points in robot body frame ───────────────────────────
# Coordinate convention (matches narrow.py mount orientation):
#   LIDAR angle ≈ π rad  =  robot forward (+x_body)
#   x_body = -r * cos(a),  y_body = -r * sin(a)
#   (equivalent to rotating the LIDAR frame by π)
def get_obstacles(scan):
    """
    Return Nx2 array of obstacle (x, y) positions in robot body frame.
    x > 0  = forward,  y > 0  = left.
    Filters out invalid ranges and the blind spot near angle=0 (robot rear).
    """
    pts = []
    for point in scan.points:
        r = point.range
        a = point.angle          # radians, 0=rear, π=forward
        if r < MIN_CLEARANCE_M or r > 6.0:   # exclude robot body / near-range artifact
            continue
        if -0.7 < a < 0.7:      # exclude rear blind spot (same as process_lidar)
            continue
        x_body = -r * math.cos(a)   # forward component
        y_body = -r * math.sin(a)   # lateral component
        pts.append((x_body, y_body))
    return np.array(pts) if pts else np.zeros((0, 2))


# ── Trajectory simulation (unicycle model, robot body frame) ──────────────
def _simulate(v, w):
    """
    Simulate a unicycle trajectory starting at robot origin facing +x.
    Returns list of (x, y) waypoints over PREDICT_TIME seconds.
    """
    x, y, θ = 0.0, 0.0, 0.0
    traj = [(x, y)]
    steps = int(PREDICT_TIME / SIM_DT)
    for _ in range(steps):
        x += v * math.cos(θ) * SIM_DT
        y += v * math.sin(θ) * SIM_DT
        θ += w * SIM_DT
        traj.append((x, y))
    return traj


def _min_clearance(traj, obstacles):
    """Minimum distance from any obstacle to any trajectory waypoint."""
    if len(obstacles) == 0:
        return float("inf")
    best = float("inf")
    for (tx, ty) in traj:
        d = np.min(np.hypot(obstacles[:, 0] - tx, obstacles[:, 1] - ty))
        if d < best:
            best = d
    return best


def _heading_score(traj, gx, gy):
    """Score how well the trajectory end-heading aligns with the goal direction."""
    if len(traj) < 2:
        return 0.0
    ex, ey    = traj[-1]
    dx, dy    = traj[-1][0] - traj[-2][0], traj[-1][1] - traj[-2][1]
    traj_hdg  = math.atan2(dy, dx)
    goal_hdg  = math.atan2(gy - ey, gx - ex)
    err       = abs(math.atan2(math.sin(goal_hdg - traj_hdg),
                               math.cos(goal_hdg - traj_hdg)))
    return math.pi - err   # maximum π when perfectly aligned


# ── DWA main function ─────────────────────────────────────────────────────
def dwa_step(cur_v, cur_w, goal_body, obstacles):
    """
    One DWA planning step.

    Parameters
    ----------
    cur_v, cur_w  : current linear/angular velocity (m/s, rad/s)
    goal_body     : (gx, gy) goal in robot body frame (m)
    obstacles     : Nx2 array of obstacle positions in body frame (m)

    Returns
    -------
    best_v        : commanded linear velocity (m/s)
    best_w        : commanded angular velocity (rad/s)
    motor_mag     : integer motor magnitude (0-35 scale)
    servo_angle   : integer servo angle (0-180, 90 = straight)
    """
    gx, gy = goal_body

    # Dynamic window: reachable velocities within one control step
    v_lo = max(MIN_V_MS,  cur_v - MAX_ACCEL * SIM_DT)
    v_hi = min(MAX_V_MS,  cur_v + MAX_ACCEL * SIM_DT)
    w_lo = max(-MAX_OMEGA, cur_w - MAX_ALPHA * SIM_DT)
    w_hi = min( MAX_OMEGA, cur_w + MAX_ALPHA * SIM_DT)

    best_score = -float("inf")
    best_v, best_w = 0.0, 0.0
    valid_found    = False

    for sv in np.linspace(v_lo, v_hi, V_SAMPLES):
        for sw in np.linspace(w_lo, w_hi, W_SAMPLES):
            traj      = _simulate(sv, sw)
            clearance = _min_clearance(traj, obstacles)

            # ── Core DWA rejection: insufficient clearance ──────────────
            # At narrow corridor entrances every forward trajectory fails
            # this check → DWA stalls (cannot find a valid path through).
            if clearance < MIN_CLEARANCE_M:
                continue

            h_score = _heading_score(traj, gx, gy)  # [0, π]
            c_score = min(clearance, 1.0)            # cap at 1 m for normalisation
            s_score = sv / MAX_V_MS                  # [0, 1]

            score = W_HEADING * h_score + W_CLEARANCE * c_score + W_SPEED * s_score

            if score > best_score:
                best_score  = score
                best_v, best_w = sv, sw
                valid_found = True

    if not valid_found:
        # No safe trajectory found — stop (DWA failure mode at narrow passage)
        return 0.0, 0.0, 0, 90

    # ── Convert to motor + servo commands ─────────────────────────────────
    motor_mag = int(min(35, best_v * MOTOR_SCALE))

    # Ackermann approximation: δ = arctan(ω·L / v)
    if best_v > 0.01:
        steer_rad = math.atan2(best_w * WHEELBASE_M, best_v)
    else:
        steer_rad = 0.0
    servo_angle = int(90 - math.degrees(steer_rad) * SERVO_GAIN)
    servo_angle = max(0, min(180, servo_angle))

    return best_v, best_w, motor_mag, servo_angle


# ── Metrics recorder ──────────────────────────────────────────────────────
recorder = MetricsRecorder(
    trial_id         = _args.trial,
    planner_name     = "dwa",
    corridor_type    = _args.corridor,
    robot_half_width = ROBOT_HALF_WIDTH,
    output_file      = _args.output,
    timeout          = _args.timeout,
)

# ── Main control loop ─────────────────────────────────────────────────────
_trial_finished = False

try:
    while True:
        if not laser.doProcessSimple(scan):
            continue

        obstacles = get_obstacles(scan)

        # Goal in robot body frame
        pos_θ_rad = math.radians(position[2])
        dx_world  = goal_position[0] - position[0]
        dy_world  = goal_position[1] - position[1]
        gx_body   =  dx_world * math.cos(pos_θ_rad) + dy_world * math.sin(pos_θ_rad)
        gy_body   = -dx_world * math.sin(pos_θ_rad) + dy_world * math.cos(pos_θ_rad)

        _cur_v, _cur_w, motor_mag, servo_angle = dwa_step(
            _cur_v, _cur_w, (gx_body, gy_body), obstacles
        )

        print(
            f"DWA | v={_cur_v:.3f} m/s | ω={_cur_w:.3f} rad/s | "
            f"motor={motor_mag} | servo={servo_angle} | "
            f"obstacles={len(obstacles)}"
        )

        deadreckoning()

        # Use motor_mag as magnitude for metrics (same 0-35 scale as APF planners)
        recorder.update(float(motor_mag), scan, pos_xy=position, servo_angle=float(servo_angle))

        if recorder.timed_out():
            print("[timeout] 30 s — marking trial failed.")
            recorder.finish(success=False)
            _trial_finished = True
            break

        dist_to_goal = math.hypot(
            goal_position[0] - position[0],
            goal_position[1] - position[1],
        )
        if dist_to_goal < GOAL_THRESHOLD:
            if _current_wp_idx < len(WAYPOINTS) - 1:
                _current_wp_idx += 1
                goal_position[:] = WAYPOINTS[_current_wp_idx]
                print(f"[wp] Waypoint reached — advancing to [{goal_position[0]:.2f}, {goal_position[1]:.2f}]")
            else:
                print(f"[goal] Reached final goal ({dist_to_goal:.3f} m) — stopping.")
                recorder.finish(success=True)
                _trial_finished = True
                break

        bot.set_motor(0, motor_mag, 0, motor_mag)
        bot.set_pwm_servo(1, servo_angle)

        # ── Send telemetry to viz_plot.py (fire-and-forget) ───────────────
        try:
            # rep_x/rep_y = obstacles within MIN_CLEARANCE_M (caused rejection)
            if len(obstacles) > 0:
                dists     = np.hypot(obstacles[:, 0], obstacles[:, 1])
                close_mask = dists < MIN_CLEARANCE_M
                rep_pts   = obstacles[close_mask]
                rep_x     = rep_pts[:, 0].tolist() if rep_pts.size else []
                rep_y     = rep_pts[:, 1].tolist() if rep_pts.size else []
                scan_x    = obstacles[:, 0].tolist()
                scan_y    = obstacles[:, 1].tolist()
            else:
                scan_x = rep_x = rep_y = scan_y = []

            _payload = json.dumps({
                "scan_x":  scan_x,
                "scan_y":  scan_y,
                "rep_x":   rep_x,
                "rep_y":   rep_y,
                "pos":     position.tolist(),
                "goal":    goal_position,
                "width":   None,
                "eff_rep": 0.0 if motor_mag > 0 else 9.0,
                "mag":     float(motor_mag),
                "servo":   float(servo_angle),
                "dwa_v":   float(_cur_v),
                "dwa_w":   float(_cur_w),
            }).encode()
            _viz_sock.sendto(_payload, ("127.0.0.1", 5001))
        except Exception:
            pass  # viz is optional — never interrupt the control loop

except KeyboardInterrupt:
    print("\n[stop] Ctrl+C — stopping robot.")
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
