"""
viz_plot.py
-----------
Live matplotlib visualiser + run logger for traversability_runner / original_apf.

Launched automatically by the runner scripts — do NOT run alongside viz_server.py.

After every run, frames are saved to run_log.jsonl (same folder).
Ask Claude to read that file for post-run analysis.
"""

import json
import os
import socket
import threading
import time
from collections import deque

# ── Config ────────────────────────────────────────────────────────────────────
UDP_PORT      = 5001
HISTORY       = 200
ROBOT_WIDTH   = 0.19
SAFETY_MARGIN = 0.05
THRESHOLD     = ROBOT_WIDTH + SAFETY_MARGIN   # 0.24 m

# ── Run log ───────────────────────────────────────────────────────────────────
_LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "run_log.jsonl")

# ── Shared state ──────────────────────────────────────────────────────────────
_lock        = threading.Lock()
_latest      = None
_width_hist  = deque(maxlen=HISTORY)
_rep_hist    = deque(maxlen=HISTORY)
_mag_hist    = deque(maxlen=HISTORY)
_path_x      = deque(maxlen=HISTORY)
_path_y      = deque(maxlen=HISTORY)


def _udp_thread(log_fh):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", UDP_PORT))
    sock.settimeout(1.0)
    print(f"[viz_plot] UDP :{UDP_PORT} ready  |  log → {_LOG_FILE}")
    global _latest
    while True:
        try:
            raw, _ = sock.recvfrom(65536)
            frame = json.loads(raw.decode())

            # ── Log (drop heavy point-cloud arrays, keep everything else) ──
            entry = {k: v for k, v in frame.items() if k not in ("scan_x", "scan_y")}
            entry["t"]           = round(time.monotonic(), 3)
            entry["n_scan_pts"]  = len(frame.get("scan_x", []))
            entry["n_repul_pts"] = len(frame.get("rep_x",  []))
            log_fh.write(json.dumps(entry) + "\n")
            log_fh.flush()

            with _lock:
                _latest = frame
                w = frame.get("width")
                _width_hist.append(w if w is not None else float("nan"))
                _rep_hist.append(frame.get("eff_rep", frame.get("repulse_strength", 9)))
                _mag_hist.append(frame.get("mag", 0))
                _path_x.append(frame["pos"][0])
                _path_y.append(frame["pos"][1])

        except socket.timeout:
            continue
        except Exception:
            continue


# ── Main ──────────────────────────────────────────────────────────────────────
if __name__ == "__main__":
    import matplotlib
    matplotlib.use("TkAgg")
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.animation import FuncAnimation

    # ── Open log file ─────────────────────────────────────────────────────────
    log_fh = open(_LOG_FILE, "w")

    # ── Start UDP listener ────────────────────────────────────────────────────
    t = threading.Thread(target=_udp_thread, args=(log_fh,), daemon=True)
    t.start()

    # ── Build figure ──────────────────────────────────────────────────────────
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.patch.set_facecolor("#0d0d1a")
    for ax in axes.flat:
        ax.set_facecolor("#0a0a18")
        ax.tick_params(colors="#8888aa")
        for spine in ax.spines.values():
            spine.set_edgecolor("#2a2a4a")

    ax_lidar, ax_corr, ax_path, ax_ts = (
        axes[0, 0], axes[0, 1], axes[1, 0], axes[1, 1]
    )

    # ── LiDAR panel ───────────────────────────────────────────────────────────
    ax_lidar.set_title("LiDAR — robot frame", color="#00d4ff", fontsize=10)
    ax_lidar.set_aspect("equal")
    ax_lidar.set_xlim(-4, 4)
    ax_lidar.set_ylim(-4, 4)
    ax_lidar.set_xlabel("x (m)", color="#8888aa", fontsize=8)
    ax_lidar.set_ylabel("y (m)", color="#8888aa", fontsize=8)
    for r in [1, 2, 3]:
        c = plt.Circle((0, 0), r, color="#1c1c30", fill=False, lw=0.7)
        ax_lidar.add_patch(c)
        ax_lidar.text(r + 0.05, 0.05, f"{r}m", color="#2a2a50", fontsize=7)
    q_circle = plt.Circle((0, 0), 0.8, color="red", fill=False,
                           lw=1, linestyle="--", alpha=0.4)
    ax_lidar.add_patch(q_circle)

    sc_scan  = ax_lidar.scatter([], [], s=3,  c="#5090ff", alpha=0.6, label="scan")
    sc_repul = ax_lidar.scatter([], [], s=18, c="red",     alpha=0.85,
                                marker="s", label="repulsive")
    arr_goal  = ax_lidar.annotate("", xy=(0, 0.5), xytext=(0, 0),
                                  arrowprops=dict(arrowstyle="->",
                                                  color="#ffcc00", lw=1.5))
    arr_force = ax_lidar.annotate("", xy=(0, 0.3), xytext=(0, 0),
                                  arrowprops=dict(arrowstyle="->",
                                                  color="#00e676", lw=2))
    ax_lidar.plot(0, 0, "wo", ms=9)
    ax_lidar.legend(loc="upper right", fontsize=7, facecolor="#0a0a18",
                    framealpha=0.7)
    status_text = ax_lidar.text(-3.9, -3.7, "", color="#00d4ff", fontsize=8,
                                va="bottom", fontfamily="monospace")

    # ── Corridor width panel ───────────────────────────────────────────────────
    ax_corr.set_title("Corridor width estimate", color="#00d4ff", fontsize=10)
    ax_corr.set_xlim(0, HISTORY)
    ax_corr.set_ylim(0, 1.5)
    ax_corr.set_xlabel("tick", color="#8888aa", fontsize=8)
    ax_corr.set_ylabel("width (m)", color="#8888aa", fontsize=8)
    ax_corr.axhline(THRESHOLD,    color="yellow", lw=1,   linestyle="--",
                    label=f"threshold {THRESHOLD:.2f} m")
    ax_corr.axhline(ROBOT_WIDTH,  color="orange", lw=0.8, linestyle=":",
                    label=f"robot {ROBOT_WIDTH:.2f} m")
    ax_corr.axhspan(0, THRESHOLD,  color="red",   alpha=0.07)
    ax_corr.axhspan(THRESHOLD, 1.5, color="green", alpha=0.07)
    line_width, = ax_corr.plot([], [], color="#00d4ff", lw=1.5, label="est. width")
    ax_corr.legend(loc="upper right", fontsize=7, facecolor="#0a0a18",
                   framealpha=0.7)

    # ── Path panel ────────────────────────────────────────────────────────────
    ax_path.set_title("Path trail — world frame", color="#00d4ff", fontsize=10)
    ax_path.set_aspect("equal")
    ax_path.set_xlabel("x (m)", color="#8888aa", fontsize=8)
    ax_path.set_ylabel("y (m)", color="#8888aa", fontsize=8)
    line_path, = ax_path.plot([], [], color="#0080ff", lw=1.5, alpha=0.8)
    dot_cur  = ax_path.plot([], [], "ro", ms=7)[0]
    dot_goal = ax_path.plot([], [], "g*", ms=12)[0]

    # ── Time-series panel ─────────────────────────────────────────────────────
    ax_ts.set_title("Time series", color="#00d4ff", fontsize=10)
    ax_ts.set_xlim(0, HISTORY)
    ax_ts.set_ylim(-0.5, 12)
    ax_ts.set_xlabel("tick", color="#8888aa", fontsize=8)
    ax_ts_r = ax_ts.twinx()
    ax_ts_r.set_ylim(-0.05, 1.0)
    ax_ts_r.tick_params(colors="#8888aa")
    line_rep,  = ax_ts.plot([], [], color="red",     lw=1.5, label="repulse str.")
    line_mag,  = ax_ts.plot([], [], color="#00e676",  lw=1.2, label="APF magnitude",
                             alpha=0.8)
    line_wrep, = ax_ts_r.plot([], [], color="yellow", lw=1, linestyle="--",
                               label="width (norm.)", alpha=0.8)
    ax_ts.legend(loc="upper left",  fontsize=7, facecolor="#0a0a18",
                 framealpha=0.7)
    ax_ts_r.legend(loc="upper right", fontsize=7, facecolor="#0a0a18",
                   framealpha=0.7)

    fig.tight_layout(pad=2.0)
    plt.pause(0.1)   # force the window to actually appear before the loop starts

    # ── Update ────────────────────────────────────────────────────────────────
    def _update(_frame):
        with _lock:
            d   = _latest
            wh  = list(_width_hist)
            rh  = list(_rep_hist)
            mh  = list(_mag_hist)
            px  = list(_path_x)
            py  = list(_path_y)

        if d is None:
            return

        sx = np.array(d.get("scan_x", []))
        sy = np.array(d.get("scan_y", []))
        rx = np.array(d.get("rep_x",  []))
        ry = np.array(d.get("rep_y",  []))

        if sx.size:
            sc_scan.set_offsets(np.c_[sx, sy])
        sc_repul.set_offsets(np.c_[rx, ry] if rx.size else np.empty((0, 2)))

        gx_w, gy_w       = d["goal"]
        pos_x, pos_y, yaw_deg = d["pos"]
        gdx, gdy = gx_w - pos_x, gy_w - pos_y
        glen = np.hypot(gdx, gdy)
        if glen > 0:
            scale = min(glen, 2.0)
            arr_goal.xy     = (gdx / glen * scale, gdy / glen * scale)
            arr_goal.xytext = (0, 0)

        servo     = d.get("servo", 90)
        mag       = d.get("mag", 0)
        yaw_rad   = np.radians(yaw_deg)
        arrow_rad = yaw_rad + np.radians(servo - 90)
        fscale    = min(mag / 30, 1.5)
        arr_force.xy     = (np.cos(arrow_rad) * fscale, np.sin(arrow_rad) * fscale)
        arr_force.xytext = (0, 0)

        w       = d.get("width")
        eff_rep = d.get("eff_rep", d.get("repulse_strength", "?"))
        w_str   = f"{w:.3f} m" if w is not None else "unknown"
        status_text.set_text(
            f"width: {w_str}  |  repulse: {eff_rep}  |  "
            f"{'TRAVERSABLE' if eff_rep == 0 else 'BLOCKED'}\n"
            f"pos: ({pos_x:.2f}, {pos_y:.2f})  yaw: {yaw_deg:.1f}°"
        )
        status_text.set_color("#00e676" if eff_rep == 0 else "#ff4444")

        n, xs = len(wh), list(range(len(wh)))
        clean = [v for v in wh if not np.isnan(v)]
        if clean:
            ymax = max(max(clean) * 1.3, 0.6)
            ax_corr.set_ylim(0, ymax)
        line_width.set_data(xs, wh)
        ax_corr.set_xlim(0, max(n, HISTORY))

        if px:
            line_path.set_data(px, py)
            dot_cur.set_data([px[-1]], [py[-1]])
            dot_goal.set_data([gx_w], [gy_w])
            m = 0.5
            ax_path.set_xlim(min(px + [gx_w]) - m, max(px + [gx_w]) + m)
            ax_path.set_ylim(min(py + [gy_w]) - m, max(py + [gy_w]) + m)

        n2, xs2 = len(rh), list(range(len(rh)))
        line_rep.set_data(xs2, rh)
        line_mag.set_data(xs2, mh)
        wh_norm = [v / 1.5 if not np.isnan(v) else float("nan") for v in wh]
        line_wrep.set_data(xs2, wh_norm[:n2])
        ax_ts.set_xlim(0, max(n2, HISTORY))

    ani = FuncAnimation(fig, _update, interval=80, cache_frame_data=False)
    plt.show()
    log_fh.close()
