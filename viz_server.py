"""
viz_server.py
-------------
Live browser dashboard for the traversability-aware APF robot.

Architecture:
  traversability_runner.py  -->  UDP :5001  -->  this server  -->  SSE  -->  browser

Run alongside the robot control loop:
    Terminal 1:  python3 traversability_runner.py
    Terminal 2:  python3 viz_server.py
    Browser:     http://<jetson-ip>:5000
                 (find IP with: hostname -I)
"""

import json
import socket
import threading
from queue import Empty, Queue

from flask import Flask, Response

app = Flask(__name__)

# Holds the latest frame for SSE consumers.
# maxsize=2: if the browser is slow we drop the oldest frame instead of queuing forever.
_data_queue: Queue = Queue(maxsize=2)

# ── HTML dashboard (embedded so viz_server.py is a single file) ───────────────
HTML = r"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>APF Robot Visualizer</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    background: #12121f;
    color: #dde;
    font-family: 'Courier New', monospace;
    padding: 12px;
    user-select: none;
  }
  h1 {
    text-align: center;
    color: #00d4ff;
    font-size: 18px;
    margin-bottom: 10px;
    letter-spacing: 2px;
  }
  .panels {
    display: flex;
    gap: 12px;
    justify-content: center;
    flex-wrap: wrap;
  }
  .panel { display: flex; flex-direction: column; align-items: center; }
  canvas {
    background: #0a0a18;
    border: 1px solid #2a2a4a;
    border-radius: 4px;
    display: block;
  }
  .panel-label {
    font-size: 11px;
    color: #556;
    margin-top: 4px;
    letter-spacing: 1px;
  }
  .status {
    display: flex;
    flex-wrap: wrap;
    justify-content: center;
    gap: 8px;
    margin-top: 12px;
  }
  .chip {
    background: #0a0a18;
    border: 1px solid #2a2a4a;
    border-radius: 4px;
    padding: 5px 10px;
    font-size: 13px;
    white-space: nowrap;
  }
  .chip .lbl { color: #556; }
  .chip .val { color: #00d4ff; }
  .traversable { color: #00e676 !important; }
  .blocked     { color: #ff4444 !important; }
  #conn-dot {
    display: inline-block;
    width: 9px; height: 9px;
    border-radius: 50%;
    background: #444;
    margin-right: 5px;
    vertical-align: middle;
    transition: background 0.4s;
  }
  #conn-dot.live { background: #00e676; box-shadow: 0 0 6px #00e676; }
</style>
</head>
<body>
<h1>APF ROBOT VISUALIZER</h1>

<div class="panels">
  <div class="panel">
    <canvas id="lidar" width="430" height="430"></canvas>
    <div class="panel-label">LIDAR VIEW — robot-centred</div>
  </div>
  <div class="panel">
    <canvas id="path" width="430" height="430"></canvas>
    <div class="panel-label">PATH VIEW — world frame</div>
  </div>
</div>

<div class="status">
  <div class="chip"><span class="lbl">Pos </span><span class="val" id="s-pos">—</span></div>
  <div class="chip"><span class="lbl">Width </span><span class="val" id="s-width">—</span></div>
  <div class="chip"><span class="lbl">Q* </span><span id="s-qstar" class="val">—</span></div>
  <div class="chip"><span class="lbl">Magnitude </span><span class="val" id="s-mag">—</span></div>
  <div class="chip"><span class="lbl">Servo </span><span class="val" id="s-servo">—</span></div>
  <div class="chip"><span id="conn-dot"></span><span id="s-conn" class="lbl">waiting…</span></div>
</div>

<script>
// ── Constants ─────────────────────────────────────────────────────────────────
const W = 430, H = 430;
const CX = W / 2, CY = H / 2;
const LIDAR_SCALE  = 55;   // px per metre in lidar view
const Q_STAR_M     = 0.8;  // influence radius (must match runner)
const PATH_MAXLEN  = 300;  // positions kept for trail

// ── Canvas contexts ───────────────────────────────────────────────────────────
const lCanvas = document.getElementById('lidar');
const pCanvas = document.getElementById('path');
const lctx    = lCanvas.getContext('2d');
const pctx    = pCanvas.getContext('2d');

// ── State ─────────────────────────────────────────────────────────────────────
let latest    = null;
let pathHist  = [];      // [[x,y], ...]
let lastFrame = 0;       // timestamp of last received frame

// ── Helpers ───────────────────────────────────────────────────────────────────
function toRad(deg) { return deg * Math.PI / 180; }

function drawArrow(ctx, x1, y1, x2, y2, color, lw) {
  const dx = x2 - x1, dy = y2 - y1;
  const angle = Math.atan2(dy, dx);
  const head  = 10;
  ctx.strokeStyle = color;
  ctx.lineWidth   = lw;
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(x2, y2);
  ctx.lineTo(x2 - head * Math.cos(angle - 0.4), y2 - head * Math.sin(angle - 0.4));
  ctx.moveTo(x2, y2);
  ctx.lineTo(x2 - head * Math.cos(angle + 0.4), y2 - head * Math.sin(angle + 0.4));
  ctx.stroke();
}

// ── LiDAR canvas ─────────────────────────────────────────────────────────────
function drawLidar(d) {
  lctx.clearRect(0, 0, W, H);

  // ─ Grid rings ─
  lctx.lineWidth = 1;
  for (let r = 1; r * LIDAR_SCALE < W / 2 + 40; r++) {
    lctx.strokeStyle = '#1c1c30';
    lctx.beginPath();
    lctx.arc(CX, CY, r * LIDAR_SCALE, 0, Math.PI * 2);
    lctx.stroke();
    lctx.fillStyle = '#2a2a50';
    lctx.font = '9px monospace';
    lctx.fillText(r + 'm', CX + r * LIDAR_SCALE + 2, CY - 2);
  }
  // Cross-hairs
  lctx.strokeStyle = '#1c1c30';
  lctx.beginPath(); lctx.moveTo(CX, 0); lctx.lineTo(CX, H); lctx.stroke();
  lctx.beginPath(); lctx.moveTo(0, CY); lctx.lineTo(W, CY); lctx.stroke();

  // ─ q_star circle (dashed red) ─
  lctx.strokeStyle = 'rgba(255,80,80,0.35)';
  lctx.lineWidth = 1.5;
  lctx.setLineDash([4, 4]);
  lctx.beginPath();
  lctx.arc(CX, CY, Q_STAR_M * LIDAR_SCALE, 0, Math.PI * 2);
  lctx.stroke();
  lctx.setLineDash([]);

  // ─ All scan points (blue) ─
  const sx = d.scan_x, sy = d.scan_y;
  lctx.fillStyle = 'rgba(80,140,255,0.55)';
  for (let i = 0; i < sx.length; i++) {
    const px = CX + sx[i] * LIDAR_SCALE;
    const py = CY - sy[i] * LIDAR_SCALE;
    lctx.fillRect(px - 1.5, py - 1.5, 3, 3);
  }

  // ─ Repulsive points (red squares) ─
  const rx = d.rep_x, ry = d.rep_y;
  lctx.fillStyle = 'rgba(255,70,70,0.85)';
  for (let i = 0; i < rx.length; i++) {
    const px = CX + rx[i] * LIDAR_SCALE;
    const py = CY - ry[i] * LIDAR_SCALE;
    lctx.fillRect(px - 3, py - 3, 6, 6);
  }

  // ─ Goal direction (dashed yellow) ─
  const [gx, gy] = d.goal;
  const [px, py, yaw] = d.pos;
  const gdx = gx - px, gdy = gy - py;
  const gLen = Math.sqrt(gdx * gdx + gdy * gdy);
  if (gLen > 0) {
    const ga = Math.atan2(gdy, gdx);
    lctx.strokeStyle = 'rgba(255,220,0,0.7)';
    lctx.lineWidth = 1.5;
    lctx.setLineDash([6, 6]);
    lctx.beginPath();
    lctx.moveTo(CX, CY);
    lctx.lineTo(CX + Math.cos(ga) * 90, CY - Math.sin(ga) * 90);
    lctx.stroke();
    lctx.setLineDash([]);
    // Goal label
    lctx.fillStyle = '#ffcc00';
    lctx.font = '11px monospace';
    const glpx = CX + Math.cos(ga) * 95;
    const glpy = CY - Math.sin(ga) * 95;
    lctx.fillText('GOAL', glpx - 14, glpy + 4);
  }

  // ─ Steering / force arrow (green) ─
  // servo=90 → straight ahead from robot heading, deviation =(servo-90)° left/right
  const servoOffset = d.servo - 90;          // degrees offset from heading
  const headingRad  = toRad(yaw);            // robot heading in world
  const arrowRad    = headingRad + toRad(servoOffset);   // world angle of arrow
  const mag         = Math.min(d.mag / 35 * 80, 85);    // scale to canvas px
  const ax = CX + Math.cos(arrowRad) * mag;
  const ay = CY - Math.sin(arrowRad) * mag;
  drawArrow(lctx, CX, CY, ax, ay, '#00e676', 2.5);

  // ─ Robot body ─
  lctx.fillStyle = '#fff';
  lctx.beginPath();
  lctx.arc(CX, CY, 9, 0, Math.PI * 2);
  lctx.fill();
  // Heading tick (orange)
  lctx.strokeStyle = '#ff8800';
  lctx.lineWidth = 2.5;
  lctx.beginPath();
  lctx.moveTo(CX, CY);
  lctx.lineTo(CX + Math.cos(headingRad) * 18, CY - Math.sin(headingRad) * 18);
  lctx.stroke();
}

// ── Path canvas ───────────────────────────────────────────────────────────────
function drawPath(d) {
  pctx.clearRect(0, 0, W, H);

  if (pathHist.length === 0) {
    pctx.fillStyle = '#2a2a4a';
    pctx.font = '14px monospace';
    pctx.fillText('Waiting for position data…', 80, H / 2);
    return;
  }

  // ─ Compute bounds ─
  const [gx, gy] = d.goal;
  let minX = gx, maxX = gx, minY = gy, maxY = gy;
  pathHist.forEach(([x, y]) => {
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
  });
  const pad = 0.6;
  minX -= pad; maxX += pad; minY -= pad; maxY += pad;
  const spanX = maxX - minX || 1;
  const spanY = maxY - minY || 1;
  const scale = Math.min(W / spanX, H / spanY) * 0.88;
  const offX  = W / 2 - ((minX + maxX) / 2) * scale;
  const offY  = H / 2 + ((minY + maxY) / 2) * scale;
  const tx = x =>  offX + x * scale;
  const ty = y =>  offY - y * scale;

  // ─ Grid ─
  pctx.lineWidth = 1;
  const step = scale >= 100 ? 0.5 : 1;
  const gStart = Math.floor(minX / step) * step;
  for (let v = gStart; v <= maxX + step; v += step) {
    const xpx = tx(v);
    if (xpx < 0 || xpx > W) continue;
    pctx.strokeStyle = '#1c1c30';
    pctx.beginPath(); pctx.moveTo(xpx, 0); pctx.lineTo(xpx, H); pctx.stroke();
    pctx.fillStyle = '#2a2a50'; pctx.font = '9px monospace';
    pctx.fillText(v.toFixed(step < 1 ? 1 : 0), xpx + 2, H - 4);
  }
  const gStartY = Math.floor(minY / step) * step;
  for (let v = gStartY; v <= maxY + step; v += step) {
    const ypx = ty(v);
    if (ypx < 0 || ypx > H) continue;
    pctx.strokeStyle = '#1c1c30';
    pctx.beginPath(); pctx.moveTo(0, ypx); pctx.lineTo(W, ypx); pctx.stroke();
    pctx.fillStyle = '#2a2a50'; pctx.font = '9px monospace';
    pctx.fillText(v.toFixed(step < 1 ? 1 : 0), 2, ypx - 2);
  }

  // ─ Path trail (fades from transparent to opaque) ─
  for (let i = 1; i < pathHist.length; i++) {
    const alpha = (i / pathHist.length) * 0.9 + 0.1;
    pctx.strokeStyle = `rgba(0,180,255,${alpha.toFixed(2)})`;
    pctx.lineWidth = 2;
    pctx.beginPath();
    pctx.moveTo(tx(pathHist[i - 1][0]), ty(pathHist[i - 1][1]));
    pctx.lineTo(tx(pathHist[i][0]),     ty(pathHist[i][1]));
    pctx.stroke();
  }

  // ─ Goal star ─
  pctx.fillStyle  = '#00e676';
  pctx.font       = '22px sans-serif';
  pctx.fillText('★', tx(gx) - 10, ty(gy) + 8);

  // ─ Current position ─
  const [cpx, cpy] = d.pos;
  pctx.fillStyle   = '#ff4444';
  pctx.beginPath();
  pctx.arc(tx(cpx), ty(cpy), 7, 0, Math.PI * 2);
  pctx.fill();
  pctx.strokeStyle = '#fff';
  pctx.lineWidth   = 1.5;
  pctx.stroke();
}

// ── Status strip ──────────────────────────────────────────────────────────────
function updateStatus(d) {
  const [x, y, yaw] = d.pos;
  document.getElementById('s-pos').textContent =
    `${x.toFixed(2)}, ${y.toFixed(2)}, ${yaw.toFixed(1)}°`;

  document.getElementById('s-width').textContent =
    d.width !== null ? `${d.width.toFixed(3)} m` : 'unknown';

  const qEl = document.getElementById('s-qstar');
  if (d.eff_rep === 0) {
    qEl.textContent  = 'OFF – traversable';
    qEl.className    = 'traversable';
  } else {
    qEl.textContent  = `ON – ${d.eff_rep.toFixed(1)}`;
    qEl.className    = 'blocked';
  }

  document.getElementById('s-mag').textContent   = d.mag.toFixed(2);
  document.getElementById('s-servo').textContent = `${d.servo.toFixed(1)}°`;
}

// ── Connection indicator ──────────────────────────────────────────────────────
function checkConnection() {
  const dot  = document.getElementById('conn-dot');
  const label = document.getElementById('s-conn');
  const age  = Date.now() - lastFrame;
  if (lastFrame && age < 2000) {
    dot.className   = 'live';
    label.textContent = `live  ${(1000 / Math.max(age, 1)).toFixed(0)} fps`;
  } else {
    dot.className   = '';
    label.textContent = lastFrame ? 'stalled' : 'waiting…';
  }
}
setInterval(checkConnection, 500);

// ── Render loop ───────────────────────────────────────────────────────────────
function render() {
  if (latest) {
    drawLidar(latest);
    drawPath(latest);
    updateStatus(latest);
  }
  requestAnimationFrame(render);
}
render();

// ── SSE connection ────────────────────────────────────────────────────────────
const es = new EventSource('/stream');
es.onmessage = function(e) {
  const d = JSON.parse(e.data);
  latest    = d;
  lastFrame = Date.now();
  const [x, y] = d.pos;
  pathHist.push([x, y]);
  if (pathHist.length > """ + str(300) + r""") pathHist.shift();
};
es.onerror = function() {
  document.getElementById('s-conn').textContent = 'connection error';
};
</script>
</body>
</html>
"""


# ── UDP listener ──────────────────────────────────────────────────────────────
def _udp_listener() -> None:
    """Receive telemetry datagrams from traversability_runner.py and queue them."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 5001))
    print("[viz] UDP listener ready on :5001")
    while True:
        try:
            raw, _ = sock.recvfrom(65536)
            data = json.loads(raw.decode())
            # Non-blocking enqueue — drop oldest frame if queue is full
            if _data_queue.full():
                try:
                    _data_queue.get_nowait()
                except Empty:
                    pass
            _data_queue.put_nowait(data)
        except Exception:
            pass  # malformed packet — ignore


# ── Flask routes ──────────────────────────────────────────────────────────────
@app.route("/")
def index():
    return HTML


@app.route("/stream")
def stream():
    """Server-Sent Events endpoint — pushes one JSON frame per LiDAR tick."""
    def generate():
        while True:
            try:
                data = _data_queue.get(timeout=1.0)
                yield f"data: {json.dumps(data)}\n\n"
            except Empty:
                yield ": keepalive\n\n"   # prevent browser timeout

    return Response(generate(), mimetype="text/event-stream",
                    headers={"Cache-Control": "no-cache",
                             "X-Accel-Buffering": "no"})


# ── Entry point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    t = threading.Thread(target=_udp_listener, daemon=True)
    t.start()

    import subprocess, sys
    try:
        ip = subprocess.check_output(["hostname", "-I"], text=True).split()[0]
    except Exception:
        ip = "localhost"
    print(f"[viz] Dashboard → http://{ip}:5000")
    print("[viz] Start traversability_runner.py in another terminal to stream data.")

    app.run(host="0.0.0.0", port=5000, threaded=True)
