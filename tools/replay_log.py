#!/usr/bin/env python3
"""
Pixhawk 2.4.8 Interactive 3D Drone Flight Replay Simulator.
Reconstructs 3D attitude (Mahony AHRS), altitude, and flight events from
Blackbox .BIN logs or ASCII telemetry .log files into a standalone HTML5 3D player.

Zero external dependencies (Python 3 standard library only).

Usage:
    python tools/replay_log.py logs/LOG0143.BIN
    python tools/replay_log.py logs/LOG0143.BIN -o logs/flight_replay.html --no-open
"""

import argparse
import json
import math
import os
import re
import struct
import webbrowser

HEADER_MAGIC = b"PX4_BBOX"
PACKET_MAGIC = b"\xbb\x58"
TYPE_SENSOR = 0x01
TYPE_EVENT = 0x02
TYPE_FAST_IMU = 0x03

SENSOR_FMT = "<I 3f 3f 3f f f f H H B B"
SENSOR_SIZE = struct.calcsize(SENSOR_FMT)
FAST_IMU_FMT = "<I 3f 3f B"
FAST_IMU_SIZE = struct.calcsize(FAST_IMU_FMT)


def wrap_pi(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class MahonyAHRS:
    """Pure-Python Mahony AHRS matching firmware NED/FRD conventions."""

    def __init__(self, kp=1.2, ki=0.05, kp_mag=0.8):
        self.kp = kp
        self.ki = ki
        self.kp_mag = kp_mag
        self.q0, self.q1, self.q2, self.q3 = 1.0, 0.0, 0.0, 0.0
        self.ix, self.iy, self.iz = 0.0, 0.0, 0.0
        self.initialized = False

    def init_from_accel_mag(self, ax, ay, az, mx, my, mz):
        roll = math.atan2(-ay, -az)
        pitch = math.atan2(ax, math.hypot(ay, az))
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        hx = mx * cp + my * sp * sr + mz * sp * cr
        hy = my * cr - mz * sr
        yaw = math.atan2(-hy, hx) if (hx * hx + hy * hy) > 1e-6 else 0.0

        cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
        cp2, sp2 = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
        cr2, sr2 = math.cos(roll * 0.5), math.sin(roll * 0.5)
        self.q0 = cr2 * cp2 * cy + sr2 * sp2 * sy
        self.q1 = sr2 * cp2 * cy - cr2 * sp2 * sy
        self.q2 = cr2 * sp2 * cy + sr2 * cp2 * sy
        self.q3 = cr2 * cp2 * sy - sr2 * sp2 * cy
        self._norm()
        self.initialized = True

    def _norm(self):
        n = math.sqrt(self.q0 * self.q0 + self.q1 * self.q1 + self.q2 * self.q2 + self.q3 * self.q3)
        if n > 1e-9:
            self.q0 /= n
            self.q1 /= n
            self.q2 /= n
            self.q3 /= n

    def update(self, gx, gy, gz, ax, ay, az, mx, my, mz, dt):
        if not self.initialized:
            self.init_from_accel_mag(ax, ay, az, mx, my, mz)
            return self.euler_deg()

        dt = max(0.001, min(dt, 0.1))
        ex, ey, ez = 0.0, 0.0, 0.0

        an = math.sqrt(ax * ax + ay * ay + az * az)
        if 4.0 < an < 18.0:
            axn, ayn, azn = ax / an, ay / an, az / an
            # Estimated gravity direction in body frame (-R^T * [0,0,1])
            vx = -2.0 * (self.q1 * self.q3 - self.q0 * self.q2)
            vy = -2.0 * (self.q0 * self.q1 + self.q2 * self.q3)
            vz = -(self.q0 * self.q0 - self.q1 * self.q1 - self.q2 * self.q2 + self.q3 * self.q3)
            ex += ayn * vz - azn * vy
            ey += azn * vx - axn * vz
            ez += axn * vy - ayn * vx

        mn = math.sqrt(mx * mx + my * my + mz * mz)
        if 0.1 < mn < 1.5:
            q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
            hx = (q0 * q0 + q1 * q1 - q2 * q2 - q3 * q3) * mx + 2.0 * (q1 * q2 - q0 * q3) * my + 2.0 * (q1 * q3 + q0 * q2) * mz
            hy = 2.0 * (q1 * q2 + q0 * q3) * mx + (q0 * q0 - q1 * q1 + q2 * q2 - q3 * q3) * my + 2.0 * (q2 * q3 - q0 * q1) * mz
            if (hx * hx + hy * hy) > 1e-6:
                yaw_err = wrap_pi(math.atan2(hy, hx))
                r31 = 2.0 * (q1 * q3 - q0 * q2)
                r32 = 2.0 * (q2 * q3 + q0 * q1)
                r33 = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
                ex += -yaw_err * r31 * (self.kp_mag / max(self.kp, 1e-3))
                ey += -yaw_err * r32 * (self.kp_mag / max(self.kp, 1e-3))
                ez += -yaw_err * r33 * (self.kp_mag / max(self.kp, 1e-3))

        self.ix += self.ki * ex * dt
        self.iy += self.ki * ey * dt
        self.iz += self.ki * ez * dt
        gx += self.kp * ex + self.ix
        gy += self.kp * ey + self.iy
        gz += self.kp * ez + self.iz

        half_dt = 0.5 * dt
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        self.q0 += (-q1 * gx - q2 * gy - q3 * gz) * half_dt
        self.q1 += (q0 * gx + q2 * gz - q3 * gy) * half_dt
        self.q2 += (q0 * gy - q1 * gz + q3 * gx) * half_dt
        self.q3 += (q0 * gz + q1 * gy - q2 * gx) * half_dt
        self._norm()
        return self.euler_deg()

    def euler_deg(self):
        q0, q1, q2, q3 = self.q0, self.q1, self.q2, self.q3
        roll = math.atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2))
        sinp = max(-1.0, min(1.0, 2.0 * (q0 * q2 - q3 * q1)))
        pitch = math.asin(sinp)
        yaw = math.atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
        return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def load_bin_log(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 256:
        raise ValueError("BIN file too small (< 256 bytes)")

    board = data[20:52].split(b"\x00")[0].decode("ascii", errors="ignore") or "Pixhawk 2.4.8"
    boot_count = struct.unpack_from("<I", data, 12)[0]

    offset = 256
    raw_frames = []
    events = []
    n = len(data)

    while offset < n - 4:
        if data[offset : offset + 2] != PACKET_MAGIC:
            offset += 1
            continue
        ptype = data[offset + 2]
        if ptype == TYPE_SENSOR and offset + 4 + SENSOR_SIZE <= n:
            payload = data[offset + 4 : offset + 4 + SENSOR_SIZE]
            cs = 0
            for b in payload[:-1]:
                cs ^= b
            fields = struct.unpack(SENSOR_FMT, payload)
            if cs == fields[-1]:
                ts_us, ax_r, ay_r, az_r, gx_r, gy_r, gz_r, mx, my, mz, p_hpa, alt_m, temp_c, rate, dropped, _, _ = fields
                # MPU-6000 ROTATION_YAW_270 -> Body FRD
                ax, ay, az = ay_r, -ax_r, az_r
                gx, gy, gz = gy_r, -gx_r, gz_r
                raw_frames.append((ts_us / 1e6, ax, ay, az, gx, gy, gz, mx, my, mz, alt_m))
                offset += 4 + SENSOR_SIZE
                continue
            offset += 2
        elif ptype == TYPE_EVENT and offset + 4 + 68 <= n:
            payload = data[offset + 4 : offset + 4 + 68]
            ts_us = struct.unpack_from("<I", payload, 0)[0]
            raw_txt = payload[4:67].split(b"\x00")[0]
            try:
                txt = raw_txt.decode("ascii")
                if txt and all(32 <= ord(c) < 127 for c in txt):
                    events.append({"t": round(ts_us / 1e6, 3), "msg": txt})
            except UnicodeDecodeError:
                pass
            offset += 4 + 68
        elif ptype == TYPE_FAST_IMU and offset + 4 + FAST_IMU_SIZE <= n:
            offset += 4 + FAST_IMU_SIZE
        else:
            offset += 2

    if not raw_frames:
        raise ValueError("No valid TYPE_SENSOR packets found in BIN file.")

    t0 = raw_frames[0][0]
    ahrs = MahonyAHRS()
    frames = []
    armed = False
    ev_sorted = sorted(events, key=lambda e: e["t"])
    ev_idx = 0
    last_t = t0

    for ts, ax, ay, az, gx, gy, gz, mx, my, mz, alt_m in raw_frames:
        while ev_idx < len(ev_sorted) and ev_sorted[ev_idx]["t"] <= ts:
            msg = ev_sorted[ev_idx]["msg"]
            if "ARMED" in msg and "DISARMED" not in msg:
                armed = True
            elif "DISARMED" in msg or "FAILSAFE" in msg:
                armed = False
            ev_idx += 1

        dt = ts - last_t if frames else 0.02
        last_t = ts
        r, p, y = ahrs.update(gx, gy, gz, ax, ay, az, mx, my, mz, dt)
        frames.append({
            "t": round(ts - t0, 3),
            "r": round(r, 2),
            "p": round(p, 2),
            "y": round(y, 2),
            "alt": round(alt_m, 2),
            "ax": round(ax, 2),
            "ay": round(ay, 2),
            "az": round(az, 2),
            "gx": round(math.degrees(gx), 1),
            "gy": round(math.degrees(gy), 1),
            "gz": round(math.degrees(gz), 1),
            "arm": 1 if armed else 0,
        })

    rel_events = [{"t": round(e["t"] - t0, 2), "msg": e["msg"]} for e in ev_sorted if e["t"] >= t0 - 1.0]
    meta = {
        "source": os.path.basename(path),
        "board": f"{board} (Boot:{boot_count})",
        "duration_s": round(frames[-1]["t"], 2),
        "samples": len(frames),
    }
    return meta, frames, rel_events


def load_ascii_log(path):
    frames = []
    re_att = re.compile(r"ATT:\[R:\s*([+-]?\d+\.\d+),P:\s*([+-]?\d+\.\d+),Y:\s*([+-]?\d+\.\d+)\]")
    re_alt = re.compile(r"ALT:\[H:\s*([+-]?\d+\.\d+)m")
    re_acc = re.compile(r"Acc:\[\s*([+-]?\d+\.\d+),\s*([+-]?\d+\.\d+),\s*([+-]?\d+\.\d+)\]")
    t = 0.0
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            m_att = re_att.search(line)
            if not m_att:
                continue
            r, p, y = float(m_att.group(1)), float(m_att.group(2)), float(m_att.group(3))
            m_alt = re_alt.search(line)
            alt = float(m_alt.group(1)) if m_alt else 0.0
            m_acc = re_acc.search(line)
            ax, ay, az = (float(m_acc.group(1)), float(m_acc.group(2)), float(m_acc.group(3))) if m_acc else (0.0, 0.0, -9.81)
            armed = 1 if "ARMED" in line and "DISARMED" not in line else 0
            frames.append({"t": round(t, 3), "r": r, "p": p, "y": y, "alt": alt, "ax": ax, "ay": ay, "az": az, "gx": 0.0, "gy": 0.0, "gz": 0.0, "arm": armed})
            t += 0.02
    if not frames:
        raise ValueError("No ATT telemetry lines found in ASCII log.")
    meta = {"source": os.path.basename(path), "board": "Telemetry Log", "duration_s": round(frames[-1]["t"], 2), "samples": len(frames)}
    return meta, frames, []


HTML_TEMPLATE = r"""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8">
<title>Pixhawk 3D Drone Log Replay — __TITLE__</title>
<style>
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body { background: #090d16; color: #e2e8f0; font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; height: 100vh; display: flex; flex-direction: column; overflow: hidden; }
  header { display: flex; justify-content: space-between; align-items: center; padding: 10px 16px; background: #0f172a; border-bottom: 1px solid #1e293b; font-size: 12px; }
  .badge { padding: 3px 8px; border-radius: 4px; font-weight: bold; }
  .armed { background: #7f1d1d; color: #fca5a5; border: 1px solid #ef4444; }
  .disarmed { background: #1e293b; color: #94a3b8; border: 1px solid #334155; }
  main { flex: 1; display: grid; grid-template-columns: 1.5fr 1fr; grid-template-rows: 1.3fr 1fr; gap: 8px; padding: 8px; min-height: 0; }
  .panel { background: #0f172a; border: 1px solid #1e293b; border-radius: 6px; position: relative; overflow: hidden; display: flex; flex-direction: column; }
  .ptitle { font-size: 11px; color: #38bdf8; padding: 6px 10px; border-bottom: 1px solid #1e293b; display: flex; justify-content: space-between; }
  canvas { width: 100%; height: 100%; display: block; }
  #eventsBox { padding: 6px 10px; overflow-y: auto; font-size: 11px; display: flex; flex-wrap: wrap; gap: 6px; align-content: flex-start; }
  .ev-btn { background: #131c2e; color: #cbd5e1; border: 1px solid #334155; border-radius: 4px; padding: 4px 8px; cursor: pointer; font-family: inherit; font-size: 11px; }
  .ev-btn:hover { border-color: #38bdf8; color: #38bdf8; }
  footer { background: #0f172a; border-top: 1px solid #1e293b; padding: 8px 16px; display: flex; align-items: center; gap: 12px; font-size: 12px; }
  button { background: #1e293b; color: #e2e8f0; border: 1px solid #334155; padding: 5px 12px; border-radius: 4px; cursor: pointer; font-family: inherit; }
  button:hover { border-color: #38bdf8; }
  button.primary { background: #0284c7; border-color: #38bdf8; color: white; font-weight: bold; }
  input[type=range] { flex: 1; accent-color: #38bdf8; }
  .stats { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; padding: 8px 10px; font-size: 12px; }
  .stat { background: #131c2e; padding: 6px 8px; border-radius: 4px; border: 1px solid #1e293b; }
  .stat span { color: #64748b; font-size: 10px; display: block; }
</style>
</head>
<body>
<header>
  <div><b>AERO-REPLAY 3D</b> &nbsp;|&nbsp; <span id="metaInfo"></span></div>
  <div style="display:flex;gap:10px;align-items:center;">
    <span id="armBadge" class="badge disarmed">DISARMED</span>
    <span id="timeLabel">0.00s / 0.00s</span>
  </div>
</header>
<main>
  <div class="panel" style="grid-row: span 2;">
    <div class="ptitle"><span>3D QUAD-X FLIGHT REPLAY (Kéo chuột để xoay camera • Cuộn để zoom)</span><span id="camHint">FRD -> 3D</span></div>
    <canvas id="c3d"></canvas>
  </div>
  <div class="panel">
    <div class="ptitle"><span>ATTITUDE PFD & TELEMETRY</span><span id="gyroLabel"></span></div>
    <div class="stats">
      <div class="stat"><span>ROLL</span><b id="vRoll">0.0°</b></div>
      <div class="stat"><span>PITCH</span><b id="vPitch">0.0°</b></div>
      <div class="stat"><span>YAW</span><b id="vYaw">0.0°</b></div>
      <div class="stat"><span>ALTITUDE</span><b id="vAlt">0.00 m</b></div>
      <div class="stat"><span>ACCEL Z</span><b id="vAz">-9.81 m/s²</b></div>
      <div class="stat"><span>FRAME</span><b id="vIdx">0</b></div>
    </div>
    <canvas id="cPfd" style="flex:1;"></canvas>
  </div>
  <div class="panel">
    <div class="ptitle"><span>ALTITUDE & ATTITUDE TIMELINE</span><span>Click event to jump</span></div>
    <canvas id="cChart" style="height:68%;"></canvas>
    <div id="eventsBox" style="height:32%;"></div>
  </div>
</main>
<footer>
  <button id="btnPlay" class="primary">▶ PLAY</button>
  <button id="btnSpeed">1.0x</button>
  <input id="scrubber" type="range" min="0" max="100" value="0">
  <button id="btnResetCam">Reset Cam</button>
</footer>
<script>
const META = __META_JSON__;
const FRAMES = __FRAMES_JSON__;
const EVENTS = __EVENTS_JSON__;

document.getElementById("metaInfo").textContent = `${META.source} | ${META.board} | ${META.samples} pts | ${META.duration_s}s`;
const scrubber = document.getElementById("scrubber");
scrubber.max = Math.max(0, FRAMES.length - 1);

let idx = 0, playing = true, speed = 1.0, lastPerf = performance.now();
let camYaw = 0.55, camPitch = 0.42, camZoom = 1.0, drag = false, lx = 0, ly = 0;

const c3d = document.getElementById("c3d");
const cPfd = document.getElementById("cPfd");
const cChart = document.getElementById("cChart");

c3d.addEventListener("mousedown", e => { drag = true; lx = e.clientX; ly = e.clientY; });
window.addEventListener("mouseup", () => drag = false);
window.addEventListener("mousemove", e => {
  if (!drag) return;
  camYaw += (e.clientX - lx) * 0.008;
  camPitch = Math.max(-1.2, Math.min(1.4, camPitch + (e.clientY - ly) * 0.008));
  lx = e.clientX; ly = e.clientY;
});
c3d.addEventListener("wheel", e => {
  e.preventDefault();
  camZoom = Math.max(0.4, Math.min(2.5, camZoom * (e.deltaY > 0 ? 0.92 : 1.08)));
}, { passive: false });

document.getElementById("btnPlay").onclick = () => { playing = !playing; document.getElementById("btnPlay").textContent = playing ? "⏸ PAUSE" : "▶ PLAY"; };
const speeds = [0.25, 0.5, 1.0, 2.0, 5.0]; let spIdx = 2;
document.getElementById("btnSpeed").onclick = () => { spIdx = (spIdx + 1) % speeds.length; speed = speeds[spIdx]; document.getElementById("btnSpeed").textContent = speed + "x"; };
document.getElementById("btnResetCam").onclick = () => { camYaw = 0.55; camPitch = 0.42; camZoom = 1.0; };
scrubber.oninput = () => { idx = parseInt(scrubber.value, 10); };
window.addEventListener("keydown", e => { if (e.code === "Space") { e.preventDefault(); document.getElementById("btnPlay").click(); } });

const evBox = document.getElementById("eventsBox");
EVENTS.forEach(ev => {
  const b = document.createElement("button");
  b.className = "ev-btn";
  b.textContent = `${ev.t.toFixed(1)}s: ${ev.msg}`;
  b.onclick = () => {
    const found = FRAMES.findIndex(f => f.t >= ev.t);
    if (found >= 0) { idx = found; scrubber.value = idx; }
  };
  evBox.appendChild(b);
});

function resizeCanvas(c) {
  const r = c.getBoundingClientRect();
  if (c.width !== Math.floor(r.width) || c.height !== Math.floor(r.height)) {
    c.width = Math.floor(r.width); c.height = Math.floor(r.height);
  }
}

function rotFRD(bx, by, bz, rDeg, pDeg, yDeg) {
  const r = rDeg * Math.PI / 180, p = pDeg * Math.PI / 180, y = yDeg * Math.PI / 180;
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  const y1 = by * cr - bz * sr, z1 = by * sr + bz * cr;
  const x2 = bx * cp + z1 * sp, z2 = -bx * sp + z1 * cp;
  return [x2 * cy - y1 * sy, x2 * sy + y1 * cy, z2];
}

function project(wx, wy, wz, w, h) {
  // wx=North, wy=East, wz=Down
  const cy = Math.cos(camYaw), sy = Math.sin(camYaw);
  const cp = Math.cos(camPitch), sp = Math.sin(camPitch);
  const rx = wx * cy - wy * sy;
  const ry = wx * sy + wy * cy;
  const rz = wz;
  const cx = ry;
  const cy2 = rz * cp - rx * sp;
  const depth = rx * cp + rz * sp + 4.5 / camZoom;
  const s = (Math.min(w, h) * 0.65) / Math.max(0.8, depth);
  return [w * 0.5 + cx * s, h * 0.52 + cy2 * s];
}

function draw3D(f, spinPhase) {
  resizeCanvas(c3d);
  const ctx = c3d.getContext("2d"), w = c3d.width, h = c3d.height;
  ctx.fillStyle = "#060a12"; ctx.fillRect(0, 0, w, h);

  // Ground grid at z = 0
  ctx.strokeStyle = "#172033"; ctx.lineWidth = 1;
  for (let g = -2.0; g <= 2.01; g += 0.5) {
    let a = project(g, -2, 0, w, h), b = project(g, 2, 0, w, h);
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
    a = project(-2, g, 0, w, h); b = project(2, g, 0, w, h);
    ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  }
  // North arrow
  const o0 = project(0, 0, 0, w, h), nPt = project(2.1, 0, 0, w, h);
  ctx.strokeStyle = "#ef4444"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(o0[0], o0[1]); ctx.lineTo(nPt[0], nPt[1]); ctx.stroke();
  ctx.fillStyle = "#ef4444"; ctx.font = "11px monospace"; ctx.fillText("N (+X)", nPt[0] + 4, nPt[1]);

  const dz = -Math.max(-0.5, Math.min(3.0, f.alt)) * 0.45 - 0.15; // Altitude lift in scene
  const gShadow = project(0, 0, 0, w, h), dCenter = project(0, 0, dz, w, h);
  ctx.strokeStyle = "#334155"; ctx.setLineDash([4, 4]);
  ctx.beginPath(); ctx.moveTo(gShadow[0], gShadow[1]); ctx.lineTo(dCenter[0], dCenter[1]); ctx.stroke();
  ctx.setLineDash([]);

  const arm = 0.55;
  const motors = [
    { name: "M1", bx: arm, by: arm, front: true },
    { name: "M2", bx: -arm, by: -arm, front: false },
    { name: "M3", bx: arm, by: -arm, front: true },
    { name: "M4", bx: -arm, by: arm, front: false },
  ];
  const nose = rotFRD(0.42, 0, 0, f.r, f.p, f.y);
  const pNose = project(nose[0], nose[1], nose[2] + dz, w, h);

  motors.forEach(m => {
    const pt = rotFRD(m.bx, m.by, 0, f.r, f.p, f.y);
    const pm = project(pt[0], pt[1], pt[2] + dz, w, h);
    ctx.strokeStyle = m.front ? "#f43f5e" : "#38bdf8";
    ctx.lineWidth = 4;
    ctx.beginPath(); ctx.moveTo(dCenter[0], dCenter[1]); ctx.lineTo(pm[0], pm[1]); ctx.stroke();

    // Rotor disc
    const rPts = [];
    for (let k = 0; k < 16; k++) {
      const ang = (k / 16) * Math.PI * 2 + (f.arm ? spinPhase : 0);
      const rp = rotFRD(m.bx + 0.19 * Math.cos(ang), m.by + 0.19 * Math.sin(ang), -0.02, f.r, f.p, f.y);
      rPts.push(project(rp[0], rp[1], rp[2] + dz, w, h));
    }
    ctx.strokeStyle = f.arm ? "rgba(16,185,129,0.85)" : "rgba(148,163,184,0.45)";
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    rPts.forEach((p, i) => i === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1]));
    ctx.closePath(); ctx.stroke();
  });

  // Nose heading pointer
  ctx.strokeStyle = "#facc15"; ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.moveTo(dCenter[0], dCenter[1]); ctx.lineTo(pNose[0], pNose[1]); ctx.stroke();
}

function drawPFD(f) {
  resizeCanvas(cPfd);
  const ctx = cPfd.getContext("2d"), w = cPfd.width, h = cPfd.height;
  ctx.clearRect(0, 0, w, h);
  const cx = w * 0.5, cy = h * 0.5, rad = Math.min(w, h) * 0.42;
  ctx.save();
  ctx.beginPath(); ctx.arc(cx, cy, rad, 0, Math.PI * 2); ctx.clip();
  ctx.translate(cx, cy);
  ctx.rotate(-f.r * Math.PI / 180);
  const dy = f.p * (rad / 30);
  ctx.fillStyle = "#0369a1"; ctx.fillRect(-rad * 2, -rad * 2, rad * 4, rad * 2 + dy);
  ctx.fillStyle = "#78350f"; ctx.fillRect(-rad * 2, dy, rad * 4, rad * 2);
  ctx.strokeStyle = "#f8fafc"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(-rad, dy); ctx.lineTo(rad, dy); ctx.stroke();
  ctx.restore();
  ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(cx - 16, cy); ctx.lineTo(cx - 5, cy); ctx.moveTo(cx + 5, cy); ctx.lineTo(cx + 16, cy); ctx.stroke();
}

function drawChart() {
  resizeCanvas(cChart);
  const ctx = cChart.getContext("2d"), w = cChart.width, h = cChart.height;
  ctx.fillStyle = "#090d16"; ctx.fillRect(0, 0, w, h);
  if (FRAMES.length < 2) return;
  const step = Math.max(1, Math.floor(FRAMES.length / w));
  const plot = (fn, color, minV, maxV) => {
    ctx.strokeStyle = color; ctx.lineWidth = 1.3; ctx.beginPath();
    for (let i = 0; i < FRAMES.length; i += step) {
      const x = (i / (FRAMES.length - 1)) * w;
      const y = h - ((fn(FRAMES[i]) - minV) / (maxV - minV)) * (h - 10) - 5;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  };
  plot(f => f.r, "#38bdf8", -60, 60);
  plot(f => f.p, "#f43f5e", -60, 60);
  plot(f => f.alt, "#10b981", -2, 6);
  const px = (idx / (FRAMES.length - 1)) * w;
  ctx.strokeStyle = "#facc15"; ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(px, 0); ctx.lineTo(px, h); ctx.stroke();
}

function loop(now) {
  const dtReal = (now - lastPerf) / 1000;
  lastPerf = now;
  if (playing && FRAMES.length > 1) {
    const targetT = FRAMES[idx].t + dtReal * speed;
    while (idx < FRAMES.length - 1 && FRAMES[idx].t < targetT) idx++;
    if (idx >= FRAMES.length - 1) idx = 0;
    scrubber.value = idx;
  }
  const f = FRAMES[idx];
  document.getElementById("vRoll").textContent = f.r.toFixed(1) + "°";
  document.getElementById("vPitch").textContent = f.p.toFixed(1) + "°";
  document.getElementById("vYaw").textContent = f.y.toFixed(1) + "°";
  document.getElementById("vAlt").textContent = f.alt.toFixed(2) + " m";
  document.getElementById("vAz").textContent = f.az.toFixed(2) + " m/s²";
  document.getElementById("vIdx").textContent = idx + "/" + FRAMES.length;
  document.getElementById("gyroLabel").textContent = `Gyro: [${f.gx}, ${f.gy}, ${f.gz}] °/s`;
  document.getElementById("timeLabel").textContent = `${f.t.toFixed(2)}s / ${META.duration_s.toFixed(2)}s`;
  const ab = document.getElementById("armBadge");
  ab.textContent = f.arm ? "ARMED" : "DISARMED";
  ab.className = "badge " + (f.arm ? "armed" : "disarmed");

  draw3D(f, now * 0.025);
  drawPFD(f);
  drawChart();
  requestAnimationFrame(loop);
}
requestAnimationFrame(loop);
</script>
</body>
</html>
"""


def main():
    parser = argparse.ArgumentParser(description="Interactive 3D Drone Flight Log Replay Simulator")
    parser.add_argument("log_file", help="Path to .BIN blackbox log or .log telemetry file")
    parser.add_argument("-o", "--output", help="Output HTML file path (default: <log_file>_replay.html)")
    parser.add_argument("--no-open", action="store_true", help="Do not auto-open browser")
    args = parser.parse_args()

    ext = os.path.splitext(args.log_file)[1].lower()
    if ext == ".bin":
        meta, frames, events = load_bin_log(args.log_file)
    else:
        meta, frames, events = load_ascii_log(args.log_file)

    out_path = args.output or (os.path.splitext(args.log_file)[0] + "_replay.html")
    html = (
        HTML_TEMPLATE.replace("__TITLE__", meta["source"])
        .replace("__META_JSON__", json.dumps(meta))
        .replace("__FRAMES_JSON__", json.dumps(frames))
        .replace("__EVENTS_JSON__", json.dumps(events))
    )
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(html)

    print(f"[OK] Replay generated: {out_path}")
    print(f"     Source: {meta['source']} | Samples: {meta['samples']} | Duration: {meta['duration_s']}s | Events: {len(events)}")
    if not args.no_open:
        webbrowser.open("file://" + os.path.abspath(out_path))


if __name__ == "__main__":
    main()
