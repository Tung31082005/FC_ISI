#!/usr/bin/env python3
"""PC viewer for the Jetson VIO link (Ethernet, UDP).

Shows, live:
  * the VIO position x, y, z (+ yaw) and the 3D trajectory,
  * the maps: MAP REPLACE snapshot (orange - e.g. ISILAB MSCKF dense voxel map, or the VIO
    sliding-window landmarks) and the accumulated MAP APPEND feature-point map (blue,
    voxel-deduplicated),
  * the tracked-feature image from the VIO front-end (if the Jetson sends it).
Records every pose to CSV with --csv.

  python3 vio_viewer.py                    # listen on 0.0.0.0:14660
  python3 vio_viewer.py --csv run1.csv     # + log poses
  python3 vio_viewer.py --headless         # no window, just print / log

Needs: Python 3.8+, matplotlib (GUI), Pillow (only for the image panel).
"""

import argparse
import io
import math
import os
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "jetson"))
from vio_link.protocol import MAP_APPEND, Pose, Reassembler, decode  # noqa: E402


class VioReceiver:
    """UDP receiver + state (no GUI). Thread-safe snapshots via `lock`."""

    def __init__(self, bind="0.0.0.0", port=14660, voxel=0.05, max_map=200000, csv_path=None,
                 traj_max=20000):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        self.sock.bind((bind, port))
        self.sock.settimeout(0.2)
        self.port = self.sock.getsockname()[1]
        self.lock = threading.Lock()
        self.re = Reassembler()
        self.voxel = voxel
        self.max_map = max_map
        self.traj_max = traj_max
        self.pose = None
        self.traj = []
        self.window_pts = []
        self.map_vox = {}                 # voxel key -> point (dedup permanent map)
        self.image = None                 # (frame_id, w, h, jpeg bytes)
        self.n_pose = self.n_map = self.n_img = self.n_bad = 0
        self.last_rx = 0.0
        self._csv = open(csv_path, "w") if csv_path else None
        if self._csv:
            self._csv.write("t_ns,x,y,z,qw,qx,qy,qz,vx,vy,vz\n")
        self._stop = threading.Event()
        self._thr = None

    def start(self):
        self._thr = threading.Thread(target=self._run, daemon=True)
        self._thr.start()

    def stop(self):
        self._stop.set()
        if self._thr:
            self._thr.join(timeout=1.0)
        if self._csv:
            self._csv.close()
        self.sock.close()

    def handle(self, datagram):
        msg = decode(datagram)
        if msg is None:
            self.n_bad += 1
            return
        self.last_rx = time.time()
        if isinstance(msg, Pose):
            with self.lock:
                self.pose = msg
                self.traj.append((msg.x, msg.y, msg.z))
                if len(self.traj) > self.traj_max:
                    del self.traj[: len(self.traj) - self.traj_max]
                self.n_pose += 1
            if self._csv:
                self._csv.write("%d,%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f\n" % (
                    msg.t_ns, msg.x, msg.y, msg.z, msg.qw, msg.qx, msg.qy, msg.qz,
                    msg.vx, msg.vy, msg.vz))
            return
        done = self.re.add(msg)
        if done is None:
            return
        if done[0] == "map":
            _, _, _, mode, pts = done
            with self.lock:
                if mode == MAP_APPEND:
                    v = self.voxel
                    for p in pts:
                        if len(self.map_vox) >= self.max_map:
                            break
                        self.map_vox.setdefault((int(p[0] // v), int(p[1] // v), int(p[2] // v)), p)
                else:
                    self.window_pts = pts
                self.n_map += 1
        else:
            _, fid, _, w, h, jpeg = done
            with self.lock:
                self.image = (fid, w, h, jpeg)
                self.n_img += 1

    def _run(self):
        while not self._stop.is_set():
            try:
                data, _ = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            self.handle(data)

    def snapshot(self):
        with self.lock:
            return (self.pose, list(self.traj), list(self.window_pts),
                    list(self.map_vox.values()), self.image)


def yaw_deg(p):
    return math.degrees(math.atan2(2 * (p.qw * p.qz + p.qx * p.qy), 1 - 2 * (p.qy ** 2 + p.qz ** 2)))


def run_headless(rx):
    while True:
        time.sleep(1.0)
        pose, traj, win, mp, img = rx.snapshot()
        if pose:
            print("x=%+8.3f y=%+8.3f z=%+8.3f yaw=%+6.1f | poses %d | window %d pts | map %d pts"
                  " | images %d" % (pose.x, pose.y, pose.z, yaw_deg(pose), rx.n_pose, len(win),
                                    len(mp), rx.n_img))
        else:
            print("waiting for VIO on udp :%d ..." % rx.port)


def build_figure(rx):
    """Creates the viewer figure; returns (fig, draw). draw() refreshes it from rx."""
    import matplotlib.pyplot as plt
    try:
        from PIL import Image as PILImage
    except ImportError:
        PILImage = None

    plt.style.use("dark_background")
    fig = plt.figure("Jetson VIO link", figsize=(13, 7))
    ax3 = fig.add_subplot(1, 2, 1, projection="3d")
    axi = fig.add_subplot(2, 2, 2)
    axt = fig.add_subplot(2, 2, 4)
    axi.set_axis_off()
    axt.set_axis_off()
    axi.set_title("Feature tracking image")
    state = {"img_id": None, "im": None}

    def draw():
        pose, traj, win, mp, img = rx.snapshot()
        ax3.cla()
        for axis in (ax3.xaxis, ax3.yaxis, ax3.zaxis):
            axis.set_pane_color((0.06, 0.09, 0.16, 1.0))
        ax3.set_title("Trajectory + feature-point map")
        ax3.set_xlabel("x [m]")
        ax3.set_ylabel("y [m]")
        ax3.set_zlabel("z [m]")
        if mp:
            xs, ys, zs = zip(*mp[:: max(1, len(mp) // 30000)])
            ax3.scatter(xs, ys, zs, s=1, c="#38bdf8", alpha=0.5, label="feature map %d" % len(mp))
        if win:
            xs, ys, zs = zip(*win)
            ax3.scatter(xs, ys, zs, s=2, c="#f59e0b", alpha=0.6, label="map snapshot %d" % len(win))
        if traj:
            xs, ys, zs = zip(*traj)
            ax3.plot(xs, ys, zs, c="#22c55e", lw=1.5, label="trajectory")
        if pose:
            ax3.scatter([pose.x], [pose.y], [pose.z], s=60, c="#ef4444", label="now")
            # equal-ish aspect around the trajectory
            allp = traj + win
            span = max(1.0, max(max(abs(a - b) for a, b in zip(p, (pose.x, pose.y, pose.z)))
                                for p in allp[-5000:]) if allp else 1.0)
            ax3.set_xlim(pose.x - span, pose.x + span)
            ax3.set_ylim(pose.y - span, pose.y + span)
            ax3.set_zlim(pose.z - span, pose.z + span)
        if mp or win or traj:
            ax3.legend(loc="upper left", fontsize=8)

        axt.cla()
        axt.set_axis_off()
        age = time.time() - rx.last_rx if rx.last_rx else float("inf")
        if pose:
            txt = ("x = %+8.3f m\ny = %+8.3f m\nz = %+8.3f m\nyaw = %+6.1f deg\n\n"
                   "poses %d   maps %d   images %d   bad %d\nlast packet %.1f s ago"
                   % (pose.x, pose.y, pose.z, yaw_deg(pose), rx.n_pose, rx.n_map, rx.n_img,
                      rx.n_bad, age))
        else:
            txt = "Waiting for Jetson VIO on UDP port %d ..." % rx.port
        axt.text(0.02, 0.95, txt, va="top", family="monospace", fontsize=13,
                 color="#ef4444" if age > 2 else "#e2e8f0")

        if img and img[0] != state["img_id"] and PILImage is not None:
            state["img_id"] = img[0]
            try:
                frame = PILImage.open(io.BytesIO(img[3]))
                if state["im"] is None:
                    state["im"] = axi.imshow(frame, cmap="gray")
                else:
                    state["im"].set_data(frame)
            except Exception:  # noqa: BLE001 - corrupted JPEG, wait for the next one
                pass

    return fig, draw


def run_gui(rx, refresh_hz=10.0):
    import matplotlib.pyplot as plt
    fig, draw = build_figure(rx)
    plt.ion()
    plt.show()
    period = 1.0 / refresh_hz
    while plt.fignum_exists(fig.number):
        draw()
        fig.canvas.draw_idle()
        plt.pause(period)


def main():
    ap = argparse.ArgumentParser(description="Jetson VIO link viewer (UDP)")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=14660)
    ap.add_argument("--csv", default=None, help="log every pose to this CSV")
    ap.add_argument("--voxel", type=float, default=0.05, help="map dedup voxel size [m]")
    ap.add_argument("--headless", action="store_true")
    a = ap.parse_args()
    rx = VioReceiver(a.bind, a.port, a.voxel, csv_path=a.csv)
    rx.start()
    try:
        run_headless(rx) if a.headless else run_gui(rx)
    except KeyboardInterrupt:
        pass
    finally:
        rx.stop()


if __name__ == "__main__":
    main()
