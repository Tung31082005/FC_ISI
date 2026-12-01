"""
PcLink - sends the VIO result from the Jetson to a PC over Ethernet (UDP, `vio_link` protocol,
viewer: companion/pc/vio_viewer.py).

Per camera frame (rate-limited so the Jetson Nano loop is not slowed down):
    POSE        every frame   x, y, z of the IMU in the VIO world + quaternion (R_wi) + velocity
                              + number of tracked KLT features
    MAP REPLACE <= 1 Hz       the MSCKF global voxel map (dense RGB-D point cloud)
    MAP APPEND  <= 2 Hz       3D world points of the currently tracked KLT features
                              (feature-point map; the PC accumulates + voxel-dedups them)
    IMAGE       <= 5 Hz       camera frame with the KLT features drawn (JPEG)
UDP and non-blocking: a missing or slow PC never stalls the VIO.
"""

import os
import sys
import time

import numpy as np

try:
    from vio_link import MAP_APPEND, MAP_REPLACE, VioLinkSender
except ImportError:
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
    from vio_link import MAP_APPEND, MAP_REPLACE, VioLinkSender


def _quat_wxyz(Rm: np.ndarray):
    """Rotation matrix -> unit quaternion (w, x, y, z), numerically stable branch selection."""
    m = Rm
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0.0:
        s = 2.0 * np.sqrt(tr + 1.0)
        w, x, y, z = 0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        w, x, y, z = (m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        w, x, y, z = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        w, x, y, z = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    return tuple(q / np.linalg.norm(q))


class PcLink:
    def __init__(self, host: str, port: int = 14660, map_hz: float = 1.0, feature_hz: float = 2.0,
                 image_hz: float = 5.0, jpeg_quality: int = 60, max_map_points: int = 20000):
        self.tx = VioLinkSender(host, port, map_max_hz=0, image_max_hz=0, max_map_points=max_map_points)
        self.periods = {"map": 1.0 / map_hz if map_hz > 0 else None,
                        "feat": 1.0 / feature_hz if feature_hz > 0 else None,
                        "img": 1.0 / image_hz if image_hz > 0 else None}
        self.last = {"map": 0.0, "feat": 0.0, "img": 0.0}
        self.jpeg_quality = jpeg_quality
        self.frames = 0
        print(f"[PC_LINK] VIO -> udp://{host}:{port} (pose/frame, map {map_hz} Hz, "
              f"features {feature_hz} Hz, image {image_hz} Hz)")

    def _due(self, key: str, now: float) -> bool:
        per = self.periods[key]
        if per is None or now - self.last[key] < per:
            return False
        self.last[key] = now
        return True

    def publish(self, t: float, msckf, current_pts: dict, depth_meters, frame, point_cloud,
                n_tracked: int = 0):
        t_ns = int(t * 1e9)
        now = time.monotonic()
        self.frames += 1
        # 1. Pose (x, y, z of the IMU in the VIO world frame)
        self.tx.send_pose(t_ns, tuple(float(v) for v in msckf.p_wi), _quat_wxyz(msckf.R_wi),
                          tuple(float(v) for v in msckf.v_wi), n_tracked)
        # 2. Dense voxel map snapshot
        if point_cloud is not None and len(point_cloud) and self._due("map", now):
            self.tx.send_map(t_ns, np.asarray(point_cloud, dtype=np.float32).tolist(), MAP_REPLACE,
                             force=True)
        # 3. Feature-point map: world coordinates of the tracked KLT features (metric depth)
        if current_pts and depth_meters is not None and self._due("feat", now):
            pts = []
            for (u, v) in current_pts.values():
                p = msckf.get_point_world_coord(u, v, depth_meters)
                if p is not None:
                    pts.append((p[0], p[1], p[2]))
            if pts:
                self.tx.send_map(t_ns, pts, MAP_APPEND, force=True)
        # 4. Feature-tracking image (JPEG)
        if frame is not None and self._due("img", now):
            try:
                import cv2
                ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if ok:
                    self.tx.send_image_jpeg(t_ns, buf.tobytes(), frame.shape[1], frame.shape[0], force=True)
            except ImportError:
                self.periods["img"] = None

    def close(self):
        print(f"[PC_LINK] sent={self.tx.sent} dropped={self.tx.dropped} frames={self.frames}")
        try:
            self.tx.sock.close()
        except OSError:
            pass
