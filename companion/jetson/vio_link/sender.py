"""VioLinkSender: framework-independent sender (use it from ROS 2, a Python VIO, anything).

    from vio_link import VioLinkSender
    tx = VioLinkSender("192.168.10.1", 14660)
    tx.send_pose(t_ns, (x, y, z), (qw, qx, qy, qz))                # every VIO update
    tx.send_map(t_ns, landmarks_xyz, mode=MAP_REPLACE)            # throttled internally
    tx.send_image_jpeg(t_ns, jpeg_bytes, w, h)                    # throttled internally

Non-blocking UDP: a disconnected or slow PC never stalls the VIO.
"""

import socket
import time

from .protocol import (MAP_APPEND, MAP_REPLACE, encode_image, encode_map, encode_pose)

__all__ = ["VioLinkSender", "MAP_REPLACE", "MAP_APPEND"]


class VioLinkSender:
    def __init__(self, host, port=14660, map_max_hz=2.0, image_max_hz=5.0, max_map_points=20000,
                 sock=None):
        self.addr = (host, port)
        self.sock = sock or socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setblocking(False)
        self._seq = 0
        self._map_id = 0
        self._frame_id = 0
        self._map_period = 1.0 / map_max_hz if map_max_hz > 0 else 0.0
        self._img_period = 1.0 / image_max_hz if image_max_hz > 0 else 0.0
        self._last_map = {MAP_REPLACE: 0.0, MAP_APPEND: 0.0}
        self._last_img = 0.0
        self.max_map_points = max_map_points
        self.sent = 0
        self.dropped = 0

    def _tx(self, datagram):
        try:
            self.sock.sendto(datagram, self.addr)
            self.sent += 1
        except (BlockingIOError, OSError):
            self.dropped += 1                    # socket buffer full / no route: never block

    def send_pose(self, t_ns, xyz, q_wxyz=(1.0, 0.0, 0.0, 0.0), vel=None, tracked=0):
        if vel is None:
            vel = (float("nan"),) * 3
        self._tx(encode_pose(self._seq, int(t_ns), xyz, q_wxyz, vel, tracked))
        self._seq += 1

    def send_map(self, t_ns, points, mode=MAP_REPLACE, force=False):
        """points: iterable of (x, y, z). REPLACE = current window, APPEND = permanent points."""
        now = time.monotonic()
        if not force and mode == MAP_REPLACE and now - self._last_map[mode] < self._map_period:
            return False
        self._last_map[mode] = now
        pts = list(points)
        if len(pts) > self.max_map_points:          # uniform subsample, keeps the shape
            step = len(pts) / float(self.max_map_points)
            pts = [pts[int(i * step)] for i in range(self.max_map_points)]
        dgrams = encode_map(self._seq, int(t_ns), self._map_id, pts, mode)
        for d in dgrams:
            self._tx(d)
        self._seq += len(dgrams)
        self._map_id += 1
        return True

    def send_image_jpeg(self, t_ns, jpeg, width, height, force=False):
        now = time.monotonic()
        if not force and now - self._last_img < self._img_period:
            return False
        self._last_img = now
        dgrams = encode_image(self._seq, int(t_ns), self._frame_id, jpeg, width, height)
        for d in dgrams:
            self._tx(d)
        self._seq += len(dgrams)
        self._frame_id += 1
        return True
