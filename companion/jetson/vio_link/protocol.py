"""VIO link: Jetson -> PC over Ethernet (UDP), little-endian.

Every datagram starts with a 16-byte header:
    magic  b"VL" | version u8 (1) | type u8 | seq u32 | t_ns u64 (VIO timestamp)

type 1 POSE   (fixed 72 B payload)
    f64 x, y, z            position [m] in the VIO world frame
    f64 qw, qx, qy, qz     orientation (body -> world)
    f32 vx, vy, vz         velocity [m/s] (NaN if unknown)
    u32 tracked_features   features used by the estimator this frame (0 if unknown)
type 2 MAP    one chunk of a feature-point map snapshot
    u32 map_id, u16 chunk_idx, u16 chunk_count, u16 n_points, u8 mode, u8 reserved
    then n_points * (f32 x, f32 y, f32 z)
    mode 0 = REPLACE (snapshot shown as-is: dense map or current landmarks),
    mode 1 = APPEND (feature points accumulated + voxel-deduplicated on the PC)
type 3 IMAGE  one chunk of a JPEG (tracked-feature image)
    u32 frame_id, u16 chunk_idx, u16 chunk_count, u16 width, u16 height, then JPEG bytes

Chunks keep every datagram < 1472 B (no IP fragmentation on a 1500-MTU Ethernet link).
"""

import struct
from collections import namedtuple

MAGIC = b"VL"
VERSION = 1
T_POSE, T_MAP, T_IMAGE = 1, 2, 3
MAP_REPLACE, MAP_APPEND = 0, 1
MAX_DATAGRAM = 1472

_HDR = struct.Struct("<2sBBIQ")
_POSE = struct.Struct("<3d4d3fI")
_MAPH = struct.Struct("<IHHHBB")
_IMGH = struct.Struct("<IHHHH")
_PT = struct.Struct("<3f")

MAX_POINTS_PER_CHUNK = (MAX_DATAGRAM - _HDR.size - _MAPH.size) // _PT.size   # 120
MAX_JPEG_PER_CHUNK = MAX_DATAGRAM - _HDR.size - _IMGH.size

Pose = namedtuple("Pose", "seq t_ns x y z qw qx qy qz vx vy vz tracked")
MapChunk = namedtuple("MapChunk", "seq t_ns map_id idx count mode points")
ImageChunk = namedtuple("ImageChunk", "seq t_ns frame_id idx count width height data")


def encode_pose(seq, t_ns, xyz, q_wxyz=(1.0, 0.0, 0.0, 0.0), vel=(float("nan"),) * 3, tracked=0):
    return _HDR.pack(MAGIC, VERSION, T_POSE, seq & 0xFFFFFFFF, t_ns) + \
        _POSE.pack(*xyz, *q_wxyz, *vel, tracked)


def encode_map(seq, t_ns, map_id, points, mode=MAP_REPLACE):
    """Splits an iterable of (x, y, z) into datagrams. Returns list[bytes]."""
    pts = list(points)
    count = max(1, (len(pts) + MAX_POINTS_PER_CHUNK - 1) // MAX_POINTS_PER_CHUNK)
    out = []
    for idx in range(count):
        part = pts[idx * MAX_POINTS_PER_CHUNK:(idx + 1) * MAX_POINTS_PER_CHUNK]
        body = b"".join(_PT.pack(*p) for p in part)
        out.append(_HDR.pack(MAGIC, VERSION, T_MAP, (seq + idx) & 0xFFFFFFFF, t_ns) +
                   _MAPH.pack(map_id & 0xFFFFFFFF, idx, count, len(part), mode, 0) + body)
    return out


def encode_image(seq, t_ns, frame_id, jpeg, width, height):
    count = max(1, (len(jpeg) + MAX_JPEG_PER_CHUNK - 1) // MAX_JPEG_PER_CHUNK)
    if count > 0xFFFF:
        raise ValueError("image too large")
    out = []
    for idx in range(count):
        part = jpeg[idx * MAX_JPEG_PER_CHUNK:(idx + 1) * MAX_JPEG_PER_CHUNK]
        out.append(_HDR.pack(MAGIC, VERSION, T_IMAGE, (seq + idx) & 0xFFFFFFFF, t_ns) +
                   _IMGH.pack(frame_id & 0xFFFFFFFF, idx, count, width, height) + part)
    return out


def decode(datagram):
    """Returns Pose / MapChunk / ImageChunk, or None for anything malformed."""
    if len(datagram) < _HDR.size:
        return None
    magic, ver, typ, seq, t_ns = _HDR.unpack_from(datagram, 0)
    if magic != MAGIC or ver != VERSION:
        return None
    body = datagram[_HDR.size:]
    try:
        if typ == T_POSE and len(body) == _POSE.size:
            return Pose(seq, t_ns, *_POSE.unpack(body))
        if typ == T_MAP and len(body) >= _MAPH.size:
            map_id, idx, count, n, mode, _ = _MAPH.unpack_from(body, 0)
            raw = body[_MAPH.size:]
            if len(raw) != n * _PT.size or idx >= count:
                return None
            pts = [_PT.unpack_from(raw, k * _PT.size) for k in range(n)]
            return MapChunk(seq, t_ns, map_id, idx, count, mode, pts)
        if typ == T_IMAGE and len(body) >= _IMGH.size:
            fid, idx, count, w, h = _IMGH.unpack_from(body, 0)
            if idx >= count:
                return None
            return ImageChunk(seq, t_ns, fid, idx, count, w, h, bytes(body[_IMGH.size:]))
    except struct.error:
        return None
    return None


class Reassembler:
    """Collects MAP / IMAGE chunks; returns a complete object once all chunks arrived.
    Incomplete objects are dropped when a newer id starts (UDP loss tolerant)."""

    def __init__(self):
        self._maps = {}
        self._imgs = {}

    def add(self, msg):
        if isinstance(msg, MapChunk):
            key = msg.map_id
            store = self._maps
        elif isinstance(msg, ImageChunk):
            key = msg.frame_id
            store = self._imgs
        else:
            return msg
        for k in [k for k in store if k < key - 4]:      # forget stale partial objects
            del store[k]
        entry = store.setdefault(key, {"count": msg.count, "parts": {}, "first": msg})
        entry["parts"][msg.idx] = msg
        if len(entry["parts"]) < entry["count"]:
            return None
        del store[key]
        parts = [entry["parts"][i] for i in range(entry["count"])]
        if isinstance(msg, MapChunk):
            pts = [p for c in parts for p in c.points]
            return ("map", msg.map_id, msg.t_ns, msg.mode, pts)
        return ("image", msg.frame_id, msg.t_ns, msg.width, msg.height,
                b"".join(c.data for c in parts))
