"""Decoder for the Pixhawk `imu_stream` binary protocol (firmware/src/comms/imu_stream.h).

Packet: A5 5A | type | len | payload[len] | crc16 (CCITT, init 0xFFFF, over type..payload)
  type 0x01 IMU6   (len 52, v2): u16 seq, u8 flags, u8 n_avg, u64 t_us, f32 acc[3], f32 gyr[3],
                   f32 temp, f32 att[3] (Mahony roll/pitch/yaw [rad], FRD->NED, NaN if invalid)
                   (len 40 = protocol v1, same without att; still accepted)
  type 0x02 STATUS (len 16): u32 produced, u32 ring_overflow, u32 usb_short, u16 rate_hz, u16 proto

The stream may also contain ASCII text (CLI replies such as "[IMU_STREAM] rate=200 Hz").
The parser skips anything that is not a CRC-valid packet and re-synchronises byte by byte,
so text or a corrupted packet never desynchronises the following packets.
Pure Python 3.8+, no dependencies.
"""

import struct
from collections import namedtuple

SYNC0 = 0xA5
SYNC1 = 0x5A
TYPE_IMU6 = 0x01
TYPE_STATUS = 0x02
_PAYLOAD_LENS = {TYPE_IMU6: (52, 40), TYPE_STATUS: (16,)}

FLAG_HEALTHY = 0x01
FLAG_GYRO_CAL = 0x02
FLAG_CLIPPING = 0x04
FLAG_ATT_VALID = 0x08

#: Raw IMU sample exactly as sent by the Pixhawk: body FRD, specific force [m/s^2], gyro [rad/s]
#: att = (roll, pitch, yaw) [rad] FRD->NED from the Pixhawk Mahony AHRS, or None
ImuPacket = namedtuple("ImuPacket", "seq flags n_avg t_us acc gyr temp_c att")
StatusPacket = namedtuple("StatusPacket", "produced ring_overflow usb_short rate_hz proto")

_IMU6_V1 = struct.Struct("<HBBQ3f3ff")
_IMU6 = struct.Struct("<HBBQ3f3ff3f")
_STATUS = struct.Struct("<IIIHH")


def crc16_ccitt(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def encode_imu6(seq, flags, n_avg, t_us, acc, gyr, temp_c, att=None):
    """Reference encoder (used by tests and the bench simulator). att=None -> NaN, bit3 clear."""
    nan = float("nan")
    if att is None:
        att = (nan, nan, nan)
        flags &= ~FLAG_ATT_VALID
    else:
        flags |= FLAG_ATT_VALID
    payload = _IMU6.pack(seq & 0xFFFF, flags, n_avg, t_us, *acc, *gyr, temp_c, *att)
    body = bytes([TYPE_IMU6, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + struct.pack("<H", crc16_ccitt(body))


def encode_status(produced, overflow, usb_short, rate_hz, proto=1):
    payload = _STATUS.pack(produced, overflow, usb_short, rate_hz, proto)
    body = bytes([TYPE_STATUS, len(payload)]) + payload
    return bytes([SYNC0, SYNC1]) + body + struct.pack("<H", crc16_ccitt(body))


class StreamParser:
    """Incremental, CRC-checked, self-resynchronising parser."""

    def __init__(self):
        self._buf = bytearray()
        self.crc_errors = 0
        self.packets = 0
        self.skipped_bytes = 0

    def feed(self, data):
        """Feed raw bytes; returns a list of ImuPacket / StatusPacket."""
        self._buf.extend(data)
        out = []
        buf = self._buf
        i = 0
        n = len(buf)
        while True:
            # find sync
            while i + 1 < n and not (buf[i] == SYNC0 and buf[i + 1] == SYNC1):
                i += 1
                self.skipped_bytes += 1
            if i + 4 > n:
                break
            ptype = buf[i + 2]
            plen = buf[i + 3]
            if plen not in _PAYLOAD_LENS.get(ptype, ()):
                i += 1                      # not a real header (e.g. 0xA5 inside a float)
                self.skipped_bytes += 1
                continue
            total = 6 + plen
            if i + total > n:
                break                       # wait for the rest of the packet
            body = bytes(buf[i + 2:i + 4 + plen])
            crc_rx = buf[i + 4 + plen] | (buf[i + 5 + plen] << 8)
            if crc16_ccitt(body) != crc_rx:
                self.crc_errors += 1
                i += 1                      # resync from the next byte
                continue
            payload = body[2:]
            if ptype == TYPE_IMU6:
                if plen == _IMU6.size:
                    v = _IMU6.unpack(payload)
                    att = (v[11], v[12], v[13]) if (v[1] & FLAG_ATT_VALID) else None
                else:
                    v = _IMU6_V1.unpack(payload)
                    att = None
                out.append(ImuPacket(v[0], v[1], v[2], v[3], (v[4], v[5], v[6]),
                                     (v[7], v[8], v[9]), v[10], att))
            else:
                out.append(StatusPacket(*_STATUS.unpack(payload)))
            self.packets += 1
            i += total
        del buf[:i]
        if len(buf) > 4096:                 # garbage flood protection
            del buf[:-64]
        return out
