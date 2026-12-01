"""Xsens Xbus low-level protocol (MTi 1-series: MTi-3 on the DK board, via USB / UART).

Frame:  FA | BID | MID | LEN | [LEN_H LEN_L if LEN == 0xFF] | DATA ... | CS
        checksum: (BID + MID + LEN(+ext) + sum(DATA) + CS) & 0xFF == 0, BID = 0xFF for the host bus.
MTData2 (MID 0x36) payload: repeated [DataID u16 BE | size u8 | data], floats big-endian.

Only what VIO needs is decoded: packet counter, SampleTimeFine (10 kHz device clock),
Euler angles (deg), calibrated acceleration (m/s^2), rate of turn (rad/s), status word.
"""

import struct
from collections import namedtuple

PREAMBLE = 0xFA
BID_MASTER = 0xFF

MID_WAKEUP = 0x3E
MID_WAKEUP_ACK = 0x3F
MID_GOTO_CONFIG = 0x30
MID_GOTO_MEASUREMENT = 0x10
MID_SET_OUTPUT_CONFIG = 0xC0
MID_REQ_DID = 0x00
MID_DEVICE_ID = 0x01
MID_ERROR = 0x42
MID_MTDATA2 = 0x36

# MTData2 data identifiers (type | coordinate system ENU=0x0 | format float32=0x0)
XDI_PACKET_COUNTER = 0x1020
XDI_SAMPLE_TIME_FINE = 0x1060
XDI_QUATERNION = 0x2010
XDI_EULER_ANGLES = 0x2030
XDI_ACCELERATION = 0x4020
XDI_RATE_OF_TURN = 0x8020
XDI_STATUS_WORD = 0xE020
FREQ_EVERY_PACKET = 0xFFFF

SAMPLE_TIME_FINE_HZ = 10000.0
# Output rates the MTi 1-series accepts for its data (integer divisors of 100 Hz).
VALID_RATES = (1, 2, 4, 5, 10, 20, 25, 50, 100)

XbusMessage = namedtuple("XbusMessage", "bid mid payload")
MtData = namedtuple("MtData", "packet_counter sample_time_fine euler_deg acc gyr status")


def checksum(body):
    """Checksum byte for BID..DATA."""
    return (-sum(body)) & 0xFF


def build_message(mid, payload=b"", bid=BID_MASTER):
    n = len(payload)
    if n < 0xFF:
        body = bytes([bid, mid, n]) + bytes(payload)
    else:
        body = bytes([bid, mid, 0xFF, (n >> 8) & 0xFF, n & 0xFF]) + bytes(payload)
    return bytes([PREAMBLE]) + body + bytes([checksum(body)])


def build_output_config(rate_hz, with_status=True):
    """SetOutputConfiguration payload: packet counter + SampleTimeFine every packet,
    Euler / acceleration / rate of turn (and status word) at `rate_hz`."""
    if rate_hz not in VALID_RATES:
        raise ValueError("Xsens MTi 1-series rate must be one of %s Hz" % (VALID_RATES,))
    items = [(XDI_PACKET_COUNTER, FREQ_EVERY_PACKET), (XDI_SAMPLE_TIME_FINE, FREQ_EVERY_PACKET),
             (XDI_EULER_ANGLES, rate_hz), (XDI_ACCELERATION, rate_hz), (XDI_RATE_OF_TURN, rate_hz)]
    if with_status:
        items.append((XDI_STATUS_WORD, rate_hz))
    return b"".join(struct.pack(">HH", did, f) for did, f in items)


def _quat_to_euler_deg(q0, q1, q2, q3):
    import math
    r = math.atan2(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2))
    s = max(-1.0, min(1.0, 2.0 * (q0 * q2 - q3 * q1)))
    p = math.asin(s)
    y = math.atan2(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3))
    return (math.degrees(r), math.degrees(p), math.degrees(y))


def parse_mtdata2(payload):
    """Returns MtData; fields that are not in the packet are None."""
    pc = stf = euler = acc = gyr = status = None
    i, n = 0, len(payload)
    while i + 3 <= n:
        did = (payload[i] << 8) | payload[i + 1]
        size = payload[i + 2]
        i += 3
        if i + size > n:
            break
        d = payload[i:i + size]
        i += size
        t = did & 0xFFF0
        fmt_float32 = (did & 0x0003) == 0
        if did == XDI_PACKET_COUNTER and size >= 2:
            pc = struct.unpack(">H", d[:2])[0]
        elif did == XDI_SAMPLE_TIME_FINE and size >= 4:
            stf = struct.unpack(">I", d[:4])[0]
        elif t == 0x2030 and size >= 12 and fmt_float32:
            euler = struct.unpack(">fff", d[:12])
        elif t == 0x2010 and size >= 16 and fmt_float32 and euler is None:
            euler = _quat_to_euler_deg(*struct.unpack(">ffff", d[:16]))
        elif t in (0x4020, 0x4010) and size >= 12 and fmt_float32 and acc is None:
            acc = struct.unpack(">fff", d[:12])
        elif t == 0x8020 and size >= 12 and fmt_float32:
            gyr = struct.unpack(">fff", d[:12])
        elif t == 0xE020 and size >= 4:
            status = struct.unpack(">I", d[:4])[0]
    return MtData(pc, stf, euler, acc, gyr, status)


class XbusParser:
    """Incremental byte-stream parser: resynchronises on garbage / bad checksums."""

    MAX_LEN = 2048

    def __init__(self):
        self.buf = bytearray()
        self.checksum_errors = 0
        self.dropped_bytes = 0

    def feed(self, data):
        self.buf.extend(data)
        out = []
        b = self.buf
        while True:
            start = b.find(bytes([PREAMBLE]))
            if start < 0:
                self.dropped_bytes += len(b)
                b.clear()
                break
            if start:
                self.dropped_bytes += start
                del b[:start]
            if len(b) < 4:
                break
            length = b[3]
            hdr = 4
            if length == 0xFF:
                if len(b) < 6:
                    break
                length = (b[4] << 8) | b[5]
                hdr = 6
            if length > self.MAX_LEN:
                del b[:1]
                self.dropped_bytes += 1
                continue
            total = hdr + length + 1
            if len(b) < total:
                break
            frame = bytes(b[:total])
            if sum(frame[1:]) & 0xFF:
                self.checksum_errors += 1
                del b[:1]                 # false preamble: resync on the next 0xFA
                self.dropped_bytes += 1
                continue
            out.append(XbusMessage(frame[1], frame[2], frame[hdr:hdr + length]))
            del b[:total]
        return out
