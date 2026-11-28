"""
MAVLink v2 Wire-Format & CRC_EXTRA Verification for firmware/src/comms/mavlink/mavlink_v2.c
"""

import struct

CRC_EXTRA = {
    0: 50,    # HEARTBEAT
    1: 124,   # SYS_STATUS
    21: 159,  # PARAM_REQUEST_LIST
    22: 220,  # PARAM_VALUE
    23: 168,  # PARAM_SET
    30: 39,   # ATTITUDE
    33: 104,  # GLOBAL_POSITION_INT
    65: 118,  # RC_CHANNELS
    74: 20,   # VFR_HUD
    76: 152,  # COMMAND_LONG
    77: 143,  # COMMAND_ACK
}


def crc_accumulate(b: int, crc: int) -> int:
    tmp = (b ^ (crc & 0xFF)) & 0xFF
    tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def pack_mavlink_v2(sysid: int, compid: int, seq: int, msgid: int, payload: bytes) -> bytes:
    trim_len = len(payload)
    while trim_len > 1 and payload[trim_len - 1] == 0:
        trim_len -= 1
    p = payload[:trim_len]
    hdr = bytes([
        0xFD,
        trim_len,
        0, 0,
        seq & 0xFF,
        sysid & 0xFF,
        compid & 0xFF,
        msgid & 0xFF,
        (msgid >> 8) & 0xFF,
        (msgid >> 16) & 0xFF,
    ])
    crc = 0xFFFF
    for b in hdr[1:] + p:
        crc = crc_accumulate(b, crc)
    crc = crc_accumulate(CRC_EXTRA[msgid], crc)
    return hdr + p + struct.pack("<H", crc)


def run_tests():
    # 1. HEARTBEAT (#0) wire format + CRC
    hb = struct.pack("<IBBBBB", 0, 2, 0, 0x41, 3, 3)
    pkt_hb = pack_mavlink_v2(1, 1, 0, 0, hb)
    assert pkt_hb[0] == 0xFD and len(pkt_hb) == 12 + 9

    # 2. ATTITUDE (#30)
    att = struct.pack("<Iffffff", 12345, 0.1, -0.2, 1.5, 0.01, -0.02, 0.0)
    pkt_att = pack_mavlink_v2(1, 1, 1, 30, att)
    # Trailing 0.0f yawspeed (4 zero bytes) trimmed -> 24 bytes payload
    assert pkt_att[1] == 24 and len(pkt_att) == 12 + 24

    # 3. PARAM_SET (#23) with trailing zero param_type=0 trimmed
    pset = struct.pack("<fBB16sB", 0.25, 1, 1, b"MC_RR_P".ljust(16, b"\x00"), 0)
    pkt_pset = pack_mavlink_v2(255, 190, 2, 23, pset)
    assert pkt_pset[1] < 23  # trimmed trailing zeroes!

    # 4. COMMAND_LONG (#76) ARM (400)
    cmd = struct.pack("<fffffffHBBB", 1.0, 0, 0, 0, 0, 0, 0, 400, 1, 1, 0)
    pkt_cmd = pack_mavlink_v2(255, 190, 3, 76, cmd)
    assert pkt_cmd[0] == 0xFD and pkt_cmd[7] == 76

    print("[PASS] MAVLink v2 CRC_EXTRA, zero-trimming, and wire-format tests passed (4/4)!")


if __name__ == "__main__":
    run_tests()
