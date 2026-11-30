import ctypes
import os
import subprocess
import sys
import tempfile

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
C_SRC = os.path.join(REPO_ROOT, "firmware", "src", "drivers", "crsf.c")
INC_DRV = os.path.join(REPO_ROOT, "firmware", "src", "drivers")
DLL_PATH = os.path.join(tempfile.gettempdir(), "crsf_host.dll")


class CrsfState(ctypes.Structure):
    _fields_ = [
        ("pwm", ctypes.c_uint16 * 16),
        ("channel_count", ctypes.c_uint8),
        ("link_quality", ctypes.c_uint8),
        ("rssi_dbm", ctypes.c_int8),
        ("snr_db", ctypes.c_int8),
        ("frame_count", ctypes.c_uint32),
        ("crc_error_count", ctypes.c_uint32),
        ("last_frame_ms", ctypes.c_uint32),
        ("link_up", ctypes.c_bool),
    ]


def crc8_dvb_s2(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0xD5) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc


def pack_crsf_channels(ch16) -> bytes:
    assert len(ch16) == 16
    bits = 0
    bitlen = 0
    out = bytearray()
    for val in ch16:
        bits |= (val & 0x7FF) << bitlen
        bitlen += 11
        while bitlen >= 8:
            out.append(bits & 0xFF)
            bits >>= 8
            bitlen -= 8
    if bitlen > 0:
        out.append(bits & 0xFF)
    assert len(out) == 22
    body = bytes([0x16]) + bytes(out)
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


def pack_link_stats(rssi1=48, rssi2=52, lq=100, snr=8, ant=0) -> bytes:
    payload = bytes([rssi1, rssi2, lq, snr & 0xFF, ant, 2, 3, 45, 99, 7])
    body = bytes([0x14]) + payload
    return bytes([0xC8, len(body) + 1]) + body + bytes([crc8_dvb_s2(body)])


def main():
    cmd = ["gcc", "-shared", "-O2", "-DHOST_SIL_CRSF", f"-I{INC_DRV}", C_SRC, "-o", DLL_PATH]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stderr)
        sys.exit(1)

    lib = ctypes.CDLL(DLL_PATH)
    lib.crsf_init()

    # 1. Test 16-channel packing & decoding (min=172->988us, mid=992->1500us, max=1811->2011us)
    ticks = [992] * 16
    ticks[0] = 172   # Roll min
    ticks[2] = 1811  # Throttle max
    ticks[4] = 1792  # Arm HIGH (~2000us)
    frame = pack_crsf_channels(ticks)
    lib.crsf_parse_bytes(frame, len(frame), 1000)

    st = CrsfState()
    lib.crsf_get_state(ctypes.byref(st))
    assert st.link_up and st.channel_count == 16 and st.frame_count == 1
    assert st.pwm[0] == 988, f"Expected 988, got {st.pwm[0]}"
    assert st.pwm[1] == 1500, f"Expected 1500, got {st.pwm[1]}"
    assert st.pwm[2] == 2011, f"Expected 2011, got {st.pwm[2]}"
    assert st.pwm[4] == 2000, f"Expected 2000, got {st.pwm[4]}"
    print(f"[PASS] Test 1 CRSF 16-ch decode: CH1={st.pwm[0]}us, CH2={st.pwm[1]}us, CH3={st.pwm[2]}us, CH5={st.pwm[4]}us")

    # 2. Test LINK_STATISTICS
    ls = pack_link_stats(rssi1=55, lq=98, snr=9)
    lib.crsf_parse_bytes(ls, len(ls), 1020)
    lib.crsf_get_state(ctypes.byref(st))
    assert st.link_quality == 98 and st.rssi_dbm == -55 and st.snr_db == 9
    print(f"[PASS] Test 2 CRSF Link Stats: LQ={st.link_quality}%, RSSI={st.rssi_dbm}dBm, SNR={st.snr_db}dB")

    # 3. Test Corrupted CRC rejection
    bad = bytearray(frame)
    bad[-1] ^= 0xFF
    lib.crsf_parse_bytes(bytes(bad), len(bad), 1040)
    lib.crsf_get_state(ctypes.byref(st))
    assert st.crc_error_count == 1 and st.frame_count == 1
    print("[PASS] Test 3 CRSF CRC-8 Rejection")

    # 4. Test CRSF Telemetry Encoders (Attitude, Battery, Vario, BaroAlt, FlightMode, GPS)
    import math, struct
    buf = (ctypes.c_uint8 * 64)()

    lib.crsf_encode_attitude.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_float, ctypes.c_float, ctypes.c_float]
    lib.crsf_encode_attitude.restype = ctypes.c_size_t
    n = lib.crsf_encode_attitude(buf, math.radians(10.0), math.radians(-15.0), math.radians(90.0))
    att = bytes(buf[:n])
    assert n == 10 and att[0] == 0xC8 and att[1] == 8 and att[2] == 0x1E
    assert att[-1] == crc8_dvb_s2(att[2:-1])
    p_i, r_i, y_i = struct.unpack(">hhh", att[3:9])
    assert abs(p_i - int(math.radians(10.0) * 10000)) <= 2
    assert abs(r_i - int(math.radians(-15.0) * 10000)) <= 2
    assert abs(y_i - int(math.radians(90.0) * 10000)) <= 2

    lib.crsf_encode_battery.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_float, ctypes.c_float, ctypes.c_uint32, ctypes.c_uint8]
    lib.crsf_encode_battery.restype = ctypes.c_size_t
    n = lib.crsf_encode_battery(buf, 12.6, 15.4, 450, 82)
    bat = bytes(buf[:n])
    assert n == 12 and bat[2] == 0x08 and bat[-1] == crc8_dvb_s2(bat[2:-1])
    dv, da = struct.unpack(">HH", bat[3:7])
    assert dv == 126 and da == 154 and bat[9] == 450 - 256 and bat[10] == 82

    lib.crsf_encode_flight_mode.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_char_p]
    lib.crsf_encode_flight_mode.restype = ctypes.c_size_t
    n = lib.crsf_encode_flight_mode(buf, b"ALTH*")
    fm = bytes(buf[:n])
    assert fm[2] == 0x21 and fm[3:-1] == b"ALTH*\x00" and fm[-1] == crc8_dvb_s2(fm[2:-1])

    lib.crsf_encode_vario.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_float]
    lib.crsf_encode_vario.restype = ctypes.c_size_t
    n = lib.crsf_encode_vario(buf, -0.5)
    vr = bytes(buf[:n])
    assert n == 6 and vr[2] == 0x07 and struct.unpack(">h", vr[3:5])[0] == -50 and vr[-1] == crc8_dvb_s2(vr[2:-1])

    lib.crsf_encode_baro_alt.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_float]
    lib.crsf_encode_baro_alt.restype = ctypes.c_size_t
    n = lib.crsf_encode_baro_alt(buf, 12.5)
    ba = bytes(buf[:n])
    assert n == 6 and ba[2] == 0x09 and struct.unpack(">H", ba[3:5])[0] == 10125 and ba[-1] == crc8_dvb_s2(ba[2:-1])

    lib.crsf_encode_gps.argtypes = [ctypes.POINTER(ctypes.c_uint8), ctypes.c_int32, ctypes.c_int32, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_uint8]
    lib.crsf_encode_gps.restype = ctypes.c_size_t
    n = lib.crsf_encode_gps(buf, 210285110, 1058048170, 5.0, 180.0, 25.0, 12)
    gp = bytes(buf[:n])
    assert n == 19 and gp[2] == 0x02 and gp[-1] == crc8_dvb_s2(gp[2:-1])
    lat, lon, spd, hdg, alt, sats = struct.unpack(">iiHHHB", gp[3:18])
    assert lat == 210285110 and lon == 1058048170 and spd == 180 and hdg == 18000 and alt == 1025 and sats == 12
    print("[PASS] Test 4 CRSF Telemetry Encoders (Attitude, Battery, FlightMode, Vario, BaroAlt, GPS)")

    print("ALL 4 CRSF DRIVER TESTS PASSED!")


if __name__ == "__main__":
    main()
