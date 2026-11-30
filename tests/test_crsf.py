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

    print("ALL 3 CRSF DRIVER TESTS PASSED!")


if __name__ == "__main__":
    main()
