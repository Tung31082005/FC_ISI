"""
Xsens MTi-3 plugged directly into the Jetson (USB, Xbus) -> XsensUsbStream -> ISILAB MSCKF.
A fake MTi-3 speaks real Xbus over a pty (acks GoToConfig / SetOutputConfiguration /
GoToMeasurement, then streams MTData2 with SampleTimeFine).

Run: cd companion/jetson/vio && python3 -m pytest -q tests/test_xsens_usb.py
"""

import math
import os
import pty
import select
import struct
import sys
import threading
import time
import tty

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
VIO_ROOT = os.path.abspath(os.path.join(HERE, ".."))
JETSON = os.path.abspath(os.path.join(VIO_ROOT, ".."))
sys.path.insert(0, VIO_ROOT)
sys.path.insert(0, JETSON)

from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from xsens_imu import xbus  # noqa: E402
from xsens_imu.driver import AxisMap, XsensImu  # noqa: E402

G = 9.80665


def raw_still(roll_deg, pitch_deg, yaw_deg):
    """What a still MTi outputs: ENU Euler (deg) and specific force in the sensor frame."""
    R = Rot.from_euler("xyz", [roll_deg, pitch_deg, yaw_deg], degrees=True).as_matrix()
    return R.T @ np.array([0.0, 0.0, G])


def mtdata2(pc, stf, euler, acc, gyr, status=0):
    p = struct.pack(">HBH", xbus.XDI_PACKET_COUNTER, 2, pc & 0xFFFF)
    p += struct.pack(">HBI", xbus.XDI_SAMPLE_TIME_FINE, 4, stf & 0xFFFFFFFF)
    p += struct.pack(">HB3f", xbus.XDI_EULER_ANGLES, 12, *euler)
    p += struct.pack(">HB3f", xbus.XDI_ACCELERATION, 12, *acc)
    p += struct.pack(">HB3f", xbus.XDI_RATE_OF_TURN, 12, *gyr)
    p += struct.pack(">HBI", xbus.XDI_STATUS_WORD, 4, status)
    return xbus.build_message(xbus.MID_MTDATA2, p)


# ---------------------------------------------------------------- protocol unit tests
def test_build_message_checksum_matches_known_gotomeasurement():
    assert xbus.build_message(xbus.MID_GOTO_MEASUREMENT) == bytes([0xFA, 0xFF, 0x10, 0x00, 0xF1])
    assert xbus.build_message(xbus.MID_GOTO_CONFIG) == bytes([0xFA, 0xFF, 0x30, 0x00, 0xD1])


def test_output_config_payload_and_rate_validation():
    p = xbus.build_output_config(100)
    items = [struct.unpack(">HH", p[i:i + 4]) for i in range(0, len(p), 4)]
    assert (0x1020, 0xFFFF) in items and (0x1060, 0xFFFF) in items
    assert (0x2030, 100) in items and (0x4020, 100) in items and (0x8020, 100) in items
    with pytest.raises(ValueError):
        xbus.build_output_config(200)


def test_parser_resyncs_on_garbage_bad_checksum_and_split_reads():
    good = mtdata2(7, 1234, (1, 2, 3), (0, 0, G), (0.1, 0.2, 0.3))
    bad = bytearray(good)
    bad[10] ^= 0x55
    stream = b"\x00\xfa\x13garbage" + bytes(bad) + good + good
    parser = xbus.XbusParser()
    msgs = []
    for i in range(0, len(stream), 7):           # byte-by-byte-ish USB chunks
        msgs += parser.feed(stream[i:i + 7])
    assert len(msgs) == 2 and parser.checksum_errors >= 1
    d = xbus.parse_mtdata2(msgs[0].payload)
    assert d.packet_counter == 7 and d.sample_time_fine == 1234
    assert np.allclose(d.euler_deg, (1, 2, 3)) and np.allclose(d.gyr, (0.1, 0.2, 0.3))


def test_extended_length_frame():
    payload = bytes(range(256)) * 2
    msg = xbus.build_message(0x55, payload)
    assert msg[3] == 0xFF
    out = xbus.XbusParser().feed(msg)
    assert len(out) == 1 and out[0].payload == payload


def test_quaternion_only_packet_gives_euler():
    q = Rot.from_euler("xyz", [10, -20, 30], degrees=True).as_quat()      # x y z w
    p = struct.pack(">HB4f", xbus.XDI_QUATERNION, 16, q[3], q[0], q[1], q[2])
    d = xbus.parse_mtdata2(p)
    assert np.allclose(d.euler_deg, (10, -20, 30), atol=1e-4)


def test_sample_time_fine_wrap_is_unwrapped():
    imu = XsensImu(port="x", configure=False)
    t1 = imu._device_time(2 ** 32 - 100)
    t2 = imu._device_time(50)
    assert abs((t2 - t1) - 150 / 10000.0) < 1e-9


# ---------------------------------------------------------------- axis convention
def test_axis_map_is_identical_to_esp32_firmware():
    """firmware/esp32c6/xsens_mti.cpp: invert X,Z; roll' = -(r -/+ 180); pitch' = -p; yaw kept."""
    m = AxisMap()
    assert m.vec((1.0, 2.0, 3.0)) == (-1.0, 2.0, -3.0)
    assert m.euler((10.0, 5.0, 30.0)) == (170.0, -5.0, 30.0)
    assert m.euler((-10.0, 5.0, 30.0)) == (-170.0, -5.0, 30.0)


@pytest.mark.parametrize("seed", range(20))
def test_converted_attitude_consistent_with_msckf_gravity_model(seed):
    """MSCKF: a_hat = R_wi^T * (0,0,g), R_wi = from_euler('xyz', rpy_deg). The ESP32 convention
    (now reproduced) must keep that exact (it is the raw attitude, world yawed by 180 deg)."""
    rng = np.random.default_rng(seed)
    e = (rng.uniform(-60, 60), rng.uniform(-60, 60), rng.uniform(-180, 180))
    m = AxisMap()
    acc = np.array(m.vec(tuple(raw_still(*e))))
    R_wi = Rot.from_euler("xyz", m.euler(e), degrees=True).as_matrix()
    assert np.allclose(R_wi.T @ np.array([0.0, 0.0, G]), acc, atol=1e-9)


# ---------------------------------------------------------------- fake MTi-3 over a pty
class FakeMti(threading.Thread):
    def __init__(self, fd, euler=(4.0, -3.0, 70.0), stf0=2 ** 32 - 3000):
        super().__init__(daemon=True)
        self.fd, self.euler, self.stf = fd, euler, stf0
        self.acc = tuple(raw_still(*euler))
        self.measuring, self.rate, self.stop_flag = False, 0, False
        self.cmds = []

    def _reply(self, mid, payload=b""):
        os.write(self.fd, xbus.build_message(mid, payload))

    def run(self):
        parser, pc = xbus.XbusParser(), 0
        nxt = time.monotonic()
        while not self.stop_flag:
            r, _, _ = select.select([self.fd], [], [], 0.002)
            if r:
                try:
                    data = os.read(self.fd, 256)
                except OSError:
                    return
                for m in parser.feed(data):
                    self.cmds.append(m.mid)
                    if m.mid == xbus.MID_GOTO_CONFIG:
                        self.measuring = False
                    elif m.mid == xbus.MID_SET_OUTPUT_CONFIG:
                        self.rate = struct.unpack(">HH", m.payload[8:12])[1]
                    elif m.mid == xbus.MID_GOTO_MEASUREMENT:
                        self.measuring = True
                    self._reply(m.mid + 1)
            now = time.monotonic()
            if self.measuring and self.rate and now >= nxt:
                per = 1.0 / self.rate
                os.write(self.fd, mtdata2(pc, self.stf, self.euler, self.acc, (0.0, 0.0, 0.0)))
                pc += 1
                self.stf = (self.stf + int(10000 / self.rate)) & 0xFFFFFFFF
                nxt = nxt + per if now - nxt < 0.1 else now + per


@pytest.fixture
def xsens_stream():
    from vio_system.xsens_usb_stream import XsensUsbStream
    master, slave = pty.openpty()
    tty.setraw(master)
    dev = FakeMti(master)
    dev.start()
    stream = XsensUsbStream(port=os.ttyname(slave), rate_hz=100)
    stream.start()
    yield stream, dev
    stream.stop()
    dev.stop_flag = True


def test_xsens_usb_stream_configures_device_and_is_drop_in(xsens_stream):
    stream, dev = xsens_stream
    deadline = time.time() + 5
    while time.time() < deadline and len(stream.samples) < 150:
        time.sleep(0.05)
    assert dev.cmds[:3] == [xbus.MID_GOTO_CONFIG, xbus.MID_SET_OUTPUT_CONFIG, xbus.MID_GOTO_MEASUREMENT]
    assert dev.rate == 100 and stream.is_connected and not stream.is_simulated
    s = stream.get_latest()
    assert s.tag == "Xsens" and s.accel.shape == (3,) and s.gyro.shape == (3,)
    assert abs(np.linalg.norm(s.accel) - G) < 1e-4
    assert np.allclose(s.rpy_deg, AxisMap().euler(dev.euler), atol=1e-3)
    t1 = s.timestamp
    win = stream.get_between(t1 - 0.5, t1)
    assert 40 <= len(win) <= 60, "~100 Hz real samples (ESP32 path was 50 Hz)"
    ts = [x.timestamp for x in win]
    assert all(b > a for a, b in zip(ts, ts[1:])), "strictly increasing across the STF wrap"
    assert abs(t1 - time.time()) < 0.5
    st = stream.stats()
    assert st["lost"] == 0 and st["checksum_errors"] == 0 and st["configured"]


def test_msckf_stays_still_with_xsens_usb(xsens_stream):
    from vio_system.msckf import MSCKF
    stream, dev = xsens_stream
    time.sleep(2.5)
    samples = list(stream.samples)
    assert len(samples) > 150
    msckf = MSCKF(attitude_sigma_deg=(1.5, 1.5, 5.0))
    for s in samples:
        msckf.propagate_imu(s.accel, s.gyro, s.timestamp, rpy_deg=s.rpy_deg)
    pose = msckf.get_6dof_pose()
    drift = math.sqrt(pose["x"] ** 2 + pose["y"] ** 2 + pose["z"] ** 2)
    speed = math.sqrt(pose["vx"] ** 2 + pose["vy"] ** 2 + pose["vz"] ** 2)
    assert speed < 0.05 and drift < 0.05, "gravity cancelled -> no drift (%.3f m, %.3f m/s)" % (drift, speed)


def test_main_vio_cli_defaults_to_xsens_usb():
    import argparse
    from vio_system.main_vio import add_vio_upgrade_args, vio_upgrade_kwargs
    ap = argparse.ArgumentParser()
    ap.add_argument("--features", type=int, default=120)
    add_vio_upgrade_args(ap)
    kw = vio_upgrade_kwargs(ap.parse_args([]))
    assert kw["imu_source"] == "xsens_usb" and kw["imu_rate"] == 100 and kw["xsens_configure"]
    kw = vio_upgrade_kwargs(ap.parse_args(["--imu-source", "pixhawk", "--xsens-keep-config"]))
    assert kw["imu_source"] == "pixhawk" and not kw["xsens_configure"]


def test_axes_presets_and_mounting_hint(capsys):
    from vio_system.xsens_usb_stream import AXES_PRESETS, XsensUsbStream
    upright = raw_still(0.0, 0.0, 0.0)                       # Xsens flat, z up: (0, 0, +g)
    assert AxisMap(AXES_PRESETS["native"]).vec(tuple(upright))[2] > 9.0
    assert AxisMap(AXES_PRESETS["esp32"]).vec(tuple(upright))[2] < -9.0
    st = XsensUsbStream(port="none")
    st._report_mounting(np.array(AxisMap(AXES_PRESETS["esp32"]).vec(tuple(upright))))
    assert "--xsens-axes native --cam-imu-preset forward_flu" in capsys.readouterr().out
    with pytest.raises(ValueError):
        XsensUsbStream(axes="bad")


def test_cli_new_options():
    import argparse
    from vio_system.main_vio import add_vio_upgrade_args, vio_upgrade_kwargs
    ap = argparse.ArgumentParser()
    ap.add_argument("--features", type=int, default=120)
    add_vio_upgrade_args(ap)
    kw = vio_upgrade_kwargs(ap.parse_args([]))
    assert kw["xsens_axes"] == "esp32" and kw["max_speed"] == 2.0 and kw["vision_timeout"] == 1.0
    assert kw["log_csv"] == "vio_log.csv"
    kw = vio_upgrade_kwargs(ap.parse_args(["--xsens-axes", "native", "--max-speed", "4", "--log-csv", ""]))
    assert kw["xsens_axes"] == "native" and kw["max_speed"] == 4.0 and kw["log_csv"] == ""
