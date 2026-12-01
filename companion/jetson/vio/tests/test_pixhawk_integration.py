"""
Integration tests: Pixhawk 2.4.8 IMU (FC_ISI imu_stream) -> PixhawkImuStream -> ISILAB MSCKF,
and the MSCKF result -> PcLink (Ethernet/UDP) -> PC viewer receiver.

Run: cd companion/jetson/vio && python3 -m pytest -q tests
"""

import math
import os
import pty
import select
import sys
import threading
import time

import numpy as np
import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
VIO_ROOT = os.path.abspath(os.path.join(HERE, ".."))
JETSON = os.path.abspath(os.path.join(VIO_ROOT, ".."))
sys.path.insert(0, VIO_ROOT)
sys.path.insert(0, JETSON)
sys.path.insert(0, os.path.abspath(os.path.join(JETSON, "..", "pc")))

from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from pixhawk_imu import protocol as P  # noqa: E402
from pixhawk_imu.frames import FrameConverter, ned_frd_euler_to_zup_flu_rpy_deg  # noqa: E402

G = 9.80665


def frd_specific_force_at_rest(roll, pitch, yaw):
    """Accelerometer reading (FRD) of a still body with NED attitude (roll, pitch, yaw)."""
    R_nb = Rot.from_euler("ZYX", [yaw, pitch, roll]).as_matrix()      # body FRD -> NED
    return -R_nb.T @ np.array([0.0, 0.0, G])                          # f = -R^T g_ned


@pytest.mark.parametrize("seed", range(20))
def test_attitude_conversion_consistent_with_msckf_gravity_model(seed):
    """R_wi built by the MSCKF from our rpy_deg must predict exactly the accel we publish:
    a_hat = R_wi^T * (-g_world), g_world = (0, 0, -9.81)  (msckf.propagate_imu)."""
    rng = np.random.default_rng(seed)
    roll, pitch, yaw = rng.uniform(-0.8, 0.8), rng.uniform(-0.7, 0.7), rng.uniform(-3.1, 3.1)
    f_frd = frd_specific_force_at_rest(roll, pitch, yaw)
    acc_flu, _ = FrameConverter("flu").convert(tuple(f_frd), (0, 0, 0))
    rpy_deg = ned_frd_euler_to_zup_flu_rpy_deg(roll, pitch, yaw)
    R_wi = Rot.from_euler("xyz", rpy_deg, degrees=True).as_matrix()
    a_pred = R_wi.T @ np.array([0.0, 0.0, G])
    assert np.allclose(a_pred, acc_flu, atol=1e-9)


def test_accel_only_init_matches_pixhawk_attitude():
    """The MSCKF accel-only initialisation (no rpy) must agree with the converted AHRS roll/pitch."""
    roll, pitch = math.radians(12.0), math.radians(-7.0)
    acc, _ = FrameConverter("flu").convert(tuple(frd_specific_force_at_rest(roll, pitch, 0.3)), (0, 0, 0))
    r_init = math.degrees(math.atan2(acc[1], acc[2]))
    p_init = math.degrees(math.atan2(-acc[0], math.hypot(acc[1], acc[2])))
    rpy = ned_frd_euler_to_zup_flu_rpy_deg(roll, pitch, 0.3)
    assert abs(r_init - rpy[0]) < 1e-6 and abs(p_init - rpy[1]) < 1e-6


class FakePixhawk(threading.Thread):
    """Speaks the real FC_ISI imu_stream protocol v2 over a pty (still, tilted board)."""

    def __init__(self, fd, roll=0.10, pitch=-0.05, yaw=1.0):
        super().__init__(daemon=True)
        self.fd, self.rate, self.stop_flag = fd, 0, False
        self.att = (roll, pitch, yaw)
        self.f = frd_specific_force_at_rest(roll, pitch, yaw)

    def run(self):
        buf, seq, t_us = b"", 0, 5_000_000
        nxt = time.monotonic()
        while not self.stop_flag:
            r, _, _ = select.select([self.fd], [], [], 0.002)
            if r:
                try:
                    buf += os.read(self.fd, 256)
                except OSError:
                    return
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    parts = line.decode().split()
                    if len(parts) == 2 and parts[0] == "imu_stream":
                        self.rate = int(parts[1])
            if self.rate and time.monotonic() >= nxt:
                per = 1.0 / self.rate
                chunk = b""
                for _ in range(2):
                    t_us += int(per * 1e6)
                    chunk += P.encode_imu6(seq, 0x03, 10, t_us, tuple(self.f), (0.0, 0.0, 0.0), 35.0,
                                           att=self.att)
                    seq = (seq + 1) & 0xFFFF
                try:
                    os.write(self.fd, chunk)
                except OSError:
                    return
                nxt += 2 * per


@pytest.fixture
def pixhawk_stream():
    from vio_system.pixhawk_imu_stream import PixhawkImuStream
    master, slave = pty.openpty()
    dev = FakePixhawk(master)
    dev.start()
    stream = PixhawkImuStream(port=os.ttyname(slave), rate_hz=100)
    stream.start()
    yield stream, dev
    stream.stop()
    dev.stop_flag = True


def test_pixhawk_stream_is_a_drop_in_imustream(pixhawk_stream):
    stream, dev = pixhawk_stream
    deadline = time.time() + 5
    while time.time() < deadline and len(stream.samples) < 150:
        time.sleep(0.05)
    assert stream.is_connected and not stream.is_simulated
    s = stream.get_latest()
    assert s.tag == "Pixhawk"
    assert s.accel.shape == (3,) and s.gyro.shape == (3,)
    assert abs(np.linalg.norm(s.accel) - G) < 1e-4
    assert s.accel[2] > 9.0, "FLU: level-ish board -> +g on z like the Xsens path"
    exp = ned_frd_euler_to_zup_flu_rpy_deg(*dev.att)
    assert np.allclose(s.rpy_deg, exp, atol=1e-4)
    t1 = s.timestamp
    win = stream.get_between(t1 - 0.5, t1)
    assert 40 <= len(win) <= 60, "~100 Hz over 0.5 s, half-open interval (t0, t1]"
    ts = [x.timestamp for x in win]
    assert all(b > a for a, b in zip(ts, ts[1:]))
    assert abs(t1 - time.time()) < 0.5, "stamps are on the host time.time() base (like camera)"


def test_msckf_stays_still_with_pixhawk_imu(pixhawk_stream):
    """Feeds the real ISILAB MSCKF with the Pixhawk stream of a still, tilted board:
    attitude must initialise from the Pixhawk AHRS and position must not drift."""
    from vio_system.msckf import MSCKF
    stream, dev = pixhawk_stream
    time.sleep(2.5)
    samples = list(stream.samples)
    assert len(samples) > 150
    msckf = MSCKF(attitude_sigma_deg=(2.0, 2.0, 10.0))
    for s in samples:
        msckf.propagate_imu(s.accel, s.gyro, s.timestamp, rpy_deg=s.rpy_deg)
    pose = msckf.get_6dof_pose()
    exp = ned_frd_euler_to_zup_flu_rpy_deg(*dev.att)
    assert abs(pose["roll"] - exp[0]) < 0.5 and abs(pose["pitch"] - exp[1]) < 0.5
    assert abs(((pose["yaw"] - exp[2] + 180) % 360) - 180) < 0.5
    drift = math.sqrt(pose["x"] ** 2 + pose["y"] ** 2 + pose["z"] ** 2)
    speed = math.sqrt(pose["vx"] ** 2 + pose["vy"] ** 2 + pose["vz"] ** 2)
    assert speed < 0.05 and drift < 0.05, "gravity fully cancelled -> no drift (got %.3f m, %.3f m/s)" % (drift, speed)


def test_pclink_sends_pose_maps_and_image_to_pc():
    import cv2
    from vio_system.msckf import MSCKF
    from vio_system.pc_link import PcLink
    from vio_viewer import VioReceiver

    rx = VioReceiver("127.0.0.1", 0)
    rx.start()
    link = PcLink("127.0.0.1", rx.port, map_hz=100, feature_hz=100, image_hz=100)
    msckf = MSCKF()
    msckf.p_wi = np.array([1.0, 2.0, 0.5])
    msckf.R_wi = Rot.from_euler("z", 30, degrees=True).as_matrix()
    depth = np.full((480, 640), 2.0, dtype=np.float32)
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.circle(frame, (320, 240), 5, (0, 255, 0), -1)
    pts = {i: (100.0 + 20 * i, 200.0) for i in range(10)}
    cloud = np.random.default_rng(0).uniform(-3, 3, (500, 3)).astype(np.float32)
    for k in range(3):
        link.publish(10.0 + k * 0.033, msckf, pts, depth, frame, cloud, n_tracked=len(pts))
        time.sleep(0.02)
    deadline = time.time() + 3
    while time.time() < deadline and (rx.n_pose < 3 or rx.n_img < 1 or not rx.map_vox or not rx.window_pts):
        time.sleep(0.05)
    link.close()
    rx.stop()
    pose, traj, snapshot, feat_map, img = rx.snapshot()
    assert (round(pose.x, 6), round(pose.y, 6), round(pose.z, 6)) == (1.0, 2.0, 0.5)
    yaw = math.degrees(2 * math.atan2(pose.qz, pose.qw))
    assert abs(yaw - 30.0) < 1e-3
    assert pose.tracked == 10
    assert len(snapshot) == 500, "dense voxel map snapshot"
    assert 1 <= len(feat_map) <= 10, "feature points projected with metric depth"
    assert img is not None and img[1:3] == (640, 480)
