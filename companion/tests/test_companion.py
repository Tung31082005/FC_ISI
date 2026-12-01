"""Tests for the Pixhawk-IMU -> Jetson -> PC chain (no hardware, no ROS needed).

    cd companion && python3 -m unittest discover -s tests -v
"""

import math
import os
import random
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
REPO = os.path.abspath(os.path.join(ROOT, ".."))
sys.path.insert(0, os.path.join(ROOT, "jetson"))
sys.path.insert(0, os.path.join(ROOT, "pc"))

from pixhawk_imu import protocol as P  # noqa: E402
from pixhawk_imu.frames import FrameConverter  # noqa: E402
from pixhawk_imu.time_sync import DeviceClockSync  # noqa: E402
from pixhawk_imu.driver import PixhawkImu  # noqa: E402
from vio_link import protocol as VL  # noqa: E402
from vio_link.sender import VioLinkSender  # noqa: E402
from vio_link.ros2_bridge import _points_from_msg  # noqa: E402


def pkt(seq, t_us=1000, acc=(0.1, -0.2, -9.81), gyr=(0.01, -0.02, 0.03)):
    return P.encode_imu6(seq, 0x03, 5, t_us, acc, gyr, 36.5)


class TestProtocol(unittest.TestCase):
    def test_roundtrip_and_byte_by_byte(self):
        data = b"".join(pkt(i, 1000 + i * 5000) for i in range(50)) + P.encode_status(50, 0, 0, 200)
        p = P.StreamParser()
        out = []
        for b in data:                       # worst case: one byte per USB read
            out += p.feed(bytes([b]))
        imu = [o for o in out if isinstance(o, P.ImuPacket)]
        self.assertEqual(len(imu), 50)
        self.assertEqual(imu[7].seq, 7)
        self.assertEqual(imu[7].t_us, 1000 + 7 * 5000)
        self.assertAlmostEqual(imu[7].acc[2], -9.81, places=5)
        self.assertIsInstance(out[-1], P.StatusPacket)
        self.assertEqual(out[-1].rate_hz, 200)
        self.assertEqual(p.crc_errors, 0)

    def test_text_garbage_and_corruption_resync(self):
        good = [pkt(i) for i in range(10)]
        bad = bytearray(pkt(99))
        bad[20] ^= 0xFF                       # corrupted payload
        stream = (b"[IMU_STREAM] rate=200 Hz (binary)\r\n" + good[0] + b"\xA5\x5A\x01" +
                  good[1] + bytes(bad) + good[2] + bytes(random.Random(1).randrange(256)
                                                         for _ in range(500)) + b"".join(good[3:]))
        out = P.StreamParser().feed(stream)
        self.assertEqual([o.seq for o in out], list(range(10)))

    def test_c_firmware_encoder_matches_python_parser(self):
        """Compiles the REAL firmware/src/comms/imu_stream.c on the host."""
        cc = shutil.which("gcc") or shutil.which("cc")
        if cc is None:
            self.skipTest("no C compiler")
        src = os.path.join(REPO, "firmware", "src", "comms")
        tmp = tempfile.mkdtemp()
        main_c = os.path.join(tmp, "main.c")
        with open(main_c, "w") as f:
            f.write(r'''
#include <stdio.h>
#include "imu_stream.h"
int main(void) {
  uint8_t b[64]; imu_stream_sample_t s = {0};
  for (int i = 0; i < 3; i++) {
    s.t_us = 123456789012ULL + (uint64_t)i * 5000U; s.n_avg = 5; s.flags = 0x03;
    s.acc[0] = 0.5f; s.acc[1] = -0.25f; s.acc[2] = -9.80665f;
    s.gyr[0] = 0.001f * i; s.gyr[1] = -0.002f; s.gyr[2] = 0.003f; s.temp_c = 41.25f;
    s.att[0] = 0.1f; s.att[1] = -0.2f; s.att[2] = 3.0f; s.flags = (i == 1) ? 0x0B : 0x03;
    uint32_t n = imu_stream_encode_imu6(b, (uint16_t)(65534 + i), &s); fwrite(b, 1, n, stdout);
  }
  imu_stream_stats_t st = {1000, 2, 3, 200};
  uint32_t n = imu_stream_encode_status(b, &st); fwrite(b, 1, n, stdout);
  return 0;
}''')
        exe = os.path.join(tmp, "enc")
        subprocess.check_call([cc, "-std=c99", "-DIMU_STREAM_HOST_TEST", "-I" + src, main_c,
                               os.path.join(src, "imu_stream.c"), "-o", exe])
        raw = subprocess.check_output([exe])
        out = P.StreamParser().feed(raw)
        self.assertEqual(len(out), 4)
        self.assertEqual([o.seq for o in out[:3]], [65534, 65535, 0])     # u16 wrap
        self.assertEqual(out[0].t_us, 123456789012)
        self.assertAlmostEqual(out[0].acc[2], -9.80665, places=5)
        self.assertAlmostEqual(out[2].gyr[0], 0.002, places=6)
        self.assertAlmostEqual(out[0].temp_c, 41.25, places=4)
        self.assertIsNone(out[0].att, "bit3 clear -> attitude not valid")
        self.assertAlmostEqual(out[1].att[2], 3.0, places=5)
        self.assertEqual(out[3], P.StatusPacket(1000, 2, 3, 200, 2))   # protocol v2
        shutil.rmtree(tmp)


class TestFirmwareRuntime(unittest.TestCase):
    def test_real_imu_stream_runtime_on_host(self):
        """Runs firmware imu_stream.c (producer, ring, USB thread, keep-alive) with ChibiOS stubs."""
        cc = shutil.which("gcc") or shutil.which("cc")
        if cc is None:
            self.skipTest("no C compiler")
        src = os.path.join(REPO, "firmware", "src", "comms")
        stub = os.path.join(HERE, "fw_stub")
        tmp = tempfile.mkdtemp()
        exe = os.path.join(tmp, "rt")
        subprocess.check_call([cc, "-std=gnu99", "-I" + stub, "-I" + src,
                               os.path.join(stub, "test_imu_stream_runtime.c"),
                               os.path.join(src, "imu_stream.c"), "-o", exe])
        res = subprocess.run([exe], stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        self.assertEqual(res.returncode, 0, res.stderr.decode() + res.stdout[-200:].decode("latin1"))
        out = [o for o in P.StreamParser().feed(res.stdout) if isinstance(o, P.ImuPacket)]
        self.assertEqual(len(out), 4, "20 samples @1 kHz averaged by 5 -> 4 packets at 200 Hz")
        self.assertEqual([o.seq for o in out], [0, 1, 2, 3])
        self.assertEqual([o.n_avg for o in out], [5] * 4)
        self.assertEqual([round(o.acc[0], 4) for o in out], [2.0, 7.0, 12.0, 17.0])  # box-car mean
        t0 = 0xFFFFFFFF - 2500
        self.assertEqual([o.t_us for o in out], [t0 + 2000 + 5000 * k for k in range(4)],
                         "centre-of-window stamps, monotonic across the 32-bit wrap")
        self.assertEqual(out[0].flags & 0x03, 0x03)
        self.assertEqual(out[0].flags & 0x08, 0x08, "attitude valid")
        # attitude = middle sample (#3 of 5) of each window: yaw = 0.01 * sample index
        self.assertEqual([round(o.att[2], 4) for o in out], [0.02, 0.07, 0.12, 0.17])
        shutil.rmtree(tmp)


class TestFrames(unittest.TestCase):
    def test_frd_to_flu_like_xsens(self):
        acc, gyr = FrameConverter("flu").convert((0.0, 0.0, -9.81), (0.1, 0.2, 0.3))
        self.assertEqual(acc, (0.0, -0.0, 9.81))          # level -> +g on z (Xsens/ROS)
        self.assertEqual(gyr, (0.1, -0.2, -0.3))
        # nose-down pitch in FRD gives -x specific force... sign preserved on x
        acc2, _ = FrameConverter("flu").convert((1.0, 2.0, 3.0), (0, 0, 0))
        self.assertEqual(acc2, (1.0, -2.0, -3.0))

    def test_mount_rotation(self):
        acc, _ = FrameConverter("flu", (0, 0, 90)).convert((1.0, 0.0, 0.0), (0, 0, 0))
        self.assertAlmostEqual(acc[0], 0.0, places=6)
        self.assertAlmostEqual(acc[1], 1.0, places=6)


class TestTimeSync(unittest.TestCase):
    def test_lower_envelope_rejects_usb_jitter_and_tracks_drift(self):
        rng = random.Random(3)
        sync = DeviceClockSync()
        true_off, drift = 1000.0, 30e-6             # host = dev*(1+drift) + off
        errs = []
        t_dev = 5.0
        for k in range(200 * 60):                    # 60 s at 200 Hz
            t_dev += 0.005
            true_host = t_dev * (1 + drift) + true_off
            lat = 0.0004 + rng.expovariate(1 / 0.002) + (0.03 if k % 997 == 0 else 0)  # spikes
            est = sync.update(t_dev, true_host + lat)
            if k > 400:
                errs.append(est - true_host)
        self.assertLess(max(errs) - min(errs), 0.0015, "stamp jitter must be << USB jitter")
        self.assertLess(abs(sum(errs) / len(errs)), 0.002, "bias ~ minimum USB latency")

    def test_reset_on_device_reboot(self):
        s = DeviceClockSync()
        s.update(100.0, 1100.0)
        s.update(100.01, 1100.01)
        est = s.update(0.5, 1101.0)                  # Pixhawk rebooted: device time restarts
        self.assertAlmostEqual(est, 1101.0, places=6)
        self.assertEqual(s.resets, 1)


class FakePixhawk(threading.Thread):
    """Talks the real protocol over a pty: answers `imu_stream <hz>` like the firmware."""

    def __init__(self, fd):
        super().__init__(daemon=True)
        self.fd = fd
        self.rate = 0
        self.commands = []
        self.stop_flag = False

    def run(self):
        import select
        buf = b""
        seq = 0
        t_us = 10_000_000
        next_tx = time.monotonic()
        while not self.stop_flag:
            r, _, _ = select.select([self.fd], [], [], 0.002)
            if r:
                try:
                    buf += os.read(self.fd, 256)
                except OSError:
                    return
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    line = line.strip().decode()
                    self.commands.append(line)
                    if line.startswith("imu_stream"):
                        hz = int(line.split()[1])
                        if hz != self.rate:
                            os.write(self.fd, ("[IMU_STREAM] rate=%d Hz\r\n" % hz).encode())
                        self.rate = hz
            if self.rate and time.monotonic() >= next_tx:
                period = 1.0 / self.rate
                chunk = b""
                for _ in range(4):                   # firmware sends small batches
                    t_us += int(period * 1e6)
                    chunk += pkt(seq & 0xFFFF, t_us)
                    seq += 1
                    if seq == 50:
                        seq += 3                     # simulate 3 lost samples
                os.write(self.fd, chunk)
                next_tx += 4 * period


class TestDriverEndToEnd(unittest.TestCase):
    def test_driver_over_pty(self):
        try:
            import pty  # noqa: F401
            import serial  # noqa: F401
        except ImportError:
            self.skipTest("pty/pyserial unavailable")
        import pty
        import serial
        master, slave = pty.openpty()
        dev = FakePixhawk(master)
        dev.start()
        got = []
        imu = PixhawkImu(port=os.ttyname(slave), rate_hz=200,
                         serial_factory=lambda p: serial.Serial(p, 115200, timeout=0.02))
        imu.add_callback(got.append)
        imu.start()
        time.sleep(2.5)
        imu.stop()
        time.sleep(0.2)
        dev.stop_flag = True
        self.assertGreater(len(got), 300, "expected ~200 Hz for ~2.4 s")
        s = got[-1]
        self.assertAlmostEqual(s.acc[2], 9.81, places=4)          # FLU like Xsens
        self.assertAlmostEqual(s.gyr[1], 0.02, places=6)
        self.assertEqual(imu.lost, 3)
        ts = [g.t for g in got]
        self.assertTrue(all(b > a for a, b in zip(ts, ts[1:])), "stamps strictly increasing")
        self.assertIn("imu_stream 200", dev.commands)
        self.assertGreaterEqual(dev.commands.count("imu_stream 200"), 2, "keep-alive repeated")
        self.assertEqual(dev.commands[-1], "imu_stream 0", "port handed back to GCS on stop")


class FakeField:
    def __init__(self, name, offset):
        self.name, self.offset = name, offset


class TestVioLink(unittest.TestCase):
    def test_pose_roundtrip(self):
        d = VL.encode_pose(7, 123, (1.0, 2.0, 3.0), (0.7, 0.1, 0.2, 0.3), (0.5, 0.0, -0.5), 88)
        self.assertLessEqual(len(d), VL.MAX_DATAGRAM)
        m = VL.decode(d)
        self.assertEqual((m.x, m.y, m.z, m.tracked, m.t_ns), (1.0, 2.0, 3.0, 88, 123))

    def test_map_and_image_chunking_with_loss(self):
        pts = [(i * 0.1, -i * 0.1, 1.0) for i in range(300)]
        dg = VL.encode_map(0, 5, 42, pts, VL.MAP_APPEND)
        self.assertEqual(len(dg), 3)
        self.assertTrue(all(len(x) <= VL.MAX_DATAGRAM for x in dg))
        re = VL.Reassembler()
        res = [re.add(VL.decode(x)) for x in reversed(dg)]        # out of order
        done = [r for r in res if r]
        self.assertEqual(len(done), 1)
        self.assertEqual(done[0][0], "map")
        self.assertEqual(len(done[0][4]), 300)
        self.assertAlmostEqual(done[0][4][299][0], 29.9, places=4)
        jpeg = bytes(range(256)) * 20
        ig = VL.encode_image(0, 9, 7, jpeg, 640, 480)
        re2 = VL.Reassembler()
        self.assertIsNone(re2.add(VL.decode(ig[0])))              # partial -> nothing
        for x in ig[1:]:
            r = re2.add(VL.decode(x))
        self.assertEqual(r[5], jpeg)
        self.assertIsNone(VL.decode(b"garbage"))

    def test_sender_to_viewer_over_udp(self):
        from vio_viewer import VioReceiver
        tmp = tempfile.mkdtemp()
        csv = os.path.join(tmp, "poses.csv")
        rx = VioReceiver("127.0.0.1", 0, voxel=0.05, csv_path=csv)
        rx.start()
        tx = VioLinkSender("127.0.0.1", rx.port, map_max_hz=0, image_max_hz=0)
        for k in range(100):
            tx.send_pose(k * 10_000_000, (k * 0.01, 0.0, 1.0), (1, 0, 0, 0))
        tx.send_map(1, [(0, 0, 0), (1, 1, 1)], VL.MAP_REPLACE)
        tx.send_map(2, [(0.001, 0.001, 0.001), (0.0, 0.0, 0.0), (5, 5, 5)] * 200, VL.MAP_APPEND)
        tx.send_image_jpeg(3, b"\xff\xd8" + b"x" * 5000 + b"\xff\xd9", 320, 240)
        deadline = time.time() + 3
        while time.time() < deadline and (rx.n_pose < 100 or rx.n_map < 2 or rx.n_img < 1):
            time.sleep(0.05)
        rx.stop()
        pose, traj, win, mp, img = rx.snapshot()
        self.assertEqual(rx.n_pose, 100)
        self.assertAlmostEqual(pose.x, 0.99, places=6)
        self.assertEqual(len(win), 2)
        self.assertEqual(len(mp), 2, "voxel dedup: (0,0,0)~(0.001,..) merge, + (5,5,5)")
        self.assertEqual(img[1:3], (320, 240))
        with open(csv) as f:
            self.assertEqual(len(f.read().strip().splitlines()), 101)
        shutil.rmtree(tmp)

    def test_pointcloud_msg_conversion(self):
        pc1 = types.SimpleNamespace(points=[types.SimpleNamespace(x=1.0, y=2.0, z=3.0)])
        self.assertEqual(_points_from_msg(pc1), [(1.0, 2.0, 3.0)])
        data = b"".join(struct.pack("<fffI", i, -i, 2 * i, 0) for i in range(4))
        data += struct.pack("<fffI", float("nan"), 0, 0, 0)
        pc2 = types.SimpleNamespace(fields=[FakeField("x", 0), FakeField("y", 4), FakeField("z", 8)],
                                    is_bigendian=False, point_step=16, width=5, height=1, data=data)
        pts = _points_from_msg(pc2)
        self.assertEqual(len(pts), 4)                               # NaN dropped
        self.assertEqual(pts[3], (3.0, -3.0, 6.0))


if __name__ == "__main__":
    unittest.main()


class ViewerDrawTest(unittest.TestCase):
    def test_build_figure_fast_path(self):
        import io as _io
        import matplotlib
        matplotlib.use("Agg")
        import vio_viewer as V
        from PIL import Image
        b = _io.BytesIO()
        Image.new("RGB", (64, 48), (200, 50, 50)).save(b, "JPEG")
        pose = types.SimpleNamespace(x=1.0, y=2.0, z=0.5, qw=1.0, qx=0.0, qy=0.0, qz=0.0)
        rx = types.SimpleNamespace(port=1, last_rx=time.time(), n_pose=1, n_map=1, n_img=1, n_bad=0,
                                   snapshot=lambda: (pose, [(0, 0, 0)] * 9000, [(1, 1, 1)] * 20000,
                                                     [(2, 2, 2)] * 3000, (1, 64, 48, b.getvalue())))
        old = V.yaw_deg
        V.yaw_deg = lambda p: 0.0
        try:
            fig, draw = V.build_figure(rx, animated=True)
            dyn = draw(update_3d=True)
            fig.canvas.draw()
            self.assertEqual(len(dyn), 2)                       # image + text are blitted
            self.assertLessEqual(len(fig.axes[0].collections[1]._offsets3d[0]), 3000)
            self.assertLessEqual(len(fig.axes[0].collections[0]._offsets3d[0]), 4000)
            draw(update_3d=False)
        finally:
            V.yaw_deg = old
