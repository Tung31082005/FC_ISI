"""XsensImu: reads an Xsens MTi-3 (MTi 1-series DK) plugged DIRECTLY into the Jetson over
USB (USB-A <-> micro-USB), no ESP32 in between.

    from xsens_imu import XsensImu
    imu = XsensImu(port="auto", rate_hz=100)
    imu.add_callback(lambda s: print(s.t, s.acc, s.gyr, s.rpy_deg))
    imu.start()

On the Jetson the DK enumerates as Xsens VID 0x2639 (ftdi_sio / xsens_mt kernel driver)
-> /dev/ttyUSB*; udev rule companion/jetson/udev/99-xsens-imu.rules gives /dev/xsens_imu.
DK switch: peripheral selection = UART full duplex (USB is used automatically when plugged).

Each callback gets XsensSample(t, t_dev, acc, gyr, rpy_deg, seq, status):
  t        host time.time() [s] from the 10 kHz SampleTimeFine device clock (jitter-free,
           strictly increasing; same clock as the camera stamps)
  acc      specific force [m/s^2], gyr [rad/s]   -- in the VIO body frame (see axis_invert)
  rpy_deg  Xsens Euler angles [deg] in the VIO convention, or None
Axis convention: identical to the old ESP32-C6 firmware (firmware/esp32c6/xsens_mti.cpp,
invert X and Z, roll' = -(roll -/+ 180), pitch' = -pitch, yaw unchanged), so the MSCKF
tuning / camera extrinsics made with the ESP32 path stay valid.
"""

import logging
import threading
import time
from collections import namedtuple

from . import xbus

try:
    from pixhawk_imu.time_sync import DeviceClockSync
except ImportError:  # pragma: no cover - when imported from another working dir
    import os
    import sys
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
    from pixhawk_imu.time_sync import DeviceClockSync

log = logging.getLogger("xsens_imu")

XSENS_VID = 0x2639
FTDI_GENERIC = {(0x0403, 0x6001), (0x0403, 0x6015)}
XsensSample = namedtuple("XsensSample", "t t_dev acc gyr rpy_deg seq status")

STATUS_CLIP_MASK = 0x0000FC00      # StatusWord bits 10-15: accelerometer / gyroscope clipping


def find_xsens_port():
    """Serial device of a USB-connected Xsens (VID 0x2639), then /dev/xsens_imu."""
    import os
    from serial.tools import list_ports
    ports = list(list_ports.comports())
    for p in ports:
        if p.vid == XSENS_VID:
            return p.device
    if os.path.exists("/dev/xsens_imu"):
        return "/dev/xsens_imu"
    for p in ports:
        desc = (p.description or "").lower()
        if "xsens" in desc or "motion tracker" in desc:
            return p.device
    return None


class AxisMap:
    """Replicates the ESP32-C6 firmware axis handling (default invert X and Z)."""

    def __init__(self, invert=(True, False, True)):
        self.inv = tuple(bool(v) for v in invert)
        self.sign = tuple(-1.0 if v else 1.0 for v in self.inv)

    def vec(self, v):
        return (v[0] * self.sign[0], v[1] * self.sign[1], v[2] * self.sign[2])

    def euler(self, e):
        r, p, y = e
        if self.inv[2]:
            r = -((r - 180.0) if r > 0.0 else (r + 180.0))
        if self.inv[0]:
            p = -p
        return (r, p, y)


class XsensImu:
    def __init__(self, port="auto", rate_hz=100, baudrate=115200, configure=True,
                 axis_invert=(True, False, True), clock=time.time, serial_factory=None):
        if configure and rate_hz not in xbus.VALID_RATES:
            raise ValueError("rate_hz must be one of %s" % (xbus.VALID_RATES,))
        self.port = port
        self.rate_hz = rate_hz
        self.baudrate = baudrate
        self.configure = configure
        self.axes = AxisMap(axis_invert)
        self.clock = clock
        self.sync = DeviceClockSync()
        self.parser = xbus.XbusParser()
        self._serial_factory = serial_factory
        self._callbacks = []
        self._thread = None
        self._stop = threading.Event()
        self.connected = False
        self.configured = False
        self.samples = 0
        self.lost = 0
        self.incomplete = 0
        self.clipping = 0
        self.device_errors = 0
        self._last_pc = None
        self._stf_last = None
        self._stf_wraps = 0

    # ------------------------------------------------------------------ public API
    def add_callback(self, fn):
        self._callbacks.append(fn)

    def start(self):
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="xsens_imu", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def stats(self):
        return {"connected": self.connected, "configured": self.configured, "samples": self.samples,
                "lost": self.lost, "incomplete": self.incomplete, "clipping": self.clipping,
                "checksum_errors": self.parser.checksum_errors, "device_errors": self.device_errors,
                "clock_resets": self.sync.resets}

    # ------------------------------------------------------------------ internals
    def _open(self):
        port = self.port
        if port in (None, "auto"):
            port = find_xsens_port()
            if port is None:
                return None
        if self._serial_factory is not None:
            return self._serial_factory(port)
        import serial
        return serial.Serial(port, self.baudrate, timeout=0.02, write_timeout=0.5)

    def _command(self, ser, mid, payload=b"", timeout=1.0):
        """Send a command, wait for its ack (MID+1). Data messages that arrive meanwhile are
        handled normally. Returns True on ack, False on Error message / timeout."""
        ser.write(xbus.build_message(mid, payload))
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not self._stop.is_set():
            data = ser.read(512)
            if not data:
                continue
            t_rx = self.clock()
            for msg in self.parser.feed(data):
                if msg.mid == mid + 1:
                    return True
                if msg.mid == xbus.MID_ERROR:
                    self.device_errors += 1
                    log.warning("Xsens error 0x%02x for MID 0x%02x", msg.payload[0] if msg.payload else 0, mid)
                    return False
                self._handle(msg, t_rx)
        return False

    def _setup(self, ser):
        if self.configure:
            ok = self._command(ser, xbus.MID_GOTO_CONFIG)
            if ok:
                ok = self._command(ser, xbus.MID_SET_OUTPUT_CONFIG, xbus.build_output_config(self.rate_hz))
            self.configured = ok
            if not ok:
                log.warning("Xsens: output configuration not acknowledged; using the stored configuration")
        self._command(ser, xbus.MID_GOTO_MEASUREMENT)
        self._last_pc = None
        self._stf_last = None

    def _device_time(self, stf):
        if self._stf_last is not None and stf < self._stf_last:
            if self._stf_last - stf > 0x80000000:
                self._stf_wraps += 1          # u32 10 kHz counter wraps every ~119 h
            else:
                self._stf_wraps = 0           # device reset: DeviceClockSync re-anchors
        self._stf_last = stf
        return (stf + self._stf_wraps * 2 ** 32) / xbus.SAMPLE_TIME_FINE_HZ

    def _handle(self, msg, t_rx):
        if msg.mid == xbus.MID_WAKEUP:
            return
        if msg.mid != xbus.MID_MTDATA2:
            return
        d = xbus.parse_mtdata2(msg.payload)
        if d.acc is None or d.gyr is None:
            self.incomplete += 1
            return
        if d.packet_counter is not None:
            if self._last_pc is not None:
                gap = (d.packet_counter - self._last_pc - 1) & 0xFFFF
                if gap < 0x8000:
                    self.lost += gap
            self._last_pc = d.packet_counter
        if d.sample_time_fine is not None:
            t_dev = self._device_time(d.sample_time_fine)
            t = self.sync.update(t_dev, t_rx)
        else:
            t_dev, t = None, t_rx
        if d.status is not None and (d.status & STATUS_CLIP_MASK):
            self.clipping += 1
        rpy = self.axes.euler(d.euler_deg) if d.euler_deg is not None else None
        s = XsensSample(t, t_dev, self.axes.vec(d.acc), self.axes.vec(d.gyr), rpy,
                        d.packet_counter, d.status)
        self.samples += 1
        for fn in self._callbacks:
            fn(s)

    def _run(self):
        while not self._stop.is_set():
            ser = None
            try:
                ser = self._open()
                if ser is None:
                    self.connected = False
                    time.sleep(0.5)
                    continue
                log.info("Xsens on %s @ %d baud", getattr(ser, "port", "?"), self.baudrate)
                self._setup(ser)
                self.connected = True
                last_rx = time.monotonic()
                while not self._stop.is_set():
                    data = ser.read(1024)
                    t_rx = self.clock()
                    now = time.monotonic()
                    if data:
                        n0 = self.samples
                        for msg in self.parser.feed(data):
                            self._handle(msg, t_rx)
                        if self.samples != n0:
                            last_rx = now
                    if now - last_rx > 2.0:
                        raise IOError("no MTData2 for 2 s")
            except Exception as e:  # noqa: BLE001 - reconnect on any I/O problem
                log.warning("Xsens link: %s (reconnecting)", e)
                self.connected = False
                time.sleep(0.5)
            finally:
                if ser is not None:
                    try:
                        ser.close()
                    except Exception:  # noqa: BLE001
                        pass
        self.connected = False
