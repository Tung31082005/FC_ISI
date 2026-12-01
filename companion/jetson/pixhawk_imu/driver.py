"""PixhawkImu: reads the 6-axis IMU stream from a Pixhawk 2.4.8 over its micro-USB port.

Drop-in source for code that used Xsens 6-axis data:

    from pixhawk_imu import PixhawkImu
    imu = PixhawkImu(port="auto", rate_hz=200)          # FLU like Xsens by default
    imu.add_callback(lambda s: vio.feed_imu(s.t, s.acc, s.gyr))
    imu.start()

Each callback receives an XsensLikeSample(t, t_dev, acc, gyr, temp_c, seq, flags):
  t      host-clock time [s] (time.time() base by default, see `clock`), jitter-free
  acc    specific force [m/s^2], FLU (level -> z = +9.81, same as Xsens)
  gyr    angular rate [rad/s], FLU
"""

import logging
import math
import threading
import time

from .frames import FrameConverter, XsensLikeSample, ned_frd_euler_to_zup_flu_rpy_deg
from .protocol import ImuPacket, StatusPacket, StreamParser
from .time_sync import DeviceClockSync

log = logging.getLogger("pixhawk_imu")

PIXHAWK_APP_USB_IDS = {(0x0483, 0x5740)}     # FC_ISI ChibiOS firmware (usbcfg.c)
PIXHAWK_BOOTLOADER_USB_IDS = {(0x26AC, 0x0011), (0x26AC, 0x0010)}
VALID_RATES = (100, 200, 250, 500, 1000)
KEEPALIVE_S = 1.0                             # firmware stops after 5 s without it


def find_pixhawk_port():
    """Returns the serial device of the running FC_ISI firmware (not the bootloader)."""
    from serial.tools import list_ports
    for p in list_ports.comports():
        if (p.vid, p.pid) in PIXHAWK_APP_USB_IDS:
            return p.device
    return None


class PixhawkImu:
    def __init__(self, port="auto", rate_hz=200, frame="flu", mount_rpy_deg=(0.0, 0.0, 0.0),
                 clock=time.time, serial_factory=None):
        if rate_hz not in VALID_RATES:
            raise ValueError("rate_hz must be one of %s" % (VALID_RATES,))
        self.port = port
        self.rate_hz = rate_hz
        self.clock = clock
        self.conv = FrameConverter(frame, mount_rpy_deg)
        self.sync = DeviceClockSync()
        self.parser = StreamParser()
        self._serial_factory = serial_factory
        self._callbacks = []
        self._status_callbacks = []
        self._thread = None
        self._stop = threading.Event()
        self.connected = False
        self.last_status = None
        self.samples = 0
        self.lost = 0
        self._last_seq = None

    # ------------------------------------------------------------------ public API
    def add_callback(self, fn):
        self._callbacks.append(fn)

    def add_status_callback(self, fn):
        self._status_callbacks.append(fn)

    def start(self):
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="pixhawk_imu", daemon=True)
        self._thread.start()

    def stop(self):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)

    def stats(self):
        return {
            "connected": self.connected,
            "samples": self.samples,
            "lost": self.lost,
            "crc_errors": self.parser.crc_errors,
            "clock_resets": self.sync.resets,
            "fw_status": self.last_status._asdict() if self.last_status else None,
        }

    # ------------------------------------------------------------------ internals
    def _open(self):
        port = self.port
        if port == "auto":
            port = find_pixhawk_port()
            if port is None:
                return None
        if self._serial_factory is not None:
            return self._serial_factory(port)
        import serial
        # USB CDC ignores the baud rate; short timeout keeps the loop responsive
        return serial.Serial(port, 115200, timeout=0.02, write_timeout=0.2)

    def _send(self, ser, text):
        try:
            ser.write(text.encode("ascii"))
        except Exception as e:  # noqa: BLE001 - any write error means reconnect
            raise IOError("write failed: %s" % e)

    def _handle(self, pkt, t_rx):
        if isinstance(pkt, StatusPacket):
            self.last_status = pkt
            for fn in self._status_callbacks:
                fn(pkt)
            return
        if self._last_seq is not None:
            gap = (pkt.seq - self._last_seq - 1) & 0xFFFF
            if gap < 0x8000:
                self.lost += gap
        self._last_seq = pkt.seq
        t_dev = pkt.t_us * 1e-6
        t = self.sync.update(t_dev, t_rx)
        acc, gyr = self.conv.convert(pkt.acc, pkt.gyr)
        rpy = None
        if pkt.att is not None and self.conv.target == "flu":
            rpy = ned_frd_euler_to_zup_flu_rpy_deg(*pkt.att)
        elif pkt.att is not None:
            rpy = tuple(math.degrees(a) for a in pkt.att)
        s = XsensLikeSample(t, t_dev, acc, gyr, pkt.temp_c, pkt.seq, pkt.flags, rpy)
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
                    time.sleep(0.5)          # not plugged in / still in bootloader
                    continue
                log.info("Pixhawk IMU on %s, requesting %d Hz", getattr(ser, "port", "?"), self.rate_hz)
                cmd = "imu_stream %d\r\n" % self.rate_hz
                self._send(ser, cmd)
                last_keep = time.monotonic()
                last_rx = time.monotonic()
                self.connected = True
                self._last_seq = None
                while not self._stop.is_set():
                    data = ser.read(4096)
                    t_rx = self.clock()
                    now = time.monotonic()
                    if data:
                        for pkt in self.parser.feed(data):
                            if isinstance(pkt, ImuPacket):
                                last_rx = now
                            self._handle(pkt, t_rx)
                    if now - last_keep >= KEEPALIVE_S:
                        self._send(ser, cmd)
                        last_keep = now
                    if now - last_rx > 3.0:
                        raise IOError("no IMU packets for 3 s")
            except Exception as e:  # noqa: BLE001 - reconnect on any I/O problem
                log.warning("Pixhawk IMU link: %s (reconnecting)", e)
                self.connected = False
                time.sleep(0.5)
            finally:
                if ser is not None:
                    try:
                        if self._stop.is_set():
                            ser.write(b"imu_stream 0\r\n")   # hand the port back to the GCS
                        ser.close()
                    except Exception:  # noqa: BLE001
                        pass
        self.connected = False
