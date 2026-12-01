"""
XsensUsbStream - Xsens MTi-3 plugged DIRECTLY into the Jetson (USB-A <-> micro-USB on the
MTi 1-series DK), replacing the ESP32-C6 bridge (firmware/esp32c6 + ImuStream).

Same public interface as vio_system.imu_stream.ImuStream / PixhawkImuStream:
    start(), stop(), get_latest(), get_between(t0, t1), is_connected, is_simulated,
    active_tag, dropped_bytes, samples, lock
and the same ImuSample(timestamp, accel, gyro, rpy_deg, tag="Xsens") objects, in exactly the
frame / Euler convention the ESP32 firmware produced (invert X and Z), so the MSCKF needs no
change. Improvements over the ESP32 path:
    * real 100 Hz samples (ESP32 resampled the latest value at 50 Hz -> duplicated/held data)
    * device timestamps (SampleTimeFine 10 kHz) mapped onto time.time() -> no USB/ASCII jitter
    * binary Xbus with checksum instead of ASCII regex; packet-loss counter
"""

import os
import sys
import threading
import time
from collections import deque
from typing import List, Optional

import numpy as np

from vio_system.imu_stream import ImuSample

try:
    from xsens_imu import XsensImu
except ImportError:
    # companion/jetson/vio/vio_system -> companion/jetson
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
    from xsens_imu import XsensImu

XSENS_TAG = "Xsens"


class XsensUsbStream:
    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, max_buffer_size: int = 2000,
                 source: str = "xsens_usb", rate_hz: int = 100, configure: bool = True,
                 use_attitude: bool = True, serial_factory=None):
        self.port = port
        self.baudrate = baudrate
        self.source = source
        self.rate_hz = rate_hz
        self.configure = configure
        self.use_attitude = use_attitude
        self.samples = deque(maxlen=max_buffer_size)
        self.lock = threading.Lock()
        self.is_running = False
        self.is_simulated = False
        self.active_tag: Optional[str] = None
        self._imu: Optional[XsensImu] = None
        self._serial_factory = serial_factory
        self._sim_thread: Optional[threading.Thread] = None
        self._first_logged = False

    @property
    def is_connected(self) -> bool:
        return self._imu is not None and self._imu.connected

    @property
    def dropped_bytes(self) -> int:
        return self._imu.parser.dropped_bytes if self._imu is not None else 0

    def start(self):
        self.is_running = True
        if self.port and str(self.port).lower() in ("none", "no_imu", "pure_vo"):
            print("[IMU_STREAM] Running in Pure Vision Mode (No IMU).")
            self._start_simulated()
            return
        port = self.port if self.port else "auto"
        self._imu = XsensImu(port=port, rate_hz=self.rate_hz, baudrate=self.baudrate,
                             configure=self.configure, clock=time.time,
                             serial_factory=self._serial_factory)
        self._imu.add_callback(self._on_sample)
        self._imu.start()
        print(f"[IMU_STREAM] Xsens MTi-3 truc tiep qua USB ({port}) @ {self.rate_hz} Hz, "
              f"{self.baudrate} baud, cau hinh output: {'co' if self.configure else 'giu nguyen trong MTi'}")

    def get_latest(self) -> Optional[ImuSample]:
        with self.lock:
            return self.samples[-1] if self.samples else None

    def get_between(self, t_start: float, t_end: float) -> List[ImuSample]:
        """Samples in the half-open interval (t_start, t_end] - same contract as ImuStream."""
        with self.lock:
            return [s for s in self.samples if t_start < s.timestamp <= t_end]

    def stop(self):
        self.is_running = False
        if self._imu is not None:
            self._imu.stop()
            st = self._imu.stats()
            print(f"[IMU_STREAM] Xsens stopped: samples={st['samples']} lost={st['lost']} "
                  f"checksum={st['checksum_errors']} clipping={st['clipping']}")
        if self._sim_thread is not None and self._sim_thread.is_alive():
            self._sim_thread.join(timeout=1.0)

    def stats(self) -> dict:
        return self._imu.stats() if self._imu is not None else {}

    def _on_sample(self, s):
        rpy = None
        if self.use_attitude and s.rpy_deg is not None:
            rpy = np.array(s.rpy_deg, dtype=np.float64)
        if not self._first_logged:
            self._first_logged = True
            r = rpy if rpy is not None else (float("nan"),) * 3
            print(f"[IMU_STREAM] >>> Nhan goi Xsens (USB): R={r[0]:+.1f}*, P={r[1]:+.1f}*, Y={r[2]:+.1f}*")
        sample = ImuSample(timestamp=s.t, accel=np.array(s.acc, dtype=np.float64),
                           gyro=np.array(s.gyr, dtype=np.float64), rpy_deg=rpy, tag=XSENS_TAG)
        with self.lock:
            self.samples.append(sample)
        if self.active_tag != XSENS_TAG:
            self.active_tag = XSENS_TAG
            print(f"[IMU_STREAM] Nguon IMU cho VIO: [{XSENS_TAG}] (USB truc tiep)")

    def _start_simulated(self):
        self.is_simulated = True

        def loop():
            while self.is_running:
                with self.lock:
                    self.samples.append(ImuSample(timestamp=time.time(), accel=np.array([0.0, 0.0, 9.80665]),
                                                  gyro=np.zeros(3), rpy_deg=np.zeros(3), tag="NO_IMU"))
                time.sleep(0.01)

        self._sim_thread = threading.Thread(target=loop, daemon=True)
        self._sim_thread.start()
