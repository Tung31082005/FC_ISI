"""
PixhawkImuStream - drop-in replacement for `ImuStream` (ESP32-C6 + Xsens MTi-3) using the
Pixhawk 2.4.8 IMU over its micro-USB port (FC_ISI firmware `imu_stream`, protocol v2).

Same public interface as vio_system.imu_stream.ImuStream, so main_vio / MSCKF are unchanged:
    start(), stop(), get_latest(), get_between(t0, t1), is_connected, is_simulated,
    active_tag, dropped_bytes, samples, lock
and the same ImuSample(timestamp, accel, gyro, rpy_deg, tag) objects:

    timestamp  Jetson time.time() [s]  (Pixhawk hardware clock mapped onto the host clock,
               jitter-free, strictly increasing - same base as camera.last_timestamp)
    accel      specific force [m/s^2], FLU body (x forward, y left, z up), level -> +9.81 z
               (the MSCKF uses gravity = (0, 0, -9.81) and a_hat = R_wi^T * (-g))
    gyro       [rad/s] FLU
    rpy_deg    Pixhawk Mahony AHRS attitude, converted to the convention the MSCKF expects
               from the Xsens Euler output: R_wi = R.from_euler('xyz', rpy_deg, degrees=True)
               (FLU body in a z-up world). None until the Pixhawk AHRS has converged.
    tag        "Pixhawk"

Differences vs. the Xsens path:
    * 100 Hz by default (Xsens path was 50 Hz), selectable 100/200/250/500/1000 Hz.
    * Yaw comes from the Pixhawk magnetometer (calibrate the compass!). main_vio passes a
      larger yaw sigma to the MSCKF attitude update for this source.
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
    from pixhawk_imu import PixhawkImu
except ImportError:
    # companion/jetson/vio/vio_system -> companion/jetson
    sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
    from pixhawk_imu import PixhawkImu

PIXHAWK_TAG = "Pixhawk"


class PixhawkImuStream:
    def __init__(self, port: Optional[str] = None, baudrate: int = 115200, max_buffer_size: int = 2000,
                 source: str = "pixhawk", rate_hz: int = 100, use_attitude: bool = True):
        self.port = port
        self.baudrate = baudrate            # ignored (USB CDC), kept for interface compatibility
        self.source = source
        self.rate_hz = rate_hz
        self.use_attitude = use_attitude
        self.samples = deque(maxlen=max_buffer_size)
        self.lock = threading.Lock()
        self.is_running = False
        self.is_simulated = False
        self.dropped_bytes = 0
        self.active_tag: Optional[str] = None
        self._imu: Optional[PixhawkImu] = None
        self._sim_thread: Optional[threading.Thread] = None
        self._first_att_logged = False

    # ------------------------------------------------------------------ interface
    @property
    def is_connected(self) -> bool:
        return self._imu is not None and self._imu.connected

    def start(self):
        self.is_running = True
        if self.port and str(self.port).lower() in ("none", "no_imu", "pure_vo"):
            print("[IMU_STREAM] Running in Pure Vision Mode (No IMU).")
            self._start_simulated()
            return
        port = self.port if self.port else "auto"
        self._imu = PixhawkImu(port=port, rate_hz=self.rate_hz, frame="flu", clock=time.time)
        self._imu.add_callback(self._on_sample)
        self._imu.start()
        print(f"[IMU_STREAM] Pixhawk 2.4.8 IMU over USB ({port}) @ {self.rate_hz} Hz, FLU, "
              f"attitude update: {'Mahony AHRS' if self.use_attitude else 'off'}")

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
            self._imu.stop()          # also sends `imu_stream 0` -> USB back to the GCS
        if self._sim_thread is not None and self._sim_thread.is_alive():
            self._sim_thread.join(timeout=1.0)
        if self._imu is not None:
            st = self._imu.stats()
            print(f"[IMU_STREAM] Pixhawk IMU stopped: samples={st['samples']} lost={st['lost']} "
                  f"crc={st['crc_errors']}")

    def stats(self) -> dict:
        return self._imu.stats() if self._imu is not None else {}

    # ------------------------------------------------------------------ internals
    def _on_sample(self, s):
        rpy = None
        if self.use_attitude and s.rpy_deg is not None:
            rpy = np.array(s.rpy_deg, dtype=np.float64)
            if not self._first_att_logged:
                self._first_att_logged = True
                print(f"[IMU_STREAM] >>> Pixhawk AHRS: R={rpy[0]:+.1f}*, P={rpy[1]:+.1f}*, Y={rpy[2]:+.1f}*")
        sample = ImuSample(
            timestamp=s.t,
            accel=np.array(s.acc, dtype=np.float64),
            gyro=np.array(s.gyr, dtype=np.float64),
            rpy_deg=rpy,
            tag=PIXHAWK_TAG,
        )
        with self.lock:
            self.samples.append(sample)
        if self.active_tag != PIXHAWK_TAG:
            self.active_tag = PIXHAWK_TAG
            print(f"[IMU_STREAM] Nguon IMU cho VIO: [{PIXHAWK_TAG}]")

    def _start_simulated(self):
        self.is_simulated = True

        def loop():
            while self.is_running:
                with self.lock:
                    self.samples.append(ImuSample(
                        timestamp=time.time(),
                        accel=np.array([0.0, 0.0, 9.80665]),
                        gyro=np.zeros(3),
                        rpy_deg=np.zeros(3),
                        tag="NO_IMU"))
                time.sleep(0.01)

        self._sim_thread = threading.Thread(target=loop, daemon=True)
        self._sim_thread.start()
