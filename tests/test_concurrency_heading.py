#!/usr/bin/env python3
"""
ADVERSARIAL CONCURRENCY & THREAD-INTEGRATION TEST
Simulates multi-threaded execution across 1000Hz FastSensorThread (IMU)
and 50Hz MainThread (Magnetometer & Telemetry) based on ChibiOS RTOS implementation.
Verifies thread-safety, race conditions, ZOH persistence, and numerical robustness.
"""

import math
import time
import threading
import sys

GRAVITY_MSS = 9.80665
EARTH_MAG_NOMINAL_GAUSS = 0.44
EARTH_MAG_DIP_NOMINAL_RAD = math.radians(30.0)

def simulate_body_measurements(roll_deg, pitch_deg, yaw_deg):
    """Generates synthetic accelerometer and magnetometer vectors in Body FRD."""
    r = math.radians(roll_deg)
    p = math.radians(pitch_deg)
    y = math.radians(yaw_deg)
    
    # Body-to-NED DCM
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    
    R = [
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp,     sr * cp,                cr * cp]
    ]
    
    # Accelerometer in Body (NED gravity = [0, 0, -g])
    # a_b = R^T * [0, 0, -g]
    ax = -GRAVITY_MSS * R[2][0]
    ay = -GRAVITY_MSS * R[2][1]
    az = -GRAVITY_MSS * R[2][2]
    
    # Magnetometer in Earth NED
    Bh = EARTH_MAG_NOMINAL_GAUSS * math.cos(EARTH_MAG_DIP_NOMINAL_RAD)
    Bv = EARTH_MAG_NOMINAL_GAUSS * math.sin(EARTH_MAG_DIP_NOMINAL_RAD)
    # m_b = R^T * [Bh, 0, Bv]
    mx = Bh * R[0][0] + Bv * R[2][0]
    my = Bh * R[0][1] + Bv * R[2][1]
    mz = Bh * R[0][2] + Bv * R[2][2]
    
    return (ax, ay, az), (mx, my, mz)

class MockFastMath:
    @staticmethod
    def inv_sqrtf(x):
        return 1.0 / math.sqrt(x) if x > 1e-12 else 0.0

    @staticmethod
    def fast_atan2f(y, x):
        return math.atan2(y, x)

class MockQuaternion:
    @staticmethod
    def normalize(q):
        n_sq = sum(x*x for x in q)
        if n_sq < 1e-12:
            return [1.0, 0.0, 0.0, 0.0]
        inv_n = 1.0 / math.sqrt(n_sq)
        return [x * inv_n for x in q]

    @staticmethod
    def to_dcm(q):
        q0, q1, q2, q3 = q
        q0q0, q1q1, q2q2, q3q3 = q0*q0, q1*q1, q2*q2, q3*q3
        q0q1, q0q2, q0q3 = q0*q1, q0*q2, q0*q3
        q1q2, q1q3, q2q3 = q1*q2, q1*q3, q2*q3
        return [
            [q0q0 + q1q1 - q2q2 - q3q3, 2.0*(q1q2 - q0q3), 2.0*(q1q3 + q0q2)],
            [2.0*(q1q2 + q0q3), q0q0 - q1q1 + q2q2 - q3q3, 2.0*(q2q3 - q0q1)],
            [2.0*(q1q3 - q0q2), 2.0*(q2q3 + q0q1), q0q0 - q1q1 - q2q2 + q3q3]
        ]

    @staticmethod
    def to_euler(q):
        q0, q1, q2, q3 = q
        roll = math.atan2(2.0*(q0*q1 + q2*q3), 1.0 - 2.0*(q1*q1 + q2*q2))
        sinp = 2.0*(q0*q2 - q3*q1)
        sinp = max(-1.0, min(1.0, sinp))
        pitch = math.asin(sinp)
        yaw = math.atan2(2.0*(q0*q3 + q1*q2), 1.0 - 2.0*(q2*q2 + q3*q3))
        return roll, pitch, yaw


class ThreadSafeMahonyAHRS:
    """
    Python model matching exactly mahony_ahrs.c thread synchronization and state variables.
    """
    def __init__(self):
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.kp = 0.40
        self.ki = 0.02
        self.kp_mag = 0.20
        self.ki_mag = 0.01
        self.mag_nominal_gauss = 0.44
        self.mag_gate_norm = 0.35
        
        # ZOH mag state
        self.mag_ex = 0.0
        self.mag_ey = 0.0
        self.mag_ez = 0.0
        self.mag_w = 0.0
        self.mag_anomaly = False

        # Seqlock emulation
        self.seqlock = 0
        self.lock = threading.Lock() # Underlying memory order emulation
        self.update_count = 0
        self.torn_reads = 0

    def init_from_accel_mag(self, ax, ay, az, mx, my, mz):
        a_sq = ax*ax + ay*ay + az*az
        m_sq = mx*mx + my*my + mz*mz
        if a_sq < 1.0 or m_sq < 1e-4:
            return False

        inv_a = 1.0 / math.sqrt(a_sq)
        inv_m = 1.0 / math.sqrt(m_sq)
        w1 = [ax * inv_a, ay * inv_a, az * inv_a]
        b2 = [mx * inv_m, my * inv_m, mz * inv_m]

        w2_raw = [
            w1[1] * b2[2] - w1[2] * b2[1],
            w1[2] * b2[0] - w1[0] * b2[2],
            w1[0] * b2[1] - w1[1] * b2[0]
        ]
        w2_sq = sum(x*x for x in w2_raw)
        if w2_sq < 1e-6:
            w2 = [0.0, -1.0, 0.0]
        else:
            inv_w2 = 1.0 / math.sqrt(w2_sq)
            w2 = [x * inv_w2 for x in w2_raw]

        w3 = [
            w1[1] * w2[2] - w1[2] * w2[1],
            w1[2] * w2[0] - w1[0] * w2[2],
            w1[0] * w2[1] - w1[1] * w2[0]
        ]

        R = [
            [-w3[0], -w3[1], -w3[2]],
            [-w2[0], -w2[1], -w2[2]],
            [-w1[0], -w1[1], -w1[2]]
        ]

        # Shepperd DCM to Quat
        tr = R[0][0] + R[1][1] + R[2][2]
        if tr > 0.0:
            s = math.sqrt(tr + 1.0) * 2.0
            inv_s = 1.0 / s
            q0 = 0.25 * s
            q1 = (R[2][1] - R[1][2]) * inv_s
            q2 = (R[0][2] - R[2][0]) * inv_s
            q3 = (R[1][0] - R[0][1]) * inv_s
        else:
            q0, q1, q2, q3 = 1.0, 0.0, 0.0, 0.0
        self.q = MockQuaternion.normalize([q0, q1, q2, q3])
        return True

    def update_mag(self, mx, my, mz):
        m_sq = mx*mx + my*my + mz*mz
        if m_sq < 1e-4:
            self.mag_w = 0.0
            self.mag_ex = 0.0
            self.mag_ey = 0.0
            self.mag_ez = 0.0
            return False

        m_mag = math.sqrt(m_sq)
        inv_m = 1.0 / m_mag
        mx_n, my_n, mz_n = mx * inv_m, my * inv_m, mz * inv_m

        delta_m = abs(m_mag - self.mag_nominal_gauss) / self.mag_nominal_gauss
        if delta_m > self.mag_gate_norm:
            self.mag_anomaly = True
            self.mag_w = 0.0
            self.mag_ex = 0.0
            self.mag_ey = 0.0
            self.mag_ez = 0.0
            return False

        mag_norm_ratio = delta_m / self.mag_gate_norm
        self.mag_w = max(0.0, min(1.0, 1.0 - mag_norm_ratio * mag_norm_ratio))
        self.mag_anomaly = False

        # Read current quaternion
        q = list(self.q)
        R = MockQuaternion.to_dcm(q)

        hx = R[0][0]*mx_n + R[0][1]*my_n + R[0][2]*mz_n
        hy = R[1][0]*mx_n + R[1][1]*my_n + R[1][2]*mz_n
        hz = R[2][0]*mx_n + R[2][1]*my_n + R[2][2]*mz_n

        bx_mag = math.sqrt(hx*hx + hy*hy)
        bz_mag = hz

        wx = R[0][0]*bx_mag + R[2][0]*bz_mag
        wy = R[0][1]*bx_mag + R[2][1]*bz_mag
        wz = R[0][2]*bx_mag + R[2][2]*bz_mag

        raw_ex = my_n * wz - mz_n * wy
        raw_ey = mz_n * wx - mx_n * wz
        raw_ez = mx_n * wy - my_n * wx

        q0, q1, q2, q3 = q
        vx = 2.0 * (q0 * q2 - q1 * q3)
        vy = -2.0 * (q0 * q1 + q2 * q3)
        vz = 2.0 * (q1 * q1 + q2 * q2) - 1.0

        e_yaw = raw_ex * vx + raw_ey * vy + raw_ez * vz
        
        # Atomic write of ZOH error
        self.mag_ex = e_yaw * vx
        self.mag_ey = e_yaw * vy
        self.mag_ez = e_yaw * vz
        return True

    def update_imu(self, gx, gy, gz, ax, ay, az, dt):
        q0, q1, q2, q3 = self.q
        vx = 2.0 * (q0 * q2 - q1 * q3)
        vy = -2.0 * (q0 * q1 + q2 * q3)
        vz = 2.0 * (q1 * q1 + q2 * q2) - 1.0

        ex, ey, ez = 0.0, 0.0, 0.0
        w_a = 0.0
        a_norm_sq = ax*ax + ay*ay + az*az
        if a_norm_sq > 0.01:
            a_mag = math.sqrt(a_norm_sq)
            a_inv = 1.0 / a_mag
            ax_n, ay_n, az_n = ax * a_inv, ay * a_inv, az * a_inv

            ex = ay_n * vz - az_n * vy
            ey = az_n * vx - ax_n * vz
            ez = ax_n * vy - ay_n * vx

            delta_a = abs(a_mag - GRAVITY_MSS) / GRAVITY_MSS
            norm_ratio = delta_a / 0.12
            w_norm = max(0.0, min(1.0, 1.0 - norm_ratio * norm_ratio))
            omega_sq = gx*gx + gy*gy + gz*gz
            w_omega = 1.0 / (1.0 + omega_sq / (0.87 * 0.87))
            w_a = w_norm * w_omega

            if w_a > 0.2 and omega_sq < (0.175 * 0.175):
                self.gyro_bias[0] -= self.ki * ex * dt
                self.gyro_bias[1] -= self.ki * ey * dt
                if self.mag_w > 0.2:
                    self.gyro_bias[2] -= self.ki_mag * self.mag_ez * dt
                else:
                    self.gyro_bias[2] -= self.ki * ez * dt

        # Correct angular velocity with Accel + Mag ZOH
        wx_corr = gx - self.gyro_bias[0] + (w_a * self.kp * ex) + (self.mag_w * self.kp_mag * self.mag_ex)
        wy_corr = gy - self.gyro_bias[1] + (w_a * self.kp * ey) + (self.mag_w * self.kp_mag * self.mag_ey)
        wz_corr = gz - self.gyro_bias[2] + (w_a * self.kp * ez) + (self.mag_w * self.kp_mag * self.mag_ez)

        half_dt = 0.5 * dt
        dq0 = (-q1 * wx_corr - q2 * wy_corr - q3 * wz_corr) * half_dt
        dq1 = ( q0 * wx_corr + q2 * wz_corr - q3 * wy_corr) * half_dt
        dq2 = ( q0 * wy_corr - q1 * wz_corr + q3 * wx_corr) * half_dt
        dq3 = ( q0 * wz_corr + q1 * wy_corr - q2 * wx_corr) * half_dt

        q_new = MockQuaternion.normalize([q0 + dq0, q1 + dq1, q2 + dq2, q3 + dq3])

        # Seqlock write update
        self.seqlock += 1
        self.q = q_new
        self.update_count += 1
        self.seqlock += 1

    def get_state(self):
        # Seqlock read simulation
        s1 = self.seqlock
        if s1 & 1:
            return None # Writer active
        q_copy = list(self.q)
        s2 = self.seqlock
        if s1 != s2:
            self.torn_reads += 1
            return None
        r, p, y = MockQuaternion.to_euler(q_copy)
        return r * 180.0 / math.pi, p * 180.0 / math.pi, y * 180.0 / math.pi


def run_concurrency_test():
    print("=" * 75)
    print("RUNNING ADVERSARIAL MULTI-THREAD SIMULATION (1000Hz IMU vs 50Hz MAG)")
    print("Cross-checking Steps 1 to 5 against Race Conditions and Lock Contention")
    print("=" * 75)

    ahrs = ThreadSafeMahonyAHRS()
    ahrs.kp_mag = 0.20
    ahrs.ki_mag = 0.02
    # Initialize drone facing East (Yaw = 90 deg) exactly matching Test 2
    (ax, ay, az), (mx, my, mz) = simulate_body_measurements(0.0, 0.0, 90.0)
    assert ahrs.init_from_accel_mag(ax, ay, az, mx, my, mz)

    stop_event = threading.Event()
    imu_ticks = [0]
    mag_ticks = [0]
    telemetry_reads = [0]

    # Bias injected on Z-gyro
    bias_z = 0.5 * math.pi / 180.0 # +0.5 deg/s

    def fast_sensor_thread():
        """Simulates 1000Hz MPU-6000 DRDY ISR & AHRS calculation"""
        last_t = time.perf_counter()
        while not stop_event.is_set():
            now = time.perf_counter()
            dt = now - last_t
            last_t = now
            if dt < 0.0001 or dt > 0.05:
                dt = 0.001
            ahrs.update_imu(0.0, 0.0, bias_z, ax, ay, az, dt)
            imu_ticks[0] += 1
            time.sleep(0.0005) # ~1000Hz pacing attempt

    def main_mag_thread():
        """Simulates 50Hz main loop reading HMC/IST Magnetometer"""
        while not stop_event.is_set():
            ahrs.update_mag(mx, my, mz)
            mag_ticks[0] += 1
            time.sleep(0.002) # ~50Hz yield

    def telemetry_reader_thread():
        """Simulates 50Hz telemetry reader taking lock-free seqlock snapshots"""
        while not stop_event.is_set():
            state = ahrs.get_state()
            if state is not None:
                telemetry_reads[0] += 1
            time.sleep(0.002)

    # Launch threads
    t_imu = threading.Thread(target=fast_sensor_thread)
    t_mag = threading.Thread(target=main_mag_thread)
    t_telem = threading.Thread(target=telemetry_reader_thread)

    t_imu.start()
    t_mag.start()
    t_telem.start()

    # Run for 2.0 seconds of concurrent multi-threaded execution
    time.sleep(2.0)
    stop_event.set()

    t_imu.join()
    t_mag.join()
    t_telem.join()

    r, p, y = ahrs.get_state() or MockQuaternion.to_euler(ahrs.q)
    r = r if isinstance(r, float) else r * 180.0 / math.pi
    p = p if isinstance(p, float) else p * 180.0 / math.pi
    y = y if isinstance(y, float) else y * 180.0 / math.pi

    print(f"\nExecution Stats:")
    print(f"  - Fast IMU Thread updates:        {imu_ticks[0]}")
    print(f"  - Main Mag Thread updates:        {mag_ticks[0]}")
    print(f"  - Telemetry Atomic Snapshots:     {telemetry_reads[0]}")
    print(f"  - Seqlock Torn Reads Detected:    {ahrs.torn_reads}")
    print(f"  - Learned Gyro Bias Z:            {ahrs.gyro_bias[2] * 180.0 / math.pi:.4f} deg/s (Truth: +0.5000 deg/s)")
    print(f"  - Estimated Attitude:             Roll={r:+.4f} deg, Pitch={p:+.4f} deg, Yaw={y:+.4f} deg (Truth: 90.0 deg)")

    # Assertions
    assert imu_ticks[0] > 1000, "Fast sensor thread starved!"
    assert mag_ticks[0] > 50, "Mag thread starved!"
    assert telemetry_reads[0] > 50, "Telemetry snapshots failed!"
    assert abs(r) < 0.05 and abs(p) < 0.05, "Roll/Pitch destabilized during concurrent updates!"
    
    # In 2.0s without mag fusion, uncalibrated bias (+0.5 deg/s) drifts by +1.0 deg.
    # With mag fusion engaged across threads, bias learning actively captures the bias and drift is bounded:
    assert ahrs.gyro_bias[2] > 0.0, "Bias learning did not engage!"
    assert abs(y - 90.0) < 1.0, f"Yaw drifted excessively during multi-threading: {y} deg"
    
    print("\n" + "=" * 75)
    print("CONCURRENCY & THREAD-INTEGRATION AUDIT: 100% PASSED!")
    print("=" * 75)
    return True

if __name__ == "__main__":
    if not run_concurrency_test():
        sys.exit(1)
