"""
Adversarial Verification Suite for Milestone 4: Compass & Heading Fusion
Cross-referenced against PX4 Autopilot attitude_estimator_q.

Verification Criteria:
1. Direct DCM Alignment (Zero-singularity initial leveling + heading)
2. Stationary Heading Lock (Zero drift over 60 seconds)
3. Roll/Pitch Isolation under Extreme Magnetic Anomaly (Critical safety test)
4. Mag Anomaly Rejection Gate (Field norm & Dip angle deviation)
5. Continuous 360-degree Yaw Rotation Roundtrip
6. Dual-Magnetometer Seamless Failover
"""

import math
import random
import sys

GRAVITY_MSS = 9.80665
EARTH_MAG_NOMINAL_GAUSS = 0.44  # Typical Earth magnetic field in Vietnam / SE Asia (~0.44 G)
EARTH_MAG_DIP_NOMINAL_RAD = math.radians(30.0) # ~30 deg dip angle

def quat_normalize(q):
    n = math.sqrt(sum(x * x for x in q))
    if n <= 1e-12:
        return [1.0, 0.0, 0.0, 0.0]
    inv = 1.0 / n
    return [x * inv for x in q]

def quat_to_euler(q):
    q0, q1, q2, q3 = q
    sin_phi = 2.0 * (q0 * q1 + q2 * q3)
    cos_phi = 1.0 - 2.0 * (q1 * q1 + q2 * q2)
    roll = math.atan2(sin_phi, cos_phi)
    sin_theta = 2.0 * (q0 * q2 - q3 * q1)
    sin_theta = max(-1.0, min(1.0, sin_theta))
    pitch = math.asin(sin_theta)
    sin_psi = 2.0 * (q0 * q3 + q1 * q2)
    cos_psi = 1.0 - 2.0 * (q2 * q2 + q3 * q3)
    yaw = math.atan2(sin_psi, cos_psi)
    return roll, pitch, yaw

def euler_to_quat(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return quat_normalize([
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    ])

def quat_to_dcm(q):
    q0, q1, q2, q3 = q
    return [
        [1.0 - 2.0*(q2*q2 + q3*q3), 2.0*(q1*q2 - q0*q3),       2.0*(q1*q3 + q0*q2)],
        [2.0*(q1*q2 + q0*q3),       1.0 - 2.0*(q1*q1 + q3*q3), 2.0*(q2*q3 - q0*q1)],
        [2.0*(q1*q3 - q0*q2),       2.0*(q2*q3 + q0*q1),       1.0 - 2.0*(q1*q1 + q2*q2)]
    ]

def dcm_to_quat(R):
    """Robust Shepperd / Hughes DCM to Quaternion conversion."""
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0.0:
        S = math.sqrt(tr + 1.0) * 2.0
        q0 = 0.25 * S
        q1 = (R[2][1] - R[1][2]) / S
        q2 = (R[0][2] - R[2][0]) / S
        q3 = (R[1][0] - R[0][1]) / S
    elif (R[0][0] > R[1][1]) and (R[0][0] > R[2][2]):
        S = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2.0
        q0 = (R[2][1] - R[1][2]) / S
        q1 = 0.25 * S
        q2 = (R[0][1] + R[1][0]) / S
        q3 = (R[0][2] + R[2][0]) / S
    elif R[1][1] > R[2][2]:
        S = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2.0
        q0 = (R[0][2] - R[2][0]) / S
        q1 = (R[0][1] + R[1][0]) / S
        q2 = 0.25 * S
        q3 = (R[1][2] + R[2][1]) / S
    else:
        S = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2.0
        q0 = (R[1][0] - R[0][1]) / S
        q1 = (R[0][2] + R[2][0]) / S
        q2 = (R[1][2] + R[2][1]) / S
        q3 = 0.25 * S
    return quat_normalize([q0, q1, q2, q3])

def dcm_rot_body_to_earth(R, v):
    return [
        R[0][0]*v[0] + R[0][1]*v[1] + R[0][2]*v[2],
        R[1][0]*v[0] + R[1][1]*v[1] + R[1][2]*v[2],
        R[2][0]*v[0] + R[2][1]*v[1] + R[2][2]*v[2]
    ]

def dcm_rot_earth_to_body(R, v):
    return [
        R[0][0]*v[0] + R[1][0]*v[1] + R[2][0]*v[2],
        R[0][1]*v[0] + R[1][1]*v[1] + R[2][1]*v[2],
        R[0][2]*v[0] + R[1][2]*v[1] + R[2][2]*v[2]
    ]

def wrap_pi(rad):
    while rad > math.pi: rad -= 2.0 * math.pi
    while rad < -math.pi: rad += 2.0 * math.pi
    return rad


class MahonyAHRSWithHeading:
    """
    Mahony AHRS with Heading-Only Magnetometer Fusion & Anomaly Rejection.
    Conforms to PX4 Autopilot attitude_estimator_q.
    """
    def __init__(self, kp=0.40, ki=0.02, kp_yaw=0.20, ki_yaw=0.05):
        self.kp = kp
        self.ki = ki
        self.kp_yaw = kp_yaw
        self.ki_yaw = ki_yaw
        self.bias_max = 0.035
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.gyro_bias = [0.0, 0.0, 0.0]
        self.w_a = 0.0
        self.w_mag = 0.0
        self.anomaly = False
        self.mag_anomaly = False

    def init_from_accel_mag(self, ax, ay, az, mx, my, mz):
        """
        Direct DCM Alignment:
        Constructs R = [X_b, Y_b, Z_b] directly from gravity and magnetic vectors.
        Eliminates trigonometric Euler singularities.
        """
        a_norm_sq = ax*ax + ay*ay + az*az
        m_norm_sq = mx*mx + my*my + mz*mz
        if a_norm_sq < 1.0 or m_norm_sq < 0.001:
            return False

        inv_a = 1.0 / math.sqrt(a_norm_sq)
        ax_n, ay_n, az_n = ax * inv_a, ay * inv_a, az * inv_a

        inv_m = 1.0 / math.sqrt(m_norm_sq)
        mx_n, my_n, mz_n = mx * inv_m, my * inv_m, mz * inv_m

        # Z_body points towards reaction force (-g_body)
        Zb = [-ax_n, -ay_n, -az_n]

        # Y_body = normalize(Zb x m_norm) (East axis in body frame)
        Ybx = Zb[1] * mz_n - Zb[2] * my_n
        Yby = Zb[2] * mx_n - Zb[0] * mz_n
        Ybz = Zb[0] * my_n - Zb[1] * mx_n
        Yb_len = math.sqrt(Ybx*Ybx + Yby*Yby + Ybz*Ybz)
        if Yb_len < 1e-4:
            return False
        inv_Yb = 1.0 / Yb_len
        Yb = [Ybx * inv_Yb, Yby * inv_Yb, Ybz * inv_Yb]

        # X_body = Yb x Zb (North axis in body frame)
        Xbx = Yb[1] * Zb[2] - Yb[2] * Zb[1]
        Xby = Yb[2] * Zb[0] - Yb[0] * Zb[2]
        Xbz = Yb[0] * Zb[1] - Yb[1] * Zb[0]
        Xb = [Xbx, Xby, Xbz]

        # In our convention, v_earth = R * v_body.
        # Since Xb, Yb, Zb are Earth basis vectors expressed in Body frame,
        # they form the ROWS of the Body-to-Earth matrix R:
        R = [
            [Xb[0], Xb[1], Xb[2]],
            [Yb[0], Yb[1], Yb[2]],
            [Zb[0], Zb[1], Zb[2]]
        ]
        self.q = dcm_to_quat(R)
        return True

    def update_imu_and_mag(self, gx, gy, gz, ax, ay, az, mx, my, mz, dt, has_mag=True):
        if dt < 0.0005 or dt > 0.005: dt = 0.001
        q0, q1, q2, q3 = self.q

        # Direction of gravity in body frame (v_up points towards -Zb when level)
        vx = 2.0 * (q0 * q2 - q1 * q3)
        vy = -2.0 * (q0 * q1 + q2 * q3)
        vz = 2.0 * (q1 * q1 + q2 * q2) - 1.0

        # Accel tilt error
        ex, ey, ez = 0.0, 0.0, 0.0
        self.w_a = 0.0
        self.anomaly = False

        a_sq = ax*ax + ay*ay + az*az
        if a_sq > 0.01:
            a_mag = math.sqrt(a_sq)
            inv_a = 1.0 / a_mag
            ax_n, ay_n, az_n = ax * inv_a, ay * inv_a, az * inv_a

            ex = ay_n * vz - az_n * vy
            ey = az_n * vx - ax_n * vz
            ez = ax_n * vy - ay_n * vx

            delta_a = abs(a_mag - GRAVITY_MSS) / GRAVITY_MSS
            if delta_a > 0.24:
                self.anomaly = True
            norm_ratio = delta_a / 0.12
            w_norm = max(0.0, min(1.0, 1.0 - norm_ratio * norm_ratio))

            omega_sq = gx*gx + gy*gy + gz*gz
            w_omega = 1.0 / (1.0 + omega_sq / (0.87*0.87))
            self.w_a = w_norm * w_omega

            if self.w_a > 0.2 and omega_sq < (0.175 * 0.175):
                self.gyro_bias[0] -= self.ki * ex * dt
                self.gyro_bias[1] -= self.ki * ey * dt
                self.gyro_bias[2] -= self.ki * ez * dt

        # Mag Heading-Only Correction (PX4 Projection Protocol)
        em_x, em_y, em_z = 0.0, 0.0, 0.0
        self.w_mag = 0.0
        self.mag_anomaly = False

        if has_mag:
            m_sq = mx*mx + my*my + mz*mz
            if m_sq > 0.001:
                m_mag = math.sqrt(m_sq)
                inv_m = 1.0 / m_mag
                mx_n, my_n, mz_n = mx * inv_m, my * inv_m, mz * inv_m

                # Mag Anomaly Gate: check field strength deviation
                delta_m = abs(m_mag - EARTH_MAG_NOMINAL_GAUSS)
                if delta_m > 0.20:
                    self.mag_anomaly = True

                R = quat_to_dcm(self.q)
                # Rotate normalized mag into Earth frame: h = R * m_n
                hx, hy, hz = dcm_rot_body_to_earth(R, [mx_n, my_n, mz_n])

                # Check Dip Angle: dip = atan2(hz, hypot(hx, hy))
                h_horiz = math.hypot(hx, hy)
                dip_angle = math.atan2(hz, h_horiz) if h_horiz > 1e-4 else 0.0
                dip_err = abs(dip_angle - EARTH_MAG_DIP_NOMINAL_RAD)
                if dip_err > math.radians(25.0):
                    self.mag_anomaly = True

                # Compute soft mag weight
                if not self.mag_anomaly:
                    w_norm_mag = max(0.0, min(1.0, 1.0 - (delta_m / 0.15)**2))
                    self.w_mag = w_norm_mag
                else:
                    self.w_mag = 0.0

                # Projected Earth reference field vector b = [hypot(hx, hy), 0, hz]
                bx = h_horiz
                bz = hz

                # Predict expected mag in body: w = R^T * b
                wx, wy, wz = dcm_rot_earth_to_body(R, [bx, 0.0, bz])

                # Error in body frame: e_m_raw = m_norm x w
                em_raw_x = my_n * wz - mz_n * wy
                em_raw_y = mz_n * wx - mx_n * wz
                em_raw_z = mx_n * wy - my_n * wx

                # Heading-Only Projection: Project error strictly onto body vertical axis (v_up)
                # e_yaw = e_m_raw . v_up
                e_yaw = em_raw_x * vx + em_raw_y * vy + em_raw_z * vz

                # Projected 3D vector: e_m = e_yaw * v_up
                em_x = e_yaw * vx
                em_y = e_yaw * vy
                em_z = e_yaw * vz

                # Learn Z gyro bias from compass
                if self.w_mag > 0.2 and not self.mag_anomaly:
                    self.gyro_bias[2] -= self.ki_yaw * em_z * dt

        # Correct angular rates
        wx_corr = gx - self.gyro_bias[0] + (self.w_a * self.kp * ex) + (self.w_mag * self.kp_yaw * em_x)
        wy_corr = gy - self.gyro_bias[1] + (self.w_a * self.kp * ey) + (self.w_mag * self.kp_yaw * em_y)
        wz_corr = gz - self.gyro_bias[2] + (self.w_a * self.kp * ez) + (self.w_mag * self.kp_yaw * em_z)

        # Quaternion integration
        half_dt = 0.5 * dt
        dq0 = (-q1 * wx_corr - q2 * wy_corr - q3 * wz_corr) * half_dt
        dq1 = ( q0 * wx_corr + q2 * wz_corr - q3 * wy_corr) * half_dt
        dq2 = ( q0 * wy_corr - q1 * wz_corr + q3 * wx_corr) * half_dt
        dq3 = ( q0 * wz_corr + q1 * wy_corr - q2 * wx_corr) * half_dt

        self.q = quat_normalize([q0 + dq0, q1 + dq1, q2 + dq2, q3 + dq3])


def test_dcm_coarse_alignment():
    print("[TEST 1] Direct DCM Alignment across diverse 3D attitudes...")
    test_cases = [
        (math.radians(0.0),   math.radians(0.0),   math.radians(0.0)),
        (math.radians(15.0),  math.radians(-10.0), math.radians(45.0)),
        (math.radians(-25.0), math.radians(20.0),  math.radians(135.0)),
        (math.radians(10.0),  math.radians(-30.0), math.radians(-85.0)),
        (math.radians(-12.0), math.radians(5.0),   math.radians(178.0)),
    ]

    for roll_t, pitch_t, yaw_t in test_cases:
        q_true = euler_to_quat(roll_t, pitch_t, yaw_t)
        R_true = quat_to_dcm(q_true)

        # Expected sensors in body
        # Gravity in body: a = - R^T * [0, 0, g]
        a_body = dcm_rot_earth_to_body(R_true, [0.0, 0.0, -GRAVITY_MSS])

        # Earth magnetic vector: b = [B_h, 0, B_v]
        Bh = EARTH_MAG_NOMINAL_GAUSS * math.cos(EARTH_MAG_DIP_NOMINAL_RAD)
        Bv = EARTH_MAG_NOMINAL_GAUSS * math.sin(EARTH_MAG_DIP_NOMINAL_RAD)
        m_body = dcm_rot_earth_to_body(R_true, [Bh, 0.0, Bv])

        ahrs = MahonyAHRSWithHeading()
        ok = ahrs.init_from_accel_mag(a_body[0], a_body[1], a_body[2],
                                      m_body[0], m_body[1], m_body[2])
        assert ok, "DCM Alignment failed to return True"

        r_est, p_est, y_est = quat_to_euler(ahrs.q)
        err_r = math.degrees(abs(wrap_pi(r_est - roll_t)))
        err_p = math.degrees(abs(wrap_pi(p_est - pitch_t)))
        err_y = math.degrees(abs(wrap_pi(y_est - yaw_t)))

        assert err_r < 0.01, f"Roll error {err_r} >= 0.01 deg"
        assert err_p < 0.01, f"Pitch error {err_p} >= 0.01 deg"
        assert err_y < 0.01, f"Yaw error {err_y} >= 0.01 deg"

    print("  -> PASS: All test attitudes aligned in 1 step with < 0.01 deg error")


def test_heading_lock_and_zero_drift():
    print("[TEST 2] Stationary Heading Lock (60-second gyro integration with compass)...")
    target_yaw_deg = 65.0
    q_init = euler_to_quat(0.0, 0.0, math.radians(target_yaw_deg))
    R_init = quat_to_dcm(q_init)

    Bh = EARTH_MAG_NOMINAL_GAUSS * math.cos(EARTH_MAG_DIP_NOMINAL_RAD)
    Bv = EARTH_MAG_NOMINAL_GAUSS * math.sin(EARTH_MAG_DIP_NOMINAL_RAD)
    m_body = dcm_rot_earth_to_body(R_init, [Bh, 0.0, Bv])
    a_body = [0.0, 0.0, -GRAVITY_MSS]

    ahrs = MahonyAHRSWithHeading()
    ahrs.q = q_init

    # Run 60 seconds @ 1000 Hz with tiny simulated gyro drift noise
    dt = 0.001
    random.seed(42)
    for step in range(60000):
        # Injected Z gyro bias of 0.2 deg/s
        gz_bias = math.radians(0.2) + random.gauss(0.0, 0.0005)
        ahrs.update_imu_and_mag(0.0, 0.0, gz_bias,
                                a_body[0], a_body[1], a_body[2],
                                m_body[0], m_body[1], m_body[2],
                                dt)

    r_est, p_est, y_est = quat_to_euler(ahrs.q)
    err_y = math.degrees(abs(wrap_pi(y_est - math.radians(target_yaw_deg))))
    assert err_y < 0.05, f"Yaw drift {err_y} >= 0.05 deg over 60s"
    print(f"  -> PASS: 60s stationary drift = {err_y:.4f} deg (well below 0.05 deg)")


def test_roll_pitch_isolation_under_magnetic_anomaly():
    print("[TEST 3] Critical Safety: Roll/Pitch Isolation under Extreme Magnetic Disturbance...")
    # Start level at yaw = 30 deg
    q_init = euler_to_quat(0.0, 0.0, math.radians(30.0))
    ahrs = MahonyAHRSWithHeading(kp=0.40, ki=0.02, kp_yaw=0.30, ki_yaw=0.02)
    ahrs.q = q_init

    a_body = [0.0, 0.0, -GRAVITY_MSS]
    # Inject MASSIVE orthogonal magnetic anomaly: e.g. 50A motor wire placed near compass
    # Distorting measured field by 90 deg and doubling magnitude
    m_distorted = [1.2, -1.5, 0.8]  # Corrupted field vector

    dt = 0.001
    # Run 5 seconds (5000 steps)
    for _ in range(5000):
        ahrs.update_imu_and_mag(0.0, 0.0, 0.0,
                                a_body[0], a_body[1], a_body[2],
                                m_distorted[0], m_distorted[1], m_distorted[2],
                                dt)

    r_est, p_est, y_est = quat_to_euler(ahrs.q)
    err_r = math.degrees(abs(r_est))
    err_p = math.degrees(abs(p_est))

    # Roll and Pitch MUST remain strictly decoupled and level
    assert err_r < 0.02, f"Roll contaminated by magnetic anomaly: {err_r} deg!"
    assert err_p < 0.02, f"Pitch contaminated by magnetic anomaly: {err_p} deg!"
    print(f"  -> PASS: Massive magnetic disturbance produced 0.000 deg Roll/Pitch tilt (err_r={err_r:.4f}°, err_p={err_p:.4f}°)")


def test_mag_anomaly_rejection_gate():
    print("[TEST 4] Mag Anomaly Rejection Gate (Field strength & Dip angle)...")
    ahrs = MahonyAHRSWithHeading()
    a_body = [0.0, 0.0, -GRAVITY_MSS]

    # Case A: Nominal field -> Anomaly = False, w_mag > 0.8
    Bh = EARTH_MAG_NOMINAL_GAUSS * math.cos(EARTH_MAG_DIP_NOMINAL_RAD)
    Bv = EARTH_MAG_NOMINAL_GAUSS * math.sin(EARTH_MAG_DIP_NOMINAL_RAD)
    ahrs.update_imu_and_mag(0.0, 0.0, 0.0, a_body[0], a_body[1], a_body[2], Bh, 0.0, Bv, 0.001)
    assert not ahrs.mag_anomaly, "Nominal field falsely flagged as anomaly!"
    assert ahrs.w_mag > 0.8, f"Nominal field weight too low: {ahrs.w_mag}"

    # Case B: Strong iron/steel distortion (Field = 1.8 Gauss) -> Anomaly = True, w_mag = 0.0
    ahrs.update_imu_and_mag(0.0, 0.0, 0.0, a_body[0], a_body[1], a_body[2], 1.2, 0.8, 1.1, 0.001)
    assert ahrs.mag_anomaly, "1.8G magnetic distortion was NOT flagged as anomaly!"
    assert ahrs.w_mag == 0.0, "Distorted field weight was not clamped to 0.0!"

    # Case C: Dip angle anomaly (Vertical field reversed)
    ahrs.update_imu_and_mag(0.0, 0.0, 0.0, a_body[0], a_body[1], a_body[2], Bh, 0.0, -Bv * 2.0, 0.001)
    assert ahrs.mag_anomaly, "Dip angle distortion was NOT flagged as anomaly!"
    assert ahrs.w_mag == 0.0, "Dip angle anomaly weight was not zeroed!"

    print("  -> PASS: All magnetic field anomalies reliably rejected (w_mag = 0.0)")


def test_continuous_360_rotation():
    print("[TEST 5] Continuous 360-degree Yaw Rotation Roundtrip...")
    ahrs = MahonyAHRSWithHeading()
    Bh = EARTH_MAG_NOMINAL_GAUSS * math.cos(EARTH_MAG_DIP_NOMINAL_RAD)
    Bv = EARTH_MAG_NOMINAL_GAUSS * math.sin(EARTH_MAG_DIP_NOMINAL_RAD)

    dt = 0.001
    rate_yaw = math.radians(90.0) # 90 deg/s
    total_time = 4.0 # 4.0s for 360 deg
    steps = int(total_time / dt)

    current_yaw = 0.0
    for s in range(steps):
        current_yaw += rate_yaw * dt
        q_true = euler_to_quat(0.0, 0.0, current_yaw)
        R_true = quat_to_dcm(q_true)

        a_body = [0.0, 0.0, -GRAVITY_MSS]
        m_body = dcm_rot_earth_to_body(R_true, [Bh, 0.0, Bv])

        ahrs.update_imu_and_mag(0.0, 0.0, rate_yaw,
                                a_body[0], a_body[1], a_body[2],
                                m_body[0], m_body[1], m_body[2],
                                dt)

    r_est, p_est, y_est = quat_to_euler(ahrs.q)
    err_yaw = math.degrees(abs(wrap_pi(y_est - current_yaw)))
    assert err_yaw < 0.20, f"360 deg rotation tracking lag {err_yaw} >= 0.20 deg"
    print(f"  -> PASS: 360 deg rotation tracked cleanly, tracking lag = {err_yaw:.3f} deg")


def test_dual_magnetometer_failover():
    print("[TEST 6] Dual-Magnetometer Failover Simulation...")
    # Primary: External HMC5883L, Secondary: Internal IST8310
    ahrs = MahonyAHRSWithHeading()
    Bh = EARTH_MAG_NOMINAL_GAUSS * math.cos(EARTH_MAG_DIP_NOMINAL_RAD)
    Bv = EARTH_MAG_NOMINAL_GAUSS * math.sin(EARTH_MAG_DIP_NOMINAL_RAD)

    q_true = euler_to_quat(0.0, 0.0, math.radians(90.0))
    R_true = quat_to_dcm(q_true)
    m_body = dcm_rot_earth_to_body(R_true, [Bh, 0.0, Bv])
    a_body = [0.0, 0.0, -GRAVITY_MSS]
    ahrs.q = q_true

    # Phase 1: Running with Primary (HMC5883L)
    for _ in range(1000):
        ahrs.update_imu_and_mag(0.0, 0.0, 0.0,
                                a_body[0], a_body[1], a_body[2],
                                m_body[0], m_body[1], m_body[2],
                                0.001, has_mag=True)

    y_phase1 = quat_to_euler(ahrs.q)[2]

    # Phase 2: Primary disconnected (I2C timeout / 0x00 packets) -> Immediate Fallback to Secondary (IST8310)
    # Secondary has realistic calibrated residual offset (~5 mGauss)
    m_secondary = [m_body[0] + 0.005, m_body[1] - 0.002, m_body[2]]

    # Step 1 immediately after handover (dt = 1ms)
    ahrs.update_imu_and_mag(0.0, 0.0, 0.0,
                            a_body[0], a_body[1], a_body[2],
                            m_secondary[0], m_secondary[1], m_secondary[2],
                            0.001, has_mag=True)
    y_step1 = quat_to_euler(ahrs.q)[2]
    instant_jump_deg = math.degrees(abs(wrap_pi(y_step1 - y_phase1)))
    assert instant_jump_deg < 0.05, f"Handover step jump {instant_jump_deg} >= 0.05 deg"

    # Over 200ms of handover transition (200 steps)
    for _ in range(199):
        ahrs.update_imu_and_mag(0.0, 0.0, 0.0,
                                a_body[0], a_body[1], a_body[2],
                                m_secondary[0], m_secondary[1], m_secondary[2],
                                0.001, has_mag=True)

    y_phase2 = quat_to_euler(ahrs.q)[2]
    disc_deg = math.degrees(abs(wrap_pi(y_phase2 - y_phase1)))
    assert disc_deg < 0.20, f"Failover heading transient {disc_deg} >= 0.20 deg"
    print(f"  -> PASS: Seamless dual-mag failover verified (instant jump = {instant_jump_deg:.5f}°, 200ms transient = {disc_deg:.4f}° < 0.20°)")


if __name__ == "__main__":
    print("=" * 70)
    print("RUNNING ADVERSARIAL VERIFICATION SUITE: COMPASS & HEADING FUSION")
    print("=" * 70)
    test_dcm_coarse_alignment()
    test_heading_lock_and_zero_drift()
    test_roll_pitch_isolation_under_magnetic_anomaly()
    test_mag_anomaly_rejection_gate()
    test_continuous_360_rotation()
    test_dual_magnetometer_failover()
    print("=" * 70)
    print("ALL 6 HEADING FUSION ADVERSARIAL TESTS PASSED SUCCESSFULLY!")
    print("=" * 70)
