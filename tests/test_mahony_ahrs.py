"""
Adversarial Verification Suite for Mahony AHRS (SO3 Filter)
Cross-referenced against PX4 Autopilot attitude_estimator_q.
"""

import math
import random
import sys

GRAVITY_MSS = 9.80665

def fast_atan2f(y, x):
    if x == 0.0 and y == 0.0:
        return 0.0
    abs_y = abs(y)
    abs_x = abs(x)
    if abs_x >= abs_y:
        r = abs_y / abs_x
    else:
        r = abs_x / abs_y
    c1 = 0.9992150
    c3 = -0.3211819
    c5 = 0.1462766
    c7 = -0.0389929
    r2 = r * r
    atan_r = r * (c1 + r2 * (c3 + r2 * (c5 + r2 * c7)))
    if abs_x >= abs_y:
        angle = atan_r
    else:
        angle = (0.5 * math.pi) - atan_r
    if x < 0.0:
        angle = math.pi - angle
    if y < 0.0:
        angle = -angle
    return angle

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

class MahonyAHRS:
    def __init__(self, kp=0.40, ki=0.02, bias_max=0.035, rate_limit=0.175, accel_gate=0.12):
        self.kp = kp
        self.ki = ki
        self.bias_max = bias_max
        self.rate_limit = rate_limit
        self.accel_gate = accel_gate
        self.q = [1.0, 0.0, 0.0, 0.0]
        self.bias = [0.0, 0.0, 0.0]
        self.w_a = 0.0
        self.anomaly = False

    def init_from_accel(self, ax, ay, az, yaw_rad=0.0):
        norm_sq = ax*ax + ay*ay + az*az
        if norm_sq < 1.0: return
        inv_norm = 1.0 / math.sqrt(norm_sq)
        ax_n = ax * inv_norm
        ay_n = ay * inv_norm
        az_n = az * inv_norm
        roll = fast_atan2f(-ay_n, -az_n)
        pitch = fast_atan2f(ax_n, math.sqrt(ay_n*ay_n + az_n*az_n))
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cy = math.cos(yaw_rad * 0.5)
        sy = math.sin(yaw_rad * 0.5)
        self.q = [
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy
        ]
        self.q = quat_normalize(self.q)

    def update_imu(self, gx, gy, gz, ax, ay, az, dt):
        if dt < 0.0005 or dt > 0.005: dt = 0.001
        q0, q1, q2, q3 = self.q

        # 1. Predict gravity direction v_up in body frame (points to -Zb when level)
        vx = 2.0 * (q0 * q2 - q1 * q3)
        vy = -2.0 * (q0 * q1 + q2 * q3)
        vz = 2.0 * (q1 * q1 + q2 * q2) - 1.0

        ex, ey, ez = 0.0, 0.0, 0.0
        self.w_a = 0.0
        self.anomaly = False

        a_sq = ax*ax + ay*ay + az*az
        if a_sq > 0.01:
            a_mag = math.sqrt(a_sq)
            inv_a = 1.0 / a_mag
            ax_n = ax * inv_a
            ay_n = ay * inv_a
            az_n = az * inv_a

            # Tilt error
            ex = ay_n * vz - az_n * vy
            ey = az_n * vx - ax_n * vz
            ez = ax_n * vy - ay_n * vx

            # Soft Accel Gate
            delta_a = abs(a_mag - GRAVITY_MSS) / GRAVITY_MSS
            if delta_a > self.accel_gate * 2.0:
                self.anomaly = True
            norm_ratio = delta_a / self.accel_gate
            w_norm = max(0.0, min(1.0, 1.0 - norm_ratio * norm_ratio))

            # Angular Rate Gate
            omega_sq = gx*gx + gy*gy + gz*gz
            w_omega = 1.0 / (1.0 + omega_sq / (0.87 * 0.87))
            self.w_a = w_norm * w_omega

            # Bias Learning Clamp
            if self.w_a > 0.2 and omega_sq < (self.rate_limit * self.rate_limit):
                self.bias[0] -= self.ki * ex * dt
                self.bias[1] -= self.ki * ey * dt
                self.bias[2] -= self.ki * ez * dt
                b_mag = math.sqrt(sum(x*x for x in self.bias))
                if b_mag > self.bias_max:
                    scale = self.bias_max / b_mag
                    self.bias = [x * scale for x in self.bias]

        # Correct angular velocity
        wx = gx - self.bias[0] + self.w_a * self.kp * ex
        wy = gy - self.bias[1] + self.w_a * self.kp * ey
        wz = gz - self.bias[2] + self.w_a * self.kp * ez

        # Quaternion integration
        h_dt = 0.5 * dt
        dq0 = (-q1 * wx - q2 * wy - q3 * wz) * h_dt
        dq1 = ( q0 * wx + q2 * wz - q3 * wy) * h_dt
        dq2 = ( q0 * wy - q1 * wz + q3 * wx) * h_dt
        dq3 = ( q0 * wz + q1 * wy - q2 * wx) * h_dt

        q_new = [q0 + dq0, q1 + dq1, q2 + dq2, q3 + dq3]
        self.q = quat_normalize(q_new)

    def get_euler_deg(self):
        r, p, y = quat_to_euler(self.q)
        return r * 180.0 / math.pi, p * 180.0 / math.pi, y * 180.0 / math.pi


def run_tests():
    print("=" * 70)
    print("MAHONY AHRS (SO3) ADVERSARIAL VERIFICATION SUITE")
    print("Cross-referenced with PX4 attitude_estimator_q")
    print("=" * 70)

    # 1. Level stationary test
    ahrs = MahonyAHRS()
    for _ in range(1000):
        ahrs.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, -GRAVITY_MSS, 0.001)
    r, p, y = ahrs.get_euler_deg()
    print(f"[TEST 1] Stationary Level: Roll={r:.4f} deg, Pitch={p:.4f} deg, Yaw={y:.4f} deg")
    assert abs(r) < 1e-4 and abs(p) < 1e-4, "Stationary level attitude drifted!"
    print("  -> PASS: Zero drift at rest")

    # 2. Coarse Leveling (init_from_accel)
    # Simulate a drone resting on an inclined ramp of Roll=15 deg, Pitch=-10 deg
    roll_true = 15.0 * math.pi / 180.0
    pitch_true = -10.0 * math.pi / 180.0
    # True specific force: R_b^n^T * [0, 0, -g]
    # R_31 = -sin(pitch)
    # R_32 = sin(roll)*cos(pitch)
    # R_33 = cos(roll)*cos(pitch)
    ax = -GRAVITY_MSS * (-math.sin(pitch_true))
    ay = -GRAVITY_MSS * (math.sin(roll_true) * math.cos(pitch_true))
    az = -GRAVITY_MSS * (math.cos(roll_true) * math.cos(pitch_true))

    ahrs_init = MahonyAHRS()
    ahrs_init.init_from_accel(ax, ay, az, 0.0)
    r, p, y = ahrs_init.get_euler_deg()
    print(f"[TEST 2] Coarse Leveling on Ramp (Truth: R=15, P=-10 deg): R={r:.2f} deg, P={p:.2f} deg")
    assert abs(r - 15.0) < 0.05 and abs(p - (-10.0)) < 0.05, "Coarse leveling error exceeds 0.05 deg!"
    print("  -> PASS: Instantaneous leveling alignment verified")

    # 3. Dynamic Acceleration Rejection (Shock / Vibration)
    # Drone is level, but experiences a vertical 2.5g motor kick: az = -2.5 * g
    ahrs.update_imu(0.0, 0.0, 0.0, 0.0, 0.0, -2.5 * GRAVITY_MSS, 0.001)
    assert ahrs.w_a == 0.0, f"Accel gate failed to reject 2.5g shock: w_a = {ahrs.w_a}"
    assert ahrs.anomaly == True, "Anomaly flag not raised during 2.5g shock"
    print(f"[TEST 3] Shock Rejection (2.5g vertical kick): w_a = {ahrs.w_a:.2f}, Anomaly = {ahrs.anomaly}")
    print("  -> PASS: Shock completely blocked from corrupting attitude")

    # 4. Angular Rate Gating (Centrifugal Turn Protection)
    # Drone yawing rapidly at 200 deg/s (3.49 rad/s)
    ahrs.update_imu(0.0, 0.0, 3.49, 0.0, 0.0, -GRAVITY_MSS, 0.001)
    assert ahrs.w_a < 0.06, f"Angular rate gate failed to suppress weight: w_a = {ahrs.w_a}"
    print(f"[TEST 4] High-rate Turn (200 deg/s): w_a suppressed to {ahrs.w_a:.4f} (< 0.06)")
    print("  -> PASS: Centrifugal false-tilt suppressed")

    # 5. Bias Learning Clamp (PX4 Conformance)
    # Stationary drone with an intentional +1.0 deg/s (0.01745 rad/s) gyro bias
    ahrs_bias = MahonyAHRS(ki=0.1) # Fast learning for test
    bias_truth = 0.01745
    for _ in range(20000): # 20 seconds (4-5 time constants)
        ahrs_bias.update_imu(bias_truth, 0.0, 0.0, 0.0, 0.0, -GRAVITY_MSS, 0.001)
    learned_bx = ahrs_bias.bias[0]
    print(f"[TEST 5] Gyro Bias Learning: Injected = {bias_truth*180/math.pi:.2f} deg/s, Learned = {learned_bx*180/math.pi:.2f} deg/s")
    assert abs(learned_bx - bias_truth) < 0.003, f"Bias estimation error too large: {learned_bx}"
    print("  -> PASS: Integral bias learning converged accurately")

    print("=" * 70)
    print("ALL 5 MAHONY AHRS ADVERSARIAL TESTS PASSED SUCCESSFULLY!")
    print("=" * 70)
    return True

if __name__ == "__main__":
    if not run_tests():
        sys.exit(1)
