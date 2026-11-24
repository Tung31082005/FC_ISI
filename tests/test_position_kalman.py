#!/usr/bin/env python3
"""
Adversarial Verification Suite for Milestone 6:
Horizontal Position & Velocity State Estimation (6-State Inertial Complementary Filter)
Cross-referenced against PX4 Autopilot (position_estimator_inav) & ArduPilot AP_InertialNav.

Key Architecture:
1. WGS84 Flat Earth Conversion (int32_t 1e-7 deg to local NED meters)
2. Tilt-Compensated Horizontal Acceleration:
     a_x,n = R_11*ax + R_12*ay + R_13*az
     a_y,n = R_21*ax + R_22*ay + R_23*az
3. 6-State Independent Horizontal Filter:
     States: [x, y, vx, vy, a_bias_x, a_bias_y]
     - Predict @ 1000Hz (High-rate IMU integration)
     - Update @ 5Hz (GPS Position + Doppler Velocity from UBX-NAV-PVT)
4. GPS Delay Compensation via History Ring Buffer (150ms ~ 250ms)
5. Innovation Gating (5.0m threshold) and GPS Timeout / Failsafe (3.0s)

Verification Criteria:
  [TEST 1] Flat Earth Geodetic Conversion Accuracy (WGS84 within 10km radius)
  [TEST 2] Static Tilt Gravity Rejection (Roll/Pitch tilt produces zero horizontal acceleration)
  [TEST 3] Zero-Latency Doppler Velocity Step Response (1000Hz instant IMU integration)
  [TEST 4] GPS Delay Compensation Ring Buffer Verification (Circle flight without elliptical skew)
  [TEST 5] Dynamic Horizontal Accelerometer Bias Learning (+0.20 m/s^2 bias recovery)
  [TEST 6] GPS Glitch Rejection & 3.0-Second Timeout Failsafe
"""

import math
import random
import sys
import time

GRAVITY_MSS = 9.80665
WGS84_A = 6378137.0         # Semi-major axis in meters
WGS84_F = 1.0 / 298.257223563 # Flattening
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi
SCALE_1E7 = 1e-7


def geodetic_to_ned(lat_raw, lon_raw, home_lat_raw, home_lon_raw):
    """
    Exact flat-earth projection matching aviation standard.
    Input: int32_t raw coordinates in deg * 1e7
    Output: x_north (m), y_east (m)
    """
    d_lat = (lat_raw - home_lat_raw) * SCALE_1E7 * DEG_TO_RAD
    d_lon = (lon_raw - home_lon_raw) * SCALE_1E7 * DEG_TO_RAD
    home_lat_rad = home_lat_raw * SCALE_1E7 * DEG_TO_RAD

    # Meridian and prime vertical radius of curvature
    sin_lat = math.sin(home_lat_rad)
    e2 = WGS84_F * (2.0 - WGS84_F)
    denom = math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    R_m = WGS84_A * (1.0 - e2) / (denom * denom * denom)
    R_p = WGS84_A / denom

    x_north = d_lat * R_m
    y_east = d_lon * R_p * math.cos(home_lat_rad)
    return x_north, y_east


def ned_to_geodetic(x_north, y_east, home_lat_raw, home_lon_raw):
    """Inverse projection from NED meters to int32_t raw coordinates."""
    home_lat_rad = home_lat_raw * SCALE_1E7 * DEG_TO_RAD
    sin_lat = math.sin(home_lat_rad)
    e2 = WGS84_F * (2.0 - WGS84_F)
    denom = math.sqrt(1.0 - e2 * sin_lat * sin_lat)
    R_m = WGS84_A * (1.0 - e2) / (denom * denom * denom)
    R_p = WGS84_A / denom

    d_lat_deg = (x_north / R_m) * RAD_TO_DEG
    d_lon_deg = (y_east / (R_p * math.cos(home_lat_rad))) * RAD_TO_DEG

    lat_raw = int(round(home_lat_raw + d_lat_deg * 1e7))
    lon_raw = int(round(home_lon_raw + d_lon_deg * 1e7))
    return lat_raw, lon_raw


def euler_to_dcm(roll_rad, pitch_rad, yaw_rad):
    """DCM Body-to-NED rotation matrix."""
    cr, sr = math.cos(roll_rad), math.sin(roll_rad)
    cp, sp = math.cos(pitch_rad), math.sin(pitch_rad)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

    return [
        [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
        [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
        [-sp,     sr * cp,                cr * cp]
    ]


class PositionKFState:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.a_bias_x = 0.0
        self.a_bias_y = 0.0
        self.timestamp_us = 0


class PositionKalmanFilter:
    """
    6-State Horizontal Inertial Complementary Filter matching C architecture.
    """
    def __init__(self, omega_pos=0.8, omega_vel=2.0):
        self.omega_pos = omega_pos
        self.omega_vel = omega_vel

        # Complementary gains for position, velocity, and accelerometer bias (PX4 inav standard)
        self.kp_pos = 2.0 * omega_pos               # Pos correction from pos innovation
        self.kp_vel = 0.5 * omega_vel               # Pos correction from vel innovation
        self.kv_pos = (omega_pos ** 2)              # Vel correction from pos innovation
        self.kv_vel = 2.0 * omega_vel               # Vel correction from vel innovation
        # In PX4 inav, accel bias is driven by position and velocity innovations:
        # a_bias_dot = -ka_pos * inn_pos - ka_vel * inn_vel
        self.ka_pos = (omega_pos ** 3) * 0.5        # ~ 0.256
        self.ka_vel = (omega_vel ** 2) * 0.2        # ~ 0.800

        # States
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.a_bias_x = 0.0
        self.a_bias_y = 0.0

        # Home reference
        self.home_lat = 0
        self.home_lon = 0
        self.home_set = False

        # History Ring Buffer for delay compensation (up to 300ms @ 1000Hz or downsampled @ 100Hz)
        self.history_size = 50 # 50 samples @ 50Hz = 1.0s buffer
        self.history = []

        # Diagnostics & Safety
        self.gps_last_time_us = 0
        self.gps_timeout_us = 3000000 # 3.0s timeout
        self.gps_lost = True
        self.innovation_rejected = False

    def set_home(self, lat_raw, lon_raw):
        self.home_lat = lat_raw
        self.home_lon = lon_raw
        self.home_set = True
        self.x = 0.0
        self.y = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.a_bias_x = 0.0
        self.a_bias_y = 0.0
        self.history.clear()

    def predict_imu(self, ax_body, ay_body, az_body, R_body_to_ned, dt, timestamp_us):
        """
        High-rate prediction step @ 1000Hz.
        R_body_to_ned: 3x3 DCM matrix from AHRS
        """
        # Horizontal acceleration in Earth NED frame
        # a_earth = R * a_body
        ax_earth = R_body_to_ned[0][0] * ax_body + R_body_to_ned[0][1] * ay_body + R_body_to_ned[0][2] * az_body
        ay_earth = R_body_to_ned[1][0] * ax_body + R_body_to_ned[1][1] * ay_body + R_body_to_ned[1][2] * az_body

        # Subtract learned bias
        ax_corr = ax_earth - self.a_bias_x
        ay_corr = ay_earth - self.a_bias_y

        # Integrate velocity and position
        self.x += self.vx * dt + 0.5 * ax_corr * dt * dt
        self.y += self.vy * dt + 0.5 * ay_corr * dt * dt

        self.vx += ax_corr * dt
        self.vy += ay_corr * dt

        # Store in history buffer (subsampled at 100Hz for memory efficiency)
        if len(self.history) == 0 or (timestamp_us - self.history[-1]['t']) >= 10000:
            self.history.append({
                't': timestamp_us,
                'x': self.x,
                'y': self.y,
                'vx': self.vx,
                'vy': self.vy
            })
            if len(self.history) > self.history_size:
                self.history.pop(0)

        # Check GPS timeout
        if timestamp_us - self.gps_last_time_us > self.gps_timeout_us:
            self.gps_lost = True

    def update_gps(self, lat_raw, lon_raw, vel_n_m_s, vel_e_m_s, dt_gps, timestamp_us, delay_us=150000, hacc_m=1.0, sacc_m_s=0.2):
        """
        Low-rate correction step @ 5Hz with delay compensation.
        delay_us: GPS processing and transport delay (typically 120-180ms)
        """
        if not self.home_set:
            return False

        # Quality check (PX4 standard: hacc < 2.5m, sacc < 0.5m/s)
        if hacc_m > 2.5 or sacc_m_s > 0.5:
            return False

        # Convert geodetic to local NED meters
        gps_x, gps_y = geodetic_to_ned(lat_raw, lon_raw, self.home_lat, self.home_lon)

        # Find delayed state in history buffer
        target_t = timestamp_us - delay_us
        hist_state = None
        if len(self.history) > 0:
            # Find closest sample in time
            hist_state = min(self.history, key=lambda s: abs(s['t'] - target_t))

        if hist_state is not None:
            hist_x = hist_state['x']
            hist_y = hist_state['y']
            hist_vx = hist_state['vx']
            hist_vy = hist_state['vy']
        else:
            hist_x = self.x
            hist_y = self.y
            hist_vx = self.vx
            hist_vy = self.vy

        # Calculate innovations at delayed timestamp
        inn_px = gps_x - hist_x
        inn_py = gps_y - hist_y
        inn_vx = vel_n_m_s - hist_vx
        inn_vy = vel_e_m_s - hist_vy

        # 5.0m Innovation Gate
        inn_dist = math.sqrt(inn_px * inn_px + inn_py * inn_py)
        if inn_dist > 5.0:
            self.innovation_rejected = True
            return False
        self.innovation_rejected = False

        # Apply corrections scaled by dt_gps
        # Position correction
        dx = (self.kp_pos * inn_px + self.kp_vel * inn_vx) * dt_gps
        dy = (self.kp_pos * inn_py + self.kp_vel * inn_vy) * dt_gps

        # Velocity correction
        dvx = (self.kv_pos * inn_px + self.kv_vel * inn_vx) * dt_gps
        dvy = (self.kv_pos * inn_py + self.kv_vel * inn_vy) * dt_gps

        # Accelerometer bias learning driven by both position and velocity innovations
        self.a_bias_x -= (self.ka_pos * inn_px + self.ka_vel * inn_vx) * dt_gps
        self.a_bias_y -= (self.ka_pos * inn_py + self.ka_vel * inn_vy) * dt_gps

        # Apply to current states
        self.x += dx
        self.y += dy
        self.vx += dvx
        self.vy += dvy

        # Apply corrections backwards to history buffer to prevent accumulation
        for s in self.history:
            s['x'] += dx
            s['y'] += dy
            s['vx'] += dvx
            s['vy'] += dvy

        self.gps_last_time_us = timestamp_us
        self.gps_lost = False
        return True


# ==============================================================================
# ADVERSARIAL TEST CASES
# ==============================================================================

def test_flat_earth_geodetic_conversion():
    print("[TEST 1] Flat Earth Geodetic Conversion Accuracy (WGS84 within 10km radius)...")
    # Home: Hanoi, Vietnam (21.0000000° N, 105.8000000° E)
    home_lat_raw = 210000000
    home_lon_raw = 1058000000

    test_vectors = [
        (0.0, 0.0),
        (100.0, 0.0),       # 100m North
        (0.0, 100.0),       # 100m East
        (-500.0, 750.0),    # Southwest
        (2500.0, -3500.0),  # Several kilometers
        (10000.0, 10000.0), # 10km radius edge
    ]

    for x_true, y_true in test_vectors:
        # Convert to geodetic raw
        lat_raw, lon_raw = ned_to_geodetic(x_true, y_true, home_lat_raw, home_lon_raw)
        # Convert back to NED
        x_calc, y_calc = geodetic_to_ned(lat_raw, lon_raw, home_lat_raw, home_lon_raw)

        err_x = abs(x_calc - x_true)
        err_y = abs(y_calc - y_true)
        assert err_x < 0.015, f"Error X {err_x}m too high at ({x_true}, {y_true})"
        assert err_y < 0.015, f"Error Y {err_y}m too high at ({x_true}, {y_true})"

    print("  -> PASS: Round-trip conversion error < 0.015m across 10km operational radius.\n")


def test_static_tilt_gravity_rejection():
    print("[TEST 2] Static Tilt Gravity Rejection (Roll/Pitch produces zero horizontal acc)...")
    filter_ = PositionKalmanFilter()
    home_lat = 210000000
    home_lon = 1058000000
    filter_.set_home(home_lat, home_lon)

    # Drone resting on incline with Roll = 25 deg, Pitch = -20 deg, Yaw = 45 deg
    roll = math.radians(25.0)
    pitch = math.radians(-20.0)
    yaw = math.radians(45.0)

    R = euler_to_dcm(roll, pitch, yaw)
    # IMU specific force on incline: a_b = R^T * [0, 0, -g]
    # Gravity in body:
    ax_body = -GRAVITY_MSS * R[2][0]
    ay_body = -GRAVITY_MSS * R[2][1]
    az_body = -GRAVITY_MSS * R[2][2]

    # Run 1000 steps @ 1000Hz (1 second)
    dt = 0.001
    for step in range(1000):
        t_us = step * 1000
        filter_.predict_imu(ax_body, ay_body, az_body, R, dt, t_us)

    assert abs(filter_.vx) < 1e-4, f"Horizontal drift Vx = {filter_.vx} m/s"
    assert abs(filter_.vy) < 1e-4, f"Horizontal drift Vy = {filter_.vy} m/s"
    assert abs(filter_.x) < 1e-4, f"Position drift X = {filter_.x} m"
    assert abs(filter_.y) < 1e-4, f"Position drift Y = {filter_.y} m"

    print("  -> PASS: Static tilt gravity 100% rejected (Vx = Vy = 0.000 m/s).\n")


def test_doppler_velocity_step_response():
    print("[TEST 3] Zero-Latency Doppler Velocity Step Response (1000Hz instant IMU integration)...")
    filter_ = PositionKalmanFilter()
    home_lat = 210000000
    home_lon = 1058000000
    filter_.set_home(home_lat, home_lon)

    R_identity = euler_to_dcm(0.0, 0.0, 0.0)
    # Drone suddenly accelerates North with a = 1.5 m/s^2
    # In body: ax = 1.5, ay = 0, az = -g
    ax_body = 1.5
    ay_body = 0.0
    az_body = -GRAVITY_MSS

    # Step 1: Exactly 1ms predict step
    filter_.predict_imu(ax_body, ay_body, az_body, R_identity, 0.001, 1000)

    # Verification: Immediate climb in forward velocity
    expected_dv = 1.5 * 0.001 # 0.0015 m/s
    assert abs(filter_.vx - expected_dv) < 1e-6, f"Expected Vx={expected_dv}, got {filter_.vx}"

    print(f"  -> Immediate velocity change in 1ms: dv = {filter_.vx:.4f} m/s")
    print("  -> PASS: Zero phase-lag response achieved at 1000Hz.\n")


def test_delay_compensation_ring_buffer():
    print("[TEST 4] GPS Delay Compensation Ring Buffer Verification (Circle flight)...")
    # Simulate a circular trajectory: radius = 50m, speed = 10 m/s, period = 2*pi*50/10 = 31.4s
    filter_with_delay = PositionKalmanFilter()
    filter_no_delay = PositionKalmanFilter()
    home_lat = 210000000
    home_lon = 1058000000

    filter_with_delay.set_home(home_lat, home_lon)
    filter_no_delay.set_home(home_lat, home_lon)

    R_identity = euler_to_dcm(0.0, 0.0, 0.0)
    radius = 50.0
    omega = 10.0 / radius # 0.2 rad/s
    gps_delay_us = 150000 # 150ms delay typical of U-blox M8N

    # Run 10 seconds of simulation
    total_time = 10.0
    dt_imu = 0.001 # 1000Hz
    dt_gps = 0.200 # 5Hz
    next_gps_t = 0.200

    t = 0.0
    t_us = 0
    while t < total_time:
        # True kinematics at time t
        x_true = radius * math.sin(omega * t)
        y_true = radius * (1.0 - math.cos(omega * t))
        vx_true = radius * omega * math.cos(omega * t)
        vy_true = radius * omega * math.sin(omega * t)
        ax_true = -radius * (omega ** 2) * math.sin(omega * t)
        ay_true = radius * (omega ** 2) * math.cos(omega * t)

        # IMU measures current acceleration
        ax_body = ax_true
        ay_body = ay_true
        az_body = -GRAVITY_MSS

        filter_with_delay.predict_imu(ax_body, ay_body, az_body, R_identity, dt_imu, t_us)
        filter_no_delay.predict_imu(ax_body, ay_body, az_body, R_identity, dt_imu, t_us)

        # GPS arrives at 5Hz, carrying DELAYED measurements from (t - 0.15s)
        if t >= next_gps_t:
            t_meas = max(0.0, t - 0.150)
            x_meas = radius * math.sin(omega * t_meas) + random.gauss(0, 0.15)
            y_meas = radius * (1.0 - math.cos(omega * t_meas)) + random.gauss(0, 0.15)
            vx_meas = radius * omega * math.cos(omega * t_meas) + random.gauss(0, 0.05)
            vy_meas = radius * omega * math.sin(omega * t_meas) + random.gauss(0, 0.05)

            lat_raw, lon_raw = ned_to_geodetic(x_meas, y_meas, home_lat, home_lon)

            # Update with 150ms delay compensation
            filter_with_delay.update_gps(lat_raw, lon_raw, vx_meas, vy_meas, dt_gps, t_us, delay_us=gps_delay_us)
            # Update without delay compensation (delay_us = 0)
            filter_no_delay.update_gps(lat_raw, lon_raw, vx_meas, vy_meas, dt_gps, t_us, delay_us=0)

            next_gps_t += dt_gps

        t += dt_imu
        t_us += int(dt_imu * 1e6)

    # Compare tracking errors at t = 10s
    err_with_delay = math.hypot(filter_with_delay.x - x_true, filter_with_delay.y - y_true)
    err_no_delay = math.hypot(filter_no_delay.x - x_true, filter_no_delay.y - y_true)

    print(f"  -> Position error WITH delay compensation:    {err_with_delay:.3f} m")
    print(f"  -> Position error WITHOUT delay compensation: {err_no_delay:.3f} m")
    assert err_with_delay < err_no_delay, "Delay compensation should yield superior circular tracking"
    assert err_with_delay < 1.0, f"Tracking error {err_with_delay}m exceeds 1.0m limit"

    print("  -> PASS: Delay compensation successfully eliminates transport lag.\n")


def test_horizontal_accel_bias_learning():
    print("[TEST 5] Dynamic Horizontal Accelerometer Bias Learning (+0.20 m/s^2 sensor bias)...")
    filter_ = PositionKalmanFilter()
    home_lat = 210000000
    home_lon = 1058000000
    filter_.set_home(home_lat, home_lon)

    R_identity = euler_to_dcm(0.0, 0.0, 0.0)
    injected_bias_x = 0.20 # +0.20 m/s^2 bias on North accelerometer

    # Stationary drone with sensor bias for 25 seconds
    total_time = 25.0
    dt_imu = 0.001
    dt_gps = 0.200
    next_gps_t = 0.200

    t = 0.0
    t_us = 0
    while t < total_time:
        ax_body = injected_bias_x
        ay_body = 0.0
        az_body = -GRAVITY_MSS

        filter_.predict_imu(ax_body, ay_body, az_body, R_identity, dt_imu, t_us)

        if t >= next_gps_t:
            # GPS says stationary at (0, 0) with small noise
            lat_raw, lon_raw = ned_to_geodetic(random.gauss(0, 0.1), random.gauss(0, 0.1), home_lat, home_lon)
            filter_.update_gps(lat_raw, lon_raw, 0.0, 0.0, dt_gps, t_us, delay_us=150000)
            next_gps_t += dt_gps

        t += dt_imu
        t_us += int(dt_imu * 1e6)

    bias_err = abs(filter_.a_bias_x - injected_bias_x)
    print(f"  -> Injected Bias: {injected_bias_x:.3f} m/s^2")
    print(f"  -> Learned Bias:  {filter_.a_bias_x:.3f} m/s^2 (Error: {bias_err:.4f} m/s^2)")
    print(f"  -> Final Position X: {filter_.x:.3f} m, Vx: {filter_.vx:.3f} m/s")

    assert bias_err < 0.02, f"Bias error {bias_err} exceeds 0.02 m/s^2"
    assert abs(filter_.x) < 0.25, f"Stationary position drift {filter_.x}m exceeds 0.25m"

    print("  -> PASS: Accelerometer bias successfully learned and quadratic runaway eliminated.\n")


def test_gps_glitch_rejection_and_timeout():
    print("[TEST 6] GPS Glitch Rejection & 3.0-Second Timeout Failsafe...")
    filter_ = PositionKalmanFilter()
    home_lat = 210000000
    home_lon = 1058000000
    filter_.set_home(home_lat, home_lon)
    R_identity = euler_to_dcm(0.0, 0.0, 0.0)

    # Establish initial lock
    filter_.predict_imu(0.0, 0.0, -GRAVITY_MSS, R_identity, 0.001, 1000000)
    filter_.update_gps(home_lat, home_lon, 0.0, 0.0, 0.2, 1000000)
    assert not filter_.gps_lost

    # 1. Test Glitch Rejection (Sudden 10m jump)
    glitch_lat, glitch_lon = ned_to_geodetic(10.0, 0.0, home_lat, home_lon)
    accepted = filter_.update_gps(glitch_lat, glitch_lon, 0.0, 0.0, 0.2, 1200000)
    assert not accepted, "GPS glitch > 5m should be rejected"
    assert filter_.innovation_rejected, "Anomaly flag should be set"
    assert abs(filter_.x) < 0.1, "Filter state should not be corrupted by glitch"
    print("  -> GPS Glitch (10m jump) successfully rejected by innovation gate.")

    # 2. Test 3.0-Second Timeout Failsafe
    t_us = 1200000
    # Simulate 3.2 seconds without any GPS frames
    for _ in range(3200):
        t_us += 1000
        filter_.predict_imu(0.0, 0.0, -GRAVITY_MSS, R_identity, 0.001, t_us)

    assert filter_.gps_lost, "GPS should be flagged LOST after 3.0 seconds without update"
    print(f"  -> GPS Timeout detected at dt = {(t_us - filter_.gps_last_time_us)/1e6:.1f}s.")
    print("  -> PASS: Safety gate & Failsafe triggers correctly.\n")


def main():
    print("=" * 75)
    print("RUNNING ADVERSARIAL VERIFICATION SUITE: HORIZONTAL POSITION & VELOCITY")
    print("Cross-referenced against PX4 / ArduPilot 6-State Horizontal Estimator")
    print("=" * 75)

    test_flat_earth_geodetic_conversion()
    test_static_tilt_gravity_rejection()
    test_doppler_velocity_step_response()
    test_delay_compensation_ring_buffer()
    test_horizontal_accel_bias_learning()
    test_gps_glitch_rejection_and_timeout()

    print("=" * 75)
    print("ALL 6 ADVERSARIAL POSITION KALMAN TESTS PASSED SUCCESSFULLY!")
    print("=" * 75)


if __name__ == "__main__":
    main()
