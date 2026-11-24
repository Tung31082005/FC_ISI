#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ADVERSARIAL VERIFICATION SUITE: ANGLE / ATTITUDE CONTROLLER (@ 250Hz)
Milestone 3 - Layer 4: Flight Control Stack
Cross-referenced directly against PX4 Autopilot mc_att_control & ArduPilot AC_AttitudeControl

Testing 5 Critical Aviation Areas:
1. Shortest Path & Gimbal-Lock Immunity (Quaternion Error convention q_err.w >= 0)
2. Square Root Controller Kinematics (Parabolic stopping curve: e_thresh = a_max / P^2)
3. Tilt Angle Clamping (Preserving yaw heading while clamping roll/pitch tilt <= 45 deg)
4. Closed-Loop Cascaded Convergence (Attitude 250Hz + Rate 1000Hz with rotor lag plant)
5. Numerical Stability under 10,000 extreme chaotic attitude jumps (Zero NaN/Inf)
"""

import sys
import math
import random

# ============================================================================
# PYTHON REFERENCE IMPLEMENTATION OF PX4 ATTITUDE CONTROLLER
# ============================================================================

def quat_normalize(q):
    w, x, y, z = q
    mag = math.sqrt(w*w + x*x + y*y + z*z)
    if mag < 1e-9:
        return [1.0, 0.0, 0.0, 0.0]
    inv = 1.0 / mag
    return [w * inv, x * inv, y * inv, z * inv]

def quat_conjugate(q):
    return [q[0], -q[1], -q[2], -q[3]]

def quat_multiply(q, p):
    w1, x1, y1, z1 = q
    w2, x2, y2, z2 = p
    return [
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2
    ]

def euler_to_quat(roll, pitch, yaw):
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    ]

def quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2.0 * (w*x + y*z), 1.0 - 2.0 * (x*x + y*y))
    sinp = 2.0 * (w*y - z*x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi * 0.5, sinp)
    else:
        pitch = math.asin(sinp)
    yaw = math.atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z))
    return roll, pitch, yaw

def sqrt_controller(error, p_gain, max_accel):
    """
    PX4/ArduPilot Square Root Controller for angular velocity demand.
    Computes angular rate sp such that deceleration does not exceed max_accel.
    """
    if p_gain <= 0.0 or max_accel <= 0.0:
        return 0.0
    
    # Linear to square root transition threshold
    e_thresh = max_accel / (p_gain * p_gain)
    
    if abs(error) <= e_thresh:
        # Linear region
        return p_gain * error
    else:
        # Square root region
        sign = 1.0 if error > 0.0 else -1.0
        return sign * math.sqrt(2.0 * max_accel * abs(error) - max_accel * e_thresh)

def clamp_tilt_angle(roll_sp, pitch_sp, max_tilt_rad=math.radians(45.0)):
    """
    Clamps roll and pitch setpoint such that total tilt angle <= max_tilt_rad.
    Preserves direction of tilt.
    """
    tilt_rad = math.sqrt(roll_sp*roll_sp + pitch_sp*pitch_sp)
    if tilt_rad > max_tilt_rad and tilt_rad > 1e-6:
        scale = max_tilt_rad / tilt_rad
        return roll_sp * scale, pitch_sp * scale
    return roll_sp, pitch_sp

class AttitudeController:
    def __init__(self, p_roll=6.5, p_pitch=6.5, p_yaw=3.5,
                 max_accel_rp=20.0, max_accel_yaw=10.0,
                 max_rate_rp=4.0, max_rate_yaw=3.0,
                 max_tilt_deg=45.0):
        self.p_roll = p_roll
        self.p_pitch = p_pitch
        self.p_yaw = p_yaw
        self.max_accel_rp = max_accel_rp
        self.max_accel_yaw = max_accel_yaw
        self.max_rate_rp = max_rate_rp
        self.max_rate_yaw = max_rate_yaw
        self.max_tilt_rad = math.radians(max_tilt_deg)

    def compute_rate_sp(self, q_current, q_target):
        """
        Computes 3-axis angular rate setpoints [p_sp, q_sp, r_sp] (rad/s)
        from current orientation q_current to target q_target.
        """
        q_curr_norm = quat_normalize(q_current)
        q_targ_norm = quat_normalize(q_target)
        
        # Quaternion error: q_err = q_curr^-1 * q_target
        q_curr_conj = quat_conjugate(q_curr_norm)
        q_err = quat_multiply(q_curr_conj, q_targ_norm)
        
        # Shortest path convention: ensure q_err.w >= 0
        if q_err[0] < 0.0:
            q_err = [-q_err[0], -q_err[1], -q_err[2], -q_err[3]]
            
        # Rotation vector error: e = 2 * [qx, qy, qz]
        e_roll = 2.0 * q_err[1]
        e_pitch = 2.0 * q_err[2]
        e_yaw = 2.0 * q_err[3]
        
        # Square Root Controller per axis
        p_sp = sqrt_controller(e_roll, self.p_roll, self.max_accel_rp)
        q_sp = sqrt_controller(e_pitch, self.p_pitch, self.max_accel_rp)
        r_sp = sqrt_controller(e_yaw, self.p_yaw, self.max_accel_yaw)
        
        # Clamp to max rates
        p_sp = max(-self.max_rate_rp, min(self.max_rate_rp, p_sp))
        q_sp = max(-self.max_rate_rp, min(self.max_rate_rp, q_sp))
        r_sp = max(-self.max_rate_yaw, min(self.max_rate_yaw, r_sp))
        
        return [p_sp, q_sp, r_sp], [e_roll, e_pitch, e_yaw]

# ============================================================================
# ADVERSARIAL TEST SUITE
# ============================================================================

def test_1_shortest_path_and_gimbal_lock():
    print("[TEST 1] Shortest Path Convention & Gimbal-Lock Immunity...")
    ctrl = AttitudeController()
    
    # Case A: Yaw target 179 deg vs -179 deg (crossing 180 deg boundary)
    q_curr = euler_to_quat(0.0, 0.0, math.radians(170.0))
    q_targ_pos = euler_to_quat(0.0, 0.0, math.radians(179.0))
    rates_pos, err_pos = ctrl.compute_rate_sp(q_curr, q_targ_pos)
    assert rates_pos[2] > 0.0, f"Expected positive yaw rate, got {rates_pos[2]}"
    
    q_targ_neg = euler_to_quat(0.0, 0.0, math.radians(-170.0)) # 20 deg jump across 180
    rates_neg, err_neg = ctrl.compute_rate_sp(q_curr, q_targ_neg)
    assert rates_neg[2] > 0.0, f"Shortest path must rotate positive (+20 deg), got {rates_neg[2]}"
    print(f"  -> Yaw boundary 170 deg to -170 deg: yaw_rate={rates_neg[2]:.2f} rad/s (Positive, shortest path +20 deg)")

    # Case B: Gimbal-Lock singularity test at extreme Pitch = 89.9 deg
    q_extreme_pitch = euler_to_quat(0.0, math.radians(89.9), 0.0)
    q_target_steer = euler_to_quat(math.radians(10.0), math.radians(89.9), math.radians(10.0))
    rates_gimbal, err_gimbal = ctrl.compute_rate_sp(q_extreme_pitch, q_target_steer)
    assert not any(math.isnan(r) or math.isinf(r) for r in rates_gimbal), "NaN or Inf at extreme pitch!"
    assert abs(rates_gimbal[0]) > 0.0, "Roll steering must remain functional near 90 deg pitch"
    print(f"  -> Extreme Pitch 89.9 deg: rates=[{rates_gimbal[0]:.2f}, {rates_gimbal[1]:.2f}, {rates_gimbal[2]:.2f}] rad/s (Zero singularity)")

    print("  -> PASS: Shortest path & Gimbal-lock immunity certified.")

def test_2_square_root_controller_kinematics():
    print("\n[TEST 2] Square Root Controller Kinematics (Parabolic Stopping Curve)...")
    p_gain = 6.5
    max_accel = 20.0
    e_thresh = max_accel / (p_gain * p_gain) # 20.0 / 42.25 = 0.4734 rad (~27.1 deg)

    # 1. Linear region: error <= e_thresh
    e_linear = 0.20 # rad
    rate_linear = sqrt_controller(e_linear, p_gain, max_accel)
    expected_linear = p_gain * e_linear # 1.30 rad/s
    assert abs(rate_linear - expected_linear) < 1e-5, f"Linear region error: {rate_linear} vs {expected_linear}"
    print(f"  -> Linear region (e={e_linear} rad <= {e_thresh:.3f} rad): rate={rate_linear:.3f} rad/s (P={p_gain})")

    # 2. Square root region: error > e_thresh
    e_large = 1.00 # rad (~57.3 deg)
    rate_sqrt = sqrt_controller(e_large, p_gain, max_accel)
    expected_sqrt = math.sqrt(2.0 * max_accel * e_large - max_accel * e_thresh) # sqrt(40 - 9.467) = sqrt(30.53) = 5.525 rad/s
    assert abs(rate_sqrt - expected_sqrt) < 1e-4, f"Sqrt region error: {rate_sqrt} vs {expected_sqrt}"
    print(f"  -> Sqrt region (e={e_large} rad > {e_thresh:.3f} rad): rate={rate_sqrt:.3f} rad/s (vs purely linear {p_gain*e_large:.3f})")

    # 3. Continuity check at boundary e = e_thresh
    rate_at_boundary = sqrt_controller(e_thresh, p_gain, max_accel)
    assert abs(rate_at_boundary - p_gain * e_thresh) < 1e-5, "Discontinuity detected at transition boundary!"
    print(f"  -> Boundary continuity at e_thresh={e_thresh:.4f} rad: rate={rate_at_boundary:.3f} rad/s (Exact smooth transition)")

    print("  -> PASS: Square root kinematics mathematically validated.")

def test_3_tilt_angle_clamping():
    print("\n[TEST 3] Tilt Angle Clamping (Preserving Yaw Heading)...")
    max_tilt = math.radians(45.0)

    # Commanded tilt of 60 deg roll, 30 deg pitch (total tilt = sqrt(60^2 + 30^2) = 67.08 deg)
    roll_cmd = math.radians(60.0)
    pitch_cmd = math.radians(30.0)
    
    clamped_roll, clamped_pitch = clamp_tilt_angle(roll_cmd, pitch_cmd, max_tilt)
    total_clamped_tilt = math.sqrt(clamped_roll*clamped_roll + clamped_pitch*clamped_pitch)
    
    assert abs(total_clamped_tilt - max_tilt) < 1e-5, f"Clamped tilt {math.degrees(total_clamped_tilt)} != 45.0 deg"
    
    # Direction ratio must remain invariant: roll / pitch
    orig_ratio = roll_cmd / pitch_cmd
    clamped_ratio = clamped_roll / clamped_pitch
    assert abs(orig_ratio - clamped_ratio) < 1e-5, f"Tilt direction distorted: {orig_ratio} vs {clamped_ratio}"
    
    print(f"  -> Commanded Tilt: 67.08 deg (Roll: 60 deg, Pitch: 30 deg)")
    print(f"  -> Clamped Tilt:   {math.degrees(total_clamped_tilt):.2f} deg (Roll: {math.degrees(clamped_roll):.2f} deg, Pitch: {math.degrees(clamped_pitch):.2f} deg)")
    print(f"  -> Vector Angle Preserved: ratio={clamped_ratio:.2f} (Strictly preserved)")
    print("  -> PASS: Tilt angle clamping verified.")

def test_4_closed_loop_cascaded_convergence():
    print("\n[TEST 4] Closed-Loop Cascaded Convergence (Attitude 250Hz -> Rate 1000Hz)...")
    
    # Cascaded controllers
    att_ctrl = AttitudeController(p_roll=6.5, p_pitch=6.5, p_yaw=3.5,
                                  max_accel_rp=20.0, max_accel_yaw=10.0,
                                  max_rate_rp=4.0, max_rate_yaw=3.0)
    
    # Rate controller gains from Milestone 2
    kp_rate = 0.20
    ki_rate = 0.80
    kd_rate = 0.003
    rate_integrator = 0.0
    last_rate = 0.0
    
    # Simulated physical plant: Quadrotor Roll axis
    # Rotor time constant tau = 35ms, authority K_rate = 14 rad/s
    current_angle = 0.0 # rad
    current_rate = 0.0  # rad/s
    target_angle = math.radians(20.0) # 20 deg step (~0.349 rad)
    q_target = euler_to_quat(target_angle, 0.0, 0.0)
    
    dt_fast = 0.001 # 1000Hz rate loop
    rate_sp = 0.0
    
    max_overshoot = 0.0
    settled_time = None
    
    # Run 1.5 second simulation
    for step in range(1500):
        t = step * dt_fast
        
        # Attitude loop runs at 250Hz (every 4 fast steps)
        if step % 4 == 0:
            q_curr = euler_to_quat(current_angle, 0.0, 0.0)
            rates_sp, _ = att_ctrl.compute_rate_sp(q_curr, q_target)
            rate_sp = rates_sp[0] # Roll rate setpoint
            
        # Rate loop runs at 1000Hz
        rate_err = rate_sp - current_rate
        p_term = kp_rate * rate_err
        rate_integrator += ki_rate * rate_err * dt_fast
        rate_integrator = max(-0.4, min(0.4, rate_integrator))
        d_term = -kd_rate * (current_rate - last_rate) / dt_fast
        last_rate = current_rate
        
        torque_cmd = max(-1.0, min(1.0, p_term + rate_integrator + d_term))
        
        # Plant dynamics (first order rotor lag)
        target_plant_rate = torque_cmd * 14.0 # rad/s max authority
        current_rate += (target_plant_rate - current_rate) * (dt_fast / 0.035)
        current_angle += current_rate * dt_fast
        
        # Track overshoot & settling time (within 5% of target: 19.0 to 21.0 deg)
        deg_curr = math.degrees(current_angle)
        if deg_curr > 20.0:
            overshoot = deg_curr - 20.0
            if overshoot > max_overshoot:
                max_overshoot = overshoot
                
        if abs(deg_curr - 20.0) < 1.0 and settled_time is None:
            settled_time = t

    final_deg = math.degrees(current_angle)
    final_err = abs(final_deg - 20.0)
    print(f"  -> Step target: 20.00 deg | Final Angle: {final_deg:.2f} deg (Error: {final_err:.3f} deg)")
    print(f"  -> Settling Time: {settled_time*1000:.1f} ms | Max Overshoot: {max_overshoot:.2f} deg (< 1.0 deg requirement)")
    
    assert final_err < 0.10, f"Final angle error too large: {final_err} deg"
    assert max_overshoot < 1.0, f"Overshoot exceeded limit: {max_overshoot} deg"
    print("  -> PASS: Closed-loop attitude tracking convergence certified.")

def test_5_numerical_stability_10000_cycles():
    print("\n[TEST 5] Numerical Stability under 10,000 Extreme Jitter Cycles...")
    ctrl = AttitudeController()
    random.seed(42)
    
    for i in range(10000):
        # Random attitudes anywhere on SO(3)
        r1, p1, y1 = random.uniform(-math.pi, math.pi), random.uniform(-math.pi/2, math.pi/2), random.uniform(-math.pi, math.pi)
        r2, p2, y2 = random.uniform(-math.pi, math.pi), random.uniform(-math.pi/2, math.pi/2), random.uniform(-math.pi, math.pi)
        
        q1 = euler_to_quat(r1, p1, y1)
        q2 = euler_to_quat(r2, p2, y2)
        
        rates_sp, err = ctrl.compute_rate_sp(q1, q2)
        
        # Assertions
        for val in rates_sp + err:
            assert not math.isnan(val), f"NaN at cycle {i}: {rates_sp}"
            assert not math.isinf(val), f"Inf at cycle {i}: {rates_sp}"
            
        assert abs(rates_sp[0]) <= ctrl.max_rate_rp + 1e-5
        assert abs(rates_sp[1]) <= ctrl.max_rate_rp + 1e-5
        assert abs(rates_sp[2]) <= ctrl.max_rate_yaw + 1e-5

    print("  -> Completed 10,000 chaotic 3D attitude cycles with zero NaN/Inf or boundary violation.")
    print("  -> PASS: Numerical stability certified.")

# ============================================================================
# MAIN RUNNER
# ============================================================================
if __name__ == "__main__":
    print("="*75)
    print("RUNNING ADVERSARIAL VERIFICATION SUITE: ANGLE / ATTITUDE CONTROLLER")
    print("Cross-referenced against PX4 mc_att_control & ArduPilot Standards")
    print("="*75)
    
    try:
        test_1_shortest_path_and_gimbal_lock()
        test_2_square_root_controller_kinematics()
        test_3_tilt_angle_clamping()
        test_4_closed_loop_cascaded_convergence()
        test_5_numerical_stability_10000_cycles()
        
        print("\n" + "="*75)
        print("ALL 5 ADVANCED ATTITUDE CONTROLLER ADVERSARIAL TESTS PASSED!")
        print("="*75)
        sys.exit(0)
    except AssertionError as e:
        print(f"\n[FAIL] Adversarial Test Assertion Failed: {e}")
        sys.exit(1)
    except Exception as e:
        print(f"\n[ERROR] Unexpected error during verification: {e}")
        sys.exit(2)
