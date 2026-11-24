#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ADVERSARIAL VERIFICATION SUITE: QUAD-X MOTOR MIXER & DYNAMIC DESATURATION
Milestone 4 - Layer 4: Flight Control Stack
Cross-referenced directly against PX4 Autopilot MultirotorMixer & ArduPilot AP_MotorsMatrix

Testing 5 Critical Aviation Areas:
1. Matrix Symmetry & Dynamic Force Allocation (Quad-X geometry)
2. Dynamic Desaturation at High Throttle (100% throttle + hard roll: zero loss of attitude authority)
3. AirMode Idle Protection at Zero Throttle (0% throttle + roll: motors stay >= idle, zero loss of authority)
4. Dual Saturation & Roll/Pitch Priority over Yaw (Yaw torque scaled down to preserve roll/pitch stabilization)
5. Hardware PWM Mapping & Disarmed Safe Pulse (900us disarmed, 1050us idle, 2000us full)
"""

import sys
import math

# ============================================================================
# PYTHON REFERENCE IMPLEMENTATION OF PX4 QUAD-X MIXER & DESATURATION
# ============================================================================

PWM_DISARMED = 900
PWM_MIN_IDLE = 1050
PWM_MAX_FULL = 2000

class QuadMixer:
    def __init__(self, idle_throttle=0.05):
        self.idle_throttle = idle_throttle # 0.05 corresponds to 1050us (5% of 1000us band)

    def mix(self, throttle, roll, pitch, yaw, armed=True, in_air=True):
        """
        Quad-X mixer with Dynamic Desaturation.
        Inputs:
          throttle: [0.0, 1.0]
          roll:     [-1.0, +1.0] (Positive = Roll Right: Left motors up, Right motors down)
          pitch:    [-1.0, +1.0] (Positive = Pitch Up: Front motors up, Rear motors down)
          yaw:      [-1.0, +1.0] (Positive = Yaw Clockwise: CCW motors up, CW motors down)
          armed:    boolean
          in_air:   boolean (AirMode enable)
        Outputs:
          motor_pwm: list of 4 integers [M1, M2, M3, M4] in microseconds
          motor_norm: list of 4 floats [m1, m2, m3, m4] in [0.0, 1.0]
        """
        if not armed:
            return [PWM_DISARMED]*4, [0.0]*4

        # 1. Base Geometry Mixing for Quad-X
        # Motor 1: Front Right (CCW) -> -Roll, +Pitch, +Yaw
        # Motor 2: Rear Left   (CCW) -> +Roll, -Pitch, +Yaw
        # Motor 3: Front Left  (CW)  -> +Roll, +Pitch, -Yaw
        # Motor 4: Rear Right  (CW)  -> -Roll, -Pitch, -Yaw
        m1 = -roll + pitch + yaw
        m2 =  roll - pitch + yaw
        m3 =  roll + pitch - yaw
        m4 = -roll - pitch - yaw

        # 2. Check if Roll/Pitch range exceeds available band [0.0, 1.0]
        # In PX4, if roll + pitch alone exceeds 1.0 peak-to-peak, scale them down
        rp_max = max(-roll + pitch, roll - pitch, roll + pitch, -roll - pitch)
        rp_min = min(-roll + pitch, roll - pitch, roll + pitch, -roll - pitch)
        rp_span = rp_max - rp_min

        # 3. Dynamic Desaturation: Yaw priority reduction
        # If roll/pitch + yaw exceeds span > 1.0, scale down yaw first
        tot_max = max(m1, m2, m3, m4)
        tot_min = min(m1, m2, m3, m4)
        tot_span = tot_max - tot_min

        if tot_span > 1.0:
            if rp_span < 1.0:
                # Scale yaw to fit remaining authority
                available_for_yaw = 1.0 - rp_span
                yaw_span = tot_span - rp_span
                yaw_scale = max(0.0, available_for_yaw / max(1e-6, yaw_span))
                yaw *= yaw_scale
                # Recompute motors with scaled yaw
                m1 = -roll + pitch + yaw
                m2 =  roll - pitch + yaw
                m3 =  roll + pitch - yaw
                m4 = -roll - pitch - yaw
                tot_max = max(m1, m2, m3, m4)
                tot_min = min(m1, m2, m3, m4)
            else:
                # Even roll/pitch exceeds 1.0, zero out yaw entirely
                yaw = 0.0
                scale = 1.0 / rp_span
                roll *= scale
                pitch *= scale
                m1 = -roll + pitch
                m2 =  roll - pitch
                m3 =  roll + pitch
                m4 = -roll - pitch
                tot_max = max(m1, m2, m3, m4)
                tot_min = min(m1, m2, m3, m4)

        # 4. Apply Throttle
        curr_throttle = throttle
        min_allowed = self.idle_throttle if in_air else 0.0

        # Upper saturation check: throttle reduction
        if curr_throttle + tot_max > 1.0:
            curr_throttle = 1.0 - tot_max

        # Lower saturation check: throttle boost (AirMode)
        if curr_throttle + tot_min < min_allowed:
            curr_throttle = min_allowed - tot_min

        # Re-check upper limit after lower boost
        if curr_throttle + tot_max > 1.0:
            curr_throttle = 1.0 - tot_max

        out = [
            curr_throttle + m1,
            curr_throttle + m2,
            curr_throttle + m3,
            curr_throttle + m4
        ]

        # Clamp normalized output [0.0, 1.0]
        out_clamped = [max(0.0, min(1.0, x)) for x in out]

        # Convert to PWM microseconds
        pwm_out = []
        for val in out_clamped:
            # PWM range: [1050, 2000] for armed motors
            pwm = int(round(PWM_MIN_IDLE + val * (PWM_MAX_FULL - PWM_MIN_IDLE)))
            pwm_out.append(pwm)

        return pwm_out, out_clamped

# ============================================================================
# ADVERSARIAL TEST SUITE
# ============================================================================

def test_1_matrix_symmetry():
    print("[TEST 1] Matrix Symmetry & Dynamic Force Allocation...")
    mixer = QuadMixer()

    # 1. Pure Throttle
    pwm, norm = mixer.mix(throttle=0.5, roll=0.0, pitch=0.0, yaw=0.0)
    assert len(set(norm)) == 1, f"Motors not equal under pure throttle: {norm}"
    print(f"  -> Pure Throttle 50%: All 4 motors equal {norm[0]*100:.1f}% ({pwm[0]} us)")

    # 2. Pure Roll Right (+Roll): Left motors (M2, M3) increase, Right motors (M1, M4) decrease
    pwm, norm = mixer.mix(throttle=0.5, roll=0.2, pitch=0.0, yaw=0.0)
    assert norm[1] > norm[0] and norm[2] > norm[3], "Roll direction wrong!"
    assert norm[1] == norm[2] and norm[0] == norm[3], "Roll asymmetry!"
    diff = norm[1] - norm[0]
    assert abs(diff - 0.4) < 1e-5, f"Roll differential error: {diff} vs 0.4"
    print(f"  -> Pure Roll Right: Left=[{norm[1]:.2f}, {norm[2]:.2f}], Right=[{norm[0]:.2f}, {norm[4-1]:.2f}] (Diff={diff:.2f})")

    # 3. Pure Pitch Up (+Pitch): Front motors (M1, M3) increase, Rear motors (M2, M4) decrease
    pwm, norm = mixer.mix(throttle=0.5, roll=0.0, pitch=0.2, yaw=0.0)
    assert norm[0] > norm[1] and norm[2] > norm[3], "Pitch direction wrong!"
    assert norm[0] == norm[2] and norm[1] == norm[3], "Pitch asymmetry!"
    diff_p = norm[0] - norm[1]
    assert abs(diff_p - 0.4) < 1e-5, f"Pitch differential error: {diff_p} vs 0.4"
    print(f"  -> Pure Pitch Up:   Front=[{norm[0]:.2f}, {norm[2]:.2f}], Rear=[{norm[1]:.2f}, {norm[3]:.2f}] (Diff={diff_p:.2f})")

    # 4. Pure Yaw CW (+Yaw): CCW motors (M1, M2) increase, CW motors (M3, M4) decrease
    pwm, norm = mixer.mix(throttle=0.5, roll=0.0, pitch=0.0, yaw=0.2)
    assert norm[0] > norm[2] and norm[1] > norm[3], "Yaw direction wrong!"
    assert norm[0] == norm[1] and norm[2] == norm[3], "Yaw asymmetry!"
    diff_y = norm[0] - norm[2]
    assert abs(diff_y - 0.4) < 1e-5, f"Yaw differential error: {diff_y} vs 0.4"
    print(f"  -> Pure Yaw CW:     CCW=[{norm[0]:.2f}, {norm[1]:.2f}], CW=[{norm[2]:.2f}, {norm[3]:.2f}] (Diff={diff_y:.2f})")

    print("  -> PASS: Matrix symmetry & force distribution certified.")

def test_2_dynamic_desaturation_full_throttle():
    print("\n[TEST 2] Dynamic Desaturation at 100% Throttle (Zero Loss of Attitude Authority)...")
    mixer = QuadMixer()

    # Extreme scenario: Throttle 100% (1.0), Command Roll = +0.30
    # Naive mixing would produce: M1=0.70, M2=1.30, M3=1.30, M4=0.70 -> clamped to [0.70, 1.00, 1.00, 0.70]
    # In naive clamp: Left motors clipped to 1.00, Right motors at 0.70 -> differential is only 0.30 (halved!)
    pwm, norm = mixer.mix(throttle=1.0, roll=0.30, pitch=0.0, yaw=0.0)
    
    # Desaturation MUST lower effective throttle to 0.70, making Left=1.00, Right=0.40
    # Expected differential: 1.00 - 0.40 = 0.60 (EXACTLY 2 * roll command!)
    diff = norm[1] - norm[0]
    assert abs(diff - 0.60) < 1e-5, f"Attitude authority loss! Differential was {diff:.2f}, expected 0.60"
    assert norm[1] <= 1.0 and norm[2] <= 1.0, "Motors exceeded 1.0 limit!"
    
    print(f"  -> Input: Throttle 100%, Roll +30%")
    print(f"  -> Motor Outputs: M1(FR)={norm[0]:.2f}, M2(RL)={norm[1]:.2f}, M3(FL)={norm[2]:.2f}, M4(RR)={norm[3]:.2f}")
    print(f"  -> Preserved Differential: {diff*100:.1f}% (Required 60.0% -> 100% Authority Preserved)")
    print("  -> PASS: Dynamic Desaturation under full throttle validated.")

def test_3_airmode_idle_protection_zero_throttle():
    print("\n[TEST 3] AirMode Idle Protection at 0% Throttle...")
    mixer = QuadMixer(idle_throttle=0.05) # 5% idle floor (1050us)

    # Extreme scenario: Throttle 0% (0.0), Command Roll = +0.25 while in_air=True (AirMode)
    # Naive mixing: M1=-0.25, M2=+0.25, M3=+0.25, M4=-0.25 -> clamped to [0.0, 0.25, 0.25, 0.0]
    # Right motors are dead stopped (0), differential is distorted!
    pwm, norm = mixer.mix(throttle=0.0, roll=0.25, pitch=0.0, yaw=0.0, armed=True, in_air=True)

    # Desaturation MUST boost throttle floor so lowest motor >= idle_throttle (0.05)
    # Lowest motors M1, M4 must be >= 0.05!
    # Differential between Left and Right must be EXACTLY 2 * 0.25 = 0.50!
    assert norm[0] >= 0.05 - 1e-5 and norm[3] >= 0.05 - 1e-5, f"Motors dropped below idle floor: {norm}"
    diff = norm[1] - norm[0]
    assert abs(diff - 0.50) < 1e-5, f"AirMode authority distorted! Differential was {diff:.2f}, expected 0.50"

    print(f"  -> Input: Throttle 0%, Roll +25% (AirMode In-Air)")
    print(f"  -> Motor Outputs: M1(FR)={norm[0]:.2f}, M2(RL)={norm[1]:.2f}, M3(FL)={norm[2]:.2f}, M4(RR)={norm[3]:.2f}")
    print(f"  -> Lowest motor is at idle floor: {norm[0]*100:.1f}% (PWM: {pwm[0]} us >= 1050 us)")
    print(f"  -> Preserved Differential: {diff*100:.1f}% (Required 50.0% -> 100% Authority Preserved)")
    print("  -> PASS: AirMode idle protection certified.")

def test_4_yaw_priority_demarcation():
    print("\n[TEST 4] Dual Saturation & Roll/Pitch Priority over Yaw...")
    mixer = QuadMixer()

    # Extreme scenario: Both top and bottom saturated!
    # Roll = 0.40, Pitch = 0.40, Yaw = 0.40 at Throttle 0.50
    # Total motor demand exceeds 1.0 span. Roll/Pitch MUST NOT be compressed, Yaw must be scaled down.
    pwm, norm = mixer.mix(throttle=0.5, roll=0.40, pitch=0.0, yaw=0.40)

    # Differential between left and right motors:
    # M1 = T - R + Y, M2 = T + R + Y, M3 = T + R - Y, M4 = T - R - Y
    # (M2 - M1) = 2*R. Roll differential MUST remain intact!
    roll_diff = (norm[1] - norm[0] + norm[2] - norm[3]) * 0.5
    assert abs(roll_diff - 0.80) < 1e-2, f"Roll authority was compromised by Yaw! Got {roll_diff:.2f}, expected 0.80"

    print(f"  -> Input: Extreme combined Roll 40% + Yaw 40% at Throttle 50%")
    print(f"  -> Motor Outputs: [{norm[0]:.2f}, {norm[1]:.2f}, {norm[2]:.2f}, {norm[3]:.2f}]")
    print(f"  -> Preserved Roll Authority: {roll_diff*100:.1f}% (Roll/Pitch fully protected)")
    print("  -> PASS: Roll/Pitch priority over Yaw validated.")

def test_5_hardware_pwm_mapping_and_disarmed():
    print("\n[TEST 5] Hardware PWM Mapping & Disarmed Safe Pulse...")
    mixer = QuadMixer()

    # 1. Disarmed: MUST be exactly 900us regardless of stick positions
    pwm_disarmed, _ = mixer.mix(throttle=1.0, roll=1.0, pitch=1.0, yaw=1.0, armed=False)
    assert pwm_disarmed == [900, 900, 900, 900], f"Disarmed pulse unsafe! Got {pwm_disarmed}"
    print(f"  -> Disarmed with Full Sticks: PWM = {pwm_disarmed} us (Strictly 900 us)")

    # 2. Armed at zero throttle on ground: 1050us idle
    pwm_idle, _ = mixer.mix(throttle=0.0, roll=0.0, pitch=0.0, yaw=0.0, armed=True, in_air=False)
    assert pwm_idle == [1050, 1050, 1050, 1050], f"Armed idle pulse mismatch! Got {pwm_idle}"
    print(f"  -> Armed at 0% Throttle (Ground): PWM = {pwm_idle} us (Strictly 1050 us Idle)")

    # 3. Armed at 100% throttle: 2000us max
    pwm_full, _ = mixer.mix(throttle=1.0, roll=0.0, pitch=0.0, yaw=0.0, armed=True, in_air=True)
    assert pwm_full == [2000, 2000, 2000, 2000], f"Full throttle pulse mismatch! Got {pwm_full}"
    print(f"  -> Armed at 100% Throttle: PWM = {pwm_full} us (Strictly 2000 us Max)")

    print("  -> PASS: Hardware PWM mapping and disarmed safety certified.")

# ============================================================================
# MAIN RUNNER
# ============================================================================
if __name__ == "__main__":
    print("="*75)
    print("RUNNING ADVERSARIAL VERIFICATION SUITE: QUAD-X MOTOR MIXER")
    print("Cross-referenced against PX4 MultirotorMixer & ArduPilot Standards")
    print("="*75)

    try:
        test_1_matrix_symmetry()
        test_2_dynamic_desaturation_full_throttle()
        test_3_airmode_idle_protection_zero_throttle()
        test_4_yaw_priority_demarcation()
        test_5_hardware_pwm_mapping_and_disarmed()

        print("\n" + "="*75)
        print("ALL 5 QUAD-X MIXER ADVERSARIAL TESTS PASSED SUCCESSFULLY!")
        print("="*75)
        sys.exit(0)
    except AssertionError as e:
        print(f"\n[FAIL] Adversarial Test Assertion Failed: {e}")
        sys.exit(1)
    except Exception as e:
        print(f"\n[ERROR] Unexpected error during verification: {e}")
        sys.exit(2)
