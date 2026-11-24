#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ADVERSARIAL VERIFICATION SUITE: MASTER CLOSED-LOOP FLIGHT CONTROLLER
Phase 4.B - Layer 4: Master Flight Loop Integration
Cross-referenced directly against PX4 mc_att_control & mc_pos_control

Testing 5 Critical Flight Loop Scenarios:
1. Disarmed Safety Over-Ride: Full sticks + Armed=False -> All 4 motors strictly 900 us.
2. Armed Idle Floor: Armed=True, Throttle=0.0 -> All 4 motors spin at 1050 us idle.
3. Hand-Tilt Roll Reaction: Left tilt (-20 deg) -> Left motors (M2, M3) spin UP, Right motors (M1, M4) spin DOWN.
4. Hand-Tilt Pitch Reaction: Nose down (-20 deg) -> Front motors (M1, M3) spin UP, Rear motors (M2, M4) spin DOWN.
5. Mode Switch Integration: Stabilize (Manual Throttle) vs Alt-Hold (Auto Throttle Deadband).
"""

import sys
import math
import os

# Import modules from the same tests directory
TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
if TESTS_DIR not in sys.path:
    sys.path.insert(0, TESTS_DIR)

from test_quad_mixer import QuadMixer, PWM_DISARMED, PWM_MIN_IDLE, PWM_MAX_FULL
from test_alt_hold_controller import AltitudeController

PWM_IDLE = PWM_MIN_IDLE
PWM_MAX = PWM_MAX_FULL


class MockFlightController:
    """
    Python simulation of firmware/src/control/flight_controller.c
    """
    def __init__(self):
        self.mixer = QuadMixer()
        self.alt_ctrl = AltitudeController(t_hover=0.45)
        self.max_tilt_rad = 35.0 * math.pi / 180.0
        self.p_angle = 6.5 # Attitude P gain
        self.mode = "STABILIZE"
        self.target_yaw_rad = 0.0

    def update_outer_loop(self, stick_roll, stick_pitch, stick_yaw, stick_throttle,
                          mode_switch, current_roll_rad, current_pitch_rad, current_yaw_rad,
                          current_height_m, current_climb_ms, is_armed, dt=0.02):
        """Outer loop @ 50Hz"""
        if mode_switch == 0:
            self.mode = "STABILIZE"
        elif mode_switch == 1:
            self.mode = "ALT_HOLD"
        else:
            self.mode = "ACRO"

        if not is_armed:
            return {'rate_sp': [0.0, 0.0, 0.0], 'thrust': 0.0, 'is_armed': False, 'in_air': False}

        in_air = is_armed and (stick_throttle > 0.15 or current_height_m > 0.30)

        # Target angles
        target_roll = stick_roll * self.max_tilt_rad
        target_pitch = stick_pitch * self.max_tilt_rad
        target_yaw = current_yaw_rad + stick_yaw * (180.0 * math.pi / 180.0) * dt

        # Angle P loop -> Rate Setpoint
        err_roll = target_roll - current_roll_rad
        err_pitch = target_pitch - current_pitch_rad
        err_yaw = target_yaw - current_yaw_rad

        rate_sp_roll = self.p_angle * err_roll
        rate_sp_pitch = self.p_angle * err_pitch
        rate_sp_yaw = 3.5 * err_yaw

        # Throttle / Thrust
        if self.mode == "ALT_HOLD":
            tilt_cos = math.cos(current_roll_rad) * math.cos(current_pitch_rad)
            out_alt = self.alt_ctrl.update(stick_throttle, current_height_m, current_climb_ms,
                                           tilt_cos, in_air, dt)
            thrust = out_alt['thrust_eff']
        else:
            thrust = stick_throttle

        return {
            'rate_sp': [rate_sp_roll, rate_sp_pitch, rate_sp_yaw],
            'thrust': thrust,
            'is_armed': is_armed,
            'in_air': in_air
        }

    def update_fast_loop(self, outer_cmd, current_gyro_rad_s, dt=0.001):
        """Fast loop @ 1000Hz: Rate PID -> Mixer -> PWM"""
        if not outer_cmd['is_armed']:
            return [PWM_DISARMED, PWM_DISARMED, PWM_DISARMED, PWM_DISARMED]

        rate_sp = outer_cmd['rate_sp']
        in_air = outer_cmd['in_air']
        thrust = outer_cmd['thrust']

        # Simplified rate PID P-term for test dynamics
        torque_roll = 0.20 * (rate_sp[0] - current_gyro_rad_s[0])
        torque_pitch = 0.20 * (rate_sp[1] - current_gyro_rad_s[1])
        torque_yaw = 0.30 * (rate_sp[2] - current_gyro_rad_s[2])

        # Clamp torque
        torque_roll = max(-1.0, min(1.0, torque_roll))
        torque_pitch = max(-1.0, min(1.0, torque_pitch))
        torque_yaw = max(-1.0, min(1.0, torque_yaw))

        pwm_out, _ = self.mixer.mix(thrust, torque_roll, torque_pitch, torque_yaw,
                                    outer_cmd['is_armed'], in_air)
        return pwm_out


# ============================================================================
# 5 ADVERSARIAL TEST CASES
# ============================================================================

def test_disarmed_safety_lock():
    """TEST 1: Disarmed Safety Lock - Zero Pulse Over-Ride"""
    print("[TEST 1/5] Thẩm định Khóa An Toàn Disarmed (Strictly 900 us)...")
    fc = MockFlightController()

    # Full sticks in every direction, but is_armed = False
    outer = fc.update_outer_loop(stick_roll=1.0, stick_pitch=1.0, stick_yaw=1.0, stick_throttle=1.0,
                                 mode_switch=0, current_roll_rad=0.0, current_pitch_rad=0.0, current_yaw_rad=0.0,
                                 current_height_m=0.0, current_climb_ms=0.0, is_armed=False)
    pwm = fc.update_fast_loop(outer, [0.0, 0.0, 0.0])

    for i, p in enumerate(pwm):
        assert p == PWM_DISARMED, f"Motor M{i+1} must be strictly 900 us when disarmed, got {p}"
    print("  -> PASS: Khi Disarmed, mọi cần gạt đều bị vô hiệu, 4 động cơ khóa cứng 900us.")


def test_armed_idle_floor():
    """TEST 2: Armed Idle Floor Spool-Up"""
    print("[TEST 2/5] Thẩm định Mức Ga Idle Khi Armed (Strictly 1050 us)...")
    fc = MockFlightController()

    # Armed, zero throttle, flat level
    outer = fc.update_outer_loop(stick_roll=0.0, stick_pitch=0.0, stick_yaw=0.0, stick_throttle=0.0,
                                 mode_switch=0, current_roll_rad=0.0, current_pitch_rad=0.0, current_yaw_rad=0.0,
                                 current_height_m=0.0, current_climb_ms=0.0, is_armed=True)
    pwm = fc.update_fast_loop(outer, [0.0, 0.0, 0.0])

    for i, p in enumerate(pwm):
        assert p == PWM_IDLE, f"Motor M{i+1} must be at idle 1050 us when armed, got {p}"
    print("  -> PASS: Khi Armed và ga 0, cả 4 động cơ quay đều tại sàn ga Idle 1050us.")


def test_hand_tilt_roll_reaction():
    """TEST 3: Hand-Tilt Roll Reaction (Left Tilt -> Left Motors Spin UP)"""
    print("[TEST 3/5] Thẩm định Phản Hồi Tự Cân Bằng Nghiêng Trái (Hand-Tilt Left)...")
    fc = MockFlightController()

    # Armed, 25% cruise throttle, tilt 20 deg LEFT (roll = -20 deg = -0.349 rad)
    # Neutral sticks (hands off)
    tilt_left = -20.0 * math.pi / 180.0
    outer = fc.update_outer_loop(stick_roll=0.0, stick_pitch=0.0, stick_yaw=0.0, stick_throttle=0.25,
                                 mode_switch=0, current_roll_rad=tilt_left, current_pitch_rad=0.0, current_yaw_rad=0.0,
                                 current_height_m=0.0, current_climb_ms=0.0, is_armed=True)
    pwm = fc.update_fast_loop(outer, [0.0, 0.0, 0.0])

    # Motor layout:
    # M1: Front Right (Right)
    # M2: Rear Left   (Left)
    # M3: Front Left  (Left)
    # M4: Rear Right  (Right)
    left_motors_avg = (pwm[1] + pwm[2]) / 2.0
    right_motors_avg = (pwm[0] + pwm[3]) / 2.0

    print(f"       PWM: M1(FR)={pwm[0]}, M2(RL)={pwm[1]}, M3(FL)={pwm[2]}, M4(RR)={pwm[3]} us")
    assert left_motors_avg > right_motors_avg + 50, \
        f"Left motors ({left_motors_avg}us) must spin faster than right ({right_motors_avg}us) to counter left tilt!"
    print("  -> PASS: Nghiêng Trái (-20°) -> 2 motor Bên Trái (FL/RL) tự động tăng ga đẩy cánh máy bay thăng bằng!")


def test_hand_tilt_pitch_reaction():
    """TEST 4: Hand-Tilt Pitch Reaction (Nose Down -> Front Motors Spin UP)"""
    print("[TEST 4/5] Thẩm định Phản Hồi Tự Cân Bằng Chúc Mũi Xuống (Hand-Tilt Nose Down)...")
    fc = MockFlightController()

    # Armed, 25% cruise throttle, tilt 20 deg NOSE DOWN (pitch = -20 deg = -0.349 rad)
    # Neutral sticks
    pitch_down = -20.0 * math.pi / 180.0
    outer = fc.update_outer_loop(stick_roll=0.0, stick_pitch=0.0, stick_yaw=0.0, stick_throttle=0.25,
                                 mode_switch=0, current_roll_rad=0.0, current_pitch_rad=pitch_down, current_yaw_rad=0.0,
                                 current_height_m=0.0, current_climb_ms=0.0, is_armed=True)
    pwm = fc.update_fast_loop(outer, [0.0, 0.0, 0.0])

    # Motor layout:
    # M1: Front Right (Front)
    # M2: Rear Left   (Rear)
    # M3: Front Left  (Front)
    # M4: Rear Right  (Rear)
    front_motors_avg = (pwm[0] + pwm[2]) / 2.0
    rear_motors_avg = (pwm[1] + pwm[3]) / 2.0

    print(f"       PWM: M1(FR)={pwm[0]}, M2(RL)={pwm[1]}, M3(FL)={pwm[2]}, M4(RR)={pwm[3]} us")
    assert front_motors_avg > rear_motors_avg + 50, \
        f"Front motors ({front_motors_avg}us) must spin faster than rear ({rear_motors_avg}us) to pull nose up!"
    print("  -> PASS: Chúc Mũi (-20°) -> 2 motor Phía Trước (FL/FR) tự động tăng ga đẩy mũi ngẩng lên!")


def test_altitude_hold_mode_switch():
    """TEST 5: Flight Mode Switch Integration (Stabilize vs Alt-Hold)"""
    print("[TEST 5/5] Thẩm định Chuyển Đổi Chế Độ Bay (Stabilize vs Alt-Hold)...")
    fc = MockFlightController()

    # 1. Stabilize mode: 0% throttle -> thrust = 0.0
    outer_stab = fc.update_outer_loop(stick_roll=0.0, stick_pitch=0.0, stick_yaw=0.0, stick_throttle=0.0,
                                      mode_switch=0, current_roll_rad=0.0, current_pitch_rad=0.0, current_yaw_rad=0.0,
                                      current_height_m=5.0, current_climb_ms=0.0, is_armed=True)
    assert outer_stab['thrust'] == 0.0, "In Stabilize, 0% throttle must give 0.0 thrust"

    # 2. Alt-Hold mode: 50% throttle (deadband) while at 5.0m -> Auto hover thrust ~0.45
    fc.alt_ctrl.reset(current_height_m=5.0)
    outer_alt = fc.update_outer_loop(stick_roll=0.0, stick_pitch=0.0, stick_yaw=0.0, stick_throttle=0.50,
                                     mode_switch=1, current_roll_rad=0.0, current_pitch_rad=0.0, current_yaw_rad=0.0,
                                     current_height_m=5.0, current_climb_ms=0.0, is_armed=True)
    assert abs(outer_alt['thrust'] - 0.45) < 0.05, f"In Alt-Hold, center stick must give hover thrust ~0.45, got {outer_alt['thrust']}"
    print(f"  -> PASS: Chuyển đổi chính xác: Stabilize ga tay = {outer_stab['thrust']:.2f}, Alt-Hold ga tự động = {outer_alt['thrust']:.2f}.")


def main():
    print("=" * 75)
    print(" KIỂM THỬ ĐỐI KHÁNG GIAI ĐOẠN 4.B: MASTER CLOSED-LOOP FLIGHT CONTROLLER")
    print(" Chuẩn PX4 mc_att_control & mc_pos_control (Stabilize & Alt-Hold)")
    print("=" * 75)

    test_disarmed_safety_lock()
    test_armed_idle_floor()
    test_hand_tilt_roll_reaction()
    test_hand_tilt_pitch_reaction()
    test_altitude_hold_mode_switch()

    print("=" * 75)
    print(">>> KẾT QUẢ: 5/5 BÀI TEST ĐỐI KHÁNG ĐẠT CHUẨN XUẤT SẮC! <<<")
    print("=" * 75)
    return 0


if __name__ == '__main__':
    sys.exit(main())
