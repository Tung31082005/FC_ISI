#!/usr/bin/env python3
"""
MASTER SYSTEM-WIDE ADVERSARIAL AUDIT RUNNER
Flight Controller Architecture: Layers 1 to 4 Complete Verification
Author: Flight Controller Engineering & Quality Assurance Team
Cross-referenced against:
  - PX4 Autopilot v1.14+ (mc_att_control, mc_rate_control, position_estimator_inav)
  - ArduPilot AP_InertialNav & AC_AttitudeControl
  - ChibiOS 21.11.x RTOS Concurrency Standards

This master runner executes every single test module across the entire codebase:
  [LAYER 3 - ESTIMATION]
    1. test_math_quaternion.py           : 3D kinematics, VSQRT FPU, sanity recovery
    2. test_filters.py                   : PT1, Notch 180Hz, Biquad DF-II 30Hz, Median 5
    3. test_mahony_ahrs.py               : 1000Hz Mahony AHRS, Seqlock, soft gating
    4. test_heading_fusion.py            : Compass heading-only projection, ZOH, Mag gate
    5. test_altitude_kalman.py           : 3-State altitude filter, NED gravity, Ground effect
    6. test_position_kalman.py           : 6-State horizontal filter, WGS84, GPS delay buffer
    7. test_dynamic_safety_telemetry.py  : Crash debounce 500ms, Blackbox 1000Hz, Slerp 60FPS
  [LAYER 4 - CONTROL]
    8. test_pid_controller.py            : Aviation PID, anti-windup clamping, derivative on measurement
    9. test_rate_controller.py           : 1000Hz 3-axis rate loop, ground freeze, torque saturation
  [CONCURRENCY & INTEGRATION]
   10. test_concurrency_heading.py       : 1000Hz IMU vs 50Hz Mag thread-safety & ZOH
   11. test_concurrency_safety.py        : 1000Hz IMU vs 50Hz Safety, Logger DMA & Telemetry
   12. test_system_adversarial_audit.py  : Global system-wide adversarial stress audit
"""

import sys
import os
import time
import subprocess

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))

ALL_TEST_MODULES = [
    ("Tầng 3.1: Toán học & Quaternion", "test_math_quaternion.py"),
    ("Tầng 3.2: Bộ lọc số tiền xử lý", "test_filters.py"),
    ("Tầng 3.3: Ước lượng tư thế Mahony AHRS", "test_mahony_ahrs.py"),
    ("Tầng 3.4: Dung hợp La bàn & Khóa hướng", "test_heading_fusion.py"),
    ("Tầng 3.5: Ước lượng độ cao & Vận tốc leo", "test_altitude_kalman.py"),
    ("Tầng 3.6: Ước lượng vị trí ngang NED & GPS", "test_position_kalman.py"),
    ("Tầng 3.7: An toàn động học & Blackbox", "test_dynamic_safety_telemetry.py"),
    ("Tầng 4.1: Thuật toán PID Nâng Cao Anti-Windup", "test_pid_controller.py"),
    ("Tầng 4.2: Rate Controller Vòng Trong @ 1000Hz", "test_rate_controller.py"),
    ("Tầng 4.3: Attitude Controller Vòng Ngoài @ 250Hz", "test_attitude_controller.py"),
    ("Tầng 4.4: Quad-X Mixer & Dynamic Desaturation", "test_quad_mixer.py"),
    ("Tầng 4.5: Altitude Hold Controller @ 50Hz", "test_alt_hold_controller.py"),
    ("Giai đoạn 4.B: Master Closed-Loop Flight Controller", "test_flight_controller_loop.py"),
    ("Giai đoạn 4.B: Kiểm định Đối kháng Chuyên sâu (/code-ai-verify)", "test_flight_controller_adversarial_verify.py"),
    ("Đa luồng Concurrency: Heading Fusion", "test_concurrency_heading.py"),
    ("Đa luồng Concurrency: Safety & Logger DMA", "test_concurrency_safety.py"),
    ("Thẩm định: Yaw Decoupling & Dual-Mag Failover", "test_yaw_drift_and_mag_fallback_verify.py"),
    ("Toàn hệ thống: System Adversarial Stress Audit", "test_system_adversarial_audit.py"),
]


def run_master_audit():
    print("=" * 85)
    print("      HỆ THỐNG KIỂM TOÁN ĐỐI KHÁNG TOÀN DIỆN HỆ THỐNG BAY (FULL SYSTEM AUDIT)")
    print("           Pixhawk 2.4.8 (STM32F427VIT6 @ 168MHz FPU) / ChibiOS 21.11.x")
    print("=" * 85)
    print(f"Bắt đầu lúc: {time.strftime('%Y-%m-%d %H:%M:%S')}")
    print(f"Tổng số bộ kiểm thử hệ thống: {len(ALL_TEST_MODULES)}")
    print("-" * 85)

    results = []
    total_start = time.perf_counter()

    for idx, (title, script_name) in enumerate(ALL_TEST_MODULES, 1):
        script_path = os.path.join(TESTS_DIR, script_name)
        print(f"[{idx:02d}/{len(ALL_TEST_MODULES):02d}] THẨM ĐỊNH: {title} ({script_name})...")
        t0 = time.perf_counter()

        proc = subprocess.run(
            [sys.executable, script_path],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding='utf-8',
            errors='replace'
        )
        elapsed = time.perf_counter() - t0

        if proc.returncode == 0:
            print(f"      -> KẾT QUẢ: PASS (Thời gian: {elapsed:.2f}s)")
            results.append((title, script_name, "PASS", elapsed, ""))
        else:
            print(f"      -> KẾT QUẢ: FAILED (Thời gian: {elapsed:.2f}s)")
            lines = proc.stdout.strip().split("\n")
            tail = "\n".join(lines[-10:])
            print("      --- CHI TIẾT LỖI ---")
            print(tail)
            results.append((title, script_name, "FAIL", elapsed, tail))

    total_time = time.perf_counter() - total_start

    print("\n" + "=" * 85)
    print("                   BẢNG TỔNG HỢP KIỂM TOÁN HỆ THỐNG (AUDIT SCORECARD)")
    print("=" * 85)
    print(f"{'HẠNG MỤC KIỂM TOÁN':<45} | {'FILE SCRIPT':<30} | {'KẾT QUẢ':<7} | {'THỜI GIAN':<7}")
    print("-" * 85)
    all_passed = True
    for title, script, status, elapsed, _ in results:
        status_str = "PASS" if status == "PASS" else "FAIL"
        print(f"{title:<45} | {script:<30} | {status_str:<7} | {elapsed:>5.2f}s")
        if status != "PASS":
            all_passed = False

    print("-" * 85)
    print(f"Tổng thời gian kiểm toán: {total_time:.2f} giây")
    print("=" * 85)

    if all_passed:
        print(f">>> CHỨNG CHỈ KIỂM TOÁN: 100% TẤT CẢ {len(ALL_TEST_MODULES)} BỘ KIỂM THỬ HỆ THỐNG ĐẠT CHUẨN XUẤT SẮC! <<<")
        print("Hệ thống bay đáp ứng đầy đủ các tiêu chuẩn an toàn, toán học và thời gian thực.")
        print("=" * 85)
        return 0
    else:
        print(">>> CẢNH BÁO: PHÁT HIỆN HẠNG MỤC LỖI TRONG HỆ THỐNG! <<<")
        print("=" * 85)
        return 1


if __name__ == "__main__":
    sys.exit(run_master_audit())
