#!/usr/bin/env python3
"""
MASTER ADVERSARIAL VERIFICATION SUITE: LAYER 3 (STATE ESTIMATION & SENSOR FUSION)
Author: Flight Controller Engineering Team
Cross-referenced against PX4 Autopilot & ArduPilot Aviation Standards.

This comprehensive script runs and audits all 7 Milestones of Layer 3:
  1. Milestone 1: Mathematical Foundations & Quaternion (NED/FRD, FPU, Sanity Recovery)
  2. Milestone 2: Pre-processing Digital Filters (PT1, Biquad DF-II, Notch 180Hz, Median 5)
  3. Milestone 3: Mahony SO(3) Attitude AHRS @ 1000Hz (Dual Soft Accel Gate, Seqlock, Bias Clamp)
  4. Milestone 4: Compass & Heading Fusion (TRIAD DCM, Heading-Only Projection, ZOH, Dual-Mag Failover)
  5. Milestone 5: Altitude & Climb Rate Estimation (NED Gravity Removal, 3-State Butterworth, Ground Effect)
  6. Milestone 6: Horizontal Position & Velocity Estimation (WGS-84 Flat Earth int32, 6-State, Delay Ring Buffer, Failsafe)
  7. Milestone 7: Dynamic Safety, 1000Hz Fast Blackbox Logging & GCS Slerp Telemetry
  8. Milestone 8: Multi-Thread Concurrency, Stress Test & Zero Deadlock Audit
"""

import sys
import os
import time
import subprocess

# Ensure tests directory is in sys.path
TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
if TESTS_DIR not in sys.path:
    sys.path.insert(0, TESTS_DIR)

SUITE_MODULES = [
    ("Mục 1: Toán học & Quaternion (test_math_quaternion.py)", "test_math_quaternion.py"),
    ("Mục 2: Bộ lọc số tiền xử lý (test_filters.py)", "test_filters.py"),
    ("Mục 3: AHRS Tư thế Mahony @ 1000Hz (test_mahony_ahrs.py)", "test_mahony_ahrs.py"),
    ("Mục 4: Dung hợp La bàn & Hướng bay (test_heading_fusion.py)", "test_heading_fusion.py"),
    ("Mục 5: Độ cao & Vận tốc leo (test_altitude_kalman.py)", "test_altitude_kalman.py"),
    ("Mục 6: Vị trí phẳng & Vận tốc ngang (test_position_kalman.py)", "test_position_kalman.py"),
    ("Mục 7: An toàn động học & Blackbox (test_dynamic_safety_telemetry.py)", "test_dynamic_safety_telemetry.py"),
    ("Kiểm toán đa luồng: Heading Concurrency (test_concurrency_heading.py)", "test_concurrency_heading.py"),
    ("Kiểm toán đa luồng: Safety & Logging Concurrency (test_concurrency_safety.py)", "test_concurrency_safety.py"),
    ("Kiểm toán toàn hệ thống: System Adversarial Audit (test_system_adversarial_audit.py)", "test_system_adversarial_audit.py"),
]


def run_full_layer3_audit():
    print("=" * 80)
    print("      TOÀN DIỆN KIỂM THỬ ĐỐI KHÁNG TẦNG 3: STATE ESTIMATION & SENSOR FUSION")
    print("           Pixhawk 2.4.8 (STM32F427VIT6 @ 168MHz FPU) / ChibiOS RTOS")
    print("=" * 80)
    print(f"Bắt đầu lúc: {time.strftime('%Y-%m-%d %H:%M:%S')}")
    print(f"Tổng số bộ kiểm thử tích hợp: {len(SUITE_MODULES)}")
    print("-" * 80)

    results = []
    total_start = time.perf_counter()

    for idx, (title, script_name) in enumerate(SUITE_MODULES, 1):
        script_path = os.path.join(TESTS_DIR, script_name)
        print(f"\n[{idx}/{len(SUITE_MODULES)}] ĐANG THỰC THI: {title}...")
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
            print(f"  -> KẾT QUẢ: PASS (Thời gian: {elapsed:.2f}s)")
            results.append((title, "PASS", elapsed, ""))
        else:
            print(f"  -> KẾT QUẢ: FAILED (Thời gian: {elapsed:.2f}s)")
            # Print failure snippet
            lines = proc.stdout.strip().split("\n")
            tail = "\n".join(lines[-10:])
            print("  --- TRÍCH XUẤT LỖI ---")
            print(tail)
            results.append((title, "FAIL", elapsed, tail))

    total_time = time.perf_counter() - total_start

    print("\n" + "=" * 80)
    print("                    BẢNG TỔNG HỢP NGHIỆM THU TẦNG 3")
    print("=" * 80)
    print(f"{'HẠNG MỤC KIỂM THỬ':<65} | {'TRẠNG THÁI':<6} | {'THỜI GIAN':<8}")
    print("-" * 80)
    all_passed = True
    for title, status, elapsed, _ in results:
        status_str = f"\033[92m{status}\033[0m" if status == "PASS" else f"\033[91m{status}\033[0m"
        print(f"{title:<65} | {status:<6} | {elapsed:>6.2f}s")
        if status != "PASS":
            all_passed = False

    print("-" * 80)
    print(f"Tổng thời gian chạy: {total_time:.2f} giây")
    print("=" * 80)

    if all_passed:
        print(">>> CHÚC MỪNG: 100% TẤT CẢ 10 BỘ KIỂM THỬ TẦNG 3 ĐÃ VƯỢT QUA XUẤT SẮC! <<<")
        print("Tầng 3 (State Estimation & Sensor Fusion) hoàn toàn đạt chuẩn hàng không PX4.")
        print("=" * 80)
        return 0
    else:
        print(">>> CẢNH BÁO: CÓ HẠNG MỤC KIỂM THỬ KHÔNG ĐẠT YÊU CẦU! <<<")
        print("=" * 80)
        return 1


if __name__ == "__main__":
    sys.exit(run_full_layer3_audit())
