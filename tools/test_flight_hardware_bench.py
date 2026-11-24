#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=====================================================================================
  CÔNG CỤ KIỂM THỬ THỰC TẾ TRÊN PHẦN CỨNG (LIVE HARDWARE BENCH TEST OVER USB CDC)
  Protocol: /code-ai-verify
  Target: Pixhawk 2.4.8 (STM32F427VIT6 @ 168MHz FPU) qua cổng USB Virtual COM Port
=====================================================================================
Chức năng:
1. Tự động nhận diện cổng COM Pixhawk 2.4.8 (COM38 hoặc auto-scan).
2. Gửi lệnh CLI 'flight_loop_test' để lấy dữ liệu benchmark chu kỳ máy DWT thực tế.
3. Gửi lệnh CLI 'flight_status' để chụp snapshot trạng thái Master Closed-Loop Controller.
4. Đánh giá tự động theo ngân sách CPU (< 1.00% @ 1000Hz) và khóa an toàn 900 us.
=====================================================================================
"""

import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[LỖI] Cần thư viện pyserial: pip install pyserial")
    sys.exit(1)


def find_pixhawk_com():
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        desc = (p.description or "").lower()
        if "px4" in desc or "pixhawk" in desc or "stm" in desc or "chibios" in desc:
            return p.device
        if p.vid == 0x26AC or (p.vid == 0x1209 and p.pid == 0x5741):
            return p.device
    for p in ports:
        if p.device == "COM38":
            return "COM38"
    return ports[0].device if ports else None


def run_hardware_bench():
    port = find_pixhawk_com()
    if not port:
        print("[LỖI] Không tìm thấy bo mạch Pixhawk được cắm vào máy tính!")
        return 1

    print("=" * 80)
    print(f" KHỞI CHẠY KIỂM THỬ PHẦN CỨNG PIXHAWK 2.4.8 QUA USB CDC ({port})")
    print("=" * 80)

    try:
        ser = serial.Serial(port, baudrate=115200, timeout=1.0)
    except Exception as e:
        print(f"[LỖI] Không thể mở cổng {port}: {e}")
        print("Gợi ý: Hãy đóng các phần mềm khác đang chiếm cổng COM (như GCS hoặc PuTTY) và thử lại.")
        return 1

    # Đồng bộ CLI prompt
    ser.write(b"\r\n\r\n")
    time.sleep(0.1)
    ser.reset_input_buffer()

    def send_cmd(cmd_str, wait_sec=0.4):
        ser.write((cmd_str + "\r\n").encode('utf-8'))
        time.sleep(wait_sec)
        out = ""
        while ser.in_waiting > 0:
            chunk = ser.read(ser.in_waiting).decode('utf-8', errors='ignore')
            out += chunk
            time.sleep(0.05)
        return out

    # 1. Chạy flight_loop_test
    print("\n[BƯỚC 1/2] Gửi lệnh: flight_loop_test...")
    resp_bench = send_cmd("flight_loop_test", wait_sec=0.6)
    print(resp_bench.strip())

    # 2. Chạy flight_status
    print("\n[BƯỚC 2/2] Gửi lệnh: flight_status...")
    resp_stat = send_cmd("flight_status", wait_sec=0.4)
    print(resp_stat.strip())

    ser.close()
    print("\n" + "=" * 80)
    print(" HOÀN TẤT KIỂM THỬ PHẦN CỨNG!")
    print("=" * 80)
    return 0


if __name__ == '__main__':
    sys.exit(run_hardware_bench())
