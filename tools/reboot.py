#!/usr/bin/env python3
"""
1-Click Pixhawk Reboot Utility over USB Virtual COM Port.
Sends 'reboot' command to CLI shell on Pixhawk.
"""
import sys
import time
import serial
import serial.tools.list_ports

def find_pixhawk_port():
    for p in serial.tools.list_ports.comports():
        if any(k in (p.description or '') for k in ['STM', 'Virtual', 'PX4', 'ChibiOS']):
            return p.device
    return 'COM38'

def reboot_pixhawk(port=None):
    if port is None:
        port = find_pixhawk_port()
    try:
        ser = serial.Serial(port, 115200, timeout=1.0)
        time.sleep(0.1)
        ser.reset_input_buffer()
        ser.write(b"\r\nreboot\r\n")
        ser.flush()
        time.sleep(0.2)
        ser.close()
        print(f"[OK] Đã gửi lệnh 'reboot' thành công tới Pixhawk qua cổng {port}!")
        return 0
    except Exception as e:
        print(f"[LỖI] Không thể gửi lệnh reboot tới cổng {port}: {e}")
        return 1

if __name__ == "__main__":
    target_port = sys.argv[1] if len(sys.argv) > 1 else None
    sys.exit(reboot_pixhawk(target_port))
