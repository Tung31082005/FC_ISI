#!/usr/bin/env python3
"""
Simple Serial Monitor for Pixhawk USB CDC (COM38)
"""
import sys
import serial
import serial.tools.list_ports

def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM38"
    baud = 115200

    print(f"Connecting to {port} @ {baud}...")
    try:
        ser = serial.Serial(port, baud, timeout=1.0)
        print(f"[OK] Connected to {port}! Press Ctrl+C to exit.\n")
        while True:
            line = ser.readline()
            if line:
                try:
                    print(line.decode('utf-8', errors='replace'), end='', flush=True)
                except Exception:
                    print(line)
    except Exception as e:
        print(f"[ERROR] Could not open {port}: {e}")

if __name__ == "__main__":
    main()
