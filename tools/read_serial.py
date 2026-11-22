#!/usr/bin/env python3
"""
Interactive Serial Terminal & Monitor for Pixhawk USB CDC (COM38)
Supports both telemetry viewing and live Mini-CLI interactive commands.
"""
import sys
import time
import threading

try:
    import serial
except ImportError:
    print("[ERROR] pyserial is required. Install with: pip install pyserial")
    sys.exit(1)

def reader_thread(ser, stop_event):
    while not stop_event.is_set():
        try:
            line = ser.readline()
            if line:
                try:
                    text = line.decode('utf-8', errors='replace')
                    print(text, end='', flush=True)
                except Exception:
                    pass
        except Exception:
            break

def main():
    port = "COM38"
    cmd_to_send = None

    args = sys.argv[1:]
    if len(args) >= 1 and args[0].upper().startswith("COM"):
        port = args[0]
        if len(args) >= 2:
            cmd_to_send = " ".join(args[1:])
    elif len(args) >= 1:
        cmd_to_send = " ".join(args)

    print(f"Connecting to {port} @ 115200...")
    try:
        ser = serial.Serial(port, 115200, timeout=0.1)
    except Exception as e:
        print(f"[ERROR] Could not open {port}: {e}")
        return

    print(f"[OK] Connected to {port}!")
    print("------------------------------------------------------------")
    print("  Type any Mini-CLI command (e.g. io_info, help, safety_off)")
    print("  and press Enter to send to Pixhawk. Press Ctrl+C to exit.")
    print("------------------------------------------------------------\n")

    stop_event = threading.Event()
    t = threading.Thread(target=reader_thread, args=(ser, stop_event), daemon=True)
    t.start()

    time.sleep(0.3)

    # If user provided a command on the command line, send it immediately
    if cmd_to_send:
        print(f"\n[CLI -> Pixhawk]: {cmd_to_send}")
        ser.write((cmd_to_send + "\r\n").encode())
        time.sleep(1.0)

    try:
        while True:
            try:
                user_input = input()
                if user_input.strip():
                    ser.write((user_input.strip() + "\r\n").encode())
            except EOFError:
                break
    except KeyboardInterrupt:
        print("\n[Exiting...]")
    finally:
        stop_event.set()
        ser.close()

if __name__ == "__main__":
    main()
