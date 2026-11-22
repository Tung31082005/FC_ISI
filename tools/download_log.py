#!/usr/bin/env python3
"""
Pixhawk 2.4.8 High-Speed USB Log Downloader & Inspector.
Streams flight logs directly from MicroSD over USB CDC without unplugging the card.

Usage:
    python tools/download_log.py COM38 --list
    python tools/download_log.py COM38 LOG0001.BIN
    python tools/download_log.py COM38 LOG0001.BIN -o my_flight.bin
    python tools/download_log.py COM38 --info
"""

import sys
import os
import time
import argparse
import serial

# Ensure both script directory and project root are on sys.path
SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(SCRIPT_DIR)
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)
if PROJECT_DIR not in sys.path:
    sys.path.insert(0, PROJECT_DIR)

try:
    from parse_blackbox import parse_blackbox
except ImportError:
    from tools.parse_blackbox import parse_blackbox

def send_and_read_text(ser, cmd, timeout=2.0):
    """Sends a text CLI command and prints the response until settled."""
    ser.reset_input_buffer()
    ser.write((cmd + "\r\n").encode("utf-8"))
    ser.flush()

    start = time.time()
    lines = []
    while time.time() - start < timeout:
        line = ser.readline()
        if line:
            text = line.decode("utf-8", errors="replace")
            print(text, end="")
            lines.append(text)
            start = time.time()  # Reset timeout on incoming data
    return lines

def download_log_file(ser, log_name, output_path=None):
    """Requests a log_dump and streams binary bytes directly into a local file."""
    if output_path is None:
        base = os.path.basename(log_name)
        if not base.upper().endswith(".BIN"):
            base += ".BIN"
        output_path = base

    ser.reset_input_buffer()
    cmd = f"log_dump {log_name}\r\n"
    ser.write(cmd.encode("utf-8"))
    ser.flush()

    print(f"[*] Requesting '{log_name}' from Pixhawk...")

    # Step 1: Wait for START_DUMP marker
    start_time = time.time()
    file_size = 0
    full_path = ""
    header_found = False

    while time.time() - start_time < 5.0:
        line = ser.readline()
        if not line:
            continue
        text = line.decode("utf-8", errors="replace").strip()
        if text.startswith(">>>START_DUMP:"):
            # Format: >>>START_DUMP:/LOGS/LOG0001.BIN:40960<<<
            parts = text.replace(">>>START_DUMP:", "").replace("<<<", "").split(":")
            if len(parts) >= 2:
                full_path = parts[0]
                file_size = int(parts[1])
                header_found = True
                break
        elif "[ERROR]" in text:
            print(f"[-] {text}")
            return False

    if not header_found:
        print("[-] Failed to initiate file dump (Timeout waiting for START marker).")
        return False

    print(f"[+] Found remote file: {full_path} ({file_size:,} bytes)")
    print(f"[*] Streaming binary payload into '{output_path}'...")

    # Step 2: Read exact file_size bytes
    received = bytearray()
    t_start = time.time()
    last_print = 0

    while len(received) < file_size:
        chunk = ser.read(min(4096, file_size - len(received)))
        if chunk:
            received.extend(chunk)
            now = time.time()
            if now - last_print > 0.2 or len(received) == file_size:
                pct = (len(received) / file_size) * 100.0
                elapsed = now - t_start
                rate_kbps = (len(received) / 1024.0) / elapsed if elapsed > 0 else 0
                print(f"\r    [{pct:5.1f}%] {len(received):,}/{file_size:,} bytes ({rate_kbps:.1f} KB/s)", end="", flush=True)
                last_print = now
        else:
            if time.time() - t_start > 15.0:
                print("\n[-] Timeout during binary stream transfer.")
                return False

    total_time = time.time() - t_start
    avg_speed = (file_size / 1024.0) / total_time if total_time > 0 else 0
    print(f"\n[+] Transfer complete in {total_time:.2f}s (Average Speed: {avg_speed:.1f} KB/s)!")

    # Step 3: Consume trailing END_DUMP marker
    ser.timeout = 1.0
    end_marker = ser.readline().decode("utf-8", errors="replace").strip()

    # Step 4: Write to file
    with open(output_path, "wb") as f:
        f.write(received)

    print(f"[+] Saved: {output_path} ({len(received):,} bytes)")

    # Step 5: Automatically parse into CSV
    print("\n[*] Automatically parsing flight log...")
    csv_path = os.path.splitext(output_path)[0] + ".csv"
    parse_blackbox(output_path, csv_path)

    return True

def main():
    parser = argparse.ArgumentParser(description="Pixhawk 2.4.8 USB MicroSD Log Downloader")
    parser.add_argument("port", help="Serial port (e.g. COM38)")
    parser.add_argument("filename", nargs="?", help="Log file name to download (e.g. LOG0001.BIN)")
    parser.add_argument("-o", "--output", help="Optional output local file path")
    parser.add_argument("--list", action="store_true", help="List all logs in /LOGS/")
    parser.add_argument("--info", action="store_true", help="Show MicroSD card details")
    args = parser.parse_args()

    print(f"Connecting to {args.port} @ 115200...")
    try:
        ser = serial.Serial(args.port, 115200, timeout=0.5)
    except Exception as e:
        print(f"[ERROR] Could not open {args.port}: {e}")
        sys.exit(1)

    time.sleep(0.1)

    if args.list:
        send_and_read_text(ser, "log_list", timeout=3.0)
    elif args.info:
        send_and_read_text(ser, "sd_info", timeout=2.0)
    elif args.filename:
        download_log_file(ser, args.filename, args.output)
    else:
        # Default: show help
        send_and_read_text(ser, "help", timeout=2.0)

    ser.close()

if __name__ == "__main__":
    main()
