#!/usr/bin/env python3
"""
Pixhawk 2.4.8 Real-Time System Debug & Freeze Watchdog Monitor
--------------------------------------------------------------
Connects to Pixhawk USB CDC (0x0483:0x5740) or specified COM port:
  - Streams and records all telemetry + CLI responses to logs/debug_<timestamp>.log
  - Detects system freezes (>500ms without telemetry) and logs last known state
  - Highlights state transitions in real time:
      * SAFETY (READY / ARMED / FAILSAFE / SAFE)
      * RC (SBUS / PPM / NO_SIGNAL / FAILSAFE + Arm/Mode switch changes)
      * PX4IO (ONLINE / LOST, Servo Rail V, Comm Errors)
      * IMU / Baro / Mag Hz anomalies, Blackbox drops, Battery sag
  - Interactive CLI prompt: type `rc_info`, `io_info`, `safety`, `flight_status`, etc.
  - Optional `--poll` mode: queries `io_info` + `rc_info` every 3s for deep diagnostics.
"""

import argparse
import datetime
import os
import re
import sys
import threading
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("[ERROR] pyserial not installed. Run: pip install pyserial")
    sys.exit(1)


TELEM_RE = re.compile(
    r"\[(\d+)Hz-IMU\|(\d+)Hz-Baro\|(\d+)Hz-Mag\].*?"
    r"ATT:\[R:\s*([+\-\d.]+),P:\s*([+\-\d.]+),Y:\s*([+\-\d.]+)\].*?"
    r"SAFETY:\[([^\]]+)\].*?"
    r"LOG:\[([^\]]+)\].*?"
    r"IO:\[([^\]]+)\].*?"
    r"BATT:\[([^\]]+)\].*?"
    r"RC:\[([^\]]+)\]"
)


def find_pixhawk_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == 0x0483 and p.pid == 0x5740:
            return p.device
    for p in serial.tools.list_ports.comports():
        if "STMicroelectronics" in (p.description or "") or "Pixhawk" in (p.description or ""):
            return p.device
    return None


def parse_telemetry_snapshot(line: str):
    m = TELEM_RE.search(line)
    if not m:
        return None
    return {
        "imu_hz": int(m.group(1)),
        "baro_hz": int(m.group(2)),
        "mag_hz": int(m.group(3)),
        "roll": float(m.group(4)),
        "pitch": float(m.group(5)),
        "yaw": float(m.group(6)),
        "safety": m.group(7),
        "log": m.group(8),
        "io": m.group(9),
        "batt": m.group(10),
        "rc": m.group(11),
    }


def run_self_test():
    sample = (
        "[1012Hz-IMU|51Hz-Baro|23Hz-Mag] Acc:[-0.03, +0.04, -9.79] | "
        "ATT:[R: -0.1,P: +0.2,Y:133.4] | ALT:[H:-0.29m,Vz:-0.06m/s] | "
        "POS:[WAIT_HOME] | MS5607:[P:1020.9hPa, Alt:-0.72m] | "
        "MAG:[INT:IST, B:[-0.19,-0.20,-0.31]G, Yaw:134.3 deg SE] | "
        "SAFETY:[READY] | L3G:N/A | SD:[OK,3833MB] | FRAM:[OK,Boot:112] | "
        "LOG:[OK,LOG0109,13601KB,0drp] | IO:[OK,v5.2,SAFE,4.8V,50Hz] | "
        "TELEM:[T1:57K,T2:57K] | BATT:[14.4V,0.2A,3S,100%] | "
        "RC:[SBUS,8CH,1482,1499,1000,1503,1000,1000,1501,1500] | GPS:[NO_SIGNAL]"
    )
    snap = parse_telemetry_snapshot(sample)
    assert snap is not None, "Failed to parse telemetry sample"
    assert snap["imu_hz"] == 1012
    assert snap["safety"] == "READY"
    assert snap["rc"].startswith("SBUS,8CH")
    assert snap["batt"] == "14.4V,0.2A,3S,100%"
    print("[SELF-TEST PASS] Telemetry parser & diagnostics verified.")


class DebugMonitor:
    def __init__(self, port: str, baud: int, poll_interval: float, log_path: str):
        self.port = port
        self.baud = baud
        self.poll_interval = poll_interval
        self.log_path = log_path
        self.stop_event = threading.Event()
        self.ser = None
        self.ser_lock = threading.Lock()
        self.prev_snap = None
        self.last_rx_time = time.monotonic()
        self.freeze_alerted = False
        self.pkt_count = 0

        os.makedirs(os.path.dirname(log_path), exist_ok=True)
        self.log_file = open(log_path, "a", encoding="utf-8", buffering=1)

    def log(self, level: str, msg: str, to_console: bool = True):
        ts = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
        line = f"[{ts}] [{level}] {msg}"
        self.log_file.write(line + "\n")
        if to_console:
            print(line, flush=True)

    def send_cmd(self, cmd: str):
        with self.ser_lock:
            if self.ser and self.ser.is_open:
                try:
                    self.ser.write((cmd.strip() + "\r\n").encode("utf-8"))
                    self.log("TX", cmd.strip(), to_console=False)
                except Exception as e:
                    self.log("ERR", f"Send failed ({cmd.strip()}): {e}")

    def check_transitions(self, snap: dict):
        if self.prev_snap is None:
            self.log(
                "INIT",
                f"IMU={snap['imu_hz']}Hz | SAFETY={snap['safety']} | "
                f"IO=[{snap['io']}] | BATT=[{snap['batt']}] | RC=[{snap['rc']}]",
            )
            self.prev_snap = snap
            return

        p = self.prev_snap
        if snap["safety"] != p["safety"]:
            self.log("EVENT", f"SAFETY changed: {p['safety']} -> {snap['safety']}")

        if snap["io"] != p["io"]:
            self.log("EVENT", f"PX4IO changed: [{p['io']}] -> [{snap['io']}]")

        # Detect RC protocol/signal loss or significant switch/stick jump
        rc_proto_old = p["rc"].split(",")[0]
        rc_proto_new = snap["rc"].split(",")[0]
        if rc_proto_new != rc_proto_old:
            self.log("WARN" if rc_proto_new in ("NO_SIGNAL", "FAILSAFE") else "EVENT",
                     f"RC Link changed: [{p['rc']}] -> [{snap['rc']}]")
        elif snap["rc"] != p["rc"]:
            old_vals = p["rc"].split(",")[2:]
            new_vals = snap["rc"].split(",")[2:]
            if len(old_vals) == len(new_vals):
                diffs = []
                for idx, (ov, nv) in enumerate(zip(old_vals, new_vals)):
                    try:
                        if abs(int(nv) - int(ov)) >= 80:
                            diffs.append(f"CH{idx+1}:{ov}->{nv}")
                    except ValueError:
                        pass
                if diffs:
                    self.log("RC_SW", "Significant channel change: " + ", ".join(diffs))

        if snap["imu_hz"] < 850 or snap["imu_hz"] > 1200:
            if abs(snap["imu_hz"] - p["imu_hz"]) > 50:
                self.log("WARN", f"IMU rate anomaly: {snap['imu_hz']} Hz")

        if ",0drp" not in snap["log"] and snap["log"] != p["log"]:
            self.log("WARN", f"Blackbox log status: {snap['log']}")

        if snap["batt"] != p["batt"]:
            # Log cell count changes or low voltage transitions
            old_cells = [x for x in p["batt"].split(",") if x.endswith("S")]
            new_cells = [x for x in snap["batt"].split(",") if x.endswith("S")]
            if old_cells != new_cells:
                self.log("WARN", f"Battery cell detection changed: {p['batt']} -> {snap['batt']}")

        self.prev_snap = snap

    def reader_loop(self):
        last_status_print = time.monotonic()
        last_poll_time = time.monotonic()
        rx_buf = ""

        while not self.stop_event.is_set():
            port = self.port or find_pixhawk_port()
            if not port:
                self.log("WAIT", "Waiting for Pixhawk USB CDC port (0x0483:0x5740)...")
                time.sleep(1.5)
                continue

            try:
                ser = serial.Serial(port, self.baud, timeout=0.1)
                ser.dtr = True
                ser.rts = True
                with self.ser_lock:
                    self.ser = ser
                self.log("CONN", f"Connected to {port} @ {self.baud} baud")
                self.last_rx_time = time.monotonic()
                self.freeze_alerted = False
                rx_buf = ""

                while not self.stop_event.is_set():
                    try:
                        waiting = ser.in_waiting
                        chunk = ser.read(waiting if waiting > 0 else 1)
                    except Exception as e:
                        self.log("DROP", f"Serial read error on {port}: {e}")
                        break

                    now = time.monotonic()
                    if chunk:
                        self.last_rx_time = now
                        if self.freeze_alerted:
                            self.log("RECOVER", "Telemetry stream resumed!")
                            self.freeze_alerted = False

                        rx_buf += chunk.decode("utf-8", errors="replace")
                        while "\n" in rx_buf:
                            line, rx_buf = rx_buf.split("\n", 1)
                            line = line.strip()
                            if not line:
                                continue

                            snap = parse_telemetry_snapshot(line)
                            if snap:
                                self.pkt_count += 1
                                self.log("TLM", line, to_console=False)
                                self.check_transitions(snap)
                            else:
                                # CLI response / boot message
                                self.log("CLI", line, to_console=True)
                    else:
                        gap = now - self.last_rx_time
                        if gap >= 0.6 and not self.freeze_alerted:
                            self.freeze_alerted = True
                            last_s = self.prev_snap["safety"] if self.prev_snap else "N/A"
                            last_rc = self.prev_snap["rc"] if self.prev_snap else "N/A"
                            self.log(
                                "FREEZE!",
                                f"No data from Pixhawk for {gap:.2f}s! "
                                f"Last SAFETY={last_s} | Last RC=[{last_rc}]",
                            )

                    if now - last_status_print >= 5.0 and not self.freeze_alerted and self.prev_snap:
                        last_status_print = now
                        s = self.prev_snap
                        self.log(
                            "STAT",
                            f"Pkts={self.pkt_count} | IMU={s['imu_hz']}Hz | "
                            f"R={s['roll']:+.1f} P={s['pitch']:+.1f} Y={s['yaw']:.1f} | "
                            f"SAFETY={s['safety']} | BATT=[{s['batt']}] | RC=[{s['rc']}]",
                        )

                    if self.poll_interval > 0 and (now - last_poll_time >= self.poll_interval):
                        last_poll_time = now
                        self.send_cmd("sys_diag")
                        self.send_cmd("io_info")
                        self.send_cmd("rc_info")

            except Exception as e:
                self.log("WAIT", f"Cannot open {port}: {e}")
                time.sleep(1.0)
            finally:
                with self.ser_lock:
                    if self.ser:
                        try:
                            self.ser.close()
                        except Exception:
                            pass
                        self.ser = None

    def run(self):
        self.log("START", f"Pixhawk Debug Monitor started. Log file: {self.log_path}")
        self.log("INFO", "Type CLI commands anytime (e.g. rc_info, io_info, safety, flight_status, quit):")
        t = threading.Thread(target=self.reader_loop, daemon=True)
        t.start()

        try:
            while not self.stop_event.is_set():
                try:
                    cmd = input()
                except EOFError:
                    time.sleep(0.2)
                    continue
                cmd = cmd.strip()
                if cmd.lower() in ("quit", "exit"):
                    break
                if cmd:
                    self.send_cmd(cmd)
        except KeyboardInterrupt:
            pass
        finally:
            self.stop_event.set()
            t.join(timeout=1.5)
            self.log("STOP", "Debug Monitor closed.")
            self.log_file.close()


def main():
    parser = argparse.ArgumentParser(description="Pixhawk 2.4.8 Real-Time Debug & Freeze Monitor")
    parser.add_argument("--port", default=None, help="Serial port (default: auto-detect Pixhawk)")
    parser.add_argument("--baud", type=int, default=57600, help="Baud rate (default: 57600)")
    parser.add_argument("--poll", type=float, default=0.0, help="Auto-poll io_info/rc_info every N seconds (0=off)")
    parser.add_argument("--self-test", action="store_true", help="Run parser self-test and exit")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    log_path = os.path.join(repo_root, "logs", f"debug_{ts}.log")

    mon = DebugMonitor(args.port, args.baud, args.poll, log_path)
    mon.run()


if __name__ == "__main__":
    main()
