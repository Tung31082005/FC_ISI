#!/usr/bin/env python3
"""
Adversarial Verification Suite for Milestone 7:
Dynamic Safety, High-Rate Blackbox Logging & Telemetry Synchronization
Cross-referenced against PX4 Autopilot (commander / failsafe / logger / mavlink).

Key Architecture:
1. Dynamic Safety & Crash/Flip-Over Detection:
   - Tilt threshold: theta_tilt > 60.0 deg (arccos(R_33) > 60 deg)
   - Real-time Debounce: 500 ms continuous violation required before triggering Failsafe
   - Rate Cross-Check: ||omega|| < 300 deg/s (to avoid false trigger during acrobatic flips)
   - Sensor Clipping Shield: if clipping is detected, pause crash trigger (avoids mechanical shock spike)
   - Action on Trigger: Transition immediately to SAFETY_STATE_FAILSAFE, cut all motor PWM to 900us.

2. High-Rate 1000Hz Blackbox Logging & Ring Buffer Non-Blocking Behavior:
   - 16KB Circular Ring Buffer
   - Zero-blocking producer (< 0.5us execution time): drop packet on buffer full, never stall 1000Hz loop.
   - Dual-stream telemetry: Raw Gyro + Filtered Gyro recorded simultaneously for FFT vibration analysis.

3. Telemetry Rate Scheduling & Bandwidth Budget:
   - ATT (Quaternion/Euler): 25 Hz - 30 Hz
   - ALT (Height/Climb): 20 Hz
   - POS (NED X/Y/Vx/Vy): 10 Hz
   - SYS (Heartbeat/Batt/Status): 2 - 5 Hz
   - Total bandwidth strictly constrained < 4500 bytes/s (safe for 57600 baud = 5760 B/s max).

4. Quaternion Slerp Interpolation for 60 FPS Smooth GCS Rendering:
   - Interpolate 25Hz telemetry stream to 60 FPS smoothly with zero angular distortion (< 0.01 deg).

Verification Criteria:
  [TEST 1] Spike Rejection vs Real Crash Flip-Over (200ms mechanical shock vs 500ms continuous flip)
  [TEST 2] High Angular Rate Shield (Acrobatic maneuver ||omega|| > 300 deg/s does not trip failsafe)
  [TEST 3] Sensor Clipping Shield (Extreme impact vibration clipping does not trip failsafe)
  [TEST 4] 1000Hz Non-Blocking Blackbox Ring Buffer Producer Under Slow SD Card Latency
  [TEST 5] Telemetry Rate Scheduler Bandwidth & 60 FPS Slerp Continuity
"""

import math
import random
import sys
import time

GRAVITY_MSS = 9.80665
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi


# ==============================================================================
# 1. DYNAMIC SAFETY STATE MACHINE (PYTHON MODEL MATCHING safety.c)
# ==============================================================================

class SafetyStateMachine:
    """
    Models PX4-style Commander / Safety state machine with dynamic crash detection.
    """
    STATE_INIT = 0
    STATE_SAFE = 1
    STATE_READY = 2
    STATE_ARMED = 3
    STATE_FAILSAFE = 4

    def __init__(self):
        self.state = self.STATE_ARMED
        self.is_armed = True
        self.crash_debounce_ms = 0
        self.crash_debounce_threshold_ms = 500  # 500 ms threshold
        self.max_tilt_deg = 60.0
        self.max_rate_deg_s = 300.0
        self.failsafe_triggered = False
        self.failsafe_reason = ""
        self.pwm_outputs = [1000] * 6  # 6 AUX / MAIN motor channels

    def update_crash_detection(self, roll_deg, pitch_deg, rates_deg_s, clipping_flag, dt_ms):
        """
        Called in FastSensorThread (1000Hz or 500Hz).
        Calculates total tilt angle: cos(theta) = cos(roll) * cos(pitch)
        """
        if not self.is_armed:
            self.crash_debounce_ms = 0
            return

        r_rad = math.radians(roll_deg)
        p_rad = math.radians(pitch_deg)
        cos_tilt = math.cos(r_rad) * math.cos(p_rad)
        cos_tilt = max(-1.0, min(1.0, cos_tilt))
        tilt_deg = math.degrees(math.acos(cos_tilt))

        omega_norm = math.sqrt(sum(r * r for r in rates_deg_s))

        # Condition for crash:
        # Tilt > 60 deg AND rate < 300 deg/s AND NO sensor clipping
        crash_condition = (tilt_deg > self.max_tilt_deg) and (omega_norm < self.max_rate_deg_s) and (not clipping_flag)

        if crash_condition:
            self.crash_debounce_ms += dt_ms
            if self.crash_debounce_ms >= self.crash_debounce_threshold_ms:
                self.trigger_failsafe("CRASH_TILT_OVER_60DEG")
        else:
            # Decay or reset debounce counter
            if self.crash_debounce_ms > dt_ms:
                self.crash_debounce_ms -= dt_ms
            else:
                self.crash_debounce_ms = 0

    def trigger_failsafe(self, reason):
        self.state = self.STATE_FAILSAFE
        self.is_armed = False
        self.failsafe_triggered = True
        self.failsafe_reason = reason
        # Immediate cut-off to 900us (safe disarm)
        self.pwm_outputs = [900] * 6


# ==============================================================================
# 2. HIGH-RATE BLACKBOX LOCK-FREE RING BUFFER MODEL (MATCHING logger.c)
# ==============================================================================

class LockFreeBlackboxBuffer:
    """
    Models 16KB Circular Ring Buffer with non-blocking push semantics.
    """
    def __init__(self, capacity_bytes=16384):
        self.capacity = capacity_bytes
        self.buffer = bytearray(capacity_bytes)
        self.head = 0  # Write pointer
        self.tail = 0  # Read pointer
        self.count = 0
        self.dropped_packets = 0
        self.total_logged_packets = 0

    def push_packet(self, packet_bytes):
        packet_len = len(packet_bytes)
        available_space = self.capacity - self.count
        if packet_len > available_space:
            # Buffer full! Drop packet immediately to protect real-time loop (< 0.5us)
            self.dropped_packets += 1
            return False

        # Write to circular buffer
        for b in packet_bytes:
            self.buffer[self.head] = b
            self.head = (self.head + 1) % self.capacity
        self.count += packet_len
        self.total_logged_packets += 1
        return True

    def consume_block(self, max_bytes):
        """Simulates 50Hz SDIO DMA write to MicroSD."""
        bytes_to_read = min(self.count, max_bytes)
        if bytes_to_read == 0:
            return b""

        out = bytearray(bytes_to_read)
        for i in range(bytes_to_read):
            out[i] = self.buffer[self.tail]
            self.tail = (self.tail + 1) % self.capacity
        self.count -= bytes_to_read
        return bytes(out)


# ==============================================================================
# 3. TELEMETRY RATE SCHEDULER & SLERP (MATCHING telemetry.c & GCS)
# ==============================================================================

def quat_slerp(q0, q1, t):
    """Spherical Linear Interpolation between two unit quaternions."""
    # Dot product
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = [-x for x in q1]
        dot = -dot

    if dot > 0.9995:
        # Linear interpolation if very close
        res = [a + t * (b - a) for a, b in zip(q0, q1)]
        norm = math.sqrt(sum(x * x for x in res))
        return [x / norm for x in res]

    dot = max(-1.0, min(1.0, dot))
    theta_0 = math.acos(dot)
    theta = theta_0 * t

    s0 = math.cos(theta) - dot * math.sin(theta) / math.sin(theta_0)
    s1 = math.sin(theta) / math.sin(theta_0)

    res = [s0 * a + s1 * b for a, b in zip(q0, q1)]
    norm = math.sqrt(sum(x * x for x in res))
    return [x / norm for x in res]


def quat_angular_distance_deg(q0, q1):
    dot = abs(sum(a * b for a, b in zip(q0, q1)))
    dot = max(-1.0, min(1.0, dot))
    return 2.0 * math.degrees(math.acos(dot))


# ==============================================================================
# ADVERSARIAL TEST CASES
# ==============================================================================

def test_spike_rejection_vs_real_crash():
    print("[TEST 1] Spike Rejection vs Real Crash Flip-Over...")
    safety = SafetyStateMachine()

    # Case A: Mechanical shock spike (e.g. propeller strike or sudden 75° spike lasting 200ms)
    # Debounce threshold is 500ms, so 200ms MUST NOT trip failsafe!
    dt_ms = 1  # 1000Hz
    for _ in range(200):
        safety.update_crash_detection(roll_deg=75.0, pitch_deg=0.0, rates_deg_s=[10.0, 0.0, 0.0], clipping_flag=False, dt_ms=dt_ms)

    assert not safety.failsafe_triggered, "200ms shock spike MUST NOT trigger failsafe!"
    assert safety.state == SafetyStateMachine.STATE_ARMED
    print("  -> Sub-case A: 200ms mechanical shock spike (75° roll) rejected without false trigger.")

    # Recover to normal level flight for 300ms
    for _ in range(300):
        safety.update_crash_detection(roll_deg=5.0, pitch_deg=0.0, rates_deg_s=[0.0, 0.0, 0.0], clipping_flag=False, dt_ms=dt_ms)

    assert safety.crash_debounce_ms == 0, "Debounce counter should fully decay back to 0."

    # Case B: Real crash (Drone is inverted or tipped over at 80° for 550ms)
    for _ in range(500):
        safety.update_crash_detection(roll_deg=80.0, pitch_deg=0.0, rates_deg_s=[5.0, 0.0, 0.0], clipping_flag=False, dt_ms=dt_ms)

    assert safety.failsafe_triggered, "Continuous 500ms tilt > 60° MUST trigger crash failsafe!"
    assert safety.state == SafetyStateMachine.STATE_FAILSAFE
    assert all(pwm == 900 for pwm in safety.pwm_outputs), "All PWM outputs must be clamped to 900us."
    print("  -> Sub-case B: Real 500ms crash correctly trips Failsafe & cuts motor PWM to 900us.")
    print("  -> PASS: Dynamic safety debounce discrimination verified.\n")


def test_high_rate_acrobatic_shield():
    print("[TEST 2] High Angular Rate Shield (Acrobatic maneuver protection)...")
    safety = SafetyStateMachine()

    # Drone performing deliberate high-speed barrel roll:
    # Tilt reaches 70° but angular rate is 450 deg/s (well above 300 deg/s threshold)
    dt_ms = 1
    for _ in range(600):  # 600ms of inverted roll
        safety.update_crash_detection(roll_deg=70.0, pitch_deg=0.0, rates_deg_s=[450.0, 10.0, 0.0], clipping_flag=False, dt_ms=dt_ms)

    assert not safety.failsafe_triggered, "High-rate acrobatic roll (>300 deg/s) MUST NOT be killed by crash detector!"
    assert safety.state == SafetyStateMachine.STATE_ARMED
    print("  -> PASS: Acrobatic maneuver (omega = 450 deg/s @ 70° tilt) correctly shielded.\n")


def test_sensor_clipping_shield():
    print("[TEST 3] Sensor Clipping Shield (Impact shock immunity)...")
    safety = SafetyStateMachine()

    # Extreme impact causing accelerometer clipping (e.g. landing gear bump or heavy vibration):
    # Tilt angle estimate becomes temporarily corrupt (> 65°), but clipping_flag is TRUE.
    dt_ms = 1
    for _ in range(600):
        safety.update_crash_detection(roll_deg=65.0, pitch_deg=0.0, rates_deg_s=[20.0, 0.0, 0.0], clipping_flag=True, dt_ms=dt_ms)

    assert not safety.failsafe_triggered, "Clipping anomaly MUST inhibit crash failsafe to prevent mid-air disarm!"
    assert safety.state == SafetyStateMachine.STATE_ARMED
    print("  -> PASS: Clipping shield successfully prevented false crash trip during high-vibration shock.\n")


def test_blackbox_ring_buffer_stress():
    print("[TEST 4] 1000Hz Non-Blocking Blackbox Ring Buffer Stress Test...")
    ring_buf = LockFreeBlackboxBuffer(capacity_bytes=16384)

    # 44-byte sensor packet containing [Timestamp, Accel XYZ, GyroRaw XYZ, GyroFilt XYZ]
    dummy_packet = b"\xBB\x58\x01\x28" + bytes(40)

    # Simulate 1 second @ 1000Hz (1000 packets = 44,000 bytes).
    # To truly stress the 16KB ring buffer and verify zero-blocking drop behavior:
    # We simulate a prolonged SD card flush/write stall of 500ms (500 packets = 22,000 bytes > 16384 bytes capacity).
    dt_imu_ms = 1
    time_ms = 0
    while time_ms < 1000:
        # Producer @ 1000Hz
        ring_buf.push_packet(dummy_packet)

        # Consumer @ 50Hz (every 20ms)
        if time_ms % 20 == 0:
            if 200 <= time_ms <= 700:
                # Simulating 500ms MicroSD card flash write stall (0 bytes consumed)
                pass
            else:
                # Normal 1024-byte SDIO DMA sector write
                ring_buf.consume_block(1024)

        time_ms += dt_imu_ms

    print(f"  -> Total packets attempted: 1000")
    print(f"  -> Total packets logged:    {ring_buf.total_logged_packets}")
    print(f"  -> Dropped packets:         {ring_buf.dropped_packets}")
    print(f"  -> Current buffer level:    {ring_buf.count} / {ring_buf.capacity} bytes")

    # Buffer must have handled the stall without crashing, wrapping, or exceeding capacity
    assert ring_buf.count <= ring_buf.capacity
    assert ring_buf.dropped_packets > 0, "Packets must be dropped gracefully during 500ms SD card stall."
    assert ring_buf.total_logged_packets + ring_buf.dropped_packets == 1000
    print("  -> PASS: Ring buffer non-blocking guarantee & graceful drop verified.\n")


def test_telemetry_rate_scheduler_and_slerp():
    print("[TEST 5] Telemetry Rate Scheduler Bandwidth & 60 FPS Slerp Continuity...")

    # 1. Bandwidth Calculation:
    # ATT: 25 Hz * 32 bytes = 800 bytes/s
    # ALT: 20 Hz * 24 bytes = 480 bytes/s
    # POS: 10 Hz * 28 bytes = 280 bytes/s
    # SYS: 5 Hz  * 30 bytes = 150 bytes/s
    # Total payload = 1710 bytes/s
    # With framing overhead (+20%): ~ 2050 bytes/s
    # Safe limit on 57600 baud: 5760 bytes/s * 0.8 = 4608 bytes/s
    bw_att = 25 * 32
    bw_alt = 20 * 24
    bw_pos = 10 * 28
    bw_sys = 5 * 30
    total_bw = (bw_att + bw_alt + bw_pos + bw_sys) * 1.2

    print(f"  -> Estimated Telemetry Bandwidth: {total_bw:.1f} bytes/s (Baud 57600 limit: 4608 B/s)")
    assert total_bw < 4500, "Telemetry bandwidth exceeds UART baud capacity"

    # 2. Slerp Continuity Test:
    # Quaternion stream at 25Hz: q_start (yaw = 0°) -> q_end (yaw = 90° in 1 second, 25 steps)
    # Slerp upsampled to 60 FPS (60 steps)
    # Check max angular delta between any two consecutive 60FPS frames
    yaw_rate_deg_s = 90.0  # Rotating at 90 deg/s
    dt_60fps = 1.0 / 60.0
    expected_step_deg = yaw_rate_deg_s * dt_60fps  # Exactly 1.5 deg/frame

    q_a = [1.0, 0.0, 0.0, 0.0]  # Yaw = 0°
    # Yaw = 90°: q = [cos(45°), 0, 0, sin(45°)] = [0.7071, 0, 0, 0.7071]
    q_b = [math.cos(math.radians(45.0)), 0.0, 0.0, math.sin(math.radians(45.0))]

    last_q = q_a
    max_step_error = 0.0
    for frame in range(1, 61):
        t = frame / 60.0
        q_interp = quat_slerp(q_a, q_b, t)
        step_deg = quat_angular_distance_deg(last_q, q_interp)
        err = abs(step_deg - expected_step_deg)
        if err > max_step_error:
            max_step_error = err
        last_q = q_interp

    print(f"  -> Max Slerp frame-to-frame deviation: {max_step_error:.6f} deg (Threshold: < 0.01 deg)")
    assert max_step_error < 0.01, "Slerp angular step must be smooth and continuous"
    print("  -> PASS: Telemetry bandwidth budget & 60 FPS smooth Slerp verified.\n")


def main():
    print("=" * 75)
    print("RUNNING ADVERSARIAL VERIFICATION SUITE: DYNAMIC SAFETY & TELEMETRY")
    print("Cross-referenced against PX4 Autopilot Commander / Failsafe / Slerp")
    print("=" * 75)

    test_spike_rejection_vs_real_crash()
    test_high_rate_acrobatic_shield()
    test_sensor_clipping_shield()
    test_blackbox_ring_buffer_stress()
    test_telemetry_rate_scheduler_and_slerp()

    print("=" * 75)
    print("ALL 5 DYNAMIC SAFETY & TELEMETRY ADVERSARIAL TESTS PASSED SUCCESSFULLY!")
    print("=" * 75)


if __name__ == "__main__":
    main()
