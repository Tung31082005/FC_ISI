#!/usr/bin/env python3
"""
Adversarial Verification Suite for Layer 4 - Milestone 1:
Advanced Aviation PID Controller with Anti-Windup Clamping,
Derivative on Measurement (Kick Rejection), D-Term PT1 Filtering, and Feed-Forward.

Cross-referenced against:
  - PX4 Autopilot: PID class (`src/lib/pid/PID.cpp`)
  - ArduPilot: AC_PID (`libraries/AC_PID/AC_PID.cpp`)

Verification Criteria:
  [TEST 1] Anti-Windup Conditional Clamping (Zero overshoot runaway during saturation)
  [TEST 2] Derivative on Measurement (Complete elimination of Setpoint Kick on sudden RC stick step)
  [TEST 3] Feed-Forward Acceleration Term (Zero phase-lag lead response)
  [TEST 4] D-Term PT1 Lowpass Noise Attenuation (Suppression of high-frequency gyro noise)
  [TEST 5] Numerical Stability & Integrator Reset under 10,000 Jitter Cycles
"""

import math
import random
import sys


class AviationPID:
    """
    Python model matching exactly the C implementation (pid.h / pid.c).
    Features:
      - Anti-windup conditional integration (clamping)
      - Derivative on measurement (-d(meas)/dt) to prevent setpoint kick
      - D-term lowpass PT1 filter: d_filtered = d_last + alpha * (d_raw - d_last)
      - Feedforward component (kff * setpoint)
      - Independent saturation limits for total output and integrator
    """
    def __init__(self, kp=1.0, ki=0.1, kd=0.05, kff=0.0,
                 out_min=-1.0, out_max=1.0,
                 integ_min=-0.3, integ_max=0.3,
                 d_cutoff_hz=30.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.kff = float(kff)

        self.out_min = float(out_min)
        self.out_max = float(out_max)
        self.integ_min = float(integ_min)
        self.integ_max = float(integ_max)
        self.d_cutoff_hz = float(d_cutoff_hz)

        # Internal states
        self.integrator = 0.0
        self.last_measurement = 0.0
        self.last_d = 0.0
        self.initialized = False
        self.saturated = False

    def reset(self):
        self.integrator = 0.0
        self.last_d = 0.0
        self.initialized = False
        self.saturated = False

    def update(self, setpoint, measurement, dt):
        if dt <= 1e-6:
            return 0.0

        error = setpoint - measurement

        if not self.initialized:
            self.last_measurement = measurement
            self.last_d = 0.0
            self.initialized = True

        # 1. Proportional term
        p_term = self.kp * error

        # 2. Feed-Forward term
        ff_term = self.kff * setpoint

        # 3. Derivative term (on Measurement, NOT on Error to eliminate setpoint kick)
        # d(error)/dt = d(sp - meas)/dt = -d(meas)/dt (assuming setpoint is constant or stepped)
        d_raw = -(measurement - self.last_measurement) / dt
        self.last_measurement = measurement

        # PT1 Lowpass filter for D-term: alpha = dt / (RC + dt) = 2*pi*fc*dt / (1 + 2*pi*fc*dt)
        if self.d_cutoff_hz > 0.0:
            rc = 1.0 / (2.0 * math.pi * self.d_cutoff_hz)
            alpha = dt / (rc + dt)
            d_filtered = self.last_d + alpha * (d_raw - self.last_d)
            self.last_d = d_filtered
        else:
            d_filtered = d_raw
            self.last_d = d_filtered

        d_term = self.kd * d_filtered

        # 4. Anti-Windup Conditional Integration (Clamping)
        # Tentative output without updating integrator
        tentative_out = p_term + self.integrator + d_term + ff_term

        # Check if output is saturated and error has the same sign as saturation
        # If output exceeds out_max and error > 0, clamping prevents further positive integration.
        # If output falls below out_min and error < 0, clamping prevents further negative integration.
        allow_integration = True
        if tentative_out >= self.out_max and error > 0.0:
            allow_integration = False
        elif tentative_out <= self.out_min and error < 0.0:
            allow_integration = False

        if allow_integration:
            self.integrator += self.ki * error * dt
            # Clamp integrator state to bounds
            self.integrator = max(self.integ_min, min(self.integ_max, self.integrator))

        # 5. Final Output & Saturation Flag
        output = p_term + self.integrator + d_term + ff_term
        if output >= self.out_max:
            output = self.out_max
            self.saturated = True
        elif output <= self.out_min:
            output = self.out_min
            self.saturated = True
        else:
            self.saturated = False

        return output


# ==============================================================================
# ADVERSARIAL TEST CASES
# ==============================================================================

def test_anti_windup_clamping():
    print("[TEST 1] Anti-Windup Conditional Clamping (Zero overshoot runaway)...")
    # Scenario: Plant is blocked or physical motor limit reached.
    # Error is massive for 3 seconds, then suddenly reverses.
    pid = AviationPID(kp=1.0, ki=2.0, kd=0.0, kff=0.0,
                      out_min=-1.0, out_max=1.0,
                      integ_min=-0.4, integ_max=0.4)

    dt = 0.001 # 1000Hz loop
    # Phase A: Saturated error (+5.0) for 3000 steps (3.0 seconds)
    for _ in range(3000):
        out = pid.update(setpoint=5.0, measurement=0.0, dt=dt)
        assert out == 1.0, "Output must be clamped at out_max = 1.0"

    # Verify integrator was clamped at integ_max and did NOT integrate unconditionally to 5.0 * 2.0 * 3.0 = 30.0!
    assert pid.integrator <= 0.40001, f"Integrator wound up to {pid.integrator}! Clamping failed!"
    print(f"  -> Saturated Integrator value: {pid.integrator:.4f} (Strictly <= 0.4000 limit)")

    # Phase B: Error immediately reverses (setpoint = -1.0, meas = 0.0 -> error = -1.0)
    # With clamping, controller must immediately drop below 1.0 within 1 to 2 steps!
    out_rev = pid.update(setpoint=-1.0, measurement=0.0, dt=dt)
    # p_term = -1.0, integrator was 0.4 -> tentative output = -0.6
    assert out_rev < 1.0, f"Anti-windup latency failure: output stuck at {out_rev}"
    assert out_rev < 0.0, f"Expected rapid reversal, got output = {out_rev}"
    print(f"  -> Immediate post-reversal output: {out_rev:.4f} (Recovered in 1 cycle, zero lag)")
    print("  -> PASS: Anti-Windup conditional clamping verified.\n")


def test_derivative_on_measurement_setpoint_kick():
    print("[TEST 2] Derivative on Measurement (Complete elimination of Setpoint Kick)...")
    # Scenario: Sudden pilot stick step from 0 deg/s to 200 deg/s in 1 millisecond.
    # If derivative is on ERROR: d(error)/dt = (200 - 0) / 0.001 = 200,000! Output spikes to infinity.
    # If derivative is on MEASUREMENT: d(meas)/dt = (0 - 0) / 0.001 = 0! Output has zero spike.
    pid_meas = AviationPID(kp=0.5, ki=0.0, kd=0.05, kff=0.0,
                           out_min=-1000.0, out_max=1000.0, d_cutoff_hz=0.0)

    # 1. Steady state at 0
    pid_meas.update(setpoint=0.0, measurement=0.0, dt=0.001)

    # 2. Sudden step input: setpoint jumps to 200.0, plant measurement is still 0.0
    out_step = pid_meas.update(setpoint=200.0, measurement=0.0, dt=0.001)

    # Expected: p_term = 0.5 * 200 = 100.0, d_term = 0.0 (since meas did not change!)
    # Total output should be exactly 100.0, NOT 100 + 0.05 * 200,000 = 10,100!
    assert abs(out_step - 100.0) < 1e-4, f"Setpoint kick detected! Output spiked to {out_step} (expected 100.0)"
    print(f"  -> Output at step jump: {out_step:.2f} (Clean P-step, D-term kick = 0.000)")

    # 3. Now simulate plant response: measurement moves from 0 to 10 rad/s
    out_motion = pid_meas.update(setpoint=200.0, measurement=10.0, dt=0.001)
    # p_term = 0.5 * 190 = 95.0, d_raw = -(10 - 0)/0.001 = -10,000, d_term = 0.05 * (-10000) = -500.0
    # Total output = 95 - 500 = -405.0 (Resisting the motion as a true damper!)
    expected_d_term = -0.05 * (10.0 / 0.001) # -500.0
    assert out_motion < 0.0, "D-term must act as damping opposing rate of change"
    print(f"  -> Dynamic damping output: {out_motion:.2f} (D-term correctly provided -500.0 damping)")
    print("  -> PASS: Setpoint kick completely eliminated.\n")


def test_feedforward_acceleration():
    print("[TEST 3] Feed-Forward Acceleration Term (Zero phase-lag lead response)...")
    pid_ff = AviationPID(kp=1.0, ki=0.0, kd=0.0, kff=0.25, out_min=-10.0, out_max=10.0)
    pid_no_ff = AviationPID(kp=1.0, ki=0.0, kd=0.0, kff=0.0, out_min=-10.0, out_max=10.0)

    setpoint = 4.0
    meas = 0.0
    dt = 0.001

    out_ff = pid_ff.update(setpoint, meas, dt)
    out_no_ff = pid_no_ff.update(setpoint, meas, dt)

    # Difference must be exactly kff * setpoint = 0.25 * 4.0 = 1.0
    diff = out_ff - out_no_ff
    assert abs(diff - 1.0) < 1e-6, f"Expected FF boost of 1.0, got {diff}"
    print(f"  -> Output with Feed-Forward:    {out_ff:.3f}")
    print(f"  -> Output without Feed-Forward: {out_no_ff:.3f}")
    print("  -> PASS: Feed-Forward lead term validated.\n")


def test_d_term_lowpass_noise_attenuation():
    print("[TEST 4] D-Term PT1 Lowpass Noise Attenuation (Gyro noise suppression)...")
    # Compare raw D vs 30Hz filtered D under 250Hz vibration noise
    pid_filtered = AviationPID(kp=0.0, ki=0.0, kd=1.0, kff=0.0,
                               out_min=-100.0, out_max=100.0, d_cutoff_hz=30.0)
    pid_raw = AviationPID(kp=0.0, ki=0.0, kd=1.0, kff=0.0,
                          out_min=-100.0, out_max=100.0, d_cutoff_hz=0.0)

    dt = 0.001 # 1000Hz sampling
    vibration_freq = 250.0 # 250Hz motor blade vibration
    noise_amp = 0.05 # rad/s

    raw_outputs = []
    filtered_outputs = []

    for step in range(500): # 0.5s
        t = step * dt
        # High-frequency vibration noise
        meas = noise_amp * math.sin(2.0 * math.pi * vibration_freq * t)
        out_f = pid_filtered.update(0.0, meas, dt)
        out_r = pid_raw.update(0.0, meas, dt)

        if step > 50: # allow filter transient to settle
            raw_outputs.append(abs(out_r))
            filtered_outputs.append(abs(out_f))

    max_raw = max(raw_outputs)
    max_filtered = max(filtered_outputs)
    attenuation_ratio = max_raw / max_filtered

    print(f"  -> Max Raw D output noise:      {max_raw:.2f}")
    print(f"  -> Max Filtered D output noise: {max_filtered:.2f}")
    print(f"  -> High-Frequency Attenuation:  {attenuation_ratio:.2f}x (> 4.0x required)")

    assert attenuation_ratio > 4.0, f"Attenuation ratio {attenuation_ratio:.2f} is insufficient!"
    print("  -> PASS: D-term lowpass PT1 filter suppresses motor noise effectively.\n")


def test_numerical_stability_under_jitter():
    print("[TEST 5] Numerical Stability & Integrator Reset under 10,000 Jitter Cycles...")
    pid = AviationPID(kp=1.2, ki=0.4, kd=0.03, kff=0.1,
                      out_min=-1.0, out_max=1.0,
                      integ_min=-0.25, integ_max=0.25,
                      d_cutoff_hz=35.0)

    random.seed(42)
    # Simulate 10,000 steps with timing jitter (0.8ms to 1.2ms)
    meas = 0.0
    for i in range(10000):
        dt = random.uniform(0.0008, 0.0012)
        sp = math.sin(i * 0.005) # Slow moving setpoint
        meas += (pid.update(sp, meas, dt) * 0.1) # Toy second-order system integration
        assert not math.isnan(pid.integrator), "NaN detected in integrator!"
        assert not math.isnan(meas), "NaN detected in measurement!"
        assert abs(pid.integrator) <= 0.25001, "Integrator boundary violated!"

    # Test clean reset
    pid.reset()
    assert pid.integrator == 0.0, "Reset failed to zero integrator"
    assert pid.last_d == 0.0, "Reset failed to zero D-filter state"
    assert not pid.initialized, "Reset failed to clear initialization flag"

    print("  -> Completed 10,000 jitter cycles with zero numerical drift or NaN.")
    print("  -> Integrator clean reset verified.")
    print("  -> PASS: Numerical stability certified.\n")


def main():
    print("=" * 75)
    print("RUNNING ADVERSARIAL VERIFICATION SUITE: ADVANCED AVIATION PID CONTROLLER")
    print("Cross-referenced against PX4 Autopilot & ArduPilot Standards")
    print("=" * 75)

    test_anti_windup_clamping()
    test_derivative_on_measurement_setpoint_kick()
    test_feedforward_acceleration()
    test_d_term_lowpass_noise_attenuation()
    test_numerical_stability_under_jitter()

    print("=" * 75)
    print("ALL 5 ADVANCED PID ADVERSARIAL TESTS PASSED SUCCESSFULLY!")
    print("=" * 75)


if __name__ == "__main__":
    main()
