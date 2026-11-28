"""
Adversarial Host Verification for PX4-Style ALT_HOLD Takeoff State Machine
Mirrors firmware/src/control/altitude/alt_control.c (altitude_control_update_px4)
"""

GROUNDED = 0
TAKING_OFF = 1
IN_AIR = 2

TAKEOFF_THROTTLE_THRESH = 0.625
TAKEOFF_ABORT_THRESH = 0.15
TAKEOFF_RAMP_TIME_S = 0.60
LAND_THROTTLE_THRESH = 0.15
LAND_VEL_THRESH_MS = 0.20
LAND_CONFIRM_TIME_S = 1.00
SPOOL_UP_MAX_THRUST = 0.10


class AltHoldSim:
    def __init__(self):
        self.t_hover = 0.45
        self.p_pos = 1.0
        self.p_vel = 1.5
        self.i_vel = 0.4
        self.deadband = 0.10
        self.max_climb = 2.5
        self.max_descend = 1.5
        self.reset(0.0)

    def reset(self, h):
        self.target_height = h
        self.height_locked = True
        self.integrator = 0.0
        self.in_air = False
        self.takeoff_state = GROUNDED
        self.takeoff_ramp = 0.0
        self.takeoff_origin_m = h
        self.land_timer = 0.0
        self.last_thrust = 0.0
        self.last_vz_sp = 0.0

    def notify_mode_entry(self, h, already_airborne):
        if already_airborne:
            self.target_height = h
            self.height_locked = True
            self.integrator = 0.0
            self.in_air = True
            self.takeoff_state = IN_AIR
            self.takeoff_ramp = 1.0
            self.takeoff_origin_m = h
            self.land_timer = 0.0
        else:
            self.reset(h)

    def pid_update(self, stick, h, vz, allow_i, dt):
        err = stick - 0.50
        if abs(err) <= self.deadband:
            if not self.height_locked:
                self.target_height = h
                self.height_locked = True
            vz_sp = max(-self.max_descend, min(self.max_climb, self.p_pos * (self.target_height - h)))
        else:
            self.height_locked = False
            if err > self.deadband:
                vz_sp = ((err - self.deadband) / (0.50 - self.deadband)) * self.max_climb
            else:
                vz_sp = -((-err - self.deadband) / (0.50 - self.deadband)) * self.max_descend
            self.target_height = h
        self.last_vz_sp = vz_sp
        vel_err = vz_sp - vz
        if allow_i:
            self.integrator = max(-0.30, min(0.30, self.integrator + self.i_vel * vel_err * dt))
        else:
            self.integrator = 0.0
        az_sp = self.p_vel * vel_err + self.integrator
        thrust = max(0.05, min(0.95, self.t_hover + az_sp * (self.t_hover / 9.80665)))
        return thrust

    def update_px4(self, stick, h, vz, armed, dt=0.02):
        if not armed:
            self.reset(h)
            return 0.0

        if self.takeoff_state == GROUNDED:
            self.integrator = 0.0
            self.target_height = h
            self.in_air = False
            if stick > TAKEOFF_THROTTLE_THRESH:
                self.takeoff_state = TAKING_OFF
                self.takeoff_ramp = 0.0
                self.takeoff_origin_m = h
            elif stick < 0.05:
                self.last_vz_sp = 0.0
                self.last_thrust = 0.0
                return 0.0
            else:
                spool = min(SPOOL_UP_MAX_THRUST, ((stick - 0.05) / (TAKEOFF_THROTTLE_THRESH - 0.05)) * SPOOL_UP_MAX_THRUST)
                self.last_vz_sp = 0.0
                self.last_thrust = spool
                return spool

        if self.takeoff_state == TAKING_OFF:
            if stick < TAKEOFF_ABORT_THRESH:
                self.reset(h)
                return 0.0
            self.takeoff_ramp = min(1.0, self.takeoff_ramp + dt / TAKEOFF_RAMP_TIME_S)
            pid_t = self.pid_update(stick, h, vz, self.takeoff_ramp >= 0.80, dt)
            t_out = SPOOL_UP_MAX_THRUST * (1.0 - self.takeoff_ramp) + pid_t * self.takeoff_ramp
            self.in_air = True
            self.last_thrust = t_out
            if self.takeoff_ramp >= 1.0 and (vz > 0.15 or (h - self.takeoff_origin_m) > 0.20):
                self.takeoff_state = IN_AIR
            return t_out

        # IN_AIR
        if stick < LAND_THROTTLE_THRESH and abs(vz) < LAND_VEL_THRESH_MS:
            self.land_timer += dt
            if self.land_timer >= LAND_CONFIRM_TIME_S:
                self.reset(h)
                return 0.0
        else:
            self.land_timer = 0.0

        t_out = self.pid_update(stick, h, vz, True, dt)
        self.last_thrust = t_out
        return t_out


def run_tests():
    # 1. Arm at 0% in ALT_HOLD -> zero thrust, stays GROUNDED
    sim = AltHoldSim()
    t = sim.update_px4(0.0, 0.0, 0.0, True)
    assert t == 0.0 and sim.takeoff_state == GROUNDED

    # 2. Slow push to 45% on ground -> spool <= 0.10, stays GROUNDED, no descent command
    for _ in range(50):
        t = sim.update_px4(0.45, 0.0, 0.0, True)
    assert t <= 0.10 and sim.takeoff_state == GROUNDED and sim.last_vz_sp == 0.0

    # 3. Push > 62.5% (68%) -> TAKING_OFF ramp -> IN_AIR
    thrusts = []
    h, vz = 0.0, 0.0
    for step in range(45):
        if step > 25:
            vz = 0.4
            h += vz * 0.02
        thrusts.append(sim.update_px4(0.68, h, vz, True))
    assert thrusts[0] < 0.15, f"Initial ramp must be gentle, got {thrusts[0]}"
    assert sim.takeoff_state == IN_AIR

    # 4. Center stick at 50% -> locks altitude, thrust ~ t_hover
    t_hold = sim.update_px4(0.50, h, 0.0, True)
    assert sim.height_locked and 0.40 <= t_hold <= 0.65

    # 5. Mid-air descent at 12% throttle while vz = -1.2 m/s -> must NOT wipe integrator or reset to GROUNDED
    sim.integrator = 0.12
    for _ in range(30):
        sim.update_px4(0.12, h, -1.2, True)
    assert sim.takeoff_state == IN_AIR and sim.integrator != 0.0

    # 6. Landed: stick < 15% and |vz| < 0.20 for 1.0s -> GROUNDED
    for _ in range(55):
        t = sim.update_px4(0.05, 0.0, 0.0, True)
    assert sim.takeoff_state == GROUNDED and t == 0.0

    # 7. Disarm while IN_AIR -> resets to GROUNDED
    sim.notify_mode_entry(2.0, True)
    assert sim.takeoff_state == IN_AIR
    sim.update_px4(0.50, 2.0, 0.0, False)
    assert sim.takeoff_state == GROUNDED

    # 8. Mid-air STABILIZE -> ALT_HOLD handoff -> straight to IN_AIR
    sim.notify_mode_entry(3.5, True)
    assert sim.takeoff_state == IN_AIR and sim.target_height == 3.5

    print("[PASS] All 8 PX4 ALT_HOLD takeoff & land-detector simulation cases passed!")


if __name__ == "__main__":
    run_tests()
