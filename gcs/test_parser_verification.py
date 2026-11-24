import math

class FlightState:
    def __init__(self):
        self.connected = False
        self.imu_rate_hz = 0
        self.baro_rate_hz = 0
        self.mag_rate_hz = 0
        self.accel = [0.0, 0.0, 9.81]
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0
        self.cardinal = "N"
        self.baro_type = "MS5611"
        self.pressure = 1013.25
        self.altitude = 0.0
        self.is_armed = False
        self.battery_volt = 0.0
        self.battery_soc = 0
        self.sd_info = "NO_SD"
        self.gps_fix = False
        self.gps_sats = 0

def parse_telemetry_line(line: str, state: FlightState) -> bool:
    trimmed = line.strip()
    if not trimmed.startswith("[") or "Acc:[" not in trimmed:
        return False

    parts = trimmed.split(" | ")
    if not parts:
        return False

    # Header & Accel
    p0 = parts[0]
    if "[" in p0 and "]" in p0:
        rates = p0[p0.find("[")+1 : p0.find("]")]
        for chunk in rates.split("|"):
            if chunk.endswith("Hz-IMU"):
                try: state.imu_rate_hz = int(chunk.replace("Hz-IMU", "").strip())
                except: pass
            elif chunk.endswith("Hz-Baro"):
                try: state.baro_rate_hz = int(chunk.replace("Hz-Baro", "").strip())
                except: pass
            elif chunk.endswith("Hz-Mag"):
                try: state.mag_rate_hz = int(chunk.replace("Hz-Mag", "").strip())
                except: pass

    if "Acc:[" in p0:
        rest = p0[p0.find("Acc:[") + 5 :]
        if "]" in rest:
            coords = rest[: rest.find("]")].split(",")
            if len(coords) == 3:
                try:
                    state.accel = [float(c.strip()) for c in coords]
                except: pass

    for part in parts[1:]:
        p = part.strip()
        if p.startswith("MS56"):
            if ":" in p:
                state.baro_type = p[: p.find(":")]
            if "P:" in p and "hPa" in p:
                try:
                    state.pressure = float(p[p.find("P:")+2 : p.find("hPa")].strip())
                except: pass
            if "Alt:" in p and "m" in p[p.find("Alt:"): ]:
                try:
                    sub = p[p.find("Alt:")+4 :]
                    state.altitude = float(sub[: sub.find("m")].strip())
                except: pass
        elif p.startswith("IST8310:"):
            if "Yaw:" in p and "deg" in p:
                sub = p[p.find("Yaw:")+4 :]
                deg_idx = sub.find("deg")
                try:
                    state.yaw_deg = float(sub[:deg_idx].strip())
                except: pass
                card = sub[deg_idx+3 :].replace("]", "").strip()
                state.cardinal = card
        elif p.startswith("SAFE:"):
            state.is_armed = "ARMED" in p and "DISARMED" not in p
        elif p.startswith("SD:"):
            state.sd_info = p
        elif p.startswith("BATT:"):
            if "[" in p and "]" in p:
                toks = p[p.find("[")+1 : p.find("]")].split(",")
                for t in toks:
                    t = t.strip()
                    if t.endswith("V"):
                        try: state.battery_volt = float(t.replace("V", "").strip())
                        except: pass
                    elif t.endswith("%"):
                        try: state.battery_soc = int(t.replace("%", "").strip())
                        except: pass
        elif p.startswith("GPS:"):
            state.gps_fix = "3D" in p or "FIX" in p
            if "SAT:" in p:
                sub = p[p.find("SAT:")+4 :]
                if "," in sub:
                    try: state.gps_sats = int(sub[: sub.find(",")].strip())
                    except: pass

    # Pixhawk 2.4.8 Physical IMU Orientation (Eagle CAD: U505 MPU-6000 rot="R270"):
    # Body X (Forward) =  Sensor Y
    # Body Y (Right)   = -Sensor X
    # Body Z (Down)    =  Sensor Z
    ax_raw, ay_raw, az_raw = state.accel
    ax_body = ay_raw
    ay_body = -ax_raw
    az_body = az_raw

    if (ax_raw**2 + ay_raw**2 + az_raw**2) > 1.0:
        state.roll_deg = math.degrees(math.atan2(-ay_body, -az_body))
        state.pitch_deg = math.degrees(math.atan2(ax_body, math.hypot(-az_body, ay_body)))

    state.connected = True
    return True

# --- Test Suite ---
test_normal = "[1030Hz-IMU|51Hz-Baro|10Hz-Mag] Acc:[+0.05, -0.12, +9.81] | MS5607:[P:1013.2hPa, Alt:+1.25m] | IST8310:[B:[+0.12,-0.25,-0.41]G, Yaw:242.4 deg W ] | SAFE:[DISARMED, PREARM_OK] | L3G:[NO_DEV] | SD:[OK,3833MB] | FRAM:[OK,FM25V02A (32KB)] | LOG:[STANDBY] | IO:[OK,v5.2,SAFE,0.0V,50Hz] | TELEM:[OK] | BATT:[12.58V, 3S, 85%, 2.4A, 350mAh] | RC:[OK, 8CH, TH:0.00, R:0.00, P:0.00, Y:0.00, ARM:DISARMED, MODE:MANUAL] | GPS:[OK, 3D, SAT:12, FIX, LAT:21.0049, LON:105.8431, ALT:25.0m]"
state = FlightState()
ok = parse_telemetry_line(test_normal, state)
assert ok == True, "Normal packet must parse successfully"
assert state.imu_rate_hz == 1030, f"Expected 1030Hz IMU, got {state.imu_rate_hz}"
assert state.baro_rate_hz == 51, f"Expected 51Hz Baro, got {state.baro_rate_hz}"
assert state.baro_type == "MS5607", f"Expected MS5607, got {state.baro_type}"
assert abs(state.altitude - 1.25) < 0.01, f"Expected 1.25m, got {state.altitude}"
assert abs(state.yaw_deg - 242.4) < 0.01, f"Expected 242.4 deg, got {state.yaw_deg}"
assert state.cardinal == "W", f"Expected 'W', got {state.cardinal}"
assert state.is_armed == False, "Expected DISARMED"
assert state.battery_volt == 12.58, f"Expected 12.58V, got {state.battery_volt}"
assert state.battery_soc == 85, f"Expected 85%, got {state.battery_soc}"
assert state.gps_fix == True, "Expected GPS 3D fix"
assert state.gps_sats == 12, f"Expected 12 satellites, got {state.gps_sats}"

# Corrupted Packet test
ok_corrupt = parse_telemetry_line("[1030Hz-IMU|51Hz-Baro", state)
assert ok_corrupt == False, "Corrupted packet must return False gracefully without throwing"

# Armed Packet test
test_armed = "[1030Hz-IMU|51Hz-Baro|10Hz-Mag] Acc:[+0.05, -0.12, +9.81] | MS5611:[P:1013.2hPa, Alt:+1.25m] | IST8310:[B:[+0.12,-0.25,-0.41]G, Yaw:180.0 deg S ] | SAFE:[ARMED]"
ok_armed = parse_telemetry_line(test_armed, state)
assert ok_armed == True, "Armed packet must parse"
assert state.is_armed == True, "Expected ARMED"
assert state.yaw_deg == 180.0, "Expected 180 deg"

print("ALL TELEMETRY PARSER VERIFICATION TESTS PASSED SUCCESSFULLY (100% OK)!")
