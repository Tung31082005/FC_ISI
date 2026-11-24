use crate::state::FlightState;
use std::time::Instant;

/// Zero-panic, resilient telemetry parser for Pixhawk 2.4.8 output.
/// Parses ASCII telemetry lines streamed at 10Hz/50Hz over USB/TELEM UART.
pub struct TelemetryParser;

impl TelemetryParser {
    /// Parse a single line from Pixhawk into `FlightState`.
    /// Returns true if a valid telemetry packet was parsed and state updated.
    pub fn parse_line(line: &str, state: &mut FlightState) -> bool {
        let trimmed = line.trim();
        if !trimmed.starts_with('[') || !trimmed.contains("Acc:[") {
            return false;
        }

        // Split top-level blocks by pipe delimiter ' | '
        let parts: Vec<&str> = trimmed.split(" | ").collect();
        if parts.is_empty() {
            return false;
        }

        // 1. Parse Rates and Accel: "[1030Hz-IMU|51Hz-Baro|10Hz-Mag] Acc:[+0.05, -0.12, +9.81]"
        Self::parse_header_accel(parts[0], state);

        // Iterate through remaining sections
        for part in &parts[1..] {
            let p = part.trim();
            if p.starts_with("MS56") {
                Self::parse_baro(p, state);
            } else if p.starts_with("IST8310:") || p.starts_with("MAG:") || p.starts_with("HMC") {
                Self::parse_mag_yaw(p, state);
            } else if p.starts_with("SAFE:") {
                Self::parse_safety(p, state);
            } else if p.starts_with("SD:") {
                Self::parse_sd(p, state);
            } else if p.starts_with("IO:") {
                Self::parse_io(p, state);
            } else if p.starts_with("BATT:") {
                Self::parse_battery(p, state);
            } else if p.starts_with("GPS:") {
                Self::parse_gps(p, state);
            }
        }

        // Pixhawk 2.4.8 Physical IMU Orientation (Eagle CAD: U505 MPU-6000 rot="R270"):
        // The MPU-6000 IC is physically soldered rotated 270° counter-clockwise (90° clockwise) on the PCB:
        //   Body X (Forward) =  Sensor Y  (state.accel_m_s2[1])
        //   Body Y (Right)   = -Sensor X (-state.accel_m_s2[0])
        //   Body Z (Down)    =  Sensor Z  (state.accel_m_s2[2])
        //
        // Level resting on table: ax_b ≈ 0, ay_b ≈ 0, az_b ≈ -9.81 m/s² (upward reaction = -az_b)
        // Roll (bank right/left):   roll = atan2(-ay_b, -az_b) = atan2(ax_raw, -az_raw)
        // Pitch (nose up/down):     pitch = atan2(ax_b, hypot(-az_b, ay_b)) = atan2(ay_raw, hypot(-az_raw, -ax_raw))
        let ax_raw = state.accel_m_s2[0];
        let ay_raw = state.accel_m_s2[1];
        let az_raw = state.accel_m_s2[2];

        let ax_body = ay_raw;
        let ay_body = -ax_raw;
        let az_body = az_raw;

        if (ax_raw * ax_raw + ay_raw * ay_raw + az_raw * az_raw) > 1.0 {
            let roll_rad = (-ay_body).atan2(-az_body);
            let pitch_rad = ax_body.atan2((-az_body).hypot(ay_body));
            state.roll_deg = roll_rad.to_degrees();
            state.pitch_deg = pitch_rad.to_degrees();
        }

        state.last_packet_time = Instant::now();
        state.connected = true;
        true
    }

    fn parse_header_accel(part: &str, state: &mut FlightState) {
        // Rates: "[1030Hz-IMU|51Hz-Baro|10Hz-Mag]"
        if let (Some(start), Some(end)) = (part.find('['), part.find(']')) {
            let rates = &part[start + 1..end];
            for rate_chunk in rates.split('|') {
                if rate_chunk.ends_with("Hz-IMU") {
                    if let Ok(hz) = rate_chunk.trim_end_matches("Hz-IMU").trim().parse::<u32>() {
                        state.imu_rate_hz = hz;
                    }
                } else if rate_chunk.ends_with("Hz-Baro") {
                    if let Ok(hz) = rate_chunk.trim_end_matches("Hz-Baro").trim().parse::<u32>() {
                        state.baro_rate_hz = hz;
                    }
                } else if rate_chunk.ends_with("Hz-Mag") {
                    if let Ok(hz) = rate_chunk.trim_end_matches("Hz-Mag").trim().parse::<u32>() {
                        state.mag_rate_hz = hz;
                    }
                }
            }
        }

        // Accel: "Acc:[+0.05, -0.12, +9.81]"
        if let Some(acc_idx) = part.find("Acc:[") {
            let rest = &part[acc_idx + 5..];
            if let Some(end_idx) = rest.find(']') {
                let coords = &rest[..end_idx];
                let values: Vec<&str> = coords.split(',').collect();
                if values.len() == 3 {
                    if let (Ok(x), Ok(y), Ok(z)) = (
                        values[0].trim().parse::<f32>(),
                        values[1].trim().parse::<f32>(),
                        values[2].trim().parse::<f32>(),
                    ) {
                        state.accel_m_s2 = [x, y, z];
                    }
                }
            }
        }
    }

    fn parse_baro(part: &str, state: &mut FlightState) {
        // e.g. "MS5607:[P:1013.2hPa, Alt:+1.25m]" or "MS5611:[P:...]"
        if let Some(colon) = part.find(':') {
            state.baro_type = part[..colon].to_string();
        }
        if let Some(p_idx) = part.find("P:") {
            let rest = &part[p_idx + 2..];
            if let Some(end) = rest.find("hPa") {
                if let Ok(p) = rest[..end].trim().parse::<f32>() {
                    state.pressure_hpa = p;
                }
            }
        }
        if let Some(alt_idx) = part.find("Alt:") {
            let rest = &part[alt_idx + 4..];
            if let Some(end) = rest.find('m') {
                if let Ok(alt) = rest[..end].trim().parse::<f32>() {
                    let old_alt = state.altitude_m;
                    state.altitude_m = alt;
                    // Approximate climb rate (filter should be applied in real loop)
                    state.climb_rate_mps = (alt - old_alt) * 10.0;
                }
            }
        }
    }

    fn parse_mag_yaw(part: &str, state: &mut FlightState) {
        // e.g. "IST8310:[B:[+0.12,-0.25,-0.41]G, Yaw:242.4 deg W ]"
        if let Some(yaw_idx) = part.find("Yaw:") {
            let rest = &part[yaw_idx + 4..];
            if let Some(deg_idx) = rest.find("deg") {
                if let Ok(yaw) = rest[..deg_idx].trim().parse::<f32>() {
                    state.yaw_deg = yaw;
                }
                let after_deg = rest[deg_idx + 3..].trim();
                let card = after_deg.trim_end_matches(']').trim();
                state.heading_cardinal = card.to_string();
            }
        }
    }

    fn parse_safety(part: &str, state: &mut FlightState) {
        // e.g. "SAFE:[DISARMED, PREARM_OK]" or "SAFE:[ARMED]"
        state.safety_desc = part.to_string();
        state.is_armed = part.contains("ARMED") && !part.contains("DISARMED");
    }

    fn parse_sd(part: &str, state: &mut FlightState) {
        state.sd_card_info = part.to_string();
    }

    fn parse_io(part: &str, state: &mut FlightState) {
        state.io_coprocessor = part.to_string();
    }

    fn parse_battery(part: &str, state: &mut FlightState) {
        // e.g. "BATT:[12.58V, 3S, 85%, 2.4A, 350mAh]"
        if let (Some(start), Some(end)) = (part.find('['), part.find(']')) {
            let content = &part[start + 1..end];
            for token in content.split(',') {
                let t = token.trim();
                if t.ends_with('V') {
                    if let Ok(v) = t.trim_end_matches('V').trim().parse::<f32>() {
                        state.battery_volt = v;
                    }
                } else if t.ends_with('%') {
                    if let Ok(pct) = t.trim_end_matches('%').trim().parse::<u8>() {
                        state.battery_soc = pct;
                    }
                } else if t.ends_with('A') && !t.ends_with("mAh") {
                    if let Ok(a) = t.trim_end_matches('A').trim().parse::<f32>() {
                        state.battery_curr_a = a;
                    }
                }
            }
        }
    }

    fn parse_gps(part: &str, state: &mut FlightState) {
        // e.g. "GPS:[OK, 3D, SAT:12, FIX, LAT:21.0049, LON:105.8431, ALT:25.0m]"
        state.gps_has_fix = part.contains("3D") || part.contains("FIX");
        if let Some(sat_idx) = part.find("SAT:") {
            let rest = &part[sat_idx + 4..];
            if let Some(comma) = rest.find(',') {
                if let Ok(sats) = rest[..comma].trim().parse::<u8>() {
                    state.gps_satellites = sats;
                }
            }
        }
        if let Some(lat_idx) = part.find("LAT:") {
            let rest = &part[lat_idx + 4..];
            if let Some(comma) = rest.find(',') {
                if let Ok(lat) = rest[..comma].trim().parse::<f64>() {
                    state.gps_lat = lat;
                }
            }
        }
        if let Some(lon_idx) = part.find("LON:") {
            let rest = &part[lon_idx + 4..];
            if let Some(comma) = rest.find(',') {
                if let Ok(lon) = rest[..comma].trim().parse::<f64>() {
                    state.gps_lon = lon;
                }
            }
        }
    }
}
