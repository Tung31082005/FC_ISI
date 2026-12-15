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

        let mut att_parsed = false;
        let mut alt_parsed = false;

        // Iterate through remaining sections
        for part in &parts[1..] {
            let p = part.trim();
            if p.starts_with("CTL:[") {
                Self::parse_ctl(p, state);
            } else if p.starts_with("ATT:[") {
                if Self::parse_att(p, state) {
                    att_parsed = true;
                }
            } else if p.starts_with("ALT:[") {
                if Self::parse_alt(p, state) {
                    alt_parsed = true;
                }
            } else if p.starts_with("POS:[") {
                Self::parse_pos(p, state);
            } else if p.starts_with("FLOW:[") {
                Self::parse_flow(p, state);
            } else if p.starts_with("MS56") {
                Self::parse_baro(p, state, !alt_parsed);
            } else if p.starts_with("IST8310:") || p.starts_with("MAG:") || p.starts_with("HMC") {
                Self::parse_mag_yaw(p, state, !att_parsed);
            } else if p.starts_with("SAFETY:[") || p.starts_with("SAFE:") {
                Self::parse_safety(p, state);
            } else if p.starts_with("SD:") {
                Self::parse_sd(p, state);
            } else if p.starts_with("IO:") {
                Self::parse_io(p, state);
            } else if p.starts_with("BATT:") {
                Self::parse_battery(p, state);
            } else if p.starts_with("GPS:") {
                Self::parse_gps(p, state);
            } else if p.starts_with("RC:[") {
                Self::parse_rc(p, state);
            }
        }

        // Fallback: If firmware did not output ATT:[...], estimate coarse roll/pitch from raw Accel
        if !att_parsed {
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
        }

        state.pos_seq = state.pos_seq.wrapping_add(1);
        state.last_packet_time = Instant::now();
        state.connected = true;
        true
    }

    /// "CTL:[sr,sp,sy;rp,rq,rr;gp,gq,gr;m1,m2,m3,m4;thr;mode]"
    /// angles in 0.1 deg, rates in deg/s, motors in us, thrust in 0.001, mode = flight_mode_t
    pub fn parse_ctl(part: &str, state: &mut FlightState) -> bool {
        let inner = match (part.find('['), part.rfind(']')) {
            (Some(a), Some(b)) if b > a => &part[a + 1..b],
            _ => return false,
        };
        let groups: Vec<&str> = inner.split(';').collect();
        if groups.len() < 6 {
            return false;
        }
        let nums = |g: &str| -> Vec<f32> {
            g.split(',').filter_map(|x| x.trim().parse::<f32>().ok()).collect()
        };
        let sp = nums(groups[0]);
        let rsp = nums(groups[1]);
        let rate = nums(groups[2]);
        let mot = nums(groups[3]);
        let thr = nums(groups[4]);
        let mode = nums(groups[5]);
        if sp.len() != 3 || rsp.len() != 3 || rate.len() != 3 || mot.len() != 4 || thr.len() != 1 {
            return false;
        }
        for i in 0..3 {
            state.sp_att_deg[i] = sp[i] * 0.1;
            state.rate_sp_dps[i] = rsp[i];
            state.rate_dps[i] = rate[i];
        }
        for i in 0..4 {
            state.motor_pwm[i] = mot[i].clamp(0.0, 3000.0) as u16;
        }
        state.thrust_sp = thr[0] * 0.001;
        state.flight_mode = mode.first().copied().unwrap_or(0.0) as u8;
        state.ctl_valid = true;
        state.ctl_seq = state.ctl_seq.wrapping_add(1);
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

    fn parse_alt(part: &str, state: &mut FlightState) -> bool {
        // e.g. "ALT:[H:+1.25m,Vz:+0.05m/s]"
        let mut any = false;
        if let (Some(start), Some(end)) = (part.find('['), part.rfind(']')) {
            if end <= start {
                return false;
            }
            let inner = &part[start + 1..end];
            for token in inner.split(',') {
                let t = token.trim();
                if let Some(h_str) = t.strip_prefix("H:") {
                    if let Ok(h) = h_str.trim_end_matches('m').trim().parse::<f32>() {
                        state.altitude_m = h;
                        state.pos_ned_m[2] = h;
                        any = true;
                    }
                } else if let Some(vz_str) = t.strip_prefix("Vz:") {
                    if let Ok(vz) = vz_str.trim_end_matches("m/s").trim().parse::<f32>() {
                        state.climb_rate_mps = vz;
                        state.vel_ned_mps[2] = vz;
                        any = true;
                    }
                }
            }
        }
        any
    }

    fn parse_pos(part: &str, state: &mut FlightState) {
        // e.g. "POS:[N:+0.12m,E:-0.05m,Vx:+0.01,Vy:-0.02,Spd:0.02]" or "POS:[WAIT_HOME]"
        if part.contains("WAIT_HOME") {
            state.pos_valid = false;
            return;
        }
        if let (Some(start), Some(end)) = (part.find('['), part.rfind(']')) {
            if end <= start {
                return;
            }
            let inner = &part[start + 1..end];
            let mut any = false;
            for token in inner.split(',') {
                let t = token.trim();
                if let Some(v) = t.strip_prefix("N:") {
                    if let Ok(n) = v.trim_end_matches('m').trim().parse::<f32>() {
                        state.pos_ned_m[0] = n;
                        any = true;
                    }
                } else if let Some(v) = t.strip_prefix("E:") {
                    if let Ok(e) = v.trim_end_matches('m').trim().parse::<f32>() {
                        state.pos_ned_m[1] = e;
                        any = true;
                    }
                } else if let Some(v) = t.strip_prefix("Vx:") {
                    if let Ok(vx) = v.trim().parse::<f32>() {
                        state.vel_ned_mps[0] = vx;
                        any = true;
                    }
                } else if let Some(v) = t.strip_prefix("Vy:") {
                    if let Ok(vy) = v.trim().parse::<f32>() {
                        state.vel_ned_mps[1] = vy;
                        any = true;
                    }
                } else if let Some(v) = t.strip_prefix("Spd:") {
                    if let Ok(spd) = v.trim().parse::<f32>() {
                        state.ground_speed_mps = spd;
                    }
                }
            }
            state.pos_valid = any;
        }
    }

    fn parse_flow(part: &str, state: &mut FlightState) {
        // e.g. "FLOW:[Q:132,D:1.84m,Vx:-0.01,Vy:-0.04]" or "FLOW:[N/A]"
        if part.contains("N/A") {
            state.flow_valid = false;
            return;
        }
        if let (Some(start), Some(end)) = (part.find('['), part.rfind(']')) {
            if end <= start {
                return;
            }
            let inner = &part[start + 1..end];
            let mut any = false;
            for token in inner.split(',') {
                let t = token.trim();
                if let Some(v) = t.strip_prefix("Q:") {
                    if let Ok(q) = v.trim().parse::<u8>() {
                        state.flow_quality = q;
                        any = true;
                    }
                } else if let Some(v) = t.strip_prefix("D:") {
                    if let Ok(d) = v.trim_end_matches('m').trim().parse::<f32>() {
                        state.flow_dist_m = d;
                    }
                } else if let Some(v) = t.strip_prefix("Vx:") {
                    if let Ok(vx) = v.trim().parse::<f32>() {
                        state.flow_vel_body[0] = vx;
                    }
                } else if let Some(v) = t.strip_prefix("Vy:") {
                    if let Ok(vy) = v.trim().parse::<f32>() {
                        state.flow_vel_body[1] = vy;
                    }
                }
            }
            state.flow_valid = any;
        }
    }

    fn parse_baro(part: &str, state: &mut FlightState, update_alt: bool) {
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
        if update_alt {
            if let Some(alt_idx) = part.find("Alt:") {
                let rest = &part[alt_idx + 4..];
                if let Some(end) = rest.find('m') {
                    if let Ok(alt) = rest[..end].trim().parse::<f32>() {
                        let old_alt = state.altitude_m;
                        state.altitude_m = alt;
                        state.pos_ned_m[2] = alt;
                        state.climb_rate_mps = (alt - old_alt) * 10.0;
                    }
                }
            }
        }
    }

    fn parse_att(part: &str, state: &mut FlightState) -> bool {
        // e.g. "ATT:[R: +1.2,P: -0.5,Y:120.4]"
        if let (Some(start), Some(end)) = (part.find('['), part.find(']')) {
            let inner = &part[start + 1..end];
            let mut parsed_any = false;
            for token in inner.split(',') {
                let t = token.trim();
                if let Some(r_str) = t.strip_prefix("R:") {
                    if let Ok(v) = r_str.trim().parse::<f32>() {
                        state.roll_deg = v;
                        parsed_any = true;
                    }
                } else if let Some(p_str) = t.strip_prefix("P:") {
                    if let Ok(v) = p_str.trim().parse::<f32>() {
                        state.pitch_deg = v;
                        parsed_any = true;
                    }
                } else if let Some(y_str) = t.strip_prefix("Y:") {
                    if let Ok(v) = y_str.trim().parse::<f32>() {
                        state.yaw_deg = v;
                        parsed_any = true;
                    }
                }
            }
            return parsed_any;
        }
        false
    }

    fn parse_mag_yaw(part: &str, state: &mut FlightState, update_yaw: bool) {
        // e.g. "IST8310:[B:[+0.12,-0.25,-0.41]G, Yaw:242.4 deg W ]" or "MAG:[INT:IST, B:[-0.31,-0.17,-0.39]G, Yaw:150.4 deg SE]"
        if let Some(b_idx) = part.find("B:[") {
            let rest = &part[b_idx + 3..];
            if let Some(end_idx) = rest.find(']') {
                let coords = &rest[..end_idx];
                let values: Vec<&str> = coords.split(',').collect();
                if values.len() == 3 {
                    if let (Ok(x), Ok(y), Ok(z)) = (
                        values[0].trim().parse::<f32>(),
                        values[1].trim().parse::<f32>(),
                        values[2].trim().parse::<f32>(),
                    ) {
                        state.mag_gauss = [x, y, z];
                    }
                }
            }
        }
        if update_yaw {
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
    }

    fn parse_safety(part: &str, state: &mut FlightState) {
        // e.g. "SAFETY:[ARMED,12s]", "SAFETY:[READY]", "SAFETY:[SAFE]", "SAFETY:[FAILSAFE]"
        // or legacy "SAFE:[DISARMED, PREARM_OK]" / "SAFE:[ARMED]"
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

    fn parse_rc(part: &str, state: &mut FlightState) {
        // Example: RC:[SBUS,16CH,1502,1498,1100,1504,1000,1500]
        // Or: RC:[FAILSAFE] or RC:[NO_SIGNAL]
        if let Some(start) = part.find('[') {
            if let Some(end) = part.find(']') {
                let inner = &part[start + 1..end];
                let tokens: Vec<&str> = inner.split(',').map(|s| s.trim()).collect();
                if tokens.is_empty() {
                    return;
                }

                if tokens[0] == "FAILSAFE" || tokens[0] == "TIMEOUT" || tokens[0] == "NO_SIGNAL" {
                    state.rc_active = false;
                    state.rc_protocol = tokens[0].to_string();
                } else {
                    state.rc_active = true;
                    state.rc_protocol = tokens[0].to_string();
                    if tokens.len() > 1 && tokens[1].ends_with("CH") {
                        if let Ok(count) = tokens[1].trim_end_matches("CH").parse::<u8>() {
                            state.rc_channel_count = count;
                        }
                    }

                    // Parse channel PWM values (starting at index 2), rejecting corrupt spikes
                    for (i, token) in tokens.iter().skip(2).enumerate() {
                        if i < 16 {
                            if let Ok(pwm) = token.parse::<u16>() {
                                if (750..=2250).contains(&pwm) {
                                    state.rc_channels[i] = pwm;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_parse_ctl_field() {
        let mut state = FlightState::default();
        let line = "[1000Hz-IMU|50Hz-Baro|10Hz-Mag] Acc:[+0.01, -0.02, +9.81] | ATT:[R: +1.0,P: -2.0,Y: 90.0] | CTL:[123,-45,900;30,-12,5;28,-10,4;1500,1510,1490,1505;520;1] | SAFETY:[ARMED,12s]";
        assert!(TelemetryParser::parse_line(line, &mut state));
        assert!(state.ctl_valid);
        assert!((state.sp_att_deg[0] - 12.3).abs() < 1e-4);
        assert!((state.sp_att_deg[1] + 4.5).abs() < 1e-4);
        assert!((state.sp_att_deg[2] - 90.0).abs() < 1e-4);
        assert_eq!(state.rate_sp_dps, [30.0, -12.0, 5.0]);
        assert_eq!(state.rate_dps, [28.0, -10.0, 4.0]);
        assert_eq!(state.motor_pwm, [1500, 1510, 1490, 1505]);
        assert!((state.thrust_sp - 0.52).abs() < 1e-4);
        assert_eq!(state.flight_mode, 1);
        // malformed CTL must not panic nor mark valid
        let mut s2 = FlightState::default();
        assert!(!TelemetryParser::parse_ctl("CTL:[1,2;3]", &mut s2));
        assert!(!s2.ctl_valid);
    }

    #[test]
    fn test_parse_telemetry_with_att() {
        let mut state = FlightState::default();
        let line = "[1000Hz-IMU|50Hz-Baro|10Hz-Mag] Acc:[+0.10, -0.05, +9.81] | ATT:[R: +15.5,P: -10.2,Y:120.4] | MS5611:[P:1013.2hPa, Alt:+1.50m] | MAG:[INT:IST, B:[+0.12,-0.25,-0.41]G, Yaw:120.4 deg SE]";
        let ok = TelemetryParser::parse_line(line, &mut state);
        assert!(ok);
        assert!((state.roll_deg - 15.5).abs() < 1e-4);
        assert!((state.pitch_deg - (-10.2)).abs() < 1e-4);
        assert!((state.yaw_deg - 120.4).abs() < 1e-4);
        assert_eq!(state.imu_rate_hz, 1000);
        assert_eq!(state.baro_rate_hz, 50);
        assert_eq!(state.mag_rate_hz, 10);
        assert!((state.mag_gauss[0] - 0.12).abs() < 1e-4);
        assert!((state.mag_gauss[1] - (-0.25)).abs() < 1e-4);
        assert!((state.mag_gauss[2] - (-0.41)).abs() < 1e-4);
    }

    #[test]
    fn test_att_yaw_not_overwritten_by_mag_yaw() {
        let mut state = FlightState::default();
        let line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00, +0.00, -9.81] | ATT:[R: +5.0,P: -3.0,Y: 45.2] | MS5611:[P:1013.2hPa, Alt:+0.00m] | MAG:[EXT:HMC, B:[+0.30,-0.20,+0.15]G, Yaw: 68.9 deg NE]";
        let ok = TelemetryParser::parse_line(line, &mut state);
        assert!(ok);
        assert!((state.yaw_deg - 45.2).abs() < 1e-4, "ATT fused yaw must not be overwritten by raw 2D mag yaw");
    }

    #[test]
    fn test_parse_rc_states() {
        let mut state = FlightState::default();
        let ok_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | RC:[SBUS,8CH,1480,1499,1000,1502,2000,1500,1500,1500]";
        assert!(TelemetryParser::parse_line(ok_line, &mut state));
        assert!(state.rc_active);
        assert_eq!(state.rc_protocol, "SBUS");
        assert_eq!(state.rc_channel_count, 8);
        assert_eq!(state.rc_channels[4], 2000);

        let timeout_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | RC:[TIMEOUT]";
        assert!(TelemetryParser::parse_line(timeout_line, &mut state));
        assert!(!state.rc_active);
        assert_eq!(state.rc_protocol, "TIMEOUT");

        let fs_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | RC:[FAILSAFE]";
        assert!(TelemetryParser::parse_line(fs_line, &mut state));
        assert!(!state.rc_active);
        assert_eq!(state.rc_protocol, "FAILSAFE");

        // Verify out-of-range PWM glitch spike (0 or 65535) is rejected without overwriting valid PWM
        assert!(TelemetryParser::parse_line(ok_line, &mut state));
        let spike_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | RC:[SBUS,8CH,0,65535,1000,1502,2000,1500,1500,1500]";
        assert!(TelemetryParser::parse_line(spike_line, &mut state));
        assert_eq!(state.rc_channels[0], 1480);
        assert_eq!(state.rc_channels[1], 1499);
    }

    #[test]
    fn test_parse_safety_states() {
        let mut state = FlightState::default();

        let armed_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | SAFETY:[ARMED,5s]";
        assert!(TelemetryParser::parse_line(armed_line, &mut state));
        assert!(state.is_armed);
        assert_eq!(state.safety_desc, "SAFETY:[ARMED,5s]");

        let ready_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | SAFETY:[READY]";
        assert!(TelemetryParser::parse_line(ready_line, &mut state));
        assert!(!state.is_armed);
        assert_eq!(state.safety_desc, "SAFETY:[READY]");

        let safe_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | SAFETY:[SAFE]";
        assert!(TelemetryParser::parse_line(safe_line, &mut state));
        assert!(!state.is_armed);
        assert_eq!(state.safety_desc, "SAFETY:[SAFE]");

        let failsafe_line = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | SAFETY:[FAILSAFE]";
        assert!(TelemetryParser::parse_line(failsafe_line, &mut state));
        assert!(!state.is_armed);
        assert_eq!(state.safety_desc, "SAFETY:[FAILSAFE]");

        let legacy_armed = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | SAFE:[ARMED]";
        assert!(TelemetryParser::parse_line(legacy_armed, &mut state));
        assert!(state.is_armed);
        assert_eq!(state.safety_desc, "SAFE:[ARMED]");

        let legacy_disarmed = "[1000Hz-IMU|50Hz-Baro|50Hz-Mag] Acc:[+0.00,+0.00,-9.81] | SAFE:[DISARMED, PREARM_OK]";
        assert!(TelemetryParser::parse_line(legacy_disarmed, &mut state));
        assert!(!state.is_armed);
        assert_eq!(state.safety_desc, "SAFE:[DISARMED, PREARM_OK]");
    }
}
