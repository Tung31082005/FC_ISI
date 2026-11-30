use std::time::Instant;

use crate::state::FlightState;

const CRSF_MAX_FRAME_LEN: usize = 64;
const CRSF_FRAMETYPE_GPS: u8 = 0x02;
const CRSF_FRAMETYPE_VARIO: u8 = 0x07;
const CRSF_FRAMETYPE_BATTERY: u8 = 0x08;
const CRSF_FRAMETYPE_BARO_ALT: u8 = 0x09;
const CRSF_FRAMETYPE_LINK_STATS: u8 = 0x14;
const CRSF_FRAMETYPE_ATTITUDE: u8 = 0x1E;
const CRSF_FRAMETYPE_FLIGHT_MODE: u8 = 0x21;

#[inline]
fn is_valid_crsf_addr(b: u8) -> bool {
    matches!(b, 0xC8 | 0xEA | 0xEC | 0xEE)
}

pub fn crsf_crc8(data: &[u8]) -> u8 {
    let mut crc: u8 = 0;
    for &b in data {
        crc ^= b;
        for _ in 0..8 {
            if (crc & 0x80) != 0 {
                crc = (crc << 1) ^ 0xD5;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

fn yaw_to_cardinal(yaw_deg: f32) -> &'static str {
    const DIRS: [&str; 8] = ["N", "NE", "E", "SE", "S", "SW", "W", "NW"];
    let idx = (((yaw_deg.rem_euclid(360.0) + 22.5) / 45.0).floor() as usize) % 8;
    DIRS[idx]
}

/// Streaming CRSF binary telemetry parser for EdgeTX USB-VCP Telemetry Mirror.
pub struct CrsfParser {
    buf: Vec<u8>,
}

impl Default for CrsfParser {
    fn default() -> Self {
        Self::new()
    }
}

impl CrsfParser {
    pub fn new() -> Self {
        Self {
            buf: Vec::with_capacity(128),
        }
    }

    /// Feed incoming serial bytes. Returns true if at least one valid CRSF frame was decoded.
    pub fn feed(&mut self, data: &[u8], state: &mut FlightState) -> bool {
        self.buf.extend_from_slice(data);
        if self.buf.len() > 512 {
            let drain_to = self.buf.len() - 128;
            self.buf.drain(0..drain_to);
        }

        let mut decoded_any = false;

        loop {
            // Find next candidate CRSF address/sync byte
            let Some(pos) = self.buf.iter().position(|&b| is_valid_crsf_addr(b)) else {
                self.buf.clear();
                break;
            };
            if pos > 0 {
                self.buf.drain(0..pos);
            }
            if self.buf.len() < 2 {
                break;
            }

            let frame_len = self.buf[1] as usize; // length of [type + payload + crc]
            if !(2..=CRSF_MAX_FRAME_LEN - 2).contains(&frame_len) {
                self.buf.drain(0..1);
                continue;
            }

            let total_len = frame_len + 2;
            if self.buf.len() < total_len {
                break;
            }

            let crc_calc = crsf_crc8(&self.buf[2..total_len - 1]);
            let crc_pkt = self.buf[total_len - 1];
            if crc_calc != crc_pkt {
                // False sync byte: advance 1 byte and resync
                self.buf.drain(0..1);
                continue;
            }

            let frame_type = self.buf[2];
            let payload = &self.buf[3..total_len - 1];
            if Self::apply_frame(frame_type, payload, state) {
                decoded_any = true;
            }

            self.buf.drain(0..total_len);
        }

        if decoded_any {
            state.connected = true;
            state.last_packet_time = Instant::now();
        }

        decoded_any
    }

    fn apply_frame(frame_type: u8, p: &[u8], state: &mut FlightState) -> bool {
        match frame_type {
            CRSF_FRAMETYPE_ATTITUDE if p.len() >= 6 => {
                let pitch_raw = i16::from_be_bytes([p[0], p[1]]) as f32;
                let roll_raw = i16::from_be_bytes([p[2], p[3]]) as f32;
                let yaw_raw = i16::from_be_bytes([p[4], p[5]]) as f32;

                state.pitch_deg = (pitch_raw / 10000.0).to_degrees();
                state.roll_deg = (roll_raw / 10000.0).to_degrees();
                let yaw_deg = (yaw_raw / 10000.0).to_degrees().rem_euclid(360.0);
                state.yaw_deg = yaw_deg;
                state.heading_cardinal = yaw_to_cardinal(yaw_deg).to_string();
                true
            }
            CRSF_FRAMETYPE_BATTERY if p.len() >= 8 => {
                let dv = u16::from_be_bytes([p[0], p[1]]) as f32;
                let da = u16::from_be_bytes([p[2], p[3]]) as f32;
                state.battery_volt = dv / 10.0;
                state.battery_curr_a = da / 10.0;
                state.battery_soc = p[7].min(100);
                true
            }
            CRSF_FRAMETYPE_VARIO if p.len() >= 2 => {
                let vz_cms = i16::from_be_bytes([p[0], p[1]]) as f32;
                state.climb_rate_mps = vz_cms / 100.0;
                true
            }
            CRSF_FRAMETYPE_BARO_ALT if p.len() >= 2 => {
                let raw = u16::from_be_bytes([p[0], p[1]]);
                if (raw & 0x8000) == 0 {
                    state.altitude_m = (raw as i32 - 10000) as f32 / 10.0;
                } else {
                    state.altitude_m = (raw & 0x7FFF) as f32;
                }
                true
            }
            CRSF_FRAMETYPE_FLIGHT_MODE if !p.is_empty() => {
                let end = p.iter().position(|&b| b == 0).unwrap_or(p.len());
                let mode_str = String::from_utf8_lossy(&p[..end]).trim().to_string();
                if !mode_str.is_empty() {
                    let armed = mode_str.ends_with('*');
                    let base = mode_str.trim_end_matches('*');
                    state.is_armed = armed;
                    state.flight_mode = match base {
                        "ALTH" => 1,
                        "ACRO" => 2,
                        _ => 0,
                    };
                    state.safety_desc = if armed {
                        format!("ARMED ({})", base)
                    } else if base == "FAIL" {
                        "FAILSAFE".to_string()
                    } else {
                        format!("DISARMED ({})", base)
                    };
                }
                true
            }
            CRSF_FRAMETYPE_GPS if p.len() >= 15 => {
                let lat = i32::from_be_bytes([p[0], p[1], p[2], p[3]]) as f64 / 1e7;
                let lon = i32::from_be_bytes([p[4], p[5], p[6], p[7]]) as f64 / 1e7;
                let spd_10kmh = u16::from_be_bytes([p[8], p[9]]) as f32;
                let sats = p[14];
                state.gps_lat = lat;
                state.gps_lon = lon;
                state.ground_speed_mps = spd_10kmh / 36.0;
                state.gps_satellites = sats;
                state.gps_has_fix = sats >= 4;
                true
            }
            CRSF_FRAMETYPE_LINK_STATS if p.len() >= 10 => {
                let uplink_lq = p[2];
                let uplink_rssi = p[0];
                state.rc_active = uplink_lq > 0;
                state.rc_protocol = format!("CRSF LQ:{}% -{}dBm", uplink_lq, uplink_rssi);
                true
            }
            _ => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pack_crsf(addr: u8, frame_type: u8, payload: &[u8]) -> Vec<u8> {
        let mut out = Vec::with_capacity(payload.len() + 4);
        out.push(addr);
        out.push((payload.len() + 2) as u8);
        out.push(frame_type);
        out.extend_from_slice(payload);
        let crc = crsf_crc8(&out[2..]);
        out.push(crc);
        out
    }

    #[test]
    fn test_crsf_decode_all_telemetry_frames() {
        let mut parser = CrsfParser::new();
        let mut state = FlightState::default();

        // 1. Attitude: pitch=0.1 rad (~5.73 deg), roll=-0.2 rad (~-11.46 deg), yaw=1.5708 rad (~90 deg)
        let mut att_p = Vec::new();
        att_p.extend_from_slice(&(1000i16).to_be_bytes());
        att_p.extend_from_slice(&(-2000i16).to_be_bytes());
        att_p.extend_from_slice(&(15708i16).to_be_bytes());
        let att_frame = pack_crsf(0xEA, CRSF_FRAMETYPE_ATTITUDE, &att_p);

        // Split frame across two feed() calls + leading noise
        assert!(!parser.feed(&[0x00, 0xFF, att_frame[0], att_frame[1]], &mut state));
        assert!(parser.feed(&att_frame[2..], &mut state));
        assert!((state.pitch_deg - 5.729578).abs() < 0.05);
        assert!((state.roll_deg + 11.459156).abs() < 0.05);
        assert!((state.yaw_deg - 90.0).abs() < 0.1);
        assert_eq!(state.heading_cardinal, "E");

        // 2. Battery: 16.4V, 12.5A, 850mAh, 78%
        let mut bat_p = Vec::new();
        bat_p.extend_from_slice(&164u16.to_be_bytes());
        bat_p.extend_from_slice(&125u16.to_be_bytes());
        bat_p.extend_from_slice(&[0x00, 0x03, 0x52]);
        bat_p.push(78);
        assert!(parser.feed(&pack_crsf(0xC8, CRSF_FRAMETYPE_BATTERY, &bat_p), &mut state));
        assert!((state.battery_volt - 16.4).abs() < 0.01);
        assert!((state.battery_curr_a - 12.5).abs() < 0.01);
        assert_eq!(state.battery_soc, 78);

        // 3. Vario + Baro Alt
        let vario_f = pack_crsf(0xC8, CRSF_FRAMETYPE_VARIO, &(-150i16).to_be_bytes());
        let alt_f = pack_crsf(0xC8, CRSF_FRAMETYPE_BARO_ALT, &10125u16.to_be_bytes());
        assert!(parser.feed(&[vario_f, alt_f].concat(), &mut state));
        assert!((state.climb_rate_mps + 1.5).abs() < 0.01);
        assert!((state.altitude_m - 12.5).abs() < 0.01);

        // 4. Flight Mode: ALTH* (armed)
        assert!(parser.feed(&pack_crsf(0xC8, CRSF_FRAMETYPE_FLIGHT_MODE, b"ALTH*\0"), &mut state));
        assert!(state.is_armed);
        assert_eq!(state.flight_mode, 1);

        // 5. GPS
        let mut gps_p = Vec::new();
        gps_p.extend_from_slice(&210285110i32.to_be_bytes()); // 21.0285110
        gps_p.extend_from_slice(&1058048170i32.to_be_bytes()); // 105.8048170
        gps_p.extend_from_slice(&180u16.to_be_bytes()); // 5.0 m/s
        gps_p.extend_from_slice(&9000u16.to_be_bytes());
        gps_p.extend_from_slice(&1050u16.to_be_bytes());
        gps_p.push(11);
        assert!(parser.feed(&pack_crsf(0xC8, CRSF_FRAMETYPE_GPS, &gps_p), &mut state));
        assert!(state.gps_has_fix);
        assert_eq!(state.gps_satellites, 11);
        assert!((state.ground_speed_mps - 5.0).abs() < 0.01);
    }

    #[test]
    fn test_crsf_rejects_bad_crc_and_ascii() {
        let mut parser = CrsfParser::new();
        let mut state = FlightState::default();
        let mut bad = pack_crsf(0xC8, CRSF_FRAMETYPE_VARIO, &100i16.to_be_bytes());
        let last = bad.len() - 1;
        bad[last] ^= 0xFF;
        assert!(!parser.feed(&bad, &mut state));
        assert!(!parser.feed(b"ATT:[0.0,0.0,0.0] BAT:[16.0V,90%]\r\n", &mut state));
    }
}
