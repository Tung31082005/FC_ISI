use crate::state::FlightState;
use crossbeam_channel::Sender;

pub const MAVLINK_V2_STX: u8 = 0xFD;
pub const MAVLINK_V2_MAX_PAYLOAD_LEN: usize = 255;

pub const MAV_MSG_ID_HEARTBEAT: u32 = 0;
pub const MAV_MSG_ID_SYS_STATUS: u32 = 1;
pub const MAV_MSG_ID_PARAM_REQUEST_LIST: u32 = 21;
pub const MAV_MSG_ID_PARAM_VALUE: u32 = 22;
pub const MAV_MSG_ID_PARAM_SET: u32 = 23;
pub const MAV_MSG_ID_ATTITUDE: u32 = 30;
pub const MAV_MSG_ID_GLOBAL_POSITION_INT: u32 = 33;
pub const MAV_MSG_ID_RC_CHANNELS: u32 = 65;
pub const MAV_MSG_ID_VFR_HUD: u32 = 74;
pub const MAV_MSG_ID_COMMAND_LONG: u32 = 76;
pub const MAV_MSG_ID_COMMAND_ACK: u32 = 77;
pub const MAV_MSG_ID_SERVO_OUTPUT_RAW: u32 = 36;
pub const MAV_MSG_ID_ATTITUDE_TARGET: u32 = 83;

pub const MAV_CMD_NAV_RETURN_TO_LAUNCH: u16 = 20;
pub const MAV_CMD_NAV_LAND: u16 = 21;
pub const MAV_CMD_NAV_TAKEOFF: u16 = 22;
pub const MAV_CMD_COMPONENT_ARM_DISARM: u16 = 400;
pub const MAV_CMD_PREFLIGHT_STORAGE: u16 = 245;
pub const MAV_PARAM_TYPE_REAL32: u8 = 9;
pub const MAV_MODE_FLAG_SAFETY_ARMED: u8 = 0x80;

#[derive(Debug, Clone)]
pub struct MavlinkV2Msg {
    pub len: u8,
    pub seq: u8,
    pub sysid: u8,
    pub compid: u8,
    pub msgid: u32,
    pub payload: [u8; MAVLINK_V2_MAX_PAYLOAD_LEN],
}

impl Default for MavlinkV2Msg {
    fn default() -> Self {
        Self {
            len: 0,
            seq: 0,
            sysid: 0,
            compid: 0,
            msgid: 0,
            payload: [0u8; MAVLINK_V2_MAX_PAYLOAD_LEN],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ParseState {
    Idle,
    Len,
    Incompat,
    Compat,
    Seq,
    SysId,
    CompId,
    MsgId0,
    MsgId1,
    MsgId2,
    Payload,
    CrcL,
    CrcH,
}

pub struct MavlinkV2Parser {
    state: ParseState,
    msg: MavlinkV2Msg,
    payload_idx: usize,
    crc_calc: u16,
    crc_l: u8,
    pub rx_ok_count: u64,
    pub rx_crc_err_count: u64,
}

#[inline]
pub fn crc_accumulate(byte: u8, mut crc: u16) -> u16 {
    let mut tmp = byte ^ (crc as u8);
    tmp ^= tmp << 4;
    crc = (crc >> 8) ^ ((tmp as u16) << 8) ^ ((tmp as u16) << 3) ^ ((tmp as u16) >> 4);
    crc
}

pub fn crc_extra(msgid: u32) -> Option<u8> {
    match msgid {
        MAV_MSG_ID_HEARTBEAT => Some(50),
        MAV_MSG_ID_SYS_STATUS => Some(124),
        MAV_MSG_ID_PARAM_REQUEST_LIST => Some(159),
        MAV_MSG_ID_PARAM_VALUE => Some(220),
        MAV_MSG_ID_PARAM_SET => Some(168),
        MAV_MSG_ID_ATTITUDE => Some(39),
        MAV_MSG_ID_GLOBAL_POSITION_INT => Some(104),
        MAV_MSG_ID_RC_CHANNELS => Some(118),
        MAV_MSG_ID_VFR_HUD => Some(20),
        MAV_MSG_ID_COMMAND_LONG => Some(152),
        MAV_MSG_ID_COMMAND_ACK => Some(143),
        MAV_MSG_ID_SERVO_OUTPUT_RAW => Some(222),
        MAV_MSG_ID_ATTITUDE_TARGET => Some(22),
        _ => None,
    }
}

impl MavlinkV2Parser {
    pub fn new() -> Self {
        Self {
            state: ParseState::Idle,
            msg: MavlinkV2Msg::default(),
            payload_idx: 0,
            crc_calc: 0xFFFF,
            crc_l: 0,
            rx_ok_count: 0,
            rx_crc_err_count: 0,
        }
    }

    pub fn parse_char(&mut self, b: u8) -> Option<MavlinkV2Msg> {
        match self.state {
            ParseState::Idle => {
                if b == MAVLINK_V2_STX {
                    self.msg = MavlinkV2Msg::default();
                    self.payload_idx = 0;
                    self.crc_calc = 0xFFFF;
                    self.state = ParseState::Len;
                }
            }
            ParseState::Len => {
                self.msg.len = b;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::Incompat;
            }
            ParseState::Incompat => {
                if (b & 0x01) != 0 {
                    // Signed packets not used; drop cleanly
                    self.state = ParseState::Idle;
                } else {
                    self.crc_calc = crc_accumulate(b, self.crc_calc);
                    self.state = ParseState::Compat;
                }
            }
            ParseState::Compat => {
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::Seq;
            }
            ParseState::Seq => {
                self.msg.seq = b;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::SysId;
            }
            ParseState::SysId => {
                self.msg.sysid = b;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::CompId;
            }
            ParseState::CompId => {
                self.msg.compid = b;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::MsgId0;
            }
            ParseState::MsgId0 => {
                self.msg.msgid = b as u32;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::MsgId1;
            }
            ParseState::MsgId1 => {
                self.msg.msgid |= (b as u32) << 8;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = ParseState::MsgId2;
            }
            ParseState::MsgId2 => {
                self.msg.msgid |= (b as u32) << 16;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                self.state = if self.msg.len > 0 {
                    ParseState::Payload
                } else {
                    ParseState::CrcL
                };
            }
            ParseState::Payload => {
                self.msg.payload[self.payload_idx] = b;
                self.payload_idx += 1;
                self.crc_calc = crc_accumulate(b, self.crc_calc);
                if self.payload_idx >= self.msg.len as usize {
                    self.state = ParseState::CrcL;
                }
            }
            ParseState::CrcL => {
                self.crc_l = b;
                self.state = ParseState::CrcH;
            }
            ParseState::CrcH => {
                let rx_crc = (self.crc_l as u16) | ((b as u16) << 8);
                self.state = ParseState::Idle;
                if let Some(extra) = crc_extra(self.msg.msgid) {
                    let expected = crc_accumulate(extra, self.crc_calc);
                    if rx_crc == expected {
                        self.rx_ok_count += 1;
                        return Some(self.msg.clone());
                    }
                }
                self.rx_crc_err_count += 1;
            }
        }
        None
    }
}

pub fn pack_message(
    sysid: u8,
    compid: u8,
    seq: &mut u8,
    msgid: u32,
    payload: &[u8],
) -> Vec<u8> {
    let mut len = payload.len().min(MAVLINK_V2_MAX_PAYLOAD_LEN);
    while len > 1 && payload[len - 1] == 0 {
        len -= 1;
    }

    let cur_seq = *seq;
    *seq = seq.wrapping_add(1);

    let mut out = Vec::with_capacity(12 + len);
    out.push(MAVLINK_V2_STX);
    out.push(len as u8);
    out.push(0); // incompat_flags
    out.push(0); // compat_flags
    out.push(cur_seq);
    out.push(sysid);
    out.push(compid);
    out.push((msgid & 0xFF) as u8);
    out.push(((msgid >> 8) & 0xFF) as u8);
    out.push(((msgid >> 16) & 0xFF) as u8);
    out.extend_from_slice(&payload[..len]);

    let extra = crc_extra(msgid).unwrap_or(0);
    let mut crc = 0xFFFFu16;
    for &b in &out[1..] {
        crc = crc_accumulate(b, crc);
    }
    crc = crc_accumulate(extra, crc);

    out.push((crc & 0xFF) as u8);
    out.push(((crc >> 8) & 0xFF) as u8);
    out
}

pub fn encode_heartbeat(
    sysid: u8,
    compid: u8,
    seq: &mut u8,
) -> Vec<u8> {
    let mut p = [0u8; 9];
    p[4] = 6; // MAV_TYPE_GCS
    p[5] = 8; // MAV_AUTOPILOT_INVALID
    p[8] = 3; // mavlink_version = 3
    pack_message(sysid, compid, seq, MAV_MSG_ID_HEARTBEAT, &p)
}

pub fn encode_param_request_list(
    sysid: u8,
    compid: u8,
    seq: &mut u8,
    target_sys: u8,
    target_comp: u8,
) -> Vec<u8> {
    let payload = [target_sys, target_comp];
    pack_message(sysid, compid, seq, MAV_MSG_ID_PARAM_REQUEST_LIST, &payload)
}

pub fn encode_param_set(
    sysid: u8,
    compid: u8,
    seq: &mut u8,
    target_sys: u8,
    target_comp: u8,
    param_id: &str,
    param_value: f32,
) -> Vec<u8> {
    let mut p = [0u8; 23];
    p[0..4].copy_from_slice(&param_value.to_le_bytes());
    p[4] = target_sys;
    p[5] = target_comp;
    let bytes = param_id.as_bytes();
    let n = bytes.len().min(16);
    p[6..6 + n].copy_from_slice(&bytes[..n]);
    p[22] = MAV_PARAM_TYPE_REAL32;
    pack_message(sysid, compid, seq, MAV_MSG_ID_PARAM_SET, &p)
}

pub fn encode_command_long(
    sysid: u8,
    compid: u8,
    seq: &mut u8,
    target_sys: u8,
    target_comp: u8,
    command: u16,
    params: [f32; 7],
) -> Vec<u8> {
    let mut p = [0u8; 33];
    for (i, val) in params.iter().enumerate() {
        p[i * 4..i * 4 + 4].copy_from_slice(&val.to_le_bytes());
    }
    p[28..30].copy_from_slice(&command.to_le_bytes());
    p[30] = target_sys;
    p[31] = target_comp;
    p[32] = 0;
    pack_message(sysid, compid, seq, MAV_MSG_ID_COMMAND_LONG, &p)
}

#[inline]
fn padded_payload<const N: usize>(msg: &MavlinkV2Msg) -> [u8; N] {
    let mut buf = [0u8; N];
    let n = (msg.len as usize).min(N);
    buf[..n].copy_from_slice(&msg.payload[..n]);
    buf
}

#[inline]
fn get_u16_le(b: &[u8]) -> u16 {
    u16::from_le_bytes([b[0], b[1]])
}

#[inline]
fn get_i16_le(b: &[u8]) -> i16 {
    i16::from_le_bytes([b[0], b[1]])
}

#[inline]
fn get_i32_le(b: &[u8]) -> i32 {
    i32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

#[inline]
fn get_f32_le(b: &[u8]) -> f32 {
    f32::from_le_bytes([b[0], b[1], b[2], b[3]])
}

pub fn apply_mavlink_msg(
    msg: &MavlinkV2Msg,
    state: &mut FlightState,
    tx_cli: &Sender<String>,
    attitude_packets: &mut u32,
) {
    match msg.msgid {
        MAV_MSG_ID_HEARTBEAT => {
            let p = padded_payload::<9>(msg);
            let base_mode = p[6];
            state.flight_mode = get_u16_le(&p[0..2]) as u8; /* custom_mode = flight_mode_t */
            let armed = (base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0;
            state.is_armed = armed;
            state.safety_desc = if armed {
                "ARMED (MAVLink)".to_string()
            } else {
                "DISARMED (MAVLink)".to_string()
            };
        }
        MAV_MSG_ID_SYS_STATUS => {
            let p = padded_payload::<31>(msg);
            let mv = get_u16_le(&p[14..16]);
            let ca = get_i16_le(&p[16..18]);
            let rem = p[30] as i8;
            if mv > 0 {
                state.battery_volt = (mv as f32) / 1000.0;
            }
            if ca >= 0 {
                state.battery_curr_a = (ca as f32) / 100.0;
            }
            if rem >= 0 {
                state.battery_soc = rem as u8;
            }
        }
        MAV_MSG_ID_ATTITUDE => {
            let p = padded_payload::<28>(msg);
            let roll = get_f32_le(&p[4..8]);
            let pitch = get_f32_le(&p[8..12]);
            let yaw = get_f32_le(&p[12..16]);
            state.roll_deg = roll.to_degrees();
            state.pitch_deg = pitch.to_degrees();
            let mut yaw_deg = yaw.to_degrees();
            if yaw_deg < 0.0 {
                yaw_deg += 360.0;
            }
            state.yaw_deg = yaw_deg % 360.0;
            state.rate_dps = [
                get_f32_le(&p[16..20]).to_degrees(),
                get_f32_le(&p[20..24]).to_degrees(),
                get_f32_le(&p[24..28]).to_degrees(),
            ];
            *attitude_packets += 1;
        }
        MAV_MSG_ID_GLOBAL_POSITION_INT => {
            let p = padded_payload::<28>(msg);
            let lat_e7 = get_i32_le(&p[4..8]);
            let lon_e7 = get_i32_le(&p[8..12]);
            let rel_alt_mm = get_i32_le(&p[16..20]);
            let hdg_cdeg = get_u16_le(&p[26..28]);
            state.gps_has_fix = lat_e7 != 0 || lon_e7 != 0;
            if state.gps_has_fix {
                state.gps_lat = (lat_e7 as f64) * 1e-7;
                state.gps_lon = (lon_e7 as f64) * 1e-7;
            }
            state.altitude_m = (rel_alt_mm as f32) / 1000.0;
            if hdg_cdeg != u16::MAX {
                state.yaw_deg = ((hdg_cdeg as f32) / 100.0) % 360.0;
            }
        }
        MAV_MSG_ID_VFR_HUD => {
            let p = padded_payload::<20>(msg);
            state.ground_speed_mps = get_f32_le(&p[4..8]);
            state.altitude_m = get_f32_le(&p[8..12]);
            state.climb_rate_mps = get_f32_le(&p[12..16]);
            let hdg = get_i16_le(&p[16..18]);
            if hdg >= 0 {
                state.yaw_deg = (hdg as f32) % 360.0;
            }
        }
        MAV_MSG_ID_RC_CHANNELS => {
            let p = padded_payload::<42>(msg);
            let chancount = p[40];
            state.rc_channel_count = chancount;
            state.rc_active = chancount > 0;
            state.rc_protocol = if state.rc_active {
                "MAVLINK".to_string()
            } else {
                "NONE".to_string()
            };
            for i in 0..16 {
                let raw = get_u16_le(&p[4 + i * 2..6 + i * 2]);
                if raw != u16::MAX {
                    state.rc_channels[i] = raw;
                }
            }
        }
        MAV_MSG_ID_PARAM_VALUE => {
            let p = padded_payload::<25>(msg);
            let val = get_f32_le(&p[0..4]);
            let index = get_u16_le(&p[6..8]);
            let name_bytes = &p[8..24];
            let end = name_bytes.iter().position(|&b| b == 0).unwrap_or(16);
            if let Ok(name) = std::str::from_utf8(&name_bytes[..end]) {
                let _ = tx_cli.send(format!("[PARAM_VAL] {} {} {:.6}", index, name, val));
            }
        }
        MAV_MSG_ID_ATTITUDE_TARGET => {
            let p = padded_payload::<37>(msg);
            let q0 = get_f32_le(&p[4..8]);
            let q1 = get_f32_le(&p[8..12]);
            let q2 = get_f32_le(&p[12..16]);
            let q3 = get_f32_le(&p[16..20]);
            let roll = (2.0 * (q0 * q1 + q2 * q3)).atan2(1.0 - 2.0 * (q1 * q1 + q2 * q2));
            let sinp = (2.0 * (q0 * q2 - q3 * q1)).clamp(-1.0, 1.0);
            let pitch = sinp.asin();
            let yaw = (2.0 * (q0 * q3 + q1 * q2)).atan2(1.0 - 2.0 * (q2 * q2 + q3 * q3));
            state.sp_att_deg = [roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees()];
            state.rate_sp_dps = [
                get_f32_le(&p[20..24]).to_degrees(),
                get_f32_le(&p[24..28]).to_degrees(),
                get_f32_le(&p[28..32]).to_degrees(),
            ];
            state.thrust_sp = get_f32_le(&p[32..36]);
            state.ctl_valid = true;
            state.ctl_seq = state.ctl_seq.wrapping_add(1);
        }
        MAV_MSG_ID_SERVO_OUTPUT_RAW => {
            let p = padded_payload::<21>(msg);
            for i in 0..4 {
                state.motor_pwm[i] = get_u16_le(&p[4 + i * 2..6 + i * 2]);
            }
        }
        MAV_MSG_ID_COMMAND_ACK => {
            let p = padded_payload::<10>(msg);
            let cmd = get_u16_le(&p[0..2]);
            let res = p[2];
            let _ = tx_cli.send(format!("[MAV_ACK] cmd={} result={}", cmd, res));
        }
        _ => {}
    }
}

pub fn encode_cli_command_to_mavlink(cmd_str: &str, seq: &mut u8) -> Option<Vec<u8>> {
    let trimmed = cmd_str.trim();
    if trimmed.eq_ignore_ascii_case("param_list") {
        return Some(encode_param_request_list(255, 190, seq, 1, 1));
    }
    if trimmed.eq_ignore_ascii_case("arm") {
        return Some(encode_command_long(
            255,
            190,
            seq,
            1,
            1,
            MAV_CMD_COMPONENT_ARM_DISARM,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
    }
    if trimmed.eq_ignore_ascii_case("disarm") {
        return Some(encode_command_long(
            255,
            190,
            seq,
            1,
            1,
            MAV_CMD_COMPONENT_ARM_DISARM,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
    }
    if trimmed.eq_ignore_ascii_case("takeoff") {
        return Some(encode_command_long(
            255, 190, seq, 1, 1, MAV_CMD_NAV_TAKEOFF,
            [0.0, 0.0, 0.0, f32::NAN, f32::NAN, f32::NAN, 1.5],
        ));
    }
    if trimmed.eq_ignore_ascii_case("land") {
        return Some(encode_command_long(
            255, 190, seq, 1, 1, MAV_CMD_NAV_LAND,
            [0.0, 0.0, 0.0, f32::NAN, f32::NAN, f32::NAN, 0.0],
        ));
    }
    if trimmed.eq_ignore_ascii_case("rtl") {
        return Some(encode_command_long(
            255, 190, seq, 1, 1, MAV_CMD_NAV_RETURN_TO_LAUNCH,
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
    }
    if trimmed.eq_ignore_ascii_case("param_save") {
        // MAV_CMD_PREFLIGHT_STORAGE, param1 = 1 (write all parameters to FRAM)
        return Some(encode_command_long(
            255, 190, seq, 1, 1, MAV_CMD_PREFLIGHT_STORAGE,
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
    }
    if let Some(rest) = trimmed.strip_prefix("param_set ") {
        let mut parts = rest.split_whitespace();
        if let (Some(name), Some(val_str)) = (parts.next(), parts.next()) {
            if let Ok(val) = val_str.parse::<f32>() {
                return Some(encode_param_set(255, 190, seq, 1, 1, name, val));
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_mavlink_v2_param_set_roundtrip() {
        let mut seq = 7u8;
        let pkt = encode_param_set(255, 190, &mut seq, 1, 1, "MC_ROLL_P", 6.5);
        assert_eq!(pkt[0], MAVLINK_V2_STX);

        let mut parser = MavlinkV2Parser::new();
        let mut parsed = None;
        for &b in &pkt {
            if let Some(m) = parser.parse_char(b) {
                parsed = Some(m);
            }
        }
        let msg = parsed.expect("Should decode valid PARAM_SET frame");
        assert_eq!(msg.msgid, MAV_MSG_ID_PARAM_SET);
        assert_eq!(msg.seq, 7);
        assert_eq!(parser.rx_ok_count, 1);
        assert_eq!(parser.rx_crc_err_count, 0);
        let val = get_f32_le(&msg.payload[0..4]);
        assert!((val - 6.5).abs() < 1e-6);
    }

    #[test]
    fn test_mavlink_v2_command_long_roundtrip() {
        let mut seq = 0u8;
        let pkt = encode_cli_command_to_mavlink("arm", &mut seq).unwrap();
        let mut parser = MavlinkV2Parser::new();
        let msg = pkt.iter().filter_map(|&b| parser.parse_char(b)).next().unwrap();
        assert_eq!(msg.msgid, MAV_MSG_ID_COMMAND_LONG);
        let p = padded_payload::<33>(&msg);
        assert_eq!(get_u16_le(&p[28..30]), MAV_CMD_COMPONENT_ARM_DISARM);
        assert!((get_f32_le(&p[0..4]) - 1.0).abs() < 1e-6);
    }
}
