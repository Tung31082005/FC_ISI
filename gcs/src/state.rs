use std::time::Instant;

/// Central flight state structure updated by telemetry and consumed by UI
#[derive(Debug, Clone)]
#[allow(dead_code)]
pub struct FlightState {
    // Connection
    pub connected: bool,
    pub port_name: String,
    pub baud_rate: u32,

    // Sensor Rates
    pub imu_rate_hz: u32,
    pub baro_rate_hz: u32,
    pub mag_rate_hz: u32,

    // Inertial / Attitude
    pub accel_m_s2: [f32; 3],
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub yaw_deg: f32,
    pub heading_cardinal: String,

    // Barometer / Altitude
    pub baro_type: String,
    pub pressure_hpa: f32,
    pub altitude_m: f32,
    pub climb_rate_mps: f32,

    // Magnetometer
    pub mag_gauss: [f32; 3],

    // Safety & System
    pub is_armed: bool,
    pub safety_desc: String,
    pub battery_volt: f32,
    pub battery_soc: u8,
    pub battery_curr_a: f32,
    pub sd_card_info: String,
    pub io_coprocessor: String,

    // GPS Navigation
    pub gps_has_fix: bool,
    pub gps_satellites: u8,
    pub gps_lat: f64,
    pub gps_lon: f64,
    pub ground_speed_mps: f32,

    // Timestamp
    pub flight_time_secs: u32,
    pub last_packet_time: Instant,

    // RC Radio Channels (QGroundControl Style)
    pub rc_active: bool,
    pub rc_protocol: String,
    pub rc_channel_count: u8,
    pub rc_channels: [u16; 16],

    // Control-loop tuning telemetry (USB `CTL:[...]` or MAVLink ATTITUDE_TARGET/SERVO_OUTPUT_RAW)
    /// True once the firmware has sent at least one control-loop sample
    pub ctl_valid: bool,
    /// Incremented on every new control sample (lets the plotter skip duplicates)
    pub ctl_seq: u64,
    /// Attitude setpoint [roll, pitch, yaw] in degrees
    pub sp_att_deg: [f32; 3],
    /// Body-rate setpoint [p, q, r] in deg/s
    pub rate_sp_dps: [f32; 3],
    /// Measured body rate [p, q, r] in deg/s
    pub rate_dps: [f32; 3],
    /// Motor outputs M1..M4 in microseconds
    pub motor_pwm: [u16; 4],
    /// Collective thrust setpoint 0..1
    pub thrust_sp: f32,
    /// Flight mode (0 = STABILIZE, 1 = ALT_HOLD, 2 = ACRO, 3 = POS_HOLD)
    pub flight_mode: u8,

    // Local 3D Position & Velocity (NED: X=North, Y=East, Z=Height_Up) + Optical Flow
    pub pos_valid: bool,
    pub pos_seq: u64,
    pub pos_ned_m: [f32; 3],
    pub vel_ned_mps: [f32; 3],
    pub flow_valid: bool,
    pub flow_quality: u8,
    pub flow_dist_m: f32,
    pub flow_vel_body: [f32; 2],
}

impl Default for FlightState {
    fn default() -> Self {
        Self {
            connected: false,
            port_name: "NONE".to_string(),
            baud_rate: 57600,
            imu_rate_hz: 0,
            baro_rate_hz: 0,
            mag_rate_hz: 0,
            accel_m_s2: [0.0, 0.0, 9.81],
            roll_deg: 0.0,
            pitch_deg: 0.0,
            yaw_deg: 0.0,
            heading_cardinal: "N".to_string(),
            baro_type: "MS5611".to_string(),
            pressure_hpa: 1013.25,
            altitude_m: 0.0,
            climb_rate_mps: 0.0,
            mag_gauss: [0.0, 0.0, 0.0],
            is_armed: false,
            safety_desc: "DISARMED".to_string(),
            battery_volt: 0.0,
            battery_soc: 0,
            battery_curr_a: 0.0,
            sd_card_info: "NO_SD".to_string(),
            io_coprocessor: "UNKNOWN".to_string(),
            gps_has_fix: false,
            gps_satellites: 0,
            gps_lat: 0.0,
            gps_lon: 0.0,
            ground_speed_mps: 0.0,
            flight_time_secs: 0,
            last_packet_time: Instant::now(),
            rc_active: false,
            rc_protocol: "NONE".to_string(),
            rc_channel_count: 0,
            rc_channels: [1500; 16],
            ctl_valid: false,
            ctl_seq: 0,
            sp_att_deg: [0.0; 3],
            rate_sp_dps: [0.0; 3],
            rate_dps: [0.0; 3],
            motor_pwm: [0; 4],
            thrust_sp: 0.0,
            flight_mode: 0,
            pos_valid: false,
            pos_seq: 0,
            pos_ned_m: [0.0; 3],
            vel_ned_mps: [0.0; 3],
            flow_valid: false,
            flow_quality: 0,
            flow_dist_m: 0.0,
            flow_vel_body: [0.0; 2],
        }
    }
}
