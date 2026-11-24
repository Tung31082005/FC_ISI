//! Actuator & Pin Configuration Subsystem (QGroundControl Style)
//! Manages Airframe geometries, Physical Pin Assignments (MAIN 1..8, AUX 1..6),
//! PWM parameters, and Bench Testing interlocks for Pixhawk 2.4.8.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EscCalState {
    Idle,
    HighThrottleWaitBattery,
    LowThrottleWaitBeeps,
    Completed,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum PinFunction {
    Disabled,
    Motor1,
    Motor2,
    Motor3,
    Motor4,
    Motor5,
    Motor6,
    Motor7,
    Motor8,
    Servo1,      // Aileron / Roll Gimbal
    Servo2,      // Elevator / Pitch Gimbal
    Servo3,      // Rudder / Yaw Gimbal
    Servo4,      // Flaps / Payload Gripper
    RcPass1,     // Direct RC CH1 Passthrough
    RcPass2,
    RcPass3,
    RcPass4,
    RcPass5,
    RcPass6,
    RcPass7,
    RcPass8,
    CameraTrigger,
    LandingGear,
}

impl PinFunction {
    pub fn name(&self) -> &'static str {
        match self {
            Self::Disabled => "Disabled",
            Self::Motor1 => "Motor 1 (Front-Right CW)",
            Self::Motor2 => "Motor 2 (Rear-Left CW)",
            Self::Motor3 => "Motor 3 (Front-Left CCW)",
            Self::Motor4 => "Motor 4 (Rear-Right CCW)",
            Self::Motor5 => "Motor 5",
            Self::Motor6 => "Motor 6",
            Self::Motor7 => "Motor 7",
            Self::Motor8 => "Motor 8",
            Self::Servo1 => "Servo 1 (Aileron / Roll)",
            Self::Servo2 => "Servo 2 (Elevator / Pitch)",
            Self::Servo3 => "Servo 3 (Rudder / Yaw)",
            Self::Servo4 => "Servo 4 (Flap / Payload)",
            Self::RcPass1 => "RC Pass-through CH1",
            Self::RcPass2 => "RC Pass-through CH2",
            Self::RcPass3 => "RC Pass-through CH3",
            Self::RcPass4 => "RC Pass-through CH4",
            Self::RcPass5 => "RC Pass-through CH5",
            Self::RcPass6 => "RC Pass-through CH6",
            Self::RcPass7 => "RC Pass-through CH7",
            Self::RcPass8 => "RC Pass-through CH8",
            Self::CameraTrigger => "Camera Shutter / Trigger",
            Self::LandingGear => "Landing Gear Retract",
        }
    }

    pub fn short_name(&self) -> &'static str {
        match self {
            Self::Disabled => "DISABLED",
            Self::Motor1 => "MOTOR 1",
            Self::Motor2 => "MOTOR 2",
            Self::Motor3 => "MOTOR 3",
            Self::Motor4 => "MOTOR 4",
            Self::Motor5 => "MOTOR 5",
            Self::Motor6 => "MOTOR 6",
            Self::Motor7 => "MOTOR 7",
            Self::Motor8 => "MOTOR 8",
            Self::Servo1 => "SERVO 1",
            Self::Servo2 => "SERVO 2",
            Self::Servo3 => "SERVO 3",
            Self::Servo4 => "SERVO 4",
            Self::RcPass1 => "RC CH1",
            Self::RcPass2 => "RC CH2",
            Self::RcPass3 => "RC CH3",
            Self::RcPass4 => "RC CH4",
            Self::RcPass5 => "RC CH5",
            Self::RcPass6 => "RC CH6",
            Self::RcPass7 => "RC CH7",
            Self::RcPass8 => "RC CH8",
            Self::CameraTrigger => "CAM TRIG",
            Self::LandingGear => "GEAR",
        }
    }

    pub fn is_motor(&self) -> bool {
        matches!(
            self,
            Self::Motor1
                | Self::Motor2
                | Self::Motor3
                | Self::Motor4
                | Self::Motor5
                | Self::Motor6
                | Self::Motor7
                | Self::Motor8
        )
    }

    pub fn motor_number(&self) -> Option<u8> {
        match self {
            Self::Motor1 => Some(1),
            Self::Motor2 => Some(2),
            Self::Motor3 => Some(3),
            Self::Motor4 => Some(4),
            Self::Motor5 => Some(5),
            Self::Motor6 => Some(6),
            Self::Motor7 => Some(7),
            Self::Motor8 => Some(8),
            _ => None,
        }
    }

    pub const ALL: &'static [PinFunction] = &[
        PinFunction::Disabled,
        PinFunction::Motor1,
        PinFunction::Motor2,
        PinFunction::Motor3,
        PinFunction::Motor4,
        PinFunction::Motor5,
        PinFunction::Motor6,
        PinFunction::Servo1,
        PinFunction::Servo2,
        PinFunction::Servo3,
        PinFunction::Servo4,
        PinFunction::RcPass1,
        PinFunction::RcPass2,
        PinFunction::RcPass3,
        PinFunction::RcPass4,
        PinFunction::RcPass5,
        PinFunction::RcPass6,
        PinFunction::CameraTrigger,
        PinFunction::LandingGear,
    ];
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[allow(dead_code)]
pub enum AirframeType {
    QuadX,
    QuadPlus,
    HexaX,
    OctoX,
    FixedWing,
}

#[allow(dead_code)]
impl AirframeType {
    pub fn name(&self) -> &'static str {
        match self {
            Self::QuadX => "Quadcopter X (Standard)",
            Self::QuadPlus => "Quadcopter + (Cross)",
            Self::HexaX => "Hexacopter X",
            Self::OctoX => "Octocopter X",
            Self::FixedWing => "Fixed-Wing / Standard Plane",
        }
    }

    pub fn short_code(&self) -> &'static str {
        match self {
            Self::QuadX => "QUAD-X",
            Self::QuadPlus => "QUAD-+",
            Self::HexaX => "HEXA-X",
            Self::OctoX => "OCTO-X",
            Self::FixedWing => "PLANE",
        }
    }

    pub fn motor_count(&self) -> usize {
        match self {
            Self::QuadX | Self::QuadPlus => 4,
            Self::HexaX => 6,
            Self::OctoX => 8,
            Self::FixedWing => 1,
        }
    }

    pub fn next(&self) -> Self {
        match self {
            Self::QuadX => Self::QuadPlus,
            Self::QuadPlus => Self::HexaX,
            Self::HexaX => Self::OctoX,
            Self::OctoX => Self::FixedWing,
            Self::FixedWing => Self::QuadX,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PinOutputConfig {
    pub pin_index: u8,
    pub name: &'static str,
    pub hardware: &'static str,
    pub function: PinFunction,
    pub min_us: u16,
    pub max_us: u16,
    pub disarmed_us: u16,
    pub reversed: bool,
    pub current_pwm: u16,
}

impl PinOutputConfig {
    pub fn new(pin_index: u8, name: &'static str, hardware: &'static str, function: PinFunction) -> Self {
        Self {
            pin_index,
            name,
            hardware,
            function,
            min_us: 1000,
            max_us: 2000,
            disarmed_us: 900,
            reversed: false,
            current_pwm: 900,
        }
    }
}

#[allow(dead_code)]
pub struct ActuatorConfig {
    pub airframe: AirframeType,
    pub main_pins: [PinOutputConfig; 8],
    pub aux_pins: [PinOutputConfig; 6],

    // Bench Testing Controls (QGC Motor Test)
    pub safety_unlocked: bool,
    pub all_motors_throttle: f32,
    pub motor_throttles: [f32; 8],
    pub test_duration_sec: f32,

    // ESC Calibration Wizard
    pub esc_cal_mode_active: bool,
    pub esc_cal_unlocked: bool,
    pub esc_cal_state: EscCalState,

    // UI Interactive Selection
    pub selected_pin: Option<usize>, // 0..7 for MAIN, 8..13 for AUX
    pub has_unsaved_changes: bool,
    pub status_message: String,
    pub status_time: Option<std::time::Instant>,

    // Rate Limiting for Serial Dispatch
    pub last_dispatch_time: Option<std::time::Instant>,
    pub last_motor_dispatch: [Option<std::time::Instant>; 8],
}

impl ActuatorConfig {
    pub fn new() -> Self {
        Self::default_quad_x()
    }

    /// Load default Quad-X layout (Standard QGC / PX4 / ArduPilot layout for Pixhawk 2.4.8)
    pub fn default_quad_x() -> Self {
        let main_pins = [
            PinOutputConfig::new(1, "MAIN 1", "PX4IO CH1 (STM32F100)", PinFunction::Motor1),
            PinOutputConfig::new(2, "MAIN 2", "PX4IO CH2 (STM32F100)", PinFunction::Motor2),
            PinOutputConfig::new(3, "MAIN 3", "PX4IO CH3 (STM32F100)", PinFunction::Motor3),
            PinOutputConfig::new(4, "MAIN 4", "PX4IO CH4 (STM32F100)", PinFunction::Motor4),
            PinOutputConfig::new(5, "MAIN 5", "PX4IO CH5 (STM32F100)", PinFunction::Disabled),
            PinOutputConfig::new(6, "MAIN 6", "PX4IO CH6 (STM32F100)", PinFunction::Disabled),
            PinOutputConfig::new(7, "MAIN 7", "PX4IO CH7 (STM32F100)", PinFunction::Disabled),
            PinOutputConfig::new(8, "MAIN 8", "PX4IO CH8 (STM32F100)", PinFunction::Disabled),
        ];

        let aux_pins = [
            PinOutputConfig::new(1, "AUX 1", "FMU TIM1_CH1 (PE14)", PinFunction::Servo1),
            PinOutputConfig::new(2, "AUX 2", "FMU TIM1_CH2 (PE13)", PinFunction::Servo2),
            PinOutputConfig::new(3, "AUX 3", "FMU TIM1_CH3 (PE11)", PinFunction::CameraTrigger),
            PinOutputConfig::new(4, "AUX 4", "FMU TIM1_CH4 (PE9)", PinFunction::RcPass6),
            PinOutputConfig::new(5, "AUX 5", "FMU TIM4_CH2 (PD13)", PinFunction::Disabled),
            PinOutputConfig::new(6, "AUX 6", "FMU TIM4_CH3 (PD14)", PinFunction::Disabled),
        ];

        Self {
            airframe: AirframeType::QuadX,
            main_pins,
            aux_pins,
            safety_unlocked: false,
            all_motors_throttle: 0.0,
            motor_throttles: [0.0; 8],
            test_duration_sec: 3.0,
            esc_cal_mode_active: false,
            esc_cal_unlocked: false,
            esc_cal_state: EscCalState::Idle,
            selected_pin: None,
            has_unsaved_changes: false,
            status_message: "Loaded Standard Quad-X Profile".to_string(),
            status_time: Some(std::time::Instant::now()),
            last_dispatch_time: None,
            last_motor_dispatch: [None; 8],
        }
    }

    /// Load default Hexa-X layout
    pub fn default_hexa_x(&mut self) {
        self.airframe = AirframeType::HexaX;
        self.main_pins[0].function = PinFunction::Motor1;
        self.main_pins[1].function = PinFunction::Motor2;
        self.main_pins[2].function = PinFunction::Motor3;
        self.main_pins[3].function = PinFunction::Motor4;
        self.main_pins[4].function = PinFunction::Motor5;
        self.main_pins[5].function = PinFunction::Motor6;
        self.main_pins[6].function = PinFunction::Disabled;
        self.main_pins[7].function = PinFunction::Disabled;
        self.has_unsaved_changes = true;
        self.set_status("Applied Hexacopter X Preset (M1..M6 on MAIN 1..6)");
    }

    /// Load default Fixed-Wing layout
    pub fn default_fixed_wing(&mut self) {
        self.airframe = AirframeType::FixedWing;
        self.main_pins[0].function = PinFunction::Motor1; // Throttle
        self.main_pins[1].function = PinFunction::Servo1; // Aileron
        self.main_pins[2].function = PinFunction::Servo2; // Elevator
        self.main_pins[3].function = PinFunction::Servo3; // Rudder
        self.main_pins[4].function = PinFunction::Servo4; // Flaps
        self.main_pins[5].function = PinFunction::Disabled;
        self.main_pins[6].function = PinFunction::Disabled;
        self.main_pins[7].function = PinFunction::Disabled;
        self.has_unsaved_changes = true;
        self.set_status("Applied Fixed-Wing Preset (M1: Throttle, S1: Aileron, S2: Elevator, S3: Rudder)");
    }

    /// Find which physical pin is assigned to a specific motor number (1..8)
    pub fn find_motor_pin(&self, motor_idx: u8) -> Option<(&'static str, &'static str)> {
        for p in &self.main_pins {
            if p.function.motor_number() == Some(motor_idx) {
                return Some((p.name, p.hardware));
            }
        }
        for p in &self.aux_pins {
            if p.function.motor_number() == Some(motor_idx) {
                return Some((p.name, p.hardware));
            }
        }
        None
    }

    pub fn set_status(&mut self, msg: &str) {
        self.status_message = msg.to_string();
        self.status_time = Some(std::time::Instant::now());
    }
}
