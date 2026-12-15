/// Parameter data model, catalog, and synchronization for Pixhawk 2.4.8 (FRAM FM25V02A).
/// Provides a QGroundControl-style parameter management experience in native Rust.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamCategory {
    All,
    Sensors,
    Attitude,
    Rate,
    Safety,
    Radio,
}

impl ParamCategory {
    pub fn name(&self) -> &'static str {
        match self {
            Self::All => "All Parameters",
            Self::Sensors => "Sensors / Compass",
            Self::Attitude => "Attitude PID",
            Self::Rate => "Rate PID",
            Self::Safety => "Safety & Circuit Breakers",
            Self::Radio => "RC Transmitter Mapping",
        }
    }

    pub fn icon(&self) -> &'static str {
        match self {
            Self::All => "☰",
            Self::Sensors => "🧭",
            Self::Attitude => "📐",
            Self::Rate => "⚡",
            Self::Safety => "🛡",
            Self::Radio => "📻",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ParamOption {
    pub value: f32,
    pub label: &'static str,
}

#[derive(Debug, Clone)]
pub struct ParamItem {
    pub id: usize,
    pub name: String,
    pub val: f32,
    pub edit_str: String,
    pub default_val: f32,
    pub min_val: f32,
    pub max_val: f32,
    pub category: ParamCategory,
    pub description: &'static str,
    pub unit: &'static str,
    pub options: Vec<ParamOption>,
    pub pending_set: bool,
}

impl ParamItem {
    pub fn new(
        id: usize,
        name: &str,
        default_val: f32,
        min_val: f32,
        max_val: f32,
        category: ParamCategory,
        description: &'static str,
        unit: &'static str,
        options: Vec<(f32, &'static str)>,
    ) -> Self {
        Self {
            id,
            name: name.to_string(),
            val: default_val,
            edit_str: format!("{:.4}", default_val),
            default_val,
            min_val,
            max_val,
            category,
            description,
            unit,
            options: options.into_iter().map(|(value, label)| ParamOption { value, label }).collect(),
            pending_set: false,
        }
    }

    pub fn set_value(&mut self, new_val: f32) {
        let clamped = new_val.clamp(self.min_val, self.max_val);
        self.val = clamped;
        self.edit_str = if self.options.is_empty() {
            format!("{:.4}", clamped)
        } else {
            format!("{:.0}", clamped)
        };
        self.pending_set = false;
    }

    pub fn is_modified(&self) -> bool {
        (self.val - self.default_val).abs() > 0.0001
    }
}

pub struct ParamManager {
    pub params: Vec<ParamItem>,
    pub selected_category: ParamCategory,
    pub search_query: String,
    pub status_msg: String,
    pub status_is_err: bool,
}

impl Default for ParamManager {
    fn default() -> Self {
        Self::new()
    }
}

impl ParamManager {
    pub fn new() -> Self {
        let mut mgr = Self {
            params: Vec::new(),
            selected_category: ParamCategory::All,
            search_query: String::new(),
            status_msg: "Ready. Click 'Refresh from FC' to sync with Pixhawk FRAM.".to_string(),
            status_is_err: false,
        };
        mgr.init_default_catalog();
        mgr
    }

    fn init_default_catalog(&mut self) {
        let p = &mut self.params;
        p.clear();

        // 0..3: Roll Rate PID
        p.push(ParamItem::new(
            0, "MC_RR_P", 0.150, 0.01, 1.00, ParamCategory::Rate,
            "Roll rate PID Proportional gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            1, "MC_RR_I", 0.050, 0.00, 0.50, ParamCategory::Rate,
            "Roll rate PID Integral gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            2, "MC_RR_D", 0.003, 0.00, 0.05, ParamCategory::Rate,
            "Roll rate PID Derivative gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            3, "MC_RR_MAX", 220.0, 50.0, 500.0, ParamCategory::Rate,
            "Maximum roll angular rate limit.", "deg/s", vec![]
        ));

        // 4..7: Pitch Rate PID
        p.push(ParamItem::new(
            4, "MC_PR_P", 0.150, 0.01, 1.00, ParamCategory::Rate,
            "Pitch rate PID Proportional gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            5, "MC_PR_I", 0.050, 0.00, 0.50, ParamCategory::Rate,
            "Pitch rate PID Integral gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            6, "MC_PR_D", 0.003, 0.00, 0.05, ParamCategory::Rate,
            "Pitch rate PID Derivative gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            7, "MC_PR_MAX", 220.0, 50.0, 500.0, ParamCategory::Rate,
            "Maximum pitch angular rate limit.", "deg/s", vec![]
        ));

        // 8..11: Yaw Rate PID
        p.push(ParamItem::new(
            8, "MC_YR_P", 0.200, 0.01, 1.00, ParamCategory::Rate,
            "Yaw rate PID Proportional gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            9, "MC_YR_I", 0.100, 0.00, 0.50, ParamCategory::Rate,
            "Yaw rate PID Integral gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            10, "MC_YR_D", 0.000, 0.00, 0.05, ParamCategory::Rate,
            "Yaw rate PID Derivative gain.", "", vec![]
        ));
        p.push(ParamItem::new(
            11, "MC_YR_MAX", 180.0, 50.0, 360.0, ParamCategory::Rate,
            "Maximum yaw angular rate limit.", "deg/s", vec![]
        ));

        // 12..15: Attitude Angle PID
        p.push(ParamItem::new(
            12, "MC_ROLL_P", 6.500, 1.00, 15.00, ParamCategory::Attitude,
            "Attitude outer-loop Roll angle tracking P-gain.", "1/s", vec![]
        ));
        p.push(ParamItem::new(
            13, "MC_PITCH_P", 6.500, 1.00, 15.00, ParamCategory::Attitude,
            "Attitude outer-loop Pitch angle tracking P-gain.", "1/s", vec![]
        ));
        p.push(ParamItem::new(
            14, "MC_YAW_P", 2.500, 0.50, 10.00, ParamCategory::Attitude,
            "Attitude outer-loop Yaw angle tracking P-gain.", "1/s", vec![]
        ));
        p.push(ParamItem::new(
            15, "MC_MAX_ANG", 35.0, 10.0, 60.0, ParamCategory::Attitude,
            "Maximum tilt angle limit in angle-stabilized flight modes.", "deg", vec![]
        ));

        // 16..18: Safety & Battery Limits
        p.push(ParamItem::new(
            16, "BAT_WARN_V", 10.80, 6.00, 25.00, ParamCategory::Safety,
            "Battery low voltage threshold for warning buzzer/LED notifications.", "V", vec![]
        ));
        p.push(ParamItem::new(
            17, "BAT_CRIT_V", 10.20, 6.00, 25.00, ParamCategory::Safety,
            "Battery critical voltage threshold for automated Failsafe RTL/landing.", "V", vec![]
        ));
        p.push(ParamItem::new(
            18, "RC_DEADBAND", 0.040, 0.01, 0.15, ParamCategory::Safety,
            "RC stick center deadband threshold (+/- 4%).", "ratio", vec![]
        ));

        // 19..25: Compass & Sensors (QGC Style Manual Selection)
        p.push(ParamItem::new(
            19, "CAL_MAG_PRIO", 1.0, 0.0, 2.0, ParamCategory::Sensors,
            "Primary active magnetometer source selection. 1=Force External HMC5883L (GPS Mast), 2=Force Internal IST8310 (Onboard), 0=Auto Fallback.", "enum",
            vec![
                (1.0, "1: External HMC5883L (GPS Mast - Primary)"),
                (2.0, "2: Internal IST8310 (Onboard - Secondary)"),
                (0.0, "0: Auto Fallback (Ext -> Int)"),
            ]
        ));
        p.push(ParamItem::new(
            20, "CAL_MAG_ROT", 1.0, 0.0, 5.0, ParamCategory::Sensors,
            "External magnetometer orientation relative to aircraft body frame.", "enum",
            vec![
                (0.0, "0: ROTATION_NONE"),
                (1.0, "1: ROTATION_ROLL_180 (GPS Mast Standard)"),
                (2.0, "2: ROTATION_ROLL_180_YAW_90"),
                (3.0, "3: ROTATION_YAW_90"),
                (4.0, "4: ROTATION_YAW_180"),
                (5.0, "5: ROTATION_YAW_270"),
            ]
        ));
        p.push(ParamItem::new(
            21, "CAL_MAG0_EN", 1.0, 0.0, 1.0, ParamCategory::Sensors,
            "Enable External Magnetometer on I2C1 (Honeywell HMC5883L / LIS3MDL).", "bool",
            vec![
                (1.0, "1: Enabled"),
                (0.0, "0: Disabled"),
            ]
        ));
        p.push(ParamItem::new(
            22, "CAL_MAG1_EN", 1.0, 0.0, 1.0, ParamCategory::Sensors,
            "Enable Internal Magnetometer on I2C2 (iSentek IST8310).", "bool",
            vec![
                (1.0, "1: Enabled"),
                (0.0, "0: Disabled"),
            ]
        ));
        p.push(ParamItem::new(
            23, "CAL_MAG0_XOFF", 0.000, -2.00, 2.00, ParamCategory::Sensors,
            "External magnetometer Hard-Iron bias offset on X axis.", "Gauss", vec![]
        ));
        p.push(ParamItem::new(
            24, "CAL_MAG0_YOFF", 0.000, -2.00, 2.00, ParamCategory::Sensors,
            "External magnetometer Hard-Iron bias offset on Y axis.", "Gauss", vec![]
        ));
        p.push(ParamItem::new(
            25, "CAL_MAG0_ZOFF", 0.000, -2.00, 2.00, ParamCategory::Sensors,
            "External magnetometer Hard-Iron bias offset on Z axis.", "Gauss", vec![]
        ));

        // 26..31: Accelerometer Calibration
        p.push(ParamItem::new(
            26, "CAL_ACC0_XOFF", 0.000, -5.00, 5.00, ParamCategory::Sensors,
            "Accelerometer X-axis zero-g offset bias.", "m/s^2", vec![]
        ));
        p.push(ParamItem::new(
            27, "CAL_ACC0_YOFF", 0.000, -5.00, 5.00, ParamCategory::Sensors,
            "Accelerometer Y-axis zero-g offset bias.", "m/s^2", vec![]
        ));
        p.push(ParamItem::new(
            28, "CAL_ACC0_ZOFF", 0.000, -5.00, 5.00, ParamCategory::Sensors,
            "Accelerometer Z-axis zero-g offset bias.", "m/s^2", vec![]
        ));
        p.push(ParamItem::new(
            29, "CAL_ACC0_XSCALE", 1.000, 0.80, 1.20, ParamCategory::Sensors,
            "Accelerometer X-axis scale factor multiplier.", "scale", vec![]
        ));
        p.push(ParamItem::new(
            30, "CAL_ACC0_YSCALE", 1.000, 0.80, 1.20, ParamCategory::Sensors,
            "Accelerometer Y-axis scale factor multiplier.", "scale", vec![]
        ));
        p.push(ParamItem::new(
            31, "CAL_ACC0_ZSCALE", 1.000, 0.80, 1.20, ParamCategory::Sensors,
            "Accelerometer Z-axis scale factor multiplier.", "scale", vec![]
        ));

        // 32: Circuit Breaker (PX4 Standard)
        p.push(ParamItem::new(
            32, "CBRK_IO_SAFETY", 22027.0, 0.0, 22027.0, ParamCategory::Safety,
            "PX4 Circuit breaker: 22027 disables physical IO safety button requirement for bench testing.", "enum",
            vec![
                (22027.0, "22027: Bypassed / Disabled Button Requirement"),
                (0.0, "0: Enforce Physical Safety Button"),
            ]
        ));

        // 33..37: RC Channel Mapping (PX4 Standard 1..16, 0=Disabled)
        p.push(ParamItem::new(
            33, "RC_MAP_ARM_SW", 5.0, 0.0, 16.0, ParamCategory::Radio,
            "RC channel mapped to ARM / DISARM toggle switch (1-based, 0=Disabled).", "chan",
            vec![
                (0.0, "0: Disabled"),
                (5.0, "CH5 (Default Arm)"),
                (6.0, "CH6"),
                (7.0, "CH7"),
                (8.0, "CH8"),
                (9.0, "CH9"),
                (10.0, "CH10"),
            ]
        ));
        p.push(ParamItem::new(
            34, "RC_MAP_MODE_SW", 6.0, 0.0, 16.0, ParamCategory::Radio,
            "RC channel mapped to FLIGHT MODE 3-position switch.", "chan",
            vec![
                (0.0, "0: Disabled"),
                (5.0, "CH5"),
                (6.0, "CH6 (Default Mode)"),
                (7.0, "CH7"),
                (8.0, "CH8"),
                (9.0, "CH9"),
                (10.0, "CH10"),
            ]
        ));
        p.push(ParamItem::new(
            35, "RC_MAP_RTL_SW", 7.0, 0.0, 16.0, ParamCategory::Radio,
            "RC channel mapped to RETURN TO HOME (RTL) switch.", "chan",
            vec![
                (0.0, "0: Disabled"),
                (5.0, "CH5"),
                (6.0, "CH6"),
                (7.0, "CH7 (Default RTL)"),
                (8.0, "CH8"),
                (9.0, "CH9"),
                (10.0, "CH10"),
            ]
        ));
        p.push(ParamItem::new(
            36, "RC_MAP_KILL_SW", 8.0, 0.0, 16.0, ParamCategory::Radio,
            "RC channel mapped to EMERGENCY STOP (KILL) switch.", "chan",
            vec![
                (0.0, "0: Disabled"),
                (5.0, "CH5"),
                (6.0, "CH6"),
                (7.0, "CH7"),
                (8.0, "CH8 (Default Kill)"),
                (9.0, "CH9"),
                (10.0, "CH10"),
            ]
        ));
        p.push(ParamItem::new(
            37, "RC_MAP_BEEP_SW", 9.0, 0.0, 16.0, ParamCategory::Radio,
            "RC channel mapped to BEEPER alarm button.", "chan",
            vec![
                (0.0, "0: Disabled"),
                (5.0, "CH5"),
                (6.0, "CH6"),
                (7.0, "CH7"),
                (8.0, "CH8"),
                (9.0, "CH9 (Default Beeper)"),
                (10.0, "CH10"),
            ]
        ));

        // 38..40: Gyroscope Calibration (deg/s)
        p.push(ParamItem::new(
            38, "CAL_GYRO0_XOFF", 0.000, -20.00, 20.00, ParamCategory::Sensors,
            "Gyroscope X-axis zero-rate bias offset.", "deg/s", vec![]
        ));
        p.push(ParamItem::new(
            39, "CAL_GYRO0_YOFF", 0.000, -20.00, 20.00, ParamCategory::Sensors,
            "Gyroscope Y-axis zero-rate bias offset.", "deg/s", vec![]
        ));
        p.push(ParamItem::new(
            40, "CAL_GYRO0_ZOFF", 0.000, -20.00, 20.00, ParamCategory::Sensors,
            "Gyroscope Z-axis zero-rate bias offset.", "deg/s", vec![]
        ));

        // 41..43: Flight Mode Switch Slots (PX4-style POS 1 / POS 2 / POS 3)
        let flt_opts = vec![
            (0.0, "0: STABILIZE"),
            (1.0, "1: ALT_HOLD"),
            (2.0, "2: ACRO"),
            (3.0, "3: POS_HOLD"),
        ];
        p.push(ParamItem::new(
            41, "FLT_MODE1", 0.0, 0.0, 3.0, ParamCategory::Radio,
            "Flight Mode for 3-pos switch POS 1 (< 1300us).", "mode", flt_opts.clone()
        ));
        p.push(ParamItem::new(
            42, "FLT_MODE2", 1.0, 0.0, 3.0, ParamCategory::Radio,
            "Flight Mode for 3-pos switch POS 2 (1300..1700us).", "mode", flt_opts.clone()
        ));
        p.push(ParamItem::new(
            43, "FLT_MODE3", 2.0, 0.0, 3.0, ParamCategory::Radio,
            "Flight Mode for 3-pos switch POS 3 (> 1700us).", "mode", flt_opts
        ));

        // 44..50: Altitude Hold / Vertical Control (appended in firmware, FRAM-compatible)
        p.push(ParamItem::new(
            44, "MPC_THR_HOVER", 0.45, 0.15, 0.80, ParamCategory::Attitude,
            "Hover throttle (learned in flight, saved on disarm). Stick centre = this value.", "norm", vec![]
        ));
        p.push(ParamItem::new(
            45, "MPC_HOVER_LRN", 1.0, 0.0, 1.0, ParamCategory::Attitude,
            "Learn hover throttle in flight.", "bool", vec![(0.0, "0: Fixed"), (1.0, "1: Learn")]
        ));
        p.push(ParamItem::new(
            46, "MPC_THR_CURVE", 0.0, 0.0, 1.0, ParamCategory::Attitude,
            "STABILIZE throttle curve.", "enum", vec![(0.0, "0: Stick 50% = hover"), (1.0, "1: Linear")]
        ));
        p.push(ParamItem::new(
            47, "MPC_Z_P", 1.0, 0.10, 3.00, ParamCategory::Attitude,
            "ALT_HOLD height error -> climb rate gain.", "1/s", vec![]
        ));
        p.push(ParamItem::new(
            48, "MPC_Z_VEL_P", 4.0, 0.50, 15.0, ParamCategory::Attitude,
            "ALT_HOLD climb-rate P gain.", "(m/s2)/(m/s)", vec![]
        ));
        p.push(ParamItem::new(
            49, "MPC_Z_VEL_I", 2.0, 0.00, 6.00, ParamCategory::Attitude,
            "ALT_HOLD climb-rate I gain.", "(m/s2)/m", vec![]
        ));
        p.push(ParamItem::new(
            50, "MPC_Z_VEL_D", 0.0, 0.00, 2.00, ParamCategory::Attitude,
            "ALT_HOLD climb-rate D gain.", "", vec![]
        ));

        // 51..52: Level-horizon trim (CLI `cal_level`)
        p.push(ParamItem::new(
            51, "SENS_BOARD_X_OFF", 0.0, -10.0, 10.0, ParamCategory::Sensors,
            "Board roll trim (AHRS roll when frame is level). Set by cal_level.", "deg", vec![]
        ));
        p.push(ParamItem::new(
            52, "SENS_BOARD_Y_OFF", 0.0, -10.0, 10.0, ParamCategory::Sensors,
            "Board pitch trim (AHRS pitch when frame is level). Set by cal_level.", "deg", vec![]
        ));

        // 53..56: Horizontal Position Hold / Loiter Control (PX4 MPC_XY_*)
        p.push(ParamItem::new(
            53, "MPC_XY_P", 0.80, 0.10, 3.00, ParamCategory::Attitude,
            "POS_HOLD horizontal position error -> velocity gain.", "1/s", vec![]
        ));
        p.push(ParamItem::new(
            54, "MPC_XY_VEL_P", 1.60, 0.20, 6.00, ParamCategory::Attitude,
            "POS_HOLD horizontal velocity P gain.", "(m/s2)/(m/s)", vec![]
        ));
        p.push(ParamItem::new(
            55, "MPC_XY_VEL_I", 0.35, 0.00, 3.00, ParamCategory::Attitude,
            "POS_HOLD horizontal velocity I gain.", "(m/s2)/m", vec![]
        ));
        p.push(ParamItem::new(
            56, "MPC_XY_VEL_D", 0.08, 0.00, 1.00, ParamCategory::Attitude,
            "POS_HOLD horizontal velocity D gain.", "", vec![]
        ));
    }

    /// Parse machine-parseable `[PARAM_VAL] <id> <name> <val> <def> <min> <max>` from Pixhawk CLI
    pub fn parse_cli_line(&mut self, line: &str) -> bool {
        let trimmed = line.trim();
        if trimmed.starts_with("[PARAM_VAL]") {
            let tokens: Vec<&str> = trimmed.split_whitespace().collect();
            if tokens.len() >= 4 {
                let id_res = tokens[1].parse::<usize>();
                let name = tokens[2];
                let val_res = tokens[3].parse::<f32>();

                if let (Ok(id), Ok(val)) = (id_res, val_res) {
                    if let Some(param) = self.params.iter_mut().find(|p| p.id == id || p.name.eq_ignore_ascii_case(name)) {
                        param.set_value(val);
                        if tokens.len() >= 7 {
                            if let (Ok(def), Ok(min), Ok(max)) = (tokens[4].parse::<f32>(), tokens[5].parse::<f32>(), tokens[6].parse::<f32>()) {
                                param.default_val = def;
                                param.min_val = min;
                                param.max_val = max;
                            }
                        }
                        self.status_msg = format!("Synced parameter [{:02}] {} = {:.4}", id, name, val);
                        self.status_is_err = false;
                        return true;
                    } else {
                        // Dynamically append any uncatalogued parameter reported by Pixhawk CLI
                        let def_val = tokens.get(4).and_then(|s| s.parse::<f32>().ok()).unwrap_or(val);
                        let min_val = tokens.get(5).and_then(|s| s.parse::<f32>().ok()).unwrap_or(0.0);
                        let max_val = tokens.get(6).and_then(|s| s.parse::<f32>().ok()).unwrap_or(100.0);
                        let mut new_p = ParamItem::new(
                            id,
                            name,
                            def_val,
                            min_val,
                            max_val,
                            ParamCategory::All,
                            "Dynamic flight parameter from Pixhawk",
                            "",
                            vec![],
                        );
                        new_p.set_value(val);
                        self.params.push(new_p);
                        self.status_msg = format!("Discovered parameter [{:02}] {} = {:.4}", id, name, val);
                        self.status_is_err = false;
                        return true;
                    }
                }
            }
        } else if trimmed.starts_with("[OK] Parameter") || trimmed.starts_with("[PARAM]") {
            self.status_msg = trimmed.to_string();
            self.status_is_err = false;
            return true;
        } else if trimmed.starts_with("[ERROR] Failed to save") || trimmed.starts_with("[ERROR] Parameter") {
            self.status_msg = trimmed.to_string();
            self.status_is_err = true;
            return true;
        }
        false
    }

    pub fn get_filtered_params(&self) -> Vec<usize> {
        let query = self.search_query.trim().to_lowercase();
        self.params
            .iter()
            .enumerate()
            .filter(|(_, p)| {
                // Category match
                let cat_match = match self.selected_category {
                    ParamCategory::All => true,
                    cat => p.category == cat,
                };
                if !cat_match {
                    return false;
                }
                // Search query match
                if query.is_empty() {
                    true
                } else {
                    p.name.to_lowercase().contains(&query)
                        || p.description.to_lowercase().contains(&query)
                        || p.id.to_string() == query
                }
            })
            .map(|(idx, _)| idx)
            .collect()
    }

    pub fn category_count(&self, cat: ParamCategory) -> usize {
        match cat {
            ParamCategory::All => self.params.len(),
            _ => self.params.iter().filter(|p| p.category == cat).count(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_param_default_catalog_initialization() {
        let mgr = ParamManager::new();
        assert_eq!(mgr.params.len(), 53);
        assert_eq!(mgr.category_count(ParamCategory::Sensors), 18);
        assert_eq!(mgr.category_count(ParamCategory::Attitude), 11);
        assert_eq!(mgr.category_count(ParamCategory::Rate), 12);
        assert_eq!(mgr.category_count(ParamCategory::Safety), 4);
        assert_eq!(mgr.category_count(ParamCategory::Radio), 8);

        // Verify Compass parameters exist
        let mag_prio = mgr.params.iter().find(|p| p.name == "CAL_MAG_PRIO").unwrap();
        assert_eq!(mag_prio.val, 1.0);
        assert_eq!(mag_prio.options.len(), 3);

        let mag_rot = mgr.params.iter().find(|p| p.name == "CAL_MAG_ROT").unwrap();
        assert_eq!(mag_rot.val, 1.0);
        assert_eq!(mag_rot.options.len(), 6);
    }

    #[test]
    fn test_parse_cli_param_val_line() {
        let mut mgr = ParamManager::new();
        let test_line = "[PARAM_VAL] 19 CAL_MAG_PRIO 2.0000 1.0000 0.0000 2.0000";
        assert!(mgr.parse_cli_line(test_line));

        let mag_prio = mgr.params.iter().find(|p| p.name == "CAL_MAG_PRIO").unwrap();
        assert_eq!(mag_prio.val, 2.0);
        assert!(mag_prio.is_modified());
    }

    #[test]
    fn test_param_search_and_category_filtering() {
        let mut mgr = ParamManager::new();
        mgr.selected_category = ParamCategory::Sensors;
        let sensor_indices = mgr.get_filtered_params();
        assert_eq!(sensor_indices.len(), 18);

        mgr.search_query = "ROT".to_string();
        let rot_indices = mgr.get_filtered_params();
        assert_eq!(rot_indices.len(), 1);
        assert_eq!(mgr.params[rot_indices[0]].name, "CAL_MAG_ROT");
    }
}

