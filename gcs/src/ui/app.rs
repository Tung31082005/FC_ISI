use crate::actuator::ActuatorConfig;
use crate::filter::AttitudeFilter;
use crate::param::ParamManager;
use crate::state::FlightState;
use crate::telemetry::SerialControl;
use crate::ui::compass::render_compass_rose;
use crate::ui::horizon::render_artificial_horizon;
use crossbeam_channel::{Receiver, Sender};
use egui::{pos2, vec2, Color32, Context, Pos2, Rect, Stroke};

pub struct GcsApp {
    pub state: FlightState,
    pub rx: Receiver<FlightState>,
    pub tx_cmd: Sender<String>,
    pub rx_cli: Receiver<String>,
    pub tx_ctrl: Sender<SerialControl>,
    pub rx_ports: Receiver<Vec<String>>,
    pub available_ports: Vec<String>,
    pub selected_port: String,
    pub selected_baud: u32,
    #[allow(dead_code)]
    pub auto_connect: bool,
    pub actuator_config: ActuatorConfig,
    pub active_tab: usize,
    pub show_config_drawer: bool,
    pub show_log_drawer: bool,
    pub param_mgr: ParamManager,
    pub radio_state: crate::ui::radio_view::RadioViewState,
    pub calib_state: crate::ui::calib_view::CalibViewState,
    pub tuning_state: crate::ui::tuning_view::TuningViewState,
    pub pos_state: crate::ui::pos_view::PosViewState,
    // Multi-stage telemetry filter & frame-rate independent smoothed variables
    pub filter: AttitudeFilter,
    pub display_roll: f32,
    pub display_pitch: f32,
    pub display_yaw: f32,
    pub yaw_tare_offset: f32,
    pub yaw_lock_mode: bool,
    // Interactive CLI Terminal
    pub cli_input: String,
    pub cli_history: Vec<String>,
    pub cli_cmd_history: Vec<String>,
    pub cli_history_idx: Option<usize>,
    pub param_synced_on_connect: bool,
    // HUD Action Strip 2-Step Confirmation: (cli_cmd, warning_msg, opened_at)
    pub hud_confirm: Option<(&'static str, &'static str, std::time::Instant)>,
    pub hud_confirm_slider: f32,
    // 60 FPS Visual Effects State (HUD Wingtip Trails & MAP Flight Trail)
    pub wingtip_trails: [std::collections::VecDeque<Pos2>; 2],
    pub map_trail: std::collections::VecDeque<egui::Vec2>,
}

impl GcsApp {
    pub fn new(
        rx: Receiver<FlightState>,
        tx_cmd: Sender<String>,
        rx_cli: Receiver<String>,
        tx_ctrl: Sender<SerialControl>,
        rx_ports: Receiver<Vec<String>>,
    ) -> Self {
        Self {
            state: FlightState::default(),
            rx,
            tx_cmd,
            rx_cli,
            tx_ctrl,
            rx_ports,
            available_ports: Vec::new(),
            selected_port: "AUTO".to_string(),
            selected_baud: 57600,
            auto_connect: true,
            actuator_config: ActuatorConfig::new(),
            active_tab: 0,
            show_config_drawer: false,
            show_log_drawer: false,
            param_mgr: ParamManager::new(),
            radio_state: crate::ui::radio_view::RadioViewState::default(),
            calib_state: crate::ui::calib_view::CalibViewState::default(),
            tuning_state: crate::ui::tuning_view::TuningViewState::default(),
            pos_state: crate::ui::pos_view::PosViewState::default(),
            filter: AttitudeFilter::new(),
            display_roll: 0.0_f32,
            display_pitch: 0.0_f32,
            display_yaw: 0.0_f32,
            yaw_tare_offset: 0.0_f32,
            yaw_lock_mode: false,
            cli_input: String::new(),
            cli_history: vec![
                "[SYSTEM] Aero-Rust GCS Terminal Link Established.".to_string(),
                "[SYSTEM] Target: Pixhawk 2.4.8 (STM32F427 + PX4IO STM32F100).".to_string(),
                "[SYSTEM] Type 'help' to list available flight controller commands.".to_string(),
            ],
            cli_cmd_history: Vec::new(),
            cli_history_idx: None,
            param_synced_on_connect: false,
            hud_confirm: None,
            hud_confirm_slider: 0.0_f32,
            wingtip_trails: [
                std::collections::VecDeque::with_capacity(18),
                std::collections::VecDeque::with_capacity(18),
            ],
            map_trail: std::collections::VecDeque::with_capacity(48),
        }
    }

    pub fn dispatch_cmd(&mut self, cmd: &str) {
        let trimmed = cmd.trim();
        if trimmed.is_empty() {
            return;
        }
        let full_cmd = format!("{}\r\n", trimmed);
        log::info!("Dispatching command to Pixhawk: {:?}", trimmed);
        let _ = self.tx_cmd.send(full_cmd);
        self.cli_history.push(format!("> {}", trimmed));
        if trimmed == "reboot" {
            self.cli_history.push("[SYSTEM] Pixhawk reboot sequence initiated. Auto-reconnecting once USB re-enumerates...".to_string());
        }
        if self.cli_history.len() > 500 {
            self.cli_history.remove(0);
        }
        if self.cli_cmd_history.last().map(|s| s.as_str()) != Some(trimmed) {
            self.cli_cmd_history.push(trimmed.to_string());
        }
        self.cli_history_idx = None;
    }
}

impl eframe::App for GcsApp {
    fn update(&mut self, ctx: &Context, _frame: &mut eframe::Frame) {
        // Drain pending telemetry packets and take the freshest state
        while let Ok(new_state) = self.rx.try_recv() {
            // Record every control-loop & position sample (not just the freshest) for plots
            self.tuning_state.push_sample(&new_state);
            self.pos_state.push_sample(&new_state);
            self.state = new_state;
        }

        // Drain pending available COM ports list
        while let Ok(ports) = self.rx_ports.try_recv() {
            self.available_ports = ports;
        }

        // Auto-query parameters & actuator config from Pixhawk FRAM immediately upon establishing serial connection
        if self.state.connected {
            if !self.param_synced_on_connect {
                let _ = self.tx_cmd.send("param_list\r\n".to_string());
                let _ = self.tx_cmd.send("act_list\r\n".to_string());
                self.param_synced_on_connect = true;
            }
        } else {
            self.param_synced_on_connect = false;
        }

        // Drain pending incoming CLI responses from Pixhawk
        let mut any_param_parsed = false;
        while let Ok(line) = self.rx_cli.try_recv() {
            if self.param_mgr.parse_cli_line(&line) {
                any_param_parsed = true;
            }
            self.actuator_config.parse_cli_line(&line);
            self.cli_history.push(line);
            if self.cli_history.len() > 500 {
                self.cli_history.remove(0);
            }
        }

        // Synchronize Tab RC switch assignments whenever parameters are received from FRAM
        if any_param_parsed {
            self.radio_state.sync_from_param_mgr(&self.param_mgr);
        }

        // Apply Multi-Stage Telemetry Filter:
        // 1. 5-tap moving median to reject single-packet serial glitches/spikes
        // 2. Frame-rate independent exponential damping (continuous across 60/120/144/240 FPS)
        // 3. Stationary deadband noise-floor gate to prevent sensor shaking at rest
        // 4. Shortest-path angular wrapping on Yaw
        self.filter.update(
            self.state.roll_deg,
            self.state.pitch_deg,
            self.state.yaw_deg,
            self.state.altitude_m,
        );

        self.display_roll = self.filter.roll;
        self.display_pitch = self.filter.pitch;
        self.display_yaw = self.filter.yaw;

        // Maintain continuous repaint for ultra-smooth flight animation
        ctx.request_repaint();

        // 1. TOP FLIGHT STATUS BAR (Height 44px - Clean Avionics Styling)
        egui::TopBottomPanel::top("top_status_bar")
            .exact_height(44.0_f32)
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.add_space(8.0_f32);

                    // Logo & App Name
                    ui.label(
                        egui::RichText::new("AERO-GCS")
                            .strong()
                            .size(14.0_f32)
                            .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
                    );

                    ui.add_space(6.0_f32);

                    // Target Hardware Badge
                    let (hw_rect, _) = ui.allocate_exact_size(vec2(100.0_f32, 22.0_f32), egui::Sense::hover());
                    ui.painter().rect_filled(hw_rect, 3.0_f32, Color32::from_rgb(0x13, 0x1C, 0x2E));
                    ui.painter().rect_stroke(hw_rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));
                    ui.painter().text(
                        hw_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "PIXHAWK 2.4.8",
                        egui::FontId::monospace(9.5_f32),
                        Color32::from_rgb(0x38, 0xBD, 0xF8),
                    );

                    ui.add_space(6.0_f32);

                    // Active Drone Flight Mode Status Pill
                    let is_failsafe = self.state.safety_desc.contains("FAILSAFE")
                        || self.state.rc_protocol == "FAILSAFE";
                    let (mode_text, mode_bg, mode_border, mode_fg) = if !self.state.connected {
                        (
                            "MODE: ---",
                            Color32::from_rgb(0x13, 0x1C, 0x2E),
                            Color32::from_rgb(0x33, 0x41, 0x55),
                            Color32::from_rgb(0x64, 0x74, 0x8B),
                        )
                    } else if is_failsafe {
                        (
                            "FAILSAFE",
                            Color32::from_rgb(0x45, 0x0A, 0x0A),
                            Color32::from_rgb(0xEF, 0x44, 0x44),
                            Color32::from_rgb(0xFC, 0xA5, 0xA5),
                        )
                    } else {
                        match self.state.flight_mode {
                            1 => (
                                "ALT HOLD",
                                Color32::from_rgb(0x06, 0x2E, 0x20),
                                Color32::from_rgb(0x05, 0x96, 0x69),
                                Color32::from_rgb(0x34, 0xD3, 0x99),
                            ),
                            2 => (
                                "ACRO",
                                Color32::from_rgb(0x31, 0x15, 0x10),
                                Color32::from_rgb(0xEA, 0x58, 0x0C),
                                Color32::from_rgb(0xFB, 0x92, 0x3C),
                            ),
                            3 => (
                                "POS HOLD",
                                Color32::from_rgb(0x0C, 0x2A, 0x3A),
                                Color32::from_rgb(0x06, 0xB6, 0xD4),
                                Color32::from_rgb(0x22, 0xD3, 0xEE),
                            ),
                            _ => (
                                "STABILIZE",
                                Color32::from_rgb(0x13, 0x1C, 0x2E),
                                Color32::from_rgb(0x02, 0x84, 0xC7),
                                Color32::from_rgb(0x38, 0xBD, 0xF8),
                            ),
                        }
                    };

                    let (mode_rect, mode_resp) = ui.allocate_exact_size(vec2(92.0_f32, 22.0_f32), egui::Sense::hover());
                    ui.painter().rect_filled(mode_rect, 3.0_f32, mode_bg);
                    ui.painter().rect_stroke(mode_rect, 3.0_f32, Stroke::new(1.0_f32, mode_border));
                    ui.painter().text(
                        mode_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        mode_text,
                        egui::FontId::monospace(9.5_f32),
                        mode_fg,
                    );
                    mode_resp.on_hover_text(format!(
                        "Active Flight Mode: {}\nState: {}",
                        mode_text,
                        self.state.safety_desc
                    ));

                    ui.add_space(6.0_f32);

                    // Reset / Tare Yaw Button (Zero Heading to Screen Center, Betaflight Style)
                    let (tare_rect, tare_resp) = ui.allocate_exact_size(vec2(78.0_f32, 22.0_f32), egui::Sense::click());
                    if tare_resp.clicked() {
                        self.yaw_tare_offset = self.display_yaw;
                    }
                    ui.painter().rect_filled(tare_rect, 3.0_f32, Color32::from_rgb(0x13, 0x1C, 0x2E));
                    ui.painter().rect_stroke(tare_rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
                    ui.painter().text(
                        tare_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "⟲ TARE YAW",
                        egui::FontId::monospace(9.0_f32),
                        Color32::from_rgb(0x94, 0xA3, 0xB8),
                    );
                    tare_resp.on_hover_text("Reset Yaw: Zero the drone heading to point straight forward (Betaflight 'Reset Z axis' style)");

                    ui.add_space(4.0_f32);

                    // QGC-Style Live Log Drawer Toggle Button
                    let (log_rect, log_resp) = ui.allocate_exact_size(vec2(62.0_f32, 22.0_f32), egui::Sense::click());
                    if log_resp.clicked() {
                        self.show_log_drawer = !self.show_log_drawer;
                    }
                    let (log_bg, log_border, log_fg) = if self.show_log_drawer {
                        (Color32::from_rgb(0x0E, 0x74, 0x90), Color32::from_rgb(0x38, 0xBD, 0xF8), Color32::WHITE)
                    } else {
                        (Color32::from_rgb(0x13, 0x1C, 0x2E), Color32::from_rgb(0x33, 0x41, 0x55), Color32::from_rgb(0x94, 0xA3, 0xB8))
                    };
                    ui.painter().rect_filled(log_rect, 3.0_f32, log_bg);
                    ui.painter().rect_stroke(log_rect, 3.0_f32, Stroke::new(1.0_f32, log_border));
                    ui.painter().text(
                        log_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "📋 LOG",
                        egui::FontId::monospace(9.0_f32),
                        log_fg,
                    );
                    log_resp.on_hover_text("Toggle live Pixhawk console & calibration log drawer (PX4 / QGC style)");

                    ui.add_space(6.0_f32);

                    // --- COMPACT UNIFIED COM PORT & CONNECTION CONTROLS ---
                    // 1. COM Port Selector / Text Box (Auto-updated in background)
                    let current_port_label = if self.state.connected && !self.state.port_name.is_empty() {
                        self.state.port_name.clone()
                    } else if self.selected_port.is_empty() {
                        "AUTO".to_string()
                    } else {
                        self.selected_port.clone()
                    };

                    ui.add_enabled_ui(!self.state.connected, |ui| {
                        egui::ComboBox::from_id_source("top_com_port_combo")
                            .width(72.0_f32)
                            .selected_text(
                                egui::RichText::new(&current_port_label)
                                    .monospace()
                                    .size(9.5_f32)
                                    .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                            )
                            .show_ui(ui, |ui| {
                                ui.selectable_value(&mut self.selected_port, "AUTO".to_string(), "AUTO (Auto-detect)");
                                for port in &self.available_ports {
                                    ui.selectable_value(&mut self.selected_port, port.clone(), port);
                                }
                                ui.separator();
                                ui.horizontal(|ui| {
                                    ui.label(egui::RichText::new("Custom:").size(9.0_f32).color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
                                    ui.text_edit_singleline(&mut self.selected_port);
                                });
                            });
                    });

                    ui.add_space(3.0_f32);

                    // 2. Baud Rate Box
                    ui.add_enabled_ui(!self.state.connected, |ui| {
                        egui::ComboBox::from_id_source("top_baud_rate_combo")
                            .width(62.0_f32)
                            .selected_text(
                                egui::RichText::new(format!("{}", self.selected_baud))
                                    .monospace()
                                    .size(9.5_f32)
                                    .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                            )
                            .show_ui(ui, |ui| {
                                for &baud in &[57600, 115200, 921600, 38400] {
                                    ui.selectable_value(&mut self.selected_baud, baud, format!("{}", baud));
                                }
                            });
                    });

                    ui.add_space(4.0_f32);

                    // 3. Connection Status & Action Controls
                    if self.state.connected {
                        // Connection Status Badge (Only shown when connection is successful!)
                        let rate_info = if self.state.imu_rate_hz > 0 {
                            format!(" • {}Hz", self.state.imu_rate_hz)
                        } else {
                            String::new()
                        };
                        let status_text = format!("● CONNECTED{}", rate_info);
                        let badge_w = if self.state.imu_rate_hz > 0 { 128.0_f32 } else { 92.0_f32 };

                        let (badge_rect, badge_resp) = ui.allocate_exact_size(vec2(badge_w, 22.0_f32), egui::Sense::hover());
                        let hb_pulse = (0.5 + 0.5 * (ctx.input(|i| i.time) * 4.5).sin()) as f32;
                        let border_alpha = (150.0 + hb_pulse * 105.0) as u8;
                        ui.painter().rect_filled(badge_rect, 3.0_f32, Color32::from_rgb(0x06, 0x2E, 0x20));
                        ui.painter().rect_stroke(
                            badge_rect,
                            3.0_f32,
                            Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(0x10, 0xB9, 0x81, border_alpha)),
                        );
                        ui.painter().text(
                            badge_rect.center(),
                            egui::Align2::CENTER_CENTER,
                            status_text,
                            egui::FontId::monospace(9.5_f32),
                            Color32::from_rgb(0x34, 0xD3, 0x99),
                        );
                        badge_resp.on_hover_text(format!(
                            "Connection Status: ACTIVE\nDevice: Pixhawk 2.4.8\nPort: {}\nBaud: {} bps\nIMU Rate: {} Hz\nBaro Rate: {} Hz",
                            self.state.port_name, self.state.baud_rate, self.state.imu_rate_hz, self.state.baro_rate_hz
                        ));

                        ui.add_space(3.0_f32);

                        // Dedicated Disconnect Action Button
                        let disconn_btn = egui::Button::new(
                            egui::RichText::new("✕ DISCONNECT")
                                .monospace()
                                .size(9.0_f32)
                                .strong()
                                .color(Color32::from_rgb(0xFC, 0xA5, 0xA5)),
                        )
                        .fill(Color32::from_rgb(0x1E, 0x29, 0x3B))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0xEF, 0x44, 0x44)))
                        .rounding(3.0_f32);

                        if ui.add(disconn_btn).on_hover_text("Disconnect active serial telemetry link").clicked() {
                            let _ = self.tx_ctrl.send(SerialControl::Disconnect);
                        }
                    } else {
                        // When disconnected, show only the Connect button (no redundant red disconnected badge)
                        let conn_btn = egui::Button::new(
                            egui::RichText::new("⚡ CONNECT")
                                .monospace()
                                .size(9.5_f32)
                                .strong()
                                .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
                        )
                        .fill(Color32::from_rgb(0x10, 0xB9, 0x81))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x34, 0xD3, 0x99)))
                        .rounding(3.0_f32);

                        if ui
                            .add(conn_btn)
                            .on_hover_text("Open serial telemetry link with Pixhawk (ports auto-refresh in background)")
                            .clicked()
                        {
                            let port_to_connect = if self.selected_port.is_empty() {
                                "AUTO".to_string()
                            } else {
                                self.selected_port.clone()
                            };
                            let _ = self.tx_ctrl.send(SerialControl::Connect {
                                port: port_to_connect,
                                baud_rate: self.selected_baud,
                            });
                        }
                    }

                    // Right-to-Left System Health Telemetry Chips (Responsive & Collision-Free)
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.add_space(8.0_f32);
                        let avail_w = ui.available_width();

                        // 1. Loop Rates chip (Always show first from right, with plenty of room)
                        ui.label(
                            egui::RichText::new(format!(
                                "IMU: {}Hz • Baro: {}Hz",
                                self.state.imu_rate_hz, self.state.baro_rate_hz
                            ))
                            .monospace()
                            .size(10.0_f32)
                            .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                        );

                        // 2. RC Transmitter Link Status Pill (Always prioritized in top bar when connected)
                        if self.state.connected && avail_w > 180.0_f32 {
                            ui.separator();
                            let (rc_col, rc_txt) = if self.state.rc_active {
                                (
                                    Color32::from_rgb(0x34, 0xD3, 0x99),
                                    format!("RC:{} {}CH", self.state.rc_protocol, self.state.rc_channel_count),
                                )
                            } else if self.state.rc_protocol == "FAILSAFE" {
                                (Color32::from_rgb(0xEF, 0x44, 0x44), "RC:FAILSAFE".to_string())
                            } else if self.state.rc_protocol == "TIMEOUT" {
                                (Color32::from_rgb(0xF5, 0x9E, 0x0B), "RC:TIMEOUT".to_string())
                            } else {
                                (Color32::from_rgb(0x94, 0xA3, 0xB8), "RC:NO_SIG".to_string())
                            };
                            let rc_btn = ui.add(
                                egui::Label::new(
                                    egui::RichText::new(rc_txt)
                                        .monospace()
                                        .size(10.0_f32)
                                        .strong()
                                        .color(rc_col),
                                )
                                .sense(egui::Sense::click()),
                            );
                            if rc_btn.on_hover_text("Click to open Radio Transmitter setup").clicked() {
                                self.active_tab = 5;
                            }
                        }

                        // 3. Clean IO Coprocessor Info (Show if width permits)
                        if avail_w > 260.0_f32 {
                            ui.separator();
                            let io_clean = if self.state.io_coprocessor.contains("OK") {
                                "IO v5.2"
                            } else {
                                "IO Standby"
                            };
                            ui.label(
                                egui::RichText::new(io_clean)
                                    .monospace()
                                    .size(10.0_f32)
                                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                            );
                        }

                        // 3. Clean SD Card Info (Show if width permits)
                        if avail_w > 330.0_f32 {
                            ui.separator();
                            let sd_clean = if self.state.sd_card_info.contains("3833MB") || self.state.sd_card_info.contains("OK") {
                                "SD 3.8GB"
                            } else {
                                "No SD"
                            };
                            ui.label(
                                egui::RichText::new(sd_clean)
                                    .monospace()
                                    .size(10.0_f32)
                                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                            );
                        }

                        // 4. Battery / USB Power Chip (Only show if there is still clear room before E-STOP)
                        if avail_w > 420.0_f32 {
                            ui.separator();
                            let (batt_col, batt_text) = if self.state.battery_volt < 5.5_f32 {
                                (Color32::from_rgb(0xF5, 0x9E, 0x0B), format!("PWR: {:.2}V (USB)", self.state.battery_volt))
                            } else if self.state.battery_volt >= 11.1_f32 {
                                (Color32::from_rgb(0x10, 0xB9, 0x81), format!("BAT: {:.2}V ({}%)", self.state.battery_volt, self.state.battery_soc))
                            } else {
                                (Color32::from_rgb(0xEF, 0x44, 0x44), format!("BAT: {:.2}V ({}%)", self.state.battery_volt, self.state.battery_soc))
                            };

                            ui.label(
                                egui::RichText::new(batt_text)
                                    .monospace()
                                    .size(10.0_f32)
                                    .strong()
                                    .color(batt_col),
                            );
                        }
                    });
                });
            });

        // 1.5 QGC-STYLE LIVE LOG DRAWER (Bottom Panel)
        if self.show_log_drawer {
            egui::TopBottomPanel::bottom("main_log_drawer")
                .resizable(true)
                .default_height(180.0_f32)
                .min_height(100.0_f32)
                .max_height(420.0_f32)
                .show(ctx, |ui| {
                    ui.add_space(4.0_f32);
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("📋 PIXHAWK SYSTEM & CALIBRATION LOGS")
                                .monospace()
                                .size(11.0_f32)
                                .strong()
                                .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                        );
                        ui.label(
                            egui::RichText::new(format!("({} lines)", self.cli_history.len()))
                                .monospace()
                                .size(10.0_f32)
                                .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                        );
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.button("✕ Close").clicked() {
                                self.show_log_drawer = false;
                            }
                            if ui.button("🗑 Clear").clicked() {
                                self.cli_history.clear();
                            }
                        });
                    });
                    ui.separator();

                    egui::ScrollArea::vertical()
                        .id_source("main_log_scroll")
                        .auto_shrink([false, false])
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            for line in &self.cli_history {
                                let col = if line.contains("[ERROR]") || line.contains("FAIL") {
                                    Color32::from_rgb(0xF8, 0x71, 0x71)
                                } else if line.contains("[OK]") || line.contains("PASS") || line.contains("Saved") {
                                    Color32::from_rgb(0x34, 0xD3, 0x99)
                                } else if line.contains("[CAL_") || line.contains("[PARAM") {
                                    Color32::from_rgb(0x38, 0xBD, 0xF8)
                                } else if line.starts_with('>') {
                                    Color32::from_rgb(0xFB, 0xBF, 0x24)
                                } else {
                                    Color32::from_rgb(0xCB, 0xD5, 0xE1)
                                };
                                ui.label(egui::RichText::new(line).monospace().size(10.5_f32).color(col));
                            }
                        });
                });
        }

        // 2. SLIDE-OVER CONFIG DRAWER (Right Side Panel - 380px)
        if self.show_config_drawer {
            egui::SidePanel::right("config_drawer")
                .exact_width(380.0_f32)
                .show(ctx, |ui| {
                    ui.add_space(8.0_f32);
                    ui.horizontal(|ui| {
                        ui.heading("Flight Configuration");
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui.button("✕ Close").clicked() {
                                self.show_config_drawer = false;
                            }
                        });
                    });
                    ui.separator();

                    // IMU Sensor Alignment Section
                    ui.label(
                        egui::RichText::new("IMU Hardware Alignment (Pixhawk 2.4.8):")
                            .strong()
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );
                    ui.label("• Sensor IC: InvenSense MPU-6000 (U505)");
                    ui.label("• PCB Mounting: rot=R270 (Yaw 270° CCW / 90° CW)");
                    ui.label("• Transformation: X_fwd=+Y_sen, Y_rgt=-X_sen, Z_dwn=+Z_sen");
                    ui.add_space(4.0_f32);

                    // Real-Time Acceleration Vectors
                    let ax_raw = self.state.accel_m_s2[0];
                    let ay_raw = self.state.accel_m_s2[1];
                    let az_raw = self.state.accel_m_s2[2];
                    let ax_body = ay_raw;
                    let ay_body = -ax_raw;
                    let az_body = az_raw;

                    ui.label(
                        egui::RichText::new("Live Acceleration Telemetry:")
                            .strong()
                            .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                    );
                    ui.label(format!("• Raw Sensor: [{:+5.2}, {:+5.2}, {:+5.2}] m/s²", ax_raw, ay_raw, az_raw));
                    ui.label(format!("• Body Frame: [{:+5.2}, {:+5.2}, {:+5.2}] m/s²", ax_body, ay_body, az_body));
                    ui.label(format!(
                        "• Attitude:   Roll={:+.1}°, Pitch={:+.1}°, Yaw={:+.1}°",
                        self.state.roll_deg, self.state.pitch_deg, self.state.yaw_deg
                    ));
                    ui.separator();

                    // PID Tuning Section
                    ui.label(
                        egui::RichText::new("Attitude PID Controller (FRAM FM25V02A):")
                            .strong()
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );
                    ui.label("• Roll Rate  P=0.150  I=0.100  D=0.004");
                    ui.label("• Pitch Rate P=0.150  I=0.100  D=0.004");
                    ui.label("• Yaw Rate   P=0.200  I=0.050  D=0.000");
                    ui.separator();

                    // Actuator Direct PWM & Safety Controls
                    ui.label(
                        egui::RichText::new("Actuator Direct PWM & Safety Controls:")
                            .strong()
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );
                    ui.label("• AUX 1..4 Direct Timer PWM: 900µs (Disarmed)");
                    ui.label("• MAIN 1..8 PX4IO USART6: 50Hz Standard Servo");
                    ui.add_space(4.0_f32);

                    ui.horizontal(|ui| {
                        if ui.button("Force Safety OFF").clicked() {
                            self.dispatch_cmd("safety_off");
                        }
                        if ui.button("Lock Safety ON").clicked() {
                            self.dispatch_cmd("safety_on");
                        }
                    });
                    ui.add_space(4.0_f32);
                    ui.horizontal(|ui| {
                        if ui.button("Test MAIN 1 (10%)").clicked() {
                            self.dispatch_cmd("main_test 1 0.1");
                        }
                        if ui.button("Test AUX 1 (10%)").clicked() {
                            self.dispatch_cmd("aux_test 1 0.1");
                        }
                    });
                    ui.add_space(4.0_f32);
                    ui.horizontal(|ui| {
                        if ui.button("💾 Query Parameters").clicked() {
                            self.dispatch_cmd("param_list");
                        }
                        if ui.button("⛔ Disarm All").clicked() {
                            self.dispatch_cmd("disarm");
                        }
                    });
                    ui.add_space(8.0_f32);
                    let open_prm_btn = egui::Button::new(
                        egui::RichText::new("⚙ Open Full QGC Parameters Form")
                            .monospace()
                            .strong()
                            .size(11.0_f32)
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    )
                    .fill(Color32::from_rgb(0x13, 0x1C, 0x2E))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x02, 0x84, 0xC7)))
                    .min_size(vec2(360.0_f32, 34.0_f32));
                    if ui.add(open_prm_btn).clicked() {
                        self.active_tab = 4;
                        self.show_config_drawer = false;
                    }
                    ui.add_space(8.0_f32);
                });
        }

        // 3. LEFT NAVIGATION RAIL (Tactile Avionics Buttons with Vector Glyphs)
        egui::SidePanel::left("left_nav_rail")
            .exact_width(58.0_f32)
            .show(ctx, |ui| {
                let nav_items = [
                    (0, "HUD", "Flight Primary Display (HUD)"),
                    (1, "MAP", "Waypoint Navigation Map"),
                    (2, "MOT", "Motors & Actuators"),
                    (3, "CLI", "Interactive MAVLink / Shell CLI"),
                    (4, "PRM", "Vehicle Parameters & Compass (QGC Style)"),
                    (5, "RC",  "Radio Transmitter Setup & Channels (QGC Style)"),
                    (6, "CAL", "Sensor Calibration & Pre-Flight Checklist"),
                    (7, "TUN", "Real-time Response Analysis & PID Tuning"),
                    (8, "POS", "3D Position & Real-Time Velocity Plots"),
                ];

                ui.vertical_centered(|ui| {
                    ui.add_space(8.0_f32);
                    for (tab_idx, code, tooltip) in nav_items {
                        let is_active = self.active_tab == tab_idx;
                        let (btn_rect, response) = ui.allocate_exact_size(vec2(44.0_f32, 46.0_f32), egui::Sense::click());
                        let response = response.on_hover_text(tooltip);

                        if response.clicked() {
                            self.active_tab = tab_idx;
                        }

                        let bg = if is_active {
                            Color32::from_rgb(0x1E, 0x29, 0x3B)
                        } else if response.hovered() {
                            Color32::from_rgb(0x13, 0x1C, 0x2E)
                        } else {
                            Color32::from_rgb(0x0B, 0x0F, 0x19)
                        };

                        let border = if is_active {
                            Color32::from_rgb(0x38, 0xBD, 0xF8)
                        } else if response.hovered() {
                            Color32::from_rgb(0x33, 0x41, 0x55)
                        } else {
                            Color32::from_rgb(0x1E, 0x29, 0x3B)
                        };

                        ui.painter().rect_filled(btn_rect, 6.0_f32, bg);
                        ui.painter().rect_stroke(btn_rect, 6.0_f32, Stroke::new(1.0_f32, border));

                        // Active Indicator Bar on left edge
                        if is_active {
                            ui.painter().rect_filled(
                                Rect::from_min_size(pos2(btn_rect.left(), btn_rect.top() + 8.0_f32), vec2(3.0_f32, 30.0_f32)),
                                1.5_f32,
                                Color32::from_rgb(0x38, 0xBD, 0xF8),
                            );
                        }

                        let icon_col = if is_active {
                            Color32::from_rgb(0x38, 0xBD, 0xF8)
                        } else if response.hovered() {
                            Color32::from_rgb(0xF1, 0xF5, 0xF9)
                        } else {
                            Color32::from_rgb(0x64, 0x74, 0x8B)
                        };

                        let icon_center = pos2(btn_rect.center().x, btn_rect.top() + 16.0_f32);

                        // Draw specialized vector glyphs for each tab
                        match tab_idx {
                            0 => {
                                // HUD Flight Reticle
                                ui.painter().circle_stroke(icon_center, 6.0_f32, Stroke::new(1.2_f32, icon_col));
                                ui.painter().line_segment(
                                    [pos2(icon_center.x - 9.0_f32, icon_center.y), pos2(icon_center.x - 4.0_f32, icon_center.y)],
                                    Stroke::new(1.2_f32, icon_col),
                                );
                                ui.painter().line_segment(
                                    [pos2(icon_center.x + 4.0_f32, icon_center.y), pos2(icon_center.x + 9.0_f32, icon_center.y)],
                                    Stroke::new(1.2_f32, icon_col),
                                );
                                ui.painter().circle_filled(icon_center, 1.2_f32, icon_col);
                            }
                            1 => {
                                // MAP Waypoint Route
                                let p1 = icon_center + vec2(-6.0_f32, 4.0_f32);
                                let p2 = icon_center + vec2(0.0_f32, -5.0_f32);
                                let p3 = icon_center + vec2(6.0_f32, 2.0_f32);
                                ui.painter().line_segment([p1, p2], Stroke::new(1.2_f32, icon_col));
                                ui.painter().line_segment([p2, p3], Stroke::new(1.2_f32, icon_col));
                                ui.painter().circle_filled(p1, 2.0_f32, icon_col);
                                ui.painter().circle_filled(p2, 2.0_f32, icon_col);
                                ui.painter().circle_filled(p3, 2.0_f32, icon_col);
                            }
                            2 => {
                                // MOT Quadcopter Arms
                                let arm = 6.0_f32;
                                ui.painter().line_segment([icon_center - vec2(arm, arm), icon_center + vec2(arm, arm)], Stroke::new(1.2_f32, icon_col));
                                ui.painter().line_segment([icon_center - vec2(arm, -arm), icon_center + vec2(arm, -arm)], Stroke::new(1.2_f32, icon_col));
                                ui.painter().circle_stroke(icon_center - vec2(arm, arm), 2.2_f32, Stroke::new(1.0_f32, icon_col));
                                ui.painter().circle_stroke(icon_center + vec2(arm, arm), 2.2_f32, Stroke::new(1.0_f32, icon_col));
                                ui.painter().circle_stroke(icon_center - vec2(arm, -arm), 2.2_f32, Stroke::new(1.0_f32, icon_col));
                                ui.painter().circle_stroke(icon_center + vec2(arm, -arm), 2.2_f32, Stroke::new(1.0_f32, icon_col));
                            }
                            3 => {
                                // CLI Terminal Prompt ">_"
                                let c_top = icon_center + vec2(-6.0_f32, -5.0_f32);
                                let c_tip = icon_center + vec2(-1.5_f32, -1.0_f32);
                                let c_bot = icon_center + vec2(-6.0_f32, 3.0_f32);
                                ui.painter().line_segment([c_top, c_tip], Stroke::new(1.4_f32, icon_col));
                                ui.painter().line_segment([c_tip, c_bot], Stroke::new(1.4_f32, icon_col));
                                ui.painter().line_segment(
                                    [icon_center + vec2(1.0_f32, 3.0_f32), icon_center + vec2(6.5_f32, 3.0_f32)],
                                    Stroke::new(1.4_f32, icon_col),
                                );
                            }
                            4 => {
                                // PRM Parameters Cogwheel Icon
                                let c = icon_center;
                                ui.painter().circle_stroke(c, 5.0_f32, Stroke::new(1.2_f32, icon_col));
                                ui.painter().circle_filled(c, 1.8_f32, icon_col);
                                for angle_deg in [0.0_f32, 60.0_f32, 120.0_f32, 180.0_f32, 240.0_f32, 300.0_f32] {
                                    let rad = angle_deg.to_radians();
                                    let p_in = c + vec2(rad.cos() * 5.0_f32, rad.sin() * 5.0_f32);
                                    let p_out = c + vec2(rad.cos() * 7.5_f32, rad.sin() * 7.5_f32);
                                    ui.painter().line_segment([p_in, p_out], Stroke::new(1.3_f32, icon_col));
                                }
                            }
                            5 => {
                                // RC Radio Transmitter Dual-Stick Glyph
                                let box_r = Rect::from_center_size(icon_center, vec2(16.0_f32, 11.0_f32));
                                ui.painter().rect_stroke(box_r, 2.0_f32, Stroke::new(1.2_f32, icon_col));
                                ui.painter().circle_filled(icon_center + vec2(-3.5_f32, 0.5_f32), 2.0_f32, icon_col);
                                ui.painter().circle_filled(icon_center + vec2(3.5_f32, 0.5_f32), 2.0_f32, icon_col);
                                ui.painter().line_segment(
                                    [icon_center + vec2(0.0_f32, -5.5_f32), icon_center + vec2(0.0_f32, -9.5_f32)],
                                    Stroke::new(1.3_f32, icon_col),
                                );
                            }
                            6 => {
                                // CAL Compass / Crosshair Target Glyph
                                ui.painter().circle_stroke(icon_center, 7.0_f32, Stroke::new(1.3_f32, icon_col));
                                ui.painter().circle_filled(icon_center, 2.0_f32, icon_col);
                                ui.painter().line_segment(
                                    [icon_center + vec2(-9.5_f32, 0.0_f32), icon_center + vec2(-5.0_f32, 0.0_f32)],
                                    Stroke::new(1.3_f32, icon_col),
                                );
                                ui.painter().line_segment(
                                    [icon_center + vec2(5.0_f32, 0.0_f32), icon_center + vec2(9.5_f32, 0.0_f32)],
                                    Stroke::new(1.3_f32, icon_col),
                                );
                                ui.painter().line_segment(
                                    [icon_center + vec2(0.0_f32, -9.5_f32), icon_center + vec2(0.0_f32, -5.0_f32)],
                                    Stroke::new(1.3_f32, icon_col),
                                );
                                ui.painter().line_segment(
                                    [icon_center + vec2(0.0_f32, 5.0_f32), icon_center + vec2(0.0_f32, 9.5_f32)],
                                    Stroke::new(1.3_f32, icon_col),
                                );
                            }
                            7 => {
                                // TUN step-response glyph: setpoint step + damped response curve
                                let o = icon_center + vec2(-9.0_f32, 6.0_f32);
                                ui.painter().line_segment([o, o + vec2(18.0_f32, 0.0_f32)], Stroke::new(1.0_f32, icon_col));
                                ui.painter().line_segment([o, o + vec2(0.0_f32, -14.0_f32)], Stroke::new(1.0_f32, icon_col));
                                let pts: Vec<Pos2> = (0..=12)
                                    .map(|k| {
                                        let x = k as f32 * 1.5_f32;
                                        let y = 1.0_f32 - (-x / 4.0_f32).exp() * (x * 0.9_f32).cos();
                                        o + vec2(x, -y * 9.0_f32)
                                    })
                                    .collect();
                                ui.painter().add(egui::Shape::line(pts, Stroke::new(1.3_f32, icon_col)));
                            }
                            8 => {
                                // POS 3D XYZ Axes Icon
                                let c = icon_center + vec2(0.0_f32, 1.0_f32);
                                ui.painter().line_segment([c, c + vec2(0.0_f32, -8.0_f32)], Stroke::new(1.4_f32, icon_col));
                                ui.painter().line_segment([c, c + vec2(-7.0_f32, 4.5_f32)], Stroke::new(1.4_f32, icon_col));
                                ui.painter().line_segment([c, c + vec2(7.0_f32, 4.5_f32)], Stroke::new(1.4_f32, icon_col));
                                ui.painter().circle_filled(c, 1.8_f32, icon_col);
                            }
                            _ => {}
                        }

                        // Micro-label under vector icon
                        ui.painter().text(
                            pos2(btn_rect.center().x, btn_rect.bottom() - 9.0_f32),
                            egui::Align2::CENTER_CENTER,
                            code,
                            egui::FontId::monospace(8.0_f32),
                            icon_col,
                        );

                        ui.add_space(6.0_f32);
                    }

                    ui.separator();
                    ui.add_space(4.0_f32);

                    // Configuration Sliders Button (CFG)
                    let (cfg_rect, cfg_resp) = ui.allocate_exact_size(vec2(44.0_f32, 46.0_f32), egui::Sense::click());
                    let cfg_resp = cfg_resp.on_hover_text("Hardware Configuration & IMU Diagnostics");
                    if cfg_resp.clicked() {
                        self.show_config_drawer = !self.show_config_drawer;
                    }
                    let cfg_bg = if self.show_config_drawer {
                        Color32::from_rgb(0x1E, 0x29, 0x3B)
                    } else if cfg_resp.hovered() {
                        Color32::from_rgb(0x13, 0x1C, 0x2E)
                    } else {
                        Color32::from_rgb(0x0B, 0x0F, 0x19)
                    };
                    let cfg_border = if self.show_config_drawer {
                        Color32::from_rgb(0x38, 0xBD, 0xF8)
                    } else if cfg_resp.hovered() {
                        Color32::from_rgb(0x33, 0x41, 0x55)
                    } else {
                        Color32::from_rgb(0x1E, 0x29, 0x3B)
                    };
                    let cfg_col = if self.show_config_drawer {
                        Color32::from_rgb(0x38, 0xBD, 0xF8)
                    } else if cfg_resp.hovered() {
                        Color32::from_rgb(0xF1, 0xF5, 0xF9)
                    } else {
                        Color32::from_rgb(0x64, 0x74, 0x8B)
                    };

                    ui.painter().rect_filled(cfg_rect, 6.0_f32, cfg_bg);
                    ui.painter().rect_stroke(cfg_rect, 6.0_f32, Stroke::new(1.0_f32, cfg_border));

                    // CFG Sliders Vector Icon
                    let cfg_icon_center = pos2(cfg_rect.center().x, cfg_rect.top() + 16.0_f32);
                    ui.painter().line_segment(
                        [cfg_icon_center + vec2(-7.0_f32, -3.0_f32), cfg_icon_center + vec2(7.0_f32, -3.0_f32)],
                        Stroke::new(1.2_f32, cfg_col),
                    );
                    ui.painter().circle_filled(cfg_icon_center + vec2(-2.0_f32, -3.0_f32), 2.2_f32, cfg_col);
                    ui.painter().line_segment(
                        [cfg_icon_center + vec2(-7.0_f32, 4.0_f32), cfg_icon_center + vec2(7.0_f32, 4.0_f32)],
                        Stroke::new(1.2_f32, cfg_col),
                    );
                    ui.painter().circle_filled(cfg_icon_center + vec2(3.0_f32, 4.0_f32), 2.2_f32, cfg_col);

                    ui.painter().text(
                        pos2(cfg_rect.center().x, cfg_rect.bottom() - 9.0_f32),
                        egui::Align2::CENTER_CENTER,
                        "CFG",
                        egui::FontId::monospace(8.0_f32),
                        cfg_col,
                    );
                });
            });

        // 4. CENTRAL VIEWPORT ROUTER
        match self.active_tab {
            0 => {
                self.render_hud_view(ctx);
            }
            1 => {
                self.render_map_view(ctx);
            }
            2 => {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let full_rect = ui.max_rect();
                    ui.add_enabled_ui(self.state.connected, |ui| {
                        crate::ui::actuator_view::render_actuator_view(
                            ui,
                            &mut self.actuator_config,
                            &self.state,
                            &self.tx_cmd,
                        );
                    });
                    if !self.state.connected {
                        crate::ui::overlay::render_disconnected_overlay(
                            ui,
                            full_rect,
                            "Motor & Actuator Testing",
                            &self.selected_port,
                            self.selected_baud,
                            &self.available_ports,
                            &self.tx_ctrl,
                        );
                    }
                });
            }
            3 => {
                self.render_cli_view(ctx);
            }
            4 => {
                egui::CentralPanel::default()
                    .frame(egui::Frame::default().fill(Color32::from_rgb(0x08, 0x0B, 0x11)).inner_margin(8.0_f32))
                    .show(ctx, |ui| {
                        let full_rect = ui.max_rect();
                        ui.add_enabled_ui(self.state.connected, |ui| {
                            crate::ui::param_view::render_param_view(
                                ui,
                                &mut self.param_mgr,
                                &self.tx_cmd,
                            );
                        });
                        if !self.state.connected {
                            crate::ui::overlay::render_disconnected_overlay(
                                ui,
                                full_rect,
                                "Vehicle Parameters (FRAM)",
                                &self.selected_port,
                                self.selected_baud,
                                &self.available_ports,
                                &self.tx_ctrl,
                            );
                        }
                    });
            }
            5 => {
                egui::CentralPanel::default()
                    .frame(egui::Frame::default().fill(Color32::from_rgb(0x08, 0x0B, 0x11)).inner_margin(8.0_f32))
                    .show(ctx, |ui| {
                        let full_rect = ui.max_rect();
                        ui.add_enabled_ui(self.state.connected, |ui| {
                            crate::ui::radio_view::render_radio_view(
                                ui,
                                &self.state,
                                &mut self.radio_state,
                                &self.tx_cmd,
                            );
                        });
                        if !self.state.connected {
                            crate::ui::overlay::render_disconnected_overlay(
                                ui,
                                full_rect,
                                "Radio Transmitter Setup",
                                &self.selected_port,
                                self.selected_baud,
                                &self.available_ports,
                                &self.tx_ctrl,
                            );
                        }
                    });
            }
            6 => {
                egui::CentralPanel::default()
                    .frame(egui::Frame::default().fill(Color32::from_rgb(0x08, 0x0B, 0x11)).inner_margin(12.0_f32))
                    .show(ctx, |ui| {
                        let full_rect = ui.max_rect();
                        ui.add_enabled_ui(self.state.connected, |ui| {
                            crate::ui::calib_view::render_calib_view(
                                ui,
                                &self.state,
                                &mut self.calib_state,
                                &self.tx_cmd,
                            );
                        });
                        if !self.state.connected {
                            crate::ui::overlay::render_disconnected_overlay(
                                ui,
                                full_rect,
                                "Sensor Calibration & Pre-Flight Check",
                                &self.selected_port,
                                self.selected_baud,
                                &self.available_ports,
                                &self.tx_ctrl,
                            );
                        }
                    });
            }
            7 => {
                crate::ui::tuning_view::render_tuning_view(
                    ctx,
                    &mut self.tuning_state,
                    &mut self.param_mgr,
                    &self.state,
                    &self.tx_cmd,
                );
            }
            8 => {
                egui::CentralPanel::default()
                    .frame(egui::Frame::default().fill(Color32::from_rgb(0x08, 0x0B, 0x11)).inner_margin(8.0_f32))
                    .show(ctx, |ui| {
                        let full_rect = ui.max_rect();
                        crate::ui::pos_view::render_pos_view(
                            ui,
                            &self.state,
                            &mut self.pos_state,
                        );
                        if !self.state.connected {
                            crate::ui::overlay::render_disconnected_overlay(
                                ui,
                                full_rect,
                                "3D Position & Velocity Tracker",
                                &self.selected_port,
                                self.selected_baud,
                                &self.available_ports,
                                &self.tx_ctrl,
                            );
                        }
                    });
            }
            _ => {
                self.render_hud_view(ctx);
            }
        }
    }
}

impl GcsApp {
    fn render_hud_view(&mut self, ctx: &Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            let (response, painter) = ui.allocate_painter(ui.available_size(), egui::Sense::hover());
            let rect = response.rect;

            // Deep Abyss Background (#080B11)
            painter.rect_filled(rect, 0.0_f32, Color32::from_rgb(0x08, 0x0B, 0x11));

            // 3D Quadcopter Hero Positioning (Using 60 FPS Smoothed Attitude)
            let roll = self.display_roll;
            let pitch = self.display_pitch;
            // NED/FRD: +Yaw = clockwise (turn right from above), -Yaw = counter-clockwise (turn left)
            let yaw = if self.yaw_lock_mode {
                0.0_f32
            } else {
                self.display_yaw - self.yaw_tare_offset
            };

            // Center of drone body
            let center_3d = pos2(rect.center().x, rect.center().y + 15.0_f32);

            let project_3d = |bx: f32, by: f32, bz: f32| -> Pos2 {
                project_body_to_screen(center_3d, roll, pitch, yaw, bx, by, bz)
            };

            // Ground-Level Eye Perspective Projection (Elevation 16°, Azimuth 18°)
            let elev_rad = 16.0_f32.to_radians();
            let azim_rad = 18.0_f32.to_radians();
            let cos_e = elev_rad.cos();
            let sin_e = elev_rad.sin();
            let cos_a = azim_rad.cos();
            let sin_a = azim_rad.sin();

            // World Ground Plane Projection (Fixed horizontal ground surface at bz = 28.0)
            let project_ground = |gx: f32, gy: f32, gz: f32| -> Pos2 {
                let x_cam = gx * cos_a + gy * sin_a;
                let y_cam = -gx * sin_a + gy * cos_a;
                let z_cam = gz;
                let screen_x = center_3d.x + y_cam;
                let screen_y = center_3d.y - (x_cam * sin_e - z_cam * cos_e);
                pos2(screen_x, screen_y)
            };

            // Tactical Perspective Ground Grid at Z = 28.0 (Landing surface)
            let grid_spacing = 90.0_f32;
            let grid_range = 360.0_f32;
            let mut gy = -grid_range;
            while gy <= grid_range + 0.1_f32 {
                let p1 = project_ground(grid_range, gy, 28.0_f32);
                let p2 = project_ground(-grid_range, gy, 28.0_f32);
                painter.line_segment([p1, p2], Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x1E, 0x29, 0x3B, 0x25)));
                gy += grid_spacing;
            }
            let mut gx = -grid_range;
            while gx <= grid_range + 0.1_f32 {
                let p1 = project_ground(gx, -grid_range, 28.0_f32);
                let p2 = project_ground(gx, grid_range, 28.0_f32);
                painter.line_segment([p1, p2], Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x1E, 0x29, 0x3B, 0x25)));
                gx += grid_spacing;
            }

            // Ambient ground contact shadow (Perspective projected ellipse on ground)
            let mut shadow_pts = Vec::with_capacity(16);
            for i in 0..16 {
                let theta = (i as f32) * std::f32::consts::TAU / 16.0_f32;
                shadow_pts.push(project_ground(210.0_f32 * theta.cos(), 210.0_f32 * theta.sin(), 28.0_f32));
            }
            painter.add(egui::Shape::convex_polygon(
                shadow_pts,
                Color32::from_rgba_unmultiplied(0x05, 0x08, 0x0E, 0x88),
                Stroke::NONE,
            ));

            // Quad-X Motor Endpoints (FR, RL, FL, RR) in 3D Body Frame (Span = 175px)
            let arm_span = 175.0_f32;
            let p_m1 = project_3d(arm_span, arm_span, 0.0_f32);   // M1: Front Right (Starboard)
            let p_m2 = project_3d(-arm_span, -arm_span, 0.0_f32); // M2: Rear Left
            let p_m3 = project_3d(arm_span, -arm_span, 0.0_f32);  // M3: Front Left (Port)
            let p_m4 = project_3d(-arm_span, arm_span, 0.0_f32);  // M4: Rear Right

            // Carbon-Fiber Boom Arms (Dual-truss structural shading)
            for (p_a, p_b) in [(p_m3, p_m4), (p_m2, p_m1)] {
                painter.line_segment([p_a, p_b], Stroke::new(14.0_f32, Color32::from_rgb(0x13, 0x1A, 0x26)));
                painter.line_segment([p_a, p_b], Stroke::new(8.0_f32, Color32::from_rgb(0x1F, 0x29, 0x3D)));
                painter.line_segment([p_a, p_b], Stroke::new(2.0_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));
            }

            // 4 Landing Gear Skids/Legs extending down to ground plane (bz = 28.0)
            for (bx, by) in [(arm_span, arm_span), (-arm_span, -arm_span), (arm_span, -arm_span), (-arm_span, arm_span)] {
                let leg_top = project_3d(bx, by, 0.0_f32);
                let leg_foot = project_3d(bx, by, 28.0_f32);
                painter.line_segment([leg_top, leg_foot], Stroke::new(3.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
                painter.circle_filled(leg_foot, 3.5_f32, Color32::from_rgb(0x0F, 0x17, 0x2A));
                painter.circle_stroke(leg_foot, 3.5_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x47, 0x55, 0x69)));
            }

            // 1. Center Aerodynamic Carbon Fuselage Baseplate (Full 3D Rotated Polygon)
            let f_w = 48.0_f32;
            let f_l = 68.0_f32;
            let base_c1 = project_3d(f_l, f_w, 0.0_f32);
            let base_c2 = project_3d(-f_l, f_w, 0.0_f32);
            let base_c3 = project_3d(-f_l, -f_w, 0.0_f32);
            let base_c4 = project_3d(f_l, -f_w, 0.0_f32);

            painter.add(egui::Shape::convex_polygon(
                vec![base_c1, base_c2, base_c3, base_c4],
                Color32::from_rgb(0x0C, 0x12, 0x1E),
                Stroke::new(1.8_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            ));

            // 2. Pixhawk 2.4.8 Internal Controller Casing (3D Extruded Box: Height = 16px)
            let fc_w = 34.0_f32;
            let fc_l = 50.0_f32;
            let fc_h = -16.0_f32;

            // Top Face Corners (bz = -16.0)
            let top_c1 = project_3d(fc_l, fc_w, fc_h);
            let top_c2 = project_3d(-fc_l, fc_w, fc_h);
            let top_c3 = project_3d(-fc_l, -fc_w, fc_h);
            let top_c4 = project_3d(fc_l, -fc_w, fc_h);

            // Bottom Face Corners (bz = 0.0)
            let bot_c1 = project_3d(fc_l, fc_w, 0.0_f32);
            let bot_c2 = project_3d(-fc_l, fc_w, 0.0_f32);
            let bot_c3 = project_3d(-fc_l, -fc_w, 0.0_f32);
            let bot_c4 = project_3d(fc_l, -fc_w, 0.0_f32);

            // 3D Shaded Side Walls for authentic physical depth
            painter.add(egui::Shape::convex_polygon(
                vec![bot_c4, bot_c1, top_c1, top_c4],
                Color32::from_rgb(0x10, 0x16, 0x22),
                Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            ));
            painter.add(egui::Shape::convex_polygon(
                vec![bot_c1, bot_c2, top_c2, top_c1],
                Color32::from_rgb(0x0A, 0x0F, 0x18),
                Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            ));
            painter.add(egui::Shape::convex_polygon(
                vec![bot_c3, bot_c4, top_c4, top_c3],
                Color32::from_rgb(0x12, 0x1A, 0x26),
                Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            ));
            painter.add(egui::Shape::convex_polygon(
                vec![bot_c2, bot_c3, top_c3, top_c2],
                Color32::from_rgb(0x0E, 0x14, 0x1F),
                Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            ));

            // 3D Top Deck Plate (Dark Charcoal Matte)
            painter.add(egui::Shape::convex_polygon(
                vec![top_c1, top_c2, top_c3, top_c4],
                Color32::from_rgb(0x16, 0x20, 0x30),
                Stroke::new(1.5_f32, Color32::from_rgb(0x33, 0x41, 0x55)),
            ));

            // 3. Forward Flight Direction Nose Chevron (3D Amber Arrow on Top Face)
            let arr_tip = project_3d(fc_l - 12.0_f32, 0.0_f32, fc_h - 0.5_f32);
            let arr_left = project_3d(fc_l - 26.0_f32, -9.0_f32, fc_h - 0.5_f32);
            let arr_right = project_3d(fc_l - 26.0_f32, 9.0_f32, fc_h - 0.5_f32);
            painter.add(egui::Shape::convex_polygon(
                vec![arr_tip, arr_left, arr_right],
                Color32::from_rgb(0xF5, 0x9E, 0x0B),
                Stroke::NONE,
            ));

            // 4. Flight Controller Heartbeat LED (PE12 active on 3D Top Deck)
            let led_pos = project_3d(-2.0_f32, 0.0_f32, fc_h - 0.5_f32);
            painter.circle_filled(led_pos, 4.0_f32, Color32::from_rgb(0x10, 0xB9, 0x81));

            // 5. FMUv3 Hardware Label (Projected onto 3D Deck)
            let lbl_pos = project_3d(-22.0_f32, 0.0_f32, fc_h - 0.5_f32);
            painter.text(
                lbl_pos,
                egui::Align2::CENTER_CENTER,
                "FMUv3",
                egui::FontId::monospace(8.5_f32),
                Color32::from_rgb(0x94, 0xA3, 0xB8),
            );

            // Draw Brushless Motor Pod & FAA Navigation Lights Helper
            let draw_motor_pod = |bx: f32, by: f32, label: &str, is_front: bool, is_starboard: bool, is_cw: bool| {
                let bot_m = project_3d(bx, by, 0.0_f32);
                let top_m = project_3d(bx, by, -10.0_f32);

                // Motor Vertical Stator Cylinder (CNC Aluminum)
                painter.line_segment([bot_m, top_m], Stroke::new(14.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
                painter.line_segment([bot_m, top_m], Stroke::new(10.0_f32, Color32::from_rgb(0x13, 0x1C, 0x2E)));

                // Perspective Horizontal Rotor Sweep Disc (3D Circle projected in camera view)
                let mut disc_pts = Vec::with_capacity(16);
                for i in 0..16 {
                    let theta = (i as f32) * std::f32::consts::TAU / 16.0_f32;
                    disc_pts.push(project_3d(bx + 42.0_f32 * theta.cos(), by + 42.0_f32 * theta.sin(), -10.0_f32));
                }
                painter.add(egui::Shape::convex_polygon(
                    disc_pts,
                    Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 0x10),
                    Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 0x38)),
                ));

                // Motor Top Cap / Hub (Projected 3D Ring)
                let mut hub_pts = Vec::with_capacity(12);
                for i in 0..12 {
                    let theta = (i as f32) * std::f32::consts::TAU / 12.0_f32;
                    hub_pts.push(project_3d(bx + 16.0_f32 * theta.cos(), by + 16.0_f32 * theta.sin(), -10.0_f32));
                }
                painter.add(egui::Shape::convex_polygon(
                    hub_pts,
                    Color32::from_rgb(0x0F, 0x17, 0x2A),
                    Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)),
                ));

                // Rotor direction indicator (CW vs CCW)
                let dir_text = if is_cw { "CW" } else { "CCW" };
                let dir_col = if is_cw { Color32::from_rgb(0x38, 0xBD, 0xF8) } else { Color32::from_rgb(0x94, 0xA3, 0xB8) };
                painter.text(
                    top_m + vec2(0.0_f32, -22.0_f32),
                    egui::Align2::CENTER_CENTER,
                    dir_text,
                    egui::FontId::monospace(8.0_f32),
                    dir_col,
                );

                // FAA Navigation Wingtip Light (Front-Right=Green, Front-Left=Red, Rear=White)
                let nav_light_col = if is_front {
                    if is_starboard {
                        Color32::from_rgb(0x10, 0xB9, 0x81) // Starboard Green
                    } else {
                        Color32::from_rgb(0xEF, 0x44, 0x44) // Port Red
                    }
                } else {
                    Color32::from_rgb(0xF8, 0xFA, 0xFC) // Rear Position White
                };
                painter.circle_filled(top_m + vec2(0.0_f32, 11.0_f32), 3.5_f32, nav_light_col);

                // Motor Label (M1..M4)
                let lbl_col = if is_front { Color32::from_rgb(0x38, 0xBD, 0xF8) } else { Color32::from_rgb(0xF8, 0xFA, 0xFC) };
                painter.text(
                    top_m + vec2(0.0_f32, -1.0_f32),
                    egui::Align2::CENTER_CENTER,
                    label,
                    egui::FontId::monospace(10.5_f32),
                    lbl_col,
                );
            };

            // 4 Motors with exact physical flight rotation (PX4 Quad-X Props-In):
            // M1: Front Right (CCW)
            // M2: Rear Left   (CCW)
            // M3: Front Left  (CW)
            // M4: Rear Right  (CW)
            draw_motor_pod(arm_span, arm_span, "M1", true, true, false);
            draw_motor_pod(-arm_span, -arm_span, "M2", false, false, false);
            draw_motor_pod(arm_span, -arm_span, "M3", true, false, true);
            draw_motor_pod(-arm_span, arm_span, "M4", false, true, true);

            // Body-Frame Coordinate Axes (X=Nose Red, Y=Starboard Green, Z=Down Cyan)
            let origin_3d = project_3d(0.0_f32, 0.0_f32, -8.0_f32);
            let axis_x = project_3d(92.0_f32, 0.0_f32, -8.0_f32);
            let axis_y = project_3d(0.0_f32, 92.0_f32, -8.0_f32);
            let axis_z = project_3d(0.0_f32, 0.0_f32, 56.0_f32);
            painter.line_segment([origin_3d, axis_x], Stroke::new(1.8_f32, Color32::from_rgba_unmultiplied(0xEF, 0x44, 0x44, 190)));
            painter.line_segment([origin_3d, axis_y], Stroke::new(1.8_f32, Color32::from_rgba_unmultiplied(0x10, 0xB9, 0x81, 190)));
            painter.line_segment([origin_3d, axis_z], Stroke::new(1.8_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 190)));
            painter.text(axis_x, egui::Align2::CENTER_CENTER, "X", egui::FontId::monospace(9.0_f32), Color32::from_rgb(0xF8, 0x71, 0x71));
            painter.text(axis_y, egui::Align2::CENTER_CENTER, "Y", egui::FontId::monospace(9.0_f32), Color32::from_rgb(0x34, 0xD3, 0x99));
            painter.text(axis_z, egui::Align2::CENTER_CENTER, "Z", egui::FontId::monospace(9.0_f32), Color32::from_rgb(0x7D, 0xD3, 0xFC));

            // Wingtip Ribbon Trails for Front Motors (M1 Starboard Emerald, M3 Port Red)
            let tip_pts = [p_m1, p_m3];
            let tip_cols = [(0x10_u8, 0xB9_u8, 0x81_u8), (0xEF_u8, 0x44_u8, 0x44_u8)];
            for idx in 0..2 {
                let trail = &mut self.wingtip_trails[idx];
                let pt = tip_pts[idx];
                let should_push = match trail.back() {
                    Some(&last) => last.distance(pt) > 1.5_f32 && last.distance(pt) < 120.0_f32,
                    None => true,
                };
                if trail.back().map_or(false, |&last| last.distance(pt) >= 120.0_f32) {
                    trail.clear();
                }
                if should_push {
                    trail.push_back(pt);
                    while trail.len() > 16 {
                        trail.pop_front();
                    }
                }
                let n = trail.len();
                if n >= 2 {
                    let (r, g, b) = tip_cols[idx];
                    for k in 1..n {
                        let fade = (k as f32) / (n as f32);
                        let alpha = (fade * fade * 130.0) as u8;
                        painter.line_segment(
                            [trail[k - 1], trail[k]],
                            Stroke::new(1.0_f32 + fade * 1.8_f32, Color32::from_rgba_unmultiplied(r, g, b, alpha)),
                        );
                    }
                }
            }

            // Subtle Armed / Failsafe Breathing Viewport Border
            if self.state.is_armed || self.state.rc_protocol == "FAILSAFE" {
                let pulse = (0.5 + 0.5 * (ctx.input(|i| i.time) * 4.0).sin()) as f32;
                let alpha = (50.0 + pulse * 120.0) as u8;
                let warn_col = if self.state.rc_protocol == "FAILSAFE" {
                    Color32::from_rgba_unmultiplied(0xEF, 0x44, 0x44, alpha)
                } else {
                    Color32::from_rgba_unmultiplied(0xF5, 0x9E, 0x0B, alpha)
                };
                painter.rect_stroke(rect.shrink(1.5_f32), 4.0_f32, Stroke::new(2.5_f32, warn_col));
            }

            // 5. UPPER-RIGHT INTEGRATED AVIONICS GLASS CLUSTER (PFD Horizon + Compass Rose)
            let pfd_w = 264.0_f32;
            let pfd_h = 176.0_f32;
            let pfd_rect = Rect::from_min_size(
                pos2(rect.right() - pfd_w - 16.0_f32, rect.top() + 16.0_f32),
                vec2(pfd_w, pfd_h),
            );

            // Frosted Glass Pod Backing
            painter.rect_filled(pfd_rect, 8.0_f32, Color32::from_rgba_unmultiplied(0x0C, 0x12, 0x1E, 0xEE));
            painter.rect_stroke(pfd_rect, 8.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

            // Pod Title Bar
            painter.text(
                pos2(pfd_rect.left() + 10.0_f32, pfd_rect.top() + 12.0_f32),
                egui::Align2::LEFT_CENTER,
                "PRIMARY FLIGHT DISPLAY (PFD)",
                egui::FontId::monospace(8.5_f32),
                Color32::from_rgb(0x64, 0x74, 0x8B),
            );

            // Dual Gauges inside the Pod
            let gauge_r = 44.0_f32;
            let horizon_center = pos2(pfd_rect.left() + 66.0_f32, pfd_rect.top() + 82.0_f32);
            let compass_center = pos2(pfd_rect.right() - 66.0_f32, pfd_rect.top() + 82.0_f32);

            render_artificial_horizon(&painter, horizon_center, gauge_r, roll, pitch);
            render_compass_rose(&painter, compass_center, gauge_r, self.display_yaw);

            // Digital Readout Chips under Gauges
            painter.text(
                pos2(horizon_center.x, pfd_rect.bottom() - 12.0_f32),
                egui::Align2::CENTER_CENTER,
                format!("R:{:+.0}° P:{:+.0}°", roll, pitch),
                egui::FontId::monospace(9.5_f32),
                Color32::from_rgb(0x38, 0xBD, 0xF8),
            );

            painter.text(
                pos2(compass_center.x, pfd_rect.bottom() - 12.0_f32),
                egui::Align2::CENTER_CENTER,
                format!("{:03.0}° ({})", self.display_yaw, self.state.heading_cardinal),
                egui::FontId::monospace(9.5_f32),
                Color32::from_rgb(0xF5, 0x9E, 0x0B),
            );

            // 6. BOTTOM TELEMETRY FLIGHT DOCK (4 Discrete Tactical Cards)
            let dock_h = 62.0_f32;
            let dock_w = 720.0_f32.min(rect.width() - 80.0_f32);
            let dock_rect = Rect::from_center_size(
                pos2(rect.center().x, rect.bottom() - 42.0_f32),
                vec2(dock_w, dock_h),
            );

            painter.rect_filled(dock_rect, 8.0_f32, Color32::from_rgba_unmultiplied(0x0C, 0x12, 0x1E, 0xF5));
            painter.rect_stroke(dock_rect, 8.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

            let card_w = dock_w / 4.0_f32;
            let cards = [
                (
                    "FLIGHT DYNAMICS",
                    format!("R:{:+.0}°  P:{:+.0}°", roll, pitch),
                    format!("Yaw {:03.0}° • Level", self.display_yaw),
                    Color32::from_rgb(0x38, 0xBD, 0xF8),
                ),
                (
                    "ALTIMETER (MSL)",
                    format!("{:+.2} m", self.filter.altitude),
                    format!("VSI {:+.1} m/s • MS5611", self.filter.climb_rate),
                    Color32::from_rgb(0x10, 0xB9, 0x81),
                ),
                (
                    "GPS POSITIONING",
                    if self.state.gps_has_fix { "3D FIX".to_string() } else { "NO FIX".to_string() },
                    format!("Sats: {} • {:.1} m/s", self.state.gps_satellites, self.state.ground_speed_mps),
                    if self.state.gps_has_fix { Color32::from_rgb(0x10, 0xB9, 0x81) } else { Color32::from_rgb(0x94, 0xA3, 0xB8) },
                ),
                (
                    "POWER SYSTEM",
                    if self.state.battery_volt < 5.5_f32 { format!("{:.2} V (USB)", self.state.battery_volt) } else { format!("{:.2} V", self.state.battery_volt) },
                    format!("SOC {}% • {:.1} A", self.state.battery_soc, self.state.battery_curr_a),
                    if self.state.battery_volt >= 11.0_f32 { Color32::from_rgb(0x10, 0xB9, 0x81) } else { Color32::from_rgb(0xF5, 0x9E, 0x0B) },
                ),
            ];

            for (idx, (header, primary_val, sub_val, val_color)) in cards.iter().enumerate() {
                let card_x = dock_rect.left() + (idx as f32) * card_w;
                let card_center_x = card_x + card_w / 2.0_f32;

                // Vertical card divider
                if idx > 0 {
                    painter.line_segment(
                        [pos2(card_x, dock_rect.top() + 10.0_f32), pos2(card_x, dock_rect.bottom() - 10.0_f32)],
                        Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
                    );
                }

                // Card Header Tag
                painter.text(
                    pos2(card_center_x, dock_rect.top() + 12.0_f32),
                    egui::Align2::CENTER_CENTER,
                    *header,
                    egui::FontId::monospace(8.0_f32),
                    Color32::from_rgb(0x64, 0x74, 0x8B),
                );

                // Primary Value (Large, Crisp Monospace)
                painter.text(
                    pos2(card_center_x, dock_rect.top() + 29.0_f32),
                    egui::Align2::CENTER_CENTER,
                    primary_val,
                    egui::FontId::monospace(13.0_f32),
                    *val_color,
                );

                // Subtitle Meta Info
                painter.text(
                    pos2(card_center_x, dock_rect.top() + 48.0_f32),
                    egui::Align2::CENTER_CENTER,
                    sub_val,
                    egui::FontId::monospace(9.0_f32),
                    Color32::from_rgb(0x94, 0xA3, 0xB8),
                );
            }

            // 7. LEFT VERTICAL FLIGHT ACTION STRIP (Compact QGroundControl Icon-Above-Label Style)
            if self.state.connected {
                if let Some((_, _, opened_at)) = self.hud_confirm {
                    if opened_at.elapsed().as_secs_f32() > 5.0_f32 {
                        self.hud_confirm = None;
                    }
                }

                let bar_w = 66.0_f32;
                let bar_h = 258.0_f32.min(rect.height() - 120.0_f32);
                let bar_rect = Rect::from_min_size(
                    pos2(rect.left() + 14.0_f32, rect.top() + 16.0_f32),
                    vec2(bar_w, bar_h),
                );
                painter.rect_filled(bar_rect, 10.0_f32, Color32::from_rgba_unmultiplied(0x0C, 0x12, 0x1E, 0xEC));
                painter.rect_stroke(bar_rect, 10.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

                let mut pending_direct: Option<&'static str> = None;
                let mut pending_confirm_req: Option<(&'static str, &'static str)> = None;
                let is_armed = self.state.is_armed;
                let flight_mode = self.state.flight_mode;
                let in_failsafe = self.state.safety_desc.contains("FAILSAFE") || self.state.rc_protocol == "FAILSAFE";
                let low_batt = self.state.battery_volt >= 5.5_f32 && self.state.battery_soc > 0 && self.state.battery_soc < 15;
                let usb_only = self.state.battery_volt > 0.1_f32 && self.state.battery_volt < 5.5_f32;
                let gps_fix = self.state.gps_has_fix;
                let alt_m = self.state.altitude_m;

                ui.allocate_ui_at_rect(bar_rect.shrink(6.0_f32), |ui| {
                    ui.set_width(bar_w - 12.0_f32);
                    ui.vertical_centered(|ui| {
                        ui.spacing_mut().item_spacing.y = 5.0_f32;

                        let qgc_tile = |ui: &mut egui::Ui,
                                          icon: &str,
                                          label: &str,
                                          enabled: bool,
                                          reason: &str,
                                          fill: Color32,
                                          accent: Color32|
                         -> bool {
                            let resp = ui.add_enabled_ui(enabled, |ui| {
                                let (tile_rect, tile_resp) = ui.allocate_exact_size(
                                    vec2(54.0_f32, 44.0_f32),
                                    egui::Sense::click(),
                                );
                                let p = ui.painter();
                                let bg = if !enabled {
                                    Color32::from_rgba_unmultiplied(0x0F, 0x17, 0x2A, 150)
                                } else if tile_resp.hovered() {
                                    fill.linear_multiply(1.2)
                                } else {
                                    fill
                                };
                                let border = if !enabled {
                                    Color32::from_rgb(0x1E, 0x29, 0x3B)
                                } else if tile_resp.hovered() {
                                    accent
                                } else {
                                    Color32::from_rgb(0x33, 0x41, 0x55)
                                };
                                let fg = if enabled {
                                    accent
                                } else {
                                    Color32::from_rgb(0x47, 0x55, 0x69)
                                };

                                p.rect_filled(tile_rect, 7.0_f32, bg);
                                p.rect_stroke(tile_rect, 7.0_f32, Stroke::new(1.0_f32, border));
                                p.text(
                                    pos2(tile_rect.center().x, tile_rect.center().y - 7.0_f32),
                                    egui::Align2::CENTER_CENTER,
                                    icon,
                                    egui::FontId::proportional(14.0_f32),
                                    fg,
                                );
                                p.text(
                                    pos2(tile_rect.center().x, tile_rect.center().y + 11.0_f32),
                                    egui::Align2::CENTER_CENTER,
                                    label,
                                    egui::FontId::proportional(8.5_f32),
                                    fg,
                                );
                                tile_resp
                            }).inner;
                            if !enabled {
                                resp.clone().on_disabled_hover_text(reason);
                            }
                            enabled && resp.clicked()
                        };

                        if is_armed {
                            if qgc_tile(ui, "⏻", "Disarm", true, "", Color32::from_rgb(0x7F, 0x1D, 0x1D), Color32::WHITE) {
                                let msg = if alt_m > 0.5_f32 {
                                    "CANH BAO: Drone dang o do cao >0.5m! Chac chan DISARM cat motor?"
                                } else {
                                    "Xac nhan DISARM tat dong co?"
                                };
                                pending_confirm_req = Some(("disarm", msg));
                            }
                        } else {
                            let can_arm = !in_failsafe && !low_batt;
                            if qgc_tile(
                                ui,
                                "⏻",
                                "Arm",
                                can_arm,
                                "Khoa ARM: Dang Failsafe hoac Pin yeu (<15%)",
                                Color32::from_rgb(0x06, 0x4E, 0x3B),
                                Color32::from_rgb(0x6E, 0xE7, 0xB7),
                            ) {
                                pending_confirm_req = Some(("arm", "Xac nhan ARM motor? (Thao canh neu test ban)"));
                            }
                        }

                        if qgc_tile(
                            ui,
                            "▲",
                            "Takeoff",
                            is_armed && !in_failsafe && !usb_only,
                            "Yeu cau: Da ARM, khong Failsafe va dung Pin LiPo (>5.5V)",
                            Color32::from_rgb(0x0C, 0x4A, 0x6E),
                            Color32::from_rgb(0x7D, 0xD3, 0xFC),
                        ) {
                            pending_confirm_req = Some(("takeoff", "Xac nhan cat canh tu dong (TAKEOFF 1.5m)?"));
                        }

                        if qgc_tile(
                            ui,
                            "▼",
                            "Land",
                            is_armed,
                            "Chi kha dung khi drone dang ARM",
                            Color32::from_rgb(0x78, 0x35, 0x0F),
                            Color32::from_rgb(0xFD, 0xE6, 0x8A),
                        ) {
                            pending_confirm_req = Some(("land", "Xac nhan ha canh tu dong (LAND)?"));
                        }

                        if qgc_tile(
                            ui,
                            "↩",
                            "RTL",
                            is_armed && gps_fix && !in_failsafe,
                            "Yeu cau: Da ARM va co GPS 3D Fix",
                            Color32::from_rgb(0x31, 0x2E, 0x81),
                            Color32::from_rgb(0xC7, 0xD2, 0xFE),
                        ) {
                            pending_confirm_req = Some(("rtl", "Xac nhan quay ve diem xuat phat (RTL)?"));
                        }

                        let (mode_lbl, mode_fill, mode_fg, next_cmd) = if flight_mode == 1 {
                            (
                                "Stabilize",
                                Color32::from_rgb(0x04, 0x78, 0x57),
                                Color32::from_rgb(0xD1, 0xFA, 0xE5),
                                "mode stabilize",
                            )
                        } else {
                            (
                                "AltHold",
                                Color32::from_rgb(0x16, 0x20, 0x32),
                                Color32::from_rgb(0xE2, 0xE8, 0xF0),
                                "mode althold",
                            )
                        };
                        if qgc_tile(
                            ui,
                            "⏸",
                            mode_lbl,
                            !in_failsafe,
                            "Khong the doi Mode khi dang Failsafe",
                            mode_fill,
                            mode_fg,
                        ) {
                            pending_direct = Some(next_cmd);
                        }
                    });
                });

                if let Some(cmd) = pending_direct {
                    let _ = self.tx_cmd.send(format!("{}\r\n", cmd));
                    self.hud_confirm = None;
                    self.hud_confirm_slider = 0.0_f32;
                }
                if let Some((cmd, msg)) = pending_confirm_req {
                    self.hud_confirm = Some((cmd, msg, std::time::Instant::now()));
                    self.hud_confirm_slider = 0.0_f32;
                }

                // 2-Step QGC Slide-to-Confirm Card next to Flight Actions Strip
                if let Some((confirm_cmd, confirm_msg, opened_at)) = self.hud_confirm {
                    let secs_left = (5.0_f32 - opened_at.elapsed().as_secs_f32()).ceil().max(1.0_f32) as u32;
                    let conf_rect = Rect::from_min_size(
                        pos2(bar_rect.right() + 12.0_f32, bar_rect.top()),
                        vec2(268.0_f32, 122.0_f32),
                    );
                    painter.rect_filled(conf_rect, 8.0_f32, Color32::from_rgba_unmultiplied(0x14, 0x18, 0x24, 0xFA));
                    painter.rect_stroke(conf_rect, 8.0_f32, Stroke::new(1.5_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B)));

                    let mut do_execute = false;
                    let mut do_cancel = false;
                    let mut slider_val = self.hud_confirm_slider;

                    ui.allocate_ui_at_rect(conf_rect.shrink(10.0_f32), |ui| {
                        ui.vertical(|ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("SAFETY CONFIRM")
                                        .size(10.5_f32)
                                        .strong()
                                        .color(Color32::from_rgb(0xFB, 0xBF, 0x24)),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if ui.add_sized(
                                        [46.0_f32, 20.0_f32],
                                        egui::Button::new(egui::RichText::new("HUY").size(9.5_f32).color(Color32::from_rgb(0xCB, 0xD5, 0xE1)))
                                            .fill(Color32::from_rgb(0x1E, 0x29, 0x3B))
                                            .rounding(4.0_f32),
                                    ).clicked() {
                                        do_cancel = true;
                                    }
                                    ui.label(
                                        egui::RichText::new(format!("{}s", secs_left))
                                            .size(10.0_f32)
                                            .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                                    );
                                });
                            });
                            ui.add_space(4.0_f32);
                            ui.label(
                                egui::RichText::new(confirm_msg)
                                    .size(11.0_f32)
                                    .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                            );
                            ui.add_space(8.0_f32);

                            // QGC-style Slide-to-Confirm Track
                            let track_h = 30.0_f32;
                            let track_w = ui.available_width();
                            let (track_rect, track_resp) = ui.allocate_exact_size(
                                vec2(track_w, track_h),
                                egui::Sense::click_and_drag(),
                            );
                            let knob_w = 40.0_f32;
                            let usable_w = (track_rect.width() - knob_w).max(1.0_f32);

                            if track_resp.dragged() {
                                if let Some(ptr) = track_resp.interact_pointer_pos() {
                                    let rel = (ptr.x - track_rect.left() - knob_w * 0.5_f32) / usable_w;
                                    slider_val = rel.clamp(0.0_f32, 1.0_f32);
                                }
                            } else if slider_val < 0.92_f32 {
                                // Snap back smoothly if released before threshold
                                slider_val *= 0.75_f32;
                                if slider_val < 0.02_f32 {
                                    slider_val = 0.0_f32;
                                }
                            }

                            if slider_val >= 0.92_f32 {
                                do_execute = true;
                            }

                            let p = ui.painter();
                            p.rect_filled(track_rect, 15.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B));
                            p.rect_stroke(track_rect, 15.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x47, 0x55, 0x69)));

                            let fill_w = knob_w + usable_w * slider_val;
                            let fill_rect = Rect::from_min_size(track_rect.min, vec2(fill_w, track_h));
                            p.rect_filled(fill_rect, 15.0_f32, Color32::from_rgba_unmultiplied(0xDC, 0x26, 0x26, 175));

                            p.text(
                                track_rect.center() + vec2(12.0_f32, 0.0_f32),
                                egui::Align2::CENTER_CENTER,
                                "TRUOT DE XAC NHAN >>>",
                                egui::FontId::monospace(9.5_f32),
                                Color32::from_rgba_unmultiplied(0xF8, 0xFA, 0xFC, 210),
                            );

                            let knob_x = track_rect.left() + usable_w * slider_val;
                            let knob_rect = Rect::from_min_size(pos2(knob_x, track_rect.top() + 2.0_f32), vec2(knob_w, track_h - 4.0_f32));
                            p.rect_filled(knob_rect, 13.0_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B));
                            p.text(
                                knob_rect.center(),
                                egui::Align2::CENTER_CENTER,
                                ">>",
                                egui::FontId::monospace(12.0_f32),
                                Color32::from_rgb(0x0F, 0x17, 0x2A),
                            );
                        });
                    });

                    self.hud_confirm_slider = slider_val;
                    if do_execute {
                        let _ = self.tx_cmd.send(format!("{}\r\n", confirm_cmd));
                        self.hud_confirm = None;
                        self.hud_confirm_slider = 0.0_f32;
                    } else if do_cancel {
                        self.hud_confirm = None;
                        self.hud_confirm_slider = 0.0_f32;
                    }
                }
            }

            // QGroundControl Disconnected Blur Overlay & Quick Connect Action Card
            if !self.state.connected {
                crate::ui::overlay::render_disconnected_overlay(
                    ui,
                    rect,
                    "Primary Flight Display (HUD)",
                    &self.selected_port,
                    self.selected_baud,
                    &self.available_ports,
                    &self.tx_ctrl,
                );
            }
        });
    }

    fn render_map_view(&mut self, ctx: &Context) {
        egui::CentralPanel::default().show(ctx, |ui| {
            let (response, painter) = ui.allocate_painter(ui.available_size(), egui::Sense::hover());
            let rect = response.rect;

            // Deep Abyss Background (#080B11)
            painter.rect_filled(rect, 0.0_f32, Color32::from_rgb(0x08, 0x0B, 0x11));

            // Grid background
            let grid_step = 60.0_f32;
            let mut x = rect.left();
            while x < rect.right() {
                painter.line_segment(
                    [pos2(x, rect.top()), pos2(x, rect.bottom())],
                    Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x1E, 0x29, 0x3B, 0x40)),
                );
                x += grid_step;
            }
            let mut y = rect.top();
            while y < rect.bottom() {
                painter.line_segment(
                    [pos2(rect.left(), y), pos2(rect.right(), y)],
                    Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x1E, 0x29, 0x3B, 0x40)),
                );
                y += grid_step;
            }

            let center = rect.center();

            // Concentric range rings (50m, 100m, 200m)
            for (r, label) in [(80.0_f32, "50m"), (160.0_f32, "100m"), (240.0_f32, "200m")] {
                painter.circle_stroke(center, r, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 0x30)));
                painter.text(
                    pos2(center.x + r - 14.0_f32, center.y - 8.0_f32),
                    egui::Align2::LEFT_BOTTOM,
                    label,
                    egui::FontId::monospace(8.5_f32),
                    Color32::from_rgb(0x64, 0x74, 0x8B),
                );
            }

            // Rotating Radar Sweep Beam
            let sweep_ang = (ctx.input(|i| i.time) * 0.9) as f32 % std::f32::consts::TAU;
            let radar_r = 240.0_f32;
            for step in 0..8 {
                let a = sweep_ang - (step as f32) * 0.045_f32;
                let alpha = ((1.0 - (step as f32) / 8.0) * 55.0) as u8;
                let tip = center + vec2(a.sin() * radar_r, -a.cos() * radar_r);
                painter.line_segment(
                    [center, tip],
                    Stroke::new(2.0_f32, Color32::from_rgba_unmultiplied(0x10, 0xB9, 0x81, alpha)),
                );
            }

            // Home marker
            painter.circle_filled(center, 4.0_f32, Color32::from_rgb(0x10, 0xB9, 0x81));
            painter.circle_stroke(center, 8.0_f32, Stroke::new(1.2_f32, Color32::from_rgb(0x10, 0xB9, 0x81)));
            painter.text(
                pos2(center.x, center.y + 14.0_f32),
                egui::Align2::CENTER_TOP,
                "HOME",
                egui::FontId::monospace(9.0_f32),
                Color32::from_rgb(0x10, 0xB9, 0x81),
            );

            // UAV Position & Heading chevron + Fading Flight Trail
            let yaw_rad = self.display_yaw.to_radians();
            let uav_rel = vec2(yaw_rad.sin() * 40.0_f32, -yaw_rad.cos() * 40.0_f32);
            let should_push_map = match self.map_trail.back() {
                Some(&last) => (last - uav_rel).length() > 1.5_f32,
                None => true,
            };
            if should_push_map {
                self.map_trail.push_back(uav_rel);
                while self.map_trail.len() > 40 {
                    self.map_trail.pop_front();
                }
            }
            let n_map = self.map_trail.len();
            if n_map >= 2 {
                for k in 1..n_map {
                    let fade = (k as f32) / (n_map as f32);
                    let alpha = (fade * 150.0) as u8;
                    painter.line_segment(
                        [center + self.map_trail[k - 1], center + self.map_trail[k]],
                        Stroke::new(1.0_f32 + fade * 1.5_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, alpha)),
                    );
                }
            }
            let uav_pos = center + uav_rel;
            let tip = uav_pos + vec2(yaw_rad.sin() * 14.0_f32, -yaw_rad.cos() * 14.0_f32);
            let left_wing = uav_pos + vec2((yaw_rad + 2.4).sin() * 12.0_f32, -(yaw_rad + 2.4).cos() * 12.0_f32);
            let right_wing = uav_pos + vec2((yaw_rad - 2.4).sin() * 12.0_f32, -(yaw_rad - 2.4).cos() * 12.0_f32);

            painter.add(egui::Shape::convex_polygon(
                vec![tip, left_wing, uav_pos, right_wing],
                Color32::from_rgb(0x38, 0xBD, 0xF8),
                Stroke::new(1.0_f32, Color32::from_rgb(0xBA, 0xE6, 0xFD)),
            ));

            // GPS Telemetry Overlay Card in top-left
            let card_rect = Rect::from_min_size(pos2(rect.left() + 20.0_f32, rect.top() + 20.0_f32), vec2(280.0_f32, 110.0_f32));
            painter.rect_filled(card_rect, 6.0_f32, Color32::from_rgba_unmultiplied(0x0C, 0x12, 0x1E, 0xF0));
            painter.rect_stroke(card_rect, 6.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

            painter.text(
                pos2(card_rect.left() + 12.0_f32, card_rect.top() + 12.0_f32),
                egui::Align2::LEFT_TOP,
                "GNSS TACTICAL MAP",
                egui::FontId::monospace(10.0_f32),
                Color32::from_rgb(0x38, 0xBD, 0xF8),
            );
            painter.text(
                pos2(card_rect.left() + 12.0_f32, card_rect.top() + 32.0_f32),
                egui::Align2::LEFT_TOP,
                format!("• Fix: {} (Sats: {})", if self.state.gps_has_fix { "3D FIX" } else { "NO FIX" }, self.state.gps_satellites),
                egui::FontId::monospace(9.5_f32),
                if self.state.gps_has_fix { Color32::from_rgb(0x10, 0xB9, 0x81) } else { Color32::from_rgb(0xEF, 0x44, 0x44) },
            );
            painter.text(
                pos2(card_rect.left() + 12.0_f32, card_rect.top() + 52.0_f32),
                egui::Align2::LEFT_TOP,
                format!("• Lat: {:.6}°  Lon: {:.6}°", self.state.gps_lat, self.state.gps_lon),
                egui::FontId::monospace(9.5_f32),
                Color32::from_rgb(0xE2, 0xE8, 0xF0),
            );
            painter.text(
                pos2(card_rect.left() + 12.0_f32, card_rect.top() + 72.0_f32),
                egui::Align2::LEFT_TOP,
                format!("• MSL Alt: {:.1}m  Speed: {:.1}m/s", self.state.altitude_m, self.state.ground_speed_mps),
                egui::FontId::monospace(9.5_f32),
                Color32::from_rgb(0x94, 0xA3, 0xB8),
            );
        });
    }

    fn render_cli_view(&mut self, ctx: &Context) {
        egui::CentralPanel::default()
            .frame(egui::Frame::default().fill(Color32::from_rgb(0x09, 0x0D, 0x16)).inner_margin(12.0_f32))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("Interactive Pixhawk 2.4.8 CLI Shell")
                            .monospace()
                            .strong()
                            .size(13.5_f32)
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.button(egui::RichText::new("Clear").monospace().size(10.5_f32)).clicked() {
                            self.cli_history.clear();
                        }

                        if ui.button(egui::RichText::new("Export Log").monospace().size(10.5_f32)).clicked() {
                            let text = self.cli_history.join("\n");
                            ui.output_mut(|o| o.copied_text = text.clone());
                            if let Ok(_) = std::fs::write("pixhawk_cli_log.txt", &text) {
                                self.cli_history.push("[SYSTEM] Log exported to pixhawk_cli_log.txt and copied to clipboard.".to_string());
                            } else {
                                self.cli_history.push("[SYSTEM] Log copied to clipboard.".to_string());
                            }
                        }

                        let count_text = format!("{} lines", self.cli_history.len());
                        ui.label(egui::RichText::new(count_text).monospace().size(10.0_f32).color(Color32::from_rgb(0x64, 0x74, 0x8B)));
                    });
                });

                ui.add_space(4.0_f32);
                ui.separator();
                ui.add_space(4.0_f32);

                // Quick command chips
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        egui::RichText::new("Quick Commands:")
                            .monospace()
                            .size(10.0_f32)
                            .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                    );
                    let quick_cmds = [
                        "help", "safety", "mag_info", "io_info", "sd_info", "log_list",
                        "param_list", "batt_info", "gps_info", "telem_info", "boot_info",
                        "esc_cal", "esc_cal auto", "i2c_scan",
                        "safety_off", "safety_on", "disarm", "reboot",
                    ];
                    for cmd in quick_cmds {
                        let btn = egui::Button::new(
                            egui::RichText::new(cmd)
                                .monospace()
                                .size(10.0_f32)
                                .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                        )
                        .fill(Color32::from_rgb(0x13, 0x1C, 0x2E))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

                        if ui.add(btn).clicked() {
                            self.dispatch_cmd(cmd);
                        }
                    }
                });

                ui.add_space(4.0_f32);
                ui.separator();
                ui.add_space(4.0_f32);

                // Up / Down key navigation in history
                let up_pressed = ui.input(|i| i.key_pressed(egui::Key::ArrowUp));
                let down_pressed = ui.input(|i| i.key_pressed(egui::Key::ArrowDown));

                if up_pressed && !self.cli_cmd_history.is_empty() {
                    let next_idx = match self.cli_history_idx {
                        None => self.cli_cmd_history.len().saturating_sub(1),
                        Some(idx) => idx.saturating_sub(1),
                    };
                    self.cli_history_idx = Some(next_idx);
                    if let Some(cmd) = self.cli_cmd_history.get(next_idx) {
                        self.cli_input = cmd.clone();
                    }
                } else if down_pressed {
                    if let Some(idx) = self.cli_history_idx {
                        if idx + 1 < self.cli_cmd_history.len() {
                            let next_idx = idx + 1;
                            self.cli_history_idx = Some(next_idx);
                            if let Some(cmd) = self.cli_cmd_history.get(next_idx) {
                                self.cli_input = cmd.clone();
                            }
                        } else {
                            self.cli_history_idx = None;
                            self.cli_input.clear();
                        }
                    }
                }

                // Console output area
                let available_height = (ui.available_height() - 48.0_f32).max(100.0_f32);
                egui::Frame::default()
                    .fill(Color32::from_rgb(0x05, 0x08, 0x0F))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                    .rounding(4.0_f32)
                    .inner_margin(8.0_f32)
                    .show(ui, |ui| {
                        egui::ScrollArea::vertical()
                            .auto_shrink([false, false])
                            .max_height(available_height)
                            .stick_to_bottom(true)
                            .show(ui, |ui| {
                                for entry in &self.cli_history {
                                    let col = if entry.starts_with('>') {
                                        Color32::from_rgb(0x38, 0xBD, 0xF8) // Sent command (Cyan)
                                    } else if entry.starts_with("[ERROR]") || entry.starts_with("[SAFETY") || entry.contains("FAIL") {
                                        Color32::from_rgb(0xEF, 0x44, 0x44) // Error (Red)
                                    } else if entry.starts_with("[OK]") || entry.starts_with("[ARM]") || entry.starts_with("[PARAM]") || entry.starts_with("[IO]") || entry.contains("SUCCESS") {
                                        Color32::from_rgb(0x10, 0xB9, 0x81) // Success (Emerald)
                                    } else if entry.starts_with("[WARN]") || entry.contains("WARNING") {
                                        Color32::from_rgb(0xF5, 0x9E, 0x0B) // Warning (Amber)
                                    } else if entry.starts_with("[SYSTEM]") {
                                        Color32::from_rgb(0x94, 0xA3, 0xB8) // System (Slate)
                                    } else {
                                        Color32::from_rgb(0xCB, 0xD5, 0xE1) // Normal text
                                    };
                                    ui.label(egui::RichText::new(entry).monospace().size(10.5_f32).color(col));
                                }
                            });
                    });

                ui.add_space(6.0_f32);

                // Console input row
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new(">")
                            .monospace()
                            .strong()
                            .size(13.0_f32)
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );
                    let text_resp = ui.add(
                        egui::TextEdit::singleline(&mut self.cli_input)
                            .hint_text("Enter Pixhawk CLI command (e.g. 'help', 'io_info', 'safety_off')...")
                            .font(egui::TextStyle::Monospace)
                            .desired_width(ui.available_width() - 85.0_f32),
                    );

                    let enter_pressed = text_resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    let send_clicked = ui.button(egui::RichText::new("Send").monospace().size(11.0_f32)).clicked();

                    if (enter_pressed || send_clicked) && !self.cli_input.trim().is_empty() {
                        let cmd = self.cli_input.clone();
                        self.cli_input.clear();
                        self.dispatch_cmd(&cmd);
                        text_resp.request_focus();
                    }
                });
            });
    }
}

/// Full 3D Aircraft Rigid Body -> Eye-Level Screen Projection with Real-Time Yaw Rotation.
/// Body Coordinate System (NED/FRD Right-Handed Aircraft Standard):
///   bx: Forward (+X = Nose, -X = Tail)
///   by: Lateral (+Y = Starboard/Right, -Y = Port/Left)
///   bz: Vertical (+Z = Downward toward ground, -Z = Upward toward sky)
///   +Yaw = clockwise (turn right from above), -Yaw = counter-clockwise (turn left)
fn project_body_to_screen(
    center_3d: Pos2,
    roll_deg: f32,
    pitch_deg: f32,
    yaw_deg: f32,
    bx: f32,
    by: f32,
    bz: f32,
) -> Pos2 {
    let elev_rad = 16.0_f32.to_radians();
    let azim_rad = 18.0_f32.to_radians();
    let cos_e = elev_rad.cos();
    let sin_e = elev_rad.sin();
    let cos_a = azim_rad.cos();
    let sin_a = azim_rad.sin();

    let roll_rad = roll_deg.to_radians();
    let pitch_rad = pitch_deg.to_radians();
    let yaw_rad = yaw_deg.to_radians();

    let cos_y = yaw_rad.cos();
    let sin_y = yaw_rad.sin();
    let cos_p = pitch_rad.cos();
    let sin_p = pitch_rad.sin();
    let cos_r = roll_rad.cos();
    let sin_r = roll_rad.sin();

    // 1. Roll rotation around longitudinal X-axis
    let x1 = bx;
    let y1 = by * cos_r - bz * sin_r;
    let z1 = by * sin_r + bz * cos_r;

    // 2. Pitch rotation around lateral Y-axis
    let x2 = x1 * cos_p + z1 * sin_p;
    let y2 = y1;
    let z2 = -x1 * sin_p + z1 * cos_p;

    // 3. Yaw rotation around vertical Z-axis (+Yaw rotates nose toward +Y Starboard/Right)
    let x3 = x2 * cos_y - y2 * sin_y;
    let y3 = x2 * sin_y + y2 * cos_y;
    let z3 = z2;

    // 4. Camera Azimuth rotation
    let x_cam = x3 * cos_a + y3 * sin_a;
    let y_cam = -x3 * sin_a + y3 * cos_a;
    let z_cam = z3;

    // 5. Camera Elevation projection to 2D screen
    let screen_x = center_3d.x + y_cam;
    let screen_y = center_3d.y - (x_cam * sin_e - z_cam * cos_e);
    pos2(screen_x, screen_y)
}

#[cfg(test)]
mod tests {
    use super::project_body_to_screen;
    use egui::pos2;

    #[test]
    fn test_3d_yaw_sign_matches_ned_frd() {
        let center = pos2(400.0, 300.0);
        // Nose point (+X = 100.0)
        let nose_zero = project_body_to_screen(center, 0.0, 0.0, 0.0, 100.0, 0.0, 0.0);
        // +Yaw (30 deg) = turn right / clockwise from above -> nose moves right on screen (+screen_x)
        let nose_right = project_body_to_screen(center, 0.0, 0.0, 30.0, 100.0, 0.0, 0.0);
        // -Yaw (-30 deg) = turn left / counter-clockwise from above -> nose moves left on screen (-screen_x)
        let nose_left = project_body_to_screen(center, 0.0, 0.0, -30.0, 100.0, 0.0, 0.0);

        assert!(
            nose_right.x > nose_zero.x,
            "Positive yaw (+30 deg) must rotate nose right: right.x={} vs zero.x={}",
            nose_right.x,
            nose_zero.x
        );
        assert!(
            nose_left.x < nose_zero.x,
            "Negative yaw (-30 deg) must rotate nose left: left.x={} vs zero.x={}",
            nose_left.x,
            nose_zero.x
        );
    }
}
