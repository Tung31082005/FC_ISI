use eframe::egui::{self, pos2, vec2, Color32, Pos2, Rect, Stroke, Ui};
use crate::state::FlightState;

/// State and options for the QGC Radio & Transmitter Calibration Tab
#[derive(Clone)]
pub struct RadioViewState {
    pub transmitter_mode: usize, // 1: Mode 1, 2: Mode 2 (Default), 3: Mode 3, 4: Mode 4
    pub is_calibrating: bool,
    pub cal_step: usize,
    pub channel_names: [&'static str; 16],
    pub chassis_texture: Option<egui::TextureHandle>,
    pub switch_assignments: [String; 6], // [SE, SB, SA, S1, SC, SD]
    pub switch_channels: [usize; 6],     // PX4 1-based channel mapping (0=NONE/Unassigned, 1..=16=CH1..CH16)
    pub virtual_se_pressed: bool,
    pub virtual_s1_val: f32, // -1.0 .. 1.0 for simulated knob
    pub saved_to_fram_time: f64, // timestamp of last save to FRAM action
    pub last_rc_active_time: Option<f64>,
    pub last_rc_protocol: String,
    pub last_rc_channel_count: u8,
    pub last_rc_channels: [u16; 16],
    pub display_channels: [u16; 16],
    pub display_channels_init: bool,
    pub left_stick_trail: std::collections::VecDeque<(f32, f32, f64)>,
    pub right_stick_trail: std::collections::VecDeque<(f32, f32, f64)>,
    pub switch_last_pwms: [u16; 6],
    pub switch_last_init: bool,
    pub switch_ripple_times: [f64; 6],
    pub udp_socket: Option<std::sync::Arc<std::net::UdpSocket>>,
    pub udp_bind_attempted: bool,
    pub udp_rc_channels: [u16; 16],
    pub udp_rc_last_time: Option<f64>,
    pub flight_mode_slots: [usize; 3], // [POS1, POS2, POS3]: 0=STABILIZE, 1=ALT_HOLD, 2=ACRO, 3=POS_HOLD
}

impl std::fmt::Debug for RadioViewState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RadioViewState")
            .field("transmitter_mode", &self.transmitter_mode)
            .field("is_calibrating", &self.is_calibrating)
            .field("cal_step", &self.cal_step)
            .field("channel_names", &self.channel_names)
            .field("chassis_texture_loaded", &self.chassis_texture.is_some())
            .field("switch_assignments", &self.switch_assignments)
            .field("switch_channels", &self.switch_channels)
            .field("virtual_se_pressed", &self.virtual_se_pressed)
            .field("virtual_s1_val", &self.virtual_s1_val)
            .field("saved_to_fram_time", &self.saved_to_fram_time)
            .finish()
    }
}

impl Default for RadioViewState {
    fn default() -> Self {
        Self {
            transmitter_mode: 2, // Mode 2: Left (Throt/Yaw), Right (Pitch/Roll)
            is_calibrating: false,
            cal_step: 0,
            channel_names: [
                "CH1 (Roll)",
                "CH2 (Pitch)",
                "CH3 (Throttle)",
                "CH4 (Yaw)",
                "CH5 (Arm Switch)",
                "CH6 (Flight Mode)",
                "CH7 (Return to Home)",
                "CH8 (Aux 4)",
                "CH9 (Aux 5)",
                "CH10 (Aux 6)",
                "CH11 (Aux 7)",
                "CH12 (Aux 8)",
                "CH13 (Aux 9)",
                "CH14 (Aux 10)",
                "CH15 (Aux 11)",
                "CH16 (RSSI / Spare)",
            ],
            chassis_texture: None,
            switch_assignments: [
                "BEEPER".to_string(),        // SE
                "FLIGHT MODE".to_string(),   // SB
                "ARM / DISARM".to_string(),  // SA
                "CAMERA PITCH".to_string(),  // S1
                "RETURN TO HOME".to_string(),// SC
                "E-STOP (KILL)".to_string(), // SD
            ],
            // Matched to RadioMaster Pocket EdgeTX USB Joystick mapping:
            // Default PX4 1-based channels: SE=0 (Unassigned), SB=CH6, SA=CH5 (ARM), S1=0, SC=0, SD=0
            switch_channels: [0, 6, 5, 0, 0, 0],
            virtual_se_pressed: false,
            virtual_s1_val: 0.0_f32,
            saved_to_fram_time: 0.0_f64,
            last_rc_active_time: None,
            last_rc_protocol: String::new(),
            last_rc_channel_count: 0,
            last_rc_channels: [1500; 16],
            display_channels: [1500; 16],
            display_channels_init: false,
            left_stick_trail: std::collections::VecDeque::with_capacity(32),
            right_stick_trail: std::collections::VecDeque::with_capacity(32),
            switch_last_pwms: [1500; 6],
            switch_last_init: false,
            switch_ripple_times: [-10.0; 6],
            udp_socket: None,
            udp_bind_attempted: false,
            udp_rc_channels: [1500; 16],
            udp_rc_last_time: None,
            flight_mode_slots: [0, 1, 2],
        }
    }
}

impl RadioViewState {
    /// Synchronize switch channel mappings from Pixhawk parameters (loaded from FRAM Sector 2)
    pub fn sync_from_param_mgr(&mut self, param_mgr: &crate::param::ParamManager) {
        let mappings = [
            ("RC_MAP_BEEP_SW", "BEEPER"),
            ("RC_MAP_MODE_SW", "FLIGHT MODE"),
            ("RC_MAP_ARM_SW", "ARM / DISARM"),
            ("RC_MAP_RTL_SW", "RETURN TO HOME"),
            ("RC_MAP_KILL_SW", "E-STOP (KILL)"),
        ];

        for (param_name, func_name) in mappings {
            if let Some(p) = param_mgr.params.iter().find(|item| item.name.eq_ignore_ascii_case(param_name)) {
                let ch_1based = p.val.round().clamp(0.0, 16.0) as usize;
                // Find the switch card currently assigned to this function (0 = Unassigned/NONE, 1..=16 = CH1..CH16)
                if let Some(sw_idx) = self.switch_assignments.iter().position(|f| f == func_name) {
                    self.switch_channels[sw_idx] = ch_1based;
                }
            }
        }

        for (slot_idx, p_name) in ["FLT_MODE1", "FLT_MODE2", "FLT_MODE3"].iter().enumerate() {
            if let Some(p) = param_mgr.params.iter().find(|item| item.name.eq_ignore_ascii_case(p_name)) {
                self.flight_mode_slots[slot_idx] = p.val.round().clamp(0.0, 3.0) as usize;
            }
        }
    }

    /// Non-blocking UDP listener for tools/xbox_rc_bridge.py (127.0.0.1:14555)
    pub fn poll_udp_rc(&mut self, now_time: f64) -> bool {
        if !self.udp_bind_attempted {
            self.udp_bind_attempted = true;
            if let Ok(sock) = std::net::UdpSocket::bind("127.0.0.1:14555") {
                let _ = sock.set_nonblocking(true);
                self.udp_socket = Some(std::sync::Arc::new(sock));
            }
        }
        if let Some(ref sock) = self.udp_socket {
            let mut buf = [0u8; 256];
            while let Ok((len, _)) = sock.recv_from(&mut buf) {
                if let Ok(msg) = std::str::from_utf8(&buf[..len]) {
                    if let Some(csv) = msg.trim().strip_prefix("XBOX_RC:") {
                        let mut parsed = [1500u16; 16];
                        let mut count = 0;
                        for (idx, part) in csv.split(',').take(16).enumerate() {
                            if let Ok(v) = part.trim().parse::<u16>() {
                                parsed[idx] = v.clamp(900, 2100);
                                count += 1;
                            }
                        }
                        if count >= 4 {
                            self.udp_rc_channels = parsed;
                            self.udp_rc_last_time = Some(now_time);
                        }
                    }
                }
            }
        }
        self.udp_rc_last_time
            .map(|t| (now_time - t) < 0.5_f64)
            .unwrap_or(false)
    }
}

#[cfg(target_os = "windows")]
#[repr(C)]
struct JoyInfoEx {
    dw_size: u32,
    dw_flags: u32,
    dw_xpos: u32,
    dw_ypos: u32,
    dw_zpos: u32,
    dw_rpos: u32,
    dw_upos: u32,
    dw_vpos: u32,
    dw_buttons: u32,
    dw_button_number: u32,
    dw_pov: u32,
    dw_reserved1: u32,
    dw_reserved2: u32,
}

#[cfg(target_os = "windows")]
#[link(name = "winmm")]
extern "system" {
    fn joyGetPosEx(uJoyID: u32, pji: *mut JoyInfoEx) -> u32;
}

/// Direct USB Joystick Reader (Zero-alloc, WinMM DirectInput FFI)
#[derive(Clone, Copy, Debug)]
pub struct UsbJoystickState {
    pub connected: bool,
    pub channels: [u16; 16],
}

impl UsbJoystickState {
    pub fn poll() -> Self {
        #[cfg(target_os = "windows")]
        unsafe {
            let mut info = JoyInfoEx {
                dw_size: std::mem::size_of::<JoyInfoEx>() as u32,
                dw_flags: 0xFF, // JOY_RETURNALL
                dw_xpos: 32767,
                dw_ypos: 32767,
                dw_zpos: 32767,
                dw_rpos: 32767,
                dw_upos: 32767,
                dw_vpos: 32767,
                dw_buttons: 0,
                dw_button_number: 0,
                dw_pov: 0,
                dw_reserved1: 0,
                dw_reserved2: 0,
            };

            if joyGetPosEx(0, &mut info) == 0 {
                let map_axis = |v: u32| -> u16 {
                    (1000.0 + (v.min(65535) as f32 / 65535.0) * 1000.0).round() as u16
                };

                let mut ch = [1500u16; 16];
                // EdgeTX RadioMaster Pocket USB Joystick mapping (Direct Natural Direction):
                // CH1 (Roll)  <- X axis
                // CH2 (Pitch) <- Y axis (Push up = 2000µs, pull down = 1000µs)
                // CH3 (Throt) <- Z axis (Throttle up = 2000µs, throttle down = 1000µs)
                // CH4 (Yaw)   <- V axis (Pocket sends Yaw on dwVpos)
                ch[0] = map_axis(info.dw_xpos);
                ch[1] = map_axis(info.dw_ypos);
                ch[2] = map_axis(info.dw_zpos);
                ch[3] = map_axis(info.dw_vpos);

                // Aux controls (Knob S1, Switch Channels)
                ch[4] = map_axis(info.dw_upos); // CH5
                ch[5] = map_axis(info.dw_rpos); // CH6 (corrected: dwRpos is CH6)

                // Map buttons to CH7..CH16
                for btn_idx in 0..10 {
                    if (info.dw_buttons & (1 << btn_idx)) != 0 {
                        ch[6 + btn_idx] = 2000;
                    } else {
                        ch[6 + btn_idx] = 1000;
                    }
                }

                Self {
                    connected: true,
                    channels: ch,
                }
            } else {
                Self {
                    connected: false,
                    channels: [1500; 16],
                }
            }
        }

        #[cfg(not(target_os = "windows"))]
        {
            Self {
                connected: false,
                channels: [1500; 16],
            }
        }
    }
}

/// Unified effective RC State across Pixhawk telemetry and Direct USB Joystick
#[derive(Clone, Debug)]
pub struct EffectiveRcState {
    pub active: bool,
    pub protocol: String,
    pub channel_count: u8,
    pub channels: [u16; 16],
}

/// Loads the RadioMaster Pocket base chassis texture once into GPU VRAM
fn load_chassis_texture(ctx: &egui::Context) -> Option<egui::TextureHandle> {
    let image_bytes = include_bytes!("../../assets/radiomaster_pocket.jpg");
    match image::load_from_memory(image_bytes) {
        Ok(dynamic_image) => {
            let size = [dynamic_image.width() as usize, dynamic_image.height() as usize];
            let rgba = dynamic_image.to_rgba8();
            let color_image = egui::ColorImage::from_rgba_unmultiplied(size, rgba.as_raw());
            Some(ctx.load_texture("radiomaster_pocket_chassis", color_image, egui::TextureOptions::LINEAR))
        }
        Err(err) => {
            log::error!("Failed to decode radiomaster_pocket.jpg: {}", err);
            None
        }
    }
}

/// Renders the QGroundControl-style Radio & Transmitter view
pub fn render_radio_view(
    ui: &mut Ui,
    state: &FlightState,
    radio_state: &mut RadioViewState,
    _tx_cmd: &crossbeam_channel::Sender<String>,
) {
    // Ensure chassis texture is loaded into GPU memory (lazy one-time load)
    if radio_state.chassis_texture.is_none() {
        radio_state.chassis_texture = load_chassis_texture(ui.ctx());
    }

    // Determine unified effective RC state: Serial Telemetry first, transient <350ms holdover, then Xbox UDP bridge, fallback to USB Joystick
    let now_time = ui.input(|i| i.time);
    let udp_rc_active = radio_state.poll_udp_rc(now_time);
    let usb_joy = UsbJoystickState::poll();
    if !state.connected {
        radio_state.last_rc_active_time = None;
        radio_state.display_channels_init = false;
    }
    let mut eff_rc = if state.rc_active {
        radio_state.last_rc_active_time = Some(now_time);
        radio_state.last_rc_protocol = state.rc_protocol.clone();
        radio_state.last_rc_channel_count = state.rc_channel_count;
        radio_state.last_rc_channels = state.rc_channels;
        EffectiveRcState {
            active: true,
            protocol: state.rc_protocol.clone(),
            channel_count: state.rc_channel_count,
            channels: state.rc_channels,
        }
    } else if state.connected
        && state.rc_protocol != "FAILSAFE"
        && radio_state
            .last_rc_active_time
            .map(|t| (now_time - t) < 0.35_f64)
            .unwrap_or(false)
    {
        EffectiveRcState {
            active: true,
            protocol: radio_state.last_rc_protocol.clone(),
            channel_count: radio_state.last_rc_channel_count,
            channels: radio_state.last_rc_channels,
        }
    } else if udp_rc_active {
        EffectiveRcState {
            active: true,
            protocol: "XBOX BRIDGE (UDP)".to_string(),
            channel_count: 16,
            channels: radio_state.udp_rc_channels,
        }
    } else if usb_joy.connected {
        EffectiveRcState {
            active: true,
            protocol: "USB JOYSTICK (PC)".to_string(),
            channel_count: 16,
            channels: usb_joy.channels,
        }
    } else {
        radio_state.display_channels_init = false;
        let proto = if state.rc_protocol == "FAILSAFE" || state.rc_protocol == "TIMEOUT" {
            state.rc_protocol.clone()
        } else {
            "NO_SIGNAL".to_string()
        };
        EffectiveRcState {
            active: false,
            protocol: proto,
            channel_count: 0,
            channels: [1500; 16],
        }
    };

    if eff_rc.active {
        stabilize_display_channels(
            &eff_rc.channels,
            &mut radio_state.display_channels,
            &mut radio_state.display_channels_init,
        );
        eff_rc.channels = radio_state.display_channels;
    }

    ui.vertical(|ui| {
        // 1. TOP HEADER BAR: Connection, Protocol, Channel Count & Transmitter Mode
        render_top_header(ui, &eff_rc, radio_state, _tx_cmd);
        ui.add_space(6.0_f32);

        // 2. CENTRAL 16:9 VIEWPORT (RadioMaster Pocket Chassis & 60 FPS Dynamic Layers)
        render_radiomaster_viewport(ui, &eff_rc, radio_state);
    });

    // Keep polling UDP Xbox bridge & USB Joystick (~20Hz) even when RC is idle
    if !eff_rc.active {
        ui.ctx().request_repaint_after(std::time::Duration::from_millis(50));
    }
}

/// Renders the 16:9 Central Viewport with dark background and RadioMaster Pocket chassis
fn render_radiomaster_viewport(
    ui: &mut Ui,
    rc_eff: &EffectiveRcState,
    radio_state: &mut RadioViewState,
) {
    let available_size = ui.available_size();
    if available_size.x <= 10.0 || available_size.y <= 10.0 {
        return;
    }

    let (response, painter) = ui.allocate_painter(available_size, egui::Sense::hover());
    let canvas_rect = response.rect;

    // Layer 0: Background dark aerospace canvas (#0B131E)
    painter.rect_filled(canvas_rect, 0.0, Color32::from_rgb(0x0B, 0x13, 0x1E));

    // Layer 1: Calculate 16:9 Controller Rectangle centered in canvas
    let target_aspect = 16.0 / 9.0;
    let canvas_width = canvas_rect.width();
    let canvas_height = canvas_rect.height();

    // Leave a small margin (16px) around the controller
    let max_w = (canvas_width - 32.0).max(100.0);
    let max_h = (canvas_height - 32.0).max(100.0);

    let (ctrl_w, ctrl_h) = if max_w / max_h > target_aspect {
        // Limited by height
        (max_h * target_aspect, max_h)
    } else {
        // Limited by width
        (max_w, max_w / target_aspect)
    };

    let ctrl_min_x = canvas_rect.left() + (canvas_width - ctrl_w) * 0.5;
    let ctrl_min_y = canvas_rect.top() + (canvas_height - ctrl_h) * 0.5;
    let controller_rect = Rect::from_min_size(pos2(ctrl_min_x, ctrl_min_y), vec2(ctrl_w, ctrl_h));

    // Draw base chassis texture if loaded
    if let Some(ref texture) = radio_state.chassis_texture {
        painter.image(
            texture.id(),
            controller_rect,
            Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)),
            Color32::WHITE,
        );
    } else {
        painter.rect_stroke(
            controller_rect,
            8.0_f32,
            Stroke::new(2.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
        );
        painter.text(
            controller_rect.center(),
            egui::Align2::CENTER_CENTER,
            "LOADING RADIOMASTER CHASSIS...",
            egui::FontId::proportional(16.0_f32),
            Color32::from_rgb(0x94, 0xA3, 0xB8),
        );
    }

    let now_time = ui.input(|i| i.time);

    // Layer 2 & 3: 3D Stick Gimbals, Center OLED Status Screen, Antenna RF Waves & Integrated HUD Gauges
    render_antenna_rf_waves(&painter, controller_rect, rc_eff, now_time);
    render_oled_status_screen(&painter, controller_rect, rc_eff, radio_state);
    render_gimbals_and_hud_gauges(&painter, controller_rect, rc_eff, radio_state, now_time);

    // Layer 4: Symmetrical 6-Card Function Panels & Orthogonal Leader-Lines (Interactive)
    render_function_cards_and_leaderlines(ui, &painter, controller_rect, rc_eff, radio_state, now_time);

    // Keep 60 FPS animation smooth while RF waves, stick trails, or switch ripples are active
    let has_active_trail = !radio_state.left_stick_trail.is_empty() || !radio_state.right_stick_trail.is_empty();
    let has_active_ripple = radio_state
        .switch_ripple_times
        .iter()
        .any(|&t| (now_time - t) >= 0.0 && (now_time - t) < 0.60);
    if rc_eff.active
        || rc_eff.protocol == "FAILSAFE"
        || rc_eff.protocol == "TIMEOUT"
        || has_active_trail
        || has_active_ripple
    {
        ui.ctx().request_repaint();
    }
}

/// Renders animated RF signal arcs above the RadioMaster Pocket top antenna
fn render_antenna_rf_waves(
    painter: &egui::Painter,
    controller_rect: Rect,
    rc_eff: &EffectiveRcState,
    now_time: f64,
) {
    let ctrl_w = controller_rect.width();
    let ant_tip = uv_to_screen(controller_rect, 0.505_f32, 0.158_f32);

    if rc_eff.active {
        // 3 expanding RF arcs above antenna (-130 deg .. -50 deg)
        let start_deg: f32 = -130.0;
        let end_deg: f32 = -50.0;
        let segments = 14;
        for i in 0..3 {
            let phase = ((now_time * 1.15 + (i as f64) * 0.333) % 1.0) as f32;
            let radius = (ctrl_w * 0.010_f32) + phase * (ctrl_w * 0.026_f32);
            let alpha = ((1.0 - phase).powf(1.4) * 185.0) as u8;
            let col = if i % 2 == 0 {
                Color32::from_rgba_unmultiplied(56, 189, 248, alpha)
            } else {
                Color32::from_rgba_unmultiplied(52, 211, 153, alpha)
            };
            let stroke = Stroke::new(1.6_f32, col);
            let mut pts = Vec::with_capacity(segments + 1);
            for s in 0..=segments {
                let t = (s as f32) / (segments as f32);
                let ang = (start_deg + (end_deg - start_deg) * t).to_radians();
                pts.push(pos2(
                    ant_tip.x + ang.cos() * radius,
                    ant_tip.y + ang.sin() * radius,
                ));
            }
            painter.add(egui::Shape::line(pts, stroke));
        }
        // Subtle live beacon dot at antenna tip
        painter.circle_filled(
            ant_tip,
            3.0_f32,
            Color32::from_rgba_unmultiplied(52, 211, 153, 210),
        );
    } else if rc_eff.protocol == "FAILSAFE" || rc_eff.protocol == "TIMEOUT" {
        let pulse = (0.5 + 0.5 * (now_time * 6.0).sin()) as f32;
        let alpha = (70.0 + pulse * 150.0) as u8;
        let alert_col = if rc_eff.protocol == "FAILSAFE" {
            Color32::from_rgba_unmultiplied(248, 113, 113, alpha)
        } else {
            Color32::from_rgba_unmultiplied(251, 191, 36, alpha)
        };
        painter.circle_stroke(ant_tip, 6.0_f32 + pulse * 4.0_f32, Stroke::new(1.5_f32, alert_col));
        painter.circle_filled(ant_tip, 3.0_f32, alert_col);
    }
}

/// Helper mapping normalized UV (0.0..1.0) of controller_rect to screen coordinates
#[inline]
fn uv_to_screen(controller_rect: Rect, u: f32, v: f32) -> Pos2 {
    pos2(
        controller_rect.left() + u * controller_rect.width(),
        controller_rect.top() + v * controller_rect.height(),
    )
}

/// Renders live transmitter status inside the RadioMaster Pocket center OLED screen
fn render_oled_status_screen(
    painter: &egui::Painter,
    controller_rect: Rect,
    rc_eff: &EffectiveRcState,
    radio_state: &RadioViewState,
) {
    let tl = uv_to_screen(controller_rect, 0.459_f32, 0.429_f32);
    let br = uv_to_screen(controller_rect, 0.551_f32, 0.503_f32);
    let oled_rect = Rect::from_min_max(tl, br);
    let ctrl_w = controller_rect.width();
    if oled_rect.width() < 30.0 || oled_rect.height() < 16.0 {
        return;
    }

    painter.rect_filled(oled_rect, 3.0_f32, Color32::from_rgb(0x05, 0x0B, 0x14));
    let border_col = if rc_eff.active {
        Color32::from_rgb(0x10, 0xB9, 0x81)
    } else if rc_eff.protocol == "FAILSAFE" {
        Color32::from_rgb(0xEF, 0x44, 0x44)
    } else {
        Color32::from_rgb(0xF5, 0x9E, 0x0B)
    };
    painter.rect_stroke(oled_rect, 3.0_f32, Stroke::new(1.0_f32, border_col));

    let title_sz = (ctrl_w * 0.0074_f32).clamp(6.8, 10.5);
    let sub_sz = (ctrl_w * 0.0068_f32).clamp(6.2, 9.5);
    let oled_painter = painter.with_clip_rect(oled_rect.shrink(1.5));

    let short_proto = match rc_eff.protocol.as_str() {
        "XBOX BRIDGE (UDP)" => "XBOX UDP",
        "USB JOYSTICK (PC)" => "USB JOY",
        other => other,
    };
    let (link_txt, link_col) = if rc_eff.active {
        (format!("RX: {}", short_proto), Color32::from_rgb(0x34, 0xD3, 0x99))
    } else if rc_eff.protocol == "FAILSAFE" {
        ("FAILSAFE!".to_string(), Color32::from_rgb(0xF8, 0x71, 0x71))
    } else if rc_eff.protocol == "TIMEOUT" {
        ("RX TIMEOUT".to_string(), Color32::from_rgb(0xFB, 0xBF, 0x24))
    } else {
        ("NO SIGNAL".to_string(), Color32::from_rgb(0x94, 0xA3, 0xB8))
    };

    oled_painter.text(
        pos2(oled_rect.center().x, oled_rect.top() + oled_rect.height() * 0.24_f32),
        egui::Align2::CENTER_CENTER,
        link_txt,
        egui::FontId::monospace(title_sz),
        link_col,
    );

    let thr_pct = if rc_eff.active {
        (((rc_eff.channels[2] as f32 - 1000.0) / 10.0).clamp(0.0, 100.0)).round() as u32
    } else {
        0
    };
    let arm_ch_1based = radio_state.switch_channels[2];
    let is_arm_sw = mapped_channel_value(rc_eff, arm_ch_1based)
        .map(is_two_pos_active)
        .unwrap_or(false);
    let info_txt = if rc_eff.active {
        format!("{}CH T:{}% {}", rc_eff.channel_count, thr_pct, if is_arm_sw { "ARM" } else { "SAFE" })
    } else {
        format!("MODE:{} WAIT RX", radio_state.transmitter_mode)
    };
    painter.text(
        pos2(oled_rect.center().x, oled_rect.top() + oled_rect.height() * 0.56_f32),
        egui::Align2::CENTER_CENTER,
        info_txt,
        egui::FontId::monospace(sub_sz),
        Color32::from_rgb(0xE2, 0xE8, 0xF0),
    );

    // Mini 4-channel bar strip inside OLED bottom
    let pad_x = oled_rect.width() * 0.08_f32;
    let bar_area_w = oled_rect.width() - pad_x * 2.0;
    let mini_w = (bar_area_w - 6.0) / 4.0;
    let bar_y = oled_rect.top() + oled_rect.height() * 0.78_f32;
    let bar_h = (oled_rect.height() * 0.14_f32).max(3.0);
    for i in 0..4 {
        let bx = oled_rect.left() + pad_x + (i as f32) * (mini_w + 2.0);
        let bg = Rect::from_min_size(pos2(bx, bar_y), vec2(mini_w, bar_h));
        painter.rect_filled(bg, 1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B));
        if rc_eff.active {
            let frac = ((rc_eff.channels[i] as f32 - 1000.0) / 1000.0).clamp(0.05, 1.0);
            let fg = Rect::from_min_size(pos2(bx, bar_y), vec2(mini_w * frac, bar_h));
            painter.rect_filled(fg, 1.0_f32, Color32::from_rgb(0x38, 0xBD, 0xF8));
        }
    }
}

/// Renders 3D tilting sticks inside hollow gimbals and surrounding HUD gauges
fn render_gimbals_and_hud_gauges(
    painter: &egui::Painter,
    controller_rect: Rect,
    rc_eff: &EffectiveRcState,
    radio_state: &mut RadioViewState,
    now_time: f64,
) {
    let ctrl_w = controller_rect.width();
    let _ctrl_h = controller_rect.height();

    // UV coordinates of hollow gimbal sockets (calibrated from 1024x576 base asset)
    let left_center = uv_to_screen(controller_rect, 0.398_f32, 0.530_f32);
    let right_center = uv_to_screen(controller_rect, 0.612_f32, 0.530_f32);

    let travel_radius = ctrl_w * 0.0225_f32; // max mechanical travel of stick tip
    let head_radius = ctrl_w * 0.0095_f32;   // radius of knurled stick head

    // Extract live channel values with fallback
    let is_active = rc_eff.active;
    let ch = rc_eff.channels;

    // Mode 2 default:
    // Left: Yaw (CH4 - idx 3), Throttle (CH3 - idx 2)
    // Right: Roll (CH1 - idx 0), Pitch (CH2 - idx 1)
    let (ch_roll, ch_pitch, ch_throt, ch_yaw) = if radio_state.transmitter_mode == 1 {
        // Mode 1: Left (Yaw, Pitch), Right (Roll, Throttle)
        (ch[0], ch[1], ch[2], ch[3])
    } else {
        // Mode 2 (Default)
        (ch[0], ch[1], ch[2], ch[3])
    };

    let norm_roll = if is_active { ((ch_roll as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0) } else { 0.0 };
    let norm_pitch = if is_active { ((ch_pitch as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0) } else { 0.0 };
    let norm_throt = if is_active { ((ch_throt as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0) } else { -1.0 };
    let norm_yaw = if is_active { ((ch_yaw as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0) } else { 0.0 };

    // --- 1. UPDATE & RENDER STICK TRAILS + CENTER LOCK GLOW ---
    let trail_ttl = 0.45_f64;
    if is_active {
        let push_trail = |trail: &mut std::collections::VecDeque<(f32, f32, f64)>, nx: f32, ny: f32| {
            let should_push = match trail.back() {
                Some(&(lx, ly, _)) => (nx - lx).hypot(ny - ly) > 0.012,
                None => true,
            };
            if should_push {
                trail.push_back((nx, ny, now_time));
                while trail.len() > 26 {
                    trail.pop_front();
                }
            }
        };
        push_trail(&mut radio_state.left_stick_trail, norm_yaw, norm_throt);
        push_trail(&mut radio_state.right_stick_trail, norm_roll, norm_pitch);
    }
    while radio_state
        .left_stick_trail
        .front()
        .map(|&(_, _, t)| now_time - t > trail_ttl)
        .unwrap_or(false)
    {
        radio_state.left_stick_trail.pop_front();
    }
    while radio_state
        .right_stick_trail
        .front()
        .map(|&(_, _, t)| now_time - t > trail_ttl)
        .unwrap_or(false)
    {
        radio_state.right_stick_trail.pop_front();
    }

    render_stick_trail_and_center_glow(
        painter,
        left_center,
        travel_radius,
        &radio_state.left_stick_trail,
        norm_yaw,
        norm_throt,
        is_active,
        now_time,
        trail_ttl,
    );
    render_stick_trail_and_center_glow(
        painter,
        right_center,
        travel_radius,
        &radio_state.right_stick_trail,
        norm_roll,
        norm_pitch,
        is_active,
        now_time,
        trail_ttl,
    );

    // --- 1B. RENDER LEFT STICK (Yaw / Throttle) ---
    render_single_3d_stick(
        painter,
        left_center,
        norm_yaw,
        norm_throt,
        travel_radius,
        head_radius,
        is_active,
    );

    // --- 2. RENDER RIGHT STICK (Roll / Pitch) ---
    render_single_3d_stick(
        painter,
        right_center,
        norm_roll,
        norm_pitch,
        travel_radius,
        head_radius,
        is_active,
    );

    // --- 3. HUD MINI-GAUGES SÁT Ổ GIMBAL (4 THANH CÙNG ĐỘ DÀI & ĐỘ DÀY) ---
    let gauge_font = egui::FontId::monospace(ctrl_w * 0.0085_f32);
    let label_font = egui::FontId::proportional(ctrl_w * 0.0080_f32);

    // Chuẩn hóa kích thước đồng nhất tuyệt đối cho cả 4 thanh
    let bar_length = ctrl_w * 0.082_f32; // Chiều dài chuẩn hóa đồng nhất
    let bar_thickness = (ctrl_w * 0.005_f32).max(4.0_f32); // Độ dày đồng nhất

    // Dịch THR & PIT ra phía bên ngoài, YAW & ROL hạ nhẹ xuống dưới để không chạm nút nguồn giữa
    let offset_x = ctrl_w * 0.114_f32;
    let offset_y = ctrl_w * 0.077_f32;

    // 3.1. Left Gimbal: Throttle Vertical Gauge (dịch ra sườn trái, căn giữa theo trục Y)
    let throt_rect = Rect::from_min_size(
        pos2(
            left_center.x - offset_x - bar_thickness,
            left_center.y - bar_length * 0.5_f32,
        ),
        vec2(bar_thickness, bar_length),
    );

    render_vertical_gauge(
        painter,
        throt_rect,
        if is_active { ch_throt } else { 1000 },
        1000,
        2000,
        false, // not center-zero (bottom-to-top)
        "THR",
        is_active,
        &gauge_font,
        &label_font,
    );

    // 3.2. Left Gimbal: Yaw Horizontal Gauge (dịch thấp xuống dưới, căn giữa theo trục X)
    let yaw_rect = Rect::from_min_size(
        pos2(
            left_center.x - bar_length * 0.5_f32,
            left_center.y + offset_y,
        ),
        vec2(bar_length, bar_thickness),
    );

    render_horizontal_gauge(
        painter,
        yaw_rect,
        if is_active { ch_yaw } else { 1500 },
        "YAW",
        is_active,
        &gauge_font,
        &label_font,
    );

    // 3.3. Right Gimbal: Pitch Vertical Gauge (dịch ra sườn phải, căn giữa theo trục Y)
    let pitch_rect = Rect::from_min_size(
        pos2(
            right_center.x + offset_x,
            right_center.y - bar_length * 0.5_f32,
        ),
        vec2(bar_thickness, bar_length),
    );

    render_vertical_gauge(
        painter,
        pitch_rect,
        if is_active { ch_pitch } else { 1500 },
        1000,
        2000,
        true, // center-zero
        "PIT",
        is_active,
        &gauge_font,
        &label_font,
    );

    // 3.4. Right Gimbal: Roll Horizontal Gauge (dịch thấp xuống dưới, căn giữa theo trục X)
    let roll_rect = Rect::from_min_size(
        pos2(
            right_center.x - bar_length * 0.5_f32,
            right_center.y + offset_y,
        ),
        vec2(bar_length, bar_thickness),
    );

    render_horizontal_gauge(
        painter,
        roll_rect,
        if is_active { ch_roll } else { 1500 },
        "ROL",
        is_active,
        &gauge_font,
        &label_font,
    );
}

const FUNCTION_OPTIONS: [&str; 13] = [
    "ARM / DISARM",
    "STABILIZED / ANGLE",
    "ALTCTL / ALTITUDE",
    "POSHOLD / LOITER",
    "ACRO / RATE",
    "OFFBOARD (COMPANION)",
    "RETURN TO HOME",
    "E-STOP (KILL)",
    "BEEPER",
    "CAMERA PITCH",
    "LANDING GEAR",
    "PAYLOAD / GRIPPER",
    "DISABLED",
];

/// Renders the 6 symmetrical function assignment cards and orthogonal leader-lines
fn render_function_cards_and_leaderlines(
    ui: &mut Ui,
    painter: &egui::Painter,
    controller_rect: Rect,
    rc_eff: &EffectiveRcState,
    radio_state: &mut RadioViewState,
    now_time: f64,
) {
    let ctrl_w = controller_rect.width();
    let ctrl_h = controller_rect.height();

    let card_w = ctrl_w * 0.172_f32;
    let card_h = 64.0_f32;

    let left_card_x = controller_rect.left() + ctrl_w * 0.032_f32;
    let right_card_x = controller_rect.right() - ctrl_w * 0.032_f32 - card_w;

    // --- Calibrate Symmetrical Heights with Equal Vertical Gaps ---
    let node_y = controller_rect.top() + ctrl_h * 0.155_f32; // Row 1: SE and S1
    let inner_sw_y = controller_rect.top() + ctrl_h * 0.292_f32; // Row 2: SB and SC
    let card3_center_y = controller_rect.top() + ctrl_h * 0.429_f32; // Row 3: SA and SD origin

    let card1_y = node_y - card_h * 0.5_f32;
    let card2_y = inner_sw_y - card_h * 0.5_f32;
    let card3_y = card3_center_y - card_h * 0.5_f32;

    let ch_se = radio_state.switch_channels[0];
    let ch_sb = radio_state.switch_channels[1];
    let ch_sa = radio_state.switch_channels[2];
    let ch_s1 = radio_state.switch_channels[3];
    let ch_sc = radio_state.switch_channels[4];
    let ch_sd = radio_state.switch_channels[5];

    let se_rx = mapped_channel_value(rc_eff, ch_se);
    let s1_rx = mapped_channel_value(rc_eff, ch_s1);
    let sb_rx = mapped_channel_value(rc_eff, ch_sb);
    let sa_rx = mapped_channel_value(rc_eff, ch_sa);
    let sc_rx = mapped_channel_value(rc_eff, ch_sc);
    let sd_rx = mapped_channel_value(rc_eff, ch_sd);

    // Detect switch transitions to trigger ripple animations
    let current_switch_pwms = [
        se_rx.unwrap_or(if radio_state.virtual_se_pressed { 2000 } else { 1000 }),
        sb_rx.unwrap_or(1500),
        sa_rx.unwrap_or(1000),
        s1_rx.unwrap_or((1500.0 + radio_state.virtual_s1_val * 500.0) as u16),
        sc_rx.unwrap_or(1500),
        sd_rx.unwrap_or(1000),
    ];
    if !radio_state.switch_last_init {
        radio_state.switch_last_pwms = current_switch_pwms;
        radio_state.switch_last_init = true;
    } else {
        for idx in 0..6 {
            let diff = (current_switch_pwms[idx] as i32 - radio_state.switch_last_pwms[idx] as i32).abs();
            if diff > 140 {
                radio_state.switch_last_pwms[idx] = current_switch_pwms[idx];
                radio_state.switch_ripple_times[idx] = now_time;
            }
        }
    }

    // --- LEFT COLUMN CARDS ---
    let left_rect1 = Rect::from_min_size(pos2(left_card_x, card1_y), vec2(card_w, card_h));
    render_single_function_card(
        ui,
        painter,
        left_rect1,
        "SE",
        "Momentary",
        &mut radio_state.switch_channels[0],
        &mut radio_state.switch_assignments[0],
        se_rx.unwrap_or(if radio_state.virtual_se_pressed { 2000 } else { 1000 }),
        se_rx.is_some(),
        false,
        card_inactive_label(rc_eff, ch_se),
    );

    let left_rect2 = Rect::from_min_size(pos2(left_card_x, card2_y), vec2(card_w, card_h));
    render_single_function_card(
        ui,
        painter,
        left_rect2,
        "SB",
        "3-Pos Switch",
        &mut radio_state.switch_channels[1],
        &mut radio_state.switch_assignments[1],
        sb_rx.unwrap_or(1500),
        sb_rx.is_some(),
        true,
        card_inactive_label(rc_eff, ch_sb),
    );

    let left_rect3 = Rect::from_min_size(pos2(left_card_x, card3_y), vec2(card_w, card_h));
    render_single_function_card(
        ui,
        painter,
        left_rect3,
        "SA",
        "2-Pos Latch",
        &mut radio_state.switch_channels[2],
        &mut radio_state.switch_assignments[2],
        sa_rx.unwrap_or(1000),
        sa_rx.is_some(),
        false,
        card_inactive_label(rc_eff, ch_sa),
    );

    // --- RIGHT COLUMN CARDS ---
    let right_rect1 = Rect::from_min_size(pos2(right_card_x, card1_y), vec2(card_w, card_h));
    render_single_function_card(
        ui,
        painter,
        right_rect1,
        "S1",
        "Rotary Knob",
        &mut radio_state.switch_channels[3],
        &mut radio_state.switch_assignments[3],
        s1_rx.unwrap_or((1500.0 + radio_state.virtual_s1_val * 500.0) as u16),
        s1_rx.is_some(),
        false,
        card_inactive_label(rc_eff, ch_s1),
    );

    let right_rect2 = Rect::from_min_size(pos2(right_card_x, card2_y), vec2(card_w, card_h));
    render_single_function_card(
        ui,
        painter,
        right_rect2,
        "SC",
        "3-Pos Switch",
        &mut radio_state.switch_channels[4],
        &mut radio_state.switch_assignments[4],
        sc_rx.unwrap_or(1500),
        sc_rx.is_some(),
        true,
        card_inactive_label(rc_eff, ch_sc),
    );

    let right_rect3 = Rect::from_min_size(pos2(right_card_x, card3_y), vec2(card_w, card_h));
    render_single_function_card(
        ui,
        painter,
        right_rect3,
        "SD",
        "2-Pos Latch",
        &mut radio_state.switch_channels[5],
        &mut radio_state.switch_assignments[5],
        sd_rx.unwrap_or(1000),
        sd_rx.is_some(),
        false,
        card_inactive_label(rc_eff, ch_sd),
    );

    // --- FLOATING VIRTUAL NODES (Row 1) ---
    let node_se_pos = pos2(controller_rect.left() + ctrl_w * 0.282_f32, node_y);
    let node_s1_pos = pos2(controller_rect.right() - ctrl_w * 0.282_f32, node_y);
    render_virtual_nodes_and_switches(ui, painter, rc_eff, radio_state, node_se_pos, node_s1_pos);

    // --- LEADER-LINES (High-Precision Orthogonal Schematic Style) ---
    let dim_line_stroke = Stroke::new(1.2_f32, Color32::from_rgb(0x47, 0x55, 0x69));
    let dim_pin_color = Color32::from_rgb(0x38, 0xBD, 0xF8);
    let label_color = Color32::from_rgb(0xF8, 0xFA, 0xFC);
    let label_font = egui::FontId::proportional(11.0_f32);

    let line_style = |accent: Option<Color32>| -> (Stroke, Color32) {
        match accent {
            Some(c) => (Stroke::new(1.7_f32, c), c),
            None => (dim_line_stroke, dim_pin_color),
        }
    };

    // 1. Left Line 1: Card 1 -> Virtual SE Node (Straight Horizontal)
    let (se_stroke, se_dot) = line_style(switch_active_accent(ch_se, se_rx.is_some(), false, "SE", current_switch_pwms[0]));
    let p1_start = pos2(left_rect1.right(), left_rect1.center().y);
    let p1_end = pos2(node_se_pos.x - 60.0_f32, node_y);
    painter.circle_filled(p1_start, 2.2_f32, se_dot);
    painter.line_segment([p1_start, p1_end], se_stroke);
    painter.circle_filled(p1_end, 2.8_f32, se_dot);

    // 2. Left Line 2: Card 2 -> Switch SB (Straight Horizontal to Inner Switch)
    let (sb_stroke, sb_dot) = line_style(switch_active_accent(ch_sb, sb_rx.is_some(), true, "SB", current_switch_pwms[1]));
    let sb_pos = uv_to_screen(controller_rect, 0.415_f32, 0.292_f32);
    let p2_start = pos2(left_rect2.right(), left_rect2.center().y);
    painter.circle_filled(p2_start, 2.2_f32, sb_dot);
    painter.line_segment([p2_start, sb_pos], sb_stroke);
    painter.circle_filled(sb_pos, 3.2_f32, sb_dot);
    painter.text(pos2(sb_pos.x + 8.0_f32, sb_pos.y), egui::Align2::LEFT_CENTER, "SB", label_font.clone(), label_color);

    // 3. Left Line 3: Card 3 -> Switch SA (Crisp 90-degree Orthogonal Step to Outer Switch)
    let (sa_stroke, sa_dot) = line_style(switch_active_accent(ch_sa, sa_rx.is_some(), false, "SA", current_switch_pwms[2]));
    let sa_pos = uv_to_screen(controller_rect, 0.355_f32, 0.348_f32);
    let p3_start = pos2(left_rect3.right(), left_rect3.center().y);
    let corner_x_left = left_rect3.right() + ctrl_w * 0.052_f32;
    painter.circle_filled(p3_start, 2.2_f32, sa_dot);
    painter.line_segment([p3_start, pos2(corner_x_left, p3_start.y)], sa_stroke);
    painter.line_segment([pos2(corner_x_left, p3_start.y), pos2(corner_x_left, sa_pos.y)], sa_stroke);
    painter.line_segment([pos2(corner_x_left, sa_pos.y), sa_pos], sa_stroke);
    painter.circle_filled(sa_pos, 3.2_f32, sa_dot);
    painter.text(pos2(sa_pos.x - 8.0_f32, sa_pos.y), egui::Align2::RIGHT_CENTER, "SA", label_font.clone(), label_color);

    // 4. Right Line 1: Card 1 -> Virtual S1 Node (Straight Horizontal)
    let (s1_stroke, s1_dot) = line_style(switch_active_accent(ch_s1, s1_rx.is_some(), false, "S1", current_switch_pwms[3]));
    let pr1_start = pos2(right_rect1.left(), right_rect1.center().y);
    let pr1_end = pos2(node_s1_pos.x + 56.0_f32, node_y);
    painter.circle_filled(pr1_start, 2.2_f32, s1_dot);
    painter.line_segment([pr1_start, pr1_end], s1_stroke);
    painter.circle_filled(pr1_end, 2.8_f32, s1_dot);

    // 5. Right Line 2: Card 2 -> Switch SC (Straight Horizontal to Inner Switch)
    let (sc_stroke, sc_dot) = line_style(switch_active_accent(ch_sc, sc_rx.is_some(), true, "SC", current_switch_pwms[4]));
    let sc_pos = uv_to_screen(controller_rect, 0.585_f32, 0.292_f32);
    let pr2_start = pos2(right_rect2.left(), right_rect2.center().y);
    painter.circle_filled(pr2_start, 2.2_f32, sc_dot);
    painter.line_segment([pr2_start, sc_pos], sc_stroke);
    painter.circle_filled(sc_pos, 3.2_f32, sc_dot);
    painter.text(pos2(sc_pos.x - 8.0_f32, sc_pos.y), egui::Align2::RIGHT_CENTER, "SC", label_font.clone(), label_color);

    // 6. Right Line 3: Card 3 -> Switch SD (Crisp 90-degree Orthogonal Step to Outer Switch)
    let (sd_stroke, sd_dot) = line_style(switch_active_accent(ch_sd, sd_rx.is_some(), false, "SD", current_switch_pwms[5]));
    let sd_pos = uv_to_screen(controller_rect, 0.645_f32, 0.348_f32);
    let pr3_start = pos2(right_rect3.left(), right_rect3.center().y);
    let corner_x_right = right_rect3.left() - ctrl_w * 0.052_f32;
    painter.circle_filled(pr3_start, 2.2_f32, sd_dot);
    painter.line_segment([pr3_start, pos2(corner_x_right, pr3_start.y)], sd_stroke);
    painter.line_segment([pos2(corner_x_right, pr3_start.y), pos2(corner_x_right, sd_pos.y)], sd_stroke);
    painter.line_segment([pos2(corner_x_right, sd_pos.y), sd_pos], sd_stroke);
    painter.circle_filled(sd_pos, 3.2_f32, sd_dot);
    painter.text(pos2(sd_pos.x + 8.0_f32, sd_pos.y), egui::Align2::LEFT_CENTER, "SD", label_font, label_color);

    // --- SWITCH RIPPLE RINGS (On state change) ---
    let ripple_anchors = [
        node_se_pos,
        sb_pos,
        sa_pos,
        node_s1_pos,
        sc_pos,
        sd_pos,
    ];
    for (idx, &anchor) in ripple_anchors.iter().enumerate() {
        let age = now_time - radio_state.switch_ripple_times[idx];
        if age >= 0.0 && age < 0.55 {
            let t = (age / 0.55) as f32;
            let radius = 6.0_f32 + t * 24.0_f32;
            let alpha = ((1.0 - t).powf(1.3) * 210.0) as u8;
            let ring_col = if idx == 2 {
                Color32::from_rgba_unmultiplied(52, 211, 153, alpha) // Emerald accent on SA (ARM)
            } else {
                Color32::from_rgba_unmultiplied(56, 189, 248, alpha) // Sky blue on other switches
            };
            painter.circle_stroke(anchor, radius, Stroke::new(2.0_f32 * (1.0 - t * 0.5), ring_col));
        }
    }
}

/// Returns the glowing accent color when a switch/dial card is actively engaged
fn switch_active_accent(
    selected_ch: usize,
    is_active: bool,
    is_three_pos: bool,
    switch_name: &str,
    value: u16,
) -> Option<Color32> {
    if selected_ch == 0 || !is_active {
        return None;
    }
    if is_three_pos {
        if value > 1700 {
            Some(Color32::from_rgb(0x10, 0xB9, 0x81)) // POS 3 -> Emerald
        } else if value >= 1300 {
            Some(Color32::from_rgb(0x38, 0xBD, 0xF8)) // POS 2 -> Sky Blue
        } else {
            None
        }
    } else if switch_name == "S1" {
        if (value as i32 - 1500).abs() > 40 {
            Some(Color32::from_rgb(0x38, 0xBD, 0xF8))
        } else {
            None
        }
    } else if is_two_pos_active(value) {
        Some(Color32::from_rgb(0x10, 0xB9, 0x81)) // ACTIVE -> Emerald
    } else {
        None
    }
}

/// Renders a single function assignment card with an interactive channel selector and function dropdown
fn render_single_function_card(
    ui: &mut Ui,
    painter: &egui::Painter,
    rect: Rect,
    switch_name: &str,
    switch_type_label: &str,
    selected_ch: &mut usize,
    selected_func: &mut String,
    value: u16,
    is_active: bool,
    is_three_pos: bool,
    inactive_label: &str,
) {
    // 1. Card Background & Border (Glows when switch is engaged/active)
    let active_accent = switch_active_accent(*selected_ch, is_active, is_three_pos, switch_name, value);
    let bg_color = if active_accent.is_some() {
        Color32::from_rgba_unmultiplied(15, 32, 48, 242)
    } else {
        Color32::from_rgba_unmultiplied(15, 23, 42, 235)
    };
    painter.rect_filled(rect, 5.0_f32, bg_color);
    if let Some(accent) = active_accent {
        painter.rect_stroke(
            rect.expand(1.2_f32),
            6.0_f32,
            Stroke::new(
                3.0_f32,
                Color32::from_rgba_unmultiplied(accent.r(), accent.g(), accent.b(), 60),
            ),
        );
        painter.rect_stroke(rect, 5.0_f32, Stroke::new(1.5_f32, accent));
    } else {
        painter.rect_stroke(rect, 5.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
    }

    let pad_x = 8.0_f32;
    let title_y = rect.top() + 11.0_f32;

    // 2. Title: [SE] Momentary
    let title_text = format!("[{}] {}", switch_name, switch_type_label);
    painter.text(
        pos2(rect.left() + pad_x, title_y),
        egui::Align2::LEFT_CENTER,
        title_text,
        egui::FontId::proportional(10.0_f32),
        Color32::from_rgb(0xE2, 0xE8, 0xF0),
    );

    // 2.1 Channel Selector Mini-ComboBox on top-right of the card
    let ch_combo_w = 56.0_f32;
    let ch_combo_h = 18.0_f32;
    let ch_combo_rect = Rect::from_min_size(
        pos2(rect.right() - pad_x - ch_combo_w, rect.top() + 3.0_f32),
        vec2(ch_combo_w, ch_combo_h),
    );

    ui.allocate_ui_at_rect(ch_combo_rect, |ui| {
        ui.style_mut().spacing.button_padding = vec2(3.0, 1.0);
        let ch_label = if *selected_ch == 0 {
            "NONE".to_string()
        } else {
            format!("CH{}", *selected_ch)
        };
        let ch_color = if *selected_ch == 0 {
            Color32::from_rgb(0x94, 0xA3, 0xB8)
        } else {
            Color32::from_rgb(0x38, 0xBD, 0xF8)
        };
        egui::ComboBox::from_id_source(format!("rc_ch_combo_{}", switch_name))
            .selected_text(
                egui::RichText::new(ch_label)
                    .size(9.0_f32)
                    .monospace()
                    .strong()
                    .color(ch_color),
            )
            .width(ch_combo_w - 4.0_f32)
            .show_ui(ui, |ui| {
                if ui.selectable_label(*selected_ch == 0, "NONE (0)").clicked() {
                    *selected_ch = 0;
                }
                for ch_num in 1..=16 {
                    let is_sel = *selected_ch == ch_num;
                    let label = format!("CH{}", ch_num);
                    if ui.selectable_label(is_sel, label).clicked() {
                        *selected_ch = ch_num;
                    }
                }
            });
    });

    // 3. Interactive Function Combo Box (Dropdown Style)
    let combo_top = rect.top() + 23.0_f32;
    let combo_h = 22.0_f32;
    let combo_rect = Rect::from_min_size(
        pos2(rect.left() + pad_x, combo_top),
        vec2(rect.width() - pad_x * 2.0, combo_h),
    );

    ui.allocate_ui_at_rect(combo_rect, |ui| {
        ui.style_mut().spacing.button_padding = vec2(4.0, 2.0);
        egui::ComboBox::from_id_source(format!("rc_func_combo_{}", switch_name))
            .selected_text(
                egui::RichText::new(selected_func.as_str())
                    .size(9.5_f32)
                    .strong()
                    .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
            )
            .width(combo_rect.width() - 8.0_f32)
            .show_ui(ui, |ui| {
                for opt in &FUNCTION_OPTIONS {
                    let is_sel = selected_func.as_str() == *opt;
                    if ui.selectable_label(is_sel, *opt).clicked() {
                        *selected_func = opt.to_string();
                    }
                }
            });
    });

    // 4. Value Readout (Bottom Row)
    let val_y = rect.bottom() - 9.0_f32;
    let val_str = if is_active {
        format!("{} µs", value)
    } else {
        "--- µs".to_string()
    };

    painter.text(
        pos2(rect.left() + pad_x, val_y),
        egui::Align2::LEFT_CENTER,
        val_str,
        egui::FontId::monospace(10.0_f32),
        if is_active {
            Color32::from_rgb(0x38, 0xBD, 0xF8)
        } else {
            Color32::from_rgb(0x64, 0x74, 0x8B)
        },
    );

    // 5. Logical State Pill on right of bottom row
    let (state_text, state_color) = if *selected_ch == 0 {
        ("UNASSIGNED", Color32::from_rgb(0x64, 0x74, 0x8B))
    } else if !is_active {
        (inactive_label, Color32::from_rgb(0x47, 0x55, 0x69))
    } else if is_three_pos {
        if value < 1300 {
            ("POS 1", Color32::from_rgb(0x94, 0xA3, 0xB8))
        } else if value > 1700 {
            ("POS 3", Color32::from_rgb(0x10, 0xB9, 0x81))
        } else {
            ("POS 2", Color32::from_rgb(0x38, 0xBD, 0xF8))
        }
    } else {
        if is_two_pos_active(value) {
            ("ACTIVE", Color32::from_rgb(0x10, 0xB9, 0x81))
        } else {
            ("OFF", Color32::from_rgb(0x64, 0x74, 0x8B))
        }
    };

    painter.text(
        pos2(rect.right() - pad_x, val_y),
        egui::Align2::RIGHT_CENTER,
        state_text,
        egui::FontId::monospace(9.0_f32),
        state_color,
    );
}

/// Renders the floating virtual nodes on the left and right shoulders (Interactive)
fn render_virtual_nodes_and_switches(
    ui: &mut Ui,
    painter: &egui::Painter,
    rc_eff: &EffectiveRcState,
    radio_state: &mut RadioViewState,
    node_se_pos: Pos2,
    node_s1_pos: Pos2,
) {
    let se_rx = mapped_channel_value(rc_eff, radio_state.switch_channels[0]);
    let s1_rx = mapped_channel_value(rc_eff, radio_state.switch_channels[3]);
    let is_active = se_rx.is_some();

    let ch_se_val = se_rx.unwrap_or(if radio_state.virtual_se_pressed { 2000 } else { 1000 });
    let ch_s1_val = s1_rx.unwrap_or((1500.0 + radio_state.virtual_s1_val * 500.0) as u16);

    // 1. Virtual Node SE (Momentary) - Interactive Button
    let se_pill = Rect::from_center_size(node_se_pos, vec2(120.0_f32, 24.0_f32));
    let mut se_resp = ui.allocate_rect(se_pill, egui::Sense::click_and_drag());
    if se_resp.is_pointer_button_down_on() {
        radio_state.virtual_se_pressed = true;
    } else if !se_resp.hovered() || !ui.input(|i| i.pointer.primary_down()) {
        radio_state.virtual_se_pressed = false;
    }
    let is_se_hovered = se_resp.hovered();
    se_resp = se_resp.on_hover_text("Click & hold to test momentary press (SE - Beeper)");
    let _ = se_resp;

    let se_pressed = (is_active && ch_se_val > 1650) || (!is_active && radio_state.virtual_se_pressed);
    let se_bg = if se_pressed {
        Color32::from_rgb(0x0C, 0x4A, 0x6E)
    } else {
        Color32::from_rgba_unmultiplied(15, 23, 42, 230)
    };
    let se_border = if se_pressed {
        Color32::from_rgb(0x38, 0xBD, 0xF8)
    } else if is_se_hovered {
        Color32::from_rgb(0x60, 0xA5, 0xFA)
    } else {
        Color32::from_rgb(0x33, 0x41, 0x55)
    };

    painter.rect_filled(se_pill, 12.0_f32, se_bg);
    painter.rect_stroke(se_pill, 12.0_f32, Stroke::new(1.0_f32, se_border));

    // LED indicator dot
    let dot_center = pos2(se_pill.left() + 14.0_f32, se_pill.center().y);
    let dot_color = if se_pressed {
        Color32::from_rgb(0x38, 0xBD, 0xF8)
    } else if is_active {
        Color32::from_rgb(0x02, 0x84, 0xC7)
    } else {
        Color32::from_rgb(0x47, 0x55, 0x69)
    };
    painter.circle_filled(dot_center, 4.0_f32, dot_color);

    painter.text(
        pos2(se_pill.left() + 25.0_f32, se_pill.center().y),
        egui::Align2::LEFT_CENTER,
        "SE (MOMENTARY)",
        egui::FontId::proportional(10.0_f32),
        Color32::from_rgb(0xF8, 0xFA, 0xFC),
    );

    // 2. Virtual Node S1 (Rotary Knob) - Interactive Drag
    let s1_pill = Rect::from_center_size(node_s1_pos, vec2(112.0_f32, 24.0_f32));
    let mut s1_resp = ui.allocate_rect(s1_pill, egui::Sense::drag());
    if s1_resp.dragged() {
        let delta = s1_resp.drag_delta().x * 0.015_f32;
        radio_state.virtual_s1_val = (radio_state.virtual_s1_val + delta).clamp(-1.0, 1.0);
    }
    let is_s1_active = s1_resp.hovered() || s1_resp.dragged();
    s1_resp = s1_resp.on_hover_text("Drag horizontally to rotate dial (S1 - Rotary Knob)");
    let _ = s1_resp;

    let s1_border = if is_s1_active {
        Color32::from_rgb(0x60, 0xA5, 0xFA)
    } else {
        Color32::from_rgb(0x33, 0x41, 0x55)
    };

    painter.rect_filled(s1_pill, 12.0_f32, Color32::from_rgba_unmultiplied(15, 23, 42, 230));
    painter.rect_stroke(s1_pill, 12.0_f32, Stroke::new(1.0_f32, s1_border));

    // Rotary Dial Graphic
    let dial_center = pos2(s1_pill.left() + 14.0_f32, s1_pill.center().y);
    painter.circle_filled(dial_center, 7.0_f32, Color32::from_rgb(0x0A, 0x0E, 0x17));
    painter.circle_stroke(dial_center, 7.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));

    // Rotary needle (maps 1000..2000 µs to -135 deg .. +135 deg)
    let norm_s1 = if s1_rx.is_some() {
        ((ch_s1_val as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0)
    } else {
        radio_state.virtual_s1_val
    };
    let angle_rad = norm_s1 * (135.0_f32).to_radians() - std::f32::consts::FRAC_PI_2;
    // Glowing arc from center (-PI/2) to current rotary angle
    if norm_s1.abs() > 0.03 {
        let arc_segs = 12;
        let center_rad = -std::f32::consts::FRAC_PI_2;
        let mut arc_pts = Vec::with_capacity(arc_segs + 1);
        for s in 0..=arc_segs {
            let t = (s as f32) / (arc_segs as f32);
            let a = center_rad + (angle_rad - center_rad) * t;
            arc_pts.push(pos2(dial_center.x + a.cos() * 7.0_f32, dial_center.y + a.sin() * 7.0_f32));
        }
        painter.add(egui::Shape::line(
            arc_pts,
            Stroke::new(2.0_f32, Color32::from_rgb(0x34, 0xD3, 0x99)),
        ));
    }
    let needle_tip = pos2(
        dial_center.x + angle_rad.cos() * 5.5_f32,
        dial_center.y + angle_rad.sin() * 5.5_f32,
    );
    painter.line_segment([dial_center, needle_tip], Stroke::new(1.5_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));

    painter.text(
        pos2(s1_pill.left() + 25.0_f32, s1_pill.center().y),
        egui::Align2::LEFT_CENTER,
        "S1 (ROTARY)",
        egui::FontId::proportional(10.0_f32),
        Color32::from_rgb(0xF8, 0xFA, 0xFC),
    );
}

/// Renders fading stick motion trail and emerald center-lock glow for a gimbal
#[allow(clippy::too_many_arguments)]
fn render_stick_trail_and_center_glow(
    painter: &egui::Painter,
    center: Pos2,
    travel_radius: f32,
    trail: &std::collections::VecDeque<(f32, f32, f64)>,
    norm_x: f32,
    norm_y: f32,
    is_active: bool,
    now_time: f64,
    trail_ttl: f64,
) {
    if is_active && norm_x.abs() < 0.045 && norm_y.abs() < 0.045 {
        painter.circle_stroke(
            center,
            travel_radius * 0.42_f32,
            Stroke::new(1.4_f32, Color32::from_rgba_unmultiplied(16, 185, 129, 130)),
        );
    }

    if trail.len() >= 2 {
        let mut prev: Option<(Pos2, f32)> = None;
        for &(nx, ny, t) in trail.iter() {
            let age = (now_time - t).max(0.0);
            let fade = (1.0 - (age / trail_ttl) as f32).clamp(0.0, 1.0);
            let pt = pos2(
                center.x + nx * travel_radius,
                center.y - ny * travel_radius,
            );
            if let Some((p0, f0)) = prev {
                let f_mid = 0.5 * (f0 + fade);
                let alpha = (f_mid.powf(1.3) * 165.0) as u8;
                if alpha > 4 {
                    painter.line_segment(
                        [p0, pt],
                        Stroke::new(
                            1.0_f32 + f_mid * 2.4_f32,
                            Color32::from_rgba_unmultiplied(56, 189, 248, alpha),
                        ),
                    );
                }
            }
            prev = Some((pt, fade));
        }
    }
}

/// Renders a single 3D stick with tilting perspective metallic shaft and knurled head
fn render_single_3d_stick(
    painter: &egui::Painter,
    center: Pos2,
    norm_x: f32,
    norm_y: f32, // +1.0 is up, -1.0 is down
    travel_radius: f32,
    head_radius: f32,
    is_active: bool,
) {
    let tip = pos2(
        center.x + norm_x * travel_radius,
        center.y - norm_y * travel_radius, // invert screen Y
    );

    // 1. Subtle Socket Reference Crosshair (shows neutral center)
    let cross_len = travel_radius * 0.35_f32;
    let cross_color = Color32::from_rgba_unmultiplied(148, 163, 184, 40);
    painter.line_segment(
        [pos2(center.x - cross_len, center.y), pos2(center.x + cross_len, center.y)],
        Stroke::new(1.0_f32, cross_color),
    );
    painter.line_segment(
        [pos2(center.x, center.y - cross_len), pos2(center.x, center.y + cross_len)],
        Stroke::new(1.0_f32, cross_color),
    );

    // 2. 3D Perspective Tilting Shaft (Metallic Chrome)
    let dx = tip.x - center.x;
    let dy = tip.y - center.y;
    let dist = (dx * dx + dy * dy).sqrt();

    if dist > 1.0_f32 {
        // Shaft base shadow
        painter.line_segment(
            [center, tip],
            Stroke::new(head_radius * 0.55_f32, Color32::from_rgb(0x02, 0x06, 0x17)),
        );
        // Main chrome metallic shaft
        let shaft_color = if is_active {
            Color32::from_rgb(0x94, 0xA3, 0xB8)
        } else {
            Color32::from_rgb(0x47, 0x55, 0x69)
        };
        painter.line_segment([center, tip], Stroke::new(head_radius * 0.38_f32, shaft_color));

        // Highlight reflection glint on top side of shaft
        let glint_color = if is_active {
            Color32::from_rgb(0xE2, 0xE8, 0xF0)
        } else {
            Color32::from_rgb(0x64, 0x74, 0x8B)
        };
        painter.line_segment([center, tip], Stroke::new(head_radius * 0.15_f32, glint_color));
    }

    // 3. Knurled Stick Head (Cap)
    if is_active {
        // Outer cyan glow halo
        painter.circle_filled(
            tip,
            head_radius * 1.55_f32,
            Color32::from_rgba_unmultiplied(6, 182, 212, 35),
        );
        // Dark outer beveled rim
        painter.circle_filled(tip, head_radius, Color32::from_rgb(0x08, 0x2F, 0x49));
        // Vibrant cyan anodized face
        painter.circle_filled(tip, head_radius * 0.82_f32, Color32::from_rgb(0x02, 0x84, 0xC7));
        // Outer knurling ring
        painter.circle_stroke(
            tip,
            head_radius * 0.82_f32,
            Stroke::new(1.2_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)),
        );
        // Center CNC indent dot
        painter.circle_filled(tip, head_radius * 0.32_f32, Color32::from_rgb(0xF0, 0xF9, 0xFF));
    } else {
        // Inactive / No Receiver: Muted graphite gray
        painter.circle_filled(tip, head_radius, Color32::from_rgb(0x1E, 0x29, 0x3B));
        painter.circle_filled(tip, head_radius * 0.82_f32, Color32::from_rgb(0x33, 0x41, 0x55));
        painter.circle_stroke(
            tip,
            head_radius * 0.82_f32,
            Stroke::new(1.0_f32, Color32::from_rgb(0x64, 0x74, 0x8B)),
        );
        painter.circle_filled(tip, head_radius * 0.32_f32, Color32::from_rgb(0x94, 0xA3, 0xB8));
    }
}

/// Renders a vertical HUD gauge for Throttle or Pitch
fn render_vertical_gauge(
    painter: &egui::Painter,
    rect: Rect,
    value: u16,
    min_val: u16,
    max_val: u16,
    center_zero: bool,
    name: &str,
    is_active: bool,
    font_val: &egui::FontId,
    font_lbl: &egui::FontId,
) {
    // 0. Instrument Card Backdrop (occludes wireframe lines completely)
    let card_rect = Rect::from_center_size(
        rect.center(),
        vec2(rect.width() + 38.0_f32, rect.height() + 32.0_f32),
    );
    painter.rect_filled(card_rect, 4.0_f32, Color32::from_rgba_unmultiplied(11, 19, 30, 235));
    painter.rect_stroke(card_rect, 4.0_f32, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(30, 41, 59, 200)));

    // 1. Background Track
    painter.rect_filled(rect, 2.0_f32, Color32::from_rgb(0x0A, 0x0E, 0x17));
    painter.rect_stroke(rect, 2.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));

    // 2. Active Fill Bar
    let bar_color = if is_active {
        Color32::from_rgb(0x06, 0xB6, 0xD4)
    } else {
        Color32::from_rgb(0x47, 0x55, 0x69)
    };

    if center_zero {
        // Center zero (e.g. Pitch: 1500 is mid, 1000 is bottom, 2000 is top)
        let mid_y = rect.center().y;
        painter.line_segment(
            [pos2(rect.left() - 1.0, mid_y), pos2(rect.right() + 1.0, mid_y)],
            Stroke::new(1.0_f32, Color32::from_rgb(0x64, 0x74, 0x8B)),
        );

        let norm = ((value as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
        let bar_h = norm * (rect.height() * 0.5);
        if bar_h.abs() > 0.5 {
            let fill_rect = if norm > 0.0 {
                Rect::from_min_max(pos2(rect.left(), mid_y - bar_h), pos2(rect.right(), mid_y))
            } else {
                Rect::from_min_max(pos2(rect.left(), mid_y), pos2(rect.right(), mid_y - bar_h))
            };
            painter.rect_filled(fill_rect, 1.0_f32, bar_color);
        }
    } else {
        // Bottom to Top (e.g. Throttle: 1000 is bottom, 2000 is top)
        let range = (max_val - min_val).max(1) as f32;
        let frac = ((value.saturating_sub(min_val)) as f32 / range).clamp(0.0, 1.0);
        let fill_top = rect.bottom() - frac * rect.height();
        let fill_rect = Rect::from_min_max(pos2(rect.left(), fill_top), rect.right_bottom());
        painter.rect_filled(fill_rect, 1.0_f32, bar_color);
    }

    // 3. Text Readout (Label above bar, Value below bar)
    let val_str = if is_active {
        format!("{} µs", value)
    } else {
        "--- µs".to_string()
    };

    painter.text(
        pos2(rect.center().x, rect.top() - 4.0_f32),
        egui::Align2::CENTER_BOTTOM,
        name,
        font_lbl.clone(),
        Color32::from_rgb(0x94, 0xA3, 0xB8),
    );

    painter.text(
        pos2(rect.center().x, rect.bottom() + 4.0_f32),
        egui::Align2::CENTER_TOP,
        val_str,
        font_val.clone(),
        if is_active {
            Color32::from_rgb(0x38, 0xBD, 0xF8)
        } else {
            Color32::from_rgb(0x64, 0x74, 0x8B)
        },
    );
}

/// Renders a horizontal HUD gauge for Yaw or Roll (with inline name on left and value on right on the same row)
fn render_horizontal_gauge(
    painter: &egui::Painter,
    rect: Rect,
    value: u16,
    name: &str,
    is_active: bool,
    font_val: &egui::FontId,
    font_lbl: &egui::FontId,
) {
    let val_str = if is_active {
        format!("{} µs", value)
    } else {
        "--- µs".to_string()
    };

    // 0. Instrument Card Backdrop (encloses [NAME] [BAR] [VALUE] in a single inline horizontal pill)
    let card_rect = Rect::from_center_size(
        rect.center(),
        vec2(rect.width() + 82.0_f32, 20.0_f32),
    );
    painter.rect_filled(card_rect, 4.0_f32, Color32::from_rgba_unmultiplied(11, 19, 30, 235));
    painter.rect_stroke(card_rect, 4.0_f32, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(30, 41, 59, 200)));

    // 1. Inline Label on Left of Track (same row)
    painter.text(
        pos2(rect.left() - 6.0_f32, rect.center().y),
        egui::Align2::RIGHT_CENTER,
        name,
        font_lbl.clone(),
        Color32::from_rgb(0x94, 0xA3, 0xB8),
    );

    // 2. Background Track
    painter.rect_filled(rect, 2.0_f32, Color32::from_rgb(0x0A, 0x0E, 0x17));
    painter.rect_stroke(rect, 2.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));

    // 3. Active Center-Zero Fill Bar
    let mid_x = rect.center().x;
    painter.line_segment(
        [pos2(mid_x, rect.top() - 1.0), pos2(mid_x, rect.bottom() + 1.0)],
        Stroke::new(1.0_f32, Color32::from_rgb(0x64, 0x74, 0x8B)),
    );

    let bar_color = if is_active {
        Color32::from_rgb(0x06, 0xB6, 0xD4)
    } else {
        Color32::from_rgb(0x47, 0x55, 0x69)
    };

    let norm = ((value as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0);
    let bar_w = norm * (rect.width() * 0.5);
    if bar_w.abs() > 0.5 {
        let fill_rect = if norm > 0.0 {
            Rect::from_min_max(pos2(mid_x, rect.top()), pos2(mid_x + bar_w, rect.bottom()))
        } else {
            Rect::from_min_max(pos2(mid_x + bar_w, rect.top()), pos2(mid_x, rect.bottom()))
        };
        painter.rect_filled(fill_rect, 1.0_f32, bar_color);
    }

    // 4. Inline Value on Right of Track (same row)
    painter.text(
        pos2(rect.right() + 6.0_f32, rect.center().y),
        egui::Align2::LEFT_CENTER,
        val_str,
        font_val.clone(),
        if is_active {
            Color32::from_rgb(0x38, 0xBD, 0xF8)
        } else {
            Color32::from_rgb(0x64, 0x74, 0x8B)
        },
    );
}

fn render_top_header(
    ui: &mut Ui,
    rc_eff: &EffectiveRcState,
    radio_state: &mut RadioViewState,
    tx_cmd: &crossbeam_channel::Sender<String>,
) {
    egui::Frame::none()
        .fill(Color32::from_rgb(0x0F, 0x17, 0x2A))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
        .inner_margin(10.0_f32)
        .rounding(6.0_f32)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("RADIO TRANSMITTER SETUP")
                        .size(15.0_f32)
                        .strong()
                        .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
                );

                ui.add_space(12.0_f32);

                // Protocol / Status badge
                let (proto_bg, proto_border, proto_fg, proto_text) = if rc_eff.active {
                    (
                        Color32::from_rgb(0x06, 0x4E, 0x3B),
                        Color32::from_rgb(0x10, 0xB9, 0x81),
                        Color32::from_rgb(0x34, 0xD3, 0x99),
                        format!("RC: {}", rc_eff.protocol),
                    )
                } else if rc_eff.protocol == "FAILSAFE" {
                    (
                        Color32::from_rgb(0x7F, 0x1D, 0x1D),
                        Color32::from_rgb(0xEF, 0x44, 0x44),
                        Color32::from_rgb(0xFC, 0xA5, 0xA5),
                        "STATUS: FAILSAFE".to_string(),
                    )
                } else if rc_eff.protocol == "TIMEOUT" {
                    (
                        Color32::from_rgb(0x45, 0x1A, 0x03),
                        Color32::from_rgb(0xF5, 0x9E, 0x0B),
                        Color32::from_rgb(0xFB, 0xBF, 0x24),
                        "STATUS: RX TIMEOUT".to_string(),
                    )
                } else {
                    (
                        Color32::from_rgb(0x1E, 0x29, 0x3B),
                        Color32::from_rgb(0x47, 0x55, 0x69),
                        Color32::from_rgb(0xCB, 0xD5, 0xE1),
                        "STATUS: NO RECEIVER".to_string(),
                    )
                };

                let (badge_rect, _) = ui.allocate_exact_size(vec2(165.0_f32, 22.0_f32), egui::Sense::hover());
                ui.painter().rect_filled(badge_rect, 4.0_f32, proto_bg);
                ui.painter().rect_stroke(badge_rect, 4.0_f32, Stroke::new(1.0_f32, proto_border));
                ui.painter().text(
                    badge_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    proto_text,
                    egui::FontId::monospace(10.5_f32),
                    proto_fg,
                );

                ui.add_space(8.0_f32);
                let ch_str = if rc_eff.active {
                    format!("{} CHANNELS ACTIVE", rc_eff.channel_count)
                } else {
                    "0 CHANNELS".to_string()
                };
                ui.label(
                    egui::RichText::new(ch_str)
                        .size(11.0_f32)
                        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                );

                // Right side widgets (Transmitter Mode + Save to FRAM)
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    // 1. Transmitter Mode selector
                    egui::ComboBox::from_id_source("rc_mode_selector")
                        .selected_text(match radio_state.transmitter_mode {
                            1 => "Mode 1 (Right Throttle)",
                            2 => "Mode 2 (Left Throttle - Standard)",
                            3 => "Mode 3",
                            _ => "Mode 4",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(&mut radio_state.transmitter_mode, 1, "Mode 1 (Right Throttle)");
                            ui.selectable_value(&mut radio_state.transmitter_mode, 2, "Mode 2 (Left Throttle - Standard)");
                            ui.selectable_value(&mut radio_state.transmitter_mode, 3, "Mode 3");
                            ui.selectable_value(&mut radio_state.transmitter_mode, 4, "Mode 4");
                        });

                    ui.label(
                        egui::RichText::new("TRANSMITTER MODE:")
                            .size(11.0_f32)
                            .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                    );

                    ui.add_space(8.0_f32);
                    ui.separator();
                    ui.add_space(8.0_f32);

                    // 2. Save Confirmation Badge
                    let cur_time = ui.input(|i| i.time);
                    if cur_time - radio_state.saved_to_fram_time < 3.0 {
                        ui.label(
                            egui::RichText::new("✓ FRAM SAVED")
                                .size(11.0_f32)
                                .strong()
                                .color(Color32::from_rgb(0x10, 0xB9, 0x81)),
                        );
                        ui.add_space(4.0_f32);
                    }

                    // 3. Save to FRAM Button
                    let save_btn = egui::Button::new(
                        egui::RichText::new("💾 SAVE TO FRAM")
                            .size(10.5_f32)
                            .strong()
                            .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
                    )
                    .fill(Color32::from_rgb(0x10, 0xB9, 0x81));

                    if ui.add(save_btn).on_hover_text("Send RC switch mapping to Pixhawk and save permanently into FRAM FM25V02A").clicked() {
                        // Scan switch assignments and send corresponding param_set CLI commands (PX4 0=Unassigned, 1..=16)
                        for i in 0..6 {
                            let ch_num = radio_state.switch_channels[i];
                            let func = radio_state.switch_assignments[i].as_str();
                            let param_name = match func {
                                "ARM / DISARM" => Some("RC_MAP_ARM_SW"),
                                "FLIGHT MODE" => Some("RC_MAP_MODE_SW"),
                                "RETURN TO HOME" => Some("RC_MAP_RTL_SW"),
                                "E-STOP (KILL)" => Some("RC_MAP_KILL_SW"),
                                "BEEPER" => Some("RC_MAP_BEEP_SW"),
                                _ => None,
                            };
                            if let Some(p_name) = param_name {
                                let _ = tx_cmd.send(format!("param_set {} {}\r\n", p_name, ch_num));
                            }
                        }
                        // Also save programmable Flight Mode slots (FLT_MODE1..3)
                        for (slot_idx, p_name) in ["FLT_MODE1", "FLT_MODE2", "FLT_MODE3"].iter().enumerate() {
                            let _ = tx_cmd.send(format!("param_set {} {}\r\n", p_name, radio_state.flight_mode_slots[slot_idx]));
                        }
                        // Command Pixhawk to commit in-RAM parameter cache to FRAM non-volatile storage
                        let _ = tx_cmd.send("param_save\r\n".to_string());
                        radio_state.saved_to_fram_time = ui.input(|i| i.time);
                    }
                });
            });

            // Row 2: PX4-Style Flight Mode Slot Selectors (POS 1 / POS 2 / POS 3)
            ui.add_space(6.0_f32);
            ui.separator();
            ui.add_space(4.0_f32);
            ui.horizontal(|ui| {
                let mode_ch = radio_state
                    .switch_assignments
                    .iter()
                    .position(|f| f == "FLIGHT MODE")
                    .map(|idx| radio_state.switch_channels[idx])
                    .unwrap_or(0);
                let mode_pwm = mapped_channel_value(rc_eff, mode_ch);
                let active_slot = mode_pwm.map(|pwm| {
                    if pwm < 1300 {
                        0usize
                    } else if pwm > 1700 {
                        2usize
                    } else {
                        1usize
                    }
                });

                let ch_tag = if mode_ch == 0 {
                    "UNASSIGNED".to_string()
                } else {
                    format!("CH{}", mode_ch)
                };
                ui.label(
                    egui::RichText::new(format!("FLIGHT MODE SLOTS ({}):", ch_tag))
                        .monospace()
                        .strong()
                        .size(10.5_f32)
                        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                );
                ui.add_space(6.0_f32);

                const MODE_NAMES: [&str; 4] = ["STABILIZE", "ALT_HOLD", "ACRO", "POS_HOLD"];
                const SLOT_LABELS: [&str; 3] = ["POS 1 (<1300)", "POS 2 (1300-1700)", "POS 3 (>1700)"];
                const PARAM_NAMES: [&str; 3] = ["FLT_MODE1", "FLT_MODE2", "FLT_MODE3"];

                for slot in 0..3 {
                    let is_slot_active = active_slot == Some(slot);
                    let border_col = if is_slot_active {
                        Color32::from_rgb(0x10, 0xB9, 0x81)
                    } else {
                        Color32::from_rgb(0x33, 0x41, 0x55)
                    };
                    let fill_col = if is_slot_active {
                        Color32::from_rgba_unmultiplied(16, 185, 129, 30)
                    } else {
                        Color32::from_rgb(0x0B, 0x13, 0x1E)
                    };

                    egui::Frame::none()
                        .fill(fill_col)
                        .stroke(Stroke::new(1.0_f32, border_col))
                        .rounding(4.0_f32)
                        .inner_margin(egui::Margin::symmetric(6.0_f32, 3.0_f32))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new(SLOT_LABELS[slot])
                                        .monospace()
                                        .size(10.0_f32)
                                        .color(if is_slot_active {
                                            Color32::from_rgb(0x34, 0xD3, 0x99)
                                        } else {
                                            Color32::from_rgb(0x94, 0xA3, 0xB8)
                                        }),
                                );
                                let cur_m = radio_state.flight_mode_slots[slot].min(3);
                                let mut chosen = cur_m;
                                egui::ComboBox::from_id_source(format!("flt_mode_slot_{}", slot))
                                    .width(96.0_f32)
                                    .selected_text(
                                        egui::RichText::new(MODE_NAMES[cur_m])
                                            .monospace()
                                            .strong()
                                            .size(10.0_f32)
                                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                                    )
                                    .show_ui(ui, |ui| {
                                        for (m_idx, m_name) in MODE_NAMES.iter().enumerate() {
                                            ui.selectable_value(&mut chosen, m_idx, *m_name);
                                        }
                                    });
                                if chosen != cur_m {
                                    radio_state.flight_mode_slots[slot] = chosen;
                                    let _ = tx_cmd.send(format!("param_set {} {}\r\n", PARAM_NAMES[slot], chosen));
                                }
                            });
                        });
                    ui.add_space(4.0_f32);
                }
            });
        });
}

#[allow(dead_code)]
fn render_gimbals_column(
    ui: &mut Ui,
    state: &FlightState,
    radio_state: &mut RadioViewState,
    tx_cmd: &crossbeam_channel::Sender<String>,
) {
    egui::Frame::none()
        .fill(Color32::from_rgb(0x0A, 0x0E, 0x17))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
        .inner_margin(12.0_f32)
        .rounding(6.0_f32)
        .show(ui, |ui| {
            ui.vertical(|ui| {
                ui.label(
                    egui::RichText::new("2D GIMBAL STICK MONITORS")
                        .size(13.0_f32)
                        .strong()
                        .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                );
                ui.add_space(8.0_f32);

                // Map channels according to Transmitter Mode
                let ch1 = state.rc_channels[0]; // Roll
                let ch2 = state.rc_channels[1]; // Pitch
                let ch3 = state.rc_channels[2]; // Throttle
                let ch4 = state.rc_channels[3]; // Yaw

                let (left_x, left_y, left_name_x, left_name_y, right_x, right_y, right_name_x, right_name_y) =
                    match radio_state.transmitter_mode {
                        1 => (ch4, ch2, "Yaw", "Pitch", ch1, ch3, "Roll", "Throttle"),
                        _ => (ch4, ch3, "Yaw", "Throttle", ch1, ch2, "Roll", "Pitch"),
                    };

                // Normalize PWM [1000..2000] -> [-1.0..+1.0]
                let norm_stick = |pwm: u16| -> f32 {
                    let clamped = (pwm as f32).clamp(1000.0_f32, 2000.0_f32);
                    (clamped - 1500.0_f32) / 500.0_f32
                };

                let lx_norm = norm_stick(left_x);
                let ly_norm = norm_stick(left_y);
                let rx_norm = norm_stick(right_x);
                let ry_norm = norm_stick(right_y);

                // Place 2 Gimbals horizontally with 2 equal columns (50% - 50%)
                ui.columns(2, |cols| {
                    render_single_stick_box(
                        &mut cols[0],
                        "LEFT GIMBAL",
                        left_name_x,
                        left_name_y,
                        left_x,
                        left_y,
                        lx_norm,
                        ly_norm,
                    );

                    render_single_stick_box(
                        &mut cols[1],
                        "RIGHT GIMBAL",
                        right_name_x,
                        right_name_y,
                        right_x,
                        right_y,
                        rx_norm,
                        ry_norm,
                    );
                });

                ui.add_space(20.0_f32);

                // Calibration Control Panel
                render_calibration_wizard(ui, radio_state, tx_cmd);
            });
        });
}

fn render_single_stick_box(
    ui: &mut Ui,
    title: &str,
    axis_x_name: &str,
    axis_y_name: &str,
    pwm_x: u16,
    pwm_y: u16,
    norm_x: f32, // -1.0 to +1.0
    norm_y: f32, // -1.0 to +1.0
) {
    ui.vertical_centered(|ui| {
        ui.label(
            egui::RichText::new(title)
                .size(11.0_f32)
                .strong()
                .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
        );
        ui.label(
            egui::RichText::new(format!("Y: {}  |  X: {}", axis_y_name, axis_x_name))
                .size(10.0_f32)
                .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
        );
        ui.add_space(4.0_f32);

        let box_size = 135.0_f32;
        let (rect, _response) = ui.allocate_exact_size(vec2(box_size, box_size), egui::Sense::hover());
        let painter = ui.painter();

        // 1. Box Background & Frame
        painter.rect_filled(rect, 6.0_f32, Color32::from_rgb(0x04, 0x07, 0x11));
        painter.rect_stroke(rect, 6.0_f32, Stroke::new(1.5_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

        let center = rect.center();

        // Crosshairs
        painter.line_segment(
            [Pos2::new(rect.left() + 8.0_f32, center.y), Pos2::new(rect.right() - 8.0_f32, center.y)],
            Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
        );
        painter.line_segment(
            [Pos2::new(center.x, rect.top() + 8.0_f32), Pos2::new(center.x, rect.bottom() - 8.0_f32)],
            Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
        );

        // Center Deadband Target Ring
        painter.circle_stroke(center, 12.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

        // 2. Stick Cursor Dot Position (Y is inverted in screen space)
        let stick_x = center.x + norm_x * (box_size * 0.42_f32);
        let stick_y = center.y - norm_y * (box_size * 0.42_f32);
        let stick_pos = Pos2::new(stick_x, stick_y);

        // Cursor Dot (Sky Blue with glow)
        painter.circle_filled(stick_pos, 7.0_f32, Color32::from_rgb(0x38, 0xBD, 0xF8));
        painter.circle_stroke(stick_pos, 9.0_f32, Stroke::new(1.5_f32, Color32::from_rgb(0x7D, 0xD3, 0xFC)));

        ui.add_space(4.0_f32);
        ui.label(
            egui::RichText::new(format!("X: {}µs  Y: {}µs", pwm_x, pwm_y))
                .size(10.5_f32)
                .monospace()
                .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
        );
    });
}

fn render_calibration_wizard(
    ui: &mut Ui,
    radio_state: &mut RadioViewState,
    tx_cmd: &crossbeam_channel::Sender<String>,
) {
    egui::Frame::none()
        .fill(Color32::from_rgb(0x04, 0x07, 0x11))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
        .inner_margin(10.0_f32)
        .rounding(6.0_f32)
        .show(ui, |ui| {
            ui.vertical(|ui| {
                ui.label(
                    egui::RichText::new("TRANSMITTER CALIBRATION")
                        .size(12.0_f32)
                        .strong()
                        .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
                );
                ui.label(
                    egui::RichText::new("Calibrate stick endpoints and centers to ensure flight safety.")
                        .size(10.5_f32)
                        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                );
                ui.add_space(6.0_f32);

                ui.horizontal(|ui| {
                    if !radio_state.is_calibrating {
                        if ui.button(egui::RichText::new("▶ START CALIBRATION").size(11.0_f32).strong().color(Color32::WHITE)).clicked() {
                            radio_state.is_calibrating = true;
                            radio_state.cal_step = 1;
                            let _ = tx_cmd.send("rc_info\n".to_string());
                        }
                    } else {
                        if ui.button(egui::RichText::new("✔ NEXT STEP").size(11.0_f32).strong().color(Color32::from_rgb(0x34, 0xD3, 0x99))).clicked() {
                            radio_state.cal_step += 1;
                            if radio_state.cal_step > 3 {
                                radio_state.is_calibrating = false;
                                radio_state.cal_step = 0;
                            }
                        }

                        if ui.button(egui::RichText::new("✖ CANCEL").size(11.0_f32).color(Color32::from_rgb(0xF8, 0x71, 0x71))).clicked() {
                            radio_state.is_calibrating = false;
                            radio_state.cal_step = 0;
                        }
                    }
                });

                if radio_state.is_calibrating {
                    ui.add_space(6.0_f32);
                    let instruction = match radio_state.cal_step {
                        1 => "Step 1: Center all sticks and pots, leave throttle centered.",
                        2 => "Step 2: Move all sticks to their extreme corners repeatedly.",
                        3 => "Step 3: Move all switches and dials through their full ranges.",
                        _ => "Calibration completed. Ready to save.",
                    };
                    ui.label(
                        egui::RichText::new(instruction)
                            .size(11.0_f32)
                            .color(Color32::from_rgb(0xFB, 0xBF, 0x24)),
                    );
                }
            });
        });
}

#[allow(dead_code)]
fn render_channels_column(
    ui: &mut Ui,
    state: &FlightState,
    radio_state: &RadioViewState,
) {
    egui::Frame::none()
        .fill(Color32::from_rgb(0x0A, 0x0E, 0x17))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
        .inner_margin(12.0_f32)
        .rounding(6.0_f32)
        .show(ui, |ui| {
            ui.vertical(|ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("RC CHANNELS PWM (1000 - 2000 µs)")
                            .size(12.5_f32)
                            .strong()
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let ch5 = state.rc_channels[4];
                        let is_armed = ch5 > 1600;
                        let arm_tag = if is_armed { "ARMED" } else { "DISARM" };
                        let arm_col = if is_armed { Color32::from_rgb(0xEF, 0x44, 0x44) } else { Color32::from_rgb(0x10, 0xB9, 0x81) };
                        ui.label(
                            egui::RichText::new(format!("SW: {}", arm_tag))
                                .size(11.0_f32)
                                .strong()
                                .color(arm_col),
                        );
                    });
                });
                ui.add_space(8.0_f32);

                // ScrollArea for 16 channels
                egui::ScrollArea::vertical()
                    .auto_shrink([false; 2])
                    .show(ui, |ui| {
                        for i in 0..16 {
                            let pwm = state.rc_channels[i];
                            let name = radio_state.channel_names[i];
                            render_single_channel_bar(ui, i + 1, name, pwm);
                        }
                    });
            });
        });
}

fn render_single_channel_bar(
    ui: &mut Ui,
    ch_num: usize,
    name: &str,
    pwm: u16,
) {
    ui.horizontal(|ui| {
        // 1. Channel Index & Name (Fixed width 125px)
        ui.allocate_ui_with_layout(
            vec2(125.0_f32, 18.0_f32),
            egui::Layout::left_to_right(egui::Align::Center),
            |ui| {
                ui.label(
                    egui::RichText::new(format!("{:02}: {}", ch_num, name))
                        .size(11.0_f32)
                        .color(Color32::from_rgb(0xCB, 0xD5, 0xE1)),
                );
            },
        );

        // 2. Bar width: deduct label value width (56px) + spacing + safety margin (8px)
        let label_val_width = 56.0_f32;
        let spacing = ui.spacing().item_spacing.x;
        let bar_width = (ui.available_width() - label_val_width - spacing - 8.0_f32).max(60.0_f32);
        let bar_height = 14.0_f32;
        let (rect, _response) = ui.allocate_exact_size(vec2(bar_width, bar_height), egui::Sense::hover());
        let painter = ui.painter();

        // 2.1 Track background
        painter.rect_filled(rect, 3.0_f32, Color32::from_rgb(0x0F, 0x17, 0x2A));
        painter.rect_stroke(rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

        // 2.2 Center Mark (1500µs)
        let center_x = rect.left() + rect.width() * 0.5_f32;
        painter.line_segment(
            [Pos2::new(center_x, rect.top()), Pos2::new(center_x, rect.bottom())],
            Stroke::new(1.0_f32, Color32::from_rgb(0x47, 0x55, 0x69)),
        );

        // 2.3 Fill bar
        let norm = ((pwm as f32 - 1000.0_f32) / 1000.0_f32).clamp(0.0_f32, 1.0_f32);
        let fill_w = rect.width() * norm;

        let bar_color = if pwm < 1050 {
            Color32::from_rgb(0x47, 0x55, 0x69) // Min / Bottom
        } else if pwm > 1900 {
            Color32::from_rgb(0x38, 0xBD, 0xF8) // High
        } else if (pwm as i32 - 1500).abs() < 25 {
            Color32::from_rgb(0x10, 0xB9, 0x81) // Center Deadband (Green)
        } else {
            Color32::from_rgb(0x02, 0x84, 0xC7) // Normal active (Sky Blue)
        };

        if fill_w > 1.0_f32 {
            let fill_rect = Rect::from_min_size(rect.min, vec2(fill_w, bar_height));
            painter.rect_filled(fill_rect, 3.0_f32, bar_color);
        }

        // 3. Exact Value text container on right (never overflows or clips)
        let val_text = format!("{:4} µs", pwm);
        let val_color = if pwm > 0 {
            Color32::from_rgb(0xF8, 0xFA, 0xFC)
        } else {
            Color32::from_rgb(0x64, 0x74, 0x8B)
        };

        ui.allocate_ui_with_layout(
            vec2(label_val_width, bar_height),
            egui::Layout::right_to_left(egui::Align::Center),
            |ui| {
                ui.label(
                    egui::RichText::new(val_text)
                        .size(10.5_f32)
                        .monospace()
                        .strong()
                        .color(val_color),
                );
            },
        );
    });
    ui.add_space(2.0_f32);
}

#[inline]
fn mapped_channel_value(rc_eff: &EffectiveRcState, ch_1based: usize) -> Option<u16> {
    if !rc_eff.active || ch_1based == 0 || ch_1based > rc_eff.channels.len() {
        return None;
    }
    if rc_eff.channel_count > 0 && ch_1based > rc_eff.channel_count as usize {
        return None;
    }
    Some(rc_eff.channels[ch_1based - 1])
}

#[inline]
fn card_inactive_label(rc_eff: &EffectiveRcState, ch_1based: usize) -> &'static str {
    if ch_1based == 0 {
        "UNASSIGNED"
    } else if rc_eff.active && rc_eff.channel_count > 0 && ch_1based > rc_eff.channel_count as usize {
        "NO CH"
    } else {
        "IDLE"
    }
}

#[inline]
fn is_two_pos_active(pwm: u16) -> bool {
    pwm > 1650
}

fn stabilize_display_channels(
    raw: &[u16; 16],
    display: &mut [u16; 16],
    initialized: &mut bool,
) {
    if !*initialized {
        for i in 0..16 {
            display[i] = if (raw[i] as i32 - 1500).abs() <= 2 {
                1500
            } else {
                raw[i]
            };
        }
        *initialized = true;
        return;
    }

    for i in 0..16 {
        let r = raw[i];
        if (r as i32 - 1500).abs() <= 2 && (display[i] as i32 - 1500).abs() <= 2 {
            display[i] = 1500;
        } else if r.abs_diff(display[i]) >= 3 {
            display[i] = r;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_unassigned_channel_hysteresis_and_switch_threshold() {
        assert!(!is_two_pos_active(1000));
        assert!(!is_two_pos_active(1500));
        assert!(!is_two_pos_active(1501));
        assert!(!is_two_pos_active(1650));
        assert!(is_two_pos_active(1700));
        assert!(is_two_pos_active(2000));

        let mut disp = [1500u16; 16];
        let mut init = false;
        let mut raw = [1500u16; 16];
        raw[6] = 1501; // CH7 unassigned 1-tick SBUS jitter
        raw[7] = 1499; // CH8 unassigned 1-tick SBUS jitter
        raw[0] = 1485; // CH1 real trim
        stabilize_display_channels(&raw, &mut disp, &mut init);
        assert!(init);
        assert_eq!(disp[6], 1500);
        assert_eq!(disp[7], 1500);
        assert_eq!(disp[0], 1485);

        // Jitter between 1500 and 1501 does not flicker CH7/CH8
        raw[6] = 1500;
        raw[7] = 1502;
        raw[0] = 1486; // 1us jitter around trim does not flicker
        stabilize_display_channels(&raw, &mut disp, &mut init);
        assert_eq!(disp[6], 1500);
        assert_eq!(disp[7], 1500);
        assert_eq!(disp[0], 1485);

        // Real switch/stick motion >= 3us updates immediately
        raw[6] = 2000;
        raw[0] = 1510;
        stabilize_display_channels(&raw, &mut disp, &mut init);
        assert_eq!(disp[6], 2000);
        assert_eq!(disp[0], 1510);

        // PX4 0=Unassigned & out-of-channel-count mapping tests
        let eff = EffectiveRcState {
            active: true,
            protocol: "SBUS".to_string(),
            channel_count: 8,
            channels: disp,
        };
        assert_eq!(mapped_channel_value(&eff, 0), None);  // NONE (0) -> Unassigned
        assert_eq!(mapped_channel_value(&eff, 9), None);  // > 8CH -> Inactive/Unmapped
        assert_eq!(mapped_channel_value(&eff, 1), Some(1510));
        assert_eq!(mapped_channel_value(&eff, 7), Some(2000));
        assert_eq!(card_inactive_label(&eff, 0), "UNASSIGNED");
        assert_eq!(card_inactive_label(&eff, 9), "NO CH");

        let mut off_eff = eff.clone();
        off_eff.active = false;
        assert_eq!(card_inactive_label(&off_eff, 5), "IDLE");
    }
}
