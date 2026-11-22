use crate::state::FlightState;
use crate::ui::compass::render_compass_rose;
use crate::ui::horizon::render_artificial_horizon;
use crossbeam_channel::Receiver;
use egui::{pos2, vec2, Color32, Context, Pos2, Rect, Stroke, Ui};

pub struct GcsApp {
    pub state: FlightState,
    pub rx: Receiver<FlightState>,
    pub active_tab: usize,
    pub show_config_drawer: bool,
}

impl GcsApp {
    pub fn new(rx: Receiver<FlightState>) -> Self {
        Self {
            state: FlightState::default(),
            rx,
            active_tab: 0,
            show_config_drawer: false,
        }
    }
}

impl eframe::App for GcsApp {
    fn update(&mut self, ctx: &Context, _frame: &mut eframe::Frame) {
        // Drain pending telemetry packets
        while let Ok(new_state) = self.rx.try_recv() {
            self.state = new_state;
        }

        // Request continuous redraw for smooth attitude animation
        ctx.request_repaint();

        // 1. TOP STATUS BAR (Height 40px)
        egui::TopBottomPanel::top("top_status_bar")
            .exact_height(40.0)
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    ui.label(egui::RichText::new("AERO-RUST GCS").strong().color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
                    ui.separator();

                    // Connection status
                    let (conn_color, conn_text) = if self.state.connected {
                        (Color32::from_rgb(0x10, 0xB9, 0x81), format!("CONNECTED: {} ({})", self.state.port_name, self.state.baud_rate))
                    } else {
                        (Color32::from_rgb(0xEF, 0x44, 0x44), "SCANNING COM PORTS...".to_string())
                    };
                    ui.colored_label(conn_color, conn_text);
                    ui.separator();

                    // Arming State
                    let (arm_bg, arm_fg, arm_text) = if self.state.is_armed {
                        (Color32::from_rgb(0x7F, 0x1D, 0x1D), Color32::from_rgb(0xEF, 0x44, 0x44), "ARMED")
                    } else {
                        (Color32::from_rgb(0x45, 0x1A, 0x03), Color32::from_rgb(0xFB, 0xBF, 0x24), "DISARMED")
                    };
                    egui::Frame::none().fill(arm_bg).stroke(Stroke::new(1.0, arm_fg)).rounding(4.0).show(ui, |ui| {
                        ui.label(egui::RichText::new(arm_text).strong().color(arm_fg));
                    });

                    // Battery / SD / IO / IMU rates
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(egui::RichText::new(format!("IMU: {}Hz | {}Hz", self.state.imu_rate_hz, self.state.baro_rate_hz)).color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
                        ui.separator();
                        ui.label(format!("IO: {}", self.state.io_coprocessor));
                        ui.separator();
                        ui.label(format!("SD: {}", self.state.sd_card_info));
                        ui.separator();
                        ui.label(format!("BAT: {:.2}V ({}%)", self.state.battery_volt, self.state.battery_soc));
                    });
                });
            });

        // 2. SLIDE-OVER CONFIG DRAWER (Right Side Panel)
        if self.show_config_drawer {
            egui::SidePanel::right("config_drawer")
                .exact_width(360.0)
                .show(ctx, |ui| {
                    ui.heading("System Configuration");
                    ui.separator();
                    ui.label("PID Tuning (FRAM FM25V02A):");
                    ui.label("• Roll Rate P / I / D");
                    ui.label("• Pitch Rate P / I / D");
                    ui.label("• Yaw Rate P / I / D");
                    ui.separator();
                    ui.label("Direct Motor Test (AUX OUT 1-6):");
                    ui.label("• Motor 1..4 slider: 900us - 2000us");
                    ui.separator();
                    if ui.button("Close Drawer").clicked() {
                        self.show_config_drawer = false;
                    }
                });
        }

        // 3. LEFT TOOLBAR (Width 44px)
        egui::SidePanel::left("left_toolbar")
            .exact_width(44.0)
            .show(ctx, |ui| {
                ui.vertical_centered(|ui| {
                    ui.add_space(8.0);
                    if ui.button(egui::RichText::new("✈").size(18.0)).clicked() {
                        self.active_tab = 0;
                    }
                    ui.add_space(8.0);
                    if ui.button(egui::RichText::new("🗺").size(18.0)).clicked() {
                        self.active_tab = 1;
                    }
                    ui.add_space(8.0);
                    if ui.button(egui::RichText::new("⚡").size(18.0)).clicked() {
                        self.active_tab = 2;
                    }
                    ui.add_space(8.0);
                    if ui.button(egui::RichText::new(">_").size(15.0)).clicked() {
                        self.active_tab = 3;
                    }
                    ui.separator();
                    if ui.button(egui::RichText::new("⚙").size(18.0)).clicked() {
                        self.show_config_drawer = !self.show_config_drawer;
                    }
                });
            });

        // 4. CENTRAL CANVAS (3D Drone + Gauges + Telemetry Strip + PIP)
        egui::CentralPanel::default().show(ctx, |ui| {
            let (response, painter) = ui.allocate_painter(ui.available_size(), egui::Sense::hover());
            let rect = response.rect;

            // Background Deep Space
            painter.rect_filled(rect, 0.0, Color32::from_rgb(0x07, 0x0A, 0x11));

            // Perspective Grid Floor
            let center_vanish = pos2(rect.center().x, rect.center().y);
            for i in -4..=4 {
                let x_floor = rect.center().x + (i as f32) * 160.0;
                painter.line_segment(
                    [center_vanish, pos2(x_floor, rect.bottom())],
                    Stroke::new(1.0, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 0x20)),
                );
            }

            // Draw 3D Quadcopter Representation at center
            let center_3d = rect.center();
            let roll = self.state.roll_deg;
            let pitch = self.state.pitch_deg;

            // Quad Arms
            let arm_len = 120.0;
            let roll_rad = roll.to_radians();
            let pitch_rad = pitch.to_radians();

            let draw_motor = |cx: f32, cy: f32, label: &str, is_front: bool| {
                let pos = center_3d + vec2(cx * roll_rad.cos() - cy * roll_rad.sin(), cy * roll_rad.cos() + cx * roll_rad.sin());
                let stroke_color = if is_front { Color32::from_rgb(0x0E, 0xA5, 0xE9) } else { Color32::from_rgb(0x64, 0x74, 0x8B) };
                painter.circle_stroke(pos, 16.0, Stroke::new(2.5, stroke_color));
                painter.circle_filled(pos, 14.0, Color32::from_rgb(0x1E, 0x29, 0x3B));
                painter.text(pos, egui::Align2::CENTER_CENTER, label, egui::FontId::monospace(10.0), Color32::WHITE);
            };

            // Carbon Arms
            painter.line_segment(
                [center_3d + vec2(-arm_len, -arm_len * 0.7), center_3d + vec2(arm_len, arm_len * 0.7)],
                Stroke::new(12.0, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            );
            painter.line_segment(
                [center_3d + vec2(-arm_len, arm_len * 0.7), center_3d + vec2(arm_len, -arm_len * 0.7)],
                Stroke::new(12.0, Color32::from_rgb(0x1E, 0x29, 0x3B)),
            );

            // 4 Motors
            draw_motor(arm_len, -arm_len * 0.7, "M1", true);
            draw_motor(-arm_len, arm_len * 0.7, "M2", false);
            draw_motor(-arm_len, -arm_len * 0.7, "M3", true);
            draw_motor(arm_len, arm_len * 0.7, "M4", false);

            // Pixhawk 2.4.8 Case at Center
            let case_rect = Rect::from_center_size(center_3d, vec2(70.0, 100.0));
            painter.rect_filled(case_rect, 6.0, Color32::from_rgb(0x18, 0x18, 0x1B));
            painter.rect_stroke(case_rect, 6.0, Stroke::new(2.0, Color32::from_rgb(0x52, 0x52, 0x5B)));
            // LED PE12 Green Heartbeat
            painter.circle_filled(center_3d + vec2(0.0, 10.0), 5.0, Color32::from_rgb(0x10, 0xB9, 0x81));
            painter.text(center_3d + vec2(0.0, 30.0), egui::Align2::CENTER_CENTER, "PIXHAWK 2.4.8", egui::FontId::proportional(8.5), Color32::from_rgb(0xA1, 0xA1, 0xAA));

            // TOP-RIGHT DUAL AEROSPACE GAUGES
            let gauge_r = 50.0;
            let horizon_center = pos2(rect.right() - 180.0, rect.top() + 70.0);
            let compass_center = pos2(rect.right() - 65.0, rect.top() + 70.0);
            render_artificial_horizon(&painter, horizon_center, gauge_r, roll, pitch);
            render_compass_rose(&painter, compass_center, gauge_r, self.state.yaw_deg);

            // BOTTOM TELEMETRY STRIP (Centered at bottom)
            let strip_rect = Rect::from_center_size(pos2(rect.center().x, rect.bottom() - 32.0), vec2(480.0, 44.0));
            painter.rect_filled(strip_rect, 8.0, Color32::from_rgba_unmultiplied(0x0B, 0x0F, 0x19, 0xF0));
            painter.rect_stroke(strip_rect, 8.0, Stroke::new(1.2, Color32::from_rgb(0x33, 0x41, 0x55)));

            let items = [
                ("SPEED", format!("{:.1} m/s", self.state.ground_speed_mps), Color32::WHITE),
                ("ALTITUDE", format!("{:+.2} m", self.state.altitude_m), Color32::from_rgb(0x38, 0xBD, 0xF8)),
                ("CLIMB RATE", format!("{:+.2} m/s", self.state.climb_rate_mps), Color32::from_rgb(0x10, 0xB9, 0x81)),
                ("ROLL/PITCH", format!("{:+.0}°/{:+.0}°", roll, pitch), Color32::from_rgb(0xFB, 0xBF, 0x24)),
            ];

            let col_w = strip_rect.width() / 4.0;
            for (idx, (label, val, col)) in items.iter().enumerate() {
                let x = strip_rect.left() + (idx as f32) * col_w + col_w / 2.0;
                painter.text(pos2(x, strip_rect.top() + 12.0), egui::Align2::CENTER_CENTER, *label, egui::FontId::proportional(9.0), Color32::from_rgb(0x94, 0xA3, 0xB8));
                painter.text(pos2(x, strip_rect.top() + 28.0), egui::Align2::CENTER_CENTER, val, egui::FontId::monospace(12.0), *col);
            }

            // BOTTOM-LEFT PIP MINI-MAP (Offset 16px from toolbar)
            let pip_rect = Rect::from_min_size(pos2(rect.left() + 16.0, rect.bottom() - 145.0), vec2(200.0, 120.0));
            painter.rect_filled(pip_rect, 6.0, Color32::from_rgb(0x0B, 0x13, 0x2B));
            painter.rect_stroke(pip_rect, 6.0, Stroke::new(1.5, Color32::from_rgb(0x0E, 0xA5, 0xE9)));
            painter.circle_filled(pip_rect.center(), 5.0, Color32::from_rgb(0x10, 0xB9, 0x81));
            painter.text(pip_rect.center() + vec2(0.0, 18.0), egui::Align2::CENTER_CENTER, "HOME / SATELLITE", egui::FontId::proportional(9.0), Color32::from_rgb(0xE2, 0xE8, 0xF0));
        });
    }
}
