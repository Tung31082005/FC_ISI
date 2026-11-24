use eframe::egui::{self, vec2, Color32, Pos2, Rect, Stroke, Ui};
use crate::state::FlightState;

/// State and options for the QGC Radio & Transmitter Calibration Tab
#[derive(Debug, Clone)]
pub struct RadioViewState {
    pub transmitter_mode: usize, // 1: Mode 1, 2: Mode 2 (Default), 3: Mode 3, 4: Mode 4
    pub is_calibrating: bool,
    pub cal_step: usize,
    pub channel_names: [&'static str; 16],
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
        }
    }
}

/// Renders the QGroundControl-style Radio & Transmitter view
pub fn render_radio_view(
    ui: &mut Ui,
    state: &FlightState,
    radio_state: &mut RadioViewState,
    tx_cmd: &crossbeam_channel::Sender<String>,
) {
    ui.vertical(|ui| {
        // 1. TOP HEADER BAR: Connection, Protocol, Channel Count & Transmitter Mode
        render_top_header(ui, state, radio_state);
        ui.add_space(8.0_f32);

        // 2. MAIN 2-COLUMN VIEW
        ui.columns(2, |columns| {
            // COLUMN 0: 2D GIMBAL STICK MONITORS & CALIBRATION
            render_gimbals_column(&mut columns[0], state, radio_state, tx_cmd);

            // COLUMN 1: 16 PWM CHANNELS MONITOR
            render_channels_column(&mut columns[1], state, radio_state);
        });
    });
}

fn render_top_header(
    ui: &mut Ui,
    state: &FlightState,
    radio_state: &mut RadioViewState,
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

                // Protocol badge
                let (proto_bg, proto_text) = if state.rc_active {
                    (Color32::from_rgb(0x06, 0x4E, 0x3B), format!("PROTOCOL: {}", state.rc_protocol))
                } else if state.rc_protocol == "FAILSAFE" {
                    (Color32::from_rgb(0x7F, 0x1D, 0x1D), "STATUS: FAILSAFE".to_string())
                } else {
                    (Color32::from_rgb(0x33, 0x41, 0x55), "STATUS: NO RECEIVER".to_string())
                };

                let badge_resp = ui.allocate_ui(vec2(160.0_f32, 22.0_f32), |ui| {
                    ui.painter().rect_filled(
                        Rect::from_min_size(ui.cursor().min, vec2(150.0_f32, 22.0_f32)),
                        4.0_f32,
                        proto_bg,
                    );
                    ui.add_space(6.0_f32);
                    ui.label(
                        egui::RichText::new(proto_text)
                            .size(11.0_f32)
                            .strong()
                            .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
                    );
                });
                let _ = badge_resp;

                ui.add_space(8.0_f32);
                let ch_str = if state.rc_active {
                    format!("{} CHANNELS ACTIVE", state.rc_channel_count)
                } else {
                    "0 CHANNELS".to_string()
                };
                ui.label(
                    egui::RichText::new(ch_str)
                        .size(11.0_f32)
                        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                );

                // Right side: Transmitter Mode selector
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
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
                });
            });
        });
}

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
