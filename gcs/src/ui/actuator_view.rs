//! QGroundControl-style Actuator & Physical Pin Assignment UI for Pixhawk 2.4.8
//! Provides:
//! 1. CAD-style Airframe Geometry Visualizer (custom drawn in egui painter)
//! 2. Motor Bench Test Panel with Propeller Hazard Safety Interlock
//! 3. 14-Pin Output Assignment Matrix (MAIN 1..8 PX4IO + AUX 1..6 FMU Direct)
//! 4. Airframe selector, presets, and serial command dispatch to Pixhawk FC

use crate::actuator::{ActuatorConfig, AirframeType, EscCalState, PinFunction};
use crate::state::FlightState;
use crossbeam_channel::Sender;
use egui::{pos2, vec2, Color32, FontId, Pos2, Rect, Stroke, Ui, Vec2};
use std::f32::consts::PI;

/// Main entry point for the Actuator & Motors View (Tab 2 MOT)
pub fn render_actuator_view(
    ui: &mut Ui,
    config: &mut ActuatorConfig,
    state: &FlightState,
    tx_cmd: &Sender<String>,
) {
    ui.vertical(|ui| {
        // 1. TOP TOOLBAR: Airframe selector, Presets, Save, and Sync status
        render_top_toolbar(ui, config, state, tx_cmd);
        ui.add_space(6.0_f32);

        // 2. MAIN SPLIT CONTENT:
        // Left Column (440px): Airframe Geometry Visualizer + Motor Bench Test
        // Right Column (Flex): 14-Pin Output Matrix (MAIN 1..8 + AUX 1..6)
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.horizontal_top(|ui| {
                    let left_col_w = 440.0_f32;
                    let right_col_w = (ui.available_width() - left_col_w - 14.0_f32).max(460.0_f32);

                    // LEFT COLUMN
                    ui.allocate_ui_with_layout(
                        vec2(left_col_w, ui.available_height()),
                        egui::Layout::top_down(egui::Align::LEFT),
                        |ui| {
                            ui.set_width(left_col_w);
                            render_airframe_visualizer(ui, config);
                            ui.add_space(8.0_f32);
                            render_bench_test_panel(ui, config, state, tx_cmd);
                        },
                    );

                    ui.add_space(10.0_f32);

                    // RIGHT COLUMN
                    ui.allocate_ui_with_layout(
                        vec2(right_col_w, ui.available_height()),
                        egui::Layout::top_down(egui::Align::LEFT),
                        |ui| {
                            ui.set_width(right_col_w);
                            render_pin_matrix(ui, config, tx_cmd);
                        },
                    );
                });
            });
    });
}

// ============================================================================
// 1. TOP TOOLBAR
// ============================================================================

fn render_top_toolbar(
    ui: &mut Ui,
    config: &mut ActuatorConfig,
    state: &FlightState,
    tx_cmd: &Sender<String>,
) {
    let bar_height = 40.0_f32;
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), bar_height), egui::Sense::hover());

    // Toolbar background container
    ui.painter().rect_filled(rect, 4.0_f32, Color32::from_rgb(0x0E, 0x15, 0x24));
    ui.painter().rect_stroke(rect, 4.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

    ui.allocate_ui_at_rect(rect, |ui| {
        ui.horizontal_centered(|ui| {
            ui.add_space(8.0_f32);

            // Icon & Header
            ui.label(
                egui::RichText::new("⚡ ACTUATORS & PINS")
                    .strong()
                    .size(13.0_f32)
                    .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
            );

            ui.add_space(8.0_f32);
            ui.separator();
            ui.add_space(4.0_f32);

            // Airframe Selector
            ui.label(
                egui::RichText::new("Airframe:")
                    .size(11.0_f32)
                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
            );

            let current_airframe = config.airframe;
            egui::ComboBox::from_id_source("actuator_airframe_select")
                .selected_text(
                    egui::RichText::new(current_airframe.name())
                        .size(11.0_f32)
                        .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                )
                .width(180.0_f32)
                .show_ui(ui, |ui| {
                    if ui.selectable_label(config.airframe == AirframeType::QuadX, AirframeType::QuadX.name()).clicked() {
                        *config = ActuatorConfig::default_quad_x();
                        config.set_status("Loaded Quadcopter X Profile");
                    }
                    if ui.selectable_label(config.airframe == AirframeType::QuadPlus, AirframeType::QuadPlus.name()).clicked() {
                        config.airframe = AirframeType::QuadPlus;
                        config.main_pins[0].function = PinFunction::Motor1; // Right CW
                        config.main_pins[1].function = PinFunction::Motor2; // Left CW
                        config.main_pins[2].function = PinFunction::Motor3; // Front CCW
                        config.main_pins[3].function = PinFunction::Motor4; // Rear CCW
                        config.has_unsaved_changes = true;
                        config.set_status("Loaded Quadcopter + (Cross) Profile");
                    }
                    if ui.selectable_label(config.airframe == AirframeType::HexaX, AirframeType::HexaX.name()).clicked() {
                        config.default_hexa_x();
                    }
                    if ui.selectable_label(config.airframe == AirframeType::OctoX, AirframeType::OctoX.name()).clicked() {
                        config.airframe = AirframeType::OctoX;
                        for i in 0..8 {
                            config.main_pins[i].function = match i {
                                0 => PinFunction::Motor1,
                                1 => PinFunction::Motor2,
                                2 => PinFunction::Motor3,
                                3 => PinFunction::Motor4,
                                4 => PinFunction::Motor5,
                                5 => PinFunction::Motor6,
                                6 => PinFunction::Motor7,
                                _ => PinFunction::Motor8,
                            };
                        }
                        config.has_unsaved_changes = true;
                        config.set_status("Loaded Octocopter X Profile (M1..M8 on MAIN 1..8)");
                    }
                    if ui.selectable_label(config.airframe == AirframeType::FixedWing, AirframeType::FixedWing.name()).clicked() {
                        config.default_fixed_wing();
                    }
                });

            ui.add_space(4.0_f32);

            // Load Defaults Button
            if ui.button(egui::RichText::new("⟲ Load Defaults").size(11.0_f32)).on_hover_text("Reset pin assignments to airframe defaults").clicked() {
                match config.airframe {
                    AirframeType::QuadX => *config = ActuatorConfig::default_quad_x(),
                    AirframeType::QuadPlus => {
                        config.main_pins[0].function = PinFunction::Motor1;
                        config.main_pins[1].function = PinFunction::Motor2;
                        config.main_pins[2].function = PinFunction::Motor3;
                        config.main_pins[3].function = PinFunction::Motor4;
                        config.has_unsaved_changes = true;
                        config.set_status("Reset to Quadcopter + Defaults");
                    }
                    AirframeType::HexaX => config.default_hexa_x(),
                    AirframeType::OctoX => {
                        for i in 0..8 {
                            config.main_pins[i].function = match i {
                                0 => PinFunction::Motor1,
                                1 => PinFunction::Motor2,
                                2 => PinFunction::Motor3,
                                3 => PinFunction::Motor4,
                                4 => PinFunction::Motor5,
                                5 => PinFunction::Motor6,
                                6 => PinFunction::Motor7,
                                _ => PinFunction::Motor8,
                            };
                        }
                        config.has_unsaved_changes = true;
                        config.set_status("Reset to Octocopter X Defaults");
                    }
                    AirframeType::FixedWing => config.default_fixed_wing(),
                }
            }

            ui.add_space(8.0_f32);
            ui.separator();
            ui.add_space(8.0_f32);

            // Sync Status Badge
            if config.has_unsaved_changes {
                let (badge_rect, _) = ui.allocate_exact_size(vec2(130.0_f32, 22.0_f32), egui::Sense::hover());
                ui.painter().rect_filled(badge_rect, 3.0_f32, Color32::from_rgb(0x3B, 0x22, 0x05));
                ui.painter().rect_stroke(badge_rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B)));
                ui.painter().text(
                    badge_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "● UNSAVED CHANGES",
                    FontId::monospace(9.5_f32),
                    Color32::from_rgb(0xFC, 0xD3, 0x4D),
                );
            } else {
                let (badge_rect, _) = ui.allocate_exact_size(vec2(120.0_f32, 22.0_f32), egui::Sense::hover());
                ui.painter().rect_filled(badge_rect, 3.0_f32, Color32::from_rgb(0x06, 0x2E, 0x1A));
                ui.painter().rect_stroke(badge_rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x10, 0xB9, 0x81)));
                ui.painter().text(
                    badge_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    "✔ SYNCED (FC FRAM)",
                    FontId::monospace(9.5_f32),
                    Color32::from_rgb(0x34, 0xD3, 0x99),
                );
            }

            ui.add_space(6.0_f32);

            // Save to FC (FRAM) Button
            let save_btn = ui.add(
                egui::Button::new(
                    egui::RichText::new("💾 Save to FC (FRAM)")
                        .size(11.0_f32)
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(Color32::from_rgb(0x02, 0x84, 0xC7)),
            ).on_hover_text("Commit actuator mapping and calibration parameters to Pixhawk FM25V02A FRAM");

            if save_btn.clicked() {
                config.set_status("Writing Actuator configuration to Pixhawk FRAM...");
                let _ = tx_cmd.send(format!("act_frame {}\r\n", config.airframe.to_u8()));
                for (i, pin) in config.main_pins.iter().enumerate() {
                    let _ = tx_cmd.send(format!(
                        "act_pin M {} {} {} {} {} {}\r\n",
                        i,
                        pin.function.to_u8(),
                        pin.min_us,
                        pin.max_us,
                        pin.disarmed_us,
                        if pin.reversed { 1 } else { 0 }
                    ));
                }
                for (i, pin) in config.aux_pins.iter().enumerate() {
                    let _ = tx_cmd.send(format!(
                        "act_pin A {} {} {} {} {} {}\r\n",
                        i,
                        pin.function.to_u8(),
                        pin.min_us,
                        pin.max_us,
                        pin.disarmed_us,
                        if pin.reversed { 1 } else { 0 }
                    ));
                }
                let _ = tx_cmd.send("act_save\r\n".to_string());
                let _ = tx_cmd.send("param_save\r\n".to_string());
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add_space(8.0_f32);

                // Arm & Safety Status indicators from live telemetry
                let arm_color = if state.is_armed {
                    Color32::from_rgb(0xEF, 0x44, 0x44)
                } else {
                    Color32::from_rgb(0x10, 0xB9, 0x81)
                };
                let arm_text = if state.is_armed { "ARMED" } else { "DISARMED" };
                ui.label(
                    egui::RichText::new(format!("FC: {}", arm_text))
                        .size(11.0_f32)
                        .strong()
                        .color(arm_color),
                );

                ui.add_space(6.0_f32);
                ui.separator();
                ui.add_space(6.0_f32);

                // Status Message display
                ui.label(
                    egui::RichText::new(&config.status_message)
                        .size(10.5_f32)
                        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                );
            });
        });
    });
}

// ============================================================================
// 2. CAD-STYLE AIRFRAME GEOMETRY VISUALIZER
// ============================================================================

struct MotorGeometry {
    number: u8,
    pos_offset: Vec2,
    is_cw: bool,
    _desc: &'static str,
}

fn get_airframe_motors(airframe: AirframeType, arm_radius: f32) -> Vec<MotorGeometry> {
    match airframe {
        AirframeType::QuadX => {
            let diag = arm_radius * 0.7071_f32;
            vec![
                MotorGeometry { number: 1, pos_offset: vec2(diag, -diag), is_cw: false, _desc: "Front-Right (CCW)" },
                MotorGeometry { number: 2, pos_offset: vec2(-diag, diag), is_cw: false, _desc: "Rear-Left (CCW)" },
                MotorGeometry { number: 3, pos_offset: vec2(-diag, -diag), is_cw: true, _desc: "Front-Left (CW)" },
                MotorGeometry { number: 4, pos_offset: vec2(diag, diag), is_cw: true, _desc: "Rear-Right (CW)" },
            ]
        }
        AirframeType::QuadPlus => {
            vec![
                MotorGeometry { number: 1, pos_offset: vec2(arm_radius, 0.0_f32), is_cw: true, _desc: "Right (CW)" },
                MotorGeometry { number: 2, pos_offset: vec2(-arm_radius, 0.0_f32), is_cw: true, _desc: "Left (CW)" },
                MotorGeometry { number: 3, pos_offset: vec2(0.0_f32, -arm_radius), is_cw: false, _desc: "Front (CCW)" },
                MotorGeometry { number: 4, pos_offset: vec2(0.0_f32, arm_radius), is_cw: false, _desc: "Rear (CCW)" },
            ]
        }
        AirframeType::HexaX => {
            let r = arm_radius;
            let sin30 = 0.5_f32 * r;
            let cos30 = 0.866_f32 * r;
            vec![
                MotorGeometry { number: 1, pos_offset: vec2(sin30, -cos30), is_cw: true, _desc: "Front-Right (CW)" },
                MotorGeometry { number: 2, pos_offset: vec2(-sin30, cos30), is_cw: true, _desc: "Rear-Left (CW)" },
                MotorGeometry { number: 3, pos_offset: vec2(-sin30, -cos30), is_cw: false, _desc: "Front-Left (CCW)" },
                MotorGeometry { number: 4, pos_offset: vec2(sin30, cos30), is_cw: false, _desc: "Rear-Right (CCW)" },
                MotorGeometry { number: 5, pos_offset: vec2(r, 0.0_f32), is_cw: false, _desc: "Mid-Right (CCW)" },
                MotorGeometry { number: 6, pos_offset: vec2(-r, 0.0_f32), is_cw: true, _desc: "Mid-Left (CW)" },
            ]
        }
        AirframeType::OctoX => {
            let mut list = Vec::new();
            for i in 0..8 {
                let angle = (i as f32 * 45.0_f32 - 67.5_f32).to_radians();
                let is_cw = i % 2 == 0;
                list.push(MotorGeometry {
                    number: (i + 1) as u8,
                    pos_offset: vec2(angle.cos() * arm_radius, angle.sin() * arm_radius),
                    is_cw,
                    _desc: if is_cw { "CW" } else { "CCW" },
                });
            }
            list
        }
        AirframeType::FixedWing => {
            vec![
                MotorGeometry { number: 1, pos_offset: vec2(0.0_f32, -arm_radius * 0.9_f32), is_cw: true, _desc: "Tractor Engine (CW)" },
            ]
        }
    }
}

fn render_airframe_visualizer(ui: &mut Ui, config: &mut ActuatorConfig) {
    let card_width = 440.0_f32;
    let card_height = 320.0_f32;
    let (response, painter) = ui.allocate_painter(vec2(card_width, card_height), egui::Sense::click());
    let rect = response.rect;

    // Card background & tactical CAD border
    painter.rect_filled(rect, 6.0_f32, Color32::from_rgb(0x09, 0x0D, 0x16));
    painter.rect_stroke(rect, 6.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

    let center = rect.center();
    let arm_radius = 95.0_f32;

    // 1. Subtle CAD grid lines
    let grid_color = Color32::from_rgb(0x13, 0x1C, 0x2E);
    let mut x = rect.left() + 20.0_f32;
    while x < rect.right() {
        painter.line_segment([pos2(x, rect.top()), pos2(x, rect.bottom())], Stroke::new(0.5_f32, grid_color));
        x += 24.0_f32;
    }
    let mut y = rect.top() + 20.0_f32;
    while y < rect.bottom() {
        painter.line_segment([pos2(rect.left(), y), pos2(rect.right(), y)], Stroke::new(0.5_f32, grid_color));
        y += 24.0_f32;
    }

    // Concentric range rings
    painter.circle_stroke(center, 40.0_f32, Stroke::new(0.8_f32, Color32::from_rgb(0x1A, 0x26, 0x3D)));
    painter.circle_stroke(center, arm_radius, Stroke::new(0.8_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

    // Card Header Overlay
    painter.text(
        pos2(rect.left() + 10.0_f32, rect.top() + 10.0_f32),
        egui::Align2::LEFT_TOP,
        format!("CAD VISUALIZER — {}", config.airframe.short_code()),
        FontId::monospace(10.0_f32),
        Color32::from_rgb(0x38, 0xBD, 0xF8),
    );

    painter.text(
        pos2(rect.right() - 10.0_f32, rect.top() + 10.0_f32),
        egui::Align2::RIGHT_TOP,
        "CLICK POD TO SELECT PIN",
        FontId::monospace(8.5_f32),
        Color32::from_rgb(0x64, 0x74, 0x8B),
    );

    // 2. Center Hub & Forward Chevron
    let hub_size = 22.0_f32;
    let hub_rect = Rect::from_center_size(center, vec2(hub_size * 2.0_f32, hub_size * 2.0_f32));
    painter.rect_filled(hub_rect, 6.0_f32, Color32::from_rgb(0x0F, 0x17, 0x2A));
    painter.rect_stroke(hub_rect, 6.0_f32, Stroke::new(1.5_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));

    // Forward Chevron (Nose Indicator)
    let chevron_tip = center + vec2(0.0_f32, -hub_size - 12.0_f32);
    let chevron_left = center + vec2(-9.0_f32, -hub_size - 4.0_f32);
    let chevron_right = center + vec2(9.0_f32, -hub_size - 4.0_f32);
    painter.line_segment([chevron_left, chevron_tip], Stroke::new(2.2_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));
    painter.line_segment([chevron_tip, chevron_right], Stroke::new(2.2_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));

    painter.text(
        chevron_tip + vec2(0.0_f32, -5.0_f32),
        egui::Align2::CENTER_BOTTOM,
        "FWD ▲",
        FontId::monospace(8.5_f32),
        Color32::from_rgb(0x38, 0xBD, 0xF8),
    );

    painter.text(
        center,
        egui::Align2::CENTER_CENTER,
        "FMUv3",
        FontId::monospace(9.0_f32),
        Color32::from_rgb(0x94, 0xA3, 0xB8),
    );

    // If Fixed-Wing, draw aerodynamic airframe silhouette
    if config.airframe == AirframeType::FixedWing {
        let wing_y = center.y - 15.0_f32;
        let wing_span = arm_radius * 1.6_f32;
        painter.line_segment([pos2(center.x - wing_span, wing_y), pos2(center.x + wing_span, wing_y)], Stroke::new(6.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));
        painter.line_segment([pos2(center.x - wing_span, wing_y), pos2(center.x + wing_span, wing_y)], Stroke::new(2.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));

        // Fuselage
        painter.line_segment([pos2(center.x, center.y - arm_radius), pos2(center.x, center.y + arm_radius * 0.8_f32)], Stroke::new(8.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));
        painter.line_segment([pos2(center.x, center.y - arm_radius), pos2(center.x, center.y + arm_radius * 0.8_f32)], Stroke::new(3.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));

        // Tail
        let tail_y = center.y + arm_radius * 0.7_f32;
        painter.line_segment([pos2(center.x - 40.0_f32, tail_y), pos2(center.x + 40.0_f32, tail_y)], Stroke::new(4.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
    }

    // 3. Motor Arms and Pods
    let motors = get_airframe_motors(config.airframe, arm_radius);
    let mouse_pos = response.interact_pointer_pos();
    let was_clicked = response.clicked();

    for m in &motors {
        let pod_pos = center + m.pos_offset;

        // Find assigned physical pin for this motor
        let assigned_pin_info = find_motor_assignment(config, m.number);
        let is_selected = if let Some((pin_idx, _, _)) = assigned_pin_info {
            config.selected_pin == Some(pin_idx)
        } else {
            false
        };

        // Draw structural drone arm
        let arm_stroke_color = if is_selected {
            Color32::from_rgb(0x02, 0x84, 0xC7)
        } else {
            Color32::from_rgb(0x1E, 0x29, 0x3B)
        };
        painter.line_segment([center, pod_pos], Stroke::new(6.0_f32, arm_stroke_color));
        painter.line_segment([center, pod_pos], Stroke::new(2.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));

        // Pod radius & click detection
        let pod_radius = 21.0_f32;
        let is_hovered = mouse_pos.map_or(false, |mp| mp.distance(pod_pos) <= pod_radius + 6.0_f32);

        if was_clicked && is_hovered {
            if let Some((pin_idx, name, _)) = assigned_pin_info {
                config.selected_pin = Some(pin_idx);
                config.set_status(&format!("Selected Motor {} (mapped to {})", m.number, name));
            }
        }

        // Outer selection highlight glow
        if is_selected {
            painter.circle_stroke(pod_pos, pod_radius + 7.0_f32, Stroke::new(2.0_f32, Color32::from_rgb(0x38, 0xBD, 0xF8)));
            painter.circle_stroke(pod_pos, pod_radius + 4.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0xF8, 0xFA, 0xFC)));
        } else if is_hovered {
            painter.circle_stroke(pod_pos, pod_radius + 4.0_f32, Stroke::new(1.2_f32, Color32::from_rgb(0x94, 0xA3, 0xB8)));
        }

        let rot_color = if m.is_cw {
            Color32::from_rgb(0x38, 0xBD, 0xF8) // CW Cyan
        } else {
            Color32::from_rgb(0xF5, 0x9E, 0x0B) // CCW Amber
        };
        let live_pwm_val = assigned_pin_info.map(|(_, _, pwm)| pwm).unwrap_or(900);
        let spin_ratio = ((live_pwm_val as f32 - 1000.0) / 1000.0).clamp(0.0, 1.0);

        // Spinning Propeller Blades & Thrust Halo when motor is active
        if spin_ratio > 0.02 {
            ui.ctx().request_repaint();
            let now_t = ui.input(|i| i.time);
            let dir = if m.is_cw { 1.0_f64 } else { -1.0_f64 };
            let angle = (now_t * (5.0 + (spin_ratio as f64) * 42.0) * dir + (m.number as f64) * 1.1) as f32;
            let prop_r = pod_radius + 14.0_f32 + spin_ratio * 6.0_f32;

            // Thrust halo ring
            let halo_alpha = (25.0 + spin_ratio * 85.0) as u8;
            painter.circle_filled(
                pod_pos,
                prop_r + 3.0_f32,
                Color32::from_rgba_unmultiplied(rot_color.r(), rot_color.g(), rot_color.b(), halo_alpha / 3),
            );
            painter.circle_stroke(
                pod_pos,
                prop_r,
                Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(rot_color.r(), rot_color.g(), rot_color.b(), halo_alpha)),
            );

            // 2-blade spinning propeller
            let blade_dx = angle.cos() * prop_r;
            let blade_dy = angle.sin() * prop_r;
            painter.line_segment(
                [pos2(pod_pos.x - blade_dx, pod_pos.y - blade_dy), pos2(pod_pos.x + blade_dx, pod_pos.y + blade_dy)],
                Stroke::new(3.2_f32, Color32::from_rgba_unmultiplied(226, 232, 240, 180)),
            );
        }

        // Curved Rotation Arrows around motor pod
        draw_rotation_arrows(&painter, pod_pos, pod_radius + 3.0_f32, m.is_cw, rot_color);

        // Motor Pod Body Circle
        let pod_fill = if is_selected {
            Color32::from_rgb(0x13, 0x2A, 0x48)
        } else {
            Color32::from_rgb(0x0F, 0x17, 0x2A)
        };
        painter.circle_filled(pod_pos, pod_radius, pod_fill);
        painter.circle_stroke(pod_pos, pod_radius, Stroke::new(1.6_f32, rot_color));

        // Motor Number Label (M1, M2, etc.)
        painter.text(
            pod_pos + vec2(0.0_f32, -3.0_f32),
            egui::Align2::CENTER_CENTER,
            format!("M{}", m.number),
            FontId::monospace(11.0_f32),
            Color32::from_rgb(0xF8, 0xFA, 0xFC),
        );

        // Micro rotation direction badge (CW / CCW)
        painter.text(
            pod_pos + vec2(0.0_f32, 7.0_f32),
            egui::Align2::CENTER_CENTER,
            if m.is_cw { "CW" } else { "CCW" },
            FontId::monospace(7.5_f32),
            rot_color,
        );

        // Assigned Pin Badge ([MAIN 1], [AUX 1], etc.)
        let badge_y = pod_pos.y + (if pod_pos.y >= center.y { pod_radius + 14.0_f32 } else { -pod_radius - 14.0_f32 });
        let badge_pos = pos2(pod_pos.x, badge_y);

        let (badge_text, badge_color, live_pwm) = if let Some((_, name, pwm)) = assigned_pin_info {
            (name, Color32::from_rgb(0x38, 0xBD, 0xF8), pwm)
        } else {
            ("UNSET", Color32::from_rgb(0x64, 0x74, 0x8B), 900)
        };

        let badge_rect = Rect::from_center_size(badge_pos, vec2(50.0_f32, 15.0_f32));
        painter.rect_filled(badge_rect, 3.0_f32, Color32::from_rgb(0x0F, 0x17, 0x2A));
        painter.rect_stroke(
            badge_rect,
            3.0_f32,
            Stroke::new(1.0_f32, if is_selected { Color32::from_rgb(0x38, 0xBD, 0xF8) } else { Color32::from_rgb(0x1E, 0x29, 0x3B) }),
        );
        painter.text(
            badge_pos,
            egui::Align2::CENTER_CENTER,
            badge_text,
            FontId::monospace(8.0_f32),
            badge_color,
        );

        // Live PWM Mini Bar directly under/over the badge
        let pwm_bar_y = badge_pos.y + (if pod_pos.y >= center.y { 10.0_f32 } else { -10.0_f32 });
        let pwm_bar_rect = Rect::from_center_size(pos2(badge_pos.x, pwm_bar_y), vec2(42.0_f32, 4.0_f32));
        painter.rect_filled(pwm_bar_rect, 2.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B));

        let pwm_ratio = ((live_pwm as f32 - 1000.0_f32) / 1000.0_f32).clamp(0.0_f32, 1.0_f32);
        if pwm_ratio > 0.01_f32 {
            let active_width = pwm_bar_rect.width() * pwm_ratio;
            let fill_rect = Rect::from_min_size(pwm_bar_rect.min, vec2(active_width, pwm_bar_rect.height()));
            painter.rect_filled(fill_rect, 2.0_f32, Color32::from_rgb(0x38, 0xBD, 0xF8));
        }
    }
}

/// Helper to draw curved rotation arrows around a motor pod
fn draw_rotation_arrows(painter: &egui::Painter, center: Pos2, radius: f32, is_cw: bool, color: Color32) {
    let stroke = Stroke::new(1.2_f32, color);
    let segments = 8;

    let arcs = if is_cw {
        vec![(-0.8_f32 * PI, -0.3_f32 * PI), (0.2_f32 * PI, 0.7_f32 * PI)]
    } else {
        vec![(-0.3_f32 * PI, -0.8_f32 * PI), (0.7_f32 * PI, 0.2_f32 * PI)]
    };

    for (start_ang, end_ang) in arcs {
        let mut prev_pt = center + vec2(start_ang.cos() * radius, start_ang.sin() * radius);
        for i in 1..=segments {
            let frac = i as f32 / segments as f32;
            let ang = start_ang + (end_ang - start_ang) * frac;
            let next_pt = center + vec2(ang.cos() * radius, ang.sin() * radius);
            painter.line_segment([prev_pt, next_pt], stroke);
            prev_pt = next_pt;
        }

        // Draw Arrowhead at end_ang
        let tip = prev_pt;
        let tangent = if is_cw {
            vec2(-end_ang.sin(), end_ang.cos())
        } else {
            vec2(end_ang.sin(), -end_ang.cos())
        };
        let normal = vec2(-tangent.y, tangent.x);

        let barb1 = tip - tangent * 3.5_f32 + normal * 2.2_f32;
        let barb2 = tip - tangent * 3.5_f32 - normal * 2.2_f32;
        painter.line_segment([barb1, tip], stroke);
        painter.line_segment([barb2, tip], stroke);
    }
}

/// Find index, name, and current PWM of the pin assigned to a specific motor number (1..8)
fn find_motor_assignment(config: &ActuatorConfig, motor_idx: u8) -> Option<(usize, &'static str, u16)> {
    for (i, p) in config.main_pins.iter().enumerate() {
        if p.function.motor_number() == Some(motor_idx) {
            return Some((i, p.name, p.current_pwm));
        }
    }
    for (i, p) in config.aux_pins.iter().enumerate() {
        if p.function.motor_number() == Some(motor_idx) {
            return Some((8 + i, p.name, p.current_pwm));
        }
    }
    None
}

// ============================================================================
// 3. MOTOR BENCH TEST PANEL (QGC Motor Test Mode)
// ============================================================================

fn render_bench_test_panel(
    ui: &mut Ui,
    config: &mut ActuatorConfig,
    state: &FlightState,
    tx_cmd: &Sender<String>,
) {
    let card_width = 440.0_f32;
    ui.allocate_ui_with_layout(
        vec2(card_width, 0.0_f32),
        egui::Layout::top_down(egui::Align::LEFT),
        |ui| {
            ui.set_width(card_width);
            // Container frame
            egui::Frame::none()
                .fill(Color32::from_rgb(0x0B, 0x10, 0x1D))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                .rounding(6.0_f32)
                .inner_margin(egui::Margin::same(10.0_f32))
                .show(ui, |ui| {
                    // Header Sub-Tab Navigation: [⚙ MOTOR BENCH TEST] vs [⚡ ESC CALIBRATION]
                    ui.horizontal(|ui| {
                        let is_bench = !config.esc_cal_mode_active;
                        let bench_btn = ui.selectable_label(
                            is_bench,
                            egui::RichText::new("⚙ MOTOR BENCH TEST")
                                .strong()
                                .size(11.0_f32)
                                .color(if is_bench { Color32::from_rgb(0x38, 0xBD, 0xF8) } else { Color32::from_rgb(0x94, 0xA3, 0xB8) }),
                        );
                        if bench_btn.clicked() {
                            config.esc_cal_mode_active = false;
                        }

                        let esc_btn = ui.selectable_label(
                            config.esc_cal_mode_active,
                            egui::RichText::new("⚡ ESC CALIBRATION")
                                .strong()
                                .size(11.0_f32)
                                .color(if config.esc_cal_mode_active { Color32::from_rgb(0xF5, 0x9E, 0x0B) } else { Color32::from_rgb(0x94, 0xA3, 0xB8) }),
                        );
                        if esc_btn.clicked() {
                            config.esc_cal_mode_active = true;
                        }

                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            let is_unlocked = if config.esc_cal_mode_active {
                                config.esc_cal_unlocked
                            } else {
                                config.safety_unlocked
                            };
                            if is_unlocked {
                                ui.label(
                                    egui::RichText::new("🔓 UNLOCKED")
                                        .size(9.5_f32)
                                        .strong()
                                        .color(Color32::from_rgb(0x10, 0xB9, 0x81)),
                                );
                            } else {
                                ui.label(
                                    egui::RichText::new("🔒 LOCKED")
                                        .size(9.5_f32)
                                        .strong()
                                        .color(Color32::from_rgb(0xF5, 0x9E, 0x0B)),
                                );
                            }
                        });
                    });

                    ui.add_space(6.0_f32);

                    if config.esc_cal_mode_active {
                        render_esc_cal_panel(ui, config, state, tx_cmd);
                    } else {
                        render_motor_sliders_panel(ui, config, tx_cmd);
                    }
                });
        },
    );
}

fn render_motor_sliders_panel(
    ui: &mut Ui,
    config: &mut ActuatorConfig,
    tx_cmd: &Sender<String>,
) {
    // 1. Safety Disclaimer Warning Box
                    let warning_bg = if config.safety_unlocked {
                        Color32::from_rgb(0x1F, 0x1A, 0x0A)
                    } else {
                        Color32::from_rgb(0x1F, 0x11, 0x13)
                    };
                    let warning_border = if config.safety_unlocked {
                        Color32::from_rgb(0xF5, 0x9E, 0x0B)
                    } else {
                        Color32::from_rgb(0xEF, 0x44, 0x44)
                    };

                    egui::Frame::none()
                        .fill(warning_bg)
                        .stroke(Stroke::new(1.0_f32, warning_border))
                        .rounding(4.0_f32)
                        .inner_margin(egui::Margin::symmetric(8.0_f32, 6.0_f32))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("⚠ HAZARD:")
                                        .strong()
                                        .size(10.0_f32)
                                        .color(Color32::from_rgb(0xF8, 0x71, 0x71)),
                                );
                                ui.label(
                                    egui::RichText::new("Remove all propellers before testing! Test throttle is clamped to 30%.")
                                        .size(9.5_f32)
                                        .color(Color32::from_rgb(0xFC, 0xA5, 0xA5)),
                                );
                            });

                            ui.add_space(4.0_f32);

                            let is_unlocked = config.safety_unlocked;
                            let unlock_check = ui.checkbox(
                                &mut config.safety_unlocked,
                                egui::RichText::new("I have removed all propellers. Unlock test sliders.")
                                    .size(10.5_f32)
                                    .strong()
                                    .color(if is_unlocked {
                                        Color32::from_rgb(0x34, 0xD3, 0x99)
                                    } else {
                                        Color32::from_rgb(0xFC, 0xD3, 0x4D)
                                    }),
                            );

                            if unlock_check.changed() && !config.safety_unlocked {
                                // Relocked: immediately cut all throttles
                                cut_all_motors(config, tx_cmd);
                            }
                        });

                    ui.add_space(8.0_f32);

                    // 2. Master Slider (ALL MOTORS)
                    ui.add_enabled_ui(config.safety_unlocked, |ui| {
                        ui.horizontal(|ui| {
                            ui.label(
                                egui::RichText::new("MASTER (ALL MOTORS):")
                                    .size(10.5_f32)
                                    .strong()
                                    .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                            );

                            let pct = config.all_motors_throttle * 100.0_f32;
                            let pwm = (1000.0_f32 + config.all_motors_throttle * 1000.0_f32) as u16;
                            ui.label(
                                egui::RichText::new(format!("{:.1}% ({}µs)", pct, pwm))
                                    .size(10.5_f32)
                                    .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                            );
                        });

                        let master_slider = ui.add(
                            egui::Slider::new(&mut config.all_motors_throttle, 0.0_f32..=0.30_f32)
                                .show_value(false)
                                .text(""),
                        );

                        if master_slider.changed() {
                            let val = config.all_motors_throttle;
                            let count = config.airframe.motor_count();
                            for i in 0..count.min(8) {
                                config.motor_throttles[i] = val;
                                update_motor_local_pwm(config, (i + 1) as u8, val);
                            }
                        }

                        if should_dispatch_slider(&master_slider, &mut config.last_dispatch_time, 80) {
                            let val = config.all_motors_throttle;
                            let count = config.airframe.motor_count();
                            for i in 0..count.min(8) {
                                update_motor_hardware_pwm(config, (i + 1) as u8, val, tx_cmd);
                            }
                        }

                        ui.add_space(6.0_f32);

                        // 3. Individual Motor Sliders (M1..M4 or M1..M6)
                        let motor_count = config.airframe.motor_count();
                        ui.label(
                            egui::RichText::new("INDIVIDUAL MOTOR THROTTLES:")
                                .size(9.5_f32)
                                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                        );

                        egui::Grid::new("individual_motor_sliders_grid")
                            .num_columns(2)
                            .spacing([12.0_f32, 6.0_f32])
                            .show(ui, |ui| {
                                for i in 0..motor_count {
                                    let motor_num = (i + 1) as u8;
                                    let pin_label = config.find_motor_pin(motor_num).map_or("UNSET", |(n, _)| n);

                                    ui.horizontal(|ui| {
                                        ui.label(
                                            egui::RichText::new(format!("M{} [{}]", motor_num, pin_label))
                                                .size(10.0_f32)
                                                .strong()
                                                .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
                                        );
                                        let m_pct = config.motor_throttles[i] * 100.0_f32;
                                        ui.label(
                                            egui::RichText::new(format!("{:.0}%", m_pct))
                                                .size(9.5_f32)
                                                .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                                        );
                                    });

                                    let slider = ui.add(
                                        egui::Slider::new(&mut config.motor_throttles[i], 0.0_f32..=0.30_f32)
                                            .show_value(false),
                                    );

                                    if slider.changed() {
                                        update_motor_local_pwm(config, motor_num, config.motor_throttles[i]);
                                    }

                                    if should_dispatch_slider(&slider, &mut config.last_motor_dispatch[i], 80) {
                                        update_motor_hardware_pwm(config, motor_num, config.motor_throttles[i], tx_cmd);
                                    }

                                    ui.end_row();
                                }
                            });

                        ui.add_space(8.0_f32);

                        // 4. Quick Test Buttons
                        ui.horizontal(|ui| {
                            if ui.button(egui::RichText::new("⚡ Spin 1100µs (10%)").size(10.0_f32)).clicked() {
                                config.all_motors_throttle = 0.10_f32;
                                for i in 0..motor_count.min(8) {
                                    config.motor_throttles[i] = 0.10_f32;
                                    pulse_motor_hardware_test(config, (i + 1) as u8, 0.10_f32, tx_cmd);
                                }
                                config.set_status("Triggered 1100µs bench spin pulse (3s test)");
                            }

                            if ui.button(egui::RichText::new("⚡ Spin 1150µs (15%)").size(10.0_f32)).clicked() {
                                config.all_motors_throttle = 0.15_f32;
                                for i in 0..motor_count.min(8) {
                                    config.motor_throttles[i] = 0.15_f32;
                                    pulse_motor_hardware_test(config, (i + 1) as u8, 0.15_f32, tx_cmd);
                                }
                                config.set_status("Triggered 1150µs bench spin pulse (3s test)");
                            }

                            if ui.button(egui::RichText::new("⏹ Idle 1000µs").size(10.0_f32)).clicked() {
                                config.all_motors_throttle = 0.0_f32;
                                for i in 0..motor_count.min(8) {
                                    config.motor_throttles[i] = 0.0_f32;
                                    update_motor_hardware_pwm(config, (i + 1) as u8, 0.0_f32, tx_cmd);
                                }
                                config.set_status("All motors set to 1000µs Idle");
                            }
                        });
                    });

                    ui.add_space(8.0_f32);
                    ui.separator();
                    ui.add_space(6.0_f32);

                    // 5. Emergency Stop Button (Always enabled!)
                    let estop_btn = ui.add(
                        egui::Button::new(
                            egui::RichText::new("🚨 EMERGENCY STOP (All to 900µs / Disarm)")
                                .size(11.0_f32)
                                .strong()
                                .color(Color32::WHITE),
                        )
                        .fill(Color32::from_rgb(0xDC, 0x26, 0x26))
                        .min_size(vec2(ui.available_width(), 28.0_f32)),
                    );

                    if estop_btn.clicked() {
                        cut_all_motors(config, tx_cmd);
                        config.safety_unlocked = false;
                        config.set_status("🚨 EMERGENCY STOP EXECUTED: All motors cut to 900µs");
                    }

                    ui.add_space(6.0_f32);

                    // 6. Hardware Safety Override Buttons
                    ui.horizontal(|ui| {
                        ui.label(
                            egui::RichText::new("PX4IO Safety Switch:")
                                .size(9.5_f32)
                                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                        );

                        if ui.button(egui::RichText::new("Force Safety OFF").size(10.0_f32).color(Color32::from_rgb(0xFC, 0xD3, 0x4D))).clicked() {
                            let _ = tx_cmd.send("safety_off\r\n".to_string());
                            config.set_status("Dispatched 'safety_off' to PX4IO coprocessor");
                        }

                        if ui.button(egui::RichText::new("Lock Safety ON").size(10.0_f32).color(Color32::from_rgb(0x34, 0xD3, 0x99))).clicked() {
                            let _ = tx_cmd.send("safety_on\r\n".to_string());
                            config.set_status("Dispatched 'safety_on' to PX4IO coprocessor");
                        }
                    });
}

fn render_esc_cal_panel(
    ui: &mut Ui,
    config: &mut ActuatorConfig,
    state: &FlightState,
    tx_cmd: &Sender<String>,
) {
    // 1. Hazard Disclaimer Box
    let warning_bg = if config.esc_cal_unlocked {
        Color32::from_rgb(0x1F, 0x1A, 0x0A)
    } else {
        Color32::from_rgb(0x1F, 0x11, 0x13)
    };
    let warning_border = if config.esc_cal_unlocked {
        Color32::from_rgb(0xF5, 0x9E, 0x0B)
    } else {
        Color32::from_rgb(0xEF, 0x44, 0x44)
    };

    egui::Frame::none()
        .fill(warning_bg)
        .stroke(Stroke::new(1.0_f32, warning_border))
        .rounding(4.0_f32)
        .inner_margin(egui::Margin::symmetric(8.0_f32, 6.0_f32))
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new("⚠ CRITICAL SAFETY:")
                        .strong()
                        .size(10.5_f32)
                        .color(Color32::from_rgb(0xF8, 0x71, 0x71)),
                );
                ui.label(
                    egui::RichText::new("REMOVE ALL PROPELLERS! ESCs will be armed & powered.")
                        .size(9.5_f32)
                        .color(Color32::from_rgb(0xFC, 0xA5, 0xA5)),
                );
            });

            ui.add_space(4.0_f32);

            let is_unlocked = config.esc_cal_unlocked;
            let unlock_check = ui.checkbox(
                &mut config.esc_cal_unlocked,
                egui::RichText::new("I confirm ALL propellers are removed from the drone.")
                    .size(10.5_f32)
                    .strong()
                    .color(if is_unlocked {
                        Color32::from_rgb(0x34, 0xD3, 0x99)
                    } else {
                        Color32::from_rgb(0xFC, 0xD3, 0x4D)
                    }),
            );

            if unlock_check.changed() && !config.esc_cal_unlocked {
                // Abort and relock
                let _ = tx_cmd.send("esc_cal stop\r\n".to_string());
                config.esc_cal_state = EscCalState::Idle;
                config.set_status("ESC Calibration aborted and relocked.");
            }
        });

    ui.add_space(6.0_f32);

    // 2. Battery & Power Sensing Banner
    let is_lipo_powered = state.battery_volt >= 5.5_f32;
    let (pwr_text, pwr_color, pwr_bg) = if is_lipo_powered {
        (
            format!(
                "🔋 LIPO DETECTED: {:.2}V ({:.0}% SoC, {:.1}A) - ESC RAIL POWERED",
                state.battery_volt, state.battery_soc, state.battery_curr_a
            ),
            Color32::from_rgb(0x34, 0xD3, 0x99),
            Color32::from_rgb(0x06, 0x22, 0x16),
        )
    } else {
        (
            format!(
                "⚡ POWER: USB ONLY ({:.2}V) - LIPO BATTERY IS DISCONNECTED",
                state.battery_volt
            ),
            Color32::from_rgb(0x38, 0xBD, 0xF8),
            Color32::from_rgb(0x0C, 0x1E, 0x33),
        )
    };

    egui::Frame::none()
        .fill(pwr_bg)
        .stroke(Stroke::new(1.0_f32, pwr_color))
        .rounding(4.0_f32)
        .inner_margin(egui::Margin::symmetric(8.0_f32, 5.0_f32))
        .show(ui, |ui| {
            ui.label(
                egui::RichText::new(pwr_text)
                    .strong()
                    .monospace()
                    .size(10.0_f32)
                    .color(pwr_color),
            );
        });

    ui.add_space(8.0_f32);

    // 3. Step-by-Step Calibration Wizard Controls
    ui.add_enabled_ui(config.esc_cal_unlocked, |ui| {
        // Step 1: Set Max Throttle (2000µs)
        let step1_active = config.esc_cal_state == EscCalState::HighThrottleWaitBattery;
        ui.horizontal(|ui| {
            let s1_color = if step1_active {
                Color32::from_rgb(0x38, 0xBD, 0xF8)
            } else {
                Color32::from_rgb(0xE2, 0xE8, 0xF0)
            };
            ui.label(
                egui::RichText::new("Step 1: Set Max Throttle (2000µs)")
                    .strong()
                    .size(10.5_f32)
                    .color(s1_color),
            );
            if step1_active {
                ui.label(
                    egui::RichText::new("• 2000µs Active - PLUG IN LIPO NOW!")
                        .strong()
                        .size(10.0_f32)
                        .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                );
            }
        });

        ui.label(
            egui::RichText::new("1. Ensure LiPo is UNPLUGGED. Click button below to output 2000µs.\n2. Plug in LiPo. ESCs will sound initialization musical tones.")
                .size(9.5_f32)
                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
        );

        let btn_s1 = ui.add(
            egui::Button::new(
                egui::RichText::new("▶ 1. SEND HIGH THROTTLE (2000µs)")
                    .strong()
                    .size(10.5_f32)
                    .color(Color32::WHITE),
            )
            .fill(if step1_active {
                Color32::from_rgb(0x02, 0x84, 0xC7)
            } else {
                Color32::from_rgb(0x1E, 0x29, 0x3B)
            })
            .min_size(vec2(ui.available_width(), 26.0_f32)),
        );

        if btn_s1.clicked() {
            let _ = tx_cmd.send("esc_cal max\r\n".to_string());
            config.esc_cal_state = EscCalState::HighThrottleWaitBattery;
            config.set_status("High throttle 2000µs sent. Connect LiPo battery now and listen for ESC beeps!");
        }

        ui.add_space(8.0_f32);

        // Step 2: Set Low Throttle (1000µs)
        let step2_active = config.esc_cal_state == EscCalState::LowThrottleWaitBeeps;
        ui.horizontal(|ui| {
            let s2_color = if step2_active {
                Color32::from_rgb(0xF5, 0x9E, 0x0B)
            } else {
                Color32::from_rgb(0xE2, 0xE8, 0xF0)
            };
            ui.label(
                egui::RichText::new("Step 2: Set Low Throttle (1000µs)")
                    .strong()
                    .size(10.5_f32)
                    .color(s2_color),
            );
            if step2_active {
                ui.label(
                    egui::RichText::new("• 1000µs Active - Registering Low...")
                        .strong()
                        .size(10.0_f32)
                        .color(Color32::from_rgb(0xF5, 0x9E, 0x0B)),
                );
            }
        });

        ui.label(
            egui::RichText::new("As soon as you hear the ESC musical chimes (2 beeps), immediately click below.\nESCs will chime cell count and confirm low throttle.")
                .size(9.5_f32)
                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
        );

        let btn_s2 = ui.add(
            egui::Button::new(
                egui::RichText::new("▶ 2. SEND LOW THROTTLE (1000µs)")
                    .strong()
                    .size(10.5_f32)
                    .color(Color32::WHITE),
            )
            .fill(if step2_active {
                Color32::from_rgb(0xD9, 0x77, 0x06)
            } else {
                Color32::from_rgb(0x1E, 0x29, 0x3B)
            })
            .min_size(vec2(ui.available_width(), 26.0_f32)),
        );

        if btn_s2.clicked() {
            let _ = tx_cmd.send("esc_cal min\r\n".to_string());
            config.esc_cal_state = EscCalState::LowThrottleWaitBeeps;
            config.set_status("Low throttle 1000µs sent. Waiting for ESC confirmation chimes.");
        }

        ui.add_space(8.0_f32);

        // Step 3: Finish & Lock
        let is_completed = config.esc_cal_state == EscCalState::Completed;
        ui.horizontal(|ui| {
            let s3_color = if is_completed {
                Color32::from_rgb(0x10, 0xB9, 0x81)
            } else {
                Color32::from_rgb(0xE2, 0xE8, 0xF0)
            };
            ui.label(
                egui::RichText::new("Step 3: Complete Calibration & Lock")
                    .strong()
                    .size(10.5_f32)
                    .color(s3_color),
            );
            if is_completed {
                ui.label(
                    egui::RichText::new("✔ CALIBRATION COMPLETED")
                        .strong()
                        .size(10.0_f32)
                        .color(Color32::from_rgb(0x10, 0xB9, 0x81)),
                );
            }
        });

        let btn_s3 = ui.add(
            egui::Button::new(
                egui::RichText::new("✔ 3. FINISH & LOCK SAFETY (900µs)")
                    .strong()
                    .size(10.5_f32)
                    .color(Color32::WHITE),
            )
            .fill(if is_completed {
                Color32::from_rgb(0x05, 0x96, 0x69)
            } else {
                Color32::from_rgb(0x1E, 0x29, 0x3B)
            })
            .min_size(vec2(ui.available_width(), 26.0_f32)),
        );

        if btn_s3.clicked() {
            let _ = tx_cmd.send("esc_cal stop\r\n".to_string());
            config.esc_cal_state = EscCalState::Completed;
            config.set_status("ESC calibration complete. All outputs locked to 900µs disarmed.");
        }

        ui.add_space(6.0_f32);

        // Automated Calibration sequence button
        if ui.button(egui::RichText::new("⚡ Run Automated Sequence (8s High -> 3s Low -> Stop)").size(10.0_f32).color(Color32::from_rgb(0x38, 0xBD, 0xF8))).clicked() {
            let _ = tx_cmd.send("esc_cal auto\r\n".to_string());
            config.esc_cal_state = EscCalState::HighThrottleWaitBattery;
            config.set_status("Auto ESC calibration dispatched: 8s at 2000µs, then 3s at 1000µs, then stop.");
        }
    });

    ui.add_space(8.0_f32);
    ui.separator();
    ui.add_space(6.0_f32);

    // Emergency Abort (Always Available!)
    let abort_btn = ui.add(
        egui::Button::new(
            egui::RichText::new("🚨 ABORT / EMERGENCY STOP (900µs)")
                .size(11.0_f32)
                .strong()
                .color(Color32::WHITE),
        )
        .fill(Color32::from_rgb(0xDC, 0x26, 0x26))
        .min_size(vec2(ui.available_width(), 28.0_f32)),
    );

    if abort_btn.clicked() {
        let _ = tx_cmd.send("esc_cal stop\r\n".to_string());
        cut_all_motors(config, tx_cmd);
        config.esc_cal_state = EscCalState::Idle;
        config.esc_cal_unlocked = false;
        config.set_status("🚨 ESC Calibration aborted: safety engaged, outputs cut to 900µs.");
    }
}

/// Helper to rate limit continuous slider events:
/// Dispatches immediately when:
/// 1. Dragging stops (release event), ensuring final value is sent
/// 2. Changed without dragging (single click or keyboard navigation)
/// 3. Actively dragging, but at least `rate_limit_ms` (e.g. 80ms) has elapsed since last dispatch
fn should_dispatch_slider(
    response: &egui::Response,
    last_time: &mut Option<std::time::Instant>,
    rate_limit_ms: u64,
) -> bool {
    let now = std::time::Instant::now();
    if response.drag_stopped() {
        *last_time = Some(now);
        return true;
    }
    if response.changed() {
        if !response.dragged() {
            *last_time = Some(now);
            return true;
        }
        let elapsed = last_time.map_or(rate_limit_ms, |t| now.duration_since(t).as_millis() as u64);
        if elapsed >= rate_limit_ms {
            *last_time = Some(now);
            return true;
        }
    }
    false
}

/// Update local UI PWM display for a specific motor without serial dispatch
fn update_motor_local_pwm(config: &mut ActuatorConfig, motor_num: u8, throttle: f32) {
    let clamped_throttle = throttle.clamp(0.0_f32, 0.30_f32);
    let pwm = (1000.0_f32 + clamped_throttle * 1000.0_f32) as u16;

    for p in &mut config.main_pins {
        if p.function.motor_number() == Some(motor_num) {
            p.current_pwm = pwm;
            return;
        }
    }
    for p in &mut config.aux_pins {
        if p.function.motor_number() == Some(motor_num) {
            p.current_pwm = pwm;
            return;
        }
    }
}

/// Reset all motor throttles and set hardware outputs to 0.0 instantaneous disarm
fn cut_all_motors(config: &mut ActuatorConfig, tx_cmd: &Sender<String>) {
    config.all_motors_throttle = 0.0_f32;
    for t in &mut config.motor_throttles {
        *t = 0.0_f32;
    }
    config.last_dispatch_time = None;
    config.last_motor_dispatch = [None; 8];

    // Instantaneous disarm sequence
    let _ = tx_cmd.send("disarm\r\n".to_string());
    let _ = tx_cmd.send("safety_on\r\n".to_string());

    for p in &mut config.main_pins {
        if p.function.is_motor() {
            p.current_pwm = p.disarmed_us;
            let _ = tx_cmd.send(format!("main_set {} 900\r\n", p.pin_index));
        }
    }
    for p in &mut config.aux_pins {
        if p.function.is_motor() {
            p.current_pwm = p.disarmed_us;
            let _ = tx_cmd.send(format!("aux_set {} 900\r\n", p.pin_index));
        }
    }
}

/// Update hardware PWM for a specific motor number and send non-blocking serial command
fn update_motor_hardware_pwm(config: &mut ActuatorConfig, motor_num: u8, throttle: f32, tx_cmd: &Sender<String>) {
    let clamped_throttle = throttle.clamp(0.0_f32, 0.30_f32);
    let pwm = (1000.0_f32 + clamped_throttle * 1000.0_f32) as u16;

    for p in &mut config.main_pins {
        if p.function.motor_number() == Some(motor_num) {
            p.current_pwm = pwm;
            let _ = tx_cmd.send(format!("main_set {} {:.2}\r\n", p.pin_index, clamped_throttle));
            return;
        }
    }
    for p in &mut config.aux_pins {
        if p.function.motor_number() == Some(motor_num) {
            p.current_pwm = pwm;
            let _ = tx_cmd.send(format!("aux_set {} {:.2}\r\n", p.pin_index, clamped_throttle));
            return;
        }
    }
}

/// Trigger hardware test pulse for a specific motor number (bench spin pulse via main_test / aux_test)
fn pulse_motor_hardware_test(config: &mut ActuatorConfig, motor_num: u8, throttle: f32, tx_cmd: &Sender<String>) {
    let clamped_throttle = throttle.clamp(0.0_f32, 0.30_f32);
    let pwm = (1000.0_f32 + clamped_throttle * 1000.0_f32) as u16;

    for p in &mut config.main_pins {
        if p.function.motor_number() == Some(motor_num) {
            p.current_pwm = pwm;
            let _ = tx_cmd.send(format!("main_test {} {:.2}\r\n", p.pin_index, clamped_throttle));
            return;
        }
    }
    for p in &mut config.aux_pins {
        if p.function.motor_number() == Some(motor_num) {
            p.current_pwm = pwm;
            let _ = tx_cmd.send(format!("aux_test {} {:.2}\r\n", p.pin_index, clamped_throttle));
            return;
        }
    }
}

// ============================================================================
// 4. 14-PIN OUTPUT ASSIGNMENT MATRIX
// ============================================================================

fn render_pin_matrix(ui: &mut Ui, config: &mut ActuatorConfig, tx_cmd: &Sender<String>) {
    // SECTION 1: MAIN OUTPUTS 1..8 (PX4IO STM32F100)
    render_pin_section_header(
        ui,
        "MAIN 1..8 — PX4IO COPROCESSOR (STM32F100)",
        "USART6 @ 1.5 Mbps | 50Hz Standard Servo / ESC Outputs",
        Color32::from_rgb(0x02, 0x84, 0xC7),
    );

    ui.add_space(4.0_f32);
    render_pin_table(ui, config, 0, 8, true, tx_cmd);

    ui.add_space(14.0_f32);

    // SECTION 2: AUX OUTPUTS 1..6 (FMU Direct TIM1/TIM4)
    render_pin_section_header(
        ui,
        "AUX 1..6 — FMU DIRECT TIM1 & TIM4 (STM32F427)",
        "Hardware Timers PE14, PE13, PE11, PE9, PD13, PD14 | Zero-Latency Direct PWM",
        Color32::from_rgb(0x8B, 0x5C, 0xF6),
    );

    ui.add_space(4.0_f32);
    render_pin_table(ui, config, 8, 6, false, tx_cmd);

    if config.aux_pins.iter().any(|p| p.function == PinFunction::Ws2812Led) {
        ui.add_space(6.0_f32);
        egui::Frame::none()
            .fill(Color32::from_rgb(0x1E, 0x1B, 0x3A))
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x8B, 0x5C, 0xF6)))
            .rounding(4.0_f32)
            .inner_margin(egui::Margin::symmetric(8.0_f32, 5.0_f32))
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("WS2812B 16-LED (800kHz, external 5V BEC)")
                            .strong()
                            .size(10.0_f32)
                            .color(Color32::from_rgb(0xC4, 0xB5, 0xFD)),
                    );
                    ui.label(
                        egui::RichText::new("• Power the LED strip from an external 5V BEC (common GND with Pixhawk); AUX rail only provides 800kHz data.")
                            .size(9.5_f32)
                            .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                    );
                });
            });
    }
}

fn render_pin_section_header(ui: &mut Ui, title: &str, subtitle: &str, accent_color: Color32) {
    ui.horizontal(|ui| {
        let (pill, _) = ui.allocate_exact_size(vec2(4.0_f32, 18.0_f32), egui::Sense::hover());
        ui.painter().rect_filled(pill, 2.0_f32, accent_color);
        ui.add_space(2.0_f32);

        ui.label(
            egui::RichText::new(title)
                .strong()
                .size(11.5_f32)
                .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
        );

        ui.label(
            egui::RichText::new(format!("• {}", subtitle))
                .size(9.5_f32)
                .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
        );
    });
}

fn render_pin_table(
    ui: &mut Ui,
    config: &mut ActuatorConfig,
    base_idx: usize,
    count: usize,
    is_main: bool,
    _tx_cmd: &Sender<String>,
) {
    // Fixed column widths shared between Header and every Table Row
    const PIN_COL_W: f32 = 56.0;
    const HW_COL_W: f32 = 128.0;
    const FN_COL_W: f32 = 138.0;
    const MINMAX_COL_W: f32 = 132.0;
    const DISARM_COL_W: f32 = 68.0;
    const REV_COL_W: f32 = 30.0;

    // Table Header
    let row_height = 28.0_f32;
    egui::Frame::none()
        .fill(Color32::from_rgb(0x09, 0x0E, 0x1A))
        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
        .rounding(4.0_f32)
        .inner_margin(egui::Margin::symmetric(6.0_f32, 4.0_f32))
        .show(ui, |ui| {
            ui.set_width((ui.available_width()).max(620.0_f32));
            ui.horizontal(|ui| {
                let hdr_cell = |ui: &mut Ui, w: f32, title: &str| {
                    ui.allocate_ui_with_layout(
                        vec2(w, 18.0_f32),
                        egui::Layout::left_to_right(egui::Align::Center),
                        |ui| {
                            ui.set_width(w);
                            ui.label(
                                egui::RichText::new(title)
                                    .strong()
                                    .size(9.5_f32)
                                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                            );
                        },
                    );
                };
                hdr_cell(ui, PIN_COL_W, "PIN");
                hdr_cell(ui, HW_COL_W, "HARDWARE MAPPING");
                hdr_cell(ui, FN_COL_W, "FUNCTION");
                hdr_cell(ui, MINMAX_COL_W, "MIN / MAX");
                hdr_cell(ui, DISARM_COL_W, "DISARM");
                hdr_cell(ui, REV_COL_W, "REV");
                hdr_cell(ui, ui.available_width().max(80.0_f32), "LIVE PWM OUTPUT");
            });
        });

    ui.add_space(2.0_f32);

    // Table Rows
    for i in 0..count {
        let global_pin_idx = base_idx + i;
        let is_selected = config.selected_pin == Some(global_pin_idx);

        let row_bg = if is_selected {
            Color32::from_rgb(0x13, 0x26, 0x42)
        } else if i % 2 == 0 {
            Color32::from_rgb(0x0C, 0x12, 0x20)
        } else {
            Color32::from_rgb(0x09, 0x0E, 0x18)
        };

        let row_border = if is_selected {
            Color32::from_rgb(0x38, 0xBD, 0xF8)
        } else {
            Color32::from_rgb(0x17, 0x20, 0x33)
        };

        let (row_rect, row_resp) = ui.allocate_exact_size(vec2(ui.available_width(), row_height), egui::Sense::click());

        if row_resp.clicked() {
            config.selected_pin = Some(global_pin_idx);
        }

        ui.painter().rect_filled(row_rect, 3.0_f32, row_bg);
        ui.painter().rect_stroke(row_rect, 3.0_f32, Stroke::new(1.0_f32, row_border));

        if is_selected {
            // Selected accent bar on left edge
            let accent_rect = Rect::from_min_size(row_rect.min, vec2(3.0_f32, row_rect.height()));
            ui.painter().rect_filled(accent_rect, 1.5_f32, Color32::from_rgb(0x38, 0xBD, 0xF8));
        }

        // Render row widgets inside allocated rect
        ui.allocate_ui_at_rect(row_rect, |ui| {
            ui.horizontal_centered(|ui| {
                ui.add_space(6.0_f32);

                // 1. PIN BADGE
                ui.allocate_ui_with_layout(vec2(PIN_COL_W, 20.0_f32), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(PIN_COL_W);
                    let badge_color = if is_main {
                        Color32::from_rgb(0x02, 0x84, 0xC7)
                    } else {
                        Color32::from_rgb(0x7C, 0x3A, 0xED)
                    };
                    let (badge_rect, _) = ui.allocate_exact_size(vec2(52.0_f32, 18.0_f32), egui::Sense::hover());
                    ui.painter().rect_filled(badge_rect, 3.0_f32, Color32::from_rgb(0x13, 0x1C, 0x2E));
                    ui.painter().rect_stroke(badge_rect, 3.0_f32, Stroke::new(1.0_f32, badge_color));
                    ui.painter().text(
                        badge_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        if is_main { format!("MAIN {}", i + 1) } else { format!("AUX {}", i + 1) },
                        FontId::monospace(9.0_f32),
                        Color32::from_rgb(0xF8, 0xFA, 0xFC),
                    );
                });

                // Retrieve mutable pin reference
                let pin = if is_main {
                    &mut config.main_pins[i]
                } else {
                    &mut config.aux_pins[i]
                };

                // 2. HARDWARE TAG
                ui.allocate_ui_with_layout(vec2(HW_COL_W, 20.0_f32), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(HW_COL_W);
                    ui.add(
                        egui::Label::new(
                            egui::RichText::new(pin.hardware)
                                .size(9.0_f32)
                                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                        )
                        .truncate(),
                    );
                });

                // 3. FUNCTION DROPDOWN (ComboBox)
                ui.allocate_ui_with_layout(vec2(FN_COL_W, 20.0_f32), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(FN_COL_W);
                    let current_fn = pin.function;
                    let combo = egui::ComboBox::from_id_source(format!("fn_combo_{}_{}", is_main, i))
                        .selected_text(
                            egui::RichText::new(current_fn.short_name())
                                .size(10.0_f32)
                                .color(if current_fn.is_motor() {
                                    Color32::from_rgb(0x38, 0xBD, 0xF8)
                                } else if current_fn == PinFunction::Ws2812Led {
                                    Color32::from_rgb(0xC4, 0xB5, 0xFD)
                                } else if current_fn == PinFunction::Disabled {
                                    Color32::from_rgb(0x64, 0x74, 0x8B)
                                } else {
                                    Color32::from_rgb(0x34, 0xD3, 0x99)
                                }),
                        )
                        .width(128.0_f32)
                        .show_ui(ui, |ui| {
                            for func in PinFunction::ALL {
                                // PX4IO MAIN 1..8 cannot output 800kHz WS2812B; restrict to AUX 1..6.
                                if is_main && *func == PinFunction::Ws2812Led {
                                    continue;
                                }
                                if ui.selectable_value(&mut pin.function, *func, func.name()).clicked() {
                                    config.has_unsaved_changes = true;
                                }
                            }
                        });

                    if combo.response.clicked() {
                        config.selected_pin = Some(global_pin_idx);
                    }
                });

                // 4. MIN / MAX PULSE (µs)
                ui.allocate_ui_with_layout(vec2(MINMAX_COL_W, 20.0_f32), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(MINMAX_COL_W);
                    let min_dv = ui.add(
                        egui::DragValue::new(&mut pin.min_us)
                            .range(800..=1500)
                            .speed(1.0_f32)
                            .prefix("min:")
                            .suffix("µs"),
                    );
                    if min_dv.changed() { config.has_unsaved_changes = true; }

                    let max_dv = ui.add(
                        egui::DragValue::new(&mut pin.max_us)
                            .range(1500..=2200)
                            .speed(1.0_f32)
                            .prefix("max:")
                            .suffix("µs"),
                    );
                    if max_dv.changed() { config.has_unsaved_changes = true; }
                });

                // 5. DISARMED PULSE (µs)
                ui.allocate_ui_with_layout(vec2(DISARM_COL_W, 20.0_f32), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(DISARM_COL_W);
                    let dis_dv = ui.add(
                        egui::DragValue::new(&mut pin.disarmed_us)
                            .range(800..=1200)
                            .speed(1.0_f32)
                            .prefix("dis:")
                            .suffix("µs"),
                    );
                    if dis_dv.changed() { config.has_unsaved_changes = true; }
                });

                // 6. REVERSE CHECKBOX
                ui.allocate_ui_with_layout(vec2(REV_COL_W, 20.0_f32), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(REV_COL_W);
                    let rev_chk = ui.checkbox(&mut pin.reversed, "");
                    if rev_chk.changed() { config.has_unsaved_changes = true; }
                });

                // 7. LIVE PWM OUTPUT BAR GRAPH (or WS2812B 800kHz status badge)
                if pin.function == PinFunction::Ws2812Led {
                    let (badge_rect, _) = ui.allocate_exact_size(vec2(124.0_f32, 14.0_f32), egui::Sense::hover());
                    ui.painter().rect_filled(badge_rect, 2.0_f32, Color32::from_rgb(0x2E, 0x10, 0x65));
                    ui.painter().rect_stroke(badge_rect, 2.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x8B, 0x5C, 0xF6)));
                    ui.painter().text(
                        badge_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "800kHz • Ext 5V BEC",
                        FontId::monospace(8.5_f32),
                        Color32::from_rgb(0xE9, 0xD5, 0xFF),
                    );
                } else {
                    let cur_pwm = pin.current_pwm;
                    let min_u = pin.min_us.min(pin.disarmed_us);
                    let max_u = pin.max_us.max(2000);
                    let pwm_ratio = if max_u > min_u {
                        ((cur_pwm.saturating_sub(min_u)) as f32 / (max_u - min_u) as f32).clamp(0.0_f32, 1.0_f32)
                    } else {
                        0.0_f32
                    };

                    let (bar_rect, _) = ui.allocate_exact_size(vec2(100.0_f32, 14.0_f32), egui::Sense::hover());
                    ui.painter().rect_filled(bar_rect, 2.0_f32, Color32::from_rgb(0x13, 0x1C, 0x2E));
                    ui.painter().rect_stroke(bar_rect, 2.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

                    if pwm_ratio > 0.02_f32 {
                        let fill_w = bar_rect.width() * pwm_ratio;
                        let fill_rect = Rect::from_min_size(bar_rect.min, vec2(fill_w, bar_rect.height()));
                        let bar_color = if cur_pwm > 1050 {
                            Color32::from_rgb(0x02, 0x84, 0xC7)
                        } else {
                            Color32::from_rgb(0x33, 0x41, 0x55)
                        };
                        ui.painter().rect_filled(fill_rect, 2.0_f32, bar_color);
                    }

                    ui.painter().text(
                        bar_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        format!("{} µs", cur_pwm),
                        FontId::monospace(8.5_f32),
                        if cur_pwm > 1000 { Color32::from_rgb(0xF8, 0xFA, 0xFC) } else { Color32::from_rgb(0x64, 0x74, 0x8B) },
                    );
                }
            });
        });

        ui.add_space(1.0_f32);
    }
}
