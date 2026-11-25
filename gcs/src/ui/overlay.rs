use crate::telemetry::SerialControl;
use crossbeam_channel::Sender;
use egui::{pos2, vec2, Align2, Color32, FontId, Frame, Rect, RichText, Sense, Stroke, Ui};

/// Renders a QGroundControl-style translucent scrim overlay and interactive callout card
/// when the vehicle is disconnected, preventing accidental user interactions while offering
/// a 1-click connection action.
pub fn render_disconnected_overlay(
    ui: &mut Ui,
    view_rect: Rect,
    view_title: &str,
    selected_port: &str,
    selected_baud: u32,
    _available_ports: &[String],
    tx_ctrl: &Sender<SerialControl>,
) {
    let painter = ui.painter_at(view_rect);

    // 1. Semi-transparent backdrop scrim (88% opacity dark navy)
    // Absorbs clicks and mouse hover events to protect underlying widgets
    let _ = ui.allocate_rect(view_rect, Sense::click_and_drag());
    painter.rect_filled(
        view_rect,
        0.0_f32,
        Color32::from_rgba_unmultiplied(0x08, 0x0C, 0x14, 225),
    );

    // Subtle dark hatched border around the viewport
    painter.rect_stroke(
        view_rect,
        0.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x1E, 0x29, 0x3B, 180)),
    );

    // 2. Central Glassmorphism Callout Card
    let card_w = 460.0_f32.min(view_rect.width() - 40.0_f32);
    let card_h = 240.0_f32;
    let card_rect = Rect::from_center_size(view_rect.center(), vec2(card_w, card_h));

    // Outer subtle glow shadow
    painter.rect_filled(
        card_rect.expand(4.0_f32),
        10.0_f32,
        Color32::from_rgba_unmultiplied(0x02, 0x06, 0x17, 180),
    );

    // Card background & borders
    painter.rect_filled(card_rect, 8.0_f32, Color32::from_rgb(0x0C, 0x13, 0x22));
    painter.rect_stroke(
        card_rect,
        8.0_f32,
        Stroke::new(1.5_f32, Color32::from_rgb(0x1E, 0x3A, 0x5F)),
    );

    // Draw card content using a restricted child Ui inside card_rect
    ui.allocate_ui_at_rect(card_rect.shrink(18.0_f32), |child_ui| {
        child_ui.with_layout(egui::Layout::top_down(egui::Align::Center), |child_ui| {
            child_ui.add_space(2.0_f32);

            // Top status badge
            Frame::default()
                .fill(Color32::from_rgb(0x3B, 0x12, 0x12))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0xDC, 0x26, 0x26)))
                .rounding(4.0_f32)
                .inner_margin(egui::Margin::symmetric(10.0_f32, 3.0_f32))
                .show(child_ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("○")
                                .monospace()
                                .size(11.0_f32)
                                .strong()
                                .color(Color32::from_rgb(0xEF, 0x44, 0x44)),
                        );
                        ui.label(
                            RichText::new("VEHICLE NOT CONNECTED")
                                .monospace()
                                .size(10.0_f32)
                                .strong()
                                .color(Color32::from_rgb(0xFE, 0xCA, 0xCA)),
                        );
                    });
                });

            child_ui.add_space(10.0_f32);

            // Main Heading with icon
            child_ui.label(
                RichText::new(format!("📡  {}", view_title.to_uppercase()))
                    .strong()
                    .size(16.0_f32)
                    .color(Color32::from_rgb(0xF8, 0xFA, 0xFC)),
            );

            child_ui.add_space(4.0_f32);

            // Explanatory guidance text
            child_ui.label(
                RichText::new(
                    "This view requires an active telemetry link with Pixhawk 2.4.8.\nConnect your flight controller via USB or Telemetry radio to unlock live controls.",
                )
                .size(11.5_f32)
                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
            );

            child_ui.add_space(14.0_f32);

            // Action buttons row
            child_ui.horizontal(|ui| {
                ui.add_space(16.0_f32);

                // 1. Prominent 1-click CONNECT button
                let port_label = if selected_port.is_empty() {
                    "AUTO"
                } else {
                    selected_port
                };

                let connect_btn = egui::Button::new(
                    RichText::new(format!("⚡ CONNECT [{}]", port_label))
                        .monospace()
                        .size(11.0_f32)
                        .strong()
                        .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
                )
                .fill(Color32::from_rgb(0x10, 0xB9, 0x81))
                .rounding(4.0_f32)
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x34, 0xD3, 0x99)));

                if ui
                    .add(connect_btn)
                    .on_hover_text("Open serial telemetry link with Pixhawk")
                    .clicked()
                {
                    let port_to_connect = if selected_port.is_empty() {
                        "AUTO".to_string()
                    } else {
                        selected_port.to_string()
                    };
                    let _ = tx_ctrl.send(SerialControl::Connect {
                        port: port_to_connect,
                        baud_rate: selected_baud,
                    });
                }

                ui.add_space(8.0_f32);

                // 2. Rescan Ports button
                let rescan_btn = egui::Button::new(
                    RichText::new("🔄 Rescan Ports")
                        .monospace()
                        .size(10.5_f32)
                        .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                )
                .fill(Color32::from_rgb(0x1E, 0x29, 0x3B))
                .rounding(4.0_f32)
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));

                if ui
                    .add(rescan_btn)
                    .on_hover_text("Scan operating system for newly plugged USB COM devices")
                    .clicked()
                {
                    let _ = tx_ctrl.send(SerialControl::Rescan);
                }
            });
        });
    });

    // Subtle bottom watermark
    painter.text(
        pos2(card_rect.center().x, card_rect.bottom() - 10.0_f32),
        Align2::CENTER_CENTER,
        "AERO-RUST GCS • PIXHAWK 2.4.8 AUTOPILOT",
        FontId::monospace(8.0_f32),
        Color32::from_rgba_unmultiplied(0x64, 0x74, 0x8B, 120),
    );
}
