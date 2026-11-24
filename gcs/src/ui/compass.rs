use egui::{pos2, vec2, Color32, Painter, Pos2, Rect, Stroke};

/// Draws an aviation-grade 360° Circular Compass Rose.
/// Conforms to FAA / QGroundControl glass cockpit instrument styling.
pub fn render_compass_rose(painter: &Painter, center: Pos2, radius: f32, yaw_deg: f32) {
    // 1. Outer Metallic Bezel (Titanium & Slate)
    painter.circle_stroke(
        center,
        radius + 3.0_f32,
        Stroke::new(2.5_f32, Color32::from_rgb(0x33, 0x41, 0x55)),
    );
    painter.circle_stroke(
        center,
        radius + 0.5_f32,
        Stroke::new(1.5_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)),
    );
    painter.circle_filled(center, radius, Color32::from_rgb(0x0A, 0x0F, 0x1D));

    // Disc rotates counter to yaw (so current heading faces up towards lubber line)
    let rot_deg = -yaw_deg;

    // 2. Cardinal Points and Degree Ticks
    let cardinals = [
        ("N", 0.0_f32, Color32::from_rgb(0xEF, 0x44, 0x44)), // Red North
        ("E", 90.0_f32, Color32::from_rgb(0xF1, 0xF5, 0xF9)),
        ("S", 180.0_f32, Color32::from_rgb(0xF1, 0xF5, 0xF9)),
        ("W", 270.0_f32, Color32::from_rgb(0xF1, 0xF5, 0xF9)),
    ];

    for (name, angle_deg, color) in cardinals {
        let final_angle = (angle_deg + rot_deg - 90.0_f32).to_radians();
        let pt = center + vec2(final_angle.cos() * (radius - 14.0_f32), final_angle.sin() * (radius - 14.0_f32));

        // North Pointer Chevron (Red)
        if name == "N" {
            let tip = center + vec2(final_angle.cos() * (radius - 3.0_f32), final_angle.sin() * (radius - 3.0_f32));
            let left = center + vec2((final_angle - 0.16_f32).cos() * (radius - 11.0_f32), (final_angle - 0.16_f32).sin() * (radius - 11.0_f32));
            let right = center + vec2((final_angle + 0.16_f32).cos() * (radius - 11.0_f32), (final_angle + 0.16_f32).sin() * (radius - 11.0_f32));
            painter.add(egui::Shape::convex_polygon(
                vec![tip, left, right],
                Color32::from_rgb(0xEF, 0x44, 0x44),
                Stroke::NONE,
            ));
        }

        painter.text(
            pt,
            egui::Align2::CENTER_CENTER,
            name,
            egui::FontId::monospace(10.5_f32),
            color,
        );
    }

    // Ticks every 30 degrees (major) and 10 degrees (minor)
    for d in (0..360).step_by(10) {
        let is_major = d % 30 == 0;
        let tick_len = if is_major { 6.0_f32 } else { 3.5_f32 };
        let final_angle = ((d as f32) + rot_deg - 90.0_f32).to_radians();
        let p1 = center + vec2(final_angle.cos() * (radius - 1.5_f32), final_angle.sin() * (radius - 1.5_f32));
        let p2 = center + vec2(final_angle.cos() * (radius - 1.5_f32 - tick_len), final_angle.sin() * (radius - 1.5_f32 - tick_len));
        let stroke_color = if is_major { Color32::from_rgb(0x94, 0xA3, 0xB8) } else { Color32::from_rgb(0x47, 0x55, 0x69) };
        painter.line_segment([p1, p2], Stroke::new(1.0_f32, stroke_color));
    }

    // 3. Fixed Lubber Line (Top Center Pointer in Amber)
    let lubber_tip = pos2(center.x, center.y - radius - 1.0_f32);
    let lubber_l = pos2(center.x - 4.5_f32, center.y - radius + 7.0_f32);
    let lubber_r = pos2(center.x + 4.5_f32, center.y - radius + 7.0_f32);
    painter.add(egui::Shape::convex_polygon(
        vec![lubber_tip, lubber_l, lubber_r],
        Color32::from_rgb(0xF5, 0x9E, 0x0B),
        Stroke::NONE,
    ));

    // 4. Center Digital Heading Box
    let heading_box = Rect::from_center_size(center, vec2(46.0_f32, 18.0_f32));
    painter.rect_filled(heading_box, 3.0_f32, Color32::from_rgb(0x02, 0x06, 0x17));
    painter.rect_stroke(heading_box, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
    painter.text(
        heading_box.center(),
        egui::Align2::CENTER_CENTER,
        format!("{:03.0}°", yaw_deg),
        egui::FontId::monospace(11.0_f32),
        Color32::from_rgb(0xF5, 0x9E, 0x0B),
    );

    // 5. Bottom Instrument Header Pill
    let pill_rect = Rect::from_center_size(pos2(center.x, center.y + radius + 13.0_f32), vec2(70.0_f32, 16.0_f32));
    painter.rect_filled(pill_rect, 3.0_f32, Color32::from_rgb(0x0F, 0x17, 0x2A));
    painter.rect_stroke(pill_rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
    painter.text(
        pill_rect.center(),
        egui::Align2::CENTER_CENTER,
        "COMPASS",
        egui::FontId::monospace(9.0_f32),
        Color32::from_rgb(0x38, 0xBD, 0xF8),
    );
}
