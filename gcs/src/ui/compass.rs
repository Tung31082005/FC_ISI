use egui::{pos2, vec2, Color32, Painter, Pos2, Rect, Stroke};

/// Draws a QGroundControl-style 360° Circular Compass Rose.
pub fn render_compass_rose(painter: &Painter, center: Pos2, radius: f32, yaw_deg: f32) {
    // 1. Outer Metallic Titanium Bezel
    painter.circle_stroke(
        center,
        radius + 4.0,
        Stroke::new(3.0, Color32::from_rgb(0x47, 0x55, 0x69)),
    );
    painter.circle_stroke(
        center,
        radius + 1.0,
        Stroke::new(2.0, Color32::from_rgb(0x1E, 0x29, 0x3B)),
    );
    painter.circle_filled(center, radius, Color32::from_rgb(0x0A, 0x0F, 0x1D));

    // Disc rotates counter to yaw (so heading faces up)
    let rot_deg = -yaw_deg;

    // 2. Cardinal Points and Degree Ticks
    let cardinals = [
        ("N", 0.0_f32, Color32::from_rgb(0xEF, 0x44, 0x44)), // Red North
        ("E", 90.0_f32, Color32::from_rgb(0xF1, 0xF5, 0xF9)),
        ("S", 180.0_f32, Color32::from_rgb(0xF1, 0xF5, 0xF9)),
        ("W", 270.0_f32, Color32::from_rgb(0xF1, 0xF5, 0xF9)),
    ];

    for (name, angle_deg, color) in cardinals {
        let final_angle = (angle_deg + rot_deg - 90.0).to_radians();
        let pt = center + vec2(final_angle.cos() * (radius - 14.0), final_angle.sin() * (radius - 14.0));
        
        // North indicator triangle
        if name == "N" {
            let tip = center + vec2(final_angle.cos() * (radius - 4.0), final_angle.sin() * (radius - 4.0));
            let left = center + vec2((final_angle - 0.15).cos() * (radius - 12.0), (final_angle - 0.15).sin() * (radius - 12.0));
            let right = center + vec2((final_angle + 0.15).cos() * (radius - 12.0), (final_angle + 0.15).sin() * (radius - 12.0));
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
            egui::FontId::proportional(11.0),
            color,
        );
    }

    // Ticks every 30 degrees
    for d in (0..360).step_by(30) {
        let final_angle = ((d as f32) + rot_deg - 90.0).to_radians();
        let p1 = center + vec2(final_angle.cos() * (radius - 2.0), final_angle.sin() * (radius - 2.0));
        let p2 = center + vec2(final_angle.cos() * (radius - 8.0), final_angle.sin() * (radius - 8.0));
        painter.line_segment([p1, p2], Stroke::new(1.2, Color32::from_rgb(0x94, 0xA3, 0xB8)));
    }

    // 3. Fixed Lubber Line (Top Center Pointer in Yellow)
    let lubber_tip = pos2(center.x, center.y - radius - 1.0);
    let lubber_l = pos2(center.x - 5.0, center.y - radius + 8.0);
    let lubber_r = pos2(center.x + 5.0, center.y - radius + 8.0);
    painter.add(egui::Shape::convex_polygon(
        vec![lubber_tip, lubber_l, lubber_r],
        Color32::from_rgb(0xFA, 0xCC, 0x15),
        Stroke::NONE,
    ));

    // 4. Center Digital Heading Box
    let heading_box = Rect::from_center_size(center, vec2(48.0, 18.0));
    painter.rect_filled(heading_box, 4.0, Color32::from_rgb(0x00, 0x00, 0x00));
    painter.rect_stroke(heading_box, 4.0, Stroke::new(1.0, Color32::from_rgb(0x47, 0x55, 0x69)));
    painter.text(
        heading_box.center(),
        egui::Align2::CENTER_CENTER,
        format!("{:03.0}°", yaw_deg),
        egui::FontId::monospace(11.0),
        Color32::from_rgb(0xFA, 0xCC, 0x15),
    );

    // 5. Bottom Label Pill
    let pill_rect = Rect::from_center_size(pos2(center.x, center.y + radius + 14.0), vec2(60.0, 16.0));
    painter.rect_filled(pill_rect, 4.0, Color32::from_rgb(0x0F, 0x17, 0x2A));
    painter.rect_stroke(pill_rect, 4.0, Stroke::new(1.0, Color32::from_rgb(0x33, 0x41, 0x55)));
    painter.text(
        pill_rect.center(),
        egui::Align2::CENTER_CENTER,
        "COMPASS",
        egui::FontId::monospace(9.5),
        Color32::from_rgb(0xFA, 0xCC, 0x15),
    );
}
