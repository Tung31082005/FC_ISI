use egui::{pos2, vec2, Color32, Painter, Pos2, Rect, Stroke};
use std::f32::consts::PI;

/// Draws a QGroundControl-style circular Artificial Horizon / Primary Flight Display (PFD).
pub fn render_artificial_horizon(
    painter: &Painter,
    center: Pos2,
    radius: f32,
    roll_deg: f32,
    pitch_deg: f32,
) {
    let roll_rad = roll_deg.to_radians();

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

    // 2. Clip inside circular sphere
    let clip_rect = Rect::from_center_size(center, vec2(radius * 2.0, radius * 2.0));
    let sphere_painter = painter.with_clip_rect(clip_rect);

    // Pitch displacement: 1 degree pitch = ~1.2 pixels
    let pitch_offset = pitch_deg.clamp(-45.0, 45.0) * (radius / 30.0);

    // Coordinate transformation helper: rotates and translates (x, y) relative to gauge center
    let transform_pt = |dx: f32, dy: f32| -> Pos2 {
        let y_shifted = dy + pitch_offset;
        let cos_r = roll_rad.cos();
        let sin_r = roll_rad.sin();
        let rx = dx * cos_r - y_shifted * sin_r;
        let ry = dx * sin_r + y_shifted * cos_r;
        pos2(center.x + rx, center.y + ry)
    };

    // Draw Sky (Blue) and Earth (Olive Green)
    let bound = radius * 2.5;
    // Sky polygon
    let sky_pts = vec![
        transform_pt(-bound, -bound),
        transform_pt(bound, -bound),
        transform_pt(bound, 0.0),
        transform_pt(-bound, 0.0),
    ];
    sphere_painter.add(egui::Shape::convex_polygon(
        sky_pts,
        Color32::from_rgb(0x1D, 0x4E, 0xD8), // QGC Aviation Sky Blue
        Stroke::NONE,
    ));

    // Earth polygon
    let earth_pts = vec![
        transform_pt(-bound, 0.0),
        transform_pt(bound, 0.0),
        transform_pt(bound, bound),
        transform_pt(-bound, bound),
    ];
    sphere_painter.add(egui::Shape::convex_polygon(
        earth_pts,
        Color32::from_rgb(0x4D, 0x7C, 0x0F), // QGC Olive Green Ground
        Stroke::NONE,
    ));

    // Horizon Line (White)
    sphere_painter.line_segment(
        [transform_pt(-bound, 0.0), transform_pt(bound, 0.0)],
        Stroke::new(2.5, Color32::WHITE),
    );

    // Pitch Ladder Lines: +10, +20, -10, -20 deg
    for deg in [-20.0, -10.0, 10.0, 20.0] {
        let y = -deg * (radius / 30.0);
        let len = if deg.abs() == 20.0 { 24.0 } else { 16.0 };
        sphere_painter.line_segment(
            [transform_pt(-len, y), transform_pt(len, y)],
            Stroke::new(1.8, Color32::WHITE),
        );
    }

    // 3. Roll Arc Scale at Top of Sphere
    for tick_deg in [-30.0, -15.0, 0.0, 15.0, 30.0] {
        let rad = (tick_deg - 90.0_f32).to_radians();
        let p1 = center + vec2(rad.cos() * (radius - 2.0), rad.sin() * (radius - 2.0));
        let p2 = center + vec2(rad.cos() * (radius - 7.0), rad.sin() * (radius - 7.0));
        painter.line_segment([p1, p2], Stroke::new(1.2, Color32::WHITE));
    }

    // Roll Pointer Triangle at Top
    let roll_pointer_angle = (-90.0_f32 + roll_deg).to_radians();
    let ptr_tip = center + vec2(roll_pointer_angle.cos() * (radius - 3.0), roll_pointer_angle.sin() * (radius - 3.0));
    painter.circle_filled(ptr_tip, 3.0, Color32::from_rgb(0xFA, 0xCC, 0x15));

    // 4. Fixed Yellow Aircraft Reticle (Symbol at Center)
    let reticle_color = Color32::from_rgb(0xFA, 0xCC, 0x15);
    // Dark outline for contrast
    painter.line_segment(
        [pos2(center.x - 24.0, center.y), pos2(center.x - 8.0, center.y)],
        Stroke::new(4.5, Color32::BLACK),
    );
    painter.line_segment(
        [pos2(center.x + 8.0, center.y), pos2(center.x + 24.0, center.y)],
        Stroke::new(4.5, Color32::BLACK),
    );
    // Yellow core
    painter.line_segment(
        [pos2(center.x - 24.0, center.y), pos2(center.x - 8.0, center.y)],
        Stroke::new(3.0, reticle_color),
    );
    painter.line_segment(
        [pos2(center.x + 8.0, center.y), pos2(center.x + 24.0, center.y)],
        Stroke::new(3.0, reticle_color),
    );
    painter.circle_filled(center, 3.0, reticle_color);

    // 5. Bottom Label Pill
    let pill_rect = Rect::from_center_size(pos2(center.x, center.y + radius + 14.0), vec2(60.0, 16.0));
    painter.rect_filled(pill_rect, 4.0, Color32::from_rgb(0x0F, 0x17, 0x2A));
    painter.rect_stroke(pill_rect, 4.0, Stroke::new(1.0, Color32::from_rgb(0x33, 0x41, 0x55)));
    painter.text(
        pill_rect.center(),
        egui::Align2::CENTER_CENTER,
        "HORIZON",
        egui::FontId::monospace(9.5),
        Color32::from_rgb(0x38, 0xBD, 0xF8),
    );
}
