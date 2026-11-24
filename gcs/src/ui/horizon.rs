use egui::{pos2, vec2, Color32, Painter, Pos2, Rect, Stroke};

/// Draws an aviation-grade Primary Flight Display (PFD) Artificial Horizon.
/// Conforms to FAA / QGroundControl glass cockpit instrument styling.
pub fn render_artificial_horizon(
    painter: &Painter,
    center: Pos2,
    radius: f32,
    roll_deg: f32,
    pitch_deg: f32,
) {
    // Aviation PFD Standard: When aircraft rolls right (+roll), Earth horizon tilts counter-clockwise (-roll)
    let roll_rad = -roll_deg.to_radians();

    // 1. Draw solid Earth Ground base circle (Aviation Ochre / Deep Earth Brown)
    let earth_col = Color32::from_rgb(0x45, 0x1A, 0x03);
    let sky_col = Color32::from_rgb(0x1E, 0x3A, 0x8A); // Deep Aviation Blue
    painter.circle_filled(center, radius, earth_col);

    // 2. Pitch displacement along gauge Y-axis (1 deg = radius / 25.0 px)
    // Positive pitch (nose up) moves the horizon DOWN towards earth (+d in gauge space)
    let d = (pitch_deg * (radius / 25.0_f32)).clamp(-radius + 0.01_f32, radius - 0.01_f32);

    // 3. Compute Sky Convex Polygon bounded by the circular arc
    // In horizon-aligned coordinates: horizon line is y = d, sky is y <= d
    // Intersections with circle x^2 + y^2 = R^2:
    let w = (radius * radius - d * d).max(0.0_f32).sqrt();

    // Polar angles of chord endpoints:
    // Point A (+w, d): theta_a = asin(d / R)
    // Point B (-w, d): theta_b = -pi - theta_a (traversing through sky side y <= d, via top -pi/2)
    let theta_a = (d / radius).asin();
    let theta_b = -std::f32::consts::PI - theta_a;

    // Discretize the perimeter arc along the circle circumference
    const ARC_STEPS: usize = 32;
    let mut sky_pts = Vec::with_capacity(ARC_STEPS + 2);

    for i in 0..=ARC_STEPS {
        let frac = (i as f32) / (ARC_STEPS as f32);
        let theta = theta_a + frac * (theta_b - theta_a);
        let lx = radius * theta.cos();
        let ly = radius * theta.sin();

        // Rotate by roll_rad around gauge center
        let rx = lx * roll_rad.cos() - ly * roll_rad.sin();
        let ry = lx * roll_rad.sin() + ly * roll_rad.cos();
        sky_pts.push(pos2(center.x + rx, center.y + ry));
    }

    // Add sky polygon (guaranteed 100% inside the circle)
    painter.add(egui::Shape::convex_polygon(sky_pts, sky_col, Stroke::NONE));

    // Coordinate transformation helper for rotating and translating elements relative to gauge center
    let transform_pt = |dx: f32, dy: f32| -> Pos2 {
        let y_shifted = dy + d;
        let cos_r = roll_rad.cos();
        let sin_r = roll_rad.sin();
        let rx = dx * cos_r - y_shifted * sin_r;
        let ry = dx * sin_r + y_shifted * cos_r;
        pos2(center.x + rx, center.y + ry)
    };

    // 4. White Horizon Dividing Line (exact chord endpoints on the circle)
    let pt_a = transform_pt(w, 0.0_f32);
    let pt_b = transform_pt(-w, 0.0_f32);
    painter.line_segment([pt_b, pt_a], Stroke::new(2.0_f32, Color32::from_rgb(0xF8, 0xFA, 0xFC)));

    // 5. Pitch Ladder Lines (+20, +10, -10, -20 deg)
    for deg in [-20.0_f32, -10.0_f32, 10.0_f32, 20.0_f32] {
        let dy = -deg * (radius / 25.0_f32);
        let y_shifted = dy + d;
        // Only draw ladder if it is safely inside the circle
        if y_shifted.abs() < radius - 4.0_f32 {
            let max_w = (radius * radius - y_shifted * y_shifted).max(0.0_f32).sqrt() - 4.0_f32;
            let default_len = if deg.abs() == 20.0_f32 { 18.0_f32 } else { 12.0_f32 };
            let len = default_len.min(max_w);

            if len > 3.0_f32 {
                painter.line_segment(
                    [transform_pt(-len, dy), transform_pt(len, dy)],
                    Stroke::new(1.5_f32, Color32::from_rgb(0xE2, 0xE8, 0xF0)),
                );

                if len + 10.0_f32 < max_w + 3.0_f32 {
                    let label_pos = transform_pt(len + 6.0_f32, dy);
                    painter.text(
                        label_pos,
                        egui::Align2::LEFT_CENTER,
                        format!("{:.0}", deg.abs()),
                        egui::FontId::monospace(8.0_f32),
                        Color32::from_rgb(0x94, 0xA3, 0xB8),
                    );
                }
            }
        }
    }

    // 6. Roll Arc Scale at Top of Sphere
    for tick_deg in [-60.0_f32, -45.0_f32, -30.0_f32, -20.0_f32, -10.0_f32, 0.0_f32, 10.0_f32, 20.0_f32, 30.0_f32, 45.0_f32, 60.0_f32] {
        let rad = (tick_deg - 90.0_f32).to_radians();
        let is_major = tick_deg == 0.0_f32 || tick_deg.abs() == 30.0_f32 || tick_deg.abs() == 60.0_f32;
        let tick_len = if is_major { 5.5_f32 } else { 3.0_f32 };
        let p1 = center + vec2(rad.cos() * (radius - 1.5_f32), rad.sin() * (radius - 1.5_f32));
        let p2 = center + vec2(rad.cos() * (radius - 1.5_f32 - tick_len), rad.sin() * (radius - 1.5_f32 - tick_len));
        painter.line_segment([p1, p2], Stroke::new(1.0_f32, Color32::from_rgb(0xE2, 0xE8, 0xF0)));
    }

    // Roll Bank Indicator Pointer (Amber)
    let roll_pointer_angle = (-90.0_f32 + roll_deg).to_radians();
    let ptr_tip = center + vec2(roll_pointer_angle.cos() * (radius - 2.5_f32), roll_pointer_angle.sin() * (radius - 2.5_f32));
    painter.circle_filled(ptr_tip, 2.5_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B));

    // 7. Outer Metallic Bezel (Titanium & Slate - drawn ON TOP of the horizon)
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

    // 8. Fixed Aircraft Reticle (Yellow Center Gull-wing)
    let reticle_color = Color32::from_rgb(0xFB, 0xBF, 0x24);
    // Dark outline for contrast
    painter.line_segment(
        [pos2(center.x - 22.0_f32, center.y), pos2(center.x - 7.0_f32, center.y)],
        Stroke::new(3.5_f32, Color32::BLACK),
    );
    painter.line_segment(
        [pos2(center.x + 7.0_f32, center.y), pos2(center.x + 22.0_f32, center.y)],
        Stroke::new(3.5_f32, Color32::BLACK),
    );
    // Yellow core
    painter.line_segment(
        [pos2(center.x - 22.0_f32, center.y), pos2(center.x - 7.0_f32, center.y)],
        Stroke::new(2.2_f32, reticle_color),
    );
    painter.line_segment(
        [pos2(center.x + 7.0_f32, center.y), pos2(center.x + 22.0_f32, center.y)],
        Stroke::new(2.2_f32, reticle_color),
    );
    painter.circle_filled(center, 2.5_f32, reticle_color);

    // 9. Bottom Instrument Header Pill
    let pill_rect = Rect::from_center_size(pos2(center.x, center.y + radius + 13.0_f32), vec2(70.0_f32, 16.0_f32));
    painter.rect_filled(pill_rect, 3.0_f32, Color32::from_rgb(0x0F, 0x17, 0x2A));
    painter.rect_stroke(pill_rect, 3.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)));
    painter.text(
        pill_rect.center(),
        egui::Align2::CENTER_CENTER,
        "HORIZON",
        egui::FontId::monospace(9.0_f32),
        Color32::from_rgb(0x38, 0xBD, 0xF8),
    );
}
