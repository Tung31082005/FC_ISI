//! POS tab: 3D UAV spatial trajectory & attitude viewport (left) +
//! real-time X/Y/Z position and Vx/Vy/Vz velocity plots (right).

use crate::state::FlightState;
use egui::{pos2, vec2, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Ui};
use egui_plot::{Legend, Line, Plot, PlotPoints};
use std::collections::VecDeque;
use std::time::Instant;

const MAX_POS_SAMPLES: usize = 3600; // 60 s @ 60 Hz
const MAX_TRAIL_POINTS: usize = 600;

const C_X: Color32 = Color32::from_rgb(0xEF, 0x44, 0x44); // North / X (Red)
const C_Y: Color32 = Color32::from_rgb(0x22, 0xC5, 0x5E); // East / Y (Green)
const C_Z: Color32 = Color32::from_rgb(0x38, 0xBD, 0xF8); // Height / Z (Cyan)
const C_VX: Color32 = Color32::from_rgb(0xF5, 0x9E, 0x0B); // Vx (Amber)
const C_VY: Color32 = Color32::from_rgb(0xA7, 0x8B, 0xFA); // Vy (Violet)
const C_VZ: Color32 = Color32::from_rgb(0x38, 0xBD, 0xF8); // Vz (Cyan)

const DEFAULT_CAM_AZ_DEG: f32 = -125.0;
const DEFAULT_CAM_EL_DEG: f32 = 28.0;

#[derive(Debug, Clone, Copy)]
pub struct PosSample {
    pub t: f64,
    pub pos: [f32; 3],
    pub vel: [f32; 3],
}

pub struct PosViewState {
    pub history: VecDeque<PosSample>,
    pub trail: VecDeque<[f32; 3]>,
    last_seq: u64,
    t0: Instant,
    pub window_s: f64,
    pub paused: bool,
    pub cam_yaw_deg: f32,
    pub cam_pitch_deg: f32,
    pub cam_zoom: f32,
    trail_decim: u8,
}

impl Default for PosViewState {
    fn default() -> Self {
        Self {
            history: VecDeque::with_capacity(MAX_POS_SAMPLES),
            trail: VecDeque::with_capacity(MAX_TRAIL_POINTS),
            last_seq: 0,
            t0: Instant::now(),
            window_s: 15.0,
            paused: false,
            cam_yaw_deg: DEFAULT_CAM_AZ_DEG,
            cam_pitch_deg: DEFAULT_CAM_EL_DEG,
            cam_zoom: 1.0,
            trail_decim: 0,
        }
    }
}

impl PosViewState {
    pub fn push_sample(&mut self, s: &FlightState) {
        if !s.connected || s.pos_seq == self.last_seq {
            return;
        }
        self.last_seq = s.pos_seq;
        if self.paused {
            return;
        }

        let t = self.t0.elapsed().as_secs_f64();
        let p = s.pos_ned_m;
        let v = s.vel_ned_mps;

        if self.history.len() >= MAX_POS_SAMPLES {
            self.history.pop_front();
        }
        self.history.push_back(PosSample { t, pos: p, vel: v });

        self.trail_decim = self.trail_decim.wrapping_add(1);
        let should_push = if let Some(last) = self.trail.back() {
            let dx = p[0] - last[0];
            let dy = p[1] - last[1];
            let dz = p[2] - last[2];
            (dx * dx + dy * dy + dz * dz) > (0.015 * 0.015) || (self.trail_decim % 4 == 0)
        } else {
            true
        };
        if should_push {
            if self.trail.len() >= MAX_TRAIL_POINTS {
                self.trail.pop_front();
            }
            self.trail.push_back(p);
        }
    }
}

#[inline]
fn dot3(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn norm3(v: [f32; 3]) -> [f32; 3] {
    let len = dot3(v, v).sqrt().max(1e-6_f32);
    [v[0] / len, v[1] / len, v[2] / len]
}

/// Right-handed perspective camera in ENU-display space:
/// +X_3d = East (Y_ned), +Y_3d = North (X_ned), +Z_3d = Up (H).
struct Camera3D {
    cam_pos: [f32; 3],
    right: [f32; 3],
    up: [f32; 3],
    forward: [f32; 3],
    center: Pos2,
    focal_px: f32,
}

impl Camera3D {
    fn new(rect: Rect, target: [f32; 3], cam_dist: f32, az_deg: f32, el_deg: f32) -> Self {
        let (sin_az, cos_az) = az_deg.to_radians().sin_cos();
        let (sin_el, cos_el) = el_deg.to_radians().sin_cos();

        let cam_pos = [
            target[0] + cam_dist * cos_el * cos_az,
            target[1] + cam_dist * cos_el * sin_az,
            target[2] + cam_dist * sin_el,
        ];

        let forward = norm3([
            target[0] - cam_pos[0],
            target[1] - cam_pos[1],
            target[2] - cam_pos[2],
        ]);
        let right = norm3(cross3(forward, [0.0, 0.0, 1.0]));
        let up = cross3(right, forward);

        let min_dim = rect.width().min(rect.height());
        let focal_px = min_dim * 1.15_f32;
        Self {
            cam_pos,
            right,
            up,
            forward,
            center: rect.center(),
            focal_px,
        }
    }

    /// Project NED point [North, East, Height_Up] into 2D screen Pos2.
    #[inline]
    fn project_ned(&self, ned_h: [f32; 3]) -> Option<Pos2> {
        let p = [ned_h[1], ned_h[0], ned_h[2]]; // East, North, Up
        let d = [
            p[0] - self.cam_pos[0],
            p[1] - self.cam_pos[1],
            p[2] - self.cam_pos[2],
        ];
        let cz = dot3(d, self.forward);
        if cz <= 0.15_f32 {
            return None;
        }
        let cx = dot3(d, self.right);
        let cy = dot3(d, self.up);
        Some(pos2(
            self.center.x + (cx / cz) * self.focal_px,
            self.center.y - (cy / cz) * self.focal_px,
        ))
    }

    /// Project a unit direction vector for the orientation gizmo.
    #[inline]
    fn project_dir(&self, dir_ned_h: [f32; 3], origin: Pos2, radius_px: f32) -> Pos2 {
        let d = [dir_ned_h[1], dir_ned_h[0], dir_ned_h[2]];
        let cx = dot3(d, self.right);
        let cy = dot3(d, self.up);
        pos2(origin.x + cx * radius_px, origin.y - cy * radius_px)
    }
}

/// Rotate body FRD point [bx, by, bz] by (roll, pitch, yaw) into NED+Up [North, East, Up].
#[inline]
fn body_to_ned_up(b: [f32; 3], roll: f32, pitch: f32, yaw: f32) -> [f32; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();

    let nx = (cp * cy) * b[0]
        + (sr * sp * cy - cr * sy) * b[1]
        + (cr * sp * cy + sr * sy) * b[2];
    let ny = (cp * sy) * b[0]
        + (sr * sp * sy + cr * cy) * b[1]
        + (cr * sp * sy - sr * cy) * b[2];
    let nd = (-sp) * b[0] + (sr * cp) * b[1] + (cr * cp) * b[2];

    [nx, ny, -nd]
}

fn render_3d_viewport(ui: &mut Ui, rect: Rect, state: &FlightState, view: &mut PosViewState) {
    let resp = ui.interact(rect, ui.id().with("pos_3d_viewport"), Sense::click_and_drag());

    if resp.dragged() {
        let delta = resp.drag_delta();
        // Dragging right rotates scene front right; dragging down tilts camera higher
        view.cam_yaw_deg = (view.cam_yaw_deg - delta.x * 0.45_f32).rem_euclid(360.0_f32);
        if view.cam_yaw_deg > 180.0_f32 {
            view.cam_yaw_deg -= 360.0_f32;
        }
        view.cam_pitch_deg = (view.cam_pitch_deg + delta.y * 0.40_f32).clamp(5.0_f32, 88.0_f32);
    }
    if resp.hovered() {
        let scroll = ui.input(|i| i.smooth_scroll_delta.y);
        if scroll.abs() > 0.1_f32 {
            let factor = (1.0_f32 + scroll * 0.0015_f32).clamp(0.75_f32, 1.35_f32);
            view.cam_zoom = (view.cam_zoom * factor).clamp(0.35_f32, 4.0_f32);
        }
    }
    if resp.double_clicked() {
        view.cam_yaw_deg = DEFAULT_CAM_AZ_DEG;
        view.cam_pitch_deg = DEFAULT_CAM_EL_DEG;
        view.cam_zoom = 1.0_f32;
    }

    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 6.0_f32, Color32::from_rgb(0x07, 0x0A, 0x10));
    painter.rect_stroke(rect, 6.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

    let p = state.pos_ned_m;
    let max_coord = p[0].abs().max(p[1].abs()).max(p[2].abs());
    let extent = (max_coord * 1.35_f32).max(2.0_f32);
    let grid_half = extent.ceil().clamp(2.0_f32, 20.0_f32);
    let ceil_h = (grid_half * 0.85_f32).max(2.0_f32);
    let step = if grid_half <= 4.0_f32 {
        0.5_f32
    } else if grid_half <= 10.0_f32 {
        1.0_f32
    } else {
        2.0_f32
    };

    let cam_dist = (grid_half * 3.1_f32) / view.cam_zoom;
    let cam = Camera3D::new(
        rect,
        [0.0, 0.0, ceil_h * 0.28_f32],
        cam_dist,
        view.cam_yaw_deg,
        view.cam_pitch_deg,
    );

    // 1. Solid Ground Floor Quad (Z = 0)
    if let (Some(c0), Some(c1), Some(c2), Some(c3)) = (
        cam.project_ned([-grid_half, -grid_half, 0.0]),
        cam.project_ned([grid_half, -grid_half, 0.0]),
        cam.project_ned([grid_half, grid_half, 0.0]),
        cam.project_ned([-grid_half, grid_half, 0.0]),
    ) {
        painter.add(egui::Shape::convex_polygon(
            vec![c0, c1, c2, c3],
            Color32::from_rgba_unmultiplied(0x0D, 0x15, 0x26, 210),
            Stroke::NONE,
        ));
    }

    // 2. Ground Grid Lines + Centerlines
    let grid_col = Color32::from_rgb(0x18, 0x24, 0x38);
    let axis_grid_col = Color32::from_rgb(0x28, 0x38, 0x52);
    let mut g = -grid_half;
    while g <= grid_half + 0.001_f32 {
        let is_zero = g.abs() < 0.01_f32;
        let stroke = Stroke::new(if is_zero { 1.3_f32 } else { 1.0_f32 }, if is_zero { axis_grid_col } else { grid_col });
        if let (Some(pa), Some(pb)) = (
            cam.project_ned([g, -grid_half, 0.0]),
            cam.project_ned([g, grid_half, 0.0]),
        ) {
            painter.line_segment([pa, pb], stroke);
        }
        if let (Some(pc), Some(pd)) = (
            cam.project_ned([-grid_half, g, 0.0]),
            cam.project_ned([grid_half, g, 0.0]),
        ) {
            painter.line_segment([pc, pd], stroke);
        }
        g += step;
    }

    // 3. Subtle 3D Room Bounding Cage (Vertical Pillars + Top Rim)
    let cage_col = Color32::from_rgba_unmultiplied(0x33, 0x41, 0x55, 95);
    let corners_xy = [
        [-grid_half, -grid_half],
        [grid_half, -grid_half],
        [grid_half, grid_half],
        [-grid_half, grid_half],
    ];
    for i in 0..4 {
        let j = (i + 1) % 4;
        if let (Some(b), Some(t)) = (
            cam.project_ned([corners_xy[i][0], corners_xy[i][1], 0.0]),
            cam.project_ned([corners_xy[i][0], corners_xy[i][1], ceil_h]),
        ) {
            painter.line_segment([b, t], Stroke::new(1.0_f32, cage_col));
        }
        if let (Some(t1), Some(t2)) = (
            cam.project_ned([corners_xy[i][0], corners_xy[i][1], ceil_h]),
            cam.project_ned([corners_xy[j][0], corners_xy[j][1], ceil_h]),
        ) {
            painter.line_segment([t1, t2], Stroke::new(1.0_f32, cage_col));
        }
    }

    // Height ticks on North-East pillar
    let mut h_tick = 1.0_f32;
    while h_tick <= ceil_h + 0.01_f32 {
        if let Some(tp) = cam.project_ned([grid_half, grid_half, h_tick]) {
            painter.circle_filled(tp, 2.0_f32, Color32::from_rgb(0x47, 0x55, 0x69));
            painter.text(
                tp + vec2(5.0, 0.0),
                Align2::LEFT_CENTER,
                format!("{:.0}m", h_tick),
                FontId::monospace(9.0),
                Color32::from_rgb(0x64, 0x74, 0x8B),
            );
        }
        h_tick += if ceil_h > 6.0_f32 { 2.0_f32 } else { 1.0_f32 };
    }

    // 4. Compass Edge Labels (N, S, E, W) on Ground Perimeter
    let edge_off = grid_half * 1.08_f32;
    for (pt, lbl, col) in [
        ([edge_off, 0.0, 0.0], "N (+X)", C_X),
        ([-edge_off, 0.0, 0.0], "S", Color32::from_rgb(0x64, 0x74, 0x8B)),
        ([0.0, edge_off, 0.0], "E (+Y)", C_Y),
        ([0.0, -edge_off, 0.0], "W", Color32::from_rgb(0x64, 0x74, 0x8B)),
    ] {
        if let Some(sp) = cam.project_ned(pt) {
            painter.text(sp, Align2::CENTER_CENTER, lbl, FontId::monospace(10.5), col);
        }
    }

    // 5. Origin 3D Axes
    let axis_len = (grid_half * 0.40_f32).max(0.8_f32);
    if let Some(o2) = cam.project_ned([0.0, 0.0, 0.0]) {
        if let Some(x2) = cam.project_ned([axis_len, 0.0, 0.0]) {
            painter.line_segment([o2, x2], Stroke::new(2.0_f32, C_X));
        }
        if let Some(y2) = cam.project_ned([0.0, axis_len, 0.0]) {
            painter.line_segment([o2, y2], Stroke::new(2.0_f32, C_Y));
        }
        if let Some(z2) = cam.project_ned([0.0, 0.0, axis_len]) {
            painter.line_segment([o2, z2], Stroke::new(2.0_f32, C_Z));
            painter.text(z2 + vec2(0.0, -6.0), Align2::CENTER_BOTTOM, "Z(H)", FontId::monospace(10.0), C_Z);
        }
    }

    // 6. Ground Shadow Trail (Z = 0) + 3D Air Trail
    let trail_len = view.trail.len();
    if trail_len >= 2 {
        for i in 1..trail_len {
            let t0 = view.trail[i - 1];
            let t1 = view.trail[i];
            let alpha = ((i as f32 / trail_len as f32) * 200.0_f32 + 35.0_f32) as u8;

            if let (Some(sa), Some(sb)) = (
                cam.project_ned([t0[0], t0[1], 0.0]),
                cam.project_ned([t1[0], t1[1], 0.0]),
            ) {
                painter.line_segment(
                    [sa, sb],
                    Stroke::new(1.1_f32, Color32::from_rgba_unmultiplied(0x64, 0x74, 0x8B, alpha / 3)),
                );
            }
            if let (Some(a), Some(b)) = (cam.project_ned(t0), cam.project_ned(t1)) {
                painter.line_segment(
                    [a, b],
                    Stroke::new(1.8_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, alpha)),
                );
            }
        }
    }

    // 7. Vertical Drop-Line & Ground Shadow at UAV Position
    if let (Some(uav_screen), Some(shadow_screen)) = (
        cam.project_ned(p),
        cam.project_ned([p[0], p[1], 0.0]),
    ) {
        painter.line_segment(
            [uav_screen, shadow_screen],
            Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(0x94, 0xA3, 0xB8, 150)),
        );
        painter.circle_filled(
            shadow_screen,
            4.5_f32,
            Color32::from_rgba_unmultiplied(0x94, 0xA3, 0xB8, 140),
        );
        if p[2].abs() > 0.05_f32 {
            let mid = pos2(
                (uav_screen.x + shadow_screen.x) * 0.5_f32 + 6.0_f32,
                (uav_screen.y + shadow_screen.y) * 0.5_f32,
            );
            painter.text(
                mid,
                Align2::LEFT_CENTER,
                format!("H:{:+.2}m", p[2]),
                FontId::monospace(9.5),
                C_Z,
            );
        }

        // 8. 3D Oriented Quad-X Airframe at [x, y, z]
        let arm_m = (grid_half * 0.11_f32).clamp(0.18_f32, 0.85_f32);
        let roll = state.roll_deg.to_radians();
        let pitch = state.pitch_deg.to_radians();
        let yaw = state.yaw_deg.to_radians();

        let uav_pt = |bx: f32, by: f32, bz: f32| -> Option<Pos2> {
            let w = body_to_ned_up([bx, by, bz], roll, pitch, yaw);
            cam.project_ned([p[0] + w[0], p[1] + w[1], p[2] + w[2]])
        };

        if let (Some(m_fl), Some(m_fr), Some(m_rl), Some(m_rr), Some(nose)) = (
            uav_pt(arm_m, -arm_m, 0.0),
            uav_pt(arm_m, arm_m, 0.0),
            uav_pt(-arm_m, -arm_m, 0.0),
            uav_pt(-arm_m, arm_m, 0.0),
            uav_pt(arm_m * 1.45_f32, 0.0, 0.0),
        ) {
            let arm_stroke = Stroke::new(2.4_f32, Color32::from_rgb(0xE2, 0xE8, 0xF0));
            painter.line_segment([m_fl, m_rr], arm_stroke);
            painter.line_segment([m_fr, m_rl], arm_stroke);

            let rotor_r = (cam.focal_px * arm_m * 0.36_f32 / cam_dist).clamp(4.0_f32, 16.0_f32);
            for (idx, &m_pos) in [m_fr, m_fl, m_rr, m_rl].iter().enumerate() {
                let col = if idx < 2 {
                    Color32::from_rgb(0xF5, 0x9E, 0x0B)
                } else {
                    Color32::from_rgb(0x38, 0xBD, 0xF8)
                };
                painter.circle_stroke(m_pos, rotor_r, Stroke::new(1.5_f32, col));
                painter.circle_filled(m_pos, 2.5_f32, col);
            }

            painter.line_segment(
                [uav_screen, nose],
                Stroke::new(2.5_f32, Color32::from_rgb(0xFB, 0x92, 0x3C)),
            );
            painter.circle_filled(nose, 3.2_f32, Color32::from_rgb(0xFB, 0x92, 0x3C));
        }
    }

    // 9. Top-Right 3D Orientation Gizmo
    let gizmo_c = pos2(rect.right() - 38.0_f32, rect.top() + 42.0_f32);
    painter.circle_filled(gizmo_c, 26.0_f32, Color32::from_rgba_unmultiplied(0x0B, 0x12, 0x20, 190));
    painter.circle_stroke(gizmo_c, 26.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));
    for (dir, lbl, col) in [
        ([1.0, 0.0, 0.0], "N", C_X),
        ([0.0, 1.0, 0.0], "E", C_Y),
        ([0.0, 0.0, 1.0], "Z", C_Z),
    ] {
        let tip = cam.project_dir(dir, gizmo_c, 18.0_f32);
        painter.line_segment([gizmo_c, tip], Stroke::new(1.8_f32, col));
        painter.text(tip, Align2::CENTER_CENTER, lbl, FontId::monospace(9.0), col);
    }

    // 10. Overlay Readout & Controls Hint
    let v = state.vel_ned_mps;
    let info_line = format!(
        "POS: X={:+5.2}m  Y={:+5.2}m  Z={:+5.2}m  |  VEL: Vx={:+5.2}  Vy={:+5.2}  Vz={:+5.2} m/s",
        p[0], p[1], p[2], v[0], v[1], v[2]
    );
    painter.text(
        pos2(rect.left() + 10.0, rect.top() + 10.0),
        Align2::LEFT_TOP,
        info_line,
        FontId::monospace(10.5),
        Color32::from_rgb(0xE2, 0xE8, 0xF0),
    );
    painter.text(
        pos2(rect.left() + 10.0, rect.bottom() - 8.0),
        Align2::LEFT_BOTTOM,
        "Drag: Orbit | Scroll: Zoom | Double-Click: Reset ISO",
        FontId::monospace(9.5),
        Color32::from_rgb(0x64, 0x74, 0x8B),
    );
}

pub fn render_pos_view(ui: &mut Ui, state: &FlightState, view: &mut PosViewState) {
    // 1. Top Toolbar
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("3D POSITION & VELOCITY TRACKER")
                .font(FontId::monospace(12.5))
                .color(C_Z)
                .strong(),
        );
        ui.add_space(10.0);

        let (pos_txt, pos_col) = if state.pos_valid {
            ("POS: LOCKED", C_Y)
        } else {
            ("POS: WAIT", Color32::from_rgb(0x94, 0xA3, 0xB8))
        };
        ui.label(RichText::new(pos_txt).font(FontId::monospace(10.5)).color(pos_col));
        ui.add_space(6.0);

        let flow_txt = if state.flow_valid {
            format!("FLOW Q:{} D:{:.2}m", state.flow_quality, state.flow_dist_m)
        } else {
            "FLOW: N/A".to_string()
        };
        let flow_col = if state.flow_valid { C_Z } else { Color32::from_rgb(0x64, 0x74, 0x8B) };
        ui.label(RichText::new(flow_txt).font(FontId::monospace(10.5)).color(flow_col));

        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if ui.button("Clear Trail").clicked() {
                view.trail.clear();
            }
            if ui.button("SIDE").on_hover_text("Side elevation view (East-Height)").clicked() {
                view.cam_yaw_deg = -90.0;
                view.cam_pitch_deg = 8.0;
                view.cam_zoom = 1.0;
            }
            if ui.button("TOP").on_hover_text("Top-down map view (North UP, East RIGHT)").clicked() {
                view.cam_yaw_deg = -90.0;
                view.cam_pitch_deg = 88.0;
                view.cam_zoom = 1.1;
            }
            if ui.button("ISO").on_hover_text("3D Isometric view").clicked() {
                view.cam_yaw_deg = DEFAULT_CAM_AZ_DEG;
                view.cam_pitch_deg = DEFAULT_CAM_EL_DEG;
                view.cam_zoom = 1.0;
            }
            let pause_lbl = if view.paused { "Resume" } else { "Pause" };
            if ui.button(pause_lbl).clicked() {
                view.paused = !view.paused;
            }
            for &w in &[60.0_f64, 20.0_f64, 10.0_f64] {
                let selected = (view.window_s - w).abs() < 0.1;
                if ui.selectable_label(selected, format!("{:.0}s", w)).clicked() {
                    view.window_s = w;
                }
            }
        });
    });

    ui.add_space(6.0);

    // 2. 50/50 Split: Left = 3D Viewport, Right = Position + Velocity Plots
    let avail = ui.available_size();
    let gap = 8.0_f32;
    let left_w = ((avail.x - gap) * 0.5_f32).max(200.0_f32);
    let right_w = (avail.x - gap - left_w).max(200.0_f32);
    let full_h = avail.y.max(240.0_f32);

    ui.horizontal(|ui| {
        // Left Column: 3D UAV Motion
        let (vp_rect, _) = ui.allocate_exact_size(vec2(left_w, full_h), Sense::hover());
        render_3d_viewport(ui, vp_rect, state, view);

        ui.add_space(gap);

        // Right Column: Stacked Real-Time Plots
        ui.allocate_ui_with_layout(
            vec2(right_w, full_h),
            egui::Layout::top_down(egui::Align::Min),
            |ui| {
                let plot_h = ((full_h - 10.0_f32) * 0.5_f32).max(110.0_f32);
                let t_now = view.history.back().map(|s| s.t).unwrap_or(0.0);
                let t_min = (t_now - view.window_s).max(0.0);

                // Top Plot: Position X, Y, Z (m)
                let pts_x: PlotPoints = view.history.iter().map(|s| [s.t, s.pos[0] as f64]).collect();
                let pts_y: PlotPoints = view.history.iter().map(|s| [s.t, s.pos[1] as f64]).collect();
                let pts_z: PlotPoints = view.history.iter().map(|s| [s.t, s.pos[2] as f64]).collect();

                Plot::new("pos_xyz_plot")
                    .height(plot_h)
                    .width(right_w)
                    .legend(Legend::default())
                    .allow_scroll(false)
                    .allow_drag(false)
                    .x_axis_label("Time (s)")
                    .y_axis_label("Position (m)")
                    .include_x(t_min)
                    .include_x(t_now.max(view.window_s))
                    .show(ui, |plot_ui| {
                        plot_ui.line(Line::new(pts_x).name("X North (m)").color(C_X).width(1.8_f32));
                        plot_ui.line(Line::new(pts_y).name("Y East (m)").color(C_Y).width(1.8_f32));
                        plot_ui.line(Line::new(pts_z).name("Z Height (m)").color(C_Z).width(1.8_f32));
                    });

                ui.add_space(6.0);

                // Bottom Plot: Velocity Vx, Vy, Vz (m/s)
                let pts_vx: PlotPoints = view.history.iter().map(|s| [s.t, s.vel[0] as f64]).collect();
                let pts_vy: PlotPoints = view.history.iter().map(|s| [s.t, s.vel[1] as f64]).collect();
                let pts_vz: PlotPoints = view.history.iter().map(|s| [s.t, s.vel[2] as f64]).collect();

                Plot::new("vel_xyz_plot")
                    .height(plot_h)
                    .width(right_w)
                    .legend(Legend::default())
                    .allow_scroll(false)
                    .allow_drag(false)
                    .x_axis_label("Time (s)")
                    .y_axis_label("Velocity (m/s)")
                    .include_x(t_min)
                    .include_x(t_now.max(view.window_s))
                    .show(ui, |plot_ui| {
                        plot_ui.line(Line::new(pts_vx).name("Vx North (m/s)").color(C_VX).width(1.8_f32));
                        plot_ui.line(Line::new(pts_vy).name("Vy East (m/s)").color(C_VY).width(1.8_f32));
                        plot_ui.line(Line::new(pts_vz).name("Vz Climb (m/s)").color(C_VZ).width(1.8_f32));
                    });
            },
        );
    });
}
