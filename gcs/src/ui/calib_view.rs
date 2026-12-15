use crate::state::FlightState;
use crossbeam_channel::Sender;
use egui::{pos2, vec2, Align2, Color32, FontId, Rect, RichText, Stroke, Ui};

#[derive(Debug, Clone)]
pub struct CalibViewState {
    pub active_subtab: usize, // 0 = Compass (PX4 6-Side), 1 = Accel (PX4 6-Side), 2 = Pre-Flight

    // PX4-Style Compass Calibration
    pub mag_active: bool,
    pub mag_samples: Vec<[f32; 3]>,
    pub mag_side_uv: [Vec<[f32; 2]>; 6],
    pub mag_side_counts: [usize; 6],
    pub mag_active_side: Option<usize>,
    pub mag_hold_side: Option<usize>,
    pub mag_hold_frames: usize,
    pub mag_hold_since: Option<std::time::Instant>,
    pub mag_result: Option<(f32, f32, f32, f32, f32)>, // (xoff, yoff, zoff, radius, rms_err)
    pub mag_status_msg: String,

    // PX4-Style Accelerometer 6-Point Auto-Detect Calibration
    pub acc_active: bool,
    pub acc_active_side: Option<usize>,
    pub acc_still_window: Vec<[f32; 3]>,
    pub acc_still_since: Option<std::time::Instant>,
    pub acc_sample_buf: Vec<[f32; 3]>,
    pub acc_poses: [Option<[f32; 3]>; 6],
    pub acc_result: Option<([f32; 3], [f32; 3])>, // (bias[3], scale[3])
    pub acc_status_msg: String,

    // PX4-Style Gyroscope Stillness Calibration
    pub gyro_status_msg: String,

    // Prop-off Bench Test Interactive Checklist
    pub chk_props_removed: bool,
    pub chk_motor_dir: bool,
    pub chk_tilt_comp: bool,
    pub chk_kill_switch: bool,
}

impl Default for CalibViewState {
    fn default() -> Self {
        Self {
            active_subtab: 0,
            mag_active: false,
            mag_samples: Vec::with_capacity(600),
            mag_side_uv: Default::default(),
            mag_side_counts: [0; 6],
            mag_active_side: None,
            mag_hold_side: None,
            mag_hold_frames: 0,
            mag_hold_since: None,
            mag_result: None,
            mag_status_msg: "Click 'Start PX4 Compass Calibration', then rotate Pixhawk 360° on each of the 6 sides.".to_string(),
            acc_active: false,
            acc_active_side: None,
            acc_still_window: Vec::with_capacity(24),
            acc_still_since: None,
            acc_sample_buf: Vec::with_capacity(64),
            acc_poses: [None; 6],
            acc_result: None,
            acc_status_msg: "Click 'Start PX4 Accel Calibration', then hold the board still in each of the 6 orientations (any order).".to_string(),
            gyro_status_msg: "Place aircraft completely still on a flat surface, then click Start.".to_string(),
            chk_props_removed: false,
            chk_motor_dir: false,
            chk_tilt_comp: false,
            chk_kill_switch: false,
        }
    }
}

const ORIENTATION_NAMES: [&str; 6] = [
    "1. LEVEL (Top Up)",
    "2. UPSIDE DOWN",
    "3. NOSE DOWN",
    "4. TAIL DOWN",
    "5. LEFT SIDE",
    "6. RIGHT SIDE",
];

const MAG_SECTORS_REQUIRED: usize = 10; // >= 10/12 sectors (300°+ rotation per side)
const MAG_MIN_POINTS_PER_SIDE: usize = 60;
const MAG_MIN_SPAN_GAUSS: f32 = 0.20;
const MAG_SETTLE_TIME_SECS: f32 = 0.50; // PX4-style 0.5s orientation settle before sampling
const ACC_SETTLE_TIME_SECS: f32 = 1.00; // PX4-style 1.0s stillness settle before sampling
const ACC_SAMPLES_PER_SIDE: usize = 80;

/// Auto-detects which of the 6 orthogonal orientations the Pixhawk is currently held in,
/// matching PX4 Commander orientation detection logic.
pub fn detect_orientation(accel: [f32; 3]) -> Option<usize> {
    let thresh = 7.8_f32;
    if accel[2] < -thresh {
        Some(0) // LEVEL (Top Up: Z ~ -9.81)
    } else if accel[2] > thresh {
        Some(1) // UPSIDE DOWN (Z ~ +9.81)
    } else if accel[1] < -thresh {
        Some(2) // NOSE DOWN (Y_raw ~ -9.81)
    } else if accel[1] > thresh {
        Some(3) // TAIL DOWN (Y_raw ~ +9.81)
    } else if accel[0] < -thresh {
        Some(4) // LEFT SIDE (X_raw ~ -9.81)
    } else if accel[0] > thresh {
        Some(5) // RIGHT SIDE (X_raw ~ +9.81)
    } else {
        None
    }
}

/// Projects 3D Body-FRD mag vector onto the plane perpendicular to gravity for the given side.
/// Note: accel_m_s2 is in MPU-6000 raw frame (Y_raw = +X_body, X_raw = -Y_body, Z_raw = +Z_body).
fn project_mag_for_side(mag: [f32; 3], side: usize) -> [f32; 2] {
    match side {
        0 | 1 => [mag[0], mag[1]], // Gravity along Z_body (Z_raw) -> rotate in XY_body
        2 | 3 => [mag[1], mag[2]], // Gravity along X_body (Y_raw) -> rotate in YZ_body
        _     => [mag[0], mag[2]], // Gravity along Y_body (X_raw) -> rotate in XZ_body
    }
}

/// Evaluates PX4-style 360° angular sector coverage for a single side.
/// Returns (covered_sectors_out_of_12, progress_0_to_1, is_done).
fn evaluate_mag_side_coverage(uv_pts: &[[f32; 2]]) -> (usize, f32, bool) {
    if uv_pts.len() < 4 {
        return (0, 0.0, false);
    }

    let mut u_min = f32::MAX;
    let mut u_max = f32::MIN;
    let mut v_min = f32::MAX;
    let mut v_max = f32::MIN;
    for p in uv_pts {
        if p[0] < u_min { u_min = p[0]; }
        if p[0] > u_max { u_max = p[0]; }
        if p[1] < v_min { v_min = p[1]; }
        if p[1] > v_max { v_max = p[1]; }
    }

    let u_span = u_max - u_min;
    let v_span = v_max - v_min;
    if u_span < 0.05 || v_span < 0.05 {
        return (1, 0.08, false);
    }

    let u_mid = 0.5 * (u_min + u_max);
    let v_mid = 0.5 * (v_min + v_max);
    let mut sectors = [false; 12];
    for p in uv_pts {
        let ang = (p[1] - v_mid).atan2(p[0] - u_mid); // [-pi, pi]
        let norm = (ang + std::f32::consts::PI) / (2.0 * std::f32::consts::PI);
        let idx = ((norm * 12.0).floor() as usize).min(11);
        sectors[idx] = true;
    }

    let covered = sectors.iter().filter(|&&s| s).count();
    let span_ok = u_span >= MAG_MIN_SPAN_GAUSS && v_span >= MAG_MIN_SPAN_GAUSS;
    let pts_ok = uv_pts.len() >= MAG_MIN_POINTS_PER_SIDE;
    let done = span_ok && pts_ok && covered >= MAG_SECTORS_REQUIRED;

    let mut prog = (covered as f32) / (MAG_SECTORS_REQUIRED as f32);
    if !done {
        prog = prog.min(0.92);
    }
    (covered, prog.clamp(0.0, 1.0), done)
}

/// Checks if the board is held stationary based on peak-to-peak spread in the sliding window.
fn is_board_still(window: &[[f32; 3]]) -> bool {
    if window.len() < 15 {
        return false;
    }
    for axis in 0..3 {
        let mut min_v = f32::MAX;
        let mut max_v = f32::MIN;
        for s in window {
            if s[axis] < min_v { min_v = s[axis]; }
            if s[axis] > max_v { max_v = s[axis]; }
        }
        if (max_v - min_v) > 0.85_f32 {
            return false;
        }
    }
    true
}

/// PX4 Pre-Calibration Gate: ensures total acceleration magnitude is near 1g [8.2, 11.4] m/s²
/// (rejects shocks, linear acceleration, or shaking before accepting samples).
fn is_gravity_norm_valid(accel: [f32; 3]) -> bool {
    let norm = (accel[0] * accel[0] + accel[1] * accel[1] + accel[2] * accel[2]).sqrt();
    norm >= 8.2_f32 && norm <= 11.4_f32
}

/// PX4 Pre-Calibration Gate for Magnetometer: checks Earth-field bounds [0.12, 1.50] G
/// and rejects sudden magnetic spikes (> 0.20 G norm jump vs previous sample).
fn is_mag_interference_free(cur: [f32; 3], prev: Option<[f32; 3]>) -> bool {
    let norm = (cur[0] * cur[0] + cur[1] * cur[1] + cur[2] * cur[2]).sqrt();
    if norm < 0.12_f32 || norm > 1.50_f32 {
        return false;
    }
    if let Some(p) = prev {
        let prev_norm = (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt();
        if (norm - prev_norm).abs() > 0.20_f32 {
            return false;
        }
    }
    true
}

/// Kasa 4x4 Spherical Least-Squares Solver for Magnetometer Hard-Iron Offset Calibration.
pub fn solve_kasa_sphere(samples: &[[f32; 3]]) -> Option<(f32, f32, f32, f32, f32)> {
    if samples.len() < 12 {
        return None;
    }

    let mut ata = [[0.0_f64; 4]; 4];
    let mut atb = [0.0_f64; 4];

    for s in samples {
        let x = s[0] as f64;
        let y = s[1] as f64;
        let z = s[2] as f64;
        let row = [x, y, z, 1.0];
        let b = x * x + y * y + z * z;

        for i in 0..4 {
            atb[i] += row[i] * b;
            for j in 0..4 {
                ata[i][j] += row[i] * row[j];
            }
        }
    }

    let mut m = [[0.0_f64; 5]; 4];
    for i in 0..4 {
        for j in 0..4 {
            m[i][j] = ata[i][j];
        }
        m[i][4] = atb[i];
    }

    for i in 0..4 {
        let mut max_row = i;
        let mut max_val = m[i][i].abs();
        for k in (i + 1)..4 {
            if m[k][i].abs() > max_val {
                max_val = m[k][i].abs();
                max_row = k;
            }
        }
        if max_val < 1e-10 {
            return None;
        }
        if max_row != i {
            m.swap(i, max_row);
        }

        let pivot = m[i][i];
        for j in i..5 {
            m[i][j] /= pivot;
        }
        for k in 0..4 {
            if k != i {
                let factor = m[k][i];
                for j in i..5 {
                    m[k][j] -= factor * m[i][j];
                }
            }
        }
    }

    let x0 = m[0][4] * 0.5;
    let y0 = m[1][4] * 0.5;
    let z0 = m[2][4] * 0.5;
    let g = m[3][4];
    let r2 = g + x0 * x0 + y0 * y0 + z0 * z0;
    if r2 <= 0.0 {
        return None;
    }
    let radius = r2.sqrt();

    let mut sq_err = 0.0_f64;
    for s in samples {
        let dx = (s[0] as f64) - x0;
        let dy = (s[1] as f64) - y0;
        let dz = (s[2] as f64) - z0;
        let dist = (dx * dx + dy * dy + dz * dz).sqrt();
        let err = dist - radius;
        sq_err += err * err;
    }
    let rms = (sq_err / (samples.len() as f64)).sqrt();

    Some((x0 as f32, y0 as f32, z0 as f32, radius as f32, rms as f32))
}

fn finish_and_save_mag(calib: &mut CalibViewState, tx_cmd: &Sender<String>) {
    calib.mag_active = false;
    if let Some((x0, y0, z0, radius, rms)) = solve_kasa_sphere(&calib.mag_samples) {
        if radius < 0.15 || radius > 0.85 || rms > 0.06 {
            calib.mag_status_msg = format!(
                "❌ Calibration rejected (bad sphere fit: R={:.3} G, RMS={:.4} G). Rotate all 6 sides away from metal.",
                radius, rms
            );
            return;
        }
        calib.mag_result = Some((x0, y0, z0, radius, rms));
        let _ = tx_cmd.send(format!("param_set CAL_MAG0_XOFF {:.4}\r\n", x0));
        let _ = tx_cmd.send(format!("param_set CAL_MAG0_YOFF {:.4}\r\n", y0));
        let _ = tx_cmd.send(format!("param_set CAL_MAG0_ZOFF {:.4}\r\n", z0));
        let _ = tx_cmd.send("param_save\r\n".to_string());
        calib.mag_status_msg = format!(
            "✅ Calibration Complete & Saved to FRAM! Offsets: [{:+.3}, {:+.3}, {:+.3}] G (RMS={:.4} G)",
            x0, y0, z0, rms
        );
    } else {
        calib.mag_status_msg = "❌ Calibration failed: Need more 3D spatial rotation points.".to_string();
    }
}

fn finish_and_save_accel(calib: &mut CalibViewState, tx_cmd: &Sender<String>) {
    calib.acc_active = false;
    let p_up = calib.acc_poses[0].unwrap();
    let p_dn = calib.acc_poses[1].unwrap();
    let p_nd = calib.acc_poses[2].unwrap();
    let p_td = calib.acc_poses[3].unwrap();
    let p_ld = calib.acc_poses[4].unwrap();
    let p_rd = calib.acc_poses[5].unwrap();

    let z_off = (p_up[2] + p_dn[2]) * 0.5;
    let y_off = (p_nd[1] + p_td[1]) * 0.5;
    let x_off = (p_ld[0] + p_rd[0]) * 0.5;

    let two_g = 2.0 * 9.80665;
    let z_scale = two_g / (p_dn[2] - p_up[2]).abs().max(1.0);
    let y_scale = two_g / (p_td[1] - p_nd[1]).abs().max(1.0);
    let x_scale = two_g / (p_ld[0] - p_rd[0]).abs().max(1.0);

    calib.acc_result = Some(([x_off, y_off, z_off], [x_scale, y_scale, z_scale]));
    let _ = tx_cmd.send(format!("param_set CAL_ACC0_XOFF {:.4}\r\n", x_off));
    let _ = tx_cmd.send(format!("param_set CAL_ACC0_YOFF {:.4}\r\n", y_off));
    let _ = tx_cmd.send(format!("param_set CAL_ACC0_ZOFF {:.4}\r\n", z_off));
    let _ = tx_cmd.send(format!("param_set CAL_ACC0_XSCALE {:.4}\r\n", x_scale));
    let _ = tx_cmd.send(format!("param_set CAL_ACC0_YSCALE {:.4}\r\n", y_scale));
    let _ = tx_cmd.send(format!("param_set CAL_ACC0_ZSCALE {:.4}\r\n", z_scale));
    let _ = tx_cmd.send("param_save\r\n".to_string());
    calib.acc_status_msg = format!(
        "✅ 6-Point Accel Calibration Complete & Saved to FRAM! Bias=[{:+.3}, {:+.3}, {:+.3}] m/s²",
        x_off, y_off, z_off
    );
}

pub fn render_calib_view(
    ui: &mut Ui,
    state: &FlightState,
    calib: &mut CalibViewState,
    tx_cmd: &Sender<String>,
) {
    // 1. PX4-Style Compass State Machine Update (Requires 360° angular sector coverage per side)
    if calib.mag_active && state.connected {
        let grav_ok = is_gravity_norm_valid(state.accel_m_s2);
        let detected = if grav_ok { detect_orientation(state.accel_m_s2) } else { None };
        calib.mag_active_side = detected;

        if detected.is_some() && detected == calib.mag_hold_side {
            calib.mag_hold_frames = calib.mag_hold_frames.saturating_add(1);
            if calib.mag_hold_since.is_none() {
                calib.mag_hold_since = Some(std::time::Instant::now());
            }
        } else {
            calib.mag_hold_side = detected;
            calib.mag_hold_frames = if detected.is_some() { 1 } else { 0 };
            calib.mag_hold_since = if detected.is_some() { Some(std::time::Instant::now()) } else { None };
        }

        let hold_elapsed = calib.mag_hold_since.map(|t| t.elapsed().as_secs_f32()).unwrap_or(0.0);
        let stable_side = if hold_elapsed >= MAG_SETTLE_TIME_SECS { detected } else { None };

        let cur = state.mag_gauss;
        let mag_ok = is_mag_interference_free(cur, calib.mag_samples.last().copied());
        if let Some(side) = stable_side {
            if mag_ok {
                let should_add_3d = if let Some(last) = calib.mag_samples.last() {
                    let dx = cur[0] - last[0];
                    let dy = cur[1] - last[1];
                    let dz = cur[2] - last[2];
                    (dx * dx + dy * dy + dz * dz).sqrt() > 0.02
                } else {
                    true
                };

                if should_add_3d && calib.mag_samples.len() < 1200 {
                    calib.mag_samples.push(cur);
                }

                let uv = project_mag_for_side(cur, side);
                let should_add_uv = if let Some(last_uv) = calib.mag_side_uv[side].last() {
                    let du = uv[0] - last_uv[0];
                    let dv = uv[1] - last_uv[1];
                    (du * du + dv * dv).sqrt() > 0.015
                } else {
                    true
                };
                if should_add_uv && calib.mag_side_uv[side].len() < 240 {
                    calib.mag_side_uv[side].push(uv);
                }
            } else {
                calib.mag_status_msg = format!(
                    "⚠ {} — Magnetic interference / spike detected! Move away from metal.",
                    ORIENTATION_NAMES[side]
                );
            }

            if mag_ok {
                let (sectors, _prog, side_done) = evaluate_mag_side_coverage(&calib.mag_side_uv[side]);
                calib.mag_side_counts[side] = sectors;
                if side_done {
                    calib.mag_status_msg = format!(
                        "✅ {} Complete! Flip to another uncompleted orientation.",
                        ORIENTATION_NAMES[side]
                    );
                } else {
                    calib.mag_status_msg = format!(
                        "Detected: {} — Slowly rotate 360° around this axis ({}/{} sectors, {} pts)",
                        ORIENTATION_NAMES[side], sectors, MAG_SECTORS_REQUIRED, calib.mag_side_uv[side].len()
                    );
                }
            }
        } else if !grav_ok {
            calib.mag_status_msg = "⚠ Excessive linear motion / shock detected! Rotate smoothly.".to_string();
        } else if let Some(side) = detected {
            calib.mag_status_msg = format!(
                "Stabilizing {} ({:.1}s / {:.1}s) — Hold orientation steady...",
                ORIENTATION_NAMES[side], hold_elapsed, MAG_SETTLE_TIME_SECS
            );
        } else {
            calib.mag_status_msg = "Hold Pixhawk on one of the 6 orthogonal sides and rotate 360°.".to_string();
        }

        // Auto-finish only when ALL 6 sides have achieved >= 300° rotation coverage
        let all_done = (0..6).all(|i| evaluate_mag_side_coverage(&calib.mag_side_uv[i]).2);
        if all_done {
            finish_and_save_mag(calib, tx_cmd);
        }
    }

    // 2. PX4-Style Accelerometer 6-Side Auto-Detect & Stillness State Machine
    if calib.acc_active && state.connected {
        let detected = detect_orientation(state.accel_m_s2);
        calib.acc_still_window.push(state.accel_m_s2);
        if calib.acc_still_window.len() > 20 {
            calib.acc_still_window.remove(0);
        }

        if let Some(side) = detected {
            if calib.acc_poses[side].is_some() {
                calib.acc_active_side = None;
                calib.acc_still_since = None;
                calib.acc_sample_buf.clear();
                calib.acc_status_msg = format!("{} already captured. Move to a pending orientation.", ORIENTATION_NAMES[side]);
            } else if is_board_still(&calib.acc_still_window) && is_gravity_norm_valid(state.accel_m_s2) {
                if calib.acc_active_side != Some(side) {
                    calib.acc_sample_buf.clear();
                    calib.acc_active_side = Some(side);
                    calib.acc_still_since = Some(std::time::Instant::now());
                } else if calib.acc_still_since.is_none() {
                    calib.acc_still_since = Some(std::time::Instant::now());
                }

                let still_elapsed = calib.acc_still_since.map(|t| t.elapsed().as_secs_f32()).unwrap_or(0.0);
                if still_elapsed < ACC_SETTLE_TIME_SECS {
                    calib.acc_sample_buf.clear();
                    calib.acc_status_msg = format!(
                        "Settling {} ({:.1}s / {:.1}s) — Keep completely still...",
                        ORIENTATION_NAMES[side], still_elapsed, ACC_SETTLE_TIME_SECS
                    );
                } else {
                    calib.acc_sample_buf.push(state.accel_m_s2);
                    calib.acc_status_msg = format!(
                        "Hold Still! Sampling {} ({}/{})...",
                        ORIENTATION_NAMES[side], calib.acc_sample_buf.len(), ACC_SAMPLES_PER_SIDE
                    );

                    if calib.acc_sample_buf.len() >= ACC_SAMPLES_PER_SIDE {
                        let n = calib.acc_sample_buf.len() as f32;
                        let mut avg = [0.0_f32; 3];
                        for s in &calib.acc_sample_buf {
                            avg[0] += s[0];
                            avg[1] += s[1];
                            avg[2] += s[2];
                        }
                        calib.acc_poses[side] = Some([avg[0] / n, avg[1] / n, avg[2] / n]);
                        calib.acc_sample_buf.clear();
                        calib.acc_active_side = None;
                        calib.acc_still_since = None;
                        calib.acc_status_msg = format!("✅ {} Captured! Place on next orientation.", ORIENTATION_NAMES[side]);

                        if calib.acc_poses.iter().all(|p| p.is_some()) {
                            finish_and_save_accel(calib, tx_cmd);
                        }
                    }
                }
            } else {
                calib.acc_active_side = Some(side);
                calib.acc_still_since = None;
                calib.acc_sample_buf.clear();
                calib.acc_status_msg = format!("Detected {} — Movement detected! Hold still...", ORIENTATION_NAMES[side]);
            }
        } else {
            calib.acc_active_side = None;
            calib.acc_still_since = None;
            calib.acc_sample_buf.clear();
            calib.acc_status_msg = "Rotate board to one of the 6 flat/orthogonal orientations and hold still.".to_string();
        }
    }

    // 3. Top Header & Sub-Tab Selector
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("PX4-STYLE SENSOR CALIBRATION & PRE-FLIGHT")
                .monospace()
                .size(14.0_f32)
                .strong()
                .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
        );
        ui.add_space(16.0_f32);

        let subtabs = [
            (0, "🧭 Compass (PX4 6-Side)"),
            (1, "📐 Accel (PX4 6-Point)"),
            (3, "🌀 Gyro (PX4 Stillness)"),
            (2, "✅ Pre-Flight & Bench Test"),
        ];
        for (idx, label) in subtabs {
            let active = calib.active_subtab == idx;
            let btn = egui::Button::new(
                RichText::new(label)
                    .monospace()
                    .size(11.0_f32)
                    .strong()
                    .color(if active { Color32::from_rgb(0x0B, 0x0F, 0x19) } else { Color32::from_rgb(0x94, 0xA3, 0xB8) }),
            )
            .fill(if active { Color32::from_rgb(0x38, 0xBD, 0xF8) } else { Color32::from_rgb(0x13, 0x1C, 0x2E) })
            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)))
            .rounding(4.0_f32);

            if ui.add(btn).clicked() {
                calib.active_subtab = idx;
            }
            ui.add_space(4.0_f32);
        }
    });

    ui.add_space(8.0_f32);
    ui.separator();
    ui.add_space(8.0_f32);

    match calib.active_subtab {
        0 => render_compass_wizard(ui, state, calib, tx_cmd),
        1 => render_accel_wizard(ui, state, calib, tx_cmd),
        3 => render_gyro_wizard(ui, state, calib, tx_cmd),
        _ => render_preflight_checklist(ui, state, calib),
    }
}

fn draw_orientation_grid(
    ui: &mut Ui,
    progress: [f32; 6], // 0.0..1.0
    active_side: Option<usize>,
    done_flags: [bool; 6],
) {
    for row in 0..2 {
        ui.horizontal(|ui| {
            for col in 0..3 {
                let idx = row * 3 + col;
                let is_done = done_flags[idx];
                let is_active = active_side == Some(idx);
                let pct = progress[idx].clamp(0.0, 1.0);

                let (bg, border, fg, status_txt) = if is_done {
                    (
                        Color32::from_rgb(0x06, 0x2E, 0x20),
                        Color32::from_rgb(0x10, 0xB9, 0x81),
                        Color32::from_rgb(0x34, 0xD3, 0x99),
                        "✅ DONE".to_string(),
                    )
                } else if is_active {
                    (
                        Color32::from_rgb(0x2D, 0x1B, 0x00),
                        Color32::from_rgb(0xF5, 0x9E, 0x0B),
                        Color32::from_rgb(0xFB, 0xBF, 0x24),
                        format!("⏳ {:.0}%", pct * 100.0),
                    )
                } else {
                    (
                        Color32::from_rgb(0x0F, 0x17, 0x2A),
                        Color32::from_rgb(0x33, 0x41, 0x55),
                        Color32::from_rgb(0x94, 0xA3, 0xB8),
                        if pct > 0.0 { format!("{:.0}%", pct * 100.0) } else { "○ WAITING".to_string() },
                    )
                };

                let (tile_rect, _) = ui.allocate_exact_size(vec2(145.0_f32, 54.0_f32), egui::Sense::hover());
                ui.painter().rect_filled(tile_rect, 5.0_f32, bg);
                ui.painter().rect_stroke(tile_rect, 5.0_f32, Stroke::new(if is_active { 1.8_f32 } else { 1.0_f32 }, border));

                // Progress bar at bottom of tile
                if pct > 0.0 {
                    let bar_w = (tile_rect.width() - 8.0) * pct;
                    let bar_rect = Rect::from_min_size(
                        pos2(tile_rect.left() + 4.0, tile_rect.bottom() - 7.0),
                        vec2(bar_w, 3.5),
                    );
                    ui.painter().rect_filled(bar_rect, 1.5, border);
                }

                ui.painter().text(
                    pos2(tile_rect.center().x, tile_rect.top() + 16.0),
                    Align2::CENTER_CENTER,
                    ORIENTATION_NAMES[idx],
                    FontId::monospace(9.5_f32),
                    Color32::from_rgb(0xE2, 0xE8, 0xF0),
                );
                ui.painter().text(
                    pos2(tile_rect.center().x, tile_rect.top() + 34.0),
                    Align2::CENTER_CENTER,
                    status_txt,
                    FontId::monospace(10.0_f32),
                    fg,
                );
                ui.add_space(4.0_f32);
            }
        });
        ui.add_space(4.0_f32);
    }
}

fn render_compass_wizard(
    ui: &mut Ui,
    state: &FlightState,
    calib: &mut CalibViewState,
    tx_cmd: &Sender<String>,
) {
    ui.columns(2, |cols| {
        // LEFT COLUMN: Interactive 3D Sphere Point Cloud
        cols[0].group(|ui| {
            ui.label(
                RichText::new("3D MAGNETIC SPHERE COVERAGE")
                    .monospace()
                    .size(11.0_f32)
                    .strong()
                    .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
            );

            let (resp, painter) = ui.allocate_painter(vec2(ui.available_width(), 330.0_f32), egui::Sense::hover());
            let rect = resp.rect;
            painter.rect_filled(rect, 6.0_f32, Color32::from_rgb(0x08, 0x0B, 0x11));
            painter.rect_stroke(rect, 6.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));
            let painter = painter.with_clip_rect(rect);

            let center = rect.center();
            let (ox, oy, oz) = if let Some((x0, y0, z0, _, _)) = calib.mag_result {
                (x0, y0, z0)
            } else if calib.mag_samples.len() >= 2 {
                let (mut min_x, mut max_x) = (f32::MAX, f32::MIN);
                let (mut min_y, mut max_y) = (f32::MAX, f32::MIN);
                let (mut min_z, mut max_z) = (f32::MAX, f32::MIN);
                for s in &calib.mag_samples {
                    min_x = min_x.min(s[0]); max_x = max_x.max(s[0]);
                    min_y = min_y.min(s[1]); max_y = max_y.max(s[1]);
                    min_z = min_z.min(s[2]); max_z = max_z.max(s[2]);
                }
                (0.5_f32 * (min_x + max_x), 0.5_f32 * (min_y + max_y), 0.5_f32 * (min_z + max_z))
            } else {
                (state.mag_gauss[0], state.mag_gauss[1], state.mag_gauss[2])
            };

            let mut max_r = 0.50_f32;
            for s in &calib.mag_samples {
                let dx = s[0] - ox;
                let dy = s[1] - oy;
                let dz = s[2] - oz;
                let r = (dx * dx + dy * dy + dz * dz).sqrt();
                if r > max_r {
                    max_r = r;
                }
            }
            let cur_dx = state.mag_gauss[0] - ox;
            let cur_dy = state.mag_gauss[1] - oy;
            let cur_dz = state.mag_gauss[2] - oz;
            let cur_r = (cur_dx * cur_dx + cur_dy * cur_dy + cur_dz * cur_dz).sqrt();
            if cur_r > max_r {
                max_r = cur_r;
            }

            let r_sphere = calib.mag_result.map(|(_, _, _, r, _)| r.clamp(0.25, 0.95)).unwrap_or(0.50_f32);
            let max_px = (rect.height().min(rect.width()) * 0.5_f32 - 28.0_f32).max(60.0_f32);
            let scale_px = (max_px / max_r.max(r_sphere)).min(190.0_f32);

            let rot = (ui.input(|i| i.time) * 0.4) as f32;
            let (cos_r, sin_r) = (rot.cos(), rot.sin());
            let project_sphere = |x: f32, y: f32, z: f32| -> (egui::Pos2, f32) {
                let xr = x * cos_r - y * sin_r;
                let yr = x * sin_r + y * cos_r;
                let px = center.x + xr * scale_px;
                let py = center.y + (z * 0.85 + yr * 0.35) * scale_px;
                (pos2(px, py), yr)
            };

            // 3D Wireframe Latitude & Longitude Sphere Mesh
            let mesh_stroke = Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 36));
            for &lat_deg in &[-45.0_f32, 0.0_f32, 45.0_f32] {
                let lat = lat_deg.to_radians();
                let z_l = r_sphere * lat.sin();
                let r_l = r_sphere * lat.cos();
                let mut pts = Vec::with_capacity(37);
                for k in 0..=36 {
                    let a = (k as f32 / 36.0) * std::f32::consts::TAU;
                    let (p, _) = project_sphere(r_l * a.cos(), r_l * a.sin(), z_l);
                    pts.push(p);
                }
                painter.add(egui::Shape::line(pts, mesh_stroke));
            }
            for lon_idx in 0..4 {
                let lon = (lon_idx as f32) * std::f32::consts::FRAC_PI_4;
                let (cl, sl) = (lon.cos(), lon.sin());
                let mut pts = Vec::with_capacity(37);
                for k in 0..=36 {
                    let a = (k as f32 / 36.0) * std::f32::consts::TAU;
                    let (p, _) = project_sphere(r_sphere * a.cos() * cl, r_sphere * a.cos() * sl, r_sphere * a.sin());
                    pts.push(p);
                }
                painter.add(egui::Shape::line(pts, mesh_stroke));
            }

            painter.circle_stroke(center, r_sphere * scale_px, Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x38, 0xBD, 0xF8, 65)));
            painter.line_segment(
                [pos2(center.x - 110.0, center.y), pos2(center.x + 110.0, center.y)],
                Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x33, 0x41, 0x55, 100)),
            );
            painter.line_segment(
                [pos2(center.x, center.y - 110.0), pos2(center.x, center.y + 110.0)],
                Stroke::new(1.0_f32, Color32::from_rgba_unmultiplied(0x33, 0x41, 0x55, 100)),
            );

            // Depth-shaded 3D sample point cloud (back points dim/small, front points bright/larger)
            for s in &calib.mag_samples {
                let (p, yr) = project_sphere(s[0] - ox, s[1] - oy, s[2] - oz);
                let depth_t = ((yr + 0.6) / 1.2).clamp(0.0, 1.0);
                let alpha = (0.22 + depth_t * 0.78) * 235.0;
                let radius = 2.0_f32 + depth_t * 1.8_f32;
                let col = Color32::from_rgba_unmultiplied(0x10, 0xB9, 0x81, alpha as u8);
                painter.circle_filled(p, radius, col);
            }

            // Hard-Iron Bias Offset Vector (from raw origin to calibrated sphere center)
            if calib.mag_result.is_some() {
                let (raw_orig, _) = project_sphere(-ox, -oy, -oz);
                painter.line_segment(
                    [raw_orig, center],
                    Stroke::new(1.8_f32, Color32::from_rgb(0xF4, 0x3F, 0x5E)),
                );
                painter.circle_filled(raw_orig, 3.5_f32, Color32::from_rgb(0xF4, 0x3F, 0x5E));
            }

            // Live B-field vector + pulsing target halo
            let (cur_pos, _) = project_sphere(state.mag_gauss[0] - ox, state.mag_gauss[1] - oy, state.mag_gauss[2] - oz);
            let pulse = (0.5 + 0.5 * (ui.input(|i| i.time) * 5.0).sin()) as f32;
            painter.line_segment(
                [center, cur_pos],
                Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(0xF5, 0x9E, 0x0B, 140)),
            );
            painter.circle_stroke(
                cur_pos,
                6.5_f32 + pulse * 3.5_f32,
                Stroke::new(1.2_f32, Color32::from_rgba_unmultiplied(0xF5, 0x9E, 0x0B, 150)),
            );
            painter.circle_filled(cur_pos, 4.5_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B));

            painter.text(
                pos2(rect.left() + 12.0, rect.bottom() - 14.0),
                Align2::LEFT_CENTER,
                format!(
                    "Samples: {} | Live B: [{:+.3}, {:+.3}, {:+.3}] G",
                    calib.mag_samples.len(),
                    state.mag_gauss[0],
                    state.mag_gauss[1],
                    state.mag_gauss[2]
                ),
                FontId::monospace(10.0_f32),
                Color32::from_rgb(0x94, 0xA3, 0xB8),
            );
        });

        // RIGHT COLUMN: PX4 6-Side Progress Tiles + Controls
        cols[1].group(|ui| {
            ui.label(
                RichText::new("PX4 6-SIDE ORIENTATION PROGRESS")
                    .monospace()
                    .size(11.0_f32)
                    .strong()
                    .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
            );
            ui.add_space(6.0_f32);
            ui.label(RichText::new(&calib.mag_status_msg).size(11.0_f32).color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
            ui.add_space(8.0_f32);

            let mut prog = [0.0_f32; 6];
            let mut done = [false; 6];
            for i in 0..6 {
                let (_sectors, p, d) = evaluate_mag_side_coverage(&calib.mag_side_uv[i]);
                prog[i] = p;
                done[i] = d;
            }
            draw_orientation_grid(ui, prog, calib.mag_active_side, done);

            ui.add_space(8.0_f32);
            ui.horizontal(|ui| {
                if !calib.mag_active {
                    let start_btn = egui::Button::new(
                        RichText::new("▶ START PX4 COMPASS CALIBRATION")
                            .monospace()
                            .size(11.0_f32)
                            .strong()
                            .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
                    )
                    .fill(Color32::from_rgb(0x10, 0xB9, 0x81))
                    .min_size(vec2(230.0_f32, 32.0_f32));

                    if ui.add(start_btn).clicked() {
                        // Reset existing Hard-Iron offsets to 0 so we sample uncalibrated raw field
                        let _ = tx_cmd.send("param_set CAL_MAG0_XOFF 0.0\r\n".to_string());
                        let _ = tx_cmd.send("param_set CAL_MAG0_YOFF 0.0\r\n".to_string());
                        let _ = tx_cmd.send("param_set CAL_MAG0_ZOFF 0.0\r\n".to_string());
                        calib.mag_samples.clear();
                        for v in &mut calib.mag_side_uv {
                            v.clear();
                        }
                        calib.mag_side_counts = [0; 6];
                        calib.mag_hold_side = None;
                        calib.mag_hold_frames = 0;
                        calib.mag_result = None;
                        calib.mag_active = true;
                        calib.mag_status_msg = "Hold in any orientation and slowly rotate 360°...".to_string();
                    }
                } else {
                    let finish_btn = egui::Button::new(
                        RichText::new("■ FINISH EARLY & SAVE")
                            .monospace()
                            .size(11.0_f32)
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(Color32::from_rgb(0x25, 0x63, 0xEB))
                    .min_size(vec2(170.0_f32, 32.0_f32));

                    if ui.add(finish_btn).clicked() {
                        finish_and_save_mag(calib, tx_cmd);
                    }

                    if ui.button("Cancel").clicked() {
                        calib.mag_active = false;
                        calib.mag_status_msg = "Calibration cancelled.".to_string();
                    }
                }
            });

            if let Some((x0, y0, z0, radius, rms)) = calib.mag_result {
                ui.add_space(10.0_f32);
                ui.separator();
                ui.label(RichText::new("SAVED HARD-IRON OFFSETS (FRAM):").monospace().strong().color(Color32::from_rgb(0x34, 0xD3, 0x99)));
                ui.label(RichText::new(format!("XOFF={:+.4} G  YOFF={:+.4} G  ZOFF={:+.4} G", x0, y0, z0)).monospace());
                ui.label(RichText::new(format!("Earth Field: {:.3} G | RMS Error: {:.4} G", radius, rms)).monospace().color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
            }
        });
    });
}

/// Draws a live 3D Pixhawk orientation cube tilted by the gravity vector
fn draw_pixhawk_3d_cube(ui: &mut Ui, accel: [f32; 3], active_side: Option<usize>) {
    let (resp, painter) = ui.allocate_painter(vec2(96.0_f32, 72.0_f32), egui::Sense::hover());
    let rect = resp.rect;
    painter.rect_filled(rect, 4.0_f32, Color32::from_rgb(0x08, 0x0B, 0x11));
    painter.rect_stroke(rect, 4.0_f32, Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)));

    let [ax, ay, az] = accel;
    let roll = (-ay).atan2(-az);
    let pitch = ax.atan2((ay * ay + az * az).sqrt().max(1e-4));
    let (cr, sr) = (roll.cos(), roll.sin());
    let (cp, sp) = (pitch.cos(), pitch.sin());
    let yaw_cam = 0.45_f32;
    let (cy, sy) = (yaw_cam.cos(), yaw_cam.sin());
    let c = rect.center();
    let s = 18.0_f32;

    let proj = |vx: f32, vy: f32, vz: f32| -> egui::Pos2 {
        let y1 = vy * cr - vz * sr;
        let z1 = vy * sr + vz * cr;
        let x2 = vx * cp + z1 * sp;
        let z2 = -vx * sp + z1 * cp;
        let x3 = x2 * cy - y1 * sy;
        let y3 = x2 * sy + y1 * cy;
        pos2(c.x + x3 * s, c.y + (z2 * 0.85 + y3 * 0.35) * s)
    };

    let verts = [
        proj(-1.1, -0.8, -0.45), proj(1.1, -0.8, -0.45),
        proj(1.1,  0.8, -0.45), proj(-1.1,  0.8, -0.45),
        proj(-1.1, -0.8,  0.45), proj(1.1, -0.8,  0.45),
        proj(1.1,  0.8,  0.45), proj(-1.1,  0.8,  0.45),
    ];
    let edge_col = if active_side.is_some() {
        Color32::from_rgb(0x10, 0xB9, 0x81)
    } else {
        Color32::from_rgb(0x38, 0xBD, 0xF8)
    };
    let edge_stroke = Stroke::new(1.3_f32, edge_col);
    let edges = [
        (0,1),(1,2),(2,3),(3,0),
        (4,5),(5,6),(6,7),(7,4),
        (0,4),(1,5),(2,6),(3,7),
    ];
    for (a, b) in edges {
        painter.line_segment([verts[a], verts[b]], edge_stroke);
    }
    // Nose indicator arrow on +X face
    let nose_mid = proj(1.1, 0.0, 0.0);
    let nose_tip = proj(1.55, 0.0, 0.0);
    painter.line_segment([nose_mid, nose_tip], Stroke::new(2.0_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B)));
}

fn render_accel_wizard(
    ui: &mut Ui,
    state: &FlightState,
    calib: &mut CalibViewState,
    tx_cmd: &Sender<String>,
) {
    ui.group(|ui| {
        ui.label(
            RichText::new("PX4 6-POINT AUTO-DETECT ACCELEROMETER CALIBRATION")
                .monospace()
                .size(12.0_f32)
                .strong()
                .color(Color32::from_rgb(0xE2, 0xE8, 0xF0)),
        );
        ui.add_space(4.0_f32);
        ui.horizontal(|ui| {
            ui.vertical(|ui| {
                ui.label(RichText::new(&calib.acc_status_msg).color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
                ui.label(
                    RichText::new(format!(
                        "Live Accel: [{:+.3}, {:+.3}, {:+.3}] m/s²",
                        state.accel_m_s2[0], state.accel_m_s2[1], state.accel_m_s2[2]
                    ))
                    .monospace()
                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                );
            });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                draw_pixhawk_3d_cube(ui, state.accel_m_s2, calib.acc_active_side);
            });
        });
        ui.add_space(10.0_f32);

        let mut prog = [0.0_f32; 6];
        let mut done = [false; 6];
        for i in 0..6 {
            done[i] = calib.acc_poses[i].is_some();
            if done[i] {
                prog[i] = 1.0;
            } else if calib.acc_active_side == Some(i) {
                prog[i] = (calib.acc_sample_buf.len() as f32) / (ACC_SAMPLES_PER_SIDE as f32);
            }
        }
        draw_orientation_grid(ui, prog, calib.acc_active_side, done);

        ui.add_space(10.0_f32);
        ui.horizontal(|ui| {
            if !calib.acc_active {
                let start_btn = egui::Button::new(
                    RichText::new("▶ START PX4 ACCEL CALIBRATION")
                        .monospace()
                        .size(11.0_f32)
                        .strong()
                        .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
                )
                .fill(Color32::from_rgb(0x10, 0xB9, 0x81))
                .min_size(vec2(230.0_f32, 32.0_f32));

                if ui.add(start_btn).clicked() {
                    // Reset existing Accel offsets/scales to identity so we sample raw gravity
                    let _ = tx_cmd.send("param_set CAL_ACC0_XOFF 0.0\r\n".to_string());
                    let _ = tx_cmd.send("param_set CAL_ACC0_YOFF 0.0\r\n".to_string());
                    let _ = tx_cmd.send("param_set CAL_ACC0_ZOFF 0.0\r\n".to_string());
                    let _ = tx_cmd.send("param_set CAL_ACC0_XSCALE 1.0\r\n".to_string());
                    let _ = tx_cmd.send("param_set CAL_ACC0_YSCALE 1.0\r\n".to_string());
                    let _ = tx_cmd.send("param_set CAL_ACC0_ZSCALE 1.0\r\n".to_string());
                    calib.acc_poses = [None; 6];
                    calib.acc_still_window.clear();
                    calib.acc_sample_buf.clear();
                    calib.acc_active_side = None;
                    calib.acc_result = None;
                    calib.acc_active = true;
                    calib.acc_status_msg = "Place Pixhawk still in any of the 6 orientations (auto-detecting)...".to_string();
                }
            } else {
                if ui.button("Cancel Calibration").clicked() {
                    calib.acc_active = false;
                    calib.acc_status_msg = "Accelerometer calibration cancelled.".to_string();
                }
            }

            ui.add_space(8.0_f32);
            if ui.button(RichText::new("⚖ Quick Level Horizon Trim").monospace()).clicked() {
                let ax = state.accel_m_s2[0];
                let ay = state.accel_m_s2[1];
                let _ = tx_cmd.send(format!("param_set CAL_ACC0_XOFF {:.4}\r\n", ax));
                let _ = tx_cmd.send(format!("param_set CAL_ACC0_YOFF {:.4}\r\n", ay));
                let _ = tx_cmd.send("param_save\r\n".to_string());
                calib.acc_status_msg = format!("Quick Level Horizon applied: XOFF={:+.4}, YOFF={:+.4} saved to FRAM!", ax, ay);
            }
        });

        if let Some((bias, scale)) = calib.acc_result {
            ui.add_space(8.0_f32);
            ui.separator();
            ui.label(RichText::new("COMPUTED 6-POINT PARAMETERS (SAVED TO FRAM):").monospace().strong().color(Color32::from_rgb(0x34, 0xD3, 0x99)));
            ui.label(RichText::new(format!("Bias : [{:+.4}, {:+.4}, {:+.4}] m/s²", bias[0], bias[1], bias[2])).monospace());
            ui.label(RichText::new(format!("Scale: [{:.4}, {:.4}, {:.4}]", scale[0], scale[1], scale[2])).monospace());
        }
    });
}

fn render_preflight_checklist(ui: &mut Ui, state: &FlightState, calib: &mut CalibViewState) {
    ui.columns(2, |cols| {
        cols[0].group(|ui| {
            ui.label(RichText::new("AUTOMATED HARDWARE DIAGNOSTICS").monospace().size(11.0_f32).strong().color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
            ui.add_space(8.0_f32);

            let mag_norm = (state.mag_gauss[0].powi(2) + state.mag_gauss[1].powi(2) + state.mag_gauss[2].powi(2)).sqrt();
            let checks = [
                ("IMU Rate >= 900 Hz (MPU-6000)", state.imu_rate_hz >= 900, format!("{} Hz", state.imu_rate_hz)),
                ("Barometer Online >= 40 Hz", state.baro_rate_hz >= 40, format!("{} Hz", state.baro_rate_hz)),
                ("Compass Field [0.15 - 0.85 G]", mag_norm >= 0.15 && mag_norm <= 0.85, format!("{:.2} G", mag_norm)),
                ("PX4IO Coprocessor Online", state.io_coprocessor.contains("OK"), state.io_coprocessor.clone()),
                ("RC Transmitter Link Active", state.rc_active, if state.rc_active { "OK".to_string() } else { "NO RC".to_string() }),
                ("Power / Battery Voltage Safe", state.battery_volt >= 4.0, format!("{:.2} V", state.battery_volt)),
            ];

            for (label, ok, val) in checks {
                ui.horizontal(|ui| {
                    let (tag, col) = if ok { ("PASS", Color32::from_rgb(0x10, 0xB9, 0x81)) } else { ("WAIT", Color32::from_rgb(0xF5, 0x9E, 0x0B)) };
                    ui.label(RichText::new(format!("[{}]", tag)).monospace().strong().color(col));
                    ui.label(RichText::new(label).monospace().size(10.5_f32));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(RichText::new(val).monospace().size(10.0_f32).color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
                    });
                });
            }
        });

        cols[1].group(|ui| {
            ui.label(RichText::new("PROP-OFF INDOOR BENCH TEST CHECKLIST").monospace().size(11.0_f32).strong().color(Color32::from_rgb(0xF5, 0x9E, 0x0B)));
            ui.add_space(8.0_f32);

            ui.checkbox(&mut calib.chk_props_removed, "1. All 4 propellers REMOVED before indoor motor bench test");
            ui.checkbox(&mut calib.chk_motor_dir, "2. Verified Motor Order & Spin Direction (M1/M2 CCW, M3/M4 CW) in MOT tab");
            ui.checkbox(&mut calib.chk_tilt_comp, "3. Dynamic Tilt Test: Pitch/Roll hand-tilts spin opposing motors to resist");
            ui.checkbox(&mut calib.chk_kill_switch, "4. Tested RC Kill Switch & Failsafe (motors stop < 1ms)");

            ui.add_space(12.0_f32);
            let all_manual = calib.chk_props_removed && calib.chk_motor_dir && calib.chk_tilt_comp && calib.chk_kill_switch;
            let ready_imu = state.imu_rate_hz >= 900 && state.baro_rate_hz >= 40;
            if all_manual && ready_imu {
                ui.label(RichText::new("✅ READY FOR INDOOR STABILIZED / ALT_HOLD TEST FLIGHT!").monospace().strong().color(Color32::from_rgb(0x10, 0xB9, 0x81)));
            } else {
                ui.label(RichText::new("⚠ Complete all hardware & bench checks before mounting propellers.").monospace().color(Color32::from_rgb(0xF5, 0x9E, 0x0B)));
            }
        });
    });
}

fn render_gyro_wizard(
    ui: &mut Ui,
    state: &FlightState,
    calib: &mut CalibViewState,
    tx_cmd: &Sender<String>,
) {
    ui.group(|ui| {
        ui.label(
            RichText::new("PX4 GYROSCOPE STILLNESS CALIBRATION")
                .monospace()
                .size(12.0_f32)
                .strong()
                .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
        );
        ui.add_space(6.0_f32);
        ui.label(
            RichText::new("Keeps aircraft completely still for 2.0s while sampling 1000 points. Rejects automatically if vibration/movement is detected, otherwise saves CAL_GYRO0_*OFF to FRAM.")
                .size(11.0_f32)
                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
        );
        ui.add_space(8.0_f32);
        ui.label(RichText::new(&calib.gyro_status_msg).monospace().size(11.0_f32).color(Color32::from_rgb(0xE2, 0xE8, 0xF0)));
        ui.add_space(10.0_f32);

        let btn = egui::Button::new(
            RichText::new("▶ START PX4 GYRO CALIBRATION (2.0s)")
                .monospace()
                .size(11.0_f32)
                .strong()
                .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
        )
        .fill(Color32::from_rgb(0x10, 0xB9, 0x81))
        .min_size(vec2(260.0_f32, 32.0_f32));

        if ui.add_enabled(state.connected && !state.is_armed, btn).clicked() {
            let _ = tx_cmd.send("cal_gyro\r\n".to_string());
            calib.gyro_status_msg = "Calibrating Gyro (2.0s)... Check 📋 LOG / PRM tabs for [CAL_GYRO] result & FRAM save confirmation.".to_string();
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_kasa_sphere_solver_accuracy() {
        let true_off = [0.15_f32, -0.25_f32, 0.10_f32];
        let r_true = 0.50_f32;
        let mut samples = Vec::new();
        for az_deg in (0..360).step_by(30) {
            for el_deg in (-60..=60).step_by(30) {
                let az = (az_deg as f32).to_radians();
                let el = (el_deg as f32).to_radians();
                samples.push([
                    true_off[0] + r_true * el.cos() * az.cos(),
                    true_off[1] + r_true * el.cos() * az.sin(),
                    true_off[2] + r_true * el.sin(),
                ]);
            }
        }
        let (x0, y0, z0, r, rms) = solve_kasa_sphere(&samples).expect("Should solve sphere");
        assert!((x0 - true_off[0]).abs() < 1e-4);
        assert!((y0 - true_off[1]).abs() < 1e-4);
        assert!((z0 - true_off[2]).abs() < 1e-4);
        assert!((r - r_true).abs() < 1e-4);
        assert!(rms < 1e-4);
    }

    #[test]
    fn test_px4_orientation_and_stillness_detection() {
        assert_eq!(detect_orientation([0.1, 0.2, -9.81]), Some(0)); // LEVEL
        assert_eq!(detect_orientation([0.1, 0.2, 9.81]), Some(1));  // UPSIDE DOWN
        assert_eq!(detect_orientation([0.1, -9.81, 0.2]), Some(2)); // NOSE DOWN
        assert_eq!(detect_orientation([0.1, 9.81, 0.2]), Some(3));  // TAIL DOWN
        assert_eq!(detect_orientation([-9.81, 0.1, 0.2]), Some(4)); // LEFT SIDE (ay_body = +9.81 -> ax_raw = -9.81)
        assert_eq!(detect_orientation([9.81, 0.1, 0.2]), Some(5));  // RIGHT SIDE (ay_body = -9.81 -> ax_raw = +9.81)

        let still_win = [[0.0, 0.0, -9.81]; 16];
        assert!(is_board_still(&still_win));

        let mut moving_win = [[0.0, 0.0, -9.81]; 16];
        moving_win[5][0] = 2.5;
        assert!(!is_board_still(&moving_win));
    }

    #[test]
    fn test_mag_side_coverage_requires_full_rotation() {
        // Flipping / small wobble without rotating 360 deg must NOT mark side complete
        let mut wobble_pts = Vec::new();
        for i in 0..30 {
            let t = (i as f32) * 0.01;
            wobble_pts.push([0.30 + t * 0.1, -0.15 + (t * 2.0).sin() * 0.04]);
        }
        let (_sec, _prog, done_wobble) = evaluate_mag_side_coverage(&wobble_pts);
        assert!(!done_wobble, "Small wobble without rotation must not pass");

        // Full 360 deg rotation with hard-iron offset must pass
        let mut circle_pts = Vec::new();
        for i in 0..72 {
            let ang = (i as f32) * (2.0 * std::f32::consts::PI / 72.0);
            circle_pts.push([0.25 + 0.35 * ang.cos(), -0.18 + 0.35 * ang.sin()]);
        }
        let (sec_full, prog_full, done_full) = evaluate_mag_side_coverage(&circle_pts);
        assert!(done_full, "Full 360 rotation must pass (sectors={})", sec_full);
        assert!((prog_full - 1.0).abs() < 1e-5);
    }

    #[test]
    fn test_precalib_stability_and_interference_gates() {
        // Gravity norm gate: 1g passes, shock/freefall fails
        assert!(is_gravity_norm_valid([0.1, -0.2, -9.81]));
        assert!(!is_gravity_norm_valid([0.0, 0.0, -4.0]));
        assert!(!is_gravity_norm_valid([0.0, 0.0, -14.5]));

        // Mag interference gate: normal ~0.45G passes, spike or zero fails
        assert!(is_mag_interference_free([0.30, 0.10, 0.32], Some([0.28, 0.12, 0.31])));
        assert!(!is_mag_interference_free([0.02, 0.01, 0.02], None));
        assert!(!is_mag_interference_free([0.85, 0.10, 0.32], Some([0.28, 0.12, 0.31])));
    }
}
