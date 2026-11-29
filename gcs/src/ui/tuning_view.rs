//! TUN tab: real-time control-loop analysis (setpoint vs response) and per-axis PID tuning bar.
//!
//! Data path:
//!   USB CDC  : firmware line field `CTL:[sp;rate_sp;rate;motors;thrust;mode]` (50 Hz)
//!   WiFi UDP : MAVLink ATTITUDE (actual + rates), ATTITUDE_TARGET (setpoints), SERVO_OUTPUT_RAW
//! Every new `FlightState` with a new `ctl_seq` is appended to a ring buffer and plotted.
//! PID changes are sent as `param_set NAME VALUE` (USB CLI or MAVLink PARAM_SET over WiFi);
//! "Save FRAM" sends `param_save` (USB CLI or MAVLink MAV_CMD_PREFLIGHT_STORAGE).

use crate::param::ParamManager;
use crate::state::FlightState;
use crossbeam_channel::Sender;
use egui::{Color32, RichText, Ui};
use egui_plot::{Legend, Line, LineStyle, Plot, PlotPoints};
use std::collections::VecDeque;
use std::time::Instant;

const MAX_SAMPLES: usize = 60 * 60; // 60 s @ 60 Hz
const C_ROLL: Color32 = Color32::from_rgb(0x38, 0xBD, 0xF8);
const C_PITCH: Color32 = Color32::from_rgb(0xF5, 0x9E, 0x0B);
const C_YAW: Color32 = Color32::from_rgb(0xA7, 0x8B, 0xFA);
const C_MOTOR: [Color32; 4] = [
    Color32::from_rgb(0x22, 0xC5, 0x5E),
    Color32::from_rgb(0xEF, 0x44, 0x44),
    Color32::from_rgb(0x38, 0xBD, 0xF8),
    Color32::from_rgb(0xF5, 0x9E, 0x0B),
];

#[derive(Debug, Clone, Copy)]
pub struct CtlSample {
    pub t: f64,
    pub att: [f32; 3],
    pub sp: [f32; 3],
    pub rate: [f32; 3],
    pub rate_sp: [f32; 3],
    pub motor: [u16; 4],
    pub thrust: f32,
}

/// Axis selection for both the plots and the PID bar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TuneAxis {
    Roll,
    Pitch,
    Yaw,
    Altitude,
}

impl TuneAxis {
    fn label(&self) -> &'static str {
        match self {
            Self::Roll => "Roll",
            Self::Pitch => "Pitch",
            Self::Yaw => "Yaw",
            Self::Altitude => "Altitude",
        }
    }
    fn index(&self) -> Option<usize> {
        match self {
            Self::Roll => Some(0),
            Self::Pitch => Some(1),
            Self::Yaw => Some(2),
            Self::Altitude => None,
        }
    }
    /// (param name, short label, explanation)
    fn params(&self) -> &'static [(&'static str, &'static str, &'static str)] {
        match self {
            Self::Roll => &[
                ("MC_ROLL_P", "Angle P", "Angle error -> desired body rate"),
                ("MC_RR_P", "Rate P", "Response speed; too high -> oscillation"),
                ("MC_RR_I", "Rate I", "Removes steady offset / wind; too high -> slow wobble"),
                ("MC_RR_D", "Rate D", "Damps overshoot; too high -> hot, noisy motors"),
                ("MC_RR_MAX", "Max rate", "Max roll rate (deg/s)"),
            ],
            Self::Pitch => &[
                ("MC_PITCH_P", "Angle P", "Angle error -> desired body rate"),
                ("MC_PR_P", "Rate P", "Response speed; too high -> oscillation"),
                ("MC_PR_I", "Rate I", "Removes steady offset / wind; too high -> slow wobble"),
                ("MC_PR_D", "Rate D", "Damps overshoot; too high -> hot, noisy motors"),
                ("MC_PR_MAX", "Max rate", "Max pitch rate (deg/s)"),
            ],
            Self::Yaw => &[
                ("MC_YAW_P", "Angle P", "Heading hold"),
                ("MC_YR_P", "Rate P", "Yaw response"),
                ("MC_YR_I", "Rate I", "Removes heading drift"),
                ("MC_YR_D", "Rate D", "Usually 0 for yaw"),
                ("MC_YR_MAX", "Max rate", "Max yaw rate (deg/s)"),
            ],
            Self::Altitude => &[
                ("MPC_Z_P", "Height P", "Height error -> climb rate"),
                ("MPC_Z_VEL_P", "Vz P", "Climb-rate tracking"),
                ("MPC_Z_VEL_I", "Vz I", "Compensates hover throttle error"),
                ("MPC_Z_VEL_D", "Vz D", "Damps height oscillation"),
                ("MPC_THR_HOVER", "Hover", "Hover throttle (learned in flight)"),
            ],
        }
    }
}

pub struct TuningViewState {
    pub history: VecDeque<CtlSample>,
    last_seq: u64,
    t0: Instant,
    pub window_s: f64,
    pub paused: bool,
    pub axis: TuneAxis,
    pub show_all_axes: bool,
    pub show_setpoint: bool,
    pub send_on_release: bool,
    /// Locally edited (not yet confirmed by FC) values: name -> value
    pub edits: Vec<(String, f32)>,
    pub status: String,
}

impl Default for TuningViewState {
    fn default() -> Self {
        Self {
            history: VecDeque::with_capacity(MAX_SAMPLES),
            last_seq: 0,
            t0: Instant::now(),
            window_s: 10.0,
            paused: false,
            axis: TuneAxis::Roll,
            show_all_axes: false,
            show_setpoint: true,
            send_on_release: true,
            edits: Vec::new(),
            status: String::new(),
        }
    }
}

/// Wrap an angle to [-180, 180) so yaw setpoint and response plot on the same scale.
fn wrap180(a: f32) -> f32 {
    let mut x = (a + 180.0) % 360.0;
    if x < 0.0 {
        x += 360.0;
    }
    x - 180.0
}

impl TuningViewState {
    /// Record a control-loop sample if the state carries a new one.
    pub fn push_sample(&mut self, s: &FlightState) {
        if !s.ctl_valid || s.ctl_seq == self.last_seq {
            return;
        }
        self.last_seq = s.ctl_seq;
        if self.paused {
            return;
        }
        let t = self.t0.elapsed().as_secs_f64();
        self.history.push_back(CtlSample {
            t,
            att: [s.roll_deg, s.pitch_deg, wrap180(s.yaw_deg)],
            sp: [s.sp_att_deg[0], s.sp_att_deg[1], wrap180(s.sp_att_deg[2])],
            rate: s.rate_dps,
            rate_sp: s.rate_sp_dps,
            motor: s.motor_pwm,
            thrust: s.thrust_sp,
        });
        while self.history.len() > MAX_SAMPLES {
            self.history.pop_front();
        }
    }

    fn window(&self) -> impl Iterator<Item = &CtlSample> {
        let t_end = self.history.back().map(|s| s.t).unwrap_or(0.0);
        let t_start = t_end - self.window_s;
        self.history.iter().filter(move |s| s.t >= t_start)
    }

    /// RMS of (setpoint - response) over the visible window, per axis.
    pub fn rms_error(&self, rate: bool) -> [f32; 3] {
        let mut acc = [0.0f64; 3];
        let mut n = 0usize;
        for s in self.window() {
            for i in 0..3 {
                let e = if rate {
                    s.rate_sp[i] - s.rate[i]
                } else if i == 2 {
                    wrap180(s.sp[i] - s.att[i])
                } else {
                    s.sp[i] - s.att[i]
                };
                acc[i] += (e as f64) * (e as f64);
            }
            n += 1;
        }
        if n == 0 {
            return [0.0; 3];
        }
        [
            (acc[0] / n as f64).sqrt() as f32,
            (acc[1] / n as f64).sqrt() as f32,
            (acc[2] / n as f64).sqrt() as f32,
        ]
    }

    fn series(&self, f: impl Fn(&CtlSample) -> f64) -> Vec<[f64; 2]> {
        let t_end = self.history.back().map(|s| s.t).unwrap_or(0.0);
        self.window().map(|s| [s.t - t_end, f(s)]).collect()
    }

    fn edit_value(&self, name: &str) -> Option<f32> {
        self.edits.iter().find(|(n, _)| n == name).map(|(_, v)| *v)
    }

    fn set_edit(&mut self, name: &str, v: f32) {
        if let Some(e) = self.edits.iter_mut().find(|(n, _)| n == name) {
            e.1 = v;
        } else {
            self.edits.push((name.to_string(), v));
        }
    }

    fn clear_edit(&mut self, name: &str) {
        self.edits.retain(|(n, _)| n != name);
    }
}

fn send_param(tx_cmd: &Sender<String>, name: &str, val: f32) {
    let _ = tx_cmd.send(format!("param_set {} {:.5}\r\n", name, val));
}

/// Renders the whole TUN tab inside the central panel `ui`.
pub fn render_tuning_view(
    ctx: &egui::Context,
    tune: &mut TuningViewState,
    params: &mut ParamManager,
    state: &FlightState,
    tx_cmd: &Sender<String>,
) {
    // ------------------------------------------------------------------ PID task bar (right)
    egui::SidePanel::right("tune_pid_bar")
        .resizable(false)
        .exact_width(310.0)
        .frame(
            egui::Frame::default()
                .fill(Color32::from_rgb(0x0B, 0x0F, 0x19))
                .inner_margin(10.0),
        )
        .show(ctx, |ui| render_pid_bar(ui, tune, params, state, tx_cmd));

    // ------------------------------------------------------------------ Plots (center)
    egui::CentralPanel::default()
        .frame(
            egui::Frame::default()
                .fill(Color32::from_rgb(0x08, 0x0B, 0x11))
                .inner_margin(8.0),
        )
        .show(ctx, |ui| render_plots(ui, tune, state));
}

fn render_plots(ui: &mut Ui, tune: &mut TuningViewState, state: &FlightState) {
    // Toolbar
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("RESPONSE ANALYSIS").strong().color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
        ui.separator();
        for w in [5.0, 10.0, 20.0, 30.0] {
            if ui.selectable_label((tune.window_s - w).abs() < 0.1, format!("{:.0}s", w)).clicked() {
                tune.window_s = w;
            }
        }
        ui.separator();
        let pause_txt = if tune.paused { "▶ Resume" } else { "⏸ Pause" };
        if ui.button(pause_txt).clicked() {
            tune.paused = !tune.paused;
        }
        if ui.button("🗑 Clear").clicked() {
            tune.history.clear();
        }
        ui.separator();
        ui.checkbox(&mut tune.show_all_axes, "All 3 axes");
        ui.checkbox(&mut tune.show_setpoint, "Setpoint");
        ui.separator();
        let mode = match state.flight_mode {
            0 => "STABILIZE",
            1 => "ALT_HOLD",
            2 => "ACRO",
            _ => "?",
        };
        ui.label(RichText::new(format!(
            "{} | {} | {} samples",
            mode,
            if state.is_armed { "ARMED" } else { "DISARMED" },
            tune.history.len()
        ))
        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
    });

    if !state.ctl_valid {
        ui.add_space(6.0);
        ui.colored_label(
            Color32::from_rgb(0xF5, 0x9E, 0x0B),
            "No control-loop data yet. Needs firmware with the CTL:[...] field (USB) or ATTITUDE_TARGET / SERVO_OUTPUT_RAW packets (WiFi).",
        );
    }

    // Tracking quality summary
    let e_att = tune.rms_error(false);
    let e_rate = tune.rms_error(true);
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("RMS tracking error (window):").color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
        for (i, (n, c)) in [("Roll", C_ROLL), ("Pitch", C_PITCH), ("Yaw", C_YAW)].iter().enumerate() {
            ui.label(RichText::new(format!("{} {:.1}° / {:.0}°/s", n, e_att[i], e_rate[i])).color(*c).monospace());
        }
    });
    ui.add_space(4.0);

    let axes: Vec<usize> = if tune.show_all_axes {
        vec![0, 1, 2]
    } else {
        match tune.axis.index() {
            Some(i) => vec![i],
            None => vec![0, 1, 2],
        }
    };
    let names = ["Roll", "Pitch", "Yaw"];
    let rate_names = ["p", "q", "r"];
    let cols = [C_ROLL, C_PITCH, C_YAW];

    let avail = ui.available_height();
    let h = ((avail - 24.0) / 3.0).max(120.0);
    let win = tune.window_s;

    let base_plot = |id: &str, y_label: &str| {
        Plot::new(id.to_string())
            .height(h)
            .legend(Legend::default().position(egui_plot::Corner::LeftTop))
            .link_axis("tune_x", true, false)
            .include_x(-win)
            .include_x(0.0)
            .allow_drag(false)
            .allow_zoom(false)
            .allow_scroll(false)
            .allow_boxed_zoom(false)
            .y_axis_label(y_label.to_string())
    };

    // 1. Attitude: response vs setpoint
    base_plot("tune_att", "Angle (deg)").show(ui, |pui| {
        for &i in &axes {
            pui.line(
                Line::new(PlotPoints::new(tune.series(|s| s.att[i] as f64)))
                    .name(format!("{} actual", names[i]))
                    .color(cols[i])
                    .width(1.8_f32),
            );
            if tune.show_setpoint {
                pui.line(
                    Line::new(PlotPoints::new(tune.series(|s| s.sp[i] as f64)))
                        .name(format!("{} setpoint", names[i]))
                        .color(cols[i].gamma_multiply(0.7))
                        .style(LineStyle::dashed_loose())
                        .width(1.4_f32),
                );
            }
        }
    });

    // 2. Body rates p, q, r: response vs setpoint
    base_plot("tune_rate", "Body rate (deg/s)").show(ui, |pui| {
        for &i in &axes {
            pui.line(
                Line::new(PlotPoints::new(tune.series(|s| s.rate[i] as f64)))
                    .name(format!("{} actual", rate_names[i]))
                    .color(cols[i])
                    .width(1.6_f32),
            );
            if tune.show_setpoint {
                pui.line(
                    Line::new(PlotPoints::new(tune.series(|s| s.rate_sp[i] as f64)))
                        .name(format!("{} setpoint", rate_names[i]))
                        .color(cols[i].gamma_multiply(0.7))
                        .style(LineStyle::dashed_loose())
                        .width(1.3_f32),
                );
            }
        }
    });

    // 3. Motor outputs + collective thrust setpoint (mapped onto the PWM axis)
    base_plot("tune_mot", "Motor (us)")
        .include_y(1000.0)
        .include_y(2000.0)
        .show(ui, |pui| {
            for m in 0..4 {
                pui.line(
                    Line::new(PlotPoints::new(tune.series(|s| s.motor[m] as f64)))
                        .name(format!("M{}", m + 1))
                        .color(C_MOTOR[m])
                        .width(1.4_f32),
                );
            }
            pui.line(
                Line::new(PlotPoints::new(tune.series(|s| 1000.0 + 1000.0 * s.thrust as f64)))
                    .name("Thrust setpoint")
                    .color(Color32::from_gray(200))
                    .style(LineStyle::dashed_dense())
                    .width(1.2_f32),
            );
        });
}

fn render_pid_bar(
    ui: &mut Ui,
    tune: &mut TuningViewState,
    params: &mut ParamManager,
    state: &FlightState,
    tx_cmd: &Sender<String>,
) {
    ui.label(RichText::new("PID TUNING").strong().size(15.0).color(Color32::from_rgb(0x38, 0xBD, 0xF8)));
    ui.add_space(4.0);

    ui.horizontal(|ui| {
        for ax in [TuneAxis::Roll, TuneAxis::Pitch, TuneAxis::Yaw, TuneAxis::Altitude] {
            if ui.selectable_label(tune.axis == ax, ax.label()).clicked() {
                tune.axis = ax;
            }
        }
    });
    ui.add_space(6.0);

    if state.is_armed {
        ui.colored_label(
            Color32::from_rgb(0xF5, 0x9E, 0x0B),
            "⚠ ARMED: change one gain by <= 20% at a time and watch the plots before the next step.",
        );
        ui.add_space(4.0);
    }

    ui.checkbox(&mut tune.send_on_release, "Send on slider release");
    ui.add_space(6.0);

    let axis = tune.axis;
    for (name, short, help) in axis.params() {
        let Some(p) = params.params.iter_mut().find(|p| p.name.eq_ignore_ascii_case(name)) else {
            continue;
        };
        let fc_val = p.val;
        let (min, max) = (p.min_val, p.max_val);
        let mut v = tune.edit_value(name).unwrap_or(fc_val);
        let dirty = (v - fc_val).abs() > 1e-6;

        egui::Frame::default()
            .fill(Color32::from_rgb(0x0F, 0x17, 0x2A))
            .rounding(6.0)
            .inner_margin(8.0)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(*short).strong());
                    ui.label(RichText::new(*name).monospace().size(11.0).color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        let txt = format!("FC: {:.4}", fc_val);
                        ui.label(RichText::new(txt).size(11.0).color(if dirty {
                            Color32::from_rgb(0xF5, 0x9E, 0x0B)
                        } else {
                            Color32::from_rgb(0x22, 0xC5, 0x5E)
                        }));
                    });
                });
                ui.label(RichText::new(*help).size(11.0).color(Color32::from_rgb(0x64, 0x74, 0x8B)));

                let step = ((max - min) / 200.0).max(1e-4);
                ui.horizontal(|ui| {
                    if ui.small_button("-").clicked() {
                        v = (v * 0.9).clamp(min, max);
                        tune.set_edit(name, v);
                        if tune.send_on_release {
                            send_param(tx_cmd, name, v);
                        }
                    }
                    let resp = ui.add(
                        egui::Slider::new(&mut v, min..=max)
                            .step_by(step as f64)
                            .max_decimals(4)
                            .clamp_to_range(true),
                    );
                    if resp.changed() {
                        tune.set_edit(name, v);
                    }
                    if tune.send_on_release && (resp.drag_stopped() || (resp.changed() && !resp.dragged())) {
                        send_param(tx_cmd, name, v);
                    }
                    if ui.small_button("+").clicked() {
                        v = (v * 1.1).clamp(min, max);
                        tune.set_edit(name, v);
                        if tune.send_on_release {
                            send_param(tx_cmd, name, v);
                        }
                    }
                });
                if dirty && !tune.send_on_release && ui.button("Send").clicked() {
                    send_param(tx_cmd, name, v);
                }
            });
        // FC echoed the value (PARAM_VALUE / [PARAM_VAL]) -> edit is confirmed
        if (tune.edit_value(name).unwrap_or(f32::NAN) - p.val).abs() < 1e-4 {
            tune.clear_edit(name);
        }
        ui.add_space(4.0);
    }

    ui.add_space(8.0);
    ui.horizontal_wrapped(|ui| {
        if ui.button("📤 Send all").on_hover_text("Send all edited values of this axis").clicked() {
            for (name, _, _) in axis.params() {
                if let Some(v) = tune.edit_value(name) {
                    send_param(tx_cmd, name, v);
                }
            }
            tune.status = "Sent gains for ".to_string() + axis.label();
        }
        if ui.button("💾 Save FRAM").on_hover_text("param_save (USB) / PREFLIGHT_STORAGE (WiFi)").clicked() {
            let _ = tx_cmd.send("param_save\r\n".to_string());
            tune.status = "Save-to-FRAM command sent".to_string();
        }
        if ui.button("🔄 Reload from FC").clicked() {
            let _ = tx_cmd.send("param_list\r\n".to_string());
            tune.edits.clear();
            tune.status = "Requesting parameters from FC...".to_string();
        }
        if ui.button("↶ Revert").on_hover_text("Drop values not yet confirmed by the FC").clicked() {
            tune.edits.clear();
        }
    });
    if !tune.status.is_empty() {
        ui.add_space(4.0);
        ui.label(RichText::new(&tune.status).size(11.0).color(Color32::from_rgb(0x94, 0xA3, 0xB8)));
    }

    ui.add_space(10.0);
    ui.separator();
    ui.label(RichText::new("Reading the plots").strong().size(12.0));
    ui.label(
        RichText::new(
            "• Solid = measured response, dashed = setpoint.\n\
             • Slow, lags the setpoint -> raise Rate P.\n\
             • Overshoot then decaying wobble -> raise Rate D or lower P.\n\
             • Fast continuous shaking / noisy motors -> lower P and D.\n\
             • Constant offset from setpoint (drift) -> raise Rate I.\n\
             • Motors pinned at 2000 us -> saturated: lower gains or max angle.",
        )
        .size(11.0)
        .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_push_sample_dedup_and_rms() {
        let mut t = TuningViewState::default();
        let mut s = FlightState::default();
        s.ctl_valid = true;
        for k in 0..10 {
            s.ctl_seq = k + 1;
            s.roll_deg = 10.0;
            s.sp_att_deg = [12.0, 0.0, 0.0];
            s.rate_dps = [5.0, 0.0, 0.0];
            s.rate_sp_dps = [8.0, 0.0, 0.0];
            t.push_sample(&s);
            t.push_sample(&s); // duplicate seq must be ignored
        }
        assert_eq!(t.history.len(), 10);
        let e = t.rms_error(false);
        assert!((e[0] - 2.0).abs() < 1e-4);
        let r = t.rms_error(true);
        assert!((r[0] - 3.0).abs() < 1e-4);
    }

    #[test]
    fn test_yaw_wrap_error() {
        assert!((wrap180(350.0) + 10.0).abs() < 1e-4);
        assert!((wrap180(-190.0) - 170.0).abs() < 1e-4);
        let mut t = TuningViewState::default();
        let mut s = FlightState::default();
        s.ctl_valid = true;
        s.ctl_seq = 1;
        s.yaw_deg = 359.0;
        s.sp_att_deg = [0.0, 0.0, 1.0];
        t.push_sample(&s);
        assert!((t.rms_error(false)[2] - 2.0).abs() < 1e-3, "yaw error across 0/360 must be 2 deg");
    }
}
