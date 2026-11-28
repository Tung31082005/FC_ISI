use crate::param::{ParamCategory, ParamManager};
use crossbeam_channel::Sender;
use egui::{pos2, vec2, Color32, Frame, RichText, ScrollArea, Stroke, Ui};

const COL_NAME_W: f32 = 175.0;
const COL_VAL_W: f32 = 242.0;
const COL_DEF_W: f32 = 66.0;
const COL_RNG_W: f32 = 112.0;

fn fmt_compact_num(v: f32) -> String {
    if (v - v.round()).abs() < 1e-4 {
        format!("{:.0}", v.round())
    } else if (v * 100.0 - (v * 100.0).round()).abs() < 1e-3 {
        format!("{:.2}", v)
    } else {
        format!("{:.3}", v)
    }
}

pub fn render_param_view(
    ui: &mut Ui,
    param_mgr: &mut ParamManager,
    tx_cmd: &Sender<String>,
) {
    let total_h = ui.available_height();

    ui.horizontal_top(|ui| {
        // --- 1. LEFT CATEGORY SIDEBAR (Fixed Width: 236px, Full Height) ---
        ui.vertical(|ui| {
            ui.set_width(236.0_f32);
            Frame::default()
                .fill(Color32::from_rgb(0x0C, 0x12, 0x1E))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                .rounding(4.0_f32)
                .inner_margin(10.0_f32)
                .show(ui, |ui| {
                    ui.set_width(216.0_f32);
                    ui.set_min_height((total_h - 22.0_f32).max(200.0_f32));

                    ui.add_space(2.0_f32);
                    ui.label(
                        RichText::new("VEHICLE CONFIG")
                            .monospace()
                            .size(10.0_f32)
                            .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                    );
                    ui.label(
                        RichText::new("Parameters (QGC)")
                            .strong()
                            .size(14.0_f32)
                            .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                    );
                    ui.add_space(6.0_f32);
                    ui.separator();
                    ui.add_space(8.0_f32);

                    let categories = [
                        ParamCategory::All,
                        ParamCategory::Sensors,
                        ParamCategory::Attitude,
                        ParamCategory::Rate,
                        ParamCategory::Safety,
                        ParamCategory::Radio,
                    ];

                    for cat in categories {
                        let is_selected = param_mgr.selected_category == cat;
                        let count = param_mgr.category_count(cat);

                        let (bg, border, fg, count_col) = if is_selected {
                            (
                                Color32::from_rgb(0x16, 0x24, 0x3A),
                                Color32::from_rgb(0x38, 0xBD, 0xF8),
                                Color32::from_rgb(0xF8, 0xFA, 0xFC),
                                Color32::from_rgb(0x38, 0xBD, 0xF8),
                            )
                        } else {
                            (
                                Color32::from_rgb(0x0F, 0x17, 0x2A),
                                Color32::from_rgb(0x1E, 0x29, 0x3B),
                                Color32::from_rgb(0x94, 0xA3, 0xB8),
                                Color32::from_rgb(0x64, 0x74, 0x8B),
                            )
                        };

                        let (btn_rect, resp) = ui.allocate_exact_size(vec2(214.0_f32, 32.0_f32), egui::Sense::click());
                        let p = ui.painter();
                        let hover_bg = if resp.hovered() && !is_selected {
                            Color32::from_rgb(0x15, 0x20, 0x34)
                        } else {
                            bg
                        };
                        p.rect_filled(btn_rect, 4.0_f32, hover_bg);
                        p.rect_stroke(btn_rect, 4.0_f32, Stroke::new(1.0_f32, border));

                        // Left accent indicator when selected
                        if is_selected {
                            let bar_rect = egui::Rect::from_min_size(
                                pos2(btn_rect.left() + 1.0_f32, btn_rect.top() + 5.0_f32),
                                vec2(3.0_f32, btn_rect.height() - 10.0_f32),
                            );
                            p.rect_filled(bar_rect, 1.5_f32, Color32::from_rgb(0x38, 0xBD, 0xF8));
                        }

                        // Left-aligned icon + category name (with clipped width before count badge)
                        let cat_clip = egui::Rect::from_min_max(
                            pos2(btn_rect.left() + 10.0_f32, btn_rect.top()),
                            pos2(btn_rect.right() - 32.0_f32, btn_rect.bottom()),
                        );
                        p.with_clip_rect(cat_clip).text(
                            pos2(btn_rect.left() + 11.0_f32, btn_rect.center().y),
                            egui::Align2::LEFT_CENTER,
                            format!("{} {}", cat.icon(), cat.name()),
                            egui::FontId::monospace(10.2_f32),
                            fg,
                        );
                        // Right-aligned count badge
                        p.text(
                            pos2(btn_rect.right() - 10.0_f32, btn_rect.center().y),
                            egui::Align2::RIGHT_CENTER,
                            format!("{}", count),
                            egui::FontId::monospace(10.0_f32),
                            count_col,
                        );

                        if resp.clicked() {
                            param_mgr.selected_category = cat;
                        }
                        ui.add_space(4.0_f32);
                    }

                    ui.add_space(12.0_f32);
                    ui.separator();
                    ui.add_space(8.0_f32);

                    // Hardware Info Callout
                    Frame::default()
                        .fill(Color32::from_rgb(0x08, 0x0D, 0x16))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                        .rounding(4.0_f32)
                        .inner_margin(8.0_f32)
                        .show(ui, |ui| {
                            ui.set_width(178.0_f32);
                            ui.label(
                                RichText::new("FRAM STORAGE")
                                    .monospace()
                                    .size(9.5_f32)
                                    .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                            );
                            ui.add_space(2.0_f32);
                            ui.label(
                                RichText::new("• IC: Cypress FM25V02A (32KB)\n• Sector 2: 0x0800-0x3FFF\n• Security: IEEE 802.3 CRC32\n• Latency: < 1 µs Non-Volatile")
                                    .size(9.0_f32)
                                    .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                            );
                        });
                });
        });

        ui.add_space(6.0_f32);

        // --- 2. RIGHT MAIN PARAMETER WORKSPACE ---
        ui.vertical(|ui| {
            // TOP ACTION TOOLBAR
            Frame::default()
                .fill(Color32::from_rgb(0x0C, 0x12, 0x1E))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                .rounding(4.0_f32)
                .inner_margin(8.0_f32)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new("🔍")
                                .size(12.0_f32)
                                .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                        );
                        let search_resp = ui.add(
                            egui::TextEdit::singleline(&mut param_mgr.search_query)
                                .hint_text("Search parameter (e.g. CAL_MAG, PITCH, BAT)...")
                                .font(egui::TextStyle::Monospace)
                                .desired_width(250.0_f32),
                        );
                        if !param_mgr.search_query.is_empty() && ui.button("✕").clicked() {
                            param_mgr.search_query.clear();
                            search_resp.request_focus();
                        }

                        ui.add_space(8.0_f32);

                        // Right-aligned action buttons
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            // 1. Reset Defaults Button
                            let reset_btn = egui::Button::new(
                                RichText::new("⟲ Defaults")
                                    .monospace()
                                    .size(10.5_f32)
                                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                            )
                            .fill(Color32::from_rgb(0x1E, 0x29, 0x3B))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)))
                            .min_size(vec2(0.0_f32, 24.0_f32));

                            if ui.add(reset_btn).on_hover_text("Reset all parameters to factory defaults in Pixhawk FRAM").clicked() {
                                let _ = tx_cmd.send("param_reset\r\n".to_string());
                                param_mgr.status_msg = "Requested factory reset defaults...".to_string();
                            }

                            // 2. Save to FRAM Button (Emerald Accent)
                            let save_btn = egui::Button::new(
                                RichText::new("💾 Save to FRAM")
                                    .monospace()
                                    .strong()
                                    .size(10.5_f32)
                                    .color(Color32::from_rgb(0x06, 0x2E, 0x20)),
                            )
                            .fill(Color32::from_rgb(0x10, 0xB9, 0x81))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x05, 0x96, 0x69)))
                            .min_size(vec2(0.0_f32, 24.0_f32));

                            if ui.add(save_btn).on_hover_text("Commit in-RAM parameter changes to non-volatile FM25V02A FRAM Sector 2").clicked() {
                                let _ = tx_cmd.send("param_save\r\n".to_string());
                                param_mgr.status_msg = "Saving parameters to FRAM Sector 2...".to_string();
                            }

                            // 3. Refresh from FC Button
                            let refresh_btn = egui::Button::new(
                                RichText::new("🔄 Refresh from FC")
                                    .monospace()
                                    .size(10.5_f32)
                                    .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                            )
                            .fill(Color32::from_rgb(0x13, 0x1C, 0x2E))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x02, 0x84, 0xC7)))
                            .min_size(vec2(0.0_f32, 24.0_f32));

                            if ui.add(refresh_btn).on_hover_text("Query all flight parameters from Pixhawk over USB (param_list)").clicked() {
                                let _ = tx_cmd.send("param_list\r\n".to_string());
                                param_mgr.status_msg = "Fetching parameters from Pixhawk...".to_string();
                            }

                            // Status notification chip fills remaining middle space cleanly
                            let status_col = if param_mgr.status_is_err {
                                Color32::from_rgb(0xEF, 0x44, 0x44)
                            } else {
                                Color32::from_rgb(0x10, 0xB9, 0x81)
                            };
                            ui.add(
                                egui::Label::new(
                                    RichText::new(&param_mgr.status_msg)
                                        .monospace()
                                        .size(10.0_f32)
                                        .color(status_col),
                                )
                                .truncate(),
                            );
                        });
                    });
                });

            ui.add_space(6.0_f32);

            // PARAMETER LIST TABLE
            let filtered_indices = param_mgr.get_filtered_params();
            let table_min_h = (ui.available_height() - 4.0_f32).max(160.0_f32);

            Frame::default()
                .fill(Color32::from_rgb(0x09, 0x0D, 0x16))
                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                .rounding(4.0_f32)
                .inner_margin(8.0_f32)
                .show(ui, |ui| {
                    ui.set_min_height(table_min_h);

                    // Aligned Table Header Bar (matches row column widths + 6px row padding)
                    let table_avail_w = ui.available_width();
                    let row_inner_w = (table_avail_w - 22.0_f32).max(660.0_f32);
                    let desc_col_w = (row_inner_w - COL_NAME_W - COL_VAL_W - COL_DEF_W - COL_RNG_W - 24.0_f32).max(120.0_f32);

                    ui.horizontal(|ui| {
                        ui.add_space(7.0_f32);
                        let hdr = |ui: &mut Ui, w: f32, title: &str| {
                            ui.allocate_ui_with_layout(
                                vec2(w, 18.0_f32),
                                egui::Layout::left_to_right(egui::Align::Center),
                                |ui| {
                                    ui.set_width(w);
                                    ui.label(
                                        RichText::new(title)
                                            .monospace()
                                            .size(10.0_f32)
                                            .strong()
                                            .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                                    );
                                },
                            );
                        };
                        hdr(ui, COL_NAME_W, "ID / NAME");
                        hdr(ui, COL_VAL_W, "VALUE & CONTROLS");
                        hdr(ui, COL_DEF_W, "DEFAULT");
                        hdr(ui, COL_RNG_W, "RANGE");
                        hdr(ui, desc_col_w, "DESCRIPTION");
                    });
                    ui.add_space(2.0_f32);
                    ui.separator();
                    ui.add_space(2.0_f32);

                    if filtered_indices.is_empty() {
                        ui.add_space(36.0_f32);
                        ui.vertical_centered(|ui| {
                            ui.label(
                                RichText::new("No parameters match the current filter.")
                                    .monospace()
                                    .size(12.0_f32)
                                    .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                            );
                        });
                    } else {
                        ScrollArea::vertical()
                            .auto_shrink([false, false])
                            .show(ui, |ui| {
                                for &idx in &filtered_indices {
                                    let param = &mut param_mgr.params[idx];
                                    let is_mod = param.is_modified();

                                    let (row_bg, row_border) = if is_mod {
                                        (
                                            Color32::from_rgba_unmultiplied(0x45, 0x1A, 0x03, 0x45),
                                            Color32::from_rgba_unmultiplied(0xF5, 0x9E, 0x0B, 0x70),
                                        )
                                    } else {
                                        (
                                            Color32::from_rgba_unmultiplied(0x0C, 0x12, 0x1E, 0x40),
                                            Color32::from_rgb(0x1E, 0x29, 0x3B),
                                        )
                                    };

                                    Frame::default()
                                        .fill(row_bg)
                                        .stroke(Stroke::new(1.0_f32, row_border))
                                        .rounding(4.0_f32)
                                        .inner_margin(6.0_f32)
                                        .show(ui, |ui| {
                                            ui.set_width(row_inner_w);
                                            ui.horizontal(|ui| {
                                                // 1. ID & Name Column
                                                ui.allocate_ui_with_layout(
                                                    vec2(COL_NAME_W, 26.0_f32),
                                                    egui::Layout::left_to_right(egui::Align::Center),
                                                    |ui| {
                                                        ui.set_width(COL_NAME_W);
                                                        ui.label(
                                                            RichText::new(format!("[{:02}]", param.id))
                                                                .monospace()
                                                                .size(10.0_f32)
                                                                .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                                                        );
                                                        ui.add(
                                                            egui::Label::new(
                                                                RichText::new(&param.name)
                                                                    .monospace()
                                                                    .strong()
                                                                    .size(11.5_f32)
                                                                    .color(if is_mod {
                                                                        Color32::from_rgb(0xF5, 0x9E, 0x0B)
                                                                    } else {
                                                                        Color32::from_rgb(0xE2, 0xE8, 0xF0)
                                                                    }),
                                                            )
                                                            .truncate(),
                                                        );
                                                        if is_mod {
                                                            let (badge_rect, _) = ui.allocate_exact_size(vec2(12.0_f32, 12.0_f32), egui::Sense::hover());
                                                            ui.painter().circle_filled(badge_rect.center(), 3.5_f32, Color32::from_rgb(0xF5, 0x9E, 0x0B));
                                                        }
                                                    },
                                                );

                                                // 2. Value & Control Column
                                                ui.allocate_ui_with_layout(
                                                    vec2(COL_VAL_W, 26.0_f32),
                                                    egui::Layout::left_to_right(egui::Align::Center),
                                                    |ui| {
                                                        ui.set_width(COL_VAL_W);
                                                        if !param.options.is_empty() {
                                                            let mut current_opt_label = "Select...".to_string();
                                                            for opt in &param.options {
                                                                if (opt.value - param.val).abs() < 0.1_f32 {
                                                                    current_opt_label = opt.label.to_string();
                                                                    break;
                                                                }
                                                            }

                                                            let mut selected_new_val = None;
                                                            let combo_id = format!("param_combo_{}", param.id);
                                                            egui::ComboBox::from_id_source(combo_id)
                                                                .width(224.0_f32)
                                                                .selected_text(
                                                                    RichText::new(&current_opt_label)
                                                                        .monospace()
                                                                        .size(10.5_f32)
                                                                        .color(Color32::from_rgb(0x38, 0xBD, 0xF8)),
                                                                )
                                                                .show_ui(ui, |ui| {
                                                                    for opt in &param.options {
                                                                        let is_opt_selected = (opt.value - param.val).abs() < 0.1_f32;
                                                                        if ui.selectable_label(is_opt_selected, opt.label).clicked() {
                                                                            selected_new_val = Some(opt.value);
                                                                        }
                                                                    }
                                                                });

                                                            if let Some(new_val) = selected_new_val {
                                                                param.set_value(new_val);
                                                                let cmd = format!("param_set {} {:.4}\r\n", param.name, new_val);
                                                                let _ = tx_cmd.send(cmd);
                                                            }
                                                        } else {
                                                            let text_resp = ui.add(
                                                                egui::TextEdit::singleline(&mut param.edit_str)
                                                                    .font(egui::TextStyle::Monospace)
                                                                    .desired_width(86.0_f32),
                                                            );

                                                            if text_resp.changed() {
                                                                param.pending_set = true;
                                                            }

                                                            let enter_pressed = text_resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));

                                                            let (btn_bg, btn_fg) = if param.pending_set {
                                                                (Color32::from_rgb(0xF5, 0x9E, 0x0B), Color32::from_rgb(0x45, 0x1A, 0x03))
                                                            } else {
                                                                (Color32::from_rgb(0x13, 0x1C, 0x2E), Color32::from_rgb(0x94, 0xA3, 0xB8))
                                                            };

                                                            let set_btn = egui::Button::new(RichText::new("Set").monospace().size(10.0_f32).color(btn_fg))
                                                                .fill(btn_bg)
                                                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x33, 0x41, 0x55)))
                                                                .min_size(vec2(36.0_f32, 22.0_f32));

                                                            if ui.add(set_btn).clicked() || enter_pressed {
                                                                if let Ok(new_val) = param.edit_str.trim().parse::<f32>() {
                                                                    param.set_value(new_val);
                                                                    let cmd = format!("param_set {} {:.4}\r\n", param.name, param.val);
                                                                    let _ = tx_cmd.send(cmd);
                                                                }
                                                            }

                                                            let def_btn = egui::Button::new(RichText::new("⟲").monospace().size(10.5_f32).color(Color32::from_rgb(0x64, 0x74, 0x8B)))
                                                                .fill(Color32::from_rgb(0x0C, 0x12, 0x1E))
                                                                .stroke(Stroke::new(1.0_f32, Color32::from_rgb(0x1E, 0x29, 0x3B)))
                                                                .min_size(vec2(24.0_f32, 22.0_f32));
                                                            if ui.add(def_btn).on_hover_text("Restore default value").clicked() {
                                                                param.set_value(param.default_val);
                                                                let cmd = format!("param_set {} {:.4}\r\n", param.name, param.val);
                                                                let _ = tx_cmd.send(cmd);
                                                            }
                                                        }
                                                    },
                                                );

                                                // 3. Default Column
                                                ui.allocate_ui_with_layout(
                                                    vec2(COL_DEF_W, 26.0_f32),
                                                    egui::Layout::left_to_right(egui::Align::Center),
                                                    |ui| {
                                                        ui.set_width(COL_DEF_W);
                                                        ui.label(
                                                            RichText::new(fmt_compact_num(param.default_val))
                                                                .monospace()
                                                                .size(10.0_f32)
                                                                .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                                                        );
                                                    },
                                                );

                                                // 4. Range Column
                                                ui.allocate_ui_with_layout(
                                                    vec2(COL_RNG_W, 26.0_f32),
                                                    egui::Layout::left_to_right(egui::Align::Center),
                                                    |ui| {
                                                        ui.set_width(COL_RNG_W);
                                                        ui.add(
                                                            egui::Label::new(
                                                                RichText::new(format!("[{}, {}]", fmt_compact_num(param.min_val), fmt_compact_num(param.max_val)))
                                                                    .monospace()
                                                                    .size(9.5_f32)
                                                                    .color(Color32::from_rgb(0x64, 0x74, 0x8B)),
                                                            )
                                                            .truncate(),
                                                        );
                                                    },
                                                );

                                                // 5. Description Column
                                                ui.allocate_ui_with_layout(
                                                    vec2(desc_col_w, 26.0_f32),
                                                    egui::Layout::left_to_right(egui::Align::Center),
                                                    |ui| {
                                                        ui.set_width(desc_col_w);
                                                        let desc_text = if param.unit.is_empty() {
                                                            param.description.to_string()
                                                        } else {
                                                            format!("{} [{}]", param.description, param.unit)
                                                        };
                                                        ui.add(
                                                            egui::Label::new(
                                                                RichText::new(desc_text)
                                                                    .size(10.0_f32)
                                                                    .color(Color32::from_rgb(0x94, 0xA3, 0xB8)),
                                                            )
                                                            .truncate(),
                                                        );
                                                    },
                                                );
                                            });
                                        });
                                    ui.add_space(3.0_f32);
                                }
                            });
                    }
                });
        });
    });
}
