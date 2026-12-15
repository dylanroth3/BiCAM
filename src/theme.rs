//! The look of the window: its colours, and how round its corners are. Both layouts are drawn with these, so
//! they look like one program.
//!
//! The dark colours are a deep blue-grey with a cyan accent: the panels a shade lighter than the viewer they
//! frame, and what stands on a panel (a card, a menu, a window) a shade lighter again.

use eframe::egui;
use egui::{Color32, Rounding, Stroke, Visuals};

const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

/// The colours the window is drawn in that the toolkit has no name of its own for.
#[derive(Clone, Copy)]
pub struct Theme {
    /// What marks the thing in front: the tab that is open, the button that is on.
    pub accent: Color32,
    /// All is well: nothing wrong was found, the machine is connected.
    pub ok: Color32,
}

impl Theme {
    pub fn new(dark: bool) -> Self {
        if dark {
            Self { accent: rgb(64, 196, 226), ok: rgb(92, 200, 146) }
        } else {
            Self { accent: rgb(0, 132, 176), ok: rgb(22, 140, 84) }
        }
    }
}

/// The toolkit's own colours, for dark or light.
pub fn visuals(dark: bool) -> Visuals {
    let mut v = if dark { Visuals::dark() } else { Visuals::light() };
    let round = Rounding::same(5.0);
    v.window_rounding = Rounding::same(8.0);
    v.menu_rounding = Rounding::same(6.0);
    for w in [&mut v.widgets.noninteractive, &mut v.widgets.inactive, &mut v.widgets.hovered, &mut v.widgets.active, &mut v.widgets.open] {
        w.rounding = round;
    }
    if !dark {
        v.hyperlink_color = Theme::new(false).accent;
        // (the toolkit's own is a see-through tint, which is black where there is nothing under it: the tab strip)
        v.faint_bg_color = rgb(234, 237, 241);
        return v;
    }
    let panel = rgb(22, 27, 32);
    let raised = rgb(27, 35, 44);
    let edge = rgb(41, 49, 58);
    v.panel_fill = panel;
    v.window_fill = raised;
    v.window_stroke = Stroke::new(1.0_f32, edge);
    // (what is sunk into a panel: a box to type in, a list, the viewer)
    v.extreme_bg_color = rgb(15, 21, 26);
    v.faint_bg_color = rgb(26, 34, 41);
    v.code_bg_color = raised;
    v.hyperlink_color = Theme::new(true).accent;
    v.warn_fg_color = rgb(232, 176, 76);
    v.error_fg_color = rgb(240, 106, 106);
    v.selection.bg_fill = rgb(30, 61, 80);
    v.selection.stroke = Stroke::new(1.0_f32, rgb(168, 216, 238));
    v.window_shadow = egui::epaint::Shadow { offset: egui::vec2(0.0, 8.0), blur: 22.0, spread: 0.0, color: Color32::from_black_alpha(110) };
    v.popup_shadow = egui::epaint::Shadow { offset: egui::vec2(0.0, 4.0), blur: 12.0, spread: 0.0, color: Color32::from_black_alpha(100) };

    let w = &mut v.widgets;
    // what is only read: plain text, a separator, the rim of a group
    w.noninteractive.bg_fill = raised;
    w.noninteractive.weak_bg_fill = panel;
    w.noninteractive.bg_stroke = Stroke::new(1.0_f32, edge);
    w.noninteractive.fg_stroke = Stroke::new(1.0_f32, rgb(186, 196, 207));
    // a button as it stands, with the pointer over it, pressed, and with its menu open
    w.inactive.weak_bg_fill = rgb(32, 41, 51);
    w.inactive.bg_fill = rgb(44, 55, 67);
    w.inactive.bg_stroke = Stroke::NONE;
    w.inactive.fg_stroke = Stroke::new(1.0_f32, rgb(204, 212, 221));
    w.hovered.weak_bg_fill = rgb(41, 52, 64);
    w.hovered.bg_fill = rgb(54, 68, 83);
    w.hovered.bg_stroke = Stroke::new(1.0_f32, rgb(66, 82, 99));
    w.hovered.fg_stroke = Stroke::new(1.5_f32, rgb(234, 239, 245));
    w.active.weak_bg_fill = rgb(30, 61, 80);
    w.active.bg_fill = rgb(30, 61, 80);
    w.active.bg_stroke = Stroke::new(1.0_f32, rgb(78, 168, 200));
    w.active.fg_stroke = Stroke::new(2.0_f32, Color32::WHITE);
    w.open.weak_bg_fill = rgb(27, 42, 56);
    w.open.bg_fill = raised;
    w.open.bg_stroke = Stroke::new(1.0_f32, edge);
    w.open.fg_stroke = Stroke::new(1.0_f32, rgb(214, 222, 231));
    v
}

/// Dress the window in these colours.
pub fn apply(ctx: &egui::Context, dark: bool) {
    ctx.set_visuals(visuals(dark));
}
