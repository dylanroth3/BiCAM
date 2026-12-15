//! The small outline pictures on the top toolbars. They are drawn line by line, so they are sharp at any size
//! and take the colour of the words beside them.

use eframe::egui;
use egui::{Color32, Pos2, Rect, Response, Sense, Shape, Stroke, Ui, Vec2};

#[derive(Clone, Copy, PartialEq)]
pub enum Icon {
    /// A blank page.
    New,
    /// A folder.
    Open,
    /// A disk.
    Save,
    /// A magnifying glass.
    Find,
    /// Lines of a page, and an arrow to one of them.
    GoTo,
    /// A tick in a ring: nothing is wrong.
    Check,
    /// A warning triangle.
    Alert,
    /// A speech bubble.
    Comment,
    /// A numbered list.
    Renumber,
    /// A shape, and an arrow to where it goes.
    Transform,
    /// An arrow that turns back.
    Undo,
    /// Out of the tray: to the machine.
    Send,
    /// Into the tray: from the machine.
    Receive,
    /// A pencil.
    Pencil,
    /// Into a box: a drawing brought in.
    Import,
    /// A page of program.
    Program,
    /// A clipboard: the setup sheet.
    Sheet,
    /// A clock: how long the program runs.
    Clock,
    /// Start the simulation.
    Play,
    /// Hold the simulation where it is.
    Pause,
}

/// Draw an icon in a square.
pub fn paint(p: &egui::Painter, r: Rect, icon: Icon, c: Color32) {
    let s = Stroke::new(1.35_f32, c);
    let at = |x: f32, y: f32| Pos2::new(r.left() + r.width() * x, r.top() + r.height() * y);
    let line = |pts: &[(f32, f32)]| {
        p.add(Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), s));
    };
    let closed = |pts: &[(f32, f32)]| {
        p.add(Shape::closed_line(pts.iter().map(|q| at(q.0, q.1)).collect(), s));
    };
    let ring = |x: f32, y: f32, radius: f32| {
        p.circle_stroke(at(x, y), r.width() * radius, s);
    };
    // (part of a circle, from one angle round to another, in degrees clockwise from the right)
    let arc = |x: f32, y: f32, radius: f32, from: f32, to: f32| {
        let n = 12;
        let pts: Vec<(f32, f32)> = (0..=n)
            .map(|k| {
                let a = (from + (to - from) * k as f32 / n as f32).to_radians();
                (x + radius * a.cos(), y + radius * a.sin())
            })
            .collect();
        p.add(Shape::line(pts.iter().map(|q| at(q.0, q.1)).collect(), s));
    };
    let page = || {
        closed(&[(0.2, 0.06), (0.6, 0.06), (0.82, 0.28), (0.82, 0.94), (0.2, 0.94)]);
        line(&[(0.6, 0.06), (0.6, 0.28), (0.82, 0.28)]);
    };
    let tray = || line(&[(0.08, 0.6), (0.08, 0.92), (0.92, 0.92), (0.92, 0.6)]);
    match icon {
        Icon::New => page(),
        Icon::Open => {
            closed(&[(0.06, 0.84), (0.06, 0.16), (0.38, 0.16), (0.48, 0.3), (0.94, 0.3), (0.94, 0.84)]);
        }
        Icon::Save => {
            closed(&[(0.08, 0.08), (0.72, 0.08), (0.92, 0.28), (0.92, 0.92), (0.08, 0.92)]);
            line(&[(0.3, 0.08), (0.3, 0.34), (0.66, 0.34), (0.66, 0.08)]);
            line(&[(0.26, 0.92), (0.26, 0.58), (0.74, 0.58), (0.74, 0.92)]);
        }
        Icon::Find => {
            ring(0.42, 0.42, 0.31);
            line(&[(0.65, 0.65), (0.94, 0.94)]);
        }
        Icon::GoTo => {
            line(&[(0.06, 0.2), (0.94, 0.2)]);
            line(&[(0.06, 0.5), (0.5, 0.5)]);
            line(&[(0.06, 0.8), (0.36, 0.8)]);
            line(&[(0.56, 0.8), (0.94, 0.8)]);
            line(&[(0.78, 0.64), (0.94, 0.8), (0.78, 0.96)]);
        }
        Icon::Check => {
            ring(0.5, 0.5, 0.43);
            line(&[(0.3, 0.52), (0.44, 0.66), (0.71, 0.36)]);
        }
        Icon::Alert => {
            closed(&[(0.5, 0.08), (0.95, 0.9), (0.05, 0.9)]);
            line(&[(0.5, 0.38), (0.5, 0.62)]);
            p.circle_filled(at(0.5, 0.76), r.width() * 0.06, c);
        }
        Icon::Comment => {
            closed(&[(0.06, 0.12), (0.94, 0.12), (0.94, 0.7), (0.5, 0.7), (0.28, 0.92), (0.28, 0.7), (0.06, 0.7)]);
            line(&[(0.26, 0.32), (0.74, 0.32)]);
            line(&[(0.26, 0.5), (0.6, 0.5)]);
        }
        Icon::Renumber => {
            for y in [0.2, 0.5, 0.8] {
                line(&[(0.06, y), (0.24, y)]);
                line(&[(0.42, y), (0.94, y)]);
            }
        }
        Icon::Transform => {
            closed(&[(0.06, 0.5), (0.5, 0.5), (0.5, 0.94), (0.06, 0.94)]);
            line(&[(0.58, 0.42), (0.92, 0.08)]);
            line(&[(0.62, 0.08), (0.92, 0.08), (0.92, 0.38)]);
        }
        Icon::Undo => {
            line(&[(0.1, 0.36), (0.62, 0.36)]);
            arc(0.62, 0.6, 0.24, -90.0, 90.0);
            line(&[(0.62, 0.84), (0.3, 0.84)]);
            line(&[(0.3, 0.16), (0.1, 0.36), (0.3, 0.56)]);
        }
        Icon::Send => {
            tray();
            line(&[(0.5, 0.7), (0.5, 0.08)]);
            line(&[(0.28, 0.3), (0.5, 0.08), (0.72, 0.3)]);
        }
        Icon::Receive => {
            tray();
            line(&[(0.5, 0.06), (0.5, 0.68)]);
            line(&[(0.28, 0.46), (0.5, 0.68), (0.72, 0.46)]);
        }
        Icon::Pencil => {
            closed(&[(0.1, 0.9), (0.16, 0.64), (0.7, 0.1), (0.9, 0.3), (0.36, 0.84)]);
            line(&[(0.58, 0.22), (0.78, 0.42)]);
        }
        Icon::Import => {
            line(&[(0.3, 0.42), (0.08, 0.42), (0.08, 0.92), (0.92, 0.92), (0.92, 0.42), (0.7, 0.42)]);
            line(&[(0.5, 0.04), (0.5, 0.68)]);
            line(&[(0.32, 0.5), (0.5, 0.68), (0.68, 0.5)]);
        }
        Icon::Program => {
            page();
            line(&[(0.34, 0.5), (0.68, 0.5)]);
            line(&[(0.34, 0.66), (0.68, 0.66)]);
            line(&[(0.34, 0.8), (0.54, 0.8)]);
        }
        Icon::Sheet => {
            closed(&[(0.14, 0.16), (0.86, 0.16), (0.86, 0.95), (0.14, 0.95)]);
            closed(&[(0.36, 0.05), (0.64, 0.05), (0.64, 0.26), (0.36, 0.26)]);
            line(&[(0.3, 0.46), (0.7, 0.46)]);
            line(&[(0.3, 0.62), (0.7, 0.62)]);
            line(&[(0.3, 0.78), (0.54, 0.78)]);
        }
        // (these two are solid, as they are on anything that plays)
        Icon::Play => {
            p.add(Shape::convex_polygon(vec![at(0.28, 0.14), at(0.86, 0.5), at(0.28, 0.86)], c, Stroke::NONE));
        }
        Icon::Pause => {
            for x in [0.22_f32, 0.6] {
                p.rect_filled(Rect::from_min_max(at(x, 0.16), at(x + 0.18, 0.84)), 1.0, c);
            }
        }
        Icon::Clock => {
            ring(0.5, 0.5, 0.43);
            line(&[(0.5, 0.24), (0.5, 0.5), (0.68, 0.62)]);
        }
    }
}

/// An icon standing beside some words, to be looked at and not clicked.
pub fn mark(ui: &mut Ui, icon: Icon, colour: Color32) {
    let (rect, _) = ui.allocate_exact_size(Vec2::splat(13.0), Sense::hover());
    if ui.is_rect_visible(rect) {
        paint(ui.painter(), rect, icon, colour);
    }
}

/// A toolbar's button: a picture with its name beside it.
pub struct IconButton<'a> {
    icon: Icon,
    label: &'a str,
    named: bool,
    size: f32,
    colour: Option<Color32>,
    framed: bool,
    tall: f32,
}

impl<'a> IconButton<'a> {
    /// The space at each side of a button, how big its picture is, and the space between picture and name.
    const PAD: f32 = 4.0;
    const SIDE: f32 = 14.0;
    const GAP: f32 = 6.0;

    pub fn new(icon: Icon, label: &'a str) -> Self {
        Self { icon, label, named: true, size: 14.0, colour: None, framed: false, tall: 28.0 }
    }

    /// How big the name is written.
    pub fn size(mut self, size: f32) -> Self {
        self.size = size;
        self
    }

    /// How wide a button with this name would be: for a toolbar to see what it has room for.
    pub fn width(ui: &Ui, label: &str, size: f32, named: bool) -> f32 {
        let words = if named { Self::GAP + ui.fonts(|f| f.layout_no_wrap(label.to_string(), egui::FontId::proportional(size), Color32::PLACEHOLDER).size().x) } else { 0.0 };
        Self::PAD * 2.0 + Self::SIDE + words
    }

    /// Whether the name is written beside the picture. Where there is no room for it the picture stands alone,
    /// and the name is still what a screen reader says.
    pub fn named(mut self, named: bool) -> Self {
        self.named = named;
        self
    }

    /// A colour of its own, where the button says something by it: the colour of the words otherwise.
    pub fn colour(mut self, colour: Option<Color32>) -> Self {
        self.colour = colour;
        self
    }

    /// Drawn as a button with a face of its own, where it stands among ordinary buttons and not on a toolbar.
    pub fn framed(mut self, framed: bool) -> Self {
        self.framed = framed;
        self
    }

    /// How tall the button is: a toolbar's height unless said.
    pub fn height(mut self, tall: f32) -> Self {
        self.tall = tall;
        self
    }
}

impl egui::Widget for IconButton<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        let (pad, side, gap) = (if self.framed { 8.0 } else { Self::PAD }, Self::SIDE, Self::GAP);
        let words = self.named.then(|| ui.painter().layout_no_wrap(self.label.to_string(), egui::FontId::proportional(self.size), Color32::PLACEHOLDER));
        let width = pad * 2.0 + side + words.as_ref().map_or(0.0, |w| gap + w.size().x);
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, self.tall), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), self.label));
        if ui.is_rect_visible(rect) {
            let look = ui.style().interact(&resp);
            if self.framed {
                ui.painter().rect(rect, 5.0, look.weak_bg_fill, look.bg_stroke);
            } else if resp.hovered() || resp.is_pointer_button_down_on() || resp.has_focus() {
                ui.painter().rect_filled(rect, 5.0, look.weak_bg_fill);
            }
            let ink = self.colour.unwrap_or(look.text_color());
            let square = Rect::from_min_size(Pos2::new(rect.left() + pad, rect.center().y - side / 2.0), Vec2::splat(side));
            paint(ui.painter(), square, self.icon, ink);
            if let Some(words) = words {
                let at = Pos2::new(square.right() + gap, rect.center().y - words.size().y / 2.0);
                ui.painter().galley(at, words, ink);
            }
        }
        resp
    }
}

/// A small rounded badge that says how something stands: a dot of its colour, and a word or two. It is clicked
/// like a button.
pub struct Pill<'a> {
    text: &'a str,
    colour: Color32,
    named: bool,
}

impl<'a> Pill<'a> {
    const PAD: f32 = 8.0;
    const DOT: f32 = 6.0;
    const GAP: f32 = 5.0;
    const WORDS: f32 = 12.0;

    pub fn new(text: &'a str, colour: Color32) -> Self {
        Self { text, colour, named: true }
    }

    /// Whether the words are written beside the dot. Where there is no room for them the dot stands alone, and
    /// the words are still what a screen reader says.
    pub fn named(mut self, named: bool) -> Self {
        self.named = named;
        self
    }

    /// How wide a badge with these words would be.
    pub fn width(ui: &Ui, text: &str, named: bool) -> f32 {
        let words = if named { Self::GAP + ui.fonts(|f| f.layout_no_wrap(text.to_string(), egui::FontId::proportional(Self::WORDS), Color32::PLACEHOLDER).size().x) } else { 0.0 };
        Self::PAD * 2.0 + Self::DOT + words
    }
}

impl egui::Widget for Pill<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        let words = self.named.then(|| ui.painter().layout_no_wrap(self.text.to_string(), egui::FontId::proportional(Self::WORDS), Color32::PLACEHOLDER));
        let width = Self::PAD * 2.0 + Self::DOT + words.as_ref().map_or(0.0, |w| Self::GAP + w.size().x);
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 20.0), Sense::click());
        resp.widget_info(|| egui::WidgetInfo::labeled(egui::WidgetType::Button, ui.is_enabled(), self.text));
        if ui.is_rect_visible(rect) {
            // (a wash of its colour on the bar it stands on, deeper under the pointer, with a rim of the same)
            let wash = if resp.hovered() || resp.is_pointer_button_down_on() { 0.3 } else { 0.16 };
            let round = rect.height() / 2.0;
            ui.painter().rect(rect, round, self.colour.gamma_multiply(wash), Stroke::new(1.0_f32, self.colour.gamma_multiply(0.45)));
            let dot = Pos2::new(rect.left() + Self::PAD + Self::DOT / 2.0, rect.center().y);
            ui.painter().circle_filled(dot, Self::DOT / 2.0, self.colour);
            if let Some(words) = words {
                let at = Pos2::new(dot.x + Self::DOT / 2.0 + Self::GAP, rect.center().y - words.size().y / 2.0);
                ui.painter().galley(at, words, self.colour);
            }
        }
        resp
    }
}

/// A tick box that is filled with the accent colour when it is on, so what is on is seen at a glance.
pub struct TickBox<'a> {
    on: &'a mut bool,
    label: &'a str,
    accent: Color32,
}

impl<'a> TickBox<'a> {
    const SIDE: f32 = 14.0;
    const GAP: f32 = 6.0;

    pub fn new(on: &'a mut bool, label: &'a str, accent: Color32) -> Self {
        Self { on, label, accent }
    }
}

impl egui::Widget for TickBox<'_> {
    fn ui(self, ui: &mut Ui) -> Response {
        let words = ui.painter().layout_no_wrap(self.label.to_string(), egui::TextStyle::Button.resolve(ui.style()), Color32::PLACEHOLDER);
        let size = Vec2::new(Self::SIDE + Self::GAP + words.size().x, ui.spacing().interact_size.y.max(words.size().y));
        let (rect, mut resp) = ui.allocate_exact_size(size, Sense::click());
        if resp.clicked() {
            *self.on = !*self.on;
            resp.mark_changed();
        }
        let on = *self.on;
        resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::Checkbox, ui.is_enabled(), on, self.label));
        if ui.is_rect_visible(rect) {
            let look = ui.style().interact(&resp);
            let square = Rect::from_min_size(Pos2::new(rect.left(), rect.center().y - Self::SIDE / 2.0), Vec2::splat(Self::SIDE));
            if on {
                let under = resp.hovered() || resp.is_pointer_button_down_on();
                ui.painter().rect_filled(square, 3.5, if under { self.accent } else { self.accent.gamma_multiply(0.88) });
                // (the tick is dark on a light accent and white on a dark one)
                let light = 0.299 * self.accent.r() as f32 + 0.587 * self.accent.g() as f32 + 0.114 * self.accent.b() as f32 > 140.0;
                let ink = if light { Color32::from_rgb(12, 20, 26) } else { Color32::WHITE };
                let at = |x: f32, y: f32| Pos2::new(square.left() + Self::SIDE * x, square.top() + Self::SIDE * y);
                ui.painter().add(Shape::line(vec![at(0.22, 0.52), at(0.42, 0.72), at(0.79, 0.29)], Stroke::new(1.8_f32, ink)));
            } else {
                ui.painter().rect(square, 3.5, look.bg_fill, Stroke::new(1.0_f32, look.fg_stroke.color.gamma_multiply(0.45)));
            }
            ui.painter().galley(Pos2::new(square.right() + Self::GAP, rect.center().y - words.size().y / 2.0), words, look.text_color());
        }
        resp
    }
}
