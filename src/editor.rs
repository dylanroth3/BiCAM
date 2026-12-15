//! The code editor widget: syntax highlighting, line-number gutter,
//! diagnostics underlines, find-match highlights, hover help, and the menu a right click brings up to
//! cut, copy and paste.

use crate::gcode::complete::{complete, next_line_number, uses_padded_codes, Suggestion};
use crate::gcode::parse::{code_key, parse_line, TokenKind};
use crate::gcode::reference::{letter_info, lookup, lookup_any, Dialect};
use crate::gcode::{Analysis, Severity};
use eframe::egui;
use egui::text::{CCursor, CCursorRange, LayoutJob, LayoutSection, TextFormat};
use egui::{Align, Align2, Color32, FontId, Galley, Id, Rect, Shape, Stroke, Ui};
use std::collections::hash_map::DefaultHasher;
use std::hash::{Hash, Hasher};
use std::sync::Arc;

#[derive(Clone, Copy)]
pub struct Palette {
    pub text: Color32,
    pub comment: Color32,
    pub g_code: Color32,
    pub m_code: Color32,
    pub axis: Color32,
    pub arc: Color32,
    pub feed: Color32,
    pub spindle: Color32,
    pub tool: Color32,
    pub line_no: Color32,
    pub param: Color32,
    pub macro_: Color32,
    pub error: Color32,
    pub warning: Color32,
    pub info: Color32,
    pub gutter_bg: Color32,
    pub gutter_text: Color32,
    pub current_line: Color32,
    pub find_match: Color32,
    pub sim_line: Color32,
}

impl Palette {
    pub fn new(dark: bool) -> Self {
        if dark {
            Self {
                text: Color32::from_rgb(204, 212, 221),
                comment: Color32::from_rgb(122, 170, 122),
                g_code: Color32::from_rgb(92, 172, 220),
                m_code: Color32::from_rgb(214, 116, 132),
                axis: Color32::from_rgb(222, 216, 164),
                arc: Color32::from_rgb(96, 190, 178),
                feed: Color32::from_rgb(222, 156, 124),
                spindle: Color32::from_rgb(222, 204, 124),
                tool: Color32::from_rgb(240, 198, 116),
                line_no: Color32::from_rgb(134, 146, 160),
                param: Color32::from_rgb(156, 220, 254),
                macro_: Color32::from_rgb(190, 170, 250),
                error: Color32::from_rgb(244, 71, 71),
                warning: Color32::from_rgb(230, 180, 60),
                info: Color32::from_rgb(90, 170, 240),
                gutter_bg: Color32::from_rgb(24, 30, 36),
                gutter_text: Color32::from_rgb(108, 120, 132),
                current_line: Color32::from_rgb(31, 39, 47),
                find_match: Color32::from_rgba_unmultiplied(255, 200, 0, 70),
                sim_line: Color32::from_rgba_unmultiplied(80, 200, 120, 45),
            }
        } else {
            Self {
                text: Color32::from_rgb(30, 30, 30),
                comment: Color32::from_rgb(0, 128, 0),
                g_code: Color32::from_rgb(0, 80, 200),
                m_code: Color32::from_rgb(160, 30, 160),
                axis: Color32::from_rgb(120, 80, 0),
                arc: Color32::from_rgb(0, 130, 120),
                feed: Color32::from_rgb(180, 70, 20),
                spindle: Color32::from_rgb(150, 110, 0),
                tool: Color32::from_rgb(200, 30, 30),
                line_no: Color32::from_rgb(140, 140, 140),
                param: Color32::from_rgb(0, 100, 150),
                macro_: Color32::from_rgb(100, 60, 200),
                error: Color32::from_rgb(210, 30, 30),
                warning: Color32::from_rgb(180, 120, 0),
                info: Color32::from_rgb(20, 110, 200),
                gutter_bg: Color32::from_rgb(243, 243, 243),
                gutter_text: Color32::from_rgb(140, 140, 140),
                current_line: Color32::from_rgb(234, 236, 242),
                find_match: Color32::from_rgba_unmultiplied(255, 190, 0, 110),
                sim_line: Color32::from_rgba_unmultiplied(40, 170, 90, 50),
            }
        }
    }

    pub fn severity(&self, s: Severity) -> Color32 {
        match s {
            Severity::Error => self.error,
            Severity::Warning => self.warning,
            Severity::Info => self.info,
        }
    }

    fn word(&self, letter: char) -> Color32 {
        match letter {
            'G' => self.g_code,
            'M' => self.m_code,
            'X' | 'Y' | 'Z' | 'A' | 'B' | 'C' | 'U' | 'V' | 'W' | 'E' => self.axis,
            'I' | 'J' | 'K' | 'R' => self.arc,
            'F' => self.feed,
            'S' => self.spindle,
            'T' | 'H' | 'D' => self.tool,
            'N' | 'O' => self.line_no,
            _ => self.param,
        }
    }
}

/// Build the highlighted layout for a whole program.
pub fn highlight(text: &str, font: &FontId, pal: &Palette, analysis: Option<&Analysis>) -> LayoutJob {
    let mut job = LayoutJob {
        text: text.to_owned(),
        ..Default::default()
    };
    job.wrap.max_width = f32::INFINITY;
    let fmt = |color: Color32, underline: Option<Color32>| TextFormat {
        font_id: font.clone(),
        color,
        underline: underline.map(|c| Stroke::new(1.5_f32, c)).unwrap_or(Stroke::NONE),
        ..Default::default()
    };

    // diagnostics are sorted by line
    let diags = analysis.map(|a| a.diagnostics.as_slice()).unwrap_or(&[]);
    let mut di = 0;

    let push = |job: &mut LayoutJob, start: usize, end: usize, format: TextFormat| {
        if start >= end {
            return;
        }
        if let Some(last) = job.sections.last_mut() {
            if last.byte_range.end == start && last.format == format {
                last.byte_range.end = end;
                return;
            }
        }
        job.sections.push(LayoutSection { leading_space: 0.0, byte_range: start..end, format });
    };

    let mut offset = 0;
    for (ln, raw) in text.split('\n').enumerate() {
        while di < diags.len() && diags[di].line < ln {
            di += 1;
        }
        let mut dj = di;
        while dj < diags.len() && diags[dj].line == ln {
            dj += 1;
        }
        let line_diags = &diags[di..dj];

        let line = parse_line(raw);
        for t in &line.tokens {
            let color = match t.kind {
                TokenKind::Whitespace => pal.text,
                TokenKind::Comment => pal.comment,
                TokenKind::LineNumber => pal.line_no,
                TokenKind::Word | TokenKind::MacroWord | TokenKind::Flag => pal.word(t.letter),
                TokenKind::BlockDelete | TokenKind::Percent | TokenKind::Checksum => pal.line_no,
                TokenKind::Macro => pal.macro_,
                TokenKind::Text => pal.comment,
                TokenKind::Error => pal.error,
            };
            let mut underline = None;
            if t.kind != TokenKind::Whitespace {
                // most severe diagnostic touching this token wins
                for d in line_diags {
                    let hit = d.end == usize::MAX || (d.start < t.end && d.end > t.start);
                    if hit {
                        underline = Some(pal.severity(d.severity));
                        break;
                    }
                }
            }
            push(&mut job, offset + t.start, offset + t.end, fmt(color, underline));
        }
        offset += raw.len();
        if offset < text.len() {
            push(&mut job, offset, offset + 1, fmt(pal.text, None));
            offset += 1;
        }
    }
    job
}

#[derive(Default)]
pub struct EditorState {
    cache: Option<(u64, Arc<Galley>)>,
    /// Select this char range and focus the editor on the next frame.
    pub pending_cursor: Option<(usize, usize)>,
    /// Scroll this line into view on the next frame.
    pub scroll_to_line: Option<usize>,
    pub cursor_line: usize,
    pub cursor_col: usize,
    /// Selection as a sorted char range.
    pub selection: (usize, usize),
    /// The predictive-text list, when it is up.
    popup: Option<Popup>,
    /// The word (start, text) whose list the user closed with Escape.
    dismissed: Option<(usize, String)>,
    /// A suggestion clicked with the mouse, to take on the next frame.
    clicked: Option<usize>,
}

/// Suggestions for the word being typed.
struct Popup {
    /// Char range of the word in the whole text.
    start: usize,
    end: usize,
    typed: String,
    items: Vec<Suggestion>,
    selected: usize,
    /// Nothing to choose: it only says what the finished code takes.
    reminder: bool,
}

pub struct EditorParams<'a> {
    pub id: Id,
    pub font_size: f32,
    pub dark: bool,
    pub dialect: Dialect,
    pub analysis: &'a Analysis,
    /// Bumped whenever `analysis` is recomputed.
    pub analysis_rev: u64,
    /// Find matches as char ranges.
    pub matches: &'a [(usize, usize)],
    /// Line the simulation is currently executing.
    pub sim_line: Option<usize>,
    /// Offer completions for codes as they are typed.
    pub predict: bool,
}

pub struct EditorOutput {
    pub changed: bool,
}

/// What was chosen from the menu a right click on the program brings up.
#[derive(Clone, Copy)]
enum Chosen {
    Cut,
    Copy,
    Paste,
    SelectAll,
}

pub fn show(ui: &mut Ui, text: &mut String, st: &mut EditorState, p: EditorParams<'_>) -> EditorOutput {
    let pal = Palette::new(p.dark);
    let font = FontId::monospace(p.font_size);
    let mut changed = false;

    // ---- predictive text: keys that belong to the list, before the editor sees them
    if !p.predict {
        st.popup = None;
    }
    let mut accept: Option<usize> = st.clicked.take();
    if let Some(pop) = st.popup.as_mut().filter(|pop| !pop.reminder) {
        let n = pop.items.len();
        ui.input_mut(|i| {
            if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowDown) {
                pop.selected = (pop.selected + 1) % n;
            }
            if i.consume_key(egui::Modifiers::NONE, egui::Key::ArrowUp) {
                pop.selected = (pop.selected + n - 1) % n;
            }
            if i.consume_key(egui::Modifiers::NONE, egui::Key::Tab) {
                accept = Some(pop.selected);
            }
            // Enter takes the suggestion, unless it is already what was typed:
            // then Enter is just Enter
            let same = pop.items[pop.selected].insert.eq_ignore_ascii_case(&pop.typed);
            if !same && i.consume_key(egui::Modifiers::NONE, egui::Key::Enter) {
                accept = Some(pop.selected);
            }
        });
        if ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape)) {
            st.dismissed = Some((pop.start, pop.typed.clone()));
            st.popup = None;
            accept = None;
        }
    }
    if let (Some(k), Some(pop)) = (accept, st.popup.take()) {
        if let Some(item) = pop.items.get(k) {
            let (a, b) = (char_to_byte(text, pop.start), char_to_byte(text, pop.end));
            // a space after it, ready for the next word, unless one is there already
            let space = if text[b..].starts_with(' ') { "" } else { " " };
            let new = format!("{}{}", item.insert, space);
            text.replace_range(a..b, &new);
            let at = pop.start + new.chars().count() + usize::from(space.is_empty());
            st.pending_cursor = Some((at, at));
            st.dismissed = None;
            changed = true;
        }
    }

    if let Some((a, b)) = st.pending_cursor.take() {
        let mut state = egui::TextEdit::load_state(ui.ctx(), p.id).unwrap_or_default();
        state
            .cursor
            .set_char_range(Some(CCursorRange::two(CCursor::new(a), CCursor::new(b))));
        state.store(ui.ctx(), p.id);
        ui.memory_mut(|m| m.request_focus(p.id));
    }

    let line_count = text.as_bytes().iter().filter(|b| **b == b'\n').count() + 1;
    let digits = line_count.to_string().len().max(3);
    let char_w = ui.fonts(|f| f.glyph_width(&font, '0'));
    let gutter_w = digits as f32 * char_w + 22.0;
    let mut chosen: Option<Chosen> = None;

    egui::ScrollArea::both()
        .auto_shrink([false, false])
        .show(ui, |ui| {
            let view = ui.clip_rect();
            ui.horizontal_top(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.allocate_exact_size(egui::vec2(gutter_w, 1.0), egui::Sense::hover());
                // reserved so backgrounds end up behind the text
                let bg_idx = ui.painter().add(Shape::Noop);

                let cache = &mut st.cache;
                let analysis = p.analysis;
                let rev = p.analysis_rev;
                let mut layouter = |ui: &Ui, s: &str, _wrap: f32| {
                    let mut h = DefaultHasher::new();
                    s.hash(&mut h);
                    rev.hash(&mut h);
                    p.dark.hash(&mut h);
                    p.font_size.to_bits().hash(&mut h);
                    ui.ctx().pixels_per_point().to_bits().hash(&mut h);
                    let key = h.finish();
                    if let Some((k, g)) = cache {
                        if *k == key {
                            return g.clone();
                        }
                    }
                    // diagnostics only line up with the text they were computed from
                    let fresh = analysis.lines.len() == s.split('\n').count();
                    let job = highlight(s, &font, &pal, fresh.then_some(analysis));
                    let g = ui.fonts(|f| f.layout_job(job));
                    *cache = Some((key, g.clone()));
                    g
                };

                let rows = ((view.height() / (p.font_size * 1.3)) as usize).max(4);
                let out = egui::TextEdit::multiline(text)
                    .id(p.id)
                    .font(font.clone())
                    .code_editor()
                    .frame(false)
                    .lock_focus(true)
                    .desired_width(f32::INFINITY)
                    .desired_rows(rows)
                    .margin(egui::Margin::symmetric(4.0, 2.0))
                    .layouter(&mut layouter)
                    .show(ui);
                let typed_now = out.response.changed();
                changed |= typed_now;

                let galley = out.galley.clone();
                let origin = out.galley_pos;
                let row_h = galley.rows.first().map(|r| r.height()).unwrap_or(p.font_size * 1.2).max(1.0);
                let resp_right = out.response.rect.right();
                let row_rect = |line: usize| -> Rect {
                    let top = origin.y + line as f32 * row_h;
                    Rect::from_min_max(
                        egui::pos2(view.left(), top),
                        egui::pos2(view.right().max(resp_right), top + row_h),
                    )
                };

                // ---- a right click on the program: the menu to cut, copy and paste --------
                // (the text box takes a press of any button as a click, which puts the cursor there and lets
                // the selection go, and a button held down as a drag that selects. A right click on the
                // selection has to leave it as it is, for the menu to act on; anywhere else it puts the cursor
                // there, which is where Paste will go)
                let mut kept = false;
                if out.response.hovered() && ui.input(|i| i.pointer.button_pressed(egui::PointerButton::Secondary)) {
                    ui.ctx().stop_dragging();
                    let (a, b) = st.selection;
                    let at = ui.input(|i| i.pointer.interact_pos()).map(|pos| out.galley.cursor_from_pos(pos - out.galley_pos).ccursor.index);
                    if a < b && at.is_some_and(|at| (a..=b).contains(&at)) {
                        let mut state = out.state.clone();
                        state.cursor.set_char_range(Some(CCursorRange::two(CCursor::new(a), CCursor::new(b))));
                        state.store(ui.ctx(), p.id);
                        kept = true;
                        ui.ctx().request_repaint();
                    }
                }

                if let Some(range) = out.cursor_range {
                    st.cursor_line = range.primary.rcursor.row;
                    st.cursor_col = range.primary.rcursor.column;
                    if !kept {
                        let (a, b) = (range.primary.ccursor.index, range.secondary.ccursor.index);
                        st.selection = (a.min(b), a.max(b));
                    }
                }

                let selected = st.selection.0 < st.selection.1;
                let keys = |key: egui::Key| ui.ctx().format_shortcut(&egui::KeyboardShortcut::new(egui::Modifiers::COMMAND, key));
                let (cut_keys, copy_keys, paste_keys, all_keys) = (keys(egui::Key::X), keys(egui::Key::C), keys(egui::Key::V), keys(egui::Key::A));
                out.response.context_menu(|ui| {
                    ui.set_min_width(170.0);
                    let mut item = |ui: &mut Ui, on: bool, name: &str, keys: &str, what: Chosen| {
                        if ui.add_enabled(on, egui::Button::new(name).shortcut_text(keys)).clicked() {
                            chosen = Some(what);
                            ui.close_menu();
                        }
                    };
                    item(ui, selected, "Cut", &cut_keys, Chosen::Cut);
                    item(ui, selected, "Copy", &copy_keys, Chosen::Copy);
                    item(ui, true, "Paste", &paste_keys, Chosen::Paste);
                    ui.separator();
                    item(ui, true, "Select all", &all_keys, Chosen::SelectAll);
                });
                let menu_open = out.response.context_menu_opened();

                if let Some(line) = st.scroll_to_line.take() {
                    let r = row_rect(line.min(line_count - 1));
                    // keep the horizontal scroll where it is
                    let r = Rect::from_min_max(egui::pos2(view.left(), r.top()), egui::pos2(view.left() + 1.0, r.bottom()));
                    ui.scroll_to_rect(r, Some(Align::Center));
                }

                // ---- backgrounds: current line, sim line, find matches -------
                let mut bg = Vec::new();
                bg.push(Shape::rect_filled(row_rect(st.cursor_line), 0.0, pal.current_line));
                if let Some(l) = p.sim_line {
                    bg.push(Shape::rect_filled(row_rect(l), 0.0, pal.sim_line));
                }
                if !p.matches.is_empty() {
                    let first_row = ((view.top() - origin.y) / row_h).floor().max(0.0) as usize;
                    let last_row = ((view.bottom() - origin.y) / row_h).ceil().max(0.0) as usize;
                    // matches are sorted; find the first that could be visible
                    let first_char = row_start_char(&galley, first_row);
                    let start = p.matches.partition_point(|m| m.1 < first_char);
                    for m in &p.matches[start..] {
                        let a = galley.pos_from_ccursor(CCursor::new(m.0));
                        if a.top() > last_row as f32 * row_h + row_h {
                            break;
                        }
                        let b = galley.pos_from_ccursor(CCursor::new(m.1));
                        let r = Rect::from_min_max(a.left_top(), egui::pos2(b.left(), a.bottom())).translate(origin.to_vec2());
                        bg.push(Shape::rect_filled(r, 2.0, pal.find_match));
                    }
                }
                ui.painter().set(bg_idx, Shape::Vec(bg));

                // ---- gutter (pinned to the left edge of the viewport) --------
                let painter = ui.painter();
                let g_rect = Rect::from_min_max(
                    egui::pos2(view.left(), view.top()),
                    egui::pos2(view.left() + gutter_w - 6.0, view.bottom()),
                );
                painter.rect_filled(g_rect, 0.0, pal.gutter_bg);
                let first = ((view.top() - origin.y) / row_h).floor().max(0.0) as usize;
                let last = (((view.bottom() - origin.y) / row_h).ceil().max(0.0) as usize).min(line_count);
                let diags = &p.analysis.diagnostics;
                let mut di = diags.partition_point(|d| d.line < first);
                for line in first..last {
                    let y = origin.y + line as f32 * row_h;
                    let mut sev = None;
                    while di < diags.len() && diags[di].line == line {
                        sev = Some(sev.map_or(diags[di].severity, |s: Severity| s.min(diags[di].severity)));
                        di += 1;
                    }
                    let color = match sev {
                        Some(s) => pal.severity(s),
                        None if line == st.cursor_line => pal.text,
                        None => pal.gutter_text,
                    };
                    if let Some(s) = sev {
                        painter.circle_filled(egui::pos2(g_rect.left() + 6.0, y + row_h / 2.0), 3.0, pal.severity(s));
                    }
                    painter.text(
                        egui::pos2(g_rect.right() - 6.0, y),
                        Align2::RIGHT_TOP,
                        line + 1,
                        font.clone(),
                        color,
                    );
                }

                // ---- predictive text: what the word at the cursor could become --------
                // where the list goes, and whether it hangs below the line or sits above it
                let mut popup_at: Option<(egui::Pos2, bool)> = None;
                if p.predict && out.response.has_focus() && st.selection.0 == st.selection.1 {
                    let line_text = text.split('\n').nth(st.cursor_line).unwrap_or("");
                    let col_byte = line_text.char_indices().nth(st.cursor_col).map(|(b, _)| b).unwrap_or(line_text.len());
                    let padded = uses_padded_codes(text);
                    let next_n = next_line_number(&p.analysis.lines, st.cursor_line);
                    let found = complete(line_text, col_byte, p.dialect, padded, next_n);
                    st.popup = match found {
                        Some(c) => {
                            let word_chars = c.typed.chars().count();
                            let start = st.selection.1.saturating_sub(word_chars);
                            // it opens as you type, and stays while the cursor is still on that word
                            let continuing = matches!(&st.popup, Some(old) if old.start == start);
                            let closed = st.dismissed.as_ref() == Some(&(start, c.typed.clone()));
                            if (typed_now || continuing) && !closed {
                                let selected = match &st.popup {
                                    Some(old) if old.start == start && old.typed == c.typed => old.selected.min(c.items.len() - 1),
                                    _ => 0,
                                };
                                let reminder = c.is_only_a_reminder();
                                if let Some(range) = out.cursor_range {
                                    let r = galley.pos_from_cursor(&range.primary);
                                    let x = r.left() - word_chars as f32 * char_w;
                                    // near the bottom of the window there is no room underneath
                                    let below = origin.y + r.bottom() + 250.0 < ui.ctx().screen_rect().bottom();
                                    popup_at = Some(if below { (origin + egui::vec2(x, r.bottom() + 3.0), true) } else { (origin + egui::vec2(x, r.top() - 3.0), false) });
                                }
                                Some(Popup { start, end: st.selection.1, typed: c.typed, items: c.items, selected, reminder })
                            } else {
                                None
                            }
                        }
                        None => None,
                    };
                    if st.popup.is_none() && !matches!(&st.dismissed, Some((at, _)) if *at <= st.selection.1) {
                        st.dismissed = None;
                    }
                } else {
                    st.popup = None;
                }
                if let (Some((pos, below)), Some(pop)) = (popup_at, st.popup.as_ref()) {
                    let weak = ui.visuals().weak_text_color();
                    let pivot = if below { Align2::LEFT_TOP } else { Align2::LEFT_BOTTOM };
                    egui::Area::new(p.id.with("predict")).order(egui::Order::Foreground).pivot(pivot).fixed_pos(pos).show(ui.ctx(), |ui| {
                        egui::Frame::popup(ui.style()).inner_margin(egui::Margin::same(4.0)).show(ui, |ui| {
                            ui.set_max_width(430.0);
                            ui.spacing_mut().item_spacing.y = 1.0;
                            // a window of eight around the chosen one
                            let first = pop.selected.saturating_sub(7).min(pop.items.len().saturating_sub(8));
                            for (k, item) in pop.items.iter().enumerate().skip(first).take(8) {
                                let chosen = k == pop.selected && !pop.reminder;
                                let color = if item.insert.to_ascii_uppercase().starts_with('M') { pal.m_code } else if item.insert.to_ascii_uppercase().starts_with('N') { pal.line_no } else { pal.g_code };
                                let mut job = LayoutJob::default();
                                job.append(&format!("{:<7}", item.insert), 0.0, TextFormat { font_id: FontId::monospace(13.0), color, ..Default::default() });
                                job.append(&item.name, 0.0, TextFormat { font_id: FontId::proportional(13.0), color: ui.visuals().text_color(), ..Default::default() });
                                let row = ui.with_layout(egui::Layout::top_down_justified(Align::LEFT), |ui| ui.selectable_label(chosen, job)).inner;
                                if row.clicked() {
                                    st.clicked = Some(k);
                                }
                            }
                            if pop.items.len() > 8 {
                                ui.label(egui::RichText::new(format!("{} more: keep typing or use the arrow keys", pop.items.len() - 8)).size(11.0).color(weak));
                            }
                            // what the chosen code takes, and what it does
                            let item = &pop.items[pop.selected.min(pop.items.len() - 1)];
                            ui.separator();
                            if !item.params.is_empty() {
                                ui.label(egui::RichText::new(&item.params).monospace().size(12.0));
                            }
                            ui.add(egui::Label::new(egui::RichText::new(&item.desc).size(11.5).color(weak)).wrap());
                            if !pop.reminder {
                                ui.label(egui::RichText::new("Tab or Enter to accept, Esc to close").size(10.5).color(weak));
                            }
                        });
                    });
                }

                // ---- hover help ----------------------------------------------
                if let Some(pos) = out.response.hover_pos().filter(|_| !menu_open) {
                    if pos.x > g_rect.right() {
                        let c = galley.cursor_from_pos(pos - origin);
                        let (line, col) = (c.rcursor.row, c.rcursor.column);
                        if let Some(help) = hover_help(p.analysis, text, line, col, p.dialect) {
                            out.response.on_hover_ui_at_pointer(|ui| {
                                ui.set_max_width(420.0);
                                for (i, (color, s)) in help.iter().enumerate() {
                                    let rt = egui::RichText::new(s);
                                    let rt = match color {
                                        Some(sev) => rt.color(pal.severity(*sev)),
                                        None if i == 0 => rt.strong(),
                                        None => rt,
                                    };
                                    ui.label(rt);
                                }
                            });
                        }
                    }
                }
            });
        });

    // ---- what was chosen from the right-click menu ----
    match chosen {
        Some(Chosen::Copy) => {
            let (a, b) = st.selection;
            if a < b {
                ui.ctx().copy_text(text[char_to_byte(text, a)..char_to_byte(text, b)].to_string());
            }
            // (the keys go back to the program, with what was copied still selected)
            st.pending_cursor = Some(st.selection);
        }
        Some(Chosen::Cut) => {
            let (a, b) = st.selection;
            if a < b {
                let (from, to) = (char_to_byte(text, a), char_to_byte(text, b));
                ui.ctx().copy_text(text[from..to].to_string());
                text.replace_range(from..to, "");
                st.selection = (a, a);
                st.pending_cursor = Some((a, a));
                changed = true;
            }
        }
        // (what is on the clipboard is the window system's to give. It is asked for, and comes to the program
        // on the next frame as if Ctrl+V had been pressed: over the selection, or where the cursor is)
        Some(Chosen::Paste) => {
            st.pending_cursor = Some(st.selection);
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::RequestPaste);
        }
        Some(Chosen::SelectAll) => {
            let all = text.chars().count();
            st.selection = (0, all);
            st.pending_cursor = Some((0, all));
        }
        None => {}
    }
    if chosen.is_some() {
        ui.ctx().request_repaint();
    }

    EditorOutput { changed }
}

fn row_start_char(galley: &Galley, row: usize) -> usize {
    // rows map 1:1 to lines because wrapping is off; count chars of earlier rows
    galley
        .rows
        .iter()
        .take(row)
        .map(|r| r.char_count_including_newline())
        .sum()
}

/// Tooltip lines for the token under the pointer. First entry is the title.
fn hover_help(
    analysis: &Analysis,
    text: &str,
    line: usize,
    col_chars: usize,
    dialect: Dialect,
) -> Option<Vec<(Option<Severity>, String)>> {
    let parsed = analysis.lines.get(line)?;
    let src = text.split('\n').nth(line)?;
    let col = src.char_indices().nth(col_chars).map(|(b, _)| b)?;
    let mut out = Vec::new();

    if let Some(t) = parsed.tokens.iter().find(|t| t.start <= col && col < t.end) {
        match t.kind {
            TokenKind::Word if matches!(t.letter, 'G' | 'M') => {
                let key = code_key(t.letter, t.value);
                match lookup(&key, dialect).or_else(|| lookup_any(&key)) {
                    Some(info) => {
                        out.push((None, format!("{} - {}", info.code, info.name)));
                        out.push((None, info.desc.to_string()));
                        if !info.params.is_empty() {
                            out.push((None, format!("Words: {}", info.params)));
                        }
                        out.push((None, format!("Group: {}", info.group.name())));
                    }
                    None => out.push((None, format!("{} - unknown code", key))),
                }
            }
            TokenKind::Word | TokenKind::LineNumber | TokenKind::Flag | TokenKind::MacroWord => {
                if let Some(info) = letter_info(t.letter, dialect) {
                    out.push((None, format!("{} - {}", t.letter, info)));
                }
            }
            TokenKind::BlockDelete => out.push((None, "/ - block delete: skipped when the block-delete switch is on".into())),
            TokenKind::Percent => out.push((None, "% - program start / end marker".into())),
            TokenKind::Checksum => out.push((None, "* - line checksum".into())),
            _ => {}
        }
    }
    for d in analysis.diagnostics.iter().filter(|d| d.line == line) {
        if d.end == usize::MAX || (d.start <= col && col < d.end.max(d.start + 1)) {
            out.push((Some(d.severity), format!("{}: {}", d.severity.label(), d.message)));
        }
    }
    (!out.is_empty()).then_some(out)
}

/// Char index of the start of `line` (clamped to the end of the text).
pub fn line_start_char(text: &str, line: usize) -> usize {
    if line == 0 {
        return 0;
    }
    let mut seen = 0;
    for (i, c) in text.chars().enumerate() {
        if c == '\n' {
            seen += 1;
            if seen == line {
                return i + 1;
            }
        }
    }
    text.chars().count()
}

pub fn char_to_byte(text: &str, char_idx: usize) -> usize {
    text.char_indices().nth(char_idx).map(|(b, _)| b).unwrap_or(text.len())
}

/// Zero-based line containing the given char index.
pub fn line_of_char(text: &str, char_idx: usize) -> usize {
    text.chars().take(char_idx).filter(|c| *c == '\n').count()
}
