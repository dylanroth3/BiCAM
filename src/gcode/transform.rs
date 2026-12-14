//! Text-to-text program transforms. They work on tokens, so comments and
//! anything the tool does not understand pass through untouched.

use super::parse::{parse_line, Line, Token, TokenKind};

/// Apply `f` to every line; `None` removes the line. Line endings are preserved.
pub(super) fn map_lines(text: &str, mut f: impl FnMut(&str, &Line) -> Option<String>) -> String {
    let mut out = String::with_capacity(text.len() + text.len() / 8);
    let mut first = true;
    for raw in text.split('\n') {
        let (body, cr) = match raw.strip_suffix('\r') {
            Some(b) => (b, "\r"),
            None => (raw, ""),
        };
        let line = parse_line(body);
        if let Some(new) = f(body, &line) {
            if !first {
                out.push('\n');
            }
            first = false;
            out.push_str(&new);
            out.push_str(cr);
        }
    }
    out
}

/// Rebuild a line, replacing the text of tokens for which `f` returns `Some`.
pub(super) fn rebuild(src: &str, line: &Line, mut f: impl FnMut(&Token, &str) -> Option<String>) -> String {
    let mut out = String::with_capacity(src.len() + 8);
    for t in &line.tokens {
        let text = &src[t.start..t.end];
        match f(t, text) {
            Some(s) => out.push_str(&s),
            None => out.push_str(text),
        }
    }
    out
}

/// The numeric part of a word token's text (`X -1.50` -> `-1.50`).
pub(super) fn number_text(text: &str) -> &str {
    text[1..].trim_start()
}

pub(super) fn decimals(num: &str) -> Option<usize> {
    num.find('.').map(|p| num.len() - p - 1)
}

/// Format `v` like the original number was written.
pub(super) fn fmt_like(v: f64, original: &str, min_prec: usize) -> String {
    let orig = decimals(original);
    let prec = orig.unwrap_or(0).max(min_prec).min(6);
    let mut s = format!("{:.*}", prec, v);
    if s.contains('.') {
        let keep = orig.unwrap_or(0);
        while s.ends_with('0') && decimals(&s).unwrap_or(0) > keep {
            s.pop();
        }
        if s.ends_with('.') {
            if orig.is_some() {
                if orig == Some(0) {
                    // "10." style
                } else {
                    s.push('0');
                }
            } else {
                s.pop();
            }
        }
    }
    if s.starts_with("-0") && s.trim_start_matches(['-', '0', '.']).is_empty() {
        s.remove(0);
    }
    s
}

fn is_numberable(line: &Line) -> bool {
    // (a line that has a number already keeps one, though it holds nothing but a remark: left with its old
    // number it would be out of order among the new ones)
    if line.words.is_empty() && !line.has_macro && line.flags.is_empty() && line.n.is_none() {
        return false;
    }
    // program number lines (O1000) and subprogram labels stay unnumbered
    !matches!(line.words.first(), Some(w) if w.letter == 'O')
}

/// Add or replace N words on every executable line.
pub fn renumber(text: &str, start: u32, step: u32) -> String {
    let mut n = start;
    map_lines(text, |src, line| {
        if !is_numberable(line) {
            return Some(src.to_string());
        }
        let label = format!("N{}", n);
        n = n.saturating_add(step);
        if line.n.is_some() {
            return Some(rebuild(src, line, |t, _| {
                (t.kind == TokenKind::LineNumber).then(|| label.clone())
            }));
        }
        // insert after indentation and any block-delete slash
        let at = line
            .tokens
            .iter()
            .find(|t| !matches!(t.kind, TokenKind::Whitespace | TokenKind::BlockDelete))
            .map(|t| t.start)
            .unwrap_or(0);
        Some(format!("{}{} {}", &src[..at], label, &src[at..]))
    })
}

pub fn remove_line_numbers(text: &str) -> String {
    map_lines(text, |src, line| {
        if line.n.is_none() {
            return Some(src.to_string());
        }
        let mut out = String::new();
        let mut skip_ws = false;
        for t in &line.tokens {
            if t.kind == TokenKind::LineNumber {
                skip_ws = true;
                continue;
            }
            if skip_ws && t.kind == TokenKind::Whitespace {
                skip_ws = false;
                continue;
            }
            skip_ws = false;
            out.push_str(&src[t.start..t.end]);
        }
        Some(out)
    })
}

/// Remove comments; lines that held nothing but a comment are dropped.
pub fn strip_comments(text: &str) -> String {
    map_lines(text, |src, line| {
        if !line.tokens.iter().any(|t| t.kind == TokenKind::Comment) {
            return Some(src.to_string());
        }
        let s = rebuild(src, line, |t, _| (t.kind == TokenKind::Comment).then(String::new));
        let s = s.trim_end().to_string();
        if s.trim().is_empty() {
            None
        } else {
            Some(s)
        }
    })
}

pub fn remove_blank_lines(text: &str) -> String {
    map_lines(text, |src, _| (!src.trim().is_empty()).then(|| src.to_string()))
}

/// Upper-case code, leaving comments and message text alone.
pub fn uppercase(text: &str) -> String {
    map_lines(text, |src, line| {
        Some(rebuild(src, line, |t, s| {
            (!matches!(t.kind, TokenKind::Comment | TokenKind::Text)).then(|| s.to_ascii_uppercase())
        }))
    })
}

/// One space between words, none inside them, no trailing space.
pub fn normalize_spacing(text: &str) -> String {
    map_lines(text, |src, line| {
        let mut parts: Vec<String> = Vec::new();
        for t in &line.tokens {
            let s = &src[t.start..t.end];
            match t.kind {
                TokenKind::Whitespace => {}
                TokenKind::Word | TokenKind::LineNumber => {
                    parts.push(format!("{}{}", &s[..1], number_text(s)));
                }
                TokenKind::BlockDelete => parts.push(s.to_string()),
                _ => parts.push(s.to_string()),
            }
        }
        let mut out = String::new();
        for (i, p) in parts.iter().enumerate() {
            // keep "/N10" style block delete attached
            if i > 0 && !(i == 1 && line.block_delete) {
                out.push(' ');
            }
            out.push_str(p);
        }
        Some(out)
    })
}

/// `pad = true`: G1 -> G01, M3 -> M03. `pad = false`: G01 -> G1.
pub fn pad_codes(text: &str, pad: bool) -> String {
    map_lines(text, |src, line| {
        Some(rebuild(src, line, |t, s| {
            if t.kind != TokenKind::Word || !matches!(t.letter, 'G' | 'M') || t.value < 0.0 {
                return None;
            }
            let num = number_text(s);
            let (int, frac) = match num.find('.') {
                Some(p) => (&num[..p], &num[p..]),
                None => (num, ""),
            };
            let trimmed = int.trim_start_matches('0');
            let int = if trimmed.is_empty() { "0" } else { trimmed };
            let int = if pad && int.len() < 2 { format!("0{}", int) } else { int.to_string() };
            Some(format!("{}{}{}", &s[..1], int, frac))
        }))
    })
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Geometry {
    Translate([f64; 3]),
    /// Uniform scale about the origin.
    Scale(f64),
    /// Mirror by negating one axis (0 = X, 1 = Y, 2 = Z).
    Mirror(usize),
}

/// Today's date as YYYY-MM-DD (UTC), for dating notes left in a program.
pub fn today() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_secs()).unwrap_or(0);
    date_from_days((secs / 86_400) as i64)
}

/// Calendar date of a day count since 1970-01-01.
fn date_from_days(days: i64) -> String {
    // civil-from-days, after Howard Hinnant
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + if month <= 2 { 1 } else { 0 };
    format!("{:04}-{:02}-{:02}", year, month, day)
}

/// Leave a comment in the program recording a change that was made to it.
///
/// The note goes at the end of the program's header: after the `%`, the
/// program number and any comments already there (so notes read in the
/// order they were made), and before the first line of code. `semicolon`
/// writes `; note` instead of `(NOTE)`, for controllers without bracket comments.
pub fn add_note(text: &str, note: &str, semicolon: bool) -> String {
    let lines: Vec<&str> = text.split('\n').collect();
    let crlf = lines.first().map_or(false, |l| l.ends_with('\r'));
    // how many lines belong to the header
    let mut at = 0;
    for raw in &lines {
        let body = raw.trim_end_matches('\r');
        let line = parse_line(body);
        let only_comment = line.words.is_empty() && line.flags.is_empty() && !line.has_macro && line.tokens.iter().any(|t| t.kind == TokenKind::Comment);
        let percent = line.words.is_empty() && line.tokens.iter().any(|t| t.kind == TokenKind::Percent);
        let program_number = !line.words.is_empty() && line.words.iter().all(|w| w.letter == 'O');
        if only_comment || percent || program_number {
            at += 1;
        } else {
            break;
        }
    }
    // a file that is nothing but header keeps its closing % last
    if at == lines.len() && at > 0 {
        let last = lines[at - 1].trim();
        if last == "%" || last.is_empty() {
            at -= 1;
        }
    }
    let comment = if semicolon {
        format!("; {}", note)
    } else {
        // bracket comments cannot nest, and many controls only show capitals
        format!("({})", note.replace('(', "[").replace(')', "]").to_ascii_uppercase())
    };
    let mut out: Vec<String> = lines.iter().map(|l| l.to_string()).collect();
    out.insert(at, if crlf { format!("{}\r", comment) } else { comment });
    out.join("\n")
}

/// The comment that marks a pallet call this tool put in, so it can be found again.
const RESTATED: &str = "RESTATE PALLET";

/// The pallet in the machine after a line: M71 / M72 name it, M60 and M50
/// swap the two (M50 can name one with P).
fn pallet_after(line: &Line, current: u8) -> u8 {
    let m = |c: f64| line.has_code('M', c);
    if m(71.0) {
        1
    } else if m(72.0) {
        2
    } else if m(60.0) || m(50.0) {
        match line.get('P').filter(|p| m(50.0) && *p >= 1.0 && *p <= 99.0) {
            Some(p) => p as u8,
            None if current == 1 => 2,
            None => 1,
        }
    } else {
        current
    }
}

/// The code that brings a given pallet in.
fn pallet_call(pallet: u8) -> String {
    match pallet {
        1 => "M71".to_string(),
        2 => "M72".to_string(),
        n => format!("M50 P{}", n),
    }
}

/// Does the program carry pallet calls put in by [`restate_pallets`]?
pub fn has_restated_pallets(text: &str) -> bool {
    text.contains(RESTATED)
}

/// After every tool change, call the pallet that tool works on.
///
/// A program normally names the pallet once and then runs several tools on
/// it. If it is restarted at a later tool, the pallet call is skipped and the
/// tool can run on whichever pallet happens to be in the machine. With the
/// pallet restated after each tool change, a restart at any tool brings the
/// right pallet in first. Calling the pallet that is already in does nothing.
///
/// Returns the new text and how many calls were added.
pub fn restate_pallets(text: &str) -> (String, usize) {
    let lines: Vec<&str> = text.split('\n').collect();
    let parsed: Vec<Line> = lines.iter().map(|l| parse_line(l.trim_end_matches('\r'))).collect();
    let mut out: Vec<String> = Vec::with_capacity(lines.len() + 8);
    let mut pallet = 1u8;
    let mut added = 0;
    for (i, raw) in lines.iter().enumerate() {
        let line = &parsed[i];
        out.push(raw.to_string());
        if line.block_delete {
            continue;
        }
        pallet = pallet_after(line, pallet);
        if !line.has_code('M', 6.0) {
            continue;
        }
        // the pallet this tool starts work on: a pallet call may follow the tool
        // change before anything moves, in which case it is already stated
        let mut stated = pallet_after(line, 0) != 0;
        for next in parsed.iter().skip(i + 1) {
            if next.block_delete || next.words.is_empty() {
                continue;
            }
            if pallet_after(next, 0) != 0 {
                stated = true;
            }
            break;
        }
        if stated {
            continue;
        }
        let body = raw.trim_end_matches('\r');
        let indent = &body[..body.len() - body.trim_start().len()];
        let cr = if raw.ends_with('\r') { "\r" } else { "" };
        out.push(format!("{}{} ({} {}){}", indent, pallet_call(pallet), RESTATED, pallet, cr));
        added += 1;
    }
    (out.join("\n"), added)
}

/// Take out the pallet calls that [`restate_pallets`] put in. Returns the new
/// text and how many were removed.
pub fn remove_restated_pallets(text: &str) -> (String, usize) {
    let mut removed = 0;
    let kept: Vec<&str> = text
        .split('\n')
        .filter(|l| {
            let ours = l.contains(RESTATED);
            removed += usize::from(ours);
            !ours
        })
        .collect();
    (kept.join("\n"), removed)
}

/// The work offset in force after this line: G54-G59, G59.1-G59.3, then the
/// extended ones (G54.1 Pn, G154 Pn, G110-G129), numbered as the interpreter does.
fn wcs_after(line: &Line, current: u8) -> u8 {
    let mut now = current;
    for w in line.codes('G') {
        match (w.value * 10.0).round() as i32 {
            c @ (540 | 550 | 560 | 570 | 580 | 590) => now = ((c - 540) / 10) as u8,
            591 => now = 6,
            592 => now = 7,
            593 => now = 8,
            541 | 1540 => {
                if let Some(p) = line.get('P').filter(|p| *p >= 1.0 && *p <= 99.0) {
                    now = 8 + p as u8;
                }
            }
            c if (1100..=1290).contains(&c) && c % 10 == 0 => now = 8 + ((c - 1090) / 10) as u8,
            _ => {}
        }
    }
    now
}

/// The G word that selects one of the nine standard work offsets.
fn wcs_word(index: u8) -> &'static str {
    ["G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3"][index.min(8) as usize]
}

/// Move the work done in one work offset to another by rewriting the code
/// that selects it: every `G55` becomes `G56`, say. With `from = None` every
/// standard work offset code in the program is changed to `to`.
pub fn change_wcs(text: &str, from: Option<u8>, to: u8) -> String {
    map_lines(text, |src, line| {
        Some(rebuild(src, line, |t, _| {
            if t.kind != TokenKind::Word || t.letter != 'G' {
                return None;
            }
            let index = match (t.value * 10.0).round() as i32 {
                c @ (540 | 550 | 560 | 570 | 580 | 590) => ((c - 540) / 10) as u8,
                591 => 6,
                592 => 7,
                593 => 8,
                _ => return None,
            };
            (from.map_or(true, |f| f == index) && index != to).then(|| wcs_word(to).to_string())
        }))
    })
}

fn axis_of(letter: char) -> Option<usize> {
    match letter {
        'X' | 'I' => Some(0),
        'Y' | 'J' => Some(1),
        'Z' | 'K' => Some(2),
        _ => None,
    }
}

/// Apply a geometric transform to coordinates. `printer` keeps X/Y/Z on M-code
/// lines (which are settings on Marlin) untouched.
pub fn geometry(text: &str, op: Geometry, printer: bool) -> String {
    geometry_in(text, op, printer, None)
}

/// As [`geometry`], but only for the moves programmed in one work offset
/// (`scope`); the rest of the program is left as it is.
pub fn geometry_in(text: &str, op: Geometry, printer: bool, scope: Option<u8>) -> String {
    let mut wcs = 0u8;
    let mut absolute = true;
    let mut arc_abs = false;
    let mut plane = 0usize; // normal axis index: G17 -> Z
    map_lines(text, |src, line| {
        for w in line.codes('G') {
            match (w.value * 10.0).round() as i32 {
                900 => absolute = true,
                910 => absolute = false,
                901 => arc_abs = true,
                911 => arc_abs = false,
                170 => plane = 0,
                180 => plane = 1,
                190 => plane = 2,
                _ => {}
            }
        }
        wcs = wcs_after(line, wcs);
        if matches!(scope, Some(only) if only != wcs) {
            return Some(src.to_string());
        }
        let g = |c: f64| line.has_code('G', c);
        // lines whose axis words are not program positions
        let special = g(4.0) || g(10.0) || g(28.0) || g(30.0) || g(53.0) || g(92.0) || g(52.0);
        if special || line.block_delete || (printer && line.has('M')) {
            return Some(src.to_string());
        }
        let normal = [2, 1, 0][plane];
        Some(rebuild(src, line, |t, s| {
            if t.kind != TokenKind::Word {
                return None;
            }
            let num = number_text(s);
            let head = &s[..1];
            match op {
                Geometry::Translate(d) => {
                    let ax = axis_of(t.letter)?;
                    let is_pos = matches!(t.letter, 'X' | 'Y' | 'Z');
                    if d[ax] == 0.0 || !(if is_pos { absolute } else { arc_abs }) {
                        return None;
                    }
                    Some(format!("{}{}", head, fmt_like(t.value + d[ax], num, 4)))
                }
                Geometry::Scale(f) => {
                    if !matches!(t.letter, 'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' | 'Q') {
                        return None;
                    }
                    Some(format!("{}{}", head, fmt_like(t.value * f, num, 4)))
                }
                Geometry::Mirror(ax) => {
                    if axis_of(t.letter) == Some(ax) {
                        if t.value == 0.0 {
                            return None;
                        }
                        let flipped = match num.strip_prefix('-') {
                            Some(rest) => rest.to_string(),
                            None => format!("-{}", num.trim_start_matches('+')),
                        };
                        return Some(format!("{}{}", head, flipped));
                    }
                    // mirroring an in-plane axis reverses arc direction
                    if t.letter == 'G' && ax != normal {
                        if t.value == 2.0 {
                            return Some(s.replacen('2', "3", 1));
                        }
                        if t.value == 3.0 {
                            return Some(s.replacen('3', "2", 1));
                        }
                    }
                    None
                }
            }
        }))
    })
}

/// Multiply every feed rate by `factor`.
pub fn scale_feed(text: &str, factor: f64, printer: bool) -> String {
    scale_feed_in(text, factor, printer, None)
}

/// As [`scale_feed`], but only within one work offset.
pub fn scale_feed_in(text: &str, factor: f64, printer: bool, scope: Option<u8>) -> String {
    let mut wcs = 0u8;
    map_lines(text, |src, line| {
        wcs = wcs_after(line, wcs);
        if (printer && line.has('M')) || matches!(scope, Some(only) if only != wcs) {
            return Some(src.to_string());
        }
        Some(rebuild(src, line, |t, s| {
            (t.kind == TokenKind::Word && t.letter == 'F')
                .then(|| format!("{}{}", &s[..1], fmt_like(t.value * factor, number_text(s), 1)))
        }))
    })
}

/// Convert a program between millimetres and inches, rewriting G20/G21,
/// coordinates and feed rates.
pub fn convert_units(text: &str, to_metric: bool, printer: bool) -> String {
    let f = if to_metric { 25.4 } else { 1.0 / 25.4 };
    let prec = if to_metric { 3 } else { 4 };
    map_lines(text, |src, line| {
        if (printer && line.has('M')) || line.has_code('G', 4.0) {
            return Some(src.to_string());
        }
        Some(rebuild(src, line, |t, s| {
            if t.kind != TokenKind::Word {
                return None;
            }
            match t.letter {
                'G' if t.value == 20.0 && to_metric => Some(s.replacen("20", "21", 1)),
                'G' if t.value == 21.0 && !to_metric => Some(s.replacen("21", "20", 1)),
                'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' | 'Q' | 'F' => {
                    Some(format!("{}{}", &s[..1], fmt_like(t.value * f, number_text(s), prec)))
                }
                _ => None,
            }
        }))
    })
}

pub struct Rotated {
    pub text: String,
    /// Things the user should know about what was done.
    pub notes: Vec<String>,
}

fn fmt_new(v: f64, like: &str, prec: usize) -> String {
    // snap float noise such as 6.1e-16 so 90 degree turns give clean numbers
    let scale = 10f64.powi(prec as i32);
    fmt_like((v * scale).round() / scale, like, prec)
}

/// Rotate a program by `angle_deg` in the plane of axes `(a, b)` (0 = X,
/// 1 = Y, 2 = Z), turning from axis `a` towards axis `b`, about `center`
/// (given as the `a` and `b` coordinates, in program units).
///
/// Moves that name only one axis get the other added, because a rotated
/// point needs both. Arcs lying in the rotation plane stay arcs; arcs in any
/// other plane cannot be expressed as G2/G3 once tilted and are replaced by
/// short straight moves.
pub fn rotate(text: &str, axes: (usize, usize), angle_deg: f64, center: [f64; 2], printer: bool) -> Result<Rotated, String> {
    rotate_in(text, axes, angle_deg, center, printer, None)
}

/// As [`rotate`], but only for the moves programmed in one work offset.
pub fn rotate_in(text: &str, axes: (usize, usize), angle_deg: f64, center: [f64; 2], printer: bool, scope: Option<u8>) -> Result<Rotated, String> {
    let mut wcs = 0u8;
    const AX: [char; 3] = ['X', 'Y', 'Z'];
    const OF: [char; 3] = ['I', 'J', 'K'];
    let (a, b) = axes;
    let quarter = (angle_deg / 90.0).round();
    let (sn, cs) = if (angle_deg - quarter * 90.0).abs() < 1e-9 {
        [(0.0, 1.0), (1.0, 0.0), (0.0, -1.0), (-1.0, 0.0)][quarter.rem_euclid(4.0) as usize]
    } else {
        angle_deg.to_radians().sin_cos()
    };
    let rot_vec = |va: f64, vb: f64| (va * cs - vb * sn, va * sn + vb * cs);
    let rot_pt = |p: [f64; 3]| {
        let (x, y) = rot_vec(p[a] - center[0], p[b] - center[1]);
        let mut q = p;
        q[a] = x + center[0];
        q[b] = y + center[1];
        q
    };

    let mut pos = [0.0f64; 3];
    let mut absolute = true;
    let mut arc_abs = false;
    let mut plane = 0usize;
    let mut motion: i32 = -1;
    let mut metric = true;
    // output is in G1 after a linearised arc although the source is still in G2/G3
    let mut restate = false;
    let mut linearised = 0usize;
    let mut assumed_start = false;
    let mut seen = [false; 3];

    let mut out: Vec<String> = Vec::new();
    for (ln, raw) in text.split('\n').enumerate() {
        let (body, cr) = match raw.strip_suffix('\r') {
            Some(x) => (x, "\r"),
            None => (raw, ""),
        };
        let line = parse_line(body);
        let mut explicit_motion = false;
        for w in line.codes('G') {
            match (w.value * 10.0).round() as i32 {
                900 => absolute = true,
                910 => absolute = false,
                901 => arc_abs = true,
                911 => arc_abs = false,
                170 => plane = 0,
                180 => plane = 1,
                190 => plane = 2,
                200 => metric = false,
                210 => metric = true,
                c @ (0 | 10 | 20 | 30) => {
                    motion = c / 10;
                    explicit_motion = true;
                }
                382..=385 | 330 => {
                    motion = 1;
                    explicit_motion = true;
                }
                800 => motion = -1,
                730..=890 => {
                    motion = 81;
                    explicit_motion = true;
                }
                _ => {}
            }
        }
        if explicit_motion {
            restate = false;
        }
        wcs = wcs_after(&line, wcs);
        let g = |c: f64| line.has_code('G', c);
        let special = g(4.0) || g(10.0) || g(28.0) || g(30.0) || g(53.0) || g(92.0) || g(52.0);
        let has_axis = AX.iter().any(|c| line.has(*c));
        let is_arc = motion == 2 || motion == 3;
        let has_centre = OF.iter().any(|c| line.has(*c)) || line.has('R');
        if special || line.block_delete || (printer && line.has('M')) || !(has_axis || (is_arc && has_centre)) {
            out.push(format!("{}{}", body, cr));
            continue;
        }
        let in_scope = !matches!(scope, Some(only) if only != wcs);
        if in_scope && line.tokens.iter().any(|t| t.kind == TokenKind::MacroWord && matches!(t.letter, 'X' | 'Y' | 'Z' | 'I' | 'J' | 'K')) {
            return Err(format!("Line {} uses variables for coordinates, which cannot be rotated", ln + 1));
        }
        if in_scope && motion == 81 && (a, b) != (0, 1) {
            return Err(format!("Line {}: drilling cycles can only be rotated in the XY plane", ln + 1));
        }

        // where this block ends, in the original program
        let mut target = pos;
        let cycle = motion == 81;
        for i in 0..3 {
            if cycle && i == 2 {
                continue; // Z in a cycle is a depth, not a position
            }
            if let Some(v) = line.get(AX[i]) {
                target[i] = if absolute { v } else { pos[i] + v };
                seen[i] = true;
            }
        }
        if !in_scope {
            // another work offset: left as written, but the tool still ends up there
            out.push(format!("{}{}", body, cr));
            pos = target;
            // the next rotated block must say its motion again if this one changed it
            restate = false;
            continue;
        }
        if absolute && (line.has(AX[a]) != line.has(AX[b])) && !(seen[a] && seen[b]) {
            assumed_start = true;
        }

        let (p, q, r) = [(0, 1, 2), (2, 0, 1), (1, 2, 0)][plane];
        let in_plane = (p == a && q == b) || (p == b && q == a);

        if is_arc && !in_plane {
            // ---- tilt the arc out of its plane: replace it by chords ---------
            let cw = motion == 2;
            let (ca, cb);
            if let Some(rad) = line.get('R') {
                let (dx, dy) = (target[p] - pos[p], target[q] - pos[q]);
                let d = (dx * dx + dy * dy).sqrt();
                if d < 1e-9 || rad.abs() < d / 2.0 - 1e-6 {
                    return Err(format!("Line {}: the arc radius does not fit its end points", ln + 1));
                }
                let h = (rad * rad - d * d / 4.0).max(0.0).sqrt();
                let side = if cw == (rad > 0.0) { 1.0 } else { -1.0 };
                ca = (pos[p] + target[p]) / 2.0 + side * h * dy / d;
                cb = (pos[q] + target[q]) / 2.0 - side * h * dx / d;
            } else if arc_abs {
                ca = line.get(OF[p]).unwrap_or(pos[p]);
                cb = line.get(OF[q]).unwrap_or(pos[q]);
            } else {
                ca = pos[p] + line.get(OF[p]).unwrap_or(0.0);
                cb = pos[q] + line.get(OF[q]).unwrap_or(0.0);
            }
            let r0 = ((pos[p] - ca).powi(2) + (pos[q] - cb).powi(2)).sqrt();
            let r1 = ((target[p] - ca).powi(2) + (target[q] - cb).powi(2)).sqrt();
            if r0 < 1e-9 {
                return Err(format!("Line {}: the arc has zero radius", ln + 1));
            }
            let a0 = (pos[q] - cb).atan2(pos[p] - ca);
            let a1 = (target[q] - cb).atan2(target[p] - ca);
            let mut sweep = a1 - a0;
            let tau = std::f64::consts::TAU;
            if (target[p] - pos[p]).abs() < 1e-9 && (target[q] - pos[q]).abs() < 1e-9 {
                sweep = if cw { -tau } else { tau };
            } else if cw && sweep > 0.0 {
                sweep -= tau;
            } else if !cw && sweep < 0.0 {
                sweep += tau;
            }
            let tol = if metric { 0.01 } else { 0.0004 };
            let step = 2.0 * (1.0 - (tol / r0).min(0.5)).acos();
            let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(2, 2000);
            let prec = if metric { 4 } else { 5 };

            // the original block without its geometry, keeping F, S, M, N and comments
            let mut code = String::new();
            let mut comments = String::new();
            let mut had_g = false;
            for t in &line.tokens {
                let s = &body[t.start..t.end];
                match t.kind {
                    TokenKind::Comment => {
                        comments.push(' ');
                        comments.push_str(s);
                    }
                    TokenKind::Word if matches!(t.letter, 'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' | 'P') => {
                        if code.ends_with(' ') {
                            code.pop();
                        }
                    }
                    TokenKind::Word if t.letter == 'G' && (t.value == 2.0 || t.value == 3.0) => {
                        code.push_str("G1");
                        had_g = true;
                    }
                    _ => code.push_str(s),
                }
            }
            let mut code = code.trim_end().to_string();
            if !had_g {
                // put G1 after any line number
                let at = line.tokens.iter().find(|t| t.kind == TokenKind::LineNumber).map(|t| t.end).unwrap_or(0);
                let at = at.min(code.len());
                let (head, tail) = code.split_at(at);
                code = format!("{}{}G1 {}", head, if head.is_empty() { "" } else { " " }, tail.trim_start()).trim_end().to_string();
            }
            let mut prev = pos;
            for k in 1..=n {
                let t = k as f64 / n as f64;
                let mut pt = [0.0; 3];
                if k == n {
                    pt = target;
                } else {
                    let ang = a0 + sweep * t;
                    let rad = r0 + (r1 - r0) * t;
                    pt[p] = ca + rad * ang.cos();
                    pt[q] = cb + rad * ang.sin();
                    pt[r] = pos[r] + (target[r] - pos[r]) * t;
                }
                let v = if absolute {
                    rot_pt(pt)
                } else {
                    let (da, db) = rot_vec(pt[a] - prev[a], pt[b] - prev[b]);
                    let mut d = [pt[0] - prev[0], pt[1] - prev[1], pt[2] - prev[2]];
                    d[a] = da;
                    d[b] = db;
                    d
                };
                prev = pt;
                let coords = format!(
                    "X{} Y{} Z{}",
                    fmt_new(v[0], "0.0", prec),
                    fmt_new(v[1], "0.0", prec),
                    fmt_new(v[2], "0.0", prec)
                );
                if k == 1 {
                    out.push(format!("{} {}{}{}", code, coords, comments, cr));
                } else {
                    out.push(format!("{}{}", coords, cr));
                }
            }
            linearised += 1;
            restate = true;
            pos = target;
            continue;
        }

        // ---- straight moves, and arcs that stay in their plane -----------------
        let prec = if metric { 4 } else { 5 };
        let pair = if line.has(AX[a]) || line.has(AX[b]) {
            Some(if absolute {
                let v = rot_pt(target);
                (v[a], v[b])
            } else {
                rot_vec(target[a] - pos[a], target[b] - pos[b])
            })
        } else {
            None
        };
        let off_pair = if is_arc && (line.has(OF[a]) || line.has(OF[b])) {
            Some(if arc_abs {
                let mut c = pos;
                c[a] = line.get(OF[a]).unwrap_or(pos[a]);
                c[b] = line.get(OF[b]).unwrap_or(pos[b]);
                let v = rot_pt(c);
                (v[a], v[b])
            } else {
                rot_vec(line.get(OF[a]).unwrap_or(0.0), line.get(OF[b]).unwrap_or(0.0))
            })
        } else {
            None
        };
        let mut s = String::with_capacity(body.len() + 16);
        let (mut done_pair, mut done_off) = (false, false);
        let emit = |s: &mut String, done: &mut bool, vals: (f64, f64), names: (char, char), num: &str| {
            if *done {
                // the partner word was already written next to the first one
                if s.ends_with(' ') {
                    s.pop();
                }
            } else {
                *done = true;
                s.push_str(&format!("{}{} {}{}", names.0, fmt_new(vals.0, num, prec), names.1, fmt_new(vals.1, num, prec)));
            }
        };
        if restate && is_arc {
            // the source block relies on a modal G2/G3 that the output no longer has
            let at = line.tokens.iter().find(|t| !matches!(t.kind, TokenKind::Whitespace | TokenKind::LineNumber | TokenKind::BlockDelete)).map(|t| t.start).unwrap_or(0);
            s.push_str(&body[..at]);
            s.push_str(if motion == 2 { "G2 " } else { "G3 " });
            restate = false;
            for t in line.tokens.iter().filter(|t| t.start >= at) {
                let txt = &body[t.start..t.end];
                match (t.kind, pair, off_pair) {
                    (TokenKind::Word, Some(v), _) if t.letter == AX[a] || t.letter == AX[b] => emit(&mut s, &mut done_pair, v, (AX[a], AX[b]), number_text(txt)),
                    (TokenKind::Word, _, Some(v)) if t.letter == OF[a] || t.letter == OF[b] => emit(&mut s, &mut done_off, v, (OF[a], OF[b]), number_text(txt)),
                    _ => s.push_str(txt),
                }
            }
        } else {
            for t in &line.tokens {
                let txt = &body[t.start..t.end];
                match (t.kind, pair, off_pair) {
                    (TokenKind::Word, Some(v), _) if t.letter == AX[a] || t.letter == AX[b] => emit(&mut s, &mut done_pair, v, (AX[a], AX[b]), number_text(txt)),
                    (TokenKind::Word, _, Some(v)) if t.letter == OF[a] || t.letter == OF[b] => emit(&mut s, &mut done_off, v, (OF[a], OF[b]), number_text(txt)),
                    _ => s.push_str(txt),
                }
            }
        }
        out.push(format!("{}{}", s, cr));
        pos = target;
    }

    let mut notes = Vec::new();
    if linearised > 0 {
        notes.push(format!(
            "{} arc{} lay outside the rotation plane and became short straight moves",
            linearised,
            if linearised == 1 { "" } else { "s" }
        ));
    }
    if assumed_start {
        notes.push("a move named one axis before the other was known; the missing one was taken as 0".into());
    }
    Ok(Rotated { text: out.join("\n"), notes })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn renumber_adds_and_replaces() {
        let src = "%\nO1000 (prog)\n(setup)\nG21\nN5 G0 X1\n\n/G1 X2 F10\nM30\n%";
        let out = renumber(src, 10, 10);
        assert_eq!(out, "%\nO1000 (prog)\n(setup)\nN10 G21\nN20 G0 X1\n\n/N30 G1 X2 F10\nN40 M30\n%");
        assert_eq!(remove_line_numbers(&out), "%\nO1000 (prog)\n(setup)\nG21\nG0 X1\n\n/G1 X2 F10\nM30\n%");
    }

    #[test]
    fn comments_and_spacing() {
        assert_eq!(strip_comments("(a)\nG1 X1 (b) ; c\nG0 Y1"), "G1 X1\nG0 Y1");
        assert_eq!(normalize_spacing("g1x10  y-2.5(c)f100"), "g1 x10 y-2.5 (c) f100");
        assert_eq!(uppercase("g1 x1 (keep me) ; and me"), "G1 X1 (keep me) ; and me");
        assert_eq!(remove_blank_lines("G1\n\n  \nG2"), "G1\nG2");
    }

    #[test]
    fn padding() {
        assert_eq!(pad_codes("G1 X1 M3 G38.2 G90", true), "G01 X1 M03 G38.2 G90");
        assert_eq!(pad_codes("G01 X1 M03 G00", false), "G1 X1 M3 G0");
    }

    #[test]
    fn translate_respects_modes() {
        let src = "G90\nG1 X1.5 Y2 I1\nG91\nG1 X1\nG90 G53 X0";
        let out = geometry(src, Geometry::Translate([10.0, 0.0, 0.0]), false);
        assert_eq!(out, "G90\nG1 X11.5 Y2 I1\nG91\nG1 X1\nG90 G53 X0");
    }

    #[test]
    fn mirror_flips_arcs() {
        let out = geometry("G2 X10 Y5 I-2.5 J0\nG1 X-3", Geometry::Mirror(0), false);
        assert_eq!(out, "G3 X-10 Y5 I2.5 J0\nG1 X3");
    }

    #[test]
    fn scale_and_units() {
        assert_eq!(geometry("G1 X1.5 Y2 F100", Geometry::Scale(2.0), false), "G1 X3.0 Y4 F100");
        assert_eq!(convert_units("G20\nG1 X1 F10", true, false), "G21\nG1 X25.4 F254");
        assert_eq!(scale_feed("G1 X1 F100\nF250.0", 0.5, false), "G1 X1 F50\nF125.0");
    }

    #[test]
    fn rotate_xy_adds_the_missing_axis() {
        let r = rotate("G90\nG1 X10 Y0 F100\nG1 Y5 (up)", (0, 1), 90.0, [0.0, 0.0], false).unwrap();
        assert_eq!(r.text, "G90\nG1 X0 Y10 F100\nG1 X-5 Y10 (up)");
        assert!(r.notes.is_empty());
        // about a centre
        let r = rotate("G1 X10 Y0", (0, 1), 180.0, [5.0, 0.0], false).unwrap();
        assert_eq!(r.text, "G1 X0 Y0");
        // incremental moves rotate as vectors, ignoring the centre
        let r = rotate("G91\nG1 X10", (0, 1), 90.0, [50.0, 50.0], false).unwrap();
        assert_eq!(r.text, "G91\nG1 X0 Y10");
    }

    #[test]
    fn rotate_keeps_arcs_in_their_plane() {
        let r = rotate("G90 G17\nG0 X10 Y0\nG3 X0 Y10 I-10 J0\nX-10 Y0 I0 J-10", (0, 1), 90.0, [0.0, 0.0], false).unwrap();
        assert_eq!(r.text, "G90 G17\nG0 X0 Y10\nG3 X-10 Y0 I0 J-10\nX0 Y-10 I10 J0");
        // 45 degrees: a full circle given with only I gets its J
        let r = rotate("G0 X10 Y0\nG2 I-10", (0, 1), 90.0, [0.0, 0.0], false).unwrap();
        assert_eq!(r.text, "G0 X0 Y10\nG2 I0 J-10");
    }

    #[test]
    fn rotate_out_of_plane_turns_arcs_into_lines() {
        use crate::gcode::interp::{run, MoveKind, Options};
        use crate::gcode::parse::parse_program;
        let src = "G21 G90 G17 M3 S1\nG0 X10 Y0 Z0\nN30 G3 X0 Y10 I-10 J0 F200 (arc)\nG1 X0 Y0";
        let r = rotate(src, (0, 2), 90.0, [0.0, 0.0], false).unwrap();
        assert!(!r.text.contains("G3"), "{}", r.text);
        assert!(r.text.contains("N30 G1 F200 X") && r.text.contains("(arc)"), "{}", r.text);
        assert_eq!(r.notes.len(), 1);
        let o = run(&parse_program(&r.text), &Options::default());
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        assert!(o.segments.iter().all(|s| s.kind != MoveKind::Arc));
        // X turned towards Z: the arc now lives in the YZ plane at X0
        assert!(o.segments.iter().skip(1).all(|s| s.to[0].abs() < 1e-3));
        let feed_len: f64 = o.segments.iter().filter(|s| s.kind == MoveKind::Feed).map(|s| s.length()).sum();
        assert!((feed_len - (5.0 * std::f64::consts::PI + 10.0)).abs() < 0.02, "{feed_len}");
    }

    #[test]
    fn rotate_refuses_what_it_cannot_do() {
        assert!(rotate("G81 X1 Y1 Z-1 R1 F10", (0, 2), 90.0, [0.0, 0.0], false).is_err());
        assert!(rotate("G1 X#1 Y2", (0, 1), 90.0, [0.0, 0.0], false).is_err());
        // drill positions do rotate in XY, leaving depth and retract alone
        let r = rotate("G81 X10 Y0 Z-5 R2 F100\nX20", (0, 1), 90.0, [0.0, 0.0], false).unwrap();
        assert_eq!(r.text, "G81 X0 Y10 Z-5 R2 F100\nX0 Y20");
    }

    #[test]
    fn transforms_can_be_limited_to_one_work_offset() {
        let src = "G90 G54\nG1 X10 Y0 F100\nG55\nG1 X10 Y0\nG54 G1 X20 Y5\nG154 P2 G1 X1 Y1";
        // move only what is in G55
        let out = geometry_in(src, Geometry::Translate([5.0, 0.0, 0.0]), false, Some(1));
        assert_eq!(out, "G90 G54\nG1 X10 Y0 F100\nG55\nG1 X15 Y0\nG54 G1 X20 Y5\nG154 P2 G1 X1 Y1");
        // mirror only G54 (where the program starts, and comes back to)
        let out = geometry_in(src, Geometry::Mirror(0), false, Some(0));
        assert_eq!(out, "G90 G54\nG1 X-10 Y0 F100\nG55\nG1 X10 Y0\nG54 G1 X-20 Y5\nG154 P2 G1 X1 Y1");
        // an extended offset
        let out = geometry_in(src, Geometry::Scale(2.0), false, Some(10));
        assert!(out.ends_with("G154 P2 G1 X2 Y2") && out.contains("G1 X10 Y0 F100"));
        // rotation and feed scaling take the same limit
        let r = rotate_in(src, (0, 1), 90.0, [0.0, 0.0], false, Some(1)).unwrap();
        assert_eq!(r.text, "G90 G54\nG1 X10 Y0 F100\nG55\nG1 X0 Y10\nG54 G1 X20 Y5\nG154 P2 G1 X1 Y1");
        assert_eq!(scale_feed_in("G54 G1 X1 F100\nG55 G1 X2 F100", 0.5, false, Some(1)), "G54 G1 X1 F100\nG55 G1 X2 F50");
        // no limit means everything, as before
        assert_eq!(geometry_in(src, Geometry::Translate([1.0, 0.0, 0.0]), false, None), geometry(src, Geometry::Translate([1.0, 0.0, 0.0]), false));
    }

    #[test]
    fn work_offsets_can_be_renamed() {
        let src = "G90 G54 G0 X0\nG55\nG1 X1 (G55 IN A COMMENT)\nG59.1 G0 X2\nG154 P3";
        assert_eq!(change_wcs(src, Some(1), 2), "G90 G54 G0 X0\nG56\nG1 X1 (G55 IN A COMMENT)\nG59.1 G0 X2\nG154 P3");
        assert_eq!(change_wcs(src, None, 0), "G90 G54 G0 X0\nG54\nG1 X1 (G55 IN A COMMENT)\nG54 G0 X2\nG154 P3");
        assert_eq!(change_wcs(src, Some(6), 8), "G90 G54 G0 X0\nG55\nG1 X1 (G55 IN A COMMENT)\nG59.3 G0 X2\nG154 P3");
    }

    #[test]
    fn notes_go_at_the_end_of_the_header() {
        let src = "%\nO1000 (BRACKET)\n(T1 | 6MM END MILL)\nN10 G21\nN20 G0 X0\nM30\n%";
        let once = add_note(src, "Edit 2026-01-05: rotated 90 deg (XY)", false);
        assert_eq!(once, "%\nO1000 (BRACKET)\n(T1 | 6MM END MILL)\n(EDIT 2026-01-05: ROTATED 90 DEG [XY])\nN10 G21\nN20 G0 X0\nM30\n%");
        // a second note follows the first
        let twice = add_note(&once, "Edit 2026-01-06: mirrored in X", false);
        assert!(twice.contains("(EDIT 2026-01-05: ROTATED 90 DEG [XY])\n(EDIT 2026-01-06: MIRRORED IN X)\nN10 G21"));
        // no header at all: the note leads
        assert_eq!(add_note("G21\nG0 X1", "moved", false), "(MOVED)\nG21\nG0 X1");
        // semicolon style, case kept
        assert_eq!(add_note("; sliced\nG28\nG1 X1", "Edit: scaled by 2", true), "; sliced\n; Edit: scaled by 2\nG28\nG1 X1");
        // line endings are kept
        assert_eq!(add_note("%\r\nG21\r\n", "moved", false), "%\r\n(MOVED)\r\nG21\r\n");
        // the note is a comment, so the program checks the same as before
        let before = crate::gcode::parse::parse_program(src).iter().map(|l| l.words.len()).sum::<usize>();
        let after = crate::gcode::parse::parse_program(&twice).iter().map(|l| l.words.len()).sum::<usize>();
        assert_eq!(before, after);
    }

    #[test]
    fn dates() {
        assert_eq!(date_from_days(0), "1970-01-01");
        assert_eq!(date_from_days(19_723), "2024-01-01");
        assert_eq!(date_from_days(19_782), "2024-02-29");
        assert_eq!(date_from_days(20_410), "2025-11-18");
        assert_eq!(today().len(), 10);
    }

    #[test]
    fn pallets_are_restated_at_each_tool() {
        let src = "G21 G90\nM71\nT1 M6\nG0 X1\nT2 M6\nG0 X2\nM72\nG0 X3\nT3 M6\nG0 X4\nT4 M6\nM71\nG0 X5\nM30";
        let (out, n) = restate_pallets(src);
        // T1 and T2 start on pallet 1, T3 on pallet 2; T4 names its pallet itself
        assert_eq!(n, 3);
        assert_eq!(
            out,
            "G21 G90\nM71\nT1 M6\nM71 (RESTATE PALLET 1)\nG0 X1\nT2 M6\nM71 (RESTATE PALLET 1)\nG0 X2\nM72\nG0 X3\nT3 M6\nM72 (RESTATE PALLET 2)\nG0 X4\nT4 M6\nM71\nG0 X5\nM30"
        );
        assert!(has_restated_pallets(&out) && !has_restated_pallets(src));
        // doing it twice adds nothing, and it comes out again cleanly
        assert_eq!(restate_pallets(&out), (out.clone(), 0));
        assert_eq!(remove_restated_pallets(&out), (src.to_string(), 3));
        // the program runs the same: same pallet for every move, no extra exchanges
        use crate::gcode::interp::{run, Options};
        use crate::gcode::parse::parse_program;
        let (a, b) = (run(&parse_program(src), &Options::default()), run(&parse_program(&out), &Options::default()));
        assert_eq!(a.segments.iter().map(|s| s.pallet).collect::<Vec<_>>(), b.segments.iter().map(|s| s.pallet).collect::<Vec<_>>());
        assert_eq!(a.stats.pallet_changes, b.stats.pallet_changes);
    }

    #[test]
    fn restating_follows_swaps_and_keeps_layout() {
        // M60 swaps: the tool after it belongs to pallet 2; indentation and line ends are kept
        let src = "  T1 M6\r\n  G0 X1\r\n  M60\r\n  T2 M6\r\n  G0 X2\r\n";
        let (out, n) = restate_pallets(src);
        assert_eq!(n, 2);
        assert_eq!(out, "  T1 M6\r\n  M71 (RESTATE PALLET 1)\r\n  G0 X1\r\n  M60\r\n  T2 M6\r\n  M72 (RESTATE PALLET 2)\r\n  G0 X2\r\n");
        // a third pallet is named with M50 P
        let (out, _) = restate_pallets("M50 P3\nT1 M6\nG0 X1");
        assert!(out.contains("M50 P3 (RESTATE PALLET 3)"));
        // no tool changes, nothing to do
        assert_eq!(restate_pallets("G0 X1\nM30").1, 0);
    }

    #[test]
    fn crlf_is_preserved() {
        assert_eq!(uppercase("g1\r\ng2\r\n"), "G1\r\nG2\r\n");
    }
}
