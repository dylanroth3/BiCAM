//! The units a program is written in: what it says (G20 or G21), what its numbers look like
//! when it says nothing, and its conversion from one to the other.

use super::parse::{parse_line, Line, TokenKind};
use super::transform::{decimals, map_lines, number_text, rebuild};

/// The kind of machine a program is for: it decides what some words mean.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    Mill,
    Lathe,
    Printer,
}

/// What the numbers of a program look like.
#[derive(Debug, Clone, PartialEq)]
pub struct Guess {
    pub metric: bool,
    /// Plain enough to act on.
    pub sure: bool,
    /// What it was told by.
    pub why: String,
}

/// The units of a program.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Units {
    /// The first G20 or G21: whether it is millimetres, and the line it is on.
    pub stated: Option<(bool, usize)>,
    /// The line of the first units code that changes to the other units, in a program that uses both.
    pub changes_at: Option<usize>,
    /// What the numbers look like, when there is enough to tell by.
    pub guess: Option<Guess>,
}

fn name(metric: bool) -> &'static str {
    if metric { "millimetres" } else { "inches" }
}

fn code(metric: bool) -> &'static str {
    if metric { "G21" } else { "G20" }
}

impl Units {
    /// What the program is taken to be in: what it says, or failing that what it looks like.
    pub fn metric(&self) -> Option<bool> {
        self.stated.map(|s| s.0).or(self.guess.as_ref().map(|g| g.metric))
    }

    /// It says one thing and its numbers plainly say the other.
    pub fn doubtful(&self) -> bool {
        matches!((&self.stated, &self.guess), (Some((m, _)), Some(g)) if g.sure && g.metric != *m)
    }

    /// In a few words: Millimetres, Inches, or that it is not said.
    pub fn short(&self) -> String {
        match (self.stated, &self.guess) {
            (Some((m, _)), _) => (if m { "Millimetres" } else { "Inches" }).to_string(),
            (None, Some(g)) => format!("Not stated: looks like {}", name(g.metric)),
            (None, None) => "Not stated".to_string(),
        }
    }

    /// In a sentence or two, with what it was told by.
    pub fn says(&self) -> String {
        match (self.stated, &self.guess) {
            (Some((m, line)), guess) => {
                let mut s = format!("{} ({} on line {})", if m { "Millimetres" } else { "Inches" }, code(m), line + 1);
                if let Some(at) = self.changes_at {
                    s.push_str(&format!(", then {} from line {}", name(!m), at + 1));
                } else if let Some(g) = guess.as_ref().filter(|g| g.sure && g.metric != m) {
                    s.push_str(&format!(". But its numbers look like {}: {}", name(g.metric), g.why));
                }
                s
            }
            (None, Some(g)) => format!("The program has no G20 or G21. It looks like {}: {}", name(g.metric), g.why),
            (None, None) => "The program has no G20 or G21, and its numbers do not settle which it is in".to_string(),
        }
    }
}

/// A size in a remark: a figure, then MM with no letter after it.
fn remark_says_mm(u: &str) -> bool {
    let b = u.as_bytes();
    (0..b.len().saturating_sub(1)).any(|i| {
        &b[i..i + 2] == b"MM"
            && !b.get(i + 2).is_some_and(|c| c.is_ascii_alphabetic())
            && u[..i].trim_end_matches([' ', '.']).ends_with(|c: char| c.is_ascii_digit())
    })
}

/// A size in a remark given the inch way: the word, a figure with the inch mark, or a fraction of an inch.
fn remark_says_inch(u: &str) -> bool {
    if u.contains("INCH") {
        return true;
    }
    let b = u.as_bytes();
    for i in 1..b.len() {
        if b[i] == b'"' && (b[i - 1].is_ascii_digit() || b[i - 1] == b'.') {
            return true;
        }
        if b[i] == b'/' && b[i - 1].is_ascii_digit() {
            // 1/2, 3/8, 1/4-20: not a date
            let top = u[..i].bytes().rev().take_while(u8::is_ascii_digit).count();
            let dated = i > top && b[i - top - 1] == b'/';
            let rest = &u[i + 1..];
            let n = rest.bytes().take_while(u8::is_ascii_digit).count();
            let under: u32 = rest[..n].parse().unwrap_or(0);
            if !dated && rest.as_bytes().get(n) != Some(&b'/') && matches!(under, 2 | 4 | 8 | 16 | 32 | 64) {
                return true;
            }
        }
    }
    false
}

fn trim_num(v: f64) -> String {
    let s = format!("{:.3}", v);
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Read the units of a program: what it says, and what its numbers look like.
pub fn detect(text: &str, kind: Kind) -> Units {
    let mut found = Units::default();
    // lengths written to four places or more, to three, and in all; and how far the moves reach
    let (mut n4, mut n3, mut n_len, mut reach) = (0usize, 0usize, 0usize, 0.0f64);
    // feeds by the minute and by the turn: how many, and the greatest
    let (mut f_min, mut f_min_n, mut f_rev, mut f_rev_n) = (0.0f64, 0usize, 0.0f64, 0usize);
    let (mut says_mm, mut says_inch) = (0usize, 0usize);
    let mut per_rev = kind == Kind::Lathe;
    let mut inverse = false;
    for (i, raw) in text.split('\n').enumerate() {
        // (a long program is judged by its first few thousand lines; a units code is looked for all the way down)
        let sampled = i < 6000;
        if !sampled && !(raw.contains("G2") || raw.contains("g2")) {
            continue;
        }
        let raw = raw.trim_end_matches('\r');
        let line = parse_line(raw);
        for (g, metric) in [(20.0, false), (21.0, true)] {
            if line.has_code('G', g) {
                match found.stated {
                    None => found.stated = Some((metric, i)),
                    Some((first, _)) if first != metric && found.changes_at.is_none() => found.changes_at = Some(i),
                    _ => {}
                }
            }
        }
        if !sampled {
            continue;
        }
        for t in line.tokens.iter().filter(|t| t.kind == TokenKind::Comment) {
            let u = raw[t.start..t.end].to_ascii_uppercase();
            says_mm += usize::from(remark_says_mm(&u));
            says_inch += usize::from(remark_says_inch(&u));
        }
        let g = |c: f64| line.has_code('G', c);
        if g(93.0) {
            inverse = true;
        }
        if g(94.0) || (kind == Kind::Lathe && g(98.0)) {
            (inverse, per_rev) = (false, false);
        }
        if g(95.0) || (kind == Kind::Lathe && g(99.0)) {
            (inverse, per_rev) = (false, true);
        }
        // lines whose words are not places in the work
        if line.has_macro || [4.0, 10.0, 28.0, 30.0, 50.0, 52.0, 53.0, 65.0, 66.0, 68.0, 92.0].iter().any(|c| g(*c)) || (kind == Kind::Printer && line.has('M')) {
            continue;
        }
        for w in &line.words {
            let places = decimals(number_text(&raw[w.start..w.end]));
            match w.letter {
                'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R' => {
                    n_len += 1;
                    n4 += usize::from(places.is_some_and(|p| p >= 4));
                    n3 += usize::from(places == Some(3));
                    if matches!(w.letter, 'X' | 'Y' | 'Z') {
                        reach = reach.max(w.value.abs());
                    }
                }
                'F' if !inverse && w.value > 0.0 => {
                    // (a lathe's feed of a whole number or more is by the minute, whatever was last said)
                    if per_rev && w.value < 1.0 {
                        f_rev = f_rev.max(w.value);
                        f_rev_n += 1;
                    } else {
                        f_min = f_min.max(w.value);
                        f_min_n += 1;
                    }
                }
                _ => {}
            }
        }
    }
    if kind == Kind::Printer {
        // a printer works in millimetres unless it is told otherwise
        if found.stated.is_none() && n_len > 0 {
            found.guess = Some(Guess { metric: true, sure: true, why: "a 3D printer works in millimetres unless it is told G20".into() });
        }
        return found;
    }
    // points for millimetres, less points for inches, with what each was told by
    let mut score = 0i32;
    let (mut for_mm, mut for_inch): (Vec<String>, Vec<String>) = (Vec::new(), Vec::new());
    if n4 >= 3 && n4 * 10 >= n_len {
        score -= 3;
        for_inch.push("lengths are written to four places".into());
    } else if n4 == 0 && n3 >= 3 {
        score += 1;
        for_mm.push("lengths are written to three places".into());
    }
    if f_min_n > 0 {
        if f_min >= 100.0 {
            score += if f_min >= 500.0 { 3 } else if f_min >= 200.0 { 2 } else { 1 };
            for_mm.push(format!("feeds go up to {}", trim_num(f_min)));
        } else if f_min <= 40.0 {
            score -= 1;
            for_inch.push(format!("no feed is over {}", trim_num(f_min)));
        }
    }
    if f_rev_n > 0 {
        if f_rev <= 0.035 {
            score -= 2;
            for_inch.push(format!("feeds are {} a turn at most", trim_num(f_rev)));
        } else if f_rev >= 0.05 {
            score += 2;
            for_mm.push(format!("feeds go up to {} a turn", trim_num(f_rev)));
        }
    }
    if reach > 60.0 {
        score += 2;
        for_mm.push(format!("moves go out to {}", trim_num(reach)));
    } else if reach > 30.0 {
        score += 1;
        for_mm.push(format!("moves go out to {}", trim_num(reach)));
    } else if n_len >= 20 && reach <= 12.0 {
        score -= 1;
        for_inch.push(format!("no move goes beyond {}", trim_num(reach)));
    }
    if says_mm > 0 && says_inch == 0 {
        score += 2;
        for_mm.push("its remarks give sizes in mm".into());
    } else if says_inch > 0 && says_mm == 0 {
        score -= 2;
        for_inch.push("its remarks give sizes in inches".into());
    }
    if score.abs() >= 2 {
        let metric = score > 0;
        found.guess = Some(Guess { metric, sure: score.abs() >= 3, why: if metric { for_mm } else { for_inch }.join(", ") });
    }
    found
}

/// A program rewritten in the other units.
#[derive(Debug, Clone, PartialEq)]
pub struct Converted {
    pub text: String,
    /// What was done that is worth knowing, and what was left alone.
    pub notes: Vec<String>,
}

/// The line a units code of its own goes before: the first that does anything.
fn first_working_line(text: &str) -> Option<usize> {
    text.split('\n').position(|raw| {
        let line = parse_line(raw.trim_end_matches('\r'));
        !line.is_blank() && !matches!(line.words.first(), Some(w) if w.letter == 'O') && line.channel.is_none()
    })
}

/// Say the units at the top of a program that states neither: a G20 or G21 on a line of its own, before
/// the first line that does anything. A program that states them already is left as it is.
pub fn state(text: &str, metric: bool) -> String {
    if detect(text, Kind::Mill).stated.is_some() {
        return text.to_string();
    }
    let Some(at) = first_working_line(text) else { return text.to_string() };
    let crlf = text.contains("\r\n");
    let mut out = String::with_capacity(text.len() + 8);
    for (i, raw) in text.split('\n').enumerate() {
        if i > 0 {
            out.push('\n');
        }
        if i == at {
            out.push_str(code(metric));
            out.push_str(if crlf { "\r\n" } else { "\n" });
        }
        out.push_str(raw);
    }
    out
}

/// A length in the other units, written the way the number was: to no more places than those units are
/// worked in, with no noughts on the end, and with a bare point where the number had one (`10.`).
fn fmt_len(v: f64, original: &str, prec: usize) -> String {
    let mut s = format!("{:.*}", prec, v);
    while s.contains('.') && s.ends_with('0') {
        s.pop();
    }
    if s.ends_with('.') {
        match decimals(original) {
            Some(0) => {}
            Some(_) => s.push('0'),
            None => {
                s.pop();
            }
        }
    }
    if s.starts_with("-0") && s.trim_start_matches(['-', '0', '.']).is_empty() {
        s.remove(0);
    }
    s
}

/// A depth of cut or of a peck, rounded up at the last place written: rounded down it could be a hair
/// under what it was, and the same depth would then take one cut more.
fn round_up(v: f64, prec: usize) -> f64 {
    let k = 10f64.powi(prec as i32);
    v.signum() * ((v.abs() * k - 1e-6).ceil() / k)
}

/// The sizes in a tool list's remark, written in the other units: `TOOL DIA. - .5`, `D=6. CR=0. ZMIN=-5.`.
fn remark_sizes(s: &str, f: f64, prec: usize) -> Option<String> {
    let body = s.trim_start_matches(['(', ';', ' ']);
    let mut head = body.chars();
    if !(matches!(head.next(), Some('T' | 't')) && head.next().is_some_and(|c| c.is_ascii_digit())) {
        return None;
    }
    let upper = s.to_ascii_uppercase();
    let mut out = String::with_capacity(s.len() + 8);
    let (mut at, mut changed) = (0usize, false);
    while at < s.len() {
        let hit = ["TOOL DIA. -", "TOOL DIA.-", "CR=", "ZMIN=", "ZMAX=", "D="].iter().find(|k| upper[at..].starts_with(**k) && (at == 0 || !upper.as_bytes()[at - 1].is_ascii_alphanumeric()));
        let Some(key) = hit else {
            let c = s[at..].chars().next().unwrap();
            out.push(c);
            at += c.len_utf8();
            continue;
        };
        out.push_str(&s[at..at + key.len()]);
        at += key.len();
        let gap = s[at..].len() - s[at..].trim_start_matches(' ').len();
        out.push_str(&s[at..at + gap]);
        at += gap;
        let n = s[at..].bytes().enumerate().take_while(|(k, c)| c.is_ascii_digit() || *c == b'.' || (*k == 0 && (*c == b'-' || *c == b'+'))).count();
        match s[at..at + n].parse::<f64>() {
            Ok(v) if v != 0.0 => {
                out.push_str(&fmt_len(v * f, &s[at..at + n], prec));
                changed = true;
            }
            _ => out.push_str(&s[at..at + n]),
        }
        at += n;
    }
    changed.then_some(out)
}

/// A whole number the control reads in its smallest steps (thousandths of a millimetre, ten-thousandths
/// of an inch), as some turning cycles take their depths; written with a point it is a plain length.
fn least(value: f64, num: &str, f: f64, prec: usize, to_metric: bool) -> String {
    if num.contains('.') {
        return fmt_len(value * f, num, prec);
    }
    let v = round_up(value * if to_metric { 2.54 } else { 1.0 / 2.54 }, 0);
    format!("{}", v as i64)
}

/// Rewrite a program in the other units: lengths, feeds, surface speeds and the units code itself.
/// Words that are not lengths are left alone: block numbers, counts, angles, dwells, spindle speeds.
pub fn convert(text: &str, to_metric: bool, kind: Kind) -> Converted {
    let found = detect(text, kind);
    let mut notes = Vec::new();
    if let (Some((m, line)), None) = (found.stated, found.changes_at) {
        if m == to_metric {
            return Converted { text: text.to_string(), notes: vec![format!("The program is already in {} ({} on line {})", name(m), code(m), line + 1)] };
        }
    }
    let f = if to_metric { 25.4 } else { 1.0 / 25.4 };
    let prec = if to_metric { 3 } else { 4 };
    let lathe = kind == Kind::Lathe;
    // what is in force as the lines go by
    let mut in_target = found.stated.is_some_and(|s| s.0 == to_metric);
    let (mut inverse, mut surface, mut cycle) = (false, false, false);
    let (mut macros, mut speeds, mut remarks) = (0usize, 0usize, 0usize);
    let out = map_lines(text, |src, line: &Line| {
        let g = |c: f64| line.has_code('G', c);
        if g(20.0) {
            in_target = !to_metric;
        }
        if g(21.0) {
            in_target = to_metric;
        }
        if g(93.0) {
            inverse = true;
        }
        if g(94.0) || g(95.0) || (lathe && (g(98.0) || g(99.0))) {
            inverse = false;
        }
        if g(96.0) {
            surface = true;
        }
        if g(97.0) {
            surface = false;
        }
        if kind == Kind::Mill {
            if [73.0, 74.0, 76.0, 81.0, 82.0, 83.0, 84.0, 85.0, 86.0, 87.0, 88.0, 89.0].iter().any(|c| g(*c)) {
                cycle = true;
            } else if [80.0, 0.0, 1.0, 2.0, 3.0].iter().any(|c| g(*c)) {
                cycle = false;
            }
        }
        // the units code itself, whatever else the line holds
        let swap = |t: &super::parse::Token, s: &str| -> Option<String> {
            if t.kind != TokenKind::Word || t.letter != 'G' {
                return None;
            }
            if t.value == 20.0 && to_metric {
                Some(s.replacen("20", "21", 1))
            } else if t.value == 21.0 && !to_metric {
                Some(s.replacen("21", "20", 1))
            } else {
                None
            }
        };
        let was_source = (g(20.0) && to_metric) || (g(21.0) && !to_metric);
        if (in_target && !was_source) || (kind == Kind::Printer && line.has('M')) || g(4.0) {
            return Some(src.to_string());
        }
        if line.has_macro {
            // arithmetic is left as it was written: what it works out to is not known here
            if line.tokens.iter().any(|t| t.kind == TokenKind::MacroWord && matches!(t.letter, 'X' | 'Y' | 'Z' | 'U' | 'V' | 'W' | 'I' | 'J' | 'K' | 'R' | 'Q' | 'F')) || line.tokens.iter().any(|t| t.kind == TokenKind::Macro) {
                macros += 1;
            }
            return Some(rebuild(src, line, swap));
        }
        let turning = if lathe { [70, 71, 72, 73, 74, 75, 76].into_iter().find(|c| g(*c as f64)) } else { None };
        let placed = ['X', 'Z', 'U', 'W'].iter().any(|l| line.has(*l));
        let (turned, scaled, limit) = (g(68.0), g(51.0), g(50.0) || g(92.0));
        let threads = lathe && (g(32.0) || g(34.0) || g(76.0) || g(92.0));
        let has_p = line.has('P');
        Some(rebuild(src, line, |t, s| {
            if t.kind == TokenKind::Comment {
                let new = remark_sizes(s, f, prec);
                remarks += usize::from(new.is_some());
                return new;
            }
            if t.kind != TokenKind::Word || s.contains('=') {
                return None;
            }
            if let Some(new) = swap(t, s) {
                return Some(new);
            }
            let num = number_text(s);
            let length = || Some(format!("{}{}", &s[..1], fmt_len(t.value * f, num, prec)));
            // (a thread's lead is kept to a place more: a little out on each turn adds up along the thread)
            let lead = || Some(format!("{}{}", &s[..1], fmt_len(t.value * f, num, prec + 1)));
            let steps = || Some(format!("{}{}", &s[..1], least(t.value, num, f, prec, to_metric)));
            // (the depth of each cut or peck is never made a hair smaller: that could add a cut)
            let deep = || Some(format!("{}{}", &s[..1], fmt_len(round_up(t.value * f, prec), num, prec)));
            match t.letter {
                'U' if matches!(turning, Some(71 | 72)) && !has_p => deep(),
                'X' | 'Y' | 'Z' | 'U' | 'V' | 'W' => length(),
                'I' | 'J' if !scaled => length(),
                // (on a mill's drilling cycle K is how many times it is done)
                'K' if !scaled && !cycle => length(),
                // (the angle of a rotation; and how many passes a pattern-repeating cycle takes)
                'R' if !turned && !(turning == Some(73) && !has_p) => length(),
                'Q' => match turning {
                    Some(70..=73) => None,
                    Some(_) => steps(),
                    None => deep(),
                },
                'P' if matches!(turning, Some(74 | 75)) || (turning == Some(76) && placed) => steps(),
                'D' if matches!(turning, Some(71 | 72 | 73 | 76)) => steps(),
                'E' if threads => lead(),
                'F' if threads && !inverse => lead(),
                'F' if !inverse => length(),
                'S' if surface && !limit => {
                    // metres a minute one way, feet a minute the other
                    speeds += 1;
                    Some(format!("{}{:.0}", &s[..1], t.value * if to_metric { 0.3048 } else { 1.0 / 0.3048 }))
                }
                _ => None,
            }
        }))
    });
    let mut text = out;
    if found.stated.is_none() {
        let with = state(&text, to_metric);
        if with != text {
            notes.push(format!("{} was written at the top: the program did not say which units it was in", code(to_metric)));
            text = with;
        }
    } else if found.changes_at.is_some() {
        notes.push(format!("The program changed units part way: all of it is now in {}", name(to_metric)));
    }
    if speeds > 0 {
        notes.push(format!("{} surface speed{} (G96 S) changed to {} a minute", speeds, if speeds == 1 { "" } else { "s" }, if to_metric { "metres" } else { "feet" }));
    }
    if text.contains("BACK FACE AT Z") || text.contains("RE-GRIPPED:") {
        notes.push("the lengths in the remarks BACK FACE AT and RE-GRIPPED were not converted: correct them by hand".into());
    }
    if remarks > 0 {
        notes.push("the sizes in the tool list were converted; other remarks are as they were written".into());
    }
    if macros > 0 {
        notes.push(format!("{} line{} with macro arithmetic {} left as written: check {}", macros, if macros == 1 { "" } else { "s" }, if macros == 1 { "was" } else { "were" }, if macros == 1 { "it" } else { "them" }));
    }
    Converted { text, notes }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn what_a_program_says_of_its_units_is_read() {
        let u = detect("%\nO1000\nG21 G90\nG1 X10. F200.\n", Kind::Mill);
        assert_eq!(u.stated, Some((true, 2)));
        assert_eq!(u.changes_at, None);
        assert_eq!(u.metric(), Some(true));
        assert_eq!(u.says(), "Millimetres (G21 on line 3)");
        let u = detect("G20\nG1 X1.5 F10.\nG21\nG1 X40.\n", Kind::Mill);
        assert_eq!((u.stated, u.changes_at), (Some((false, 0)), Some(2)));
        assert_eq!(u.says(), "Inches (G20 on line 1), then millimetres from line 3");
    }

    #[test]
    fn units_that_are_not_stated_are_told_from_the_numbers() {
        // four places, slow feeds, short moves: inches
        let inch = "G90 G54\nG0 X1.2345 Y0.5\nG1 Z-0.1250 F12.\nG1 X2.3750 Y1.0625\nG1 X0.1875\nG0 Z1.\n";
        let u = detect(inch, Kind::Mill);
        assert_eq!(u.stated, None);
        let g = u.guess.clone().expect("a guess");
        assert!(!g.metric && g.sure, "{:?}", g);
        assert!(g.why.contains("four places"), "{}", g.why);
        assert!(u.says().starts_with("The program has no G20 or G21. It looks like inches"), "{}", u.says());
        // long moves and fast feeds: millimetres
        let mm = "G90 G54\nG0 X120. Y45.5\nG1 Z-3. F600.\nG1 X20.125 Y80.\nG0 Z25.\n";
        let g = detect(mm, Kind::Mill).guess.expect("a guess");
        assert!(g.metric && g.sure, "{:?}", g);
        // a lathe's feed by the turn
        let g = detect("G0 X1. Z0.1\nG1 Z-0.75 F0.006\nG1 X1.25\n", Kind::Lathe).guess.expect("a guess");
        assert!(!g.metric, "{:?}", g);
        let g = detect("G0 X20. Z2.\nG1 Z-18. F0.2\nG1 X24.\n", Kind::Lathe).guess.expect("a guess");
        assert!(g.metric, "{:?}", g);
        // too little to go on
        assert_eq!(detect("G0 X5. Y5.\nG1 X10. F80.\n", Kind::Mill).guess, None);
        // remarks that give sizes
        assert!(remark_says_mm("(T1 10MM END MILL)") && remark_says_mm("( 6. MM DRILL )") && !remark_says_mm("(HAMMER COMMENT)") && !remark_says_mm("(MM)"));
        assert!(remark_says_inch("(T1 | 1/2 FLAT ENDMILL)") && remark_says_inch("(.250\" DRILL)") && remark_says_inch("(1/4-20 TAP)") && !remark_says_inch("(DATE 12/07/2026)") && !remark_says_inch("(1/2/2026)"));
    }

    #[test]
    fn a_program_that_says_one_thing_and_looks_like_the_other_is_doubted() {
        let u = detect("G21\nG0 X1.2345 Y0.5\nG1 Z-0.1250 F12.\nG1 X2.3750 Y1.0625\nG1 X0.1875\n", Kind::Mill);
        assert!(u.doubtful());
        assert!(u.says().contains("But its numbers look like inches"), "{}", u.says());
        assert!(!detect("G21\nG0 X120. Y45.5\nG1 Z-3. F600.\n", Kind::Mill).doubtful());
    }

    #[test]
    fn a_mill_program_is_converted_and_what_is_not_a_length_is_left() {
        let c = convert("G20 G90\nG0 X1. Y2.\nG83 Z-1. R0.1 Q0.25 K3 P500 F10.\nX3.\nG80\nG68 X1. Y1. R45.\nG2 X2. Y0. I0.5 J0. K0.1\nG93\nG1 X4. F2.5\nG94\nG4 X1.5\n", true, Kind::Mill);
        let lines: Vec<&str> = c.text.lines().collect();
        assert_eq!(lines[0], "G21 G90");
        assert_eq!(lines[1], "G0 X25.4 Y50.8");
        // the cycle's depth, plane, peck and feed are lengths; its count and its dwell are not
        assert_eq!(lines[2], "G83 Z-25.4 R2.54 Q6.35 K3 P500 F254.");
        assert_eq!(lines[3], "X76.2");
        // the centre of a rotation is a place, its angle is not
        assert_eq!(lines[5], "G68 X25.4 Y25.4 R45.");
        assert_eq!(lines[6], "G2 X50.8 Y0. I12.7 J0. K2.54");
        // a feed that is one over the time is no length, and a dwell is not either
        assert_eq!(lines[8], "G1 X101.6 F2.5");
        assert_eq!(lines[10], "G4 X1.5");
        assert!(c.notes.is_empty(), "{:?}", c.notes);
        // and back again
        let back = convert(&c.text, false, Kind::Mill);
        assert_eq!(back.text.lines().nth(1), Some("G0 X1.0 Y2.0"));
        assert_eq!(back.text.lines().nth(2), Some("G83 Z-1.0 R0.1 Q0.25 K3 P500 F10."));
    }

    #[test]
    fn a_lathe_programs_cycles_keep_their_block_numbers() {
        let src = "G20\nG50 S3000\nG96 S400 M3\nG0 X2.1 Z0.1\nG71 U0.08 R0.02\nG71 P100 Q200 U0.02 W0.005 F0.012\nN100 G0 X1.\nN200 G1 Z-1.5\nG70 P100 Q200\nG97 S1200\nG76 P020060 Q40 R0.002\nG76 X0.9 Z-1. P650 Q150 F0.0625\nG75 R0.02\nG75 X0.5 Z-0.5 P400 Q800 F0.004\n";
        let c = convert(src, true, Kind::Lathe);
        let l: Vec<&str> = c.text.lines().collect();
        assert_eq!(l[0], "G21");
        // a speed limit stays as it is; a surface speed goes from feet to metres
        assert_eq!(l[1], "G50 S3000");
        assert_eq!(l[2], "G96 S122 M3");
        assert_eq!(l[3], "G0 X53.34 Z2.54");
        assert_eq!(l[4], "G71 U2.032 R0.508");
        // P and Q name blocks
        assert_eq!(l[5], "G71 P100 Q200 U0.508 W0.127 F0.305");
        assert_eq!(l[8], "G70 P100 Q200");
        assert_eq!(l[9], "G97 S1200");
        // a thread's packed word is left; its depths are whole numbers of the control's smallest step
        assert_eq!(l[10], "G76 P020060 Q102 R0.051");
        assert_eq!(l[11], "G76 X22.86 Z-25.4 P1651 Q381 F1.5875");
        assert_eq!(l[13], "G75 X12.7 Z-12.7 P1016 Q2032 F0.102");
        assert_eq!(c.notes, vec!["1 surface speed (G96 S) changed to metres a minute".to_string()]);
    }

    #[test]
    fn a_program_that_does_not_say_its_units_is_told_them() {
        let src = "%\nO1001 (BRACKET)\n(T1 | 1/2 FLAT ENDMILL | H1 | TOOL DIA. - .5)\nG90 G54\nG0 X1.2345 Y0.5\nG1 Z-0.1250 F12.\n%\n";
        let c = convert(src, true, Kind::Mill);
        let l: Vec<&str> = c.text.lines().collect();
        assert_eq!(l[3], "G21");
        assert_eq!(l[4], "G90 G54");
        assert_eq!(l[5], "G0 X31.356 Y12.7");
        // and what was written to four places is written to three: it no longer looks like inches
        assert!(!detect(&c.text, Kind::Mill).doubtful());
        // the tool list's sizes go with the program
        assert_eq!(l[2], "(T1 | 1/2 FLAT ENDMILL | H1 | TOOL DIA. - 12.7)");
        assert!(c.notes[0].starts_with("G21 was written at the top"), "{:?}", c.notes);
        assert!(detect(&c.text, Kind::Mill).stated == Some((true, 3)));
        // said outright, with nothing converted
        assert_eq!(state("O1\n(A PART)\nG0 X1.\n", false), "O1\n(A PART)\nG20\nG0 X1.\n");
        assert_eq!(state("G21\nG0 X1.\n", false), "G21\nG0 X1.\n");
        // already there: nothing to do
        let same = convert("G21\nG1 X10. F200.\n", true, Kind::Mill);
        assert_eq!(same.text, "G21\nG1 X10. F200.\n");
        assert_eq!(same.notes, vec!["The program is already in millimetres (G21 on line 1)".to_string()]);
    }

    #[test]
    fn a_peck_is_never_made_a_hair_smaller() {
        // 2.5 mm is 0.098425 in: written as 0.0984 the same hole would take a fifth peck
        let c = convert("G21\nG83 X12. Y12. Z-8. R2. Q2.5 F120.\nG80\n", false, Kind::Mill);
        assert_eq!(c.text.lines().nth(1), Some("G83 X0.4724 Y0.4724 Z-0.315 R0.0787 Q0.0985 F4.7244"));
        // what is exact stays exact
        assert_eq!(round_up(2.54, 3), 2.54);
        assert_eq!(round_up(-0.25, 4), -0.25);
        assert_eq!(round_up(0.098425, 4), 0.0985);
        // a lathe's depth of cut, on the line of the cycle that has no P
        let c = convert("G21\nG71 U2.5 R0.5\nG71 P10 Q20 U0.4 W0.1 F0.25\n", false, Kind::Lathe);
        assert_eq!(c.text.lines().nth(1), Some("G71 U0.0985 R0.0197"));
        assert_eq!(c.text.lines().nth(2), Some("G71 P10 Q20 U0.0157 W0.0039 F0.0098"));
    }

    #[test]
    fn only_the_part_in_the_other_units_is_converted() {
        let c = convert("G21\nG1 X10. F200.\nG20\nG1 X1. F10.\n#100=5.\nG1 X#100\n", true, Kind::Mill);
        assert_eq!(c.text, "G21\nG1 X10. F200.\nG21\nG1 X25.4 F254.\n#100=5.\nG1 X#100\n");
        assert!(c.notes.iter().any(|n| n.contains("changed units part way")), "{:?}", c.notes);
        assert!(c.notes.iter().any(|n| n.starts_with("2 lines with macro arithmetic were left")), "{:?}", c.notes);
        // a Fusion tool list
        let c = convert("(T1 D=6. CR=0.5 - ZMIN=-5. - flat end mill)\nG21\nG1 X25.4 F508.\n", false, Kind::Mill);
        assert_eq!(c.text.lines().next(), Some("(T1 D=0.2362 CR=0.0197 - ZMIN=-0.1969 - flat end mill)"));
        assert_eq!(c.text.lines().nth(2), Some("G1 X1.0 F20."));
    }
}
