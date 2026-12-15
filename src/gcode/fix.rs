//! Attempts to fix what the checker finds. Each fix is the least change that
//! removes one message: a character put right, an offset number supplied, a
//! cancel code added. Nothing here can know what the programmer meant, so a
//! fix is an attempt: the program is checked again afterwards, and every
//! change can be undone.

use super::parse::{parse_line, parse_program, Line, TokenKind};
use super::Diagnostic;

/// The tool in the spindle when a line is reached: the last T called up that an M6 has changed to.
fn tool_at(lines: &[Line], line: usize) -> Option<u32> {
    let (mut tool, mut called) = (None, None);
    for l in lines.iter().take(line + 1) {
        if l.block_delete {
            continue;
        }
        if let Some(t) = l.get('T') {
            called = Some(t.max(0.0) as u32);
        }
        if l.has_code('M', 6.0) {
            if let Some(t) = called.take() {
                tool = Some(t);
            }
        }
    }
    tool
}

/// Whether a message is one this module has a fix for.
pub fn fixable(d: &Diagnostic) -> bool {
    kind(&d.message).is_some()
}

#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Character,
    RemarkCharacter,
    RemarkBracket,
    Tab,
    SmallLetters,
    OpenRemark,
    NoH,
    WrongH,
    NoD,
    WrongD,
    MissingLength,
    NotWhole,
    CompStillOn,
    CycleStillOn,
    Renumber,
    /// A letter with no number, on a line that has the same letter with one: it is left over.
    SpareLetter,
}

fn kind(message: &str) -> Option<Kind> {
    let m = message;
    Some(if m.starts_with("Illegal character") && m.contains("in a remark") {
        Kind::RemarkCharacter
    } else if m.starts_with("Illegal character") {
        Kind::Character
    } else if m.starts_with("Address '") && m.contains("is left over") {
        Kind::SpareLetter
    } else if m.starts_with("A '(' inside a remark") {
        Kind::RemarkBracket
    } else if m.starts_with("A tab:") {
        Kind::Tab
    } else if m.starts_with("A small letter") {
        Kind::SmallLetters
    } else if m.starts_with("Unterminated comment") {
        Kind::OpenRemark
    } else if m.starts_with("Tool length offset switched on with no H word") {
        Kind::NoH
    } else if m.starts_with("H0 cancels") || (m.starts_with('H') && m.contains("is not the length offset of the tool in the spindle")) {
        Kind::WrongH
    } else if m.starts_with("Cutter compensation switched on with no D word") {
        Kind::NoD
    } else if m.starts_with("D0 compensates") || (m.starts_with('D') && m.contains("is not the offset of the tool in the spindle")) {
        Kind::WrongD
    } else if m.contains("before the tool length offset is applied: G43 H") {
        Kind::MissingLength
    } else if m.contains("is not an offset number") {
        Kind::NotWhole
    } else if m.contains("with cutter compensation still on") {
        Kind::CompStillOn
    } else if m.starts_with("Tool change with a canned cycle still active") {
        Kind::CycleStillOn
    } else if m.contains("use Tools > Renumber") {
        Kind::Renumber
    } else {
        return None;
    })
}

/// What a character no control reads is put in place of: its plain equal, or nothing.
fn plain(c: char, in_remark: bool) -> &'static str {
    match c {
        '\u{00A0}' | '\u{202F}' | '\u{2007}' | '\t' => " ",
        '\u{2013}' | '\u{2014}' | '\u{2212}' => "-",
        '\u{00B0}' if in_remark => " DEG",
        '\u{00D8}' | '\u{00F8}' | '\u{2300}' if in_remark => "DIA ",
        '\u{00D7}' if in_remark => "X",
        '\u{00B5}' | '\u{03BC}' if in_remark => "U",
        '\u{2026}' if in_remark => "...",
        '\u{2018}' | '\u{2019}' | '\u{201C}' | '\u{201D}' => "",
        c if in_remark => match c {
            'À'..='Å' | 'à'..='å' => "A",
            'È'..='Ë' | 'è'..='ë' => "E",
            'Ì'..='Ï' | 'ì'..='ï' => "I",
            'Ò'..='Ö' | 'ò'..='ö' => "O",
            'Ù'..='Ü' | 'ù'..='ü' => "U",
            'Ç' | 'ç' => "C",
            'Ñ' | 'ñ' => "N",
            'ß' => "SS",
            c if c.is_whitespace() => " ",
            _ => "",
        },
        c if c.is_whitespace() => " ",
        _ => "",
    }
}

/// Attempts to fix one message. Gives the program as it would be, and what was done in a few words; `None`
/// where there is no fix, or the line is no longer what the message was written about.
pub fn fix(text: &str, d: &Diagnostic) -> Option<(String, String)> {
    let kind = kind(&d.message)?;
    let mut rows: Vec<String> = text.split('\n').map(str::to_string).collect();
    let n = d.line;
    let at = format!("line {}", n + 1);
    // ---- fixes to the whole program ----
    match kind {
        Kind::Tab => return Some((text.replace('\t', " "), "Tabs changed to spaces".into())),
        Kind::SmallLetters => {
            // (code only: what a remark says is left as it was written)
            let out: Vec<String> = rows
                .iter()
                .map(|src| {
                    let l = parse_line(src);
                    let mut s = src.clone().into_bytes();
                    for t in l.tokens.iter().filter(|t| !matches!(t.kind, TokenKind::Comment | TokenKind::Text)) {
                        for b in &mut s[t.start..t.end.min(src.len())] {
                            b.make_ascii_uppercase();
                        }
                    }
                    String::from_utf8(s).unwrap_or_else(|_| src.clone())
                })
                .collect();
            return Some((out.join("\n"), "Small letters in the code changed to capitals".into()));
        }
        Kind::Renumber => {
            // from the program's own first number, in its own step where it has one
            let lines = parse_program(text);
            let mut ns = lines.iter().filter_map(|l| l.n);
            let first = ns.next().unwrap_or(10.0).max(0.0) as u32;
            let step = ns.next().map(|s| s - first as f64).filter(|s| *s >= 1.0).map_or(10, |s| s as u32);
            return Some((super::transform::renumber(text, first, step), format!("Lines renumbered from N{} in steps of {}", first, step)));
        }
        _ => {}
    }
    let src = rows.get(n)?.clone();
    let lines = parse_program(text);
    let line = lines.get(n)?;
    let tool = tool_at(&lines, n);
    // where the code of the line begins: after any block-delete slash and line number
    let code_at = line.tokens.iter().find(|t| !matches!(t.kind, TokenKind::Whitespace | TokenKind::BlockDelete | TokenKind::LineNumber)).map_or(0, |t| t.start);
    let word = |letter: char, values: &[f64]| line.words.iter().find(|w| w.letter == letter && values.iter().any(|v| (w.value - v).abs() < 1e-9));
    let (new, what): (String, String) = match kind {
        Kind::Character | Kind::RemarkCharacter => {
            let bad = src.get(d.start..d.end)?;
            let c = bad.chars().next()?;
            let put = plain(c, kind == Kind::RemarkCharacter);
            let said = if put.is_empty() { "taken out".to_string() } else { format!("changed to '{}'", put.trim()) };
            let said = if put == " " { "changed to a space".to_string() } else { said };
            (format!("{}{}{}", &src[..d.start], put, &src[d.end..]), format!("Illegal character on {} {}", at, said))
        }
        Kind::RemarkBracket => {
            // the brackets inside the remark become dashes; the remark's own pair stays
            let mut depth = 0;
            let out: String = src
                .chars()
                .map(|c| match c {
                    '(' => {
                        depth += 1;
                        if depth > 1 { '-' } else { c }
                    }
                    ')' => {
                        depth -= 1;
                        if depth >= 1 { '-' } else { c }
                    }
                    c => c,
                })
                .collect();
            (out, format!("Brackets inside the remark on {} changed to dashes", at))
        }
        Kind::OpenRemark => {
            let (body, end) = match src.strip_suffix('\r') {
                Some(b) => (b, "\r"),
                None => (src.as_str(), ""),
            };
            (format!("{})", body) + end, format!("Remark on {} closed with ')'", at))
        }
        Kind::NoH | Kind::NoD => {
            let (letter, codes): (char, &[f64]) = if kind == Kind::NoH { ('H', &[43.0, 44.0, 43.4]) } else { ('D', &[41.0, 42.0]) };
            let (t, g) = (tool?, word('G', codes)?);
            // a letter that stands there with no number is given its number where it stands: adding the word
            // beside it would leave the bare letter in the line. With no such letter the word goes after the code
            match line.flags.iter().find(|f| f.0 == letter).filter(|f| src.is_char_boundary(f.1) && f.1 < src.len()) {
                Some((_, bare)) => (format!("{}{}{}{}", &src[..*bare], letter, t, &src[bare + 1..]), format!("The {} with no number on {} made {}{} (the tool in the spindle is T{})", letter, at, letter, t, t)),
                None => (format!("{} {}{}{}", &src[..g.end], letter, t, &src[g.end..]), format!("{}{} added to {} (the tool in the spindle is T{})", letter, t, at, t)),
            }
        }
        Kind::SpareLetter => {
            // ("Address 'H' has no numeric value: ...": the letter is the tenth character)
            let letter = d.message.chars().nth(9)?;
            let bare = line.flags.iter().find(|f| f.0 == letter && f.1 == d.start).or_else(|| line.flags.iter().find(|f| f.0 == letter))?.1;
            if !line.words.iter().any(|w| w.letter == letter) || bare >= src.len() || !src.is_char_boundary(bare) {
                return None;
            }
            // the letter goes, and with it one of the spaces it stood between
            let (mut from, mut to) = (bare, bare + 1);
            if src[..from].ends_with(' ') {
                from -= 1;
            } else if src[to..].starts_with(' ') {
                to += 1;
            }
            (format!("{}{}", &src[..from], &src[to..]), format!("The {} with no number on {} taken out: the line has its {} word already", letter, at, letter))
        }
        Kind::WrongH | Kind::WrongD => {
            let letter = if kind == Kind::WrongH { 'H' } else { 'D' };
            let t = tool?;
            let w = line.words.iter().find(|w| w.letter == letter)?;
            (format!("{}{}{}{}", &src[..w.start], letter, t, &src[w.end..]), format!("{}{} on {} changed to {}{}, the offset of the tool in the spindle", letter, w.value, at, letter, t))
        }
        Kind::NotWhole => {
            let w = line.words.iter().find(|w| (w.letter == 'H' || w.letter == 'D') && (w.value < 0.0 || w.value.fract() != 0.0))?;
            let to = w.value.abs().round() as i64;
            (format!("{}{}{}{}", &src[..w.start], w.letter, to, &src[w.end..]), format!("{}{} on {} changed to the whole number {}{}", w.letter, w.value, at, w.letter, to))
        }
        Kind::MissingLength => {
            let t = tool?;
            (format!("{}G43 H{} {}", &src[..code_at], t, &src[code_at..]), format!("G43 H{} added to the first Z move after the tool change, on {}", t, at))
        }
        Kind::CompStillOn | Kind::CycleStillOn => {
            // a line of its own before this one, numbered and indented as this one is not: plain
            let code = if kind == Kind::CompStillOn { "G40" } else { "G80" };
            let end = if src.ends_with('\r') { "\r" } else { "" };
            rows.insert(n, format!("{}{}", code, end));
            return Some((rows.join("\n"), format!("{} added before {}", code, at)));
        }
        Kind::Tab | Kind::SmallLetters | Kind::Renumber => return None,
    };
    if new == src {
        return None;
    }
    rows[n] = new;
    Some((rows.join("\n"), what))
}

/// What attempting every fix did.
#[derive(Debug, Clone, Default)]
pub struct Attempt {
    pub text: String,
    /// What was done, in the order it was done.
    pub done: Vec<String>,
    /// How many messages the program had before, and has now.
    pub before: usize,
    pub after: usize,
}

/// Attempts every fix there is, checking the program again after each round, since one fix can clear several
/// messages and uncover another. `check` is the checker, as the editor runs it.
pub fn fix_all(text: &str, check: &dyn Fn(&str) -> Vec<Diagnostic>) -> Attempt {
    let mut out = Attempt { text: text.to_string(), ..Default::default() };
    let mut found = check(text);
    out.before = found.len();
    // Fixes to one line come first, and fixes to the whole program (renumbering, tabs, capitals) only when no
    // line has anything left to fix: a line put right can change how it is numbered, and renumbering before that
    // would have to be done again. A whole-program fix that leaves its message standing is not repeated.
    let whole = |d: &Diagnostic| matches!(kind(&d.message), Some(Kind::Tab | Kind::SmallLetters | Kind::Renumber));
    let mut whole_done: Vec<Kind> = Vec::new();
    for _ in 0..16 {
        let mut changed = false;
        // one fix a line each round, from the foot of the program up, so that lines added do not move the rest
        let mut todo: Vec<&Diagnostic> = found.iter().filter(|d| fixable(d) && !whole(d)).collect();
        todo.sort_by(|a, b| b.line.cmp(&a.line).then(a.start.cmp(&b.start)));
        let mut last_line = usize::MAX;
        for d in todo {
            if d.line == last_line {
                continue;
            }
            // (a fix that leaves the program as it was is not a fix made, and is not said to be one)
            if let Some((new, what)) = fix(&out.text, d).filter(|f| f.0 != out.text) {
                out.text = new;
                out.done.push(what);
                last_line = d.line;
                changed = true;
            }
        }
        if !changed {
            // nothing left on any one line: one fix to the whole program, then everything is checked again
            let next = found.iter().find(|d| whole(d) && !kind(&d.message).is_some_and(|k| whole_done.contains(&k)));
            if let Some(d) = next {
                whole_done.extend(kind(&d.message));
                if let Some((new, what)) = fix(&out.text, d).filter(|f| f.0 != out.text) {
                    out.text = new;
                    out.done.push(what);
                }
                changed = true;
            }
        }
        if !changed {
            break;
        }
        found = check(&out.text);
    }
    out.after = found.len();
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::{analyze, interp::Options, reference::Dialect};

    fn check(text: &str) -> Vec<Diagnostic> {
        analyze(text, &Options { dialect: Dialect::Fanuc, rapid_rate: 5000.0 }).diagnostics
    }

    fn one(text: &str, says: &str) -> (String, String) {
        let found = check(text);
        let d = found.iter().find(|d| d.message.contains(says)).unwrap_or_else(|| panic!("no message with {says:?} in {:?}", found.iter().map(|d| &d.message).collect::<Vec<_>>()));
        assert!(fixable(d), "{}", d.message);
        fix(text, d).expect("a fix")
    }

    #[test]
    fn offset_numbers_are_supplied_from_the_tool_in_the_spindle() {
        let (t, what) = one("T3 M6\nG43 Z5.\nM30", "with no H word");
        assert_eq!(t, "T3 M6\nG43 H3 Z5.\nM30");
        assert!(what.contains("H3 added to line 2"), "{what}");
        assert_eq!(one("T3 M6\nG43 H0 Z5.\nM30", "H0 cancels").0, "T3 M6\nG43 H3 Z5.\nM30");
        assert_eq!(one("T3 M6\nG43 H7 Z5.\nM30", "is not the length offset").0, "T3 M6\nG43 H3 Z5.\nM30");
        assert_eq!(one("T3 M6\nG43 H3 Z5.\nG1 G41 X10. F200.\nG40 X0.\nM30", "with no D word").0, "T3 M6\nG43 H3 Z5.\nG1 G41 D3 X10. F200.\nG40 X0.\nM30");
        assert_eq!(one("T3 M6\nG43 H3 Z5.\nG1 G41 D0 X10. F200.\nG40 X0.\nM30", "D0 compensates").0, "T3 M6\nG43 H3 Z5.\nG1 G41 D3 X10. F200.\nG40 X0.\nM30");
        assert_eq!(one("T3 M6\nG43 H2.6 Z5.\nM30", "is not an offset number").0, "T3 M6\nG43 H3 Z5.\nM30");
        // the length offset left off after a tool change
        assert_eq!(one("T1 M6\nG43 H1 Z5.\nT2 M6\nN40 G0 Z5.\nM30", "G43 H2 is missing").0, "T1 M6\nG43 H1 Z5.\nT2 M6\nN40 G43 H2 G0 Z5.\nM30");
        // with no tool changed to, there is no number to give: nothing is guessed
        let found = check("G43 Z5.\nM30");
        let d = found.iter().find(|d| d.message.contains("with no H word")).unwrap();
        assert!(fix("G43 Z5.\nM30", d).is_none());
    }

    /// A letter left with no number (G43 H, G41 D) is given its number where it stands. Adding the word beside
    /// it left "G43 H2 H" in the program, which no control reads, with nothing said about it.
    #[test]
    fn a_letter_with_no_number_is_given_it_where_it_stands_and_a_spare_one_is_taken_out() {
        let (t, what) = one("T2 M6\nN270 G43 H Z15.\nM30", "with no H word");
        assert_eq!(t, "T2 M6\nN270 G43 H2 Z15.\nM30");
        assert!(what.contains("made H2"), "{what}");
        assert!(!check(&t).iter().any(|d| d.message.contains("no numeric value") || d.message.contains("no H word")), "{:?}", check(&t));
        assert_eq!(one("T3 M6\nG43 H3 Z5.\nG1 G41 D X10. F200.\nG40 X0.\nM30", "with no D word").0, "T3 M6\nG43 H3 Z5.\nG1 G41 D3 X10. F200.\nG40 X0.\nM30");
        // a program an earlier BiCAM left that way: the spare letter is found and taken out
        let (t, what) = one("T2 M6\nN270 G43 H2 H Z15.\nM30", "is left over");
        assert_eq!(t, "T2 M6\nN270 G43 H2 Z15.\nM30");
        assert!(what.contains("taken out"), "{what}");
        assert_eq!(one("T2 M6\nG43 H H2 Z15.\nM30", "is left over").0, "T2 M6\nG43 H2 Z15.\nM30");
        // a bare letter with nothing to say what its number should be is left for the programmer
        let found = check("T2 M6\nG43 H2 Z15.\nG1 X F200.\nM30");
        let d = found.iter().find(|d| d.message.contains("no numeric value")).expect("the bare X is found");
        assert!(!fixable(d) && fix("T2 M6\nG43 H2 Z15.\nG1 X F200.\nM30", d).is_none(), "{}", d.message);
        // all at once, with the controller left at Generic as the program opens with: the line is put right, the
        // message goes, and nothing is counted that changed nothing
        let generic = |t: &str| analyze(t, &Options { dialect: Dialect::Generic, rapid_rate: 5000.0 }).diagnostics;
        let text = "%\nO1\nN10 G21 G90 G17\nN20 T2 M6\nN30 S1000 M3\nN40 G0 X0. Y0.\nN270 G43 H Z15.\nN280 G1 Z-1. F100.\nN290 G0 Z50.\nN300 M30\n%\n";
        assert!(generic(text).iter().any(|d| d.line == 6 && d.message.contains("no numeric value")), "{:?}", generic(text));
        let a = fix_all(text, &generic);
        assert_eq!(a.text.lines().nth(6), Some("N270 G43 H2 Z15."));
        assert_eq!(a.done.len(), 1, "{:?}", a.done);
        assert!(!generic(&a.text).iter().any(|d| d.line == 6), "{:?}", generic(&a.text));
        let left = "%\nO1\nN10 G21 G90 G17\nN20 T2 M6\nN30 S1000 M3\nN40 G0 X0. Y0.\nN270 G43 H2 H Z15.\nN280 G1 Z-1. F100.\nN290 G0 Z50.\nN300 M30\n%\n";
        assert!(generic(left).iter().any(|d| d.line == 6 && d.message.contains("is left over")), "{:?}", generic(left));
        assert_eq!(fix_all(left, &generic).text.lines().nth(6), Some("N270 G43 H2 Z15."));
    }

    #[test]
    fn illegal_characters_are_put_right() {
        assert_eq!(one("G1 X10.\u{00A0}Y5. F200.\nM30", "non-breaking space").0, "G1 X10. Y5. F200.\nM30");
        assert_eq!(one("G1 X\u{2212}10. F200.\nM30", "not the minus sign").0, "G1 X-10. F200.\nM30");
        assert_eq!(one("\u{FEFF}G21\nM30", "byte order mark").0, "G21\nM30");
        assert_eq!(one("(DRILL 5 AT 45\u{00B0})\nM30", "degree sign").0, "(DRILL 5 AT 45 DEG)\nM30");
        assert_eq!(one("(\u{00D8}5 HOLE)\nM30", "diameter sign").0, "(DIA 5 HOLE)\nM30");
        assert_eq!(one("(CAF\u{00C9})\nM30", "in a remark").0, "(CAFE)\nM30");
        assert_eq!(one("(ROUGH (FIRST) PASS)\nM30", "A '(' inside a remark").0, "(ROUGH -FIRST- PASS)\nM30");
        assert_eq!(one("G1\tX10. F200.\nG1\tX20.\nM30", "A tab").0, "G1 X10. F200.\nG1 X20.\nM30");
        assert_eq!(one("g1 x10. f200. (first cut)\ng1 x20.\nM30", "small letter").0, "G1 X10. F200. (first cut)\nG1 X20.\nM30");
        assert_eq!(one("G1 X10. F200. (FIRST CUT\nM30", "Unterminated comment").0, "G1 X10. F200. (FIRST CUT)\nM30");
    }

    #[test]
    fn cancel_codes_are_added() {
        assert_eq!(one("T1 M6\nG43 H1 Z5.\nG1 G41 D1 X10. F200.\nM30", "ends with cutter compensation still on").0, "T1 M6\nG43 H1 Z5.\nG1 G41 D1 X10. F200.\nG40\nM30");
        assert_eq!(one("T1 M6\nG43 H1 Z5.\nG1 G41 D1 X10. F200.\nT2 M6\nG40\nM30", "Tool change with cutter compensation still on").0, "T1 M6\nG43 H1 Z5.\nG1 G41 D1 X10. F200.\nG40\nT2 M6\nG40\nM30");
    }

    #[test]
    fn every_fix_is_attempted_and_the_program_checked_again() {
        let text = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/samples/checks_example.nc")).unwrap();
        let a = fix_all(&text, &check);
        assert!(a.after < a.before, "{} then {}", a.before, a.after);
        assert!(a.done.len() >= 8, "{:?}", a.done);
        // nothing it can fix is left, and the text it leaves is plain
        let left = check(&a.text);
        assert!(left.iter().all(|d| !fixable(d) || fix(&a.text, d).is_none()), "{:?}", left.iter().filter(|d| fixable(d)).map(|d| &d.message).collect::<Vec<_>>());
        assert!(a.text.is_ascii(), "{}", a.text);
        assert!(left.iter().all(|d| !d.message.starts_with("Illegal character")));
        // a sound program is left as it is
        let sound = "T1 M6\nG43 H1 Z5.\nG1 Z-1. F100.\nG0 Z25.\nM30\n";
        let a = fix_all(sound, &check);
        assert!(a.done.is_empty() && a.text == sound, "{:?}", a.done);
    }

    /// Attempting every fix twice does nothing the second time, in the two cases that once kept it going.
    #[test]
    fn every_fix_once_is_enough() {
        // a numbered line that holds only a remark is renumbered with the rest
        let remark = "N10 G21\nN30 G0 X0. Y0.\nN20 (A REMARK)\nN40 G0 X5.\nN50 M30\n";
        let a = fix_all(remark, &check);
        assert!(a.done.iter().any(|d| d.contains("renumbered")), "{:?}", a.done);
        assert!(!check(&a.text).iter().any(|d| d.message.contains("use Tools > Renumber")), "{}", a.text);
        assert!(fix_all(&a.text, &check).done.is_empty());
        // a line put right can change the numbering: lines are put right first, and the renumbering is done last
        let both = "N10 G21\nN30 G0 X0. Y0.\nN20\u{00A0}G0 X5.\nN40 G0 X10.\nN50 M30\n";
        let a = fix_all(both, &check);
        assert!(fix_all(&a.text, &check).done.is_empty(), "{:?} then {:?}", a.done, fix_all(&a.text, &check).done);
        // and renumbering is never done over and over
        assert!(a.done.iter().filter(|d| d.contains("renumbered")).count() <= 1, "{:?}", a.done);
    }
}
