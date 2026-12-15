//! Stateless, per-line and whole-program checks. Checks that need the
//! machine state (feed, arcs, cycles) live in the interpreter.

use super::parse::{code_key, Line};
use super::reference::{lookup, lookup_any, Dialect, Group};
use super::{Diagnostic, Severity};

pub fn lint(lines: &[Line], source: &str, dialect: Dialect) -> Vec<Diagnostic> {
    let wire = lines.iter().any(|l| l.wire);
    // (a program in the words of another make of lathe: codes a Fanuc does not have are that lathe's own)
    let own = lines.iter().any(|l| l.worded);
    let text: Vec<&str> = source.split('\n').collect();
    let (mut told_tab, mut told_small) = (false, false);
    let mut out = Vec::new();
    let mut last_n: Option<f64> = None;
    let mut warned_n = false;
    let mut warned_decimal = false;
    let mut has_end = false;
    let mut has_percent_end = false;
    let mut last_code_line = None;

    for (i, l) in lines.iter().enumerate() {
        let mut push = |start: usize, end: usize, severity: Severity, message: String| {
            out.push(Diagnostic { line: i, start, end, severity, message });
        };

        for e in &l.errors {
            push(e.start, e.end, Severity::Error, e.message.clone());
        }
        // ---- characters a control cannot read: in remarks, where the parser lets anything by ----
        if let Some(src) = text.get(i) {
            for t in l.tokens.iter().filter(|t| matches!(t.kind, super::parse::TokenKind::Comment | super::parse::TokenKind::Text)) {
                let Some(remark) = src.get(t.start..t.end) else { continue };
                let mut told = 0;
                for (at, c) in remark.char_indices() {
                    let bad = !c.is_ascii() || (c.is_control() && c != '\t' && c != '\r');
                    if bad && told < 3 {
                        told += 1;
                        let (from, to) = (t.start + at, t.start + at + c.len_utf8());
                        push(from, to, if c.is_control() { Severity::Error } else { Severity::Warning }, super::parse::illegal_character(&remark[at..], true));
                    }
                }
                // a bracket opened inside a remark: the control ends the remark at the first one closed
                if remark.starts_with('(') && remark[1..].contains('(') && !dialect.is_printer() {
                    let at = t.start + 1 + remark[1..].find('(').unwrap_or(0);
                    push(at, at + 1, Severity::Warning, "A '(' inside a remark: the control ends the remark at the first ')', and reads what follows as code".into());
                }
            }
            if !dialect.is_printer() {
                if !told_tab {
                    if let Some(at) = src.find('\t') {
                        told_tab = true;
                        push(at, at + 1, Severity::Info, "A tab: some controls do not read tabs. Use spaces (this is said once for the program)".into());
                    }
                }
                if !told_small {
                    let code = l.tokens.iter().find(|t| matches!(t.kind, super::parse::TokenKind::Word | super::parse::TokenKind::LineNumber) && src.get(t.start..t.end).is_some_and(|w| w.starts_with(|c: char| c.is_ascii_lowercase())));
                    if let Some(t) = code {
                        told_small = true;
                        push(t.start, t.end, Severity::Info, "A small letter: it is read here as a capital, but some controls read capitals only (this is said once for the program)".into());
                    }
                }
            }
        }
        // A letter with no number. A printer's firmware reads some commands with bare letters (G28 X Y homes
        // those axes), so there nothing is said; and Generic, which reads a printer's program as well as a
        // machine tool's, lets them by on a line with such a command and nowhere else. On every other line a
        // bare letter is an error to any control. Where the line has the same letter with its number, the bare
        // one is said to be left over, which is a thing that can be put right without asking.
        if !dialect.is_printer() && !(dialect == Dialect::Generic && takes_bare_letters(l)) {
            for (letter, at) in &l.flags {
                let twin = l.words.iter().find(|w| w.letter == *letter).and_then(|w| text.get(i)?.get(w.start..w.end));
                push(*at, at + 1, Severity::Error, match twin {
                    Some(twin) => format!("Address '{}' has no numeric value: {} is on the same line, so this one is left over", letter, twin.trim()),
                    None => format!("Address '{}' has no numeric value", letter),
                });
            }
        }
        if l.block_delete {
            continue;
        }

        // line numbers (each channel of a program numbers its lines for itself)
        if l.channel.is_some() {
            last_n = None;
        }
        if let Some(n) = l.n {
            if let Some(prev) = last_n {
                if n <= prev && !warned_n {
                    warned_n = true;
                    let what = if n == prev { "repeats" } else { "is lower than" };
                    push(
                        0,
                        usize::MAX,
                        Severity::Info,
                        format!("Line number N{} {} the previous one (N{}); use Tools > Renumber to fix", n, what, prev),
                    );
                }
            }
            last_n = Some(n);
        }

        if !l.words.is_empty() {
            last_code_line = Some(i);
            has_percent_end = false;
        } else if l.tokens.iter().any(|t| t.kind == super::parse::TokenKind::Percent) && last_code_line.is_some() {
            has_percent_end = true;
        }

        // a place no machine can go to: a slip of the finger, a lost decimal point
        for w in l.words.iter().filter(|w| "XYZUVWIJKR".contains(w.letter) && w.value.abs() > 100_000.0) {
            push(w.start, w.end, Severity::Warning, format!("{}{} is further than any machine goes: check the number for a slip or a lost decimal point", w.letter, w.value));
        }

        // unknown / unsupported codes, and modal conflicts
        let mut groups: Vec<(Group, String)> = Vec::new();
        let mut m_count = 0;
        for w in l.words.iter().filter(|w| w.letter == 'G' || w.letter == 'M') {
            let key = code_key(w.letter, w.value);
            if w.value < 0.0 {
                push(w.start, w.end, Severity::Error, format!("{} codes cannot be negative", w.letter));
                continue;
            }
            if w.letter == 'M' {
                m_count += 1;
                if matches!(w.value as i64, 2 | 30 | 99) && !(dialect.is_printer() && w.value == 30.0) {
                    has_end = true;
                }
            }
            match lookup(&key, dialect) {
                Some(info) => {
                    // G80 beside G0 is the standard CAM safety line (G0 G17 G40 G49 G80 G90)
                    if info.group.exclusive() && key != "G80" {
                        if let Some((_, other)) = groups.iter().find(|(g, k)| *g == info.group && *k != key) {
                            push(
                                w.start,
                                w.end,
                                Severity::Error,
                                format!("{} and {} are both {} codes; only one is allowed per line", other, key, info.group.name()),
                            );
                        }
                        groups.push((info.group, key));
                    }
                }
                // a wire machine's M codes are its own: nothing to say about them
                None if wire && key.starts_with('M') => {}
                None if own => {}
                None => match lookup_any(&key) {
                    Some(info) => push(
                        w.start,
                        w.end,
                        Severity::Warning,
                        format!("{} ({}) is not supported by {}", key, info.name, dialect.name()),
                    ),
                    // user M-codes and vendor macros are common; do not call them errors
                    None => push(w.start, w.end, Severity::Warning, format!("Unknown code {}", key)),
                },
            }
        }
        if dialect == Dialect::Fanuc && m_count > 1 {
            push(0, usize::MAX, Severity::Warning, "Several M codes on one line: many Fanuc controls accept only one per block".into());
        }

        // repeated parameter words
        let param_line = dialect.is_printer() && l.has('M');
        if !param_line {
            for (k, w) in l.words.iter().enumerate() {
                if matches!(w.letter, 'G' | 'M') {
                    continue;
                }
                if l.words[..k].iter().any(|p| p.letter == w.letter) {
                    push(w.start, w.end, Severity::Error, format!("Word {} appears more than once on this line", w.letter));
                }
            }
        }

        // Fanuc: integers without a decimal point may be read as least increments
        if dialect == Dialect::Fanuc && !warned_decimal {
            for w in &l.words {
                if !matches!(w.letter, 'X' | 'Y' | 'Z' | 'I' | 'J' | 'K' | 'R') {
                    continue;
                }
                let tok = &l.tokens[w.token];
                let _ = tok;
                if w.value != 0.0 && w.value.fract() == 0.0 && !has_decimal_point(l, w.token) {
                    warned_decimal = true;
                    push(
                        w.start,
                        w.end,
                        Severity::Info,
                        format!(
                            "{0}{1} has no decimal point: Fanuc controls without calculator-type input read it as {1} least increments (e.g. 0.001 mm), not {1}.0",
                            w.letter, w.value
                        ),
                    );
                    break;
                }
            }
        }
    }

    if !dialect.is_printer() && !has_end && !has_percent_end {
        if let Some(line) = last_code_line {
            out.push(Diagnostic {
                line,
                start: 0,
                end: usize::MAX,
                severity: Severity::Info,
                message: "Program has no end code (M2 or M30)".into(),
            });
        }
    }
    out
}

/// Token text is not stored, so the decimal check is done on the value's span length:
/// a word like `X10` spans exactly the letter plus the integer digits.
fn has_decimal_point(l: &Line, token: usize) -> bool {
    let t = &l.tokens[token];
    let int_digits = format!("{}", t.value.abs() as i64).len();
    let sign = usize::from(t.value < 0.0);
    // any extra characters beyond letter + sign + digits mean a '.', leading zeros or spaces;
    // treat those as "has a decimal point" to stay quiet when unsure
    t.end - t.start > 1 + sign + int_digits
}

/// Whether a line holds a command a 3D printer's firmware reads bare letters with: G28 X Y homes those axes,
/// M84 X lets that motor go, and the firmware's own settings (M100 and up) take letters as switches.
fn takes_bare_letters(l: &Line) -> bool {
    l.words.iter().any(|w| match w.letter {
        'G' => matches!(w.value as i64, 28 | 29 | 34),
        'M' => matches!(w.value as i64, 17 | 18 | 84) || w.value >= 100.0,
        _ => false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::parse::parse_program;

    fn msgs(src: &str, d: Dialect) -> Vec<String> {
        lint(&parse_program(src), src, d).into_iter().map(|d| d.message).collect()
    }

    #[test]
    fn a_lathe_with_words_of_its_own_is_not_told_they_are_unknown() {
        let body = "$1\nG40 G97 G99\nT0100\nM3 S1=3000\nG0 X10. Z0. T01 M52\nG1 X-1. F0.1\nM53\nM7\nM6\nM56\nG999\nN999\nM2\nM99\n$2\nG999\nN999\nM2\nM99\n$3\nM16\nG114.1 H1 D-2\nM77\nM15\nG113\nM23 S2=2000\nM25\nG999\nN999\nM2\nM99\n%\n";
        // as a Fanuc lathe's it is full of codes that lathe does not have
        let plain = msgs(&format!("%\nO1 (X)\n{body}"), Dialect::Lathe);
        assert!(plain.iter().any(|m| m == "Unknown code M52") && plain.iter().any(|m| m.starts_with("M7 (")) && plain.iter().any(|m| m == "Unknown code G999"), "{plain:?}");
        // said to be in a Citizen's words, they are that lathe's own; and each channel numbers its lines for itself
        let own = msgs(&format!("%\nO1 (X)\n( POST: CITIZEN CINCOM M32 )\n{body}"), Dialect::Lathe);
        assert!(!own.iter().any(|m| m.contains("Unknown code") || m.contains("is not supported") || m.contains("Line number")), "{own:?}");
    }

    /// A letter with no number is an error on a machine tool whatever the controller is set to, Generic
    /// included; a printer's commands that are written with bare letters are let by.
    #[test]
    fn a_letter_with_no_number_is_found_with_any_controller_but_a_printers() {
        let bare = |m: &Vec<String>| m.iter().filter(|m| m.contains("has no numeric value")).count();
        for d in [Dialect::Generic, Dialect::Fanuc, Dialect::LinuxCnc, Dialect::Grbl] {
            let m = msgs("%\nO1\nN10 G21 G90\nN20 G43 H Z15.\nN30 G1 X F200.\nN40 M30\n%", d);
            assert_eq!(bare(&m), 2, "{d:?}: {m:?}");
        }
        // with the same letter numbered on the line, it is said to be left over
        let m = msgs("N20 G43 H2 H Z15.\nM30", Dialect::Generic);
        assert!(m.iter().any(|m| m == "Address 'H' has no numeric value: H2 is on the same line, so this one is left over"), "{m:?}");
        // a printer's homing and motor commands, as its own firmware reads them and as Generic does
        for d in [Dialect::Marlin, Dialect::Generic] {
            let m = msgs("G28 X Y\nG29\nM84 X Y E\nM420 S\nG1 X10 F1500", d);
            assert_eq!(bare(&m), 0, "{d:?}: {m:?}");
        }
    }

    #[test]
    fn clean_program() {
        assert!(msgs("%\nO1000\nN10 G21 G90 G17\nN20 G0 X0 Y0\nN30 M30\n%", Dialect::Generic).is_empty());
    }

    #[test]
    fn modal_conflict_and_duplicates() {
        let m = msgs("G0 G1 X1\nM30", Dialect::Generic);
        assert!(m.iter().any(|s| s.contains("motion codes")), "{m:?}");
        let m = msgs("G1 X1 X2\nM30", Dialect::Generic);
        assert!(m.iter().any(|s| s.contains("more than once")));
        // different groups are fine, coolant pair is fine
        assert!(msgs("G90 G21 G0 X1 M7 M8\nM30", Dialect::LinuxCnc).is_empty());
    }

    #[test]
    fn cam_safety_line_is_accepted() {
        assert!(msgs("G21\nG0 G17 G40 G49 G80 G90\nM30", Dialect::Fanuc).is_empty());
    }

    #[test]
    fn dialect_support() {
        let m = msgs("M104 S200\nM30", Dialect::Grbl);
        assert!(m.iter().any(|s| s.contains("not supported by Grbl")));
        let m = msgs("G123\nM30", Dialect::Generic);
        assert!(m.iter().any(|s| s.contains("Unknown code G123")));
        assert!(msgs("G28 X Y\nM104 S200", Dialect::Marlin).is_empty());
    }

    #[test]
    fn missing_end_and_fanuc_decimal() {
        assert!(msgs("G0 X1.", Dialect::Grbl).iter().any(|s| s.contains("no end code")));
        assert!(msgs("G0 X10\nM30", Dialect::Fanuc).iter().any(|s| s.contains("decimal point")));
        assert!(!msgs("G0 X10.\nM30", Dialect::Fanuc).iter().any(|s| s.contains("decimal point")));
    }

    #[test]
    fn a_place_no_machine_goes_to_is_told_of() {
        let m = msgs("G21 G90\nG1 X1999999999 F200.\nG1 X25. Y-30.5\nM30", Dialect::Fanuc);
        assert_eq!(m.iter().filter(|s| s.contains("further than any machine goes")).count(), 1, "{m:?}");
        assert!(msgs("G21 G90\nG1 X99000. F200.\nM30", Dialect::Fanuc).iter().all(|s| !s.contains("further than any machine")));
    }

    #[test]
    fn illegal_characters_are_found_and_named() {
        let has = |m: &[String], what: &str| m.iter().any(|s| s.contains(what));
        // plain programs say nothing of characters
        let m = msgs("%\nO1000 (PLATE - OP 1)\nG21 G90\nG1 X10. F200. (FIRST CUT, 2 MM DEEP)\nM30\n%", Dialect::Fanuc);
        assert!(!has(&m, "Illegal character") && !has(&m, "A tab") && !has(&m, "small letter"), "{m:?}");
        // outside a remark: named for what it is
        assert!(has(&msgs("G1 X10.\u{00A0}Y5. F200.\nM30", Dialect::Fanuc), "non-breaking space"));
        assert!(has(&msgs("G1 X\u{2212}10. F200.\nM30", Dialect::Fanuc), "not the minus sign"));
        assert!(has(&msgs("G1 X10. F200. @\nM30", Dialect::Fanuc), "Illegal character '@' (U+0040)"));
        assert!(has(&msgs("\u{FEFF}G21\nM30", Dialect::Fanuc), "byte order mark"));
        // inside a remark, where anything used to pass
        let m = msgs("(DRILL \u{00D8}5 AT 45\u{00B0})\nM30", Dialect::Fanuc);
        assert!(has(&m, "diameter sign") && has(&m, "degree sign") && has(&m, "in a remark"), "{m:?}");
        assert!(has(&msgs("(TOOL \u{201C}A\u{201D})\nM30", Dialect::Fanuc), "curly quote"));
        assert!(has(&msgs("(ROUGH (FIRST) PASS)\nM30", Dialect::Fanuc), "A '(' inside a remark"));
        // tabs and small letters, once each
        let m = msgs("G1\tX10. F200.\nG1\tX20.\ng1 x30.\ng1 x40.\nM30", Dialect::Fanuc);
        assert_eq!(m.iter().filter(|s| s.starts_with("A tab")).count(), 1, "{m:?}");
        assert_eq!(m.iter().filter(|s| s.starts_with("A small letter")).count(), 1, "{m:?}");
        // a printer's program may have small letters and tabs
        assert!(!has(&msgs("g28\nm104 s200\n", Dialect::Marlin), "small letter"));
    }
}
