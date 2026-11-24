//! Sequence checks: codes that are each valid but are in the wrong order or
//! the wrong company. These read the program top to bottom the way an
//! operator would, looking for the set-up mistakes that crash machines.

use super::parse::{code_key, Line};
use super::reference::Dialect;
use super::{Diagnostic, Severity};

pub fn check(lines: &[Line], dialect: Dialect) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    if dialect.is_printer() {
        // on a printer T is a parameter of many M codes (M104 T0 ...)
        return out;
    }
    if dialect.is_lathe() {
        lathe(lines, &mut out);
        return out;
    }
    // length offsets are only expected in programs that use them at all
    // a wire machine or a cutting table has no spindle: M3 starts the cut and needs no speed
    let no_spindle = lines.iter().any(|l| l.wire);
    let uses_g43 = lines.iter().any(|l| !l.block_delete && (l.has_code('G', 43.0) || l.has_code('G', 43.4)));

    // tool in the spindle, and the one called up but not yet changed to
    let mut tool: Option<u32> = None;
    let mut called: Option<u32> = None;
    let mut comp_on = false;
    let mut cycle_on = false;
    let mut speed = 0.0f64;
    // a tool change has happened and its length offset has not been applied yet
    let mut needs_length: Option<u32> = None;
    // the kind of move in force: 0 rapid, 1 feed, 2 and 3 arcs
    let mut motion = 0u8;

    for (i, l) in lines.iter().enumerate() {
        if l.block_delete || l.words.is_empty() {
            continue;
        }
        let mut push = |start: usize, end: usize, severity: Severity, message: String| {
            out.push(Diagnostic { line: i, start, end, severity, message });
        };
        let g = |c: f64| l.has_code('G', c);
        let m = |c: f64| l.has_code('M', c);
        let t_word = l.words.iter().find(|w| w.letter == 'T');

        // ---- a tool word may share its line with M6 and nothing else ----------
        if let Some(t) = t_word {
            for w in l.words.iter().filter(|w| w.letter == 'M' && (w.value - 6.0).abs() > 1e-9) {
                push(
                    w.start,
                    w.end,
                    Severity::Error,
                    format!(
                        "{} is on the same line as T{}. The only M code a tool word may share a line with is M6",
                        code_key('M', w.value),
                        t.value as i64
                    ),
                );
            }
            called = Some(t.value.max(0.0) as u32);
        }

        if let Some(s) = l.get('S') {
            speed = s;
        }
        // ---- spindle started with nothing to turn at ----------------------------
        if (m(3.0) || m(4.0)) && speed <= 0.0 && !no_spindle {
            push(0, usize::MAX, Severity::Warning, "Spindle started with no speed set: give an S word before or with M3 / M4".into());
        }

        for w in l.codes('G').filter(|w| w.value.fract() == 0.0 && (0.0..=3.0).contains(&w.value)) {
            motion = w.value as u8;
        }

        // ---- H and D words: the offset numbers ------------------------------------------
        let h_word = l.words.iter().find(|w| w.letter == 'H');
        let d_word = l.words.iter().find(|w| w.letter == 'D');
        // (in a macro call or a G10 that sets offsets, H and D are whatever the macro makes of them)
        let free = l.has_macro || g(10.0) || g(65.0) || g(66.0) || m(98.0);
        let length_code = g(43.0) || g(44.0) || g(43.4);
        let comp_code = g(41.0) || g(42.0);
        if !free {
            let whole = |w: &super::parse::Word, what: &str, push: &mut dyn FnMut(usize, usize, Severity, String)| {
                if w.value < 0.0 || w.value.fract() != 0.0 {
                    push(w.start, w.end, Severity::Error, format!("{}{} is not an offset number: {} must be a whole number, 0 or more", w.letter, w.value, what));
                    false
                } else {
                    if w.value > 400.0 {
                        push(w.start, w.end, Severity::Info, format!("{}{} is a very high offset number: check that the control has that many", w.letter, w.value as i64));
                    }
                    true
                }
            };
            match (length_code, h_word) {
                (true, None) => push(0, usize::MAX, Severity::Warning, "Tool length offset switched on with no H word: the control uses whichever H was last given, or none. Say which, as in G43 H1".into()),
                (true, Some(h)) => {
                    if whole(h, "H", &mut push) && h.value == 0.0 {
                        push(h.start, h.end, Severity::Warning, "H0 cancels the tool length offset: the control will take the tool to have no length".into());
                    }
                }
                (false, Some(h)) => {
                    if whole(h, "H", &mut push) && !g(49.0) {
                        push(h.start, h.end, Severity::Info, format!("H{} has no G43 on its line: by itself it changes the length offset only if G43 is already in force", h.value as i64));
                    }
                }
                _ => {}
            }
            // (a control that takes the radius from its tool table needs no D: LinuxCNC, Grbl)
            let wants_d = matches!(dialect, Dialect::Generic | Dialect::Fanuc);
            match (comp_code, d_word) {
                (true, None) if wants_d => push(0, usize::MAX, Severity::Warning, "Cutter compensation switched on with no D word: the control uses whichever D was last given, or none. Say which, as in G41 D1".into()),
                (true, Some(d)) => {
                    if whole(d, "D", &mut push) && d.value == 0.0 {
                        push(d.start, d.end, Severity::Warning, "D0 compensates for no radius at all: the tool will cut on the programmed line".into());
                    }
                }
                (false, Some(d)) => {
                    if whole(d, "D", &mut push) {
                        push(d.start, d.end, Severity::Info, format!("D{} has no G41 or G42 on its line: by itself it changes the radius offset only if compensation is already on", d.value as i64));
                    }
                }
                _ => {}
            }
            // compensation is switched on and off along a straight move, never round an arc
            if (comp_code || (g(40.0) && comp_on)) && motion >= 2 && (l.has('X') || l.has('Y')) {
                push(0, usize::MAX, Severity::Warning, format!("Cutter compensation switched {} in an arc (G{}): most controls alarm. Switch it on a straight move", if comp_code { "on" } else { "off" }, motion));
            }
        }

        // ---- cutter compensation and canned cycles: on, off, and what is active
        if g(40.0) {
            comp_on = false;
        }
        if g(41.0) || g(42.0) {
            comp_on = true;
            if let (Some(d), Some(t)) = (l.words.iter().find(|w| w.letter == 'D'), tool) {
                if d.value as i64 != t as i64 {
                    push(d.start, d.end, Severity::Info, format!("D{} is not the offset of the tool in the spindle (T{})", d.value as i64, t));
                }
            }
        }
        if g(80.0) {
            cycle_on = false;
        }
        if l.codes('G').any(|w| w.value.fract() == 0.0 && (73.0..=89.0).contains(&w.value) && w.value != 80.0) {
            cycle_on = true;
        }

        // ---- tool change ----------------------------------------------------------
        if m(6.0) {
            if comp_on {
                push(0, usize::MAX, Severity::Warning, "Tool change with cutter compensation still on: cancel it with G40 first".into());
            }
            if cycle_on {
                push(0, usize::MAX, Severity::Warning, "Tool change with a canned cycle still active: cancel it with G80 first".into());
                cycle_on = false;
            }
            if let Some(t) = called.take() {
                tool = Some(t);
            }
            needs_length = if uses_g43 { tool } else { None };
            continue;
        }

        // ---- tool length offset: applied, and the right one --------------------------
        if g(43.0) || g(43.4) {
            if let (Some(h), Some(t)) = (l.words.iter().find(|w| w.letter == 'H'), tool) {
                if h.value as i64 != t as i64 {
                    push(h.start, h.end, Severity::Warning, format!("H{} is not the length offset of the tool in the spindle (T{})", h.value as i64, t));
                }
            }
            needs_length = None;
        } else if let Some(t) = needs_length {
            // moves in machine coordinates and to home do not depend on the offset
            let machine_move = g(53.0) || g(28.0) || g(30.0);
            if l.has('Z') && !machine_move {
                push(
                    0,
                    usize::MAX,
                    Severity::Warning,
                    format!("Z moves after the tool change before the tool length offset is applied: G43 H{} is missing", t),
                );
                needs_length = None;
            }
        }

        // ---- end of program ---------------------------------------------------------
        if (m(30.0) || m(2.0)) && comp_on {
            push(0, usize::MAX, Severity::Warning, "Program ends with cutter compensation still on: cancel it with G40".into());
            comp_on = false;
        }
    }
    out
}

/// Lathe tool words carry the turret station and the offset together.
fn lathe(lines: &[Line], out: &mut Vec<Diagnostic>) {
    for (i, l) in lines.iter().enumerate() {
        if l.block_delete {
            continue;
        }
        let Some(t) = l.words.iter().find(|w| w.letter == 'T') else { continue };
        let n = t.value.max(0.0) as u32;
        if n < 100 {
            continue;
        }
        let (station, offset) = (n / 100, n % 100);
        // T0100 cancels the offset, which is normal at the end of a tool's work
        if offset != 0 && offset != station {
            out.push(Diagnostic {
                line: i,
                start: t.start,
                end: t.end,
                severity: Severity::Info,
                message: format!("T{:04} calls tool {} with offset {}: check that is intended", n, station, offset),
            });
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::parse::parse_program;

    fn msgs(src: &str, d: Dialect) -> Vec<String> {
        check(&parse_program(src), d).into_iter().map(|d| d.message).collect()
    }

    #[test]
    fn h_and_d_words_are_checked() {
        let has = |m: &[String], what: &str| m.iter().any(|s| s.contains(what));
        // a sound program says nothing
        let m = msgs("T1 M6\nG43 H1 Z5.\nG1 G41 D1 X10. F200.\nG1 Y10.\nG40 X0.\nM30", Dialect::Fanuc);
        assert!(m.is_empty(), "{m:?}");
        // length offset on with no H, with H0, and with an H that is no offset number
        assert!(has(&msgs("T1 M6\nG43 Z5.\nM30", Dialect::Fanuc), "with no H word"));
        assert!(has(&msgs("T1 M6\nG43 H0 Z5.\nM30", Dialect::Fanuc), "H0 cancels"));
        assert!(has(&msgs("T1 M6\nG43 H1.5 Z5.\nM30", Dialect::Fanuc), "H must be a whole number"));
        assert!(has(&msgs("T1 M6\nG43 H-1 Z5.\nM30", Dialect::Fanuc), "H must be a whole number"));
        assert!(has(&msgs("T1 M6\nG43 H900 Z5.\nM30", Dialect::Fanuc), "very high offset number"));
        // an H by itself
        assert!(has(&msgs("T1 M6\nG43 H1 Z5.\nH2\nM30", Dialect::Fanuc), "H2 has no G43 on its line"));
        // compensation on with no D, with D0, and a D by itself
        assert!(has(&msgs("T1 M6\nG43 H1 Z5.\nG1 G41 X10. F200.\nG40 X0.\nM30", Dialect::Fanuc), "with no D word"));
        assert!(has(&msgs("T1 M6\nG43 H1 Z5.\nG1 G41 D0 X10. F200.\nG40 X0.\nM30", Dialect::Fanuc), "D0 compensates for no radius"));
        assert!(has(&msgs("T1 M6\nG43 H1 Z5.\nG1 X5. D3 F200.\nM30", Dialect::Fanuc), "D3 has no G41 or G42"));
        // (a control that takes the radius from its tool table needs no D)
        assert!(!has(&msgs("T1 M6\nG43 H1 Z5.\nG1 G41 X10. F200.\nG40 X0.\nM30", Dialect::LinuxCnc), "with no D word"));
        // compensation switched on or off round an arc
        assert!(has(&msgs("T1 M6\nG43 H1 Z5.\nG2 G41 D1 X10. Y0. R5. F200.\nG1 G40 X0.\nM30", Dialect::Fanuc), "switched on in an arc"));
        assert!(has(&msgs("T1 M6\nG43 H1 Z5.\nG1 G41 D1 X10. F200.\nG3 G40 X0. Y0. R5.\nM30", Dialect::Fanuc), "switched off in an arc"));
        // in a macro call, H and D are the macro's own
        assert!(msgs("T1 M6\nG43 H1 Z5.\nG65 P9000 H3 D2\nM30", Dialect::Fanuc).is_empty());
    }

    #[test]
    fn a_tool_word_only_shares_its_line_with_m6() {
        assert!(msgs("T1 M6\nG43 H1 Z5.\nM30", Dialect::Fanuc).is_empty());
        let m = msgs("T1 M3\nM30", Dialect::Fanuc);
        assert!(m.iter().any(|s| s.contains("M3 is on the same line as T1")), "{m:?}");
        // M6 itself is fine, the extra one is not
        let m = msgs("T2 M6 M8\nM30", Dialect::Fanuc);
        assert_eq!(m.iter().filter(|s| s.contains("same line as T2")).count(), 1);
        assert!(m[0].starts_with("M8"));
        // a T word alone (pre-selecting the next tool) is fine
        assert!(msgs("T3\nM6\nM30", Dialect::Fanuc).is_empty());
        // printers and lathes use T differently
        assert!(msgs("M104 T0 S200", Dialect::Marlin).is_empty());
        assert!(msgs("T0101 M8\nM30", Dialect::Lathe).is_empty());
    }

    #[test]
    fn tool_length_offset_after_a_tool_change() {
        // right offset, applied before Z moves: nothing to say
        assert!(msgs("T1 M6\nG0 G90 G54 X0 Y0 S1000 M3\nG43 H1 Z5.\nG1 Z-1. F100.\nM30", Dialect::Fanuc).is_empty());
        // wrong H
        let m = msgs("T1 M6\nG43 H2 Z5.\nT2 M6\nG43 H2 Z5.\nM30", Dialect::Fanuc);
        assert_eq!(m.len(), 1);
        assert!(m[0].contains("H2 is not the length offset") && m[0].contains("T1"));
        // Z moved before the offset
        let m = msgs("T1 M6\nG43 H1 Z5.\nT2 M6\nG0 Z5.\nG43 H2 Z5.\nM30", Dialect::Fanuc);
        assert!(m.iter().any(|s| s.contains("G43 H2 is missing")), "{m:?}");
        // going home in machine coordinates first is the normal thing to do
        assert!(msgs("T1 M6\nG43 H1 Z5.\nG91 G28 Z0.\nT2 M6\nG53 Z0.\nG43 H2 Z5.\nM30", Dialect::Fanuc).is_empty());
        // a program that never uses G43 (Grbl) is not nagged about it
        assert!(msgs("T1 M6\nG0 Z5\nG1 Z-1 F100\nM30", Dialect::Grbl).is_empty());
    }

    #[test]
    fn things_left_on_at_the_wrong_moment() {
        let m = msgs("T1 M6\nG43 H1 Z5.\nG41 D1 X1.\nT2 M6\nM30", Dialect::Fanuc);
        assert!(m.iter().any(|s| s.contains("cutter compensation still on")), "{m:?}");
        let m = msgs("T1 M6\nG43 H1 Z5.\nG81 Z-5. R1. F100.\nT2 M6\nM30", Dialect::Fanuc);
        assert!(m.iter().any(|s| s.contains("canned cycle still active")), "{m:?}");
        let m = msgs("G41 D1 X1.\nM30", Dialect::Fanuc);
        assert!(m.iter().any(|s| s.contains("Program ends with cutter compensation")));
        // cancelled in time
        assert!(msgs("T1 M6\nG43 H1 Z5.\nG41 D1 X1.\nG40 X0.\nG81 Z-5. R1. F100.\nG80\nT2 M6\nG43 H2 Z5.\nM30", Dialect::Fanuc).is_empty());
    }

    #[test]
    fn spindle_and_offsets() {
        assert!(msgs("M3\nM30", Dialect::Fanuc).iter().any(|s| s.contains("no speed set")));
        assert!(msgs("S1000 M3\nM30", Dialect::Fanuc).is_empty());
        assert!(msgs("M3 S1000\nM30", Dialect::Fanuc).is_empty());
        let m = msgs("T1 M6\nG43 H1 Z5.\nG41 D3 X1.\nG40\nM30", Dialect::Fanuc);
        assert!(m.iter().any(|s| s.contains("D3 is not the offset")));
        // lathe: tool 1 with offset 2 is worth a second look, T0100 is not
        assert_eq!(msgs("T0102\nT0100\nT0303\nM30", Dialect::Lathe).len(), 1);
    }
}
