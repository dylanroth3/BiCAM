//! Good-practice checks: things a controller will run without complaint but a
//! machinist would not do. Several need to know what has already been cut, so
//! a small model of the stock is cut as the program is followed.

use super::interp::{MoveKind, Segment, Snapshot};
use super::parse::Line;
use super::reference::Dialect;
use super::{Diagnostic, Severity};
use crate::stock::{guess_tools, tool_descriptions, Stock, ToolKind, ToolShape};
use std::collections::HashSet;

/// The pitch of the thread a tap cuts, in millimetres, from its description:
/// `M6X1.0`, `M8 X 1.25`, `1/4-20`, `#10-32`.
pub fn thread_pitch_mm(desc: &str) -> Option<f64> {
    let d = desc.to_ascii_uppercase();
    let b = d.as_bytes();
    let number = |from: usize| -> Option<(f64, usize)> {
        let mut end = from;
        while end < b.len() && (b[end].is_ascii_digit() || b[end] == b'.') {
            end += 1;
        }
        d[from..end].trim_end_matches('.').parse::<f64>().ok().map(|v| (v, end))
    };
    for i in 0..b.len() {
        // metric: M<diameter> X <pitch>
        if b[i] == b'M' && (i == 0 || !b[i - 1].is_ascii_alphanumeric()) {
            if let Some((_, mut at)) = number(i + 1) {
                while at < b.len() && b[at] == b' ' {
                    at += 1;
                }
                if at < b.len() && b[at] == b'X' {
                    at += 1;
                    while at < b.len() && b[at] == b' ' {
                        at += 1;
                    }
                    if let Some((pitch, _)) = number(at) {
                        if pitch > 0.0 && pitch < 10.0 {
                            return Some(pitch);
                        }
                    }
                }
            }
        }
        // inch: <size>-<threads per inch>, the size being a fraction, a number or #n
        if b[i] == b'-' && i > 0 && (b[i - 1].is_ascii_digit()) {
            if let Some((tpi, end)) = number(i + 1) {
                let whole = end >= b.len() || !b[end].is_ascii_digit();
                if whole && tpi.fract() == 0.0 && (4.0..=120.0).contains(&tpi) {
                    return Some(25.4 / tpi);
                }
            }
        }
    }
    None
}

pub fn check(lines: &[Line], text: &str, segments: &[Segment], snapshots: &[Snapshot], dialect: Dialect) -> Vec<Diagnostic> {
    let mut out: Vec<Diagnostic> = Vec::new();
    if dialect.is_printer() || dialect.is_lathe() || segments.is_empty() {
        return out;
    }
    let tools = guess_tools(lines, text);
    if tools.is_empty() {
        return out; // nothing is known about any tool, so nothing can be judged
    }
    let notes = tool_descriptions(lines, text, false);
    let shape_of = |t: u32| -> Option<ToolShape> { tools.get(&t).copied() };

    // feed per revolution (G95) or per minute (G94), line by line
    let mut per_rev = Vec::with_capacity(lines.len());
    let mut mode = false;
    for l in lines {
        if l.has_code('G', 95.0) {
            mode = true;
        } else if l.has_code('G', 94.0) {
            mode = false;
        }
        per_rev.push(mode);
    }

    // one remark of each kind per line, however many pieces the move was cut into
    let mut said: HashSet<(usize, u8)> = HashSet::new();
    let mut say = |out: &mut Vec<Diagnostic>, line: usize, kind: u8, severity: Severity, message: String| {
        if said.insert((line, kind)) {
            out.push(Diagnostic { line, start: 0, end: usize::MAX, severity, message });
        }
    };
    // where the tool is, the way the program writes it
    let place = |line: usize| -> String {
        match snapshots.get(line) {
            Some(s) => format!("X{:.3} Y{:.3}", s.pos[0], s.pos[1]),
            None => "this position".to_string(),
        }
    };
    let unit = |line: usize| -> (f64, &'static str) {
        match snapshots.get(line) {
            Some(s) if !s.metric => (1.0 / 25.4, "in"),
            _ => (1.0, "mm"),
        }
    };

    // ---- the stock, for checks that depend on what has been cut ------------------
    // rotary programs are cut from several sides, which this flat model cannot follow
    let rotary = segments.iter().any(|s| s.rot_to.iter().any(|r| *r != 0.0));
    let hole_tools = |k: ToolKind| matches!(k.like(), ToolKind::Tap | ToolKind::Reamer | ToolKind::BoringBar);
    let wanted = !rotary && segments.iter().any(|s| shape_of(s.tool).map_or(false, |t| hole_tools(t.kind) || t.kind.like() == ToolKind::ThreadMill));
    let mut stock = if wanted {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for s in segments.iter().filter(|s| s.kind != MoveKind::Rapid) {
            for p in [s.from, s.to] {
                for i in 0..3 {
                    lo[i] = lo[i].min(p[i]);
                    hi[i] = hi[i].max(p[i]);
                }
            }
        }
        // the top is above every cutting move, so "still at the top" means untouched
        (lo[0] <= hi[0]).then(|| Stock::new([lo[0] - 15.0, lo[1] - 15.0], [hi[0] + 15.0, hi[1] + 15.0], hi[2] + 1.0, lo[2] - 1.0, 360))
    } else {
        None
    };

    let mut last_thread: Option<(u32, f64, f64)> = None;
    for s in segments {
        let Some(tool) = shape_of(s.tool) else { continue };
        let snap = snapshots.get(s.line);
        let straight_down = s.kind != MoveKind::Rapid && (s.from[0] - s.to[0]).abs() < 1e-6 && (s.from[1] - s.to[1]).abs() < 1e-6 && s.to[2] < s.from[2] - 1e-6;
        let depth = s.from[2] - s.to[2];
        let (k, units) = unit(s.line);

        // ---- a thread mill works inside a hole that is already there ----------------
        // it circles off the hole's axis, so every feed move is looked at, not only plunges
        if let (ToolKind::ThreadMill, true, Some(st)) = (tool.kind.like(), s.kind != MoveKind::Rapid, stock.as_ref()) {
            let i = ((s.to[0] - st.origin[0]) / st.cell).floor();
            let j = ((s.to[1] - st.origin[1]) / st.cell).floor();
            if i >= 0.0 && j >= 0.0 && (i as usize) < st.nx && (j as usize) < st.ny && st.height(i as usize, j as usize) as f64 >= st.top - 1e-6 {
                // one remark for a hole, not one for every line of its helix
                let near = last_thread.map_or(false, |(t, x, y): (u32, f64, f64)| t == s.tool && (x - s.to[0]).hypot(y - s.to[1]) < tool.diameter * 2.0);
                if !near {
                    say(&mut out, s.line, 6, Severity::Warning, format!("Thread mill T{} goes into solid material at {}: drill the hole first", s.tool, place(s.line)));
                }
                last_thread = Some((s.tool, s.to[0], s.to[1]));
            }
        }
        if straight_down {
            // ---- is there a hole here for a tool that needs one? ---------------------
            if let (true, Some(st)) = (hole_tools(tool.kind.like()), stock.as_ref()) {
                let i = ((s.to[0] - st.origin[0]) / st.cell).floor();
                let j = ((s.to[1] - st.origin[1]) / st.cell).floor();
                if i >= 0.0 && j >= 0.0 && (i as usize) < st.nx && (j as usize) < st.ny {
                    let h = st.height(i as usize, j as usize) as f64;
                    let (name, needs) = match tool.kind.like() {
                        ToolKind::Tap => ("Tap", "drill the hole first"),
                        ToolKind::Reamer => ("Reamer", "drill the hole first"),
                        _ => ("Boring bar", "there is no hole here to bore"),
                    };
                    if h >= st.top - 1e-6 {
                        say(&mut out, s.line, 1, Severity::Warning, format!("{} T{} goes into solid material at {}: {}", name, s.tool, place(s.line), needs));
                    } else if tool.kind.like() != ToolKind::BoringBar && s.to[2] < h - (st.cell * 0.6).max(0.05) {
                        say(
                            &mut out,
                            s.line,
                            2,
                            Severity::Warning,
                            format!("{} T{} goes {:.2} {} deeper than the hole drilled at {}", name, s.tool, (h - s.to[2]) * k, units, place(s.line)),
                        );
                    }
                }
            }
            if let Some(snap) = snap {
                // ---- a tap must be driven by a tapping cycle ---------------------------
                let tapping_cycle = matches!(snap.motion, 840 | 740 | 330 | 331);
                if tool.kind.like() == ToolKind::Tap && !tapping_cycle {
                    say(
                        &mut out,
                        s.line,
                        3,
                        Severity::Warning,
                        format!("Tap T{} is fed with an ordinary move: use a tapping cycle (G84) so the feed and the spindle stay in step", s.tool),
                    );
                }
                // ---- and at the feed its thread needs -----------------------------------
                if let (ToolKind::Tap, true, Some(pitch)) = (tool.kind.like(), tapping_cycle, notes.get(&s.tool).and_then(|n| thread_pitch_mm(n))) {
                    let pitch = pitch * k;
                    let rev = per_rev.get(s.line).copied().unwrap_or(false);
                    let (want, given) = if rev { (pitch, snap.feed) } else { (pitch * snap.spindle, snap.feed) };
                    if want > 0.0 && given > 0.0 && (given - want).abs() / want > 0.02 {
                        let how = if rev { format!("{:.4} {} pitch", pitch, units) } else { format!("{:.4} {} pitch at S{:.0}", pitch, units, snap.spindle) };
                        say(&mut out, s.line, 4, Severity::Warning, format!("Tapping feed F{:.3} does not match the thread: {} needs F{:.3}", given, how, want));
                    }
                }
                // ---- long holes drilled in one push ---------------------------------------
                if tool.kind.like() == ToolKind::Drill && matches!(snap.motion, 810 | 820) && depth > tool.diameter * 4.0 {
                    say(
                        &mut out,
                        s.line,
                        5,
                        Severity::Info,
                        format!(
                            "Hole {:.1} {} deep with a {:.3} {} drill in one push: over four diameters, a peck cycle (G83) clears chips better",
                            depth * k,
                            units,
                            tool.diameter * k,
                            units
                        ),
                    );
                }
            }
        }
        // what this move cuts is there for the moves that follow
        if let (Some(st), true) = (stock.as_mut(), s.kind != MoveKind::Rapid) {
            st.cut(s.from, s.to, tool, false);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::interp::Options;

    fn msgs(src: &str) -> Vec<String> {
        let lines = crate::gcode::parse::parse_program(src);
        let o = crate::gcode::interp::run(&lines, &Options { dialect: Dialect::Fanuc, rapid_rate: 5000.0 });
        check(&lines, src, &o.segments, &o.snapshots, Dialect::Fanuc).into_iter().map(|d| d.message).collect()
    }

    const HEAD: &str = "(T1 | 5. DRILL | H1)\n(T2 | M6X1.0 TAP | H2 | TOOL DIA. - 6.)\n(T3 | 6. REAMER | H3)\nG21 G90\n";

    #[test]
    fn pitches() {
        assert_eq!(thread_pitch_mm("M6X1.0 TAP"), Some(1.0));
        assert_eq!(thread_pitch_mm("m8 x 1.25 spiral tap"), Some(1.25));
        assert!((thread_pitch_mm("1/4-20 TAPRH").unwrap() - 1.27).abs() < 1e-9);
        assert!((thread_pitch_mm("#10-32 TAP").unwrap() - 0.79375).abs() < 1e-9);
        assert_eq!(thread_pitch_mm("6MM END MILL"), None);
        assert_eq!(thread_pitch_mm("T1 M6"), None);
    }

    #[test]
    fn a_tap_needs_a_hole() {
        // drilled 12 deep, tapped 10 deep, at the right feed: nothing to say
        let good = format!("{HEAD}T1 M6\nS2000 M3\nG0 X10. Y10. Z5.\nG81 Z-12. R2. F150.\nG80\nT2 M6\nS500 M3\nG0 X10. Y10. Z5.\nG84 Z-10. R2. F500.\nG80\nM30");
        assert!(msgs(&good).is_empty(), "{:?}", msgs(&good));
        // tapped where nothing was drilled
        let solid = good.replace("G0 X10. Y10. Z5.\nG84", "G0 X30. Y10. Z5.\nG84");
        let m = msgs(&solid);
        assert!(m.iter().any(|s| s.contains("Tap T2 goes into solid material at X30.000 Y10.000")), "{m:?}");
        // tapped deeper than the drill went
        let deep = good.replace("G84 Z-10.", "G84 Z-15.");
        let m = msgs(&deep);
        assert!(m.iter().any(|s| s.contains("deeper than the hole drilled")), "{m:?}");
        // a reamer needs one too
        let ream = format!("{HEAD}T3 M6\nS300 M3\nG0 X5. Y5. Z5.\nG85 Z-8. R2. F60.\nG80\nM30");
        assert!(msgs(&ream).iter().any(|s| s.contains("Reamer T3 goes into solid material")));
    }

    #[test]
    fn a_tap_is_driven_properly() {
        let base = format!("{HEAD}T1 M6\nS2000 M3\nG0 X10. Y10. Z5.\nG81 Z-12. R2. F150.\nG80\nT2 M6\nS500 M3\nG0 X10. Y10. Z5.\n");
        // pushed in with G1
        let m = msgs(&format!("{base}G1 Z-10. F500.\nM30"));
        assert!(m.iter().any(|s| s.contains("use a tapping cycle")), "{m:?}");
        // the wrong feed for a 1 mm pitch at 500 rpm
        let m = msgs(&format!("{base}G84 Z-10. R2. F400.\nG80\nM30"));
        assert!(m.iter().any(|s| s.contains("does not match the thread") && s.contains("F500.000")), "{m:?}");
        // feed per revolution is the pitch itself
        assert!(msgs(&format!("{base}G95\nG84 Z-10. R2. F1.\nG80\nM30")).is_empty());
    }

    #[test]
    fn a_thread_mill_needs_a_hole() {
        let head = "(T1 | 8.5 DRILL | H1)\n(T4 | M10X1.5 THREAD MILL | H4 | TOOL DIA. - 8.)\nG21 G90\n";
        let drill = "T1 M6\nS2000 M3\nG0 X20. Y20. Z5.\nG83 Z-15. R2. Q3. F150.\nG80\n";
        let thread = "T4 M6\nS3000 M3\nG0 X20. Y20. Z5.\nG0 Z-10.\nG1 X21. F200.\nG3 I-1. Z-8.5\nG3 I-1. Z-7.\nG1 X20.\nG0 Z5.\nM30";
        let good = format!("{head}{drill}{thread}");
        assert!(msgs(&good).is_empty(), "{:?}", msgs(&good));
        // no hole: said once, not once for every turn of the helix
        let m = msgs(&format!("{head}{thread}"));
        assert_eq!(m.iter().filter(|s| s.contains("Thread mill T4 goes into solid material")).count(), 1, "{m:?}");
    }

    #[test]
    fn deep_holes_and_unknown_tools() {
        let m = msgs(&format!("{HEAD}T1 M6\nS2000 M3\nG0 X10. Y10. Z5.\nG81 Z-30. R2. F150.\nG80\nM30"));
        assert!(m.iter().any(|s| s.contains("a peck cycle")), "{m:?}");
        // pecked: fine
        assert!(msgs(&format!("{HEAD}T1 M6\nS2000 M3\nG0 X10. Y10. Z5.\nG83 Z-30. R2. Q5. F150.\nG80\nM30")).is_empty());
        // nothing is said about tools the program does not describe
        assert!(msgs("G21 G90\nT9 M6\nS500 M3\nG0 X1. Y1. Z5.\nG1 Z-10. F100.\nM30").is_empty());
    }
}
