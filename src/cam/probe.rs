//! Probing with a touch probe in the spindle: finding a surface, an edge, the
//! middle of a bore, boss, pocket or web, or a corner, and setting the work
//! offset from it. Written as Renishaw Inspection Plus macro calls for a
//! Fanuc or Haas control, and as plain probing moves (G38.2 / G31) for the
//! others, which can do the single-surface ones.

use super::output::Control;
use super::{num, Job, Op};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ProbeKind {
    /// The top of the part (or any level face), for Z.
    #[default]
    SurfaceZ,
    /// A wall square to X, or to Y.
    EdgeX,
    EdgeY,
    /// The middle of a round hole, or of a round boss.
    Bore,
    Boss,
    /// The middle of a slot or pocket along X or Y, or of a web or the whole part.
    PocketX,
    PocketY,
    WebX,
    WebY,
    /// An outside corner, for X and Y together.
    Corner,
}

impl ProbeKind {
    pub const ALL: [ProbeKind; 10] = [ProbeKind::SurfaceZ, ProbeKind::EdgeX, ProbeKind::EdgeY, ProbeKind::Bore, ProbeKind::Boss, ProbeKind::PocketX, ProbeKind::PocketY, ProbeKind::WebX, ProbeKind::WebY, ProbeKind::Corner];

    pub fn name(self) -> &'static str {
        match self {
            ProbeKind::SurfaceZ => "Surface (Z)",
            ProbeKind::EdgeX => "Edge in X",
            ProbeKind::EdgeY => "Edge in Y",
            ProbeKind::Bore => "Bore centre",
            ProbeKind::Boss => "Boss centre",
            ProbeKind::PocketX => "Pocket across X",
            ProbeKind::PocketY => "Pocket across Y",
            ProbeKind::WebX => "Web across X",
            ProbeKind::WebY => "Web across Y",
            ProbeKind::Corner => "Outside corner",
        }
    }

    /// One touch on one face: any control with a probing move can do it.
    pub fn single(self) -> bool {
        matches!(self, ProbeKind::SurfaceZ | ProbeKind::EdgeX | ProbeKind::EdgeY)
    }

    /// Measured with the stylus down beside or inside the feature, at the toolpath's depth.
    pub fn goes_down_first(self) -> bool {
        !matches!(self, ProbeKind::SurfaceZ | ProbeKind::Boss | ProbeKind::WebX | ProbeKind::WebY)
    }

    /// Whether it has a size: a diameter, or a width.
    pub fn sized(self) -> bool {
        !matches!(self, ProbeKind::SurfaceZ | ProbeKind::EdgeX | ProbeKind::EdgeY | ProbeKind::Corner)
    }
}

/// The lines that do one probing toolpath, the probe already over its first
/// point at the clearance height `clear`, and every place its tip is sent
/// (for checking the travel). `Err` says why it cannot be done.
/// A probing toolpath's lines, where its tip goes, and anything to tell the user.
pub type Probed = (Vec<String>, Vec<[f64; 3]>, Vec<String>);

impl ProbeKind {
    /// Whether a tolerance can be put on what it measures: everything but a corner.
    pub fn toleranced(self) -> bool {
        self != ProbeKind::Corner
    }
}

/// What a probing toolpath is asked to check and do with its result, in words: for the setup sheet.
pub fn checks(op: &Op) -> Vec<String> {
    let mut out = Vec::new();
    let mm = |v: f64| format!("{:.3}", v);
    if op.probe.toleranced() && op.probe_tol > 0.0 {
        out.push(format!("{} within ±{} mm", if op.probe.sized() { "size" } else { "position" }, mm(op.probe_tol)));
    }
    if op.probe.sized() && op.probe_pos > 0.0 {
        out.push(format!("middle within {} mm of where it should be", mm(op.probe_pos)));
    }
    if op.probe.toleranced() && op.probe_tool > 0 {
        out.push(format!("corrects T{}'s offset by {:.0}% of the error", op.probe_tool, op.probe_feedback.clamp(1.0, 100.0)));
    }
    if op.probe_print {
        out.push("result printed".into());
    }
    out
}

pub fn lines(op: &Op, job: &Job, clear: f64) -> Result<Probed, String> {
    let control = job.post.control;
    let kind = op.probe;
    if !kind.single() && control != Control::Fanuc {
        return Err(format!("{} needs the control to work a middle out from several touches: it is written only for a Fanuc or Haas with Renishaw probing macros. Choose that post, or find it with single edges", kind.name()));
    }
    let top = job.top;
    let r = (op.diameter / 2.0).max(0.01);
    let off = op.probe_off.max(r + 1.0);
    let [x, y] = op.probe_at;
    // the height the stylus measures at, for everything but the top itself
    let low = top - op.depth.max(0.5);
    // just above the top, where the probe goes down to under protection before it measures
    let above = top + job.retract.max(1.0);
    let (sx, sy) = (if op.probe_plus[0] { 1.0 } else { -1.0 }, if op.probe_plus[1] { 1.0 } else { -1.0 });
    // where the probe stands before it measures
    let start = match kind {
        ProbeKind::EdgeX => [x - sx * off, y],
        ProbeKind::EdgeY => [x, y - sy * off],
        ProbeKind::Corner => [x - sx * off, y - sy * off],
        _ => [x, y],
    };
    let down = if kind.goes_down_first() { low } else { above };
    let mut said: Vec<String> = Vec::new();
    if control != Control::Fanuc && (op.probe_tol > 0.0 || op.probe_pos > 0.0 || op.probe_tool > 0 || op.probe_print) {
        said.push("a tolerance, a tool offset correction and a printed result are written for a Fanuc or Haas with Renishaw probing macros only: this post only measures".to_string());
    }
    if op.probe_set && kind.toleranced() && op.probe_tol > 0.0 {
        said.push("it sets the work offset and holds the same measurement to a tolerance: a work offset set from a face makes that face right by definition. Untick one of them".to_string());
    }
    let mut out = Vec::new();
    let mut went = vec![[start[0], start[1], clear], [start[0], start[1], down]];
    let wcs = job.wcs.clamp(54, 59) - 53;
    let (move_feed, touch_feed) = (op.feed.max(1.0), op.plunge.max(1.0));
    if kind.sized() && op.probe_size <= 2.0 * r + 0.1 && matches!(kind, ProbeKind::Bore | ProbeKind::PocketX | ProbeKind::PocketY) {
        return Err(format!("the {} mm stylus does not go into a {} mm opening", num(op.diameter).trim_end_matches('.'), num(op.probe_size).trim_end_matches('.')));
    }
    if kind.sized() && op.probe_size <= 0.0 {
        return Err("give the size of what is to be measured".into());
    }
    if control == Control::Fanuc {
        // ---- Renishaw Inspection Plus -----------------------------------------------------
        let mut set = if op.probe_set { format!(" S{}", wcs) } else { String::new() };
        // what the macro is to hold the result to, and do with it
        if kind.toleranced() && op.probe_tol > 0.0 {
            set.push_str(&format!(" H{}", num(op.probe_tol)));
        }
        if kind.sized() && op.probe_pos > 0.0 {
            set.push_str(&format!(" M{}", num(op.probe_pos)));
        }
        if kind.toleranced() && op.probe_tool > 0 {
            set.push_str(&format!(" T{}", op.probe_tool));
            let share = op.probe_feedback.clamp(1.0, 100.0) / 100.0;
            if share < 1.0 - 1e-9 {
                set.push_str(&format!(" F{}", num(share)));
            }
            if op.probe_tool == op.tool {
                said.push("the tool offset to correct is the probe's own: give the number of the tool that cut what is measured".to_string());
            }
        }
        if op.probe_print {
            set.push_str(" W1.");
        }
        out.push(format!("G65 P9810 Z{} F{}", num(down), num(move_feed)));
        out.push(match kind {
            ProbeKind::SurfaceZ => format!("G65 P9811 Z{}{}", num(top), set),
            ProbeKind::EdgeX => format!("G65 P9811 X{}{}", num(x), set),
            ProbeKind::EdgeY => format!("G65 P9811 Y{}{}", num(y), set),
            ProbeKind::Bore => format!("G65 P9814 D{}{}", num(op.probe_size), set),
            ProbeKind::Boss => format!("G65 P9814 D{} Z{}{}", num(op.probe_size), num(low), set),
            ProbeKind::PocketX => format!("G65 P9812 X{}{}", num(op.probe_size), set),
            ProbeKind::PocketY => format!("G65 P9812 Y{}{}", num(op.probe_size), set),
            ProbeKind::WebX => format!("G65 P9812 X{} Z{}{}", num(op.probe_size), num(low), set),
            ProbeKind::WebY => format!("G65 P9812 Y{} Z{}{}", num(op.probe_size), num(low), set),
            ProbeKind::Corner => format!("G65 P9816 X{} Y{}{}", num(x), num(y), set),
        });
        out.push(format!("G65 P9810 Z{}", num(clear)));
    } else {
        // ---- a plain probing move, and the offset set from where it stopped ---------------
        let probe = if control == Control::Mach { "G31" } else { "G38.2" };
        out.push(format!("G1 Z{} F{}", num(down), num(move_feed)));
        // (axis letter, where the move ends if nothing is touched, what the axis reads at the touch)
        let (axis, to, reads) = match kind {
            ProbeKind::SurfaceZ => ('Z', top - off, top),
            ProbeKind::EdgeX => ('X', x + sx * off, x - sx * r),
            _ => ('Y', y + sy * off, y - sy * r),
        };
        out.push(format!("{} {}{} F{}", probe, axis, num(to), num(touch_feed)));
        if op.probe_set {
            if control == Control::Mach {
                return Err("Mach has no line that sets a work offset from a touch (G10 L20): untick Set the work offset, and set it from the touch by hand or with a macro".into());
            }
            out.push(format!("G10 L20 P{} {}{}", wcs, axis, num(reads)));
        }
        // back off the face before lifting
        match kind {
            ProbeKind::SurfaceZ => {}
            ProbeKind::EdgeX => out.push(format!("G1 X{} F{}", num(start[0]), num(move_feed))),
            _ => out.push(format!("G1 Y{} F{}", num(start[1]), num(move_feed))),
        }
        out.push(format!("G0 Z{}", num(clear)));
    }
    // how far its tip may go: across the feature and back
    let span = if kind.sized() { op.probe_size / 2.0 + off } else { off };
    went.push([start[0] - span, start[1] - span, down.min(low)]);
    went.push([start[0] + span, start[1] + span, down.min(low)]);
    Ok((out, went, said))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{post, Chain, Geometry, OpKind};

    /// A 100 x 60 plate with its corner at X0 Y0 and its top at Z0, and one probing toolpath.
    fn job(kind: ProbeKind) -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true });
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.ops = vec![Op { probe: kind, ..Op::new(OpKind::Probe) }];
        j
    }

    fn checked(text: &str, dialect: crate::gcode::reference::Dialect) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}\n{}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>(), text);
        a
    }

    #[test]
    fn a_fanuc_gets_renishaw_macro_calls_and_no_spindle() {
        use crate::gcode::reference::Dialect;
        let mut j = job(ProbeKind::SurfaceZ);
        j.ops[0].probe_at = [50.0, 30.0];
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        // the probe is called, placed and brought down under protection; the top is found and G54 set from it
        assert!(t.contains("T1 M6\nG0 G90 G54 X50. Y30.\nG43 H1 Z10.\nG65 P9810 Z2. F3000.\nG65 P9811 Z0. S1\nG65 P9810 Z10.\n"), "{t}");
        // never the spindle or the coolant
        assert!(!t.contains(" M3\n") && !t.contains("M8"), "{t}");
        checked(t, Dialect::Fanuc);
        // a bore: down inside it, then four touches for its middle; measuring only leaves the S word off
        j.ops[0].probe = ProbeKind::Bore;
        j.ops[0].probe_size = 25.0;
        j.ops[0].probe_set = false;
        j.wcs = 55;
        let t = post(&j).text;
        assert!(t.contains("G0 G90 G55 X50. Y30.") && t.contains("G65 P9810 Z-5. F3000.\nG65 P9814 D25.\nG65 P9810 Z10."), "{t}");
        // a boss is measured from above it, going down outside
        j.ops[0].probe = ProbeKind::Boss;
        j.ops[0].probe_set = true;
        let t = post(&j).text;
        assert!(t.contains("G65 P9810 Z2. F3000.\nG65 P9814 D25. Z-5. S2\n"), "{t}");
        // a web across X, a pocket across Y
        j.ops[0].probe = ProbeKind::WebX;
        j.ops[0].probe_size = 100.0;
        assert!(post(&j).text.contains("G65 P9812 X100. Z-5. S2"));
        j.ops[0].probe = ProbeKind::PocketY;
        j.ops[0].probe_size = 30.0;
        assert!(post(&j).text.contains("G65 P9810 Z-5. F3000.\nG65 P9812 Y30. S2"));
        // an edge with the part towards X+: the probe stands 10 mm off it on the minus side
        j.ops[0].probe = ProbeKind::EdgeX;
        j.ops[0].probe_at = [0.0, 30.0];
        let t = post(&j).text;
        assert!(t.contains("X-10. Y30.") && t.contains("G65 P9810 Z-5. F3000.\nG65 P9811 X0. S2"), "{t}");
        // the far edge, with the part towards X-: from the plus side
        j.ops[0].probe_at = [100.0, 30.0];
        j.ops[0].probe_plus = [false, true];
        assert!(post(&j).text.contains("X110. Y30.") && post(&j).text.contains("G65 P9811 X100. S2"));
        // an outside corner: from off it both ways
        j.ops[0].probe = ProbeKind::Corner;
        j.ops[0].probe_at = [0.0, 0.0];
        j.ops[0].probe_plus = [true, true];
        let t = post(&j).text;
        assert!(t.contains("X-10. Y-10.") && t.contains("G65 P9816 X0. Y0. S2"), "{t}");
        checked(&t, Dialect::Fanuc);
        // a stylus too big for the hole is refused
        j.ops[0].probe = ProbeKind::Bore;
        j.ops[0].probe_size = 5.0;
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("does not go into")) && !p.text.contains("G65"), "{:?}", p.notes);
    }

    #[test]
    fn other_controls_get_a_probing_move_with_the_stylus_allowed_for() {
        use crate::cam::output::Control;
        use crate::gcode::reference::Dialect;
        let mut j = job(ProbeKind::SurfaceZ);
        j.post.control = Control::LinuxCnc;
        j.ops[0].probe_at = [50.0, 30.0];
        let t = post(&j).text;
        // down to just above, the probing move to 10 below, Z set to the top's height where it touched, and up
        assert!(t.contains("G1 Z2. F3000.\nG38.2 Z-10. F100.\nG10 L20 P1 Z0.\nG0 Z10.\n"), "{t}");
        assert!(!t.contains("G65") && !t.contains(" M3\n"), "{t}");
        checked(&t, Dialect::LinuxCnc);
        // an edge at X0 with the part towards X+: a 6 mm ball stops with its middle 3 mm short of the edge
        j.ops[0].probe = ProbeKind::EdgeX;
        j.ops[0].probe_at = [0.0, 30.0];
        let t = post(&j).text;
        assert!(t.contains("X-10. Y30.") && t.contains("G1 Z-5. F3000.\nG38.2 X10. F100.\nG10 L20 P1 X-3.\nG1 X-10. F3000.\nG0 Z10.\n"), "{t}");
        // from the other side it stops 3 mm past
        j.ops[0].probe = ProbeKind::EdgeY;
        j.ops[0].probe_at = [50.0, 60.0];
        j.ops[0].probe_plus = [true, false];
        let t = post(&j).text;
        assert!(t.contains("X50. Y70.") && t.contains("G38.2 Y50. F100.\nG10 L20 P1 Y63.\nG1 Y70. F3000."), "{t}");
        checked(&t, Dialect::LinuxCnc);
        // measuring only: no offset is written
        j.ops[0].probe_set = false;
        assert!(!post(&j).text.contains("G10"));
        // Grbl the same; Mach probes with G31 and cannot set the offset itself
        j.post.control = Control::Grbl;
        assert!(post(&j).text.contains("G38.2 Y50. F100."));
        j.post.control = Control::Mach;
        assert!(post(&j).text.contains("G31 Y50. F100."));
        j.ops[0].probe_set = true;
        assert!(post(&j).notes.iter().any(|n| n.contains("Mach has no line that sets a work offset")));
        // what takes several touches is for the macros
        j.post.control = Control::LinuxCnc;
        j.ops[0].probe = ProbeKind::Bore;
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("Bore centre needs the control")) && !p.text.contains("G38"), "{:?}", p.notes);
    }

    #[test]
    fn a_measurement_can_be_held_to_a_tolerance_and_correct_a_tool() {
        use crate::cam::output::Control;
        let mut j = job(ProbeKind::Bore);
        j.ops[0].probe_at = [50.0, 30.0];
        j.ops[0].probe_size = 25.0;
        j.ops[0].probe_set = false;
        j.ops[0].tool = 9;
        // nothing asked: nothing added
        assert!(post(&j).text.contains("G65 P9814 D25.\n"));
        assert!(checks(&j.ops[0]).is_empty());
        // the size to 0.02 either way, the middle to within 0.05, tool 3 corrected by half the error, and printed
        j.ops[0].probe_tol = 0.02;
        j.ops[0].probe_pos = 0.05;
        j.ops[0].probe_tool = 3;
        j.ops[0].probe_feedback = 50.0;
        j.ops[0].probe_print = true;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert!(p.text.contains("G65 P9814 D25. H0.02 M0.05 T3 F0.5 W1.\n"), "{}", p.text);
        assert_eq!(checks(&j.ops[0]), vec!["size within ±0.020 mm", "middle within 0.050 mm of where it should be", "corrects T3's offset by 50% of the error", "result printed"]);
        // all of the error: no F word. A face has no middle to hold
        j.ops[0].probe_feedback = 100.0;
        j.ops[0].probe = ProbeKind::SurfaceZ;
        assert!(post(&j).text.contains("G65 P9811 Z0. H0.02 T3 W1.\n"), "{}", post(&j).text);
        assert_eq!(checks(&j.ops[0])[0], "position within ±0.020 mm");
        // a corner takes no tolerance
        j.ops[0].probe = ProbeKind::Corner;
        assert!(post(&j).text.contains("G65 P9816 X50. Y30. W1.\n"), "{}", post(&j).text);
        // setting the offset from a face and holding that face to a tolerance makes no sense together
        j.ops[0].probe = ProbeKind::EdgeX;
        j.ops[0].probe_set = true;
        assert!(post(&j).notes.iter().any(|n| n.contains("makes that face right by definition")));
        // the probe's own number is not the tool to correct
        j.ops[0].probe_set = false;
        j.ops[0].probe_tool = 9;
        assert!(post(&j).notes.iter().any(|n| n.contains("the probe's own")));
        // a control without the macros only measures, and says so
        j.ops[0].probe_tool = 3;
        j.post.control = Control::LinuxCnc;
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("this post only measures")) && p.text.contains("G38.2") && !p.text.contains("H0.02"), "{:?}", p.notes);
        // the setup sheet lists what is measured and what it is held to
        j.post.control = Control::Fanuc;
        j.ops[0].probe = ProbeKind::Bore;
        j.ops.push(Op { chains: vec![0], tool: 3, ..Op::new(OpKind::Contour) });
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("<h3>Probing</h3>") && sheet.contains("Bore centre") && sheet.contains("25 mm at X50 Y30") && sheet.contains("size within ±0.020 mm; middle within 0.050 mm"), "{}", &sheet[sheet.find("<h3>Probing").unwrap_or(0)..][..900.min(sheet.len())]);
        // and a job with no probing has no such list
        j.ops.remove(0);
        assert!(!crate::cam::output::setup_sheet(&j).contains("<h3>Probing</h3>"));
    }

    #[test]
    fn the_tool_setter_measures_the_jobs_tools() {
        use crate::stock::ToolKind;
        let mut j = job(ProbeKind::SurfaceZ);
        // (the program as it is without the remarks that say what it was made from: this is about its own lines)
        j.post.info = false;
        j.ops[0].tool = 9;
        j.ops[0].probe_at = [50.0, 30.0];
        j.ops.insert(0, Op::new(OpKind::ToolSet));
        j.ops.push(Op { chains: vec![0], tool: 1, ..Op::new(OpKind::Contour) });
        j.geometry.holes.push(crate::cam::Hole { at: [20.0, 20.0], diameter: 5.0, chain: None });
        j.ops.push(Op { tool: 2, ..Op::new(OpKind::Drill) });
        assert_eq!(j.ops[3].tool_kind, ToolKind::Drill);
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        // each cutting tool called and measured for length, once, in the order used; the probe is not a tool to set
        assert!(t.contains("( SET TOOLS )\n( SET T1 6 MM END MILL )\nT1 M6\nG65 P9851 T1\n( SET T2 5 MM DRILL )\nT2 M6\nG65 P9851 T2\nG91 G28 Z0.\nG90\n( PROBE )\nT9 M6\n"), "{t}");
        assert_eq!(t.matches("G65 P9851").count(), 2);
        // it is no tool itself
        assert!(!t.contains("( T0 |"), "{t}");
        checked(t, crate::gcode::reference::Dialect::Fanuc);
        // the toolpaths after it call their own tool and length offset afresh
        let after = &t[t.find("( CONTOUR )").unwrap()..];
        assert!(after.contains("T1 M6\nG0 G90 G54") && after.contains("G43 H1"), "{after}");
        // with diameters: the end mill's is measured, the drill's is not
        j.ops[0].set_dia = true;
        let t = post(&j).text;
        assert!(t.contains("T1 M6\nG65 P9851 T1\nG65 P9852 T1 D6\n( SET T2 5 MM DRILL )\nT2 M6\nG65 P9851 T2\nG91 G28 Z0."), "{t}");
        // one tool, after it has cut, checked for breakage: the spindle is stopped and the tool taken up first
        j.ops.remove(0);
        j.ops.insert(2, Op { tool: 1, probe_tol: 0.5, name: "Check mill".into(), ..Op::new(OpKind::ToolSet) });
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        let at = t.find("( CHECK MILL )").unwrap();
        assert!(t[at..].starts_with("( CHECK MILL )\nM5\nM9\nG91 G28 Z0.\nG90\n( CHECK T1 6 MM END MILL )\nT1 M6\nG65 P9853 T1 H0.5\nG91 G28 Z0.\nG90\n( DRILL )\nT2 M6\n"), "{}", &t[at..]);
        // the machine's own lines
        j.setter.broken = "G65 P9900 A{t} K{h}".into();
        assert!(post(&j).text.contains("G65 P9900 A1 K0.5\n"));
        // a tool nothing uses, an empty line, and a line with no tool number in it
        j.ops[2].tool = 7;
        assert!(post(&j).notes.iter().any(|n| n.contains("no toolpath uses T7")));
        j.ops[2].tool = 0;
        j.setter.broken = " ".into();
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("is empty")) && !p.text.contains("CHECK"), "{:?}", p.notes);
        j.setter.broken = "G65 P9853 H{h}".into();
        assert!(post(&j).notes.iter().any(|n| n.contains("has no {t} in it")));
        // the setup sheet says what happens there and lists no tool for it
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("checked for breakage on the tool setter here: every tool") && !sheet.contains("<td>T0</td>"), "{sheet}");
    }

    #[test]
    fn a_probe_and_a_cutter_take_turns_in_the_spindle() {
        let mut j = job(ProbeKind::SurfaceZ);
        j.ops[0].probe_at = [50.0, 30.0];
        j.ops[0].tool = 9;
        j.ops.push(Op { chains: vec![0], tool: 1, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { probe: ProbeKind::SurfaceZ, probe_at: [50.0, 30.0], probe_set: false, tool: 9, name: "Check".into(), ..Op::new(OpKind::Probe) });
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        // probe, then the cutter with its spindle, then the spindle stopped and the probe back
        let (a, b, c) = (t.find("T9 M6").unwrap(), t.find("T1 M6").unwrap(), t.rfind("T9 M6").unwrap());
        assert!(a < b && b < c, "{t}");
        assert!(t[b..c].contains(" M3\n") && t[b..c].trim_end().ends_with("G90"), "{t}");
        assert!(!t[c..].contains(" M3\n") && t[c..].contains("G65 P9811 Z0.\n"), "{t}");
        assert_eq!(p.summary.iter().filter(|s| s.is_some()).count(), 3);
        // the travel check knows where the probe goes
        let mut m = job(ProbeKind::EdgeX);
        m.ops[0].probe_at = [0.0, 30.0];
        m.machine = crate::cam::Machine { on: true, travel: [300.0, 200.0, 200.0], stock_at: [5.0, 50.0], raise: 30.0, ..Default::default() };
        assert!(post(&m).notes.iter().any(|n| n.contains("past the low end of the X travel")), "{:?}", post(&m).notes);
    }
}
