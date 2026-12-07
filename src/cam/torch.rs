//! Sheet cutting with a torch or a jet: plasma, laser and waterjet. Outlines
//! are cut right through from a pierce point in the scrap, with a lead-in,
//! the width of the cut allowed for, holes cut before the parts they are in,
//! and a small joint left where a part should stay in the sheet.

use super::wire::{far, inside, length, to_edge};
use super::{fit_arcs, num, Chain, Field, Job, Move, Op, OpKind, Posted, Side};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TorchKind {
    #[default]
    Plasma,
    Laser,
    Waterjet,
}

impl TorchKind {
    pub const ALL: [TorchKind; 3] = [TorchKind::Plasma, TorchKind::Laser, TorchKind::Waterjet];
    pub fn name(self) -> &'static str {
        match self {
            TorchKind::Plasma => "Plasma",
            TorchKind::Laser => "Laser",
            TorchKind::Waterjet => "Waterjet",
        }
    }
}

/// The cutting machine and how it is told to do things.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TorchJob {
    pub kind: TorchKind,
    /// The width of the cut.
    pub kerf: f64,
    /// Allow for the kerf in the control (G41 / G42 and offset D1) instead of in the program.
    pub comp_control: bool,
    /// The codes that start the cut and stop it.
    pub on: String,
    pub off: String,
    /// How long to wait after starting for the cut to break through, seconds.
    pub pierce: f64,
    /// Move Z: pierce at one height above the sheet, cut at another. Off for a machine that sets its own height.
    pub use_z: bool,
    pub pierce_height: f64,
    pub cut_height: f64,
    /// Cutting feed, mm/min.
    pub feed: f64,
    /// How far from the outline a cut is begun, where the toolpath does not say.
    pub lead: f64,
    /// How far past its start a closed cut carries on, to part the piece cleanly.
    pub overcut: f64,
}

impl TorchJob {
    pub fn new(kind: TorchKind) -> Self {
        match kind {
            TorchKind::Plasma => Self { kind, kerf: 1.5, comp_control: false, on: "M3".into(), off: "M5".into(), pierce: 0.5, use_z: true, pierce_height: 3.8, cut_height: 1.5, feed: 2500.0, lead: 5.0, overcut: 1.0 },
            TorchKind::Laser => Self { kind, kerf: 0.2, comp_control: false, on: "M3 S1000".into(), off: "M5".into(), pierce: 0.0, use_z: false, pierce_height: 1.0, cut_height: 1.0, feed: 1200.0, lead: 2.0, overcut: 0.2 },
            TorchKind::Waterjet => Self { kind, kerf: 0.8, comp_control: false, on: "M3".into(), off: "M5".into(), pierce: 1.0, use_z: false, pierce_height: 2.0, cut_height: 2.0, feed: 300.0, lead: 4.0, overcut: 0.5 },
        }
    }
}

impl Default for TorchJob {
    fn default() -> Self {
        Self::new(TorchKind::Plasma)
    }
}

/// One outline as it is cut.
#[derive(Debug, Clone, PartialEq)]
pub struct Cut {
    /// Where the cut is started, in the scrap.
    pub pierce: [f64; 2],
    /// The way the middle of the cut goes (or the outline itself, when the control allows for the kerf).
    pub path: Vec<[f64; 2]>,
    /// The scrap is on the left going along `path`.
    pub scrap_left: bool,
    pub on_line: bool,
    pub closed: bool,
    pub warning: Option<String>,
}

/// Work out how one outline is cut: the path, where it is pierced, and the joint left.
pub fn plan_chain(op: &Op, t: &TorchJob, c: &Chain) -> Option<Cut> {
    let mut pts = c.pts.clone();
    pts.dedup_by(|a, b| far(*a, *b) < 1e-9);
    if c.closed && pts.len() > 2 && far(pts[0], pts[pts.len() - 1]) < 1e-9 {
        pts.pop();
    }
    let lead = if op.lead > 0.0 { op.lead } else { t.lead.max(0.0) };
    if !c.closed || op.side == Side::On {
        if pts.len() < 2 {
            return None;
        }
        // on the line: begun at its start, with no lead and no allowance
        let mut path = pts.clone();
        if c.closed {
            path.push(path[0]);
        }
        return Some(Cut { pierce: path[0], path, scrap_left: false, on_line: true, closed: c.closed, warning: None });
    }
    if pts.len() < 3 {
        return None;
    }
    let within = op.side == Side::Inside;
    let mut warning = None;
    // the middle of the cut is half its width into the scrap: outside a part, inside a hole
    if !t.comp_control && t.kerf > 1e-6 {
        let by = t.kerf / 2.0;
        let ring = Field::new(&[&Chain { pts: pts.clone(), closed: true }], by + 1.0, 1200).and_then(|f| f.contours(if within { -by } else { by }).into_iter().max_by(|a, b| a.area().abs().total_cmp(&b.area().abs())));
        match ring {
            Some(r) if r.pts.len() >= 3 => pts = super::simplify(&r.pts, true, 0.003),
            _ => {
                return Some(Cut { pierce: pts[0], path: Vec::new(), scrap_left: false, on_line: false, closed: true, warning: Some(format!("the opening is too small for a cut {} mm wide", num(t.kerf).trim_end_matches('.'))) });
            }
        }
    }
    // round a part clockwise, round the inside of a hole anticlockwise: the scrap is then always
    // on the left, which is the side a plasma torch leaves its bevel on
    if (Chain { pts: pts.clone(), closed: true }.area() > 0.0) != within {
        pts.reverse();
    }
    let ccw = within;
    let n = pts.len();
    // Where the cut is begun: in the middle of the longest straight side, away from the corners; or, where the
    // toolpath asks for it, at the place on the cut nearest to where the outline itself begins.
    // (the side it is on, and how far along that side: 0 at its first corner)
    let (side, along) = if op.start_first {
        let want = c.pts.first().copied().unwrap_or(pts[0]);
        let mut best = (0usize, 0.0f64, f64::MAX);
        for k in 0..n {
            let (a, b) = (pts[k], pts[(k + 1) % n]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let t = (((want[0] - a[0]) * d[0] + (want[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
            let gap = far(want, [a[0] + d[0] * t, a[1] + d[1] * t]);
            if gap < best.2 - 1e-9 {
                best = (k, t, gap);
            }
        }
        // (at the far corner of a side is at the first corner of the next)
        if best.1 * far(pts[best.0], pts[(best.0 + 1) % n]) > far(pts[best.0], pts[(best.0 + 1) % n]) - 1e-6 { ((best.0 + 1) % n, 0.0) } else { (best.0, best.1) }
    } else {
        let longest = (0..n).fold(0, |best, k| if far(pts[k], pts[(k + 1) % n]) > far(pts[best], pts[(best + 1) % n]) + 1e-9 { k } else { best });
        (longest, if far(pts[longest], pts[(longest + 1) % n]) >= 2.0 { 0.5 } else { 0.0 })
    };
    let (a, b) = (pts[side], pts[(side + 1) % n]);
    let midway = along * far(a, b) > 1e-6;
    let start = if midway { [a[0] + (b[0] - a[0]) * along, a[1] + (b[1] - a[1]) * along] } else { a };
    let mut round = vec![start];
    round.extend((1..=n).map(|k| pts[(side + k) % n]));
    if midway {
        round.push(start);
    }
    let unit = |d: [f64; 2]| {
        let l = d[0].hypot(d[1]).max(1e-9);
        [d[0] / l, d[1] / l]
    };
    let d = unit([b[0] - a[0], b[1] - a[1]]);
    let mut left = [-d[1], d[0]];
    if op.start_first {
        // (which way the scrap is, where the outline begins: square to the cut as it runs a little before that
        // place and a little after it. On a side that is square to the side; at a corner, or on the small
        // round an offset puts on one, it is straight out of the corner, between the sides that meet there)
        let whole = length(&round);
        let reach = (0.5 * t.kerf).max(0.5).min(whole / 8.0);
        let at = |dist: f64| {
            let mut gone = 0.0;
            for w in round.windows(2) {
                let l = far(w[0], w[1]);
                if gone + l >= dist {
                    let f = ((dist - gone) / l.max(1e-12)).clamp(0.0, 1.0);
                    return [w[0][0] + (w[1][0] - w[0][0]) * f, w[0][1] + (w[1][1] - w[0][1]) * f];
                }
                gone += l;
            }
            round[round.len() - 1]
        };
        let (behind, ahead) = (at(whole - reach), at(reach));
        let chord = [ahead[0] - behind[0], ahead[1] - behind[1]];
        if chord[0].hypot(chord[1]) > 1e-9 {
            let c = unit(chord);
            left = [-c[1], c[0]];
        }
    }
    let scrap_left = ccw == within;
    let towards = if scrap_left { left } else { [-left[0], -left[1]] };
    // pierced a lead's length into the scrap: inside a hole, as far as there is room for
    let mut reach = lead;
    let mut pierce = [start[0] + towards[0] * reach, start[1] + towards[1] * reach];
    if within {
        let mut tries = 0;
        while tries < 8 && !(inside(pierce, &pts) && to_edge(pierce, &pts) >= (0.45 * reach).max(0.5 * t.kerf)) {
            reach *= 0.6;
            pierce = [start[0] + towards[0] * reach, start[1] + towards[1] * reach];
            tries += 1;
        }
        if tries == 8 {
            pierce = start;
            warning = Some("the hole is too small for a lead-in: it is pierced on its own edge, which will mark it".to_string());
        }
    }
    // a closed cut carries on a little past its start; or stops short of it, to leave a joint
    let whole = length(&round);
    let joint = op.wire_tab.clamp(0.0, 0.5 * whole);
    let mut path = round.clone();
    if joint > 1e-6 {
        let stop = whole - joint;
        let mut gone = 0.0;
        path = vec![round[0]];
        for w in round.windows(2) {
            let l = far(w[0], w[1]);
            if gone + l >= stop - 1e-9 {
                let f = ((stop - gone) / l.max(1e-12)).clamp(0.0, 1.0);
                let at = [w[0][0] + (w[1][0] - w[0][0]) * f, w[0][1] + (w[1][1] - w[0][1]) * f];
                if far(at, *path.last().unwrap()) > 1e-9 {
                    path.push(at);
                }
                break;
            }
            path.push(w[1]);
            gone += l;
        }
    } else if t.overcut > 1e-6 {
        let mut left_over = t.overcut.min(0.5 * whole);
        for w in round.windows(2) {
            let l = far(w[0], w[1]);
            if l >= left_over {
                let f = left_over / l.max(1e-12);
                path.push([w[0][0] + (w[1][0] - w[0][0]) * f, w[0][1] + (w[1][1] - w[0][1]) * f]);
                break;
            }
            path.push(w[1]);
            left_over -= l;
        }
    }
    Some(Cut { pierce, path, scrap_left, on_line: false, closed: true, warning })
}

/// The toolpaths in the order they are cut: holes and slits first, then the
/// parts they are in, each group in the order given.
pub fn order(job: &Job) -> Vec<(usize, &Op)> {
    let ops: Vec<(usize, &Op)> = job.ops.iter().enumerate().filter(|(_, o)| o.enabled && o.kind == OpKind::Contour).collect();
    let mut out: Vec<(usize, &Op)> = ops.iter().filter(|(_, o)| o.side != Side::Outside).copied().collect();
    out.extend(ops.iter().filter(|(_, o)| o.side == Side::Outside).copied());
    out
}

/// The program for a plasma, laser or waterjet table.
pub fn post(job: &Job) -> Posted {
    let Some(t) = &job.torch else { return Posted { text: String::new(), notes: Vec::new(), summary: Vec::new(), gain: None } };
    let mut o = String::new();
    let mut notes = Vec::new();
    let mut summary: Vec<Option<(f64, usize)>> = vec![None; job.ops.len()];
    let plain = |s: &str| s.chars().filter(|c| c.is_ascii() && !matches!(c, '(' | ')' | '\n' | '\r')).collect::<String>().to_ascii_uppercase();
    o.push_str(&format!("%\nO{:04} ({})\n", job.program, plain(&job.name)));
    if job.post.info { o.push_str(&super::output::info_header(job)); }
    o.push_str(&format!("( {} CUTTING, KERF {} MM{} )\n", t.kind.name().to_ascii_uppercase(), num(t.kerf).trim_end_matches('.'), if t.comp_control { format!(": SET OFFSET D1 = {:.3}", t.kerf / 2.0) } else { ", ALLOWED FOR IN THE PROGRAM".to_string() }));
    o.push_str(&format!("G21 G90 G40\nG{}\n", job.wcs.clamp(54, 59)));
    let top = job.top;
    // (with collisions avoided, the head travels over whatever holds the sheet, however tall)
    let avoiding = job.collide.on && job.collide.avoid;
    let zones = if avoiding { super::collide::keep_out(job, t.kerf / 2.0) } else { Vec::new() };
    let tallest = job.clamps.iter().filter(|c| !c.fixture).map(|c| c.span(top).1[2]).fold(top, f64::max);
    let clear = (top + job.clearance.max(1.0)).max(if avoiding && tallest > top { tallest + 2.0 + job.hold_clear.max(0.0) } else { f64::MIN });
    if t.use_z {
        o.push_str(&format!("G0 Z{}\n", num(clear)));
    }
    let at = |p: [f64; 2]| format!("X{} Y{}", num(p[0]), num(p[1]));
    let dwell = |secs: f64| if job.post.control == super::output::Control::Fanuc { format!("G4 X{}", num(secs)) } else { format!("G4 P{}", num(secs)) };
    let listed = order(job);
    if listed.iter().map(|l| l.0).ne(job.ops.iter().enumerate().filter(|(_, o)| o.enabled && o.kind == OpKind::Contour).map(|l| l.0)) {
        notes.push("Holes and slits are cut before the parts, whatever the order in the list: a part cut free first would shift under the cuts that follow".to_string());
    }
    for (index, op) in &listed {
        let before = o.lines().count();
        let picked = if op.chains.is_empty() { super::auto_chains(op, &job.geometry) } else { op.chains.clone() };
        let mut cut_len = 0.0;
        if job.post.info { o.push_str(&super::output::info_toolpath(job, op, *index + 1)); }
        o.push_str(&format!("( {} )\n", plain(&op.name)));
        for c in picked.iter().filter_map(|i| job.geometry.chains.get(*i)) {
            let Some(cut) = plan_chain(op, t, c) else { continue };
            if let Some(why) = &cut.warning {
                notes.push(format!("{}: {}", op.name, why));
            }
            if cut.path.len() < 2 {
                continue;
            }
            // ---- collisions avoided: where the cut would cross a clamp or a jaw it is parted, the head lifting
            // over and piercing again on the far side, with a bridge left under the device ----
            let boxes: Vec<([f64; 2], [f64; 2])> = zones.iter().map(|z| (z.1, z.2)).collect();
            let pieces: Vec<([f64; 2], Vec<[f64; 2]>)> = match super::collide::outside(&cut.path, false, &boxes) {
                None => vec![(cut.pierce, cut.path.clone())],
                Some(parts) => {
                    let name = super::collide::meets(&cut.path, false, &zones).unwrap_or_default();
                    notes.push(format!("{}: the cut is parted, to keep clear of {}: a bridge is left under it, to be cut by hand", op.name, name));
                    // (the first piece keeps the lead-in, if it still begins where the cut began; the others pierce on the line)
                    parts.into_iter().enumerate().map(|(k, p)| (if k == 0 && far(p[0], cut.path[0]) < 1e-9 { cut.pierce } else { p[0] }, p)).collect()
                }
            };
            for (pierce, path) in pieces {
                if path.len() < 2 {
                    continue;
                }
                o.push_str(&format!("G0 {}\n", at(pierce)));
                if t.use_z {
                    o.push_str(&format!("G0 Z{}\n", num(top + t.pierce_height.max(0.0))));
                }
                o.push_str(&format!("{}\n", t.on.trim()));
                if t.pierce > 1e-9 {
                    o.push_str(&format!("{}\n", dwell(t.pierce)));
                }
                if t.use_z {
                    o.push_str(&format!("G1 Z{} F{}\n", num(top + t.cut_height.max(0.0)), num(t.feed)));
                }
                let comp = if t.comp_control && !cut.on_line { if cut.scrap_left { "G41 D1 " } else { "G42 D1 " } } else { "" };
                let mut f = Some(t.feed);
                if far(pierce, path[0]) > 1e-9 {
                    o.push_str(&format!("{}G1 {} F{}\n", comp, at(path[0]), num(t.feed)));
                    f = None;
                    cut_len += far(pierce, path[0]);
                } else if !comp.is_empty() {
                    o.push_str(&format!("{}\n", comp.trim()));
                }
                let found = if job.arcs { fit_arcs(&path, 0.02) } else { path[1..].iter().map(|q| Move::Line(*q)).collect() };
                let mut was = path[0];
                for m in found {
                    let (to, mut line) = match m {
                        Move::Line(to) => (to, format!("G1 {}", at(to))),
                        Move::Arc { to, centre, ccw } => (to, format!("{} {} I{} J{}", if ccw { "G3" } else { "G2" }, at(to), num(centre[0] - was[0]), num(centre[1] - was[1]))),
                    };
                    if let Some(v) = f.take() {
                        line.push_str(&format!(" F{}", num(v)));
                    }
                    o.push_str(&line);
                    o.push('\n');
                    was = to;
                }
                cut_len += length(&path);
                if !comp.is_empty() {
                    o.push_str("G40\n");
                }
                o.push_str(&format!("{}\n", t.off.trim()));
                if t.use_z {
                    o.push_str(&format!("G0 Z{}\n", num(clear)));
                }
            }
        }
        if cut_len > 0.0 {
            summary[*index] = Some((cut_len, o.lines().count() - before));
        } else {
            notes.push(format!("{}: no outline to cut", op.name));
        }
    }
    o.push_str("M30\n%\n");
    Posted { text: job.post_edit.apply(&o), notes, summary, gain: None }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{Geometry, Hole};
    use crate::gcode::interp::MoveKind;

    /// A 60 x 40 plate with a 20 x 10 window in it, for plasma.
    fn job() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true });
        g.chains.push(Chain { pts: vec![[20.0, 15.0], [40.0, 15.0], [40.0, 25.0], [20.0, 25.0]], closed: true });
        let mut j = Job { geometry: g, torch: Some(TorchJob::default()), ..Default::default() };
        j.place();
        j.ops = vec![
            Op { chains: vec![0], side: Side::Outside, name: "Part".into(), ..Op::new(OpKind::Contour) },
            Op { chains: vec![1], side: Side::Inside, name: "Window".into(), ..Op::new(OpKind::Contour) },
        ];
        j
    }

    fn checked(text: &str) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}\n{}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>(), text);
        a
    }

    #[test]
    fn the_cut_runs_half_a_kerf_into_the_scrap_from_a_pierce_point() {
        let j = job();
        let t = j.torch.as_ref().unwrap();
        // the part: the middle of the cut 0.75 mm outside its outline all round
        let part = plan_chain(&j.ops[0], t, &j.geometry.chains[0]).unwrap();
        let outline = &j.geometry.chains[0].pts;
        assert!(part.warning.is_none() && !part.on_line);
        for q in &part.path {
            assert!(!inside(*q, outline) && (to_edge(*q, outline) - 0.75).abs() < 0.03, "{q:?} {}", to_edge(*q, outline));
        }
        // begun in the middle of a long side, pierced a lead's length further out, and run on a millimetre past its start
        // (on one of the two long sides, bottom or top)
        let below = part.path[0][1] < 20.0;
        assert!((part.path[0][1] - if below { -0.75 } else { 40.75 }).abs() < 0.01 && part.path[0][0] > 5.0 && part.path[0][0] < 55.0 && far(part.pierce, [part.path[0][0], if below { -5.75 } else { 45.75 }]) < 0.05, "{:?} {:?}", part.path[0], part.pierce);
        // clockwise round the part, anticlockwise round the inside of the window: the scrap on the left both times
        assert!(Chain { pts: part.path.clone(), closed: true }.area() < 0.0 && part.scrap_left);
        let round = length(&part.path);
        assert!((round - (200.0 + std::f64::consts::TAU * 0.75 + 1.0)).abs() < 0.3, "{round}");
        // the window: 0.75 mm inside its outline, pierced inside it
        let hole = plan_chain(&j.ops[1], t, &j.geometry.chains[1]).unwrap();
        let window = &j.geometry.chains[1].pts;
        assert!(hole.path.iter().all(|q| inside(*q, window) && (to_edge(*q, window) - 0.75).abs() < 0.03));
        assert!(inside(hole.pierce, window) && to_edge(hole.pierce, window) > 1.0, "{:?}", hole.pierce);
        assert!(Chain { pts: hole.path.clone(), closed: true }.area() > 0.0 && hole.scrap_left);
        // left to the control, the outline itself is followed
        let by_control = TorchJob { comp_control: true, ..t.clone() };
        let exact = plan_chain(&j.ops[0], &by_control, &j.geometry.chains[0]).unwrap();
        assert!(exact.path.iter().all(|q| to_edge(*q, outline) < 1e-9) && (exact.path[0][0] - 30.0).abs() < 1e-9, "{:?}", exact.path[0]);
        // a joint: the cut stops 3 mm short of where it began
        let joined = plan_chain(&Op { wire_tab: 3.0, ..j.ops[0].clone() }, t, &j.geometry.chains[0]).unwrap();
        assert!((far(*joined.path.last().unwrap(), joined.path[0]) - 3.0).abs() < 0.05);
        // a slot narrower than the kerf cannot be cut
        let slit = Chain { pts: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 1.0], [0.0, 1.0]], closed: true };
        let none = plan_chain(&j.ops[1], t, &slit).unwrap();
        assert!(none.path.is_empty() && none.warning.as_ref().is_some_and(|w| w.contains("too small")));
    }

    #[test]
    fn the_program_cuts_holes_first_with_the_torch_on_only_while_cutting() {
        let mut j = job();
        // (the program as it is without the remarks that say what it was made from: this is about its own lines)
        j.post.info = false;
        let p = post(&j);
        let t = &p.text;
        assert!(t.contains("( PLASMA CUTTING, KERF 1.5 MM, ALLOWED FOR IN THE PROGRAM )"), "{t}");
        // the window before the part, though the part is first in the list, and said
        assert!(t.find("( WINDOW )").unwrap() < t.find("( PART )").unwrap());
        assert_eq!(p.notes.len(), 1, "{:?}", p.notes);
        assert!(p.notes[0].contains("Holes and slits are cut before the parts"));
        // each cut: over the pierce point, down to pierce height, on, wait, down to cutting height, cut, off, up
        let lines: Vec<&str> = t[t.find("( PART )").unwrap()..].lines().collect();
        assert!(lines[1].starts_with("G0 X") && (lines[1].contains(" Y-5.7") || lines[1].contains(" Y45.7")) && lines[2..6] == ["G0 Z3.8", "M3", "G4 X0.5", "G1 Z1.5 F2500."] && lines[6].starts_with("G1 X") && lines[6].ends_with(" F2500."), "{lines:?}");
        assert_eq!((t.matches("M3\n").count(), t.matches("M5\n").count()), (2, 2));
        assert!(t.trim_end().ends_with("M5\nG0 Z10.\nM30\n%"), "{t}");
        // the torch is never moved fast while it is on
        let a = checked(t);
        let mut on = false;
        for (k, line) in t.lines().enumerate() {
            if line == "M3" {
                on = true;
            } else if line == "M5" {
                on = false;
            } else if on {
                assert!(a.segments.iter().filter(|s| s.line == k).all(|s| s.kind != MoveKind::Rapid), "{line}");
            }
        }
        for dialect in [crate::gcode::reference::Dialect::Generic, crate::gcode::reference::Dialect::Fanuc] {
            let full = crate::gcode::analyze_with(t, &crate::gcode::interp::Options { dialect, rapid_rate: 5000.0 }, crate::gcode::Checks { sequence: true, practice: true });
            // the checker knows a cutting table has no spindle to want a speed for
            assert!(full.diagnostics.iter().all(|d| d.severity == crate::gcode::Severity::Info), "{:?}", full.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        }
        // in the list's own order when that is already holes first: nothing to say
        let mut k = job();
        k.ops.swap(0, 1);
        assert!(post(&k).notes.is_empty());
        // a laser: no Z, no wait, its own start code; kerf left to the control gives G41 / G42 and a D1 to set
        let mut l = job();
        l.post.info = false;
        l.torch = Some(TorchJob { comp_control: true, ..TorchJob::new(TorchKind::Laser) });
        l.arcs = true;
        let t = post(&l).text;
        assert!(t.contains("( LASER CUTTING, KERF 0.2 MM: SET OFFSET D1 = 0.100 )") && !t.contains('Z') && !t.contains("G4 "), "{t}");
        // clockwise round the part and anticlockwise in the window: the scrap on the left, G41, both times
        assert!(t.contains("( PART )\nG0 X30. Y42.\nM3 S1000\nG41 D1 G1 X30. Y40. F1200.\nG1 X60. Y40.\nG1 X60. Y0.\n") && t.contains("( WINDOW )\nG0 X30. Y17.\nM3 S1000\nG41 D1 G1 X30. Y15. F1200.\nG1 X40. Y15.\n") && !t.contains("G42"), "{t}");
        assert_eq!(t.matches("G40\nM5\n").count(), 2);
        checked(&t);
        // other controls dwell with P
        l.post.control = crate::cam::output::Control::Grbl;
        l.torch = Some(TorchJob::new(TorchKind::Waterjet));
        assert!(post(&l).text.contains("M3\nG4 P1.\n"), "{}", post(&l).text);
        // a line is cut on itself, with no lead; a point is nothing to cut
        let mut s = job();
        s.geometry.chains.push(Chain { pts: vec![[5.0, 5.0], [15.0, 5.0]], closed: false });
        s.geometry.holes.push(Hole { at: [50.0, 30.0], diameter: 0.0, chain: None });
        s.ops = vec![Op { chains: vec![2], side: Side::On, name: "Slit".into(), ..Op::new(OpKind::Contour) }];
        let t = post(&s).text;
        assert!(t.contains("G0 X5. Y5.\nG0 Z3.8\nM3\nG4 X0.5\nG1 Z1.5 F2500.\nG1 X15. Y5. F2500.\nM5\n"), "{t}");
    }
}
