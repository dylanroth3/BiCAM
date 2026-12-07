//! Collision detection for the whole job, in one place. The posted program is
//! followed move by move, rapids and all, with the stock cut away as it goes,
//! and everything that moves (the cutter, its shank, its holder) is checked
//! against everything that does not (the stock that is left, and whatever
//! holds it). What holds the stock is also checked against the stock and
//! against itself. The checks the post makes as it writes (the part cut into,
//! the machine's head and travel) are gathered in with the rest, so that every
//! collision the program knows of is in one list.

use super::{Job, Posted};
use crate::gcode::interp::MoveKind;
use serde::{Deserialize, Serialize};

/// Whether collisions are looked for, and what is done about them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Collide {
    pub on: bool,
    /// While there are collisions, the program is not saved or sent.
    pub hold: bool,
    /// Collisions are avoided where they can be: the toolpath is changed so that it keeps clear.
    pub avoid: bool,
}

impl Default for Collide {
    fn default() -> Self {
        Self { on: true, hold: true, avoid: true }
    }
}

/// The parts of a line that lie outside every one of some boxes, seen from above. `None` when the line
/// touches none of them and is to be left as it is. A closed line that is cut comes back as open pieces.
pub fn outside(pts: &[[f64; 2]], closed: bool, boxes: &[([f64; 2], [f64; 2])]) -> Option<Vec<Vec<[f64; 2]>>> {
    let lifted: Vec<[f64; 3]> = pts.iter().map(|p| [p[0], p[1], 0.0]).collect();
    let tall: Vec<([f64; 2], [f64; 2], f64)> = boxes.iter().map(|b| (b.0, b.1, f64::MAX)).collect();
    outside3(&lifted, closed, &tall).map(|pieces| pieces.into_iter().map(|p| p.into_iter().map(|q| [q[0], q[1]]).collect()).collect())
}

/// The same for a line that rises and falls: a stretch of it is inside a box only where it is over the
/// box and lower than the box's top (the third number).
pub fn outside3(pts: &[[f64; 3]], closed: bool, boxes: &[([f64; 2], [f64; 2], f64)]) -> Option<Vec<Vec<[f64; 3]>>> {
    if pts.len() < 2 || boxes.is_empty() {
        return None;
    }
    let n = pts.len();
    let count = if closed { n } else { n - 1 };
    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut piece: Vec<[f64; 3]> = Vec::new();
    let mut cut = false;
    for i in 0..count {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        // the stretches of this move that are inside a box, as shares of its length
        let mut inside: Vec<(f64, f64)> = Vec::new();
        for (lo, hi, top) in boxes {
            if a[2].min(b[2]) >= *top - 1e-9 {
                continue;
            }
            let (mut t0, mut t1) = (0.0f64, 1.0f64);
            let mut misses = false;
            for k in 0..2 {
                let d = b[k] - a[k];
                if d.abs() < 1e-12 {
                    if a[k] <= lo[k] || a[k] >= hi[k] {
                        misses = true;
                    }
                } else {
                    let (mut u, mut v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
                    if u > v {
                        std::mem::swap(&mut u, &mut v);
                    }
                    t0 = t0.max(u);
                    t1 = t1.min(v);
                }
            }
            if !misses && t1 - t0 > 1e-9 {
                inside.push((t0, t1));
            }
        }
        inside.sort_by(|x, y| x.0.total_cmp(&y.0));
        let at = |t: f64| [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t);
        let mut from = 0.0;
        let keep = |u: f64, v: f64, piece: &mut Vec<[f64; 3]>, ends: bool, out: &mut Vec<Vec<[f64; 3]>>| {
            if v - u > 1e-9 {
                let (p, q) = (at(u), at(v));
                if piece.last().is_none_or(|l| (l[0] - p[0]).hypot(l[1] - p[1]) > 1e-9) {
                    if piece.len() > 1 {
                        out.push(std::mem::take(piece));
                    }
                    piece.clear();
                    piece.push(p);
                }
                piece.push(q);
            }
            if ends && piece.len() > 1 {
                out.push(std::mem::take(piece));
            } else if ends {
                piece.clear();
            }
        };
        for (u, v) in inside {
            cut = true;
            if u > from {
                keep(from, u, &mut piece, true, &mut out);
            } else if piece.len() > 1 {
                out.push(std::mem::take(&mut piece));
            } else {
                piece.clear();
            }
            from = from.max(v);
        }
        if from < 1.0 {
            keep(from, 1.0, &mut piece, false, &mut out);
        }
    }
    if piece.len() > 1 {
        out.push(piece);
    }
    if !cut {
        return None;
    }
    // a closed line cut somewhere along it: its last piece runs on into its first
    if closed && out.len() > 1 {
        let (first, last) = (out[0][0], out[out.len() - 1][out[out.len() - 1].len() - 1]);
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-9 && (first[0] - pts[0][0]).hypot(first[1] - pts[0][1]) < 1e-9 {
            let mut joined = out.pop().unwrap_or_default();
            joined.extend(out[0].iter().skip(1));
            out[0] = joined;
        }
    }
    // (a scrap too short to be worth a plunge is let go)
    out.retain(|p| p.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>() > 0.2);
    Some(out)
}

/// The boxes a cutter of radius `r` must keep its middle out of, for this job's holding devices: each
/// device's own box, grown by the cutter and by how far tools are to stay away, with the height below
/// which it is in the way. Fixtures the stock sits on are left out: they are under the cut, not beside it.
pub fn keep_out(job: &Job, r: f64) -> Vec<(String, [f64; 2], [f64; 2], f64)> {
    let keep = job.hold_clear.max(0.0);
    let grow = r.max(0.0) + keep + 0.05;
    job.clamps.iter().enumerate().filter(|(_, c)| !c.fixture).map(|(k, c)| {
        let (lo, hi) = c.span(job.top);
        (if c.name.trim().is_empty() { format!("holding device {}", k + 1) } else { c.name.clone() }, [lo[0] - grow, lo[1] - grow], [hi[0] + grow, hi[1] + grow], hi[2] + keep)
    }).collect()
}

/// The first of some keep-out boxes a line enters, by name.
pub fn meets(pts: &[[f64; 2]], closed: bool, zones: &[(String, [f64; 2], [f64; 2], f64)]) -> Option<String> {
    zones.iter().find(|z| outside(pts, closed, &[(z.1, z.2)]).is_some()).map(|z| z.0.clone())
}

/// Change a milling toolpath so that its cutter keeps clear of every holding device: where a path would
/// pass through one, the path is parted there, and the tool lifts and travels over at the clearance
/// height before it goes on. Holes under a device are not drilled. Says which devices were kept clear
/// of, and in how many places each.
pub fn avoid(plan: &mut super::Plan, op: &super::Op, job: &Job) -> Vec<(String, usize)> {
    let zones = keep_out(job, op.diameter / 2.0);
    if zones.is_empty() {
        return Vec::new();
    }
    let mut met: Vec<(String, usize)> = Vec::new();
    let mut note = |name: &str, n: usize| match met.iter_mut().find(|m| m.0 == name) {
        Some(m) => m.1 += n,
        None => met.push((name.to_string(), n)),
    };
    // which device a place on a path lies in, to say so
    let whose = |p: [f64; 2], z: f64| zones.iter().find(|b| z < b.3 && p[0] > b.1[0] - 1e-6 && p[0] < b.2[0] + 1e-6 && p[1] > b.1[1] - 1e-6 && p[1] < b.2[1] + 1e-6).map(|b| b.0.as_str());
    // ---- flat paths, cut at every depth: those the toolpath goes deep enough to meet ----
    let lowest = job.top - op.depth.max(0.0);
    let flat: Vec<([f64; 2], [f64; 2])> = zones.iter().filter(|b| lowest < b.3).map(|b| (b.1, b.2)).collect();
    if !flat.is_empty() {
        let (mut paths, mut leads, mut comps) = (Vec::new(), Vec::new(), Vec::new());
        for (k, path) in plan.paths.iter().enumerate() {
            match outside(&path.pts, path.closed, &flat) {
                None => {
                    paths.push(path.clone());
                    leads.push(plan.leads.get(k).copied().flatten());
                    comps.push(plan.comp_leads.get(k).copied().flatten());
                }
                Some(pieces) => {
                    // (said once for each device this path met)
                    let mut here: Vec<&str> = Vec::new();
                    let n = path.pts.len();
                    for i in 0..if path.closed { n } else { n - 1 } {
                        let (a, b) = (path.pts[i], path.pts[(i + 1) % n]);
                        for t in 0..=8 {
                            let f = t as f64 / 8.0;
                            if let Some(name) = whose([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f], lowest) {
                                if !here.contains(&name) {
                                    here.push(name);
                                }
                            }
                        }
                    }
                    for name in here {
                        note(name, 1);
                    }
                    for piece in pieces {
                        paths.push(super::Path2 { pts: piece, closed: false });
                        leads.push(None);
                        comps.push(None);
                    }
                }
            }
        }
        (plan.paths, plan.leads, plan.comp_leads) = (paths, leads, comps);
        let before = plan.holes.len();
        let mut under: Vec<&str> = Vec::new();
        plan.holes.retain(|h| match whose(*h, lowest) {
            Some(name) => {
                under.push(name);
                false
            }
            None => true,
        });
        if plan.holes.len() < before {
            for name in under {
                note(name, 1);
            }
        }
    }
    // ---- paths that rise and fall: only where they are lower than the device stands ----
    let tall: Vec<([f64; 2], [f64; 2], f64)> = zones.iter().map(|b| (b.1, b.2, b.3)).collect();
    let (mut paths3, mut hops) = (Vec::new(), Vec::new());
    for (k, path) in plan.paths3.iter().enumerate() {
        match outside3(path, false, &tall) {
            None => {
                paths3.push(path.clone());
                hops.push(plan.hops.get(k).copied().flatten());
            }
            Some(pieces) => {
                let mut here: Vec<&str> = Vec::new();
                for w in path.windows(2) {
                    let mid = [(w[0][0] + w[1][0]) / 2.0, (w[0][1] + w[1][1]) / 2.0];
                    if let Some(name) = whose(mid, w[0][2].min(w[1][2])) {
                        if !here.contains(&name) {
                            here.push(name);
                        }
                    }
                }
                for name in here {
                    note(name, 1);
                }
                for piece in pieces {
                    paths3.push(piece);
                    // (over a device: back up to the full height before going on)
                    hops.push(None);
                }
            }
        }
    }
    (plan.paths3, plan.hops) = (paths3, hops);
    met
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HitKind {
    /// A rapid move through stock that has not been cut away.
    RapidInStock,
    /// A wire EDM machine moving at rapid over the stock with its wire still threaded through it.
    ThreadedRapid,
    /// The cutter deeper in the stock than it has flutes.
    ShankInStock,
    HolderInStock,
    ToolInHolding,
    HolderInHolding,
    /// Two holding devices in the same place.
    HoldingOverlap,
    HoldingInStock,
    /// The part itself cut into.
    Gouge,
    /// The machine: its head, its table, its travel.
    Machine,
}

impl HitKind {
    pub fn name(self) -> &'static str {
        match self {
            HitKind::RapidInStock => "Rapid through the stock",
            HitKind::ThreadedRapid => "Rapid with the wire threaded",
            HitKind::ShankInStock => "Shank in the stock",
            HitKind::HolderInStock => "Holder in the stock",
            HitKind::ToolInHolding => "Tool in a holding device",
            HitKind::HolderInHolding => "Holder in a holding device",
            HitKind::HoldingOverlap => "Holding devices overlap",
            HitKind::HoldingInStock => "Holding device in the stock",
            HitKind::Gouge => "Part cut into",
            HitKind::Machine => "Machine",
        }
    }
}

/// One collision: what, in which toolpath, with what, and where.
#[derive(Debug, Clone, PartialEq)]
pub struct Hit {
    pub kind: HitKind,
    /// The toolpath it happens in; empty for what is wrong before any tool moves.
    pub toolpath: String,
    pub tool: u32,
    /// What is run into, or all there is to say where the post said it in its own words.
    pub with: String,
    /// Where the tool's tip is when it first happens, and the line of the program.
    pub at: Option<[f64; 3]>,
    pub line: Option<usize>,
    /// How many moves of the toolpath it happens on, and how deep at the worst.
    pub moves: usize,
    pub deep: f64,
    /// On a lathe: `at` is as the view has it (Z, nothing, radius), and is said as a diameter and Z.
    pub lathe: bool,
    /// What it is that moves, where that is not a numbered tool: "the wire", "the laser head".
    pub mover: String,
}

impl Hit {
    /// The collision in a sentence.
    pub fn says(&self) -> String {
        let n = |v: f64| super::num(v).trim_end_matches('.').to_string();
        let place = self.at.map_or(String::new(), |p| if self.lathe { format!(", first at X{} Z{}", n((p[2] * 200.0).round() / 100.0), n((p[0] * 100.0).round() / 100.0)) } else { format!(", first at X{} Y{} Z{}", n((p[0] * 100.0).round() / 100.0), n((p[1] * 100.0).round() / 100.0), n((p[2] * 100.0).round() / 100.0)) });
        let often = if self.moves > 1 { format!(" on {} moves", self.moves) } else { String::new() };
        let deep = if self.deep > 0.005 { format!(", up to {} mm deep", n((self.deep * 100.0).round() / 100.0)) } else { String::new() };
        let tool = if self.mover.is_empty() { format!("T{}", self.tool) } else { self.mover.clone() };
        match self.kind {
            HitKind::Gouge if self.at.is_some() => format!("{} cuts into the part's outline{}{}{}: the drawing has metal there", tool, often, deep, place),
            HitKind::ThreadedRapid => format!("the machine moves at rapid with the wire still threaded through the stock{}{}: cut the wire first", often, place),
            HitKind::RapidInStock => format!("T{} goes at rapid through stock that has not been cut away{}{}{}", self.tool, often, deep, place),
            HitKind::ShankInStock => format!("T{} cuts deeper than its flutes are long: its shank rubs the stock{}{}{}", self.tool, often, deep, place),
            HitKind::HolderInStock => format!("the holder of T{} runs into the stock{}{}{}", self.tool, often, deep, place),
            HitKind::ToolInHolding if self.at.is_none() => self.with.clone(),
            HitKind::ToolInHolding => format!("{} runs into {}{}{}", tool, self.with, often, place),
            HitKind::HolderInHolding => format!("the holder of T{} runs into {}{}{}", self.tool, self.with, often, place),
            HitKind::HoldingOverlap | HitKind::HoldingInStock | HitKind::Gouge | HitKind::Machine => self.with.clone(),
        }
    }
}

/// What a scan found, and what it looked at.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Scan {
    pub hits: Vec<Hit>,
    /// How many moves of the program were followed.
    pub moves: usize,
    /// What was checked, and what could not be and why: said to the user as it is.
    pub checked: Vec<String>,
    pub skipped: Vec<String>,
    /// Collisions that were avoided: what was changed, in the post's own words.
    pub avoided: Vec<String>,
}

/// The stock that is left, as heights seen from above.
struct Left {
    origin: [f64; 2],
    cell: f64,
    nx: usize,
    ny: usize,
    z: Vec<f64>,
}

impl Left {
    fn new(job: &Job) -> Option<Left> {
        let (lo, hi) = job.stock_box?;
        let (w, d) = (hi[0] - lo[0], hi[1] - lo[1]);
        if w <= 0.0 || d <= 0.0 {
            return None;
        }
        let cell = (w.max(d) / 180.0).max(0.25);
        let (nx, ny) = ((w / cell).ceil() as usize + 1, (d / cell).ceil() as usize + 1);
        let mut z = vec![hi[2]; nx * ny];
        // a round bar: nothing outside its circle
        if let Some((c, r)) = job.round_stock() {
            for j in 0..ny {
                for i in 0..nx {
                    let (x, y) = (lo[0] + (i as f64 + 0.5) * cell, lo[1] + (j as f64 + 0.5) * cell);
                    if (x - c[0]).hypot(y - c[1]) > r {
                        z[j * nx + i] = f64::MIN;
                    }
                }
            }
        }
        Some(Left { origin: [lo[0], lo[1]], cell, nx, ny, z })
    }

    /// The cells whose middles are within `r` of `p`.
    fn under(&self, p: [f64; 2], r: f64) -> impl Iterator<Item = usize> + '_ {
        let span = |v: f64, o: f64, n: usize| {
            let a = (((v - r - o) / self.cell).floor().max(0.0)) as usize;
            let b = (((v + r - o) / self.cell).ceil().max(0.0) as usize).min(n);
            a.min(n)..b
        };
        let (xs, ys) = (span(p[0], self.origin[0], self.nx), span(p[1], self.origin[1], self.ny));
        ys.flat_map(move |j| xs.clone().map(move |i| (i, j))).filter(move |(i, j)| {
            let (x, y) = (self.origin[0] + (*i as f64 + 0.5) * self.cell, self.origin[1] + (*j as f64 + 0.5) * self.cell);
            (x - p[0]).powi(2) + (y - p[1]).powi(2) <= r * r
        }).map(move |(i, j)| j * self.nx + i)
    }
}

/// Which toolpath a line of a program heads, where it is a remark that says a toolpath's name however it is
/// dressed: in capitals, with dashes round it, in a program that came from somewhere else.
fn headed<'a>(line: &str, names: impl Iterator<Item = &'a str>) -> Option<usize> {
    let t = line.trim();
    let inner = t.strip_prefix('(').and_then(|r| r.strip_suffix(')')).or_else(|| t.strip_prefix(';'))?;
    let plain = |s: &str| s.chars().filter(|c| c.is_alphanumeric()).collect::<String>().to_lowercase();
    let said = plain(inner);
    if said.is_empty() {
        return None;
    }
    names.map(plain).position(|n| n == said)
}

fn circle_on_box(c: [f64; 2], r: f64, lo: [f64; 3], hi: [f64; 3]) -> bool {
    let dx = c[0] - c[0].clamp(lo[0], hi[0]);
    let dy = c[1] - c[1].clamp(lo[1], hi[1]);
    dx * dx + dy * dy < r * r - 1e-9
}

/// Look for every collision in the job and its posted program.
pub fn scan(job: &Job, posted: &Posted) -> Scan {
    scan_station(job, posted, None)
}

/// As [`scan`], for a program that works on more than one pallet or work offset while the job in hand is
/// the setup for one of them: only the moves made on that one (its pallet, its work offset, as the moves
/// have them) are followed. The others are other parts, in other setups.
pub fn scan_station(job: &Job, posted: &Posted, station: Option<(u8, u8)>) -> Scan {
    let mut scan = Scan::default();
    if !job.collide.on {
        scan.skipped.push("Collision detection is switched off".into());
        return scan;
    }
    let keep = job.hold_clear.max(0.0);
    scan.avoided = posted.notes.iter().filter(|n| n.contains("to keep clear of")).cloned().collect();
    // ---- before anything moves: what holds the stock, against the stock and against itself ----
    let boxes: Vec<(String, [f64; 3], [f64; 3], bool, u32)> = job.clamps.iter().enumerate().map(|(k, c)| {
        let (lo, hi) = c.span(job.top);
        (if c.name.trim().is_empty() { format!("holding device {}", k + 1) } else { c.name.clone() }, lo, hi, c.fixture, c.vise)
    }).collect();
    for (k, c) in job.clamps.iter().enumerate() {
        if job.clamp_in_stock(c) {
            scan.hits.push(Hit { kind: HitKind::HoldingInStock, toolpath: String::new(), tool: 0, with: format!("{} stands inside the stock", boxes[k].0), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new() });
        }
    }
    for a in 0..boxes.len() {
        for b in a + 1..boxes.len() {
            // (the two jaws of one vise are a pair, and never meet)
            if boxes[a].4 != 0 && boxes[a].4 == boxes[b].4 {
                continue;
            }
            if (0..3).all(|k| boxes[a].1[k] < boxes[b].2[k] - 0.01 && boxes[a].2[k] > boxes[b].1[k] + 0.01) {
                scan.hits.push(Hit { kind: HitKind::HoldingOverlap, toolpath: String::new(), tool: 0, with: format!("{} and {} are in the same place", boxes[a].0, boxes[b].0), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new() });
            }
        }
    }
    scan.checked.push(format!("{} holding device{} against the stock and each other", boxes.len(), if boxes.len() == 1 { "" } else { "s" }));
    // ---- what the post found as it wrote the program: the part cut into, the machine ----
    for note in &posted.notes {
        if let Some(rest) = note.strip_prefix("Machine: ") {
            scan.hits.push(Hit { kind: HitKind::Machine, toolpath: String::new(), tool: 0, with: rest.to_string(), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new() });
        } else if let Some((name, rest)) = note.split_once(": ").filter(|(_, r)| r.contains("into the model")) {
            scan.hits.push(Hit { kind: HitKind::Gouge, toolpath: name.to_string(), tool: 0, with: rest.to_string(), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new() });
        } else if let Some((name, rest)) = note.split_once(": ").filter(|(_, r)| r.starts_with("left out of the program, because the tool would")) {
            // (a toolpath the post left out, because its cutter would have met what holds the stock)
            let what = rest.trim_start_matches("left out of the program, because the tool would ").split(". Move").next().unwrap_or("");
            scan.hits.push(Hit { kind: HitKind::Gouge, toolpath: name.to_string(), tool: 0, with: format!("left out of the program: the tool would {}", what), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new() });
            if let Some(h) = scan.hits.last_mut() {
                h.kind = HitKind::ToolInHolding;
            }
        }
    }
    scan.checked.push(if job.geometry.model.is_some() { "every toolpath against the 3D model".to_string() } else { "no 3D model to check against".to_string() });
    if job.machine.on {
        scan.checked.push("the machine's travel, table, vice and head".into());
    } else {
        scan.skipped.push("The machine itself (travel, table, head): turn on Machine > Check the job against this machine".into());
    }
    // ---- the program, move by move ----
    if job.turn.is_some() {
        scan.checked.clear();
        scan.skipped.clear();
        scan.hits.retain(|h| h.kind == HitKind::Machine);
        lathe(job, posted, &mut scan, station);
        return scan;
    }
    if job.wire.is_some() || job.torch.is_some() {
        through(job, posted, &boxes, &mut scan, station);
        return scan;
    }
    let Some(mut left) = Left::new(job) else {
        scan.skipped.push("Moves of the program: there is no stock to follow them in".into());
        return scan;
    };
    let lines = crate::gcode::parse::parse_program(&posted.text);
    let out = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    // which toolpath each line of the program belongs to: the post heads each with its name
    let names: Vec<(String, String)> = job.ops.iter().map(|o| (format!("( {} )", super::plain(&o.name)), o.name.clone())).collect();
    let mut owner: Vec<usize> = Vec::with_capacity(posted.text.lines().count() + 1);
    let mut now = usize::MAX;
    for l in posted.text.lines() {
        if let Some(k) = names.iter().position(|n| l.trim() == n.0 || l.trim().ends_with(&n.0)).or_else(|| headed(l, names.iter().map(|n| n.1.as_str()))) {
            now = k;
        }
        owner.push(now);
    }
    let top = job.top;
    let mut tilted = false;
    let mut aloft = false;
    let add = |hits: &mut Vec<Hit>, kind: HitKind, toolpath: &str, tool: u32, with: &str, at: [f64; 3], line: usize, deep: f64| {
        match hits.iter_mut().find(|h| h.kind == kind && h.toolpath == toolpath && h.tool == tool && h.with == with && h.at.is_some()) {
            Some(h) => {
                h.moves += 1;
                h.deep = h.deep.max(deep);
            }
            None => hits.push(Hit { kind, toolpath: toolpath.to_string(), tool, with: with.to_string(), at: Some(at), line: Some(line), moves: 1, deep, lathe: false, mover: String::new() }),
        }
    };
    for s in &out.segments {
        if station.is_some_and(|k| (s.pallet, s.wcs) != k) {
            continue;
        }
        if s.rot_from.iter().chain(s.rot_to.iter()).any(|a| a.abs() > 1e-4) {
            // ---- tilted: the tool followed as it leans, along its length, against whatever holds the stock ----
            tilted = true;
            if !aloft || boxes.is_empty() {
                continue;
            }
            scan.moves += 1;
            let toolpath = owner.get(s.line).and_then(|k| names.get(*k)).map_or("", |n| n.1.as_str());
            let op = owner.get(s.line).and_then(|k| job.ops.get(*k)).filter(|o| o.tool == s.tool).or_else(|| job.ops.iter().find(|o| o.enabled && o.tool == s.tool));
            let r = op.map_or(0.0, |o| o.diameter / 2.0).max(0.05);
            let holder = op.filter(|o| o.stickout > 0.0 && o.holder_dia > o.diameter).map(|o| (o.stickout, o.holder_dia / 2.0));
            // (as far up the tool as it is known to go: to its holder and 40 mm of that, or 60 mm of tool)
            let long = holder.map_or(60.0, |h| h.0 + 40.0);
            let (r0, r1) = (s.rot_from.map(f64::from), s.rot_to.map(f64::from));
            let swing = (0..3).map(|i| (r1[i] - r0[i]).abs()).fold(0.0, f64::max);
            let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
            let steps = ((len / 2.0).max(swing / 3.0).ceil() as usize).clamp(1, 200);
            'moved: for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
                let rot = [0, 1, 2].map(|i| r0[i] + (r1[i] - r0[i]) * t);
                // with tool centre point control the program is on the part already; on a table machine it is carried there
                let tip = if out.stats.tcp { p } else { crate::gcode::interp::rot_apply(rot, p) };
                let axis = crate::gcode::interp::rot_apply(rot, [0.0, 0.0, 1.0]);
                let mut d = 0.0;
                while d <= long {
                    let q = [0, 1, 2].map(|i| tip[i] + axis[i] * d);
                    let (wide, kind) = match holder {
                        Some((up, hr)) if d >= up => (hr, HitKind::HolderInHolding),
                        _ => (r, HitKind::ToolInHolding),
                    };
                    for b in &boxes {
                        let near = (0..3).map(|i| (q[i] - q[i].clamp(b.1[i], b.2[i])).powi(2)).sum::<f64>().sqrt();
                        if near < wide + keep - 1e-6 {
                            add(&mut scan.hits, kind, toolpath, s.tool, &b.0, tip, s.line, wide + keep - near);
                            break 'moved;
                        }
                    }
                    d += r.max(1.0);
                }
            }
            continue;
        }
        // (where the tool is before its first move is not known: the program is followed from when it is
        // first up at the height of the stock's top, as every program begins by going)
        if !aloft {
            aloft = s.to[2] >= top - 1e-6;
            continue;
        }
        scan.moves += 1;
        let toolpath = owner.get(s.line).and_then(|k| names.get(*k)).map_or("", |n| n.1.as_str());
        // the toolpath the line belongs to says how its tool is held (two toolpaths may hold the same tool
        // differently); failing that, the first toolpath that uses the tool
        let op = owner.get(s.line).and_then(|k| job.ops.get(*k)).filter(|o| o.tool == s.tool).or_else(|| job.ops.iter().find(|o| o.enabled && o.tool == s.tool));
        let r = op.map_or(0.0, |o| o.diameter / 2.0);
        if r <= 0.0 {
            continue;
        }
        let flutes = op.map_or(0.0, |o| o.flute_len);
        // (the holder: how far above the tip it begins, and its radius, where the toolpath says)
        let holder = op.filter(|o| o.stickout > 0.0 && o.holder_dia > o.diameter).map(|o| (o.stickout, o.holder_dia / 2.0));
        let rapid = s.kind == MoveKind::Rapid;
        let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
        let steps = ((len / (left.cell * 0.8)).ceil() as usize).clamp(1, 4000);
        // one hit of each kind is enough to count the move
        let mut seen = [false; 5];
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
            // (well above everything: nothing to find, and most of a rapid's length)
            if p[2] > top + 1e-6 && holder.is_none() && boxes.iter().all(|b| p[2] >= b.2[2] + keep) {
                continue;
            }
            // ---- the stock that is left ----
            let mut deepest: f64 = 0.0;
            for c in left.under([p[0], p[1]], r) {
                deepest = deepest.max(left.z[c] - p[2]);
            }
            if rapid && deepest > 0.05 && !seen[0] {
                seen[0] = true;
                add(&mut scan.hits, HitKind::RapidInStock, toolpath, s.tool, "", p, s.line, deepest);
            }
            if !rapid && flutes > 0.0 && deepest > flutes + 0.05 && !seen[1] {
                seen[1] = true;
                add(&mut scan.hits, HitKind::ShankInStock, toolpath, s.tool, "", p, s.line, deepest - flutes);
            }
            if let Some((up, hr)) = holder {
                let mut into: f64 = 0.0;
                for c in left.under([p[0], p[1]], hr) {
                    into = into.max(left.z[c] - (p[2] + up));
                }
                if into > 0.05 && !seen[2] {
                    seen[2] = true;
                    add(&mut scan.hits, HitKind::HolderInStock, toolpath, s.tool, "", p, s.line, into);
                }
            }
            // ---- whatever holds the stock ----
            for b in &boxes {
                // (a fixture the stock sits on may be come down to; everything else is kept off from above as well)
                let above = b.2[2] + if b.3 { 0.0 } else { keep };
                let (lo, hi) = (b.1, b.2);
                if p[2] < above - 1e-6 && circle_on_box([p[0], p[1]], r + keep, lo, hi) {
                    if !seen[3] {
                        seen[3] = true;
                        add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, &b.0, p, s.line, above - p[2]);
                    }
                } else if let Some((up, hr)) = holder {
                    if p[2] + up < above - 1e-6 && circle_on_box([p[0], p[1]], hr + keep, lo, hi) && !seen[4] {
                        seen[4] = true;
                        add(&mut scan.hits, HitKind::HolderInHolding, toolpath, s.tool, &b.0, p, s.line, above - (p[2] + up));
                    }
                }
            }
            // ---- and the cut itself: what the cutter passes through is gone ----
            if !rapid {
                let cells: Vec<usize> = left.under([p[0], p[1]], r).collect();
                for c in cells {
                    if left.z[c] > p[2] {
                        left.z[c] = p[2];
                    }
                }
            }
        }
    }
    scan.checked.push(format!("{} moves of the program, rapids too: the cutter, its shank and its holder against the stock as it is cut away and against every holding device", scan.moves));
    if tilted {
        scan.checked.push("moves with the tool or the part tilted: the tool along its length, and its holder, against every holding device".into());
        scan.skipped.push("On tilted moves, the stock that is left: the cut is not followed with the tool leaning".into());
    }
    if job.ops.iter().any(|o| o.enabled && !(o.stickout > 0.0 && o.holder_dia > o.diameter)) {
        scan.skipped.push("The holder, on toolpaths that do not say how far the tool sticks out and how wide its holder is".into());
    }
    if job.ops.iter().any(|o| o.enabled && o.flute_len <= 0.0) {
        scan.skipped.push("The shank, on toolpaths that do not give the tool's cutting length".into());
    }
    scan
}

/// Wire EDM, plasma, laser and waterjet: machines that cut right through the stock along a line. Cutting
/// the stock is their whole work, so the stock is nothing to run into; what holds it is. Every move is
/// followed, and the line of the cut, as wide as its kerf, is kept off every holding device. On a wire
/// machine a move at rapid over the stock with the wire still threaded through it is found as well.
fn through(job: &Job, posted: &Posted, boxes: &[(String, [f64; 3], [f64; 3], bool, u32)], scan: &mut Scan, station: Option<(u8, u8)>) {
    let keep = job.hold_clear.max(0.0);
    let wire = job.wire.as_ref();
    let torch = job.torch.as_ref();
    let (mover, kerf) = match (wire, torch) {
        (Some(w), _) => ("the wire".to_string(), w.wire_dia + 2.0 * w.gap.max(0.0)),
        (_, Some(t)) => (format!("the {} head", t.kind.name().to_lowercase()), t.kerf),
        _ => return,
    };
    let r = (kerf / 2.0).max(0.01);
    let lines = crate::gcode::parse::parse_program(&posted.text);
    let out = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    let names: Vec<(String, String)> = job.ops.iter().map(|o| (format!("( {} )", super::plain(&o.name)), o.name.clone())).collect();
    let mut owner: Vec<usize> = Vec::new();
    // on a wire machine: whether the wire is threaded as each line begins
    let mut threaded: Vec<bool> = Vec::new();
    let (mut now, mut in_wire) = (usize::MAX, false);
    let has = |line: &str, code: &str| !code.trim().is_empty() && line.split(|c: char| c.is_whitespace() || c == '(').any(|w| w.eq_ignore_ascii_case(code.trim()));
    for l in posted.text.lines() {
        if let Some(k) = names.iter().position(|n| l.trim() == n.0 || l.trim().ends_with(&n.0)).or_else(|| headed(l, names.iter().map(|n| n.1.as_str()))) {
            now = k;
        }
        owner.push(now);
        threaded.push(in_wire);
        if let Some(w) = wire {
            if has(l, &w.thread) {
                in_wire = true;
            } else if has(l, &w.cut) {
                in_wire = false;
            }
        }
    }
    let stock = job.stock_box;
    let add = |hits: &mut Vec<Hit>, kind: HitKind, toolpath: &str, with: &str, at: [f64; 3], line: usize, deep: f64| {
        match hits.iter_mut().find(|h| h.kind == kind && h.toolpath == toolpath && h.with == with && h.at.is_some()) {
            Some(h) => {
                h.moves += 1;
                h.deep = h.deep.max(deep);
            }
            None => hits.push(Hit { kind, toolpath: toolpath.to_string(), tool: 0, with: with.to_string(), at: Some(at), line: Some(line), moves: 1, deep, lathe: false, mover: mover.clone() }),
        }
    };
    let mut first = true;
    for s in out.segments.iter().filter(|s| station.is_none_or(|k| (s.pallet, s.wcs) == k)) {
        // (where the machine is before its first move is not known)
        if std::mem::take(&mut first) {
            continue;
        }
        scan.moves += 1;
        let toolpath = owner.get(s.line).and_then(|k| names.get(*k)).map_or("", |n| n.1.as_str());
        let rapid = s.kind == MoveKind::Rapid;
        let len = (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]);
        let steps = ((len / 0.5).ceil() as usize).clamp(1, 20_000);
        let mut seen = [false; 2];
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
            // ---- a wire still threaded, at rapid, over the stock ----
            if wire.is_some() && rapid && len > 0.05 && threaded.get(s.line).copied().unwrap_or(false) && !seen[0] {
                if stock.is_some_and(|(lo, hi)| p[0] > lo[0] && p[0] < hi[0] && p[1] > lo[1] && p[1] < hi[1]) {
                    seen[0] = true;
                    add(&mut scan.hits, HitKind::ThreadedRapid, toolpath, "", p, s.line, 0.0);
                }
            }
            // ---- whatever holds the stock ----
            for b in boxes {
                if seen[1] || !circle_on_box([p[0], p[1]], r + keep, b.1, b.2) {
                    continue;
                }
                let hit = if wire.is_some() {
                    // the wire runs from guide to guide, above the stock and below it: a device in its line at
                    // any height is in its way while it cuts, and one that stands above the stock is in the way
                    // of the upper guide on any move
                    !rapid || b.2[2] > job.top + 1e-6
                } else if rapid {
                    // the head passes over at the height the program gives it, if it gives one
                    !b.3 && p[2] < b.2[2] + keep - 1e-6
                } else {
                    // a cut goes right through: over anything but a fixture the sheet lies on, it cuts that too
                    !b.3
                };
                if hit {
                    seen[1] = true;
                    add(&mut scan.hits, HitKind::ToolInHolding, toolpath, &b.0, p, s.line, 0.0);
                }
            }
        }
    }
    scan.checked.push(format!("{} moves of the program, rapids too: {}, {} mm wide, against every holding device", scan.moves, mover, super::num(kerf).trim_end_matches('.')));
    if wire.is_some() {
        scan.checked.push("moves at rapid over the stock with the wire still threaded".into());
        scan.skipped.push("The wire against the stock: cutting it is the wire's work. Where the wire is threaded is not checked for a start hole".into());
    } else {
        scan.skipped.push("The cut against the stock and against a fixture the sheet lies on: cutting through is the work".into());
    }
}

/// The lathe: the turning program followed in its own plane, radius against Z, with the bar turned away as
/// it goes. Whatever is cut at a feed is gone all the way round; a rapid with the tool's tip in metal that
/// is still there is a collision, and so is the tip in the chuck's jaws or on the tailstock's centre.
fn lathe(job: &Job, posted: &Posted, scan: &mut Scan, station: Option<(u8, u8)>) {
    use super::turn::TurnKind;
    let Some(t) = &job.turn else { return };
    // what the post said as it wrote: the machine's own checks, holders and blocks among them
    for note in &posted.notes {
        if let Some(rest) = note.strip_prefix("Swiss: ").filter(|r| r.contains("further than")) {
            scan.hits.push(Hit { kind: HitKind::Machine, toolpath: String::new(), tool: 0, with: rest.to_string(), at: None, line: None, moves: 0, deep: 0.0, lathe: true, mover: String::new() });
        }
    }
    for h in scan.hits.iter_mut() {
        h.lathe = true;
        // (a note that begins with a toolpath's name belongs under that toolpath)
        if let Some((name, rest)) = h.with.split_once(": ").filter(|(n, _)| t.ops.iter().any(|o| o.name == *n)) {
            (h.toolpath, h.with) = (name.to_string(), rest.to_string());
        }
    }
    if t.machine.on {
        scan.checked.push("the lathe itself: chuck, bar, turret, tool holders and travel".into());
    } else {
        scan.skipped.push("The lathe itself (turret, tool holders, travel): turn on Machine > Check the job against this lathe".into());
    }
    let keep = job.hold_clear.max(0.0);
    let bar = t.bar_radius();
    let front = t.face_stock.max(0.0);
    let (jaws, _) = t.chuck_z();
    if bar <= 0.0 || front - jaws <= 0.0 {
        scan.skipped.push("Moves of the program: there is no bar to follow them in".into());
        return;
    }
    // ---- the bar that is left: its outside and its bore, along Z from the jaws to its front ----
    const DZ: f64 = 0.1;
    let n = (((front - jaws) / DZ).ceil() as usize).clamp(1, 200_000);
    let mut outer = vec![bar; n];
    let mut inner = vec![0.0f64; n];
    let cell = |z: f64| -> Option<usize> { (z >= jaws && z < front).then(|| (((z - jaws) / DZ) as usize).min(n - 1)) };
    let lines = crate::gcode::parse::parse_program(&posted.text);
    let out = crate::gcode::lathe::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
    let names: Vec<String> = t.ops.iter().map(|o| format!("( {} )", super::plain(&o.name))).collect();
    let mut owner: Vec<usize> = Vec::with_capacity(posted.text.lines().count() + 1);
    let mut now = usize::MAX;
    for l in posted.text.lines() {
        if let Some(k) = names.iter().position(|name| l.trim() == name || l.trim().ends_with(name.as_str())).or_else(|| headed(l, t.ops.iter().map(|o| o.name.as_str()))) {
            now = k;
        }
        owner.push(now);
    }
    // from which toolpath on the tailstock is in, and the part handed to the other spindle
    let (mut tail, mut handed) = (false, false);
    let state: Vec<(bool, bool)> = t.ops.iter().map(|o| {
        if o.enabled {
            match o.kind {
                TurnKind::TailIn => tail = true,
                TurnKind::TailOut => tail = false,
                TurnKind::SubPickup => handed = true,
                TurnKind::SubReturn | TurnKind::MainSpindle => handed = false,
                _ => {}
            }
        }
        (tail, handed)
    }).collect();
    let centre = (t.tail_body / 2.0).max(0.0);
    let jaw_r = t.jaw_radius();
    // the finished part: its outside and its bore at a place along it, taken over the width of a tool's tip so that
    // a square shoulder is not mistaken for metal the tool is in
    let length = t.length();
    let part = |z: f64| -> Option<(f64, f64)> {
        if z > -0.03 || z < -length + 0.03 {
            return None;
        }
        let near = [z - 0.08, z, z + 0.08].map(|q| q.clamp(-length.max(0.0), 0.0));
        Some((near.iter().map(|q| t.radius(*q)).fold(f64::MAX, f64::min), near.iter().map(|q| t.bore_radius(*q)).fold(0.0, f64::max)))
    };
    let (mut aloft, mut live, mut other) = (false, 0usize, false);
    let add = |hits: &mut Vec<Hit>, kind: HitKind, toolpath: &str, tool: u32, with: &str, at: [f64; 3], line: usize, deep: f64| {
        match hits.iter_mut().find(|h| h.kind == kind && h.toolpath == toolpath && h.tool == tool && h.with == with && h.at.is_some()) {
            Some(h) => {
                h.moves += 1;
                h.deep = h.deep.max(deep);
            }
            None => hits.push(Hit { kind, toolpath: toolpath.to_string(), tool, with: with.to_string(), at: Some(at), line: Some(line), moves: 1, deep, lathe: true, mover: String::new() }),
        }
    };
    for s in out.segments.iter().filter(|s| station.is_none_or(|k| (s.pallet, s.wcs) == k)) {
        if s.mode != crate::gcode::interp::MODE_TURN {
            // a driven tool: its cut is not followed, but its tip is kept out of the chuck's jaws like any other
            live += 1;
            if aloft {
                let k = owner.get(s.line).copied().unwrap_or(usize::MAX);
                let toolpath = t.ops.get(k).map_or("", |o| o.name.as_str());
                for (z, y, x) in [(s.from[0], s.from[1], s.from[2]), (s.to[0], s.to[1], s.to[2])] {
                    if z < jaws + keep - 1e-6 && y.hypot(x) < jaw_r + keep - 1e-6 {
                        add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, "the chuck's jaws", [z, y, x], s.line, jaws + keep - z);
                        break;
                    }
                }
            }
            continue;
        }
        // (the view lays a lathe's Z along its X and the radius along its Z)
        let (z0, x0, z1, x1) = (s.from[0], s.from[2].abs(), s.to[0], s.to[2].abs());
        // where the tool is before its first move is not known: followed from when it is first clear of the bar
        if !aloft {
            aloft = x1 >= bar - 1e-6 || z1 >= front - 1e-6;
            continue;
        }
        let k = owner.get(s.line).copied().unwrap_or(usize::MAX);
        let op = t.ops.get(k);
        if state.get(k).is_some_and(|st| st.1) {
            other = true;
            continue;
        }
        scan.moves += 1;
        let toolpath = op.map_or("", |o| o.name.as_str());
        let kind = op.map(|o| o.kind);
        let axial = matches!(kind, Some(TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream));
        let inside = matches!(kind, Some(TurnKind::BoreRough | TurnKind::BoreFinish | TurnKind::ThreadIn | TurnKind::GrooveIn));
        if matches!(kind, Some(TurnKind::GrooveFace)) {
            continue;
        }
        // (a blade is as wide as it is; a drill fills its hole; everything else cuts at its tip)
        let wide = match kind {
            Some(TurnKind::Groove | TurnKind::PartOff | TurnKind::GrooveIn) => op.map_or(0.0, |o| o.width.max(0.0)) + 0.15,
            _ => 0.15,
        };
        let drill_r = if axial { op.map_or(0.0, |o| o.width / 2.0).max(0.05) } else { 0.0 };
        let rapid = s.kind == MoveKind::Rapid;
        let len = (z1 - z0).hypot(x1 - x0);
        let steps = ((len / (DZ * 0.8)).ceil() as usize).clamp(1, 20_000);
        let mut seen = [false; 4];
        // (where a move first goes into the part, and how deep it goes at its worst)
        let mut gouge: Option<([f64; 3], f64)> = None;
        // (a thread and a knurl are cut below the diameter the drawing gives; parting off is behind the part)
        let shaped = !matches!(kind, Some(TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Knurl | TurnKind::PartOff | TurnKind::GrooveIn));
        // a round-nosed tool is programmed by the point its two edges would meet at, which on a slope or round a
        // corner lies a little inside the outline its nose is cutting: up to 0.42 of the nose's radius
        let nose = op.map_or(0.0, |o| o.nose.max(0.0)) * 0.45 + 0.05;
        for i in 0..=steps {
            let f = i as f64 / steps as f64;
            let (z, x) = (z0 + (z1 - z0) * f, x0 + (x1 - x0) * f);
            let p = [z, 0.0, x];
            // ---- the part itself: a cut that goes inside the finished outline leaves it undersize ----
            if !rapid && shaped {
                if let Some((outside, bore)) = part(z) {
                    let into = if axial {
                        // a drill bigger than the bore that is drawn there, or where the part is drawn solid. (A centre
                        // drill's small hole for the tailstock is not something a drawing shows)
                        if kind == Some(TurnKind::Centre) { 0.0 } else { drill_r - bore }
                    } else if inside {
                        // a boring bar further out than the bore, or where the part has no bore
                        x - bore
                    } else if kind == Some(TurnKind::Groove) {
                        // a grooving blade cuts its whole width, forward of the edge it is set by: anywhere across
                        // it that the part stands higher than the blade's edge, the blade is in the part
                        let wide = op.map_or(0.0, |o| o.width.max(0.0));
                        (0..=8).map(|k| z + 0.08 + (wide - 0.16).max(0.0) * k as f64 / 8.0).filter(|q| *q < -0.03 && *q > -length + 0.03).map(|q| t.radius(q) - x).fold(outside - x, f64::max)
                    } else {
                        outside - x
                    };
                    if into > nose {
                        gouge = Some(match gouge {
                            Some((first, deep)) => (first, deep.max(into)),
                            None => (p, into),
                        });
                    }
                }
            }
            // ---- the chuck's jaws, and the tailstock's centre when it is in ----
            if z < jaws + keep - 1e-6 && x < jaw_r + keep - 1e-6 && !seen[1] {
                seen[1] = true;
                add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, "the chuck's jaws", p, s.line, jaws + keep - z);
            }
            if state.get(k).is_some_and(|st| st.0) && centre > 0.0 && z > -1e-6 && x < centre + keep - 1e-6 && !seen[2] {
                seen[2] = true;
                add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, "the tailstock's centre", p, s.line, centre + keep - x);
            }
            // ---- the bar that is left ----
            if rapid {
                if let Some(c) = cell(z) {
                    let into = if axial {
                        // a drill on the centre line: metal in front of it that its own hole has not reached
                        if inner[c] < drill_r - 0.05 && outer[c] > inner[c] + 0.05 { (drill_r - inner[c]).min(outer[c] - inner[c]) } else { 0.0 }
                    } else if x > inner[c] + 0.05 && x < outer[c] - 0.05 {
                        (outer[c] - x).min(x - inner[c])
                    } else {
                        0.0
                    };
                    if into > 0.0 && !seen[0] {
                        seen[0] = true;
                        add(&mut scan.hits, HitKind::RapidInStock, toolpath, s.tool, "", p, s.line, into);
                    }
                }
                continue;
            }
            // ---- and the cut: what the tool passes at a feed is turned away, all the way round ----
            let (a, b) = (cell((z - wide).max(jaws)), cell((z + wide).min(front - 1e-9)));
            let (Some(a), Some(b)) = (a.or(cell(z)), b.or(cell(z))) else { continue };
            if axial {
                // (and everything in front of the drill's point, which it came through)
                for c in a..n {
                    inner[c] = inner[c].max(drill_r);
                }
            } else if inside {
                for c in a..=b {
                    inner[c] = inner[c].max(x);
                }
            } else {
                // (a facing cut takes off all that is in front of it as well)
                let to = if kind == Some(TurnKind::Face) { n - 1 } else { b };
                for c in a..=to {
                    outer[c] = outer[c].min(x);
                }
            }
        }
        if let Some((first, deep)) = gouge {
            add(&mut scan.hits, HitKind::Gouge, toolpath, s.tool, "", first, s.line, deep);
        }
    }
    scan.checked.push(format!("{} turning moves of the program, rapids too: the tool's tip against the bar as it is turned away, a {} mm bar standing {} mm out of the jaws", scan.moves, super::num(bar * 2.0).trim_end_matches('.'), super::num(((front - jaws) * 10.0).round() / 10.0).trim_end_matches('.')));
    scan.checked.push("the tool's tip against the chuck's jaws, and against the tailstock's centre while it is in".into());
    scan.checked.push("every cut against the finished part's outline and bore: a cut that goes inside them is found".into());
    if t.ops.iter().any(|o| o.enabled && matches!(o.kind, TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Knurl | TurnKind::GrooveIn | TurnKind::Centre)) {
        scan.skipped.push("Threads, knurls, inside grooves and centre holes against the part's outline: they are cut below it on purpose".into());
    }
    if live > 0 {
        scan.checked.push(format!("{} moves with driven tools: the tool's tip against the chuck's jaws", live));
        scan.skipped.push("On moves with driven tools, the bar that is left: their cuts are not followed".into());
    }
    if other {
        scan.skipped.push("Work on the sub-spindle, after the part is handed over".into());
    }
    if t.ops.iter().any(|o| o.enabled && o.kind == TurnKind::GrooveFace) {
        scan.skipped.push("Face grooving: the blade's own shape is not followed".into());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{post, Chain, Clamp, Job, Op, OpKind, Posted};

    fn plate() -> Job {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.geometry.chains.push(Chain { pts: vec![[30.0, 20.0], [70.0, 20.0], [70.0, 40.0], [30.0, 40.0]], closed: true, ..Default::default() });
        j.stock.thickness = 20.0;
        j.stock.side = 5.0;
        j.place();
        j
    }

    /// A program written by hand, for the same job: what a toolpath would not write.
    fn by_hand(j: &Job, moves: &str) -> Posted {
        let _ = j;
        Posted { text: format!("%\nO1000\nT1 M6\nG0 G90 G54 X-20. Y-20. S6000 M3\nG43 H1 Z30.\n{}M30\n%\n", moves), notes: Vec::new(), summary: Vec::new(), gain: None }
    }

    #[test]
    fn a_sound_job_has_no_collisions() {
        let mut j = plate();
        j.ops.push(Op { depth: 1.0, ..Op::new(OpKind::Face) });
        j.ops.push(Op { chains: vec![0], depth: 12.0, step_down: 3.0, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], depth: 8.0, step_down: 2.0, ..Op::new(OpKind::Pocket) });
        let posted = post(&j);
        let scan = scan(&j, &posted);
        assert!(scan.hits.is_empty(), "{:#?}", scan.hits.iter().map(|h| (h.kind, h.toolpath.clone(), h.says())).collect::<Vec<_>>());
        assert!(scan.moves > 50 && scan.checked.len() >= 3, "{} {:?}", scan.moves, scan.checked);
        // with a vise the cuts stay above, and a clamp out of the way: still none
        j.add_vise(false, crate::cam::Jaw::Step);
        j.clamps.push(Clamp { name: "Far clamp".into(), at: [200.0, 200.0], ..Default::default() });
        let scan2 = super::scan(&j, &post(&j));
        assert!(scan2.hits.is_empty(), "{:?}", scan2.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        // switched off, nothing is looked for and it says so
        j.collide.on = false;
        let off = super::scan(&j, &post(&j));
        assert!(off.hits.is_empty() && off.moves == 0 && off.skipped.len() == 1);
    }

    /// Roughing, finishing and drilling a 3D model, and the sample plate: nothing is cried that is not there.
    #[test]
    fn three_d_and_sample_jobs_raise_no_false_alarm() {
        use crate::cam::mesh;
        let mut j = Job { geometry: mesh::geometry(mesh::load("stl", include_bytes!("../../samples/dome.stl")).unwrap()), ..Default::default() };
        j.stock.top = 1.0;
        j.stock.side = 3.0;
        j.place();
        j.ops.push(Op::new(OpKind::Rough));
        j.ops.push(Op::new(OpKind::Surface));
        j.ops.push(Op::new(OpKind::Waterline));
        let posted = post(&j);
        let found = scan(&j, &posted);
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} {}", h.kind, h.toolpath, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
        assert!(found.moves > 500, "{}", found.moves);
        let mut p = Job { geometry: crate::cam::import::load("dxf", include_str!("../../samples/plate.dxf")).unwrap(), ..Default::default() };
        p.place();
        for kind in [OpKind::Face, OpKind::Contour, OpKind::Pocket, OpKind::Drill] {
            p.ops.push(Op::new(kind));
        }
        let found = scan(&p, &post(&p));
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} {}", h.kind, h.toolpath, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
    }

    #[test]
    fn rapids_shanks_and_holders_in_the_stock_are_found() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        // a rapid straight across the middle of the block, 5 mm down in solid stock
        let hand = by_hand(&j, "G0 X50. Y30.\nG0 Z-5.\nG0 X80.\nG0 Z30.\n");
        let found = scan(&j, &hand);
        let rapid: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::RapidInStock).collect();
        assert_eq!(rapid.len(), 1, "{:?}", found.hits);
        assert!(rapid[0].moves >= 2 && (rapid[0].deep - 5.0).abs() < 0.01 && rapid[0].tool == 1, "{:?}", rapid[0]);
        let at = rapid[0].at.unwrap();
        assert!((at[0] - 50.0).abs() < 1e-6 && at[2] < 0.0 && rapid[0].says().contains("at rapid through stock"), "{}", rapid[0].says());
        // the same moves at a feed are a cut, not a collision; and a rapid back along the slot it cut is clear
        let cut = by_hand(&j, "G0 X50. Y30.\nG1 Z-5. F100.\nG1 X80. F300.\nG0 X50.\nG0 Z30.\n");
        assert!(scan(&j, &cut).hits.is_empty(), "{:?}", scan(&j, &cut).hits);
        // deeper than the flutes are long: the shank is in the stock
        j.ops[0].flute_len = 4.0;
        let deep = by_hand(&j, "G0 X50. Y30.\nG1 Z-9. F100.\nG1 X60. F300.\nG0 Z30.\n");
        let found = scan(&j, &deep);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ShankInStock && (h.deep - 5.0).abs() < 0.01), "{:?}", found.hits);
        // a short tool in a wide holder, down a slot only as wide as the cutter: the holder meets the top of the stock
        j.ops[0].flute_len = 0.0;
        j.ops[0].stickout = 6.0;
        j.ops[0].holder_dia = 30.0;
        let found = scan(&j, &deep);
        let holder = found.hits.iter().find(|h| h.kind == HitKind::HolderInStock).expect("the holder");
        assert!((holder.deep - 3.0).abs() < 0.01 && holder.says().starts_with("the holder of T1 runs into the stock"), "{:?}", holder);
        // sticking out far enough, it clears
        j.ops[0].stickout = 12.0;
        assert!(!scan(&j, &deep).hits.iter().any(|h| h.kind == HitKind::HolderInStock));
        // two toolpaths with the same tool, held differently: each is checked as it is held itself
        let mut k = plate();
        k.ops.push(Op { depth: 1.0, ..Op::new(OpKind::Face) });
        k.ops.push(Op { chains: vec![1], depth: 10.0, step_down: 10.0, stickout: 5.0, holder_dia: 60.0, ..Op::new(OpKind::Pocket) });
        let found = scan(&k, &post(&k));
        let holder: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::HolderInStock).collect();
        assert!(holder.len() == 1 && holder[0].toolpath == "Pocket" && holder[0].line.is_some(), "{:?}", found.hits.iter().map(|h| (h.kind, h.toolpath.clone())).collect::<Vec<_>>());
    }

    #[test]
    fn holding_devices_are_found_by_tool_and_holder_and_among_themselves() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // a rapid at 10 mm above the stock, across a clamp that stands 15 mm above it
        let hand = by_hand(&j, "G0 X50. Y-20.\nG0 Z10.\nG0 Y90.\nG0 Z30.\n");
        let found = scan(&j, &hand);
        let hit = found.hits.iter().find(|h| h.kind == HitKind::ToolInHolding).expect("the clamp");
        assert!(hit.with == "Strap" && hit.says().contains("T1 runs into Strap"), "{:?}", hit);
        // at 20 mm it passes over; asked to keep 6 mm away, it no longer does
        let over = by_hand(&j, "G0 X50. Y-20.\nG0 Z20.\nG0 Y90.\nG0 Z30.\n");
        assert!(scan(&j, &over).hits.is_empty());
        j.hold_clear = 6.0;
        assert!(scan(&j, &over).hits.iter().any(|h| h.kind == HitKind::ToolInHolding));
        j.hold_clear = 0.0;
        // the cutter passes beside the clamp, clear of it; its wide holder, lower than the clamp's top, does not
        let beside = by_hand(&j, "G0 X30. Y-20.\nG0 Z8.\nG0 Y90.\nG0 Z30.\n");
        assert!(scan(&j, &beside).hits.is_empty(), "{:?}", scan(&j, &beside).hits);
        j.ops[0].stickout = 4.0;
        j.ops[0].holder_dia = 40.0;
        let found = scan(&j, &beside);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HolderInHolding && h.with == "Strap"), "{:?}", found.hits);
        // two devices in one place, and one typed into the stock
        j.clamps.push(Clamp { name: "Second strap".into(), at: [45.0, 55.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        j.clamps.push(Clamp { name: "Sunk".into(), at: [10.0, 10.0], drop: 5.0, ..Default::default() });
        let found = scan(&j, &over);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HoldingOverlap && h.with.contains("Strap and Second strap")), "{:?}", found.hits);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HoldingInStock && h.with.contains("Sunk")));
        // a toolpath the post left out for running into a device is listed with the rest
        j.clamps.truncate(1);
        j.ops[0].stickout = 0.0;
        j.clamps[0].at = [-10.0, 20.0];
        // (with collisions avoided the contour lifts over the clamp: nothing left to find, and it is said what was done)
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:?}", found.hits);
        assert!(found.avoided.len() == 1 && found.avoided[0].contains("lifts over Strap"), "{:?}", found.avoided);
        // (not avoided, the post leaves the toolpath out, and that is in the list)
        j.collide.avoid = false;
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.toolpath == "Contour" && h.says().contains("left out of the program")), "{:?}", found.hits);
        assert!(found.avoided.is_empty());
    }

    // ---- the lathe ----

    fn shaft() -> Job {
        use crate::cam::turn::TurnJob;
        let mut g = crate::cam::Geometry::default();
        g.chains.push(Chain { pts: vec![[50.0, 0.0], [50.0, 10.0], [30.0, 10.0], [30.0, 7.0], [27.0, 7.0], [27.0, 10.0], [20.0, 10.0], [20.0, 15.0], [0.0, 15.0], [0.0, 0.0]], closed: false, ..Default::default() });
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        j.turn = Some(t);
        j
    }

    /// A lathe program written by hand for the job: what a toolpath would not write.
    fn turned_by_hand(moves: &str) -> Posted {
        Posted { text: format!("%\nO1000\nG28 U0. W0.\nT0101\nG97 S800 M3\nG0 X60. Z5.\n{}G28 U0. W0.\nM30\n%\n", moves), notes: Vec::new(), summary: Vec::new(), gain: None }
    }

    #[test]
    fn a_sound_lathe_job_has_no_collisions() {
        use crate::cam::turn::{TurnKind, TurnOp};
        let mut j = shaft();
        for kind in [TurnKind::Face, TurnKind::Centre, TurnKind::Rough, TurnKind::Finish, TurnKind::Groove, TurnKind::Thread, TurnKind::PartOff] {
            j.turn.as_mut().unwrap().ops.push(TurnOp::new(kind));
        }
        let posted = post(&j);
        let found = scan(&j, &posted);
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} line {:?}: {}", h.kind, h.toolpath, h.line, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
        assert!(found.moves > 40 && found.checked.iter().any(|c| c.contains("turning moves")), "{} {:?}", found.moves, found.checked);
        // boring a bush, after drilling it: none there either
        let mut g = crate::cam::Geometry::default();
        g.chains.push(Chain { pts: vec![[30.0, 20.0], [0.0, 20.0], [0.0, 6.0], [10.0, 6.0], [10.0, 10.0], [30.0, 10.0]], closed: true, ..Default::default() });
        let mut b = Job { geometry: g, ..Default::default() };
        let mut t = crate::cam::turn::TurnJob::default();
        t.rebuild(&b.geometry);
        b.turn = Some(t);
        for kind in [TurnKind::Face, TurnKind::Drill, TurnKind::BoreRough, TurnKind::BoreFinish, TurnKind::Rough, TurnKind::Finish] {
            let mut op = TurnOp::new(kind);
            if kind == TurnKind::Drill {
                op.width = 10.0;
            }
            b.turn.as_mut().unwrap().ops.push(op);
        }
        let found = scan(&b, &post(&b));
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} line {:?}: {}", h.kind, h.toolpath, h.line, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
    }

    #[test]
    fn rapids_into_the_bar_the_jaws_and_the_centre_are_found_on_a_lathe() {
        use crate::cam::turn::{TurnKind, TurnOp};
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops.push(TurnOp::new(TurnKind::Rough));
        let bar = j.turn.as_ref().unwrap().bar_radius();
        // a rapid in to a 20 mm diameter, 10 mm back from the face, in solid bar
        let hand = turned_by_hand("G0 Z-10.\nG0 X20.\nG0 X60.\n");
        let found = scan(&j, &hand);
        let rapid: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::RapidInStock).collect();
        assert_eq!(rapid.len(), 1, "{:?}", found.hits);
        assert!(rapid[0].lathe && rapid[0].deep > 1.0 && rapid[0].deep <= bar, "{:?}", rapid[0]);
        // (said as a lathe says it: a diameter and a Z, no Y)
        assert!(rapid[0].says().contains("first at X") && rapid[0].says().contains(" Z-10") && !rapid[0].says().contains(" Y"), "{}", rapid[0].says());
        // the same at a feed is a cut; and a rapid back out the way it came, and along over what was turned, is clear
        let cut = turned_by_hand("G0 Z-10.\nG1 X20. F0.1\nG0 X60.\nG0 Z2.\nG0 X24.\nG1 Z-9.8 F0.2\nG0 X26.\nG0 Z2.\n");
        assert!(scan(&j, &cut).hits.is_empty(), "{:?}", scan(&j, &cut).hits);
        // in front of the bar there is nothing to hit, however near the centre line
        let clear = turned_by_hand("G0 Z3.\nG0 X0.\nG0 X60.\n");
        assert!(scan(&j, &clear).hits.is_empty());
        // a cut along the part at 16 mm diameter, where the finished part is 20: 2 mm inside its outline
        let deep = turned_by_hand("( ROUGH TURN )\nG0 X16. Z2.\nG1 Z-15. F0.2\nG0 X60.\nG0 Z2.\n");
        let found = scan(&j, &deep);
        let gouge = found.hits.iter().find(|h| h.kind == HitKind::Gouge).expect("the cut into the part");
        assert!(gouge.toolpath == "Rough turn" && gouge.at.is_some() && gouge.deep > 1.5 && gouge.deep < 2.6, "{:?}", gouge);
        assert!(gouge.says().contains("cuts into the part's outline") && gouge.says().contains("first at X16"), "{}", gouge.says());
        // a hole drilled up a part that is drawn solid: the drawing has metal there
        {
            let mut solid = shaft();
            solid.turn.as_mut().unwrap().ops.push(TurnOp { width: 8.0, ..TurnOp::new(TurnKind::Drill) });
            let found = scan(&solid, &post(&solid));
            let hole = found.hits.iter().find(|h| h.kind == HitKind::Gouge).expect("the hole");
            assert!(hole.toolpath == "Drill" && (hole.deep - 4.0).abs() < 0.01 && hole.says().contains("the drawing has metal there"), "{:?} {}", hole, hole.says());
        }
        // a grooving blade set where the part has no groove as wide as it is: its tip is in the groove that is
        // drawn, and the rest of its width is in the part beside it
        {
            use crate::cam::turn::TurnOp as Op2;
            let mut g = shaft();
            g.turn.as_mut().unwrap().ops.push(Op2 { width: 3.0, ..Op2::new(TurnKind::Groove) });
            // (the drawing's groove is 3 mm wide, 14 dia, 20 to 23 mm back from the face: the blade belongs at Z-23)
            let right = turned_by_hand("( GROOVE )\nG0 Z-23.\nG0 X34.\nG1 X14. F0.05\nG0 X60.\n");
            assert!(!scan(&g, &right).hits.iter().any(|h| h.kind == HitKind::Gouge), "{:?}", scan(&g, &right).hits);
            // set 1.5 mm too far forward, half the blade is in the 20 dia in front of the groove
            let off = turned_by_hand("( GROOVE )\nG0 Z-21.5\nG0 X34.\nG1 X14. F0.05\nG0 X60.\n");
            let found = scan(&g, &off);
            assert!(found.hits.iter().any(|h| h.kind == HitKind::Gouge && h.toolpath == "Groove" && h.deep > 2.5), "{:?}", found.hits);
        }
        // just outside it, nothing
        let fine = turned_by_hand("( ROUGH TURN )\nG0 X20.2 Z2.\nG1 Z-15. F0.2\nG0 X60.\nG0 Z2.\n");
        assert!(!scan(&j, &fine).hits.iter().any(|h| h.kind == HitKind::Gouge), "{:?}", scan(&j, &fine).hits);
        // right back at the chuck: the jaws
        let (jaws, _) = j.turn.as_ref().unwrap().chuck_z();
        let back = turned_by_hand(&format!("G0 X{:.1}\nG0 Z{:.1}\nG0 Z5.\n", bar * 2.0 + 2.0, jaws - 3.0));
        let found = scan(&j, &back);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "the chuck's jaws"), "{:?}", found.hits);
        // a job whose bar is let out too little: avoided, roughing and finishing stop short of the jaws and say so
        {
            let mut short = shaft();
            let t = short.turn.as_mut().unwrap();
            t.ops.push(TurnOp::new(TurnKind::Rough));
            t.ops.push(TurnOp::new(TurnKind::Finish));
            t.machine.stick_out = t.length() * 0.6;
            let posted = post(&short);
            let found = scan(&short, &posted);
            assert!(!found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
            assert!(found.avoided.len() == 2 && found.avoided.iter().all(|a| a.contains("to keep clear of the chuck's jaws")), "{:?}", found.avoided);
            // not avoided: they run into the jaws, as before
            short.collide.avoid = false;
            let found = scan(&short, &post(&short));
            assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "the chuck's jaws"), "{:?}", found.hits);
        }
        // with the tailstock in, a tool taken to the centre line in front of the face meets its centre
        let t = j.turn.as_mut().unwrap();
        t.tail_body = 20.0;
        t.ops.insert(0, TurnOp::new(TurnKind::TailIn));
        let name = t.ops[1].name.to_uppercase();
        let hand = turned_by_hand(&format!("( {} )\nG0 Z1.\nG0 X4.\nG0 X60.\n", name));
        let found = scan(&j, &hand);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "the tailstock's centre" && h.toolpath == j.turn.as_ref().unwrap().ops[1].name), "{:?}", found.hits);
        // a drill sent at rapid into the face
        let t = j.turn.as_mut().unwrap();
        t.ops.clear();
        t.ops.push(TurnOp { width: 8.0, ..TurnOp::new(TurnKind::Drill) });
        let name = t.ops[0].name.to_uppercase();
        let hand = turned_by_hand(&format!("( {} )\nG0 X0.\nG0 Z-5.\nG0 Z5.\n", name));
        let found = scan(&j, &hand);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::RapidInStock && h.toolpath == j.turn.as_ref().unwrap().ops[0].name), "{:?}", found.hits);
        // drilled at a feed first, the rapid back down its own hole is clear
        let hand = turned_by_hand(&format!("( {} )\nG0 X0.\nG1 Z-12. F0.1\nG0 Z2.\nG0 Z-11.\nG0 Z5.\n", name));
        // (the hole itself is in a part drawn solid, which is another matter: no rapid goes through metal)
        assert!(!scan(&j, &hand).hits.iter().any(|h| h.kind == HitKind::RapidInStock), "{:?}", scan(&j, &hand).hits);
    }

    // ---- machines that cut right through: wire EDM, plasma, laser, waterjet ----

    #[test]
    fn a_wire_machine_keeps_its_wire_off_what_holds_the_stock() {
        use crate::cam::wire::WireJob;
        let mut j = plate();
        j.wire = Some(WireJob::default());
        // the outside of the plate and the window in it, three passes each: a sound job, wire cut between the two
        j.ops.push(Op { chains: vec![0], wire_passes: 3, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], wire_passes: 2, ..Op::new(OpKind::Contour) });
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        assert!(found.moves > 20 && found.checked.iter().any(|c| c.contains("the wire")), "{} {:?}", found.moves, found.checked);
        // a clamp lying across the edge the wire runs round: the wire would cut into it
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // avoided: a wire cannot lift over, so that outline is not cut; the window in the plate still is
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        assert!(found.avoided.len() == 1 && found.avoided[0].starts_with("Contour: an outline is not cut, to keep clear of Strap"), "{:?}", found.avoided);
        assert!(posted.summary[0].is_none() && posted.summary[1].is_some(), "{:?}", posted.summary);
        // not avoided, it is cut, and found
        j.collide.avoid = false;
        let found = scan(&j, &post(&j));
        let hit = found.hits.iter().find(|h| h.kind == HitKind::ToolInHolding).expect("the clamp");
        assert!(hit.with == "Strap" && hit.says().starts_with("the wire runs into Strap") && hit.toolpath == "Contour", "{:?} {}", hit, hit.says());
        // beside the stock and below its top, it is in the wire's way all the same: the wire runs from above to below
        j.clamps[0] = Clamp { name: "Side".into(), at: [106.0, 20.0], size: [20.0, 20.0], height: -5.0, drop: 15.0, ..Default::default() };
        assert!(scan(&j, &post(&j)).hits.is_empty(), "{:?}", scan(&j, &post(&j)).hits);
        j.clamps[0].at[0] = 100.5;
        j.hold_clear = 2.0;
        assert!(scan(&j, &post(&j)).hits.iter().any(|h| h.with == "Side"));
        j.hold_clear = 0.0;
        j.clamps.clear();
        // a rapid over the stock with the wire still threaded
        let w = j.wire.clone().unwrap();
        let hand = Posted { text: format!("%\nO1000\n( WIRE EDM )\nG0 G90 X-10. Y-10.\n{}\nG1 X20. Y20. F5.\nG0 X60. Y30.\n{}\nG0 X80. Y40.\nM30\n%\n", w.thread, w.cut), notes: Vec::new(), summary: Vec::new(), gain: None };
        let found = scan(&j, &hand);
        let rapid: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::ThreadedRapid).collect();
        assert!(rapid.len() == 1 && rapid[0].moves == 1 && rapid[0].says().contains("wire still threaded"), "{:?}", found.hits);
    }

    #[test]
    fn a_torch_keeps_off_clamps_and_may_cut_over_a_fixture() {
        use crate::cam::torch::{TorchJob, TorchKind};
        let mut j = plate();
        j.torch = Some(TorchJob::new(TorchKind::Plasma));
        j.ops.push(Op { chains: vec![0], ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], ..Op::new(OpKind::Contour) });
        let found = scan(&j, &post(&j));
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        assert!(found.moves > 8 && found.checked.iter().any(|c| c.contains("plasma head")), "{:?}", found.checked);
        // a clamp on the sheet where the cut goes
        j.clamps.push(Clamp { name: "Hold-down".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // avoided: the cut is parted at the clamp, the head lifts over it, and nothing is left to find
        let whole = post(&Job { clamps: Vec::new(), ..j.clone() });
        let parted = post(&j);
        let found = scan(&j, &parted);
        assert!(found.hits.is_empty(), "{:?}", found.hits.iter().map(|h| (h.line, h.says())).collect::<Vec<_>>());
        assert!(found.avoided.iter().any(|a| a.contains("the cut is parted, to keep clear of Hold-down")), "{:?}", found.avoided);
        // (a little less is cut than without the clamp: the bridge; and the torch is lit once more)
        let (cut_whole, cut_parted) = (whole.summary[0].unwrap().0, parted.summary[0].unwrap().0);
        assert!(cut_parted < cut_whole - 15.0 && cut_parted > cut_whole - 60.0, "{} {}", cut_whole, cut_parted);
        // not avoided, it is cut across, and found
        j.collide.avoid = false;
        let found = scan(&j, &post(&j));
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "Hold-down" && h.says().starts_with("the plasma head runs into Hold-down")), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        // a board under the sheet is cut over without a word
        j.clamps.clear();
        j.add_fixture_plate(None, 18.0);
        assert!(scan(&j, &post(&j)).hits.is_empty(), "{:?}", scan(&j, &post(&j)).hits);
        // the same for a laser and a waterjet, each named as itself
        j.clamps.push(Clamp { name: "Hold-down".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        for (kind, name) in [(TorchKind::Laser, "the laser head"), (TorchKind::Waterjet, "the waterjet head")] {
            j.torch = Some(TorchJob::new(kind));
            let found = scan(&j, &post(&j));
            assert!(found.hits.iter().any(|h| h.says().starts_with(&format!("{} runs into Hold-down", name))), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        }
    }

    #[test]
    fn a_leaning_tool_is_followed_along_its_length() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // the tip well clear of the clamp, 30 mm above the stock and beside it; leant over, the tool's length reaches it
        let upright = by_hand(&j, "G0 X50. Y30. Z30.\nG1 X50. Y40. Z20. F300.\nG0 Z40.\n");
        assert!(scan(&j, &upright).hits.is_empty(), "{:?}", scan(&j, &upright).hits);
        let tip_in = by_hand(&j, "G0 X50. Y30. Z30.\nG1 X50. Y60. Z5. A2. F300.\nG0 Z40. A0.\n");
        let found = scan(&j, &tip_in);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "Strap"), "{:?}", found.hits);
        assert!(found.checked.iter().any(|c| c.contains("tilted")), "{:?}", found.checked);
        // far from the clamp, leaning or not, nothing
        let away = by_hand(&j, "G0 X10. Y10. Z30.\nG1 X10. Y12. Z20. A20. F300.\nG0 Z40. A0.\n");
        assert!(!scan(&j, &away).hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:?}", scan(&j, &away).hits);
    }
}
