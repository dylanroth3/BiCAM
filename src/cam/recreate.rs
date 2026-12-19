//! A CAM job made again from a finished program. The program is followed as it
//! would run: the stock it must have been cut from is worked out from where it
//! cuts, that stock is cut away move by move, and what is left is the model.
//! The toolpaths found in the program (see `gcode::detect`) become the job's
//! own, each with the tool, speed, feeds and depths the program runs it at.
//!
//! What comes back is a likeness, not the job the program was posted from: the
//! model's walls are traced along the cutters' outlines where the cutters are
//! flat and are as fine as a grid where they are not, flat toolpaths are kept as the
//! very lines the tool followed, and nothing can be known of what the program
//! does not cut.

use super::mesh::Mesh;
use super::{Chain, Hole, Job, Op, OpKind, Side};
use crate::gcode::detect::{self, FoundPath};
use crate::gcode::interp::{MoveKind, MODE_MILL};
use crate::gcode::Analysis;
use crate::stock::ToolKind;

/// What recreating a job found, besides the job.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Recreated {
    pub job: Job,
    /// For each toolpath of the job: how far the program cuts in it, and over how many lines.
    pub summary: Vec<Option<(f64, usize)>>,
    /// Things the user should know of how it was done.
    pub notes: Vec<String>,
    /// For a program that works on more than one work offset or pallet: which of them each setup of the job
    /// was made from, in the order of the setups. Empty for a program that works on one.
    pub stations: Vec<Station>,
}

/// Whether a note tells of something to set, or of work that was not made again, as against how the program
/// was read. The box at the head of the list keeps these in view and folds the rest away under Notes. A new
/// note of that kind needs its words here, or it is folded away with the rest.
pub fn needs_a_look(note: &str) -> bool {
    const TELLS: [&str; 8] = ["not made again", "could be made again", "not given a size", "cannot be told", "too many to make a setup", "only roughly the program's", "does not say how wide", "left out"];
    // (material left out of the model on purpose is how the model is made, not something lost)
    TELLS.iter().any(|t| note.contains(t)) && !note.contains("is left out of the model")
}

/// One place a program works at: a pallet, and a work offset on it. Its moves make one part.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Station {
    /// The pallet and the work offset, as the program's moves have them (see `Segment`).
    pub pallet: u8,
    pub wcs: u8,
    /// For each toolpath of its setup: how far the program cuts in it, and over how many lines.
    pub summary: Vec<Option<(f64, usize)>>,
}

/// The stock as heights on a grid, cut by the program.
struct Field {
    lo: [f64; 2],
    cell: f64,
    nx: usize,
    ny: usize,
    z: Vec<f64>,
}

impl Field {
    fn cut(&mut self, p: [f64; 3], r: f64, ball: bool) {
        let span = |v: f64, o: f64, n: usize| {
            let a = (((v - r - o) / self.cell).floor().max(0.0)) as usize;
            let b = (((v + r - o) / self.cell).ceil().max(0.0) as usize).min(n);
            a.min(n)..b
        };
        for j in span(p[1], self.lo[1], self.ny) {
            for i in span(p[0], self.lo[0], self.nx) {
                let (x, y) = (self.lo[0] + (i as f64 + 0.5) * self.cell, self.lo[1] + (j as f64 + 0.5) * self.cell);
                let d2 = (x - p[0]).powi(2) + (y - p[1]).powi(2);
                if d2 > r * r {
                    continue;
                }
                // a ball cuts a hollow as round as itself; anything else cuts flat
                let z = if ball { p[2] + r - (r * r - d2).max(0.0).sqrt() } else { p[2] };
                let c = &mut self.z[j * self.nx + i];
                if z < *c {
                    *c = z;
                }
            }
        }
    }
}

/// Make a CAM job again from a program: its model, cut from the stock by the program's own moves, and its
/// toolpaths. `None` for a program that cuts nothing.
pub fn from_program(text: &str, a: &Analysis, name: &str) -> Option<Recreated> {
    let found = detect::detect(text, a);
    // (a program that goes a hundred metres from its zero has a slip in it: no part is that big, and the stock
    // it would need cannot be worked on. The checker says which number it is)
    if a.segments.iter().any(|s| s.from.iter().chain(&s.to).any(|v| !v.is_finite() || v.abs() > super::FURTHEST)) {
        return None;
    }
    // what kind of machine it is for, which is how it is made again
    let how = if found.paths.iter().any(|p| p.kind == "Turning") {
        Made::Lathe
    } else if let Some(machine) = through_machine(text) {
        Made::Through(machine)
    } else if found.paths.is_empty() || found.paths.iter().any(|p| p.kind == "Wire cut") {
        return None;
    } else {
        Made::Mill
    };
    // Where it works: a program that cuts on more than one work offset, or on more than one pallet, cuts more
    // than one part (or, on a lathe, one part at more than one holding of it). Followed as one, they would
    // come back laid over each other as a single part that was never made: each is made again by itself.
    let mut keys: Vec<(u8, u8)> = Vec::new();
    for s in a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && (how != Made::Mill || s.mode == MODE_MILL)) {
        if !keys.contains(&(s.pallet, s.wcs)) {
            keys.push((s.pallet, s.wcs));
        }
    }
    // (a setup for each, up to a dozen: a program that works its way round a tombstone on thirty offsets is
    // followed as one, and said to be)
    if (2..=12).contains(&keys.len()) {
        return several(text, a, name, &keys, how);
    }
    let mut made = how.make(text, a, name, &found)?;
    if keys.len() > 12 {
        made.notes.insert(0, format!("The program works on {} work offsets or pallets, too many to make a setup of each: it is followed as if it were all one part, so what comes back is every part laid over the others", keys.len()));
    }
    Some(made)
}

/// The kind of machine a program is for, and so the way a job is made again from it.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Made {
    Mill,
    Through(Through),
    Lathe,
}

impl Made {
    /// The job, from the moves of one part.
    fn make(self, text: &str, a: &Analysis, name: &str, found: &detect::Detected) -> Option<Recreated> {
        match self {
            Made::Mill => mill(text, a, name, found),
            Made::Through(machine) => through(text, a, name, found, machine),
            Made::Lathe => lathe(text, a, name, found),
        }
    }
}

/// A program that works on more than one work offset, or on more than one pallet: each of those is a part of
/// its own, made again from the moves made on it alone, and each becomes a setup of the job with its own
/// toolpaths, on its own work offset. A job has one drawing or model, so the parts are kept in it side by
/// side, moved apart along X; each setup has its own part of it alone (see `Placement::only`), with its own
/// stock and its zero on its own part, which puts its toolpaths where the program has them. A lathe job's
/// setups each have their own profile and turning work.
fn several(text: &str, a: &Analysis, name: &str, keys: &[(u8, u8)], how: Made) -> Option<Recreated> {
    use super::{OriginXY, Placement, SetupData, ZeroZ};
    use crate::gcode::interp::wcs_name;
    let (pallets, offsets) = (keys.iter().any(|k| k.0 != keys[0].0), keys.iter().any(|k| k.1 != keys[0].1));
    let called = |k: &(u8, u8)| match (pallets, offsets) {
        (true, true) => format!("Pallet {}, {}", k.0, wcs_name(k.1)),
        (true, false) => format!("Pallet {}", k.0),
        _ => wcs_name(k.1),
    };
    // ---- each part by itself: the program as if only the moves on it were made ----
    let mut parts: Vec<((u8, u8), Recreated)> = Vec::new();
    let mut none: Vec<String> = Vec::new();
    for k in keys {
        let only = Analysis { lines: a.lines.clone(), segments: a.segments.iter().filter(|s| (s.pallet, s.wcs) == *k).cloned().collect(), snapshots: a.snapshots.clone(), stats: a.stats.clone(), diagnostics: Vec::new() };
        let found = detect::detect(text, &only);
        match how.make(text, &only, name, &found) {
            Some(r) => parts.push((*k, r)),
            None => none.push(called(k)),
        }
    }
    if parts.is_empty() {
        return None;
    }
    // ---- side by side: the first where its own zero has it, each one after moved along X to stand clear of
    // the one before (by a round number, a fifth of the widest part or more); and a milled part up or down
    // too, to bring its top level with the first one's ----
    // (how far along X a part reaches: what is left of it, and as far as its cutters go round it, so that no
    // toolpath of one part runs over another)
    let span = |r: &Recreated| -> Option<(f64, f64, f64)> {
        let g = r.job.source.as_ref().unwrap_or(&r.job.geometry);
        let (mut a, mut b, top) = match r.job.stock_box {
            Some((lo, hi)) => (lo[0], hi[0], hi[2]),
            None => {
                let (lo, hi) = g.bounds()?;
                (lo[0], hi[0], 0.0)
            }
        };
        for o in &r.job.ops {
            for c in o.chains.iter().filter_map(|c| g.chains.get(*c)) {
                if let Some((l, h)) = c.bounds() {
                    a = a.min(l[0] - o.diameter / 2.0);
                    b = b.max(h[0] + o.diameter / 2.0);
                }
            }
        }
        Some((a, b, top))
    };
    let widest = parts.iter().filter_map(|p| span(&p.1)).map(|s| s.1 - s.0).fold(0.0, f64::max);
    let gap = (widest / 5.0).clamp(10.0, 100.0);
    let level = parts.first().and_then(|p| span(&p.1)).map_or(0.0, |s| s.2);
    // (what the whole job has is the first part's: the machine it is for and how that is set, its stock's allowances)
    let mut job = parts[0].1.job.clone();
    job.name = name.to_string();
    let mut all = super::Geometry::default();
    let mut model = Mesh::default();
    let mut setups: Vec<SetupData> = Vec::new();
    let mut stations: Vec<Station> = Vec::new();
    let (mut own, mut shared): (Vec<String>, Vec<String>) = (Vec::new(), Vec::new());
    let mut moved: Vec<String> = Vec::new();
    let mut edge = f64::MIN;
    let first_lead = job.torch.as_ref().map(|t| t.lead);
    for (n, (k, r)) in parts.into_iter().enumerate() {
        let Some((lo, hi, top)) = span(&r) else { continue };
        let by = [if n == 0 || edge == f64::MIN { 0.0 } else { ((edge + gap - lo) / 5.0).ceil() * 5.0 }, 0.0, if how == Made::Mill { level - top } else { 0.0 }];
        edge = hi + by[0];
        let src = r.job.source.clone().unwrap_or_else(|| r.job.geometry.clone());
        let base = all.chains.len();
        all.chains.extend(src.chains.iter().map(|c| Chain { pts: c.pts.iter().map(|p| [p[0] + by[0], p[1]]).collect(), closed: c.closed }));
        all.holes.extend(src.holes.iter().map(|h| Hole { at: [h.at[0] + by[0], h.at[1]], diameter: h.diameter, chain: h.chain.map(|c| c + base) }));
        if let Some(m) = &src.model {
            model.tris.extend(m.transformed([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], by).tris);
        }
        // its toolpaths: on its own outlines, which now come after the outlines of the parts before it
        let mut ops = r.job.ops;
        for o in &mut ops {
            for c in &mut o.chains {
                *c += base;
            }
            // (a sheet's toolpaths take the machine's lead-in where they give none: the machine is set as
            // the first part has it, so a part led into from another distance says so in its own toolpaths)
            if let (Some(first), Some(t)) = (first_lead, r.job.torch.as_ref()) {
                if o.lead <= 0.0 && o.side != Side::On && (t.lead - first).abs() > 0.05 {
                    o.lead = t.lead;
                }
            }
        }
        // (a setup posts on G54 to G59: an offset beyond those is given the first of them still free)
        let wcs = if k.1 <= 5 { 54 + k.1 as u32 } else { (54..=59u32).find(|w| !keys.iter().any(|q| q.1 <= 5 && 54 + q.1 as u32 == *w) && !setups.iter().any(|s| s.wcs == *w)).unwrap_or(59) };
        // (the setup has its own part alone: what is inside the stretch of X the part and its cutters reach over,
        // and half the gap either side of it)
        let only = Some(([lo + by[0] - gap / 2.0, -super::FURTHEST * 10.0], [hi + by[0] + gap / 2.0, super::FURTHEST * 10.0]));
        // (a lathe's zero is on its own part whichever way the drawing lies: the profile is taken from the part)
        let placement = Placement { origin: if by[0] == 0.0 || how == Made::Lathe { OriginXY::AsDrawn } else { OriginXY::Picked }, zero: if by[2] == 0.0 { ZeroZ::AsDrawn } else { ZeroZ::Picked }, picked_xy: by, picked_z: by, only, ..Default::default() };
        setups.push(SetupData { name: called(&k), placement, wcs, program: 1000 + n as u32, ops, clamps: Vec::new(), lines: Vec::new(), held_at: None, turn: r.job.turn });
        stations.push(Station { pallet: k.0, wcs: k.1, summary: r.summary });
        if by[0] != 0.0 {
            moved.push(format!("{} by {} mm", called(&k), super::num(by[0]).trim_end_matches('.')));
        }
        job.clearance = if n == 0 { r.job.clearance } else { job.clearance.max(r.job.clearance) };
        // what is said of one part is said under its name; what is said of the program, once
        for note in r.notes {
            if note.starts_with("The stock is taken") || note.starts_with("The bar is taken") {
                own.push(format!("{}: {}", called(&k), note));
            } else if !shared.contains(&note) {
                shared.push(note);
            }
        }
    }
    if setups.is_empty() || (how == Made::Mill && model.tris.is_empty()) {
        return None;
    }
    let solid = !model.tris.is_empty();
    all.model = solid.then_some(model);
    job.source = Some(all.clone());
    job.geometry = all;
    let first = setups[0].clone();
    job.setup_name = first.name;
    job.placement = first.placement;
    job.wcs = first.wcs;
    job.program = first.program;
    job.ops = first.ops;
    job.turn = first.turn;
    job.setups = setups;
    job.active = 0;
    job.place();
    let what = match (pallets, offsets) {
        (true, true) => "pallets and work offsets",
        (true, false) => "pallets",
        _ => "work offsets",
    };
    let names: Vec<String> = job.setups.iter().map(|s| s.name.clone()).collect();
    let mut notes = vec![format!(
        "The program works on {} {}, which is {} parts{}: each is made again as a setup of its own ({}), from the moves made on it alone. Pick a setup {} to see its toolpaths; the viewer shows that setup's part and its moves. The parts are kept side by side in one {}{}, and each setup has its own part of it alone{}",
        job.setups.len(),
        what,
        job.setups.len(),
        if how == Made::Lathe { " (or the two ends of one part, held a second time or taken over by a sub-spindle)" } else { "" },
        names.join(", "),
        if how == Made::Lathe { "under Setups" } else { "in the tree" },
        if solid { "model" } else { "drawing" },
        if moved.is_empty() { String::new() } else { format!(" ({} along X from where the program has it)", moved.join(", ")) },
        if how == Made::Lathe { ", with its own bar, profile and toolpaths" } else { ", with its own stock and its zero where the program has it" }
    )];
    notes.push(format!("Each setup posts as a program of its own{}: the opened program, which does them together, is kept as it was", if pallets { ", without the pallet changes between them" } else { "" }));
    if !none.is_empty() {
        notes.push(format!("Nothing could be made again from the moves on {}", none.join(", ")));
    }
    notes.extend(own);
    notes.extend(shared);
    let summary = stations.first().map(|s| s.summary.clone()).unwrap_or_default();
    Some(Recreated { job, summary, notes, stations })
}

/// A milling job made again from the moves of one part (see [`from_program`]).
fn mill(text: &str, a: &Analysis, name: &str, found: &detect::Detected) -> Option<Recreated> {
    let mut notes = Vec::new();
    let hints = crate::stock::guess_tools(&a.lines, text);
    let size = |p: &FoundPath| p.diameter.or_else(|| hints.get(&p.tool).map(|h| h.diameter)).filter(|d| *d > 0.0);
    if found.paths.iter().any(|p| size(p).is_none()) {
        notes.push("Some tools are not given a size in the program: they are taken as 6 mm. Set their real diameters in the toolpaths, and the model will be nearer the truth".into());
    }
    let dia = |p: &FoundPath| size(p).unwrap_or(6.0);
    let ball = |p: &FoundPath| hints.get(&p.tool).is_some_and(|h| h.kind == ToolKind::Ball);
    // ---- the stock: as wide as the program cuts and its cutters reach, from its highest cut down to its deepest ----
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for p in &found.paths {
        let r = dia(p) / 2.0;
        for k in 0..2 {
            lo[k] = lo[k].min(p.lo[k] - r);
            hi[k] = hi[k].max(p.hi[k] + r);
        }
    }
    if !(hi[0] - lo[0] > 0.1 && hi[1] - lo[1] > 0.1) {
        return None;
    }
    let milled = found.paths.iter().filter(|p| p.kind != "Drilling").filter_map(|p| p.deepest).fold(f64::MAX, f64::min);
    let drilled = found.paths.iter().filter(|p| p.kind == "Drilling").filter_map(|p| p.deepest).fold(f64::MAX, f64::min);
    // the top of the stock: Z0, as programs are nearly always set, where the program cuts below it and travels
    // above it; otherwise (zero at the bottom of the part, say) the highest level anything is milled at
    let over = a.segments.iter().filter(|s| s.kind == MoveKind::Rapid).map(|s| s.from[2].max(s.to[2])).fold(f64::MIN, f64::max);
    let top = if milled.min(drilled) < -1e-9 && over > 0.0 { 0.0 } else { found.paths.iter().filter(|p| p.kind != "Drilling").filter_map(|p| p.highest).fold(f64::MIN, f64::max).max(found.paths.iter().filter_map(|p| p.highest).fold(f64::MIN, f64::max).min(over)) };
    // (the part is as thick as its deepest milling cut, which an outline cut round it usually is; holes drilled
    // deeper than that go through. With nothing milled, it is as thick as the holes are deep)
    let bottom = if milled.is_finite() && milled < f64::MAX { milled } else { drilled };
    if !(top.is_finite() && bottom.is_finite() && top - bottom > 0.01) {
        return None;
    }
    notes.push(format!("The stock is taken to be {:.1} x {:.1} x {:.1} mm, with its top at Z{}: as wide as the program cuts, and as thick as its deepest milling cut. What the program does not cut cannot be known", hi[0] - lo[0], hi[1] - lo[1], top - bottom, super::num(top).trim_end_matches('.')));
    // ---- the cut: the stock as heights on a grid, lowered wherever a cutter passes at a feed ----
    let cell = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / 220.0).max(0.2);
    let (nx, ny) = (((hi[0] - lo[0]) / cell).ceil() as usize + 1, ((hi[1] - lo[1]) / cell).ceil() as usize + 1);
    let mut field = Field { lo, cell, nx, ny, z: vec![top; nx * ny] };
    let which = |line: usize| found.paths.iter().find(|p| line >= p.from_line && line <= p.to_line);
    // while it is at it: where each drill went down, and the line each flat toolpath followed at its deepest
    let mut holes: Vec<Hole> = Vec::new();
    // (which holes each drilling toolpath goes to: it is given those, and no others)
    let mut holes_of: Vec<Vec<usize>> = vec![Vec::new(); found.paths.len()];
    let mut lines: Vec<Vec<Vec<[f64; 2]>>> = vec![Vec::new(); found.paths.len()];
    // and every cut as the round cutter's sweep at a height, for a model with true radii: (tip, from, to, radius, exact)
    let mut sweeps: Vec<(f64, [f64; 2], [f64; 2], f64, bool)> = Vec::new();
    let mut flat_only = true;
    for s in &a.segments {
        if s.kind == MoveKind::Rapid || s.mode != MODE_MILL {
            continue;
        }
        let Some(k) = found.paths.iter().position(|p| s.line >= p.from_line && s.line <= p.to_line) else { continue };
        let path = &found.paths[k];
        let (r, round) = (dia(path) / 2.0, ball(path));
        let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
        let steps = ((len / (cell * 0.7)).ceil() as usize).clamp(1, 20_000);
        for i in 0..=steps {
            let t = i as f64 / steps as f64;
            field.cut([0, 1, 2].map(|q| s.from[q] + (s.to[q] - s.from[q]) * t), r, round);
        }
        let flat = (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]);
        flat_only &= !round && path.kind != "3D milling";
        let fall = (s.to[2] - s.from[2]).abs();
        if flat < 1e-6 || fall < 1e-6 {
            // straight down, or level: the cutter's whole sweep, at its lowest
            sweeps.push((s.from[2].min(s.to[2]), [s.from[0], s.from[1]], [s.to[0], s.to[1]], r, true));
        } else {
            // a ramp: in pieces, each taken no deeper than its higher end
            let n = 12;
            for i in 0..n {
                let (t0, t1) = (i as f64 / n as f64, (i + 1) as f64 / n as f64);
                let at = |t: f64| [0, 1, 2].map(|q| s.from[q] + (s.to[q] - s.from[q]) * t);
                let (p0, p1) = (at(t0), at(t1));
                sweeps.push((p0[2].max(p1[2]), [p0[0], p0[1]], [p1[0], p1[1]], r, false));
            }
        }
        if path.kind == "Drilling" {
            if flat < 1e-6 && s.to[2] < s.from[2] {
                // (the same place drilled by the same size of tool is one hole, however many times it is gone down)
                let at = holes.iter().position(|h| (h.at[0] - s.to[0]).hypot(h.at[1] - s.to[1]) < 1e-3 && (h.diameter - dia(path)).abs() < 1e-6).unwrap_or_else(|| {
                    holes.push(Hole { at: [s.to[0], s.to[1]], diameter: dia(path), chain: None });
                    holes.len() - 1
                });
                if !holes_of[k].contains(&at) {
                    holes_of[k].push(at);
                }
            }
        } else if flat > 1e-9 && path.deepest.is_some_and(|d| (s.from[2] - d).abs() < 1e-4 && (s.to[2] - d).abs() < 1e-4) {
            // a move along its deepest level: joined to the line before it, if it begins where that ended
            let (from, to) = ([s.from[0], s.from[1]], [s.to[0], s.to[1]]);
            match lines[k].last_mut().filter(|l| l.last().is_some_and(|e| (e[0] - from[0]).hypot(e[1] - from[1]) < 1e-6)) {
                Some(l) => l.push(to),
                None => lines[k].push(vec![from, to]),
            }
        }
    }
    let _ = which;
    // ---- the offcuts: scraps the cutters left standing apart from the part (the corners of the stock outside
    // a cut round the part, say) are no part of the model. What is left is sorted into pieces that hang
    // together, and only the biggest is kept, with any at least half its size (a program that cuts several
    // parts alike). The rest has been cut off: the frame round a part, the slug out of a window ----
    let whole = |z: f64| z > bottom + 0.02;
    let mut piece = vec![usize::MAX; nx * ny];
    let mut sizes: Vec<usize> = Vec::new();
    for start in 0..nx * ny {
        if !whole(field.z[start]) || piece[start] != usize::MAX {
            continue;
        }
        let id = sizes.len();
        let (mut count, mut todo) = (0usize, vec![start]);
        piece[start] = id;
        while let Some(c) = todo.pop() {
            count += 1;
            let (i, j) = (c % nx, c / nx);
            for (di, dj) in [(-1isize, 0isize), (1, 0), (0, -1), (0, 1)] {
                let (x, y) = (i as isize + di, j as isize + dj);
                if x < 0 || y < 0 || x as usize >= nx || y as usize >= ny {
                    continue;
                }
                let n = y as usize * nx + x as usize;
                if whole(field.z[n]) && piece[n] == usize::MAX {
                    piece[n] = id;
                    todo.push(n);
                }
            }
        }
        sizes.push(count);
    }
    let biggest = sizes.iter().copied().max().unwrap_or(0);
    let mut scraps = 0;
    for c in 0..nx * ny {
        if piece[c] != usize::MAX && sizes[piece[c]] * 2 < biggest {
            field.z[c] = bottom;
            scraps += 1;
        }
    }
    if scraps > 0 {
        notes.push("Material the program cuts off from the part (offcuts round it, the slug out of a window) is left out of the model".into());
    }
    // ---- the model: what is left, as a solid ----
    // (flat cutters leave upright walls and level floors: those are traced along the cutters' true outlines,
    // so that holes and corners come out round. A ball's hollows are kept as heights on the grid)
    let mesh = if flat_only { traced(lo, hi, bottom, top, &sweeps) } else { solid(&field, bottom) };
    if mesh.tris.is_empty() {
        return None;
    }
    let mut job = Job { name: name.to_string(), geometry: super::mesh::geometry(mesh), ..Default::default() };
    job.stock.side = 0.0;
    job.stock.top = 0.0;
    job.stock.bottom = 0.0;
    job.geometry.notes.clear();
    // (the holes as the program drills them: exact, where the model's are only as fine as its grid)
    // (each hole is drawn as its circle, which is what a drilling toolpath is given to say which holes are its own)
    for h in &mut holes {
        let r = (h.diameter / 2.0).max(0.05);
        h.chain = Some(job.geometry.chains.len());
        job.geometry.chains.push(Chain { pts: (0..24).map(|i| { let a = i as f64 / 24.0 * std::f64::consts::TAU; [h.at[0] + r * a.cos(), h.at[1] + r * a.sin()] }).collect(), closed: true, ..Default::default() });
    }
    let hole_chains: Vec<Vec<usize>> = holes_of.iter().map(|list| list.iter().filter_map(|h| holes[*h].chain).collect()).collect();
    job.geometry.holes = holes;
    // ---- the toolpaths ----
    let mut summary = Vec::new();
    for (k, p) in found.paths.iter().enumerate() {
        let depth = (top - p.deepest.unwrap_or(top)).max(0.01);
        let tool_name = if p.tool_name.is_empty() { format!("{} mm tool", super::num(dia(p)).trim_end_matches('.')) } else { p.tool_name.to_lowercase() };
        let mut op = match p.kind.as_str() {
            "Drilling" => {
                // the tool as the program's tool list has it, where it is one that makes holes: a tap taps, a reamer reams
                let kind = hints.get(&p.tool).map(|h| h.kind).filter(|k| matches!(k, ToolKind::Drill | ToolKind::Tap | ToolKind::FormTap | ToolKind::Reamer | ToolKind::BoringBar | ToolKind::SpotDrill | ToolKind::CentreDrill | ToolKind::Countersink | ToolKind::Counterbore | ToolKind::StepDrill | ToolKind::InsertDrill)).unwrap_or(ToolKind::Drill);
                // pecked only if the program pecks (G83 or G73), and by as much as it says
                let peck = (p.from_line..=p.to_line).filter_map(|l| a.lines.get(l)).filter(|l| l.has_code('G', 83.0) || l.has_code('G', 73.0)).find_map(|l| l.get('Q')).map_or(0.0, |q| q.abs() * if found.inch { 25.4 } else { 1.0 });
                Op { tool_kind: kind, chains: hole_chains[k].clone(), peck, ..Op::new(OpKind::Drill) }
            }
            "3D milling" => Op { tool_kind: if ball(p) { ToolKind::Ball } else { ToolKind::Flat }, ..Op::new(OpKind::Surface) },
            _ => {
                // the lines the tool followed, kept as they are: the toolpath runs its tool along them again
                let mut chains = Vec::new();
                for l in lines[k].iter().filter(|l| l.len() >= 2) {
                    let closed = l.len() > 3 && (l[0][0] - l[l.len() - 1][0]).hypot(l[0][1] - l[l.len() - 1][1]) < 1e-6;
                    let pts = if closed { l[..l.len() - 1].to_vec() } else { l.clone() };
                    chains.push(job.geometry.chains.len());
                    job.geometry.chains.push(Chain { pts, closed, ..Default::default() });
                }
                // (with the cutter the program's tool list gives it: a ball leaves a round-bottomed groove)
                Op { side: Side::On, chains, tool_kind: if ball(p) { ToolKind::Ball } else { ToolKind::Flat }, ..Op::new(OpKind::Contour) }
            }
        };
        op.name = title(&p.name);
        // (a program for a machine with no tool changer has no tool numbers: the job's tools are numbered from 1)
        op.tool = p.tool.max(1);
        op.diameter = dia(p);
        op.tool_name = tool_name;
        op.depth = depth;
        op.step_down = p.step_down.filter(|s| *s > 0.0 && *s < depth).unwrap_or(depth);
        if let Some(v) = p.rpm {
            op.rpm = v;
        }
        // (a program in inches gives its feeds in inches a minute: the job works in millimetres)
        let mm = if found.inch { 25.4 } else { 1.0 };
        if let Some(v) = p.feed {
            op.feed = v * mm;
        }
        op.plunge = p.plunge.or(p.feed).map_or(op.plunge, |v| v * mm);
        job.ops.push(op);
        summary.push(Some((p.cut, p.to_line + 1 - p.from_line)));
    }
    // (a program that tilts or turns the part as it cuts cannot be had again by a tool that stays upright)
    if a.segments.iter().any(|s| s.kind != MoveKind::Rapid && s.rot_from.iter().chain(&s.rot_to).any(|r| r.abs() > 1e-3)) {
        notes.push("The program turns or tilts the part while it cuts (rotary axes). The job is made as if the tool stayed upright over a part that stays still, so its model and toolpaths are only roughly the program's: check them before posting from the job".into());
    }
    if found.paths.iter().any(|p| p.kind == "3D milling") {
        notes.push("3D toolpaths are made again as Surface toolpaths over the recreated model, with the program's tool and feeds: their passes will not be the program's own".into());
    }
    // how high the program travels between cuts
    if over.is_finite() && over > top {
        job.clearance = (over - top).clamp(1.0, 200.0);
    }
    job.place();
    Some(Recreated { job, summary, notes, stations: Vec::new() })
}

/// A machine that cuts right through the stock along a line.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Through {
    Wire,
    Torch(super::torch::TorchKind),
}

/// Whether a program says, in its remarks, that it is for a wire EDM, plasma, laser or waterjet machine. Its
/// moves alone do not tell such a program from a mill's: these machines are known by what the program calls itself.
fn through_machine(text: &str) -> Option<Through> {
    use super::torch::TorchKind;
    for line in text.lines().take(400) {
        let t = line.trim();
        let Some(said) = t.find('(').and_then(|i| t[i + 1..].split(')').next()).or_else(|| t.split_once(';').map(|x| x.1)) else { continue };
        let u = said.to_ascii_uppercase();
        if u.contains("WIRE EDM") || u.contains("WIRE CUT") || u.contains("WIRE-CUT") || u.contains("WEDM") {
            return Some(Through::Wire);
        }
        if u.contains("PLASMA") {
            return Some(Through::Torch(TorchKind::Plasma));
        }
        if u.contains("LASER") {
            return Some(Through::Torch(TorchKind::Laser));
        }
        if u.contains("WATERJET") || u.contains("WATER JET") || u.contains("WATER-JET") {
            return Some(Through::Torch(TorchKind::Waterjet));
        }
    }
    None
}

/// A number that follows a word in a remark somewhere in the program: the kerf after KERF, the wire after WIRE EDM.
fn said_number(text: &str, after: &str) -> Option<f64> {
    text.lines().take(400).find_map(|l| {
        let u = l.to_ascii_uppercase();
        let rest = &u[u.find(after)? + after.len()..];
        rest.split(|c: char| !(c.is_ascii_digit() || c == '.')).find(|w| !w.is_empty() && w.chars().any(|c| c.is_ascii_digit()))?.trim_end_matches('.').parse::<f64>().ok()
    })
}

/// A job for a wire EDM, plasma, laser or waterjet machine, made again from its program. What such a machine
/// cuts is a line through the stock, so the model that comes back is a drawing: every cut the program makes
/// becomes an outline, closed where the cut comes back on itself (its lead-in and its overrun left off).
///
/// A wire's outlines are the lines the wire follows. A torch's or a jet's are taken back to the part's own
/// lines: the side each cut's scrap is on is told from where the program pierces, half the kerf the program
/// allows for is taken off again on that side, and the lead-in, the overrun and any joint are read from the
/// cut and set in the job, which then pierces in the scrap as the program does.
fn through(text: &str, a: &Analysis, name: &str, found: &detect::Detected, machine: Through) -> Option<Recreated> {
    let mut notes = Vec::new();
    let mut job = Job { name: name.to_string(), ..Default::default() };
    let mut summary = Vec::new();
    let near = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
    let mut feeds: Vec<f64> = Vec::new();
    // (whether any toolpath's side could be told from the program)
    let mut sided = false;
    // heights: where it cuts, and where it starts each cut from (for a head that moves in Z)
    let (mut cut_z, mut high_z): (Vec<f64>, f64) = (Vec::new(), f64::MIN);
    // ---- a torch's kerf: how wide the program says its cut is, and whether it allows for that itself or
    // leaves it to the control (G41, G42). Allowed for in the program, the lines it follows are half the kerf
    // off the part's own, into the scrap ----
    let said_kerf = said_number(text, "KERF").filter(|k| *k > 0.0 && *k < 20.0);
    let by_control = a.lines.iter().any(|l| l.has_code('G', 41.0) || l.has_code('G', 42.0));
    let half = if by_control { 0.0 } else { said_kerf.unwrap_or(0.0) / 2.0 };
    // (what was read from a torch's cuts: lead-ins, overruns, and the lead-in of each toolpath made)
    let (mut leads, mut overs, mut op_leads): (Vec<f64>, Vec<f64>, Vec<(usize, f64)>) = (Vec::new(), Vec::new(), Vec::new());
    // (how many cuts are pierced on their own line, how many leave a joint, how many could not be taken back)
    let (mut on_line, mut jointed, mut kept) = (0usize, 0usize, 0usize);
    for p in &found.paths {
        // ---- its cuts: each run of cutting moves, from where the cut is started to where it is stopped ----
        let mut runs: Vec<Vec<[f64; 2]>> = Vec::new();
        // (and the lines of the program each is on)
        let mut spans: Vec<(usize, usize)> = Vec::new();
        let mut going = false;
        for s in a.segments.iter().filter(|s| s.line >= p.from_line && s.line <= p.to_line) {
            if s.kind == MoveKind::Rapid {
                going = false;
                continue;
            }
            let (from, to) = ([s.from[0], s.from[1]], [s.to[0], s.to[1]]);
            high_z = high_z.max(s.from[2]).max(s.to[2]);
            if near(from, to) < 1e-9 {
                // (straight down: a head coming to its cutting height)
                continue;
            }
            cut_z.push((s.to[2] * 1000.0).round() / 1000.0);
            match runs.last_mut().filter(|r| going && r.last().is_some_and(|e| near(*e, from) < 1e-6)) {
                Some(r) => {
                    r.push(to);
                    if let Some(l) = spans.last_mut() {
                        l.1 = s.line;
                    }
                }
                None => {
                    runs.push(vec![from, to]);
                    spans.push((s.line, s.line));
                }
            }
            going = true;
        }
        if runs.is_empty() {
            continue;
        }
        if let Some(f) = p.feed {
            feeds.push(f * if found.inch { 25.4 } else { 1.0 });
        }
        if let Through::Torch(_) = machine {
            // ---- a torch or a jet: each cut's own outline, the side its scrap is on, and how it is led into.
            // Cuts on one side, with one joint, make one toolpath: a toolpath has one side ----
            struct Group {
                side: Side,
                joint: f64,
                chains: Vec<usize>,
                lead: f64,
                cut: f64,
                lines: usize,
            }
            let mut groups: Vec<Group> = Vec::new();
            let mut seen: Vec<([f64; 2], [f64; 2])> = Vec::new();
            for (run, lines) in runs.iter().zip(&spans) {
                let b = burn(run);
                let Some((lo, hi)) = super::bounds_of(b.pts.iter().copied()) else { continue };
                // (the same outline cut again is one outline)
                if seen.iter().any(|r| (0..2).all(|k| (r.0[k] - lo[k]).abs() < 0.02 && (r.1[k] - hi[k]).abs() < 0.02)) {
                    continue;
                }
                seen.push((lo, hi));
                let (mut pts, mut side) = (b.pts, b.side);
                if b.closed && side != Side::On && half > 1e-6 {
                    // the part's own line: half the kerf back from the middle of the cut, out of the scrap
                    let ring = Chain { pts: pts.clone(), closed: true };
                    let back = super::Field::new(&[&ring], half + 1.0, 1200).and_then(|f| f.contours(if side == Side::Inside { half } else { -half }).into_iter().max_by(|a, b| a.area().abs().total_cmp(&b.area().abs())));
                    match back {
                        Some(r) if r.pts.len() >= 3 => {
                            // (to the hundredth of a millimetre, which is finer than it can be known: a side
                            // that was drawn 60 long comes back 60 long, not 59.999)
                            pts = super::simplify(&r.pts, true, 0.003).iter().map(|q| q.map(|v| (v * 100.0).round() / 100.0)).collect();
                            pts.dedup_by(|a, b| near(*a, *b) < 1e-9);
                        }
                        _ => {
                            // (too small to be taken back: kept as the line the cut follows, and cut on it)
                            side = Side::On;
                            kept += 1;
                        }
                    }
                }
                if b.closed && side == Side::On && b.side == Side::On {
                    on_line += 1;
                }
                if b.closed && side != Side::On {
                    // (begun where the program begins it: the outline is taken round from the place the cut comes onto it)
                    pts = begun_at(pts, b.start);
                }
                if side != Side::On {
                    leads.push(b.lead);
                }
                let joint = if side == Side::On { 0.0 } else { (b.joint * 100.0).round() / 100.0 };
                if joint > 0.0 {
                    jointed += 1;
                } else if b.closed && side != Side::On {
                    overs.push(b.over);
                }
                let chain = job.geometry.chains.len();
                // (a cut on the line that leaves a joint is kept as it is run: open, and stopping where it stops)
                let whole = b.closed && !(side == Side::On && b.joint > 0.0);
                job.geometry.chains.push(Chain { pts, closed: whole });
                let g = match groups.iter().position(|g| g.side == side && (g.joint - joint).abs() < 1e-9) {
                    Some(k) => &mut groups[k],
                    None => {
                        groups.push(Group { side, joint, chains: Vec::new(), lead: 0.0, cut: 0.0, lines: 0 });
                        groups.last_mut().unwrap()
                    }
                };
                g.chains.push(chain);
                g.lead = g.lead.max(b.lead);
                g.cut += super::wire::length(run);
                g.lines += lines.1 + 1 - lines.0;
            }
            // (a toolpath of the program with cuts on both sides comes back as one for each, named for its side)
            let split = groups.len() > 1;
            let sides = groups.iter().any(|g| g.side != groups[0].side);
            for g in groups {
                let mut op = Op { side: g.side, chains: g.chains, wire_tab: g.joint, start_first: g.side != Side::On, ..Op::new(OpKind::Contour) };
                op.name = title(&p.name);
                if split {
                    if sides {
                        op.name.push_str(match g.side { Side::Inside => ", holes", Side::Outside => ", parts", Side::On => ", on the line" });
                    }
                    if g.joint > 0.0 {
                        op.name.push_str(", jointed");
                    }
                }
                if g.side != Side::On {
                    op_leads.push((job.ops.len(), g.lead));
                }
                job.ops.push(op);
                summary.push(Some(if split { (g.cut, g.lines) } else { (p.cut, p.to_line + 1 - p.from_line) }));
            }
            continue;
        }
        // ---- each cut as an outline: the ring it goes round, where it comes back on itself ----
        let mut chains = Vec::new();
        let mut rings: Vec<([f64; 2], [f64; 2])> = Vec::new();
        let mut again = 0usize;
        for run in &runs {
            let ring = closed_part(run);
            again += ring.as_ref().map_or(0, |r| r.1 - 1);
            let ring = ring.map(|r| r.0);
            let pts = ring.clone().unwrap_or_else(|| run.clone());
            let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
            for q in &pts {
                for k in 0..2 {
                    lo[k] = lo[k].min(q[k]);
                    hi[k] = hi[k].max(q[k]);
                }
            }
            // (a wire goes round the same outline again for each skim pass, a hair nearer: one outline, cut more than once)
            if rings.iter().any(|r| (0..2).all(|k| (r.0[k] - lo[k]).abs() < 0.6 && (r.1[k] - hi[k]).abs() < 0.6)) {
                again += 1;
                continue;
            }
            rings.push((lo, hi));
            chains.push(job.geometry.chains.len());
            job.geometry.chains.push(Chain { pts, closed: ring.is_some(), ..Default::default() });
        }
        let mut op = Op { side: Side::On, chains, ..Op::new(OpKind::Contour) };
        op.name = title(&p.name);
        if machine == Through::Wire && !rings.is_empty() {
            op.wire_passes = ((again + rings.len()) as f64 / rings.len() as f64).round().max(1.0) as _;
            // Which side of the line the wire runs on, where the program leaves its offset to the control: G41
            // puts the wire on the left of the way it goes and G42 on the right, and the inside of an outline is
            // on the left going round it counter-clockwise. With the side known, the passes are posted again
            // each with its own offset; a cut on the line has no offsets, and so one pass.
            let comp = (p.from_line..=p.to_line).filter_map(|l| a.lines.get(l)).find_map(|l| if l.has_code('G', 41.0) { Some(true) } else if l.has_code('G', 42.0) { Some(false) } else { None });
            let first = op.chains.first().map(|c| &job.geometry.chains[*c]).filter(|c| c.closed);
            if let (Some(left), Some(ring)) = (comp, first) {
                let counter = ring.area() > 0.0;
                op.side = if left == counter { Side::Inside } else { Side::Outside };
                sided = true;
            }
        }
        job.ops.push(op);
        summary.push(Some((p.cut, p.to_line + 1 - p.from_line)));
    }
    if job.ops.is_empty() {
        return None;
    }
    // the feed most of the cutting is done at
    feeds.sort_by(|a, b| a.total_cmp(b));
    let feed = feeds.get(feeds.len() / 2).copied();
    match machine {
        Through::Wire => {
            let mut w = super::wire::WireJob::default();
            if let Some(d) = said_number(text, "WIRE EDM").filter(|d| *d > 0.02 && *d < 1.0) {
                w.wire_dia = d;
            }
            if let Some(f) = feed {
                w.feed = f;
            }
            job.wire = Some(w);
            notes.push(if sided {
                "The outlines are the lines the wire follows in the program, which leaves the wire's offset to the control (G41, G42): the side each toolpath cuts on is taken from that, and its passes are posted again each with its own offset. Check the side before you post from the job".into()
            } else {
                "The outlines are the lines the wire follows in the program. The wire's own offset is already in them, so the toolpaths are set to cut on the line, in one pass: set the side and the offsets if you post from the job".into()
            });
        }
        Through::Torch(kind) => {
            let mut t = super::torch::TorchJob::new(kind);
            let known = said_kerf.is_some();
            match (by_control, said_kerf) {
                (true, k) => {
                    t.comp_control = true;
                    t.kerf = k.unwrap_or(t.kerf);
                }
                (false, Some(k)) => t.kerf = k,
                // (not said: the lines are followed as they are, which is a cut of no width)
                (false, None) => t.kerf = 0.0,
            }
            if let Some(f) = feed {
                t.feed = f;
            }
            // the lead-in and the overrun most of the cuts have, to the thousandth; a toolpath led into from
            // nearer or further (a small hole has less room) keeps its own
            let middle = |v: &mut Vec<f64>| {
                v.sort_by(|a, b| a.total_cmp(b));
                v.get(v.len() / 2).map(|x| (x * 1000.0).round() / 1000.0)
            };
            let sided = !leads.is_empty();
            if let Some(l) = middle(&mut leads) {
                t.lead = l;
            }
            if let Some(o) = middle(&mut overs) {
                t.overcut = o;
            }
            for (k, lead) in &op_leads {
                if (lead - t.lead).abs() > 0.05 {
                    job.ops[*k].lead = (lead * 1000.0).round() / 1000.0;
                }
            }
            // a head that moves in Z: the height most of the cutting is done at, and the height it starts from
            cut_z.sort_by(|a, b| a.total_cmp(b));
            let low = cut_z.get(cut_z.len() / 2).copied().unwrap_or(0.0);
            t.use_z = a.segments.iter().any(|s| (s.to[2] - s.from[2]).abs() > 1e-6);
            if t.use_z {
                t.cut_height = low.max(0.0);
                t.pierce_height = high_z.max(low).max(0.0);
            }
            let (name, kerf) = (kind.name().to_lowercase(), super::num(t.kerf).trim_end_matches('.').to_string());
            let led = format!("lead-in {} mm, overrun {} mm", super::num(t.lead).trim_end_matches('.'), super::num(t.overcut).trim_end_matches('.'));
            if !sided {
                notes.push(format!("The outlines are the lines the {} cut follows in the program. None of its cuts is pierced off its line, so the side each is cut on cannot be told: the toolpaths are set to cut on the line, as the program does{}", name, if known || by_control { "" } else { ", and the kerf is set to 0" }));
            } else if by_control {
                notes.push(format!("The outlines are the lines the {} cut follows in the program, which leaves the kerf to the control (G41, G42): they are the part's own. The side each toolpath cuts on is told from where the program pierces: inside the outline for a hole, outside it for a part. Lead-ins and overruns are left off the outlines and set in the job ({}), so the job pierces in the scrap as the program does{}", name, led, if known { "" } else { ". The program does not say how wide the cut is: set the kerf under the machine" }));
            } else if known {
                notes.push(format!("The outlines are the part's own lines. The program allows for its {} mm kerf itself, so each cut has been moved back by half of that, out of the scrap; a corner the cut goes round the inside of comes back as round as the cut is wide. The side each toolpath cuts on is told from where the program pierces: inside the outline for a hole, outside it for a part. Lead-ins and overruns are left off the outlines and set in the job ({}), so the job pierces in the scrap as the program does", kerf, led));
            } else {
                notes.push(format!("The program does not say how wide its {} cut is (no KERF remark), so the outlines are the lines the middle of the cut follows, and the job's kerf is set to 0 to cut along them again. The side each toolpath cuts on is told from where the program pierces, and lead-ins and overruns are set in the job ({}). If you set a kerf, redraw the outlines to the part's true size first", name, led));
            }
            if sided {
                notes.push("Each cut is begun where the program begins it: the outlines are drawn from there, and the toolpaths' Start is set to where the outline begins. The job pierces a lead-in's length straight out from that place, so where the program leads in at a slant or on an arc its pierce point is a little to one side of the job's".into());
            }
            if sided && on_line > 0 {
                notes.push(format!("{} cut{} pierced on {} own line in the program, or never close{}: set to cut on the line, as the program does", on_line, if on_line == 1 { " is" } else { "s are" }, if on_line == 1 { "its" } else { "their" }, if on_line == 1 { "s" } else { "" }));
            }
            if kept > 0 {
                notes.push(format!("{} cut{} too small for the kerf to be taken back off: left as the line the cut follows, and cut on it", kept, if kept == 1 { " is" } else { "s are" }));
            }
            if jointed > 0 {
                notes.push(format!("{} cut{} just short of where {} began: taken to leave a joint that wide, which holds the piece in the sheet", jointed, if jointed == 1 { " stops" } else { "s stop" }, if jointed == 1 { "it" } else { "they" }));
            }
            // (the sheet: wide enough for the cuts and for where they are pierced)
            job.stock.side = (t.lead + t.kerf + 1.0).ceil().max(5.0);
            job.torch = Some(t);
        }
    }
    if job.wire.is_some() {
        job.stock.side = 5.0;
    }
    notes.push(format!("How thick the stock is cannot be told from a cut that goes right through it: set Part thickness under Stock. The stock is taken {} mm bigger than the cuts all round", super::num(job.stock.side).trim_end_matches('.')));
    job.place();
    Some(Recreated { job, summary, notes, stations: Vec::new() })
}

/// The part of a cut that goes round and comes back on itself: from the first place it is at twice, to
/// where it is there again, and how many times the cut goes round it (a wire's skim passes). Its lead-in
/// before that and its overrun after are left off. `None` for a cut that never closes.
fn closed_part(run: &[[f64; 2]]) -> Option<(Vec<[f64; 2]>, usize)> {
    closed_span(run).map(|(i, j, laps)| (run[i..j].to_vec(), laps))
}

/// Where in a cut its closed part is: from which point to which (the point it is back at its start), and
/// how many times it goes round. See [`closed_part`].
fn closed_span(run: &[[f64; 2]]) -> Option<(usize, usize, usize)> {
    let n = run.len();
    if !(4..=6000).contains(&n) {
        return None;
    }
    // how far along the cut each point is
    let mut along = vec![0.0f64; n];
    for k in 1..n {
        along[k] = along[k - 1] + (run[k][0] - run[k - 1][0]).hypot(run[k][1] - run[k - 1][1]);
    }
    // every stretch that ends where it began, with the area it goes round
    let mut found: Vec<(usize, usize, f64)> = Vec::new();
    for i in 0..n - 3 {
        let mut area = 0.0;
        for j in i + 1..n {
            area += run[j - 1][0] * run[j][1] - run[j][0] * run[j - 1][1];
            if j >= i + 3 && (run[i][0] - run[j][0]).hypot(run[i][1] - run[j][1]) < 0.02 {
                // (a stretch that goes out and back along itself goes round nothing)
                if area.abs() / 2.0 > 0.05 {
                    found.push((i, j, area.abs() / 2.0));
                }
                break;
            }
        }
    }
    // the shortest of those that go round about as much as any: not the lead-in with it, not two laps of it
    let most = found.iter().map(|f| f.2).fold(0.0, f64::max);
    let (i, j, _) = found.into_iter().filter(|f| f.2 > most * 0.5).min_by(|a, b| (along[a.1] - along[a.0]).total_cmp(&(along[b.1] - along[b.0])))?;
    let round = along[j] - along[i];
    (round > 1.0).then(|| (i, j, ((along[n - 1] / round).round() as usize).max(1)))
}

/// One cut of a torch or a jet, as the program makes it.
struct Burn {
    /// The line the middle of the cut follows: once round, where it comes back on itself.
    pts: Vec<[f64; 2]>,
    closed: bool,
    /// Which side of that line the scrap is on, told from where the cut is pierced: inside the line, and what
    /// is cut out is a hole; outside it, a part. On the line where it is pierced on the line, or does not close.
    side: Side,
    /// How far from the line it is pierced, how far past its start it carries on, and how far short of its
    /// start it stops (a joint, left to hold the piece in the sheet).
    lead: f64,
    over: f64,
    joint: f64,
    /// Where the cut comes onto that line: the place it is begun from.
    start: [f64; 2],
}

/// A torch's cut taken apart: the ring it goes round, its lead-in, its overrun and its joint.
fn burn(run: &[[f64; 2]]) -> Burn {
    use super::wire::{far, inside, length, to_edge};
    let open = || Burn { pts: run.to_vec(), closed: false, side: Side::On, lead: 0.0, over: 0.0, joint: 0.0, start: run.first().copied().unwrap_or([0.0; 2]) };
    let (from, to, joint) = match closed_span(run) {
        Some((i, j, _)) => (i, j, 0.0),
        None => {
            // A cut that was heading straight for its own start and stops just short of it leaves a joint.
            // (Pierced off the line, its ring begins at its second point; pierced on the line, at its first.)
            let stops_short = |s: usize| -> Option<(usize, f64)> {
                let ring = run.get(s..).filter(|r| r.len() >= 4)?;
                let (first, last, before) = (ring[0], ring[ring.len() - 1], ring[ring.len() - 2]);
                let gap = far(last, first);
                let round = length(ring) + gap;
                // (no further than a joint is ever left, and going the way it was going: a slit with three
                // sides, whose ends are near each other, is not a ring with a joint in it)
                let (going, wanted) = ([last[0] - before[0], last[1] - before[1]], [first[0] - last[0], first[1] - last[1]]);
                let straight = (going[0] * wanted[0] + going[1] * wanted[1]) / (going[0].hypot(going[1]) * gap).max(1e-12) > 0.985;
                let area = Chain { pts: ring.to_vec(), closed: true }.area().abs();
                (gap > 1e-6 && gap <= 6.0 && gap <= 0.08 * round && straight && area > 1.0 && area > 0.004 * round * round).then_some((s, gap))
            };
            match [1usize, 0].into_iter().filter_map(stops_short).min_by(|a, b| a.1.total_cmp(&b.1)) {
                Some((s, gap)) => (s, run.len(), gap),
                None => return open(),
            }
        }
    };
    let pts = run[from..to].to_vec();
    if pts.len() < 3 {
        return open();
    }
    // (how far off the line it is pierced. Led in by one straight move, that is the move's length: the job
    // pierces as far from where the cut begins. Led in on an arc or in several moves, it is how far the pierce
    // is from the line straight across, however the lead-in gets there)
    let across = if from == 0 { 0.0 } else { to_edge(run[0], &pts) };
    let lead = if from == 1 { far(run[0], run[1]) } else { across };
    let over = if joint > 0.0 { 0.0 } else { length(&run[to.min(run.len() - 1)..]) };
    // (pierced off the line: on the side the scrap is on)
    let side = if across > 0.05 { if inside(run[0], &pts) { Side::Inside } else { Side::Outside } } else { Side::On };
    Burn { pts, closed: true, side, lead: if side == Side::On { 0.0 } else { lead }, over, joint, start: run[from] }
}

/// An outline made to begin at the place on it nearest to `at`: its points are taken round from there, with
/// a point put in where that place is part of the way along a side. `pts` go round once, the first not repeated.
fn begun_at(pts: Vec<[f64; 2]>, at: [f64; 2]) -> Vec<[f64; 2]> {
    use super::wire::far;
    let n = pts.len();
    if n < 3 {
        return pts;
    }
    let mut best = (0usize, 0.0f64, f64::MAX);
    for k in 0..n {
        let (a, b) = (pts[k], pts[(k + 1) % n]);
        let d = [b[0] - a[0], b[1] - a[1]];
        let t = (((at[0] - a[0]) * d[0] + (at[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
        let gap = far(at, [a[0] + d[0] * t, a[1] + d[1] * t]);
        if gap < best.2 - 1e-9 {
            best = (k, t, gap);
        }
    }
    let (k, t) = (best.0, best.1);
    let (a, b) = (pts[k], pts[(k + 1) % n]);
    let side = far(a, b);
    // (within a hundredth of a corner is at the corner)
    if t * side < 0.01 {
        return (0..n).map(|i| pts[(k + i) % n]).collect();
    }
    if (1.0 - t) * side < 0.01 {
        return (0..n).map(|i| pts[(k + 1 + i) % n]).collect();
    }
    let q = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t].map(|v| (v * 10000.0).round() / 10000.0);
    let mut out = vec![q];
    out.extend((1..=n).map(|i| pts[(k + i) % n]));
    out
}

/// A lathe job made again from a turning program. The bar is taken as big as the program cuts, and turned
/// away move by move: an outside tool takes the outside down, a boring bar opens the bore, a drill makes its
/// hole, a facing cut takes off what is in front of it. What is left, seen in section, is the profile the
/// job is made from; the toolpaths found in the program become lathe toolpaths.
fn lathe(text: &str, a: &Analysis, name: &str, found: &detect::Detected) -> Option<Recreated> {
    use super::turn::{TurnJob, TurnKind, TurnOp};
    use crate::gcode::interp::MODE_TURN;
    let mut notes = Vec::new();
    // (a sliding headstock's program says so in a remark, or shows it by which way its cuts go; the simulator has
    // already put its cuts where they are on the part)
    let sliding = a.stats.sliding;
    // (the view lays a lathe's Z along its X and the radius along its Z)
    let zr = |p: [f64; 3]| (p[0], p[2].abs());
    let turning: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.mode == MODE_TURN).collect();
    let cuts: Vec<&&crate::gcode::interp::Segment> = turning.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
    if cuts.is_empty() {
        return None;
    }
    // ---- the bar: as big as the biggest cut along it (to the millimetre above), from the front face back to
    // the furthest cut ----
    let along: Vec<f64> = cuts.iter().filter(|s| (s.to[0] - s.from[0]).abs() > (s.to[2] - s.from[2]).abs()).flat_map(|s| [zr(s.from).1, zr(s.to).1]).collect();
    let widest = if along.is_empty() { cuts.iter().flat_map(|s| [zr(s.from).1, zr(s.to).1]).fold(0.0, f64::max) } else { along.iter().copied().fold(0.0, f64::max) };
    let bar = ((widest * 2.0 - 1e-6).ceil() / 2.0).max(0.5);
    // (a sliding headstock's bar is often the part's biggest diameter, left as it came: nothing cuts at it, so where
    // the program says how big its bar is, that is taken)
    let said_bar = if sliding { text.lines().find_map(said_bar).map(|d| d / 2.0).filter(|r| *r >= bar - 1e-6) } else { None };
    let bar = said_bar.unwrap_or(bar);
    // (a sliding headstock: how far along the bar has been turned smaller than it came, and the most of that the
    // program draws back into the guide bushing)
    let (mut turned, mut drawn) = (0.0f64, 0.0f64);
    // (as far back as any tool works, driven tools too: a hole drilled across the part behind the last turned
    // diameter is still on the part, and the chuck is further back than that)
    let back = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MAX, f64::min);
    let reach = cuts.iter().flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MIN, f64::max);
    // (the front face is Z0, as lathe programs have it, where the program cuts behind it)
    let front = if back < -1e-9 { 0.0 } else { reach };
    if !(front - back > 0.05) {
        return None;
    }
    const DZ: f64 = 0.05;
    let n = (((front - back) / DZ).ceil() as usize).clamp(2, 400_000);
    let cell = |z: f64| -> usize { (((z - back) / DZ).max(0.0) as usize).min(n - 1) };
    let mut outer = vec![bar; n];
    let mut inner = vec![0.0f64; n];
    let hints = crate::stock::guess_tools(&a.lines, text);
    // (what the program calls each tool, in its list of them or where it is first called)
    let described = crate::stock::tool_descriptions(&a.lines, text, true);
    // ---- each toolpath: what kind of work it is, told from how it moves, and its cut taken off the bar ----
    let mut ops: Vec<TurnOp> = Vec::new();
    let mut summary = Vec::new();
    // (for each toolpath made: whether the program runs it with the part at the sub-spindle, on its back)
    let mut at_sub: Vec<bool> = Vec::new();
    let mut back_until = 0usize;
    // (where the back face is along the part, where the program works on it at a sub-spindle)
    let back_face = a.stats.back_face.filter(|_| turning.iter().any(|s| s.back && s.kind != MoveKind::Rapid));
    let mut parted: Option<f64> = None;
    let mut unsized_drill = false;
    // (work with driven tools, milling and drilling off the centre line, is not made again: said below)
    let mut driven: Vec<String> = Vec::new();
    let mut unsized_live = false;
    // (what is in force on each line, for reading driven-tool work from the lines themselves)
    let modal = words_in_force(a);
    let mm = if found.inch { 25.4 } else { 1.0 };
    // (driven-tool toolpaths still to be finished from the part's own surface, once its profile is known)
    let mut laters: Vec<(usize, Later)> = Vec::new();
    // (whether the spindle is at a surface speed, G96, or a set number of turns, G97, on each line)
    let mut css_at: Vec<bool> = Vec::with_capacity(a.lines.len());
    let mut css = false;
    for l in &a.lines {
        if l.has_code('G', 96.0) {
            css = true;
        } else if l.has_code('G', 97.0) {
            css = false;
        }
        css_at.push(css);
    }
    for p in &found.paths {
        if p.kind != "Turning" {
            // ---- a driven tool: holes in the end, holes across the part and flats on the end are told from
            // the program's lines and made again; anything else is named as left out ----
            let size = hints.get(&p.tool).or_else(|| hints.get(&(p.tool / 100))).or_else(|| hints.get(&(p.tool * 100 + p.tool))).map(|h| h.diameter).filter(|d| *d > 0.0).or_else(|| size_in_name(&p.tool_name)).or_else(|| size_in_name(&p.name));
            match live(a, p, &modal, size, mm, front) {
                Some(made) => {
                    let mut op = made.op;
                    op.name = title(&p.name);
                    op.tool = if p.tool >= 100 { p.tool / 100 } else { p.tool };
                    let w = super::num(op.width).trim_end_matches('.').to_string();
                    op.tool_name = if !p.tool_name.is_empty() {
                        p.tool_name.to_uppercase()
                    } else {
                        match op.kind {
                            TurnKind::CrossDrill => format!("{}MM RADIAL {} - LIVE", w, if op.tap { "TAP" } else { "DRILL" }),
                            TurnKind::EndDrill => format!("{}MM AXIAL {} - LIVE", w, if op.tap { "TAP" } else { "DRILL" }),
                            TurnKind::Keyway => format!("{}MM RADIAL END MILL - LIVE", w),
                            _ => format!("{}MM AXIAL END MILL - LIVE", w),
                        }
                    };
                    if !matches!(made.later, Later::Nothing) {
                        laters.push((ops.len(), made.later));
                    }
                    unsized_live |= size.is_none();
                    ops.push(op);
                    at_sub.push(false);
                    summary.push(Some((p.cut, p.to_line + 1 - p.from_line)));
                }
                None => driven.push(title(&p.name)),
            }
            continue;
        }
        let mine: Vec<&&crate::gcode::interp::Segment> = turning.iter().filter(|s| s.line >= p.from_line && s.line <= p.to_line).collect();
        let feeds: Vec<&&&crate::gcode::interp::Segment> = mine.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        if feeds.is_empty() {
            continue;
        }
        // (work on the back of the part, at the sub-spindle: it is measured from the back face, and what it
        // cuts is behind it, not in front)
        let behind = back_face.filter(|_| feeds.iter().all(|s| s.back));
        let radii: Vec<f64> = feeds.iter().flat_map(|s| [zr(s.from).1, zr(s.to).1]).collect();
        let (r_min, r_max) = (radii.iter().copied().fold(f64::MAX, f64::min), radii.iter().copied().fold(0.0, f64::max));
        let (z_min, z_max) = (feeds.iter().flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MAX, f64::min), feeds.iter().flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MIN, f64::max));
        // on the centre line all the way: a drill, a tap or a reamer
        let axial = r_max < 0.05;
        // a tool that comes and goes at a smaller radius than it cuts at works from inside: a boring bar
        let near: Vec<f64> = mine.iter().filter(|s| s.kind == MoveKind::Rapid && s.to[0] <= front + 6.0).map(|s| zr(s.to).1).collect();
        let median = |v: &[f64]| { let mut v = v.to_vec(); v.sort_by(|a, b| a.total_cmp(b)); v.get(v.len() / 2).copied() };
        let inside = !axial && median(&near).zip(median(&radii)).is_some_and(|(r, c)| r < c - 0.05) && r_max < bar - 0.2;
        // (at the sub-spindle the part is out of the guide bushing: nothing of it is drawn back)
        if sliding && behind.is_none() {
            for s in &mine {
                let out = [(front - s.from[0]).max(0.0), (front - s.to[0]).max(0.0)];
                drawn = drawn.max(turned - out[1]);
                if s.kind != MoveKind::Rapid && !axial && !inside && zr(s.from).1.min(zr(s.to).1) < bar - 0.01 && out[0].max(out[1]) > 0.05 {
                    turned = turned.max(out[0].max(out[1]));
                }
            }
        }
        // how far along the part and how far across it the cutting goes
        let travel_z: f64 = feeds.iter().map(|s| (s.to[0] - s.from[0]).abs()).sum();
        let travel_r: f64 = feeds.iter().map(|s| (zr(s.to).1 - zr(s.from).1).abs()).sum();
        let across = travel_r > travel_z * 3.0;
        // the passes along the part: the radii they are taken at
        let mut passes: Vec<f64> = feeds.iter().filter(|s| (s.to[0] - s.from[0]).abs() > 1.0 && (zr(s.to).1 - zr(s.from).1).abs() < 1e-6).map(|s| (zr(s.from).1 * 1000.0).round() / 1000.0).collect();
        passes.sort_by(|a, b| b.total_cmp(a));
        passes.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let named = p.name.to_ascii_uppercase();
        let kind = if axial {
            if named.contains("TAP") { TurnKind::Tap } else if named.contains("REAM") { TurnKind::Ream } else if named.contains("CENT") || named.contains("SPOT") { TurnKind::Centre } else { TurnKind::Drill }
        } else if named.contains("THREAD") && !named.contains("GROOV") && !named.contains("RELIEF") {
            if inside { TurnKind::ThreadIn } else { TurnKind::Thread }
        } else if inside {
            if named.contains("GROOV") { TurnKind::GrooveIn } else if named.contains("FIN") || passes.len() < 2 { TurnKind::BoreFinish } else { TurnKind::BoreRough }
        } else if named.contains("PART") || named.contains("CUT OFF") || named.contains("CUTOFF") || (behind.is_none() && across && r_min < 0.6 && z_max < front - 1.0) {
            TurnKind::PartOff
        } else if named.contains("FAC") || (across && z_min > front - 1.0) || behind.is_some_and(|zb| across && z_max < zb + 1.0) {
            TurnKind::Face
        } else if named.contains("GROOV") || across {
            TurnKind::Groove
        } else if named.contains("FIN") || (passes.len() < 2 && !named.contains("ROUGH")) {
            TurnKind::Finish
        } else {
            TurnKind::Rough
        };
        // ---- its cut ----
        // a drill's size: from the program's tool list, or from the tool's name or the toolpath's ("10MM DRILL", "DRILL 8.5")
        let from_name = size_in_name;
        let sized = hints.get(&p.tool).or_else(|| hints.get(&(p.tool / 100))).or_else(|| hints.get(&(p.tool * 100 + p.tool))).map(|h| h.diameter).filter(|d| *d > 0.0);
        let drill_r = sized.or_else(|| from_name(&p.tool_name)).or_else(|| from_name(&p.name)).map(|d| d / 2.0);
        // a grooving or parting blade: as wide as the program's tool list or the tool's name says ("3MM GROOVE TOOL"),
        // or as the toolpath made for it will take it to be. It is set by the edge nearest the chuck, and cuts from
        // there forward by its width: the way the simulation takes it, and the way grooves are programmed
        let blade = if matches!(kind, TurnKind::Groove | TurnKind::PartOff) { sized.or_else(|| from_name(&p.tool_name)).filter(|w| *w >= 0.5 && *w <= 12.0).unwrap_or_else(|| TurnOp::new(kind).width.max(1.0)) } else { 0.0 };
        if axial && drill_r.is_none() {
            unsized_drill = true;
        }
        for s in &feeds {
            let ((z0, x0), (z1, x1)) = (zr(s.from), zr(s.to));
            let steps = (((z1 - z0).hypot(x1 - x0) / (DZ * 0.8)).ceil() as usize).clamp(1, 40_000);
            for i in 0..=steps {
                let f = i as f64 / steps as f64;
                let (z, x) = (z0 + (z1 - z0) * f, x0 + (x1 - x0) * f);
                if z < back - 1e-9 || z > front + 1e-9 {
                    continue;
                }
                let c = cell(z);
                if let Some(zb) = behind {
                    // ---- on the back of the part: a hole runs from the back face in as far as the drill's point,
                    // a facing cut takes off only what is behind it, and a blade cuts its width back from its edge ----
                    if z < zb - 1e-9 {
                        continue;
                    }
                    if axial {
                        if let Some(r) = drill_r {
                            for k in cell(zb + DZ * 0.5)..=c {
                                inner[k] = inner[k].max(r);
                            }
                        }
                    } else if inside {
                        inner[c] = inner[c].max(x);
                    } else if kind != TurnKind::Face {
                        let from = if blade > 0.0 { cell((z - blade + 1e-6).max(zb)) } else { c };
                        for k in from..=c {
                            outer[k] = outer[k].min(x);
                        }
                    }
                    continue;
                }
                if axial {
                    if let Some(r) = drill_r {
                        for k in c..n {
                            inner[k] = inner[k].max(r);
                        }
                    }
                } else if inside {
                    inner[c] = inner[c].max(x);
                } else {
                    // (a cut on the front face itself is the face: it takes nothing off the part behind it)
                    if z > front - 1e-9 {
                        continue;
                    }
                    // (a facing cut takes off all that is in front of it; a blade cuts its own width, forward of its edge)
                    let to = if kind == TurnKind::Face { n - 1 } else if blade > 0.0 { cell((z + blade - 1e-6).min(front)) } else { c };
                    let from = c;
                    for k in from..=to {
                        outer[k] = outer[k].min(x);
                    }
                }
            }
        }
        if kind == TurnKind::PartOff && behind.is_none() {
            // (the part ends at the front of the parting blade)
            parted = Some(parted.map_or(z_min + blade, |q: f64| q.max(z_min + blade)));
        }
        // ---- the toolpath itself, as the program runs it ----
        let mut op = TurnOp::new(kind);
        op.name = title(&p.name);
        if sliding {
            // (a stretch of a toolpath is named for the toolpath: where it runs from and to is in its settings)
            let low = op.name.to_ascii_lowercase();
            if let Some(at) = low.rfind(", ").filter(|_| low.ends_with(" mm along")) {
                op.name.truncate(at);
            }
        }
        // (a lathe calls its tools by station and offset together: T0101 is station 1)
        op.tool = if p.tool >= 100 { p.tool / 100 } else { p.tool };
        if !p.tool_name.is_empty() {
            op.tool_name = p.tool_name.to_uppercase();
        } else if let Some(name) = described.get(&op.tool).filter(|n| !n.trim().is_empty()) {
            // (the toolpath does not name its tool: the program's own name for it, not the one such a toolpath starts with)
            op.tool_name = name.to_uppercase();
        }
        // (at a surface speed where G96 is in force when it starts to cut, wherever in the program that was said)
        let surface = feeds.first().and_then(|s| css_at.get(s.line)).copied().unwrap_or(false);
        if let Some(v) = p.rpm {
            if surface {
                op.speed = v;
            } else {
                op.rpm = v;
            }
        }
        if let Some(v) = p.feed.or(p.plunge) {
            op.feed = v;
        }
        if passes.len() >= 2 {
            let mut steps: Vec<f64> = passes.windows(2).map(|w| ((w[0] - w[1]) * 1000.0).round() / 1000.0).collect();
            steps.sort_by(|a, b| a.total_cmp(b));
            op.cut_depth = steps[steps.len() / 2].max(0.05);
        }
        if axial {
            if let Some(r) = drill_r {
                op.width = r * 2.0;
            }
            // (how deep: from the front face, or at the sub-spindle from the back face in)
            op.depth = behind.map_or(front - z_min, |zb| z_max - zb).max(0.1);
        }
        if blade > 0.0 {
            op.width = blade;
        }
        if matches!(kind, TurnKind::Thread | TurnKind::ThreadIn) {
            // where the thread runs from and to, and its pitch: a thread is fed at its lead
            // (at the sub-spindle the part is seen from its other end: the back face is its Z0 there)
            (op.thread_from, op.thread_to) = match behind {
                Some(zb) => ((zb - z_min).min(0.0), zb - z_max),
                None => (z_max.min(front), z_min),
            };
            if let Some(lead) = p.feed.filter(|f| *f >= 0.2 && *f <= 12.0) {
                op.pitch = lead;
            }
        }
        if let Some(zb) = behind {
            if matches!(kind, TurnKind::Rough | TurnKind::Finish | TurnKind::BoreRough | TurnKind::BoreFinish) && z_max < front - 0.5 {
                // (it stops this far along the part from its back face)
                op.length = (z_max - zb).max(0.0);
            }
        } else if matches!(kind, TurnKind::Rough | TurnKind::Finish | TurnKind::BoreRough | TurnKind::BoreFinish) && z_min > back + 0.5 {
            // (it stops this far along the part)
            op.length = (front - z_min).max(0.0);
        }
        if sliding && behind.is_none() && matches!(kind, TurnKind::Rough | TurnKind::Finish) && z_max < front - 1.0 {
            // (a sliding headstock's toolpath that begins part of the way along, behind what is already finished)
            op.start = (front - z_max).max(0.0);
        }
        ops.push(op);
        at_sub.push(behind.is_some());
        if behind.is_some() {
            back_until = back_until.max(p.to_line);
        }
        summary.push(Some((p.cut, p.to_line + 1 - p.from_line)));
    }
    if ops.is_empty() {
        return None;
    }
    // (the part is handed over to a sub-spindle, which works on its back)
    let handed = back_face.filter(|_| at_sub.iter().any(|b| *b));
    // ---- the part: from its front face back to where it is parted off, or as far back as anything is cut. One
    // that is handed over ends at its back face: what parting off leaves behind that is faced away there ----
    let end = match handed {
        Some(zb) => cell(zb + DZ * 0.5),
        None => parted.map_or(0, cell),
    };
    for k in 0..n {
        outer[k] = outer[k].max(inner[k]);
    }
    // its section as a closed outline: along the outside from the back to the front, then back along the bore
    // (or along the centre line, where it has none). Only where the radius changes, so that straight runs stay straight
    let z_at = |k: usize| back + k as f64 * DZ;
    let trace = |v: &[f64]| -> Vec<[f64; 2]> {
        let mut pts: Vec<[f64; 2]> = vec![[z_at(end), v[end]]];
        for k in end + 1..n {
            if (v[k] - v[k - 1]).abs() > 1e-6 {
                // (a step: the radius before it, up to here, then the new one from here)
                if pts.last().is_some_and(|l| (l[0] - z_at(k)).abs() > 1e-9 || (l[1] - v[k - 1]).abs() > 1e-9) {
                    pts.push([z_at(k), v[k - 1]]);
                }
                pts.push([z_at(k), v[k]]);
            }
        }
        pts.push([front, v[n - 1]]);
        // (a taper comes back as many small steps: the corners between them that lie in a line are let go)
        // A corner is let go only if it, and every corner let go before it since the last one kept, is within
        // 0.03 mm of the straight line that replaces them. (Looking only at the newest corner lets a gentle
        // curve be flattened a little at a time into one long chord, far from where the tool went.)
        // (The two ends of a straight run along the part, a millimetre long or more, are never let go: a
        // diameter turned true stays that diameter from end to end, and is not tilted a hair to take in the
        // round the tool's nose leaves at its corner.)
        let mut ends = vec![false; pts.len()];
        for k in 1..pts.len() {
            if (pts[k][1] - pts[k - 1][1]).abs() < 1e-9 && (pts[k][0] - pts[k - 1][0]).abs() >= 1.0 {
                (ends[k - 1], ends[k]) = (true, true);
            }
        }
        let mut thin: Vec<([f64; 2], bool)> = Vec::new();
        let mut let_go: Vec<[f64; 2]> = Vec::new();
        for (q, end) in pts.into_iter().zip(ends) {
            if thin.len() >= 2 {
                let (a, (b, kept)) = (thin[thin.len() - 2].0, thin[thin.len() - 1]);
                let long = (q[0] - a[0]).hypot(q[1] - a[1]);
                let off = |m: &[f64; 2]| ((m[0] - a[0]) * (q[1] - a[1]) - (m[1] - a[1]) * (q[0] - a[0])).abs() / long.max(1e-9);
                if long > 1e-9 && !kept && off(&b) < 0.03 && let_go.iter().all(|m| off(m) < 0.03) {
                    let_go.push(b);
                    thin.pop();
                } else {
                    let_go.clear();
                }
            }
            thin.push((q, end));
        }
        thin.into_iter().map(|t| t.0).collect()
    };
    let outline = trace(&outer);
    let mut section = outline.clone();
    let bored = inner[end..].iter().any(|r| *r > 0.01);
    if bored {
        section.extend(trace(&inner).into_iter().rev());
    } else {
        section.push([front, 0.0]);
        section.push([z_at(end), 0.0]);
    }
    section.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
    if section.len() < 3 {
        return None;
    }
    let mut job = Job { name: name.to_string(), ..Default::default() };
    // ---- free-form milling leaves a part that is not round: it comes back as a model, the turned shape with
    // what the ball mill takes off it, and the job is made from that as one from a model's file would be ----
    let free: Vec<(f64, &FreeCut)> = laters
        .iter()
        .filter_map(|(k, l)| match l {
            Later::Free(c) => Some((ops[*k].width.max(0.1) / 2.0, c)),
            _ => None,
        })
        .collect();
    let model = if free.is_empty() { None } else { milled(&outline, bored.then(|| trace(&inner)).as_deref(), &free) };
    // (how far the model reaches from its centre line, as the milling that follows it measures it)
    let swing = model.as_ref().and_then(|m| m.bounds()).map(|(lo, hi)| lo[1].abs().max(hi[1].abs()).hypot(lo[2].abs().max(hi[2].abs())));
    match model {
        Some(m) => job.geometry = super::mesh::geometry(m),
        None => job.geometry.chains.push(Chain { pts: section, closed: true, ..Default::default() }),
    }
    let mut t = TurnJob::default();
    t.bar = bar * 2.0;
    if let (Some(zb), Some(cut)) = (handed, parted) {
        // (what parting off leaves on the back of the part, for the sub-spindle to face away)
        t.back_stock = (zb - cut).clamp(0.0, 10.0);
    }
    // (a program in the words of another make of lathe says which in a remark: the job is set up for that lathe)
    let make = text.lines().take(16).find_map(|l| l.trim().strip_prefix("( POST: ")).map(|n| n.trim_end_matches(')').trim().to_ascii_uppercase());
    if make.is_some_and(|n| n.starts_with("CITIZEN")) {
        t.set_make(1);
        notes.push(format!("The program is worded for a {}: the job is set up for that lathe, with its codes as BiCAM has them. Codes changed in this program by hand are not read back", super::turn::Wording::MAKES[1]));
    }
    if sliding {
        // (a program that says it is a sliding headstock's comes back as one; and one that goes round again)
        t.swiss.on = true;
        t.swiss.again = text.lines().any(|l| l.trim() == "M99");
        // (a program that takes a new hold of its bar part of the way along says so, and by how much its Z is less
        // from there: the simulator has put what follows where it is on the part)
        let holds = a.lines.iter().filter(|l| l.regrip.is_some_and(|z| z > 0.0)).count();
        if holds > 0 {
            t.swiss.regrip = true;
            notes.push(format!("The program takes a new hold of the bar {}, further back along it: the job re-grips the bar too, wherever its own toolpaths need it", if holds == 1 { "once".to_string() } else { format!("{holds} times") }));
        }
        if a.lines.iter().any(|l| l.channel.is_some_and(|c| c > 1)) {
            if handed.is_some() {
                // (the work at the sub-spindle is in a channel of its own: the job is written that way again, its
                // waits numbered from where the program's are)
                t.swiss.channels = true;
                if let Some(first) = text.lines().find_map(|l| l.trim().strip_prefix('!').and_then(|r| r.split_once('L')).and_then(|(_, n)| n.trim().parse::<u32>().ok())) {
                    t.swiss.wait_from = first;
                }
            } else {
                notes.push("The program is in two channels, and its second has the part at the sub-spindle. Handing the part over is not made again: the work at the back of the part comes back as toolpaths from the front, which the job would cut differently and the collision check may fault. To have it as the program has it, put Sub-spindle pick up, Sub-spindle take over and Back to main spindle into the list where the program has them, and tick Two channels under the lathe's sliding headstock settings".into());
            }
        }
        notes.push("The program is a sliding headstock's, with Z+ feeding the bar out: the job is set up as one. Roughing and finishing come back a stretch at a time, as the program has them".into());
    }
    // (what the program faces off the front, where it starts in front of Z0)
    let faced = cuts.iter().filter(|s| (s.to[2] - s.from[2]).abs() > (s.to[0] - s.from[0]).abs()).flat_map(|s| [s.from[0], s.to[0]]).fold(front, f64::max);
    t.face_stock = (faced - front).clamp(0.0, 10.0);
    let _ = reach;
    t.rebuild(&job.geometry);
    if t.length() <= 0.0 {
        return None;
    }
    notes.push(format!("The bar is taken to be {} mm in diameter, {}, and the part {:.1} mm long: {}", super::num(bar * 2.0).trim_end_matches('.'), if said_bar.is_some() { "as the program says in a remark" } else { "the biggest the program cuts at" }, t.length(), if handed.is_some() { "to its back face, which is worked on at the sub-spindle" } else if parted.is_some() { "to where it is parted off" } else { "as far back as anything is cut" }));
    if sliding {
        // (what the program itself draws back is allowed: it is the program's own way of working)
        if drawn > t.swiss.back_max + 1e-6 {
            t.swiss.back_max = drawn.ceil();
            notes.push(format!("The program draws {:.1} mm of turned bar back into the guide bushing: {} mm is allowed", drawn, super::num(t.swiss.back_max).trim_end_matches('.')));
        }
    }
    if unsized_drill {
        notes.push("A drill is not given a size in the program, so its hole is not in the profile: set the drill's diameter in its toolpath".into());
    }
    // ---- driven-tool work that is measured from the part's own surface ----
    // (the biggest radius the part has over a stretch of it, as the program has Z)
    let widest_over = |t: &TurnJob, lo: f64, hi: f64| -> f64 {
        let (lo, hi) = ((lo - front).min(0.0), (hi - front).min(0.0));
        let n = (((hi - lo) / 0.05).ceil() as usize).clamp(1, 40_000);
        (0..=n).map(|i| t.radius(lo + (hi - lo) * i as f64 / n as f64)).fold(0.0, f64::max)
    };
    let round_to = |v: f64| (v * 1000.0).round() / 1000.0;
    // (toolpaths that turn out to be nothing the job can do: taken out again, last first, and named as left out)
    let mut not_made: Vec<usize> = Vec::new();
    let reach = t.reach();
    for (k, later) in laters {
        let op = &mut ops[k];
        let tr = op.width.max(0.1) / 2.0;
        match later {
            Later::Nothing => {}
            Later::Free(c) => {
                let Some(swing) = swing.filter(|_| !reach.is_empty()) else {
                    not_made.push(k);
                    continue;
                };
                // what turning leaves at a place along the part: the tool's depth is measured from it
                let top = |z: f64| reach[(((front - z) / super::turn::CELL).max(0.0) as usize).min(reach.len() - 1)] as f64;
                let levels = levels_of(&c.runs);
                let deepest = c.runs.iter().flatten().map(|q| top(q[0]) - q[1]).fold(0.0, f64::max);
                if levels > 1 && c.runs.len() % levels == 0 {
                    // The first time over, the tool goes no deeper than one layer: the depth most of that
                    // time is spent at is the layer.
                    let mut at: Vec<i64> = c.runs[..c.runs.len() / levels].iter().flatten().map(|q| ((top(q[0]) - q[1]) * 1000.0).round() as i64).filter(|d| *d > 50).collect();
                    at.sort_unstable();
                    let (mut most, mut i) = ((0usize, 0i64), 0usize);
                    while i < at.len() {
                        let j = i + at[i..].partition_point(|v| *v == at[i]);
                        if j - i > most.0 {
                            most = (j - i, at[i]);
                        }
                        i = j;
                    }
                    if most.0 > 0 {
                        op.cut_depth = most.1 as f64 / 1000.0;
                    }
                    // (and whatever that comes to, as many layers as the program takes)
                    if (deepest / op.cut_depth.max(0.05)).ceil() as usize != levels {
                        op.cut_depth = ((deepest / levels as f64) * 1000.0).ceil() / 1000.0;
                    }
                } else if deepest > op.cut_depth {
                    op.cut_depth = (deepest * 10.0).ceil() / 10.0;
                }
                let last = last_level(&c.runs);
                // (the places its passes are at, in order; and the least there is between two of them)
                let apart = |mut v: Vec<f64>, round: bool| -> Option<f64> {
                    v.sort_by(|a, b| a.total_cmp(b));
                    v.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
                    let mut gaps: Vec<f64> = v.windows(2).map(|w| w[1] - w[0]).collect();
                    if round && v.len() > 1 {
                        gaps.push(v[0] + 360.0 - v[v.len() - 1]);
                    }
                    gaps.into_iter().filter(|g| *g > 1e-6).min_by(|a, b| a.total_cmp(b))
                };
                if op.trochoidal {
                    // how far on each circle is from the one before it: a circle is twelve moves
                    let mut on: Vec<f64> = Vec::new();
                    for r in last {
                        for k in (0..r.len().saturating_sub(13)).step_by(13) {
                            let (a, b) = (r[k], r[k + 13]);
                            on.push((b[0] - a[0]).hypot((b[2] - a[2]).to_radians() * a[1].max(b[1])));
                        }
                    }
                    on.sort_by(|a, b| a.total_cmp(b));
                    if let Some(m) = on.get(on.len() / 2).filter(|m| **m > 0.0) {
                        op.loop_step = ((m / op.width.max(0.1) * 100.0).round() / 100.0).clamp(0.02, 0.9);
                    }
                } else if op.along {
                    // Lines along the part, so many round it: the step-over is the roundest number that
                    // gives the job as many.
                    if let Some(gap) = apart(last.iter().map(|r| r[0][2].rem_euclid(360.0)).collect(), true) {
                        let turns = (360.0 / gap).round().max(1.0);
                        let lines = |v: f64| (std::f64::consts::TAU * swing.max(1.0) / (op.width.max(0.1) * v).max(0.05)).ceil().clamp(24.0, 720.0);
                        let least = std::f64::consts::TAU * swing.max(1.0) / turns / op.width.max(0.1);
                        'found: for unit in [0.05, 0.01, 0.005, 0.001, 0.0001] {
                            for v in [(least / unit).floor() * unit, (least / unit).floor() * unit + unit] {
                                if (0.02..=1.0).contains(&v) && lines(v) == turns {
                                    op.stepover = (v * 1e4).round() / 1e4;
                                    break 'found;
                                }
                            }
                        }
                    }
                } else if let Some(gap) = apart(last.iter().map(|r| r[0][0]).collect(), false) {
                    // rings round the part, a step-over apart along it
                    let v = gap / op.width.max(0.1);
                    let nice = (v / 0.005).round() * 0.005;
                    op.stepover = (if (v - nice).abs() < 0.0015 { (nice * 1000.0).round() / 1000.0 } else { (v * 1000.0).round() / 1000.0 }).clamp(0.02, 1.0);
                }
            }
            // a cross hole is as deep as it goes in from the part's own surface where it is drilled
            Later::Cross(z, bottom) => {
                let at = z - front;
                let rs = [at - tr, at, at + tr].iter().map(|q| t.radius(q.min(0.0))).fold(0.0, f64::max);
                let top = (rs * rs - op.y_off * op.y_off).max(0.0).sqrt();
                op.depth = (((top - bottom) * 1000.0).round() / 1000.0).max(0.1);
            }
            Later::Side(c) => {
                // the diameter it is cut into: the biggest the part has over the stretch the tool covers
                let rs = widest_over(&t, c.z[0] - tr, c.z[1] + tr);
                let depth = round_to(rs - c.deepest);
                // (how much each level takes: no less than its share, so that the job cuts it in as many levels)
                let each = (((rs - c.deepest) / c.levels as f64) * 1000.0 - 1e-6).ceil() / 1000.0;
                // (how far across the part the tool's middle goes, and how far across the part is at the tool's deepest)
                let reach = c.y[0].abs().max(c.y[1].abs());
                let chord = (rs * rs - c.deepest * c.deepest).max(0.0).sqrt();
                let centred = (c.y[0] + c.y[1]).abs() < 0.05;
                let wide = c.y[1] - c.y[0];
                if depth < 0.01 || !centred {
                    not_made.push(k);
                } else if !c.across && !c.arcs {
                    // a keyway the width of its cutter: along the part from where it starts to its other end
                    let other = if (c.first_z - c.z[1]).abs() < (c.first_z - c.z[0]).abs() { c.z[0] } else { c.z[1] };
                    (op.at_z, op.to_z) = (round_to(c.first_z - front), round_to(other - front));
                    op.depth = depth;
                    op.cut_depth = each;
                } else if reach >= chord - 0.05 {
                    // The tool goes right across the part and off both sides of it: flats on the side, each
                    // as far from the centre line as the tool's deepest cut. (The middle of the tool stops
                    // its own radius inside each end of a flat; one that runs off the front face begins there.)
                    op.kind = TurnKind::SideFlat;
                    op.sweep = 0.0;
                    op.across = round_to(c.deepest * 2.0);
                    (op.at_z, op.to_z) = (if c.z[1] > front + 1e-6 { 0.0 } else { round_to(c.z[1] + tr - front) }, round_to(c.z[0] - tr - front));
                    op.cut_depth = each;
                    op.trochoidal = c.arcs;
                } else if c.arcs && wide + 2.0 * tr <= 1.9 * op.width + 0.01 {
                    // a keyway wider than its cutter, cut in circles: as wide as the circles reach, and
                    // running between the middles of the first and the last of them
                    let round = wide / 2.0;
                    let (a, b) = (c.z[0] + round, c.z[1] - round);
                    let from_far = (c.first_z - c.z[0]).abs() < (c.first_z - c.z[1]).abs();
                    (op.at_z, op.to_z) = if from_far { (round_to(a - front), round_to(b - front)) } else { (round_to(b - front), round_to(a - front)) };
                    op.slot = round_to(wide + 2.0 * tr);
                    op.sweep = 0.0;
                    op.depth = depth;
                    op.cut_depth = each;
                } else {
                    // a pocket: as wide and as long as the tool's edge reaches, its floor that far below the diameter
                    op.kind = TurnKind::SidePocket;
                    op.sweep = 0.0;
                    op.span = round_to(wide + 2.0 * tr);
                    (op.at_z, op.to_z) = (round_to(c.z[1] + tr - front), round_to(c.z[0] - tr - front));
                    op.depth = depth;
                    op.cut_depth = each;
                    op.trochoidal = c.arcs;
                }
            }
        }
    }
    not_made.sort_unstable();
    for k in not_made.into_iter().rev() {
        driven.push(ops[k].name.clone());
        ops.remove(k);
        at_sub.remove(k);
        summary.remove(k);
    }
    if ops.is_empty() {
        return None;
    }
    let live_made = ops.iter().filter(|o| TurnKind::LIVE.contains(&o.kind)).count();
    if live_made > 0 {
        notes.push(format!("{} toolpath{} with driven tools {} made again from the program's own lines: holes in the end and across the part, flats on the end and on the side, keyways, side pockets, slots round the face and free-form milling, each with its size, its place, its angles, its depth, its feed and its speed. What they make is not in the profile, which is the turned shape; and the passes the job takes to make it are the job's own, not the program's", live_made, if live_made == 1 { "" } else { "s" }, if live_made == 1 { "is" } else { "are" }));
    }
    if job.geometry.model.is_some() {
        notes.push("The program has free-form milling, so the part is not round: the job is made from a 3D model of it, as one from a STEP or STL file is. The model is the turned shape with what the ball mill takes off wherever its tip goes; between two passes next to each other its surface is taken to run straight from the one to the other, and where the ball only rides up over an edge it is as round as the ball. The ball mill is taken to be the size the program names for its tool".into());
    }
    if unsized_live {
        notes.push("A driven tool is not given a size in the program: its toolpath has the size such a tool usually is. Set the tool's diameter in the toolpath".into());
    }
    if !driven.is_empty() {
        notes.push(format!("{} toolpath{} with driven tools {} not made again ({}): what {} cannot be told for one of the shapes a job has (holes, flats, a keyway, a pocket centred on the part, a slot round the face, free-form milling of a part that is still round somewhere at its biggest diameter). The program you opened still has {}", driven.len(), if driven.len() == 1 { "" } else { "s" }, if driven.len() == 1 { "is" } else { "are" }, driven.join(", "), if driven.len() == 1 { "it does" } else { "they do" }, if driven.len() == 1 { "it" } else { "them" }));
    }
    notes.push("A groove or a parting cut is taken to be as wide as the blade the program names, cut forward from the blade's edge nearest the chuck; a thread comes back as a plain diameter".into());
    // (a sliding headstock's bar brought up against its cut-off blade before anything is cut: the first move along
    // the bar is made with the blade called, and leaves the end of the bar that far in front of the finished face)
    let blade = ops.iter().find(|o| o.kind == TurnKind::PartOff).map(|o| o.tool);
    let fed_first = if sliding {
        a.segments.iter().take_while(|s| s.kind == MoveKind::Rapid).find(|s| (s.to[0] - s.from[0]).abs() > 1e-6).filter(|s| blade == Some(if s.tool >= 100 { s.tool / 100 } else { s.tool })).map(|s| s.to[0] - front).filter(|z| *z > 0.05 && *z <= 10.0)
    } else {
        None
    };
    if let Some(z) = fed_first {
        t.face_stock = z;
    }
    if sliding && blade.is_some() && (t.swiss.again || fed_first.is_some()) {
        // (a sliding headstock that goes round again, or brings its bar up before it cuts, feeds the bar against
        // its cut-off blade: the entry for that is put first)
        ops.insert(0, TurnOp::new(TurnKind::BarFeed));
        at_sub.insert(0, false);
        summary.insert(0, None);
        notes.push("A Bar feed is put first: the bar is fed on against the cut-off blade before each part".into());
    }
    // ---- the hand-over: where the program has the part taken by the sub-spindle, the list has it too, so that
    // the toolpaths after it are the back's, measured from the back face and written for that spindle ----
    if handed.is_some() {
        let (was, was_summary) = (std::mem::take(&mut ops), std::mem::take(&mut summary));
        let mut away = false;
        for ((op, cut), back) in was.into_iter().zip(was_summary).zip(at_sub.iter().copied()) {
            if back && !away {
                // (the cut-off just before is where the part changes hands: the sub-spindle has hold of it before
                // the cut, and takes it away after)
                let at = ops.len() - usize::from(ops.last().is_some_and(|o: &TurnOp| o.kind == TurnKind::PartOff));
                ops.insert(at, TurnOp::new(TurnKind::SubPickup));
                summary.insert(at, None);
                ops.push(TurnOp::new(TurnKind::SubReturn));
                summary.push(None);
                away = true;
            } else if !back && away {
                ops.push(TurnOp::new(TurnKind::MainSpindle));
                summary.push(None);
                away = false;
            }
            ops.push(op);
            summary.push(cut);
        }
        // (and back to the main spindle after the last of it, where the program says so or goes there)
        let goes_back = text.lines().skip(back_until).any(|l| l.contains("BACK TO MAIN SPINDLE")) || a.lines.iter().skip(back_until).any(|l| l.has_code('G', 15.0));
        if away && goes_back {
            ops.push(TurnOp::new(TurnKind::MainSpindle));
            summary.push(None);
        }
        notes.push(format!("The program hands the part over to the sub-spindle, which works on its back: Sub-spindle pick up and Sub-spindle take over{} are put into the list where the program has them{}. The toolpaths after the take-over are measured from the back face; {} mm is left on it at the cut-off to be faced away", if ops.iter().any(|o| o.kind == TurnKind::MainSpindle) { ", and Back to main spindle," } else { "" }, if t.swiss.on && t.swiss.channels { ", and the job is in two channels as the program is" } else { "" }, super::num(t.back_stock).trim_end_matches('.')));
    }
    t.ops = ops;
    job.turn = Some(t);
    Some(Recreated { job, summary, notes, stations: Vec::new() })
}

/// How big a program says its bar is, in a remark such as "( 10 MM DIA BAR, ... )": its diameter.
fn said_bar(line: &str) -> Option<f64> {
    let up = line.to_ascii_uppercase();
    let before = up[..up.find("MM DIA BAR")?].trim_end();
    let from = before.rfind(|c: char| !(c.is_ascii_digit() || c == '.')).map_or(0, |i| i + 1);
    before[from..].parse::<f64>().ok().filter(|d| *d > 0.0 && *d <= 1000.0)
}

/// A size given in a tool's name or a toolpath's ("10MM DRILL", "DRILL 8.5"): the number that goes with MM, DIA
/// or the kind of tool, before it or after.
fn size_in_name(text: &str) -> Option<f64> {
    let u = text.to_ascii_uppercase().replace("MM", " MM ");
    let words: Vec<&str> = u.split(|c: char| c.is_whitespace() || c == ',').filter(|w| !w.is_empty()).collect();
    words.iter().enumerate().find_map(|(k, w)| {
        let v: f64 = w.trim_end_matches('.').parse().ok().filter(|v: &f64| *v > 0.3 && *v < 120.0)?;
        let by = |q: Option<&&str>| q.is_some_and(|q| matches!(*q, "MM" | "DIA" | "DIA." | "DRILL" | "REAMER" | "TAP"));
        (by(words.get(k + 1)) || (k > 0 && by(words.get(k - 1)))).then_some(v)
    })
}

/// What is in force once a line of a lathe program has run: where it has the tool (X, Y, Z and the spindle's
/// angle C, as they are written), the feed, how it moves (0 a rapid, 1 a feed, 2 and 3 arcs), and whether it
/// is milling in the plane across the part (G112, or G12.1).
#[derive(Debug, Clone, Copy, Default)]
struct Words {
    x: f64,
    y: f64,
    z: f64,
    c: f64,
    f: f64,
    motion: u8,
    polar: bool,
    /// The plane arcs and cycles are in: 17, 18 or 19 (0 before any is named: a lathe's own, 18).
    plane: u8,
}

fn words_in_force(a: &Analysis) -> Vec<Words> {
    let mut w = Words::default();
    a.lines
        .iter()
        .map(|l| {
            // (a line that sends an axis home says where by the machine, not by the part)
            if !(l.has_code('G', 28.0) || l.has_code('G', 30.0) || l.has_code('G', 53.0)) {
                for (letter, v) in [('X', &mut w.x), ('Y', &mut w.y), ('Z', &mut w.z), ('C', &mut w.c)] {
                    if let Some(n) = l.get(letter) {
                        *v = n;
                    }
                }
            }
            if let Some(f) = l.get('F') {
                w.f = f;
            }
            for m in 0..=3u8 {
                if l.has_code('G', m as f64) {
                    w.motion = m;
                }
            }
            if l.has_code('G', 112.0) || l.has_code('G', 12.1) {
                w.polar = true;
            }
            if l.has_code('G', 113.0) || l.has_code('G', 13.1) {
                w.polar = false;
            }
            for plane in [17u8, 18, 19] {
                if l.has_code('G', plane as f64) {
                    w.plane = plane;
                }
            }
            w
        })
        .collect()
}

/// A driven-tool toolpath made again, and what of it is still to be worked out once the part's profile is known.
struct Live {
    op: super::turn::TurnOp,
    later: Later,
}

/// What a driven-tool toolpath still needs from the part's profile.
enum Later {
    Nothing,
    /// A cross hole: where along the part it is (as the program has Z), and the radius its bottom is at.
    /// Its depth is from the part's own surface there.
    Cross(f64, f64),
    /// Milling on the side of the part, the tool square to it: a keyway, flats or a pocket, which are told
    /// apart, and their depths measured, by the diameter they are cut into.
    Side(SideCut),
    /// Free-form milling: where the tip of its ball mill goes. The shape that makes is the job's model; how
    /// deep each layer is and how far apart its passes are, are measured from the part's turned surface.
    Free(FreeCut),
}

/// Free-form milling as a program has it.
struct FreeCut {
    /// Each run of cutting, from where the tool is fed down to the part until it is lifted off it: where the
    /// tool's tip is along the part (Z, as the program has it), how far from the centre line, and the angle
    /// the spindle is at.
    runs: Vec<Vec<[f64; 3]>>,
}

/// How many times free-form milling goes over its runs, a layer deeper each time: as often as it comes back
/// to where it first went in.
fn levels_of(runs: &[Vec<[f64; 3]>]) -> usize {
    let Some(first) = runs.first().and_then(|r| r.first()) else { return 1 };
    runs.iter().filter(|r| (r[0][0] - first[0]).abs() < 1e-6 && (r[0][2] - first[2]).abs() < 1e-6).count().max(1)
}

/// The last time free-form milling goes over its runs: the one that leaves the shape.
fn last_level(runs: &[Vec<[f64; 3]>]) -> &[Vec<[f64; 3]>] {
    let levels = levels_of(runs);
    if runs.len() % levels == 0 { &runs[runs.len() - runs.len() / levels..] } else { runs }
}

/// A part that free-form milling has been over, as a model: its turned shape (`outline`: along the part and
/// out from the centre line, from the back to the front; `bore` the same for a hole down its middle), with
/// what a ball mill takes off it wherever its tip goes. `cuts` has each tool's radius and where its tip went.
///
/// Between two passes next to each other the tip is taken to go straight from the one to the other, so that
/// the model has the surface the passes were laid on and not the ridges a ball leaves between them. The
/// model lies along X with the angle the spindle is at measured from +Z, the way the milling that follows it
/// measures it. `None` if the part's biggest diameter is not round all the way round anywhere: a model's
/// centre line is taken to be the middle of it, which would then be somewhere else.
fn milled(outline: &[[f64; 2]], bore: Option<&[[f64; 2]]>, cuts: &[(f64, &FreeCut)]) -> Option<Mesh> {
    const ROUND: usize = 240;
    let step = 360.0 / ROUND as f64;
    // the stretch of the part the tools reach
    let (mut z0, mut z1) = (f64::MAX, f64::MIN);
    for (tr, c) in cuts {
        for q in c.runs.iter().flatten() {
            (z0, z1) = (z0.min(q[0] - tr), z1.max(q[0] + tr));
        }
    }
    if !(z0 < z1) || outline.len() < 2 {
        return None;
    }
    let fine = ((z1 - z0) / 600.0).max(0.2);
    // ---- the places along the part the model has a ring of points at: every corner of the outline, and
    // close together where it is milled ----
    let mut stations: Vec<[f64; 2]> = vec![outline[0]];
    for w in outline.windows(2) {
        let (a, b) = (w[0], w[1]);
        if b[0] - a[0] > 1e-9 {
            let mut marks = vec![a[0], b[0]];
            marks.extend([z0, z1].into_iter().filter(|z| *z > a[0] + 1e-9 && *z < b[0] - 1e-9));
            marks.sort_by(|p, q| p.total_cmp(q));
            for v in marks.windows(2) {
                let mid = (v[0] + v[1]) / 2.0;
                let m = (((v[1] - v[0]) / if mid > z0 && mid < z1 { fine } else { 2.0 }).ceil() as usize).max(1);
                for i in 1..=m {
                    let z = if i == m { v[1] } else { v[0] + (v[1] - v[0]) * i as f64 / m as f64 };
                    stations.push([z, a[1] + (b[1] - a[1]) * (z - a[0]) / (b[0] - a[0])]);
                }
            }
        } else if (b[1] - a[1]).abs() > 1e-9 {
            // (a shoulder: both its radii, at the one place)
            stations.push(b);
        }
    }
    let zs: Vec<f64> = stations.iter().map(|s| s[0]).collect();
    // ---- how far out the metal still reaches at each station and angle, once every ball has been there ----
    let mut left = vec![f64::MAX; zs.len() * ROUND];
    let mut ball = |z: f64, tip: f64, c: f64, tr: f64| {
        // (the ball's middle is its radius further out than its tip, on the line the tool is on)
        let rc = tip + tr;
        let (i0, i1) = (zs.partition_point(|v| *v < z - tr), zs.partition_point(|v| *v <= z + tr));
        for i in i0..i1 {
            let h2 = tr * tr - (zs[i] - z).powi(2);
            if h2 <= 0.0 {
                continue;
            }
            // as far round as the ball reaches at this station
            let reach = (h2.sqrt() / rc.max(1e-9)).min(1.0).asin().to_degrees();
            let (j0, j1) = (((c - reach) / step).ceil() as i64, ((c + reach) / step).floor() as i64);
            for j in j0..=j1 {
                let d = (j as f64 * step - c).to_radians();
                let under = h2 - (rc * d.sin()).powi(2);
                if under < 0.0 {
                    continue;
                }
                let slot = &mut left[i * ROUND + j.rem_euclid(ROUND as i64) as usize];
                *slot = slot.min((rc * d.cos() - under.sqrt()).max(0.0));
            }
        }
    };
    for (tr, c) in cuts {
        // every move, as the tool makes it
        for run in &c.runs {
            for w in run.windows(2) {
                let (a, b) = (w[0], w[1]);
                let far = (b[0] - a[0]).abs().max((b[1] - a[1]).abs()).max((b[2] - a[2]).abs().to_radians() * a[1].max(b[1]).max(0.0));
                let n = ((far / 0.15).ceil() as usize).clamp(1, 4000);
                for i in 0..=n {
                    let f = i as f64 / n as f64;
                    ball(a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f, a[2] + (b[2] - a[2]) * f, *tr);
                }
            }
        }
        // and between passes next to each other, the last time over: rings round the part, each at one place
        // along it (the tip's distance out told by the angle), or lines along it, each at one angle
        for (fixed, running) in [(0usize, 2usize), (2, 0)] {
            let mut passes: Vec<(f64, Vec<Vec<[f64; 2]>>)> = Vec::new();
            for r in last_level(&c.runs) {
                if r.len() < 2 || r.iter().any(|q| (q[fixed] - r[0][fixed]).abs() > 1e-6) || r.iter().all(|q| (q[running] - r[0][running]).abs() < 1e-6) {
                    continue;
                }
                let at = if fixed == 2 { r[0][2].rem_euclid(360.0) } else { r[0][0] };
                let mut f: Vec<[f64; 2]> = r.iter().map(|q| [q[running], q[1]]).collect();
                if f[0][0] > f[f.len() - 1][0] {
                    f.reverse();
                }
                if f.windows(2).any(|w| w[1][0] < w[0][0] - 1e-9) {
                    continue;
                }
                match passes.iter_mut().find(|p| (p.0 - at).abs() < 1e-6) {
                    Some(p) => p.1.push(f),
                    None => passes.push((at, vec![f])),
                }
            }
            if passes.len() < 2 {
                continue;
            }
            passes.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut pairs: Vec<(usize, usize, f64)> = (0..passes.len() - 1).map(|k| (k, k + 1, passes[k + 1].0 - passes[k].0)).collect();
            if fixed == 2 {
                // (round the part, the last line is next to the first)
                pairs.push((passes.len() - 1, 0, passes[0].0 + 360.0 - passes[passes.len() - 1].0));
            }
            let least = pairs.iter().map(|p| p.2).fold(f64::MAX, f64::min);
            // the tip's distance out on a pass, at a place along it; nothing where the pass does not cut
            let tip = |runs: &Vec<Vec<[f64; 2]>>, u: f64| -> Option<f64> {
                runs.iter().find_map(|f| {
                    if u < f[0][0] - 1e-9 || u > f[f.len() - 1][0] + 1e-9 {
                        return None;
                    }
                    let k = f.partition_point(|q| q[0] < u).clamp(1, f.len() - 1);
                    let (a, b) = (f[k - 1], f[k]);
                    let t = if b[0] - a[0] > 1e-12 { ((u - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0) } else { 0.0 };
                    Some(a[1] + (b[1] - a[1]) * t)
                })
            };
            for (i, j, gap) in pairs {
                // (only passes one step apart: further apart than that, there is a pass between that cuts nothing)
                if gap > least * 1.05 + 1e-9 || gap < 1e-9 {
                    continue;
                }
                let (pa, pb) = (&passes[i], &passes[j]);
                let (u0, u1) = (pa.1.iter().map(|f| f[0][0]).fold(f64::MAX, f64::min), pa.1.iter().map(|f| f[f.len() - 1][0]).fold(f64::MIN, f64::max));
                let n = (((u1 - u0) / if running == 2 { step / 2.0 } else { 0.15 }).ceil() as usize).clamp(1, 20_000);
                for s in 0..=n {
                    let u = u0 + (u1 - u0) * s as f64 / n as f64;
                    let (Some(ra), Some(rb)) = (tip(&pa.1, u), tip(&pb.1, u)) else { continue };
                    // (no further apart than the tool is wide: a step-over is never more)
                    let wide = if fixed == 2 { gap.to_radians() * ra.max(rb) } else { gap };
                    if wide > 2.0 * tr + 1e-6 {
                        continue;
                    }
                    let m = ((wide / 0.25).ceil() as usize).clamp(1, 200);
                    for e in 1..m {
                        let f = e as f64 / m as f64;
                        let (at, r) = (pa.0 + gap * f, ra + (rb - ra) * f);
                        if fixed == 0 { ball(at, r, u, *tr) } else { ball(u, r, at, *tr) }
                    }
                }
            }
        }
    }
    // ---- the model: a skin over the rings, the hole down the middle, and the two ends ----
    let hole = |z: f64| -> f64 {
        bore.map_or(0.0, |b| b.windows(2).filter(|w| z >= w[0][0] - 1e-9 && z <= w[1][0] + 1e-9).map(|w| if w[1][0] - w[0][0] > 1e-9 { w[0][1] + (w[1][1] - w[0][1]) * (z - w[0][0]) / (w[1][0] - w[0][0]) } else { w[0][1].max(w[1][1]) }).fold(0.0, f64::max))
    };
    let ring = |z: f64, radius: &dyn Fn(usize) -> f64| -> Vec<[f32; 3]> {
        (0..ROUND)
            .map(|j| {
                let (a, rho) = ((j as f64 * step).to_radians(), radius(j));
                [z as f32, (-rho * a.sin()) as f32, (rho * a.cos()) as f32]
            })
            .collect()
    };
    let rings: Vec<Vec<[f32; 3]>> = stations
        .iter()
        .enumerate()
        .map(|(s, st)| {
            let inside = hole(st[0]);
            ring(st[0], &|j| st[1].min(left[s * ROUND + j]).max(inside))
        })
        .collect();
    let mut tris: Vec<[[f32; 3]; 3]> = Vec::new();
    let mut add = |t: [[f32; 3]; 3]| {
        if t[0] != t[1] && t[1] != t[2] && t[0] != t[2] {
            tris.push(t);
        }
    };
    for s in 0..rings.len() - 1 {
        for j in 0..ROUND {
            let (a, b, c, d) = (rings[s][j], rings[s][(j + 1) % ROUND], rings[s + 1][(j + 1) % ROUND], rings[s + 1][j]);
            add([a, b, c]);
            add([a, c, d]);
        }
    }
    let inner: Vec<Vec<[f32; 3]>> = bore.map_or(Vec::new(), |b| b.iter().map(|q| ring(q[0], &|_| q[1])).collect());
    for s in 0..inner.len().saturating_sub(1) {
        for j in 0..ROUND {
            let (a, b, c, d) = (inner[s][j], inner[s][(j + 1) % ROUND], inner[s + 1][(j + 1) % ROUND], inner[s + 1][j]);
            add([a, c, b]);
            add([a, d, c]);
        }
    }
    // (each end: from the hole, or the centre line, out to the outside)
    let (back, front) = (stations[0][0], stations[stations.len() - 1][0]);
    let (in_back, in_front) = (ring(back, &|_| bore.map_or(0.0, |b| b[0][1])), ring(front, &|_| bore.map_or(0.0, |b| b[b.len() - 1][1])));
    let (out_back, out_front) = (&rings[0], &rings[rings.len() - 1]);
    for j in 0..ROUND {
        let k = (j + 1) % ROUND;
        add([in_back[j], out_back[k], out_back[j]]);
        add([in_back[j], in_back[k], out_back[k]]);
        add([in_front[j], out_front[j], out_front[k]]);
        add([in_front[j], out_front[k], in_front[k]]);
    }
    let m = Mesh { tris, face: Vec::new() };
    let (lo, hi) = m.bounds()?;
    ((lo[1] + hi[1]).abs() < 1e-3 && (lo[2] + hi[2]).abs() < 1e-3).then_some(m)
}

/// What a program does on the side of the part with a driven tool square to it, at one angle of the spindle:
/// read from its lines, before it is known what it makes.
struct SideCut {
    /// How far the middle of the tool goes across the part (Y) and along it (Z, as the program has it).
    y: [f64; 2],
    z: [f64; 2],
    /// The Z it starts cutting at.
    first_z: f64,
    /// The smallest radius it cuts at, and at how many levels it cuts.
    deepest: f64,
    levels: usize,
    /// Whether it goes round in circles (trochoidal milling), and whether it moves across the part at all.
    arcs: bool,
    across: bool,
}

/// A toolpath a lathe program does with a driven tool, made again where what it does can be told from its
/// lines. Holes are a drilling cycle called at one angle of the spindle and done again at others spaced evenly
/// round: along Z they are holes in the end, on a circle; along X, holes across the part. Flats on the end
/// are straight cuts in the plane across the part (G112), each passing the centre line at the same distance,
/// evenly spaced round it. `None` for anything else: a keyway, a pocket, a slot, free-form milling.
fn live(a: &Analysis, p: &FoundPath, modal: &[Words], size: Option<f64>, mm: f64, front: f64) -> Option<Live> {
    use super::turn::{TurnKind, TurnOp};
    let last = p.to_line.min(a.lines.len().checked_sub(1)?).min(modal.len().checked_sub(1)?);
    let before = |k: usize| if k == 0 { Words::default() } else { modal[k - 1] };
    // The driven spindle's speed: M133 or M134 with P, as lathes with driven tools have it, or an S given
    // since the tool was called (not the S in force from before, which is the turning spindle's, and not a
    // speed limit or a surface speed). It is set before the tool's first move: looked for from its tool call.
    let called = (p.from_line.saturating_sub(40)..=p.from_line.min(last)).rev().find(|k| a.lines[*k].get('T').is_some()).unwrap_or(p.from_line.min(last));
    let since = || (called..=last).map(|k| &a.lines[k]);
    let rpm = since()
        .find_map(|l| if l.has_code('M', 133.0) || l.has_code('M', 134.0) { l.get('P').or(l.get('S')) } else { None })
        .or_else(|| since().filter(|l| !(l.has_code('G', 50.0) || l.has_code('G', 92.0) || l.has_code('G', 96.0))).find_map(|l| l.get('S')))
        .filter(|v| *v > 0.0);
    // (angles spaced evenly round the part, whatever order they are in)
    let even = |angles: &[f64]| -> bool {
        let step = 360.0 / angles.len().max(1) as f64;
        let mut round: Vec<f64> = angles.iter().map(|v| (v - angles[0]).rem_euclid(360.0)).collect();
        round.sort_by(|a, b| a.total_cmp(b));
        !angles.is_empty() && angles.len() <= 72 && round.iter().enumerate().all(|(i, r)| (r - step * i as f64).abs() < 0.05)
    };
    let cycle = (p.from_line..=last).find_map(|k| [81, 82, 83, 84, 85, 73, 74, 87, 88, 89].into_iter().find(|c| a.lines[k].has_code('G', *c as f64)).map(|c| (k, c)));
    if let Some((k, code)) = cycle {
        // ---- holes: where the cycle is called, and at each angle named after it until it is called off ----
        let (l, was) = (&a.lines[k], before(k));
        if was.polar {
            return None;
        }
        let mut angles = vec![l.get('C').unwrap_or(was.c)];
        for n in a.lines[k + 1..=last].iter() {
            if n.has_code('G', 80.0) {
                break;
            }
            // (somewhere that is not just another angle: not a ring of holes)
            if n.get('X').is_some() || n.get('Y').is_some() || n.get('Z').is_some() {
                return None;
            }
            if let Some(c) = n.get('C') {
                angles.push(c);
            }
        }
        if !even(&angles) {
            return None;
        }
        let radial = code >= 87;
        let mut op = TurnOp::new(if radial { TurnKind::CrossDrill } else { TurnKind::EndDrill });
        op.count = angles.len() as u32;
        op.angle = angles[0].rem_euclid(360.0);
        // (a peck with no decimal point is in thousandths, as the checker reads it)
        op.peck = if matches!(code, 83 | 87 | 73) { l.get('Q').map_or(0.0, |q| (if q.fract() == 0.0 && q.abs() >= 100.0 { q / 1000.0 } else { q }).abs() * mm) } else { 0.0 };
        op.tap = matches!(code, 84 | 74 | 88);
        if let Some(v) = rpm {
            op.rpm = v;
        }
        if let Some(f) = l.get('F').or(Some(was.f).filter(|f| *f > 0.0)).map(|f| f * mm) {
            // (a tap is fed in step with its turning: so far a minute for each turn's pitch)
            match (op.tap, rpm) {
                (true, Some(r)) => op.pitch = ((f / r) * 1000.0).round() / 1000.0,
                (true, None) => {}
                (false, _) => op.feed_min = f,
            }
        }
        if let Some(d) = size {
            op.width = d;
        }
        if radial {
            let bottom = l.get('X')? * mm / 2.0;
            let z = l.get('Z').unwrap_or(was.z) * mm;
            op.at_z = z - front;
            op.y_off = was.y * mm;
            return Some(Live { op, later: Later::Cross(z, bottom) });
        }
        if was.y.abs() > 1e-6 {
            return None;
        }
        op.circle = (l.get('X').unwrap_or(was.x) * mm).abs();
        op.depth = (front - l.get('Z')? * mm).max(0.1);
        return Some(Live { op, later: Later::Nothing });
    }
    // ---- free-form milling: a ball mill square to the part and on its centre line (G19, Y0), its tip going in
    // and out as the spindle turns or as it goes along the part. Read here for where the tip goes; the shape
    // that makes, and the passes it is made in, are worked out once the part's profile is known ----
    {
        let mut runs: Vec<Vec<[f64; 3]>> = Vec::new();
        let (mut shaped, mut plain, mut cutting, mut feed) = (false, true, false, None::<f64>);
        let (mut both, mut moves) = (0usize, 0usize);
        for k in p.from_line..=last {
            let (l, now, was) = (&a.lines[k], modal[k], before(k));
            if !(l.get('X').is_some() || l.get('Y').is_some() || l.get('Z').is_some() || l.get('C').is_some()) {
                continue;
            }
            if now.motion == 0 {
                cutting = false;
                continue;
            }
            if now.motion != 1 || now.plane != 19 || now.polar || now.y.abs() > 1e-9 || was.y.abs() > 1e-9 {
                plain = false;
                break;
            }
            let (dx, dz, dc) = ((now.x - was.x).abs() > 1e-9, (now.z - was.z).abs() > 1e-9, (now.c - was.c).abs() > 1e-9);
            let at = |w: Words| [w.z * mm, w.x * mm / 2.0, w.c];
            if !std::mem::replace(&mut cutting, true) {
                if dx && !dz && !dc {
                    // (fed straight down to the part: the run begins where that ends)
                    runs.push(vec![at(now)]);
                    continue;
                }
                runs.push(vec![at(was)]);
            }
            if let Some(run) = runs.last_mut() {
                run.push(at(now));
            }
            feed.get_or_insert(now.f * mm);
            shaped |= dx && (dz || dc);
            moves += 1;
            both += (dz && dc) as usize;
        }
        runs.retain(|r| r.len() > 1);
        if plain && shaped && !runs.is_empty() {
            let mut op = TurnOp::new(TurnKind::FreeForm);
            // circles: most of its moves go along the part and round it at once
            op.trochoidal = both * 2 > moves;
            // in lines along the part, or in rings round it: whichever way its runs are longer
            let (mut along, mut round) = (0.0, 0.0);
            for r in &runs {
                let span = |k: usize| r.iter().map(|q| q[k]).fold(f64::MIN, f64::max) - r.iter().map(|q| q[k]).fold(f64::MAX, f64::min);
                along += span(0);
                round += span(2).to_radians() * r.iter().map(|q| q[1]).fold(0.0, f64::max);
            }
            op.along = along > round;
            if let Some(d) = size {
                op.width = d;
            }
            if let Some(f) = feed.filter(|f| *f > 0.0) {
                op.feed_min = f;
            }
            if let Some(v) = rpm {
                op.rpm = v;
            }
            return Some(Live { op, later: Later::Free(FreeCut { runs }) });
        }
    }
    // ---- milling on the side of the part, the tool square to it (G19): a keyway, flats on the side, or a
    // pocket. Read here for what it does at the first angle of the spindle; what that makes is told once the
    // part's profile is known ----
    let side_work = (p.from_line..=last).any(|k| modal[k].plane == 19 && !modal[k].polar && modal[k].motion >= 1 && (a.lines[k].get('X').is_some() || a.lines[k].get('Y').is_some() || a.lines[k].get('Z').is_some()));
    if side_work {
        let mut angles: Vec<f64> = Vec::new();
        let (mut y, mut z) = ([f64::MAX, f64::MIN], [f64::MAX, f64::MIN]);
        let mut levels: Vec<i64> = Vec::new();
        let (mut deepest, mut first_z, mut feed, mut sweep) = (f64::MAX, None, None, 0.0f64);
        let (mut arcs, mut across) = (false, false);
        for k in p.from_line..=last {
            let (l, now, was) = (&a.lines[k], modal[k], before(k));
            if !(l.get('X').is_some() || l.get('Y').is_some() || l.get('Z').is_some() || l.get('C').is_some()) {
                continue;
            }
            if now.motion == 0 {
                // (brought to the next place round the part)
                if l.get('C').is_some() && !angles.iter().any(|q| (q - now.c).abs() < 1e-6) {
                    angles.push(now.c);
                }
                continue;
            }
            if now.plane != 19 || now.polar {
                return None;
            }
            if angles.is_empty() {
                angles.push(was.c);
            }
            let (dx, dy, dz) = ((now.x - was.x).abs() > 1e-9, (now.y - was.y).abs() > 1e-9, (now.z - was.z).abs() > 1e-9);
            // (the spindle turning as the tool goes along: a keyway that winds round the part)
            if (now.c - was.c).abs() > 1e-9 {
                if !dz || dy || now.motion != 1 {
                    return None;
                }
                if sweep == 0.0 {
                    sweep = now.c - angles[angles.len() - 1];
                }
            }
            if angles.len() > 1 {
                // (the same again at the other angles: the first says what it is)
                continue;
            }
            first_z.get_or_insert(was.z * mm);
            deepest = deepest.min(now.x * mm / 2.0);
            if now.motion == 1 {
                if dy || dz {
                    for q in [was, now] {
                        (y[0], y[1], z[0], z[1]) = (y[0].min(q.y * mm), y[1].max(q.y * mm), z[0].min(q.z * mm), z[1].max(q.z * mm));
                    }
                    if !dx {
                        feed.get_or_insert(now.f * mm);
                    }
                }
            } else {
                // an arc across and along the part: all of the circle it is part of
                let (j, kk) = (l.get('J').unwrap_or(0.0) * mm, l.get('K').unwrap_or(0.0) * mm);
                let (cy, cz, r) = (was.y * mm + j, was.z * mm + kk, j.hypot(kk));
                (y[0], y[1], z[0], z[1]) = (y[0].min(cy - r), y[1].max(cy + r), z[0].min(cz - r), z[1].max(cz + r));
                arcs = true;
                feed.get_or_insert(now.f * mm);
            }
            across |= dy;
            if !dx && (dy || dz) {
                let level = (now.x * mm * 500.0).round() as i64;
                if !levels.contains(&level) {
                    levels.push(level);
                }
            }
        }
        let first_z = first_z?;
        if !even(&angles) || levels.is_empty() || !(z[0] <= z[1] && deepest.is_finite() && deepest < f64::MAX && deepest > 0.0) {
            return None;
        }
        if !across && !arcs {
            (y[0], y[1]) = (0.0, 0.0);
        }
        // (a keyway until it is known to be anything else: that is what it is if the tool never moves across the part)
        let mut op = TurnOp::new(TurnKind::Keyway);
        op.count = angles.len() as u32;
        op.angle = angles[0].rem_euclid(360.0);
        op.sweep = sweep;
        if let Some(d) = size {
            op.width = d;
        }
        if let Some(f) = feed.filter(|f| *f > 0.0) {
            op.feed_min = f;
        }
        if let Some(v) = rpm {
            op.rpm = v;
        }
        return Some(Live { op, later: Later::Side(SideCut { y, z, first_z, deepest, levels: levels.len(), arcs, across }) });
    }
    // ---- on the end of the part, in the plane across it (G112): flats, which are straight cuts; or a slot
    // round a circle, which is arcs about the centre line ----
    // (each straight cut: from, to, how deep, and the feed; each arc: from, to, its middle, how deep, the feed, and whether it goes counter-clockwise)
    let mut cuts: Vec<([f64; 2], [f64; 2], f64, f64)> = Vec::new();
    let mut rounds: Vec<([f64; 2], [f64; 2], [f64; 2], f64, f64, bool)> = Vec::new();
    // (where the tool is brought to before each run of cuts: one for each slot)
    let mut starts: Vec<[f64; 2]> = Vec::new();
    let mut cutting = false;
    for k in p.from_line..=last {
        let (l, now, was) = (&a.lines[k], modal[k], before(k));
        if !(now.polar && was.polar) || !(l.get('X').is_some() || l.get('Y').is_some()) {
            continue;
        }
        match now.motion {
            0 => {
                cutting = false;
                continue;
            }
            1 => cuts.push(([was.x * mm, was.y * mm], [now.x * mm, now.y * mm], now.z * mm, now.f * mm)),
            m => rounds.push(([was.x * mm, was.y * mm], [now.x * mm, now.y * mm], [(was.x + l.get('I').unwrap_or(0.0)) * mm, (was.y + l.get('J').unwrap_or(0.0)) * mm], now.z * mm, now.f * mm, m == 3)),
        }
        if !std::mem::replace(&mut cutting, true) {
            starts.push([was.x * mm, was.y * mm]);
        }
    }
    let about_centre = |r: &([f64; 2], [f64; 2], [f64; 2], f64, f64, bool)| r.2[0].hypot(r.2[1]) < 0.02 && r.0[0].hypot(r.0[1]) > 0.05;
    if !rounds.is_empty() && rounds.iter().all(about_centre) {
        // ---- a slot round a circle on the face: every cut an arc about the centre line, on one circle ----
        let round = rounds[0].0[0].hypot(rounds[0].0[1]);
        if !cuts.iter().all(|c| (c.0[0] - c.1[0]).hypot(c.0[1] - c.1[1]) < 1e-6) || rounds.iter().any(|r| (r.0[0].hypot(r.0[1]) - round).abs() > 0.02 || (r.1[0].hypot(r.1[1]) - round).abs() > 0.02) {
            return None;
        }
        let angle_of = |q: [f64; 2]| q[1].atan2(q[0]).to_degrees();
        // how far round its first cut goes, and which way: all the way where it ends where it began
        let first = &rounds[0];
        let turned = (angle_of(first.1) - angle_of(first.0)).rem_euclid(360.0);
        let sweep = if (first.0[0] - first.1[0]).hypot(first.0[1] - first.1[1]) < 0.02 { 360.0 } else if first.5 { turned } else { turned - 360.0 };
        let angles: Vec<f64> = starts.iter().map(|q| angle_of(*q).rem_euclid(360.0)).collect();
        if !even(&angles) || rounds.len() % angles.len() != 0 {
            return None;
        }
        let depth = front - rounds.iter().map(|r| r.3).fold(f64::MAX, f64::min);
        if depth < 0.01 {
            return None;
        }
        let mut op = TurnOp::new(TurnKind::FaceSlot);
        op.circle = (round * 200.0).round() / 100.0;
        op.sweep = (sweep * 100.0).round() / 100.0;
        op.count = angles.len() as u32;
        op.angle = ((angles[0] * 100.0).round() / 100.0).rem_euclid(360.0);
        op.depth = depth;
        op.cut_depth = depth / (rounds.len() / angles.len()) as f64;
        if let Some(d) = size {
            op.width = d;
        }
        if first.4 > 0.0 {
            op.feed_min = first.4;
        }
        if let Some(v) = rpm {
            op.rpm = v;
        }
        return Some(Live { op, later: Later::Nothing });
    }
    // (flats: their size is the tool's radius inside where its middle goes, so the tool's size must be known)
    let tr = size? / 2.0;
    // (circles that are not about the centre line are the tool working its way along a flat: trochoidal milling)
    let circled = !rounds.is_empty();
    // where each cut passes the centre line: how far from it, and in which direction
    let passes: Vec<(f64, f64, f64)> = cuts
        .iter()
        .filter_map(|(a, b, _, f)| {
            let d = [b[0] - a[0], b[1] - a[1]];
            let len = d[0].hypot(d[1]);
            if len < tr.max(2.0) {
                return None;
            }
            let t = -(a[0] * d[0] + a[1] * d[1]) / (len * len);
            let foot = [a[0] + d[0] * t, a[1] + d[1] * t];
            (-0.01..=1.01).contains(&t).then(|| (foot[0].hypot(foot[1]), foot[1].atan2(foot[0]).to_degrees().rem_euclid(360.0), *f))
        })
        .collect();
    // the cuts nearest the centre are the flats as they are left
    let nearest = passes.iter().map(|p| p.0).fold(f64::MAX, f64::min);
    if !(nearest.is_finite() && nearest < f64::MAX && nearest > tr + 0.05) {
        return None;
    }
    let mut normals: Vec<f64> = Vec::new();
    for q in passes.iter().filter(|q| q.0 < nearest + 0.05) {
        if !normals.iter().any(|n| ((q.1 - n + 180.0).rem_euclid(360.0) - 180.0).abs() < 0.5) {
            normals.push(q.1);
        }
    }
    if !even(&normals) {
        return None;
    }
    let mut levels: Vec<f64> = cuts.iter().map(|c| (c.2 * 1000.0).round() / 1000.0).collect();
    levels.sort_by(|a, b| a.total_cmp(b));
    levels.dedup();
    let depth = front - levels.first().copied()?;
    if depth < 0.01 {
        return None;
    }
    let mut op = TurnOp::new(TurnKind::Flats);
    op.width = tr * 2.0;
    op.across = ((nearest - tr) * 200.0).round() / 100.0;
    op.count = normals.len() as u32;
    // (the angle the toolpath is given is that of its first flat, for one flat or two; for a polygon, which is
    // gone round from the corner before its second flat, the flat before the first one cut: so that the job
    // starts where the program starts)
    let step = 360.0 / normals.len() as f64;
    op.angle = (((normals[0] - if normals.len() >= 3 { step } else { 0.0 }).rem_euclid(360.0) * 100.0).round() / 100.0).rem_euclid(360.0);
    op.depth = depth;
    op.cut_depth = depth / levels.len() as f64;
    op.trochoidal = circled;
    if let Some(f) = passes.iter().find(|q| q.0 < nearest + 0.05).map(|q| q.2).filter(|f| *f > 0.0) {
        op.feed_min = f;
    }
    if let Some(v) = rpm {
        op.rpm = v;
    }
    Some(Live { op, later: Later::Nothing })
}

/// A name as a person would write it: the program has it in capitals.
fn title(name: &str) -> String {
    // (without the dashes and stars some programs dress their remarks in)
    let lower = name.trim().trim_matches(|c: char| !c.is_alphanumeric()).to_lowercase();
    let mut c = lower.chars();
    match c.next() {
        Some(f) => f.to_uppercase().collect::<String>() + c.as_str(),
        None => "Toolpath".into(),
    }
}

/// The cut stock as a solid with true outlines, for work cut with flat cutters: upright walls and level floors.
///
/// The stock is taken in slabs between the levels the program cuts at. In each slab, how far every point of
/// a fine grid is from the nearest cutter sweep that reaches down into it is worked out exactly (less than
/// nothing inside a sweep), and the wall is drawn where that distance is nothing, placed between the grid's
/// points by how far each is: so a hole comes out round and a straight wall straight, not in steps.
fn traced(lo: [f64; 2], hi: [f64; 2], bottom: f64, top: f64, sweeps: &[(f64, [f64; 2], [f64; 2], f64, bool)]) -> Mesh {
    // ---- the levels: the bottom, the top, and between them the heights the program cuts level at ----
    let mut used: std::collections::BTreeMap<i64, f64> = std::collections::BTreeMap::new();
    for s in sweeps.iter().filter(|s| s.4 && s.0 > bottom + 0.02 && s.0 < top - 0.005) {
        *used.entry((s.0 * 1000.0).round() as i64).or_default() += (s.2[0] - s.1[0]).hypot(s.2[1] - s.1[1]) + s.3;
    }
    let mut most: Vec<(i64, f64)> = used.into_iter().collect();
    most.sort_by(|a, b| b.1.total_cmp(&a.1));
    most.truncate(40);
    let mut levels: Vec<f64> = most.iter().map(|m| m.0 as f64 / 1000.0).collect();
    levels.push(bottom);
    levels.push(top);
    levels.sort_by(|a, b| a.total_cmp(b));
    let slabs = levels.len() - 1;
    // each sweep cuts every slab above the first level at or over its tip
    let mut by_slab: Vec<Vec<usize>> = vec![Vec::new(); slabs];
    for (n, s) in sweeps.iter().enumerate() {
        if let Some(k) = levels[..slabs].iter().position(|z| *z >= s.0 - if s.0 <= bottom + 0.02 { 0.02 } else { 0.0005 }) {
            by_slab[k].push(n);
        }
    }
    // ---- the grid: its outer lines on the edges of the stock ----
    let fine = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / 360.0).max(0.1);
    let (mx, my) = ((((hi[0] - lo[0]) / fine).round() as usize).max(1), (((hi[1] - lo[1]) / fine).round() as usize).max(1));
    let (cx, cy) = ((hi[0] - lo[0]) / mx as f64, (hi[1] - lo[1]) / my as f64);
    let far = 2.0 * cx.max(cy);
    let node = |i: usize, j: usize| [lo[0] + i as f64 * cx, lo[1] + j as f64 * cy];
    let lower = |d: &mut Vec<f64>, list: &[usize]| {
        for &n in list {
            let (_, a, b, r, _) = sweeps[n];
            let reach = r + far;
            let i0 = (((a[0].min(b[0]) - reach - lo[0]) / cx).floor().max(0.0) as usize).min(mx);
            let i1 = (((a[0].max(b[0]) + reach - lo[0]) / cx).ceil().max(0.0) as usize).min(mx);
            let j0 = (((a[1].min(b[1]) - reach - lo[1]) / cy).floor().max(0.0) as usize).min(my);
            let j1 = (((a[1].max(b[1]) + reach - lo[1]) / cy).ceil().max(0.0) as usize).min(my);
            let (ux, uy) = (b[0] - a[0], b[1] - a[1]);
            let len2 = ux * ux + uy * uy;
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let q = node(i, j);
                    let t = if len2 > 1e-18 { (((q[0] - a[0]) * ux + (q[1] - a[1]) * uy) / len2).clamp(0.0, 1.0) } else { 0.0 };
                    // (a cutter that comes right to a line of the grid, as one running round a part often does,
                    // is taken as exactly there: the wall then runs along the line, in whole pieces)
                    let dist = (q[0] - a[0] - ux * t).hypot(q[1] - a[1] - uy * t) - r;
                    let dist = if dist.abs() < 1e-6 { 0.0 } else { dist };
                    let c = &mut d[j * (mx + 1) + i];
                    if dist < *c {
                        *c = dist;
                    }
                }
            }
        }
    };
    let mut tris: Vec<[[f32; 3]; 3]> = Vec::new();
    let p = |q: [f64; 2], z: f64| [q[0] as f32, q[1] as f32, z as f32];
    // a level face over a shape, facing up or down
    let face = |tris: &mut Vec<[[f32; 3]; 3]>, shape: &[[f64; 4]], z: f64, up: bool| {
        for k in 1..shape.len().saturating_sub(1) {
            let (a, b, c) = ([shape[0][0], shape[0][1]], [shape[k][0], shape[k][1]], [shape[k + 1][0], shape[k + 1][1]]);
            if ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs() < 1e-14 {
                continue;
            }
            tris.push(if up { [p(a, z), p(b, z), p(c, z)] } else { [p(a, z), p(c, z), p(b, z)] });
        }
    };
    // a wall from a to b, the open side on the right of that way
    let wall = |tris: &mut Vec<[[f32; 3]; 3]>, a: [f64; 2], b: [f64; 2], z0: f64, z1: f64| {
        if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-9 {
            tris.push([p(a, z1), p(a, z0), p(b, z0)]);
            tris.push([p(a, z1), p(b, z0), p(b, z1)]);
        }
    };
    // where a distance comes to nothing between two points. Worked out the same way whichever end it is asked
    // from, so that neighbours sharing the edge get the very same point and their walls meet without a seam
    let meet = |a: [f64; 4], b: [f64; 4], which: usize| -> [f64; 4] {
        let (a, b) = if (a[0], a[1]) <= (b[0], b[1]) { (a, b) } else { (b, a) };
        let t = a[which] / (a[which] - b[which]);
        [0, 1, 2, 3].map(|q| a[q] + (b[q] - a[q]) * t)
    };
    // the part of a shape where one of its two distances is over nothing (or not)
    let clip = |shape: &[[f64; 4]], which: usize, over: bool| -> Vec<[f64; 4]> {
        let mut out = Vec::with_capacity(shape.len() + 2);
        for k in 0..shape.len() {
            let (a, b) = (shape[k], shape[(k + 1) % shape.len()]);
            let (ia, ib) = ((a[which] > 0.0) == over, (b[which] > 0.0) == over);
            if ia {
                out.push(a);
            }
            if ia != ib {
                out.push(meet(a, b, which));
            }
        }
        out
    };
    let mut now = vec![far; (mx + 1) * (my + 1)];
    lower(&mut now, &by_slab[0]);
    // ---- the offcuts: scraps left standing apart from the part (the corners of the stock outside a cut round
    // it, say) are no part of the model. What stands in the lowest slab is sorted into pieces that hang
    // together, and only the biggest is kept, with any at least half its size: the rest has been cut off,
    // and is taken out all the way up ----
    let w = mx + 1;
    let mut piece = vec![usize::MAX; now.len()];
    let mut sizes: Vec<usize> = Vec::new();
    for start in 0..now.len() {
        if now[start] <= 0.0 || piece[start] != usize::MAX {
            continue;
        }
        let (mut count, mut todo) = (0usize, vec![start]);
        piece[start] = sizes.len();
        while let Some(c) = todo.pop() {
            count += 1;
            let (i, j) = (c % w, c / w);
            let mut go = |n: usize| {
                if now[n] > 0.0 && piece[n] == usize::MAX {
                    piece[n] = sizes.len();
                    todo.push(n);
                }
            };
            if i > 0 { go(c - 1) }
            if i < mx { go(c + 1) }
            if j > 0 { go(c - w) }
            if j < my { go(c + w) }
        }
        sizes.push(count);
    }
    let biggest = sizes.iter().copied().max().unwrap_or(0);
    let gone: Vec<bool> = piece.iter().map(|p| *p != usize::MAX && sizes[*p] * 2 < biggest).collect();
    let clear = |d: &mut Vec<f64>| {
        for (v, g) in d.iter_mut().zip(&gone) {
            if *g {
                *v = -far;
            }
        }
    };
    clear(&mut now);
    for k in 0..slabs {
        let (z0, z1) = (levels[k], levels[k + 1]);
        let next = (k + 1 < slabs).then(|| {
            let mut n = now.clone();
            lower(&mut n, &by_slab[k + 1]);
            clear(&mut n);
            n
        });
        for j in 0..my {
            for i in 0..mx {
                let at = |a: usize, b: usize| {
                    let q = node(a, b);
                    let n = b * (mx + 1) + a;
                    [q[0], q[1], now[n], next.as_ref().map_or(-1.0, |v| v[n])]
                };
                let c = [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)];
                if c.iter().all(|v| v[2] <= 0.0) {
                    continue;
                }
                for t in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
                    let metal = clip(&t, 2, true);
                    if metal.len() < 3 {
                        continue;
                    }
                    if k == 0 {
                        face(&mut tris, &metal, z0, false);
                    }
                    // its top: where the slab above is cut away over it, or the top of the stock
                    let open = clip(&metal, 3, false);
                    if open.len() >= 3 {
                        face(&mut tris, &open, z1, true);
                    }
                    // its wall: where this slab's metal ends inside the triangle, the open side being where a corner is cut
                    let mut ends = Vec::new();
                    for e in 0..3 {
                        let (a, b) = (t[e], t[(e + 1) % 3]);
                        if (a[2] > 0.0) != (b[2] > 0.0) {
                            let m = meet(a, b, 2);
                            ends.push([m[0], m[1]]);
                        }
                    }
                    // (told by where the metal is, which is never on the wall's own line: it is on the left)
                    if let (2, Some(metal)) = (ends.len(), t.iter().filter(|v| v[2] > 0.0).max_by(|a, b| a[2].total_cmp(&b[2]))) {
                        let (a, b) = (ends[0], ends[1]);
                        let right = (b[0] - a[0]) * (metal[1] - a[1]) - (b[1] - a[1]) * (metal[0] - a[0]) > 0.0;
                        if right { wall(&mut tris, a, b, z0, z1) } else { wall(&mut tris, b, a, z0, z1) }
                    }
                }
                // the sides of the stock itself, where metal reaches them
                let mut side = |a: [f64; 4], b: [f64; 4]| {
                    if a[2] <= 0.0 && b[2] <= 0.0 {
                        return;
                    }
                    let cut = |from: [f64; 4], to: [f64; 4]| if to[2] > 0.0 { [to[0], to[1]] } else { let m = meet(from, to, 2); [m[0], m[1]] };
                    wall(&mut tris, cut(b, a), cut(a, b), z0, z1);
                };
                if i == 0 { side(c[3], c[0]) }
                if i + 1 == mx { side(c[1], c[2]) }
                if j == 0 { side(c[0], c[1]) }
                if j + 1 == my { side(c[2], c[3]) }
            }
        }
        if let Some(n) = next {
            now = n;
        }
    }
    Mesh { tris, face: Vec::new() }
}

/// The cut stock as a solid: a column for every cell that still has metal in it, its top where the cut left
/// it, with walls wherever its neighbour is lower or gone, and a floor under it.
fn solid(f: &Field, bottom: f64) -> Mesh {
    let mut tris: Vec<[[f32; 3]; 3]> = Vec::new();
    let there = |i: isize, j: isize| -> Option<f64> {
        if i < 0 || j < 0 || i as usize >= f.nx || j as usize >= f.ny {
            return None;
        }
        let z = f.z[j as usize * f.nx + i as usize];
        (z > bottom + 0.02).then_some(z)
    };
    let p = |x: f64, y: f64, z: f64| [x as f32, y as f32, z as f32];
    for j in 0..f.ny as isize {
        for i in 0..f.nx as isize {
            let Some(z) = there(i, j) else { continue };
            let (x0, y0) = (f.lo[0] + i as f64 * f.cell, f.lo[1] + j as f64 * f.cell);
            let (x1, y1) = (x0 + f.cell, y0 + f.cell);
            // its top, facing up, and its floor, facing down
            tris.push([p(x0, y0, z), p(x1, y0, z), p(x1, y1, z)]);
            tris.push([p(x0, y0, z), p(x1, y1, z), p(x0, y1, z)]);
            tris.push([p(x0, y0, bottom), p(x1, y1, bottom), p(x1, y0, bottom)]);
            tris.push([p(x0, y0, bottom), p(x0, y1, bottom), p(x1, y1, bottom)]);
            // a wall on each side where the neighbour is lower: from this top down to the neighbour's, or to the floor
            for (di, dj, a, b) in [(-1isize, 0isize, [x0, y1], [x0, y0]), (1, 0, [x1, y0], [x1, y1]), (0, -1, [x0, y0], [x1, y0]), (0, 1, [x1, y1], [x0, y1])] {
                let low = there(i + di, j + dj).unwrap_or(bottom);
                if low < z - 1e-9 {
                    tris.push([p(a[0], a[1], z), p(a[0], a[1], low), p(b[0], b[1], low)]);
                    tris.push([p(a[0], a[1], z), p(b[0], b[1], low), p(b[0], b[1], z)]);
                }
            }
        }
    }
    Mesh { tris, face: Vec::new() }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn made(text: &str) -> Recreated {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        from_program(text, &a, "Part").expect("a job")
    }

    /// A plate cut from the outside, a pocket sunk in it, and four holes: the model comes back the size it is
    /// cut to, with its pocket and its holes, and the toolpaths come back as the program runs them.
    #[test]
    fn a_job_is_made_again_from_its_program() {
        let text = "%\nO0001 (PLATE)\n(T1 | 10. FLAT ENDMILL | H1 | TOOL DIA. - 10.)\n(T2 | 6. FLAT ENDMILL | H2 | TOOL DIA. - 6.)\n(T3 | 5. DRILL | H3 | TOOL DIA. - 5.)\nG21 G90 G17\n(OUTSIDE)\nT1 M6\nG0 G54 X-5. Y-5. S4500 M3\nG43 H1 Z25.\nZ2.\nG1 Z-5. F120.\nG1 X85. F600.\nY55.\nX-5.\nY-5.\nG1 Z-10. F120.\nG1 X85. F600.\nY55.\nX-5.\nY-5.\nG0 Z25.\nM5\n(POCKET)\nT2 M6\nG0 X30. Y20. S6000 M3\nG43 H2 Z25.\nZ2.\nG1 Z-4. F100.\nG1 X50. F400.\nY22.\nX30.\nY24.\nX50.\nY26.\nX30.\nY28.\nX50.\nY30.\nX30.\nG0 Z25.\nM5\n(HOLES)\nT3 M6\nG0 X10. Y10. S3000 M3\nG43 H3 Z25.\nG98 G81 Z-12. R2. F150.\nX70.\nY40.\nX10.\nG80\nG0 Z25.\nM30\n%\n";
        let r = made(text);
        let j = &r.job;
        // ---- the model: 80 x 50 (the 10 mm cutter runs with its middle 5 mm outside it), 10 thick: the holes go deeper, and through ----
        let m = j.geometry.model.as_ref().expect("a model");
        let (lo, hi) = m.bounds().unwrap();
        // (the slot the cutter leaves round the part is cut right through, and is no part of it)
        assert!((lo[0] - 0.0).abs() < 0.6 && (hi[0] - 80.0).abs() < 0.6 && (lo[1] - 0.0).abs() < 0.6 && (hi[1] - 50.0).abs() < 0.6, "{:?} {:?}", lo, hi);
        assert!((hi[2] - 0.0).abs() < 1e-6 && (lo[2] + 10.0).abs() < 1e-6, "{:?} {:?}", lo, hi);
        // its volume: the plate, less the pocket (26 x 16, 4 deep) and four 5 mm holes, as near as the grid has it
        let (volume, _) = m.volume_and_area();
        let want = 80.0 * 50.0 * 10.0 - 26.0 * 16.0 * 4.0 - 4.0 * std::f64::consts::PI * 2.5 * 2.5 * 10.0;
        assert!((volume - want).abs() < want * 0.03, "{} against {}", volume, want);
        // the floor of the pocket is where the program cut it to, and the middle of a hole is gone
        let map = crate::cam::mesh::HeightMap::new(m, 320, 0.0).unwrap();
        let at = |x: f64, y: f64| map.height(((x - map.origin[0]) / map.cell) as usize, ((y - map.origin[1]) / map.cell) as usize) as f64;
        assert!((at(40.0, 25.0) + 4.0).abs() < 0.05, "{}", at(40.0, 25.0));
        assert!((at(40.0, 45.0) - 0.0).abs() < 0.05 && at(10.0, 10.0) < -9.9, "{} {}", at(40.0, 45.0), at(10.0, 10.0));
        // ---- the holes, exactly where the program drills them ----
        assert_eq!(j.geometry.holes.len(), 4);
        assert!(j.geometry.holes.iter().all(|h| h.diameter == 5.0) && j.geometry.holes.iter().any(|h| h.at == [70.0, 40.0]));
        // ---- the toolpaths: three, in order, each as the program runs it ----
        assert_eq!(j.ops.iter().map(|o| (o.name.as_str(), o.kind)).collect::<Vec<_>>(), vec![("Outside", OpKind::Contour), ("Pocket", OpKind::Contour), ("Holes", OpKind::Drill)]);
        let outside = &j.ops[0];
        assert_eq!((outside.tool, outside.diameter, outside.rpm, outside.feed, outside.plunge), (1, 10.0, 4500.0, 600.0, 120.0));
        assert_eq!((outside.depth, outside.step_down, outside.side), (10.0, 5.0, Side::On));
        assert_eq!(outside.tool_name, "10. flat endmill");
        // (it follows the very line the tool followed: once round, closed)
        assert_eq!(outside.chains.len(), 1);
        let line = &j.geometry.chains[outside.chains[0]];
        assert!(line.closed && line.pts.len() == 4 && line.pts.contains(&[85.0, 55.0]) && line.pts.contains(&[-5.0, -5.0]), "{:?}", line.pts);
        let pocket = &j.ops[1];
        assert_eq!((pocket.tool, pocket.diameter, pocket.depth, pocket.step_down, pocket.feed, pocket.plunge), (2, 6.0, 4.0, 4.0, 400.0, 100.0));
        assert!(pocket.chains.len() == 1 && !j.geometry.chains[pocket.chains[0]].closed);
        let holes = &j.ops[2];
        assert_eq!((holes.tool, holes.diameter, holes.depth, holes.rpm, holes.feed), (3, 5.0, 12.0, 3000.0, 150.0));
        // how far each cuts in the program, for the list
        assert!(r.summary.len() == 3 && r.summary.iter().all(|s| s.is_some_and(|v| v.0 > 0.0)));
        // the stock is the block the model is cut from, and the job is ready to post
        let (slo, shi) = j.stock_box.unwrap();
        assert!((shi[0] - slo[0] - 80.0).abs() < 1.5 && (shi[2] - slo[2] - 10.0).abs() < 1e-6 && (j.top - 0.0).abs() < 1e-9, "{:?} {:?}", slo, shi);
        assert!((j.clearance - 25.0).abs() < 1e-9);
        let posted = crate::cam::post(j);
        assert!(posted.text.contains("( OUTSIDE )") && posted.text.contains("( HOLES )") && posted.summary.iter().all(|s| s.is_some()), "{:?}", posted.notes);
        assert!(r.notes.iter().any(|n| n.contains("The stock is taken to be")));
    }

    /// Holes and round corners come back round: the wall of a drilled hole, and of a corner the cutter goes
    /// round, lies on the true circle, not in steps as wide as the grid.
    #[test]
    fn holes_and_corners_come_back_round() {
        // a 12 mm hole drilled at 40,25; a 10 mm cutter round the outside of an 80 x 50 plate, rounding one corner at 8 mm radius
        let text = "%\nO0002 (ROUND)\n(T1 | 10. FLAT ENDMILL | H1 | TOOL DIA. - 10.)\n(T2 | 12. DRILL | H2 | TOOL DIA. - 12.)\nG21 G90 G17\n(OUTSIDE)\nT1 M6\nG0 G54 X-5. Y-5. S4500 M3\nG43 H1 Z25.\nZ2.\nG1 Z-10. F120.\nG1 X85. F600.\nY42.\nG3 X72. Y55. R13.\nG1 X-5.\nY-5.\nG0 Z25.\nM5\n(HOLE)\nT2 M6\nG0 X40. Y25. S3000 M3\nG43 H2 Z25.\nG98 G81 Z-12. R2. F150.\nG80\nG0 Z25.\nM30\n%\n";
        let r = made(text);
        let m = r.job.geometry.model.as_ref().expect("a model");
        let (mut hole, mut corner) = (0, 0);
        for v in m.tris.iter().flatten() {
            let (x, y) = (v[0] as f64, v[1] as f64);
            // the wall of the hole: nothing of the model stands inside the 6 mm circle, and its wall is on it
            let d = (x - 40.0).hypot(y - 25.0);
            assert!(d > 5.97, "a point {:.3} from the middle of the hole", d);
            if (d - 6.0).abs() < 0.03 {
                hole += 1;
            }
            // the rounded corner, middle 72,42, radius 8: nothing of the model stands outside it
            if x > 72.0 && y > 42.0 {
                corner += 1;
                assert!((x - 72.0).hypot(y - 42.0) < 8.03, "a point {:.3} from the middle of the corner", (x - 72.0).hypot(y - 42.0));
            }
        }
        assert!(hole > 40 && corner > 40, "{} {}", hole, corner);
        // and the solid is the right size: the plate less the corner's cut-off and the hole
        let (volume, _) = m.volume_and_area();
        let want = (80.0 * 50.0 - (64.0 - std::f64::consts::PI * 16.0) - std::f64::consts::PI * 36.0) * 10.0;
        assert!((volume - want).abs() < want * 0.004, "{} against {}", volume, want);
    }

    /// What the program cuts off is no part of the model: the slug out of a window cut right through, though it
    /// is a good part of the plate's size.
    #[test]
    fn what_is_cut_off_is_left_out() {
        // an 80 x 50 plate cut round the outside, and a window cut through it with a 6 mm cutter going round a 34 x 24 slug
        let text = "%\nO0003 (WINDOW)\n(T1 | 10. FLAT ENDMILL | H1 | TOOL DIA. - 10.)\n(T2 | 6. FLAT ENDMILL | H2 | TOOL DIA. - 6.)\nG21 G90 G17\n(OUTSIDE)\nT1 M6\nG0 G54 X-5. Y-5. S4500 M3\nG43 H1 Z25.\nZ2.\nG1 Z-10. F120.\nG1 X85. F600.\nY55.\nX-5.\nY-5.\nG0 Z25.\nM5\n(WINDOW)\nT2 M6\nG0 X20. Y10. S6000 M3\nG43 H2 Z25.\nZ2.\nG1 Z-10. F100.\nG1 X60. F400.\nY40.\nX20.\nY10.\nG0 Z25.\nM30\n%\n";
        let r = made(text);
        let m = r.job.geometry.model.as_ref().expect("a model");
        // nothing of the model stands inside the window, 46 x 36 about 40,25
        for v in m.tris.iter().flatten() {
            // (short of its corners, which the cutter leaves round)
            assert!(!((v[0] - 40.0).abs() < 22.9 && (v[1] - 25.0).abs() < 14.9) && !((v[0] - 40.0).abs() < 19.9 && (v[1] - 25.0).abs() < 17.9), "a point of the slug at {:?}", v);
        }
        // the plate less the whole window (its corners rounded by the 3 mm cutter)
        let (volume, _) = m.volume_and_area();
        let want = (80.0 * 50.0 - (46.0 * 36.0 - (4.0 - std::f64::consts::PI) * 9.0)) * 10.0;
        assert!((volume - want).abs() < want * 0.004, "{} against {}", volume, want);
        assert!(r.notes.iter().any(|n| n.contains("cuts off")), "{:?}", r.notes);
    }

    #[test]
    fn what_cannot_be_made_again_is_left_alone() {
        let a = |t: &str| crate::gcode::analyze(t, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        // nothing cut: no job
        let idle = "G21 G90\nG0 X10. Y10.\nG0 Z5.\nM30\n";
        assert!(from_program(idle, &a(idle), "x").is_none());
        // a tool with no size anywhere is taken as 6 mm, and it is said
        let bare = "G21 G90\nT1 M6\nG0 X0. Y0. S1000 M3\nG0 Z2.\nG1 Z-2. F100.\nG1 X40. F300.\nY30.\nX0.\nY0.\nG0 Z20.\nM30\n";
        let r = from_program(bare, &a(bare), "x").unwrap();
        assert!(r.job.ops.len() == 1 && r.job.ops[0].diameter == 6.0 && r.notes.iter().any(|n| n.contains("taken as 6 mm")), "{:?}", r.notes);
    }

    /// A stepped shaft: faced, roughed in passes, finished, grooved and parted off. Its profile comes back
    /// with its two diameters and its groove, as long as it is parted off at, and its toolpaths as lathe ones.
    #[test]
    fn a_lathe_job_is_made_again_from_its_program() {
        use crate::cam::turn::TurnKind;
        let text = "%\nO0002 (SHAFT)\nG21 G18 G40 G97 G99\n(FACE)\nT0101\nG50 S3000\nG96 S200 M3\nG0 X44. Z0.\nG1 X-1. F0.15\nG0 Z2.\n(ROUGH)\nG0 X36. Z2.\nG1 Z-40. F0.25\nG0 X38. Z2.\nG0 X32.\nG1 Z-25. F0.25\nG0 X34. Z2.\nG0 X28.\nG1 Z-25. F0.25\nG0 X30. Z2.\nG0 X24.\nG1 Z-25. F0.25\nG0 X44. Z2.\n(FINISH)\nT0202\nG96 S250 M3\nG0 X20. Z2.\nG1 Z-25. F0.1\nG1 X35.\nG1 Z-40.\nG0 X44. Z2.\n(GROOVE)\nT0303\nG97 S800 M3\nG0 X24. Z-12.\nG1 X16. F0.05\nG0 X24.\nG0 X44. Z2.\n(PART OFF)\nG0 X44. Z-40.\nG1 X0. F0.05\nG0 X44.\nG0 Z2.\nM30\n%\n";
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(text, &a, "Shaft").expect("a lathe job");
        let t = r.job.turn.as_ref().expect("a turning job");
        // ---- the profile: 20 dia for 25 mm, then 35 dia to where it is parted off at Z-40 (the blade's half millimetre short of it) ----
        // (parted off with the blade's back edge at Z-40: the part ends at the blade's front edge)
        let blade = t.ops[4].width;
        assert!((t.length() - (40.0 - blade)).abs() < 0.1, "{} with a {} mm blade", t.length(), blade);
        assert!((t.radius(-5.0) - 10.0).abs() < 0.06 && (t.radius(-20.0) - 10.0).abs() < 0.06, "{} {}", t.radius(-5.0), t.radius(-20.0));
        assert!((t.radius(-30.0) - 17.5).abs() < 0.06 && (t.radius(-36.0) - 17.5).abs() < 0.06, "{} {}", t.radius(-30.0), t.radius(-36.0));
        // the groove, 16 dia: the blade set at Z-12 cuts from there forward by its width, and nothing behind Z-12
        let wide = t.ops[3].width;
        assert!(wide >= 1.0, "{}", wide);
        assert!((t.radius(-11.9) - 8.0).abs() < 0.06 && (t.radius(-12.0 + wide - 0.15) - 8.0).abs() < 0.06, "{} {}", t.radius(-11.9), t.radius(-12.0 + wide - 0.15));
        assert!((t.radius(-12.2) - 10.0).abs() < 0.06 && (t.radius(-12.0 + wide + 0.15) - 10.0).abs() < 0.06, "{} {}", t.radius(-12.2), t.radius(-12.0 + wide + 0.15));
        // the bar: 36 dia is the biggest cut along it
        assert!((t.bar_radius() - 18.0).abs() < 1e-6, "{}", t.bar_radius());
        // ---- the toolpaths, in order, each of its own kind ----
        assert_eq!(t.ops.iter().map(|o| (o.name.as_str(), o.kind)).collect::<Vec<_>>(), vec![("Face", TurnKind::Face), ("Rough", TurnKind::Rough), ("Finish", TurnKind::Finish), ("Groove", TurnKind::Groove), ("Part off", TurnKind::PartOff)]);
        let rough = &t.ops[1];
        // (station 1, at 200 m/min, 0.25 a rev, 2 mm off the radius each pass)
        assert_eq!((rough.tool, rough.speed, rough.feed, rough.cut_depth), (1, 200.0, 0.25, 2.0));
        let finish = &t.ops[2];
        assert_eq!((finish.tool, finish.speed, finish.feed), (2, 250.0, 0.1));
        let groove = &t.ops[3];
        assert_eq!((groove.tool, groove.rpm, groove.feed), (3, 800.0, 0.05));
        // the job posts, and says how it was made
        assert!(r.summary.len() == 5 && r.notes.iter().any(|n| n.contains("36 mm in diameter") && n.contains("parted off")), "{:?}", r.notes);
        let posted = crate::cam::post(&r.job);
        assert!(posted.text.contains("( ROUGH )") && posted.text.contains("( PART OFF )"), "{:?}", posted.notes);
        // and the program written afresh from the job does not cut into the part it was made from
        let found = crate::cam::collide::scan(&r.job, &posted);
        let into: Vec<String> = found.hits.iter().filter(|h| h.kind == crate::cam::collide::HitKind::Gouge).map(|h| format!("{} line {:?}: {}", h.toolpath, h.line, h.says())).collect();
        assert!(into.is_empty(), "{:#?}", into);
        // nor does the program it was made from, checked against the same part
        let original = crate::cam::Posted { text: text.to_string(), notes: Vec::new(), summary: Vec::new(), gain: None };
        let found = crate::cam::collide::scan(&r.job, &original);
        let into: Vec<String> = found.hits.iter().filter(|h| h.kind == crate::cam::collide::HitKind::Gouge).map(|h| format!("{} line {:?}: {}", h.toolpath, h.line, h.says())).collect();
        assert!(into.is_empty(), "{:#?}", into);
    }

    /// A bush: drilled, then bored out. Its bore comes back.
    #[test]
    fn a_bored_part_comes_back_with_its_bore() {
        use crate::cam::turn::TurnKind;
        let text = "G21 G18 G40 G97 G99\n(T0505 | 10. DRILL | TOOL DIA. - 10.)\n(TURN OD)\nT0101\nG97 S1000 M3\nG0 X30. Z2.\nG1 Z-20. F0.2\nG0 X34. Z2.\n(DRILL)\nT0505\nG97 S800 M3\nG0 X0. Z2.\nG1 Z-22. F0.1\nG0 Z2.\n(BORE)\nT0707\nG97 S900 M3\nG0 X14. Z2.\nG1 Z-20. F0.12\nG0 X12. Z2.\nG0 X18.\nG1 Z-20. F0.12\nG0 X16. Z2.\nG0 X40.\nM30\n";
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(text, &a, "Bush").expect("a lathe job");
        let t = r.job.turn.as_ref().unwrap();
        assert_eq!(t.ops.iter().map(|o| o.kind).collect::<Vec<_>>(), vec![TurnKind::Finish, TurnKind::Drill, TurnKind::BoreRough]);
        // 30 outside, bored to 18 inside for its 20 mm
        assert!((t.radius(-10.0) - 15.0).abs() < 0.06, "{}", t.radius(-10.0));
        assert!(!t.bore.is_empty() && t.bore.iter().copied().fold(0.0f32, f32::max) > 8.9, "{:?}", t.bore.iter().copied().fold(0.0f32, f32::max));
        assert_eq!((t.ops[1].width, t.ops[1].tool, t.ops[1].rpm), (10.0, 5, 800.0));
        // with no tool list, the drill's size is read from what it is called
        let named = text.replace("(T0505 | 10. DRILL | TOOL DIA. - 10.)\n", "").replace("(DRILL)", "(DRILL 10MM HOLE)");
        let a = crate::gcode::analyze(&named, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(&named, &a, "Bush").expect("a lathe job");
        assert_eq!(r.job.turn.as_ref().unwrap().ops[1].width, 10.0);
        assert!(!r.notes.iter().any(|n| n.contains("not given a size")), "{:?}", r.notes);
        // the program it was made from, dressed as other systems dress their remarks, is clean against the part made
        // from it: the drill is known for a drill and the boring bar for a boring bar, by the toolpaths' names
        let dressed = named.replace("(TURN OD)", "(--- TURN OD ---)").replace("(DRILL 10MM HOLE)", "(*** DRILL 10MM HOLE ***)").replace("(BORE)", "( -- bore -- )");
        let a = crate::gcode::analyze(&dressed, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(&dressed, &a, "Bush").expect("a lathe job");
        assert_eq!(r.job.turn.as_ref().unwrap().ops.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(), vec!["Turn od", "Drill 10mm hole", "Bore"]);
        let original = crate::cam::Posted { text: dressed.clone(), notes: Vec::new(), summary: Vec::new(), gain: None };
        let found = crate::cam::collide::scan(&r.job, &original);
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} line {:?}: {}", h.kind, h.toolpath, h.line, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
    }

    /// The sample lathe program: its thread relief groove is cut by a 3 mm blade set at Z-25, from there forward
    /// to Z-22, hard against the shoulder. The part made again from it has the groove there and nowhere else,
    /// its 12 mm hole, and is clean against its own program.
    #[test]
    fn the_sample_lathe_program_comes_back_as_it_is_cut() {
        let text = include_str!("../../samples/lathe.nc");
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(text, &a, "lathe").expect("a lathe job");
        let t = r.job.turn.as_ref().unwrap();
        let groove = t.ops.iter().find(|o| o.name == "Thread relief groove").expect("the groove");
        assert_eq!((groove.kind, groove.width), (crate::cam::turn::TurnKind::Groove, 3.0));
        // the groove: 16 dia from Z-25 to Z-22
        for z in [-24.9, -23.5, -22.1] {
            assert!((t.radius(z) - 8.0).abs() < 0.06, "at Z{}: {}", z, t.radius(z));
        }
        // behind it the shoulder stands whole, out to 30 dia; in front of it the thread, no deeper than its root
        assert!(t.radius(-25.2) > 14.5, "{}", t.radius(-25.2));
        assert!(t.radius(-21.5) > 9.0 && t.radius(-21.5) < 10.01, "{}", t.radius(-21.5));
        // the hole up its end, 12 mm
        assert!((t.bore_radius(-10.0) - 6.0).abs() < 0.06, "{}", t.bore_radius(-10.0));
        // and nothing in the program cuts into the part it made
        let original = crate::cam::Posted { text: text.to_string(), notes: Vec::new(), summary: Vec::new(), gain: None };
        let found = crate::cam::collide::scan(&r.job, &original);
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} line {:?}: {}", h.kind, h.toolpath, h.line, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
    }

    // ---- machines that cut right through ----

    fn plate_with_a_window() -> Job {
        let mut j = Job::default();
        j.name = "Sheet".into();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.geometry.chains.push(Chain { pts: vec![[30.0, 20.0], [70.0, 20.0], [70.0, 40.0], [30.0, 40.0]], closed: true, ..Default::default() });
        j.stock.thickness = 6.0;
        j.place();
        j
    }

    /// The size of an outline: across and up.
    fn span(c: &Chain) -> [f64; 2] {
        let (lo, hi) = c.bounds().unwrap();
        [hi[0] - lo[0], hi[1] - lo[1]]
    }

    /// Where a posted torch program pierces, and the ends of each cut: (pierce, first point of the cut, last).
    fn pierces(text: &str) -> Vec<([f64; 2], [f64; 2], [f64; 2])> {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        let flat = |s: &crate::gcode::interp::Segment| (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]) > 1e-9;
        let mut out: Vec<([f64; 2], [f64; 2], [f64; 2])> = Vec::new();
        let mut cutting = false;
        for s in a.segments.iter() {
            if s.kind == MoveKind::Rapid {
                cutting = false;
            } else if flat(s) {
                if !cutting {
                    out.push(([s.from[0], s.from[1]], [s.to[0], s.to[1]], [s.to[0], s.to[1]]));
                }
                out.last_mut().unwrap().2 = [s.to[0], s.to[1]];
                cutting = true;
            }
        }
        out
    }

    fn again(text: &str) -> Recreated {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        from_program(text, &a, "Sheet").expect("a job")
    }

    #[test]
    fn a_plasma_laser_or_waterjet_job_is_made_again_from_its_program() {
        use crate::cam::torch::{TorchJob, TorchKind};
        use crate::cam::wire::inside;
        for (kind, named) in [(TorchKind::Plasma, "plasma"), (TorchKind::Laser, "laser"), (TorchKind::Waterjet, "waterjet")] {
            let mut j = plate_with_a_window();
            j.torch = Some(TorchJob { kerf: 1.2, feed: 1800.0, ..TorchJob::new(kind) });
            j.ops.push(Op { chains: vec![0], name: "Part".into(), ..Op::new(OpKind::Contour) });
            j.ops.push(Op { chains: vec![1], name: "Window".into(), side: Side::Inside, ..Op::new(OpKind::Contour) });
            let text = crate::cam::post(&j).text;
            let r = again(&text);
            // the machine it is for, its kerf and its feed, read from the program: and how it leads into a cut
            // and runs past its start, read from the cuts
            let t = r.job.torch.as_ref().expect("a torch job");
            let was = j.torch.as_ref().unwrap();
            assert_eq!((t.kind, t.kerf, t.feed, t.comp_control), (kind, 1.2, 1800.0, false));
            assert!((t.lead - was.lead).abs() < 0.002 && (t.overcut - was.overcut).abs() < 0.002, "{} {}", t.lead, t.overcut);
            // the window is a hole, cut round its inside; the part is cut round its outside: told from where each is pierced
            assert_eq!(r.job.ops.iter().map(|o| (o.name.as_str(), o.side, o.chains.len())).collect::<Vec<_>>(), vec![("Window", Side::Inside, 1), ("Part", Side::Outside, 1)]);
            // each comes back as one closed outline, its lead-in and overrun left off, and at its true size:
            // the half kerf the program allows for taken off again
            let (window, part) = (&r.job.geometry.chains[r.job.ops[0].chains[0]], &r.job.geometry.chains[r.job.ops[1].chains[0]]);
            assert!(window.closed && part.closed);
            let (w, p) = (span(window), span(part));
            assert!((w[0] - 40.0).abs() < 0.05 && (w[1] - 20.0).abs() < 0.05, "{:?}", w);
            assert!((p[0] - 100.0).abs() < 0.05 && (p[1] - 60.0).abs() < 0.05, "{:?}", p);
            assert!((window.area().abs() - 800.0).abs() < 1.0 && (part.area().abs() - 6000.0).abs() < 1.0, "{} {}", window.area(), part.area());
            assert!(r.notes.iter().any(|n| n.contains("part's own lines")) && r.notes.iter().any(|n| n.contains("How thick")), "{named}: {:?}", r.notes);
            // Posted again from the job it is the same work. Each cut is pierced in the scrap, a lead-in away
            // from its line, never on the line: inside the window, outside the part.
            let posted = crate::cam::post(&r.job);
            assert!(posted.summary.iter().all(|s| s.is_some()));
            let (first, second) = (pierces(&text), pierces(&posted.text));
            assert_eq!((first.len(), second.len()), (2, 2), "{}", posted.text);
            let drawn = |k: usize| &j.geometry.chains[k].pts;
            for (cuts, what) in [(&first, "the program"), (&second, "the job made from it")] {
                assert!(inside(cuts[0].0, drawn(1)), "{what}: the window is pierced inside it, {:?}", cuts[0].0);
                assert!(!inside(cuts[1].0, drawn(0)), "{what}: the part is pierced outside it, {:?}", cuts[1].0);
                for (c, k) in cuts.iter().zip([1usize, 0]) {
                    let off = crate::cam::wire::to_edge(c.0, drawn(k));
                    assert!((off - (was.lead + 0.6)).abs() < 0.05, "{what}: pierced {off} from the line");
                    // and the cut itself runs half a kerf off the line that is drawn
                    assert!((crate::cam::wire::to_edge(c.1, drawn(k)) - 0.6).abs() < 0.05, "{what}");
                }
            }
            // and each is begun where the program begins it, to a few hundredths
            for (a, b) in first.iter().zip(&second) {
                assert!(crate::cam::wire::far(a.0, b.0) < 0.05 && crate::cam::wire::far(a.1, b.1) < 0.05, "{named}: pierced at {:?} in the program, {:?} in the job", a.0, b.0);
            }
            // as much is cut, to a tenth of a millimetre in each cut
            let (one, two) = (crate::cam::post(&j).summary, posted.summary);
            let cut = |s: &Vec<Option<(f64, usize)>>| -> f64 { s.iter().flatten().map(|c| c.0).sum() };
            assert!((cut(&one) - cut(&two)).abs() < 0.2, "{} {}", cut(&one), cut(&two));
        }
    }

    #[test]
    fn a_sheet_cut_is_begun_where_the_program_begins_it() {
        use crate::cam::torch::{TorchJob, TorchKind};
        use crate::cam::wire::far;
        // a part begun part of the way up its right side, and a window begun at a corner: neither is where
        // a job begins a cut if it is left to choose
        let mut j = Job::default();
        j.name = "Sheet".into();
        j.geometry.chains.push(Chain { pts: vec![[100.0, 20.0], [100.0, 60.0], [0.0, 60.0], [0.0, 0.0], [100.0, 0.0]], closed: true, ..Default::default() });
        j.geometry.chains.push(Chain { pts: vec![[30.0, 40.0], [30.0, 20.0], [70.0, 20.0], [70.0, 40.0]], closed: true, ..Default::default() });
        j.stock.thickness = 6.0;
        j.place();
        j.torch = Some(TorchJob { kerf: 1.0, ..TorchJob::new(TorchKind::Plasma) });
        j.ops.push(Op { chains: vec![0], name: "Part".into(), start_first: true, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], name: "Window".into(), side: Side::Inside, start_first: true, ..Op::new(OpKind::Contour) });
        let text = crate::cam::post(&j).text;
        let first = pierces(&text);
        // (the window first: begun at its corner, the lead-in straight out of the corner; then the part, begun on its right side)
        assert_eq!(first.len(), 2);
        assert!(far(first[0].1, [30.5, 39.5]) < 0.05 && first[0].0[0] - first[0].1[0] > 2.5 && first[0].1[1] - first[0].0[1] > 2.5 && (far(first[0].0, first[0].1) - 5.0).abs() < 0.01, "{:?}", first[0]);
        assert!(far(first[1].1, [100.5, 20.0]) < 0.02 && far(first[1].0, [105.5, 20.0]) < 0.02, "{:?}", first[1]);
        // left to choose, it begins both in the middle of a long side
        let mut free = j.clone();
        for o in &mut free.ops {
            o.start_first = false;
        }
        let chosen = pierces(&crate::cam::post(&free).text);
        assert!(far(chosen[1].1, first[1].1) > 20.0 && far(chosen[0].1, first[0].1) > 10.0);
        // made again from the program, the job begins each cut where the program does, and says so
        let r = again(&text);
        assert!(r.job.ops.iter().all(|o| o.start_first), "{:?}", r.job.ops.iter().map(|o| (&o.name, o.start_first)).collect::<Vec<_>>());
        let begins = [r.job.geometry.chains[r.job.ops[0].chains[0]].pts[0], r.job.geometry.chains[r.job.ops[1].chains[0]].pts[0]];
        // (the window's corner comes back as round as the cut is wide: its outline begins on that round)
        assert!(far(begins[0], [30.0, 40.0]) < 0.35 && far(begins[1], [100.0, 20.0]) < 0.02, "{:?}", begins);
        let second = pierces(&crate::cam::post(&r.job).text);
        assert_eq!(second.len(), 2);
        // (to a few hundredths on a side; at a corner, which the kerf's offset rounds, to a few tenths)
        for ((a, b), near) in first.iter().zip(&second).zip([0.3, 0.05]) {
            assert!(far(a.0, b.0) < near && far(a.1, b.1) < 0.05 && far(a.2, b.2) < 0.05, "pierced at {:?} in the program, {:?} in the job", a, b);
        }
        assert!(r.notes.iter().any(|n| n.contains("begun where the program begins it")), "{:?}", r.notes);
    }

    #[test]
    fn a_torch_program_that_leaves_the_kerf_to_the_control_keeps_its_lines() {
        use crate::cam::torch::{TorchJob, TorchKind};
        let mut j = plate_with_a_window();
        j.torch = Some(TorchJob { kerf: 1.2, comp_control: true, ..TorchJob::new(TorchKind::Plasma) });
        j.ops.push(Op { chains: vec![0], name: "Part".into(), ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], name: "Window".into(), side: Side::Inside, ..Op::new(OpKind::Contour) });
        let text = crate::cam::post(&j).text;
        assert!(text.contains("G41 D1") || text.contains("G42 D1"), "{text}");
        let r = again(&text);
        let t = r.job.torch.as_ref().unwrap();
        assert!(t.comp_control && t.kerf == 1.2, "{:?}", t);
        assert_eq!(r.job.ops.iter().map(|o| o.side).collect::<Vec<_>>(), vec![Side::Inside, Side::Outside]);
        // the lines the program follows are the part's own: nothing is taken off them
        let (w, p) = (span(&r.job.geometry.chains[r.job.ops[0].chains[0]]), span(&r.job.geometry.chains[r.job.ops[1].chains[0]]));
        assert!((w[0] - 40.0).abs() < 1e-6 && (w[1] - 20.0).abs() < 1e-6 && (p[0] - 100.0).abs() < 1e-6 && (p[1] - 60.0).abs() < 1e-6, "{:?} {:?}", w, p);
        assert!(r.notes.iter().any(|n| n.contains("leaves the kerf to the control")), "{:?}", r.notes);
        // and the job posts the same program again, line for line, but for where it starts each cut
        let posted = crate::cam::post(&r.job).text;
        assert_eq!(posted.matches("G41 D1").count() + posted.matches("G42 D1").count(), 2, "{posted}");
        assert_eq!(pierces(&posted).len(), 2);
    }

    #[test]
    fn a_torch_program_that_does_not_say_its_kerf_is_followed_as_it_is() {
        // a laser program from somewhere else: a 30 mm square hole pierced 3 mm inside it, no word of the kerf
        let text = "%\n(LASER)\nG21 G90\nG0 X15. Y3.\nM3\nG1 X15. Y0. F900.\nG1 X30. Y0.\nG1 X30. Y30.\nG1 X0. Y30.\nG1 X0. Y0.\nG1 X15. Y0.\nM5\nM30\n%\n";
        let r = again(text);
        let t = r.job.torch.as_ref().unwrap();
        assert_eq!((t.kerf, t.lead, t.overcut, t.feed), (0.0, 3.0, 0.0, 900.0));
        assert_eq!(r.job.ops[0].side, Side::Inside);
        let s = span(&r.job.geometry.chains[r.job.ops[0].chains[0]]);
        assert!((s[0] - 30.0).abs() < 1e-9 && (s[1] - 30.0).abs() < 1e-9);
        assert!(r.notes.iter().any(|n| n.contains("does not say how wide")), "{:?}", r.notes);
        // posted from the job, the cut is on the same lines and is led into from inside the hole
        let cuts = pierces(&crate::cam::post(&r.job).text);
        assert_eq!(cuts.len(), 1);
        let (at, start) = (cuts[0].0, cuts[0].1);
        assert!(at[0] > 2.9 && at[0] < 27.1 && at[1] > 2.9 && at[1] < 27.1, "{:?}", at);
        assert!([start[0], start[1], 30.0 - start[0], 30.0 - start[1]].iter().any(|d| d.abs() < 1e-6), "{:?}", start);
        // A program with nothing to tell its toolpaths apart is one toolpath to look at: with a hole and the
        // part round it in it, it comes back as two, one for each side, since a toolpath cuts on one side.
        let both = text.replace("M30", "G0 X20. Y-13.\nM3\nG1 X20. Y-10.\nG1 X-10. Y-10.\nG1 X-10. Y40.\nG1 X40. Y40.\nG1 X40. Y-10.\nG1 X20. Y-10.\nM5\nM30");
        let r = again(&both);
        assert_eq!(r.job.ops.iter().map(|o| o.side).collect::<Vec<_>>(), vec![Side::Inside, Side::Outside], "{:?}", r.job.ops.iter().map(|o| &o.name).collect::<Vec<_>>());
        assert!(r.job.ops[0].name.ends_with(", holes") && r.job.ops[1].name.ends_with(", parts"), "{:?}", r.job.ops.iter().map(|o| &o.name).collect::<Vec<_>>());
        assert_eq!(r.summary.len(), 2);
        assert_eq!(pierces(&crate::cam::post(&r.job).text).len(), 2);
    }

    #[test]
    fn a_torch_cut_pierced_on_its_line_or_stopped_short_is_read_for_what_it_is() {
        // pierced on its own line: the side cannot be told, and it is cut on the line as it was
        let on = burn(&[[0.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0], [0.0, 0.0]]);
        assert!(on.closed && on.side == Side::On && on.lead == 0.0 && on.joint == 0.0 && on.pts.len() == 4);
        // led into from outside, and stopped 1.5 mm short of its start: a joint
        let tab = burn(&[[15.0, -4.0], [15.0, 0.0], [0.0, 0.0], [0.0, 30.0], [30.0, 30.0], [30.0, 0.0], [16.5, 0.0]]);
        assert!(tab.closed && tab.side == Side::Outside, "{:?}", tab.side);
        assert!((tab.lead - 4.0).abs() < 1e-9 && (tab.joint - 1.5).abs() < 1e-9 && tab.over == 0.0, "{} {}", tab.lead, tab.joint);
        // led into from inside, and run 2 mm past its start
        let over = burn(&[[15.0, 5.0], [15.0, 0.0], [30.0, 0.0], [30.0, 30.0], [0.0, 30.0], [0.0, 0.0], [15.0, 0.0], [17.0, 0.0]]);
        assert!(over.side == Side::Inside && (over.lead - 5.0).abs() < 1e-9 && (over.over - 2.0).abs() < 1e-9 && over.joint == 0.0);
        // a slit round three sides of a tongue, its ends near each other, is a slit: it was not heading for its start
        let tongue = burn(&[[0.0, 0.0], [0.0, 40.0], [5.0, 40.0], [5.0, 0.0]]);
        assert!(!tongue.closed && tongue.side == Side::On && tongue.pts.len() == 4);
        // and a joint comes back as the toolpath's joint, the piece left held in the sheet when the job posts again
        use crate::cam::torch::{TorchJob, TorchKind};
        let mut j = plate_with_a_window();
        j.torch = Some(TorchJob { kerf: 1.2, ..TorchJob::new(TorchKind::Waterjet) });
        j.ops.push(Op { chains: vec![0], name: "Part".into(), wire_tab: 2.0, ..Op::new(OpKind::Contour) });
        let text = crate::cam::post(&j).text;
        let r = again(&text);
        assert_eq!((r.job.ops[0].side, r.job.ops[0].wire_tab), (Side::Outside, 2.0), "{text}");
        assert!(r.notes.iter().any(|n| n.contains("joint")), "{:?}", r.notes);
        let cuts = pierces(&crate::cam::post(&r.job).text);
        assert!((crate::cam::wire::far(cuts[0].1, cuts[0].2) - 2.0).abs() < 0.05, "{:?}", cuts);
    }

    /// Every kind of work a lathe job does with a driven tool, besides following a 3D model, comes back from
    /// the program the job posts as the same toolpath, set the same: and posts the same lines again.
    #[test]
    fn keyways_side_flats_pockets_and_face_slots_are_made_again() {
        use crate::cam::turn::{TurnJob, TurnKind, TurnOp};
        // a stepped shaft: 20 diameter at the front, 30 diameter from Z-30 to Z-50
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[50.0, 0.0], [50.0, 10.0], [20.0, 10.0], [20.0, 15.0], [0.0, 15.0], [0.0, 0.0]], closed: false });
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        let named = |name: &str, op: TurnOp| TurnOp { name: name.into(), ..op };
        let live = vec![
            named("Keyway", TurnOp { at_z: -34.0, to_z: -46.0, angle: 90.0, depth: 3.0, cut_depth: 1.5, ..TurnOp::new(TurnKind::Keyway) }),
            named("Keyway from the far end", TurnOp { at_z: -46.0, to_z: -34.0, count: 2, depth: 2.0, cut_depth: 2.0, ..TurnOp::new(TurnKind::Keyway) }),
            named("Winding keyway", TurnOp { at_z: -34.0, to_z: -46.0, sweep: 90.0, depth: 2.0, cut_depth: 2.0, angle: 10.0, ..TurnOp::new(TurnKind::Keyway) }),
            named("Wide keyway", TurnOp { at_z: -34.0, to_z: -46.0, slot: 8.0, depth: 3.0, cut_depth: 3.0, ..TurnOp::new(TurnKind::Keyway) }),
            named("Side flats", TurnOp { across: 24.0, at_z: -34.0, to_z: -46.0, cut_depth: 1.5, ..TurnOp::new(TurnKind::SideFlat) }),
            named("Flats off the front", TurnOp { across: 16.0, at_z: 0.0, to_z: -12.0, cut_depth: 2.0, count: 4, angle: 45.0, ..TurnOp::new(TurnKind::SideFlat) }),
            named("Side flats in circles", TurnOp { across: 24.0, at_z: -34.0, to_z: -46.0, cut_depth: 3.0, trochoidal: true, ..TurnOp::new(TurnKind::SideFlat) }),
            named("Pocket", TurnOp { span: 12.0, at_z: -33.0, to_z: -47.0, depth: 2.0, cut_depth: 1.0, angle: 90.0, ..TurnOp::new(TurnKind::SidePocket) }),
            named("Pocket in circles", TurnOp { span: 20.0, at_z: -33.0, to_z: -47.0, depth: 2.0, cut_depth: 1.0, angle: 270.0, trochoidal: true, ..TurnOp::new(TurnKind::SidePocket) }),
            named("Face slot", TurnOp { circle: 12.0, sweep: 120.0, depth: 2.0, cut_depth: 1.0, ..TurnOp::new(TurnKind::FaceSlot) }),
            named("Ring", TurnOp { circle: 12.0, sweep: 360.0, depth: 1.0, cut_depth: 1.0, ..TurnOp::new(TurnKind::FaceSlot) }),
            named("Two slots the other way", TurnOp { circle: 10.0, sweep: -90.0, count: 2, angle: 30.0, depth: 1.5, cut_depth: 1.5, ..TurnOp::new(TurnKind::FaceSlot) }),
            named("Hexagon in circles", TurnOp { across: 16.0, depth: 6.0, cut_depth: 6.0, count: 6, trochoidal: true, ..TurnOp::new(TurnKind::Flats) }),
        ];
        t.ops = vec![TurnOp::new(TurnKind::Rough), TurnOp::new(TurnKind::Finish)];
        t.ops.extend(live.iter().cloned());
        j.turn = Some(t);
        j.post.info = false;
        let first = crate::cam::post(&j);
        assert!(first.notes.is_empty(), "{:?}", first.notes);
        let a = crate::gcode::analyze(&first.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(&first.text, &a, "Shaft").expect("a lathe job");
        let made = r.job.turn.as_ref().expect("a turning job");
        assert!(!r.notes.iter().any(|n| n.contains("not made again")), "{:?}", r.notes);
        // (the diameters the driven tools cut into come back true: 20 at the front, 30 behind it)
        assert!((made.radius(-10.0) - 10.0).abs() < 1e-4 && (made.radius(-40.0) - 15.0).abs() < 1e-4, "{} {}", made.radius(-10.0), made.radius(-40.0));
        for want in &live {
            let got = made.ops.iter().find(|o| o.name == want.name).unwrap_or_else(|| panic!("{} is not made again: {:?}", want.name, made.ops.iter().map(|o| &o.name).collect::<Vec<_>>()));
            let same = |a: f64, b: f64| (a - b).abs() < 0.011;
            assert_eq!((got.kind, got.count, got.trochoidal, got.tool), (want.kind, want.count, want.trochoidal, want.tool), "{}", want.name);
            for (what, a, b) in [("angle", got.angle, want.angle), ("width", got.width, want.width), ("feed", got.feed_min, want.feed_min), ("rpm", got.rpm, want.rpm), ("cut depth", got.cut_depth, want.cut_depth), ("sweep", got.sweep, want.sweep)] {
                assert!(same(a, b), "{}: {what} {a}, was {b}", want.name);
            }
            // (what each kind is set by)
            let sized: Vec<(&str, f64, f64)> = match want.kind {
                TurnKind::Keyway => vec![("from", got.at_z, want.at_z), ("to", got.to_z, want.to_z), ("depth", got.depth, want.depth), ("slot", got.slot, want.slot)],
                TurnKind::SideFlat => vec![("from", got.at_z, want.at_z), ("to", got.to_z, want.to_z), ("across", got.across, want.across)],
                TurnKind::SidePocket => vec![("from", got.at_z, want.at_z), ("to", got.to_z, want.to_z), ("depth", got.depth, want.depth), ("span", got.span, want.span)],
                TurnKind::FaceSlot => vec![("circle", got.circle, want.circle), ("depth", got.depth, want.depth)],
                _ => vec![("across", got.across, want.across), ("depth", got.depth, want.depth)],
            };
            for (what, a, b) in sized {
                assert!(same(a, b), "{}: {what} {a}, was {b}", want.name);
            }
        }
        // posted again from the job, each of them is the same lines as before
        let mut again = r.job.clone();
        again.post.info = false;
        let second = crate::cam::post(&again);
        let lines_of = |text: &str, name: &str| -> Vec<String> {
            let head = format!("( {} )", name.to_uppercase());
            text.lines().skip_while(|l| l.trim() != head).skip(1).take_while(|l| !l.trim_start().starts_with("( ")).filter(|l| !l.starts_with('T') && !l.starts_with("G0 X") || l.contains('C')).map(str::to_string).collect()
        };
        for want in &live {
            let (was, now) = (lines_of(&first.text, &want.name), lines_of(&second.text, &want.name));
            assert!(was.len() > 3 && was == now, "{}:\n{}\n-- posted again as --\n{}", want.name, was.join("\n"), now.join("\n"));
        }
    }

    /// Two programs made one, as a program that does one part on G54 and another on G55: the first as it
    /// is, without its end, then the second from its work offset on.
    /// A 30 mm bar 40 long with a flat on it from 10 to 30 back from its front, 10 from the centre line, facing
    /// `facing` degrees round from the top towards +Y.
    fn bar_with_a_flat(facing: f64) -> crate::cam::Geometry {
        let section = |flat: bool| -> Vec<[f32; 2]> {
            (0..144)
                .map(|k| {
                    let a = k as f64 / 144.0 * std::f64::consts::TAU;
                    let off = (a - facing.to_radians()).cos();
                    let r = if flat && off > 10.0 / 15.0 { 10.0 / off } else { 15.0 };
                    [(r * a.sin()) as f32, (r * a.cos()) as f32]
                })
                .collect()
        };
        let mut m = Mesh::default();
        let mut skin = |x0: f32, x1: f32, flat: bool| {
            let s = section(flat);
            for k in 0..s.len() {
                let (p, q) = (s[k], s[(k + 1) % s.len()]);
                m.tris.push([[x0, p[0], p[1]], [x1, p[0], p[1]], [x1, q[0], q[1]]]);
                m.tris.push([[x0, p[0], p[1]], [x1, q[0], q[1]], [x0, q[0], q[1]]]);
            }
        };
        skin(0.0, 10.0, false);
        skin(10.0, 30.0, true);
        skin(30.0, 40.0, false);
        crate::cam::Geometry { model: Some(m), ..Default::default() }
    }

    /// What a lathe program does with a driven tool square to the part: how many cuts, how far they go, the least
    /// distance from the centre line and the spindle's angle there, and how far along the part they reach.
    fn radial_cuts(a: &crate::gcode::Analysis) -> (usize, f64, f64, f64, [f64; 2]) {
        use crate::gcode::interp::MODE_LIVE_RADIAL;
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && s.mode == MODE_LIVE_RADIAL).collect();
        let long: f64 = cuts.iter().map(|s| ((s.to[0] - s.from[0]).powi(2) + (s.to[2] - s.from[2]).powi(2) + ((s.rot_to[0] - s.rot_from[0]) as f64).to_radians().powi(2) * s.to[2] * s.to[2]).sqrt()).sum();
        let low = cuts.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min);
        // (the middle of the angles it is lowest at)
        let at: Vec<f64> = cuts.iter().filter(|s| s.to[2] < low + 0.02).map(|s| (s.rot_to[0] as f64).rem_euclid(360.0)).collect();
        let at_low = (at.iter().copied().fold(f64::MAX, f64::min) + at.iter().copied().fold(f64::MIN, f64::max)) / 2.0;
        (cuts.len(), long, low, at_low, [cuts.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min), cuts.iter().map(|s| s.to[0]).fold(f64::MIN, f64::max)])
    }

    /// Free-form milling comes back with the shape it leaves: a model, and a toolpath that follows it.
    #[test]
    fn free_form_milling_is_made_again_with_the_shape_it_leaves() {
        use crate::cam::turn::{TurnJob, TurnKind, TurnOp};
        let lathe = crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 };
        for (name, want) in [
            ("Rings", TurnOp { stepover: 0.5, ..TurnOp::new(TurnKind::FreeForm) }),
            ("Lines", TurnOp { stepover: 0.25, along: true, cut_depth: 3.0, feed_min: 240.0, rpm: 5000.0, ..TurnOp::new(TurnKind::FreeForm) }),
            ("Circles", TurnOp { trochoidal: true, loop_step: 0.2, ..TurnOp::new(TurnKind::FreeForm) }),
        ] {
            // the flat faces 40 degrees round from the top: the spindle is at C320 when the tool is square to it
            let mut j = Job { geometry: bar_with_a_flat(40.0), ..Default::default() };
            let mut t = TurnJob::default();
            t.rebuild(&j.geometry);
            t.ops = vec![TurnOp::new(TurnKind::Rough), TurnOp::new(TurnKind::Finish), TurnOp { name: "Mill the flat".into(), ..want.clone() }, TurnOp::new(TurnKind::PartOff)];
            j.turn = Some(t);
            j.post.info = false;
            let first = crate::cam::post(&j);
            assert!(first.notes.is_empty(), "{name}: {:?}", first.notes);
            let a = crate::gcode::analyze(&first.text, &lathe);
            let r = from_program(&first.text, &a, "Flat").expect("a lathe job");
            assert!(!r.notes.iter().any(|n| n.contains("not made again")), "{name}: {:?}", r.notes);
            assert!(r.notes.iter().any(|n| n.contains("free-form") && n.contains("3D model")), "{name}: {:?}", r.notes);
            let (orig, made) = (j.turn.as_ref().unwrap(), r.job.turn.as_ref().expect("a turning job"));
            assert_eq!(made.ops.iter().map(|o| o.kind).collect::<Vec<_>>(), vec![TurnKind::Rough, TurnKind::Finish, TurnKind::FreeForm, TurnKind::PartOff], "{name}");
            // ---- the toolpath: the same tool, the same way round, the same steps and layers, feed and speed ----
            let got = &made.ops[2];
            assert_eq!((got.name.as_str(), got.along, got.trochoidal, got.width, got.feed_min, got.rpm, got.tool), ("Mill the flat", want.along, want.trochoidal, want.width, want.feed_min, want.rpm, want.tool), "{name}");
            assert!((got.cut_depth - want.cut_depth).abs() < 1e-3, "{name}: layers of {}, were {}", got.cut_depth, want.cut_depth);
            if want.trochoidal {
                assert!((got.loop_step - want.loop_step).abs() < 0.011, "{name}: circles {} apart, were {}", got.loop_step, want.loop_step);
            } else {
                assert!((got.stepover - want.stepover).abs() < 1e-3, "{name}: a step-over of {}, was {}", got.stepover, want.stepover);
            }
            // ---- the turned shape: the same bar, as long, and as big all the way along (behind the corner
            // of the front face, which comes back as round as the tool's nose went round it) ----
            assert!((orig.length() - made.length()).abs() < 1e-6, "{name}: {} long, was {}", made.length(), orig.length());
            let off = (10..790).map(|k| -(k as f64) * 0.05 - 0.025).map(|z| (orig.radius(z) - made.radius(z)).abs()).fold(0.0, f64::max);
            assert!(off < 1e-4, "{name}: the turned shape is {off} out");
            // ---- the model: round where the bar is round, and the flat where it is, at the angle it is at ----
            let model = r.job.geometry.model.as_ref().expect("a model");
            let surface = |c: f64| {
                let off = (c + 40.0).to_radians().cos();
                if off > 10.0 / 15.0 { 10.0 / off } else { 15.0 }
            };
            // (looked at where the passes are on the flat: rings 3 mm apart are, from Z-25 to Z-16; the ball rides up
            // over the flat's ends on the rings either side, and what is between those and the flat is what the
            // program leaves, not the flat)
            let window = if want.along || want.trochoidal { (-26.5, -13.5) } else { (-25.0, -16.0) };
            let (mut worst, mut lowest, mut seen) = (0.0f64, f64::MAX, 0usize);
            for v in model.tris.iter().flatten() {
                let (z, rho, c) = (v[0] as f64, (v[1] as f64).hypot(v[2] as f64), (-(v[1] as f64)).atan2(v[2] as f64).to_degrees());
                if rho < 0.5 {
                    continue;
                }
                if z < window.1 && z > window.0 {
                    worst = worst.max((rho - surface(c)).abs());
                    lowest = lowest.min(rho);
                    seen += 1;
                } else if (z < -1.0 && z > -6.0) || (z < -34.0 && z > -38.0) {
                    assert!((rho - 15.0).abs() < 0.01, "{name}: {rho} at Z{z}");
                }
            }
            assert!(seen > 10_000 && worst < if want.trochoidal { 0.17 } else { 0.12 } && (lowest - 10.0).abs() < 0.01, "{name}: the model is {worst} out over {seen} points, and {lowest} from the centre line at its least");
            // ---- the job's own program mills the same: as many cuts (lines along the part have more points
            // on the round the ball leaves at the flat's ends than on the square ends of the model the
            // program was posted from), as far, as deep, at the same angle, over the same stretch ----
            let mut again = r.job.clone();
            again.post.info = false;
            let second = crate::cam::post(&again);
            assert!(second.notes.is_empty(), "{name}: {:?}", second.notes);
            let (was, now) = (radial_cuts(&a), radial_cuts(&crate::gcode::analyze(&second.text, &lathe)));
            let within = |a: f64, b: f64, part: f64| (a - b).abs() <= part * b.abs();
            assert!(within(now.0 as f64, was.0 as f64, if want.along { 0.12 } else { 0.01 }) && within(now.1, was.1, 0.05), "{name}: {now:?}, was {was:?}");
            assert!((now.2 - was.2).abs() < 0.02 && (now.2 - 10.0).abs() < 0.02 && (now.3 - was.3).abs() < 1.0 && (now.3 - 320.0).abs() < 3.0, "{name}: {now:?}, was {was:?}");
            assert!((now.4[0] - was.4[0]).abs() < 0.3 && (now.4[1] - was.4[1]).abs() < 1.6, "{name}: {now:?}, was {was:?}");
            // and it does not cut into the model it was made with
            let found = crate::cam::collide::scan(&r.job, &second);
            let into: Vec<String> = found.hits.iter().filter(|h| h.kind == crate::cam::collide::HitKind::Gouge).map(|h| format!("{} line {:?}: {}", h.toolpath, h.line, h.says())).collect();
            assert!(into.is_empty(), "{name}: {:#?}", into);
        }
    }

    /// The sample camshaft: turned, its cam milled free-form, and parted off. From the program alone the job comes
    /// back with the cam on it.
    #[test]
    fn a_camshaft_program_comes_back_with_its_cam() {
        use crate::cam::turn::{TurnJob, TurnKind, TurnOp};
        let lathe = crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 };
        let mut j = Job { geometry: crate::cam::Geometry { model: Some(crate::cam::mesh::load("stl", include_bytes!("../../samples/camshaft.stl")).unwrap()), ..Default::default() }, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        t.ops = vec![TurnOp::new(TurnKind::Rough), TurnOp::new(TurnKind::Finish), TurnOp { stepover: 0.25, ..TurnOp::new(TurnKind::FreeForm) }, TurnOp::new(TurnKind::PartOff)];
        j.turn = Some(t);
        j.post.info = false;
        let first = crate::cam::post(&j);
        assert!(first.notes.is_empty(), "{:?}", first.notes);
        let a = crate::gcode::analyze(&first.text, &lathe);
        let r = from_program(&first.text, &a, "Camshaft").expect("a lathe job");
        assert!(!r.notes.iter().any(|n| n.contains("not made again")), "{:?}", r.notes);
        let (orig, made) = (j.turn.as_ref().unwrap(), r.job.turn.as_ref().expect("a turning job"));
        // the nose, the cam (as big as the top of its lobe: that is what turning leaves) and the flange
        assert!((made.length() - orig.length()).abs() < 0.051, "{} {}", made.length(), orig.length());
        // (to within what the finishing pass itself is out by, where it runs a long diameter in with the round of its corner)
        for z in [-10.0, -30.0, -50.0] {
            assert!((made.radius(z) - orig.radius(z)).abs() < 0.03, "{} at Z{z}, was {}", made.radius(z), orig.radius(z));
        }
        let got = made.ops.iter().find(|o| o.kind == TurnKind::FreeForm).expect("free-form milling");
        assert!((got.stepover - 0.25).abs() < 1e-3 && (got.cut_depth - 2.0).abs() < 1e-3 && !got.along && !got.trochoidal, "{:?}", (got.stepover, got.cut_depth, got.along, got.trochoidal));
        // the job's own program mills the cam as the first one does: down to its base circle, 9 from the centre
        // line, opposite the lobe
        let mut again = r.job.clone();
        again.post.info = false;
        let second = crate::cam::post(&again);
        assert!(second.notes.is_empty(), "{:?}", second.notes);
        let (was, now) = (radial_cuts(&a), radial_cuts(&crate::gcode::analyze(&second.text, &lathe)));
        assert!((now.2 - was.2).abs() < 0.03 && (now.2 - 9.0).abs() < 0.15 && (now.4[0] - was.4[0]).abs() < 0.3 && (now.4[1] - was.4[1]).abs() < 0.3, "{now:?}, was {was:?}");
        assert!((now.0 as f64 - was.0 as f64).abs() < 0.03 * was.0 as f64 && (now.1 - was.1).abs() < 0.03 * was.1, "{now:?}, was {was:?}");
        // and the lobe is where it was: the tool's tip is at the same distance out at each angle, half way along the cam
        let tips = |a: &crate::gcode::Analysis| -> Vec<(f64, f64)> {
            use crate::gcode::interp::MODE_LIVE_RADIAL;
            let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && s.mode == MODE_LIVE_RADIAL && (s.to[0] + 33.0).abs() < 2.0).collect();
            // (the lowest the tip gets in each ten degrees round: the last time over)
            (0..36).map(|k| (k as f64 * 10.0, cuts.iter().filter(|s| ((s.rot_to[0] as f64).rem_euclid(360.0) / 10.0) as usize == k).map(|s| s.to[2]).fold(f64::MAX, f64::min))).collect()
        };
        let (was, now) = (tips(&a), tips(&crate::gcode::analyze(&second.text, &lathe)));
        let off = was.iter().zip(&now).filter(|(a, b)| a.1 < f64::MAX && b.1 < f64::MAX).map(|(a, b)| (a.1 - b.1).abs()).fold(0.0, f64::max);
        assert!(was.iter().filter(|t| t.1 < f64::MAX).count() > 20 && off < 0.2, "{off}: {now:?}, was {was:?}");
    }

    fn one_after_the_other(first: &str, second: &str) -> String {
        let head = first.trim_end().trim_end_matches('%').trim_end().trim_end_matches("M30").to_string();
        let rest = &second[second.find("G55\n").expect("the second program is on G55")..];
        format!("{}{}", head, rest)
    }

    #[test]
    fn a_sheet_or_wire_program_on_two_work_offsets_comes_back_as_two_setups() {
        use crate::cam::torch::{TorchJob, TorchKind};
        use crate::cam::wire::WireJob;
        for wire in [false, true] {
            // a 100 x 60 plate with a window on G54, and a 50 x 30 plate on G55
            let mut one = plate_with_a_window();
            let mut two = Job::default();
            two.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [50.0, 0.0], [50.0, 30.0], [0.0, 30.0]], closed: true, ..Default::default() });
            two.stock.thickness = 6.0;
            two.wcs = 55;
            two.place();
            for j in [&mut one, &mut two] {
                if wire {
                    j.wire = Some(WireJob::default());
                } else {
                    j.torch = Some(TorchJob { kerf: 1.0, ..TorchJob::new(TorchKind::Laser) });
                }
                j.ops.push(Op { chains: vec![0], name: "Part".into(), ..Op::new(OpKind::Contour) });
            }
            one.ops.push(Op { chains: vec![1], name: "Window".into(), side: Side::Inside, ..Op::new(OpKind::Contour) });
            let text = one_after_the_other(&crate::cam::post(&one).text, &crate::cam::post(&two).text);
            let r = again(&text);
            let what = if wire { "wire" } else { "laser" };
            assert_eq!(r.job.setups.iter().map(|s| (s.name.as_str(), s.wcs, s.ops.len())).collect::<Vec<_>>(), vec![("G54", 54, 2), ("G55", 55, 1)], "{what}: {:?}", r.notes);
            assert_eq!(r.stations.len(), 2);
            assert_eq!(r.job.wire.is_some(), wire);
            assert_eq!(r.job.torch.is_some(), !wire);
            assert!(r.notes[0].contains("each is made again as a setup of its own") && r.notes[0].contains("one drawing"), "{:?}", r.notes);
            // drawn apart: the second part is moved along X, clear of the first
            assert!(r.job.setups[1].placement.picked_xy[0] >= 110.0, "{what}: {:?}", r.job.setups[1].placement);
            // each setup has its own part, its own stock round it, and its zero where the program has it
            let mut j = r.job.clone();
            for (k, size) in [[100.0, 60.0], [50.0, 30.0]].into_iter().enumerate() {
                j.activate(k);
                let (lo, hi) = j.stock_box.expect("a stock");
                let side = j.stock.side;
                assert!((lo[0] + side).abs() < 0.6 && (lo[1] + side).abs() < 0.6 && (hi[0] - size[0] - side).abs() < 0.6 && (hi[1] - size[1] - side).abs() < 0.6, "{what}, setup {}: {lo:?} {hi:?}", k + 1);
                let own: Vec<usize> = j.ops.iter().flat_map(|o| o.chains.clone()).collect();
                assert!(!own.is_empty() && own.iter().all(|c| j.geometry.owns(*c)), "{what}, setup {}", k + 1);
                let outline = &j.geometry.chains[j.ops.iter().find(|o| o.name == "Part").expect("the part").chains[0]];
                let (a, b) = outline.bounds().unwrap();
                assert!(a[0].abs() < 0.6 && a[1].abs() < 0.6 && (b[0] - size[0]).abs() < 0.6 && (b[1] - size[1]).abs() < 0.6, "{what}, setup {}: {a:?} {b:?}", k + 1);
                // and posts as a program of its own, on its own offset, that cuts as much as the program does there
                let posted = crate::cam::post(&j);
                assert!(posted.text.contains(&format!("\nG{}\n", 54 + k)) && posted.summary.iter().all(|c| c.is_some()), "{what}, setup {}:\n{}", k + 1, posted.text);
                let cut: f64 = posted.summary.iter().flatten().map(|c| c.0).sum();
                let was: f64 = r.stations[k].summary.iter().flatten().map(|c| c.0).sum();
                // (a wire's program is counted with its threading moves, the job's cuts without them)
                assert!(cut > 100.0 && (cut - was).abs() < if wire { 0.1 } else { 0.02 } * was, "{what}, setup {}: {cut} against {was}", k + 1);
                // the program as it was opened does not run into what holds this setup: looked at offset by offset
                let opened = crate::cam::Posted { text: text.clone(), notes: Vec::new(), summary: Vec::new(), gain: None };
                assert!(crate::cam::collide::scan_station(&j, &opened, Some((r.stations[k].pallet, r.stations[k].wcs))).hits.is_empty());
            }
        }
    }

    #[test]
    fn a_lathe_program_on_two_work_offsets_comes_back_as_two_setups() {
        // a shaft roughed on G54, and a shorter, thinner one (or its other end) on G55
        let text = "%\nO0003 (TWO ENDS)\nG21 G18 G40 G97 G99\nG54\n(ROUGH)\nT0101\nG50 S3000\nG96 S200 M3\nG0 X36. Z2.\nG1 Z-40. F0.25\nG0 X38. Z2.\nG0 X32.\nG1 Z-25. F0.25\nG0 X34. Z2.\nG0 X150. Z100.\nG55\n(ROUGH BACK)\nT0202\nG96 S180 M3\nG0 X30. Z2.\nG1 Z-15. F0.2\nG0 X32. Z2.\nG0 X26.\nG1 Z-10. F0.2\nG0 X28. Z2.\nG0 X150. Z100.\nM30\n%\n";
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        let r = from_program(text, &a, "Two ends").expect("a lathe job");
        assert_eq!(r.job.setups.iter().map(|s| (s.name.as_str(), s.wcs, s.turn.as_ref().map(|t| t.ops.len()))).collect::<Vec<_>>(), vec![("G54", 54, Some(1)), ("G55", 55, Some(1))], "{:?}", r.notes);
        assert!(r.notes[0].contains("each is made again as a setup of its own") && r.notes[0].contains("two ends of one part") && r.notes.iter().any(|n| n.starts_with("G55: The bar is taken to be 30 mm")), "{:?}", r.notes);
        // the setup in hand is the first: 32 dia for 25 mm, then 36 dia, 40 long, from a 36 bar
        let t = r.job.turn.as_ref().expect("a turning job");
        assert!((t.radius(-5.0) - 16.0).abs() < 0.06 && (t.radius(-30.0) - 18.0).abs() < 0.06 && (t.length() - 40.0).abs() < 0.1 && (t.bar_radius() - 18.0).abs() < 1e-6, "{} {} {}", t.radius(-5.0), t.radius(-30.0), t.length());
        assert_eq!((t.ops[0].name.as_str(), t.ops[0].tool, t.ops[0].speed, t.ops[0].feed), ("Rough", 1, 200.0, 0.25));
        // the second has its own: 26 dia for 10 mm, then 30 dia, 15 long, from a 30 bar
        let mut j = r.job.clone();
        j.activate(1);
        let t = j.turn.as_ref().expect("a turning job");
        assert!((t.radius(-5.0) - 13.0).abs() < 0.06 && (t.radius(-12.0) - 15.0).abs() < 0.06 && (t.length() - 15.0).abs() < 0.1 && (t.bar_radius() - 15.0).abs() < 1e-6, "{} {} {}", t.radius(-5.0), t.radius(-12.0), t.length());
        assert_eq!((t.ops[0].name.as_str(), t.ops[0].tool, t.ops[0].speed, t.ops[0].feed), ("Rough back", 2, 180.0, 0.2));
        // its profile is its own part of the drawing: taken afresh from the drawing, it is the same
        let mut fresh = t.clone();
        fresh.rebuild(&j.lathe_source());
        assert!((fresh.radius(-5.0) - 13.0).abs() < 0.06 && (fresh.length() - 15.0).abs() < 0.1, "{} {}", fresh.radius(-5.0), fresh.length());
        // each posts as a program of its own, on its own offset; and going back, the first is as it was left
        let second = crate::cam::post(&j);
        assert!(second.text.contains("\nG55\n") && second.text.contains("( ROUGH BACK )") && !second.text.contains("( ROUGH )"), "{}", second.text);
        j.activate(0);
        assert_eq!(j.turn, r.job.turn);
        let first = crate::cam::post(&j);
        assert!(first.text.contains("\nG54\n") && first.text.contains("( ROUGH )") && !first.text.contains("BACK"), "{}", first.text);
        // the program as it was opened does not cut into either part, each looked at on its own offset
        let opened = crate::cam::Posted { text: text.to_string(), notes: Vec::new(), summary: Vec::new(), gain: None };
        for k in 0..2 {
            j.activate(k);
            let found = crate::cam::collide::scan_station(&j, &opened, Some((r.stations[k].pallet, r.stations[k].wcs)));
            let into: Vec<String> = found.hits.iter().filter(|h| h.kind == crate::cam::collide::HitKind::Gouge).map(|h| format!("{} line {:?}: {}", h.toolpath, h.line, h.says())).collect();
            assert!(into.is_empty(), "setup {}: {:#?}", k + 1, into);
        }
        // a setup added by hand is the other end of the part in hand, with no toolpaths yet; and taken out again
        j.add_setup();
        assert_eq!(j.setups.len(), 3);
        let t = j.turn.as_ref().unwrap();
        assert!(t.ops.is_empty() && t.flip && (t.radius(-2.0) - 15.0).abs() < 0.06 && (t.length() - 15.0).abs() < 0.1, "{} {}", t.radius(-2.0), t.length());
        j.remove_setup(2);
        assert_eq!((j.setups.len(), j.active, j.turn.as_ref().map(|t| t.ops.len())), (2, 1, Some(1)));
    }

    #[test]
    fn a_wire_job_is_made_again_from_its_program() {
        use crate::cam::wire::WireJob;
        let mut j = plate_with_a_window();
        j.wire = Some(WireJob { wire_dia: 0.2, ..WireJob::default() });
        j.ops.push(Op { chains: vec![0], name: "Punch".into(), wire_passes: 3, ..Op::new(OpKind::Contour) });
        let text = crate::cam::post(&j).text;
        let a = crate::gcode::analyze(&text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        let r = from_program(&text, &a, "Sheet").expect("a wire job");
        let w = r.job.wire.as_ref().expect("a wire job");
        assert_eq!(w.wire_dia, 0.2);
        // one toolpath, one outline, though the wire goes round it three times
        assert_eq!(r.job.ops.len(), 1);
        let op = &r.job.ops[0];
        // (the punch is cut round its outside, which the program's G42 on a counter-clockwise outline says)
        assert_eq!((op.name.as_str(), op.chains.len(), op.side), ("Punch", 1, Side::Outside));
        assert!(op.wire_passes == 3, "{}", op.wire_passes);
        let outline = &r.job.geometry.chains[op.chains[0]];
        let s = span(outline);
        // (the program follows the true outline, the offsets being left to the control)
        assert!((s[0] - 100.0).abs() < 0.6 && (s[1] - 60.0).abs() < 0.6, "{:?} closed {}", s, outline.closed);
        assert!(r.notes.iter().any(|n| n.contains("the wire follows")));
        // posted again from the job it is the same work: three passes round the outside
        let again = crate::cam::post(&r.job).text;
        assert_eq!(again.matches("( PASS ").count(), 3, "{again}");
        assert!(again.contains("G42 D1"), "{again}");
        // and a window, cut round its inside, comes back as an inside cut
        let mut j = plate_with_a_window();
        j.wire = Some(WireJob::default());
        j.ops.push(Op { chains: vec![1], name: "Window".into(), side: Side::Inside, wire_passes: 2, ..Op::new(OpKind::Contour) });
        let text = crate::cam::post(&j).text;
        let a = crate::gcode::analyze(&text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        let r = from_program(&text, &a, "Sheet").expect("a wire job");
        assert_eq!((r.job.ops[0].side, r.job.ops[0].wire_passes), (Side::Inside, 2), "{text}");
        // a mill's program that only mentions none of these machines is still a mill's
        assert!(through_machine("G21 G90\n(ROUGH POCKET)\nT1 M6\n").is_none());
        assert_eq!(through_machine("%\n(LASER CUT PARTS)\nG21\n"), Some(Through::Torch(crate::cam::torch::TorchKind::Laser)));
    }
}
