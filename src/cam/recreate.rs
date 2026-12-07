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
/// toolpaths. `None` for a program that cuts nothing, or that is not for a mill.
pub fn from_program(text: &str, a: &Analysis, name: &str) -> Option<Recreated> {
    let found = detect::detect(text, a);
    // (a program that goes a hundred metres from its zero has a slip in it: no part is that big, and the stock
    // it would need cannot be worked on. The checker says which number it is)
    if a.segments.iter().any(|s| s.from.iter().chain(&s.to).any(|v| !v.is_finite() || v.abs() > super::FURTHEST)) {
        return None;
    }
    if found.paths.iter().any(|p| p.kind == "Turning") {
        return lathe(text, a, name, &found);
    }
    if let Some(machine) = through_machine(text) {
        return through(text, a, name, &found, machine);
    }
    if found.paths.is_empty() || found.paths.iter().any(|p| p.kind == "Wire cut") {
        return None;
    }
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
    Some(Recreated { job, summary, notes })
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
/// becomes an outline, closed where the cut comes back on itself (its lead-in and its overrun left off), and
/// the toolpaths are set to cut on those lines, since the kerf is already in them.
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
    for p in &found.paths {
        // ---- its cuts: each run of cutting moves, from where the cut is started to where it is stopped ----
        let mut runs: Vec<Vec<[f64; 2]>> = Vec::new();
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
                Some(r) => r.push(to),
                None => runs.push(vec![from, to]),
            }
            going = true;
        }
        if runs.is_empty() {
            continue;
        }
        if let Some(f) = p.feed {
            feeds.push(f * if found.inch { 25.4 } else { 1.0 });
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
            if let Some(k) = said_number(text, "KERF").filter(|k| *k > 0.0 && *k < 20.0) {
                t.kerf = k;
            }
            if let Some(f) = feed {
                t.feed = f;
            }
            // a head that moves in Z: the height most of the cutting is done at, and the height it starts from
            cut_z.sort_by(|a, b| a.total_cmp(b));
            let low = cut_z.get(cut_z.len() / 2).copied().unwrap_or(0.0);
            t.use_z = a.segments.iter().any(|s| (s.to[2] - s.from[2]).abs() > 1e-6);
            if t.use_z {
                t.cut_height = low.max(0.0);
                t.pierce_height = high_z.max(low).max(0.0);
            }
            job.torch = Some(t);
            notes.push(format!("The outlines are the lines the {} cut follows in the program, lead-ins and overruns left off. The kerf is already in them, so the toolpaths are set to cut on the line", kind.name().to_lowercase()));
        }
    }
    notes.push("How thick the stock is cannot be told from a cut that goes right through it: set Part thickness under Stock. The stock is taken 5 mm bigger than the cuts all round".into());
    job.stock.side = 5.0;
    job.place();
    Some(Recreated { job, summary, notes })
}

/// The part of a cut that goes round and comes back on itself: from the first place it is at twice, to
/// where it is there again, and how many times the cut goes round it (a wire's skim passes). Its lead-in
/// before that and its overrun after are left off. `None` for a cut that never closes.
fn closed_part(run: &[[f64; 2]]) -> Option<(Vec<[f64; 2]>, usize)> {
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
    (round > 1.0).then(|| (run[i..j].to_vec(), ((along[n - 1] / round).round() as usize).max(1)))
}

/// A lathe job made again from a turning program. The bar is taken as big as the program cuts, and turned
/// away move by move: an outside tool takes the outside down, a boring bar opens the bore, a drill makes its
/// hole, a facing cut takes off what is in front of it. What is left, seen in section, is the profile the
/// job is made from; the toolpaths found in the program become lathe toolpaths.
fn lathe(text: &str, a: &Analysis, name: &str, found: &detect::Detected) -> Option<Recreated> {
    use super::turn::{TurnJob, TurnKind, TurnOp};
    use crate::gcode::interp::MODE_TURN;
    let mut notes = Vec::new();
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
    // ---- each toolpath: what kind of work it is, told from how it moves, and its cut taken off the bar ----
    let mut ops: Vec<TurnOp> = Vec::new();
    let mut summary = Vec::new();
    let mut parted: Option<f64> = None;
    let mut unsized_drill = false;
    // (work with driven tools, milling and drilling off the centre line, is not made again: said below)
    let mut driven: Vec<String> = Vec::new();
    for p in &found.paths {
        if p.kind != "Turning" {
            driven.push(title(&p.name));
            continue;
        }
        let mine: Vec<&&crate::gcode::interp::Segment> = turning.iter().filter(|s| s.line >= p.from_line && s.line <= p.to_line).collect();
        let feeds: Vec<&&&crate::gcode::interp::Segment> = mine.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        if feeds.is_empty() {
            continue;
        }
        let radii: Vec<f64> = feeds.iter().flat_map(|s| [zr(s.from).1, zr(s.to).1]).collect();
        let (r_min, r_max) = (radii.iter().copied().fold(f64::MAX, f64::min), radii.iter().copied().fold(0.0, f64::max));
        let (z_min, z_max) = (feeds.iter().flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MAX, f64::min), feeds.iter().flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MIN, f64::max));
        // on the centre line all the way: a drill, a tap or a reamer
        let axial = r_max < 0.05;
        // a tool that comes and goes at a smaller radius than it cuts at works from inside: a boring bar
        let near: Vec<f64> = mine.iter().filter(|s| s.kind == MoveKind::Rapid && s.to[0] <= front + 6.0).map(|s| zr(s.to).1).collect();
        let median = |v: &[f64]| { let mut v = v.to_vec(); v.sort_by(|a, b| a.total_cmp(b)); v.get(v.len() / 2).copied() };
        let inside = !axial && median(&near).zip(median(&radii)).is_some_and(|(r, c)| r < c - 0.05) && r_max < bar - 0.2;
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
        } else if named.contains("PART") || named.contains("CUT OFF") || named.contains("CUTOFF") || (across && r_min < 0.6 && z_max < front - 1.0) {
            TurnKind::PartOff
        } else if named.contains("FAC") || (across && z_min > front - 1.0) {
            TurnKind::Face
        } else if named.contains("GROOV") || across {
            TurnKind::Groove
        } else if named.contains("FIN") || passes.len() < 2 {
            TurnKind::Finish
        } else {
            TurnKind::Rough
        };
        // ---- its cut ----
        // a drill's size: from the program's tool list, or from the tool's name or the toolpath's ("10MM DRILL", "DRILL 8.5")
        let from_name = |text: &str| -> Option<f64> {
            let u = text.to_ascii_uppercase().replace("MM", " MM ");
            let words: Vec<&str> = u.split(|c: char| c.is_whitespace() || c == ',').filter(|w| !w.is_empty()).collect();
            // (the number that goes with MM, DIA or DRILL: before it, or after)
            words.iter().enumerate().find_map(|(k, w)| {
                let v: f64 = w.trim_end_matches('.').parse().ok().filter(|v: &f64| *v > 0.3 && *v < 120.0)?;
                let by = |q: Option<&&str>| q.is_some_and(|q| matches!(*q, "MM" | "DIA" | "DIA." | "DRILL" | "REAMER" | "TAP"));
                (by(words.get(k + 1)) || (k > 0 && by(words.get(k - 1)))).then_some(v)
            })
        };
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
                if axial {
                    if let Some(r) = drill_r {
                        for k in c..n {
                            inner[k] = inner[k].max(r);
                        }
                    }
                } else if inside {
                    inner[c] = inner[c].max(x);
                } else {
                    // (a facing cut takes off all that is in front of it; a blade cuts its own width, forward of its edge)
                    let to = if kind == TurnKind::Face { n - 1 } else if blade > 0.0 { cell((z + blade - 1e-6).min(front)) } else { c };
                    let from = c;
                    for k in from..=to {
                        outer[k] = outer[k].min(x);
                    }
                }
            }
        }
        if kind == TurnKind::PartOff {
            // (the part ends at the front of the parting blade)
            parted = Some(parted.map_or(z_min + blade, |q: f64| q.max(z_min + blade)));
        }
        // ---- the toolpath itself, as the program runs it ----
        let mut op = TurnOp::new(kind);
        op.name = title(&p.name);
        // (a lathe calls its tools by station and offset together: T0101 is station 1)
        op.tool = if p.tool >= 100 { p.tool / 100 } else { p.tool };
        if !p.tool_name.is_empty() {
            op.tool_name = p.tool_name.to_uppercase();
        }
        let surface = (p.from_line..=p.to_line).any(|l| a.lines.get(l).is_some_and(|l| l.has_code('G', 96.0)));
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
            op.depth = (front - z_min).max(0.1);
        }
        if blade > 0.0 {
            op.width = blade;
        }
        if matches!(kind, TurnKind::Thread | TurnKind::ThreadIn) {
            // where the thread runs from and to, and its pitch: a thread is fed at its lead
            op.thread_from = z_max.min(front);
            op.thread_to = z_min;
            if let Some(lead) = p.feed.filter(|f| *f >= 0.2 && *f <= 12.0) {
                op.pitch = lead;
            }
        }
        if matches!(kind, TurnKind::Rough | TurnKind::Finish | TurnKind::BoreRough | TurnKind::BoreFinish) && z_min > back + 0.5 {
            // (it stops this far along the part)
            op.length = (front - z_min).max(0.0);
        }
        ops.push(op);
        summary.push(Some((p.cut, p.to_line + 1 - p.from_line)));
    }
    if ops.is_empty() {
        return None;
    }
    // ---- the part: from its front face back to where it is parted off, or as far back as anything is cut ----
    let end = parted.map_or(0, cell);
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
        let mut thin: Vec<[f64; 2]> = Vec::new();
        let mut let_go: Vec<[f64; 2]> = Vec::new();
        for q in pts {
            if thin.len() >= 2 {
                let (a, b) = (thin[thin.len() - 2], thin[thin.len() - 1]);
                let long = (q[0] - a[0]).hypot(q[1] - a[1]);
                let off = |m: &[f64; 2]| ((m[0] - a[0]) * (q[1] - a[1]) - (m[1] - a[1]) * (q[0] - a[0])).abs() / long.max(1e-9);
                if long > 1e-9 && off(&b) < 0.03 && let_go.iter().all(|m| off(m) < 0.03) {
                    let_go.push(b);
                    thin.pop();
                } else {
                    let_go.clear();
                }
            }
            thin.push(q);
        }
        thin
    };
    let mut section = trace(&outer);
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
    job.geometry.chains.push(Chain { pts: section, closed: true, ..Default::default() });
    let mut t = TurnJob::default();
    t.bar = bar * 2.0;
    // (what the program faces off the front, where it starts in front of Z0)
    let faced = cuts.iter().filter(|s| (s.to[2] - s.from[2]).abs() > (s.to[0] - s.from[0]).abs()).flat_map(|s| [s.from[0], s.to[0]]).fold(front, f64::max);
    t.face_stock = (faced - front).clamp(0.0, 10.0);
    let _ = reach;
    t.rebuild(&job.geometry);
    if t.length() <= 0.0 {
        return None;
    }
    notes.push(format!("The bar is taken to be {} mm in diameter, the biggest the program cuts at, and the part {:.1} mm long: {}", super::num(bar * 2.0).trim_end_matches('.'), t.length(), if parted.is_some() { "to where it is parted off" } else { "as far back as anything is cut" }));
    if unsized_drill {
        notes.push("A drill is not given a size in the program, so its hole is not in the profile: set the drill's diameter in its toolpath".into());
    }
    if !driven.is_empty() {
        notes.push(format!("{} toolpath{} with driven tools {} not made again ({}): the job has the turning only. The program you opened still has {}", driven.len(), if driven.len() == 1 { "" } else { "s" }, if driven.len() == 1 { "is" } else { "are" }, driven.join(", "), if driven.len() == 1 { "it" } else { "them" }));
    }
    notes.push("A groove or a parting cut is taken to be as wide as the blade the program names, cut forward from the blade's edge nearest the chuck; a thread comes back as a plain diameter".into());
    t.ops = ops;
    job.turn = Some(t);
    Some(Recreated { job, summary, notes })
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

    #[test]
    fn a_plasma_laser_or_waterjet_job_is_made_again_from_its_program() {
        use crate::cam::torch::{TorchJob, TorchKind};
        for (kind, named) in [(TorchKind::Plasma, "plasma"), (TorchKind::Laser, "laser"), (TorchKind::Waterjet, "waterjet")] {
            let mut j = plate_with_a_window();
            j.torch = Some(TorchJob { kerf: 1.2, feed: 1800.0, ..TorchJob::new(kind) });
            j.ops.push(Op { chains: vec![0], name: "Part".into(), ..Op::new(OpKind::Contour) });
            j.ops.push(Op { chains: vec![1], name: "Window".into(), side: Side::Inside, ..Op::new(OpKind::Contour) });
            let text = crate::cam::post(&j).text;
            let a = crate::gcode::analyze(&text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
            let r = from_program(&text, &a, "Sheet").unwrap_or_else(|| panic!("a {} job", named));
            // the machine it is for, its kerf and its feed, read from the program
            let t = r.job.torch.as_ref().expect("a torch job");
            assert_eq!((t.kind, t.kerf, t.feed), (kind, 1.2, 1800.0));
            assert_eq!(r.job.ops.iter().map(|o| o.name.as_str()).collect::<Vec<_>>(), vec!["Window", "Part"]);
            assert!(r.job.ops.iter().all(|o| o.kind == OpKind::Contour && o.side == Side::On && o.chains.len() == 1));
            // each cut comes back as one closed outline, its lead-in and overrun left off: the window half a kerf
            // smaller all round than it is drawn, the part half a kerf bigger
            let (window, part) = (&r.job.geometry.chains[r.job.ops[0].chains[0]], &r.job.geometry.chains[r.job.ops[1].chains[0]]);
            assert!(window.closed && part.closed);
            let (w, p) = (span(window), span(part));
            assert!((w[0] - (40.0 - 1.2)).abs() < 0.05 && (w[1] - (20.0 - 1.2)).abs() < 0.05, "{:?}", w);
            assert!((p[0] - (100.0 + 1.2)).abs() < 0.05 && (p[1] - (60.0 + 1.2)).abs() < 0.05, "{:?}", p);
            assert!(r.notes.iter().any(|n| n.contains(named)) && r.notes.iter().any(|n| n.contains("How thick")), "{:?}", r.notes);
            // and the job posts again
            assert!(crate::cam::post(&r.job).summary.iter().all(|s| s.is_some()));
        }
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
