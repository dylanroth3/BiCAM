//! The machine's spindle head, as far as it can get in the way: the holder,
//! the spindle nose and the head casting above it, moved with the tool
//! through the posted program and checked against the clamps, the stock and
//! how far the Z axis really goes with a tool of that length in it.

use super::{Job, Machine};
use crate::gcode::interp::MoveKind;

/// Which part of the head touched something.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Part {
    Tool,
    Holder,
    Nose,
    Head,
}

impl Part {
    pub fn name(self) -> &'static str {
        match self {
            Part::Tool => "tool",
            Part::Holder => "tool holder",
            Part::Nose => "spindle nose",
            Part::Head => "spindle head",
        }
    }
}

/// How long a tool is and what holds it, as the head check needs it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Held {
    /// From the tip to the spindle nose (the gauge length).
    pub gauge: f64,
    /// The holder, where its size is known: how far above the tip it starts, and its radius.
    pub holder: Option<(f64, f64)>,
    /// The length was given with the tool, not assumed.
    pub known: bool,
    /// The radius of the tool itself, for what it must not cut into.
    pub tool_r: f64,
}

/// Something the head must not touch: a box seen from above and how high its top is.
#[derive(Debug, Clone, PartialEq)]
pub struct Obstacle {
    pub name: String,
    pub lo: [f64; 2],
    pub hi: [f64; 2],
    pub top: f64,
    /// The tool itself must keep out of it too: a vice jaw, not the stock it is there to cut.
    pub tool_too: bool,
    /// How far down it goes: what a leaning tool can come at from the side.
    pub bottom: f64,
}

/// Does a circle about `c` of radius `r` overlap the box `lo..hi`, seen from above?
fn circle_on_box(c: [f64; 2], r: f64, lo: [f64; 2], hi: [f64; 2]) -> bool {
    let dx = c[0] - c[0].clamp(lo[0], hi[0]);
    let dy = c[1] - c[1].clamp(lo[1], hi[1]);
    dx * dx + dy * dy < r * r - 1e-9
}

impl Machine {
    /// The head casting seen from above with the spindle at `at`: its low and high corners.
    pub fn head_box(&self, at: [f64; 2]) -> ([f64; 2], [f64; 2]) {
        let front = at[1] - self.nose_dia / 2.0 - 20.0;
        ([at[0] - self.head[0] / 2.0, front], [at[0] + self.head[0] / 2.0, front + self.head[1]])
    }

    /// What of the head, if anything, is touching one of `things` with the tool's tip at `tip`.
    pub fn touching(&self, tip: [f64; 3], held: &Held, things: &[Obstacle]) -> Option<(Part, usize)> {
        let nose = tip[2] + held.gauge;
        let at = [tip[0], tip[1]];
        for (k, o) in things.iter().enumerate() {
            if o.tool_too && tip[2] < o.top - 1e-6 && circle_on_box(at, held.tool_r, o.lo, o.hi) {
                return Some((Part::Tool, k));
            }
            if let Some((from, r)) = held.holder {
                if tip[2] + from < o.top - 1e-6 && circle_on_box(at, r, o.lo, o.hi) {
                    return Some((Part::Holder, k));
                }
            }
            if nose < o.top - 1e-6 && circle_on_box(at, self.nose_dia / 2.0, o.lo, o.hi) {
                return Some((Part::Nose, k));
            }
            let (lo, hi) = self.head_box(at);
            if nose + self.nose_len < o.top - 1e-6 && lo[0] < o.hi[0] && hi[0] > o.lo[0] && lo[1] < o.hi[1] && hi[1] > o.lo[1] {
                return Some((Part::Head, k));
            }
        }
        None
    }

    /// The same with the tool leaning: its tip at `tip` and pointing along the unit vector
    /// `axis`, both as seen from the part. The holder, the nose and the head are taken as round
    /// about the tool's axis (the head as wide as it is across). Where there is a model, as
    /// heights seen from above, it stands in for the stock: the part as it will be, not the
    /// block it began as. It comes with the height of its highest point.
    pub fn touching_tilted(&self, tip: [f64; 3], axis: [f64; 3], held: &Held, things: &[Obstacle], model: Option<(&super::mesh::HeightMap, f64)>) -> Option<(Part, Option<usize>)> {
        let head_r = self.head[0] / 2.0;
        let parts = [
            held.holder.map(|(from, r)| (Part::Holder, from, held.gauge, r)),
            Some((Part::Nose, held.gauge, held.gauge + self.nose_len, self.nose_dia / 2.0)),
            Some((Part::Head, held.gauge + self.nose_len, held.gauge + self.nose_len + 0.8 * self.head[1].max(50.0), head_r)),
        ];
        // two directions square to the tool, to go round it by
        let helper = if axis[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let unit = |v: [f64; 3]| {
            let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt().max(1e-12);
            [v[0] / n, v[1] / n, v[2] / n]
        };
        let e1 = unit(cross(axis, helper));
        let e2 = cross(axis, e1);
        let highest = things.iter().map(|o| o.top).fold(f64::MIN, f64::max);
        for (part, from, to, r) in parts.into_iter().flatten() {
            if to <= from {
                continue;
            }
            // nothing of it comes low enough to matter: most moves
            let lowest = tip[2] + (axis[2] * from).min(axis[2] * to) - r;
            let model_top = model.map_or(f64::MIN, |m| m.1);
            if lowest > highest && lowest > model_top {
                continue;
            }
            // places on and in the round body: rings at its full radius and half of it, and its middle line
            let along = (((to - from) / (0.5 * r).clamp(4.0, 12.0)).ceil() as usize).clamp(1, 24);
            for k in 0..=along {
                let d = from + (to - from) * k as f64 / along as f64;
                let c = [tip[0] + axis[0] * d, tip[1] + axis[1] * d, tip[2] + axis[2] * d];
                for (round, n) in [(r, 16usize), (0.5 * r, 8), (0.0, 1)] {
                    for q in 0..n {
                        let a = std::f64::consts::TAU * q as f64 / n as f64;
                        let p = [0, 1, 2].map(|i| c[i] + round * (e1[i] * a.cos() + e2[i] * a.sin()));
                        if let Some((hm, _)) = model {
                            // (half a millimetre into the model before it counts: its heights are only so fine)
                            let here = hm.drop_cutter(p[0], p[1], &super::mesh::Cutter { radius: 0.01, corner: 0.0, taper: 0.0 });
                            if here > hm.floor as f64 + 1e-6 && p[2] < here - 0.5 {
                                return Some((part, None));
                            }
                        }
                        for (k, o) in things.iter().enumerate() {
                            // (the model has already spoken for the stock)
                            if model.is_some() && !o.tool_too && o.name == "the stock" {
                                continue;
                            }
                            if p[0] > o.lo[0] && p[0] < o.hi[0] && p[1] > o.lo[1] && p[1] < o.hi[1] && p[2] < o.top - 1e-6 && p[2] > o.bottom.min(o.top) {
                                return Some((part, Some(k)));
                            }
                        }
                    }
                }
            }
            // and the other way about, for something small enough to slip between those places: is any of it inside the body?
            for (k, o) in things.iter().enumerate() {
                if model.is_some() && !o.tool_too && o.name == "the stock" {
                    continue;
                }
                let low = o.bottom.min(o.top).max(o.top - 400.0);
                for g in 0..27 {
                    let f = |n: usize, a: f64, b: f64| a + (b - a) * (n % 3) as f64 / 2.0;
                    let q = [f(g, o.lo[0], o.hi[0]), f(g / 3, o.lo[1], o.hi[1]), f(g / 9, low, o.top)];
                    let v = [q[0] - tip[0], q[1] - tip[1], q[2] - tip[2]];
                    let d = v[0] * axis[0] + v[1] * axis[1] + v[2] * axis[2];
                    let off = ((v[0] - axis[0] * d).powi(2) + (v[1] - axis[1] * d).powi(2) + (v[2] - axis[2] * d).powi(2)).sqrt();
                    if d > from + 1e-6 && d < to - 1e-6 && off < r - 1e-6 {
                        return Some((part, Some(k)));
                    }
                }
            }
        }
        None
    }

    /// The lowest and highest the spindle nose can be, given where the table is.
    pub fn nose_range(&self, table: f64) -> (f64, f64) {
        (table + self.nose_min.max(0.0), table + self.nose_min.max(0.0) + self.travel[2])
    }
}

impl Job {
    /// How the tool with this number is held, from the first toolpath that uses it.
    pub fn held(&self, tool: u32) -> Held {
        let op = self.ops.iter().find(|o| o.enabled && o.tool == tool);
        // a length measured on the machine is the one to go by; the holder's size still comes from the toolpath
        if let Some(gauge) = self.measured_length(tool) {
            let holder = op.filter(|o| o.stickout > 0.0 && o.holder_dia > 0.0 && o.stickout < gauge).map(|o| (o.stickout, o.holder_dia / 2.0));
            return Held { gauge, holder, known: true, tool_r: op.map_or(0.0, |o| o.diameter / 2.0) };
        }
        match op {
            Some(o) if o.stickout > 0.0 && o.holder_len > 0.0 => Held { gauge: o.stickout + o.holder_len, holder: (o.holder_dia > 0.0).then_some((o.stickout, o.holder_dia / 2.0)), known: true, tool_r: o.diameter / 2.0 },
            _ => Held { gauge: self.machine.tool_len.max(1.0), holder: None, known: false, tool_r: op.map_or(0.0, |o| o.diameter / 2.0) },
        }
    }

    /// The vice the stock is held in, as boxes (name, low corner, high corner): the jaw in
    /// front, the jaw behind, and the body under them. None unless the machine is checked and has one.
    pub fn vice_boxes(&self) -> Vec<(&'static str, [f64; 3], [f64; 3])> {
        let m = &self.machine;
        let (Some((lo, hi)), true) = (self.stock_box, m.on && m.vice) else { return Vec::new() };
        let mid = (lo[0] + hi[0]) / 2.0;
        let (x0, x1) = (mid - m.jaw[0] / 2.0, mid + m.jaw[0] / 2.0);
        // the jaws stand this far up the sides of the stock, and go down from there by their own height
        let top = lo[2] + m.grip.clamp(0.0, (hi[2] - lo[2]).max(0.0));
        let bed = top - m.jaw[1].max(1.0);
        let table = lo[2] - m.raise.max(0.0);
        let mut out = vec![("the vice's front jaw", [x0, lo[1] - m.jaw[2].max(1.0), bed], [x1, lo[1], top]), ("the vice's back jaw", [x0, hi[1], bed], [x1, hi[1] + m.jaw[2].max(1.0), top])];
        if bed > table + 1e-6 {
            out.push(("the vice", [x0, lo[1] - m.jaw[2].max(1.0) - 40.0, table], [x1, hi[1] + m.jaw[2].max(1.0) + 20.0, bed]));
        }
        out
    }

    /// The table as it really is, which may be bigger than the travel: its low and high corners seen from above.
    pub fn table_box(&self) -> Option<([f64; 2], [f64; 2])> {
        let (lo, hi) = self.envelope()?;
        let m = &self.machine;
        let size = [if m.table[0] > 0.0 { m.table[0] } else { hi[0] - lo[0] }, if m.table[1] > 0.0 { m.table[1] } else { hi[1] - lo[1] }];
        let mid = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
        Some(([mid[0] - size[0] / 2.0, mid[1] - size[1] / 2.0], [mid[0] + size[0] / 2.0, mid[1] + size[1] / 2.0]))
    }

    /// What the head must keep clear of in this setup: each clamp, and the stock as it starts.
    pub fn obstacles(&self) -> Vec<Obstacle> {
        let mut out: Vec<Obstacle> = self.clamps.iter().map(|c| Obstacle { name: c.name.clone(), lo: c.at, hi: [c.at[0] + c.size[0], c.at[1] + c.size[1]], top: c.span(self.top).1[2], tool_too: false, bottom: self.stock_box.map_or(self.top - 1000.0, |b| b.0[2] - self.machine.raise.max(0.0)) }).collect();
        if let Some((lo, hi)) = self.stock_box {
            out.push(Obstacle { name: "the stock".into(), lo: [lo[0], lo[1]], hi: [hi[0], hi[1]], top: hi[2], tool_too: false, bottom: lo[2] });
            // the vice the stock is held in: a jaw in front of it and one behind
            for (name, jlo, jhi, top) in self.vice_boxes().into_iter().take(2).map(|b| (b.0, b.1, b.2, b.2[2])) {
                out.push(Obstacle { name: name.to_string(), lo: [jlo[0], jlo[1]], hi: [jhi[0], jhi[1]], top, tool_too: true, bottom: lo[2] - self.machine.raise.max(0.0) });
            }
        }
        out
    }
}

/// Run the head through the program `text` and say what goes wrong: one line
/// for each kind of trouble. Moves above `ceiling` (going home) are left out.
/// Moves with the part or the tool tilted are followed on the part, the head
/// leaning with the tool; `model` is the part as heights seen from above.
pub fn check(job: &Job, text: &str, ceiling: f64, model: Option<&super::mesh::HeightMap>) -> Vec<String> {
    let m = job.machine;
    // (with only a vice to keep out of, the tool alone is followed; the head's own checks need the head)
    let Some((low, _)) = job.envelope().filter(|_| m.head_on || m.vice) else { return Vec::new() };
    let lines = crate::gcode::parse::parse_program(text);
    let out = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    let things = job.obstacles();
    let model_top = model.map_or(f64::MIN, |hm| hm.z.iter().copied().fold(f32::MIN, f32::max) as f64);
    let highest = things.iter().map(|o| o.top).fold(f64::MIN, f64::max);
    let (nose_lo, nose_hi) = m.nose_range(low[2]);
    let mut notes = Vec::new();
    let mut tools: Vec<u32> = Vec::new();
    // per tool: how far the nose is asked below its lowest, and where
    let mut short: Vec<(u32, f64, [f64; 3])> = Vec::new();
    let mut hits: Vec<(u32, Part, usize, usize, [f64; 3])> = Vec::new();
    // the same for leaning moves: (tool, part of the head, what it met or the model, moves, where on the part, the angles)
    let mut tilted: Vec<(u32, Part, Option<usize>, usize, [f64; 3], [f64; 3])> = Vec::new();
    for s in &out.segments {
        if s.from[2] > ceiling + 1e-6 || s.to[2] > ceiling + 1e-6 {
            continue;
        }
        if s.rot_from.iter().chain(s.rot_to.iter()).any(|a| a.abs() > 1e-4) {
            // ---- tilted: carried onto the part, and the head leant with the tool -----------------
            if !m.head_on {
                continue;
            }
            let held = job.held(s.tool);
            let (r0, r1) = (s.rot_from.map(f64::from), s.rot_to.map(f64::from));
            let swing = (0..3).map(|i| (r1[i] - r0[i]).abs()).fold(0.0, f64::max);
            let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
            let steps = ((len / 4.0).max(swing / 3.0).ceil() as usize).clamp(1, 120);
            for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
                let r = [0, 1, 2].map(|i| r0[i] + (r1[i] - r0[i]) * t);
                // with tool centre point control the program is already on the part; on a table machine it is carried there
                let tip = if out.stats.tcp { p } else { crate::gcode::interp::rot_apply(r, p) };
                let axis = crate::gcode::interp::rot_apply(r, [0.0, 0.0, 1.0]);
                if let Some((part, thing)) = m.touching_tilted(tip, axis, &held, &things, model.map(|hm| (hm, model_top))) {
                    match tilted.iter_mut().find(|h| h.0 == s.tool && h.1 == part && h.2 == thing) {
                        Some(h) => h.3 += 1,
                        None => tilted.push((s.tool, part, thing, 1, tip, r)),
                    }
                    break;
                }
            }
            continue;
        }
        if !tools.contains(&s.tool) {
            tools.push(s.tool);
        }
        let held = job.held(s.tool);
        let lowest = s.from[2].min(s.to[2]);
        if m.head_on && (s.kind != MoveKind::Rapid || s.from[2] != s.to[2]) {
            let under = nose_lo - (lowest + held.gauge);
            if under > 1e-6 {
                let at = if s.from[2] < s.to[2] { s.from } else { s.to };
                match short.iter_mut().find(|e| e.0 == s.tool) {
                    Some(e) if e.1 < under => (e.1, e.2) = (under, at),
                    Some(_) => {}
                    None => short.push((s.tool, under, at)),
                }
            }
        }
        // nothing of the head is low enough to touch anything: most moves
        let bottom = if things.iter().any(|o| o.tool_too) { lowest } else { lowest + held.holder.map_or(held.gauge, |h| h.0) };
        if bottom >= highest - 1e-6 {
            continue;
        }
        let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
        let steps = ((len / 2.0).ceil() as usize).clamp(1, 400);
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let p = [s.from[0] + (s.to[0] - s.from[0]) * t, s.from[1] + (s.to[1] - s.from[1]) * t, s.from[2] + (s.to[2] - s.from[2]) * t];
            let found = if m.head_on { m.touching(p, &held, &things) } else { things.iter().position(|o| o.tool_too && p[2] < o.top - 1e-6 && circle_on_box([p[0], p[1]], held.tool_r, o.lo, o.hi)).map(|k| (Part::Tool, k)) };
            if let Some((part, thing)) = found {
                match hits.iter_mut().find(|h| h.0 == s.tool && h.1 == part && h.2 == thing) {
                    Some(h) => h.3 += 1,
                    None => hits.push((s.tool, part, thing, 1, p)),
                }
                break;
            }
        }
    }
    for (tool, part, thing, moves, at) in &hits {
        let held = job.held(*tool);
        notes.push(format!(
            "Machine: with T{} the {} runs into {} on {} move{}, first at X{:.1} Y{:.1} Z{:.1}{}",
            tool,
            part.name(),
            things[*thing].name,
            moves,
            if *moves == 1 { "" } else { "s" },
            at[0],
            at[1],
            at[2],
            if held.known || *part == Part::Tool { String::new() } else { format!(" (its length is not given: taken as {:.0} mm from tip to spindle nose)", held.gauge) }
        ));
    }
    for (tool, part, thing, moves, at, rot) in &tilted {
        let held = job.held(*tool);
        notes.push(format!(
            "Machine: with T{} leaning (A{:.0} C{:.0}) the {} runs into {} on {} move{}, first with the tip at X{:.1} Y{:.1} Z{:.1} on the part{}",
            tool,
            rot[0],
            rot[2],
            part.name(),
            thing.map_or("the part".to_string(), |k| things[k].name.clone()),
            moves,
            if *moves == 1 { "" } else { "s" },
            at[0],
            at[1],
            at[2],
            if held.known { String::new() } else { format!(" (its length is not given: taken as {:.0} mm from tip to spindle nose)", held.gauge) }
        ));
    }
    for (tool, under, at) in &short {
        let held = job.held(*tool);
        notes.push(format!(
            "Machine: T{} is too short to reach Z{:.1}: the spindle nose would have to come {:.1} mm lower than it can. Use a longer tool or raise the work{}",
            tool,
            at[2],
            under,
            if held.known { String::new() } else { format!(" (its length is not given: taken as {:.0} mm)", held.gauge) }
        ));
    }
    if !m.head_on {
        tools.clear();
    }
    // ---- changing tools: with Z at the top of its travel, is the tool's tip clear of everything? ----
    for tool in &tools {
        let held = job.held(*tool);
        let tip = nose_hi - held.gauge;
        if let Some(o) = things.iter().filter(|o| tip < o.top + m.change_gap.max(0.0) - 1e-6).max_by(|a, b| a.top.total_cmp(&b.top)) {
            // (a tool too long even to lift to the clearance height is said below: one line is enough)
            if ceiling + held.gauge <= nose_hi + 1e-6 {
                notes.push(format!(
                    "Machine: T{} cannot be changed over the work: with Z at the top of its travel its tip is {:.1} mm above {}, less than the {:.0} mm to keep. Use a shorter tool, lower the work, or move clear to change{}",
                    tool,
                    tip - o.top,
                    o.name,
                    m.change_gap.max(0.0),
                    if held.known { String::new() } else { format!(" (its length is not given: taken as {:.0} mm)", held.gauge) }
                ));
            }
        }
    }
    for tool in &tools {
        let held = job.held(*tool);
        let over = ceiling + held.gauge - nose_hi;
        if over > 1e-6 {
            notes.push(format!("Machine: T{} is too long to lift to the clearance height: the spindle nose would be {:.1} mm above the top of its travel{}", tool, over, if held.known { String::new() } else { format!(" (its length is not given: taken as {:.0} mm)", held.gauge) }));
        }
    }
    notes
}
