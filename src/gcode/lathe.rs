//! Interpreter for Fanuc-style lathe programs (G-code system A).
//!
//! X is a diameter, U and W are incremental moves, and arcs lie in the ZX
//! plane. Segments are laid out for the 3D preview with the spindle axis
//! along world X and the radius along world Z, so a turned part lies on its
//! side the way it sits in the machine: `[z, 0, x_radius]`.

use super::interp::{MoveKind, Options, Output, Segment, Snapshot, MODE_LIVE_AXIAL, MODE_LIVE_RADIAL, MODE_TURN};
use super::parse::Line;
use super::{Diagnostic, Severity};
use std::f64::consts::PI;

/// A point in the lathe's own terms: radius and Z, millimetres.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Pt {
    x: f64,
    z: f64,
}

fn world(p: Pt, y: f64) -> [f64; 3] {
    [p.z, y, p.x]
}

struct Lathe<'a> {
    opt: &'a Options,
    lines: &'a [Line],
    out: Output,
    line: usize,
    pos: Pt,
    units: f64,
    /// 0, 1, 2, 3, 32, or the single cycles 90 / 92 / 94; -1 none.
    motion: i32,
    feed: f64,
    per_rev: bool,
    spindle: f64,
    css: bool,
    max_rpm: f64,
    spindle_dir: i8,
    coolant: bool,
    tool: u32,
    time: f64,
    /// G71/G72 depth of cut and retract, from the first block of the pair.
    rough_depth: f64,
    rough_retract: f64,
    /// Sticky end point of a G90/G92/G94 cycle.
    cyc: Pt,
    /// Skip the profile blocks that follow a G71/G72/G73 until this N is passed.
    skip_to_n: Option<f64>,
    ended: bool,
    w_feed: bool,
    w_spindle: bool,
    w_cycle: bool,
    // ---- driven tools, C and Y axes -------------------------------------
    /// Y position, mm, and where it will be at the end of the piece being emitted.
    y: f64,
    y_next: f64,
    /// Spindle (C axis) angle, degrees.
    c: f64,
    c_next: f64,
    /// A driven tool is turning.
    live_on: bool,
    live_rpm: f64,
    /// The spindle is held as a C axis (M154) rather than turning freely.
    c_engaged: bool,
    /// 17, 18 or 19.
    plane: i32,
    /// The driven tool lies along the spindle axis (true) or points at it.
    axial: bool,
    /// Polar interpolation: 1 = G112 (Haas: X and Y, both as radius values),
    /// 2 = G12.1 (Fanuc: X on diameter, C as a straight axis in mm).
    polar: u8,
    /// Working at the sub-spindle (G14): where the back face of the part is on the main
    /// spindle's Z, which the sub-spindle's Z is measured back from.
    sub: Option<f64>,
    /// A sliding-headstock program: Z+ feeds the bar out through the guide bushing, so the
    /// cut is drawn at minus that on the part.
    swiss: bool,
    /// The furthest towards the chuck anything has cut to the centre line: where the part was parted off.
    parted: Option<f64>,
    /// A sliding headstock that has taken a new hold of its bar further back: by how much Z is now less
    /// than the length along the part.
    regrip: f64,
    /// Which channel of a two-channel program the line is in: 1 the main spindle's, 2 the sub-spindle's.
    channel: u8,
    /// The program says in a remark where the back face of the part is: its second channel is the
    /// sub-spindle's, which has the part only from there on.
    handed: bool,
    /// The program is in the words of another make of lathe (a `POST:` remark says which): its M codes are its own.
    own: bool,
    /// The sub-spindle has just been given the part in the second channel: its tool comes from wherever it
    /// was, which is not a move over the part.
    jump: bool,
    /// The work offset in force: 0 for G54, to 5 for G59 (see `interp::wcs_name`).
    wcs: usize,
    /// Sticky words of a live drilling cycle: depth, R distance, peck.
    drill_depth: Option<f64>,
    drill_r: f64,
    drill_q: f64,
}

impl<'a> Lathe<'a> {
    fn diag(&mut self, sev: Severity, msg: impl Into<String>) {
        self.out.diagnostics.push(Diagnostic { line: self.line, start: 0, end: usize::MAX, severity: sev, message: msg.into() });
    }

    fn rpm_at(&self, x: f64) -> f64 {
        if !self.css {
            return self.spindle;
        }
        // constant surface speed: S is metres (or feet) per minute at the tool
        let dia = (x.abs() * 2.0).max(0.5);
        let surface_mm = if self.units == 1.0 { self.spindle * 1000.0 } else { self.spindle * 12.0 * 25.4 };
        (surface_mm / (PI * dia)).min(self.max_rpm)
    }

    fn emit(&mut self, kind: MoveKind, to: Pt) {
        let from = self.pos;
        self.pos = to;
        let (y0, y1, c0, c1) = (self.y, self.y_next, self.c, self.c_next);
        self.y = y1;
        self.c = c1;
        if self.channel > 1 && self.handed && (self.sub.is_none() || std::mem::take(&mut self.jump)) {
            // (the second channel before it has the part: its sub-spindle coming up to take hold, which is not a
            // tool moving over the part. Nor is the first move after it, from wherever that left things)
            return;
        }
        let len = ((to.x - from.x).powi(2) + (to.z - from.z).powi(2) + (y1 - y0).powi(2)).sqrt();
        let swing = (c1 - c0).abs();
        if len < 1e-12 && swing < 1e-9 {
            return;
        }
        let milling = self.milling();
        if swing > 1e-9 {
            let r = &mut self.out.stats.rotary_range[0];
            *r = if self.out.stats.rotary_used[0] { (r.0.min(c0).min(c1), r.1.max(c0).max(c1)) } else { (c0.min(c1), c0.max(c1)) };
            self.out.stats.rotary_used[0] = true;
        }
        if (y1 - y0).abs() > 1e-9 || y1.abs() > 1e-9 {
            self.out.stats.y_axis = true;
        }
        if milling {
            self.out.stats.live_tooling = true;
        }
        let time = if kind == MoveKind::Rapid {
            (len / self.opt.rapid_rate.max(1.0) * 60.0).max(swing / 7200.0 * 60.0)
        } else if milling {
            // driven tools: feed per minute, or per revolution of the tool
            let per_min = if self.per_rev { self.feed * self.live_rpm } else { self.feed };
            if per_min <= 0.0 {
                0.0
            } else if len > 1e-9 {
                len / per_min * 60.0
            } else {
                // a pure C move: F is degrees per minute
                swing / (per_min / self.units) * 60.0
            }
        } else {
            // under constant surface speed the spindle speeds up as the tool moves in;
            // the mean of the two ends is close enough for an estimate
            let rpm = (self.rpm_at(from.x) + self.rpm_at(to.x)) / 2.0;
            let per_min = if self.per_rev { self.feed * rpm } else { self.feed };
            if per_min > 0.0 { len / per_min * 60.0 } else { 0.0 }
        };
        self.time += time;
        let st = &mut self.out.stats;
        st.time += time;
        let (mut a, mut b) = (world(from, y0), world(to, y1));
        if kind != MoveKind::Rapid && to.x <= 0.01 && self.sub.is_none() {
            // (a sliding headstock's Z counts the other way: how far the bar has been fed out)
            let z = if self.swiss { -(to.z + self.regrip) } else { to.z };
            self.parted = Some(self.parted.map_or(z, |p| p.min(z)));
        }
        if self.swiss {
            // (at either spindle of a sliding headstock, Z+ brings more of the part onto the tool; and at the main
            // spindle, once the bar has been re-gripped, Z is that much less than the length along the part)
            let more = if self.sub.is_none() { self.regrip } else { 0.0 };
            a[0] = -(a[0] + more);
            b[0] = -(b[0] + more);
        }
        if let Some(back) = self.sub {
            // at the sub-spindle the part is held by its front and Z runs the other way: its
            // back face is Z0 there, so the work is drawn where it happens on the part
            a[0] = back - a[0];
            b[0] = back - b[0];
            st.back_face = Some(back);
        }
        let grow = |bb: &mut Option<([f64; 3], [f64; 3])>, p: [f64; 3]| match bb {
            None => *bb = Some((p, p)),
            Some((lo, hi)) => {
                for i in 0..3 {
                    lo[i] = lo[i].min(p[i]);
                    hi[i] = hi[i].max(p[i]);
                }
            }
        };
        grow(&mut st.bounds, a);
        grow(&mut st.bounds, b);
        if kind == MoveKind::Rapid {
            st.rapid_len += len;
        } else {
            st.feed_len += len;
            grow(&mut st.cut_bounds, a);
            grow(&mut st.cut_bounds, b);
        }
        if !st.wcs_used.contains(&(self.wcs as u8)) {
            st.wcs_used.push(self.wcs as u8);
        }
        if st.pallets_used.is_empty() {
            st.pallets_used.push(1);
        }
        self.out.segments.push(Segment {
            line: self.line,
            kind,
            from: a,
            to: b,
            time,
            tool: self.tool,
            wcs: self.wcs as u8,
            pallet: 1,
            // the spindle turns about its own axis, which lies along world X
            rot_from: [c0 as f32, 0.0, 0.0],
            rot_to: [c1 as f32, 0.0, 0.0],
            mode: if !milling {
                MODE_TURN
            } else if self.axial {
                MODE_LIVE_AXIAL
            } else {
                MODE_LIVE_RADIAL
            },
            back: self.sub.is_some(),
        });
    }

    /// A driven tool is doing the cutting, rather than the turning spindle.
    fn milling(&self) -> bool {
        self.live_on || self.c_engaged || self.polar != 0
    }

    /// A live drilling or tapping cycle at the position this block names.
    /// G83/G84/G85 work along Z into the end of the part, G87/G88/G89 along X
    /// into its side.
    fn live_drill(&mut self, l: &Line, code: i32) {
        let radial = code >= 87;
        self.axial = !radial;
        let u = self.units;
        let start = self.pos;
        // the depth word is Z for end work and X for cross work; the others position
        let mut at = start;
        if radial {
            if let Some(z) = l.get('Z') {
                at.z = z * u;
            }
            if let Some(x) = l.get('X') {
                self.drill_depth = Some(x * u / 2.0);
            }
        } else {
            if let Some(x) = l.get('X') {
                at.x = if self.polar == 1 { x * u } else { x * u / 2.0 };
            }
            if let Some(z) = l.get('Z') {
                self.drill_depth = Some(z * u);
            }
        }
        if let Some(r) = l.get('R') {
            self.drill_r = r * u;
        }
        if let Some(q) = l.get('Q') {
            // written in microns when it has no decimal point
            self.drill_q = (if q.fract() == 0.0 && q.abs() >= 100.0 { q / 1000.0 } else { q }).abs() * u;
        }
        let Some(depth) = self.drill_depth else {
            self.diag(Severity::Error, if radial { "Cross-drilling cycle needs a depth (X)" } else { "Drilling cycle needs a depth (Z)" });
            return;
        };
        // position: X or Z, Y and C, at the starting height
        self.rapid(at);
        let top = if radial { at.x } else { at.z };
        let r_plane = top + self.drill_r;
        let along = |v: f64| if radial { Pt { x: v, z: at.z } } else { Pt { x: at.x, z: v } };
        // both kinds of hole go towards smaller values: -Z into the end, -X into the side
        self.rapid(along(r_plane));
        let peck = if matches!(code, 83 | 87) { self.drill_q } else { 0.0 };
        if peck > 0.0 {
            let mut v = r_plane;
            while v > depth + 1e-9 {
                v = (v - peck).max(depth);
                self.feed_to(along(v));
                if v > depth + 1e-9 {
                    self.rapid(along(r_plane));
                    self.rapid(along((v + 0.5).min(r_plane)));
                }
            }
        } else {
            self.feed_to(along(depth));
        }
        // taps and reamers feed out, drills rapid out
        if matches!(code, 84 | 85 | 88 | 89) {
            self.feed_to(along(r_plane));
        }
        self.rapid(along(top));
    }

    fn rapid(&mut self, to: Pt) {
        if self.pos != to {
            self.out.stats.rapid_moves += 1;
        }
        self.emit(MoveKind::Rapid, to);
    }

    fn feed_to(&mut self, to: Pt) {
        self.check_feed();
        if self.pos != to {
            self.out.stats.feed_moves += 1;
        }
        self.emit(MoveKind::Feed, to);
    }

    fn check_feed(&mut self) {
        if self.feed <= 0.0 && !self.w_feed {
            self.w_feed = true;
            self.diag(Severity::Error, "Feed move with no feed rate: set F before or on this line");
        }
        if self.feed > 0.0 {
            let f = self.feed;
            let r = &mut self.out.stats.feed_range;
            *r = Some(match *r {
                None => (f, f),
                Some((a, b)) => (a.min(f), b.max(f)),
            });
        }
        // with a driven tool the main spindle is meant to be still
        // (nor is it a cut where the second channel's sub-spindle comes up at a feed to take hold of the part)
        if self.spindle_dir == 0 && !self.live_on && !self.w_spindle && !(self.channel > 1 && self.handed && self.sub.is_none()) {
            self.w_spindle = true;
            self.diag(Severity::Warning, "Feed move while the spindle and any driven tool are stopped (no M3/M4 or M133/M134 active)");
        }
    }

    /// End point named by X/Z (absolute, X on diameter) and U/W (incremental).
    fn target(&self, l: &Line, from: Pt) -> Pt {
        let mut t = from;
        if let Some(x) = l.get('X') {
            // Haas polar interpolation takes X as a plain coordinate
            t.x = if self.polar == 1 { x * self.units } else { x * self.units / 2.0 };
        }
        if let Some(u) = l.get('U') {
            t.x = from.x + u * self.units / 2.0;
        }
        if let Some(z) = l.get('Z') {
            t.z = z * self.units;
        }
        if let Some(w) = l.get('W') {
            t.z = from.z + w * self.units;
        }
        t
    }

    /// Points along an arc from `from` to `to`, in the (Z, X) plane. Returns
    /// only the end point if the arc cannot be built.
    fn arc_points(&mut self, l: &Line, from: Pt, to: Pt, cw: bool, report: bool) -> Vec<Pt> {
        // plane coordinates: a = Z, b = X
        let (sa, sb, ea, eb) = (from.z, from.x, to.z, to.x);
        let (ca, cb);
        if let Some(r) = l.get('R') {
            let r = r * self.units;
            let (dx, dy) = (ea - sa, eb - sb);
            let d = (dx * dx + dy * dy).sqrt();
            if d < 1e-9 || r.abs() < d / 2.0 - 1e-3 {
                if report {
                    self.diag(Severity::Error, "Arc radius R does not fit between its start and end points");
                }
                return vec![to];
            }
            let h = (r * r - d * d / 4.0).max(0.0).sqrt();
            let side = if cw == (r > 0.0) { 1.0 } else { -1.0 };
            ca = (sa + ea) / 2.0 + side * h * dy / d;
            cb = (sb + eb) / 2.0 - side * h * dx / d;
        } else if l.has('I') || l.has('K') {
            // I is a radius value even though X is a diameter
            ca = sa + l.get('K').unwrap_or(0.0) * self.units;
            cb = sb + l.get('I').unwrap_or(0.0) * self.units;
        } else {
            if report {
                self.diag(Severity::Error, "Arc needs a radius (R) or a centre (I/K)");
            }
            return vec![to];
        }
        let r0 = ((sa - ca).powi(2) + (sb - cb).powi(2)).sqrt();
        let r1 = ((ea - ca).powi(2) + (eb - cb).powi(2)).sqrt();
        if r0 < 1e-9 {
            return vec![to];
        }
        if report && (r0 - r1).abs() > 0.05 + 0.002 * r0 {
            self.diag(Severity::Warning, format!("Arc radius differs by {:.4} between start and end", (r0 - r1).abs() / self.units));
        }
        let a0 = (sb - cb).atan2(sa - ca);
        let a1 = (eb - cb).atan2(ea - ca);
        let mut sweep = a1 - a0;
        if cw && sweep > 0.0 {
            sweep -= 2.0 * PI;
        } else if !cw && sweep < 0.0 {
            sweep += 2.0 * PI;
        }
        let step = 2.0 * (1.0 - (0.005 / r0).min(0.5)).acos();
        let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(2, 720);
        (1..=n)
            .map(|k| {
                if k == n {
                    return to;
                }
                let t = k as f64 / n as f64;
                let (ang, r) = (a0 + sweep * t, r0 + (r1 - r0) * t);
                Pt { z: ca + r * ang.cos(), x: cb + r * ang.sin() }
            })
            .collect()
    }

    /// The finished shape described by blocks N`p` to N`q`, as a chain of
    /// points starting from the current position's projection onto the first block.
    fn profile(&mut self, p: f64, q: f64) -> Option<Vec<Pt>> {
        let lines = self.lines;
        let start = lines.iter().position(|l| l.n == Some(p))?;
        let end = lines.iter().skip(start).position(|l| l.n == Some(q))? + start;
        let mut at = self.pos;
        let mut motion = 1;
        let mut pts: Vec<Pt> = Vec::new();
        for l in &lines[start..=end] {
            for w in l.codes('G') {
                if matches!(w.value as i32, 0..=3) && w.value.fract() == 0.0 {
                    motion = w.value as i32;
                }
            }
            if !(l.has('X') || l.has('Z') || l.has('U') || l.has('W')) {
                continue;
            }
            let to = self.target(l, at);
            if motion >= 2 {
                pts.extend(self.arc_points(l, at, to, motion == 2, false));
            } else {
                pts.push(to);
            }
            at = to;
        }
        (!pts.is_empty()).then_some(pts)
    }

    /// G71: rough down to the profile in passes along Z.
    fn rough_turn(&mut self, l: &Line) {
        let (Some(p), Some(q)) = (l.get('P'), l.get('Q')) else { return };
        let Some(prof) = self.profile(p, q) else {
            self.diag(Severity::Error, format!("Roughing cycle: blocks N{} to N{} were not found", p, q));
            return;
        };
        let start = self.pos;
        let allow_x = l.get('U').unwrap_or(0.0) * self.units / 2.0;
        let allow_z = l.get('W').unwrap_or(0.0) * self.units;
        let depth = if self.rough_depth > 0.0 { self.rough_depth } else { 1.0 * self.units };
        let retract = self.rough_retract.max(0.2);
        // boring works outwards from below the profile, turning inwards from above it
        let inside = prof[0].x > start.x + 1e-9;
        let dir: f64 = if inside { 1.0 } else { -1.0 };
        let limit = if inside {
            prof.iter().map(|p| p.x).fold(f64::MIN, f64::max) - allow_x.abs()
        } else {
            prof.iter().map(|p| p.x).fold(f64::MAX, f64::min) + allow_x.abs()
        };
        // where the profile (plus allowance) is met at a given radius, coming from the start side
        let meet = |x: f64| -> Option<f64> {
            let mut prev = Pt { x: prof[0].x, z: start.z };
            for cur in &prof {
                let (a, b) = (prev.x, cur.x);
                let crosses = (a - x) * (b - x) <= 0.0 && (a - b).abs() > 1e-12;
                if crosses {
                    let t = (x - a) / (b - a);
                    return Some(prev.z + (cur.z - prev.z) * t + allow_z);
                }
                prev = *cur;
            }
            None
        };
        let mut x = start.x + dir * depth;
        let mut guard = 0;
        while (if inside { x < limit } else { x > limit }) && guard < 2000 {
            guard += 1;
            if let Some(z_end) = meet(x - dir * allow_x.abs()) {
                if z_end < start.z - 1e-6 {
                    self.rapid(Pt { x, z: start.z });
                    self.feed_to(Pt { x, z: z_end });
                    // pull off at 45 degrees, then back to the start side
                    self.feed_to(Pt { x: x - dir * retract, z: (z_end + retract).min(start.z) });
                    self.rapid(Pt { x: x - dir * retract, z: start.z });
                }
            }
            x += dir * depth;
        }
        // one pass along the shape, leaving the finishing allowance
        let first = Pt { x: prof[0].x - dir * allow_x.abs(), z: start.z };
        self.rapid(first);
        for pt in &prof {
            self.feed_to(Pt { x: pt.x - dir * allow_x.abs(), z: pt.z + allow_z });
        }
        self.rapid(Pt { x: start.x, z: self.pos.z });
        self.rapid(start);
        self.skip_to_n = Some(q);
    }

    /// G70 (and the fallback for G72 / G73): follow the profile once.
    fn follow_profile(&mut self, l: &Line, skip: bool) {
        let (Some(p), Some(q)) = (l.get('P'), l.get('Q')) else { return };
        let Some(prof) = self.profile(p, q) else {
            self.diag(Severity::Error, format!("Cycle: blocks N{} to N{} were not found", p, q));
            return;
        };
        let start = self.pos;
        self.rapid(Pt { x: prof[0].x, z: start.z });
        for pt in &prof {
            self.feed_to(*pt);
        }
        self.rapid(Pt { x: start.x, z: self.pos.z });
        self.rapid(start);
        if skip {
            self.skip_to_n = Some(q);
        }
    }

    /// G76: threading in passes of decreasing depth.
    fn thread_cycle(&mut self, l: &Line) {
        let start = self.pos;
        let end = self.target(l, start);
        // P (height) and Q (first cut) are written without a decimal point, in microns
        let micro = |v: f64| if v.fract() == 0.0 { v / 1000.0 } else { v };
        let height = micro(l.get('P').unwrap_or(0.0)) * self.units;
        let first = micro(l.get('Q').unwrap_or(0.0)) * self.units;
        if height <= 0.0 {
            self.diag(Severity::Error, "G76 needs the thread height P");
            return;
        }
        let first = if first > 0.0 { first.min(height) } else { height / 4.0 };
        // external threads are cut inwards from above, internal ones outwards
        let dir = if end.x < start.x { -1.0 } else { 1.0 };
        let crest = end.x - dir * height;
        let mut pass = 1.0f64;
        loop {
            let depth = (first * pass.sqrt()).min(height);
            let x = crest + dir * depth;
            self.rapid(Pt { x, z: start.z });
            self.feed_to(Pt { x, z: end.z });
            self.rapid(Pt { x: start.x, z: end.z });
            self.rapid(start);
            if depth >= height - 1e-9 || pass > 200.0 {
                break;
            }
            pass += 1.0;
        }
    }

    /// G90 / G92 / G94: one rectangular pass, repeated for each new X or Z.
    fn single_cycle(&mut self, l: &Line) {
        let start = self.pos;
        let mut end = self.cyc;
        if l.has('X') || l.has('U') {
            end.x = self.target(l, start).x;
        }
        if l.has('Z') || l.has('W') {
            end.z = self.target(l, start).z;
        }
        self.cyc = end;
        if self.motion == 94 {
            self.rapid(Pt { x: start.x, z: end.z });
            self.feed_to(end);
            self.feed_to(Pt { x: end.x, z: start.z });
        } else {
            self.rapid(Pt { x: end.x, z: start.z });
            self.feed_to(end);
            self.feed_to(Pt { x: start.x, z: end.z });
        }
        self.rapid(start);
    }

    fn exec(&mut self, l: &Line) {
        // ---- what a line says in a remark, or by being the first of a channel: it need have no words ----
        if let Some(n) = l.channel {
            // (the next channel's part of the program: it has its own end, and the sub-spindle's has the part only
            // from where it says where the back face is)
            self.channel = n.max(1);
            self.ended = false;
            self.sub = None;
            self.motion = 0;
            self.skip_to_n = None;
            return;
        }
        if !self.ended {
            if self.channel > 1 {
                if let Some(back) = l.back_face {
                    self.jump = self.sub.is_none();
                    self.sub = Some(back);
                }
            }
            if let Some(less) = l.regrip.filter(|_| self.swiss && self.sub.is_none()) {
                // (the headstock has let go and gone back along the bar: where the tool is on the part has not
                // changed, so the position is said again in the new terms)
                self.pos.z += self.regrip - less;
                self.regrip = less;
            }
        }
        if l.block_delete || (l.words.is_empty() && l.flags.is_empty()) {
            return;
        }
        // the profile blocks after a roughing cycle were already used by it
        if let Some(q) = self.skip_to_n {
            if l.n == Some(q) {
                self.skip_to_n = None;
            }
            return;
        }
        let g = |c: f64| l.has_code('G', c);
        let m = |c: f64| l.has_code('M', c);
        if self.ended {
            return;
        }

        if g(20.0) {
            self.units = 25.4;
        } else if g(21.0) {
            self.units = 1.0;
        }
        if g(98.0) {
            self.per_rev = false;
        } else if g(99.0) {
            self.per_rev = true;
        }
        // (the work offset: a lathe that does one part at two holdings, or at two spindles, has one for each)
        for (i, code) in [54.0, 55.0, 56.0, 57.0, 58.0, 59.0].iter().enumerate() {
            if g(*code) {
                self.wcs = i;
            }
        }
        if g(96.0) {
            self.css = true;
        } else if g(97.0) {
            self.css = false;
        }
        if g(50.0) {
            // with S it is the speed clamp; with X/Z it only renames the position
            if let Some(s) = l.get('S') {
                self.max_rpm = s.max(1.0);
            }
            return;
        }
        if let Some(s) = l.get('S') {
            if s < 0.0 {
                self.diag(Severity::Error, "Spindle speed S cannot be negative");
            } else {
                self.spindle = s;
                if !self.css && s > 0.0 {
                    let r = &mut self.out.stats.spindle_range;
                    *r = Some(match *r {
                        None => (s, s),
                        Some((a, b)) => (a.min(s), b.max(s)),
                    });
                }
            }
        }
        let cycle_params = g(71.0) || g(72.0) || g(73.0) || g(74.0) || g(75.0) || g(76.0);
        if let Some(f) = l.get('F') {
            if f <= 0.0 {
                self.diag(Severity::Error, "Feed rate F must be greater than zero");
            } else {
                self.feed = f * self.units;
            }
        }
        if let Some(t) = l.get('T') {
            // T0101: tool 1, offset 1
            let t = t.max(0.0) as u32;
            let tool = if t >= 100 { t / 100 } else { t };
            if tool != self.tool || self.out.stats.tools.is_empty() {
                self.out.stats.tool_changes += 1;
                self.tool = tool;
                if !self.out.stats.tools.contains(&tool) {
                    self.out.stats.tools.push(tool);
                }
            }
        }
        // (in the words of another make of lathe, M23, M24 and M25 are its back spindle's M3, M4 and M5)
        if m(3.0) || (self.own && m(23.0)) {
            self.spindle_dir = 1;
            self.w_spindle = false;
        } else if m(4.0) || (self.own && m(24.0)) {
            self.spindle_dir = -1;
            self.w_spindle = false;
        } else if m(5.0) || (self.own && m(25.0)) {
            self.spindle_dir = 0;
        }
        // driven tools: Haas M133/M134/M135, others M33/M34/M35 or M103/M104/M105 (which on a lathe with words
        // of its own may be something else altogether)
        if m(133.0) || m(134.0) || (!self.own && (m(33.0) || m(34.0) || m(103.0) || m(104.0))) {
            self.live_on = true;
            // the speed comes as P (Haas) or S
            if let Some(v) = l.get('P').or(l.get('S')) {
                self.live_rpm = v.max(0.0);
            }
        } else if m(135.0) || (!self.own && (m(35.0) || m(105.0))) {
            self.live_on = false;
        }
        if m(154.0) {
            self.c_engaged = true;
        } else if m(155.0) {
            self.c_engaged = false;
        }
        if g(17.0) {
            self.plane = 17;
            self.axial = true;
        } else if g(18.0) {
            self.plane = 18;
        } else if g(19.0) {
            self.plane = 19;
            self.axial = false;
        }
        if g(14.0) {
            // where the back face is: said in a remark on the line or just before, or else where the part was parted off
            let said = l.back_face.or_else(|| self.lines.iter().take(self.line + 3).skip(self.line.saturating_sub(2)).find_map(|x| x.back_face));
            self.sub = Some(said.or(self.parted).unwrap_or(0.0));
        } else if g(15.0) {
            self.sub = None;
        }
        if g(112.0) {
            self.polar = 1;
            self.axial = true;
        } else if g(12.1) {
            self.polar = 2;
            self.axial = true;
        } else if g(113.0) || g(13.1) {
            self.polar = 0;
        }
        if g(107.0) || g(7.1) {
            if !self.w_cycle {
                self.w_cycle = true;
                self.diag(Severity::Info, "Cylindrical interpolation (G107 / G7.1) is not unwrapped in the preview");
            }
        }
        if m(8.0) || m(7.0) {
            self.coolant = true;
        } else if m(9.0) {
            self.coolant = false;
        }
        if m(30.0) || m(2.0) {
            self.ended = true;
        }
        if g(4.0) {
            let secs = l.get('X').or(l.get('U')).or(l.get('P').map(|p| p / 1000.0)).unwrap_or(0.0).max(0.0);
            self.time += secs;
            self.out.stats.time += secs;
            self.out.stats.dwell_time += secs;
            if secs > 0.0 {
                self.out.stats.waits.push((self.out.segments.len(), secs));
            }
            return;
        }
        if g(28.0) || g(30.0) || g(53.0) {
            return; // the home position is not in the program
        }

        // ---- multi-block cycles ---------------------------------------------
        if cycle_params {
            let two_block_first = l.get('P').is_none() || (g(76.0) && !l.has('X') && !l.has('Z') && !l.has('U') && !l.has('W'));
            if g(71.0) || g(72.0) || g(73.0) {
                if !l.has('P') {
                    // first block: depth of cut and retract
                    self.rough_depth = l.get('U').or(l.get('W')).unwrap_or(0.0).abs() * self.units;
                    self.rough_retract = l.get('R').unwrap_or(0.0).abs() * self.units;
                } else if g(71.0) {
                    self.rough_turn(l);
                } else {
                    if !self.w_cycle {
                        self.w_cycle = true;
                        self.diag(Severity::Info, "G72 / G73 roughing is previewed as a single pass along the profile");
                    }
                    self.follow_profile(l, true);
                }
            } else if g(76.0) {
                if !two_block_first {
                    self.thread_cycle(l);
                }
            } else if l.has('X') || l.has('Z') || l.has('U') || l.has('W') {
                // G74 / G75: peck to the target and come back
                let start = self.pos;
                let to = self.target(l, start);
                self.feed_to(to);
                self.rapid(start);
            }
            return;
        }
        if g(70.0) {
            self.follow_profile(l, false);
            return;
        }

        // ---- motion -----------------------------------------------------------
        for w in l.codes('G') {
            let c = w.value;
            if c.fract() == 0.0 && matches!(c as i32, 80..=89) {
                // live drilling and tapping cycles; G80 cancels
                self.motion = if c == 80.0 { 0 } else { c as i32 };
                if c == 80.0 {
                    self.drill_depth = None;
                    self.drill_r = 0.0;
                }
                continue;
            }
            if c.fract() == 0.0 && matches!(c as i32, 0 | 1 | 2 | 3 | 32 | 90 | 92 | 94) {
                let was_cycle = self.motion >= 90;
                self.motion = c as i32;
                if self.motion >= 90 && !was_cycle {
                    self.cyc = self.pos;
                }
            }
        }
        // Y / V and C / H: the lathe's extra axes
        let (mut y_next, mut c_next) = (self.y, self.c);
        if let Some(y) = l.get('Y') {
            y_next = y * self.units;
        }
        if let Some(v) = l.get('V') {
            y_next = self.y + v * self.units;
        }
        if let Some(c) = l.get('C') {
            if self.polar == 2 {
                // Fanuc polar interpolation: C is a straight axis across the face
                y_next = c * self.units;
            } else {
                c_next = c;
            }
        }
        if let Some(h) = l.get('H') {
            c_next = self.c + h;
        }
        let extra = y_next != self.y || c_next != self.c || l.has('Y') || l.has('C');
        if !(l.has('X') || l.has('Z') || l.has('U') || l.has('W') || extra || (81..=89).contains(&self.motion) && l.has('R')) {
            return;
        }
        self.y_next = y_next;
        self.c_next = c_next;
        if (81..=89).contains(&self.motion) {
            let code = self.motion;
            self.live_drill(l, code);
            return;
        }
        let to = self.target(l, self.pos);
        match self.motion {
            0 => self.rapid(to),
            1 | 32 => self.feed_to(to),
            2 | 3 if self.plane == 19 || self.plane == 17 && self.polar == 1 => {
                // a driven tool going round: in the Y-Z plane (G19) with its centre as J and K from
                // the start, or across the end of the part in polar interpolation (G17) with I and J
                self.check_feed();
                let side = self.plane == 19;
                let (first, second) = if side { ('J', 'K') } else { ('I', 'J') };
                // (the two coordinates the circle is drawn in, and the one it is not)
                let (sa, sb, ea, eb) = if side { (self.y, self.pos.z, y_next, to.z) } else { (self.pos.x, self.y, to.x, y_next) };
                let (ca, cb) = (sa + l.get(first).unwrap_or(0.0) * self.units, sb + l.get(second).unwrap_or(0.0) * self.units);
                let (r0, r1) = ((sa - ca).hypot(sb - cb), (ea - ca).hypot(eb - cb));
                if !(l.has(first) || l.has(second)) || r0 < 1e-9 {
                    self.diag(Severity::Error, format!("An arc with a driven tool needs its centre as {first} and {second}"));
                    self.feed_to(to);
                    return;
                }
                if (r0 - r1).abs() > 0.05 + 0.002 * r0 {
                    self.diag(Severity::Warning, format!("Arc radius differs by {:.4} between start and end", (r0 - r1).abs() / self.units));
                }
                let cw = self.motion == 2;
                let (a0, a1) = ((sb - cb).atan2(sa - ca), (eb - cb).atan2(ea - ca));
                let mut sweep = a1 - a0;
                if (ea - sa).abs() < 1e-9 && (eb - sb).abs() < 1e-9 {
                    // back where it began: once right round
                    sweep = if cw { -2.0 * PI } else { 2.0 * PI };
                } else if cw && sweep > 0.0 {
                    sweep -= 2.0 * PI;
                } else if !cw && sweep < 0.0 {
                    sweep += 2.0 * PI;
                }
                let step = 2.0 * (1.0 - (0.005 / r0).min(0.5)).acos();
                let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(2, 720);
                let from = self.pos;
                for k in 1..=n {
                    let t = k as f64 / n as f64;
                    let (ang, r) = (a0 + sweep * t, r0 + (r1 - r0) * t);
                    let (a, b) = if k == n { (ea, eb) } else { (ca + r * ang.cos(), cb + r * ang.sin()) };
                    if side {
                        self.y_next = a;
                        self.emit(MoveKind::Arc, Pt { x: from.x + (to.x - from.x) * t, z: b });
                    } else {
                        self.y_next = b;
                        self.emit(MoveKind::Arc, Pt { x: a, z: from.z + (to.z - from.z) * t });
                    }
                }
                self.out.stats.arc_moves += 1;
            }
            2 | 3 => {
                self.check_feed();
                let pts = self.arc_points(l, self.pos, to, self.motion == 2, true);
                for p in pts {
                    self.emit(MoveKind::Arc, p);
                }
                self.out.stats.arc_moves += 1;
            }
            90 | 92 | 94 => self.single_cycle(l),
            _ => self.diag(Severity::Error, "Axis words with no motion mode active (no G0/G1/G2/G3 in effect)"),
        }
    }

    fn snapshot(&self) -> Snapshot {
        Snapshot {
            // shown the way the program writes it: X as a diameter
            pos: [self.pos.x * 2.0 / self.units, self.y / self.units, self.pos.z / self.units],
            rot: [self.c, 0.0, 0.0],
            feed: self.feed / self.units,
            spindle: self.spindle,
            spindle_dir: self.spindle_dir,
            tool: self.tool,
            metric: self.units == 1.0,
            absolute: true,
            plane: 1,
            wcs: self.wcs as u8,
            pallet: 1,
            coolant: self.coolant,
            motion: if self.motion < 0 { -1 } else { self.motion * 10 },
            time: self.time,
        }
    }
}

/// Does this look like a turning program rather than a milling one?
///
/// `Some(true)`: lathe-style tool words (T0101) or a turning cycle with its
/// P/Q profile blocks, and no Y moves or M6 tool changes. `Some(false)`: it
/// clearly mills. `None`: nothing to go on.
pub fn looks_like_lathe(lines: &[Line]) -> Option<bool> {
    let (mut turning, mut milling) = (0, 0);
    for l in lines {
        if l.has_code('M', 6.0) {
            // a tool change by M6 settles it: lathes index the turret with the T word alone
            return Some(false);
        }
        if l.has('Y') || (81..=89).any(|c| l.has_code('G', c as f64)) {
            milling += 1;
        }
        let four_digit_tool = l.get('T').map_or(false, |t| t >= 100.0) && !l.has_code('M', 6.0);
        let cycle = (l.has_code('G', 71.0) || l.has_code('G', 72.0) || l.has_code('G', 70.0)) && l.has('P') && l.has('Q');
        if four_digit_tool || cycle || l.has_code('G', 76.0) && l.has('F') {
            turning += 1;
        }
    }
    match (turning, milling) {
        // Y moves and drilling cycles also appear on lathes with driven tools
        (t, _) if t > 0 => Some(true),
        (0, m) if m > 0 => Some(false),
        _ => None,
    }
}

/// Is this a program for a sliding-headstock (Swiss type) lathe, whose Z feeds the bar out past the tools, so
/// that the part lies along Z+ from its front face?
///
/// It is where the program says so in a remark (`SWISS: Z+`, as BiCAM's own programs do). A program written at
/// the machine, or by another CAM system, says nothing, so it is also read from its moves. On a sliding
/// headstock the cuts are made at Z0 and on the plus side of it, and the turning feeds go towards Z+. On a fixed
/// headstock the cuts are on the minus side of the front face (or, with Z0 at the chuck, on the plus side but
/// fed towards Z-). Only the first channel is read: the sub-spindle's has a Z of its own.
pub fn feeds_the_bar_out(lines: &[Line]) -> bool {
    if lines.iter().any(|l| l.swiss) {
        return true;
    }
    let mut channel = 1u8;
    let mut channels = false;
    // 0 a rapid, 1 a feed, 2 anything else that moves
    let mut motion = 0;
    let mut z: Option<f64> = None;
    let (mut plus, mut minus) = (0.0f64, 0.0f64);
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for l in lines {
        if let Some(c) = l.channel {
            channel = c.max(1);
            channels = true;
            continue;
        }
        if channel != 1 {
            continue;
        }
        let mut once = false;
        for w in l.words.iter().filter(|w| w.letter == 'G') {
            match w.value {
                v if v == 0.0 => motion = 0,
                v if v == 1.0 || v == 2.0 || v == 3.0 || v == 32.0 || v == 33.0 => motion = 1,
                // a dwell, a return home, a move in the machine's own coordinates, a new zero: not a move of the part's
                v if v == 4.0 || v == 28.0 || v == 30.0 || v == 53.0 || v == 50.0 || v == 92.0 => once = true,
                v if (70.0..=79.0).contains(&v) || (80.0..=89.0).contains(&v) || (90.0..=94.0).contains(&v) => motion = 2,
                _ => {}
            }
        }
        if once {
            // (where the tool is after it cannot be told from the line)
            if l.has('Z') || l.has('W') {
                z = None;
            }
            continue;
        }
        let to = match (l.get('Z'), l.get('W'), z) {
            (Some(at), _, _) => Some(at),
            (None, Some(by), Some(from)) => Some(from + by),
            _ => None,
        };
        let cuts = motion == 1 && (to.is_some() || l.has('X') || l.has('U'));
        if let (true, Some(from)) = (cuts, z) {
            let at = to.unwrap_or(from);
            plus += (at - from).max(0.0);
            minus += (from - at).max(0.0);
            lo = lo.min(from).min(at);
            hi = hi.max(from).max(at);
        }
        if to.is_some() {
            z = to;
        }
    }
    // the cuts are at the front face and on the plus side of it, with next to nothing on the minus side
    let on_the_plus_side = hi > 0.0 && hi > 3.0 * (-lo).max(0.0);
    if plus + minus > 1e-6 {
        on_the_plus_side && plus >= 3.0 * minus
    } else {
        // (nothing is turned along the bar: a program in two channels with its cuts on the plus side is taken as one)
        channels && on_the_plus_side
    }
}

pub fn run(lines: &[Line], opt: &Options) -> Output {
    let mut m = Lathe {
        opt,
        lines,
        out: Output::default(),
        line: 0,
        pos: Pt { x: 0.0, z: 0.0 },
        units: 1.0,
        motion: 0,
        feed: 0.0,
        per_rev: true,
        spindle: 0.0,
        css: false,
        max_rpm: 3000.0,
        spindle_dir: 0,
        coolant: false,
        tool: 0,
        time: 0.0,
        rough_depth: 0.0,
        rough_retract: 0.0,
        cyc: Pt { x: 0.0, z: 0.0 },
        skip_to_n: None,
        ended: false,
        w_feed: false,
        w_spindle: false,
        w_cycle: false,
        y: 0.0,
        y_next: 0.0,
        c: 0.0,
        c_next: 0.0,
        live_on: false,
        live_rpm: 0.0,
        c_engaged: false,
        plane: 18,
        axial: true,
        polar: 0,
        sub: None,
        swiss: feeds_the_bar_out(lines),
        parted: None,
        regrip: 0.0,
        channel: 1,
        handed: lines.iter().any(|l| l.back_face.is_some()),
        own: lines.iter().any(|l| l.worded),
        jump: false,
        wcs: 0,
        drill_depth: None,
        drill_r: 0.0,
        drill_q: 0.0,
    };
    m.out.stats.lathe = true;
    m.out.stats.sliding = m.swiss;
    m.out.snapshots.reserve(lines.len());
    for (i, l) in lines.iter().enumerate() {
        m.line = i;
        m.exec(l);
        let s = m.snapshot();
        m.out.snapshots.push(s);
    }
    m.out.stats.metric = m.units == 1.0;
    m.out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::parse::parse_program;
    use crate::gcode::reference::Dialect;

    fn run_src(src: &str) -> Output {
        run(&parse_program(src), &Options { dialect: Dialect::Lathe, rapid_rate: 6000.0 })
    }

    /// A program for a sliding headstock is told by which way its cuts go, where it does not say so itself: one
    /// written at the machine has no remark of BiCAM's in it. Read without the remark, each of BiCAM's own
    /// sliding-headstock programs comes out as it does with it, and no fixed-headstock program is taken for one.
    #[test]
    fn a_sliding_headstock_program_is_told_by_which_way_it_cuts() {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("testing").join("programs").join("lathe");
        let mut names: Vec<String> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().to_string_lossy().into_owned()).collect();
        names.sort();
        let mut sliding = Vec::new();
        for name in &names {
            let text = std::fs::read_to_string(dir.join(name)).unwrap();
            let says = text.contains("( SWISS: Z+");
            let bare: String = text.lines().filter(|l| !l.contains("( SWISS: Z+")).map(|l| format!("{l}\n")).collect();
            let found = feeds_the_bar_out(&parse_program(&bare));
            assert_eq!(found, says, "{name}: read from its moves alone");
            if says {
                sliding.push(name.clone());
                // the cuts land where they do with the remark: the same stretch of the part, the same length cut
                let (with, without) = (run_src(&text), run_src(&bare));
                assert!(with.stats.sliding && without.stats.sliding, "{name}");
                assert_eq!(with.stats.cut_bounds, without.stats.cut_bounds, "{name}");
                assert!((with.stats.feed_len - without.stats.feed_len).abs() < 1e-6, "{name}");
            } else {
                assert!(!run_src(&text).stats.sliding, "{name}");
            }
        }
        assert_eq!(sliding, ["citizen_m32_pin.nc", "swiss_long_shaft.nc", "swiss_pin.nc", "swiss_two_channels.nc"]);
        let told = |src: &str| feeds_the_bar_out(&parse_program(src));
        // as typed at a sliding-headstock lathe: face at Z0, turn towards Z+, part off at the far end
        let citizen = "$1\nG50 S6000\nM3 S1=3000\nT0100\nG0 X13. Z-0.5\nG1 X-1. F0.03\nG0 X8. Z0\nG1 Z15. F0.05\nX10.\nZ25.\nG0 X13.\nT0300\nG0 Z27.\nG1 X-1. F0.02\nM5\n$2\nG0 Z-5.\nG1 Z-20. F0.05\nM2\n";
        assert!(told(citizen));
        // the same cuts on a fixed headstock: on the minus side of the face, fed towards Z-
        assert!(!told("T0101\nG0 X52. Z2.\nG1 Z-40. F0.2\nG0 X54. Z2.\nG0 X50.\nG1 Z-40.\nG0 X100. Z100.\nM30\n"));
        // a fixed headstock with Z0 at the chuck: the cuts are on the plus side, but they are fed towards Z-
        assert!(!told("T0101\nG0 X52. Z62.\nG1 Z20. F0.2\nG0 X54. Z62.\nG0 X50.\nG1 Z20.\nG0 X100. Z150.\nM30\n"));
        // incremental moves count as the absolute ones do
        assert!(told("T0101\nG0 X8. Z0\nG1 W15. F0.05\nG0 U4.\nG0 Z0\nG0 X6.\nG1 W15.\nM30\n"));
        // nothing turned along the bar, only a face, a groove and the cut-off: a program in two channels is one
        let grooved = "G0 X13. Z0\nG1 X-1. F0.03\nG0 X13.\nG0 Z10.\nG1 X6. F0.02\nG0 X13.\nG0 Z25.\nG1 X-1.\nM30\n";
        assert!(!told(grooved));
        assert!(told(&format!("$1\n{grooved}$2\nM30\n")));
        // a return home, a dwell and a new zero are not moves of the part's
        assert!(!told("T0101\nG0 X52. Z2.\nG1 Z-40. F0.2\nG28 U0 W0\nG4 U1.5\nG50 Z300.\nM30\n"));
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6
    }

    #[test]
    fn a_back_spindle_with_codes_of_its_own_is_seen_to_turn() {
        // (M23 and M25 are the back spindle's M3 and M5 on a Citizen; M33 there is the parts separator, not a driven tool)
        let cut = "G99\nT3100\nM23 S2=2000\nG0 X14. Z0. T31\nG1 X-1. F0.1\nM33\nM25\nM99";
        let own = run_src(&format!("( POST: CITIZEN CINCOM M32 )\n{cut}"));
        assert!(!own.diagnostics.iter().any(|d| d.message.contains("spindle")), "{:?}", own.diagnostics);
        // (15 mm of diameter is 7.5 mm of travel, at 0.1 mm a turn and 2000 turns a minute: 2.25 s)
        let feed: f64 = own.segments.iter().filter(|s| s.kind == MoveKind::Feed).map(|s| s.time).sum();
        assert!(close(feed, 7.5 / (0.1 * 2000.0) * 60.0), "{feed}");
        // without the remark M23 is no spindle code, and the feed move is warned of as it always was
        let plain = run_src(cut);
        assert!(plain.diagnostics.iter().any(|d| d.message.starts_with("Feed move while the spindle")), "{:?}", plain.diagnostics);
    }

    #[test]
    fn diameter_and_incremental_words() {
        let o = run_src("G21 G99\nG97 S1000 M3\nG0 X40. Z2.\nG1 Z-10. F0.2\nU-10. W-5.\nM30");
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        // X40 is a 20 mm radius, laid along world Z; lathe Z lies along world X
        assert_eq!(o.segments[0].to, [2.0, 0.0, 20.0]);
        assert_eq!(o.segments[1].to, [-10.0, 0.0, 20.0]);
        // U-10 is 10 off the diameter: 5 off the radius
        assert_eq!(o.segments[2].to, [-15.0, 0.0, 15.0]);
        // the readout is back in program terms
        assert_eq!(o.snapshots[4].pos, [30.0, 0.0, -15.0]);
        // 12 mm at 0.2 mm/rev and 1000 rpm = 200 mm/min = 3.6 s
        assert!(close(o.segments[1].time, 3.6));
        assert!(o.stats.lathe);
    }

    #[test]
    fn tool_words_and_surface_speed() {
        let o = run_src("G21 G99\nT0303\nG50 S2000\nG96 S200 M3\nG0 X100. Z0.\nG1 X20. F0.2\nM30");
        assert_eq!(o.stats.tools, vec![3]);
        assert_eq!(o.segments[0].tool, 3);
        // 637 rpm at X100 rising to the 2000 rpm clamp at X20: about 1320 rpm on
        // average, so 264 mm/min, and the 40 mm face takes about 9 s
        let t = o.segments[1].time;
        assert!(t > 8.5 && t < 9.6, "{t}");
    }

    #[test]
    fn arcs_in_the_zx_plane() {
        // a 5 mm convex corner from X30 Z-25 to X40 Z-30
        let o = run_src("G21 G99 G97 S500 M3\nG0 X30. Z-25.\nG3 X40. Z-30. R5. F0.1\nM30");
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let arc: Vec<_> = o.segments.iter().filter(|s| s.kind == MoveKind::Arc).collect();
        let len: f64 = arc.iter().map(|s| s.length()).sum();
        assert!((len - 2.5 * PI).abs() < 0.01, "{len}");
        // the corner bulges outwards: its midpoint is further from the axis than the chord
        let mid = arc[arc.len() / 2 - 1].to;
        assert!(mid[2] > 17.5 + 0.5, "{mid:?}");
    }

    #[test]
    fn roughing_and_finishing_cycles() {
        let src = "G21 G99 G97 S800 M3\nG0 X50. Z2.\nG71 U2. R0.5\nG71 P10 Q30 U0.4 W0.1 F0.25\nN10 G0 X20.\nN20 G1 Z-20. F0.1\nN30 X50.\nG70 P10 Q30\nM30";
        let o = run_src(src);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        // rough passes at radius 23, 21, ... down to just above the 10 mm profile radius
        let levels: Vec<f64> = o
            .segments
            .iter()
            .filter(|s| s.line == 3 && s.kind == MoveKind::Feed && close(s.from[2], s.to[2]) && s.from[0] > s.to[0])
            .map(|s| s.to[2])
            .collect();
        assert!(levels.len() >= 7, "{levels:?}");
        assert!(close(levels[0], 23.0) && levels.iter().all(|x| *x >= 10.2 - 1e-9));
        // every rough pass stops short of the shoulder by the Z allowance
        assert!(o.segments.iter().filter(|s| s.line == 3).all(|s| s.to[0] >= -20.0 + 0.1 - 1e-6));
        // the profile blocks themselves are not run twice
        assert!(o.segments.iter().all(|s| !(4..=6).contains(&s.line)));
        // the finish pass reaches the true size and the tool comes back to the start
        assert!(o.segments.iter().any(|s| s.line == 7 && close(s.to[2], 10.0) && close(s.to[0], -20.0)));
        assert_eq!(o.segments.last().unwrap().to, [2.0, 0.0, 25.0]);
    }

    #[test]
    fn threading_cycle_deepens_each_pass() {
        let o = run_src("G21 G99 G97 S600 M3\nG0 X22. Z5.\nG76 P010060 Q100 R0.05\nG76 X18.16 Z-20. P920 Q300 F1.5\nM30");
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let cuts: Vec<f64> = o.segments.iter().filter(|s| s.kind == MoveKind::Feed).map(|s| s.to[2]).collect();
        assert!(cuts.len() >= 5, "{cuts:?}");
        assert!(cuts.windows(2).all(|w| w[1] < w[0]));
        // first pass 0.3 below the crest (9.08 + 0.92), last pass at the root
        assert!(close(cuts[0], 9.7) && close(*cuts.last().unwrap(), 9.08));
    }

    #[test]
    fn single_turning_cycle_repeats() {
        let o = run_src("G21 G99 G97 S800 M3\nG0 X50. Z2.\nG90 X46. Z-30. F0.2\nX42.\nX38.\nG0 X100.\nM30");
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let cuts: Vec<f64> = o.segments.iter().filter(|s| s.kind == MoveKind::Feed && s.to[0] < s.from[0]).map(|s| s.to[2]).collect();
        assert_eq!(cuts, vec![23.0, 21.0, 19.0]);
    }

    #[test]
    fn telling_lathe_from_mill() {
        let lathe = parse_program("G21 G99\nT0101\nG0 X50. Z2.\nG71 U2. R0.5\nG71 P10 Q20 U0.4 F0.2\nN10 G0 X20.\nN20 G1 Z-5.\nM30");
        assert_eq!(looks_like_lathe(&lathe), Some(true));
        let mill = parse_program("G21 G90\nT1 M6\nG0 X10. Y5.\nG81 Z-5. R2. F100.\nM30");
        assert_eq!(looks_like_lathe(&mill), Some(false));
        // a lathe with driven tools uses Y and drilling cycles too
        let mill_turn = parse_program("G21\nT0606\nM133 P2000\nG0 X20. Y0. C0.\nG83 Z-10. Q3. F60.\nM30");
        assert_eq!(looks_like_lathe(&mill_turn), Some(true));
        assert_eq!(looks_like_lathe(&parse_program("G21\nG0 X1. Z2.\nM30")), None);
    }

    #[test]
    fn c_and_y_axes_and_live_drilling() {
        let src = "G21 G98\nT0606\nM154\nM133 P2000\nG0 X20. Z2. C0. Y0.\nG83 Z-10. R0. Q3. F60.\nC90.\nG80\nG0 Y5.\nH45.\nM135\nM155\nM30";
        let o = run_src(src);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        assert!(o.stats.live_tooling && o.stats.y_axis && o.stats.rotary_used[0]);
        // every cutting move here is an end-working driven tool
        assert!(o.segments.iter().all(|s| s.mode == MODE_LIVE_AXIAL));
        // two holes, pecked 3 mm at a time down to Z-10
        let deepest: Vec<_> = o.segments.iter().filter(|s| s.kind == MoveKind::Feed && close(s.to[0], -10.0)).collect();
        assert_eq!(deepest.len(), 2);
        assert_eq!((deepest[0].rot_to[0], deepest[1].rot_to[0]), (0.0, 90.0));
        let pecks = o.segments.iter().filter(|s| s.line == 5 && s.kind == MoveKind::Feed).count();
        assert_eq!(pecks, 4);
        // Y and incremental C afterwards
        let last = o.segments.last().unwrap();
        assert_eq!((last.to[1], last.rot_to[0]), (5.0, 135.0));
        assert_eq!(o.snapshots[9].rot[0], 135.0);
        assert_eq!(o.snapshots[9].pos[1], 5.0);
    }

    #[test]
    fn cross_drilling_and_polar_milling() {
        // G87 drills into the side: X is the depth, as a diameter
        let o = run_src("G21 G98\nM154\nM133 P1500\nG19\nG0 X54. Z-30. C0.\nG87 X30. R-1. F50.\nG80\nM30");
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let feed = o.segments.iter().find(|s| s.kind == MoveKind::Feed).unwrap();
        assert_eq!(feed.mode, MODE_LIVE_RADIAL);
        assert_eq!((feed.from[2], feed.to[2], feed.to[0]), (26.0, 15.0, -30.0));

        // Haas G112: X and Y are plain coordinates across the face
        let o = run_src("G21 G98\nM154\nM133 P2500\nG17 G112\nG0 X20. Y0. Z2.\nG1 Z-5. F80.\nG1 X0. Y20. F150.\nG113\nM30");
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let cut = o.segments.last().unwrap();
        assert_eq!(cut.to, [-5.0, 20.0, 0.0]);
        assert_eq!(cut.mode, MODE_LIVE_AXIAL);
        // Fanuc G12.1: X on diameter, C as the cross axis in mm
        let o = run_src("G21 G98\nM154\nM133 P2500\nG12.1\nG0 X40. C0. Z2.\nG1 X0. C20. F150.\nG13.1\nM30");
        assert_eq!(o.segments.last().unwrap().to, [2.0, 20.0, 0.0]);
        assert!(!o.stats.rotary_used[0]);
    }

    #[test]
    fn plain_turning_is_not_live_tooling() {
        let o = run_src("G21 G99 G97 S800 M3\nG0 X40. Z2.\nG1 Z-10. F0.2\nM30");
        assert!(!o.stats.live_tooling && !o.stats.y_axis);
        assert!(o.segments.iter().all(|s| s.mode == MODE_TURN));
    }

    #[test]
    fn missing_profile_is_an_error() {
        let o = run_src("G21 G99 G97 S800 M3\nG0 X50. Z2.\nG71 U2. R0.5\nG71 P100 Q200 U0.4 W0.1 F0.25\nM30");
        assert!(o.diagnostics.iter().any(|d| d.message.contains("were not found")));
    }
}
