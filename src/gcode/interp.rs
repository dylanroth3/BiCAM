//! Modal interpreter: turns parsed lines into toolpath segments, per-line
//! machine state, statistics and state-dependent diagnostics.
//!
//! Internally everything is millimetres in machine coordinates.

use super::parse::Line;
use super::reference::Dialect;
use super::{Diagnostic, Severity};
use std::f64::consts::PI;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoveKind {
    Rapid,
    Feed,
    Arc,
    Extrude,
}

#[derive(Debug, Clone, Copy)]
pub struct Segment {
    pub line: usize,
    pub kind: MoveKind,
    pub from: [f64; 3],
    pub to: [f64; 3],
    /// Seconds.
    pub time: f64,
    /// Tool in the spindle during the move.
    pub tool: u32,
    /// Work offset the move was programmed in (see [`wcs_name`]).
    pub wcs: u8,
    /// Rotary axes A, B, C at the start and end of the move, degrees.
    pub rot_from: [f32; 3],
    pub rot_to: [f32; 3],
    /// The pallet in the machine during the move (1, 2, ...).
    pub pallet: u8,
    /// How the tool is cutting: [`MODE_MILL`], or on a lathe one of
    /// [`MODE_TURN`], [`MODE_LIVE_AXIAL`], [`MODE_LIVE_RADIAL`].
    pub mode: u8,
    /// On a lathe: the part is at the sub-spindle during the move, held by its front, and the tool works on
    /// its back. The move is laid out where it happens on the part.
    pub back: bool,
}

/// A rotating tool, pointing along the (possibly tilted) Z axis.
pub const MODE_MILL: u8 = 0;
/// The work turns and a fixed lathe tool cuts it.
pub const MODE_TURN: u8 = 1;
/// A driven tool on a lathe, lying along the spindle axis (end work).
pub const MODE_LIVE_AXIAL: u8 = 2;
/// A driven tool on a lathe, pointing at the spindle axis (cross work).
pub const MODE_LIVE_RADIAL: u8 = 3;

impl Segment {
    pub fn length(&self) -> f64 {
        dist(self.from, self.to)
    }
}

/// Machine state after a line has executed, in program units and work coordinates.
#[derive(Debug, Clone, Copy, Default)]
pub struct Snapshot {
    pub pos: [f64; 3],
    /// Rotary axes A, B, C, degrees.
    pub rot: [f64; 3],
    pub feed: f64,
    pub spindle: f64,
    /// 0 off, 1 CW, -1 CCW
    pub spindle_dir: i8,
    pub tool: u32,
    pub metric: bool,
    pub absolute: bool,
    pub plane: u8,
    pub wcs: u8,
    /// Pallet in the machine.
    pub pallet: u8,
    pub coolant: bool,
    /// Active motion code times ten (G38.2 = 382), or -1 for none.
    pub motion: i32,
    /// Elapsed seconds.
    pub time: f64,
}

/// G54-G59, G59.1-G59.3, then the extended offsets G54.1 P1-P99 / G154 P1-P99.
pub const WCS_SLOTS: usize = 9 + 99;

/// Display name of a work offset index.
pub fn wcs_name(idx: u8) -> String {
    const BASE: [&str; 9] = ["G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3"];
    match BASE.get(idx as usize) {
        Some(n) => n.to_string(),
        None => format!("G54.1 P{}", idx as usize - 8),
    }
}

#[derive(Debug, Clone, Default)]
pub struct Stats {
    /// Work offsets that have motion, in order of first use.
    pub wcs_used: Vec<u8>,
    /// Pallets that have motion, in order of first use, and how often they are exchanged.
    pub pallets_used: Vec<u8>,
    pub pallet_changes: usize,
    /// Bounds of all motion, mm.
    pub bounds: Option<([f64; 3], [f64; 3])>,
    /// Bounds of cutting / extruding motion only, mm.
    pub cut_bounds: Option<([f64; 3], [f64; 3])>,
    pub rapid_len: f64,
    pub feed_len: f64,
    pub time: f64,
    pub dwell_time: f64,
    /// Every wait the program makes with nothing moving (a dwell, a pallet exchange): how many moves had
    /// been made when it began, and how long it lasts in seconds.
    pub waits: Vec<(usize, f64)>,
    pub tools: Vec<u32>,
    pub tool_changes: usize,
    pub feed_range: Option<(f64, f64)>,
    pub spindle_range: Option<(f64, f64)>,
    /// Which of A, B, C the program moves, and how far each swings (degrees).
    pub rotary_used: [bool; 3],
    pub rotary_range: [(f64, f64); 3],
    /// Tool-centre-point control (G43.4 / G43.5 / G234) is used, so XYZ are
    /// already in the part's own frame.
    pub tcp: bool,
    /// The program was read as a lathe program: segments are laid out with the
    /// spindle axis along world X and the radius along world Z.
    pub lathe: bool,
    /// A lathe program for a sliding headstock (Swiss type): its Z feeds the bar out, so the part lies along
    /// Z+ from its front face. Said by the program in a remark, or read from which way its cuts go.
    pub sliding: bool,
    /// A lathe program that works on the back of the part at a sub-spindle: where the back face is along
    /// the part, as the view has it (the front face is 0, the part lies on the minus side), the last it was said.
    pub back_face: Option<f64>,
    /// A lathe program that also mills or drills with driven tools.
    pub live_tooling: bool,
    /// The lathe's Y axis is used.
    pub y_axis: bool,
    pub rapid_moves: usize,
    pub feed_moves: usize,
    pub arc_moves: usize,
    /// Net filament fed, mm (printers).
    pub filament: f64,
    pub metric: bool,
}

#[derive(Debug, Clone)]
pub struct Options {
    pub dialect: Dialect,
    /// Traverse rate used for timing rapids, mm/min.
    pub rapid_rate: f64,
}

impl Default for Options {
    fn default() -> Self {
        Self { dialect: Dialect::Generic, rapid_rate: 5000.0 }
    }
}

#[derive(Debug, Clone, Default)]
pub struct Output {
    pub segments: Vec<Segment>,
    /// One per source line.
    pub snapshots: Vec<Snapshot>,
    pub stats: Stats,
    pub diagnostics: Vec<Diagnostic>,
}

fn dist(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn grow(b: &mut Option<([f64; 3], [f64; 3])>, p: [f64; 3]) {
    match b {
        None => *b = Some((p, p)),
        Some((lo, hi)) => {
            for i in 0..3 {
                lo[i] = lo[i].min(p[i]);
                hi[i] = hi[i].max(p[i]);
            }
        }
    }
}

const AXES: [char; 3] = ['X', 'Y', 'Z'];
const ROT: [char; 3] = ['A', 'B', 'C'];
/// Time allowed for one pallet exchange, seconds.
pub const PALLET_CHANGE_SECS: f64 = 15.0;
/// Traverse rate assumed for rotary axes, degrees per minute.
const ROTARY_RAPID: f64 = 7200.0;

/// Rotate `v` by the rotary angles (degrees): about X by A, then Y by B, then
/// Z by C. This is the tool's orientation relative to the part, and the
/// transform that carries a table-machine position onto the part.
pub fn rot_apply(rot: [f64; 3], v: [f64; 3]) -> [f64; 3] {
    let (sa, ca) = rot[0].to_radians().sin_cos();
    let (sb, cb) = rot[1].to_radians().sin_cos();
    let (sc, cc) = rot[2].to_radians().sin_cos();
    let v = [v[0], v[1] * ca - v[2] * sa, v[1] * sa + v[2] * ca];
    let v = [v[0] * cb + v[2] * sb, v[1], -v[0] * sb + v[2] * cb];
    [v[0] * cc - v[1] * sc, v[0] * sc + v[1] * cc, v[2]]
}
const OFFS: [char; 3] = ['I', 'J', 'K'];

#[derive(Clone, Copy, PartialEq)]
enum FeedMode {
    PerMinute,
    InverseTime,
    PerRev,
}

struct Machine<'a> {
    opt: &'a Options,
    out: Output,
    line: usize,
    pos: [f64; 3],
    e: f64,
    e_abs: bool,
    g92: [f64; 3],
    wcs_off: [[f64; 3]; WCS_SLOTS],
    wcs: usize,
    units: f64,
    absolute: bool,
    arc_abs: bool,
    plane: u8,
    /// Motion code times ten, -1 none.
    motion: i32,
    feed: f64,
    feed_mode: FeedMode,
    spindle: f64,
    spindle_dir: i8,
    coolant: bool,
    tool: u32,
    next_tool: Option<u32>,
    retract_r: bool,
    cyc_z: Option<f64>,
    cyc_r: Option<f64>,
    cyc_q: Option<f64>,
    cyc_p: f64,
    initial_z: f64,
    rot: [f64; 3],
    /// Where the rotary axes will be at the end of the piece being emitted.
    rot_next: [f64; 3],
    time: f64,
    ended: bool,
    // one-shot warnings
    w_feed: bool,
    w_units: bool,
    w_spindle: bool,
    w_after_end: bool,
    pallet: u8,
    units_set: bool,
}

impl<'a> Machine<'a> {
    fn diag(&mut self, sev: Severity, span: Option<(usize, usize)>, msg: impl Into<String>) {
        let (start, end) = span.unwrap_or((0, usize::MAX));
        self.out.diagnostics.push(Diagnostic {
            line: self.line,
            start,
            end,
            severity: sev,
            message: msg.into(),
        });
    }

    fn offset(&self, i: usize) -> f64 {
        self.wcs_off[self.wcs][i] + self.g92[i]
    }

    fn work_pos(&self) -> [f64; 3] {
        let mut p = [0.0; 3];
        for i in 0..3 {
            p[i] = (self.pos[i] - self.offset(i)) / self.units;
        }
        p
    }

    /// Target in machine mm from the axis words on a line.
    fn target(&self, l: &Line, machine_coords: bool) -> [f64; 3] {
        let mut t = self.pos;
        for i in 0..3 {
            if let Some(v) = l.get(AXES[i]) {
                let v = v * self.units;
                t[i] = if machine_coords {
                    v
                } else if self.absolute {
                    v + self.offset(i)
                } else {
                    self.pos[i] + v
                };
            }
        }
        t
    }

    fn move_time(&self, len: f64, rapid: bool) -> f64 {
        if len <= 0.0 {
            return 0.0;
        }
        if rapid && !(self.opt.dialect.is_printer() && self.feed > 0.0) {
            return len / self.opt.rapid_rate.max(1.0) * 60.0;
        }
        match self.feed_mode {
            FeedMode::PerMinute if self.feed > 0.0 => len / self.feed * 60.0,
            FeedMode::InverseTime if self.feed > 0.0 => 60.0 / self.feed,
            FeedMode::PerRev if self.feed > 0.0 && self.spindle > 0.0 => {
                len / (self.feed * self.spindle) * 60.0
            }
            _ => 0.0,
        }
    }

    fn emit(&mut self, kind: MoveKind, to: [f64; 3], time: f64) {
        let from = self.pos;
        self.pos = to;
        let len = dist(from, to);
        let (rot_from, rot_to) = (self.rot, self.rot_next);
        self.rot = rot_to;
        let swing = (0..3).map(|i| (rot_to[i] - rot_from[i]).abs()).fold(0.0, f64::max);
        if len < 1e-12 && swing < 1e-9 {
            return;
        }
        let mut time = time;
        if swing > 0.0 {
            for i in 0..3 {
                if (rot_to[i] - rot_from[i]).abs() > 1e-9 {
                    let r = &mut self.out.stats.rotary_range[i];
                    if !self.out.stats.rotary_used[i] {
                        *r = (rot_from[i].min(rot_to[i]), rot_from[i].max(rot_to[i]));
                    } else {
                        *r = (r.0.min(rot_from[i]).min(rot_to[i]), r.1.max(rot_from[i]).max(rot_to[i]));
                    }
                    self.out.stats.rotary_used[i] = true;
                }
            }
            if kind == MoveKind::Rapid {
                // rotary axes have their own, slower, traverse rate
                time = time.max(swing / ROTARY_RAPID * 60.0);
            } else if len < 1e-9 && self.feed > 0.0 && self.feed_mode == FeedMode::PerMinute {
                // a pure rotation: F is degrees per minute
                time = swing / (self.feed / self.units) * 60.0;
            }
        }
        self.time += time;
        let st = &mut self.out.stats;
        st.time += time;
        grow(&mut st.bounds, from);
        grow(&mut st.bounds, to);
        if kind == MoveKind::Rapid {
            st.rapid_len += len;
        } else {
            st.feed_len += len;
            grow(&mut st.cut_bounds, from);
            grow(&mut st.cut_bounds, to);
        }
        if !self.out.stats.pallets_used.contains(&self.pallet) {
            self.out.stats.pallets_used.push(self.pallet);
        }
        if !self.out.stats.wcs_used.contains(&(self.wcs as u8)) {
            self.out.stats.wcs_used.push(self.wcs as u8);
        }
        self.out.segments.push(Segment {
            line: self.line,
            kind,
            from,
            to,
            time,
            tool: self.tool,
            wcs: self.wcs as u8,
            pallet: self.pallet,
            rot_from: rot_from.map(|v| v as f32),
            rot_to: rot_to.map(|v| v as f32),
            mode: MODE_MILL,
            back: false,
        });
    }

    fn rapid(&mut self, to: [f64; 3]) {
        let t = self.move_time(dist(self.pos, to), true);
        self.emit(MoveKind::Rapid, to, t);
    }

    fn feed_to(&mut self, to: [f64; 3]) {
        let t = self.move_time(dist(self.pos, to), false);
        self.emit(MoveKind::Feed, to, t);
    }

    fn dwell(&mut self, secs: f64) {
        let secs = secs.max(0.0);
        self.time += secs;
        self.out.stats.time += secs;
        self.out.stats.dwell_time += secs;
        if secs > 0.0 {
            self.out.stats.waits.push((self.out.segments.len(), secs));
        }
    }

    fn check_feed_move(&mut self) {
        if self.feed <= 0.0 && !self.w_feed {
            self.w_feed = true;
            self.diag(Severity::Error, None, "Feed move with no feed rate: set F before or on this line");
        }
        if self.feed_mode == FeedMode::PerMinute && self.feed > 0.0 {
            let r = &mut self.out.stats.feed_range;
            *r = Some(match *r {
                None => (self.feed, self.feed),
                Some((a, b)) => (a.min(self.feed), b.max(self.feed)),
            });
        }
        let d = self.opt.dialect;
        if matches!(d, Dialect::Generic | Dialect::Fanuc | Dialect::LinuxCnc)
            && self.spindle_dir == 0
            && !self.w_spindle
        {
            self.w_spindle = true;
            self.diag(Severity::Warning, None, "Feed move while the spindle is stopped (no M3/M4 active)");
        }
    }

    fn check_units(&mut self) {
        if !self.units_set && !self.w_units && !self.opt.dialect.is_printer() {
            self.w_units = true;
            self.diag(
                Severity::Info,
                None,
                "Motion before G20/G21: units depend on whatever the machine was left in (assuming mm)",
            );
        }
    }

    fn arc(&mut self, l: &Line, cw: bool, machine_coords: bool) {
        let (a, b, c) = match self.plane {
            0 => (0, 1, 2),
            1 => (2, 0, 1),
            _ => (1, 2, 0),
        };
        let start = self.pos;
        let end = self.target(l, machine_coords);
        let has_off = l.has(OFFS[a]) || l.has(OFFS[b]);
        let r_word = l.get('R');
        let (ca, cb);
        if let Some(r) = r_word {
            if has_off {
                self.diag(Severity::Error, None, "Arc has both R and I/J/K: use one or the other");
            }
            let r = r * self.units;
            let dx = end[a] - start[a];
            let dy = end[b] - start[b];
            let d = (dx * dx + dy * dy).sqrt();
            if d < 1e-9 {
                self.diag(Severity::Error, None, "R-format arc with identical start and end point is undefined; use I/J/K for full circles");
                self.pos = end;
                return;
            }
            let mut h2 = r * r - d * d / 4.0;
            if h2 < 0.0 {
                if h2 < -(1e-3 * r.abs().max(1.0)) {
                    self.diag(
                        Severity::Error,
                        None,
                        format!(
                            "Arc radius {:.4} is too small to span the {:.4} between start and end",
                            r.abs() / self.units,
                            d / self.units
                        ),
                    );
                    self.feed_to(end);
                    return;
                }
                h2 = 0.0;
            }
            let h = h2.sqrt();
            // centre lies to the right of travel for a CW minor arc
            let side = if cw == (r > 0.0) { 1.0 } else { -1.0 };
            ca = (start[a] + end[a]) / 2.0 + side * h * dy / d;
            cb = (start[b] + end[b]) / 2.0 - side * h * dx / d;
        } else if has_off {
            let oa = l.get(OFFS[a]).unwrap_or(0.0) * self.units;
            let ob = l.get(OFFS[b]).unwrap_or(0.0) * self.units;
            if self.arc_abs {
                ca = if l.has(OFFS[a]) { oa + self.offset(a) } else { start[a] };
                cb = if l.has(OFFS[b]) { ob + self.offset(b) } else { start[b] };
            } else {
                ca = start[a] + oa;
                cb = start[b] + ob;
            }
            if l.has(OFFS[c]) {
                let plane = ["G17 (XY)", "G18 (ZX)", "G19 (YZ)"][self.plane as usize];
                self.diag(Severity::Warning, None, format!("{} is ignored for arcs in plane {}", OFFS[c], plane));
            }
        } else {
            self.diag(Severity::Error, None, "Arc needs a centre (I/J/K) or a radius (R)");
            self.feed_to(end);
            return;
        }

        let r0 = ((start[a] - ca).powi(2) + (start[b] - cb).powi(2)).sqrt();
        let r1 = ((end[a] - ca).powi(2) + (end[b] - cb).powi(2)).sqrt();
        if r0 < 1e-9 {
            self.diag(Severity::Error, None, "Arc centre coincides with the start point (zero radius)");
            self.feed_to(end);
            return;
        }
        let dev = (r0 - r1).abs();
        if dev > 0.5 {
            self.diag(
                Severity::Error,
                None,
                format!(
                    "Arc end point is not on the circle: radius is {:.4} at the start but {:.4} at the end",
                    r0 / self.units,
                    r1 / self.units
                ),
            );
        } else if dev > 0.005 + 0.001 * r0 {
            self.diag(
                Severity::Warning,
                None,
                format!("Arc radius differs by {:.4} between start and end; some controllers will reject it", dev / self.units),
            );
        }

        let a0 = (start[b] - cb).atan2(start[a] - ca);
        let a1 = (end[b] - cb).atan2(end[a] - ca);
        let mut sweep = a1 - a0;
        let same = (end[a] - start[a]).abs() < 1e-9 && (end[b] - start[b]).abs() < 1e-9;
        if same {
            sweep = if cw { -2.0 * PI } else { 2.0 * PI };
        } else if cw && sweep > 0.0 {
            sweep -= 2.0 * PI;
        } else if !cw && sweep < 0.0 {
            sweep += 2.0 * PI;
        }
        if r_word.is_none() {
            if let Some(p) = l.get('P') {
                if p >= 2.0 && self.opt.dialect != Dialect::Fanuc {
                    sweep += (p.floor() - 1.0) * 2.0 * PI * sweep.signum();
                }
            }
        }

        let dc = end[c] - start[c];
        let arc_len = ((r0 * sweep).powi(2) + dc * dc).sqrt();
        let total_time = self.move_time(arc_len, false);
        let (rot_a, rot_b) = (self.rot, self.rot_next);
        // chord tolerance 0.01 mm
        let step = 2.0 * (1.0 - (0.01 / r0).min(0.5)).acos();
        let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(2, 2000);
        let extrude = self.opt.dialect.is_printer() && l.has('E');
        let kind = if extrude { MoveKind::Extrude } else { MoveKind::Arc };
        for k in 1..=n {
            let t = k as f64 / n as f64;
            let mut p = [0.0; 3];
            if k == n {
                p = end;
            } else {
                let ang = a0 + sweep * t;
                let r = r0 + (r1 - r0) * t;
                p[a] = ca + r * ang.cos();
                p[b] = cb + r * ang.sin();
                p[c] = start[c] + dc * t;
            }
            for i in 0..3 {
                self.rot_next[i] = rot_a[i] + (rot_b[i] - rot_a[i]) * t;
            }
            self.emit(kind, p, total_time / n as f64);
        }
        self.out.stats.arc_moves += 1;
    }

    fn cycle(&mut self, l: &Line, code: i32) {
        if self.plane != 0 {
            self.diag(Severity::Info, None, "Canned cycles are only previewed in the XY plane (G17)");
            return;
        }
        let u = self.units;
        let old_z = self.pos[2];
        if let Some(r) = l.get('R') {
            self.cyc_r = Some(if self.absolute { r * u + self.offset(2) } else { old_z + r * u });
        }
        if let Some(z) = l.get('Z') {
            self.cyc_z = Some(if self.absolute {
                z * u + self.offset(2)
            } else {
                self.cyc_r.unwrap_or(old_z) + z * u
            });
        }
        if let Some(q) = l.get('Q') {
            self.cyc_q = Some(q.abs() * u);
        }
        if let Some(p) = l.get('P') {
            self.cyc_p = if self.opt.dialect == Dialect::Fanuc { p / 1000.0 } else { p };
        }
        let (Some(r), Some(z)) = (self.cyc_r, self.cyc_z) else {
            self.diag(Severity::Error, None, "Canned cycle needs both Z (depth) and R (retract plane)");
            return;
        };
        if z > r + 1e-9 {
            self.diag(Severity::Warning, None, "Canned cycle depth Z is above the R plane");
        }
        let peck = matches!(code, 730 | 830);
        let q = self.cyc_q.unwrap_or(0.0);
        if peck && q <= 0.0 {
            self.diag(Severity::Error, None, "Peck drilling cycle needs a positive peck depth Q");
            return;
        }
        self.check_feed_move();
        let repeats = l.get('L').map(|v| v.max(0.0) as usize).unwrap_or(1).min(1000);
        let (dx, dy) = (
            l.get('X').unwrap_or(0.0) * u,
            l.get('Y').unwrap_or(0.0) * u,
        );
        for rep in 0..repeats {
            let mut xy = self.pos;
            if self.absolute {
                if rep > 0 {
                    break;
                }
                if l.has('X') {
                    xy[0] = dx + self.offset(0);
                }
                if l.has('Y') {
                    xy[1] = dy + self.offset(1);
                }
            } else {
                xy[0] += dx;
                xy[1] += dy;
            }
            // clear, traverse, approach
            if self.pos[2] < r {
                self.rapid([self.pos[0], self.pos[1], r]);
            }
            self.rapid([xy[0], xy[1], self.pos[2]]);
            self.rapid([xy[0], xy[1], r]);
            // cut
            if peck {
                let mut depth = r;
                while depth > z + 1e-9 {
                    let next = (depth - q).max(z);
                    self.feed_to([xy[0], xy[1], next]);
                    if next > z + 1e-9 {
                        if code == 830 {
                            self.rapid([xy[0], xy[1], r]);
                            self.rapid([xy[0], xy[1], (next + 0.5).min(r)]);
                        } else {
                            self.rapid([xy[0], xy[1], (next + 0.5).min(r)]);
                        }
                    }
                    depth = next;
                }
            } else {
                self.feed_to([xy[0], xy[1], z]);
            }
            if matches!(code, 820 | 890 | 880 | 760) {
                self.dwell(self.cyc_p);
            }
            // retract
            if matches!(code, 850 | 890 | 840 | 740) {
                self.feed_to([xy[0], xy[1], r]);
            } else {
                self.rapid([xy[0], xy[1], r]);
            }
            if !self.retract_r && self.initial_z > r {
                self.rapid([xy[0], xy[1], self.initial_z]);
            }
        }
    }

    fn exec(&mut self, l: &Line) {
        if l.block_delete || (l.words.is_empty() && l.flags.is_empty()) {
            return;
        }
        let d = self.opt.dialect;
        let printer = d.is_printer();

        if self.ended && !self.w_after_end {
            self.w_after_end = true;
            self.diag(Severity::Warning, None, "Code after program end (M2/M30) will not run");
        }

        let g = |c: f64| l.has_code('G', c);
        let m = |c: f64| l.has_code('M', c);

        // feed mode, F, S, T
        if g(93.0) {
            self.feed_mode = FeedMode::InverseTime;
            self.feed = 0.0;
        } else if g(94.0) {
            self.feed_mode = FeedMode::PerMinute;
        } else if g(95.0) {
            self.feed_mode = FeedMode::PerRev;
        }
        // units first so F on the same line is scaled correctly
        if g(20.0) {
            self.units = 25.4;
            self.units_set = true;
        } else if g(21.0) {
            self.units = 1.0;
            self.units_set = true;
        }
        let m_code = l.get('M');
        let printer_param_line = printer && m_code.is_some();
        if let Some(w) = l.words.iter().find(|w| w.letter == 'F') {
            if !printer_param_line {
                if w.value <= 0.0 {
                    self.diag(Severity::Error, Some((w.start, w.end)), "Feed rate F must be greater than zero");
                } else {
                    self.feed = match self.feed_mode {
                        FeedMode::InverseTime => w.value,
                        _ => w.value * self.units,
                    };
                }
            }
        }
        if let Some(w) = l.words.iter().find(|w| w.letter == 'S') {
            if !printer {
                if w.value < 0.0 {
                    self.diag(Severity::Error, Some((w.start, w.end)), "Spindle speed S cannot be negative");
                } else {
                    self.spindle = w.value;
                    let r = &mut self.out.stats.spindle_range;
                    if w.value > 0.0 {
                        *r = Some(match *r {
                            None => (w.value, w.value),
                            Some((a, b)) => (a.min(w.value), b.max(w.value)),
                        });
                    }
                }
            }
        }
        if let Some(t) = l.get('T') {
            if !printer_param_line {
                let t = t.max(0.0) as u32;
                if printer {
                    self.set_tool(t);
                } else {
                    self.next_tool = Some(t);
                }
            }
        }
        if m(6.0) && !printer {
            match self.next_tool.take() {
                Some(t) => self.set_tool(t),
                None => self.diag(Severity::Warning, None, "M6 tool change with no tool selected (no T word)"),
            }
        }
        if m(3.0) {
            self.spindle_dir = 1;
            self.w_spindle = false;
        } else if m(4.0) {
            self.spindle_dir = -1;
            self.w_spindle = false;
        } else if m(5.0) {
            self.spindle_dir = 0;
        }
        if m(7.0) || m(8.0) {
            self.coolant = true;
        } else if m(9.0) {
            self.coolant = false;
        }
        if printer {
            if m(82.0) {
                self.e_abs = true;
            } else if m(83.0) {
                self.e_abs = false;
            }
        }

        // dwell
        if g(4.0) {
            let secs = if let Some(p) = l.get('P') {
                if matches!(d, Dialect::Fanuc | Dialect::Marlin) { p / 1000.0 } else { p }
            } else if let Some(s) = l.get('S').filter(|_| printer) {
                s
            } else if let Some(x) = l.get('X').or(l.get('U')) {
                x
            } else {
                self.diag(Severity::Warning, None, "G4 dwell has no time (P)");
                0.0
            };
            self.dwell(secs);
            return;
        }

        if g(17.0) {
            self.plane = 0;
        } else if g(18.0) {
            self.plane = 1;
        } else if g(19.0) {
            self.plane = 2;
        }
        for (i, code) in [54.0, 55.0, 56.0, 57.0, 58.0, 59.0, 59.1, 59.2, 59.3].iter().enumerate() {
            if g(*code) {
                self.wcs = i;
            }
        }
        // extended offsets: G54.1 Pn (Fanuc) and G154 Pn (Haas)
        if g(54.1) || g(154.0) {
            match l.get('P') {
                Some(p) if p >= 1.0 && p <= 99.0 && p.fract() == 0.0 => self.wcs = 8 + p as usize,
                _ => self.diag(Severity::Error, None, "Extended work offset needs P1-P99"),
            }
        }
        // Haas G110-G129 are the same offsets as G154 P1-P20
        for w in l.codes('G') {
            if w.value >= 110.0 && w.value <= 129.0 && w.value.fract() == 0.0 {
                self.wcs = 8 + (w.value as usize - 109);
            }
        }
        if g(90.0) {
            self.absolute = true;
            if printer {
                self.e_abs = true;
            }
        } else if g(91.0) {
            self.absolute = false;
            if printer {
                self.e_abs = false;
            }
        }
        if g(90.1) {
            self.arc_abs = true;
        } else if g(91.1) {
            self.arc_abs = false;
        }
        if g(98.0) {
            self.retract_r = false;
        } else if g(99.0) {
            self.retract_r = true;
        }

        // pallet change: M60 swaps the two pallets; Haas M50 can name one with P
        // ... and M71 / M72 bring in pallet 1 / pallet 2 by name
        let wanted = if m(71.0) {
            Some(1)
        } else if m(72.0) {
            Some(2)
        } else if m(60.0) || m(50.0) {
            let named = l.get('P').filter(|p| m(50.0) && *p >= 1.0 && *p <= 99.0 && p.fract() == 0.0);
            Some(match named {
                Some(p) => p as u8,
                None if self.pallet == 1 => 2,
                None => 1,
            })
        } else {
            None
        };
        // asking for the pallet that is already in is not an exchange
        if let Some(to) = wanted.filter(|to| !printer && (*to != self.pallet || m(60.0) || m(50.0))) {
            self.pallet = to;
            self.out.stats.pallet_changes += 1;
            // the shuttle takes time that no move accounts for
            self.time += PALLET_CHANGE_SECS;
            self.out.stats.time += PALLET_CHANGE_SECS;
            self.out.stats.dwell_time += PALLET_CHANGE_SECS;
            self.out.stats.waits.push((self.out.segments.len(), PALLET_CHANGE_SECS));
        }
        if m(2.0) || (m(30.0) && !printer) {
            self.ended = true;
        }

        let has_axis = AXES.iter().any(|a| l.has(*a));
        let has_rot = !printer && ROT.iter().any(|a| l.has(*a));
        if g(43.4) || g(43.5) || g(234.0) {
            self.out.stats.tcp = true;
        }

        // ---- non-modal codes that consume the axis words -------------------
        if g(28.0) || g(30.0) {
            if printer && g(28.0) {
                let listed: Vec<usize> = (0..3)
                    .filter(|i| l.has(AXES[*i]) || l.flags.iter().any(|f| f.0 == AXES[*i]))
                    .collect();
                let mut t = self.pos;
                for i in 0..3 {
                    if listed.is_empty() || listed.contains(&i) {
                        t[i] = self.offset(i);
                    }
                }
                self.rapid(t);
            } else if has_axis && !printer {
                let t = self.target(l, false);
                self.rapid(t);
            }
            return;
        }
        if g(92.0) {
            for i in 0..3 {
                if let Some(v) = l.get(AXES[i]) {
                    self.g92[i] = self.pos[i] - v * self.units - self.wcs_off[self.wcs][i];
                }
            }
            if let Some(e) = l.get('E') {
                self.e = e;
            }
            return;
        }
        if g(92.1) || g(92.2) {
            self.g92 = [0.0; 3];
            return;
        }
        if g(52.0) {
            for i in 0..3 {
                if let Some(v) = l.get(AXES[i]) {
                    self.g92[i] = v * self.units;
                }
            }
            return;
        }
        if g(10.0) {
            if printer {
                return;
            }
            let mode = l.get('L').unwrap_or(0.0) as i32;
            if mode == 2 || mode == 20 {
                let p = l.get('P').unwrap_or(0.0) as usize;
                let idx = if p == 0 { self.wcs } else { p - 1 };
                if idx >= 9 {
                    self.diag(Severity::Error, None, "G10 P must be 0-9 (work offset number)");
                    return;
                }
                for i in 0..3 {
                    if let Some(v) = l.get(AXES[i]) {
                        self.wcs_off[idx][i] = if mode == 2 {
                            v * self.units
                        } else {
                            self.pos[i] - v * self.units - self.g92[i]
                        };
                    }
                }
            }
            return;
        }
        if printer && (g(29.0) || g(11.0) || g(12.0) || g(27.0) || g(60.0)) {
            return;
        }
        // Marlin M-codes take X/Y/Z as parameters, not motion
        if printer_param_line {
            return;
        }

        // ---- motion ---------------------------------------------------------
        const MOTION: [f64; 22] = [
            0.0, 1.0, 2.0, 3.0, 33.0, 38.2, 38.3, 38.4, 38.5, 73.0, 74.0, 76.0, 80.0, 81.0, 82.0,
            83.0, 84.0, 85.0, 86.0, 87.0, 88.0, 89.0,
        ];
        let mut explicit = false;
        // G80 cancels first, whatever its position on the line, so that
        // `G0 G40 G49 G80 G90` leaves G0 active
        let other_motion = l.codes('G').any(|w| (w.value - 80.0).abs() > 1e-6 && MOTION.iter().any(|c| (c - w.value).abs() < 1e-6));
        for w in l.codes('G') {
            if other_motion && (w.value - 80.0).abs() < 1e-6 {
                continue;
            }
            if MOTION.iter().any(|c| (c - w.value).abs() < 1e-6) {
                let code = (w.value * 10.0).round() as i32;
                let was_cycle = self.motion >= 730 && self.motion != 800;
                self.motion = if code == 800 { -1 } else { code };
                explicit = code != 800;
                let is_cycle = code >= 730 && code != 800;
                if is_cycle && !was_cycle {
                    self.initial_z = self.pos[2];
                }
            }
        }
        let machine_coords = g(53.0);
        let has_e = printer && l.has('E');
        let has_axis_or_rot = has_axis || has_rot;
        let cycle_words = has_axis || l.has('R');
        let arc_words = matches!(self.motion, 20 | 30)
            && (l.has('I') || l.has('J') || l.has('K') || l.has('R'));
        if !(has_axis_or_rot || has_e || arc_words || (explicit && self.motion >= 730 && cycle_words)) {
            if machine_coords {
                self.diag(Severity::Warning, None, "G53 with no axis words does nothing");
            }
            return;
        }
        self.check_units();
        // rotary targets for this block
        self.rot_next = self.rot;
        if has_rot {
            for i in 0..3 {
                if let Some(v) = l.get(ROT[i]) {
                    self.rot_next[i] = if self.absolute { v } else { self.rot[i] + v };
                }
            }
        }
        match self.motion {
            -1 => {
                self.diag(Severity::Error, None, "Axis words with no motion mode active (no G0/G1/G2/G3 in effect)");
            }
            0 | 10 if printer => {
                let to = self.target(l, machine_coords);
                let mut de = 0.0;
                if let Some(e) = l.get('E') {
                    de = if self.e_abs { e - self.e } else { e };
                    self.e = if self.e_abs { e } else { self.e + e };
                    self.out.stats.filament += de * self.units;
                }
                let len = dist(self.pos, to);
                let kind = if de > 0.0 && len > 0.0 { MoveKind::Extrude } else { MoveKind::Rapid };
                if len > 0.0 {
                    if self.feed <= 0.0 && !self.w_feed {
                        self.w_feed = true;
                        self.diag(Severity::Warning, None, "Move with no feed rate set yet (F)");
                    }
                    if kind == MoveKind::Extrude {
                        self.out.stats.feed_moves += 1;
                        self.check_feed_range();
                    } else {
                        self.out.stats.rapid_moves += 1;
                    }
                    let t = self.move_time(len, true);
                    self.emit(kind, to, t);
                }
            }
            0 => {
                let to = self.target(l, machine_coords);
                self.out.stats.rapid_moves += 1;
                self.rapid(to);
            }
            10 | 330 | 382 | 383 | 384 | 385 => {
                let to = self.target(l, machine_coords);
                self.check_feed_move();
                self.out.stats.feed_moves += 1;
                self.feed_to(to);
            }
            20 | 30 => {
                if has_e {
                    if let Some(e) = l.get('E') {
                        let de = if self.e_abs { e - self.e } else { e };
                        self.e = if self.e_abs { e } else { self.e + e };
                        self.out.stats.filament += de * self.units;
                    }
                }
                if printer {
                    self.check_feed_range();
                } else {
                    self.check_feed_move();
                }
                self.arc(l, self.motion == 20, machine_coords);
            }
            code => self.cycle(l, code),
        }
        // a block that could not move (an error above) still leaves the axes where it says
        self.rot = self.rot_next;
        if self.feed_mode == FeedMode::InverseTime {
            self.feed = 0.0;
        }
    }

    fn check_feed_range(&mut self) {
        if self.feed > 0.0 {
            let r = &mut self.out.stats.feed_range;
            *r = Some(match *r {
                None => (self.feed, self.feed),
                Some((a, b)) => (a.min(self.feed), b.max(self.feed)),
            });
        }
    }

    fn set_tool(&mut self, t: u32) {
        if t != self.tool || self.out.stats.tools.is_empty() {
            if !self.out.stats.tools.is_empty() || !self.opt.dialect.is_printer() {
                self.out.stats.tool_changes += 1;
            }
            self.tool = t;
            if !self.out.stats.tools.contains(&t) {
                self.out.stats.tools.push(t);
            }
        }
    }

    fn snapshot(&self) -> Snapshot {
        let display_feed = match self.feed_mode {
            FeedMode::InverseTime => self.feed,
            _ => self.feed / self.units,
        };
        Snapshot {
            pos: self.work_pos(),
            rot: self.rot,
            feed: display_feed,
            spindle: self.spindle,
            spindle_dir: self.spindle_dir,
            tool: self.tool,
            wcs: self.wcs as u8,
            pallet: self.pallet,
            metric: self.units == 1.0,
            absolute: self.absolute,
            plane: self.plane,
            coolant: self.coolant,
            motion: self.motion,
            time: self.time,
        }
    }
}

pub fn run(lines: &[Line], opt: &Options) -> Output {
    if opt.dialect.is_lathe() {
        return super::lathe::run(lines, opt);
    }
    let mut m = Machine {
        opt,
        out: Output::default(),
        line: 0,
        pos: [0.0; 3],
        e: 0.0,
        e_abs: true,
        g92: [0.0; 3],
        wcs_off: [[0.0; 3]; WCS_SLOTS],
        wcs: 0,
        units: 1.0,
        absolute: true,
        arc_abs: false,
        plane: 0,
        motion: if opt.dialect.is_printer() { 0 } else { -1 },
        feed: 0.0,
        feed_mode: FeedMode::PerMinute,
        spindle: 0.0,
        spindle_dir: 0,
        coolant: false,
        tool: 0,
        next_tool: None,
        retract_r: false,
        cyc_z: None,
        cyc_r: None,
        cyc_q: None,
        cyc_p: 0.0,
        initial_z: 0.0,
        rot: [0.0; 3],
        rot_next: [0.0; 3],
        time: 0.0,
        ended: false,
        w_feed: false,
        w_units: false,
        // (a wire machine has no spindle to have forgotten)
        w_spindle: lines.iter().any(|l| l.wire),
        w_after_end: false,
        pallet: 1,
        units_set: false,
    };
    // Grbl and most hobby controllers power up in G0; keep strict "none" only
    // for the generic profile so missing motion modes are caught.
    if matches!(opt.dialect, Dialect::Grbl) {
        m.motion = 0;
    }
    m.out.snapshots.reserve(lines.len());
    if !lines.iter().any(|l| l.has_code('M', 98.0)) {
        // on a wire machine G50 to G52 lean the wire for a taper: nothing moves, and their angle is no axis
        let wire = lines.iter().any(|l| l.wire);
        for (i, l) in lines.iter().enumerate() {
            m.line = i;
            if !(wire && (l.has_code('G', 50.0) || l.has_code('G', 51.0) || l.has_code('G', 52.0))) {
                m.exec(l);
            }
            let s = m.snapshot();
            m.out.snapshots.push(s);
        }
    } else {
        // ---- a program that calls sub-programs (M98 P.., back with M99): the lines are run in
        // the order the control runs them, a sub-program's as often as it is called. Each
        // line's state is kept as it was the last time it ran
        let n = lines.len();
        let mut state: Vec<Option<Snapshot>> = vec![None; n];
        // where to go back to, how many more times to run it, and where it starts
        let mut calls: Vec<(usize, u32, usize)> = Vec::new();
        let (mut at, mut steps) = (0usize, 0usize);
        while at < n && steps < 4_000_000 {
            steps += 1;
            m.line = at;
            let l = &lines[at];
            m.exec(l);
            state[at] = Some(m.snapshot());
            if m.ended && calls.is_empty() {
                // the end of the main program: what follows is sub-programs, run only when called
                break;
            }
            if l.has_code('M', 98.0) && !l.block_delete {
                let p = l.get('P').unwrap_or(0.0).max(0.0) as u64;
                // (the number of times can be an L word, or the figures before the program's last four)
                let (number, times) = if p > 9999 { (p % 10000, (p / 10000) as u32) } else { (p, l.get('L').map_or(1, |v| v.max(1.0) as u32)) };
                match lines.iter().position(|x| x.get('O').is_some_and(|o| o as u64 == number) && !x.has_code('M', 98.0)) {
                    Some(start) if calls.len() < 16 => {
                        calls.push((at + 1, times.clamp(1, 9999) - 1, start));
                        at = start;
                        continue;
                    }
                    Some(_) => m.diag(Severity::Error, None, "Sub-programs are called more than 16 deep"),
                    None => m.diag(Severity::Error, None, format!("M98 calls sub-program O{number}, which is not in this file")),
                }
            }
            if l.has_code('M', 99.0) && !l.block_delete {
                match calls.pop() {
                    Some((back, more, start)) if more > 0 => {
                        calls.push((back, more - 1, start));
                        at = start;
                        continue;
                    }
                    Some((back, _, _)) => {
                        at = back;
                        continue;
                    }
                    // M99 in the main program would run it again from the top: once is enough here
                    None => break,
                }
            }
            at += 1;
        }
        let mut last = m.snapshot();
        for s in state.into_iter().rev().collect::<Vec<_>>().into_iter().rev() {
            if let Some(s) = s {
                last = s;
            }
            m.out.snapshots.push(last.clone());
        }
    }
    m.out.stats.metric = m.units == 1.0;
    m.out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::parse::parse_program;

    fn run_src(src: &str, dialect: Dialect) -> Output {
        run(&parse_program(src), &Options { dialect, rapid_rate: 6000.0 })
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6
    }

    #[test]
    fn sub_programs_are_run_where_they_are_called() {
        // a square cut at two depths, the square written once and called twice; then a row of three with a repeat count
        let src = "O1000\nG21 G90 G17\nT1 M6\nS1000 M3\nG0 X0 Y0\nG0 Z5\nG1 Z-1 F100\nM98 P1001\nG1 Z-2\nM98 P1001\nG0 Z5\nG91\nM98 P1002 L3\nG90\nM30\nO1001\nG1 X10 F200\nG1 Y10\nG1 X0\nG1 Y0\nM99\nO1002\nG0 X20\nM99\n%";
        let o = run_src(src, Dialect::Fanuc);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // the square's four sides at Z-1, then the same four at Z-2
        let sides: Vec<&Segment> = o.segments.iter().filter(|s| s.kind == MoveKind::Feed && (s.from[2] - s.to[2]).abs() < 1e-9).collect();
        assert_eq!(sides.len(), 8);
        assert!(sides[..4].iter().all(|s| s.to[2] == -1.0) && sides[4..].iter().all(|s| s.to[2] == -2.0));
        assert_eq!((sides[0].to, sides[3].to, sides[7].to), ([10.0, 0.0, -1.0], [0.0, 0.0, -1.0], [0.0, 0.0, -2.0]));
        // each move belongs to the line it is written on, in the sub-program
        assert!(sides[0].line == 16 && sides[4].line == 16 && sides[7].line == 19);
        // three steps of 20 along: the repeat count
        assert_eq!(o.segments.last().unwrap().to[0], 60.0);
        // one state for every line of the file, sub-programs included
        assert_eq!(o.snapshots.len(), src.lines().count());
        // the figures before the last four of a long P are the count, the Fanuc way
        let o = run_src("G21 G90\nG0 X0 Y0 Z0\nG91\nM98 P30007\nG90\nM30\nO7\nG0 X5\nM99", Dialect::Fanuc);
        assert_eq!(o.segments.last().unwrap().to[0], 15.0);
        // a call to a sub-program that is not there is an error; a file with none is read as before
        let o = run_src("G21 G90\nM98 P55\nM30", Dialect::Fanuc);
        assert!(o.diagnostics.iter().any(|d| d.severity == Severity::Error && d.message.contains("O55")));
        let o = run_src("G21 G90\nG0 X1\nM30\nG0 X2", Dialect::Fanuc);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("after program end")));
    }

    #[test]
    fn linear_moves_and_time() {
        let o = run_src("G21 G90\nG0 X10\nM3 S1000\nG1 X20 F600", Dialect::Generic);
        assert_eq!(o.segments.len(), 2);
        assert!(close(o.stats.rapid_len, 10.0));
        assert!(close(o.stats.feed_len, 10.0));
        // 10mm @6000 = 0.1s, 10mm @600 = 1s
        assert!(close(o.stats.time, 1.1));
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
    }

    #[test]
    fn inches_and_incremental() {
        let o = run_src("G20 G91\nG0 X1\nG0 X1 Y1", Dialect::Grbl);
        let p = o.segments.last().unwrap().to;
        assert!(close(p[0], 50.8) && close(p[1], 25.4));
        assert!(close(o.snapshots[2].pos[0], 2.0));
    }

    #[test]
    fn ijk_arc_quarter_and_full_circle() {
        let o = run_src("G21 G90 M3 S1\nG0 X10 Y0\nG3 X0 Y10 I-10 J0 F100", Dialect::Generic);
        let arc_len: f64 = o.segments.iter().filter(|s| s.kind == MoveKind::Arc).map(|s| s.length()).sum();
        assert!((arc_len - 5.0 * PI).abs() < 0.01, "{arc_len}");
        let o = run_src("G21 G90 M3 S1\nG0 X10 Y0\nG2 I-10 F100", Dialect::Generic);
        let arc_len: f64 = o.segments.iter().filter(|s| s.kind == MoveKind::Arc).map(|s| s.length()).sum();
        assert!((arc_len - 20.0 * PI).abs() < 0.05, "{arc_len}");
    }

    #[test]
    fn r_arc_direction() {
        // CW from (0,0) to (10,10) with R10: the centre must be (10,0)
        let o = run_src("G21 G90 M3 S1 F100\nG1 X0 Y0\nG2 X10 Y10 R10", Dialect::Generic);
        let arcs: Vec<_> = o.segments.iter().filter(|s| s.kind == MoveKind::Arc).collect();
        let mid = arcs[arcs.len() / 2 - 1].to;
        let dc = ((mid[0] - 10.0).powi(2) + (mid[1] - 0.0).powi(2)).sqrt();
        assert!((dc - 10.0).abs() < 0.01, "mid {mid:?}");
        // short arc: length = quarter circle
        let len: f64 = arcs.iter().map(|s| s.length()).sum();
        assert!((len - 5.0 * PI).abs() < 0.01);
        // negative R takes the long way round
        let o = run_src("G21 G90 M3 S1 F100\nG1 X0 Y0\nG2 X10 Y10 R-10", Dialect::Generic);
        let len: f64 = o.segments.iter().filter(|s| s.kind == MoveKind::Arc).map(|s| s.length()).sum();
        assert!((len - 15.0 * PI).abs() < 0.02);
    }

    #[test]
    fn arc_errors() {
        let o = run_src("G21 M3 S1 F100\nG0 X0 Y0\nG2 X10 Y0", Dialect::Generic);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("centre")));
        let o = run_src("G21 M3 S1 F100\nG0 X0 Y0\nG2 X10 Y0 R2", Dialect::Generic);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("too small")));
        let o = run_src("G21 M3 S1 F100\nG0 X0 Y0\nG2 X10 Y0 I3 J0", Dialect::Generic);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("not on the circle")));
    }

    #[test]
    fn missing_feed_and_motion_mode() {
        let o = run_src("G21\nG1 X10", Dialect::Generic);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("no feed rate")));
        let o = run_src("G21\nX10", Dialect::Generic);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("no motion mode")));
    }

    #[test]
    fn g80_on_the_safety_line_keeps_g0() {
        let o = run_src("G21\nG0 G17 G40 G49 G80 G90\nX10 Y5", Dialect::Fanuc);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        assert_eq!(o.segments.len(), 1);
    }

    #[test]
    fn drill_cycle() {
        let o = run_src("G21 G90 M3 S1000\nG0 Z10\nG81 X5 Y5 Z-3 R1 F100\nX15\nG80", Dialect::Generic);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let feeds: Vec<_> = o.segments.iter().filter(|s| s.kind == MoveKind::Feed).collect();
        assert_eq!(feeds.len(), 2);
        assert!(close(feeds[1].to[0], 15.0) && close(feeds[1].to[2], -3.0));
        // G98 default: back to initial Z
        assert!(close(o.segments.last().unwrap().to[2], 10.0));
    }

    #[test]
    fn moves_remember_their_work_offset() {
        let o = run_src("G21 G90\nG54 G0 X10\nG55\nG0 X20\nG54.1 P3 G0 X30\nG154 P3 G0 X40\nG54 G0 X0", Dialect::Fanuc);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let w: Vec<u8> = o.segments.iter().map(|s| s.wcs).collect();
        assert_eq!(w, vec![0, 1, 11, 11, 0]);
        assert_eq!(o.stats.wcs_used, vec![0, 1, 11]);
        assert_eq!(wcs_name(0), "G54");
        assert_eq!(wcs_name(8), "G59.3");
        assert_eq!(wcs_name(11), "G54.1 P3");
        let o = run_src("G21 G90\nG54.1 G0 X1", Dialect::Fanuc);
        assert!(o.diagnostics.iter().any(|d| d.message.contains("P1-P99")));
    }

    #[test]
    fn rotary_axes_are_tracked() {
        let o = run_src("G21 G90 M3 S1000\nG0 X10 Y0 Z20 A0\nG1 A90 F360\nG1 X20 A180 F600\nG91 G0 C45", Dialect::Fanuc);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        // the pure rotation is kept, and timed in degrees per minute: 90 deg at 360 deg/min
        let turn = &o.segments[1];
        assert_eq!(turn.length(), 0.0);
        assert_eq!((turn.rot_from[0], turn.rot_to[0]), (0.0, 90.0));
        assert!(close(turn.time, 15.0));
        assert_eq!(o.segments[2].rot_to[0], 180.0);
        assert_eq!(o.segments[3].rot_to[2], 45.0);
        assert_eq!(o.stats.rotary_used, [true, false, true]);
        assert_eq!(o.stats.rotary_range[0], (0.0, 180.0));
        assert_eq!(o.snapshots[2].rot[0], 90.0);
        assert!(!o.stats.tcp);
        assert!(run_src("G21 G90\nG43.4 H1\nG0 X1", Dialect::Fanuc).stats.tcp);
    }

    #[test]
    fn rotation_convention() {
        let z = [0.0, 0.0, 1.0];
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|i| (a[i] - b[i]).abs() < 1e-9);
        // A tips the tool about X, C then swings it about Z
        assert!(near(rot_apply([90.0, 0.0, 0.0], z), [0.0, -1.0, 0.0]));
        assert!(near(rot_apply([0.0, 90.0, 0.0], z), [1.0, 0.0, 0.0]));
        assert!(near(rot_apply([90.0, 0.0, 90.0], z), [1.0, 0.0, 0.0]));
        assert!(near(rot_apply([0.0, 0.0, 90.0], [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]));
    }

    #[test]
    fn pallet_changes() {
        let o = run_src("G21 G90\nG0 X10\nM60\nG0 X20\nM60\nG0 X30\nM50 P3\nG0 X40\nM30", Dialect::Fanuc);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        let p: Vec<u8> = o.segments.iter().map(|s| s.pallet).collect();
        assert_eq!(p, vec![1, 2, 1, 3]);
        assert_eq!(o.stats.pallets_used, vec![1, 2, 3]);
        assert_eq!(o.stats.pallet_changes, 3);
        assert_eq!(o.snapshots[3].pallet, 2);
        // each exchange is allowed for in the run time
        assert!(o.stats.time > 3.0 * PALLET_CHANGE_SECS && o.stats.dwell_time >= 3.0 * PALLET_CHANGE_SECS);
        // M71 and M72 name the pallet; asking for the one already in changes nothing
        let o = run_src("G21 G90\nM71\nG0 X10\nM72\nG0 X20\nM72\nG0 X30\nM71\nG0 X40\nM30", Dialect::Fanuc);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        assert_eq!(o.segments.iter().map(|s| s.pallet).collect::<Vec<_>>(), vec![1, 2, 2, 1]);
        assert_eq!(o.stats.pallet_changes, 2);
        // a program with no pallet codes is all on pallet 1
        let o = run_src("G21 G90\nG0 X10\nM30", Dialect::Fanuc);
        assert_eq!((o.stats.pallets_used.clone(), o.stats.pallet_changes), (vec![1], 0));
    }

    #[test]
    fn g92_and_wcs() {
        let o = run_src("G21 G90\nG0 X10\nG92 X0\nG0 X5", Dialect::Grbl);
        assert!(close(o.segments.last().unwrap().to[0], 15.0));
        assert!(close(o.snapshots[3].pos[0], 5.0));
        let o = run_src("G21 G90\nG10 L2 P2 X100\nG55\nG0 X1", Dialect::Grbl);
        assert!(close(o.segments.last().unwrap().to[0], 101.0));
    }

    #[test]
    fn marlin_extrusion() {
        let o = run_src("G28\nG1 Z0.2 F3000\nG1 X10 E1 F1200\nG1 X20\nM104 S200 T0", Dialect::Marlin);
        assert!(o.diagnostics.is_empty(), "{:?}", o.diagnostics);
        assert_eq!(o.segments.iter().filter(|s| s.kind == MoveKind::Extrude).count(), 1);
        assert!(close(o.stats.filament, 1.0));
    }
}
