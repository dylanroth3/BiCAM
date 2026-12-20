//! A dovetail cut along the underside of the stock, for a dovetail vise or fixture to hold it by.
//!
//! The stock rests on the tops of the jaws and on their angled faces, and on nothing else: there is clearance
//! in the jaws' corners and under the dovetail. What makes a dovetail hold well or badly is set out in the
//! makers' guides (the checks here follow 5th Axis's dovetail troubleshooting guide), and is checked here
//! before anything is cut: how deep it is against the step of the jaw, how wide against the stock and against
//! the finished part above it, where it is under the part, and what the cutter leaves in its corner.
//!
//! The dovetail is cut before the part: the stock upside down in an ordinary vise, the shoulders roughed with
//! an end mill, and the angled faces cut with a dovetail cutter that comes in from off the end of the stock.
//! That is a setup of the part's own job, which [`add_prep_on`] adds: its lines are no part of the drawing,
//! and are the setup's own (`Job::lines`). For a piece of stock with no job, [`Dovetail::job`] makes a job
//! that cuts it.
//!
//! Some dovetail vises and fixtures have a pin standing between the jaws, for the stock to sit over: a stop
//! that puts every piece in the same place along the jaws and keeps it from sliding. The stock then has a
//! slot across its dovetail for the pin, which the prep job cuts with the end mill when it is asked for.
//!
//! The dovetail comes off at the end, when everything that can be reached from above is cut: the part is
//! turned over, held in an ordinary vise by its finished sides, and what was under it is faced off down to
//! its bottom face. [`add_removal`] adds that setup to the part's job, and [`removal_checks`] looks first at
//! what the vise has to hold it by.

use super::{Chain, Geometry, Jaw, Job, Op, OpKind, OriginXY, Side, StockDef, StockShape, Up, ZeroZ, mesh::Mesh, num, output};
use crate::stock::LibraryTool;
use serde::{Deserialize, Serialize};

/// The stock, the dovetail on it, and the jaws it is for. All in millimetres, the angle in degrees.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Dovetail {
    /// The stock as sawn: along the dovetail, across it, and how tall.
    pub length: f64,
    pub width: f64,
    pub height: f64,
    /// The dovetail across its bottom face, where it is widest.
    pub wide: f64,
    /// How deep it is cut: from the bottom face up to the shoulders that rest on the jaws.
    pub depth: f64,
    /// The angle of its faces, from the bottom face: 45 for a 45 degree jaw.
    pub angle: f64,
    /// How far its middle is from the middle of the stock, across (as the stock sits on the dovetail vise).
    pub offset: f64,
    /// The jaw: from its top down to its bottom step, and how much clearance it has in its corner.
    pub jaw_step: f64,
    pub jaw_relief: f64,
    /// The radius the dovetail cutter leaves in the corner (the radius of its own corner, as it is now).
    pub cutter_corner: f64,
    /// What the roughing leaves on the dovetail's sides for the cutter.
    pub leave: f64,
    /// The jaw's figures have been put in by hand: until then they are only something to start from.
    pub jaw_known: bool,
    /// A slot across the dovetail for the vise's stop pin: whether there is one, how wide it is (a little
    /// more than the pin), how deep from the dovetail's bottom face, and where along the stock its middle
    /// is, from the middle of the stock.
    pub pin: bool,
    pub pin_wide: f64,
    pub pin_depth: f64,
    pub pin_at: f64,
}

impl Default for Dovetail {
    fn default() -> Self {
        // (figures to start from, and no one maker's: the jaw's own are on its drawing)
        Self { length: 100.0, width: 50.0, height: 30.0, wide: 37.5, depth: 3.0, angle: 45.0, offset: 0.0, jaw_step: 4.0, jaw_relief: 0.5, cutter_corner: 0.0, leave: 0.2, jaw_known: false, pin: false, pin_wide: 6.0, pin_depth: 3.0, pin_at: 0.0 }
    }
}

/// The finished part over the dovetail, as far as the checks need it: where it is across the stock (from the
/// stock's middle, near its underside), where its centre of mass is, and how much stock is under it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Part {
    pub lo: f64,
    pub hi: f64,
    pub mass: f64,
    pub under: f64,
}

/// What a job's stock and part come to, for a dovetail along X (or along Y).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sizes {
    pub length: f64,
    pub width: f64,
    pub height: f64,
    pub along_y: bool,
    pub part: Part,
}

/// How a check came out.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    Good,
    /// Worth a look: a general figure passed, or something that may chatter.
    Care,
    /// It will not seat, or it cuts what it must not: the prep job is not made.
    Wrong,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Check {
    pub level: Level,
    /// A word or two for what was looked at, and what was found.
    pub what: &'static str,
    pub says: String,
}

fn mm(v: f64) -> String {
    let s = num((v * 100.0).round() / 100.0);
    s.trim_end_matches('.').to_string()
}

/// The angle of the faces a dovetail cutter cuts, from the floor: its sides lean from its axis by its taper
/// (30 degrees, for a 60 degree cutter, when the library gives none).
pub fn face_angle(cutter: &LibraryTool) -> f64 {
    90.0 - if cutter.shape.taper > 0.0 { cutter.shape.taper } else { 30.0 }
}

impl Dovetail {
    /// How far each face reaches in under the dovetail's bottom edge.
    pub fn under(&self) -> f64 {
        self.depth.max(0.0) / self.angle.clamp(10.0, 89.0).to_radians().tan()
    }

    /// How wide the dovetail is at its neck, where it meets the shoulders.
    pub fn neck(&self) -> f64 {
        self.wide - 2.0 * self.under()
    }

    /// The slot for the stop pin, where one is asked for: from where to where along the stock (from its
    /// middle), and how deep. No deeper than the dovetail, and no further than the stock's ends.
    pub fn slot(&self) -> Option<(f64, f64, f64)> {
        if !self.pin || self.pin_wide <= 0.0 || self.pin_depth <= 0.0 {
            return None;
        }
        let (a, b) = ((self.pin_at - self.pin_wide / 2.0).max(-self.length / 2.0), (self.pin_at + self.pin_wide / 2.0).min(self.length / 2.0));
        (b > a + 1e-6).then_some((a, b, self.pin_depth.min(self.depth)))
    }

    /// The shoulders that rest on the jaws: how wide the one on the low side is, and the one on the high side.
    pub fn shoulders(&self) -> (f64, f64) {
        (self.width / 2.0 + self.offset - self.wide / 2.0, self.width / 2.0 - self.offset - self.wide / 2.0)
    }

    /// The width to start from: three quarters of the stock, or the finished part if that is narrower, to
    /// the half millimetre below.
    pub fn usual_wide(&self, part: Option<&Part>) -> f64 {
        let most = self.width * 0.75;
        let w = part.map_or(most, |p| most.min(p.hi - p.lo));
        ((w * 2.0).floor() / 2.0).max(1.0)
    }

    /// Everything the guide asks of a dovetail, looked at in turn. `mill` and `cutter` are the tools the prep
    /// job would cut it with, where the library has them; the pin's slot is cut with the end mill too.
    pub fn checks(&self, part: Option<&Part>, mill: Option<&LibraryTool>, cutter: Option<&LibraryTool>) -> Vec<Check> {
        self.checks_with(part, mill, mill, cutter)
    }

    /// The same, with an end mill of its own for the pin's slot (`slot_mill`): a slot narrower than the end
    /// mill that roughs the shoulders need not make that one small.
    pub fn checks_with(&self, part: Option<&Part>, mill: Option<&LibraryTool>, slot_mill: Option<&LibraryTool>, cutter: Option<&LibraryTool>) -> Vec<Check> {
        let mut out = Vec::new();
        let mut say = |level: Level, what: &'static str, says: String| out.push(Check { level, what, says });
        let pct = if self.width > 1e-9 { self.wide / self.width * 100.0 } else { 0.0 };
        let (low, high) = self.shoulders();

        // ---- it rests on the jaw tops and the angled faces, with clearance under it ----
        let clear = self.jaw_step - self.depth;
        if self.depth <= 0.0 {
            say(Level::Wrong, "Depth", "The dovetail has no depth.".into());
        } else if clear <= 1e-9 {
            say(Level::Wrong, "Depth", format!("Too deep: the dovetail is {} mm deep and the jaw's step {} mm, so the stock would sit on the bottom step and be wedged against it. This can break the jaw. Keep it shallower than the step.", mm(self.depth), mm(self.jaw_step)));
        } else if clear < 0.25 {
            say(Level::Care, "Depth", format!("Only {} mm of clearance under the dovetail: a chip there, or a deeper cut, and the stock sits on the jaw's bottom step.", mm(clear)));
        } else {
            say(Level::Good, "Depth", format!("{} mm of clearance under the dovetail: the stock rests on the jaw tops and the angled faces.", mm(clear)));
        }

        // ---- the faces, and what is left between them ----
        if self.neck() < 1.0 {
            say(Level::Wrong, "Neck", format!("The faces all but meet: {} mm is left at the neck. Make the dovetail wider or shallower.", mm(self.neck().max(0.0))));
        }

        // ---- the slot for the stop pin ----
        if self.pin {
            if self.pin_wide <= 0.0 || self.pin_depth <= 0.0 {
                say(Level::Wrong, "Pin slot", "The slot for the stop pin has no size: give its width and depth.".to_string());
            } else if self.pin_depth > self.depth + 1e-9 {
                say(Level::Wrong, "Pin slot", format!("The slot for the stop pin is {} mm deep and the dovetail {} mm: a slot is cut across the dovetail only, no deeper than it is.", mm(self.pin_depth), mm(self.depth)));
            } else if self.pin_at.abs() + self.pin_wide / 2.0 > self.length / 2.0 - 1.0 {
                say(Level::Wrong, "Pin slot", format!("The slot for the stop pin, {} mm from the middle of stock {} mm long, runs off its end.", mm(self.pin_at), mm(self.length)));
            } else if let Some(m) = slot_mill.filter(|m| m.shape.diameter > self.pin_wide + 1e-9) {
                say(Level::Wrong, "Pin slot", format!("The slot for the stop pin is {} mm wide and {} is wider: choose an end mill no wider than the slot.", mm(self.pin_wide), m.name));
            } else if slot_mill.is_none() {
                say(Level::Care, "Pin slot", format!("No end mill in the tool library is as narrow as the slot for the stop pin, {} mm: add one.", mm(self.pin_wide)));
            } else {
                say(Level::Good, "Pin slot", format!("A slot {} mm wide and {} mm deep across the dovetail, {}, for the stop pin.", mm(self.pin_wide), mm(self.pin_depth), if self.pin_at.abs() < 1e-9 { "at the middle of the stock".to_string() } else { format!("{} mm from the middle of the stock", mm(self.pin_at)) }));
            }
        }

        // ---- how wide, against the stock ----
        if low <= 0.05 || high <= 0.05 {
            say(Level::Wrong, "Width", "No shoulder is left on one side for the jaw's top to bear on: the dovetail is as wide as the stock there.".to_string());
        } else if pct > 75.0 + 1e-6 {
            say(Level::Care, "Width", format!("{:.0}% of the stock's width. The general figure is no more than 75% ({} mm here): a ratio to go by, not a rule.", pct, mm(self.width * 0.75)));
        } else if pct < 40.0 && part.is_none_or(|p| p.hi - p.lo > self.wide * 1.25) {
            // (the guide gives no figure for too narrow: this one is this program's own)
            say(Level::Care, "Width", format!("Only {:.0}% of the stock's width: the stock is held at its middle alone and may chatter. Widen it if the part allows.", pct));
        } else {
            say(Level::Good, "Width", format!("{:.0}% of the stock's width (no more than 75% is the general figure).", pct));
        }

        // ---- against the finished part above it ----
        if let Some(p) = part {
            let tab = p.under - self.depth;
            let (d_lo, d_hi) = (self.offset - self.wide / 2.0, self.offset + self.wide / 2.0);
            let beyond = (p.lo - d_lo).max(d_hi - p.hi);
            if tab <= 1e-9 {
                say(Level::Wrong, "Tab", format!("The dovetail is cut into the part: there is {} mm of stock under the part and the dovetail is {} mm deep. Leave more stock under the part.", mm(p.under.max(0.0)), mm(self.depth)));
            } else if beyond > 0.01 {
                say(Level::Care, "Support", format!("The dovetail reaches {} mm beyond the finished part. Once the stock round the part is cut away nothing stands over that much of the jaw, and the part is held by a tab {} mm thick, which may bend. Make the dovetail {} mm wide or less, put it under the part, or leave a thicker tab.", mm(beyond), mm(tab), mm(((p.hi - p.lo) * 2.0).floor() / 2.0)));
            } else if tab < 1.0 {
                say(Level::Care, "Tab", format!("Only {} mm of stock between the dovetail and the part: a thin tab lets the part move. Leave more under the part.", mm(tab)));
            } else {
                say(Level::Good, "Support", format!("The dovetail is under the finished part all the way across, with {} mm of stock between them.", mm(tab)));
            }
            // (a narrow part: the dovetail as near under its centre of mass as can be)
            let off = self.offset - p.mass;
            if off.abs() > (0.05 * (p.hi - p.lo)).max(1.0) {
                say(Level::Care, "Balance", format!("The middle of the dovetail is {} mm from the part's centre of mass. Under it is best, the more so for a narrow part: Off centre {} mm.", mm(off.abs()), mm(p.mass)));
            } else {
                say(Level::Good, "Balance", "The dovetail is under the part's centre of mass.".to_string());
            }
        }

        // ---- the cutter ----
        match cutter {
            None => say(Level::Care, "Cutter", "No dovetail cutter is chosen: add one to the tool library (Machine, Tool library), with the angle of the jaws.".to_string()),
            Some(c) => {
                let cuts = face_angle(c);
                if (cuts - self.angle).abs() > 0.05 {
                    say(Level::Wrong, "Cutter", format!("{} cuts faces at {} degrees and the jaws are {} degrees: the stock would bear on a line, not a face.", c.name, mm(cuts), mm(self.angle)));
                } else if c.body.flute_len + 1e-9 < self.depth {
                    say(Level::Wrong, "Cutter", format!("{} cuts {} mm high and the dovetail is {} mm deep.", c.name, mm(c.body.flute_len), mm(self.depth)));
                } else if self.cutter_corner > self.jaw_relief + 1e-9 {
                    say(Level::Wrong, "Corner", format!("The cutter leaves a {} mm radius in the corner and the jaw has {} mm of clearance there: the jaw's corner would bear on the radius and the stock would not seat, which shakes in the cut. A worn or chipped cutter does the same.", mm(self.cutter_corner), mm(self.jaw_relief)));
                } else {
                    say(Level::Good, "Cutter", format!("{}: {} degrees, and the {} mm it leaves in the corner is inside the jaw's {} mm of clearance. Worn or chipped corners leave more: look at them before cutting.", c.name, mm(cuts), mm(self.cutter_corner), mm(self.jaw_relief)));
                }
            }
        }
        if mill.is_none() {
            say(Level::Care, "End mill", "No end mill is chosen to rough the shoulders with: add one to the tool library.".to_string());
        }

        // ---- the vise it is prepared in ----
        let grip = Jaw::Plain.usual(self.height.max(1.0)).0;
        let stands = self.height - grip;
        if self.depth > 0.0 && stands < self.depth + 2.0 {
            say(Level::Care, "Prep vise", format!("The stock is {} mm tall: held by {} mm in an ordinary vise it stands {} mm above the jaws, too little to cut a dovetail {} mm deep clear of them.", mm(self.height), mm(grip), mm(stands), mm(self.depth)));
        }
        out
    }

    /// The worst any check came to.
    pub fn worst(checks: &[Check]) -> Level {
        checks.iter().map(|c| c.level).max().unwrap_or(Level::Good)
    }

    /// The stock with its dovetail cut, as a model: dovetail upwards, as it is cut. Its middle is at X0 Y0
    /// and the dovetail's bottom face at Z0. (Rolled over about its length from how it sits on the dovetail
    /// vise: a dovetail off centre towards the back there is off centre towards the front here.)
    pub fn model(&self) -> Mesh {
        let (l, w, h, d) = (self.length / 2.0, self.width / 2.0, self.height, self.depth);
        let c = -self.offset;
        let (wide, neck) = (self.wide / 2.0, self.neck() / 2.0);
        // how wide the dovetail is, to each side of its middle, this far down from its face
        let half = |s: f64| neck + (wide - neck) * ((d - s) / d.max(1e-9)).clamp(0.0, 1.0);
        // the section with the dovetail cut down by `s` from its face (not at all, but in the pin's slot),
        // counter-clockwise seen from the +X end
        let section = |s: f64| -> Vec<[f64; 2]> {
            if s >= d - 1e-9 {
                vec![[-w, -h], [w, -h], [w, -d], [-w, -d]]
            } else {
                vec![[-w, -h], [w, -h], [w, -d], [c + neck, -d], [c + half(s), -s], [c - half(s), -s], [c - neck, -d], [-w, -d]]
            }
        };
        let mut tris = Vec::new();
        // a length of the stock of one section, with or without an end on it
        let mut length = |x0: f64, x1: f64, s: f64, end0: bool, end1: bool| {
            let p = section(s);
            let at = |x: f64, k: usize| [x as f32, p[k][0] as f32, p[k][1] as f32];
            let ends: &[[usize; 3]] = if p.len() == 8 { &[[0, 1, 2], [0, 2, 3], [0, 3, 6], [0, 6, 7], [6, 3, 4], [6, 4, 5]] } else { &[[0, 1, 2], [0, 2, 3]] };
            for t in ends {
                if end1 {
                    tris.push([at(x1, t[0]), at(x1, t[1]), at(x1, t[2])]);
                }
                if end0 {
                    tris.push([at(x0, t[0]), at(x0, t[2]), at(x0, t[1])]);
                }
            }
            for k in 0..p.len() {
                let n = (k + 1) % p.len();
                tris.push([at(x0, k), at(x1, n), at(x1, k)]);
                tris.push([at(x0, k), at(x0, n), at(x1, n)]);
            }
        };
        match self.slot() {
            None => length(-l, l, 0.0, true, true),
            Some((a, b, s)) => {
                if a > -l + 1e-9 {
                    length(-l, a, 0.0, true, false);
                }
                length(a, b, s, a <= -l + 1e-9, b >= l - 1e-9);
                if b < l - 1e-9 {
                    length(b, l, 0.0, false, true);
                }
                // the walls of the slot: what of the dovetail stands above its floor, facing into it
                let q = [[c - half(s), -s], [c + half(s), -s], [c + wide, 0.0], [c - wide, 0.0]];
                let at = |x: f64, k: usize| [x as f32, q[k][0] as f32, q[k][1] as f32];
                for t in [[0, 1, 2], [0, 2, 3]] {
                    if a > -l + 1e-9 {
                        tris.push([at(a, t[0]), at(a, t[1]), at(a, t[2])]);
                    }
                    if b < l - 1e-9 {
                        tris.push([at(b, t[0]), at(b, t[2]), at(b, t[1])]);
                    }
                }
            }
        }
        Mesh { tris, face: Vec::new() }
    }

    /// The job that cuts the dovetail: the stock upside down in an ordinary vise, zero at the middle of its
    /// top face, the shoulders roughed with `mill` and the faces cut with `cutter`. Set up for the same
    /// machine and control as `like`, where there is a job to go by. Refused, with the reason, when a check
    /// says the dovetail is wrong.
    pub fn job(&self, mill: &LibraryTool, cutter: &LibraryTool, like: Option<&Job>) -> Result<Job, String> {
        self.job_with(mill, None, cutter, like)
    }

    /// The same, the pin's slot cut with an end mill of its own (`slot_mill`) where one is given: the tools
    /// are then the end mill, the slot's end mill and the dovetail cutter, in that order.
    pub fn job_with(&self, mill: &LibraryTool, slot_mill: Option<&LibraryTool>, cutter: &LibraryTool, like: Option<&Job>) -> Result<Job, String> {
        // (rolled over about its length from how it sits on the dovetail vise: off centre the other way)
        let (chains, mut ops) = self.passes(mill, slot_mill, cutter, -self.offset)?;
        let mut job = Job { name: "DOVETAIL PREP".into(), setup_name: "Dovetail prep".into(), geometry: Geometry { chains, model: Some(self.model()), ..Default::default() }, top: 0.0, stock: StockDef { shape: StockShape::Block, side: 0.0, top: 0.0, bottom: 0.0, thickness: self.height }, ..Default::default() };
        if let Some(like) = like.filter(|j| j.turn.is_none() && j.wire.is_none() && j.torch.is_none()) {
            job.machine = like.machine;
            job.post = like.post.clone();
            job.post_edit = like.post_edit.clone();
            job.material = like.material;
            job.max_rpm = like.max_rpm;
            job.coolant = like.coolant;
            job.clearance = like.clearance;
            job.retract = like.retract;
            job.arcs = like.arcs;
            job.setter = like.setter.clone();
            job.hold_clear = like.hold_clear;
            job.collide = like.collide;
        }
        feeds(&mut ops, &job);
        job.ops = ops;
        job.place();
        job.add_vise(false, Jaw::Plain);
        Ok(job)
    }

    /// The lines the dovetail is cut to and the toolpaths that cut them: each line as [along the dovetail,
    /// across it] from the middle of the stock's face, the dovetail's own middle `c` across from there. The
    /// toolpaths name their lines by number and their tools 1, 2 and 3, and have no feeds yet. Seen from
    /// above with the dovetail up, a line along the dovetail has it on the tool's right (climb milling).
    fn passes(&self, mill: &LibraryTool, slot_mill: Option<&LibraryTool>, cutter: &LibraryTool, c: f64) -> Result<(Vec<Chain>, Vec<Op>), String> {
        let slot_mill = slot_mill.unwrap_or(mill);
        let checks = self.checks_with(None, Some(mill), Some(slot_mill), Some(cutter));
        if let Some(c) = checks.iter().find(|c| c.level == Level::Wrong) {
            return Err(c.says.clone());
        }
        if !(self.length > 1.0 && self.width > 1.0 && self.height > self.depth + 1.0) {
            return Err("The stock has no size: give its length, width and height.".into());
        }
        if !(mill.shape.diameter > 0.1 && cutter.shape.diameter > 0.1 && slot_mill.shape.diameter > 0.1) {
            return Err("A tool has no diameter.".into());
        }
        let mut chains: Vec<Chain> = Vec::new();
        // a pass along the stock, from off one end to off the other, the dovetail on the tool's right (climb
        // milling): towards +X on the +Y side of the dovetail, towards -X on the other
        let mut pass = |y: f64, side: f64, r: f64| {
            let reach = self.length / 2.0 + r + 2.0;
            chains.push(Chain { pts: vec![[-side * reach, y], [side * reach, y]], closed: false });
            chains.len() - 1
        };

        // ---- the shoulders: in from the side of the stock, a stepover at a time, to what is left for the cutter ----
        let mut rough = Op { name: "Rough the shoulders".into(), side: Side::On, depth: self.depth, tool: 1, ..Op::new(OpKind::Contour) };
        rough.take_tool(mill);
        let r = mill.shape.diameter / 2.0;
        let over = (mill.shape.diameter * rough.step_over.clamp(0.1, 0.9)).max(0.1);
        for side in [1.0, -1.0] {
            let (edge, wall) = (side * self.width / 2.0, c + side * (self.wide / 2.0 + self.leave.max(0.0)));
            let across = (edge - wall) * side;
            let n = ((across / over) - 1e-9).ceil().max(1.0) as usize;
            for k in 1..=n {
                rough.chains.push(pass(edge - side * across * k as f64 / n as f64 + side * r, side, r));
            }
        }
        rough.step_down = self.depth.min((mill.shape.diameter * 0.5).max(0.5));

        // ---- the faces: the cutter's foot at the shoulders' height, in under the dovetail's edge by a little at a time ----
        let mut cut = Op { name: "Cut the dovetail".into(), side: Side::On, depth: self.depth, tool: 2, undercut: true, ..Op::new(OpKind::Contour) };
        cut.take_tool(cutter);
        let rc = cutter.shape.diameter / 2.0;
        let most = (cutter.shape.diameter * 0.1).max(0.5);
        let n = ((self.under() / most) - 1e-9).ceil().max(1.0) as usize;
        for side in [1.0, -1.0] {
            for k in 1..=n {
                let short = self.under() * (n - k) as f64 / n as f64;
                cut.chains.push(pass(c + side * (self.neck() / 2.0 + rc + short), side, rc));
            }
        }

        // ---- the slot for the stop pin: across the dovetail from off one side of the stock to off the other,
        // down the middle first and then out to each wall, the wall on the tool's right ----
        let mut ops = vec![rough];
        if let Some((_, _, deep)) = self.slot() {
            // (with the end mill that roughed the shoulders, or one of its own: the cutter is then the third tool)
            let own = slot_mill != mill;
            let mut slot = Op { name: "Cut the pin slot".into(), side: Side::On, depth: deep, tool: if own { 2 } else { 1 }, ..Op::new(OpKind::Contour) };
            slot.take_tool(slot_mill);
            cut.tool = if own { 3 } else { 2 };
            let (r, over) = (slot_mill.shape.diameter / 2.0, (slot_mill.shape.diameter * slot.step_over.clamp(0.1, 0.9)).max(0.1));
            let spare = ((self.pin_wide - slot_mill.shape.diameter) / 2.0).max(0.0);
            let n = if spare < 1e-9 { 0 } else { ((spare / over) - 1e-9).ceil().max(1.0) as usize };
            let reach = self.width / 2.0 + r + 2.0;
            for k in 0..=n {
                let out = if n == 0 { 0.0 } else { spare * k as f64 / n as f64 };
                for side in if k == 0 { &[1.0][..] } else { &[1.0, -1.0][..] } {
                    chains.push(Chain { pts: vec![[self.pin_at + side * out, -side * reach], [self.pin_at + side * out, side * reach]], closed: false });
                    slot.chains.push(chains.len() - 1);
                }
            }
            slot.step_down = deep.min((slot_mill.shape.diameter * 0.5).max(0.5));
            ops.push(slot);
        }
        ops.push(cut);
        Ok((chains, ops))
    }
}

/// Speeds and feeds for the job's material; a dovetail cutter, slender above its foot, at half the feed.
fn feeds(ops: &mut [Op], job: &Job) {
    let material = &output::MATERIALS[job.material.min(output::MATERIALS.len() - 1)];
    for op in ops.iter_mut() {
        let slow = if op.undercut { 0.5 } else { 1.0 };
        let (rpm, feed, plunge) = output::suggest(op, material, job.max_rpm);
        (op.rpm, op.feed, op.plunge) = (rpm, (feed * slow).max(1.0), plunge);
    }
}

/// The name of the setup that cuts the dovetail in a part's own job: a job has one, and is not given another.
pub const PREP: &str = "Dovetail prep";

/// The setup of a job that the part is cut in from the top, which the dovetail goes under: the one in hand
/// if it is such a one, and otherwise the first that is. Not one of the two this module adds.
pub fn part_setup(job: &Job) -> Option<usize> {
    let ours = |name: &str| name == PREP || name == REMOVAL;
    if job.placement.up == Up::Top && !ours(&job.setup_name) {
        return Some(job.active.min(job.setups.len().saturating_sub(1)));
    }
    (0..job.setups.len()).find(|k| *k != job.active && job.setups[*k].placement.up == Up::Top && !ours(&job.setups[*k].name))
}

/// The job with that setup in hand: itself where it is in hand already, a copy where another setup is (the
/// prep or the removal setup, just added: what is asked about the part is still asked of the part's setup).
fn at_part_setup(job: &Job) -> Option<std::borrow::Cow<'_, Job>> {
    let k = part_setup(job)?;
    if job.setups.is_empty() || k == job.active {
        return Some(std::borrow::Cow::Borrowed(job));
    }
    let mut other = job.clone();
    other.activate(k);
    Some(std::borrow::Cow::Owned(other))
}

/// Whether the job has its setup that cuts the dovetail.
pub fn has_prep(job: &Job) -> bool {
    job.name != "DOVETAIL PREP" && (job.setups.iter().enumerate().any(|(k, s)| k != job.active && s.name == PREP) || job.setup_name == PREP)
}

/// The job's work offsets in the order its setups are cut, with the dovetail's setup added: that one is cut
/// first, so it takes the lowest the job has (G54, most often) and every setup the job has moves one on.
/// What the prep setup would be on, and each setup of the job by its place, its name and its new offset.
/// None where a setup is on G59 already, and there is nowhere for it to move to.
pub fn in_cutting_order(job: &Job) -> Option<(u32, Vec<(usize, String, u32)>)> {
    let used = job.offsets_used();
    let (first, last) = (used.iter().copied().min()?, used.iter().copied().max()?);
    if last >= 59 {
        return None;
    }
    let name = |k: usize| if job.setups.is_empty() || k == job.active { job.setup_name.clone() } else { job.setups[k].name.clone() };
    Some((first, used.iter().enumerate().map(|(k, w)| (k, name(k), w + 1)).collect()))
}

/// The setups a job's work offsets move on for, said: "Setup 1 to G55 and Dovetail removal to G56".
pub fn moves_said(moves: &[(usize, String, u32)]) -> String {
    let each: Vec<String> = moves.iter().map(|(_, name, w)| format!("{} to G{}", name, w)).collect();
    match each.split_last() {
        Some((last, rest)) if !rest.is_empty() => format!("{} and {}", rest.join(", "), last),
        _ => each.concat(),
    }
}

/// Add the setup that cuts the dovetail to the part's job, at the head of its others, as it is cut first: the
/// stock turned over in an ordinary vise, zero at the middle of its top face, the shoulders roughed with `mill`
/// (and the pin slot, if there is one, cut with `slot_mill` when one is given) and the faces cut with `cutter`,
/// as [`Dovetail::job_with`] cuts them. It goes on the work offset given; with none given the offsets go in the
/// order the setups are cut (see [`in_cutting_order`]): this one on the job's first, the others each one on.
/// The dovetail's figures are `d`'s, on the job's own stock, along the longer side of it unless `along_y`
/// says which. The lines it is cut to are the setup's own. The setup is the one in hand when this is done.
/// Says what was made.
pub fn add_prep_on(job: &mut Job, d: &Dovetail, mill: &LibraryTool, slot_mill: Option<&LibraryTool>, cutter: &LibraryTool, along_y: Option<bool>, wcs: Option<u32>) -> Result<String, String> {
    if has_prep(job) {
        return Err("This job has its Dovetail prep setup already.".into());
    }
    let k = part_setup(job).ok_or("Open the setup the part is cut in from the top: the dovetail goes under the part as it sits there.")?;
    if !job.setups.is_empty() && k != job.active {
        job.activate(k);
    }
    let read = sizes(job, along_y)?;
    let d = Dovetail { length: read.length, width: read.width, height: read.height, ..*d };
    if let Some(c) = d.checks_with(Some(&read.part), Some(mill), Some(slot_mill.unwrap_or(mill)), Some(cutter)).iter().find(|c| c.level == Level::Wrong) {
        return Err(c.says.clone());
    }
    // ---- the lines, where they are on the part as it was drawn: worked out across and along the stock as
    // it lies top up (which is how the dovetail's figures are given), and taken back from there ----
    let (flat, mut ops) = d.passes(mill, slot_mill, cutter, d.offset)?;
    let (slo, shi) = job.stock_box.ok_or("This job has no stock yet.")?;
    let (r, t) = job.placed_from.ok_or("This job has no part yet.")?;
    let mid = [(slo[0] + shi[0]) / 2.0, (slo[1] + shi[1]) / 2.0];
    let (a, b) = if read.along_y { (0, 1) } else { (1, 0) };
    let drawn = |p: [f64; 2]| {
        let mut q = mid;
        q[b] += p[0];
        q[a] += p[1];
        let q = [q[0] - t[0], q[1] - t[1]];
        // (turned about the vertical only, top up: the way back is the same turn the other way)
        [r[0][0] * q[0] + r[1][0] * q[1], r[0][1] * q[0] + r[1][1] * q[1]]
    };
    let mut lines: Vec<Chain> = flat.iter().map(|c| Chain { pts: c.pts.iter().map(|p| drawn(*p)).collect(), closed: false }).collect();
    let (middle, pin) = (drawn([0.0, d.offset]), drawn([d.pin_at, d.offset]));
    let slot: Vec<usize> = ops.iter().filter(|o| o.name == "Cut the pin slot").flat_map(|o| o.chains.iter().copied()).collect();

    // ---- its tools: each by the number the job knows it by, or the next that is free ----
    job.store_setup();
    // ---- the work offsets, in the order the setups are cut, unless one was chosen for this setup: the
    // job's others move one on, the one in hand with them ----
    let order = if wcs.is_none() { in_cutting_order(job) } else { None };
    if let Some((_, moves)) = &order {
        for (k, _, to) in moves {
            if let Some(s) = job.setups.get_mut(*k) {
                s.wcs = *to;
            }
            if *k == job.active {
                job.wcs = *to;
            }
        }
    }
    let mut known: Vec<(String, u32)> = job.setups.iter().flat_map(|s| s.ops.iter()).map(|o| (o.tool_name.clone(), o.tool)).collect();
    for op in ops.iter_mut() {
        let number = known.iter().find(|(name, _)| *name == op.tool_name).map(|(_, n)| *n).unwrap_or(known.iter().map(|(_, n)| *n).max().unwrap_or(0) + 1);
        known.push((op.tool_name.clone(), number));
        op.tool = number;
        op.own = std::mem::take(&mut op.chains);
    }

    // ---- the setup: turned over, zero at the middle of the face that is now on top ----
    job.add_setup();
    job.setup_name = PREP.to_string();
    job.placement.origin = OriginXY::StockCentre;
    job.placement.zero = ZeroZ::StockTop;
    if let Some(w) = wcs.or(order.as_ref().map(|o| o.0)) {
        job.wcs = w.clamp(54, 59);
    }
    job.lines = lines.clone();
    job.place();
    // ---- seen from above as it now lies, each line the way that is climb milling: along the dovetail with
    // the dovetail on the tool's right, across it (the pin's slot) with the slot's wall on the right. Turning
    // the stock over has turned half of them about ----
    let (r, t) = job.placed_from.ok_or("This job has no part yet.")?;
    let placed = |p: [f64; 2]| [r[0][0] * p[0] + r[0][1] * p[1] + t[0], r[1][0] * p[0] + r[1][1] * p[1] + t[1]];
    let (middle, pin) = (placed(middle), placed(pin));
    for (k, line) in lines.iter_mut().enumerate() {
        let (Some(p0), Some(p1)) = (line.pts.first().map(|p| placed(*p)), line.pts.last().map(|p| placed(*p))) else { continue };
        let right = [p1[1] - p0[1], -(p1[0] - p0[0])];
        let to = |q: [f64; 2]| (q[0] - p0[0]) * right[0] + (q[1] - p0[1]) * right[1];
        if if slot.contains(&k) { to(pin) > 1e-9 } else { to(middle) < -1e-9 } {
            line.pts.reverse();
        }
    }
    let along_x = lines.first().and_then(|l| Some((placed(*l.pts.first()?), placed(*l.pts.last()?)))).is_none_or(|(p, q)| (q[0] - p[0]).abs() >= (q[1] - p[1]).abs());
    job.lines = lines;
    feeds(&mut ops, job);
    job.ops = ops;
    job.place();
    // (the jaws close across the dovetail: in front and behind where it runs along X)
    job.add_vise(!along_x, Jaw::Plain);
    job.place();
    job.store_setup();
    // ---- and it is the job's first: the dovetail is cut before anything else is ----
    let n = job.setups.len();
    if n > 1 {
        let prep = job.setups.remove(n - 1);
        job.setups.insert(0, prep);
        job.active = 0;
    }
    let moved = match &order {
        Some((_, moves)) if !moves.is_empty() => format!(", the first to be cut. Moved on: {}", moves_said(moves)),
        _ => String::new(),
    };
    Ok(format!("Added the setup {}: the stock turned over in an ordinary vise, zero at the middle of its top face, on G{}{}", PREP, job.wcs, moved))
}

/// What a job's stock and part come to for a dovetail under the part: along the longer side of the stock,
/// unless `along_y` says which. Refused, with the reason, for a job a dovetail cannot be worked out for.
pub fn sizes(job: &Job, along_y: Option<bool>) -> Result<Sizes, String> {
    if let Some(std::borrow::Cow::Owned(part)) = at_part_setup(job) {
        return sizes(&part, along_y);
    }
    if job.turn.is_some() || job.wire.is_some() || job.torch.is_some() {
        return Err("A dovetail is for stock held on a mill: this job is for another machine.".into());
    }
    if job.stock.shape != StockShape::Block {
        return Err("A dovetail is cut on a block: this job's stock is a round bar.".into());
    }
    if job.placement.up != Up::Top {
        return Err("Open the setup the part is cut in from the top: the dovetail goes under the part as it sits there.".into());
    }
    let (slo, shi) = job.stock_box.ok_or("This job has no stock yet.")?;
    let (plo, phi) = job.geometry.model.as_ref().and_then(|m| m.bounds()).map(|(lo, hi)| ([lo[0], lo[1]], [hi[0], hi[1]])).or_else(|| job.geometry.bounds()).ok_or("This job has no part yet.")?;
    let along_y = along_y.unwrap_or(shi[1] - slo[1] > shi[0] - slo[0] + 1e-9);
    let (a, b) = if along_y { (0, 1) } else { (1, 0) };
    let mid = (slo[a] + shi[a]) / 2.0;
    let under = job.stock.bottom.max(0.0);
    let (mut lo, mut hi, mut mass) = (plo[a] - mid, phi[a] - mid, (plo[a] + phi[a]) / 2.0 - mid);
    if let Some(m) = job.geometry.model.as_ref() {
        // where the part is near its underside, which is what stands over the jaws
        let bottom = slo[2] + under;
        let cut = m.slice(bottom + ((shi[2] - bottom) * 0.05).clamp(0.05, 1.0));
        let across: Vec<f64> = cut.iter().flatten().map(|p| p[a] - mid).collect();
        if !across.is_empty() {
            lo = across.iter().copied().fold(f64::MAX, f64::min);
            hi = across.iter().copied().fold(f64::MIN, f64::max);
        }
        // its centre of mass: each triangle's little pyramid from the origin, weighed by its volume
        let (mut vol, mut sum) = (0.0f64, 0.0f64);
        for t in &m.tris {
            let p = t.map(|q| [q[0] as f64, q[1] as f64, q[2] as f64]);
            let six = p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
            vol += six;
            sum += six * (p[0][a] + p[1][a] + p[2][a]) / 4.0;
        }
        if vol.abs() > 1e-6 && (sum / vol).is_finite() && sum / vol >= plo[a] - 1e-6 && sum / vol <= phi[a] + 1e-6 {
            mass = sum / vol - mid;
        }
    }
    Ok(Sizes { length: shi[b] - slo[b], width: shi[a] - slo[a], height: shi[2] - slo[2], along_y, part: Part { lo, hi, mass, under } })
}

/// The name of the setup that takes the dovetail off: a job has one, and is not given another.
pub const REMOVAL: &str = "Dovetail removal";

/// How much flat there is on each side of the part for a vise jaw to bear on, in square millimetres: left,
/// right, front and back, as the part sits in the setup in hand.
fn flats(job: &Job) -> Option<[f64; 4]> {
    const NEAR: f64 = 0.02;
    let mut flat = [0.0f64; 4];
    if let Some(m) = job.geometry.model.as_ref() {
        let (lo, hi) = m.bounds()?;
        let at = [(0, lo[0]), (0, hi[0]), (1, lo[1]), (1, hi[1])];
        for t in &m.tris {
            let p = t.map(|q| [q[0] as f64, q[1] as f64, q[2] as f64]);
            for (k, (axis, v)) in at.iter().enumerate() {
                if p.iter().all(|q| (q[*axis] - v).abs() < NEAR) {
                    let (u, w) = ([p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]], [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]]);
                    let n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]];
                    flat[k] += (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt() / 2.0;
                }
            }
        }
    } else {
        // a drawing: a part as thick as the stock is said to be, with its outline for sides
        let (lo, hi) = job.geometry.bounds()?;
        let at = [(0, lo[0]), (0, hi[0]), (1, lo[1]), (1, hi[1])];
        let thick = job.stock.thickness.max(0.0);
        for c in &job.geometry.chains {
            let n = c.pts.len();
            for i in 0..if c.closed { n } else { n.saturating_sub(1) } {
                let (a, b) = (c.pts[i], c.pts[(i + 1) % n]);
                for (k, (axis, v)) in at.iter().enumerate() {
                    if (a[*axis] - v).abs() < NEAR && (b[*axis] - v).abs() < NEAR {
                        flat[k] += (b[0] - a[0]).hypot(b[1] - a[1]) * thick;
                    }
                }
            }
        }
    }
    Some(flat)
}

/// How the part would be held to have its dovetail faced off, and what was found: whether the vise's jaws
/// stand to its left and right (rather than in front and behind), how much of it they hold, and the checks.
#[derive(Debug, Clone, PartialEq)]
pub struct Removal {
    pub left_right: bool,
    /// How far up the part the jaws hold it, from the face it rests on.
    pub grip: f64,
    /// What comes off: all there is under the part.
    pub under: f64,
    pub checks: Vec<Check>,
}

/// What turning the part over and facing its dovetail off needs: looked at for the setup the part is cut in,
/// top up, with `tool` the mill it would be faced with.
pub fn removal_checks(job: &Job, tool: Option<&LibraryTool>) -> Result<Removal, String> {
    if let Some(std::borrow::Cow::Owned(part)) = at_part_setup(job) {
        return removal_checks(&part, tool);
    }
    let read = sizes(job, None)?;
    if job.setups.iter().any(|s| s.name == REMOVAL) || job.setup_name == REMOVAL {
        return Err("This job has its Dovetail removal setup already.".into());
    }
    let (slo, shi) = job.stock_box.ok_or("This job has no stock yet.")?;
    let under = job.stock.bottom.max(0.0);
    // (what the vise has of the part: all of it but what is under it)
    let part_tall = (shi[2] - slo[2] - under).max(0.0);
    let mut checks = Vec::new();
    let mut say = |level: Level, what: &'static str, says: String| checks.push(Check { level, what, says });

    // ---- what comes off ----
    if under < 0.01 {
        say(Level::Wrong, "To take off", "There is nothing under the part: no stock was left there for a dovetail (Under the part).".into());
    } else {
        say(Level::Good, "To take off", format!("{} mm comes off: all that is under the part, the dovetail and its tab with it, down to the part's bottom face.", mm(under)));
    }

    // ---- two flat sides, opposite each other, for the jaws ----
    let (wide_x, wide_y) = (shi[0] - slo[0], shi[1] - slo[1]);
    let flat = flats(job).unwrap_or([0.0; 4]);
    // (a jaw has something to bear on with a tenth of the side as a flat, and no less than 25 square millimetres)
    let enough = |a: f64, side: f64| a >= 25.0 && a >= 0.1 * side * part_tall;
    let (by_x, by_y) = (enough(flat[0], wide_y) && enough(flat[1], wide_y), enough(flat[2], wide_x) && enough(flat[3], wide_x));
    // (of two ways, with the jaws along the longer sides)
    let left_right = match (by_x, by_y) {
        (true, false) => true,
        (false, true) => false,
        _ => wide_y > wide_x + 1e-9,
    };
    let across = if left_right { wide_x } else { wide_y };
    if by_x || by_y {
        say(Level::Good, "Sides", format!("The part has flat sides {} for a vise to hold it by, {} mm apart.", if left_right { "to its left and right" } else { "in front and behind" }, mm(across - 2.0 * job.stock.side.max(0.0))));
    } else {
        say(Level::Care, "Sides", "The part has no two flat sides opposite each other for a plain vise to hold it by: it wants soft jaws cut to its shape, or a fixture. A plain vise is put in all the same, to be changed.".into());
    }

    // ---- how much of it the jaws hold, below where the cutter comes to ----
    let clear = if part_tall >= 6.0 { 2.0 } else { 1.0 };
    let grip = Jaw::Plain.usual(shi[2] - slo[2]).0.min(part_tall - clear);
    if grip < 1.0 {
        say(Level::Wrong, "Held by", format!("The part is {} mm thick: too thin for a vise to hold with its jaws clear of the cutter. It wants a fixture, or a vacuum plate.", mm(part_tall)));
    } else if grip < 3.0 {
        say(Level::Care, "Held by", format!("The jaws hold the part by {} mm, their tops {} mm below the cut: little to hold by. Light cuts.", mm(grip), mm(part_tall - grip)));
    } else {
        say(Level::Good, "Held by", format!("The jaws hold the part by {} mm, their tops {} mm below the cut.", mm(grip), mm(part_tall - grip)));
    }

    // ---- a thin part, squeezed across its width ----
    if part_tall >= 1.0 && (part_tall < 5.0 || across > 12.0 * part_tall) {
        say(Level::Care, "Thin", format!("The part is {} mm thick and {} mm across the jaws: it can bow or lift as the vise closes. Close it lightly, on parallels, and take light cuts.", mm(part_tall), mm(across)));
    }

    // ---- what it is faced with ----
    match tool {
        None => say(Level::Care, "Facing tool", "No mill is chosen to face it with: add an end mill or a face mill to the tool library.".into()),
        Some(t) if t.shape.diameter < 6.0 => say(Level::Care, "Facing tool", format!("{} is a small tool to face {} by {} mm with: it will take long. A wider end mill, or a face mill, is quicker.", t.name, mm(read.length), mm(read.width))),
        Some(t) => say(Level::Good, "Facing tool", format!("Faced with {}.", t.name)),
    }
    Ok(Removal { left_right, grip, under, checks })
}

/// Add the setup that takes the dovetail off to the part's job, after its others: the part turned over in
/// an ordinary vise, on the next work offset and with the next program number, its zero on the face it rests
/// on, and what is under it faced off down to its bottom face with `tool`. The setup is the one in hand when
/// this is done. Says what was made.
pub fn add_removal(job: &mut Job, tool: &LibraryTool) -> Result<String, String> {
    add_removal_on(job, tool, None)
}

/// What is said of a work offset chosen for the removal setup that another setup of the job is on already:
/// nothing when none is. Two setups on one offset are cut from the same zero, which is wanted only where the
/// part is put back in the same place.
pub fn offset_taken(job: &Job, wcs: u32) -> Option<Check> {
    let k = job.offsets_used().iter().position(|w| *w == wcs)?;
    let name = if k == job.active || job.setups.is_empty() { job.setup_name.clone() } else { job.setups[k].name.clone() };
    Some(Check { level: Level::Care, what: "Work offset", says: format!("G{} is the work offset of {} as well: the two would be cut from the same zero. Set the zero again between them, or choose another.", wcs, if name.is_empty() { "another setup".to_string() } else { format!("the setup {}", name) }) })
}

/// The same, on the work offset given (G54 to G59) in place of the next one.
pub fn add_removal_on(job: &mut Job, tool: &LibraryTool, wcs: Option<u32>) -> Result<String, String> {
    // (from the setup the part is cut in, top up, whichever is in hand: it is that one that is turned over)
    if let Some(k) = part_setup(job).filter(|k| !job.setups.is_empty() && *k != job.active) {
        job.activate(k);
    }
    let found = removal_checks(job, Some(tool))?;
    if let Some(c) = found.checks.iter().find(|c| c.level == Level::Wrong) {
        return Err(c.says.clone());
    }
    if tool.shape.diameter <= 0.1 {
        return Err("The facing tool has no size.".into());
    }
    // ---- its tool number: the one the job knows this tool by, or the next free ----
    job.store_setup();
    let known: Vec<(String, u32)> = job.setups.iter().flat_map(|s| s.ops.iter()).map(|o| (o.tool_name.clone(), o.tool)).collect();
    let number = known.iter().find(|(name, _)| *name == tool.name).map(|(_, t)| *t).unwrap_or(known.iter().map(|(_, t)| *t).max().unwrap_or(0) + 1);

    // ---- the setup: turned over, zero on the face it now rests on, in a vise by its finished sides ----
    job.add_setup();
    if let Some(w) = wcs {
        job.wcs = w.clamp(54, 59);
    }
    job.setup_name = REMOVAL.to_string();
    job.placement.zero = ZeroZ::PartBottom;
    job.place();
    let tall = job.stock_box.map_or(found.under + found.grip, |(lo, hi)| hi[2] - lo[2]);
    let vise = job.add_vise(found.left_right, Jaw::Plain);
    for c in job.clamps.iter_mut().filter(|c| c.vise == vise) {
        // (their tops below where the cutter comes to: the part's bottom face, uppermost now)
        c.height = -(tall - found.grip);
    }

    // ---- faced off: in steps down to a little above the part, then one pass at its bottom face ----
    let last = if found.under > 0.6 { 0.3 } else { 0.0 };
    let material = &output::MATERIALS[job.material.min(output::MATERIALS.len() - 1)];
    let mut ops = Vec::new();
    if last > 0.0 {
        let mut rough = Op { name: "Face off the dovetail".into(), depth: found.under - last, tool: number, ..Op::new(OpKind::Face) };
        rough.take_tool(tool);
        rough.step_down = (tool.shape.diameter * 0.25).clamp(0.5, 2.0).min(rough.depth);
        ops.push(rough);
    }
    let mut finish = Op { name: "Finish the bottom face".into(), depth: found.under, tool: number, ..Op::new(OpKind::Face) };
    finish.take_tool(tool);
    finish.step_down = found.under;
    ops.push(finish);
    for op in ops.iter_mut() {
        let (rpm, feed, plunge) = output::suggest(op, material, job.max_rpm);
        (op.rpm, op.feed, op.plunge) = (rpm, feed.max(1.0), plunge);
    }
    job.ops = ops;
    job.place();
    job.store_setup();
    Ok(format!("Added the setup {}: the part turned over in a vise, and {} mm faced off its bottom with {}, on G{}. Its zero is the face the part rests on.", REMOVAL, mm(found.under), tool.name, job.wcs))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::stock::ToolKind;

    fn tools() -> (LibraryTool, LibraryTool) {
        let mill = LibraryTool::new("10 mm end mill", 10.0, ToolKind::Flat);
        let mut cutter = LibraryTool::new("20 mm dovetail cutter 45°", 20.0, ToolKind::Dovetail);
        cutter.shape.taper = 45.0;
        cutter.body.flute_len = 6.0;
        (mill, cutter)
    }

    fn level(checks: &[Check], what: &str) -> Level {
        checks.iter().filter(|c| c.what == what).map(|c| c.level).max().unwrap_or_else(|| panic!("no check of {what} in {checks:?}"))
    }

    /// The guide's rules, one at a time: each is passed by a proper dovetail and found by its own mistake.
    #[test]
    fn a_dovetail_is_checked_against_the_guide() {
        let (mill, cutter) = tools();
        // the guide's own example: stock 150 wide, dovetail 112.5, which is 75%
        let good = Dovetail { length: 200.0, width: 150.0, height: 60.0, wide: 112.5, depth: 3.0, jaw_step: 4.0, ..Default::default() };
        let part = Part { lo: -70.0, hi: 70.0, mass: 0.0, under: 6.0 };
        let checks = good.checks(Some(&part), Some(&mill), Some(&cutter));
        assert_eq!(Dovetail::worst(&checks), Level::Good, "{checks:#?}");
        assert!((good.under() - 3.0).abs() < 1e-9 && (good.neck() - 106.5).abs() < 1e-9);
        assert_eq!(good.shoulders(), (18.75, 18.75));
        assert_eq!(good.usual_wide(None), 112.5);
        assert_eq!(good.usual_wide(Some(&Part { lo: -20.3, hi: 20.0, ..part })), 40.0);

        // 1. too deep: it would sit on the jaw's bottom step
        let deep = Dovetail { depth: 4.0, ..good };
        assert_eq!(level(&deep.checks(Some(&part), Some(&mill), Some(&cutter)), "Depth"), Level::Wrong);
        assert_eq!(level(&Dovetail { depth: 3.9, ..good }.checks(None, Some(&mill), Some(&cutter)), "Depth"), Level::Care);
        // 2. the finished part narrower than the dovetail: held by a tab
        let narrow_part = Part { lo: -30.0, hi: 30.0, ..part };
        let c = good.checks(Some(&narrow_part), Some(&mill), Some(&cutter));
        assert_eq!(level(&c, "Support"), Level::Care);
        assert!(c.iter().any(|c| c.says.contains("26.25 mm beyond") && c.says.contains("tab 3 mm thick") && c.says.contains("60 mm wide or less")), "{c:#?}");
        // (and with no stock left under the part at all, it is cut into the part)
        assert_eq!(level(&good.checks(Some(&Part { under: 3.0, ..part }), Some(&mill), Some(&cutter)), "Tab"), Level::Wrong);
        assert_eq!(level(&good.checks(Some(&Part { under: 3.5, ..part }), Some(&mill), Some(&cutter)), "Tab"), Level::Care);
        // 3. the cutter's corner radius more than the jaw's clearance, or the wrong angle, or too short
        assert_eq!(level(&Dovetail { cutter_corner: 0.8, ..good }.checks(None, Some(&mill), Some(&cutter)), "Corner"), Level::Wrong);
        let sixty = LibraryTool { shape: crate::stock::ToolShape { taper: 30.0, ..cutter.shape }, ..cutter.clone() };
        assert_eq!(face_angle(&sixty), 60.0);
        assert_eq!(level(&good.checks(None, Some(&mill), Some(&sixty)), "Cutter"), Level::Wrong);
        let short = LibraryTool { body: crate::stock::ToolBody { flute_len: 2.0, ..cutter.body }, ..cutter.clone() };
        assert_eq!(level(&good.checks(None, Some(&mill), Some(&short)), "Cutter"), Level::Wrong);
        assert_eq!(level(&good.checks(None, None, None), "Cutter"), Level::Care);
        // 4. too wide: over 75% is said, as wide as the stock is wrong
        assert_eq!(level(&Dovetail { wide: 120.0, ..good }.checks(None, Some(&mill), Some(&cutter)), "Width"), Level::Care);
        assert_eq!(level(&Dovetail { wide: 150.0, ..good }.checks(None, Some(&mill), Some(&cutter)), "Width"), Level::Wrong);
        assert_eq!(level(&Dovetail { offset: 20.0, ..good }.checks(None, Some(&mill), Some(&cutter)), "Width"), Level::Wrong);
        // 5. too narrow: said, unless the part is as narrow
        let thin = Dovetail { wide: 40.0, ..good };
        assert_eq!(level(&thin.checks(None, Some(&mill), Some(&cutter)), "Width"), Level::Care);
        assert_eq!(level(&thin.checks(Some(&Part { lo: -22.0, hi: 22.0, ..part }), Some(&mill), Some(&cutter)), "Width"), Level::Good);
        // and a narrow part: the dovetail under its centre of mass
        let off = Part { lo: 10.0, hi: 60.0, mass: 35.0, under: 6.0 };
        assert_eq!(level(&thin.checks(Some(&off), Some(&mill), Some(&cutter)), "Balance"), Level::Care);
        assert_eq!(level(&Dovetail { offset: 35.0, ..thin }.checks(Some(&off), Some(&mill), Some(&cutter)), "Balance"), Level::Good);
        // faces that meet
        assert_eq!(level(&Dovetail { wide: 6.5, depth: 3.0, ..good }.checks(None, Some(&mill), Some(&cutter)), "Neck"), Level::Wrong);
        // the slot for a stop pin: no deeper than the dovetail, on the stock, and no narrower than the end mill
        let pinned = Dovetail { pin: true, pin_wide: 12.0, pin_depth: 2.0, pin_at: 30.0, ..good };
        let c = pinned.checks(None, Some(&mill), Some(&cutter));
        assert_eq!(level(&c, "Pin slot"), Level::Good);
        assert!(c.iter().any(|c| c.says.contains("12 mm wide and 2 mm deep across the dovetail, 30 mm from the middle")), "{c:#?}");
        assert_eq!(pinned.slot(), Some((24.0, 36.0, 2.0)));
        assert!(good.slot().is_none() && !good.checks(None, Some(&mill), Some(&cutter)).iter().any(|c| c.what == "Pin slot"));
        for wrong in [Dovetail { pin_depth: 3.5, ..pinned }, Dovetail { pin_at: 95.0, ..pinned }, Dovetail { pin_wide: 8.0, ..pinned }, Dovetail { pin_wide: 0.0, ..pinned }] {
            assert_eq!(level(&wrong.checks(None, Some(&mill), Some(&cutter)), "Pin slot"), Level::Wrong, "{wrong:?}");
        }
        // stock too thin to stand clear of the vise it is prepared in
        assert_eq!(level(&Dovetail { height: 8.0, ..good }.checks(None, Some(&mill), Some(&cutter)), "Prep vise"), Level::Care);
    }

    /// The model is the stock with its dovetail: closed, of the right volume, and the right size.
    #[test]
    fn the_model_is_the_stock_with_its_dovetail() {
        let d = Dovetail { length: 100.0, width: 50.0, height: 30.0, wide: 30.0, depth: 4.0, offset: 3.0, ..Default::default() };
        let m = d.model();
        let (lo, hi) = m.bounds().unwrap();
        assert_eq!((lo, hi), ([-50.0, -25.0, -30.0], [50.0, 25.0, 0.0]));
        // body, and a dovetail 30 wide at the top and 22 at its neck
        let want = 100.0 * (50.0 * 26.0 + (30.0 + 22.0) / 2.0 * 4.0);
        assert!((m.volume_and_area().0 - want).abs() < 1.0, "{} against {want}", m.volume_and_area().0);
        // every edge is shared by two triangles, going opposite ways: a closed skin, the same way out all over
        let mut edges: std::collections::HashMap<([i64; 3], [i64; 3]), i32> = std::collections::HashMap::new();
        let key = |p: [f32; 3]| p.map(|v| (v as f64 * 1000.0).round() as i64);
        for t in &m.tris {
            for k in 0..3 {
                *edges.entry((key(t[k]), key(t[(k + 1) % 3]))).or_default() += 1;
            }
        }
        // (every edge met by one going the other way: the skin is closed)
        let odd = edges.iter().filter(|((a, b), n)| edges.get(&(*b, *a)) != Some(n)).count();
        assert_eq!(odd, 0, "{odd} edges without their other side");
        // seen from above, the dovetail's top is where it should be: off centre the other way, rolled over
        let section = m.slice(-0.01);
        let ys: Vec<f64> = section.iter().flatten().map(|p| p[1]).collect();
        let (a, b) = (ys.iter().copied().fold(f64::MAX, f64::min), ys.iter().copied().fold(f64::MIN, f64::max));
        assert!((a + 18.0).abs() < 0.02 && (b - 12.0).abs() < 0.02, "{a} to {b}");
    }

    /// A slot for the vise's stop pin is in the model, and is cut across the dovetail with the end mill
    /// between the roughing and the dovetail cutter.
    #[test]
    fn a_slot_for_the_stop_pin_is_cut_across_the_dovetail() {
        let (mill, cutter) = tools();
        let d = Dovetail { length: 100.0, width: 50.0, height: 30.0, wide: 36.0, depth: 3.0, jaw_step: 4.0, pin: true, pin_wide: 12.0, pin_depth: 2.0, pin_at: 10.0, ..Default::default() };
        // ---- the model: the stock with its dovetail, less a slot 12 wide and 2 deep across it. (The dovetail is
        // 36 wide at its face and 32 two millimetres down.)
        let m = d.model();
        let want = 100.0 * (50.0 * 27.0 + (36.0 + 30.0) / 2.0 * 3.0) - 12.0 * (36.0 + 32.0) / 2.0 * 2.0;
        assert!((m.volume_and_area().0 - want).abs() < 1.0, "{} against {want}", m.volume_and_area().0);
        assert_eq!(m.bounds().unwrap(), ([-50.0, -25.0, -30.0], [50.0, 25.0, 0.0]));
        let top = |x: f64| crate::cam::mesh::HeightMap::new(&m, 400, 1.0).map(|h| h.drop(x, 0.0, 0.05, false)).unwrap();
        assert!((top(10.0) + 2.0).abs() < 0.05 && top(0.0).abs() < 0.05 && top(20.0).abs() < 0.05, "{} {} {}", top(10.0), top(0.0), top(20.0));

        // ---- the job: roughed, slotted, then the dovetail cutter; the slot down its middle, then each wall ----
        let job = d.job(&mill, &cutter, None).expect("a dovetail with a pin slot");
        assert_eq!(job.ops.iter().map(|o| (o.name.as_str(), o.tool)).collect::<Vec<_>>(), [("Rough the shoulders", 1), ("Cut the pin slot", 1), ("Cut the dovetail", 2)]);
        let slot = &job.ops[1];
        let lines: Vec<([f64; 2], [f64; 2])> = slot.chains.iter().map(|k| (job.geometry.chains[*k].pts[0], job.geometry.chains[*k].pts[1])).collect();
        assert_eq!(lines, [([10.0, -32.0], [10.0, 32.0]), ([11.0, -32.0], [11.0, 32.0]), ([9.0, 32.0], [9.0, -32.0])]);
        assert_eq!((slot.depth, slot.step_down, slot.undercut), (2.0, 2.0, false));
        let posted = crate::cam::post(&job);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        assert!(posted.text.contains("( CUT THE PIN SLOT )") && posted.text.contains("X11. Y-32.") && posted.text.contains("X9. Y32."), "{}", posted.text);
        // ---- a narrow slot with an end mill of its own: the shoulders are still roughed with the big one, and
        // the cutter is the third tool ----
        let six = LibraryTool::new("6 mm end mill", 6.0, ToolKind::Flat);
        let narrow = Dovetail { pin_wide: 6.0, ..d };
        assert!(narrow.job(&mill, &cutter, None).unwrap_err().contains("choose an end mill no wider than the slot"));
        let job = narrow.job_with(&mill, Some(&six), &cutter, None).expect("a slot mill of its own");
        assert_eq!(job.ops.iter().map(|o| (o.tool, o.diameter)).collect::<Vec<_>>(), [(1, 10.0), (2, 6.0), (3, 20.0)]);
        assert_eq!(job.ops[1].chains.iter().map(|k| job.geometry.chains[*k].pts[0]).collect::<Vec<_>>(), [[10.0, -30.0]]);
        let posted = crate::cam::post(&job);
        assert!(posted.notes.is_empty() && posted.text.contains("T3 M6"), "{:#?}", posted.notes);
        assert_eq!(level(&narrow.checks_with(None, Some(&mill), None, Some(&cutter)), "Pin slot"), Level::Care);
        // ---- a slot as wide as the end mill is one pass; one at the very end of the stock is still a model ----
        let one = Dovetail { pin_wide: 10.0, ..d }.job(&mill, &cutter, None).unwrap();
        assert_eq!(one.ops[1].chains.len(), 1);
        let end = Dovetail { pin_at: 46.0, pin_wide: 12.0, ..d };
        assert_eq!(end.slot(), Some((40.0, 50.0, 2.0)));
        assert!(end.model().volume_and_area().0 < want + 12.0 * 68.0 - 10.0 * 68.0 + 1.0);
        assert!(end.job(&mill, &cutter, None).unwrap_err().contains("runs off its end"));
    }

    /// The dovetail is cut in a setup of the part's own job: the stock turned over, the same cuts as the job
    /// that cuts a piece of stock by itself, to lines that are the setup's own and no part of the drawing.
    #[test]
    fn the_dovetail_is_cut_in_a_setup_of_the_part_s_job() {
        let (mill, cutter) = tools();
        // (a plate 100 x 60 and 10 thick, away from the drawing's zero, with what is given left under it)
        let part = |under: f64| {
            let mut job = Job::default();
            job.geometry.add_rect([10.0, 20.0], [100.0, 60.0], 0.0);
            job.stock = StockDef { side: 0.0, top: 0.0, bottom: under, thickness: 10.0, ..Default::default() };
            job.ops.push(Op { name: "Outside".into(), tool: 4, tool_name: "6 mm end mill".into(), ..Op::new(OpKind::Contour) });
            job.place();
            job
        };
        // (what a program does: its moves, whatever its work offset is)
        let moves = |text: &str| text.lines().filter(|l| l.starts_with("G0 ") || l.starts_with("G1 ")).map(|l| l.replace("G55", "G54")).collect::<Vec<_>>();
        let d = Dovetail { wide: 36.0, depth: 3.0, jaw_known: true, ..Default::default() };
        let mut job = part(6.0);
        let drawing = job.geometry.chains.len();
        assert!(!has_prep(&job) && part_setup(&job) == Some(0));
        let said = add_prep_on(&mut job, &d, &mill, None, &cutter, None, None).expect("a prep setup");
        // (cut first, so on the job's first work offset: the part's own setup moves one on)
        assert_eq!(said, "Added the setup Dovetail prep: the stock turned over in an ordinary vise, zero at the middle of its top face, on G54, the first to be cut. Moved on: Setup 1 to G55");
        // (the job's first setup: the dovetail is cut before the part is)
        assert_eq!((job.setups.len(), job.active, job.setup_name.as_str(), job.placement.up, job.wcs, job.program), (2, 0, PREP, Up::Bottom, 54, 1001));
        assert!(has_prep(&job) && part_setup(&job) == Some(1));
        // ---- the stock as it lies, its top at zero and its middle at X0 Y0; in a vise, jaws in front and behind ----
        assert_eq!(job.stock_box, Some(([-50.0, -30.0, -16.0], [50.0, 30.0, 0.0])));
        assert!(job.clamps.len() == 2 && job.clamps.iter().all(|c| !c.left_right), "{:?}", job.clamps);
        // ---- its lines are its own: after the drawing's, in this setup and in no other ----
        assert_eq!((job.lines.len(), job.geometry.chains.len()), (10, drawing + 10));
        assert_eq!(job.ops.iter().map(|o| (o.name.as_str(), o.tool, o.chains.clone())).collect::<Vec<_>>(), [("Rough the shoulders", 5, (drawing..drawing + 6).collect::<Vec<_>>()), ("Cut the dovetail", 6, (drawing + 6..drawing + 10).collect())]);
        // ---- and it cuts what the job for a piece of stock by itself cuts, move for move ----
        let posted = crate::cam::post(&job);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        let alone = Dovetail { length: 100.0, width: 60.0, height: 16.0, ..d }.job(&mill, &cutter, None).unwrap();
        assert_eq!(moves(&posted.text), moves(&crate::cam::post(&alone).text));
        assert!(posted.text.contains("G54") && !posted.text.contains("G55") && posted.text.contains("( CUT THE DOVETAIL )") && posted.text.contains("T6 M6"), "{}", posted.text);
        // ---- the part's own setup is as it was: its drawing, its toolpath, none of the dovetail's lines ----
        job.activate(1);
        assert_eq!((job.geometry.chains.len(), job.lines.len(), job.ops.len(), job.placement.up, job.wcs), (drawing, 0, 1, Up::Top, 55));
        assert!(crate::cam::post(&job).text.contains("G55") && !crate::cam::post(&job).text.contains("G54"));
        // (asked about with the prep setup in hand, the part is still the part: and a job has the one prep setup)
        job.activate(0);
        assert_eq!(job.geometry.chains.len(), drawing + 10);
        let read = sizes(&job, None).expect("the part's setup is found");
        assert_eq!((read.length, read.width, read.height, read.part.under), (100.0, 60.0, 16.0, 6.0));
        assert!(removal_checks(&job, Some(&mill)).is_ok());
        assert!(add_prep_on(&mut job, &d, &mill, None, &cutter, None, None).unwrap_err().contains("already"));
        // ---- the removal added from there is the part's setup turned over, not the prep's turned back ----
        add_removal_on(&mut job, &mill, None).expect("a removal setup");
        assert_eq!((job.setups.len(), job.setup_name.as_str(), job.placement.up, job.wcs, job.lines.len()), (3, REMOVAL, Up::Bottom, 56, 0));
        assert_eq!(job.setups.iter().map(|s| (s.name.as_str(), s.wcs)).collect::<Vec<_>>(), [(PREP, 54), ("Setup 1", 55), (REMOVAL, 56)]);
        // ---- the removal added first and the prep after come to the same: the offsets in the order of cutting ----
        let mut other = part(6.0);
        add_removal_on(&mut other, &mill, None).expect("a removal setup");
        assert_eq!(in_cutting_order(&other).map(|o| (o.0, moves_said(&o.1))), Some((54, "Setup 1 to G55 and Dovetail removal to G56".to_string())));
        let said = add_prep_on(&mut other, &d, &mill, None, &cutter, None, None).expect("a prep setup");
        assert!(said.ends_with("on G54, the first to be cut. Moved on: Setup 1 to G55 and Dovetail removal to G56"), "{said}");
        assert_eq!(other.setups.iter().map(|s| (s.name.as_str(), s.wcs)).collect::<Vec<_>>(), [(PREP, 54), ("Setup 1", 55), (REMOVAL, 56)]);
        assert_eq!((other.setup_name.as_str(), other.wcs), (PREP, 54));
        // (with a setup on G59 already there is nowhere to move it to: the prep goes on the next, as any setup does)
        let mut full = part(6.0);
        full.wcs = 59;
        assert!(in_cutting_order(&full).is_none());
        add_prep_on(&mut full, &d, &mill, None, &cutter, None, None).expect("a prep setup");
        assert_eq!(full.setups.iter().map(|s| (s.name.as_str(), s.wcs)).collect::<Vec<_>>(), [(PREP, 59), ("Setup 1", 59)]);
        // ---- written to a file and read back, it is the same job ----
        let back: Job = serde_json::from_str(&serde_json::to_string(&job).unwrap()).unwrap();
        assert_eq!((back.setups[0].lines.len(), &back.setups[0].lines), (10, &job.setups[0].lines));
        assert_eq!(back.setups[0].ops.iter().map(|o| o.own.clone()).collect::<Vec<_>>(), job.setups[0].ops.iter().map(|o| o.own.clone()).collect::<Vec<_>>());

        // ---- off centre, with a slot for the pin, on a chosen offset: where the part's own setup has them,
        // seen turned over (left and right changed places), and every line the way that is climb milling ----
        let d = Dovetail { wide: 30.0, depth: 3.0, offset: 5.0, jaw_step: 4.0, pin: true, pin_wide: 12.0, pin_depth: 2.0, pin_at: 10.0, jaw_known: true, ..Default::default() };
        let mut job = part(6.0);
        let said = add_prep_on(&mut job, &d, &mill, None, &cutter, None, Some(58)).expect("a prep setup");
        assert_eq!((job.wcs, job.ops.iter().map(|o| o.name.as_str()).collect::<Vec<_>>()), (58, vec!["Rough the shoulders", "Cut the pin slot", "Cut the dovetail"]));
        // (an offset chosen for it is its own affair: the job's others stay where they are)
        assert!(said.ends_with("on G58") && job.setups[1].wcs == 54, "{said}");
        let line = |k: usize| (job.geometry.chains[k].pts[0], job.geometry.chains[k].pts[1]);
        for op in &job.ops {
            for k in &op.chains {
                let (p, q) = line(*k);
                if op.name == "Cut the pin slot" {
                    // (across the dovetail, 10 mm along from the middle as drawn: at X-10 turned over; its
                    // walls at X-16 and X-4, each on the right of the tool that cuts it)
                    assert!((p[0] - q[0]).abs() < 1e-9 && (p[0] + 10.0).abs() < 6.0, "{p:?} {q:?}");
                    assert!((p[0] + 10.0).abs() < 1e-9 || (q[1] > p[1]) == (p[0] > -10.0), "{p:?} {q:?}");
                } else {
                    // (along it, the dovetail's middle at Y5: on the tool's right)
                    assert!((p[1] - q[1]).abs() < 1e-9 && (q[0] > p[0]) == (p[1] > 5.0), "{} {p:?} {q:?}", op.name);
                }
            }
        }
        let ys: Vec<f64> = job.ops[2].chains.iter().map(|k| line(*k).0[1]).collect();
        // (the cutter's passes: as far to one side of the dovetail's middle as to the other)
        let (lo, hi) = (ys.iter().cloned().fold(f64::MAX, f64::min), ys.iter().cloned().fold(f64::MIN, f64::max));
        assert!(lo < 5.0 && hi > 5.0 && (lo + hi - 10.0).abs() < 1e-9, "{ys:?}");

        // ---- along Y on a part that is longer that way: the jaws to its left and right ----
        let mut job = Job::default();
        job.geometry.add_rect([0.0, 0.0], [60.0, 100.0], 0.0);
        job.stock = StockDef { side: 0.0, top: 0.0, bottom: 6.0, thickness: 10.0, ..Default::default() };
        job.place();
        add_prep_on(&mut job, &Dovetail { wide: 36.0, depth: 3.0, jaw_known: true, ..Default::default() }, &mill, None, &cutter, None, None).expect("a prep setup");
        assert!(job.clamps.len() == 2 && job.clamps.iter().all(|c| c.left_right), "{:?}", job.clamps);
        for op in &job.ops {
            for k in &op.chains {
                let (p, q) = (job.geometry.chains[*k].pts[0], job.geometry.chains[*k].pts[1]);
                assert!((p[0] - q[0]).abs() < 1e-9 && (q[1] > p[1]) == (p[0] < 0.0), "{} {p:?} {q:?}", op.name);
            }
        }
        assert_eq!(job.ops.iter().map(|o| o.tool).collect::<Vec<_>>(), [1, 2]);

        // ---- nothing under the part: no setup, and why ----
        let mut job = part(0.0);
        assert!(add_prep_on(&mut job, &d, &mill, None, &cutter, None, None).is_err());
        assert_eq!(job.setups.len().max(1), 1);
    }

    /// A part that is a 3D model is given its dovetail the same way: the sizes are the model's and its stock's,
    /// the prep setup turns the model over with the stock and cuts to lines of its own beside it, and the
    /// removal setup follows, the three on work offsets in the order they are cut.
    #[test]
    fn a_3d_model_is_given_its_dovetail_and_its_removal() {
        let (mill, cutter) = tools();
        let mesh = crate::cam::step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let mut job = Job { name: "cube".into(), geometry: crate::cam::mesh::geometry(mesh), ..Default::default() };
        job.stock.bottom = 6.0;
        job.place();
        // (the part's own setup has a toolpath on an outline picked by hand)
        job.ops.push(Op { chains: vec![0], ..Op::new(crate::cam::OpKind::Contour) });
        let read = sizes(&job, None).expect("the cube and its stock are read");
        assert!((read.length - 25.4).abs() < 1e-3 && (read.width - 25.4).abs() < 1e-3 && (read.height - 31.4).abs() < 1e-3 && read.part.under == 6.0, "{read:?}");
        let d = Dovetail { length: read.length, width: read.width, height: read.height, depth: 3.0, jaw_known: true, ..Default::default() };
        let d = Dovetail { wide: d.usual_wide(Some(&read.part)), ..d };
        assert_eq!(Dovetail::worst(&d.checks_with(Some(&read.part), Some(&mill), Some(&mill), Some(&cutter))), Level::Good);
        add_prep_on(&mut job, &d, &mill, None, &cutter, None, None).expect("a prep setup");
        // (the model is turned over with its stock: what was its bottom is 6 mm under the face the dovetail is cut in)
        let (lo, hi) = job.geometry.model.as_ref().and_then(|m| m.bounds()).expect("the model is in the prep setup");
        assert!((hi[2] + 6.0).abs() < 1e-3 && (lo[2] + 31.4).abs() < 1e-3, "{lo:?} {hi:?}");
        assert_eq!((job.lines.len(), job.ops.len(), job.wcs), (6, 2, 54));
        for k in job.ops.iter().flat_map(|o| o.chains.iter()) {
            let (p, q) = (job.geometry.chains[*k].pts[0], job.geometry.chains[*k].pts[1]);
            assert!((p[1] - q[1]).abs() < 1e-9 && p[1].abs() > 12.7 && (q[0] > p[0]) == (p[1] > 0.0), "{p:?} {q:?}");
        }
        assert!(crate::cam::post(&job).notes.is_empty(), "{:#?}", crate::cam::post(&job).notes);
        assert_eq!(Dovetail::worst(&removal_checks(&job, Some(&mill)).expect("what the vise has of the cube").checks), Level::Good);
        add_removal_on(&mut job, &mill, None).expect("a removal setup");
        assert_eq!(job.setups.iter().map(|s| (s.name.as_str(), s.wcs, s.ops.len())).collect::<Vec<_>>(), [(PREP, 54, 2), ("Setup 1", 55, 1), (REMOVAL, 56, 2)]);
        assert!(crate::cam::post(&job).notes.is_empty(), "{:#?}", crate::cam::post(&job).notes);
        // the prep is cut to its own lines however the setups are gone through: the part's setup, which is
        // traced from the top, once lost them, and every outline of the model was cut instead
        job.activate(0);
        let (chains, first) = (job.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>(), crate::cam::post(&job).text);
        assert_eq!(chains.iter().map(Vec::len).collect::<Vec<_>>(), [2, 4]);
        for k in [1, 2, 0, 1, 0] {
            job.activate(k);
        }
        assert_eq!(job.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>(), chains);
        assert_eq!(crate::cam::post(&job).text, first);
        // and the part's toolpath keeps the outline picked for it, coming back from the prep turned over
        job.activate(1);
        assert_eq!(job.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>(), [vec![0]], "the part's own pick");
        job.activate(0);
        let saved: Job = serde_json::from_str(&serde_json::to_string(&job).unwrap()).unwrap();
        let mut saved = saved;
        saved.place();
        saved.activate(1);
        saved.activate(0);
        assert_eq!(crate::cam::post(&saved).text, first, "the prep, after the job is saved and opened again");
    }

    /// The dovetail comes off at the end: the part turned over in a vise by its flat sides, the jaws below the
    /// cut, and all that was under it faced off in steps, with a last pass at its bottom face.
    #[test]
    fn the_dovetail_is_faced_off_in_a_setup_of_its_own() {
        let (mill, _) = tools();
        let level = |c: &[Check], what: &str| c.iter().find(|c| c.what == what).map(|c| c.level);
        let part = |x: f64, y: f64, thick: f64, under: f64| {
            let mut job = Job::default();
            job.geometry.add_rect([0.0, 0.0], [x, y], 0.0);
            job.stock = StockDef { side: 0.0, top: 0.0, bottom: under, thickness: thick, ..Default::default() };
            job.ops.push(Op { name: "Outside".into(), tool: 4, tool_name: "6 mm end mill".into(), ..Op::new(OpKind::Contour) });
            job.place();
            job
        };
        // ---- a plate 100 x 60 and 10 thick, with 6 mm under it ----
        let mut job = part(100.0, 60.0, 10.0, 6.0);
        let found = removal_checks(&job, Some(&mill)).unwrap();
        assert_eq!((found.left_right, found.grip, found.under), (false, 8.0, 6.0), "{:#?}", found.checks);
        assert!(found.checks.iter().all(|c| c.level == Level::Good), "{:#?}", found.checks);
        assert!(found.checks.iter().any(|c| c.says == "The jaws hold the part by 8 mm, their tops 2 mm below the cut."), "{:#?}", found.checks);
        let said = add_removal(&mut job, &mill).expect("a removal setup");
        assert!(said.contains("6 mm faced off its bottom with 10 mm end mill, on G55."), "{said}");
        assert_eq!((job.setups.len(), job.active, job.setup_name.as_str(), job.placement.up, job.wcs, job.program), (2, 1, REMOVAL, Up::Bottom, 55, 1001));
        // (the part's bottom face is uppermost, 10 above the zero it rests on, with the 6 mm over it)
        let (lo, hi) = job.stock_box.unwrap();
        assert!((lo[2] - 0.0).abs() < 1e-9 && (hi[2] - 16.0).abs() < 1e-9, "{lo:?} {hi:?}");
        assert_eq!(job.clamps.len(), 2);
        for c in &job.clamps {
            let (_, top) = c.span(job.top);
            assert!((top[2] - 8.0).abs() < 1e-9 && !c.left_right, "{c:?}");
        }
        // (a tool the job has not used gets the next number; the steps, then the last pass)
        assert_eq!(job.ops.iter().map(|o| (o.name.as_str(), o.tool, o.depth, o.step_down)).collect::<Vec<_>>(), [("Face off the dovetail", 5, 5.7, 2.0), ("Finish the bottom face", 5, 6.0, 6.0)]);
        let posted = crate::cam::post(&job);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        assert!(posted.text.contains("( FACE OFF THE DOVETAIL )") && posted.text.contains("G55") && posted.text.contains("Z10. ") && !posted.text.contains("Z9."), "{}", posted.text);
        // (the first setup is as it was, and a job is given the one removal setup)
        assert_eq!((job.setups[0].ops.len(), job.setups[0].placement.up), (1, Up::Top));
        assert!(removal_checks(&job, Some(&mill)).is_err());
        job.activate(0);
        assert!(add_removal(&mut job, &mill).unwrap_err().contains("already"));

        // ---- on a work offset that is chosen: the setup is on it, and so is its program ----
        let mut job = part(100.0, 60.0, 10.0, 6.0);
        assert_eq!((job.offsets_used(), job.next_offset()), (vec![54], 55));
        // (one in use is said, and by which setup; one that is free is not)
        job.setup_name = "Top side".into();
        let taken = offset_taken(&job, 54).expect("G54 is in use");
        assert!(taken.level == Level::Care && taken.says.starts_with("G54 is the work offset of the setup Top side as well"), "{}", taken.says);
        assert!(offset_taken(&job, 57).is_none() && offset_taken(&job, 55).is_none());
        let said = add_removal_on(&mut job, &mill, Some(57)).expect("a removal setup");
        assert!(said.contains(", on G57."), "{said}");
        assert_eq!((job.setups.len(), job.wcs, job.setups[0].wcs, job.offsets_used(), job.next_offset()), (2, 57, 54, vec![54, 57], 58));
        let posted = crate::cam::post(&job);
        assert!(posted.text.contains("G57") && !posted.text.contains("G55"), "{}", posted.text);
        // (and one that is in use is still given, if it is what was chosen: it was said before it was added)
        let mut job = part(100.0, 60.0, 10.0, 6.0);
        add_removal_on(&mut job, &mill, Some(54)).expect("a removal setup");
        assert_eq!(job.offsets_used(), vec![54, 54]);

        // ---- a tool the job knows keeps its number; a long narrow part is held by its long sides ----
        let mut job = part(40.0, 120.0, 20.0, 5.0);
        let six = LibraryTool::new("6 mm end mill", 6.0, ToolKind::Flat);
        assert!(removal_checks(&job, Some(&six)).unwrap().left_right);
        add_removal(&mut job, &six).unwrap();
        assert!(job.ops.iter().all(|o| o.tool == 4) && job.clamps.iter().all(|c| c.left_right));

        // ---- what is said: nothing under it, too thin, thin, a small tool, no flat sides ----
        assert!(add_removal(&mut part(100.0, 60.0, 10.0, 0.0), &mill).unwrap_err().contains("nothing under the part"));
        assert!(add_removal(&mut part(100.0, 60.0, 1.5, 6.0), &mill).unwrap_err().contains("too thin"));
        let thin = removal_checks(&part(100.0, 60.0, 4.0, 6.0), Some(&LibraryTool::new("3 mm end mill", 3.0, ToolKind::Flat))).unwrap();
        assert_eq!((level(&thin.checks, "Thin"), level(&thin.checks, "Held by"), level(&thin.checks, "Facing tool")), (Some(Level::Care), Some(Level::Good), Some(Level::Care)), "{:#?}", thin.checks);
        assert_eq!(thin.grip, 3.0);
        let mut round = Job::default();
        round.geometry.chains.push(Chain { pts: (0..48).map(|k| { let a = k as f64 / 48.0 * std::f64::consts::TAU; [30.0 * a.cos(), 30.0 * a.sin()] }).collect(), closed: true });
        round.stock = StockDef { bottom: 6.0, thickness: 10.0, ..Default::default() };
        round.place();
        assert_eq!(level(&removal_checks(&round, None).unwrap().checks, "Sides"), Some(Level::Care));
        // ---- a model: the flats on its sides are its own ----
        let block = Dovetail { length: 80.0, width: 40.0, height: 20.0, wide: 20.0, depth: 5.0, ..Default::default() }.model();
        let mut job = Job { geometry: Geometry { model: Some(block), ..Default::default() }, ..Default::default() };
        job.stock.bottom = 4.0;
        job.place();
        let f = flats(&job).unwrap();
        // (its ends: the block's 40 x 15 and the dovetail's own section; its long sides: 80 x 15)
        assert!((f[0] - (40.0 * 15.0 + 75.0)).abs() < 1.0 && (f[1] - f[0]).abs() < 1.0 && (f[2] - 80.0 * 15.0).abs() < 1.0, "{f:?}");
        assert_eq!(level(&removal_checks(&job, Some(&mill)).unwrap().checks, "Sides"), Some(Level::Good));
    }

    /// The prep job cuts the dovetail the figures ask for, and posts with nothing said against it.
    #[test]
    fn the_prep_job_cuts_the_dovetail() {
        let (mill, cutter) = tools();
        let d = Dovetail { length: 100.0, width: 50.0, height: 30.0, wide: 36.0, depth: 3.0, jaw_step: 4.0, leave: 0.2, ..Default::default() };
        let job = d.job(&mill, &cutter, None).expect("a proper dovetail");
        assert_eq!(job.stock_box, Some(([-50.0, -25.0, -30.0], [50.0, 25.0, 0.0])));
        assert_eq!(job.clamps.len(), 2, "held in a vise");
        assert_eq!(job.ops.iter().map(|o| (o.name.as_str(), o.tool, o.tool_kind, o.undercut)).collect::<Vec<_>>(), [("Rough the shoulders", 1, ToolKind::Flat, false), ("Cut the dovetail", 2, ToolKind::Dovetail, true)]);
        // ---- the roughing: shoulder 7 wide less 0.2 left, at half the cutter a pass: two passes a side, the
        // last with the tool's edge 0.2 off the dovetail; from off one end of the stock to off the other ----
        let rough = &job.ops[0];
        let ys: Vec<f64> = rough.chains.iter().map(|k| job.geometry.chains[*k].pts[0][1]).collect();
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        assert!(ys.len() == 4 && near(ys[0], 26.6) && near(ys[1], 23.2) && near(ys[2], -26.6) && near(ys[3], -23.2), "{ys:?}");
        for k in &rough.chains {
            let c = &job.geometry.chains[*k];
            let towards = if c.pts[0][1] > 0.0 { 1.0 } else { -1.0 };
            assert!(near(c.pts[0][0], -towards * 57.0) && near(c.pts[1][0], towards * 57.0), "{:?}", c.pts);
        }
        // ---- the dovetail: 3 deep at 45 degrees reaches 3 under, in two passes; the cutter's foot at the neck ----
        let cut = &job.ops[1];
        let ys: Vec<f64> = cut.chains.iter().map(|k| job.geometry.chains[*k].pts[0][1]).collect();
        assert!(ys.len() == 4 && near(ys[0], 26.5) && near(ys[1], 25.0) && near(ys[2], -26.5) && near(ys[3], -25.0), "{ys:?}");
        assert_eq!((rough.depth, cut.depth, rough.step_down), (3.0, 3.0, 3.0));
        assert!(cut.feed < rough.feed);

        // ---- posted: both toolpaths, nothing said against them, down to Z-3 and no lower ----
        let posted = crate::cam::post(&job);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some_and(|(len, _)| len > 100.0)), "{:?}", posted.summary);
        let lowest = crate::gcode::parse::parse_program(&posted.text).iter().flat_map(|l| l.words.iter().filter(|w| w.letter == 'Z').map(|w| w.value)).fold(f64::MAX, f64::min);
        assert!(near(lowest, -3.0), "lowest Z {lowest}");
        assert!(posted.text.contains("Y26.5") && posted.text.contains("Y-25."), "{}", posted.text);

        // ---- cut in the solid, the stock comes to the model: the dovetail's edge, its neck and its shoulders ----
        let plan = crate::cam::plan(cut, &job.geometry);
        assert!(plan.warnings.is_empty() && plan.note.is_none(), "{:?} {:?}", plan.warnings, plan.note);
        assert_eq!(plan.paths3.len(), 4);
        for p in &plan.paths3 {
            assert!(p.len() == 2 && p.iter().all(|q| near(q[2], -3.0)), "in at one end and out at the other, at depth: {p:?}");
        }

        // ---- a deep dovetail with a big cutter, off centre: the cutter is well under the model's edge, seen
        // from above, and nothing is said of it cutting into the model ----
        let big = LibraryTool { shape: crate::stock::ToolShape { diameter: 32.0, ..cutter.shape }, body: crate::stock::ToolBody { flute_len: 10.0, ..cutter.body }, ..cutter.clone() };
        let deep = Dovetail { width: 80.0, height: 50.0, wide: 50.0, depth: 8.0, jaw_step: 9.0, offset: 5.0, ..d };
        let job = deep.job(&mill, &big, None).expect("a deep dovetail");
        let posted = crate::cam::post(&job);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        // (rolled over: off centre by 5 on the dovetail vise is by -5 here; neck 34, so the foot's middle is 17 + 16 from it)
        assert!(posted.text.contains("Y28.") && posted.text.contains("Y-38."), "{}", posted.text);

        // ---- a dovetail a check finds wrong is not made ----
        assert!(Dovetail { depth: 5.0, ..d }.job(&mill, &cutter, None).unwrap_err().contains("Too deep"));
        assert!(Dovetail { height: 0.0, ..d }.job(&mill, &cutter, None).is_err());
    }

    /// A job's own stock and part are read for the checks: where the part is across, and what is under it.
    #[test]
    fn a_job_s_stock_and_part_are_read() {
        let mut job = Job::default();
        job.geometry.add_rect([0.0, 0.0], [120.0, 40.0], 0.0);
        job.stock = StockDef { side: 5.0, top: 1.0, bottom: 6.0, thickness: 20.0, ..Default::default() };
        job.place();
        let s = sizes(&job, None).unwrap();
        assert_eq!((s.length, s.width, s.height, s.along_y), (130.0, 50.0, 27.0, false));
        assert_eq!(s.part, Part { lo: -20.0, hi: 20.0, mass: 0.0, under: 6.0 });
        let other = sizes(&job, Some(true)).unwrap();
        assert_eq!((other.length, other.width, other.part.lo), (50.0, 130.0, -60.0));
        // a model: where it is near its underside, and where its weight is
        let wedge = Dovetail { length: 80.0, width: 40.0, height: 20.0, wide: 20.0, depth: 5.0, offset: -4.0, ..Default::default() }.model();
        let mut job = Job { geometry: Geometry { model: Some(wedge), ..Default::default() }, ..Default::default() };
        job.stock.bottom = 4.0;
        job.place();
        let s = sizes(&job, None).unwrap();
        assert_eq!((s.length, s.width, s.height), (80.0, 40.0, 24.0));
        assert!((s.part.lo + 20.0).abs() < 0.01 && (s.part.hi - 20.0).abs() < 0.01 && s.part.mass > 0.05 && s.part.mass < 1.0, "{:?}", s.part);
        // not for a setup seen from underneath, or a round bar
        job.placement.up = Up::Bottom;
        assert!(sizes(&job, None).is_err());
        job.placement.up = Up::Top;
        job.stock.shape = StockShape::Round;
        assert!(sizes(&job, None).is_err());
    }
}
