//! Lathe work: the profile of a turned part, the toolpaths that cut it from
//! a bar, and the program for a two-axis lathe.
//!
//! Everything here is in the lathe's own terms: Z along the spindle with Z0
//! on the finished front face and the part running towards the chuck in -Z,
//! and X as a radius (the program is written in diameters, as lathes are).

use super::{num, Geometry, Job};
use serde::{Deserialize, Serialize};

/// Distance between the stations the profile is known at, mm.
pub(crate) const CELL: f64 = 0.05;

/// The longest part a lathe job is made for, in millimetres. A profile is kept station by station, twenty to
/// the millimetre, and every step of Undo keeps the profile: one for a part longer than this is a slip of the
/// finger (a drawing scaled a thousand times over, a wrong unit), and would be millions of stations.
pub const LONGEST: f64 = 10_000.0;

/// How long the part is along the spindle, if that is longer than any part a lathe job is made for.
pub fn too_long(g: &Geometry, axis: usize) -> Option<f64> {
    let (lo, hi) = match &g.model {
        Some(m) => {
            let (lo, hi) = m.bounds()?;
            (lo[axis.min(2)], hi[axis.min(2)])
        }
        None => g.chains.iter().flat_map(|c| c.pts.iter()).fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[0]), h.max(p[0]))),
    };
    (hi - lo > LONGEST).then_some(hi - lo)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TurnKind {
    Face,
    Rough,
    Finish,
    Groove,
    Thread,
    Drill,
    PartOff,
    BoreRough,
    BoreFinish,
    ThreadIn,
    /// Driven tools, with the spindle held and turned as a C axis.
    CrossDrill,
    EndDrill,
    Flats,
    Keyway,
    /// Y-axis work: the driven tool also moves across the part.
    SideFlat,
    SidePocket,
    /// Follow the shape of a 3D model wherever it is not round, the spindle turning as an axis.
    FreeForm,
    /// A short hole in the middle of the face for the tailstock's centre.
    Centre,
    /// Not cuts but changes to how the part is held, taking effect from
    /// their place in the list.
    TailIn,
    TailOut,
    SteadyOn,
    SteadyOff,
    /// A groove inside a bore, cut outwards.
    GrooveIn,
    /// A ring groove in the face of the part.
    GrooveFace,
    /// Tap a hole on the centre line.
    Tap,
    /// Ream a hole on the centre line: feed in, feed out.
    Ream,
    /// Press a knurl into a stretch of the diameter.
    Knurl,
    /// Driven tool: a slot round a circle on the face.
    FaceSlot,
    /// More changes to how the part is held or fed, taking effect from their place in the list.
    SubPickup,
    SubReturn,
    MainSpindle,
    BarFeed,
    CatcherOut,
    CatcherIn,
    /// A touch probe in the turret measures a face or a diameter.
    Probe,
    /// The tool setter measures the tools and sets their offsets, or checks one is not broken.
    ToolSet,
}

impl TurnKind {
    pub const ALL: [TurnKind; 7] = [TurnKind::Face, TurnKind::Rough, TurnKind::Finish, TurnKind::Groove, TurnKind::Thread, TurnKind::Drill, TurnKind::PartOff];
    /// The toolpaths that work inside a bore.
    pub const INSIDE: [TurnKind; 3] = [TurnKind::BoreRough, TurnKind::BoreFinish, TurnKind::ThreadIn];
    /// The toolpaths that use a driven tool.
    pub const LIVE: [TurnKind; 8] = [TurnKind::CrossDrill, TurnKind::EndDrill, TurnKind::Flats, TurnKind::Keyway, TurnKind::SideFlat, TurnKind::SidePocket, TurnKind::FreeForm, TurnKind::FaceSlot];
    /// More turning toolpaths, offered together.
    pub const MORE: [TurnKind; 5] = [TurnKind::GrooveIn, TurnKind::GrooveFace, TurnKind::Tap, TurnKind::Ream, TurnKind::Knurl];
    /// The sub-spindle, the bar feed and the parts catcher.
    pub const MACHINE: [TurnKind; 6] = [TurnKind::SubPickup, TurnKind::SubReturn, TurnKind::MainSpindle, TurnKind::BarFeed, TurnKind::CatcherOut, TurnKind::CatcherIn];

    /// Whether the tool lies along the part, going in from its end: a drill, a boring bar, a face-grooving blade.
    pub fn is_axial(self) -> bool {
        matches!(self, TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream | TurnKind::BoreRough | TurnKind::BoreFinish | TurnKind::ThreadIn | TurnKind::GrooveIn | TurnKind::GrooveFace)
    }

    /// Which way the point of this toolpath's tool faces, as a Fanuc tip direction (1 to 8):
    /// what a tool setter needs to know to come at it from the right sides.
    pub fn tip(self) -> u32 {
        match self {
            TurnKind::BoreRough | TurnKind::BoreFinish => 2,
            TurnKind::ThreadIn | TurnKind::GrooveIn => 6,
            TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream | TurnKind::GrooveFace => 7,
            TurnKind::Groove | TurnKind::PartOff | TurnKind::Thread | TurnKind::Knurl => 8,
            _ => 3,
        }
    }

    pub fn is_live(self) -> bool {
        TurnKind::LIVE.contains(&self)
    }

    /// Whether this entry changes how the part is held instead of cutting it.
    pub fn is_support(self) -> bool {
        matches!(self, TurnKind::TailIn | TurnKind::TailOut | TurnKind::SteadyOn | TurnKind::SteadyOff | TurnKind::ToolSet) || TurnKind::MACHINE.contains(&self)
    }
    pub fn name(self) -> &'static str {
        match self {
            TurnKind::Face => "Face",
            TurnKind::Rough => "Rough turn",
            TurnKind::Finish => "Finish turn",
            TurnKind::Groove => "Groove",
            TurnKind::Thread => "Thread",
            TurnKind::Drill => "Drill",
            TurnKind::PartOff => "Part off",
            TurnKind::BoreRough => "Rough bore",
            TurnKind::BoreFinish => "Finish bore",
            TurnKind::ThreadIn => "Inside thread",
            TurnKind::CrossDrill => "Cross drill",
            TurnKind::EndDrill => "End drill",
            TurnKind::Flats => "Mill flats",
            TurnKind::Keyway => "Keyway",
            TurnKind::SideFlat => "Side flats",
            TurnKind::SidePocket => "Side pocket",
            TurnKind::FreeForm => "Free-form",
            TurnKind::Centre => "Centre drill",
            TurnKind::TailIn => "Tailstock in",
            TurnKind::TailOut => "Tailstock out",
            TurnKind::SteadyOn => "Steady on",
            TurnKind::SteadyOff => "Steady off",
            TurnKind::GrooveIn => "Inside groove",
            TurnKind::GrooveFace => "Face groove",
            TurnKind::Tap => "Tap",
            TurnKind::Ream => "Ream",
            TurnKind::Knurl => "Knurl",
            TurnKind::FaceSlot => "Face slot",
            TurnKind::SubPickup => "Sub-spindle pick up",
            TurnKind::SubReturn => "Sub-spindle take over",
            TurnKind::MainSpindle => "Back to main spindle",
            TurnKind::BarFeed => "Bar feed",
            TurnKind::CatcherOut => "Parts catcher out",
            TurnKind::CatcherIn => "Parts catcher in",
            TurnKind::Probe => "Probe",
            TurnKind::ToolSet => "Set tools",
        }
    }
}

/// What a probe in the turret measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TurnProbe {
    /// A face square to the spindle, for Z.
    #[default]
    Face,
    /// A diameter, touched from outside.
    Outside,
    /// A bore, touched from inside.
    Bore,
}

impl TurnProbe {
    pub const ALL: [TurnProbe; 3] = [TurnProbe::Face, TurnProbe::Outside, TurnProbe::Bore];
    pub fn name(self) -> &'static str {
        match self {
            TurnProbe::Face => "Face (Z)",
            TurnProbe::Outside => "Outside diameter",
            TurnProbe::Bore => "Bore diameter",
        }
    }
}

/// How the round nose of a finishing tool is allowed for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum NoseComp {
    /// Not at all: the program follows the profile as if the tool were sharp.
    Off,
    /// In the program: the path is moved so the round nose leaves the true profile.
    Computed,
    /// By the control: the true profile is programmed between G41 / G42 and G40.
    Control,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TurnOp {
    pub kind: TurnKind,
    pub name: String,
    pub enabled: bool,
    /// Turret station.
    pub tool: u32,
    pub tool_name: String,
    /// Constant surface speed, metres a minute. Drilling and threading turn at `rpm` instead.
    pub speed: f64,
    pub rpm: f64,
    /// Feed, mm a revolution.
    pub feed: f64,
    /// Roughing and facing: how much comes off the radius each pass.
    pub cut_depth: f64,
    /// Roughing: left on the diameter's radius, and on faces, for the finish cut.
    pub leave_x: f64,
    pub leave_z: f64,
    /// Width of a grooving or parting blade; diameter of a drill.
    pub width: f64,
    /// Drilling: how deep, and how far each peck goes (0 for one push).
    pub depth: f64,
    pub peck: f64,
    /// Threading: the pitch, where the thread starts and ends (Z, negative
    /// towards the chuck), and how many passes to take.
    pub pitch: f64,
    pub thread_from: f64,
    pub thread_to: f64,
    pub passes: u32,
    /// Turning stops this far along the part (a positive length); 0 turns its whole length.
    pub length: f64,
    /// Boring: the diameter of the hole already there (drilled, or cored).
    /// The bar starts from it and bores nothing smaller.
    pub hole: f64,
    /// Radius of the tool's nose, for finishing.
    pub nose: f64,
    pub comp: NoseComp,
    /// Driven tools: feed in mm a minute (the main spindle is not turning).
    pub feed_min: f64,
    /// How many holes, flats or slots, spaced evenly round the part.
    pub count: u32,
    /// The C angle of the first of them, degrees.
    pub angle: f64,
    /// Where along the part: for a cross hole, or the start of a keyway (negative towards the chuck).
    pub at_z: f64,
    /// Where a keyway ends.
    pub to_z: f64,
    /// Diameter of the circle that holes in the end are on.
    pub circle: f64,
    /// Distance across opposite flats (twice a single flat's distance from the centre).
    pub across: f64,
    /// Y axis: how far off the centre line a cross hole is.
    pub y_off: f64,
    /// Y axis: how wide a side pocket is, across the part.
    pub span: f64,
    /// Free-form: passes this far apart, as a share of the tool's diameter.
    pub stepover: f64,
    /// Free-form: in lines along the part, instead of rings round it.
    pub along: bool,
    /// Keyway: the width of the slot. Wider than the cutter, and it is cut
    /// trochoidally, in circles that step along it (needs a Y axis). 0 is a
    /// slot the width of the cutter.
    pub slot: f64,
    /// Side pocket, side flats and milled flats: cut trochoidally, in circles that step along, instead of in straight passes.
    pub trochoidal: bool,
    /// Trochoidal milling: how far each circle moves on, as a share of the tool's diameter.
    pub loop_step: f64,
    /// Cross and end holes: tap them (the driven tool turning in step with the feed) instead of drilling.
    pub tap: bool,
    /// Threads: how many starts. The lead is then the pitch times this.
    pub starts: u32,
    /// Threads: a tapered thread, this many degrees a side (1.79 for a pipe thread). 0 is parallel.
    pub taper: f64,
    /// A keyway that winds round the part, or a slot round the face: how many degrees it turns through.
    pub sweep: f64,
    /// Minutes of cutting this tool is good for; 0 uses the job's.
    pub tool_life: f64,
    /// Setting tools: which way the point of the one station named faces (1 to 8); 0 takes it from the toolpath that uses it.
    pub tip: u32,
    /// Probing: what is measured; the diameter expected (or, for a face, the diameter the
    /// stylus touches it at); how far off the probe starts; the tolerance (0 for none); the
    /// station whose offset is corrected (0 for none); whether the work offset's Z is set
    /// from a face; and whether the result is printed. `at_z` says where along the part.
    pub probe: TurnProbe,
    pub probe_dia: f64,
    pub probe_off: f64,
    pub probe_tol: f64,
    pub probe_tool: u32,
    pub probe_set: bool,
    pub probe_print: bool,
    /// The tool's holder, for the machine check; each 0 when not given.
    /// Its width: along the part for a tool that stands out across it (a
    /// turning tool's shank), its diameter for one that lies along it (a boring bar).
    pub holder_w: f64,
    /// How far the tool's point stands out of the turret's block: across the
    /// part for a turning or grooving tool, along it for a drill or a boring bar.
    pub holder_reach: f64,
    /// A turning tool: how far its holder comes towards the chuck past the point of the insert.
    pub holder_lead: f64,
}

/// Trochoidal milling with a radial driven tool, in the Y-Z plane (G19): the
/// lines that take the tool down a spiral round a circle of radius `round`
/// about (`y`, `z`), from `above` to `x` (radii), ending at the circle's -Y
/// side. Returns how far it travels.
fn live_spiral(l: &mut Vec<String>, y: f64, z: f64, round: f64, above: f64, x: f64, plunge: &str) -> f64 {
    use std::f64::consts::TAU;
    if round < 0.3 || above <= x {
        l.push(format!("G1 X{} F{}", num(2.0 * x), plunge));
        return (above - x).max(0.0);
    }
    // three degrees down, in whole turns
    let turns = ((above - x) / (TAU * round * 3.0f64.to_radians().tan())).ceil().max(1.0);
    let n = turns as usize * 16;
    for i in 1..=n {
        let a = TAU / 2.0 + TAU * i as f64 / 16.0;
        l.push(format!("G1 X{} Y{} Z{}{}", num(2.0 * (above - (above - x) * i as f64 / n as f64)), num(y + round * a.cos()), num(z + round * a.sin()), if i == 1 { format!(" F{}", plunge) } else { String::new() }));
    }
    turns * TAU * round
}

/// A lane of circles of radius `round`, their middles on the line Y = `y`
/// from `from` to `to` in Z, each `step` on from the last: every one begun
/// and ended at its -Y side, counter-clockwise. The tool is taken to be at
/// the first circle's -Y side already. Returns how far it travels.
fn live_circles(l: &mut Vec<String>, y: f64, from: f64, to: f64, round: f64, step: f64, feed: &str) -> f64 {
    let count = ((to - from).abs() / step.max(0.02)).ceil() as usize;
    for k in 0..=count {
        let z = if count == 0 { from } else { from + (to - from) * k as f64 / count as f64 };
        if k > 0 {
            l.push(format!("G1 Z{}", num(z)));
        }
        l.push(format!("G3 Y{} Z{} J{} K0.{}", num(y - round), num(z), num(round), if k == 0 { format!(" F{}", feed) } else { String::new() }));
    }
    (count + 1) as f64 * std::f64::consts::TAU * round + (to - from).abs()
}

/// A lane of circles of radius `round` across the part: their middles on the
/// line Z = `z` from `from` to `to` in Y, each `step` on from the last, every
/// one begun and ended at its +Z side, counter-clockwise. The tool is taken
/// to be at the first circle's +Z side already. Returns how far it travels.
fn live_circles_across(l: &mut Vec<String>, z: f64, from: f64, to: f64, round: f64, step: f64, feed: &str) -> f64 {
    let count = ((to - from).abs() / step.max(0.02)).ceil() as usize;
    for k in 0..=count {
        let y = if count == 0 { from } else { from + (to - from) * k as f64 / count as f64 };
        if k > 0 {
            l.push(format!("G1 Y{}", num(y)));
        }
        l.push(format!("G3 Y{} Z{} J0. K{}{}", num(y), num(z + round), num(-round), if k == 0 { format!(" F{}", feed) } else { String::new() }));
    }
    (count + 1) as f64 * std::f64::consts::TAU * round + (to - from).abs()
}

/// Circles of radius `round` stepping along a line of points across the end
/// of the part (polar interpolation, X and Y as plain coordinates), each
/// begun and ended at its back, where the one before has cut. The tool is
/// taken to be at the first circle's back already. Returns how far it travels.
fn live_circles_end(l: &mut Vec<String>, line: &[(f64, f64)], round: f64, step: f64, feed: &str) -> f64 {
    let mut gone = 0.0;
    let mut first = true;
    for w in line.windows(2) {
        let (dx, dy) = (w[1].0 - w[0].0, w[1].1 - w[0].1);
        let len = dx.hypot(dy);
        if len < 1e-9 {
            continue;
        }
        let (ux, uy) = (dx / len, dy / len);
        let count = (len / step.max(0.02)).ceil() as usize;
        for k in 0..=count {
            let (cx, cy) = (w[0].0 + dx * k as f64 / count as f64, w[0].1 + dy * k as f64 / count as f64);
            let (bx, by) = (cx - round * ux, cy - round * uy);
            if !first {
                l.push(format!("G1 X{} Y{}", num(bx), num(by)));
            }
            l.push(format!("G3 X{} Y{} I{} J{}{}", num(bx), num(by), num(round * ux), num(round * uy), if first { format!(" F{}", feed) } else { String::new() }));
            first = false;
        }
        gone += (count + 1) as f64 * std::f64::consts::TAU * round + len;
    }
    gone
}

impl Default for TurnOp {
    fn default() -> Self {
        Self {
            kind: TurnKind::Rough,
            name: String::new(),
            enabled: true,
            tool: 1,
            tool_name: "CNMG ROUGH OD TURNING".into(),
            speed: 200.0,
            rpm: 1000.0,
            feed: 0.25,
            cut_depth: 2.0,
            leave_x: 0.2,
            leave_z: 0.1,
            width: 3.0,
            depth: 20.0,
            peck: 5.0,
            pitch: 1.5,
            thread_from: 0.0,
            thread_to: -15.0,
            passes: 6,
            length: 0.0,
            hole: 10.0,
            nose: 0.4,
            comp: NoseComp::Off,
            feed_min: 100.0,
            count: 1,
            angle: 0.0,
            at_z: -10.0,
            to_z: -20.0,
            circle: 20.0,
            across: 17.0,
            y_off: 0.0,
            span: 12.0,
            stepover: 0.25,
            along: false,
            slot: 0.0,
            trochoidal: false,
            loop_step: 0.15,
            tap: false,
            starts: 1,
            taper: 0.0,
            sweep: 0.0,
            tool_life: 0.0,
            tip: 0,
            probe: TurnProbe::Face,
            probe_dia: 10.0,
            probe_off: 5.0,
            probe_tol: 0.0,
            probe_tool: 0,
            probe_set: false,
            probe_print: false,
            holder_w: 0.0,
            holder_reach: 0.0,
            holder_lead: 0.0,
        }
    }
}

impl TurnOp {
    pub fn new(kind: TurnKind) -> Self {
        let mut op = TurnOp { kind, name: kind.name().to_string(), ..Default::default() };
        match kind {
            TurnKind::Face => {
                op.cut_depth = 1.0;
                op.feed = 0.2;
            }
            TurnKind::Rough => {}
            TurnKind::Finish => {
                op.tool = 2;
                op.tool_name = "VNMG FINISH OD TURNING".into();
                op.speed = 250.0;
                op.feed = 0.1;
                op.comp = NoseComp::Computed;
            }
            TurnKind::Groove => {
                op.tool = 3;
                op.tool_name = "3MM GROOVE TOOL".into();
                op.speed = 120.0;
                op.feed = 0.06;
            }
            TurnKind::Thread => {
                op.tool = 4;
                op.tool_name = "60 DEG THREAD TOOL".into();
                op.rpm = 800.0;
            }
            TurnKind::Drill => {
                op.tool = 5;
                op.tool_name = "10MM DRILL".into();
                op.width = 10.0;
                op.rpm = 1200.0;
                op.feed = 0.12;
            }
            TurnKind::PartOff => {
                op.tool = 6;
                op.tool_name = "3MM PART OFF BLADE".into();
                op.speed = 100.0;
                op.feed = 0.05;
            }
            TurnKind::BoreRough => {
                op.tool = 7;
                op.tool_name = "ROUGH BORING BAR".into();
                op.speed = 150.0;
                op.feed = 0.15;
                op.cut_depth = 1.0;
            }
            TurnKind::BoreFinish => {
                op.tool = 8;
                op.tool_name = "FINISH BORING BAR".into();
                op.speed = 180.0;
                op.feed = 0.08;
                op.comp = NoseComp::Computed;
            }
            TurnKind::CrossDrill => {
                op.tool = 10;
                op.tool_name = "6MM RADIAL DRILL - LIVE".into();
                op.width = 6.0;
                op.rpm = 3000.0;
                op.feed_min = 60.0;
                op.depth = 8.0;
                op.peck = 3.0;
            }
            TurnKind::EndDrill => {
                op.tool = 11;
                op.tool_name = "6MM AXIAL DRILL - LIVE".into();
                op.width = 6.0;
                op.rpm = 3000.0;
                op.feed_min = 80.0;
                op.depth = 10.0;
                op.peck = 3.0;
                op.count = 4;
                op.angle = 45.0;
            }
            TurnKind::Flats => {
                op.tool = 12;
                op.tool_name = "10MM AXIAL END MILL - LIVE".into();
                op.width = 10.0;
                op.rpm = 2500.0;
                op.feed_min = 200.0;
                op.depth = 8.0;
                op.cut_depth = 4.0;
                op.count = 6;
            }
            TurnKind::Keyway => {
                op.tool = 13;
                op.tool_name = "5MM RADIAL END MILL - LIVE".into();
                op.width = 5.0;
                op.rpm = 3000.0;
                op.feed_min = 120.0;
                op.depth = 3.0;
                op.cut_depth = 1.5;
                op.at_z = -3.0;
                op.to_z = -15.0;
            }
            TurnKind::SideFlat => {
                op.tool = 14;
                op.tool_name = "8MM RADIAL END MILL - LIVE".into();
                op.width = 8.0;
                op.rpm = 3000.0;
                op.feed_min = 150.0;
                op.cut_depth = 2.0;
                op.count = 2;
                op.at_z = -10.0;
                op.to_z = -20.0;
            }
            TurnKind::SidePocket => {
                op.tool = 14;
                op.tool_name = "8MM RADIAL END MILL - LIVE".into();
                op.width = 8.0;
                op.rpm = 3000.0;
                op.feed_min = 150.0;
                op.depth = 3.0;
                op.cut_depth = 1.5;
                op.at_z = -10.0;
                op.to_z = -24.0;
            }
            TurnKind::FreeForm => {
                op.tool = 16;
                op.tool_name = "6MM RADIAL BALL MILL - LIVE".into();
                op.width = 6.0;
                op.rpm = 6000.0;
                op.feed_min = 300.0;
                op.cut_depth = 2.0;
                op.leave_x = 0.0;
            }
            TurnKind::Centre => {
                op.tool = 17;
                op.tool_name = "5MM CENTRE DRILL".into();
                op.width = 5.0;
                op.rpm = 1500.0;
                op.feed = 0.08;
                op.depth = 5.0;
                op.peck = 0.0;
            }
            TurnKind::TailIn | TurnKind::TailOut | TurnKind::SteadyOff => {}
            TurnKind::GrooveIn => {
                op.tool = 17;
                op.tool_name = "3MM ID GROOVE TOOL".into();
                op.width = 3.0;
                op.speed = 100.0;
                op.feed = 0.05;
                op.depth = 1.5;
                op.at_z = -10.0;
                op.to_z = -14.0;
            }
            TurnKind::GrooveFace => {
                op.tool = 18;
                op.tool_name = "3MM FACE GROOVE TOOL".into();
                op.width = 3.0;
                op.speed = 100.0;
                op.feed = 0.05;
                op.depth = 2.0;
                op.circle = 10.0;
                op.span = 3.0;
            }
            TurnKind::Tap => {
                op.tool = 19;
                op.tool_name = "M8X1.25 TAP".into();
                op.width = 8.0;
                op.pitch = 1.25;
                op.rpm = 400.0;
                op.depth = 15.0;
            }
            TurnKind::Ream => {
                op.tool = 20;
                op.tool_name = "10MM REAMER".into();
                op.width = 10.0;
                op.rpm = 300.0;
                op.feed = 0.2;
                op.depth = 20.0;
            }
            TurnKind::Knurl => {
                op.tool = 21;
                op.tool_name = "KNURLING TOOL".into();
                op.rpm = 150.0;
                op.feed = 0.4;
                op.depth = 0.4;
                op.at_z = -5.0;
                op.to_z = -20.0;
            }
            TurnKind::FaceSlot => {
                op.tool = 15;
                op.tool_name = "6MM AXIAL END MILL - LIVE".into();
                op.width = 6.0;
                op.rpm = 3000.0;
                op.feed_min = 150.0;
                op.depth = 3.0;
                op.cut_depth = 1.5;
                op.circle = 12.0;
                op.sweep = 90.0;
            }
            TurnKind::SubPickup => {
                // where the sub-spindle's chuck grips the part, on its own B axis
                op.at_z = -300.0;
            }
            TurnKind::BarFeed => {
                op.tool = 22;
                op.tool_name = "BAR STOP".into();
                op.at_z = 1.0;
            }
            TurnKind::SubReturn | TurnKind::MainSpindle | TurnKind::CatcherOut | TurnKind::CatcherIn => {}
            TurnKind::ToolSet => {
                // every station the job uses, unless one is named
                op.tool = 0;
            }
            TurnKind::Probe => {
                op.tool = 10;
                op.tool_name = "TOUCH PROBE".into();
                // the stylus ball, where along the part, and the feed it is positioned at
                op.width = 6.0;
                op.at_z = 0.0;
                op.feed_min = 3000.0;
            }
            TurnKind::SteadyOn => {
                // where the steady's rollers bear, and how wide they and its frame are along the part
                op.at_z = -40.0;
                op.width = 20.0;
            }
            TurnKind::ThreadIn => {
                op.tool = 9;
                // ("ID" is what tells the viewer this tool cuts outwards; the angle goes first, since
                // a number after the word TOOL is read as a tool number)
                op.tool_name = "60 DEG ID THREAD TOOL".into();
                op.rpm = 600.0;
            }
        }
        op
    }
}

/// The lathe itself, as far as it limits the job: its chuck and jaws, how
/// far the bar stands out of them, and how far the turret travels.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LatheMachine {
    /// Check the program against the chuck and the travels, and draw the chuck.
    pub on: bool,
    /// Diameter of the chuck's body.
    pub chuck_dia: f64,
    /// How far the jaws stand out from the chuck's face, and how far out from the bar they reach.
    pub jaw_len: f64,
    pub jaw_height: f64,
    /// How far the bar stands out of the jaws; 0 for the least the job needs and 5 mm more.
    pub stick_out: f64,
    /// The tools must stay this far from the jaws and the chuck.
    pub gap: f64,
    /// The largest diameter the turret can stand a tool at, and how far the tool's tip travels along Z from the chuck's face.
    pub travel_x: f64,
    pub travel_z: f64,
    /// The largest bar that goes through the spindle, for bar work.
    pub spindle_bore: f64,
    /// How wide the turret's tool block is along the part, behind a tool that stands out across it.
    pub block: f64,
    /// Model the turret as a disc with its other tools on it: how many stations it has, and the
    /// radius its tool blocks sit at. The tools not cutting are then checked against the chuck and the bar.
    pub turret: bool,
    pub stations: u32,
    pub turret_r: f64,
    /// How the axes speed up and slow down, for timing the program.
    pub motion: crate::gcode::timing::Motion,
}

impl Default for LatheMachine {
    fn default() -> Self {
        Self { on: false, chuck_dia: 200.0, jaw_len: 40.0, jaw_height: 30.0, stick_out: 0.0, gap: 2.0, travel_x: 350.0, travel_z: 500.0, spindle_bore: 52.0, block: 80.0, turret: false, stations: 12, turret_r: 150.0, motion: Default::default() }
    }
}

/// A sliding-headstock (Swiss-type) lathe: the bar is fed out through a guide bushing past
/// tools that stay put along it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Swiss {
    pub on: bool,
    /// How far the end of the bar may be drawn back behind the tools, for a tool to start clear of it.
    pub front: f64,
    /// How far bar that has been fed out may be drawn back into the guide bushing.
    pub back_max: f64,
    /// How far the headstock travels: the longest part.
    pub stroke: f64,
}

impl Default for Swiss {
    fn default() -> Self {
        Self { on: false, front: 3.0, back_max: 15.0, stroke: 200.0 }
    }
}

/// A turning job: the part's profile and what cuts it.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TurnJob {
    /// Which axis of a 3D model the part turns about: 0 X, 1 Y, 2 Z. A
    /// drawing is always a profile along its X.
    pub axis: usize,
    /// The other end of the part faces the tailstock.
    pub flip: bool,
    /// Diameter of the bar; 0 picks the next millimetre above the part.
    pub bar: f64,
    /// Extra on the front of the bar, to be faced off.
    pub face_stock: f64,
    /// As fast as the spindle goes (G50).
    pub max_rpm: f64,
    pub coolant: bool,
    pub ops: Vec<TurnOp>,
    /// The part's radius every `CELL` along Z, from the front face (Z0)
    /// towards the chuck. Empty until `rebuild` has run.
    pub profile: Vec<f32>,
    /// The radius of the hole down the middle at the same stations; 0 where
    /// the part is solid.
    pub bore: Vec<f32>,
    /// Diameter of the body of the tailstock's centre, which tools must keep clear of.
    pub tail_body: f64,
    /// The codes that bring the tailstock up and take it back.
    pub tail_in: String,
    pub tail_out: String,
    /// The codes that close and open the steady. Empty for one fitted by
    /// hand: the program then stops and says what to do.
    pub steady_on: String,
    pub steady_off: String,
    /// The codes this machine uses for its chuck, parts catcher and sub-spindle.
    pub chuck_open: String,
    pub chuck_close: String,
    pub catcher_out: String,
    pub catcher_in: String,
    pub sub_open: String,
    pub sub_close: String,
    pub sub_on: String,
    pub sub_off: String,
    /// The part seen from its other end: its profile and bore with the back
    /// face at Z0, for work at the sub-spindle. Worked out with the profile.
    pub back_profile: Vec<f32>,
    pub back_bore: Vec<f32>,
    /// How much is left on the back face when the part is parted off, for facing at the sub-spindle.
    pub back_stock: f64,
    /// The lathe's chuck and travels.
    pub machine: LatheMachine,
    /// The tool setter: the codes that bring its arm down and take it back (empty to stop
    /// and say so), and the line that measures a tool, with {t} for the station, {b} for
    /// the way its point faces and {h} for a tolerance when one is given.
    pub setter_down: String,
    pub setter_up: String,
    pub setter_call: String,
    /// The stations' offsets as read back from the lathe.
    pub measured: Vec<super::offsets::LatheMeasured>,
    /// Set for a sliding-headstock lathe.
    pub swiss: Swiss,
}

impl Default for TurnJob {
    fn default() -> Self {
        Self { axis: 0, flip: false, bar: 0.0, face_stock: 1.0, max_rpm: 3000.0, coolant: true, ops: Vec::new(), profile: Vec::new(), bore: Vec::new(), tail_body: 30.0, tail_in: "M21".into(), tail_out: "M22".into(), steady_on: String::new(), steady_off: String::new(), chuck_open: "M11".into(), chuck_close: "M10".into(), catcher_out: "M36".into(), catcher_in: "M37".into(), sub_open: "M111".into(), sub_close: "M110".into(), sub_on: "G14".into(), sub_off: "G15".into(), back_profile: Vec::new(), back_bore: Vec::new(), back_stock: 0.5, machine: LatheMachine::default(), setter_down: String::new(), setter_up: String::new(), setter_call: "G65 P9011 B{b} T{t}{h}".into(), measured: Vec::new(), swiss: Swiss::default() }
    }
}

/// Points dotted all over a model, each as (along the axis, distance from it): the corners of every triangle,
/// and across a triangle longer than two stations a point every two stations or so. They are handed over one
/// at a time and not kept, since a fine model has tens of millions of them. Without `radii` the distance is
/// not worked out (it is given as 0), for a caller that wants only how far along the part goes.
fn dotted(m: &super::mesh::Mesh, axis: usize, mid: [f64; 2], radii: bool, mut f: impl FnMut([f64; 2])) {
    let ax = axis.min(2);
    let (p, q) = [(1, 2), (0, 2), (0, 1)][ax];
    for t in &m.tris {
        // the triangle's own corners in space, to walk across it
        let c3 = t.map(|c| [c[0] as f64, c[1] as f64, c[2] as f64]);
        let long = (0..3).map(|k| (0..3).map(|a| (c3[k][a] - c3[(k + 1) % 3][a]).powi(2)).sum::<f64>().sqrt()).fold(0.0, f64::max);
        let n = ((long / (CELL * 2.0)).ceil() as usize).clamp(1, 400);
        if n == 1 {
            for c in c3 {
                f([c[ax], if radii { (c[p] - mid[0]).hypot(c[q] - mid[1]) } else { 0.0 }]);
            }
            continue;
        }
        for i in 0..=n {
            for j in 0..=n - i {
                let (a, b) = (i as f64 / n as f64, j as f64 / n as f64);
                let c = 1.0 - a - b;
                let s = [0, 1, 2].map(|k| a * c3[0][k] + b * c3[1][k] + c * c3[2][k]);
                f([s[ax], if radii { (s[p] - mid[0]).hypot(s[q] - mid[1]) } else { 0.0 }]);
            }
        }
    }
}

impl TurnJob {
    /// Work the profile out from the job's drawing or model.
    /// Take the profile from a drawing or model: the part as it sits in the
    /// main spindle, and the same part turned end for end for the sub-spindle.
    pub fn rebuild(&mut self, g: &Geometry) {
        let mut other = self.clone();
        other.flip = !self.flip;
        other.rebuild_side(g);
        self.rebuild_side(g);
        (self.back_profile, self.back_bore) = (other.profile, other.bore);
    }

    /// Whether the entry at `index` runs at the sub-spindle: after a take-over, and until the main spindle is gone back to.
    pub fn on_back(&self, index: usize) -> bool {
        let mut back = false;
        for op in self.ops.iter().take(index).filter(|o| o.enabled) {
            match op.kind {
                TurnKind::SubReturn => back = true,
                TurnKind::MainSpindle => back = false,
                _ => {}
            }
        }
        back
    }

    /// The least the bar can stand out of the jaws: the part, what is faced
    /// off its front, and the parting blade with what it leaves for the sub-spindle.
    pub fn least_out(&self) -> f64 {
        let parted = self.ops.iter().find(|o| o.enabled && o.kind == TurnKind::PartOff).map(|o| o.width.max(0.0));
        self.length() + self.face_stock.max(0.0) + parted.map_or(0.0, |w| w + if self.hands_over() { self.back_stock.max(0.0) } else { 0.0 })
    }

    /// How far the bar stands out of the jaws: as given, or the least it can be and 5 mm more.
    pub fn stick_out(&self) -> f64 {
        if self.machine.stick_out > 0.0 { self.machine.stick_out } else { self.least_out() + 5.0 }
    }

    /// Z of the front of the jaws, and of the chuck's face behind them (Z0 is the finished front face).
    pub fn chuck_z(&self) -> (f64, f64) {
        let jaws = self.face_stock.max(0.0) - self.stick_out();
        (jaws, jaws - self.machine.jaw_len.max(0.0))
    }

    /// The radius the jaws reach out to.
    pub fn jaw_radius(&self) -> f64 {
        self.bar_radius() + self.machine.jaw_height.max(0.0)
    }

    /// Whether the job hands the part over to the sub-spindle at all.
    pub fn hands_over(&self) -> bool {
        self.ops.iter().any(|o| o.enabled && o.kind == TurnKind::SubReturn)
    }

    /// The job as the sub-spindle sees it: the part turned end for end, its
    /// back face at Z0 with what parting off left on it.
    pub fn as_back(&self) -> TurnJob {
        let mut t = self.clone();
        t.flip = !self.flip;
        // (a job from before this was worked out has only the one profile: read from its other end)
        let turned = |v: &Vec<f32>| v.iter().rev().copied().collect::<Vec<f32>>();
        t.profile = if self.back_profile.is_empty() { turned(&self.profile) } else { self.back_profile.clone() };
        t.bore = if self.back_profile.is_empty() { turned(&self.bore) } else { self.back_bore.clone() };
        t.face_stock = self.back_stock.max(0.0);
        t
    }

    fn rebuild_side(&mut self, g: &Geometry) {
        // (a drawing or model with a point out of all reason has no profile: one would be millions of steps long)
        let wild = |v: f64| !v.is_finite() || v.abs() > super::FURTHEST;
        if g.chains.iter().flat_map(|c| c.pts.iter()).flatten().any(|v| wild(*v)) || g.model.as_ref().and_then(|m| m.bounds()).is_some_and(|(lo, hi)| lo.into_iter().chain(hi).any(wild)) {
            self.profile.clear();
            self.bore.clear();
            return;
        }
        // (nor has a part longer than any lathe part is: the job says so, and programs nothing)
        if too_long(g, self.axis).is_some() {
            self.profile.clear();
            self.bore.clear();
            return;
        }
        // (along the axis, distance from it) for points all over the part. A model's are not kept: a fine
        // model has tens of millions of them, a gigabyte's worth, and all that is wanted of them is how far
        // along the part goes and, station by station, the furthest and the nearest of them to the axis
        let mut pts: Vec<[f64; 2]> = Vec::new();
        let mut mid = [0.0; 2];
        let (mut lo, mut hi) = (f64::MAX, f64::MIN);
        match &g.model {
            Some(m) => {
                let Some((blo, bhi)) = m.bounds() else { return };
                let (p, q) = [(1, 2), (0, 2), (0, 1)][self.axis.min(2)];
                mid = [(blo[p] + bhi[p]) / 2.0, (blo[q] + bhi[q]) / 2.0];
                dotted(m, self.axis, mid, false, |p| (lo, hi) = (lo.min(p[0]), hi.max(p[0])));
            }
            None => {
                // a drawing: X along the spindle, the distance from Y0 the radius. Its lines are
                // dealt with exactly, further down; here only their ends, to find how long the part is
                for c in &g.chains {
                    pts.extend(c.pts.iter().map(|p| [p[0], p[1].abs()]));
                }
                if pts.is_empty() {
                    self.profile.clear();
                    self.bore.clear();
                    return;
                }
                (lo, hi) = pts.iter().fold((f64::MAX, f64::MIN), |(l, h), p| (l.min(p[0]), h.max(p[0])));
            }
        }
        let n = (((hi - lo) / CELL).ceil() as usize).max(1);
        let mut profile = vec![0.0f32; n];
        // (the nearest to the axis is wanted for a model only: where its axis is in air, that is its bore)
        let mut nearest = vec![f32::MAX; n];
        let flip = self.flip;
        let mut land = |p: [f64; 2]| {
            // how far back from the front face, whichever end that is
            let back = if flip { p[0] - lo } else { hi - p[0] };
            let k = ((back / CELL) as usize).min(n - 1);
            profile[k] = profile[k].max(p[1] as f32);
            nearest[k] = nearest[k].min(p[1] as f32);
        };
        match &g.model {
            Some(m) => dotted(m, self.axis, mid, true, &mut land),
            None => pts.iter().for_each(|p| land(*p)),
        }
        if let Some((m, (mlo, mhi))) = g.model.as_ref().and_then(|m| m.bounds().map(|b| (m, b))) {
            // A model: each of its edges, station by station: the furthest it gets from the axis within the
            // station, which along a straight edge is at one end of that stretch of it. No point inside a
            // triangle is further from the axis than its edges get, so this is the part's radius exactly,
            // where points dotted over the model only come near it. An edge counts for a station only if
            // it reaches into it: a shoulder that stands on the line between two stations belongs to the
            // one behind it, however the model's numbers happen to round.
            let ax = self.axis.min(2);
            let (p, q) = [(1, 2), (0, 2), (0, 1)][ax];
            let mid = [(mlo[p] + mhi[p]) / 2.0, (mlo[q] + mhi[q]) / 2.0];
            const REACH: f64 = 1e-3;
            let mut exact = vec![0.0f32; n];
            for t in &m.tris {
                let c3 = t.map(|c| [c[0] as f64, c[1] as f64, c[2] as f64]);
                for e in 0..3 {
                    let (a, b) = (c3[e], c3[(e + 1) % 3]);
                    let back = |x: f64| if self.flip { x - lo } else { hi - x };
                    let (ba, bb) = (back(a[ax]), back(b[ax]));
                    let (s_lo, s_hi) = (ba.min(bb), ba.max(bb));
                    let at = |s: f64| {
                        let f = if (bb - ba).abs() < 1e-12 { 0.0 } else { ((s - ba) / (bb - ba)).clamp(0.0, 1.0) };
                        (a[p] + (b[p] - a[p]) * f - mid[0]).hypot(a[q] + (b[q] - a[q]) * f - mid[1])
                    };
                    if s_hi - s_lo < 2.0 * REACH * CELL {
                        // an edge across the part, at one place along it: in the station it is in, unless it
                        // stands on the line between two (what is each side of it says what those are)
                        let f = (s_lo + s_hi) / 2.0 / CELL;
                        if (f - f.round()).abs() > REACH && f >= 0.0 {
                            let k = (f as usize).min(n - 1);
                            exact[k] = exact[k].max(at(ba).max(at(bb)) as f32);
                        }
                        continue;
                    }
                    let (k0, k1) = ((s_lo / CELL + REACH).floor().max(0.0) as usize, ((s_hi / CELL - REACH).floor().max(0.0) as usize).min(n - 1));
                    for (k, slot) in exact.iter_mut().enumerate().take(k1 + 1).skip(k0) {
                        let (s0, s1) = ((k as f64 * CELL).max(s_lo), ((k + 1) as f64 * CELL).min(s_hi));
                        *slot = slot.max(at(s0).max(at(s1)) as f32);
                    }
                }
            }
            // (a station no edge reaches into keeps what the points dotted over the model found there)
            for k in 0..n {
                if exact[k] > 0.0 {
                    profile[k] = exact[k];
                }
            }
        }
        if g.model.is_none() {
            // each line of the drawing, station by station: the furthest it gets from the axis
            // within the station, which for a straight line is at one end of that stretch of it
            for c in &g.chains {
                let m = c.pts.len();
                let last = if c.closed { m } else { m.saturating_sub(1) };
                for i in 0..last {
                    let (a, b) = (c.pts[i], c.pts[(i + 1) % m]);
                    let back = |x: f64| if self.flip { x - lo } else { hi - x };
                    let (ba, bb) = (back(a[0]), back(b[0]));
                    let (k0, k1) = (((ba.min(bb) / CELL).floor().max(0.0) as usize).min(n - 1), ((ba.max(bb) / CELL - 1e-9).floor().max(0.0) as usize).min(n - 1));
                    for (k, slot) in profile.iter_mut().enumerate().take(k1 + 1).skip(k0) {
                        let (s0, s1) = ((k as f64 * CELL).max(ba.min(bb)), ((k + 1) as f64 * CELL).min(ba.max(bb)));
                        let at = |s: f64| if (bb - ba).abs() < 1e-12 { a[1].abs().max(b[1].abs()) } else { (a[1] + (b[1] - a[1]) * (s - ba) / (bb - ba)).abs() };
                        *slot = slot.max(at(s0).max(at(s1)) as f32);
                    }
                }
            }
        }
        // stations nothing landed in take their neighbour's radius
        for k in 1..n {
            if profile[k] == 0.0 {
                profile[k] = profile[k - 1];
            }
        }
        self.profile = profile;
        // ---- the hole down the middle -----------------------------------------------------
        // the station of each bin's middle, in the drawing's or model's own coordinate
        let station = |k: usize| if self.flip { lo + (k as f64 + 0.5) * CELL } else { hi - (k as f64 + 0.5) * CELL };
        let mut bore = vec![0.0f32; n];
        match &g.model {
            None => {
                // a part drawn in section: where the line across the drawing at a station meets
                // the outline more than once, the innermost meeting is the bore
                for (k, b) in bore.iter_mut().enumerate() {
                    let x = station(k);
                    let mut radii: Vec<f64> = Vec::new();
                    for c in &g.chains {
                        let m = c.pts.len();
                        let last = if c.closed { m } else { m.saturating_sub(1) };
                        for i in 0..last {
                            let (p, q) = (c.pts[i], c.pts[(i + 1) % m]);
                            if (p[0] - x) * (q[0] - x) < 0.0 {
                                radii.push((p[1] + (q[1] - p[1]) * (x - p[0]) / (q[0] - p[0])).abs());
                            }
                        }
                    }
                    let (inner, outer) = radii.iter().fold((f64::MAX, 0.0f64), |(i, o), r| (i.min(*r), o.max(*r)));
                    if radii.len() >= 2 && inner > 0.01 && inner < outer - 0.01 {
                        *b = inner as f32;
                    }
                }
            }
            Some(m) => {
                // a model: at each station, is the axis in metal or in air? Count the skins a
                // line from the axis outwards passes through: an even number means air
                let Some((mlo, mhi)) = m.bounds() else { return };
                let ax = self.axis.min(2);
                let (p, q) = [(1, 2), (0, 2), (0, 1)][ax];
                // (a hair off the middle, so the line does not run along an edge between two triangles)
                let (p0, q0) = ((mlo[p] + mhi[p]) / 2.0, (mlo[q] + mhi[q]) / 2.0 + 1.37e-4);
                let mut skins = vec![0u32; n];
                for t in &m.tris {
                    let v = t.map(|c| [c[ax] as f64, c[p] as f64, c[q] as f64]);
                    let (a_lo, a_hi) = (v[0][0].min(v[1][0]).min(v[2][0]), v[0][0].max(v[1][0]).max(v[2][0]));
                    let bin = |a: f64| if self.flip { (a - lo) / CELL } else { (hi - a) / CELL };
                    let (k0, k1) = (bin(a_lo).min(bin(a_hi)).floor().max(0.0) as usize, (bin(a_lo).max(bin(a_hi)).ceil() as usize).min(n));
                    let den = (v[1][2] - v[2][2]) * (v[0][0] - v[2][0]) + (v[2][0] - v[1][0]) * (v[0][2] - v[2][2]);
                    if den.abs() < 1e-14 {
                        continue;
                    }
                    for k in k0..k1 {
                        let a = station(k);
                        let w0 = ((v[1][2] - v[2][2]) * (a - v[2][0]) + (v[2][0] - v[1][0]) * (q0 - v[2][2])) / den;
                        let w1 = ((v[2][2] - v[0][2]) * (a - v[2][0]) + (v[0][0] - v[2][0]) * (q0 - v[2][2])) / den;
                        let w2 = 1.0 - w0 - w1;
                        if w0 >= 0.0 && w1 >= 0.0 && w2 >= 0.0 && w0 * v[0][1] + w1 * v[1][1] + w2 * v[2][1] > p0 {
                            skins[k] += 1;
                        }
                    }
                }
                for k in 0..n {
                    if skins[k] > 0 && skins[k] % 2 == 0 && nearest[k] < f32::MAX && nearest[k] > 0.01 {
                        bore[k] = nearest[k];
                    }
                }
            }
        }
        self.bore = bore;
    }

    /// The radius of the bore at `z`; 0 where the part is solid.
    pub fn bore_radius(&self, z: f64) -> f64 {
        if z > 0.0 || self.bore.is_empty() {
            return 0.0;
        }
        self.bore.get(((-z / CELL) as usize).min(self.bore.len() - 1)).copied().unwrap_or(0.0) as f64
    }

    /// What a boring bar can reach coming in from the front: the bore, no
    /// bigger anywhere than it is nearer the front. Undercuts inside are filled in.
    pub fn bore_reach(&self) -> Vec<f32> {
        let mut out = self.bore.clone();
        for k in 1..out.len() {
            out[k] = out[k].min(out[k - 1]);
        }
        out
    }

    /// The bore's outline for drawing: (z, radius) points, empty when there is none.
    pub fn bore_outline(&self) -> Vec<[f64; 2]> {
        let mut pts = Vec::new();
        for (k, r) in self.bore.iter().enumerate() {
            pts.push([-(k as f64) * CELL, *r as f64]);
            pts.push([-(k as f64 + 1.0) * CELL, *r as f64]);
        }
        if self.bore.iter().all(|r| *r <= 0.0) {
            return Vec::new();
        }
        super::simplify(&pts, false, 0.01)
    }

    /// How long the part is.
    pub fn length(&self) -> f64 {
        self.profile.len() as f64 * CELL
    }

    /// The part's radius at `z` (0 at the front face, negative behind it).
    pub fn radius(&self, z: f64) -> f64 {
        if z > 0.0 || self.profile.is_empty() {
            return 0.0;
        }
        self.profile.get(((-z / CELL) as usize).min(self.profile.len() - 1)).copied().unwrap_or(0.0) as f64
    }

    /// What an ordinary turning tool can reach coming from the front: the
    /// profile with every groove and undercut filled in.
    pub fn reach(&self) -> Vec<f32> {
        let mut out = self.profile.clone();
        for k in 1..out.len() {
            out[k] = out[k].max(out[k - 1]);
        }
        out
    }

    /// The bar's radius.
    pub fn bar_radius(&self) -> f64 {
        let part = self.profile.iter().copied().fold(0.0f32, f32::max) as f64;
        if self.bar > 0.0 { (self.bar / 2.0).max(part) } else { ((part * 2.0 + 0.5).ceil() + 1.0) / 2.0 }
    }

    /// The part's outline for drawing: (z, radius) points along the top of it.
    pub fn outline(&self) -> Vec<[f64; 2]> {
        let mut pts = vec![[0.0, 0.0]];
        for (k, r) in self.profile.iter().enumerate() {
            pts.push([-(k as f64) * CELL, *r as f64]);
            pts.push([-(k as f64 + 1.0) * CELL, *r as f64]);
        }
        pts.push([-self.length(), 0.0]);
        super::simplify(&pts, false, 0.01)
    }
}

/// One move of a lathe toolpath: to (z, radius), cutting or not.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    pub z: f64,
    pub r: f64,
    pub rapid: bool,
}

/// A toolpath as moves, or as a thread to cut, or nothing with a reason.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TurnPlan {
    pub steps: Vec<Step>,
    /// Threading passes: the radius of each, then the Z it runs to.
    pub thread: Option<(Vec<f64>, f64, f64)>,
    /// The code that switches the control's own nose compensation on for this path.
    pub comp: Option<&'static str>,
    /// A driven-tool toolpath, as the lines of program between the tool
    /// being started and stopped, and how far it cuts.
    pub live: Vec<String>,
    pub live_length: f64,
    pub note: Option<String>,
    /// Lines of program that follow the moves as they are: a cycle the moves lead up to.
    pub lines: Vec<String>,
    /// A thread of more than one start: where along the part each start begins.
    pub thread_starts: Vec<f64>,
    /// A tapered thread: how much the radius changes for each millimetre along it (signed as G92's R).
    pub thread_taper: f64,
}

/// A line through radii known at stations `CELL` apart, the first station
/// starting at `z0` and the rest following towards the chuck. A slope is
/// drawn through the middles of the stations; a jump between neighbours is a
/// shoulder, drawn square at the boundary between them.
fn trace(vals: &[f64], z0: f64, highest: bool) -> Vec<[f64; 2]> {
    let mut line: Vec<[f64; 2]> = Vec::with_capacity(vals.len() + 8);
    let Some(first) = vals.first() else { return line };
    line.push([z0, *first]);
    for (k, v) in vals.iter().enumerate() {
        // `highest` says each value is the most the surface reaches within its station: on a
        // slope that is at one edge of it, and the middle of the station is half a step lower
        let step = |o: Option<&f64>| o.map_or(0.0, |w| (w - v).abs()).min(3.0 * CELL);
        let slope = if highest && k > 0 { step(vals.get(k - 1)).min(step(vals.get(k + 1))) } else { 0.0 };
        line.push([z0 - (k as f64 + 0.5) * CELL, *v - slope / 2.0]);
        if let Some(next) = vals.get(k + 1) {
            if (next - v).abs() > 3.0 * CELL {
                let wall = z0 - (k as f64 + 1.0) * CELL;
                line.push([wall, *v]);
                line.push([wall, *next]);
            }
        }
    }
    line.push([z0 - vals.len() as f64 * CELL, vals[vals.len() - 1]]);
    super::simplify(&line, false, 0.004)
}

/// Where the centre of a round nose of radius `nose` must be, at each place
/// along the part, to touch the surface without cutting into it. `surface`
/// is the line of the material (z, radius); `outside` says the tool is
/// outside it (turning) rather than inside (boring). The answer is the
/// centre's radius at `count` places `CELL` apart, the first half a step
/// behind `nose` in front of Z0.
fn nose_centres(surface: &[[f64; 2]], nose: f64, outside: bool, count: usize) -> Vec<f64> {
    let side = if outside { 1.0 } else { -1.0 };
    (0..count)
        .map(|j| {
            let c = nose - (j as f64 + 0.5) * CELL;
            // the furthest out (or in) that any part of the surface pushes the nose
            let mut best = f64::MIN;
            for p in surface {
                let dz = (c - p[0]).abs();
                if dz <= nose {
                    best = best.max(side * p[1] + (nose * nose - dz * dz).sqrt());
                }
            }
            for w in surface.windows(2) {
                let (dz, dr) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
                let len = dz.hypot(dr);
                if dz.abs() < 1e-9 || len < 1e-9 {
                    continue; // a square shoulder: its ends, above, are what the nose meets
                }
                // the stretch moved a nose radius off the material, square to itself
                let n = if dz * side < 0.0 { [dr / len, -dz / len] } else { [-dr / len, dz / len] };
                let (a, b) = ([w[0][0] + n[0] * nose, w[0][1] + n[1] * nose], [w[1][0] + n[0] * nose, w[1][1] + n[1] * nose]);
                if (c - a[0]) * (c - b[0]) <= 0.0 {
                    let t = (c - a[0]) / (b[0] - a[0]);
                    best = best.max(side * (a[1] + (b[1] - a[1]) * t));
                }
            }
            side * best
        })
        .collect()
}

impl TurnJob {
    /// A model as the lathe sees it: its turning axis along X with the front
    /// face at X0 and the rest behind it, and that axis through the origin.
    /// This is the frame the lathe viewer draws in, where turning the spindle
    /// (C) is a turn about X.
    pub fn on_the_spindle(&self, m: &super::mesh::Mesh) -> Option<super::mesh::Mesh> {
        let (lo, hi) = m.bounds()?;
        let a = self.axis.min(2);
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        let mid = |k: usize| (lo[k] + hi[k]) / 2.0;
        let mut r = [[0.0; 3]; 3];
        let t;
        if self.flip {
            // the other end to the front: turned end for end about the third axis, not mirrored
            r[0][a] = -1.0;
            r[1][b] = -1.0;
            r[2][c] = 1.0;
            t = [lo[a], mid(b), -mid(c)];
        } else {
            r[0][a] = 1.0;
            r[1][b] = 1.0;
            r[2][c] = 1.0;
            t = [-hi[a], -mid(b), -mid(c)];
        }
        Some(m.transformed(r, t))
    }
}

/// Milling the parts of a model that turning cannot make: wherever the model
/// lies below its own turned profile, a ball mill held square to the spindle
/// follows its surface while the spindle turns as an axis.
fn plan_freeform(op: &TurnOp, job: &TurnJob, g: Option<&Geometry>, reachable: f64) -> TurnPlan {
    let mut p = TurnPlan::default();
    let Some(model) = g.and_then(|g| g.model.as_ref()).and_then(|m| job.on_the_spindle(m)) else {
        p.note = Some("Free-form milling needs a 3D model: a drawing only says what is round".into());
        return p;
    };
    let tr = op.width.max(0.1) / 2.0;
    let len = job.length();
    // the surface-following of the 4-axis milling toolpath, with the spindle as its rotary axis
    let follow = super::Op {
        diameter: op.width.max(0.1),
        tool_kind: crate::stock::ToolKind::Ball,
        // trochoidal: the passes are the lines the circles are centred on, a circle's width apart
        step_over: if op.trochoidal { 0.8 } else { op.stepover.clamp(0.02, 1.0) },
        leave: op.leave_x.max(0.0),
        depth: 0.0,
        along_axis: op.along,
        ..super::Op::new(super::OpKind::Rotary)
    };
    let as_mill = super::Job { geometry: Geometry { model: Some(model), ..Default::default() }, rotary: super::RotaryAxes::Four, ..Default::default() };
    let surface = super::plan_rotary(&follow, &as_mill);
    // what turning leaves at each place along the part: the model is on or below this everywhere
    let turned = job.reach();
    let top = |z: f64| turned[((-z / CELL).max(0.0) as usize).min(turned.len() - 1)] as f64 + op.leave_x.max(0.0);
    // (the least it leaves within a tenth of a millimetre either way: on a chamfer or a taper the turned surface
    // is that much lower a little nearer the front, and the model is read no finer than that; so a tool that is
    // only following a slope turning has made is not taken to have something to mill)
    let low = |z: f64| {
        let k = ((-z / CELL).max(0.0) as usize).min(turned.len() - 1);
        turned[k.saturating_sub(2)..=(k + 2).min(turned.len() - 1)].iter().copied().fold(f32::MAX, f32::min) as f64 + op.leave_x.max(0.0)
    };
    let clear = job.bar_radius() + 5.0;
    let feed = num(op.feed_min.max(1.0));
    let plunge = num((op.feed_min * 0.5).max(1.0));
    // ---- the stretches of each pass where there is something to mill -------------------------
    let mut runs: Vec<Vec<[f64; 3]>> = Vec::new(); // z, radius, C
    let mut deepest = 0.0f64;
    for path in &surface.paths5 {
        // on the part only: not out past its front face, nor back into the bar it is still part of
        let pts: Vec<[f64; 3]> = path.iter().filter(|q| q[0] <= 0.0 && q[0] >= -len.min(reachable) + tr).map(|q| [q[0], q[2], q[3]]).collect();
        let below: Vec<bool> = pts.iter().map(|q| q[1] < low(q[0]) - 0.03).collect();
        let mut k = 0;
        while k < pts.len() {
            if !below[k] {
                k += 1;
                continue;
            }
            let start = k;
            while k < pts.len() && below[k] {
                k += 1;
            }
            // A little run-in and run-out on the turned surface each side: two points of the pass, or a
            // millimetre and a half of it where its points are further apart than that (a pass along the
            // part has few points on a straight stretch, and the tool need not feed the length of it).
            const RUN: f64 = 1.5;
            let far = |a: &[f64; 3], b: &[f64; 3]| (a[0] - b[0]).hypot((a[2] - b[2]).to_radians() * a[1].max(b[1]));
            let reach_out = |from: usize, to: &mut dyn Iterator<Item = usize>| -> Vec<[f64; 3]> {
                let (mut out, mut gone, mut at) = (Vec::new(), 0.0, pts[from]);
                for i in to {
                    let d = far(&at, &pts[i]);
                    if gone + d > RUN && d > 1e-9 {
                        let t = (RUN - gone) / d;
                        out.push([0, 1, 2].map(|c| at[c] + (pts[i][c] - at[c]) * t));
                        break;
                    }
                    out.push(pts[i]);
                    gone += d;
                    at = pts[i];
                }
                out
            };
            let mut run = reach_out(start, &mut (start.saturating_sub(2)..start).rev());
            run.reverse();
            run.extend_from_slice(&pts[start..k]);
            run.extend(reach_out(k - 1, &mut (k..(k + 2).min(pts.len()))));
            deepest = run.iter().map(|q| top(q[0]) - q[1]).fold(deepest, f64::max);
            // joined to the run before when they share an end, as they do on the same pass
            match runs.last_mut() {
                Some(prev) if prev.last().is_some_and(|e| (e[0] - run[0][0]).abs() < 1e-9 && (e[2] - run[0][2]).abs() < 1e-9) => prev.extend(run.into_iter().skip(1)),
                _ => runs.push(run),
            }
        }
    }
    if runs.is_empty() {
        p.note = Some("The model is round all over: there is nothing for free-form milling to do".into());
        return p;
    }
    if op.trochoidal {
        // ---- each pass as circles stepping along it, on the surface unrolled --------------------
        // where the tool's tip sits at any place along the part and any angle: lines along the
        // part half a millimetre of arc apart, read between
        let fine = super::Op { step_over: (0.5 / follow.diameter).clamp(0.02, 1.0), along_axis: true, ..follow.clone() };
        let mut lines: Vec<Vec<[f64; 2]>> = super::plan_rotary(&fine, &as_mill)
            .paths5
            .iter()
            .map(|path| {
                let mut v: Vec<[f64; 2]> = path.iter().map(|q| [q[0], q[2]]).collect();
                if v.first().zip(v.last()).is_some_and(|(a, b)| a[0] > b[0]) {
                    v.reverse();
                }
                v
            })
            .collect();
        lines.retain(|v| v.len() > 1);
        if !lines.is_empty() {
            let along = |v: &Vec<[f64; 2]>, z: f64| -> f64 {
                let k = v.partition_point(|q| q[0] < z).clamp(1, v.len() - 1);
                let (a, b) = (v[k - 1], v[k]);
                let t = if b[0] - a[0] > 1e-12 { ((z - a[0]) / (b[0] - a[0])).clamp(0.0, 1.0) } else { 0.0 };
                a[1] + (b[1] - a[1]) * t
            };
            let tip = |z: f64, c: f64| -> f64 {
                let at = c.rem_euclid(360.0) / 360.0 * lines.len() as f64;
                let k = (at.floor() as usize).min(lines.len() - 1);
                let t = at - k as f64;
                along(&lines[k], z) * (1.0 - t) + along(&lines[(k + 1) % lines.len()], z) * t
            };
            let round = 0.4 * op.width.max(0.1);
            let on = (op.width * op.loop_step.clamp(0.02, 0.9)).max(0.02);
            let back = -len.min(reachable) + tr;
            deepest = 0.0;
            for run in runs.iter_mut() {
                let mut out: Vec<[f64; 3]> = Vec::new();
                let mut due = 0.0;
                for w in run.windows(2) {
                    // how far it is from one point of the pass to the next, round the part and along it
                    let r0 = w[0][1].max(w[1][1]).max(2.0 * round);
                    let (dz, ds) = (w[1][0] - w[0][0], (w[1][2] - w[0][2]).to_radians() * r0);
                    let span = dz.hypot(ds);
                    if span < 1e-9 {
                        continue;
                    }
                    let heading = ds.atan2(dz);
                    while due <= span {
                        let t = due / span;
                        let (z0, c0) = (w[0][0] + dz * t, w[0][2] + (w[1][2] - w[0][2]) * t);
                        // begun at its back, where the circle before has cut
                        for n in 0..=12 {
                            let a = heading + std::f64::consts::PI + std::f64::consts::TAU * n as f64 / 12.0;
                            let (z, c) = ((z0 + round * a.cos()).clamp(back, 0.0), c0 + (round * a.sin() / r0).to_degrees());
                            let r = tip(z, c);
                            deepest = deepest.max(top(z) - r);
                            out.push([z, r, c]);
                        }
                        due += on;
                    }
                    due -= span;
                }
                if out.len() > 1 {
                    *run = out;
                }
            }
        }
    }
    // ---- down to the shape in layers, the last one the shape itself ---------------------------
    let layer = if op.cut_depth > 0.05 { op.cut_depth } else { deepest.max(0.1) };
    let levels = ((deepest / layer).ceil() as usize).max(1);
    let l = &mut p.live;
    l.push("G19".into());
    let mut c_now = f64::NAN;
    for n in 1..=levels {
        for run in &runs {
            // at this layer the tool goes no deeper than so far below the turned surface
            let at = |q: &[f64; 3]| if n == levels { q[1] } else { q[1].max(top(q[0]) - layer * n as f64) };
            if n < levels && run.iter().all(|q| at(q) >= top(q[0]) - 0.03) {
                continue;
            }
            let first = run[0];
            let mut line = format!("G0 X{} Y0.", num(2.0 * clear));
            if !((first[2] - c_now).abs() < 1e-9) {
                line.push_str(&format!(" C{}", num(first[2])));
            }
            l.push(line);
            l.push(format!("G0 Z{}", num(first[0])));
            l.push(format!("G0 X{}", num(2.0 * (top(first[0]) + 2.0))));
            l.push(format!("G1 X{} F{}", num(2.0 * at(&first)), plunge));
            let mut was = [first[0], at(&first), first[2]];
            let mut f = Some(&feed);
            for q in &run[1..] {
                let now = [q[0], at(q), q[2]];
                let mut line = String::from("G1");
                if (now[1] - was[1]).abs() > 5e-5 {
                    line.push_str(&format!(" X{}", num(2.0 * now[1])));
                }
                if (now[0] - was[0]).abs() > 5e-5 {
                    line.push_str(&format!(" Z{}", num(now[0])));
                }
                if (now[2] - was[2]).abs() > 5e-5 {
                    line.push_str(&format!(" C{}", num(now[2])));
                }
                if line.len() == 2 {
                    continue;
                }
                if let Some(v) = f.take() {
                    line.push_str(&format!(" F{}", v));
                }
                l.push(line);
                // (round the part, the distance is the arc at that radius)
                p.live_length += ((now[0] - was[0]).powi(2) + (now[1] - was[1]).powi(2) + ((now[2] - was[2]).to_radians() * now[1]).powi(2)).sqrt();
                was = now;
            }
            c_now = was[2];
            l.push(format!("G0 X{}", num(2.0 * clear)));
        }
    }
    l.push("G18".into());
    p
}

/// What else is holding the part while a toolpath runs.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Support {
    /// The tailstock is in: the diameter of the centre hole its centre sits in.
    pub tail: Option<f64>,
    /// A steady is on: where its rollers bear (Z) and how wide it is along the part.
    pub steady: Option<(f64, f64)>,
    /// Collisions avoided: how far back from the front face tools may go before they would be at the
    /// chuck's jaws.
    pub jaws: Option<f64>,
}

impl TurnJob {
    /// How the part is held when the toolpath at `index` runs: what the
    /// entries before it in the list have brought up or taken away.
    pub fn support_at(&self, index: usize) -> Support {
        let mut s = Support::default();
        let mut hole = 0.0;
        for op in self.ops.iter().take(index).filter(|o| o.enabled) {
            match op.kind {
                TurnKind::Centre | TurnKind::Drill => hole = op.width,
                TurnKind::TailIn => s.tail = Some(if hole > 0.0 { hole } else { 5.0 }),
                TurnKind::TailOut => s.tail = None,
                TurnKind::SteadyOn => s.steady = Some((op.at_z.min(0.0), op.width.max(1.0))),
                TurnKind::SteadyOff => s.steady = None,
                _ => {}
            }
        }
        s
    }

    /// Whether the face has a centre hole by the time the entry at `index` runs.
    pub fn centred_before(&self, index: usize) -> bool {
        self.ops.iter().take(index).any(|o| o.enabled && matches!(o.kind, TurnKind::Centre | TurnKind::Drill))
    }
}

pub fn plan(op: &TurnOp, job: &TurnJob) -> TurnPlan {
    plan_with(op, job, None)
}

/// Plan a toolpath. `g` is the drawing or model the job was made from, which
/// the toolpaths that follow a model's shape need.
pub fn plan_with(op: &TurnOp, job: &TurnJob, g: Option<&Geometry>) -> TurnPlan {
    plan_in(op, job, g, &Support::default())
}

/// Plan a toolpath, allowing for whatever else is holding the part.
pub fn plan_in(op: &TurnOp, job: &TurnJob, g: Option<&Geometry>, held: &Support) -> TurnPlan {
    let mut p = TurnPlan::default();
    if op.kind.is_support() {
        return p;
    }
    if job.profile.is_empty() {
        p.note = Some("There is no profile to turn: the drawing or model is empty".into());
        return p;
    }
    // ---- the tailstock is at the front of the part: nothing can work on the end of it ---------
    if held.tail.is_some() && matches!(op.kind, TurnKind::Face | TurnKind::Drill | TurnKind::Centre | TurnKind::BoreRough | TurnKind::BoreFinish | TurnKind::ThreadIn | TurnKind::EndDrill | TurnKind::Flats | TurnKind::PartOff | TurnKind::Tap | TurnKind::Ream | TurnKind::GrooveFace | TurnKind::GrooveIn | TurnKind::FaceSlot) {
        p.note = Some(if op.kind == TurnKind::PartOff { "Take the tailstock out before parting off: a part cut free between the chuck and the centre has nowhere to go".into() } else { "This works on the end of the part, where the tailstock is: do it before Tailstock in, or after Tailstock out".into() });
        return p;
    }
    // ---- a steady is on: nothing can pass it, so only what is in front of it can be reached ----
    let whole = job.length();
    let before_steady = held.steady.map_or(whole, |(z, w)| (-z - w / 2.0 - 2.0).min(whole));
    if held.steady.is_some() {
        let tr = op.width.max(0.0) / 2.0;
        let deepest = match op.kind {
            TurnKind::Thread => Some(-op.thread_to),
            TurnKind::CrossDrill => Some(-op.at_z + tr),
            TurnKind::Keyway => Some(-op.at_z.min(op.to_z) + tr),
            TurnKind::SideFlat | TurnKind::SidePocket => Some(-op.at_z.min(op.to_z)),
            TurnKind::PartOff => Some(whole + op.width),
            _ => None,
        };
        if before_steady <= 0.5 || deepest.is_some_and(|d| d > before_steady + 1e-9) {
            p.note = Some(if op.kind == TurnKind::PartOff { "The steady is between the tool and the back of the part: take it off before parting off".into() } else { "This is at or behind the steady, where a tool cannot get: move it, or take the steady off first".into() });
            return p;
        }
    }
    if op.kind == TurnKind::FreeForm {
        return plan_freeform(op, job, g, before_steady);
    }
    let bar = job.bar_radius();
    // with the tailstock in, tools come and go a millimetre in front of the face, between it
    // and the centre, and stay outside the centre's cone there; they clear its body on the way out
    let guard = held.tail.map(|hole| hole / 2.0 + 1.6);
    let clear_r = if held.tail.is_some() { (bar + 2.0).max(job.tail_body / 2.0 + 3.0) } else { bar + 2.0 };
    let front = if held.tail.is_some() { 1.0 } else { job.face_stock.max(0.0) + 2.0 };
    let reach = job.reach();
    let len = job.length();
    let far = (if op.length > 0.0 { op.length.min(len) } else { len }).min(before_steady).min(held.jaws.unwrap_or(f64::MAX).max(0.0));
    let stopped_short = held.steady.is_some() && before_steady < (if op.length > 0.0 { op.length.min(len) } else { len }) - 1e-9;
    let at = |k: usize| -(k as f64) * CELL;
    let go = |p: &mut TurnPlan, z: f64, r: f64, rapid: bool| p.steps.push(Step { z, r, rapid });
    match op.kind {
        TurnKind::Face => {
            // down the front of the bar to just past centre, a slice at a time until Z0
            let slices = ((job.face_stock.max(0.0) / op.cut_depth.max(0.05)).ceil() as usize).max(1);
            for k in 1..=slices {
                let z = job.face_stock.max(0.0) * (1.0 - k as f64 / slices as f64);
                go(&mut p, z, clear_r, true);
                go(&mut p, z, -0.8, false);
                go(&mut p, z + 1.0, -0.8, true);
            }
            go(&mut p, front, clear_r, true);
        }
        TurnKind::Rough => {
            let depth = op.cut_depth.max(0.05);
            let (lx, lz) = (op.leave_x.max(0.0), op.leave_z.max(0.0));
            let lowest = reach.iter().take((far / CELL) as usize + 1).copied().fold(f32::MAX, f32::min) as f64 + lx;
            // (the tailstock's centre is in the way of anything smaller than this at the face)
            let lowest = guard.map_or(lowest, |gd| lowest.max(gd));
            let mut r = bar - depth;
            let mut any = false;
            loop {
                let r_cut = r.max(lowest);
                // along from the front until the part, with what is to be left on it, is in the way
                let stop = (0..reach.len()).find(|k| reach[*k] as f64 + lx > r_cut + 1e-9 || at(*k) < -far + 1e-9);
                let z_end = match stop {
                    Some(0) => 0.0 + lz,
                    Some(k) if at(k) < -far + 1e-9 => -far,
                    Some(k) => at(k) + lz,
                    None => -far,
                };
                if z_end < front - 0.5 {
                    go(&mut p, front, r_cut, true);
                    go(&mut p, z_end, r_cut, false);
                    // out at 45 degrees, then back
                    go(&mut p, z_end + 0.5, r_cut + 0.5, false);
                    go(&mut p, front, r_cut + 0.5, true);
                    any = true;
                }
                if r <= lowest + 1e-9 {
                    break;
                }
                r -= depth;
            }
            go(&mut p, front, clear_r, true);
            if !any {
                p.steps.clear();
                p.note = Some("The bar is no bigger than the part: there is nothing to rough".into());
            } else if stopped_short {
                p.note = Some(format!("Stops {} mm along, short of the steady", num(far).trim_end_matches('.')));
            }
        }
        TurnKind::Finish => {
            // from the centre line, across the front face, then along the profile to its end
            let last = ((far / CELL) as usize).clamp(1, reach.len());
            let surface: Vec<f64> = reach[..last].iter().map(|r| *r as f64).collect();
            let nose = op.nose.max(0.0);
            let line = if op.comp == NoseComp::Computed && nose > 0.01 {
                // where the middle of the nose goes; the point the program moves is the
                // imagined sharp corner of the tool, a nose radius towards the chuck and the centre line
                // (as far as puts the tool's corner at the end of the part)
                let centres = nose_centres(&trace(&surface, 0.0, true), nose, true, surface.len());
                trace(&centres, nose, false).into_iter().map(|q| [q[0] - nose, q[1] - nose]).collect::<Vec<_>>()
            } else {
                trace(&surface, 0.0, true)
            };
            if op.comp == NoseComp::Control {
                p.comp = Some("G42");
            }
            match guard {
                Some(gd) => {
                    // the centre is in the middle of the face: start outside it
                    let Some(k) = line.iter().position(|q| q[1] >= gd) else {
                        p.note = Some("The tailstock's centre covers all of this profile".into());
                        return p;
                    };
                    go(&mut p, front, line[k][1].max(gd), true);
                    go(&mut p, line[k][0].min(0.0), line[k][1].max(gd), false);
                    for q in &line[k + 1..] {
                        go(&mut p, q[0], q[1], false);
                    }
                }
                None => {
                    go(&mut p, front, -0.4 - nose.min(2.0), true);
                    go(&mut p, 0.0, -0.4 - nose.min(2.0), false);
                    for q in &line {
                        go(&mut p, q[0], q[1], false);
                    }
                }
            }
            if stopped_short {
                p.note = Some(format!("Stops {} mm along, short of the steady", num(far).trim_end_matches('.')));
            }
            let end = line.last().copied().unwrap_or([0.0, 0.0]);
            // off the part square to it, then away
            go(&mut p, end[0], (end[1] + 1.0).max(bar + 0.5), false);
            go(&mut p, front, clear_r, true);
        }
        TurnKind::Groove => {
            let w = op.width.max(0.2);
            let cells = ((w / CELL).round() as usize).max(1);
            // wherever the profile is below what a turning tool reaches: grooves and undercuts
            let last = ((far / CELL) as usize).min(reach.len());
            let mut k = 0;
            let mut found = false;
            while k < last {
                if (reach[k] - job.profile[k]) as f64 <= 0.02 {
                    k += 1;
                    continue;
                }
                let start = k;
                while k < last && (reach[k] - job.profile[k]) as f64 > 0.02 {
                    k += 1;
                }
                let end = k; // one past
                // (a wall drawn exactly on a station boundary can cost a station at each end)
                if end - start + 2 < cells {
                    p.note = Some(format!("A groove {:.2} mm wide is narrower than the {:.2} mm blade and is left", (end - start) as f64 * CELL, w));
                    continue;
                }
                found = true;
                let cells = cells.min(end - start);
                let top = reach[start] as f64 + 1.0;
                // the blade's left edge is its Z; it covers `cells` stations towards the front.
                // Plunge after plunge from the chuck side of the groove to the front side.
                let mut left = end - 1;
                loop {
                    let right = (left + 1).saturating_sub(cells).max(start);
                    let left_edge = right + cells - 1;
                    let floor = job.profile[right..=left_edge.min(job.profile.len() - 1)].iter().copied().fold(0.0f32, f32::max) as f64;
                    let z = at(left_edge + 1);
                    go(&mut p, z, top, true);
                    go(&mut p, z, floor, false);
                    go(&mut p, z, top, true);
                    if right == start {
                        break;
                    }
                    left = left_edge.saturating_sub((cells * 4 / 5).max(1)).max(start + cells - 1);
                }
            }
            if !found {
                p.steps.clear();
                if p.note.is_none() {
                    p.note = Some("The profile has no grooves or undercuts".into());
                }
            } else {
                go(&mut p, front, clear_r, true);
            }
        }
        TurnKind::Thread => {
            let pitch = op.pitch.max(0.05);
            let (from, to) = (op.thread_from.min(0.0), op.thread_to.min(op.thread_from - pitch));
            if -to > len + 1e-6 {
                p.note = Some("The thread runs past the end of the part".into());
                return p;
            }
            // on the diameter the part has there; a 60 degree thread is 0.6134 of its pitch deep
            let major = job.radius((from + to) / 2.0);
            let deep = 0.6134 * pitch;
            let n = op.passes.clamp(1, 40) as usize;
            // each pass takes the same area of chip: depths go as the square root
            let passes: Vec<f64> = (1..=n).map(|k| major - deep * (k as f64 / n as f64).sqrt()).collect();
            let starts = op.starts.clamp(1, 12);
            let lead = pitch * starts as f64;
            p.steps.push(Step { z: from + 2.0 * lead + 1.0, r: major + 2.0, rapid: true });
            p.thread = Some((passes, to, lead));
            // each start begins a pitch further along; a tapered thread is smaller at the front
            p.thread_starts = (0..starts).map(|k| from + 2.0 * lead + 1.0 + k as f64 * pitch).collect();
            p.thread_taper = -op.taper.clamp(0.0, 30.0).to_radians().tan();
        }
        TurnKind::GrooveIn => {
            let w = op.width.max(0.2);
            let (hi, lo) = (op.at_z.min(0.0).max(op.to_z.min(0.0)), op.at_z.min(0.0).min(op.to_z.min(0.0)));
            if -lo > len + 1e-6 {
                p.note = Some("The groove is past the end of the part".into());
                return p;
            }
            // the bore it is cut in: what a bar reaches from the front, over the groove's width
            let inside = job.bore_reach();
            let bore = (((-hi / CELL) as usize)..=((-lo / CELL) as usize)).filter_map(|k| inside.get(k)).map(|r| *r as f64).fold(f64::MAX, f64::min);
            if bore == f64::MAX || bore <= 0.5 {
                p.note = Some("There is no bore there to groove: drill or bore it first".into());
                return p;
            }
            if hi - lo < w - 1e-6 {
                p.note = Some(format!("A groove {:.2} mm wide is narrower than the {:.2} mm blade", hi - lo, w));
                return p;
            }
            let (floor, clear) = (bore + op.depth.max(0.05), (bore - 1.0).max(0.0));
            go(&mut p, front, clear, true);
            // the blade's left edge is its Z: plunge after plunge outwards, from the chuck end to the front
            let mut z = lo;
            loop {
                go(&mut p, z, clear, true);
                go(&mut p, z, floor, false);
                go(&mut p, z, clear, true);
                if z >= hi - w - 1e-9 {
                    break;
                }
                z = (z + 0.8 * w).min(hi - w);
            }
            go(&mut p, front, clear, true);
            go(&mut p, front, clear_r, true);
        }
        TurnKind::GrooveFace => {
            let w = op.width.max(0.2);
            let inner = (op.circle / 2.0).max(0.0);
            let outer = inner + op.span.max(w);
            if outer > job.radius(-0.01) + 1e-6 {
                p.note = Some(format!("A groove out to {} mm diameter does not fit on the {} mm face", num(outer * 2.0).trim_end_matches('.'), num(job.radius(-0.01) * 2.0).trim_end_matches('.')));
                return p;
            }
            let depth = op.depth.max(0.05);
            // the blade's inner edge is its X: plunge after plunge into the face, working outwards
            let mut r = inner;
            loop {
                go(&mut p, front, r, true);
                go(&mut p, -depth, r, false);
                go(&mut p, front, r, true);
                if r >= outer - w - 1e-9 {
                    break;
                }
                r = (r + 0.8 * w).min(outer - w);
            }
            go(&mut p, front, clear_r, true);
        }
        TurnKind::Tap => {
            // in step with the spindle: the feed a turn is the pitch, and the control reverses out
            let depth = op.depth.max(0.1);
            go(&mut p, front, 0.0, true);
            p.lines = vec![format!("G84 Z{} R{} F{}", num(-depth), num(front), num(op.pitch.max(0.05))), "G80".into()];
        }
        TurnKind::Ream => {
            let depth = op.depth.max(0.1);
            go(&mut p, front, 0.0, true);
            go(&mut p, -depth, 0.0, false);
            go(&mut p, front, 0.0, false);
            go(&mut p, front, clear_r, true);
        }
        TurnKind::Knurl => {
            let (hi, lo) = (op.at_z.min(0.0).max(op.to_z.min(0.0)), op.at_z.min(0.0).min(op.to_z.min(0.0)));
            if -lo > len + 1e-6 {
                p.note = Some("The knurl runs past the end of the part".into());
                return p;
            }
            // pressed in at the front end of the stretch, then fed along it
            let r = job.radius((hi + lo) / 2.0);
            let down = r - op.depth.clamp(0.02, 3.0);
            go(&mut p, front, clear_r, true);
            go(&mut p, hi, clear_r, true);
            go(&mut p, hi, r + 1.0, true);
            go(&mut p, hi, down, false);
            go(&mut p, lo, down, false);
            go(&mut p, lo, clear_r, false);
            go(&mut p, front, clear_r, true);
        }
        TurnKind::SubPickup | TurnKind::SubReturn | TurnKind::MainSpindle | TurnKind::BarFeed | TurnKind::CatcherOut | TurnKind::CatcherIn | TurnKind::Probe | TurnKind::ToolSet => {}
        TurnKind::Centre | TurnKind::TailIn | TurnKind::TailOut | TurnKind::SteadyOn | TurnKind::SteadyOff | TurnKind::Drill => {
            let depth = op.depth.max(0.1);
            go(&mut p, front, 0.0, true);
            let mut z = 0.0f64.max(job.face_stock);
            let step = if op.peck > 0.01 { op.peck } else { depth + z };
            let mut first = true;
            while z > -depth + 1e-9 {
                let next = (z - step).max(-depth);
                if !first {
                    go(&mut p, z + 0.5, 0.0, true);
                }
                go(&mut p, next, 0.0, false);
                go(&mut p, front, 0.0, true);
                z = next;
                first = false;
            }
            go(&mut p, front, clear_r, true);
        }
        TurnKind::BoreRough | TurnKind::BoreFinish => {
            let inside = job.bore_reach();
            let hole = (op.hole / 2.0).max(0.0);
            let last = ((far / CELL) as usize).min(inside.len());
            // only what is bigger than the hole already there is this tool's to cut
            let open = inside.first().copied().unwrap_or(0.0) as f64;
            if open <= hole + 0.01 {
                p.note = Some(if open <= 0.0 { "The part has no bore at its front face".into() } else { format!("The bore is no bigger than the {} mm hole already there", num(op.hole).trim_end_matches('.')) });
                return p;
            }
            if op.kind == TurnKind::BoreRough {
                let depth = op.cut_depth.max(0.05);
                let (lx, lz) = (op.leave_x.max(0.0), op.leave_z.max(0.0));
                let top = open - lx;
                let mut r = hole + depth;
                loop {
                    let r_cut = r.min(top);
                    if r_cut <= hole + 1e-9 {
                        break;
                    }
                    // in from the front until the bore, less what is to be left, is smaller than this
                    let stop = (0..last).find(|k| (inside[*k] as f64) - lx < r_cut - 1e-9);
                    let z_end = stop.map_or(-far, |k| at(k) + lz);
                    if z_end < front - 0.5 {
                        go(&mut p, front, r_cut, true);
                        go(&mut p, z_end, r_cut, false);
                        // away from the wall towards the middle, then out
                        go(&mut p, z_end + 0.5, (r_cut - 0.5).max(0.0), false);
                        go(&mut p, front, (r_cut - 0.5).max(0.0), true);
                    }
                    if r >= top - 1e-9 {
                        break;
                    }
                    r += depth;
                }
            } else {
                // along the bore from its mouth, in down each shoulder, as far as the hole already there
                let end = (0..last).find(|k| inside[*k] as f64 <= hole + 0.01).unwrap_or(last);
                let nose = op.nose.max(0.0);
                let computed = op.comp == NoseComp::Computed && nose > 0.01;
                let mut line = if computed {
                    // the wall at the bottom of the bore is there for the nose to come up against
                    let mut surface: Vec<f64> = inside[..end].iter().map(|r| *r as f64).collect();
                    let wall = end < last;
                    if wall {
                        surface.extend(std::iter::repeat_n(hole, ((nose / CELL).ceil() as usize + 2).min(last - end)));
                    }
                    // as far as the nose touching the wall, or the end of a bore that goes right through
                    let centres = nose_centres(&trace(&surface, 0.0, false), nose, false, end.max(1));
                    let mut line: Vec<[f64; 2]> = trace(&centres, nose, false).into_iter().map(|q| [q[0] - nose, q[1] + nose]).collect();
                    if wall {
                        // and in down the wall, the nose's side on it, to the hole
                        let z = -(end as f64) * CELL;
                        line.push([z, hole + nose]);
                    }
                    line
                } else {
                    let surface: Vec<f64> = inside[..end].iter().map(|r| *r as f64).collect();
                    let mut line = trace(&surface, 0.0, false);
                    if end < last {
                        if let Some(prev) = line.last().copied() {
                            line.push([prev[0], hole]);
                        }
                    }
                    line
                };
                line.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-9 && (a[1] - b[1]).abs() < 1e-9);
                if op.comp == NoseComp::Control {
                    p.comp = Some("G41");
                }
                let Some(first) = line.first().copied() else { return p };
                go(&mut p, front, first[1], true);
                for q in &line {
                    go(&mut p, q[0], q[1], false);
                }
                let end = line.last().copied().unwrap_or(first);
                go(&mut p, end[0] + 0.3 + nose, (end[1] - 0.3 - nose).max(0.0), false);
                go(&mut p, front, (end[1] - 0.3 - nose).max(0.0), true);
            }
            if p.steps.is_empty() {
                p.note = Some("There is nothing for the boring bar to cut".into());
            }
        }
        TurnKind::ThreadIn => {
            let pitch = op.pitch.max(0.05);
            let (from, to) = (op.thread_from.min(0.0), op.thread_to.min(op.thread_from - pitch));
            if -to > len + 1e-6 {
                p.note = Some("The thread runs past the end of the part".into());
                return p;
            }
            // cut outwards from the bore, which is the thread's small diameter
            let minor = job.bore_radius((from + to) / 2.0);
            if minor <= 0.5 {
                p.note = Some("There is no bore there to thread".into());
                return p;
            }
            let deep = 0.6134 * pitch;
            let n = op.passes.clamp(1, 40) as usize;
            let passes: Vec<f64> = (1..=n).map(|k| minor + deep * (k as f64 / n as f64).sqrt()).collect();
            let starts = op.starts.clamp(1, 12);
            let lead = pitch * starts as f64;
            p.steps.push(Step { z: from + 2.0 * lead + 1.0, r: (minor - 1.0).max(0.0), rapid: true });
            p.thread = Some((passes, to, lead));
            // (an inside taper is bigger at the front)
            p.thread_starts = (0..starts).map(|k| from + 2.0 * lead + 1.0 + k as f64 * pitch).collect();
            p.thread_taper = op.taper.clamp(0.0, 30.0).to_radians().tan();
        }
        TurnKind::FreeForm => {}
        TurnKind::CrossDrill | TurnKind::EndDrill | TurnKind::Flats | TurnKind::Keyway | TurnKind::SideFlat | TurnKind::SidePocket | TurnKind::FaceSlot => {
            let tr = op.width.max(0.1) / 2.0;
            let count = op.count.clamp(1, 72) as usize;
            let feed = num(op.feed_min.max(1.0));
            let plunge = num((op.feed_min * 0.5).max(1.0));
            let angles: Vec<f64> = (0..count).map(|k| (op.angle + 360.0 * k as f64 / count as f64).rem_euclid(360.0)).collect();
            let peck = if op.peck > 0.01 { format!(" Q{}", num(op.peck)) } else { String::new() };
            let l = &mut p.live;
            match op.kind {
                TurnKind::CrossDrill => {
                    let z = op.at_z.min(0.0);
                    if -z > len {
                        p.note = Some("The cross hole is past the end of the part".into());
                        return p;
                    }
                    // from the diameter the part has there, as widely as the drill reaches
                    let rs = [z - tr, z, z + tr].iter().map(|q| job.radius(q.min(0.0))).fold(0.0, f64::max);
                    let depth = op.depth.max(0.1);
                    // off the centre line the surface is nearer the middle: the hole starts there
                    if op.y_off.abs() + tr >= rs {
                        p.note = Some(format!("A hole {} mm off centre misses the {} mm diameter there", num(op.y_off.abs()).trim_end_matches('.'), num(rs * 2.0).trim_end_matches('.')));
                        return p;
                    }
                    let top = (rs * rs - op.y_off * op.y_off).sqrt();
                    l.push("G19".into());
                    l.push(format!("G0 X{} Y{} C{}", num(2.0 * (rs + 5.0)), num(op.y_off), num(angles[0])));
                    l.push(format!("G0 Z{}", num(z)));
                    l.push(format!("G0 X{}", num(2.0 * (top + 5.0))));
                    // tapped, the tool turns in step with the feed: so far a minute for each turn's pitch
                    if op.tap {
                        l.push(format!("G88 X{} R-3. F{}", num(2.0 * (top - depth)), num(op.rpm.max(1.0) * op.pitch.max(0.05))));
                    } else {
                        l.push(format!("G87 X{} R-3.{} F{}", num(2.0 * (top - depth)), peck, feed));
                    }
                    for a in &angles[1..] {
                        l.push(format!("C{}", num(*a)));
                    }
                    l.push("G80".into());
                    l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                    if op.y_off.abs() > 1e-9 {
                        l.push("G0 Y0.".into());
                    }
                    l.push("G18".into());
                    p.live_length = depth * count as f64;
                }
                TurnKind::SideFlat | TurnKind::SidePocket => {
                    let (z1, z2) = (op.at_z.min(0.0), op.to_z.min(0.0));
                    let (hi, lo) = (z1.max(z2), z1.min(z2));
                    if -lo > len + 1e-6 {
                        p.note = Some("This runs past the end of the part".into());
                        return p;
                    }
                    // the diameter being cut into, over that stretch of the part
                    let rs = (((-hi / CELL) as usize)..=((-lo / CELL) as usize).min(job.profile.len() - 1)).map(|k| job.profile[k] as f64).fold(0.0, f64::max);
                    let step = (op.width * 0.6).max(0.1);
                    let cut = op.cut_depth.max(0.05);
                    l.push("G19".into());
                    if op.kind == TurnKind::SideFlat {
                        // each flat a plane this far from the centre, cut with the end of the tool
                        let d = op.across.max(0.2) / 2.0;
                        if d >= rs - 1e-6 {
                            p.note = Some(format!("Flats {} mm across are no smaller than the {} mm diameter there", num(d * 2.0).trim_end_matches('.'), num(rs * 2.0).trim_end_matches('.')));
                            return p;
                        }
                        // the middle of the tool keeps its radius inside each end of the flat, so the
                        // ends come out square; at the front face it runs off the end instead
                        let (za, zb) = (if hi >= -1e-9 { tr + 1.0 } else { hi - tr }, lo + tr);
                        if zb > za + 1e-9 {
                            p.note = Some(format!("A flat {} mm long is shorter than the {} mm tool is wide", num(hi - lo).trim_end_matches('.'), num(op.width).trim_end_matches('.')));
                            return p;
                        }
                        let passes = (((za - zb) / step).ceil() as usize).max(1);
                        let levels = (((rs - d) / cut).ceil() as usize).max(1);
                        // trochoidal: lanes of circles across the part, coming in from the open at one
                        // side and leaving at the other, then straight along both ends to square them
                        let lanes = (((za - zb) / (1.8 * tr)).ceil() as usize).max(1);
                        let round = (za - zb) / 2.0 / lanes as f64;
                        if op.trochoidal && round >= 0.05 {
                            let on = (op.width * op.loop_step.clamp(0.02, 0.9)).max(0.02);
                            let lane_z = |i: usize| za - round - 2.0 * round * i as f64;
                            for deg in &angles {
                                // (each level begins on the side the last one ended, never back across the cut)
                                let mut side = -1.0;
                                for k in 1..=levels {
                                    let x = rs - (rs - d) * k as f64 / levels as f64;
                                    // far enough across that every circle begins and ends clear of the part
                                    let across = (rs * rs - x * x).max(0.0).sqrt() + tr + 2.0 + round;
                                    if k == 1 {
                                        l.push(format!("G0 X{} Y{} C{}", num(2.0 * (rs + 5.0)), num(side * across), num(*deg)));
                                    } else {
                                        l.push(format!("G0 Y{}", num(side * across)));
                                    }
                                    l.push(format!("G0 Z{}", num(lane_z(0) + round)));
                                    l.push(format!("G1 X{} F{}", num(2.0 * x), plunge));
                                    for i in 0..lanes {
                                        if i > 0 {
                                            l.push(format!("G1 Z{} F{}", num(lane_z(i) + round), feed));
                                        }
                                        p.live_length += live_circles_across(l, lane_z(i), side * across, -side * across, round, on, &feed);
                                        side = -side;
                                    }
                                    l.push(format!("G1 Z{} F{}", num(za), feed));
                                    l.push(format!("G1 Y{}", num(-side * across)));
                                    l.push(format!("G1 Z{}", num(zb)));
                                    l.push(format!("G1 Y{}", num(side * across)));
                                    p.live_length += 4.0 * across;
                                }
                                l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                            }
                            l.push("G0 Y0.".into());
                            l.push("G18".into());
                            return p;
                        }
                        for deg in &angles {
                            let mut first = true;
                            let mut side = -1.0;
                            for k in 1..=levels {
                                let x = rs - (rs - d) * k as f64 / levels as f64;
                                // far enough across that the tool is clear of the part at each end of a pass
                                let across = (rs * rs - x * x).max(0.0).sqrt() + tr + 2.0;
                                for n in 0..=passes {
                                    let z = za - (za - zb) * n as f64 / passes as f64;
                                    if first {
                                        l.push(format!("G0 X{} Y{} C{}", num(2.0 * (rs + 5.0)), num(side * across), num(*deg)));
                                        l.push(format!("G0 Z{}", num(z)));
                                        first = false;
                                    } else if n == 0 {
                                        // out to this level's width, then back to the start of the flat, all in the clear
                                        l.push(format!("G0 Y{}", num(side * across)));
                                        l.push(format!("G0 Z{}", num(z)));
                                    } else {
                                        l.push(format!("G1 Z{} F{}", num(z), feed));
                                    }
                                    if n == 0 {
                                        l.push(format!("G1 X{} F{}", num(2.0 * x), plunge));
                                    }
                                    side = -side;
                                    l.push(format!("G1 Y{} F{}", num(side * across), feed));
                                    p.live_length += 2.0 * across;
                                }
                            }
                            l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                        }
                    } else {
                        // a pocket: its floor this far below the top of the diameter, its sides
                        // square to the tool, as long and as wide as given
                        let depth = op.depth.max(0.05);
                        let (half_w, half_l) = (op.span / 2.0 - tr, (hi - lo) / 2.0 - tr);
                        if half_w < -1e-9 || half_l < -1e-9 {
                            p.note = Some(format!("The pocket is smaller than the {} mm tool", num(op.width).trim_end_matches('.')));
                            return p;
                        }
                        if op.span / 2.0 >= rs {
                            p.note = Some("The pocket is wider than the part: use Side flats".into());
                            return p;
                        }
                        let (half_w, half_l) = (half_w.max(0.0), half_l.max(0.0));
                        let mid = (hi + lo) / 2.0;
                        let levels = ((depth / cut).ceil() as usize).max(1);
                        let rows = ((2.0 * half_w / step).ceil() as usize).max(1);
                        // trochoidal: lanes of circles side by side, each circle a thin crescent on from the last
                        let lanes = ((half_w / (0.9 * tr)).ceil() as usize).max(1);
                        let round = (half_w / lanes as f64).min(half_l);
                        if op.trochoidal && round >= 0.05 {
                            let on = (op.width * op.loop_step.clamp(0.02, 0.9)).max(0.02);
                            // (lanes as wide as the circles that fit the pocket's length)
                            let lanes = ((half_w / round).ceil() as usize).max(1);
                            let lane_y = |i: usize| if lanes == 1 { 0.0 } else { -half_w + round + (2.0 * half_w - 2.0 * round) * i as f64 / (lanes - 1) as f64 };
                            let (near, far) = (mid + half_l - round, mid - half_l + round);
                            for deg in &angles {
                                l.push(format!("G0 X{} Y{} C{}", num(2.0 * (rs + 5.0)), num(lane_y(0) - round), num(*deg)));
                                l.push(format!("G0 Z{}", num(near)));
                                l.push(format!("G0 X{}", num(2.0 * (rs + 1.0))));
                                l.push(format!("G1 X{} F{}", num(2.0 * rs), plunge));
                                for k in 1..=levels {
                                    let (above, x) = (rs - depth * (k - 1) as f64 / levels as f64, rs - depth * k as f64 / levels as f64);
                                    if k > 1 {
                                        // back across the floor just cut to where the spiral begins
                                        l.push(format!("G1 Y{} Z{} F{}", num(lane_y(0) - round), num(near), feed));
                                    }
                                    p.live_length += live_spiral(l, lane_y(0), near, round, above, x, &plunge);
                                    for i in 0..lanes {
                                        let (from, to) = if i % 2 == 0 { (near, far) } else { (far, near) };
                                        if i > 0 {
                                            l.push(format!("G1 Y{} F{}", num(lane_y(i) - round), feed));
                                        }
                                        p.live_length += live_circles(l, lane_y(i), from, to, round, on, &feed);
                                    }
                                    // once round the walls, which also squares up the corners
                                    for (y, z) in [(-half_w, mid + half_l), (half_w, mid + half_l), (half_w, mid - half_l), (-half_w, mid - half_l), (-half_w, mid + half_l)] {
                                        l.push(format!("G1 Y{} Z{}", num(y), num(z)));
                                    }
                                    p.live_length += 4.0 * (half_w + half_l);
                                }
                                l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                            }
                            l.push("G0 Y0.".into());
                            l.push("G18".into());
                            return p;
                        }
                        for deg in &angles {
                            l.push(format!("G0 X{} Y{} C{}", num(2.0 * (rs + 5.0)), num(-half_w), num(*deg)));
                            l.push(format!("G0 Z{}", num(mid + half_l)));
                            l.push(format!("G0 X{}", num(2.0 * (rs + 1.0))));
                            for k in 1..=levels {
                                let x = rs - depth * k as f64 / levels as f64;
                                l.push(format!("G1 X{} F{}", num(2.0 * x), plunge));
                                // to and fro along the part, stepping across it
                                let mut end = -1.0;
                                for r in 0..=rows {
                                    let y = -half_w + 2.0 * half_w * r as f64 / rows as f64;
                                    if r > 0 {
                                        l.push(format!("G1 Y{} F{}", num(y), feed));
                                    }
                                    l.push(format!("G1 Z{} F{}", num(mid + end * half_l), feed));
                                    end = -end;
                                    p.live_length += 2.0 * half_l;
                                }
                                // once round the outside to leave the walls clean, ending where it began
                                for (y, z) in [(half_w, mid + half_l), (half_w, mid - half_l), (-half_w, mid - half_l), (-half_w, mid + half_l)] {
                                    l.push(format!("G1 Y{} Z{}", num(y), num(z)));
                                }
                                p.live_length += 4.0 * (half_w + half_l);
                            }
                            l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                        }
                    }
                    l.push("G0 Y0.".into());
                    l.push("G18".into());
                }
                TurnKind::FaceSlot => {
                    // a slot round a circle on the face, through so many degrees: all the way round is a ring
                    let face = job.radius(-0.01);
                    let round = (op.circle / 2.0).max(0.05);
                    if round + tr > face + 1e-6 {
                        p.note = Some(format!("A slot on a {} mm circle does not fit on the {} mm face", num(op.circle).trim_end_matches('.'), num(face * 2.0).trim_end_matches('.')));
                        return p;
                    }
                    let depth = op.depth.max(0.05);
                    let levels = ((depth / op.cut_depth.max(0.05)).ceil() as usize).max(1);
                    let whole = op.sweep.abs() >= 360.0 - 1e-9;
                    let place = |deg: f64| (round * deg.to_radians().cos(), round * deg.to_radians().sin());
                    l.push("G17 G112".into());
                    for deg in &angles {
                        let (a, b) = (place(*deg), place(*deg + op.sweep));
                        l.push(format!("G0 X{} Y{} Z2.", num(a.0), num(a.1)));
                        for k in 1..=levels {
                            l.push(format!("G1 Z{} F{}", num(-depth * k as f64 / levels as f64), plunge));
                            // out along the slot at one level, back along it at the next
                            let (from, to) = if whole || k % 2 == 1 { (a, b) } else { (b, a) };
                            let ccw = (op.sweep >= 0.0) == (whole || k % 2 == 1);
                            let to = if whole { a } else { to };
                            l.push(format!("{} X{} Y{} I{} J{} F{}", if ccw { "G3" } else { "G2" }, num(to.0), num(to.1), num(-from.0), num(-from.1), feed));
                            p.live_length += round * op.sweep.abs().min(360.0).to_radians();
                        }
                        l.push("G0 Z5.".into());
                    }
                    l.push("G113".into());
                    l.push("G18".into());
                }
                TurnKind::EndDrill => {
                    let face = job.radius(-0.01);
                    if op.circle / 2.0 + tr > face + 1e-6 {
                        p.note = Some(format!("Holes on a {} mm circle do not fit on the {} mm face", num(op.circle).trim_end_matches('.'), num(face * 2.0).trim_end_matches('.')));
                        return p;
                    }
                    let depth = op.depth.max(0.1);
                    l.push(format!("G0 X{} Y0. Z5. C{}", num(op.circle.max(0.0)), num(angles[0])));
                    if op.tap {
                        l.push(format!("G84 Z{} R-3. F{}", num(-depth), num(op.rpm.max(1.0) * op.pitch.max(0.05))));
                    } else {
                        l.push(format!("G83 Z{} R-3.{} F{}", num(-depth), peck, feed));
                    }
                    for a in &angles[1..] {
                        l.push(format!("C{}", num(*a)));
                    }
                    l.push("G80".into());
                    p.live_length = depth * count as f64;
                }
                TurnKind::Flats => {
                    // how far each flat is from the centre, and the size of what it is cut from
                    let a = op.across.max(0.2) / 2.0;
                    let depth = op.depth.max(0.1).min(len);
                    let around = (0..=((depth / CELL) as usize).min(job.profile.len() - 1)).map(|k| job.profile[k] as f64).fold(0.0, f64::max);
                    if a >= around - 1e-6 {
                        p.note = Some(format!("Flats {} mm across are no smaller than the {} mm diameter there", num(a * 2.0).trim_end_matches('.'), num(around * 2.0).trim_end_matches('.')));
                        return p;
                    }
                    let levels = ((depth / op.cut_depth.max(0.1)).ceil() as usize).max(1);
                    // the middle of the cutter runs its radius outside the flats
                    let off = a + tr;
                    let pt = |r: f64, deg: f64| -> (f64, f64) {
                        let t = deg.to_radians();
                        (r * t.cos(), r * t.sin())
                    };
                    l.push("G17 G112".into());
                    let round = 0.4 * op.width.max(0.1);
                    if op.trochoidal {
                        // circles stepping along just outside each flat, then straight along it
                        let on = (op.width * op.loop_step.clamp(0.02, 0.9)).max(0.02);
                        if count >= 3 {
                            let step = 360.0 / count as f64;
                            let first = op.angle + step / 2.0;
                            let (inner, outer) = (off / (std::f64::consts::PI / count as f64).cos(), (off + round) / (std::f64::consts::PI / count as f64).cos());
                            let (sx, sy) = pt(outer.max(around + tr) + round + 2.0, first);
                            let ring: Vec<(f64, f64)> = (0..=count).map(|c| pt(outer, first + step * c as f64)).collect();
                            l.push(format!("G0 X{} Y{} Z2.", num(sx), num(sy)));
                            for k in 1..=levels {
                                l.push(format!("G1 Z{} F{}", num(-depth * k as f64 / levels as f64), plunge));
                                // to the back of the first circle
                                let (ux, uy) = (ring[1].0 - ring[0].0, ring[1].1 - ring[0].1);
                                let n = ux.hypot(uy).max(1e-9);
                                l.push(format!("G1 X{} Y{} F{}", num(ring[0].0 - round * ux / n), num(ring[0].1 - round * uy / n), feed));
                                p.live_length += live_circles_end(l, &ring, round, on, &feed);
                                for c in 0..=count {
                                    let (x, y) = pt(inner, first + step * c as f64);
                                    l.push(format!("G1 X{} Y{}", num(x), num(y)));
                                }
                                l.push(format!("G1 X{} Y{}", num(sx), num(sy)));
                                p.live_length += count as f64 * 2.0 * inner * (std::f64::consts::PI / count as f64).sin();
                            }
                            l.push("G0 Z5.".into());
                        } else {
                            let half = (around * around - a * a).max(0.0).sqrt() + tr + 2.0 + round;
                            for deg in &angles {
                                let t = deg.to_radians();
                                let (nx, ny) = (t.cos(), t.sin());
                                let at = |out: f64, along: f64| (out * nx + along * ny, out * ny - along * nx);
                                let (c0, c1) = (at(off + round, half), at(off + round, -half));
                                let back = at(off + round, half + round);
                                l.push(format!("G0 X{} Y{} Z2.", num(back.0), num(back.1)));
                                for k in 1..=levels {
                                    l.push(format!("G1 Z{} F{}", num(-depth * k as f64 / levels as f64), plunge));
                                    p.live_length += live_circles_end(l, &[c0, c1], round, on, &feed);
                                    // out to the flat's own line, back along it, and round to the start
                                    for q in [at(off, -half), at(off, half), back] {
                                        l.push(format!("G1 X{} Y{}", num(q.0), num(q.1)));
                                    }
                                    p.live_length += 2.0 * half;
                                }
                                l.push("G0 Z5.".into());
                            }
                        }
                        l.push("G113".into());
                        l.push("G18".into());
                        return p;
                    }
                    if count >= 3 {
                        // a polygon: round its corners in turn, coming in from outside one of them
                        let corner = off / (std::f64::consts::PI / count as f64).cos();
                        let step = 360.0 / count as f64;
                        let first = op.angle + step / 2.0;
                        let (sx, sy) = pt(corner.max(around + tr) + 2.0, first);
                        l.push(format!("G0 X{} Y{} Z2.", num(sx), num(sy)));
                        for k in 1..=levels {
                            l.push(format!("G1 Z{} F{}", num(-depth * k as f64 / levels as f64), plunge));
                            for c in 0..=count {
                                let (x, y) = pt(corner, first + step * c as f64);
                                l.push(format!("G1 X{} Y{}{}", num(x), num(y), if c == 0 { format!(" F{}", feed) } else { String::new() }));
                            }
                            l.push(format!("G1 X{} Y{}", num(sx), num(sy)));
                            p.live_length += count as f64 * 2.0 * corner * (std::f64::consts::PI / count as f64).sin();
                        }
                        l.push("G0 Z5.".into());
                    } else {
                        // one flat, or two opposite: a straight pass across for each
                        let half = (around * around - a * a).max(0.0).sqrt() + tr + 2.0;
                        for deg in &angles {
                            let t = deg.to_radians();
                            let (nx, ny) = (t.cos(), t.sin());
                            let (p0, p1) = ((off * nx + half * ny, off * ny - half * nx), (off * nx - half * ny, off * ny + half * nx));
                            l.push(format!("G0 X{} Y{} Z2.", num(p0.0), num(p0.1)));
                            for k in 1..=levels {
                                // to and fro, a level deeper each time
                                let to = if k % 2 == 1 { p1 } else { p0 };
                                l.push(format!("G1 Z{} F{}", num(-depth * k as f64 / levels as f64), plunge));
                                l.push(format!("G1 X{} Y{} F{}", num(to.0), num(to.1), feed));
                                p.live_length += 2.0 * half;
                            }
                            l.push("G0 Z5.".into());
                        }
                    }
                    l.push("G113".into());
                    l.push("G18".into());
                }
                _ => {
                    // a keyway: a slot the width of the cutter, along the part
                    let (z1, z2) = (op.at_z.min(0.0), op.to_z.min(0.0));
                    if -z1.min(z2) > len {
                        p.note = Some("The keyway runs past the end of the part".into());
                        return p;
                    }
                    let (hi, lo) = (z1.max(z2), z1.min(z2));
                    let rs = (((-hi / CELL) as usize)..=((-lo / CELL) as usize).min(job.profile.len() - 1)).map(|k| job.profile[k] as f64).fold(0.0, f64::max);
                    let depth = op.depth.max(0.05);
                    let levels = ((depth / op.cut_depth.max(0.05)).ceil() as usize).max(1);
                    l.push("G19".into());
                    // a slot wider than the cutter: circles stepping along it, then once round its walls
                    let round = (op.slot.min(1.9 * op.width) / 2.0 - tr).max(0.0);
                    if round >= 0.05 {
                        let on = (op.width * op.loop_step.clamp(0.02, 0.9)).max(0.02);
                        // the side to run along first, so the wall pass goes the same way round as the circles
                        let side = if z2 > z1 { round } else { -round };
                        for deg in &angles {
                            l.push(format!("G0 X{} Y{} C{}", num(2.0 * (rs + 5.0)), num(-round), num(*deg)));
                            l.push(format!("G0 Z{}", num(z1)));
                            l.push(format!("G0 X{}", num(2.0 * (rs + 1.0))));
                            l.push(format!("G1 X{} F{}", num(2.0 * rs), plunge));
                            for k in 1..=levels {
                                let (above, x) = (rs - depth * (k - 1) as f64 / levels as f64, rs - depth * k as f64 / levels as f64);
                                if k > 1 {
                                    l.push(format!("G1 Y{} Z{} F{}", num(-round), num(z1), feed));
                                }
                                p.live_length += live_spiral(l, 0.0, z1, round, above, x, &plunge);
                                p.live_length += live_circles(l, 0.0, z1, z2, round, on, &feed);
                                l.push(format!("G1 Y{} Z{}", num(side), num(z1)));
                                if (z2 - z1).abs() > 1e-6 {
                                    l.push(format!("G1 Z{}", num(z2)));
                                    l.push(format!("G3 Y{} Z{} J{} K0.", num(-side), num(z2), num(-side)));
                                    l.push(format!("G1 Z{}", num(z1)));
                                    l.push(format!("G3 Y{} Z{} J{} K0.", num(side), num(z1), num(side)));
                                    p.live_length += 2.0 * (z2 - z1).abs() + std::f64::consts::TAU * round;
                                }
                            }
                            l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                        }
                        l.push("G0 Y0.".into());
                        l.push("G18".into());
                        return p;
                    }
                    for deg in &angles {
                        l.push(format!("G0 X{} Y0. C{}", num(2.0 * (rs + 5.0)), num(*deg)));
                        l.push(format!("G0 Z{}", num(z1)));
                        l.push(format!("G0 X{}", num(2.0 * (rs + 1.0))));
                        for k in 1..=levels {
                            // down a level at one end, along to the other
                            l.push(format!("G1 X{} F{}", num(2.0 * (rs - depth * k as f64 / levels as f64)), plunge));
                            // (winding round the part as it goes, if it is to: the spindle turns with the move)
                            let turn = if op.sweep.abs() > 1e-9 { format!(" C{}", num(if k % 2 == 1 { *deg + op.sweep } else { *deg })) } else { String::new() };
                            l.push(format!("G1 Z{}{} F{}", num(if k % 2 == 1 { z2 } else { z1 }), turn, feed));
                            p.live_length += (z1 - z2).abs();
                        }
                        l.push(format!("G0 X{}", num(2.0 * (rs + 5.0))));
                    }
                    l.push("G18".into());
                }
            }
        }
        TurnKind::PartOff => {
            let w = op.width.max(0.2);
            // the blade's left edge is its Z: its right edge is the back of the part, or of what is
            // left on the back for the sub-spindle to face off
            let z = -len - w - if job.hands_over() { job.back_stock.max(0.0) } else { 0.0 };
            go(&mut p, z, clear_r, true);
            go(&mut p, z, -0.5, false);
            go(&mut p, z, clear_r, true);
        }
    }
    p
}

/// A program written for a fixed headstock, turned into one for a sliding headstock. There
/// Z moves the bar, not the tool, and Z+ feeds it out: a place 30 mm along the part from its
/// front face is Z30, not Z-30. So every Z changes sign, and with it which way round arcs
/// go and which side the nose radius is allowed for on. A tool cannot stand off in front of
/// the bar, either: going there would draw the bar back into the guide bushing, so no Z
/// goes further that way than `front`.
pub fn swiss_text(text: &str, front: f64) -> String {
    let mut out = String::with_capacity(text.len() + 64);
    let mut said = false;
    for line in text.lines() {
        // remarks are left as they are, and so are lines with nothing to turn round
        if line.trim_start().starts_with('(') || line.trim() == "%" || line.starts_with('O') {
            out.push_str(line);
            out.push('\n');
            if line.starts_with('O') && !said {
                out.push_str("( SWISS: Z+ FEEDS THE BAR OUT. Z0 IS THE FRONT FACE AT THE TOOLS )\n");
                said = true;
            }
            continue;
        }
        if line.trim() == "G28 U0. W0." {
            // the tools go home across; the headstock stays where it is
            out.push_str("G28 U0.\n");
            continue;
        }
        let (code, remark) = match line.find('(') {
            Some(k) => (&line[..k], &line[k..]),
            None => (line, ""),
        };
        let arc = code.split_whitespace().any(|w| matches!(w, "G2" | "G3" | "G02" | "G03"));
        let words: Vec<String> = code
            .split_whitespace()
            .map(|w| {
                let (letter, rest) = w.split_at(1);
                match (letter, rest.parse::<f64>()) {
                    ("Z", Ok(v)) => format!("Z{}", num(if v.min(front) == 0.0 { 0.0 } else { -(v.min(front)) })),
                    ("K", Ok(v)) if arc => format!("K{}", num(if v == 0.0 { 0.0 } else { -v })),
                    _ => match w {
                        "G2" => "G3".to_string(),
                        "G3" => "G2".to_string(),
                        "G02" => "G03".to_string(),
                        "G03" => "G02".to_string(),
                        "G41" => "G42".to_string(),
                        "G42" => "G41".to_string(),
                        _ => w.to_string(),
                    },
                }
            })
            .collect();
        out.push_str(&words.join(" "));
        if !remark.is_empty() {
            out.push(' ');
            out.push_str(remark);
        }
        out.push('\n');
    }
    out
}

/// What a sliding headstock cannot do with this program: draw bar it has fed out back into
/// its guide bushing by more than a little, feed out further than it travels, or use the
/// things only a fixed-headstock lathe has. `text` is the program before it is turned round.
fn check_swiss(turn: &TurnJob, text: &str, spans: &[(usize, usize, usize)]) -> Vec<String> {
    let w = turn.swiss;
    let mut notes = Vec::new();
    let lines = crate::gcode::parse::parse_program(text);
    let run = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
    // how far the bar has been fed out at most so far (as a length along the part, from its front face)
    let mut fed = 0.0f64;
    for (index, from, to) in spans {
        let op = &turn.ops[*index];
        if turn.on_back(*index) {
            continue;
        }
        let mut worst = 0.0f64;
        let mut furthest = 0.0f64;
        for s in run.segments.iter().filter(|s| s.line >= *from && s.line < *to && s.kind != crate::gcode::interp::MoveKind::Rapid) {
            for z in [s.from[0], s.to[0]] {
                // cutting here, this much of the bar is out past the tools
                let out = (-z).max(0.0);
                furthest = furthest.max(out);
                worst = worst.max(fed - out);
            }
        }
        if worst > w.back_max + 1e-6 {
            notes.push(format!("Swiss: {} cuts {:.1} mm back from where the bar had already been fed out to, so that much turned bar is drawn back into the guide bushing: more than the {:.0} mm allowed. Put the toolpaths in order from the front of the part backwards, or let it finish each stretch before feeding on", op.name, worst, w.back_max));
        }
        fed = fed.max(furthest);
    }
    if fed > w.stroke + 1e-6 {
        notes.push(format!("Swiss: the bar is fed out {:.1} mm, further than the headstock's {:.0} mm of travel", fed, w.stroke));
    }
    let unsuited: Vec<&str> = turn.ops.iter().filter(|o| o.enabled && (matches!(o.kind, TurnKind::TailIn | TurnKind::TailOut | TurnKind::SteadyOn | TurnKind::SteadyOff) || TurnKind::MACHINE.contains(&o.kind))).map(|o| o.name.as_str()).collect();
    if !unsuited.is_empty() {
        notes.push(format!("Swiss: {} {} written as for a fixed-headstock lathe: check {} against your machine, where the guide bushing does the work of a tailstock or steady and the sub-spindle has its own ways", unsuited.join(", "), if unsuited.len() == 1 { "is" } else { "are" }, if unsuited.len() == 1 { "it" } else { "them" }));
    }
    notes
}

/// The turret as a disc that turns on an axis along the spindle's, with every tool the job
/// uses on it at once. While one tool cuts, the others are carried along with it, each swung
/// round from it by the angle between their stations: this says when one of them would run
/// into the chuck, its jaws or the bar. A tool counts only if its toolpath says how far it
/// Stands out; a tool lying along the part (a drill, a boring bar) points at the chuck from
/// the turret's face, one standing across it points in from the turret's rim.
fn check_turret(turn: &TurnJob, segments: &[crate::gcode::interp::Segment], spans: &[(usize, usize, usize)]) -> Vec<String> {
    let m = turn.machine;
    let n = m.stations.clamp(2, 60) as f64;
    // tools that lie along the part sit this far in from the rim
    let inset = 30.0f64.min(0.4 * m.turret_r);
    // each station's tool: (station, lies along the part, how far it stands out, half its thickness, what it is)
    let mut tools: Vec<(u32, bool, f64, f64, String)> = Vec::new();
    for o in turn.ops.iter().filter(|o| o.enabled && !o.kind.is_support() && o.kind != TurnKind::Probe && !o.kind.is_live() && o.holder_reach > 0.0) {
        if !tools.iter().any(|t| t.0 == o.tool) {
            let thick = if o.kind.is_axial() { if o.holder_w > 0.0 { o.holder_w } else { o.width } } else { o.holder_w };
            tools.push((o.tool, o.kind.is_axial(), o.holder_reach, thick.max(0.0) / 2.0, o.tool_name.clone()));
        }
    }
    let (jaws, face) = turn.chuck_z();
    // what a swung-round tool must keep out of: all round the spindle's axis, from a Z towards the chuck
    let things = [("the chuck", face, m.chuck_dia / 2.0), ("the chuck jaws", jaws, turn.jaw_radius()), ("the bar", turn.face_stock.max(0.0), turn.bar_radius())];
    let mut notes = Vec::new();
    for (index, from, to) in spans {
        let op = &turn.ops[*index];
        let Some(active) = tools.iter().find(|t| t.0 == op.tool) else { continue };
        if turn.on_back(*index) || op.kind.is_support() || op.kind.is_live() || op.kind == TurnKind::Probe {
            continue;
        }
        // per other tool and thing: how far in it goes at worst, and where the cutting tool is then
        let mut worst: Vec<(usize, usize, f64, [f64; 2])> = Vec::new();
        for s in segments.iter().filter(|s| s.line >= *from && s.line < *to) {
            let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
            let steps = ((len / 2.0).ceil() as usize).clamp(1, 250);
            for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let z = s.from[0] + (s.to[0] - s.from[0]) * t;
                let r = (s.from[1] + (s.to[1] - s.from[1]) * t).hypot(s.from[2] + (s.to[2] - s.from[2]) * t);
                // where the turret's middle is, out from the spindle's axis, and the Z of its face towards the chuck
                let (centre, front) = if active.1 { (r + m.turret_r - inset, z + active.2) } else { (r + active.2 + m.turret_r, z - m.block / 2.0) };
                for (ti, other) in tools.iter().enumerate().filter(|(_, o)| o.0 != active.0) {
                    let angle = std::f64::consts::TAU * (other.0 as f64 - active.0 as f64) / n;
                    // the end of it nearest the spindle's axis, and the Z it reaches down to
                    let out = if other.1 { m.turret_r - inset } else { m.turret_r + other.2 };
                    let from_axis = (centre - out * angle.cos()).hypot(out * angle.sin()) - other.3;
                    let low = if other.1 { front - other.2 } else { front };
                    for (gi, (_, at_z, reach)) in things.iter().enumerate() {
                        let (past, inside) = (at_z + m.gap - low, reach + m.gap - from_axis);
                        if past > 1e-6 && inside > 1e-6 {
                            let depth = past.min(inside);
                            match worst.iter_mut().find(|w| w.0 == ti && w.1 == gi) {
                                Some(w) if depth > w.2 => (w.2, w.3) = (depth, [z, r]),
                                Some(_) => {}
                                None => worst.push((ti, gi, depth, [z, r])),
                            }
                        }
                    }
                }
            }
        }
        // one line a tool: the first thing it meets coming in is the bar, then the jaws, then the chuck
        for (ti, other) in tools.iter().enumerate() {
            if let Some(w) = worst.iter().filter(|w| w.0 == ti).max_by(|a, b| a.1.cmp(&b.1)) {
                notes.push(format!(
                    "Machine: while {} cuts, the tool in station {} ({}) would run into {}: the worst is with the cutting tool at X{:.1} Z{:.1}. It stands {:.0} mm out {}. Put it in a station further round the turret, or a shorter one in",
                    op.name,
                    other.0,
                    plain(&other.4).to_lowercase(),
                    things[w.1].0,
                    w.3[1] * 2.0,
                    w.3[0],
                    other.2,
                    if other.1 { "towards the chuck" } else { "from the turret's rim" }
                ));
            }
        }
    }
    notes
}

/// Take the program through the lathe as described: say where a tool comes
/// too near the jaws or the chuck, goes past the turret's travel, or the bar
/// is asked to do what the machine cannot. `spans` says which lines belong
/// to which toolpath; work at the sub-spindle is left out.
fn check_machine(turn: &TurnJob, text: &str, spans: &[(usize, usize, usize)]) -> Vec<String> {
    let m = turn.machine;
    let mut notes = Vec::new();
    let bar = turn.bar_radius() * 2.0;
    let out = turn.stick_out();
    let least = turn.least_out();
    if out < least - 1e-6 {
        notes.push(format!("Machine: the bar stands {:.1} mm out of the jaws, but the job needs at least {:.1} mm", out, least));
    }
    let tail = turn.ops.iter().any(|o| o.enabled && matches!(o.kind, TurnKind::TailIn | TurnKind::SteadyOn));
    if !tail && out > 4.0 * bar + 1e-6 {
        notes.push(format!("Machine: the bar stands {:.0} mm out of the jaws, more than four times its {} mm diameter, with no tailstock or steady: it will bend away from the tool and chatter", out, num(bar).trim_end_matches('.')));
    }
    if bar > m.chuck_dia + 1e-6 {
        notes.push(format!("Machine: the {} mm bar is bigger than the {:.0} mm chuck", num(bar).trim_end_matches('.'), m.chuck_dia));
    }
    if turn.ops.iter().any(|o| o.enabled && o.kind == TurnKind::BarFeed) && bar > m.spindle_bore + 1e-6 {
        notes.push(format!("Machine: the {} mm bar does not go through the {:.0} mm spindle bore, so it cannot be fed", num(bar).trim_end_matches('.'), m.spindle_bore));
    }
    let (jaws, face) = turn.chuck_z();
    let (jaw_r, chuck_r) = (turn.jaw_radius(), m.chuck_dia / 2.0);
    let lines = crate::gcode::parse::parse_program(text);
    let run = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
    let (mut far_x, mut far_z) = (0.0f64, f64::MIN);
    for (index, from, to) in spans {
        let op = &turn.ops[*index];
        if turn.on_back(*index) || op.kind.is_support() {
            continue;
        }
        // (how near, where) for the worst place this toolpath comes to the jaws, and to the chuck
        let mut worst: [Option<(f64, [f64; 2])>; 2] = [None, None];
        // the turret's block behind a tool that stands out across the part: the same for its near corner
        let mut block: [Option<(f64, [f64; 2])>; 2] = [None, None];
        let radial = !op.kind.is_axial() && !op.kind.is_live();
        let lead = if radial { op.holder_lead.max(0.0) } else { 0.0 };
        // while cutting: how far in towards the centre line the point goes, and how far along the part
        let (mut low_r, mut low_z) = (f64::MAX, f64::MAX);
        for s in run.segments.iter().filter(|s| s.line >= *from && s.line < *to) {
            let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
            let steps = ((len / 1.0).ceil() as usize).clamp(1, 500);
            for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let z = s.from[0] + (s.to[0] - s.from[0]) * t;
                let r = (s.from[1] + (s.to[1] - s.from[1]) * t).hypot(s.from[2] + (s.to[2] - s.from[2]) * t);
                far_x = far_x.max(r * 2.0);
                far_z = far_z.max(z);
                if s.kind != crate::gcode::interp::MoveKind::Rapid {
                    low_r = low_r.min(r);
                    low_z = low_z.min(z);
                }
                for (which, (front, reach)) in [(jaws, jaw_r), (face, chuck_r)].into_iter().enumerate() {
                    // inside the thing's radius, how far in front of it the tool's point (or its holder, past the point) is
                    let clear = z - lead - front;
                    if r < reach + m.gap && clear < m.gap - 1e-6 && worst[which].is_none_or(|w| clear < w.0) {
                        worst[which] = Some((clear, [z, r]));
                    }
                    if radial && op.holder_reach > 0.0 {
                        let clear = z - lead - (m.block - op.holder_w).max(0.0) / 2.0 - front;
                        if r + op.holder_reach < reach + m.gap && clear < m.gap - 1e-6 && block[which].is_none_or(|w| clear < w.0) {
                            block[which] = Some((clear, [z, r]));
                        }
                    }
                }
            }
        }
        for (which, name) in ["the chuck jaws", "the chuck"].into_iter().enumerate() {
            if let Some((clear, at)) = worst[which] {
                // the jaws are in front of the chuck: one line says it
                if which == 1 && worst[0].is_some() {
                    continue;
                }
                notes.push(if clear < 0.0 {
                    format!("Machine: {} runs into {} by {:.1} mm, at X{:.1} Z{:.1}. Let the bar stand further out, or stop the cut sooner", op.name, name, -clear, at[1] * 2.0, at[0])
                } else {
                    format!("Machine: {} comes within {:.1} mm of {}, at X{:.1} Z{:.1}: less than the {:.1} mm to keep", op.name, clear, name, at[1] * 2.0, at[0], m.gap)
                });
            }
        }
        // the block, where the tool itself is clear
        for (which, name) in ["the chuck jaws", "the chuck"].into_iter().enumerate() {
            if let (Some((clear, at)), None) = (block[which], worst[which]) {
                if which == 1 && (block[0].is_some() || worst[0].is_some()) {
                    continue;
                }
                notes.push(format!(
                    "Machine: {}: the turret's block behind the tool {} {}, with the point at X{:.1} Z{:.1}. The tool stands {:.1} mm out of the block: let it stand further out, or the bar",
                    op.name,
                    if clear < 0.0 { format!("runs {:.1} mm into", -clear) } else { format!("comes within {:.1} mm of", clear) },
                    name,
                    at[1] * 2.0,
                    at[0],
                    op.holder_reach
                ));
            }
        }
        // ---- does the tool reach, and fit? ---------------------------------------------------
        if op.holder_reach > 0.0 && low_r < f64::MAX {
            if radial {
                // the block must stay outside the bar while the point is in as far as it goes
                let need = bar / 2.0 - low_r;
                if need > op.holder_reach - m.gap + 1e-6 {
                    notes.push(format!("Machine: {}: the tool stands {:.1} mm out of the turret's block, but it cuts {:.1} mm in from the outside of the bar: the block would run into the bar", op.name, op.holder_reach, need));
                }
            } else if op.kind.is_axial() {
                let need = turn.face_stock.max(0.0) - low_z;
                if need > op.holder_reach - m.gap + 1e-6 {
                    notes.push(format!("Machine: {}: the tool stands {:.1} mm out of its holder, but it goes {:.1} mm into the bar: the holder would run into the face", op.name, op.holder_reach, need));
                }
            }
        }
        if op.holder_w > 0.0 && low_r < f64::MAX && matches!(op.kind, TurnKind::BoreRough | TurnKind::BoreFinish | TurnKind::ThreadIn | TurnKind::GrooveIn) {
            // a bar goes into the hole it starts in; where that is not given, into twice the least radius its point works at
            let opening = if op.kind == TurnKind::BoreRough && op.hole > 0.0 { op.hole } else { low_r * 2.0 };
            if op.holder_w > opening - 1e-6 {
                notes.push(format!("Machine: {}: the {} mm bar does not go into the {:.1} mm hole it works in", op.name, num(op.holder_w).trim_end_matches('.'), opening));
            }
        }
    }
    if m.turret {
        notes.extend(check_turret(turn, &run.segments, spans));
    }
    if far_x > m.travel_x + 1e-6 {
        notes.push(format!("Machine: the tools go out to X{:.1}, past the {:.0} mm the turret reaches", far_x, m.travel_x));
    }
    if far_z > f64::MIN && far_z - face > m.travel_z + 1e-6 {
        notes.push(format!("Machine: the tools go {:.1} mm from the chuck's face, past the {:.0} mm of Z travel", far_z - face, m.travel_z));
    }
    notes
}

fn plain(s: &str) -> String {
    s.chars().filter(|c| c.is_ascii() && !matches!(c, '(' | ')' | '\n' | '\r')).collect::<String>().to_ascii_uppercase()
}

/// The program for a Fanuc-style two-axis lathe: X in diameters, feed per
/// revolution, constant surface speed for turning.
pub fn post(job: &Job) -> super::Posted {
    let Some(turn) = &job.turn else { return super::Posted { text: String::new(), notes: Vec::new(), summary: Vec::new(), gain: None } };
    let mut o = String::new();
    let mut notes = Vec::new();
    let mut summary: Vec<Option<(f64, usize)>> = vec![None; turn.ops.len()];
    // which lines of the program each toolpath came to
    let mut spans: Vec<(usize, usize, usize)> = Vec::new();
    o.push_str(&format!("%\nO{:04} ({})\n", job.program, plain(&job.name)));
    if job.post.info { o.push_str(&super::output::info_header(job)); }
    o.push_str(&format!("( {} MM DIA BAR, Z0 ON THE FINISHED FACE )\n", num(turn.bar_radius() * 2.0).trim_end_matches('.')));
    let mut listed = Vec::new();
    for op in turn.ops.iter().filter(|o| o.enabled && o.kind != TurnKind::ToolSet) {
        if !listed.contains(&op.tool) {
            listed.push(op.tool);
            o.push_str(&format!("(T{:02}{:02} {})\n", op.tool, op.tool, plain(&op.tool_name)));
        }
    }
    o.push_str("G21 G18 G40 G97 G99\nG28 U0. W0.\n");
    // (a job with more than one setup has each on its own work offset: this program says which is its own)
    if job.setups.len() > 1 {
        o.push_str(&format!("G{}\n", job.wcs.clamp(54, 59)));
    }
    let away = (turn.bar_radius() * 2.0 + 50.0, 50.0);
    // with the tailstock in there is no going out past the front of the part: tools wait
    // well out from the centre line, just in front of the face
    let beside = ((turn.bar_radius() * 2.0 + 50.0).max(turn.tail_body + 40.0), 2.0);
    let x = |r: f64| num(r * 2.0);
    let back_side = turn.as_back();
    // (the drawing or model the toolpaths that follow a shape are given: a setup's own part of it, where it has one of several)
    let source: std::borrow::Cow<Geometry> = if job.placement.only.is_some() { std::borrow::Cow::Owned(job.lathe_source()) } else { std::borrow::Cow::Borrowed(job.source.as_ref().unwrap_or(&job.geometry)) };
    for (index, op) in turn.ops.iter().enumerate().filter(|(_, o)| o.enabled) {
        let before = o.lines().count();
        let mut held = turn.support_at(index);
        // ---- collisions avoided: tools stop short of the chuck's jaws, by how far they are to stay away and a
        // millimetre for the tool's own nose ----
        // (the toolpaths that work their way along the whole part: roughing and finishing its outside. On a sliding
        // headstock the bar is fed out through a bushing, and there are no jaws near the cut)
        if job.collide.on && job.collide.avoid && matches!(op.kind, TurnKind::Rough | TurnKind::Finish) && !turn.swiss.on {
            let limit = -turn.chuck_z().0 - job.hold_clear.max(0.0) - 1.0;
            let wanted = if op.length > 0.0 { op.length.min(turn.length()) } else { turn.length() };
            if limit < wanted - 1e-9 {
                held.jaws = Some(limit);
                notes.push(format!("{}: stops {:.1} mm short of where it was to go, to keep clear of the chuck's jaws: let more of the bar out of the chuck to cut the rest", op.name, wanted - limit.max(0.0)));
            }
        }
        let home = if held.tail.is_some() { beside } else { away };
        if op.kind == TurnKind::ToolSet {
            // ---- the tool setter: its arm down, each tool brought to it and measured, the arm back ----
            // (station, the way its point faces, what it is)
            let mut list: Vec<(u32, u32, String)> = Vec::new();
            for other in turn.ops.iter().filter(|x| x.enabled && !x.kind.is_support() && x.kind != TurnKind::Probe) {
                if (op.tool == 0 || op.tool == other.tool) && !list.iter().any(|l| l.0 == other.tool) {
                    if other.kind.is_live() {
                        notes.push(format!("{}: T{:02} is a driven tool, which the setter measures turning and with its own cycle: it is left out", op.name, other.tool));
                        continue;
                    }
                    list.push((other.tool, if op.tool != 0 && op.tip > 0 { op.tip.min(8) } else { other.kind.tip() }, other.tool_name.clone()));
                }
            }
            if list.is_empty() {
                notes.push(format!("{}: {}", op.name, if op.tool == 0 { "the job has no tools to set".to_string() } else { format!("no toolpath uses station {}", op.tool) }));
                continue;
            }
            if held.tail.is_some() {
                notes.push(format!("{}: the tailstock is in, where the tool setter's arm comes down: take it out first", op.name));
            }
            if !turn.setter_call.contains("{t}") {
                notes.push(format!("{}: the line that measures a tool has no {{t}} in it, so every tool would be measured as the same one", op.name));
            }
            let checking = op.probe_tol > 0.0;
            if job.post.info { o.push_str(&super::output::info_turn(op, index + 1)); }
            o.push_str(&format!("( {} )\n", plain(&op.name)));
            o.push_str(&format!("M5\nG0 X{} Z{}\n", num(away.0), num(away.1)));
            let by_hand = |o: &mut String, code: &str, what: &str| {
                if code.trim().is_empty() {
                    o.push_str(&format!("M0 ( {} )\n", what));
                } else {
                    o.push_str(&format!("{}\n", code.trim()));
                }
            };
            by_hand(&mut o, &turn.setter_down, "BRING THE TOOL SETTER DOWN");
            for (station, tip, what) in &list {
                o.push_str(&format!("( {} T{:02} {} )\n", if checking { "CHECK" } else { "SET" }, station, plain(what)));
                o.push_str(&format!("T{:02}{:02}\n", station, station));
                let h = if checking { format!(" H{}", num(op.probe_tol)) } else { String::new() };
                o.push_str(&format!("{}\n", turn.setter_call.trim().replace("{t}", &station.to_string()).replace("{b}", &tip.to_string()).replace("{h}", &h)));
            }
            o.push_str(&format!("G0 X{} Z{}\n", num(away.0), num(away.1)));
            by_hand(&mut o, &turn.setter_up, "TAKE THE TOOL SETTER BACK");
            summary[index] = Some((0.0, o.lines().count() - before));
            continue;
        }
        if op.kind == TurnKind::Probe {
            // ---- a touch probe: the spindle stopped, feed by the minute, Renishaw macro calls ----
            let off = op.probe_off.max(op.width / 2.0 + 1.0);
            let (dia, z) = (op.probe_dia.max(0.0), op.at_z);
            // where the probe stands before it measures (X as a diameter), and the way there: in
            // front of the part first, then along beside it or inside it
            let stand = match op.probe {
                TurnProbe::Face => (dia, z + off),
                TurnProbe::Outside => (dia + 2.0 * off, z),
                TurnProbe::Bore => ((dia - 2.0 * off).max(0.0), z),
            };
            let front = turn.face_stock.max(0.0) + 2.0;
            // the biggest the finished part is between its front and where the probe measures
            let biggest = (0..=((-z).max(0.0) / CELL).ceil() as usize).map(|k| turn.radius(-(k as f64) * CELL)).fold(0.0, f64::max);
            let trouble = match op.probe {
                // going along beside the part, the ball must clear everything between the front and where it measures
                TurnProbe::Outside if z < 0.0 && stand.0 / 2.0 - op.width / 2.0 < biggest + 0.5 => Some(format!("going along to Z{:.1} at X{:.1} it would run into the part, which is {:.1} mm in diameter on the way: measure nearer the front, or start further off", z, stand.0, biggest * 2.0)),
                TurnProbe::Bore if dia <= op.width + 1.0 => Some(format!("the {} mm stylus does not go into a {} mm bore", num(op.width).trim_end_matches('.'), num(dia).trim_end_matches('.'))),
                TurnProbe::Bore if turn.bore_radius(z.min(0.0)) <= 0.0 => Some(format!("the part has no bore at Z{:.1}", z)),
                TurnProbe::Face if held.tail.is_some() && dia < turn.tail_body => Some("the tailstock is in the way of the face".to_string()),
                _ => None,
            };
            if let Some(why) = trouble {
                notes.push(format!("{}: {}", op.name, why));
                continue;
            }
            if op.probe_set && op.probe_tol > 0.0 {
                notes.push(format!("{}: it sets the work offset from the face and holds the same face to a tolerance: a work offset set from a face makes that face right by definition. Untick one of them", op.name));
            }
            if op.probe_tool == op.tool {
                notes.push(format!("{}: the station to correct is the probe's own: give the station of the tool that cut what is measured", op.name));
            }
            let mut words = String::new();
            if op.probe == TurnProbe::Face && op.probe_set {
                words.push_str(&format!(" S{}", job.wcs.clamp(54, 59) - 53));
            }
            if op.probe_tol > 0.0 {
                words.push_str(&format!(" H{}", num(op.probe_tol)));
            }
            if op.probe_tool > 0 {
                words.push_str(&format!(" T{}", op.probe_tool));
            }
            if op.probe_print {
                words.push_str(" W1.");
            }
            let feed = num(op.feed_min.max(1.0));
            if job.post.info { o.push_str(&super::output::info_turn(op, index + 1)); }
            o.push_str(&format!("( {} )\n", plain(&op.name)));
            o.push_str(&format!("T{:02}{:02}\nM5\nG98\n", op.tool, op.tool));
            o.push_str(&format!("G0 X{} Z{}\n", num(stand.0), num(front.max(stand.1))));
            if stand.1 < front {
                o.push_str(&format!("G65 P9810 Z{} F{}\n", num(stand.1), feed));
            }
            o.push_str(&match op.probe {
                TurnProbe::Face => format!("G65 P9811 Z{}{}\n", num(z), words),
                _ => format!("G65 P9811 X{}{}\n", num(dia), words),
            });
            if stand.1 < front {
                o.push_str(&format!("G65 P9810 Z{} F{}\n", num(front), feed));
            }
            o.push_str(&format!("G99\nG0 X{} Z{}\n", num(home.0), num(home.1)));
            summary[index] = Some((0.0, o.lines().count() - before));
            continue;
        }
        if op.kind.is_support() {
            // ---- not a cut: something that holds the part is brought up or taken away ---------
            if job.post.info { o.push_str(&super::output::info_turn(op, index + 1)); }
            o.push_str(&format!("( {} )\n", plain(&op.name)));
            let by_hand = |o: &mut String, code: &str, what: String| {
                if code.trim().is_empty() {
                    o.push_str(&format!("M0 ( {} )\n", plain(&what)));
                } else {
                    o.push_str(&format!("{}\n", code.trim()));
                }
            };
            match op.kind {
                TurnKind::TailIn => {
                    if held.tail.is_some() {
                        notes.push(format!("{}: the tailstock is already in", op.name));
                    }
                    if !turn.centred_before(index) {
                        notes.push(format!("{}: the face has no centre hole yet: put a Centre drill before this", op.name));
                    }
                    // the tool out of the way beside the face, the spindle stopped, then the tailstock up
                    o.push_str(&format!("G0 X{} Z{}\nG0 Z{}\nM5\n", num(beside.0), num(away.1), num(beside.1)));
                    by_hand(&mut o, &turn.tail_in, "BRING THE TAILSTOCK UP".into());
                }
                TurnKind::TailOut => {
                    if held.tail.is_none() {
                        notes.push(format!("{}: the tailstock is not in", op.name));
                    }
                    o.push_str("M5\n");
                    by_hand(&mut o, &turn.tail_out, "TAKE THE TAILSTOCK BACK".into());
                    o.push_str(&format!("G0 X{} Z{}\n", num(away.0), num(away.1)));
                }
                TurnKind::SteadyOn => {
                    let z = op.at_z.min(0.0);
                    if -z > turn.length() {
                        notes.push(format!("{}: the steady is past the end of the part", op.name));
                    }
                    o.push_str("M5\n");
                    by_hand(&mut o, &turn.steady_on, format!("FIT THE STEADY AT Z{} ON THE {} MM DIAMETER", num(z), num(turn.radius(z) * 2.0).trim_end_matches('.')));
                }
                TurnKind::SubPickup => {
                    // the tool away, both chucks still; the sub-spindle comes up on its B axis with its
                    // chuck open, the last of the way at a feed, and takes hold. The part is then held
                    // at both ends: part it off next
                    o.push_str(&format!("G0 X{} Z{}\nM5\n", num(away.0), num(away.1)));
                    by_hand(&mut o, &turn.sub_open, "OPEN THE SUB-SPINDLE CHUCK".into());
                    o.push_str(&format!("G98\nG0 B{}\nG1 B{} F500.\n", num(op.at_z + 10.0), num(op.at_z)));
                    by_hand(&mut o, &turn.sub_close, "CLOSE THE SUB-SPINDLE CHUCK".into());
                    o.push_str("G99\n");
                }
                TurnKind::SubReturn => {
                    // back home with the part, and the program carries on at the sub-spindle
                    o.push_str("M5\nG0 B0.\n");
                    by_hand(&mut o, &turn.sub_on, "CARRY ON AT THE SUB-SPINDLE".into());
                    // (where on the part that is, for whoever reads the program, the viewer included)
                    o.push_str(&format!("( BACK FACE AT Z{} )\n", num(-turn.length())));
                }
                TurnKind::MainSpindle => {
                    o.push_str("M5\n");
                    by_hand(&mut o, &turn.sub_off, "BACK TO THE MAIN SPINDLE".into());
                }
                TurnKind::BarFeed => {
                    // a stop on the centre line just in front of the face; the chuck opens, the bar
                    // comes up to the stop, and the chuck closes on it
                    o.push_str(&format!("T{:02}{:02}\nM5\nG0 X0. Z{}\n", op.tool, op.tool, num(op.at_z.max(0.0))));
                    by_hand(&mut o, &turn.chuck_open, "OPEN THE CHUCK AND BRING THE BAR UP TO THE STOP".into());
                    o.push_str("G4 P2.\n");
                    by_hand(&mut o, &turn.chuck_close, "CLOSE THE CHUCK".into());
                    o.push_str(&format!("G4 P1.\nG0 X{} Z{}\n", num(away.0), num(away.1)));
                }
                TurnKind::CatcherOut => by_hand(&mut o, &turn.catcher_out, "PUT THE PARTS CATCHER OUT".into()),
                TurnKind::CatcherIn => by_hand(&mut o, &turn.catcher_in, "TAKE THE PARTS CATCHER BACK".into()),
                _ => {
                    if held.steady.is_none() {
                        notes.push(format!("{}: no steady is on", op.name));
                    }
                    o.push_str("M5\n");
                    by_hand(&mut o, &turn.steady_off, "TAKE THE STEADY OFF".into());
                }
            }
            summary[index] = Some((0.0, o.lines().count() - before));
            spans.push((index, before, o.lines().count()));
            continue;
        }
        // (at the sub-spindle the part is the other way round, and nothing else holds it)
        let on_back = turn.on_back(index);
        let (plan, home) = if on_back {
            (plan_in(op, &back_side, Some(&source), &Support::default()), away)
        } else {
            (plan_in(op, turn, Some(&source), &held), home)
        };
        if let Some(n) = &plan.note {
            notes.push(format!("{}: {}", op.name, n));
        }
        if !plan.live.is_empty() {
            // ---- a driven tool: the spindle stopped and held as the C axis, feeds by the minute ----
            if job.post.info { o.push_str(&super::output::info_turn(op, index + 1)); }
            o.push_str(&format!("( {} )\n", plain(&op.name)));
            o.push_str(&format!("T{:02}{:02}\nM5\nM154\nG98\nM133 P{:.0}\n", op.tool, op.tool, op.rpm.clamp(10.0, 20000.0)));
            if turn.coolant {
                o.push_str("M8\n");
            }
            for line in &plan.live {
                o.push_str(line);
                o.push('\n');
            }
            // tool stopped, spindle let go, and back to feeds by the turn for whatever comes next
            o.push_str(&format!("M135\nM155\nG99\nG0 X{} Z{}\n", num(home.0), num(home.1)));
            if turn.coolant {
                o.push_str("M9\n");
            }
            summary[index] = Some((plan.live_length, o.lines().count() - before));
            spans.push((index, before, o.lines().count()));
            continue;
        }
        if plan.steps.is_empty() {
            continue;
        }
        if job.post.info { o.push_str(&super::output::info_turn(op, index + 1)); }
        o.push_str(&format!("( {} )\n", plain(&op.name)));
        o.push_str(&format!("T{:02}{:02}\n", op.tool, op.tool));
        if matches!(op.kind, TurnKind::Drill | TurnKind::Centre | TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Tap | TurnKind::Ream | TurnKind::Knurl) {
            // on centre, or in step with the thread: a fixed speed
            o.push_str(&format!("G97 S{:.0} M3\n", op.rpm.clamp(10.0, turn.max_rpm.max(10.0))));
        } else {
            o.push_str(&format!("G50 S{:.0}\nG96 S{:.0} M3\n", turn.max_rpm.max(10.0), op.speed.max(1.0)));
        }
        let mut length = 0.0;
        let mut at: Option<Step> = None;
        let mut feed = Some(op.feed.max(0.005));
        let mut coolant = turn.coolant;
        // the control's compensation comes on with the first cutting move and off with the last move away
        let comp_on = plan.comp.and_then(|_| plan.steps.iter().position(|s| !s.rapid));
        let comp_off = plan.comp.and_then(|_| plan.steps.iter().rposition(|s| s.rapid));
        for (n, s) in plan.steps.iter().enumerate() {
            let mut line = String::from(if s.rapid { "G0" } else { "G1" });
            if comp_on == Some(n) {
                line = format!("{} G1", plan.comp.unwrap_or("G42"));
            } else if comp_off == Some(n) && comp_on.is_some_and(|k| k < n) {
                line = "G40 G0".to_string();
            }
            let bare = line.len();
            if at.is_none_or(|a| (a.r - s.r).abs() > 5e-5) {
                line.push_str(&format!(" X{}", x(s.r)));
            }
            if at.is_none_or(|a| (a.z - s.z).abs() > 5e-5) {
                line.push_str(&format!(" Z{}", num(s.z)));
            }
            if line.len() == bare {
                continue;
            }
            if !s.rapid {
                if let Some(f) = feed.take() {
                    line.push_str(&format!(" F{}", num(f)));
                }
                if let Some(a) = at {
                    length += (a.r - s.r).hypot(a.z - s.z);
                }
            }
            if std::mem::take(&mut coolant) {
                line.push_str(" M8");
            }
            o.push_str(&line);
            o.push('\n');
            at = Some(*s);
        }
        for line in &plan.lines {
            o.push_str(line);
            o.push('\n');
            length += op.depth.max(0.0);
        }
        if let Some((passes, to, lead)) = &plan.thread {
            // one pass a line: in, along in step with the spindle, out and back; and the whole
            // of it again from a pitch further on for each further start
            let one = [at.map_or(0.0, |a| a.z)];
            let begins: &[f64] = if plan.thread_starts.is_empty() { &one } else { &plan.thread_starts };
            for (n, z0) in begins.iter().enumerate() {
                if n > 0 {
                    o.push_str(&format!("G0 Z{}\n", num(*z0)));
                }
                // (a taper: how much smaller, or bigger, the thread is where the pass begins)
                let taper = if plan.thread_taper.abs() > 1e-9 { format!(" R{}", num((z0 - to) * plan.thread_taper)) } else { String::new() };
                for (k, r) in passes.iter().enumerate() {
                    if k == 0 {
                        o.push_str(&format!("G92 X{} Z{}{} F{}\n", x(*r), num(*to), taper, num(*lead)));
                    } else {
                        o.push_str(&format!("X{}\n", x(*r)));
                    }
                    length += (z0 - to).abs();
                }
                // a last pass at full depth to clean up
                o.push_str(&format!("X{}\n", x(*passes.last().unwrap())));
            }
            o.push_str(&format!("G0 X{} Z{}\n", num(home.0), num(home.1)));
        } else {
            o.push_str(&format!("G0 X{} Z{}\n", num(home.0), num(home.1)));
        }
        if turn.coolant {
            o.push_str("M9\n");
        }
        summary[index] = Some((length, o.lines().count() - before));
            spans.push((index, before, o.lines().count()));
    }
    // left holding the part at the end?
    let last = turn.support_at(turn.ops.len());
    if last.tail.is_some() {
        notes.push("The tailstock is still in at the end of the program: add Tailstock out".into());
    }
    if last.steady.is_some() {
        notes.push("The steady is still on at the end of the program: add Steady off".into());
    }
    o.push_str("M5\nG28 U0. W0.\nM30\n%\n");
    // (a sliding headstock has a guide bushing where a chuck would be: its own checks, not the chuck's)
    if turn.machine.on && !turn.swiss.on {
        notes.extend(check_machine(turn, &o, &spans));
    }
    if turn.swiss.on {
        notes.extend(check_swiss(turn, &o, &spans));
    }
    // what the lathe's own offsets say is wrong for this job, where they have been read back
    if !turn.measured.is_empty() {
        notes.extend(turn.measured_report().into_iter().filter(|l| l.1).map(|l| format!("Offsets: {}", l.0)));
    }
    if turn.swiss.on {
        o = swiss_text(&o, turn.swiss.front.max(0.0));
    }
    // (what the user has written into the post themselves applies to a lathe program too)
    super::Posted { text: job.post_edit.apply(&o), notes, summary, gain: None }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{mesh, Chain};
    use crate::gcode::interp::MoveKind;
    use crate::stock::{LatheCut, LatheStock};

    /// A stepped shaft as a half profile: 20 dia for 20 mm, a 3 mm groove down
    /// to 14 dia, 20 dia for 7 more, then 30 dia to 50 mm long.
    fn shaft() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[50.0, 0.0], [50.0, 10.0], [30.0, 10.0], [30.0, 7.0], [27.0, 7.0], [27.0, 10.0], [20.0, 10.0], [20.0, 15.0], [0.0, 15.0], [0.0, 0.0]], closed: false });
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        j.turn = Some(t);
        j
    }

    fn check(text: &str) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}\n{}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>(), text);
        a
    }

    #[test]
    fn a_drawing_gives_its_profile() {
        let j = shaft();
        let t = j.turn.as_ref().unwrap();
        assert!((t.length() - 50.0).abs() < 0.06);
        // the front face is the drawing's right-hand end
        assert!((t.radius(-5.0) - 10.0).abs() < 1e-6 && (t.radius(-21.5) - 7.0).abs() < 1e-6 && (t.radius(-40.0) - 15.0).abs() < 1e-6);
        // a turning tool cannot get into the groove: what it reaches is 10 there
        assert!((t.reach()[(21.5 / CELL) as usize] - 10.0).abs() < 1e-6);
        // a 32 mm bar for a 30 mm part
        assert_eq!(t.bar_radius(), 16.0);
        // turned end for end, the big diameter is at the front
        let mut f = t.clone();
        f.flip = true;
        f.rebuild(&j.geometry);
        assert!((f.radius(-5.0) - 15.0).abs() < 1e-6 && (f.radius(-45.0) - 10.0).abs() < 1e-6);
    }

    /// The sample drawing: a shaft with a chamfered thread end, a relief
    /// groove, a shoulder and a 5 mm fillet up to its largest diameter.
    #[test]
    fn the_sample_shaft_is_turned_from_its_drawing() {
        let g = crate::cam::import::load("dxf", include_str!("../../samples/shaft.dxf")).unwrap();
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        assert!((t.length() - 60.0).abs() < 0.06 && t.bar_radius() == 21.0);
        // the thread diameter, the relief, the 30, half way round the fillet, the 40
        for (z, r) in [(-10.0, 10.0), (-23.5, 8.0), (-30.0, 15.0), (-50.0, 20.0)] {
            assert!((t.radius(z) - r).abs() < 0.01, "z {z}: {}", t.radius(z));
        }
        let fillet = t.radius(-38.0);
        assert!(fillet > 15.3 && fillet < 17.5, "{fillet}");
        t.ops = TurnKind::ALL.iter().map(|k| TurnOp::new(*k)).collect();
        j.turn = Some(t);
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(check(&posted.text).stats.lathe);
    }

    /// A bush drawn in section: 40 diameter and 30 long, bored 20 diameter for
    /// 20 mm from the front, with a 12 mm hole through the rest.
    fn bush() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[30.0, 20.0], [0.0, 20.0], [0.0, 6.0], [10.0, 6.0], [10.0, 10.0], [30.0, 10.0]], closed: true });
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        j.turn = Some(t);
        j
    }

    /// How near the middle of a round nose comes to the part: positive is clear of it.
    fn clearance(surface: &[f32], centre: [f64; 2], outside: bool) -> f64 {
        let mut best = f64::MAX;
        for (i, r) in surface.iter().enumerate() {
            let (back, front) = (-(i as f64 + 1.0) * CELL, -(i as f64) * CELL);
            let dz = if centre[0] > front { centre[0] - front } else if centre[0] < back { back - centre[0] } else { 0.0 };
            let dr = if outside { centre[1] - *r as f64 } else { *r as f64 - centre[1] };
            best = best.min(if dr <= 0.0 { if dz == 0.0 { dr } else { dz } } else { dz.hypot(dr) });
        }
        best
    }

    /// A shaft with a 45 degree taper: 20 diameter for 10 mm, tapering out to
    /// 40 diameter over the next 10, then 40 to the end at 40 mm.
    fn tapered() -> TurnJob {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[40.0, 0.0], [40.0, 10.0], [30.0, 10.0], [20.0, 20.0], [0.0, 20.0], [0.0, 0.0]], closed: false });
        let mut t = TurnJob::default();
        t.rebuild(&g);
        t
    }

    #[test]
    fn slopes_are_traced_as_slopes_and_shoulders_as_shoulders() {
        let t = tapered();
        let off = plan(&TurnOp { comp: NoseComp::Off, ..TurnOp::new(TurnKind::Finish) }, &t);
        let cut: Vec<&Step> = off.steps.iter().filter(|s| !s.rapid).collect();
        // the whole taper is one straight move, not two hundred steps
        assert!(cut.len() < 12, "{}", cut.len());
        assert!(cut.iter().any(|s| (s.z + 10.0).abs() < 0.06 && (s.r - 10.0).abs() < 0.06));
        assert!(cut.iter().any(|s| (s.z + 20.0).abs() < 0.06 && (s.r - 20.0).abs() < 0.06));
        // and a square shoulder is still square: both ends of it at the same Z
        let j = shaft();
        let sq = plan(&TurnOp { comp: NoseComp::Off, ..TurnOp::new(TurnKind::Finish) }, j.turn.as_ref().unwrap());
        let wall: Vec<&Step> = sq.steps.iter().filter(|s| !s.rapid && (s.z + 30.0).abs() < 1e-6).collect();
        assert!(wall.iter().any(|s| (s.r - 10.0).abs() < 1e-6) && wall.iter().any(|s| (s.r - 15.0).abs() < 1e-6), "{wall:?}");
    }

    #[test]
    fn a_round_nose_is_allowed_for_on_the_outside() {
        let t = tapered();
        let reach = t.reach();
        for nose in [0.4, 0.8] {
            let op = TurnOp { nose, ..TurnOp::new(TurnKind::Finish) };
            assert_eq!(op.comp, NoseComp::Computed);
            let p = plan(&op, &t);
            let cut: Vec<&Step> = p.steps.iter().filter(|s| !s.rapid).collect();
            // along the profile (past the facing cut and before the move off), the nose just
            // touches the part everywhere: its middle is one nose radius from it
            let mut checked = 0;
            let drawn = [[0.0, 0.0], [0.0, 10.0], [-10.0, 10.0], [-20.0, 20.0], [-40.0, 20.0]];
            for w in cut.windows(2).filter(|w| w[1].z < -0.5 && w[1].z > -39.0 && w[0].z <= 0.0) {
                for s in 0..=10 {
                    let f = s as f64 / 10.0;
                    let centre = [w[0].z + (w[1].z - w[0].z) * f + nose, w[0].r + (w[1].r - w[0].r) * f + nose];
                    // how far the middle of the nose is from the part as drawn
                    let c = drawn.windows(2).map(|l| {
                        let (d, v) = ([l[1][0] - l[0][0], l[1][1] - l[0][1]], [centre[0] - l[0][0], centre[1] - l[0][1]]);
                        let t = ((v[0] * d[0] + v[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0);
                        (v[0] - t * d[0]).hypot(v[1] - t * d[1])
                    }).fold(f64::MAX, f64::min);
                    assert!((c - nose).abs() < 0.02, "nose {nose} at {centre:?}: {c}");
                    assert!(clearance(&reach, centre, true) > nose - 0.05);
                    checked += 1;
                }
            }
            assert!(checked > 30);
            // on the straight diameters the program is what it would be for a sharp tool
            assert!(cut.windows(2).any(|w| (w[0].r - 10.0).abs() < 0.005 && (w[1].r - 10.0).abs() < 0.005 && w[0].z - w[1].z > 5.0), "{:?}", cut.iter().map(|s| (s.z, s.r)).collect::<Vec<_>>());
            // on the taper it is not: the corner of the tool is 0.41 of the nose radius further along
            let on_taper = cut.windows(2).find(|w| w[0].r <= 15.0 && w[1].r >= 15.0 && w[1].r - w[0].r > 1.0 && w[0].z < -5.0).map(|w| {
                let f = (15.0 - w[0].r) / (w[1].r - w[0].r);
                w[0].z + (w[1].z - w[0].z) * f
            });
            let shift = on_taper.unwrap() - (-15.0);
            assert!((shift + nose * (1.0 - (std::f64::consts::FRAC_PI_8).tan())).abs() < 0.015, "nose {nose}: {shift}");
        }
        // a sharp tool on the same path would leave the taper oversize by that much: with
        // compensation off the program is the profile itself
        let off = plan(&TurnOp { comp: NoseComp::Off, ..TurnOp::new(TurnKind::Finish) }, &t);
        assert!(off.steps.iter().any(|s| !s.rapid && (s.z + 20.0).abs() < 0.06 && (s.r - 20.0).abs() < 0.06));
    }

    #[test]
    fn a_round_nose_is_allowed_for_in_a_bore() {
        let j = bush();
        let t = j.turn.as_ref().unwrap();
        let op = TurnOp { hole: 12.0, nose: 0.4, ..TurnOp::new(TurnKind::BoreFinish) };
        let p = plan(&op, t);
        assert!(p.note.is_none(), "{:?}", p.note);
        let cut: Vec<&Step> = p.steps.iter().filter(|s| !s.rapid).collect();
        // in a bore the corner of the tool is outwards of the nose's middle
        let inside = t.bore_reach();
        for w in cut.windows(2).filter(|w| w[1].z < -0.5 && w[1].z > -19.0) {
            let centre = [w[1].z + 0.4, w[1].r - 0.4];
            let c = clearance(&inside[..(20.0 / CELL) as usize], centre, false);
            assert!((c - 0.4).abs() < 0.03, "{centre:?}: {c}");
        }
        // along the 20 bore the program says 20, and it faces the shoulder at Z-20 in to the hole
        assert!(cut.iter().any(|s| (s.r - 10.0).abs() < 1e-6 && s.z < -5.0));
        let last = cut[cut.len() - 2];
        assert!((last.z + 20.0).abs() < 0.06 && (last.r - 6.4).abs() < 1e-6, "{last:?}");
    }

    #[test]
    fn the_control_can_be_left_to_do_it() {
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = vec![TurnOp { comp: NoseComp::Control, ..TurnOp::new(TurnKind::Finish) }];
        let text = post(&j).text;
        // on with the first cut, off with the move away, and the profile itself in between
        assert!(text.contains("G42 G1 Z0. F0.1") && text.contains("G40 G0 "), "{text}");
        assert!(text.contains("Z-30.\nX30.") || text.contains("Z-30.\nG1 X30."), "{text}");
        check(&text);
        let mut b = bush();
        b.turn.as_mut().unwrap().ops = vec![TurnOp { hole: 12.0, comp: NoseComp::Control, ..TurnOp::new(TurnKind::BoreFinish) }];
        let text = post(&b).text;
        assert!(text.contains("G41 G1") && text.contains("G40 G0 "), "{text}");
        check(&text);
    }

    #[test]
    fn driven_tools_drill_and_mill_with_the_spindle_as_an_axis() {
        use crate::gcode::interp::{MODE_LIVE_AXIAL, MODE_LIVE_RADIAL};
        // the stepped shaft: 20 diameter at the front for 30 mm, then 30 diameter
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp::new(TurnKind::Rough),
            TurnOp { across: 17.0, depth: 6.0, cut_depth: 3.0, ..TurnOp::new(TurnKind::Flats) },
            TurnOp { circle: 10.0, width: 3.0, tool_name: "3MM AXIAL DRILL - LIVE".into(), depth: 6.0, ..TurnOp::new(TurnKind::EndDrill) },
            TurnOp { at_z: -40.0, count: 2, depth: 8.0, ..TurnOp::new(TurnKind::CrossDrill) },
            TurnOp { at_z: -32.0, to_z: -46.0, angle: 90.0, ..TurnOp::new(TurnKind::Keyway) },
            TurnOp::new(TurnKind::PartOff),
        ];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some()));
        let text = &posted.text;
        // each driven tool: spindle stopped and held, feeds by the minute, tool on; then all put back
        assert_eq!(text.matches("M5\nM154\nG98\nM133 P").count(), 4);
        assert_eq!(text.matches("M135\nM155\nG99\n").count(), 4);
        assert!(text.contains("G17 G112") && text.contains("G113") && text.contains("G87 X14. R-3. Q3. F60.") && text.contains("G83 Z-6. R-3. Q3. F80."));
        let a = check(text);
        assert!(a.stats.lathe && a.stats.live_tooling);
        // (the lathe viewer lays moves out as [z, y, x]; under G112 x and y are plain distances)
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        // the hexagon: 17 across flats with a 10 mm cutter, so its middle never comes nearer than 13.5 to a flat
        let hex: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 12 && s.to[0] < -0.5).collect();
        assert!(hex.len() >= 12 && hex.iter().all(|s| s.mode == MODE_LIVE_AXIAL));
        for s in &hex {
            let furthest = (0..6).map(|k| (k as f64 * 60.0).to_radians()).map(|t| s.to[2] * t.cos() + s.to[1] * t.sin()).fold(f64::MIN, f64::max);
            assert!(furthest >= 8.5 + 5.0 - 1e-3, "{:?}", s.to);
        }
        assert!((hex.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min) + 6.0).abs() < 1e-6);
        // four holes in the end on a 10 mm circle, at 45, 135, 225 and 315 degrees
        let ends: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 11).collect();
        assert!(ends.iter().all(|s| s.mode == MODE_LIVE_AXIAL && (s.to[2] - 5.0).abs() < 1e-6));
        let mut at: Vec<i64> = ends.iter().map(|s| s.rot_to[0].round() as i64).collect();
        at.dedup();
        assert_eq!(at, vec![45, 135, 225, 315]);
        assert!((ends.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min) + 6.0).abs() < 1e-6);
        // two cross holes in the 30 diameter at Z-40, 8 deep: down to a radius of 7
        let cross: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 10).collect();
        assert!(cross.iter().all(|s| s.mode == MODE_LIVE_RADIAL && (s.to[0] + 40.0).abs() < 1e-6));
        assert!((cross.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 7.0).abs() < 1e-6);
        let mut at: Vec<i64> = cross.iter().map(|s| s.rot_to[0].round() as i64).collect();
        at.dedup();
        assert_eq!(at, vec![0, 180]);
        // the keyway: 3 deep in the 30 diameter, from Z-32 to Z-46, at 90 degrees
        let key: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 13).collect();
        assert!(key.iter().all(|s| s.mode == MODE_LIVE_RADIAL && s.rot_to[0] == 90.0 && s.to[0] <= -32.0 + 1e-6 && s.to[0] >= -46.0 - 1e-6));
        assert!((key.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 12.0).abs() < 1e-6);
        // things that cannot be: holes off the face, flats bigger than the bar, a hole past the end
        let t = j.turn.as_ref().unwrap();
        assert!(plan(&TurnOp { circle: 30.0, ..TurnOp::new(TurnKind::EndDrill) }, t).note.is_some());
        assert!(plan(&TurnOp { across: 40.0, ..TurnOp::new(TurnKind::Flats) }, t).note.is_some());
        assert!(plan(&TurnOp { at_z: -80.0, ..TurnOp::new(TurnKind::CrossDrill) }, t).note.is_some());
        // a single flat is one straight pass, 6 from the centre with the cutter's middle at 11
        let one = plan(&TurnOp { count: 1, across: 12.0, cut_depth: 10.0, ..TurnOp::new(TurnKind::Flats) }, t);
        assert!(one.live.iter().any(|l| l.starts_with("G0 X11. Y")) && one.live.iter().filter(|l| l.starts_with("G1 X11. Y")).count() == 1, "{:?}", one.live);
    }

    #[test]
    fn work_at_the_sub_spindle_is_planned_from_the_other_end() {
        // the stepped shaft, 50 long: 20 diameter for 20 mm at the front, a groove, 20 again, then 30 diameter for the last 20
        let mut j = shaft();
        let t = j.turn.as_ref().unwrap().clone();
        // seen from the back the 30 diameter comes first
        let back = t.as_back();
        assert!((back.length() - t.length()).abs() < 0.06);
        assert!((back.radius(-5.0) - 15.0).abs() < 1e-6 && (back.radius(-25.0) - 10.0).abs() < 1e-6 && (back.radius(-45.0) - 10.0).abs() < 1e-6 && (t.radius(-5.0) - 10.0).abs() < 1e-6);
        // a job kept from before has no second profile: it is read from the first, end for end
        let mut old = t.clone();
        old.back_profile.clear();
        assert!((old.as_back().radius(-5.0) - 15.0).abs() < 1e-6 && (old.as_back().radius(-45.0) - 10.0).abs() < 1e-6);
        // ---- front turned, picked up, parted off, then the back faced and turned at the sub-spindle
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp::new(TurnKind::Rough),
            TurnOp::new(TurnKind::SubPickup),
            TurnOp::new(TurnKind::PartOff),
            TurnOp::new(TurnKind::SubReturn),
            TurnOp { name: "Back face".into(), tool: 11, ..TurnOp::new(TurnKind::Face) },
            TurnOp { name: "Back rough".into(), tool: 12, ..TurnOp::new(TurnKind::Rough) },
            TurnOp::new(TurnKind::MainSpindle),
        ];
        let turn = j.turn.as_ref().unwrap();
        assert!(!turn.on_back(3) && turn.on_back(4) && turn.on_back(5) && turn.on_back(6) && !turn.on_back(7));
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        // parted off half a millimetre long, for the back to be faced: the 3 mm blade's left edge at Z-53.5
        assert!(text.contains("( PART OFF )") && text.lines().any(|l| l.starts_with("G0") && l.contains("Z-53.5")), "{text}");
        assert!(text.contains("G14\n( BACK FACE AT Z-50. )\n"));
        let a = check(text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // (moves are laid out as [z, y, x]) in the program the back is written from its own Z0...
        let face_line = text.lines().position(|l| l == "( BACK FACE )").unwrap();
        let rough_line = text.lines().position(|l| l == "( BACK ROUGH )").unwrap();
        let written: Vec<&str> = text.lines().skip(face_line).take_while(|l| !l.starts_with("M9")).filter(|l| l.starts_with("G0") || l.starts_with("G1")).collect();
        assert!(written.iter().any(|l| l.contains("Z0.")) && !written.iter().any(|l| l.contains("Z-5")), "{written:?}");
        // ...and drawn where it is on the part: the facing at its back end, Z-50, taking off the half millimetre left there
        let cuts = |from: usize, to: usize| a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && s.line > from && s.line < to).collect::<Vec<_>>();
        let facing = cuts(face_line, rough_line);
        assert!(!facing.is_empty() && facing.iter().all(|s| s.to[0] <= -49.9 && s.to[0] >= -50.6), "{:?}", facing.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min));
        // the back is roughed over its own shape: down to the 30 diameter for the 20 mm nearest the back,
        // and nowhere into it; it does not take the front's 20 diameter for its own
        let end = text.lines().count();
        let roughing = cuts(rough_line, end);
        assert!(!roughing.is_empty());
        let near_back: Vec<f64> = roughing.iter().filter(|s| s.to[0].min(s.from[0]) < -30.5).map(|s| s.to[2].min(s.from[2])).collect();
        assert!(!near_back.is_empty() && near_back.iter().all(|r| *r >= 15.0 - 1e-6), "{:?}", near_back.iter().copied().fold(f64::MAX, f64::min));
        assert!(roughing.iter().all(|s| s.to[0] <= -18.0 && s.to[0] >= -51.0 || s.to[2] >= 15.0), "{:?}", roughing.iter().map(|s| s.to[0]).fold(f64::MIN, f64::max));
        // the front, before the hand-over, is as it always was
        let front = cuts(0, text.lines().position(|l| l.starts_with("M111")).unwrap());
        assert!(front.iter().all(|s| s.to[0] > -51.0) && front.iter().any(|s| s.to[2] < 10.6));
        // ---- with no hand-over, parting off leaves nothing extra
        j.turn.as_mut().unwrap().ops = vec![TurnOp::new(TurnKind::PartOff)];
        assert!(post(&j).text.lines().any(|l| l.starts_with("G0") && l.contains("Z-53. ")));
    }

    #[test]
    fn more_turning_toolpaths() {
        // the stepped shaft: 20 diameter at the front, 30 diameter from Z-30 to Z-50
        let mut j = shaft();
        let t = j.turn.as_ref().unwrap().clone();
        // ---- a groove in the face, from 6 to 16 diameter, 2 deep, with a 3 mm blade
        let face = plan(&TurnOp { circle: 6.0, span: 5.0, depth: 2.0, ..TurnOp::new(TurnKind::GrooveFace) }, &t);
        assert!(face.note.is_none(), "{:?}", face.note);
        let cuts: Vec<&Step> = face.steps.iter().filter(|s| !s.rapid).collect();
        // the blade's inner edge from 3 out to 5 from the centre (so its outer edge reaches 8), each plunge to Z-2
        assert!(cuts.iter().all(|s| (s.z + 2.0).abs() < 1e-9 && s.r >= 3.0 - 1e-9 && s.r <= 5.0 + 1e-9));
        assert!(cuts.iter().any(|s| (s.r - 3.0).abs() < 1e-9) && cuts.iter().any(|s| (s.r - 5.0).abs() < 1e-9));
        assert!(plan(&TurnOp { circle: 18.0, span: 5.0, ..TurnOp::new(TurnKind::GrooveFace) }, &t).note.unwrap().contains("does not fit"));
        // ---- a knurl pressed 0.4 into the 20 diameter from Z-5 to Z-15
        let knurl = plan(&TurnOp { at_z: -5.0, to_z: -15.0, ..TurnOp::new(TurnKind::Knurl) }, &t);
        let cuts: Vec<&Step> = knurl.steps.iter().filter(|s| !s.rapid).collect();
        assert!((cuts[0].r - 9.6).abs() < 1e-6 && (cuts[0].z + 5.0).abs() < 1e-9 && (cuts[1].z + 15.0).abs() < 1e-9 && (cuts[1].r - 9.6).abs() < 1e-6);
        // ---- on the centre line: a tap leaves it to the cycle, a reamer feeds in and out
        j.turn.as_mut().unwrap().ops = vec![TurnOp::new(TurnKind::Drill), TurnOp::new(TurnKind::Tap), TurnOp::new(TurnKind::Ream), TurnOp { at_z: -5.0, to_z: -15.0, ..TurnOp::new(TurnKind::Knurl) }, TurnOp { circle: 6.0, span: 5.0, ..TurnOp::new(TurnKind::GrooveFace) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        assert!(text.contains("G97 S400 M3") && text.contains("G84 Z-15. R3. F1.25\nG80"), "{text}");
        assert!(text.contains("G97 S300 M3") && text.contains("G1 Z-20. F0.2") && text.contains("G97 S150 M3"));
        let a = check(text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // ---- a two-start thread: the lead is twice the pitch, and it is cut twice, a pitch apart
        let two = TurnOp { starts: 2, pitch: 1.5, thread_from: 0.0, thread_to: -12.0, ..TurnOp::new(TurnKind::Thread) };
        let p = plan(&two, &t);
        assert_eq!(p.thread.as_ref().unwrap().2, 3.0);
        assert!(p.thread_starts.len() == 2 && (p.thread_starts[1] - p.thread_starts[0] - 1.5).abs() < 1e-9);
        // ---- a taper thread, 1.79 degrees a side: smaller at the front, by the tangent times its length
        let pipe = TurnOp { taper: 1.79, thread_from: 0.0, thread_to: -12.0, ..TurnOp::new(TurnKind::Thread) };
        j.turn.as_mut().unwrap().ops = vec![two, pipe];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let threads: Vec<&str> = posted.text.lines().filter(|l| l.starts_with("G92")).collect();
        assert_eq!(threads.len(), 3);
        assert!(threads[0].ends_with("F3.") && threads[1].ends_with("F3.") && !threads[0].contains(" R"), "{threads:?}");
        let r: f64 = threads[2].split(" R").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
        let begins = plan(&TurnOp { taper: 1.79, thread_from: 0.0, thread_to: -12.0, ..TurnOp::new(TurnKind::Thread) }, &t).thread_starts[0];
        assert!((r + (begins + 12.0) * 1.79f64.to_radians().tan()).abs() < 1e-3 && r < 0.0, "{r}");
        check(&posted.text);
    }

    #[test]
    fn a_groove_inside_a_bore() {
        let mut j = bush();
        let t = j.turn.as_ref().unwrap().clone();
        let bore = t.bore_reach()[(7.0 / CELL) as usize] as f64;
        assert!(bore > 1.0);
        // 4 mm wide from Z-5 to Z-9, 1.5 deep, with the 3 mm blade: two plunges outwards from the bore
        let op = TurnOp { at_z: -5.0, to_z: -9.0, depth: 1.5, ..TurnOp::new(TurnKind::GrooveIn) };
        let p = plan(&op, &t);
        assert!(p.note.is_none(), "{:?}", p.note);
        let cuts: Vec<&Step> = p.steps.iter().filter(|s| !s.rapid).collect();
        assert!(cuts.len() == 2 && cuts.iter().all(|s| (s.r - (bore + 1.5)).abs() < 1e-6));
        // the blade's left edge at Z-9, then at Z-8, so its right edge reaches Z-5
        assert!((cuts[0].z + 9.0).abs() < 1e-9 && (cuts[1].z + 8.0).abs() < 1e-9);
        // in and out along the bore, clear of its wall
        assert!(p.steps.iter().filter(|s| s.rapid && s.z < 0.0).all(|s| s.r < bore));
        j.turn.as_mut().unwrap().ops = vec![op.clone()];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        check(&posted.text);
        // narrower than the blade, or where there is no bore, it says so
        assert!(plan(&TurnOp { at_z: -5.0, to_z: -7.0, ..op.clone() }, &t).note.unwrap().contains("narrower"));
        assert!(plan(&op, shaft().turn.as_ref().unwrap()).note.unwrap().contains("no bore"));
    }

    #[test]
    fn more_driven_tool_work_and_machine_entries() {
        use crate::gcode::interp::{MODE_LIVE_AXIAL, MODE_LIVE_RADIAL};
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = vec![
            // tapped holes: M6 x 1 across the 30 diameter and in the end, at 500 rpm
            TurnOp { tap: true, pitch: 1.0, rpm: 500.0, at_z: -40.0, depth: 8.0, ..TurnOp::new(TurnKind::CrossDrill) },
            TurnOp { tap: true, pitch: 1.0, rpm: 500.0, circle: 12.0, depth: 8.0, ..TurnOp::new(TurnKind::EndDrill) },
            // a keyway that winds a quarter turn round the part as it goes along
            TurnOp { at_z: -34.0, to_z: -46.0, sweep: 90.0, depth: 2.0, cut_depth: 2.0, angle: 10.0, ..TurnOp::new(TurnKind::Keyway) },
            // a slot a third of the way round a 12 mm circle on the face, and a ring all the way round
            TurnOp { circle: 12.0, sweep: 120.0, depth: 2.0, cut_depth: 1.0, ..TurnOp::new(TurnKind::FaceSlot) },
            TurnOp { circle: 12.0, sweep: 360.0, depth: 1.0, cut_depth: 1.0, tool: 23, ..TurnOp::new(TurnKind::FaceSlot) },
        ];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        // the feed is the pitch for every turn of the tool: 500 mm a minute
        assert!(text.contains("G88 X") && text.contains("G84 Z-8. R-3. F500.") && text.lines().any(|l| l.starts_with("G88") && l.ends_with("F500.")), "{text}");
        assert!(text.contains("G1 Z-46. C100. F"));
        let a = check(text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        // (moves are laid out as [z, y, x]) the winding keyway turns the spindle as it goes along
        let key: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 13).collect();
        assert!(key.iter().all(|s| s.mode == MODE_LIVE_RADIAL) && key.iter().any(|s| (s.rot_to[0] - s.rot_from[0]).abs() > 80.0 && (s.to[0] - s.from[0]).abs() > 11.0));
        // the face slot: the middle of the cutter 6 from the centre all along, from 0 to 120 degrees and back
        let slot: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 15 && s.to[0] < -0.5).collect();
        assert!(!slot.is_empty() && slot.iter().all(|s| s.mode == MODE_LIVE_AXIAL && (s.to[2].hypot(s.to[1]) - 6.0).abs() < 0.01));
        let angle = |s: &crate::gcode::interp::Segment| s.to[1].atan2(s.to[2]).to_degrees();
        assert!(slot.iter().all(|s| angle(s) > -0.1 && angle(s) < 120.1) && slot.iter().any(|s| angle(s) > 119.0) && slot.iter().any(|s| (s.to[0] + 2.0).abs() < 1e-6 && angle(s) < 1.0));
        // the ring goes right round
        let ring: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 23 && s.to[0] < -0.5).collect();
        assert!(ring.iter().any(|s| angle(s) < -170.0) && ring.iter().any(|s| angle(s) > 170.0) && ring.iter().all(|s| (s.to[2].hypot(s.to[1]) - 6.0).abs() < 0.01));
        assert!(plan(&TurnOp { circle: 30.0, ..TurnOp::new(TurnKind::FaceSlot) }, j.turn.as_ref().unwrap()).note.unwrap().contains("does not fit"));
        // ---- the sub-spindle, the bar feed and the parts catcher are entries in the list
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp::new(TurnKind::BarFeed),
            TurnOp::new(TurnKind::Face),
            TurnOp::new(TurnKind::CatcherOut),
            TurnOp::new(TurnKind::SubPickup),
            TurnOp::new(TurnKind::PartOff),
            TurnOp::new(TurnKind::CatcherIn),
            TurnOp::new(TurnKind::SubReturn),
            TurnOp::new(TurnKind::MainSpindle),
        ];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        let order: Vec<usize> = ["M11\n", "M10\n", "M36\n", "M111\n", "G1 B-300. F500.\nM110\n", "( PART OFF )", "M37\n", "G0 B0.\nG14\n", "G15\n"].iter().map(|w| text.find(w).unwrap_or_else(|| panic!("no {w:?} in\n{text}"))).collect();
        assert!(order.windows(2).all(|w| w[0] < w[1]), "{order:?}");
        assert!(posted.summary.iter().all(|s| s.is_some()));
        let a = check(text);
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error));
        // every code it uses is one the simulator knows: nothing reported
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(8).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // a machine with other codes has them written instead; with none, the program stops and says what to do
        let t = j.turn.as_mut().unwrap();
        t.chuck_open = "M69".into();
        t.catcher_out = String::new();
        let other = post(&j).text;
        assert!(other.contains("M69\n") && !other.contains("M11\n") && other.contains("M0 ( PUT THE PARTS CATCHER OUT )") && !other.contains("M36"), "{other}");
    }

    #[test]
    fn keyways_and_side_pockets_can_be_cut_trochoidally() {
        use crate::gcode::interp::MODE_LIVE_RADIAL;
        // the stepped shaft: its 30 diameter runs from Z-30 to Z-50
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = vec![
            // an 8 mm keyway with the 5 mm cutter, 3 deep in one go
            TurnOp { at_z: -34.0, to_z: -46.0, slot: 8.0, depth: 3.0, cut_depth: 3.0, ..TurnOp::new(TurnKind::Keyway) },
            // a pocket 20 wide and 14 long with the 8 mm cutter, at 90 degrees
            TurnOp { span: 20.0, at_z: -33.0, to_z: -47.0, depth: 2.0, cut_depth: 1.0, angle: 90.0, trochoidal: true, ..TurnOp::new(TurnKind::SidePocket) },
        ];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = check(&posted.text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert!(a.stats.live_tooling && a.stats.y_axis);
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        assert!(cuts.iter().all(|s| s.mode == MODE_LIVE_RADIAL));
        // (moves are laid out as [z, y, x])
        // ---- the keyway: the cutter's middle within 1.5 of the slot's line, and no further along than its ends
        let key: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 13).collect();
        assert!(key.iter().all(|s| s.to[1].abs() <= 1.5 + 1e-3 && s.to[0] <= -32.5 + 1e-3 && s.to[0] >= -47.5 - 1e-3), "{:?}", key.iter().map(|s| s.to[1].abs()).fold(0.0, f64::max));
        assert!((key.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 12.0).abs() < 1e-6);
        // it reaches both walls and both ends
        assert!(key.iter().any(|s| s.to[1] > 1.49) && key.iter().any(|s| s.to[1] < -1.49) && key.iter().any(|s| s.to[0] > -32.6) && key.iter().any(|s| s.to[0] < -47.4));
        // down a spiral: it never goes deeper into the part without moving sideways as well
        assert!(key.iter().filter(|s| s.to[2] < s.from[2] - 1e-9 && s.from[2] <= 15.0 + 1e-9).all(|s| (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]) > 0.3));
        // in circles: a 1.5 mm circle every 0.75 mm along 12 mm, as arcs
        let text = &posted.text;
        let arcs = text.lines().filter(|l| l.starts_with("G3 ") && l.contains("J1.5")).count();
        assert!(arcs >= 17, "{arcs}");
        // ---- the pocket: the cutter's middle 4 inside every wall, the floor 13 from the centre
        let pocket: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 14).collect();
        assert!(pocket.iter().all(|s| s.rot_to[0] == 90.0 && s.to[1].abs() <= 6.0 + 1e-3 && s.to[0] <= -37.0 + 1e-3 && s.to[0] >= -43.0 - 1e-3));
        assert!((pocket.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 13.0).abs() < 1e-6);
        for (y, z) in [(6.0, -37.0), (6.0, -43.0), (-6.0, -37.0), (-6.0, -43.0)] {
            assert!(pocket.iter().any(|s| (s.to[1] - y).abs() < 1e-6 && (s.to[0] - z).abs() < 1e-6), "{y} {z}");
        }
        // two lanes of 3 mm circles, and nowhere inside the walls left uncut: every point the
        // cutter's middle may be is within the cutter's radius of somewhere it went at full depth
        assert!(text.lines().any(|l| l.starts_with("G3 ") && l.contains("J3.")));
        let floor: Vec<([f64; 2], [f64; 2])> = pocket.iter().filter(|s| (s.to[2] - 13.0).abs() < 1e-6 && (s.from[2] - 13.0).abs() < 1e-6).map(|s| ([s.from[1], s.from[0]], [s.to[1], s.to[0]])).collect();
        let near = |q: [f64; 2], a: [f64; 2], b: [f64; 2]| {
            let (d, w) = ([b[0] - a[0], b[1] - a[1]], [q[0] - a[0], q[1] - a[1]]);
            let t = if d[0] * d[0] + d[1] * d[1] > 1e-12 { ((w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0) } else { 0.0 };
            (w[0] - d[0] * t).hypot(w[1] - d[1] * t)
        };
        for iy in -10..=10 {
            for iz in -7..=7 {
                let q = [iy as f64, -40.0 + iz as f64];
                // (the corners themselves are rounded to the cutter's radius, as in any pocket)
                if ((q[0].abs() - 6.0).max(0.0)).hypot(((q[1] + 40.0).abs() - 3.0).max(0.0)) > 4.0 {
                    continue;
                }
                assert!(floor.iter().any(|c| near(q, c.0, c.1) <= 4.0 + 0.05), "{q:?} is left standing");
            }
        }
        // an ordinary keyway is as it was: straight along Y0
        let plain = plan(&TurnOp { at_z: -34.0, to_z: -46.0, slot: 5.0, ..TurnOp::new(TurnKind::Keyway) }, j.turn.as_ref().unwrap());
        assert!(plain.live.iter().all(|l| !l.starts_with("G3")) && plain.live.iter().any(|l| l.contains("Y0.")));
    }

    #[test]
    fn side_flats_and_milled_flats_can_be_cut_trochoidally() {
        use crate::gcode::interp::{MODE_LIVE_AXIAL, MODE_LIVE_RADIAL};
        // the stepped shaft: 20 diameter at the front, its 30 diameter from Z-30 to Z-50
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = vec![
            // two flats 24 apart in the middle of the 30 diameter, in one level
            TurnOp { across: 24.0, at_z: -34.0, to_z: -46.0, cut_depth: 3.0, trochoidal: true, ..TurnOp::new(TurnKind::SideFlat) },
            // a 16 mm hexagon on the end, 6 deep in one level
            TurnOp { across: 16.0, depth: 6.0, cut_depth: 6.0, count: 6, trochoidal: true, ..TurnOp::new(TurnKind::Flats) },
            // and a single flat 8 from the centre
            TurnOp { across: 16.0, depth: 6.0, cut_depth: 6.0, count: 1, angle: 90.0, trochoidal: true, tool: 9, ..TurnOp::new(TurnKind::Flats) },
        ];
        let flats_tool = TurnOp::new(TurnKind::Flats);
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = check(&posted.text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        // (moves are laid out as [z, y, x])
        // ---- the side flats: the 8 mm cutter's middle stays 4 inside each end, and never below the flat
        let side: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 14).collect();
        assert!(!side.is_empty() && side.iter().all(|s| s.mode == MODE_LIVE_RADIAL));
        assert!(side.iter().all(|s| s.to[0] <= -38.0 + 1e-3 && s.to[0] >= -42.0 - 1e-3 && s.to[2] >= 12.0 - 1e-6));
        assert!((side.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 12.0).abs() < 1e-6);
        // it goes down only clear of the part: the cutter's edge outside the 30 diameter
        for s in side.iter().filter(|s| s.to[2] < s.from[2] - 1e-9) {
            assert!(s.to[1].abs() - 4.0 >= 9.0 - 1e-6, "{:?}", s.to);
        }
        // both ends are squared up by a straight pass right across, and both angles are cut
        for z in [-38.0, -42.0] {
            assert!(side.iter().any(|s| (s.to[0] - z).abs() < 1e-6 && (s.from[0] - z).abs() < 1e-6 && (s.to[1] - s.from[1]).abs() > 25.0), "{z}");
        }
        let mut at: Vec<i64> = side.iter().map(|s| s.rot_to[0].round() as i64).collect();
        at.dedup();
        assert_eq!(at, vec![0, 180]);
        assert!(posted.text.lines().any(|l| l.starts_with("G3 Y") && l.contains("K-2.")));
        // nothing on the flat is missed: every point of it is under the cutter at some time
        let floor: Vec<([f64; 2], [f64; 2])> = side.iter().filter(|s| s.rot_to[0] == 0.0 && (s.to[2] - 12.0).abs() < 1e-6 && (s.from[2] - 12.0).abs() < 1e-6).map(|s| ([s.from[1], s.from[0]], [s.to[1], s.to[0]])).collect();
        let near = |q: [f64; 2], a: [f64; 2], b: [f64; 2]| {
            let (d, w) = ([b[0] - a[0], b[1] - a[1]], [q[0] - a[0], q[1] - a[1]]);
            let t = if d[0] * d[0] + d[1] * d[1] > 1e-12 { ((w[0] * d[0] + w[1] * d[1]) / (d[0] * d[0] + d[1] * d[1])).clamp(0.0, 1.0) } else { 0.0 };
            (w[0] - d[0] * t).hypot(w[1] - d[1] * t)
        };
        for iy in -9..=9 {
            for iz in 0..=12 {
                let q = [iy as f64, -34.0 - iz as f64];
                assert!(floor.iter().any(|c| near(q, c.0, c.1) <= 4.0 + 0.05), "{q:?} is left standing");
            }
        }
        // ---- the hexagon: the cutter's middle never nearer the centre than the flats and its radius
        let r = flats_tool.width / 2.0;
        let hex: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == flats_tool.tool).collect();
        assert!(!hex.is_empty() && hex.iter().all(|s| s.mode == MODE_LIVE_AXIAL));
        let from_flats = |s: &crate::gcode::interp::Segment| (0..6).map(|k| { let t = (k as f64 * 60.0).to_radians(); s.to[2] * t.cos() + s.to[1] * t.sin() }).fold(f64::MIN, f64::max);
        let deep: Vec<&&&crate::gcode::interp::Segment> = hex.iter().filter(|s| s.to[0] < -5.9).collect();
        let nearest = deep.iter().map(|s| from_flats(s)).fold(f64::MAX, f64::min);
        assert!((nearest - (8.0 + r)).abs() < 0.02, "{nearest}");
        // in circles, and then all six corners of the finishing pass
        assert!(posted.text.lines().filter(|l| l.starts_with("G3 X")).count() > 30);
        let corner = (8.0 + r) / 30.0f64.to_radians().cos();
        for k in 0..6 {
            let t = (30.0 + 60.0 * k as f64).to_radians();
            assert!(deep.iter().any(|s| (s.to[2] - corner * t.cos()).abs() < 1e-3 && (s.to[1] - corner * t.sin()).abs() < 1e-3), "corner {k}");
        }
        // ---- the single flat at 90 degrees: never nearer than 8 and the radius, and right along it at that
        let one: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 9 && s.to[0] < -5.9).collect();
        assert!(!one.is_empty() && one.iter().all(|s| s.to[1] >= 8.0 + r - 1e-3), "{:?}", one.iter().map(|s| s.to[1]).fold(f64::MAX, f64::min));
        assert!(one.iter().any(|s| (s.to[1] - (8.0 + r)).abs() < 1e-3 && (s.from[1] - (8.0 + r)).abs() < 1e-3 && (s.to[2] - s.from[2]).abs() > 10.0));
    }

    #[test]
    fn the_y_axis_mills_flats_and_pockets_in_the_side() {
        use crate::gcode::interp::MODE_LIVE_RADIAL;
        // the stepped shaft: its 30 diameter runs from Z-30 to Z-50
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp { across: 24.0, at_z: -34.0, to_z: -46.0, cut_depth: 3.0, ..TurnOp::new(TurnKind::SideFlat) },
            TurnOp { span: 12.0, at_z: -33.0, to_z: -47.0, depth: 2.0, cut_depth: 1.0, angle: 90.0, ..TurnOp::new(TurnKind::SidePocket) },
            TurnOp { at_z: -40.0, y_off: 6.0, depth: 5.0, angle: 270.0, ..TurnOp::new(TurnKind::CrossDrill) },
        ];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some()));
        let a = check(&posted.text);
        assert!(a.stats.live_tooling && a.stats.y_axis);
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        assert!(cuts.iter().all(|s| s.mode == MODE_LIVE_RADIAL));
        // (moves are laid out as [z, y, x])
        // ---- two flats 24 apart: the tool's end comes down to 12 from the centre, at 0 and 180 degrees
        let flat: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 14 && s.rot_to[0] != 90.0).collect();
        assert!((flat.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 12.0).abs() < 1e-6);
        let mut at: Vec<i64> = flat.iter().map(|s| s.rot_to[0].round() as i64).collect();
        at.dedup();
        assert_eq!(at, vec![0, 180]);
        // the tool's middle stays its radius inside each end of the flat, and crosses the whole
        // chord: 9 each side of centre at full depth, plus the tool and 2 mm
        assert!(flat.iter().all(|s| s.to[0] <= -38.0 + 1e-6 && s.to[0] >= -42.0 - 1e-6), "{:?}", flat.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min));
        let widest = flat.iter().filter(|s| (s.to[2] - 12.0).abs() < 1e-6).map(|s| s.to[1].abs()).fold(0.0, f64::max);
        assert!((widest - 15.0).abs() < 1e-3, "{widest}");
        // every cut across starts and ends clear of the part: at its ends the tool's edge is outside the 30 diameter
        for s in flat.iter().filter(|s| (s.from[1] - s.to[1]).abs() > 1.0) {
            for end in [s.from, s.to] {
                assert!(end[2].hypot(end[1].abs() - 4.0) >= 15.0 - 1e-6, "{end:?}");
            }
        }
        // ---- a pocket 14 long, 12 wide and 2 deep at 90 degrees: floor at 13 from the centre
        let pocket: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 14 && s.rot_to[0] == 90.0).collect();
        assert!((pocket.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - 13.0).abs() < 1e-6);
        // the 8 mm tool's middle keeps 4 inside every wall
        assert!(pocket.iter().all(|s| s.to[1].abs() <= 2.0 + 1e-6 && s.to[0] <= -37.0 + 1e-6 && s.to[0] >= -43.0 - 1e-6));
        assert!(pocket.iter().any(|s| (s.to[1] - 2.0).abs() < 1e-6) && pocket.iter().any(|s| (s.to[1] + 2.0).abs() < 1e-6));
        assert!(pocket.iter().any(|s| (s.to[0] + 37.0).abs() < 1e-6) && pocket.iter().any(|s| (s.to[0] + 43.0).abs() < 1e-6));
        // ---- a hole 6 off centre: it starts where the surface is there, 13.75 out, and goes 5 deep
        let hole: Vec<&&crate::gcode::interp::Segment> = cuts.iter().filter(|s| s.tool == 10).collect();
        assert!(hole.iter().all(|s| (s.to[1] - 6.0).abs() < 1e-6 && (s.to[0] + 40.0).abs() < 1e-6 && s.rot_to[0] == 270.0));
        let top = (15.0f64 * 15.0 - 36.0).sqrt();
        assert!((hole.iter().map(|s| s.to[2]).fold(f64::MAX, f64::min) - (top - 5.0)).abs() < 1e-3);
        // things that cannot be
        let t = j.turn.as_ref().unwrap();
        assert!(plan(&TurnOp { across: 40.0, at_z: -34.0, to_z: -46.0, ..TurnOp::new(TurnKind::SideFlat) }, t).note.is_some());
        assert!(plan(&TurnOp { at_z: -34.0, to_z: -38.0, across: 24.0, ..TurnOp::new(TurnKind::SideFlat) }, t).note.unwrap().contains("shorter"));
        assert!(plan(&TurnOp { span: 6.0, at_z: -33.0, to_z: -47.0, ..TurnOp::new(TurnKind::SidePocket) }, t).note.unwrap().contains("smaller"));
        assert!(plan(&TurnOp { span: 40.0, at_z: -33.0, to_z: -47.0, ..TurnOp::new(TurnKind::SidePocket) }, t).note.unwrap().contains("wider"));
        assert!(plan(&TurnOp { at_z: -40.0, y_off: 14.0, ..TurnOp::new(TurnKind::CrossDrill) }, t).note.unwrap().contains("misses"));
        // a flat that starts at the front face runs off the end of the part
        let front = plan(&TurnOp { across: 16.0, at_z: 0.0, to_z: -12.0, ..TurnOp::new(TurnKind::SideFlat) }, t);
        assert!(front.live.iter().any(|l| l == "G0 Z5."), "{:?}", &front.live[..4]);
    }

    /// A round bar 30 across and 40 long, lying along X, with a flat 10 from the
    /// axis on its +Z side over the middle 20 mm of its length.
    fn bar_with_a_flat() -> Geometry {
        let section = |flat: bool| -> Vec<[f32; 2]> {
            (0..144)
                .map(|k| {
                    let a = k as f64 / 144.0 * std::f64::consts::TAU;
                    // the angle is measured from +Z: the flat faces that way
                    let r = if flat && a.cos() > 10.0 / 15.0 { 10.0 / a.cos() } else { 15.0 };
                    [(r * a.sin()) as f32, (r * a.cos()) as f32]
                })
                .collect()
        };
        let mut m = mesh::Mesh::default();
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
        Geometry { model: Some(m), ..Default::default() }
    }

    #[test]
    fn a_model_is_put_on_the_spindle_without_being_mirrored() {
        let g = bar_with_a_flat();
        let m = g.model.as_ref().unwrap();
        let t = TurnJob::default();
        let on = t.on_the_spindle(m).unwrap();
        let (lo, hi) = on.bounds().unwrap();
        assert!((lo[0] + 40.0).abs() < 1e-4 && hi[0].abs() < 1e-4 && (hi[2] - 15.0).abs() < 1e-3);
        // turned end for end, the front is the other end and the part is the same part:
        // a triangle that wound one way round still does
        let wind = |m: &mesh::Mesh| {
            let t = m.tris[0].map(|p| p.map(|v| v as f64));
            let (u, v) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
            let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            // outwards from the axis, or inwards?
            (n[1] * t[0][1] + n[2] * t[0][2]).signum()
        };
        let flipped = TurnJob { flip: true, ..Default::default() }.on_the_spindle(m).unwrap();
        assert_eq!(wind(&on), wind(&flipped));
        assert!((flipped.bounds().unwrap().0[0] + 40.0).abs() < 1e-4);
        // about Y instead, the part is as long as it is across in Y
        let about_y = TurnJob { axis: 1, ..Default::default() }.on_the_spindle(m).unwrap();
        assert!((about_y.bounds().unwrap().0[0] + 30.0).abs() < 1e-3);
        assert_eq!(wind(&on), wind(&about_y));
    }

    #[test]
    fn free_form_milling_can_be_trochoidal() {
        use crate::gcode::interp::MODE_LIVE_RADIAL;
        // a 30 mm bar with a flat 10 from the axis, from Z-10 to Z-30
        let g = bar_with_a_flat();
        let mut t = TurnJob::default();
        t.rebuild(&g);
        let plain = TurnOp::new(TurnKind::FreeForm);
        let op = TurnOp { trochoidal: true, ..plain.clone() };
        let (usual, p) = (plan_with(&plain, &t, Some(&g)), plan_with(&op, &t, Some(&g)));
        assert!(p.note.is_none(), "{:?}", p.note);
        // circles take a good deal more travel than passes
        assert!(p.live_length > 2.0 * usual.live_length, "{} {}", p.live_length, usual.live_length);
        let mut j = Job { geometry: g.clone(), ..Default::default() };
        t.ops = vec![op.clone()];
        j.turn = Some(t.clone());
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = check(&posted.text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // (moves are laid out as [z, y, x], with the spindle's angle alongside)
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        assert!(!cuts.is_empty() && cuts.iter().all(|s| s.mode == MODE_LIVE_RADIAL && s.to[1] == 0.0));
        // going round in circles: the tool moves along the part and the spindle turns in the same move
        let both = cuts.iter().filter(|s| (s.to[0] - s.from[0]).abs() > 0.05 && (s.rot_to[0] - s.rot_from[0]).abs() > 0.05).count();
        assert!(both > cuts.len() / 2, "{both} of {}", cuts.len());
        // still only round the flat (give or take the ball and a circle's reach), never off the part
        assert!(cuts.iter().all(|s| s.to[0] <= -10.0 + 5.6 && s.to[0] >= -30.0 - 5.6 && s.to[0] <= 1e-9), "{:?}", cuts.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min));
        // never into the model
        let surface = |c: f64| {
            let cos = c.to_radians().cos();
            if cos > 10.0 / 15.0 { 10.0 / cos } else { 15.0 }
        };
        let (mut least, mut worst) = (f64::MAX, 0.0f64);
        for s in cuts.iter().filter(|s| s.to[0] < -14.0 && s.to[0] > -26.0) {
            least = least.min(s.to[2]);
            worst = worst.max(surface(s.rot_to[0] as f64) - s.to[2]);
        }
        assert!(worst < 0.15, "cuts {worst} into the model");
        // in layers of 2 mm as before, the last on the flat itself
        assert!((least - 10.0).abs() < 0.15, "{least}");
        assert!(cuts.iter().any(|s| (s.to[2] - 13.0).abs() < 0.02) && cuts.iter().any(|s| (s.to[2] - 11.0).abs() < 0.02));
        // and the whole flat is reached. Off to one side the 3 mm ball touches the flat with its
        // flank, so its tip is a little further out than the surface: 13 / cos C - 3 from the axis.
        // Wherever you look, the tool has been there within a millimetre and a half
        let tip = |c: f64| 13.0 / c.to_radians().cos() - 3.0;
        let down: Vec<[f64; 3]> = cuts.iter().map(|s| [s.to[0], (s.rot_to[0] as f64 + 180.0).rem_euclid(360.0) - 180.0, s.to[2]]).filter(|q| q[1].abs() < 40.0 && (tip(q[1]) - q[2]).abs() < 0.15).collect();
        for iz in 0..=12 {
            for ic in -6..=6 {
                let (z, c) = (-14.0 - iz as f64, ic as f64 * 5.0);
                assert!(down.iter().any(|q| (q[0] - z).hypot((q[1] - c).to_radians() * surface(c)) < 1.5), "nothing at Z{z} C{c}");
            }
        }
    }

    #[test]
    fn free_form_milling_follows_the_model_where_it_is_not_round() {
        use crate::gcode::interp::MODE_LIVE_RADIAL;
        let g = bar_with_a_flat();
        let mut t = TurnJob::default();
        t.rebuild(&g);
        assert!((t.radius(-20.0) - 15.0).abs() < 0.01);
        let op = TurnOp::new(TurnKind::FreeForm);
        let p = plan_with(&op, &t, Some(&g));
        assert!(p.note.is_none(), "{:?}", p.note);
        assert!(p.live_length > 50.0);
        let mut j = Job { geometry: g.clone(), ..Default::default() };
        t.ops = vec![op.clone()];
        j.turn = Some(t.clone());
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.text.contains("M154") && posted.text.contains("G19") && posted.text.contains(" C"));
        let a = check(&posted.text);
        assert!(a.stats.live_tooling);
        // (moves are laid out as [z, y, x], with the spindle's angle alongside)
        let cuts: Vec<&crate::gcode::interp::Segment> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).collect();
        assert!(!cuts.is_empty() && cuts.iter().all(|s| s.mode == MODE_LIVE_RADIAL && s.to[1] == 0.0));
        // only along the flat: nothing on the round ends of the bar (give or take the ball's reach)
        assert!(cuts.iter().all(|s| s.to[0] <= -10.0 + 3.1 && s.to[0] >= -30.0 - 3.1), "{:?}", cuts.iter().map(|s| s.to[0]).fold(f64::MAX, f64::min));
        // the surface the tool's tip should be on at a spindle angle: the flat, 10 from the axis
        // straight on and further off to each side, or the round of the bar
        let surface = |c: f64| {
            let cos = c.to_radians().cos();
            if cos > 10.0 / 15.0 { 10.0 / cos } else { 15.0 }
        };
        let (mut least, mut worst) = (f64::MAX, 0.0f64);
        for s in cuts.iter().filter(|s| s.to[0] < -14.0 && s.to[0] > -26.0) {
            let c = s.rot_to[0] as f64;
            least = least.min(s.to[2]);
            // never into the part, by more than the grid it is read on
            worst = worst.max(surface(c) - s.to[2]);
        }
        assert!(worst < 0.12, "cuts {worst} into the model");
        // in three layers of 2 mm, the last on the flat itself, facing the tool at C0
        assert!((least - 10.0).abs() < 0.12, "{least}");
        assert!(cuts.iter().any(|s| (s.to[2] - 13.0).abs() < 0.02) && cuts.iter().any(|s| (s.to[2] - 11.0).abs() < 0.02));
        let at_bottom: Vec<f64> = cuts.iter().filter(|s| s.to[2] < 10.1).map(|s| (s.rot_to[0] as f64).rem_euclid(360.0)).collect();
        assert!(at_bottom.iter().all(|c| *c < 12.0 || *c > 348.0), "{at_bottom:?}");
        // in lines along the part instead: every cut at one spindle angle
        let lines = plan_with(&TurnOp { along: true, ..op.clone() }, &t, Some(&g));
        assert!(lines.note.is_none() && lines.live.iter().filter(|l| l.starts_with("G1")).all(|l| !l.contains(" C")));
        // a round part has nothing for it, and a drawing does not say what is not round
        let round = shaft();
        assert!(plan_with(&op, round.turn.as_ref().unwrap(), Some(&round.geometry)).note.unwrap().contains("3D model"));
        assert!(plan(&op, &t).note.is_some());
    }

    /// The sample camshaft: a flange, a cam lobe and a round nose. Turning makes
    /// the round parts; free-form milling makes the cam.
    #[test]
    fn the_sample_camshaft_has_its_cam_milled() {
        let g = Geometry { model: Some(mesh::load("stl", include_bytes!("../../samples/camshaft.stl")).unwrap()), ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&g);
        // the nose at the front, the cam (15 at the top of its lobe) behind it, then the flange
        assert!((t.length() - 60.0).abs() < 0.1 && (t.radius(-10.0) - 8.0).abs() < 0.05 && (t.radius(-30.0) - 15.0).abs() < 0.05 && (t.radius(-50.0) - 16.0).abs() < 0.05);
        assert!(t.bore.iter().all(|r| *r == 0.0));
        let p = plan_with(&TurnOp { stepover: 0.5, ..TurnOp::new(TurnKind::FreeForm) }, &t, Some(&g));
        assert!(p.note.is_none(), "{:?}", p.note);
        // every cut is on the cam: between Z-24 and Z-42, give or take the ball
        let zs: Vec<f64> = p.live.iter().filter(|l| l.starts_with("G0 Z")).map(|l| l[4..].trim_end_matches('.').parse().unwrap_or(0.0)).collect();
        assert!(!zs.is_empty() && zs.iter().all(|z| *z <= -24.0 + 3.1 && *z >= -42.0 - 3.1), "{zs:?}");
        // and it gets down to the cam's base circle, 9 from the centre, opposite the lobe
        let low = p.live.iter().filter_map(|l| l.split_whitespace().find(|w| w.starts_with('X')).and_then(|w| w[1..].trim_end_matches('.').parse::<f64>().ok())).fold(f64::MAX, f64::min) / 2.0;
        assert!((low - 9.0).abs() < 0.15, "{low}");
    }

    /// A long thin shaft: 16 diameter for 80 mm, then 24 diameter to 120 mm.
    fn long_shaft() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[120.0, 0.0], [120.0, 8.0], [40.0, 8.0], [40.0, 12.0], [0.0, 12.0], [0.0, 0.0]], closed: false });
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        j.turn = Some(t);
        j
    }

    #[test]
    fn the_tailstock_is_kept_clear_of_while_it_is_in() {
        let mut j = long_shaft();
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp::new(TurnKind::Face),
            TurnOp::new(TurnKind::Centre),
            TurnOp::new(TurnKind::TailIn),
            TurnOp::new(TurnKind::Rough),
            TurnOp::new(TurnKind::Finish),
            TurnOp { at_z: -100.0, ..TurnOp::new(TurnKind::CrossDrill) },
            TurnOp::new(TurnKind::TailOut),
            TurnOp::new(TurnKind::PartOff),
        ];
        let t = j.turn.clone().unwrap();
        // what holds the part, toolpath by toolpath
        assert_eq!(t.support_at(2), Support::default());
        assert_eq!(t.support_at(3).tail, Some(5.0));
        assert_eq!(t.support_at(7).tail, None);
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        assert!(text.contains("( TAILSTOCK IN )\nG0 X76. Z50.\nG0 Z2.\nM5\nM21\n") && text.contains("( TAILSTOCK OUT )\nM5\nM22\nG0 X76. Z50.\n"), "{text}");
        let a = check(text);
        // between the tailstock coming in and going out, nothing is where it is: in front of
        // the face a tool is outside the centre's cone, and outside its body further out
        let line_of = |what: &str| text.lines().position(|l| l == what).unwrap();
        let (m21, m22) = (line_of("M21"), line_of("M22"));
        let mut seen = 0;
        for s in a.segments.iter().filter(|s| s.line > m21 && s.line < m22) {
            for k in 0..=10 {
                let f = k as f64 / 10.0;
                // (moves are laid out as [z, y, x])
                let (z, r) = (s.from[0] + (s.to[0] - s.from[0]) * f, (s.from[2] + (s.to[2] - s.from[2]) * f).abs());
                if z > 0.0 {
                    assert!(z <= 2.0 + 1e-9, "line {}: out at Z{z}", s.line + 1);
                    assert!(r >= 2.5 + z * 0.577 + 0.9, "line {}: Z{z} X{}", s.line + 1, r * 2.0);
                    seen += 1;
                }
            }
        }
        assert!(seen > 50);
        // finishing starts at the edge of the centre, not on the centre line
        let finish = plan_in(&TurnOp::new(TurnKind::Finish), &t, None, &t.support_at(4));
        assert!(finish.steps.iter().all(|s| s.r >= 2.5 + 1.6 - 1e-9), "{:?}", finish.steps.iter().map(|s| s.r).fold(f64::MAX, f64::min));
        assert!(finish.steps.iter().any(|s| !s.rapid && (s.r - 8.0).abs() < 1e-6 && s.z < -70.0));
        // work on the end of the part is refused while the tailstock is in, and so is parting off
        for kind in [TurnKind::Face, TurnKind::Drill, TurnKind::BoreRough, TurnKind::EndDrill, TurnKind::Flats] {
            assert!(plan_in(&TurnOp::new(kind), &t, None, &t.support_at(4)).note.unwrap().contains("end of the part"), "{kind:?}");
        }
        assert!(plan_in(&TurnOp::new(TurnKind::PartOff), &t, None, &t.support_at(4)).note.unwrap().contains("before parting off"));
        // things in the wrong order are pointed out
        let mut wrong = j.clone();
        wrong.turn.as_mut().unwrap().ops = vec![TurnOp::new(TurnKind::TailIn), TurnOp::new(TurnKind::Rough)];
        let notes = post(&wrong).notes;
        assert!(notes.iter().any(|n| n.contains("no centre hole")) && notes.iter().any(|n| n.contains("still in")), "{notes:?}");
        // a lathe whose tailstock is brought up by hand: the program stops and says so
        j.turn.as_mut().unwrap().tail_in = String::new();
        assert!(post(&j).text.contains("M0 ( BRING THE TAILSTOCK UP )"));
    }

    #[test]
    fn nothing_goes_past_a_steady() {
        let mut j = long_shaft();
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp::new(TurnKind::Rough),
            TurnOp::new(TurnKind::Finish),
            TurnOp { at_z: -100.0, width: 20.0, ..TurnOp::new(TurnKind::SteadyOn) },
            TurnOp { width: 10.0, depth: 30.0, ..TurnOp::new(TurnKind::Drill) },
            TurnOp::new(TurnKind::Groove),
            TurnOp { length: 60.0, comp: NoseComp::Off, name: "Skim".into(), ..TurnOp::new(TurnKind::Finish) },
            TurnOp::new(TurnKind::SteadyOff),
        ];
        let t = j.turn.clone().unwrap();
        assert_eq!(t.support_at(3).steady, Some((-100.0, 20.0)));
        assert_eq!(t.support_at(7).steady, None);
        let posted = post(&j);
        // the groove toolpath finds no grooves; nothing else to say
        assert!(posted.notes.iter().all(|n| n.starts_with("Groove:")), "{:?}", posted.notes);
        let text = &posted.text;
        assert!(text.contains("M0 ( FIT THE STEADY AT Z-100. ON THE 24 MM DIAMETER )") && text.contains("M0 ( TAKE THE STEADY OFF )"), "{text}");
        let a = check(text);
        // while it is on, no tool goes within 2 mm of it: 88 mm along is as far as anything gets
        let on = text.lines().position(|l| l.starts_with("M0 ( FIT")).unwrap();
        let off = text.lines().position(|l| l.starts_with("M0 ( TAKE")).unwrap();
        assert!(a.segments.iter().filter(|s| s.line > on && s.line < off).all(|s| s.to[0] >= -88.0 - 1e-6));
        assert!(a.segments.iter().filter(|s| s.line > on && s.line < off).any(|s| s.to[0] < -29.0));
        // a toolpath that would have gone further stops short, and says so
        let full = plan_in(&TurnOp::new(TurnKind::Finish), &t, None, &t.support_at(3));
        assert!(full.note.unwrap().contains("short of the steady"));
        assert!(full.steps.iter().all(|s| s.z >= -88.0 - 1e-6));
        // one that is wholly behind it cannot be done
        for op in [TurnOp { at_z: -105.0, ..TurnOp::new(TurnKind::CrossDrill) }, TurnOp { thread_from: -85.0, thread_to: -95.0, ..TurnOp::new(TurnKind::Thread) }, TurnOp::new(TurnKind::PartOff)] {
            assert!(plan_in(&op, &t, None, &t.support_at(3)).note.is_some(), "{:?}", op.kind);
        }
        // in front of it, cross drilling is fine
        assert!(plan_in(&TurnOp { at_z: -50.0, ..TurnOp::new(TurnKind::CrossDrill) }, &t, None, &t.support_at(3)).note.is_none());
        // a steady that closes by itself has its own codes
        j.turn.as_mut().unwrap().steady_on = "M146".into();
        j.turn.as_mut().unwrap().steady_off = "M147".into();
        let text = post(&j).text;
        assert!(text.contains("( STEADY ON )\nM5\nM146\n") && text.contains("( STEADY OFF )\nM5\nM147\n"));
    }

    /// The sample bush: a flanged bush drawn in section, bored and threaded inside.
    #[test]
    fn the_sample_bush_is_bored_from_its_drawing() {
        let g = crate::cam::import::load("dxf", include_str!("../../samples/bush.dxf")).unwrap();
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        assert!((t.length() - 40.0).abs() < 0.06);
        assert!((t.radius(-10.0) - 18.0).abs() < 0.01 && (t.radius(-35.0) - 25.0).abs() < 0.01);
        assert!((t.bore_radius(-10.0) - 12.0).abs() < 0.01 && (t.bore_radius(-30.0) - 6.0).abs() < 0.01);
        t.ops = vec![
            TurnOp::new(TurnKind::Face),
            TurnOp::new(TurnKind::Rough),
            TurnOp::new(TurnKind::Finish),
            TurnOp { width: 12.0, depth: 42.0, tool_name: "12MM DRILL".into(), ..TurnOp::new(TurnKind::Drill) },
            TurnOp { hole: 12.0, ..TurnOp::new(TurnKind::BoreRough) },
            TurnOp { hole: 12.0, ..TurnOp::new(TurnKind::BoreFinish) },
            TurnOp { thread_to: -14.0, ..TurnOp::new(TurnKind::ThreadIn) },
            TurnOp::new(TurnKind::PartOff),
        ];
        j.turn = Some(t);
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some()));
        assert!(check(&posted.text).stats.lathe);
    }

    #[test]
    fn a_section_drawing_gives_its_bore() {
        let j = bush();
        let t = j.turn.as_ref().unwrap();
        assert!((t.radius(-15.0) - 20.0).abs() < 1e-6);
        assert!((t.bore_radius(-10.0) - 10.0).abs() < 1e-6 && (t.bore_radius(-25.0) - 6.0).abs() < 1e-6);
        // a boring bar reaches all of it: it only gets smaller going in
        assert_eq!(t.bore_reach(), t.bore);
        assert!(!t.bore_outline().is_empty());
        // a solid shaft has none, shoulders and all
        let solid = shaft();
        assert!(solid.turn.as_ref().unwrap().bore.iter().all(|r| *r == 0.0));
        assert!(solid.turn.as_ref().unwrap().bore_outline().is_empty());
    }

    #[test]
    fn a_model_gives_its_bore_and_a_solid_one_has_none() {
        // a square tube along X: 30 x 30 outside, a 10 x 10 hole right through, 40 long
        let mut m = mesh::Mesh::default();
        let ring = |h: f32, x: f32| [[x, -h, -h], [x, h, -h], [x, h, h], [x, -h, h]];
        for (h, outward) in [(15.0f32, true), (5.0f32, false)] {
            let (a, b) = (ring(h, 0.0), ring(h, 40.0));
            for k in 0..4 {
                let n = (k + 1) % 4;
                let quad = if outward { [a[k], a[n], b[n], b[k]] } else { [a[n], a[k], b[k], b[n]] };
                m.tris.push([quad[0], quad[1], quad[2]]);
                m.tris.push([quad[0], quad[2], quad[3]]);
            }
        }
        // (the ends are left open: they do not change where the axis is)
        let g = Geometry { model: Some(m), ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&g);
        // the hole's flats are 5 from the axis: that is the bore a bar would clean up to
        assert!((t.bore_radius(-20.0) - 5.0).abs() < 0.02, "{}", t.bore_radius(-20.0));
        assert!((t.radius(-20.0) - 450f64.sqrt()).abs() < 0.02);
        // the solid block of the other test: flats on the outside are not a bore
        let v = |x: f32, y: f32, z: f32| [x * 40.0, y * 20.0 - 10.0, z * 20.0 - 10.0];
        let c = [v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(1.0, 1.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0), v(1.0, 1.0, 1.0), v(0.0, 1.0, 1.0)];
        let mut solid = mesh::Mesh::default();
        for q in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
            solid.tris.push([c[q[0]], c[q[1]], c[q[2]]]);
            solid.tris.push([c[q[0]], c[q[2]], c[q[3]]]);
        }
        let mut t = TurnJob::default();
        t.rebuild(&Geometry { model: Some(solid), ..Default::default() });
        assert!(t.bore.iter().all(|r| *r == 0.0), "{:?}", t.bore.iter().find(|r| **r > 0.0));
    }

    #[test]
    fn boring_and_threading_inside() {
        let j = bush();
        let t = j.turn.as_ref().unwrap();
        let hole = TurnOp { hole: 12.0, ..TurnOp::new(TurnKind::BoreRough) };
        let rough = plan(&hole, t);
        assert!(rough.note.is_none(), "{:?}", rough.note);
        let cuts: Vec<(&Step, &Step)> = rough.steps.windows(2).filter(|w| !w[1].rapid).map(|w| (&w[0], &w[1])).collect();
        // out from the 12 mm hole a millimetre a pass, never past the 20 bore less what is left, never past its bottom
        assert!(cuts.iter().all(|(a, b)| a.r.max(b.r) <= 10.0 - 0.2 + 1e-9 && b.z >= -20.0 + 0.1 - 0.06));
        assert!(cuts.iter().any(|(_, b)| (b.r - 9.8).abs() < 1e-9 && (b.z + 19.9).abs() < 0.06));
        assert!(cuts.iter().any(|(_, b)| (b.r - 7.0).abs() < 1e-9));
        // finishing: along the 20 bore and in down its shoulder to the hole
        let finish = plan(&TurnOp { hole: 12.0, comp: NoseComp::Off, ..TurnOp::new(TurnKind::BoreFinish) }, t);
        let cut: Vec<&Step> = finish.steps.iter().filter(|s| !s.rapid).collect();
        assert!(cut.iter().any(|s| (s.r - 10.0).abs() < 1e-6 && (s.z + 20.0).abs() < 0.06));
        assert!(cut.iter().any(|s| (s.r - 6.0).abs() < 1e-6 && (s.z + 20.0).abs() < 0.06));
        assert!(cut.iter().all(|s| s.r <= 10.0 + 1e-6));
        // nothing to do when the hole is already as big as the bore, or the part is solid
        assert!(plan(&TurnOp { hole: 20.0, ..TurnOp::new(TurnKind::BoreRough) }, t).note.is_some());
        assert!(plan(&TurnOp::new(TurnKind::BoreFinish), shaft().turn.as_ref().unwrap()).note.unwrap().contains("no bore"));
        // an inside thread is cut outwards from the bore
        let thread = plan(&TurnOp { thread_to: -12.0, ..TurnOp::new(TurnKind::ThreadIn) }, t);
        let (passes, to, pitch) = thread.thread.unwrap();
        assert_eq!((passes.len(), to, pitch), (6, -12.0, 1.5));
        assert!((passes[5] - (10.0 + 0.6134 * 1.5)).abs() < 1e-9 && passes.windows(2).all(|w| w[1] > w[0]));
        assert!(thread.steps[0].r < 10.0);
        assert!(plan(&TurnOp::new(TurnKind::ThreadIn), shaft().turn.as_ref().unwrap()).note.is_some());
    }

    #[test]
    fn the_program_for_a_bush_bores_it_out() {
        let mut j = bush();
        j.turn.as_mut().unwrap().ops = vec![
            TurnOp::new(TurnKind::Face),
            TurnOp { width: 12.0, depth: 32.0, tool_name: "12MM DRILL".into(), ..TurnOp::new(TurnKind::Drill) },
            TurnOp { hole: 12.0, ..TurnOp::new(TurnKind::BoreRough) },
            TurnOp { hole: 12.0, ..TurnOp::new(TurnKind::BoreFinish) },
            TurnOp { thread_to: -12.0, ..TurnOp::new(TurnKind::ThreadIn) },
        ];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        assert!(text.contains("(T0707 ROUGH BORING BAR)") && text.contains("(T0909 60 DEG ID THREAD TOOL)") && text.contains("G97 S600 M3"));
        let a = check(text);
        let t = j.turn.as_ref().unwrap();
        let mut stock = LatheStock::new(-40.0, 1.0, t.bar_radius(), 800);
        let tools = crate::stock::guess_lathe_tools(&a.lines, text);
        let first = a.segments.iter().position(|s| s.kind != MoveKind::Rapid).unwrap();
        for (k, s) in a.segments.iter().enumerate() {
            if s.kind == MoveKind::Rapid && k < first {
                continue;
            }
            let how = LatheCut::for_tool(tools.get(&s.tool).copied().unwrap_or_default());
            let before = stock.rapid_hits;
            stock.cut((s.from[2], s.from[0]), (s.to[2], s.to[0]), how, s.kind == MoveKind::Rapid);
            assert_eq!(stock.rapid_hits, before, "line {} T{}: {:?} -> {:?}\n{}", s.line + 1, s.tool, s.from, s.to, text.lines().skip(s.line.saturating_sub(4)).take(6).collect::<Vec<_>>().join("\n"));
        }
        assert_eq!(stock.rapid_hits, 0);
        let inner = |z: f64| stock.inner[((z - stock.z0) / stock.cell) as usize] as f64;
        // the bore past the thread, the drilled hole behind it, and the thread cut into the front of the bore
        assert!((inner(-17.0) - 10.0).abs() < 0.02, "{}", inner(-17.0));
        assert!((inner(-25.0) - 6.0).abs() < 0.02, "{}", inner(-25.0));
        assert!(inner(-6.0) > 10.0 + 0.8, "{}", inner(-6.0));
        // and the outside is untouched: still the bar
        assert!((stock.outer[((-15.0 - stock.z0) / stock.cell) as usize] as f64 - t.bar_radius()).abs() < 1e-6);
    }

    #[test]
    fn a_model_gives_its_profile_about_any_axis() {
        // a block 40 long and 20 x 20 across, lying along Y: it sweeps a circle of radius 14.14
        let v = |x: f32, y: f32, z: f32| [x * 20.0, y * 40.0, z * 20.0];
        let c = [v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(1.0, 1.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0), v(1.0, 1.0, 1.0), v(0.0, 1.0, 1.0)];
        let mut m = mesh::Mesh::default();
        for q in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
            m.tris.push([c[q[0]], c[q[1]], c[q[2]]]);
            m.tris.push([c[q[0]], c[q[2]], c[q[3]]]);
        }
        let g = Geometry { model: Some(m), ..Default::default() };
        let mut t = TurnJob { axis: 1, ..Default::default() };
        t.rebuild(&g);
        assert!((t.length() - 40.0).abs() < 0.06);
        assert!((t.radius(-20.0) - 200f64.sqrt()).abs() < 0.01, "{}", t.radius(-20.0));
    }

    #[test]
    fn roughing_stays_off_the_part_and_finishing_follows_it() {
        let j = shaft();
        let t = j.turn.as_ref().unwrap();
        let rough = plan(&TurnOp::new(TurnKind::Rough), t);
        assert!(rough.note.is_none());
        let reach = t.reach();
        for w in rough.steps.windows(2).filter(|w| !w[1].rapid) {
            // along each cut, never nearer the part than what is left for finishing
            for s in 0..=20 {
                let f = s as f64 / 20.0;
                let (z, r) = (w[0].z + (w[1].z - w[0].z) * f, w[0].r + (w[1].r - w[0].r) * f);
                if z <= 0.0 && z > -50.0 {
                    assert!(r >= reach[(-z / CELL) as usize] as f64 + 0.2 - 1e-6, "z {z} r {r}");
                }
            }
        }
        // passes 2 mm apart, the last at 10.2: down the 20 mm diameter as far as the shoulder at Z-30
        assert!(rough.steps.iter().any(|s| !s.rapid && (s.r - 10.2).abs() < 1e-6 && (s.z + 29.9).abs() < 0.06), "{:?}", rough.steps.iter().filter(|s| !s.rapid).map(|s| (s.z, s.r)).collect::<Vec<_>>());
        let finish = plan(&TurnOp { comp: NoseComp::Off, ..TurnOp::new(TurnKind::Finish) }, t);
        let cut: Vec<&Step> = finish.steps.iter().filter(|s| !s.rapid).collect();
        // across the face, along the 20, up the shoulder, along the 30, and it skips the groove
        assert!(cut.iter().any(|s| (s.r - 10.0).abs() < 1e-6 && (s.z + 30.0).abs() < 0.06));
        assert!(cut.iter().any(|s| (s.r - 15.0).abs() < 1e-6 && (s.z + 50.0).abs() < 0.06));
        assert!(cut.iter().all(|s| s.r >= 10.0 - 1e-6 || s.z > -0.01));
    }

    #[test]
    fn grooves_threads_holes_and_parting() {
        let j = shaft();
        let t = j.turn.as_ref().unwrap();
        let groove = plan(&TurnOp::new(TurnKind::Groove), t);
        assert!(groove.note.is_none(), "{:?}", groove.note);
        let plunges: Vec<&Step> = groove.steps.iter().filter(|s| !s.rapid).collect();
        // a 3 mm blade in a 3 mm groove: one plunge to the 14 diameter, its left edge at Z-23
        assert_eq!(plunges.len(), 1);
        assert!((plunges[0].r - 7.0).abs() < 1e-6 && (plunges[0].z + 23.0).abs() < 0.06, "{:?}", plunges[0]);
        // a blade too wide for it leaves it and says so
        assert!(plan(&TurnOp { width: 5.0, ..TurnOp::new(TurnKind::Groove) }, t).note.unwrap().contains("narrower"));
        // a 1.5 pitch thread on the 20 diameter: six passes, the last 0.92 deep
        let thread = plan(&TurnOp::new(TurnKind::Thread), t);
        let (passes, to, pitch) = thread.thread.unwrap();
        assert_eq!((passes.len(), to, pitch), (6, -15.0, 1.5));
        assert!((passes[5] - (10.0 - 0.6134 * 1.5)).abs() < 1e-9 && passes.windows(2).all(|w| w[1] < w[0]));
        assert!(plan(&TurnOp { thread_to: -80.0, ..TurnOp::new(TurnKind::Thread) }, t).note.is_some());
        // a 20 deep hole in 5 mm pecks, on centre
        let drill = plan(&TurnOp::new(TurnKind::Drill), t);
        assert!(drill.steps.iter().all(|s| s.r == 0.0 || s.rapid));
        assert!((drill.steps.iter().map(|s| s.z).fold(f64::MAX, f64::min) + 20.0).abs() < 1e-9);
        // parting: the blade's right edge at the back of the part
        let part = plan(&TurnOp::new(TurnKind::PartOff), t);
        assert!((part.steps[1].z + 53.0).abs() < 0.06 && part.steps[1].r < 0.0);
    }

    #[test]
    fn the_lathe_program_reads_clean_and_cuts_the_part() {
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops = TurnKind::ALL.iter().map(|k| TurnOp::new(*k)).collect();
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some()));
        let text = &posted.text;
        assert!(text.contains("(T0101 CNMG ROUGH OD TURNING)") && text.contains("G50 S3000\nG96 S200 M3") && text.contains("G92 X") && text.contains("G97 S1200 M3"));
        let a = check(text);
        assert!(a.stats.lathe);
        assert_eq!(a.stats.tools.len(), 6);
        assert_eq!(crate::gcode::detect_machine(&a.lines), Some(crate::gcode::MachineKind::Lathe));
        // turn a bar with it: what is left is the part, with nothing cut by a rapid move.
        // (the lathe viewer lays moves out as [z, y, radius])
        let t = j.turn.as_ref().unwrap();
        let mut stock = LatheStock::new(-60.0, 1.0, t.bar_radius(), 1200);
        let tools = crate::stock::guess_lathe_tools(&a.lines, text);
        let first = a.segments.iter().position(|s| s.kind != MoveKind::Rapid).unwrap();
        for (k, s) in a.segments.iter().enumerate() {
            if s.kind == MoveKind::Rapid && k < first {
                continue;
            }
            let how = LatheCut::for_tool(tools.get(&s.tool).copied().unwrap_or_default());
            stock.cut((s.from[2], s.from[0]), (s.to[2], s.to[0]), how, s.kind == MoveKind::Rapid);
        }
        assert_eq!(stock.rapid_hits, 0);
        let at = |z: f64| stock.outer[((z - stock.z0) / stock.cell) as usize] as f64;
        // the 20 diameter (threaded: its crests are still 20), the groove, the 30
        assert!((at(-18.0) - 10.0).abs() < 0.02, "{}", at(-18.0));
        assert!((at(-21.5) - 7.0).abs() < 0.02, "{}", at(-21.5));
        assert!((at(-40.0) - 15.0).abs() < 0.02, "{}", at(-40.0));
        // and the thread is cut into the front of the 20
        assert!(at(-8.0) < 10.0 - 0.8, "{}", at(-8.0));
    }

    #[test]
    fn the_lathe_setup_sheet_lists_the_bar_the_turret_and_the_toolpaths() {
        let mut j = shaft();
        j.name = "Shaft".into();
        let t = j.turn.as_mut().unwrap();
        for k in [TurnKind::Face, TurnKind::Rough, TurnKind::Finish, TurnKind::Groove, TurnKind::Thread, TurnKind::PartOff] {
            t.ops.push(TurnOp::new(k));
        }
        let html = crate::cam::output::setup_sheet(&j);
        if let Ok(to) = std::env::var("GM_SHEET_OUT") {
            std::fs::write(to, &html).unwrap();
        }
        assert!(html.contains("Lathe setup sheet") && html.contains("32 mm dia") && html.contains("The finished front face"), "{html}");
        // the bar stands out by the part, what is faced off and the parting blade
        let blade = t_width(&j, TurnKind::PartOff);
        assert!(html.contains(&format!("at least {:.1} mm", 50.0 + 1.0 + blade)), "{html}");
        // every station once, each toolpath with its speed the way the program gives it
        let j2 = j.clone();
        let turn = j2.turn.as_ref().unwrap();
        for o in &turn.ops {
            assert_eq!(html.matches(&format!("<tr><td>T{:02}{:02}</td>", o.tool, o.tool)).count(), 1, "{}", o.name);
            assert!(html.contains(&crate::cam::output::esc_for_tests(&o.name)));
        }
        assert!(html.contains("m/min") && html.contains("rpm") && html.contains("mm/rev") && html.contains("passes"));
        assert!(!html.contains("nothing to cut"), "{html}");
        // the toolpaths' times add up to no more than the whole run, and to most of it
        let whole = check(&post(&j).text).stats.time;
        let each = crate::cam::output::lathe_times(&j);
        assert_eq!(each.len(), 6);
        assert!(each.iter().all(|t| *t > 0.5), "{each:?}");
        let sum: f64 = each.iter().sum();
        assert!(sum <= whole + 1e-6 && sum > 0.8 * whole, "{sum} of {whole}");
        // a customised post does not upset the times
        let mut edited = j.clone();
        edited.post_edit.start = "( MY SHOP )\nG4 X1.".into();
        assert_eq!(crate::cam::output::lathe_times(&edited), each);
        // held between centres, with the tailstock the sheet says so
        let t = j.turn.as_mut().unwrap();
        t.ops.insert(1, TurnOp::new(TurnKind::Centre));
        t.ops.insert(2, TurnOp::new(TurnKind::TailIn));
        t.ops.insert(6, TurnOp::new(TurnKind::TailOut));
        let html = crate::cam::output::setup_sheet(&j);
        assert!(html.contains("tailstock (M21)") && html.contains("how the part is held changes here"), "{html}");
        // an insert's own life is counted for its station, and the others say none is given
        assert!(!html.contains("Life used"));
        let t = j.turn.as_mut().unwrap();
        let rough = t.ops.iter().position(|o| o.kind == TurnKind::Rough).unwrap();
        let station = t.ops[rough].tool;
        t.ops[rough].tool_life = 15.0;
        assert_eq!(j.life_of(station), 15.0);
        let html = crate::cam::output::setup_sheet(&j);
        assert!(html.contains("<th class=\"n\">Tool life</th>") && html.contains("<td class=\"n\">15 min 00 s</td>") && html.contains("not given") && html.contains(" parts"), "{html}");
        j.tool_life = 60.0;
        assert!(!crate::cam::output::setup_sheet(&j).contains("not given"));
    }

    #[test]
    fn the_lathe_is_checked_for_its_chuck_and_its_travels() {
        let mut j = shaft();
        let t = j.turn.as_mut().unwrap();
        for k in [TurnKind::Face, TurnKind::Rough, TurnKind::Finish, TurnKind::Groove, TurnKind::Thread, TurnKind::PartOff] {
            t.ops.push(TurnOp::new(k));
        }
        let blade = t_width(&j, TurnKind::PartOff);
        let quiet = post(&j);
        assert!(quiet.notes.is_empty(), "{:?}", quiet.notes);
        // switched on with nothing wrong: the same program, and nothing to say
        let t = j.turn.as_mut().unwrap();
        t.machine.on = true;
        assert!((t.least_out() - (50.0 + 1.0 + blade)).abs() < 0.06 && (t.stick_out() - t.least_out() - 5.0).abs() < 1e-9);
        let (jaws, face) = t.chuck_z();
        assert!((jaws - (1.0 - t.stick_out())).abs() < 1e-9 && (face - (jaws - 40.0)).abs() < 1e-9);
        let p = post(&j);
        assert_eq!(p.text, quiet.text);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        // the bar only just far enough out: the parting blade is hard against the jaws
        let least = j.turn.as_ref().unwrap().least_out();
        j.turn.as_mut().unwrap().machine.stick_out = least;
        let notes = post(&j).notes;
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("Part off comes within") && notes[0].contains("the chuck jaws"), "{notes:?}");
        // too short altogether. With collisions avoided, the cuts that run the length of the part stop short of the jaws
        j.turn.as_mut().unwrap().machine.stick_out = least - 6.0;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.starts_with("Finish turn: stops") && n.contains("to keep clear of the chuck's jaws")), "{notes:?}");
        assert!(!notes.iter().any(|n| n.contains("Finish turn runs into the chuck jaws")), "{notes:?}");
        // not avoided: said outright, and the blade is in the jaws
        j.collide.avoid = false;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("the job needs at least")), "{notes:?}");
        assert!(notes.iter().any(|n| n.contains("Part off runs into the chuck jaws by 6.0 mm")), "{notes:?}");
        // so is the finish cut, which runs to the end of the part; the groove and the thread are nowhere near
        assert!(notes.iter().any(|n| n.contains("Finish turn runs into the chuck jaws by 3.0 mm")), "{notes:?}");
        assert!(!notes.iter().any(|n| n.contains("Groove") || n.contains("Thread")), "{notes:?}");
        // a long way out with nothing at the other end
        j.turn.as_mut().unwrap().machine.stick_out = 140.0;
        let notes = post(&j).notes;
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("more than four times"), "{notes:?}");
        // with the tailstock in, that is as it should be
        let t = j.turn.as_mut().unwrap();
        t.ops.insert(1, TurnOp::new(TurnKind::Centre));
        t.ops.insert(2, TurnOp::new(TurnKind::TailIn));
        let n = t.ops.len();
        t.ops.insert(n - 1, TurnOp::new(TurnKind::TailOut));
        let notes = post(&j).notes;
        assert!(!notes.iter().any(|n| n.contains("Machine:")), "{notes:?}");
        // a turret that cannot stand off as far as the tools are sent, and too little Z
        let t = j.turn.as_mut().unwrap();
        t.machine.stick_out = 0.0;
        t.machine.travel_x = 60.0;
        t.machine.travel_z = 100.0;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("past the 60 mm the turret reaches")), "{notes:?}");
        assert!(notes.iter().any(|n| n.contains("past the 100 mm of Z travel")), "{notes:?}");
        // a bar too big for the chuck, and for the spindle when it is to be fed
        let t = j.turn.as_mut().unwrap();
        t.machine = LatheMachine { on: true, chuck_dia: 30.0, spindle_bore: 25.0, ..Default::default() };
        t.ops.push(TurnOp::new(TurnKind::BarFeed));
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("bigger than the 30 mm chuck")) && notes.iter().any(|n| n.contains("does not go through the 25 mm spindle bore")), "{notes:?}");
    }

    #[test]
    fn lathe_holders_and_the_turrets_block_are_checked() {
        let mut j = shaft();
        let t = j.turn.as_mut().unwrap();
        for k in [TurnKind::Face, TurnKind::Rough, TurnKind::Finish, TurnKind::PartOff] {
            t.ops.push(TurnOp::new(k));
        }
        t.machine.on = true;
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        let at = |j: &Job, k: TurnKind| j.turn.as_ref().unwrap().ops.iter().position(|o| o.kind == k).unwrap();
        let (finish, part) = (at(&j, TurnKind::Finish), at(&j, TurnKind::PartOff));
        // a parting blade that stands 10 mm out of its block cannot get to the middle of a 32 mm bar
        j.turn.as_mut().unwrap().ops[part].holder_reach = 10.0;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("Part off") && n.contains("the block would run into the bar")), "{notes:?}");
        // one that stands 40 out does, and its block clears the jaws: they reach out to 46, the block is at 40 and more
        // ... only just not: 40 is inside 46 and the block is 80 wide, centred on a 3 mm blade
        j.turn.as_mut().unwrap().ops[part].holder_reach = 40.0;
        j.turn.as_mut().unwrap().ops[part].holder_w = 3.0;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("Part off: the turret's block behind the tool runs") && n.contains("the chuck jaws")), "{notes:?}");
        // a narrow block, as a blade holder has, clears them
        j.turn.as_mut().unwrap().machine.block = 3.0;
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // the finishing tool runs to the end of the part, 8 mm from the jaws: a holder that leads its point by 10 does not
        j.turn.as_mut().unwrap().ops[finish].holder_lead = 10.0;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("Finish turn runs into the chuck jaws")), "{notes:?}");
        j.turn.as_mut().unwrap().ops[finish].holder_lead = 0.0;
        // its 25 mm shank in an 80 mm block, standing 20 out: the block's corner is down among the jaws
        let t = j.turn.as_mut().unwrap();
        t.machine.block = 80.0;
        t.ops[part].holder_reach = 0.0;
        t.ops[finish].holder_w = 25.0;
        t.ops[finish].holder_reach = 20.0;
        let notes = post(&j).notes;
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("Finish turn: the turret's block behind the tool runs") && notes[0].contains("stands 20.0 mm out"), "{notes:?}");
        // standing 40 out, the block is outside the jaws' reach
        j.turn.as_mut().unwrap().ops[finish].holder_reach = 40.0;
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // a drill that goes further in than it stands out of its holder
        let t = j.turn.as_mut().unwrap();
        let mut drill = TurnOp::new(TurnKind::Drill);
        drill.depth = 30.0;
        drill.holder_reach = 20.0;
        t.ops.insert(1, drill);
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("Drill: the tool stands 20.0 mm out of its holder") && n.contains("the holder would run into the face")), "{notes:?}");
        j.turn.as_mut().unwrap().ops[1].holder_reach = 60.0;
        assert!(!post(&j).notes.iter().any(|n| n.contains("Machine:")), "{:?}", post(&j).notes);
        // a boring bar too big for the 12 mm hole it starts in, on a part that has a bore
        let mut b = bush();
        let t = b.turn.as_mut().unwrap();
        t.machine.on = true;
        t.ops = vec![TurnOp { width: 12.0, depth: 40.0, ..TurnOp::new(TurnKind::Drill) }, TurnOp { hole: 12.0, holder_w: 16.0, ..TurnOp::new(TurnKind::BoreRough) }];
        let notes = post(&b).notes;
        assert!(notes.iter().any(|n| n.contains("Rough bore") && n.contains("the 16 mm bar does not go into the 12.0 mm hole")), "{notes:?}");
        // one that fits says nothing
        b.turn.as_mut().unwrap().ops[1].holder_w = 10.0;
        assert!(!post(&b).notes.iter().any(|n| n.contains("bar does not go into")), "{:?}", post(&b).notes);
    }

    #[test]
    fn a_probe_in_the_turret_measures_a_face_or_a_diameter() {
        let mut j = shaft();
        let t = j.turn.as_mut().unwrap();
        t.ops = vec![TurnOp::new(TurnKind::Face), TurnOp::new(TurnKind::Finish), TurnOp::new(TurnKind::Probe)];
        // the finished front face, touched at 10 mm diameter from 5 mm in front of it
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let text = &p.text;
        assert!(text.contains("( PROBE )\nT1010\nM5\nG98\nG0 X10. Z5.\nG65 P9811 Z0.\nG99\nG0 X82. Z50.\n"), "{text}");
        assert!(text.contains("(T1010 TOUCH PROBE)"), "{text}");
        check(text);
        assert_eq!(p.summary.iter().filter(|s| s.is_some()).count(), 3);
        // set the work offset from the front face itself
        fn probe(j: &mut Job) -> &mut TurnOp {
            j.turn.as_mut().unwrap().ops.last_mut().unwrap()
        }
        probe(&mut j).at_z = 0.0;
        probe(&mut j).probe_set = true;
        let text = post(&j).text;
        assert!(text.contains("G0 X10. Z5.\nG65 P9811 Z0. S1\nG99"), "{text}");
        // the 20 mm diameter, 10 mm along: in front of the part first, along beside it under protection, measured,
        // and out the same way. Held to 0.02, station 2's offset corrected, the result printed
        *probe(&mut j) = TurnOp { probe: TurnProbe::Outside, probe_dia: 20.0, at_z: -10.0, probe_tol: 0.02, probe_tool: 2, probe_print: true, probe_off: 8.0, ..TurnOp::new(TurnKind::Probe) };
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert!(p.text.contains("G0 X36. Z3.\nG65 P9810 Z-10. F3000.\nG65 P9811 X20. H0.02 T2 W1.\nG65 P9810 Z3. F3000.\nG99\n"), "{}", p.text);
        check(&p.text);
        // asked to measure 20 mm where the part is 30: on its way along it would run into the shoulder. Refused, nothing written
        probe(&mut j).at_z = -35.0;
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("it would run into the part, which is 30.0 mm")) && !p.text.contains("G65"), "{:?}", p.notes);
        // the probe's own station is not the one to correct; a face cannot be both set and held
        *probe(&mut j) = TurnOp { probe_tool: 10, probe_set: true, probe_tol: 0.05, at_z: 0.0, ..TurnOp::new(TurnKind::Probe) };
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("the probe's own")) && notes.iter().any(|n| n.contains("right by definition")), "{notes:?}");
        // a bore: from inside. The shaft has none
        *probe(&mut j) = TurnOp { probe: TurnProbe::Bore, probe_dia: 24.0, at_z: -8.0, ..TurnOp::new(TurnKind::Probe) };
        assert!(post(&j).notes.iter().any(|n| n.contains("the part has no bore at Z-8.0")));
        let mut b = bush();
        b.turn.as_mut().unwrap().ops = vec![TurnOp { probe: TurnProbe::Bore, probe_dia: 24.0, at_z: -8.0, ..TurnOp::new(TurnKind::Probe) }];
        let p = post(&b);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert!(p.text.contains("G0 X14. Z3.\nG65 P9810 Z-8. F3000.\nG65 P9811 X24.\nG65 P9810 Z3. F3000."), "{}", p.text);
        // a stylus as big as the hole
        b.turn.as_mut().unwrap().ops[0].probe_dia = 6.5;
        assert!(post(&b).notes.iter().any(|n| n.contains("does not go into")));
        // the setup sheet lists the probe as what it is
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("<td>Probe</td><td>6 mm ball</td>"), "{}", &sheet[sheet.find("<h3>Turret").unwrap()..][..900]);
    }

    #[test]
    fn the_tool_setter_measures_the_jobs_tools() {
        let mut j = shaft();
        // (the program as it is without the remarks that say what it was made from: this is about its own lines)
        j.post.info = false;
        let t = j.turn.as_mut().unwrap();
        t.ops = vec![TurnOp::new(TurnKind::ToolSet), TurnOp::new(TurnKind::Face), TurnOp::new(TurnKind::Rough), TurnOp::new(TurnKind::Finish), TurnOp::new(TurnKind::Groove), TurnOp::new(TurnKind::Thread)];
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let text = &p.text;
        // clear of the part, the arm brought down by hand, each station once with the way its point faces, the arm back
        assert!(text.contains("( SET TOOLS )\nM5\nG0 X82. Z50.\nM0 ( BRING THE TOOL SETTER DOWN )\n( SET T01 CNMG ROUGH OD TURNING )\nT0101\nG65 P9011 B3 T1\n( SET T02 VNMG FINISH OD TURNING )\nT0202\nG65 P9011 B3 T2\n"), "{text}");
        assert!(text.contains("T0303\nG65 P9011 B8 T3\n") && text.contains("T0404\nG65 P9011 B8 T4\nG0 X82. Z50.\nM0 ( TAKE THE TOOL SETTER BACK )\n( FACE )"), "{text}");
        assert_eq!(text.matches("G65 P9011").count(), 4);
        check(text);
        // it cuts nothing, counts as no tool, and the rest of the program is as it was without it
        let mut without = j.clone();
        without.turn.as_mut().unwrap().ops.remove(0);
        assert!(text.ends_with(&post(&without).text[post(&without).text.find("( FACE )").unwrap()..]));
        assert!(!text.contains("(T0000"), "{text}");
        // the machine's own codes and its own measuring line
        let t = j.turn.as_mut().unwrap();
        t.setter_down = "M76".into();
        t.setter_up = "M77".into();
        t.setter_call = "G65 P9900 T{t} Q{b}{h}".into();
        let text = post(&j).text;
        assert!(text.contains("G0 X82. Z50.\nM76\n( SET T01") && text.contains("G65 P9900 T3 Q8\n") && text.contains("M77\n( FACE )") && !text.contains("M0 ("), "{text}");
        // one station, after it has cut, checked for breakage, with its point said to face another way
        let t = j.turn.as_mut().unwrap();
        t.ops.remove(0);
        t.ops.insert(3, TurnOp { tool: 2, tip: 4, probe_tol: 0.2, name: "Check finisher".into(), ..TurnOp::new(TurnKind::ToolSet) });
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert!(p.text.contains("( CHECK FINISHER )") && p.text.contains("( CHECK T02 VNMG FINISH OD TURNING )\nT0202\nG65 P9900 T2 Q4 H0.2\n"), "{}", p.text);
        assert_eq!(p.text.matches("G65 P9900").count(), 1);
        // a station nothing uses, a line with no station in it, and the tailstock in the way
        let t = j.turn.as_mut().unwrap();
        t.ops[3].tool = 9;
        assert!(post(&j).notes.iter().any(|n| n.contains("no toolpath uses station 9")));
        let t = j.turn.as_mut().unwrap();
        t.ops[3].tool = 0;
        t.setter_call = "G65 P9900".into();
        assert!(post(&j).notes.iter().any(|n| n.contains("has no {t} in it")));
        // a driven tool is left for its own cycle
        let t = j.turn.as_mut().unwrap();
        t.setter_call = "G65 P9011 B{b} T{t}{h}".into();
        t.ops.push(TurnOp::new(TurnKind::CrossDrill));
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("is a driven tool")), "{:?}", p.notes);
        // the setup sheet says what happens there, and the entry is not listed as a tool
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("the tools are checked on the tool setter here") && !sheet.contains("<td>T0000</td>"), "{sheet}");
    }

    #[test]
    fn offsets_read_back_from_the_lathe_reach_the_program_and_the_sheet() {
        let mut j = shaft();
        let t = j.turn.as_mut().unwrap();
        t.ops = vec![TurnOp::new(TurnKind::Face), TurnOp::new(TurnKind::Rough), TurnOp::new(TurnKind::Finish)];
        assert!(post(&j).notes.is_empty());
        // both stations set, the finishing tool's nose as the job has it: nothing to say
        j.turn.as_mut().unwrap().measured = crate::cam::offsets::read_lathe("G10 P10001 X-200. Z-90. R0.8 Q3\nG10 P10002 X-201. Z-91. R0.4 Q3\n");
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("<h3>Offsets in the control</h3>") && sheet.contains("T02: nose 0.400, as in the job") && !sheet.contains("&#9888;</td></tr>"), "{}", &sheet[sheet.find("Offsets in the control").unwrap()..][..500]);
        // a different insert in the finishing station: the path was worked out for another radius, and the program says so
        j.turn.as_mut().unwrap().measured[1].nose = Some(0.8);
        let finish_comp = j.turn.as_ref().unwrap().ops[2].comp;
        let notes = post(&j).notes;
        assert_eq!(notes.iter().any(|n| n.contains("Offsets: T02: nose 0.800 against 0.400 in the job")), finish_comp == NoseComp::Computed, "{notes:?}");
        // a station never set
        j.turn.as_mut().unwrap().measured[0].set = false;
        assert!(post(&j).notes.iter().any(|n| n.contains("Offsets: T01: not set")));
        assert!(crate::cam::output::setup_sheet(&j).contains("not set (its X and Z are zero)"));
        // forgotten, the job says nothing of it
        j.turn.as_mut().unwrap().measured.clear();
        assert!(post(&j).notes.is_empty() && !crate::cam::output::setup_sheet(&j).contains("Offsets in the control"));
    }

    #[test]
    fn the_tools_not_cutting_are_carried_round_on_the_turret() {
        let mut j = shaft();
        let t = j.turn.as_mut().unwrap();
        // a finishing tool in station 2 and a drill in station 3, next to it on a 12-station turret
        t.ops = vec![
            TurnOp::new(TurnKind::Face),
            TurnOp { tool: 3, depth: 20.0, holder_reach: 120.0, tool_name: "5MM DRILL".into(), ..TurnOp::new(TurnKind::Drill) },
            TurnOp { tool: 2, holder_reach: 40.0, ..TurnOp::new(TurnKind::Finish) },
        ];
        t.machine.on = true;
        t.machine.chuck_dia = 250.0;
        let quiet = post(&j);
        assert!(!quiet.notes.iter().any(|n| n.contains("station")), "{:?}", quiet.notes);
        // with the turret modelled: as the finishing tool runs down the part, the drill beside it goes into the chuck
        j.turn.as_mut().unwrap().machine.turret = true;
        let p = post(&j);
        assert_eq!(p.text, quiet.text);
        let said: Vec<&String> = p.notes.iter().filter(|n| n.contains("would run into")).collect();
        assert_eq!(said.len(), 1, "{:?}", p.notes);
        assert!(said[0].contains("while Finish turn cuts, the tool in station 3 (5mm drill) would run into the chuck") && said[0].contains("stands 120 mm out towards the chuck"), "{said:?}");
        // nothing is said of the drill's own toolpath: the finishing tool, swung round from it, is well back from everything
        assert!(!p.notes.iter().any(|n| n.contains("while Drill cuts")), "{:?}", p.notes);
        // the other side of the turret, the drill is nowhere near
        j.turn.as_mut().unwrap().ops[1].tool = 9;
        assert!(!post(&j).notes.iter().any(|n| n.contains("would run into")), "{:?}", post(&j).notes);
        // back beside it, but with the bar standing well out of the chuck: clear
        let t = j.turn.as_mut().unwrap();
        t.ops[1].tool = 3;
        t.machine.stick_out = 260.0;
        t.ops.insert(1, TurnOp::new(TurnKind::Centre));
        t.ops.insert(2, TurnOp::new(TurnKind::TailIn));
        let notes = post(&j).notes;
        assert!(!notes.iter().any(|n| n.contains("would run into")), "{notes:?}");
        // a small chuck is out of the drill's way even with the bar short
        let t = j.turn.as_mut().unwrap();
        t.machine.stick_out = 0.0;
        t.machine.chuck_dia = 160.0;
        assert!(!post(&j).notes.iter().any(|n| n.contains("would run into")), "{:?}", post(&j).notes);
        // a tool that does not say how far it stands out is not judged, nor is anything judged against it
        let t = j.turn.as_mut().unwrap();
        t.machine.chuck_dia = 250.0;
        assert!(post(&j).notes.iter().any(|n| n.contains("would run into")));
        j.turn.as_mut().unwrap().ops.iter_mut().for_each(|o| if o.kind == TurnKind::Finish { o.holder_reach = 0.0 });
        assert!(!post(&j).notes.iter().any(|n| n.contains("would run into")));
    }

    #[test]
    fn a_sliding_headstock_feeds_the_bar_out_along_z() {
        // the text itself: Z changes sign, arcs go the other way round, the nose's side changes, nothing stands off in front
        let fixed = "%\nO1000 (PART)\n(T0101 TOOL)\nG28 U0. W0.\nG0 X36. Z50.\nG42 G1 X20. Z0. F0.1 ( IN )\nG1 Z-30.\nG2 X24. Z-32. I2. K0.\nG3 X28. Z-34. I0. K-2.\nG40 G0 X82. Z3.\nM30\n%\n";
        let t = swiss_text(fixed, 3.0);
        assert_eq!(t, "%\nO1000 (PART)\n( SWISS: Z+ FEEDS THE BAR OUT. Z0 IS THE FRONT FACE AT THE TOOLS )\n(T0101 TOOL)\nG28 U0.\nG0 X36. Z-3.\nG41 G1 X20. Z0. F0.1 ( IN )\nG1 Z30.\nG3 X24. Z32. I2. K0.\nG2 X28. Z34. I0. K2.\nG40 G0 X82. Z-3.\nM30\n%\n");
        // ---- a job: face, one pass along the whole shaft, and part off
        let mut j = shaft();
        let t = j.turn.as_mut().unwrap();
        t.ops = vec![TurnOp::new(TurnKind::Face), TurnOp::new(TurnKind::Finish), TurnOp::new(TurnKind::PartOff)];
        let before = post(&j);
        j.turn.as_mut().unwrap().swiss.on = true;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let text = &p.text;
        assert!(text.contains("( SWISS: Z+ FEEDS THE BAR OUT") && text.contains("G28 U0.\n") && !text.contains("W0."), "{text}");
        // the bar is fed out to the far end of the part, and never drawn back more than 3 mm behind the tools
        let zs: Vec<f64> = text.lines().filter(|l| !l.starts_with('(')).flat_map(|l| l.split_whitespace().filter_map(|w| w.strip_prefix('Z').and_then(|v| v.parse::<f64>().ok())).collect::<Vec<_>>()).collect();
        assert!(zs.iter().all(|z| *z >= -3.0 - 1e-9) && zs.iter().copied().fold(f64::MIN, f64::max) > 50.0, "{zs:?}");
        // the simulator reads it as the same cuts on the same part: as far along it, and as much metal moved through
        let (a, b) = (check(&before.text), check(text));
        let cut = |an: &crate::gcode::Analysis| an.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| s.from[0].min(s.to[0])).fold(f64::MAX, f64::min);
        assert!((cut(&a) - cut(&b)).abs() < 1e-6, "{} {}", cut(&a), cut(&b));
        let reach = |an: &crate::gcode::Analysis| an.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| s.to[1].hypot(s.to[2])).fold(0.0, f64::max);
        assert!((reach(&a) - reach(&b)).abs() < 1e-6);
        assert_eq!(a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).count(), b.segments.iter().filter(|s| s.kind != MoveKind::Rapid).count());
        // the chuck is not what holds it: the fixed lathe's chuck checks are not made
        j.turn.as_mut().unwrap().machine.on = true;
        j.turn.as_mut().unwrap().machine.stick_out = 10.0;
        assert!(!post(&j).notes.iter().any(|n| n.contains("jaws") || n.contains("stands")), "{:?}", post(&j).notes);
        // ---- going back: a groove 20 mm along, after the bar has been fed out to 50, draws 27 mm of it back in
        let t = j.turn.as_mut().unwrap();
        t.ops.insert(2, TurnOp::new(TurnKind::Groove));
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.starts_with("Swiss: Groove cuts") && n.contains("drawn back into the guide bushing")), "{notes:?}");
        // grooved first, it is the long pass that then has to start 23 mm back: less, but still too much
        let t = j.turn.as_mut().unwrap();
        let groove = t.ops.remove(2);
        t.ops.insert(1, groove);
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.starts_with("Swiss: Finish turn cuts 23.0 mm back")) && !notes.iter().any(|n| n.starts_with("Swiss: Groove")), "{notes:?}");
        // a machine and a part that can stand 40 mm drawn back take either order
        j.turn.as_mut().unwrap().swiss.back_max = 40.0;
        assert!(!post(&j).notes.iter().any(|n| n.starts_with("Swiss:")));
        let t = j.turn.as_mut().unwrap();
        let groove = t.ops.remove(1);
        t.ops.insert(2, groove);
        assert!(!post(&j).notes.iter().any(|n| n.starts_with("Swiss:")));
        // a headstock that does not travel far enough for the part
        j.turn.as_mut().unwrap().swiss.stroke = 40.0;
        assert!(post(&j).notes.iter().any(|n| n.contains("further than the headstock's 40 mm of travel")));
        // a tailstock is not a sliding headstock's way
        let t = j.turn.as_mut().unwrap();
        t.swiss.stroke = 200.0;
        t.ops.insert(1, TurnOp::new(TurnKind::Centre));
        t.ops.insert(2, TurnOp::new(TurnKind::TailIn));
        t.ops.push(TurnOp::new(TurnKind::TailOut));
        assert!(post(&j).notes.iter().any(|n| n.contains("written as for a fixed-headstock lathe")));
    }

    fn t_width(j: &Job, k: TurnKind) -> f64 {
        j.turn.as_ref().unwrap().ops.iter().find(|o| o.kind == k).map_or(0.0, |o| o.width)
    }
}
