//! Material-removal model for 3-axis milling.
//!
//! The stock is a grid of heights (a "dexel" map): every cell remembers how
//! high the material still stands there. Sweeping a tool along a move lowers
//! the cells under it. That cannot represent undercuts, which a 3-axis tool
//! cannot make anyway.

use crate::gcode::parse::{Line, TokenKind};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum ToolKind {
    /// Flat-ended mill (also bull nose and face mills).
    Flat,
    Ball,
    /// Twist, spot and centre drills, countersinks: a conical point.
    Drill,
    Tap,
    ThreadMill,
    BoringBar,
    /// Conical cutter for edge breaks; `point_angle` is its included angle.
    ChamferMill,
    Reamer,
    /// Face mills, shell mills and fly cutters.
    FaceMill,
    /// Lathe grooving and part-off blades; the size is the blade width.
    Groove,
    // ---- more milling cutters ----
    /// An end mill with rounded corners; `corner` is their radius.
    BullNose,
    /// An end mill whose sides lean out; `taper` is the angle a side.
    Tapered,
    /// A tapered mill with a ball end.
    TaperedBall,
    /// A roughing (corncob) end mill.
    Roughing,
    /// A ball on a thinner neck, for undercuts.
    Lollipop,
    TSlot,
    Dovetail,
    /// A keyseat (Woodruff) cutter.
    Keyseat,
    /// A slitting saw.
    Saw,
    /// A corner-rounding cutter: it leaves a convex radius of `corner`.
    CornerRound,
    /// An engraving cutter or V-bit; `point_angle` is its included angle.
    Engraver,
    /// A barrel (circle-segment) cutter; `corner` is the radius of its side.
    Barrel,
    /// A high-feed mill.
    HighFeed,
    // ---- more hole-making tools ----
    SpotDrill,
    CentreDrill,
    Countersink,
    Counterbore,
    StepDrill,
    /// An indexable (insert) drill: nearly flat at the end.
    InsertDrill,
    /// A forming (roll) tap, which needs a bigger hole than a cutting tap.
    FormTap,
    BackBore,
    /// A fine-boring head.
    FineBore,
    // ---- lathe tools ----
    /// A turning tool with an insert; `insert` is its shape, `corner` its nose radius.
    TurnTool,
    /// A threading insert, outside or inside.
    ThreadTool,
    /// A grooving tool for the face of the part.
    FaceGroove,
    Knurl,
    /// A driven tool lying along the spindle (end work).
    LiveAxial,
    /// A driven tool pointing at the spindle (cross work).
    LiveRadial,
    // ---- other ----
    /// A touch probe: it measures, and cuts nothing.
    Probe,
}

/// The shape of a turning insert, by the letter it is known by.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, serde::Serialize, serde::Deserialize)]
pub enum Insert {
    /// 80 degree rhombus: the general roughing insert.
    #[default]
    C,
    /// 55 degree rhombus: for profiles.
    D,
    /// 35 degree rhombus: for fine profiles and undercuts.
    V,
    /// Triangle, 60 degrees.
    T,
    /// Trigon, 80 degrees with six edges.
    W,
    /// Square.
    S,
    /// Round.
    R,
}

impl Insert {
    pub const ALL: [Insert; 7] = [Insert::C, Insert::D, Insert::V, Insert::T, Insert::W, Insert::S, Insert::R];

    pub fn name(self) -> &'static str {
        match self {
            Insert::C => "C - 80° rhombus",
            Insert::D => "D - 55° rhombus",
            Insert::V => "V - 35° rhombus",
            Insert::T => "T - triangle",
            Insert::W => "W - trigon",
            Insert::S => "S - square",
            Insert::R => "R - round",
        }
    }

    /// The angle at the insert's cutting corner, degrees (a round one has none).
    pub fn nose_angle(self) -> f64 {
        match self {
            Insert::C | Insert::W => 80.0,
            Insert::D => 55.0,
            Insert::V => 35.0,
            Insert::T => 60.0,
            Insert::S => 90.0,
            Insert::R => 180.0,
        }
    }
}

/// Holders in common sizes: a name, the diameter at the nose, and the length worth checking.
pub const HOLDERS: [(&str, f64, f64); 14] = [
    ("ER16 collet chuck", 28.0, 50.0),
    ("ER25 collet chuck", 42.0, 60.0),
    ("ER32 collet chuck", 50.0, 65.0),
    ("ER40 collet chuck", 63.0, 75.0),
    ("Shrink fit, 6 mm", 21.0, 80.0),
    ("Shrink fit, 12 mm", 24.0, 90.0),
    ("Shrink fit, 20 mm", 33.0, 100.0),
    ("Hydraulic chuck, 20 mm", 42.0, 85.0),
    ("Side-lock (Weldon), 20 mm", 50.0, 63.0),
    ("Milling chuck, 32 mm", 70.0, 95.0),
    ("Shell mill arbor, 22 mm", 48.0, 40.0),
    ("Drill chuck, 13 mm", 50.0, 95.0),
    ("Tapping holder", 36.0, 70.0),
    ("Boring head", 64.0, 75.0),
];

impl ToolKind {
    /// The tools of a milling machine, in the order they are offered.
    pub const ALL: [ToolKind; 32] = [
        ToolKind::Flat,
        ToolKind::Ball,
        ToolKind::BullNose,
        ToolKind::Tapered,
        ToolKind::TaperedBall,
        ToolKind::Roughing,
        ToolKind::HighFeed,
        ToolKind::FaceMill,
        ToolKind::ChamferMill,
        ToolKind::Engraver,
        ToolKind::CornerRound,
        ToolKind::Barrel,
        ToolKind::Lollipop,
        ToolKind::TSlot,
        ToolKind::Dovetail,
        ToolKind::Keyseat,
        ToolKind::Saw,
        ToolKind::Drill,
        ToolKind::SpotDrill,
        ToolKind::CentreDrill,
        ToolKind::StepDrill,
        ToolKind::InsertDrill,
        ToolKind::Countersink,
        ToolKind::Counterbore,
        ToolKind::Reamer,
        ToolKind::Tap,
        ToolKind::FormTap,
        ToolKind::ThreadMill,
        ToolKind::BoringBar,
        ToolKind::FineBore,
        ToolKind::BackBore,
        ToolKind::Probe,
    ];

    /// The tools of a lathe's turret.
    pub const LATHE: [ToolKind; 7] = [ToolKind::TurnTool, ToolKind::Groove, ToolKind::FaceGroove, ToolKind::ThreadTool, ToolKind::Knurl, ToolKind::LiveAxial, ToolKind::LiveRadial];

    /// The plainer tool this one behaves as where its own shape is not
    /// modelled: in the simulation, the checks and the feeds suggested.
    pub fn like(self) -> ToolKind {
        match self {
            ToolKind::BullNose | ToolKind::Tapered | ToolKind::Roughing | ToolKind::TSlot | ToolKind::Dovetail | ToolKind::Keyseat | ToolKind::Saw | ToolKind::CornerRound | ToolKind::Barrel | ToolKind::HighFeed | ToolKind::Counterbore => ToolKind::Flat,
            ToolKind::TaperedBall | ToolKind::Lollipop | ToolKind::Probe => ToolKind::Ball,
            ToolKind::SpotDrill | ToolKind::CentreDrill | ToolKind::StepDrill | ToolKind::InsertDrill => ToolKind::Drill,
            ToolKind::Countersink | ToolKind::Engraver => ToolKind::ChamferMill,
            ToolKind::FormTap => ToolKind::Tap,
            ToolKind::BackBore | ToolKind::FineBore => ToolKind::BoringBar,
            ToolKind::FaceGroove => ToolKind::Groove,
            ToolKind::TurnTool | ToolKind::ThreadTool | ToolKind::Knurl | ToolKind::LiveAxial | ToolKind::LiveRadial => ToolKind::Flat,
            k => k,
        }
    }

    /// Tools with a conical tip, which have a point angle.
    pub fn pointed(self) -> bool {
        matches!(self.like(), ToolKind::Drill | ToolKind::ChamferMill)
    }

    /// Tools with a corner or nose radius worth giving.
    pub fn cornered(self) -> bool {
        matches!(self, ToolKind::BullNose | ToolKind::CornerRound | ToolKind::Barrel | ToolKind::HighFeed | ToolKind::TurnTool | ToolKind::Tapered)
    }

    /// Tools whose sides lean, which have a taper angle.
    pub fn tapered(self) -> bool {
        matches!(self, ToolKind::Tapered | ToolKind::TaperedBall | ToolKind::Dovetail)
    }

    /// Tools that cut under an overhang, which the simulation (stock as heights seen from above) cannot show.
    pub fn undercuts(self) -> bool {
        matches!(self, ToolKind::Lollipop | ToolKind::TSlot | ToolKind::Dovetail | ToolKind::Keyseat | ToolKind::Saw | ToolKind::BackBore)
    }

    /// The tip angle a tool of this kind usually has.
    pub fn usual_angle(self) -> f64 {
        match self {
            ToolKind::SpotDrill | ToolKind::Countersink | ToolKind::ChamferMill => 90.0,
            ToolKind::CentreDrill | ToolKind::Engraver => 60.0,
            ToolKind::InsertDrill => 180.0,
            _ => 118.0,
        }
    }

    /// Which part of the library list this belongs under.
    pub fn group(self) -> &'static str {
        match self {
            ToolKind::Probe => "Other",
            k if ToolKind::LATHE.contains(&k) => "Lathe",
            k if matches!(k.like(), ToolKind::Drill | ToolKind::Tap | ToolKind::Reamer | ToolKind::BoringBar) || matches!(k, ToolKind::Countersink | ToolKind::Counterbore | ToolKind::ThreadMill) => "Holes",
            _ => "Milling",
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            ToolKind::Flat => "end mill",
            ToolKind::Ball => "ball mill",
            ToolKind::Drill => "drill",
            ToolKind::Tap => "tap",
            ToolKind::ThreadMill => "thread mill",
            ToolKind::BoringBar => "boring bar",
            ToolKind::ChamferMill => "chamfer mill",
            ToolKind::Reamer => "reamer",
            ToolKind::FaceMill => "face mill",
            ToolKind::Groove => "groove tool",
            ToolKind::BullNose => "bull nose mill",
            ToolKind::Tapered => "tapered mill",
            ToolKind::TaperedBall => "tapered ball mill",
            ToolKind::Roughing => "roughing mill",
            ToolKind::Lollipop => "lollipop mill",
            ToolKind::TSlot => "T-slot cutter",
            ToolKind::Dovetail => "dovetail cutter",
            ToolKind::Keyseat => "keyseat cutter",
            ToolKind::Saw => "slitting saw",
            ToolKind::CornerRound => "corner-rounding cutter",
            ToolKind::Engraver => "engraving cutter",
            ToolKind::Barrel => "barrel cutter",
            ToolKind::HighFeed => "high-feed mill",
            ToolKind::SpotDrill => "spot drill",
            ToolKind::CentreDrill => "centre drill",
            ToolKind::Countersink => "countersink",
            ToolKind::Counterbore => "counterbore",
            ToolKind::StepDrill => "step drill",
            ToolKind::InsertDrill => "insert drill",
            ToolKind::FormTap => "form tap",
            ToolKind::BackBore => "back-boring bar",
            ToolKind::FineBore => "fine-boring head",
            ToolKind::TurnTool => "turning tool",
            ToolKind::ThreadTool => "threading tool",
            ToolKind::FaceGroove => "face-groove tool",
            ToolKind::Knurl => "knurling tool",
            ToolKind::LiveAxial => "driven tool, axial",
            ToolKind::LiveRadial => "driven tool, radial",
            ToolKind::Probe => "probe",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ToolShape {
    /// Millimetres. For a tap this is the thread's major diameter; for a
    /// boring bar it is the diameter being bored.
    pub diameter: f64,
    pub kind: ToolKind,
    /// Included angle of a drill's point, degrees.
    pub point_angle: f64,
    /// Corner radius of a bull nose mill, nose radius of a turning insert,
    /// the radius a corner-rounding cutter leaves, the side of a barrel cutter.
    #[serde(default)]
    pub corner: f64,
    /// How far each side of a tapered tool leans, degrees.
    #[serde(default)]
    pub taper: f64,
    /// A turning tool's insert.
    #[serde(default)]
    pub insert: Insert,
}

impl ToolShape {
    pub fn new(diameter: f64, kind: ToolKind) -> Self {
        Self { diameter, kind, point_angle: kind.usual_angle(), corner: 0.0, taper: 0.0, insert: Insert::C }
    }

    pub fn flat(diameter: f64) -> Self {
        Self::new(diameter, ToolKind::Flat)
    }

    pub fn is_ball(&self) -> bool {
        self.kind.like() == ToolKind::Ball
    }

    /// Taps, thread mills and boring bars leave a plain cylinder at this scale.
    fn flat_bottomed(&self) -> bool {
        !(self.kind.like() == ToolKind::Ball || self.kind.pointed())
    }

    /// How far the tool's surface sits above its tip at a squared distance
    /// `d2` from the axis (`r2` is the squared radius).
    fn lift(&self, d2: f64, r2: f64) -> f64 {
        match self.kind.like() {
            // rounded corners: flat in the middle, rising round the rim
            ToolKind::Flat if self.kind == ToolKind::BullNose && self.corner > 1e-6 => {
                let (r, c) = (r2.sqrt(), self.corner.min(r2.sqrt()));
                let out = d2.sqrt() - (r - c);
                if out <= 0.0 { 0.0 } else { c - (c * c - out * out).max(0.0).sqrt() }
            }
            ToolKind::Ball => r2.sqrt() - (r2 - d2).max(0.0).sqrt(),
            ToolKind::Drill | ToolKind::ChamferMill => {
                let half = (self.point_angle.clamp(40.0, 180.0) / 2.0).to_radians();
                // a 180 degree "point" is flat
                if half.tan() > 1e6 { 0.0 } else { d2.sqrt() / half.tan() }
            }
            _ => 0.0,
        }
    }
}

/// The rest of a tool beyond its cutting end: how long the flutes are, the
/// shank above them, and the holder it sits in. Millimetres.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ToolBody {
    /// Length of the cutting part, from the tip.
    pub flute_len: f64,
    pub shank_dia: f64,
    /// From the tip to the face of the holder.
    pub stickout: f64,
    pub holder_dia: f64,
    pub holder_len: f64,
    /// These are real measurements (from the library or typed in), so the
    /// shank and holder are checked against the part. Guessed bodies are only drawn.
    pub measured: bool,
    /// Minutes of cutting this tool is good for; 0 when not given.
    pub life: f64,
}

impl Default for ToolBody {
    fn default() -> Self {
        Self::guess(ToolShape::default())
    }
}

impl ToolBody {
    /// A plausible body for a tool of this size, for drawing when nothing better is known.
    pub fn guess(shape: ToolShape) -> Self {
        let d = shape.diameter.max(0.1);
        if shape.kind.undercuts() {
            // a head on a thinner neck: a thin disc for a slot cutter or a saw, a ball for a lollipop
            let head = match shape.kind {
                ToolKind::Saw => (d * 0.03).max(1.0),
                ToolKind::Lollipop => d,
                _ => (d * 0.4).max(1.0),
            };
            return Self { flute_len: head, shank_dia: (d * 0.5).max(1.0), stickout: head + (d * 2.0).max(20.0), holder_dia: (d * 0.5 + 22.0).max(32.0), holder_len: 45.0, measured: false, life: 0.0 };
        }
        let face = shape.kind == ToolKind::FaceMill;
        let flute_len = if face { (d * 0.25).clamp(6.0, 25.0) } else { (d * 3.0).clamp(6.0, 75.0) };
        let stickout = if face { flute_len + 30.0 } else { (d * 5.0).clamp(flute_len + 6.0, 120.0) };
        Self {
            flute_len,
            shank_dia: if face { (d * 0.5).max(22.0) } else if d < 6.0 { 6.0 } else { d },
            stickout,
            holder_dia: if face { (d * 0.6).max(40.0) } else { (d + 22.0).max(32.0) },
            holder_len: 45.0,
            measured: false,
            life: 0.0,
        }
    }

    /// The parts above the flutes as (radius, start, length) along the tool
    /// from its tip: the shank, then the holder.
    pub fn upper_parts(&self) -> [(f64, f64, f64); 2] {
        let shank_len = (self.stickout - self.flute_len).max(0.0);
        [
            (self.shank_dia / 2.0, self.flute_len, shank_len),
            (self.holder_dia / 2.0, self.stickout.max(self.flute_len), self.holder_len.max(0.0)),
        ]
    }
}

/// A tool kept in the library, ready to be assigned to a tool number.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LibraryTool {
    pub name: String,
    pub shape: ToolShape,
    pub body: ToolBody,
}

/// A column of the tool library's table, to put its tools in order by.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToolColumn {
    Name,
    Type,
    Diameter,
    Corner,
    Flute,
    StickOut,
}

/// Which tools of the library its table shows, and in what order: the library itself is left as it is.
#[derive(Debug, Clone, PartialEq)]
pub struct ToolFilter {
    /// The types that are not shown.
    pub off: Vec<ToolKind>,
    /// Diameters shown: 0 any, 1 equal to `dia`, 2 less than it, 3 greater.
    pub dia_how: u8,
    pub dia: f64,
    /// Ends shown: with no radius, with a corner radius, with a full radius (a ball).
    pub radius: [bool; 3],
    /// Tools shown: 0 all, 1 a mill's, 2 a lathe's.
    pub machine: u8,
    /// The column the table is in order by, and whether upwards: none for the order the library is in.
    pub sort: Option<(ToolColumn, bool)>,
}

impl Default for ToolFilter {
    fn default() -> Self {
        Self { off: Vec::new(), dia_how: 0, dia: 6.0, radius: [true; 3], machine: 0, sort: None }
    }
}

impl ToolFilter {
    /// Whether nothing is held back: every tool is shown (in whatever order).
    pub fn shows_all(&self) -> bool {
        self.off.is_empty() && self.dia_how == 0 && self.radius == [true; 3] && self.machine == 0
    }

    /// Show every tool again, in the order the table is in.
    pub fn reset(&mut self) {
        *self = Self { sort: self.sort, dia: self.dia, ..Self::default() };
    }

    /// Whether a tool is shown. `search` is what has been typed to find one by: part of its name, its type
    /// or its size, in small letters.
    pub fn shows(&self, t: &LibraryTool, search: &str) -> bool {
        let kind = t.shape.kind;
        if self.off.contains(&kind) || !self.radius[t.radius_type()] {
            return false;
        }
        let lathe = ToolKind::LATHE.contains(&kind);
        if (self.machine == 1 && lathe) || (self.machine == 2 && !lathe) {
            return false;
        }
        let d = t.shape.diameter;
        let sized = match self.dia_how {
            1 => (d - self.dia).abs() < 5e-4,
            2 => d < self.dia - 5e-4,
            3 => d > self.dia + 5e-4,
            _ => true,
        };
        sized && (search.is_empty() || t.name.to_lowercase().contains(search) || format!("{} mm {}", d, kind.name()).contains(search))
    }

    /// The tools shown, as their places in the library, in the order the table has them.
    pub fn view(&self, library: &[LibraryTool], search: &str) -> Vec<usize> {
        let search = search.trim().to_lowercase();
        let mut rows: Vec<usize> = (0..library.len()).filter(|&i| self.shows(&library[i], &search)).collect();
        if let Some((column, upwards)) = self.sort {
            let number = |t: &LibraryTool| match column {
                ToolColumn::Diameter => t.shape.diameter,
                ToolColumn::Corner => t.corner_radius().unwrap_or(-1.0),
                ToolColumn::Flute => t.body.flute_len,
                _ => t.body.stickout,
            };
            // (tools that are alike in the column keep the order the library has them in)
            rows.sort_by(|&a, &b| {
                let (a, b) = (&library[a], &library[b]);
                let order = match column {
                    ToolColumn::Name => a.name.to_lowercase().cmp(&b.name.to_lowercase()),
                    ToolColumn::Type => a.shape.kind.name().cmp(b.shape.kind.name()),
                    _ => number(a).total_cmp(&number(b)),
                };
                if upwards { order } else { order.reverse() }
            });
        }
        rows
    }
}

impl LibraryTool {
    /// The radius on the tool's end: half its diameter for a ball, the corner radius of one that has
    /// corners, none for a tool with a square or pointed end.
    pub fn corner_radius(&self) -> Option<f64> {
        match self.radius_type() {
            2 => Some(self.shape.diameter / 2.0),
            1 => Some(self.shape.corner),
            _ => None,
        }
    }

    /// 0 for an end with no radius, 1 for a corner radius, 2 for a full one.
    pub fn radius_type(&self) -> usize {
        let kind = self.shape.kind;
        if matches!(kind, ToolKind::Ball | ToolKind::TaperedBall | ToolKind::Lollipop) {
            2
        } else if kind.cornered() && self.shape.corner > 1e-9 {
            1
        } else {
            0
        }
    }

    pub fn new(name: &str, diameter: f64, kind: ToolKind) -> Self {
        let shape = ToolShape::new(diameter, kind);
        let mut body = ToolBody::guess(shape);
        body.measured = true;
        Self { name: name.to_string(), shape, body }
    }

    /// A small starting set, so the library is not empty the first time it is opened.
    pub fn starter_set() -> Vec<LibraryTool> {
        let mut spot = LibraryTool::new("10 mm spot drill 90°", 10.0, ToolKind::Drill);
        spot.shape.point_angle = 90.0;
        let mut chamfer = LibraryTool::new("12 mm chamfer mill 90°", 12.0, ToolKind::ChamferMill);
        chamfer.shape.point_angle = 90.0;
        vec![
            LibraryTool::new("3 mm end mill", 3.0, ToolKind::Flat),
            LibraryTool::new("6 mm end mill", 6.0, ToolKind::Flat),
            LibraryTool::new("10 mm end mill", 10.0, ToolKind::Flat),
            LibraryTool::new("12 mm end mill", 12.0, ToolKind::Flat),
            LibraryTool::new("6 mm ball mill", 6.0, ToolKind::Ball),
            LibraryTool::new("5 mm drill", 5.0, ToolKind::Drill),
            LibraryTool::new("8.5 mm drill", 8.5, ToolKind::Drill),
            spot,
            chamfer,
            LibraryTool::new("50 mm face mill", 50.0, ToolKind::FaceMill),
        ]
    }

    /// One tool of every type beyond the plain ones, in an ordinary size:
    /// something to start from, to be corrected to the tools actually owned.
    pub fn examples() -> Vec<LibraryTool> {
        let with = |name: &str, d: f64, kind: ToolKind, set: &dyn Fn(&mut LibraryTool)| {
            let mut t = LibraryTool::new(name, d, kind);
            set(&mut t);
            t
        };
        let plain = |_: &mut LibraryTool| {};
        vec![
            with("10 mm bull nose R1", 10.0, ToolKind::BullNose, &|t| t.shape.corner = 1.0),
            with("3 mm tapered mill 5°", 3.0, ToolKind::Tapered, &|t| t.shape.taper = 5.0),
            with("2 mm tapered ball 3°", 2.0, ToolKind::TaperedBall, &|t| t.shape.taper = 3.0),
            with("12 mm roughing mill", 12.0, ToolKind::Roughing, &plain),
            with("25 mm high-feed mill R2", 25.0, ToolKind::HighFeed, &|t| t.shape.corner = 2.0),
            with("6 mm engraving cutter 60°", 6.0, ToolKind::Engraver, &plain),
            with("12 mm corner-rounding R3", 12.0, ToolKind::CornerRound, &|t| t.shape.corner = 3.0),
            with("10 mm barrel cutter R50", 10.0, ToolKind::Barrel, &|t| t.shape.corner = 50.0),
            with("8 mm lollipop mill", 8.0, ToolKind::Lollipop, &|t| t.body.shank_dia = 5.0),
            with("21 mm T-slot cutter", 21.0, ToolKind::TSlot, &|t| { t.body.flute_len = 9.0; t.body.shank_dia = 10.0; }),
            with("20 mm dovetail cutter 60°", 20.0, ToolKind::Dovetail, &|t| { t.shape.taper = 30.0; t.body.flute_len = 8.0; t.body.shank_dia = 10.0; }),
            with("16 mm keyseat cutter", 16.0, ToolKind::Keyseat, &|t| { t.body.flute_len = 4.0; t.body.shank_dia = 8.0; }),
            with("63 mm slitting saw", 63.0, ToolKind::Saw, &|t| { t.body.flute_len = 2.0; t.body.shank_dia = 22.0; }),
            with("10 mm spot drill 90°", 10.0, ToolKind::SpotDrill, &plain),
            with("3.15 mm centre drill 60°", 3.15, ToolKind::CentreDrill, &plain),
            with("9 / 14 mm step drill", 9.0, ToolKind::StepDrill, &plain),
            with("20 mm insert drill", 20.0, ToolKind::InsertDrill, &plain),
            with("16 mm countersink 90°", 16.0, ToolKind::Countersink, &plain),
            with("11 mm counterbore", 11.0, ToolKind::Counterbore, &plain),
            with("M6 form tap", 6.0, ToolKind::FormTap, &plain),
            with("20 mm fine-boring head", 20.0, ToolKind::FineBore, &plain),
            with("25 mm back-boring bar", 25.0, ToolKind::BackBore, &plain),
            with("6 mm probe", 6.0, ToolKind::Probe, &|t| { t.body.flute_len = 6.0; t.body.shank_dia = 4.0; }),
            with("CNMG turning tool R0.8", 12.0, ToolKind::TurnTool, &|t| { t.shape.insert = Insert::C; t.shape.corner = 0.8; }),
            with("DNMG profiling tool R0.4", 12.0, ToolKind::TurnTool, &|t| { t.shape.insert = Insert::D; t.shape.corner = 0.4; }),
            with("VNMG finishing tool R0.4", 12.0, ToolKind::TurnTool, &|t| { t.shape.insert = Insert::V; t.shape.corner = 0.4; }),
            with("60° threading tool", 3.0, ToolKind::ThreadTool, &plain),
            with("3 mm face-groove tool", 3.0, ToolKind::FaceGroove, &plain),
            with("20 mm knurling tool", 20.0, ToolKind::Knurl, &plain),
            with("8 mm driven tool, axial", 8.0, ToolKind::LiveAxial, &plain),
            with("8 mm driven tool, radial", 8.0, ToolKind::LiveRadial, &plain),
        ]
    }

    /// Is this library tool the one a program is describing? Same type and
    /// the same diameter to within a hundredth.
    pub fn matches(&self, shape: ToolShape) -> bool {
        self.shape.kind == shape.kind && (self.shape.diameter - shape.diameter).abs() < 0.011
    }
}

impl Default for ToolShape {
    fn default() -> Self {
        Self::flat(6.0)
    }
}

#[derive(Debug, Clone)]
pub struct Stock {
    pub nx: usize,
    pub ny: usize,
    /// Cell size, mm.
    pub cell: f64,
    /// Lower-left corner, mm.
    pub origin: [f64; 2],
    pub top: f64,
    pub bottom: f64,
    /// Remaining height per cell, row-major (`j * nx + i`).
    pub h: Vec<f32>,
    /// Heights for drawing. The same as `h`, except in the row of cells just
    /// outside each wall, which are lowered by how close the wall really is.
    /// `h` only knows whether a cell's centre was under the tool, so a curved
    /// wall is a staircase in it; here the wall's true place within the cell
    /// is kept, and a surface drawn through these heights follows the curve.
    pub soft: Vec<f32>,
    /// Which tool last cut each cell (see [`paint_of`]); 0 where nothing has.
    pub by: Vec<u8>,
    /// The mark written into `by` by the cuts that follow.
    pub paint: u8,
    /// Cells a rapid move ploughed through.
    pub gouged: Vec<bool>,
    /// Number of rapid moves that touched material.
    pub rapid_hits: usize,
    /// Number of moves on which the shank or holder touched material.
    pub holder_hits: usize,
    /// Volume inside the grid that was never stock (round a bar), mm^3.
    pub never_there: f64,
    /// Everything cut away so far, mm^3, counted as it goes: the difference
    /// across one move is what that move took.
    pub taken: f64,
}

impl Stock {
    /// A block spanning `min..max` in XY, with about `resolution` cells along
    /// its longer side.
    pub fn new(min: [f64; 2], max: [f64; 2], top: f64, bottom: f64, resolution: usize) -> Self {
        let (w, d) = ((max[0] - min[0]).max(1e-3), (max[1] - min[1]).max(1e-3));
        let cell = w.max(d) / resolution.clamp(8, 2000) as f64;
        let nx = ((w / cell).ceil() as usize).max(1);
        let ny = ((d / cell).ceil() as usize).max(1);
        Self {
            nx,
            ny,
            cell,
            origin: min,
            top,
            bottom: bottom.min(top - 1e-3),
            h: vec![top as f32; nx * ny],
            soft: vec![top as f32; nx * ny],
            by: vec![0; nx * ny],
            paint: 0,
            gouged: vec![false; nx * ny],
            rapid_hits: 0,
            holder_hits: 0,
            never_there: 0.0,
            taken: 0.0,
        }
    }

    pub fn height(&self, i: usize, j: usize) -> f32 {
        self.h[j * self.nx + i]
    }

    /// Material removed so far, mm^3.
    pub fn removed_volume(&self) -> f64 {
        let area = self.cell * self.cell;
        self.h.iter().map(|h| (self.top - *h as f64).max(0.0) * area).sum::<f64>() - self.never_there
    }

    /// Make the stock a round bar standing upright: outside the circle there
    /// was never any material.
    pub fn make_round(&mut self, centre: [f64; 2], radius: f64) {
        let before = self.removed_volume();
        for j in 0..self.ny {
            let y = self.origin[1] + (j as f64 + 0.5) * self.cell - centre[1];
            for i in 0..self.nx {
                let x = self.origin[0] + (i as f64 + 0.5) * self.cell - centre[0];
                if x * x + y * y > radius * radius {
                    let k = j * self.nx + i;
                    self.h[k] = self.bottom as f32;
                    self.soft[k] = self.bottom as f32;
                }
            }
        }
        self.never_there += self.removed_volume() - before;
    }

    /// Sweep the non-cutting parts of a tool (shank and holder) along a move
    /// whose tip goes from `from` to `to`. Wherever they would have to pass
    /// through material, that material is taken off and marked like a crash,
    /// and the move is counted once.
    pub fn cut_body(&mut self, from: [f64; 3], to: [f64; 3], body: &ToolBody) {
        if !body.measured {
            return;
        }
        let before = self.rapid_hits;
        for (radius, start, len) in body.upper_parts() {
            if len <= 0.0 || radius <= 0.0 {
                continue;
            }
            let lift = |p: [f64; 3]| [p[0], p[1], p[2] + start];
            self.cut(lift(from), lift(to), ToolShape::flat(radius * 2.0), true);
        }
        if self.rapid_hits > before {
            self.rapid_hits = before;
            self.holder_hits += 1;
        }
    }

    /// Sweep a tool from `from` to `to` (tool tip positions, mm).
    pub fn cut(&mut self, from: [f64; 3], to: [f64; 3], tool: ToolShape, rapid: bool) {
        if tool.kind == ToolKind::Probe {
            return; // a probe touches; it takes nothing off
        }
        let r = (tool.diameter / 2.0).max(1e-3);
        if from[2].min(to[2]) >= self.top {
            return; // entirely above the stock
        }
        let (dx, dy, dz) = (to[0] - from[0], to[1] - from[1], to[2] - from[2]);
        let len2 = dx * dx + dy * dy;
        let cell = self.cell;
        let to_i = |x: f64, n: usize| -> usize { (((x - 0.0) / cell).floor().max(0.0) as usize).min(n.saturating_sub(1)) };
        // one cell more than the tool covers, for the softened edge
        let reach = r + cell;
        let x_lo = from[0].min(to[0]) - reach - self.origin[0];
        let x_hi = from[0].max(to[0]) + reach - self.origin[0];
        let y_lo = from[1].min(to[1]) - reach - self.origin[1];
        let y_hi = from[1].max(to[1]) + reach - self.origin[1];
        if x_hi < 0.0 || y_hi < 0.0 || x_lo > self.nx as f64 * cell || y_lo > self.ny as f64 * cell {
            return;
        }
        let (i0, i1) = (to_i(x_lo, self.nx), to_i(x_hi, self.nx));
        let (j0, j1) = (to_i(y_lo, self.ny), to_i(y_hi, self.ny));
        let r2 = r * r;
        let mut hit = false;
        for j in j0..=j1 {
            let cy = self.origin[1] + (j as f64 + 0.5) * cell;
            for i in i0..=i1 {
                let cx = self.origin[0] + (i as f64 + 0.5) * cell;
                let (px, py) = (cx - from[0], cy - from[1]);
                // how far the cell is from the tool's path, seen from above
                let t_near = if len2 < 1e-12 { 0.0 } else { ((px * dx + py * dy) / len2).clamp(0.0, 1.0) };
                let (ex, ey) = (px - t_near * dx, py - t_near * dy);
                let d2_near = ex * ex + ey * ey;
                if d2_near > r2 {
                    if d2_near < reach * reach {
                        // just outside the wall the tool leaves: lower the drawn
                        // height by how near the wall is, so it sits in the right place
                        let k = j * self.nx + i;
                        let z_tip = if len2 < 1e-12 { from[2].min(to[2]) } else { from[2] + t_near * dz };
                        let z_edge = (z_tip + tool.lift(r2, r2)).max(self.bottom);
                        let hk = self.h[k] as f64;
                        if z_edge < hk {
                            let away = ((d2_near.sqrt() - r) / cell).clamp(0.0, 1.0);
                            let v = (z_edge + away * (hk - z_edge)) as f32;
                            if v < self.soft[k] {
                                self.soft[k] = v;
                                // the wall beside this cell is this tool's work
                                self.by[k] = self.paint;
                            }
                        }
                    }
                    continue;
                }
                let z = if len2 < 1e-12 {
                    // straight plunge or retract
                    let d2 = px * px + py * py;
                    if d2 > r2 {
                        continue;
                    }
                    from[2].min(to[2]) + tool.lift(d2, r2)
                } else if !tool.flat_bottomed() {
                    // closest approach in plan view
                    let t = ((px * dx + py * dy) / len2).clamp(0.0, 1.0);
                    let (ex, ey) = (px - t * dx, py - t * dy);
                    let d2 = ex * ex + ey * ey;
                    if d2 > r2 {
                        continue;
                    }
                    let mut z = from[2] + t * dz + tool.lift(d2, r2);
                    // on a sloping move the tool can be lower over this spot at one end of
                    // the move than where it passes closest: the ends are exact
                    let d0 = px * px + py * py;
                    if d0 <= r2 {
                        z = z.min(from[2] + tool.lift(d0, r2));
                    }
                    let (qx, qy) = (px - dx, py - dy);
                    let d1 = qx * qx + qy * qy;
                    if d1 <= r2 {
                        z = z.min(to[2] + tool.lift(d1, r2));
                    }
                    z
                } else {
                    // flat end: the cell is under the tool for t in [t0, t1];
                    // the lowest point of the move in that span is what it sees
                    let b = px * dx + py * dy;
                    let c = px * px + py * py - r2;
                    let disc = b * b - len2 * c;
                    if disc < 0.0 {
                        continue;
                    }
                    let s = disc.sqrt();
                    let t0 = ((b - s) / len2).max(0.0);
                    let t1 = ((b + s) / len2).min(1.0);
                    if t0 > t1 {
                        continue;
                    }
                    from[2] + dz * if dz < 0.0 { t1 } else { t0 }
                };
                let k = j * self.nx + i;
                if z < self.h[k] as f64 - 1e-6 {
                    // heights are kept to about a micron: a rapid that only "cuts" by
                    // that much is lifting off a surface it has just cut, not crashing
                    let deep = self.h[k] as f64 - z > 2e-3;
                    self.taken += ((self.h[k] as f64).min(self.top) - z.max(self.bottom)).max(0.0) * cell * cell;
                    self.h[k] = z.max(self.bottom) as f32;
                    self.soft[k] = self.soft[k].min(self.h[k]);
                    self.by[k] = self.paint;
                    if rapid && deep {
                        self.gouged[k] = true;
                        hit = true;
                    }
                }
            }
        }
        if hit {
            self.rapid_hits += 1;
        }
    }
}

#[cfg(test)]
mod soft_edge_tests {
    use super::*;

    /// Around a plunged hole the drawn heights fall off with distance from the
    /// wall, rather than jumping cell by cell, and never rise above the exact ones.
    #[test]
    fn drawn_heights_follow_a_round_wall() {
        let mut st = Stock::new([0.0, 0.0], [20.0, 20.0], 0.0, -10.0, 40);
        let r = 4.1;
        st.cut([10.0, 10.0, 5.0], [10.0, 10.0, -5.0], ToolShape::flat(r * 2.0), false);
        let mut partial = 0;
        for j in 0..st.ny {
            for i in 0..st.nx {
                let k = j * st.nx + i;
                let (x, y) = (st.origin[0] + (i as f64 + 0.5) * st.cell - 10.0, st.origin[1] + (j as f64 + 0.5) * st.cell - 10.0);
                let d = (x * x + y * y).sqrt();
                assert!(st.soft[k] <= st.h[k] + 1e-6);
                if d > r && d < r + st.cell {
                    // the nearer the wall, the lower
                    let want = -5.0 + (d - r) / st.cell * 5.0;
                    assert!((st.soft[k] as f64 - want).abs() < 1e-3, "{} {}", st.soft[k], want);
                    assert_eq!(st.h[k], 0.0);
                    partial += 1;
                } else {
                    assert_eq!(st.soft[k], st.h[k]);
                }
            }
        }
        assert!(partial > 20);
    }

    /// Each model remembers the tool that last cut a spot.
    #[test]
    fn cuts_remember_their_tool() {
        let mut st = Stock::new([0.0, 0.0], [20.0, 20.0], 0.0, -10.0, 40);
        st.paint = paint_of(1);
        st.cut([5.0, 10.0, -2.0], [15.0, 10.0, -2.0], ToolShape::flat(6.0), false);
        st.paint = paint_of(2);
        st.cut([10.0, 10.0, 5.0], [10.0, 10.0, -5.0], ToolShape::flat(2.0), false);
        let at = |x: f64, y: f64| st.by[(y / st.cell) as usize * st.nx + (x / st.cell) as usize];
        assert_eq!(at(6.2, 10.2), paint_of(1));
        assert_eq!(at(10.2, 10.2), paint_of(2));
        assert_eq!(at(2.2, 2.2), 0);

        let mut vx = VoxelStock::new([0.0, 0.0, -10.0], [20.0, 20.0, 0.0], 40, None);
        vx.paint = paint_of(7);
        vx.cut_move_len([10.0, 10.0, -3.0], [10.0, 10.0, -3.0], [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], ToolShape::flat(4.0), 20.0, false);
        let n = vx.n;
        let idx = ((n[2] - 1) * n[1] + n[1] / 2) * n[0] + n[0] / 2;
        assert_eq!(vx.v[idx], CUT);
        assert_eq!(vx.by[idx], paint_of(7));

        let mut ls = LatheStock::new(-30.0, 0.0, 20.0, 100);
        ls.paint = paint_of(3);
        ls.cut((15.0, 0.0), (15.0, -10.0), LatheCut::Outside { reach: 0.0 }, false);
        assert_eq!(ls.by_outer[ls.nz - 5], paint_of(3));
        assert_eq!(ls.by_outer[5], 0);
    }
}

/// The mark a model keeps for work done by tool number `tool`. Never 0, which
/// means "not cut"; `mark - 1` has the same colour in the viewer as the tool.
pub fn paint_of(tool: u32) -> u8 {
    (tool % 248) as u8 + 1
}

/// Material-removal model for 4 and 5 axis work: a grid of small cubes.
///
/// A height map cannot hold a part that is cut from several sides, so here
/// the stock is a block of voxels and the tool, at any angle, removes the
/// ones it passes through.
#[derive(Debug, Clone)]
pub struct VoxelStock {
    /// Cells along X, Y, Z.
    pub n: [usize; 3],
    /// Cell size, mm.
    pub cell: f64,
    /// Minimum corner, mm.
    pub origin: [f64; 3],
    /// Per cell: [`EMPTY`], [`SOLID`] or [`CUT`]. Index is `(k * ny + j) * nx + i`.
    pub v: Vec<u8>,
    /// For removed cells, which tool took them (see [`paint_of`]).
    pub by: Vec<u8>,
    /// The mark written into `by` by the cuts that follow.
    pub paint: u8,
    /// Number of rapid moves that removed material.
    pub rapid_hits: usize,
    /// Number of moves on which the shank or holder touched material.
    pub holder_hits: usize,
    removed: usize,
    /// For turning cuts on a bar along X: the smallest outside radius and
    /// largest bore radius already turned at each X slice, so a slice is only
    /// swept again when a cut goes deeper.
    turned_outer: Vec<f32>,
    turned_inner: Vec<f32>,
    /// For a bar along X whose part has been handed to the sub-spindle: the first slice that is there, and
    /// whether that has happened (see [`LatheStock::first`]).
    first: usize,
    handed: bool,
}

/// Never part of the stock (outside a round bar, for instance).
pub const EMPTY: u8 = 0;
pub const SOLID: u8 = 1;
/// Was stock, removed by the tool.
pub const CUT: u8 = 2;

impl VoxelStock {
    /// A block spanning `min..max` with about `resolution` cells along its
    /// longest side. With `bar = Some((axis, centre, radius))` only the cells
    /// inside a round bar along that axis are material.
    pub fn new(min: [f64; 3], max: [f64; 3], resolution: usize, bar: Option<(usize, [f64; 2], f64)>) -> Self {
        let size = [(max[0] - min[0]).max(1e-3), (max[1] - min[1]).max(1e-3), (max[2] - min[2]).max(1e-3)];
        let cell = size[0].max(size[1]).max(size[2]) / resolution.clamp(8, 400) as f64;
        let n = [0, 1, 2].map(|i| ((size[i] / cell).ceil() as usize).max(1));
        let mut v = vec![SOLID; n[0] * n[1] * n[2]];
        if let Some((axis, centre, radius)) = bar {
            let (p, q) = [(1, 2), (0, 2), (0, 1)][axis.min(2)];
            for k in 0..n[2] {
                for j in 0..n[1] {
                    for i in 0..n[0] {
                        let c = [
                            min[0] + (i as f64 + 0.5) * cell,
                            min[1] + (j as f64 + 0.5) * cell,
                            min[2] + (k as f64 + 0.5) * cell,
                        ];
                        let (dp, dq) = (c[p] - centre[0], c[q] - centre[1]);
                        if dp * dp + dq * dq > radius * radius {
                            v[(k * n[1] + j) * n[0] + i] = EMPTY;
                        }
                    }
                }
            }
        }
        Self { n, cell, origin: min, by: vec![0; v.len()], paint: 0, v, rapid_hits: 0, holder_hits: 0, removed: 0, turned_outer: vec![f32::MAX; n[0]], turned_inner: vec![0.0; n[0]], first: 0, handed: false }
    }

    pub fn at(&self, i: usize, j: usize, k: usize) -> u8 {
        self.v[(k * self.n[1] + j) * self.n[0] + i]
    }

    /// State of the cell containing a point, or `EMPTY` outside the block.
    pub fn at_point(&self, p: [f64; 3]) -> u8 {
        let mut idx = [0usize; 3];
        for a in 0..3 {
            let f = ((p[a] - self.origin[a]) / self.cell).floor();
            if f < 0.0 || f >= self.n[a] as f64 {
                return EMPTY;
            }
            idx[a] = f as usize;
        }
        self.at(idx[0], idx[1], idx[2])
    }

    /// Material removed so far, mm^3.
    pub fn removed_volume(&self) -> f64 {
        self.removed as f64 * self.cell.powi(3)
    }

    /// Remove everything inside the tool standing at `tip`, pointing along the
    /// unit vector `axis` (from the tip towards the spindle). Returns true if
    /// any material went.
    fn cut_at(&mut self, tip: [f64; 3], axis: [f64; 3], tool: ToolShape, len: f64) -> bool {
        let tip_r = (tool.diameter / 2.0).max(1e-3);
        // how far each side leans: a dovetail cutter narrows upwards from its foot (60 degrees
        // if not said), a tapered mill widens
        let lean = match tool.kind {
            ToolKind::Dovetail => -(if tool.taper > 0.0 { tool.taper } else { 30.0 }).clamp(1.0, 80.0).to_radians().tan(),
            ToolKind::Tapered | ToolKind::TaperedBall => tool.taper.clamp(0.0, 60.0).to_radians().tan(),
            _ => 0.0,
        };
        // (the widest the tool gets anywhere along it, for finding what it could touch)
        let r = tip_r + (lean * len).max(0.0);
        let r2 = r * r;
        let tan_half = (tool.point_angle.clamp(40.0, 179.0) / 2.0).to_radians().tan();
        let top = [tip[0] + axis[0] * len, tip[1] + axis[1] * len, tip[2] + axis[2] * len];
        let mut lo = [0usize; 3];
        let mut hi = [0usize; 3];
        for a in 0..3 {
            let (mn, mx) = (tip[a].min(top[a]) - r, tip[a].max(top[a]) + r);
            let f0 = ((mn - self.origin[a]) / self.cell).floor();
            let f1 = ((mx - self.origin[a]) / self.cell).floor();
            if f1 < 0.0 || f0 >= self.n[a] as f64 {
                return false;
            }
            lo[a] = f0.max(0.0) as usize;
            hi[a] = (f1 as usize).min(self.n[a] - 1);
        }
        let mut hit = false;
        for k in lo[2]..=hi[2] {
            let z = self.origin[2] + (k as f64 + 0.5) * self.cell - tip[2];
            for j in lo[1]..=hi[1] {
                let y = self.origin[1] + (j as f64 + 0.5) * self.cell - tip[1];
                let row = (k * self.n[1] + j) * self.n[0];
                for i in lo[0]..=hi[0] {
                    if self.v[row + i] != SOLID {
                        continue;
                    }
                    let x = self.origin[0] + (i as f64 + 0.5) * self.cell - tip[0];
                    // height along the tool, and squared distance from its axis
                    let h = x * axis[0] + y * axis[1] + z * axis[2];
                    if h < 0.0 || h > len {
                        continue;
                    }
                    let d2 = (x * x + y * y + z * z - h * h).max(0.0);
                    if d2 > r2 {
                        continue;
                    }
                    let inside = match (tool.kind, tool.kind.like()) {
                        // a ball on a neck: the whole ball, top half as well, which is what cuts under an overhang
                        (ToolKind::Lollipop, _) => h <= 2.0 * tip_r && d2 + (h - tip_r) * (h - tip_r) <= tip_r * tip_r,
                        (ToolKind::Dovetail | ToolKind::Tapered, _) => d2.sqrt() <= (tip_r + lean * h).max(0.0),
                        (ToolKind::TaperedBall, _) if h < tip_r => d2 + (h - tip_r) * (h - tip_r) <= tip_r * tip_r,
                        (ToolKind::TaperedBall, _) => d2.sqrt() <= tip_r + lean * (h - tip_r),
                        (_, ToolKind::Ball) if h < r => d2 + (h - r) * (h - r) <= r2,
                        (_, ToolKind::Drill | ToolKind::ChamferMill) => d2.sqrt() <= h * tan_half,
                        _ => true,
                    };
                    if inside {
                        self.v[row + i] = CUT;
                        self.by[row + i] = self.paint;
                        self.removed += 1;
                        hit = true;
                    }
                }
            }
        }
        hit
    }

    /// A turning cut on a bar lying along X with its axis through Y0 Z0: the
    /// work spins, so the tool clears a whole ring. `from` and `to` are the
    /// tool tip as (radius, x).
    pub fn turn(&mut self, from: (f64, f64), to: (f64, f64), how: LatheCut, rapid: bool) {
        self.turn_at(from, to, how, rapid, None)
    }

    /// The part goes to the sub-spindle with its back face at this X (see [`LatheStock::hand_over`]): the
    /// bar behind the cut that parted them, or behind the back face, is no longer there.
    pub fn hand_over(&mut self, back_face: f64) {
        if self.handed {
            return;
        }
        self.handed = true;
        let (nx, ny, nz) = (self.n[0], self.n[1], self.n[2]);
        let slice = |x: f64| ((x - self.origin[0]) / self.cell).floor();
        let (lo, hi) = (slice(back_face - PARTED_NEAR), slice(back_face + PARTED_NEAR));
        if hi < 0.0 || lo >= nx as f64 {
            return;
        }
        let (lo, hi) = (lo.max(0.0) as usize, (hi as usize).min(nx - 1));
        let parted = (lo..=hi).rev().find(|&i| self.turned_outer[i] <= self.turned_inner[i].max(PARTED_WITHIN));
        let first = match parted {
            Some(i) => i + 1,
            None => slice(back_face + 1e-9).clamp(0.0, nx as f64) as usize,
        };
        self.first = first.max(self.first).min(nx);
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..self.first {
                    let idx = (k * ny + j) * nx + i;
                    // (what was cut there is no longer counted either: it is not part of what is left)
                    if self.v[idx] == CUT {
                        self.removed -= 1;
                    }
                    self.v[idx] = EMPTY;
                }
            }
        }
    }

    /// A turning cut, saying where the part is: `back` is the X of its back face when it is at the
    /// sub-spindle, where the tool comes from behind it (see [`LatheStock::cut_at`]).
    pub fn turn_at(&mut self, from: (f64, f64), to: (f64, f64), how: LatheCut, rapid: bool, back: Option<f64>) {
        if let Some(back_face) = back {
            self.hand_over(back_face);
        }
        let behind = back.is_some();
        let first = self.first;
        let dist = ((to.0 - from.0).powi(2) + (to.1 - from.1).powi(2)).sqrt();
        let steps = ((dist / (self.cell * 0.5)).ceil() as usize).clamp(1, 20_000);
        let (nx, ny, nz) = (self.n[0], self.n[1], self.n[2]);
        let mut hit = false;
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let r = (from.0 + (to.0 - from.0) * t).abs();
            let x = from.1 + (to.1 - from.1) * t;
            // which slices this cut reaches, and whether it clears outside or inside the radius
            let reaching = |reach: f64| if behind { (x - reach, x - 1e-9) } else { (x, x + reach) };
            let (x_a, x_b, radius, outside) = match how {
                LatheCut::Outside { reach } => (reaching(reach).0, reaching(reach).1, r, true),
                LatheCut::Inside { reach } => (reaching(reach).0, reaching(reach).1, r, false),
                LatheCut::Hole { radius } => {
                    if r >= radius * 0.5 {
                        continue; // off centre a drill is only being positioned
                    }
                    if behind { (self.origin[0], x - 1e-9, radius, false) } else { (x, self.origin[0] + nx as f64 * self.cell, radius, false) }
                }
            };
            let lo = ((x_a - self.origin[0]) / self.cell).floor();
            let hi = ((x_b - self.origin[0]) / self.cell).floor();
            if hi < first as f64 || lo >= nx as f64 {
                continue;
            }
            let r2 = radius * radius;
            for i in (lo.max(0.0) as usize).max(first)..=(hi as usize).min(nx - 1) {
                let deeper = if outside { (radius as f32) < self.turned_outer[i] - 1e-6 } else { (radius as f32) > self.turned_inner[i] + 1e-6 };
                if !deeper {
                    continue;
                }
                if outside {
                    self.turned_outer[i] = radius as f32;
                } else {
                    self.turned_inner[i] = radius as f32;
                }
                for k in 0..nz {
                    let z = self.origin[2] + (k as f64 + 0.5) * self.cell;
                    for j in 0..ny {
                        let idx = (k * ny + j) * nx + i;
                        if self.v[idx] != SOLID {
                            continue;
                        }
                        let y = self.origin[1] + (j as f64 + 0.5) * self.cell;
                        let d2 = y * y + z * z;
                        if (outside && d2 > r2) || (!outside && d2 < r2) {
                            self.v[idx] = CUT;
                            self.by[idx] = self.paint;
                            self.removed += 1;
                            hit = true;
                        }
                    }
                }
            }
        }
        if hit && rapid {
            self.rapid_hits += 1;
        }
    }

    /// Sweep the tool from one pose to another. The tip moves in a straight
    /// line and the axis turns evenly between the two directions.
    pub fn cut_move(&mut self, from: [f64; 3], to: [f64; 3], axis_from: [f64; 3], axis_to: [f64; 3], tool: ToolShape, rapid: bool) {
        let len = (tool.diameter * 4.0).max(30.0);
        self.cut_move_len(from, to, axis_from, axis_to, tool, len, rapid);
    }

    /// Sweep the shank and holder of a tool along a move. Material in their
    /// way is removed, and the move is counted as a holder collision.
    pub fn cut_body(&mut self, from: [f64; 3], to: [f64; 3], axis_from: [f64; 3], axis_to: [f64; 3], body: &ToolBody) {
        if !body.measured {
            return;
        }
        let before = self.rapid_hits;
        for (radius, start, len) in body.upper_parts() {
            if len <= 0.0 || radius <= 0.0 {
                continue;
            }
            let up = |p: [f64; 3], ax: [f64; 3]| [p[0] + ax[0] * start, p[1] + ax[1] * start, p[2] + ax[2] * start];
            self.cut_move_len(up(from, axis_from), up(to, axis_to), axis_from, axis_to, ToolShape::flat(radius * 2.0), len, true);
        }
        if self.rapid_hits > before {
            self.rapid_hits = before;
            self.holder_hits += 1;
        }
    }

    /// As [`Self::cut_move`], with the length of the cutting part given.
    #[allow(clippy::too_many_arguments)]
    pub fn cut_move_len(&mut self, from: [f64; 3], to: [f64; 3], axis_from: [f64; 3], axis_to: [f64; 3], tool: ToolShape, len: f64, rapid: bool) {
        let travel = ((to[0] - from[0]).powi(2) + (to[1] - from[1]).powi(2) + (to[2] - from[2]).powi(2)).sqrt();
        // how far the top of the cutter swings as the axis turns
        let swing = ((axis_to[0] - axis_from[0]).powi(2) + (axis_to[1] - axis_from[1]).powi(2) + (axis_to[2] - axis_from[2]).powi(2)).sqrt() * len;
        let steps = (((travel + swing) / (self.cell * 0.8)).ceil() as usize).clamp(1, 4000);
        let mut hit = false;
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let mut p = [0.0; 3];
            let mut ax = [0.0; 3];
            for a in 0..3 {
                p[a] = from[a] + (to[a] - from[a]) * t;
                ax[a] = axis_from[a] + (axis_to[a] - axis_from[a]) * t;
            }
            let m = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]).sqrt();
            if m < 1e-9 {
                continue;
            }
            hit |= self.cut_at(p, [ax[0] / m, ax[1] / m, ax[2] / m], tool, len);
        }
        if hit && rapid {
            self.rapid_hits += 1;
        }
    }
}

/// How a lathe tool removes material from the bar.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum LatheCut {
    /// Turning, facing, grooving: everything outside the tip's radius goes,
    /// over `reach` millimetres of Z behind the tip.
    Outside { reach: f64 },
    /// Boring: everything inside the tip's radius goes.
    Inside { reach: f64 },
    /// A drill, reamer or tap on the centre line opens a hole of this radius.
    Hole { radius: f64 },
}

impl LatheCut {
    pub fn for_tool(tool: ToolShape) -> Self {
        match tool.kind.like() {
            ToolKind::BoringBar => LatheCut::Inside { reach: 3.0 },
            ToolKind::Drill | ToolKind::Reamer | ToolKind::Tap => LatheCut::Hole { radius: tool.diameter / 2.0 },
            ToolKind::Groove => LatheCut::Outside { reach: tool.diameter.max(0.5) },
            _ => LatheCut::Outside { reach: 3.0 },
        }
    }
}

/// Material-removal model for turning: the bar is a stack of thin discs along
/// Z, each remembering its outer radius and the radius of any hole through it.
#[derive(Debug, Clone)]
pub struct LatheStock {
    pub nz: usize,
    /// Disc thickness, mm.
    pub cell: f64,
    /// Z of the chuck end, mm.
    pub z0: f64,
    /// Radius of the uncut bar, mm.
    pub radius: f64,
    pub outer: Vec<f32>,
    pub inner: Vec<f32>,
    /// Which tool last turned the outside / the bore of each disc (see [`paint_of`]).
    pub by_outer: Vec<u8>,
    pub by_inner: Vec<u8>,
    /// The mark written by the cuts that follow.
    pub paint: u8,
    pub rapid_hits: usize,
    /// The first disc that is there. All of them, until the part is cut off and handed to the sub-spindle:
    /// from then on the bar behind the part is somewhere else, and only the part is left to cut or to hit.
    pub first: usize,
    /// Whether the part has been handed over.
    pub handed: bool,
}

/// How near the centre line a bar has to be turned for it to count as cut through, mm of radius.
const PARTED_WITHIN: f32 = 1.0;
/// How far from the back face the cut that parted the bar is looked for, mm.
const PARTED_NEAR: f64 = 12.0;

impl LatheStock {
    pub fn new(z_min: f64, z_max: f64, radius: f64, resolution: usize) -> Self {
        let len = (z_max - z_min).max(1e-3);
        let nz = resolution.clamp(16, 4000);
        Self {
            nz,
            cell: len / nz as f64,
            z0: z_min,
            radius,
            outer: vec![radius as f32; nz],
            by_outer: vec![0; nz],
            by_inner: vec![0; nz],
            paint: 0,
            inner: vec![0.0; nz],
            rapid_hits: 0,
            first: 0,
            handed: false,
        }
    }

    /// Outer and inner radius at a Z position (0, 0 beyond the ends).
    pub fn at(&self, z: f64) -> (f64, f64) {
        let f = ((z - self.z0) / self.cell).floor();
        if f < 0.0 || f >= self.nz as f64 {
            return (0.0, 0.0);
        }
        let i = f as usize;
        (self.outer[i] as f64, (self.inner[i] as f64).min(self.outer[i] as f64))
    }

    /// Material removed so far, mm^3.
    pub fn removed_volume(&self) -> f64 {
        let full = std::f64::consts::PI * self.radius * self.radius * self.cell;
        // (of the discs that are there: the bar a part was handed over from is not cut away, it is elsewhere)
        (self.first..self.nz)
            .map(|i| {
                let (ro, ri) = (self.outer[i] as f64, (self.inner[i] as f64).min(self.outer[i] as f64));
                full - std::f64::consts::PI * (ro * ro - ri * ri) * self.cell
            })
            .sum()
    }

    /// The part goes to the sub-spindle, held by its front, with its back face at this Z: the bar it was
    /// cut from stays where it was, which is no longer in front of the tools. Everything behind the cut that
    /// parted them is taken away, without counting as cut; where no such cut is found near the back face,
    /// everything behind the back face.
    pub fn hand_over(&mut self, back_face: f64) {
        if self.handed {
            return;
        }
        self.handed = true;
        let disc = |z: f64| ((z - self.z0) / self.cell).floor();
        let (lo, hi) = (disc(back_face - PARTED_NEAR), disc(back_face + PARTED_NEAR));
        if hi < 0.0 || lo >= self.nz as f64 {
            return;
        }
        let (lo, hi) = (lo.max(0.0) as usize, (hi as usize).min(self.nz - 1));
        let parted = (lo..=hi).rev().find(|&i| self.outer[i] <= self.inner[i].max(PARTED_WITHIN));
        let first = match parted {
            Some(i) => i + 1,
            None => disc(back_face + 1e-9).clamp(0.0, self.nz as f64) as usize,
        };
        self.first = first.max(self.first).min(self.nz);
        for i in 0..self.first {
            self.outer[i] = 0.0;
            self.inner[i] = 0.0;
        }
    }

    /// Sweep the tool tip from `from` to `to`, each given as (radius, z), at the main spindle.
    pub fn cut(&mut self, from: (f64, f64), to: (f64, f64), how: LatheCut, rapid: bool) {
        self.cut_at(from, to, how, rapid, None)
    }

    /// The same, saying where the part is: `back` is the Z of its back face when it is at the sub-spindle,
    /// held by its front, with the tool working on its back. There the tool comes from behind the part: a
    /// turning tool's body lies behind its tip and not in front of it, and a drill opens its hole from the
    /// back face inwards and not from the front face. Before 2026-12-17 every move was cut as at the main
    /// spindle: a drill in the back of a part bored it through to the front, and the tools drawing back
    /// behind the part were counted as rapid moves through the bar it had been cut from.
    pub fn cut_at(&mut self, from: (f64, f64), to: (f64, f64), how: LatheCut, rapid: bool, back: Option<f64>) {
        if let Some(back_face) = back {
            self.hand_over(back_face);
        }
        let behind = back.is_some();
        let dist = ((to.0 - from.0).powi(2) + (to.1 - from.1).powi(2)).sqrt();
        let steps = ((dist / (self.cell * 0.5)).ceil() as usize).clamp(1, 20_000);
        let mut hit = false;
        let first = self.first;
        // (the discs from one Z to another, of those that are there)
        let cells = move |z_a: f64, z_b: f64, nz: usize, z0: f64, cell: f64| -> Option<(usize, usize)> {
            let lo = ((z_a - z0) / cell).floor();
            let hi = ((z_b - z0) / cell).floor();
            if hi < first as f64 || lo >= nz as f64 {
                return None;
            }
            Some(((lo.max(0.0) as usize).max(first), (hi as usize).min(nz - 1)))
        };
        // (which side of its tip a tool reaches to: in front of it, or behind it at the sub-spindle)
        let reaching = |z: f64, reach: f64| if behind { (z - reach, z - 1e-9) } else { (z, z + reach) };
        for s in 0..=steps {
            let t = s as f64 / steps as f64;
            let r = (from.0 + (to.0 - from.0) * t).abs();
            let z = from.1 + (to.1 - from.1) * t;
            match how {
                LatheCut::Outside { reach } => {
                    let (z_a, z_b) = reaching(z, reach);
                    if let Some((a, b)) = cells(z_a, z_b, self.nz, self.z0, self.cell) {
                        for i in a..=b {
                            if (r as f32) < self.outer[i] - 1e-6 {
                                // only counts if there was material there to take
                                hit |= self.outer[i] > self.inner[i];
                                self.outer[i] = r as f32;
                                self.by_outer[i] = self.paint;
                            }
                        }
                    }
                }
                LatheCut::Inside { reach } => {
                    let (z_a, z_b) = reaching(z, reach);
                    if let Some((a, b)) = cells(z_a, z_b, self.nz, self.z0, self.cell) {
                        for i in a..=b {
                            if (r as f32) > self.inner[i] + 1e-6 {
                                hit |= self.outer[i] > self.inner[i];
                                self.inner[i] = r as f32;
                                self.by_inner[i] = self.paint;
                            }
                        }
                    }
                }
                LatheCut::Hole { radius } => {
                    // off the centre line a drill is only being positioned
                    if r < radius * 0.5 {
                        // (from the face it went in at, as far as its point: the front face, or the back)
                        let (z_a, z_b) = if behind { (self.z0, z - 1e-9) } else { (z, self.z0 + self.nz as f64 * self.cell) };
                        if let Some((a, b)) = cells(z_a, z_b, self.nz, self.z0, self.cell) {
                            for i in a..=b {
                                if (radius as f32) > self.inner[i] + 1e-6 {
                                    hit |= self.outer[i] > self.inner[i];
                                    self.inner[i] = radius as f32;
                                    self.by_inner[i] = self.paint;
                                }
                            }
                        }
                    }
                }
            }
        }
        if hit && rapid {
            self.rapid_hits += 1;
        }
    }
}

/// Find lathe tools in a program's comments, e.g. `(T0101 CNMG ROUGH OD)`,
/// `(T0303 3MM GROOVE TOOL)`, `(T0505 12MM DRILL)`, `(T0606 16MM BORING BAR)`.
/// Tool words are T0101 style: tool 1, offset 1.
pub fn guess_lathe_tools(lines: &[Line], text: &str) -> HashMap<u32, ToolShape> {
    let unit = lines
        .iter()
        .find_map(|l| if l.has_code('G', 20.0) { Some(25.4) } else if l.has_code('G', 21.0) { Some(1.0) } else { None })
        .unwrap_or(1.0);
    let station = |t: u32| if t >= 100 { t / 100 } else { t };
    let mut out = HashMap::new();
    for (line, raw) in lines.iter().zip(text.split('\n')) {
        let t_word = line.get('T').map(|t| station(t.max(0.0) as u32));
        for tok in line.tokens.iter().filter(|t| t.kind == TokenKind::Comment) {
            let c = raw[tok.start..tok.end].to_ascii_uppercase();
            let nums = scan_numbers(&c);
            let named = tool_number(&c, &nums);
            let Some(t) = named.map(|n| station(n.0)).or(t_word) else { continue };
            let words: Vec<&str> = c.split(|ch: char| !ch.is_ascii_alphanumeric()).filter(|w| !w.is_empty()).collect();
            let has = |p: &str| words.iter().any(|w| w.starts_with(p));
            let kind = if has("DRILL") {
                ToolKind::Drill
            } else if has("REAM") {
                ToolKind::Reamer
            } else if words.iter().any(|w| w.starts_with("TAP") && !w.starts_with("TAPE")) {
                ToolKind::Tap
            } else if has("BORING") || has("BORE") || words.contains(&"ID") {
                ToolKind::BoringBar
            } else if has("GROOV") || has("PART") || has("CUTOFF") || words.windows(2).any(|p| p[0] == "CUT" && p[1] == "OFF") {
                ToolKind::Groove
            } else {
                ToolKind::Flat
            };
            // a size matters for drills (diameter) and groove blades (width)
            let size = shape_in(&c, &nums, unit, named.map(|n| n.1)).map(|s| s.diameter);
            let diameter = match kind {
                ToolKind::Drill | ToolKind::Reamer | ToolKind::Tap => size.unwrap_or(10.0),
                ToolKind::Groove => size.unwrap_or(3.0),
                // driven end mills have a diameter; fixed turning tools do not need one
                _ => size.unwrap_or(3.0),
            };
            out.entry(t).or_insert(ToolShape::new(diameter, kind));
        }
    }
    out
}

/// What the program calls each tool, for display: `1/2 FLAT ENDMILL`,
/// `flat end mill`, `CNMG ROUGH OD TURNING`. Taken from the first comment
/// that names the tool. `lathe` reads tool words as T0101 (tool 1).
pub fn tool_descriptions(lines: &[Line], text: &str, lathe: bool) -> HashMap<u32, String> {
    let station = |t: u32| if lathe && t >= 100 { t / 100 } else { t };
    let mut out: HashMap<u32, String> = HashMap::new();
    for (line, raw) in lines.iter().zip(text.split('\n')) {
        let t_word = line.get('T').filter(|_| !line.has('M') || line.has_code('M', 6.0)).map(|t| station(t.max(0.0) as u32));
        for tok in line.tokens.iter().filter(|t| t.kind == TokenKind::Comment) {
            let original = raw[tok.start..tok.end].trim_matches(|c| matches!(c, '(' | ')' | ';' | ' '));
            let upper = original.to_ascii_uppercase();
            let nums = scan_numbers(&upper);
            let named = tool_number(&upper, &nums);
            let Some(t) = named.map(|n| station(n.0)).or(t_word) else { continue };
            if out.contains_key(&t) {
                continue;
            }
            // the part of the comment that describes the tool, not its numbers
            let fields: Vec<&str> = original.split('|').map(str::trim).collect();
            let described = if fields.len() >= 2 {
                // Mastercam: T1 | 1/2 FLAT ENDMILL | H1 | ...
                fields[1].to_string()
            } else if upper.contains("D=") && original.contains(" - ") {
                // Fusion 360: T1 D=6. CR=0. - ZMIN=-5. - flat end mill
                original.rsplit(" - ").next().unwrap_or(original).trim().to_string()
            } else if let Some((_, k)) = named {
                // drop the leading "T0101" / "TOOL 3 :" and keep the rest
                original[nums[k].end.min(original.len())..].trim_start_matches(|c: char| matches!(c, ' ' | ':' | '-' | '=' | '.')).to_string()
            } else {
                original.to_string()
            };
            let described = described.trim();
            if described.chars().any(|c| c.is_ascii_alphabetic()) {
                out.insert(t, described.to_string());
            }
        }
    }
    out
}

/// The bar size, if a comment states it: `(50MM DIA BAR)`, `(STOCK 2" DIA)`,
/// `(BAR DIA. 40.)`. Returns the diameter in millimetres.
pub fn guess_bar_diameter(lines: &[Line], text: &str) -> Option<f64> {
    let unit = lines
        .iter()
        .find_map(|l| if l.has_code('G', 20.0) { Some(25.4) } else if l.has_code('G', 21.0) { Some(1.0) } else { None })
        .unwrap_or(1.0);
    for (line, raw) in lines.iter().zip(text.split('\n')) {
        for tok in line.tokens.iter().filter(|t| t.kind == TokenKind::Comment) {
            let c = raw[tok.start..tok.end].to_ascii_uppercase();
            let words: Vec<&str> = c.split(|ch: char| !ch.is_ascii_alphanumeric()).filter(|w| !w.is_empty()).collect();
            if !words.iter().any(|w| matches!(*w, "BAR" | "STOCK" | "BILLET" | "MATERIAL")) {
                continue;
            }
            // (a remark about the bar can give other figures than its size: "38 PCT OF THE BAR USED", the
            // volume cut away, a weight. Those are left out before a size is looked for, or a bar ten
            // millimetres thick is drawn thirty-eight)
            let c = without_other_measures(&c);
            let nums = scan_numbers(&c);
            // the figure that stands before the word that says it is a diameter ("BAR 10 DIA", "50MM DIA
            // BAR") is the one, whatever other figures the remark goes on to give ("1 ON THE FACE")
            let before_dia = c.match_indices("DIA").filter(|(p, _)| is_word_start(&c, *p)).find_map(|(p, _)| {
                let n = nums.iter().filter(|n| n.end <= p).max_by_key(|n| n.end)?;
                let scale = match c[n.end..p].trim() {
                    "" => unit,
                    "MM" => 1.0,
                    "\"" | "IN" | "INCH" => 25.4,
                    _ => return None,
                };
                Some(n.value * scale).filter(|d| *d > 0.0 && *d < 2000.0)
            });
            if let Some(d) = before_dia {
                return Some(d);
            }
            if let Some(shape) = shape_in(&c, &nums, unit, None) {
                return Some(shape.diameter);
            }
        }
    }
    None
}

/// A remark with the figures taken out that are measures of something other than a length: a percentage, a
/// volume, a weight ("38 PCT", "38%", "2.43 CM3", "11 G").
fn without_other_measures(remark: &str) -> String {
    let other = |unit: &str| matches!(unit.trim_matches(|c: char| !c.is_ascii_alphanumeric() && c != '%'), "PCT" | "PERCENT" | "%" | "CM3" | "MM3" | "IN3" | "CC" | "G" | "KG" | "LB" | "LBS");
    let number = |w: &str| !w.is_empty() && w.chars().all(|c| c.is_ascii_digit() || matches!(c, '.' | ',')) && w.chars().any(|c| c.is_ascii_digit());
    let words: Vec<&str> = remark.split_whitespace().collect();
    let mut out: Vec<&str> = Vec::new();
    let mut i = 0;
    while i < words.len() {
        let w = words[i];
        // (the word without the bracket or comma it may stand against)
        let core = w.trim_start_matches(['(', '[', ':', '|']).trim_end_matches([',', ';', ')', ']']);
        // the figure and its unit apart ("38 PCT"), or written as one ("38%", "2.43CM3")
        let digits = core.trim_start_matches(|c: char| c.is_ascii_digit() || matches!(c, '.' | ','));
        if number(core) && words.get(i + 1).is_some_and(|u| other(u)) {
            i += 2;
        } else if digits.len() < core.len() && !digits.is_empty() && other(digits) {
            i += 1;
        } else {
            out.push(w);
            i += 1;
        }
    }
    out.join(" ")
}

/// Find tool sizes in a program's comments.
///
/// CAM systems list their tools in comments, each in its own style:
///
/// - Mastercam: `(T1 | 1/2 FLAT ENDMILL | H1 | D1 | TOOL DIA. - .5)` and the
///   older `(TOOL - 1 DIA. OFF. - 1 LEN. - 1 DIA. - .5)`
/// - Fusion 360 / HSMWorks: `(T1 D=6. CR=0. - ZMIN=-5. - flat end mill)`
/// - Vectric, GibbsCAM, BobCAD and hand-written code:
///   `(T1 : 6.0 mm End Mill)`, `(TOOL 1: .5 2 FLUTE FEM)`, `T1 M6 (6MM END MILL)`
///
/// Sizes with no unit are in the program's units (G20 / G21).
pub fn guess_tools(lines: &[Line], text: &str) -> HashMap<u32, ToolShape> {
    // the first units code decides; CAM headers come before it
    let unit = lines
        .iter()
        .find_map(|l| {
            if l.has_code('G', 20.0) {
                Some(25.4)
            } else if l.has_code('G', 21.0) {
                Some(1.0)
            } else {
                None
            }
        })
        .unwrap_or(1.0);

    let mut out: HashMap<u32, ToolShape> = HashMap::new();
    // a description on its own line, waiting for the tool change that follows it
    let mut pending: Option<(ToolShape, usize)> = None;
    for (idx, (line, raw)) in lines.iter().zip(text.split('\n')).enumerate() {
        let t_word = line.get('T').filter(|_| !line.has('M') || line.has_code('M', 6.0)).map(|t| t.max(0.0) as u32);
        for tok in line.tokens.iter().filter(|t| t.kind == TokenKind::Comment) {
            let c = raw[tok.start..tok.end].to_ascii_uppercase();
            let nums = scan_numbers(&c);
            let named = tool_number(&c, &nums);
            let Some(shape) = shape_in(&c, &nums, unit, named.map(|n| n.1)) else { continue };
            match named.map(|n| n.0).or(t_word) {
                // the first mention wins: the header is the most complete
                Some(t) => {
                    out.entry(t).or_insert(shape);
                }
                None if line.words.is_empty() => pending = Some((shape, idx)),
                None => {}
            }
        }
        if let (Some(t), Some((shape, at))) = (t_word, pending) {
            if idx > at && idx - at <= 2 {
                out.entry(t).or_insert(shape);
            }
            pending = None;
        }
    }
    out
}

struct Num {
    start: usize,
    end: usize,
    value: f64,
    has_point: bool,
}

/// Numbers in a comment: `6`, `6.35`, `.5`, `10.`, `1/4`, `1-1/2`.
fn scan_numbers(c: &str) -> Vec<Num> {
    let b = c.as_bytes();
    let mut out: Vec<Num> = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let lead_dot = b[i] == b'.' && i + 1 < b.len() && b[i + 1].is_ascii_digit();
        if !(b[i].is_ascii_digit() || lead_dot) {
            i += 1;
            continue;
        }
        let start = i;
        let mut has_point = false;
        while i < b.len() && (b[i].is_ascii_digit() || (b[i] == b'.' && !has_point)) {
            has_point |= b[i] == b'.';
            i += 1;
        }
        let Ok(mut value) = c[start..i].parse::<f64>() else { continue };
        let mut fraction = false;
        if !has_point && i + 1 < b.len() && b[i] == b'/' && b[i + 1].is_ascii_digit() {
            let mut k = i + 1;
            while k < b.len() && b[k].is_ascii_digit() {
                k += 1;
            }
            if let Ok(den) = c[i + 1..k].parse::<f64>() {
                if den > 0.0 {
                    value /= den;
                    fraction = true;
                    i = k;
                }
            }
        }
        // 1-1/2 is one and a half
        if fraction {
            if let Some(prev) = out.last_mut() {
                if !prev.has_point && prev.end + 1 == start && b[prev.end] == b'-' && prev.value.fract() == 0.0 {
                    prev.value += value;
                    prev.end = i;
                    prev.has_point = true;
                    continue;
                }
            }
        }
        out.push(Num { start, end: i, value, has_point: has_point || fraction });
    }
    out
}

fn is_word_start(c: &str, at: usize) -> bool {
    at == 0 || !c.as_bytes()[at - 1].is_ascii_alphanumeric()
}

/// The tool a comment is about, and which number in it said so:
/// `T12`, `TOOL 3`, `TOOL - 3`, `TOOL #3`, `TOOL NO. 3`.
fn tool_number(c: &str, nums: &[Num]) -> Option<(u32, usize)> {
    let int_at = |pos: usize| -> Option<(u32, usize)> {
        let k = nums.iter().position(|n| n.start == pos)?;
        let n = &nums[k];
        (!n.has_point && n.value < 100_000.0).then_some((n.value as u32, k))
    };
    let mut from = 0;
    while let Some(off) = c[from..].find("TOOL") {
        let at = from + off;
        from = at + 4;
        if !is_word_start(c, at) {
            continue;
        }
        let mut rest = from;
        let skip = |rest: &mut usize| {
            while *rest < c.len() && matches!(c.as_bytes()[*rest], b' ' | b'-' | b'#' | b':' | b'=' | b'.') {
                *rest += 1;
            }
        };
        skip(&mut rest);
        for word in ["NUMBER", "NUM", "NO"] {
            if c[rest..].starts_with(word) {
                rest += word.len();
                skip(&mut rest);
                break;
            }
        }
        if let Some(found) = int_at(rest) {
            return Some(found);
        }
    }
    let b = c.as_bytes();
    for i in 0..b.len() {
        if b[i] == b'T' && is_word_start(c, i) {
            if let Some((t, k)) = int_at(i + 1) {
                // T1 yes, T1A no
                let end = nums[k].end;
                if end >= b.len() || !b[end].is_ascii_alphabetic() {
                    return Some((t, k));
                }
            }
        }
    }
    None
}

/// Words that say a number in front of them is a cutter size.
const TOOL_WORDS: &[&str] = &[
    "END", "ENDMILL", "MILL", "EM", "FEM", "BEM", "FLAT", "BALL", "BULL", "DRILL", "SPOT", "CENTER", "CENTRE",
    "REAMER", "TAP", "CHAMFER", "FACE", "FACEMILL", "CUTTER", "SLOT", "FLUTE", "ROUGHER", "FINISHER", "BORE",
    "BORING", "BAR", "CARBIDE", "HSS", "ENGRAVER", "ENGRAVING", "ROUTER", "BIT", "DIAMETER", "THREAD", "THREADMILL",
    "TAPRH", "TAPLH", "COUNTERSINK", "CSINK", "SPOTDRILL", "CENTERDRILL", "REAM", "CHAMF", "CHAMFERMILL", "SHELL", "FLY",
    "FLYCUTTER", "TSLOT", "T", "DOVETAIL", "KEYSEAT", "WOODRUFF", "SAW", "SLITTING", "LOLLIPOP",
];
/// Words that say the number after them is something else.
const NOT_A_SIZE: &[&str] = &["OP", "OPERATION", "SETUP", "STEP", "PASS", "PROGRAM", "REV", "VERSION", "PART", "N", "NO"];

/// What sort of tool a description is talking about.
fn kind_in(c: &str) -> ToolKind {
    let words: Vec<&str> = c.split(|ch: char| !ch.is_ascii_alphanumeric()).filter(|w| !w.is_empty()).collect();
    let has = |w: &str| words.contains(&w);
    let pair = |a: &str, b: &str| words.windows(2).any(|p| p[0] == a && p[1] == b);
    // Mastercam writes TAPRH / TAPLH; TAPER and TAPERED are something else
    let tap = words.iter().any(|w| w.starts_with("TAP") && !w.starts_with("TAPE"));
    if has("TSLOT") || pair("T", "SLOT") {
        // the cutters that work under an overhang, named for what they are
        ToolKind::TSlot
    } else if has("DOVETAIL") {
        ToolKind::Dovetail
    } else if has("KEYSEAT") || has("WOODRUFF") {
        ToolKind::Keyseat
    } else if has("SAW") {
        ToolKind::Saw
    } else if has("LOLLIPOP") {
        ToolKind::Lollipop
    } else if has("THREADMILL") || pair("THREAD", "MILL") || pair("THD", "MILL") || pair("THRD", "MILL") {
        ToolKind::ThreadMill
    } else if words.iter().any(|w| w.contains("DRILL") || *w == "DRL") || has("COUNTERSINK") || has("CSINK") {
        // a "tap drill" is a drill
        ToolKind::Drill
    } else if words.iter().any(|w| w.starts_with("CHAMF") || *w == "CHMFR") {
        ToolKind::ChamferMill
    } else if tap {
        ToolKind::Tap
    } else if words.iter().any(|w| w.starts_with("REAM")) {
        ToolKind::Reamer
    } else if has("BORING") || pair("BORE", "BAR") || pair("BOR", "BAR") || has("BORINGBAR") {
        ToolKind::BoringBar
    } else if has("FACEMILL") || has("FLYCUTTER") || pair("FACE", "MILL") || pair("SHELL", "MILL") || pair("FLY", "CUTTER") {
        ToolKind::FaceMill
    } else if has("BALL") || has("BEM") || c.contains("SPHER") {
        ToolKind::Ball
    } else {
        ToolKind::Flat
    }
}

fn shape_in(c: &str, nums: &[Num], unit: f64, tool_num: Option<usize>) -> Option<ToolShape> {
    let b = c.as_bytes();
    // value in mm, honouring a unit written after the number
    let to_mm = |n: &Num| -> f64 {
        let rest = c[n.end..].trim_start();
        if rest.starts_with("MM") {
            n.value
        } else if rest.starts_with('"') || rest.starts_with("IN") {
            n.value * 25.4
        } else {
            n.value * unit
        }
    };
    let explicit = |n: &Num| {
        let rest = c[n.end..].trim_start();
        rest.starts_with("MM") || rest.starts_with('"') || rest.starts_with("INCH") || rest.starts_with("IN ") || rest == "IN" || rest.starts_with("IN)")
    };
    // the number that follows `pos`, with only punctuation in between
    let after = |pos: usize| -> Option<&Num> {
        let n = nums.iter().find(|n| n.start >= pos)?;
        c[pos..n.start].bytes().all(|ch| matches!(ch, b' ' | b'-' | b'=' | b':' | b'.')).then_some(n)
    };
    let sane = |d: f64| (d > 0.0 && d < 400.0).then_some(d);
    let kind = kind_in(c);

    let mut dia: Option<f64> = None;
    // 1. D=6.35 (Fusion 360, HSMWorks)
    if let Some(p) = c.match_indices("D=").find(|(p, _)| is_word_start(c, *p)).map(|(p, _)| p) {
        dia = after(p + 2).and_then(|n| sane(to_mm(n)));
    }
    // 2. DIA 6 / DIA. - .5 / DIAMETER: 6 (Mastercam and most others); DIA. OFF. is an offset register
    if dia.is_none() {
        for (p, _) in c.match_indices("DIA") {
            if !is_word_start(c, p) {
                continue;
            }
            let mut j = p + 3;
            if c[j..].starts_with("METER") {
                j += 5;
            }
            let rest = c[j..].trim_start_matches(['.', ' ']);
            if rest.starts_with("OFF") {
                continue;
            }
            if let Some(d) = after(j).and_then(|n| sane(to_mm(n))) {
                dia = Some(d);
                break;
            }
        }
    }
    // 3. a number with its unit: 6MM, 0.25 INCH, 1/4"
    if dia.is_none() {
        dia = nums.iter().enumerate().filter(|(k, _)| Some(*k) != tool_num).find(|(_, n)| explicit(n)).and_then(|(_, n)| sane(to_mm(n)));
    }
    // 3b. a tap is named by its thread: M6X1.0, 1/4-20, #10-32, 1-8
    if dia.is_none() && kind == ToolKind::Tap {
        for (k, n) in nums.iter().enumerate() {
            if Some(k) == tool_num {
                continue;
            }
            let prev = if n.start > 0 { b[n.start - 1] } else { b' ' };
            let dash_tpi = n.end < b.len() && b[n.end] == b'-' && nums.get(k + 1).map_or(false, |m| m.start == n.end + 1);
            let size = if prev == b'M' && is_word_start(c, n.start - 1) {
                Some(n.value) // metric thread: always millimetres
            } else if prev == b'#' && !n.has_point {
                Some((0.060 + 0.013 * n.value) * 25.4) // numbered screw size
            } else if dash_tpi && !prev.is_ascii_alphabetic() {
                Some(n.value * 25.4) // inch size and threads per inch
            } else {
                None
            };
            if let Some(d) = size.and_then(sane) {
                dia = Some(d);
                break;
            }
        }
    }
    // 4. a number in front of a tool description: 1/2 FLAT ENDMILL, 10. DRILL
    if dia.is_none() {
        for (k, n) in nums.iter().enumerate() {
            if Some(k) == tool_num || (n.start > 0 && (b[n.start - 1].is_ascii_alphabetic() || matches!(b[n.start - 1], b'=' | b'#'))) {
                continue;
            }
            let before = c[..n.start].trim_end().rsplit(|ch: char| !ch.is_ascii_alphanumeric()).next().unwrap_or("");
            if NOT_A_SIZE.contains(&before) {
                continue;
            }
            let field = c[n.end..].split(['|', ')', ';']).next().unwrap_or("");
            let describes = field
                .split(|ch: char| !ch.is_ascii_alphanumeric())
                .filter(|w| !w.is_empty())
                .take(4)
                .any(|w| TOOL_WORDS.contains(&w));
            if describes {
                if let Some(d) = sane(to_mm(n)) {
                    dia = Some(d);
                    break;
                }
            }
        }
    }
    // 5. D8.5 (a bare D1 is an offset register, so a decimal point is required)
    if dia.is_none() {
        for (k, n) in nums.iter().enumerate() {
            if Some(k) != tool_num && n.has_point && n.start > 0 && b[n.start - 1] == b'D' && is_word_start(c, n.start - 1) {
                dia = sane(to_mm(n));
                break;
            }
        }
    }
    let diameter = dia?;

    let mut shape = ToolShape::new(diameter, kind);
    if kind == ToolKind::Flat {
        // a corner radius of half the diameter is a ball
        let corner = c.match_indices("CR=").find(|(p, _)| is_word_start(c, *p)).and_then(|(p, _)| after(p + 3)).map(to_mm);
        if matches!(corner, Some(r) if r > 0.0 && (r * 2.0 - diameter).abs() < diameter * 0.02) {
            shape.kind = ToolKind::Ball;
        }
    }
    if kind == ToolKind::Drill {
        // 118 DEG, TAPER=118deg, 90 DEGREE; spot drills and countersinks are 90 unless told otherwise
        let stated = nums.iter().find(|n| c[n.end..].trim_start().starts_with("DEG") && (40.0..=180.0).contains(&n.value));
        shape.point_angle = match stated {
            Some(n) => n.value,
            None if c.contains("SPOT") || c.contains("CENTER") || c.contains("CENTRE") || c.contains("SINK") || c.contains("CHAMFER") => 90.0,
            None => 118.0,
        };
    }
    if kind == ToolKind::ChamferMill {
        // chamfer mills are quoted by the angle of the chamfer they cut (45 DEG,
        // TAPER=45deg), which is half the angle across the tip
        let stated = nums.iter().find(|n| c[n.end..].trim_start().starts_with("DEG") && (10.0..=180.0).contains(&n.value));
        shape.point_angle = match stated {
            Some(n) if n.value < 90.0 => n.value * 2.0,
            Some(n) => n.value,
            None => 90.0,
        };
    }
    Some(shape)
}

/// A tool's name after its diameter has been changed from `old` to `new`, mm: "5 mm drill" made 6 mm is a
/// "6 mm drill". The name is what the program's tool list tells whoever loads the tool, so it must not go on
/// giving the old size. Only a size that was the tool's diameter is changed: one written with its unit (5 mm,
/// 5.0MM, 1/4", 0.25 in) or as D5 or Ø5. A name with no such size in it is left as it is.
pub fn resized_name(name: &str, old: f64, new: f64) -> String {
    let same = |v: f64| (v - old).abs() < 0.006;
    if !(new > 0.0) || (new - old).abs() < 5e-4 {
        return name.to_string();
    }
    let c: Vec<char> = name.chars().collect();
    let digit = |i: usize| c.get(i).is_some_and(|c| c.is_ascii_digit());
    let number = |mut i: usize| -> Option<(f64, usize)> {
        let from = i;
        while digit(i) || (c.get(i) == Some(&'.') && (digit(i + 1) || i > from)) {
            i += 1;
        }
        c[from..i].iter().collect::<String>().parse().ok().map(|v| (v, i))
    };
    let word = |i: usize, w: &str| {
        let n = w.chars().count();
        i + n <= c.len() && c[i..i + n].iter().zip(w.chars()).all(|(a, b)| a.eq_ignore_ascii_case(&b)) && !(w.ends_with(|x: char| x.is_alphabetic()) && c.get(i + n).is_some_and(|x| x.is_alphabetic()))
    };
    let mut i = 0;
    while i < c.len() {
        // (the start of a number, not the middle of one or of a word: the 6 of M6 is a thread, not a diameter)
        let before = if i == 0 { None } else { Some(c[i - 1]) };
        let marked = before.is_some_and(|b| matches!(b, 'Ø' | 'ø')) || (before.is_some_and(|b| matches!(b, 'D' | 'd')) && (i < 2 || !c[i - 2].is_alphanumeric()));
        let starts = (digit(i) || (c[i] == '.' && digit(i + 1))) && (marked || !before.is_some_and(|b| b.is_alphanumeric() || matches!(b, '.' | '/' | '-')));
        if !starts {
            i += 1;
            continue;
        }
        let Some((mut v, mut end)) = number(i) else { i += 1; continue };
        // 1/4 and 1-1/4
        let fraction = |from: usize| {
            let (a, e) = number(from)?;
            let (b, e) = number(e + 1).filter(|_| c.get(e) == Some(&'/'))?;
            (b > 0.0).then_some((a / b, e))
        };
        if let Some((part, e)) = fraction(i) {
            (v, end) = (part, e);
        } else if let Some((part, e)) = matches!(c.get(end), Some('-' | ' ')).then(|| fraction(end + 1)).flatten() {
            (v, end) = (v + part, e);
        }
        let unit = if c.get(end) == Some(&' ') { end + 1 } else { end };
        let size = crate::cam::num(new);
        let size = size.trim_end_matches('.');
        let (hit, to, put) = if word(unit, "mm") {
            (same(v), end, size.to_string())
        } else if let Some(w) = ["\"", "”", "inch", "in"].iter().find(|w| word(unit, w)) {
            // (a size in inches is given in millimetres once it is changed: what it was typed in)
            (same(v * 25.4), unit + w.chars().count(), format!("{size} mm"))
        } else {
            (marked && same(v), end, size.to_string())
        };
        if hit {
            return c[..i].iter().copied().chain(put.chars()).chain(c[to..].iter().copied()).collect();
        }
        i = end.max(i + 1);
    }
    name.to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The tool library's table shows the tools its filter lets through, in the order asked for, and leaves the
    /// library as it is.
    #[test]
    fn the_library_s_table_is_filtered_and_put_in_order() {
        let mut bull = LibraryTool::new("8 mm bull nose", 8.0, ToolKind::BullNose);
        bull.shape.corner = 1.0;
        let library = vec![
            LibraryTool::new("10 mm end mill", 10.0, ToolKind::Flat),
            LibraryTool::new("6 mm ball mill", 6.0, ToolKind::Ball),
            LibraryTool::new("5 mm drill", 5.0, ToolKind::Drill),
            bull,
            LibraryTool::new("CNMG rougher", 12.0, ToolKind::TurnTool),
            LibraryTool::new("3 mm end mill", 3.0, ToolKind::Flat),
        ];
        let before = library.clone();
        let names = |f: &ToolFilter, search: &str| f.view(&library, search).into_iter().map(|i| library[i].name.as_str()).collect::<Vec<_>>();
        let mut f = ToolFilter::default();
        // ---- nothing held back: the library's own order ----
        assert!(f.shows_all());
        assert_eq!(f.view(&library, ""), vec![0, 1, 2, 3, 4, 5]);
        // ---- in order by a column, up and down ----
        f.sort = Some((ToolColumn::Diameter, true));
        assert_eq!(names(&f, ""), ["3 mm end mill", "5 mm drill", "6 mm ball mill", "8 mm bull nose", "10 mm end mill", "CNMG rougher"]);
        f.sort = Some((ToolColumn::Diameter, false));
        assert_eq!(names(&f, "")[0], "CNMG rougher");
        f.sort = Some((ToolColumn::Name, true));
        assert_eq!(names(&f, ""), ["10 mm end mill", "3 mm end mill", "5 mm drill", "6 mm ball mill", "8 mm bull nose", "CNMG rougher"]);
        // (the radius of the end: none first, then the bull nose's 1, then the ball's 3)
        f.sort = Some((ToolColumn::Corner, true));
        assert_eq!(names(&f, "")[4..], ["8 mm bull nose", "6 mm ball mill"]);
        f.sort = None;
        // ---- a type switched off ----
        f.off = vec![ToolKind::Flat];
        assert!(!f.shows_all());
        assert_eq!(names(&f, ""), ["6 mm ball mill", "5 mm drill", "8 mm bull nose", "CNMG rougher"]);
        f.reset();
        // ---- by diameter ----
        (f.dia_how, f.dia) = (1, 6.0);
        assert_eq!(names(&f, ""), ["6 mm ball mill"]);
        f.dia_how = 2;
        assert_eq!(names(&f, ""), ["5 mm drill", "3 mm end mill"]);
        f.dia_how = 3;
        assert_eq!(names(&f, ""), ["10 mm end mill", "8 mm bull nose", "CNMG rougher"]);
        f.reset();
        assert!(f.shows_all() && f.dia == 6.0);
        // ---- by the radius of the end ----
        f.radius = [false, true, false];
        assert_eq!(names(&f, ""), ["8 mm bull nose"]);
        f.radius = [false, false, true];
        assert_eq!(names(&f, ""), ["6 mm ball mill"]);
        f.reset();
        // ---- a mill's tools, or a lathe's ----
        f.machine = 2;
        assert_eq!(names(&f, ""), ["CNMG rougher"]);
        f.machine = 1;
        assert_eq!(names(&f, "").len(), 5);
        // ---- and what is typed to find one by narrows it further ----
        assert_eq!(names(&f, "End Mill"), ["10 mm end mill", "3 mm end mill"]);
        assert_eq!(names(&f, "5 mm"), ["5 mm drill"]);
        // (keeping the order asked for through a reset)
        f.sort = Some((ToolColumn::Flute, false));
        f.reset();
        assert_eq!(f.sort, Some((ToolColumn::Flute, false)));
        assert_eq!(library, before);
    }

    /// A part at the sub-spindle is cut from behind: a drill opens its hole from the back face, the bar the part
    /// was cut from is no longer there to run into, and a rapid move into the part itself is still a crash.
    #[test]
    fn a_part_at_the_sub_spindle_is_cut_from_behind() {
        let near = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).abs() < 1e-4 && (a.1 - b.1).abs() < 1e-4;
        let mut s = LatheStock::new(-100.0, 0.0, 10.0, 1000);
        // (cut off 60 along with a blade 3 wide, which leaves the back face at -60.05)
        s.cut((12.0, -63.05), (0.0, -63.05), LatheCut::Outside { reach: 3.0 }, false);
        let before = s.removed_volume();
        let back = Some(-60.05);
        // ---- a 4 mm drill 6 deep in the back ----
        s.cut_at((0.0, -62.0), (0.0, -54.05), LatheCut::Hole { radius: 2.0 }, false, back);
        assert!(s.handed && s.rapid_hits == 0);
        assert!(near(s.at(-57.0), (10.0, 2.0)) && near(s.at(-53.0), (10.0, 0.0)) && near(s.at(-10.0), (10.0, 0.0)), "{:?} {:?} {:?}", s.at(-57.0), s.at(-53.0), s.at(-10.0));
        // (the bar behind the part is gone, and is not counted as cut away: only the hole is new)
        assert!(near(s.at(-70.0), (0.0, 0.0)) && near(s.at(-95.0), (0.0, 0.0)));
        let hole = std::f64::consts::PI * 4.0 * 6.0;
        let slot = std::f64::consts::PI * 100.0 * 3.0;
        assert!((before - slot).abs() < 40.0 && (s.removed_volume() - hole).abs() < 3.0, "{before} {}", s.removed_volume());
        // ---- a tool drawn back behind the part runs into nothing; one sent into the part does ----
        s.cut_at((3.0, -60.5), (3.0, -75.0), LatheCut::Outside { reach: 3.0 }, true, back);
        assert_eq!(s.rapid_hits, 0);
        s.cut_at((3.0, -61.0), (3.0, -58.0), LatheCut::Outside { reach: 3.0 }, true, back);
        assert_eq!(s.rapid_hits, 1);
        // (and it cut what is behind its tip, not what is in front of it)
        assert!(near(s.at(-59.0), (3.0, 2.0)) && near(s.at(-57.5), (10.0, 2.0)), "{:?} {:?}", s.at(-59.0), s.at(-57.5));
        // ---- at the main spindle the same drill goes in from the front face, as it always did ----
        let mut f = LatheStock::new(-100.0, 0.0, 10.0, 1000);
        f.cut((0.0, 1.0), (0.0, -6.05), LatheCut::Hole { radius: 2.0 }, false);
        assert!(!f.handed && near(f.at(-3.0), (10.0, 2.0)) && near(f.at(-50.0), (10.0, 0.0)) && near(f.at(-99.0), (10.0, 0.0)));
    }

    #[test]
    fn a_tools_name_follows_its_size() {
        for (name, old, new, after) in [
            ("5 mm drill", 5.0, 6.0, "6 mm drill"),
            ("5 mm drill", 5.0, 6.35, "6.35 mm drill"),
            ("8.5 mm drill", 8.5, 10.0, "10 mm drill"),
            ("5.0MM DRILL", 5.0, 5.5, "5.5MM DRILL"),
            ("DRILL 5 MM", 5.0, 6.0, "DRILL 6 MM"),
            ("10 mm bull nose R1", 10.0, 12.0, "12 mm bull nose R1"),
            ("D6 END MILL", 6.0, 8.0, "D8 END MILL"),
            ("Ø6 end mill", 6.0, 8.0, "Ø8 end mill"),
            ("1/4\" end mill", 6.35, 8.0, "8 mm end mill"),
            ("1-1/4 in face mill", 31.75, 40.0, "40 mm face mill"),
            (".25 inch drill", 6.35, 6.0, "6 mm drill"),
            // no size in it, another size, or a size that is not the diameter: left as it is
            ("My good drill", 5.0, 6.0, "My good drill"),
            ("5 mm drill", 6.0, 7.0, "5 mm drill"),
            ("M6 tap", 6.0, 8.0, "M6 tap"),
            ("15 mm drill", 5.0, 6.0, "15 mm drill"),
            ("5 flute mill", 5.0, 6.0, "5 flute mill"),
            ("Corner R5", 5.0, 6.0, "Corner R5"),
            ("", 5.0, 6.0, ""),
            ("5 mm drill", 5.0, 5.0, "5 mm drill"),
        ] {
            assert_eq!(resized_name(name, old, new), after, "{name}: {old} to {new}");
        }
        // dragged there a little at a time, as the number in the window is
        let (mut name, mut d) = ("5 mm drill".to_string(), 5.0);
        for k in 1..=100 {
            let to = ((5.0 + k as f64 * 0.01) * 1000.0_f64).round() / 1000.0;
            name = resized_name(&name, d, to);
            d = to;
        }
        assert_eq!(name, "6 mm drill");
    }
    use crate::gcode::parse::parse_program;

    fn block() -> Stock {
        Stock::new([0.0, 0.0], [100.0, 50.0], 0.0, -10.0, 200)
    }

    fn at(s: &Stock, x: f64, y: f64) -> f64 {
        let i = ((x - s.origin[0]) / s.cell) as usize;
        let j = ((y - s.origin[1]) / s.cell) as usize;
        s.height(i, j) as f64
    }

    #[test]
    fn flat_slot_has_tool_width_and_depth() {
        let mut s = block();
        let tool = ToolShape::flat(10.0);
        s.cut([20.0, 25.0, -3.0], [80.0, 25.0, -3.0], tool, false);
        assert!((at(&s, 50.0, 25.0) + 3.0).abs() < 1e-6);
        assert!((at(&s, 50.0, 29.0) + 3.0).abs() < 1e-6);
        assert_eq!(at(&s, 50.0, 31.0), 0.0);
        // rounded ends
        assert!((at(&s, 16.0, 25.0) + 3.0).abs() < 1e-6);
        assert_eq!(at(&s, 14.0, 25.0), 0.0);
        // slot volume: (60 x 10 + pi * 25) * 3
        let want = (600.0 + std::f64::consts::PI * 25.0) * 3.0;
        assert!((s.removed_volume() - want).abs() / want < 0.03, "{}", s.removed_volume());
        assert_eq!(s.rapid_hits, 0);
    }

    #[test]
    fn moves_above_the_stock_cut_nothing() {
        let mut s = block();
        s.cut([0.0, 0.0, 5.0], [100.0, 50.0, 0.0], ToolShape::default(), true);
        assert_eq!(s.removed_volume(), 0.0);
        assert_eq!(s.rapid_hits, 0);
    }

    #[test]
    fn ramp_leaves_a_sloped_floor() {
        let mut s = block();
        s.cut([20.0, 25.0, 0.0], [80.0, 25.0, -6.0], ToolShape::flat(6.0), false);
        let (a, b, c) = (at(&s, 30.0, 25.0), at(&s, 50.0, 25.0), at(&s, 70.0, 25.0));
        assert!(a > b && b > c, "{a} {b} {c}");
        // a flat tool's trailing edge is lower than its centre on a downward ramp
        assert!(b < -3.0 && b > -3.4, "{b}");
    }

    #[test]
    fn ball_nose_leaves_a_round_groove() {
        let mut s = block();
        s.cut([20.0, 25.0, -5.0], [80.0, 25.0, -5.0], ToolShape::new(10.0, ToolKind::Ball), false);
        let centre = at(&s, 50.0, 25.1);
        let side = at(&s, 50.0, 28.1);
        assert!((centre + 5.0).abs() < 0.01, "{centre}");
        // 3 mm off centre on a 5 mm radius: 5 - sqrt(25 - 9) = 1 mm higher
        // (sampled at the cell centre, which sits a little further out)
        assert!((side + 4.0).abs() < 0.25, "{side}");
    }

    #[test]
    fn rapid_through_material_is_flagged() {
        let mut s = block();
        s.cut([10.0, 10.0, -2.0], [90.0, 40.0, -2.0], ToolShape::default(), true);
        assert_eq!(s.rapid_hits, 1);
        assert!(s.gouged.iter().any(|g| *g));
    }

    #[test]
    fn cutting_is_idempotent_and_clamped_to_the_bottom() {
        let mut s = block();
        let tool = ToolShape::default();
        s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -50.0], tool, false);
        let v = s.removed_volume();
        s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -50.0], tool, false);
        assert_eq!(v, s.removed_volume());
        assert_eq!(at(&s, 50.0, 25.0), -10.0);
    }

    fn tools(src: &str) -> HashMap<u32, ToolShape> {
        guess_tools(&parse_program(src), src)
    }

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-6
    }

    #[test]
    fn mastercam_headers() {
        // current style, inch program: sizes are in inches
        let g = tools(
            "%\nO0001 (BRACKET)\n(DATE=DD-MM-YY - 12-03-24 TIME=HH:MM - 09:15)\n(MCX FILE - C:\\PARTS\\BRACKET.MCAM)\n\
             (T1 | 1/2 FLAT ENDMILL | H1 | D1 | TOOL DIA. - .5)\n(T2 | 1/4 BALL ENDMILL | H2 | D2 | TOOL DIA. - .25)\n\
             (T12 | NO. 7 DRILL | H12 | TOOL DIA. - .201)\nN100 G20\nN110 T1 M6\n",
        );
        assert!(close(g[&1].diameter, 12.7) && !g[&1].is_ball());
        assert!(close(g[&2].diameter, 6.35) && g[&2].is_ball());
        assert!(close(g[&12].diameter, 0.201 * 25.4));
        assert_eq!(g.len(), 3);

        // older style: DIA. OFF. is an offset number, DIA. is the size
        let g = tools("(TOOL - 3 DIA. OFF. - 3 LEN. - 3 DIA. - 10.)\n( 1/2 FLAT ENDMILL  TOOL - 4  DIA. OFF. - 4  LEN. - 4  DIA. - 12.7 )\nG21\n");
        assert!(close(g[&3].diameter, 10.0));
        assert!(close(g[&4].diameter, 12.7));

        // no explicit diameter field: the description carries it, D1 is not a size
        let g = tools("G20\n(T5 | 3/8 BULL ENDMILL 0.03 RAD | H5 | D5)\n(T6 | 1-1/2 FACE MILL | H6)\n");
        assert!(close(g[&5].diameter, 9.525) && !g[&5].is_ball());
        assert!(close(g[&6].diameter, 38.1));
    }

    #[test]
    fn fusion_and_other_cam_headers() {
        let g = tools("(T1 D=6. CR=0. - ZMIN=-5. - flat end mill)\n(T3  D=6.35 CR=3.175 - ZMIN=-2.5 - ball end mill)\n(T7 D=10. CR=5. TAPER=118deg - ZMIN=-12. - drill)\nG21\n");
        assert_eq!(g[&1], ToolShape::flat(6.0));
        assert!(close(g[&3].diameter, 6.35) && g[&3].is_ball());
        assert!(close(g[&7].diameter, 10.0));

        // Vectric, GibbsCAM, BobCAD
        let g = tools("G20\n( T1 : 6.0 mm End Mill )\n(TOOL 2: .5 2 FLUTE HSS FEM)\n(TOOL #3 0.125 BALL ENDMILL)\n(Tool 4 = End Mill {0.25 inch})\n");
        assert!(close(g[&1].diameter, 6.0));
        assert!(close(g[&2].diameter, 12.7));
        assert!(close(g[&3].diameter, 3.175) && g[&3].is_ball());
        assert!(close(g[&4].diameter, 6.35));
    }

    #[test]
    fn drills_taps_thread_mills_and_boring_bars() {
        // Mastercam, inch
        let g = tools(
            "G20\n(T1 | 1/4 SPOT DRILL | H1 | TOOL DIA. - .25)\n(T2 | NO. 7 DRILL | H2 | TOOL DIA. - .201)\n\
             (T3 | 1/4-20 TAPRH | H3 | TOOL DIA. - .25)\n(T4 | 3/8 THREAD MILL | H4 | D4 | TOOL DIA. - .375)\n\
             (T5 | 1 BORING BAR | H5 | TOOL DIA. - 1.)\n(T6 | 1/2 TAPERED ENDMILL | H6 | TOOL DIA. - .5)\n",
        );
        assert_eq!((g[&1].kind, g[&1].point_angle), (ToolKind::Drill, 90.0));
        assert_eq!((g[&2].kind, g[&2].point_angle), (ToolKind::Drill, 118.0));
        assert!(close(g[&2].diameter, 0.201 * 25.4));
        assert_eq!(g[&3].kind, ToolKind::Tap);
        assert!(close(g[&3].diameter, 6.35));
        assert_eq!(g[&4].kind, ToolKind::ThreadMill);
        assert!(close(g[&4].diameter, 9.525));
        assert_eq!(g[&5].kind, ToolKind::BoringBar);
        assert!(close(g[&5].diameter, 25.4));
        // TAPERED is not a tap
        assert_eq!(g[&6].kind, ToolKind::Flat);

        // Fusion 360, metric
        let g = tools(
            "(T1 D=10. CR=0. TAPER=118deg - ZMIN=-12. - drill)\n(T2 D=8. CR=0. TAPER=90deg - ZMIN=-2. - spot drill)\n\
             (T3 D=6. CR=0. - ZMIN=-10. - right hand tap)\n(T4 D=4.8 CR=0. - ZMIN=-9. - thread mill)\n\
             (T5 D=20. CR=0.4 - ZMIN=-15. - boring bar)\nG21\n",
        );
        assert_eq!((g[&1].kind, g[&1].point_angle), (ToolKind::Drill, 118.0));
        assert_eq!((g[&2].kind, g[&2].point_angle), (ToolKind::Drill, 90.0));
        assert_eq!(g[&3].kind, ToolKind::Tap);
        assert_eq!(g[&4].kind, ToolKind::ThreadMill);
        assert_eq!((g[&5].kind, g[&5].diameter), (ToolKind::BoringBar, 20.0));

        // taps named only by their thread, in a metric program
        let g = tools("G21\nT1 M6 (M6X1.0 TAP)\nT2 M6 (1/4-20 TAP)\nT3 M6 (#10-32 TAP)\nT4 M6 (M8 X 1.25 SPIRAL TAP)\nT5 M6 (#7 TAP DRILL)\nT6 M6 (135 DEG 8.5MM DRILL)\n");
        assert_eq!((g[&1].kind, g[&1].diameter), (ToolKind::Tap, 6.0));
        assert!(close(g[&2].diameter, 6.35));
        assert!(close(g[&3].diameter, 0.190 * 25.4));
        assert_eq!((g[&4].kind, g[&4].diameter), (ToolKind::Tap, 8.0));
        // a tap drill is a drill, and #7 is a gauge number, not 7 mm
        assert!(!g.contains_key(&5));
        assert_eq!((g[&6].kind, g[&6].diameter, g[&6].point_angle), (ToolKind::Drill, 8.5, 135.0));
    }

    #[test]
    fn chamfer_mills_reamers_and_face_mills() {
        // Mastercam, inch
        let g = tools(
            "G20\n(T1 | 3 FACE MILL | H1 | TOOL DIA. - 3.)\n(T2 | 1/2 CHAMFER MILL | H2 | D2 | TOOL DIA. - .5)\n\
             (T3 | 1/4 REAMER | H3 | TOOL DIA. - .25)\n(T4 | 2-1/2 SHELL MILL | H4)\n(T5 | 3/8 CHAMFER MILL 60 DEG | H5)\n",
        );
        assert_eq!(g[&1].kind, ToolKind::FaceMill);
        assert!(close(g[&1].diameter, 76.2));
        assert_eq!((g[&2].kind, g[&2].point_angle), (ToolKind::ChamferMill, 90.0));
        assert!(close(g[&2].diameter, 12.7));
        assert_eq!(g[&3].kind, ToolKind::Reamer);
        assert!(close(g[&3].diameter, 6.35));
        assert_eq!(g[&4].kind, ToolKind::FaceMill);
        assert!(close(g[&4].diameter, 63.5));
        // a 60 degree chamfer is 120 degrees across the tip
        assert_eq!((g[&5].kind, g[&5].point_angle), (ToolKind::ChamferMill, 120.0));

        // Fusion 360, metric
        let g = tools(
            "(T1 D=50. CR=0. - ZMIN=0. - face mill)\n(T2 D=10. CR=0. TAPER=45deg - ZMIN=-1. - chamfer mill)\n\
             (T3 D=8. CR=0. - ZMIN=-12. - reamer)\nG21\n",
        );
        assert_eq!((g[&1].kind, g[&1].diameter), (ToolKind::FaceMill, 50.0));
        assert_eq!((g[&2].kind, g[&2].point_angle), (ToolKind::ChamferMill, 90.0));
        assert_eq!((g[&3].kind, g[&3].diameter), (ToolKind::Reamer, 8.0));

        // hand-written
        let g = tools("G21\nT1 M6 (63MM FACEMILL)\nT2 M6 (6MM 90 DEG CHAMFER)\nT3 M6 (10H7 REAMER 10MM)\nT4 M6 (50MM FLY CUTTER)\nT5 M6 (6MM SPOT DRILL)\n");
        assert_eq!((g[&1].kind, g[&1].diameter), (ToolKind::FaceMill, 63.0));
        assert_eq!((g[&2].kind, g[&2].diameter, g[&2].point_angle), (ToolKind::ChamferMill, 6.0, 90.0));
        assert_eq!((g[&3].kind, g[&3].diameter), (ToolKind::Reamer, 10.0));
        assert_eq!(g[&4].kind, ToolKind::FaceMill);
        // spot drills stay drills
        assert_eq!(g[&5].kind, ToolKind::Drill);
    }

    #[test]
    fn chamfer_mill_cuts_a_bevel() {
        let mut s = block();
        // 90 degree tip run along a line 2 mm deep: the groove is a V, 2 mm wide each side
        let mut chamfer = ToolShape::new(12.0, ToolKind::ChamferMill);
        chamfer.point_angle = 90.0;
        s.cut([20.0, 25.0, -2.0], [80.0, 25.0, -2.0], chamfer, false);
        let (centre, mid, edge) = (at(&s, 50.0, 25.1), at(&s, 50.0, 26.1), at(&s, 50.0, 27.6));
        assert!((centre + 2.0).abs() < 0.4, "{centre}");
        assert!((mid + 1.0).abs() < 0.4, "{mid}");
        assert_eq!(edge, 0.0);
        // a reamer and a face mill are plain cylinders
        for kind in [ToolKind::Reamer, ToolKind::FaceMill] {
            let mut s = block();
            s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -2.0], ToolShape::new(10.0, kind), false);
            assert_eq!(at(&s, 53.1, 25.1), -2.0);
        }
    }

    const UP: [f64; 3] = [0.0, 0.0, 1.0];

    #[test]
    fn voxel_slot_from_above_matches_the_tool() {
        let mut s = VoxelStock::new([0.0, 0.0, -10.0], [60.0, 30.0, 0.0], 120, None);
        s.cut_move([10.0, 15.0, -3.0], [50.0, 15.0, -3.0], UP, UP, ToolShape::flat(8.0), false);
        assert_eq!(s.at_point([30.0, 15.0, -1.0]), CUT);
        assert_eq!(s.at_point([30.0, 18.5, -1.0]), CUT);
        assert_eq!(s.at_point([30.0, 20.0, -1.0]), SOLID);
        assert_eq!(s.at_point([30.0, 15.0, -4.0]), SOLID);
        // (40 x 8 + pi * 16) * 3
        let want = (320.0 + std::f64::consts::PI * 16.0) * 3.0;
        assert!((s.removed_volume() - want).abs() / want < 0.06, "{}", s.removed_volume());
        assert_eq!(s.rapid_hits, 0);
    }

    #[test]
    fn voxel_tool_cuts_from_the_side() {
        // tool lying along +Y, drilling into the front face of a block
        let mut s = VoxelStock::new([0.0, 0.0, 0.0], [40.0, 40.0, 40.0], 80, None);
        let side = [0.0, -1.0, 0.0];
        s.cut_move([20.0, -5.0, 20.0], [20.0, 10.0, 20.0], side, side, ToolShape::flat(6.0), false);
        assert_eq!(s.at_point([20.0, 5.0, 20.0]), CUT);
        assert_eq!(s.at_point([20.0, 5.0, 22.5]), CUT);
        assert_eq!(s.at_point([20.0, 5.0, 24.0]), SOLID);
        // nothing beyond the tip, nothing on top of the block
        assert_eq!(s.at_point([20.0, 12.0, 20.0]), SOLID);
        assert_eq!(s.at_point([20.0, 5.0, 39.0]), SOLID);
    }

    #[test]
    fn voxel_tools_cut_under_an_overhang() {
        let up = [0.0, 0.0, 1.0];
        // ---- a T-slot: a 6 mm slot 10 deep along X, then a 16 mm cutter 4 thick run along its foot
        let mut s = VoxelStock::new([0.0, 0.0, -20.0], [40.0, 40.0, 0.0], 160, None);
        s.cut_move_len([-5.0, 20.0, -10.0], [45.0, 20.0, -10.0], up, up, ToolShape::flat(6.0), 30.0, false);
        s.cut_move_len([-10.0, 20.0, -10.0], [50.0, 20.0, -10.0], up, up, ToolShape::new(16.0, ToolKind::TSlot), 4.0, false);
        // out to 8 mm either side at the foot, under the roof...
        assert_eq!(s.at_point([20.0, 27.0, -8.0]), CUT);
        assert_eq!(s.at_point([20.0, 13.0, -8.0]), CUT);
        // ...which is still there above it, as is the floor below and the wall beyond
        assert_eq!(s.at_point([20.0, 27.0, -4.0]), SOLID);
        assert_eq!(s.at_point([20.0, 27.0, -11.0]), SOLID);
        assert_eq!(s.at_point([20.0, 29.0, -8.0]), SOLID);
        // the neck of the slot above is only as wide as the first cutter made it
        assert_eq!(s.at_point([20.0, 22.5, -3.0]), CUT);
        assert_eq!(s.at_point([20.0, 24.0, -3.0]), SOLID);
        // the same moves on the stock kept as heights would have taken the roof off: that model cannot hold an overhang
        // ---- a dovetail: 16 mm at its foot, narrowing at 30 degrees a side over 6 mm
        let mut s = VoxelStock::new([0.0, 0.0, -20.0], [40.0, 40.0, 0.0], 160, None);
        s.cut_move_len([-10.0, 20.0, -6.0], [50.0, 20.0, -6.0], up, up, ToolShape::new(16.0, ToolKind::Dovetail), 6.0, false);
        // 8 mm out at the foot, 8 - 5 x tan 30 = 5.1 mm out 5 mm up: the wall leans in over the slot
        assert_eq!(s.at_point([20.0, 27.4, -5.6]), CUT);
        assert_eq!(s.at_point([20.0, 27.4, -1.0]), SOLID);
        assert_eq!(s.at_point([20.0, 24.6, -1.0]), CUT);
        assert_eq!(s.at_point([20.0, 26.0, -1.0]), SOLID);
        // ---- a lollipop: an 8 mm ball, cutting a round groove into a wall from the side of a slot
        let mut s = VoxelStock::new([0.0, 0.0, -20.0], [40.0, 40.0, 0.0], 160, None);
        s.cut_move_len([-5.0, 20.0, -12.0], [45.0, 20.0, -12.0], up, up, ToolShape::flat(8.0), 30.0, false);
        s.cut_move_len([20.0, 20.0, -12.0], [20.0, 23.0, -12.0], up, up, ToolShape::new(8.0, ToolKind::Lollipop), 8.0, false);
        // the ball's middle is 4 up from its tip: 3 mm into the wall there, with the wall still standing above
        assert_eq!(s.at_point([20.0, 26.5, -8.0]), CUT);
        assert_eq!(s.at_point([20.0, 26.5, -3.0]), SOLID);
        // ---- a tapered mill widens upwards: 4 mm at the tip, 10 degrees a side
        let mut s = VoxelStock::new([0.0, 0.0, -20.0], [40.0, 40.0, 0.0], 160, None);
        let mut taper = ToolShape::new(4.0, ToolKind::Tapered);
        taper.taper = 10.0;
        s.cut_move_len([-5.0, 20.0, -10.0], [45.0, 20.0, -10.0], up, up, taper, 30.0, false);
        // 2 mm out at the tip, 2 + 9 x tan 10 = 3.6 mm out at the top
        assert_eq!(s.at_point([20.0, 21.6, -9.6]), CUT);
        assert_eq!(s.at_point([20.0, 23.0, -9.6]), SOLID);
        assert_eq!(s.at_point([20.0, 23.2, -1.0]), CUT);
        assert_eq!(s.at_point([20.0, 24.2, -1.0]), SOLID);
        // ---- named in a program's tool list, they are known for what they are, with a head of a likely size
        let g = tools("(T1 21MM T-SLOT CUTTER)\n(T2 20MM DOVETAIL CUTTER)\n(T3 16MM KEYSEAT CUTTER)\n(T4 63MM SLITTING SAW)\n(T5 8MM LOLLIPOP MILL)\n(T6 10MM END MILL)");
        assert_eq!((g[&1].kind, g[&1].diameter), (ToolKind::TSlot, 21.0));
        assert_eq!((g[&2].kind, g[&3].kind, g[&4].kind, g[&5].kind, g[&6].kind), (ToolKind::Dovetail, ToolKind::Keyseat, ToolKind::Saw, ToolKind::Lollipop, ToolKind::Flat));
        assert_eq!(g[&4].diameter, 63.0);
        let body = ToolBody::guess(g[&1]);
        assert!(body.flute_len < 10.0 && body.shank_dia < 21.0 && ToolBody::guess(g[&4]).flute_len < 3.0);
    }

    #[test]
    fn voxel_round_bar_and_rapid_hits() {
        let mut s = VoxelStock::new([0.0, -20.0, -20.0], [50.0, 20.0, 20.0], 100, Some((0, [0.0, 0.0], 20.0)));
        assert_eq!(s.at_point([25.0, 0.0, 0.0]), SOLID);
        assert_eq!(s.at_point([25.0, 19.0, 19.0]), EMPTY);
        assert_eq!(s.removed_volume(), 0.0);
        // a rapid through the bar is counted
        s.cut_move([10.0, 0.0, 30.0], [10.0, 0.0, 15.0], UP, UP, ToolShape::flat(6.0), true);
        assert_eq!(s.rapid_hits, 1);
        // a move in clear air is not
        s.cut_move([10.0, 0.0, 60.0], [40.0, 0.0, 60.0], UP, UP, ToolShape::flat(6.0), true);
        assert_eq!(s.rapid_hits, 1);
    }

    #[test]
    fn voxel_ball_and_cone_tips() {
        let mut s = VoxelStock::new([0.0, 0.0, -10.0], [20.0, 20.0, 0.0], 100, None);
        s.cut_move([10.0, 10.0, 2.0], [10.0, 10.0, -5.0], UP, UP, ToolShape::new(8.0, ToolKind::Ball), false);
        // on the axis the ball reaches full depth; near the rim it does not
        assert_eq!(s.at_point([10.0, 10.0, -4.7]), CUT);
        assert_eq!(s.at_point([13.5, 10.0, -4.7]), SOLID);
        assert_eq!(s.at_point([13.5, 10.0, -0.5]), CUT);
        let mut s = VoxelStock::new([0.0, 0.0, -10.0], [20.0, 20.0, 0.0], 100, None);
        let mut drill = ToolShape::new(8.0, ToolKind::Drill);
        drill.point_angle = 90.0;
        s.cut_move([10.0, 10.0, 2.0], [10.0, 10.0, -6.0], UP, UP, drill, false);
        assert_eq!(s.at_point([10.0, 10.0, -5.5]), CUT);
        assert_eq!(s.at_point([12.5, 10.0, -5.0]), SOLID);
        assert_eq!(s.at_point([12.5, 10.0, -2.5]), CUT);
    }

    #[test]
    fn lathe_turning_boring_and_drilling() {
        let mut s = LatheStock::new(-60.0, 1.0, 25.0, 610);
        // turn a 20 mm radius from the face to Z-30
        s.cut((20.0, 2.0), (20.0, -30.0), LatheCut::Outside { reach: 3.0 }, false);
        assert!((s.at(-10.0).0 - 20.0).abs() < 1e-6);
        assert!((s.at(-40.0).0 - 25.0).abs() < 1e-6);
        // volume of the ring removed: pi * (25^2 - 20^2) * 31 (stock face is at Z1)
        let want = std::f64::consts::PI * (625.0 - 400.0) * 31.0;
        assert!((s.removed_volume() - want).abs() / want < 0.02, "{}", s.removed_volume());
        // drill 12 mm to Z-25, then bore to 16 mm diameter as far as Z-10
        s.cut((0.0, 5.0), (0.0, -25.0), LatheCut::Hole { radius: 6.0 }, false);
        assert!((s.at(-20.0).1 - 6.0).abs() < 1e-6);
        assert_eq!(s.at(-27.0).1, 0.0);
        s.cut((8.0, 2.0), (8.0, -10.0), LatheCut::Inside { reach: 3.0 }, false);
        assert!((s.at(-5.0).1 - 8.0).abs() < 1e-6);
        assert!((s.at(-20.0).1 - 6.0).abs() < 1e-6);
        assert_eq!(s.rapid_hits, 0);
        // a drill moving sideways off centre cuts nothing
        let before = s.removed_volume();
        s.cut((40.0, 5.0), (40.0, -20.0), LatheCut::Hole { radius: 6.0 }, false);
        assert_eq!(before, s.removed_volume());
        // a rapid into the bar is a crash
        s.cut((30.0, -50.0), (10.0, -50.0), LatheCut::Outside { reach: 3.0 }, true);
        assert_eq!(s.rapid_hits, 1);
    }

    #[test]
    fn voxel_bar_can_be_turned_then_milled() {
        // a 40 mm bar along X, turned down to 30 mm over its front 20 mm
        let mut s = VoxelStock::new([-40.0, -20.0, -20.0], [0.0, 20.0, 20.0], 120, Some((0, [0.0, 0.0], 20.0)));
        s.turn((15.0, 2.0), (15.0, -20.0), LatheCut::Outside { reach: 3.0 }, false);
        assert_eq!(s.at_point([-10.0, 0.0, 17.0]), CUT);
        assert_eq!(s.at_point([-10.0, 12.0, 12.0]), CUT);
        assert_eq!(s.at_point([-10.0, 0.0, 13.0]), SOLID);
        assert_eq!(s.at_point([-30.0, 0.0, 17.0]), SOLID);
        // drill the end on centre, 8 mm diameter, 15 deep
        s.turn((0.0, 5.0), (0.0, -15.0), LatheCut::Hole { radius: 4.0 }, false);
        assert_eq!(s.at_point([-10.0, 0.0, 2.0]), CUT);
        assert_eq!(s.at_point([-18.0, 0.0, 2.0]), SOLID);
        // then mill a flat across the top with a driven tool lying along the axis:
        // only the top goes, which a turning cut could never do
        let along = [1.0, 0.0, 0.0];
        s.cut_move([-8.0, -20.0, 17.0], [-8.0, 20.0, 17.0], along, along, ToolShape::flat(8.0), false);
        assert_eq!(s.at_point([-4.0, 0.0, 14.0]), CUT);
        assert_eq!(s.at_point([-4.0, 0.0, -14.0]), SOLID);
        assert_eq!(s.rapid_hits, 0);
    }

    #[test]
    fn lathe_groove_is_as_wide_as_the_blade() {
        let mut s = LatheStock::new(-40.0, 0.0, 15.0, 400);
        let blade = LatheCut::for_tool(ToolShape::new(4.0, ToolKind::Groove));
        s.cut((16.0, -20.0), (10.0, -20.0), blade, false);
        assert!((s.at(-18.0).0 - 10.0).abs() < 1e-6);
        assert!((s.at(-16.5).0 - 10.0).abs() < 1e-6);
        assert!((s.at(-15.5).0 - 15.0).abs() < 1e-6);
        assert!((s.at(-20.5).0 - 15.0).abs() < 1e-6);
    }

    #[test]
    fn tool_descriptions_from_comments() {
        let src = "(T1 | 1/2 FLAT ENDMILL | H1 | D1 | TOOL DIA. - .5)\n(T2 D=6. CR=0. - ZMIN=-5. - flat end mill)\n(TOOL 3 : 10MM DRILL)\nN10 T4 M6 (SPOT DRILL 90 DEG)\nT5 M6\nM104 T1 S200 (nozzle)\n";
        let d = tool_descriptions(&parse_program(src), src, false);
        assert_eq!(d[&1], "1/2 FLAT ENDMILL");
        assert_eq!(d[&2], "flat end mill");
        assert_eq!(d[&3], "10MM DRILL");
        assert_eq!(d[&4], "SPOT DRILL 90 DEG");
        assert_eq!(d.len(), 4);
        let src = "(T0101 CNMG ROUGH OD TURNING)\nT0303 (3MM GROOVE TOOL)\n";
        let d = tool_descriptions(&parse_program(src), src, true);
        assert_eq!(d[&1], "CNMG ROUGH OD TURNING");
        assert_eq!(d[&3], "3MM GROOVE TOOL");
    }

    #[test]
    fn bar_size_from_comments() {
        let bar = |src: &str| guess_bar_diameter(&parse_program(src), src);
        assert_eq!(bar("(50MM DIA BAR, Z0 ON THE FINISHED FACE)\nG21"), Some(50.0));
        assert_eq!(bar("G20\n(STOCK DIA. 2.)"), Some(50.8));
        assert_eq!(bar("(T0505 12MM DRILL)\nG21"), None);
        // a remark that says how much of the bar is used, or how much is cut away, is not its size: the bar of
        // BiCAM's own sliding-headstock programs was read as 38 mm from "38 PCT OF THE BAR USED"
        assert_eq!(bar("( TO CUT AWAY: 2.43 CM3, 38 PCT OF THE BAR USED )\n( STOCK: BAR 10 DIA | FED OUT THROUGH THE GUIDE BUSHING | 1 ON THE FACE )\nG21"), Some(10.0));
        assert_eq!(bar("(38% OF THE BAR USED)\n(BAR 2.43CM3 CUT AWAY, 11 G)\n(25MM DIA BAR)\nG21"), Some(25.0));
        for (sample, dia) in [("citizen_m32_pin.nc", 10.0), ("swiss_pin.nc", 10.0), ("swiss_two_channels.nc", 10.0), ("lathe.nc", 50.0)] {
            let text = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("samples").join(sample)).unwrap();
            assert_eq!(bar(&text), Some(dia), "{sample}");
        }
    }

    #[test]
    fn lathe_tools_from_comments() {
        let src = "(T0101 CNMG ROUGH OD TURNING)\n(T0303 3MM GROOVE TOOL)\n(T0505 12MM DRILL)\n(T0606 16MM BORING BAR)\nG21\nT0707 (PART OFF 2.5MM)\nT0808 (60 DEG THREAD TOOL)\n";
        let g = guess_lathe_tools(&parse_program(src), src);
        assert_eq!(g[&1].kind, ToolKind::Flat);
        assert_eq!((g[&3].kind, g[&3].diameter), (ToolKind::Groove, 3.0));
        assert_eq!((g[&5].kind, g[&5].diameter), (ToolKind::Drill, 12.0));
        assert_eq!(g[&6].kind, ToolKind::BoringBar);
        assert_eq!((g[&7].kind, g[&7].diameter), (ToolKind::Groove, 2.5));
        assert_eq!(g[&8].kind, ToolKind::Flat);
    }

    #[test]
    fn holder_collisions_are_counted() {
        // a 6 mm tool with 10 mm of flute in a 20 mm holder, sunk 15 mm into a block
        let tool = ToolShape::flat(6.0);
        let body = ToolBody { flute_len: 10.0, shank_dia: 6.0, stickout: 12.0, holder_dia: 20.0, holder_len: 30.0, measured: true, life: 0.0 };
        let mut s = block();
        s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -15.0], tool, false);
        s.cut_body([50.0, 25.0, 5.0], [50.0, 25.0, -15.0], &body);
        assert_eq!(s.holder_hits, 1);
        assert_eq!(s.rapid_hits, 0);
        // the holder's footprint is marked as a crash
        assert!(s.gouged.iter().any(|g| *g));
        // the same cut only 8 mm deep is clear
        let mut s = block();
        s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -8.0], tool, false);
        s.cut_body([50.0, 25.0, 5.0], [50.0, 25.0, -8.0], &body);
        assert_eq!(s.holder_hits, 0);
        // a guessed body is never checked
        let mut s = block();
        s.cut_body([50.0, 25.0, 5.0], [50.0, 25.0, -15.0], &ToolBody::guess(tool));
        assert_eq!(s.holder_hits, 0);

        // and in the cube model, with the tool coming in from the side
        let mut v = VoxelStock::new([0.0, 0.0, 0.0], [40.0, 40.0, 40.0], 80, None);
        let side = [0.0, -1.0, 0.0];
        v.cut_move_len([20.0, -5.0, 20.0], [20.0, 15.0, 20.0], side, side, tool, body.flute_len, false);
        v.cut_body([20.0, -5.0, 20.0], [20.0, 15.0, 20.0], side, side, &body);
        assert_eq!(v.holder_hits, 1);
        assert_eq!(v.rapid_hits, 0);
    }

    #[test]
    fn every_tool_type_has_a_place_in_the_library() {
        // each type is offered once, named, grouped, and behaves as one of the plain tools
        let all: Vec<ToolKind> = ToolKind::ALL.into_iter().chain(ToolKind::LATHE).collect();
        let mut seen = std::collections::HashSet::new();
        for k in &all {
            assert!(seen.insert(*k), "{k:?} twice");
            assert!(!k.name().is_empty() && ["Milling", "Holes", "Lathe", "Other"].contains(&k.group()));
            assert!(matches!(k.like(), ToolKind::Flat | ToolKind::Ball | ToolKind::Drill | ToolKind::ChamferMill | ToolKind::Tap | ToolKind::ThreadMill | ToolKind::BoringBar | ToolKind::Reamer | ToolKind::FaceMill | ToolKind::Groove), "{k:?}");
            assert_eq!(k.like().like(), k.like());
        }
        assert_eq!(all.len(), 39);
        // an example of every new one, each of a type that is offered, none named twice
        let examples = LibraryTool::examples();
        let mut names = std::collections::HashSet::new();
        assert!(examples.iter().all(|t| all.contains(&t.shape.kind) && names.insert(t.name.clone()) && t.body.measured && t.body.stickout >= t.body.flute_len));
        for k in all.iter().filter(|k| !matches!(k, ToolKind::Flat | ToolKind::Ball | ToolKind::FaceMill | ToolKind::ChamferMill | ToolKind::Drill | ToolKind::Reamer | ToolKind::Tap | ToolKind::ThreadMill | ToolKind::BoringBar | ToolKind::Groove)) {
            assert!(examples.iter().any(|t| t.shape.kind == *k), "no example of a {}", k.name());
        }
        // the angles they usually have
        assert_eq!((ToolShape::new(10.0, ToolKind::SpotDrill).point_angle, ToolShape::new(3.0, ToolKind::CentreDrill).point_angle, ToolShape::new(20.0, ToolKind::InsertDrill).point_angle, ToolShape::new(5.0, ToolKind::Drill).point_angle), (90.0, 60.0, 180.0, 118.0));
        assert!(ToolKind::Countersink.pointed() && ToolKind::Engraver.pointed() && !ToolKind::Counterbore.pointed() && ToolKind::TSlot.undercuts() && !ToolKind::BullNose.undercuts());
        assert_eq!((Insert::C.nose_angle(), Insert::D.nose_angle(), Insert::V.nose_angle()), (80.0, 55.0, 35.0));
        // a library saved before these existed still loads: the new measurements are simply absent
        let old: LibraryTool = serde_json::from_str(r#"{"name":"6 mm end mill","shape":{"diameter":6.0,"kind":"Flat","point_angle":118.0},"body":{"flute_len":18.0,"shank_dia":6.0,"stickout":30.0,"holder_dia":32.0,"holder_len":45.0,"measured":true}}"#).unwrap();
        assert_eq!((old.shape.corner, old.shape.taper, old.shape.insert), (0.0, 0.0, Insert::C));
        // and a new one survives being saved and read back
        let bull = &examples[0];
        assert_eq!(&serde_json::from_str::<LibraryTool>(&serde_json::to_string(bull).unwrap()).unwrap(), bull);
    }

    #[test]
    fn new_tool_shapes_cut_as_they_should() {
        let cut = |tool: ToolShape| {
            let mut s = Stock::new([0.0, 0.0], [40.0, 40.0], 0.0, -20.0, 200);
            s.cut([20.0, 20.0, 5.0], [20.0, 20.0, -5.0], tool, false);
            s
        };
        let at = |s: &Stock, x: f64| s.h[((20.0 - s.origin[1]) / s.cell) as usize * s.nx + ((x - s.origin[0]) / s.cell) as usize] as f64;
        // a 10 mm bull nose with 2 mm corners: flat across the middle, rising round the rim (0.8 mm at 4.6 out)
        let mut bull = ToolShape::new(10.0, ToolKind::BullNose);
        bull.corner = 2.0;
        let s = cut(bull);
        assert!((at(&s, 20.0) + 5.0).abs() < 0.05 && (at(&s, 22.5) + 5.0).abs() < 0.05, "{} {}", at(&s, 20.0), at(&s, 22.5));
        assert!(at(&s, 24.6) > -4.45 && at(&s, 24.6) < -3.7, "{}", at(&s, 24.6));
        // a 90 degree countersink leaves a cone: as deep as it is far from the rim
        let s = cut(ToolShape::new(10.0, ToolKind::Countersink));
        assert!((at(&s, 20.0) + 5.0).abs() < 0.3 && (at(&s, 23.0) + 2.0).abs() < 0.3, "{} {}", at(&s, 20.0), at(&s, 23.0));
        // a lollipop is a ball, a counterbore is flat
        assert!((at(&cut(ToolShape::new(10.0, ToolKind::Lollipop)), 23.0) + 4.0).abs() < 0.2);
        assert!((at(&cut(ToolShape::new(10.0, ToolKind::Counterbore)), 24.0) + 5.0).abs() < 0.05);
        // and a probe takes nothing off
        let s = cut(ToolShape::new(6.0, ToolKind::Probe));
        assert!(s.removed_volume() == 0.0 && at(&s, 20.0) == 0.0);
    }

    #[test]
    fn library_tools_match_by_type_and_size() {
        let lib = LibraryTool::starter_set();
        assert!(lib.iter().any(|t| t.matches(ToolShape::flat(6.0))));
        assert!(!lib.iter().any(|t| t.matches(ToolShape::flat(7.0))));
        assert!(!lib.iter().any(|t| t.matches(ToolShape::new(3.0, ToolKind::Ball))));
        assert!(lib.iter().all(|t| t.body.measured && t.body.stickout > t.body.flute_len));
    }

    #[test]
    fn drill_point_leaves_a_cone() {
        let mut s = block();
        let mut drill = ToolShape::new(10.0, ToolKind::Drill);
        drill.point_angle = 90.0;
        s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -6.0], drill, false);
        // 90 degree point: one millimetre up for each millimetre out
        // (cells are sampled at their centres, a little off the axis)
        assert!((at(&s, 50.1, 25.1) + 6.0).abs() < 0.4);
        let out3 = at(&s, 53.1, 25.1);
        assert!((out3 + 3.0).abs() < 0.3, "{out3}");
        assert_eq!(at(&s, 56.0, 25.0), 0.0);
        // a tap of the same size leaves a plain flat-bottomed hole
        let mut s = block();
        s.cut([50.0, 25.0, 5.0], [50.0, 25.0, -6.0], ToolShape::new(10.0, ToolKind::Tap), false);
        assert_eq!(at(&s, 53.1, 25.1), -6.0);
    }

    #[test]
    fn description_before_the_tool_change() {
        let g = tools("G21\n(10. FLAT ENDMILL)\nN10 T2 M6\n(OP 2 FACE MILL TOP)\nN50 T3 M6\n(SETUP NOTES)\nT4 M6 (OP 3 DRILL HOLES)\nM104 T1 S200 (6MM)\n");
        assert!(close(g[&2].diameter, 10.0));
        // operation numbers and notes are not sizes
        assert!(!g.contains_key(&3) && !g.contains_key(&4) && !g.contains_key(&1), "{g:?}");
    }

    #[test]
    fn tool_sizes_from_comments() {
        let src = "T1 M6 (6MM END MILL)\nT2 M6 (1/4\" BALL NOSE)\nT3 M6 (DRILL D8.5)\nT4 M6 (no size)\nT5 M6 ; 3 mm ball";
        let g = guess_tools(&parse_program(src), src);
        assert_eq!(g[&1], ToolShape::flat(6.0));
        assert!((g[&2].diameter - 6.35).abs() < 1e-9 && g[&2].is_ball());
        assert_eq!(g[&3].diameter, 8.5);
        assert!(!g.contains_key(&4));
        assert_eq!(g[&5], ToolShape::new(3.0, ToolKind::Ball));
    }
}
