//! What comes out of a CAM job besides the toolpaths themselves: the program
//! written the way a particular control wants it, feeds and speeds worked
//! out from the material and the tool, and a setup sheet for the machinist.

use super::{num, post, Job, Op, OpKind, StockShape};
use crate::stock::ToolKind;
use serde::{Deserialize, Serialize};

// ---- feeds and speeds -------------------------------------------------------------------

/// A material, with what a cutter can do in it.
pub struct Material {
    pub name: &'static str,
    /// Surface speed for a carbide cutter, metres a minute. High-speed steel runs at a third of it.
    pub speed: f64,
    /// Chip per tooth for a 10 mm cutter, mm. Smaller cutters take less in proportion.
    pub chip: f64,
}

/// Starting points, on the cautious side of what tool makers publish.
pub const MATERIALS: &[Material] = &[
    Material { name: "Aluminium", speed: 300.0, chip: 0.06 },
    Material { name: "Brass", speed: 180.0, chip: 0.05 },
    Material { name: "Copper", speed: 150.0, chip: 0.04 },
    Material { name: "Mild steel", speed: 120.0, chip: 0.04 },
    Material { name: "Alloy steel", speed: 90.0, chip: 0.035 },
    Material { name: "Tool steel", speed: 60.0, chip: 0.03 },
    Material { name: "Stainless steel", speed: 70.0, chip: 0.03 },
    Material { name: "Cast iron", speed: 100.0, chip: 0.05 },
    Material { name: "Titanium", speed: 45.0, chip: 0.03 },
    Material { name: "Plastic", speed: 250.0, chip: 0.1 },
    Material { name: "Hardwood", speed: 400.0, chip: 0.12 },
    Material { name: "Softwood and MDF", speed: 500.0, chip: 0.15 },
    Material { name: "Machining wax and foam", speed: 500.0, chip: 0.2 },
];

/// Spindle speed, feed and plunge feed for a toolpath in a material:
/// `(rpm, mm/min, mm/min)`. `max_rpm` is as fast as the spindle goes.
pub fn suggest(op: &Op, material: &Material, max_rpm: f64) -> (f64, f64, f64) {
    let d = op.diameter.max(0.1);
    let speed = material.speed * if op.carbide { 1.0 } else { 0.33 };
    let flutes = op.flutes.clamp(1, 12) as f64;
    // drills and taps go slower than mills of their size; finishing with a ball a little faster
    let (speed, chip_scale) = match (op.kind, op.tool_kind.like()) {
        (OpKind::Drill, ToolKind::Tap) => (speed * 0.25, 0.0),
        (OpKind::Drill, _) => (speed * 0.6, 0.0),
        (_, ToolKind::Ball) => (speed, 0.8),
        _ => (speed, 1.0),
    };
    let wanted = speed * 1000.0 / (std::f64::consts::PI * d);
    let rpm = wanted.min(max_rpm.max(100.0));
    // rounded to a figure someone would type
    let round = |v: f64, to: f64| ((v / to).round() * to).max(to);
    let rpm = round(rpm, if rpm > 2000.0 { 100.0 } else { 10.0 });
    let feed = if op.kind == OpKind::Drill {
        // a drill is fed by the turn: about 2% of its diameter, less in hard stuff
        let per_rev = d * 0.02 * (material.chip / 0.05).clamp(0.5, 2.0);
        rpm * per_rev
    } else {
        // a smaller cutter takes a smaller chip, and a slot or deep cut would want less still
        rpm * flutes * material.chip * (d / 10.0).clamp(0.1, 2.0) * chip_scale
    };
    let feed = round(feed, if feed > 200.0 { 10.0 } else { 1.0 });
    (rpm, feed, round(feed * 0.3, 1.0))
}

/// The kinds of tool a speeds and feeds table tells apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum ToolGroup {
    #[default]
    EndMill,
    BallMill,
    FaceMill,
    Drill,
    Reamer,
    Tap,
}

impl ToolGroup {
    pub const ALL: [ToolGroup; 6] = [ToolGroup::EndMill, ToolGroup::BallMill, ToolGroup::FaceMill, ToolGroup::Drill, ToolGroup::Reamer, ToolGroup::Tap];

    pub fn name(self) -> &'static str {
        match self {
            ToolGroup::EndMill => "End mill",
            ToolGroup::BallMill => "Ball mill",
            ToolGroup::FaceMill => "Face mill",
            ToolGroup::Drill => "Drill",
            ToolGroup::Reamer => "Reamer",
            ToolGroup::Tap => "Tap",
        }
    }

    /// Which group a tool belongs to.
    pub fn of(kind: ToolKind) -> ToolGroup {
        match kind {
            ToolKind::FaceMill | ToolKind::HighFeed => ToolGroup::FaceMill,
            k => match k.like() {
                ToolKind::Ball => ToolGroup::BallMill,
                ToolKind::Drill => ToolGroup::Drill,
                ToolKind::Reamer => ToolGroup::Reamer,
                ToolKind::Tap => ToolGroup::Tap,
                _ => ToolGroup::EndMill,
            },
        }
    }

    /// Fed by the turn (drills, reamers) rather than by the tooth.
    pub fn by_the_turn(self) -> bool {
        matches!(self, ToolGroup::Drill | ToolGroup::Reamer)
    }
}

/// One line of the user's own speeds and feeds table: what a kind of tool,
/// of a size, runs at in a material.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FeedRule {
    /// The material's name, as in the job's Material list.
    pub material: String,
    pub tool: ToolGroup,
    pub carbide: bool,
    /// Diameters this covers, mm. A top of 0 means any size from the bottom up.
    pub dia_from: f64,
    pub dia_to: f64,
    /// Surface speed, metres a minute.
    pub speed: f64,
    /// Feed for each tooth, mm; for a drill or reamer, for each turn. Not used for a tap.
    pub chip: f64,
    pub note: String,
}

impl Default for FeedRule {
    fn default() -> Self {
        Self { material: "Aluminium".into(), tool: ToolGroup::EndMill, carbide: true, dia_from: 0.0, dia_to: 0.0, speed: 300.0, chip: 0.04, note: String::new() }
    }
}

impl FeedRule {
    fn covers(&self, op: &Op, material: &Material) -> bool {
        let d = op.diameter;
        self.material.trim().eq_ignore_ascii_case(material.name) && self.tool == ToolGroup::of(op.tool_kind) && self.carbide == op.carbide && d >= self.dia_from - 1e-9 && (self.dia_to <= 0.0 || d <= self.dia_to + 1e-9)
    }

    /// How wide a band of sizes it covers: the narrowest that fits is the one used.
    fn width(&self) -> f64 {
        if self.dia_to <= 0.0 { f64::MAX } else { self.dia_to - self.dia_from }
    }
}

/// As [`suggest`], but from the user's own table where it has a line for
/// this tool in this material; also says which line was used.
pub fn suggest_with(op: &Op, material: &Material, max_rpm: f64, rules: &[FeedRule]) -> (f64, f64, f64, Option<usize>) {
    let Some((index, rule)) = rules.iter().enumerate().filter(|(_, r)| r.covers(op, material) && r.speed > 0.0).min_by(|a, b| a.1.width().total_cmp(&b.1.width())) else {
        let (rpm, feed, plunge) = suggest(op, material, max_rpm);
        return (rpm, feed, plunge, None);
    };
    let d = op.diameter.max(0.1);
    let round = |v: f64, to: f64| ((v / to).round() * to).max(to);
    let rpm = (rule.speed * 1000.0 / (std::f64::consts::PI * d)).min(max_rpm.max(100.0));
    let rpm = round(rpm, if rpm > 2000.0 { 100.0 } else { 10.0 });
    let feed = match rule.tool {
        // a tap goes in a pitch a turn whatever the table says: the same as the plain rule gives
        ToolGroup::Tap => suggest(op, material, max_rpm).1 * rpm / suggest(op, material, max_rpm).0.max(1.0),
        g if g.by_the_turn() => rpm * rule.chip.max(0.001),
        _ => rpm * op.flutes.clamp(1, 12) as f64 * rule.chip.max(0.0005),
    };
    let feed = round(feed, if feed > 200.0 { 10.0 } else { 1.0 });
    (rpm, feed, round(feed * 0.3, 1.0), Some(index))
}

// ---- the program, the way a control wants it ------------------------------------------------

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Control {
    Fanuc,
    LinuxCnc,
    Grbl,
    Mach,
}

impl Control {
    pub const ALL: [Control; 4] = [Control::Fanuc, Control::LinuxCnc, Control::Grbl, Control::Mach];
    pub fn name(self) -> &'static str {
        match self {
            Control::Fanuc => "Fanuc / Haas",
            Control::LinuxCnc => "LinuxCNC",
            Control::Grbl => "Grbl",
            Control::Mach => "Mach3 / Mach4",
        }
    }
    /// The file ending programs for this control usually have.
    pub fn extension(self) -> &'static str {
        match self {
            Control::Fanuc => "nc",
            Control::LinuxCnc => "ngc",
            Control::Grbl => "gcode",
            Control::Mach => "tap",
        }
    }
}

/// How the tool is sent home at a tool change and at the end.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Home {
    /// `G91 G28 Z0`: through the reference point.
    G28,
    /// `G53 G0 Z0`: to machine zero directly.
    G53,
    /// Stay at the clearance height.
    Stay,
}

/// The choices that make one control's program differ from another's.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PostConfig {
    pub control: Control,
    /// `%` at each end and an O number at the top.
    pub program_number: bool,
    /// N numbers on every line.
    pub line_numbers: bool,
    /// Keep the comments: the tool list and the name of each toolpath.
    pub comments: bool,
    /// Write the program in inches (G20).
    pub inch: bool,
    /// Use the control's drilling cycles (G81, G83, G84); otherwise every hole is written out move by move.
    pub cycles: bool,
    /// The machine changes tools itself (`T.. M6`); otherwise the program stops for each change.
    pub tool_changer: bool,
    /// Call the tool's length offset (`G43 H..`).
    pub length_offset: bool,
    pub home: Home,
    /// Moves cut more than once are written once as a sub-program and called (M98).
    #[serde(default)]
    pub subs: bool,
    /// Write the model, the stock, the setup and each toolpath's parameters into the program as remarks,
    /// where anyone reading it, and BiCAM itself when the program is opened again, can find them.
    #[serde(default = "yes")]
    pub info: bool,
    /// Call the next tool up as soon as each tool change is done (a `T..` by itself after the `T.. M6`), so
    /// that the changer brings it to the ready position while this tool cuts.
    pub next_tool: bool,
}

fn yes() -> bool {
    true
}

/// A number as a remark has it: no trailing point.
fn n(v: f64) -> String {
    super::num((v * 1000.0).round() / 1000.0).trim_end_matches('.').to_string()
}

/// A remark, in the letters a control takes.
fn remark(text: &str) -> String {
    let plain: String = text.replace('°', " DEG").chars().filter(|c| c.is_ascii() && !matches!(c, '(' | ')' | '\n' | '\r')).collect::<String>().to_ascii_uppercase();
    format!("( {} )\n", plain.trim())
}

/// What a cubic centimetre of a material weighs, in grams, as near as its name says: for a rough weight.
fn density(material: &str) -> Option<f64> {
    let m = material.to_ascii_lowercase();
    [("alumin", 2.70), ("brass", 8.5), ("copper", 8.96), ("stainless", 7.95), ("cast iron", 7.2), ("steel", 7.85), ("titanium", 4.5), ("plastic", 1.2), ("hardwood", 0.7), ("softwood", 0.6), ("wax", 0.9)].iter().find(|d| m.contains(d.0)).map(|d| d.1)
}

/// A volume or an area as a remark has it: in cubic or square centimetres, to three figures.
fn cm(v: f64, cubed: bool) -> String {
    let c = v / if cubed { 1000.0 } else { 100.0 };
    let shown = if c >= 100.0 { format!("{:.0}", c) } else if c >= 10.0 { format!("{:.1}", c) } else { format!("{:.2}", c) };
    format!("{} CM{}", shown, if cubed { "3" } else { "2" })
}

/// A weight: grams under a kilogram, kilograms over.
fn weight(volume: f64, material: &str) -> String {
    match density(material) {
        Some(d) => {
            let g = volume / 1000.0 * d;
            format!(" | ABOUT {} IN {}", if g >= 1000.0 { format!("{:.2} KG", g / 1000.0) } else { format!("{:.0} G", g) }, material)
        }
        None => String::new(),
    }
}

/// What the model or drawing is like, beyond its size: how it is made up, how much there is of it, what it
/// weighs, its holes by size, and how much of the stock is to come off.
fn info_model(job: &Job) -> String {
    let mut o = String::new();
    let material = MATERIALS[job.material.min(MATERIALS.len() - 1)].name;
    let g = &job.geometry;
    let mut volume: Option<f64> = None;
    if let Some(m) = &g.model {
        let (v, area) = m.volume_and_area();
        volume = Some(v);
        let made = match m.face_count() {
            Some(f) => format!("{} FACES, {} TRIANGLES", f, m.tris.len()),
            None => format!("{} TRIANGLES", m.tris.len()),
        };
        o.push_str(&remark(&format!("SHAPE: {} | SURFACE {} | VOLUME {}{}", made, cm(area, false), cm(v, true), weight(v, material))));
    } else if let Some((lo, hi)) = job.stock_box {
        // a drawing: what its outlines enclose, as thick as the part is
        let thick = (hi[2] - lo[2] - job.stock.top.max(0.0) - job.stock.bottom.max(0.0)).max(0.0);
        let closed: Vec<f64> = g.chains.iter().filter(|c| c.closed).map(|c| c.area().abs()).collect();
        let open = g.chains.iter().filter(|c| !c.closed).count();
        let made = format!("{} CLOSED OUTLINE{}{}", closed.len(), if closed.len() == 1 { "" } else { "S" }, if open > 0 { format!(", {} OPEN LINE{}", open, if open == 1 { "" } else { "S" }) } else { String::new() });
        match closed.iter().copied().fold(None, |best: Option<f64>, a| Some(best.map_or(a, |b| b.max(a)))) {
            // (the biggest outline is the part's own; the others are taken as openings in it)
            Some(outer) => {
                let area = (2.0 * outer - closed.iter().sum::<f64>()).max(0.0);
                let v = area * thick;
                volume = Some(v);
                o.push_str(&remark(&format!("SHAPE: {} | AREA {} | VOLUME {}{}", made, cm(area, false), cm(v, true), weight(v, material))));
            }
            None => o.push_str(&remark(&format!("SHAPE: {}", made))),
        }
    }
    // ---- its holes, by size ----
    let mut sizes: Vec<(i64, usize)> = Vec::new();
    for h in g.holes.iter().filter(|h| h.diameter > 0.0) {
        let key = (h.diameter * 1000.0).round() as i64;
        match sizes.iter_mut().find(|s| s.0 == key) {
            Some(s) => s.1 += 1,
            None => sizes.push((key, 1)),
        }
    }
    sizes.sort_unstable();
    let points = g.holes.iter().filter(|h| h.diameter <= 0.0).count();
    if !sizes.is_empty() || points > 0 {
        let mut said: Vec<String> = sizes.iter().map(|s| format!("{} OF {} DIA", s.1, n(s.0 as f64 / 1000.0))).collect();
        if points > 0 {
            said.push(format!("{} POINT{}", points, if points == 1 { "" } else { "S" }));
        }
        o.push_str(&remark(&format!("HOLES: {}", said.join(", "))));
    }
    // ---- how much of the stock is to come off ----
    if let (Some(v), Some((lo, hi))) = (volume, job.stock_box) {
        let stock = match job.round_stock() {
            Some((_, r)) => std::f64::consts::PI * r * r * (hi[2] - lo[2]),
            None => (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]),
        };
        if stock > v + 1.0 {
            o.push_str(&remark(&format!("TO CUT AWAY: {}, {:.0} PCT OF THE STOCK", cm(stock - v, true), (stock - v) / stock * 100.0)));
        }
    }
    o
}

/// The remarks at the head of a program that say what it was made from: the model or drawing, the stock,
/// and how the part is set up.
pub fn info_header(job: &Job) -> String {
    let mut o = String::new();
    let file = std::path::Path::new(&job.source_file).file_name().map(|f| f.to_string_lossy().into_owned()).filter(|f| !f.is_empty()).unwrap_or_else(|| job.name.clone());
    let what = if job.geometry.model.is_some() { "3D MODEL" } else { "DRAWING" };
    if let Some(t) = &job.turn {
        o.push_str(&remark(&format!("MODEL: {} | {} | TURNED PART {} LONG, {} DIA", file, what, n(t.length()), n(t.profile.iter().copied().fold(0.0f32, f32::max) as f64 * 2.0))));
        // (a turned part: what its outline sweeps out, less its bore)
        let dz = if t.profile.is_empty() { 0.0 } else { t.length() / t.profile.len() as f64 };
        let solid: f64 = t.profile.iter().map(|r| std::f64::consts::PI * (*r as f64).powi(2) * dz).sum();
        let bored: f64 = if t.bore.len() == t.profile.len() { t.bore.iter().map(|r| std::f64::consts::PI * (*r as f64).powi(2) * dz).sum() } else { 0.0 };
        let v = (solid - bored).max(0.0);
        let material = MATERIALS[job.material.min(MATERIALS.len() - 1)].name;
        if v > 0.0 {
            o.push_str(&remark(&format!("SHAPE: {} | VOLUME {}{}", if bored > 0.0 { "TURNED, WITH A BORE" } else { "TURNED, SOLID" }, cm(v, true), weight(v, material))));
            let bar = std::f64::consts::PI * t.bar_radius().powi(2) * (t.length() + t.face_stock.max(0.0));
            if bar > v + 1.0 {
                o.push_str(&remark(&format!("TO CUT AWAY: {}, {:.0} PCT OF THE BAR USED", cm(bar - v, true), (bar - v) / bar * 100.0)));
            }
        }
        if t.swiss.on {
            o.push_str(&remark(&format!("STOCK: BAR {} DIA | {} | {} ON THE FACE", n(t.bar_radius() * 2.0), if t.swiss.bushing { "FED OUT THROUGH THE GUIDE BUSHING" } else { "FED OUT OF THE COLLET, NO GUIDE BUSHING" }, n(t.face_stock.max(0.0)))));
        } else {
            o.push_str(&remark(&format!("STOCK: BAR {} DIA | {} OUT OF THE JAWS | {} ON THE FACE", n(t.bar_radius() * 2.0), n(t.stick_out()), n(t.face_stock.max(0.0)))));
        }
        return o;
    }
    if let Some((lo, hi)) = job.stock_box {
        let st = job.stock;
        let part = [hi[0] - lo[0] - 2.0 * st.side.max(0.0), hi[1] - lo[1] - 2.0 * st.side.max(0.0), hi[2] - lo[2] - st.top.max(0.0) - st.bottom.max(0.0)];
        o.push_str(&remark(&format!("MODEL: {} | {} | SIZE {} X {} X {} MM", file, what, n(part[0].max(0.0)), n(part[1].max(0.0)), n(part[2].max(0.0)))));
        o.push_str(&info_model(job));
        let material = MATERIALS[job.material.min(MATERIALS.len() - 1)].name;
        o.push_str(&remark(&format!("STOCK: {} {} X {} X {} MM | MATERIAL {}", if job.round_stock().is_some() { "ROUND BAR" } else { "BLOCK" }, n(hi[0] - lo[0]), n(hi[1] - lo[1]), n(hi[2] - lo[2]), material)));
    } else {
        o.push_str(&remark(&format!("MODEL: {} | {}", file, what)));
    }
    o.push_str(&remark(&format!("SETUP: {} | G{} | {} UP | X0 Y0 {} | Z0 {}", job.setup_name, job.wcs, job.placement.up.name().split(' ').next().unwrap_or(""), job.zero_says().0, job.zero_says().1)));
    if !job.clamps.is_empty() {
        o.push_str(&remark(&format!("HELD BY: {}", job.clamps.iter().filter(|c| !(c.vise != 0 && c.far)).map(|c| if c.vise != 0 { format!("VISE {}", c.vise) } else { c.name.clone() }).collect::<Vec<_>>().join(", "))));
    }
    // the same part at more than one station of a fixture
    let stations = job.stations_posted().0;
    if stations.len() > 1 {
        let reached = if job.stations_by == super::StationsBy::Moved { format!("ALL IN G{} WITH X AND Y MOVED", stations[0].0) } else { format!("G{} TO G{}", stations[0].0, stations[stations.len() - 1].0) };
        o.push_str(&remark(&format!("STATIONS: {} | {} | {}", stations.len(), reached, job.stations_order.name().to_uppercase())));
    }
    o
}

/// What the remarks at the head of a program say of the job, as facts: each a name and the things said
/// of it. The same as `info_header`, for showing where there is no program to read them from.
pub fn info_facts(job: &Job) -> Vec<(String, Vec<String>)> {
    info_header(job)
        .lines()
        .filter_map(|l| l.trim().strip_prefix('(').and_then(|r| r.strip_suffix(')')).and_then(|r| r.trim().split_once(':')))
        .map(|(key, rest)| {
            let key = key.trim();
            (format!("{}{}", &key[..1], key[1..].to_ascii_lowercase()), rest.split('|').map(|p| p.trim().to_string()).filter(|p| !p.is_empty()).collect())
        })
        .collect()
}

/// The remark under a milling toolpath's name that gives its parameters. `place` is where it comes in the
/// program, counted from 1.
pub fn info_toolpath(job: &Job, op: &Op, place: usize) -> String {
    let mut parts = vec![format!("TOOLPATH {}: {}", place, op.kind.name()), format!("TOOL {} = {} MM {}", op.tool, n(op.diameter), op.tool_name)];
    if job.wire.is_some() {
        parts[1] = format!("WIRE, {} PASS{}", op.wire_passes.max(1), if op.wire_passes.max(1) == 1 { "" } else { "ES" });
    } else if job.torch.is_some() {
        parts.truncate(1);
    } else {
        if !matches!(op.kind, OpKind::Probe | OpKind::ToolSet) {
            if !op.kind.is_3d() {
                parts.push(format!("DEPTH {}", n(op.depth)));
                if op.kind != OpKind::Drill && op.step_down > 0.0 && op.step_down < op.depth - 1e-9 {
                    parts.push(format!("STEP DOWN {}", n(op.step_down)));
                }
            }
            if matches!(op.kind, OpKind::Face | OpKind::Pocket) || op.kind.is_3d() {
                parts.push(format!("STEPOVER {} PCT", n(op.step_over * 100.0)));
            }
            parts.push(format!("S{}", n(op.rpm)));
            parts.push(format!("FEED {}", n(op.feed)));
            parts.push(format!("PLUNGE {}", n(op.plunge)));
        }
    }
    remark(&parts.join(" | "))
}

/// The same for a lathe toolpath.
pub fn info_turn(op: &super::turn::TurnOp, place: usize) -> String {
    let mut parts = vec![format!("TOOLPATH {}: {}", place, op.kind.name())];
    if !op.kind.is_support() {
        parts.push(format!("TOOL {} = {}", op.tool, op.tool_name));
        if op.speed > 0.0 {
            parts.push(format!("SURFACE SPEED {} M/MIN", n(op.speed)));
        } else if op.rpm > 0.0 {
            parts.push(format!("S{}", n(op.rpm)));
        }
        if op.feed > 0.0 {
            parts.push(format!("FEED {} MM/REV", n(op.feed)));
        }
        if op.cut_depth > 0.0 {
            parts.push(format!("DEPTH OF CUT {}", n(op.cut_depth)));
        }
    }
    remark(&parts.join(" | "))
}

impl PostConfig {
    /// What each kind of control usually wants.
    pub fn preset(control: Control) -> PostConfig {
        match control {
            Control::Fanuc => PostConfig { control, program_number: true, line_numbers: false, comments: true, inch: false, cycles: true, tool_changer: true, length_offset: true, home: Home::G28, subs: false, info: true, next_tool: false },
            Control::Mach => PostConfig { control, program_number: false, line_numbers: false, comments: true, inch: false, cycles: true, tool_changer: true, length_offset: true, home: Home::G28, subs: false, info: true, next_tool: false },
            Control::LinuxCnc => PostConfig { control, program_number: false, line_numbers: false, comments: true, inch: false, cycles: true, tool_changer: true, length_offset: true, home: Home::G53, subs: false, info: true, next_tool: false },
            // a small router: no tool changer, no stored tool lengths, no drilling cycles
            Control::Grbl => PostConfig { control, program_number: false, line_numbers: false, comments: true, inch: false, cycles: false, tool_changer: false, length_offset: false, home: Home::G53, subs: false, info: true, next_tool: false },
        }
    }
}

impl Default for PostConfig {
    fn default() -> Self {
        PostConfig::preset(Control::Fanuc)
    }
}

/// Turn the program as first written (in the Fanuc manner, in millimetres)
/// into what the job's control wants.
/// How numbers are written.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum NumberStyle {
    /// `1.` and `2.5`: a point always, no zeros after it.
    #[default]
    Point,
    /// `1.0` and `2.5`: at least one figure after the point.
    Zero,
    /// `1` and `2.5`: no point on a whole number.
    Bare,
}

/// The parts of the post the user can write themselves, applied to the
/// program after the options of [`PostConfig`]. Left as it starts, it
/// changes nothing.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PostEdit {
    /// Lines put at the top of the program, before its first move.
    pub start: String,
    /// Lines put at the end, before the code that ends it.
    pub end: String,
    /// What a tool change is written as: `{t}` is the tool's number. Empty for the control's own.
    pub tool_change: String,
    /// The codes for coolant on and off (empty leaves it out), and for the end of the program.
    pub coolant_on: String,
    pub coolant_off: String,
    pub end_code: String,
    /// Comments as `; text` instead of `( TEXT )`.
    pub semicolons: bool,
    /// How many figures after the point, and how a number is written.
    pub decimals: u8,
    pub number: NumberStyle,
    /// `G00`, `G01`, `M03` in place of `G0`, `G1`, `M3`.
    pub two_digit: bool,
    /// No spaces between words.
    pub no_spaces: bool,
    /// Arcs by their radius (R) instead of their centre (I, J). Full circles keep I and J.
    pub arcs_as_r: bool,
    /// The first line number and the step between them.
    pub n_start: u32,
    pub n_step: u32,
    /// The ending the saved file is given. Empty for the control's usual one.
    pub extension: String,
    /// Text to find in each finished line, and what to put in its place.
    pub replace: Vec<(String, String)>,
}

impl Default for PostEdit {
    fn default() -> Self {
        Self { start: String::new(), end: String::new(), tool_change: String::new(), coolant_on: "M8".into(), coolant_off: "M9".into(), end_code: "M30".into(), semicolons: false, decimals: 4, number: NumberStyle::Point, two_digit: false, no_spaces: false, arcs_as_r: false, n_start: 10, n_step: 10, extension: String::new(), replace: Vec::new() }
    }
}

impl PostEdit {
    /// A number the way this post writes it.
    pub fn number(&self, v: f64) -> String {
        let d = self.decimals.clamp(0, 6) as usize;
        let v = if v.abs() < 0.5 * 10f64.powi(-(d as i32)) { 0.0 } else { v };
        let s = format!("{:.*}", d, v);
        let (whole, part) = s.split_once('.').unwrap_or((&s, ""));
        let part = part.trim_end_matches('0');
        match self.number {
            NumberStyle::Point => format!("{whole}.{part}"),
            NumberStyle::Zero => format!("{whole}.{}", if part.is_empty() { "0" } else { part }),
            NumberStyle::Bare if part.is_empty() => whole.to_string(),
            NumberStyle::Bare => format!("{whole}.{part}"),
        }
    }

    /// Apply everything but the line numbers to a finished program.
    pub fn apply(&self, text: &str) -> String {
        if *self == PostEdit::default() {
            return text.to_string();
        }
        let block = |b: &str| b.lines().map(|l| l.trim_end().to_string()).filter(|l| !l.is_empty()).collect::<Vec<_>>();
        let mut out: Vec<String> = Vec::new();
        let mut started = false;
        // where the tool is, for turning an arc's centre into its radius
        let (mut at, mut plane) = ([0.0f64; 2], 17);
        for line in text.lines() {
            if line == "%" {
                out.push(line.to_string());
                continue;
            }
            // the words, and any remark after them
            let (code, remark) = match line.find('(') {
                Some(k) => (line[..k].trim(), line[k..].trim()),
                None => (line.trim(), ""),
            };
            let is_number = code.starts_with('O') && code[1..].chars().next().is_some_and(|c| c.is_ascii_digit());
            if !started && !code.is_empty() && !is_number {
                started = true;
                out.extend(block(&self.start));
            }
            if let Some(t) = code.strip_prefix('T').and_then(|r| r.strip_suffix(" M6")).filter(|t| !self.tool_change.trim().is_empty() && t.chars().all(|c| c.is_ascii_digit())) {
                out.extend(block(&self.tool_change.replace("{t}", t)));
                continue;
            }
            let mut words: Vec<String> = Vec::new();
            for w in code.split_whitespace() {
                match w {
                    "M8" => words.extend((!self.coolant_on.trim().is_empty()).then(|| self.coolant_on.trim().to_string())),
                    "M9" => words.extend((!self.coolant_off.trim().is_empty()).then(|| self.coolant_off.trim().to_string())),
                    "M30" => {
                        out.extend(block(&self.end));
                        words.push(if self.end_code.trim().is_empty() { "M30".into() } else { self.end_code.trim().to_string() });
                    }
                    _ => words.push(w.to_string()),
                }
            }
            // ---- arcs by radius -------------------------------------------------------------
            let value = |words: &[String], letter: char| words.iter().find(|w| w.starts_with(letter) && w[1..].parse::<f64>().is_ok()).and_then(|w| w[1..].parse::<f64>().ok());
            for w in &words {
                match w.as_str() {
                    "G17" => plane = 17,
                    "G18" => plane = 18,
                    "G19" => plane = 19,
                    _ => {}
                }
            }
            let to = [value(&words, 'X').unwrap_or(at[0]), value(&words, 'Y').unwrap_or(at[1])];
            let arc = words.iter().find(|w| *w == "G2" || *w == "G3").cloned();
            if let (true, 17, Some(g), Some(i), Some(j)) = (self.arcs_as_r, plane, arc, value(&words, 'I').or(Some(0.0)).filter(|_| words.iter().any(|w| w.starts_with('I') || w.starts_with('J'))), value(&words, 'J').or(Some(0.0))) {
                let centre = [at[0] + i, at[1] + j];
                let round = i.hypot(j);
                // (a full circle has no one radius that says which: it keeps its centre)
                if (to[0] - at[0]).hypot(to[1] - at[1]) > 1e-6 && round > 1e-9 {
                    let (a0, a1) = ((at[1] - centre[1]).atan2(at[0] - centre[0]), (to[1] - centre[1]).atan2(to[0] - centre[0]));
                    let swept = if g == "G3" { (a1 - a0).rem_euclid(std::f64::consts::TAU) } else { (a0 - a1).rem_euclid(std::f64::consts::TAU) };
                    // more than half way round is said with a negative radius
                    let r = if swept > std::f64::consts::PI + 1e-9 { -round } else { round };
                    let place = words.iter().position(|w| w.starts_with('I') || w.starts_with('J')).unwrap_or(words.len());
                    words.retain(|w| !(w.starts_with('I') || w.starts_with('J')));
                    words.insert(place.min(words.len()), format!("R{}", super::num(r)));
                }
            }
            at = to;
            // ---- how each word is written ---------------------------------------------------
            for w in words.iter_mut() {
                let (letter, rest) = w.split_at(w.chars().next().map_or(0, |c| c.len_utf8()));
                if "XYZIJKRABCFQUVW".contains(letter) && !letter.is_empty() {
                    if let Ok(v) = rest.parse::<f64>() {
                        *w = format!("{letter}{}", self.number(v));
                    }
                } else if self.two_digit && (letter == "G" || letter == "M") && rest.len() == 1 && rest.chars().all(|c| c.is_ascii_digit()) {
                    *w = format!("{letter}0{rest}");
                }
            }
            let mut done = words.join(if self.no_spaces { "" } else { " " });
            if !remark.is_empty() {
                let remark = if self.semicolons { format!("; {}", remark.trim_matches(|c| c == '(' || c == ')').trim()) } else { remark.to_string() };
                done = if done.is_empty() { remark } else { format!("{done} {remark}") };
            }
            if done.is_empty() {
                continue;
            }
            for (find, with) in self.replace.iter().filter(|r| !r.0.is_empty()) {
                done = done.replace(find.as_str(), with);
            }
            out.push(done);
        }
        let mut text = out.join("\n");
        text.push('\n');
        text
    }
}

pub fn finish(text: &str, job: &Job) -> String {
    let cfg = job.post;
    let mut out: Vec<String> = Vec::new();
    let lines: Vec<&str> = text.lines().collect();
    let mut k = 0;
    let mut ended = false;
    while k < lines.len() {
        let line = lines[k];
        k += 1;
        if line == "%" {
            if cfg.program_number {
                out.push(line.to_string());
            }
            continue;
        }
        if line == "M30" {
            ended = true;
        }
        if line.starts_with('O') && line[1..].chars().next().is_some_and(|c| c.is_ascii_digit()) {
            if cfg.program_number || ended {
                // (a sub-program after the end keeps its number whatever the main program does: it is called by it)
                out.push(line.to_string());
            } else if cfg.comments {
                // the program's number and name, as a remark
                let (number, name) = line.split_once(' ').unwrap_or((line, ""));
                out.push(format!("( PROGRAM {} {} )", &number[1..], name.trim_matches(|c| c == '(' || c == ')')).replace("  ", " "));
            }
            continue;
        }
        if line.starts_with('(') {
            if cfg.comments {
                out.push(line.to_string());
            }
            continue;
        }
        // ---- the next tool called up, to be made ready while this one cuts ----
        if let Some(tool) = line.strip_prefix('T').and_then(|r| r.strip_suffix(" M6")).filter(|t| cfg.tool_changer && cfg.next_tool && t.chars().all(|c| c.is_ascii_digit())) {
            let changes = |l: &&str| l.strip_prefix('T').and_then(|r| r.strip_suffix(" M6")).filter(|t| t.chars().all(|c| c.is_ascii_digit()) && *t != tool).map(str::to_string);
            // the next change to another tool; after the last, the first tool of the program, ready for the next part
            let next = lines[k..].iter().find_map(changes).or_else(|| lines[..k - 1].iter().find_map(changes));
            out.push(line.to_string());
            if let Some(n) = next {
                out.push(if cfg.comments { format!("T{} ( NEXT TOOL, MADE READY )", n) } else { format!("T{}", n) });
            }
            continue;
        }
        if let Some(tool) = line.strip_prefix('T').and_then(|r| r.strip_suffix(" M6")).filter(|_| !cfg.tool_changer) {
            // no changer: stop the spindle and wait for the tool to be changed by hand
            out.push("M5".to_string());
            out.push(if cfg.comments { format!("M0 ( CHANGE TO TOOL {} )", tool) } else { "M0".to_string() });
            continue;
        }
        if line.starts_with("G43 H") && !cfg.length_offset {
            // just the move to the clearance height, and the coolant if it was called here
            let z = line.split_whitespace().find(|w| w.starts_with('Z')).unwrap_or("Z0.");
            out.push(format!("G0 {}", z));
            if line.ends_with(" M8") {
                out.push("M8".to_string());
            }
            continue;
        }
        if line == "G91 G28 Z0." && cfg.home != Home::G28 {
            if cfg.home == Home::G53 {
                out.push("G53 G0 Z0.".to_string());
            }
            // the G90 that followed put absolute moves back: not needed now
            if lines.get(k) == Some(&"G90") {
                k += 1;
            }
            continue;
        }
        out.push(line.to_string());
    }
    let mut text = out.join("\n");
    text.push('\n');
    if cfg.inch {
        text = crate::gcode::transform::convert_units(&text, false, false);
    }
    // what the user has written into the post themselves
    text = job.post_edit.apply(&text);
    if cfg.line_numbers {
        text = crate::gcode::transform::renumber(&text, job.post_edit.n_start.max(1) as _, job.post_edit.n_step.max(1) as _);
    }
    text
}

// ---- the setup sheet ------------------------------------------------------------------------

fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;")
}

fn minutes(seconds: f64) -> String {
    let s = seconds.round() as u64;
    if s >= 3600 {
        format!("{} h {:02} min", s / 3600, (s % 3600) / 60)
    } else if s >= 60 {
        format!("{} min {:02} s", s / 60, s % 60)
    } else {
        format!("{} s", s)
    }
}

/// How many lines of program there are, not counting the % at each end.
pub fn finish_lines(text: &str) -> usize {
    text.lines().filter(|l| !l.trim().is_empty() && l.trim() != "%").count()
}

const SHEET_STYLE: &str = "<style>\nbody{font:14px/1.45 system-ui,Segoe UI,Helvetica,Arial,sans-serif;color:#1c2330;max-width:900px;margin:28px auto;padding:0 20px}\nh1{font-size:24px;margin:0 0 2px}h2{font-size:18px;margin:30px 0 8px;padding-bottom:4px;border-bottom:2px solid #1c2330}h3{font-size:14px;margin:18px 0 6px;text-transform:uppercase;letter-spacing:.05em;color:#56617a}\n.sub{color:#56617a;margin:0 0 6px}\ntable{border-collapse:collapse;width:100%;margin:4px 0 10px}th,td{text-align:left;padding:5px 9px;border-bottom:1px solid #d5dae3;vertical-align:top}th{font-weight:600;color:#56617a;font-size:12px;text-transform:uppercase;letter-spacing:.04em}\ntd.n,th.n{text-align:right;font-variant-numeric:tabular-nums}\ntable.tools{font-size:12.5px}table.tools th,table.tools td{padding:4px 6px}\n.facts{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:6px 22px;margin:6px 0 10px}.facts div{border-left:3px solid #c3cad8;padding-left:9px}.facts b{display:block;font-size:12px;color:#56617a;font-weight:600;text-transform:uppercase;letter-spacing:.04em}\n.warn{background:#fff4e0;border-left:4px solid #e08a1e;padding:7px 11px;margin:6px 0}\nsvg{max-width:100%;height:auto;border:1px solid #d5dae3;border-radius:4px;background:#fafbfd;margin:4px 0 8px}\n.sw{display:inline-block;width:11px;height:11px;border-radius:2px;margin-right:6px;vertical-align:-1px}\n@media print{body{margin:0;max-width:none}h2{break-after:avoid}table,svg{break-inside:avoid}.setup{break-before:page}.setup:first-of-type{break-before:auto}}\n</style></head><body>\n";

/// The setup sheet of a wire EDM job: the stock and the wire, the offsets to put in the
/// control, a picture from above with every start hole and tab, and the cuts in order.
fn wire_sheet(job: &Job) -> String {
    use crate::cam::wire;
    use crate::cam::Side;
    use crate::gcode::interp::MoveKind;
    let Some(w) = &job.wire else { return String::new() };
    let posted = post(job);
    // timed on the program as the post writes it, where each cut's lines are known
    let mut bare = job.clone();
    bare.post_edit = Default::default();
    let timed = post(&bare);
    let mut analysis = crate::gcode::analyze(&timed.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    crate::gcode::timing::apply(&mut analysis, &job.motion());
    let total = timed.text.lines().count();
    let theirs: usize = timed.summary.iter().flatten().map(|s| s.1).sum();
    let mut at = total.saturating_sub(2 + theirs);
    let mut range: Vec<Option<(usize, usize)>> = Vec::new();
    for s in &timed.summary {
        range.push(s.map(|(_, n)| {
            let r = (at, at + n);
            at += n;
            r
        }));
    }
    let time_of = |index: usize| -> f64 { range.get(index).copied().flatten().map_or(0.0, |(a, b)| analysis.segments.iter().filter(|g| g.line >= a && g.line < b && g.kind != MoveKind::Rapid).map(|g| g.time).sum()) };
    let ops: Vec<(usize, &Op)> = job.ops.iter().enumerate().filter(|(_, o)| o.enabled && o.kind == OpKind::Contour).collect();
    let mm = |v: f64| num(v).trim_end_matches('.').to_string();
    let mut h = String::new();
    h.push_str("<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\">\n");
    h.push_str(&format!("<title>Setup sheet - {}</title>\n", esc(&job.name)));
    h.push_str(SHEET_STYLE);
    h.push_str(&format!("<h1>{}</h1>\n<p class=\"sub\">Wire EDM setup sheet &middot; made with BiCAM</p>\n", esc(&job.name)));
    h.push_str(&format!("<div class=\"setup\">\n<h2>Wire cutting &middot; program O{:04}</h2>\n", job.program));
    let (slo, shi) = job.stock_box.unwrap_or(([0.0; 3], [0.0; 3]));
    let material = MATERIALS.get(job.material).map_or("not given", |m| m.name);
    let cuts: Vec<(usize, &Op, Vec<wire::Cut>)> = ops.iter().map(|(i, o)| (*i, *o, wire::planned(o, job))).collect();
    let threadings = posted.text.lines().filter(|l| l.trim() == w.thread.trim()).count();
    let stops = posted.text.lines().filter(|l| l.contains("SECURE THE SLUG")).count();
    let cut_len: f64 = posted.summary.iter().flatten().map(|s| s.0).sum();
    h.push_str("<div class=\"facts\">\n");
    let fact = |h: &mut String, name: &str, value: String| h.push_str(&format!("<div><b>{}</b>{}</div>\n", name, value));
    fact(&mut h, "Stock", format!("{:.1} &times; {:.1} mm, {:.1} mm thick", shi[0] - slo[0], shi[1] - slo[1], shi[2] - slo[2]));
    fact(&mut h, "Material", material.to_string());
    fact(&mut h, "Wire", format!("{} mm, spark gap {} mm a side", mm(w.wire_dia), mm(w.gap)));
    fact(&mut h, "Work offset", format!("G{}", job.wcs));
    fact(&mut h, "X0 Y0", job.placement.origin.name().to_string());
    fact(&mut h, "Thread / cut the wire", format!("{} / {}", esc(w.thread.trim()), esc(w.cut.trim())));
    fact(&mut h, "Wire threaded", format!("{} time{}", threadings, if threadings == 1 { "" } else { "s" }));
    fact(&mut h, "Stops to secure a slug", stops.to_string());
    fact(&mut h, "Length of cut", if cut_len >= 1000.0 { format!("{:.2} m, all passes", cut_len / 1000.0) } else { format!("{:.0} mm, all passes", cut_len) });
    fact(&mut h, "Time at the feeds written", minutes(analysis.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| s.time).sum()));
    fact(&mut h, "Program lines", finish_lines(&posted.text).to_string());
    h.push_str("</div>\n<p class=\"sub\">The time is what the feeds in the program would give. On most machines they are a limit and the generator sets the real speed, so take it as the least it can be.</p>\n");
    // ---- the offsets to put in the control --------------------------------------------------
    let mut table: Vec<(u32, f64, u32, u32)> = Vec::new();
    for (_, o, _) in &cuts {
        if o.side == Side::On {
            continue;
        }
        let passes = o.wire_passes.clamp(1, 9);
        for k in 1..=passes {
            if !table.iter().any(|t| t.0 == w.first_offset + k - 1) {
                table.push((w.first_offset + k - 1, w.offset(k, passes, o.wire_skim), k, passes));
            }
        }
    }
    if !table.is_empty() {
        h.push_str("<h3>Offsets to set</h3>\n<table><tr><th>Offset</th><th class=\"n\">Value</th><th>Used for</th><th>Set</th></tr>\n");
        for (d, v, k, passes) in &table {
            h.push_str(&format!("<tr><td>D{}</td><td class=\"n\">{:.3} mm</td><td>{}</td><td style=\"min-width:60px\"></td></tr>\n", d, v, if *k == 1 { if *passes == 1 { "the only pass".to_string() } else { "the rough cut".to_string() } } else { format!("skim {}", k - 1) }));
        }
        h.push_str("</table>\n");
    }
    // ---- a picture from above: stock, outlines, start holes, tabs, and where zero is ---------
    if job.stock_box.is_some() {
        let mut lo = [slo[0].min(0.0), slo[1].min(0.0)];
        let mut hi = [shi[0].max(0.0), shi[1].max(0.0)];
        for c in cuts.iter().flat_map(|c| c.2.iter()) {
            lo = [lo[0].min(c.thread[0]), lo[1].min(c.thread[1])];
            hi = [hi[0].max(c.thread[0]), hi[1].max(c.thread[1])];
        }
        let pad = ((hi[0] - lo[0]).max(hi[1] - lo[1]) * 0.06).max(2.0);
        let (wd, d) = (hi[0] - lo[0] + 2.0 * pad, hi[1] - lo[1] + 2.0 * pad);
        let scale = 640.0 / wd.max(1e-6);
        let x = |v: f64| (v - lo[0] + pad) * scale;
        let y = |v: f64| (hi[1] + pad - v) * scale;
        let line = |pts: &[[f64; 2]]| pts.iter().map(|p| format!("{:.1},{:.1}", x(p[0]), y(p[1]))).collect::<Vec<_>>().join(" ");
        h.push_str(&format!("<svg viewBox=\"0 0 {:.0} {:.0}\" width=\"640\" role=\"img\" aria-label=\"The job seen from above\">\n", wd * scale, d * scale));
        h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#e6eaf1\" stroke=\"#8b96ab\"/>\n", x(slo[0]), y(shi[1]), (shi[0] - slo[0]) * scale, (shi[1] - slo[1]) * scale));
        let mut n = 0;
        for (_, _, list) in &cuts {
            n += 1;
            for c in list {
                // the top outline of a 4-axis cut, faintly; then the cut itself, its tab, and the way in
                if let Some((_, up)) = &c.ring {
                    h.push_str(&format!("<polygon points=\"{}\" fill=\"none\" stroke=\"#8b96ab\" stroke-dasharray=\"5 3\"/>\n", line(up)));
                }
                h.push_str(&format!("<polyline points=\"{}\" fill=\"none\" stroke=\"#1c2330\" stroke-width=\"1.4\"/>\n", line(&c.main)));
                if !c.tab.is_empty() {
                    h.push_str(&format!("<polyline points=\"{}\" fill=\"none\" stroke=\"#c8791a\" stroke-width=\"4\"/>\n", line(&c.tab)));
                }
                h.push_str(&format!("<polyline points=\"{}\" fill=\"none\" stroke=\"#1c2330\" stroke-width=\"1\" stroke-dasharray=\"3 3\"/>\n", line(&[c.thread, c.main[0]])));
                let (tx, ty) = (x(c.thread[0]), y(c.thread[1]));
                h.push_str(&format!("<circle cx=\"{tx:.1}\" cy=\"{ty:.1}\" r=\"4.5\" fill=\"#fff\" stroke=\"#1c2330\" stroke-width=\"1.3\"/><text x=\"{:.1}\" y=\"{:.1}\" font-size=\"12\" fill=\"#1c2330\">{}</text>\n", tx + 7.0, ty - 6.0, n));
            }
        }
        let (ox, oy) = (x(0.0), y(0.0));
        h.push_str(&format!("<circle cx=\"{ox:.1}\" cy=\"{oy:.1}\" r=\"8\" fill=\"#fff\" stroke=\"#c22\" stroke-width=\"1.5\"/><path d=\"M{ox:.1} {oy:.1} h8 a8 8 0 0 0 -8 -8 z M{ox:.1} {oy:.1} h-8 a8 8 0 0 0 8 8 z\" fill=\"#c22\"/>\n"));
        h.push_str("</svg>\n<p class=\"sub\"><span class=\"sw\" style=\"background:#e6eaf1;border:1px solid #8b96ab\"></span>stock &nbsp; <span class=\"sw\" style=\"background:#fff;border:1px solid #1c2330;border-radius:50%\"></span>where the wire is threaded, numbered as the cuts below &nbsp; <span class=\"sw\" style=\"background:#c8791a\"></span>tab &nbsp; <span class=\"sw\" style=\"background:#c22\"></span>X0 Y0</p>\n");
    }
    // ---- the cuts, in the order they are made --------------------------------------------------
    h.push_str("<h3>Cuts</h3>\n<table><tr><th class=\"n\">#</th><th>Cut</th><th>Keeps</th><th>Thread the wire at</th><th>Passes</th><th>Tab</th><th>Wall</th><th class=\"n\">Length</th><th class=\"n\">Time</th></tr>\n");
    for (n, (index, o, list)) in cuts.iter().enumerate() {
        let made = posted.summary.get(*index).copied().flatten();
        let starts = if list.is_empty() { "&ndash;".to_string() } else { list.iter().map(|c| format!("X{} Y{}", mm(c.thread[0]), mm(c.thread[1]))).collect::<Vec<_>>().join("<br>") };
        let passes = if o.side == Side::On { 1 } else { o.wire_passes.clamp(1, 9) };
        let wall = if o.side == Side::On {
            "on the line".to_string()
        } else if o.wire_four {
            "4-axis: top differs from bottom".to_string()
        } else if o.wire_taper > 0.0 {
            let wider_up = (o.side == Side::Inside) != o.wire_lean_scrap;
            format!("{}&deg; a side, wider at the {}", mm(o.wire_taper), if wider_up { "top" } else { "bottom" })
        } else {
            "upright".to_string()
        };
        h.push_str(&format!(
            "<tr><td class=\"n\">{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td></tr>\n",
            n + 1,
            esc(&o.name),
            match o.side { Side::Outside => "the inside (a punch)", Side::Inside => "the outside (a die)", Side::On => "&ndash;" },
            starts,
            if passes == 1 { "1".to_string() } else { format!("{} (D{} to D{})", passes, w.first_offset, w.first_offset + passes - 1) },
            if o.wire_nocore && o.side == Side::Inside && !o.wire_four { "no-core: nothing drops".to_string() } else if o.wire_tab > 0.0 && o.side != Side::On { format!("{} mm, then stop", mm(o.wire_tab)) } else { "none: drops free".to_string() },
            wall,
            made.map_or("nothing to cut".to_string(), |(len, _)| format!("{:.0} mm", len)),
            if made.is_some() { minutes(time_of(*index)) } else { "&ndash;".to_string() }
        ));
    }
    h.push_str("</table>\n");
    let left_out = job.ops.iter().filter(|o| o.enabled && o.kind != OpKind::Contour).count();
    if left_out > 0 {
        h.push_str(&format!("<div class=\"warn\">{} milling toolpath{} in the job {} left out of the wire program.</div>\n", left_out, if left_out == 1 { "" } else { "s" }, if left_out == 1 { "is" } else { "are" }));
    }
    for note in &posted.notes {
        h.push_str(&format!("<div class=\"warn\">{}</div>\n", esc(note)));
    }
    h.push_str("<p class=\"sub\">Generator settings (power, pulse, wire tension and speed, flushing) are not in the program: set them at the machine for this material and thickness.</p>\n");
    h.push_str("<table><tr><th>Set up by</th><th>Checked by</th><th>Date</th><th>First part passed</th></tr>\n<tr><td style=\"height:34px\"></td><td></td><td></td><td></td></tr></table>\n");
    h.push_str("</div>\n</body></html>\n");
    h
}

/// The setup sheet of a turning job: the bar and how it is held, a picture of
/// the part in the chuck, the turret stations to load and the toolpaths in order.
#[cfg(test)]
pub fn esc_for_tests(s: &str) -> String {
    esc(s)
}

/// How long each enabled lathe toolpath that cuts takes, in order: for tests.
#[cfg(test)]
pub fn lathe_times(job: &Job) -> Vec<f64> {
    let html = lathe_sheet(job);
    // read back from the sheet's own hidden list
    html.split("<!--times ").nth(1).and_then(|t| t.split("-->").next()).map(|t| t.split_whitespace().filter_map(|v| v.parse().ok()).collect()).unwrap_or_default()
}

fn lathe_sheet(job: &Job) -> String {
    use crate::cam::turn::{NoseComp, TurnKind};
    use crate::gcode::interp::MoveKind;
    let Some(turn) = &job.turn else { return String::new() };
    let posted = post(job);
    // timed on the program as the post writes it, where each toolpath's lines are known
    let mut bare = job.clone();
    bare.post_edit = Default::default();
    // (a sliding headstock's toolpaths take their turns at each stretch of the part, the bar may be re-gripped between
    // them and the program may be in two channels: there each toolpath's lines are told by the remark that heads them)
    if turn.swiss.on {
        bare.post.info = true;
    }
    let timed = post(&bare);
    let mut analysis = crate::gcode::analyze(&timed.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
    crate::gcode::timing::apply(&mut analysis, &job.motion());
    // the toolpaths' lines follow one another, between the program's head and its four closing lines
    let total = timed.text.lines().count();
    let theirs: usize = timed.summary.iter().flatten().map(|s| s.1).sum();
    let mut at = total.saturating_sub(4 + theirs);
    let mut range: Vec<Option<(usize, usize)>> = Vec::new();
    for s in &timed.summary {
        range.push(s.map(|(_, n)| {
            let r = (at, at + n);
            at += n;
            r
        }));
    }
    let mut ranges: Vec<Vec<(usize, usize)>> = range.iter().map(|r| r.iter().copied().collect()).collect();
    if turn.swiss.on {
        ranges = vec![Vec::new(); turn.ops.len()];
        let mut open: Option<(usize, usize)> = None;
        for (n, l) in timed.text.lines().enumerate() {
            let head = l.strip_prefix("( TOOLPATH ").and_then(|r| r.split(':').next()).and_then(|k| k.trim().parse::<usize>().ok());
            // (a toolpath's lines end where the next begins, where the bar is re-gripped, and where a channel ends)
            if head.is_some() || l.starts_with("( RE-GRIP THE BAR") || matches!(l.trim(), "M99" | "M30") || (!turn.ch2_head.trim().is_empty() && l.trim() == turn.ch2_head.trim()) {
                if let Some((i, from)) = open.take() {
                    ranges[i].push((from, n));
                }
            }
            if let Some(k) = head.filter(|k| *k >= 1 && *k <= turn.ops.len()) {
                open = Some((k - 1, n));
            }
        }
        if let Some((i, from)) = open {
            ranges[i].push((from, total));
        }
    }
    let time_of = |index: usize, cutting: bool| -> f64 {
        ranges.get(index).map_or(0.0, |all| all.iter().map(|(a, b)| analysis.segments.iter().filter(|g| g.line >= *a && g.line < *b && (!cutting || g.kind != MoveKind::Rapid)).map(|g| g.time).sum::<f64>()).sum())
    };
    let ops: Vec<(usize, &crate::cam::turn::TurnOp)> = turn.ops.iter().enumerate().filter(|(_, o)| o.enabled).collect();
    let cuts: Vec<&(usize, &crate::cam::turn::TurnOp)> = ops.iter().filter(|(_, o)| !o.kind.is_support()).collect();
    let mut h = String::new();
    h.push_str("<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\">\n");
    h.push_str(&format!("<title>Setup sheet - {}</title>\n", esc(&job.name)));
    h.push_str(SHEET_STYLE);
    h.push_str(&format!("<h1>{}</h1>\n<p class=\"sub\">Lathe setup sheet &middot; made with BiCAM</p>\n", esc(&job.name)));
    h.push_str(&format!("<div class=\"setup\">\n<h2>Turning &middot; program O{:04}</h2>\n", job.program));
    let bar = turn.bar_radius() * 2.0;
    let length = turn.length();
    let parted = ops.iter().find(|(_, o)| o.kind == TurnKind::PartOff).map(|(_, o)| o.width.max(0.0));
    let sub = turn.hands_over();
    // how far the bar has to stand out of the jaws: the part, what is faced off each end, and the parting blade
    let out = turn.least_out();
    let tail = ops.iter().any(|(_, o)| o.kind == TurnKind::TailIn);
    let steady = ops.iter().filter(|(_, o)| o.kind == TurnKind::SteadyOn).map(|(_, o)| (o.at_z.min(0.0), o.width.max(1.0))).next_back();
    let live = cuts.iter().any(|(_, o)| o.kind.is_live());
    let y_axis = cuts.iter().any(|(_, o)| o.kind.is_live() && (o.y_off.abs() > 1e-9 || o.trochoidal || matches!(o.kind, TurnKind::SidePocket | TurnKind::SideFlat) || (o.kind == TurnKind::Keyway && o.slot > 1e-9)));
    let material = MATERIALS.get(job.material).map_or("not given", |m| m.name);
    h.push_str("<div class=\"facts\">\n");
    let fact = |h: &mut String, name: &str, value: String| h.push_str(&format!("<div><b>{}</b>{}</div>\n", name, value));
    fact(&mut h, "Bar", format!("{} mm dia", num(bar).trim_end_matches('.')));
    fact(&mut h, "Material", material.to_string());
    fact(&mut h, "Part length", format!("{:.1} mm", length));
    fact(&mut h, "Bar out of the jaws", if turn.machine.on { format!("{:.1} mm (at least {:.1} mm)", turn.stick_out(), out) } else { format!("at least {:.1} mm, plus room for the tools to clear the chuck", out) });
    // the picture shows the bar as far out as the machine is set to have it
    let out = if turn.machine.on { turn.stick_out().max(1.0) } else { out };
    fact(&mut h, "Z0", "The finished front face".to_string());
    fact(&mut h, "X0", "The centre line (X is in diameters)".to_string());
    fact(&mut h, "To face off the front", format!("{:.1} mm", turn.face_stock.max(0.0)));
    fact(&mut h, "Fastest spindle speed", format!("{:.0} rpm (G50)", turn.max_rpm.max(10.0)));
    fact(&mut h, "Coolant", if turn.coolant { "On".into() } else { "Off".into() });
    fact(&mut h, "Run time", format!("{}{}", minutes(analysis.stats.time), if job.motion().on { " (with acceleration)" } else { "" }));
    let cutting: f64 = analysis.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| s.time).sum();
    fact(&mut h, "Of which cutting", minutes(cutting));
    fact(&mut h, "Program lines", finish_lines(&posted.text).to_string());
    let mut needs = Vec::new();
    if tail {
        needs.push(format!("tailstock ({})", if turn.tail_in.trim().is_empty() { "brought up by hand".to_string() } else { esc(turn.tail_in.trim()) }));
    }
    if steady.is_some() {
        needs.push(format!("steady ({})", if turn.steady_on.trim().is_empty() { "fitted by hand".to_string() } else { esc(turn.steady_on.trim()) }));
    }
    if live {
        needs.push(if y_axis { "driven tools, C axis and Y axis".to_string() } else { "driven tools and C axis".to_string() });
    }
    if sub {
        needs.push("sub-spindle".to_string());
    }
    if ops.iter().any(|(_, o)| o.kind == TurnKind::BarFeed) {
        needs.push("bar feed".to_string());
    }
    if turn.swiss.on {
        needs.insert(0, if turn.swiss.bushing { "sliding headstock with its guide bushing".to_string() } else { "sliding headstock, guide bushing left out".to_string() });
        // (what the program asks of it beyond that: a new hold of the bar part of the way, and a second channel)
        let holds = posted.text.lines().filter(|l| l.starts_with("( RE-GRIP THE BAR")).count();
        if holds > 0 {
            needs.push(format!("the bar re-gripped {} ({} holds it still while the collet is open)", if holds == 1 { "once".to_string() } else { format!("{holds} times") }, if turn.regrip_hold.trim().is_empty() { "only the guide bushing".to_string() } else { esc(turn.regrip_hold.trim()) }));
        }
        if turn.swiss.channels && turn.hands_over() {
            needs.push("two channels, the sub-spindle's work in the second".to_string());
        }
    }
    if ops.iter().any(|(_, o)| o.kind == TurnKind::CatcherOut) {
        needs.push("parts catcher".to_string());
    }
    fact(&mut h, "The machine needs", if needs.is_empty() { "A two-axis lathe".to_string() } else { needs.join(", ") });
    h.push_str("</div>\n");
    // ---- a picture from the side: jaws, bar, part, and where zero is -------------------------
    if length > 0.0 {
        let r = bar / 2.0;
        let grip = (0.35 * length).clamp(8.0, 40.0);
        let back = -(out + grip);
        let lo = [back - 6.0, -(r + 14.0)];
        let hi = [turn.face_stock.max(0.0) + if tail { 34.0 } else { 10.0 }, r + 14.0];
        let scale = 640.0 / (hi[0] - lo[0]).max(1e-6);
        let x = |z: f64| (z - lo[0]) * scale;
        let y = |v: f64| (hi[1] - v) * scale;
        h.push_str(&format!("<svg viewBox=\"0 0 640 {:.0}\" width=\"640\" role=\"img\" aria-label=\"The part in the chuck, seen from the side\">\n", (hi[1] - lo[1]) * scale));
        // the bar, as it starts
        h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#e6eaf1\" stroke=\"#8b96ab\"/>\n", x(back), y(r), (turn.face_stock.max(0.0) - back) * scale, bar * scale));
        // the part inside it, both sides of the centre line
        let outline = turn.outline();
        let mut pts: Vec<String> = outline.iter().map(|p| format!("{:.1},{:.1}", x(p[0]), y(p[1]))).collect();
        pts.extend(outline.iter().rev().map(|p| format!("{:.1},{:.1}", x(p[0]), y(-p[1]))));
        h.push_str(&format!("<polygon points=\"{}\" fill=\"#fff\" stroke=\"#1c2330\" stroke-width=\"1.3\"/>\n", pts.join(" ")));
        let bore = turn.bore_outline();
        for side in [1.0, -1.0] {
            let pts: Vec<String> = bore.iter().filter(|p| p[1] > 0.0).map(|p| format!("{:.1},{:.1}", x(p[0]), y(side * p[1]))).collect();
            if pts.len() >= 2 {
                h.push_str(&format!("<polyline points=\"{}\" fill=\"none\" stroke=\"#1c2330\" stroke-width=\"1\" stroke-dasharray=\"5 3\"/>\n", pts.join(" ")));
            }
        }
        // the jaws
        for side in [1.0, -1.0] {
            let (a, b) = (side * r, side * (r + 12.0));
            h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#f3b56a\" fill-opacity=\".55\" stroke=\"#c8791a\"/>\n", x(back - 4.0), y(a.max(b)), (grip + 4.0) * scale, 12.0 * scale));
        }
        // the centre line
        h.push_str(&format!("<line x1=\"0\" y1=\"{0:.1}\" x2=\"640\" y2=\"{0:.1}\" stroke=\"#8b96ab\" stroke-dasharray=\"14 4 3 4\"/>\n", y(0.0)));
        if let Some(w) = parted {
            h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#c22\" fill-opacity=\".25\" stroke=\"#c22\"/>\n", x(-length - w), y(r), w * scale, bar * scale));
        }
        if let Some((z, w)) = steady {
            for side in [1.0, -1.0] {
                h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#7fb08a\" fill-opacity=\".6\" stroke=\"#3d7a4c\"/>\n", x(z - w / 2.0), y(if side > 0.0 { r + 10.0 } else { -r }), w * scale, 10.0 * scale));
            }
        }
        if tail {
            let tip = turn.face_stock.max(0.0);
            h.push_str(&format!("<polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#7fb08a\" fill-opacity=\".6\" stroke=\"#3d7a4c\"/>\n", x(tip - 3.0), y(0.0), x(tip + 8.0), y(6.0), x(tip + 34.0), y(6.0), x(tip + 34.0), y(-6.0), x(tip + 8.0), y(-6.0)));
        }
        // zero: a quartered circle on the finished face
        let (ox, oy) = (x(0.0), y(0.0));
        h.push_str(&format!("<circle cx=\"{ox:.1}\" cy=\"{oy:.1}\" r=\"8\" fill=\"#fff\" stroke=\"#c22\" stroke-width=\"1.5\"/><path d=\"M{ox:.1} {oy:.1} h8 a8 8 0 0 0 -8 -8 z M{ox:.1} {oy:.1} h-8 a8 8 0 0 0 8 8 z\" fill=\"#c22\"/>\n"));
        h.push_str("</svg>\n");
        let mut key = vec!["<span class=\"sw\" style=\"background:#e6eaf1;border:1px solid #8b96ab\"></span>bar".to_string(), "<span class=\"sw\" style=\"background:#fff;border:1px solid #1c2330\"></span>finished part".to_string(), "<span class=\"sw\" style=\"background:#f3b56a\"></span>chuck jaws (not to scale)".to_string(), "<span class=\"sw\" style=\"background:#c22\"></span>Z0".to_string()];
        if parted.is_some() {
            key.push("<span class=\"sw\" style=\"background:#e9b3b3;border:1px solid #c22\"></span>parting cut".to_string());
        }
        if tail || steady.is_some() {
            key.push("<span class=\"sw\" style=\"background:#7fb08a\"></span>tailstock / steady".to_string());
        }
        h.push_str(&format!("<p class=\"sub\">{}</p>\n", key.join(" &nbsp; ")));
    }
    // ---- the turret ------------------------------------------------------------------------------
    let mut tools: Vec<u32> = Vec::new();
    for (_, o) in &cuts {
        if !tools.contains(&o.tool) {
            tools.push(o.tool);
        }
    }
    // some tool has a life given, its own or the job's
    let counted = tools.iter().any(|t| job.life_of(*t) > 0.0);
    h.push_str(&format!(
        "<h3>Turret</h3>\n<table class=\"tools\"><tr><th>Station</th><th>Tool</th><th>Works</th><th>Size</th><th>Offset</th><th class=\"n\">Cutting time</th>{}<th>Used by</th></tr>\n",
        if counted { "<th class=\"n\">Tool life</th><th class=\"n\">Life used</th>" } else { "" }
    ));
    let mut worn: Vec<u32> = Vec::new();
    let mut clash: Vec<u32> = Vec::new();
    for t in &tools {
        let used: Vec<&&(usize, &crate::cam::turn::TurnOp)> = cuts.iter().filter(|(_, o)| o.tool == *t).collect();
        let first = used[0].1;
        if used.iter().any(|(_, o)| o.tool_name != first.tool_name) {
            clash.push(*t);
        }
        let works = if first.kind == TurnKind::Probe {
            "Probe"
        } else if first.kind.is_live() {
            "Driven tool"
        } else if matches!(first.kind, TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream) {
            "On centre"
        } else if TurnKind::INSIDE.contains(&first.kind) || first.kind == TurnKind::GrooveIn {
            "Inside"
        } else if first.kind == TurnKind::GrooveFace {
            "On the face"
        } else {
            "Outside"
        };
        let mm = |v: f64| num(v).trim_end_matches('.').to_string();
        let size = match first.kind {
            TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream => format!("{} mm dia", mm(first.width)),
            TurnKind::Groove | TurnKind::GrooveIn | TurnKind::GrooveFace | TurnKind::PartOff => format!("{} mm wide", mm(first.width)),
            TurnKind::Thread | TurnKind::ThreadIn => format!("{} mm pitch", mm(first.pitch)),
            TurnKind::Knurl => "&ndash;".to_string(),
            TurnKind::Probe => format!("{} mm ball", mm(first.width)),
            k if k.is_live() => format!("{} mm dia", mm(first.width)),
            _ => format!("{} mm nose", mm(first.nose)),
        };
        let time: f64 = used.iter().map(|(i, _)| time_of(*i, true)).sum();
        let by_control = used.iter().any(|(_, o)| o.comp == NoseComp::Control && matches!(o.kind, TurnKind::Finish | TurnKind::BoreFinish));
        let life = job.life_of(*t) * 60.0;
        let life_cell = if !counted {
            String::new()
        } else if life <= 0.0 {
            "<td class=\"n\">not given</td><td class=\"n\">&ndash;</td>".to_string()
        } else {
            let share = time / life;
            if share >= 1.0 {
                worn.push(*t);
            }
            format!("<td class=\"n\">{}</td><td class=\"n\">{:.0}% &middot; {}</td>", minutes(life), share * 100.0, if share >= 1.0 { "under 1 part".to_string() } else if share > 1e-9 { format!("{} parts", (1.0 / share).floor() as u64) } else { "no wear".to_string() })
        };
        h.push_str(&format!(
            "<tr><td>T{:02}{:02}</td><td>{}</td><td>{}</td><td>{}</td><td>{}{}</td><td class=\"n\">{}</td>{}<td>{}</td></tr>\n",
            t,
            t,
            esc(&first.tool_name),
            works,
            size,
            t,
            if by_control { ", with its nose radius and tip direction (G41 / G42)" } else { "" },
            minutes(time),
            life_cell,
            used.iter().map(|(_, o)| esc(&o.name)).collect::<Vec<_>>().join(", ")
        ));
    }
    h.push_str("</table>\n");
    if counted {
        h.push_str("<p class=\"sub\">Tool life is minutes of cutting: each tool's own where it is given, the job's otherwise. Life used is for one part.</p>\n");
    }
    for t in &worn {
        h.push_str(&format!("<div class=\"warn\">T{t:02}{t:02} would be worn out before the part is done: it cuts for longer than the tool life given. Plan a change of insert part way, or a second tool.</div>\n"));
    }
    // ---- what the lathe has for each station, where its offsets have been read back -----------
    if !turn.measured.is_empty() {
        h.push_str("<h3>Offsets in the control</h3>\n<table class=\"tools\"><tr><th>What was read, held against the job</th></tr>\n");
        for (line, bad) in turn.measured_report() {
            h.push_str(&format!("<tr><td>{}{}</td></tr>\n", esc(&line), if bad { " &#9888;" } else { "" }));
        }
        h.push_str("</table>\n<p class=\"sub\">From the offsets file read into the job. A mark means something to put right before cutting.</p>\n");
    }
    for t in &clash {
        h.push_str(&format!("<div class=\"warn\">Station {t} is given to toolpaths with different tools. One station holds one tool: check the station numbers.</div>\n"));
    }
    // ---- everything the program does, in order ----------------------------------------------
    h.push_str("<h3>Toolpaths</h3>\n<table><tr><th class=\"n\">#</th><th>Toolpath</th><th>Spindle</th><th>Tool</th><th class=\"n\">Speed</th><th class=\"n\">Feed</th><th class=\"n\">Depth of cut</th><th class=\"n\">Cut length</th><th class=\"n\">Time</th></tr>\n");
    for (n, (index, o)) in ops.iter().enumerate() {
        let at = if turn.on_back(*index) { "Sub" } else { "Main" };
        if o.kind.is_support() {
            h.push_str(&format!("<tr><td class=\"n\">{}</td><td>{} <span class=\"sub\">({})</span></td><td>{}</td><td colspan=\"6\" class=\"sub\">{}</td></tr>\n", n + 1, esc(&o.name), o.kind.name(), at, if o.kind == TurnKind::ToolSet { if o.probe_tol > 0.0 { "the tools are checked on the tool setter here" } else { "the tools' offsets are set on the tool setter here" } } else { "how the part is held changes here" }));
            continue;
        }
        let made = posted.summary.get(*index).copied().flatten();
        let cut = made.map_or("nothing to cut".to_string(), |(mm, _)| if mm >= 1000.0 { format!("{:.2} m", mm / 1000.0) } else { format!("{:.0} mm", mm) });
        let fixed = matches!(o.kind, TurnKind::Drill | TurnKind::Centre | TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Tap | TurnKind::Ream | TurnKind::Knurl);
        let speed = if o.kind.is_live() || fixed { format!("{:.0} rpm", o.rpm) } else { format!("{:.0} m/min", o.speed) };
        let feed = if o.kind.is_live() {
            format!("{:.0} mm/min", o.feed_min)
        } else if matches!(o.kind, TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Tap) {
            format!("{} mm/rev", num(o.pitch * if o.kind == TurnKind::Tap { 1.0 } else { o.starts.max(1) as f64 }).trim_end_matches('.'))
        } else {
            format!("{} mm/rev", num(o.feed).trim_end_matches('.'))
        };
        let depth = match o.kind {
            TurnKind::Face | TurnKind::Rough | TurnKind::BoreRough => format!("{:.2}", o.cut_depth),
            TurnKind::Thread | TurnKind::ThreadIn => format!("{} passes", o.passes),
            TurnKind::Drill if o.peck > 0.0 => format!("{:.1} peck", o.peck),
            _ => "&ndash;".to_string(),
        };
        h.push_str(&format!(
            "<tr><td class=\"n\">{}</td><td>{} <span class=\"sub\">({})</span></td><td>{}</td><td>T{:02}{:02}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td></tr>\n",
            n + 1,
            esc(&o.name),
            o.kind.name(),
            at,
            o.tool,
            o.tool,
            speed,
            feed,
            depth,
            cut,
            if made.is_some() { minutes(time_of(*index, false)) } else { "&ndash;".to_string() }
        ));
    }
    h.push_str("</table>\n");
    h.push_str(&format!("<!--times {}-->\n", cuts.iter().map(|(i, _)| format!("{:.3}", time_of(*i, false))).collect::<Vec<_>>().join(" ")));
    for note in &posted.notes {
        h.push_str(&format!("<div class=\"warn\">{}</div>\n", esc(note)));
    }
    if let Some((lo, hi)) = analysis.stats.cut_bounds {
        h.push_str(&format!("<p class=\"sub\">The tools cut between Z{:.1} and Z{:.1}, out to X{:.1} (a diameter). Tool changes are made at the machine's home position (G28).</p>\n", lo[0], hi[0], hi[2] * 2.0));
    }
    h.push_str("<table><tr><th>Set up by</th><th>Checked by</th><th>Date</th><th>First part passed</th></tr>\n<tr><td style=\"height:34px\"></td><td></td><td></td><td></td></tr></table>\n");
    h.push_str("</div>\n</body></html>\n");
    h
}

/// Everything the person at the machine needs for a job, as one page of
/// HTML that prints: each setup with its stock, where zero is, what holds
/// the part, the tools to load and the toolpaths in order.
pub fn setup_sheet(job: &Job) -> String {
    if job.turn.is_some() {
        return lathe_sheet(job);
    }
    if job.wire.is_some() {
        return wire_sheet(job);
    }
    let mut job = job.clone();
    job.store_setup();
    let was = job.active;
    let mut h = String::new();
    h.push_str("<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\">\n");
    h.push_str(&format!("<title>Setup sheet - {}</title>\n", esc(&job.name)));
    h.push_str(SHEET_STYLE);
    h.push_str(&format!("<h1>{}</h1>\n<p class=\"sub\">Setup sheet &middot; {} setup{} &middot; made with BiCAM</p>\n", esc(&job.name), job.setups.len(), if job.setups.len() == 1 { "" } else { "s" }));
    // the stock, which every setup shares
    let material = MATERIALS.get(job.material).map_or("not given", |m| m.name);
    for index in 0..job.setups.len() {
        job.activate(index);
        let posted = post(&job);
        let mut analysis = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        crate::gcode::timing::apply(&mut analysis, &job.motion());
        h.push_str(&format!("<div class=\"setup\">\n<h2>{} &middot; program {}{}</h2>\n", esc(&job.setup_name), if job.post.program_number { "O" } else { "" }, job.program));
        let (slo, shi) = job.stock_box.unwrap_or(([0.0; 3], [0.0; 3]));
        let stock = if job.round_stock().is_some() {
            format!("Round bar {:.1} dia &times; {:.1} mm", shi[0] - slo[0], shi[2] - slo[2])
        } else {
            format!("{:.1} &times; {:.1} &times; {:.1} mm{}", shi[0] - slo[0], shi[1] - slo[1], shi[2] - slo[2], if job.stock.shape == StockShape::Round { " (bar on its side: as a block)" } else { "" })
        };
        h.push_str("<div class=\"facts\">\n");
        let fact = |h: &mut String, name: &str, value: String| h.push_str(&format!("<div><b>{}</b>{}</div>\n", name, value));
        fact(&mut h, "Stock", stock);
        fact(&mut h, "Material", material.to_string());
        let stations = job.stations_posted().0;
        let moved = job.stations_by == crate::cam::StationsBy::Moved;
        fact(&mut h, "Work offset", if stations.len() > 1 && !moved { format!("G{} to G{}, a station each", stations[0].0, stations[stations.len() - 1].0) } else { format!("G{}", job.wcs) });
        if stations.len() > 1 {
            fact(&mut h, "Parts in the program", format!("{}, {}", stations.len(), job.stations_order.name().to_lowercase()));
        }
        fact(&mut h, "Side up", job.placement.up.name().to_string());
        fact(&mut h, "X0 Y0", esc(&job.zero_says().0));
        fact(&mut h, "Z0", esc(&job.zero_says().1));
        fact(&mut h, "Top of stock", format!("Z{}", num(job.top).trim_end_matches('.')));
        fact(&mut h, "Run time", format!("{}{}", minutes(analysis.stats.time), if job.motion().on { " (with acceleration)" } else { "" }));
        let cutting: f64 = analysis.segments.iter().filter(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).map(|s| s.time).sum();
        fact(&mut h, "Of which cutting", minutes(cutting));
        fact(&mut h, "Control", job.post.control.name().to_string());
        fact(&mut h, "Program lines", crate::cam::output::finish_lines(&posted.text).to_string());
        {
            let mut seen: Vec<u32> = Vec::new();
            let mut changes = 0;
            for o in job.ops.iter().filter(|o| o.enabled) {
                if seen.last() != Some(&o.tool) {
                    changes += 1;
                    seen.push(o.tool);
                }
            }
            fact(&mut h, "Tool changes", if stations.len() > 1 && job.stations_order == crate::cam::StationsOrder::ByPart { format!("{} for each part", changes) } else { changes.to_string() });
        }
        h.push_str("</div>\n");
        // ---- the same part at more than one station: where each is, to set the offsets by ----
        if stations.len() > 1 {
            let n = |v: f64| num(v).trim_end_matches('.').to_string();
            h.push_str("<h3>Stations</h3>\n");
            h.push_str(&if moved {
                format!("<p>The same part is made at each station. All of them are in G{}: set it at station 1, and the program adds how far each of the others is from it to its X and Y.</p>\n", stations[0].0)
            } else {
                "<p>The same part is made at each station, each in a work offset of its own. Set every one of them at the machine before the program is run: the program does not set them. Each is this far from the first.</p>\n".to_string()
            });
            h.push_str("<table><tr><th class=\"n\">Station</th><th>Work offset</th><th class=\"n\">X from station 1</th><th class=\"n\">Y from station 1</th><th>Set</th></tr>\n");
            for (k, (wcs, at)) in stations.iter().enumerate() {
                h.push_str(&format!("<tr><td class=\"n\">{}</td><td>G{}</td><td class=\"n\">{} mm</td><td class=\"n\">{} mm</td><td style=\"min-width:60px\"></td></tr>\n", k + 1, wcs, n(at[0]), n(at[1])));
            }
            h.push_str("</table>\n");
        }
        // ---- a picture from above: stock, part, clamps, and where zero is -----------------
        if job.stock_box.is_some() {
            let mut lo = [slo[0], slo[1]];
            let mut hi = [shi[0], shi[1]];
            for c in &job.clamps {
                lo = [lo[0].min(c.at[0]), lo[1].min(c.at[1])];
                hi = [hi[0].max(c.at[0] + c.size[0]), hi[1].max(c.at[1] + c.size[1])];
            }
            lo = [lo[0].min(0.0), lo[1].min(0.0)];
            hi = [hi[0].max(0.0), hi[1].max(0.0)];
            let pad = ((hi[0] - lo[0]).max(hi[1] - lo[1]) * 0.06).max(2.0);
            let (w, d) = (hi[0] - lo[0] + 2.0 * pad, hi[1] - lo[1] + 2.0 * pad);
            let scale = 640.0 / w.max(1e-6);
            // drawing Y runs down the page: turn it over
            let x = |v: f64| (v - lo[0] + pad) * scale;
            let y = |v: f64| (hi[1] + pad - v) * scale;
            h.push_str(&format!("<svg viewBox=\"0 0 {:.0} {:.0}\" width=\"640\" role=\"img\" aria-label=\"The setup seen from above\">\n", w * scale, d * scale));
            match job.round_stock() {
                Some((c, r)) => h.push_str(&format!("<circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"{:.1}\" fill=\"#e6eaf1\" stroke=\"#8b96ab\"/>\n", x(c[0]), y(c[1]), r * scale)),
                None => h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#e6eaf1\" stroke=\"#8b96ab\"/>\n", x(slo[0]), y(shi[1]), (shi[0] - slo[0]) * scale, (shi[1] - slo[1]) * scale)),
            }
            for c in &job.geometry.chains {
                let pts: Vec<String> = c.pts.iter().map(|p| format!("{:.1},{:.1}", x(p[0]), y(p[1]))).collect();
                h.push_str(&format!("<{} points=\"{}\" fill=\"none\" stroke=\"#1c2330\" stroke-width=\"1.3\"/>\n", if c.closed { "polygon" } else { "polyline" }, pts.join(" ")));
            }
            for c in &job.clamps {
                h.push_str(&format!("<rect x=\"{:.1}\" y=\"{:.1}\" width=\"{:.1}\" height=\"{:.1}\" fill=\"#f3b56a\" fill-opacity=\".55\" stroke=\"#c8791a\"/>\n", x(c.at[0]), y(c.at[1] + c.size[1]), c.size[0] * scale, c.size[1] * scale));
            }
            // zero: a quartered circle
            let (ox, oy) = (x(0.0), y(0.0));
            h.push_str(&format!("<circle cx=\"{ox:.1}\" cy=\"{oy:.1}\" r=\"8\" fill=\"#fff\" stroke=\"#c22\" stroke-width=\"1.5\"/><path d=\"M{ox:.1} {oy:.1} h8 a8 8 0 0 0 -8 -8 z M{ox:.1} {oy:.1} h-8 a8 8 0 0 0 8 8 z\" fill=\"#c22\"/><text x=\"{:.1}\" y=\"{:.1}\" font-size=\"12\" fill=\"#c22\">X0 Y0</text>\n", ox + 12.0, oy - 8.0));
            h.push_str("</svg>\n");
        }
        if !job.clamps.is_empty() {
            h.push_str("<h3>Holding</h3>\n<table><tr><th>Clamp</th><th class=\"n\">X</th><th class=\"n\">Y</th><th class=\"n\">Width</th><th class=\"n\">Depth</th><th class=\"n\">Height above stock</th></tr>\n");
            for c in &job.clamps {
                h.push_str(&format!("<tr><td>{}</td><td class=\"n\">{:.1}</td><td class=\"n\">{:.1}</td><td class=\"n\">{:.1}</td><td class=\"n\">{:.1}</td><td class=\"n\">{:.1}</td></tr>\n", esc(&c.name), c.at[0], c.at[1], c.size[0], c.size[1], c.height));
            }
            h.push_str("</table>\n");
        }
        // ---- the tools to load ------------------------------------------------------------------
        let ops: Vec<(usize, &Op)> = job.ops.iter().enumerate().filter(|(_, o)| o.enabled).collect();
        let mut tools: Vec<u32> = Vec::new();
        for (_, o) in ops.iter().filter(|(_, o)| o.kind != OpKind::ToolSet) {
            if !tools.contains(&o.tool) {
                tools.push(o.tool);
            }
        }
        let counted = tools.iter().any(|t| job.life_of(*t) > 0.0);
        h.push_str(&format!(
            "<h3>Tools</h3>\n<table class=\"tools\"><tr><th>Tool</th><th>Description</th><th>Kind</th><th>Offsets</th><th class=\"n\">Diameter</th><th class=\"n\">Flutes</th><th class=\"n\">Cutting length</th><th class=\"n\">Sticks out</th><th class=\"n\">Holder</th><th class=\"n\">Deepest cut</th><th class=\"n\">Cutting time</th>{}<th>Used by</th></tr>\n",
            if counted { "<th class=\"n\">Tool life</th><th class=\"n\">Life used</th>" } else { "" }
        ));
        let mut worn: Vec<u32> = Vec::new();
        for t in &tools {
            let used: Vec<&(usize, &Op)> = ops.iter().filter(|(_, o)| o.tool == *t).collect();
            let first = used[0].1;
            // how far below the top of the stock this tool goes, over all it does
            let deepest = analysis.segments.iter().filter(|s| s.tool == *t && s.kind != crate::gcode::interp::MoveKind::Rapid).map(|s| job.top - s.to[2].min(s.from[2])).fold(0.0, f64::max);
            // how long it is in the cut, which is what wears it
            let time: f64 = analysis.segments.iter().filter(|s| s.tool == *t && s.kind != crate::gcode::interp::MoveKind::Rapid).map(|s| s.time).sum();
            let len = |v: f64| if v > 0.0 { format!("{:.1}", v) } else { "&ndash;".to_string() };
            // the tool's lengths, from whichever of its toolpaths gives them
            let flute = used.iter().map(|(_, o)| o.flute_len).fold(0.0, f64::max);
            let stick = used.iter().map(|(_, o)| o.stickout).fold(0.0, f64::max);
            let holder = used.iter().map(|(_, o)| o.holder_dia).fold(0.0, f64::max);
            let short = flute > 0.0 && deepest > flute + 1e-6;
            // the offsets to set at the machine: its length, and its radius where the control allows for that
            let mut offsets = Vec::new();
            if job.post.length_offset {
                offsets.push(format!("H{t}"));
            }
            if used.iter().any(|(_, o)| o.kind == OpKind::Contour && o.comp != crate::cam::CutComp::Computed && o.side != crate::cam::Side::On && o.chamfer <= 1e-6 && o.tabs == 0) {
                offsets.push(format!("D{t}"));
            }
            let life = job.life_of(*t) * 60.0;
            let life_cell = if !counted {
                String::new()
            } else if life <= 0.0 {
                "<td class=\"n\">not given</td><td class=\"n\">&ndash;</td>".to_string()
            } else {
                let share = time / life;
                if share >= 1.0 {
                    worn.push(*t);
                }
                format!("<td class=\"n\">{}</td><td class=\"n\">{:.0}% &middot; {}{}</td>", minutes(life), share * 100.0, if share > 1e-9 && share < 1.0 { format!("{} parts", (1.0 / share).floor() as u64) } else if share >= 1.0 { "under 1 part".to_string() } else { "not used".to_string() }, if share >= 1.0 { " &#9888;" } else { "" })
            };
            h.push_str(&format!(
                "<tr><td>T{}</td><td>{}</td><td>{}</td><td>{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{}</td><td class=\"n\">{:.1}{}</td><td class=\"n\">{}</td>{}<td>{}</td></tr>\n",
                t,
                esc(&first.tool_name),
                first.tool_kind.name(),
                if offsets.is_empty() { "&ndash;".to_string() } else { offsets.join(", ") },
                num(first.diameter).trim_end_matches('.'),
                if first.kind == OpKind::Drill { "&ndash;".to_string() } else { first.flutes.to_string() },
                len(flute),
                len(stick),
                len(holder),
                deepest,
                if short { " &#9888;" } else { "" },
                minutes(time),
                life_cell,
                used.iter().map(|(_, o)| esc(&o.name)).collect::<Vec<_>>().join(", ")
            ));
        }
        h.push_str("</table>\n");
        if counted {
            h.push_str("<p class=\"sub\">Tool life is minutes of cutting: each tool's own where it is given, the job's otherwise. Life used is for one part.</p>\n");
        }
        // ---- what the machine measured, where its offsets have been read back --------------------
        if !job.measured.is_empty() {
            h.push_str("<h3>Measured on the machine</h3>\n<table class=\"tools\"><tr><th>Tool</th><th class=\"n\">Length</th><th class=\"n\">Diameter</th><th class=\"n\">In the job</th></tr>\n");
            for t in job.cutters() {
                let in_job = job.ops.iter().find(|o| o.enabled && o.tool == t).map_or(0.0, |o| o.diameter);
                let mm3 = |v: Option<f64>| v.map_or("&ndash;".to_string(), |v| format!("{:.3}", v));
                let d = job.measured_diameter(t);
                h.push_str(&format!("<tr><td>T{}</td><td class=\"n\">{}</td><td class=\"n\">{}{}</td><td class=\"n\">{:.3}</td></tr>\n", t, mm3(job.measured_length(t)), mm3(d), if d.is_some_and(|d| (d - in_job).abs() > 0.0005) { " &#9888;" } else { "" }, in_job));
            }
            h.push_str("</table>\n<p class=\"sub\">From the offsets file read into the job. A mark beside a diameter means the toolpaths were worked out for a different size.</p>\n");
        }
        for t in &worn {
            h.push_str(&format!("<div class=\"warn\">T{t} would be worn out before the part is done: it cuts for longer than the tool life given. Plan a change of tool part way, or a second tool.</div>\n"));
        }
        // ---- the toolpaths, in the order they run ---------------------------------------------
        h.push_str("<h3>Toolpaths</h3>\n<table><tr><th class=\"n\">#</th><th>Toolpath</th><th>Tool</th><th class=\"n\">Spindle</th><th class=\"n\">Feed</th><th class=\"n\">Depth</th><th class=\"n\">Cut length</th></tr>\n");
        for (n, (index, o)) in ops.iter().enumerate() {
            let cut = posted.summary.get(*index).copied().flatten().map_or("nothing to cut".to_string(), |(mm, _)| if mm >= 1000.0 { format!("{:.2} m", mm / 1000.0) } else { format!("{:.0} mm", mm) });
            if o.kind == OpKind::ToolSet {
                h.push_str(&format!("<tr><td class=\"n\">{}</td><td>{} <span class=\"sub\">(Set tools)</span></td><td colspan=\"5\" class=\"sub\">{} on the tool setter here: {}</td></tr>\n", n + 1, esc(&o.name), if o.probe_tol > 0.0 { "checked for breakage" } else if o.set_dia { "lengths and cutter diameters set" } else { "lengths set" }, if o.tool == 0 { "every tool".to_string() } else { format!("T{}", o.tool) }));
                continue;
            }
            let depth = if o.kind.is_3d() && o.depth <= 0.0 { "to the model".to_string() } else { format!("{:.2}", o.depth) };
            h.push_str(&format!(
                "<tr><td class=\"n\">{}</td><td>{} <span class=\"sub\">({})</span></td><td>T{}</td><td class=\"n\">{:.0} rpm</td><td class=\"n\">{:.0} mm/min</td><td class=\"n\">{}</td><td class=\"n\">{}</td></tr>\n",
                n + 1,
                esc(&o.name),
                o.kind.name(),
                o.tool,
                o.rpm,
                o.feed,
                depth,
                cut
            ));
        }
        h.push_str("</table>\n");
        // ---- what the probe measures, and what it is held to ----------------------------------
        let probes: Vec<&(usize, &Op)> = ops.iter().filter(|(_, o)| o.kind == OpKind::Probe).collect();
        if !probes.is_empty() {
            h.push_str("<h3>Probing</h3>\n<table><tr><th>Toolpath</th><th>Measures</th><th>Expected</th><th>Sets</th><th>Checks</th><th>Measured</th></tr>\n");
            for (_, o) in probes {
                use crate::cam::probe::ProbeKind;
                let expected = match o.probe {
                    ProbeKind::SurfaceZ => format!("Z{}", num(job.top).trim_end_matches('.')),
                    ProbeKind::EdgeX => format!("X{}", num(o.probe_at[0]).trim_end_matches('.')),
                    ProbeKind::EdgeY => format!("Y{}", num(o.probe_at[1]).trim_end_matches('.')),
                    ProbeKind::Corner => format!("X{} Y{}", num(o.probe_at[0]).trim_end_matches('.'), num(o.probe_at[1]).trim_end_matches('.')),
                    _ => format!("{} mm at X{} Y{}", num(o.probe_size).trim_end_matches('.'), num(o.probe_at[0]).trim_end_matches('.'), num(o.probe_at[1]).trim_end_matches('.')),
                };
                let checks = crate::cam::probe::checks(o);
                h.push_str(&format!(
                    "<tr><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td>{}</td><td style=\"min-width:90px\"></td></tr>\n",
                    esc(&o.name),
                    o.probe.name(),
                    expected,
                    if o.probe_set { format!("G{}", job.wcs) } else { "&ndash;".to_string() },
                    if checks.is_empty() { "&ndash;".to_string() } else { esc(&checks.join("; ")) }
                ));
            }
            h.push_str("</table>\n");
        }
        for note in &posted.notes {
            h.push_str(&format!("<div class=\"warn\">{}</div>\n", esc(note)));
        }
        let b = analysis.stats.cut_bounds;
        if let Some((lo, hi)) = b {
            h.push_str(&format!(
                "<p class=\"sub\">The tool cuts between X{:.1} and X{:.1}, Y{:.1} and Y{:.1}, down to Z{:.2}. Travel between cuts is at Z{:.1}.</p>\n",
                lo[0],
                hi[0],
                lo[1],
                hi[1],
                lo[2],
                job.top + job.clearance.max(if job.clamps.is_empty() { 0.0 } else { job.clamps.iter().map(|c| c.height).fold(0.0, f64::max) + 2.0 })
            ));
        }
        // ---- somewhere to sign, once it has been set and checked ---------------------------
        h.push_str("<table><tr><th>Set up by</th><th>Checked by</th><th>Date</th><th>First part passed</th></tr>\n<tr><td style=\"height:34px\"></td><td></td><td></td><td></td></tr></table>\n");
        h.push_str("</div>\n");
    }
    job.activate(was);
    h.push_str("</body></html>\n");
    h
}
