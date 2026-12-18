//! Tool lists made by other programs, read into BiCAM's own tools: a Mastercam library (`.tooldb`, in
//! `mastercam.rs`), a Fusion 360 library (`.json`, or `.tools`, which is the same zipped), and a table saved
//! from a spreadsheet (`.csv`). The library can also be written as such a table.
//!
//! A file is told by what is in it, not by what it is called. Nothing in a file is taken on trust.
//!
//! The Fusion layout was checked against one published library (Fusion's version 17, 2026-12-17), which held
//! flat and ball end mills and holders: other types are read as their fields are named, and are not proved.

use crate::stock::{Insert, LibraryTool, ToolBody, ToolKind, ToolShape};

/// What came out of another program's tool list.
#[derive(Debug, Default)]
pub struct Imported {
    /// Whose list it was, as said to the user: "Mastercam", "Fusion 360", or nothing for a plain table.
    pub from: &'static str,
    pub tools: Vec<LibraryTool>,
    /// Lathe tools, which are left out.
    pub lathe: usize,
    /// Entries left out that are not cutting tools: holders, and laser, plasma and waterjet heads.
    pub not_tools: usize,
    /// Tools left out for having nothing to go by: no measurements, or no diameter.
    pub unreadable: usize,
    /// How many of the tools were given in inches, and are now in millimetres.
    pub inch: usize,
    /// How many gave no unit at all, and were taken to be in millimetres.
    pub unitless: usize,
    /// How many are of a type other than the end mills the layout was checked on.
    pub unproved: usize,
    /// Types that BiCAM has no like for, with the type each came in as.
    pub nearest: Vec<(String, &'static str)>,
    /// What else is worth knowing about tools from this kind of list.
    pub also: Vec<String>,
}

impl Imported {
    /// What to tell the user beyond the count of tools: one line for each thing worth knowing.
    pub fn notes(&self) -> Vec<String> {
        let mut notes = Vec::new();
        let s = |n: usize| if n == 1 { "" } else { "s" };
        if self.inch > 0 {
            notes.push(format!("{} tool{} given in inches {} now in millimetres.", self.inch, s(self.inch), if self.inch == 1 { "is" } else { "are" }));
        }
        if self.unitless > 0 {
            notes.push(format!("{} tool{} gave no unit: {} taken to be in millimetres.", self.unitless, s(self.unitless), if self.unitless == 1 { "its sizes were" } else { "their sizes were" }));
        }
        if self.lathe > 0 {
            notes.push(format!("{} lathe tool{} left out: a {} lathe tool is a holder and an insert, which is not read yet.", self.lathe, s(self.lathe), self.from));
        }
        if self.not_tools > 0 {
            notes.push(format!("{} entr{} left out that {} not a cutting tool: a holder, or a laser, plasma or waterjet head.", self.not_tools, if self.not_tools == 1 { "y" } else { "ies" }, if self.not_tools == 1 { "is" } else { "are" }));
        }
        if self.unreadable > 0 {
            notes.push(format!("{} tool{} left out for having no diameter or no measurements.", self.unreadable, s(self.unreadable)));
        }
        // (a long list of odd types is cut short: the first few say what kind of thing happened)
        for (theirs, ours) in self.nearest.iter().take(6) {
            notes.push(if self.from.is_empty() { format!("Type “{theirs}” came in as the nearest type here, {ours}.") } else { format!("{}'s {theirs} came in as the nearest type here, {ours}.", self.from) });
        }
        if self.nearest.len() > 6 {
            notes.push(format!("And {} more types came in as the nearest type here.", self.nearest.len() - 6));
        }
        if self.unproved > 0 {
            notes.push(format!("{} tool{} of a type other than end mills: check {} angle and lengths, which have not been proved against {}.", self.unproved, s(self.unproved), if self.unproved == 1 { "its" } else { "their" }, self.from));
        }
        if !self.tools.is_empty() {
            notes.extend(self.also.iter().cloned());
        }
        notes
    }

    /// Note a type that came in as the nearest there is, once.
    pub(crate) fn nearest(&mut self, theirs: &str, ours: ToolKind) {
        if !self.nearest.iter().any(|n| n.0 == theirs) {
            self.nearest.push((theirs.to_string(), ours.name()));
        }
    }
}

/// What a file of tools turned out to be.
#[derive(Debug)]
pub enum Read {
    /// BiCAM's own library, as Export writes it.
    Own(Vec<LibraryTool>),
    /// Another program's, with what there is to say about it.
    Other(Imported),
}

const UNKNOWN: &str = "It is not a tool list this program knows: a BiCAM library (.json), a Mastercam one (.tooldb), a Fusion 360 one (.json or .tools), or a table of tools (.csv) with a column of diameters.";

/// The tools in a file, whichever kind of list it is.
pub fn read(bytes: &[u8]) -> Result<Read, String> {
    if crate::mastercam::is_database(bytes) {
        return crate::mastercam::tools(bytes).map(Read::Other);
    }
    if bytes.starts_with(b"PK\x03\x04") {
        let inside = unzip_json(bytes)?;
        let json: serde_json::Value = serde_json::from_slice(&inside).map_err(|e| format!("The library inside the .tools file could not be read: {e}"))?;
        return fusion(&json).map(Read::Other);
    }
    // (text: with the mark some programs put at the start of it taken off, and a stray byte no reason to refuse it)
    let text = String::from_utf8_lossy(bytes.strip_prefix(b"\xef\xbb\xbf").unwrap_or(bytes));
    let start = text.trim_start();
    if start.starts_with('[') || start.starts_with('{') {
        let json: serde_json::Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
        return match &json {
            serde_json::Value::Array(_) => serde_json::from_value::<Vec<LibraryTool>>(json).map(Read::Own).map_err(|e| e.to_string()),
            _ => fusion(&json).map(Read::Other),
        };
    }
    table(&text).map(Read::Other)
}

/// To a thousandth of a millimetre (or of a degree): an inch figure times 25.4 is not left with a tail.
pub(crate) fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

/// The type of tool some words speak of ("3 FL BALL END MILL", "spot drill"), if they speak of one.
pub fn kind_from_words(words: &str) -> Option<ToolKind> {
    let t = words.trim().to_lowercase();
    if t.is_empty() {
        return None;
    }
    // its name here, as the library's own table has it
    if let Some(k) = ToolKind::ALL.into_iter().chain(ToolKind::LATHE).find(|k| k.name() == t) {
        return Some(k);
    }
    let has = |w: &str| t.contains(w);
    let word = |w: &str| t.split(|c: char| !c.is_alphanumeric()).any(|x| x == w);
    Some(if has("probe") {
        ToolKind::Probe
    } else if has("thread") && has("mill") {
        ToolKind::ThreadMill
    } else if (has("form") || has("roll")) && (word("tap") || word("taps")) {
        ToolKind::FormTap
    } else if word("tap") || word("taps") {
        ToolKind::Tap
    } else if has("spot") {
        ToolKind::SpotDrill
    } else if (has("center") || has("centre")) && has("drill") {
        ToolKind::CentreDrill
    } else if has("step") && has("drill") {
        ToolKind::StepDrill
    } else if (has("insert") || has("indexable")) && has("drill") {
        ToolKind::InsertDrill
    } else if has("countersink") || has("counter sink") || has("csink") {
        ToolKind::Countersink
    } else if has("counterbore") || has("counter bore") || has("cbore") || has("spotface") {
        ToolKind::Counterbore
    } else if has("slot drill") {
        // (an end mill that can plunge, as it is called in Britain)
        ToolKind::Flat
    } else if has("drill") {
        ToolKind::Drill
    } else if has("ream") {
        ToolKind::Reamer
    } else if has("back") && has("bor") {
        ToolKind::BackBore
    } else if has("fine") && has("bor") {
        ToolKind::FineBore
    } else if has("boring") || word("bore") {
        ToolKind::BoringBar
    } else if has("chamfer") {
        ToolKind::ChamferMill
    } else if has("engrav") {
        ToolKind::Engraver
    } else if has("face") && has("groov") {
        ToolKind::FaceGroove
    } else if (has("face") || has("shell")) && has("mill") {
        ToolKind::FaceMill
    } else if has("lollipop") || has("undercut") {
        ToolKind::Lollipop
    } else if has("dovetail") || word("dove") {
        ToolKind::Dovetail
    } else if has("keyseat") || has("key seat") || has("woodruff") {
        ToolKind::Keyseat
    } else if has("t-slot") || has("t slot") || has("tslot") || has("slot mill") || has("slot cutter") {
        ToolKind::TSlot
    } else if word("saw") || has("slitting") {
        ToolKind::Saw
    } else if has("corner round") || has("corner-round") || has("radius mill") || has("rounding") {
        ToolKind::CornerRound
    } else if has("barrel") || has("circle segment") || word("lens") {
        ToolKind::Barrel
    } else if has("high feed") || has("high-feed") || has("feed mill") {
        ToolKind::HighFeed
    } else if has("taper") && has("ball") {
        ToolKind::TaperedBall
    } else if has("taper") {
        ToolKind::Tapered
    } else if has("bull") || has("corner radius") || has("torus") {
        ToolKind::BullNose
    } else if has("ball") || has("spher") {
        ToolKind::Ball
    } else if has("knurl") {
        ToolKind::Knurl
    } else if has("groov") || has("parting") || has("part off") || has("cut-off") || has("cutoff") {
        ToolKind::Groove
    } else if has("thread") {
        ToolKind::ThreadTool
    } else if has("turn") {
        // (before roughing: "OD rough turning" is a lathe's tool)
        ToolKind::TurnTool
    } else if has("rough") || has("corncob") {
        ToolKind::Roughing
    } else if has("mill") || has("flat") || has("square") || has("router") || has("cutter") {
        ToolKind::Flat
    } else {
        return None;
    })
}

/// A tool's body from what a list gives of it: flute and shank as given, and how far it sticks out as given
/// or, failing that, a starting figure no less than its flutes or its shoulder and no more than it is long.
pub(crate) fn body(shape: ToolShape, flute: Option<f64>, shank: Option<f64>, stickout: Option<f64>, shoulder: Option<f64>, overall: Option<f64>) -> ToolBody {
    let mut body = ToolBody::guess(shape);
    if let Some(flute) = flute {
        body.flute_len = flute;
    }
    if let Some(shank) = shank {
        body.shank_dia = shank;
    }
    let mut out = stickout.unwrap_or_else(|| body.stickout.max(shoulder.unwrap_or(0.0)));
    if let Some(overall) = overall {
        out = out.min(overall);
    }
    body.stickout = out.max(body.flute_len);
    body.measured = true;
    body
}

/// The radius on a tool's corner, which is no more than half its diameter but for a barrel cutter's, whose
/// radius is that of its side.
pub(crate) fn corner_of(kind: ToolKind, diameter: f64, corner: f64) -> f64 {
    if kind == ToolKind::Barrel { corner } else { corner.min(diameter / 2.0) }
}

/// Tools that share a name are told apart by their size and type put before it: a library may call a dozen
/// tools "Stub" or "Single Flute", which says which only beside the sizes its own program shows with it. Where
/// those of a name are all one size and type, that would tell nothing, and the name is left.
pub(crate) fn tell_apart(tools: &mut [LibraryTool]) {
    let mut sizes: std::collections::HashMap<String, Vec<(u64, ToolKind)>> = std::collections::HashMap::new();
    for t in tools.iter() {
        let size = (t.shape.diameter.to_bits(), t.shape.kind);
        let of_name = sizes.entry(t.name.clone()).or_default();
        if !of_name.contains(&size) {
            of_name.push(size);
        }
    }
    for t in tools.iter_mut().filter(|t| sizes[&t.name].len() > 1) {
        t.name = format!("{} mm {}, {}", t.shape.diameter, t.shape.kind.name(), t.name);
    }
}

/// An end mill is what its corner makes it, whatever it is filed as: a radius of half its diameter is a ball,
/// a smaller one a bull nose.
pub(crate) fn by_corner(kind: ToolKind, diameter: f64, corner: f64) -> ToolKind {
    if kind == ToolKind::Flat && corner > 1e-6 {
        if corner >= diameter / 2.0 - 1e-3 { ToolKind::Ball } else { ToolKind::BullNose }
    } else {
        kind
    }
}

// ---- Fusion 360 -------------------------------------------------------------------------------------------

/// Fusion's name for a type of tool, with the type it is here and whether that is only the nearest there is.
const FUSION: [(&str, ToolKind, bool); 24] = [
    ("flat end mill", ToolKind::Flat, false),
    ("ball end mill", ToolKind::Ball, false),
    ("bull nose end mill", ToolKind::BullNose, false),
    ("chamfer mill", ToolKind::ChamferMill, false),
    ("face mill", ToolKind::FaceMill, false),
    ("tapered mill", ToolKind::Tapered, false),
    ("radius mill", ToolKind::CornerRound, false),
    ("dovetail mill", ToolKind::Dovetail, false),
    ("lollipop mill", ToolKind::Lollipop, false),
    ("slot mill", ToolKind::TSlot, true),
    ("form mill", ToolKind::Flat, true),
    ("thread mill", ToolKind::ThreadMill, false),
    ("drill", ToolKind::Drill, false),
    ("spot drill", ToolKind::SpotDrill, false),
    ("center drill", ToolKind::CentreDrill, false),
    ("counter bore", ToolKind::Counterbore, false),
    ("counter sink", ToolKind::Countersink, false),
    ("reamer", ToolKind::Reamer, false),
    ("boring bar", ToolKind::BoringBar, false),
    ("tap right hand", ToolKind::Tap, false),
    ("tap left hand", ToolKind::Tap, false),
    ("probe", ToolKind::Probe, false),
    ("circle segment barrel", ToolKind::Barrel, false),
    ("block drill", ToolKind::Drill, true),
];

/// The tools of a Fusion 360 library: `{"data": [ {"type", "unit", "description", "geometry": {..}}, .. ]}`.
/// The sizes are under the short names of ISO 13399: DC the cutting diameter, LCF the length of the flutes,
/// LB the length below the holder, OAL the length overall, SFDM the shank's diameter, RE the corner radius,
/// SIG the angle across the point, TA the taper of a side.
pub fn fusion(json: &serde_json::Value) -> Result<Imported, String> {
    let entries = json.get("data").and_then(|d| d.as_array()).ok_or(UNKNOWN)?;
    let mut out = Imported { from: "Fusion 360", also: vec!["Holders are not brought in: each tool has a starting holder to correct.".to_string()], ..Imported::default() };
    for entry in entries {
        let theirs = entry.get("type").and_then(|t| t.as_str()).unwrap_or("").trim().to_lowercase();
        if theirs.starts_with("turning") {
            out.lathe += 1;
            continue;
        }
        if theirs == "holder" || ["laser", "plasma", "waterjet", "water jet"].iter().any(|w| theirs.contains(w)) {
            out.not_tools += 1;
            continue;
        }
        let inch = entry.get("unit").and_then(|u| u.as_str()).is_some_and(|u| u.to_lowercase().starts_with("in"));
        let k = if inch { 25.4 } else { 1.0 };
        let geometry = entry.get("geometry");
        let number = |name: &str| geometry.and_then(|g| g.get(name)).and_then(|v| v.as_f64()).filter(|v| v.is_finite());
        let mm = |name: &str| number(name).filter(|v| *v > 0.0 && *v < 1.0e5).map(|v| round(v * k));
        let Some(diameter) = mm("DC") else {
            out.unreadable += 1;
            continue;
        };
        let corner = mm("RE").unwrap_or(0.0);
        let (kind, nearest) = match FUSION.iter().find(|t| t.0 == theirs) {
            Some(t) => (t.1, t.2),
            None => (kind_from_words(&theirs).unwrap_or(ToolKind::Flat), true),
        };
        let kind = by_corner(kind, diameter, corner);
        if nearest {
            out.nearest(if theirs.is_empty() { "tool of no type" } else { &theirs }, kind);
        }
        let mut shape = ToolShape::new(diameter, kind);
        if kind.cornered() {
            shape.corner = corner_of(kind, diameter, corner);
        }
        if kind.pointed() {
            // (a drill's point is given across it; a chamfer mill's as the lean of one side, half of that)
            let across = number("SIG").filter(|a| *a > 1.0 && *a <= 180.0);
            let twice = number("TA").filter(|a| *a > 0.5 && *a < 90.0).map(|a| a * 2.0);
            let angle = if kind.like() == ToolKind::ChamferMill { twice.or(across) } else { across.or(twice) };
            if let Some(a) = angle {
                shape.point_angle = round(a.clamp(40.0, 180.0));
            }
        }
        if kind.tapered() {
            if let Some(a) = number("TA").filter(|a| *a > 0.0 && *a <= 60.0) {
                shape.taper = round(a);
            }
        }
        let body = body(shape, mm("LCF"), mm("SFDM"), mm("LB"), mm("shoulder-length"), mm("OAL"));
        let words = |name: &str| entry.get(name).and_then(|v| v.as_str()).map(|v| v.trim().to_string()).filter(|v| !v.is_empty());
        let name = words("description").or_else(|| words("product-id")).unwrap_or_else(|| format!("{} mm {}", diameter, kind.name()));
        if inch {
            out.inch += 1;
        }
        if !matches!(kind, ToolKind::Flat | ToolKind::Ball | ToolKind::BullNose) {
            out.unproved += 1;
        }
        out.tools.push(LibraryTool { name, shape, body });
    }
    tell_apart(&mut out.tools);
    Ok(out)
}

/// The library inside a `.tools` file, which is a zip with one `.json` in it.
fn unzip_json(bytes: &[u8]) -> Result<Vec<u8>, String> {
    let broken = || "The .tools file is damaged, or is not a Fusion 360 tool library.".to_string();
    let u16_at = |at: usize| bytes.get(at..at + 2).map(|b| u16::from_le_bytes([b[0], b[1]]) as usize);
    let u32_at = |at: usize| bytes.get(at..at + 4).map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as usize);
    // the list of what is in a zip is at its end, behind a mark that is looked for from the back
    let from = bytes.len().saturating_sub(22 + 65_535);
    let end = (from..bytes.len().saturating_sub(21)).rev().find(|at| bytes[*at..].starts_with(b"PK\x05\x06")).ok_or_else(broken)?;
    let (count, mut at) = (u16_at(end + 10).ok_or_else(broken)?, u32_at(end + 16).ok_or_else(broken)?);
    let mut found = None;
    for _ in 0..count {
        if !bytes.get(at..).is_some_and(|b| b.starts_with(b"PK\x01\x02")) {
            return Err(broken());
        }
        let (method, packed, size) = (u16_at(at + 10).ok_or_else(broken)?, u32_at(at + 20).ok_or_else(broken)?, u32_at(at + 24).ok_or_else(broken)?);
        let (name_len, extra, comment, local) = (u16_at(at + 28).ok_or_else(broken)?, u16_at(at + 30).ok_or_else(broken)?, u16_at(at + 32).ok_or_else(broken)?, u32_at(at + 42).ok_or_else(broken)?);
        let name = String::from_utf8_lossy(bytes.get(at + 46..at + 46 + name_len).ok_or_else(broken)?).to_lowercase();
        // (the library is the .json; a zip with one file in it is that file, whatever it is called)
        if (name.ends_with(".json") || count == 1) && found.is_none() {
            found = Some((method, packed, size, local));
        }
        at += 46 + name_len + extra + comment;
    }
    let (method, packed, size, local) = found.ok_or_else(broken)?;
    if !bytes.get(local..).is_some_and(|b| b.starts_with(b"PK\x03\x04")) {
        return Err(broken());
    }
    let start = local + 30 + u16_at(local + 26).ok_or_else(broken)? + u16_at(local + 28).ok_or_else(broken)?;
    let data = bytes.get(start..start.checked_add(packed).ok_or_else(broken)?).ok_or_else(broken)?;
    // (no library is anywhere near this size: a file that says it is, is not opened out)
    const MOST: usize = 64 * 1024 * 1024;
    match method {
        0 => Ok(data.to_vec()),
        8 if size <= MOST => miniz_oxide::inflate::decompress_to_vec_with_limit(data, MOST).map_err(|_| broken()),
        _ => Err(broken()),
    }
}

// ---- a table of tools, as a spreadsheet saves it ------------------------------------------------------------

/// What a column of a table of tools holds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Field {
    Name,
    Type,
    Diameter,
    Corner,
    Flute,
    Shank,
    StickOut,
    Overall,
    Angle,
    Taper,
    HolderDia,
    HolderLen,
    Life,
    Insert,
    Unit,
}

/// The headings a column may have for each thing, as written with nothing but letters and figures. Where a
/// table has two columns for one thing, the one whose heading comes first here is used.
const HEADINGS: [(Field, &[&str]); 15] = [
    (Field::Name, &["name", "toolname", "description", "tooldescription", "desc", "title", "tool", "comment"]),
    (Field::Type, &["type", "tooltype", "kind", "category", "style"]),
    (Field::Diameter, &["diameter", "dia", "cuttingdiameter", "cutdiameter", "tooldiameter", "cutterdiameter", "tooldia", "cutdia", "dc", "d1", "d", "size"]),
    (Field::Corner, &["cornerradius", "cornerrad", "corrad", "noseradius", "radius", "re", "r"]),
    (Field::Flute, &["flutelength", "flutelen", "lengthofcut", "cuttinglength", "cutlength", "cuttingdepth", "flute", "loc", "lcf", "apmx"]),
    (Field::Shank, &["shankdiameter", "shankdia", "shaftdiameter", "arbordiameter", "shank", "sfdm", "dmm", "d2"]),
    (Field::StickOut, &["stickout", "toolstickout", "lengthbelowholder", "projection", "exposedlength", "lb"]),
    (Field::Overall, &["overalllength", "totallength", "oal", "length", "lf"]),
    (Field::Angle, &["tipangle", "pointangle", "includedangle", "angle", "sig"]),
    (Field::Taper, &["taper", "taperangle", "ta"]),
    (Field::HolderDia, &["holderdiameter", "holderdia"]),
    (Field::HolderLen, &["holderlength", "holderlen"]),
    (Field::Life, &["toollife", "life"]),
    (Field::Insert, &["insert"]),
    (Field::Unit, &["unit", "units"]),
];

/// A column that holds something: which thing, how early its heading comes among those for it, and the unit
/// its heading gives (true for inches), if it gives one.
struct Column {
    at: usize,
    field: Field,
    rank: usize,
    inch: Option<bool>,
}

/// What a heading says its column holds: "Flute length (mm)", "DIA_IN", "Stick-out".
fn heading(text: &str) -> Option<(Field, usize, Option<bool>)> {
    let lower = text.trim().to_lowercase();
    let mut words: Vec<&str> = lower.split(|c: char| !c.is_alphanumeric()).filter(|w| !w.is_empty()).collect();
    let mut inch = None;
    // a unit at the end of the heading is the column's, and is not part of its name
    if lower.trim_end().ends_with("(\")") || lower.trim_end().ends_with('"') {
        inch = Some(true);
    }
    if words.len() > 1 {
        match *words.last()? {
            "mm" | "millimetres" | "millimeters" | "metric" => inch = Some(false),
            "in" | "inch" | "inches" | "imperial" => inch = Some(true),
            "deg" | "degrees" | "min" | "minutes" => {}
            _ => words.push(""),
        }
        words.pop();
    }
    let mut key = words.concat();
    if inch.is_none() && key.len() > 3 && key.ends_with("mm") && HEADINGS.iter().any(|h| h.1.contains(&&key[..key.len() - 2])) {
        key.truncate(key.len() - 2);
        inch = Some(false);
    }
    HEADINGS.iter().find_map(|(field, names)| names.iter().position(|n| *n == key).map(|rank| (*field, rank, inch)))
}

/// A table's rows, each a list of what is in its cells: cells parted by commas, semicolons or tabs (whichever
/// the first line has most of), a cell in double quotes holding anything, a quote in it written twice.
fn rows_of(text: &str) -> (Vec<Vec<String>>, char) {
    let first = text.lines().find(|l| !l.trim().is_empty()).unwrap_or("");
    let sep = [',', ';', '\t'].into_iter().max_by_key(|c| first.matches(*c).count()).unwrap_or(',');
    let (mut rows, mut row, mut cell, mut quoted) = (Vec::new(), Vec::new(), String::new(), false);
    let mut chars = text.chars().peekable();
    while let Some(c) = chars.next() {
        if quoted {
            if c == '"' && chars.peek() == Some(&'"') {
                cell.push('"');
                chars.next();
            } else if c == '"' {
                quoted = false;
            } else {
                cell.push(c);
            }
        } else if c == '"' && cell.trim().is_empty() {
            cell.clear();
            quoted = true;
        } else if c == sep {
            row.push(std::mem::take(&mut cell));
        } else if c == '\n' || c == '\r' {
            if c == '\r' && chars.peek() == Some(&'\n') {
                chars.next();
            }
            row.push(std::mem::take(&mut cell));
            rows.push(std::mem::take(&mut row));
        } else {
            cell.push(c);
        }
    }
    if !cell.is_empty() || !row.is_empty() {
        row.push(cell);
        rows.push(row);
    }
    rows.retain(|r| r.iter().any(|c| !c.trim().is_empty()));
    (rows, sep)
}

/// A figure as a table has it: `6.35`, `6,35` (where commas do not part the cells), `1/4`, `1 1/4`, `0.25"`,
/// `12 mm`. Whether it says it is in inches (true) or millimetres is given with it.
fn figure(cell: &str, comma_is_point: bool) -> Option<(f64, Option<bool>)> {
    let mut t = cell.trim().to_lowercase();
    let mut inch = None;
    for (mark, is_inch) in [("min", false), ("\"", true), ("inches", true), ("inch", true), ("in", true), ("mm", false), ("°", false), ("deg", false)] {
        if let Some(rest) = t.strip_suffix(mark) {
            if !matches!(mark, "°" | "deg" | "min") {
                inch = Some(is_inch);
            }
            t = rest.trim().to_string();
            break;
        }
    }
    if comma_is_point {
        t = t.replace(',', ".");
    }
    let plain = |s: &str| s.trim().parse::<f64>().ok().filter(|v| v.is_finite());
    let value = match t.split_once('/') {
        // (a fraction, with or without a whole number before it)
        Some((over, under)) => {
            let (whole, over) = match over.trim().rsplit_once(' ') {
                Some((whole, over)) => (plain(whole)?, plain(over)?),
                None => (0.0, plain(over)?),
            };
            let under = plain(under).filter(|u| *u != 0.0)?;
            whole + over / under
        }
        None => plain(&t)?,
    };
    Some((value, inch))
}

/// The tools of a table saved from a spreadsheet: a row of headings, then a row for each tool. The columns are
/// known by their headings, in any order; the only one it must have is the diameter.
pub fn table(text: &str) -> Result<Imported, String> {
    let (rows, sep) = rows_of(text);
    let mut rows = rows.into_iter();
    let headings = rows.next().ok_or(UNKNOWN)?;
    let columns: Vec<Column> = headings.iter().enumerate().filter_map(|(at, h)| heading(h).map(|(field, rank, inch)| Column { at, field, rank, inch })).collect();
    if !columns.iter().any(|c| c.field == Field::Diameter) {
        return Err(UNKNOWN.to_string());
    }
    let mut out = Imported::default();
    let mut guessed = 0;
    for row in rows {
        let cell = |c: &Column| row.get(c.at).map(|v| v.trim()).filter(|v| !v.is_empty());
        // the words of a column: the one whose heading is the likeliest for it, of those with anything in them
        let words = |field: Field| columns.iter().filter(|c| c.field == field).filter_map(|c| cell(c).map(|v| (c.rank, v))).min_by_key(|v| v.0).map(|v| v.1);
        let unit = words(Field::Unit).map(|u| u.to_lowercase()).and_then(|u| if u.contains("mm") || u.contains("metric") || u.contains("milli") { Some(false) } else if u.contains("in") || u.contains('"') || u.contains("imperial") { Some(true) } else { None });
        // a length: from a column in millimetres before one in inches, where the table has both; in the unit the
        // cell, the heading or the row's own column of units gives, and failing all of them in millimetres
        let (mut any_inch, mut no_unit) = (false, false);
        let mut length_or_none = |field: Field, zero: bool| {
            let mut found: Vec<(u8, usize, f64, Option<bool>)> = columns
                .iter()
                .filter(|c| c.field == field)
                .filter_map(|c| {
                    let (value, said) = figure(cell(c)?, sep != ',')?;
                    let inch = said.or(c.inch).or(unit);
                    Some((if inch == Some(true) { 1 } else { 0 }, c.rank, value, inch))
                })
                .collect();
            found.sort_by(|a, b| (a.0, a.1).cmp(&(b.0, b.1)));
            let (_, _, value, inch) = *found.first()?;
            if !(value < 1.0e5 && (value > 0.0 || (zero && value == 0.0))) {
                return None;
            }
            match inch {
                Some(true) => any_inch = true,
                Some(false) => {}
                None => no_unit = true,
            }
            // (a figure in millimetres is left exactly as it is written)
            Some(if inch == Some(true) { round(value * 25.4) } else { value })
        };
        let mut length = |field: Field| length_or_none(field, false);
        let Some(diameter) = length(Field::Diameter) else {
            out.unreadable += 1;
            continue;
        };
        let corner = length(Field::Corner);
        let (flute, shank, stickout, overall) = (length(Field::Flute), length(Field::Shank), length(Field::StickOut), length(Field::Overall));
        let holder_dia = length(Field::HolderDia);
        let holder_len = length_or_none(Field::HolderLen, true);
        let plain = |field: Field| columns.iter().filter(|c| c.field == field).filter_map(|c| figure(cell(c)?, sep != ',').map(|f| (c.rank, f.0))).min_by_key(|v| v.0).map(|v| v.1);

        // ---- its type: what the type column says, or failing that what its name says ----
        let (named, typed) = (words(Field::Name), words(Field::Type));
        let kind = match typed.and_then(kind_from_words) {
            Some(kind) => kind,
            None => {
                let kind = named.and_then(kind_from_words).unwrap_or(ToolKind::Flat);
                if let Some(theirs) = typed {
                    out.nearest(theirs, kind);
                }
                kind
            }
        };
        let kind = by_corner(kind, diameter, corner.unwrap_or(0.0));
        let mut shape = ToolShape::new(diameter, kind);
        // (taken at its word: a barrel cutter's radius is far more than half its diameter)
        if let Some(corner) = corner {
            shape.corner = corner;
        }
        if let Some(angle) = plain(Field::Angle).filter(|a| *a > 0.0 && *a <= 180.0) {
            shape.point_angle = angle.clamp(40.0, 180.0);
        }
        if let Some(taper) = plain(Field::Taper).filter(|a| *a >= 0.0 && *a <= 60.0) {
            shape.taper = taper;
        }
        if let Some(insert) = words(Field::Insert).and_then(|w| Insert::ALL.into_iter().find(|i| i.name().eq_ignore_ascii_case(w) || i.name()[..1].eq_ignore_ascii_case(w))) {
            shape.insert = insert;
        }
        if stickout.is_none() {
            guessed += 1;
        }
        let mut body = body(shape, flute, shank, stickout, None, overall);
        if let Some(d) = holder_dia {
            body.holder_dia = d;
        }
        if let Some(l) = holder_len {
            body.holder_len = l;
        }
        if let Some(life) = plain(Field::Life).filter(|l| *l >= 0.0 && *l <= 100_000.0) {
            body.life = life;
        }
        if any_inch {
            out.inch += 1;
        } else if no_unit {
            out.unitless += 1;
        }
        let name = named.map(|n| n.to_string()).unwrap_or_else(|| format!("{} mm {}", diameter, kind.name()));
        out.tools.push(LibraryTool { name, shape, body });
    }
    if guessed > 0 {
        out.also.push(format!("{} tool{} gave no stick-out: {} a starting figure to correct.", guessed, if guessed == 1 { "" } else { "s" }, if guessed == 1 { "it has" } else { "each has" }));
    }
    Ok(out)
}

/// The library as a table for a spreadsheet: a row of headings, then a row for each tool, in millimetres. Read
/// back with [`table`], it is the library it was written from (but for spaces at the ends of a name).
pub fn to_table(tools: &[LibraryTool]) -> String {
    let quoted = |text: &str| if text.contains([',', '"', '\n', '\r']) || text != text.trim() { format!("\"{}\"", text.replace('"', "\"\"")) } else { text.to_string() };
    let mut out = String::from("Name,Type,Diameter (mm),Corner radius (mm),Tip angle (deg),Taper (deg),Insert,Flute length (mm),Shank diameter (mm),Stick-out (mm),Holder diameter (mm),Holder length (mm),Tool life (min)\r\n");
    for t in tools {
        let (s, b) = (&t.shape, &t.body);
        let cells = [
            quoted(&t.name),
            quoted(s.kind.name()),
            s.diameter.to_string(),
            s.corner.to_string(),
            s.point_angle.to_string(),
            s.taper.to_string(),
            quoted(s.insert.name()),
            b.flute_len.to_string(),
            b.shank_dia.to_string(),
            b.stickout.to_string(),
            b.holder_dia.to_string(),
            b.holder_len.to_string(),
            b.life.to_string(),
        ];
        out.push_str(&cells.join(","));
        out.push_str("\r\n");
    }
    out
}
