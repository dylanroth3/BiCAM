//! Reading a Mastercam tool library (a `.tooldb` file) into BiCAM's own tools.
//!
//! A `.tooldb` is an SQLite database. Its layout is not published: what is here was read off a library made
//! with Mastercam 2022 (2026-12-17), in which only end mills had any tools. The other mill types are taken from
//! the columns their tables have; lathe tools, which are a holder and an insert each, are counted and left out.
//!
//! The database is read by the small reader at the foot of this file, which only ever reads, and takes nothing
//! in the file on trust: a file it cannot follow is refused.

use crate::stock::{LibraryTool, ToolBody, ToolKind, ToolShape};
use std::collections::{HashMap, HashSet};

/// What came out of a Mastercam library.
#[derive(Debug, Default)]
pub struct Imported {
    pub tools: Vec<LibraryTool>,
    /// Lathe tools, which are left out.
    pub lathe: usize,
    /// Tools left out for having nothing to go by: no measurements, or no diameter.
    pub unreadable: usize,
    /// How many of the tools were given in inches, and are now in millimetres.
    pub inch: usize,
    /// How many are of a type other than the end mills the layout was checked on.
    pub unproved: usize,
    /// Types that BiCAM has no like for, with the type each came in as.
    pub nearest: Vec<(String, &'static str)>,
}

impl Imported {
    /// What to tell the user beyond the count of tools: one line for each thing worth knowing.
    pub fn notes(&self) -> Vec<String> {
        let mut notes = Vec::new();
        let s = |n: usize| if n == 1 { "" } else { "s" };
        if self.inch > 0 {
            notes.push(format!("{} tool{} given in inches {} now in millimetres.", self.inch, s(self.inch), if self.inch == 1 { "is" } else { "are" }));
        }
        if self.lathe > 0 {
            notes.push(format!("{} lathe tool{} left out: a Mastercam lathe tool is a holder and an insert, which is not read yet.", self.lathe, s(self.lathe)));
        }
        if self.unreadable > 0 {
            notes.push(format!("{} tool{} left out for having no diameter or no measurements.", self.unreadable, s(self.unreadable)));
        }
        for (theirs, ours) in &self.nearest {
            notes.push(format!("Mastercam's {theirs} came in as the nearest type here, {ours}."));
        }
        if self.unproved > 0 {
            notes.push(format!("{} tool{} of a type other than end mills: check {} angle and lengths, which have not been proved against Mastercam.", self.unproved, s(self.unproved), if self.unproved == 1 { "its" } else { "their" }));
        }
        if !self.tools.is_empty() {
            notes.push("Stick-out and holder are not part of a Mastercam tool: each has a starting figure to correct.".to_string());
        }
        notes
    }
}

/// Whether a file's first bytes are those of a database, which is what a `.tooldb` is.
pub fn is_database(bytes: &[u8]) -> bool {
    bytes.starts_with(MAGIC)
}

/// Mastercam's own number for a type of mill tool, with its name there, the type it is here, and whether that
/// is only the nearest there is.
const TYPES: [(i64, &str, ToolKind, bool); 22] = [
    (1, "centre drill", ToolKind::CentreDrill, false),
    (2, "spot drill", ToolKind::SpotDrill, false),
    (3, "drill", ToolKind::Drill, false),
    (4, "right-hand tap", ToolKind::Tap, false),
    (5, "left-hand tap", ToolKind::Tap, false),
    (6, "reamer", ToolKind::Reamer, false),
    (7, "boring bar", ToolKind::BoringBar, false),
    (8, "counterbore", ToolKind::Counterbore, false),
    (9, "countersink", ToolKind::Countersink, false),
    (10, "flat end mill", ToolKind::Flat, false),
    (11, "ball end mill", ToolKind::Ball, false),
    (12, "chamfer mill", ToolKind::ChamferMill, false),
    (13, "face mill", ToolKind::FaceMill, false),
    (14, "slot mill", ToolKind::TSlot, true),
    (15, "radius mill", ToolKind::CornerRound, false),
    (16, "dovetail mill", ToolKind::Dovetail, false),
    (17, "taper mill", ToolKind::Tapered, false),
    (18, "lollipop mill", ToolKind::Lollipop, false),
    (19, "bull nose end mill", ToolKind::BullNose, false),
    (20, "block drill", ToolKind::Drill, true),
    (21, "engraving tool", ToolKind::Engraver, false),
    (22, "brad point drill", ToolKind::Drill, true),
];

/// The tools of a Mastercam library, from the bytes of its file.
pub fn tools(bytes: &[u8]) -> Result<Imported, String> {
    let db = Database::open(bytes)?;
    let missing = "This is a database, but not a Mastercam tool library: it has no table of tools.";
    let (items, tools, mills) = (db.table("TlAssemblyItem")?.ok_or(missing)?, db.table("TlTool")?.ok_or(missing)?, db.table("TlToolMill")?.ok_or(missing)?);
    // (the tables that hold what only some types have: each row is found by the tool's own ID)
    let also = |name: &str| db.table(name).map(|t| t.unwrap_or_default().by_id());
    let (items, mills) = (items.by_id(), mills.by_id());
    let (end, drill, reamer, thread) = (also("TlToolEndmill")?, also("TlToolDrill")?, also("TlToolReamer")?, also("TlToolThreading")?);
    let (barrel, feed) = (also("TlToolBarrelMill")?, also("TlToolFeedMill")?);
    let (centre, cbore, bore) = (also("TlToolCenterDrill")?, also("TlToolCounterBore")?, also("TlToolBoring")?);
    let lathe: HashSet<Vec<u8>> = also("TlToolLathe")?.rows.into_keys().collect();

    let mut out = Imported::default();
    let id_at = tools.column("ID").ok_or(missing)?;
    for row in &tools.rows {
        let Some(id) = row.get(id_at).and_then(Value::blob) else {
            out.unreadable += 1;
            continue;
        };
        if lathe.contains(id) {
            out.lathe += 1;
            continue;
        }
        let (Some(mill), item) = (mills.get(id), items.get(id)) else {
            out.unreadable += 1;
            continue;
        };
        // inches, unless the tool says it is metric
        let metric = item.and_then(|i| i.int("IsMetric")).is_some_and(|m| m != 0);
        let k = if metric { 1.0 } else { 25.4 };
        let mm = |row: &Row, name: &str| row.num(name).filter(|v| v.is_finite() && *v > 0.0 && *v < 1.0e5).map(|v| round(v * k));
        let Some(diameter) = mm(&mill, "OverallDiameter") else {
            out.unreadable += 1;
            continue;
        };
        let end = end.get(id);
        let corner = end.as_ref().and_then(|e| mm(e, "CornerRadius")).unwrap_or(0.0);

        // ---- its type: by Mastercam's number for it, or failing that by which table has more about it ----
        let number = mill.int("MCToolType").unwrap_or(0);
        let (theirs, mut kind, nearest) = match TYPES.iter().find(|t| t.0 == number) {
            Some(t) => (t.1.to_string(), t.2, t.3),
            None => {
                let kind = if thread.get(id).is_some() {
                    ToolKind::ThreadMill
                } else if barrel.get(id).is_some() {
                    ToolKind::Barrel
                } else if feed.get(id).is_some() {
                    ToolKind::HighFeed
                } else if drill.get(id).is_some() {
                    ToolKind::Drill
                } else if reamer.get(id).is_some() {
                    ToolKind::Reamer
                } else if centre.get(id).is_some() {
                    ToolKind::CentreDrill
                } else if cbore.get(id).is_some() {
                    ToolKind::Counterbore
                } else if bore.get(id).is_some() {
                    ToolKind::BoringBar
                } else {
                    ToolKind::Flat
                };
                (format!("tool type {number}"), kind, true)
            }
        };
        // (an end mill is what its corner makes it, whatever it is filed as)
        if kind == ToolKind::Flat && corner > 1e-6 {
            kind = if corner >= diameter / 2.0 - 1e-3 { ToolKind::Ball } else { ToolKind::BullNose };
        }
        if nearest && !out.nearest.iter().any(|n| n.0 == theirs) {
            out.nearest.push((theirs, kind.name()));
        }

        let mut shape = ToolShape::new(diameter, kind);
        if kind.cornered() {
            shape.corner = corner.min(diameter / 2.0);
        }
        if kind.pointed() {
            // (the angle across the tip: a drill's is in the drills' table; an end mill's row has 180 for none)
            let across = drill.get(id).and_then(|d| d.num("TipAngle")).or_else(|| thread.get(id).and_then(|t| t.num("TipAngle"))).or_else(|| reamer.get(id).and_then(|r| r.num("TipAngle")));
            let across = across.filter(|a| *a > 1.0 && *a <= 180.0).or_else(|| end.as_ref().and_then(|e| e.num("TaperAngle")).filter(|a| *a > 1.0 && *a < 179.5));
            if let Some(a) = across {
                shape.point_angle = round(a.clamp(40.0, 180.0));
            }
        }
        if kind.tapered() {
            if let Some(a) = end.as_ref().and_then(|e| e.num("TaperAngle")).filter(|a| *a > 0.0 && *a <= 60.0) {
                shape.taper = round(a);
            }
        }

        // ---- its lengths: what Mastercam has of them, and a starting figure for the rest ----
        let mut body = ToolBody::guess(shape);
        let flute = mm(&mill, "CuttingDepth");
        if let Some(flute) = flute {
            body.flute_len = flute;
        }
        if let Some(shank) = mm(&mill, "ArborDiameter") {
            body.shank_dia = shank;
        }
        // (it sticks out at least to its shoulder, and no further than it is long)
        let mut stickout = body.stickout.max(mm(&mill, "ShoulderLength").unwrap_or(0.0));
        if let Some(overall) = mm(&mill, "OverallLength") {
            stickout = stickout.min(overall);
        }
        body.stickout = stickout.max(body.flute_len);
        body.measured = true;

        let name = item.and_then(|i| i.text("Name")).map(|n| n.trim().to_string()).filter(|n| !n.is_empty());
        let name = name.or_else(|| mill.text("MfgToolCode").map(|n| n.trim().to_string()).filter(|n| !n.is_empty())).unwrap_or_else(|| format!("{} mm {}", diameter, kind.name()));
        if !metric {
            out.inch += 1;
        }
        if !matches!(number, 10 | 11 | 19) {
            out.unproved += 1;
        }
        out.tools.push(LibraryTool { name, shape, body });
    }
    Ok(out)
}

/// To a thousandth of a millimetre (or of a degree): an inch figure times 25.4 is not left with a tail.
fn round(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

// ---- the reader: tables out of an SQLite database file, and nothing more -----------------------------------

const MAGIC: &[u8] = b"SQLite format 3\0";

/// One value of a row.
#[derive(Debug, Clone, PartialEq)]
pub enum Value {
    Null,
    Int(i64),
    Real(f64),
    Text(String),
    Blob(Vec<u8>),
}

impl Value {
    fn blob(&self) -> Option<&Vec<u8>> {
        match self {
            Value::Blob(b) => Some(b),
            _ => None,
        }
    }
}

/// A table read whole: the names of its columns, and its rows in the order they were put in.
#[derive(Debug, Default)]
pub struct Table {
    pub columns: Vec<String>,
    pub rows: Vec<Vec<Value>>,
}

impl Table {
    pub fn column(&self, name: &str) -> Option<usize> {
        self.columns.iter().position(|c| c.eq_ignore_ascii_case(name))
    }

    /// Its rows, each found by the value of its `ID` column (rows with none are left out).
    fn by_id(self) -> ById {
        let at = self.column("ID");
        let mut rows = HashMap::new();
        if let Some(at) = at {
            for row in self.rows {
                if let Some(Value::Blob(id)) = row.get(at) {
                    rows.insert(id.clone(), row);
                }
            }
        }
        ById { columns: self.columns, rows }
    }
}

struct ById {
    columns: Vec<String>,
    rows: HashMap<Vec<u8>, Vec<Value>>,
}

impl ById {
    fn get(&self, id: &[u8]) -> Option<Row<'_>> {
        self.rows.get(id).map(|values| Row { columns: &self.columns, values })
    }
}

/// A row with the names of its columns, to ask for a value by name.
#[derive(Clone, Copy)]
struct Row<'a> {
    columns: &'a [String],
    values: &'a [Value],
}

impl<'a> Row<'a> {
    fn value(&self, name: &str) -> Option<&'a Value> {
        self.columns.iter().position(|c| c.eq_ignore_ascii_case(name)).and_then(|i| self.values.get(i))
    }

    fn num(&self, name: &str) -> Option<f64> {
        match self.value(name)? {
            Value::Real(v) => Some(*v),
            Value::Int(v) => Some(*v as f64),
            _ => None,
        }
    }

    fn int(&self, name: &str) -> Option<i64> {
        match self.value(name)? {
            Value::Int(v) => Some(*v),
            Value::Real(v) if v.is_finite() => Some(*v as i64),
            _ => None,
        }
    }

    fn text(&self, name: &str) -> Option<&'a str> {
        match self.value(name)? {
            Value::Text(t) => Some(t),
            _ => None,
        }
    }
}

/// An SQLite database file, held as its bytes. Only tables are read, a whole table at a time.
pub struct Database<'a> {
    bytes: &'a [u8],
    page: usize,
    /// How much of each page is the database's (the rest is kept back for whatever wrote it).
    usable: usize,
    pages: usize,
    /// How its text is written: 1 for UTF-8, 2 and 3 for UTF-16, low byte first and high byte first.
    encoding: u32,
}

const BROKEN: &str = "The file is damaged, or is not laid out as a database is.";

impl<'a> Database<'a> {
    pub fn open(bytes: &'a [u8]) -> Result<Self, String> {
        if bytes.len() < 100 || !bytes.starts_with(MAGIC) {
            return Err("This is not a Mastercam tool library: it is not a database file.".to_string());
        }
        let page = match u16::from_be_bytes([bytes[16], bytes[17]]) {
            1 => 65536,
            n => n as usize,
        };
        let usable = page.saturating_sub(bytes[20] as usize);
        if !page.is_power_of_two() || page < 512 || usable < 480 {
            return Err(BROKEN.to_string());
        }
        let encoding = u32::from_be_bytes([bytes[56], bytes[57], bytes[58], bytes[59]]);
        Ok(Self { bytes, page, usable, pages: bytes.len() / page, encoding })
    }

    /// A page by its number, which starts at 1.
    fn page(&self, number: u32) -> Result<&'a [u8], String> {
        let n = number as usize;
        if n == 0 || n > self.pages {
            return Err(BROKEN.to_string());
        }
        Ok(&self.bytes[(n - 1) * self.page..n * self.page])
    }

    /// The table of this name, or none if the database has no such table.
    pub fn table(&self, name: &str) -> Result<Option<Table>, String> {
        // the list of what is in the database is itself a table, at the first page
        let mut found = None;
        self.rows(1, &mut |row| {
            if let [Value::Text(kind), Value::Text(its), _, Value::Int(root), sql, ..] = row.as_slice() {
                if kind == "table" && its.eq_ignore_ascii_case(name) && found.is_none() {
                    found = Some((*root, if let Value::Text(sql) = sql { sql.clone() } else { String::new() }));
                }
            }
        })?;
        let Some((root, sql)) = found else { return Ok(None) };
        let mut table = Table { columns: columns_of(&sql), rows: Vec::new() };
        self.rows(u32::try_from(root).map_err(|_| BROKEN.to_string())?, &mut |row| table.rows.push(row))?;
        Ok(Some(table))
    }

    /// Every row of the table whose tree starts at this page, in the order they were put in.
    fn rows(&self, root: u32, each: &mut dyn FnMut(Vec<Value>)) -> Result<(), String> {
        let broken = || BROKEN.to_string();
        let mut waiting = vec![root];
        // (a tree has no more pages than the file: one that goes on longer has been made to go round)
        let mut visited = 0;
        while let Some(number) = waiting.pop() {
            visited += 1;
            if visited > self.pages {
                return Err(broken());
            }
            let page = self.page(number)?;
            // (the first page begins with the file's own heading)
            let head = if number == 1 { 100 } else { 0 };
            let cells = u16_at(page, head + 3).ok_or_else(broken)? as usize;
            match page[head] {
                // a leaf: each cell is a row
                0x0d => {
                    for i in 0..cells {
                        let at = u16_at(page, head + 8 + 2 * i).ok_or_else(broken)? as usize;
                        let (size, at) = varint(page, at).ok_or_else(broken)?;
                        let (_, at) = varint(page, at).ok_or_else(broken)?;
                        let payload = self.payload(page, at, usize::try_from(size).map_err(|_| broken())?)?;
                        each(self.record(&payload).ok_or_else(broken)?);
                    }
                }
                // a branch: each cell points at a page below, and the heading at the last of them
                0x05 => {
                    waiting.push(u32_at(page, head + 8).ok_or_else(broken)?);
                    for i in (0..cells).rev() {
                        let at = u16_at(page, head + 12 + 2 * i).ok_or_else(broken)? as usize;
                        waiting.push(u32_at(page, at).ok_or_else(broken)?);
                    }
                }
                _ => return Err("The file keeps a table in a way this program does not read.".to_string()),
            }
        }
        Ok(())
    }

    /// What a cell holds: the part of it on its own page, and the rest on the pages it runs over to.
    fn payload(&self, page: &'a [u8], at: usize, size: usize) -> Result<std::borrow::Cow<'a, [u8]>, String> {
        let broken = || BROKEN.to_string();
        if size > self.bytes.len() {
            return Err(broken());
        }
        let most = self.usable - 35;
        if size <= most {
            return page.get(at..at + size).map(std::borrow::Cow::Borrowed).ok_or_else(broken);
        }
        let least = (self.usable - 12) * 32 / 255 - 23;
        let fits = least + (size - least) % (self.usable - 4);
        let here = if fits <= most { fits } else { least };
        let mut all = page.get(at..at + here).ok_or_else(broken)?.to_vec();
        let mut next = u32_at(page, at + here).ok_or_else(broken)?;
        let mut hops = 0;
        while all.len() < size {
            hops += 1;
            if next == 0 || hops > self.pages {
                return Err(broken());
            }
            let over = self.page(next)?;
            next = u32_at(over, 0).ok_or_else(broken)?;
            let take = (size - all.len()).min(self.usable - 4);
            all.extend_from_slice(over.get(4..4 + take).ok_or_else(broken)?);
        }
        Ok(std::borrow::Cow::Owned(all))
    }

    /// The values of a row, from what its cell holds: a heading that says what kind each is, then the values.
    fn record(&self, payload: &[u8]) -> Option<Vec<Value>> {
        let (head, mut at) = varint(payload, 0)?;
        let head = usize::try_from(head).ok().filter(|h| *h <= payload.len())?;
        let mut body = head;
        let mut values = Vec::new();
        while at < head {
            let (kind, next) = varint(payload, at)?;
            at = next;
            let len = match kind {
                0 | 8 | 9 => 0,
                1 => 1,
                2 => 2,
                3 => 3,
                4 => 4,
                5 => 6,
                6 | 7 => 8,
                10 | 11 => return None,
                n => usize::try_from((n - 12) / 2).ok()?,
            };
            let bytes = payload.get(body..body.checked_add(len)?)?;
            body += len;
            values.push(match kind {
                0 => Value::Null,
                8 => Value::Int(0),
                9 => Value::Int(1),
                1..=6 => {
                    // (a whole number, its sign in its first byte)
                    let mut v = if bytes[0] & 0x80 != 0 { -1i64 } else { 0 };
                    for b in bytes {
                        v = (v << 8) | *b as i64;
                    }
                    Value::Int(v)
                }
                7 => Value::Real(f64::from_be_bytes(bytes.try_into().ok()?)),
                n if n % 2 == 0 => Value::Blob(bytes.to_vec()),
                _ => Value::Text(match self.encoding {
                    2 | 3 => {
                        let units: Vec<u16> = bytes.chunks_exact(2).map(|c| if self.encoding == 2 { u16::from_le_bytes([c[0], c[1]]) } else { u16::from_be_bytes([c[0], c[1]]) }).collect();
                        String::from_utf16_lossy(&units)
                    }
                    _ => String::from_utf8_lossy(bytes).into_owned(),
                }),
            });
        }
        Some(values)
    }
}

fn u16_at(bytes: &[u8], at: usize) -> Option<u16> {
    Some(u16::from_be_bytes(bytes.get(at..at + 2)?.try_into().ok()?))
}

fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
    Some(u32::from_be_bytes(bytes.get(at..at + 4)?.try_into().ok()?))
}

/// A whole number written in as few bytes as it needs (up to nine), and where the next thing starts.
fn varint(bytes: &[u8], at: usize) -> Option<(i64, usize)> {
    let mut v: u64 = 0;
    for i in 0..9 {
        let b = *bytes.get(at + i)?;
        if i == 8 {
            return Some((((v << 8) | b as u64) as i64, at + 9));
        }
        v = (v << 7) | (b & 0x7f) as u64;
        if b & 0x80 == 0 {
            return Some((v as i64, at + i + 1));
        }
    }
    None
}

/// The names of a table's columns, from the words it was made with: `CREATE TABLE name (column type, ...)`.
fn columns_of(sql: &str) -> Vec<String> {
    let Some(open) = sql.find('(') else { return Vec::new() };
    let inside = &sql[open + 1..sql.rfind(')').filter(|c| *c > open).unwrap_or(sql.len())];
    // split at the commas that are not inside brackets or quotes
    let (mut parts, mut depth, mut quote, mut from) = (Vec::new(), 0usize, None::<char>, 0);
    for (i, c) in inside.char_indices() {
        match (quote, c) {
            (Some(q), c) if c == q => quote = None,
            (Some(_), _) => {}
            (None, '"' | '\'' | '`') => quote = Some(c),
            (None, '[') => quote = Some(']'),
            (None, '(') => depth += 1,
            (None, ')') => depth = depth.saturating_sub(1),
            (None, ',') if depth == 0 => {
                parts.push(&inside[from..i]);
                from = i + 1;
            }
            _ => {}
        }
    }
    parts.push(&inside[from..]);
    let mut names = Vec::new();
    for part in parts {
        let part = part.trim();
        let word = part.split(|c: char| c.is_whitespace() || c == '[' || c == '(').next().unwrap_or("").to_ascii_uppercase();
        if part.is_empty() || matches!(word.as_str(), "CONSTRAINT" | "PRIMARY" | "UNIQUE" | "CHECK" | "FOREIGN") {
            continue;
        }
        let name = match part.chars().next() {
            Some('[') => part[1..].split(']').next().unwrap_or(""),
            Some(q @ ('"' | '`' | '\'')) => part[1..].split(q).next().unwrap_or(""),
            _ => part.split(|c: char| c.is_whitespace() || c == '(').next().unwrap_or(""),
        };
        names.push(name.to_string());
    }
    names
}
