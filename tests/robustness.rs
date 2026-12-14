//! Hammering the engine with damaged input. Nothing a person can open, paste or
//! type should be able to crash the program or hang it: a program cut off half
//! way, a drawing with a bad number, a job file from an older version, a
//! toolpath given a silly depth. Each test makes a few thousand such things
//! from the samples, in a fixed order so a failure can be had again, and runs
//! them through everything the program would do with them.
//!
//! `HAMMER=n` multiplies how many are tried (1 is the default, under a minute in a
//! release build; `HAMMER=10` is a thorough go). `HAMMER_OUT=dir` says where the
//! examples of what went wrong are written, and `HAMMER_TRACE=file` has each thing
//! written down before it is tried, for when the whole test is killed.

use bicam::cam::{self, Job};
use bicam::gcode::interp::Options;
use bicam::gcode::reference::Dialect;
use bicam::gcode::{analyze_with, Checks, Severity};
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Mutex;
use std::time::{Duration, Instant};

// ---- a small random number maker, the same on every run ----

struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        self.0
    }
    fn below(&mut self, n: usize) -> usize {
        if n == 0 { 0 } else { (self.next() % n as u64) as usize }
    }
    fn chance(&mut self, one_in: usize) -> bool {
        self.below(one_in) == 0
    }
    fn pick<'a, T>(&mut self, of: &'a [T]) -> &'a T {
        &of[self.below(of.len())]
    }
}

fn rounds(base: usize) -> usize {
    base * std::env::var("HAMMER").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(1)
}

// ---- catching what goes wrong ----

/// Where the last panic was, kept by the hook below.
static LAST_PANIC: Mutex<String> = Mutex::new(String::new());
/// What is being tried now, for the watchdog to name if it never comes back.
static NOW: Mutex<(String, Option<Instant>)> = Mutex::new((String::new(), None));

fn quiet_panics() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        std::panic::set_hook(Box::new(|info| {
            let at = info.location().map_or(String::new(), |l| format!("{}:{}", l.file(), l.line()));
            let said = info.payload().downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| info.payload().downcast_ref::<String>().cloned()).unwrap_or_default();
            *LAST_PANIC.lock().unwrap_or_else(|e| e.into_inner()) = format!("{at}: {said}");
        }));
        // something that takes more than a minute is as good as hung: say what it was, and stop
        std::thread::spawn(|| loop {
            std::thread::sleep(Duration::from_secs(5));
            let now = NOW.lock().unwrap_or_else(|e| e.into_inner()).clone();
            if let (label, Some(since)) = now {
                if since.elapsed() > Duration::from_secs(60) {
                    eprintln!("HUNG for over a minute in: {label}");
                    std::process::exit(3);
                }
            }
        });
    });
}

/// What went wrong, gathered by kind (where it panicked, or what was slow), with one example of each.
#[derive(Default)]
struct Faults(std::collections::BTreeMap<String, (usize, String)>);

impl Faults {
    fn add(&mut self, kind: String, example: &str) {
        let e = self.0.entry(kind).or_insert((0, example.to_string()));
        e.0 += 1;
    }

    /// Runs one thing, noting a panic or a long wait against `label`.
    fn run<T>(&mut self, label: &str, example: &dyn Fn() -> String, f: impl FnOnce() -> T) -> Option<T> {
        *NOW.lock().unwrap_or_else(|e| e.into_inner()) = (format!("{label}\n{}", example()), Some(Instant::now()));
        // (with HAMMER_TRACE set, what is about to be tried is written down first: if the whole test is killed,
        // for running out of memory say, the file says what did it)
        if let Ok(file) = std::env::var("HAMMER_TRACE") {
            let _ = std::fs::write(file, format!("{label}\n{}", example()));
        }
        let began = Instant::now();
        let out = catch_unwind(AssertUnwindSafe(f));
        NOW.lock().unwrap_or_else(|e| e.into_inner()).1 = None;
        if began.elapsed() > Duration::from_secs(25) {
            self.add(format!("SLOW ({:.0} s) in {label}", began.elapsed().as_secs_f64()), &example());
        }
        match out {
            Ok(v) => Some(v),
            Err(_) => {
                let at = LAST_PANIC.lock().unwrap_or_else(|e| e.into_inner()).clone();
                self.add(format!("PANIC in {label} at {at}"), &example());
                None
            }
        }
    }

    fn report(self, what: &str, tried: usize) {
        if self.0.is_empty() {
            eprintln!("{what}: {tried} tried, nothing went wrong");
            return;
        }
        // each example is kept whole in a file, for having the fault again
        let dir = std::env::var("HAMMER_OUT").unwrap_or_else(|_| std::env::temp_dir().to_string_lossy().into_owned());
        let mut said = format!("{what}: {tried} tried, {} kinds of fault\n", self.0.len());
        for (n, (kind, (count, example))) in self.0.iter().enumerate() {
            let file = format!("{dir}/fault_{}_{n}.txt", what.replace(' ', "_"));
            let _ = std::fs::write(&file, example);
            let short: String = example.chars().take(160).collect();
            said += &format!("\n{count:>5} x {kind}\n        example in {file}\n        {}\n", short.replace('\n', " / "));
        }
        // (said aloud first: the hook above keeps panics quiet)
        eprintln!("{said}");
        panic!("{what}: faults found");
    }
}

// ---- damaging text ----

const WORDS: [&str; 78] = [
    "G0", "G1", "G2", "G3", "G2 X1. R0.", "G3 X0. Y0. R-5.", "G2 I1e-9", "G3 I0. J0.", "G4", "G4 P-1.", "G17", "G18", "G19", "G20", "G21", "G28", "G28 U0. W0.", "G40", "G41", "G42 D0", "G43", "G43 H0",
    "G43.4 H1", "G49", "G53", "G54", "G59.3", "G10 L2 P99 X0.", "G65 P9000 A1.", "G71 U2. R1.", "G71 P10 Q20 U0.4 W0.1 F0.2", "G70 P10 Q20", "G76 X18. Z-20. P1000 Q300 F1.5", "G73", "G81 Z-5. R2.", "G83 Z-20. Q0. R2.",
    "G84 Z-10. R2. F1.", "G80", "G90", "G91", "G92 X0.", "G94", "G95", "G96 S200", "G97 S1000", "G98", "G99", "G999", "M0", "M3", "M4", "M5", "M6", "M8", "M30", "M98 P1", "M98 P9999 L99", "M99", "T1", "T0101",
    "T99999999999", "X1e99", "Y-1e99", "Z.", "X-", "X1.2.3", "F0.", "F-100.", "S-1", "H", "D-1", "I", "#1=#1+1", "[", "]", "(", ")", "%",
];
const NUMBERS: [&str; 14] = ["0", "-0.", "1e308", "-1e308", "1e-320", "999999999999999999999", ".", "-", "00000.00000", "1.5708", "3.", "0.0001", "-25.4", "360."];
const ODD: [&str; 12] = ["\t", "\u{a0}", "\u{feff}", "é", "\0", "\r", "\u{2212}", ";", "/", "N", "O", "  "];

/// One program made from another by damaging it in a few places.
fn damaged(text: &str, rng: &mut Rng) -> String {
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    for _ in 0..1 + rng.below(4) {
        if lines.is_empty() {
            lines.push(String::new());
        }
        let k = rng.below(lines.len());
        match rng.below(11) {
            0 => {
                lines.remove(k);
            }
            1 => lines.insert(k, lines[k].clone()),
            2 => lines.insert(k, rng.pick(&WORDS).to_string()),
            3 => lines[k] = format!("{} {}", lines[k], rng.pick(&WORDS)),
            4 => lines[k] = format!("{} {}", rng.pick(&WORDS), lines[k]),
            5 => {
                // a number changed for an awkward one
                let l = lines[k].clone();
                let digits: Vec<usize> = l.char_indices().filter(|(_, c)| c.is_ascii_digit()).map(|(i, _)| i).collect();
                if let Some(&at) = digits.get(rng.below(digits.len().max(1))) {
                    let end = l[at..].find(|c: char| !(c.is_ascii_digit() || c == '.')).map_or(l.len(), |e| at + e);
                    lines[k] = format!("{}{}{}", &l[..at], rng.pick(&NUMBERS), &l[end..]);
                }
            }
            6 => {
                // cut off part way along
                let l = lines[k].clone();
                let cut = (0..=l.len()).filter(|i| l.is_char_boundary(*i)).nth(rng.below(l.chars().count() + 1)).unwrap_or(0);
                lines[k] = l[..cut].to_string();
            }
            7 => {
                let l = lines[k].clone();
                let at = (0..=l.len()).filter(|i| l.is_char_boundary(*i)).nth(rng.below(l.chars().count() + 1)).unwrap_or(0);
                lines[k] = format!("{}{}{}", &l[..at], rng.pick(&ODD), &l[at..]);
            }
            8 => {
                // the program cut off here
                lines.truncate(k);
            }
            9 => {
                let other = rng.below(lines.len());
                lines.swap(k, other);
            }
            _ => lines[k] = lines[k].to_lowercase(),
        }
    }
    lines.join(if rng.chance(8) { "\r\n" } else { "\n" })
}

/// Bytes damaged: for the files that are not lines of words.
fn damaged_bytes(bytes: &[u8], rng: &mut Rng) -> Vec<u8> {
    let mut b = bytes.to_vec();
    for _ in 0..1 + rng.below(4) {
        if b.is_empty() {
            return b;
        }
        let k = rng.below(b.len());
        match rng.below(5) {
            0 => b.truncate(k),
            1 => b[k] = rng.next() as u8,
            2 => {
                let n = rng.below(200).min(b.len() - k);
                b.drain(k..k + n);
            }
            3 => {
                let n = rng.below(64).min(b.len() - k);
                let part = b[k..k + n].to_vec();
                b.splice(k..k, part);
            }
            _ => {
                for v in b.iter_mut().skip(k).take(4) {
                    *v = 0xff;
                }
            }
        }
    }
    b
}

const PROGRAMS: [(&str, &str); 23] = [
    ("mill", include_str!("../samples/mill.nc")),
    ("mastercam", include_str!("../samples/mastercam.nc")),
    ("recreate_example", include_str!("../samples/recreate_example.nc")),
    ("four_axis", include_str!("../samples/four_axis.nc")),
    ("five_axis", include_str!("../samples/five_axis.nc")),
    ("two_offsets", include_str!("../samples/two_offsets.nc")),
    ("offsets_mill", include_str!("../samples/offsets_mill.nc")),
    ("pallets", include_str!("../samples/pallets.nc")),
    ("grbl", include_str!("../samples/grbl.nc")),
    ("inch_no_units", include_str!("../samples/inch_no_units.nc")),
    ("lathe", include_str!("../samples/lathe.nc")),
    ("lathe_wrong_order", include_str!("../samples/lathe_wrong_order.nc")),
    ("swiss_pin", include_str!("../samples/swiss_pin.nc")),
    ("swiss_long_shaft", include_str!("../samples/swiss_long_shaft.nc")),
    ("swiss_two_channels", include_str!("../samples/swiss_two_channels.nc")),
    ("citizen_m32_pin", include_str!("../samples/citizen_m32_pin.nc")),
    ("mill_turn", include_str!("../samples/mill_turn.nc")),
    ("offsets_lathe", include_str!("../samples/offsets_lathe.nc")),
    ("wire_punch", include_str!("../samples/wire_punch.nc")),
    ("laser_sheet", include_str!("../samples/laser_sheet.nc")),
    ("plasma_sheet", include_str!("../samples/plasma_sheet.nc")),
    ("checks_example", include_str!("../samples/checks_example.nc")),
    ("print", include_str!("../samples/print.gcode")),
];

const DIALECTS: [Dialect; 6] = [Dialect::Generic, Dialect::Fanuc, Dialect::LinuxCnc, Dialect::Grbl, Dialect::Marlin, Dialect::Lathe];

fn all_checks() -> Checks {
    Checks { sequence: true, practice: true }
}

/// Everything the program does with a job once it has one.
fn work_a_job(faults: &mut Faults, label: &str, job: &Job, example: &dyn Fn() -> String) {
    let posted = faults.run(&format!("{label}: post"), example, || cam::post(job));
    let Some(posted) = posted else { return };
    faults.run(&format!("{label}: collisions"), example, || cam::collide::scan(job, &posted));
    faults.run(&format!("{label}: order"), example, || cam::order::check(job));
    let dialect = if job.turn.is_some() { Dialect::Lathe } else { Dialect::Fanuc };
    let opt = Options { dialect, rapid_rate: 5000.0 };
    let a = faults.run(&format!("{label}: check what was posted"), example, || analyze_with(&posted.text, &opt, all_checks()));
    if let Some(a) = a {
        faults.run(&format!("{label}: recreate from what was posted"), example, || cam::recreate::from_program(&posted.text, &a, "again"));
    }
}

// ---- the tests ----

/// Damaged programs through the checker, the fixer, the transforms and recreation.
#[test]
fn damaged_programs_do_no_harm() {
    quiet_panics();
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    let mut faults = Faults::default();
    let mut tried = 0;
    for round in 0..rounds(6) {
        for (name, text) in PROGRAMS {
            let text = if round == 0 { text.to_string() } else { damaged(text, &mut rng) };
            let dialect = *rng.pick(&DIALECTS);
            let opt = Options { dialect, rapid_rate: 5000.0 };
            let show = || text.clone();
            tried += 1;
            let label = format!("{dialect:?}");
            let Some(a) = faults.run(&format!("{label}: check"), &show, || analyze_with(&text, &opt, all_checks())) else { continue };
            // every message points at a real line, and at a real place in it
            let lines: Vec<&str> = text.split('\n').collect();
            for d in &a.diagnostics {
                let fine = d.line < lines.len().max(1) && (d.end == usize::MAX || (d.start <= d.end && lines.get(d.line).is_some_and(|l| d.end <= l.len() && l.is_char_boundary(d.start) && l.is_char_boundary(d.end))));
                if !fine {
                    faults.add(format!("MESSAGE points outside its line: {}", d.message.chars().take(50).collect::<String>()), &format!("line {} from {} to {}\n{text}", d.line + 1, d.start, d.end));
                }
            }
            // the fixer: ends, and leaves no more messages than it found
            let check = |t: &str| analyze_with(t, &opt, all_checks()).diagnostics;
            if let Some(f) = faults.run(&format!("{label}: fix all"), &show, || bicam::gcode::fix::fix_all(&text, &check)) {
                if f.after > f.before {
                    faults.add(format!("FIX ALL left more messages than it found ({} then {})", f.before, f.after), &text);
                }
                // and once done there is nothing more it would do
                if let Some(again) = faults.run(&format!("{label}: fix all, again"), &show, || bicam::gcode::fix::fix_all(&f.text, &check)) {
                    if !again.done.is_empty() && f.done.len() < 40 {
                        faults.add(format!("FIX ALL is not finished after one go: then did {:?}", again.done.iter().take(2).collect::<Vec<_>>()), &text);
                    }
                }
            }
            for d in a.diagnostics.iter().filter(|d| bicam::gcode::fix::fixable(d)).take(6) {
                faults.run(&format!("{label}: fix one"), &show, || bicam::gcode::fix::fix(&text, d));
            }
            // the transforms
            use bicam::gcode::transform as tf;
            let printer = dialect.is_printer();
            faults.run("rotate", &show, || tf::rotate(&text, (0, 1), 37.0, [1.0, 2.0], printer));
            faults.run("rotate in XZ", &show, || tf::rotate_in(&text, (0, 2), 90.0, [0.0, 0.0], printer, Some(1)));
            faults.run("renumber", &show, || tf::renumber(&text, 10, 10));
            faults.run("remove line numbers", &show, || tf::remove_line_numbers(&text));
            faults.run("strip comments", &show, || tf::strip_comments(&text));
            faults.run("uppercase", &show, || tf::uppercase(&text));
            faults.run("spacing", &show, || tf::normalize_spacing(&text));
            faults.run("pad codes", &show, || tf::pad_codes(&text, true));
            faults.run("change offset", &show, || tf::change_wcs(&text, None, 2));
            faults.run("move", &show, || tf::geometry(&text, tf::Geometry::Translate([1.0, -2.0, 3.0]), printer));
            faults.run("scale", &show, || tf::geometry(&text, tf::Geometry::Scale(2.5), printer));
            faults.run("mirror", &show, || tf::geometry_in(&text, tf::Geometry::Mirror(0), printer, Some(0)));
            faults.run("feed", &show, || tf::scale_feed(&text, 0.5, printer));
            faults.run("units", &show, || tf::convert_units(&text, false, printer));
            // the units read from the program, said in it, and the program rewritten in each
            let kind = if printer { bicam::gcode::units::Kind::Printer } else if dialect.is_lathe() { bicam::gcode::units::Kind::Lathe } else { bicam::gcode::units::Kind::Mill };
            faults.run("units read", &show, || bicam::gcode::units::detect(&text, kind).says());
            faults.run("units said", &show, || bicam::gcode::units::state(&text, false));
            faults.run("to millimetres", &show, || bicam::gcode::units::convert(&text, true, kind));
            faults.run("to inches", &show, || bicam::gcode::units::convert(&text, false, kind));
            faults.run("pallets", &show, || tf::restate_pallets(&text));
            faults.run("note", &show, || tf::add_note(&text, "TRIED", printer));
            // what the CAM layout does on opening it
            faults.run("find toolpaths", &show, || bicam::gcode::detect::detect(&text, &a));
            faults.run("guess tools", &show, || bicam::stock::guess_tools(&a.lines, &text));
            if let Some(Some(made)) = faults.run(&format!("{label}: recreate"), &show, || cam::recreate::from_program(&text, &a, name)) {
                work_a_job(&mut faults, "recreated job", &made.job, &show);
            }
        }
    }
    faults.report("damaged programs", tried);
}

/// Damaged drawings and models through the importers, and what comes out through a job.
#[test]
fn damaged_drawings_and_models_do_no_harm() {
    quiet_panics();
    let mut rng = Rng(0xD1B5_4A32_D192_ED03);
    let mut faults = Faults::default();
    let mut tried = 0;
    let drawings: [(&str, &str); 4] = [("dxf", include_str!("../samples/plate.dxf")), ("dxf", include_str!("../samples/bush.dxf")), ("dxf", include_str!("../samples/shaft.dxf")), ("svg", include_str!("../samples/bracket.svg"))];
    let models: [(&str, &[u8]); 3] = [("stl", include_bytes!("../samples/dome.stl")), ("stl", include_bytes!("../samples/camshaft.stl")), ("step", include_bytes!("../samples/cube.step"))];
    for round in 0..rounds(48) {
        for (ext, text) in drawings {
            let text = if round == 0 { text.to_string() } else { damaged(text, &mut rng) };
            // (and the same words read as every other kind of drawing)
            let ext = if rng.chance(6) { *rng.pick(&["dxf", "svg", "igs", "plt", "csv"]) } else { ext };
            let show = || format!("as .{ext}\n{text}");
            tried += 1;
            let Some(Ok(g)) = faults.run(&format!("read .{ext}"), &show, || cam::import::load(ext, &text)) else { continue };
            if round % 4 != 0 {
                continue;
            }
            // as a milling job with one of everything flat, and as a lathe job
            let mut job = Job { geometry: g.clone(), ops: [cam::OpKind::Face, cam::OpKind::Pocket, cam::OpKind::Contour, cam::OpKind::Drill].map(cam::Op::new).to_vec(), ..Default::default() };
            if faults.run("place a drawing", &show, || job.place()).is_some() {
                work_a_job(&mut faults, "job from a damaged drawing", &job, &show);
            }
            let mut turned = Job::default();
            let made = faults.run("lathe profile from a drawing", &show, || {
                let mut t = cam::turn::TurnJob::default();
                t.rebuild(&g);
                t.ops = cam::turn::TurnKind::ALL.iter().map(|k| cam::turn::TurnOp::new(*k)).collect();
                t
            });
            if let Some(t) = made {
                turned.turn = Some(t);
                work_a_job(&mut faults, "lathe job from a damaged drawing", &turned, &show);
            }
        }
        for (ext, bytes) in models {
            // (a model is big: fewer of these)
            if round % 6 != 0 {
                continue;
            }
            let bytes = if round == 0 { bytes.to_vec() } else { damaged_bytes(bytes, &mut rng) };
            let show = || format!("a damaged .{ext} of {} bytes: {:?}...", bytes.len(), &bytes[..bytes.len().min(48)]);
            tried += 1;
            let mesh = if ext == "step" {
                faults.run("read .step", &show, || cam::step::load(&String::from_utf8_lossy(&bytes))).and_then(|r| r.ok()).map(|m| m.mesh)
            } else {
                faults.run("read .stl", &show, || cam::mesh::load(ext, &bytes)).and_then(|r| r.ok())
            };
            let Some(mut mesh) = mesh else { continue };
            // (kept small enough to work through quickly)
            if mesh.tris.len() > 40_000 {
                continue;
            }
            faults.run("repair a model", &show, || mesh.repair());
            faults.run("measure a model", &show, || (mesh.volume_and_area(), mesh.bounds(), mesh.face_count()));
            faults.run("edges of a model", &show, || mesh.feature_edges(30.0));
            let Some(g) = faults.run("geometry of a model", &show, || cam::mesh::geometry(mesh.clone())) else { continue };
            if round % 24 == 0 {
                let mut job = Job { geometry: g, ops: [cam::OpKind::Rough, cam::OpKind::Surface, cam::OpKind::Waterline, cam::OpKind::Flats].map(cam::Op::new).to_vec(), ..Default::default() };
                if faults.run("place a model", &show, || job.place()).is_some() {
                    work_a_job(&mut faults, "job from a damaged model", &job, &show);
                }
            }
        }
    }
    faults.report("damaged drawings and models", tried);
}

/// A number, a switch or a choice in a job changed for an awkward one, anywhere in it.
fn damage_job(v: &mut serde_json::Value, rng: &mut Rng, depth: usize) {
    use serde_json::Value;
    match v {
        Value::Number(n) => {
            if rng.chance(14) {
                let old = n.as_f64().unwrap_or(0.0);
                let new = *rng.pick(&[0.0, -1.0, 1.0, 1e-9, -1e-9, 0.001, 1e6, -1e6, 1e12, 17.0, 255.0, old * -1.0, old * 0.01, old * 100.0, old + 0.5]);
                // (a whole number stays whole, where the job wants one)
                *v = if n.is_u64() || n.is_i64() { serde_json::json!((new.abs().min(4e9)) as u64) } else { serde_json::json!(new) };
            }
        }
        Value::Bool(b) => {
            if rng.chance(8) {
                *b = !*b;
            }
        }
        Value::Array(a) => {
            // (the points of a drawing are long lists: their numbers are mostly left alone)
            if depth > 3 && a.len() > 6 && !rng.chance(30) {
                return;
            }
            if rng.chance(25) && !a.is_empty() {
                let k = rng.below(a.len());
                a.remove(k);
            } else if rng.chance(25) && !a.is_empty() {
                let k = rng.below(a.len());
                let copy = a[k].clone();
                a.push(copy);
            }
            for x in a.iter_mut() {
                damage_job(x, rng, depth + 1);
            }
        }
        Value::Object(o) => {
            for (_, x) in o.iter_mut() {
                damage_job(x, rng, depth + 1);
            }
        }
        _ => {}
    }
}

/// Job files with their settings damaged: what an older version wrote, or a file edited by hand.
#[test]
fn damaged_jobs_do_no_harm() {
    quiet_panics();
    let mut rng = Rng(0xA076_1D64_78BD_642F);
    let mut faults = Faults::default();
    let mut tried = 0;
    // the example jobs, and one of each machine made from the sample drawings
    let mut jobs: Vec<(String, serde_json::Value)> = Vec::new();
    for (name, text) in [("avoid_example", include_str!("../samples/avoid_example.bicam")), ("collision_example", include_str!("../samples/collision_example.bicam")), ("next_tool_example", include_str!("../samples/next_tool_example.bicam")), ("order_example", include_str!("../samples/order_example.bicam"))] {
        jobs.push((name.to_string(), serde_json::from_str(text).expect("a sample job")));
    }
    let plate = cam::dxf::parse(include_str!("../samples/plate.dxf")).unwrap();
    let shaft = cam::dxf::parse(include_str!("../samples/shaft.dxf")).unwrap();
    let mut every = Job { geometry: plate.clone(), ops: cam::OpKind::ALL.iter().chain(&[cam::OpKind::Probe, cam::OpKind::ToolSet]).map(|k| cam::Op::new(*k)).collect(), ..Default::default() };
    every.place();
    jobs.push(("every milling toolpath".into(), serde_json::to_value(&every).unwrap()));
    let mut wire = Job { geometry: plate.clone(), ops: vec![cam::Op::new(cam::OpKind::Contour), cam::Op { side: cam::Side::Inside, wire_passes: 3, ..cam::Op::new(cam::OpKind::Contour) }], wire: Some(Default::default()), ..Default::default() };
    wire.place();
    jobs.push(("wire".into(), serde_json::to_value(&wire).unwrap()));
    for kind in cam::torch::TorchKind::ALL {
        let mut torch = Job { geometry: plate.clone(), ops: vec![cam::Op::new(cam::OpKind::Contour), cam::Op { side: cam::Side::Inside, ..cam::Op::new(cam::OpKind::Contour) }], torch: Some(cam::torch::TorchJob::new(kind)), ..Default::default() };
        torch.place();
        jobs.push((format!("{kind:?}"), serde_json::to_value(&torch).unwrap()));
    }
    let mut t = cam::turn::TurnJob::default();
    t.rebuild(&shaft);
    t.ops = cam::turn::TurnKind::ALL.iter().map(|k| cam::turn::TurnOp::new(*k)).collect();
    jobs.push(("lathe".into(), serde_json::to_value(Job { turn: Some(t), ..Default::default() }).unwrap()));

    for round in 0..rounds(60) {
        for (name, value) in &jobs {
            let mut value = value.clone();
            if round > 0 {
                damage_job(&mut value, &mut rng, 0);
            }
            let text = value.to_string();
            let show = || text.clone();
            tried += 1;
            // (a file the program cannot read at all is turned away, which is right)
            let Some(Ok(mut job)) = faults.run("open a job", &show, || serde_json::from_value::<Job>(value.clone())) else { continue };
            if faults.run(&format!("{name}: place"), &show, || job.place()).is_none() {
                continue;
            }
            work_a_job(&mut faults, name, &job, &show);
            // an undamaged job posts a program its own checker passes
            if round == 0 {
                let posted = cam::post(&job);
                let dialect = if job.turn.is_some() { Dialect::Lathe } else { Dialect::Fanuc };
                let a = analyze_with(&posted.text, &Options { dialect, rapid_rate: 5000.0 }, all_checks());
                for d in a.diagnostics.iter().filter(|d| d.severity == Severity::Error) {
                    faults.add(format!("{name}: its own program has an error: {}", d.message), &format!("line {}\n{}", d.line + 1, posted.text));
                }
            }
        }
    }
    faults.report("damaged jobs", tried);
}

/// Runs one program again, whole: `HAMMER_REPLAY=file` (the file a failed or killed run left, its first line
/// being what was tried), with `HAMMER_DIALECT` if not Fanuc. Does nothing otherwise.
#[test]
fn replay_a_program() {
    let Ok(file) = std::env::var("HAMMER_REPLAY") else { return };
    let all = std::fs::read_to_string(&file).expect("the file to replay");
    let text = all.split_once('\n').map_or("", |x| x.1).to_string();
    // (a job file, not a program)
    if text.trim_start().starts_with('{') {
        let mut job: Job = serde_json::from_str(&text).expect("a job");
        eprintln!("opened; out of reason: {:?}", job.out_of_reason());
        job.place();
        eprintln!("placed: stock box {:?}; out of reason: {:?}", job.stock_box, job.out_of_reason());
        let posted = cam::post(&job);
        eprintln!("posted: {} lines, notes {:?}", posted.text.lines().count(), posted.notes);
        let scan = cam::collide::scan(&job, &posted);
        eprintln!("collisions: {}", scan.hits.len());
        return;
    }
    let dialect = match std::env::var("HAMMER_DIALECT").as_deref() {
        Ok("lathe") => Dialect::Lathe,
        Ok("generic") => Dialect::Generic,
        Ok("linuxcnc") => Dialect::LinuxCnc,
        Ok("grbl") => Dialect::Grbl,
        Ok("marlin") => Dialect::Marlin,
        _ => Dialect::Fanuc,
    };
    let opt = Options { dialect, rapid_rate: 5000.0 };
    if std::env::var("HAMMER_FIX").is_ok() {
        let check = |t: &str| analyze_with(t, &opt, all_checks()).diagnostics;
        let first = bicam::gcode::fix::fix_all(&text, &check);
        eprintln!("fix all: {} then {}; did {:?}", first.before, first.after, first.done);
        let again = bicam::gcode::fix::fix_all(&first.text, &check);
        eprintln!("again: {} then {}; did {:?}", again.before, again.after, again.done);
        for d in check(&again.text).iter().filter(|d| bicam::gcode::fix::fixable(d)) {
            eprintln!("  still fixable, line {}: {}", d.line + 1, d.message);
        }
        for (n, l) in again.text.lines().enumerate().filter(|(_, l)| l.contains('N')).take(60) {
            eprintln!("  {:>3} {}", n + 1, l.chars().take(50).collect::<String>());
        }
        return;
    }
    let a = analyze_with(&text, &opt, all_checks());
    eprintln!("checked: {} messages, {} moves, bounds {:?}", a.diagnostics.len(), a.segments.len(), a.stats.bounds);
    let made = cam::recreate::from_program(&text, &a, "replay");
    eprintln!("recreated: {}", made.is_some());
    if let Some(made) = made {
        let j = &made.job;
        eprintln!("job: {} toolpaths, stock box {:?}, model {} triangles", j.ops.len(), j.stock_box, j.geometry.model.as_ref().map_or(0, |m| m.tris.len()));
        let posted = cam::post(j);
        eprintln!("posted: {} lines", posted.text.lines().count());
        let scan = cam::collide::scan(j, &posted);
        eprintln!("collisions: {}", scan.hits.len());
    }
}
