//! Round trips over the sample programs: a program opened in the CAM layout is
//! recreated as a job, and the job posted again. The program's own toolpaths
//! cannot run into a model that was made from them, and what is posted again
//! must be much the same work. Each of these failed before 2026-12-06.

use bicam::cam::{self, Job};
use bicam::gcode::interp::Options;
use bicam::gcode::reference::Dialect;
use bicam::gcode::{analyze_with, Analysis, Checks, Severity};

fn check(text: &str, lathe: bool) -> Analysis {
    analyze_with(text, &Options { dialect: if lathe { Dialect::Lathe } else { Dialect::Fanuc }, rapid_rate: 5000.0 }, Checks { sequence: true, practice: true })
}

fn sample(name: &str) -> String {
    std::fs::read_to_string(format!("{}/samples/{}", env!("CARGO_MANIFEST_DIR"), name)).unwrap()
}

struct Trip {
    opened: Analysis,
    made: cam::recreate::Recreated,
    posted: cam::Posted,
    again: Analysis,
    /// Collisions found in the program as it was opened, against the recreated job.
    hits: Vec<String>,
}

fn trip(name: &str) -> Trip {
    let text = sample(name);
    let lathe = bicam::gcode::detect_machine(&bicam::gcode::parse::parse_program(&text)) == Some(bicam::gcode::MachineKind::Lathe);
    let opened = check(&text, lathe);
    let made = cam::recreate::from_program(&text, &opened, name).unwrap_or_else(|| panic!("{name} is not recreated"));
    let posted = cam::post(&made.job);
    let again = check(&posted.text, made.job.turn.is_some());
    let hits = cam::collide::scan(&made.job, &cam::Posted { text, notes: vec![], summary: vec![], gain: None }).hits.iter().map(|h| h.says()).collect();
    Trip { opened, made, posted, again, hits }
}

/// A program's own toolpaths do not collide with, or cut into, the model made from them.
#[test]
fn a_recreated_job_finds_no_fault_with_its_own_program() {
    for name in ["mill.nc", "mastercam.nc", "recreate_example.nc", "grbl.nc", "pallets.nc", "two_offsets.nc", "lathe.nc", "lathe_wrong_order.nc", "mill_turn.nc", "wire_punch.nc", "laser_sheet.nc", "plasma_sheet.nc", "waterjet_sheet.nc"] {
        let t = trip(name);
        assert!(t.hits.is_empty(), "{name}: collisions in the program as opened: {:?}", t.hits);
        let into: Vec<&String> = t.posted.notes.iter().filter(|n| n.contains("into the model")).collect();
        assert!(into.is_empty(), "{name}: {into:?}");
        assert_eq!(t.again.count(Severity::Error), 0, "{name}: errors in what is posted again: {:?}", t.again.diagnostics.iter().filter(|d| d.severity == Severity::Error).map(|d| &d.message).collect::<Vec<_>>());
    }
}

/// What is posted from a recreated milling job is much the same work as the program it came from.
#[test]
fn a_recreated_milling_job_posts_much_the_same_work() {
    for name in ["mill.nc", "mastercam.nc", "recreate_example.nc", "grbl.nc", "pallets.nc", "two_offsets.nc"] {
        let t = trip(name);
        let (was, now) = (t.opened.stats.feed_len, t.again.stats.feed_len);
        assert!(now > was * 0.75 && now < was * 1.25, "{name}: {was:.0} mm of cutting became {now:.0}");
        assert_eq!(t.again.count(Severity::Warning), 0, "{name}: {:?}", t.again.diagnostics.iter().filter(|d| d.severity == Severity::Warning).map(|d| &d.message).collect::<Vec<_>>());
    }
}

/// A pocket gone into down a helix is flat work, not 3D work over the whole model.
#[test]
fn a_helical_entry_is_not_taken_for_3d_work() {
    let t = trip("mill.nc");
    assert!(t.made.job.ops.iter().all(|o| !o.kind.is_3d()), "{:?}", t.made.job.ops.iter().map(|o| (o.name.clone(), o.kind)).collect::<Vec<_>>());
}

/// Each drilling toolpath has the holes it drills and no others, with the tool, the cycle and the peck of the program.
#[test]
fn recreated_drilling_keeps_its_own_holes_tool_and_peck() {
    let t = trip("mastercam.nc");
    let j = &t.made.job;
    let op = |name: &str| j.ops.iter().find(|o| o.name.to_lowercase().starts_with(name)).unwrap_or_else(|| panic!("no toolpath {name}: {:?}", j.ops.iter().map(|o| &o.name).collect::<Vec<_>>()));
    // four holes with the first drill, two with the others: never all of them
    assert_eq!(op("drill 4 holes").chains.len(), 4);
    for two in ["spot 2 holes", "drill 2 tap holes", "tap 2 holes", "ream 2 holes"] {
        assert_eq!(op(two).chains.len(), 2, "{two}");
    }
    assert_eq!(op("bore centre hole").chains.len(), 1);
    // a tap taps, and nothing is pecked that the program does not peck (it pecks the tap drill, 0.1 in at a time)
    use bicam::stock::ToolKind;
    assert_eq!(op("tap 2 holes").tool_kind, ToolKind::Tap);
    assert_eq!(op("ream 2 holes").peck, 0.0);
    assert_eq!(op("drill 4 holes").peck, 0.0);
    assert!((op("drill 2 tap holes").peck - 2.54).abs() < 1e-6, "{}", op("drill 2 tap holes").peck);
    assert!(t.posted.text.contains("G84"), "the tap is posted as a tapping cycle");
    // (an inch program: its tools come back in millimetres)
    assert!((op("contour").diameter - 12.7).abs() < 1e-6);
}

/// A program with no tool numbers gives a job whose tools are numbered from 1: never tool 0 and its G43 H0.
#[test]
fn a_program_without_tool_numbers_gets_tool_1() {
    let t = trip("grbl.nc");
    assert!(t.made.job.ops.iter().all(|o| o.tool >= 1));
    assert!(!t.posted.text.contains("H0") && !t.posted.text.contains("T0 "), "{}", t.posted.text);
}

/// A lathe profile with a fillet comes back with its fillet, and the straight before it straight.
#[test]
fn a_recreated_lathe_profile_keeps_its_curves() {
    let t = trip("lathe_wrong_order.nc");
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    // the 30 mm diameter runs level from Z-26 to Z-35, where the fillet up to the 40 begins
    for z in [-26.0, -28.0, -30.0, -32.0, -34.0, -35.0] {
        assert!((turn.radius(z) - 15.0).abs() < 0.04, "radius {:.3} at Z{z}", turn.radius(z));
    }
    assert!(turn.radius(-38.0) > 15.5 && turn.radius(-38.0) < 16.5, "{}", turn.radius(-38.0));
}

/// Work with driven tools is not recreated, and that is said; the chuck is put behind where they work.
#[test]
fn driven_tool_work_on_a_lathe_is_said_to_be_left_out() {
    let t = trip("mill_turn.nc");
    assert!(t.made.notes.iter().any(|n| n.contains("driven tools") && n.contains("not made again")), "{:?}", t.made.notes);
    let turn = t.made.job.turn.as_ref().unwrap();
    assert!(turn.chuck_z().0 < -30.0, "the jaws begin at Z{}", turn.chuck_z().0);
}

/// A rotary program is recreated with a warning that it is only roughly right.
#[test]
fn a_rotary_program_is_said_to_be_only_roughly_recreated() {
    for name in ["four_axis.nc", "five_axis.nc"] {
        let t = trip(name);
        assert!(t.made.notes.iter().any(|n| n.contains("rotary axes")), "{name}: {:?}", t.made.notes);
    }
}

/// The example jobs post programs their own checker has nothing to say about.
#[test]
fn the_example_jobs_post_clean_programs() {
    for name in ["avoid_example.bicam", "collision_example.bicam", "next_tool_example.bicam", "order_example.bicam"] {
        let mut job: Job = serde_json::from_str(&sample(name)).unwrap();
        job.place();
        let a = check(&cam::post(&job).text, false);
        assert!(a.diagnostics.is_empty(), "{name}: {:?}", a.diagnostics.iter().map(|d| (d.line + 1, &d.message)).collect::<Vec<_>>());
    }
}

/// A wire program's skim passes and its side come back, so that posting from the job is the same work.
#[test]
fn a_recreated_wire_job_posts_its_passes_again() {
    let t = trip("wire_punch.nc");
    let op = &t.made.job.ops[0];
    assert_eq!((op.side, op.wire_passes), (cam::Side::Outside, 3));
    let (was, now) = (t.opened.stats.feed_len, t.again.stats.feed_len);
    assert!(now > was * 0.9 && now < was * 1.1, "{was:.0} mm of cutting became {now:.0}");
}
