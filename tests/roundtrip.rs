//! Round trips over the sample programs: a program opened in the CAM layout is
//! recreated as a job, and the job posted again. The program's own toolpaths
//! cannot run into a model that was made from them, and what is posted again
//! must be much the same work. Each of these failed before 2026-12-06.

use bicam::cam::{self, Job};
use bicam::gcode::interp::{MoveKind, Options};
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
    /// A program that works on more than one work offset or pallet comes back with a setup for each:
    /// what the setups after the first post, each checked.
    rest: Vec<(cam::Posted, Analysis)>,
}

impl Trip {
    /// What every setup of the job posts, each with its check.
    fn all(&self) -> impl Iterator<Item = (&cam::Posted, &Analysis)> {
        std::iter::once((&self.posted, &self.again)).chain(self.rest.iter().map(|r| (&r.0, &r.1)))
    }
}

fn trip(name: &str) -> Trip {
    let text = sample(name);
    let lathe = bicam::gcode::detect_machine(&bicam::gcode::parse::parse_program(&text)) == Some(bicam::gcode::MachineKind::Lathe);
    let opened = check(&text, lathe);
    let made = cam::recreate::from_program(&text, &opened, name).unwrap_or_else(|| panic!("{name} is not recreated"));
    let posted = cam::post(&made.job);
    let again = check(&posted.text, made.job.turn.is_some());
    // the program as it was opened, looked through against the job: setup by setup, each against the moves
    // made on its own work offset and pallet
    let as_opened = cam::Posted { text, notes: vec![], summary: vec![], gain: None };
    let mut hits: Vec<String> = Vec::new();
    let mut rest = Vec::new();
    let mut job = made.job.clone();
    for k in 0..made.stations.len().max(1) {
        let station = made.stations.get(k).map(|s| (s.pallet, s.wcs));
        if k > 0 {
            job.activate(k);
            let posted = cam::post(&job);
            let again = check(&posted.text, job.turn.is_some());
            rest.push((posted, again));
        }
        hits.extend(cam::collide::scan_station(&job, &as_opened, station).hits.iter().map(|h| format!("setup {}: {}", k + 1, h.says())));
    }
    Trip { opened, made, posted, again, hits, rest }
}

/// A program's own toolpaths do not collide with, or cut into, the model made from them.
#[test]
fn a_recreated_job_finds_no_fault_with_its_own_program() {
    for name in ["mill.nc", "mastercam.nc", "recreate_example.nc", "grbl.nc", "pallets.nc", "two_offsets.nc", "lathe.nc", "lathe_wrong_order.nc", "mill_turn.nc", "wire_punch.nc", "laser_sheet.nc", "plasma_sheet.nc", "waterjet_sheet.nc", "two_ends.nc", "driven_tools.nc", "camshaft.nc", "swiss_pin.nc", "swiss_long_shaft.nc", "swiss_two_channels.nc", "citizen_m32_pin.nc"] {
        let t = trip(name);
        assert!(t.hits.is_empty(), "{name}: collisions in the program as opened: {:?}", t.hits);
        for (posted, again) in t.all() {
            let into: Vec<&String> = posted.notes.iter().filter(|n| n.contains("into the model")).collect();
            assert!(into.is_empty(), "{name}: {into:?}");
            assert_eq!(again.count(Severity::Error), 0, "{name}: errors in what is posted again: {:?}", again.diagnostics.iter().filter(|d| d.severity == Severity::Error).map(|d| &d.message).collect::<Vec<_>>());
        }
    }
}

/// A sliding headstock's program that takes a new hold of its bar part of the way along comes back as a job
/// for the whole length of the part, set to re-grip, and what it posts again does so too.
#[test]
fn a_re_gripped_program_comes_back_whole() {
    use bicam::cam::turn::TurnKind;
    let t = trip("swiss_long_shaft.nc");
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    assert!(turn.swiss.on && turn.swiss.again && turn.swiss.regrip, "{:?}", turn.swiss);
    // the part is 350 mm long, though no Z in the program is over the headstock's 200 mm: what comes after the new
    // hold is put where it is on the part
    assert!(sample("swiss_long_shaft.nc").lines().filter(|l| !l.starts_with('(')).flat_map(|l| l.split_whitespace()).filter_map(|w| w.strip_prefix('Z').and_then(|v| v.parse::<f64>().ok())).all(|z| z <= 200.0));
    assert!((turn.bar_radius() - 5.0).abs() < 1e-6 && (turn.length() - 350.0).abs() < 0.1, "{} {}", turn.bar_radius(), turn.length());
    for (z, r) in [(-75.0, 3.0), (-225.0, 4.0), (-325.0, 5.0)] {
        assert!((turn.radius(z) - r).abs() < 0.02, "radius {:.3} at Z{z}", turn.radius(z));
    }
    assert!(t.made.notes.iter().any(|n| n.starts_with("The program takes a new hold of the bar once")), "{:?}", t.made.notes);
    assert_eq!(turn.ops.first().map(|o| o.kind), Some(TurnKind::BarFeed));
    assert_eq!(turn.ops.last().map(|o| o.kind), Some(TurnKind::PartOff));
    // posted again: it takes a new hold too, and nothing is said against it
    assert!(t.posted.notes.is_empty(), "{:?}", t.posted.notes);
    assert!(t.posted.text.contains("( RE-GRIPPED: FROM HERE Z IS ") && t.posted.text.ends_with("M99\n%\n"), "{}", t.posted.text);
    assert_eq!(t.again.count(Severity::Error), 0);
    let reach = |a: &Analysis| a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).flat_map(|s| [s.from[0], s.to[0]]).fold(f64::MAX, f64::min);
    assert!((reach(&t.opened) - reach(&t.again)).abs() < 0.6, "{} {}", reach(&t.opened), reach(&t.again));
}

/// The notes of a recreated job that are for the user to act on (something to set, work not made again) are told
/// from those that say how the program was read: the box at the head of the list keeps the first in view and
/// folds the rest away.
#[test]
fn the_notes_to_act_on_are_told_from_the_rest() {
    let look = |name: &str| -> Vec<String> { trip(name).made.notes.iter().filter(|n| cam::recreate::needs_a_look(n)).cloned().collect() };
    // (how a program was read: nothing to act on)
    for name in ["citizen_m32_pin.nc", "swiss_two_channels.nc", "mill.nc", "lathe.nc", "pallets.nc"] {
        assert!(look(name).is_empty(), "{name}: {:?}", look(name));
        assert!(trip(name).made.notes.len() >= 2, "{name}");
    }
    // (something to set, or something only roughly made again)
    for (name, tells) in [("laser_sheet.nc", "How thick the stock is cannot be told"), ("grbl.nc", "Some tools are not given a size"), ("five_axis.nc", "The program turns or tilts the part")] {
        let found = look(name);
        assert!(found.len() == 1 && found[0].starts_with(tells), "{name}: {found:?}");
    }
    for told in ["2 toolpaths with driven tools are not made again (T5, T6): what they cut cannot be told", "Nothing could be made again from the moves on G55", "The program works on 9 work offsets or pallets, too many to make a setup of each: it is followed as if it were one"] {
        assert!(cam::recreate::needs_a_look(told), "{told}");
    }
    assert!(!cam::recreate::needs_a_look("Material the program cuts off from the part (offcuts round it, the slug out of a window) is left out of the model"));
}

/// The part of a program from the line that begins its last channel: the sub-spindle's work. The numbers its
/// toolpaths are given are left out, since a job that has more toolpaths in front numbers them on.
fn last_channel(text: &str) -> Vec<String> {
    let lines: Vec<&str> = text.lines().collect();
    let from = lines.iter().rposition(|l| l.starts_with('$')).expect("a program in channels");
    lines[from..].iter().map(|l| match l.strip_prefix("( TOOLPATH ").and_then(|r| r.split_once(": ")) {
        Some((_, rest)) => format!("( TOOLPATH: {rest}"),
        None => l.to_string(),
    }).collect()
}

/// A program that hands its part over to the sub-spindle comes back as a job that does: the hand-over is in the
/// list where the program has it, the toolpaths after it are the back's, and the part is the part, not a rod
/// the size of the drill that goes into its back. Before 2026-12-15 the hand-over was not made again: the face
/// and the hole at the back came back as work at the front, the model as a 4 mm rod, and the job's own program
/// as six collisions and two toolpaths out of order.
fn handed_over(name: &str) -> Trip {
    use bicam::cam::turn::TurnKind::*;
    let t = trip(name);
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    assert!(turn.swiss.on && turn.swiss.again && turn.swiss.channels && turn.swiss.wait_from == 1, "{name}: {:?}", turn.swiss);
    // ---- the list: the part picked up before it is cut off, taken over after, its back worked on, and back ----
    let kinds: Vec<_> = turn.ops.iter().map(|o| o.kind).collect();
    assert_eq!(kinds, vec![BarFeed, Face, Rough, Finish, Rough, Finish, Rough, Finish, SubPickup, PartOff, SubReturn, Face, Drill, MainSpindle], "{name}");
    assert_eq!((0..kinds.len()).filter(|k| turn.on_back(*k)).collect::<Vec<_>>(), vec![11, 12, 13], "{name}");
    assert_eq!(t.made.summary.len(), kinds.len(), "{name}");
    assert!(t.made.summary[8].is_none() && t.made.summary[9].is_some() && t.made.summary[10].is_none() && t.made.summary[12].is_some() && t.made.summary[13].is_none(), "{name}: {:?}", t.made.summary);
    // ---- the part: 80 long to its back face, with half a millimetre left there at the cut-off; its diameters
    // as they are turned, and the 4 mm hole 12 deep in its back and nowhere else ----
    let near = |a: f64, b: f64| (a - b).abs() < 0.06;
    assert!(near(turn.length(), 80.0) && near(turn.back_stock, 0.5), "{name}: {} {}", turn.length(), turn.back_stock);
    assert!(near(turn.radius(-5.0), 3.0) && near(turn.radius(-50.0), 4.0) && near(turn.radius(-79.5), 5.0), "{name}: {} {} {}", turn.radius(-5.0), turn.radius(-50.0), turn.radius(-79.5));
    assert!(near(turn.bore_radius(-79.0), 2.0) && near(turn.bore_radius(-68.5), 2.0) && near(turn.bore_radius(-67.0), 0.0) && near(turn.bore_radius(-10.0), 0.0), "{name}");
    let drill = &turn.ops[12];
    assert!(near(drill.depth, 12.0) && near(drill.width, 4.0) && drill.tool == 32 && drill.tool_name == "4MM DRILL", "{name}: {} {} {} {}", drill.depth, drill.width, drill.tool, drill.tool_name);
    // ---- what is said: that it was handed over, and nothing of an order gone wrong ----
    assert!(t.made.notes.iter().any(|n| n.starts_with("The program hands the part over to the sub-spindle") && n.contains("Back to main spindle") && n.contains("two channels") && n.contains("0.5 mm is left")), "{name}: {:?}", t.made.notes);
    assert!(!t.made.notes.iter().any(|n| n.contains("is not made again")), "{name}: {:?}", t.made.notes);
    assert!(cam::order::check(&t.made.job).is_empty(), "{name}: {:?}", cam::order::check(&t.made.job));
    // ---- the checks: nothing found in the program as it was opened, nor in what the job posts; and it is said
    // that the sub-spindle's work was not followed ----
    assert!(t.hits.is_empty(), "{name}: {:?}", t.hits);
    for posted in [cam::Posted { text: sample(name), notes: vec![], summary: vec![], gain: None }, cam::post(&t.made.job)] {
        let scan = cam::collide::scan(&t.made.job, &posted);
        assert!(scan.hits.is_empty(), "{name}: {:?}", scan.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        assert!(scan.skipped.iter().any(|s| s.starts_with("Work on the sub-spindle")), "{name}: {:?}", scan.skipped);
    }
    // ---- posted again, the sub-spindle's channel is line for line the program's ----
    assert_eq!(last_channel(&t.posted.text), last_channel(&sample(name)), "{name}");
    assert_eq!(t.again.count(Severity::Error), 0, "{name}");
    t
}

/// A two-channel program comes back with its hand-over to the sub-spindle, and posts its second channel again.
#[test]
fn a_two_channel_program_comes_back_with_its_hand_over() {
    let t = handed_over("swiss_two_channels.nc");
    assert_eq!(t.opened.count(Severity::Error), 0);
    assert!(t.posted.text.contains("\n$1\n") && t.posted.text.contains("\n$2\n") && !t.posted.text.contains("\n$3\n"));
    // (the drill in the back of the part is drawn there: 68 to 80 mm along, and every move of it is the back's)
    assert!(t.opened.segments.iter().any(|s| s.kind != MoveKind::Rapid && s.to[2].abs() < 1e-6 && (s.to[0] + 68.0).abs() < 1e-6 && s.back), "{:?}", t.opened.segments.iter().filter(|s| s.kind != MoveKind::Rapid && s.to[2].abs() < 1e-6).map(|s| s.to[0]).collect::<Vec<_>>());
    assert!(t.opened.segments.iter().filter(|s| s.back).all(|s| s.tool == 31 || s.tool == 32) && t.opened.segments.iter().filter(|s| s.tool == 32).all(|s| s.back));
    assert_eq!(t.opened.stats.back_face, Some(-80.0));
    // ---- what is wrong at the main spindle is still found, and on the toolpath it is in: a rapid into the bar in
    // the third stretch that is roughed is the third Rough turn's, the seventh in the list, not the first's ----
    let text = sample("swiss_two_channels.nc");
    let third = "( ROUGH TURN, 40 TO 60 MM ALONG )\nT0101\nG50 S3000\nG96 S200 M3\nG0 Z39.5 M8\n";
    assert_eq!(text.matches(third).count(), 1);
    let bad = text.replace(third, &format!("{third}G0 Z70.\nG0 X6.\nG0 X14.\nG0 Z39.5\n"));
    let scan = cam::collide::scan(&t.made.job, &cam::Posted { text: bad, notes: vec![], summary: vec![], gain: None });
    let hits: Vec<_> = scan.hits.iter().map(|h| (h.kind, h.toolpath.as_str(), h.op)).collect();
    assert_eq!(hits, vec![(cam::collide::HitKind::RapidInStock, "Rough turn", Some(6))], "{:?}", scan.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
}

/// A program worded for a Citizen comes back as a job for that lathe, and is posted in its words again.
#[test]
fn a_citizen_program_comes_back_as_a_job_for_that_lathe() {
    let t = handed_over("citizen_m32_pin.nc");
    // (BiCAM reads the program it wrote: the spindle named with its speed, the channels, the Citizen's own codes)
    assert_eq!((t.opened.count(Severity::Error), t.opened.count(Severity::Warning)), (0, 0), "{:?}", t.opened.diagnostics.iter().map(|d| (d.line + 1, &d.message)).collect::<Vec<_>>());
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    assert!(turn.wording.make() == 1 && !turn.wording.proved && turn.swiss.on && turn.swiss.again, "{:?}", turn.wording);
    assert!(turn.chuck_open == "M7" && turn.sub_close == "M15" && turn.ch2_head == "$3" && turn.max_rpm == 8000.0);
    assert!(t.made.notes.iter().any(|n| n.starts_with("The program is worded for a Citizen Cincom M32 (type V)")), "{:?}", t.made.notes);
    // (speeds come back as the turns a minute the program has)
    assert!(turn.ops.iter().any(|o| (o.rpm - 6370.0).abs() < 1.0), "{:?}", turn.ops.iter().map(|o| o.rpm).collect::<Vec<_>>());
    // (the 4 mm hole in the back of the part is drawn there: 68 to 80 mm along)
    assert!(t.opened.segments.iter().any(|s| s.kind != MoveKind::Rapid && s.to[2].abs() < 1e-6 && (s.to[0] + 68.0).abs() < 1e-6));
    // ---- posted again: the Citizen's words, every channel, and still unproved ----
    let text = &t.posted.text;
    assert!(text.contains("( POST: CITIZEN CINCOM M32 )") && text.contains("\n$1\nG40 G97 G99\n") && text.contains("\n$2\nG999\n") && text.contains("\n$3\n"), "{text}");
    assert!(text.contains("M3 S1=6370") && text.contains(" M52") && !text.contains("G96") && !text.contains("M8\n"), "{text}");
    assert!(t.posted.notes.iter().any(|n| n.starts_with("Post: the codes of the Citizen Cincom M32 (type V) post have not been proved")), "{:?}", t.posted.notes);
    assert_eq!(t.again.count(Severity::Error), 0);
}

/// What is posted from a recreated milling job is much the same work as the program it came from.
#[test]
fn a_recreated_milling_job_posts_much_the_same_work() {
    for name in ["mill.nc", "mastercam.nc", "recreate_example.nc", "grbl.nc", "pallets.nc", "two_offsets.nc"] {
        let t = trip(name);
        // (all the setups together: a program that does two parts comes back as a setup for each)
        let (was, now) = (t.opened.stats.feed_len, t.all().map(|p| p.1.stats.feed_len).sum::<f64>());
        assert!(now > was * 0.75 && now < was * 1.25, "{name}: {was:.0} mm of cutting became {now:.0}");
        for (_, again) in t.all() {
            assert_eq!(again.count(Severity::Warning), 0, "{name}: {:?}", again.diagnostics.iter().filter(|d| d.severity == Severity::Warning).map(|d| &d.message).collect::<Vec<_>>());
        }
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

/// Work with driven tools is made again where it can be told from the program: holes in the end, holes across
/// the part, flats on the end. The chuck is put behind where they work. (Before 2026-12-06 none of it was.)
#[test]
fn driven_tool_work_on_a_lathe_is_made_again() {
    use bicam::cam::turn::TurnKind;
    let t = trip("mill_turn.nc");
    let turn = t.made.job.turn.as_ref().unwrap();
    assert!(turn.chuck_z().0 < -30.0, "the jaws begin at Z{}", turn.chuck_z().0);
    let op = |kind: TurnKind| turn.ops.iter().find(|o| o.kind == kind).unwrap_or_else(|| panic!("no {:?} among {:?}", kind, turn.ops.iter().map(|o| o.kind).collect::<Vec<_>>()));
    // the hexagon on the end: six flats 36 mm across, 8 deep in one cut, with a 10 mm cutter, its corners where the program has them
    let hex = op(TurnKind::Flats);
    assert_eq!((hex.count, hex.width, hex.depth, hex.cut_depth, hex.feed_min, hex.rpm, hex.tool), (6, 10.0, 8.0, 8.0, 200.0, 2500.0, 8), "{:?}", hex.name);
    assert!((hex.across - 36.0).abs() < 0.011 && (hex.angle.rem_euclid(60.0) - 30.0).abs() < 0.011, "{} across, at {}", hex.across, hex.angle);
    // four holes in the end on a 20 mm circle, the first at 45 degrees, 12 deep, pecked by 4
    let end = op(TurnKind::EndDrill);
    assert_eq!((end.count, end.circle, end.angle, end.depth, end.peck, end.feed_min, end.rpm, end.width, end.tool, end.tap), (4, 20.0, 45.0, 12.0, 4.0, 80.0, 3000.0, 6.0, 6, false));
    // two holes across the collar at Z-30, drilled from its 46 mm diameter down to 24: 11 deep
    let cross = op(TurnKind::CrossDrill);
    assert_eq!((cross.count, cross.at_z, cross.angle, cross.peck, cross.feed_min, cross.width, cross.tool, cross.y_off), (2, -30.0, 0.0, 4.0, 60.0, 6.0, 7, 0.0));
    assert!((cross.depth - 11.0).abs() < 0.06, "{}", cross.depth);
    // in the program's own order, after the turning
    assert_eq!(turn.ops.iter().map(|o| o.kind).filter(|k| TurnKind::LIVE.contains(k)).collect::<Vec<_>>(), vec![TurnKind::Flats, TurnKind::EndDrill, TurnKind::CrossDrill]);
    assert!(t.made.notes.iter().any(|n| n.contains("driven tools") && n.contains("made again from the program's own lines")), "{:?}", t.made.notes);
    assert!(!t.made.notes.iter().any(|n| n.contains("not made again")), "{:?}", t.made.notes);
    // Posted again from the job, it is the same work: the hexagon's corners, the ring of holes, the cross holes.
    let again = &t.posted.text;
    // (the hexagon is gone round from the same corner, X26.558 Y0, in the same direction)
    assert!(again.contains("G1 X26.5581 Y0. F200.\nG1 X13.2791 Y23.\nG1 X-13.2791 Y23.\n"), "{again}");
    for line in ["G17 G112", "G0 X20. Y0. Z5. C45.", "G83 Z-12. R-3. Q4. F80.", "C135.", "C225.", "C315.", "G0 Z-30.", "G87 X24. R-3. Q4. F60.", "C180."] {
        assert!(again.contains(line), "{line} is not in what is posted again:\n{again}");
    }
    assert!(t.posted.notes.iter().all(|n| !n.contains("do not fit") && !n.contains("no smaller") && !n.contains("past the end")), "{:?}", t.posted.notes);
}

/// A keyway milled along the part with a driven tool is made again as a keyway: where it is, how long, how
/// deep and at what angle. (Before 2026-12-06 it was named as left out.)
#[test]
fn a_keyway_milled_on_a_lathe_is_made_again() {
    // the mill-turn sample with a keyway milled along the collar in place of its cross holes
    let text = sample("mill_turn.nc");
    let (head, tail) = text.split_once("N445").unwrap();
    let tail = tail.split_once("N490").unwrap().1;
    let keyway = "N445 G0 X60. C90.\nN450 G0 Z-24.\nN455 G0 X48.\nN460 G1 X40. F30.\nN470 G1 Z-36. F60.\nN480 G0 X60.\nN490";
    let text = format!("{head}{keyway}{tail}").replace("TWO CROSS HOLES THROUGH THE COLLAR", "KEYWAY ALONG THE COLLAR");
    let opened = check(&text, true);
    let made = cam::recreate::from_program(&text, &opened, "keyed").expect("a lathe job");
    let turn = made.job.turn.as_ref().unwrap();
    let key = turn.ops.iter().find(|o| o.kind == bicam::cam::turn::TurnKind::Keyway).unwrap_or_else(|| panic!("no keyway: {:?}", made.notes));
    // along the 46 mm collar from Z-24 to Z-36, 3 deep (to the 40 diameter), at 90 degrees, in one level
    assert_eq!((key.name.as_str(), key.count, key.angle, key.at_z, key.to_z, key.feed_min), ("Keyway along the collar", 1, 90.0, -24.0, -36.0, 60.0));
    assert!((key.depth - 3.0).abs() < 0.01 && (key.cut_depth - 3.0).abs() < 0.01 && key.slot == 0.0 && key.sweep == 0.0, "{} {}", key.depth, key.cut_depth);
    assert!(!made.notes.iter().any(|n| n.contains("not made again")), "{:?}", made.notes);
    // posted from the job, it is cut to the same depth along the same stretch
    let posted = cam::post(&made.job).text;
    assert!(posted.contains("G1 X40. F") && posted.contains("G1 Z-36. F60."), "{posted}");
}

/// Work with a driven tool that is none of the shapes a job has is named as left out: here a pocket milled
/// to one side of the centre line.
#[test]
fn driven_tool_work_that_cannot_be_told_is_said_to_be_left_out() {
    let text = sample("mill_turn.nc");
    let (head, tail) = text.split_once("N445").unwrap();
    let tail = tail.split_once("N490").unwrap().1;
    let pocket = "N445 G0 X60. Y2. C90.\nN450 G0 Z-24.\nN455 G0 X48.\nN460 G1 X42. F30.\nN465 G1 Y6. F60.\nN470 G1 Z-36.\nN475 G1 Y2.\nN478 G1 Z-24.\nN480 G0 X60.\nN485 G0 Y0.\nN490";
    let text = format!("{head}{pocket}{tail}").replace("TWO CROSS HOLES THROUGH THE COLLAR", "POCKET OFF THE CENTRE LINE");
    let opened = check(&text, true);
    let made = cam::recreate::from_program(&text, &opened, "pocketed").expect("a lathe job");
    let turn = made.job.turn.as_ref().unwrap();
    use bicam::cam::turn::TurnKind;
    assert!(turn.ops.iter().all(|o| !matches!(o.kind, TurnKind::Keyway | TurnKind::SidePocket | TurnKind::SideFlat | TurnKind::CrossDrill)), "{:?}", turn.ops.iter().map(|o| (&o.name, o.kind)).collect::<Vec<_>>());
    assert!(made.notes.iter().any(|n| n.contains("not made again") && n.contains("Pocket off the centre line")), "{:?}", made.notes);
    assert_eq!(made.summary.len(), turn.ops.len());
    // (and what can be told still is)
    assert!(turn.ops.iter().any(|o| o.kind == TurnKind::Flats) && turn.ops.iter().any(|o| o.kind == TurnKind::EndDrill));
}

/// The sample programs for what could not be made again before 2026-12-06 come back as the test notes say:
/// a lathe program on two work offsets as two setups, each with its own bar; keyways, side flats, a side
/// pocket and a slot on the face as those toolpaths; and free-form milling as a toolpath over a 3D model.
#[test]
fn the_samples_of_what_was_left_out_are_made_again() {
    use bicam::cam::turn::TurnKind;
    // ---- both ends of a shaft, on G54 and G55
    let t = trip("two_ends.nc");
    let job = &t.made.job;
    assert_eq!(job.setups.iter().map(|s| (s.name.as_str(), s.wcs)).collect::<Vec<_>>(), vec![("G54", 54), ("G55", 55)], "{:?}", t.made.notes);
    let ends: Vec<&bicam::cam::turn::TurnJob> = job.setups.iter().map(|s| s.turn.as_ref().expect("a lathe setup")).collect();
    // a 36 bar turned to 32 for 25 mm; a 30 bar turned to 26 for 10 mm
    let near = |a: f64, b: f64| (a - b).abs() < 0.06;
    assert!(near(ends[0].bar_radius(), 18.0) && near(ends[0].radius(-10.0), 16.0) && near(ends[0].radius(-30.0), 18.0), "{} {} {}", ends[0].bar_radius(), ends[0].radius(-10.0), ends[0].radius(-30.0));
    assert!(near(ends[1].bar_radius(), 15.0) && near(ends[1].radius(-5.0), 13.0) && near(ends[1].radius(-12.0), 15.0), "{} {} {}", ends[1].bar_radius(), ends[1].radius(-5.0), ends[1].radius(-12.0));
    assert!(ends.iter().all(|e| e.ops.len() == 1 && e.ops[0].kind == TurnKind::Rough));
    // each posts on its own offset, with its own toolpath
    assert!(t.posted.text.contains("\nG54\n") && t.rest[0].0.text.contains("\nG55\n") && t.rest[0].0.text.contains("ROUGH BACK") && !t.posted.text.contains("ROUGH BACK"));
    // ---- a keyway, flats on the side, a pocket and a slot on the face
    let t = trip("driven_tools.nc");
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    assert!(!t.made.notes.iter().any(|n| n.contains("not made again")), "{:?}", t.made.notes);
    let find = |k: TurnKind| turn.ops.iter().find(|o| o.kind == k).unwrap_or_else(|| panic!("no {k:?}: {:?}", turn.ops.iter().map(|o| (&o.name, o.kind)).collect::<Vec<_>>()));
    let (key, flats, pocket, slot) = (find(TurnKind::Keyway), find(TurnKind::SideFlat), find(TurnKind::SidePocket), find(TurnKind::FaceSlot));
    assert!((key.at_z, key.to_z, key.angle) == (-34.0, -46.0, 90.0) && near(key.depth, 3.0), "{:?}", (key.at_z, key.to_z, key.angle, key.depth));
    assert!((flats.at_z, flats.to_z) == (-34.0, -46.0) && near(flats.across, 24.0), "{:?}", (flats.at_z, flats.to_z, flats.across));
    assert!((pocket.at_z, pocket.to_z, pocket.angle) == (-33.0, -47.0, 270.0) && near(pocket.span, 12.0) && near(pocket.depth, 2.0), "{:?}", (pocket.at_z, pocket.to_z, pocket.angle, pocket.span, pocket.depth));
    assert!(near(slot.circle, 12.0) && near(slot.sweep, 120.0) && near(slot.depth, 2.0), "{:?}", (slot.circle, slot.sweep, slot.depth));
    assert!(t.made.job.geometry.model.is_none());
    // ---- free-form milling: a cam on a shaft, made from a 3D model
    let t = trip("camshaft.nc");
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    assert!(t.made.job.geometry.model.is_some() && t.made.notes.iter().any(|n| n.contains("3D model")), "{:?}", t.made.notes);
    let free = turn.ops.iter().find(|o| o.kind == TurnKind::FreeForm).expect("free-form milling");
    assert!(near(free.stepover, 0.5), "{}", free.stepover);
    assert!(!t.made.notes.iter().any(|n| n.contains("not made again")), "{:?}", t.made.notes);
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

/// The toolpaths made again from the sample mill programs cut what is drawn, and are not said to differ from it.
/// The example jobs are sound but for one thing, which is said: each has a 5 mm drill for the plate's 6 mm holes.
#[test]
fn sound_jobs_are_not_said_to_differ_from_their_drawing() {
    let mut wrong = Vec::new();
    for name in ["avoid_example.bicam", "collision_example.bicam", "next_tool_example.bicam", "order_example.bicam"] {
        let mut job: Job = serde_json::from_str(&sample(name)).unwrap();
        job.place();
        let said = cam::drawing::check(&job);
        assert!(said.len() == 1 && said[0].1.contains("is 5 mm and makes 4 holes drawn 6 mm"), "{name}: {said:?}");
    }
    for name in ["mill.nc", "recreate_example.nc", "mastercam.nc", "grbl.nc", "two_offsets.nc", "pallets.nc", "checks_example.nc"] {
        let made = trip(name).made;
        let mut job = made.job.clone();
        for k in 0..made.stations.len().max(1) {
            if k > 0 {
                job.activate(k);
            }
            wrong.extend(cam::drawing::check(&job).into_iter().map(|(_, n)| n).chain(cam::drawing::shared_numbers(&job)).map(|n| format!("{name}, setup {}: {n}", k + 1)));
        }
    }
    assert!(wrong.is_empty(), "{wrong:#?}");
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

/// A program that works on two work offsets, or on two pallets, makes two parts: each comes back as a setup
/// of its own, with its own toolpaths, on its own part. (Before 2026-12-06 they came back laid over each
/// other, as one part that was never made.)
#[test]
fn each_work_offset_and_each_pallet_comes_back_as_its_own_setup() {
    for (name, setups, offsets) in [("two_offsets.nc", ["G54", "G55"], [54, 55]), ("pallets.nc", ["Pallet 1", "Pallet 2"], [54, 54])] {
        let t = trip(name);
        let job = &t.made.job;
        assert_eq!(job.setups.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), setups, "{name}");
        assert_eq!(job.setups.iter().map(|s| s.wcs).collect::<Vec<_>>(), offsets, "{name}");
        assert_eq!(t.made.stations.len(), 2, "{name}");
        assert!(t.made.notes[0].contains("each is made again as a setup of its own"), "{name}: {:?}", t.made.notes);
        // the plate has its two slots and its hole, the boss or ring its two cuts and its hole: and no more
        let kinds = |k: usize| job.setups[k].ops.iter().map(|o| o.kind).collect::<Vec<_>>();
        for k in 0..2 {
            assert_eq!(kinds(k).iter().filter(|o| **o == cam::OpKind::Drill).count(), 1, "{name}, setup {}: {:?}", k + 1, kinds(k));
            assert!(kinds(k).iter().any(|o| *o == cam::OpKind::Contour), "{name}, setup {}: {:?}", k + 1, kinds(k));
            // each toolpath says how much the program cuts in it
            assert_eq!(t.made.stations[k].summary.len(), job.setups[k].ops.len(), "{name}");
        }
        // two parts, drawn apart: nothing of one lies over the other
        let model = job.source.as_ref().and_then(|g| g.model.as_ref()).expect("a model");
        let (lo, hi) = model.bounds().unwrap();
        let by = job.setups[1].placement.picked_xy[0];
        assert!(by >= 80.0 && hi[0] - lo[0] > 100.0, "{name}: moved {by}, {:?} {:?}", lo, hi);
        // (the plate is 70 long from X5: nothing of the other part, nor of its cuts, is within 10 mm of it)
        assert!(model.tris.iter().flatten().all(|p| p[0] < 75.01 || p[0] > 85.0), "{name}");
        // Each setup has its own part alone, and its own stock round it: not one stock round them both.
        // (Before 2026-12-06 there was one, and a 3D toolpath of either setup worked over both parts.)
        let whole = hi[0] - lo[0];
        let mut k_job = job.clone();
        let mut widths = Vec::new();
        for k in 0..2 {
            k_job.activate(k);
            let (slo, shi) = k_job.stock_box.expect("a stock");
            let (mlo, mhi) = k_job.geometry.model.as_ref().and_then(|m| m.bounds()).expect("the setup's part");
            assert!((0..3).all(|a| (slo[a] - mlo[a]).abs() < 1e-6 && (shi[a] - mhi[a]).abs() < 1e-6), "{name}, setup {}: stock {:?} {:?}, part {:?} {:?}", k + 1, slo, shi, mlo, mhi);
            assert!(k_job.placement.only.is_some() && k_job.geometry.part_xy.is_some(), "{name}");
            // every toolpath's outlines are its own part's
            assert!(k_job.ops.iter().flat_map(|o| o.chains.iter()).all(|c| k_job.geometry.owns(*c)), "{name}, setup {}", k + 1);
            widths.push(shi[0] - slo[0]);
        }
        assert!(widths[0] + widths[1] < whole - 5.0 && widths.iter().all(|w| *w > 20.0), "{name}: {widths:?} of {whole}");
        // Each setup has its zero where the program has it. The plate's hole is drilled at X40 Y20 of its own
        // offset, the other part's at X40 Y25 of its own: so each setup posts.
        let mut j = job.clone();
        for (k, at) in [[40.0, 20.0], [40.0, 25.0]].into_iter().enumerate() {
            j.activate(k);
            let holes: Vec<[f64; 2]> = j.ops.iter().filter(|o| o.kind == cam::OpKind::Drill).flat_map(|o| o.chains.iter()).filter_map(|c| j.geometry.holes.iter().find(|h| h.chain == Some(*c))).map(|h| h.at).collect();
            assert_eq!(holes.len(), 1, "{name}, setup {}", k + 1);
            assert!((holes[0][0] - at[0]).abs() < 1e-6 && (holes[0][1] - at[1]).abs() < 1e-6, "{name}, setup {}: {:?}", k + 1, holes);
            let posted = cam::post(&j);
            assert!(posted.text.contains(&format!("X{}. Y{}.", at[0], at[1])), "{name}, setup {}:\n{}", k + 1, posted.text);
            assert!(posted.text.contains(&format!("G{}", offsets[k])), "{name}");
        }
    }
}

/// A recreated plasma, laser or waterjet job pierces where the program does: in the scrap, a lead-in away
/// from the part's line. (Before 2026-12-06 it pierced on the line, which marks the part.)
#[test]
fn a_recreated_sheet_job_pierces_in_the_scrap() {
    for name in ["plasma_sheet.nc", "laser_sheet.nc", "waterjet_sheet.nc"] {
        let t = trip(name);
        let job = &t.made.job;
        let torch = job.torch.as_ref().expect("a torch job");
        assert!(torch.lead > 0.5, "{name}: lead-in {}", torch.lead);
        assert_eq!(job.ops.iter().map(|o| o.side).collect::<Vec<_>>(), vec![cam::Side::Inside, cam::Side::Outside], "{name}");
        // in what is posted again, every cut is begun off the outline it cuts, by the lead-in and half the kerf
        let mut pierced = 0;
        let mut cutting = false;
        for s in &t.again.segments {
            let flat = (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]) > 1e-9;
            if s.kind == bicam::gcode::interp::MoveKind::Rapid {
                cutting = false;
            } else if flat {
                if !cutting {
                    let off = job.geometry.chains.iter().filter(|c| c.closed).map(|c| c.distance([s.from[0], s.from[1]])).fold(f64::MAX, f64::min);
                    assert!((off - (torch.lead + torch.kerf / 2.0)).abs() < 0.05, "{name}: pierced {off:.3} mm from the line");
                    pierced += 1;
                }
                cutting = true;
            }
        }
        assert_eq!(pierced, 2, "{name}");
        // and as much is cut as the program cuts
        let (was, now) = (t.opened.stats.feed_len, t.again.stats.feed_len);
        assert!((now - was).abs() < was * 0.01, "{name}: {was:.1} mm of cutting became {now:.1}");
    }
}

/// A sliding headstock's program comes back as a sliding headstock's job: its bar as big as the program says,
/// fed on against the cut-off blade, each stretch of roughing and finishing beginning where the program has it,
/// and as much turned bar allowed back into the bushing as the program itself draws back. What it posts again
/// is a sliding headstock's program with no fault found in it.
#[test]
fn a_sliding_headstock_program_comes_back_as_one() {
    use bicam::cam::turn::TurnKind;
    let t = trip("swiss_pin.nc");
    let turn = t.made.job.turn.as_ref().expect("a lathe job");
    assert!(turn.swiss.on && turn.swiss.again && turn.swiss.bushing, "{:?}", turn.swiss);
    // the 10 mm bar is left as it came from 60 mm along: nothing cuts at it, and the program's remark says how big it is
    assert!((turn.bar_radius() - 5.0).abs() < 1e-6 && (turn.length() - 80.0).abs() < 0.1, "{} {}", turn.bar_radius(), turn.length());
    for (z, r) in [(-25.0, 3.0), (-45.0, 4.0), (-70.0, 5.0)] {
        assert!((turn.radius(z) - r).abs() < 0.02, "radius {:.3} at Z{z}", turn.radius(z));
    }
    assert!((turn.face_stock - 1.0).abs() < 1e-6, "{}", turn.face_stock);
    let kinds: Vec<TurnKind> = turn.ops.iter().map(|o| o.kind).collect();
    assert_eq!(kinds, [TurnKind::BarFeed, TurnKind::Face, TurnKind::Rough, TurnKind::Finish, TurnKind::Thread, TurnKind::Rough, TurnKind::Finish, TurnKind::Rough, TurnKind::Finish, TurnKind::PartOff]);
    // each stretch is a toolpath under its own name, beginning and ending where the program has it
    assert!(turn.ops.iter().all(|o| !o.name.to_lowercase().contains("along")), "{:?}", turn.ops.iter().map(|o| &o.name).collect::<Vec<_>>());
    let runs: Vec<(f64, f64)> = turn.ops.iter().filter(|o| matches!(o.kind, TurnKind::Rough | TurnKind::Finish)).map(|o| (o.start, o.length)).collect();
    for (got, want) in runs.iter().zip([(0.0, 20.0), (0.0, 20.0), (19.5, 40.0), (20.0, 39.8), (39.5, 60.0), (39.8, 60.0)]) {
        assert!((got.0 - want.0).abs() < 0.06 && (got.1 - want.1).abs() < 0.06, "{runs:?}");
    }
    // the program goes back 20.2 mm to finish what it has just roughed: that much is allowed, and said
    assert!((turn.swiss.back_max - 21.0).abs() < 1e-6, "{}", turn.swiss.back_max);
    assert!(t.made.notes.iter().any(|n| n.contains("sliding headstock's")) && t.made.notes.iter().any(|n| n.contains("draws 20.2 mm of turned bar back")) && t.made.notes.iter().any(|n| n.starts_with("A Bar feed is put first")), "{:?}", t.made.notes);
    // posted again: a sliding headstock's program that goes round, with nothing to say against it
    let text = &t.posted.text;
    assert!(t.posted.notes.is_empty(), "{:?}", t.posted.notes);
    assert!(text.contains("( SWISS: Z+ FEEDS THE BAR OUT") && text.ends_with("M99\n%\n") && text.contains("T0606\nG0 X-1.\nM11\nG4 P0.5\nG0 Z-1.\nM10\n"), "{text}");
    assert_eq!(t.again.count(Severity::Error), 0);
    // and it is the same work: as far along the bar, and every stretch still begun behind what is finished
    let far = |a: &Analysis| a.segments.iter().filter(|s| s.kind != bicam::gcode::interp::MoveKind::Rapid).map(|s| s.from[0].min(s.to[0])).fold(f64::MAX, f64::min);
    assert!((far(&t.opened) - far(&t.again)).abs() < 0.01, "{} {}", far(&t.opened), far(&t.again));
    assert!(text.contains("( ROUGH TURN )\nT0101\nG50 S3000\nG96 S200 M3\nG0 Z19. M8\n") && text.contains("( FINISH TURN )\nT0202\nG50 S3000\nG96 S250 M3\nG0 Z39.8 M8\n"), "{text}");
}

/// The solid of a program that hands its part over is cut from behind once it has: the hole in the back of the
/// part is as deep as it is drilled and no deeper, and the tools drawing back behind the part run into nothing,
/// the bar the part was cut from being somewhere else by then. Before 2026-12-17 the solid cut every move as at
/// the main spindle: the drill bored the pin through to its front face, and three rapid moves behind the part
/// were counted as cutting into the bar.
#[test]
fn the_solid_of_a_handed_over_part_is_cut_from_its_back() {
    use bicam::stock::{guess_lathe_tools, paint_of, LatheCut, LatheStock};
    let near = |a: f64, b: f64| (a - b).abs() < 0.06;
    for name in ["citizen_m32_pin.nc", "swiss_two_channels.nc"] {
        let t = handed_over(name);
        for (which, text) in [("as opened", sample(name)), ("posted from the job", t.posted.text.clone())] {
            let a = check(&text, true);
            let back = a.stats.back_face.expect("a back face");
            assert!(near(back, -80.0), "{name} {which}: {back}");
            assert!(a.segments.iter().any(|s| s.back) && a.segments.iter().any(|s| !s.back), "{name} {which}");
            // (cut as the viewer cuts it: each move with its own tool, the approach before the first cut left out)
            let tools = guess_lathe_tools(&a.lines, &text);
            let mut stock = LatheStock::new(-100.0, 0.5, 5.0, 2010);
            let first = a.segments.iter().position(|s| s.kind != MoveKind::Rapid).unwrap();
            for (k, s) in a.segments.iter().enumerate() {
                if s.kind == MoveKind::Rapid && k < first {
                    continue;
                }
                let before = stock.rapid_hits;
                stock.paint = paint_of(s.tool);
                stock.cut_at((s.from[2], s.from[0]), (s.to[2], s.to[0]), LatheCut::for_tool(tools.get(&s.tool).copied().unwrap_or_default()), s.kind == MoveKind::Rapid, Some(back).filter(|_| s.back));
                assert_eq!(stock.rapid_hits, before, "{name} {which}, line {} T{}: {:?} -> {:?}", s.line + 1, s.tool, s.from, s.to);
            }
            assert!(stock.handed, "{name} {which}");
            // ---- the hole: 4 mm, from the back face 12 deep, and nowhere else ----
            let (outer, bore) = (|z: f64| stock.at(z).0, |z: f64| stock.at(z).1);
            assert!(near(bore(-79.0), 2.0) && near(bore(-68.5), 2.0), "{name} {which}: {} {}", bore(-79.0), bore(-68.5));
            assert!(near(bore(-67.0), 0.0) && near(bore(-40.0), 0.0) && near(bore(-1.0), 0.0), "{name} {which}: {} {} {}", bore(-67.0), bore(-40.0), bore(-1.0));
            // ---- the part: all of it there, to its back face; and none of the bar behind it ----
            assert!(near(outer(-5.0), 3.0) && near(outer(-50.0), 4.0) && near(outer(-79.5), 5.0), "{name} {which}: {} {} {}", outer(-5.0), outer(-50.0), outer(-79.5));
            assert!(near(outer(-81.0), 0.0) && near(outer(-86.0), 0.0) && near(outer(-95.0), 0.0), "{name} {which}: {} {} {}", outer(-81.0), outer(-86.0), outer(-95.0));
        }
    }
}
