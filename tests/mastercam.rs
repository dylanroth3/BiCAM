//! A Mastercam tool library (`.tooldb`) read into BiCAM's tools.
//!
//! `tests/data/mastercam_layout.tooldb` is a made-up library in the layout Mastercam 2022 writes, made by
//! `tests/data/make_tooldb.py`: one tool of each type, some odd ones, and enough others to fill several pages.

use bicam::mastercam;
use bicam::stock::ToolKind;

fn library() -> Vec<u8> {
    std::fs::read(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/mastercam_layout.tooldb")).expect("the test library")
}

#[test]
fn a_mastercam_library_comes_in_as_tools() {
    let bytes = library();
    assert!(mastercam::is_database(&bytes));
    let got = mastercam::tools(&bytes).expect("the library is read");
    let tool = |name: &str| got.tools.iter().find(|t| t.name == name).unwrap_or_else(|| panic!("no {name} among {:?}", got.tools.iter().map(|t| &t.name).take(40).collect::<Vec<_>>()));

    // ---- every tool that can be: 150 in the file, less two lathe tools and one with no diameter ----
    assert_eq!((got.tools.len(), got.lathe, got.unreadable, got.inch), (147, 2, 1, 1));
    // (in the order they are in the library)
    assert_eq!(got.tools[0].name, "CENTRE DRILL 3.15");
    assert_eq!(got.tools.last().unwrap().name, "END MILL 30.75 FILLER");

    // ---- each of Mastercam's types as the type it is here ----
    for (name, kind, diameter) in [
        ("CENTRE DRILL 3.15", ToolKind::CentreDrill, 8.0),
        ("SPOT DRILL 10 X 90", ToolKind::SpotDrill, 10.0),
        ("DRILL 6.8", ToolKind::Drill, 6.8),
        ("TAP M8 X 1.25", ToolKind::Tap, 8.0),
        ("TAP M6 LH", ToolKind::Tap, 6.0),
        ("REAMER 10 H7", ToolKind::Reamer, 10.0),
        ("BORING BAR 20", ToolKind::BoringBar, 20.0),
        ("COUNTERBORE M8", ToolKind::Counterbore, 15.0),
        ("COUNTERSINK 16 X 90", ToolKind::Countersink, 16.0),
        ("END MILL 10 FLAT", ToolKind::Flat, 10.0),
        ("END MILL 6 BALL", ToolKind::Ball, 6.0),
        ("CHAMFER MILL 12 X 60", ToolKind::ChamferMill, 12.0),
        ("FACE MILL 50", ToolKind::FaceMill, 50.0),
        ("SLOT MILL 25 X 4", ToolKind::TSlot, 25.0),
        ("RADIUS MILL R2", ToolKind::CornerRound, 10.0),
        ("DOVETAIL 20 X 60", ToolKind::Dovetail, 20.0),
        ("TAPER MILL 6 X 3 DEG", ToolKind::Tapered, 6.0),
        ("LOLLIPOP 8", ToolKind::Lollipop, 8.0),
        ("BULL NOSE 12 R1", ToolKind::BullNose, 12.0),
        ("BLOCK DRILL 30", ToolKind::Drill, 30.0),
        ("ENGRAVER 6 X 60", ToolKind::Engraver, 6.0),
        ("BRAD POINT 8", ToolKind::Drill, 8.0),
        // (a type whose number means nothing here, told by its having a thread's pitch)
        ("THREAD MILL M10 X 1.5", ToolKind::ThreadMill, 7.9),
        // (filed as a flat end mill, with a radius on its corner)
        ("END MILL 8 R0.5", ToolKind::BullNose, 8.0),
    ] {
        let t = tool(name);
        assert_eq!((t.shape.kind, t.shape.diameter), (kind, diameter), "{name}");
    }

    // ---- the angles and radii ----
    assert_eq!(tool("CENTRE DRILL 3.15").shape.point_angle, 60.0);
    assert_eq!(tool("SPOT DRILL 10 X 90").shape.point_angle, 90.0);
    assert_eq!(tool("DRILL 6.8").shape.point_angle, 135.0);
    assert_eq!(tool("COUNTERSINK 16 X 90").shape.point_angle, 90.0);
    assert_eq!(tool("CHAMFER MILL 12 X 60").shape.point_angle, 60.0);
    assert_eq!(tool("ENGRAVER 6 X 60").shape.point_angle, 60.0);
    assert_eq!(tool("BULL NOSE 12 R1").shape.corner, 1.0);
    assert_eq!(tool("END MILL 8 R0.5").shape.corner, 0.5);
    assert_eq!(tool("RADIUS MILL R2").shape.corner, 2.0);
    assert_eq!((tool("TAPER MILL 6 X 3 DEG").shape.taper, tool("TAPER MILL 6 X 3 DEG").shape.corner), (3.0, 0.5));
    assert_eq!(tool("DOVETAIL 20 X 60").shape.taper, 30.0);
    assert_eq!(tool("END MILL 6 BALL").corner_radius(), Some(3.0));

    // ---- the lengths: flute and shank as given; it sticks out no less than its flutes or its shoulder, and no
    // more than it is long ----
    let flat = tool("END MILL 10 FLAT");
    assert_eq!((flat.body.flute_len, flat.body.shank_dia), (22.0, 10.0));
    assert!(flat.body.stickout >= 30.0 && flat.body.stickout <= 72.0 && flat.body.measured, "{:?}", flat.body);
    let drill = tool("DRILL 6.8");
    assert!(drill.body.flute_len == 40.0 && drill.body.stickout >= 45.0 && drill.body.stickout <= 90.0, "{:?}", drill.body);
    for t in &got.tools {
        assert!(t.shape.diameter > 0.0 && t.body.flute_len > 0.0 && t.body.stickout >= t.body.flute_len && t.body.shank_dia > 0.0, "{t:?}");
    }

    // ---- inches to millimetres ----
    let half = tool("1/2 FLAT 4FL");
    assert_eq!((half.shape.diameter, half.body.flute_len, half.body.shank_dia), (12.7, 31.75, 12.7));
    // ---- a tool with no name takes its maker's code; one with a note too long for a page is read whole ----
    assert_eq!(tool("CODE-27").shape.diameter, 5.0);
    assert_eq!(tool("END MILL 4 LONG NOTE").body.flute_len, 11.0);

    // ---- what is said of it afterwards ----
    let nearest: Vec<&str> = got.nearest.iter().map(|n| n.0.as_str()).collect();
    assert_eq!(nearest, ["slot mill", "block drill", "brad point drill", "tool type 30"]);
    assert_eq!(got.unproved, 20);
    let notes = got.notes().join("\n");
    for say in ["1 tool given in inches is now in millimetres", "2 lathe tools left out", "1 tool left out for having no diameter", "Mastercam's slot mill came in as the nearest type here, T-slot", "20 tools of a type other than end mills", "Stick-out and holder"] {
        assert!(notes.contains(say), "no “{say}” in:\n{notes}");
    }
}

/// A file that is not a library, or is a damaged one, is refused in words and never brings the program down.
#[test]
fn a_file_that_is_not_a_library_is_refused() {
    assert!(!mastercam::is_database(b"[]"));
    assert!(mastercam::tools(b"not a database at all").unwrap_err().contains("not a database file"));
    let bytes = library();
    // ---- cut short at every kind of place ----
    for keep in [0, 15, 16, 99, 100, 101, 511, 1024, 1025, 4096, 20_000, bytes.len() - 1] {
        let _ = mastercam::tools(&bytes[..keep]);
    }
    // ---- with bytes changed here and there: read wrongly or refused, either way without a panic ----
    let mut seed = 0x2545_f491_4f6c_dd1d_u64;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for round in 0..600 {
        let mut damaged = bytes.clone();
        // (early rounds in the first pages, where the headings and the list of tables are)
        let within = if round < 200 { 2048 } else { damaged.len() as u64 };
        for _ in 0..1 + round % 4 {
            let at = (next() % within) as usize;
            damaged[at] = (next() & 0xff) as u8;
        }
        let _ = mastercam::tools(&damaged);
    }
    // ---- a database that is not a tool library ----
    let mut other = bytes.clone();
    let at = other.windows(6).position(|w| w == b"TlTool").expect("the table's name in the file");
    // (the name of a table it needs, spoilt wherever the list of tables has it)
    let mut i = at;
    while let Some(found) = other[i..].windows(10).position(|w| w == b"TlToolMill") {
        other[i + found + 2] = b'x';
        i += found + 10;
    }
    assert!(mastercam::tools(&other).unwrap_err().contains("not a Mastercam tool library"));
}

/// To try a library of your own: `BICAM_TOOLDB=/path/to/your.tooldb cargo test --test mastercam your_own -- --ignored --nocapture`
#[test]
#[ignore]
fn your_own_library() {
    let path = std::env::var("BICAM_TOOLDB").expect("set BICAM_TOOLDB to the library's path");
    let got = mastercam::tools(&std::fs::read(&path).expect("the file is read")).expect("the library is read");
    for t in &got.tools {
        println!("{:<44} {:<18} dia {:<8} corner {:<6} angle {:<5} taper {:<4} flute {:<8} shank {:<7} stick-out {}", t.name, t.shape.kind.name(), t.shape.diameter, t.shape.corner, t.shape.point_angle, t.shape.taper, t.body.flute_len, t.body.shank_dia, t.body.stickout);
    }
    println!("{} tools; {}", got.tools.len(), got.notes().join(" "));
}
