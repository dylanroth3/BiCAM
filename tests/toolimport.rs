//! Tool lists from other programs read into BiCAM's tools: a Fusion 360 library (plain and zipped), a table
//! saved from a spreadsheet, and the library written as such a table and read back.
//!
//! `tests/data/fusion_layout.json` and `.tools` are a made-up library in the layout Fusion 360 exports, made
//! by `tests/data/make_fusion.py`.

use bicam::stock::{Insert, LibraryTool, ToolKind};
use bicam::toolimport::{self, Imported, Read};

fn file(name: &str) -> Vec<u8> {
    std::fs::read(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(name)).unwrap_or_else(|e| panic!("{name}: {e}"))
}

fn other(bytes: &[u8]) -> Imported {
    match toolimport::read(bytes).expect("the list is read") {
        Read::Other(got) => got,
        Read::Own(_) => panic!("taken for one of BiCAM's own libraries"),
    }
}

fn tool<'a>(got: &'a Imported, name: &str) -> &'a LibraryTool {
    got.tools.iter().find(|t| t.name == name).unwrap_or_else(|| panic!("no {name} among {:?}", got.tools.iter().map(|t| &t.name).collect::<Vec<_>>()))
}

#[test]
fn a_fusion_library_comes_in_as_tools() {
    let got = other(&file("fusion_layout.json"));
    assert_eq!(got.from, "Fusion 360");
    // ---- 36 entries: 30 tools, one with no diameter, two lathe tools, a holder and two heads that cut nothing ----
    assert_eq!((got.tools.len(), got.unreadable, got.lathe, got.not_tools, got.inch), (30, 1, 2, 3, 1));
    for (name, kind, diameter) in [
        ("10 FLAT 3FL", ToolKind::Flat, 10.0),
        ("6 BALL", ToolKind::Ball, 6.0),
        ("12 BULL R1", ToolKind::BullNose, 12.0),
        ("12 CHAMFER 90", ToolKind::ChamferMill, 12.0),
        ("50 FACE", ToolKind::FaceMill, 50.0),
        ("6 TAPER 3 DEG", ToolKind::Tapered, 6.0),
        ("R2 CORNER ROUND", ToolKind::CornerRound, 10.0),
        ("20 DOVETAIL", ToolKind::Dovetail, 20.0),
        ("8 LOLLIPOP", ToolKind::Lollipop, 8.0),
        ("25 X 4 SLOT", ToolKind::TSlot, 25.0),
        ("M10 X 1.5 THREAD MILL", ToolKind::ThreadMill, 7.9),
        ("6.8 DRILL", ToolKind::Drill, 6.8),
        ("10 SPOT 90", ToolKind::SpotDrill, 10.0),
        ("3.15 CENTRE DRILL", ToolKind::CentreDrill, 8.0),
        ("M8 COUNTERBORE", ToolKind::Counterbore, 15.0),
        ("16 COUNTERSINK 90", ToolKind::Countersink, 16.0),
        ("10 H7 REAMER", ToolKind::Reamer, 10.0),
        ("20 BORING BAR", ToolKind::BoringBar, 20.0),
        ("M8 X 1.25 TAP", ToolKind::Tap, 8.0),
        ("M6 TAP LH", ToolKind::Tap, 6.0),
        ("6 PROBE", ToolKind::Probe, 6.0),
        // (a type with no like here; and one this program has not heard of, told by its words)
        ("FORM CUTTER", ToolKind::Flat, 12.0),
        ("6 BACK CHAMFER", ToolKind::ChamferMill, 6.0),
        // (filed as a flat end mill, with a radius on its corner)
        ("8 FLAT R0.5", ToolKind::BullNose, 8.0),
    ] {
        let t = tool(&got, name);
        assert_eq!((t.shape.kind, t.shape.diameter), (kind, diameter), "{name}");
    }
    // ---- angles: a drill's across its point; a chamfer mill's from the lean of one side ----
    assert_eq!(tool(&got, "6.8 DRILL").shape.point_angle, 135.0);
    assert_eq!(tool(&got, "10 SPOT 90").shape.point_angle, 90.0);
    assert_eq!(tool(&got, "3.15 CENTRE DRILL").shape.point_angle, 60.0);
    assert_eq!(tool(&got, "12 CHAMFER 90").shape.point_angle, 90.0);
    assert_eq!(tool(&got, "6 BACK CHAMFER").shape.point_angle, 90.0);
    assert_eq!(tool(&got, "16 COUNTERSINK 90").shape.point_angle, 90.0);
    assert_eq!((tool(&got, "6 TAPER 3 DEG").shape.taper, tool(&got, "6 TAPER 3 DEG").shape.corner), (3.0, 0.5));
    assert_eq!(tool(&got, "20 DOVETAIL").shape.taper, 30.0);
    assert_eq!(tool(&got, "12 BULL R1").shape.corner, 1.0);
    assert_eq!(tool(&got, "R2 CORNER ROUND").shape.corner, 2.0);
    // ---- lengths, with how far it sticks out as Fusion has it: the length below the holder ----
    let flat = tool(&got, "10 FLAT 3FL");
    assert_eq!((flat.body.flute_len, flat.body.shank_dia, flat.body.stickout, flat.body.measured), (22.0, 10.0, 30.0, true));
    let half = tool(&got, "1/2 FLAT 4FL");
    assert_eq!((half.shape.diameter, half.body.flute_len, half.body.shank_dia, half.body.stickout), (12.7, 31.75, 12.7, 38.1));
    assert_eq!(tool(&got, "PID-26").shape.diameter, 5.0);
    // ---- two called "STUB" are told apart by their size and type; a name that is one tool's alone is left ----
    assert_eq!(tool(&got, "3 mm end mill, STUB").shape.kind, ToolKind::Flat);
    assert_eq!(tool(&got, "3 mm ball mill, STUB").shape.kind, ToolKind::Ball);
    assert!(!got.tools.iter().any(|t| t.name == "STUB"));
    // (and two of one name, size and type keep it: there is nothing in those to tell them apart by)
    assert_eq!(got.tools.iter().filter(|t| t.name == "JOBBER").map(|t| t.body.flute_len).collect::<Vec<_>>(), [30.0, 50.0]);
    for t in &got.tools {
        assert!(t.shape.diameter > 0.0 && t.body.flute_len > 0.0 && t.body.stickout >= t.body.flute_len && t.body.shank_dia > 0.0, "{t:?}");
    }
    // ---- what is said of it ----
    assert_eq!(got.nearest.iter().map(|n| n.0.as_str()).collect::<Vec<_>>(), ["slot mill", "form mill", "back chamfer deburr"]);
    assert_eq!(got.unproved, 21);
    let notes = got.notes().join("\n");
    for say in ["1 tool given in inches is now in millimetres", "2 lathe tools left out: a Fusion 360 lathe tool", "3 entries left out that are not a cutting tool", "1 tool left out for having no diameter", "Fusion 360's slot mill came in as the nearest type here, T-slot cutter", "21 tools of a type other than end mills", "Holders are not brought in"] {
        assert!(notes.contains(say), "no “{say}” in:\n{notes}");
    }

    // ---- zipped, as a .tools file, it is the same library ----
    let zipped = other(&file("fusion_layout.tools"));
    assert_eq!(zipped.tools, got.tools);
    assert_eq!((zipped.lathe, zipped.not_tools, zipped.unreadable), (2, 3, 1));
}

/// A table saved from a spreadsheet: columns known by their headings in any order, inches or millimetres by the
/// heading, the cell or a column of units, and the type from the type column or the tool's name.
#[test]
fn a_table_of_tools_comes_in_as_tools() {
    let text = "\
Tool,Description,Type,DIA (in),LOC (in),Shank (in),OAL (in),Corner Radius (in),Flutes,Angle
1,\"1/4\"\" 3FL END MILL, STUB\",End Mill,0.25,0.5,0.25,2.5,,3,
2,1/8 BALL,Ball Nose,1/8,0.25,1/8,1 1/2,,2,
3,3/8 BULL .030R,End Mill,0.375,0.75,0.375,2.5,0.03,4,
4,SPOT DRILL 1/2 X 90,Spot Drill,0.5,0.5,0.5,3,,2,90
5,#7 DRILL,Jobber,0.201,2.4,0.201,3.6,,2,118
6,NO SIZE,End Mill,,1,,,,,

7,WIDGET,Whatsit,0.5,1,0.5,3,,,
";
    let got = other(text.as_bytes());
    assert_eq!((got.tools.len(), got.unreadable, got.inch, got.unitless, got.lathe), (6, 1, 6, 0, 0));
    // (the name is the description, not the tool's number: "Description" comes before "Tool" among its headings)
    let stub = tool(&got, "1/4\" 3FL END MILL, STUB");
    assert_eq!((stub.shape.kind, stub.shape.diameter, stub.body.flute_len, stub.body.shank_dia), (ToolKind::Flat, 6.35, 12.7, 6.35));
    assert!(stub.body.stickout >= 12.7 && stub.body.stickout <= 63.5, "{:?}", stub.body);
    let ball = tool(&got, "1/8 BALL");
    assert_eq!((ball.shape.kind, ball.shape.diameter, ball.body.flute_len), (ToolKind::Ball, 3.175, 6.35));
    assert!(ball.body.stickout <= 38.1, "no further out than it is long: {:?}", ball.body);
    let bull = tool(&got, "3/8 BULL .030R");
    assert_eq!((bull.shape.kind, bull.shape.corner), (ToolKind::BullNose, 0.762));
    let spot = tool(&got, "SPOT DRILL 1/2 X 90");
    assert_eq!((spot.shape.kind, spot.shape.point_angle), (ToolKind::SpotDrill, 90.0));
    // (a type that says nothing, so the name is gone by; and neither says anything, so it is an end mill)
    assert_eq!(tool(&got, "#7 DRILL").shape.kind, ToolKind::Drill);
    assert_eq!(tool(&got, "WIDGET").shape.kind, ToolKind::Flat);
    assert_eq!(got.nearest.iter().map(|n| (n.0.as_str(), n.1)).collect::<Vec<_>>(), [("Jobber", "drill"), ("Whatsit", "end mill")]);
    let notes = got.notes().join("\n");
    for say in ["6 tools given in inches are now in millimetres", "1 tool left out for having no diameter", "Type “Jobber” came in as the nearest type here, drill", "6 tools gave no stick-out: each has a starting figure to correct"] {
        assert!(notes.contains(say), "no “{say}” in:\n{notes}");
    }

    // ---- semicolons between the cells and commas in the figures, as a spreadsheet set to German saves it; no
    // unit anywhere, so millimetres; both a millimetre and an inch column, so the millimetre one ----
    let german = other("Name;Durchmesser;Dia;Flute length;Stick-out;Type\r\nFräser 6;x;6,5;13,25;30;end mill\r\nBohrer;;8,5;40;;drill\r\n".as_bytes());
    assert_eq!((german.tools.len(), german.unitless, german.inch), (2, 2, 0));
    assert_eq!((german.tools[0].name.as_str(), german.tools[0].shape.diameter, german.tools[0].body.flute_len, german.tools[0].body.stickout), ("Fräser 6", 6.5, 13.25, 30.0));
    assert!(german.notes().join("\n").contains("2 tools gave no unit: their sizes were taken to be in millimetres"));
    // (a heading's unit is its column's, whatever the row's own unit: the row's is for columns that give none)
    let both = other("name,dia_in,dia_mm,loc mm,shank,unit\nA,0.25,6.35,12,6,\nB,0.5,,12,0.5,in\nC,,10,20,10,mm\n".as_bytes());
    assert_eq!(both.tools.iter().map(|t| (t.shape.diameter, t.body.flute_len, t.body.shank_dia)).collect::<Vec<_>>(), [(6.35, 12.0, 6.0), (12.7, 12.0, 12.7), (10.0, 20.0, 10.0)]);
    assert_eq!((both.inch, both.unitless), (1, 1));
    // (a tab between the cells, a unit in the cell itself, and the mark some programs start a file with)
    let tabs = other("\u{feff}Name\tDiameter\tFlute\nA\t1/2\"\t1.25 in\nB\t12 mm\t30mm\n".as_bytes());
    assert_eq!(tabs.tools.iter().map(|t| (t.shape.diameter, t.body.flute_len)).collect::<Vec<_>>(), [(12.7, 31.75), (12.0, 30.0)]);
    assert_eq!((tabs.inch, tabs.unitless), (1, 0));

    // ---- what is not a list of tools is refused in words ----
    for not in ["", "just some words\nand more\n", "name,type\nA,drill\n", "{\"tools\": []}", "G0 X0 Y0\nM30\n"] {
        let said = toolimport::read(not.as_bytes()).expect_err(not);
        assert!(!said.is_empty(), "{not:?}");
    }
    assert!(toolimport::read(b"name,type\nA,drill\n").unwrap_err().contains("column of diameters"));
    assert!(toolimport::read(b"PK\x03\x04 not really a zip").unwrap_err().contains("not a Fusion 360 tool library"));
}

/// The library written as a table and read back is the library, to the last figure; and BiCAM's own .json is
/// known for what it is.
#[test]
fn the_library_as_a_table_reads_back_as_itself() {
    let mut library = LibraryTool::starter_set();
    library.extend(LibraryTool::examples());
    // (names a table has to take care with, a lathe tool with its insert, and figures with long tails)
    let mut odd = LibraryTool::new("1/4\" end mill, \"stub\"", 6.35, ToolKind::Flat);
    odd.body.flute_len = 25.4 / 3.0;
    odd.body.holder_len = 0.0;
    odd.body.life = 45.0;
    library.push(odd);
    let mut turn = LibraryTool::new("CNMG 120408; rougher", 12.0, ToolKind::TurnTool);
    turn.shape.insert = Insert::V;
    turn.shape.corner = 0.8;
    library.push(turn);
    let mut taper = LibraryTool::new("3° taper\nwith a second line", 6.0, ToolKind::Tapered);
    taper.shape.taper = 3.25;
    taper.shape.corner = 0.5;
    library.push(taper);

    let written = toolimport::to_table(&library);
    assert!(written.starts_with("Name,Type,Diameter (mm),"));
    let back = other(written.as_bytes());
    assert_eq!(back.tools.len(), library.len());
    for (was, is) in library.iter().zip(&back.tools) {
        assert_eq!(was, is);
    }
    assert!(back.notes().is_empty(), "nothing to say of a library read back: {:?}", back.notes());

    let own = serde_json::to_string_pretty(&library).unwrap();
    match toolimport::read(own.as_bytes()).unwrap() {
        Read::Own(tools) => assert_eq!(tools, library),
        Read::Other(_) => panic!("BiCAM's own library taken for another program's"),
    }
}

/// A damaged .tools file is refused or read wrongly, and never brings the program down.
#[test]
fn a_damaged_zip_is_refused() {
    let bytes = file("fusion_layout.tools");
    for keep in [0, 3, 4, 21, 22, 100, bytes.len() / 2, bytes.len() - 1] {
        let _ = toolimport::read(&bytes[..keep]);
    }
    let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
    let mut next = || {
        seed ^= seed << 13;
        seed ^= seed >> 7;
        seed ^= seed << 17;
        seed
    };
    for round in 0..800 {
        let mut damaged = bytes.clone();
        // (half the rounds at its end, where the list of what is in it is)
        let from = if round % 2 == 0 { damaged.len() - 120 } else { 4 };
        for _ in 0..1 + round % 3 {
            let at = from + (next() as usize) % (damaged.len() - from);
            damaged[at] = (next() & 0xff) as u8;
        }
        let _ = toolimport::read(&damaged);
    }
}

/// To try a list of your own: `BICAM_TOOLS=/path/to/list cargo test --test toolimport your_own -- --ignored --nocapture`
#[test]
#[ignore]
fn your_own_list() {
    let path = std::env::var("BICAM_TOOLS").expect("set BICAM_TOOLS to the file's path");
    let got = other(&std::fs::read(&path).expect("the file is read"));
    for t in &got.tools {
        println!("{:<44} {:<18} dia {:<8} corner {:<6} angle {:<5} taper {:<4} flute {:<8} shank {:<7} stick-out {}", t.name, t.shape.kind.name(), t.shape.diameter, t.shape.corner, t.shape.point_angle, t.shape.taper, t.body.flute_len, t.body.shank_dia, t.body.stickout);
    }
    println!("{} tools from {}; {}", got.tools.len(), got.from, got.notes().join(" "));
}
