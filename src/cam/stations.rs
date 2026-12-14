//! The same part held at more than one station of a fixture: the program is
//! written for the first station, with marks in it that say where each
//! toolpath starts, what calls its tool and where its moves begin, and is
//! then written out again here with every toolpath made at every station.
//!
//! A station is reached either by a work offset of its own (the moves stay
//! as they are and G54 becomes G55, G56 ...) or by adding how far it is from
//! the first to every X and Y.

use crate::gcode::transform::{change_wcs, geometry, Geometry};

/// A toolpath starts: `(<<T)`, with the number of its tool.
pub const OPEN: &str = "(<<";
/// What follows calls the toolpath's tool and goes to its first point.
pub const WITH_TOOL: &str = "(-A)";
/// What follows goes to its first point with the tool that is already in the spindle.
pub const SAME_TOOL: &str = "(-B)";
/// The toolpath's own moves follow.
pub const MOVES: &str = "(--)";
/// The toolpath ends.
pub const CLOSE: &str = "(>>)";
/// The spindle is left with no tool that can be taken as being in it.
pub const NO_TOOL: &str = "(!T-)";
/// The spindle is left with this tool in it: `(!T12)`.
pub const TOOL: &str = "(!T";
/// The toolpaths are over: the tool in the spindle, if there is one, is put away here.
pub const END: &str = "(!END)";

/// How a program is written out for every station.
pub struct Spec<'a> {
    /// For each station, the first among them: its work offset (54 to 59), and how far it is from the first.
    pub stations: &'a [(u32, [f64; 2])],
    /// Reached by moving the coordinates; otherwise by a work offset each.
    pub moved: bool,
    /// Each part finished in turn; otherwise each tool does every part before the next is called.
    pub by_part: bool,
    /// What takes the tool up and stops it before another is called.
    pub leave: &'a str,
}

struct Block<'a> {
    tool: u32,
    head: Vec<&'a str>,
    with_tool: Vec<&'a str>,
    same_tool: Vec<&'a str>,
    moves: Vec<&'a str>,
}

enum Item<'a> {
    Line(&'a str),
    Block(usize),
    Tool(Option<u32>),
    End,
}

/// The marked program written out for every station.
pub fn expand(text: &str, spec: &Spec) -> String {
    let mut blocks: Vec<Block> = Vec::new();
    let mut items: Vec<Item> = Vec::new();
    // (0 outside a toolpath; inside one: 1 its heading, 2 with its tool called, 3 with the tool in already, 4 its moves)
    let mut part = 0;
    for line in text.lines() {
        if let Some(tool) = line.strip_prefix(OPEN).and_then(|r| r.strip_suffix(')')).and_then(|t| t.parse().ok()) {
            blocks.push(Block { tool, head: Vec::new(), with_tool: Vec::new(), same_tool: Vec::new(), moves: Vec::new() });
            part = 1;
        } else if part != 0 && line == WITH_TOOL {
            part = 2;
        } else if part != 0 && line == SAME_TOOL {
            part = 3;
        } else if part != 0 && line == MOVES {
            part = 4;
        } else if part != 0 && line == CLOSE {
            items.push(Item::Block(blocks.len() - 1));
            part = 0;
        } else if part != 0 {
            let block = blocks.last_mut().expect("a toolpath is open");
            match part {
                1 => block.head.push(line),
                2 => block.with_tool.push(line),
                3 => block.same_tool.push(line),
                _ => block.moves.push(line),
            }
        } else if line == NO_TOOL {
            items.push(Item::Tool(None));
        } else if line == END {
            items.push(Item::End);
        } else if let Some(tool) = line.strip_prefix(TOOL).and_then(|r| r.strip_suffix(')')).and_then(|t| t.parse().ok()) {
            items.push(Item::Tool(Some(tool)));
        } else {
            items.push(Item::Line(line));
        }
    }
    let count = spec.stations.len().max(1);
    let first = spec.stations.first().map_or(54, |s| s.0).clamp(54, 59);
    let mut out = String::with_capacity(text.len() * count);
    // the tool in the spindle, and the station last named in a remark
    let mut in_spindle: Option<u32> = None;
    let mut said: Option<usize> = None;
    let visit = |out: &mut String, in_spindle: &mut Option<u32>, said: &mut Option<usize>, block: &Block, k: usize| {
        let (wcs, at) = spec.stations.get(k).copied().unwrap_or((first, [0.0, 0.0]));
        let mut t = String::new();
        if count > 1 && *said != Some(k) {
            t.push_str(&format!("( STATION {} OF {}{} )\n", k + 1, count, if spec.moved { String::new() } else { format!(" - G{}", wcs.clamp(54, 59)) }));
            *said = Some(k);
        }
        let mut put = |lines: &[&str]| {
            for l in lines {
                t.push_str(l);
                t.push('\n');
            }
        };
        put(&block.head);
        if *in_spindle != Some(block.tool) {
            if in_spindle.is_some() {
                put(&[spec.leave.trim_end_matches('\n')]);
            }
            put(&block.with_tool);
        } else {
            put(&block.same_tool);
        }
        put(&block.moves);
        *in_spindle = Some(block.tool);
        let t = if k == 0 {
            t
        } else if spec.moved {
            geometry(&t, Geometry::Translate([at[0], at[1], 0.0]), false)
        } else {
            change_wcs(&t, Some((first - 54) as u8), (wcs.clamp(54, 59) - 54) as u8)
        };
        out.push_str(t.trim_end_matches('\n'));
        out.push('\n');
    };
    let mut i = 0;
    while i < items.len() {
        match &items[i] {
            Item::Line(l) => {
                out.push_str(l);
                out.push('\n');
                // (a tool set or a probing cycle between toolpaths: the station is named again after it)
                said = None;
                i += 1;
            }
            Item::Tool(t) => {
                in_spindle = *t;
                i += 1;
            }
            Item::End => {
                if spec.by_part {
                    // every part after the first, each from its first toolpath to its last
                    for k in 1..count {
                        for block in &blocks {
                            visit(&mut out, &mut in_spindle, &mut said, block, k);
                        }
                    }
                }
                if in_spindle.is_some() {
                    out.push_str(spec.leave.trim_end_matches('\n'));
                    out.push('\n');
                }
                said = None;
                i += 1;
            }
            Item::Block(b) => {
                if spec.by_part {
                    visit(&mut out, &mut in_spindle, &mut said, &blocks[*b], 0);
                    i += 1;
                    continue;
                }
                // the toolpaths from here on that the same tool cuts, one after another: all of them at
                // each station in turn, so the tool goes to each part once
                let mut j = i;
                while j < items.len() && matches!(&items[j], Item::Block(c) if blocks[*c].tool == blocks[*b].tool) {
                    j += 1;
                }
                for k in 0..count {
                    for item in &items[i..j] {
                        if let Item::Block(c) = item {
                            visit(&mut out, &mut in_spindle, &mut said, &blocks[*c], k);
                        }
                    }
                }
                i = j;
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn marked() -> String {
        [
            "%", "O1000 (PART)", "G21",
            "(<<1)", "( FACE )", "(-A)", "T1 M6", "G0 G90 G54 X10. Y20. S8000 M3", "G43 H1 Z50. M8", "(-B)", "S8000 M3", "G0 G54 X10. Y20.", "(--)",
            "G0 Z2.", "G1 Z-1. F300.", "G1 X60. F900.", "G2 X70. Y30. I0. J10.", "G0 Z50.", "(>>)",
            "(<<1)", "( SLOT )", "(-A)", "T1 M6", "G0 G90 G54 X5. Y5. S9000 M3", "G43 H1 Z50. M8", "(-B)", "S9000 M3", "G0 G54 X5. Y5.", "(--)",
            "G1 Z-3. F200.", "G1 Y40. F800.", "G0 Z50.", "(>>)",
            "(<<2)", "( DRILL )", "(-A)", "T2 M6", "G0 G90 G54 X30. Y30. S3000 M3", "G43 H2 Z50. M8", "(-B)", "S3000 M3", "G0 G54 X30. Y30.", "(--)",
            "G81 X30. Y30. Z-8. R2. F120.", "G80", "G0 Z50.", "(>>)",
            "(!END)", "M30", "%",
        ].join("\n") + "\n"
    }

    const LEAVE: &str = "M5\nM9\nG91 G28 Z0.\nG90\n";

    #[test]
    fn one_station_gives_the_program_as_it_always_was() {
        let out = expand(&marked(), &Spec { stations: &[(54, [0.0, 0.0])], moved: false, by_part: false, leave: LEAVE });
        let want = [
            "%", "O1000 (PART)", "G21",
            "( FACE )", "T1 M6", "G0 G90 G54 X10. Y20. S8000 M3", "G43 H1 Z50. M8", "G0 Z2.", "G1 Z-1. F300.", "G1 X60. F900.", "G2 X70. Y30. I0. J10.", "G0 Z50.",
            "( SLOT )", "S9000 M3", "G0 G54 X5. Y5.", "G1 Z-3. F200.", "G1 Y40. F800.", "G0 Z50.",
            "( DRILL )", "M5", "M9", "G91 G28 Z0.", "G90", "T2 M6", "G0 G90 G54 X30. Y30. S3000 M3", "G43 H2 Z50. M8", "G81 X30. Y30. Z-8. R2. F120.", "G80", "G0 Z50.",
            "M5", "M9", "G91 G28 Z0.", "G90", "M30", "%",
        ].join("\n") + "\n";
        assert_eq!(out, want);
    }

    #[test]
    fn a_work_offset_each_and_each_tool_does_every_part_before_the_next() {
        let stations = [(54, [0.0, 0.0]), (55, [100.0, 0.0]), (56, [200.0, 0.0])];
        let out = expand(&marked(), &Spec { stations: &stations, moved: false, by_part: false, leave: LEAVE });
        // no mark is left in it, and nothing of the moves is changed but the work offset
        assert!(!out.contains("(<<") && !out.contains("(-") && !out.contains("(>>)") && !out.contains("(!"), "{out}");
        let lines: Vec<&str> = out.lines().collect();
        // each tool is called once, and the first does both its toolpaths at a station before it goes to the next
        assert_eq!(lines.iter().filter(|l| l.ends_with(" M6")).count(), 2);
        let order: Vec<&str> = lines.iter().copied().filter(|l| l.starts_with("( ")).collect();
        assert_eq!(order, [
            "( STATION 1 OF 3 - G54 )", "( FACE )", "( SLOT )", "( STATION 2 OF 3 - G55 )", "( FACE )", "( SLOT )", "( STATION 3 OF 3 - G56 )", "( FACE )", "( SLOT )",
            "( STATION 1 OF 3 - G54 )", "( DRILL )", "( STATION 2 OF 3 - G55 )", "( DRILL )", "( STATION 3 OF 3 - G56 )", "( DRILL )",
        ]);
        // at the second station the same tool goes on: its speed, the station's offset and the first point, no tool call
        let at = lines.iter().position(|l| *l == "( STATION 2 OF 3 - G55 )").unwrap();
        assert_eq!(&lines[at..at + 5], ["( STATION 2 OF 3 - G55 )", "( FACE )", "S8000 M3", "G0 G55 X10. Y20.", "G0 Z2."]);
        // the drill is called at the first station, in G54 again after the last station of the tool before it
        let drill = lines.iter().position(|l| *l == "T2 M6").unwrap();
        assert_eq!(lines[drill + 1], "G0 G90 G54 X30. Y30. S3000 M3");
        assert_eq!(lines.iter().filter(|l| l.starts_with("G81 X30. Y30.")).count(), 3);
        // every toolpath's moves are stated in the station's own offset, and the tool is put away once at the end
        assert_eq!(lines.iter().filter(|l| !l.starts_with('(') && l.contains("G55")).count(), 3);
        assert_eq!(&lines[lines.len() - 6..], ["M5", "M9", "G91 G28 Z0.", "G90", "M30", "%"]);
    }

    #[test]
    fn coordinates_moved_and_each_part_finished_in_turn() {
        let stations = [(54, [0.0, 0.0]), (54, [100.0, -25.5])];
        let out = expand(&marked(), &Spec { stations: &stations, moved: true, by_part: true, leave: LEAVE });
        let lines: Vec<&str> = out.lines().collect();
        let order: Vec<&str> = lines.iter().copied().filter(|l| l.starts_with("( ")).collect();
        assert_eq!(order, ["( STATION 1 OF 2 )", "( FACE )", "( SLOT )", "( DRILL )", "( STATION 2 OF 2 )", "( FACE )", "( SLOT )", "( DRILL )"]);
        // the second part: the drill is put away and the first tool called again, and every X and Y is moved.
        // What is not a place on the part is left alone: the arc's centre from its start, the heights, going home
        let second = lines.iter().position(|l| *l == "( STATION 2 OF 2 )").unwrap();
        assert_eq!(&lines[second..second + 13], [
            "( STATION 2 OF 2 )", "( FACE )", "M5", "M9", "G91 G28 Z0.", "G90", "T1 M6", "G0 G90 G54 X110. Y-5.5 S8000 M3", "G43 H1 Z50. M8",
            "G0 Z2.", "G1 Z-1. F300.", "G1 X160. F900.", "G2 X170. Y4.5 I0. J10.",
        ]);
        assert!(lines.contains(&"G81 X130. Y4.5 Z-8. R2. F120."), "{out}");
        assert!(lines.contains(&"G1 Y14.5 F800."), "{out}");
        assert_eq!(lines.iter().filter(|l| l.ends_with(" M6")).count(), 4);
        // only G54 in it
        assert!(!out.contains("G55"));
    }

    #[test]
    fn a_tool_set_between_toolpaths_is_done_once_and_the_tool_called_again_after_it() {
        let text = [
            "(<<1)", "( FACE )", "(-A)", "T1 M6", "G0 G90 G54 X1. Y1. S100 M3", "G43 H1 Z50.", "(-B)", "S100 M3", "G0 G54 X1. Y1.", "(--)", "G1 X2. F100.", "G0 Z50.", "(>>)",
            "( SET TOOLS )", "T1 M6", "G65 P9000 T1", "G91 G28 Z0.", "G90", "(!T-)",
            "(<<1)", "( SLOT )", "(-A)", "T1 M6", "G0 G90 G54 X3. Y3. S100 M3", "G43 H1 Z50.", "(-B)", "S100 M3", "G0 G54 X3. Y3.", "(--)", "G1 X4. F100.", "G0 Z50.", "(>>)",
            "(!END)", "M30",
        ].join("\n");
        let stations = [(54, [0.0, 0.0]), (55, [50.0, 0.0])];
        let out = expand(&text, &Spec { stations: &stations, moved: false, by_part: false, leave: "M5\nG91 G28 Z0.\nG90\n" });
        let lines: Vec<&str> = out.lines().collect();
        // the tool set is there once, and the toolpath after it calls its tool in full, with no tool put away first
        assert_eq!(lines.iter().filter(|l| **l == "G65 P9000 T1").count(), 1);
        let slot = lines.iter().position(|l| *l == "( SLOT )").unwrap();
        assert_eq!(&lines[slot - 1..slot + 3], ["( STATION 1 OF 2 - G54 )", "( SLOT )", "T1 M6", "G0 G90 G54 X3. Y3. S100 M3"]);
        assert_eq!(lines.iter().filter(|l| **l == "G1 X2. F100.").count(), 2);
        assert_eq!(lines.iter().filter(|l| **l == "G1 X4. F100.").count(), 2);
    }
}
