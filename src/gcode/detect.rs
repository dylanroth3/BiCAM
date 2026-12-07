//! Finding the toolpaths in a program, whatever wrote it, and what each one
//! does: its tool, its speed and feeds, how deep it goes and in what steps,
//! how far it cuts and how long it takes. Where the program carries remarks
//! that say these things outright (BiCAM's own posts write them; see
//! `cam::output::info_header`), they are read; where it does not, they are
//! worked out from the moves themselves.

use super::interp::{MoveKind, MODE_TURN};
use super::Analysis;

/// One toolpath found in a program.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FoundPath {
    pub name: String,
    /// What kind of work it looks to be: "Drilling", "2D milling", "3D milling", "Turning", "Wire cut".
    pub kind: String,
    /// The lines of the program it runs from and to, counted from 0.
    pub from_line: usize,
    pub to_line: usize,
    pub tool: u32,
    pub tool_name: String,
    /// Millimetres, where the program's remarks give it.
    pub diameter: Option<f64>,
    pub rpm: Option<f64>,
    /// The feed most of its cutting is done at, and the feed it goes down at.
    pub feed: Option<f64>,
    pub plunge: Option<f64>,
    /// The deepest and the highest it cuts.
    pub deepest: Option<f64>,
    pub highest: Option<f64>,
    /// How far apart its levels are, where it cuts at more than one.
    pub step_down: Option<f64>,
    pub levels: usize,
    /// Millimetres of cutting and of rapid travel, and seconds.
    pub cut: f64,
    pub rapid: f64,
    pub time: f64,
    /// Where its cutting moves reach: least and greatest corner.
    pub lo: [f64; 3],
    pub hi: [f64; 3],
    /// What the program's own remark says of it, piece by piece, when it has one.
    pub declared: Vec<String>,
}

/// Everything found in a program.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Detected {
    /// What the program says of itself, or what could be worked out: pairs of a name and what it is.
    pub info: Vec<(String, String)>,
    pub paths: Vec<FoundPath>,
    /// The program's own remarks said what its toolpaths are; otherwise they were worked out from its moves.
    pub declared: bool,
    /// The program is written in inches: its feeds are inches a minute, though lengths here are millimetres.
    pub inch: bool,
}

/// The remark a line is, if it is nothing else: what is between its brackets, or after its semicolon.
fn remark(line: &str) -> Option<&str> {
    let t = line.trim();
    // (a line number in front of it is still only a remark)
    let t = match t.strip_prefix(['N', 'n']) {
        Some(rest) if rest.starts_with(|c: char| c.is_ascii_digit()) => rest.trim_start_matches(|c: char| c.is_ascii_digit()).trim(),
        _ => t,
    };
    if let Some(inner) = t.strip_prefix('(').and_then(|r| r.strip_suffix(')')) {
        return (!inner.contains('(') && !inner.contains(')')).then_some(inner.trim());
    }
    t.strip_prefix(';').map(str::trim)
}

/// A remark that is part of a tool list, a header, or a pass within a toolpath: not the name of one.
fn not_a_name(r: &str) -> bool {
    let u = r.to_ascii_uppercase();
    u.is_empty()
        || u.starts_with("PROGRAMMED WITH")
        || u.starts_with("MODEL:")
        || u.starts_with("SHAPE:")
        || u.starts_with("HOLES:")
        || u.starts_with("TO CUT AWAY:")
        || u.starts_with("STOCK:")
        || u.starts_with("SETUP:")
        || u.starts_with("HELD BY:")
        || u.starts_with("TOOLPATH ")
        || u.starts_with("PASS ")
        || u.starts_with("TOOL ")
        || u.starts_with("TOOL-")
        || u.contains(" CUTTING, KERF ")
        || u.starts_with("WIRE EDM")
        || u.starts_with("SWISS:")
        || u.starts_with("BACK FACE AT")
        || u.starts_with("DATE")
        || u.starts_with("TIME")
        // a tool list: T1 | ..., T1 D=..., T1 : ...
        || (u.starts_with('T') && u[1..].starts_with(|c: char| c.is_ascii_digit()) && (u.contains('|') || u.contains("D=") || u.contains(':')))
}

/// Find the toolpaths in a program and what each does.
pub fn detect(text: &str, a: &Analysis) -> Detected {
    let raw: Vec<&str> = text.lines().collect();
    let mut found = Detected::default();
    // ---- what the program says of itself ----
    let mut tool_names: Vec<(u32, String, Option<f64>)> = Vec::new();
    // for each line: the toolpath remark that is in force (which line it is on), and the name that is
    let mut declared_at: Vec<Option<usize>> = Vec::with_capacity(raw.len());
    let mut name_at: Vec<Option<usize>> = Vec::with_capacity(raw.len());
    let (mut declared, mut name): (Option<usize>, Option<usize>) = (None, None);
    let mut inch = false;
    for (i, line) in raw.iter().enumerate() {
        if let Some(l) = a.lines.get(i) {
            if l.has_code('G', 20.0) {
                inch = true;
            }
        }
        if let Some(r) = remark(line) {
            let u = r.to_ascii_uppercase();
            for key in ["MODEL", "SHAPE", "HOLES", "TO CUT AWAY", "STOCK", "SETUP", "HELD BY"] {
                if let Some(rest) = u.strip_prefix(key).and_then(|x| x.strip_prefix(':')) {
                    found.info.push((format!("{}{}", &key[..1], key[1..].to_ascii_lowercase()), rest.trim().to_string()));
                }
            }
            if u.starts_with("TOOLPATH ") && u.contains(':') {
                declared = Some(i);
                found.declared = true;
            } else if u.starts_with('T') && u[1..].starts_with(|c: char| c.is_ascii_digit()) && u.contains('|') {
                // a tool list in the layout CAM systems use: ( T1 | NAME | H1 | TOOL DIA. - 6. )
                let parts: Vec<&str> = r.split('|').map(str::trim).collect();
                if let (Some(n), Some(what)) = (parts[0][1..].trim().parse::<u32>().ok(), parts.get(1)) {
                    let dia = parts.iter().find_map(|p| p.to_ascii_uppercase().strip_prefix("TOOL DIA.").map(|d| d.trim_start_matches([' ', '-']).trim().to_string())).and_then(|d| d.parse::<f64>().ok());
                    tool_names.push((n, what.to_string(), dia));
                }
            } else if !not_a_name(r) {
                name = Some(i);
            }
        }
        declared_at.push(declared);
        name_at.push(name);
    }
    found.inch = inch;
    // ---- the feed in force on each line ----
    let mut feed_at: Vec<Option<f64>> = Vec::with_capacity(a.lines.len());
    let mut rpm_at: Vec<Option<f64>> = Vec::with_capacity(a.lines.len());
    let (mut f, mut s): (Option<f64>, Option<f64>) = (None, None);
    for l in &a.lines {
        if let Some(v) = l.get('F') {
            f = Some(v);
        }
        if let Some(v) = l.get('S').filter(|v| *v > 0.0) {
            s = Some(v);
        }
        feed_at.push(f);
        rpm_at.push(s);
    }
    // ---- the moves, gathered into toolpaths ----
    // a toolpath is what one tool does under one heading: a new one begins where the tool changes, where the
    // program's own toolpath remark changes, or, in a program without those, where a new remark names what follows
    struct Gather {
        path: FoundPath,
        key: (u32, Option<usize>, Option<usize>),
        feeds: Vec<(f64, f64)>,
        plunges: Vec<(f64, f64)>,
        levels: Vec<f64>,
        turning: bool,
        only_z: bool,
        falls: bool,
        /// How far it cuts on the level, on a slope, and on a slope going up.
        level: f64,
        sloped: f64,
        rising: f64,
        cycle: bool,
        wire: bool,
    }
    let mut all: Vec<Gather> = Vec::new();
    for seg in &a.segments {
        let key = (seg.tool, declared_at.get(seg.line).copied().flatten(), if found.declared { None } else { name_at.get(seg.line).copied().flatten() });
        // (in a program that names things as it goes, a remark only begins a new toolpath once the one before has cut something)
        let fresh = match all.last() {
            None => true,
            Some(g) if g.key.0 != key.0 || g.key.1 != key.1 => true,
            Some(g) => g.key.2 != key.2 && g.path.cut > 0.0,
        };
        if fresh {
            let named = if found.declared { declared_at.get(seg.line).copied().flatten().and_then(|d| raw.iter().enumerate().skip(d + 1).take(3).find_map(|(_, l)| remark(l).filter(|r| !not_a_name(r)))) } else { key.2.and_then(|n| remark(raw[n])) };
            let (tool_name, diameter) = tool_names.iter().find(|t| t.0 == seg.tool).map_or((String::new(), None), |t| (t.1.clone(), t.2.map(|d| if inch { d * 25.4 } else { d })));
            let declared: Vec<String> = key.1.and_then(|d| remark(raw[d])).map_or(Vec::new(), |r| r.split('|').map(|p| p.trim().to_string()).filter(|p| !p.is_empty()).collect());
            all.push(Gather {
                path: FoundPath { name: named.map_or(String::new(), str::to_string), from_line: key.1.unwrap_or(seg.line).min(seg.line), to_line: seg.line, tool: seg.tool, tool_name, diameter, lo: [f64::MAX; 3], hi: [f64::MIN; 3], declared, ..Default::default() },
                key,
                feeds: Vec::new(),
                plunges: Vec::new(),
                levels: Vec::new(),
                turning: false,
                only_z: true,
                falls: false,
                level: 0.0,
                sloped: 0.0,
                rising: 0.0,
                cycle: false,
                wire: false,
            });
        } else if let Some(g) = all.last_mut() {
            // (the heading in force may have moved on within the toolpath: remembered, so it is not taken as new again)
            g.key.2 = key.2;
        }
        let Some(g) = all.last_mut() else { continue };
        g.path.to_line = g.path.to_line.max(seg.line);
        g.path.time += seg.time;
        let d = [seg.to[0] - seg.from[0], seg.to[1] - seg.from[1], seg.to[2] - seg.from[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if let Some(l) = a.lines.get(seg.line) {
            g.cycle |= (81..=89).any(|c| l.has_code('G', c as f64)) || l.has_code('G', 73.0);
            g.wire |= l.wire;
        }
        if let Some(v) = rpm_at.get(seg.line).copied().flatten() {
            g.path.rpm = Some(v);
        }
        if seg.kind == MoveKind::Rapid {
            g.path.rapid += len;
            continue;
        }
        g.path.cut += len;
        g.turning |= seg.mode == MODE_TURN;
        for p in [seg.from, seg.to] {
            for k in 0..3 {
                g.path.lo[k] = g.path.lo[k].min(p[k]);
                g.path.hi[k] = g.path.hi[k].max(p[k]);
            }
        }
        let flat = d[0].hypot(d[1]);
        let feed = feed_at.get(seg.line).copied().flatten();
        if flat > 1e-6 {
            g.only_z = false;
            if d[2].abs() > 1e-4 {
                g.falls = true;
                g.sloped += len;
                if d[2] > 1e-4 {
                    g.rising += len;
                }
            } else {
                g.level += len;
                g.levels.push((seg.from[2] * 1000.0).round() / 1000.0);
            }
            if let Some(v) = feed {
                match g.feeds.iter_mut().find(|e| (e.0 - v).abs() < 1e-9) {
                    Some(e) => e.1 += len,
                    None => g.feeds.push((v, len)),
                }
            }
        } else if d[2] < -1e-6 {
            if let Some(v) = feed {
                match g.plunges.iter_mut().find(|e| (e.0 - v).abs() < 1e-9) {
                    Some(e) => e.1 += len,
                    None => g.plunges.push((v, len)),
                }
            }
        }
    }
    for mut g in all {
        // (a tool that came and went without cutting is not a toolpath)
        if g.path.cut <= 0.0 {
            continue;
        }
        let most = |v: &[(f64, f64)]| v.iter().copied().max_by(|a, b| a.1.total_cmp(&b.1)).map(|e| e.0);
        g.path.feed = most(&g.feeds).or_else(|| most(&g.plunges));
        g.path.plunge = most(&g.plunges).filter(|p| g.path.feed.is_none_or(|f| (f - *p).abs() > 1e-9) || g.only_z);
        // on a lathe the view has the radius where a mill has its Z: depths are for mills
        if !g.turning {
            g.path.deepest = Some(g.path.lo[2]);
            g.path.highest = Some(g.path.hi[2]);
            g.levels.sort_by(|a, b| b.total_cmp(a));
            g.levels.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
            g.path.levels = g.levels.len();
            // (the highest it cuts at: its top level, not the height a plunge happens to begin from)
            if let Some(top) = g.levels.first() {
                g.path.highest = Some(*top);
            }
            if g.levels.len() >= 2 && !g.falls {
                // the step most of them are apart by
                let mut steps: Vec<f64> = g.levels.windows(2).map(|w| ((w[0] - w[1]) * 1000.0).round() / 1000.0).collect();
                steps.sort_by(|a, b| a.total_cmp(b));
                g.path.step_down = steps.get(steps.len() / 2).copied();
            }
        }
        g.path.kind = if g.wire {
            "Wire cut"
        } else if g.turning {
            "Turning"
        } else if g.cycle || g.only_z {
            "Drilling"
        } else if g.falls && g.levels.len() < 2 && (g.rising > 0.1 * g.sloped || g.sloped > 0.6 * (g.sloped + g.level)) {
            // (a cutter that only ever goes down while it moves across is going in down a ramp or a helix, to
            // work that is flat: 3D work goes up as well as down, or is nearly all on the slope)
            "3D milling"
        } else {
            "2D milling"
        }
        .to_string();
        if g.path.name.is_empty() {
            g.path.name = if g.path.tool_name.is_empty() { format!("{} with T{}", g.path.kind, g.path.tool) } else { format!("{}: {}", g.path.kind, g.path.tool_name) };
        }
        found.paths.push(g.path);
    }
    // ---- and what can be said of the program as a whole, where it does not say it itself ----
    if !found.paths.is_empty() {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for p in &found.paths {
            for k in 0..3 {
                lo[k] = lo[k].min(p.lo[k]);
                hi[k] = hi[k].max(p.hi[k]);
            }
        }
        let n = |v: f64| format!("{:.3}", v).trim_end_matches('0').trim_end_matches('.').to_string();
        let turning = found.paths.iter().any(|p| p.kind == "Turning");
        found.info.push(("Cuts within".into(), if turning { format!("Z {} to {}, up to {} diameter", n(lo[0]), n(hi[0]), n(hi[2].abs().max(lo[2].abs()) * 2.0)) } else { format!("X {} to {}, Y {} to {}, Z {} to {}", n(lo[0]), n(hi[0]), n(lo[1]), n(hi[1]), n(lo[2]), n(hi[2])) }));
        found.info.push(("Units".into(), if inch { "inches (shown here in mm)".into() } else { "millimetres".into() }));
        let tools = { let mut t: Vec<u32> = found.paths.iter().map(|p| p.tool).collect(); t.sort_unstable(); t.dedup(); t.len() };
        found.info.push(("Toolpaths".into(), format!("{}, with {} tool{}", found.paths.len(), tools, if tools == 1 { "" } else { "s" })));
    }
    found
}

#[cfg(test)]
mod tests {
    use super::*;

    fn found(text: &str) -> Detected {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        detect(text, &a)
    }

    #[test]
    fn toolpaths_are_found_in_a_program_from_anywhere() {
        // another CAM system's program: a tool list, a remark before each operation, two tools
        let text = "%\nO0001 (BRACKET)\n(T1 | 10. FLAT ENDMILL | H1 | TOOL DIA. - 10.)\n(T2 | 5. DRILL | H2 | TOOL DIA. - 5.)\nG21 G90 G17\n(ROUGH OUTSIDE)\nT1 M6\nG0 G54 X-10. Y-10. S4500 M3\nG43 H1 Z25.\nZ2.\nG1 Z-2. F120.\nG1 X60. F600.\nY40.\nX-10.\nY-10.\nG1 Z-4. F120.\nG1 X60. F600.\nY40.\nX-10.\nY-10.\nG0 Z25.\n(FINISH OUTSIDE)\nG0 X-5. Y-5.\nZ2.\nG1 Z-4. F100.\nG1 X55. F450.\nY35.\nX-5.\nY-5.\nG0 Z25.\nM5\n(DRILL 4 HOLES)\nT2 M6\nG0 X10. Y10. S3000 M3\nG43 H2 Z25.\nG98 G81 Z-12. R2. F150.\nX40.\nY30.\nX10.\nG80\nG0 Z25.\nM30\n%\n";
        let d = found(text);
        assert!(!d.declared);
        assert_eq!(d.paths.len(), 3, "{:#?}", d.paths.iter().map(|p| (&p.name, &p.kind, p.cut)).collect::<Vec<_>>());
        let rough = &d.paths[0];
        assert_eq!((rough.name.as_str(), rough.kind.as_str(), rough.tool, rough.tool_name.as_str()), ("ROUGH OUTSIDE", "2D milling", 1, "10. FLAT ENDMILL"));
        assert_eq!((rough.diameter, rough.rpm, rough.feed, rough.plunge), (Some(10.0), Some(4500.0), Some(600.0), Some(120.0)));
        assert_eq!((rough.deepest, rough.levels, rough.step_down), (Some(-4.0), 2, Some(2.0)));
        // (twice round a 70 x 50 rectangle, and the two plunges)
        assert!((rough.cut - (2.0 * 240.0 + 4.0 + 2.0)).abs() < 1e-6, "{}", rough.cut);
        assert!(rough.time > 0.0 && rough.lo[0] == -10.0 && rough.hi[0] == 60.0);
        // the same tool under another heading is another toolpath
        let finish = &d.paths[1];
        assert_eq!((finish.name.as_str(), finish.tool, finish.feed, finish.levels, finish.step_down), ("FINISH OUTSIDE", 1, Some(450.0), 1, None));
        assert!(finish.from_line > rough.to_line);
        let drill = &d.paths[2];
        assert_eq!((drill.name.as_str(), drill.kind.as_str(), drill.tool, drill.diameter, drill.rpm, drill.deepest), ("DRILL 4 HOLES", "Drilling", 2, Some(5.0), Some(3000.0), Some(-12.0)));
        // and the program as a whole
        assert!(d.info.iter().any(|i| i.0 == "Cuts within" && i.1.contains("Z -12 to")), "{:?}", d.info);
        assert!(d.info.iter().any(|i| i.0 == "Toolpaths" && i.1 == "3, with 2 tools"), "{:?}", d.info);
        // with no remarks at all, toolpaths are told apart by their tools and named for what they do
        let bare: String = text.lines().filter(|l| !l.trim_start().starts_with('(')).collect::<Vec<_>>().join("\n");
        let d = found(&bare);
        assert_eq!(d.paths.len(), 2, "{:?}", d.paths.iter().map(|p| &p.name).collect::<Vec<_>>());
        assert_eq!((d.paths[0].name.as_str(), d.paths[1].name.as_str()), ("2D milling with T1", "Drilling with T2"));
        assert_eq!(d.paths[0].levels, 2);
    }

    #[test]
    fn a_program_that_says_what_it_is_is_read_back() {
        use crate::cam::{post, Chain, Job, Op, OpKind};
        let mut j = Job::default();
        j.name = "Plate".into();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.geometry.chains.push(Chain { pts: vec![[30.0, 20.0], [70.0, 20.0], [70.0, 40.0], [30.0, 40.0]], closed: true, ..Default::default() });
        j.stock.thickness = 12.0;
        j.place();
        j.ops.push(Op { depth: 1.0, ..Op::new(OpKind::Face) });
        j.ops.push(Op { chains: vec![0], depth: 6.0, step_down: 3.0, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], depth: 4.0, step_down: 2.0, name: "Window".into(), ..Op::new(OpKind::Pocket) });
        let posted = post(&j);
        // the remarks are in the program
        assert!(posted.text.contains("( MODEL: PLATE | DRAWING | SIZE 100 X 60 X 12 MM )"), "{}", posted.text.lines().take(8).collect::<Vec<_>>().join("\n"));
        assert!(posted.text.contains("( STOCK: BLOCK 100 X 60 X 12 MM | MATERIAL ") && posted.text.contains("( SETUP: SETUP 1 | G54 | TOP UP | "));
        // the model's own figures: two outlines, the plate less its window (5200 mm2), 12 thick, in aluminium
        assert!(posted.text.contains("( SHAPE: 2 CLOSED OUTLINES | AREA 52.0 CM2 | VOLUME 62.4 CM3 | ABOUT 168 G IN ALUMINIUM )"), "{}", posted.text.lines().take(8).collect::<Vec<_>>().join("\n"));
        // (nothing to cut away is said where the stock is no bigger than the part's outline... but the window is still to come out)
        assert!(posted.text.contains("( TO CUT AWAY: 9.60 CM3, 13 PCT OF THE STOCK )"), "{}", posted.text.lines().take(10).collect::<Vec<_>>().join("\n"));
        assert!(posted.text.contains("( TOOLPATH 2: CONTOUR | TOOL 1 = 6 MM 6 MM END MILL | DEPTH 6 | STEP DOWN 3 | S"), "{}", posted.text);
        // and are read back: the model, and each toolpath under its own name with what the remark said and what the moves show
        let d = found(&posted.text);
        assert!(d.declared);
        assert!(d.info.iter().any(|i| i.0 == "Model" && i.1.contains("SIZE 100 X 60 X 12 MM")) && d.info.iter().any(|i| i.0 == "Stock") && d.info.iter().any(|i| i.0 == "Setup"), "{:?}", d.info);
        assert!(d.info.iter().any(|i| i.0 == "Shape" && i.1.contains("VOLUME 62.4 CM3")) && d.info.iter().any(|i| i.0 == "To cut away"), "{:?}", d.info);
        // holes are listed by size, and a 3D model gives its faces, its skin and what it holds
        let mut h = j.clone();
        for at in [[10.0, 10.0], [90.0, 10.0], [90.0, 50.0], [10.0, 50.0]] {
            h.geometry.holes.push(crate::cam::Hole { at, diameter: 5.0, chain: None });
        }
        h.geometry.holes.push(crate::cam::Hole { at: [50.0, 30.0], diameter: 12.0, chain: None });
        assert!(post(&h).text.contains("( HOLES: 4 OF 5 DIA, 1 OF 12 DIA )"));
        let mut m = Job { geometry: crate::cam::mesh::geometry(crate::cam::step::load(include_str!("../../samples/cube.step")).unwrap().mesh), ..Default::default() };
        m.material = 3;
        m.place();
        m.ops.push(Op::new(OpKind::Face));
        let text = post(&m).text;
        let shape = text.lines().find(|l| l.starts_with("( SHAPE:")).expect("the model's shape");
        // (an inch cube with a corner cut and one rounded: a little under 16.4 cm3, and steel at 7.85)
        assert!(shape.contains(" FACES, ") && shape.contains(" TRIANGLES | SURFACE ") && shape.contains(" | VOLUME 1") && shape.contains(" IN MILD STEEL"), "{}", shape);
        let v: f64 = shape.split("VOLUME ").nth(1).unwrap().split(' ').next().unwrap().parse().unwrap();
        assert!(v > 14.0 && v < 16.39, "{}", v);
        assert_eq!(d.paths.iter().map(|p| p.name.as_str()).collect::<Vec<_>>(), vec!["FACE", "CONTOUR", "WINDOW"]);
        let contour = &d.paths[1];
        assert!(contour.declared.iter().any(|p| p == "DEPTH 6") && contour.declared.iter().any(|p| p == "STEP DOWN 3"), "{:?}", contour.declared);
        assert_eq!((contour.deepest, contour.levels, contour.step_down, contour.diameter), (Some(j.top - 6.0), 2, Some(3.0), Some(6.0)));
        assert_eq!((contour.feed, contour.plunge, contour.rpm), (Some(j.ops[1].feed), Some(j.ops[1].plunge), Some(j.ops[1].rpm)));
        // three toolpaths with one tool are three, not one: the program says so
        assert!(d.paths.iter().all(|p| p.tool == 1));
        // with the remarks switched off in the post, they are still found, by their names
        j.post.info = false;
        let d = found(&post(&j).text);
        assert!(!d.declared && d.paths.len() == 3 && d.paths[2].name == "WINDOW", "{:?}", d.paths.iter().map(|p| &p.name).collect::<Vec<_>>());
    }
}
