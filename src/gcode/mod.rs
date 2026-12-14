//! G-code language support: parsing, reference data, interpretation,
//! linting and text transforms. Nothing in here depends on the GUI.

pub mod complete;
pub mod compare;
pub mod detect;
pub mod fix;
pub mod interp;
pub mod lathe;
pub mod lint;
pub mod parse;
pub mod practice;
pub mod reference;
pub mod sequence;
pub mod timing;
pub mod transform;
pub mod units;

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Severity {
    Error,
    Warning,
    Info,
}

impl Severity {
    pub fn label(self) -> &'static str {
        match self {
            Severity::Error => "error",
            Severity::Warning => "warning",
            Severity::Info => "info",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Diagnostic {
    /// Zero-based line index.
    pub line: usize,
    /// Byte range within the line; `end == usize::MAX` means the whole line.
    pub start: usize,
    pub end: usize,
    pub severity: Severity,
    pub message: String,
}

/// Everything derived from a program's text.
#[derive(Debug, Clone, Default)]
pub struct Analysis {
    pub lines: Vec<parse::Line>,
    pub segments: Vec<interp::Segment>,
    pub snapshots: Vec<interp::Snapshot>,
    pub stats: interp::Stats,
    /// Sorted by line.
    pub diagnostics: Vec<Diagnostic>,
}

impl Analysis {
    pub fn count(&self, sev: Severity) -> usize {
        self.diagnostics.iter().filter(|d| d.severity == sev).count()
    }
}

/// Which of the optional checks to run.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Checks {
    /// Codes in the wrong order or the wrong company (see [`sequence`]).
    pub sequence: bool,
    /// Things that run but are poor practice (see [`practice`]).
    pub practice: bool,
}

impl Default for Checks {
    fn default() -> Self {
        Self { sequence: true, practice: true }
    }
}

pub fn analyze(text: &str, opt: &interp::Options) -> Analysis {
    analyze_with(text, opt, Checks::default())
}

pub fn analyze_with(text: &str, opt: &interp::Options, checks: Checks) -> Analysis {
    let lines = parse::parse_program(text);
    let out = interp::run(&lines, opt);
    let mut diagnostics = lint::lint(&lines, text, opt.dialect);
    diagnostics.extend(out.diagnostics);
    if checks.sequence {
        diagnostics.extend(sequence::check(&lines, opt.dialect));
    }
    if checks.practice {
        diagnostics.extend(practice::check(&lines, text, &out.segments, &out.snapshots, opt.dialect));
    }
    diagnostics.sort_by(|a, b| (a.line, a.severity, a.start).cmp(&(b.line, b.severity, b.start)));
    Analysis {
        lines,
        segments: out.segments,
        snapshots: out.snapshots,
        stats: out.stats,
        diagnostics,
    }
}

/// The kind of machine a program is written for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MachineKind {
    Mill,
    Lathe,
    Printer,
}

/// Work out what kind of machine a program is for, from the habits each kind
/// of program has. Each clue adds to a score; the answer is the kind that
/// clearly leads, or `None` when there is too little to go on (a few bare
/// moves could be anything).
pub fn detect_machine(lines: &[parse::Line]) -> Option<MachineKind> {
    let (mut mill, mut lathe, mut printer) = (0u32, 0u32, 0u32);
    // clues that repeat on every line only count a few times
    let (mut y_lines, mut uw_lines, mut e_lines, mut j_lines) = (0u32, 0u32, 0u32, 0u32);
    for l in lines {
        let g = |c: f64| l.has_code('G', c);
        let m = |c: f64| l.has_code('M', c);
        let has_m = l.has('M');

        // ---- 3D printer ---------------------------------------------------
        if m(104.0) || m(109.0) || m(140.0) || m(190.0) {
            printer += 4; // heater commands
        }
        if m(82.0) || m(83.0) || m(106.0) || m(107.0) || m(84.0) {
            printer += 1;
        }
        if l.has('E') && (g(1.0) || g(0.0) || g(92.0)) && e_lines < 4 {
            e_lines += 1;
            printer += 1;
        }

        // ---- lathe ----------------------------------------------------------
        // T0101: the turret is indexed by the T word alone, tool and offset together
        if l.get('T').map_or(false, |t| t >= 100.0) && !m(6.0) && !has_m {
            lathe += 3;
        }
        if (g(71.0) || g(72.0) || g(73.0) || g(70.0)) && l.has('P') && l.has('Q') {
            lathe += 4; // profile cycles
        }
        if g(76.0) && l.has('F') && (l.has('X') || l.has('Z')) && !l.has('Y') {
            lathe += 2; // threading cycle
        }
        if g(50.0) && l.has('S') {
            lathe += 2; // spindle speed clamp
        }
        if g(96.0) || g(32.0) {
            lathe += 2; // constant surface speed, thread cutting
        }
        if (l.has('U') || l.has('W')) && !has_m && uw_lines < 3 {
            uw_lines += 1;
            lathe += 1; // incremental X / Z
        }
        if m(133.0) || m(134.0) || m(154.0) || g(112.0) || g(12.1) {
            lathe += 2; // driven tools and C axis on a lathe
        }

        // ---- mill -----------------------------------------------------------
        if m(6.0) {
            mill += 4; // tool change by M6
        }
        if m(60.0) || m(50.0) || m(71.0) || m(72.0) {
            mill += 2; // pallet changer
        }
        if g(43.0) && l.has('H') {
            mill += 2; // tool length offset
        }
        if (g(41.0) || g(42.0)) && l.has('D') {
            mill += 1;
        }
        if (g(98.0) || g(99.0)) && (81..=89).any(|c| g(c as f64)) {
            mill += 2; // drilling cycle with its return mode on one line
        }
        if g(90.0) && (g(0.0) || g(1.0) || g(54.0) || g(17.0) || g(40.0) || g(80.0)) {
            mill += 2; // G90 as "absolute", on a safety or positioning line
        }
        if g(91.0) && g(28.0) {
            mill += 1;
        }
        if l.has('Y') && !has_m && y_lines < 2 {
            y_lines += 1;
            mill += 1; // lathes with a Y axis exist, so this is weak
        }
        if l.has('J') && (g(2.0) || g(3.0)) && j_lines < 2 {
            j_lines += 1;
            mill += 1; // arcs in the XY plane
        }
    }
    let best = mill.max(lathe).max(printer);
    if best < 2 {
        return None;
    }
    // the leader has to be clearly ahead, not tied
    let lead = |a: u32, b: u32, c: u32| a == best && a > b && a > c;
    if lead(printer, mill, lathe) {
        Some(MachineKind::Printer)
    } else if lead(lathe, mill, printer) {
        Some(MachineKind::Lathe)
    } else if lead(mill, lathe, printer) {
        Some(MachineKind::Mill)
    } else {
        None
    }
}

#[cfg(test)]
mod detect_tests {
    use super::*;

    fn kind(src: &str) -> Option<MachineKind> {
        detect_machine(&parse::parse_program(src))
    }

    #[test]
    fn the_bundled_samples() {
        assert_eq!(kind(include_str!("../../samples/mill.nc")), Some(MachineKind::Mill));
        assert_eq!(kind(include_str!("../../samples/mastercam.nc")), Some(MachineKind::Mill));
        assert_eq!(kind(include_str!("../../samples/two_offsets.nc")), Some(MachineKind::Mill));
        assert_eq!(kind(include_str!("../../samples/four_axis.nc")), Some(MachineKind::Mill));
        assert_eq!(kind(include_str!("../../samples/five_axis.nc")), Some(MachineKind::Mill));
        assert_eq!(kind(include_str!("../../samples/lathe.nc")), Some(MachineKind::Lathe));
        assert_eq!(kind(include_str!("../../samples/mill_turn.nc")), Some(MachineKind::Lathe));
        assert_eq!(kind(include_str!("../../samples/print.gcode")), Some(MachineKind::Printer));
    }

    #[test]
    fn typical_snippets() {
        // a lathe with driven tools uses Y and drilling cycles, but indexes with T0606
        assert_eq!(kind("G21\nT0606\nM133 P2000\nG0 X20. Y0. C0.\nG83 Z-10. Q3. F60.\nM30"), Some(MachineKind::Lathe));
        // a short hand-written turning job
        assert_eq!(kind("G50 S2500\nG96 S180 M3\nG0 X40. Z2.\nG1 Z-20. F0.2\nU4.\nM30"), Some(MachineKind::Lathe));
        // a short hand-written milling job, no tool change
        assert_eq!(kind("G17 G21 G40 G90\nG0 X10. Y10.\nG43 H1 Z5.\nG1 Z-2. F100.\nG2 X20. Y10. I5. J0.\nM30"), Some(MachineKind::Mill));
        // a router program for Grbl
        assert_eq!(kind("G21 G90 G17\nG0 Z5\nG0 X10 Y5\nG1 Z-1 F100\nG1 X50 Y5\nM30"), Some(MachineKind::Mill));
        assert_eq!(kind("M104 S200\nG28\nG1 X10 Y10 E1 F1200"), Some(MachineKind::Printer));
    }

    #[test]
    fn too_little_to_tell() {
        assert_eq!(kind(""), None);
        assert_eq!(kind("G21\nG0 X1. Z2.\nM30"), None);
        assert_eq!(kind("(JUST A COMMENT)\nM30"), None);
    }
}
