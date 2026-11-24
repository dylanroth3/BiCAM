//! Tool offsets as the machine has them, read back from a file it has written
//! out: what the tool setter measured, so the job can work from each tool's
//! real length and each cutter's real diameter.

use super::Job;
use serde::{Deserialize, Serialize};

/// One tool's offsets: its length, and its radius where the control keeps one.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Measured {
    pub tool: u32,
    /// Length offset, geometry and wear together.
    pub length: Option<f64>,
    /// Radius (or diameter: controls differ) offset, geometry and wear together.
    pub across: Option<f64>,
}

/// Read a file of offsets. Two kinds are understood: the program a Fanuc or
/// Haas punches out (G10 L10 to L13, with P for the tool and R for the
/// value), and a LinuxCNC tool table (T, with Z for the length and D for the
/// diameter). Values are taken as millimetres.
pub fn read(text: &str) -> Vec<Measured> {
    let mut out: Vec<Measured> = Vec::new();
    let slot = |out: &mut Vec<Measured>, tool: u32| -> usize {
        match out.iter().position(|m| m.tool == tool) {
            Some(k) => k,
            None => {
                out.push(Measured { tool, length: None, across: None });
                out.len() - 1
            }
        }
    };
    for raw in text.lines() {
        // remarks are no part of it
        let line = raw.split(';').next().unwrap_or("").split('(').next().unwrap_or("").trim().to_ascii_uppercase();
        if line.is_empty() || line.starts_with('%') || line.starts_with('O') {
            continue;
        }
        // the words of the line: a letter and its number
        let mut words: Vec<(char, f64)> = Vec::new();
        let chars: Vec<char> = line.chars().collect();
        let mut i = 0;
        while i < chars.len() {
            if chars[i].is_ascii_alphabetic() {
                let letter = chars[i];
                let mut j = i + 1;
                while j < chars.len() && (chars[j].is_ascii_digit() || matches!(chars[j], '.' | '-' | '+')) {
                    j += 1;
                }
                if let Ok(v) = chars[i + 1..j].iter().collect::<String>().parse::<f64>() {
                    words.push((letter, v));
                }
                i = j.max(i + 1);
            } else {
                i += 1;
            }
        }
        let get = |c: char| words.iter().find(|w| w.0 == c).map(|w| w.1);
        if words.iter().any(|w| w.0 == 'G' && w.1 == 10.0) {
            let (Some(l), Some(p), Some(r)) = (get('L'), get('P'), get('R')) else { continue };
            if p < 1.0 || p > 9999.0 {
                continue;
            }
            let k = slot(&mut out, p as u32);
            match l as u32 {
                10 | 11 => out[k].length = Some(out[k].length.unwrap_or(0.0) + r),
                12 | 13 => out[k].across = Some(out[k].across.unwrap_or(0.0) + r),
                _ => {}
            }
        } else if let (Some(t), false) = (get('T'), words.iter().any(|w| w.0 == 'G' || w.0 == 'M')) {
            // a tool table's line
            if t < 1.0 || (get('Z').is_none() && get('D').is_none()) {
                continue;
            }
            let k = slot(&mut out, t as u32);
            if let Some(z) = get('Z') {
                out[k].length = Some(z);
            }
            if let Some(d) = get('D') {
                // a table gives the diameter
                out[k].across = Some(d);
            }
        }
    }
    out.sort_by_key(|m| m.tool);
    out
}

/// One turret station's offsets as a lathe keeps them.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct LatheMeasured {
    pub station: u32,
    /// The radius of the tool's nose, and which way its point faces (1 to 8; 0 for none set).
    pub nose: Option<f64>,
    pub tip: Option<u32>,
    /// What has been dialled in for wear, on X (a diameter) and on Z.
    pub wear: [f64; 2],
    /// Whether the station has geometry offsets at all: it has been set.
    pub set: bool,
}

/// The words of a line: each letter and its number. Remarks are dropped.
fn words_of(raw: &str) -> Vec<(char, f64)> {
    let line = raw.split(';').next().unwrap_or("").split('(').next().unwrap_or("").trim().to_ascii_uppercase();
    let chars: Vec<char> = line.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        if chars[i].is_ascii_alphabetic() {
            let mut j = i + 1;
            while j < chars.len() && (chars[j].is_ascii_digit() || matches!(chars[j], '.' | '-' | '+')) {
                j += 1;
            }
            if let Ok(v) = chars[i + 1..j].iter().collect::<String>().parse::<f64>() {
                out.push((chars[i], v));
            }
            i = j.max(i + 1);
        } else {
            i += 1;
        }
    }
    out
}

/// Read a lathe's offsets. Two kinds of file are understood: the program a
/// Fanuc lathe punches out (G10 with P for the station, 10000 more for its
/// geometry than for its wear, X and Z, R for the nose radius and Q for the
/// way the point faces), and a LinuxCNC lathe tool table (T, with D for twice
/// the nose radius and Q for the way the point faces). Millimetres.
pub fn read_lathe(text: &str) -> Vec<LatheMeasured> {
    let mut out: Vec<LatheMeasured> = Vec::new();
    let slot = |out: &mut Vec<LatheMeasured>, station: u32| -> usize {
        match out.iter().position(|m| m.station == station) {
            Some(k) => k,
            None => {
                out.push(LatheMeasured { station, ..Default::default() });
                out.len() - 1
            }
        }
    };
    for raw in text.lines() {
        let trimmed = raw.trim_start();
        if trimmed.starts_with('%') || trimmed.to_ascii_uppercase().starts_with('O') {
            continue;
        }
        let words = words_of(raw);
        let get = |c: char| words.iter().find(|w| w.0 == c).map(|w| w.1);
        if words.iter().any(|w| w.0 == 'G' && w.1 == 10.0) {
            let Some(p) = get('P') else { continue };
            // 10001 and up are geometry, 1 and up wear; a mill's L word marks a file that is not a lathe's
            if get('L').is_some() || p < 1.0 {
                continue;
            }
            let (station, geometry) = if p > 10000.0 { ((p - 10000.0) as u32, true) } else { (p as u32, false) };
            if station == 0 || station > 99 {
                continue;
            }
            let k = slot(&mut out, station);
            if geometry {
                out[k].set = out[k].set || get('X').is_some_and(|v| v != 0.0) || get('Z').is_some_and(|v| v != 0.0);
                // the nose's radius and direction are kept with the geometry
                if let Some(r) = get('R') {
                    out[k].nose = Some(out[k].nose.unwrap_or(0.0) + r);
                }
            } else {
                out[k].wear = [get('X').unwrap_or(0.0), get('Z').unwrap_or(0.0)];
                // wear on the nose radius is added to it
                if let Some(r) = get('R') {
                    out[k].nose = Some(out[k].nose.unwrap_or(0.0) + r);
                }
            }
            if let Some(q) = get('Q') {
                out[k].tip = Some(q.clamp(0.0, 9.0) as u32);
            }
        } else if let (Some(t), false) = (get('T'), words.iter().any(|w| w.0 == 'G' || w.0 == 'M')) {
            if t < 1.0 || t > 99.0 || (get('X').is_none() && get('Z').is_none() && get('D').is_none()) {
                continue;
            }
            let k = slot(&mut out, t as u32);
            out[k].set = get('X').is_some_and(|v| v != 0.0) || get('Z').is_some_and(|v| v != 0.0);
            if let Some(d) = get('D') {
                out[k].nose = Some(d / 2.0);
            }
            if let Some(q) = get('Q') {
                out[k].tip = Some(q.clamp(0.0, 9.0) as u32);
            }
        }
    }
    out.sort_by_key(|m| m.station);
    out
}

impl crate::cam::turn::TurnJob {
    /// The stations the job's cutting toolpaths use, in the order they are first used, each
    /// with the toolpath that uses it first.
    fn stations(&self) -> Vec<(u32, &crate::cam::turn::TurnOp)> {
        use crate::cam::turn::TurnKind;
        let mut out: Vec<(u32, &crate::cam::turn::TurnOp)> = Vec::new();
        for o in self.ops.iter().filter(|o| o.enabled && !o.kind.is_support() && o.kind != TurnKind::Probe) {
            if !out.iter().any(|s| s.0 == o.tool) {
                out.push((o.tool, o));
            }
        }
        out
    }

    /// What the lathe's offsets say about the job, a line a station, and whether the line is a warning.
    pub fn measured_report(&self) -> Vec<(String, bool)> {
        use crate::cam::turn::{NoseComp, TurnKind};
        let mut out = Vec::new();
        for (station, first) in self.stations() {
            let Some(m) = self.measured.iter().find(|m| m.station == station) else {
                out.push((format!("T{station:02}: no offsets in the file"), true));
                continue;
            };
            let mut line = format!("T{station:02}:");
            let mut bad = false;
            if !m.set {
                line.push_str(" not set (its X and Z are zero);");
                bad = true;
            }
            // a nose radius matters for the tools that follow a profile
            let profiled: Vec<&crate::cam::turn::TurnOp> = self.ops.iter().filter(|o| o.enabled && o.tool == station && matches!(o.kind, TurnKind::Finish | TurnKind::BoreFinish)).collect();
            let by_control = profiled.iter().any(|o| o.comp == NoseComp::Control);
            match (m.nose, profiled.first()) {
                (Some(r), Some(o)) if (r - o.nose).abs() > 0.0005 => {
                    line.push_str(&format!(" nose {:.3} against {:.3} in the job;", r, o.nose));
                    bad = bad || o.comp == NoseComp::Computed;
                }
                (Some(r), Some(_)) => line.push_str(&format!(" nose {:.3}, as in the job;", r)),
                (Some(r), None) if r > 0.0 => line.push_str(&format!(" nose {:.3};", r)),
                _ => {}
            }
            if by_control {
                // the control does the allowing: it needs the radius and the direction
                if m.nose.is_none_or(|r| r <= 0.0) {
                    line.push_str(" no nose radius in the control, which this job leaves the allowance to (G41 / G42);");
                    bad = true;
                }
                let want = first.kind.tip();
                match m.tip {
                    Some(q) if q != want && q != 0 => {
                        line.push_str(&format!(" point set to face {} where {} is expected;", q, want));
                        bad = true;
                    }
                    Some(0) | None => {
                        line.push_str(" no direction set for its point, which G41 / G42 needs;");
                        bad = true;
                    }
                    _ => {}
                }
            }
            if m.wear[0].abs() > 1e-9 || m.wear[1].abs() > 1e-9 {
                line.push_str(&format!(" wear X{:+.3} Z{:+.3};", m.wear[0], m.wear[1]));
            }
            let line = line.trim_end_matches(';').to_string();
            out.push((if line.ends_with(':') { format!("{line} set") } else { line }, bad));
        }
        out
    }

    /// Give the finishing toolpaths the nose radius the control has for their tool. Returns how many changed.
    pub fn use_measured_noses(&mut self) -> usize {
        use crate::cam::turn::TurnKind;
        let found: Vec<(u32, f64)> = self.measured.iter().filter_map(|m| m.nose.filter(|r| *r > 0.0).map(|r| (m.station, r))).collect();
        let mut changed = 0;
        for o in self.ops.iter_mut().filter(|o| matches!(o.kind, TurnKind::Finish | TurnKind::BoreFinish)) {
            if let Some((_, r)) = found.iter().find(|f| f.0 == o.tool) {
                if (o.nose - r).abs() > 0.0005 {
                    o.nose = *r;
                    changed += 1;
                }
            }
        }
        changed
    }
}

impl Job {
    /// The measured length of this tool, where one was read and is a length from
    /// the spindle nose (a positive number): not a distance down from home.
    pub fn measured_length(&self, tool: u32) -> Option<f64> {
        self.measured.iter().find(|m| m.tool == tool).and_then(|m| m.length).filter(|l| *l > 1.0)
    }

    /// The measured diameter of this tool's cutter. The control keeps a radius or a
    /// diameter, and the file does not say which: whichever is nearer the size the job
    /// has for the tool is taken. Nothing where neither is within a tenth of it.
    pub fn measured_diameter(&self, tool: u32) -> Option<f64> {
        let v = self.measured.iter().find(|m| m.tool == tool).and_then(|m| m.across).filter(|v| *v > 0.0)?;
        let d = self.ops.iter().find(|o| o.enabled && o.tool == tool && !matches!(o.kind, super::OpKind::Probe | super::OpKind::ToolSet))?.diameter;
        let best = if (v - d).abs() <= (2.0 * v - d).abs() { v } else { 2.0 * v };
        ((best - d).abs() <= 0.1 * d).then_some(best)
    }

    /// The numbers of the tools the job's cutting toolpaths use, in the order they are first used.
    pub fn cutters(&self) -> Vec<u32> {
        let mut out = Vec::new();
        for o in self.ops.iter().filter(|o| o.enabled && !matches!(o.kind, super::OpKind::Probe | super::OpKind::ToolSet)) {
            if !out.contains(&o.tool) {
                out.push(o.tool);
            }
        }
        out
    }

    /// What the measurements say about the job, a line a tool: for the panel and the setup sheet.
    pub fn measured_report(&self) -> Vec<String> {
        let mut out = Vec::new();
        for t in self.cutters() {
            let Some(m) = self.measured.iter().find(|m| m.tool == t) else {
                out.push(format!("T{t}: no offsets in the file"));
                continue;
            };
            let mut line = format!("T{t}:");
            match (m.length, self.measured_length(t)) {
                (_, Some(l)) => line.push_str(&format!(" {:.3} mm long", l)),
                (Some(l), None) => line.push_str(&format!(" length offset {:.3}, which is not a length from the spindle nose and is not used", l)),
                (None, None) => line.push_str(" no length"),
            }
            let job_d = self.ops.iter().find(|o| o.enabled && o.tool == t).map_or(0.0, |o| o.diameter);
            match (m.across.filter(|v| *v > 0.0), self.measured_diameter(t)) {
                (_, Some(d)) if (d - job_d).abs() > 0.0005 => line.push_str(&format!(", {:.3} mm across against {:.3} in the job", d, job_d)),
                (_, Some(d)) => line.push_str(&format!(", {:.3} mm across, as in the job", d)),
                (Some(v), None) => line.push_str(&format!(", a radius or diameter of {:.3} that is nothing like the job's {:.3} mm tool: not used", v, job_d)),
                (None, None) => {}
            }
            out.push(line);
        }
        out
    }

    /// Give every toolpath the measured diameter of its cutter, where one was read. Returns how many toolpaths changed.
    pub fn use_measured_diameters(&mut self) -> usize {
        let found: Vec<(u32, f64)> = self.cutters().into_iter().filter_map(|t| self.measured_diameter(t).map(|d| (t, d))).collect();
        let mut changed = 0;
        for o in self.ops.iter_mut().filter(|o| !matches!(o.kind, super::OpKind::Probe | super::OpKind::ToolSet)) {
            if let Some((_, d)) = found.iter().find(|f| f.0 == o.tool) {
                if (o.diameter - d).abs() > 0.0005 {
                    o.diameter = *d;
                    changed += 1;
                }
            }
        }
        changed
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{post, Chain, Geometry, Machine, Op, OpKind};

    #[test]
    fn a_punched_offsets_program_and_a_tool_table_are_read() {
        let fanuc = "%\nO0001 (TOOL OFFSETS)\nG10 L10 P1 R152.340\nG10 L11 P1 R-0.020\nG10 L12 P1 R2.980\nG10 L13 P1 R0.\nN20 G10 G90 L10 P2 R98.5 (DRILL)\nG10 L10 P3 R-312.455\nM30\n%\n";
        let m = read(fanuc);
        assert_eq!(m.len(), 3);
        // geometry and wear together
        assert_eq!(m[0].tool, 1);
        assert!((m[0].length.unwrap() - 152.32).abs() < 1e-9 && (m[0].across.unwrap() - 2.98).abs() < 1e-9);
        assert_eq!((m[1].tool, m[1].length, m[1].across), (2, Some(98.5), None));
        assert_eq!(m[2].length, Some(-312.455));
        let table = "T1 P1 Z152.32 D5.96 ;6mm end mill\nT2 P2 Z98.5 D5.0 ;drill\n; a remark\nT0 P0 Z0\n";
        let m = read(table);
        assert_eq!(m.len(), 2);
        assert_eq!((m[0].length, m[0].across), (Some(152.32), Some(5.96)));
        // a program is not a table: its tool changes are not offsets
        assert!(read("T1 M6\nG43 H1 Z10.\nG1 X5. F100.\n").is_empty());
        assert!(read("").is_empty());
    }

    #[test]
    fn a_lathes_offsets_are_read_and_held_against_the_job() {
        use crate::cam::turn::{NoseComp, TurnJob, TurnKind, TurnOp};
        // geometry under 10000 and the station, wear under the station alone
        let file = "%\nO0002 (OFFSETS)\nG10 P10001 X-210.456 Z-98.120 R0.4 Q3\nG10 P1 X-0.040 Z0.010 R0. Q3\nG10 P10002 X-208.9 Z-97.5 R0.8 Q2\nG10 P2 X0. Z0. R0. Q2\nG10 P10003 X0. Z0. R0. Q0\nG10 P3 X0. Z0. R0. Q0\n%\n";
        let m = read_lathe(file);
        assert_eq!(m.len(), 3);
        assert_eq!((m[0].station, m[0].nose, m[0].tip, m[0].wear, m[0].set), (1, Some(0.4), Some(3), [-0.04, 0.01], true));
        assert_eq!((m[1].nose, m[1].tip), (Some(0.8), Some(2)));
        assert!(!m[2].set && m[2].tip == Some(0));
        // a mill's file has L words: none of it is a lathe's
        assert!(read_lathe("G10 L10 P1 R152.3\n").is_empty());
        // a LinuxCNC lathe table: D is twice the nose radius
        let t = read_lathe("T1 P1 X0.5 Z1.2 D0.8 Q3 ;rough\nT2 P2 X0 Z0 D1.6 Q2\n");
        assert_eq!((t[0].nose, t[0].tip, t[0].set), (Some(0.4), Some(3), true));
        assert_eq!((t[1].nose, t[1].set), (Some(0.8), false));
        // a job: rough with station 1, finish with station 2 (0.4 nose in the job), a groove with 3, a thread with 4
        let mut j = TurnJob { ops: vec![TurnOp::new(TurnKind::Rough), TurnOp::new(TurnKind::Finish), TurnOp::new(TurnKind::Groove), TurnOp::new(TurnKind::Thread)], ..Default::default() };
        assert_eq!((j.ops[1].tool, j.ops[1].nose), (2, 0.4));
        j.measured = m;
        let said = j.measured_report();
        assert_eq!(said.len(), 4);
        // station 1: nothing to hold its nose against, its wear shown, no warning
        assert_eq!(said[0], ("T01: nose 0.400; wear X-0.040 Z+0.010".to_string(), false));
        // station 2's nose is not what the job's finishing path was worked out for
        assert!(said[1].0.contains("nose 0.800 against 0.400 in the job") && said[1].1 == (j.ops[1].comp == NoseComp::Computed), "{said:?}");
        // station 3 has never been set, and station 4 is not in the file
        assert!(said[2].0.contains("not set") && said[2].1 && said[3] == ("T04: no offsets in the file".to_string(), true), "{said:?}");
        // put into the job, the finishing toolpath takes the control's radius
        assert_eq!(j.use_measured_noses(), 1);
        assert_eq!(j.ops[1].nose, 0.8);
        assert!(j.measured_report()[1].0.contains("nose 0.800, as in the job"));
        // left to the control, it must have a radius and the right direction for the point: station 2 faces 2, a turning tool faces 3
        j.ops[1].comp = NoseComp::Control;
        let line = &j.measured_report()[1];
        assert!(line.0.contains("point set to face 2 where 3 is expected") && line.1, "{line:?}");
        j.measured[1].tip = Some(3);
        assert!(!j.measured_report()[1].1);
        j.measured[1].nose = Some(0.0);
        assert!(j.measured_report()[1].0.contains("no nose radius in the control"));
    }

    #[test]
    fn measured_lengths_and_diameters_are_put_to_use() {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [200.0, 0.0], [200.0, 100.0], [0.0, 100.0]], closed: true });
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        j.machine = Machine { on: true, head_on: true, travel: [500.0, 300.0, 300.0], stock_at: [150.0, 100.0], raise: 40.0, ..Default::default() };
        // a tool whose length is not given is taken as the machine's figure
        assert_eq!(j.held(1).gauge, 120.0);
        assert!(!j.held(1).known);
        // a radius of 2.98 for a 6 mm tool is a radius: 5.96 across. Its measured length is used as it is
        j.measured = read("G10 L10 P1 R40.\nG10 L12 P1 R2.98\n");
        assert_eq!(j.measured_length(1), Some(40.0));
        assert!((j.measured_diameter(1).unwrap() - 5.96).abs() < 1e-9);
        assert_eq!((j.held(1).gauge, j.held(1).known), (40.0, true));
        assert_eq!(j.measured_report(), vec!["T1: 40.000 mm long, 5.960 mm across against 6.000 in the job"]);
        // the head check now works from 40 mm: with the work this low the spindle cannot come down far enough
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("T1 is too short to reach") && !n.contains("taken as")), "{notes:?}");
        // a table gives the diameter itself
        j.measured = read("T1 P1 Z160. D5.96\n");
        assert!((j.measured_diameter(1).unwrap() - 5.96).abs() < 1e-9);
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // put into the job, the path moves out by the difference in radius
        let before = post(&j).text;
        assert_eq!(j.use_measured_diameters(), 1);
        assert_eq!(j.ops[0].diameter, 5.96);
        assert_ne!(post(&j).text, before);
        assert_eq!(j.use_measured_diameters(), 0);
        assert_eq!(j.measured_report(), vec!["T1: 160.000 mm long, 5.960 mm across, as in the job"]);
        // an offset measured down from home is no length, and a size nothing like the tool's is not believed
        j.measured = read("G10 L10 P1 R-312.4\nG10 L12 P1 R10.\n");
        assert_eq!((j.measured_length(1), j.measured_diameter(1)), (None, None));
        assert!(!j.held(1).known);
        let said = j.measured_report();
        assert!(said[0].contains("not a length from the spindle nose") && said[0].contains("nothing like the job's"), "{said:?}");
        // the setup sheet shows what was measured beside what the job has
        j.measured = read("T1 P1 Z160. D5.9\n");
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("<h3>Measured on the machine</h3>") && sheet.contains("<td class=\"n\">160.000</td><td class=\"n\">5.900 &#9888;</td><td class=\"n\">5.960</td>"), "{}", &sheet[sheet.find("Measured on").unwrap_or(0)..][..600.min(sheet.len())]);
        // a tool the file does not have
        j.measured = read("G10 L10 P7 R100.\n");
        assert_eq!(j.measured_report(), vec!["T1: no offsets in the file"]);
    }
}
