//! Feed optimisation: the program is run against the stock, the material
//! each move takes off is measured, and the feed of every cutting move is set
//! to suit: slower where the cut is heavier than the toolpath's usual, faster
//! where it is light, and fastest where the tool is cutting air.

use super::Job;
use crate::gcode::interp::MoveKind;
use crate::stock::{Stock, ToolKind, ToolShape};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FeedOpt {
    pub on: bool,
    /// The least and the most the feed may become, as shares of what the toolpath asks for.
    pub slowest: f64,
    pub fastest: f64,
}

impl Default for FeedOpt {
    fn default() -> Self {
        Self { on: false, slowest: 0.5, fastest: 2.0 }
    }
}

/// What optimising did, for telling the user.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Gain {
    /// Seconds of feed moves before and after, plunges and all.
    pub before: f64,
    pub after: f64,
    /// How many lines were given a feed of their own.
    pub changed: usize,
}

fn feed_word(line: &str) -> Option<(usize, usize, f64)> {
    // (the words before any remark)
    let code = &line[..line.find('(').unwrap_or(line.len())];
    let mut at = 0;
    for w in code.split(' ') {
        if let Some(v) = w.strip_prefix('F').and_then(|v| v.parse::<f64>().ok()) {
            return Some((at, at + w.len(), v));
        }
        at += w.len() + 1;
    }
    None
}

/// The program with its feeds set from what each move cuts. `Err` says why it was left alone.
pub fn optimise(text: &str, job: &Job) -> Result<(String, Gain), String> {
    let opt = job.feed_opt;
    let (slowest, fastest) = (opt.slowest.clamp(0.1, 1.0), opt.fastest.clamp(1.0, 5.0));
    let Some((lo, hi)) = job.stock_box else { return Err("Feeds are not optimised: the job has no stock to measure the cuts against".into()) };
    let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    if a.stats.rotary_used.iter().any(|u| *u) {
        return Err("Feeds are not optimised: the stock model is cut from above only, and this program turns the part or the tool".into());
    }
    // each tool as the simulation needs it: its size, and whether its end is round
    let mut tools: HashMap<u32, ToolShape> = HashMap::new();
    for op in job.ops.iter().filter(|o| o.enabled) {
        let kind = match op.tool_kind.like() {
            ToolKind::Ball => ToolKind::Ball,
            ToolKind::Drill => ToolKind::Drill,
            ToolKind::ChamferMill => ToolKind::ChamferMill,
            _ => ToolKind::Flat,
        };
        tools.entry(op.tool).or_insert_with(|| ToolShape::new(op.diameter, kind));
    }
    let lines: Vec<&str> = text.lines().collect();
    let mut stock = Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 260);
    // for each line: what its feed moves took off, how far they went across and in all, and with which tool
    let mut took = vec![0.0f64; lines.len()];
    let mut across = vec![0.0f64; lines.len()];
    let mut along = vec![0.0f64; lines.len()];
    let mut feeds = vec![false; lines.len()];
    let mut tool_of = vec![0u32; lines.len()];
    for s in &a.segments {
        let rapid = s.kind == MoveKind::Rapid;
        let before = stock.taken;
        stock.cut(s.from, s.to, tools.get(&s.tool).copied().unwrap_or_else(|| ToolShape::flat(6.0)), rapid);
        if !rapid && s.line < lines.len() {
            took[s.line] += stock.taken - before;
            let flat = (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]);
            across[s.line] += flat;
            along[s.line] += flat.hypot(s.to[2] - s.from[2]);
            feeds[s.line] = true;
            tool_of[s.line] = s.tool;
        }
    }
    // ---- what each tool usually takes: the cut nine tenths of its cutting travel is no heavier than
    let mut usual: HashMap<u32, f64> = HashMap::new();
    for tool in tool_of.iter().copied().collect::<std::collections::HashSet<u32>>() {
        let mut cuts: Vec<(f64, f64)> = (0..lines.len()).filter(|k| tool_of[*k] == tool && across[*k] > 1e-6 && took[*k] / across[*k] > 0.01).map(|k| (took[k] / across[k], across[k])).collect();
        cuts.sort_by(|a, b| a.0.total_cmp(&b.0));
        let total: f64 = cuts.iter().map(|c| c.1).sum();
        let mut gone = 0.0;
        for (w, l) in cuts {
            gone += l;
            if gone >= 0.9 * total {
                usual.insert(tool, w);
                break;
            }
        }
    }
    // ---- the program again, each cutting move with the feed that suits what it takes ----------
    let mut out: Vec<String> = Vec::with_capacity(lines.len());
    let (mut asked, mut now) = (0.0f64, 0.0f64);
    let mut gain = Gain::default();
    for (k, line) in lines.iter().enumerate() {
        let word = feed_word(line);
        if let Some((_, _, f)) = word {
            asked = f;
        }
        let cutting = feeds[k] && across[k] > 1e-6;
        let want = match (cutting, usual.get(&tool_of[k])) {
            (true, Some(usual)) if asked > 0.0 => {
                let each = took[k] / across[k];
                // air, or next to it: as fast as is allowed. Otherwise by the square root of how
                // much lighter or heavier the cut is than usual, which is gentler than keeping
                // the rate of metal removal the same and nearer to what the chip thickness asks
                let by = if each < 0.02 * usual { fastest } else { (usual / each).sqrt().clamp(slowest, fastest) };
                // (in steps of a tenth, so the feed is not different on every line)
                // and never past the limits for the sake of a round number
                (asked * ((by * 10.0).round() / 10.0).clamp(slowest, fastest)).round()
            }
            // a tool that never touches the stock is in the air the whole way
            (true, None) if asked > 0.0 => (asked * fastest).round(),
            // not a cutting move: whatever the toolpath asked for
            _ => asked,
        };
        if feeds[k] {
            // (all the way the tool is fed, down and up as well as across: a ball going over the sides of a part
            // travels mostly up and down)
            if asked > 0.0 {
                gain.before += along[k] / asked * 60.0;
                gain.after += along[k] / want.max(1.0) * 60.0;
            }
            if (want - now).abs() > 0.5 && want > 0.0 {
                let code_end = line.find('(').unwrap_or(line.len());
                let f = format!("F{}", super::num(want));
                let new = match word {
                    Some((a, b, _)) => format!("{}{}{}", &line[..a], f, &line[b..]),
                    None => format!("{} {}{}", line[..code_end].trim_end(), f, if code_end < line.len() { format!(" {}", &line[code_end..]) } else { String::new() }),
                };
                if cutting && (want - asked).abs() > 0.5 {
                    gain.changed += 1;
                }
                out.push(new);
                now = want;
                continue;
            }
        }
        if let Some((_, _, f)) = word {
            now = f;
        }
        out.push(line.to_string());
    }
    let mut text = out.join("\n");
    text.push('\n');
    Ok((text, gain))
}
