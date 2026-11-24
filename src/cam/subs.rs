//! Sub-programs: where a program cuts the same moves more than once, as a
//! contour or a pocket does at each depth, the moves are written once as a
//! sub-program and called (M98) each time, which makes a long program short.

use std::collections::HashMap;

/// A line that can go in a sub-program whatever came before it: a cutting
/// move across with its own G word, and no height in it.
fn portable(line: &str) -> bool {
    let code = &line[..line.find('(').unwrap_or(line.len())];
    let mut words = code.split(' ');
    matches!(words.next(), Some("G1" | "G2" | "G3")) && {
        let rest: Vec<&str> = words.collect();
        rest.iter().any(|w| w.starts_with('X') || w.starts_with('Y')) && rest.iter().all(|w| matches!(w.chars().next(), Some('X' | 'Y' | 'I' | 'J' | 'F' | 'R')))
    }
}

/// The program with its repeated runs of moves made into sub-programs,
/// numbered from `first`, and how many were made. A run is worth it when it
/// is at least `shortest` lines long and writing it once saves lines.
pub fn factor(text: &str, first: u32, shortest: usize) -> (String, usize) {
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    // the program proper ends at M30: sub-programs go after it, before the last %
    let Some(end) = lines.iter().position(|l| l == "M30") else { return (text.to_string(), 0) };
    let tail: Vec<String> = lines.split_off(end + 1);
    let mut subs: Vec<Vec<String>> = Vec::new();
    let shortest = shortest.max(3);
    let mut at = 0;
    while at < lines.len() {
        if !portable(&lines[at]) {
            at += 1;
            continue;
        }
        // where else this line is, later on
        let mut places: HashMap<&str, Vec<usize>> = HashMap::new();
        for (k, l) in lines.iter().enumerate().skip(at + 1) {
            if l == &lines[at] {
                places.entry(l.as_str()).or_default().push(k);
            }
        }
        // the longest run from here that is also found, whole, further on
        let mut best = 0;
        for &other in places.get(lines[at].as_str()).map_or(&[][..], |v| &v[..v.len().min(64)]) {
            let mut len = 0;
            while at + len < other && other + len < lines.len() && lines[at + len] == lines[other + len] && portable(&lines[at + len]) {
                len += 1;
            }
            best = best.max(len);
        }
        if best < shortest {
            at += 1;
            continue;
        }
        let run: Vec<String> = lines[at..at + best].to_vec();
        // every place the whole run is, without overlapping
        let mut found = vec![at];
        let mut k = at + best;
        while k + best <= lines.len() {
            if lines[k..k + best] == run[..] {
                found.push(k);
                k += best;
            } else {
                k += 1;
            }
        }
        // written once, with a line to end it and a line for each call: is that shorter?
        if found.len() * best <= best + 1 + found.len() + 1 {
            at += 1;
            continue;
        }
        let number = first + subs.len() as u32;
        for &k in found.iter().rev() {
            lines.splice(k..k + best, [format!("M98 P{number}")]);
        }
        subs.push(run);
        at += 1;
    }
    if subs.is_empty() {
        return (text.to_string(), 0);
    }
    for (k, run) in subs.iter().enumerate() {
        lines.push(format!("O{:04}", first + k as u32));
        lines.extend(run.iter().cloned());
        lines.push("M99".to_string());
    }
    lines.extend(tail);
    let mut out = lines.join("\n");
    out.push('\n');
    (out, subs.len())
}
