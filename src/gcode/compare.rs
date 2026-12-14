//! Two programs compared, line by line: which lines are in both, which were changed, and which are in one only.
//!
//! The lines are matched in order, as many as can be (the longest run of lines common to both), so a block
//! put in or taken out shows as that block and nothing after it. A program that has only been renumbered, spaced
//! out differently or had its comments changed would show every line as changed: so each of those can be left
//! out of the comparison.

use std::collections::HashMap;

/// What is not to count as a difference.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct Ignore {
    /// The line number a line starts with (N10).
    pub numbers: bool,
    /// Spaces and tabs, and lines with nothing on them.
    pub spacing: bool,
    /// Comments, in brackets or after a semicolon, and lines that are nothing else.
    pub comments: bool,
}

/// How a row of the comparison stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// The line is in both programs.
    Same,
    /// A line of the first program, and the line of the second that stands in its place.
    Changed,
    /// A line of the first program that the second does not have.
    Removed,
    /// A line of the second program that the first does not have.
    Added,
    /// A line left out of the comparison by what is ignored: a comment, or a line with nothing on it.
    Passed,
}

/// One row of the comparison: a line of the first program, of the second, or one of each side by side.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Row {
    pub kind: Kind,
    /// Which line of the first program (counted from 0), and which of the second.
    pub a: Option<usize>,
    pub b: Option<usize>,
}

/// Two programs, compared.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Compared {
    /// The lines of each.
    pub a: Vec<String>,
    pub b: Vec<String>,
    pub rows: Vec<Row>,
    pub same: usize,
    pub changed: usize,
    pub removed: usize,
    pub added: usize,
}

impl Compared {
    /// Whether nothing differs.
    pub fn alike(&self) -> bool {
        self.changed + self.removed + self.added == 0
    }

    /// The rows at which a run of differences starts.
    pub fn starts(&self) -> Vec<usize> {
        let differs = |r: &Row| !matches!(r.kind, Kind::Same | Kind::Passed);
        (0..self.rows.len()).filter(|&k| differs(&self.rows[k]) && (k == 0 || !differs(&self.rows[k - 1]))).collect()
    }

    /// What was found, in a few words.
    pub fn says(&self) -> String {
        if self.alike() {
            return "The two programs are the same".to_string();
        }
        let part = |n: usize, what: &str| (n > 0).then(|| format!("{} line{} {}", n, if n == 1 { "" } else { "s" }, what));
        [part(self.changed, "changed"), part(self.added, "added"), part(self.removed, "removed")].into_iter().flatten().collect::<Vec<_>>().join(", ")
    }
}

/// A line as it is compared: without what is ignored. `None` if that leaves the line out of the comparison.
fn key(line: &str, ignore: Ignore) -> Option<String> {
    let mut s = String::with_capacity(line.len());
    // comments
    if ignore.comments {
        let mut depth = 0usize;
        for c in line.chars() {
            match c {
                '(' => depth += 1,
                ')' if depth > 0 => depth -= 1,
                ';' if depth == 0 => break,
                _ if depth == 0 => s.push(c),
                _ => {}
            }
        }
    } else {
        s.push_str(line);
    }
    let had_comment = s.len() != line.len();
    // the line number: an N word at the start of the line, after a block-delete slash if there is one
    if ignore.numbers {
        let lead = s.len() - s.trim_start().len();
        let rest = &s[lead..];
        let (slash, rest) = match rest.strip_prefix('/') {
            Some(r) => ("/", r.trim_start()),
            None => ("", rest),
        };
        if let Some(after) = rest.strip_prefix(['N', 'n']) {
            let digits = after.len() - after.trim_start_matches(|c: char| c.is_ascii_digit()).len();
            if digits > 0 {
                s = format!("{}{}{}", &s[..lead], slash, after[digits..].trim_start());
            }
        }
    }
    if ignore.spacing {
        s.retain(|c| !c.is_whitespace());
    } else if ignore.comments || ignore.numbers {
        // (what was taken out leaves no gap behind to count)
        s = s.trim().to_string();
    }
    let empty = s.trim().is_empty();
    if empty && ((ignore.spacing && line.trim().is_empty()) || (ignore.comments && had_comment)) {
        return None;
    }
    Some(s)
}

/// Compare two programs.
pub fn compare(a: &str, b: &str, ignore: Ignore) -> Compared {
    let a: Vec<String> = a.lines().map(str::to_string).collect();
    let b: Vec<String> = b.lines().map(str::to_string).collect();
    // each line that is compared, as a number: the same number for the same line
    let mut names: HashMap<String, u32> = HashMap::new();
    let mut number = |lines: &[String]| -> (Vec<u32>, Vec<usize>) {
        let (mut ids, mut at) = (Vec::new(), Vec::new());
        for (k, line) in lines.iter().enumerate() {
            if let Some(key) = key(line, ignore) {
                let n = names.len() as u32;
                ids.push(*names.entry(key).or_insert(n));
                at.push(k);
            }
        }
        (ids, at)
    };
    let (ia, at_a) = number(&a);
    let (ib, at_b) = number(&b);
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    matches(&ia, &ib, 0, 0, &mut pairs);

    // ---- the rows: what is between one matched pair and the next is removed, added, or changed where there
    // is some of each; and the lines left out of the comparison are put back in where they stand ----
    let mut out = Compared { rows: Vec::with_capacity(a.len().max(b.len())), ..Default::default() };
    let (mut next_a, mut next_b) = (0usize, 0usize);
    // (lines passed over, up to these lines of each program)
    let passed = |out: &mut Compared, to_a: usize, to_b: usize, next_a: &mut usize, next_b: &mut usize| {
        while *next_a < to_a || *next_b < to_b {
            let (la, lb) = ((*next_a < to_a).then_some(*next_a), (*next_b < to_b).then_some(*next_b));
            out.rows.push(Row { kind: Kind::Passed, a: la, b: lb });
            *next_a += usize::from(la.is_some());
            *next_b += usize::from(lb.is_some());
        }
    };
    let (mut i, mut j) = (0usize, 0usize);
    for &(pi, pj) in pairs.iter().chain(std::iter::once(&(ia.len(), ib.len()))) {
        // between the last pair and this one
        let both = (pi - i).min(pj - j);
        for k in 0..(pi - i).max(pj - j) {
            let (la, lb) = ((i + k < pi).then(|| at_a[i + k]), (j + k < pj).then(|| at_b[j + k]));
            passed(&mut out, la.unwrap_or(next_a), lb.unwrap_or(next_b), &mut next_a, &mut next_b);
            let kind = if k < both {
                out.changed += 1;
                Kind::Changed
            } else if la.is_some() {
                out.removed += 1;
                Kind::Removed
            } else {
                out.added += 1;
                Kind::Added
            };
            out.rows.push(Row { kind, a: la, b: lb });
            next_a = la.map_or(next_a, |l| l + 1);
            next_b = lb.map_or(next_b, |l| l + 1);
        }
        if pi < ia.len() {
            let (la, lb) = (at_a[pi], at_b[pj]);
            passed(&mut out, la, lb, &mut next_a, &mut next_b);
            out.rows.push(Row { kind: Kind::Same, a: Some(la), b: Some(lb) });
            out.same += 1;
            (next_a, next_b) = (la + 1, lb + 1);
        }
        (i, j) = (pi + 1, pj + 1);
    }
    passed(&mut out, a.len(), b.len(), &mut next_a, &mut next_b);
    out.a = a;
    out.b = b;
    out
}

/// The most cells a table of two stretches may have for the longest common run to be worked out exactly.
const TABLE: usize = 4_000_000;

/// The lines of `a` and `b` that match, in order: as (place in a, place in b), each place counted from `oa`
/// and `ob`.
fn matches(a: &[u32], b: &[u32], oa: usize, ob: usize, out: &mut Vec<(usize, usize)>) {
    // what they start with and end with in common
    let head = a.iter().zip(b).take_while(|(x, y)| x == y).count();
    out.extend((0..head).map(|k| (oa + k, ob + k)));
    let (a, b) = (&a[head..], &b[head..]);
    let (oa, ob) = (oa + head, ob + head);
    let tail = a.iter().rev().zip(b.iter().rev()).take_while(|(x, y)| x == y).count();
    let (ma, mb) = (&a[..a.len() - tail], &b[..b.len() - tail]);
    if !ma.is_empty() && !mb.is_empty() {
        if ma.len().saturating_mul(mb.len()) <= TABLE {
            table(ma, mb, oa, ob, out);
        } else {
            anchored(ma, mb, oa, ob, out);
        }
    }
    out.extend((0..tail).map(|k| (oa + ma.len() + k, ob + mb.len() + k)));
}

/// The longest common run of two short stretches, worked out exactly.
fn table(a: &[u32], b: &[u32], oa: usize, ob: usize, out: &mut Vec<(usize, usize)>) {
    let (n, m) = (a.len(), b.len());
    // t[i][j]: the longest common run of a[i..] and b[j..]
    let mut t = vec![0u32; (n + 1) * (m + 1)];
    let w = m + 1;
    for i in (0..n).rev() {
        for j in (0..m).rev() {
            t[i * w + j] = if a[i] == b[j] { t[(i + 1) * w + j + 1] + 1 } else { t[(i + 1) * w + j].max(t[i * w + j + 1]) };
        }
    }
    let (mut i, mut j) = (0, 0);
    while i < n && j < m {
        if a[i] == b[j] {
            out.push((oa + i, ob + j));
            i += 1;
            j += 1;
        } else if t[(i + 1) * w + j] >= t[i * w + j + 1] {
            i += 1;
        } else {
            j += 1;
        }
    }
}

/// Two long stretches: the lines that are in each exactly once are matched first, as many as keep their order,
/// and what lies between one such line and the next is matched by itself. With no such line to go by, nothing
/// in the stretch is matched.
fn anchored(a: &[u32], b: &[u32], oa: usize, ob: usize, out: &mut Vec<(usize, usize)>) {
    let mut seen: HashMap<u32, (u32, usize, u32, usize)> = HashMap::new();
    for (k, id) in a.iter().enumerate() {
        let e = seen.entry(*id).or_insert((0, 0, 0, 0));
        e.0 += 1;
        e.1 = k;
    }
    for (k, id) in b.iter().enumerate() {
        if let Some(e) = seen.get_mut(id) {
            e.2 += 1;
            e.3 = k;
        }
    }
    // (in the order they come in a)
    let mut once: Vec<(usize, usize)> = seen.values().filter(|e| e.0 == 1 && e.2 == 1).map(|e| (e.1, e.3)).collect();
    once.sort_unstable();
    // the longest run of them whose places in b go up too
    let mut tails: Vec<usize> = Vec::new();
    let mut before: Vec<Option<usize>> = vec![None; once.len()];
    for k in 0..once.len() {
        let at = tails.partition_point(|&t| once[t].1 < once[k].1);
        before[k] = at.checked_sub(1).map(|p| tails[p]);
        if at == tails.len() {
            tails.push(k);
        } else {
            tails[at] = k;
        }
    }
    let mut anchors: Vec<(usize, usize)> = Vec::with_capacity(tails.len());
    let mut k = tails.last().copied();
    while let Some(n) = k {
        anchors.push(once[n]);
        k = before[n];
    }
    anchors.reverse();
    if anchors.is_empty() {
        return;
    }
    let (mut i, mut j) = (0, 0);
    for (ai, bj) in anchors {
        matches(&a[i..ai], &b[j..bj], oa + i, ob + j, out);
        out.push((oa + ai, ob + bj));
        (i, j) = (ai + 1, bj + 1);
    }
    matches(&a[i..], &b[j..], oa + i, ob + j, out);
}

#[cfg(test)]
mod tests {
    use super::*;

    const NONE: Ignore = Ignore { numbers: false, spacing: false, comments: false };

    /// The rows as letters: = same, ~ changed, - removed, + added, . passed.
    fn letters(c: &Compared) -> String {
        c.rows.iter().map(|r| match r.kind { Kind::Same => '=', Kind::Changed => '~', Kind::Removed => '-', Kind::Added => '+', Kind::Passed => '.' }).collect()
    }

    /// Every line of each program is in the rows once, in order, and the counts are the rows'.
    fn sound(c: &Compared) {
        let a: Vec<usize> = c.rows.iter().filter_map(|r| r.a).collect();
        let b: Vec<usize> = c.rows.iter().filter_map(|r| r.b).collect();
        assert_eq!(a, (0..c.a.len()).collect::<Vec<_>>());
        assert_eq!(b, (0..c.b.len()).collect::<Vec<_>>());
        let count = |k: Kind| c.rows.iter().filter(|r| r.kind == k).count();
        assert_eq!((c.same, c.changed, c.removed, c.added), (count(Kind::Same), count(Kind::Changed), count(Kind::Removed), count(Kind::Added)));
        for r in &c.rows {
            match r.kind {
                Kind::Same | Kind::Changed => assert!(r.a.is_some() && r.b.is_some()),
                Kind::Removed => assert!(r.a.is_some() && r.b.is_none()),
                Kind::Added => assert!(r.a.is_none() && r.b.is_some()),
                Kind::Passed => assert!(r.a.is_some() || r.b.is_some()),
            }
        }
    }

    #[test]
    fn the_same_program_is_the_same() {
        let p = "O1000\nG90 G54\nT1 M6\nG0 X0 Y0\nM30\n";
        let c = compare(p, p, NONE);
        sound(&c);
        assert!(c.alike());
        assert_eq!(letters(&c), "=====");
        assert_eq!(c.says(), "The two programs are the same");
        assert!(c.starts().is_empty());
        let none = compare("", "", NONE);
        assert!(none.alike() && none.rows.is_empty());
    }

    #[test]
    fn a_line_changed_one_added_and_one_removed() {
        let a = "O1000\nG90 G54\nT1 M6\nS3000 M3\nG0 X0 Y0\nG1 Z-1. F100.\nG1 X50.\nG0 Z5.\nM5\nM30\n";
        let b = "O1000\nG90 G54\nT1 M6\nG0 X0 Y0\nG1 Z-2. F100.\nG1 X50.\nG1 Y20.\nG0 Z5.\nM5\nM30\n";
        let c = compare(a, b, NONE);
        sound(&c);
        assert_eq!(letters(&c), "===-=~=+===");
        assert_eq!((c.changed, c.added, c.removed), (1, 1, 1));
        assert_eq!(c.says(), "1 line changed, 1 line added, 1 line removed");
        assert_eq!(c.starts(), [3, 5, 7]);
        // (the changed row has the line of each, side by side)
        let row = c.rows[5];
        assert_eq!((c.a[row.a.unwrap()].as_str(), c.b[row.b.unwrap()].as_str()), ("G1 Z-1. F100.", "G1 Z-2. F100."));
    }

    #[test]
    fn a_block_put_in_shows_as_that_block_and_nothing_after_it() {
        let a: String = (0..40).map(|k| format!("G1 X{k}. Y{k}.\n")).collect();
        let mut lines: Vec<String> = a.lines().map(str::to_string).collect();
        lines.splice(10..10, ["G0 Z5.".to_string(), "M0".to_string(), "G0 Z1.".to_string()]);
        let b = lines.join("\n");
        let c = compare(&a, &b, NONE);
        sound(&c);
        assert_eq!((c.same, c.changed, c.added, c.removed), (40, 0, 3, 0));
        assert_eq!(c.starts(), [10]);
        // and the other way about, taken out
        let c = compare(&b, &a, NONE);
        sound(&c);
        assert_eq!((c.same, c.changed, c.added, c.removed), (40, 0, 0, 3));
    }

    #[test]
    fn a_renumbered_program_is_all_changed_unless_line_numbers_are_ignored() {
        let a = "N10 G90 G54\nN20 T1 M6\nN30 G0 X0 Y0\n/N40 G1 Z-1. F100.\nN50 M30\n";
        let b = "N5 G90 G54\nN10 T1 M6\nN15 G0 X0 Y0\n/ N20 G1 Z-1. F100.\nN25 M30\n";
        let c = compare(a, b, NONE);
        sound(&c);
        assert_eq!(letters(&c), "~~~~~");
        let c = compare(a, b, Ignore { numbers: true, ..NONE });
        sound(&c);
        assert!(c.alike(), "{}", letters(&c));
        // (a word that only starts with N is not a line number, and a real change still shows)
        let c = compare("N10 G1 X1.\nNOTE\n", "N20 G1 X2.\nNOTE\n", Ignore { numbers: true, ..NONE });
        assert_eq!(letters(&c), "~=");
    }

    #[test]
    fn spacing_and_blank_lines_can_be_ignored() {
        let a = "G1 X10. Y5. F200.\n\nG0 Z5.\nM30\n";
        let b = "G1X10.Y5.F200.\nG0  Z5.\n\n\nM30\n";
        let c = compare(a, b, NONE);
        sound(&c);
        assert!(!c.alike());
        let c = compare(a, b, Ignore { spacing: true, ..NONE });
        sound(&c);
        assert!(c.alike(), "{}", letters(&c));
        assert_eq!(letters(&c), "=.=..=", "the lines with nothing on them are shown, passed over");
    }

    #[test]
    fn comments_can_be_ignored() {
        let a = "(PLATE REV A)\nT1 M6 (10MM END MILL)\nG0 X0 Y0\nM30 ; end\n";
        let b = "(PLATE REV B)\n(POSTED TODAY)\nT1 M6 (10 MM FLAT)\nG0 X0 Y0\nM30\n";
        let c = compare(a, b, NONE);
        sound(&c);
        assert_eq!((c.same, c.changed, c.added), (1, 3, 1), "{}", letters(&c));
        let c = compare(a, b, Ignore { comments: true, ..NONE });
        sound(&c);
        assert!(c.alike(), "{}", letters(&c));
        assert_eq!(letters(&c), "..===", "a comment line beside a comment line, and one by itself");
        // (a line with nothing on it is still a line, when only comments are ignored)
        let c = compare("G0 X1\n\nM30\n", "G0 X1\nM30\n", Ignore { comments: true, ..NONE });
        assert_eq!(letters(&c), "=-=");
    }

    #[test]
    fn long_programs_that_differ_a_little_are_matched_by_the_lines_that_come_once() {
        // (far too long for the table: 3000 lines each way, with repeats in between that are not to go astray)
        let line = |k: usize| if k % 3 == 0 { "G0 Z5.".to_string() } else { format!("G1 X{}. Y{}.", k, k * 2) };
        let a: Vec<String> = (0..3000).map(line).collect();
        let mut b = a.clone();
        b[0] = "G0 Z9.".to_string();
        b[1500] = "G1 X1. Y1. F50.".to_string();
        b.insert(2000, "M0".to_string());
        b.remove(700);
        b[2999] = "M2".to_string();
        let c = compare(&a.join("\n"), &b.join("\n"), NONE);
        sound(&c);
        assert_eq!((c.changed, c.added, c.removed), (3, 1, 1), "{}", c.says());
        assert_eq!(c.same, 2996);
    }

    #[test]
    fn long_programs_with_nothing_in_common_are_all_changed() {
        let a: String = (0..2500).map(|k| format!("N{} G1 X{}.\n", k * 10, k)).collect();
        let b: String = (0..2600).map(|k| format!("N{} G1 X{}.\n", k * 5 + 1, k)).collect();
        let c = compare(&a, &b, NONE);
        sound(&c);
        assert_eq!((c.same, c.changed, c.added, c.removed), (0, 2500, 100, 0));
        let c = compare(&a, &b, Ignore { numbers: true, ..NONE });
        sound(&c);
        assert_eq!((c.same, c.changed, c.added, c.removed), (2500, 0, 100, 0));
    }

    #[test]
    fn nothing_against_something() {
        let c = compare("", "G0 X1\nM30\n", NONE);
        sound(&c);
        assert_eq!(letters(&c), "++");
        let c = compare("G0 X1\nM30\n", "", NONE);
        sound(&c);
        assert_eq!(letters(&c), "--");
    }
}
