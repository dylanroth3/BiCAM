//! Predictive text: what the word being typed could turn into.

use super::parse::{parse_line, Line, TokenKind};
use super::reference::{all_codes, Dialect};

#[derive(Debug, Clone, PartialEq)]
pub struct Suggestion {
    /// The text that replaces what has been typed.
    pub insert: String,
    /// What it is, e.g. "Clockwise arc".
    pub name: String,
    /// The words it usually takes, e.g. "X Y Z I J K | R, F".
    pub params: String,
    pub desc: String,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Completion {
    /// Byte offset in the line where the word being typed starts.
    pub start: usize,
    /// The word so far.
    pub typed: String,
    pub items: Vec<Suggestion>,
}

impl Completion {
    /// Nothing left to offer: the one suggestion is what is already there. It
    /// is still worth showing, as a reminder of what the code takes.
    pub fn is_only_a_reminder(&self) -> bool {
        self.items.len() == 1 && self.items[0].insert.eq_ignore_ascii_case(&self.typed)
    }
}

/// Does this program write its codes with a leading zero (G01, M03)?
pub fn uses_padded_codes(text: &str) -> bool {
    let padded = ["G00", "G01", "G02", "G03", "M03", "M05", "M08", "M09"].iter().filter(|c| text.contains(*c)).count();
    let plain = ["G0 ", "G1 ", "G2 ", "G3 ", "M3 ", "M5 ", "M8 ", "M9 "].iter().filter(|c| text.contains(*c)).count();
    padded > plain
}

/// The line number that would come next at `line`, following the numbering
/// already in the program: the last N before it, plus the step in use.
pub fn next_line_number(lines: &[Line], line: usize) -> Option<u32> {
    let mut before = lines.iter().take(line).rev().filter_map(|l| l.n);
    let last = before.next()?;
    let step = match before.next() {
        Some(prev) if last > prev => last - prev,
        _ => 10.0,
    };
    Some((last + step) as u32)
}

/// Suggestions for the word that ends at `cursor` (a byte offset in `line`).
/// `None` when there is nothing useful to offer: inside a comment, in the
/// middle of a word, or on a word that is not a code.
pub fn complete(line: &str, cursor: usize, dialect: Dialect, padded: bool, next_n: Option<u32>) -> Option<Completion> {
    let cursor = cursor.min(line.len());
    let bytes = line.as_bytes();
    let is_word = |b: u8| b.is_ascii_alphanumeric() || b == b'.';
    // only at the end of a word
    if cursor < bytes.len() && is_word(bytes[cursor]) {
        return None;
    }
    // not in a comment or a message
    let parsed = parse_line(line);
    if parsed.tokens.iter().any(|t| matches!(t.kind, TokenKind::Comment | TokenKind::Text) && t.start < cursor && cursor <= t.end) {
        return None;
    }
    let mut start = cursor;
    while start > 0 && is_word(bytes[start - 1]) {
        start -= 1;
    }
    let typed = &line[start..cursor];
    let first = typed.chars().next()?;
    let rest = &typed[first.len_utf8()..];
    if !rest.bytes().all(|b| b.is_ascii_digit() || b == b'.') {
        return None;
    }
    let lower = first.is_ascii_lowercase();
    let letter = first.to_ascii_uppercase();
    let mut items: Vec<Suggestion> = Vec::new();
    match letter {
        'G' | 'M' => {
            // G01 means G1: compare without the leading zeros
            let trimmed = rest.trim_start_matches('0');
            let number = if trimmed.is_empty() || trimmed.starts_with('.') { if rest.is_empty() { "" } else { "0" } } else { trimmed };
            let just_zero = rest.chars().all(|c| c == '0') && !rest.is_empty();
            let spell = |code: &str| -> String {
                let num = &code[1..];
                let num = if padded && num.len() == 1 { format!("0{}", num) } else { num.to_string() };
                format!("{}{}", if lower { letter.to_ascii_lowercase() } else { letter }, num)
            };
            // the user's own codes are offered along with the built-in ones
            for c in all_codes().into_iter().filter(|c| c.supports(dialect) && c.code.starts_with(letter)) {
                let code_num = &c.code[1..];
                // "G0" may be the start of G01..G09 as well as G0 itself
                let hit = code_num.starts_with(number) || (just_zero && code_num.len() == 1);
                if !hit || items.iter().any(|s| s.insert.eq_ignore_ascii_case(&spell(c.code))) {
                    continue;
                }
                items.push(Suggestion { insert: spell(c.code), name: c.name.to_string(), params: c.params.to_string(), desc: c.desc.to_string() });
            }
            // what has been typed, if it is a code already, comes first
            if let Some(k) = items.iter().position(|s| s.insert.eq_ignore_ascii_case(typed)) {
                let exact = items.remove(k);
                items.insert(0, exact);
            }
            items.truncate(40);
        }
        'N' => {
            // the next line number, at the start of a line
            let lead = line[..start].trim();
            let n = next_n?;
            let text = n.to_string();
            if !(lead.is_empty() || lead == "/") || !text.starts_with(rest) || text == rest {
                return None;
            }
            items.push(Suggestion {
                insert: format!("{}{}", if lower { 'n' } else { 'N' }, text),
                name: "Next line number".to_string(),
                params: String::new(),
                desc: "Continues the numbering used above.".to_string(),
            });
        }
        _ => return None,
    }
    (!items.is_empty()).then(|| Completion { start, typed: typed.to_string(), items })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::parse::parse_program;

    fn offers(line: &str, dialect: Dialect) -> Vec<String> {
        complete(line, line.len(), dialect, false, None).map(|c| c.items.into_iter().map(|s| s.insert).collect()).unwrap_or_default()
    }

    #[test]
    fn codes_that_start_with_what_was_typed() {
        let g = offers("G", Dialect::Grbl);
        assert_eq!(&g[..4], ["G0", "G1", "G2", "G3"]);
        let g2 = offers("N10 G2", Dialect::Fanuc);
        assert_eq!(g2[0], "G2");
        assert!(g2.contains(&"G20".to_string()) && g2.contains(&"G28".to_string()) && !g2.contains(&"G3".to_string()));
        assert_eq!(offers("G38.", Dialect::Grbl), ["G38.2", "G38.3", "G38.4", "G38.5"]);
        // only what this controller has
        assert!(offers("M10", Dialect::Marlin).contains(&"M104".to_string()));
        assert!(!offers("M10", Dialect::Grbl).contains(&"M104".to_string()));
        // on a lathe G7 leads to the turning cycles
        assert!(offers("G7", Dialect::Lathe).contains(&"G71".to_string()));
    }

    #[test]
    fn leading_zeros_and_case_follow_the_program() {
        // G01 is G1
        assert_eq!(offers("G01", Dialect::Fanuc)[0], "G1");
        // in a program written G01 style, suggestions are written that way too
        let c = complete("G0", 2, Dialect::Fanuc, true, None).unwrap();
        let names: Vec<&str> = c.items.iter().map(|s| s.insert.as_str()).collect();
        assert_eq!(&names[..4], ["G00", "G01", "G02", "G03"]);
        assert_eq!(offers("g", Dialect::Grbl)[0], "g0");
        assert!(uses_padded_codes("G00 X1\nG01 X2\nM03"));
        assert!(!uses_padded_codes("G0 X1\nG1 X2\nM3 S1"));
    }

    #[test]
    fn nothing_where_it_would_be_a_nuisance() {
        assert!(complete("(use G", 6, Dialect::Fanuc, false, None).is_none());
        assert!(complete("G1 X10 ; then G", 15, Dialect::Grbl, false, None).is_none());
        assert!(complete("M117 Hello G", 12, Dialect::Marlin, false, None).is_none());
        // in the middle of a word, on a coordinate, on nothing
        assert!(complete("G10", 2, Dialect::Fanuc, false, None).is_none());
        assert!(complete("G1 X1", 5, Dialect::Fanuc, false, None).is_none());
        assert!(complete("G1 ", 3, Dialect::Fanuc, false, None).is_none());
        assert!(complete("G999", 4, Dialect::Fanuc, false, None).is_none());
    }

    #[test]
    fn a_finished_code_is_only_a_reminder() {
        let c = complete("M30", 3, Dialect::Fanuc, false, None).unwrap();
        assert!(c.is_only_a_reminder());
        assert_eq!(c.items[0].name, "Program end and rewind");
        assert!(!complete("G1", 2, Dialect::Fanuc, false, None).unwrap().is_only_a_reminder());
    }

    #[test]
    fn the_next_line_number() {
        let lines = parse_program("N10 G21\nN20 G0 X0\n(note)\n\nN");
        assert_eq!(next_line_number(&lines, 4), Some(30));
        let c = complete("N", 1, Dialect::Fanuc, false, Some(30)).unwrap();
        assert_eq!(c.items[0].insert, "N30");
        // steps of five, and one number alone assumes ten
        assert_eq!(next_line_number(&parse_program("N5 G0\nN10 G1\n"), 2), Some(15));
        assert_eq!(next_line_number(&parse_program("N100 G0\n"), 1), Some(110));
        assert_eq!(next_line_number(&parse_program("G0 X1\n"), 1), None);
        // not once the number is complete, and not in the middle of a line
        assert!(complete("N30", 3, Dialect::Fanuc, false, Some(30)).is_none());
        assert!(complete("G1 N", 4, Dialect::Fanuc, false, Some(30)).is_none());
    }
}
