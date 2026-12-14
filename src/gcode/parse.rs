//! Tokenizer and line parser for RS-274 style G-code.
//!
//! Every byte of a line belongs to exactly one token, so a line can always be
//! rebuilt verbatim from its tokens. Transforms rely on that.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TokenKind {
    Whitespace,
    /// `N123`
    LineNumber,
    /// A letter followed by a number, e.g. `G1`, `X-10.5`
    Word,
    /// A letter followed by a macro expression, e.g. `X#101`, `Z[#1+2]`
    MacroWord,
    /// `( ... )` or `; ...`
    Comment,
    /// Leading `/`
    BlockDelete,
    /// `%` tape start/end
    Percent,
    /// `*71` checksum
    Checksum,
    /// `#100=...` assignments and other macro text
    Macro,
    /// Free text argument (e.g. after `M117`)
    Text,
    /// A bare address letter with no value, e.g. the `X` in Marlin's `G28 X`
    Flag,
    Error,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Token {
    pub kind: TokenKind,
    /// Byte range within the line.
    pub start: usize,
    pub end: usize,
    /// Upper-cased address letter for word-like tokens.
    pub letter: char,
    /// Numeric value for `Word` / `LineNumber`.
    pub value: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Word {
    pub letter: char,
    pub value: f64,
    /// Index into `Line::tokens`.
    pub token: usize,
    pub start: usize,
    pub end: usize,
}

#[derive(Debug, Clone, PartialEq)]
pub struct ParseError {
    pub start: usize,
    pub end: usize,
    pub message: String,
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct Line {
    pub tokens: Vec<Token>,
    /// All numeric words except the N line number.
    pub words: Vec<Word>,
    pub n: Option<f64>,
    /// Bare address letters (see [`TokenKind::Flag`]) with their byte offset.
    pub flags: Vec<(char, usize)>,
    pub block_delete: bool,
    pub has_macro: bool,
    pub errors: Vec<ParseError>,
    /// A remark saying where the back face of a lathe part is (`BACK FACE AT Z-60.`): where
    /// work at the sub-spindle is drawn from.
    pub back_face: Option<f64>,
    /// A remark saying the program is for a sliding-headstock (Swiss) lathe, whose Z feeds the bar out (`SWISS: Z+`).
    pub swiss: bool,
    /// A remark saying the program is for a wire EDM machine (`WIRE EDM`): it has no spindle, and its own M codes.
    pub wire: bool,
    /// A line that begins a channel of a program for a machine with more than one (`$1`, `$2`): which.
    pub channel: Option<u8>,
    /// A remark saying a sliding headstock has taken a new hold of its bar further back (`RE-GRIPPED: FROM
    /// HERE Z IS 150. LESS ...`): by how much Z is less than the length along the part from here on.
    pub regrip: Option<f64>,
    /// A remark saying the program is in the words of another make of lathe (`POST: CITIZEN CINCOM M32`):
    /// its M codes and its maker's own G codes are that lathe's, not a Fanuc's.
    pub worded: bool,
}

impl Line {
    pub fn get(&self, letter: char) -> Option<f64> {
        self.words.iter().find(|w| w.letter == letter).map(|w| w.value)
    }

    pub fn has(&self, letter: char) -> bool {
        self.words.iter().any(|w| w.letter == letter)
    }

    pub fn codes(&self, letter: char) -> impl Iterator<Item = &Word> {
        self.words.iter().filter(move |w| w.letter == letter)
    }

    pub fn has_code(&self, letter: char, value: f64) -> bool {
        self.codes(letter).any(|w| (w.value - value).abs() < 1e-6)
    }

    /// True when the line carries no executable content.
    pub fn is_blank(&self) -> bool {
        self.words.is_empty() && self.flags.is_empty() && self.n.is_none() && !self.has_macro
    }
}

/// Canonical name of a code: `G1`, `G38.2`, `M30`.
pub fn code_key(letter: char, value: f64) -> String {
    let r = (value * 10.0).round() / 10.0;
    if (r - r.round()).abs() < 1e-9 {
        format!("{}{}", letter, r.round() as i64)
    } else {
        format!("{}{:.1}", letter, r)
    }
}

/// Codes after which the rest of the line is free text.
fn takes_text(letter: char, value: f64) -> bool {
    letter == 'M' && matches!(value as i64, 23 | 28 | 32 | 117 | 118) && value.fract() == 0.0
}

/// `S2=1500` after a code: a lathe's back spindle set turning (`M23 S2=1500`), not the name of a file.
fn names_a_spindle(b: &[u8], i: usize) -> bool {
    let k = skip_inline_ws(b, i);
    k + 3 < b.len() && matches!(b[k], b'S' | b's') && b[k + 1].is_ascii_digit() && b[k + 2] == b'=' && b[k + 3].is_ascii_digit()
}

fn is_keyword(s: &str) -> bool {
    const KW: &[&str] = &[
        "IF", "THEN", "ELSE", "ELSEIF", "ENDIF", "WHILE", "ENDWHILE", "DO", "END", "GOTO", "SUB",
        "ENDSUB", "CALL", "RETURN", "REPEAT", "ENDREPEAT", "BREAK", "CONTINUE", "POPEN", "PCLOS",
        "DPRNT", "BPRNT", "SETVN",
    ];
    KW.iter().any(|k| k.eq_ignore_ascii_case(s))
}

fn scan_number(b: &[u8], mut i: usize) -> Option<usize> {
    let start = i;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let mut digits = 0;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
        digits += 1;
    }
    if i < b.len() && b[i] == b'.' {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
            digits += 1;
        }
    }
    if digits == 0 {
        return None;
    }
    let _ = start;
    Some(i)
}

fn skip_inline_ws(b: &[u8], mut i: usize) -> usize {
    while i < b.len() && (b[i] == b' ' || b[i] == b'\t') {
        i += 1;
    }
    i
}

/// Scan a macro expression operand: `#101`, `#<name>`, `[ ... ]` (nested).
fn scan_macro_operand(b: &[u8], mut i: usize) -> usize {
    if i < b.len() && b[i] == b'-' {
        i += 1;
    }
    while i < b.len() && b[i] == b'#' {
        i += 1;
    }
    if i < b.len() && b[i] == b'[' {
        let mut depth = 0;
        while i < b.len() {
            match b[i] {
                b'[' => depth += 1,
                b']' => {
                    depth -= 1;
                    if depth == 0 {
                        return i + 1;
                    }
                }
                _ => {}
            }
            i += 1;
        }
        return i;
    }
    if i < b.len() && b[i] == b'<' {
        while i < b.len() && b[i] != b'>' {
            i += 1;
        }
        return (i + 1).min(b.len());
    }
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    i
}

pub fn parse_line(src: &str) -> Line {
    // (a program for a machine with two channels: `$1` and `$2` begin each one's part of it, and a line that
    // begins `!` has one wait for the other. Neither is a word of the program: they are read as remarks are)
    let bare = src.trim();
    let digits = bare.strip_prefix('$').map(|r| r.split(|c: char| c == '(' || c == ';' || c.is_whitespace()).next().unwrap_or(""));
    if bare.starts_with('!') || digits.is_some_and(|d| !d.is_empty() && d.len() <= 2 && d.bytes().all(|c| c.is_ascii_digit())) {
        let mut line = Line::default();
        line.tokens.push(Token { kind: TokenKind::Comment, start: 0, end: src.len(), letter: ' ', value: 0.0 });
        line.channel = digits.and_then(|d| d.parse::<u8>().ok());
        return line;
    }
    let mut line = parse_words(src);
    if let Some(at) = src.find("BACK FACE AT Z") {
        let rest = &src[at + 14..];
        let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).unwrap_or(rest.len());
        line.back_face = rest[..end].parse::<f64>().ok();
    }
    // (a wire machine, or a plasma, laser or waterjet table: none has a spindle, and M3 starts the cut)
    line.wire = src.contains("( WIRE EDM") || (src.contains(" CUTTING, KERF ") && src.trim_start().starts_with('('));
    line.swiss = src.contains("( SWISS: Z+");
    line.worded = src.trim_start().starts_with("( POST: ");
    if let Some(at) = src.find("RE-GRIPPED: FROM HERE Z IS ") {
        let rest = &src[at + 27..];
        let end = rest.find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-')).unwrap_or(rest.len());
        line.regrip = rest[..end].parse::<f64>().ok();
    }
    line
}

fn parse_words(src: &str) -> Line {
    let b = src.as_bytes();
    let mut line = Line::default();
    let mut i = 0;
    let mut seen_content = false;

    let push = |line: &mut Line, kind, start, end, letter, value| {
        line.tokens.push(Token { kind, start, end, letter, value });
    };

    while i < b.len() {
        let c = b[i];
        let start = i;
        match c {
            b' ' | b'\t' | b'\r' => {
                while i < b.len() && matches!(b[i], b' ' | b'\t' | b'\r') {
                    i += 1;
                }
                push(&mut line, TokenKind::Whitespace, start, i, ' ', 0.0);
                continue;
            }
            b';' => {
                push(&mut line, TokenKind::Comment, start, b.len(), ' ', 0.0);
                i = b.len();
                continue;
            }
            b'(' => {
                let close = b[i..].iter().position(|&x| x == b')');
                match close {
                    Some(off) => {
                        i += off + 1;
                        push(&mut line, TokenKind::Comment, start, i, ' ', 0.0);
                    }
                    None => {
                        i = b.len();
                        push(&mut line, TokenKind::Comment, start, i, ' ', 0.0);
                        line.errors.push(ParseError {
                            start,
                            end: i,
                            message: "Unterminated comment: missing ')'".into(),
                        });
                    }
                }
                continue;
            }
            b'%' => {
                i += 1;
                push(&mut line, TokenKind::Percent, start, i, ' ', 0.0);
            }
            b'/' if !seen_content => {
                i += 1;
                // optional block-delete level digit
                while i < b.len() && b[i].is_ascii_digit() {
                    i += 1;
                }
                line.block_delete = true;
                push(&mut line, TokenKind::BlockDelete, start, i, ' ', 0.0);
            }
            b'*' => {
                i += 1;
                while i < b.len() && b[i].is_ascii_digit() {
                    i += 1;
                }
                push(&mut line, TokenKind::Checksum, start, i, ' ', 0.0);
            }
            b'#' => {
                // parameter assignment: consume to end of line or comment
                while i < b.len() && b[i] != b';' && b[i] != b'(' {
                    i += 1;
                }
                let mut end = i;
                while end > start && matches!(b[end - 1], b' ' | b'\t' | b'\r') {
                    end -= 1;
                }
                i = end;
                line.has_macro = true;
                push(&mut line, TokenKind::Macro, start, i, ' ', 0.0);
            }
            c if c.is_ascii_alphabetic() => {
                let letter = (c as char).to_ascii_uppercase();
                // Macro keywords (IF, WHILE, GOTO, DO, END, ...) and named O-words.
                let mut w = i;
                while w < b.len() && b[w].is_ascii_alphabetic() {
                    w += 1;
                }
                if w - i >= 2 && is_keyword(&src[i..w]) {
                    while i < b.len() && b[i] != b';' && b[i] != b'(' {
                        i += 1;
                    }
                    let mut end = i;
                    while end > start && matches!(b[end - 1], b' ' | b'\t' | b'\r') {
                        end -= 1;
                    }
                    i = end;
                    line.has_macro = true;
                    push(&mut line, TokenKind::Macro, start, i, ' ', 0.0);
                    seen_content = true;
                    continue;
                }
                let after = skip_inline_ws(b, i + 1);
                if after < b.len()
                    && (b[after] == b'#'
                        || b[after] == b'['
                        || b[after] == b'<'
                        || (b[after] == b'-' && after + 1 < b.len() && matches!(b[after + 1], b'#' | b'[')))
                {
                    i = scan_macro_operand(b, after);
                    line.has_macro = true;
                    push(&mut line, TokenKind::MacroWord, start, i, letter, 0.0);
                } else if let Some(end) = scan_number(b, after) {
                    let (mut end, mut value) = (end, src[after..end].parse::<f64>().unwrap_or(0.0));
                    // (a control with more than one spindle names the spindle with its speed: `S1=3000`, `S2=1500`.
                    // The speed is the word's value)
                    if letter == 'S' && end == after + 1 && b[after].is_ascii_digit() && end < b.len() && b[end] == b'=' {
                        if let Some(last) = scan_number(b, end + 1) {
                            value = src[end + 1..last].parse().unwrap_or(0.0);
                            end = last;
                        }
                    }
                    i = end;
                    if letter == 'N' && line.n.is_none() && line.words.is_empty() {
                        line.n = Some(value);
                        push(&mut line, TokenKind::LineNumber, start, i, letter, value);
                    } else {
                        line.words.push(Word {
                            letter,
                            value,
                            token: line.tokens.len(),
                            start,
                            end: i,
                        });
                        push(&mut line, TokenKind::Word, start, i, letter, value);
                        if takes_text(letter, value) && !names_a_spindle(b, i) {
                            let t0 = skip_inline_ws(b, i);
                            if t0 > i {
                                push(&mut line, TokenKind::Whitespace, i, t0, ' ', 0.0);
                            }
                            let mut end = b.len();
                            while end > t0 && matches!(b[end - 1], b' ' | b'\t' | b'\r') {
                                end -= 1;
                            }
                            if end > t0 {
                                push(&mut line, TokenKind::Text, t0, end, ' ', 0.0);
                            }
                            if end < b.len() {
                                push(&mut line, TokenKind::Whitespace, end, b.len(), ' ', 0.0);
                            }
                            i = b.len();
                        }
                    }
                } else {
                    i += 1;
                    line.flags.push((letter, start));
                    push(&mut line, TokenKind::Flag, start, i, letter, 0.0);
                }
            }
            _ => {
                // step over one full UTF-8 character
                i += 1;
                while i < b.len() && (b[i] & 0xC0) == 0x80 {
                    i += 1;
                }
                push(&mut line, TokenKind::Error, start, i, ' ', 0.0);
                line.errors.push(ParseError {
                    start,
                    end: i,
                    message: illegal_character(&src[start..i], false),
                });
            }
        }
        seen_content = true;
    }
    line
}

/// What to say of a character a control cannot read: its name where it has one, since the ones that do the
/// most harm (a non-breaking space, a curly quote pasted from a document) look like ordinary ones or like nothing.
pub fn illegal_character(text: &str, in_remark: bool) -> String {
    let c = text.chars().next().unwrap_or(' ');
    // (a character that is legal in itself, but stands where no word can use it)
    if !in_remark && (c.is_ascii_alphanumeric() || ".+-()[]#=*/%:;,".contains(c)) {
        return format!("Unexpected '{}': it does not belong to any word here", c);
    }
    let name = match c {
        '\u{00A0}' | '\u{202F}' | '\u{2007}' => Some("a non-breaking space, which looks like a space"),
        '\u{200B}' | '\u{200C}' | '\u{200D}' | '\u{2060}' => Some("a zero-width character, which cannot be seen"),
        '\u{FEFF}' => Some("a byte order mark, which cannot be seen"),
        '\u{2018}' | '\u{2019}' | '\u{201C}' | '\u{201D}' => Some("a curly quote"),
        '\u{2013}' | '\u{2014}' | '\u{2212}' => Some("a long dash or typeset minus, not the minus sign"),
        '\u{00B0}' => Some("a degree sign"),
        '\u{00D7}' => Some("a multiplication sign"),
        '\u{00D8}' | '\u{00F8}' | '\u{2300}' => Some("a diameter sign"),
        '\u{00B5}' | '\u{03BC}' => Some("a micro sign"),
        '\u{2026}' => Some("an ellipsis"),
        '\t' => Some("a tab"),
        c if c.is_control() => Some("a control character, which cannot be seen"),
        c if c.is_whitespace() => Some("an unusual space"),
        _ => None,
    };
    let shown = if c.is_control() || c.is_whitespace() || matches!(c, '\u{200B}'..='\u{200D}' | '\u{2060}' | '\u{FEFF}') { String::new() } else { format!("'{}' ", c) };
    let what = match name {
        Some(n) => format!("{}({}, U+{:04X})", shown, n, c as u32),
        None => format!("{}(U+{:04X})", shown, c as u32),
    };
    if in_remark {
        format!("Illegal character {} in a remark: controls read plain capitals, digits and a few signs, and many stop loading the program at anything else", what)
    } else {
        format!("Illegal character {}: it is not part of any word a control can read", what)
    }
}

pub fn parse_program(text: &str) -> Vec<Line> {
    text.split('\n').map(parse_line).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_spindle_named_with_its_speed_is_one_word() {
        // (a control with more than one spindle: S1=3000 is the first spindle at 3000, S2=1500 the second)
        let l = parse_line("M3 S1=3000");
        assert!(l.errors.is_empty(), "{:?}", l.errors);
        assert_eq!(l.words.iter().map(|w| (w.letter, w.value)).collect::<Vec<_>>(), [('M', 3.0), ('S', 3000.0)]);
        let l = parse_line("M23 S2=1500 ( BACK SPINDLE )");
        assert!(l.errors.is_empty() && l.get('S') == Some(1500.0), "{:?}", l.tokens);
        // (a 3D printer's M23 still takes the name of a file)
        assert!(parse_line("M23 part.gco").get('S').is_none() && parse_line("M23 part.gco").errors.is_empty());
        // (a plain speed is as it was, and so is a two-figure one followed by something else)
        assert_eq!(parse_line("G97 S1200 M3").get('S'), Some(1200.0));
        assert_eq!(parse_line("S5").get('S'), Some(5.0));
        assert!(!parse_line("S12=30").errors.is_empty());
        // (the remark that says whose words a program is in)
        assert!(parse_line("( POST: CITIZEN CINCOM M32 )").worded && !parse_line("( POSTED BY HAND )").worded && !parse_line("G0 X1. ( POST: X )").worded);
    }

    #[test]
    fn basic_words() {
        let l = parse_line("N10 G01 X-1.5 Y.25 F100 (cut) ; tail");
        assert_eq!(l.n, Some(10.0));
        assert_eq!(l.get('G'), Some(1.0));
        assert_eq!(l.get('X'), Some(-1.5));
        assert_eq!(l.get('Y'), Some(0.25));
        assert_eq!(l.get('F'), Some(100.0));
        assert!(l.errors.is_empty());
        assert_eq!(l.tokens.iter().filter(|t| t.kind == TokenKind::Comment).count(), 2);
    }

    #[test]
    fn packed_and_lowercase() {
        let l = parse_line("g1x10y20z-3f200");
        assert_eq!(l.words.len(), 5);
        assert_eq!(l.get('Z'), Some(-3.0));
    }

    #[test]
    fn tokens_cover_whole_line() {
        for src in ["N5 G2 X1 Y2 I0.5 J0 ; c", "/ G0 X1 (a) Y2*33", "%", "M117 Hello world  ", "#100=[#101+2]", "G1 X#100 Y[#1*2]", "G1 X ?"] {
            let l = parse_line(src);
            let mut pos = 0;
            for t in &l.tokens {
                assert_eq!(t.start, pos, "gap in {src:?}");
                pos = t.end;
            }
            assert_eq!(pos, src.len(), "tail in {src:?}");
        }
    }

    #[test]
    fn errors() {
        assert_eq!(parse_line("G28 XY").flags.len(), 2);
        assert!(parse_line("WHILE [#1 LT 5] DO1").has_macro);
        assert_eq!(parse_line("G1 (oops").errors.len(), 1);
        assert_eq!(parse_line("G1 X1 $").errors.len(), 1);
    }

    #[test]
    fn code_keys() {
        assert_eq!(code_key('G', 1.0), "G1");
        assert_eq!(code_key('G', 38.2), "G38.2");
        assert_eq!(code_key('M', 30.0), "M30");
    }

    #[test]
    fn message_text() {
        let l = parse_line("M117 Print X10 done");
        assert_eq!(l.words.len(), 1);
        assert!(l.tokens.iter().any(|t| t.kind == TokenKind::Text));
    }
}
