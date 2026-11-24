//! Lettering for engraving: a font of single strokes, the middle line of
//! each letter, which is what a pointed cutter follows. Capitals, figures
//! and the usual marks; small letters are drawn as capitals.

/// Each character on a grid 4 wide and 6 high, its foot on the line at 0:
/// strokes separated by `;`, the points of a stroke by spaces, each as `x,y`.
const GLYPHS: &[(char, &str)] = &[
    ('A', "0,0 0,4 2,6 4,4 4,0; 0,2 4,2"),
    ('B', "0,0 0,6 3,6 4,5 4,4 3,3 0,3; 3,3 4,2 4,1 3,0 0,0"),
    ('C', "4,5 3,6 1,6 0,5 0,1 1,0 3,0 4,1"),
    ('D', "0,0 0,6 2,6 4,4 4,2 2,0 0,0"),
    ('E', "4,0 0,0 0,6 4,6; 0,3 3,3"),
    ('F', "0,0 0,6 4,6; 0,3 3,3"),
    ('G', "4,5 3,6 1,6 0,5 0,1 1,0 3,0 4,1 4,3 2,3"),
    ('H', "0,0 0,6; 4,0 4,6; 0,3 4,3"),
    ('I', "1,0 3,0; 2,0 2,6; 1,6 3,6"),
    ('J', "0,1 1,0 2,0 3,1 3,6"),
    ('K', "0,0 0,6; 4,6 0,3 4,0"),
    ('L', "0,6 0,0 4,0"),
    ('M', "0,0 0,6 2,3 4,6 4,0"),
    ('N', "0,0 0,6 4,0 4,6"),
    ('O', "1,0 0,1 0,5 1,6 3,6 4,5 4,1 3,0 1,0"),
    ('P', "0,0 0,6 3,6 4,5 4,4 3,3 0,3"),
    ('Q', "1,0 0,1 0,5 1,6 3,6 4,5 4,1 3,0 1,0; 2,2 4,0"),
    ('R', "0,0 0,6 3,6 4,5 4,4 3,3 0,3; 2,3 4,0"),
    ('S', "4,5 3,6 1,6 0,5 0,4 1,3 3,3 4,2 4,1 3,0 1,0 0,1"),
    ('T', "0,6 4,6; 2,0 2,6"),
    ('U', "0,6 0,1 1,0 3,0 4,1 4,6"),
    ('V', "0,6 2,0 4,6"),
    ('W', "0,6 1,0 2,3 3,0 4,6"),
    ('X', "0,0 4,6; 0,6 4,0"),
    ('Y', "0,6 2,3 4,6; 2,3 2,0"),
    ('Z', "0,6 4,6 0,0 4,0"),
    ('0', "1,0 0,1 0,5 1,6 3,6 4,5 4,1 3,0 1,0; 1,2 3,4"),
    ('1', "1,5 2,6 2,0; 1,0 3,0"),
    ('2', "0,5 1,6 3,6 4,5 4,4 0,0 4,0"),
    ('3', "0,5 1,6 3,6 4,5 4,4 3,3 1,3; 3,3 4,2 4,1 3,0 1,0 0,1"),
    ('4', "3,0 3,6 0,2 4,2"),
    ('5', "4,6 0,6 0,3 3,3 4,2 4,1 3,0 1,0 0,1"),
    ('6', "4,5 3,6 1,6 0,5 0,1 1,0 3,0 4,1 4,2 3,3 0,3"),
    ('7', "0,6 4,6 1,0"),
    ('8', "1,3 0,4 0,5 1,6 3,6 4,5 4,4 3,3 1,3 0,2 0,1 1,0 3,0 4,1 4,2 3,3"),
    ('9', "0,1 1,0 3,0 4,1 4,5 3,6 1,6 0,5 0,4 1,3 4,3"),
    ('.', "2,0 2,0.4"),
    (',', "2,0.4 2,0 1.5,-0.8"),
    ('-', "1,3 3,3"),
    ('+', "1,3 3,3; 2,2 2,4"),
    ('/', "0,0 4,6"),
    ('\\', "0,6 4,0"),
    (':', "2,1 2,1.4; 2,3.6 2,4"),
    ('#', "1,0 1.5,6; 2.5,0 3,6; 0,2 4,2; 0,4 4,4"),
    ('(', "3,6 2,5 2,1 3,0"),
    (')', "1,6 2,5 2,1 1,0"),
    ('_', "0,0 4,0"),
    ('=', "1,2 3,2; 1,4 3,4"),
    ('!', "2,6 2,2; 2,0 2,0.4"),
    ('?', "0,5 1,6 3,6 4,5 4,4 2,3 2,2; 2,0 2,0.4"),
    ('*', "2,1.5 2,4.5; 0.7,2.2 3.3,3.8; 0.7,3.8 3.3,2.2"),
    ('%', "0,0 4,6; 0,5 1,6 2,5 1,4 0,5; 2,1 3,2 4,1 3,0 2,1"),
    ('\'', "2,6 2,4.5"),
    ('"', "1.3,6 1.3,4.5; 2.7,6 2.7,4.5"),
    ('<', "4,5 0,3 4,1"),
    ('>', "0,5 4,3 0,1"),
    ('°', "1,6 0.5,5.5 1,5 1.5,5.5 1,6"),
    ('&', "4,0 1,4 1,5 2,6 3,5 0,2 0,1 1,0 2,0 4,2"),
];

/// How far it is from the start of one character to the start of the next, in grid squares.
const ADVANCE: f64 = 6.0;

/// Whether there is a letter for this character (small letters count as their capitals; a space is always fine).
pub fn known(c: char) -> bool {
    c == ' ' || c == '\n' || GLYPHS.iter().any(|g| g.0 == c.to_ascii_uppercase())
}

/// The strokes of some lettering, `height` high, its first line's foot on
/// Y 0 and starting at X 0; further lines go below. Also how many characters
/// had no letter and were left as spaces.
pub fn strokes(text: &str, height: f64) -> (Vec<Vec<[f64; 2]>>, usize) {
    let k = height.max(0.01) / 6.0;
    let mut out = Vec::new();
    let (mut col, mut row, mut missing) = (0.0, 0.0, 0);
    for c in text.chars() {
        if c == '\n' {
            col = 0.0;
            row += 1.0;
            continue;
        }
        let up = c.to_ascii_uppercase();
        match GLYPHS.iter().find(|g| g.0 == up) {
            Some((_, glyph)) => {
                for stroke in glyph.split(';') {
                    let pts: Vec<[f64; 2]> = stroke
                        .split_whitespace()
                        .filter_map(|p| {
                            let (x, y) = p.split_once(',')?;
                            Some([(col * ADVANCE + x.parse::<f64>().ok()?) * k, (y.parse::<f64>().ok()? - row * 9.5) * k])
                        })
                        .collect();
                    if pts.len() > 1 {
                        out.push(pts);
                    }
                }
            }
            None if c != ' ' => missing += 1,
            None => {}
        }
        col += 1.0;
    }
    (out, missing)
}

/// How long a line of lettering is, for a height: from the left of its first character to the right of its last.
pub fn width(text: &str, height: f64) -> f64 {
    let longest = text.lines().map(|l| l.chars().count()).max().unwrap_or(0);
    if longest == 0 { 0.0 } else { (longest as f64 * ADVANCE - 2.0) * height.max(0.01) / 6.0 }
}
