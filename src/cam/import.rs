//! Drawing formats other than DXF: SVG, IGES wireframe, HPGL plots and plain
//! lists of points. Each reader takes the text of the file and gives back
//! geometry in millimetres, X right and Y up.

use super::dxf::{arc_points, join};
use super::{Chain, Geometry, Hole};

/// Extensions `load` understands.
pub const FORMATS: &[&str] = &["dxf", "svg", "igs", "iges", "plt", "hpgl", "hpg", "csv", "xy"];

/// Read a drawing by its file extension (lower case, no dot).
pub fn load(ext: &str, text: &str) -> Result<Geometry, String> {
    let g = match ext {
        "dxf" => super::dxf::parse(text)?,
        "svg" => svg(text)?,
        "igs" | "iges" => iges(text)?,
        "plt" | "hpgl" | "hpg" => hpgl(text)?,
        "csv" | "xy" => points(text)?,
        other => return Err(format!("Files ending in .{} are not a drawing format BiCAM reads", other)),
    };
    if g.chains.is_empty() && g.holes.is_empty() {
        return Err("Nothing that can be machined was found in the file".into());
    }
    // (a point a hundred metres out, or one that is not a number at all, is a damaged file or a wrong unit:
    // nothing made from it would be right, and working it out would take all the memory there is)
    let far = g.chains.iter().flat_map(|c| c.pts.iter()).chain(g.holes.iter().map(|h| &h.at)).flatten().chain(g.holes.iter().map(|h| &h.diameter)).copied().find(|v| !v.is_finite() || v.abs() > super::FURTHEST);
    if let Some(v) = far {
        return Err(if v.is_finite() { format!("The drawing has a point {:.0} m from its origin, which is out of all reason. Look for a stray point or a wrong unit in the file", v.abs() / 1000.0) } else { "The drawing has a number in it that is not a number: the file is damaged".into() });
    }
    Ok(g)
}

/// A chain that is a true circle becomes a hole as well as an outline.
fn add_circle(g: &mut Geometry, c: [f64; 2], r: f64) {
    let mut pts = Vec::new();
    arc_points(c, r, 0.0, std::f64::consts::TAU, &mut pts);
    pts.pop();
    g.holes.push(Hole { at: c, diameter: 2.0 * r, chain: Some(g.chains.len()) });
    g.chains.push(Chain { pts, closed: true });
}

// ---- lists of points ---------------------------------------------------------------

/// One hole per line: `x, y` and optionally a diameter. Commas, semicolons,
/// tabs or spaces between the numbers; lines that are not numbers are skipped.
pub fn points(text: &str) -> Result<Geometry, String> {
    let mut g = Geometry::default();
    for line in text.lines() {
        let nums: Vec<f64> = line.split(|c: char| c == ',' || c == ';' || c.is_whitespace()).filter(|t| !t.is_empty()).map_while(|t| t.parse().ok()).collect();
        if nums.len() >= 2 {
            g.holes.push(Hole { at: [nums[0], nums[1]], diameter: nums.get(2).copied().unwrap_or(0.0).max(0.0), chain: None });
        }
    }
    if g.holes.is_empty() {
        return Err("No lines of the form \"x, y\" were found".into());
    }
    Ok(g)
}

// ---- HPGL --------------------------------------------------------------------------

/// Pen plots: PU / PD / PA / PR moves, CI circles and AA arcs. Plotter units
/// are 1/40 mm.
pub fn hpgl(text: &str) -> Result<Geometry, String> {
    const UNIT: f64 = 0.025;
    let mut g = Geometry::default();
    let mut pieces: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut cur: Vec<[f64; 2]> = Vec::new();
    let (mut at, mut down, mut relative) = ([0.0f64; 2], false, false);
    let mut seen = false;
    for cmd in text.split(|c| c == ';' || c == '\n' || c == '\r') {
        let cmd = cmd.trim();
        if cmd.len() < 2 || !cmd.is_char_boundary(2) {
            continue;
        }
        let (name, rest) = cmd.split_at(2);
        let nums: Vec<f64> = rest.split(|c: char| c == ',' || c.is_whitespace()).filter(|t| !t.is_empty()).filter_map(|t| t.parse().ok()).collect();
        let name = name.to_ascii_uppercase();
        let mut end_piece = |cur: &mut Vec<[f64; 2]>| {
            if cur.len() > 1 {
                pieces.push(std::mem::take(cur));
            } else {
                cur.clear();
            }
        };
        match name.as_str() {
            "PU" | "PD" | "PA" | "PR" => {
                seen = true;
                match name.as_str() {
                    "PU" => {
                        end_piece(&mut cur);
                        down = false;
                    }
                    "PD" => down = true,
                    "PA" => relative = false,
                    _ => relative = true,
                }
                for xy in nums.chunks_exact(2) {
                    let to = if relative { [at[0] + xy[0] * UNIT, at[1] + xy[1] * UNIT] } else { [xy[0] * UNIT, xy[1] * UNIT] };
                    if down {
                        if cur.is_empty() {
                            cur.push(at);
                        }
                        cur.push(to);
                    }
                    at = to;
                }
            }
            "CI" => {
                if let Some(r) = nums.first() {
                    seen = true;
                    add_circle(&mut g, at, r.abs() * UNIT);
                }
            }
            "AA" => {
                if nums.len() >= 3 {
                    seen = true;
                    let c = [nums[0] * UNIT, nums[1] * UNIT];
                    let r = ((at[0] - c[0]).powi(2) + (at[1] - c[1]).powi(2)).sqrt();
                    let a0 = (at[1] - c[1]).atan2(at[0] - c[0]);
                    let mut pts = Vec::new();
                    arc_points(c, r, a0, nums[2].to_radians(), &mut pts);
                    at = *pts.last().unwrap();
                    if down {
                        if cur.is_empty() {
                            cur.push(pts[0]);
                        }
                        cur.extend(pts.into_iter().skip(1));
                    }
                }
            }
            _ => {}
        }
    }
    if cur.len() > 1 {
        pieces.push(cur);
    }
    if !seen {
        return Err("This does not look like an HPGL plot (no PU, PD or PA commands)".into());
    }
    join(pieces, &mut g);
    Ok(g)
}

// ---- IGES ----------------------------------------------------------------------------

/// Wireframe IGES: lines (110), arcs and circles (100), points (116) and
/// spline curves (126), taken as drawn in the XY plane.
pub fn iges(text: &str) -> Result<Geometry, String> {
    let (mut global, mut dir, mut par) = (String::new(), Vec::new(), Vec::new());
    for line in text.lines() {
        let b = line.as_bytes();
        if b.len() < 73 || !line.is_char_boundary(72) || !line.is_char_boundary(64) {
            continue;
        }
        match b[72] {
            b'G' => global.push_str(&line[..72]),
            b'D' => dir.push(line[..72].to_string()),
            b'P' => par.push(line[..64].to_string()),
            _ => {}
        }
    }
    if dir.is_empty() || par.is_empty() {
        return Err("This is not an IGES file (no directory or parameter section)".into());
    }
    // the global section: delimiters first, then fields, some of them counted strings
    let mut fields: Vec<String> = Vec::new();
    {
        let gb: Vec<char> = global.chars().collect();
        let (mut delim, mut term) = (',', ';');
        let mut i = 0;
        let mut n = 0;
        while i < gb.len() {
            // a counted string: digits, H, then that many characters
            let mut j = i;
            while j < gb.len() && gb[j] == ' ' {
                j += 1;
            }
            let mut k = j;
            while k < gb.len() && gb[k].is_ascii_digit() {
                k += 1;
            }
            let field: String;
            if k > j && k < gb.len() && gb[k] == 'H' {
                let len: usize = gb[j..k].iter().collect::<String>().parse().unwrap_or(0);
                let end = (k + 1 + len).min(gb.len());
                field = gb[k + 1..end].iter().collect();
                i = end;
            } else {
                let mut e = i;
                while e < gb.len() && gb[e] != delim && gb[e] != term {
                    e += 1;
                }
                field = gb[i..e].iter().collect::<String>().trim().to_string();
                i = e;
            }
            if n == 0 && field.chars().count() == 1 {
                delim = field.chars().next().unwrap();
            }
            if n == 1 && field.chars().count() == 1 {
                term = field.chars().next().unwrap();
            }
            fields.push(field);
            n += 1;
            if i < gb.len() && gb[i] == term {
                break;
            }
            i += 1; // the delimiter
        }
    }
    // field 14 is the units flag: 1 inch, 2 mm, 4 feet, 6 m, 10 cm
    let scale = match fields.get(13).and_then(|f| f.trim().parse::<i32>().ok()).unwrap_or(2) {
        1 => 25.4,
        4 => 304.8,
        6 => 1000.0,
        10 => 10.0,
        _ => 1.0,
    };
    let mut g = Geometry::default();
    let mut pieces: Vec<Vec<[f64; 2]>> = Vec::new();
    let (mut off_plane, mut skipped): (bool, Vec<i32>) = (false, Vec::new());
    for pair in dir.chunks_exact(2) {
        let field = |k: usize| pair[0].get(k * 8..k * 8 + 8).map(|s| s.trim()).unwrap_or("");
        let kind: i32 = field(0).parse().unwrap_or(0);
        let start: usize = field(1).parse().unwrap_or(0);
        let count: usize = pair[1].get(24..32).and_then(|s| s.trim().parse().ok()).unwrap_or(1);
        if start == 0 || start > par.len() {
            continue;
        }
        let record: String = par[start - 1..(start - 1 + count).min(par.len())].concat();
        let record = record.split(';').next().unwrap_or("");
        let v: Vec<f64> = record.split(',').skip(1).map(|t| t.trim().replace(['D', 'd'], "E").parse().unwrap_or(0.0)).collect();
        match kind {
            110 if v.len() >= 6 => {
                off_plane |= v[2].abs() > 1e-6 || v[5].abs() > 1e-6;
                pieces.push(vec![[v[0], v[1]], [v[3], v[4]]]);
            }
            100 if v.len() >= 7 => {
                let (c, s, e) = ([v[1], v[2]], [v[3], v[4]], [v[5], v[6]]);
                let r = ((s[0] - c[0]).powi(2) + (s[1] - c[1]).powi(2)).sqrt();
                if (s[0] - e[0]).abs() < 1e-7 && (s[1] - e[1]).abs() < 1e-7 {
                    add_circle(&mut g, c, r);
                } else {
                    let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
                    let mut a1 = (e[1] - c[1]).atan2(e[0] - c[0]);
                    while a1 <= a0 {
                        a1 += std::f64::consts::TAU;
                    }
                    let mut pts = Vec::new();
                    arc_points(c, r, a0, a1 - a0, &mut pts);
                    *pts.last_mut().unwrap() = e;
                    pts[0] = s;
                    pieces.push(pts);
                }
            }
            116 if v.len() >= 2 => g.holes.push(Hole { at: [v[0], v[1]], diameter: 0.0, chain: None }),
            126 if v.len() >= 6 => {
                // K (last control point), M (degree), four flags, knots, weights, control points
                let (k, m) = (v[0] as usize, v[1] as usize);
                let (n_ctrl, n_knots) = (k + 1, k + m + 2);
                if v.len() >= 6 + n_knots + n_ctrl + 3 * n_ctrl {
                    let knots = &v[6..6 + n_knots];
                    let w = &v[6 + n_knots..6 + n_knots + n_ctrl];
                    let cp = &v[6 + n_knots + n_ctrl..6 + n_knots + n_ctrl + 3 * n_ctrl];
                    let (t0, t1) = (knots[m], knots[n_knots - 1 - m]);
                    let steps = if m <= 1 { n_ctrl - 1 } else { (n_ctrl * 12).clamp(24, 600) };
                    let mut pts = Vec::new();
                    for s in 0..=steps {
                        let t = t0 + (t1 - t0) * s as f64 / steps.max(1) as f64;
                        // de Boor, in homogeneous coordinates
                        let mut span = m;
                        while span < n_ctrl - 1 && t >= knots[span + 1] {
                            span += 1;
                        }
                        let mut d: Vec<[f64; 3]> = (0..=m).map(|j| {
                            let i = span - m + j;
                            [cp[3 * i] * w[i], cp[3 * i + 1] * w[i], w[i]]
                        }).collect();
                        for r in 1..=m {
                            for j in (r..=m).rev() {
                                let i = span - m + j;
                                let den = knots[i + m + 1 - r] - knots[i];
                                let a = if den.abs() < 1e-12 { 0.0 } else { (t - knots[i]) / den };
                                for q in 0..3 {
                                    d[j][q] = (1.0 - a) * d[j - 1][q] + a * d[j][q];
                                }
                            }
                        }
                        let wt = if d[m][2].abs() < 1e-12 { 1.0 } else { d[m][2] };
                        pts.push([d[m][0] / wt, d[m][1] / wt]);
                    }
                    off_plane |= (0..n_ctrl).any(|i| cp[3 * i + 2].abs() > 1e-6);
                    if pts.len() > 1 {
                        pieces.push(pts);
                    }
                }
            }
            // groupings of the curves above, and things with nothing to draw
            102 | 124 | 314 | 402 | 404 | 406 | 410 | 0 => {}
            other => {
                if !skipped.contains(&other) {
                    skipped.push(other);
                }
            }
        }
    }
    join(pieces, &mut g);
    for c in &mut g.chains {
        for p in &mut c.pts {
            p[0] *= scale;
            p[1] *= scale;
        }
    }
    for h in &mut g.holes {
        h.at = [h.at[0] * scale, h.at[1] * scale];
        h.diameter *= scale;
    }
    if off_plane {
        g.notes.push("Some of the drawing is not at Z0: it was flattened onto the XY plane".into());
    }
    if !skipped.is_empty() {
        skipped.sort_unstable();
        g.notes.push(format!("Not read: IGES entity type{} {} (surfaces and solids cannot be machined from here)", if skipped.len() == 1 { "" } else { "s" }, skipped.iter().map(|k| k.to_string()).collect::<Vec<_>>().join(", ")));
    }
    Ok(g)
}

// ---- SVG -----------------------------------------------------------------------------

/// A 2D transform: x' = a x + c y + e, y' = b x + d y + f.
#[derive(Clone, Copy)]
struct Tf([f64; 6]);

impl Tf {
    const ID: Tf = Tf([1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);
    fn then(self, inner: Tf) -> Tf {
        let (m, n) = (self.0, inner.0);
        Tf([m[0] * n[0] + m[2] * n[1], m[1] * n[0] + m[3] * n[1], m[0] * n[2] + m[2] * n[3], m[1] * n[2] + m[3] * n[3], m[0] * n[4] + m[2] * n[5] + m[4], m[1] * n[4] + m[3] * n[5] + m[5]])
    }
    fn at(self, p: [f64; 2]) -> [f64; 2] {
        let m = self.0;
        [m[0] * p[0] + m[2] * p[1] + m[4], m[1] * p[0] + m[3] * p[1] + m[5]]
    }
    /// How much lengths grow, when it is the same in every direction.
    fn uniform(self) -> Option<f64> {
        let m = self.0;
        let (sx, sy) = ((m[0] * m[0] + m[1] * m[1]).sqrt(), (m[2] * m[2] + m[3] * m[3]).sqrt());
        ((sx - sy).abs() < 1e-6 * sx.max(1.0) && (m[0] * m[2] + m[1] * m[3]).abs() < 1e-6 * sx.max(1.0)).then_some(sx)
    }
}

fn numbers(s: &str) -> Vec<f64> {
    // SVG packs numbers tightly: "1-2", "1.5.5", "1e-3" are all legal
    let b = s.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i < b.len() {
        let start = i;
        if b[i] == b'-' || b[i] == b'+' {
            i += 1;
        }
        let mut dot = false;
        let digits = i;
        while i < b.len() && (b[i].is_ascii_digit() || (b[i] == b'.' && !dot)) {
            dot |= b[i] == b'.';
            i += 1;
        }
        if i == digits {
            i = start + 1;
            continue;
        }
        if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
            let mut j = i + 1;
            if j < b.len() && (b[j] == b'-' || b[j] == b'+') {
                j += 1;
            }
            if j < b.len() && b[j].is_ascii_digit() {
                while j < b.len() && b[j].is_ascii_digit() {
                    j += 1;
                }
                i = j;
            }
        }
        if let Ok(v) = s[start..i].parse() {
            out.push(v);
        }
    }
    out
}

fn transform(s: &str) -> Tf {
    let mut t = Tf::ID;
    let mut rest = s;
    while let Some(open) = rest.find('(') {
        let name = rest[..open].trim().trim_start_matches(',').trim();
        let close = rest[open..].find(')').map(|c| open + c).unwrap_or(rest.len());
        let v = numbers(&rest[open + 1..close]);
        let one = match (name, v.as_slice()) {
            ("matrix", [a, b, c, d, e, f]) => Tf([*a, *b, *c, *d, *e, *f]),
            ("translate", [x]) => Tf([1.0, 0.0, 0.0, 1.0, *x, 0.0]),
            ("translate", [x, y]) => Tf([1.0, 0.0, 0.0, 1.0, *x, *y]),
            ("scale", [k]) => Tf([*k, 0.0, 0.0, *k, 0.0, 0.0]),
            ("scale", [x, y]) => Tf([*x, 0.0, 0.0, *y, 0.0, 0.0]),
            ("rotate", [a]) => {
                let (s, c) = a.to_radians().sin_cos();
                Tf([c, s, -s, c, 0.0, 0.0])
            }
            ("rotate", [a, x, y]) => {
                let (s, c) = a.to_radians().sin_cos();
                Tf([1.0, 0.0, 0.0, 1.0, *x, *y]).then(Tf([c, s, -s, c, 0.0, 0.0])).then(Tf([1.0, 0.0, 0.0, 1.0, -*x, -*y]))
            }
            _ => Tf::ID,
        };
        t = t.then(one);
        rest = &rest[(close + 1).min(rest.len())..];
    }
    t
}

fn attr<'a>(tag: &'a str, name: &str) -> Option<&'a str> {
    let mut from = 0;
    while let Some(at) = tag[from..].find(name) {
        let at = from + at;
        let before_ok = at == 0 || tag.as_bytes()[at - 1].is_ascii_whitespace();
        let after = tag[at + name.len()..].trim_start();
        if before_ok && after.starts_with('=') {
            let v = after[1..].trim_start();
            let q = v.chars().next()?;
            if q == '"' || q == '\'' {
                let end = v[1..].find(q)?;
                return Some(&v[1..1 + end]);
            }
        }
        from = at + name.len();
    }
    None
}

/// A length with its unit, in millimetres; `None` for a bare number or a percentage.
fn length_mm(s: &str) -> Option<f64> {
    let s = s.trim();
    let split = s.find(|c: char| c.is_ascii_alphabetic() || c == '%').unwrap_or(s.len());
    let v: f64 = s[..split].trim().parse().ok()?;
    match &s[split..] {
        "mm" => Some(v),
        "cm" => Some(v * 10.0),
        "in" => Some(v * 25.4),
        "pt" => Some(v * 25.4 / 72.0),
        "pc" => Some(v * 25.4 / 6.0),
        "px" => Some(v * 25.4 / 96.0),
        _ => None,
    }
}

fn path_data(d: &str, out: &mut Vec<(Vec<[f64; 2]>, bool)>) {
    let b = d.as_bytes();
    let mut cmds: Vec<(u8, usize, usize)> = Vec::new();
    let mut start = None;
    for (i, c) in b.iter().enumerate() {
        if c.is_ascii_alphabetic() && *c != b'e' && *c != b'E' {
            if let Some((cmd, from)) = start {
                cmds.push((cmd, from, i));
            }
            start = Some((*c, i + 1));
        }
    }
    if let Some((cmd, from)) = start {
        cmds.push((cmd, from, b.len()));
    }
    let (mut at, mut first) = ([0.0f64; 2], [0.0f64; 2]);
    let mut cur: Vec<[f64; 2]> = Vec::new();
    // the control point a smooth curve reflects
    let mut ctrl: Option<[f64; 2]> = None;
    let bezier = |cur: &mut Vec<[f64; 2]>, p: [[f64; 2]; 4]| {
        for s in 1..=24 {
            let t = s as f64 / 24.0;
            let u = 1.0 - t;
            let k = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            cur.push([k[0] * p[0][0] + k[1] * p[1][0] + k[2] * p[2][0] + k[3] * p[3][0], k[0] * p[0][1] + k[1] * p[1][1] + k[2] * p[2][1] + k[3] * p[3][1]]);
        }
    };
    for (cmd, from, to) in cmds {
        let v = numbers(&d[from..to]);
        let rel = cmd.is_ascii_lowercase();
        let base = |at: [f64; 2], x: f64, y: f64| if rel { [at[0] + x, at[1] + y] } else { [x, y] };
        match cmd.to_ascii_uppercase() {
            b'M' => {
                for (k, xy) in v.chunks_exact(2).enumerate() {
                    let p = base(at, xy[0], xy[1]);
                    if k == 0 {
                        if cur.len() > 1 {
                            out.push((std::mem::take(&mut cur), false));
                        }
                        cur = vec![p];
                        first = p;
                    } else {
                        cur.push(p);
                    }
                    at = p;
                }
                ctrl = None;
            }
            b'L' => {
                for xy in v.chunks_exact(2) {
                    at = base(at, xy[0], xy[1]);
                    cur.push(at);
                }
                ctrl = None;
            }
            b'H' => {
                for x in &v {
                    at = [if rel { at[0] + x } else { *x }, at[1]];
                    cur.push(at);
                }
                ctrl = None;
            }
            b'V' => {
                for y in &v {
                    at = [at[0], if rel { at[1] + y } else { *y }];
                    cur.push(at);
                }
                ctrl = None;
            }
            b'C' => {
                for c in v.chunks_exact(6) {
                    let (p1, p2, p3) = (base(at, c[0], c[1]), base(at, c[2], c[3]), base(at, c[4], c[5]));
                    bezier(&mut cur, [at, p1, p2, p3]);
                    ctrl = Some(p2);
                    at = p3;
                }
            }
            b'S' => {
                for c in v.chunks_exact(4) {
                    let p1 = ctrl.map_or(at, |q| [2.0 * at[0] - q[0], 2.0 * at[1] - q[1]]);
                    let (p2, p3) = (base(at, c[0], c[1]), base(at, c[2], c[3]));
                    bezier(&mut cur, [at, p1, p2, p3]);
                    ctrl = Some(p2);
                    at = p3;
                }
            }
            b'Q' | b'T' => {
                let n = if cmd.to_ascii_uppercase() == b'Q' { 4 } else { 2 };
                for c in v.chunks_exact(n) {
                    let (q, p3) = if n == 4 { (base(at, c[0], c[1]), base(at, c[2], c[3])) } else { (ctrl.map_or(at, |q| [2.0 * at[0] - q[0], 2.0 * at[1] - q[1]]), base(at, c[0], c[1])) };
                    // the same curve as a cubic
                    let p1 = [at[0] + 2.0 / 3.0 * (q[0] - at[0]), at[1] + 2.0 / 3.0 * (q[1] - at[1])];
                    let p2 = [p3[0] + 2.0 / 3.0 * (q[0] - p3[0]), p3[1] + 2.0 / 3.0 * (q[1] - p3[1])];
                    bezier(&mut cur, [at, p1, p2, p3]);
                    ctrl = Some(q);
                    at = p3;
                }
            }
            b'A' => {
                for c in v.chunks_exact(7) {
                    let to = base(at, c[5], c[6]);
                    svg_arc(&mut cur, at, to, c[0].abs(), c[1].abs(), c[2].to_radians(), c[3] != 0.0, c[4] != 0.0);
                    at = to;
                }
                ctrl = None;
            }
            b'Z' => {
                if cur.len() > 2 {
                    let last = cur[cur.len() - 1];
                    if (last[0] - first[0]).abs() < 1e-9 && (last[1] - first[1]).abs() < 1e-9 {
                        cur.pop();
                    }
                    out.push((std::mem::take(&mut cur), true));
                } else {
                    cur.clear();
                }
                at = first;
                cur.push(first);
                ctrl = None;
            }
            _ => {}
        }
    }
    if cur.len() > 1 {
        out.push((cur, false));
    }
}

/// An elliptical arc given the SVG way: end points, radii, tilt and two flags.
#[allow(clippy::too_many_arguments)]
fn svg_arc(out: &mut Vec<[f64; 2]>, p0: [f64; 2], p1: [f64; 2], mut rx: f64, mut ry: f64, phi: f64, large: bool, sweep: bool) {
    if rx < 1e-12 || ry < 1e-12 {
        out.push(p1);
        return;
    }
    let (s, c) = phi.sin_cos();
    let (dx, dy) = ((p0[0] - p1[0]) / 2.0, (p0[1] - p1[1]) / 2.0);
    let (x1, y1) = (c * dx + s * dy, -s * dx + c * dy);
    let lam = x1 * x1 / (rx * rx) + y1 * y1 / (ry * ry);
    if lam > 1.0 {
        rx *= lam.sqrt();
        ry *= lam.sqrt();
    }
    let num = (rx * rx * ry * ry - rx * rx * y1 * y1 - ry * ry * x1 * x1).max(0.0);
    let den = rx * rx * y1 * y1 + ry * ry * x1 * x1;
    let k = if den < 1e-18 { 0.0 } else { (num / den).sqrt() * if large == sweep { -1.0 } else { 1.0 } };
    let (cx1, cy1) = (k * rx * y1 / ry, -k * ry * x1 / rx);
    let (cx, cy) = (c * cx1 - s * cy1 + (p0[0] + p1[0]) / 2.0, s * cx1 + c * cy1 + (p0[1] + p1[1]) / 2.0);
    let a0 = ((y1 - cy1) / ry).atan2((x1 - cx1) / rx);
    let mut da = ((-y1 - cy1) / ry).atan2((-x1 - cx1) / rx) - a0;
    if sweep && da < 0.0 {
        da += std::f64::consts::TAU;
    } else if !sweep && da > 0.0 {
        da -= std::f64::consts::TAU;
    }
    let n = ((da.abs() / 0.05).ceil() as usize).clamp(4, 400);
    for i in 1..=n {
        let a = a0 + da * i as f64 / n as f64;
        let (ex, ey) = (rx * a.cos(), ry * a.sin());
        out.push([c * ex - s * ey + cx, s * ex + c * ey + cy]);
    }
    if let Some(last) = out.last_mut() {
        *last = p1;
    }
}

/// Vector drawings: paths, rectangles, circles, ellipses, lines, polylines
/// and polygons, with group and element transforms. Text and images are not
/// geometry and are passed over.
pub fn svg(text: &str) -> Result<Geometry, String> {
    if !text.contains("<svg") {
        return Err("This is not an SVG file".into());
    }
    let mut g = Geometry::default();
    let mut stack: Vec<Tf> = vec![Tf::ID];
    // page: user units to millimetres, and the height to turn Y the right way up
    let (mut unit, mut height) = (25.4 / 96.0, None::<f64>);
    let mut skipped_text = false;
    let mut rest = text;
    while let Some(open) = rest.find('<') {
        rest = &rest[open + 1..];
        if rest.starts_with("!--") {
            rest = rest.find("-->").map_or("", |e| &rest[e + 3..]);
            continue;
        }
        let Some(close) = rest.find('>') else { break };
        let tag = &rest[..close];
        rest = &rest[close + 1..];
        if tag.starts_with('?') || tag.starts_with('!') {
            continue;
        }
        if let Some(name) = tag.strip_prefix('/') {
            if matches!(name.trim(), "g" | "svg" | "a") && stack.len() > 1 {
                stack.pop();
            }
            continue;
        }
        let self_closing = tag.ends_with('/');
        let tag = tag.trim_end_matches('/');
        let name = tag.split(|c: char| c.is_whitespace()).next().unwrap_or("");
        let name = name.rsplit(':').next().unwrap_or(name);
        let here = stack.last().copied().unwrap_or(Tf::ID).then(attr(tag, "transform").map_or(Tf::ID, transform));
        let num = |a: &str| attr(tag, a).and_then(|v| numbers(v).first().copied()).unwrap_or(0.0);
        let mut shapes: Vec<(Vec<[f64; 2]>, bool)> = Vec::new();
        match name {
            "svg" => {
                let vb = attr(tag, "viewBox").map(numbers).filter(|v| v.len() == 4);
                if stack.len() == 1 {
                    if let (Some(vb), Some(w)) = (&vb, attr(tag, "width").and_then(length_mm)) {
                        if vb[2] > 0.0 {
                            unit = w / vb[2];
                        }
                    }
                    height = vb.as_ref().map(|v| v[1] + v[3]).or_else(|| attr(tag, "height").and_then(|h| numbers(h).first().copied()));
                }
                if !self_closing {
                    stack.push(here);
                }
            }
            "g" | "a" => {
                if !self_closing {
                    stack.push(here);
                }
            }
            "path" => {
                if let Some(d) = attr(tag, "d") {
                    path_data(d, &mut shapes);
                }
            }
            "line" => shapes.push((vec![[num("x1"), num("y1")], [num("x2"), num("y2")]], false)),
            "polyline" | "polygon" => {
                let v = attr(tag, "points").map(numbers).unwrap_or_default();
                let pts: Vec<[f64; 2]> = v.chunks_exact(2).map(|p| [p[0], p[1]]).collect();
                if pts.len() > 1 {
                    shapes.push((pts, name == "polygon"));
                }
            }
            "rect" => {
                let (x, y, w, h) = (num("x"), num("y"), num("width"), num("height"));
                let r = if attr(tag, "rx").is_some() { num("rx") } else { num("ry") }.min(w / 2.0).min(h / 2.0).max(0.0);
                if w > 0.0 && h > 0.0 {
                    let mut pts = Vec::new();
                    if r > 1e-9 {
                        use std::f64::consts::FRAC_PI_2;
                        for (cx, cy, a0) in [(x + w - r, y + r, -FRAC_PI_2), (x + w - r, y + h - r, 0.0), (x + r, y + h - r, FRAC_PI_2), (x + r, y + r, 2.0 * FRAC_PI_2)] {
                            arc_points([cx, cy], r, a0, FRAC_PI_2, &mut pts);
                        }
                    } else {
                        pts = vec![[x, y], [x + w, y], [x + w, y + h], [x, y + h]];
                    }
                    shapes.push((pts, true));
                }
            }
            "circle" | "ellipse" => {
                let c = [num("cx"), num("cy")];
                let (rx, ry) = if name == "circle" { (num("r"), num("r")) } else { (num("rx"), num("ry")) };
                if rx > 0.0 && ry > 0.0 {
                    match here.uniform().filter(|_| (rx - ry).abs() < 1e-9) {
                        // still a circle once placed: a hole to drill as well as an outline
                        Some(k) => shapes.push((vec![c, [rx * k, f64::NAN]], true)),
                        None => {
                            let mut pts = Vec::new();
                            for i in 0..96 {
                                let a = i as f64 / 96.0 * std::f64::consts::TAU;
                                pts.push([c[0] + rx * a.cos(), c[1] + ry * a.sin()]);
                            }
                            shapes.push((pts, true));
                        }
                    }
                }
            }
            "text" | "image" | "tspan" => skipped_text = true,
            _ => {}
        }
        for (pts, closed) in shapes {
            if pts.len() == 2 && pts[1][1].is_nan() {
                // a true circle: centre and placed radius
                let (c, r) = (here.at(pts[0]), pts[1][0]);
                add_circle(&mut g, c, r);
            } else {
                g.chains.push(Chain { pts: pts.into_iter().map(|p| here.at(p)).collect(), closed });
            }
        }
    }
    // SVG measures Y downwards from the top of the page
    let top = height.or_else(|| g.bounds().map(|(_, hi)| hi[1])).unwrap_or(0.0);
    for c in &mut g.chains {
        for p in &mut c.pts {
            *p = [p[0] * unit, (top - p[1]) * unit];
        }
    }
    for h in &mut g.holes {
        h.at = [h.at[0] * unit, (top - h.at[1]) * unit];
        h.diameter *= unit;
    }
    if skipped_text {
        g.notes.push("Text and images in the drawing were passed over: convert text to paths to machine it".into());
    }
    if g.chains.is_empty() {
        return Err("No shapes were found in the SVG".into());
    }
    Ok(g)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn area(c: &Chain) -> f64 {
        c.area().abs()
    }

    #[test]
    fn point_lists() {
        let g = points("x,y,dia\n10, 20, 6\n30;40\n  5.5\t6.5  \nrubbish\n").unwrap();
        assert_eq!(g.holes.len(), 3);
        assert_eq!((g.holes[0].at, g.holes[0].diameter), ([10.0, 20.0], 6.0));
        assert_eq!(g.holes[2].at, [5.5, 6.5]);
        assert!(points("nothing here").is_err());
    }

    #[test]
    fn hpgl_plots() {
        // a 10 mm square, a 3 mm radius circle at its centre
        let g = hpgl("IN;SP1;PU0,0;PD400,0,400,400,0,400,0,0;PU200,200;CI120;").unwrap();
        assert_eq!(g.holes.len(), 1);
        assert!((g.holes[0].diameter - 6.0).abs() < 1e-9);
        let sq = g.chains.iter().find(|c| c.pts.len() == 4).unwrap();
        assert!(sq.closed && (area(sq) - 100.0).abs() < 1e-9);
        assert!(hpgl("hello world").is_err());
    }

    #[test]
    fn svg_shapes_in_millimetres_the_right_way_up() {
        let text = r#"<?xml version="1.0"?>
<svg xmlns="http://www.w3.org/2000/svg" width="100mm" height="60mm" viewBox="0 0 200 120">
  <!-- 1 user unit is half a millimetre -->
  <g transform="translate(20,20)">
    <rect x="0" y="0" width="40" height="20"/>
    <circle cx="10" cy="10" r="4"/>
  </g>
  <path d="M100 20 h40 v40 h-40 z"/>
  <path d="M 150,100 a 10,10 0 1 0 20,0 a 10,10 0 1 0 -20,0 z"/>
  <text x="0" y="0">hello</text>
</svg>"#;
        let g = svg(text).unwrap();
        // the rectangle: 20 x 10 mm, its top edge 10 mm down from the top of a 60 mm page
        let r = g.chains.iter().find(|c| c.pts.len() == 4 && (area(c) - 200.0).abs() < 1e-6).unwrap();
        let (lo, hi) = r.bounds().unwrap();
        assert!((lo[0] - 10.0).abs() < 1e-9 && (hi[1] - 50.0).abs() < 1e-9 && (lo[1] - 40.0).abs() < 1e-9, "{lo:?} {hi:?}");
        // the circle is a hole 4 mm across at (15, 45)
        assert_eq!(g.holes.len(), 1);
        assert!((g.holes[0].diameter - 4.0).abs() < 1e-9);
        assert!((g.holes[0].at[0] - 15.0).abs() < 1e-9 && (g.holes[0].at[1] - 45.0).abs() < 1e-9);
        // the square path: 20 mm a side
        assert!(g.chains.iter().any(|c| c.closed && (area(c) - 400.0).abs() < 1e-6));
        // two half-circle arcs: radius 5 mm
        assert!(g.chains.iter().any(|c| c.closed && (area(c) - 78.54).abs() < 0.3), "{:?}", g.chains.iter().map(area).collect::<Vec<_>>());
        assert!(g.notes.iter().any(|n| n.contains("Text")));
    }

    #[test]
    fn svg_number_packing_and_curves() {
        assert_eq!(numbers("1-2.5.5e1,3"), vec![1.0, -2.5, 5.0, 3.0]);
        let mut out = Vec::new();
        path_data("M0,0C0,10 10,10 10,0S20-10 20,0", &mut out);
        assert_eq!(out.len(), 1);
        let end = out[0].0.last().unwrap();
        assert!((end[0] - 20.0).abs() < 1e-9 && end[1].abs() < 1e-9);
    }

    fn iges_file(units: i32, entities: &[(i32, &str)]) -> String {
        let mut s = String::new();
        s.push_str(&format!("{:<72}S{:>7}\n", "test", 1));
        let global = format!("1H,,1H;,4Htest,8Htest.igs,2HGM,2HGM,32,38,6,308,15,4Htest,1.0,{},2HMM,1,0.1,13H000000.000000,0.001,100.0,,,11,0,;", units);
        let chars: Vec<char> = global.chars().collect();
        for (n, part) in chars.chunks(72).enumerate() {
            s.push_str(&format!("{:<72}G{:>7}\n", part.iter().collect::<String>(), n + 1));
        }
        let mut params = String::new();
        for (k, (kind, data)) in entities.iter().enumerate() {
            let line = |a: i32, b: i32| format!("{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}", a, b, 0, 0, 0, 0, 0, 0, 0);
            s.push_str(&format!("{}D{:>7}\n", line(*kind, k as i32 + 1), 2 * k + 1));
            s.push_str(&format!("{}D{:>7}\n", line(*kind, 0).replacen(&format!("{:>8}{:>8}", kind, 0), &format!("{:>8}{:>8}", kind, 0), 1).chars().take(24).collect::<String>() + &format!("{:>8}{:>8}{:>8}{:>8}{:>8}{:>8}", 1, 0, "", "", "", 0), 2 * k + 2));
            params.push_str(&format!("{:<64} {:>7}P{:>7}\n", format!("{},{};", kind, data), 2 * k + 1, k + 1));
        }
        s.push_str(&params);
        s.push_str(&format!("{:<72}T{:>7}\n", "S      1G      1D      2P      1", 1));
        s
    }

    #[test]
    fn iges_wireframe() {
        // an inch drawing: a 1 x 1 square of lines, a full circle, and a straight spline
        let text = iges_file(
            1,
            &[
                (110, "0.,0.,0.,1.,0.,0."),
                (110, "1.,0.,0.,1.,1.,0."),
                (110, "1.,1.,0.,0.,1.,0."),
                (110, "0.,1.,0.,0.,0.,0."),
                (100, "0.,0.5,0.5,0.75,0.5,0.75,0.5"),
                (126, "1,1,1,0,1,0,0.,0.,1.,1.,1.,1.,2.,0.,0.,3.,0.,0."),
                (144, "1,0,0"),
            ],
        );
        let g = iges(&text).unwrap();
        assert_eq!(g.holes.len(), 1, "{:?}", g.notes);
        assert!((g.holes[0].diameter - 12.7).abs() < 1e-9);
        let sq = g.chains.iter().find(|c| c.closed && c.pts.len() == 4).unwrap();
        assert!((area(sq) - 25.4 * 25.4).abs() < 1e-6);
        // the degree-1 spline is the line from (2, 0) to (3, 0) inches
        assert!(g.chains.iter().any(|c| !c.closed && (c.pts[0][0] - 50.8).abs() < 1e-6 && (c.pts[c.pts.len() - 1][0] - 76.2).abs() < 1e-6));
        assert!(g.notes.iter().any(|n| n.contains("144")));
        assert!(iges("not iges").is_err());
    }

    #[test]
    fn load_goes_by_extension() {
        assert!(load("csv", "1,2\n3,4\n").is_ok());
        assert!(load("step", "anything").is_err());
        for e in FORMATS {
            // every listed format has a reader, even if this text is not one of them
            let r = load(e, "x");
            assert!(r.is_err());
            assert!(!r.unwrap_err().contains("not a drawing format"));
        }
    }
}

#[cfg(test)]
mod sample_tests {
    use super::*;
    use crate::cam::{post, Job, Op, OpKind};

    /// The sample SVG bracket is programmed and its program checks clean.
    #[test]
    fn the_sample_bracket_is_programmed_from_its_svg() {
        let g = load("svg", include_str!("../../samples/bracket.svg")).unwrap();
        assert_eq!(g.holes.len(), 3);
        let (lo, hi) = g.bounds().unwrap();
        assert!((hi[0] - lo[0] - 80.0).abs() < 1e-6 && (hi[1] - lo[1] - 50.0).abs() < 1e-6, "{lo:?} {hi:?}");
        // the hole drawn 10 mm from the top of the page is 40 mm up
        assert!(g.holes.iter().any(|h| (h.at[0] - 10.0).abs() < 1e-9 && (h.at[1] - 40.0).abs() < 1e-9));
        let job = Job { geometry: g, ops: vec![Op::new(OpKind::Pocket), Op::new(OpKind::Contour), Op { tool: 2, ..Op::new(OpKind::Drill) }], ..Default::default() };
        let posted = post(&job);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
    }
}
