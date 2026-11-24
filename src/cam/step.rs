//! Reading solid models from STEP (ISO 10303-21) files.
//!
//! A STEP solid is a set of faces, each a piece of an exact surface cut out
//! by loops of edges. This reader does not keep the exact surfaces: it turns
//! every face it understands into triangles, which is what the viewer, the
//! outline tracer and the 3D toolpath work from. Planes, cylinders, cones,
//! spheres and tori are understood; free-form (spline) surfaces are not, and
//! are reported.

use super::mesh::Mesh;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

type V3 = [f64; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn mul(a: V3, k: f64) -> V3 {
    [a[0] * k, a[1] * k, a[2] * k]
}
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn norm(a: V3) -> V3 {
    let l = dot(a, a).sqrt();
    if l < 1e-15 { [0.0, 0.0, 1.0] } else { mul(a, 1.0 / l) }
}
fn dist(a: V3, b: V3) -> f64 {
    dot(sub(a, b), sub(a, b)).sqrt()
}

// ---- the file's syntax --------------------------------------------------------------

#[derive(Debug, Clone, PartialEq)]
enum Val {
    Ref(u32),
    Num(f64),
    Str(String),
    Enum(String),
    Unset,
    List(Vec<Val>),
    Typed(String, Vec<Val>),
}

impl Val {
    fn id(&self) -> Option<u32> {
        if let Val::Ref(i) = self { Some(*i) } else { None }
    }
    fn num(&self) -> Option<f64> {
        match self {
            Val::Num(v) => Some(*v),
            // a measure with its type spelled out: LENGTH_MEASURE(2.5)
            Val::Typed(_, a) => a.first().and_then(|v| v.num()),
            _ => None,
        }
    }
    fn list(&self) -> &[Val] {
        if let Val::List(l) = self { l } else { &[] }
    }
    fn is_true(&self) -> bool {
        matches!(self, Val::Enum(e) if e == "T")
    }
}

struct Parser<'a> {
    b: &'a [u8],
    at: usize,
}

impl Parser<'_> {
    /// Past spaces, line ends and comments.
    fn ws(&mut self) {
        loop {
            while self.at < self.b.len() && self.b[self.at].is_ascii_whitespace() {
                self.at += 1;
            }
            if self.b.get(self.at) == Some(&b'/') && self.b.get(self.at + 1) == Some(&b'*') {
                self.at += 2;
                while self.at < self.b.len() && !(self.b[self.at - 1] == b'*' && self.b[self.at] == b'/') {
                    self.at += 1;
                }
                self.at += 1;
            } else {
                break;
            }
        }
    }
    fn name(&mut self) -> String {
        let start = self.at;
        while self.at < self.b.len() && (self.b[self.at].is_ascii_alphanumeric() || self.b[self.at] == b'_') {
            self.at += 1;
        }
        String::from_utf8_lossy(&self.b[start..self.at]).to_string()
    }
    /// The values between an opening bracket (already passed) and its close.
    fn args(&mut self) -> Vec<Val> {
        let mut out = Vec::new();
        loop {
            self.ws();
            match self.b.get(self.at) {
                None => break,
                Some(b')') => {
                    self.at += 1;
                    break;
                }
                Some(b',') => self.at += 1,
                _ => out.push(self.value()),
            }
        }
        out
    }
    fn value(&mut self) -> Val {
        self.ws();
        match self.b.get(self.at).copied() {
            Some(b'#') => {
                self.at += 1;
                let start = self.at;
                while self.at < self.b.len() && self.b[self.at].is_ascii_digit() {
                    self.at += 1;
                }
                Val::Ref(String::from_utf8_lossy(&self.b[start..self.at]).parse().unwrap_or(0))
            }
            Some(b'\'') => {
                self.at += 1;
                let start = self.at;
                loop {
                    match self.b.get(self.at) {
                        None => break,
                        // a doubled quote is a quote inside the text
                        Some(b'\'') if self.b.get(self.at + 1) == Some(&b'\'') => self.at += 2,
                        Some(b'\'') => break,
                        _ => self.at += 1,
                    }
                }
                let s = String::from_utf8_lossy(&self.b[start..self.at.min(self.b.len())]).to_string();
                self.at += 1;
                Val::Str(s)
            }
            Some(b'.') if self.b.get(self.at + 1).is_some_and(|c| c.is_ascii_alphabetic()) => {
                self.at += 1;
                let n = self.name();
                self.at += 1; // the closing dot
                Val::Enum(n)
            }
            Some(b'$') | Some(b'*') => {
                self.at += 1;
                Val::Unset
            }
            Some(b'(') => {
                self.at += 1;
                Val::List(self.args())
            }
            Some(c) if c.is_ascii_alphabetic() => {
                let n = self.name();
                self.ws();
                if self.b.get(self.at) == Some(&b'(') {
                    self.at += 1;
                    Val::Typed(n, self.args())
                } else {
                    Val::Enum(n)
                }
            }
            Some(_) => {
                let start = self.at;
                while self.at < self.b.len() && matches!(self.b[self.at], b'0'..=b'9' | b'+' | b'-' | b'.' | b'E' | b'e') {
                    self.at += 1;
                }
                if self.at == start {
                    self.at += 1; // something unexpected: step over it
                    return Val::Unset;
                }
                // "8.E-5" is a number here, though not to Rust
                let t = String::from_utf8_lossy(&self.b[start..self.at]).replace(".E", ".0E").replace(".e", ".0e");
                Val::Num(t.parse().unwrap_or(0.0))
            }
            None => Val::Unset,
        }
    }
}

/// One numbered entity: usually one name with its values, sometimes several
/// names bundled together.
struct Entity {
    parts: Vec<(String, Vec<Val>)>,
}

impl Entity {
    fn part(&self, name: &str) -> Option<&Vec<Val>> {
        self.parts.iter().find(|(n, _)| n == name).map(|(_, a)| a)
    }
    fn name(&self) -> &str {
        self.parts.first().map_or("", |(n, _)| n.as_str())
    }
}

fn parse(text: &str) -> Result<HashMap<u32, Entity>, String> {
    let start = text.find("DATA;").ok_or("This is not a STEP file (no DATA section)")? + 5;
    let end = text[start..].find("ENDSEC;").map_or(text.len(), |e| start + e);
    let body = text[start..end].as_bytes();
    let mut ents = HashMap::new();
    let mut at = 0;
    while at < body.len() {
        // to the end of this statement, minding text in quotes and comments
        let begin = at;
        let mut quoted = false;
        while at < body.len() {
            match body[at] {
                b'\'' => quoted = !quoted,
                b'/' if !quoted && body.get(at + 1) == Some(&b'*') => {
                    while at + 1 < body.len() && !(body[at] == b'*' && body[at + 1] == b'/') {
                        at += 1;
                    }
                }
                b';' if !quoted => break,
                _ => {}
            }
            at += 1;
        }
        let stmt = &body[begin..at.min(body.len())];
        at += 1;
        let mut p = Parser { b: stmt, at: 0 };
        p.ws();
        if p.b.get(p.at) != Some(&b'#') {
            continue;
        }
        let Some(id) = p.value().id() else { continue };
        p.ws();
        if p.b.get(p.at) != Some(&b'=') {
            continue;
        }
        p.at += 1;
        p.ws();
        let mut parts = Vec::new();
        if p.b.get(p.at) == Some(&b'(') {
            // several entities in one
            p.at += 1;
            loop {
                p.ws();
                if !p.b.get(p.at).is_some_and(|c| c.is_ascii_alphabetic()) {
                    break;
                }
                let n = p.name();
                p.ws();
                if p.b.get(p.at) == Some(&b'(') {
                    p.at += 1;
                    parts.push((n, p.args()));
                } else {
                    parts.push((n, Vec::new()));
                }
            }
        } else {
            let n = p.name();
            p.ws();
            if p.b.get(p.at) == Some(&b'(') {
                p.at += 1;
                parts.push((n, p.args()));
            }
        }
        if !parts.is_empty() {
            ents.insert(id, Entity { parts });
        }
    }
    if ents.is_empty() {
        return Err("The STEP file has no entities".into());
    }
    Ok(ents)
}

// ---- geometry -------------------------------------------------------------------------

/// A place and a way round: origin, and three unit axes at right angles.
#[derive(Clone, Copy)]
struct Frame {
    o: V3,
    x: V3,
    y: V3,
    z: V3,
}

enum Curve {
    Line,
    Circle(Frame, f64),
    Ellipse(Frame, f64, f64),
    Spline { degree: usize, ctrl: Vec<V3>, knots: Vec<f64>, weights: Vec<f64> },
    Other,
}

#[derive(Clone, Copy)]
enum Surface {
    Plane(Frame),
    Cylinder(Frame, f64),
    /// Radius at the frame's origin, and the half angle of the cone.
    Cone(Frame, f64, f64),
    Sphere(Frame, f64),
    /// Radius of the ring, radius of the tube.
    Torus(Frame, f64, f64),
}

impl Surface {
    fn frame(&self) -> Frame {
        match self {
            Surface::Plane(f) | Surface::Cylinder(f, _) | Surface::Cone(f, _, _) | Surface::Sphere(f, _) | Surface::Torus(f, _, _) => *f,
        }
    }
    /// Where a point of the surface is, in the surface's own two coordinates.
    /// `None` for the first when the point is on the axis and has no angle.
    fn param(&self, p: V3) -> (Option<f64>, f64) {
        let f = self.frame();
        let d = sub(p, f.o);
        let (dx, dy, dz) = (dot(d, f.x), dot(d, f.y), dot(d, f.z));
        let around = (dx.hypot(dy) > 1e-9).then(|| dy.atan2(dx));
        match self {
            Surface::Plane(_) => (Some(dx), dy),
            Surface::Cylinder(..) | Surface::Cone(..) => (around, dz),
            Surface::Sphere(..) => (around, dz.atan2(dx.hypot(dy))),
            Surface::Torus(_, ring, _) => (around, dz.atan2(dx.hypot(dy) - ring)),
        }
    }
    fn point(&self, u: f64, v: f64) -> V3 {
        let f = self.frame();
        let radial = |r: f64| add(mul(f.x, r * u.cos()), mul(f.y, r * u.sin()));
        match self {
            Surface::Plane(_) => add(f.o, add(mul(f.x, u), mul(f.y, v))),
            Surface::Cylinder(_, r) => add(f.o, add(radial(*r), mul(f.z, v))),
            Surface::Cone(_, r, half) => add(f.o, add(radial(r + v * half.tan()), mul(f.z, v))),
            Surface::Sphere(_, r) => add(f.o, add(radial(r * v.cos()), mul(f.z, r * v.sin()))),
            Surface::Torus(_, ring, tube) => add(f.o, add(radial(ring + tube * v.cos()), mul(f.z, tube * v.sin()))),
        }
    }
    /// Which of the two coordinates are angles that come round again.
    fn periodic(&self) -> (bool, bool) {
        match self {
            Surface::Plane(_) => (false, false),
            Surface::Torus(..) => (true, true),
            _ => (true, false),
        }
    }
    /// The largest steps to take across the face so flat triangles stay close to it.
    fn steps(&self) -> (f64, f64) {
        const TURN: f64 = 0.105; // 6 degrees
        match self {
            Surface::Plane(_) => (f64::MAX, f64::MAX),
            Surface::Cylinder(..) | Surface::Cone(..) => (TURN, f64::MAX),
            Surface::Sphere(..) | Surface::Torus(..) => (TURN, TURN),
        }
    }
}

struct Model {
    ents: HashMap<u32, Entity>,
    /// Sampled edges, from first vertex to second.
    edges: HashMap<u32, Vec<V3>>,
    /// Full circles found on the way: centre, axis, radius.
    circles: Vec<(V3, V3, f64)>,
}

impl Model {
    fn args(&self, id: u32, name: &str) -> Option<&Vec<Val>> {
        self.ents.get(&id)?.part(name)
    }
    fn point(&self, id: u32) -> Option<V3> {
        let l = self.args(id, "CARTESIAN_POINT")?.get(1)?.list();
        Some([l.first()?.num()?, l.get(1).and_then(|v| v.num()).unwrap_or(0.0), l.get(2).and_then(|v| v.num()).unwrap_or(0.0)])
    }
    fn direction(&self, id: u32) -> Option<V3> {
        let l = self.args(id, "DIRECTION")?.get(1)?.list();
        Some(norm([l.first()?.num()?, l.get(1).and_then(|v| v.num()).unwrap_or(0.0), l.get(2).and_then(|v| v.num()).unwrap_or(0.0)]))
    }
    fn frame(&self, id: u32) -> Option<Frame> {
        let a = self.args(id, "AXIS2_PLACEMENT_3D")?;
        let o = self.point(a.get(1)?.id()?)?;
        let z = a.get(2).and_then(|v| v.id()).and_then(|i| self.direction(i)).unwrap_or([0.0, 0.0, 1.0]);
        let hint = a.get(3).and_then(|v| v.id()).and_then(|i| self.direction(i)).unwrap_or(if z[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] });
        // the reference direction need not be square to the axis: make it so
        let x = norm(sub(hint, mul(z, dot(hint, z))));
        Some(Frame { o, x, y: cross(z, x), z })
    }
    fn vertex(&self, id: u32) -> Option<V3> {
        self.point(self.args(id, "VERTEX_POINT")?.get(1)?.id()?)
    }
    fn curve(&self, id: u32) -> Curve {
        let Some(e) = self.ents.get(&id) else { return Curve::Other };
        // a curve given as lying on a surface, or cut from a longer one: the curve itself is inside
        for wrap in ["SURFACE_CURVE", "SEAM_CURVE", "TRIMMED_CURVE"] {
            if let Some(inner) = e.part(wrap).and_then(|a| a.get(1)).and_then(|v| v.id()) {
                return self.curve(inner);
            }
        }
        if e.part("LINE").is_some() {
            return Curve::Line;
        }
        if let Some(a) = e.part("CIRCLE") {
            if let (Some(f), Some(r)) = (a.get(1).and_then(|v| v.id()).and_then(|i| self.frame(i)), a.get(2).and_then(|v| v.num())) {
                return Curve::Circle(f, r);
            }
        }
        if let Some(a) = e.part("ELLIPSE") {
            if let (Some(f), Some(p), Some(q)) = (a.get(1).and_then(|v| v.id()).and_then(|i| self.frame(i)), a.get(2).and_then(|v| v.num()), a.get(3).and_then(|v| v.num())) {
                return Curve::Ellipse(f, p, q);
            }
        }
        // a spline, written whole or in pieces
        let whole = e.part("B_SPLINE_CURVE_WITH_KNOTS").filter(|a| a.len() >= 8);
        let (head, tail) = match (whole, e.part("B_SPLINE_CURVE"), e.part("B_SPLINE_CURVE_WITH_KNOTS")) {
            (Some(a), _, _) => (Some((&a[1], &a[2])), Some((&a[6], &a[7]))),
            (None, Some(h), Some(k)) if h.len() >= 2 && k.len() >= 2 => (Some((&h[0], &h[1])), Some((&k[0], &k[1]))),
            _ => (None, None),
        };
        if let (Some((degree, points)), Some((mults, values))) = (head, tail) {
            let ctrl: Vec<V3> = points.list().iter().filter_map(|v| v.id()).filter_map(|i| self.point(i)).collect();
            let mut knots = Vec::new();
            for (m, k) in mults.list().iter().zip(values.list()) {
                for _ in 0..m.num().unwrap_or(1.0) as usize {
                    knots.push(k.num().unwrap_or(0.0));
                }
            }
            let degree = degree.num().unwrap_or(1.0) as usize;
            let weights: Vec<f64> = e.part("RATIONAL_B_SPLINE_CURVE").and_then(|a| a.first()).map(|w| w.list().iter().filter_map(|v| v.num()).collect()).unwrap_or_default();
            if ctrl.len() > degree && knots.len() == ctrl.len() + degree + 1 {
                return Curve::Spline { degree, ctrl, knots, weights };
            }
        }
        Curve::Other
    }
    /// The points along an edge, from its first vertex to its second.
    fn edge(&mut self, id: u32) -> Vec<V3> {
        if let Some(e) = self.edges.get(&id) {
            return e.clone();
        }
        let pts = self.sample_edge(id).unwrap_or_default();
        self.edges.insert(id, pts.clone());
        pts
    }
    fn sample_edge(&mut self, id: u32) -> Option<Vec<V3>> {
        let a = self.args(id, "EDGE_CURVE")?;
        let (v1, v2) = (a.get(1)?.id()?, a.get(2)?.id()?);
        let (p1, p2) = (self.vertex(v1)?, self.vertex(v2)?);
        let same = a.get(4).is_none_or(|v| v.is_true());
        let size = dist(p1, p2);
        let closed = v1 == v2 || size < 1e-9;
        let arc = |f: Frame, ra: f64, rb: f64, me: &mut Model| -> Vec<V3> {
            let angle = |p: V3| {
                let d = sub(p, f.o);
                (dot(d, f.y) / rb).atan2(dot(d, f.x) / ra)
            };
            let t0 = angle(p1);
            let mut sweep = if closed { TAU } else { (angle(p2) - t0).rem_euclid(TAU) };
            if !same {
                sweep = if closed { -TAU } else { sweep - TAU };
            }
            if closed && (ra - rb).abs() < 1e-9 {
                me.circles.push((f.o, f.z, ra));
            }
            let n = ((sweep.abs() / 0.07).ceil() as usize).max(2);
            let mut out: Vec<V3> = (0..=n)
                .map(|k| {
                    let t = t0 + sweep * k as f64 / n as f64;
                    add(f.o, add(mul(f.x, ra * t.cos()), mul(f.y, rb * t.sin())))
                })
                .collect();
            // exactly the vertices at the ends, so neighbouring edges meet
            out[0] = p1;
            out[n] = p2;
            out
        };
        Some(match self.curve(a.get(3)?.id()?) {
            Curve::Circle(f, r) => arc(f, r, r, self),
            Curve::Ellipse(f, ra, rb) => arc(f, ra, rb, self),
            Curve::Spline { degree, ctrl, knots, weights } => {
                let n = (ctrl.len() * 8).clamp(12, 400);
                let (t0, t1) = (knots[degree], knots[knots.len() - 1 - degree]);
                let mut out: Vec<V3> = (0..=n).map(|k| spline_point(degree, &ctrl, &knots, &weights, t0 + (t1 - t0) * k as f64 / n as f64)).collect();
                // run it the way the edge runs
                if dist(out[0], p1) > dist(out[n], p1) {
                    out.reverse();
                }
                // an edge may use only part of its curve: keep the part between the vertices
                let nearest = |p: V3, out: &[V3]| (0..out.len()).min_by(|a, b| dist(out[*a], p).total_cmp(&dist(out[*b], p))).unwrap_or(0);
                if !closed {
                    let (i, j) = (nearest(p1, &out), nearest(p2, &out));
                    if i < j {
                        out = out[i..=j].to_vec();
                    }
                }
                let last = out.len() - 1;
                out[0] = p1;
                out[last] = p2;
                out
            }
            Curve::Line | Curve::Other => vec![p1, p2],
        })
    }
    fn surface(&self, id: u32) -> Result<Surface, String> {
        let e = self.ents.get(&id).ok_or("missing surface")?;
        let frame = |a: &Vec<Val>| a.get(1).and_then(|v| v.id()).and_then(|i| self.frame(i));
        let num = |a: &Vec<Val>, k: usize| a.get(k).and_then(|v| v.num());
        for (name, _) in &e.parts {
            let a = e.part(name).unwrap();
            let s = match name.as_str() {
                "PLANE" => frame(a).map(Surface::Plane),
                "CYLINDRICAL_SURFACE" => frame(a).zip(num(a, 2)).map(|(f, r)| Surface::Cylinder(f, r)),
                "CONICAL_SURFACE" => frame(a).zip(num(a, 2)).zip(num(a, 3)).map(|((f, r), half)| {
                    // the half angle is in the file's angle unit: more than a quarter turn must be degrees
                    Surface::Cone(f, r, if half.abs() > 1.6 { half.to_radians() } else { half })
                }),
                "SPHERICAL_SURFACE" => frame(a).zip(num(a, 2)).map(|(f, r)| Surface::Sphere(f, r)),
                "TOROIDAL_SURFACE" => frame(a).zip(num(a, 2)).zip(num(a, 3)).map(|((f, ring), tube)| Surface::Torus(f, ring, tube)),
                _ => continue,
            };
            return s.ok_or_else(|| name.clone());
        }
        Err(e.name().to_string())
    }
}

/// A point of a spline curve (rational when it has weights), by de Boor's method.
fn spline_point(degree: usize, ctrl: &[V3], knots: &[f64], weights: &[f64], t: f64) -> V3 {
    let n = ctrl.len();
    let mut span = degree;
    while span < n - 1 && t >= knots[span + 1] {
        span += 1;
    }
    let w = |i: usize| weights.get(i).copied().unwrap_or(1.0);
    let mut d: Vec<[f64; 4]> = (0..=degree)
        .map(|j| {
            let i = span - degree + j;
            [ctrl[i][0] * w(i), ctrl[i][1] * w(i), ctrl[i][2] * w(i), w(i)]
        })
        .collect();
    for r in 1..=degree {
        for j in (r..=degree).rev() {
            let i = span - degree + j;
            let den = knots[i + degree + 1 - r] - knots[i];
            let a = if den.abs() < 1e-14 { 0.0 } else { (t - knots[i]) / den };
            for q in 0..4 {
                d[j][q] = (1.0 - a) * d[j - 1][q] + a * d[j][q];
            }
        }
    }
    let k = if d[degree][3].abs() < 1e-14 { 1.0 } else { d[degree][3] };
    [d[degree][0] / k, d[degree][1] / k, d[degree][2] / k]
}

/// Fill the area inside closed outlines (even-odd, so an outline inside
/// another is a hole) with triangles. The area is cut into upright strips at
/// every corner, and never wider than `max_u`; each strip holds a few
/// four-sided pieces, sliced no taller than `max_v`.
fn fill(loops: &[Vec<[f64; 2]>], max_u: f64, max_v: f64) -> Vec<[[f64; 2]; 3]> {
    let mut cuts: Vec<f64> = loops.iter().flatten().map(|p| p[0]).collect();
    cuts.sort_by(|a, b| a.total_cmp(b));
    let width = cuts.last().copied().unwrap_or(0.0) - cuts.first().copied().unwrap_or(0.0);
    let eps = (width * 1e-9).max(1e-12);
    cuts.dedup_by(|a, b| (*a - *b).abs() < eps);
    let mut out = Vec::new();
    for pair in cuts.windows(2) {
        let pieces = (((pair[1] - pair[0]) / max_u).ceil() as usize).max(1);
        // the edges that cross this stretch from side to side, and their heights at each side
        let mut spans: Vec<(f64, f64)> = Vec::new();
        for l in loops {
            for k in 0..l.len() {
                let (p, q) = (l[k], l[(k + 1) % l.len()]);
                let (lo, hi) = if p[0] <= q[0] { (p, q) } else { (q, p) };
                if lo[0] <= pair[0] + eps && hi[0] >= pair[1] - eps && hi[0] - lo[0] > eps {
                    let at = |u: f64| lo[1] + (hi[1] - lo[1]) * (u - lo[0]) / (hi[0] - lo[0]);
                    spans.push((at(pair[0]), at(pair[1])));
                }
            }
        }
        spans.sort_by(|a, b| (a.0 + a.1).total_cmp(&(b.0 + b.1)));
        for s in 0..pieces {
            let (fa, fb) = (s as f64 / pieces as f64, (s + 1) as f64 / pieces as f64);
            let (ua, ub) = (pair[0] + (pair[1] - pair[0]) * fa, pair[0] + (pair[1] - pair[0]) * fb);
            for two in spans.chunks_exact(2) {
                let at = |e: (f64, f64), f: f64| e.0 + (e.1 - e.0) * f;
                let (a0, a1, b0, b1) = (at(two[0], fa), at(two[1], fa), at(two[0], fb), at(two[1], fb));
                let slices = (((a1 - a0).abs().max((b1 - b0).abs()) / max_v).ceil() as usize).max(1);
                for t in 0..slices {
                    let (g0, g1) = (t as f64 / slices as f64, (t + 1) as f64 / slices as f64);
                    let quad = [[ua, a0 + (a1 - a0) * g0], [ub, b0 + (b1 - b0) * g0], [ub, b0 + (b1 - b0) * g1], [ua, a0 + (a1 - a0) * g1]];
                    if (quad[3][1] - quad[0][1]).abs() > 1e-12 {
                        out.push([quad[0], quad[1], quad[3]]);
                    }
                    if (quad[2][1] - quad[1][1]).abs() > 1e-12 {
                        out.push([quad[1], quad[2], quad[3]]);
                    }
                }
            }
        }
    }
    out
}

/// What reading a STEP file gave.
pub struct StepModel {
    pub mesh: Mesh,
    /// Round holes and bosses standing along Z: centre and diameter, exactly as modelled.
    pub circles: Vec<([f64; 2], f64)>,
    pub notes: Vec<String>,
}

pub fn load(text: &str) -> Result<StepModel, String> {
    if !text.trim_start().starts_with("ISO-10303-21") {
        return Err("This is not a STEP file".into());
    }
    let ents = parse(text)?;
    // the unit lengths are in
    let mut scale = 1.0;
    for e in ents.values() {
        if e.part("LENGTH_UNIT").is_some() {
            if let Some(si) = e.part("SI_UNIT") {
                let prefix = match si.first() {
                    Some(Val::Enum(p)) => p.as_str(),
                    _ => "",
                };
                scale = match prefix {
                    "MILLI" => 1.0,
                    "CENTI" => 10.0,
                    "DECI" => 100.0,
                    "MICRO" => 0.001,
                    _ => 1000.0,
                };
            } else if let Some(Val::Str(name)) = e.part("CONVERSION_BASED_UNIT").and_then(|a| a.first()) {
                let n = name.to_ascii_uppercase();
                scale = if n.contains("INCH") {
                    25.4
                } else if n.contains("FOOT") || n.contains("FEET") {
                    304.8
                } else {
                    1.0
                };
            }
        }
    }
    let mut faces: Vec<u32> = ents.iter().filter(|(_, e)| e.part("ADVANCED_FACE").is_some() || e.part("FACE_SURFACE").is_some()).map(|(id, _)| *id).collect();
    faces.sort_unstable();
    if faces.is_empty() {
        return Err("The STEP file has no solid or surface faces (a wireframe or assembly-only file cannot be machined from)".into());
    }
    let mut m = Model { ents, edges: HashMap::new(), circles: Vec::new() };
    let mut mesh = Mesh::default();
    let mut skipped: HashMap<String, usize> = HashMap::new();
    for face in faces {
        let Some(a) = m.args(face, "ADVANCED_FACE").or_else(|| m.args(face, "FACE_SURFACE")).cloned() else { continue };
        let surface = match a.get(2).and_then(|v| v.id()).ok_or_else(|| "face".to_string()).and_then(|s| m.surface(s)) {
            Ok(s) => s,
            Err(kind) => {
                *skipped.entry(kind).or_default() += 1;
                continue;
            }
        };
        // ---- the face's outlines, as points in space -----------------------------
        let mut loops3: Vec<Vec<V3>> = Vec::new();
        for bound in a.get(1).map(|v| v.list().to_vec()).unwrap_or_default() {
            let Some(b) = bound.id() else { continue };
            let Some(lp) = m.ents.get(&b).and_then(|e| e.part("FACE_OUTER_BOUND").or_else(|| e.part("FACE_BOUND"))).and_then(|x| x.get(1)).and_then(|v| v.id()) else { continue };
            let Some(list) = m.args(lp, "EDGE_LOOP").and_then(|x| x.get(1)).map(|v| v.list().to_vec()) else { continue };
            let mut pts: Vec<V3> = Vec::new();
            for oe in list {
                let Some(o) = oe.id().and_then(|i| m.args(i, "ORIENTED_EDGE")).cloned() else { continue };
                let Some(edge) = o.get(3).and_then(|v| v.id()) else { continue };
                let mut e = m.edge(edge);
                if !o.get(4).is_none_or(|v| v.is_true()) {
                    e.reverse();
                }
                // the end of one edge is the start of the next
                let skip = usize::from(pts.last().zip(e.first()).is_some_and(|(p, q)| dist(*p, *q) < 1e-7));
                pts.extend(e.into_iter().skip(skip));
            }
            if pts.len() > 1 && dist(pts[0], pts[pts.len() - 1]) < 1e-7 {
                pts.pop();
            }
            if pts.len() >= 2 {
                loops3.push(pts);
            }
        }
        if loops3.is_empty() {
            continue;
        }
        // ---- the same outlines in the surface's own coordinates ---------------------
        let (around_u, around_v) = surface.periodic();
        let mut loops2: Vec<Vec<[f64; 2]>> = Vec::new();
        // loops that go once round the surface instead of closing on themselves
        let mut rings: Vec<Vec<[f64; 2]>> = Vec::new();
        for l in &loops3 {
            let raw: Vec<(Option<f64>, f64)> = l.iter().map(|p| surface.param(*p)).collect();
            let first_u = raw.iter().find_map(|r| r.0).unwrap_or(0.0);
            let mut out: Vec<[f64; 2]> = Vec::with_capacity(raw.len());
            let (mut pu, mut pv) = (first_u, raw[0].1);
            for (u, v) in &raw {
                // carry angles on smoothly past the place where they jump back by a turn
                let mut u = u.unwrap_or(pu);
                let mut v = *v;
                if around_u {
                    u += ((pu - u) / TAU).round() * TAU;
                }
                if around_v {
                    v += ((pv - v) / TAU).round() * TAU;
                }
                out.push([u, v]);
                (pu, pv) = (u, v);
            }
            let mut back = out[0][0];
            if around_u {
                back += ((pu - back) / TAU).round() * TAU;
            }
            if around_u && (back - out[0][0]).abs() > PI {
                rings.push(out);
            } else {
                loops2.push(out);
            }
        }
        if rings.len() == 2 {
            // a band right round the surface, between two rims: open it out into one outline
            let mut both = rings.clone();
            for r in &mut both {
                if r[r.len() - 1][0] < r[0][0] {
                    r.reverse();
                }
                // start again from the point with the least angle, and count upwards from there
                let base = r[0][0];
                for p in r.iter_mut() {
                    p[0] = (p[0] - base).rem_euclid(TAU);
                }
                let start = (0..r.len()).min_by(|a, b| r[*a][0].total_cmp(&r[*b][0])).unwrap_or(0);
                r.rotate_left(start);
                let mut prev = r[0][0];
                for p in r.iter_mut() {
                    p[0] += ((prev - p[0]) / TAU).round() * TAU;
                    if p[0] < prev - PI {
                        p[0] += TAU;
                    }
                    prev = p[0];
                }
                let first = r[0];
                r.push([first[0] + TAU, first[1]]);
            }
            // both rims counted from the same place
            let shift = both[0][0][0] - both[1][0][0];
            let mut outline = both[0].clone();
            // (the rims are angles from their own least point: line the second up with the first)
            let second: Vec<[f64; 2]> = both[1].iter().map(|p| [p[0] + shift, p[1]]).collect();
            outline.extend(second.into_iter().rev());
            loops2.push(outline);
        } else if !rings.is_empty() {
            *skipped.entry("face closing on a point".into()).or_default() += 1;
            continue;
        }
        if loops2.is_empty() {
            continue;
        }
        if around_u {
            // every outline of the face in the same turn as the first
            let mid = |l: &Vec<[f64; 2]>| l.iter().map(|p| p[0]).sum::<f64>() / l.len() as f64;
            let home = mid(&loops2[0]);
            for l in loops2.iter_mut().skip(1) {
                let k = ((home - mid(l)) / TAU).round() * TAU;
                for p in l.iter_mut() {
                    p[0] += k;
                }
            }
        }
        let (max_u, max_v) = surface.steps();
        for t in fill(&loops2, max_u, max_v) {
            let p = t.map(|q| surface.point(q[0], q[1]));
            mesh.tris.push(p.map(|q| [(q[0] * scale) as f32, (q[1] * scale) as f32, (q[2] * scale) as f32]));
            // (which of the file's faces this triangle is part of)
            mesh.face.push(face);
        }
    }
    if mesh.tris.is_empty() {
        return Err("None of the faces in the STEP file could be read".into());
    }
    let mut notes = Vec::new();
    if !skipped.is_empty() {
        let mut kinds: Vec<(String, usize)> = skipped.into_iter().collect();
        kinds.sort();
        let total: usize = kinds.iter().map(|k| k.1).sum();
        notes.push(format!(
            "{} face{} of the model could not be read and {} missing from the picture and from 3D toolpaths: {}",
            total,
            if total == 1 { "" } else { "s" },
            if total == 1 { "is" } else { "are" },
            kinds.iter().map(|(k, n)| format!("{} x {}", n, k.to_ascii_lowercase().replace('_', " "))).collect::<Vec<_>>().join(", ")
        ));
    }
    if scale != 1.0 {
        notes.push(format!("The file's lengths were turned into millimetres (x {})", scale));
    }
    // circles standing along Z: holes to drill, at their modelled size and place
    let mut circles: Vec<([f64; 2], f64)> = Vec::new();
    for (c, axis, r) in &m.circles {
        if axis[2].abs() > 0.9999 {
            let found = ([c[0] * scale, c[1] * scale], 2.0 * r * scale);
            if !circles.iter().any(|o| (o.0[0] - found.0[0]).abs() < 1e-6 && (o.0[1] - found.0[1]).abs() < 1e-6 && (o.1 - found.1).abs() < 1e-6) {
                circles.push(found);
            }
        }
    }
    Ok(StepModel { mesh, circles, notes })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_and_bundled_entities_parse() {
        let text = "ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\n#1=CARTESIAN_POINT('it''s; here',(1.,2.5E1,-8.E-1));\n/* a note; with a semicolon */\n#2=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n#3=EDGE_CURVE('',#1,#1,$,.T.);\nENDSEC;\nEND-ISO-10303-21;\n";
        let e = parse(text).unwrap();
        assert_eq!(e.len(), 3);
        let p = e[&1].part("CARTESIAN_POINT").unwrap();
        assert_eq!(p[0], Val::Str("it''s; here".into()));
        assert_eq!(p[1], Val::List(vec![Val::Num(1.0), Val::Num(25.0), Val::Num(-0.8)]));
        assert_eq!(e[&2].part("SI_UNIT").unwrap()[0], Val::Enum("MILLI".into()));
        assert!(e[&2].part("LENGTH_UNIT").is_some());
        let c = e[&3].part("EDGE_CURVE").unwrap();
        assert_eq!((c[1].id(), &c[3], c[4].is_true()), (Some(1), &Val::Unset, true));
        assert!(load("hello").is_err());
    }

    #[test]
    fn an_area_with_a_hole_is_filled_exactly() {
        let outer = vec![[0.0, 0.0], [10.0, 0.0], [10.0, 6.0], [0.0, 6.0]];
        let hole = vec![[4.0, 2.0], [4.0, 4.0], [6.0, 4.0], [6.0, 2.0]];
        let area = |t: &[[f64; 2]; 3]| ((t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[2][0] - t[0][0]) * (t[1][1] - t[0][1])).abs() / 2.0;
        let tris = fill(&[outer.clone(), hole], f64::MAX, f64::MAX);
        assert!((tris.iter().map(area).sum::<f64>() - 56.0).abs() < 1e-9);
        // nothing lands in the hole
        assert!(tris.iter().all(|t| {
            let c = [(t[0][0] + t[1][0] + t[2][0]) / 3.0, (t[0][1] + t[1][1] + t[2][1]) / 3.0];
            !(c[0] > 4.0 && c[0] < 6.0 && c[1] > 2.0 && c[1] < 4.0)
        }));
        // a slanted side is followed exactly too
        let tri = fill(&[vec![[0.0, 0.0], [4.0, 0.0], [0.0, 3.0]]], 0.5, 0.5);
        assert!((tri.iter().map(area).sum::<f64>() - 6.0).abs() < 1e-9);
    }

    #[test]
    fn surfaces_map_there_and_back() {
        let f = Frame { o: [1.0, 2.0, 3.0], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], z: [0.0, 0.0, 1.0] };
        for s in [Surface::Plane(f), Surface::Cylinder(f, 4.0), Surface::Cone(f, 4.0, 0.3), Surface::Sphere(f, 4.0), Surface::Torus(f, 9.0, 2.0)] {
            let p = s.point(0.7, 0.4);
            let (u, v) = s.param(p);
            assert!((u.unwrap() - 0.7).abs() < 1e-9 && (v - 0.4).abs() < 1e-9);
        }
    }
}

#[cfg(test)]
mod sample_tests {
    use super::*;

    fn surface_area(m: &Mesh) -> f64 {
        m.tris
            .iter()
            .map(|t| {
                let p = t.map(|v| [v[0] as f64, v[1] as f64, v[2] as f64]);
                let n = cross(sub(p[1], p[0]), sub(p[2], p[0]));
                dot(n, n).sqrt() / 2.0
            })
            .sum()
    }

    /// A real file, written by a CAD program: a block with a chamfer and a
    /// rounded edge. Its size and its skin must come out right.
    #[test]
    fn a_cad_export_is_read() {
        let m = load(include_str!("../../samples/cube.step")).unwrap();
        assert!(m.notes.is_empty(), "{:?}", m.notes);
        let (lo, hi) = m.mesh.bounds().unwrap();
        println!("bounds {lo:?} {hi:?}, {} triangles, area {}", m.mesh.tris.len(), surface_area(&m.mesh));
        // a 25.4 mm cube
        for a in 0..3 {
            assert!((hi[a] - lo[a] - 25.4).abs() < 0.01, "{lo:?} {hi:?}");
        }
        // its skin, against what the program that wrote it measures: 3798.85 mm2
        assert!((surface_area(&m.mesh) - 3798.85).abs() < 0.5, "{}", surface_area(&m.mesh));
    }
}
