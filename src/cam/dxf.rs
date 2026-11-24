//! Reading drawing geometry from ASCII DXF, the exchange format every CAD and
//! CAM system writes. Only what is needed to machine a flat part is read:
//! lines, arcs, circles, polylines (with bulges), points and, roughly, splines.

use super::{Chain, Geometry, Hole};

/// Chord error allowed when an arc is turned into short lines, mm.
const ARC_TOL: f64 = 0.005;

pub(super) fn arc_points(c: [f64; 2], r: f64, a0: f64, sweep: f64, out: &mut Vec<[f64; 2]>) {
    let r = r.abs().max(1e-9);
    let step = 2.0 * (1.0 - (ARC_TOL / r).min(0.5)).acos();
    let n = ((sweep.abs() / step.max(1e-3)).ceil() as usize).clamp(2, 720);
    for k in 0..=n {
        let a = a0 + sweep * k as f64 / n as f64;
        out.push([c[0] + r * a.cos(), c[1] + r * a.sin()]);
    }
}

/// The points of a polyline segment from `p0` to `p1` with the given bulge
/// (the tangent of a quarter of the arc's angle; 0 is a straight line).
/// `p0` itself is not pushed.
fn bulge_points(p0: [f64; 2], p1: [f64; 2], bulge: f64, out: &mut Vec<[f64; 2]>) {
    let (dx, dy) = (p1[0] - p0[0], p1[1] - p0[1]);
    let len = (dx * dx + dy * dy).sqrt();
    if bulge.abs() < 1e-9 || len < 1e-9 {
        out.push(p1);
        return;
    }
    let k = (1.0 - bulge * bulge) / (4.0 * bulge);
    let c = [(p0[0] + p1[0]) / 2.0 - dy * k, (p0[1] + p1[1]) / 2.0 + dx * k];
    let r = ((p0[0] - c[0]).powi(2) + (p0[1] - c[1]).powi(2)).sqrt();
    let a0 = (p0[1] - c[1]).atan2(p0[0] - c[0]);
    let mut pts = Vec::new();
    arc_points(c, r, a0, 4.0 * bulge.atan(), &mut pts);
    out.extend(pts.into_iter().skip(1));
    if let Some(last) = out.last_mut() {
        *last = p1; // exactly, so chains close
    }
}

struct Entity {
    kind: String,
    pairs: Vec<(i32, String)>,
}

impl Entity {
    fn num(&self, code: i32) -> Option<f64> {
        self.pairs.iter().find(|(c, _)| *c == code).and_then(|(_, v)| v.trim().parse().ok())
    }
    fn int(&self, code: i32) -> i64 {
        self.pairs.iter().find(|(c, _)| *c == code).and_then(|(_, v)| v.trim().parse().ok()).unwrap_or(0)
    }
}

/// Read the drawing. Lengths come back in millimetres.
pub fn parse(text: &str) -> Result<Geometry, String> {
    let mut lines = text.lines();
    let mut pairs: Vec<(i32, String)> = Vec::new();
    while let (Some(code), Some(value)) = (lines.next(), lines.next()) {
        match code.trim().parse::<i32>() {
            Ok(c) => pairs.push((c, value.trim().to_string())),
            Err(_) => return Err("This is not an ASCII DXF file (binary DXF and DWG are not supported: save as ASCII DXF)".into()),
        }
    }
    if pairs.is_empty() {
        return Err("The file is empty".into());
    }
    // drawing units: 1 inches, 2 feet, 4 mm, 5 cm, 6 m
    let mut scale = 1.0;
    for w in pairs.windows(2) {
        if w[0].0 == 9 && w[0].1 == "$INSUNITS" {
            scale = match w[1].1.parse::<i32>().unwrap_or(0) {
                1 => 25.4,
                2 => 304.8,
                5 => 10.0,
                6 => 1000.0,
                _ => 1.0,
            };
        }
    }
    // the entities section (a file with no sections is all entities)
    let start = pairs.windows(2).position(|w| w[0].0 == 2 && w[0].1 == "ENTITIES").map(|p| p + 1).unwrap_or(0);
    let mut ents: Vec<Entity> = Vec::new();
    for (code, value) in pairs[start..].iter() {
        if *code == 0 {
            if value == "ENDSEC" || value == "EOF" {
                break;
            }
            ents.push(Entity { kind: value.clone(), pairs: Vec::new() });
        } else if let Some(e) = ents.last_mut() {
            e.pairs.push((*code, value.clone()));
        }
    }

    let mut g = Geometry::default();
    // loose pieces, joined end to end afterwards
    let mut pieces: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut skipped: Vec<String> = Vec::new();
    let mut i = 0;
    while i < ents.len() {
        let e = &ents[i];
        i += 1;
        match e.kind.as_str() {
            "LINE" => {
                if let (Some(x0), Some(y0), Some(x1), Some(y1)) = (e.num(10), e.num(20), e.num(11), e.num(21)) {
                    pieces.push(vec![[x0, y0], [x1, y1]]);
                }
            }
            "ARC" => {
                if let (Some(x), Some(y), Some(r)) = (e.num(10), e.num(20), e.num(40)) {
                    let a0 = e.num(50).unwrap_or(0.0).to_radians();
                    let mut a1 = e.num(51).unwrap_or(360.0).to_radians();
                    while a1 <= a0 {
                        a1 += std::f64::consts::TAU;
                    }
                    let mut pts = Vec::new();
                    arc_points([x, y], r, a0, a1 - a0, &mut pts);
                    pieces.push(pts);
                }
            }
            "CIRCLE" => {
                if let (Some(x), Some(y), Some(r)) = (e.num(10), e.num(20), e.num(40)) {
                    let mut pts = Vec::new();
                    arc_points([x, y], r, 0.0, std::f64::consts::TAU, &mut pts);
                    pts.pop();
                    g.holes.push(Hole { at: [x * scale, y * scale], diameter: 2.0 * r * scale, chain: Some(g.chains.len()) });
                    g.chains.push(Chain { pts, closed: true });
                }
            }
            "POINT" => {
                if let (Some(x), Some(y)) = (e.num(10), e.num(20)) {
                    g.holes.push(Hole { at: [x * scale, y * scale], diameter: 0.0, chain: None });
                }
            }
            "LWPOLYLINE" => {
                let closed = e.int(70) & 1 == 1;
                let mut verts: Vec<([f64; 2], f64)> = Vec::new();
                let mut x = None;
                for (code, value) in &e.pairs {
                    let v: f64 = value.parse().unwrap_or(0.0);
                    match code {
                        10 => x = Some(v),
                        20 => {
                            if let Some(x) = x.take() {
                                verts.push(([x, v], 0.0));
                            }
                        }
                        42 => {
                            if let Some(last) = verts.last_mut() {
                                last.1 = v;
                            }
                        }
                        _ => {}
                    }
                }
                polyline(&verts, closed, &mut g, &mut pieces);
            }
            "POLYLINE" => {
                let closed = e.int(70) & 1 == 1;
                let mut verts: Vec<([f64; 2], f64)> = Vec::new();
                while i < ents.len() && ents[i].kind == "VERTEX" {
                    let v = &ents[i];
                    if let (Some(x), Some(y)) = (v.num(10), v.num(20)) {
                        verts.push(([x, y], v.num(42).unwrap_or(0.0)));
                    }
                    i += 1;
                }
                polyline(&verts, closed, &mut g, &mut pieces);
            }
            "SPLINE" => {
                // through the fit points when the file has them, else along the control points
                let pick = |cx: i32, cy: i32| -> Vec<[f64; 2]> {
                    let mut out = Vec::new();
                    let mut x = None;
                    for (code, value) in &e.pairs {
                        let v: f64 = value.parse().unwrap_or(0.0);
                        if *code == cx {
                            x = Some(v);
                        } else if *code == cy {
                            if let Some(x) = x.take() {
                                out.push([x, v]);
                            }
                        }
                    }
                    out
                };
                let mut pts = pick(11, 21);
                if pts.len() < 2 {
                    pts = pick(10, 20);
                    g.notes.push("A spline has no fit points: its control points were joined with straight lines, which is only close to the curve".into());
                }
                if pts.len() >= 2 {
                    pieces.push(pts);
                }
            }
            "VERTEX" | "SEQEND" => {}
            other => {
                if !skipped.iter().any(|s| s == other) {
                    skipped.push(other.to_string());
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
    if !skipped.is_empty() {
        g.notes.push(format!("Not read: {}", skipped.join(", ")));
    }
    if g.chains.is_empty() && g.holes.is_empty() {
        return Err("No lines, arcs, circles, polylines or points were found in the drawing".into());
    }
    Ok(g)
}

fn polyline(verts: &[([f64; 2], f64)], closed: bool, g: &mut Geometry, pieces: &mut Vec<Vec<[f64; 2]>>) {
    if verts.len() < 2 {
        return;
    }
    let mut pts = vec![verts[0].0];
    for w in verts.windows(2) {
        bulge_points(w[0].0, w[1].0, w[0].1, &mut pts);
    }
    if closed {
        let last = verts[verts.len() - 1];
        bulge_points(last.0, verts[0].0, last.1, &mut pts);
        pts.pop();
        g.chains.push(Chain { pts, closed: true });
    } else {
        pieces.push(pts);
    }
}

/// Join loose pieces whose ends meet into chains.
pub(super) fn join(mut pieces: Vec<Vec<[f64; 2]>>, g: &mut Geometry) {
    let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).abs() < 1e-4 && (a[1] - b[1]).abs() < 1e-4;
    while let Some(mut cur) = pieces.pop() {
        loop {
            let (head, tail) = (cur[0], cur[cur.len() - 1]);
            if cur.len() > 2 && near(head, tail) {
                break;
            }
            let found = pieces.iter().position(|p| near(p[0], tail) || near(p[p.len() - 1], tail) || near(p[0], head) || near(p[p.len() - 1], head));
            let Some(k) = found else { break };
            let mut p = pieces.swap_remove(k);
            if near(p[0], tail) {
                cur.extend(p.into_iter().skip(1));
            } else if near(p[p.len() - 1], tail) {
                p.reverse();
                cur.extend(p.into_iter().skip(1));
            } else if near(p[p.len() - 1], head) {
                p.extend(cur.into_iter().skip(1));
                cur = p;
            } else {
                p.reverse();
                p.extend(cur.into_iter().skip(1));
                cur = p;
            }
        }
        let closed = cur.len() > 2 && near(cur[0], cur[cur.len() - 1]);
        if closed {
            cur.pop();
        }
        g.chains.push(Chain { pts: cur, closed });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn dxf(body: &str) -> String {
        format!("0\nSECTION\n2\nENTITIES\n{}0\nENDSEC\n0\nEOF\n", body)
    }

    #[test]
    fn lines_join_into_a_closed_chain() {
        let sq = "0\nLINE\n10\n0\n20\n0\n11\n10\n21\n0\n0\nLINE\n10\n10\n20\n10\n11\n10\n21\n0\n0\nLINE\n10\n10\n20\n10\n11\n0\n21\n10\n0\nLINE\n10\n0\n20\n10\n11\n0\n21\n0\n";
        let g = parse(&dxf(sq)).unwrap();
        assert_eq!(g.chains.len(), 1);
        assert!(g.chains[0].closed);
        assert_eq!(g.chains[0].pts.len(), 4);
        assert!((g.chains[0].area().abs() - 100.0).abs() < 1e-9);
    }

    #[test]
    fn circles_are_holes_and_bulges_are_arcs() {
        let body = "0\nCIRCLE\n10\n5\n20\n5\n40\n2\n0\nLWPOLYLINE\n90\n2\n70\n1\n10\n0\n20\n0\n42\n1\n10\n10\n20\n0\n42\n1\n";
        let g = parse(&dxf(body)).unwrap();
        assert_eq!(g.holes.len(), 1);
        assert_eq!(g.holes[0].diameter, 4.0);
        // two half circles of radius 5 make a full circle
        let c = g.chains.iter().find(|c| c.pts.len() > 40 && (c.area().abs() - 78.54).abs() < 0.2);
        assert!(c.is_some(), "{:?}", g.chains.iter().map(|c| c.area()).collect::<Vec<_>>());
    }

    #[test]
    fn inches_become_millimetres() {
        let text = "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nCIRCLE\n10\n1\n20\n1\n40\n0.5\n0\nENDSEC\n0\nEOF\n";
        let g = parse(text).unwrap();
        assert!((g.holes[0].diameter - 25.4).abs() < 1e-9);
        assert!((g.holes[0].at[0] - 25.4).abs() < 1e-9);
    }

    #[test]
    fn rubbish_is_refused() {
        assert!(parse("hello\nworld\n").is_err());
        assert!(parse(&dxf("")).is_err());
    }
}
