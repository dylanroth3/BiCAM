//! 3D models: triangle meshes read from STL and OBJ files.
//!
//! A model is used three ways. It is drawn in the viewer; its outline seen
//! from above (with any holes through it) becomes drawing geometry, so the
//! flat toolpaths work on it; and it is turned into a height map, the highest
//! point of the model over every spot, which a 3D toolpath follows.

use super::{Chain, Field, Geometry, Hole};
use serde::{Deserialize, Serialize};

/// Extensions `load` understands.
pub const FORMATS: &[&str] = &["stl", "obj"];

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct Mesh {
    /// Three corners per triangle, millimetres.
    pub tris: Vec<[[f32; 3]; 3]>,
    /// Which face of the model each triangle belongs to, where the file said (a STEP file's
    /// own faces). Empty for a model that is only triangles.
    #[serde(default)]
    pub face: Vec<u32>,
}

impl Mesh {
    /// The triangles that make up one face of the model: the face the file gave triangle `tri`,
    /// or, for a model that is only triangles, every triangle reached from it across shared
    /// edges without the surface turning by more than about ten degrees from one to the next.
    pub fn face_tris(&self, tri: usize) -> Vec<usize> {
        if tri >= self.tris.len() {
            return Vec::new();
        }
        if self.face.len() == self.tris.len() {
            let f = self.face[tri];
            return (0..self.tris.len()).filter(|k| self.face[*k] == f).collect();
        }
        let normal = |t: &[[f32; 3]; 3]| {
            let (a, b) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
            let n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-20);
            [n[0] / l, n[1] / l, n[2] / l]
        };
        // corners that are the same place, to a thousandth of a millimetre
        let key = |p: [f32; 3]| [(p[0] as f64 * 1000.0).round() as i64, (p[1] as f64 * 1000.0).round() as i64, (p[2] as f64 * 1000.0).round() as i64];
        let mut by_edge: std::collections::HashMap<([i64; 3], [i64; 3]), Vec<usize>> = std::collections::HashMap::new();
        for (k, t) in self.tris.iter().enumerate() {
            for e in 0..3 {
                let (a, b) = (key(t[e]), key(t[(e + 1) % 3]));
                by_edge.entry(if a <= b { (a, b) } else { (b, a) }).or_default().push(k);
            }
        }
        let mut seen = vec![false; self.tris.len()];
        let mut out = vec![tri];
        seen[tri] = true;
        let mut at = 0;
        while at < out.len() {
            let k = out[at];
            at += 1;
            let n = normal(&self.tris[k]);
            for e in 0..3 {
                let (a, b) = (key(self.tris[k][e]), key(self.tris[k][(e + 1) % 3]));
                for other in by_edge.get(&if a <= b { (a, b) } else { (b, a) }).into_iter().flatten() {
                    if !seen[*other] {
                        let m = normal(&self.tris[*other]);
                        if n[0] * m[0] + n[1] * m[1] + n[2] * m[2] > 0.985 {
                            seen[*other] = true;
                            out.push(*other);
                        }
                    }
                }
            }
        }
        out.sort_unstable();
        out
    }

    /// The edge of a set of triangles: the edges only one of them has, joined end to end
    /// into loops, as points in space.
    pub fn outline_of(&self, tris: &[usize]) -> Vec<Vec<[f32; 3]>> {
        let key = |p: [f32; 3]| [(p[0] as f64 * 1000.0).round() as i64, (p[1] as f64 * 1000.0).round() as i64, (p[2] as f64 * 1000.0).round() as i64];
        // each edge the way its triangle goes round; an edge shared by two is there both ways
        let mut edges: std::collections::HashMap<([i64; 3], [i64; 3]), ([f32; 3], [f32; 3])> = std::collections::HashMap::new();
        for k in tris {
            let Some(t) = self.tris.get(*k) else { continue };
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                if key(a) != key(b) {
                    edges.insert((key(a), key(b)), (a, b));
                }
            }
        }
        let mut free: std::collections::HashMap<[i64; 3], ([f32; 3], [f32; 3])> = edges.iter().filter(|(k, _)| !edges.contains_key(&(k.1, k.0))).map(|(k, v)| (k.0, *v)).collect();
        let mut loops = Vec::new();
        while let Some(start) = free.keys().min().copied() {
            let mut line = Vec::new();
            let mut at = start;
            while let Some((a, b)) = free.remove(&at) {
                line.push(a);
                at = key(b);
            }
            if line.len() >= 3 {
                loops.push(line);
            }
        }
        loops
    }

    /// Close the holes in a face: every loop of its edge but the biggest is covered over with
    /// triangles, fanned out from its middle, which become part of that face. Returns how many
    /// holes were closed. A hole whose edge doubles back on itself is covered badly: this is
    /// for round and other simple holes.
    pub fn fill_holes(&mut self, tris: &[usize]) -> usize {
        let loops = self.outline_of(tris);
        if loops.len() < 2 {
            return 0;
        }
        // which way the face looks: the sum of its triangles' own directions
        let mut n = [0.0f64; 3];
        for k in tris {
            let Some(t) = self.tris.get(*k) else { continue };
            let (a, b) = ([0, 1, 2].map(|i| (t[1][i] - t[0][i]) as f64), [0, 1, 2].map(|i| (t[2][i] - t[0][i]) as f64));
            n = [n[0] + a[1] * b[2] - a[2] * b[1], n[1] + a[2] * b[0] - a[0] * b[2], n[2] + a[0] * b[1] - a[1] * b[0]];
        }
        // the loop that reaches furthest is the face's own edge; the rest are holes in it
        let reach = |l: &Vec<[f32; 3]>| {
            let mut lo = [f32::MAX; 3];
            let mut hi = [f32::MIN; 3];
            for p in l {
                for i in 0..3 {
                    lo[i] = lo[i].min(p[i]);
                    hi[i] = hi[i].max(p[i]);
                }
            }
            (0..3).map(|i| ((hi[i] - lo[i]) as f64).powi(2)).sum::<f64>()
        };
        let outer = (0..loops.len()).max_by(|a, b| reach(&loops[*a]).total_cmp(&reach(&loops[*b]))).unwrap_or(0);
        let tag = (self.face.len() == self.tris.len()).then(|| tris.first().and_then(|k| self.face.get(*k)).copied().unwrap_or(0));
        let mut closed = 0;
        for (k, l) in loops.iter().enumerate() {
            if k == outer || l.len() < 3 {
                continue;
            }
            let count = l.len() as f32;
            let mid = [0, 1, 2].map(|i| l.iter().map(|p| p[i]).sum::<f32>() / count);
            for i in 0..l.len() {
                let (p, q) = (l[i], l[(i + 1) % l.len()]);
                let (a, b) = ([0, 1, 2].map(|i| (p[i] - mid[i]) as f64), [0, 1, 2].map(|i| (q[i] - mid[i]) as f64));
                let m = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
                // facing the way the face does
                self.tris.push(if m[0] * n[0] + m[1] * n[1] + m[2] * n[2] >= 0.0 { [mid, p, q] } else { [mid, q, p] });
                if let Some(f) = tag {
                    self.face.push(f);
                }
            }
            closed += 1;
        }
        closed
    }

    /// Take triangles out of the model.
    pub fn remove(&mut self, tris: &[usize]) {
        let tagged = self.face.len() == self.tris.len();
        let gone: std::collections::HashSet<usize> = tris.iter().copied().collect();
        let mut k = 0;
        self.tris.retain(|_| {
            k += 1;
            !gone.contains(&(k - 1))
        });
        if tagged {
            let mut k = 0;
            self.face.retain(|_| {
                k += 1;
                !gone.contains(&(k - 1))
            });
        }
    }

    /// How much the model holds, in cubic millimetres (for a closed surface), and how much skin it has,
    /// in square millimetres.
    pub fn volume_and_area(&self) -> (f64, f64) {
        let (mut six, mut twice) = (0.0f64, 0.0f64);
        for t in &self.tris {
            let p = t.map(|q| [q[0] as f64, q[1] as f64, q[2] as f64]);
            // the little pyramid from the origin to this triangle, counted with the way the triangle faces
            six += p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
            let (a, b) = ([p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]], [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]]);
            let n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            twice += (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        }
        ((six / 6.0).abs(), twice / 2.0)
    }

    /// How many faces the file gave the model, where it gave any.
    pub fn face_count(&self) -> Option<usize> {
        (self.face.len() == self.tris.len() && !self.face.is_empty()).then(|| {
            let mut f = self.face.clone();
            f.sort_unstable();
            f.dedup();
            f.len()
        })
    }

    /// The box that holds some of the model's triangles: its least and greatest corner.
    pub fn bounds_of(&self, tris: &[usize]) -> Option<([f64; 3], [f64; 3])> {
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for p in tris.iter().filter_map(|k| self.tris.get(*k)).flatten() {
            for k in 0..3 {
                lo[k] = lo[k].min(p[k] as f64);
                hi[k] = hi[k].max(p[k] as f64);
            }
        }
        (lo[0] <= hi[0]).then_some((lo, hi))
    }

    /// Whether a set of triangles lies in one level plane, and at what height.
    pub fn level_of(&self, tris: &[usize]) -> Option<f64> {
        let mut z = tris.iter().filter_map(|k| self.tris.get(*k)).flat_map(|t| t.iter().map(|p| p[2] as f64));
        let first = z.next()?;
        z.all(|v| (v - first).abs() < 0.002).then_some(first)
    }

    /// The triangle under a place seen along the direction `view` (pointing from the model to
    /// the eye): of those whose outline, flattened by `flat`, holds the place, the nearest the eye.
    pub fn pick(&self, at: [f32; 2], view: [f64; 3], flat: impl Fn([f32; 3]) -> [f32; 2]) -> Option<usize> {
        let mut best: Option<(f64, usize)> = None;
        for (k, t) in self.tris.iter().enumerate() {
            let p = [flat(t[0]), flat(t[1]), flat(t[2])];
            let side = |a: [f32; 2], b: [f32; 2]| (b[0] - a[0]) * (at[1] - a[1]) - (b[1] - a[1]) * (at[0] - a[0]);
            let (d0, d1, d2) = (side(p[0], p[1]), side(p[1], p[2]), side(p[2], p[0]));
            if (d0 >= 0.0 && d1 >= 0.0 && d2 >= 0.0) || (d0 <= 0.0 && d1 <= 0.0 && d2 <= 0.0) {
                let area = d0 + d1 + d2;
                if area.abs() < 1e-9 {
                    continue;
                }
                // how near the eye the triangle is at that place
                let w = [d1 / area, d2 / area, d0 / area];
                let depth: f64 = (0..3).map(|i| w[i] as f64 * (t[i][0] as f64 * view[0] + t[i][1] as f64 * view[1] + t[i][2] as f64 * view[2])).sum();
                if best.is_none_or(|b| depth > b.0) {
                    best = Some((depth, k));
                }
            }
        }
        best.map(|b| b.1)
    }

    /// The model turned by the rotation `r` (rows are the new X, Y and Z in
    /// terms of the old) and then moved by `t`.
    pub fn transformed(&self, r: [[f64; 3]; 3], t: [f64; 3]) -> Mesh {
        let at = |p: [f32; 3]| {
            let q = [p[0] as f64, p[1] as f64, p[2] as f64];
            [0, 1, 2].map(|k| (r[k][0] * q[0] + r[k][1] * q[1] + r[k][2] * q[2] + t[k]) as f32)
        };
        Mesh { tris: self.tris.iter().map(|tri| tri.map(at)).collect(), face: self.face.clone() }
    }

    /// Where the model is cut by a level plane at height `z`: closed outlines.
    /// The height should not be exactly that of any of the model's corners.
    pub fn slice(&self, z: f64) -> Vec<Vec<[f64; 2]>> {
        use std::collections::HashMap;
        let key = |p: [f64; 2]| ((p[0] * 2000.0).round() as i64, (p[1] * 2000.0).round() as i64);
        let mut segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
        for t in &self.tris {
            let d = [t[0][2] as f64 - z, t[1][2] as f64 - z, t[2][2] as f64 - z];
            let mut ends: Vec<[f64; 2]> = Vec::with_capacity(2);
            for (a, b) in [(0, 1), (1, 2), (2, 0)] {
                if (d[a] > 0.0) != (d[b] > 0.0) {
                    let k = d[a] / (d[a] - d[b]);
                    ends.push([t[a][0] as f64 + (t[b][0] - t[a][0]) as f64 * k, t[a][1] as f64 + (t[b][1] - t[a][1]) as f64 * k]);
                }
            }
            if ends.len() == 2 && key(ends[0]) != key(ends[1]) {
                segs.push((ends[0], ends[1]));
            }
        }
        // each end to the pieces that meet there
        let mut at: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (k, s) in segs.iter().enumerate() {
            at.entry(key(s.0)).or_default().push(k);
            at.entry(key(s.1)).or_default().push(k);
        }
        let mut used = vec![false; segs.len()];
        let mut loops = Vec::new();
        for start in 0..segs.len() {
            if used[start] {
                continue;
            }
            used[start] = true;
            let mut line = vec![segs[start].0, segs[start].1];
            // follow on from the end, piece by piece, until back at the beginning
            while key(line[line.len() - 1]) != key(line[0]) {
                let here = key(line[line.len() - 1]);
                let Some(next) = at.get(&here).and_then(|v| v.iter().copied().find(|k| !used[*k])) else { break };
                used[next] = true;
                line.push(if key(segs[next].0) == here { segs[next].1 } else { segs[next].0 });
            }
            if line.len() > 3 && key(line[line.len() - 1]) == key(line[0]) {
                line.pop();
                // straight stretches made of many triangles' edges are one line
                let n = line.len();
                let kept: Vec<[f64; 2]> = (0..n)
                    .filter(|k| {
                        let (p, v, q) = (line[(k + n - 1) % n], line[*k], line[(k + 1) % n]);
                        ((v[0] - p[0]) * (q[1] - v[1]) - (v[1] - p[1]) * (q[0] - v[0])).abs() > 1e-7 * ((v[0] - p[0]).hypot(v[1] - p[1]) * (q[0] - v[0]).hypot(q[1] - v[1])).max(1e-12)
                    })
                    .map(|k| line[k])
                    .collect();
                if kept.len() >= 3 {
                    loops.push(kept);
                }
            }
        }
        loops
    }

    /// The heights at which the model has level faces looking up, with the area of each: floors and tops.
    pub fn flat_levels(&self, least: f64) -> Vec<(f64, f64)> {
        let mut levels: std::collections::BTreeMap<i64, f64> = Default::default();
        for t in &self.tris {
            let (a, b) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
            let n = [(a[1] * b[2] - a[2] * b[1]) as f64, (a[2] * b[0] - a[0] * b[2]) as f64, (a[0] * b[1] - a[1] * b[0]) as f64];
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            // level, whichever way round its corners are listed: what is above it is found from the height map
            if len > 1e-12 && n[2].abs() / len > 0.9995 {
                *levels.entry((t[0][2] as f64 * 100.0).round() as i64).or_default() += len / 2.0;
            }
        }
        levels.into_iter().filter(|l| l.1 >= least).map(|(z, area)| (z as f64 / 100.0, area)).collect()
    }

    pub fn bounds(&self) -> Option<([f64; 3], [f64; 3])> {
        if self.tris.is_empty() {
            return None;
        }
        let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
        for t in &self.tris {
            for p in t {
                for a in 0..3 {
                    lo[a] = lo[a].min(p[a] as f64);
                    hi[a] = hi[a].max(p[a] as f64);
                }
            }
        }
        Some((lo, hi))
    }

    /// Make it `k` times the size, about the origin.
    pub fn scale(&mut self, k: f64) {
        for t in &mut self.tris {
            for p in t.iter_mut() {
                *p = [(p[0] as f64 * k) as f32, (p[1] as f64 * k) as f32, (p[2] as f64 * k) as f32];
            }
        }
    }
}

/// What tidying a model up found and did.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Repair {
    /// Triangles thrown away: with no area, or the same as another.
    pub removed: usize,
    /// Triangles turned over to face the same way as their neighbours.
    pub flipped: usize,
    /// Edges with a triangle on one side only: gaps in the skin.
    pub open_edges: usize,
    /// Separate pieces the model is made of.
    pub parts: usize,
}

impl Repair {
    /// What to tell the user, if anything.
    pub fn notes(&self) -> Vec<String> {
        let mut out = Vec::new();
        let s = |n: usize| if n == 1 { "" } else { "s" };
        if self.removed > 0 || self.flipped > 0 {
            let mut did = Vec::new();
            if self.removed > 0 {
                did.push(format!("{} bad triangle{} removed", self.removed, s(self.removed)));
            }
            if self.flipped > 0 {
                did.push(format!("{} turned to face outwards", self.flipped));
            }
            out.push(format!("Model repaired: {}", did.join(", ")));
        }
        if self.open_edges > 0 {
            out.push(format!("The model is not a closed skin: {} open edge{}. It can still be machined, but a gap is seen as empty space", self.open_edges, s(self.open_edges)));
        }
        if self.parts > 1 {
            out.push(format!("The model is {} separate pieces", self.parts));
        }
        out
    }
}

impl Mesh {
    /// Tidy the model: corners that should be one point are made one, empty
    /// and repeated triangles go, and every triangle is turned to face out
    /// of the solid like its neighbours.
    pub fn repair(&mut self) -> Repair {
        use std::collections::HashMap;
        let mut report = Repair::default();
        let Some((lo, hi)) = self.bounds() else { return report };
        let size = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(hi[2] - lo[2]).max(1e-9);
        let snap = (size * 1e-6).max(1e-7);
        // ---- one index for every distinct corner ---------------------------------
        let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
        let mut verts: Vec<[f32; 3]> = Vec::new();
        let mut tris: Vec<[u32; 3]> = Vec::with_capacity(self.tris.len());
        let mut seen: std::collections::HashSet<[u32; 3]> = std::collections::HashSet::new();
        // (the face each triangle belongs to goes with it, where the file gave one)
        let tagged = self.face.len() == self.tris.len();
        let mut faces: Vec<u32> = Vec::new();
        for (at, t) in self.tris.iter().enumerate() {
            let idx = t.map(|p| {
                let key = [(p[0] as f64 / snap).round() as i64, (p[1] as f64 / snap).round() as i64, (p[2] as f64 / snap).round() as i64];
                *ids.entry(key).or_insert_with(|| {
                    verts.push(p);
                    verts.len() as u32 - 1
                })
            });
            let (a, b, c) = (verts[idx[0] as usize], verts[idx[1] as usize], verts[idx[2] as usize]);
            let (u, v) = ([b[0] - a[0], b[1] - a[1], b[2] - a[2]], [c[0] - a[0], c[1] - a[1], c[2] - a[2]]);
            let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            let mut sorted = idx;
            sorted.sort_unstable();
            if idx[0] == idx[1] || idx[1] == idx[2] || idx[0] == idx[2] || (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]) as f64 <= 1e-24 || !seen.insert(sorted) {
                report.removed += 1;
                continue;
            }
            tris.push(idx);
            if tagged {
                faces.push(self.face[at]);
            }
        }
        // ---- which triangles meet along each edge -------------------------------------
        let mut on_edge: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
        for (k, t) in tris.iter().enumerate() {
            for e in 0..3 {
                let (a, b) = (t[e], t[(e + 1) % 3]);
                on_edge.entry((a.min(b), a.max(b))).or_default().push(k as u32);
            }
        }
        report.open_edges = on_edge.values().filter(|v| v.len() == 1).count();
        // ---- piece by piece, turn each triangle to agree with the one it was reached from
        let has = |t: &[u32; 3], a: u32, b: u32| (0..3).any(|e| t[e] == a && t[(e + 1) % 3] == b);
        let mut piece = vec![u32::MAX; tris.len()];
        let mut pieces = 0u32;
        // per piece: how many triangles it has, and how many were turned to match its first
        let mut tally: Vec<(usize, usize)> = Vec::new();
        for start in 0..tris.len() {
            if piece[start] != u32::MAX {
                continue;
            }
            piece[start] = pieces;
            tally.push((1, 0));
            let mut queue = vec![start];
            while let Some(k) = queue.pop() {
                let t = tris[k];
                for e in 0..3 {
                    let (a, b) = (t[e], t[(e + 1) % 3]);
                    let Some(shared) = on_edge.get(&(a.min(b), a.max(b))) else { continue };
                    // only across a plain edge: where three or more meet there is no telling
                    if shared.len() != 2 {
                        continue;
                    }
                    let other = if shared[0] as usize == k { shared[1] } else { shared[0] } as usize;
                    if piece[other] != u32::MAX {
                        continue;
                    }
                    piece[other] = pieces;
                    // neighbours that agree run along their shared edge in opposite directions
                    tally[pieces as usize].0 += 1;
                    if has(&tris[other], a, b) {
                        tris[other].swap(1, 2);
                        tally[pieces as usize].1 += 1;
                    }
                    queue.push(other);
                }
            }
            pieces += 1;
        }
        report.parts = pieces as usize;
        // ---- a piece whose volume comes out negative is inside out ----------------------
        let mut volume = vec![0.0f64; pieces as usize];
        for (k, t) in tris.iter().enumerate() {
            let p = t.map(|i| verts[i as usize].map(|v| v as f64));
            volume[piece[k] as usize] += p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0]);
        }
        for n in 0..pieces as usize {
            let (count, turned) = tally[n];
            if volume[n] < 0.0 {
                // the first triangle was the wrong way round, so the ones turned to
                // match it were right all along: turn the whole piece over
                for k in 0..tris.len() {
                    if piece[k] as usize == n {
                        tris[k].swap(1, 2);
                    }
                }
                report.flipped += count - turned;
            } else {
                report.flipped += turned;
            }
        }
        self.tris = tris.iter().map(|t| t.map(|i| verts[i as usize])).collect();
        self.face = faces;
        report
    }
}

/// An edge of a model worth drawing: a crease between two faces, or the rim
/// of an open surface. `n` holds the unit normals of the faces on either
/// side (the same one twice on a rim).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Edge {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub n: [[f32; 3]; 2],
}

/// The whole edge that one piece of it belongs to: the pieces joined end to end through
/// `edges[k]`, for as long as each end is shared with just one other piece and the line
/// does not turn sharply there. A straight edge cut into pieces comes back whole, and the
/// rim of a hole comes back as a closed ring (`true`), its first point not repeated.
pub fn edge_run(edges: &[Edge], k: usize) -> (Vec<[f32; 3]>, bool) {
    use std::collections::HashMap;
    let Some(start) = edges.get(k) else { return (Vec::new(), false) };
    let key = |p: [f32; 3]| [(p[0] as f64 * 1e3).round() as i64, (p[1] as f64 * 1e3).round() as i64, (p[2] as f64 * 1e3).round() as i64];
    let mut at: HashMap<[i64; 3], Vec<usize>> = HashMap::new();
    for (i, e) in edges.iter().enumerate() {
        at.entry(key(e.a)).or_default().push(i);
        at.entry(key(e.b)).or_default().push(i);
    }
    let dir = |a: [f32; 3], b: [f32; 3]| {
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt().max(1e-12);
        [d[0] / l, d[1] / l, d[2] / l]
    };
    // the pieces that go on from the end `to` of piece `i`, each with where it leads and how straight on it goes
    let onward = |i: usize, from: [f32; 3], to: [f32; 3]| -> Vec<(usize, [f32; 3], f32)> {
        let d0 = dir(from, to);
        at.get(&key(to)).map_or(Vec::new(), |v| {
            v.iter().copied().filter(|j| *j != i).filter_map(|j| {
                let e = edges[j];
                let far = if key(e.a) == key(to) { e.b } else { e.a };
                (key(far) != key(to)).then(|| { let d1 = dir(to, far); (j, far, d0[0] * d1[0] + d0[1] * d1[1] + d0[2] * d1[2]) })
            }).collect()
        })
    };
    // a straight edge is followed for as long as it goes dead straight on, through any junction; a curve in
    // short pieces for as long as it keeps bending gently and nothing else joins it. The two are not mixed:
    // a straight edge that runs smoothly into a rounded corner ends where the rounding begins
    const STRAIGHT: f32 = 0.9995;
    let straight = onward(k, start.a, start.b).iter().chain(onward(k, start.b, start.a).iter()).any(|n| n.2 > STRAIGHT);
    let walk = |mut i: usize, mut from: [f32; 3], mut to: [f32; 3]| -> (Vec<[f32; 3]>, bool) {
        let begin = key(from);
        let mut pts = Vec::new();
        loop {
            pts.push(to);
            if key(to) == begin {
                return (pts, true);
            }
            let ways = onward(i, from, to);
            let next = if straight {
                ways.iter().copied().filter(|n| n.2 > STRAIGHT).max_by(|a, b| a.2.total_cmp(&b.2))
            } else {
                // (the pieces of a curve are much of a length: a long straight edge that a curve runs into is not part of it)
                let long = |a: [f32; 3], b: [f32; 3]| ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
                let here = long(from, to);
                (ways.len() == 1).then(|| ways[0]).filter(|n| n.2 >= 0.82 && n.2 <= STRAIGHT).filter(|n| { let there = long(to, n.1); there < here * 2.5 && here < there * 2.5 })
            };
            let Some((next, far, _)) = next.filter(|_| pts.len() <= edges.len()) else { return (pts, false) };
            (i, from, to) = (next, to, far);
        }
    };
    let (forward, closed) = walk(k, start.a, start.b);
    if closed {
        // (it came back to where it began: the last point is the first again)
        let mut ring = vec![start.a];
        ring.extend(forward.iter().take(forward.len() - 1));
        return (ring, true);
    }
    let (back, _) = walk(k, start.b, start.a);
    let mut run: Vec<[f32; 3]> = back.into_iter().rev().collect();
    run.extend(forward);
    (run, false)
}

/// The point that stands for an edge: the middle of a closed ring (the centre of a hole's
/// rim), or the point half way along an open one.
pub fn edge_point(run: &[[f32; 3]], closed: bool) -> Option<[f64; 3]> {
    let f = |p: [f32; 3]| [p[0] as f64, p[1] as f64, p[2] as f64];
    if run.is_empty() {
        return None;
    }
    if closed {
        let n = run.len() as f64;
        return Some([0, 1, 2].map(|k| run.iter().map(|p| p[k] as f64).sum::<f64>() / n));
    }
    let len = |a: [f64; 3], b: [f64; 3]| ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
    let total: f64 = run.windows(2).map(|w| len(f(w[0]), f(w[1]))).sum();
    let mut left = total / 2.0;
    for w in run.windows(2) {
        let (a, b) = (f(w[0]), f(w[1]));
        let l = len(a, b);
        if l >= left && l > 0.0 {
            let t = left / l;
            return Some([0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t));
        }
        left -= l;
    }
    Some(f(run[run.len() - 1]))
}

impl Mesh {
    /// The edges where the surface turns by more than `degrees`, and the rims.
    /// The edges between the small flat pieces of a curved surface are left out.
    pub fn feature_edges(&self, degrees: f32) -> Vec<Edge> {
        use std::collections::HashMap;
        type Key = [i64; 3];
        let key = |p: [f32; 3]| -> Key { [(p[0] as f64 * 1e4).round() as i64, (p[1] as f64 * 1e4).round() as i64, (p[2] as f64 * 1e4).round() as i64] };
        // per edge: its ends, and the normals of the faces that share it
        let mut edges: HashMap<(Key, Key), ([f32; 3], [f32; 3], Vec<[f32; 3]>)> = HashMap::new();
        for t in &self.tris {
            let (u, v) = ([t[1][0] - t[0][0], t[1][1] - t[0][1], t[1][2] - t[0][2]], [t[2][0] - t[0][0], t[2][1] - t[0][1], t[2][2] - t[0][2]]);
            let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
            let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
            if len < 1e-12 {
                continue;
            }
            let n = [n[0] / len, n[1] / len, n[2] / len];
            for k in 0..3 {
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let (ka, kb) = (key(a), key(b));
                if ka == kb {
                    continue;
                }
                let id = if ka < kb { (ka, kb) } else { (kb, ka) };
                edges.entry(id).or_insert_with(|| (a, b, Vec::new())).2.push(n);
            }
        }
        let limit = degrees.to_radians().cos();
        let mut out: Vec<Edge> = edges
            .into_values()
            .filter_map(|(a, b, n)| match n.as_slice() {
                [one] => Some(Edge { a, b, n: [*one, *one] }),
                [p, q] => (p[0] * q[0] + p[1] * q[1] + p[2] * q[2] < limit).then_some(Edge { a, b, n: [*p, *q] }),
                // three or more faces on one edge: a seam, always shown
                [p, q, ..] => Some(Edge { a, b, n: [*p, *q] }),
                [] => None,
            })
            .collect();
        // a steady order, so the picture does not flicker from frame to frame
        out.sort_by(|p, q| p.a.partial_cmp(&q.a).unwrap_or(std::cmp::Ordering::Equal).then(p.b.partial_cmp(&q.b).unwrap_or(std::cmp::Ordering::Equal)));
        out
    }
}

/// The highest point of a model over each cell of a grid.
pub struct HeightMap {
    pub origin: [f64; 2],
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    /// Row-major; `floor` where the model is not above the cell.
    pub z: Vec<f32>,
    pub floor: f32,
}

impl HeightMap {
    /// About `resolution` cells along the longer side, with `margin` of empty
    /// floor all round.
    pub fn new(mesh: &Mesh, resolution: usize, margin: f64) -> Option<HeightMap> {
        let (lo, hi) = mesh.bounds()?;
        let span = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-6) + 2.0 * margin;
        let cell = span / resolution.clamp(16, 4000) as f64;
        let origin = [lo[0] - margin, lo[1] - margin];
        let nx = ((hi[0] - lo[0] + 2.0 * margin) / cell).ceil() as usize + 1;
        let ny = ((hi[1] - lo[1] + 2.0 * margin) / cell).ceil() as usize + 1;
        Some(Self::on_grid(mesh, origin, cell, nx, ny))
    }

    /// The model's heights on a grid given outright: for laying the model
    /// against something else kept on that same grid, cell for cell.
    pub fn on_grid(mesh: &Mesh, origin: [f64; 2], cell: f64, nx: usize, ny: usize) -> HeightMap {
        let floor = mesh.bounds().map_or(0.0, |(lo, _)| lo[2]) as f32;
        let mut z = vec![f32::NEG_INFINITY; nx * ny];
        for t in &mesh.tris {
            let p = t.map(|v| [(v[0] as f64 - origin[0]) / cell, (v[1] as f64 - origin[1]) / cell, v[2] as f64]);
            let (min_x, max_x) = (p[0][0].min(p[1][0]).min(p[2][0]), p[0][0].max(p[1][0]).max(p[2][0]));
            let (min_y, max_y) = (p[0][1].min(p[1][1]).min(p[2][1]), p[0][1].max(p[1][1]).max(p[2][1]));
            let den = (p[1][1] - p[2][1]) * (p[0][0] - p[2][0]) + (p[2][0] - p[1][0]) * (p[0][1] - p[2][1]);
            if den.abs() < 1e-12 {
                continue; // edge-on from above
            }
            let (i0, i1) = ((min_x - 0.5).ceil().max(0.0) as usize, ((max_x - 0.5).floor() as isize).min(nx as isize - 1));
            let (j0, j1) = ((min_y - 0.5).ceil().max(0.0) as usize, ((max_y - 0.5).floor() as isize).min(ny as isize - 1));
            for j in j0 as isize..=j1 {
                let y = j as f64 + 0.5;
                for i in i0 as isize..=i1 {
                    let x = i as f64 + 0.5;
                    let a = ((p[1][1] - p[2][1]) * (x - p[2][0]) + (p[2][0] - p[1][0]) * (y - p[2][1])) / den;
                    let b = ((p[2][1] - p[0][1]) * (x - p[2][0]) + (p[0][0] - p[2][0]) * (y - p[2][1])) / den;
                    let c = 1.0 - a - b;
                    if a < -1e-9 || b < -1e-9 || c < -1e-9 {
                        continue;
                    }
                    let h = (a * p[0][2] + b * p[1][2] + c * p[2][2]) as f32;
                    let k = j as usize * nx + i as usize;
                    if h > z[k] {
                        z[k] = h;
                    }
                }
            }
        }
        HeightMap { origin, cell, nx, ny, z, floor }
    }

    /// Whether the model is over this cell at all.
    pub fn covered(&self, i: usize, j: usize) -> bool {
        self.z[j * self.nx + i] > f32::NEG_INFINITY
    }

    pub fn height(&self, i: usize, j: usize) -> f32 {
        let v = self.z[j * self.nx + i];
        if v > f32::NEG_INFINITY { v } else { self.floor }
    }

    /// How low the tip of a tool of radius `r` can sit at (x, y) without
    /// cutting into the model: the tool is lowered until it touches. A ball
    /// end rests on its sphere, anything else on its flat.
    pub fn drop(&self, x: f64, y: f64, r: f64, ball: bool) -> f64 {
        self.drop_cutter(x, y, &Cutter { radius: r, corner: if ball { r } else { 0.0 }, taper: 0.0 })
    }

    /// The same for a cutter of any of the shapes [`Cutter`] describes.
    pub fn drop_cutter(&self, x: f64, y: f64, tool: &Cutter) -> f64 {
        // each cell is taken as a small disc, not a point, so the answer never cuts in
        let pad = self.cell * 0.7072;
        let r = tool.radius;
        let reach = ((r + pad) / self.cell).ceil() as isize;
        let (ci, cj) = (((x - self.origin[0]) / self.cell).floor() as isize, ((y - self.origin[1]) / self.cell).floor() as isize);
        let mut best = self.floor as f64;
        for j in (cj - reach).max(0)..=(cj + reach).min(self.ny as isize - 1) {
            let dy = self.origin[1] + (j as f64 + 0.5) * self.cell - y;
            for i in (ci - reach).max(0)..=(ci + reach).min(self.nx as isize - 1) {
                let h = self.z[j as usize * self.nx + i as usize];
                if h == f32::NEG_INFINITY {
                    continue;
                }
                let dx = self.origin[0] + (i as f64 + 0.5) * self.cell - x;
                let d = ((dx * dx + dy * dy).sqrt() - pad).max(0.0);
                if d > r {
                    continue;
                }
                let tip = h as f64 - tool.lift(d);
                if tip > best {
                    best = tip;
                }
            }
        }
        best
    }

    /// For every cell, how low the tip of the cutter can sit over its middle.
    pub fn tool_surface(&self, tool: &Cutter) -> Vec<f32> {
        let mut out = Vec::with_capacity(self.nx * self.ny);
        for j in 0..self.ny {
            for i in 0..self.nx {
                out.push(self.drop_cutter(self.origin[0] + (i as f64 + 0.5) * self.cell, self.origin[1] + (j as f64 + 0.5) * self.cell, tool) as f32);
            }
        }
        out
    }
}

/// The cutting end of a tool, as far as following a surface goes: how far
/// each point of its underside is above its tip.
///
/// - `corner` 0 is a flat end mill; equal to `radius`, a ball; in between, a
///   bull-nose with that radius on its corner.
/// - `taper` above 0 is a tapered ball: a ball of radius `corner` at the tip,
///   then sides leaning out at that angle (radians from the axis) as far as `radius`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cutter {
    /// How far from the axis the cutter reaches.
    pub radius: f64,
    pub corner: f64,
    pub taper: f64,
}

impl Cutter {
    /// Height of the underside above the tip, at a distance `d` from the axis.
    pub fn lift(&self, d: f64) -> f64 {
        if self.taper > 1e-6 {
            let (tip, a) = (self.corner.max(1e-6), self.taper.min(1.4));
            let tangent = tip * a.cos();
            if d <= tangent {
                tip - (tip * tip - d * d).max(0.0).sqrt()
            } else {
                tip * (1.0 - a.sin()) + (d - tangent) / a.tan()
            }
        } else {
            let c = self.corner.clamp(0.0, self.radius);
            let flat = self.radius - c;
            if d <= flat || c < 1e-9 {
                0.0
            } else {
                let e = (d - flat).min(c);
                c - (c * c - e * e).max(0.0).sqrt()
            }
        }
    }
}

/// Read a model by its file extension (lower case, no dot).
pub fn load(ext: &str, bytes: &[u8]) -> Result<Mesh, String> {
    let mesh = match ext {
        "stl" => stl(bytes)?,
        "obj" => obj(&String::from_utf8_lossy(bytes))?,
        other => return Err(format!("Files ending in .{} are not a 3D model format BiCAM reads", other)),
    };
    if mesh.tris.is_empty() {
        return Err("The model has no triangles".into());
    }
    if mesh.tris.iter().flatten().flatten().any(|v| !v.is_finite()) {
        return Err("The model has broken coordinates".into());
    }
    if mesh.tris.iter().flatten().flatten().any(|v| v.abs() as f64 > super::FURTHEST) {
        return Err("The model reaches over 100 m from its origin, which is out of all reason: the file is damaged, or in the wrong unit".into());
    }
    Ok(mesh)
}

pub fn stl(bytes: &[u8]) -> Result<Mesh, String> {
    // binary: an 80 byte header, a count, then 50 bytes a triangle
    if bytes.len() >= 84 {
        let n = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        if n > 0 && bytes.len() == 84 + n * 50 {
            let mut tris = Vec::with_capacity(n);
            for k in 0..n {
                let at = 84 + k * 50 + 12; // past the normal
                let f = |i: usize| f32::from_le_bytes([bytes[at + i * 4], bytes[at + i * 4 + 1], bytes[at + i * 4 + 2], bytes[at + i * 4 + 3]]);
                tris.push([[f(0), f(1), f(2)], [f(3), f(4), f(5)], [f(6), f(7), f(8)]]);
            }
            return Ok(Mesh { tris, face: Vec::new() });
        }
    }
    let text = String::from_utf8_lossy(bytes);
    if !text.trim_start().starts_with("solid") {
        return Err("This is not an STL file".into());
    }
    let mut verts: Vec<[f32; 3]> = Vec::new();
    for line in text.lines() {
        let mut w = line.split_whitespace();
        if w.next() == Some("vertex") {
            let v: Vec<f32> = w.filter_map(|t| t.parse().ok()).collect();
            if v.len() == 3 {
                verts.push([v[0], v[1], v[2]]);
            }
        }
    }
    Ok(Mesh { tris: verts.chunks_exact(3).map(|c| [c[0], c[1], c[2]]).collect(), face: Vec::new() })
}

pub fn obj(text: &str) -> Result<Mesh, String> {
    let mut verts: Vec<[f32; 3]> = Vec::new();
    let mut tris = Vec::new();
    for line in text.lines() {
        let mut w = line.split_whitespace();
        match w.next() {
            Some("v") => {
                let v: Vec<f32> = w.filter_map(|t| t.parse().ok()).collect();
                if v.len() >= 3 {
                    verts.push([v[0], v[1], v[2]]);
                }
            }
            Some("f") => {
                // "7", "7/1", "7//3", or counted back from the end with a minus
                let idx: Vec<usize> = w
                    .filter_map(|t| t.split('/').next().and_then(|n| n.parse::<i64>().ok()))
                    .filter_map(|n| if n > 0 { Some(n as usize - 1) } else { verts.len().checked_sub((-n) as usize) })
                    .filter(|i| *i < verts.len())
                    .collect();
                for k in 1..idx.len().saturating_sub(1) {
                    tris.push([verts[idx[0]], verts[idx[k]], verts[idx[k + 1]]]);
                }
            }
            _ => {}
        }
    }
    if verts.is_empty() {
        return Err("This is not an OBJ file (no vertices)".into());
    }
    Ok(Mesh { tris, face: Vec::new() })
}

/// Put the holes traced from a model exactly where the model says its round
/// features are: tracing finds them to a fraction of a millimetre, the
/// model's own circles (centre, diameter) are exact.
pub fn snap_holes(g: &mut Geometry, circles: &[([f64; 2], f64)]) {
    for h in &mut g.holes {
        let near = circles.iter().filter(|c| (c.0[0] - h.at[0]).hypot(c.0[1] - h.at[1]) < 0.25 && (c.1 - h.diameter).abs() < 0.4).min_by(|a, b| (a.1 - h.diameter).abs().total_cmp(&(b.1 - h.diameter).abs()));
        if let Some(c) = near {
            h.at = c.0;
            h.diameter = c.1;
        }
    }
}

/// The drawing a model makes seen from above: its outline, the outlines of
/// any holes through it, and those of them that are round as holes to drill.
pub fn geometry(mesh: Mesh) -> Geometry {
    let mut g = Geometry::default();
    // a fine map of where the model is, then how much of each coarse cell it
    // covers: the outline is where that passes one half, placed within the cell
    const FINE: usize = 3;
    if let Some(fine) = HeightMap::new(&mesh, 480 * FINE, 0.0) {
        let (nx, ny) = (fine.nx / FINE + 5, fine.ny / FINE + 5);
        let cell = fine.cell * FINE as f64;
        // (half a fine cell back: the cells counted for a grid point sit that much before it)
        let origin = [fine.origin[0] - 2.0 * cell - 0.5 * fine.cell, fine.origin[1] - 2.0 * cell - 0.5 * fine.cell];
        // coverage is counted on the corners of the coarse grid, each from the fine cells round it
        let mut d = vec![0.5f32; nx * ny];
        for j in 0..ny {
            for i in 0..nx {
                // fine cells whose centres lie within half a coarse cell of this grid point
                let (fi, fj) = ((i as isize - 2) * FINE as isize, (j as isize - 2) * FINE as isize);
                let half = FINE as isize / 2;
                let (mut inside, mut all) = (0, 0);
                for b in fj - half - 1..fj + half {
                    for a in fi - half - 1..fi + half {
                        all += 1;
                        if a >= 0 && b >= 0 && (a as usize) < fine.nx && (b as usize) < fine.ny && fine.covered(a as usize, b as usize) {
                            inside += 1;
                        }
                    }
                }
                d[j * nx + i] = (0.5 - inside as f32 / all as f32) * cell as f32;
            }
        }
        let field = Field { origin, cell, nx, ny, d };
        let slack = fine.cell * 2.5;
        for c in field.contours(0.0) {
            if !c.closed || c.pts.len() < 3 {
                continue;
            }
            // round? every point the same distance from the middle
            let n = c.pts.len() as f64;
            // the middle of the area, which uneven spacing of the points does not pull about
            let (mut a2, mut mx, mut my) = (0.0, 0.0, 0.0);
            for k in 0..c.pts.len() {
                let (p, q) = (c.pts[k], c.pts[(k + 1) % c.pts.len()]);
                let cross = p[0] * q[1] - q[0] * p[1];
                a2 += cross;
                mx += (p[0] + q[0]) * cross;
                my += (p[1] + q[1]) * cross;
            }
            if a2.abs() < 1e-12 {
                continue;
            }
            let mid = [mx / (3.0 * a2), my / (3.0 * a2)];
            let radii: Vec<f64> = c.pts.iter().map(|p| ((p[0] - mid[0]).powi(2) + (p[1] - mid[1]).powi(2)).sqrt()).collect();
            let r = radii.iter().sum::<f64>() / n;
            let off = radii.iter().map(|v| (v - r).abs()).fold(0.0, f64::max);
            if c.pts.len() >= 8 && off < slack.max(r * 0.03) {
                g.holes.push(Hole { at: mid, diameter: 2.0 * r, chain: Some(g.chains.len()) });
            }
            g.chains.push(Chain { pts: super::simplify(&c.pts, true, fine.cell * 0.5), closed: true });
        }
        g.notes.push(format!("Outlines are traced from the model seen from above, to about {:.2} mm", fine.cell));
    }
    // the largest outline is the part itself, not a hole in it
    if let Some(big) = (0..g.chains.len()).max_by(|a, b| g.chains[*a].area().abs().total_cmp(&g.chains[*b].area().abs())) {
        g.holes.retain(|h| h.chain != Some(big));
    }
    g.model = Some(mesh);
    g
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    #[test]
    fn an_edge_is_found_whole_and_a_rim_as_a_ring() {
        let e = |a: [f32; 3], b: [f32; 3]| Edge { a, b, n: [[0.0, 0.0, 1.0]; 2] };
        // a straight edge in three pieces, with a square corner at its far end
        let mut edges = vec![e([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]), e([2.0, 0.0, 0.0], [1.0, 0.0, 0.0]), e([2.0, 0.0, 0.0], [3.0, 0.0, 0.0]), e([3.0, 0.0, 0.0], [3.0, 5.0, 0.0])];
        let (run, closed) = edge_run(&edges, 1);
        assert!(!closed && run.len() == 4, "{:?}", run);
        let mid = edge_point(&run, closed).unwrap();
        assert!((mid[0] - 1.5).abs() < 1e-6 && mid[1].abs() < 1e-6, "{:?}", mid);
        // the rim of a hole, 24 pieces round (10, 10): its point is its centre
        let n = 24;
        let at = |k: usize| { let a = std::f32::consts::TAU * k as f32 / n as f32; [10.0 + 4.0 * a.cos(), 10.0 + 4.0 * a.sin(), 2.0] };
        let first = edges.len();
        for k in 0..n {
            edges.push(e(at(k), at((k + 1) % n)));
        }
        let (ring, closed) = edge_run(&edges, first + 7);
        assert!(closed && ring.len() == n, "{} {}", closed, ring.len());
        let c = edge_point(&ring, closed).unwrap();
        assert!((c[0] - 10.0).abs() < 1e-4 && (c[1] - 10.0).abs() < 1e-4 && (c[2] - 2.0).abs() < 1e-6, "{:?}", c);
    }

    /// A block with a round hole straight through it and a dome on top, as an ASCII STL.
    #[test]
    fn a_models_faces_can_be_picked_and_outlined() {
        // ---- a STEP file gives its own faces: a cube has six
        let cube = crate::cam::step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        assert_eq!(cube.face.len(), cube.tris.len());
        let mut ids = cube.face.clone();
        ids.sort_unstable();
        ids.dedup();
        // (the sample is a block with a step and a round cut: seven flat faces and a curved one)
        assert!(ids.len() >= 6 && ids.len() <= 10, "{}", ids.len());
        let (lo, hi) = cube.bounds().unwrap();
        let (lo, hi) = (lo.map(|v| v as f32), hi.map(|v| v as f32));
        // looking straight down at its middle, the triangle on top is the one picked
        let mid = [lo[0] + 0.12 * (hi[0] - lo[0]), lo[1] + 0.17 * (hi[1] - lo[1])];
        let down = |p: [f32; 3]| [p[0], p[1]];
        let top = cube.pick(mid, [0.0, 0.0, 1.0], down).expect("a triangle under the middle");
        assert!(cube.tris[top].iter().all(|p| (p[2] - hi[2]).abs() < 1e-4));
        // its face is the whole top: level, at the block's height, with a square outline
        let face = cube.face_tris(top);
        assert!(face.len() >= 2 && face.iter().all(|k| cube.face[*k] == cube.face[top]));
        assert!((cube.level_of(&face).unwrap() - hi[2] as f64).abs() < 1e-4);
        let loops = cube.outline_of(&face);
        assert!(!loops.is_empty());
        let (xs, ys): (Vec<f32>, Vec<f32>) = loops.iter().flatten().map(|p| (p[0], p[1])).unzip();
        let span = |v: &[f32]| v.iter().copied().fold(f32::MIN, f32::max) - v.iter().copied().fold(f32::MAX, f32::min);
        // (the sample has a step cut from one edge, so its top is a little smaller than the block: 22.86 of 25.4 mm each way)
        assert!((span(&xs) - 22.86).abs() < 1e-3 && (span(&ys) - 22.86).abs() < 1e-3, "{} {}", span(&xs), span(&ys));
        // from underneath it is the bottom that is picked, and from the side a wall, which is not level
        let under = cube.pick(mid, [0.0, 0.0, -1.0], down).unwrap();
        assert!(cube.tris[under].iter().all(|p| (p[2] - lo[2]).abs() < 1e-4));
        let side = cube.pick([lo[0] + 0.12 * (hi[0] - lo[0]), lo[2] + 0.5 * (hi[2] - lo[2])], [0.0, -1.0, 0.0], |p| [p[0], p[2]]).unwrap();
        assert!(cube.level_of(&cube.face_tris(side)).is_none());
        // a place off the model picks nothing
        assert!(cube.pick([hi[0] + 5.0, hi[1] + 5.0], [0.0, 0.0, 1.0], down).is_none());
        // turned or moved, a triangle keeps its face; repaired, the tags stay in step
        let mut moved = cube.transformed([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [5.0, 0.0, 0.0]);
        assert_eq!(moved.face, cube.face);
        moved.repair();
        assert_eq!(moved.face.len(), moved.tris.len());

        // ---- a model that is only triangles: faces are found by how the surface turns
        let block = load("stl", block_stl().as_bytes()).unwrap();
        assert!(block.face.is_empty());
        // the top of the plate, away from the pyramid and the hole
        let on_top = block.pick([50.0, 8.0], [0.0, 0.0, 1.0], down).unwrap();
        let top = block.face_tris(on_top);
        assert_eq!(block.level_of(&top), Some(10.0));
        // its edge is the plate's rectangle and the hole through it (the pyramid stands on it, joined by no edge)
        let loops = block.outline_of(&top);
        assert!(loops.len() >= 2, "{}", loops.len());
        let widest = loops.iter().map(|l| { let x: Vec<f32> = l.iter().map(|p| p[0]).collect(); span(&x) }).fold(0.0, f32::max);
        assert!((widest - 60.0).abs() < 1e-3);
        assert!(loops.iter().any(|l| { let x: Vec<f32> = l.iter().map(|p| p[0]).collect(); (span(&x) - 10.0).abs() < 0.1 }));
        // a side of the pyramid is a face of its own: one triangle, sloping
        let slope = block.pick([12.0, 16.0], [0.0, 0.0, 1.0], down).unwrap();
        let face = block.face_tris(slope);
        assert!(face.len() == 1 && block.level_of(&face).is_none(), "{}", face.len());
    }

    pub(crate) fn block_stl() -> String {
        let mut s = String::from("solid block\n");
        let mut tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| {
            s.push_str("facet normal 0 0 0\nouter loop\n");
            for p in [a, b, c] {
                s.push_str(&format!("vertex {} {} {}\n", p[0], p[1], p[2]));
            }
            s.push_str("endloop\nendfacet\n");
        };
        // top at z = 10 as a fan of quads between the hole's edge and the rectangle's
        let (w, h, r, n) = (60.0, 40.0, 5.0, 64);
        let edge = |a: f64| {
            // where a ray from the middle at this angle leaves the rectangle
            let (c, s) = (a.cos(), a.sin());
            let t = (w / 2.0 / c.abs().max(1e-9)).min(h / 2.0 / s.abs().max(1e-9));
            [30.0 + t * c, 20.0 + t * s]
        };
        for k in 0..n {
            let (a0, a1) = (k as f64 / n as f64 * std::f64::consts::TAU, (k + 1) as f64 / n as f64 * std::f64::consts::TAU);
            let (i0, i1) = ([30.0 + r * a0.cos(), 20.0 + r * a0.sin()], [30.0 + r * a1.cos(), 20.0 + r * a1.sin()]);
            let (o0, o1) = (edge(a0), edge(a1));
            for z in [10.0, 0.0] {
                tri([i0[0], i0[1], z], [o0[0], o0[1], z], [o1[0], o1[1], z]);
                tri([i0[0], i0[1], z], [o1[0], o1[1], z], [i1[0], i1[1], z]);
            }
        }
        // a pyramid standing on the top, off to one side: something for a 3D pass to climb
        let (px, py, half, tip) = (12.0, 20.0, 6.0, 16.0);
        let base = [[px - half, py - half], [px + half, py - half], [px + half, py + half], [px - half, py + half]];
        for k in 0..4 {
            let (a, b) = (base[k], base[(k + 1) % 4]);
            tri([a[0], a[1], 10.0], [b[0], b[1], 10.0], [px, py, tip]);
        }
        s.push_str("endsolid block\n");
        s
    }

    #[test]
    fn stl_text_and_binary_agree() {
        let text = block_stl();
        let a = load("stl", text.as_bytes()).unwrap();
        // the same triangles written the binary way
        let mut bin = vec![0u8; 80];
        bin.extend((a.tris.len() as u32).to_le_bytes());
        for t in &a.tris {
            bin.extend([0u8; 12]);
            for p in t {
                for v in p {
                    bin.extend(v.to_le_bytes());
                }
            }
            bin.extend([0u8; 2]);
        }
        let b = load("stl", &bin).unwrap();
        assert_eq!(a, b);
        let (lo, hi) = a.bounds().unwrap();
        for a in 0..3 {
            assert!(lo[a].abs() < 1e-6 && (hi[a] - [60.0, 40.0, 16.0][a]).abs() < 1e-6);
        }
        assert!(load("stl", b"hello").is_err());
    }

    #[test]
    fn creases_are_edges_and_smooth_surfaces_are_not() {
        // a cube: 12 edges, the diagonals across its faces are not edges
        let v = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0f32]];
        let quads = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let mut cube = Mesh::default();
        for q in quads {
            cube.tris.push([v[q[0]], v[q[1]], v[q[2]]]);
            cube.tris.push([v[q[0]], v[q[2]], v[q[3]]]);
        }
        assert_eq!(cube.feature_edges(25.0).len(), 12);
        // one loose square: its four sides are rims, its diagonal is not an edge
        let sheet = Mesh { tris: cube.tris[..2].to_vec(), face: Vec::new() };
        assert_eq!(sheet.feature_edges(25.0).len(), 4);
    }

    #[test]
    fn a_damaged_model_is_repaired() {
        let v = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 1.0], [1.0, 1.0, 1.0], [0.0, 1.0, 1.0f32]];
        let quads = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]];
        let mut cube = Mesh::default();
        for q in quads {
            cube.tris.push([v[q[0]], v[q[1]], v[q[2]]]);
            cube.tris.push([v[q[0]], v[q[2]], v[q[3]]]);
        }
        let volume = |m: &Mesh| -> f64 {
            m.tris.iter().map(|t| {
                let p = t.map(|v| v.map(|x| x as f64));
                (p[0][0] * (p[1][1] * p[2][2] - p[1][2] * p[2][1]) - p[0][1] * (p[1][0] * p[2][2] - p[1][2] * p[2][0]) + p[0][2] * (p[1][0] * p[2][1] - p[1][1] * p[2][0])) / 6.0
            }).sum()
        };
        // a sound cube needs nothing done
        let mut sound = cube.clone();
        assert_eq!(sound.repair(), Repair { removed: 0, flipped: 0, open_edges: 0, parts: 1 });
        assert!((volume(&sound) - 1.0).abs() < 1e-9);
        // two triangles turned over, one written twice, one with no area
        let mut bad = cube.clone();
        bad.tris[3].swap(1, 2);
        bad.tris[8].swap(1, 2);
        bad.tris.push(cube.tris[5]);
        bad.tris.push([v[0], v[1], v[1]]);
        let r = bad.repair();
        assert_eq!(r, Repair { removed: 2, flipped: 2, open_edges: 0, parts: 1 });
        assert!((volume(&bad) - 1.0).abs() < 1e-9);
        assert_eq!(r.notes().len(), 1);
        // the whole thing inside out
        let mut inside_out = cube.clone();
        for t in &mut inside_out.tris {
            t.swap(1, 2);
        }
        assert_eq!(inside_out.repair().flipped, 12);
        assert!((volume(&inside_out) - 1.0).abs() < 1e-9);
        // a face missing: the gap is counted
        let mut open = Mesh { tris: cube.tris[2..].to_vec(), face: Vec::new() };
        let r = open.repair();
        assert_eq!((r.open_edges, r.parts), (4, 1));
        assert!(r.notes().iter().any(|n| n.contains("not a closed skin")));
    }

    #[test]
    fn cutter_shapes() {
        let flat = Cutter { radius: 5.0, corner: 0.0, taper: 0.0 };
        let ball = Cutter { radius: 5.0, corner: 5.0, taper: 0.0 };
        let bull = Cutter { radius: 5.0, corner: 1.0, taper: 0.0 };
        assert_eq!((flat.lift(0.0), flat.lift(5.0)), (0.0, 0.0));
        assert!((ball.lift(5.0) - 5.0).abs() < 1e-9 && (ball.lift(3.0) - 1.0).abs() < 1e-9);
        // flat across the middle, rounding up over the last millimetre
        assert_eq!((bull.lift(0.0), bull.lift(4.0)), (0.0, 0.0));
        assert!((bull.lift(5.0) - 1.0).abs() < 1e-9 && bull.lift(4.5) > 0.0 && bull.lift(4.5) < 0.2);
        // a 1 mm ball on a 10 degree taper: the ball, then a straight side
        let taper = Cutter { radius: 4.0, corner: 1.0, taper: 10f64.to_radians() };
        assert!(taper.lift(0.0).abs() < 1e-12 && taper.lift(0.5) < 0.14);
        let (a, b) = (taper.lift(2.0), taper.lift(3.0));
        assert!((b - a - 1.0 / 10f64.to_radians().tan()).abs() < 1e-9);
        // on a flat top every shape sits on the top; beside a wall the rounder ones sit lower
        let mesh = load("stl", block_stl().as_bytes()).unwrap();
        let hm = HeightMap::new(&mesh, 300, 8.0).unwrap();
        for t in [flat, ball, bull] {
            assert!((hm.drop_cutter(48.0, 30.0, &t) - 10.0).abs() < 1e-6);
        }
        let beside = |t: &Cutter| hm.drop_cutter(-4.0, 20.0, t);
        assert!(beside(&flat) > beside(&bull) && beside(&bull) > beside(&ball), "{} {} {}", beside(&flat), beside(&bull), beside(&ball));
    }

    #[test]
    fn obj_faces() {
        let m = load("obj", b"v 0 0 0\nv 10 0 0\nv 10 10 0\nv 0 10 0\nf 1/1 2/2 3/3 4/4\nf -4 -3 -2\n").unwrap();
        assert_eq!(m.tris.len(), 3);
        assert!(load("obj", b"nothing").is_err());
    }

    #[test]
    fn a_model_gives_its_outline_and_holes() {
        let g = geometry(load("stl", block_stl().as_bytes()).unwrap());
        assert!(g.model.is_some());
        // the block's outline and the hole through it
        assert_eq!(g.chains.len(), 2, "{:?}", g.chains.iter().map(|c| c.area()).collect::<Vec<_>>());
        let big = g.chains.iter().map(|c| c.area().abs()).fold(0.0, f64::max);
        assert!((big - 2400.0).abs() < 12.0, "{big}");
        assert_eq!(g.holes.len(), 1);
        assert!((g.holes[0].diameter - 10.0).abs() < 0.15, "{}", g.holes[0].diameter);
        assert!((g.holes[0].at[0] - 30.0).abs() < 0.05 && (g.holes[0].at[1] - 20.0).abs() < 0.05, "{:?}", g.holes[0].at);
    }

    #[test]
    fn a_tool_is_lowered_until_it_touches() {
        let mesh = load("stl", block_stl().as_bytes()).unwrap();
        let hm = HeightMap::new(&mesh, 300, 8.0).unwrap();
        // on the flat top, well away from everything
        assert!((hm.drop(48.0, 30.0, 3.0, true) - 10.0).abs() < 1e-6);
        // off the part altogether: down to the floor
        assert!((hm.drop(-6.0, -6.0, 3.0, true) - 0.0).abs() < 1e-6);
        // over the tip of the pyramid a ball rests on the point
        let tip = hm.drop(12.0, 20.0, 3.0, true);
        assert!(tip > 15.5 && tip <= 16.0, "{tip}");
        // beside the block a flat tool that overhangs the edge stays on top; a ball can dip a little
        assert!((hm.drop(-2.0, 20.0, 3.0, false) - 10.0).abs() < 1e-6);
        let ball = hm.drop(-2.0, 20.0, 3.0, true);
        assert!(ball < 10.0 && ball > 8.0, "{ball}");
    }
}

#[cfg(test)]
mod sample_tests {
    use super::*;

    /// The sample block has a rounded corner between straight edges: each is an edge of its own.
    #[test]
    fn straight_edges_and_a_rounded_corner_are_kept_apart() {
        let mesh = super::super::step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let edges = mesh.feature_edges(28.0);
        let ends = |run: &[[f32; 3]]| (run[0], run[run.len() - 1]);
        let near = |a: [f32; 3], b: [f32; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-3);
        // the long top edge at the back: from the corner to where the rounding begins, and no further
        let k = edges.iter().position(|e| (near(e.a, [22.86, 25.4, 25.4]) && near(e.b, [0.0, 25.4, 25.4])) || (near(e.b, [22.86, 25.4, 25.4]) && near(e.a, [0.0, 25.4, 25.4]))).unwrap();
        let (run, closed) = edge_run(&edges, k);
        let (a, b) = ends(&run);
        assert!(!closed && ((near(a, [0.0, 25.4, 25.4]) && near(b, [22.86, 25.4, 25.4])) || (near(b, [0.0, 25.4, 25.4]) && near(a, [22.86, 25.4, 25.4]))), "{:?} {:?}", a, b);
        let mid = edge_point(&run, closed).unwrap();
        assert!((mid[0] - 11.43).abs() < 1e-3, "{:?}", mid);
        // a piece of the rounding: the run stays on the rounding, between Z 22.86 and 25.4
        let k = edges.iter().position(|e| near(e.a, [23.033337, 25.4, 25.39408]) || near(e.b, [23.033337, 25.4, 25.39408])).unwrap();
        let (run, _) = edge_run(&edges, k);
        assert!(run.iter().all(|p| p[2] > 22.8 && p[0] > 22.8), "{:?}", ends(&run));
        // an edge the file gives in many pieces, some of them twice over, comes back whole
        let k = edges.iter().position(|e| near(e.a, [7.9375, 0.0, 0.0]) && near(e.b, [9.525, 0.0, 0.0])).unwrap();
        let (run, _) = edge_run(&edges, k);
        let (a, b) = ends(&run);
        assert!((a[0] - b[0]).abs() > 25.3, "{:?} {:?}", a, b);
    }

    /// The sample model: a plate with a dome and a ramped boss.
    #[test]
    fn the_sample_model_loads_and_gives_its_outline() {
        let mesh = load("stl", include_bytes!("../../samples/dome.stl")).unwrap();
        let (lo, hi) = mesh.bounds().unwrap();
        assert!((hi[0] - lo[0] - 80.0).abs() < 1e-4 && (hi[1] - lo[1] - 50.0).abs() < 1e-4 && hi[2] > 14.0 && hi[2] < 17.0);
        let g = geometry(mesh);
        assert_eq!(g.chains.len(), 1);
        assert!(g.holes.is_empty());
        assert!((g.chains[0].area().abs() - 4000.0).abs() < 20.0, "{}", g.chains[0].area());
    }
}
