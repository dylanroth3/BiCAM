//! A small CAM system for flat (2.5D) parts: drawing geometry in, operations
//! on it, G-code out.
//!
//! Tool offsets are not worked out curve by curve. The selected shapes are
//! turned into a distance map (how far every point is from the nearest edge,
//! negative inside) and a path at a tool radius from the part is simply the
//! line on that map where the distance equals the radius. That holds for any
//! shape, with islands, without special cases; its accuracy is a small
//! fraction of the map's cell.

pub mod collide;
pub mod drawing;
pub mod dovetail;
pub mod dxf;
pub mod import;
pub mod mesh;
pub mod nest;
pub mod offsets;
pub mod order;
pub mod features;
pub mod fixture;
pub mod feeds;
pub mod machine;
pub mod subs;
pub mod text;
pub mod torch;
pub mod output;
pub mod probe;
pub mod recreate;
pub mod stations;
pub mod step;
pub mod turn;
pub mod wire;

use crate::stock::ToolKind;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

/// A run of points: a closed outline, or an open line.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct Chain {
    pub pts: Vec<[f64; 2]>,
    pub closed: bool,
}

impl Chain {
    /// Signed area: positive when the points run counter-clockwise.
    pub fn area(&self) -> f64 {
        let n = self.pts.len();
        (0..n).map(|i| self.pts[i][0] * self.pts[(i + 1) % n][1] - self.pts[(i + 1) % n][0] * self.pts[i][1]).sum::<f64>() / 2.0
    }

    pub fn bounds(&self) -> Option<([f64; 2], [f64; 2])> {
        bounds_of(self.pts.iter().copied())
    }

    /// Distance from `p` to the nearest point on the chain.
    pub fn distance(&self, p: [f64; 2]) -> f64 {
        let n = self.pts.len();
        let last = if self.closed { n } else { n.saturating_sub(1) };
        let mut best = f64::MAX;
        for i in 0..last {
            best = best.min(seg_dist2(p, self.pts[i], self.pts[(i + 1) % n]));
        }
        if n == 1 {
            best = (p[0] - self.pts[0][0]).powi(2) + (p[1] - self.pts[0][1]).powi(2);
        }
        best.sqrt()
    }
}

/// The triangles of a model that are the part a setup has alone (`Placement::only`), by their numbers in it: those
/// whose middle is inside the part's box. `None` for a setup that has the whole model.
fn part_tris(m: &mesh::Mesh, only: Option<([f64; 2], [f64; 2])>) -> Option<Vec<usize>> {
    let (lo, hi) = only?;
    let own = |x: f64, y: f64| x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1];
    Some((0..m.tris.len()).filter(|k| { let t = m.tris[*k]; own((t[0][0] + t[1][0] + t[2][0]) as f64 / 3.0, (t[0][1] + t[1][1] + t[2][1]) as f64 / 3.0) }).collect())
}

/// Those triangles of a model, as a model of their own: numbered in turn, each with its face.
fn some_tris(m: &mesh::Mesh, keep: &[usize]) -> mesh::Mesh {
    mesh::Mesh { tris: keep.iter().map(|k| m.tris[*k]).collect(), face: if m.face.len() == m.tris.len() { keep.iter().map(|k| m.face[*k]).collect() } else { Vec::new() } }
}

fn bounds_of(pts: impl Iterator<Item = [f64; 2]>) -> Option<([f64; 2], [f64; 2])> {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    let mut any = false;
    for p in pts {
        any = true;
        for a in 0..2 {
            lo[a] = lo[a].min(p[a]);
            hi[a] = hi[a].max(p[a]);
        }
    }
    any.then_some((lo, hi))
}

/// How far the closed outline `a` strays from the closed outline `b`: the furthest any point along `a` is from `b`,
/// the points taken no more than `step` apart. (One way only: `b` may go further out than `a` does.) An outline
/// whose box reaches more than four steps outside the other's is said to stray as far as that, which it does at
/// least.
fn strays(a: &[[f64; 2]], b: &[[f64; 2]], step: f64) -> f64 {
    let (Some((la, ha)), Some((lb, hb))) = (bounds_of(a.iter().copied()), bounds_of(b.iter().copied())) else { return f64::MAX };
    let outside = [lb[0] - la[0], lb[1] - la[1], ha[0] - hb[0], ha[1] - hb[1]].into_iter().fold(0.0, f64::max);
    if outside > 4.0 * step {
        return outside;
    }
    let mut far = 0.0f64;
    for i in 0..a.len() {
        let (p, q) = (a[i], a[(i + 1) % a.len()]);
        let n = (((q[0] - p[0]).hypot(q[1] - p[1]) / step.max(1e-9)).ceil() as usize).clamp(1, 10_000);
        for s in 0..n {
            let t = s as f64 / n as f64;
            let at = [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t];
            far = far.max((0..b.len()).map(|j| seg_dist2(at, b[j], b[(j + 1) % b.len()])).fold(f64::MAX, f64::min));
        }
    }
    far.sqrt()
}

fn seg_dist2(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 < 1e-18 { 0.0 } else { (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0) };
    let (ex, ey) = (p[0] - a[0] - t * dx, p[1] - a[1] - t * dy);
    ex * ex + ey * ey
}

/// A place to drill: the centre of a circle, or a point.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Hole {
    pub at: [f64; 2],
    /// 0 for a bare point.
    pub diameter: f64,
    /// The circle's outline among the chains.
    pub chain: Option<usize>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
pub struct Geometry {
    pub chains: Vec<Chain>,
    pub holes: Vec<Hole>,
    /// Things worth telling the user about the import.
    pub notes: Vec<String>,
    /// The 3D model the drawing was taken from, if it came from one.
    #[serde(default)]
    pub model: Option<mesh::Mesh>,
    /// The stock's footprint, once the part has been placed: what facing covers.
    #[serde(default)]
    pub stock_xy: Option<([f64; 2], [f64; 2])>,
    /// The stock's underside and top, once placed.
    #[serde(default)]
    pub stock_z: Option<(f64, f64)>,
    /// Where the setup's own part is, once placed, in a drawing that holds more than one (see
    /// `Placement::only`): outlines outside this box belong to other parts.
    #[serde(default)]
    pub part_xy: Option<([f64; 2], [f64; 2])>,
}

impl Geometry {
    // ---- drawing: shapes added by size and place ------------------------------------------

    /// Points round a circle, close enough together to be within 5 microns of it.
    fn round(c: [f64; 2], r: f64, from: f64, sweep: f64) -> Vec<[f64; 2]> {
        let whole = ((std::f64::consts::PI / (1.0 - (0.005 / r.max(0.01)).min(0.5)).acos()).ceil() as usize).clamp(24, 720);
        let n = ((whole as f64 * sweep.abs() / std::f64::consts::TAU).ceil() as usize).max(2);
        (0..=n).map(|k| { let a = from + sweep * k as f64 / n as f64; [c[0] + r * a.cos(), c[1] + r * a.sin()] }).collect()
    }

    /// A rectangle from its lower left corner, with its corners rounded if a radius is given. Returns the outline's number.
    pub fn add_rect(&mut self, at: [f64; 2], size: [f64; 2], corner: f64) -> usize {
        let (w, h) = (size[0].abs().max(1e-6), size[1].abs().max(1e-6));
        let r = corner.clamp(0.0, w.min(h) / 2.0);
        let mut pts = Vec::new();
        if r < 1e-6 {
            pts = vec![at, [at[0] + w, at[1]], [at[0] + w, at[1] + h], [at[0], at[1] + h]];
        } else {
            use std::f64::consts::FRAC_PI_2;
            for (k, c) in [[at[0] + w - r, at[1] + r], [at[0] + w - r, at[1] + h - r], [at[0] + r, at[1] + h - r], [at[0] + r, at[1] + r]].into_iter().enumerate() {
                pts.extend(Self::round(c, r, (k as f64 - 1.0) * FRAC_PI_2, FRAC_PI_2));
            }
            pts.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
        }
        self.chains.push(Chain { pts, closed: true });
        self.chains.len() - 1
    }

    /// A circle, which is also a hole that can be drilled or milled.
    pub fn add_circle(&mut self, centre: [f64; 2], diameter: f64) -> usize {
        let mut pts = Self::round(centre, (diameter / 2.0).max(1e-3), 0.0, std::f64::consts::TAU);
        pts.pop();
        self.chains.push(Chain { pts, closed: true });
        self.holes.push(Hole { at: centre, diameter: diameter.max(2e-3), chain: Some(self.chains.len() - 1) });
        self.chains.len() - 1
    }

    /// A slot with round ends: from the middle of one end to the middle of the other, so wide.
    pub fn add_slot(&mut self, from: [f64; 2], to: [f64; 2], width: f64) -> usize {
        let r = (width / 2.0).max(1e-3);
        let along = (to[1] - from[1]).atan2(to[0] - from[0]);
        let mut pts = Self::round(to, r, along - std::f64::consts::FRAC_PI_2, std::f64::consts::PI);
        pts.extend(Self::round(from, r, along + std::f64::consts::FRAC_PI_2, std::f64::consts::PI));
        self.chains.push(Chain { pts, closed: true });
        self.chains.len() - 1
    }

    /// A regular polygon: so many sides, so far across its flats, turned by an angle (degrees).
    pub fn add_polygon(&mut self, centre: [f64; 2], sides: usize, across: f64, turned: f64) -> usize {
        let n = sides.clamp(3, 360);
        let r = (across / 2.0).max(1e-3) / (std::f64::consts::PI / n as f64).cos();
        let pts = (0..n).map(|k| { let a = turned.to_radians() + std::f64::consts::TAU * (k as f64 + 0.5) / n as f64; [centre[0] + r * a.cos(), centre[1] + r * a.sin()] }).collect();
        self.chains.push(Chain { pts, closed: true });
        self.chains.len() - 1
    }

    /// A line through points, closed back to its start or left open.
    pub fn add_line(&mut self, pts: Vec<[f64; 2]>, closed: bool) -> Option<usize> {
        (pts.len() >= 2).then(|| {
            self.chains.push(Chain { closed: closed && pts.len() > 2, pts });
            self.chains.len() - 1
        })
    }

    /// A point: somewhere to drill.
    pub fn add_point(&mut self, at: [f64; 2]) {
        self.holes.push(Hole { at, diameter: 0.0, chain: None });
    }

    /// Holes evenly spaced round a circle: so many, of a size, the first at an angle (degrees).
    pub fn add_bolt_circle(&mut self, centre: [f64; 2], pitch_dia: f64, count: usize, hole: f64, first: f64) {
        for k in 0..count.clamp(1, 360) {
            let a = first.to_radians() + std::f64::consts::TAU * k as f64 / count.clamp(1, 360) as f64;
            let at = [centre[0] + pitch_dia / 2.0 * a.cos(), centre[1] + pitch_dia / 2.0 * a.sin()];
            if hole > 1e-6 { self.add_circle(at, hole); } else { self.add_point(at); }
        }
    }

    /// Lettering to engrave: single strokes, `height` high, the foot of its
    /// first character at `at`, turned by an angle (degrees). Returns the
    /// numbers of the lines it made and how many characters had no letter.
    pub fn add_text(&mut self, text: &str, at: [f64; 2], height: f64, turned: f64) -> (Vec<usize>, usize) {
        let (strokes, missing) = text::strokes(text, height);
        let (sin, cos) = turned.to_radians().sin_cos();
        let mut made = Vec::with_capacity(strokes.len());
        for stroke in strokes {
            // (a letter that comes back to where it began, like an O, is still a line to follow, not an outline to pocket)
            self.chains.push(Chain { pts: stroke.iter().map(|q| [at[0] + q[0] * cos - q[1] * sin, at[1] + q[0] * sin + q[1] * cos]).collect(), closed: false });
            made.push(self.chains.len() - 1);
        }
        (made, missing)
    }

    // ---- drawing: changing what is there ---------------------------------------------------

    /// Take an outline away. The outlines after it move up one: returns what
    /// each old number has become, for whatever referred to them.
    pub fn remove_chain(&mut self, index: usize) -> Vec<Option<usize>> {
        let n = self.chains.len();
        if index >= n {
            return (0..n).map(Some).collect();
        }
        self.chains.remove(index);
        self.holes.retain(|h| h.chain != Some(index));
        for h in &mut self.holes {
            if let Some(c) = h.chain.as_mut().filter(|c| **c > index) {
                *c -= 1;
            }
        }
        (0..n).map(|k| if k == index { None } else { Some(if k > index { k - 1 } else { k }) }).collect()
    }

    /// Move, turn, scale or mirror one outline. `m` takes each of its points to where it goes.
    pub fn transform_chain(&mut self, index: usize, m: impl Fn([f64; 2]) -> [f64; 2], scale: f64, mirrored: bool) {
        let Some(c) = self.chains.get_mut(index) else { return };
        for p in &mut c.pts {
            *p = m(*p);
        }
        if mirrored {
            // (a mirror turns it inside out: keep it going the same way round)
            c.pts.reverse();
        }
        for h in self.holes.iter_mut().filter(|h| h.chain == Some(index)) {
            h.at = m(h.at);
            h.diameter *= scale.abs();
        }
    }

    /// A copy of a closed outline, bigger all round by `by` (smaller if negative). Returns the new outlines' numbers.
    pub fn offset_chain(&mut self, index: usize, by: f64) -> Vec<usize> {
        let Some(c) = self.chains.get(index).filter(|c| c.closed).cloned() else { return Vec::new() };
        let Some(field) = Field::new(&[&c], by.abs() + 1.0, RESOLUTION) else { return Vec::new() };
        let mut made = Vec::new();
        for line in field.contours(by) {
            self.chains.push(Chain { pts: simplify(&line.pts, true, 0.002), closed: true });
            made.push(self.chains.len() - 1);
        }
        made
    }

    /// The corners of an outline: the points where it turns sharply, as
    /// against the many small turns of a curve drawn as short lines.
    fn corners(&self, index: usize) -> Vec<usize> {
        let Some(c) = self.chains.get(index) else { return Vec::new() };
        let n = c.pts.len();
        let range = if c.closed { 0..n } else { 1..n.saturating_sub(1) };
        range
            .filter(|k| {
                let (p, v, q) = (c.pts[(k + n - 1) % n], c.pts[*k], c.pts[(k + 1) % n]);
                let (a, b) = ([v[0] - p[0], v[1] - p[1]], [q[0] - v[0], q[1] - v[1]]);
                let (la, lb) = (a[0].hypot(a[1]), b[0].hypot(b[1]));
                la > 1e-9 && lb > 1e-9 && ((a[0] * b[1] - a[1] * b[0]).atan2(a[0] * b[0] + a[1] * b[1])).abs() > 20f64.to_radians()
            })
            .collect()
    }

    /// The corner nearest a place: which outline it is on, and which of its points.
    pub fn nearest_corner(&self, at: [f64; 2]) -> Option<(usize, usize)> {
        (0..self.chains.len())
            .flat_map(|k| self.corners(k).into_iter().map(move |v| (k, v)))
            .min_by(|a, b| {
                let d = |x: &(usize, usize)| { let q = self.chains[x.0].pts[x.1]; (q[0] - at[0]).hypot(q[1] - at[1]) };
                d(a).total_cmp(&d(b))
            })
    }

    /// Round the corners of an outline to a radius, or cut them off straight
    /// (`chamfer`, when `size` is how far along each side the cut begins).
    /// `only` is one point of the outline to do; without it, every corner
    /// with room for it. Returns how many were done and how many had no room.
    pub fn fillet_chain(&mut self, index: usize, size: f64, chamfer: bool, only: Option<usize>) -> (usize, usize) {
        let corners = self.corners(index);
        let Some(c) = self.chains.get(index).cloned() else { return (0, 0) };
        let n = c.pts.len();
        if size <= 1e-9 || n < 3 {
            return (0, 0);
        }
        let all = only.is_none();
        let (mut done, mut tight) = (0, 0);
        let mut pts: Vec<[f64; 2]> = Vec::with_capacity(n + corners.len() * 12);
        for k in 0..n {
            let v = c.pts[k];
            if !corners.contains(&k) || only.is_some_and(|o| o != k) {
                pts.push(v);
                continue;
            }
            let (p, q) = (c.pts[(k + n - 1) % n], c.pts[(k + 1) % n]);
            let (la, lb) = ((p[0] - v[0]).hypot(p[1] - v[1]), (q[0] - v[0]).hypot(q[1] - v[1]));
            let (u1, u2) = ([(p[0] - v[0]) / la, (p[1] - v[1]) / la], [(q[0] - v[0]) / lb, (q[1] - v[1]) / lb]);
            // the angle the corner is open by, and how far along each side the round begins
            let open = (u1[0] * u2[0] + u1[1] * u2[1]).clamp(-1.0, 1.0).acos();
            let along = if chamfer { size } else { size / (open / 2.0).tan() };
            // (when every corner is done, each side is shared between the corners at its two ends)
            let room = if all { 0.5 } else { 1.0 };
            if along > la * room + 1e-9 || along > lb * room + 1e-9 {
                tight += 1;
                pts.push(v);
                continue;
            }
            let (t1, t2) = ([v[0] + u1[0] * along, v[1] + u1[1] * along], [v[0] + u2[0] * along, v[1] + u2[1] * along]);
            if chamfer {
                pts.extend([t1, t2]);
            } else {
                let bis = [u1[0] + u2[0], u1[1] + u2[1]];
                let lb2 = bis[0].hypot(bis[1]).max(1e-12);
                let far = size / (open / 2.0).sin();
                let centre = [v[0] + bis[0] / lb2 * far, v[1] + bis[1] / lb2 * far];
                let (a1, a2) = ((t1[1] - centre[1]).atan2(t1[0] - centre[0]), (t2[1] - centre[1]).atan2(t2[0] - centre[0]));
                // the short way round from one side to the other
                let sweep = (a2 - a1 + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
                let mut arc = Self::round(centre, size, a1, sweep);
                // (exactly on the sides at each end)
                arc[0] = t1;
                *arc.last_mut().unwrap() = t2;
                pts.extend(arc);
            }
            done += 1;
        }
        pts.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
        if done > 0 {
            self.chains[index].pts = pts;
        }
        (done, tight)
    }

    /// Cut away the stretch of an outline that a place is on, back to where
    /// other outlines cross it on either side. A closed outline becomes an
    /// open line; an open one may become two. Says whether anything was cut.
    pub fn trim_chain(&mut self, index: usize, at: [f64; 2]) -> bool {
        let Some(c) = self.chains.get(index).cloned() else { return false };
        let mut line = c.pts.clone();
        if c.closed && !line.is_empty() {
            line.push(line[0]);
        }
        if line.len() < 2 {
            return false;
        }
        let lens: Vec<f64> = line.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).collect();
        let total: f64 = lens.iter().sum();
        // where along it the other outlines cross
        let mut cuts: Vec<f64> = Vec::new();
        let mut gone = 0.0;
        for (k, w) in line.windows(2).enumerate() {
            let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
            for (o, other) in self.chains.iter().enumerate().filter(|(o, _)| *o != index) {
                let m = other.pts.len();
                let last = if other.closed { m } else { m.saturating_sub(1) };
                for i in 0..last {
                    let (a, b) = (other.pts[i], other.pts[(i + 1) % m]);
                    let e = [b[0] - a[0], b[1] - a[1]];
                    let det = d[0] * e[1] - d[1] * e[0];
                    if det.abs() < 1e-12 {
                        continue;
                    }
                    let f = [a[0] - w[0][0], a[1] - w[0][1]];
                    let (t, u) = ((f[0] * e[1] - f[1] * e[0]) / det, (f[0] * d[1] - f[1] * d[0]) / det);
                    if (-1e-9..=1.0 + 1e-9).contains(&t) && (-1e-9..=1.0 + 1e-9).contains(&u) {
                        cuts.push(gone + t.clamp(0.0, 1.0) * lens[k]);
                    }
                }
                let _ = o;
            }
            gone += lens[k];
        }
        cuts.sort_by(|a, b| a.total_cmp(b));
        cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
        // where along it the place is
        let (mut here, mut best, mut gone) = (0.0, f64::MAX, 0.0);
        for (k, w) in line.windows(2).enumerate() {
            let d2 = seg_dist2(at, w[0], w[1]);
            if d2 < best {
                let d = [w[1][0] - w[0][0], w[1][1] - w[0][1]];
                let t = if lens[k] > 1e-12 { (((at[0] - w[0][0]) * d[0] + (at[1] - w[0][1]) * d[1]) / (lens[k] * lens[k])).clamp(0.0, 1.0) } else { 0.0 };
                best = d2;
                here = gone + t * lens[k];
            }
            gone += lens[k];
        }
        // the points of the line from one distance along it to another
        let part = |from: f64, to: f64| -> Vec<[f64; 2]> {
            let place = |s: f64| {
                let mut left = s;
                for (k, l) in lens.iter().enumerate() {
                    if left <= *l || k + 1 == lens.len() {
                        let t = if *l > 1e-12 { (left / l).clamp(0.0, 1.0) } else { 0.0 };
                        return [line[k][0] + (line[k + 1][0] - line[k][0]) * t, line[k][1] + (line[k + 1][1] - line[k][1]) * t];
                    }
                    left -= l;
                }
                line[0]
            };
            let mut out = vec![place(from)];
            let mut gone = 0.0;
            for (k, l) in lens.iter().enumerate() {
                gone += l;
                if gone > from + 1e-9 && gone < to - 1e-9 {
                    out.push(line[k + 1]);
                }
            }
            out.push(place(to));
            out.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
            out
        };
        let below = cuts.iter().copied().filter(|s| *s < here - 1e-7).last();
        let above = cuts.iter().copied().find(|s| *s > here + 1e-7);
        if c.closed {
            // round the loop: from the crossing after the place, on past the start, to the one before it
            let (Some(first), Some(last)) = (cuts.first().copied(), cuts.last().copied()) else { return false };
            if cuts.len() < 2 {
                return false;
            }
            let (from, to) = (above.unwrap_or(first), below.unwrap_or(last));
            let mut kept = if from < to { part(from, to) } else { let mut k = part(from, total); k.extend(part(0.0, to)); k };
            kept.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
            self.chains[index] = Chain { pts: kept, closed: false };
        } else {
            let before = below.map(|s| part(0.0, s)).filter(|v| v.len() > 1);
            let after = above.map(|s| part(s, total)).filter(|v| v.len() > 1);
            match (before, after) {
                (None, None) => return false,
                (Some(a), None) | (None, Some(a)) => self.chains[index].pts = a,
                (Some(a), Some(b)) => {
                    self.chains[index].pts = a;
                    self.chains.push(Chain { pts: b, closed: false });
                }
            }
        }
        // (what is left of a circle is no longer a hole)
        self.holes.retain(|h| h.chain != Some(index));
        true
    }

    /// Join the open lines whose ends meet (to within `tol`) into longer ones,
    /// closing any that come back to their own start. Returns what each
    /// outline's number has become.
    pub fn join_lines(&mut self, tol: f64) -> Vec<Option<usize>> {
        let mut map: Vec<Option<usize>> = (0..self.chains.len()).map(Some).collect();
        let near = |a: [f64; 2], b: [f64; 2]| (a[0] - b[0]).hypot(a[1] - b[1]) <= tol;
        loop {
            let open: Vec<usize> = (0..self.chains.len()).filter(|k| !self.chains[*k].closed && self.chains[*k].pts.len() > 1).collect();
            let mut pair = None;
            'find: for (x, i) in open.iter().enumerate() {
                for j in &open[x + 1..] {
                    let (a, b) = (&self.chains[*i].pts, &self.chains[*j].pts);
                    // which ends meet: i's end to j's start, i's end to j's end, and so on
                    let how = if near(a[a.len() - 1], b[0]) { 0 } else if near(a[a.len() - 1], b[b.len() - 1]) { 1 } else if near(a[0], b[b.len() - 1]) { 2 } else if near(a[0], b[0]) { 3 } else { continue };
                    pair = Some((*i, *j, how));
                    break 'find;
                }
            }
            let Some((i, j, how)) = pair else { break };
            let mut b = self.chains.remove(j).pts;
            let a = &mut self.chains[i].pts;
            match how {
                0 => a.extend(b.into_iter().skip(1)),
                1 => {
                    b.reverse();
                    a.extend(b.into_iter().skip(1));
                }
                2 => {
                    b.pop();
                    b.extend(a.drain(..));
                    *a = b;
                }
                _ => {
                    b.reverse();
                    b.pop();
                    b.extend(a.drain(..));
                    *a = b;
                }
            }
            for h in &mut self.holes {
                if let Some(c) = h.chain.as_mut().filter(|c| **c > j) {
                    *c -= 1;
                }
            }
            for m in map.iter_mut() {
                *m = match *m {
                    Some(k) if k == j => Some(i),
                    Some(k) if k > j => Some(k - 1),
                    other => other,
                };
            }
        }
        // a line that has come back to where it began is an outline
        for c in self.chains.iter_mut().filter(|c| !c.closed && c.pts.len() > 3) {
            if near(c.pts[0], c.pts[c.pts.len() - 1]) {
                c.pts.pop();
                c.closed = true;
            }
        }
        map
    }

    /// How big an outline is and where: its lower left corner and its size.
    pub fn chain_box(&self, index: usize) -> Option<([f64; 2], [f64; 2])> {
        bounds_of(self.chains.get(index)?.pts.iter().copied()).map(|(lo, hi)| (lo, [hi[0] - lo[0], hi[1] - lo[1]]))
    }

    /// Make everything `k` times the size, about the origin: for a file drawn
    /// in other units than millimetres.
    pub fn scale(&mut self, k: f64) {
        for c in &mut self.chains {
            for p in &mut c.pts {
                *p = [p[0] * k, p[1] * k];
            }
        }
        for h in &mut self.holes {
            h.at = [h.at[0] * k, h.at[1] * k];
            h.diameter *= k;
        }
        if let Some(m) = &mut self.model {
            m.scale(k);
        }
    }

    pub fn bounds(&self) -> Option<([f64; 2], [f64; 2])> {
        bounds_of(self.chains.iter().flat_map(|c| c.pts.iter().copied()).chain(self.holes.iter().map(|h| h.at)))
    }

    /// The box round an outline. A circle's is the circle's own, about its true centre: the points it is drawn
    /// with lie on it, but not one at each of its four sides, so a box round them is a few microns out.
    pub fn box_round(&self, chain: usize) -> Option<([f64; 2], [f64; 2])> {
        match self.holes.iter().find(|h| h.chain == Some(chain) && h.diameter > 0.0) {
            Some(h) => {
                let r = h.diameter / 2.0;
                Some(([h.at[0] - r, h.at[1] - r], [h.at[0] + r, h.at[1] + r]))
            }
            None => self.chains.get(chain)?.bounds(),
        }
    }

    /// Whether an outline belongs to the part the setup in hand works on: any does, in a drawing of one
    /// part; in a drawing of several (see `Placement::only`), those whose middle is inside the part's box.
    pub fn owns(&self, chain: usize) -> bool {
        let Some((lo, hi)) = self.part_xy else { return true };
        self.chains.get(chain).and_then(|c| c.bounds()).is_some_and(|(a, b)| {
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            mid[0] >= lo[0] && mid[0] <= hi[0] && mid[1] >= lo[1] && mid[1] <= hi[1]
        })
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum OpKind {
    Face,
    Contour,
    Pocket,
    Drill,
    /// Follow the surface of a 3D model, pass beside pass.
    Surface,
    /// Clear the stock away from round a 3D model, layer by layer.
    Rough,
    /// Go round a 3D model at one height after another: for steep walls.
    Waterline,
    /// Find the flat, level areas of a 3D model and finish each at its own height.
    Flats,
    /// 4-axis: the part turns under the tool, which always points at the axis it turns on.
    Rotary,
    /// A touch probe finds a face, an edge or a middle, and can set the work offset from it.
    Probe,
    /// The table's tool setter measures the tools and sets their offsets, or checks one is not broken.
    ToolSet,
}

impl OpKind {
    pub const ALL: [OpKind; 9] = [OpKind::Face, OpKind::Contour, OpKind::Pocket, OpKind::Drill, OpKind::Rough, OpKind::Surface, OpKind::Waterline, OpKind::Flats, OpKind::Rotary];

    /// Whether this toolpath works from the 3D model rather than the drawing.
    pub fn is_3d(self) -> bool {
        matches!(self, OpKind::Rough | OpKind::Surface | OpKind::Waterline | OpKind::Flats | OpKind::Rotary)
    }
    pub fn name(self) -> &'static str {
        match self {
            OpKind::Face => "Face",
            OpKind::Contour => "Contour",
            OpKind::Pocket => "Pocket",
            OpKind::Drill => "Drill",
            OpKind::Surface => "Surface",
            OpKind::Rough => "Rough",
            OpKind::Waterline => "Waterline",
            OpKind::Flats => "Flats",
            OpKind::Rotary => "Rotary",
            OpKind::Probe => "Probe",
            OpKind::ToolSet => "Set tools",
        }
    }
}

/// What is done at each hole of a Drill toolpath.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum HoleCycle {
    /// Drill, pecking if a peck is set; tap if the tool is a tap.
    #[default]
    Auto,
    /// A shallow start for a drill, with a moment's dwell (G82).
    Spot,
    /// A flat-bottomed seat for a screw head, with a dwell to clean the bottom (G82).
    Counterbore,
    /// Feed in, feed out (G85).
    Ream,
    /// Feed in, stop the spindle, rapid out (G86).
    Bore,
    /// Open the hole to size with an end mill: down a spiral, then round at depth.
    CircleMill,
    /// Cut a thread with a thread mill: round and up the hole, a pitch a turn.
    ThreadMill,
}

/// Who allows for the tool's radius on a Contour.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum CutComp {
    /// The program: the path is the middle of the tool, already moved off the outline.
    #[default]
    Computed,
    /// The program, with the control's compensation switched on as well (G41) for a
    /// small correction: the offset in the control holds only the wear.
    Wear,
    /// The control: the path is the outline itself, and the control moves the tool
    /// off it by the radius it has stored (G41 D..).
    Control,
}

/// How a Surface toolpath covers the model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Pattern {
    /// Straight passes side by side.
    #[default]
    Passes,
    /// One spiral out from the middle.
    Spiral,
    /// Spokes out from the middle.
    Radial,
    /// Passes the same distance apart on the surface itself, in from its edge.
    Scallop,
    /// Once along each inside corner.
    Pencil,
    /// Passes that change gradually from one chosen line to another.
    Morph,
    /// The chosen lines of the drawing, dropped onto the model.
    Project,
    /// Passes that follow one chosen line over the surface, each a stepover further from it, or that cross it.
    Flow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Side {
    Outside,
    Inside,
    /// Tool centre on the line.
    On,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Op {
    pub kind: OpKind,
    /// Tells it apart from every other toolpath while the program runs. Not saved.
    #[serde(skip)]
    pub key: OpKey,
    /// Set on a toolpath of a step kept to undo to that a change to the 3D model took its outlines from. Not
    /// saved.
    #[serde(skip)]
    pub lost: OutlineLost,
    pub name: String,
    pub enabled: bool,
    /// Tool number, and what the tool is.
    pub tool: u32,
    pub tool_name: String,
    pub diameter: f64,
    pub tool_kind: ToolKind,
    /// The chains this operation works on. Empty means all that suit it.
    pub chains: Vec<usize>,
    /// The lines of its setup's own (`Job::lines`) that it works on, by their numbers there: for a toolpath
    /// that is not cut to the drawing (the dovetail under a part). `chains` is then worked out from these
    /// each time the part is placed, since the setup's lines come after the drawing's, however many those are.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub own: Vec<usize>,
    pub side: Side,
    /// How far below the top of the stock, mm (positive).
    pub depth: f64,
    pub step_down: f64,
    /// Sideways step as a fraction of the tool diameter.
    pub step_over: f64,
    pub feed: f64,
    pub plunge: f64,
    pub rpm: f64,
    /// Material left on the walls for a later pass, mm.
    pub leave: f64,
    /// Peck depth for drilling; 0 drills in one go.
    pub peck: f64,
    /// Rest roughing: the diameter of the tool that roughed before this one.
    /// Only what that tool could not reach is cut. 0 cuts everything.
    pub rest_tool: f64,
    /// A slope, in degrees from level. Surface cuts only where the model is
    /// flatter than this, Waterline only where it is steeper. 0 cuts everywhere.
    pub slope: f64,
    /// The radius on the corner of an end mill (a bull-nose); 0 is a sharp corner.
    pub corner_radius: f64,
    /// For a tapered tool: how far its sides lean out from the axis, degrees.
    /// The tool's diameter is then that of its ball tip. 0 is a straight tool.
    pub taper: f64,
    /// Go down along the path at a shallow angle instead of plunging straight in.
    pub ramp: bool,
    /// The angle of that ramp, degrees.
    pub ramp_angle: f64,
    /// Radius of the arcs a contour is entered and left by; 0 for none.
    pub lead: f64,
    /// Between the passes of a 3D toolpath, hop just clear of the model
    /// instead of going up to the retract height. Safe once the stock has
    /// been roughed down to the model.
    pub low_links: bool,
    /// The tool's cutting length; 0 when not known.
    pub flute_len: f64,
    /// From the tip to the face of the holder; 0 when not known.
    pub stickout: f64,
    /// Diameter of the holder; 0 when not known.
    pub holder_dia: f64,
    /// Length of the holder, from its face to the spindle nose; 0 when not known.
    pub holder_len: f64,
    /// Minutes of cutting this tool is good for; 0 uses the job's.
    pub tool_life: f64,
    /// Probing: what is measured, where (X, Y), how big it is (a diameter or a width),
    /// which side the material is on in X and Y (towards plus), how far off the probe
    /// starts, and whether the work offset is set from the result.
    pub probe: probe::ProbeKind,
    pub probe_at: [f64; 2],
    pub probe_size: f64,
    pub probe_plus: [bool; 2],
    pub probe_off: f64,
    pub probe_set: bool,
    /// Probing: the tolerance on what is measured (plus or minus; 0 for none), on where its
    /// middle is (0 for none), the tool whose offset is corrected from the error (0 for none)
    /// and by how much of it (per cent), and whether the result is printed.
    pub probe_tol: f64,
    pub probe_pos: f64,
    pub probe_tool: u32,
    pub probe_feedback: f64,
    pub probe_print: bool,
    /// Setting tools: measure the diameter of milling cutters as well as every tool's length.
    pub set_dia: bool,
    /// Surface, Flow: the passes cross the chosen line in place of following it.
    pub flow_across: bool,
    /// Contour and Pocket: step into each sharp inside corner until the tool's edge reaches its point (a dog-bone).
    pub dogbone: bool,
    /// Thread milling: a left-hand thread; a thread round a boss in place of one in a hole; and half-circle arcs on and off the thread in place of straight moves.
    pub thread_left: bool,
    pub thread_out: bool,
    pub thread_arc: bool,
    /// Wire EDM: how many passes (a rough cut and skims), how much each skim takes off, and the length of tab left to hold the slug.
    pub wire_passes: u32,
    pub wire_skim: f64,
    pub wire_tab: f64,
    /// Wire EDM: the wire leans this many degrees for a tapered wall (0 for upright), its top towards the scrap or towards the part.
    pub wire_taper: f64,
    pub wire_lean_scrap: bool,
    /// Wire EDM: 4-axis, with the wire leaning between two outlines: the first picked is the bottom of the part, the second its top.
    pub wire_four: bool,
    /// Wire EDM: no-core. The whole inside of a die opening is eroded away in rings this far apart, so nothing drops out.
    pub wire_nocore: bool,
    pub wire_step: f64,
    /// Wire EDM: what is done at sharp corners; how far before and after one the feed is
    /// brought down (and how big a loop is); what the feed is brought down to, per cent; how
    /// long the wire waits; and how sharp a turn counts as a corner, degrees.
    pub wire_corner: wire::Corner,
    pub wire_corner_len: f64,
    pub wire_corner_pct: f64,
    pub wire_corner_dwell: f64,
    pub wire_corner_angle: f64,
    /// Wire EDM: a radius put on the part's sharp inside corners and on its outside ones, and the radius of a round relief cut past its inside corners (which takes the place of a radius there). 0 for none.
    pub wire_round_in: f64,
    pub wire_round_out: f64,
    pub wire_relief: f64,
    /// Rest machining from what is really left: cut only where the toolpaths
    /// before this one, as simulated, have left material standing.
    pub rest_stock: bool,
    /// How many cutting edges the tool has, for working out its feed.
    pub flutes: u32,
    /// A carbide tool (it runs about three times as fast as high-speed steel).
    pub carbide: bool,
    /// The direction the tool comes from, on a machine with rotary axes:
    /// leaned over about X by this many degrees (the A axis) ...
    pub tilt_a: f64,
    /// ... then swung about Z by this many (the C axis). 5-axis only.
    pub turn_c: f64,
    /// 5-axis surface finishing: lean a ball tool towards square to the
    /// surface, by up to this many degrees. 0 keeps it upright.
    pub lean: f64,
    /// A rotary toolpath in lines along the axis, instead of rings round it.
    pub along_axis: bool,
    /// Clear by working outwards from where the tool goes in, a stepover at
    /// a time, so the sideways cut stays the same, instead of in offset or
    /// straight passes that begin with a full-width slot.
    pub adaptive: bool,
    /// For a Contour run along the line: the width of slot to cut. More than
    /// the tool's diameter, and the slot is cut trochoidally, the tool going
    /// round in circles that move along the line a stepover at a time, so it
    /// never cuts its full width. 0 is a slot as wide as the tool.
    pub slot_width: f64,
    /// Clear a Pocket or Rough trochoidally: outwards from where the tool gets
    /// in, as with `adaptive`, but in circles that step along each pass, so
    /// every cut is a thin crescent.
    pub trochoidal: bool,
    /// Drill: what is done at each hole.
    pub cycle: HoleCycle,
    /// Spot and counterbore: how long to dwell at the bottom, seconds.
    pub dwell: f64,
    /// Circle and thread milling: the diameter to make (a thread's major
    /// diameter). 0 takes each circle's own from the drawing.
    pub hole_dia: f64,
    /// Thread milling: the pitch.
    pub pitch: f64,
    /// Contour: break the top edge with a 90 degree chamfer mill, this wide. 0 for a plain contour.
    pub chamfer: f64,
    /// Surface: how the model is covered.
    pub pattern: Pattern,
    /// Surface, projected lines: how far below the surface to cut (engraving).
    pub engrave: f64,
    /// Contour, Pocket and Drill on a machine with a rotary axis: wrap the
    /// drawing round a cylinder of this diameter, Y going round it. 0 leaves it flat.
    pub wrap: f64,
    /// Contour on a 5-axis machine: lean the tool so its side cuts a wall
    /// this many degrees off upright (swarf cutting). 0 keeps it upright.
    pub draft: f64,
    /// Contour: who allows for the tool's radius.
    pub comp: CutComp,
    /// Contour: the included angle of the chamfer mill, degrees.
    pub chamfer_angle: f64,
    /// Contour: leave this many tabs holding the part, each so wide and so high above the bottom of the cut.
    pub tabs: u32,
    pub tab_width: f64,
    pub tab_height: f64,
    /// Repeat a 2D toolpath: so many across and up, this far apart...
    pub rep_x: u32,
    pub rep_y: u32,
    pub rep_dx: f64,
    pub rep_dy: f64,
    /// ...and so many times round a point.
    pub rep_round: u32,
    pub rep_cx: f64,
    pub rep_cy: f64,
    /// Cut a 2D toolpath as its mirror image: 0 not, 1 left for right about the line
    /// X = `mirror_at`, 2 top for bottom about Y = `mirror_at`. With `mirror_keep`
    /// the toolpath as drawn is cut as well.
    pub mirror: u8,
    pub mirror_at: f64,
    pub mirror_keep: bool,
    /// Contour on the line, with a tool that cuts under an overhang (T-slot,
    /// dovetail, keyseat, saw): it cannot go straight down or come straight up
    /// in the cut, so it comes in from off the stock at depth and leaves the
    /// way it came. With `undercut_hole`, the line starts in a hole big enough
    /// for the tool's head to go down.
    pub undercut: bool,
    pub undercut_hole: bool,
    /// Plasma, laser and waterjet: begin each cut where its outline begins (its first point, as it was
    /// drawn or as the program it was made again from begins it), in place of the middle of its longest
    /// straight side.
    pub start_first: bool,
}

impl Default for Op {
    fn default() -> Self {
        Self {
            kind: OpKind::Contour,
            key: OpKey::default(),
            lost: OutlineLost::default(),
            name: String::new(),
            enabled: true,
            tool: 1,
            tool_name: "6 mm end mill".into(),
            diameter: 6.0,
            tool_kind: ToolKind::Flat,
            chains: Vec::new(),
            own: Vec::new(),
            side: Side::Outside,
            depth: 5.0,
            step_down: 2.5,
            step_over: 0.5,
            feed: 400.0,
            plunge: 120.0,
            rpm: 6000.0,
            leave: 0.0,
            peck: 0.0,
            rest_tool: 0.0,
            slope: 0.0,
            corner_radius: 0.0,
            taper: 0.0,
            ramp: false,
            ramp_angle: 3.0,
            lead: 0.0,
            low_links: false,
            flute_len: 0.0,
            stickout: 0.0,
            holder_dia: 0.0,
            holder_len: 0.0,
            tool_life: 0.0,
            probe: probe::ProbeKind::SurfaceZ,
            probe_at: [0.0, 0.0],
            probe_size: 20.0,
            probe_plus: [true, true],
            probe_off: 10.0,
            probe_set: true,
            probe_tol: 0.0,
            probe_pos: 0.0,
            probe_tool: 0,
            probe_feedback: 100.0,
            probe_print: false,
            set_dia: false,
            flow_across: false,
            dogbone: false,
            thread_left: false,
            thread_out: false,
            thread_arc: false,
            wire_passes: 1,
            wire_skim: 0.01,
            wire_tab: 0.0,
            wire_taper: 0.0,
            wire_lean_scrap: true,
            wire_four: false,
            wire_nocore: false,
            wire_step: 0.2,
            wire_corner: wire::Corner::Plain,
            wire_corner_len: 1.0,
            wire_corner_pct: 50.0,
            wire_corner_dwell: 0.5,
            wire_corner_angle: 30.0,
            wire_round_in: 0.0,
            wire_round_out: 0.0,
            wire_relief: 0.0,
            rest_stock: false,
            flutes: 2,
            carbide: true,
            tilt_a: 0.0,
            turn_c: 0.0,
            lean: 0.0,
            along_axis: false,
            adaptive: false,
            trochoidal: false,
            cycle: HoleCycle::Auto,
            dwell: 0.5,
            hole_dia: 0.0,
            pitch: 1.5,
            chamfer: 0.0,
            pattern: Pattern::Passes,
            engrave: 0.0,
            wrap: 0.0,
            draft: 0.0,
            comp: CutComp::Computed,
            chamfer_angle: 90.0,
            tabs: 0,
            tab_width: 6.0,
            tab_height: 1.5,
            rep_x: 1,
            rep_y: 1,
            rep_dx: 50.0,
            rep_dy: 50.0,
            rep_round: 1,
            rep_cx: 0.0,
            rep_cy: 0.0,
            mirror: 0,
            mirror_at: 0.0,
            mirror_keep: false,
            undercut: false,
            undercut_hole: false,
            start_first: false,
            slot_width: 0.0,
        }
    }
}

impl Op {
    pub fn new(kind: OpKind) -> Self {
        let mut op = Op { kind, name: kind.name().to_string(), ..Default::default() };
        match kind {
            OpKind::Face => {
                op.depth = 0.5;
                op.step_down = 0.5;
                op.step_over = 0.7;
            }
            OpKind::Pocket => op.side = Side::Inside,
            OpKind::Drill => {
                op.tool_name = "5 mm drill".into();
                op.diameter = 5.0;
                op.tool_kind = ToolKind::Drill;
                op.depth = 10.0;
                op.feed = 150.0;
                op.rpm = 2500.0;
                op.peck = 2.5;
            }
            OpKind::Waterline => {
                op.tool_name = "6 mm ball mill".into();
                op.tool_kind = ToolKind::Ball;
                op.step_down = 0.5;
                op.feed = 600.0;
                op.rpm = 10000.0;
                op.depth = 0.0;
            }
            OpKind::Flats => {
                op.step_over = 0.6;
                op.depth = 0.0;
            }
            OpKind::ToolSet => {
                // every tool the job uses, unless one is named
                op.tool = 0;
                op.tool_name = String::new();
                op.rpm = 0.0;
            }
            OpKind::Probe => {
                op.tool_name = "6 mm probe".into();
                op.tool_kind = ToolKind::Probe;
                op.diameter = 6.0;
                op.depth = 5.0;
                op.rpm = 0.0;
                // to position at, and to touch at
                op.feed = 3000.0;
                op.plunge = 100.0;
            }
            OpKind::Rotary => {
                op.tool_name = "6 mm ball mill".into();
                op.tool_kind = ToolKind::Ball;
                op.step_over = 0.25;
                op.feed = 600.0;
                op.rpm = 10000.0;
                // the smallest radius to cut to: right down to the model
                op.depth = 0.0;
            }
            OpKind::Rough => {
                op.step_down = 2.0;
                op.step_over = 0.5;
                op.leave = 0.5;
                op.feed = 800.0;
                // no limit: all the way down the model
                op.depth = 0.0;
            }
            OpKind::Surface => {
                op.tool_name = "6 mm ball mill".into();
                op.tool_kind = ToolKind::Ball;
                op.step_over = 0.1;
                op.feed = 600.0;
                op.rpm = 10000.0;
                // no limit: all the way down the model
                op.depth = 0.0;
            }
            OpKind::Contour => {}
        }
        op
    }
}

// ---- setting the job up: stock, where the part sits, what holds it ----------------------

/// Which side of the part faces up at the machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Up {
    Top,
    Bottom,
    Front,
    Back,
    Left,
    Right,
}

impl Up {
    pub const ALL: [Up; 6] = [Up::Top, Up::Bottom, Up::Front, Up::Back, Up::Left, Up::Right];
    pub fn name(self) -> &'static str {
        match self {
            Up::Top => "Top (as drawn)",
            Up::Bottom => "Bottom (turned over)",
            Up::Front => "Front (-Y side up)",
            Up::Back => "Back (+Y side up)",
            Up::Left => "Left (-X side up)",
            Up::Right => "Right (+X side up)",
        }
    }
    /// The rotation that brings this side up: rows are the new X, Y, Z in terms of the old.
    fn rotation(self) -> [[f64; 3]; 3] {
        match self {
            Up::Top => [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            // turned over about the Y axis: left and right change places
            Up::Bottom => [[-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]],
            Up::Right => [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]],
            Up::Left => [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]],
            Up::Back => [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]],
            Up::Front => [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],
        }
    }
}

/// Where X0 Y0 is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum OriginXY {
    AsDrawn,
    PartCorner,
    PartCentre,
    StockCorner,
    StockCentre,
    /// A point picked on the part: `Placement::picked_xy`.
    Picked,
    /// The zero of a fixture read from a model file: it stays on the fixture, wherever the fixture or the
    /// part on it is moved.
    Fixture,
}

impl OriginXY {
    pub const ALL: [OriginXY; 5] = [OriginXY::AsDrawn, OriginXY::PartCorner, OriginXY::PartCentre, OriginXY::StockCorner, OriginXY::StockCentre];
    pub fn name(self) -> &'static str {
        match self {
            OriginXY::AsDrawn => "As drawn",
            OriginXY::PartCorner => "Part corner (front left)",
            OriginXY::PartCentre => "Part centre",
            OriginXY::StockCorner => "Stock corner (front left)",
            OriginXY::StockCentre => "Stock centre",
            OriginXY::Picked => "A picked point",
            OriginXY::Fixture => "On the fixture",
        }
    }
}

/// Where Z0 is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ZeroZ {
    AsDrawn,
    StockTop,
    PartTop,
    PartBottom,
    /// Half way up the part: for work turned on a rotary axis.
    PartCentre,
    /// The height of a point picked on the part: `Placement::picked_z`.
    Picked,
    /// The height of the zero of a fixture read from a model file.
    Fixture,
}

impl ZeroZ {
    pub const ALL: [ZeroZ; 5] = [ZeroZ::AsDrawn, ZeroZ::StockTop, ZeroZ::PartTop, ZeroZ::PartBottom, ZeroZ::PartCentre];
    pub fn name(self) -> &'static str {
        match self {
            ZeroZ::AsDrawn => "As drawn",
            ZeroZ::StockTop => "Top of the stock",
            ZeroZ::PartTop => "Top of the part",
            ZeroZ::PartBottom => "Bottom of the part",
            ZeroZ::PartCentre => "Middle of the part (rotary axis)",
            ZeroZ::Picked => "A picked height",
            ZeroZ::Fixture => "On the fixture",
        }
    }
}

/// How the part sits on the machine for one setup.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Placement {
    pub up: Up,
    /// Turned about the vertical by this many degrees, counter-clockwise seen from above.
    pub turn: f64,
    pub origin: OriginXY,
    pub zero: ZeroZ,
    /// The points picked on the part for `OriginXY::Picked` and `ZeroZ::Picked`, where they
    /// are on the part as it was drawn: they stay on the part however the setup turns it.
    pub picked_xy: [f64; 3],
    pub picked_z: [f64; 3],
    /// For a job whose drawing or model holds more than one part, side by side: the part this setup
    /// works on, as the box it is inside where it was drawn (X and Y, opposite corners). The setup then
    /// has that part alone: its stock goes round it, only it is shown and worked on, and a toolpath
    /// left to choose its own outlines chooses among its. `None` for the whole drawing.
    pub only: Option<([f64; 2], [f64; 2])>,
}

/// A box on the drawing, `k` times as far from the origin and as big.
fn box_scaled(b: ([f64; 2], [f64; 2]), k: f64) -> ([f64; 2], [f64; 2]) {
    (b.0.map(|v| v * k), b.1.map(|v| v * k))
}

impl Placement {
    /// The drawing is made `k` times the size, about its origin: what is kept of places on it goes with it, the
    /// points picked for the zero and the box of the part the setup has alone.
    fn scale(&mut self, k: f64) {
        self.picked_xy = self.picked_xy.map(|v| v * k);
        self.picked_z = self.picked_z.map(|v| v * k);
        self.only = self.only.map(|b| box_scaled(b, k));
    }
}

impl Default for Placement {
    fn default() -> Self {
        Self { up: Up::Top, turn: 0.0, origin: OriginXY::AsDrawn, zero: ZeroZ::AsDrawn, picked_xy: [0.0; 3], picked_z: [0.0; 3], only: None }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StockShape {
    Block,
    /// A round bar standing upright (along the part's own Z).
    Round,
}

/// The material the part is cut from: the part's own size, plus allowances.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StockDef {
    pub shape: StockShape,
    /// Extra all round the sides, mm.
    pub side: f64,
    /// Extra on top, mm.
    pub top: f64,
    /// Extra underneath, mm.
    pub bottom: f64,
    /// How thick the part is, for a flat drawing (a model has its own height).
    pub thickness: f64,
}

impl Default for StockDef {
    fn default() -> Self {
        Self { shape: StockShape::Block, side: 0.0, top: 0.0, bottom: 0.0, thickness: 10.0 }
    }
}

/// Something holding the part that the tool must keep away from: a box
/// standing on the top of the stock.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Clamp {
    pub name: String,
    /// Front left corner, as placed.
    pub at: [f64; 2],
    pub size: [f64; 2],
    /// How far it stands above the top of the stock. Less than nothing for a vise jaw whose top is below it.
    pub height: f64,
    /// How far it reaches down below the top of the stock: nothing for a strap that sits on the stock,
    /// the depth of the jaw for a vise or a clamp that holds the stock by its side.
    pub drop: f64,
    /// Which vise it is a jaw of: nothing (0) for a clamp on its own. The two jaws of a vise are kept the
    /// same size and closed on the stock, whichever of them is changed.
    pub vise: u32,
    /// For a jaw: the one on the far side of the stock (the moving jaw), and whether the jaws stand to the
    /// left and right of the stock rather than in front of it and behind.
    pub far: bool,
    pub left_right: bool,
    /// For a jaw: what kind, and how far its step reaches in under the stock.
    pub jaw: Jaw,
    pub ledge: f64,
    /// A fixture: something the stock is mounted on or against, such as a plate under it. The tool may
    /// come down to its surface, which the stock sits on, but not into it.
    pub fixture: bool,
    /// A fixture read from a model file: its true shape. The box above is then the model's own box where
    /// it stands, and is what anything that does not look at the shape goes by.
    #[serde(skip_serializing_if = "Option::is_none", deserialize_with = "fixture::lenient")]
    pub shape: Option<fixture::Solid>,
}

/// A clamp, a vise or a fixture kept by name, to put on any job: its sizes without its place.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HoldItem {
    pub name: String,
    /// The heading it is listed under in the library: "Strap clamps", "Machine vises, step jaws"...
    pub group: String,
    /// 0 a clamp, 1 a vise, 2 a fixture.
    pub kind: u8,
    /// A clamp or fixture: its width and depth. A vise: how long its jaws are and how thick.
    pub size: [f64; 2],
    /// A clamp: how far it stands above the stock. A fixture: how thick it is.
    pub height: f64,
    pub drop: f64,
    pub jaw: Jaw,
    /// A vise: how much of the model is in the jaws, and how wide the ledge it sits on.
    pub grip: f64,
    pub ledge: f64,
    /// A fixture read from a model file: the name its model is kept under in the library's folder, and how
    /// many quarter turns it stood at when it was kept.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub model: String,
    pub turn: u8,
    /// A fixture kept with a zero of its own: the point of its model the zero is on, and what is taken
    /// from it (1 X0 Y0, 2 Z0, 3 both). A job the fixture is put on has its zero there at once.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub zero: Option<[f64; 3]>,
    pub zero_axes: u8,
    /// A fixture read from a model file: its stations after the first (see `fixture::Solid::stations`).
    pub stations: Vec<[f64; 2]>,
}

impl Default for HoldItem {
    fn default() -> Self {
        Self { name: String::new(), group: String::new(), kind: 0, size: [20.0, 15.0], height: 20.0, drop: 0.0, jaw: Jaw::Plain, grip: 12.0, ledge: 0.0, model: String::new(), turn: 0, zero: None, zero_axes: 0, stations: Vec::new() }
    }
}

impl HoldItem {
    /// The heading of things the user has kept themselves.
    pub const OWN: &'static str = "Your own";

    /// What a library starts with: the common kinds and sizes, as typical figures and no one maker's,
    /// to be changed to what is on the shelf.
    pub fn starters() -> Vec<HoldItem> {
        let mut all = Vec::new();
        // ---- vises: by the width of their jaws ----
        // (jaw width, jaw thickness, how much plain jaws usually hold)
        let machine = [(75.0, 16.0, 10.0), (100.0, 20.0, 12.0), (125.0, 22.0, 12.0), (150.0, 25.0, 15.0), (200.0, 30.0, 18.0)];
        for (jaw, group, grip, ledge) in [(Jaw::Plain, "Machine vises, plain jaws", 0.0, 0.0), (Jaw::Step, "Machine vises, step jaws", 3.0, 3.0), (Jaw::Grip, "Machine vises, grip jaws", 1.5, 2.5)] {
            for (wide, thick, plain) in machine {
                // (step and grip jaws are made for the middle sizes)
                if jaw != Jaw::Plain && !(100.0..=150.0).contains(&wide) {
                    continue;
                }
                all.push(HoldItem { name: format!("{:.0} mm vise, {} jaws", wide, jaw.name().to_lowercase()), group: group.into(), kind: 1, size: [wide, thick], jaw, grip: if jaw == Jaw::Plain { plain } else { grip }, ledge, ..Default::default() });
            }
        }
        for (wide, thick) in [(75.0, 14.0), (125.0, 16.0)] {
            all.push(HoldItem { name: format!("Self-centring vise {:.0} mm", wide), group: "Self-centring vises".into(), kind: 1, size: [wide, thick], jaw: Jaw::Grip, grip: 3.0, ledge: 3.0, ..Default::default() });
        }
        for (wide, thick, grip) in [(50.0, 10.0, 6.0), (63.0, 12.0, 8.0)] {
            all.push(HoldItem { name: format!("Toolmaker's vise {:.0} mm", wide), group: "Small vises".into(), kind: 1, size: [wide, thick], jaw: Jaw::Plain, grip, ..Default::default() });
        }
        // ---- clamps: by the size of the stud that holds them down ----
        let clamp = |name: String, group: &str, w: f64, d: f64, h: f64, drop: f64| HoldItem { name, group: group.into(), kind: 0, size: [w, d], height: h, drop, ..Default::default() };
        // (a strap lies across the edge of the stock, with its stud and nut standing above it)
        for (stud, w, long, h) in [(8, 20.0, 60.0, 25.0), (10, 25.0, 80.0, 30.0), (12, 30.0, 100.0, 38.0), (16, 40.0, 125.0, 48.0)] {
            all.push(clamp(format!("Strap clamp M{}, {:.0} x {:.0}", stud, w, long), "Strap clamps", w, long, h, 0.0));
        }
        // (a step clamp rests its tail on a step block: bulkier, and taller)
        for (stud, w, long, h) in [(10, 30.0, 70.0, 35.0), (12, 35.0, 100.0, 45.0), (16, 45.0, 150.0, 60.0)] {
            all.push(clamp(format!("Step clamp M{}, {:.0} x {:.0}", stud, w, long), "Step clamps", w, long, h, 0.0));
        }
        // (an edge clamp pushes on the side of the stock and stays below its top)
        for (stud, w, d, down) in [(8, 25.0, 30.0, 8.0), (10, 32.0, 38.0, 10.0), (12, 40.0, 45.0, 12.0)] {
            all.push(clamp(format!("Edge clamp M{}, low profile", stud), "Edge clamps", w, d, 0.0, down));
        }
        for (size, w, long, h) in [("small", 30.0, 80.0, 50.0), ("medium", 40.0, 110.0, 70.0), ("large", 55.0, 150.0, 95.0)] {
            all.push(clamp(format!("Toggle clamp, {}", size), "Toggle clamps", w, long, h, 0.0));
        }
        // ---- fixtures ----
        for (w, d, t) in [(150.0, 100.0, 15.0), (200.0, 150.0, 20.0), (300.0, 200.0, 20.0), (400.0, 300.0, 25.0), (500.0, 300.0, 25.0)] {
            all.push(HoldItem { name: format!("Fixture plate {:.0} x {:.0} x {:.0}", w, d, t), group: "Fixture plates".into(), kind: 2, size: [w, d], height: t, ..Default::default() });
        }
        all.push(HoldItem { name: "Vacuum plate 300 x 200 x 30".into(), group: "Vacuum and sacrificial".into(), kind: 2, size: [300.0, 200.0], height: 30.0, ..Default::default() });
        all.push(HoldItem { name: "Sacrificial board 300 x 200 x 18".into(), group: "Vacuum and sacrificial".into(), kind: 2, size: [300.0, 200.0], height: 18.0, ..Default::default() });
        all.push(HoldItem { name: "Sacrificial board 600 x 400 x 18".into(), group: "Vacuum and sacrificial".into(), kind: 2, size: [600.0, 400.0], height: 18.0, ..Default::default() });
        all
    }

    /// Bring a library up to date with the standard set: every standard item it does not have by name
    /// is added, and items with no heading (from before there were headings) are given one. Says how
    /// many were added.
    pub fn restore(library: &mut Vec<HoldItem>) -> usize {
        // (the nine it used to start with, whose names have since changed, give way to the new set)
        const OLD: [&str; 5] = ["Strap clamp 20 x 60", "Strap clamp 25 x 100", "Low toe clamp", "Side clamp", "Fixture plate 200 x 150 x 20"];
        library.retain(|h| !(h.group.is_empty() && OLD.contains(&h.name.as_str())));
        let standard = HoldItem::starters();
        let mut added = 0;
        for item in &standard {
            match library.iter_mut().find(|h| h.name == item.name) {
                Some(have) if have.group.is_empty() => have.group = item.group.clone(),
                Some(_) => {}
                None => {
                    library.push(item.clone());
                    added += 1;
                }
            }
        }
        for h in library.iter_mut().filter(|h| h.group.is_empty()) {
            h.group = HoldItem::OWN.into();
        }
        added
    }

    /// Its sizes, said in a line.
    pub fn says(&self) -> String {
        let n = |v: f64| num(v).trim_end_matches('.').to_string();
        match self.kind {
            1 => format!("jaws {} x {} mm", n(self.size[0]), n(self.size[1])),
            2 => format!("{} x {} x {} mm", n(self.size[0]), n(self.size[1]), n(self.height)),
            _ => format!("{} x {} mm", n(self.size[0]), n(self.size[1])),
        }
    }

    /// And what else there is to say of it: how a vise holds, how a clamp stands.
    pub fn more(&self) -> String {
        let n = |v: f64| num(v).trim_end_matches('.').to_string();
        match self.kind {
            1 if self.jaw == Jaw::Plain => format!("plain, {} mm in the jaws", n(self.grip)),
            1 => format!("{} {} mm, ledge {} mm", self.jaw.name().to_lowercase(), n(self.grip), n(self.ledge)),
            2 if !self.model.is_empty() => {
                let zero = if self.zero.is_some() { format!(", with {} on it", ["its zero", "X0 Y0", "Z0", "X0 Y0 Z0"][self.zero_axes.min(3) as usize]) } else { String::new() };
                let stations = if self.stations.is_empty() { String::new() } else { format!(", {} stations", self.stations.len() + 1) };
                format!("from a model file{}{}", zero, stations)
            }
            2 => "under the stock".to_string(),
            _ if self.drop > 0.0 => format!("beside the stock, {} mm down", n(self.drop)),
            _ => format!("on the stock, {} mm high", n(self.height)),
        }
    }

    pub fn kind_name(&self) -> &'static str {
        ["Clamp", "Vise", "Fixture"][self.kind.min(2) as usize]
    }
}

/// The kinds of vise jaw.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Jaw {
    /// Flat faces that hold the stock by a good part of its height, on parallels.
    #[default]
    Plain,
    /// A step cut along the top of each jaw: the stock sits on the steps and is held by the few millimetres above them.
    Step,
    /// Hardened teeth that bite into the bottom millimetre or two of the stock, which sits on a narrow step.
    Grip,
}

impl Jaw {
    pub const ALL: [Jaw; 3] = [Jaw::Plain, Jaw::Step, Jaw::Grip];
    pub fn name(self) -> &'static str {
        match self {
            Jaw::Plain => "Plain",
            Jaw::Step => "Step",
            Jaw::Grip => "Grip",
        }
    }
    /// What such jaws usually hold stock this tall by, and how far their step reaches in under it.
    pub fn usual(self, tall: f64) -> (f64, f64) {
        let (grip, ledge): (f64, f64) = match self {
            Jaw::Plain => (12.0, 0.0),
            Jaw::Step => (3.0, 3.0),
            Jaw::Grip => (1.5, 2.5),
        };
        (grip.min(tall * 0.5).max(0.5), ledge)
    }
}

impl Default for Clamp {
    fn default() -> Self {
        Self { name: "Clamp".into(), at: [0.0, 0.0], size: [20.0, 15.0], height: 20.0, drop: 0.0, vise: 0, far: false, left_right: false, jaw: Jaw::Plain, ledge: 0.0, fixture: false, shape: None }
    }
}

impl Clamp {
    /// A fixture read from a model file, where it stands with the top of the stock at `top`.
    pub fn placed(&self, top: f64) -> Option<fixture::Placed<'_>> {
        self.shape.as_ref().map(|s| s.at(self.span(top).0))
    }

    /// Bring the box of a fixture read from a file back to the size of its model, wherever it has been
    /// moved to. Its underside is never above the top of the stock.
    pub fn fit_shape(&mut self) {
        if let Some(size) = self.shape.as_ref().map(|s| s.size()) {
            self.size = [size[0], size[1]];
            self.height = self.height.min(size[2]);
            self.drop = size[2] - self.height;
        }
    }

    /// Turn a fixture read from a file a quarter turn anticlockwise, seen from above, about its middle.
    pub fn turn_shape(&mut self) {
        let Some(shape) = self.shape.as_mut() else { return };
        let mid = [self.at[0] + self.size[0] / 2.0, self.at[1] + self.size[1] / 2.0];
        shape.turn = (shape.turn + 1) % 4;
        self.fit_shape();
        self.at = [mid[0] - self.size[0] / 2.0, mid[1] - self.size[1] / 2.0];
    }

    /// The box it fills, with the top of the stock at `top`: its least and greatest corner.
    pub fn span(&self, top: f64) -> ([f64; 3], [f64; 3]) {
        // (lowest corner first whatever the signs of its sizes: a box given back to front is still a box)
        let (x, y) = ([self.at[0], self.at[0] + self.size[0]], [self.at[1], self.at[1] + self.size[1]]);
        ([x[0].min(x[1]), y[0].min(y[1]), top - self.drop.max(0.0)], [x[0].max(x[1]), y[0].max(y[1]), (top + self.height).max(top - self.drop.max(0.0) + 0.5)])
    }
}

/// The machine the job runs on, as far as it limits the job: how far its
/// axes travel, and where on its table the stock is.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Machine {
    /// Check the toolpaths against the travel, and draw the table.
    pub on: bool,
    /// How far each axis moves, mm.
    pub travel: [f64; 3],
    /// The stock's front left corner, from the front left of the travel.
    pub stock_at: [f64; 2],
    /// How far the underside of the stock is above the table (a vice, parallels).
    pub raise: f64,
    /// Model the spindle head: move it with the tool and check it against
    /// the clamps, the stock and the Z travel with each tool's length.
    pub head_on: bool,
    /// Diameter of the spindle nose, and how far it stands below the head casting.
    pub nose_dia: f64,
    pub nose_len: f64,
    /// The head casting: how wide it is, and how far back it goes from just in front of the nose.
    pub head: [f64; 2],
    /// The spindle nose's height above the table at the bottom of the Z travel.
    pub nose_min: f64,
    /// From tip to spindle nose, for a tool whose length is not given.
    pub tool_len: f64,
    /// How the axes speed up and slow down, for timing the program.
    pub motion: crate::gcode::timing::Motion,
    /// The stock is held in a vice: its jaws' width along X, their height and their thickness,
    /// and how far up the sides of the stock they stand.
    pub vice: bool,
    pub jaw: [f64; 3],
    pub grip: f64,
    /// The table's own size, where it is bigger than the travel; 0 for the same.
    pub table: [f64; 2],
    /// How far a tool's tip must be above everything when Z is at the top for a tool change.
    pub change_gap: f64,
}

impl Default for Machine {
    fn default() -> Self {
        Self { on: false, travel: [760.0, 400.0, 500.0], stock_at: [300.0, 150.0], raise: 50.0, head_on: false, nose_dia: 90.0, nose_len: 60.0, head: [260.0, 320.0], nose_min: 100.0, tool_len: 120.0, motion: Default::default(), vice: false, jaw: [150.0, 45.0, 25.0], grip: 10.0, table: [0.0, 0.0], change_gap: 25.0 }
    }
}

/// The lines that send a tool to the table's tool setter: each differs from one
/// machine to the next, so they are the user's to write. `{t}` is the tool's
/// number, `{d}` its diameter and `{h}` the tolerance it is checked to.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ToolSetter {
    /// Measures a tool's length and sets its offset.
    pub length: String,
    /// Measures a milling cutter's diameter and sets its offset.
    pub diameter: String,
    /// Checks a tool against its offset and stops if it is broken.
    pub broken: String,
}

impl Default for ToolSetter {
    fn default() -> Self {
        Self { length: "G65 P9851 T{t}".into(), diameter: "G65 P9852 T{t} D{d}".into(), broken: "G65 P9853 T{t} H{h}".into() }
    }
}

/// The rotary axes the machine has, which decide how a tilted toolpath is written.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum RotaryAxes {
    None,
    /// An A axis: the part turns about X, through Y0 Z0, and the program's
    /// coordinates turn with it.
    Four,
    /// A and C with tool centre point control (G43.4): coordinates stay on
    /// the part and the control works out the rest.
    Five,
}

/// One setup put away while another is being worked on.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct SetupData {
    pub name: String,
    pub placement: Placement,
    pub wcs: u32,
    pub program: u32,
    pub ops: Vec<Op>,
    pub clamps: Vec<Clamp>,
    /// Lines of this setup's own: see `Job::lines`.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lines: Vec<Chain>,
    /// The middle of the stock the clamps stand against: see `Job::held_at`.
    pub held_at: Option<[f64; 2]>,
    /// A lathe job's setup: its own turning work, with the profile it is cut to. `None` for a setup of
    /// any other machine, whose toolpaths are `ops`.
    pub turn: Option<turn::TurnJob>,
}

impl Default for SetupData {
    fn default() -> Self {
        Self { name: "Setup 1".into(), placement: Placement::default(), wcs: 54, program: 1000, ops: Vec::new(), clamps: Vec::new(), lines: Vec::new(), held_at: None, turn: None }
    }
}

/// A mark of what a file holds: different whenever its contents are.
pub fn mark_of(bytes: &[u8]) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    bytes.hash(&mut h);
    h.finish() | 1
}

/// Read a drawing or a 3D model from the contents of a file, by its ending.
/// Also gives the height of the top of a model.
pub fn read_file(ext: &str, bytes: &[u8]) -> Result<(Geometry, f64), String> {
    if matches!(ext, "stl" | "obj" | "step" | "stp") {
        // a 3D model: its outline from above becomes the drawing
        let (mesh, circles, notes) = if matches!(ext, "step" | "stp") {
            // a solid from a CAD program: its faces are turned into triangles
            step::load(&String::from_utf8_lossy(bytes)).map(|m| (m.mesh, m.circles, m.notes))?
        } else {
            let mut mesh = mesh::load(ext, bytes)?;
            let mut notes = mesh.repair().notes();
            // these files carry no units: a part a couple of millimetres across was probably not drawn in millimetres
            if let Some((lo, hi)) = mesh.bounds() {
                let size = (hi[0] - lo[0]).max(hi[1] - lo[1]).max(hi[2] - lo[2]);
                if size < 3.0 {
                    notes.push(format!("The model is only {:.2} mm across. If it was drawn in inches or metres, set File units under Properties", size));
                }
            }
            (mesh, Vec::new(), notes)
        };
        let top = mesh.bounds().map_or(0.0, |(_, hi)| hi[2]);
        let mut geometry = mesh::geometry(mesh);
        mesh::snap_holes(&mut geometry, &circles);
        geometry.notes.extend(notes);
        Ok((geometry, top))
    } else {
        Ok((import::load(ext, &String::from_utf8_lossy(bytes))?, 0.0))
    }
}

/// What reloading a job's drawing did to its toolpaths.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Reloaded {
    /// How many outlines given to toolpaths were found again in the new drawing.
    pub found: usize,
    /// The toolpaths that lost an outline they were given: it is not in the new drawing.
    pub lost: Vec<String>,
    /// Outlines and holes in the drawing before and now.
    pub outlines: (usize, usize),
}

/// What a change to the 3D model did to the toolpaths of the setups that look at it from another side.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Repicked {
    /// The toolpaths that lost an outline picked for them, each once, with its setup where the job has more
    /// than one.
    pub lost: Vec<String>,
    /// Each toolpath with outlines in a setup whose outlines it changed: kept with the model as it was, to give
    /// them back when that model is put back.
    pub changed: Vec<PickChange>,
}

/// A face of the 3D model picked for a toolpath: see `Job::outline_face`.
#[derive(Debug, Clone, PartialEq)]
pub struct PickedFace {
    /// The outlines that are its edge and the holes in it, by their numbers in the setup in hand.
    pub outlines: Vec<usize>,
    /// Whether they were added to the drawing, or are among the outlines the setup has traced from the model for
    /// another side.
    pub added: bool,
    /// How many holes in it are not among those outlines, and were left out.
    pub left_out: usize,
    /// The height of the face, if it is level.
    pub level: Option<f64>,
    /// Its edge as points in space, for showing.
    pub edge: Vec<Vec<[f64; 3]>>,
}

/// How a setup looks at the 3D model, which decides the outlines traced for it: the way up and turn they are
/// traced for, and the part it has alone.
pub type View = ((Up, i64), Option<([f64; 2], [f64; 2])>);

/// A toolpath with outlines in a setup whose outlines a change to the 3D model changed: its picks before the
/// change and after it. It is told apart by its key and by how its setup looks at the model, not by place or
/// name, since setups and toolpaths may be added, taken away, moved or renamed before the model is put back.
#[derive(Debug, Clone, PartialEq)]
pub struct PickChange {
    pub key: OpKey,
    /// The key the toolpath had before the change, given back to it with its picks. (A toolpath recorded is given
    /// a key of its own as a face is changed, in the job and in each step kept to undo to, the steps holding the
    /// job's toolpaths with picks of their own: see `Job::keys_of_their_own`)
    pub was: OpKey,
    pub view: View,
    pub before: Vec<usize>,
    pub after: Vec<usize>,
}

/// How the outlines traced for one way of looking at the 3D model changed with it: the number each one had
/// before has now, if it is found again, and how many there are now.
struct Retraced {
    view: View,
    moved: bool,
    map: Vec<Option<usize>>,
    now: usize,
}

/// How the outlines traced for each way of looking at the 3D model changed with it, from `before` to `after`.
fn retraced(before: &[(View, Vec<Chain>)], after: &[(View, Vec<Chain>)]) -> Vec<Retraced> {
    before
        .iter()
        .filter_map(|(view, was)| {
            let (_, now) = after.iter().find(|(v, _)| v == view)?;
            let moved = was != now;
            let map = if moved { match_outlines(was, now) } else { (0..was.len()).map(Some).collect() };
            Some(Retraced { view: *view, moved, map, now: now.len() })
        })
        .collect()
}

/// Where a job keeps its 3D model: in the drawing it is placed from, or in its own if it has not been placed.
fn model_slot(job: &mut Job) -> &mut Option<mesh::Mesh> {
    match job.source.as_mut() {
        Some(s) => &mut s.model,
        None => &mut job.geometry.model,
    }
}

/// Tells a toolpath apart from every other while the program runs, so that what a change to the 3D model did
/// to it can be undone for it alone. Given when the toolpath is made or read from a file; kept by its copies in
/// the setups and in the undo history, though not by a copy made with Copy, which is a toolpath of its own. A
/// face of the model changed gives each toolpath whose picks it changed a key of its own, in the job and in each
/// step kept to undo to, each step's toolpaths having picks of their own; one given back its picks as the change
/// is put back is given back its key with them. Not saved, and never compared: a job is the same job however its
/// toolpaths were told apart.
#[derive(Debug, Clone, Copy)]
pub struct OpKey(u64);

/// Whether a change to the 3D model took every outline picked for a toolpath of a step kept to undo to, to tell
/// of it as the Undo at the top goes back to the step: the job's own are told of as the model is changed. Never
/// compared, like the key.
#[derive(Debug, Clone, Copy, Default)]
pub struct OutlineLost(bool);

impl PartialEq for OutlineLost {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl Default for OpKey {
    /// A new one, for a toolpath just made.
    fn default() -> Self {
        OpKey::fresh()
    }
}

impl PartialEq for OpKey {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

impl OpKey {
    /// A key no toolpath has had.
    fn fresh() -> Self {
        static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
        OpKey(NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed))
    }

    /// Whether both are the key of one toolpath.
    fn is(self, other: OpKey) -> bool {
        self.0 != 0 && self.0 == other.0
    }
}

/// The steps a job has been through, for undoing and redoing changes to
/// it: toolpaths, settings, the drawing, setups, the post. The 3D model is
/// not kept in each step, being big: Undo model change keeps the few
/// changes made to it here.
#[derive(Default)]
pub struct History {
    past: Vec<Job>,
    future: Vec<Job>,
    /// The job as it last was when looked at.
    seen: Option<Job>,
}

impl History {
    /// How many steps back are kept.
    const DEPTH: usize = 100;

    /// The job without its 3D models, which are big.
    fn bare(job: &mut Job) -> Job {
        let placed = job.geometry.model.take();
        let drawn = job.source.as_mut().and_then(|s| s.model.take());
        let copy = job.clone();
        job.geometry.model = placed;
        if let Some(s) = job.source.as_mut() {
            s.model = drawn;
        }
        copy
    }

    /// Put a kept step back, with the models the job has now, and place the part again. A step from before or
    /// after the file's units were changed has its drawing at another size, and the models are made that size
    /// with it. (Before 2026-12-19 they were not: Undo gave the outlines their old size and left the model and
    /// the stock at the new one, and choosing the units again resized the model twice)
    fn restore(job: &mut Job, step: Job) {
        let mut placed = job.geometry.model.take();
        let mut drawn = job.source.as_mut().and_then(|s| s.model.take());
        let k = step.scale / job.scale;
        if k.is_finite() && k > 0.0 && (k - 1.0).abs() > 1e-12 {
            for m in [&mut placed, &mut drawn].into_iter().flatten() {
                m.scale(k);
            }
        }
        *job = step;
        match job.source.as_mut() {
            Some(s) => {
                s.model = drawn;
                job.geometry.model = placed;
                // (placed on a model changed since, what holds the stock may go with it: then the setup in hand is
                // put away as it now is, as the window puts it away, or the job would look changed again at once
                // and what can be redone be lost. A step that placing moves nothing in is given back just as it
                // was kept, its copy of the setup in hand among the setups too, which the window does not put
                // away while it does not show the setups)
                let kept = (!job.setups.is_empty()).then(|| job.in_hand());
                job.place();
                if kept.is_some_and(|k| k != job.in_hand()) {
                    job.store_setup();
                }
            }
            None => job.geometry.model = placed.or(drawn),
        }
    }

    /// Look at the job: if it has changed since it was last looked at, how it
    /// was is kept as a step to go back to. Says whether it had changed.
    pub fn note(&mut self, job: &mut Job) -> bool {
        let now = Self::bare(job);
        match self.seen.take() {
            Some(was) if was != now => {
                self.past.push(was);
                if self.past.len() > Self::DEPTH {
                    self.past.remove(0);
                }
                self.future.clear();
                self.seen = Some(now);
                true
            }
            _ => {
                self.seen = Some(now);
                false
            }
        }
    }

    pub fn can_undo(&self) -> bool {
        !self.past.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.future.is_empty()
    }

    /// Back one step. Says whether there was one.
    pub fn undo(&mut self, job: &mut Job) -> bool {
        // (a change not yet looked at is a step too)
        self.note(job);
        let Some(step) = self.past.pop() else { return false };
        self.future.push(Self::bare(job));
        Self::restore(job, step);
        self.seen = Some(Self::bare(job));
        true
    }

    /// Forward again to what was undone.
    pub fn redo(&mut self, job: &mut Job) -> bool {
        let Some(step) = self.future.pop() else { return false };
        self.past.push(Self::bare(job));
        Self::restore(job, step);
        self.seen = Some(Self::bare(job));
        true
    }
}

/// How the program gets to each station of a fixture that holds the same part more than once.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StationsBy {
    /// A work offset each: G54, G55 and so on, each set at the machine.
    #[default]
    Offsets,
    /// One work offset, with how far each station is from the first added to the program's X and Y.
    Moved,
}

impl StationsBy {
    pub const ALL: [StationsBy; 2] = [StationsBy::Offsets, StationsBy::Moved];
    pub fn name(self) -> &'static str {
        match self {
            StationsBy::Offsets => "A work offset each",
            StationsBy::Moved => "One work offset, coordinates moved",
        }
    }
}

/// The order a program with more than one station works in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StationsOrder {
    /// Each tool does every part before the next tool is called.
    #[default]
    ByTool,
    /// Each part is finished before the next is started.
    ByPart,
}

impl StationsOrder {
    pub const ALL: [StationsOrder; 2] = [StationsOrder::ByTool, StationsOrder::ByPart];
    pub fn name(self) -> &'static str {
        match self {
            StationsOrder::ByTool => "Tool by tool",
            StationsOrder::ByPart => "Part by part",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Job {
    pub name: String,
    pub program: u32,
    pub geometry: Geometry,
    pub ops: Vec<Op>,
    /// Z of the top of the stock.
    pub top: f64,
    /// Height the tool travels at between cuts, above the top.
    pub clearance: f64,
    /// Height feeds start from, above the top.
    pub retract: f64,
    /// Work offset, 54 to 59.
    pub wcs: u32,
    pub coolant: bool,
    /// How much the file's own numbers were multiplied by to give millimetres
    /// (25.4 for a file drawn in inches).
    pub scale: f64,
    /// The drawing or model as it came in (after scaling), before it was
    /// placed. `geometry` is this, turned and moved for the setup in hand.
    pub source: Option<Geometry>,
    pub stock: StockDef,
    /// The stock as placed: opposite corners. `top` is its upper face.
    pub stock_box: Option<([f64; 3], [f64; 3])>,
    /// The setup in hand: its name, how the part sits, and what holds it.
    /// Its toolpaths, work offset and program number are the fields above.
    pub setup_name: String,
    pub placement: Placement,
    pub clamps: Vec<Clamp>,
    /// Lines of the setup in hand's own, beside the drawing: where they are on the part as it was drawn, so
    /// that they stay on it however the setup turns it. They are put after the drawing's outlines each time
    /// the part is placed, in this setup alone, for the toolpaths that name them (`Op::own`): the dovetail
    /// cut under a part is cut to such lines, which are no part of the part.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub lines: Vec<Chain>,
    /// Every setup of the job as last put away, the one in hand among them
    /// at `active` (its own entry is refreshed whenever setups are switched).
    pub setups: Vec<SetupData>,
    pub active: usize,
    /// The way up and turn the outlines were last traced for.
    pub traced: Option<(Up, i64)>,
    /// And the part of the model they were traced for, where it holds more than one (`Placement::only`): `Some(None)`
    /// for the whole model, `None` where that is not known, as in a job just read from a file. Not saved.
    #[serde(skip)]
    pub traced_part: Option<Option<([f64; 2], [f64; 2])>>,
    /// Write curves as arcs (G2 / G3) where the path is one, instead of many short lines.
    pub arcs: bool,
    pub machine: Machine,
    /// How the program is written for the control it runs on.
    pub post: output::PostConfig,
    /// The parts of the post the user has written themselves.
    #[serde(default)]
    pub post_edit: output::PostEdit,
    /// The file the drawing or model came from, a mark of what was in it when
    /// it was read, and how many outlines and holes came from it (any more
    /// were drawn here since). For noticing when the file changes.
    #[serde(default)]
    pub source_file: String,
    #[serde(default)]
    pub source_mark: u64,
    #[serde(default)]
    pub source_chains: usize,
    #[serde(default)]
    pub source_holes: usize,
    /// How many minutes of cutting a tool is good for, for the setup sheet. 0 for not counted.
    #[serde(default)]
    pub tool_life: f64,
    /// Set the feeds from what each move cuts: see [`feeds`].
    #[serde(default)]
    pub feed_opt: feeds::FeedOpt,
    /// How the drawing was turned and moved when it was placed: a point as drawn
    /// goes to this matrix times it, plus this shift. Worked out by `place`.
    #[serde(skip)]
    pub placed_from: Option<([[f64; 2]; 2], [f64; 2])>,
    /// The same in three dimensions, for the model: the matrix and the shift.
    #[serde(skip)]
    pub placed_full: Option<([[f64; 3]; 3], [f64; 3])>,
    /// What the part is made of: an index into [`output::MATERIALS`].
    pub material: usize,
    /// As fast as the machine's spindle turns, rpm.
    pub max_rpm: f64,
    pub rotary: RotaryAxes,
    /// Set when the job is lathe work: the profile and the turning toolpaths.
    /// The milling toolpaths are kept but not posted while it is.
    pub turn: Option<turn::TurnJob>,
    /// Set when the job is for a wire EDM machine: outlines cut through by a wire.
    pub wire: Option<wire::WireJob>,
    /// Set when the job is for a plasma, laser or waterjet table.
    pub torch: Option<torch::TorchJob>,
    /// How this machine's tool setter is called.
    pub setter: ToolSetter,
    /// The tools' offsets as read back from the machine.
    pub measured: Vec<offsets::Measured>,
    /// How far the tool keeps from whatever holds the stock, mm: clamps, vises and fixtures.
    pub hold_clear: f64,
    /// The middle of the stock, across, that the holding devices stand against. When the stock is placed
    /// somewhere else (the zero moved, the part turned) they go with it by as far as its middle has gone.
    pub held_at: Option<[f64; 2]>,
    /// The clamps have just been taken up from a setup that did not say what they stand against.
    /// (Set and cleared here alone; open only so that a job can be made from its defaults elsewhere.)
    #[serde(skip)]
    pub held_unknown: bool,
    /// A fixture that holds the same part at more than one station: how the program gets to each.
    pub stations_by: StationsBy,
    /// And whether each tool does every part before the next is called, or each part is finished in turn.
    pub stations_order: StationsOrder,
    /// Collision detection: whether it is on, and whether collisions hold the program back.
    pub collide: collide::Collide,
}

impl Default for Job {
    fn default() -> Self {
        Self { name: "PART".into(), program: 1000, geometry: Geometry::default(), ops: Vec::new(), top: 0.0, clearance: 10.0, retract: 2.0, wcs: 54, coolant: true, scale: 1.0, source: None, stock: StockDef::default(), stock_box: None, setup_name: "Setup 1".into(), placement: Placement::default(), clamps: Vec::new(), lines: Vec::new(), setups: Vec::new(), active: 0, traced: None, traced_part: None, arcs: true, machine: Machine::default(), post: output::PostConfig::default(), post_edit: output::PostEdit::default(), tool_life: 0.0, source_file: String::new(), source_mark: 0, source_chains: 0, source_holes: 0, feed_opt: feeds::FeedOpt::default(), placed_from: None, placed_full: None, material: 0, max_rpm: 10000.0, rotary: RotaryAxes::None, turn: None, wire: None, torch: None, setter: ToolSetter::default(), measured: Vec::new(), hold_clear: 0.0, held_at: None, held_unknown: false, collide: collide::Collide::default(), stations_by: StationsBy::Offsets, stations_order: StationsOrder::ByTool }
    }
}

impl Job {
    /// The setup in hand, as it would be put away.
    fn in_hand(&self) -> SetupData {
        SetupData { name: self.setup_name.clone(), placement: self.placement, wcs: self.wcs, program: self.program, ops: self.ops.clone(), clamps: self.clamps.clone(), lines: self.lines.clone(), held_at: self.held_at, turn: self.turn.clone() }
    }

    /// The drawing or model a lathe job's profile is taken from: as it came in, not as placed for milling;
    /// and, for a setup that has one part of several (see `Placement::only`), that part of it alone.
    pub fn lathe_source(&self) -> Geometry {
        let src = self.source.as_ref().unwrap_or(&self.geometry);
        let Some((lo, hi)) = self.placement.only else { return src.clone() };
        let own = |x: f64, y: f64| x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1];
        let mut g = Geometry { chains: src.chains.iter().filter(|c| c.bounds().is_some_and(|(a, b)| own((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0))).cloned().collect(), notes: src.notes.clone(), ..Default::default() };
        g.model = src.model.as_ref().map(|m| some_tris(m, &part_tris(m, self.placement.only).unwrap_or_default()));
        // (a part that is a drawing, in a job where another part is a model, has no model of its own)
        g.model = g.model.filter(|m| !m.tris.is_empty());
        g
    }

    /// Whether the job is made from a 3D model.
    fn has_model(&self) -> bool {
        self.source.as_ref().unwrap_or(&self.geometry).model.is_some()
    }

    /// Whether a setup placed so is given outlines of its own, traced from the 3D model for the side it has up
    /// and numbered their own way. A model seen from above is given the drawing's, and so is a flat drawing.
    fn traced_afresh(&self, placement: &Placement) -> bool {
        placement.up != Up::Top && self.has_model()
    }

    /// The side up and the turn the outlines are traced for, as the setup in hand places the part.
    fn traced_for(&self) -> (Up, i64) {
        self.key_of(&self.placement)
    }

    /// The side up and the turn the outlines are traced for, for a setup placed so. Outlines traced for another
    /// are other outlines. (A flat drawing has only its top and its bottom to show, and a turn is the same turn
    /// however many times round it is written)
    fn key_of(&self, placement: &Placement) -> (Up, i64) {
        let up = if self.has_model() || placement.up == Up::Bottom { placement.up } else { Up::Top };
        (up, if up == Up::Top { 0 } else { ((placement.turn.rem_euclid(360.0) * 1000.0).round() as i64).rem_euclid(360_000) })
    }

    /// How a setup placed so looks at the model.
    fn view_of(&self, placement: &Placement) -> View {
        (self.key_of(placement), placement.only)
    }

    /// Outlines traced for another side or turn than they last were are other outlines: the picks of the setup
    /// in hand no longer point at them, and are let go of. So are those of a setup with another side of the model
    /// up that has another part than its outlines were traced for, and is put away before it is placed: placing it
    /// finds them again (see `part_changed`). (A toolpath cut to the setup's own lines is told where they are when
    /// placed, and keeps them. A job saved before 2026-12-19 may have its turn written another way round)
    fn let_go_if_turned(&mut self) {
        let key = self.traced_for();
        let turned = self.traced.is_some_and(|k| k.0 != key.0 || k.1.rem_euclid(360_000) != key.1);
        let other_part = self.traced_afresh(&self.placement) && self.traced_part.is_some_and(|p| p != self.placement.only);
        if self.has_model() && (turned || other_part) {
            for op in self.ops.iter_mut().filter(|o| o.own.is_empty()) {
                op.chains.clear();
            }
        }
        self.traced = Some(key);
        self.traced_part = Some(self.placement.only);
    }

    /// Whether the setup in hand, with another side of the model up, now has another part of the model than its
    /// outlines were traced for, on the same side and turn: a part alone where it had the whole model (Whole
    /// model, under Placement), or the other way. The part's own outlines are among those traced for either.
    fn part_changed(&self) -> bool {
        let key = self.traced_for();
        self.traced_afresh(&self.placement) && self.traced_part.is_some_and(|p| p != self.placement.only) && self.traced.is_some_and(|k| k.0 == key.0 && k.1.rem_euclid(360_000) == key.1)
    }

    /// The outlines the setup in hand has traced from the model, as it was last placed, moved back to where the
    /// model is (turned for its side, not moved to its zero). `None` for a part not placed.
    fn traced_in_hand(&self) -> Option<Vec<Chain>> {
        let (_, t) = self.placed_full?;
        let traced = self.geometry.chains.len().saturating_sub(self.lines.len());
        Some(self.geometry.chains[..traced].iter().map(|c| Chain { pts: c.pts.iter().map(|p| [p[0] - t[0], p[1] - t[1]]).collect(), closed: c.closed }).collect())
    }

    /// Take up a setup's own things: what is not shared by the whole job.
    fn take_up(&mut self, next: SetupData) {
        self.setup_name = next.name;
        self.placement = next.placement;
        // (its toolpaths were given outlines traced for its own side and turn, and placing it traces those
        // again: they are not let go of. Before 2026-12-19 the side last traced was the whole job's, so coming
        // back from a setup with another side up let a model's picked outlines go, and the toolpaths went
        // automatic)
        self.traced = Some(self.traced_for());
        self.traced_part = Some(self.placement.only);
        self.wcs = next.wcs;
        self.program = next.program;
        self.ops = next.ops;
        self.clamps = next.clamps;
        self.lines = next.lines;
        // (what these clamps stand against. A setup put away before that was kept has none: the stock in hand
        // is another setup's, and is not gone by)
        self.held_at = next.held_at;
        self.held_unknown = next.held_at.is_none();
        // (a lathe job's setup has its own turning work. A job that is not a lathe job just now keeps what
        // its setups had as lathe setups, put away, and does not become one by changing setup)
        if self.turn.is_some() {
            if let Some(t) = next.turn {
                self.turn = Some(t);
            }
        }
    }

    /// Bring the list of setups up to date with the one in hand. A job from
    /// before there were setups gets its one setup here.
    pub fn store_setup(&mut self) {
        let mut now = self.in_hand();
        if self.setups.is_empty() {
            self.setups.push(now);
            self.active = 0;
        } else {
            self.active = self.active.min(self.setups.len() - 1);
            if now.turn.is_none() {
                now.turn = self.setups[self.active].turn.take();
            }
            self.setups[self.active] = now;
        }
    }

    /// Put the setup in hand away and take up another.
    pub fn activate(&mut self, index: usize) {
        // (a side or a turn changed and not placed yet lets go of the picks it has made meaningless, as placing
        // it would, before the setup is put away: taken up again, its picks are taken to be its own side's)
        self.let_go_if_turned();
        self.store_setup();
        let Some(next) = self.setups.get(index).cloned() else { return };
        self.active = index;
        self.take_up(next);
        self.place();
    }

    /// A new setup after the others, for the other side of the part: turned
    /// over, on the next work offset, with the next program number.
    pub fn add_setup(&mut self) {
        self.store_setup();
        let n = self.setups.len();
        let flipped = Placement { up: if self.placement.up == Up::Bottom { Up::Top } else { Up::Bottom }, ..self.placement };
        self.setups.push(SetupData {
            name: format!("Setup {}", n + 1),
            placement: flipped,
            wcs: (self.setups.iter().map(|s| s.wcs).max().unwrap_or(53) + 1).min(59),
            program: self.setups.iter().map(|s| s.program).max().unwrap_or(999) + 1,
            ops: Vec::new(),
            clamps: Vec::new(),
            lines: Vec::new(),
            held_at: None,
            // (on a lathe, the other side is the other end: the same bar and machine, the part turned end for
            // end, with no toolpaths yet)
            turn: self.turn.clone().map(|mut t| {
                t.ops.clear();
                t.flip = !t.flip;
                t.rebuild(&self.lathe_source());
                t
            }),
        });
        self.activate(n);
    }

    /// Whether a clamp, standing where it does, is inside the stock anywhere. Touching it is not: a strap
    /// rests on its top and a vise jaw bears on its side.
    pub fn clamp_in_stock(&self, c: &Clamp) -> bool {
        let Some((slo, shi)) = self.stock_box else { return false };
        if c.shape.is_some() {
            // a fixture read from a file: by its shape, not its box. The stock may sit down in a pocket of it
            return self.fixture_under_stock(c).is_some_and(|z| z > slo[2] + 0.01);
        }
        let (lo, hi) = c.span(self.top);
        (0..3).all(|k| lo[k] < shi[k] - 1e-6 && hi[k] > slo[k] + 1e-6)
    }

    /// Move a clamp that is inside the stock out of it, the shortest way: sideways until it bears on the
    /// nearest side, or up until it rests on the top. Says whether it had to be moved.
    pub fn settle_clamp(&mut self, index: usize) -> bool {
        let Some(c) = self.clamps.get(index).cloned() else { return false };
        if !self.clamp_in_stock(&c) {
            return false;
        }
        let Some((slo, shi)) = self.stock_box else { return false };
        if c.shape.is_some() {
            // a fixture read from a file is lowered until the stock sits on it
            if let Some(z) = self.fixture_under_stock(&c) {
                let c = &mut self.clamps[index];
                c.height -= z - slo[2];
                c.fit_shape();
            }
            return true;
        }
        let (lo, hi) = c.span(self.top);
        // how far each way out is: left, right, front, back, and up
        let ways = [hi[0] - slo[0], shi[0] - lo[0], hi[1] - slo[1], shi[1] - lo[1], shi[2] - lo[2]];
        let best = (0..5).min_by(|a, b| ways[*a].total_cmp(&ways[*b])).unwrap_or(4);
        let c = &mut self.clamps[index];
        match best {
            0 => c.at[0] -= ways[0],
            1 => c.at[0] += ways[1],
            2 => c.at[1] -= ways[2],
            3 => c.at[1] += ways[3],
            _ => {
                c.drop = 0.0;
                c.height = c.height.max(1.0);
            }
        }
        true
    }

    /// A vise holding the stock: two jaws of the kind given that bear on its sides, front and back (or left
    /// and right), reaching from below the stock up to what such jaws usually hold it by, so that the rest
    /// of the stock stands clear above them. The two are kept alike and closed on the stock from then on.
    pub fn add_vise(&mut self, left_right: bool, kind: Jaw) -> u32 {
        let (slo, shi) = self.stock_box.unwrap_or(([0.0; 3], [50.0, 50.0, 0.0]));
        let tall = (shi[2] - slo[2]).max(1.0);
        let (grip, ledge) = kind.usual(tall);
        let (a, b) = if left_right { (0, 1) } else { (1, 0) };
        let id = self.clamps.iter().map(|c| c.vise).max().unwrap_or(0) + 1;
        for (far, name) in [(false, "fixed jaw"), (true, "moving jaw")] {
            let mut c = Clamp { name: format!("Vise {} {}", id, name), height: -(tall - grip), drop: tall + 10.0, vise: id, far, left_right, jaw: kind, ledge, ..Default::default() };
            // (wider than the stock, as a vise's jaws are)
            c.size[a] = 25.0;
            c.size[b] = (shi[b] - slo[b]) + 20.0;
            c.at[b] = slo[b] - 10.0;
            self.clamps.push(c);
        }
        self.close_vises();
        id
    }

    /// A fixture plate under the stock: as wide and deep as given, or 20 mm bigger than the stock all round
    /// if nothing is given, and `thick` thick, its top face where the stock's underside is.
    pub fn add_fixture_plate(&mut self, size: Option<[f64; 2]>, thick: f64) {
        let (slo, shi) = self.stock_box.unwrap_or(([0.0; 3], [50.0, 50.0, 0.0]));
        let tall = (shi[2] - slo[2]).max(0.0);
        let size = size.unwrap_or([shi[0] - slo[0] + 40.0, shi[1] - slo[1] + 40.0]);
        let n = self.clamps.iter().filter(|c| c.fixture).count() + 1;
        self.clamps.push(Clamp {
            name: format!("Fixture plate {}", n),
            // (centred under the stock)
            at: [(slo[0] + shi[0] - size[0]) / 2.0, (slo[1] + shi[1] - size[1]) / 2.0],
            size,
            height: -tall,
            drop: tall + thick.max(1.0),
            fixture: true,
            ..Default::default()
        });
    }

    /// How high a fixture read from a file stands anywhere under the stock, or `None` if no part of it is
    /// under the stock at all. (Under the stock but for its very rim, by as much as the shape's heights
    /// are fine: a pocket the stock just fits is not in its way.)
    pub fn fixture_under_stock(&self, c: &Clamp) -> Option<f64> {
        let (slo, shi) = self.stock_box?;
        let in_by = c.shape.as_ref()?.cell() * 1.5;
        c.placed(self.top)?.top_over([slo[0] + in_by, slo[1] + in_by], [shi[0] - in_by, shi[1] - in_by])
    }

    /// A fixture read from a model file: centred under the stock, and raised until the stock sits on it.
    /// A fixture with a pocket the stock fits has the stock down in the pocket.
    pub fn add_fixture_model(&mut self, name: &str, shape: fixture::Solid) -> usize {
        let (slo, shi) = self.stock_box.unwrap_or(([0.0; 3], [50.0, 50.0, 0.0]));
        let tall = (shi[2] - slo[2]).max(0.0);
        let size = shape.size();
        let mut c = Clamp {
            name: if name.trim().is_empty() { format!("Fixture {}", self.clamps.iter().filter(|c| c.fixture).count() + 1) } else { name.trim().to_string() },
            at: [(slo[0] + shi[0] - size[0]) / 2.0, (slo[1] + shi[1] - size[1]) / 2.0],
            size: [size[0], size[1]],
            // (its highest point at the stock's underside, to begin with)
            height: -tall,
            drop: tall + size[2],
            fixture: true,
            shape: Some(shape),
            ..Default::default()
        };
        if let (Some(z), true) = (self.fixture_under_stock(&c), self.stock_box.is_some()) {
            c.height += slo[2] - z;
            c.fit_shape();
        }
        self.clamps.push(c);
        self.clamps.len() - 1
    }

    /// A fixture block beside the stock, to locate it against: a stop or a rail, standing on the same
    /// level as the stock and half as tall.
    pub fn add_fixture_block(&mut self) {
        let (slo, shi) = self.stock_box.unwrap_or(([0.0; 3], [50.0, 50.0, 0.0]));
        let tall = (shi[2] - slo[2]).max(1.0);
        let n = self.clamps.iter().filter(|c| c.fixture).count() + 1;
        self.clamps.push(Clamp { name: format!("Fixture block {}", n), at: [slo[0] - 20.0, slo[1]], size: [20.0, shi[1] - slo[1]], height: -tall / 2.0, drop: tall, fixture: true, ..Default::default() });
    }

    /// Put a clamp, a vise or a fixture kept in the library on this job, where such a thing usually goes.
    pub fn add_held(&mut self, item: &HoldItem) {
        let (slo, shi) = self.stock_box.unwrap_or(([0.0; 3], [50.0, 50.0, 0.0]));
        match item.kind {
            1 => {
                let id = self.add_vise(false, item.jaw);
                // (its jaws as long and thick as the vise's own, centred on the stock)
                for c in self.clamps.iter_mut().filter(|c| c.vise == id) {
                    c.size = [item.size[0].max(1.0), item.size[1].max(1.0)];
                    c.at[0] = (slo[0] + shi[0] - c.size[0]) / 2.0;
                }
                self.set_vise_grip(id, item.grip, item.ledge);
                self.close_vises();
            }
            2 => {
                self.add_fixture_plate(Some(item.size), item.height);
                if let Some(c) = self.clamps.last_mut() {
                    c.name = item.name.clone();
                }
            }
            _ => {
                // on the right-hand edge of the stock, half on; or beside it, if it reaches down
                let mut c = Clamp { name: item.name.clone(), size: item.size, height: item.height, drop: item.drop.max(0.0), ..Default::default() };
                c.at = [if c.drop > 0.0 { shi[0] } else { shi[0] - c.size[0] / 2.0 }, (slo[1] + shi[1] - c.size[1]) / 2.0];
                self.clamps.push(c);
                let k = self.clamps.len() - 1;
                self.settle_clamp(k);
            }
        }
    }

    /// The holding device at `index` as something to keep in the library, under the name given.
    pub fn held_item(&self, index: usize, name: &str) -> Option<HoldItem> {
        let c = self.clamps.get(index)?;
        Some(if c.vise != 0 {
            let (along, thick) = if c.left_right { (1, 0) } else { (0, 1) };
            HoldItem { name: name.into(), group: HoldItem::OWN.into(), kind: 1, size: [c.size[along], c.size[thick]], jaw: c.jaw, grip: self.vise_grip(c.vise), ledge: c.ledge, ..Default::default() }
        } else if let Some(shape) = &c.shape {
            // (with its zero, if the job's zero is on it)
            let (xy, z) = self.zero_on_fixture();
            let axes = if shape.zero.is_some() { xy as u8 + 2 * z as u8 } else { 0 };
            HoldItem { name: name.into(), group: HoldItem::OWN.into(), kind: 2, size: c.size, height: shape.size()[2], model: shape.kept_as(), turn: shape.turn, zero: shape.zero.filter(|_| axes != 0), zero_axes: axes, stations: shape.stations.clone(), ..Default::default() }
        } else if c.fixture {
            let (lo, hi) = c.span(self.top);
            HoldItem { name: name.into(), group: HoldItem::OWN.into(), kind: 2, size: c.size, height: hi[2] - lo[2], ..Default::default() }
        } else {
            HoldItem { name: name.into(), group: HoldItem::OWN.into(), kind: 0, size: c.size, height: c.height, drop: c.drop, ..Default::default() }
        })
    }

    /// Bring every vise jaw up against its side of the stock, where the stock now is. Says whether any moved.
    pub fn close_vises(&mut self) -> bool {
        let Some((slo, shi)) = self.stock_box else { return false };
        let mut moved = false;
        for c in self.clamps.iter_mut().filter(|c| c.vise != 0) {
            let a = if c.left_right { 0 } else { 1 };
            let at = if c.far { shi[a] } else { slo[a] - c.size[a] };
            if (c.at[a] - at).abs() > 1e-9 {
                c.at[a] = at;
                moved = true;
            }
        }
        moved
    }

    /// One jaw of a vise was changed: the other is made the same size and set opposite it, and both are
    /// closed on the stock.
    pub fn sync_vise(&mut self, index: usize) {
        let Some(from) = self.clamps.get(index).cloned().filter(|c| c.vise != 0) else { return };
        let b = if from.left_right { 1 } else { 0 };
        for (k, c) in self.clamps.iter_mut().enumerate() {
            if k != index && c.vise == from.vise {
                (c.size, c.height, c.drop, c.jaw, c.ledge, c.left_right) = (from.size, from.height, from.drop, from.jaw, from.ledge, from.left_right);
                c.at[b] = from.at[b];
            }
        }
        self.close_vises();
    }

    /// How much of the stock's height a vise holds it by: from its underside up to the tops of the jaws.
    pub fn vise_grip(&self, id: u32) -> f64 {
        let low = self.stock_box.map_or(self.top, |b| b.0[2]);
        self.clamps.iter().find(|c| c.vise == id).map_or(0.0, |c| c.span(self.top).1[2] - low)
    }

    /// Set that, and how far the jaws' step reaches in under the stock, on both jaws.
    pub fn set_vise_grip(&mut self, id: u32, grip: f64, ledge: f64) {
        let tall = self.stock_box.map_or(1.0, |b| (b.1[2] - b.0[2]).max(1.0));
        let grip = grip.clamp(0.5, tall);
        for c in self.clamps.iter_mut().filter(|c| c.vise == id) {
            c.height = -(tall - grip);
            c.drop = c.drop.max(tall + 1.0);
            c.ledge = ledge.max(0.0);
        }
    }

    /// Change a vise to another kind of jaw, with what that kind usually holds the stock by.
    pub fn set_jaws(&mut self, id: u32, kind: Jaw) {
        let tall = self.stock_box.map_or(1.0, |b| (b.1[2] - b.0[2]).max(1.0));
        let (grip, ledge) = kind.usual(tall);
        for c in self.clamps.iter_mut().filter(|c| c.vise == id) {
            c.jaw = kind;
        }
        self.set_vise_grip(id, grip, ledge);
    }

    /// Take a clamp away; a vise jaw takes the other jaw of its vise with it.
    /// Where X0 Y0 is, and where Z0 is, in words: with the fixture named, when the zero is a fixture's own.
    pub fn zero_says(&self) -> (String, String) {
        let fixture = self.fixture_zero().and_then(|f| self.clamps.get(f.0)).map(|c| c.name.trim().to_string()).filter(|n| !n.is_empty());
        let on = |name: &str, on_fixture: bool| match (&fixture, on_fixture) {
            (Some(f), true) => format!("On the fixture {}", f),
            _ => name.to_string(),
        };
        (on(self.placement.origin.name(), self.placement.origin == OriginXY::Fixture), on(self.placement.zero.name(), self.placement.zero == ZeroZ::Fixture))
    }

    /// The fixture that holds the same part at more than one station, if one does.
    pub fn stations_on(&self) -> Option<usize> {
        if self.turn.is_some() || self.wire.is_some() || self.torch.is_some() {
            return None;
        }
        self.clamps.iter().position(|c| c.shape.as_ref().is_some_and(|s| !s.stations.is_empty()))
    }

    /// Give the fixture `index` these stations after its first (how far each is from the first, across, as the
    /// fixture now stands), and take them from any other: one fixture holds the job's parts. Says whether it could.
    pub fn set_stations(&mut self, index: usize, across: &[[f64; 2]]) -> bool {
        if self.clamps.get(index).is_none_or(|c| c.shape.is_none()) {
            return false;
        }
        for (k, c) in self.clamps.iter_mut().enumerate() {
            if let Some(shape) = c.shape.as_mut() {
                if k == index {
                    shape.set_stations_across(across);
                } else if !across.is_empty() {
                    shape.stations.clear();
                }
            }
        }
        true
    }

    /// Every station the same part is held at: how far each is from the first, across. The first, at 0 0,
    /// is where the job's own zero is; a job has that one and no more unless a fixture gives it others.
    pub fn stations(&self) -> Vec<[f64; 2]> {
        let mut all = vec![[0.0, 0.0]];
        if let Some(shape) = self.stations_on().and_then(|k| self.clamps[k].shape.as_ref()) {
            all.extend(shape.stations_across());
        }
        all
    }

    /// The stations the program is written for, as the job now is: for each its work offset (54 to 59) and
    /// how far it is from the first. And what is to be said of any that are left out.
    pub fn stations_posted(&self) -> (Vec<(u32, [f64; 2])>, Vec<String>) {
        let first = self.wcs.clamp(54, 59);
        let all = self.stations();
        let mut notes = Vec::new();
        if all.len() < 2 {
            return (vec![(first, [0.0, 0.0])], notes);
        }
        // (the tool upright, on a table that does not turn: the stations are side by side on it)
        let leaning = self.ops.iter().find(|o| o.enabled && (o.tilt_a.abs() > 1e-9 || o.turn_c.abs() > 1e-9 || o.lean.abs() > 1e-9));
        if self.rotary != RotaryAxes::None || leaning.is_some() {
            notes.push(format!("Stations: the program is for the first station only, because {}. The same part at several stations is written for an upright tool on a fixed table", match leaning {
                Some(op) => format!("the toolpath {} has the tool tilted", op.name),
                None => "the job is on a rotary table".to_string(),
            }));
            return (vec![(first, [0.0, 0.0])], notes);
        }
        let moved = self.stations_by == StationsBy::Moved;
        let fit = if moved { all.len() } else { all.len().min((59 - first) as usize + 1) };
        if fit < all.len() {
            notes.push(format!("Stations: only the first {} of {} are in the program, because a work offset each goes from G{} no further than G59. Choose One work offset, coordinates moved, to have them all", fit, all.len(), first));
        }
        if !moved {
            // (a work offset another setup is already set to)
            for (n, setup) in self.setups.iter().enumerate().filter(|(n, _)| *n != self.active) {
                let other = setup.wcs.clamp(54, 59);
                if other > first && ((other - first) as usize) < fit {
                    notes.push(format!("Stations: station {} is on G{}, which is also the work offset of the setup {}", other - first + 1, other, if setup.name.trim().is_empty() { format!("{}", n + 1) } else { setup.name.clone() }));
                }
            }
        }
        // (two stations nearer each other than the stock is wide are not two places)
        if let Some((lo, hi)) = self.stock_box {
            'near: for a in 0..fit {
                for b in a + 1..fit {
                    if (all[a][0] - all[b][0]).abs() < hi[0] - lo[0] - 1e-6 && (all[a][1] - all[b][1]).abs() < hi[1] - lo[1] - 1e-6 {
                        notes.push(format!("Stations: the stock at station {} and at station {} is in the same place: they are nearer each other than the stock is wide", a + 1, b + 1));
                        break 'near;
                    }
                }
            }
        }
        (all[..fit].iter().enumerate().map(|(k, at)| (if moved { first } else { first + k as u32 }, *at)).collect(), notes)
    }

    /// The job with what holds the stock set down again as it stands at every station after the first, seen
    /// from the part: at each station the part is the same, and what is round it is not. A toolpath that keeps
    /// clear of all of it keeps clear at every station.
    pub fn held_at_every_station(&self, stations: &[(u32, [f64; 2])]) -> Job {
        let mut all = self.clone();
        for (k, (_, at)) in stations.iter().enumerate().skip(1) {
            for (n, c) in self.clamps.iter().enumerate() {
                let mut c = c.clone();
                c.at = [c.at[0] - at[0], c.at[1] - at[1]];
                c.name = format!("{} (as it stands at station {})", if c.name.trim().is_empty() { format!("{} {}", if c.shape.is_some() || c.fixture { "fixture" } else { "clamp" }, n + 1) } else { c.name.clone() }, k + 1);
                // (a jaw of a vise there is a jaw of another vise)
                if c.vise != 0 {
                    c.vise += 1000 * k as u32;
                }
                all.clamps.push(c);
            }
        }
        all
    }

    /// The fixture that carries a zero of its own, and where that zero is now, in the program's coordinates.
    pub fn fixture_zero(&self) -> Option<(usize, [f64; 3])> {
        self.clamps.iter().enumerate().find_map(|(k, c)| c.placed(self.top).and_then(|p| p.zero()).map(|z| (k, z)))
    }

    /// Whether X0 Y0, Z0 or both are on a fixture just now: which is asked of the placement, and needs a
    /// fixture that has a zero.
    pub fn zero_on_fixture(&self) -> (bool, bool) {
        let has = self.fixture_zero().is_some();
        (has && self.placement.origin == OriginXY::Fixture, has && self.placement.zero == ZeroZ::Fixture)
    }

    /// Put the zero on a fixture read from a model file, at a point given in the program's coordinates as
    /// they now are: X0 Y0, Z0 or both. From then on it is that point of the fixture, wherever the fixture
    /// goes; `place` moves the part to suit. Says whether there was such a fixture.
    pub fn set_zero_on_fixture(&mut self, index: usize, at: [f64; 3], xy: bool, z: bool) -> bool {
        let top = self.top;
        match self.clamps.get(index).and_then(|c| c.placed(top)).map(|p| p.own3(at)) {
            Some(own) => self.give_fixture_zero(index, own, xy, z),
            None => false,
        }
    }

    /// The same, with the point given on the fixture's own model: what a fixture kept with its zero brings.
    pub fn give_fixture_zero(&mut self, index: usize, own: [f64; 3], xy: bool, z: bool) -> bool {
        if !(xy || z) || self.clamps.get(index).is_none_or(|c| c.shape.is_none()) {
            return false;
        }
        // one fixture carries the zero. What another carried and is not being set now stays where it is,
        // as a picked point
        if let Some((_, p)) = self.fixture_zero().filter(|f| f.0 != index) {
            let (on_xy, on_z) = self.zero_on_fixture();
            if (on_xy && !xy) || (on_z && !z) {
                self.zero_at(p, on_xy && !xy, on_z && !z);
            }
        }
        for (k, c) in self.clamps.iter_mut().enumerate() {
            if let (true, Some(s)) = (k != index, c.shape.as_mut()) {
                s.zero = None;
            }
        }
        let Some(shape) = self.clamps[index].shape.as_mut() else { return false };
        let mut zero = shape.zero.unwrap_or(own);
        if xy {
            (zero[0], zero[1]) = (own[0], own[1]);
            self.placement.origin = OriginXY::Fixture;
        }
        if z {
            zero[2] = own[2];
            self.placement.zero = ZeroZ::Fixture;
        }
        shape.zero = Some(zero);
        true
    }

    pub fn remove_clamp(&mut self, index: usize) {
        // (a fixture that carries the zero does not take it away with it: the zero stays where it is, as a
        // picked point)
        if let Some((_, p)) = self.fixture_zero().filter(|f| f.0 == index) {
            let (xy, z) = self.zero_on_fixture();
            if xy || z {
                self.zero_at(p, xy, z);
            }
        }
        match self.clamps.get(index).map(|c| c.vise) {
            Some(0) => {
                self.clamps.remove(index);
            }
            Some(id) => self.clamps.retain(|c| c.vise != id),
            None => {}
        }
    }

    /// What the view draws besides the clamps' own boxes: the steps that reach in under the stock, as
    /// boxes, and the toothed edges of grip jaws, as lines.
    pub fn jaw_marks(&self) -> (Vec<([f64; 3], [f64; 3])>, Vec<([f64; 3], [f64; 3])>) {
        let (mut steps, mut teeth) = (Vec::new(), Vec::new());
        let low = self.stock_box.map_or(self.top, |b| b.0[2]);
        for c in self.clamps.iter().filter(|c| c.vise != 0) {
            let (lo, hi) = c.span(self.top);
            let a = if c.left_right { 0 } else { 1 };
            // the face that bears on the stock
            let face = if c.far { lo[a] } else { hi[a] };
            if c.ledge > 1e-9 && c.jaw != Jaw::Plain {
                let (mut slo, mut shi) = (lo, hi);
                (slo[a], shi[a]) = if c.far { (face - c.ledge, face) } else { (face, face + c.ledge) };
                shi[2] = low;
                steps.push((slo, shi));
            }
            if c.jaw == Jaw::Grip {
                let (mut p, mut q) = ([lo[0], lo[1], hi[2]], [hi[0], hi[1], hi[2]]);
                (p[a], q[a]) = (face, face);
                teeth.push((p, q));
            }
        }
        (steps, teeth)
    }

    /// The first work offset (G54 to G59) no setup uses yet, if there is one left.
    pub fn free_offset(&self) -> Option<u32> {
        (54..=59).find(|w| !self.setups.iter().enumerate().any(|(k, s)| if k == self.active { self.wcs == *w } else { s.wcs == *w }))
    }

    /// The work offset of each setup, in their order, the one in hand as it is now.
    pub fn offsets_used(&self) -> Vec<u32> {
        if self.setups.is_empty() {
            return vec![self.wcs];
        }
        self.setups.iter().enumerate().map(|(k, s)| if k == self.active { self.wcs } else { s.wcs }).collect()
    }

    /// The work offset `add_setup` gives a new setup: the one after the highest in use, and G59 at most.
    pub fn next_offset(&self) -> u32 {
        (self.offsets_used().into_iter().max().unwrap_or(53) + 1).clamp(54, 59)
    }

    /// A new setup, as `add_setup` makes it, on the work offset given.
    pub fn add_setup_on(&mut self, wcs: u32) {
        self.add_setup();
        self.wcs = wcs.clamp(54, 59);
        self.store_setup();
    }

    /// Take a setup out of the job. The last one stays.
    pub fn remove_setup(&mut self, index: usize) {
        self.let_go_if_turned();
        self.store_setup();
        if self.setups.len() < 2 || index >= self.setups.len() {
            return;
        }
        self.setups.remove(index);
        let next = if index < self.active || self.active >= self.setups.len() { self.active.saturating_sub(1) } else { self.active };
        // (what is in hand may be the one just removed: load afresh without storing it back)
        let take = self.setups[next].clone();
        self.active = next;
        self.take_up(take);
        self.place();
    }

    /// Work out `geometry`, the stock and its top from the drawing as it came
    /// in, the stock allowances and how this setup places the part.
    /// Where a point of the drawing as drawn is once the part is placed.
    pub fn to_placed(&self, p: [f64; 2]) -> [f64; 2] {
        match self.placed_from {
            Some((m, t)) => [m[0][0] * p[0] + m[0][1] * p[1] + t[0], m[1][0] * p[0] + m[1][1] * p[1] + t[1]],
            None => p,
        }
    }

    /// Where on the part as it was drawn a point of the placed part is, in three dimensions.
    pub fn to_drawn3(&self, q: [f64; 3]) -> [f64; 3] {
        match self.placed_full {
            // (the matrix only turns and flips, so the way back is the matrix laid on its side)
            Some((r, t)) => {
                let d = [q[0] - t[0], q[1] - t[1], q[2] - t[2]];
                [0, 1, 2].map(|k| r[0][k] * d[0] + r[1][k] * d[1] + r[2][k] * d[2])
            }
            None => q,
        }
    }

    /// Put the zero at a point of the part as it now stands: X0 Y0 there, Z0 at its height,
    /// or both. The point is kept on the part, so it stays the zero if the setup is turned
    /// afterwards. `place` then moves the part to suit.
    pub fn zero_at(&mut self, at: [f64; 3], xy: bool, z: bool) {
        let drawn = self.to_drawn3(at);
        if xy {
            self.placement.origin = OriginXY::Picked;
            self.placement.picked_xy = drawn;
        }
        if z {
            self.placement.zero = ZeroZ::Picked;
            self.placement.picked_z = drawn;
        }
    }

    /// Turn the work axes a quarter turn (or several, `quarters`) about one of themselves: 0 X, 1 Y, 2 Z,
    /// counter-clockwise seen looking down that axis towards the zero. The part stays as it is and the
    /// axes turn, which is the same as the part turning the other way under them: about Z that changes
    /// Turned, about X or Y it brings another side of the part up. `place` then moves the part to suit.
    pub fn rotate_axes(&mut self, axis: usize, quarters: i32) -> Result<(), String> {
        let q = quarters.rem_euclid(4);
        if q == 0 {
            return Ok(());
        }
        if axis == 2 {
            self.placement.turn = (self.placement.turn - 90.0 * q as f64).rem_euclid(360.0);
            return Ok(());
        }
        let has_model = self.source.as_ref().unwrap_or(&self.geometry).model.is_some();
        if !has_model && q != 2 {
            return Err("A flat drawing has only a top and a bottom: about X or Y it can only be turned right over, by 180".into());
        }
        // how the part stands now: turned about the vertical, after its side was brought up
        let (sin, cos) = self.placement.turn.to_radians().sin_cos();
        let mul = |a: [[f64; 3]; 3], b: [[f64; 3]; 3]| -> [[f64; 3]; 3] { [0, 1, 2].map(|i| [0, 1, 2].map(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum())) };
        let mut r = mul([[cos, -sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]], self.placement.up.rotation());
        // the axes a quarter turn one way is the part a quarter turn the other
        let back = if axis == 0 { [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]] } else { [[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]] };
        for _ in 0..q {
            r = mul(back, r);
        }
        // which side of the part that leaves facing up, and how it is then turned about the vertical
        for up in Up::ALL {
            let side = up.rotation();
            if (0..3).all(|k| (side[2][k] - r[2][k]).abs() < 1e-6) {
                // (what is left once the side is up is a turn about Z: the matrix times the side's own, laid on its side)
                let t = [0, 1].map(|i| (0..3).map(|k| r[i][k] * side[0][k]).sum::<f64>());
                self.placement.up = up;
                self.placement.turn = t[1].atan2(t[0]).to_degrees().rem_euclid(360.0);
                if (self.placement.turn - 360.0).abs() < 1e-9 {
                    self.placement.turn = 0.0;
                }
                return Ok(());
            }
        }
        Err("The part is turned by an odd angle: set Turned to 0, 90, 180 or 270 first, then turn the axes about X or Y".into())
    }

    /// Turn the part about the vertical so that a straight edge of it, from `a` to `b` as it now stands,
    /// runs along X (or along Y). Of the two ways round, the smaller turn is taken.
    pub fn align_axis(&mut self, a: [f64; 3], b: [f64; 3], along_y: bool) -> Result<f64, String> {
        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
        if dx.hypot(dy) < 1e-6 {
            return Err("That edge stands straight up: it cannot point X or Y. Pick an edge that lies across the part".into());
        }
        let mut by = -dy.atan2(dx).to_degrees() + if along_y { 90.0 } else { 0.0 };
        // (an edge has no direction of its own: turned by a half turn more it lies along the axis as well)
        by = (by + 90.0).rem_euclid(180.0) - 90.0;
        self.placement.turn = (self.placement.turn + by).rem_euclid(360.0);
        Ok(by)
    }

    /// The other way: where on the drawing as drawn a point of the placed part is.
    pub fn to_drawn(&self, q: [f64; 2]) -> [f64; 2] {
        match self.placed_from {
            Some((m, t)) => {
                let det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
                if det.abs() < 1e-12 {
                    return q;
                }
                let (x, y) = (q[0] - t[0], q[1] - t[1]);
                [(m[1][1] * x - m[0][1] * y) / det, (m[0][0] * y - m[1][0] * x) / det]
            }
            None => q,
        }
    }

    /// Remember which file the drawing came from and what it held.
    pub fn came_from(&mut self, path: &str, bytes: &[u8]) {
        self.source_file = path.to_string();
        self.source_mark = mark_of(bytes);
        let src = self.source.as_ref().unwrap_or(&self.geometry);
        self.source_chains = src.chains.len();
        self.source_holes = src.holes.len();
    }

    /// The drawing has changed: take a fresh one in place of what came from
    /// the file, keeping the toolpaths, every setting, and whatever was drawn
    /// here since. Each toolpath stays on its outlines where they can be
    /// found again, by where they are and how big, even if they have moved or
    /// changed a little. The steps kept in `history` keep the drawing as it
    /// was, to undo to; picks they made on a 3D model are found again on the
    /// new one.
    pub fn reload(&mut self, mut fresh: Geometry, top: f64, history: &mut History) -> Reloaded {
        // (a change to the job not yet looked at is a step of its own, from before the file was read again)
        history.note(self);
        // (a side or a turn changed and not placed yet lets go of the picks it has made meaningless, as placing it
        // would, before they are looked for in the new drawing)
        self.let_go_if_turned();
        if (self.scale - 1.0).abs() > 1e-12 {
            fresh.scale(self.scale);
        }
        let old = self.source.clone().unwrap_or_else(|| self.geometry.clone());
        let from_file = if self.source_file.is_empty() && self.source_chains == 0 { old.chains.len() } else { self.source_chains.min(old.chains.len()) };
        let holes_from_file = if self.source_file.is_empty() && self.source_holes == 0 { old.holes.len() } else { self.source_holes.min(old.holes.len()) };
        // ---- each outline of the old file, and the one of the new most like it ---------------
        let mut map = match_outlines(&old.chains[..from_file], &fresh.chains);
        map.resize(old.chains.len(), None);
        // ---- what was drawn here since goes on after the new file's outlines -------------------
        let (new_chains, new_holes) = (fresh.chains.len(), fresh.holes.len());
        for (k, c) in old.chains.iter().enumerate().skip(from_file) {
            map[k] = Some(fresh.chains.len());
            fresh.chains.push(c.clone());
        }
        for (k, h) in old.holes.iter().enumerate() {
            match h.chain {
                Some(c) if c >= from_file => fresh.holes.push(Hole { chain: map[c], ..h.clone() }),
                None if k >= holes_from_file => fresh.holes.push(h.clone()),
                _ => {}
            }
        }
        let mut report = Reloaded { outlines: (old.chains.len(), fresh.chains.len()), ..Default::default() };
        // (a setup that looks at a model from another side is given outlines traced for that side, not the
        // drawing's: its picks are found again among those traced from the new model, below)
        let more = self.views_kept(history);
        let before = self.traced_views(&more);
        (report.found, report.lost) = self.renumber(&map, fresh.chains.len());
        if fresh.model.is_some() {
            self.top = top;
        }
        self.source = Some(fresh);
        self.source_chains = new_chains;
        self.source_holes = new_holes;
        self.traced = None;
        self.traced_part = None;
        self.place();
        let after = self.traced_views(&more);
        let retraced = retraced(&before, &after);
        let (found, again) = self.find_picks_again(&retraced, &[], false);
        report.found += found;
        report.lost.extend(again.lost);
        self.find_kept_picks_again(history, &retraced, &[], false);
        // a lathe job is made from the drawing's profile: taken afresh
        if self.turn.is_some() {
            let from = self.lathe_source();
            if let Some(t) = self.turn.as_mut() {
                t.rebuild(&from);
            }
        }
        report
    }

    /// The file was drawn in other units: `to` millimetres to each of them (File units, under Properties). The
    /// drawing and the model as they came in are resized from the units they were taken to be in before, and the
    /// part is placed again. What each setup keeps of places on the part as drawn is resized with them: a zero
    /// picked on the part, and the box of the part a setup has alone. (Before 2026-12-19 these kept their size:
    /// the zero was left off the point picked, and the setup had whatever of the resized model lay in the old
    /// box.) A setup's own lines, which are places on the part too, go with it: a dovetail's stay under the part
    /// where they were, though its sizes are then the resized ones, and its setup is to be made again. Toolpath
    /// depths and feeds are left as they are.
    pub fn set_scale(&mut self, to: f64) {
        let k = to / self.scale;
        if self.source.is_none() {
            self.place();
        }
        if let Some(src) = self.source.as_mut() {
            src.scale(k);
        }
        for p in std::iter::once(&mut self.placement).chain(self.setups.iter_mut().map(|s| &mut s.placement)) {
            p.scale(k);
        }
        for l in self.lines.iter_mut().chain(self.setups.iter_mut().flat_map(|s| s.lines.iter_mut())) {
            l.pts.iter_mut().for_each(|p| *p = [p[0] * k, p[1] * k]);
        }
        // (and the part the outlines in hand were traced for, which is the same part still: its picks stay)
        if let Some(Some(b)) = self.traced_part.as_mut() {
            *b = box_scaled(*b, k);
        }
        self.scale = to;
        self.place();
    }

    /// The middle of an outline of the drawing as it was drawn, which a change to the drawing turns, scales or
    /// mirrors it about (see `draw`): not the middle of the outline as placed, which is somewhere else once the
    /// part is turned, turned over or its zero moved.
    pub fn drawn_middle(&self, index: usize) -> [f64; 2] {
        self.source.as_ref().unwrap_or(&self.geometry).chain_box(index).map_or([0.0, 0.0], |(lo, size)| [lo[0] + size[0] / 2.0, lo[1] + size[1] / 2.0])
    }

    /// Change the drawing the job is made from, as it was drawn, and place the part again. Outlines the change
    /// adds go after the drawing's own, and so in front of the lines of a setup's own (`lines`), which come after
    /// however many outlines the drawing has: a toolpath given one of those lines by hand is moved along with it.
    /// (Before 2026-12-19 it was not, and was left on an outline just added.) A change that takes outlines away
    /// or puts them in another order is made with `redraw`, and says itself where each one went (see
    /// `erase_chain`).
    pub fn draw(&mut self, change: impl FnOnce(&mut Geometry)) {
        let was = self.drawing_len();
        self.redraw(change);
        let now = self.drawing_len();
        if now > was {
            let same: Vec<Option<usize>> = (0..was).map(Some).collect();
            self.renumber(&same, now);
        }
    }

    /// `draw`, leaving every toolpath's picks as they are.
    fn redraw(&mut self, change: impl FnOnce(&mut Geometry)) {
        if self.source.is_none() {
            self.source = Some(self.geometry.clone());
        }
        if let Some(src) = self.source.as_mut() {
            change(src);
        }
        self.place();
    }

    /// How many outlines the drawing has, as it was drawn. A setup that shows the drawing's outlines (see
    /// `shows_drawing`) has them first, by the same numbers, and its own lines after.
    pub fn drawing_len(&self) -> usize {
        self.source.as_ref().unwrap_or(&self.geometry).chains.len()
    }

    /// Whether the setup in hand shows the drawing's outlines, to be drawn on and changed by their numbers. One
    /// that looks at a 3D model from another side does not: its outlines are traced from the model as it lies, and
    /// numbered their own way.
    pub fn shows_drawing(&self) -> bool {
        !self.traced_afresh(&self.placement)
    }

    /// The face of the model that triangle `tri` is part of, as outlines for a toolpath: its edge as seen from
    /// above, with any holes in it. A setup that shows the drawing's outlines has them added to the drawing. One
    /// that looks at the model from another side has outlines of its own instead, traced from the model as it lies:
    /// the part's outline and the holes through it, seen from above. It is given those of them that follow the
    /// face's edge all the way round, and a face whose edge is none of them, such as a step, the floor of a pocket
    /// or a face with a chamfer round it, is refused with a note; a hole in the face that is none of them is left
    /// out, and counted. (Before 2026-12-19 the edge was added to the drawing there too, which such a setup does
    /// not show, and the toolpath was given nothing.) A face that stands upright is only a line from above, and is
    /// refused.
    pub fn outline_face(&mut self, tri: usize) -> Result<PickedFace, String> {
        let model = self.geometry.model.as_ref().ok_or("There is no 3D model to pick a face of")?;
        let tris = model.face_tris(tri);
        if tris.is_empty() {
            return Err("No face there".into());
        }
        let level = model.level_of(&tris);
        let loops = model.outline_of(&tris);
        let span = model.bounds().map_or(0.0, |(lo, hi)| (hi[0] - lo[0]).max(hi[1] - lo[1]));
        let edge: Vec<Vec<[f64; 3]>> = loops.iter().map(|l| l.iter().map(|p| [p[0] as f64, p[1] as f64, p[2] as f64]).collect()).collect();
        // seen from above, on the drawing as drawn, or as placed
        let seen = |drawn: bool| -> Vec<Vec<[f64; 2]>> { edge.iter().map(|l| simplify(&l.iter().map(|p| if drawn { self.to_drawn([p[0], p[1]]) } else { [p[0], p[1]] }).collect::<Vec<_>>(), true, 0.002)).filter(|l| l.len() >= 3).collect() };
        let flat = seen(true);
        let area: f64 = flat.iter().map(|l| Chain { pts: l.clone(), closed: true }.area().abs()).fold(0.0, f64::max);
        if area < 0.01 {
            return Err("That face stands upright: from above it is only a line, with nothing inside it to machine. Pick it from a setup that looks at it, or use Waterline for walls".into());
        }
        if self.traced_afresh(&self.placement) {
            let placed = seen(false);
            return self.face_among_traced(&placed, span).map(|(outlines, left_out)| PickedFace { outlines, added: false, left_out, level, edge });
        }
        // (counted from the drawing's own outlines, which the setup has first: its own lines come after them.
        // Before 2026-12-19 they were counted from after those lines, and a setup with lines of its own had the
        // toolpath given them in place of the face)
        let before = self.drawing_len();
        self.draw(|g| {
            for l in flat {
                g.add_line(l, true);
            }
        });
        Ok(PickedFace { outlines: (before..self.drawing_len()).collect(), added: true, left_out: 0, level, edge })
    }

    /// Of the outlines the setup in hand has traced from the model, those that follow a face's edge all the way
    /// round, `loops` being its edge as placed, seen from above; and how many of the holes in it have none. The
    /// face's own edge, its biggest loop, must be one of them. `span` is how far across the model is as placed.
    fn face_among_traced(&self, loops: &[Vec<[f64; 2]>], span: f64) -> Result<(Vec<usize>, usize), String> {
        let traced = &self.geometry.chains[..self.geometry.chains.len().saturating_sub(self.lines.len())];
        // (the outline nowhere further off the face's edge than outlines are traced, which is two of the cells they
        // are traced on; and the two as big as each other to half a cell all the way round, their sides being traced
        // to less than that. So a face a little in from the outline all the way round, the part being chamfered
        // there, is not taken for it. The outline is looked at from its own side only: a corner sharper than some
        // 30 degrees is traced short of its point by more than two cells, and the face's edge goes on to the point.
        // Until the review of 2026-12-19 the edge had to keep as near the outline, and the face of a part with
        // such a corner was refused)
        let cell = span / 480.0;
        let (near, on_the_whole) = (2.0 * cell + 0.05, 0.5 * cell + 0.01);
        let area = |l: &[[f64; 2]]| Chain { pts: l.to_vec(), closed: true }.area().abs();
        let round = |l: &[[f64; 2]]| (0..l.len()).map(|i| { let (p, q) = (l[i], l[(i + 1) % l.len()]); (q[0] - p[0]).hypot(q[1] - p[1]) }).sum::<f64>();
        let follows = |l: &[[f64; 2]], c: &Chain| c.closed && (area(l) - area(&c.pts)).abs() <= on_the_whole * round(&c.pts);
        let find = |l: &[[f64; 2]]| traced.iter().enumerate().filter(|(_, c)| follows(l, c)).map(|(k, c)| (strays(&c.pts, l, near / 2.0), k)).filter(|(d, _)| *d <= near).min_by(|a, b| a.0.total_cmp(&b.0)).map(|(_, k)| k);
        let outer = (0..loops.len()).max_by(|a, b| area(&loops[*a]).total_cmp(&area(&loops[*b]))).ok_or("No face there")?;
        let Some(own) = find(&loops[outer]) else {
            return Err("That face's edge is not one of this setup's outlines. With another side of the model up they are traced from the model as it lies: the part's outline and the holes through it, seen from above. A step, the floor of a pocket and a face with a chamfer round it are none of them. A toolpath of this setup can be given only those outlines, by a click on one in the view: a face's own edge is added to the drawing only in a setup with the top up, for the toolpaths there".into());
        };
        let mut found = vec![own];
        let mut left_out = 0;
        for (k, l) in loops.iter().enumerate() {
            if k != outer {
                // (a loop that is an outline found already is no hole left out: the two rims of a hole's wall, seen
                // from above, are one outline. Counted as one left out until the review of 2026-12-19)
                match find(l) {
                    Some(c) if !found.contains(&c) => found.push(c),
                    Some(_) => {}
                    None => left_out += 1,
                }
            }
        }
        Ok((found, left_out))
    }

    /// Change the 3D model, as `draw` changes the drawing, keeping each toolpath of a setup that looks at the
    /// model from another side on its outlines, where they are found again among those traced from the model
    /// as it is now: the job's own, and those of each step kept in `history` to undo to, though the change is
    /// not one of its steps. Says which toolpaths of the job lost an outline picked for them, and with `keep`
    /// what was done to them all, to put back. `given` is what an earlier change did, when this puts the model
    /// back as it was before it.
    fn remodel(&mut self, change: impl FnOnce(&mut Geometry), given: &[PickChange], history: &mut History, keep: bool) -> Repicked {
        // (a change to the job not yet looked at is a step of its own, from before the model changed. What was last
        // looked at is then the job as it is, and the job as changed is looked at instead, below)
        history.note(self);
        history.seen = None;
        let more = self.views_kept(history);
        let before = self.traced_views(&more);
        self.draw(change);
        let after = self.traced_views(&more);
        let retraced = retraced(&before, &after);
        let mut done = self.find_picks_again(&retraced, given, false).1;
        if keep {
            self.keys_of_their_own(&mut done.changed);
        }
        done.changed.extend(self.find_kept_picks_again(history, &retraced, given, keep));
        // (the job as it is now is what was last looked at, its setup in hand put away as the window puts it,
        // what holds the stock having gone with the model: undoing at the top skips the change to the model)
        if !self.setups.is_empty() {
            self.store_setup();
        }
        history.seen = Some(History::bare(self));
        done
    }

    /// Put the 3D model back as it was before a change to it, which did `given` to the toolpaths: each toolpath
    /// left as that change left it is given back the outlines it had before, and the others are kept on their
    /// outlines where they are found again; in the steps kept in `history` as well. Says which toolpaths lost an
    /// outline picked for them.
    pub fn put_model_back(&mut self, model: mesh::Mesh, given: &Repicked, history: &mut History) -> Repicked {
        self.remodel(|g| g.model = Some(model), &given.changed, history, false)
    }

    /// Triangles of the model as placed, by their numbers in the model as it came in, which a change to the model
    /// is made to. The numbers are the same, the triangles being in the same order, but for a setup that has one
    /// part of several alone (`Placement::only`): its model holds that part's triangles alone, numbered in turn.
    /// (Before 2026-12-19 its numbers were taken for the whole model's, and another part's face was taken out or
    /// had its holes closed)
    fn face_as_drawn(&self, tris: Vec<usize>) -> Result<Vec<usize>, String> {
        let Some(keep) = self.source.as_ref().and_then(|s| s.model.as_ref()).and_then(|m| part_tris(m, self.placement.only)) else { return Ok(tris) };
        if self.geometry.model.as_ref().map_or(0, |m| m.tris.len()) != keep.len() {
            return Err("The model shown is not the part as it is now: click the face again".into());
        }
        Ok(tris.into_iter().map(|t| keep[t]).collect())
    }

    /// Close the holes in the face of the model that triangle `tri` is part of, so that 3D
    /// toolpaths pass over them instead of going down into them. Returns how many were closed,
    /// and what that did to the toolpaths, those of the steps kept in `history` among them.
    pub fn fill_face_holes(&mut self, tri: usize, history: &mut History) -> Result<(usize, Repicked), String> {
        let model = self.geometry.model.as_ref().ok_or("There is no 3D model")?;
        let tris = model.face_tris(tri);
        if tris.is_empty() {
            return Err("No face there".into());
        }
        if model.outline_of(&tris).len() < 2 {
            return Err("That face has no holes in it to close".into());
        }
        let tris = self.face_as_drawn(tris)?;
        let mut closed = 0;
        let picks = self.remodel(
            |g| {
                if let Some(m) = g.model.as_mut() {
                    closed = m.fill_holes(&tris);
                }
            },
            &[],
            history,
            true,
        );
        Ok((closed, picks))
    }

    /// Take the face of the model that triangle `tri` is part of out of the model. Returns how many triangles
    /// went, and what that did to the toolpaths, those of the steps kept in `history` among them.
    pub fn delete_face(&mut self, tri: usize, history: &mut History) -> Result<(usize, Repicked), String> {
        let model = self.geometry.model.as_ref().ok_or("There is no 3D model")?;
        let tris = model.face_tris(tri);
        if tris.is_empty() {
            return Err("No face there".into());
        }
        if tris.len() >= model.tris.len() {
            return Err(if self.placement.only.is_some() { "That is all there is of this setup's part: nothing of it would be left" } else { "That is the whole model: nothing would be left" }.into());
        }
        let tris = self.face_as_drawn(tris)?;
        let picks = self.remodel(
            |g| {
                if let Some(m) = g.model.as_mut() {
                    m.remove(&tris);
                }
            },
            &[],
            history,
            true,
        );
        Ok((tris.len(), picks))
    }

    /// Join the drawing's open lines where their ends meet, keeping every toolpath on the outlines it was given.
    pub fn join_lines(&mut self, tol: f64) -> usize {
        let mut map = Vec::new();
        let before = self.drawing_len();
        self.redraw(|g| map = g.join_lines(tol));
        let now = self.source.as_ref().map_or(0, |s| s.chains.len());
        self.renumber(&map, now);
        before - self.drawing_len()
    }

    /// Take an outline out of the drawing, and out of every toolpath that was given it.
    pub fn erase_chain(&mut self, index: usize) {
        let mut map = Vec::new();
        self.redraw(|g| map = g.remove_chain(index));
        let now = self.source.as_ref().map_or(0, |s| s.chains.len());
        self.renumber(&map, now);
    }

    /// Run the picks of every toolpath given the drawing's outlines through `map`, old number to new, after
    /// the drawing has changed; `now` is how many outlines it has now. A setup that looks at a 3D model from
    /// another side is given outlines of its own, traced for that side, which the drawing does not change: its
    /// picks are left as they are. So are those of a toolpath cut to the setup's own lines, which is told where
    /// they are when placed. Says how many picks were kept, and which toolpaths lost one, each once.
    fn renumber(&mut self, map: &[Option<usize>], now: usize) -> (usize, Vec<String>) {
        let drawn: Vec<bool> = self.setups.iter().map(|s| !self.traced_afresh(&s.placement)).collect();
        let in_hand = !self.traced_afresh(&self.placement);
        let (active, several) = (self.active, self.setups.len() > 1);
        let (mut found, mut lost) = (0, Vec::new());
        // (the setup in hand, then the others; its own copy among them is put right too, and not counted again)
        let lists = std::iter::once((in_hand, true, self.setup_name.clone(), self.lines.len(), &mut self.ops))
            .chain(self.setups.iter_mut().zip(drawn).enumerate().map(|(k, (s, d))| (d, k != active, s.name.clone(), s.lines.len(), &mut s.ops)));
        for (drawn, counted, setup, lines, ops) in lists {
            if !drawn {
                continue;
            }
            for op in ops.iter_mut().filter(|o| o.own.is_empty()) {
                let gone = repick(op, map, now, lines);
                if counted {
                    found += op.chains.len();
                    if gone {
                        lost.push(said(&op.name, &setup, several));
                    }
                }
            }
        }
        (found, lost)
    }

    /// How each setup with a toolpath on outlines picked for it places the part, the setup in hand's as it is in
    /// hand.
    fn placements_picked(&self) -> Vec<Placement> {
        let picked = |ops: &[Op]| ops.iter().any(|o| o.own.is_empty() && !o.chains.is_empty());
        (0..self.setups.len().max(1))
            .filter_map(|k| match self.setups.get(k).filter(|_| k != self.active) {
                Some(s) => picked(&s.ops).then_some(s.placement),
                None => picked(&self.ops).then_some(self.placement),
            })
            .collect()
    }

    /// The toolpaths that a change to the 3D model left with no outline while the job was kept as a step to undo
    /// to, each once, with its setup where the job has more than one: told of as the step is gone back to, once.
    pub fn take_lost_outlines(&mut self) -> Vec<String> {
        let (active, several) = (self.active, self.setups.len() > 1);
        let mut lost = Vec::new();
        for k in 0..self.setups.len().max(1) {
            let (setup, ops) = match self.setups.get(k).filter(|_| k != active) {
                Some(s) => (&s.name, &s.ops),
                None => (&self.setup_name, &self.ops),
            };
            lost.extend(ops.iter().filter(|o| o.lost.0 && o.chains.is_empty() && o.own.is_empty()).map(|o| said(&o.name, setup, several)));
        }
        for op in self.ops.iter_mut().chain(self.setups.iter_mut().flat_map(|s| s.ops.iter_mut())) {
            op.lost = OutlineLost(false);
        }
        lost
    }

    /// How each setup places the part, the setup in hand's as it is in hand. One for the setup in hand when it is
    /// the only one.
    fn placements(&self) -> Vec<Placement> {
        (0..self.setups.len().max(1)).map(|k| if k == self.active || self.setups.is_empty() { self.placement } else { self.setups[k].placement }).collect()
    }

    /// The outlines `place` gives a setup that looks at the 3D model from another side, traced for it and moved
    /// back to where the model is (turned for its side, not moved to its zero): for each way the job's setups
    /// look at it, and for each way of `more` besides. Taken before and after the model changes, to find each
    /// pick again.
    fn traced_views(&self, more: &[Placement]) -> Vec<(View, Vec<Chain>)> {
        let own = self.placements();
        let mut out: Vec<(View, Vec<Chain>)> = Vec::new();
        if !own.iter().chain(more).any(|p| self.traced_afresh(p)) {
            return out;
        }
        // (each traced on a copy of the job: each of its setups taken up in turn, then the setup in hand placed
        // each other way. A part that could not be placed, with nothing of it left in its box, is told no outlines)
        let mut j = self.clone();
        j.store_setup();
        for (k, p) in own.iter().enumerate().map(|(k, p)| (Some(k), p)).chain(more.iter().map(|p| (None, p))) {
            let view = self.view_of(p);
            if !self.traced_afresh(p) || out.iter().any(|(v, _)| *v == view) {
                continue;
            }
            j.placed_full = None;
            match k {
                Some(k) => j.activate(k),
                None => {
                    j.placement = *p;
                    j.place();
                }
            }
            if let Some(c) = j.traced_in_hand() {
                out.push((view, c));
            }
        }
        out
    }

    /// The ways the setups of the steps kept in `history` with outlines picked place the part, to trace outlines
    /// for them as well: a step's picks were made on outlines traced from the model as it was then.
    fn views_kept(&self, history: &History) -> Vec<Placement> {
        let mut out: Vec<Placement> = Vec::new();
        for p in history.past.iter().chain(&history.future).chain(&history.seen).flat_map(|s| s.placements_picked()) {
            if self.traced_afresh(&p) && !out.iter().any(|q| self.view_of(q) == self.view_of(&p)) {
                out.push(p);
            }
        }
        out
    }

    /// Put the picks of each step kept in `history` on the outlines traced from the model as it is now, as
    /// `find_picks_again` puts the job's own, so that undoing to a step does not put a toolpath on an outline
    /// numbered so on the model as it was; a toolpath left with no outline is marked, to be told of as the step is
    /// gone back to. With `keep`, what was done to the toolpaths of each step is recorded, each toolpath recorded
    /// given a key of its own: the steps hold the job's toolpaths with picks of their own, and each is to be given
    /// back its own when the model is put back. Returns the records.
    fn find_kept_picks_again(&mut self, history: &mut History, retraced: &[Retraced], given: &[PickChange], keep: bool) -> Vec<PickChange> {
        let mut out = Vec::new();
        if retraced.is_empty() {
            return out;
        }
        // (each step is lent the job's model while its picks are found again, to be the job it would be put back
        // as: a step keeps none, the job's being put back with it)
        let mut model = model_slot(self).take();
        for step in history.past.iter_mut().chain(history.future.iter_mut()).chain(history.seen.iter_mut()) {
            *model_slot(step) = model.take();
            // (a side or a turn changed and not placed yet lets go of its picks, as putting the step back would)
            step.let_go_if_turned();
            let (_, mut done) = step.find_picks_again(retraced, given, true);
            if keep {
                step.keys_of_their_own(&mut done.changed);
                out.extend(done.changed);
            }
            model = model_slot(step).take();
        }
        *model_slot(self) = model;
        out
    }

    /// Give each toolpath that `changed` records a key of its own, its copy among the setups the same one, and the
    /// record that key: a record is then taken only by the toolpath it was made for, as the model is put back, and
    /// by the steps made from it since, not by another step's toolpath that had the same key and was not changed
    /// itself, such as one left to find its outlines for itself. The key it had is the record's `was`, to give
    /// back with its picks.
    fn keys_of_their_own(&mut self, changed: &mut [PickChange]) {
        for g in changed {
            let key = OpKey::fresh();
            for op in self.ops.iter_mut().chain(self.setups.iter_mut().flat_map(|s| s.ops.iter_mut())) {
                if op.key.is(g.key) {
                    op.key = key;
                }
            }
            g.key = key;
        }
    }

    /// Give the copy of the setup in hand among the setups the keys of the toolpaths in hand, of which it is a
    /// copy: a job read from a file has given each its own.
    fn keys_to_copy(&mut self) {
        let keys: Vec<OpKey> = self.ops.iter().map(|o| o.key).collect();
        if let Some(s) = self.setups.get_mut(self.active).filter(|s| s.ops.len() == keys.len()) {
            for (op, key) in s.ops.iter_mut().zip(keys) {
                op.key = key;
            }
        }
    }

    /// After the 3D model has changed, put each toolpath of a setup given outlines traced from it back on its
    /// outlines, where they are found again: `retraced` says how the outlines traced for each way of looking at
    /// the model changed. A toolpath that `given` says an earlier change left as it is now is given back what it
    /// had before that change, and the key it had, instead: this change puts the model back. With `mark`, a
    /// toolpath left with no outline is marked as such, to be told of later. Says how many picks were kept, and
    /// what was done.
    fn find_picks_again(&mut self, retraced: &[Retraced], given: &[PickChange], mark: bool) -> (usize, Repicked) {
        self.keys_to_copy();
        let (active, several, lines_in_hand) = (self.active, self.setups.len() > 1, self.lines.len());
        // (each setup's name and view: the setup in hand's from what is in hand)
        let seen: Vec<(String, View)> = (0..self.setups.len().max(1))
            .map(|k| match self.setups.get(k).filter(|_| k != active) {
                Some(s) => (s.name.clone(), self.view_of(&s.placement)),
                None => (self.setup_name.clone(), self.view_of(&self.placement)),
            })
            .collect();
        let (mut found, mut done) = (0, Repicked::default());
        let mut used = vec![false; given.len()];
        for (k, (setup, view)) in seen.iter().enumerate() {
            // (only a setup given outlines traced from the model has had them changed by it)
            let Some(r) = retraced.iter().find(|r| r.view == *view) else { continue };
            let mut taken = vec![false; given.len()];
            // (the setup in hand, and its own copy among the setups, which is not counted again)
            let lists = (k == active).then_some((true, lines_in_hand, &mut self.ops)).into_iter().chain(self.setups.get_mut(k).map(|s| (k != active, s.lines.len(), &mut s.ops)));
            for (counted, lines, ops) in lists {
                // (a record is given to one toolpath of the list)
                let mut took = vec![false; given.len()];
                for op in ops.iter_mut().filter(|o| o.own.is_empty()) {
                    let had = op.chains.clone();
                    let record = given.iter().enumerate().find(|(i, g)| !used[*i] && !took[*i] && g.key.is(op.key) && g.view == *view && g.after == op.chains);
                    let gone = match record {
                        Some((i, g)) => {
                            op.chains = g.before.clone();
                            op.key = g.was;
                            op.lost = OutlineLost(false);
                            took[i] = true;
                            false
                        }
                        None => repick(op, &r.map, r.now, lines),
                    };
                    if gone && mark {
                        op.lost = OutlineLost(true);
                    }
                    if counted {
                        found += op.chains.len();
                        if gone {
                            done.lost.push(said(&op.name, setup, several));
                        }
                        // (every toolpath with outlines where they were traced differently: what it had is given
                        // back as it was when the model is put back, which finding them again the other way, from a
                        // smaller outline to a larger, may not do)
                        if r.moved && !(had.is_empty() && op.chains.is_empty()) {
                            done.changed.push(PickChange { key: op.key, was: op.key, view: *view, before: had, after: op.chains.clone() });
                        }
                    }
                }
                if counted {
                    taken = took;
                }
            }
            // (a record is given to one setup: to its toolpaths in hand and to their copies alike)
            for (i, t) in taken.into_iter().enumerate() {
                used[i] |= t;
            }
        }
        (found, done)
    }

    /// Place the part (see `place`), and name the toolpaths of the setup in hand that lost an outline by it. That
    /// happens when a setup with another side of the model up is given another part of it, the whole model for a
    /// part alone, say: its outlines are traced again and each pick found again among them, and a small feature of
    /// one part, traced finely, can be none of the whole model's outlines, traced more coarsely. (Until the review
    /// of 2026-12-19 such a pick was dropped without a word)
    pub fn place_saying(&mut self) -> Vec<String> {
        let changed = self.part_changed();
        let had: Vec<usize> = self.ops.iter().map(|o| o.chains.len()).collect();
        self.place();
        if !changed {
            return Vec::new();
        }
        let several = self.setups.len() > 1;
        self.ops.iter().zip(had).filter(|(o, had)| o.own.is_empty() && o.chains.len() < *had).map(|(o, _)| said(&o.name, &self.setup_name, several)).collect()
    }

    pub fn place(&mut self) {
        if self.source.is_none() {
            self.source = Some(self.geometry.clone());
        }
        // (a setup with another side of the model up given another part, a part alone or the whole model, has its
        // outlines traced again for that: its picks are found again among them below, by where they are and how
        // big, from the outlines it has now. Before 2026-12-19 the part was no part of what the outlines were
        // traced for, and the picks were kept as they were, pointing at other outlines)
        let part_was = if self.part_changed() { self.traced_in_hand() } else { None };
        let Some(src) = self.source.as_ref() else { return };
        let has_model = src.model.is_some();
        // a flat drawing has only two sides to choose from
        let up = if has_model || self.placement.up == Up::Bottom { self.placement.up } else { Up::Top };
        let (sin, cos) = self.placement.turn.to_radians().sin_cos();
        let side = up.rotation();
        let turn = [[cos, -sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]];
        let mut r = [[0.0; 3]; 3];
        for i in 0..3 {
            for j in 0..3 {
                r[i][j] = (0..3).map(|k| turn[i][k] * side[k][j]).sum();
            }
        }
        let rot = |p: [f64; 3]| [0, 1, 2].map(|k| r[k][0] * p[0] + r[k][1] * p[1] + r[k][2] * p[2]);
        // ---- the part and its stock, where they were drawn ----------------------------
        // (a setup that has one part of several: only what is inside its box is its own)
        let only = self.placement.only;
        let own = |x: f64, y: f64| only.is_none_or(|(lo, hi)| x >= lo[0] && x <= hi[0] && y >= lo[1] && y <= hi[1]);
        let part: Option<std::borrow::Cow<mesh::Mesh>> = src.model.as_ref().map(|m| match part_tris(m, only) {
            None => std::borrow::Cow::Borrowed(m),
            Some(keep) => std::borrow::Cow::Owned(some_tris(m, &keep)),
        });
        let drawn = || match only {
            None => src.bounds(),
            Some(_) => bounds_of(src.chains.iter().filter(|c| c.bounds().is_some_and(|(lo, hi)| own((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0))).flat_map(|c| c.pts.iter().copied()).chain(src.holes.iter().map(|h| h.at).filter(|p| own(p[0], p[1])))),
        };
        let (plo, phi) = match part.as_ref().and_then(|m| m.bounds()) {
            Some(b) => b,
            None => match drawn() {
                Some((lo, hi)) => ([lo[0], lo[1], -self.stock.thickness.max(0.01)], [hi[0], hi[1], 0.0]),
                None => return,
            },
        };
        let st = self.stock;
        let (mut slo, mut shi) = ([plo[0] - st.side.max(0.0), plo[1] - st.side.max(0.0), plo[2] - st.bottom.max(0.0)], [phi[0] + st.side.max(0.0), phi[1] + st.side.max(0.0), phi[2] + st.top.max(0.0)]);
        if st.shape == StockShape::Round {
            // a bar big enough to hold the part's corners
            let (cx, cy) = ((plo[0] + phi[0]) / 2.0, (plo[1] + phi[1]) / 2.0);
            let rad = ((phi[0] - plo[0]).hypot(phi[1] - plo[1])) / 2.0 + st.side.max(0.0);
            (slo[0], slo[1], shi[0], shi[1]) = (cx - rad, cy - rad, cx + rad, cy + rad);
        }
        // ---- turned for this setup ------------------------------------------------------
        let turned = |lo: [f64; 3], hi: [f64; 3]| {
            let (mut a, mut b) = ([f64::MAX; 3], [f64::MIN; 3]);
            for c in 0..8 {
                let p = rot([if c & 1 == 0 { lo[0] } else { hi[0] }, if c & 2 == 0 { lo[1] } else { hi[1] }, if c & 4 == 0 { lo[2] } else { hi[2] }]);
                for k in 0..3 {
                    a[k] = a[k].min(p[k]);
                    b[k] = b[k].max(p[k]);
                }
            }
            (a, b)
        };
        let ((plo, phi), (slo, shi)) = (turned(plo, phi), turned(slo, shi));
        // ---- a zero that is a fixture's own: where that point of the fixture is, before the part is moved.
        // The fixture keeps its place against the middle of the stock across, and against its top up and down ----
        let middle = [(slo[0] + shi[0]) / 2.0, (slo[1] + shi[1]) / 2.0];
        let held = if self.held_unknown { None } else { self.held_at.or(self.stock_box.map(|(lo, hi)| [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0])) };
        let on_fixture = self.clamps.iter().find_map(|c| {
            let off = c.shape.as_ref()?.zero_from_corner()?;
            let held = held.unwrap_or(middle);
            Some([middle[0] + c.at[0] - held[0] + off[0], middle[1] + c.at[1] - held[1] + off[1], shi[2] - c.drop.max(0.0) + off[2]])
        });
        // (asked for on a fixture when no fixture has a zero: the part stays where it last was)
        let last = self.placed_full.map_or([0.0; 3], |p| p.1);
        // ---- and moved so the origin is where it was asked for ----------------------------
        let t = [
            match self.placement.origin {
                OriginXY::AsDrawn => [0.0, 0.0],
                OriginXY::PartCorner => [-plo[0], -plo[1]],
                OriginXY::PartCentre => [-(plo[0] + phi[0]) / 2.0, -(plo[1] + phi[1]) / 2.0],
                OriginXY::StockCorner => [-slo[0], -slo[1]],
                OriginXY::StockCentre => [-(slo[0] + shi[0]) / 2.0, -(slo[1] + shi[1]) / 2.0],
                OriginXY::Picked => {
                    let q = rot(self.placement.picked_xy);
                    [-q[0], -q[1]]
                }
                OriginXY::Fixture => on_fixture.map_or([last[0], last[1]], |p| [-p[0], -p[1]]),
            },
            [match self.placement.zero {
                ZeroZ::AsDrawn => 0.0,
                ZeroZ::StockTop => -shi[2],
                ZeroZ::PartTop => -phi[2],
                ZeroZ::PartBottom => -plo[2],
                ZeroZ::PartCentre => -(plo[2] + phi[2]) / 2.0,
                ZeroZ::Picked => -rot(self.placement.picked_z)[2],
                ZeroZ::Fixture => on_fixture.map_or(last[2], |p| -p[2]),
            }, 0.0],
        ];
        let t = [t[0][0], t[0][1], t[1][0]];
        self.placed_from = Some(([[r[0][0], r[0][1]], [r[1][0], r[1][1]]], [t[0], t[1]]));
        self.placed_full = Some((r, t));
        let at2 = |p: [f64; 2]| {
            let q = rot([p[0], p[1], 0.0]);
            [q[0] + t[0], q[1] + t[1]]
        };
        // (top up: the drawing is the model's outlines seen from above, however the part is turned on the
        // table, and is turned with it. Each outline keeps its number, so what was picked stays picked)
        let upright = up == Up::Top;
        let mut g = match &part {
            // a model seen from another side has other outlines: trace them afresh
            Some(m) if !upright => {
                let mut g = mesh::geometry(m.transformed(r, t));
                g.notes = src.notes.clone();
                g
            }
            _ => {
                let mut g = Geometry { chains: src.chains.clone(), holes: src.holes.clone(), notes: src.notes.clone(), model: None, stock_xy: None, stock_z: None, part_xy: None };
                for c in &mut g.chains {
                    for p in &mut c.pts {
                        *p = at2(*p);
                    }
                }
                for h in &mut g.holes {
                    h.at = at2(h.at);
                }
                g.model = part.as_ref().map(|m| m.transformed(r, t));
                g
            }
        };
        // (the part's own box, turned and moved with it)
        g.part_xy = only.map(|(lo, hi)| {
            let (mut a, mut b) = ([f64::MAX; 2], [f64::MIN; 2]);
            for c in 0..4 {
                let q = at2([if c & 1 == 0 { lo[0] } else { hi[0] }, if c & 2 == 0 { lo[1] } else { hi[1] }]);
                for k in 0..2 {
                    a[k] = a[k].min(q[k]);
                    b[k] = b[k].max(q[k]);
                }
            }
            (a, b)
        });
        let (slo, shi) = ([slo[0] + t[0], slo[1] + t[1], slo[2] + t[2]], [shi[0] + t[0], shi[1] + t[1], shi[2] + t[2]]);
        g.stock_xy = Some(([slo[0], slo[1]], [shi[0], shi[1]]));
        g.stock_z = Some((slo[2], shi[2]));
        // ---- the setup's own lines, after the drawing's and turned and moved as it is; and the toolpaths
        // that are cut to them told where they now are ----
        let first = g.chains.len();
        for line in &self.lines {
            g.chains.push(Chain { pts: line.pts.iter().map(|p| at2(*p)).collect(), closed: line.closed });
        }
        for op in self.ops.iter_mut().filter(|o| !o.own.is_empty()) {
            op.chains = op.own.iter().filter(|k| **k < self.lines.len()).map(|k| first + k).collect();
        }
        self.geometry = g;
        self.stock_box = Some((slo, shi));
        self.top = shi[2];
        // ---- what holds the stock goes with it, across, by as far as the middle of the stock has gone. (Up
        // and down it is measured from the top of the stock already) ----
        let now = [(slo[0] + shi[0]) / 2.0, (slo[1] + shi[1]) / 2.0];
        if let Some(was) = held {
            let by = [now[0] - was[0], now[1] - was[1]];
            if by[0].abs() > 1e-9 || by[1].abs() > 1e-9 {
                for c in &mut self.clamps {
                    c.at = [c.at[0] + by[0], c.at[1] + by[1]];
                }
            }
        }
        self.held_at = Some(now);
        self.held_unknown = false;
        if let Some((was, now)) = part_was.and_then(|was| Some((was, self.traced_in_hand()?))) {
            let map = match_outlines(&was, &now);
            let lines = self.lines.len();
            for op in self.ops.iter_mut().filter(|o| o.own.is_empty()) {
                repick(op, &map, now.len(), lines);
            }
            self.traced_part = Some(self.placement.only);
        }
        // outlines traced from another side are different outlines: picks made before no longer point at them
        self.let_go_if_turned();
    }

    /// The space the tool's tip can reach, in the program's own coordinates:
    /// from the table up, over the whole travel. `None` until a machine is
    /// switched on and the stock placed.
    pub fn envelope(&self) -> Option<([f64; 3], [f64; 3])> {
        let (lo, _) = self.stock_box.filter(|_| self.machine.on)?;
        let m = self.machine;
        let low = [lo[0] - m.stock_at[0], lo[1] - m.stock_at[1], lo[2] - m.raise.max(0.0)];
        Some((low, [low[0] + m.travel[0], low[1] + m.travel[1], low[2] + m.travel[2]]))
    }

    /// How this job's machine speeds up and slows down: the lathe's for a turning job, the mill's otherwise.
    pub fn motion(&self) -> crate::gcode::timing::Motion {
        self.turn.as_ref().map_or(self.machine.motion, |t| t.machine.motion)
    }

    /// How many minutes of cutting the tool with this number is good for:
    /// its own figure, from the first toolpath that gives one, or else the
    /// job's. 0 when neither is given.
    pub fn life_of(&self, tool: u32) -> f64 {
        let own = match &self.turn {
            Some(t) => t.ops.iter().filter(|o| o.enabled && o.tool == tool && !o.kind.is_support()).map(|o| o.tool_life).find(|l| *l > 0.0),
            None => self.ops.iter().filter(|o| o.enabled && o.tool == tool).map(|o| o.tool_life).find(|l| *l > 0.0),
        };
        own.unwrap_or(self.tool_life).max(0.0)
    }

    /// The round bar the stock is, when it is one and stands upright in this
    /// setup: centre and radius.
    pub fn round_stock(&self) -> Option<([f64; 2], f64)> {
        let (lo, hi) = self.stock_box?;
        (self.stock.shape == StockShape::Round && matches!(self.placement.up, Up::Top | Up::Bottom)).then(|| ([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0], (hi[0] - lo[0]).min(hi[1] - lo[1]) / 2.0))
    }
}

/// Each outline of `old` and the one of `fresh` most like it, by where it is and how big: the same feature,
/// moved or changed a little. (The nearest pairs first, each outline of `fresh` going to one of `old` at most)
fn match_outlines(old: &[Chain], fresh: &[Chain]) -> Vec<Option<usize>> {
    let shape = |c: &Chain| bounds_of(c.pts.iter().copied()).map(|(lo, hi)| ([(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0], [hi[0] - lo[0], hi[1] - lo[1]]));
    let shapes: Vec<_> = fresh.iter().map(shape).collect();
    let mut pairs: Vec<(f64, usize, usize)> = Vec::new();
    for (i, a) in old.iter().enumerate() {
        let Some((ca, sa)) = shape(a) else { continue };
        for (j, b) in fresh.iter().enumerate() {
            let Some((cb, sb)) = shapes[j] else { continue };
            if a.closed != b.closed {
                continue;
            }
            let apart = (ca[0] - cb[0]).hypot(ca[1] - cb[1]) + (sa[0] - sb[0]).abs() + (sa[1] - sb[1]).abs();
            // moved or resized by less than half its own size: the same feature, changed
            if apart <= 0.5 * sa[0].hypot(sa[1]) + 1.0 {
                pairs.push((apart, i, j));
            }
        }
    }
    pairs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut map: Vec<Option<usize>> = vec![None; old.len()];
    let mut taken = vec![false; fresh.len()];
    for (_, i, j) in pairs {
        if map[i].is_none() && !taken[j] {
            map[i] = Some(j);
            taken[j] = true;
        }
    }
    map
}

/// A toolpath's picks run through `map`, old outline number to new, where there are `now` outlines now. A pick
/// just past the outlines is one of the setup's `lines` own lines, which come after however many outlines there
/// are now; one past those points at nothing, and is lost. Says whether a pick was lost.
fn repick(op: &mut Op, map: &[Option<usize>], now: usize, lines: usize) -> bool {
    let mut lost = false;
    op.chains = op
        .chains
        .iter()
        .filter_map(|c| {
            let to = if *c < map.len() {
                map[*c]
            } else if *c - map.len() < lines {
                Some(now + (*c - map.len()))
            } else {
                None
            };
            lost |= to.is_none();
            to
        })
        .collect();
    op.chains.dedup();
    lost
}

/// A toolpath named where it is said to have lost an outline: with its setup, when the job has more than one.
fn said(op: &str, setup: &str, several: bool) -> String {
    if several {
        format!("{op} in {setup}")
    } else {
        op.to_string()
    }
}

/// Whether the straight move from `a` to `b` passes over the box `lo..hi`.
fn crosses_box(a: [f64; 2], b: [f64; 2], lo: [f64; 2], hi: [f64; 2]) -> bool {
    // clip the move against the box, side by side
    let (mut t0, mut t1) = (0.0f64, 1.0f64);
    for k in 0..2 {
        let d = b[k] - a[k];
        if d.abs() < 1e-12 {
            if a[k] < lo[k] || a[k] > hi[k] {
                return false;
            }
        } else {
            let (mut u, mut v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
            if u > v {
                std::mem::swap(&mut u, &mut v);
            }
            t0 = t0.max(u);
            t1 = t1.min(v);
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

// ---- the distance map ---------------------------------------------------------------

/// Signed distance to the edges of a set of closed outlines, on a grid of
/// points. Negative inside (even-odd, so an outline inside another is an island).
pub struct Field {
    pub origin: [f64; 2],
    pub cell: f64,
    pub nx: usize,
    pub ny: usize,
    pub d: Vec<f32>,
}

impl Field {
    /// `margin` is how far outside the outlines paths will be wanted.
    pub fn new(outlines: &[&Chain], margin: f64, resolution: usize) -> Option<Field> {
        let (lo, hi) = bounds_of(outlines.iter().flat_map(|c| c.pts.iter().copied()))?;
        let span = (hi[0] - lo[0]).max(hi[1] - lo[1]) + 2.0 * margin;
        let cell = (span / resolution.clamp(40, 1200) as f64).max(1e-4);
        let pad = margin + 3.0 * cell;
        let origin = [lo[0] - pad, lo[1] - pad];
        let nx = ((hi[0] - lo[0] + 2.0 * pad) / cell).ceil() as usize + 1;
        let ny = ((hi[1] - lo[1] + 2.0 * pad) / cell).ceil() as usize + 1;
        // edges, thinned to what the grid can resolve
        let mut segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
        for c in outlines {
            let pts = simplify(&c.pts, c.closed, cell * 0.02);
            let n = pts.len();
            let last = if c.closed { n } else { n.saturating_sub(1) };
            for i in 0..last {
                segs.push((pts[i], pts[(i + 1) % n]));
            }
        }
        if segs.is_empty() {
            return None;
        }
        let mut d = vec![0.0f32; nx * ny];
        let mut crossings: Vec<f64> = Vec::new();
        for j in 0..ny {
            let y = origin[1] + j as f64 * cell;
            // where this row crosses the outlines, for inside / outside
            crossings.clear();
            for c in outlines.iter().filter(|c| c.closed) {
                let n = c.pts.len();
                for i in 0..n {
                    let (a, b) = (c.pts[i], c.pts[(i + 1) % n]);
                    if (a[1] > y) != (b[1] > y) {
                        crossings.push(a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]));
                    }
                }
            }
            crossings.sort_by(|a, b| a.total_cmp(b));
            let mut k = 0;
            for i in 0..nx {
                let x = origin[0] + i as f64 * cell;
                while k < crossings.len() && crossings[k] < x {
                    k += 1;
                }
                let mut best = f64::MAX;
                for (a, b) in &segs {
                    let v = seg_dist2([x, y], *a, *b);
                    if v < best {
                        best = v;
                    }
                }
                let dist = best.sqrt();
                d[j * nx + i] = if k % 2 == 1 { -dist } else { dist } as f32;
            }
        }
        Some(Field { origin, cell, nx, ny, d })
    }

    pub fn min(&self) -> f64 {
        self.d.iter().copied().fold(f32::MAX, f32::min) as f64
    }

    /// The distance at the grid point nearest `p`; far outside the map, a long way off.
    pub fn at(&self, p: [f64; 2]) -> f64 {
        let (i, j) = (((p[0] - self.origin[0]) / self.cell).round(), ((p[1] - self.origin[1]) / self.cell).round());
        if i < 0.0 || j < 0.0 || i as usize >= self.nx || j as usize >= self.ny {
            return 1e9;
        }
        self.d[j as usize * self.nx + i as usize] as f64
    }

    /// The closed lines on which the distance equals `level`.
    pub fn contours(&self, level: f64) -> Vec<Chain> {
        let (nx, ny) = (self.nx, self.ny);
        let g = |i: usize, j: usize| self.d[j * nx + i] as f64 - level;
        // a crossing sits on a grid edge; edges are numbered so both squares sharing one agree
        let h_edge = |i: usize, j: usize| 2 * (j * nx + i);
        let v_edge = |i: usize, j: usize| 2 * (j * nx + i) + 1;
        let mut pos: HashMap<usize, [f64; 2]> = HashMap::new();
        let mut links: HashMap<usize, Vec<usize>> = HashMap::new();
        let cross = |a: f64, b: f64| if (a - b).abs() < 1e-12 { 0.5 } else { (a / (a - b)).clamp(0.0, 1.0) };
        for j in 0..ny.saturating_sub(1) {
            for i in 0..nx.saturating_sub(1) {
                let (a, b, c, dd) = (g(i, j), g(i + 1, j), g(i + 1, j + 1), g(i, j + 1));
                let idx = usize::from(a < 0.0) | usize::from(b < 0.0) << 1 | usize::from(c < 0.0) << 2 | usize::from(dd < 0.0) << 3;
                if idx == 0 || idx == 15 {
                    continue;
                }
                let (x0, y0) = (self.origin[0] + i as f64 * self.cell, self.origin[1] + j as f64 * self.cell);
                let bottom = (h_edge(i, j), [x0 + cross(a, b) * self.cell, y0]);
                let top = (h_edge(i, j + 1), [x0 + cross(dd, c) * self.cell, y0 + self.cell]);
                let left = (v_edge(i, j), [x0, y0 + cross(a, dd) * self.cell]);
                let right = (v_edge(i + 1, j), [x0 + self.cell, y0 + cross(b, c) * self.cell]);
                let centre_in = (a + b + c + dd) / 4.0 < 0.0;
                let pairs: &[((usize, [f64; 2]), (usize, [f64; 2]))] = match idx {
                    1 | 14 => &[(left, bottom)],
                    2 | 13 => &[(bottom, right)],
                    3 | 12 => &[(left, right)],
                    4 | 11 => &[(right, top)],
                    6 | 9 => &[(bottom, top)],
                    7 | 8 => &[(left, top)],
                    5 if centre_in => &[(bottom, right), (top, left)],
                    5 => &[(left, bottom), (right, top)],
                    10 if centre_in => &[(left, bottom), (right, top)],
                    _ => &[(bottom, right), (top, left)],
                };
                for (p, q) in pairs {
                    pos.insert(p.0, p.1);
                    pos.insert(q.0, q.1);
                    links.entry(p.0).or_default().push(q.0);
                    links.entry(q.0).or_default().push(p.0);
                }
            }
        }
        // walk the crossings into loops, in a steady order so the output does not shuffle
        let mut keys: Vec<usize> = links.keys().copied().collect();
        keys.sort_unstable();
        let mut used: std::collections::HashSet<usize> = std::collections::HashSet::new();
        let mut out = Vec::new();
        for start in keys {
            if used.contains(&start) {
                continue;
            }
            let mut pts = vec![pos[&start]];
            used.insert(start);
            let (mut prev, mut cur) = (start, start);
            let mut closed = false;
            loop {
                let next = links[&cur].iter().copied().find(|n| *n != prev && (!used.contains(n) || *n == start));
                match next {
                    Some(n) if n == start => {
                        closed = pts.len() > 2;
                        break;
                    }
                    Some(n) => {
                        used.insert(n);
                        pts.push(pos[&n]);
                        prev = cur;
                        cur = n;
                    }
                    None => break,
                }
            }
            if pts.len() >= 3 {
                out.push(Chain { pts: simplify(&pts, closed, 0.004), closed });
            }
        }
        out
    }
}

/// Drop points that lie within `tol` of the line through their neighbours.
pub fn simplify(pts: &[[f64; 2]], closed: bool, tol: f64) -> Vec<[f64; 2]> {
    if pts.len() < 4 {
        return pts.to_vec();
    }
    fn dp(pts: &[[f64; 2]], tol2: f64, keep: &mut Vec<[f64; 2]>) {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        let (mut worst, mut at) = (0.0, 0);
        for (i, p) in pts.iter().enumerate().skip(1).take(pts.len().saturating_sub(2)) {
            let d = seg_dist2(*p, a, b);
            if d > worst {
                worst = d;
                at = i;
            }
        }
        if worst > tol2 && at > 0 {
            dp(&pts[..=at], tol2, keep);
            dp(&pts[at..], tol2, keep);
        } else {
            keep.push(b);
        }
    }
    let mut out = vec![pts[0]];
    if closed {
        // split at the point farthest from the start so both halves have real ends
        let far = (1..pts.len())
            .max_by(|a, b| {
                let d = |i: usize| (pts[i][0] - pts[0][0]).powi(2) + (pts[i][1] - pts[0][1]).powi(2);
                d(*a).total_cmp(&d(*b))
            })
            .unwrap_or(pts.len() / 2);
        dp(&pts[..=far], tol * tol, &mut out);
        let mut rest: Vec<[f64; 2]> = pts[far..].to_vec();
        rest.push(pts[0]);
        dp(&rest, tol * tol, &mut out);
        out.pop(); // the start again
    } else {
        dp(pts, tol * tol, &mut out);
    }
    out
}

// ---- toolpaths ---------------------------------------------------------------------

/// A horizontal path the tool follows at each depth.
#[derive(Debug, Clone, PartialEq)]
pub struct Path2 {
    pub pts: Vec<[f64; 2]>,
    pub closed: bool,
}

/// What one operation will do, before it is written as G-code.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Plan {
    /// Paths cut at every depth, in order.
    pub paths: Vec<Path2>,
    /// Paths that rise and fall, each cut once (3D toolpaths).
    pub paths3: Vec<Vec<[f64; 3]>>,
    /// Holes to drill, in order.
    pub holes: Vec<[f64; 2]>,
    pub depths: Vec<f64>,
    /// Why nothing could be planned, or something the user should know.
    pub note: Option<String>,
    /// For each 3D path: the height to travel at to the next one, when that
    /// can be lower than the retract height.
    pub hops: Vec<Option<f64>>,
    /// For each flat path: the arcs it is entered and left by.
    pub leads: Vec<Option<Lead>>,
    /// Things the user should know that did not stop the toolpath.
    pub warnings: Vec<String>,
    /// For each flat path cut with the control's cutter compensation: where the
    /// straight move onto it begins, and where the one off it ends.
    pub comp_leads: Vec<Option<([f64; 2], [f64; 2])>>,
    /// For each flat path: begun after a lift over what holds the stock, in the middle of a cut, and so
    /// entered down a ramp along itself whether or not the toolpath asks for ramps.
    pub ramp_in: Vec<bool>,
    /// Paths with the tool's direction at every point: x, y, z, then the A
    /// and C angles in degrees. Unless `on_part`, positions are in the tool's
    /// own frame, where it stands upright.
    pub paths5: Vec<Vec<[f64; 5]>>,
    /// The positions of `paths5` are on the part as it was drawn.
    pub on_part: bool,
    /// In the tool's frame: the height feeding starts from, and the height to travel at.
    pub retract5: f64,
    pub clear5: f64,
}

/// The way into and out of a closed contour: a quarter circle either side of
/// its start, on the side away from the part.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lead {
    /// Where the tool comes down.
    pub from: [f64; 2],
    pub centre: [f64; 2],
    /// Where it lifts off.
    pub to: [f64; 2],
}

/// Where beside the stock a tool may come down: off the stock, and clear of whatever holds it. A job says
/// this of each of its toolpaths (see `plan_oriented`), for choosing where a contour round the outside of a
/// part begins: its lead-in had better come down in the open than in stock that is still there.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Open {
    /// The stock's footprint: its box, and for a round bar standing upright its middle and radius.
    pub stock: ([f64; 2], [f64; 2]),
    pub bar: Option<([f64; 2], f64)>,
    /// The tool's radius.
    pub r: f64,
    /// Where the middle of the tool may not be at all: each holding device the toolpath goes deep enough to
    /// meet, the jaws and the body of the machine's own vise among them, grown by the tool and by how far
    /// tools are to stay away; and what the stock sits on, where the tool at its lowest would be in it.
    pub held: Vec<([f64; 2], [f64; 2])>,
    /// Those of them that nothing is known of what is behind: clamps and jaws. No place off the stock that
    /// has one of these between it and the stock is open (see `in_the_way`).
    pub behind: Vec<([f64; 2], [f64; 2])>,
    /// How far the machine travels in X and Y, where the job knows: the middle of the tool stays inside it.
    pub travel: Option<([f64; 2], [f64; 2])>,
}

impl Open {
    /// What `job` knows of where the tool of `op` may come down. `None` when it does not know where its stock
    /// is; and when the same part is cut at more than one station, where the one program is run at each and
    /// what stands beside the part is different at each.
    pub fn of(job: &Job, op: &Op) -> Option<Open> {
        if job.stations_posted().0.len() > 1 {
            return None;
        }
        let stock = job.stock_box.map(|(lo, hi)| ([lo[0], lo[1]], [hi[0], hi[1]])).or(job.geometry.stock_xy)?;
        let r = (op.diameter / 2.0).max(0.01);
        let (lowest, keep) = (job.top - op.depth.max(0.0), job.hold_clear.max(0.0));
        // (as far from the side of anything as the program is checked for afterwards: see `collide::keep_out`)
        let grow = r + keep + 0.05;
        let grown = |lo: [f64; 3], hi: [f64; 3]| ([lo[0] - grow, lo[1] - grow], [hi[0] + grow, hi[1] + grow]);
        let (mut held, mut behind) = (Vec::new(), Vec::new());
        for c in &job.clamps {
            let (lo, hi) = c.span(job.top);
            if c.fixture {
                // what the stock sits on is under the cut, not beside it: in the way only of a tool that would go into it
                if lowest < hi[2] - 1e-6 {
                    held.push(grown(lo, hi));
                }
            } else if lowest < hi[2] + keep {
                held.push(grown(lo, hi));
                behind.push(grown(lo, hi));
            }
        }
        // The vise of the machine itself (Machine, A vise) is none of the job's holding devices: a jaw against
        // the front of the stock and one against the back, just where off the stock is on those two sides,
        // and its body under them.
        for (k, (_, lo, hi)) in job.vice_boxes().into_iter().enumerate() {
            if lowest < hi[2] + keep {
                held.push(grown(lo, hi));
                if k < 2 {
                    behind.push(grown(lo, hi));
                }
            }
        }
        let travel = job.envelope().map(|(lo, hi)| ([lo[0], lo[1]], [hi[0], hi[1]]));
        Some(Open { stock, bar: job.round_stock(), r, held, behind, travel })
    }

    /// Whether the middle of the tool may not be at `q`: something that holds the stock is in the way there,
    /// or stands between there and the stock, or the machine does not travel that far. `slack` makes
    /// everything that much bigger: for looking along a move at places twice that far apart.
    pub fn in_the_way(&self, q: [f64; 2], slack: f64) -> bool {
        if self.held.iter().any(|(lo, hi)| q[0] > lo[0] - slack && q[0] < hi[0] + slack && q[1] > lo[1] - slack && q[1] < hi[1] + slack) {
            return true;
        }
        if self.travel.is_some_and(|(lo, hi)| q[0] < lo[0] + slack || q[0] > hi[0] - slack || q[1] < lo[1] + slack || q[1] > hi[1] - slack) {
            return true;
        }
        // Behind a clamp, off the stock, is where its heel and its stud stand, and behind a jaw the rest of
        // the vise. The job knows nothing of either: so no place off the stock is open that has one of them
        // between it and the stock, however far out it is. Between, that is, on the straight way from the
        // place to the nearest of the stock and a tool's radius on into it: a clamp that stops short of the
        // stock's edge by less than a tool could pass has no way round it over the stock either.
        let near = match self.bar {
            Some((c, radius)) => {
                let out = (q[0] - c[0]).hypot(q[1] - c[1]);
                if out <= radius { q } else { [c[0] + (q[0] - c[0]) * radius / out, c[1] + (q[1] - c[1]) * radius / out] }
            }
            None => [q[0].max(self.stock.0[0]).min(self.stock.1[0]), q[1].max(self.stock.0[1]).min(self.stock.1[1])],
        };
        let out = (q[0] - near[0]).hypot(q[1] - near[1]);
        if out < 1e-9 {
            return false;
        }
        let into = [near[0] + (near[0] - q[0]) / out * self.r, near[1] + (near[1] - q[1]) / out * self.r];
        self.behind.iter().any(|(lo, hi)| crosses_box(q, into, [lo[0] - slack, lo[1] - slack], [hi[0] + slack, hi[1] + slack]))
    }

    /// Whether a holding device, what is behind one, or the end of the machine's travel is in the way of the
    /// middle of the tool at `q`.
    pub fn held_at(&self, q: [f64; 2]) -> bool {
        self.in_the_way(q, 0.0)
    }

    /// How far the edge of the tool is from the stock with its middle at `q`, seen from above: nothing or more
    /// when the whole tool is off the stock, less than nothing when some of it is over the stock.
    pub fn gap(&self, q: [f64; 2]) -> f64 {
        let off = match self.bar {
            Some((c, radius)) => (q[0] - c[0]).hypot(q[1] - c[1]) - radius,
            None => {
                let (lo, hi) = self.stock;
                let (dx, dy) = ((lo[0] - q[0]).max(q[0] - hi[0]), (lo[1] - q[1]).max(q[1] - hi[1]));
                if dx <= 0.0 && dy <= 0.0 { dx.max(dy) } else { dx.max(0.0).hypot(dy.max(0.0)) }
            }
        };
        off - self.r
    }
}


/// One move of a path once curves have been found in it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Move {
    Line([f64; 2]),
    Arc { to: [f64; 2], centre: [f64; 2], ccw: bool },
}

/// Find the arcs in a run of points. `pts[0]` is where the tool already is;
/// the moves returned visit the rest. A stretch of at least four points that
/// lie on one circle to within `tol` becomes a single arc.
pub fn fit_arcs(pts: &[[f64; 2]], tol: f64) -> Vec<Move> {
    let mut out = Vec::new();
    let n = pts.len();
    let mut i = 0;
    while i + 1 < n {
        let mut best: Option<(usize, [f64; 2], bool)> = None;
        let mut j = i + 3;
        while j < n && j - i <= 240 {
            let (a, m, b) = (pts[i], pts[(i + j) / 2], pts[j]);
            // the circle through the two ends and the middle
            let d = 2.0 * (a[0] * (m[1] - b[1]) + m[0] * (b[1] - a[1]) + b[0] * (a[1] - m[1]));
            if d.abs() < 1e-9 {
                break;
            }
            let (sa, sm, sb) = (a[0] * a[0] + a[1] * a[1], m[0] * m[0] + m[1] * m[1], b[0] * b[0] + b[1] * b[1]);
            let c = [(sa * (m[1] - b[1]) + sm * (b[1] - a[1]) + sb * (a[1] - m[1])) / d, (sa * (b[0] - m[0]) + sm * (a[0] - b[0]) + sb * (m[0] - a[0])) / d];
            let r = (a[0] - c[0]).hypot(a[1] - c[1]);
            if !(0.2..=2000.0).contains(&r) {
                break;
            }
            let ccw = (a[0] - c[0]) * (m[1] - c[1]) - (a[1] - c[1]) * (m[0] - c[0]) > 0.0;
            // every point, and the middle of every step between them, on the circle; always turning the same way
            let mut ok = true;
            let mut swept = 0.0;
            for k in i..j {
                let (p, q) = (pts[k], pts[k + 1]);
                let mid = [(p[0] + q[0]) / 2.0, (p[1] + q[1]) / 2.0];
                let turn = ((p[0] - c[0]) * (q[1] - c[1]) - (p[1] - c[1]) * (q[0] - c[0])).atan2((p[0] - c[0]) * (q[0] - c[0]) + (p[1] - c[1]) * (q[1] - c[1]));
                swept += turn;
                if ((q[0] - c[0]).hypot(q[1] - c[1]) - r).abs() > tol || ((mid[0] - c[0]).hypot(mid[1] - c[1]) - r).abs() > tol || (turn > 0.0) != ccw || turn.abs() > 1.0 {
                    ok = false;
                    break;
                }
            }
            if !ok || swept.abs() > 5.2 {
                break;
            }
            if swept.abs() > 0.12 {
                best = Some((j, c, ccw));
            }
            j += 1;
        }
        match best {
            Some((j, centre, ccw)) => {
                out.push(Move::Arc { to: pts[j], centre, ccw });
                i = j;
            }
            None => {
                out.push(Move::Line(pts[i + 1]));
                i += 1;
            }
        }
    }
    out
}

const RESOLUTION: usize = 420;

/// The longest straight of a closed path: the point it begins at.
fn longest_straight(path: &Path2) -> usize {
    let n = path.pts.len();
    (0..n)
        .max_by(|a, b| {
            let l = |k: usize| (path.pts[(k + 1) % n][0] - path.pts[k][0]).hypot(path.pts[(k + 1) % n][1] - path.pts[k][1]);
            l(*a).total_cmp(&l(*b))
        })
        .unwrap_or(0)
}

/// A place on a closed path, `t` of the way along the stretch that begins at its point `seg`: where it is,
/// and the way the path heads there.
fn place_on(path: &Path2, seg: usize, t: f64) -> ([f64; 2], [f64; 2]) {
    let n = path.pts.len();
    let (a, b) = (path.pts[seg % n], path.pts[(seg + 1) % n]);
    let len = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-9);
    // (the middle is worked out as it always was, to the last figure: programs made before this could be
    // begun anywhere else come out the same)
    let at = if t == 0.5 { [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0] } else { [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t] };
    (at, [(b[0] - a[0]) / len, (b[1] - a[1]) / len])
}

/// A closed path begun at such a place: the place first, then the path's own points round to it again.
fn begin_at(path: &mut Path2, seg: usize, t: f64) {
    let n = path.pts.len();
    let mut pts = vec![place_on(path, seg, t).0];
    pts.extend((1..=n).map(|k| path.pts[(seg + k) % n]));
    path.pts = pts;
}

/// How far the middle of a tool is from the outlines a path goes round, as nearly as can be told: from the
/// map of distances where that settles it, and from the outlines themselves where a place is too near to
/// call or lies out beyond the map. The map alone is good only to a cell or so (a quarter of a millimetre on
/// a part 100 mm across), which on the wall of a part is a mark: and a lead is just what comes that near,
/// most of all one put where the tool comes down off the stock, since the place chosen is often the last one
/// before the lead would touch some other corner of the part.
struct Off<'a> {
    field: &'a Field,
    chains: &'a [&'a Chain],
    /// How far out from the outlines the map was made to reach.
    reach: f64,
    /// Which side of the outlines the tool belongs on.
    outside: bool,
}

#[cfg(test)]
thread_local! {
    /// How many times a place has been measured against the outlines themselves (`Off::dist`), which is the
    /// slow way: for a test of what looking round a job for somewhere to come down costs.
    static MEASURED: std::cell::Cell<usize> = const { std::cell::Cell::new(0) };
}

impl Off<'_> {
    /// How far `q` is from the nearest of the outlines, whichever side of it.
    fn dist(&self, q: [f64; 2]) -> f64 {
        #[cfg(test)]
        MEASURED.with(|m| m.set(m.get() + 1));
        self.chains
            .iter()
            .flat_map(|c| {
                let n = c.pts.len();
                (0..if c.closed { n } else { n.saturating_sub(1) }).map(move |i| seg_dist2(q, c.pts[i], c.pts[(i + 1) % n]))
            })
            .fold(f64::MAX, f64::min)
            .sqrt()
    }

    /// Whether `q` is inside the outlines: even-odd, as the map has it.
    fn inside(&self, q: [f64; 2]) -> bool {
        let mut crossings = 0;
        for c in self.chains.iter().filter(|c| c.closed) {
            let n = c.pts.len();
            for i in 0..n {
                let (a, b) = (c.pts[i], c.pts[(i + 1) % n]);
                if (a[1] > q[1]) != (b[1] > q[1]) && a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) < q[0] {
                    crossings += 1;
                }
            }
        }
        crossings % 2 == 1
    }

    /// Whether the middle of the tool at `q` is on its own side of the outlines and `want` or more from
    /// them: to 0.02 mm, which is as near as a path itself is drawn.
    fn clear(&self, q: [f64; 2], want: f64) -> bool {
        const DRAWN: f64 = 0.02;
        let d = self.field.at(q);
        // the map holds the distance at the grid point nearest `q`: within 0.71 of a cell of the distance at `q`
        let unsure = 0.75 * self.field.cell;
        let own = if self.outside { d } else { -d };
        if d > 1e8 {
            // out beyond the map: outside every outline, and as far from them as the map reaches at the least
            if !self.outside {
                return false;
            }
            if self.reach + 2.5 * self.field.cell >= want {
                return true;
            }
        } else if own >= want + unsure {
            return true;
        } else if own < want - unsure - DRAWN || (own < unsure && self.inside(q) == self.outside) {
            return false;
        }
        self.dist(q) >= want - DRAWN
    }

    /// The same all the way along a straight move, looked at every 0.15 mm.
    fn clear_along(&self, a: [f64; 2], b: [f64; 2], want: f64) -> bool {
        let n = (((b[0] - a[0]).hypot(b[1] - a[1]) / 0.15).ceil() as usize).clamp(1, 4000);
        (0..=n).all(|k| self.clear([a[0] + (b[0] - a[0]) * k as f64 / n as f64, a[1] + (b[1] - a[1]) * k as f64 / n as f64], want))
    }
}

/// The radii lead arcs are tried at: as big as asked for, else half, else a quarter.
fn lead_radii(asked: f64) -> [f64; 3] {
    [asked, asked / 2.0, asked / 4.0]
}

/// Lead arcs of `radius` at `start` on a closed path, where it heads `dir`: a quarter circle either side, on
/// the side away from the part. (The path goes clockwise round the outside and the other way inside: either
/// way, off the part is to the left.)
fn arcs_at(start: [f64; 2], dir: [f64; 2], radius: f64) -> Lead {
    let left = [-dir[1], dir[0]];
    let centre = [start[0] + left[0] * radius, start[1] + left[1] * radius];
    Lead { from: [centre[0] - dir[0] * radius, centre[1] - dir[1] * radius], centre, to: [centre[0] + dir[0] * radius, centre[1] + dir[1] * radius] }
}

/// The way onto a closed path at `start`, where it heads `dir`, and off it again: as big as asked for if
/// there is room, else half, else a quarter; with how many times it had to be halved. `None` when there is
/// not room even for that. `off` is how far from the outlines the path was drawn.
fn lead_arcs(start: [f64; 2], dir: [f64; 2], asked: f64, near: &Off, off: f64) -> Option<(Lead, usize)> {
    lead_radii(asked).into_iter().enumerate().find_map(|(halved, radius)| lead_arcs_of(start, dir, radius, near, off).map(|lead| (lead, halved)))
}

/// Lead arcs of the one `radius` there, if there is room for them beside the part.
fn lead_arcs_of(start: [f64; 2], dir: [f64; 2], radius: f64, near: &Off, off: f64) -> Option<Lead> {
    let (field, outside) = (near.field, near.outside);
    let left = [-dir[1], dir[0]];
    // The tool is to come no nearer the part along its lead than the path itself is where the two meet (a path
    // is drawn from the map of distances, and is only as true as that).
    let want = off.min(near.dist(start));
    let lead = arcs_at(start, dir, radius);
    let Lead { from, centre, to } = lead;
    let round = |t: f64| [centre[0] + radius * (t.cos() * dir[0] - t.sin() * left[0]), centre[1] + radius * (t.cos() * dir[1] - t.sin() * left[1])];
    // The far half of the circle the two arcs are half of, from where the tool comes down round to where it
    // lifts off: room is wanted there as it always was, by the map of distances.
    let far = (0..=16).all(|k| {
        let d = field.at(round(std::f64::consts::PI * (1.0 + k as f64 / 16.0)));
        if outside { d >= off - field.cell } else { -d >= off - field.cell }
    });
    // Where the tool goes is looked at closely: along the near half, by way of the start, and straight back
    // across from where it lifts off to where it comes down, at depth, from one pass to the next. (Until
    // 2026-12-20 only the far half was looked at: arcs begun just short of an inside corner had both their
    // ends clear of the part and could cut into it between them.)
    let steps = ((std::f64::consts::PI * radius / 0.15).ceil() as usize).clamp(16, 1000);
    (far && (0..=steps).all(|k| near.clear(round(std::f64::consts::PI * k as f64 / steps as f64), want)) && near.clear_along(to, from, want)).then_some(lead)
}

/// The way the middle of the tool goes at the two ends of a pass, seen from above: straight down at `from`,
/// onto the path at `on`, off it again to `to`, and from there straight back to `from` at depth for the next
/// pass. By a quarter circle each way when `arcs` (the two are half of one circle, with `from` and `to`
/// across it from each other), by straight moves otherwise.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Way {
    from: [f64; 2],
    on: [f64; 2],
    to: [f64; 2],
    arcs: bool,
}

impl Way {
    /// How far it is, all the way along and back.
    fn length(&self) -> f64 {
        let far = |a: [f64; 2], b: [f64; 2]| (b[0] - a[0]).hypot(b[1] - a[1]);
        far(self.to, self.from) + if self.arcs { std::f64::consts::FRAC_PI_2 * far(self.from, self.to) } else { far(self.from, self.on) + far(self.on, self.to) }
    }

    /// Places all the way along it and back, no further apart than `step`.
    fn places(&self, step: f64) -> Vec<[f64; 2]> {
        fn line(out: &mut Vec<[f64; 2]>, a: [f64; 2], b: [f64; 2], step: f64) {
            let n = (((b[0] - a[0]).hypot(b[1] - a[1]) / step).ceil() as usize).clamp(1, 100_000);
            out.extend((0..=n).map(|k| [a[0] + (b[0] - a[0]) * k as f64 / n as f64, a[1] + (b[1] - a[1]) * k as f64 / n as f64]));
        }
        let step = step.max(1e-3);
        let mut out = Vec::new();
        if self.arcs {
            // half a circle about the middle of the straight way back, by way of where the path is met
            let c = [(self.from[0] + self.to[0]) / 2.0, (self.from[1] + self.to[1]) / 2.0];
            let (u, v) = ([self.from[0] - c[0], self.from[1] - c[1]], [self.on[0] - c[0], self.on[1] - c[1]]);
            let n = ((std::f64::consts::PI * u[0].hypot(u[1]) / step).ceil() as usize).clamp(2, 100_000);
            out.extend((0..=n).map(|k| {
                let t = std::f64::consts::PI * k as f64 / n as f64;
                [c[0] + u[0] * t.cos() + v[0] * t.sin(), c[1] + u[1] * t.cos() + v[1] * t.sin()]
            }));
        } else {
            line(&mut out, self.from, self.on, step);
            line(&mut out, self.on, self.to, step);
        }
        line(&mut out, self.to, self.from, step);
        out
    }
}

/// Where a closed path round the outside of a part had better begin, for its tool to come down in the
/// open: a place where the whole tool is off the stock at both ends of its lead (failing that, where it
/// comes down), as far off it as can be, with nothing that holds the stock in its way anywhere along the
/// lead, and inside the machine's travel. `usual` is where the path would begin otherwise (see `place_on`).
/// `straight` is given for a path the control moves off the outline by itself: how much straight path a
/// place is to have each side of it, the control's compensation being a thing to bring on and take off
/// beside a decent straight, not at a corner, nor on one of the chords a curve is made of. `shapes` says
/// every lead that might be made at a place, given the way the path heads there, before any is looked at
/// for room: the way the tool goes, and how many times smaller than was asked. `lead_at` makes a lead
/// there: told `None`, the one the usual place gets, the biggest there is room for beside the part; told
/// which of those, that one at some other place, if there is room for it. (So a place where arcs as big
/// as were asked for would go across a clamp can still be begun at with smaller ones that do not.)
/// `None` when the usual place is as good as any: so a job whose stock is close round its part, or stands
/// well off it all round, is cut just as it was before stock was looked at.
fn begin_in_the_open<E: Copy>(
    path: &Path2,
    usual: (usize, f64),
    open: &Open,
    straight: Option<f64>,
    shapes: &dyn Fn([f64; 2], [f64; 2]) -> Vec<(Way, usize)>,
    lead_at: &dyn Fn([f64; 2], [f64; 2], Option<usize>) -> Option<(E, Way, usize)>,
) -> Option<(usize, f64, E)> {
    // a hundredth of a millimetre of the tool over the stock's edge is none
    const TOUCH: f64 = 0.01;
    type Key = (u8, std::cmp::Reverse<usize>, i64);
    let n = path.pts.len();
    // How good a place is: with the tool off the stock at both ends of the lead, or only where it comes down,
    // or neither; then the lead as big as was asked rather than smaller; then how far off the stock, to the
    // nearest tenth of a millimetre.
    let class_of = |way: &Way, smaller: usize| -> Key {
        let (down, up) = (open.gap(way.from), open.gap(way.to));
        let (class, room) = if down >= -TOUCH && up >= -TOUCH { (2u8, down.min(up)) } else if down >= -TOUCH { (1, down) } else { (0, down) };
        (class, std::cmp::Reverse(smaller), (room * 10.0).round() as i64)
    };
    // No place at all where something is in the way anywhere along the lead: down its two arcs or its two
    // straight moves, and back across between their ends, which the tool goes at depth from one pass to the
    // next. Looked at every quarter of a millimetre or so, and at each place as if everything were half as
    // much bigger again as the places are apart: so nothing is cut into between one look and the next.
    let stopped = |way: &Way| -> bool {
        if open.held.is_empty() && open.travel.is_none() {
            return false;
        }
        let long = way.length();
        let step = long / ((long / 0.25).ceil() as usize).clamp(8, 240) as f64;
        way.places(step).into_iter().any(|q| open.in_the_way(q, step / 2.0))
    };
    let rate = |way: &Way, smaller: usize| -> Option<Key> { (!stopped(way)).then(|| class_of(way, smaller)) };
    // (with no room for a lead where the path usually begins, that is said, as it always was)
    let (at, dir) = place_on(path, usual.0, usual.1);
    let (_, way, smaller) = lead_at(at, dir, None)?;
    let was = rate(&way, smaller);
    if was.is_some_and(|w| w.0 == 2) {
        return None;
    }
    // better than the usual place, that is: and still in the stock only if at the usual place something is in the way
    let worth = |key: Key| Some(key) > was && (key.0 >= 1 || was.is_none());
    let lens: Vec<f64> = (0..n).map(|k| (path.pts[(k + 1) % n][0] - path.pts[k][0]).hypot(path.pts[(k + 1) % n][1] - path.pts[k][1])).collect();
    let around: f64 = lens.iter().sum();
    // how far round the path each of its points is
    let mut gone = Vec::with_capacity(n);
    let mut so_far = 0.0;
    for len in &lens {
        gone.push(so_far);
        so_far += len;
    }
    let usual_at = gone[usual.0 % n] + lens[usual.0 % n] * usual.1;
    // the places tried: along a straight a step apart, none nearer its ends than half a millimetre (or than
    // `straight`, on no stretch too short for that); on a shorter stretch, one of the chords a curve is made
    // of, its middle. A path of thousands of chords is tried at every few of them.
    let step = (around / 1500.0).max(0.2);
    let every = n / 3000 + 1;
    let mut best: Option<(Key, f64, usize, f64, E)> = None;
    for seg in (0..n).step_by(every) {
        let len = lens[seg];
        if len < 1e-6 || straight.is_some_and(|least| len < 2.0 * least) {
            continue;
        }
        let edge = straight.unwrap_or((len / 2.0).min(0.5));
        let count = ((len - 2.0 * edge) / step).ceil() as usize;
        for k in 0..=count {
            let along = if count == 0 { len / 2.0 } else { edge + (len - 2.0 * edge) * k as f64 / count as f64 };
            let t = if count == 0 { 0.5 } else { along / len };
            let (at, dir) = place_on(path, seg, t);
            // (of places as good as each other, the one nearest where the path would have begun)
            let far = (gone[seg] + along - usual_at).abs();
            let far = far.min(around - far);
            let wins = |key: Key, best: &Option<(Key, f64, usize, f64, E)>| worth(key) && best.as_ref().is_none_or(|b| key > b.0 || (key == b.0 && far < b.1));
            // Each lead this place might have, the biggest first. Whether there is room for one beside the part
            // is the slow thing to find out, and is not found out for one that would not be chosen anyway: in a
            // job with stock standing well off its part all round, that is every lead at every place. (Nor is
            // one looked along for what holds the stock unless it would be chosen.)
            for (way, smaller) in shapes(at, dir) {
                let key = class_of(&way, smaller);
                if !wins(key, &best) || stopped(&way) {
                    continue;
                }
                if let Some((lead, _, _)) = lead_at(at, dir, Some(smaller)) {
                    best = Some((key, far, seg, t, lead));
                }
            }
        }
    }
    best.map(|(_, _, seg, t, lead)| (seg, t, lead))
}


fn oriented(mut c: Chain, ccw: bool) -> Path2 {
    if (c.area() > 0.0) != ccw {
        c.pts.reverse();
    }
    Path2 { pts: c.pts, closed: c.closed }
}

/// The chains an operation works on when none have been picked for it: a
/// contour takes the largest outline, a pocket every other closed outline (or
/// the only one), facing all of them. Circles are left for drilling.
pub fn auto_chains(op: &Op, g: &Geometry) -> Vec<usize> {
    let is_hole = |i: usize| g.holes.iter().any(|h| h.chain == Some(i));
    // (in a drawing that holds more than one part, only the outlines of the setup's own part)
    let own = |i: usize| g.owns(i);
    let closed: Vec<usize> = (0..g.chains.len()).filter(|i| g.chains[*i].closed && !is_hole(*i) && own(*i)).collect();
    let largest = closed.iter().copied().max_by(|a, b| g.chains[*a].area().abs().total_cmp(&g.chains[*b].area().abs()));
    match op.kind {
        OpKind::Drill => g.holes.iter().filter_map(|h| h.chain).filter(|i| own(*i)).collect(),
        OpKind::Surface | OpKind::Rough | OpKind::Waterline | OpKind::Flats | OpKind::Rotary | OpKind::Probe | OpKind::ToolSet => Vec::new(),
        OpKind::Face => (0..g.chains.len()).filter(|i| own(*i)).collect(),
        OpKind::Contour if op.side == Side::On => (0..g.chains.len()).filter(|i| !is_hole(*i) && own(*i)).collect(),
        OpKind::Contour => largest.into_iter().collect(),
        OpKind::Pocket if closed.len() > 1 => closed.into_iter().filter(|i| Some(*i) != largest).collect(),
        OpKind::Pocket => closed,
    }
}

/// The chains an operation works on: its own choice, or the automatic one.
fn chosen<'a>(op: &Op, g: &'a Geometry, want_closed: bool) -> Vec<&'a Chain> {
    let picked = if op.chains.is_empty() { auto_chains(op, g) } else { op.chains.clone() };
    picked.iter().filter_map(|i| g.chains.get(*i)).filter(|c| c.closed || !want_closed).collect()
}

/// Drop the points of a 3D path that lie within `tol` of the line through their neighbours.
fn simplify3(pts: &[[f64; 3]], tol: f64) -> Vec<[f64; 3]> {
    fn dp(pts: &[[f64; 3]], tol2: f64, keep: &mut Vec<[f64; 3]>) {
        let (a, b) = (pts[0], pts[pts.len() - 1]);
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
        let (mut worst, mut at) = (0.0, 0);
        for (i, p) in pts.iter().enumerate().skip(1).take(pts.len().saturating_sub(2)) {
            let ap = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
            let t = if len2 < 1e-18 { 0.0 } else { ((ap[0] * ab[0] + ap[1] * ab[1] + ap[2] * ab[2]) / len2).clamp(0.0, 1.0) };
            let e = [ap[0] - t * ab[0], ap[1] - t * ab[1], ap[2] - t * ab[2]];
            let d = e[0] * e[0] + e[1] * e[1] + e[2] * e[2];
            if d > worst {
                worst = d;
                at = i;
            }
        }
        if worst > tol2 && at > 0 {
            dp(&pts[..=at], tol2, keep);
            dp(&pts[at..], tol2, keep);
        } else {
            keep.push(b);
        }
    }
    if pts.len() < 3 {
        return pts.to_vec();
    }
    let mut out = vec![pts[0]];
    dp(pts, tol * tol, &mut out);
    out
}

impl Op {
    /// Cut with this tool from the library: its name, size, kind and shape, and how long it is and what holds it.
    /// The tool's number is left as it is.
    pub fn take_tool(&mut self, tool: &crate::stock::LibraryTool) {
        self.tool_name = tool.name.clone();
        self.diameter = tool.shape.diameter;
        self.tool_kind = tool.shape.kind;
        // a bull nose brings its corner radius, a tapered tool its taper
        self.corner_radius = if tool.shape.kind.cornered() { tool.shape.corner.min(tool.shape.diameter / 2.0) } else { 0.0 };
        self.taper = if tool.shape.kind.tapered() { tool.shape.taper } else { 0.0 };
        self.flute_len = tool.body.flute_len;
        self.stickout = tool.body.stickout;
        self.holder_dia = tool.body.holder_dia;
        self.holder_len = tool.body.holder_len;
        self.tool_life = tool.body.life;
    }

    /// Set the tool's diameter, and the size in its name with it.
    pub fn set_diameter(&mut self, mm: f64) {
        self.tool_name = crate::stock::resized_name(&self.tool_name, self.diameter, mm);
        self.diameter = mm;
    }

    /// Set what kind of tool it is, and the kind in its name with it: a "6 mm drill" made an end mill is a
    /// "6 mm end mill". What only the old kind has (a corner radius, a taper) goes.
    pub fn set_tool_kind(&mut self, kind: ToolKind) {
        let (was, now) = (self.tool_kind.name(), kind.name());
        if let Some(at) = self.tool_name.to_ascii_lowercase().find(&was.to_ascii_lowercase()) {
            self.tool_name.replace_range(at..at + was.len(), now);
        }
        self.tool_kind = kind;
        if !kind.cornered() {
            self.corner_radius = 0.0;
        }
        if !kind.tapered() {
            self.taper = 0.0;
        }
    }

    /// The shape of this toolpath's tool, for following a model.
    pub fn cutter(&self) -> mesh::Cutter {
        let r = (self.diameter / 2.0).max(0.05);
        if self.taper > 1e-6 {
            // a tapered ball: the diameter is the tip's; the sides lean out for a flute length of 25 mm
            let a = self.taper.clamp(0.5, 45.0).to_radians();
            mesh::Cutter { radius: r * a.cos() + (25.0 - r * (1.0 - a.sin())).max(0.0) * a.tan(), corner: r, taper: a }
        } else if self.tool_kind.like() == ToolKind::Ball {
            mesh::Cutter { radius: r, corner: r, taper: 0.0 }
        } else {
            mesh::Cutter { radius: r, corner: self.corner_radius.clamp(0.0, r), taper: 0.0 }
        }
    }
}

/// Whether a point is inside the outlines picked to bound a 3D toolpath
/// (even-odd, so an outline inside another is a hole). With none picked,
/// everywhere is inside.
fn bounded<'a>(op: &'a Op, g: &'a Geometry) -> impl Fn(f64, f64) -> bool + 'a {
    let chains: Vec<&Chain> = op.chains.iter().filter_map(|i| g.chains.get(*i)).filter(|c| c.closed).collect();
    move |x: f64, y: f64| {
        if chains.is_empty() {
            return true;
        }
        let mut inside = false;
        for c in &chains {
            let n = c.pts.len();
            for k in 0..n {
                let (a, b) = (c.pts[k], c.pts[(k + 1) % n]);
                if (a[1] > y) != (b[1] > y) && x < a[0] + (y - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                    inside = !inside;
                }
            }
        }
        inside
    }
}

/// How steep a surface given as heights on a grid is at each cell, in
/// degrees from level. A drop between neighbours counts as a wall.
fn slopes(z: &[f32], nx: usize, ny: usize, cell: f64) -> Vec<f32> {
    let mut out = vec![0.0f32; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let at = |a: usize, b: usize| z[b * nx + a] as f64;
            let (il, ir, jl, jr) = (i.saturating_sub(1), (i + 1).min(nx - 1), j.saturating_sub(1), (j + 1).min(ny - 1));
            // the steeper of the two sides, so the foot and the top of a wall both count as wall
            let here = at(i, j);
            let gx = (at(ir, j) - here).abs().max((here - at(il, j)).abs()) / cell;
            let gy = (at(i, jr) - here).abs().max((here - at(i, jl)).abs()) / cell;
            out[j * nx + i] = gx.hypot(gy).atan().to_degrees() as f32;
        }
    }
    out
}

/// Passes side by side over a rectangle: along each one, the stretches where
/// `height` gives a height are cut at it, and stretches on neighbouring passes
/// that end close together are joined into one path.
/// The other ways a Surface toolpath can cover a model: see [`Pattern`].
/// `height` is where the tool's tip may be over a point, or `None` where it
/// is not wanted.
fn surface_pattern(op: &Op, g: &Geometry, f: &Finish, over: f64, height: &dyn Fn(f64, f64) -> Option<f64>) -> Result<Vec<Vec<[f64; 3]>>, String> {
    use std::f64::consts::TAU;
    let r = f.tool.radius;
    let (nx, ny, cell) = (f.hm.nx, f.hm.ny, f.hm.cell);
    let (lo, hi) = ([f.lo[0] - r, f.lo[1] - r], [f.hi[0] + r, f.hi[1] + r]);
    let fine = 2.0 * cell;
    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
    // a line of places in plan becomes paths on the surface, broken wherever the tool is not wanted
    let run = |pts: &mut dyn Iterator<Item = [f64; 2]>, sink: f64, out: &mut Vec<Vec<[f64; 3]>>| {
        let mut piece: Vec<[f64; 3]> = Vec::new();
        for q in pts {
            let inside = q[0] >= lo[0] - 1e-9 && q[0] <= hi[0] + 1e-9 && q[1] >= lo[1] - 1e-9 && q[1] <= hi[1] + 1e-9;
            match inside.then(|| height(q[0], q[1])).flatten() {
                Some(z) => piece.push([q[0], q[1], z - sink]),
                None => {
                    if piece.len() > 1 {
                        out.push(simplify3(&std::mem::take(&mut piece), 0.01));
                    }
                    piece.clear();
                }
            }
        }
        if piece.len() > 1 {
            out.push(simplify3(&piece, 0.01));
        }
    };
    // a line with points no further apart than the surface is known
    let dense = |line: &[[f64; 2]]| -> Vec<[f64; 2]> {
        let mut v = Vec::new();
        for w in line.windows(2) {
            let n = (((w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) / fine).ceil() as usize).max(1);
            v.extend((0..n).map(|k| [w[0][0] + (w[1][0] - w[0][0]) * k as f64 / n as f64, w[0][1] + (w[1][1] - w[0][1]) * k as f64 / n as f64]));
        }
        v.extend(line.last());
        v
    };
    let mid = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let far = (hi[0] - lo[0]).hypot(hi[1] - lo[1]) / 2.0;
    let grid = [f.hm.origin[0] + 0.5 * cell, f.hm.origin[1] + 0.5 * cell];
    match op.pattern {
        Pattern::Passes => {}
        Pattern::Spiral => {
            // out from the middle, a stepover further each turn
            let mut pts = Vec::new();
            let mut a = 0.0f64;
            loop {
                let round = over * a / TAU;
                if round > far {
                    break;
                }
                pts.push([mid[0] + round * a.cos(), mid[1] + round * a.sin()]);
                a += fine / round.max(fine);
            }
            run(&mut pts.into_iter(), 0.0, &mut out);
        }
        Pattern::Radial => {
            // spokes a stepover apart at the rim, out along one and back along the next
            let spokes = ((TAU * far / over).ceil() as usize).clamp(8, 7200);
            let steps = ((far / fine).ceil() as usize).max(1);
            let mut pts = Vec::with_capacity(spokes * (steps + 1));
            for k in 0..spokes {
                let a = TAU * k as f64 / spokes as f64;
                for n in 0..=steps {
                    let n = if k % 2 == 0 { n } else { steps - n };
                    let round = over.min(far) + (far - over.min(far)) * n as f64 / steps as f64;
                    pts.push([mid[0] + round * a.cos(), mid[1] + round * a.sin()]);
                }
            }
            run(&mut pts.into_iter(), 0.0, &mut out);
        }
        Pattern::Scallop => {
            // how far each place is from the edge of what is to be cut, measured over the
            // surface, so the passes are the same distance apart on a slope as on the level
            use std::cmp::Reverse;
            let at = |k: usize| [grid[0] + (k % nx) as f64 * cell, grid[1] + (k / nx) as f64 * cell];
            let wanted: Vec<bool> = (0..nx * ny).map(|k| { let q = at(k); q[0] >= lo[0] && q[0] <= hi[0] && q[1] >= lo[1] && q[1] <= hi[1] && height(q[0], q[1]).is_some() }).collect();
            let mut far_away = vec![u64::MAX; nx * ny];
            let mut queue = std::collections::BinaryHeap::new();
            for k in 0..nx * ny {
                let (i, j) = (k % nx, k / nx);
                let edge = i == 0 || j == 0 || i + 1 == nx || j + 1 == ny || !wanted[k - 1] || !wanted[k + 1] || !wanted[k - nx] || !wanted[k + nx];
                if wanted[k] && edge {
                    far_away[k] = 0;
                    queue.push(Reverse((0u64, k)));
                }
            }
            while let Some(Reverse((d, k))) = queue.pop() {
                if d > far_away[k] {
                    continue;
                }
                let (i, j) = ((k % nx) as i64, (k / nx) as i64);
                for (a, b) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                    let (x, y) = (i + a, j + b);
                    if x < 0 || y < 0 || x >= nx as i64 || y >= ny as i64 {
                        continue;
                    }
                    let n = y as usize * nx + x as usize;
                    if !wanted[n] {
                        continue;
                    }
                    // (in microns, so the queue can order whole numbers)
                    let flat = cell * ((a * a + b * b) as f64).sqrt();
                    let step = (flat.hypot((f.surface[n] - f.surface[k]) as f64) * 1000.0) as u64;
                    if d + step < far_away[n] {
                        far_away[n] = d + step;
                        queue.push(Reverse((d + step, n)));
                    }
                }
            }
            let deepest = far_away.iter().filter(|d| **d != u64::MAX).max().copied().unwrap_or(0) as f64 / 1000.0;
            let levels = ((deepest / over).ceil() as usize).min(4000);
            for n in 0..levels {
                let level = (n as f64 + 0.5) * over;
                let field = Field { origin: grid, cell, nx, ny, d: far_away.iter().map(|d| if *d == u64::MAX { -1.0 } else { (*d as f64 / 1000.0 - level) as f32 }).collect() };
                for c in field.contours(0.0) {
                    let mut line = c.pts.clone();
                    if c.closed {
                        line.push(line[0]);
                    }
                    run(&mut line.into_iter(), 0.0, &mut out);
                }
            }
        }
        Pattern::Flow => {
            // how far each place is from the chosen line, measured over the surface: passes
            // along the lines of equal distance follow the line's own shape across the part,
            // and passes up the slope of that distance cross it
            use std::cmp::Reverse;
            let picked: Vec<&Chain> = op.chains.iter().filter_map(|i| g.chains.get(*i)).filter(|c| c.pts.len() >= 2).collect();
            if picked.is_empty() {
                return Err("Flow needs a line chosen under Geometry: the passes follow it across the surface".into());
            }
            let whole = |c: &Chain| { let mut v = c.pts.clone(); if c.closed { v.push(v[0]); } v };
            let lines: Vec<Vec<[f64; 2]>> = picked.iter().map(|c| dense(&whole(c))).collect();
            let at = |k: usize| [grid[0] + (k % nx) as f64 * cell, grid[1] + (k / nx) as f64 * cell];
            let wanted: Vec<bool> = (0..nx * ny).map(|k| { let q = at(k); q[0] >= lo[0] && q[0] <= hi[0] && q[1] >= lo[1] && q[1] <= hi[1] && height(q[0], q[1]).is_some() }).collect();
            let mut far_away = vec![u64::MAX; nx * ny];
            let mut queue = std::collections::BinaryHeap::new();
            // the line's own places start it off, each by how far the middle of its cell is from the line
            for q in lines.iter().flatten() {
                let (i, j) = (((q[0] - grid[0]) / cell).round() as i64, ((q[1] - grid[1]) / cell).round() as i64);
                for (a, b) in [(0i64, 0i64), (1, 0), (-1, 0), (0, 1), (0, -1)] {
                    let (x, y) = (i + a, j + b);
                    if x < 0 || y < 0 || x >= nx as i64 || y >= ny as i64 {
                        continue;
                    }
                    let k = y as usize * nx + x as usize;
                    let d = ((at(k)[0] - q[0]).hypot(at(k)[1] - q[1]) * 1000.0) as u64;
                    if wanted[k] && d < far_away[k] {
                        far_away[k] = d;
                        queue.push(Reverse((d, k)));
                    }
                }
            }
            if queue.is_empty() {
                return Err("The line chosen for Flow does not lie over the part of the model being cut".into());
            }
            while let Some(Reverse((d, k))) = queue.pop() {
                if d > far_away[k] {
                    continue;
                }
                let (i, j) = ((k % nx) as i64, (k / nx) as i64);
                for (a, b) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
                    let (x, y) = (i + a, j + b);
                    if x < 0 || y < 0 || x >= nx as i64 || y >= ny as i64 {
                        continue;
                    }
                    let n = y as usize * nx + x as usize;
                    if !wanted[n] {
                        continue;
                    }
                    let flat = cell * ((a * a + b * b) as f64).sqrt();
                    let step = (flat.hypot((f.surface[n] - f.surface[k]) as f64) * 1000.0) as u64;
                    if d + step < far_away[n] {
                        far_away[n] = d + step;
                        queue.push(Reverse((d + step, n)));
                    }
                }
            }
            let deepest = far_away.iter().filter(|d| **d != u64::MAX).max().copied().unwrap_or(0) as f64 / 1000.0;
            if !op.flow_across {
                // along: the line itself, then a pass at each stepover out from it
                for line in &lines {
                    run(&mut line.clone().into_iter(), 0.0, &mut out);
                }
                let levels = ((deepest / over).floor() as usize).min(4000);
                for n in 1..=levels {
                    let level = n as f64 * over;
                    let field = Field { origin: grid, cell, nx, ny, d: far_away.iter().map(|d| if *d == u64::MAX { 1.0e6 } else { (*d as f64 / 1000.0 - level) as f32 }).collect() };
                    for c in field.contours(0.0) {
                        let mut line = c.pts.clone();
                        if c.closed {
                            line.push(line[0]);
                        }
                        run(&mut line.into_iter(), 0.0, &mut out);
                    }
                }
            } else {
                // across: from places a stepover apart along the line, out both ways up the slope of the distance
                let dist = |q: [f64; 2]| -> Option<f64> {
                    let (i, j) = (((q[0] - grid[0]) / cell).round() as i64, ((q[1] - grid[1]) / cell).round() as i64);
                    if i < 0 || j < 0 || i >= nx as i64 || j >= ny as i64 {
                        return None;
                    }
                    let d = far_away[j as usize * nx + i as usize];
                    (d != u64::MAX).then_some(d as f64 / 1000.0)
                };
                // which way the distance grows fastest, from the places two cells either side
                let uphill = |q: [f64; 2]| -> Option<[f64; 2]> {
                    let h = 2.0 * cell;
                    let here = dist(q)?;
                    let gx = dist([q[0] + h, q[1]]).unwrap_or(here) - dist([q[0] - h, q[1]]).unwrap_or(here);
                    let gy = dist([q[0], q[1] + h]).unwrap_or(here) - dist([q[0], q[1] - h]).unwrap_or(here);
                    let l = gx.hypot(gy);
                    (l > 1e-9).then(|| [gx / l, gy / l])
                };
                let climb = |from: [f64; 2]| -> Vec<[f64; 2]> {
                    let mut pts = vec![from];
                    let mut q = from;
                    let mut best = dist(q).unwrap_or(0.0);
                    for _ in 0..((2.0 * deepest / fine) as usize + 64).min(200_000) {
                        let Some(d) = uphill(q) else { break };
                        q = [q[0] + d[0] * fine, q[1] + d[1] * fine];
                        match dist(q) {
                            // (once it stops gaining, it has reached a ridge of the distance or the edge)
                            Some(v) if v > best - 0.25 * fine => best = best.max(v),
                            _ => break,
                        }
                        pts.push(q);
                    }
                    pts
                };
                let mut flip = false;
                for line in &lines {
                    let mut gone = over;
                    for w in line.windows(2) {
                        let seg = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                        gone += seg;
                        if gone < over || seg < 1e-12 {
                            continue;
                        }
                        gone = 0.0;
                        let n = [-(w[1][1] - w[0][1]) / seg, (w[1][0] - w[0][0]) / seg];
                        let off = 2.5 * cell;
                        let mut pass = climb([w[0][0] + n[0] * off, w[0][1] + n[1] * off]);
                        pass.reverse();
                        pass.push(w[0]);
                        pass.extend(climb([w[0][0] - n[0] * off, w[0][1] - n[1] * off]));
                        // back and forth, so the next begins near where this one ended
                        if flip {
                            pass.reverse();
                        }
                        flip = !flip;
                        run(&mut pass.into_iter(), 0.0, &mut out);
                    }
                }
            }
        }
        Pattern::Pencil => {
            // inside corners: where the surface the tool rides on is creased, lower than the
            // places either side of it by more than a smooth curve would be
            let k = ((0.5 * r / cell).round() as i64).max(1);
            let s = |i: i64, j: i64| f.surface[(j.clamp(0, ny as i64 - 1) as usize) * nx + i.clamp(0, nx as i64 - 1) as usize] as f64;
            let dip = |i: i64, j: i64, d: (i64, i64)| (s(i - k * d.0, j - k * d.1) + s(i + k * d.0, j + k * d.1)) / 2.0 - s(i, j);
            let sharp = 0.25 * k as f64 * cell;
            let mut crease = vec![false; nx * ny];
            for j in 0..ny as i64 {
                for i in 0..nx as i64 {
                    let Some((d, v)) = [(1i64, 0i64), (0, 1), (1, 1), (1, -1)].into_iter().map(|d| (d, dip(i, j, d))).max_by(|a, b| a.1.total_cmp(&b.1)) else { continue };
                    // the very bottom of the crease only: a line, not a band
                    // (and on the model: where the tool is down on nothing, beside the part or through a hole, is no corner of it)
                    if v > sharp && v >= dip(i - d.0, j - d.1, d) && v > dip(i + d.0, j + d.1, d) && s(i, j) > f.hm.floor as f64 + op.leave.max(0.0) + 0.05 {
                        let q = [grid[0] + i as f64 * cell, grid[1] + j as f64 * cell];
                        crease[j as usize * nx + i as usize] = height(q[0], q[1]).is_some();
                    }
                }
            }
            if !crease.iter().any(|c| *c) {
                return Err("The model has no inside corners for a pencil pass to follow".into());
            }
            // there and back along each: a loop drawn close round the line
            let from = distances(&crease, nx, ny);
            let field = Field { origin: grid, cell, nx, ny, d: from.iter().map(|d| d - 0.75).collect() };
            for c in field.contours(0.0) {
                let mut line = c.pts.clone();
                if c.closed {
                    line.push(line[0]);
                }
                let long: f64 = line.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
                if long > 4.0 * r {
                    run(&mut line.into_iter(), 0.0, &mut out);
                }
            }
        }
        Pattern::Morph => {
            let picked: Vec<&Chain> = op.chains.iter().filter_map(|i| g.chains.get(*i)).collect();
            if picked.len() != 2 {
                return Err("Morph needs two lines chosen under Geometry: the passes change from one into the other".into());
            }
            let whole = |c: &Chain| { let mut v = c.pts.clone(); if c.closed && !v.is_empty() { v.push(v[0]); } v };
            let (a, mut b) = (whole(picked[0]), whole(picked[1]));
            if a.len() < 2 || b.len() < 2 {
                return Err("Morph needs two lines, not points".into());
            }
            // the same way along both
            let gap = |p: [f64; 2], q: [f64; 2]| (p[0] - q[0]).hypot(p[1] - q[1]);
            if gap(a[0], b[b.len() - 1]) + gap(a[a.len() - 1], b[0]) < gap(a[0], b[0]) + gap(a[a.len() - 1], b[b.len() - 1]) {
                b.reverse();
            }
            let along = |line: &[[f64; 2]], n: usize| -> Vec<[f64; 2]> {
                let lens: Vec<f64> = line.windows(2).map(|w| gap(w[0], w[1])).collect();
                let total: f64 = lens.iter().sum();
                let (mut seg, mut before) = (0usize, 0.0);
                (0..=n).map(|k| {
                    let s = total * k as f64 / n as f64;
                    while seg + 1 < lens.len() && s > before + lens[seg] {
                        before += lens[seg];
                        seg += 1;
                    }
                    let t = if lens[seg] > 1e-12 { ((s - before) / lens[seg]).clamp(0.0, 1.0) } else { 0.0 };
                    [line[seg][0] + (line[seg + 1][0] - line[seg][0]) * t, line[seg][1] + (line[seg + 1][1] - line[seg][1]) * t]
                }).collect()
            };
            let len = |line: &[[f64; 2]]| line.windows(2).map(|w| gap(w[0], w[1])).sum::<f64>();
            let n = ((len(&a).max(len(&b)) / fine).ceil() as usize).max(2);
            let (pa, pb) = (along(&a, n), along(&b, n));
            let apart = pa.iter().zip(&pb).map(|(p, q)| gap(*p, *q)).fold(0.0, f64::max);
            let passes = ((apart / over).ceil() as usize).max(1);
            let mut pts = Vec::with_capacity((passes + 1) * (n + 1));
            for k in 0..=passes {
                let t = k as f64 / passes as f64;
                let line = pa.iter().zip(&pb).map(|(p, q)| [p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t]);
                if k % 2 == 0 { pts.extend(line) } else { pts.extend(line.rev()) }
            }
            run(&mut pts.into_iter(), 0.0, &mut out);
        }
        Pattern::Project => {
            let picked: Vec<&Chain> = if op.chains.is_empty() { g.chains.iter().collect() } else { op.chains.iter().filter_map(|i| g.chains.get(*i)).collect() };
            if picked.is_empty() {
                return Err("Nothing to project: choose lines of the drawing under Geometry".into());
            }
            for c in picked {
                let mut line = c.pts.clone();
                if c.closed && !line.is_empty() {
                    line.push(line[0]);
                }
                if line.len() > 1 {
                    run(&mut dense(&line).into_iter(), op.engrave.max(0.0), &mut out);
                }
            }
        }
    }
    Ok(out)
}

/// As [`raster`], but each pass is circles of radius `round` stepping `on`
/// along it, the passes a circle's width apart: the tool only ever takes a
/// thin crescent, where a straight first pass is a slot. `fine` is how
/// closely the surface is to be followed round each circle.
fn raster_circles(lo: [f64; 2], hi: [f64; 2], round: f64, on: f64, fine: f64, height: impl Fn(f64, f64) -> Option<f64>) -> Vec<Vec<[f64; 3]>> {
    use std::f64::consts::{PI, TAU};
    let lanes = (((hi[1] - lo[1]) / (2.0 * round)).ceil() as usize).max(1);
    let count = (((hi[0] - lo[0]) / on.max(0.02)).ceil() as usize).max(1);
    let sides = ((TAU * round / fine.max(0.05)).ceil() as usize).clamp(16, 48);
    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut current: Vec<[f64; 3]> = Vec::new();
    for j in 0..lanes {
        let y = lo[1] + (hi[1] - lo[1]) * (j as f64 + 0.5) / lanes as f64;
        // to and fro; each circle begun at its back, where the one before has cut
        let heading = if j % 2 == 0 { 0.0 } else { PI };
        let mut pieces: Vec<Vec<[f64; 3]>> = Vec::new();
        let mut piece: Vec<[f64; 3]> = Vec::new();
        for i in 0..=count {
            let i = if j % 2 == 0 { i } else { count - i };
            let x = lo[0] + (hi[0] - lo[0]) * i as f64 / count as f64;
            for n in 0..=sides {
                let a = heading + PI + TAU * n as f64 / sides as f64;
                let q = [(x + round * a.cos()).clamp(lo[0], hi[0]), (y + round * a.sin()).clamp(lo[1], hi[1])];
                match height(q[0], q[1]) {
                    Some(z) => piece.push([q[0], q[1], z]),
                    None => {
                        if piece.len() > 1 {
                            pieces.push(std::mem::take(&mut piece));
                        }
                        piece.clear();
                    }
                }
            }
        }
        if piece.len() > 1 {
            pieces.push(piece);
        }
        for p in pieces {
            let near = current.last().is_some_and(|q| (q[0] - p[0][0]).hypot(q[1] - p[0][1]) <= 2.0 * round * 1.6 + fine);
            if near {
                // stepping across to the next piece, stay as high as either end
                let last = *current.last().unwrap();
                let z = last[2].max(p[0][2]);
                current.push([last[0], last[1], z]);
                current.push([p[0][0], p[0][1], z]);
            } else if !current.is_empty() {
                out.push(std::mem::take(&mut current));
            }
            current.extend(p);
        }
    }
    if !current.is_empty() {
        out.push(current);
    }
    out
}

fn raster(lo: [f64; 2], hi: [f64; 2], over: f64, along: f64, height: impl Fn(f64, f64) -> Option<f64>) -> Vec<Vec<[f64; 3]>> {
    let rows = (((hi[1] - lo[1]) / over).ceil() as usize).max(1);
    let cols = (((hi[0] - lo[0]) / along).ceil() as usize).max(1);
    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut current: Vec<[f64; 3]> = Vec::new();
    for j in 0..=rows {
        let y = (lo[1] + j as f64 * over).min(hi[1]);
        let mut pieces: Vec<Vec<[f64; 3]>> = Vec::new();
        let mut piece: Vec<[f64; 3]> = Vec::new();
        for i in 0..=cols {
            let x = lo[0] + (hi[0] - lo[0]) * i as f64 / cols as f64;
            match height(x, y) {
                Some(z) => piece.push([x, y, z]),
                None => {
                    if piece.len() > 1 {
                        pieces.push(std::mem::take(&mut piece));
                    }
                    piece.clear();
                }
            }
        }
        if piece.len() > 1 {
            pieces.push(piece);
        }
        if j % 2 == 1 {
            pieces.reverse();
            for p in &mut pieces {
                p.reverse();
            }
        }
        for p in pieces {
            let p = simplify3(&p, 0.01);
            let near = current.last().is_some_and(|q| (q[0] - p[0][0]).hypot(q[1] - p[0][1]) <= over * 1.6 + along);
            if near {
                // stepping across to the next pass, stay as high as either end
                let last = *current.last().unwrap();
                let z = last[2].max(p[0][2]);
                current.push([last[0], last[1], z]);
                current.push([p[0][0], p[0][1], z]);
            } else if !current.is_empty() {
                out.push(std::mem::take(&mut current));
            }
            current.extend(p);
        }
    }
    if !current.is_empty() {
        out.push(current);
    }
    out
}

/// The lowest the tool's tip may be over each cell before its holder touches
/// the model: the highest point of the model anywhere under the holder, less
/// how far the tool sticks out, with half a millimetre to spare. `None` when
/// the toolpath's tool has no holder described.
fn holder_floor(op: &Op, hm: &mesh::HeightMap) -> Option<Vec<f32>> {
    if op.stickout <= 0.0 || op.holder_dia <= op.diameter + 0.1 {
        return None;
    }
    let (nx, ny) = (hm.nx, hm.ny);
    // the holder taken as a square, which errs on the side of keeping clear
    let k = ((op.holder_dia / 2.0) / hm.cell).ceil() as usize;
    let heights: Vec<f32> = (0..nx * ny).map(|c| hm.height(c % nx, c / nx)).collect();
    let mut along = vec![0.0f32; nx * ny];
    for j in 0..ny {
        for i in 0..nx {
            let (a, b) = (i.saturating_sub(k), (i + k).min(nx - 1));
            along[j * nx + i] = heights[j * nx + a..=j * nx + b].iter().copied().fold(f32::MIN, f32::max);
        }
    }
    let mut out = vec![0.0f32; nx * ny];
    for j in 0..ny {
        let (a, b) = (j.saturating_sub(k), (j + k).min(ny - 1));
        for i in 0..nx {
            let top = (a..=b).map(|q| along[q * nx + i]).fold(f32::MIN, f32::max);
            out[j * nx + i] = top + 0.5 - op.stickout as f32;
        }
    }
    Some(out)
}

/// What a 3D finishing toolpath works from: the model as heights, how low
/// the tool can sit over every cell, and how steep that is.
struct Finish<'a> {
    hm: mesh::HeightMap,
    tool: mesh::Cutter,
    /// Lowest tip height over each cell, with the material to be left added.
    surface: Vec<f32>,
    steep: Vec<f32>,
    lo: [f64; 3],
    hi: [f64; 3],
    /// How low the tool may go.
    lowest: f64,
    inside: Box<dyn Fn(f64, f64) -> bool + 'a>,
    /// How low the tip may be over each cell before the holder touches the model.
    holder: Option<Vec<f32>>,
}

impl<'a> Finish<'a> {
    fn new(op: &'a Op, g: &'a Geometry, what: &str) -> Result<Finish<'a>, String> {
        let model = g.model.as_ref().ok_or_else(|| format!("{} needs a 3D model: import a STEP, STL or OBJ file", what))?;
        let (mlo, mhi) = model.bounds().ok_or("The model is empty")?;
        let tool = op.cutter();
        let (mut lo, mut hi) = (mlo, mhi);
        // the passes cover the stock, which may be bigger than the part
        if let Some((slo, shi)) = g.stock_xy {
            for a in 0..2 {
                lo[a] = slo[a];
                hi[a] = shi[a];
            }
        }
        let margin = (lo[0] - mlo[0]).abs().max((hi[0] - mhi[0]).abs()).max((lo[1] - mlo[1]).abs()).max((hi[1] - mhi[1]).abs()) + tool.radius + 1.0;
        let hm = mesh::HeightMap::new(model, 360, margin).ok_or("The model is empty")?;
        let leave = op.leave.max(0.0) as f32;
        let surface: Vec<f32> = hm.tool_surface(&tool).into_iter().map(|z| z + leave).collect();
        let steep = slopes(&surface, hm.nx, hm.ny, hm.cell);
        let lowest = if op.depth > 1e-6 { (mhi[2] - op.depth).max(mlo[2]) } else { mlo[2] };
        let holder = holder_floor(op, &hm);
        Ok(Finish { hm, tool, surface, steep, lo, hi, lowest, inside: Box::new(bounded(op, g)), holder })
    }
    /// The heights to travel at between each path and the next, just clear of
    /// the model: 3 mm above anywhere the tool can be along the way. This
    /// trusts that roughing has left no more than that standing.
    fn hops(&self, paths: &[Vec<[f64; 3]>]) -> Vec<Option<f64>> {
        (0..paths.len())
            .map(|k| {
                let (a, b) = (*paths[k].last()?, *paths.get(k + 1)?.first()?);
                let steps = (((b[0] - a[0]).hypot(b[1] - a[1]) / self.hm.cell).ceil() as usize).max(1);
                let mut high = a[2].max(b[2]);
                for s in 0..=steps {
                    let t = s as f64 / steps as f64;
                    let c = self.cell(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t)?;
                    high = high.max(self.surface[c] as f64);
                }
                Some(high + 3.0)
            })
            .collect()
    }

    fn cell(&self, x: f64, y: f64) -> Option<usize> {
        let (i, j) = (((x - self.hm.origin[0]) / self.hm.cell).floor(), ((y - self.hm.origin[1]) / self.hm.cell).floor());
        (i >= 0.0 && j >= 0.0 && (i as usize) < self.hm.nx && (j as usize) < self.hm.ny).then(|| j as usize * self.hm.nx + i as usize)
    }
}

/// Parallel passes over a 3D model: the tool is lowered onto the model at
/// every point of each pass, so it follows the surface without cutting in.
/// The passes can be kept to the flatter parts of the model, to the corners
/// a bigger tool could not get into, and to inside picked outlines.
fn plan_surface(op: &Op, g: &Geometry, stock_left: Option<&crate::stock::Stock>) -> Plan {
    let mut p = Plan::default();
    // (lines to morph between or to project are not boundaries)
    let curves = matches!(op.pattern, Pattern::Morph | Pattern::Project | Pattern::Flow);
    let unbounded = Op { chains: Vec::new(), ..op.clone() };
    let f = match Finish::new(if curves { &unbounded } else { op }, g, "Surface") {
        Ok(f) => f,
        Err(e) => {
            p.note = Some(e);
            return p;
        }
    };
    let r = f.tool.radius;
    let over = (op.diameter * op.step_over.clamp(0.01, 1.0)).max(0.05);
    if let Some(why) = passes_out_of_reason((f.hi[0] - f.lo[0]).max(f.hi[1] - f.lo[1]), over) {
        p.note = Some(why);
        return p;
    }
    let leave = op.leave.max(0.0);
    let (nx, ny, cell) = (f.hm.nx, f.hm.ny, f.hm.cell);
    // ---- corners only: where a bigger ball could not reach down to the model ---------
    let corners: Option<Vec<f32>> = (op.rest_tool > op.diameter + 1e-6).then(|| {
        let big = mesh::Cutter { radius: op.rest_tool / 2.0, corner: op.rest_tool / 2.0, taper: 0.0 };
        let centres = f.hm.tool_surface(&big);
        let reach = (big.radius / cell).ceil() as isize;
        // the surface that ball leaves: the underside of every place it can be
        let mut left = vec![false; nx * ny];
        for j in 0..ny as isize {
            for i in 0..nx as isize {
                // where the big ball rests on this very spot it leaves nothing here: no need to look round
                let here = j as usize * nx + i as usize;
                if centres[here] - f.hm.height(i as usize, j as usize) < 0.04 {
                    continue;
                }
                let mut low = f64::MAX;
                for b in (j - reach).max(0)..=(j + reach).min(ny as isize - 1) {
                    for a in (i - reach).max(0)..=(i + reach).min(nx as isize - 1) {
                        let d = (((a - i) * (a - i) + (b - j) * (b - j)) as f64).sqrt() * cell;
                        if d <= big.radius {
                            low = low.min(centres[b as usize * nx + a as usize] as f64 + big.lift(d));
                        }
                    }
                }
                let k = j as usize * nx + i as usize;
                left[k] = low - f.hm.height(i as usize, j as usize) as f64 > 0.05 + cell * 0.3;
            }
        }
        distances(&left, nx, ny)
    });
    // ---- or only where the toolpaths before have left more on the model than is wanted ------
    let standing: Option<Vec<bool>> = stock_left.map(|st| {
        let at = |k: usize| [f.hm.origin[0] + ((k % nx) as f64 + 0.5) * cell, f.hm.origin[1] + ((k / nx) as f64 + 0.5) * cell];
        let reach = (r / cell).ceil() as isize;
        // (how far the underside of the tool is above its tip, by the square of how many cells it is from the axis)
        let lifts: Vec<f64> = (0..).map(|d2| (d2 as f64).sqrt() * cell).take_while(|d| *d <= r).map(|d| f.tool.lift(d)).collect();
        // ---- what this tool would take: wherever the stock stands above what it would leave there ----
        let mut over_it = vec![f32::NEG_INFINITY; nx * ny];
        for (k, over_it) in over_it.iter_mut().enumerate() {
            let [x, y] = at(k);
            let stands = stock_at(st, x, y);
            let (i, j) = (k % nx, k / nx);
            let own = f.hm.height(i, j) as f64;
            if stands - own.max(f.lowest) < 0.05 + leave {
                continue;
            }
            let beside = |o: usize| (j + o / 3).saturating_sub(1).min(ny - 1) * nx + (i + o % 3).saturating_sub(1).min(nx - 1);
            // (the two grids do not line up at a wall: what stands within a cell of one is the wall itself)
            if (0..9).any(|o| f.hm.height(beside(o) % nx, beside(o) / nx) as f64 > own + 3.0 * cell) {
                continue;
            }
            // (the underside of the tool at every place it can be. With `off`, at the worst of that place and
            // half a stepover to each side of it: the passes come only so near to the best one)
            let spot = |a: isize, b: isize| -> f64 {
                if a < 0 || b < 0 || a >= nx as isize || b >= ny as isize {
                    return f64::MIN;
                }
                let d2 = (a - i as isize).pow(2) + (b - j as isize).pow(2);
                lifts.get(d2 as usize).map_or(f64::MAX, |l| f.surface[b as usize * nx + a as usize] as f64 + l)
            };
            let under = |off: isize| {
                let mut low = f64::MAX;
                for b in (j as isize - reach).max(0)..=(j as isize + reach).min(ny as isize - 1) {
                    for a in (i as isize - reach).max(0)..=(i as isize + reach).min(nx as isize - 1) {
                        let mut here = spot(a, b);
                        if off > 0 && here < low {
                            here = here.max(spot(a - off, b)).max(spot(a + off, b)).max(spot(a, b - off)).max(spot(a, b + off));
                        }
                        low = low.min(here);
                    }
                }
                low
            };
            let low = under(0);
            // (where the tool cannot get down to the model, at the foot of a wall, some always stays: there the
            // stock has to stand above the tip itself to be worth coming for)
            let reaches = low - own.max(f.lowest) < 0.05 + leave;
            if if reaches { stands - low > 0.05 && (stands - low > r || stands - under((0.5 * over / cell).round() as isize) > 0.05) } else { (0..9).all(|o| stands - f.surface[beside(o)] as f64 > 0.1) } {
                *over_it = stands as f32;
            }
        }
        // ---- and a spot is worth visiting if the tool, as low as the model lets it go there, is in any of that.
        // (Anywhere under it, not only under its tip: on a slope a ball cuts with its side, and at the foot of a
        // chamfer along the part's edge its tip is out over nothing) ----
        let floor = st.bottom.min(f.lowest) as f32 - 1.0;
        let rests = mesh::HeightMap { z: over_it, floor, ..f.hm }.tool_surface(&f.tool);
        let left: Vec<bool> = (0..nx * ny).map(|k| rests[k] - f.surface[k] > 0.02).collect();
        // (and a cell to any side, so that a pass begins and ends clear of it: but not over an edge, where the
        // tool would go all the way down the side of the part and up again at the end of every pass)
        (0..nx * ny)
            .map(|k| {
                left[k] || (0..9).any(|o| {
                    let n = ((k / nx + o / 3).saturating_sub(1).min(ny - 1)) * nx + (k % nx + o % 3).saturating_sub(1).min(nx - 1);
                    left[n] && f.surface[k] > f.surface[n] - 3.0 * cell as f32
                })
            })
            .collect()
    });
    let touch = (r / cell) as f32 + 1.0;
    let ball_or_flat = &f.tool;
    let flat_limit = op.slope;
    let lifted = std::cell::Cell::new(0.0f64);
    let height = |x, y| {
        let k = f.cell(x, y)?;
        if !(f.inside)(x, y) || (flat_limit > 0.0 && f.steep[k] as f64 > flat_limit) || corners.as_ref().is_some_and(|d| d[k] > touch) || standing.as_ref().is_some_and(|d| !d[k]) {
            return None;
        }
        let z = (f.hm.drop_cutter(x, y, ball_or_flat) + leave).max(f.lowest);
        // (the very edge of the part runs through this spot, and here the tool is already over it)
        if standing.is_some() && z < f.surface[k] as f64 - 3.0 * cell {
            return None;
        }
        // where the holder would touch the model, the tool is held up clear of it
        match f.holder.as_ref().map(|h| h[k] as f64) {
            Some(floor) if floor > z => {
                lifted.set(lifted.get().max(floor - z));
                Some(floor)
            }
            _ => Some(z),
        }
    };
    let paths = if op.pattern != Pattern::Passes {
        match surface_pattern(op, g, &f, over, &height) {
            Ok(paths) => paths,
            Err(e) => {
                p.note = Some(e);
                return p;
            }
        }
    } else if op.trochoidal {
        // circles 0.8 of the tool across, each moved on by the stepover
        raster_circles([f.lo[0] - r, f.lo[1] - r], [f.hi[0] + r, f.hi[1] + r], 0.4 * op.diameter.max(0.1), over, 2.0 * cell, height)
    } else {
        raster([f.lo[0] - r, f.lo[1] - r], [f.hi[0] + r, f.hi[1] + r], over, cell, height)
    };
    if lifted.get() > 0.01 {
        p.warnings.push(format!("The holder would touch the model: the tool is held up by as much as {:.1} mm there, leaving material. A tool that sticks out further would reach", lifted.get()));
    }
    p.depths = vec![0.0];
    if op.low_links {
        p.hops = f.hops(&paths);
    }
    p.paths3 = paths;
    if p.paths3.is_empty() {
        p.note = Some(if standing.is_some() { "The toolpaths before left nothing for this one".into() } else if corners.is_some() { "The bigger tool left nothing in the corners for this one".into() } else { "Nothing of the model is inside these limits".into() });
    }
    p
}

/// Round the model at one height after another, from the top down: at each
/// height the tool follows the line on which it just touches the model.
/// This is the pass for steep walls, where passes side by side leave steps.
fn plan_waterline(op: &Op, g: &Geometry) -> Plan {
    let mut p = Plan::default();
    let f = match Finish::new(op, g, "Waterline") {
        Ok(f) => f,
        Err(e) => {
            p.note = Some(e);
            return p;
        }
    };
    let (nx, ny, cell) = (f.hm.nx, f.hm.ny, f.hm.cell);
    let r = f.tool.radius;
    let step = if op.step_down > 1e-6 { op.step_down } else { 0.5 };
    let top = f.hi[2] + op.leave.max(0.0);
    if let Some(why) = levels_out_of_reason(top - f.lowest, step) {
        p.note = Some(why);
        return p;
    }
    let levels = (((top - f.lowest) / step - 1e-9).ceil() as usize).max(1);
    let floor = f.hm.floor as f64 + op.leave.max(0.0);
    let held = std::cell::Cell::new(false);
    for n in 1..=levels {
        let z = (top - (top - f.lowest) * n as f64 / levels as f64).max(f.lowest);
        // (a hair above the level: exactly on a flat the line has nowhere definite to go)
        let field = Field { origin: [f.hm.origin[0] + 0.5 * cell, f.hm.origin[1] + 0.5 * cell], cell, nx, ny, d: f.surface.iter().map(|s| z as f32 + 0.004 - *s).collect() };
        for c in field.contours(0.0) {
            let mut piece: Vec<[f64; 3]> = Vec::new();
            let done = |piece: &mut Vec<[f64; 3]>, out: &mut Vec<Vec<[f64; 3]>>| {
                let long: f64 = piece.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
                if piece.len() > 1 && long > r {
                    out.push(std::mem::take(piece));
                }
                piece.clear();
            };
            for q in c.pts.iter().chain(c.closed.then_some(&c.pts[0])) {
                // within the stock, inside the boundary, and on a wall steep enough to be worth it
                let in_reach = q[0] >= f.lo[0] - r - cell && q[0] <= f.hi[0] + r + cell && q[1] >= f.lo[1] - r - cell && q[1] <= f.hi[1] + r + cell;
                let wanted = in_reach && (f.inside)(q[0], q[1]) && f.cell(q[0], q[1]).is_some_and(|k| {
                    // steepness of the wall this line runs along: the steepest of the cells round the point
                    let (i, j) = (k % nx, k / nx);
                    let steepest = (0..9).filter_map(|o| {
                        let (a, b) = ((i + o % 3).checked_sub(1)?, (j + o / 3).checked_sub(1)?);
                        (a < nx && b < ny).then(|| f.steep[b * nx + a])
                    }).fold(0.0f32, f32::max);
                    let clear = f.holder.as_ref().is_none_or(|h| h[k] as f64 <= z + 1e-6);
                    if !clear {
                        held.set(true);
                    }
                    clear && (op.slope <= 0.0 || steepest as f64 >= op.slope)
                });
                if wanted {
                    // the line was read off a grid: move the point out from the model until
                    // the tool, at this height, really is clear of it
                    let mut at = *q;
                    if let Some(k) = f.cell(q[0], q[1]) {
                        let (i, j) = (k % nx, k / nx);
                        let s = |a: usize, b: usize| f.surface[b.min(ny - 1) * nx + a.min(nx - 1)] as f64;
                        let (gx, gy) = (s(i + 1, j) - s(i.saturating_sub(1), j), s(i, j + 1) - s(i, j.saturating_sub(1)));
                        let len = gx.hypot(gy);
                        if len > 1e-9 {
                            // downhill on the tool's surface is away from the model
                            let (dx, dy) = (-gx / len * cell / 8.0, -gy / len * cell / 8.0);
                            for _ in 0..24 {
                                if f.hm.drop_cutter(at[0], at[1], &f.tool) + op.leave.max(0.0) <= z + 0.01 {
                                    break;
                                }
                                at = [at[0] + dx, at[1] + dy];
                            }
                        }
                    }
                    piece.push([at[0], at[1], z.max(floor)]);
                } else {
                    done(&mut piece, &mut p.paths3);
                }
            }
            done(&mut piece, &mut p.paths3);
        }
    }
    p.depths = vec![0.0];
    if held.get() {
        p.warnings.push("The holder would touch the model low down: those passes are left out. A tool that sticks out further would reach".into());
    }
    if op.low_links {
        p.hops = f.hops(&p.paths3);
    }
    if p.paths3.is_empty() {
        p.note = Some("Nothing of the model is steep enough, or inside these limits, for a waterline pass".into());
    }
    p
}

/// The flat, level areas of a model, each finished at its own height with
/// passes side by side. The tool stays where it can sit down at that height,
/// so it runs up to the walls round a flat without touching them.
fn plan_flats(op: &Op, g: &Geometry) -> Plan {
    let mut p = Plan::default();
    let f = match Finish::new(op, g, "Flats") {
        Ok(f) => f,
        Err(e) => {
            p.note = Some(e);
            return p;
        }
    };
    let (nx, ny, cell) = (f.hm.nx, f.hm.ny, f.hm.cell);
    let r = f.tool.radius;
    let over = (op.diameter * op.step_over.clamp(0.05, 0.95)).max(cell);
    let leave = op.leave.max(0.0);
    // ---- cells of the model that are level with all their neighbours ------------------
    let level = |i: usize, j: usize| -> Option<f32> {
        if !f.hm.covered(i, j) || i == 0 || j == 0 || i + 1 >= nx || j + 1 >= ny {
            return None;
        }
        let h = f.hm.z[j * nx + i];
        [(i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)].iter().all(|(a, b)| f.hm.covered(*a, *b) && (f.hm.z[b * nx + a] - h).abs() < 0.004).then_some(h)
    };
    // ---- the heights there are flats at, biggest area first is not needed: top down ------
    let mut heights: std::collections::BTreeMap<i64, usize> = std::collections::BTreeMap::new();
    for j in 0..ny {
        for i in 0..nx {
            if let Some(h) = level(i, j) {
                *heights.entry((h as f64 * 50.0).round() as i64).or_default() += 1;
            }
        }
    }
    // a flat worth a pass is at least as big as the end of the tool
    let enough = ((std::f64::consts::PI * r * r * 0.5) / (cell * cell)).max(12.0) as usize;
    let touch = (r / cell) as f32;
    let held = std::cell::Cell::new(false);
    for (key, count) in heights.iter().rev() {
        if *count < enough {
            continue;
        }
        let z = *key as f64 / 50.0;
        if z < f.lowest - 1e-6 {
            continue;
        }
        let flat: Vec<bool> = (0..nx * ny).map(|k| level(k % nx, k / nx).is_some_and(|h| (h as f64 - z).abs() < 0.011)).collect();
        let near = distances(&flat, nx, ny);
        let paths = raster([f.lo[0] - r, f.lo[1] - r], [f.hi[0] + r, f.hi[1] + r], over, cell, |x, y| {
            let k = f.cell(x, y)?;
            // over the flat or just off its edge, where the tool can come down to it
            let clear = f.holder.as_ref().is_none_or(|h| h[k] as f64 <= z + leave + 1e-6);
            if !clear && near[k] <= touch {
                held.set(true);
            }
            (clear && (f.inside)(x, y) && near[k] <= touch && f.surface[k] as f64 - leave <= z + 0.012).then_some(z + leave)
        });
        p.paths3.extend(paths);
    }
    p.depths = vec![0.0];
    if held.get() {
        p.warnings.push("The holder would touch the model over part of a flat: that part is left. A tool that sticks out further would reach".into());
    }
    if op.low_links {
        p.hops = f.hops(&p.paths3);
    }
    if p.paths3.is_empty() {
        p.note = Some("The model has no flat, level areas big enough for this tool".into());
    }
    p
}

/// For every cell of a grid, how far (in cells) to the nearest cell that is
/// marked. The exact distance, by the two-pass method of Felzenszwalb and
/// Huttenlocher.
fn distances(marked: &[bool], nx: usize, ny: usize) -> Vec<f32> {
    const FAR: f32 = 1e12;
    // one line at a time: the lower envelope of parabolas standing on each cell
    fn line(f: &[f32], out: &mut [f32], v: &mut Vec<usize>, z: &mut Vec<f32>) {
        let n = f.len();
        v.clear();
        z.clear();
        v.push(0);
        z.push(f32::NEG_INFINITY);
        z.push(f32::INFINITY);
        for q in 1..n {
            loop {
                let p = *v.last().unwrap();
                let s = ((f[q] + (q * q) as f32) - (f[p] + (p * p) as f32)) / (2.0 * q as f32 - 2.0 * p as f32);
                if s <= z[v.len() - 1] && v.len() > 1 {
                    v.pop();
                    z.pop();
                } else {
                    let k = v.len();
                    z[k] = s;
                    v.push(q);
                    z.push(f32::INFINITY);
                    break;
                }
            }
        }
        let mut k = 0;
        for (q, o) in out.iter_mut().enumerate() {
            while z[k + 1] < q as f32 {
                k += 1;
            }
            let p = v[k];
            *o = (q as f32 - p as f32).powi(2) + f[p];
        }
    }
    let mut d: Vec<f32> = marked.iter().map(|m| if *m { 0.0 } else { FAR }).collect();
    let (mut v, mut z) = (Vec::new(), Vec::new());
    let mut col = vec![0.0f32; ny];
    let mut out = vec![0.0f32; ny.max(nx)];
    for i in 0..nx {
        for j in 0..ny {
            col[j] = d[j * nx + i];
        }
        line(&col, &mut out[..ny], &mut v, &mut z);
        for j in 0..ny {
            d[j * nx + i] = out[j];
        }
    }
    let mut row = vec![0.0f32; nx];
    for j in 0..ny {
        row.copy_from_slice(&d[j * nx..(j + 1) * nx]);
        line(&row, &mut out[..nx], &mut v, &mut z);
        d[j * nx..(j + 1) * nx].copy_from_slice(&out[..nx]);
    }
    for v in &mut d {
        *v = v.sqrt();
    }
    d
}

// ---- adaptive clearing ------------------------------------------------------------------

/// One area cleared from one way in.
struct Cleared {
    /// Where the tool spirals down, when it cannot come in from the open: centre and radius.
    helix: Option<([f64; 2], f64)>,
    /// How far each grid point is from the way in, going round whatever is in the way; mm.
    reached: Vec<f32>,
    /// The passes, nearest the way in first: which step out each is (from 1), and its points.
    passes: Vec<(usize, Vec<[f64; 2]>)>,
}

/// How far every allowed point of a grid is from the nearest source, going
/// only through allowed points (so round an island, not through it).
fn travel(allowed: &[bool], sources: &[usize], nx: usize, ny: usize, cell: f64) -> Vec<f32> {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    let mut d = vec![f32::INFINITY; nx * ny];
    // in thousandths of a cell, so the queue can order whole numbers
    let mut far = vec![u32::MAX; nx * ny];
    let mut queue: BinaryHeap<Reverse<(u32, usize)>> = BinaryHeap::new();
    for k in sources {
        if allowed[*k] {
            far[*k] = 0;
            queue.push(Reverse((0, *k)));
        }
    }
    // straight, diagonal and knight's-move neighbours: near enough to true distance in every direction
    const STEPS: [(i32, i32, u32); 16] = [
        (1, 0, 1000), (-1, 0, 1000), (0, 1, 1000), (0, -1, 1000),
        (1, 1, 1414), (1, -1, 1414), (-1, 1, 1414), (-1, -1, 1414),
        (2, 1, 2236), (2, -1, 2236), (-2, 1, 2236), (-2, -1, 2236),
        (1, 2, 2236), (1, -2, 2236), (-1, 2, 2236), (-1, -2, 2236),
    ];
    while let Some(Reverse((dist, k))) = queue.pop() {
        if dist > far[k] {
            continue;
        }
        let (i, j) = ((k % nx) as i32, (k / nx) as i32);
        for (di, dj, cost) in STEPS {
            let (a, b) = (i + di, j + dj);
            if a < 0 || b < 0 || a >= nx as i32 || b >= ny as i32 {
                continue;
            }
            let n = b as usize * nx + a as usize;
            if !allowed[n] {
                continue;
            }
            // a knight's move must not jump a corner of something in the way
            if cost == 2236 && !(allowed[(j + dj.signum() * (dj.abs() / 2).max(0)) as usize * nx + (i + di.signum() * (di.abs() / 2).max(0)) as usize] && allowed[(j + dj - dj.signum() * (dj.abs() / 2)) as usize * nx + (i + di - di.signum() * (di.abs() / 2)) as usize]) {
                continue;
            }
            if dist + cost < far[n] {
                far[n] = dist + cost;
                queue.push(Reverse((far[n], n)));
            }
        }
    }
    for k in 0..nx * ny {
        if far[k] != u32::MAX {
            d[k] = (far[k] as f64 / 1000.0 * cell) as f32;
        }
    }
    d
}

/// Clear everything the tool's centre is allowed to reach, working outwards
/// from where it can get in: from `open` ground (where it is clear of the
/// stock) if there is any, and by spiralling down in the roomiest spot of
/// whatever cannot be reached from there. Each pass is `step` further out
/// than the last, so the tool never takes more than that sideways, except
/// where the way is too narrow for it to take less. `origin` is where grid
/// point (0, 0) is; `r` is the tool's radius.
#[allow(clippy::too_many_arguments)]
fn clear_outwards(allowed: &[bool], open: &[bool], nx: usize, ny: usize, cell: f64, origin: [f64; 2], r: f64, step: f64) -> Vec<Cleared> {
    let mut out = Vec::new();
    let mut todo: Vec<bool> = allowed.to_vec();
    // how much room there is round each point
    let room = distances(&allowed.iter().map(|a| !*a).collect::<Vec<_>>(), nx, ny);
    let at = |k: usize| [origin[0] + (k % nx) as f64 * cell, origin[1] + (k / nx) as f64 * cell];
    let mut first = true;
    for _ in 0..48 {
        let (sources, helix): (Vec<usize>, Option<([f64; 2], f64)>) = if std::mem::take(&mut first) && open.iter().zip(allowed).any(|(o, a)| *o && *a) {
            ((0..nx * ny).filter(|k| open[*k] && allowed[*k]).collect(), None)
        } else {
            // the roomiest place left: spiral down there, as wide as fits
            let Some(seed) = (0..nx * ny).filter(|k| todo[*k]).max_by(|a, b| room[*a].total_cmp(&room[*b])) else { break };
            let turn = (0.8 * r).min((room[seed] as f64 - 1.0) * cell * 0.9).max(0.0);
            let turn = if turn < 0.15 * r { 0.0 } else { turn };
            let c = at(seed);
            let near = (turn / cell).ceil() as i32 + 1;
            let (si, sj) = ((seed % nx) as i32, (seed / nx) as i32);
            let mut src = vec![seed];
            for b in (sj - near).max(0)..=(sj + near).min(ny as i32 - 1) {
                for a in (si - near).max(0)..=(si + near).min(nx as i32 - 1) {
                    let k = b as usize * nx + a as usize;
                    if allowed[k] && (((a - si) * (a - si) + (b - sj) * (b - sj)) as f64).sqrt() * cell <= turn {
                        src.push(k);
                    }
                }
            }
            (src, Some((c, turn)))
        };
        if sources.is_empty() || !todo.iter().any(|t| *t) {
            break;
        }
        let reached = travel(allowed, &sources, nx, ny, cell);
        let furthest = (0..nx * ny).filter(|k| reached[*k].is_finite()).map(|k| reached[k]).fold(0.0f32, f32::max) as f64;
        let mut passes = Vec::new();
        let steps = (furthest / step).ceil() as usize;
        for n in 1..=steps {
            let level = n as f64 * step;
            // the line this far from the way in; whatever is not allowed counts as further still
            let field = Field { origin, cell, nx, ny, d: (0..nx * ny).map(|k| if reached[k].is_finite() { reached[k] - level as f32 } else { 1e6 }).collect() };
            for c in field.contours(0.0) {
                // only where it runs through open ground: along a wall it is the wall's line, not a pass
                let inside = |q: &[f64; 2]| {
                    let (i, j) = (((q[0] - origin[0]) / cell).round() as i32, ((q[1] - origin[1]) / cell).round() as i32);
                    (-1..=1).all(|b| (-1..=1).all(|a| i + a >= 0 && j + b >= 0 && i + a < nx as i32 && j + b < ny as i32 && allowed[(j + b) as usize * nx + (i + a) as usize]))
                };
                // checked all the way along, not just at the corners: a long straight run
                // has few points, and what lies between them matters as much
                let mut ring: Vec<[f64; 2]> = c.pts.clone();
                if c.closed && !ring.is_empty() {
                    ring.push(ring[0]);
                }
                let mut piece: Vec<[f64; 2]> = Vec::new();
                let mut pieces: Vec<Vec<[f64; 2]>> = Vec::new();
                if ring.first().is_some_and(&inside) {
                    piece.push(ring[0]);
                }
                for w in ring.windows(2) {
                    let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                    let m = ((len / (cell * 0.5)).ceil() as usize).max(1);
                    for s in 1..=m {
                        let t = s as f64 / m as f64;
                        let q = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
                        if inside(&q) {
                            // a corner, or the first or last point of a stretch
                            if s == m || piece.is_empty() {
                                piece.push(q);
                            } else if s + 1 <= m {
                                let t2 = (s + 1) as f64 / m as f64;
                                let next = [w[0][0] + (w[1][0] - w[0][0]) * t2, w[0][1] + (w[1][1] - w[0][1]) * t2];
                                if !inside(&next) {
                                    piece.push(q);
                                }
                            }
                        } else if !piece.is_empty() {
                            pieces.push(std::mem::take(&mut piece));
                        }
                    }
                }
                if !piece.is_empty() {
                    pieces.push(piece);
                }
                // a ring broken somewhere else than at its start is one piece, not two
                if c.closed && pieces.len() > 1 && ring.first().is_some_and(&inside) {
                    let head = pieces.remove(0);
                    let tail = pieces.last_mut().unwrap();
                    tail.extend(head.into_iter().skip(1));
                }
                for piece in pieces {
                    if piece.len() > 1 {
                        passes.push((n, piece));
                    }
                }
            }
        }
        // short scraps are not worth a move to
        passes.retain(|(_, pts)| pts.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>() > (r * 0.3).max(2.0 * cell));
        let mut got = 0;
        for k in 0..nx * ny {
            if reached[k].is_finite() && std::mem::take(&mut todo[k]) {
                got += 1;
            }
        }
        if got == 0 {
            break;
        }
        out.push(Cleared { helix, reached, passes });
    }
    out
}

/// The passes of one cleared area as paths at a depth: down a spiral where
/// there is one, then pass after pass, staying down across ground already
/// cleared and lifting only where something is in the way. `ramp` is the
/// tangent of the spiral's slope; `wall` is a last pass along the walls.
#[allow(clippy::too_many_arguments)]
fn clearing_paths(area: &Cleared, allowed: &[bool], nx: usize, ny: usize, cell: f64, origin: [f64; 2], step: f64, above: f64, z: f64, ramp: f64, wall: &[Vec<[f64; 2]>], loops: Option<(f64, f64)>) -> Vec<Vec<[f64; 3]>> {
    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut cur: Vec<[f64; 3]> = Vec::new();
    if let Some((c, turn)) = area.helix {
        if turn > 0.0 {
            // round and down, then once round at depth to leave a flat floor
            let drop = (std::f64::consts::TAU * turn * ramp).max(0.05);
            let turns = ((above - z) / drop).max(0.0);
            let n = ((turns + 1.0) * 24.0).ceil() as usize;
            for k in 0..=n {
                let t = k as f64 / 24.0;
                let a = t * std::f64::consts::TAU;
                cur.push([c[0] + turn * a.cos(), c[1] + turn * a.sin(), (above - t * drop).max(z)]);
            }
        } else {
            cur.push([c[0], c[1], above]);
            cur.push([c[0], c[1], z]);
        }
    }
    // whether the tool can go straight from one place to another at depth. Over ground that
    // passes up to `done` have cleared it cuts nothing; it may also cut its way a short
    // distance into the next band, which is how it gets from one pass out to the next
    let clear_to = |from: [f64; 2], to: [f64; 2], done: usize| -> bool {
        let len = (to[0] - from[0]).hypot(to[1] - from[1]);
        let n = ((len / (cell * 0.5)).ceil() as usize).max(1);
        let mut cutting = 0.0;
        for s in 0..=n {
            let t = s as f64 / n as f64;
            let (i, j) = ((((from[0] + (to[0] - from[0]) * t) - origin[0]) / cell).round() as i32, (((from[1] + (to[1] - from[1]) * t) - origin[1]) / cell).round() as i32);
            if i < 0 || j < 0 || i >= nx as i32 || j >= ny as i32 {
                return false;
            }
            let k = j as usize * nx + i as usize;
            if !allowed[k] || area.reached[k] as f64 > (done + 1) as f64 * step + cell {
                return false;
            }
            if area.reached[k] as f64 > done as f64 * step + cell {
                cutting += len / n as f64;
            }
        }
        cutting <= 5.0 * step
    };
    // trochoidal: the odd passes are the lines the circles are centred on, each circle
    // reaching from the pass before to the pass after, so the even ones are not cut as such
    let mut waiting: Vec<(usize, Vec<[f64; 2]>)> = area.passes.iter().filter(|p| loops.is_none() || p.0 % 2 == 1).cloned().collect();
    let last = waiting.iter().map(|p| p.0).max().unwrap_or(0);
    let safe = |q: [f64; 2]| {
        let (i, j) = (((q[0] - origin[0]) / cell).round() as i32, ((q[1] - origin[1]) / cell).round() as i32);
        (-1..=1).all(|b| (-1..=1).all(|a| i + a >= 0 && j + b >= 0 && i + a < nx as i32 && j + b < ny as i32 && allowed[(j + b) as usize * nx + (i + a) as usize]))
    };
    let how_far = |q: [f64; 2]| {
        let (i, j) = (((q[0] - origin[0]) / cell).round() as i32, ((q[1] - origin[1]) / cell).round() as i32);
        if i < 0 || j < 0 || i >= nx as i32 || j >= ny as i32 {
            return f32::INFINITY;
        }
        let k = j as usize * nx + i as usize;
        // allowed ground that is no part of this area was clear before it began
        if area.reached[k].is_finite() { area.reached[k] } else if allowed[k] { 0.0 } else { f32::INFINITY }
    };
    // a pass as circles stepping along it: each begins on the side already cleared, goes round
    // counter-clockwise (climb milling), and is pulled in wherever it would leave the allowed ground
    let circles = |line: &[[f64; 2]], round: f64, forward: f64| -> Vec<[f64; 2]> {
        use std::f64::consts::TAU;
        let lens: Vec<f64> = line.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).collect();
        let total: f64 = lens.iter().sum();
        let count = (total / forward).ceil() as usize;
        let mut out = Vec::with_capacity((count + 1) * 25);
        let (mut seg, mut before) = (0usize, 0.0);
        for k in 0..=count {
            let s = if count == 0 { 0.0 } else { total * k as f64 / count as f64 };
            while seg + 1 < lens.len() && s > before + lens[seg] {
                before += lens[seg];
                seg += 1;
            }
            let (a, b) = (line[seg], line[seg + 1]);
            let t = if lens[seg] > 1e-12 { ((s - before) / lens[seg]).clamp(0.0, 1.0) } else { 0.0 };
            let mid = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            let heading = (b[1] - a[1]).atan2(b[0] - a[0]);
            // which side is the cleared one: the nearer the way in
            let side = |turn: f64| how_far([mid[0] + round * (heading + turn).cos(), mid[1] + round * (heading + turn).sin()]);
            let begin = heading + if side(TAU / 4.0) <= side(-TAU / 4.0) { TAU / 4.0 } else { -TAU / 4.0 };
            for n in 0..=24 {
                let ang = begin + TAU * n as f64 / 24.0;
                let mut reach = round;
                let mut q = [mid[0] + reach * ang.cos(), mid[1] + reach * ang.sin()];
                while reach > 0.0 && !safe(q) {
                    reach = (reach - cell * 0.5).max(0.0);
                    q = [mid[0] + reach * ang.cos(), mid[1] + reach * ang.sin()];
                }
                out.push(q);
            }
        }
        out
    };
    waiting.extend(wall.iter().map(|w| (last + 1, w.clone())));
    for level in 1..=last + 1 {
        loop {
            // of this step's passes, the one that starts nearest
            let pos = cur.last().map(|q| [q[0], q[1]]);
            let near = |q: &[f64; 2]| pos.map_or(0.0, |p| (q[0] - p[0]).hypot(q[1] - p[1]));
            let Some(pick) = (0..waiting.len()).filter(|k| waiting[*k].0 == level).min_by(|a, b| {
                let ends = |k: usize| near(&waiting[k].1[0]).min(near(waiting[k].1.last().unwrap()));
                ends(*a).total_cmp(&ends(*b))
            }) else {
                break;
            };
            let (_, mut pts) = waiting.swap_remove(pick);
            let closed = pts.len() > 2 && (pts[0][0] - pts[pts.len() - 1][0]).abs() < 1e-9 && (pts[0][1] - pts[pts.len() - 1][1]).abs() < 1e-9;
            if closed {
                // a loop can be joined anywhere. Not at its nearest point, though, which would
                // mean pushing straight out into the uncut band: a little way further round, so
                // the tool slides out to the new pass at a shallow angle
                pts.pop();
                let mut k = (0..pts.len()).min_by(|a, b| near(&pts[*a]).total_cmp(&near(&pts[*b]))).unwrap_or(0);
                if pos.is_some() {
                    let mut gone = 0.0;
                    while gone < 3.0 * step {
                        let next = (k + 1) % pts.len();
                        gone += (pts[next][0] - pts[k][0]).hypot(pts[next][1] - pts[k][1]);
                        k = next;
                        if gone == 0.0 {
                            break;
                        }
                    }
                }
                pts.rotate_left(k);
                pts.push(pts[0]);
            } else if near(pts.last().unwrap()) < near(&pts[0]) {
                pts.reverse();
            }
            if let (Some((round, forward)), true) = (loops, level <= last) {
                pts = circles(&pts, round, forward);
            }
            // the wall pass is over ground everything before it cleared
            let done = if level > last { last } else { level - 1 };
            let stay = pos.is_some_and(|p| clear_to(p, pts[0], done));
            if !stay && !cur.is_empty() {
                out.push(std::mem::take(&mut cur));
            }
            cur.extend(pts.iter().map(|q| [q[0], q[1], z]));
        }
    }
    if cur.len() > 1 {
        out.push(cur);
    }
    out
}

/// A slot wider than the tool, cut trochoidally along the chosen lines: the
/// tool goes round in circles, each a stepover further along than the last,
/// so it only ever cuts a thin crescent. Down a spiral at the start, and once
/// round the walls at the end to take off the cusps the circles leave.
fn plan_trochoid(op: &Op, g: &Geometry, depths: Vec<f64>) -> Plan {
    use std::f64::consts::TAU;
    let mut p = Plan { depths, ..Default::default() };
    let r = (op.diameter / 2.0).max(0.01);
    let mut width = op.slot_width;
    if width > 1.9 * op.diameter {
        // any wider and the circles would leave a strip standing down the middle
        width = 1.9 * op.diameter;
        p.warnings.push(format!("A trochoidal slot can be at most 1.9 times the tool's diameter: cut {:.2} mm wide. For a wider one use a bigger tool, or a Pocket", width));
    }
    let round = (width / 2.0 - r).max(0.0);
    if round < 0.02 {
        p.note = Some("Nothing left for the tool to go round in: make the slot wider".into());
        return p;
    }
    let step = (op.diameter * op.step_over.clamp(0.02, 0.95)).max(0.02);
    let top = g.stock_z.map_or(0.0, |z| z.1);
    let ramp = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
    let chains = chosen(op, g, false);
    if chains.is_empty() {
        p.note = Some("No line to cut the slot along".into());
        return p;
    }
    const ROUND: usize = 48;
    for c in &chains {
        let mut line = c.pts.clone();
        if c.closed && !line.is_empty() {
            line.push(line[0]);
        }
        line.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
        // a single point is a round hole opened out; otherwise where the line is, and which way it heads, at a distance along
        let lens: Vec<f64> = line.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).collect();
        let total: f64 = lens.iter().sum();
        if line.is_empty() {
            continue;
        }
        let along = |s: f64| -> ([f64; 2], f64) {
            let mut left = s;
            for (k, l) in lens.iter().enumerate() {
                if left <= *l || k + 1 == lens.len() {
                    let t = (left / l).clamp(0.0, 1.0);
                    let (a, b) = (line[k], line[k + 1]);
                    return ([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], (b[1] - a[1]).atan2(b[0] - a[0]));
                }
                left -= l;
            }
            (line[0], 0.0)
        };
        let loops = (total / step).ceil() as usize;
        // the circles, each begun at its back, where the last one has already cut
        let mut flat: Vec<[f64; 2]> = Vec::new();
        for k in 0..=loops {
            let (mid, heading) = along(if loops == 0 { 0.0 } else { total * k as f64 / loops as f64 });
            let back = heading + TAU / 2.0;
            // counter-clockwise, which climb mills with a right-hand spindle
            for n in 0..=ROUND {
                let a = back + TAU * n as f64 / ROUND as f64;
                flat.push([mid[0] + round * a.cos(), mid[1] + round * a.sin()]);
            }
        }
        // then round the walls
        let wall: Vec<Vec<[f64; 2]>> = if total > 1e-6 {
            let outline = Chain { pts: c.pts.clone(), closed: c.closed };
            Field::new(&[&outline], round + r, RESOLUTION).map_or(Vec::new(), |f| {
                let mut w: Vec<Vec<[f64; 2]>> = f.contours(round).into_iter().map(|q| oriented(q, true).pts).collect();
                if c.closed {
                    w.extend(f.contours(-round).into_iter().map(|q| oriented(q, false).pts));
                }
                w
            })
        } else {
            Vec::new()
        };
        for mut w in wall {
            if w.len() < 3 {
                continue;
            }
            let at = *flat.last().unwrap();
            let k = (0..w.len()).min_by(|a, b| (w[*a][0] - at[0]).hypot(w[*a][1] - at[1]).total_cmp(&(w[*b][0] - at[0]).hypot(w[*b][1] - at[1]))).unwrap_or(0);
            w.rotate_left(k);
            w.push(w[0]);
            flat.extend(w);
        }
        let (first, heading) = along(0.0);
        let back = heading + TAU / 2.0;
        for (k, depth) in p.depths.iter().enumerate() {
            let (z, above) = (top - depth, if k == 0 { top } else { top - p.depths[k - 1] });
            // down a spiral round the first circle, in whole turns so it ends where the circles begin
            let turns = ((above - z) / (TAU * round * ramp).max(0.05)).ceil().max(1.0);
            let n = (turns as usize) * ROUND;
            let mut path: Vec<[f64; 3]> = (0..n)
                .map(|i| {
                    let a = back + TAU * i as f64 / ROUND as f64;
                    [first[0] + round * a.cos(), first[1] + round * a.sin(), above - (above - z) * i as f64 / n as f64]
                })
                .collect();
            path.extend(flat.iter().map(|q| [q[0], q[1], z]));
            p.paths3.push(path);
        }
    }
    if p.paths3.is_empty() {
        p.note = Some("No line to cut the slot along".into());
    }
    p
}

/// Holes made with a milling tool: opened to size down a spiral (circle
/// milling), or threaded with a thread mill going round and up.
fn plan_hole_milling(op: &Op, g: &Geometry, depth: f64) -> Plan {
    use std::f64::consts::TAU;
    let mut p = Plan { depths: vec![depth], ..Default::default() };
    let r = (op.diameter / 2.0).max(0.01);
    let mut holes: Vec<&Hole> = g.holes.iter().filter(|h| op.chains.is_empty() || h.chain.is_some_and(|c| op.chains.contains(&c))).collect();
    holes.sort_by(|a, b| a.at[0].total_cmp(&b.at[0]).then(a.at[1].total_cmp(&b.at[1])));
    let top = g.stock_z.map_or(0.0, |z| z.1);
    let z = top - depth;
    let ramp = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
    let mut small = 0;
    for h in holes {
        let dia = if op.hole_dia > 1e-6 { op.hole_dia } else { h.diameter };
        let c = h.at;
        let at = |round: f64, a: f64, z: f64| [c[0] + round * a.cos(), c[1] + round * a.sin(), z];
        if op.cycle == HoleCycle::ThreadMill {
            // inside a hole the cutter's teeth reach the thread's major diameter; round a boss
            // they reach its minor diameter, 1.227 pitches smaller for a 60 degree thread
            let round = if op.thread_out { (dia - 1.2269 * op.pitch) / 2.0 + r } else { dia / 2.0 - r };
            if round < 0.05 || op.pitch < 0.05 || (op.thread_out && dia - 1.2269 * op.pitch <= 0.0) {
                small += 1;
                continue;
            }
            // climb milling goes counter-clockwise inside a hole and clockwise round a boss. A
            // right-hand thread rises as it goes counter-clockwise, a left-hand one as it goes
            // clockwise: that settles whether the cut runs up from the bottom or down from the top
            let ccw = !op.thread_out;
            let up = ccw != op.thread_left;
            let turn = if ccw { 1.0 } else { -1.0 };
            let (z_from, z_to) = if up { (z, top) } else { (top, z) };
            // the way on and off the thread: from the middle of a hole, or from outside a boss
            let lead = if op.thread_out { r.max(1.0) + 1.0 } else { round / 2.0 };
            let off = |a: f64, zz: f64| if op.thread_out { at(round + 2.0 * lead, a, zz) } else { [c[0], c[1], zz] };
            // a half circle that meets the thread going the way the cut goes
            let arc = |a: f64, zz: f64, coming_on: bool| -> Vec<[f64; 3]> {
                let mid = if op.thread_out { round + lead } else { round - lead };
                let centre = [c[0] + mid * a.cos(), c[1] + mid * a.sin()];
                // about its own centre: from the far side (pi) for a hole, the near side (0) for a boss
                let far_side = if op.thread_out { 0.0 } else { std::f64::consts::PI };
                let wall = far_side + std::f64::consts::PI;
                // round a boss the half circle turns the other way to the cut; in a hole, the same way
                let sense = if op.thread_out { -turn } else { turn };
                (1..=16)
                    .map(|k| k as f64 / 16.0)
                    .map(|t| if coming_on { far_side + sense * std::f64::consts::PI * t } else { wall + sense * std::f64::consts::PI * t })
                    .map(|b| [centre[0] + lead * (a + b).cos(), centre[1] + lead * (a + b).sin(), zz])
                    .collect()
            };
            let start = off(0.0, z_from);
            let mut path = vec![[start[0], start[1], top], start];
            if op.thread_arc {
                path.extend(arc(0.0, z_from, true));
            } else {
                path.push(at(round, 0.0, z_from));
            }
            let n = ((depth / op.pitch).ceil().max(1.0) as usize) * 48;
            let mut end = 0.0;
            for i in 1..=n {
                let gone = op.pitch * i as f64 / 48.0;
                let zz = if up { (z_from + gone).min(z_to) } else { (z_from - gone).max(z_to) };
                end = turn * TAU * i as f64 / 48.0;
                path.push(at(round, end, zz));
                if (zz - z_to).abs() < 1e-12 {
                    break;
                }
            }
            if op.thread_arc {
                path.extend(arc(end, z_to, false));
            } else {
                path.push(off(end, z_to));
            }
            // (clear of the boss before lifting, when the thread was cut downwards round one)
            let last = path[path.len() - 1];
            if (last[2] - top).abs() > 1e-9 {
                path.push([last[0], last[1], top]);
            }
            p.paths3.push(path);
        } else {
            let round = dia / 2.0 - r - op.leave.max(0.0);
            if round < 0.05 {
                small += 1;
                continue;
            }
            // from a circle the tool can spiral down on without leaving a pip, out to size
            let over = (op.diameter * op.step_over.clamp(0.05, 0.95)).max(0.05);
            let mut rounds = vec![round.min(0.9 * r)];
            while rounds[rounds.len() - 1] < round - 1e-9 {
                rounds.push((rounds[rounds.len() - 1] + over).min(round));
            }
            let turns = (depth / (TAU * rounds[0] * ramp).max(0.05)).ceil().max(1.0) as usize;
            let n = turns * 32;
            let mut path: Vec<[f64; 3]> = (0..=n).map(|i| at(rounds[0], TAU * i as f64 / 32.0, top - depth * i as f64 / n as f64)).collect();
            for round in rounds {
                path.extend((0..=32).map(|i| at(round, TAU * i as f64 / 32.0, z)));
            }
            // off the wall before lifting
            path.push([c[0], c[1], z]);
            p.paths3.push(path);
        }
    }
    if small > 0 {
        p.warnings.push(format!("{small} hole{} no bigger than the tool: left alone", if small == 1 { " is" } else { "s are" }));
    }
    if p.paths3.is_empty() {
        p.note = Some(if small > 0 { "The tool is too big for these holes".into() } else { "No circles to mill: this needs circles, with a size, not bare points".into() });
    }
    p
}

/// A pocket's corners after a bigger tool: only where that tool could not
/// reach, worked into from the ground it cleared.
fn plan_pocket_rest(op: &Op, g: &Geometry, field: &Field, depths: Vec<f64>) -> Plan {
    let mut p = Plan { depths, ..Default::default() };
    let r = (op.diameter / 2.0).max(0.01);
    let leave = op.leave.max(0.0);
    let keep = r + leave;
    let (nx, ny, cell) = (field.nx, field.ny, field.cell);
    let allowed: Vec<bool> = field.d.iter().map(|d| (*d as f64) <= -keep).collect();
    if !allowed.iter().any(|a| *a) {
        p.note = Some("The tool does not fit inside this pocket".into());
        return p;
    }
    // what the bigger tool left: inside the pocket, further than its radius from anywhere its middle could be
    let big = op.rest_tool / 2.0;
    let big_centres: Vec<bool> = field.d.iter().map(|d| (*d as f64) <= -(big + leave)).collect();
    let from_big = distances(&big_centres, nx, ny);
    let left: Vec<bool> = (0..nx * ny).map(|k| (field.d[k] as f64) < -leave - cell && from_big[k] as f64 * cell > big + cell).collect();
    if !left.iter().any(|v| *v) {
        p.note = Some("The bigger tool left nothing in this pocket for this one".into());
        return p;
    }
    let from_left = distances(&left, nx, ny);
    let go: Vec<bool> = (0..nx * ny).map(|k| allowed[k] && from_left[k] as f64 * cell <= r).collect();
    let open: Vec<bool> = (0..nx * ny)
        .map(|k| {
            let (i, j) = ((k % nx) as i32, (k / nx) as i32);
            go[k] && (-1..=1).any(|b| (-1..=1).any(|a| {
                let (x, y) = (i + a, j + b);
                x >= 0 && y >= 0 && x < nx as i32 && y < ny as i32 && allowed[y as usize * nx + x as usize] && !go[y as usize * nx + x as usize]
            }))
        })
        .collect();
    let step = (op.diameter * op.step_over.clamp(0.05, 0.95)).max(cell);
    let loops = op.trochoidal.then(|| ((0.4 * op.diameter).max(2.0 * cell), (op.diameter * op.step_over.clamp(0.02, 0.95)).max(0.02)));
    let step = loops.map_or(step, |l| l.0);
    let areas = clear_outwards(&go, &open, nx, ny, cell, field.origin, r, step);
    // the walls, where they are within this tool's reach of what was left
    let mut wall: Vec<Vec<[f64; 2]>> = Vec::new();
    for c in field.contours(-keep) {
        let mut pts = oriented(c, true).pts;
        pts.push(pts[0]);
        let mut piece: Vec<[f64; 2]> = Vec::new();
        for q in pts {
            let (i, j) = (((q[0] - field.origin[0]) / cell).round() as usize, ((q[1] - field.origin[1]) / cell).round() as usize);
            if i < nx && j < ny && from_left[j * nx + i] as f64 * cell <= r + 2.0 * cell {
                piece.push(q);
            } else if piece.len() > 1 {
                wall.push(std::mem::take(&mut piece));
            } else {
                piece.clear();
            }
        }
        if piece.len() > 1 {
            wall.push(piece);
        }
    }
    let top = g.stock_z.map_or(0.0, |z| z.1);
    let ramp = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
    for (k, depth) in p.depths.clone().iter().enumerate() {
        let (z, above) = (top - depth, if k == 0 { top } else { top - p.depths[k - 1] });
        let mut used = vec![false; wall.len()];
        for area in &areas {
            let mut mine: Vec<Vec<[f64; 2]>> = Vec::new();
            for (n, w) in wall.iter().enumerate() {
                let (i, j) = (((w[0][0] - field.origin[0]) / cell).round() as usize, ((w[0][1] - field.origin[1]) / cell).round() as usize);
                let near = (0..9).any(|o| {
                    let (a, b) = ((i + o % 3).saturating_sub(1).min(nx - 1), (j + o / 3).saturating_sub(1).min(ny - 1));
                    area.reached[b * nx + a].is_finite()
                });
                if !used[n] && near {
                    used[n] = true;
                    mine.push(w.clone());
                }
            }
            p.paths3.extend(clearing_paths(area, &allowed, nx, ny, cell, field.origin, step, above, z, ramp, &mine, loops));
        }
        // a corner too tight for any clearing pass still gets its wall
        for (n, w) in wall.iter().enumerate() {
            if !used[n] {
                p.paths3.push(w.iter().map(|q| [q[0], q[1], z]).collect());
            }
        }
    }
    if p.paths3.is_empty() {
        p.note = Some("The bigger tool left nothing in this pocket for this one".into());
    }
    p
}

/// A slot cut under an overhang with a T-slot or dovetail cutter, along the
/// chosen lines. The tool's head is wider than what is above it, so it comes
/// down clear of the stock (or in a hole made for it), runs along the line
/// at one depth, and goes back out the way it came before it lifts.
fn plan_undercut(op: &Op, g: &Geometry, depth: f64) -> Plan {
    let mut p = Plan { depths: vec![depth], ..Default::default() };
    let r = (op.diameter / 2.0).max(0.01);
    let top = g.stock_z.map_or(0.0, |z| z.1);
    let z = top - depth;
    // where the stock is, seen from above: off it by the tool's radius the tool is in the clear
    let stock = g.stock_xy.or_else(|| bounds_of(g.chains.iter().flat_map(|c| c.pts.iter().copied())));
    let clear = |q: [f64; 2]| stock.is_none_or(|(lo, hi)| q[0] < lo[0] - r - 1.0 || q[0] > hi[0] + r + 1.0 || q[1] < lo[1] - r - 1.0 || q[1] > hi[1] + r + 1.0);
    let chains = chosen(op, g, false);
    for c in chains.iter().filter(|c| !c.closed && c.pts.len() >= 2) {
        let mut line = c.pts.clone();
        line.dedup_by(|a, b| (a[0] - b[0]).hypot(a[1] - b[1]) < 1e-9);
        if line.len() < 2 {
            continue;
        }
        if !op.undercut_hole {
            // in from whichever end is off the stock; with neither, the line is carried on
            // backwards from its start until the tool is clear, which cuts a way in from the edge
            if !clear(line[0]) && clear(line[line.len() - 1]) {
                line.reverse();
            }
            if !clear(line[0]) {
                let d = [line[0][0] - line[1][0], line[0][1] - line[1][1]];
                let len = d[0].hypot(d[1]).max(1e-9);
                let (mut far, mut at) = (0.0, line[0]);
                while !clear(at) && far < 5000.0 {
                    far += 0.5;
                    at = [line[0][0] + d[0] / len * far, line[0][1] + d[1] / len * far];
                }
                line.insert(0, at);
                p.warnings.push(format!("The line is carried on {:.1} mm from its start to the edge of the stock, for the tool to come in from the open. For a slot that does not reach an edge, make a hole for the tool's head to go down and tick Starts in a hole", far));
            }
        }
        let wide = op.slot_width > op.diameter + 0.01;
        let mut flat: Vec<[f64; 2]> = Vec::new();
        if wide {
            // wider than the cutter: out along one wall and back along the other
            let by = (op.slot_width - op.diameter) / 2.0;
            let whole = Chain { pts: line.clone(), closed: false };
            let round = Field::new(&[&whole], by + r, RESOLUTION).and_then(|f| f.contours(by).into_iter().max_by(|a, b| a.area().abs().total_cmp(&b.area().abs())));
            if let Some(round) = round {
                let mut pts = oriented(round, true).pts;
                // begun and ended at the tip of the round end where it comes in: the place furthest in the clear
                let d = [line[0][0] - line[1][0], line[0][1] - line[1][1]];
                let len = d[0].hypot(d[1]).max(1e-9);
                let tip = [line[0][0] + d[0] / len * by, line[0][1] + d[1] / len * by];
                let k = (0..pts.len()).min_by(|a, b| (pts[*a][0] - tip[0]).hypot(pts[*a][1] - tip[1]).total_cmp(&(pts[*b][0] - tip[0]).hypot(pts[*b][1] - tip[1]))).unwrap_or(0);
                pts.rotate_left(k);
                pts.push(pts[0]);
                flat = pts;
            }
        }
        if flat.is_empty() {
            flat = line.clone();
            // out the way it came, unless the far end is off the stock too
            if op.undercut_hole || !clear(line[line.len() - 1]) {
                flat.extend(line.iter().rev().skip(1));
            }
        }
        p.paths3.push(flat.iter().map(|q| [q[0], q[1], z]).collect());
    }
    if p.paths3.is_empty() {
        p.note = Some(if chains.iter().any(|c| c.closed) { "An undercut slot is cut along an open line: one the tool can go in and out of at an end".into() } else { "No line to cut the slot along".into() });
    }
    p
}

/// A pocket cleared outwards from a spiral entry: see [`clear_outwards`].
fn plan_adaptive_pocket(op: &Op, g: &Geometry, field: &Field, depths: Vec<f64>) -> Plan {
    let mut p = Plan { depths, ..Default::default() };
    let r = (op.diameter / 2.0).max(0.01);
    let keep = r + op.leave.max(0.0);
    let (nx, ny) = (field.nx, field.ny);
    // where the middle of the tool may be: inside the outline by its radius
    let allowed: Vec<bool> = field.d.iter().map(|d| (*d as f64) <= -keep).collect();
    if !allowed.iter().any(|a| *a) {
        p.note = Some("The tool does not fit inside this pocket".into());
        return p;
    }
    let step = (op.diameter * op.step_over.clamp(0.05, 0.95)).max(field.cell);
    // trochoidal: circles 0.8 of the tool across, moving a stepover along each time;
    // the passes are then half a circle apart
    let loops = op.trochoidal.then(|| ((0.4 * op.diameter).max(2.0 * field.cell), (op.diameter * op.step_over.clamp(0.02, 0.95)).max(0.02)));
    let step = loops.map_or(step, |l| l.0);
    let areas = clear_outwards(&allowed, &vec![false; nx * ny], nx, ny, field.cell, field.origin, r, step);
    // a last pass along the walls, the way round that climb mills
    let wall: Vec<Vec<[f64; 2]>> = field
        .contours(-keep)
        .into_iter()
        .map(|c| {
            let mut pts = oriented(c, true).pts;
            pts.push(pts[0]);
            pts
        })
        .collect();
    let top = g.stock_z.map_or(0.0, |z| z.1);
    let ramp = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
    for (k, depth) in p.depths.clone().iter().enumerate() {
        let (z, above) = (top - depth, if k == 0 { top } else { top - p.depths[k - 1] });
        for area in &areas {
            // each wall goes with the area it bounds: the one whose passes reach it
            let mine: Vec<Vec<[f64; 2]>> = wall
                .iter()
                .filter(|w| {
                    let (i, j) = (((w[0][0] - field.origin[0]) / field.cell).round() as usize, ((w[0][1] - field.origin[1]) / field.cell).round() as usize);
                    (0..9).any(|o| {
                        let (a, b) = ((i + o % 3).saturating_sub(1).min(nx - 1), (j + o / 3).saturating_sub(1).min(ny - 1));
                        area.reached[b * nx + a].is_finite()
                    })
                })
                .cloned()
                .collect();
            p.paths3.extend(clearing_paths(area, &allowed, nx, ny, field.cell, field.origin, step, above, z, ramp, &mine, loops));
        }
    }
    if p.paths3.is_empty() {
        p.note = Some("The tool does not fit inside this pocket".into());
    }
    p
}

/// Roughing a 3D model out of its stock: at each level, from the top of the
/// stock down, the tool clears everywhere it can go without coming closer to
/// the model than the material to be left on it. The clearing is done in
/// passes side by side, then one pass follows the model's shape at that level.
fn plan_rough(op: &Op, g: &Geometry, stock_left: Option<&crate::stock::Stock>) -> Plan {
    let mut p = Plan::default();
    let Some(model) = &g.model else {
        p.note = Some("Rough needs a 3D model: import a STEP, STL or OBJ file".into());
        return p;
    };
    let Some((mlo, mhi)) = model.bounds() else { return p };
    let r = (op.diameter / 2.0).max(0.05);
    let leave = op.leave.max(0.0);
    let (slo, shi) = g.stock_xy.unwrap_or(([mlo[0], mlo[1]], [mhi[0], mhi[1]]));
    let top = g.stock_z.map_or(mhi[2], |z| z.1).max(mhi[2]);
    let step = if op.step_down > 1e-6 { op.step_down } else { (top - mlo[2]).max(0.1) };
    let lowest = if op.depth > 1e-6 { (top - op.depth).max(mlo[2]) } else { mlo[2] };
    if top - lowest < 1e-6 {
        p.note = Some("There is nothing above the model to rough away".into());
        return p;
    }
    if let Some(why) = levels_out_of_reason(top - lowest, step) {
        p.note = Some(why);
        return p;
    }
    // the map reaches a tool's width past the stock, so the tool can run off its edges
    let margin = (slo[0] - mlo[0]).abs().max((shi[0] - mhi[0]).abs()).max((slo[1] - mlo[1]).abs()).max((shi[1] - mhi[1]).abs()) + 2.0 * r + 1.0;
    let Some(hm) = mesh::HeightMap::new(model, 320, margin) else { return p };
    let (nx, ny, cell) = (hm.nx, hm.ny, hm.cell);
    let centre = |i: usize, j: usize| [hm.origin[0] + (i as f64 + 0.5) * cell, hm.origin[1] + (j as f64 + 0.5) * cell];
    // where the tool's centre may be at all: over the stock, or just off its edge
    let inside = bounded(op, g);
    let reach: Vec<bool> = (0..nx * ny)
        .map(|k| {
            let c = centre(k % nx, k / nx);
            c[0] >= slo[0] - r - cell && c[0] <= shi[0] + r + cell && c[1] >= slo[1] - r - cell && c[1] <= shi[1] + r + cell && inside(c[0], c[1])
        })
        .collect();
    let over = (op.diameter * op.step_over.clamp(0.05, 0.95)).max(cell);
    let every = ((over / cell).round() as usize).max(1);
    let keep_off = ((r + leave) / cell + 0.75) as f32; // in cells, with a little in hand for the grid
    let levels = (((top - lowest) / step - 1e-9).ceil() as usize).max(1);
    let rest = stock_left.is_some() || op.rest_tool > op.diameter + 1e-6;
    let holder = holder_floor(op, &hm);
    let mut held = false;
    let mut above = top;
    for n in 1..=levels {
        let z = (top - (top - lowest) * n as f64 / levels as f64).max(lowest);
        // the model, with what is to be left on it, where it stands above this level
        let solid: Vec<bool> = (0..nx * ny).map(|k| hm.covered(k % nx, k / nx) && hm.z[k] as f64 + leave > z + 1e-6).collect();
        let from_model = distances(&solid, nx, ny);
        let mut go: Vec<bool> = (0..nx * ny).map(|k| reach[k] && from_model[k] >= keep_off).collect();
        if let Some(h) = &holder {
            // not where the holder would touch the model at this depth
            for k in 0..nx * ny {
                if go[k] && h[k] as f64 > z + 1e-6 {
                    go[k] = false;
                    held = true;
                }
            }
        }
        // where the tool may be at all, before narrowing that to where it has work to do
        let free = if rest && (op.adaptive || op.trochoidal) { go.clone() } else { Vec::new() };
        if rest {
            let left: Vec<bool> = match stock_left {
                // as simulated: wherever the stock still stands above this level, off the model
                Some(st) => (0..nx * ny)
                    .map(|k| {
                        let c = centre(k % nx, k / nx);
                        !solid[k] && from_model[k] as f64 * cell > leave + cell && stock_at(st, c[0], c[1]) > z + 0.1
                    })
                    .collect(),
                None => {
                    // what the bigger tool cleared: everywhere within its radius of where its centre could go
                    let big = ((op.rest_tool / 2.0 + leave) / cell + 0.75) as f32;
                    let big_centres: Vec<bool> = (0..nx * ny).map(|k| reach[k] && from_model[k] >= big).collect();
                    let from_big = distances(&big_centres, nx, ny);
                    let cleared = (op.rest_tool / 2.0 / cell) as f32;
                    // material still standing that is not the model's own allowance
                    (0..nx * ny)
                        .map(|k| {
                            let c = centre(k % nx, k / nx);
                            let in_stock = c[0] >= slo[0] && c[0] <= shi[0] && c[1] >= slo[1] && c[1] <= shi[1];
                            in_stock && !solid[k] && from_model[k] as f64 * cell > leave + cell && from_big[k] > cleared + 1.0
                        })
                        .collect()
                }
            };
            if !left.iter().any(|v| *v) {
                above = z;
                continue;
            }
            // this tool is wanted only where it touches some of that
            let from_left = distances(&left, nx, ny);
            let touch = (r / cell) as f32;
            for k in 0..nx * ny {
                go[k] = go[k] && from_left[k] <= touch;
            }
        }
        if !go.iter().any(|v| *v) {
            above = z;
            continue;
        }
        // ---- passes side by side, joined end to end where the next is close by ------------
        let mut level: Vec<Vec<[f64; 3]>> = Vec::new();
        let mut current: Vec<[f64; 3]> = Vec::new();
        let mut forward = true;
        let mut j = (every / 2).min(ny.saturating_sub(1));
        if op.adaptive || op.trochoidal {
            // ---- or working in from the open ground round the stock, a stepover at a time ----
            let open: Vec<bool> = (0..nx * ny)
                .map(|k| {
                    if rest {
                        // rest roughing: in from the ground the bigger tool cleared, which is
                        // wherever the tool may be without touching what is left
                        let (i, j) = ((k % nx) as i32, (k / nx) as i32);
                        return go[k] && (-1..=1).any(|b| (-1..=1).any(|a| {
                            let (x, y) = (i + a, j + b);
                            x >= 0 && y >= 0 && x < nx as i32 && y < ny as i32 && free[y as usize * nx + x as usize] && !go[y as usize * nx + x as usize]
                        }));
                    }
                    let c = centre(k % nx, k / nx);
                    go[k] && (c[0] < slo[0] - r || c[0] > shi[0] + r || c[1] < slo[1] - r || c[1] > shi[1] + r)
                })
                .collect();
            // the circles may swing out over that cleared ground
            let roam = if rest { &free } else { &go };
            let grid = [hm.origin[0] + 0.5 * cell, hm.origin[1] + 0.5 * cell];
            let ramp = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
            let loops = op.trochoidal.then(|| ((0.4 * op.diameter).max(2.0 * cell), (op.diameter * op.step_over.clamp(0.02, 0.95)).max(0.02)));
            let apart = loops.map_or(over, |l| l.0);
            for area in clear_outwards(&go, &open, nx, ny, cell, grid, r, apart) {
                level.extend(clearing_paths(&area, roam, nx, ny, cell, grid, apart, above, z, ramp, &[], loops));
            }
            // (none of the straight passes below)
            j = ny;
        }
        while j < ny {
            // the stretches of this row the tool may run along
            let mut runs: Vec<(usize, usize)> = Vec::new();
            let mut i = 0;
            while i < nx {
                if go[j * nx + i] {
                    let start = i;
                    while i < nx && go[j * nx + i] {
                        i += 1;
                    }
                    runs.push((start, i - 1));
                } else {
                    i += 1;
                }
            }
            if !forward {
                runs.reverse();
            }
            for (a, b) in runs {
                let (from, to) = if forward { (centre(a, j), centre(b, j)) } else { (centre(b, j), centre(a, j)) };
                let near = current.last().is_some_and(|q| (q[0] - from[0]).hypot(q[1] - from[1]) <= over * 1.6 + cell);
                // only step across where the way is clear
                let clear = near && current.last().is_some_and(|q| {
                    let mid = [(q[0] + from[0]) / 2.0, (q[1] + from[1]) / 2.0];
                    let (ci, cj) = (((mid[0] - hm.origin[0]) / cell) as usize, ((mid[1] - hm.origin[1]) / cell) as usize);
                    ci < nx && cj < ny && from_model[cj * nx + ci] >= keep_off - 0.75
                });
                if !clear && !current.is_empty() {
                    level.push(std::mem::take(&mut current));
                }
                current.push([from[0], from[1], z]);
                if a != b {
                    current.push([to[0], to[1], z]);
                }
            }
            forward = !forward;
            j += every;
        }
        if !current.is_empty() {
            level.push(current);
        }
        // ---- then once along the model's shape at this level --------------------------------
        let field = Field { origin: [hm.origin[0] + 0.5 * cell, hm.origin[1] + 0.5 * cell], cell, nx, ny, d: from_model.iter().map(|d| (keep_off - *d) * cell as f32).collect() };
        for c in field.contours(0.0) {
            // only where the tool is wanted and may be
            let mut piece: Vec<[f64; 3]> = Vec::new();
            let n_pts = c.pts.len();
            for (k, q) in c.pts.iter().chain(c.closed.then_some(&c.pts[0])).enumerate() {
                let (ci, cj) = (((q[0] - hm.origin[0]) / cell) as usize, ((q[1] - hm.origin[1]) / cell) as usize);
                let wanted = ci < nx && cj < ny && reach[cj * nx + ci] && (!rest || go[cj * nx + ci] || (0..9).any(|o| {
                    let (a, b) = ((ci + o % 3).saturating_sub(1), (cj + o / 3).saturating_sub(1));
                    a < nx && b < ny && go[b * nx + a]
                }));
                if wanted {
                    piece.push([q[0], q[1], z]);
                } else if piece.len() > 1 {
                    level.push(std::mem::take(&mut piece));
                } else {
                    piece.clear();
                }
                let _ = (k, n_pts);
            }
            if piece.len() > 1 {
                level.push(piece);
            }
        }
        // ---- getting down to the level: from off the stock where it can, else down a ramp ----
        let pieces = level.len();
        for (n, mut path) in level.clone().into_iter().enumerate() {
            // on to the next piece of this level just above the level before, where every
            // spot on the way there is one this level may cut: all of that was cleared a level up
            let hop = (n + 1 < pieces && !rest).then(|| {
                let (a, b) = (*path.last().unwrap(), level[n + 1][0]);
                let steps = (((b[0] - a[0]).hypot(b[1] - a[1]) / cell).ceil() as usize).max(1);
                (0..=steps).all(|s| {
                    let t = s as f64 / steps as f64;
                    let (ci, cj) = (((a[0] + (b[0] - a[0]) * t - hm.origin[0]) / cell) as usize, ((a[1] + (b[1] - a[1]) * t - hm.origin[1]) / cell) as usize);
                    ci < nx && cj < ny && go[cj * nx + ci]
                })
            });
            p.hops.push(if hop == Some(true) { Some(above + 1.0) } else { None });
            let start = path[0];
            let off_stock = start[0] < slo[0] - r * 0.5 || start[0] > shi[0] + r * 0.5 || start[1] < slo[1] - r * 0.5 || start[1] > shi[1] + r * 0.5;
            if !off_stock && path.len() > 1 && above > z + 1e-6 {
                let next = path[1];
                let run = (next[0] - start[0]).hypot(next[1] - start[1]);
                // about four degrees, back to the start, then on
                let length = run.min((above - z) * 14.0);
                if length > r {
                    let f = length / run;
                    let foot = [start[0] + (next[0] - start[0]) * f, start[1] + (next[1] - start[1]) * f, z];
                    path.splice(0..1, [[start[0], start[1], above], foot, [start[0], start[1], z]]);
                }
            }
            p.paths3.push(path);
        }
        above = z;
    }
    p.depths = vec![0.0];
    if held {
        p.warnings.push("The holder would touch the model in places: those are left uncut. A tool that sticks out further would reach".into());
    }
    if p.paths3.is_empty() {
        p.note = Some(if rest { "The tool before left nothing this tool can reach".into() } else { "The tool cannot reach anything to rough away".into() });
    }
    p
}

/// The height of the stock as cut so far over a point; its underside where there is none.
fn stock_at(st: &crate::stock::Stock, x: f64, y: f64) -> f64 {
    let (i, j) = (((x - st.origin[0]) / st.cell).floor(), ((y - st.origin[1]) / st.cell).floor());
    if i < 0.0 || j < 0.0 || i as usize >= st.nx || j as usize >= st.ny {
        return st.bottom;
    }
    st.height(i as usize, j as usize) as f64
}

/// The turn that stands the tool's direction (A, then C, degrees) upright:
/// rows are the tool frame's X, Y, Z in terms of the part's. Its transpose
/// carries the tool's frame back onto the part.
fn tool_frame(a: f64, c: f64) -> [[f64; 3]; 3] {
    let (sa, ca) = a.to_radians().sin_cos();
    let (sc, cc) = c.to_radians().sin_cos();
    // part = Rz(c) Rx(a) tool, so tool = Rx(-a) Rz(-c) part
    [[cc, sc, 0.0], [-ca * sc, ca * cc, sa], [sa * sc, -sa * cc, ca]]
}

/// A point in the tool's frame, on the part.
pub fn onto_part(a: f64, c: f64, p: [f64; 3]) -> [f64; 3] {
    let r = tool_frame(a, c);
    [0, 1, 2].map(|k| r[0][k] * p[0] + r[1][k] * p[1] + r[2][k] * p[2])
}

/// The part's 3D geometry as the tool sees it when it comes from the
/// direction (A, C): the model and the stock turned so that direction is up.
fn turned(job: &Job, a: f64, c: f64) -> Option<Geometry> {
    let model = job.geometry.model.as_ref()?;
    let r = tool_frame(a, c);
    let mut g = Geometry { model: Some(model.transformed(r, [0.0; 3])), ..Default::default() };
    if let Some((lo, hi)) = job.stock_box {
        let (mut a_, mut b_) = ([f64::MAX; 3], [f64::MIN; 3]);
        for k in 0..8 {
            let p = [if k & 1 == 0 { lo[0] } else { hi[0] }, if k & 2 == 0 { lo[1] } else { hi[1] }, if k & 4 == 0 { lo[2] } else { hi[2] }];
            for q in 0..3 {
                let v = r[q][0] * p[0] + r[q][1] * p[1] + r[q][2] * p[2];
                a_[q] = a_[q].min(v);
                b_[q] = b_[q].max(v);
            }
        }
        g.stock_xy = Some(([a_[0], a_[1]], [b_[0], b_[1]]));
        g.stock_z = Some((a_[2], b_[2]));
    }
    Some(g)
}

/// How far the stock (or failing that the model) reaches from the X axis:
/// the room a part needs to turn in.
fn swing(job: &Job) -> f64 {
    let corners = |lo: [f64; 3], hi: [f64; 3]| [lo[1], hi[1]].iter().flat_map(|y| [lo[2], hi[2]].map(|z| y.hypot(z))).fold(0.0, f64::max);
    job.stock_box.map(|(lo, hi)| corners(lo, hi)).or_else(|| job.geometry.model.as_ref().and_then(|m| m.bounds()).map(|(lo, hi)| corners(lo, hi))).unwrap_or(0.0)
}

/// A 4-axis toolpath: the part turns about X while the tool, pointing at
/// that axis, follows the model in and out. Either in rings round the part,
/// one after another along it, or in lines along it, one after another round it.
fn plan_rotary(op: &Op, job: &Job) -> Plan {
    let mut p = Plan::default();
    let Some(model) = &job.geometry.model else {
        p.note = Some("Rotary needs a 3D model: import a STEP, STL or OBJ file".into());
        return p;
    };
    if job.rotary == RotaryAxes::None {
        p.note = Some("Rotary needs a machine with rotary axes: choose them under Machine".into());
        return p;
    }
    let Some((lo, hi)) = model.bounds() else { return p };
    let tool = op.cutter();
    let r = tool.radius;
    let reach = swing(job).max(1.0);
    let over = (op.diameter * op.step_over.clamp(0.02, 1.0)).max(0.05);
    let leave = op.leave.max(0.0);
    let core = op.depth.max(0.0);
    // along the axis: every `over` for rings, finely for lines
    let cell = ((hi[0] - lo[0] + 2.0 * r) / 400.0).max(0.1);
    // (trochoidal: finely both ways, for the circles to be read from)
    let x_step = if op.along_axis || op.trochoidal { cell } else { over };
    let nxs = (((hi[0] - lo[0] + 2.0 * r) / x_step).ceil() as usize).max(1);
    let xs: Vec<f64> = (0..=nxs).map(|k| (lo[0] - r + k as f64 * x_step).min(hi[0] + r)).collect();
    // round the axis: every `over` of arc at the outside for lines, about half a millimetre for rings
    let arc = if op.along_axis && !op.trochoidal { over } else { 0.5 };
    let turns = ((std::f64::consts::TAU * reach / arc).ceil() as usize).clamp(24, 720);
    // ---- how far out the tool's tip sits at each station, at each angle -------------------
    let (strip_nx, strip_ny) = (((hi[0] - lo[0] + 2.0 * r) / cell).ceil() as usize + 3, ((2.0 * r) / cell).ceil() as usize + 5);
    let origin = [lo[0] - r - cell, -(strip_ny as f64) * cell / 2.0];
    let mut radius = vec![vec![0.0f64; xs.len()]; turns];
    for (t, row) in radius.iter_mut().enumerate() {
        let a = t as f64 * 360.0 / turns as f64;
        // the part as the tool sees it at this angle, and the strip of it under the tool
        let seen = model.transformed(tool_frame(a, 0.0), [0.0; 3]);
        let strip = mesh::HeightMap::on_grid(&seen, origin, cell, strip_nx, strip_ny);
        for (k, x) in xs.iter().enumerate() {
            // where nothing is under the tool it goes down to the core, not through the axis
            let any = strip.z.iter().any(|v| *v > f32::NEG_INFINITY);
            let touch = if any { strip.drop_cutter(*x, 0.0, &tool) } else { core };
            row[k] = (touch + leave).max(core);
        }
    }
    let angle = |t: usize| t as f64 * 360.0 / turns as f64;
    if op.trochoidal {
        // ---- each pass as circles stepping along it, on the surface unrolled: every cut a thin
        // crescent, where the first straight pass would be a slot ------------------------------
        use std::f64::consts::{PI, TAU};
        // where the tool's tip sits at any place along the axis and any angle, read between stations
        let tip = |x: f64, a: f64| -> f64 {
            let fx = ((x - xs[0]) / x_step).clamp(0.0, (xs.len() - 1) as f64);
            let k = (fx.floor() as usize).min(xs.len().saturating_sub(2));
            let u = if xs.len() > 1 { ((x - xs[k]) / (xs[k + 1] - xs[k]).max(1e-9)).clamp(0.0, 1.0) } else { 0.0 };
            let ft = a.rem_euclid(360.0) / 360.0 * turns as f64;
            let t = (ft.floor() as usize).min(turns - 1);
            let v = ft - t as f64;
            let at = |t: usize, k: usize| radius[t % turns][k.min(xs.len() - 1)];
            (at(t, k) * (1.0 - u) + at(t, k + 1) * u) * (1.0 - v) + (at(t + 1, k) * (1.0 - u) + at(t + 1, k + 1) * u) * v
        };
        let round = 0.4 * op.diameter.max(0.1);
        let (x0, x1) = (xs[0], xs[xs.len() - 1]);
        // a circle about a place on the surface, begun at its back; `heading` is 0 along the axis, a quarter turn round it
        let circle = |out: &mut Vec<[f64; 5]>, x: f64, a: f64, heading: f64| {
            let r0 = tip(x, a).max(2.0 * round);
            for n in 0..=12 {
                let t = heading + PI + TAU * n as f64 / 12.0;
                let (px, pa) = ((x + round * t.cos()).clamp(x0, x1), a + (round * t.sin() / r0).to_degrees());
                out.push([px, 0.0, tip(px, pa), pa, 0.0]);
            }
        };
        if op.along_axis {
            // lines a circle's width apart round the outside
            let lanes = ((TAU * reach / (2.0 * round)).ceil() as usize).max(1);
            let count = (((x1 - x0) / over).ceil() as usize).max(1);
            for i in 0..lanes {
                let a = 360.0 * i as f64 / lanes as f64;
                let mut line = Vec::with_capacity((count + 1) * 13);
                for k in 0..=count {
                    // to and fro, so the tool does not travel back in the air
                    let k = if i % 2 == 0 { k } else { count - k };
                    circle(&mut line, x0 + (x1 - x0) * k as f64 / count as f64, a, if i % 2 == 0 { 0.0 } else { PI });
                }
                p.paths5.push(line);
            }
        } else {
            // rings a circle's width apart along the axis
            let lanes = (((x1 - x0) / (2.0 * round)).ceil() as usize).max(1);
            for i in 0..=lanes {
                let x = x0 + (x1 - x0) * i as f64 / lanes as f64;
                let mut ring = Vec::new();
                // one way round, and back the other way at the next ring so the axis does not wind up
                let (mut a, way) = if i % 2 == 0 { (0.0, 1.0) } else { (360.0, -1.0) };
                while (0.0..=360.0).contains(&a) {
                    circle(&mut ring, x, a, way * PI / 2.0);
                    a += way * (over / tip(x, a).max(2.0 * round)).to_degrees().max(0.05);
                }
                p.paths5.push(ring);
            }
        }
    } else if op.along_axis {
        for t in 0..turns {
            let mut line: Vec<[f64; 5]> = xs.iter().enumerate().map(|(k, x)| [*x, 0.0, radius[t][k], angle(t), 0.0]).collect();
            // thin out the straight stretches
            let thin = simplify3(&line.iter().map(|q| [q[0], q[1], q[2]]).collect::<Vec<_>>(), 0.01);
            line = thin.into_iter().map(|q| [q[0], q[1], q[2], angle(t), 0.0]).collect();
            if t % 2 == 1 {
                line.reverse();
            }
            p.paths5.push(line);
        }
    } else {
        for (k, x) in xs.iter().enumerate() {
            // once round, and back the other way at the next station so the axis does not wind up
            let mut ring: Vec<[f64; 5]> = (0..=turns).map(|t| [*x, 0.0, radius[t % turns][k], t as f64 * 360.0 / turns as f64, 0.0]).collect();
            if k % 2 == 1 {
                ring.reverse();
            }
            p.paths5.push(ring);
        }
    }
    p.retract5 = reach + job.retract.max(0.5);
    p.clear5 = reach + job.clearance.max(1.0);
    p.depths = vec![0.0];
    p
}

/// Plan a toolpath for a job, turning the part for it when the toolpath
/// comes from a direction other than straight down.
pub fn plan_oriented(op: &Op, job: &Job, left: Option<&crate::stock::Stock>) -> Plan {
    if op.kind == OpKind::Rotary {
        return plan_rotary(op, job);
    }
    if op.wrap > 1e-6 && job.rotary != RotaryAxes::None && matches!(op.kind, OpKind::Contour | OpKind::Pocket | OpKind::Drill) {
        // ---- a flat toolpath wrapped round a cylinder: Y becomes the angle it has turned to,
        // and depth is measured in from its surface. Holes become holes pointing at the axis --
        let flat = plan_with(op, &job.geometry, None);
        if flat.note.is_some() {
            return flat;
        }
        let round = op.wrap / 2.0;
        let top3 = job.geometry.stock_z.map_or(0.0, |z| z.1);
        let onto = |q: [f64; 3], top: f64| [q[0], 0.0, round + q[2] - top, q[1] / (std::f64::consts::PI * op.wrap) * 360.0, 0.0];
        let mut p = Plan { depths: flat.depths.clone(), warnings: flat.warnings.clone(), ..Default::default() };
        for depth in &flat.depths {
            for path in &flat.paths {
                let mut line: Vec<[f64; 5]> = path.pts.iter().map(|q| onto([q[0], q[1], job.top - depth], job.top)).collect();
                if path.closed && !line.is_empty() {
                    line.push(line[0]);
                }
                p.paths5.push(line);
            }
        }
        p.paths5.extend(flat.paths3.iter().map(|path| path.iter().map(|q| onto(*q, top3)).collect()));
        let depth = flat.depths.first().copied().unwrap_or(0.0);
        p.paths5.extend(flat.holes.iter().map(|h| vec![onto([h[0], h[1], job.top + job.retract.max(0.5)], job.top), onto([h[0], h[1], job.top - depth], job.top)]));
        if !flat.leads.iter().all(|l| l.is_none()) {
            p.warnings.push("Lead arcs are left out of a wrapped toolpath".into());
        }
        p.retract5 = round + job.retract.max(0.5);
        p.clear5 = round + job.clearance.max(1.0);
        return p;
    }
    let (a, c) = (op.tilt_a, if job.rotary == RotaryAxes::Five { op.turn_c } else { 0.0 });
    let tilted = op.kind.is_3d() && job.rotary != RotaryAxes::None && (a.abs() > 1e-9 || c.abs() > 1e-9);
    if tilted {
        // ---- from another side: plan it with the part turned, upright in the tool's frame ----
        let Some(g) = turned(job, a, c) else {
            return Plan { note: Some("A tilted toolpath needs a 3D model".into()), ..Default::default() };
        };
        let mut p = plan_with(op, &g, None);
        let top = g.stock_z.map_or_else(|| g.model.as_ref().and_then(|m| m.bounds()).map_or(0.0, |b| b.1[2]), |z| z.1);
        p.retract5 = top + job.retract.max(0.5);
        p.clear5 = top + job.clearance.max(1.0);
        p.paths5 = std::mem::take(&mut p.paths3).into_iter().map(|path| path.into_iter().map(|q| [q[0], q[1], q[2], a, c]).collect()).collect();
        p.hops.clear();
        if !op.chains.is_empty() {
            p.warnings.push("Boundaries are not used on a tilted toolpath: the whole model is cut from that side".into());
        }
        return p;
    }
    // (a wall that leans, cut with the side of the tool, has its leads left out below: it begins where it always did)
    let swarf = op.kind == OpKind::Contour && op.draft > 0.01 && job.rotary == RotaryAxes::Five && op.side != Side::On && op.chamfer <= 1e-6;
    let open = if swarf { None } else { Open::of(job, op) };
    let mut p = plan_for(op, &job.geometry, left, open.as_ref());
    // ---- swarf cutting: a wall that leans, cut with the side of a tool leaned to match ------
    if op.kind == OpKind::Contour && op.draft > 0.01 && job.rotary == RotaryAxes::Five && op.side != Side::On && op.chamfer <= 1e-6 && !p.paths.is_empty() {
        let lean = op.draft.clamp(0.0, 45.0).to_radians();
        let r = (op.diameter / 2.0).max(0.01);
        let mut turned_to = 0.0f64;
        let mut out: Vec<Vec<[f64; 5]>> = Vec::new();
        for depth in &p.depths {
            // the lower corner of the tool on the wall's foot, at the depth asked for
            let z = job.top - depth + r * lean.sin();
            for path in &p.paths {
                let mut line = path.pts.clone();
                if path.closed && !line.is_empty() {
                    line.push(line[0]);
                }
                let mut piece = Vec::with_capacity(line.len() * 2);
                for w in line.windows(2) {
                    let (dx, dy) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
                    let len = dx.hypot(dy);
                    if len < 1e-9 {
                        continue;
                    }
                    // the part is on the right of the path, either way round: the tool's top leans towards it
                    let into = [dy / len, -dx / len];
                    let d = [into[0] * lean.sin(), into[1] * lean.sin()];
                    let c = d[0].atan2(-d[1]).to_degrees();
                    turned_to = c + ((turned_to - c) / 360.0).round() * 360.0;
                    // each straight stretch at its own lean from end to end; at a corner the tool swings round
                    for q in [w[0], w[1]] {
                        piece.push([q[0] + into[0] * r * (1.0 - lean.cos()), q[1] + into[1] * r * (1.0 - lean.cos()), z, lean.to_degrees(), turned_to]);
                    }
                }
                if piece.len() > 1 {
                    out.push(piece);
                }
            }
        }
        p.paths5 = out;
        p.paths.clear();
        p.leads.clear();
        p.on_part = true;
        p.retract5 = job.top + job.retract.max(0.5);
        p.clear5 = job.top + job.clearance.max(1.0);
        return p;
    }
    // ---- 5-axis surface finishing: lean a ball tool towards square to the surface -----------
    if op.kind == OpKind::Surface && job.rotary == RotaryAxes::Five && op.lean > 0.01 && op.tool_kind.like() == ToolKind::Ball && op.taper <= 0.0 && !p.paths3.is_empty() {
        if let Some(model) = &job.geometry.model {
            let r = (op.diameter / 2.0).max(0.05);
            if let Some(hm) = mesh::HeightMap::new(model, 300, r + 1.0) {
                // the lie of the surface, evened out over the width of the tool so the tool does not twitch
                let (nx, ny, cell) = (hm.nx, hm.ny, hm.cell);
                let k = ((r / cell).round() as usize).max(1);
                let h = |i: usize, j: usize| hm.height(i.min(nx - 1), j.min(ny - 1)) as f64;
                let normal = |x: f64, y: f64| -> [f64; 3] {
                    let (i, j) = ((((x - hm.origin[0]) / cell).floor().max(0.0) as usize).min(nx - 1), (((y - hm.origin[1]) / cell).floor().max(0.0) as usize).min(ny - 1));
                    let gx = (h(i + k, j) - h(i.saturating_sub(k), j)) / (2.0 * k as f64 * cell);
                    let gy = (h(i, j + k) - h(i, j.saturating_sub(k))) / (2.0 * k as f64 * cell);
                    let len = (gx * gx + gy * gy + 1.0).sqrt();
                    [-gx / len, -gy / len, 1.0 / len]
                };
                let limit = op.lean.min(60.0).to_radians();
                let mut turned_to = 0.0f64;
                let mut out: Vec<Vec<[f64; 5]>> = Vec::new();
                for path in &p.paths3 {
                    let mut piece = Vec::with_capacity(path.len());
                    for q in path {
                        // the ball's centre stays where the upright tool put it, so the cut is the same
                        // whichever way the tool leans: only its tip, and what is above the ball, move
                        let centre = [q[0], q[1], q[2] + r];
                        let n = normal(q[0], q[1]);
                        let off = n[2].clamp(-1.0, 1.0).acos();
                        let lean = off.min(limit);
                        let flat = n[0].hypot(n[1]);
                        let d = if flat < 1e-9 || lean < 1e-6 { [0.0, 0.0, 1.0] } else { [n[0] / flat * lean.sin(), n[1] / flat * lean.sin(), lean.cos()] };
                        // the direction (sin A sin C, -sin A cos C, cos A): where the tool is upright C can be anything, so it stays put
                        if lean > 1e-4 {
                            let c = d[0].atan2(-d[1]).to_degrees();
                            turned_to = c + ((turned_to - c) / 360.0).round() * 360.0;
                        }
                        piece.push([centre[0] - r * d[0], centre[1] - r * d[1], centre[2] - r * d[2], lean.to_degrees(), turned_to]);
                    }
                    out.push(piece);
                }
                p.paths5 = out;
                p.paths3.clear();
                p.hops.clear();
                p.on_part = true;
                let top = job.top;
                p.retract5 = top + job.retract.max(0.5);
                p.clear5 = top + job.clearance.max(1.0);
            }
        }
    }
    // ---- 5-axis roughing: the tool leans away from the walls it works beside --------------------
    if op.kind == OpKind::Rough && job.rotary == RotaryAxes::Five && op.lean > 0.01 && op.taper <= 0.0 && op.tilt_a.abs() < 1e-9 && !p.paths3.is_empty() {
        if let Some(leant) = job.geometry.model.as_ref().and_then(|m| lean_from_walls(op, m, &p.paths3)) {
            p.paths5 = leant;
            p.paths3.clear();
            p.hops.clear();
            p.leads.clear();
            p.on_part = true;
            p.retract5 = job.top + job.retract.max(0.5);
            p.clear5 = job.top + job.clearance.max(1.0);
        }
    }
    p
}

/// Roughing passes with the tool leant away from whatever of the model stands higher than
/// its tip close by: beside a tall wall the top of the tool, and its holder, swing out
/// over the open side, so a shorter tool reaches the bottom. Where walls stand all round,
/// as in a slot, they pull against each other and the tool stays upright. A ball tool
/// turns about the middle of its ball, so what it cuts does not change; any other is
/// lifted by what its lower edge would otherwise dip, so it never cuts deeper than the
/// upright pass would have, and leaves a little more.
fn lean_from_walls(op: &Op, model: &mesh::Mesh, paths: &[Vec<[f64; 3]>]) -> Option<Vec<Vec<[f64; 5]>>> {
    let r = (op.diameter / 2.0).max(0.05);
    // how far round the tool a wall counts: as far as the holder reaches, or three tool radii
    let reach = (op.holder_dia / 2.0 + 2.0).max(3.0 * r);
    let hm = mesh::HeightMap::new(model, 300, reach + 1.0)?;
    let (nx, ny, cell) = (hm.nx, hm.ny, hm.cell);
    let high = |x: f64, y: f64| -> f64 {
        let (i, j) = (((x - hm.origin[0]) / cell).floor(), ((y - hm.origin[1]) / cell).floor());
        if i < 0.0 || j < 0.0 || i >= nx as f64 || j >= ny as f64 {
            return hm.floor as f64;
        }
        hm.height(i as usize, j as usize) as f64
    };
    let limit = op.lean.min(45.0).to_radians();
    let ball = op.tool_kind.like() == ToolKind::Ball;
    let rings = ((reach - r) / (2.0 * cell).max(1.0)).ceil().max(1.0) as usize;
    let mut turned_to = 0.0f64;
    let mut out = Vec::with_capacity(paths.len());
    for path in paths {
        // which way to lean at each place, and how hard: away from the higher ground about it
        let mut pull: Vec<[f64; 2]> = path
            .iter()
            .map(|q| {
                let mut sum = [0.0f64; 2];
                for k in 0..16 {
                    let a = std::f64::consts::TAU * k as f64 / 16.0;
                    for ring in 1..=rings {
                        let d = r + (reach - r) * ring as f64 / rings as f64;
                        // a wall counts once it stands a tool's radius above the tip, and for more the nearer it is
                        if high(q[0] + d * a.cos(), q[1] + d * a.sin()) > q[2] + r {
                            sum = [sum[0] - a.cos() * (reach / d), sum[1] - a.sin() * (reach / d)];
                            break;
                        }
                    }
                }
                // walls on a quarter of the way round or more pull as hard as any can
                let full = 4.0;
                [(sum[0] / full).clamp(-1.0, 1.0), (sum[1] / full).clamp(-1.0, 1.0)]
            })
            .collect();
        // evened out along the pass, so the tool swings over instead of twitching
        for _ in 0..3 {
            let was = pull.clone();
            for i in 0..pull.len() {
                let (a, b) = (was[i.saturating_sub(1)], was[(i + 1).min(was.len() - 1)]);
                pull[i] = [(a[0] + 2.0 * was[i][0] + b[0]) / 4.0, (a[1] + 2.0 * was[i][1] + b[1]) / 4.0];
            }
        }
        let mut piece = Vec::with_capacity(path.len());
        for (q, v) in path.iter().zip(&pull) {
            let pulled = v[0].hypot(v[1]);
            let lean = limit * pulled.min(1.0);
            let d = if lean < 1e-4 { [0.0, 0.0, 1.0] } else { [v[0] / pulled * lean.sin(), v[1] / pulled * lean.sin(), lean.cos()] };
            if lean > 1e-4 {
                let c = d[0].atan2(-d[1]).to_degrees();
                turned_to = c + ((turned_to - c) / 360.0).round() * 360.0;
            }
            let tip = if ball {
                // about the middle of the ball
                let centre = [q[0], q[1], q[2] + r];
                [centre[0] - r * d[0], centre[1] - r * d[1], centre[2] - r * d[2]]
            } else {
                // about the middle of its end, lifted so that its lower edge comes no deeper than the pass
                [q[0], q[1], q[2] + r * lean.sin()]
            };
            piece.push([tip[0], tip[1], tip[2], lean.to_degrees(), turned_to]);
        }
        out.push(piece);
    }
    Some(out)
}

pub fn plan(op: &Op, g: &Geometry) -> Plan {
    plan_with(op, g, None)
}

/// Plan a toolpath. `left` is the stock as the toolpaths before this one
/// leave it, for one that is to cut only what is left.
/// Dog-bone corners: a round tool cannot cut a sharp inside corner, so at each one the
/// nearest pass steps into the corner until the edge of the tool reaches the corner's
/// point, and back. A square-cornered piece then fits right into it: for joints in sheet.
fn add_dogbones(p: &mut Plan, op: &Op, g: &Geometry) {
    let r = (op.diameter / 2.0).max(0.01);
    let leave = op.leave.max(0.0);
    let picked = if op.chains.is_empty() { auto_chains(op, g) } else { op.chains.clone() };
    // (which path, after which of its points, the points to put in)
    let mut puts: Vec<(usize, usize, [[f64; 2]; 3])> = Vec::new();
    for c in picked.iter().filter_map(|i| g.chains.get(*i)).filter(|c| c.closed && c.pts.len() >= 3) {
        let n = c.pts.len();
        for k in 0..n {
            let (a, v, b) = (c.pts[(k + n - 1) % n], c.pts[k], c.pts[(k + 1) % n]);
            let (d1, d2) = ([v[0] - a[0], v[1] - a[1]], [b[0] - v[0], b[1] - v[1]]);
            let (l1, l2) = (d1[0].hypot(d1[1]), d2[0].hypot(d2[1]));
            if l1 < 1e-9 || l2 < 1e-9 || ((d1[0] * d2[1] - d1[1] * d2[0]).atan2(d1[0] * d2[0] + d1[1] * d2[1])).abs() < 30f64.to_radians() {
                continue;
            }
            // the place on any pass nearest this corner
            let mut best: Option<(f64, usize, usize, [f64; 2])> = None;
            for (pi, path) in p.paths.iter().enumerate() {
                let m = path.pts.len();
                let last = if path.closed { m } else { m.saturating_sub(1) };
                for s in 0..last {
                    let (u, w) = (path.pts[s], path.pts[(s + 1) % m]);
                    let d = [w[0] - u[0], w[1] - u[1]];
                    let t = (((v[0] - u[0]) * d[0] + (v[1] - u[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
                    let q = [u[0] + d[0] * t, u[1] + d[1] * t];
                    let far = (q[0] - v[0]).hypot(q[1] - v[1]);
                    if best.is_none_or(|b| far < b.0) {
                        best = Some((far, pi, s, q));
                    }
                }
            }
            // an inside corner: the tool, which goes round an outside one at its own radius, is further off than that here
            if let Some((far, pi, s, q)) = best {
                if far > (r + leave) * 1.05 && far < (r + leave) * 4.0 {
                    let reach = [v[0] + (q[0] - v[0]) / far * r, v[1] + (q[1] - v[1]) / far * r];
                    puts.push((pi, s, [q, reach, q]));
                }
            }
        }
    }
    // from the far end of each path back, so the places counted stay right
    puts.sort_by(|a, b| (b.0, b.1).cmp(&(a.0, a.1)));
    let made = puts.len();
    for (pi, s, pts) in puts {
        let at = s + 1;
        for (k, q) in pts.into_iter().enumerate() {
            p.paths[pi].pts.insert(at + k, q);
        }
    }
    if made > 0 && op.comp != CutComp::Computed && op.kind == OpKind::Contour && op.side != Side::On {
        p.warnings.push("Dog-bone corners need the tool's radius allowed for in the program: with the control's compensation (G41) it will not follow them".into());
    }
}

pub fn plan_with(op: &Op, g: &Geometry, left: Option<&crate::stock::Stock>) -> Plan {
    plan_for(op, g, left, None)
}

/// Plan a toolpath for a job that knows where a tool may come down beside its stock (`open`): a contour
/// round the outside of a part then begins where its lead-in comes down in the open, if there is such a
/// place and it would not have begun there anyway.
pub fn plan_for(op: &Op, g: &Geometry, left: Option<&crate::stock::Stock>, open: Option<&Open>) -> Plan {
    let p = plan_whole(op, g, left, open);
    let moves = moves_in(&p);
    if p.note.is_none() && moves > if op.kind.is_3d() { MOST_MOVES } else { MOST_FLAT } {
        return too_many(moves, if op.kind.is_3d() { "Step over, and Step down where it has one" } else { "Depth, Step down and Stepover" });
    }
    p
}

/// The most moves one toolpath may come to. More than this is a slip of the finger (a pattern of thousands of
/// copies, a step of next to nothing): its program would be millions of lines, and working it out, checking it
/// and drawing it would take all the memory the computer has.
pub const MOST_MOVES: usize = 2_000_000;

/// The most for a flat toolpath, which goes over the same paths at every depth: a pocket or a face of more
/// moves than this is hundreds of levels of hundreds of passes, which no pocket is.
pub const MOST_FLAT: usize = 600_000;

/// The most moves a toolpath repeated in a pattern may come to, all its copies together: enough for a sheet
/// of hundreds of parts, and far short of what Repeat and Round a point can be set to between them.
pub const MOST_COPIED: usize = 400_000;

/// A 3D toolpath stepping down a model in so many levels that working it out would take hours: a model scaled
/// up a thousand times, or a step of next to nothing. Turned away with the reason, as a flat toolpath is.
fn levels_out_of_reason(height: f64, step: f64) -> Option<String> {
    let levels = (height / step.max(1e-9) - 1e-9).ceil();
    (!levels.is_finite() || levels > 2000.0).then(|| format!("{:.0} levels to get {} mm down at {} mm a level is out of all reason: check Step down, and the size of the model", levels, num(height.round()).trim_end_matches('.'), num(step).trim_end_matches('.')))
}

/// The same for the passes of a 3D toolpath across its model.
fn passes_out_of_reason(across: f64, over: f64) -> Option<String> {
    let passes = (across / over.max(1e-9)).ceil();
    (!passes.is_finite() || passes > 10_000.0).then(|| format!("{:.0} passes to cross a model {} mm wide, {} mm apart, is out of all reason: check Step over and Diameter, and the size of the model", passes, num(across.round()).trim_end_matches('.'), num(over).trim_end_matches('.')))
}

/// How many moves a plan comes to: every flat path at every depth, and every point of the others.
fn moves_in(p: &Plan) -> usize {
    let flat: usize = p.paths.iter().map(|c| c.pts.len()).sum();
    flat.saturating_mul(p.depths.len().max(1)) + p.paths3.iter().map(|c| c.len()).sum::<usize>() + p.paths5.iter().map(|c| c.len()).sum::<usize>() + p.holes.len()
}

/// A toolpath turned away for being more moves than any toolpath is, with the settings to look at.
fn too_many(moves: usize, check: &str) -> Plan {
    let about = if moves >= 1_000_000 { format!("{:.1} million", moves as f64 / 1.0e6) } else { format!("{} thousand", moves / 1000) };
    Plan { note: Some(format!("About {about} moves in one toolpath is out of all reason: check {check}")), ..Default::default() }
}

fn plan_whole(op: &Op, g: &Geometry, left: Option<&crate::stock::Stock>, open: Option<&Open>) -> Plan {
    let mut p = plan_single(op, g, left, open);
    if op.kind.is_3d() || p.note.is_some() {
        return p;
    }
    if op.dogbone && matches!(op.kind, OpKind::Contour | OpKind::Pocket) {
        add_dogbones(&mut p, op, g);
    }
    // ---- a 2D toolpath as its mirror image: a left-hand part from a right-hand drawing ----------
    if op.mirror == 1 || op.mirror == 2 {
        let over = |q: [f64; 2]| if op.mirror == 1 { [2.0 * op.mirror_at - q[0], q[1]] } else { [q[0], 2.0 * op.mirror_at - q[1]] };
        // A mirror image goes the other way round, which would turn climb milling into
        // conventional: so each path is also run backwards, from the same starting place.
        let paths: Vec<Path2> = p
            .paths
            .iter()
            .map(|c| {
                let mut pts: Vec<[f64; 2]> = c.pts.iter().map(|q| over(*q)).collect();
                if c.closed && pts.len() > 1 {
                    pts[1..].reverse();
                }
                Path2 { pts, closed: c.closed }
            })
            .collect();
        // (the way on becomes the way off and the other way about, for the same reason)
        let leads: Vec<Option<Lead>> = p.leads.iter().map(|l| l.map(|l| Lead { from: over(l.to), centre: over(l.centre), to: over(l.from) })).collect();
        let comp: Vec<Option<([f64; 2], [f64; 2])>> = p.comp_leads.iter().map(|l| l.map(|l| (over(l.1), over(l.0)))).collect();
        let mut other_way = false;
        let paths3: Vec<Vec<[f64; 3]>> = p
            .paths3
            .iter()
            .map(|c| {
                let mut pts: Vec<[f64; 3]> = c.iter().map(|q| { let m = over([q[0], q[1]]); [m[0], m[1], q[2]] }).collect();
                // one that begins and ends at the same height can be run backwards; one that goes
                // down a spiral or a ramp first cannot, and is cut the other way round
                if pts.first().zip(pts.last()).is_some_and(|(a, b)| (a[2] - b[2]).abs() < 1e-9) {
                    pts.reverse();
                } else {
                    other_way = true;
                }
                pts
            })
            .collect();
        let holes: Vec<[f64; 2]> = p.holes.iter().map(|h| over(*h)).collect();
        if other_way {
            p.warnings.push("The mirror image of a path that spirals or ramps down is cut the other way round: conventional milling where the original climb mills".into());
        }
        if op.mirror_keep {
            p.paths.extend(paths);
            p.leads.extend(leads);
            p.comp_leads.extend(comp);
            let hops = p.hops.clone();
            p.hops.extend(hops);
            p.paths3.extend(paths3);
            p.holes.extend(holes);
        } else {
            (p.paths, p.leads, p.comp_leads, p.paths3, p.holes) = (paths, leads, comp, paths3, holes);
        }
    }
    // ---- a 2D toolpath repeated: in rows and columns, and round a point ----------------------
    let (nx, ny, round) = (op.rep_x.clamp(1, 200), op.rep_y.clamp(1, 200), op.rep_round.clamp(1, 360));
    if nx * ny * round == 1 {
        return p;
    }
    // (so many copies that the program would be millions of lines are not made: turned away before they are)
    let copies = nx as usize * ny as usize * round as usize;
    let all = moves_in(&p).saturating_mul(copies);
    if all > MOST_COPIED {
        return too_many(all, &format!("Repeat and Round a point, which make {copies} copies of it"));
    }
    let once = Plan { paths: std::mem::take(&mut p.paths), paths3: std::mem::take(&mut p.paths3), holes: std::mem::take(&mut p.holes), leads: std::mem::take(&mut p.leads), hops: std::mem::take(&mut p.hops), comp_leads: std::mem::take(&mut p.comp_leads), ..Default::default() };
    for k in 0..round {
        let (sin, cos) = (std::f64::consts::TAU * k as f64 / round as f64).sin_cos();
        for j in 0..ny {
            for i in 0..nx {
                // moved along first, then turned about the middle of the circle
                let to = |q: [f64; 2]| {
                    let (x, y) = (q[0] + i as f64 * op.rep_dx - op.rep_cx, q[1] + j as f64 * op.rep_dy - op.rep_cy);
                    [op.rep_cx + x * cos - y * sin, op.rep_cy + x * sin + y * cos]
                };
                p.paths.extend(once.paths.iter().map(|c| Path2 { pts: c.pts.iter().map(|q| to(*q)).collect(), closed: c.closed }));
                p.leads.extend(once.leads.iter().map(|l| l.map(|l| Lead { from: to(l.from), centre: to(l.centre), to: to(l.to) })));
                p.comp_leads.extend(once.comp_leads.iter().map(|l| l.map(|l| (to(l.0), to(l.1)))));
                p.paths3.extend(once.paths3.iter().map(|c| c.iter().map(|q| { let t = to([q[0], q[1]]); [t[0], t[1], q[2]] }).collect::<Vec<_>>()));
                p.hops.extend(once.hops.iter().copied());
                p.holes.extend(once.holes.iter().map(|h| to(*h)));
            }
        }
    }
    p
}

/// One copy of a toolpath, where it is drawn.
fn plan_single(op: &Op, g: &Geometry, left: Option<&crate::stock::Stock>, open: Option<&Open>) -> Plan {
    let left = left.filter(|_| op.rest_stock);
    if op.kind == OpKind::Surface {
        return plan_surface(op, g, left);
    }
    if op.kind == OpKind::Rough {
        return plan_rough(op, g, left);
    }
    if op.kind == OpKind::Waterline {
        return plan_waterline(op, g);
    }
    if op.kind == OpKind::Flats {
        return plan_flats(op, g);
    }
    let mut p = Plan::default();
    let r = (op.diameter / 2.0).max(0.01);
    // depths, stepping down to the full depth
    let depth = op.depth.max(0.0);
    if depth <= 0.0 {
        p.note = Some("Depth is zero".into());
        return p;
    }
    // ---- numbers out of all reason: a slip of the finger, or a job file that has been damaged. Working such a
    // toolpath out would take hours and all the memory there is, so it is turned away with the reason ----
    let cuts = !matches!(op.kind, OpKind::Probe | OpKind::ToolSet);
    if cuts && !(op.diameter.is_finite() && (0.01..=1000.0).contains(&op.diameter)) {
        p.note = Some(format!("A tool {} mm across is out of all reason: check Diameter", num(op.diameter).trim_end_matches('.')));
        return p;
    }
    if !depth.is_finite() || depth > 10_000.0 {
        p.note = Some(format!("A cut {:.0} m deep is out of all reason: check Depth", depth / 1000.0));
        return p;
    }
    let step = if op.step_down > 1e-6 { op.step_down } else { depth };
    let layers = (depth / step - 1e-9).ceil().max(1.0);
    if cuts && op.kind != OpKind::Drill && layers > 2000.0 {
        p.note = Some(format!("{:.0} passes to get {} mm deep at {} mm a pass is out of all reason: check Depth and Step down", layers, num(depth).trim_end_matches('.'), num(step).trim_end_matches('.')));
        return p;
    }
    let n = layers as usize;
    p.depths = (1..=n).map(|k| (depth * k as f64 / n as f64).min(depth)).collect();
    match op.kind {
        OpKind::Surface | OpKind::Rough | OpKind::Waterline | OpKind::Flats | OpKind::Rotary | OpKind::Probe | OpKind::ToolSet => {}
        OpKind::Drill => {
            p.depths = vec![depth];
            if matches!(op.cycle, HoleCycle::CircleMill | HoleCycle::ThreadMill) {
                return plan_hole_milling(op, g, depth);
            }
            let mut pts: Vec<[f64; 2]> = if op.chains.is_empty() {
                g.holes.iter().map(|h| h.at).collect()
            } else {
                g.holes.iter().filter(|h| h.chain.is_some_and(|c| op.chains.contains(&c))).map(|h| h.at).collect()
            };
            if pts.is_empty() {
                p.note = Some("No circles or points to drill".into());
                return p;
            }
            // nearest next, starting from the lower left
            let mut at = [f64::MIN, f64::MIN];
            if let Some((lo, _)) = bounds_of(pts.iter().copied()) {
                at = lo;
            }
            while !pts.is_empty() {
                let k = (0..pts.len())
                    .min_by(|a, b| {
                        let d = |i: usize| (pts[i][0] - at[0]).powi(2) + (pts[i][1] - at[1]).powi(2);
                        d(*a).total_cmp(&d(*b))
                    })
                    .unwrap();
                at = pts.swap_remove(k);
                p.holes.push(at);
            }
        }
        OpKind::Face => {
            let chains = chosen(op, g, false);
            // left to itself, facing covers the whole top of the stock
            let own = bounds_of(chains.iter().flat_map(|c| c.pts.iter().copied()));
            let Some((lo, hi)) = (if op.chains.is_empty() { g.stock_xy.or(own) } else { own }) else {
                p.note = Some("No geometry to face".into());
                return p;
            };
            let over = (op.diameter * op.step_over.clamp(0.05, 1.0)).max(0.05);
            let rows = (((hi[1] - lo[1]) / over).ceil() as usize).max(1);
            let mut pts = Vec::new();
            for k in 0..=rows {
                let y = (lo[1] + k as f64 * over).min(hi[1]);
                let (a, b) = ([lo[0] - r - 1.0, y], [hi[0] + r + 1.0, y]);
                if k % 2 == 0 {
                    pts.extend([a, b]);
                } else {
                    pts.extend([b, a]);
                }
            }
            p.paths.push(Path2 { pts, closed: false });
        }
        OpKind::Contour => {
            if op.side == Side::On && op.undercut {
                return plan_undercut(op, g, depth);
            }
            if op.side == Side::On && op.slot_width > op.diameter + 0.01 {
                return plan_trochoid(op, g, p.depths.clone());
            }
            if op.side == Side::On {
                for c in chosen(op, g, false) {
                    p.paths.push(Path2 { pts: c.pts.clone(), closed: c.closed });
                }
            } else {
                let chains = chosen(op, g, true);
                // a chamfer: the point of a 90 degree cutter half a millimetre outside the edge
                // and that much deeper than the chamfer is wide, so its flank does the cutting
                let chamfer = op.chamfer > 1e-6;
                // compensated by the control, the path is the outline itself (with whatever is left on it)
                let by_control = op.comp == CutComp::Control && !chamfer && op.tabs == 0;
                let off = if chamfer { 0.5 } else if by_control { op.leave.max(0.0) } else { r + op.leave.max(0.0) };
                if chamfer {
                    // (for a cutter of another angle, as much deeper as puts its flank through the same edge)
                    p.depths = vec![(op.chamfer + 0.5) / (op.chamfer_angle.clamp(20.0, 160.0) / 2.0).to_radians().tan()];
                }
                let Some(field) = Field::new(&chains, off, RESOLUTION) else {
                    p.note = Some("Contour needs a closed outline".into());
                    return p;
                };
                let outside = op.side == Side::Outside;
                // the control's compensation comes on along a straight move onto the path and goes off along
                // another (further down): those take the place of lead arcs
                let straight = op.comp != CutComp::Computed && !chamfer && op.tabs == 0;
                // Where the job says a tool may come down. Only for a path round the outside, and only as it is
                // drawn: its mirror image, and each copy of it, lies somewhere else, where the same place on the
                // outline need not be in the open. Not for a chamfer, which goes along an edge that is cut
                // already. And not with tabs: there the tool goes straight down where the path begins, lead or
                // no lead, and the tabs are spaced out from that place.
                let open = open.filter(|_| outside && !chamfer && op.tabs == 0 && !matches!(op.mirror, 1 | 2) && op.rep_x.clamp(1, 200) * op.rep_y.clamp(1, 200) * op.rep_round.clamp(1, 360) == 1);
                // climb milling with a right-hand spindle: clockwise round the outside, the other way inside
                for c in field.contours(if outside { off } else { -off }) {
                    let mut path = oriented(c, !outside);
                    let mut lead = None;
                    if op.lead > 1e-6 && path.closed && path.pts.len() > 2 {
                        let near = Off { field: &field, chains: &chains, reach: off, outside };
                        let arcs = |start: [f64; 2], dir: [f64; 2]| lead_arcs(start, dir, op.lead, &near, off);
                        // start in the middle of the longest straight, where the path does not turn
                        let long = longest_straight(&path);
                        // ... unless the tool would come down in the stock there, and somewhere round the outline it
                        // would not. Until 2026-12-20 the stock was never looked at: a part turned in its stock, or
                        // any part with a good deal more stock on one side than another, had its tool come straight
                        // down into the thick of it at every pass.
                        let better = open.filter(|_| !straight).and_then(|open| {
                            let way = |start: [f64; 2], l: Lead| Way { from: l.from, on: start, to: l.to, arcs: true };
                            begin_in_the_open(
                                &path,
                                (long, 0.5),
                                open,
                                None,
                                &|start, dir| lead_radii(op.lead).into_iter().enumerate().map(|(smaller, radius)| (way(start, arcs_at(start, dir, radius)), smaller)).collect(),
                                &|start, dir, which| match which {
                                    None => arcs(start, dir).map(|(l, smaller)| (l, way(start, l), smaller)),
                                    Some(smaller) => lead_arcs_of(start, dir, lead_radii(op.lead)[smaller.min(2)], &near, off).map(|l| (l, way(start, l), smaller)),
                                },
                            )
                        });
                        let (seg, t) = better.map_or((long, 0.5), |(seg, t, _)| (seg, t));
                        let (start, dir) = place_on(&path, seg, t);
                        begin_at(&mut path, seg, t);
                        lead = better.map(|(_, _, l)| l).or_else(|| arcs(start, dir).map(|(l, _)| l));
                        if lead.is_none() {
                            p.warnings.push("No room for the lead arcs on one outline: the tool goes straight down there".into());
                        }
                    }
                    p.paths.push(path);
                    p.leads.push(lead);
                }
                if p.paths.is_empty() {
                    p.note = Some("The tool does not fit inside this outline".into());
                }
                if op.comp != CutComp::Computed && !chamfer && op.tabs > 0 {
                    p.warnings.push("Tabs are cut with the radius allowed for in the program: the control's compensation is not used with them".into());
                } else if op.comp != CutComp::Computed && !chamfer {
                    // ---- the control's cutter compensation: on along a straight move onto the path
                    // from off the part, off along another away from it -------------------------
                    let reach = op.lead.max(op.diameter).max(1.0);
                    // how far the middle of the tool is from the outline once it is on the path, whoever allows for its radius
                    let real = r + op.leave.max(0.0);
                    let near = Off { field: &field, chains: &chains, reach: off, outside };
                    let mut leads = Vec::with_capacity(p.paths.len());
                    for path in p.paths.iter_mut() {
                        let n = path.pts.len();
                        if !path.closed || n < 3 {
                            leads.push(None);
                            continue;
                        }
                        // off the part is to the left, either way round: in from behind, out ahead
                        let ends = |start: [f64; 2], dir: [f64; 2]| {
                            let left = [-dir[1], dir[0]];
                            ([start[0] + (left[0] - dir[0]) * reach, start[1] + (left[1] - dir[1]) * reach], [start[0] + (left[0] + dir[0]) * reach, start[1] + (left[1] + dir[1]) * reach])
                        };
                        // begin in the middle of the longest straight, where the path does not turn
                        let long = longest_straight(path);
                        // ... unless the tool would come down in the stock there, and somewhere round the outline it would
                        // not (see the lead arcs above). Anywhere else than the usual place, the tool is to keep off the part
                        // all the way: along the move its radius comes to be allowed for on, along the one it stops being
                        // on, and straight across from the end of that to the start of the first, which it goes at depth
                        // from one pass to the next.
                        // And no nearer a corner than the tool is wide: the control brings its compensation on along the
                        // first move and takes it off along the last, and is to have a decent straight after the one
                        // and before the other.
                        let way = |start: [f64; 2], dir: [f64; 2]| {
                            let (from, to) = ends(start, dir);
                            // (the middle of the tool is on the path once it is its radius, and what is left, from the outline)
                            Way { from, on: [start[0] - dir[1] * (real - off), start[1] + dir[0] * (real - off)], to, arcs: false }
                        };
                        let better = open.and_then(|open| {
                            begin_in_the_open(path, (long, 0.5), open, Some(op.diameter.max(1.0)), &|start, dir| vec![(way(start, dir), 0)], &|start, dir, which| {
                                let w = way(start, dir);
                                (which.is_none() || (near.clear_along(w.from, w.on, real) && near.clear_along(w.on, w.to, real) && near.clear_along(w.to, w.from, real))).then_some(((w.from, w.to), w, 0))
                            })
                        });
                        let (seg, t) = better.map_or((long, 0.5), |(seg, t, _)| (seg, t));
                        let (start, dir) = place_on(path, seg, t);
                        // (a path already begun there for lead arcs begins there still)
                        if (path.pts[0][0] - start[0]).hypot(path.pts[0][1] - start[1]) > 1e-9 {
                            begin_at(path, seg, t);
                        }
                        leads.push(Some(ends(start, dir)));
                    }
                    p.comp_leads = leads;
                    // the straight moves take the place of lead arcs
                    p.leads.iter_mut().for_each(|l| *l = None);
                    p.warnings.retain(|w| !w.starts_with("No room for the lead arcs"));
                }
                if op.tabs > 0 && !chamfer && !p.paths.is_empty() {
                    // ---- tabs: the tool lifts over evenly spaced bridges, which hold the part in
                    // the sheet until it is broken out ------------------------------------------
                    let top = g.stock_z.map_or(0.0, |z| z.1);
                    let over = top - p.depths.last().copied().unwrap_or(0.0) + op.tab_height.max(0.1);
                    let half = (op.tab_width.max(0.5) + op.diameter) / 2.0;
                    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
                    for depth in &p.depths {
                        let z = top - depth;
                        for path in &p.paths {
                            let mut line = path.pts.clone();
                            if path.closed && !line.is_empty() {
                                line.push(line[0]);
                            }
                            let total: f64 = line.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
                            if z >= over - 1e-9 || !path.closed || total < 4.0 * half * op.tabs as f64 {
                                // above the tabs, or no room for them: straight round
                                out.push(line.iter().map(|q| [q[0], q[1], z]).collect());
                                continue;
                            }
                            let middles: Vec<f64> = (0..op.tabs).map(|k| total * (k as f64 + 0.5) / op.tabs as f64).collect();
                            let on_tab = |s: f64| middles.iter().any(|m| (s - m).abs().min(total - (s - m).abs()) <= half);
                            let mut cuts: Vec<f64> = middles.iter().flat_map(|m| [(m - half).rem_euclid(total), (m + half).rem_euclid(total)]).collect();
                            cuts.sort_by(|a, b| a.total_cmp(b));
                            let mut piece: Vec<[f64; 3]> = Vec::new();
                            let put = |q: [f64; 2], h: f64, piece: &mut Vec<[f64; 3]>| {
                                // a change of height is a move straight up or down where it stands
                                if let Some(last) = piece.last().copied() {
                                    if (last[2] - h).abs() > 1e-9 {
                                        piece.push([last[0], last[1], h]);
                                    }
                                }
                                piece.push([q[0], q[1], h]);
                            };
                            let mut gone = 0.0;
                            for w in line.windows(2) {
                                let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                                if len < 1e-12 {
                                    continue;
                                }
                                let mut stops: Vec<f64> = vec![0.0];
                                stops.extend(cuts.iter().filter(|c| **c > gone + 1e-9 && **c < gone + len - 1e-9).map(|c| c - gone));
                                stops.push(len);
                                for st in stops.windows(2) {
                                    let h = if on_tab(gone + (st[0] + st[1]) / 2.0) { over } else { z };
                                    for t in [st[0], st[1]] {
                                        put([w[0][0] + (w[1][0] - w[0][0]) * t / len, w[0][1] + (w[1][1] - w[0][1]) * t / len], h, &mut piece);
                                    }
                                }
                                gone += len;
                            }
                            piece.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-12 && (a[1] - b[1]).abs() < 1e-12 && (a[2] - b[2]).abs() < 1e-12);
                            out.push(piece);
                        }
                    }
                    if p.leads.iter().any(|l| l.is_some()) || op.ramp {
                        p.warnings.push("With tabs the tool goes straight down at the start of each pass: lead arcs and ramps are left out".into());
                    }
                    p.paths3 = out;
                    p.paths.clear();
                    p.leads.clear();
                }
            }
        }
        OpKind::Pocket => {
            let chains = chosen(op, g, true);
            let Some(field) = Field::new(&chains, 0.0, RESOLUTION) else {
                p.note = Some("Pocket needs a closed outline".into());
                return p;
            };
            if op.rest_tool > op.diameter + 1e-6 {
                return plan_pocket_rest(op, g, &field, p.depths.clone());
            }
            if op.adaptive || op.trochoidal {
                return plan_adaptive_pocket(op, g, &field, p.depths.clone());
            }
            let over = (op.diameter * op.step_over.clamp(0.05, 0.95)).max(0.05);
            let deepest = field.min();
            let mut levels = Vec::new();
            let mut l = -(r + op.leave.max(0.0));
            while l > deepest {
                levels.push(l);
                l -= over;
            }
            // from the middle outwards, so the last pass is the wall
            for l in levels.iter().rev() {
                for c in field.contours(*l) {
                    p.paths.push(oriented(c, true));
                }
            }
            if p.paths.is_empty() {
                p.note = Some("The tool does not fit inside this pocket".into());
            }
        }
    }
    if p.paths.is_empty() && p.holes.is_empty() && p.paths3.is_empty() && p.note.is_none() {
        p.note = Some("Nothing selected to cut".into());
    }
    p
}

// ---- the post -----------------------------------------------------------------------

/// A number the way a Fanuc-style control wants it: a decimal point always, no padding.
pub fn num(v: f64) -> String {
    let v = if v.abs() < 5e-5 { 0.0 } else { v };
    let s = format!("{:.4}", v);
    let s = s.trim_end_matches('0');
    s.to_string()
}

fn plain(s: &str) -> String {
    s.replace('°', " DEG").chars().filter(|c| c.is_ascii() && !matches!(c, '(' | ')' | '\n' | '\r')).collect::<String>().to_ascii_uppercase()
}

/// What the post produced.
pub struct Posted {
    pub text: String,
    /// One line per operation that needs attention.
    pub notes: Vec<String>,
    /// For each operation of the job, in order: how far it cuts (mm) and how
    /// many lines of program it came to. `None` when it was left out or empty.
    pub summary: Vec<Option<(f64, usize)>>,
    /// What optimising the feeds did, when it was asked for and could be done.
    pub gain: Option<feeds::Gain>,
}

/// The furthest from zero anything in a job may be, in millimetres: a hundred metres. Past that the numbers are
/// a mistake (a stray point in the drawing, a wrong unit, a typing slip in a program), and working toolpaths out
/// for them would take all the memory there is.
pub const FURTHEST: f64 = 100_000.0;

impl Job {
    /// Why the job cannot be programmed at all, if its sizes are out of all reason.
    pub fn out_of_reason(&self) -> Option<String> {
        let bad = |v: f64| !v.is_finite() || v.abs() > FURTHEST;
        let g = &self.geometry;
        let far_drawing = g.chains.iter().flat_map(|c| c.pts.iter()).chain(g.holes.iter().map(|h| &h.at)).flatten().copied().find(|v| bad(*v));
        let far_model = g.model.as_ref().and_then(|m| m.bounds()).and_then(|(lo, hi)| lo.into_iter().chain(hi).find(|v| bad(*v)));
        let far_stock = self.stock_box.and_then(|(lo, hi)| lo.into_iter().chain(hi).find(|v| bad(*v)));
        let far_profile = self.turn.as_ref().and_then(|t| t.profile.iter().map(|v| *v as f64).find(|v| bad(*v)));
        if let Some((what, v)) = far_drawing.map(|v| ("drawing", v)).or(far_model.map(|v| ("model", v))).or(far_stock.map(|v| ("stock", v))).or(far_profile.map(|v| ("profile", v))) {
            return Some(if v.is_finite() {
                format!("The {} reaches {:.0} m from the zero, which is out of all reason: nothing is programmed. Look for a stray point, a wrong unit or a mistyped number", what, v.abs() / 1000.0)
            } else {
                format!("The {} has a number in it that is not a number: nothing is programmed", what)
            });
        }
        // a lathe's part: longer than any lathe part is
        let t = self.turn.as_ref()?;
        let long = turn::too_long(self.source.as_ref().unwrap_or(&self.geometry), t.axis)?;
        Some(format!("The part is {:.0} m long, which is out of all reason for a lathe: nothing is programmed. Look for a wrong unit, or a drawing scaled up by mistake", long / 1000.0))
    }
}

pub fn post(job: &Job) -> Posted {
    if let Some(why) = job.out_of_reason() {
        return Posted { text: String::new(), notes: vec![why], summary: vec![None; job.turn.as_ref().map_or(job.ops.len(), |t| t.ops.len())], gain: None };
    }
    if job.turn.is_some() {
        return turn::post(job);
    }
    if job.wire.is_some() {
        return wire::post(job);
    }
    if job.torch.is_some() {
        return torch::post(job);
    }
    let mut o = String::new();
    let mut notes = Vec::new();
    let ops: Vec<(usize, &Op)> = job.ops.iter().enumerate().filter(|(_, op)| op.enabled).collect();
    let mut summary: Vec<Option<(f64, usize)>> = vec![None; job.ops.len()];
    // ---- the same part at more than one station of a fixture: the program is written for the first, with
    // marks in it, and written out for them all at the end (see `stations`) ----
    let (stations, said) = job.stations_posted();
    notes.extend(said);
    let many = stations.len() > 1;
    let moved = job.stations_by == StationsBy::Moved;
    // (what holds the stock, as it stands at every station: each toolpath is kept clear of all of it)
    let held_everywhere;
    let held: &Job = if many {
        held_everywhere = job.held_at_every_station(&stations);
        &held_everywhere
    } else {
        job
    };
    // (a toolpath being written that has not been closed yet)
    let mut open = false;
    o.push_str("%\n");
    o.push_str(&format!("O{:04} ({})\n", job.program, plain(&job.name)));
    o.push_str("( PROGRAMMED WITH BICAM )\n");
    if job.post.info { o.push_str(&output::info_header(job)); }
    // the tool list, in the layout CAM systems use, so it is read back like any other program
    let mut listed: Vec<u32> = Vec::new();
    for (_, op) in ops.iter().filter(|(_, op)| op.kind != OpKind::ToolSet) {
        if !listed.contains(&op.tool) {
            listed.push(op.tool);
            o.push_str(&format!("( T{} | {} | H{} | TOOL DIA. - {} )\n", op.tool, plain(&op.tool_name), op.tool, num(if job.post.inch { op.diameter / 25.4 } else { op.diameter })));
        }
    }
    o.push_str("G21\nG0 G17 G40 G49 G80 G90\n");
    // travel between cuts goes over whatever holds the part
    let tallest = job.clamps.iter().map(|c| c.height).fold(0.0, f64::max);
    let clear = job.top + job.clearance.max(0.5).max(if job.clamps.is_empty() { 0.0 } else { tallest + 2.0 + job.hold_clear.max(0.0) });
    let retract = job.top + job.retract.clamp(0.2, job.clearance.max(0.5));
    // the height the tool goes back up to after each cut, to travel to the next at: the retract height, or,
    // with collisions avoided and something holding the stock that stands higher than that, right up over it
    let travel = if job.collide.on && job.collide.avoid && job.clamps.iter().any(|c| c.span(job.top).1[2] + job.hold_clear.max(0.0) > retract) { clear } else { retract };
    // on a machine with rotary axes: a height at which the part can turn under the tool
    let safe_turn = clear.max(swing(job) + job.clearance.max(1.0));
    // the farthest the tool goes each way, over the whole program
    let mut reach = ([f64::MAX; 3], [f64::MIN; 3]);
    // the stock as it is cut, toolpath by toolpath: kept only when one of them asks what is left
    let mut cut_so_far = job.stock_box.filter(|_| ops.iter().any(|(_, op)| op.rest_stock)).map(|(lo, hi)| {
        let mut st = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2].min(hi[2] - 0.01), 300);
        if let Some((c, r)) = job.round_stock() {
            st.make_round(c, r);
        }
        st
    });
    // the model as heights, to check every toolpath against
    let model_map = job.geometry.model.as_ref().and_then(|m| mesh::HeightMap::new(m, 300, 1.0));
    let mut in_spindle: Option<u32> = None;
    let leave_tool = |o: &mut String| {
        o.push_str(if job.coolant { "M5\nM9\n" } else { "M5\n" });
        o.push_str("G91 G28 Z0.\nG90\n");
    };
    for (index, op) in &ops {
        if open {
            o.push_str(stations::CLOSE);
            o.push('\n');
            open = false;
        }
        let lines_before = o.lines().count();
        if op.kind == OpKind::ToolSet {
            // ---- the table's tool setter: each tool called and measured, the spindle left stopped ----
            // (number, diameter, a milling cutter, what it is)
            let mut list: Vec<(u32, f64, bool, String)> = Vec::new();
            for (_, other) in ops.iter().filter(|(_, x)| !matches!(x.kind, OpKind::Probe | OpKind::ToolSet)) {
                if (op.tool == 0 || op.tool == other.tool) && !list.iter().any(|l| l.0 == other.tool) {
                    list.push((other.tool, other.diameter, other.tool_kind.group() == "Milling", other.tool_name.clone()));
                }
            }
            if list.is_empty() {
                notes.push(format!("{}: {}", op.name, if op.tool == 0 { "the job has no tools to set".to_string() } else { format!("no toolpath uses T{}", op.tool) }));
                continue;
            }
            let checking = op.probe_tol > 0.0;
            let lines: Vec<&String> = if checking { vec![&job.setter.broken] } else if op.set_dia { vec![&job.setter.length, &job.setter.diameter] } else { vec![&job.setter.length] };
            if lines.iter().any(|l| l.trim().is_empty()) {
                notes.push(format!("{}: the line that does this on your tool setter is empty: fill it in under Machine", op.name));
                continue;
            }
            if lines.iter().any(|l| !l.contains("{t}")) {
                notes.push(format!("{}: a tool setter line has no {{t}} in it, so every tool would be measured as the same one", op.name));
            }
            if job.rotary != RotaryAxes::None {
                notes.push(format!("{}: the table is taken to be square (A0) when the tools go to the setter", op.name));
            }
            if job.post.info { o.push_str(&output::info_toolpath(job, op, *index + 1)); }
            o.push_str(&format!("( {} )\n", plain(&op.name)));
            if in_spindle.is_some() {
                leave_tool(&mut o);
            }
            for (tool, dia, mill, what) in &list {
                o.push_str(&format!("( {} T{} {} )\nT{} M6\n", if checking { "CHECK" } else { "SET" }, tool, plain(what), tool));
                let fill = |l: &str| l.trim().replace("{t}", &tool.to_string()).replace("{d}", num(*dia).trim_end_matches('.')).replace("{h}", num(op.probe_tol).trim_end_matches('.'));
                if checking {
                    o.push_str(&format!("{}\n", fill(&job.setter.broken)));
                } else {
                    o.push_str(&format!("{}\n", fill(&job.setter.length)));
                    // a drill or a tap has no diameter worth measuring this way
                    if op.set_dia && *mill {
                        o.push_str(&format!("{}\n", fill(&job.setter.diameter)));
                    }
                }
            }
            // up out of the way, and nothing taken as being in the spindle: the next toolpath calls its own tool and offset
            o.push_str("G91 G28 Z0.\nG90\n");
            in_spindle = None;
            summary[*index] = Some((0.0, o.lines().count() - lines_before));
            if many {
                o.push_str(stations::NO_TOOL);
                o.push('\n');
            }
            continue;
        }
        if op.kind == OpKind::Probe {
            // ---- a touch probe: no spindle, no coolant, and macro calls or probing moves ----
            if job.rotary != RotaryAxes::None {
                notes.push(format!("{}: probing is written for a 3-axis setup only", op.name));
                continue;
            }
            match probe::lines(op, job, clear) {
                Ok((lines, went, said)) => {
                    notes.extend(said.into_iter().map(|n| format!("{}: {}", op.name, n)));
                    if many {
                        notes.push(format!("{}: probing is done at the first station only", op.name));
                    }
                    o.push_str(&format!("( {} )\n", plain(&op.name)));
                    let first = went[0];
                    if in_spindle != Some(op.tool) {
                        if in_spindle.is_some() {
                            leave_tool(&mut o);
                        }
                        o.push_str(&format!("T{} M6\n", op.tool));
                        in_spindle = Some(op.tool);
                        o.push_str(&format!("G0 G90 G{} X{} Y{}\nG43 H{} Z{}\n", job.wcs.clamp(54, 59), num(first[0]), num(first[1]), op.tool, num(clear)));
                    } else {
                        o.push_str(&format!("M5\nG0 Z{}\nG0 X{} Y{}\n", num(clear), num(first[0]), num(first[1])));
                    }
                    for l in lines {
                        o.push_str(&l);
                        o.push('\n');
                    }
                    for q in went {
                        for a in 0..3 {
                            reach.0[a] = reach.0[a].min(q[a]);
                            reach.1[a] = reach.1[a].max(q[a]);
                        }
                    }
                    summary[*index] = Some((0.0, o.lines().count() - lines_before));
                    if many {
                        o.push_str(&format!("{}{})\n", stations::TOOL, op.tool));
                    }
                }
                Err(why) => notes.push(format!("{}: {}", op.name, why)),
            }
            continue;
        }
        let mut plan = plan_oriented(op, job, cut_so_far.as_ref());
        // ---- collisions avoided: where the cutter would meet what holds the stock, it goes round it, or
        // where there is no way round lifts over it ----
        if job.collide.on && job.collide.avoid {
            let by_control = op.comp == CutComp::Control && plan.comp_leads.iter().any(|c| c.is_some());
            let mut kept = collide::avoid(&mut plan, op, held, model_map.as_ref());
            // A path the control moves off the outline by itself, parted: its pieces would be cut with the
            // compensation off, the middle of the tool on the outline and half the tool in the part. So the
            // radius is allowed for in the program instead, and it is said.
            if by_control && plan.paths.iter().enumerate().any(|(n, _)| plan.comp_leads.get(n).copied().flatten().is_none()) {
                let own = Op { comp: CutComp::Computed, ..(*op).clone() };
                plan = plan_oriented(&own, job, cut_so_far.as_ref());
                kept = collide::avoid(&mut plan, &own, held, model_map.as_ref());
                plan.warnings.push("The control's compensation is not used: the path is parted to keep clear of what holds the stock, so the radius is allowed for in the program".into());
            }
            for kept in kept {
                notes.extend(kept.says(op, *index, job.post.inch));
            }
        }
        // what this toolpath cuts is gone for the ones after it
        if let Some(st) = cut_so_far.as_mut() {
            let tool = crate::stock::ToolShape::new(op.diameter, if op.tool_kind.like() == ToolKind::Ball { ToolKind::Ball } else { ToolKind::Flat });
            for path in &plan.paths3 {
                for w in path.windows(2) {
                    st.cut(w[0], w[1], tool, false);
                }
            }
            for depth in &plan.depths {
                let z = job.top - depth;
                for path in &plan.paths {
                    let k = path.pts.len();
                    let last = if path.closed { k } else { k.saturating_sub(1) };
                    for i in 0..last {
                        let (a, b) = (path.pts[i], path.pts[(i + 1) % k]);
                        st.cut([a[0], a[1], z], [b[0], b[1], z], tool, false);
                    }
                }
                for h in &plan.holes {
                    st.cut([h[0], h[1], job.top], [h[0], h[1], z], tool, false);
                }
            }
        }
        if let Some(n) = &plan.note {
            notes.push(format!("{}: {}", op.name, n));
        }
        for w in &plan.warnings {
            notes.push(format!("{}: {}", op.name, w));
        }
        if plan.paths.is_empty() && plan.holes.is_empty() && plan.paths3.is_empty() && plan.paths5.is_empty() {
            continue;
        }
        // ---- where this toolpath takes the tool, for the machine's travel --------------------
        for q in plan.paths3.iter().flatten() {
            for a in 0..3 {
                reach.0[a] = reach.0[a].min(q[a]);
                reach.1[a] = reach.1[a].max(q[a]);
            }
        }
        let flat_low = job.top - plan.depths.last().copied().unwrap_or(0.0);
        for q in plan.paths.iter().flat_map(|p| p.pts.iter()).chain(plan.holes.iter()).chain(plan.leads.iter().flatten().flat_map(|l| [&l.from, &l.to])) {
            for a in 0..2 {
                reach.0[a] = reach.0[a].min(q[a]);
                reach.1[a] = reach.1[a].max(q[a]);
            }
            reach.0[2] = reach.0[2].min(flat_low);
        }
        reach.1[2] = reach.1[2].max(clear);
        // ---- deeper than the tool can cut? -----------------------------------------------------
        let lowest = plan.paths3.iter().flatten().map(|q| q[2]).fold(f64::MAX, f64::min).min(if plan.paths.is_empty() && plan.holes.is_empty() { f64::MAX } else { job.top - plan.depths.last().copied().unwrap_or(0.0) });
        let under = op.kind == OpKind::Contour && op.side == Side::On && op.undercut;
        if op.flute_len > 0.0 && op.kind != OpKind::Drill && !under && job.top - lowest > op.flute_len + 1e-6 {
            notes.push(format!("{}: cuts {:.1} mm below the top of the stock, more than the tool's {:.1} mm of cutting length", op.name, job.top - lowest, op.flute_len));
        }
        // ---- does it cut into the model it is meant to leave? --------------------------------
        // (not for a cutter that works under an overhang: seen from above, as the model is here, it is under the
        // model wherever it cuts, and would be said to cut into what it is there to cut round)
        if let Some(map) = model_map.as_ref().filter(|_| !under) {
            let mut tool = if op.kind == OpKind::Drill { mesh::Cutter { radius: op.diameter * 0.4, corner: 0.0, taper: 0.0 } } else { op.cutter() };
            // The model is known here only to a grid, and a hole or a slot in it comes out up to a cell narrower
            // than it is. A tool that exactly fits what it cuts (a drill in its own hole, a cutter in a slot its
            // own width, which is every toolpath of a job recreated from a program) would always seem to be
            // cutting the walls. So the tool is looked at a cell and a half slimmer: it must be well into the
            // metal, not grazing a wall, to count.
            let slim = (tool.radius - map.cell * 1.5).max(tool.radius * 0.3);
            tool.corner = (tool.corner * slim / tool.radius.max(1e-9)).min(slim);
            tool.radius = slim;
            let mut worst: (f64, [f64; 2]) = (0.0, [0.0; 2]);
            // Beside an upright wall a hair's breadth sideways is a long way up or down, and the
            // model is only known to a grid: a point counts as cutting in only if it still does
            // with the tool nudged a little to every side.
            let nudge = map.cell * 1.2;
            // (how far the tool is into the model's metal. Where there is no metal under it at all, a hole that goes
            // right through or the open air beside the part, it cuts into nothing however far down it goes: a drill
            // run out through the underside of a part is not cutting into the part)
            let floor = map.floor as f64 + 1e-6;
            // (Where the tool rests on the model is the same at every depth, and a toolpath that steps down goes
            // over the same places at each level: found once for each place. A deep pocket cleared in two
            // hundred levels took eleven seconds to look through without this, the window frozen meanwhile.)
            let mut rested: std::collections::HashMap<(u64, u64), f64> = std::collections::HashMap::new();
            let mut into = |x: f64, y: f64, z: f64| {
                let key = (x.to_bits(), y.to_bits());
                let rests = match rested.get(&key) {
                    Some(r) => *r,
                    None => {
                        let r = map.drop_cutter(x, y, &tool);
                        if rested.len() < 1_000_000 {
                            rested.insert(key, r);
                        }
                        r
                    }
                };
                if rests <= floor { 0.0 } else { rests - z }
            };
            let mut look = |x: f64, y: f64, z: f64| {
                let mut over = into(x, y, z);
                if over > 0.25 {
                    for (dx, dy) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7)] {
                        over = over.min(into(x + dx * nudge, y + dy * nudge, z));
                        if over <= 0.25 {
                            break;
                        }
                    }
                }
                if over > worst.0 {
                    worst = (over, [x, y]);
                }
            };
            let step = map.cell * 2.0;
            let mut along = |a: [f64; 3], b: [f64; 3]| {
                let n = ((((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt() / step).ceil() as usize).max(1);
                for s in 0..=n {
                    let t = s as f64 / n as f64;
                    look(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t);
                }
            };
            for path in &plan.paths3 {
                for w in path.windows(2) {
                    along(w[0], w[1]);
                }
            }
            // flat toolpaths: at their full depth, where they are closest to the model
            let deep = job.top - plan.depths.last().copied().unwrap_or(0.0);
            for path in &plan.paths {
                let k = path.pts.len();
                let last = if path.closed { k } else { k.saturating_sub(1) };
                for i in 0..last {
                    let (a, b) = (path.pts[i], path.pts[(i + 1) % k]);
                    along([a[0], a[1], deep], [b[0], b[1], deep]);
                }
            }
            for h in &plan.holes {
                along([h[0], h[1], deep], [h[0], h[1], deep]);
            }
            // (the model is known here as heights on a grid: a quarter of a millimetre is within its reading)
            // (and on a slope a cell sideways is a cell up or down: no finer than that can be told)
            if worst.0 > map.cell.max(0.25) {
                notes.push(format!("{}: cuts {:.2} mm into the model near X{} Y{}", op.name, worst.0, num(worst.1[0]).trim_end_matches('.'), num(worst.1[1]).trim_end_matches('.')));
            }
        }
        // ---- does the tool, as wide as it is, pass through anything holding the part? ----
        // (a toolpath that would is not posted at all: the tool is never sent into a clamp or a vise jaw)
        let r = op.diameter / 2.0;
        let mut hits: Vec<String> = Vec::new();
        // (the tool standing straight up: leaning, it is checked against a fixture's box, as for any other)
        let upright = op.tilt_a.abs() < 1e-9 && op.turn_c.abs() < 1e-9 && op.lean.abs() < 1e-9;
        for (n, clamp) in held.clamps.iter().enumerate() {
            // the cutter keeps the distance asked for from it, to the side and above. (A fixture the stock sits
            // on is the one thing not kept off from above: a cut through the stock comes down to its surface)
            let keep = job.hold_clear.max(0.0);
            if let (Some(shape), true) = (clamp.placed(job.top), upright) {
                // ---- a fixture read from a model file: by its true shape, seen from above. The tool may
                // come down to its surface anywhere, and go where it is not; only into it is it stopped ----
                let (blo, bhi) = clamp.span(job.top);
                let step = clamp.shape.as_ref().map_or(0.5, |s| s.cell()).max(0.1);
                let wide = r + keep;
                let into = |x: f64, y: f64, z: f64| z < bhi[2] - 0.01 && x > blo[0] - wide && x < bhi[0] + wide && y > blo[1] - wide && y < bhi[1] + wide && z < shape.floor(x, y, wide) - 0.01;
                // (along a move, a look every so often: as often as the shape's heights are fine)
                let along = |a: [f64; 3], b: [f64; 3]| {
                    if a[2].min(b[2]) >= bhi[2] - 0.01 || a[0].min(b[0]) > bhi[0] + wide || a[0].max(b[0]) < blo[0] - wide || a[1].min(b[1]) > bhi[1] + wide || a[1].max(b[1]) < blo[1] - wide {
                        return false;
                    }
                    let n = ((((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt() / step).ceil() as usize).clamp(1, 100_000);
                    (0..=n).any(|k| {
                        let t = k as f64 / n as f64;
                        into(a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t)
                    })
                };
                let deepest = job.top - op.depth.max(0.0);
                let flat = plan.paths.iter().any(|p| {
                    let k = p.pts.len();
                    let last = if p.closed { k } else { k.saturating_sub(1) };
                    (0..last).any(|i| along([p.pts[i][0], p.pts[i][1], deepest], [p.pts[(i + 1) % k][0], p.pts[(i + 1) % k][1], deepest]))
                });
                let deep = plan.paths3.iter().any(|p| p.windows(2).any(|w| along(w[0], w[1])));
                let hole = plan.holes.iter().any(|h| into(h[0], h[1], deepest));
                if flat || deep || hole {
                    let name = if clamp.name.trim().is_empty() { format!("fixture {}", n + 1) } else { clamp.name.clone() };
                    if !hits.contains(&name) {
                        hits.push(name);
                    }
                }
                continue;
            }
            let (lo, hi) = ([clamp.at[0] - r - keep, clamp.at[1] - r - keep], [clamp.at[0] + clamp.size[0] + r + keep, clamp.at[1] + clamp.size[1] + r + keep]);
            // a 3D pass may go over a clamp, if it is high enough there; and a flat one passes over a vise jaw
            // whose top is below the deepest the toolpath cuts
            let top = clamp.span(job.top).1[2] + if clamp.fixture { 0.0 } else { keep };
            let reaches = job.top - op.depth.max(0.0) < top;
            let flat = reaches && plan.paths.iter().any(|p| {
                let k = p.pts.len();
                let last = if p.closed { k } else { k.saturating_sub(1) };
                (0..last).any(|i| crosses_box(p.pts[i], p.pts[(i + 1) % k], lo, hi))
            });
            let deep = plan.paths3.iter().any(|p| p.windows(2).any(|w| w[0][2].min(w[1][2]) < top && crosses_box([w[0][0], w[0][1]], [w[1][0], w[1][1]], lo, hi)));
            let hole = reaches && plan.holes.iter().any(|h| h[0] >= lo[0] && h[0] <= hi[0] && h[1] >= lo[1] && h[1] <= hi[1]);
            if flat || deep || hole {
                let name = if clamp.name.trim().is_empty() { format!("clamp {}", n + 1) } else { clamp.name.clone() };
                if !hits.contains(&name) {
                    hits.push(name);
                }
            }
        }
        if !hits.is_empty() {
            notes.push(format!("{}: left out of the program, because the tool would {} {}. Move the holding device, or change the toolpath so it keeps clear", op.name, if job.hold_clear > 0.0 { format!("come within {} mm of", num(job.hold_clear).trim_end_matches('.')) } else { "run into".to_string() }, hits.join(" and ")));
            continue;
        }
        let first = plan.holes.first().copied().or_else(|| plan.paths.first().and_then(|p| p.pts.first().copied())).or_else(|| plan.paths3.first().and_then(|p| p.first().map(|q| [q[0], q[1]]))).unwrap_or([0.0, 0.0]);
        let tcp = job.rotary == RotaryAxes::Five;
        if many {
            o.push_str(&format!("{}{})\n", stations::OPEN, op.tool));
            open = true;
        }
        if job.post.info { o.push_str(&output::info_toolpath(job, op, *index + 1)); }
        o.push_str(&format!("( {} )\n", plain(&op.name)));
        if many {
            // (how the tool gets to the toolpath's first point, written both ways: with the tool called, and with
            // it in the spindle already. Which it is at each station is known when the stations are written out)
            let wcs = job.wcs.clamp(54, 59);
            o.push_str(&format!("{}\nT{} M6\n", stations::WITH_TOOL, op.tool));
            o.push_str(&format!("G0 G90 G{} X{} Y{} S{:.0} M3\n", wcs, num(first[0]), num(first[1]), op.rpm.max(1.0)));
            o.push_str(&format!("G43 H{} Z{}{}\n", op.tool, num(clear), if job.coolant { " M8" } else { "" }));
            // (with a work offset each, the offset is said every time: the tool may come from another station)
            o.push_str(&format!("{}\nS{:.0} M3\nG0 {}X{} Y{}\n{}\n", stations::SAME_TOOL, op.rpm.max(1.0), if moved { String::new() } else { format!("G{} ", wcs) }, num(first[0]), num(first[1]), stations::MOVES));
            in_spindle = Some(op.tool);
        } else if in_spindle != Some(op.tool) {
            if in_spindle.is_some() {
                leave_tool(&mut o);
            }
            o.push_str(&format!("T{} M6\n", op.tool));
            in_spindle = Some(op.tool);
            o.push_str(&format!("G0 G90 G{} X{} Y{} S{:.0} M3\n", job.wcs.clamp(54, 59), num(first[0]), num(first[1]), op.rpm.max(1.0)));
            // with tool centre point control the length offset is called as G43.4
            o.push_str(&format!("{} H{} Z{}{}\n", if tcp { "G43.4" } else { "G43" }, op.tool, num(if job.rotary == RotaryAxes::None { clear } else { safe_turn }), if job.coolant { " M8" } else { "" }));
        } else {
            o.push_str(&format!("S{:.0} M3\n", op.rpm.max(1.0)));
            if job.rotary != RotaryAxes::None {
                o.push_str(&format!("G0 Z{}\n", num(safe_turn)));
            }
            o.push_str(&format!("G0 X{} Y{}\n", num(first[0]), num(first[1])));
        }
        let (feed, plunge) = (op.feed.max(1.0), op.plunge.max(1.0));
        if job.rotary != RotaryAxes::None {
            // ---- point the tool (or turn the part) for this toolpath, up where there is room ----
            let (a, c) = plan.paths5.first().and_then(|p| p.first()).map_or((0.0, 0.0), |q| (q[3], q[4]));
            o.push_str(&format!("G0 A{}{}\n", num(a), if tcp { format!(" C{}", num(c)) } else { String::new() }));
        }
        if !plan.paths5.is_empty() {
            // ---- a toolpath with the tool's direction in it: every move written out in full ------
            let place = |q: [f64; 5], z: f64| -> [f64; 3] {
                let p = [q[0], q[1], z];
                if tcp && !plan.on_part { onto_part(q[3], q[4], p) } else { p }
            };
            let mut length = 0.0;
            let mut last = [f64::NAN; 5];
            let mut word = |o: &mut String, code: &str, p: [f64; 3], a: f64, c: f64, f: Option<f64>| {
                let mut line = code.to_string();
                for (k, name) in ["X", "Y", "Z"].iter().enumerate() {
                    if !(p[k] - last[k]).abs().lt(&5e-5) {
                        line.push_str(&format!(" {}{}", name, num(p[k])));
                    }
                }
                if !(a - last[3]).abs().lt(&5e-5) {
                    line.push_str(&format!(" A{}", num(a)));
                }
                if tcp && !(c - last[4]).abs().lt(&5e-5) {
                    line.push_str(&format!(" C{}", num(c)));
                }
                if let Some(v) = f {
                    line.push_str(&format!(" F{}", num(v)));
                }
                if line.len() > code.len() {
                    o.push_str(&line);
                    o.push('\n');
                }
                last = [p[0], p[1], p[2], a, c];
            };
            for path in &plan.paths5 {
                let Some(start) = path.first().copied() else { continue };
                // across at the travel height, down to just off the work, then in at the plunge feed
                let high = if plan.on_part { plan.clear5 } else { plan.retract5 };
                word(&mut o, "G0", place(start, high), start[3], start[4], None);
                if plan.on_part {
                    word(&mut o, "G0", place(start, start[2] + 2.0), start[3], start[4], None);
                }
                word(&mut o, "G1", place(start, start[2]), start[3], start[4], Some(plunge));
                let mut f = Some(feed);
                let mut at = start;
                for q in path.iter().skip(1) {
                    word(&mut o, "G1", place(*q, q[2]), q[3], q[4], f.take());
                    length += ((q[0] - at[0]).powi(2) + (q[1] - at[1]).powi(2) + (q[2] - at[2]).powi(2)).sqrt();
                    at = *q;
                }
                word(&mut o, "G0", place(at, high), at[3], at[4], None);
            }
            // well clear before anything turns again
            if tcp {
                o.push_str(&format!("G0 Z{}\n", num(safe_turn)));
            } else {
                o.push_str(&format!("G0 Z{}\n", num(safe_turn.max(plan.clear5))));
            }
            summary[*index] = Some((length, o.lines().count() - lines_before));
            continue;
        }
        let (feed, plunge) = (op.feed.max(1.0), op.plunge.max(1.0));
        if op.kind == OpKind::Drill && !plan.holes.is_empty() && !job.post.cycles {
            // a control with no drilling cycles: every hole written out, peck by peck
            let z = job.top - plan.depths[0];
            for hole in &plan.holes {
                o.push_str(&format!("G0 X{} Y{}\nG0 Z{}\n", num(hole[0]), num(hole[1]), num(retract)));
                if op.cycle != HoleCycle::Auto {
                    // down at the feed; a dwell for a spot or a seat; a reamer comes out at the feed too
                    o.push_str(&format!("G1 Z{} F{}\n", num(z), num(feed)));
                    if matches!(op.cycle, HoleCycle::Spot | HoleCycle::Counterbore) && op.dwell > 0.0 {
                        o.push_str(&format!("G4 P{}\n", (op.dwell.clamp(0.0, 60.0) * 1000.0).round() as i64));
                    }
                    o.push_str(&format!("{} Z{}\n", if op.cycle == HoleCycle::Ream { "G1" } else { "G0" }, num(travel)));
                } else if op.peck > 1e-6 && op.tool_kind.like() != ToolKind::Tap {
                    let mut at = job.top;
                    let mut f = Some(feed);
                    while at > z + 1e-9 {
                        let next = (at - op.peck).max(z);
                        // back down to just above where the last peck stopped, then on
                        if at < job.top - 1e-9 {
                            o.push_str(&format!("G0 Z{}\n", num(at + 0.5)));
                        }
                        o.push_str(&format!("G1 Z{}", num(next)));
                        if let Some(v) = f.take() {
                            o.push_str(&format!(" F{}", num(v)));
                        }
                        o.push_str(&format!("\nG0 Z{}\n", num(travel)));
                        at = next;
                    }
                } else {
                    o.push_str(&format!("G1 Z{} F{}\nG0 Z{}\n", num(z), num(feed), num(travel)));
                }
            }
            o.push_str(&format!("G0 Z{}\n", num(clear)));
            summary[*index] = Some((plan.holes.len() as f64 * plan.depths[0], o.lines().count() - lines_before));
            continue;
        }
        if op.kind == OpKind::Drill && !plan.holes.is_empty() {
            let z = job.top - plan.depths[0];
            let cycle = if matches!(op.cycle, HoleCycle::Spot | HoleCycle::Counterbore) {
                format!("G98 G82 Z{} R{} P{} F{}", num(z), num(retract), (op.dwell.clamp(0.0, 60.0) * 1000.0).round() as i64, num(feed))
            } else if op.cycle == HoleCycle::Ream {
                format!("G98 G85 Z{} R{} F{}", num(z), num(retract), num(feed))
            } else if op.cycle == HoleCycle::Bore {
                format!("G98 G86 Z{} R{} F{}", num(z), num(retract), num(feed))
            } else if op.tool_kind.like() == ToolKind::Tap {
                format!("G98 G84 Z{} R{} F{}", num(z), num(retract), num(feed))
            } else if op.peck > 1e-6 {
                format!("G98 G83 Z{} R{} Q{} F{}", num(z), num(retract), num(op.peck), num(feed))
            } else {
                format!("G98 G81 Z{} R{} F{}", num(z), num(retract), num(feed))
            };
            o.push_str(&cycle);
            o.push('\n');
            for h in plan.holes.iter().skip(1) {
                o.push_str(&format!("X{} Y{}\n", num(h[0]), num(h[1])));
            }
            o.push_str("G80\n");
            summary[*index] = Some((plan.holes.len() as f64 * plan.depths[0], o.lines().count() - lines_before));
            continue;
        }
        // ---- writing moves: lines, and arcs where the path is one ---------------------------
        let arcs = job.arcs;
        let moves = |o: &mut String, from: [f64; 2], pts: &[[f64; 2]], f: &mut Option<f64>| {
            let mut seq = Vec::with_capacity(pts.len() + 1);
            seq.push(from);
            seq.extend_from_slice(pts);
            let found = if arcs { fit_arcs(&seq, 0.02) } else { seq[1..].iter().map(|q| Move::Line(*q)).collect() };
            let mut at = from;
            for m in found {
                let (to, mut line) = match m {
                    Move::Line(to) => {
                        if (to[0] - at[0]).abs() < 5e-5 && (to[1] - at[1]).abs() < 5e-5 {
                            continue;
                        }
                        (to, format!("G1 X{} Y{}", num(to[0]), num(to[1])))
                    }
                    Move::Arc { to, centre, ccw } => (to, format!("{} X{} Y{} I{} J{}", if ccw { "G3" } else { "G2" }, num(to[0]), num(to[1]), num(centre[0] - at[0]), num(centre[1] - at[1]))),
                };
                if let Some(v) = f.take() {
                    line.push_str(&format!(" F{}", num(v)));
                }
                o.push_str(&line);
                o.push('\n');
                at = to;
            }
        };
        // once round a closed path from its first point, or along an open one
        let lap = |o: &mut String, pts: &[[f64; 2]], closed: bool, f: &mut Option<f64>| {
            let mut rest: Vec<[f64; 2]> = pts[1..].to_vec();
            if closed {
                rest.push(pts[0]);
            }
            moves(o, pts[0], &rest, f);
        };
        // down a closed path at a shallow angle, from its first point: writes the moves and
        // gives the path back starting from where the ramp ended
        let slope = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
        let ramp_feed = (feed + plunge) / 2.0;
        let ramp_round = |o: &mut String, pts: &[[f64; 2]], from: f64, to: f64| -> Vec<[f64; 2]> {
            let n = pts.len();
            let mut z = from;
            let mut f = Some(ramp_feed);
            let mut k = 0;
            // (never more than a few hundred turns, whatever the numbers)
            for _ in 0..n * 400 {
                let (a, b) = (pts[k % n], pts[(k + 1) % n]);
                let len = (b[0] - a[0]).hypot(b[1] - a[1]);
                let drop = len * slope;
                if len < 1e-9 {
                    k += 1;
                    continue;
                }
                let part = if z - drop <= to { ((z - to) / drop).clamp(0.0, 1.0) } else { 1.0 };
                let end = [a[0] + (b[0] - a[0]) * part, a[1] + (b[1] - a[1]) * part];
                z = (z - drop * part).max(to);
                o.push_str(&format!("G1 X{} Y{} Z{}", num(end[0]), num(end[1]), num(z)));
                if let Some(v) = f.take() {
                    o.push_str(&format!(" F{}", num(v)));
                }
                o.push('\n');
                if z <= to + 1e-9 {
                    // the path again, from here
                    let mut out = vec![end];
                    for q in 1..=n {
                        let v = pts[(k + q) % n];
                        if (v[0] - end[0]).hypot(v[1] - end[1]) > 1e-6 {
                            out.push(v);
                        }
                    }
                    return out;
                }
                k += 1;
            }
            pts.to_vec()
        };
        // down an open path: to and fro along its first stretch, a little lower each way,
        // ending back at its start. Returns false when the stretch is too short to ramp on.
        let ramp_to_and_fro = |o: &mut String, pts: &[[f64; 2]], from: f64, to: f64| -> bool {
            // the stretch to ramp on: along the path itself, up to four tool widths of it
            let mut leg = vec![pts[0]];
            let mut run = 0.0;
            for w in pts.windows(2) {
                let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                if run + len > 4.0 * op.diameter {
                    let part = (4.0 * op.diameter - run) / len.max(1e-9);
                    leg.push([w[0][0] + (w[1][0] - w[0][0]) * part, w[0][1] + (w[1][1] - w[0][1]) * part]);
                    run = 4.0 * op.diameter;
                    break;
                }
                leg.push(w[1]);
                run += len;
            }
            if run < 0.5 || from - to < 1e-9 {
                return false;
            }
            let mut z = from;
            let mut f = Some(ramp_feed);
            let mut at = 0usize;
            let mut forward = true;
            for _ in 0..100_000 {
                let next = if forward { at + 1 } else { at - 1 };
                let (p, q) = (leg[at], leg[next]);
                let len = (q[0] - p[0]).hypot(q[1] - p[1]);
                let drop = len * slope;
                let part = if drop > 1e-12 && z - drop <= to { ((z - to) / drop).clamp(0.0, 1.0) } else { 1.0 };
                let end = [p[0] + (q[0] - p[0]) * part, p[1] + (q[1] - p[1]) * part];
                z = (z - drop * part).max(to);
                if len > 1e-9 {
                    o.push_str(&format!("G1 X{} Y{} Z{}", num(end[0]), num(end[1]), num(z)));
                    if let Some(v) = f.take() {
                        o.push_str(&format!(" F{}", num(v)));
                    }
                    o.push('\n');
                }
                if z <= to + 1e-9 {
                    // back along the path to its start, now at depth
                    let back_from = if part >= 1.0 { next } else if forward { at } else { next };
                    for k in (0..=back_from).rev() {
                        if (leg[k][0] - end[0]).hypot(leg[k][1] - end[1]) > 1e-6 || k == 0 {
                            o.push_str(&format!("G1 X{} Y{}\n", num(leg[k][0]), num(leg[k][1])));
                        }
                    }
                    return true;
                }
                at = next;
                if at == leg.len() - 1 {
                    forward = false;
                } else if at == 0 {
                    forward = true;
                }
            }
            true
        };
        let mut length3 = 0.0;
        let mut hopped: Option<f64> = None;
        for (n, path) in plan.paths3.iter().enumerate() {
            let Some(start) = path.first() else { continue };
            match hopped.take() {
                // came across low: straight down from there
                Some(_) => o.push_str(&format!("G0 X{} Y{}\nG1 Z{} F{}\n", num(start[0]), num(start[1]), num(start[2]), num(plunge))),
                None => o.push_str(&format!("G0 X{} Y{}\nG0 Z{}\nG1 Z{} F{}\n", num(start[0]), num(start[1]), num(retract.max(start[2] + 1.0)), num(start[2]), num(plunge))),
            }
            let mut f = Some(feed);
            let mut at = *start;
            // the way down first, point to point; then, where the rest of the path is at one
            // height, its curves can be arcs
            let end_z = path[path.len() - 1][2];
            let mut tail = path.len() - 1;
            while tail > 0 && (path[tail - 1][2] - end_z).abs() < 1e-9 {
                tail -= 1;
            }
            if !(arcs && path.len() - tail > 3) {
                tail = path.len() - 1;
            }
            for q in path.iter().take(tail + 1).skip(1) {
                // only the words that change
                let mut line = String::from("G1");
                for (a, name) in ["X", "Y", "Z"].iter().enumerate() {
                    if (q[a] - at[a]).abs() > 5e-5 {
                        line.push_str(&format!(" {}{}", name, num(q[a])));
                    }
                }
                if line.len() == 2 {
                    continue;
                }
                if let Some(v) = f.take() {
                    line.push_str(&format!(" F{}", num(v)));
                }
                o.push_str(&line);
                o.push('\n');
                length3 += ((q[0] - at[0]).powi(2) + (q[1] - at[1]).powi(2) + (q[2] - at[2]).powi(2)).sqrt();
                at = *q;
            }
            if tail + 1 < path.len() {
                let flat: Vec<[f64; 2]> = path.iter().skip(tail + 1).map(|q| [q[0], q[1]]).collect();
                moves(&mut o, [at[0], at[1]], &flat, &mut f);
                for q in path.iter().skip(tail + 1) {
                    length3 += (q[0] - at[0]).hypot(q[1] - at[1]);
                    at = *q;
                }
            }
            // on to the next: low where that is known to be clear, else up and out
            let hop = plan.hops.get(n).copied().flatten().filter(|h| n + 1 < plan.paths3.len() && *h < retract - 0.25 && *h >= at[2]);
            match hop {
                Some(h) => {
                    o.push_str(&format!("G0 Z{}\n", num(h)));
                    hopped = Some(h);
                }
                // (up over whatever holds the stock, where that stands higher than the retract height)
                None => o.push_str(&format!("G0 Z{}\n", num(travel.max(at[2] + 1.0)))),
            }
        }
        let z_of = |k: usize| job.top - plan.depths[k];
        let above = |k: usize| if k == 0 { job.top } else { job.top - plan.depths[k - 1] };
        if op.kind == OpKind::Pocket {
            // level by level: every ring at one depth before going deeper
            for k in 0..plan.depths.len() {
                for (n, path) in plan.paths.iter().enumerate() {
                    o.push_str(&format!("G0 X{} Y{}\nG0 Z{}\n", num(path.pts[0][0]), num(path.pts[0][1]), num(retract)));
                    let mut f = Some(feed);
                    if op.ramp && path.closed {
                        // down to where the level above was cut, then round and down
                        o.push_str(&format!("G1 Z{} F{}\n", num(above(k)), num(plunge)));
                        let from_here = ramp_round(&mut o, &path.pts, above(k), z_of(k));
                        lap(&mut o, &from_here, true, &mut f);
                    } else if (op.ramp || plan.ramp_in.get(n) == Some(&true)) && path.pts.len() > 1 {
                        o.push_str(&format!("G1 Z{} F{}\n", num(above(k)), num(plunge)));
                        if !ramp_to_and_fro(&mut o, &path.pts, above(k), z_of(k)) {
                            o.push_str(&format!("G1 Z{} F{}\n", num(z_of(k)), num(plunge)));
                        }
                        lap(&mut o, &path.pts, path.closed, &mut f);
                    } else {
                        o.push_str(&format!("G1 Z{} F{}\n", num(z_of(k)), num(plunge)));
                        lap(&mut o, &path.pts, path.closed, &mut f);
                    }
                    o.push_str(&format!("G0 Z{}\n", num(travel)));
                }
            }
        } else {
            // path by path: all the way down one outline before moving to the next
            for (n, path) in plan.paths.iter().enumerate() {
                let lead = plan.leads.get(n).copied().flatten().filter(|_| path.closed);
                let comp = plan.comp_leads.get(n).copied().flatten().filter(|_| path.closed);
                let first = comp.map_or(lead.map_or(path.pts[0], |l| l.from), |c| c.0);
                o.push_str(&format!("G0 X{} Y{}\nG0 Z{}\n", num(first[0]), num(first[1]), num(retract)));
                let mut pts = path.pts.clone();
                for k in 0..plan.depths.len() {
                    let mut f = Some(feed);
                    if let Some((from, to)) = comp {
                        // down clear of the part, onto the path along a straight with the control's
                        // compensation coming on (tool to the left: climb milling), round, and off
                        // along another with it going off
                        if k > 0 {
                            o.push_str(&format!("G1 X{} Y{} F{}\n", num(from[0]), num(from[1]), num(feed)));
                        }
                        o.push_str(&format!("G1 Z{} F{}\n", num(z_of(k)), num(plunge)));
                        o.push_str(&format!("G41 D{} G1 X{} Y{} F{}\n", op.tool, num(pts[0][0]), num(pts[0][1]), num(feed)));
                        f = None;
                        lap(&mut o, &pts, true, &mut f);
                        o.push_str(&format!("G40 G1 X{} Y{}\n", num(to[0]), num(to[1])));
                    } else if let Some(l) = lead {
                        // in on an arc from off the part, round, and off on another
                        if k > 0 {
                            o.push_str(&format!("G1 X{} Y{} F{}\n", num(l.from[0]), num(l.from[1]), num(feed)));
                        }
                        o.push_str(&format!("G1 Z{} F{}\n", num(z_of(k)), num(plunge)));
                        o.push_str(&format!("G3 X{} Y{} I{} J{} F{}\n", num(pts[0][0]), num(pts[0][1]), num(l.centre[0] - l.from[0]), num(l.centre[1] - l.from[1]), num(feed)));
                        f = None;
                        lap(&mut o, &pts, true, &mut f);
                        o.push_str(&format!("G3 X{} Y{} I{} J{}\n", num(l.to[0]), num(l.to[1]), num(l.centre[0] - pts[0][0]), num(l.centre[1] - pts[0][1])));
                    } else if op.ramp && path.closed {
                        if k == 0 {
                            o.push_str(&format!("G1 Z{} F{}\n", num(above(0)), num(plunge)));
                        }
                        pts = ramp_round(&mut o, &pts, above(k), z_of(k));
                        lap(&mut o, &pts, true, &mut f);
                    } else {
                        if k > 0 && !path.closed {
                            // back to the start of an open path, above the work
                            o.push_str(&format!("G0 Z{}\nG0 X{} Y{}\n", num(travel), num(pts[0][0]), num(pts[0][1])));
                            // (and, from up over what holds the stock, down again at rapid to just above it)
                            if travel > retract + 1e-9 {
                                o.push_str(&format!("G0 Z{}\n", num(retract)));
                            }
                        }
                        if (op.ramp || plan.ramp_in.get(n) == Some(&true)) && pts.len() > 1 {
                            // an open path: to and fro down its first stretch
                            o.push_str(&format!("G1 Z{} F{}\n", num(above(k)), num(plunge)));
                            if !ramp_to_and_fro(&mut o, &pts, above(k), z_of(k)) {
                                o.push_str(&format!("G1 Z{} F{}\n", num(z_of(k)), num(plunge)));
                            }
                        } else {
                            o.push_str(&format!("G1 Z{} F{}\n", num(z_of(k)), num(plunge)));
                        }
                        lap(&mut o, &pts, path.closed, &mut f);
                    }
                }
                o.push_str(&format!("G0 Z{}\n", num(travel)));
            }
        }
        o.push_str(&format!("G0 Z{}\n", num(clear)));
        let length: f64 = plan
            .paths
            .iter()
            .map(|p| {
                let n = p.pts.len();
                let last = if p.closed { n } else { n.saturating_sub(1) };
                (0..last).map(|i| ((p.pts[i][0] - p.pts[(i + 1) % n][0]).powi(2) + (p.pts[i][1] - p.pts[(i + 1) % n][1]).powi(2)).sqrt()).sum::<f64>()
            })
            .sum::<f64>()
            * plan.depths.len() as f64;
        summary[*index] = Some((length + length3, o.lines().count() - lines_before));
    }
    if open {
        o.push_str(stations::CLOSE);
        o.push('\n');
    }
    if many {
        // (every toolpath is made at every station: so far along, and near enough so many lines. The marks, and
        // one of the two ways to the first point, are not lines of the program)
        for (k, done) in summary.iter_mut().enumerate() {
            if let (Some((length, lines)), false) = (done.as_mut(), matches!(job.ops[k].kind, OpKind::ToolSet | OpKind::Probe)) {
                *length *= stations.len() as f64;
                *lines = lines.saturating_sub(6) * stations.len();
            }
        }
        // (the tool is put away when the last station is done: see `stations::expand`)
        o.push_str(stations::END);
        o.push('\n');
        // the stations are side by side on the table: the tool goes as far as the farthest of them
        if reach.0[0] <= reach.1[0] {
            for a in 0..2 {
                reach.0[a] += stations.iter().map(|s| s.1[a]).fold(0.0, f64::min);
                reach.1[a] += stations.iter().map(|s| s.1[a]).fold(0.0, f64::max);
            }
        }
    } else if in_spindle.is_some() {
        if job.rotary != RotaryAxes::None {
            // everything square again before going home
            o.push_str(&format!("G0 Z{}\nG0 A0.{}\n", num(safe_turn), if job.rotary == RotaryAxes::Five { " C0." } else { "" }));
        }
        leave_tool(&mut o);
    }
    // ---- does the job fit the machine? ------------------------------------------------------
    if let (Some((lo, hi)), true) = (job.envelope(), reach.0[0] <= reach.1[0]) {
        let axis = ["X", "Y", "Z"];
        for a in 0..3 {
            if reach.0[a] < lo[a] - 1e-6 {
                notes.push(if a == 2 { format!("Machine: the tool goes {:.1} mm below the table", lo[a] - reach.0[a]) } else { format!("Machine: the job runs {:.1} mm past the low end of the {} travel", lo[a] - reach.0[a], axis[a]) });
            }
            if reach.1[a] > hi[a] + 1e-6 && !(a == 2 && job.machine.head_on) {
                notes.push(if a == 2 { format!("Machine: the clearance height is {:.1} mm above the top of the Z travel", reach.1[a] - hi[a]) } else { format!("Machine: the job runs {:.1} mm past the high end of the {} travel", reach.1[a] - hi[a], axis[a]) });
            }
        }
    }
    o.push_str("M30\n%\n");
    let leave = {
        let mut l = String::new();
        leave_tool(&mut l);
        l
    };
    let spec = stations::Spec { stations: &stations, moved, by_part: job.stations_order == StationsOrder::ByPart, leave: &leave };
    // ---- the spindle head, taken through the program ---------------------------------------
    // (a toolpath with the tool leaning keeps no reach of its own: the program is followed all the same)
    if job.machine.on && (job.machine.head_on || job.machine.vice) && (reach.0[0] <= reach.1[0] || job.rotary != RotaryAxes::None) {
        // (on a rotary setup the height the part turns at is the one that counts as going home)
        // (with stations: through the program as it goes on the table, every station where it is, whichever way
        // the program gets to them)
        let on_the_table;
        let followed: &str = if many {
            on_the_table = stations::expand(&o, &stations::Spec { moved: true, ..spec });
            &on_the_table
        } else {
            &o
        };
        notes.extend(machine::check(job, followed, if job.rotary == RotaryAxes::None { reach.1[2] } else { safe_turn.max(reach.1[2]) - 1e-3 }, model_map.as_ref()));
    }
    if job.post.control == output::Control::Grbl && ops.iter().any(|(_, op)| op.kind == OpKind::Contour && op.comp != CutComp::Computed && op.side != Side::On && op.chamfer <= 1e-6 && op.tabs == 0) {
        notes.push("Grbl has no cutter compensation (G41): set the Contour's Tool radius to In the program".into());
    }
    if !job.post.cycles && ops.iter().any(|(_, op)| op.kind == OpKind::Drill && op.tool_kind.like() == ToolKind::Tap) {
        notes.push("Tapping needs a tapping cycle, which this control's post does not use: the tap is fed straight in and out".into());
    }
    // ---- feeds set from what each move takes off, if asked for -----------------------------
    let mut gain = None;
    if job.feed_opt.on {
        match feeds::optimise(&o, job) {
            Ok((text, g)) => {
                o = text;
                gain = Some(g);
            }
            Err(why) => notes.push(why),
        }
    }
    // ---- moves cut more than once, written once and called -----------------------------------
    if job.post.subs && many && moved {
        notes.push("Sub-programs are not written while the stations are reached by moving the coordinates: each part's moves are its own. With a work offset each they are".into());
    } else if job.post.subs {
        if matches!(job.post.control, output::Control::Fanuc | output::Control::Mach) {
            o = subs::factor(&o, (job.program + 1).min(9000), 4).0;
        } else {
            notes.push(format!("Sub-programs are written for Fanuc, Haas and Mach controls only: {} gets the program in full", job.post.control.name()));
        }
    }
    // ---- and the whole of it again at every station ------------------------------------------
    if many {
        o = stations::expand(&o, &spec);
        // (what optimising saved, it saved at every one of them)
        if let Some(g) = gain.as_mut() {
            let parts = stations.len();
            (g.before, g.after, g.changed) = (g.before * parts as f64, g.after * parts as f64, g.changed * parts);
        }
    }
    Posted { text: output::finish(&o, job), notes, summary, gain }
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_zero_goes_to_a_picked_point_and_stays_on_the_part() {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[10.0, 20.0], [110.0, 20.0], [110.0, 80.0], [10.0, 80.0]], closed: true, ..Default::default() });
        j.stock.thickness = 10.0;
        j.place();
        // the far right corner of the plate, as it stands, becomes X0 Y0, and 4 mm down becomes Z0
        j.zero_at([110.0, 80.0, -4.0], true, true);
        j.place();
        let at = j.to_placed([110.0, 80.0]);
        assert!(at[0].abs() < 1e-9 && at[1].abs() < 1e-9, "{:?}", at);
        assert!((j.top - 4.0).abs() < 1e-9, "{}", j.top);
        assert_eq!((j.placement.origin, j.placement.zero), (OriginXY::Picked, ZeroZ::Picked));
        // turned a quarter and turned over, the same corner of the part is still the zero
        j.placement.turn = 90.0;
        j.placement.up = Up::Bottom;
        j.place();
        let at = j.to_placed([110.0, 80.0]);
        assert!(at[0].abs() < 1e-9 && at[1].abs() < 1e-9, "{:?}", at);
        // a point picked where the part now stands goes back to where it was drawn
        let back = j.to_drawn3([0.0, 0.0, 0.0]);
        assert!((back[0] - 110.0).abs() < 1e-9 && (back[1] - 80.0).abs() < 1e-9, "{:?}", back);
        // Z alone: X0 Y0 is left where it was
        let mut k = Job::default();
        k.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [50.0, 0.0], [50.0, 30.0], [0.0, 30.0]], closed: true, ..Default::default() });
        k.place();
        k.zero_at([25.0, 15.0, -2.0], false, true);
        k.place();
        assert_eq!(k.placement.origin, OriginXY::AsDrawn);
        assert!((k.top - 2.0).abs() < 1e-9 && k.to_placed([0.0, 0.0])[0].abs() < 1e-9);
    }

    #[test]
    fn the_axes_turn_about_themselves_and_line_up_with_an_edge() {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.place();
        // about Z: the axes a quarter turn counter-clockwise is the part a quarter turn clockwise
        j.rotate_axes(2, 1).unwrap();
        assert!((j.placement.turn - 270.0).abs() < 1e-9);
        j.place();
        let at = j.to_placed([100.0, 0.0]);
        assert!(at[0].abs() < 1e-9 && (at[1] + 100.0).abs() < 1e-9, "{:?}", at);
        // a flat drawing can be turned right over about X or Y, and not by a quarter
        assert!(j.rotate_axes(0, 1).is_err());
        j.placement.turn = 0.0;
        j.rotate_axes(1, 2).unwrap();
        assert_eq!((j.placement.up, j.placement.turn), (Up::Bottom, 0.0));
        j.rotate_axes(0, 2).unwrap();
        assert_eq!(j.placement.up, Up::Top);
        assert!((j.placement.turn - 180.0).abs() < 1e-9, "{}", j.placement.turn);
        // with a model, four quarter turns about X bring every side up in turn and come back
        let mut m = Job::default();
        m.geometry = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut seen = Vec::new();
        for _ in 0..4 {
            m.rotate_axes(0, 1).unwrap();
            seen.push(m.placement.up);
        }
        assert_eq!(m.placement.up, Up::Top);
        assert!(m.placement.turn.abs() < 1e-9, "{}", m.placement.turn);
        assert!(seen.contains(&Up::Front) && seen.contains(&Up::Back) && seen.contains(&Up::Bottom), "{:?}", seen);
        // by an odd angle about Z, then about X: no side is squarely up, and it says so
        m.placement.turn = 30.0;
        assert!(m.rotate_axes(0, 1).is_err());
        // an edge lying at 30 degrees is brought along X by turning the part back 30, along Y by 60 the other way
        let mut k = Job::default();
        let (c, s) = (30f64.to_radians().cos(), 30f64.to_radians().sin());
        assert!((k.align_axis([0.0, 0.0, 0.0], [10.0 * c, 10.0 * s, 0.0], false).unwrap() + 30.0).abs() < 1e-9);
        assert!((k.placement.turn - 330.0).abs() < 1e-9);
        k.placement.turn = 0.0;
        assert!((k.align_axis([10.0 * c, 10.0 * s, 0.0], [0.0, 0.0, 0.0], true).unwrap() - 60.0).abs() < 1e-9);
        assert!(k.align_axis([0.0, 0.0, 0.0], [0.0, 0.0, 5.0], false).is_err());
    }

    #[test]
    fn clamps_stay_out_of_the_stock_and_a_vise_bears_on_its_sides() {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.stock.thickness = 20.0;
        j.place();
        let (slo, shi) = j.stock_box.unwrap();
        // a strap on top of the stock is not in it, however far over it lies
        j.clamps.push(Clamp { at: [40.0, 20.0], ..Default::default() });
        assert!(!j.clamp_in_stock(&j.clamps[0]) && !j.settle_clamp(0));
        // reaching down beside the stock is well; reaching down into it is not, and it is pushed out the near way
        j.clamps[0] = Clamp { at: [shi[0], 20.0], drop: 15.0, ..Default::default() };
        assert!(!j.clamp_in_stock(&j.clamps[0]));
        j.clamps[0].at[0] = shi[0] - 4.0;
        assert!(j.clamp_in_stock(&j.clamps[0]) && j.settle_clamp(0));
        assert!((j.clamps[0].at[0] - shi[0]).abs() < 1e-9 && !j.clamp_in_stock(&j.clamps[0]));
        // deep inside, the short way out is up: it becomes a strap on the top
        j.clamps[0] = Clamp { at: [40.0, 20.0], drop: 3.0, ..Default::default() };
        assert!(j.settle_clamp(0) && j.clamps[0].drop == 0.0);
        // a vise: two jaws against the front and back, their tops 10 mm above the underside of the stock
        // (plain jaws hold by 12 mm, or half the height of thinner stock)
        j.clamps.clear();
        let id = j.add_vise(false, Jaw::Plain);
        assert_eq!(j.clamps.len(), 2);
        let (flo, fhi) = j.clamps[0].span(j.top);
        let (mlo, _) = j.clamps[1].span(j.top);
        assert!((fhi[1] - slo[1]).abs() < 1e-9 && (mlo[1] - shi[1]).abs() < 1e-9, "{:?} {:?}", fhi, mlo);
        assert!((fhi[2] - (slo[2] + 10.0)).abs() < 1e-9 && flo[2] < slo[2] && flo[0] < slo[0]);
        assert!((j.vise_grip(id) - 10.0).abs() < 1e-9);
        assert!(!j.clamp_in_stock(&j.clamps[0]) && !j.clamp_in_stock(&j.clamps[1]));
        // one jaw made thicker, wider and moved along: the other follows, and both still bear on the stock
        j.clamps[1].size = [70.0, 40.0];
        j.clamps[1].at[0] = -3.0;
        j.clamps[1].at[1] += 9.0;
        j.sync_vise(1);
        assert_eq!((j.clamps[0].size, j.clamps[0].at[0]), ([70.0, 40.0], -3.0));
        assert!((j.clamps[0].span(j.top).1[1] - slo[1]).abs() < 1e-9 && (j.clamps[1].at[1] - shi[1]).abs() < 1e-9);
        // step jaws: the stock sits on a 3 mm step and is held by 3 mm; grip jaws bite 1.5 mm
        j.set_jaws(id, Jaw::Step);
        assert!((j.vise_grip(id) - 3.0).abs() < 1e-9 && j.clamps.iter().all(|c| c.jaw == Jaw::Step && c.ledge == 3.0));
        let (steps, teeth) = j.jaw_marks();
        assert!(steps.len() == 2 && teeth.is_empty());
        // (the fixed jaw's step reaches in under the front of the stock, up to its underside)
        assert!((steps[0].0[1] - slo[1]).abs() < 1e-9 && (steps[0].1[1] - slo[1] - 3.0).abs() < 1e-9 && (steps[0].1[2] - slo[2]).abs() < 1e-9);
        j.set_jaws(id, Jaw::Grip);
        assert!((j.vise_grip(id) - 1.5).abs() < 1e-9 && j.jaw_marks().1.len() == 2);
        // left and right, as a second vise; and a jaw taken away takes its partner with it
        let second = j.add_vise(true, Jaw::Plain);
        assert!(second == id + 1 && j.clamps[2].name.starts_with("Vise 2") && (j.clamps[2].span(j.top).1[0] - slo[0]).abs() < 1e-9);
        j.remove_clamp(3);
        assert!(j.clamps.len() == 2 && j.clamps.iter().all(|c| c.vise == id));
        // a facing pass goes over the jaws without a word
        j.ops.push(Op { depth: 2.0, ..Op::new(OpKind::Face) });
        assert!(!post(&j).notes.iter().any(|n| n.contains("runs into")), "{:?}", post(&j).notes);
    }

    #[test]
    fn tools_keep_their_distance_and_fixtures_and_kept_devices_go_on() {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.stock.thickness = 20.0;
        j.place();
        let (slo, shi) = j.stock_box.unwrap();
        // a contour round the plate with a 6 mm cutter passes 3 mm outside it; a clamp 5 mm off the edge is 2 mm clear
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        j.clamps.push(Clamp { at: [shi[0] + 8.0, 20.0], drop: 10.0, ..Default::default() });
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // asked to keep 1 mm away it still passes; asked for 3 mm it does not, and the note says how near it would come
        j.hold_clear = 1.0;
        assert!(post(&j).notes.is_empty());
        j.hold_clear = 3.0;
        let notes = post(&j).notes;
        assert!(notes.len() == 1 && notes[0].contains("lifts over Clamp"), "{:?}", notes);
        j.collide.avoid = false;
        let notes = post(&j).notes;
        assert!(notes.len() == 1 && notes[0].contains("would come within 3 mm of Clamp"), "{:?}", notes);
        j.collide.avoid = true;
        // a fixture plate under the stock: a cut right through comes down to it and is let pass, however far
        // the tool is to keep away; a hole drilled deeper than the stock is not
        j.clamps.clear();
        j.add_fixture_plate(None, 15.0);
        let (plo, phi) = j.clamps[0].span(j.top);
        assert!((phi[2] - slo[2]).abs() < 1e-9 && (plo[2] - (slo[2] - 15.0)).abs() < 1e-9 && plo[0] < slo[0] && phi[0] > shi[0]);
        assert!(j.clamps[0].fixture && !j.clamp_in_stock(&j.clamps[0]));
        j.ops[0].depth = 20.0;
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        j.ops[0].depth = 22.0;
        assert!(post(&j).notes.iter().any(|n| n.contains("Fixture plate 1")), "{:?}", post(&j).notes);
        // from the library: a vise with its own jaw length and step, a clamp, and a plate; and back again
        j.clamps.clear();
        j.hold_clear = 0.0;
        let kept = HoldItem::starters();
        let step = kept.iter().find(|k| k.name == "150 mm vise, step jaws").unwrap();
        j.add_held(step);
        assert!(j.clamps.len() == 2 && j.clamps.iter().all(|c| c.size == [150.0, 25.0] && c.jaw == Jaw::Step));
        assert!((j.vise_grip(j.clamps[0].vise) - 3.0).abs() < 1e-9 && (j.clamps[0].at[0] - (50.0 - 75.0)).abs() < 1e-9);
        assert!((j.clamps[0].span(j.top).1[1] - slo[1]).abs() < 1e-9);
        let back = j.held_item(0, "Mine").unwrap();
        assert_eq!((back.kind, back.size, back.jaw, back.ledge), (1, [150.0, 25.0], Jaw::Step, 3.0));
        assert!((back.grip - 3.0).abs() < 1e-9);
        j.add_held(kept.iter().find(|k| k.kind == 0 && k.drop > 0.0).unwrap());
        assert!(!j.clamp_in_stock(j.clamps.last().unwrap()));
        assert!(kept.iter().find(|k| k.kind == 0 && k.drop > 0.0).unwrap().more().starts_with("beside the stock"));
        j.add_held(kept.iter().find(|k| k.name == "Fixture plate 200 x 150 x 20").unwrap());
        let plate = j.held_item(j.clamps.len() - 1, "Plate").unwrap();
        assert_eq!((plate.kind, plate.size, plate.group.as_str()), (2, [200.0, 150.0], HoldItem::OWN));
        assert!((plate.height - 20.0).abs() < 1e-9);
        // the standard set: every name once, every item under a heading, the common sizes there
        let mut names: Vec<&str> = kept.iter().map(|k| k.name.as_str()).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), kept.len());
        assert!(kept.len() >= 30 && kept.iter().all(|k| !k.group.is_empty()), "{}", kept.len());
        for name in ["75 mm vise, plain jaws", "200 mm vise, plain jaws", "125 mm vise, grip jaws", "Self-centring vise 125 mm", "Strap clamp M12, 30 x 100", "Step clamp M16, 45 x 150", "Edge clamp M10, low profile", "Toggle clamp, medium", "Fixture plate 400 x 300 x 25"] {
            assert!(kept.iter().any(|k| k.name == name), "{}", name);
        }
        // an older library: its old starters give way, what the user kept stays and gets a heading, the rest is added once
        let mut old = vec![
            HoldItem { name: "Strap clamp 20 x 60".into(), ..Default::default() },
            HoldItem { name: "150 mm vise, step jaws".into(), kind: 1, size: [150.0, 25.0], jaw: Jaw::Step, grip: 4.0, ledge: 3.0, ..Default::default() },
            HoldItem { name: "My big clamp".into(), size: [50.0, 200.0], ..Default::default() },
        ];
        let added = HoldItem::restore(&mut old);
        assert_eq!(old.len(), kept.len() + 1);
        assert_eq!(added, kept.len() - 1);
        assert!(!old.iter().any(|h| h.name == "Strap clamp 20 x 60"));
        let mine = old.iter().find(|h| h.name == "My big clamp").unwrap();
        assert_eq!(mine.group, HoldItem::OWN);
        // (the one of the standard names the user had changed keeps their figures)
        let step = old.iter().find(|h| h.name == "150 mm vise, step jaws").unwrap();
        assert!((step.grip - 4.0).abs() < 1e-9 && step.group == "Machine vises, step jaws");
        assert_eq!(HoldItem::restore(&mut old), 0);
    }

    #[test]
    fn setups_are_added_on_a_chosen_or_a_free_offset() {
        let mut j = Job::default();
        j.store_setup();
        assert_eq!(j.free_offset(), Some(55));
        // another setup in the same offset, then one on the next free
        j.add_setup_on(54);
        assert_eq!((j.setups.len(), j.active, j.wcs, j.setups[1].wcs), (2, 1, 54, 54));
        assert_eq!(j.free_offset(), Some(55));
        let free = j.free_offset().unwrap();
        j.add_setup_on(free);
        assert_eq!((j.setups.len(), j.wcs), (3, 55));
        // an offset changed in hand counts as used, before it is stored
        j.wcs = 57;
        assert_eq!(j.free_offset(), Some(55));
        for w in [55, 56, 58, 59] {
            j.add_setup_on(w);
        }
        assert_eq!(j.free_offset(), None);
    }

    use super::*;

    fn rect(x0: f64, y0: f64, x1: f64, y1: f64) -> Chain {
        Chain { pts: vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]], closed: true }
    }

    fn job(ops: Vec<Op>) -> Job {
        let mut g = Geometry::default();
        g.chains.push(rect(0.0, 0.0, 60.0, 40.0));
        let mut circle = Vec::new();
        for k in 0..64 {
            let a = k as f64 / 64.0 * std::f64::consts::TAU;
            circle.push([30.0 + 4.0 * a.cos(), 20.0 + 4.0 * a.sin()]);
        }
        g.holes.push(Hole { at: [30.0, 20.0], diameter: 8.0, chain: Some(1) });
        g.chains.push(Chain { pts: circle, closed: true });
        Job { geometry: g, ops, ..Default::default() }
    }

    #[test]
    fn numbers_keep_their_decimal_point() {
        assert_eq!(num(10.0), "10.");
        assert_eq!(num(-2.5), "-2.5");
        assert_eq!(num(0.00001), "0.");
        assert_eq!(num(1.23456), "1.2346");
    }

    #[test]
    fn an_outside_contour_stands_off_by_the_tool_radius() {
        let mut op = Op::new(OpKind::Contour);
        op.chains = vec![0];
        let j = job(vec![op.clone()]);
        let p = plan(&op, &j.geometry);
        assert_eq!(p.paths.len(), 1, "{:?}", p.note);
        let path = &p.paths[0];
        assert!(path.closed);
        // every point is a tool radius from the rectangle, corners rolled round
        for q in &path.pts {
            let d = j.geometry.chains[0].distance(*q);
            assert!((d - 3.0).abs() < 0.03, "{d}");
        }
        // clockwise: climb milling round the outside
        assert!(Chain { pts: path.pts.clone(), closed: true }.area() < 0.0);
        assert_eq!(p.depths, vec![2.5, 5.0]);
    }

    #[test]
    fn a_pocket_clears_inside_and_leaves_the_island() {
        let mut op = Op::new(OpKind::Pocket);
        op.chains = vec![0, 1];
        let j = job(vec![op.clone()]);
        let p = plan(&op, &j.geometry);
        assert!(p.paths.len() >= 4, "{}", p.paths.len());
        for path in &p.paths {
            for q in &path.pts {
                // inside the rectangle, outside the circle, never closer than the tool radius
                assert!(q[0] > 2.9 && q[0] < 57.1 && q[1] > 2.9 && q[1] < 37.1, "{q:?}");
                assert!(((q[0] - 30.0).powi(2) + (q[1] - 20.0).powi(2)).sqrt() > 6.9, "{q:?}");
            }
        }
        // a tool too big for the gap leaves nothing to do, and says so
        op.diameter = 50.0;
        assert!(plan(&op, &j.geometry).note.is_some());
    }

    #[test]
    fn the_posted_program_checks_clean_and_drills_the_hole() {
        let mut contour = Op::new(OpKind::Contour);
        contour.chains = vec![0];
        let mut drill = Op::new(OpKind::Drill);
        drill.tool = 2;
        let j = job(vec![Op::new(OpKind::Face), contour, drill]);
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = posted.text;
        assert!(text.contains("( T1 | 6 MM END MILL | H1 | TOOL DIA. - 6. )"));
        assert!(text.contains("T2 M6"));
        assert!(text.contains("G98 G83 Z-10. R2. Q2.5 F150."));
        assert!(text.ends_with("M30\n%\n"));
        // the editor's own checker has nothing to say about it
        let a = crate::gcode::analyze(&text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert_eq!(a.stats.tools, vec![1, 2]);
    }

    #[test]
    fn a_job_survives_saving() {
        let j = job(vec![Op::new(OpKind::Pocket)]);
        let back: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap()).unwrap();
        // (coordinates may differ in their last digit after a trip through text)
        assert_eq!(back.ops, j.ops);
        assert_eq!(back.geometry.holes, j.geometry.holes);
        assert_eq!(back.geometry.chains.len(), 2);
        assert_eq!(post(&back).text.lines().count(), post(&j).text.lines().count());
    }
}

#[cfg(test)]
mod zero_tests {
    use super::*;

    /// The zero put on the middle of a hole of the sample plate: its drilling is at X0 Y0 to the last figure.
    #[test]
    fn a_zero_on_a_hole_is_at_its_very_centre() {
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/samples/plate.dxf");
        let (geometry, top) = read_file("dxf", &std::fs::read(file).unwrap()).unwrap();
        for k in 0..geometry.holes.len() {
            let mut j = Job { geometry: geometry.clone(), top, ..Default::default() };
            j.place();
            let (at, chain) = (j.geometry.holes[k].at, j.geometry.holes[k].chain.unwrap());
            let (lo, hi) = j.geometry.box_round(chain).unwrap();
            assert!((hi[0] - lo[0] - 6.0).abs() < 1e-9 && (hi[1] - lo[1] - 6.0).abs() < 1e-9, "{lo:?} {hi:?}");
            let middle = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0, j.top];
            assert!((middle[0] - at[0]).abs() < 1e-9 && (middle[1] - at[1]).abs() < 1e-9);
            j.zero_at(middle, true, false);
            j.place();
            j.ops = vec![Op { diameter: 6.0, ..Op::new(OpKind::Drill) }];
            let text = post(&j).text;
            assert!(text.lines().any(|l| l.contains("X0. Y0.")) && !text.contains("0.0024"), "{text}");
        }
        // an outline that is no circle has the box round its points
        let mut g = Geometry::default();
        let r = g.add_rect([1.0, 2.0], [30.0, 10.0], 0.0);
        assert_eq!(g.box_round(r), Some(([1.0, 2.0], [31.0, 12.0])));
    }
}

#[cfg(test)]
mod tool_tests {
    use super::*;
    use crate::stock::{LibraryTool, ToolKind};

    #[test]
    fn a_toolpath_takes_a_tool_a_size_and_a_kind() {
        let mut op = Op { tool: 4, ..Op::new(OpKind::Drill) };
        op.set_diameter(6.0);
        assert_eq!((op.diameter, op.tool_name.as_str()), (6.0, "6 mm drill"));
        op.set_tool_kind(ToolKind::Flat);
        assert_eq!((op.tool_kind, op.tool_name.as_str()), (ToolKind::Flat, "6 mm end mill"));
        // a name that does not say what kind it is stays as it is
        op.tool_name = "My 6 mm favourite".into();
        op.set_tool_kind(ToolKind::Ball);
        assert_eq!(op.tool_name, "My 6 mm favourite");
        // a tool from the library, with all that is known of it, under the number the toolpath has
        let mut bull = LibraryTool::new("10 mm bull nose R1", 10.0, ToolKind::BullNose);
        bull.shape.corner = 1.0;
        op.take_tool(&bull);
        assert_eq!((op.tool, op.diameter, op.corner_radius, op.tool_name.as_str()), (4, 10.0, 1.0, "10 mm bull nose R1"));
        assert_eq!((op.flute_len, op.stickout), (bull.body.flute_len, bull.body.stickout));
        op.set_tool_kind(ToolKind::Flat);
        assert_eq!(op.corner_radius, 0.0);
    }
}

#[cfg(test)]
mod sample_tests {
    use super::*;

    /// Numbers out of all reason, in a drawing or in a toolpath, are turned away with the reason, and take no
    /// time or memory: each of these once asked for gigabytes.
    #[test]
    fn numbers_out_of_all_reason_are_turned_away() {
        let plate = || {
            let mut j = Job { geometry: dxf::parse(include_str!("../../samples/plate.dxf")).unwrap(), ops: vec![Op::new(OpKind::Face), Op::new(OpKind::Pocket)], ..Default::default() };
            j.place();
            j
        };
        // a sound job is not turned away
        assert!(plate().out_of_reason().is_none() && post(&plate()).notes.is_empty());
        // a stray point a kilometre off
        let mut j = plate();
        j.geometry.chains[0].pts[0][0] = 1.0e6;
        assert!(j.out_of_reason().is_some_and(|w| w.contains("1000 m")), "{:?}", j.out_of_reason());
        let p = post(&j);
        assert!(p.text.is_empty() && p.notes.len() == 1 && p.summary == vec![None, None], "{:?}", p.notes);
        // a number that is not a number
        let mut j = plate();
        j.geometry.holes[0].at[1] = f64::NAN;
        assert!(post(&j).text.is_empty());
        // a pocket a kilometre deep; one of a million passes; a tool of no size, and one a kilometre across
        for (what, change) in [("deep", (|o: &mut Op| o.depth = 1.0e6) as fn(&mut Op)), ("passes", |o| { o.depth = 50.0; o.step_down = 0.00002 }), ("Diameter", |o| o.diameter = 0.0), ("Diameter", |o| o.diameter = 1.0e6)] {
            let mut j = plate();
            change(&mut j.ops[1]);
            let began = std::time::Instant::now();
            let p = post(&j);
            assert!(began.elapsed().as_secs() < 5, "{what}: took {:?}", began.elapsed());
            assert!(p.notes.iter().any(|n| n.contains("out of all reason") && n.contains(what)), "{what}: {:?}", p.notes);
            // (the toolpath that is sound is still posted)
            assert!(p.summary[0].is_some() && p.summary[1].is_none(), "{what}: {:?}", p.summary);
        }
        // a pocket repeated 200 times each way and 360 times round a point: fourteen million copies of it.
        // (Found by the walk-through on 2026-12-06: the window lets each of those be typed, and the program of
        // millions of lines that came of it took gigabytes.)
        let mut j = plate();
        (j.ops[1].rep_x, j.ops[1].rep_y, j.ops[1].rep_round) = (200, 200, 360);
        let began = std::time::Instant::now();
        let p = post(&j);
        assert!(began.elapsed().as_secs() < 5, "copies: took {:?}", began.elapsed());
        assert!(p.notes.iter().any(|n| n.contains("out of all reason") && n.contains("Repeat") && n.contains("14400000 copies")), "{:?}", p.notes);
        assert!(p.summary[0].is_some() && p.summary[1].is_none() && p.text.len() < 100_000, "{:?} {}", p.summary, p.text.len());
        // a pocket 500 mm deep in a thousand levels, each of passes a hair apart
        let mut j = plate();
        (j.ops[1].depth, j.ops[1].step_down, j.ops[1].step_over) = (500.0, 0.5, 0.05);
        let began = std::time::Instant::now();
        let p = post(&j);
        assert!(began.elapsed().as_secs() < 10, "moves: took {:?}", began.elapsed());
        assert!(p.notes.iter().any(|n| n.contains("out of all reason") && n.contains("Stepover")), "{:?}", p.notes);
        // (a pattern of a sound size is still made: six by four of it)
        let mut j = plate();
        (j.ops[1].rep_x, j.ops[1].rep_y) = (6, 4);
        let p = post(&j);
        assert!(p.notes.iter().all(|n| !n.contains("out of all reason")) && p.summary[1].is_some(), "{:?}", p.notes);
        // a model scaled up a thousand times, 80 m across: its 3D toolpaths would be tens of thousands of passes
        // and levels. (Found by the walk-through on 2026-12-06: roughing one ran for a quarter of an hour.)
        let dome = mesh::load("stl", include_bytes!("../../samples/dome.stl")).unwrap();
        for kind in [OpKind::Rough, OpKind::Surface, OpKind::Waterline] {
            let sound = Job { geometry: Geometry { model: Some(dome.clone()), ..Default::default() }, ops: vec![Op { step_down: 2.0, ..Op::new(kind) }], ..Default::default() };
            let mut sound = sound;
            sound.place();
            assert!(post(&sound).summary[0].is_some(), "{kind:?}: {:?}", post(&sound).notes);
            let mut big = sound.clone();
            big.source = None;
            big.geometry = Geometry { model: Some(dome.transformed([[1000.0, 0.0, 0.0], [0.0, 1000.0, 0.0], [0.0, 0.0, 1000.0]], [0.0; 3])), ..Default::default() };
            big.place();
            let began = std::time::Instant::now();
            let p = post(&big);
            assert!(began.elapsed().as_secs() < 20, "{kind:?}: took {:?}", began.elapsed());
            assert!(p.summary[0].is_none() && p.notes.iter().any(|n| n.contains("out of all reason") && n.contains("size of the model")), "{kind:?}: {:?}", p.notes);
        }
        // a shaft for a lathe, scaled up five hundred times: 60 m long. A lathe's profile is kept twenty stations
        // to the millimetre, and each step of Undo keeps the job. (Found by the walk-through on 2026-12-06: such
        // a job was 30 MB, and a hundred steps of Undo of it 3 GB.)
        let mut j = Job { geometry: dxf::parse(include_str!("../../samples/shaft.dxf")).unwrap(), ..Default::default() };
        let sound = {
            let mut t = turn::TurnJob::default();
            t.rebuild(&j.geometry);
            t.ops = vec![turn::TurnOp::new(turn::TurnKind::Rough)];
            j.turn = Some(t);
            assert!(j.out_of_reason().is_none() && !j.turn.as_ref().unwrap().profile.is_empty());
            post(&j).text.len()
        };
        assert!(sound > 200);
        for c in &mut j.geometry.chains {
            for q in &mut c.pts {
                *q = [q[0] * 500.0, q[1] * 500.0];
            }
        }
        let began = std::time::Instant::now();
        let g = j.geometry.clone();
        j.turn.as_mut().unwrap().rebuild(&g);
        assert!(j.turn.as_ref().unwrap().profile.is_empty(), "{} stations", j.turn.as_ref().unwrap().profile.len());
        assert!(j.out_of_reason().is_some_and(|w| w.contains("for a lathe")), "{:?}", j.out_of_reason());
        let p = post(&j);
        assert!(p.text.is_empty() && p.notes.len() == 1 && began.elapsed().as_secs() < 5, "{:?} in {:?}", p.notes, began.elapsed());
        // and a drawing read from a file with such a point in it is not let in at all
        let wild = include_str!("../../samples/plate.dxf").replacen("\n 10\n", "\n 10\n1e12\n 10\n", 1);
        assert!(import::load("dxf", include_str!("../../samples/plate.dxf")).is_ok());
        if let Ok(g) = import::load("dxf", &wild) {
            assert!(g.chains.iter().flat_map(|c| c.pts.iter()).flatten().all(|v| v.abs() <= FURTHEST));
        }
    }

    /// A holding device given back to front (a size less than nothing) is still a box, and nothing that looks
    /// at it panics.
    #[test]
    fn a_holding_device_back_to_front_is_still_a_box() {
        let mut j: Job = serde_json::from_str(include_str!("../../samples/collision_example.bicam")).unwrap();
        j.clamps[1].size = [-20.0, -34.0];
        j.place();
        let (lo, hi) = j.clamps[1].span(j.top);
        assert!(lo[0] < hi[0] && lo[1] < hi[1], "{lo:?} {hi:?}");
        let posted = post(&j);
        let _ = collide::scan(&j, &posted);
    }

    /// The example jobs that go out with the program open, post, and show what each is there to show.
    #[test]
    fn the_example_jobs_show_what_they_are_for() {
        let load = |text: &str| -> Job {
            let mut j: Job = serde_json::from_str(text).expect("a job file");
            j.place();
            j
        };
        // toolpaths that reach the clamps, with avoidance off: collisions are found
        let j = load(include_str!("../../samples/collision_example.bicam"));
        let posted = post(&j);
        let scan = collide::scan(&j, &posted);
        assert!(!scan.hits.is_empty() || posted.notes.iter().any(|n| n.contains("left out")), "{:?} {:?}", scan.hits.len(), posted.notes);
        // the same job with avoidance on: none are left
        let j = load(include_str!("../../samples/avoid_example.bicam"));
        assert!(collide::scan(&j, &post(&j)).hits.is_empty());
        // three tools, the next called up after each change
        let j = load(include_str!("../../samples/next_tool_example.bicam"));
        let text = post(&j).text;
        let calls: Vec<&str> = text.lines().filter(|l| l.starts_with('T')).map(|l| l.split(" (").next().unwrap()).collect();
        assert_eq!(calls, vec!["T1 M6", "T2", "T2 M6", "T3", "T3 M6", "T1"], "{text}");
        // toolpaths out of order: said so
        let j = load(include_str!("../../samples/order_example.bicam"));
        assert!(order::check(&j).iter().any(|n| n.contains("face the top first")), "{:?}", order::check(&j));
    }

    /// The sample drawing: an outline, a pocket drawn as loose lines and arcs, four holes.
    #[test]
    fn the_sample_plate_is_programmed_from_its_drawing() {
        let g = dxf::parse(include_str!("../../samples/plate.dxf")).unwrap();
        assert_eq!(g.holes.len(), 4);
        assert_eq!(g.chains.iter().filter(|c| c.closed).count(), 6, "{:?}", g.chains.iter().map(|c| (c.closed, c.pts.len())).collect::<Vec<_>>());
        let job = Job { geometry: g, ops: vec![Op::new(OpKind::Face), Op::new(OpKind::Pocket), Op::new(OpKind::Contour), Op { tool: 2, ..Op::new(OpKind::Drill) }], ..Default::default() };
        // left to themselves: the contour takes the plate, the pocket the inner outline
        assert_eq!(auto_chains(&job.ops[2], &job.geometry).len(), 1);
        assert_eq!(auto_chains(&job.ops[1], &job.geometry).len(), 1);
        let posted = post(&job);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // the tool never cuts outside the plate by more than its radius and a little
        let b = a.stats.cut_bounds.unwrap();
        assert!(b.0[0] > -5.0 && b.1[0] < 105.0 && b.0[2] >= -10.01, "{b:?}");
    }
}

#[cfg(test)]
mod surface_tests {
    use super::*;

    /// A 3D pass over the test block: on the flat top it runs at the top, it
    /// climbs the pyramid, drops to the floor beside the part, and never cuts in.
    #[test]
    fn a_surface_pass_follows_the_model() {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut op = Op::new(OpKind::Surface);
        op.step_over = 0.25;
        let p = plan(&op, &g);
        assert!(p.note.is_none(), "{:?}", p.note);
        let path = &p.paths3[0];
        let hm = mesh::HeightMap::new(g.model.as_ref().unwrap(), 360, 4.0).unwrap();
        let (mut top, mut low) = (f64::MIN, f64::MAX);
        for q in path {
            top = top.max(q[2]);
            low = low.min(q[2]);
            // the tool is never below where it would touch
            assert!(q[2] >= hm.drop(q[0], q[1], 3.0, true) - 0.02, "{q:?}");
        }
        assert!(top > 15.5 && top <= 16.0 + 1e-6, "{top}");
        assert!(low.abs() < 1e-6, "{low}");
        // a depth limit keeps it up
        op.depth = 4.0;
        let limited = plan(&op, &g);
        assert!(limited.paths3[0].iter().all(|q| q[2] >= 12.0 - 1e-9));

        // posted with the model's top as the stock top, the program checks clean
        let job = Job { geometry: g, ops: vec![Op { depth: 0.0, ..op }], top: 16.0, ..Default::default() };
        let posted = post(&job);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary[0].is_some());
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert!(a.stats.cut_bounds.unwrap().0[2] > -1e-6);
        // without a model there is nothing to follow
        assert!(plan(&Op::new(OpKind::Surface), &Geometry::default()).note.is_some());
    }
}

#[cfg(test)]
mod scale_tests {
    use super::*;

    #[test]
    fn a_drawing_in_inches_is_scaled_whole() {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]], closed: true });
        g.holes.push(Hole { at: [1.0, 0.5], diameter: 0.25, chain: None });
        g.model = Some(mesh::Mesh { tris: vec![[[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [0.0, 1.0, 0.5]]], face: Vec::new() });
        g.scale(25.4);
        assert_eq!(g.bounds().unwrap().1, [50.8, 25.4]);
        assert!((g.holes[0].diameter - 6.35).abs() < 1e-12);
        let hi = g.model.as_ref().unwrap().bounds().unwrap().1;
        assert!((hi[0] - 50.8).abs() < 1e-4 && (hi[2] - 12.7).abs() < 1e-4);
    }
}

#[cfg(test)]
mod setup_tests {
    use super::*;

    fn plate() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[10.0, 20.0], [70.0, 20.0], [70.0, 60.0], [10.0, 60.0]], closed: true });
        g.holes.push(Hole { at: [20.0, 30.0], diameter: 6.0, chain: None });
        Job { geometry: g, ..Default::default() }
    }

    #[test]
    fn a_job_left_alone_sits_as_it_was_drawn() {
        let mut j = plate();
        let before = j.geometry.clone();
        j.place();
        assert_eq!(j.geometry.chains, before.chains);
        assert_eq!(j.top, 0.0);
        assert_eq!(j.stock_box, Some(([10.0, 20.0, -10.0], [70.0, 60.0, 0.0])));
    }

    #[test]
    fn stock_allowances_and_origin_move_the_part() {
        let mut j = plate();
        j.stock = StockDef { side: 5.0, top: 2.0, bottom: 1.0, thickness: 12.0, ..Default::default() };
        j.placement = Placement { origin: OriginXY::StockCorner, zero: ZeroZ::StockTop, ..Default::default() };
        j.place();
        // stock 70 x 50 x 15 with its front left top corner at the origin
        let (lo, hi) = j.stock_box.unwrap();
        for k in 0..3 {
            assert!((lo[k] - [0.0, 0.0, -15.0][k]).abs() < 1e-9 && (hi[k] - [70.0, 50.0, 0.0][k]).abs() < 1e-9, "{lo:?} {hi:?}");
        }
        assert_eq!(j.top, 0.0);
        // the part sits 5 mm in from the stock's edges, the hole with it
        assert_eq!(j.geometry.chains[0].pts[0], [5.0, 5.0]);
        assert_eq!(j.geometry.holes[0].at, [15.0, 15.0]);
        // facing left to itself covers the stock, not just the part
        let face = plan(&Op::new(OpKind::Face), &j.geometry);
        let xs: Vec<f64> = face.paths[0].pts.iter().map(|p| p[0]).collect();
        assert!(xs.iter().cloned().fold(f64::MAX, f64::min) < 0.0 && xs.iter().cloned().fold(f64::MIN, f64::max) > 70.0);
        // Z zero on the part instead: the stock top is the top allowance above it
        j.placement.zero = ZeroZ::PartTop;
        j.place();
        assert!((j.top - 2.0).abs() < 1e-9);
    }

    #[test]
    fn turning_and_flipping_a_drawing() {
        let mut j = plate();
        j.placement = Placement { up: Up::Bottom, origin: OriginXY::PartCorner, ..Default::default() };
        j.place();
        // turned over left to right: the hole that was 10 mm from the left is now 10 mm from the right
        assert!((j.geometry.holes[0].at[0] - 50.0).abs() < 1e-9 && (j.geometry.holes[0].at[1] - 10.0).abs() < 1e-9, "{:?}", j.geometry.holes[0].at);
        j.placement = Placement { turn: 90.0, origin: OriginXY::PartCorner, ..Default::default() };
        j.place();
        let (lo, hi) = j.geometry.bounds().unwrap();
        assert!((hi[0] - lo[0] - 40.0).abs() < 1e-9 && (hi[1] - lo[1] - 60.0).abs() < 1e-9);
    }

    #[test]
    fn a_model_can_be_stood_on_another_side() {
        // a 30 x 20 x 10 box
        let v = |x: f32, y: f32, z: f32| [x * 30.0, y * 20.0, z * 10.0];
        let c = [v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(1.0, 1.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0), v(1.0, 1.0, 1.0), v(0.0, 1.0, 1.0)];
        let mut m = mesh::Mesh::default();
        for q in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
            m.tris.push([c[q[0]], c[q[1]], c[q[2]]]);
            m.tris.push([c[q[0]], c[q[2]], c[q[3]]]);
        }
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        let mut op = Op::new(OpKind::Contour);
        op.chains = vec![0];
        j.ops.push(op);
        j.placement = Placement { origin: OriginXY::PartCorner, zero: ZeroZ::PartBottom, ..Default::default() };
        j.place();
        assert!((j.top - 10.0).abs() < 1e-4);
        assert_eq!(j.ops[0].chains, vec![0]);
        // the right-hand side up: now 10 wide, 20 deep and 30 tall
        j.placement.up = Up::Right;
        j.place();
        let (lo, hi) = j.geometry.model.as_ref().unwrap().bounds().unwrap();
        for k in 0..3 {
            assert!(lo[k].abs() < 1e-4 && (hi[k] - [10.0, 20.0, 30.0][k]).abs() < 1e-4, "{lo:?} {hi:?}");
        }
        assert!((j.top - 30.0).abs() < 1e-4);
        let (a, b) = j.geometry.bounds().unwrap();
        assert!((b[0] - a[0] - 10.0).abs() < 0.2 && (b[1] - a[1] - 20.0).abs() < 0.2);
        // picks made on the other side's outlines are let go
        assert!(j.ops[0].chains.is_empty());
    }

    /// Outlines picked by hand in a setup of a job made from a 3D model stay picked when another setup, with
    /// another side up, is gone to and come back from: coming back traces the same outlines again, for the
    /// setup's own side. Before 2026-12-19 the side last traced was the whole job's, so coming back let the
    /// picks go and the toolpaths went automatic. Turning the setup itself over still lets them go.
    #[test]
    fn picked_outlines_stay_with_their_setup() {
        let cube = step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let mut j = Job { geometry: mesh::geometry(cube), ..Default::default() };
        j.place();
        j.ops.push(Op { chains: vec![0], ..Op::new(OpKind::Contour) });
        j.add_setup();
        assert_eq!((j.active, j.placement.up), (1, Up::Bottom));
        assert!(!j.geometry.chains.is_empty());
        j.ops.push(Op { chains: vec![0], ..Op::new(OpKind::Pocket) });
        // (each setup's own toolpath is told apart by its kind: the first setup's a Contour, the second's a Pocket)
        let picks = |j: &Job| (j.active, j.ops.iter().map(|o| (o.kind, o.chains.clone())).collect::<Vec<_>>());
        let mine = |k: usize| (k, vec![(if k == 0 { OpKind::Contour } else { OpKind::Pocket }, vec![0])]);
        for k in [0, 1, 0, 1, 1, 0] {
            j.activate(k);
            assert_eq!(picks(&j), mine(k), "coming to setup {k}");
        }
        // the same once the job is saved and opened again
        let mut back: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap()).unwrap();
        back.place();
        for k in [1, 0, 1] {
            back.activate(k);
            assert_eq!(picks(&back), mine(k), "opened again, setup {k}");
        }
        // with a setup taken away, the one taken up keeps its own
        let mut fewer = back.clone();
        fewer.add_setup();
        fewer.remove_setup(2);
        assert_eq!(picks(&fewer), mine(1));
        // turned over itself, a setup's outlines are another side's: its picks no longer point at them, and the
        // other setup keeps its own
        back.placement.up = Up::Front;
        back.place();
        assert!(back.ops[0].chains.is_empty());
        back.activate(0);
        assert_eq!(picks(&back), mine(0));
    }

    /// A toolpath whose outline a change to the model made smaller, though still taken for the same outline, is
    /// given it back whole when the model is put back, also after the Undo at the top has gone back past the
    /// change. Finding it the other way, from the smaller outline to the larger, does not take them for one
    /// outline, and would lose it.
    #[test]
    fn an_outline_made_smaller_is_given_back_when_the_model_is_put_back() {
        // two squares one above the other on one centre, the lower 20 across and the upper 13: from below, one
        // outline 20 across, and 13 across with the lower square gone
        let mut m = mesh::Mesh::default();
        for (half, z) in [(10.0f32, 0.0f32), (6.5, 10.0)] {
            let c = [[10.0 - half, 10.0 - half, z], [10.0 + half, 10.0 - half, z], [10.0 + half, 10.0 + half, z], [10.0 - half, 10.0 + half, z]];
            m.tris.push([c[0], c[1], c[2]]);
            m.tris.push([c[0], c[2], c[3]]);
        }
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        j.place();
        j.add_setup();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        let across = |j: &Job| j.geometry.chains.iter().map(|c| c.bounds().map(|(lo, hi)| (hi[0] - lo[0]).round())).collect::<Vec<_>>();
        assert_eq!((j.placement.up, across(&j)), (Up::Bottom, vec![Some(20.0)]));
        let mut h = History::default();
        h.note(&mut j);
        // (a step to undo to: the toolpath renamed)
        j.ops[0].name = "Square".into();
        h.note(&mut j);
        let was = j.source.as_ref().unwrap().model.clone().unwrap();
        let (_, picks) = j.delete_face(0, &mut h).unwrap();
        assert_eq!((across(&j), j.ops[0].chains.clone(), picks.lost.len()), (vec![Some(13.0)], vec![0], 0));
        // looked at, and undone at the top: the model stays as changed, its change no step of its own, and the
        // toolpath put back, its name as it was, is the one the change was kept for
        h.note(&mut j);
        assert!(h.undo(&mut j));
        assert!(!h.can_undo(), "the change to the model is no step to undo");
        let name = j.ops[0].name.clone();
        assert_ne!(name, "Square");
        assert_eq!((across(&j), j.ops[0].chains.clone()), (vec![Some(13.0)], vec![0]));
        assert!(j.put_model_back(was, &picks, &mut h).lost.is_empty());
        assert_eq!((across(&j), j.ops[0].chains.clone()), (vec![Some(20.0)], vec![0]));
        // and forward again, to the toolpath renamed: on its outline as the model is now
        assert!(h.redo(&mut j));
        assert_eq!((across(&j), j.ops[0].chains.clone(), j.ops[0].name.as_str()), (vec![Some(20.0)], vec![0], "Square"));
    }

    /// On the cube sample, as in TESTING.md, the faces taken out with the top setup in hand: no one face changes
    /// the outline from below. The top face and the bottom one together leave the sloped face and the rounded one
    /// along two top edges, an L the size of the square overall, which is still taken for it; with the sloped
    /// face gone as well, the Contour of the bottom-up setup loses its outline and is named. Undo model change
    /// three times gives it back.
    #[test]
    fn the_cubes_contour_from_below_is_named_and_given_back() {
        let cube = crate::cam::step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let mut j = Job { geometry: mesh::geometry(cube), ..Default::default() };
        j.place();
        j.add_setup();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        let square = |j: &Job| j.ops[0].chains == [0] && j.geometry.chains.len() == 1 && j.geometry.chains[0].bounds().is_some_and(|(lo, hi)| (hi[0] - lo[0] - 25.4).abs() < 0.1 && (hi[1] - lo[1] - 25.4).abs() < 0.1);
        assert!(square(&j));
        // the faces by their STEP numbers: the top, the bottom and the slope along the edge at Y 0
        j.activate(0);
        let mut kept = Vec::new();
        for (face, named) in [(105, false), (240, false), (281, true)] {
            let m = j.source.as_ref().unwrap().model.clone().unwrap();
            let tri = m.face.iter().position(|f| *f as u32 == face).unwrap();
            let (_, picks) = j.delete_face(tri, &mut History::default()).unwrap();
            assert_eq!(picks.lost, if named { vec!["Contour in Setup 2".to_string()] } else { vec![] }, "face {face}");
            kept.push((m, picks));
            if face == 240 {
                // (the L: a fifth of the square's area, the Contour on it)
                j.activate(1);
                assert_eq!((j.ops[0].chains.clone(), j.geometry.chains.len()), (vec![0], 1));
                assert!(j.geometry.chains[0].area().abs() < 0.25 * 25.4 * 25.4, "{}", j.geometry.chains[0].area());
                j.activate(0);
            }
        }
        assert!(j.setups[1].ops[0].chains.is_empty());
        while let Some((m, picks)) = kept.pop() {
            assert!(j.put_model_back(m, &picks, &mut History::default()).lost.is_empty());
        }
        j.activate(1);
        assert!(square(&j));
    }

    /// Two blocks 20 x 20 x 10, the second 40 mm along X from the first: two outlines from every side.
    fn two_blocks() -> mesh::Mesh {
        let mut m = mesh::Mesh::default();
        for x0 in [0.0f32, 40.0] {
            let v = |x: f32, y: f32, z: f32| [x0 + x * 20.0, y * 20.0, z * 10.0];
            let c = [v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(1.0, 1.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0), v(1.0, 1.0, 1.0), v(0.0, 1.0, 1.0)];
            for q in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
                m.tris.push([c[q[0]], c[q[1]], c[q[2]]]);
                m.tris.push([c[q[0]], c[q[2]], c[q[3]]]);
            }
        }
        m
    }

    /// Which of `two_blocks` the outline that toolpath `op` of the setup in hand was given goes round, as the
    /// setup places the model: 'A' for the first block, 'B' for the second. `None` for no outline, or another.
    fn block_of(j: &Job, op: usize) -> Option<char> {
        let &[c] = j.ops[op].chains.as_slice() else { return None };
        let (lo, hi) = j.geometry.chains.get(c)?.bounds()?;
        let mid = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
        let (r, t) = j.placed_full?;
        let at = |p: [f64; 3]| [0, 1].map(|i| (0..3).map(|k| r[i][k] * p[k]).sum::<f64>() + t[i]);
        [('A', [10.0, 10.0, 5.0]), ('B', [50.0, 10.0, 5.0])].into_iter().find(|(_, p)| (at(*p)[0] - mid[0]).hypot(at(*p)[1] - mid[1]) < 3.0).map(|(n, _)| n)
    }

    /// A job on `two_blocks`: its first setup top up, and its second, in hand, bottom up, with a Contour named
    /// "A" round the first block's outline as seen from below and one named "B" round the second's.
    fn blocks_job() -> Job {
        let mut j = Job { geometry: mesh::geometry(two_blocks()), ..Default::default() };
        j.place();
        j.add_setup();
        assert_eq!((j.active, j.placement.up, j.geometry.chains.len()), (1, Up::Bottom, 2));
        j.ops = (0..2).map(|c| Op { chains: vec![c], ..Op::new(OpKind::Contour) }).collect();
        for k in 0..2 {
            j.ops[k].name = block_of(&j, k).expect("each outline is a block's").to_string();
        }
        j.ops.sort_by(|a, b| a.name.cmp(&b.name));
        assert_eq!([block_of(&j, 0), block_of(&j, 1)], [Some('A'), Some('B')]);
        j
    }

    /// A setup that has one part of several alone, as each setup of a job made again from a program has, changes
    /// that part when a face of it is clicked to be taken out or to have its holes closed, not another part: the
    /// model it shows holds its part's triangles alone, numbered their own way. Before 2026-12-19 their numbers
    /// were taken for the whole model's, and the first part lost a face, or had its hole closed, instead.
    #[test]
    fn a_face_changed_on_a_part_alone_is_that_parts() {
        // ---- taken out: the setup has the second of the two blocks alone ----
        let mut j = Job { geometry: mesh::geometry(two_blocks()), ..Default::default() };
        j.placement.only = Some(([35.0, -10.0], [65.0, 30.0]));
        j.place();
        let shown = j.geometry.model.clone().unwrap();
        assert_eq!(shown.tris.len(), 12);
        let top = (0..12).find(|k| shown.tris[*k].iter().all(|p| p[2] == 10.0)).unwrap();
        assert_eq!(j.delete_face(top, &mut History::default()).map(|d| d.0), Ok(2));
        let tops = |j: &Job, x: f32| j.source.as_ref().unwrap().model.as_ref().unwrap().tris.iter().filter(|t| t.iter().all(|p| p[2] == 10.0 && p[0] >= x && p[0] <= x + 20.0)).count();
        assert_eq!((tops(&j, 0.0), tops(&j, 40.0)), (2, 0), "the second block's top is gone, and the first's is there");
        // ---- closed: two plates 20 across, each with a square hole 4 across, the setup with the second alone ----
        let mut m = mesh::Mesh::default();
        for x0 in [0.0f32, 40.0] {
            let o = [[x0, 0.0, 5.0], [x0 + 20.0, 0.0, 5.0], [x0 + 20.0, 20.0, 5.0], [x0, 20.0, 5.0]];
            let i = [[x0 + 8.0, 8.0, 5.0], [x0 + 12.0, 8.0, 5.0], [x0 + 12.0, 12.0, 5.0], [x0 + 8.0, 12.0, 5.0]];
            for k in 0..4 {
                let n = (k + 1) % 4;
                m.tris.push([o[k], o[n], i[n]]);
                m.tris.push([o[k], i[n], i[k]]);
            }
        }
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        j.placement.only = Some(([35.0, -10.0], [65.0, 30.0]));
        j.place();
        assert_eq!(j.geometry.model.as_ref().unwrap().tris.len(), 8);
        assert_eq!(j.fill_face_holes(0, &mut History::default()).map(|d| d.0), Ok(1));
        // (the hole is covered from its middle: the new triangles are all round the second plate's hole)
        let src = j.source.as_ref().unwrap().model.as_ref().unwrap();
        assert_eq!(src.tris.len(), 20);
        assert!(src.tris[16..].iter().all(|t| t.iter().all(|p| (48.0..=52.0).contains(&p[0]))), "{:?}", &src.tris[16..]);
    }

    /// A setup with another side of the model up that has one part of several alone, given the whole model again
    /// (Whole model, under Placement), keeps each toolpath on its outline: the outlines are traced again with the
    /// other part's among them, and each pick is found again by where it is and how big. Going the other way, to a
    /// part alone, a toolpath on the other part's outline loses it. Before 2026-12-19 the part was no part of what
    /// the outlines were traced for, and the picks stayed as numbers: on one of the two blocks, whichever is not
    /// traced first, a toolpath on its outline ended on the other block's.
    #[test]
    fn a_turned_over_part_alone_given_the_whole_model_keeps_its_picks() {
        for (part, x) in [('A', 0.0), ('B', 40.0)] {
            let mut j = blocks_job();
            let k = if part == 'A' { 0 } else { 1 };
            j.placement.only = Some(([x - 5.0, -10.0], [x + 25.0, 30.0]));
            j.place();
            assert_eq!(j.geometry.chains.len(), 1, "{part} alone");
            // (the toolpath on the other block has nothing of it in this setup)
            assert_eq!(block_of(&j, k), Some(part), "{part}'s toolpath, with {part} alone");
            assert!(j.ops[1 - k].chains.is_empty(), "the other toolpath, with {part} alone: {:?}", j.ops[1 - k].chains);
            // (picked again, as the part alone shows it)
            j.ops[k].chains = vec![0];
            let mut h = History::default();
            h.note(&mut j);
            j.placement.only = None;
            j.place();
            assert_eq!(j.geometry.chains.len(), 2);
            assert_eq!(block_of(&j, k), Some(part), "{part}'s toolpath, given the whole model");
            // (and through Undo and Redo: each step has its picks on the outlines traced for its own part)
            h.note(&mut j);
            assert!(h.undo(&mut j));
            assert_eq!((j.geometry.chains.len(), block_of(&j, k)), (1, Some(part)), "undone, {part} alone again");
            assert!(h.redo(&mut j));
            assert_eq!((j.geometry.chains.len(), block_of(&j, k)), (2, Some(part)), "redone, the whole model");
            // (and the same again, put away before it is placed: let go of)
            j.placement.only = Some(([x - 5.0, -10.0], [x + 25.0, 30.0]));
            j.activate(0);
            j.activate(1);
            assert!(j.ops.iter().all(|o| o.chains.is_empty()), "put away before it was placed: {:?}", j.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>());
        }
    }

    /// A change of the file's units takes with it what a setup keeps of places on the part as drawn. A zero picked
    /// on a corner of the part stays on that corner. A setup that has one part of several alone still has that
    /// part, whole, in hand or put away, and with another side up its toolpath stays on its outline; Undo gives
    /// back the part at its old size. Before 2026-12-19 the point and the box kept their size: the zero was left
    /// in the air, and the setup had a sliver of the other part.
    #[test]
    fn the_file_units_resize_a_picked_zero_and_the_part_a_setup_has_alone() {
        // ---- the zero picked on the far top corner of the second block ----
        let mut j = Job { geometry: mesh::geometry(two_blocks()), ..Default::default() };
        j.place();
        j.zero_at([60.0, 20.0, 10.0], true, true);
        j.place();
        let corner = |j: &Job| j.geometry.model.as_ref().and_then(|m| m.bounds()).map_or([f64::MAX; 3], |(_, hi)| hi);
        assert!(corner(&j).iter().all(|v| v.abs() < 1e-6), "{:?}", corner(&j));
        j.set_scale(2.0);
        assert!(corner(&j).iter().all(|v| v.abs() < 1e-6), "resized: {:?}", corner(&j));
        // ---- each block alone in a setup: the first top up, put away; the second bottom up, in hand ----
        let alone = |x: f64| Some(([x - 5.0, -10.0], [x + 25.0, 30.0]));
        let mut j = blocks_job();
        j.activate(0);
        j.placement.only = alone(0.0);
        j.place();
        j.activate(1);
        j.placement.only = alone(40.0);
        j.place();
        assert_eq!((block_of(&j, 1), j.ops[1].chains.clone()), (Some('B'), vec![0]));
        // how many triangles the setup in hand has, and how far across they are
        let shown = |j: &Job| j.geometry.model.as_ref().map_or((0, 0.0), |m| (m.tris.len(), m.bounds().map_or(0.0, |(lo, hi)| (hi[0] - lo[0]).round())));
        assert_eq!(shown(&j), (12, 20.0));
        let mut h = History::default();
        h.note(&mut j);
        j.set_scale(2.0);
        h.note(&mut j);
        assert_eq!(shown(&j), (12, 40.0), "the second block alone, twice the size");
        assert_eq!(j.placement.only, Some(([70.0, -20.0], [130.0, 60.0])));
        // (its Contour is on its outline still: the part is the one its outlines were traced for)
        assert_eq!((j.ops[1].chains.clone(), j.geometry.chains.len()), (vec![0], 1));
        assert!(h.undo(&mut j));
        assert_eq!((shown(&j), j.placement.only), ((12, 20.0), alone(40.0)));
        assert!(h.redo(&mut j));
        assert_eq!(shown(&j), (12, 40.0));
        j.activate(0);
        assert_eq!(shown(&j), (12, 40.0), "the first block alone, in the other setup");
        // ---- a setup's own line goes with the part it is on, and the toolpath given it stays on it ----
        let (mut j, on_line) = plate_and_own_line();
        j.set_scale(2.0);
        assert!(on_line(&j) && j.lines[0].pts == [[0.0, -20.0], [160.0, -20.0]], "{:?} {:?}", j.ops[0].chains, j.lines[0].pts);
    }

    /// An outline mirrored about its own middle stays where it is, however the part is placed: the middle is the
    /// outline's as drawn, where the change is made. Until 2026-12-20 the Draw window took the middle of the outline
    /// as placed, and with the part turned and its zero moved the outline went somewhere else.
    #[test]
    fn an_outline_is_changed_about_its_middle_as_drawn_however_the_part_is_placed() {
        let mut j = plate();
        j.draw(|g| {
            g.add_rect([100.0, 20.0], [20.0, 10.0], 0.0);
        });
        j.placement.turn = 90.0;
        j.placement.origin = OriginXY::PartCentre;
        j.place();
        let k = j.drawing_len() - 1;
        let placed = |j: &Job| j.geometry.chain_box(k).map(|(lo, size)| [lo[0] + size[0] / 2.0, lo[1] + size[1] / 2.0]).unwrap();
        let (mid, was) = (j.drawn_middle(k), placed(&j));
        assert!((mid[0] - was[0]).hypot(mid[1] - was[1]) > 10.0, "{mid:?} {was:?}");
        j.draw(|g| g.transform_chain(k, |q| [2.0 * mid[0] - q[0], q[1]], 1.0, true));
        let now = placed(&j);
        assert!((now[0] - was[0]).hypot(now[1] - was[1]) < 1e-9, "{was:?} {now:?}");
    }

    /// A plate drawn, with a line of the setup's own after it, given by hand to the first of two toolpaths; the
    /// other has the plate. Says whether the first is on the line.
    fn plate_and_own_line() -> (Job, impl Fn(&Job) -> bool) {
        let mut j = plate();
        j.lines = vec![Chain { pts: vec![[0.0, -10.0], [80.0, -10.0]], closed: false }];
        j.ops = vec![Op { name: "On the line".into(), ..Op::new(OpKind::Contour) }, Op { name: "On the plate".into(), ..Op::new(OpKind::Contour) }];
        j.place();
        // (the setup's line, by hand, after the drawing's one outline; and the plate)
        j.ops[0].chains = vec![1];
        j.ops[1].chains = vec![0];
        let on_line = |j: &Job| j.ops[0].chains.len() == 1 && j.geometry.chains.get(j.ops[0].chains[0]).is_some_and(|c| c.pts == j.lines[0].pts);
        assert!(on_line(&j));
        (j, on_line)
    }

    /// A shape drawn goes in front of the setup's own lines, and a toolpath given one of those lines by hand stays
    /// on it. Before 2026-12-19 the pick stayed as a number, pointing at the shape.
    #[test]
    fn a_shape_drawn_in_front_of_a_setups_own_lines_leaves_its_picks_on_them() {
        let (mut j, on_line) = plate_and_own_line();
        j.draw(|g| {
            g.add_rect([100.0, 0.0], [10.0, 10.0], 0.0);
        });
        assert!(on_line(&j), "a shape drawn: {:?}", j.ops[0].chains);
        assert_eq!(j.ops[1].chains, vec![0]);
        // (and a shape drawn from another setup, the one with the line put away)
        j.add_setup();
        j.draw(|g| {
            g.add_rect([120.0, 0.0], [10.0, 10.0], 0.0);
        });
        j.activate(0);
        assert!(on_line(&j), "a shape drawn from another setup: {:?}", j.ops[0].chains);
    }

    /// Parts nested go in front of the setup's own lines, and a toolpath given one of those lines by hand stays on
    /// it, given no copies; one on a part is given its copies too. Before 2026-12-19 every toolpath's picks were
    /// put afresh from the drawing's outlines, and the pick of the line was lost.
    #[test]
    fn parts_nested_in_front_of_a_setups_own_lines_leave_its_picks_on_them() {
        let (mut j, on_line) = plate_and_own_line();
        let out = j.nest(&nest::Nest { copies: 2, ..Default::default() });
        assert_eq!(out.placed, 2);
        assert!(on_line(&j), "nested: {:?}", j.ops[0].chains);
        // (the plate's toolpath given its copy as well)
        assert_eq!(j.ops[1].chains.len(), 2, "{:?}", j.ops[1].chains);
    }

    /// A face picked, with the top up, gives its toolpath the face's own new outline, not a line of the setup's own.
    /// Before 2026-12-19 the new outlines were counted from after the setup's lines, and the toolpath was given
    /// the line in place of the face.
    #[test]
    fn a_face_picked_gives_its_new_outline_not_a_setups_own_line() {
        let mut j = Job { geometry: mesh::geometry(two_blocks()), ..Default::default() };
        j.lines = vec![Chain { pts: vec![[0.0, -10.0], [80.0, -10.0]], closed: false }];
        j.ops = vec![Op::new(OpKind::Pocket)];
        j.place();
        let model = j.geometry.model.clone().unwrap();
        let top = (0..model.tris.len()).find(|k| model.tris[*k].iter().all(|p| p[2] == 10.0 && p[0] <= 20.0)).unwrap();
        let face = j.outline_face(top).unwrap();
        assert!(face.added && face.outlines.len() == 1, "{face:?}");
        let given = &j.geometry.chains[face.outlines[0]];
        let (lo, hi) = given.bounds().unwrap();
        assert!(given.closed && (hi[0] - lo[0] - 20.0).abs() < 1e-6 && lo[0].abs() < 1e-6, "given {given:?}");
    }

    /// A face picked in a setup with another side of the model up gives its toolpath outlines of those the setup
    /// has traced from the model, the ones that follow the face's edge and its hole; nothing is added to the
    /// drawing, which such a setup does not show. A face whose edge is none of them is refused, saying why. Before
    /// 2026-12-19 the edge was added to the drawing all the same, and the toolpath was given nothing.
    #[test]
    fn a_face_picked_with_another_side_up_is_given_its_traced_outlines() {
        // a plate 60 x 40 with a hole through it and a pyramid on its top, turned over
        let mut j = Job { geometry: mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap()), ..Default::default() };
        j.place();
        j.add_setup();
        assert_eq!(j.placement.up, Up::Bottom);
        let drawn = j.drawing_len();
        let model = j.geometry.model.clone().unwrap();
        let (lo, _) = model.bounds().unwrap();
        // the plate's bottom, on top in this setup, picked from above clear of the hole
        let bottom = model.pick([lo[0] as f32 + 50.0, lo[1] as f32 + 8.0], [0.0, 0.0, 1.0], |p| [p[0], p[1]]).unwrap();
        let face = j.outline_face(bottom).unwrap();
        assert!(!face.added && face.left_out == 0 && face.level.is_some(), "{face:?}");
        assert_eq!(j.drawing_len(), drawn, "nothing added to the drawing");
        // its edge, the plate's outline, and the hole through it
        let mut across: Vec<f64> = face.outlines.iter().map(|k| j.geometry.chains[*k].bounds().map_or(0.0, |(a, b)| (b[0] - a[0]).round())).collect();
        across.sort_by(f64::total_cmp);
        assert_eq!(across, [10.0, 60.0]);
        // a side of the pyramid, under the plate in this setup: seen from above a triangle, which no outline is
        let side = (0..model.tris.len()).find(|k| model.tris[*k].iter().any(|p| (p[2] as f64 - lo[2]).abs() < 1e-3)).unwrap();
        let refused = j.outline_face(side);
        assert!(refused.as_ref().is_err_and(|e| e.contains("not one of this setup's outlines")), "{refused:?}");
        assert_eq!(j.drawing_len(), drawn);
        // turned on the table besides, the outlines' sides slanting across the grid they are traced on
        j.placement.turn = 30.0;
        j.place();
        let face = j.outline_face(bottom).unwrap();
        assert_eq!((face.outlines.len(), face.left_out), (2, 0), "turned: {face:?}");
    }

    /// The cube sample bottom up, as in TESTING.md: its bottom, on top in that setup, has the setup's one outline
    /// for its edge. Its top and the slope along one edge of it, underneath, lie within that outline, and are
    /// refused.
    #[test]
    fn the_cubes_bottom_picked_from_below_has_its_outline_and_its_top_is_refused() {
        let cube = crate::cam::step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let mut j = Job { geometry: mesh::geometry(cube), ..Default::default() };
        j.place();
        j.add_setup();
        assert_eq!((j.geometry.chains.len(), j.drawing_len()), (1, 1));
        let faces = j.geometry.model.as_ref().unwrap().face.clone();
        // (the faces by their STEP numbers: the bottom, the top and the slope)
        for (face, on) in [(240, true), (105, false), (281, false)] {
            let tri = faces.iter().position(|f| *f as u32 == face).unwrap();
            let picked = j.outline_face(tri);
            assert_eq!(picked.as_ref().ok().map(|p| (p.outlines.clone(), p.added, p.left_out)), on.then(|| (vec![0], false, 0)), "face {face}: {picked:?}");
        }
        assert_eq!(j.drawing_len(), 1);
    }

    /// With another side of the model up, a face is taken for an outline only when it goes where the outline goes:
    /// not when the part is chamfered round it, though that is nearer than the outline is traced to at a corner; a
    /// break of the edge finer than the tracing makes no difference. A hole in the face that does not go through
    /// is no outline of the setup's: it is left out, and counted.
    #[test]
    fn a_face_is_taken_for_an_outline_only_where_it_follows_it() {
        type Ring = [[f32; 3]; 4];
        // a plate 100 x 60, or a rectangle in it `by` in from its edge, at a height
        let ring = |by: f32, z: f32| -> Ring { [[by, by, z], [100.0 - by, by, z], [100.0 - by, 60.0 - by, z], [by, 60.0 - by, z]] };
        let between = |m: &mut mesh::Mesh, a: Ring, b: Ring| {
            for k in 0..4 {
                let n = (k + 1) % 4;
                m.tris.push([a[k], a[n], b[n]]);
                m.tris.push([a[k], b[n], b[k]]);
            }
        };
        let cap = |m: &mut mesh::Mesh, a: Ring| m.tris.extend([[a[0], a[1], a[2]], [a[0], a[2], a[3]]]);
        let below = |m: mesh::Mesh| {
            let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
            j.place();
            j.add_setup();
            assert_eq!(j.geometry.chains.len(), 1);
            j
        };
        // ---- chamfered round its bottom, which is the first triangle's face ----
        for (chamfer, on) in [(0.05, true), (0.3, false)] {
            let mut m = mesh::Mesh::default();
            cap(&mut m, ring(chamfer, 0.0));
            between(&mut m, ring(chamfer, 0.0), ring(0.0, chamfer));
            between(&mut m, ring(0.0, chamfer), ring(0.0, 10.0));
            cap(&mut m, ring(0.0, 10.0));
            let picked = below(m).outline_face(0);
            assert_eq!(picked.is_ok(), on, "a chamfer of {chamfer}: {picked:?}");
        }
        // ---- with a pocket 4 deep in its bottom, not through it ----
        let mut m = mesh::Mesh::default();
        between(&mut m, ring(0.0, 0.0), ring(15.0, 0.0));
        between(&mut m, ring(15.0, 0.0), ring(15.0, 4.0));
        cap(&mut m, ring(15.0, 4.0));
        between(&mut m, ring(0.0, 0.0), ring(0.0, 10.0));
        cap(&mut m, ring(0.0, 10.0));
        let picked = below(m).outline_face(0).unwrap();
        assert_eq!((picked.outlines.clone(), picked.left_out), (vec![0], 1), "{picked:?}");
        // ---- with a corner of 12 degrees, which the outline is traced a little short of ----
        let kite = |z: f32| -> Ring { [[0.0, 0.0, z], [100.0, -10.5, z], [110.0, 0.0, z], [100.0, 10.5, z]] };
        let mut m = mesh::Mesh::default();
        cap(&mut m, kite(0.0));
        between(&mut m, kite(0.0), kite(10.0));
        cap(&mut m, kite(10.0));
        let picked = below(m).outline_face(0);
        assert!(picked.as_ref().is_ok_and(|p| p.outlines == [0] && p.left_out == 0), "a corner of 12 degrees: {picked:?}");
    }

    /// The wall of a round hole through the part, picked with another side up, gives the hole's one outline: its
    /// two rims, seen from above, are that same outline, and no hole is said to be left out. Until the review of
    /// 2026-12-19 the second rim was counted as a hole left out.
    #[test]
    fn the_wall_of_a_through_hole_picked_with_another_side_up_is_its_one_outline() {
        // a washer 60 across and 10 thick with a hole 20 across, round in 48 sides
        let rim = |r: f32, z: f32| -> Vec<[f32; 3]> { (0..48).map(|k| { let a = k as f32 * std::f32::consts::TAU / 48.0; [r * a.cos(), r * a.sin(), z] }).collect() };
        let mut m = mesh::Mesh::default();
        let mut between = |a: Vec<[f32; 3]>, b: Vec<[f32; 3]>| {
            for k in 0..48 {
                let n = (k + 1) % 48;
                m.tris.push([a[k], a[n], b[n]]);
                m.tris.push([a[k], b[n], b[k]]);
            }
        };
        // (the hole's wall first: the first triangle is part of it)
        between(rim(10.0, 0.0), rim(10.0, 10.0));
        between(rim(30.0, 0.0), rim(30.0, 10.0));
        between(rim(10.0, 0.0), rim(30.0, 0.0));
        between(rim(10.0, 10.0), rim(30.0, 10.0));
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        j.place();
        j.add_setup();
        assert_eq!((j.placement.up, j.geometry.chains.len()), (Up::Bottom, 2));
        let wall = j.outline_face(0).unwrap();
        let across: Vec<f64> = wall.outlines.iter().map(|k| j.geometry.chains[*k].bounds().map_or(0.0, |(a, b)| (b[0] - a[0]).round())).collect();
        assert_eq!((across, wall.added, wall.left_out), (vec![20.0], false, 0), "{wall:?}");
    }

    /// A setup with another side up given the whole model, where it had a part alone, names the toolpath whose
    /// outline is none of the whole model's: a hole half a millimetre across is an outline of its own part, which
    /// is traced finely, and too small to be one of a model two metres long. Until the review of 2026-12-19 the
    /// pick was dropped without a word.
    #[test]
    fn a_pick_lost_as_a_setup_is_given_the_whole_model_is_told_of() {
        let sq = |x: f32, half: f32, z: f32| -> Vec<[f32; 3]> { vec![[x - half, 10.0 - half, z], [x + half, 10.0 - half, z], [x + half, 10.0 + half, z], [x - half, 10.0 + half, z]] };
        let mut m = mesh::Mesh::default();
        let mut between = |a: Vec<[f32; 3]>, b: Vec<[f32; 3]>| {
            for k in 0..4 {
                let n = (k + 1) % 4;
                m.tris.push([a[k], a[n], b[n]]);
                m.tris.push([a[k], b[n], b[k]]);
            }
        };
        // a block 20 square and 10 thick with a square hole 0.5 across through its middle
        between(sq(10.0, 10.0, 0.0), sq(10.0, 10.0, 10.0));
        between(sq(10.0, 0.25, 0.0), sq(10.0, 0.25, 10.0));
        between(sq(10.0, 0.25, 0.0), sq(10.0, 10.0, 0.0));
        between(sq(10.0, 0.25, 10.0), sq(10.0, 10.0, 10.0));
        // and a solid one two metres off
        between(sq(2010.0, 10.0, 0.0), sq(2010.0, 10.0, 10.0));
        for z in [0.0, 10.0] {
            let c = sq(2010.0, 10.0, z);
            m.tris.push([c[0], c[1], c[2]]);
            m.tris.push([c[0], c[2], c[3]]);
        }
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        j.place();
        j.add_setup();
        assert_eq!((j.placement.up, j.geometry.chains.len()), (Up::Bottom, 2), "the whole model from below: a block each");
        // the first block alone: its hole is an outline too
        j.placement.only = Some(([-5.0, -10.0], [25.0, 30.0]));
        assert!(j.place_saying().is_empty());
        assert_eq!(j.geometry.chains.len(), 2);
        let across = |j: &Job, c: usize| j.geometry.chains[c].bounds().map_or(0.0, |(a, b)| b[0] - a[0]);
        let hole = (0..2).find(|c| across(&j, *c) < 1.0).expect("the hole is an outline of its part alone");
        j.ops = vec![Op { name: "Hole".into(), chains: vec![hole], ..Op::new(OpKind::Contour) }, Op { name: "Outside".into(), chains: vec![1 - hole], ..Op::new(OpKind::Contour) }];
        j.placement.only = None;
        assert_eq!(j.place_saying(), vec!["Hole in Setup 2".to_string()]);
        assert_eq!((j.geometry.chains.len(), j.ops[0].chains.len(), j.ops[1].chains.len()), (2, 0, 1));
        assert!((across(&j, j.ops[1].chains[0]) - 20.0).abs() < 9.0 && j.geometry.chains[j.ops[1].chains[0]].bounds().is_some_and(|(a, _)| a[0].abs() < 2500.0));
        // (said once: placed again, the part is the same)
        assert!(j.place_saying().is_empty());
    }

    /// Two setups with another side up, each with a part of its own alone, keep their picks from one to the other:
    /// a setup taken up has the outlines traced for its own part. (Pinned by no test until the review of
    /// 2026-12-19: were the part last traced for left as the other setup's, the pick would be looked for among
    /// the other part's outlines, and lost)
    #[test]
    fn setups_with_a_part_each_keep_their_picks_from_one_to_the_other() {
        let alone = |x: f64| Some(([x - 5.0, -10.0], [x + 25.0, 30.0]));
        let mut j = blocks_job();
        // the setup in hand with the first block alone, and another like it with the second
        j.placement.only = alone(0.0);
        j.place();
        assert_eq!(block_of(&j, 0), Some('A'));
        j.add_setup();
        j.placement.up = Up::Bottom;
        j.placement.only = alone(40.0);
        j.place();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        assert_eq!((j.active, j.geometry.chains.len(), block_of(&j, 0)), (2, 1, Some('B')));
        for _ in 0..2 {
            j.activate(1);
            assert_eq!(block_of(&j, 0), Some('A'));
            j.activate(2);
            assert_eq!(block_of(&j, 0), Some('B'));
        }
    }

    /// Taking an outline out of the drawing, joining its lines and nesting its parts leave the picks of a setup
    /// that looks at a 3D model from another side as they were: its outlines are traced for that side and
    /// numbered their own way, and the drawing does not change them. Before 2026-12-19 they were run through
    /// the drawing's numbers as well, and pointed at another outline, or none.
    #[test]
    fn drawing_edits_leave_a_turned_over_setups_picks_alone() {
        let mut j = blocks_job();
        let picks = j.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>();
        j.activate(0);
        assert_eq!(j.source.as_ref().unwrap().chains.len(), 2);
        j.erase_chain(0);
        j.join_lines(0.01);
        j.nest(&nest::Nest { copies: 2, ..Default::default() });
        assert!(j.source.as_ref().unwrap().chains.len() >= 2, "the part left was nested");
        j.activate(1);
        assert_eq!(j.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>(), picks);
        assert_eq!([block_of(&j, 0), block_of(&j, 1)], [Some('A'), Some('B')]);
    }

    /// A toolpath cut to the setup's own lines stays on them when the drawing's outlines are taken out or read
    /// again, and is not named as having lost them; nor is one given such a line by hand, which follows it.
    /// Before 2026-12-19 both were run through the drawing's numbers: one ended on the drawing's outline in
    /// their place, and reading the drawing again named both as lost.
    #[test]
    fn a_setups_own_lines_stay_given_when_the_drawing_changes() {
        let mut j = plate();
        j.draw(|g| {
            g.add_rect([0.0, 0.0], [5.0, 5.0], 0.0);
        });
        j.lines = vec![Chain { pts: vec![[0.0, -10.0], [80.0, -10.0]], closed: false }];
        j.ops = vec![Op { own: vec![0], name: "Own".into(), ..Op::new(OpKind::Contour) }, Op { name: "Picked".into(), ..Op::new(OpKind::Contour) }];
        j.place();
        // (the setup's own line comes after the drawing's two outlines)
        assert_eq!(j.ops[0].chains, vec![2]);
        j.ops[1].chains = vec![2];
        j.store_setup();
        j.erase_chain(0);
        assert_eq!((j.ops[0].chains.clone(), j.ops[1].chains.clone()), (vec![1], vec![1]));
        assert!(!j.geometry.chains[1].closed, "still the line");
        // read again, the drawing as it is: each toolpath still on the line. A pick past the outlines and the
        // setup's lines points at nothing, and is lost
        j.ops.push(Op { chains: vec![9], name: "Stale".into(), ..Op::new(OpKind::Contour) });
        let fresh = j.source.clone().unwrap();
        let report = j.reload(fresh, 0.0, &mut History::default());
        // (found: the line given by hand. The toolpath cut to it is told where it is when placed)
        assert!(report.lost == ["Stale"] && report.found == 1, "{report:?}");
        assert!(j.ops[2].chains.is_empty());
        assert_eq!((j.ops[0].chains.clone(), j.ops[1].chains.clone()), (vec![1], vec![1]));
    }

    /// When the model changes, a setup that looks at it from another side keeps each toolpath on its outline
    /// where that is found again among the outlines traced from the model as it is now, whether the setup is in
    /// hand or put away; a toolpath whose outline is gone is named, with its setup, and left with none. Undo
    /// model change, putting each model back in turn, gives every toolpath back the outline it had. Before
    /// 2026-12-19 the picks were kept as numbers, which then named other outlines.
    #[test]
    fn a_turned_over_setups_picks_are_found_again_when_the_model_changes() {
        for in_hand in [false, true] {
            let mut j = blocks_job();
            let back = if in_hand { 1 } else { 0 };
            j.activate(back);
            // the first block taken out of the model a face at a time (it is the first twelve triangles), each
            // model kept with what its change did, as Undo model change keeps them
            let (mut kept, mut lost) = (Vec::new(), Vec::new());
            for _ in 0..6 {
                let was = j.source.as_ref().unwrap().model.clone().unwrap();
                let (_, picks) = j.delete_face(0, &mut History::default()).unwrap();
                lost.extend(picks.lost.clone());
                kept.push((was, picks));
            }
            assert_eq!(j.source.as_ref().unwrap().model.as_ref().unwrap().tris.len(), 12);
            assert_eq!(lost, vec!["A in Setup 2".to_string()], "in hand: {in_hand}");
            j.activate(1);
            assert_eq!(j.geometry.chains.len(), 1, "only the second block, from below");
            assert!(j.ops[0].chains.is_empty());
            assert_eq!(block_of(&j, 1), Some('B'), "in hand: {in_hand}");
            // each model put back in turn: both toolpaths are on their own blocks again
            j.activate(back);
            while let Some((m, picks)) = kept.pop() {
                assert!(j.put_model_back(m, &picks, &mut History::default()).lost.is_empty());
            }
            j.activate(1);
            assert_eq!(j.geometry.chains.len(), 2);
            assert_eq!([block_of(&j, 0), block_of(&j, 1)], [Some('A'), Some('B')], "in hand: {in_hand}");
        }
    }

    /// Putting the model back gives a toolpath that lost its outline the one it had, found by the toolpath's
    /// key and its setup's view, not by place or name: a setup taken away, a toolpath moved, renamed, or put in
    /// the place of one deleted, or another setup of the same name looking the same way, does not hand the
    /// outline to another toolpath. Before 2026-12-19 the picks were kept as numbers, which named another
    /// outline, or none, until the model was put back.
    #[test]
    fn a_lost_outline_is_given_back_to_its_own_toolpath() {
        // the first block taken out a face at a time, each model kept with what its change did
        let take_out_a = |j: &mut Job| {
            let mut kept = Vec::new();
            for _ in 0..6 {
                let was = j.source.as_ref().unwrap().model.clone().unwrap();
                let (_, picks) = j.delete_face(0, &mut History::default()).unwrap();
                kept.push((was, picks));
            }
            assert!(j.ops.iter().find(|o| o.name == "A").unwrap().chains.is_empty());
            kept
        };
        let put_back = |j: &mut Job, mut kept: Vec<(mesh::Mesh, Repicked)>| {
            let mut lost = Vec::new();
            while let Some((m, picks)) = kept.pop() {
                lost.extend(j.put_model_back(m, &picks, &mut History::default()).lost);
            }
            lost
        };
        // the top setup taken away: the bottom one is first now, and its "A" still gets its outline
        let mut j = blocks_job();
        let kept = take_out_a(&mut j);
        j.remove_setup(0);
        assert_eq!((j.setups.len(), j.setup_name.as_str()), (1, "Setup 2"));
        assert!(put_back(&mut j, kept).is_empty());
        assert_eq!([block_of(&j, 0), block_of(&j, 1)], [Some('A'), Some('B')]);
        // the toolpaths moved round, and an automatic one put where "A" was: each gets its own, and the new
        // one none
        let mut j = blocks_job();
        let kept = take_out_a(&mut j);
        j.ops.swap(0, 1);
        j.ops.insert(1, Op { name: "C".into(), ..Op::new(OpKind::Contour) });
        put_back(&mut j, kept);
        assert_eq!([block_of(&j, 0), block_of(&j, 2)], [Some('B'), Some('A')]);
        assert!(j.ops[1].chains.is_empty(), "{:?}", j.ops[1].chains);
        // a setup of the same name put in front that looks at the model the same way, with an automatic toolpath
        // named "A": it is another setup's, and is left alone
        let mut j = blocks_job();
        let kept = take_out_a(&mut j);
        j.store_setup();
        let mut twin = j.setups[1].clone();
        twin.ops = vec![Op { name: "A".into(), ..Op::new(OpKind::Contour) }];
        j.setups.insert(0, twin);
        j.active = 2;
        put_back(&mut j, kept);
        assert_eq!([block_of(&j, 0), block_of(&j, 1)], [Some('A'), Some('B')]);
        j.activate(0);
        assert!(j.ops[0].chains.is_empty(), "{:?}", j.ops[0].chains);
        // "A" deleted and another toolpath named "A" made in its place: the new one is left as it is
        let mut j = blocks_job();
        let kept = take_out_a(&mut j);
        j.ops[0] = Op { name: "A".into(), ..Op::new(OpKind::Contour) };
        put_back(&mut j, kept);
        assert!(j.ops[0].chains.is_empty(), "{:?}", j.ops[0].chains);
        assert_eq!(block_of(&j, 1), Some('B'));
        // "A" renamed: it is still the toolpath that lost the outline, and gets it back
        let mut j = blocks_job();
        let kept = take_out_a(&mut j);
        j.ops[0].name = "Back".into();
        put_back(&mut j, kept);
        assert_eq!([block_of(&j, 0), block_of(&j, 1)], [Some('A'), Some('B')]);
        // the setup turned in between: what it had was for another view, and is not given back
        let mut j = blocks_job();
        let kept = take_out_a(&mut j);
        j.placement.turn = 90.0;
        j.place();
        put_back(&mut j, kept);
        assert!(j.ops.iter().all(|o| o.chains.is_empty()), "{:?}", j.ops.iter().map(|o| &o.chains).collect::<Vec<_>>());
    }

    /// Reading the model again finds a turned-over setup's picks among the outlines traced from the new model
    /// for that side, not through the drawing's numbers; a toolpath whose outline is gone is named, once.
    #[test]
    fn reading_the_model_again_finds_a_turned_over_setups_picks() {
        for in_hand in [false, true] {
            let mut j = blocks_job();
            if !in_hand {
                j.activate(0);
            }
            // changed in CAD: the first block is gone, and the second has moved 2 mm along
            let mut fresh = two_blocks();
            fresh.tris.drain(..12);
            for t in &mut fresh.tris {
                for p in t {
                    p[0] += 2.0;
                }
            }
            let report = j.reload(mesh::geometry(fresh), 10.0, &mut History::default());
            assert_eq!((report.lost.clone(), report.found), (vec!["A in Setup 2".to_string()], 1), "in hand: {in_hand}");
            j.activate(1);
            assert!(j.ops[0].chains.is_empty());
            assert_eq!(block_of(&j, 1), Some('B'), "in hand: {in_hand}");
        }
    }

    /// The first block taken out of `blocks_job` a face at a time (it is the first twelve triangles), with the
    /// steps of `history` brought onto each change: each model kept with what its change did, as Undo model
    /// change keeps them.
    fn take_out_a(j: &mut Job, history: &mut History) -> Vec<(mesh::Mesh, Repicked)> {
        (0..6)
            .map(|_| {
                let was = j.source.as_ref().unwrap().model.clone().unwrap();
                let (_, picks) = j.delete_face(0, history).unwrap();
                (was, picks)
            })
            .collect()
    }

    /// Undoing at the top after the 3D model has changed puts back the picks a setup that looks at the model
    /// from another side had then, found again among the outlines traced from the model as it is now, as the
    /// job's own were: the model itself is not undone there, and its change is no step. Before 2026-12-19 the
    /// steps kept their picks as numbers, which pointed at another outline, or none, once the model had changed.
    #[test]
    fn undoing_at_the_top_finds_a_turned_over_setups_picks_on_the_model_as_it_is() {
        // (the bottom-up setup as it would be taken up, looked at on a copy: taking it up is a change to undo)
        let below = |j: &Job| {
            let mut c = j.clone();
            c.activate(1);
            c
        };
        // (looked at as the window looks at it, its setup in hand put away first, every frame)
        let look = |h: &mut History, j: &mut Job| {
            j.store_setup();
            h.note(j);
        };
        for in_hand in [false, true] {
            let mut j = blocks_job();
            if !in_hand {
                j.activate(0);
            }
            let mut h = History::default();
            look(&mut h, &mut j);
            // (a step to undo to: the second toolpath renamed)
            match in_hand {
                true => j.ops[1].name = "Bee".into(),
                false => j.setups[1].ops[1].name = "Bee".into(),
            }
            look(&mut h, &mut j);
            let mut kept = take_out_a(&mut j, &mut h);
            look(&mut h, &mut j);
            // undone at the top: the name, not the model. "B" stays round its block, and "A", whose block is gone,
            // has no outline, as in the job
            assert!(h.undo(&mut j), "in hand: {in_hand}");
            look(&mut h, &mut j);
            assert!(!h.can_undo(), "in hand: {in_hand}");
            let c = below(&j);
            assert_eq!((c.ops[1].name.as_str(), c.geometry.chains.len()), ("B", 1), "in hand: {in_hand}");
            assert_eq!((c.ops[0].chains.clone(), block_of(&c, 1)), (vec![], Some('B')), "in hand: {in_hand}");
            // and forward again, nothing lost on the way
            assert!(h.redo(&mut j), "in hand: {in_hand}");
            look(&mut h, &mut j);
            assert!(!h.can_redo(), "in hand: {in_hand}");
            let c = below(&j);
            assert_eq!((c.ops[1].name.as_str(), block_of(&c, 1)), ("Bee", Some('B')), "in hand: {in_hand}");
            // back again and forward again, each step still there
            assert!(h.undo(&mut j), "in hand: {in_hand}");
            look(&mut h, &mut j);
            assert!(h.redo(&mut j), "in hand: {in_hand}");
            // each model put back in turn: both toolpaths round their own blocks, in the job and in the step
            while let Some((m, picks)) = kept.pop() {
                assert!(j.put_model_back(m, &picks, &mut h).lost.is_empty(), "in hand: {in_hand}");
            }
            let c = below(&j);
            assert_eq!((c.ops[1].name.as_str(), [block_of(&c, 0), block_of(&c, 1)]), ("Bee", [Some('A'), Some('B')]), "in hand: {in_hand}");
            look(&mut h, &mut j);
            assert!(h.undo(&mut j), "in hand: {in_hand}");
            look(&mut h, &mut j);
            assert!(!h.can_undo(), "in hand: {in_hand}");
            let c = below(&j);
            assert_eq!((c.ops[1].name.as_str(), [block_of(&c, 0), block_of(&c, 1)]), ("B", [Some('A'), Some('B')]), "in hand: {in_hand}");
        }
    }

    /// A step is given back just as it was kept when placing it again moves nothing in it: the copy of the setup
    /// in hand among the setups, which the window puts away only while it shows the setups (never for a lathe
    /// job), is left as the step had it, and Undo and Redo give back the job exactly.
    #[test]
    fn undoing_gives_back_each_step_just_as_it_was_kept() {
        let held = |j: &Job| j.setups.iter().map(|s| (s.ops.first().map(|o| o.name.clone()), s.turn.as_ref().map(|t| t.bar))).collect::<Vec<_>>();
        for lathe in [false, true] {
            let mut j = plate();
            if lathe {
                j.turn = Some(turn::TurnJob::default());
            }
            j.ops = vec![Op::new(OpKind::Contour)];
            j.place();
            j.store_setup();
            assert!(j.source.is_some() && j.setups.len() == 1, "lathe: {lathe}");
            let mut h = History::default();
            h.note(&mut j);
            // (changed in hand only, as the window changes a job while it does not show the setups)
            j.ops[0].name = "In hand".into();
            if let Some(t) = j.turn.as_mut() {
                t.bar = 46.0;
            }
            h.note(&mut j);
            assert_ne!(j.setups[0], j.in_hand(), "lathe: {lathe}");
            let before = j.clone();
            j.ops[0].name = "Changed".into();
            if let Some(t) = j.turn.as_mut() {
                t.bar = 0.001;
            }
            h.note(&mut j);
            let after = j.clone();
            assert!(h.undo(&mut j), "lathe: {lathe}");
            assert!(j == before, "lathe: {lathe}: {:?} / {:?}", held(&j), held(&before));
            assert!(h.redo(&mut j), "lathe: {lathe}");
            assert!(j == after, "lathe: {lathe}: {:?} / {:?}", held(&j), held(&after));
        }
    }

    /// A step kept to undo to gets back its picks through several changes to the model put back in turn, each
    /// change's record found for it by the key the change before gave it: an outline made smaller twice is not
    /// found again the other way, from the smaller to the larger, which a toolpath of a step would otherwise
    /// need.
    #[test]
    fn a_step_gets_its_picks_back_through_several_changes_to_the_model() {
        // three squares one above the other on one centre, 20, 13 and 8 across: from below, the outline of the
        // largest left
        let mut m = mesh::Mesh::default();
        for (half, z) in [(10.0f32, 0.0f32), (6.5, 10.0), (4.0, 20.0)] {
            let c = [[10.0 - half, 10.0 - half, z], [10.0 + half, 10.0 - half, z], [10.0 + half, 10.0 + half, z], [10.0 - half, 10.0 + half, z]];
            m.tris.push([c[0], c[1], c[2]]);
            m.tris.push([c[0], c[2], c[3]]);
        }
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        j.place();
        j.add_setup();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        let across = |j: &Job| j.geometry.chains.iter().map(|c| c.bounds().map(|(lo, hi)| (hi[0] - lo[0]).round())).collect::<Vec<_>>();
        assert_eq!(across(&j), vec![Some(20.0)]);
        let mut h = History::default();
        h.note(&mut j);
        // (a step to undo to: the toolpath renamed)
        j.ops[0].name = "Square".into();
        h.note(&mut j);
        // the largest square taken out, then the next: the toolpath on the outline left each time
        let mut kept = Vec::new();
        for left in [13.0, 8.0] {
            let was = j.source.as_ref().unwrap().model.clone().unwrap();
            let (_, picks) = j.delete_face(0, &mut h).unwrap();
            assert_eq!((across(&j), j.ops[0].chains.clone(), picks.lost.len()), (vec![Some(left)], vec![0], 0));
            kept.push((was, picks));
        }
        // both put back: the toolpath of the step is on the largest outline again, as the job's is
        while let Some((m, picks)) = kept.pop() {
            assert!(j.put_model_back(m, &picks, &mut h).lost.is_empty());
        }
        assert_eq!((across(&j), j.ops[0].chains.clone()), (vec![Some(20.0)], vec![0]));
        assert!(h.undo(&mut j));
        assert_ne!(j.ops[0].name, "Square");
        assert_eq!((across(&j), j.ops[0].chains.clone()), (vec![Some(20.0)], vec![0]));
    }

    /// A toolpath left to find its outlines for itself in a step kept to undo to is left so as the model is put
    /// back, though the job's toolpath, of which it is a copy, lost the outline it was given since: what was done
    /// to the job's is not the step's to take. Before this was put right the step's was given that outline.
    #[test]
    fn a_steps_toolpath_left_to_find_its_outlines_is_left_so_as_the_model_is_put_back() {
        let mut j = blocks_job();
        let a = j.ops[0].chains.clone();
        let mut h = History::default();
        h.note(&mut j);
        // "A" left to find its outlines in a step, then given its block's again: the job's "A" is round the block
        // taken out below
        j.ops[0].chains.clear();
        h.note(&mut j);
        j.ops[0].chains = a;
        h.note(&mut j);
        let mut kept = take_out_a(&mut j, &mut h);
        assert!(j.ops[0].chains.is_empty());
        while let Some((m, picks)) = kept.pop() {
            assert!(j.put_model_back(m, &picks, &mut h).lost.is_empty());
        }
        assert_eq!(block_of(&j, 0), Some('A'));
        assert!(h.undo(&mut j));
        assert!(j.ops[0].chains.is_empty(), "{:?}", j.ops[0].chains);
        assert!(h.undo(&mut j));
        assert_eq!(block_of(&j, 0), Some('A'));
        assert!(!h.can_undo());
    }

    /// A toolpath of a step kept to undo to that a change to the model left with no outline is told of as the Undo
    /// at the top goes back to the step, once, and not once the model is put back: the job's own are told of as
    /// the model is changed, and the job's "A" here keeps its outline.
    #[test]
    fn a_steps_toolpath_left_with_no_outline_is_told_of_as_the_step_is_gone_back_to() {
        let mut j = blocks_job();
        let b = j.ops[1].chains.clone();
        let mut h = History::default();
        h.note(&mut j);
        j.ops[0].chains = b;
        h.note(&mut j);
        let mut kept = take_out_a(&mut j, &mut h);
        assert!(kept.iter().all(|(_, picks)| picks.lost.is_empty()));
        assert_eq!(block_of(&j, 0), Some('B'));
        assert!(j.take_lost_outlines().is_empty());
        assert!(h.undo(&mut j));
        assert!(j.ops[0].chains.is_empty());
        assert_eq!(j.take_lost_outlines(), vec!["A in Setup 2".to_string()]);
        assert!(j.take_lost_outlines().is_empty());
        assert!(h.redo(&mut j));
        assert!(j.take_lost_outlines().is_empty());
        // the model put back: the step's "A" has its outline again, and nothing is told
        while let Some((m, picks)) = kept.pop() {
            assert!(j.put_model_back(m, &picks, &mut h).lost.is_empty());
        }
        assert!(h.undo(&mut j));
        assert_eq!((block_of(&j, 0), j.take_lost_outlines()), (Some('A'), Vec::<String>::new()));
    }

    /// Only the setups of the steps kept to undo to with outlines picked have their outlines traced again as the
    /// model changes, besides the job's own: a step that only tried another side, which let go of its picks, has
    /// nothing to find again, and tracing a model is slow.
    #[test]
    fn only_the_steps_setups_with_outlines_picked_are_traced_again() {
        let mut j = blocks_job();
        let mut h = History::default();
        h.note(&mut j);
        // the setup in hand tried left side up, which lets go of its picks, then put back bottom up
        let bottom = j.placement;
        j.placement.up = Up::Left;
        j.place();
        assert!(j.ops.iter().all(|o| o.chains.is_empty()));
        h.note(&mut j);
        j.placement = bottom;
        j.place();
        h.note(&mut j);
        assert_eq!(h.past.len(), 2);
        let views: Vec<View> = j.views_kept(&h).iter().map(|p| j.view_of(p)).collect();
        assert_eq!(views, vec![j.view_of(&bottom)]);
    }

    /// What a change to a face of the model records is each for a toolpath there is, in the job or in a step kept
    /// to undo to: none for the job as it was last looked at, which is the job itself, looked at afresh after.
    #[test]
    fn a_face_changed_records_only_toolpaths_there_are() {
        let mut j = blocks_job();
        let mut h = History::default();
        h.note(&mut j);
        j.ops[1].name = "Bee".into();
        h.note(&mut j);
        let mut records = 0;
        for _ in 0..6 {
            let (_, picks) = j.delete_face(0, &mut h).unwrap();
            let keys: Vec<OpKey> = std::iter::once(&j).chain(&h.past).chain(&h.future).flat_map(|s| s.ops.iter().chain(s.setups.iter().flat_map(|s| s.ops.iter()))).map(|o| o.key).collect();
            for g in &picks.changed {
                assert!(keys.iter().any(|k| k.is(g.key)), "{g:?}");
            }
            records += picks.changed.len();
        }
        assert!(records > 0);
    }

    /// A step kept to undo to with a setup the job no longer has has its picks found again as well, the way that
    /// setup looks at the model traced for it alone.
    #[test]
    fn a_steps_setup_the_job_no_longer_has_has_its_picks_found_again() {
        let mut j = blocks_job();
        let mut h = History::default();
        h.note(&mut j);
        // the setup that looks from below taken away: the job has only the one top up
        j.remove_setup(1);
        assert_eq!((j.setups.len(), j.placement.up), (1, Up::Top));
        h.note(&mut j);
        take_out_a(&mut j, &mut h);
        // undone: the setup from below is back, its "B" round its block as the model is now and its "A" with none
        assert!(h.undo(&mut j));
        assert_eq!((j.setups.len(), j.placement.up), (2, Up::Bottom));
        assert_eq!((j.ops[0].chains.clone(), block_of(&j, 1)), (vec![], Some('B')));
    }

    /// A change not yet looked at when a face of the model is changed, or the model read again, is a step of its
    /// own to undo, from before the model changed: it is not lost with the change to the model, nor taken back with
    /// the reading again.
    #[test]
    fn a_change_not_yet_looked_at_is_a_step_of_its_own_as_the_model_changes() {
        // a face taken out: the renaming undone, with the model left as it is
        let mut j = blocks_job();
        let mut h = History::default();
        h.note(&mut j);
        j.ops[1].name = "Bee".into();
        take_out_a(&mut j, &mut h);
        h.note(&mut j);
        assert!(h.undo(&mut j));
        assert_eq!(j.ops[1].name, "B");
        assert!(!h.can_undo());
        // the file read again: undone, the renaming stays; undone again, it goes
        let mut j = blocks_job();
        let mut h = History::default();
        h.note(&mut j);
        j.ops[1].name = "Bee".into();
        let mut fresh = two_blocks();
        fresh.tris.drain(..12);
        let _ = j.reload(mesh::geometry(fresh), 10.0, &mut h);
        h.note(&mut j);
        assert!(h.undo(&mut j));
        assert_eq!(j.ops[1].name, "Bee");
        assert!(h.undo(&mut j));
        assert_eq!(j.ops[1].name, "B");
    }

    /// When the model is put back, each step kept to undo to gets back the picks it had itself, though the job,
    /// or another step, had the same toolpath on other outlines that the change took to the same ones: each
    /// toolpath of a step is told apart from the others as the change is recorded.
    #[test]
    fn each_step_gets_its_own_picks_back_with_the_model() {
        let mut j = blocks_job();
        let (a, b) = (j.ops[0].chains[0], j.ops[1].chains[0]);
        let mut h = History::default();
        h.note(&mut j);
        // "A" round the second block, then round both: three steps, the first with "A" round its own block
        j.ops[0].chains = vec![b];
        h.note(&mut j);
        j.ops[0].chains = vec![a, b];
        h.note(&mut j);
        // the first block taken out: "A" is round the second block in the job and in the step before, and has no
        // outline in the first
        let mut kept = take_out_a(&mut j, &mut h);
        assert_eq!(block_of(&j, 0), Some('B'));
        assert!(h.undo(&mut j));
        assert_eq!(block_of(&j, 0), Some('B'));
        assert!(h.undo(&mut j));
        assert!(j.ops[0].chains.is_empty());
        assert!(h.redo(&mut j) && h.redo(&mut j));
        // each model put back in turn: "A" round both blocks in the job, round the second in the step before,
        // and round the first in the first
        while let Some((m, picks)) = kept.pop() {
            assert!(j.put_model_back(m, &picks, &mut h).lost.is_empty());
        }
        assert_eq!(j.ops[0].chains, vec![a, b]);
        assert!(h.undo(&mut j));
        assert_eq!(j.ops[0].chains, vec![b]);
        assert!(h.undo(&mut j));
        assert_eq!(j.ops[0].chains, vec![a]);
        assert!(!h.can_undo());
    }

    /// Reading the model again finds the picks of each step kept to undo to on the new model as well: undoing at
    /// the top afterwards puts a setup that looks at the model from another side back on the outlines the step
    /// had, found again among those traced from the new model, not on what their old numbers name in it.
    #[test]
    fn reading_the_model_again_finds_the_picks_of_each_step_too() {
        let mut j = blocks_job();
        let mut h = History::default();
        h.note(&mut j);
        // (a step to undo to: the second toolpath renamed)
        j.ops[1].name = "Bee".into();
        h.note(&mut j);
        // changed in CAD: the first block is gone, and the second has moved 2 mm along
        let mut fresh = two_blocks();
        fresh.tris.drain(..12);
        for t in &mut fresh.tris {
            for p in t {
                p[0] += 2.0;
            }
        }
        let report = j.reload(mesh::geometry(fresh), 10.0, &mut h);
        assert_eq!(report.lost, vec!["A in Setup 2".to_string()]);
        assert_eq!((j.ops[0].chains.clone(), block_of(&j, 1)), (vec![], Some('B')));
        // reading the file again is a step: undone, then the name undone, "B" is round its block as it is now
        h.note(&mut j);
        for name in ["Bee", "B"] {
            assert!(h.undo(&mut j));
            assert_eq!((j.ops[1].name.as_str(), j.geometry.chains.len()), (name, 1));
            assert_eq!((j.ops[0].chains.clone(), block_of(&j, 1)), (vec![], Some('B')), "{name}");
        }
    }

    /// A turn of a setup that looks at a model from another side, not placed yet when the setup is left, lets
    /// go of its picks as placing it would have: they were made on the outlines traced for the turn before.
    #[test]
    fn a_turn_not_yet_placed_lets_go_of_the_picks_on_leaving() {
        let mut j = blocks_job();
        j.placement.turn = 90.0;
        j.activate(0);
        j.activate(1);
        assert!(j.ops.iter().all(|o| o.chains.is_empty()));
        // and when another setup is taken away from under it
        let mut j = blocks_job();
        j.placement.turn = 90.0;
        j.remove_setup(0);
        assert_eq!(j.setup_name, "Setup 2");
        assert!(j.ops.iter().all(|o| o.chains.is_empty()));
        // and when the model is read again before it is placed
        let mut j = blocks_job();
        j.placement.turn = 180.0;
        j.reload(mesh::geometry(two_blocks()), 10.0, &mut History::default());
        assert!(j.ops.iter().all(|o| o.chains.is_empty()));
    }

    /// A turn is the same turn however it is written: -90, 270 and 630 trace the same outlines, and the picks
    /// stay. So does a turn kept in a job saved before 2026-12-19, written another way round.
    #[test]
    fn a_turn_written_another_way_keeps_the_picks() {
        let mut j = blocks_job();
        j.placement.turn = 270.0;
        j.place();
        // (turned a quarter, the outlines are traced again: picked again)
        j.ops[0].chains = vec![0];
        for turn in [-90.0, 630.0, 270.0] {
            j.placement.turn = turn;
            j.place();
            assert_eq!(j.ops[0].chains, vec![0], "turned {turn}");
        }
        j.traced = Some((Up::Bottom, -90_000));
        j.place();
        assert_eq!(j.ops[0].chains, vec![0]);
    }

    #[test]
    fn clamps_are_cleared_and_collisions_reported() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], ..Op::new(OpKind::Contour) });
        j.place();
        assert!(post(&j).notes.is_empty());
        // a clamp out of the way: travel just goes higher
        j.clamps.push(Clamp { name: "Back clamp".into(), at: [100.0, 100.0], size: [20.0, 10.0], height: 30.0, ..Default::default() });
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.text.contains("G43 H1 Z32."), "{}", posted.text.lines().take(12).collect::<Vec<_>>().join("\n"));
        // one sitting on the edge the contour runs round: with collisions avoided the cutter lifts over it,
        // travelling at the clearance height, and the rest of the outline is cut
        j.clamps[0].at = [60.0, 30.0];
        let lifted = post(&j);
        assert_eq!(lifted.notes.len(), 1, "{:?}", lifted.notes);
        assert!(lifted.notes[0].starts_with("Not cut: Contour (1): lifts over Back clamp in 1 place, to keep clear of it"), "{}", lifted.notes[0]);
        assert!(lifted.text.contains("( CONTOUR )") && lifted.summary[0].is_some_and(|s| s.0 > 50.0), "{:?}", lifted.summary);
        // (no cutting move passes within the cutter's radius of the clamp, and no move at all passes through it below its top)
        let lines = crate::gcode::parse::parse_program(&lifted.text);
        let run = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        let (lo, hi, top) = ([60.0 - 3.0, 30.0 - 3.0], [80.0 + 3.0, 40.0 + 3.0], j.top + 30.0);
        for s in run.segments.iter().skip(1) {
            let low = s.from[2].min(s.to[2]);
            assert!(low >= top - 1e-6 || !crosses_box([s.from[0], s.from[1]], [s.to[0], s.to[1]], [lo[0] + 0.01, lo[1] + 0.01], [hi[0] - 0.01, hi[1] - 0.01]), "line {}: {:?} -> {:?}", s.line + 1, s.from, s.to);
        }
        // not avoided, the toolpath is left out whole
        j.collide.avoid = false;
        let posted = post(&j);
        assert_eq!(posted.notes.len(), 1, "{:?}", posted.notes);
        assert!(posted.notes[0].starts_with("Contour: left out of the program, because the tool would run into Back clamp"), "{}", posted.notes[0]);
        // and the toolpath is not in the program: the tool is never sent into what holds the part
        assert!(!posted.text.contains("( CONTOUR )") && !posted.text.contains("G1 "), "{}", posted.text);
        assert!(posted.summary[0].is_none());
        // with the clamp moved away again, it is posted as before
        j.clamps[0].at = [100.0, 100.0];
        assert!(post(&j).text.contains("( CONTOUR )"));
    }

    #[test]
    fn each_setup_keeps_its_own_work() {
        let mut j = plate();
        j.place();
        j.ops.push(Op::new(OpKind::Pocket));
        j.clamps.push(Clamp::default());
        j.add_setup();
        assert_eq!((j.setups.len(), j.active, j.setup_name.as_str()), (2, 1, "Setup 2"));
        assert_eq!((j.wcs, j.program, j.placement.up), (55, 1001, Up::Bottom));
        assert!(j.ops.is_empty() && j.clamps.is_empty());
        j.ops.push(Op::new(OpKind::Drill));
        // back to the first: its toolpath and clamp are there, the part the right way up again
        j.activate(0);
        assert_eq!((j.ops.len(), j.ops[0].kind, j.clamps.len(), j.wcs, j.placement.up), (1, OpKind::Pocket, 1, 54, Up::Top));
        assert_eq!(j.geometry.holes[0].at, [20.0, 30.0]);
        j.activate(1);
        assert_eq!((j.ops[0].kind, j.wcs), (OpKind::Drill, 55));
        // saved and read back, both setups are still there
        let back: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap()).unwrap();
        assert_eq!((back.setups.len(), back.active, back.ops.len()), (2, 1, 1));
        // removing the second leaves the first in hand
        j.remove_setup(1);
        assert_eq!((j.setups.len(), j.active, j.ops[0].kind), (1, 0, OpKind::Pocket));
    }
}

#[cfg(test)]
mod rough_tests {
    use super::*;

    #[test]
    fn distances_are_exact() {
        // one marked cell in a 7 x 5 grid
        let mut m = vec![false; 35];
        m[2 * 7 + 3] = true;
        let d = distances(&m, 7, 5);
        assert_eq!(d[2 * 7 + 3], 0.0);
        assert!((d[2 * 7 + 6] - 3.0).abs() < 1e-5);
        assert!((d[0] - (9.0f32 + 4.0).sqrt()).abs() < 1e-5);
        assert!((d[4 * 7 + 4] - (1.0f32 + 4.0).sqrt()).abs() < 1e-5);
        // nothing marked: nothing is near
        assert!(distances(&[false; 12], 4, 3).iter().all(|v| *v > 1000.0));
    }

    fn block_job() -> Job {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.stock = StockDef { side: 4.0, top: 1.0, ..Default::default() };
        j.place();
        j
    }

    fn length(p: &Plan) -> f64 {
        p.paths3.iter().map(|q| q.windows(2).map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2) + (w[1][2] - w[0][2]).powi(2)).sqrt()).sum::<f64>()).sum()
    }

    #[test]
    fn five_axis_roughing_leans_the_tool_away_from_walls() {
        use crate::gcode::interp::rot_apply;
        let mut j = block_job();
        // upright, as on any machine
        let op = Op { lean: 20.0, ..Op::new(OpKind::Rough) };
        let upright = plan_oriented(&op, &j, None);
        assert!(upright.note.is_none() && upright.paths5.is_empty() && !upright.paths3.is_empty(), "{:?}", upright.note);
        // on a 5-axis machine the same passes, each place with the tool's direction
        j.rotary = RotaryAxes::Five;
        let p = plan_oriented(&op, &j, None);
        assert!(p.note.is_none() && p.paths3.is_empty() && p.on_part, "{:?}", p.note);
        assert_eq!(p.paths5.len(), upright.paths3.len());
        let r = op.diameter / 2.0;
        let (mut leaning, mut most) = (0usize, 0.0f64);
        for (a, b) in upright.paths3.iter().zip(&p.paths5) {
            assert_eq!(a.len(), b.len());
            for (q, t) in a.iter().zip(b) {
                // never more than asked for
                assert!(t[3] >= 0.0 && t[3] <= 20.0 + 1e-9, "{t:?}");
                most = most.max(t[3]);
                if t[3] > 1.0 {
                    leaning += 1;
                }
                // an end mill turns about the middle of its end, which stays over the same place, lifted so that its
                // lower edge comes no deeper than the upright pass: never lower, and by no more than that
                assert!((t[0] - q[0]).abs() < 1e-9 && (t[1] - q[1]).abs() < 1e-9);
                let lift = t[2] - q[2];
                assert!(lift >= -1e-9 && (lift - r * t[3].to_radians().sin()).abs() < 1e-9, "{lift}");
                let axis = rot_apply([t[3], 0.0, t[4]], [0.0, 0.0, 1.0]);
                assert!(axis[2] > 0.0);
                // its lowest edge: the middle of the end, down the slope of the tilted end by a radius
                let flat = axis[0].hypot(axis[1]);
                let lowest = t[2] - r * flat;
                assert!(lowest >= q[2] - 1e-9, "{lowest} {}", q[2]);
            }
        }
        // beside the pyramid the tool does lean, as far as asked; out in the open it stands upright
        assert!(leaning > 20 && most > 15.0, "{leaning} {most}");
        assert!(p.paths5.iter().flatten().any(|t| t[3] < 0.5));
        // and it leans away from the model: the top of the tool is further from the model's middle than its tip is
        let (lo, hi) = j.geometry.model.as_ref().unwrap().bounds().unwrap();
        let mid = [(lo[0] + hi[0]) as f64 / 2.0, (lo[1] + hi[1]) as f64 / 2.0];
        let (mut away, mut toward) = (0, 0);
        for t in p.paths5.iter().flatten().filter(|t| t[3] > 10.0) {
            let axis = rot_apply([t[3], 0.0, t[4]], [0.0, 0.0, 1.0]);
            let out = [t[0] - mid[0], t[1] - mid[1]];
            if axis[0] * out[0] + axis[1] * out[1] > 0.0 { away += 1 } else { toward += 1 }
        }
        assert!(away > 3 * toward.max(1), "{away} {toward}");
        // a ball tool turns about the middle of its ball instead: that point does not move
        let ball = Op { lean: 20.0, tool_kind: ToolKind::Ball, ..Op::new(OpKind::Rough) };
        let j3 = Job { rotary: RotaryAxes::None, ..j.clone() };
        let (flat, tilted) = (plan_oriented(&ball, &j3, None), plan_oriented(&ball, &j, None));
        for (q, t) in flat.paths3.iter().flatten().zip(tilted.paths5.iter().flatten()) {
            let axis = rot_apply([t[3], 0.0, t[4]], [0.0, 0.0, 1.0]);
            let centre = [t[0] + r * axis[0], t[1] + r * axis[1], t[2] + r * axis[2]];
            assert!((centre[0] - q[0]).abs() < 1e-9 && (centre[1] - q[1]).abs() < 1e-9 && (centre[2] - q[2] - r).abs() < 1e-9);
        }
        // with no lean asked for it is the upright toolpath as before, 5-axis machine or not
        let plain = plan_oriented(&Op::new(OpKind::Rough), &j, None);
        assert!(plain.paths5.is_empty() && plain.paths3 == plan_oriented(&Op::new(OpKind::Rough), &j3, None).paths3);
        // and the program for it is written with the tool's angles, and runs clean
        j.ops = vec![op];
        let posted = post(&j);
        assert!(posted.text.contains("G43.4") && posted.text.contains(" A") && posted.text.contains(" C"), "{}", posted.text.lines().take(20).collect::<Vec<_>>().join("\n"));
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
    }

    #[test]
    fn a_picked_face_becomes_outlines_for_a_toolpath() {
        let mut j = block_job();
        let model = j.geometry.model.clone().unwrap();
        let down = |p: [f32; 3]| [p[0], p[1]];
        let (lo, _) = model.bounds().unwrap();
        // the top of the plate, picked from above at a place clear of the pyramid and the hole
        let tri = model.pick([lo[0] as f32 + 50.0, lo[1] as f32 + 8.0], [0.0, 0.0, 1.0], down).unwrap();
        let chains_before = j.geometry.chains.len();
        let PickedFace { outlines: made, level, edge, .. } = j.outline_face(tri).unwrap();
        // its rectangle and the hole through it (and the pyramid's foot, where that is joined to it)
        assert!(made.len() >= 2 && j.geometry.chains.len() == chains_before + made.len(), "{made:?}");
        assert!(made.iter().all(|k| j.geometry.chains[*k].closed));
        let widest = made.iter().map(|k| { let (a, b) = bounds_of(j.geometry.chains[*k].pts.iter().copied()).unwrap(); b[0] - a[0] }).fold(0.0, f64::max);
        assert!((widest - 60.0).abs() < 1e-3, "{widest}");
        // level, at the plate's top; its edge comes back as points in space for showing
        let z = level.expect("the plate's top is level");
        assert!(edge.iter().flatten().all(|p| (p[2] - z).abs() < 1e-3) && !edge.is_empty());
        // a 3D toolpath given those outlines is kept inside the biggest of them
        let big = *made.iter().max_by(|a, b| j.geometry.chains[**a].area().abs().total_cmp(&j.geometry.chains[**b].area().abs())).unwrap();
        let p = plan(&Op { chains: vec![big], ..Op::new(OpKind::Surface) }, &j.geometry);
        assert!(p.note.is_none() && !p.paths3.is_empty(), "{:?}", p.note);
        // a side of the pyramid: sloping, so no level, but an outline all the same (a triangle, seen from above)
        let slope = model.pick([lo[0] as f32 + 12.0, lo[1] as f32 + 16.0], [0.0, 0.0, 1.0], down).unwrap();
        let PickedFace { outlines: made2, level: level2, .. } = j.outline_face(slope).unwrap();
        assert!(made2.len() == 1 && level2.is_none() && j.geometry.chains[made2[0]].pts.len() == 3);
        // an upright wall is only a line from above: refused, and nothing is added (on the sample STEP block)
        let step = step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let mut k = Job { geometry: mesh::geometry(step), ..Default::default() };
        k.place();
        let m = k.geometry.model.clone().unwrap();
        let (a, b) = m.bounds().unwrap();
        let wall = m.pick([(a[0] + 0.12 * (b[0] - a[0])) as f32, (a[2] + 0.5 * (b[2] - a[2])) as f32], [0.0, -1.0, 0.0], |p| [p[0], p[2]]).unwrap();
        let count = k.geometry.chains.len();
        assert!(k.outline_face(wall).is_err_and(|e| e.contains("stands upright")));
        assert_eq!(k.geometry.chains.len(), count);
        // its top, one of the file's own faces, is level and comes out as one square outline
        let top = m.pick([(a[0] + 0.12 * (b[0] - a[0])) as f32, (a[1] + 0.5 * (b[1] - a[1])) as f32], [0.0, 0.0, 1.0], |p| [p[0], p[1]]).unwrap();
        let PickedFace { outlines: made, level, .. } = k.outline_face(top).unwrap();
        assert!(made.len() == 1 && k.geometry.chains[made[0]].pts.len() == 4 && level.is_some(), "{made:?}");
        // no model, no face
        let mut flat = Job::default();
        assert!(flat.outline_face(0).is_err());
    }

    #[test]
    fn a_models_holes_can_be_closed_and_its_faces_taken_out() {
        let mut j = block_job();
        let model = j.geometry.model.clone().unwrap();
        let down = |p: [f32; 3]| [p[0], p[1]];
        let (lo, hi) = model.bounds().unwrap();
        // the hole goes right through the plate at its middle: looking down it there is nothing there
        let hole = [lo[0] as f32 + 30.0, lo[1] as f32 + 20.0];
        assert!(model.pick(hole, [0.0, 0.0, 1.0], down).is_none());
        let height_at = |j: &Job, x: f64, y: f64| {
            let hm = mesh::HeightMap::new(j.geometry.model.as_ref().unwrap(), 200, 1.0).unwrap();
            hm.drop_cutter(x, y, &mesh::Cutter { radius: 0.5, corner: 0.0, taper: 0.0 })
        };
        let plate_top = height_at(&j, lo[0] + 50.0, lo[1] + 8.0);
        assert!(height_at(&j, lo[0] + 30.0, lo[1] + 20.0) < plate_top - 5.0);
        // close the holes in the plate's top face
        let top = model.pick([lo[0] as f32 + 50.0, lo[1] as f32 + 8.0], [0.0, 0.0, 1.0], down).unwrap();
        let before = model.tris.len();
        let (closed, picks) = j.fill_face_holes(top, &mut History::default()).unwrap();
        assert!(picks.lost.is_empty() && picks.changed.is_empty());
        assert!(closed >= 1, "{closed}");
        let after = j.geometry.model.clone().unwrap();
        assert!(after.tris.len() > before);
        // the model is no bigger for it, and now the top is whole: something is there under the pointer, level with the plate
        let (lo2, hi2) = after.bounds().unwrap();
        assert!((0..3).all(|k| (lo2[k] - lo[k]).abs() < 1e-6 && (hi2[k] - hi[k]).abs() < 1e-6));
        let cap = after.pick(hole, [0.0, 0.0, 1.0], down).expect("the hole is covered");
        assert!(after.tris[cap].iter().all(|p| (p[2] as f64 - plate_top).abs() < 1e-3));
        assert!((height_at(&j, lo[0] + 30.0, lo[1] + 20.0) - plate_top).abs() < 1e-3);
        // a surface pass used to dip into the hole; now nothing near it goes below the plate's top
        let dips = |j: &Job| {
            let p = plan(&Op { step_over: 0.5, ..Op::new(OpKind::Surface) }, &j.geometry);
            p.paths3.iter().flatten().filter(|q| (q[0] - lo[0] - 30.0).hypot(q[1] - lo[1] - 20.0) < 4.5 && q[2] < plate_top - 0.5).count()
        };
        assert!(dips(&block_job()) > 0);
        assert_eq!(dips(&j), 0);
        // done twice, there is nothing left to close
        let again = j.geometry.model.as_ref().unwrap().pick([lo[0] as f32 + 50.0, lo[1] as f32 + 8.0], [0.0, 0.0, 1.0], down).unwrap();
        assert!(j.fill_face_holes(again, &mut History::default()).is_err_and(|e| e.contains("no holes")));
        // ---- a face taken out: one side of the pyramid
        let m = j.geometry.model.clone().unwrap();
        let slope = m.pick([lo[0] as f32 + 12.0, lo[1] as f32 + 16.0], [0.0, 0.0, 1.0], down).unwrap();
        let (gone, _) = j.delete_face(slope, &mut History::default()).unwrap();
        assert_eq!((gone, j.geometry.model.as_ref().unwrap().tris.len()), (1, m.tris.len() - 1));
        // through the gap the plate's top is what is seen now, where the slope was
        let seen = j.geometry.model.as_ref().unwrap().pick([lo[0] as f32 + 12.0, lo[1] as f32 + 16.0], [0.0, 0.0, 1.0], down).unwrap();
        assert!(j.geometry.model.as_ref().unwrap().tris[seen].iter().all(|p| (p[2] as f64) < plate_top + 1e-3));
        // the whole of a one-face model cannot be taken out
        let mut flat = Job { geometry: Geometry { model: Some(mesh::Mesh { tris: vec![[[0.0, 0.0, 0.0], [5.0, 0.0, 0.0], [0.0, 5.0, 0.0]]], face: Vec::new() }), ..Default::default() }, ..Default::default() };
        assert!(flat.delete_face(0, &mut History::default()).is_err_and(|e| e.contains("whole model")));
        assert!(Job::default().fill_face_holes(0, &mut History::default()).is_err());
    }

    /// Roughing the test block (a plate with a pyramid on it and a hole
    /// through it) out of stock a little bigger all round.
    #[test]
    fn roughing_clears_the_stock_and_keeps_off_the_model() {
        let j = block_job();
        let op = Op::new(OpKind::Rough);
        let p = plan(&op, &j.geometry);
        assert!(p.note.is_none(), "{:?}", p.note);
        assert!(p.paths3.len() > 10);
        let hm = mesh::HeightMap::new(j.geometry.model.as_ref().unwrap(), 320, 11.0).unwrap();
        let (mut top, mut low) = (f64::MIN, f64::MAX);
        for path in &p.paths3 {
            for w in path.windows(2) {
                // along each move, the flat end of the tool stays above the model
                for s in 0..=4 {
                    let f = s as f64 / 4.0;
                    let q = [w[0][0] + (w[1][0] - w[0][0]) * f, w[0][1] + (w[1][1] - w[0][1]) * f, w[0][2] + (w[1][2] - w[0][2]) * f];
                    let touch = hm.drop(q[0], q[1], 3.0, false);
                    assert!(q[2] >= touch - 0.05 || touch <= 0.0, "{q:?} below {touch}");
                    top = top.max(q[2]);
                    low = low.min(q[2]);
                }
            }
        }
        // from the first level under the stock's top, down to the foot of the model
        assert!(top <= 17.0 + 1e-9 && top > 14.0, "{top}");
        assert!(low.abs() < 1e-9, "{low}");
        // nothing is cut on the plate itself at the levels the pyramid stands in: the
        // tool is over the plate (z 10) only above it
        assert!(p.paths3.iter().flatten().filter(|q| q[0] > 5.0 && q[0] < 55.0 && q[1] > 5.0 && q[1] < 35.0 && (q[0] - 30.0).hypot(q[1] - 20.0) > 6.0).all(|q| q[2] >= 10.0 + 0.5 - 1e-6));
        // (except down the hole through the plate, which the tool fits into)
        assert!(p.paths3.iter().flatten().any(|q| (q[0] - 30.0).hypot(q[1] - 20.0) < 2.5 && q[2] < 5.0));
        // a depth limit stops it short
        let shallow = plan(&Op { depth: 5.0, ..op.clone() }, &j.geometry);
        assert!(shallow.paths3.iter().flatten().all(|q| q[2] >= 12.0 - 1e-9));
    }

    #[test]
    fn rest_roughing_cuts_only_what_the_bigger_tool_left() {
        let j = block_job();
        let all = plan(&Op { diameter: 4.0, ..Op::new(OpKind::Rough) }, &j.geometry);
        let rest = plan(&Op { diameter: 4.0, rest_tool: 16.0, ..Op::new(OpKind::Rough) }, &j.geometry);
        assert!(rest.note.is_none(), "{:?}", rest.note);
        let (a, b) = (length(&all), length(&rest));
        // some work, far less than doing it all again: the 10 mm hole, which a 16 mm tool cannot enter, and the corners
        assert!(b > 20.0 && b < a * 0.5, "{b} of {a}");
        // down the hole in the middle of the plate, where the big tool could not go
        assert!(rest.paths3.iter().flatten().any(|q| (q[0] - 30.0).hypot(q[1] - 20.0) < 3.0 && q[2] < 9.0));
        // a rest tool no bigger than this one means no rest roughing at all
        assert_eq!(length(&plan(&Op { diameter: 4.0, rest_tool: 4.0, ..Op::new(OpKind::Rough) }, &j.geometry)), a);
    }

    #[test]
    fn the_roughing_program_checks_clean() {
        let mut j = block_job();
        j.ops = vec![Op::new(OpKind::Rough), Op { tool: 2, ..Op::new(OpKind::Surface) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some()));
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert!(plan(&Op::new(OpKind::Rough), &Geometry::default()).note.is_some());

        // run the program against the stock: no rapid move may pass through material
        let (lo, hi) = j.stock_box.unwrap();
        let mut stock = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 240);
        let first_cut = a.segments.iter().position(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).unwrap();
        for (k, s) in a.segments.iter().enumerate() {
            let rapid = s.kind == crate::gcode::interp::MoveKind::Rapid;
            if rapid && k < first_cut {
                continue;
            }
            let tool = if s.tool == 2 { crate::stock::ToolShape::new(6.0, ToolKind::Ball) } else { crate::stock::ToolShape::flat(6.0) };
            stock.cut(s.from, s.to, tool, rapid);
        }
        assert_eq!(stock.rapid_hits, 0);
        // and what is left is the model with a little on it, not less: nowhere is the
        // stock lower than the model stands
        let hm = mesh::HeightMap::new(j.geometry.model.as_ref().unwrap(), 240, 0.0).unwrap();
        let mut worst = 0.0f64;
        for jj in 0..hm.ny {
            for ii in 0..hm.nx {
                if !hm.covered(ii, jj) {
                    continue;
                }
                let (x, y) = (hm.origin[0] + (ii as f64 + 0.5) * hm.cell, hm.origin[1] + (jj as f64 + 0.5) * hm.cell);
                let (si, sj) = (((x - stock.origin[0]) / stock.cell) as usize, ((y - stock.origin[1]) / stock.cell) as usize);
                if si < stock.nx && sj < stock.ny {
                    worst = worst.max(hm.height(ii, jj) as f64 - stock.height(si, sj) as f64);
                }
            }
        }
        // (the two grids do not line up cell for cell, so a steep wall can read a little out)
        assert!(worst < 0.6, "the stock was cut {worst} mm below the model");
    }
}

#[cfg(test)]
mod finish_tests {
    use super::*;

    fn block() -> Geometry {
        let mut j = Job { geometry: mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap()), ..Default::default() };
        j.place();
        j.geometry
    }

    fn length(p: &Plan) -> f64 {
        p.paths3.iter().map(|q| q.windows(2).map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][1] - w[0][1]).powi(2) + (w[1][2] - w[0][2]).powi(2)).sqrt()).sum::<f64>()).sum()
    }

    /// A job whose model holds two parts side by side: a setup can have one of them alone, with its own
    /// stock, and a 3D toolpath of that setup works over that part and not the other.
    #[test]
    fn a_setup_with_one_part_of_several_has_that_part_alone() {
        let one = mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap();
        let (lo, hi) = one.bounds().unwrap();
        let wide = hi[0] - lo[0];
        let mut both = one.clone();
        both.tris.extend(one.transformed([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [wide + 30.0, 0.0, 0.0]).tris);
        let mut j = Job { geometry: mesh::geometry(both), ..Default::default() };
        j.place();
        // as it is, the stock goes round both, and a toolpath works over both
        let (slo, shi) = j.stock_box.unwrap();
        assert!((shi[0] - slo[0] - (2.0 * wide + 30.0)).abs() < 1e-3, "{slo:?} {shi:?}");
        let all = plan(&Op::new(OpKind::Surface), &j.geometry);
        assert!(all.paths3.iter().flatten().any(|q| q[0] > wide + 40.0) && all.paths3.iter().flatten().any(|q| q[0] < wide - 10.0));
        let outlines = j.geometry.chains.len();
        assert!((0..outlines).all(|k| j.geometry.owns(k)));
        // the setup given the second part: its zero on that part, where the first part's is on the first
        j.placement.only = Some(([lo[0] + wide + 15.0, -1e6], [hi[0] + wide + 45.0, 1e6]));
        j.placement.origin = OriginXY::Picked;
        j.placement.picked_xy = [wide + 30.0, 0.0, 0.0];
        j.place();
        let (slo, shi) = j.stock_box.unwrap();
        assert!((0..3).all(|k| (slo[k] - lo[k]).abs() < 1e-3 && (shi[k] - hi[k]).abs() < 1e-3), "{slo:?} {shi:?}, the part is {lo:?} {hi:?}");
        let (mlo, mhi) = j.geometry.model.as_ref().unwrap().bounds().unwrap();
        assert!((0..3).all(|k| (mlo[k] - lo[k]).abs() < 1e-3 && (mhi[k] - hi[k]).abs() < 1e-3), "{mlo:?} {mhi:?}");
        assert_eq!(j.geometry.model.as_ref().unwrap().tris.len(), one.tris.len());
        // every outline keeps its number, and half of them are this part's
        assert_eq!(j.geometry.chains.len(), outlines);
        assert_eq!((0..outlines).filter(|k| j.geometry.owns(*k)).count() * 2, outlines);
        let picked = auto_chains(&Op { side: Side::On, ..Op::new(OpKind::Contour) }, &j.geometry);
        assert!(!picked.is_empty() && picked.iter().all(|k| j.geometry.owns(*k)), "{picked:?}");
        // (and a drill, left to find its holes, finds the one in this part: there is one in each)
        let drilled = auto_chains(&Op::new(OpKind::Drill), &j.geometry);
        let every = auto_chains(&Op::new(OpKind::Drill), &Geometry { part_xy: None, ..j.geometry.clone() });
        assert!(!drilled.is_empty() && drilled.len() < every.len() && drilled.iter().all(|k| j.geometry.owns(*k)), "{drilled:?} of {every:?}");
        // a 3D toolpath stays over its own part: as much as over the one part by itself
        let own = plan(&Op::new(OpKind::Surface), &j.geometry);
        assert!(own.note.is_none() && !own.paths3.is_empty());
        assert!(own.paths3.iter().flatten().all(|q| q[0] > lo[0] - 10.0 && q[0] < hi[0] + 10.0), "{:?}", own.paths3.iter().flatten().map(|q| q[0]).fold(f64::MIN, f64::max));
        let alone = plan(&Op::new(OpKind::Surface), &block());
        assert!((length(&own) - length(&alone)).abs() < 0.02 * length(&alone), "{} {}", length(&own), length(&alone));
        // a setup added for its other side is of the same part; put back to the whole model, it has both again
        j.add_setup();
        assert_eq!(j.placement.only, j.setups[0].placement.only);
        j.placement.only = None;
        j.place();
        assert_eq!(j.geometry.model.as_ref().unwrap().tris.len(), 2 * one.tris.len());
    }

    /// The test block: a 60 x 40 plate 10 high, a hole through it, a pyramid on top to z 16.
    #[test]
    fn waterline_goes_round_the_walls_at_each_height() {
        let g = block();
        let op = Op::new(OpKind::Waterline);
        let p = plan(&op, &g);
        assert!(p.note.is_none(), "{:?}", p.note);
        // every path is level, and the tool never sits lower than it can
        let f = Finish::new(&op, &g, "").unwrap();
        for path in &p.paths3 {
            assert!(path.iter().all(|q| (q[2] - path[0][2]).abs() < 1e-9));
            for q in path {
                assert!(q[2] >= f.hm.drop_cutter(q[0], q[1], &f.tool) - 0.02, "{q:?} {}", f.hm.drop_cutter(q[0], q[1], &f.tool));
            }
        }
        // round the outside of the plate, a ball's radius away, part of the way down
        assert!(p.paths3.iter().any(|path| path[0][2] < 8.0 && path[0][2] > 2.0 && path.iter().all(|q| q[0] < -2.0 || q[0] > 62.0 || q[1] < -2.0 || q[1] > 42.0)));
        // and round the pyramid above the plate
        assert!(p.paths3.iter().any(|path| path[0][2] > 11.0 && path.iter().all(|q| (q[0] - 12.0).abs() < 10.0 && (q[1] - 20.0).abs() < 10.0)));
        // steep walls only: the pyramid's sides (45 degrees) are left out at 60, the plate's upright sides are not
        let steep = plan(&Op { slope: 60.0, ..op.clone() }, &g);
        assert!(length(&steep) < length(&p));
        assert!(steep.paths3.iter().all(|path| path[0][2] <= 10.0 + 1e-6 || !path.iter().all(|q| (q[0] - 12.0).abs() < 9.0 && (q[1] - 20.0).abs() < 9.0)));
        assert!(!steep.paths3.is_empty());
    }

    #[test]
    fn flats_are_found_and_finished_at_their_own_height() {
        let g = block();
        let op = Op::new(OpKind::Flats);
        let p = plan(&op, &g);
        assert!(p.note.is_none(), "{:?}", p.note);
        // the one flat of the model is the top of the plate, at z 10
        assert!(p.paths3.iter().flatten().all(|q| (q[2] - 10.0).abs() < 1e-6), "{:?}", p.paths3.iter().flatten().map(|q| q[2]).fold(f64::MAX, f64::min));
        // it keeps a tool's radius off the pyramid standing on the plate, whose foot is 6 mm from its middle
        assert!(p.paths3.iter().flatten().all(|q| (q[0] - 12.0).abs() > 8.5 || (q[1] - 20.0).abs() > 8.5));
        // and covers the far end of the plate
        assert!(p.paths3.iter().flatten().any(|q| q[0] > 50.0));
        // a ball has no flat end to finish a flat with, but still runs; a model with no flats says so
        let dome = Geometry { model: Some(mesh::Mesh { tris: vec![[[0.0, 0.0, 0.0], [10.0, 0.0, 5.0], [0.0, 10.0, 2.0]]], face: Vec::new() }), ..Default::default() };
        assert!(plan(&op, &dome).note.is_some());
    }

    #[test]
    fn surface_limits() {
        let g = block();
        let all = plan(&Op { step_over: 0.3, ..Op::new(OpKind::Surface) }, &g);
        // flatter than 30 degrees: the top of the plate, not the pyramid's sides or the plate's walls
        let shallow = plan(&Op { step_over: 0.3, slope: 30.0, ..Op::new(OpKind::Surface) }, &g);
        assert!(length(&shallow) < length(&all) && length(&shallow) > 0.3 * length(&all), "{} {}", length(&shallow), length(&all));
        // inside a boundary: the model's own outline here, so nothing beyond the plate's edge
        let inside = plan(&Op { step_over: 0.3, chains: vec![0], ..Op::new(OpKind::Surface) }, &g);
        assert!(inside.paths3.iter().flatten().all(|q| q[0] > -0.6 && q[0] < 60.6 && q[1] > -0.6 && q[1] < 40.6));
        assert!(length(&inside) < length(&all));
        // corners only, after a 20 mm ball: round the foot of the pyramid and down the hole, far less than everything
        let corners = plan(&Op { step_over: 0.3, rest_tool: 20.0, ..Op::new(OpKind::Surface) }, &g);
        assert!(corners.note.is_none(), "{:?}", corners.note);
        // (it also follows the plate's foot all round, where a big ball cannot get close to the wall)
        assert!(length(&corners) < 0.8 * length(&all), "{} {}", length(&corners), length(&all));
        assert!(corners.paths3.iter().flatten().any(|q| (q[0] - 12.0).abs() < 10.0 && (q[1] - 20.0).abs() < 10.0));
        // out on the open flat of the plate, where the big ball reached, there is nothing
        assert!(!corners.paths3.iter().flatten().any(|q| (q[0] - 45.0).abs() < 4.0 && (q[1] - 8.0).abs() < 3.0));
    }

    #[test]
    fn tool_shapes_for_3d_toolpaths() {
        let flat = Op::new(OpKind::Rough).cutter();
        assert_eq!((flat.radius, flat.corner), (3.0, 0.0));
        assert_eq!(Op::new(OpKind::Surface).cutter().corner, 3.0);
        assert_eq!(Op { corner_radius: 1.0, ..Op::new(OpKind::Rough) }.cutter().corner, 1.0);
        let taper = Op { taper: 5.0, diameter: 2.0, ..Op::new(OpKind::Surface) }.cutter();
        assert!(taper.radius > 2.5 && taper.corner == 1.0 && taper.taper > 0.08);
        // a bull-nose surface pass over the block stays on or above the model
        let g = block();
        let op = Op { tool_kind: ToolKind::Flat, corner_radius: 1.0, step_over: 0.4, ..Op::new(OpKind::Surface) };
        let p = plan(&op, &g);
        let hm = mesh::HeightMap::new(g.model.as_ref().unwrap(), 360, 4.0).unwrap();
        assert!(p.paths3.iter().flatten().all(|q| q[2] >= hm.drop_cutter(q[0], q[1], &op.cutter()) - 0.3));
    }

    #[test]
    fn the_finishing_program_checks_clean() {
        let mut j = Job { geometry: block(), ..Default::default() };
        j.place();
        j.ops = vec![Op::new(OpKind::Flats), Op { tool: 2, slope: 35.0, ..Op::new(OpKind::Surface) }, Op { tool: 2, slope: 35.0, ..Op::new(OpKind::Waterline) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.summary.iter().all(|s| s.is_some()));
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        for kind in [OpKind::Waterline, OpKind::Flats] {
            assert!(plan(&Op::new(kind), &Geometry::default()).note.is_some());
        }
        // run against the stock, with a ball where the program uses one: no rapid may touch material
        let (lo, hi) = j.stock_box.unwrap();
        let mut stock = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 240);
        let first_cut = a.segments.iter().position(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).unwrap();
        for (k, s) in a.segments.iter().enumerate() {
            let rapid = s.kind == crate::gcode::interp::MoveKind::Rapid;
            if rapid && k < first_cut {
                continue;
            }
            let tool = if s.tool == 2 { crate::stock::ToolShape::new(6.0, ToolKind::Ball) } else { crate::stock::ToolShape::flat(6.0) };
            stock.cut(s.from, s.to, tool, rapid);
        }
        assert_eq!(stock.rapid_hits, 0);
    }
}

#[cfg(test)]
mod link_tests {
    use super::*;
    use crate::gcode::interp::MoveKind;

    fn check(text: &str) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        a
    }

    fn plate() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true });
        g.chains.push(Chain { pts: vec![[15.0, 10.0], [45.0, 10.0], [45.0, 30.0], [15.0, 30.0]], closed: true });
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j
    }

    #[test]
    fn curves_are_found_in_a_run_of_points() {
        // a straight, a quarter circle of radius 5, a straight
        let mut pts = vec![[0.0, 0.0], [10.0, 0.0]];
        for k in 1..=20 {
            let a = -std::f64::consts::FRAC_PI_2 + k as f64 / 20.0 * std::f64::consts::FRAC_PI_2;
            pts.push([10.0 + 5.0 * a.cos(), 5.0 + 5.0 * a.sin()]);
        }
        pts.push([15.0, 20.0]);
        let m = fit_arcs(&pts, 0.01);
        assert_eq!(m.len(), 3, "{m:?}");
        assert_eq!(m[0], Move::Line([10.0, 0.0]));
        match m[1] {
            Move::Arc { to, centre, ccw } => {
                assert!(ccw && (to[0] - 15.0).abs() < 1e-9 && (to[1] - 5.0).abs() < 1e-9);
                assert!((centre[0] - 10.0).abs() < 1e-6 && (centre[1] - 5.0).abs() < 1e-6);
            }
            other => panic!("{other:?}"),
        }
        // corners and wobbles are left as lines
        assert!(fit_arcs(&[[0.0, 0.0], [5.0, 0.0], [5.0, 5.0], [0.0, 5.0], [0.0, 0.0]], 0.01).iter().all(|m| matches!(m, Move::Line(_))));
    }

    #[test]
    fn a_contour_posts_its_corners_as_arcs() {
        let mut j = plate();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        let with = post(&j).text;
        j.arcs = false;
        let without = post(&j).text;
        // round each of the four corners the tool rolls on an arc, clockwise; twice, for two depths
        // (one more each time if the path happens to start part way round a corner)
        let n = with.lines().filter(|l| l.starts_with("G2 ")).count();
        assert!((8..=10).contains(&n), "{n}");
        assert!(with.lines().count() < without.lines().count() / 2);
        // the two programs cut the same shape
        let (a, b) = (check(&with), check(&without));
        let (ba, bb) = (a.stats.cut_bounds.unwrap(), b.stats.cut_bounds.unwrap());
        for k in 0..3 {
            assert!((ba.0[k] - bb.0[k]).abs() < 0.03 && (ba.1[k] - bb.1[k]).abs() < 0.03);
        }
    }

    #[test]
    fn a_contour_is_entered_and_left_on_arcs() {
        let mut j = plate();
        j.ops = vec![Op { chains: vec![0], lead: 4.0, ..Op::new(OpKind::Contour) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = check(&posted.text);
        // every plunge is well off the part: 3 for the tool and 4 for the lead from its edge
        let plunges: Vec<[f64; 3]> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && (s.from[0] - s.to[0]).abs() < 1e-9 && (s.from[1] - s.to[1]).abs() < 1e-9 && s.to[2] < s.from[2]).map(|s| s.to).collect();
        assert_eq!(plunges.len(), 2);
        for p in &plunges {
            assert!(j.geometry.chains[0].distance([p[0], p[1]]) > 6.5, "{p:?}");
        }
        assert_eq!(posted.text.lines().filter(|l| l.starts_with("G3 ")).count(), 4);
        // inside a pocket too small for it, the lead is given up with a note
        j.ops = vec![Op { chains: vec![1], side: Side::Inside, lead: 40.0, diameter: 16.0, ..Op::new(OpKind::Contour) }];
        let posted = post(&j);
        assert!(posted.notes.iter().any(|n| n.contains("No room for the lead")), "{:?}", posted.notes);
        check(&posted.text);
    }

    #[test]
    fn ramping_goes_down_along_the_path() {
        let mut j = plate();
        j.ops = vec![Op { chains: vec![1], ramp: true, ..Op::new(OpKind::Pocket) }, Op { tool: 1, chains: vec![0], ramp: true, ..Op::new(OpKind::Contour) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = check(&posted.text);
        // nothing goes straight down into the work: every feed move that descends also travels,
        // at no more than about three degrees
        // (coming back down to a place the tool has already been is through clear air)
        let mut been: std::collections::HashSet<[i64; 3]> = std::collections::HashSet::new();
        let key = |p: [f64; 3]| p.map(|v| (v * 1000.0).round() as i64);
        for s in a.segments.iter().filter(|s| s.kind != MoveKind::Rapid) {
            if s.to[2] < s.from[2] - 1e-6 && s.to[2] < -1e-6 && !been.contains(&key(s.to)) {
                let run = (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]);
                assert!(run > 0.0 && (s.from[2] - s.to[2]) / run < 3.1f64.to_radians().tan() + 1e-3, "{:?} -> {:?}", s.from, s.to);
            }
            been.insert(key(s.to));
        }
        assert!((a.stats.cut_bounds.unwrap().0[2] + 5.0).abs() < 1e-6);
        // the same depth and outline as when plunging
        j.ops[0].ramp = false;
        j.ops[1].ramp = false;
        let plain = check(&post(&j).text);
        let (ba, bb) = (a.stats.cut_bounds.unwrap(), plain.stats.cut_bounds.unwrap());
        for k in 0..3 {
            assert!((ba.0[k] - bb.0[k]).abs() < 0.03 && (ba.1[k] - bb.1[k]).abs() < 0.03);
        }
    }

    fn block_job() -> Job {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.stock = StockDef { side: 4.0, top: 1.0, ..Default::default() };
        j.place();
        j
    }

    fn rapid_crashes(j: &Job, text: &str) -> (usize, f64) {
        let a = check(text);
        let (lo, hi) = j.stock_box.unwrap();
        let mut stock = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 240);
        let first_cut = a.segments.iter().position(|s| s.kind != MoveKind::Rapid).unwrap();
        for (k, s) in a.segments.iter().enumerate() {
            let rapid = s.kind == MoveKind::Rapid;
            if rapid && k < first_cut {
                continue;
            }
            let tool = if s.tool == 2 { crate::stock::ToolShape::new(6.0, ToolKind::Ball) } else { crate::stock::ToolShape::flat(6.0) };
            stock.cut(s.from, s.to, tool, rapid);
        }
        (stock.rapid_hits, a.stats.time)
    }

    #[test]
    fn low_links_save_time_and_stay_clear() {
        let mut j = block_job();
        j.ops = vec![Op::new(OpKind::Rough), Op { tool: 2, step_over: 0.3, slope: 40.0, low_links: true, ..Op::new(OpKind::Surface) }, Op { tool: 2, slope: 40.0, low_links: true, ..Op::new(OpKind::Waterline) }];
        let low = post(&j);
        assert!(low.notes.is_empty(), "{:?}", low.notes);
        let (hits, quick) = rapid_crashes(&j, &low.text);
        assert_eq!(hits, 0);
        // the same job going right up between every pass takes longer
        j.ops[1].low_links = false;
        j.ops[2].low_links = false;
        let (hits, slow) = rapid_crashes(&j, &post(&j).text);
        assert_eq!(hits, 0);
        assert!(quick < slow, "{quick} {slow}");
    }

    #[test]
    fn the_holder_is_kept_off_the_model() {
        let mut j = block_job();
        // a short tool in a fat holder: beside the pyramid (6 mm above the plate) the holder would touch it
        let op = Op { step_over: 0.4, stickout: 4.0, holder_dia: 30.0, ..Op::new(OpKind::Surface) };
        let p = plan(&op, &j.geometry);
        assert!(p.warnings.iter().any(|w| w.contains("holder")), "{:?}", p.warnings);
        // on the plate next to the pyramid the tip is no lower than the pyramid's top less the stick-out
        assert!(p.paths3.iter().flatten().filter(|q| (q[0] - 22.0).abs() < 2.0 && (q[1] - 20.0).abs() < 2.0).all(|q| q[2] >= 16.0 + 0.5 - 4.0 - 1e-6));
        // far from it the tool is down on the plate as usual
        assert!(p.paths3.iter().flatten().any(|q| q[0] > 52.0 && (q[2] - 10.0).abs() < 1e-6));
        // with a long enough tool there is nothing to say
        assert!(plan(&Op { stickout: 40.0, ..op.clone() }, &j.geometry).warnings.is_empty());
        // roughing leaves the same places alone, and says so
        j.ops = vec![Op { stickout: 4.0, holder_dia: 30.0, ..Op::new(OpKind::Rough) }];
        assert!(post(&j).notes.iter().any(|n| n.contains("holder")));
    }

    #[test]
    fn cutting_into_the_model_is_reported() {
        let mut j = block_job();
        // a pocket 5 deep over the whole plate, which the model says is solid there
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Pocket) }];
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.starts_with("Pocket: cuts") && n.contains("into the model")), "{notes:?}");
        // round the outside of the plate there is nothing to hit
        j.ops = vec![Op { chains: vec![0], depth: 10.0, ..Op::new(OpKind::Contour) }];
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // a tool too short for the cut
        j.ops[0].flute_len = 6.0;
        assert!(post(&j).notes.iter().any(|n| n.contains("cutting length")));
    }
}

#[cfg(test)]
mod rest_stock_tests {
    use super::*;

    /// A ball sent after only what is left finishes the edges of a block as well as it would going over the whole
    /// of it, without touching the top and sides that are done. Before 2026-12-17 it went by the stock under its
    /// tip alone, and left up to 1.2 mm at the foot of a chamfer and of a round along the part's edge.
    #[test]
    fn a_ball_after_what_is_left_finishes_the_edges_and_nothing_else() {
        let mut j = Job { geometry: mesh::geometry(step::load(include_str!("../../samples/cube.step")).unwrap().mesh), ..Default::default() };
        j.stock = StockDef { side: 2.3, top: 1.0, bottom: 8.0, ..Default::default() };
        j.place();
        let ball = Op { tool: 3, diameter: 6.0, tool_kind: ToolKind::Ball, tool_name: "6 mm ball mill".into(), step_over: 0.1, low_links: true, ..Op::new(OpKind::Surface) };
        let before = vec![
            Op { tool: 1, diameter: 12.0, depth: 1.0, ..Op::new(OpKind::Face) },
            Op { tool: 2, diameter: 12.0, depth: 26.9, step_down: 3.0, ..Op::new(OpKind::Contour) },
        ];
        // the stock as the program leaves it, how long the ball was fed for, and how low it went
        let run = |rest: bool| {
            let mut j = j.clone();
            j.ops = before.iter().cloned().chain([Op { rest_stock: rest, ..ball.clone() }]).collect();
            let posted = post(&j);
            assert!(posted.notes.is_empty(), "{:?}", posted.notes);
            let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
            let (lo, hi) = j.stock_box.unwrap();
            let mut st = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 400);
            let first = a.segments.iter().position(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).unwrap();
            for s in &a.segments[first..] {
                let tool = if s.tool == 3 { crate::stock::ToolShape::new(6.0, ToolKind::Ball) } else { crate::stock::ToolShape::flat(12.0) };
                st.cut(s.from, s.to, tool, s.kind == crate::gcode::interp::MoveKind::Rapid);
            }
            assert_eq!(st.rapid_hits, 0);
            let fed = || a.segments.iter().filter(|s| s.tool == 3 && s.kind != crate::gcode::interp::MoveKind::Rapid);
            (st, fed().map(|s| s.time).sum::<f64>(), j.top - fed().map(|s| s.to[2]).fold(f64::MAX, f64::min))
        };
        let (all, rest) = (run(false), run(true));
        // (a spot in the very corner of the stock's grid aside)
        let more = all.0.h.iter().zip(&rest.0.h).filter(|(a, b)| *b - *a > 0.03).count();
        assert!(more < 10, "{more} spots left higher than by going over everything");
        assert!(rest.1 < 0.25 * all.1, "{} s against {} s", rest.1, all.1);
        // (the chamfer and the round are 2.54 mm: it has no business down the sides)
        assert!(all.2 > 25.0 && rest.2 < 8.0, "{} and {} deep", all.2, rest.2);
    }

    fn length(text: &str) -> f64 {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(4).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        a.stats.feed_len
    }

    /// A second roughing toolpath that works from what the first really left
    /// has little to do; one that knows nothing of the first does it all again.
    #[test]
    fn rest_from_the_simulated_stock() {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.stock = StockDef { side: 4.0, top: 1.0, ..Default::default() };
        j.place();
        let big = Op { diameter: 12.0, tool_name: "12 mm end mill".into(), ..Op::new(OpKind::Rough) };
        let small = Op { tool: 2, diameter: 4.0, tool_name: "4 mm end mill".into(), ..Op::new(OpKind::Rough) };
        j.ops = vec![big.clone()];
        let first = length(&post(&j).text);
        j.ops = vec![big.clone(), small.clone()];
        let both = length(&post(&j).text);
        j.ops = vec![big.clone(), Op { rest_stock: true, ..small.clone() }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let rest = length(&posted.text);
        assert!(rest > first + 20.0 && rest - first < 0.5 * (both - first), "first {first}, with rest {rest}, with all again {both}");
        // it goes where the 12 mm tool could not: down the 10 mm hole through the plate
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.segments.iter().any(|s| s.tool == 2 && s.to[2] < 9.0 && (s.to[0] - 30.0).hypot(s.to[1] - 20.0) < 3.5));
        // asked for with nothing before it, everything is still to do
        j.ops = vec![Op { rest_stock: true, ..small.clone() }];
        let alone = length(&post(&j).text);
        j.ops = vec![small];
        let plain = length(&post(&j).text);
        // (a little less travel: it does not run on past the edges of the stock, where nothing is left)
        assert!(alone > 0.7 * plain && alone < 1.05 * plain, "{alone} {plain}");
        // a finishing pass over a model already finished has nothing left to take
        j.ops = vec![Op::new(OpKind::Surface), Op { rest_stock: true, ..Op::new(OpKind::Surface) }];
        assert!(post(&j).notes.iter().any(|n| n.contains("left nothing")), "{:?}", post(&j).notes);
    }
}

#[cfg(test)]
mod machine_tests {
    use super::*;

    #[test]
    fn a_job_is_checked_against_the_machines_travel() {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [200.0, 0.0], [200.0, 100.0], [0.0, 100.0]], closed: true });
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        // no machine: nothing to say, and no envelope
        assert!(j.envelope().is_none() && post(&j).notes.is_empty());
        // a machine with room to spare, the stock in the middle of its table
        j.machine = Machine { on: true, travel: [500.0, 300.0, 300.0], stock_at: [150.0, 100.0], raise: 40.0, ..Default::default() };
        let (lo, hi) = j.envelope().unwrap();
        assert_eq!((lo, hi), ([-150.0, -100.0, -50.0], [350.0, 200.0, 250.0]));
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // the stock hard against the left end: the tool, going round the outside, runs off the travel
        j.machine.stock_at = [0.0, 100.0];
        let notes = post(&j).notes;
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("past the low end of the X travel") && notes[0].contains("3.0 mm"), "{notes:?}");
        // too little Z for the clearance height
        j.machine = Machine { on: true, travel: [500.0, 300.0, 55.0], stock_at: [150.0, 100.0], raise: 40.0, ..Default::default() };
        assert!(post(&j).notes.iter().any(|n| n.contains("above the top of the Z travel")));
    }

    /// A 200 x 100 plate, 10 thick, with one contour round it and a machine with room to spare.
    fn on_a_machine() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [200.0, 0.0], [200.0, 100.0], [0.0, 100.0]], closed: true });
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }];
        j.machine = Machine { on: true, head_on: true, travel: [500.0, 300.0, 300.0], stock_at: [150.0, 100.0], raise: 40.0, ..Default::default() };
        j
    }

    #[test]
    fn the_spindle_head_is_checked_against_clamps_and_its_own_travel() {
        let mut j = on_a_machine();
        // a tool of the assumed length, nothing in the way: nothing to say
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // the same job says the same with the head not modelled
        let mut plain = j.clone();
        plain.machine.head_on = false;
        assert_eq!(post(&plain).text, post(&j).text);
        let depth = j.ops[0].depth;
        let (top, table) = (j.top, j.envelope().unwrap().0[2]);
        // a stubby tool: 20 mm out of a 30 mm long, 50 mm wide holder. The nose is 50 above the tip,
        // and cannot come nearer the table than 100: the cut is lower than that
        j.ops[0].stickout = 20.0;
        j.ops[0].holder_dia = 50.0;
        j.ops[0].holder_len = 30.0;
        assert_eq!(j.held(j.ops[0].tool), machine::Held { gauge: 50.0, holder: Some((20.0, 25.0)), known: true, tool_r: 3.0 });
        let notes = post(&j).notes;
        let want = (table + 100.0) - (top - depth + 50.0);
        assert!(want > 0.0);
        assert!(notes.iter().any(|n| n.contains("is too short to reach") && n.contains(&format!("{:.1} mm lower", want))), "{notes:?} {want}");
        // raise the work and it reaches
        j.machine.raise += want + 1.0;
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        // a tall clamp beside the path: the tool passes it, the 50 mm holder does not
        j.clamps.push(Clamp { name: "Strap".into(), at: [-40.0, 40.0], size: [22.0, 20.0], height: 30.0, ..Default::default() });
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("the tool holder runs into Strap")), "{notes:?}");
        // a slimmer holder that clears it, then one so short that the nose itself is down among the clamps
        j.ops[0].holder_dia = 16.0;
        let notes = post(&j).notes;
        assert!(!notes.iter().any(|n| n.contains("runs into")), "{notes:?}");
        j.ops[0].holder_len = 5.0;
        j.machine.nose_min = 0.0;
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("the spindle nose runs into Strap")), "{notes:?}");
        // a low clamp the nose passes over, but a long way off: nothing
        j.clamps[0] = Clamp { name: "Strap".into(), at: [-400.0, 40.0], size: [22.0, 20.0], height: 30.0, ..Default::default() };
        assert!(!post(&j).notes.iter().any(|n| n.contains("runs into")));
        // a tool too long for the Z travel there is
        let mut k = on_a_machine();
        k.machine.travel[2] = 60.0;
        let notes = post(&k).notes;
        assert!(notes.iter().any(|n| n.contains("too long to lift to the clearance height") && n.contains("taken as 120 mm")), "{notes:?}");
    }

    #[test]
    fn a_vice_is_kept_out_of_and_tools_must_clear_the_work_to_change() {
        let mut j = on_a_machine();
        assert!(j.vice_boxes().is_empty());
        // the plate in a vice whose jaws come right up its sides
        j.machine.vice = true;
        let (lo, hi) = j.stock_box.unwrap();
        j.machine.grip = hi[2] - lo[2];
        let boxes = j.vice_boxes();
        assert_eq!(boxes.len(), 3);
        // a jaw in front of the stock and one behind, centred on it, their tops level with its top
        let mid = (lo[0] + hi[0]) / 2.0;
        assert_eq!((boxes[0].1[0], boxes[0].2[0], boxes[0].2[1], boxes[0].2[2]), (mid - 75.0, mid + 75.0, lo[1], hi[2]));
        assert_eq!((boxes[1].1[1], boxes[1].2[1]), (hi[1], hi[1] + 25.0));
        // the contour runs round the outside of the plate below its top: straight through both jaws
        let notes = post(&j).notes;
        assert!(notes.iter().any(|n| n.contains("the tool runs into the vice's front jaw")) && notes.iter().any(|n| n.contains("the vice's back jaw")), "{notes:?}");
        // the vice is kept out of whether or not the head is modelled
        let mut bare = j.clone();
        bare.machine.head_on = false;
        let notes = post(&bare).notes;
        assert!(notes.iter().any(|n| n.contains("the tool runs into the vice's front jaw")) && !notes.iter().any(|n| n.contains("spindle") || n.contains("too short") || n.contains("too long")), "{notes:?}");
        // gripped lower than the cut goes, the tool passes over them
        j.machine.grip = (hi[2] - lo[2] - j.ops[0].depth - 1.0).max(0.5);
        let notes = post(&j).notes;
        assert!(!notes.iter().any(|n| n.contains("jaw")), "{notes:?}");
        // ---- changing tools: a long tool, and a changer that wants 80 mm of room under it
        let mut k = on_a_machine();
        k.machine.travel[2] = 200.0;
        k.machine.change_gap = 80.0;
        assert!(post(&k).notes.is_empty(), "{:?}", post(&k).notes);
        // 185 mm from tip to nose: with Z at the top of its travel the tip is 65 mm above the stock
        k.ops[0].stickout = 100.0;
        k.ops[0].holder_len = 85.0;
        let notes = post(&k).notes;
        assert_eq!(notes.len(), 1, "{notes:?}");
        assert!(notes[0].contains("T1 cannot be changed over the work") && notes[0].contains("65.0 mm above the stock") && notes[0].contains("less than the 80 mm"), "{notes:?}");
        // a tall clamp is nearer still, and is what is named
        k.clamps.push(Clamp { name: "Tower".into(), at: [300.0, 300.0], size: [20.0, 20.0], height: 30.0, ..Default::default() });
        assert!(post(&k).notes.iter().any(|n| n.contains("35.0 mm above Tower")), "{:?}", post(&k).notes);
        // a changer that needs less room is content
        k.clamps.clear();
        k.machine.change_gap = 50.0;
        assert!(post(&k).notes.is_empty(), "{:?}", post(&k).notes);
        // the table can be bigger than the travel
        assert_eq!(k.table_box().map(|t| (t.1[0] - t.0[0], t.1[1] - t.0[1])), Some((500.0, 300.0)));
        k.machine.table = [700.0, 320.0];
        let (tlo, thi) = k.table_box().unwrap();
        let (elo, ehi) = k.envelope().unwrap();
        assert_eq!((thi[0] - tlo[0], thi[1] - tlo[1]), (700.0, 320.0));
        assert!((tlo[0] + thi[0] - elo[0] - ehi[0]).abs() < 1e-9 && (tlo[1] + thi[1] - elo[1] - ehi[1]).abs() < 1e-9);
    }

    #[test]
    fn the_head_touches_only_what_it_overlaps() {
        let m = Machine::default();
        let held = machine::Held { gauge: 80.0, holder: Some((30.0, 20.0)), known: true, tool_r: 3.0 };
        let things = vec![machine::Obstacle { name: "block".into(), lo: [100.0, 0.0], hi: [140.0, 40.0], top: 50.0, tool_too: false, bottom: 0.0 }];
        // well clear above
        assert_eq!(m.touching([120.0, 20.0, 60.0], &held, &things), None);
        // the tool is down beside it: the holder starts at Z40, below the block's top, 15 mm from its side
        assert_eq!(m.touching([85.0, 20.0, 10.0], &held, &things), Some((machine::Part::Holder, 0)));
        // 25 mm from its side the 20 mm holder misses; the nose (45 radius) is above the top at Z90
        assert_eq!(m.touching([75.0, 20.0, 10.0], &held, &things), None);
        // lower still, the nose comes down beside it
        assert_eq!(m.touching([60.0, 20.0, -35.0], &held, &things), Some((machine::Part::Nose, 0)));
        // the head casting reaches back over a block behind the spindle
        let behind = vec![machine::Obstacle { name: "post".into(), lo: [-10.0, 150.0], hi: [10.0, 170.0], top: 200.0, tool_too: false, bottom: 0.0 }];
        assert_eq!(m.touching([0.0, 0.0, 10.0], &held, &behind), Some((machine::Part::Head, 0)));
        assert_eq!(m.touching([0.0, 0.0, 70.0], &held, &behind), None);
    }
}

#[cfg(test)]
mod output_tests {
    use super::output::*;
    use super::*;
    use crate::gcode::reference::Dialect;

    fn job() -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true });
        g.holes.push(Hole { at: [10.0, 10.0], diameter: 5.0, chain: None });
        g.holes.push(Hole { at: [50.0, 30.0], diameter: 5.0, chain: None });
        let mut j = Job { geometry: g, name: "Bracket <A>".into(), ..Default::default() };
        j.place();
        j.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Contour) }, Op { tool: 2, ..Op::new(OpKind::Drill) }];
        j
    }

    fn check(text: &str, dialect: Dialect) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}\n{}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>(), text);
        a
    }

    #[test]
    fn the_default_post_is_unchanged() {
        let j = job();
        let text = post(&j).text;
        assert!(text.starts_with("%\nO1000 (BRACKET <A>)\n"));
        assert!(text.contains("T2 M6") && text.contains("G43 H2") && text.contains("G98 G83") && text.contains("G91 G28 Z0.") && text.ends_with("M30\n%\n"));
    }

    #[test]
    fn each_control_gets_its_own_program() {
        let mut j = job();
        let fanuc = check(&post(&j).text, Dialect::Fanuc);
        // LinuxCNC: no O word (that is a subroutine there), home through G53
        j.post = PostConfig::preset(Control::LinuxCnc);
        let text = post(&j).text;
        assert!(!text.contains('%') && !text.lines().any(|l| l.starts_with('O')) && text.contains("( PROGRAM 1000 BRACKET <A> )"));
        assert!(text.contains("G53 G0 Z0.") && !text.contains("G28") && text.contains("G98 G83"));
        let linux = check(&text, Dialect::LinuxCnc);
        // Grbl: no tool changer, no stored lengths, no drilling cycles
        j.post = PostConfig::preset(Control::Grbl);
        let text = post(&j).text;
        assert!(!text.contains("M6") && !text.contains("G43") && !text.contains("G83") && !text.contains("G81") && !text.contains("G80\n"), "{text}");
        assert!(text.contains("M0 ( CHANGE TO TOOL 2 )") && text.contains("G53 G0 Z0."));
        let grbl = check(&text, Dialect::Grbl);
        // the same cuts, whichever way they are written
        for other in [&linux, &grbl] {
            let (a, b) = (fanuc.stats.cut_bounds.unwrap(), other.stats.cut_bounds.unwrap());
            for k in 0..3 {
                assert!((a.0[k] - b.0[k]).abs() < 1e-6 && (a.1[k] - b.1[k]).abs() < 1e-6, "{a:?} {b:?}");
            }
        }
        // the pecks are written out: down in steps of 2.5 to 10, clear between each
        // (two plunges for the contour's two depths, four pecks in each of two holes)
        assert_eq!(text.lines().filter(|l| l.starts_with("G1 Z-")).count(), 2 + 2 * 4);
    }

    /// With Next tool on, each tool change is followed by a call for the tool that comes after it, and the
    /// last by a call for the first, so that the changer is never waited for.
    #[test]
    fn the_next_tool_is_called_up_after_each_change() {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true, ..Default::default() });
        j.geometry.holes.push(Hole { at: [30.0, 20.0], diameter: 5.0, chain: None });
        j.place();
        j.ops.push(Op { tool: 1, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { tool: 1, name: "Again".into(), ..Op::new(OpKind::Contour) });
        j.ops.push(Op { tool: 2, diameter: 5.0, ..Op::new(OpKind::Drill) });
        j.ops.push(Op { tool: 3, diameter: 8.0, name: "Pocket".into(), ..Op::new(OpKind::Pocket) });
        // off, as it is to begin with: no tool is called by itself
        let plain = post(&j).text;
        assert!(!plain.lines().any(|l| l.starts_with('T') && !l.contains("M6")), "{plain}");
        j.post.next_tool = true;
        let text = post(&j).text;
        let calls: Vec<&str> = text.lines().filter(|l| l.starts_with('T')).map(|l| l.split(" (").next().unwrap()).collect();
        // T1 goes in and T2 is made ready; T2 goes in and T3 is made ready; T3 goes in and T1 is made ready for the next part
        assert_eq!(calls, vec!["T1 M6", "T2", "T2 M6", "T3", "T3 M6", "T1"], "{text}");
        assert!(text.contains("T2 ( NEXT TOOL, MADE READY )"));
        // the checker has nothing to say of it
        let a = crate::gcode::analyze(&text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error && !d.message.contains("tool")), "{:?}", a.diagnostics.iter().map(|d| &d.message).collect::<Vec<_>>());
        // one tool only: there is no next tool to call
        j.ops.truncate(2);
        assert!(!post(&j).text.lines().any(|l| l.starts_with('T') && !l.contains("M6")));
        // and with no changer there is nothing to make ready
        j.ops.push(Op { tool: 2, diameter: 5.0, ..Op::new(OpKind::Drill) });
        j.post.tool_changer = false;
        assert!(!post(&j).text.lines().any(|l| l.starts_with('T')));
    }

    #[test]
    fn options_change_the_writing_not_the_cut() {
        let mut j = job();
        let plain = check(&post(&j).text, Dialect::Fanuc);
        j.post.line_numbers = true;
        j.post.comments = false;
        let text = post(&j).text;
        assert!(!text.contains('(') || text.lines().all(|l| !l.starts_with('(')));
        assert!(text.lines().filter(|l| l.starts_with('N')).count() > 20 && text.contains("N10 "));
        // in inches: G20, everything 25.4 times smaller
        j.post = PostConfig { inch: true, ..PostConfig::default() };
        let text = post(&j).text;
        assert!(text.contains("G20") && !text.contains("G21"));
        assert!(text.contains("TOOL DIA. - 0.2362"));
        let inch = check(&text, Dialect::Fanuc);
        let (a, b) = (plain.stats.cut_bounds.unwrap(), inch.stats.cut_bounds.unwrap());
        for k in 0..3 {
            // (the checker reports in millimetres whatever the program is in)
            assert!((a.0[k] - b.0[k]).abs() < 0.02 && (a.1[k] - b.1[k]).abs() < 0.02, "{a:?} {b:?}");
        }
    }

    #[test]
    fn feeds_and_speeds_follow_the_material_and_the_tool() {
        let alu = &MATERIALS[0];
        let steel = MATERIALS.iter().find(|m| m.name == "Mild steel").unwrap();
        let op = Op::new(OpKind::Contour);
        // 6 mm carbide in aluminium wants 15900 rpm: the spindle's 10000 is the limit
        let (rpm, feed, plunge) = suggest(&op, alu, 10000.0);
        assert_eq!(rpm, 10000.0);
        assert!((feed - 10000.0 * 2.0 * 0.06 * 0.6).abs() < 10.0 && (plunge - feed * 0.3).abs() < 1.0, "{feed} {plunge}");
        // a faster spindle is used
        assert_eq!(suggest(&op, alu, 24000.0).0, 15900.0);
        // steel is slower in every way; so is a high-speed steel tool; more flutes feed faster
        let (srpm, sfeed, _) = suggest(&op, steel, 10000.0);
        assert!(srpm < rpm && sfeed < feed);
        assert!(suggest(&Op { carbide: false, ..op.clone() }, steel, 10000.0).0 < srpm);
        assert!(suggest(&Op { flutes: 4, ..op.clone() }, steel, 10000.0).1 > sfeed * 1.9);
        // a drill is fed by the turn
        let (drpm, dfeed, _) = suggest(&Op::new(OpKind::Drill), steel, 10000.0);
        assert!(drpm < srpm && (dfeed / drpm - 5.0 * 0.02 * 0.8).abs() < 0.01, "{drpm} {dfeed}");
    }

    #[test]
    fn the_setup_sheet_lists_what_the_machinist_needs() {
        let mut j = job();
        j.material = 3;
        j.clamps.push(Clamp { name: "Left clamp".into(), at: [-35.0, 10.0], size: [20.0, 20.0], height: 15.0, ..Default::default() });
        j.ops[0].flute_len = 3.0;
        j.add_setup();
        j.ops = vec![Op::new(OpKind::Face)];
        j.activate(0);
        let before = j.clone();
        let html = setup_sheet(&j);
        // nothing about the job is changed by writing its sheet
        assert_eq!(j.setup_name, before.setup_name);
        assert_eq!(j.ops, before.ops);
        // the name is made safe for the page, both setups are there, each with its program
        assert!(html.contains("Bracket &lt;A&gt;") && !html.contains("Bracket <A>"));
        assert!(html.contains("Setup 1 &middot; program O1000") && html.contains("Setup 2 &middot; program O1001"));
        // tools, with the one that is too short flagged; toolpaths; the clamp; the material
        assert!(html.contains("<td>T1</td><td>6 mm end mill</td>") && html.contains("<td>T2</td><td>5 mm drill</td>"));
        assert!(html.contains("&#9888;"));
        assert!(html.contains("Left clamp") && html.contains("Mild steel") && html.contains("G55"));
        assert!(html.contains("cutting length"), "the warning from the post is carried onto the sheet");
        assert!(html.matches("<svg").count() == 2 && html.contains("X0 Y0"));
        // each tool's offsets, its kind, how long it cuts for, and how far it has to reach
        assert!(html.contains("<th>Offsets</th>") && html.contains("<td>H1</td>") && html.contains("<td>H2</td>") && html.contains("end mill") && html.contains("Cutting time"));
        assert!(html.contains("Tool changes") && html.contains("Program lines") && html.contains("Checked by"));
        // with no tool life given, none is reported; given one, how much of it a part uses and how many parts it lasts
        assert!(!html.contains("Life used"));
        let mut long = j.clone();
        long.tool_life = 30.0;
        let with_life = setup_sheet(&long);
        assert!(with_life.contains("Life used") && with_life.contains("% &middot;") && with_life.contains("parts"), "{}", &with_life[with_life.find("<h3>Tools").unwrap()..][..1500]);
        // a tool that would be worn out before the part is done is flagged
        long.tool_life = 0.001;
        assert!(setup_sheet(&long).contains("worn out"));
        // timed with the machine's acceleration, the job takes longer and the sheet says so
        let mut slow = j.clone();
        slow.machine.motion = crate::gcode::timing::Motion { on: true, accel: 300.0, rapid: 5000.0, corner: 0.01 };
        assert_eq!(slow.motion(), slow.machine.motion);
        let sheet = setup_sheet(&slow);
        assert!(sheet.contains("(with acceleration)") && !html.contains("(with acceleration)"));
        let run = |h: &str| h.split("<b>Run time</b>").nth(1).unwrap().split("</div>").next().unwrap().to_string();
        assert_ne!(run(&sheet).replace(" (with acceleration)", ""), run(&html));
        // a tool's own life counts in place of the job's: for that tool only
        let mut own = j.clone();
        assert!(own.ops.len() >= 2 && own.ops[0].tool != own.ops[1].tool, "the sample job needs two tools");
        let (first, second) = (own.ops[0].tool, own.ops[1].tool);
        own.ops[0].tool_life = 45.0;
        assert_eq!((own.life_of(first), own.life_of(second)), (45.0, 0.0));
        let sheet = setup_sheet(&own);
        assert!(sheet.contains("<th class=\"n\">Tool life</th>") && sheet.contains("<td class=\"n\">45 min 00 s</td>") && sheet.contains("not given"), "{}", &sheet[sheet.find("<h3>Tools").unwrap()..][..2500]);
        own.tool_life = 90.0;
        assert_eq!((own.life_of(first), own.life_of(second)), (45.0, 90.0));
        let sheet = setup_sheet(&own);
        assert!(sheet.contains("45 min 00 s") && sheet.contains("1 h 30 min") && !sheet.contains("not given"));
        // a short life on one tool wears out that tool alone
        own.ops[0].tool_life = 0.001;
        let sheet = setup_sheet(&own);
        assert_eq!(sheet.matches("would be worn out").count(), 1);
        assert!(sheet.contains(&format!("T{first} would be worn out")));
        // a toolpath switched off does not speak for its tool
        own.ops[0].enabled = false;
        assert_eq!(own.life_of(first), 90.0);
        // a contour left to the control's compensation needs its D offset set as well
        let mut comp = j.clone();
        comp.ops[0].comp = CutComp::Control;
        comp.ops[0].side = Side::Outside;
        if comp.ops[0].kind == OpKind::Contour {
            assert!(setup_sheet(&comp).contains("H1, D1"));
        }
        // every tag opened is closed
        for tag in ["table", "svg", "div", "h2", "h3"] {
            assert_eq!(html.matches(&format!("<{}", tag)).count(), html.matches(&format!("</{}>", tag)).count(), "{tag}");
        }
    }
}

#[cfg(test)]
mod rotary_tests {
    use super::*;
    use crate::gcode::interp::rot_apply;

    fn check(text: &str) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        a
    }

    /// A square bar 20 x 20, 40 long, lying along X with the axis through its middle.
    fn bar() -> Job {
        let v = |x: f32, y: f32, z: f32| [x * 40.0, y * 20.0 - 10.0, z * 20.0 - 10.0];
        let c = [v(0.0, 0.0, 0.0), v(1.0, 0.0, 0.0), v(1.0, 1.0, 0.0), v(0.0, 1.0, 0.0), v(0.0, 0.0, 1.0), v(1.0, 0.0, 1.0), v(1.0, 1.0, 1.0), v(0.0, 1.0, 1.0)];
        let mut m = mesh::Mesh::default();
        for q in [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]] {
            m.tris.push([c[q[0]], c[q[1]], c[q[2]]]);
            m.tris.push([c[q[0]], c[q[2]], c[q[3]]]);
        }
        let mut j = Job { geometry: mesh::geometry(m), ..Default::default() };
        j.place();
        j
    }

    #[test]
    fn the_leaning_head_is_checked_against_the_part_and_its_clamps() {
        use super::machine::{Held, Obstacle, Part};
        let m = Machine::default();
        // a tool 100 mm from tip to nose, its holder the last 70 of that and 20 mm in radius
        let held = Held { gauge: 100.0, holder: Some((30.0, 20.0)), known: true, tool_r: 3.0 };
        // a post standing beside the work, from 90 to 110 mm away along Y, 60 tall
        let post_ = vec![Obstacle { name: "post".into(), lo: [-10.0, 90.0], hi: [10.0, 110.0], top: 60.0, tool_too: false, bottom: 0.0 }];
        // upright over the origin: nothing of the head is near it
        assert_eq!(m.touching_tilted([0.0, 0.0, 10.0], [0.0, 0.0, 1.0], &held, &post_, None), None);
        // leant right over towards it, the tool's axis along Y at 40 mm up: the holder reaches from Y30 to Y100, into the post
        assert_eq!(m.touching_tilted([0.0, 0.0, 40.0], [0.0, 1.0, 0.0], &held, &post_, None), Some((Part::Holder, Some(0))));
        // at 90 mm up the holder passes over the post, but the nose behind it, 45 mm in radius, comes down onto it
        assert_eq!(m.touching_tilted([0.0, 0.0, 90.0], [0.0, 1.0, 0.0], &held, &post_, None), Some((Part::Nose, Some(0))));
        // from well above everything, nothing does
        assert_eq!(m.touching_tilted([0.0, 0.0, 260.0], [0.0, 1.0, 0.0], &held, &post_, None), None);
        // leant the other way it is nowhere near
        assert_eq!(m.touching_tilted([0.0, 0.0, 40.0], [0.0, -1.0, 0.0], &held, &post_, None), None);
        // with no holder given it is the nose that gets there
        let stub = Held { gauge: 60.0, holder: None, known: true, tool_r: 3.0 };
        assert_eq!(m.touching_tilted([0.0, 0.0, 40.0], [0.0, 1.0, 0.0], &stub, &post_, None), Some((Part::Nose, Some(0))));
        // a thin pin that would slip between the places looked at is still found, inside the head
        let pin = vec![Obstacle { name: "pin".into(), lo: [-1.0, 199.0], hi: [1.0, 201.0], top: 41.0, tool_too: false, bottom: 39.0 }];
        assert_eq!(m.touching_tilted([0.0, 0.0, 40.0], [0.0, 1.0, 0.0], &held, &pin, None), Some((Part::Head, Some(0))));
        // ---- on a 5-axis job: a tool leant at 60 degrees over the square bar, with a holder that is all too fat
        let mut j = bar();
        j.rotary = RotaryAxes::Five;
        j.machine = Machine { on: true, head_on: true, travel: [600.0, 500.0, 500.0], stock_at: [250.0, 200.0], raise: 150.0, ..Default::default() };
        // (the toolpath is given no holder to keep off the model itself: this is the machine's check alone)
        j.ops = vec![Op { tilt_a: 60.0, step_over: 0.5, ..Op::new(OpKind::Surface) }];
        // the tool comes at the bar from the -Y side, leaning 60 degrees; a strap stands on that side of it.
        // With a tool taken as only 15 mm long, the spindle nose, 90 mm across, is in the strap
        j.clamps.push(Clamp { name: "Strap".into(), at: [10.0, -60.0], size: [20.0, 30.0], height: 20.0, ..Default::default() });
        j.machine.tool_len = 15.0;
        let p = post(&j);
        check(&p.text);
        assert!(p.notes.iter().any(|n| n.contains("with T1 leaning (A60 C0) the spindle nose runs into Strap") && n.contains("taken as 15 mm")), "{:?}", p.notes);
        // and where so short a tool reaches over the bar's far edge, the nose is down on the bar itself
        assert!(p.notes.iter().any(|n| n.contains("the spindle nose runs into the part")), "{:?}", p.notes);
        // one 200 mm long holds the nose well clear
        j.machine.tool_len = 200.0;
        let p = post(&j);
        assert!(!p.notes.iter().any(|n| n.contains("leaning")), "{:?}", p.notes);
        // and with the head not modelled nothing is said of it either way
        j.machine.tool_len = 15.0;
        j.machine.head_on = false;
        assert!(!post(&j).notes.iter().any(|n| n.contains("leaning")));
    }

    #[test]
    fn the_tool_frame_agrees_with_the_way_programs_are_read() {
        // the tool's own up, carried onto the part, is the direction the viewer gives the tool
        for (a, c) in [(0.0, 0.0), (90.0, 0.0), (30.0, 120.0), (-45.0, 270.0)] {
            let (mine, theirs) = (onto_part(a, c, [0.0, 0.0, 1.0]), rot_apply([a, 0.0, c], [0.0, 0.0, 1.0]));
            for k in 0..3 {
                assert!((mine[k] - theirs[k]).abs() < 1e-12, "{a} {c}: {mine:?} {theirs:?}");
            }
            // and there and back again is where it started
            let r = tool_frame(a, c);
            let p = [3.0, -2.0, 5.0];
            let t = [0, 1, 2].map(|k| r[k][0] * p[0] + r[k][1] * p[1] + r[k][2] * p[2]);
            let back = onto_part(a, c, t);
            assert!((0..3).all(|k| (back[k] - p[k]).abs() < 1e-12));
        }
    }

    #[test]
    fn a_toolpath_from_the_side_on_a_four_axis_machine() {
        let mut j = bar();
        // (the program as it is without the remarks that say what it was made from: this is about its own lines)
        j.post.info = false;
        j.rotary = RotaryAxes::Four;
        j.ops = vec![Op { step_over: 0.4, tilt_a: 90.0, ..Op::new(OpKind::Surface) }];
        let p = plan_oriented(&j.ops[0], &j, None);
        assert!(p.note.is_none() && p.paths3.is_empty() && !p.paths5.is_empty(), "{:?}", p.note);
        // in the tool's frame the bar is the same square: its top is 10 above the axis
        assert!(p.paths5.iter().flatten().all(|q| q[3] == 90.0 && q[4] == 0.0));
        // (a straight pass is kept as its two ends: look at the moves that cross the bar)
        let over_bar: Vec<&[[f64; 5]]> = p.paths5.iter().flat_map(|path| path.windows(2)).filter(|w| w[0][1].abs() < 5.0 && w[0][1] == w[1][1] && w[0][0].min(w[1][0]) < 5.0 && w[0][0].max(w[1][0]) > 35.0).collect();
        assert!(!over_bar.is_empty() && over_bar.iter().all(|w| (w[0][2] - 10.0).abs() < 0.02 && (w[1][2] - 10.0).abs() < 0.02), "{:?}", over_bar.first());
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        // the part is turned once, up where it has room (it swings 14.1 mm), and squared up at the end
        assert!(posted.text.contains("G0 A90.\n") && posted.text.contains("G0 A0.\n") && !posted.text.contains("G43.4") && !posted.text.lines().any(|l| !l.starts_with('(') && l.contains(" C")));
        let a = check(&posted.text);
        assert!(a.stats.rotary_used[0] && !a.stats.tcp);
        // without rotary axes the tilt is ignored: an ordinary pass from above
        j.rotary = RotaryAxes::None;
        assert!(plan_oriented(&j.ops[0], &j, None).paths5.is_empty());
        assert!(!post(&j).text.contains(" A"));
    }

    #[test]
    fn a_toolpath_from_any_side_on_a_five_axis_machine() {
        let mut j = bar();
        j.rotary = RotaryAxes::Five;
        j.ops = vec![Op { step_over: 0.4, tilt_a: 90.0, turn_c: 180.0, ..Op::new(OpKind::Surface) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(posted.text.contains("G43.4 H1") && posted.text.contains("G0 A90. C180."), "{}", posted.text.lines().take(14).collect::<Vec<_>>().join("\n"));
        let a = check(&posted.text);
        assert!(a.stats.tcp);
        // the tool comes from +Y: on the part, its cutting moves over the bar are on the face at Y = 10
        let dir = rot_apply([90.0, 0.0, 180.0], [0.0, 0.0, 1.0]);
        assert!((dir[1] - 1.0).abs() < 1e-9);
        let cuts: Vec<([f64; 3], [f64; 3])> = a.segments.iter().filter(|s| s.kind != crate::gcode::interp::MoveKind::Rapid && s.from[2].abs() < 5.0 && (s.from[2] - s.to[2]).abs() < 1e-6 && s.from[0].min(s.to[0]) < 5.0 && s.from[0].max(s.to[0]) > 35.0).map(|s| (s.from, s.to)).collect();
        assert!(!cuts.is_empty() && cuts.iter().all(|(p, q)| (p[1] - 10.0).abs() < 0.02 && (q[1] - 10.0).abs() < 0.02), "{:?}", cuts.first());
    }

    #[test]
    fn a_rotary_toolpath_follows_the_bar_round() {
        let mut j = bar();
        j.rotary = RotaryAxes::Four;
        let op = Op::new(OpKind::Rotary);
        let p = plan_oriented(&op, &j, None);
        assert!(p.note.is_none(), "{:?}", p.note);
        // rings: the tool always over the axis, going once round at each station
        assert!(p.paths5.iter().flatten().all(|q| q[1] == 0.0));
        let ring = &p.paths5[p.paths5.len() / 2];
        assert!((ring[0][3] - ring[ring.len() - 1][3]).abs() == 360.0);
        // over a flat of the bar the tip is 10 out; at a corner, where the ball rolls over the edge, 14.1
        let (near, far) = (ring.iter().map(|q| q[2]).fold(f64::MAX, f64::min), ring.iter().map(|q| q[2]).fold(f64::MIN, f64::max));
        assert!((near - 10.0).abs() < 0.05 && (far - 200f64.sqrt()).abs() < 0.2, "{near} {far}");
        // travel between rings is outside the swing of the bar
        assert!(p.retract5 > 14.2);
        // in lines along the axis instead: one for each step round
        let lines = plan_oriented(&Op { along_axis: true, ..op.clone() }, &j, None);
        assert!(lines.paths5.len() > 20 && lines.paths5.iter().all(|l| l.iter().all(|q| q[3] == l[0][3])));
        // posted for either kind of machine, the program reads clean
        j.ops = vec![op.clone()];
        let four = post(&j);
        assert!(four.notes.is_empty(), "{:?}", four.notes);
        let a = check(&four.text);
        assert!(a.stats.rotary_used[0] && a.stats.rotary_range[0].1 >= 359.0);
        j.rotary = RotaryAxes::Five;
        assert!(check(&post(&j).text).stats.tcp);
        // and it needs both a model and rotary axes
        j.rotary = RotaryAxes::None;
        assert!(plan_oriented(&op, &j, None).note.is_some());
    }

    #[test]
    fn a_leaning_surface_toolpath_can_be_trochoidal() {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.rotary = RotaryAxes::Five;
        let plain = plan_oriented(&Op { step_over: 0.15, ..Op::new(OpKind::Surface) }, &j, None);
        let op = Op { step_over: 0.15, trochoidal: true, ..Op::new(OpKind::Surface) };
        let upright = plan_oriented(&op, &j, None);
        let leaning = plan_oriented(&Op { lean: 20.0, ..op.clone() }, &j, None);
        assert!(upright.note.is_none() && leaning.note.is_none() && leaning.on_part && leaning.paths3.is_empty());
        // in circles: across and along in the same move, most of the way
        let (both, all) = upright.paths3.iter().flat_map(|q| q.windows(2)).fold((0, 0), |n, w| (n.0 + ((w[1][0] - w[0][0]).abs() > 0.02 && (w[1][1] - w[0][1]).abs() > 0.02) as usize, n.1 + 1));
        assert!(both * 3 > all * 2, "{both} of {all}");
        // the ball sits on the model at every point, as on a straight pass: never below where it may be
        let model = j.geometry.model.as_ref().unwrap();
        let hm = mesh::HeightMap::new(model, 300, 4.0).unwrap();
        let cutter = op.cutter();
        // (beside an upright wall a hair to one side is the whole height of the wall, and the two
        // grids do not line up: so against the lowest it may be within half a millimetre)
        let may_be = |q: &[f64; 3]| (0..9).map(|o| hm.drop_cutter(q[0] + (o % 3) as f64 * 0.5 - 0.5, q[1] + (o / 3) as f64 * 0.5 - 0.5, &cutter)).fold(f64::MAX, f64::min);
        assert!(upright.paths3.iter().flatten().all(|q| q[2] >= may_be(q) - 0.3));
        // and everywhere a straight pass goes, a circle has been close by, at much the same height
        let pts: Vec<[f64; 3]> = upright.paths3.iter().flatten().copied().collect();
        for q in plain.paths3.iter().flatten().step_by(7) {
            assert!(pts.iter().any(|t| (t[0] - q[0]).hypot(t[1] - q[1]) < 1.0), "nothing near {q:?}");
        }
        // several times the travel
        let length = |p: &Vec<Vec<[f64; 3]>>| p.iter().map(|q| q.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>()).sum::<f64>();
        assert!(length(&upright.paths3) > 2.0 * length(&plain.paths3), "{} {}", length(&upright.paths3), length(&plain.paths3));
        // leaned: point for point the middle of the ball is where the upright tool put it
        let (a, b): (Vec<[f64; 3]>, Vec<[f64; 5]>) = (pts, leaning.paths5.into_iter().flatten().collect());
        assert_eq!(a.len(), b.len());
        let mut most = 0.0f64;
        for (u, l) in a.iter().zip(&b) {
            let d = rot_apply([l[3], 0.0, l[4]], [0.0, 0.0, 1.0]);
            let centre = [l[0] + 3.0 * d[0], l[1] + 3.0 * d[1], l[2] + 3.0 * d[2]];
            assert!((centre[0] - u[0]).abs() < 1e-9 && (centre[1] - u[1]).abs() < 1e-9 && (centre[2] - u[2] - 3.0).abs() < 1e-9, "{u:?} {l:?}");
            most = most.max(l[3]);
        }
        assert!((most - 20.0).abs() < 1e-6, "{most}");
        // and it posts for a 5-axis machine under tool-centre-point control
        j.ops = vec![Op { lean: 20.0, ..op.clone() }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(check(&posted.text).stats.tcp);
    }

    #[test]
    fn rotary_and_tilted_toolpaths_can_be_trochoidal() {
        // a 20 mm square bar along X, from 0 to 40
        let mut j = bar();
        j.rotary = RotaryAxes::Four;
        let plain = Op::new(OpKind::Rotary);
        let r = plain.diameter / 2.0;
        let length = |p: &Plan| p.paths5.iter().map(|q| q.windows(2).map(|w| ((w[1][0] - w[0][0]).powi(2) + (w[1][2] - w[0][2]).powi(2) + ((w[1][3] - w[0][3]).to_radians() * w[1][2]).powi(2)).sqrt()).sum::<f64>()).sum::<f64>();
        // how far the middle of the ball is from the bar, with the tool at an angle round it
        let off_bar = |q: &[f64; 5]| {
            let (a, c) = (q[3].to_radians(), q[2] + r);
            let (y, z) = (c * a.sin(), c * a.cos());
            let (dy, dz) = ((y.abs() - 10.0).max(0.0), (z.abs() - 10.0).max(0.0));
            if q[0] < 0.0 || q[0] > 40.0 { f64::MAX } else if dy == 0.0 && dz == 0.0 { -(10.0 - y.abs()).min(10.0 - z.abs()) } else { dy.hypot(dz) }
        };
        for along_axis in [false, true] {
            let op = Op { trochoidal: true, step_over: 0.15, along_axis, ..plain.clone() };
            let p = plan_oriented(&op, &j, None);
            assert!(p.note.is_none() && !p.paths5.is_empty(), "{:?}", p.note);
            assert!(p.paths5.iter().flatten().all(|q| q[1] == 0.0 && q[4] == 0.0));
            // in circles: along the axis and round it in the same move, for most of the way
            let (both, all) = p.paths5.iter().flat_map(|q| q.windows(2)).fold((0, 0), |n, w| (n.0 + ((w[1][0] - w[0][0]).abs() > 0.02 && (w[1][3] - w[0][3]).abs() > 0.02) as usize, n.1 + 1));
            assert!(both * 2 > all, "{both} of {all}");
            // never into the bar: the ball's middle keeps its radius off it
            let nearest = p.paths5.iter().flatten().map(off_bar).fold(f64::MAX, f64::min);
            assert!(nearest > r - 0.1, "{nearest}");
            // and all of it is reached: wherever you look round the bar and along it, the ball has touched nearby
            let touching: Vec<&[f64; 5]> = p.paths5.iter().flatten().filter(|q| off_bar(q) < r + 0.1).collect();
            for ix in 0..=8 {
                for ia in 0..36 {
                    let (x, a) = (ix as f64 * 5.0, ia as f64 * 10.0);
                    assert!(touching.iter().any(|q| (q[0] - x).abs() < 1.5 && ((q[3] - a + 180.0).rem_euclid(360.0) - 180.0).abs() < 8.0), "nothing at X{x} A{a} ({along_axis})");
                }
            }
            // several times the travel of plain passes
            let usual = plan_oriented(&Op { along_axis, ..plain.clone() }, &j, None);
            assert!(length(&p) > 2.0 * length(&usual), "{} {}", length(&p), length(&usual));
            // and it posts clean on either kind of machine
            for rotary in [RotaryAxes::Four, RotaryAxes::Five] {
                let job = Job { ops: vec![op.clone()], rotary, ..j.clone() };
                let posted = post(&job);
                assert!(posted.notes.is_empty(), "{:?}", posted.notes);
                assert!(check(&posted.text).stats.rotary_used[0]);
            }
        }
        // ---- roughing from the side: the clearing is trochoidal there as it is from above
        // (from stock 4 mm bigger all round, so there is something to clear)
        j.stock = StockDef { side: 4.0, top: 4.0, ..Default::default() };
        j.place();
        let from_side = |trochoidal: bool| plan_oriented(&Op { trochoidal, step_over: if trochoidal { 0.15 } else { 0.5 }, tilt_a: 90.0, ..Op::new(OpKind::Rough) }, &j, None);
        let (usual, troch) = (from_side(false), from_side(true));
        assert!(troch.note.is_none() && troch.paths3.is_empty() && !troch.paths5.is_empty(), "{:?}", troch.note);
        assert!(troch.paths5.iter().flatten().all(|q| q[3] == 90.0));
        let flat = |p: &Plan| p.paths5.iter().map(|q| q.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>()).sum::<f64>();
        assert!(flat(&troch) > 2.0 * flat(&usual), "{} {}", flat(&troch), flat(&usual));
        // it goes as deep, and no deeper, than the usual passes
        let low = |p: &Plan| p.paths5.iter().flatten().map(|q| q[2]).fold(f64::MAX, f64::min);
        assert!((low(&troch) - low(&usual)).abs() < 1e-6, "{} {}", low(&troch), low(&usual));
    }

    #[test]
    fn leaning_a_ball_keeps_its_centre_where_it_was() {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.rotary = RotaryAxes::Five;
        let upright = plan_oriented(&Op { step_over: 0.3, ..Op::new(OpKind::Surface) }, &j, None);
        let leaning = plan_oriented(&Op { step_over: 0.3, lean: 20.0, ..Op::new(OpKind::Surface) }, &j, None);
        assert!(leaning.on_part && leaning.paths3.is_empty());
        let (a, b): (Vec<[f64; 3]>, Vec<[f64; 5]>) = (upright.paths3.into_iter().flatten().collect(), leaning.paths5.into_iter().flatten().collect());
        assert_eq!(a.len(), b.len());
        let mut most = 0.0f64;
        for (u, l) in a.iter().zip(&b) {
            // the centre of the ball: 3 mm up the tool from its tip, whichever way the tool points
            let d = rot_apply([l[3], 0.0, l[4]], [0.0, 0.0, 1.0]);
            let centre = [l[0] + 3.0 * d[0], l[1] + 3.0 * d[1], l[2] + 3.0 * d[2]];
            assert!((centre[0] - u[0]).abs() < 1e-9 && (centre[1] - u[1]).abs() < 1e-9 && (centre[2] - u[2] - 3.0).abs() < 1e-9, "{u:?} {l:?}");
            assert!(l[3] >= 0.0 && l[3] <= 20.0 + 1e-9);
            most = most.max(l[3]);
        }
        // it leans, as far as it is allowed, on the sides of the pyramid, and not at all out on the flat
        assert!((most - 20.0).abs() < 1e-6);
        assert!(b.iter().filter(|q| q[0] > 40.0 && q[0] < 55.0 && q[1] > 8.0 && q[1] < 32.0).all(|q| q[3] < 0.5));
        j.ops = vec![Op { step_over: 0.3, lean: 20.0, ..Op::new(OpKind::Surface) }];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(check(&posted.text).stats.tcp);
        // a flat end mill is not leaned: its end is not a ball
        assert!(!plan_oriented(&Op { tool_kind: ToolKind::Flat, lean: 20.0, ..Op::new(OpKind::Surface) }, &j, None).on_part);
    }
}

#[cfg(test)]
mod adaptive_tests {
    use super::*;

    /// How wide a cut the tool takes along a path: walking it in small steps
    /// over a grid of what is still there, the area newly cleared at each step
    /// divided by the step is the width of material met. Returns, for every
    /// step, (length, width).
    pub(super) fn widths(paths: &[Vec<[f64; 2]>], lo: [f64; 2], hi: [f64; 2], r: f64) -> Vec<(f64, f64)> {
        let cell = 0.2;
        let (nx, ny) = (((hi[0] - lo[0]) / cell).ceil() as usize + 1, ((hi[1] - lo[1]) / cell).ceil() as usize + 1);
        let mut gone = vec![false; nx * ny];
        let mut out = Vec::new();
        let take = |c: [f64; 2], gone: &mut Vec<bool>| -> f64 {
            let mut n = 0;
            let (i0, i1) = ((((c[0] - r - lo[0]) / cell).floor().max(0.0)) as usize, (((c[0] + r - lo[0]) / cell).ceil() as usize).min(nx - 1));
            let (j0, j1) = ((((c[1] - r - lo[1]) / cell).floor().max(0.0)) as usize, (((c[1] + r - lo[1]) / cell).ceil() as usize).min(ny - 1));
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let (x, y) = (lo[0] + i as f64 * cell, lo[1] + j as f64 * cell);
                    if !gone[j * nx + i] && (x - c[0]).hypot(y - c[1]) <= r {
                        gone[j * nx + i] = true;
                        n += 1;
                    }
                }
            }
            n as f64 * cell * cell
        };
        for path in paths {
            // (the first touch of each path is a plunge, not a cut along)
            if let Some(start) = path.first() {
                take(*start, &mut gone);
            }
            // every 2 mm of travel: the area cleared in it, over its length. Shorter than that
            // and the grid's own coarseness shows as width that is not there
            let (mut run, mut area) = (0.0, 0.0);
            for w in path.windows(2) {
                let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                let n = ((len / 0.2).ceil() as usize).max(1);
                for s in 1..=n {
                    let t = s as f64 / n as f64;
                    area += take([w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t], &mut gone);
                    run += len / n as f64;
                    if run >= 2.0 {
                        out.push((run, area / run));
                        (run, area) = (0.0, 0.0);
                    }
                }
            }
            if run > 0.5 {
                out.push((run, area / run));
            }
        }
        out
    }

    fn pocket_job() -> (Geometry, Op) {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true });
        (g, Op { chains: vec![0], ..Op::new(OpKind::Pocket) })
    }

    /// The paths of a pocket at its first depth, as flat lines.
    fn flat(p: &Plan) -> Vec<Vec<[f64; 2]>> {
        if !p.paths.is_empty() {
            p.paths.iter().map(|q| { let mut v = q.pts.clone(); if q.closed { v.push(v[0]); } v }).collect()
        } else {
            p.paths3.iter().map(|q| q.iter().filter(|c| (c[2] + 2.5).abs() < 1e-6).map(|c| [c[0], c[1]]).collect::<Vec<_>>()).filter(|v: &Vec<[f64; 2]>| v.len() > 1).collect()
        }
    }

    /// The share of the travel on which the cut is wider than `times` the stepover.
    fn share_wider(w: &[(f64, f64)], times: f64, step: f64) -> f64 {
        w.iter().filter(|x| x.1 > times * step).map(|x| x.0).sum::<f64>() / w.iter().map(|x| x.0).sum::<f64>()
    }

    #[test]
    fn a_trochoidal_slot_never_cuts_the_tools_full_width() {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[10.0, 20.0], [40.0, 20.0], [40.0, 35.0]], closed: false });
        let plain = Op { chains: vec![0], side: Side::On, depth: 2.5, step_down: 2.5, ..Op::new(OpKind::Contour) };
        let op = Op { slot_width: 10.0, step_over: 0.15, ..plain.clone() };
        let (a, b) = (plan(&plain, &g), plan(&op, &g));
        assert!(b.note.is_none() && b.warnings.is_empty() && b.paths.is_empty() && b.paths3.len() == 1, "{:?} {:?}", b.note, b.warnings);
        let path = &b.paths3[0];
        // the middle of the tool stays within 2 mm of the line: a 10 mm slot with a 6 mm tool
        let from_line = |q: &[f64; 3]| seg_dist2([q[0], q[1]], [10.0, 20.0], [40.0, 20.0]).min(seg_dist2([q[0], q[1]], [40.0, 20.0], [40.0, 35.0])).sqrt();
        assert!(path.iter().all(|q| from_line(q) < 2.0 + 0.05), "{}", path.iter().map(from_line).fold(0.0, f64::max));
        // down a spiral: going round while losing height, never straight down
        assert!(path[0][2] == 0.0 && path.windows(2).all(|w| w[1][2] <= w[0][2] && (w[1][2] == w[0][2] || (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) > 0.1)));
        assert!(path.iter().any(|q| (q[2] + 2.5).abs() < 1e-9) && path.iter().all(|q| q[2] >= -2.5 - 1e-9));
        // once down, the cut is a thin crescent, where the plain slot is the tool's width all the way
        let (wa, wb) = (widths(&flat(&a), [0.0, 10.0], [50.0, 45.0], 3.0), widths(&flat(&b), [0.0, 10.0], [50.0, 45.0], 3.0));
        let travel = |w: &[(f64, f64)]| w.iter().map(|x| x.0).sum::<f64>();
        let wide = |w: &[(f64, f64)]| w.iter().filter(|x| x.1 > 2.0).map(|x| x.0).sum::<f64>() / travel(w);
        assert!(wide(&wa) > 0.9, "{}", wide(&wa));
        // (the first circle at depth runs in the groove the spiral left, so nothing here is wide)
        assert!(wide(&wb) < 0.03, "{}", wide(&wb));
        // and the slot is cleared: everywhere within 5 mm of the line is under the tool at some time
        let down: Vec<[f64; 2]> = path.iter().filter(|q| q[2] < -2.49).map(|q| [q[0], q[1]]).collect();
        for j in 0..70 {
            for i in 0..100 {
                let q = [i as f64 * 0.5, 10.0 + j as f64 * 0.5, 0.0];
                if from_line(&q) < 4.9 {
                    assert!(down.windows(2).any(|w| seg_dist2([q[0], q[1]], w[0], w[1]) <= 9.0), "{q:?} is left standing");
                }
            }
        }
        // it posts as arcs and runs clean
        let job = Job { geometry: g.clone(), ops: vec![op.clone()], arcs: true, ..Default::default() };
        let posted = post(&job);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let an = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(an.diagnostics.is_empty(), "{:?}", an.diagnostics.iter().take(4).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert!(posted.text.lines().filter(|l| l.contains("G3")).count() > 20, "{}", posted.text.lines().count());
        // too wide for the tool: cut as wide as it can be, and said so
        let p = plan(&Op { slot_width: 20.0, ..op.clone() }, &g);
        assert!(p.warnings.len() == 1 && p.paths3[0].iter().all(|q| from_line(q) < 2.7 + 0.05), "{:?}", p.warnings);
        // a closed line gets a wall pass on both sides
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true });
        let p = plan(&Op { chains: vec![1], ..op.clone() }, &g);
        let xs = |x: f64| p.paths3[0].iter().filter(|q| (q[0] - x).abs() < 0.06 && q[2] < -2.4).count();
        assert!(xs(-2.0) > 1 && xs(2.0) > 1, "{} {}", xs(-2.0), xs(2.0));
    }

    #[test]
    fn a_trochoidal_pocket_takes_only_thin_cuts() {
        let (g, op) = pocket_job();
        let offset = plan(&op, &g);
        let adaptive = plan(&Op { adaptive: true, ..op.clone() }, &g);
        let troch = plan(&Op { trochoidal: true, step_over: 0.15, ..op.clone() }, &g);
        assert!(troch.note.is_none() && troch.paths.is_empty(), "{:?}", troch.note);
        assert!(troch.paths3.iter().flatten().all(|q| q[0] > 2.9 && q[0] < 57.1 && q[1] > 2.9 && q[1] < 37.1));
        let (wo, wa, wt) = (widths(&flat(&offset), [-1.0, -1.0], [61.0, 41.0], 3.0), widths(&flat(&adaptive), [-1.0, -1.0], [61.0, 41.0], 3.0), widths(&flat(&troch), [-1.0, -1.0], [61.0, 41.0], 3.0));
        let cleared = |w: &[(f64, f64)]| w.iter().map(|x| x.0 * x.1).sum::<f64>();
        let travel = |w: &[(f64, f64)]| w.iter().map(|x| x.0).sum::<f64>();
        // a cut wider than 2 mm, with 0.9 mm a circle: most of the way for the others, hardly ever here
        assert!(share_wider(&wt, 2.0, 1.0) < 0.03 && share_wider(&wa, 2.0, 1.0) > 0.5 && share_wider(&wo, 2.0, 1.0) > 0.9, "{} {} {}", share_wider(&wt, 2.0, 1.0), share_wider(&wa, 2.0, 1.0), share_wider(&wo, 2.0, 1.0));
        // at the price of several times the travel, without lifting more than once a depth
        assert!(travel(&wt) > 5.0 * travel(&wa) && troch.paths3.len() <= 4, "{} {}", travel(&wt), troch.paths3.len());
        assert!(cleared(&wt) > cleared(&wo) * 0.99, "{} {}", cleared(&wt), cleared(&wo));
    }

    #[test]
    fn rest_roughing_can_clear_adaptively_and_trochoidally() {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.stock = StockDef { side: 4.0, top: 1.0, ..Default::default() };
        j.place();
        let (lo, hi) = j.stock_box.unwrap();
        let cut = |stock: &mut crate::stock::Stock, p: &Plan, d: f64| {
            for path in &p.paths3 {
                for w in path.windows(2) {
                    stock.cut(w[0], w[1], crate::stock::ToolShape::flat(d), false);
                }
            }
        };
        // a 16 mm tool first, which cannot get into the 10 mm hole; then a 4 mm one for what it left
        let big = plan(&Op { diameter: 16.0, ..Op::new(OpKind::Rough) }, &j.geometry);
        let run = |adaptive: bool, trochoidal: bool| {
            let p = plan(&Op { diameter: 4.0, rest_tool: 16.0, adaptive, trochoidal, step_over: if trochoidal { 0.15 } else { 0.5 }, ..Op::new(OpKind::Rough) }, &j.geometry);
            assert!(p.note.is_none(), "{:?}", p.note);
            let mut stock = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 240);
            cut(&mut stock, &big, 16.0);
            let before = stock.removed_volume();
            cut(&mut stock, &p, 4.0);
            let length: f64 = p.paths3.iter().map(|q| q.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>()).sum();
            (stock.removed_volume() - before, stock, length, p.paths3.len())
        };
        let (usual, _, usual_len, usual_n) = run(false, false);
        assert!(usual > 300.0, "{usual}");
        for (adaptive, trochoidal) in [(true, false), (false, true)] {
            let (took, stock, len, n) = run(adaptive, trochoidal);
            // as much comes off as with the usual passes, near enough
            assert!(took > 0.93 * usual, "{took} {usual}");
            // with fewer lifts; adaptive in less travel than the usual passes, trochoidal in more
            assert!(n < usual_n && (len < usual_len) == adaptive, "{n} {usual_n} {len} {usual_len}");
            // and never into the model
            let hm = mesh::HeightMap::on_grid(j.geometry.model.as_ref().unwrap(), stock.origin, stock.cell, stock.nx, stock.ny);
            let deepest = (0..stock.nx * stock.ny).filter(|k| hm.z[*k] > f32::NEG_INFINITY).map(|k| (hm.z[k] - stock.h[k]) as f64).fold(0.0, f64::max);
            assert!(deepest < 0.6, "cut {deepest} mm below the model");
        }
    }

    #[test]
    fn an_adaptive_pocket_keeps_the_cut_narrow() {
        let (g, op) = pocket_job();
        let offset = plan(&op, &g);
        let adaptive = plan(&Op { adaptive: true, ..op.clone() }, &g);
        assert!(adaptive.note.is_none() && adaptive.paths.is_empty(), "{:?}", adaptive.note);
        // the middle of the tool never nearer a wall than its radius
        assert!(adaptive.paths3.iter().flatten().all(|q| q[0] > 2.9 && q[0] < 57.1 && q[1] > 2.9 && q[1] < 37.1));
        // down a spiral, not straight in: the first path loses height while going round
        let entry = &adaptive.paths3[0];
        assert!(entry[0][2] == 0.0 && entry.windows(2).take(20).all(|w| w[1][2] <= w[0][2] && (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) > 0.1));
        // to both depths
        assert!(adaptive.paths3.iter().flatten().any(|q| (q[2] + 2.5).abs() < 1e-9) && adaptive.paths3.iter().flatten().any(|q| (q[2] + 5.0).abs() < 1e-9));
        let (wo, wa) = (widths(&flat(&offset), [-1.0, -1.0], [61.0, 41.0], 3.0), widths(&flat(&adaptive), [-1.0, -1.0], [61.0, 41.0], 3.0));
        // it clears all that the offset passes clear
        let cleared = |w: &[(f64, f64)]| w.iter().map(|x| x.0 * x.1).sum::<f64>();
        assert!(cleared(&wa) > cleared(&wo) * 0.99, "{} {}", cleared(&wa), cleared(&wo));
        // with far less of the travel in a cut much wider than the stepover: under 4% in a
        // near slot, against the offset passes' 7%, and about half as much over 1.3 times
        let (slot_a, slot_o) = (share_wider(&wa, 1.7, 3.0), share_wider(&wo, 1.7, 3.0));
        assert!(slot_a < 0.04 && slot_a < slot_o * 0.6, "{slot_a} {slot_o}");
        assert!(share_wider(&wa, 1.3, 3.0) < share_wider(&wo, 1.3, 3.0) * 0.7, "{} {}", share_wider(&wa, 1.3, 3.0), share_wider(&wo, 1.3, 3.0));
        // and staying down: at most three paths a depth, where the offset passes lift six times
        assert!(adaptive.paths3.len() <= 6 && offset.paths.len() >= 6, "{} {}", adaptive.paths3.len(), offset.paths.len());
    }

    #[test]
    fn an_adaptive_pocket_goes_round_an_island_and_into_every_part() {
        // a pocket with a round island in it, and a second pocket apart from the first
        let (mut g, mut op) = pocket_job();
        g.chains.push(Chain { pts: (0..48).map(|k| k as f64 / 48.0 * std::f64::consts::TAU).map(|a| [30.0 + 6.0 * a.cos(), 20.0 + 6.0 * a.sin()]).collect(), closed: true });
        g.chains.push(Chain { pts: vec![[70.0, 0.0], [90.0, 0.0], [90.0, 20.0], [70.0, 20.0]], closed: true });
        op.chains = vec![0, 1, 2];
        op.adaptive = true;
        let p = plan(&op, &g);
        assert!(p.note.is_none(), "{:?}", p.note);
        // never into the island, nor through the wall between the two pockets
        assert!(p.paths3.iter().flatten().all(|q| (q[0] - 30.0).hypot(q[1] - 20.0) > 8.9 && !(q[0] > 57.1 && q[0] < 72.9)), "{:?}", p.paths3.iter().flatten().map(|q| (q[0] - 30.0).hypot(q[1] - 20.0)).fold(f64::MAX, f64::min));
        // both pockets are cleared, each from its own spiral
        assert!(p.paths3.iter().flatten().any(|q| q[0] > 75.0) && p.paths3.iter().flatten().any(|q| q[0] < 20.0));
        // all round the island, at the last depth
        for a in 0..8 {
            let t = a as f64 * std::f64::consts::FRAC_PI_4;
            let want = [30.0 + 9.0 * t.cos(), 20.0 + 9.0 * t.sin()];
            assert!(p.paths3.iter().flatten().any(|q| (q[2] + 5.0).abs() < 1e-9 && (q[0] - want[0]).hypot(q[1] - want[1]) < 0.6), "{want:?}");
        }
        // too big a tool is told so, as before
        assert!(plan(&Op { diameter: 50.0, ..op.clone() }, &g).note.is_some());
        // the posted program reads clean
        let mut j = Job { geometry: g, ops: vec![op], ..Default::default() };
        j.place();
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(4).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
    }

    #[test]
    fn adaptive_roughing_works_in_from_the_open() {
        let g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let mut j = Job { geometry: g, ..Default::default() };
        j.stock = StockDef { side: 4.0, top: 1.0, ..Default::default() };
        j.place();
        let run = |adaptive: bool, trochoidal: bool| {
            let mut job = j.clone();
            job.ops = vec![Op { adaptive, trochoidal, step_over: if trochoidal { 0.15 } else { 0.5 }, ..Op::new(OpKind::Rough) }];
            let posted = post(&job);
            assert!(posted.notes.is_empty(), "{:?}", posted.notes);
            let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
            assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(4).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
            let (lo, hi) = job.stock_box.unwrap();
            let mut stock = crate::stock::Stock::new([lo[0], lo[1]], [hi[0], hi[1]], hi[2], lo[2], 240);
            let first = a.segments.iter().position(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).unwrap();
            for (k, s) in a.segments.iter().enumerate() {
                let rapid = s.kind == crate::gcode::interp::MoveKind::Rapid;
                if !(rapid && k < first) {
                    stock.cut(s.from, s.to, crate::stock::ToolShape::flat(6.0), rapid);
                }
            }
            (stock, a.stats.rapid_moves)
        };
        let (straight, lifts_straight) = run(false, false);
        let (adaptive, lifts_adaptive) = run(true, false);
        let (troch, _) = run(false, true);
        // nothing cut on a rapid, and the model is left with stock on it as before
        assert_eq!((straight.rapid_hits, adaptive.rapid_hits, troch.rapid_hits), (0, 0, 0));
        let hm = mesh::HeightMap::on_grid(j.geometry.model.as_ref().unwrap(), adaptive.origin, adaptive.cell, adaptive.nx, adaptive.ny);
        let mut worst = 0.0f64;
        for k in 0..adaptive.nx * adaptive.ny {
            if hm.z[k] > f32::NEG_INFINITY {
                worst = worst.max((hm.z[k] - adaptive.h[k]) as f64);
            }
        }
        assert!(worst < 0.6, "the stock was cut {worst} mm below the model");
        // it takes away as much as the straight passes do, to within a few parts in a hundred
        let (a, b) = (adaptive.removed_volume(), straight.removed_volume());
        assert!((a - b).abs() < 0.04 * b, "{a} {b}");
        // trochoidal roughing likewise, and it does not cut into the model either
        let t = troch.removed_volume();
        assert!((t - b).abs() < 0.04 * b, "{t} {b}");
        let deepest = (0..troch.nx * troch.ny).filter(|k| hm.z[*k] > f32::NEG_INFINITY).map(|k| (hm.z[k] - troch.h[k]) as f64).fold(0.0, f64::max);
        assert!(deepest < 0.6, "the stock was cut {deepest} mm below the model");
        // with fewer lifts between passes
        assert!(lifts_adaptive < lifts_straight, "{lifts_adaptive} {lifts_straight}");
    }
}

#[cfg(test)]
mod more_toolpath_tests {
    use super::*;
    use crate::gcode::interp::rot_apply;

    /// A 60 x 40 plate with a 10 mm circle in the middle and a 30 mm one beside it.
    fn plate() -> Geometry {
        let ring = |c: [f64; 2], d: f64| Chain { pts: (0..48).map(|k| { let a = k as f64 / 48.0 * std::f64::consts::TAU; [c[0] + d / 2.0 * a.cos(), c[1] + d / 2.0 * a.sin()] }).collect(), closed: true };
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true });
        g.chains.push(ring([30.0, 20.0], 10.0));
        g.holes.push(Hole { at: [30.0, 20.0], diameter: 10.0, chain: Some(1) });
        g
    }

    fn check(text: &str) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        a
    }

    #[test]
    fn holes_can_be_spotted_reamed_bored_and_seated() {
        let g = plate();
        for (cycle, word) in [(HoleCycle::Spot, "G82"), (HoleCycle::Counterbore, "G82"), (HoleCycle::Ream, "G85"), (HoleCycle::Bore, "G86")] {
            let mut job = Job { geometry: g.clone(), ops: vec![Op { cycle, peck: 0.0, ..Op::new(OpKind::Drill) }], ..Default::default() };
            let posted = post(&job);
            assert!(posted.notes.is_empty(), "{:?}", posted.notes);
            let line = posted.text.lines().find(|l| l.contains(word)).unwrap_or_else(|| panic!("no {word}"));
            // a dwell of half a second for a spot or a seat, and none for the others
            assert_eq!(line.contains("P500"), word == "G82", "{line}");
            check(&posted.text);
            // on a control with no cycles it is written out: a reamer feeds out, the others dwell or rapid
            job.post.cycles = false;
            let long = post(&job).text;
            assert!(!long.contains(word) && long.contains("G1 Z-10."), "{long}");
            assert_eq!(long.contains("G4 P500"), word == "G82");
            check(&long);
        }
    }

    #[test]
    fn a_hole_is_opened_to_size_or_threaded_with_a_mill() {
        let g = plate();
        // ---- the 10 mm circle with a 6 mm end mill: the middle of the tool goes round 2 mm out
        let op = Op { cycle: HoleCycle::CircleMill, tool_kind: ToolKind::Flat, diameter: 6.0, depth: 8.0, ..Op::new(OpKind::Drill) };
        let p = plan(&op, &g);
        assert!(p.note.is_none() && p.holes.is_empty() && p.paths3.len() == 1, "{:?}", p.note);
        let out = |q: &[f64; 3]| (q[0] - 30.0).hypot(q[1] - 20.0);
        let path = &p.paths3[0];
        assert!(path.iter().all(|q| out(q) <= 2.0 + 1e-9 && q[2] <= 1e-9 && q[2] >= -8.0 - 1e-9));
        // down a spiral, never straight down, then once right round at depth
        assert!(path.windows(2).all(|w| w[1][2] <= w[0][2] + 1e-12 && (w[1][2] == w[0][2] || (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) > 0.1)));
        assert!(path.iter().filter(|q| (q[2] + 8.0).abs() < 1e-9 && (out(q) - 2.0).abs() < 1e-9).count() >= 33);
        // made bigger than drawn: out in steps to 12 mm, with nothing left standing in the middle
        let big = plan(&Op { hole_dia: 30.0, ..op.clone() }, &g);
        let reach = big.paths3[0].iter().map(out).fold(0.0, f64::max);
        assert!((reach - 12.0).abs() < 1e-9, "{reach}");
        let mut rounds: Vec<i64> = big.paths3[0].iter().filter(|q| (q[2] + 8.0).abs() < 1e-9).map(|q| (out(q) * 100.0).round() as i64).collect();
        rounds.sort();
        rounds.dedup();
        assert!(rounds.windows(2).all(|w| w[1] - w[0] <= 300 + 1) && rounds[1] <= 270 + 1, "{rounds:?}");
        // a tool as big as the hole cannot
        assert!(plan(&Op { diameter: 10.0, ..op.clone() }, &g).note.is_some());
        // ---- an M10 x 1.5 thread, 9 deep, with a 6 mm thread mill
        let thread = Op { cycle: HoleCycle::ThreadMill, tool_kind: ToolKind::ThreadMill, diameter: 6.0, depth: 9.0, pitch: 1.5, ..Op::new(OpKind::Drill) };
        let t = plan(&thread, &g);
        assert!(t.note.is_none() && t.paths3.len() == 1, "{:?}", t.note);
        let path = &t.paths3[0];
        // down the middle, out to the wall, then round and up a pitch a turn to the top
        assert!(out(&path[1]) < 1e-9 && (path[1][2] + 9.0).abs() < 1e-9 && (out(&path[2]) - 2.0).abs() < 1e-9);
        let helix: Vec<&[f64; 3]> = path.iter().skip(2).filter(|q| (out(q) - 2.0).abs() < 1e-9).collect();
        assert!(helix.windows(2).all(|w| w[1][2] >= w[0][2]) && helix.last().unwrap()[2].abs() < 1e-9);
        assert!((helix[48][2] - helix[0][2] - 1.5).abs() < 1e-9 && helix.len() == 6 * 48 + 1, "{}", helix.len());
        // which way round: the angle about the hole's middle grows, so counter-clockwise, which climb mills inside a hole
        let angle = |q: &[f64; 3]| (q[1] - 20.0).atan2(q[0] - 30.0);
        let turns = |h: &[&[f64; 3]]| h.windows(2).map(|w| { let d = angle(w[1]) - angle(w[0]); (d + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI }).sum::<f64>() / std::f64::consts::TAU;
        assert!((turns(&helix) - 6.0).abs() < 1e-6, "{}", turns(&helix));
        // ---- a left-hand thread: still counter-clockwise, to climb mill, so it is cut downwards from the top
        let left = plan(&Op { thread_left: true, ..thread.clone() }, &g);
        let path = &left.paths3[0];
        assert!(out(&path[1]) < 1e-9 && path[1][2].abs() < 1e-9, "{:?}", path[1]);
        let helix: Vec<&[f64; 3]> = path.iter().skip(2).filter(|q| (out(q) - 2.0).abs() < 1e-9).collect();
        assert!(helix.windows(2).all(|w| w[1][2] <= w[0][2]) && (helix.last().unwrap()[2] + 9.0).abs() < 1e-9 && helix[0][2].abs() < 1e-9);
        assert!((turns(&helix) - 6.0).abs() < 1e-6 && (helix[0][2] - helix[48][2] - 1.5).abs() < 1e-9);
        // back to the middle at the bottom, then straight up out of the hole
        let n = path.len();
        assert!(out(&path[n - 2]) < 1e-9 && (path[n - 2][2] + 9.0).abs() < 1e-9 && out(&path[n - 1]) < 1e-9 && path[n - 1][2].abs() < 1e-9);
        // ---- on and off round half circles: the tool never leaves the hole, and meets the thread going its own way
        let arcs = plan(&Op { thread_arc: true, ..thread.clone() }, &g);
        let path = &arcs.paths3[0];
        assert!(path.iter().all(|q| out(q) <= 2.0 + 1e-9));
        let first = path.iter().position(|q| (out(q) - 2.0).abs() < 1e-9).unwrap();
        // 16 steps of half circle before it, from the middle: each a millimetre across at most, none straight at the wall
        assert!(first == 17 && out(&path[1]) < 1e-9, "{first}");
        let heading = |a: &[f64; 3], b: &[f64; 3]| (b[1] - a[1]).atan2(b[0] - a[0]);
        let bend = (heading(&path[first], &path[first + 1]) - heading(&path[first - 1], &path[first])).abs();
        assert!(bend < 0.25, "{bend}");
        // the same thread is cut: six turns, a pitch a turn
        let helix: Vec<&[f64; 3]> = path.iter().skip(first).filter(|q| (out(q) - 2.0).abs() < 1e-9 ).collect();
        assert!((turns(&helix[..helix.len().min(6 * 48 + 1)]) - 6.0).abs() < 1e-6);
        // ---- an outside thread, M10 x 1.5 on a boss: the teeth go in to the minor diameter, clockwise, down from the top
        let boss = plan(&Op { thread_out: true, ..thread.clone() }, &g);
        let path = &boss.paths3[0];
        let round = (10.0 - 1.2269 * 1.5) / 2.0 + 3.0;
        // it comes down outside the boss, never over it
        assert!(path.iter().all(|q| out(q) >= round - 1e-9), "{:?}", path.iter().map(out).fold(f64::MAX, f64::min));
        assert!(out(&path[0]) > round + 3.0 && out(&path[1]) > round + 3.0 && path[1][2].abs() < 1e-9);
        let helix: Vec<&[f64; 3]> = path.iter().filter(|q| (out(q) - round).abs() < 1e-9).collect();
        assert!(helix.windows(2).all(|w| w[1][2] <= w[0][2]) && (helix.last().unwrap()[2] + 9.0).abs() < 1e-9);
        assert!((turns(&helix) + 6.0).abs() < 1e-6, "{}", turns(&helix));
        // a left-hand one is cut clockwise too, but upwards
        let boss_left = plan(&Op { thread_out: true, thread_left: true, thread_arc: true, ..thread.clone() }, &g);
        let helix: Vec<&[f64; 3]> = boss_left.paths3[0].iter().filter(|q| (out(q) - round).abs() < 1e-9).collect();
        assert!(helix.windows(2).all(|w| w[1][2] >= w[0][2]) && turns(&helix) < -5.9);
        assert!(boss_left.paths3[0].iter().all(|q| out(q) >= round - 1e-9));
        // and the program for it runs clean
        let mut j = Job { geometry: g.clone(), ..Default::default() };
        j.ops = vec![Op { thread_out: true, thread_arc: true, ..thread.clone() }];
        let posted = post(&j);
        check(&posted.text);
        for o in [op, thread] {
            let posted = post(&Job { geometry: g.clone(), ops: vec![o], ..Default::default() });
            assert!(posted.notes.is_empty() && !posted.text.contains("G81") && !posted.text.contains("G83"), "{:?}", posted.notes);
            check(&posted.text);
        }
    }

    #[test]
    fn dog_bones_reach_into_sharp_inside_corners() {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]], closed: true });
        let corners = [[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]];
        let nearest = |p: &Plan, c: [f64; 2]| p.paths.iter().flat_map(|q| q.pts.iter()).map(|q| (q[0] - c[0]).hypot(q[1] - c[1])).fold(f64::MAX, f64::min);
        for kind in [OpKind::Pocket, OpKind::Contour] {
            // a 6 mm tool inside a square-cornered opening: its middle gets no nearer a corner than 4.24 mm
            let op = Op { chains: vec![0], side: Side::Inside, ..Op::new(kind) };
            let plain = plan(&op, &g);
            assert!(plain.note.is_none(), "{:?}", plain.note);
            for c in corners {
                assert!((nearest(&plain, c) - 3.0 * 2f64.sqrt()).abs() < 0.05, "{kind:?} {}", nearest(&plain, c));
            }
            // with dog-bones it steps in until its edge is on the corner's point: its middle 3 mm from it
            let bones = plan(&Op { dogbone: true, ..op.clone() }, &g);
            assert!(bones.warnings.is_empty(), "{:?}", bones.warnings);
            for c in corners {
                assert!((nearest(&bones, c) - 3.0).abs() < 0.02, "{kind:?} {}", nearest(&bones, c));
            }
            // in and back out: three points more a corner, and nothing else moved
            let count = |p: &Plan| p.paths.iter().map(|q| q.pts.len()).sum::<usize>();
            assert_eq!(count(&bones), count(&plain) + 12);
        }
        // round the outside of the same shape there is no inside corner: nothing is added
        let out = Op { chains: vec![0], side: Side::Outside, ..Op::new(OpKind::Contour) };
        assert_eq!(plan(&Op { dogbone: true, ..out.clone() }, &g).paths, plan(&out, &g).paths);
        // left to the control's compensation, the control would not follow them
        let by_control = plan(&Op { dogbone: true, comp: CutComp::Wear, chains: vec![0], side: Side::Inside, ..Op::new(OpKind::Contour) }, &g);
        assert!(by_control.warnings.iter().any(|w| w.contains("Dog-bone corners need")), "{:?}", by_control.warnings);
        // and the program with them runs clean
        let j = Job { geometry: g, ops: vec![Op { chains: vec![0], dogbone: true, ..Op::new(OpKind::Pocket) }], ..Default::default() };
        check(&post(&j).text);
    }

    #[test]
    fn tabs_hold_the_part_and_toolpaths_repeat() {
        let g = plate();
        // ---- the plate cut out 6 deep in two passes, held by four tabs 6 wide and 1.5 high
        let op = Op { chains: vec![0], side: Side::Outside, depth: 6.0, step_down: 3.0, tabs: 4, ..Op::new(OpKind::Contour) };
        let p = plan(&op, &g);
        assert!(p.note.is_none() && p.paths.is_empty() && p.paths3.len() == 2, "{:?}", p.note);
        // the first pass, above the tabs, goes straight round; the second lifts to 4.5 down over each of them
        assert!(p.paths3[0].iter().all(|q| (q[2] + 3.0).abs() < 1e-9));
        let low = &p.paths3[1];
        assert!(low.iter().all(|q| (q[2] + 6.0).abs() < 1e-9 || (q[2] + 4.5).abs() < 1e-9));
        // four stretches up on the tabs, each 6 mm and the tool's width long, and the lifts straight up and down
        let up: f64 = low.windows(2).filter(|w| (w[0][2] + 4.5).abs() < 1e-9 && (w[1][2] + 4.5).abs() < 1e-9).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
        assert!((up - 4.0 * 12.0).abs() < 0.5, "{up}");
        let lifts = low.windows(2).filter(|w| (w[0][2] - w[1][2]).abs() > 1e-9).collect::<Vec<_>>();
        assert!(lifts.len() == 8 && lifts.iter().all(|w| (w[0][0] - w[1][0]).abs() < 1e-9 && (w[0][1] - w[1][1]).abs() < 1e-9), "{}", lifts.len());
        check(&post(&Job { geometry: g.clone(), ops: vec![op.clone()], ..Default::default() }).text);
        // with no tabs it is the ordinary contour
        assert!(plan(&Op { tabs: 0, ..op.clone() }, &g).paths3.is_empty());
        // ---- a chamfer with a 60 degree cutter goes deeper for the same width than a 90 degree one
        let v = |chamfer_angle: f64| plan(&Op { chains: vec![0], side: Side::Outside, chamfer: 1.0, chamfer_angle, ..Op::new(OpKind::Contour) }, &g).depths[0];
        assert!((v(90.0) - 1.5).abs() < 1e-9 && (v(60.0) - 1.5 / 30f64.to_radians().tan()).abs() < 1e-9);
        // ---- the hole drilled three across and two up, 20 and 15 apart: six holes
        let drill = Op { rep_x: 3, rep_y: 2, rep_dx: 20.0, rep_dy: 15.0, ..Op::new(OpKind::Drill) };
        let d = plan(&drill, &g);
        let mut at: Vec<(i64, i64)> = d.holes.iter().map(|h| (h[0].round() as i64, h[1].round() as i64)).collect();
        at.sort();
        assert_eq!(at, vec![(30, 20), (30, 35), (50, 20), (50, 35), (70, 20), (70, 35)]);
        // ---- and round a point: four times about X50 Y50, a quarter turn apart
        let round = plan(&Op { rep_round: 4, rep_cx: 50.0, rep_cy: 50.0, ..Op::new(OpKind::Drill) }, &g);
        let mut at: Vec<(i64, i64)> = round.holes.iter().map(|h| (h[0].round() as i64, h[1].round() as i64)).collect();
        at.sort();
        assert_eq!(at, vec![(20, 70), (30, 20), (70, 80), (80, 30)]);
        // a contour repeated keeps its paths, depths and lead arcs in step
        let twice = plan(&Op { chains: vec![0], side: Side::Outside, lead: 3.0, rep_x: 2, rep_dx: 100.0, ..Op::new(OpKind::Contour) }, &g);
        assert!(twice.paths.len() == 2 && twice.leads.len() == 2 && twice.leads[1].is_some());
        assert!((twice.paths[1].pts[0][0] - twice.paths[0].pts[0][0] - 100.0).abs() < 1e-9 && (twice.leads[1].unwrap().from[0] - twice.leads[0].unwrap().from[0] - 100.0).abs() < 1e-9);
        check(&post(&Job { geometry: g.clone(), ops: vec![drill], ..Default::default() }).text);
        // a 3D toolpath is not repeated: there is only the one model
        let block = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        assert_eq!(plan(&Op { rep_x: 2, step_over: 0.5, ..Op::new(OpKind::Surface) }, &block).paths3.len(), plan(&Op { step_over: 0.5, ..Op::new(OpKind::Surface) }, &block).paths3.len());
    }

    #[test]
    fn the_post_can_be_edited() {
        use output::{NumberStyle, PostEdit};
        let g = plate();
        let ops = vec![Op { chains: vec![1], side: Side::Inside, depth: 2.0, step_down: 2.0, ..Op::new(OpKind::Contour) }, Op { tool: 2, ..Op::new(OpKind::Drill) }];
        let mut job = Job { geometry: g, ops, ..Default::default() };
        let plain = post(&job).text;
        // left alone, the edit changes nothing
        assert_eq!(PostEdit::default().apply(&plain), plain);
        assert!(plain.contains("T1 M6\n") && plain.contains(" M8") && plain.contains("M30\n") && plain.lines().any(|l| l.starts_with("G3 ") && l.contains(" I")));
        // ---- a start and an end of the user's own, a tool change written their way, other codes
        job.post_edit = PostEdit {
            start: "G17 G40 G49 G80\nG54".into(),
            end: "G53 G0 Y0.\n".into(),
            tool_change: "M5\nT{t}\nM6\nG4 P1.".into(),
            coolant_on: "M7".into(),
            coolant_off: String::new(),
            end_code: "M2".into(),
            ..Default::default()
        };
        let text = post(&job).text;
        let lines: Vec<&str> = text.lines().collect();
        // the start block before the first line of program proper, the end block just before the end
        let first = lines.iter().position(|l| !l.starts_with('%') && !l.starts_with('O') && !l.starts_with('(')).unwrap();
        assert_eq!(&lines[first..first + 2], &["G17 G40 G49 G80", "G54"]);
        let end = lines.iter().position(|l| *l == "M2").unwrap();
        assert!(lines[end - 1] == "G53 G0 Y0." && !text.contains("M30"));
        assert!(text.contains("M5\nT1\nM6\nG4 P1.\n") && text.contains("M5\nT2\nM6\nG4 P1.\n") && !text.contains("T1 M6"));
        assert!(text.contains(" M7") && !text.contains("M8") && !text.contains("M9"));
        check(&text);
        // ---- how it is written: numbers, codes, spaces, comments, line numbers
        job.post_edit = PostEdit { decimals: 3, number: NumberStyle::Zero, two_digit: true, semicolons: true, n_start: 100, n_step: 5, ..Default::default() };
        job.post.line_numbers = true;
        let text = post(&job).text;
        assert!(text.contains("G00 ") && text.contains("G01 ") && text.contains("M03") && text.contains("Z-2.0") && !text.contains("Z-2. ") && !text.contains("G0 "), "{text}");
        // (codes that are not single figures are left as they are: G43, G54, G81)
        assert!(text.contains("G43 H") && text.contains("G83 "));
        assert!(text.lines().any(|l| l.contains("; ")) && !text.lines().any(|l| l.contains('(') && !l.starts_with('O')), "{text}");
        let numbered: Vec<&str> = text.lines().filter(|l| l.starts_with('N')).collect();
        assert!(numbered[0].starts_with("N100 ") && numbered[1].starts_with("N105 "), "{:?}", &numbered[..2]);
        check(&text);
        assert_eq!((job.post_edit.number(2.0), job.post_edit.number(-0.12345), PostEdit { number: NumberStyle::Bare, ..Default::default() }.number(2.0), PostEdit::default().number(2.5)), ("2.0".into(), "-0.123".into(), "2".into(), "2.5".into()));
        // with no spaces it still reads the same
        job.post.line_numbers = false;
        job.post_edit = PostEdit { no_spaces: true, ..Default::default() };
        let tight = post(&job).text;
        assert!(tight.lines().any(|l| l.starts_with("G1X") || l.starts_with("G1Z")) && !tight.lines().any(|l| !l.starts_with('(') && !l.starts_with('O') && l.split('(').next().unwrap().trim().contains(' ')));
        let (a, b) = (check(&plain), check(&tight));
        assert!(a.segments.len() == b.segments.len() && a.segments.iter().zip(&b.segments).all(|(p, q)| (0..3).all(|k| (p.to[k] - q.to[k]).abs() < 1e-6)));
        // ---- arcs by their radius: the same moves, with R where I and J were
        job.post_edit = PostEdit { arcs_as_r: true, ..Default::default() };
        let round = post(&job).text;
        assert!(round.lines().any(|l| l.starts_with("G3 ") && l.contains(" R")) && !round.lines().any(|l| l.starts_with("G3 ") && l.contains(" I")), "{round}");
        let c = check(&round);
        let cut_length = |a: &crate::gcode::Analysis| a.segments.iter().filter(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).map(|s| (0..3).map(|k| (s.to[k] - s.from[k]).powi(2)).sum::<f64>().sqrt()).sum::<f64>();
        assert!((cut_length(&a) - cut_length(&c)).abs() < 0.05, "{} {}", cut_length(&a), cut_length(&c));
        // ---- and anything else by find and replace
        job.post_edit = PostEdit { replace: vec![("G91 G28 Z0.".into(), "G53 G0 Z0. ( HOME )".into()), (String::new(), "ignored".into())], ..Default::default() };
        let text = post(&job).text;
        assert!(text.contains("G53 G0 Z0. ( HOME )") && !text.contains("G91 G28 Z0.") && !text.contains("ignored"));
        // a post kept in a job file comes back as it was, and a job saved before posts could be edited still opens
        job.post_edit = PostEdit { start: "G54".into(), replace: vec![("A".into(), "B".into())], ..Default::default() };
        let back: Job = serde_json::from_str(&serde_json::to_string(&job).unwrap()).unwrap();
        assert_eq!(back.post_edit, job.post_edit);
        let mut old = serde_json::to_value(&job).unwrap();
        old.as_object_mut().unwrap().remove("post_edit");
        assert_eq!(serde_json::from_value::<Job>(old).unwrap().post_edit, PostEdit::default());
    }

    #[test]
    fn a_part_can_be_drawn_from_nothing() {
        // a job with no drawing at all: a plate 80 x 50 with rounded corners, a pocket, a slot, four holes
        let mut job = Job::default();
        job.place();
        let mut made = (0, 0, 0);
        job.draw(|g| {
            made.0 = g.add_rect([0.0, 0.0], [80.0, 50.0], 5.0);
            made.1 = g.add_rect([20.0, 15.0], [40.0, 20.0], 0.0);
            made.2 = g.add_slot([10.0, 40.0], [30.0, 40.0], 6.0);
            g.add_bolt_circle([40.0, 25.0], 60.0, 4, 5.0, 45.0);
            g.add_point([40.0, 25.0]);
        });
        assert_eq!(made, (0, 1, 2));
        let g = &job.geometry;
        assert!(g.chains.len() == 7 && g.holes.len() == 5 && g.chains.iter().all(|c| c.closed));
        // the plate is the size asked, its corners rounded: no point in the square corner, and all within 5 microns of the true shape
        let (lo, size) = g.chain_box(0).unwrap();
        assert!(lo[0].abs() < 1e-9 && lo[1].abs() < 1e-9 && (size[0] - 80.0).abs() < 1e-9 && (size[1] - 50.0).abs() < 1e-9);
        assert!(g.chains[0].pts.iter().all(|q| (q[0] - 0.0).hypot(q[1] - 0.0) > 2.0) && (g.chains[0].area().abs() - (80.0 * 50.0 - (4.0 - std::f64::consts::PI) * 25.0)).abs() < 0.5);
        // the slot is 26 long over its round ends and 6 wide; the holes are on their circle
        let (_, slot) = g.chain_box(2).unwrap();
        assert!((slot[0] - 26.0).abs() < 1e-6 && (slot[1] - 6.0).abs() < 1e-6);
        assert!(g.holes.iter().take(4).all(|h| ((h.at[0] - 40.0).hypot(h.at[1] - 25.0) - 30.0).abs() < 1e-9 && h.diameter == 5.0 && h.chain.is_some()) && g.holes[4].diameter == 0.0);
        // it can be cut like any imported drawing
        job.ops = vec![Op { chains: vec![1], ..Op::new(OpKind::Pocket) }, Op { chains: vec![2], side: Side::Inside, tool: 2, diameter: 4.0, ..Op::new(OpKind::Contour) }, Op { tool: 3, ..Op::new(OpKind::Drill) }, Op { chains: vec![0], side: Side::Outside, ..Op::new(OpKind::Contour) }];
        let posted = post(&job);
        assert!(posted.notes.is_empty() && posted.summary.iter().all(|s| s.is_some()), "{:?}", posted.notes);
        check(&posted.text);
        // ---- changing it: the slot moved 5 up, turned, mirrored, scaled
        job.draw(|g| g.transform_chain(2, |q| [q[0], q[1] + 5.0], 1.0, false));
        assert!((job.geometry.chain_box(2).unwrap().0[1] - 42.0).abs() < 1e-6);
        let before = job.geometry.chains[1].area();
        job.draw(|g| g.transform_chain(1, |q| [80.0 - q[0], q[1]], 1.0, true));
        // (mirrored, it still goes the same way round, and is the same size)
        assert!((job.geometry.chains[1].area() - before).abs() < 1e-6);
        // a hole moved and scaled takes its drilling point and size with it
        let h = job.geometry.holes[0].chain.unwrap();
        job.draw(|g| g.transform_chain(h, |q| [q[0] * 2.0, q[1] * 2.0], 2.0, false));
        assert!(job.geometry.holes[0].diameter == 10.0 && (job.geometry.chain_box(h).unwrap().1[0] - 10.0).abs() < 1e-6);
        // ---- an outline 2 mm bigger all round, as a new one
        let mut grown = Vec::new();
        job.draw(|g| grown = g.offset_chain(1, 2.0));
        assert_eq!(grown.len(), 1);
        let size = job.geometry.chain_box(grown[0]).unwrap().1;
        assert!((size[0] - 44.0).abs() < 0.1 && (size[1] - 24.0).abs() < 0.1, "{size:?}");
        // ---- taken away: the toolpaths that were given it lose it, the rest follow their outlines to their new numbers
        job.erase_chain(1);
        assert_eq!((job.ops[0].chains.clone(), job.ops[1].chains.clone(), job.ops[3].chains.clone()), (vec![], vec![1], vec![0]));
        assert!(job.geometry.holes.iter().filter_map(|h| h.chain).all(|c| c < job.geometry.chains.len()) && job.geometry.holes.len() == 5);
        // a hole's outline taken away takes the hole with it
        let h = job.geometry.holes[0].chain.unwrap();
        job.erase_chain(h);
        assert_eq!(job.geometry.holes.len(), 4);
        // ---- a place on the placed part and the same place on the drawing as drawn: there and back,
        // however the part has been turned and wherever its origin was put
        for (turn, origin) in [(0.0, OriginXY::AsDrawn), (90.0, OriginXY::PartCentre), (37.0, OriginXY::StockCorner)] {
            job.placement.turn = turn;
            job.placement.origin = origin;
            job.place();
            let drawn = job.source.as_ref().unwrap().chains[0].pts[3];
            let placed = job.geometry.chains[0].pts[3];
            let (there, back) = (job.to_placed(drawn), job.to_drawn(placed));
            assert!((there[0] - placed[0]).abs() < 1e-9 && (there[1] - placed[1]).abs() < 1e-9 && (back[0] - drawn[0]).abs() < 1e-9 && (back[1] - drawn[1]).abs() < 1e-9, "{turn}: {there:?} {placed:?}");
        }
        // the drawing as drawn is what is kept, so a job file brings it all back
        let back: Job = serde_json::from_str(&serde_json::to_string(&job).unwrap()).unwrap();
        assert_eq!(back.geometry.chains.len(), job.geometry.chains.len());
    }

    #[test]
    fn a_contour_can_leave_the_radius_to_the_control() {
        let g = plate();
        let base = Op { chains: vec![0], side: Side::Outside, depth: 4.0, step_down: 2.0, tool: 3, ..Op::new(OpKind::Contour) };
        let usual = plan(&base, &g);
        // ---- by the control: the path is the plate's own outline, begun in the middle of a long side
        let op = Op { comp: CutComp::Control, ..base.clone() };
        let p = plan(&op, &g);
        assert!(p.note.is_none() && p.warnings.is_empty() && p.paths.len() == 1 && p.comp_leads.len() == 1, "{:?} {:?}", p.note, p.warnings);
        assert!(p.paths[0].pts.iter().all(|q| ((q[0] - q[0].clamp(0.0, 60.0)).hypot(q[1] - q[1].clamp(0.0, 40.0))) < 0.08 && q[0] > -0.08 && q[0] < 60.08 && q[1] > -0.08 && q[1] < 40.08));
        let (start, (from, to)) = (p.paths[0].pts[0], p.comp_leads[0].unwrap());
        assert!((start[0] - 30.0).abs() < 0.1 && ((start[1] - 0.0).abs() < 0.1 || (start[1] - 40.0).abs() < 0.1), "{start:?}");
        // on from 6 mm off the part and 6 mm back along it, off 6 mm ahead: a tool's width of room
        let off = |q: [f64; 2]| (q[0] - q[0].clamp(0.0, 60.0)).hypot(q[1] - q[1].clamp(0.0, 40.0));
        assert!((off(from) - 6.0).abs() < 0.1 && (off(to) - 6.0).abs() < 0.1 && ((from[0] - to[0]).abs() - 12.0).abs() < 0.1, "{from:?} {to:?}");
        // clockwise round the outside: the tool, to the left, is off the part
        assert!(Chain { pts: p.paths[0].pts.clone(), closed: true }.area() < 0.0);
        let posted = post(&Job { geometry: g.clone(), ops: vec![op.clone()], ..Default::default() });
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let text = &posted.text;
        // compensation on with the tool's own offset number on the move in, off on the move away, once a depth
        let on: Vec<&str> = text.lines().filter(|l| l.starts_with("G41 D3 G1 X")).collect();
        let off_lines: Vec<&str> = text.lines().filter(|l| l.starts_with("G40 G1 X")).collect();
        assert!(on.len() == 2 && off_lines.len() == 2 && !text.contains("G42"), "{text}");
        let a = check(text);
        assert!(a.diagnostics.is_empty(), "{:?}", a.diagnostics.iter().take(4).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // it goes down clear of the part, before the compensation comes on
        let lines: Vec<&str> = text.lines().collect();
        for (k, l) in lines.iter().enumerate().filter(|(_, l)| l.starts_with("G41")) {
            assert!(lines[k - 1].starts_with("G1 Z"), "{} / {l}", lines[k - 1]);
        }
        // ---- wear only: the path is the middle of the tool as usual, with the control's compensation on for a correction
        let wear = Op { comp: CutComp::Wear, ..base.clone() };
        let w = plan(&wear, &g);
        let length = |p: &Plan| Chain { pts: p.paths[0].pts.clone(), closed: true }.area().abs();
        assert!((length(&w) - length(&usual)).abs() < 1.0 && length(&w) > length(&p) + 300.0 && w.comp_leads[0].is_some());
        assert!(post(&Job { geometry: g.clone(), ops: vec![wear], ..Default::default() }).text.contains("G41 D3 G1 X"));
        // inside a pocket it is the same code, the other way round
        let inside = plan(&Op { chains: vec![1], side: Side::Inside, comp: CutComp::Control, lead: 2.0, diameter: 4.0, ..base.clone() }, &g);
        assert!(inside.note.is_none() && inside.comp_leads[0].is_some() && inside.leads.iter().all(|l| l.is_none()) && Chain { pts: inside.paths[0].pts.clone(), closed: true }.area() > 0.0);
        // in the program as usual there is none of it, and Grbl is told it has none
        assert!(!post(&Job { geometry: g.clone(), ops: vec![base.clone()], ..Default::default() }).text.contains("G41"));
        let mut grbl = Job { geometry: g.clone(), ops: vec![op.clone()], ..Default::default() };
        grbl.post = output::PostConfig::preset(output::Control::Grbl);
        assert!(post(&grbl).notes.iter().any(|n| n.contains("Grbl")));
        // tabs are cut in the program's own compensation, and say so
        let tabbed = plan(&Op { tabs: 3, ..op.clone() }, &g);
        assert!(tabbed.comp_leads.is_empty() && tabbed.warnings.iter().any(|w| w.contains("Tabs")) && !tabbed.paths3.is_empty());
        // repeated, each copy has its own way on and off
        let twice = plan(&Op { rep_x: 2, rep_dx: 100.0, ..op.clone() }, &g);
        assert!(twice.comp_leads.len() == 2 && (twice.comp_leads[1].unwrap().0[0] - from[0] - 100.0).abs() < 1e-9);
    }

    #[test]
    fn feeds_follow_what_each_move_cuts() {
        let mut g = plate();
        g.stock_xy = None;
        // a pocket in rings (the first a full-width slot, the rest half a tool wide), then the same pocket again: all air
        let pocket = Op { chains: vec![0], depth: 3.0, step_down: 3.0, feed: 400.0, ..Op::new(OpKind::Pocket) };
        let again = Op { tool: 2, name: "Again".into(), ..pocket.clone() };
        let mut job = Job { geometry: g, ops: vec![pocket, again], ..Default::default() };
        job.stock.thickness = 10.0;
        job.place();
        let plain = post(&job);
        assert!(plain.notes.is_empty(), "{:?}", plain.notes);
        job.feed_opt.on = true;
        let fast = post(&job);
        assert!(fast.notes.is_empty(), "{:?}", fast.notes);
        // the same moves in the same order: only feeds differ
        let (a, b) = (check(&plain.text), check(&fast.text));
        assert!(a.segments.len() == b.segments.len() && a.segments.iter().zip(&b.segments).all(|(p, q)| p.kind == q.kind && (0..3).all(|k| (p.to[k] - q.to[k]).abs() < 1e-9)));
        assert_eq!(plain.text.lines().count(), fast.text.lines().count());
        for (p, q) in plain.text.lines().zip(fast.text.lines()) {
            let strip = |l: &str| l.split(' ').filter(|w| !(w.starts_with('F') && w[1..].parse::<f64>().is_ok())).collect::<Vec<_>>().join(" ");
            assert_eq!(strip(p), strip(q));
        }
        // plunges keep the plunge feed
        assert!(fast.text.lines().filter(|l| l.starts_with("G1 Z")).all(|l| l.ends_with("F120.")), "{}", fast.text);
        // the feed in force on each cutting move across, by tool
        let feed_of = |text: &str| {
            let (mut f, mut tool) = (0.0, 0u32);
            let mut seen: Vec<(u32, f64)> = Vec::new();
            for l in text.lines() {
                if let Some(t) = l.strip_prefix('T').and_then(|r| r.strip_suffix(" M6")) {
                    tool = t.parse().unwrap();
                }
                if let Some(v) = l.split(' ').find_map(|w| w.strip_prefix('F').and_then(|v| v.parse::<f64>().ok())) {
                    f = v;
                }
                if (l.starts_with("G1 X") || l.starts_with("G1 Y") || l.starts_with("G2 ") || l.starts_with("G3 ")) && !l.contains('Z') {
                    seen.push((tool, f));
                }
            }
            seen
        };
        let (before, after) = (feed_of(&plain.text), feed_of(&fast.text));
        assert!(before.iter().all(|c| c.1 == 400.0));
        // the second time round there is nothing left to cut: flat out, twice the feed asked for
        assert!(after.iter().filter(|c| c.0 == 2).all(|c| c.1 == 800.0), "{:?}", after.iter().filter(|c| c.0 == 2).map(|c| c.1).fold(f64::MAX, f64::min));
        // the first time, the heaviest cuts are at the feed asked for or below, never under half; lighter ones faster
        let first: Vec<f64> = after.iter().filter(|c| c.0 == 1).map(|c| c.1).collect();
        let (least, most) = (first.iter().copied().fold(f64::MAX, f64::min), first.iter().copied().fold(0.0, f64::max));
        assert!(least >= 200.0 && least <= 400.0 && most > 400.0 && most <= 800.0, "{least} {most}");
        // it says how much time that saves
        let (_, gain) = feeds::optimise(&plain.text, &job).unwrap();
        assert!(gain.after < 0.8 * gain.before && gain.changed > 5, "{gain:?}");
        // (and that is what the programs themselves take: before 2026-12-17 only the way across was counted)
        let fed = |text: &str| crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 }).segments.iter().filter(|s| s.kind != crate::gcode::interp::MoveKind::Rapid).map(|s| s.time).sum::<f64>();
        let (was, is) = (fed(&plain.text), fed(&fast.text));
        assert!((gain.before - was).abs() < 0.01 * was && (gain.after - is).abs() < 0.01 * is, "{gain:?} against {was} and {is}");
        // the limits are the user's: no faster than a quarter more
        job.feed_opt.fastest = 1.25;
        assert!(feed_of(&post(&job).text).iter().all(|c| c.1 <= 500.0));
        // a program that turns the part is left alone, and says why
        let mut round = Job { geometry: mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap()), ..Default::default() };
        round.place();
        round.rotary = RotaryAxes::Four;
        round.ops = vec![Op::new(OpKind::Rotary)];
        let usual = post(&round).text;
        round.feed_opt.on = true;
        let p = post(&round);
        assert!(p.text == usual && p.notes.iter().any(|n| n.contains("not optimised")));
    }

    #[test]
    fn outlines_can_be_filleted_trimmed_and_joined() {
        let mut g = Geometry::default();
        // ---- every corner of a 40 x 20 rectangle rounded to 4 mm
        let k = g.add_rect([0.0, 0.0], [40.0, 20.0], 0.0);
        assert_eq!(g.fillet_chain(k, 4.0, false, None), (4, 0));
        let area = g.chains[k].area().abs();
        // (the rounds are drawn as short lines just inside the true curve)
        assert!((area - (800.0 - (4.0 - std::f64::consts::PI) * 16.0)).abs() < 0.15, "{area}");
        // no point left in a square corner, and every point of the rounds 4 mm from its centre
        assert!(g.chains[k].pts.iter().all(|q| !(q[0] < 1.0 && q[1] < 1.0)));
        assert!(g.chains[k].pts.iter().filter(|q| q[0] < 4.0 - 1e-9 && q[1] < 4.0 - 1e-9).all(|q| ((q[0] - 4.0).hypot(q[1] - 4.0) - 4.0).abs() < 1e-9));
        // the rounds are curves, not corners: asking again finds none to do
        assert_eq!(g.fillet_chain(k, 1.0, false, None), (0, 0));
        // a radius the sides have no room for is refused corner by corner
        let small = g.add_rect([50.0, 0.0], [6.0, 30.0], 0.0);
        assert_eq!(g.fillet_chain(small, 4.0, false, None), (0, 4));
        // one corner only, by the place nearest it; and a chamfer cuts it off straight
        let (chain, corner) = g.nearest_corner([56.5, 30.5]).unwrap();
        assert_eq!(chain, small);
        assert_eq!(g.fillet_chain(small, 2.0, true, Some(corner)), (1, 0));
        assert!(g.chains[small].pts.len() == 5 && (g.chains[small].area().abs() - (180.0 - 2.0)).abs() < 1e-9);
        // ---- trimming: two lines crossing a third; the middle of it, between them, cut out
        let mut g = Geometry::default();
        let long = g.add_line(vec![[0.0, 0.0], [30.0, 0.0]], false).unwrap();
        g.add_line(vec![[10.0, -5.0], [10.0, 5.0]], false);
        g.add_line(vec![[20.0, -5.0], [20.0, 5.0]], false);
        assert!(g.trim_chain(long, [14.0, 0.3]));
        assert!(g.chains.len() == 4 && g.chains[long].pts == vec![[0.0, 0.0], [10.0, 0.0]] && g.chains[3].pts == vec![[20.0, 0.0], [30.0, 0.0]]);
        // an end cut back to the crossing; and nothing to cut where nothing crosses
        assert!(g.trim_chain(1, [10.0, 4.0]) && g.chains[1].pts == vec![[10.0, -5.0], [10.0, 0.0]]);
        assert!(!g.trim_chain(2, [20.0, 30.0]) || g.chains[2].pts.len() == 2);
        let lone = g.add_line(vec![[100.0, 0.0], [110.0, 0.0]], false).unwrap();
        assert!(!g.trim_chain(lone, [105.0, 0.0]));
        // ---- two overlapping circles: the part of each inside the other trimmed away, the rest joined into one outline
        let mut job = Job::default();
        job.place();
        job.draw(|g| {
            g.add_circle([0.0, 0.0], 20.0);
            g.add_circle([12.0, 0.0], 20.0);
        });
        job.ops = vec![Op { chains: vec![0], ..Op::new(OpKind::Pocket) }, Op { chains: vec![1], side: Side::Outside, ..Op::new(OpKind::Contour) }];
        job.draw(|g| {
            assert!(g.trim_chain(0, [10.0, 0.0]));
            assert!(g.trim_chain(1, [2.0, 0.0]));
        });
        assert!(job.geometry.chains.iter().all(|c| !c.closed) && job.geometry.holes.is_empty());
        assert_eq!(job.join_lines(0.01), 1);
        let g = &job.geometry;
        assert!(g.chains.len() == 1 && g.chains[0].closed);
        // a lens-less figure of eight: two circles less their overlap
        let d = 6.0f64;
        let lens = 2.0 * (100.0 * (d / 10.0).acos() - d * (100.0 - d * d).sqrt());
        assert!((g.chains[0].area().abs() - (2.0 * std::f64::consts::PI * 100.0 - lens)).abs() < 0.3, "{}", g.chains[0].area().abs());
        // the toolpaths that had either circle now have the joined outline, once
        assert_eq!((job.ops[0].chains.clone(), job.ops[1].chains.clone()), (vec![0], vec![0]));
        assert!(plan(&job.ops[0], &job.geometry).note.is_none());
        // lines drawn end to end, in any direction, join into a closed triangle
        let mut g = Geometry::default();
        g.add_line(vec![[0.0, 0.0], [10.0, 0.0]], false);
        g.add_line(vec![[5.0, 8.0], [10.0, 0.0]], false);
        g.add_line(vec![[5.0, 8.0], [0.0, 0.0]], false);
        let map = g.join_lines(0.01);
        assert!(g.chains.len() == 1 && g.chains[0].closed && g.chains[0].pts.len() == 3 && (g.chains[0].area().abs() - 40.0).abs() < 1e-9, "{:?}", g.chains);
        assert_eq!(map, vec![Some(0), Some(0), Some(0)]);
    }

    #[test]
    fn a_table_of_your_own_speeds_and_feeds() {
        use output::{suggest, suggest_with, FeedRule, ToolGroup, MATERIALS};
        let (alu, steel) = (&MATERIALS[0], MATERIALS.iter().find(|m| m.name == "Mild steel").unwrap());
        let op = Op { diameter: 10.0, flutes: 3, ..Op::new(OpKind::Pocket) };
        // with no table, or no line that fits, it is the built-in rule
        let plain = suggest(&op, alu, 12000.0);
        assert_eq!(suggest_with(&op, alu, 12000.0, &[]), (plain.0, plain.1, plain.2, None));
        let rules = vec![
            FeedRule { material: "Aluminium".into(), tool: ToolGroup::EndMill, carbide: true, dia_from: 0.0, dia_to: 0.0, speed: 250.0, chip: 0.05, note: "any size".into() },
            FeedRule { material: "aluminium".into(), tool: ToolGroup::EndMill, carbide: true, dia_from: 8.0, dia_to: 12.0, speed: 377.0, chip: 0.08, note: "the 3-flute roughers".into() },
            FeedRule { material: "Mild steel".into(), tool: ToolGroup::Drill, carbide: true, dia_from: 0.0, dia_to: 0.0, speed: 60.0, chip: 0.12, note: String::new() },
        ];
        // the line for 8 to 12 mm is the narrower fit: 377 m/min on 10 mm is 12 000 rpm, and 0.08 a tooth with three teeth is 2880 mm/min
        let (rpm, feed, plunge, which) = suggest_with(&op, alu, 20000.0, &rules);
        assert_eq!((rpm, feed, which), (12000.0, 2880.0, Some(1)));
        assert!((plunge - 864.0).abs() < 1.0);
        // a 6 mm one falls to the any-size line; the spindle's limit still holds, and the feed follows the speed it can reach
        let small = Op { diameter: 6.0, flutes: 2, ..Op::new(OpKind::Pocket) };
        let (rpm, feed, _, which) = suggest_with(&small, alu, 10000.0, &rules);
        assert_eq!((rpm, feed, which), (10000.0, 1000.0, Some(0)));
        // not for another material, a ball mill, or a high-speed steel cutter: those have no line
        assert_eq!(suggest_with(&op, steel, 12000.0, &rules).3, None);
        assert_eq!(suggest_with(&Op { tool_kind: ToolKind::Ball, ..op.clone() }, alu, 12000.0, &rules).3, None);
        assert_eq!(suggest_with(&Op { carbide: false, ..op.clone() }, alu, 12000.0, &rules).3, None);
        // a bull nose is an end mill for this; a drill is fed by the turn
        assert_eq!(suggest_with(&Op { tool_kind: ToolKind::BullNose, ..op.clone() }, alu, 20000.0, &rules).3, Some(1));
        let drill = Op { diameter: 8.0, ..Op::new(OpKind::Drill) };
        let (rpm, feed, _, which) = suggest_with(&drill, steel, 10000.0, &rules);
        assert_eq!((rpm, feed, which), (2400.0, 290.0, Some(2)));
        // the table is kept as it is written
        assert_eq!(serde_json::from_str::<Vec<FeedRule>>(&serde_json::to_string(&rules).unwrap()).unwrap(), rules);
        assert_eq!(ToolGroup::of(ToolKind::SpotDrill), ToolGroup::Drill);
    }

    #[test]
    fn lettering_is_drawn_in_single_strokes_and_engraved() {
        let mut g = Geometry::default();
        // "AB 12" 6 mm high from X10 Y20: five places of 6 mm each, the last without its gap
        let (made, missing) = g.add_text("Ab 12", [10.0, 20.0], 6.0, 0.0);
        assert!(missing == 0 && made.len() == g.chains.len() && made.len() >= 7);
        let (lo, hi) = bounds_of(g.chains.iter().flat_map(|c| c.pts.iter().copied())).unwrap();
        assert!((lo[0] - 10.0).abs() < 1e-9 && (lo[1] - 20.0).abs() < 1e-9 && (hi[1] - 26.0).abs() < 1e-9 && (hi[0] - 10.0 - text::width("AB 12", 6.0)).abs() < 1.01, "{lo:?} {hi:?}");
        assert_eq!(text::width("AB 12", 6.0), 28.0);
        // small letters are drawn as capitals: the same strokes
        let mut caps = Geometry::default();
        caps.add_text("AB 12", [10.0, 20.0], 6.0, 0.0);
        assert_eq!(caps.chains, g.chains);
        // lines to follow, never outlines: nothing a pocket would pick up by itself, no holes
        assert!(g.chains.iter().all(|c| !c.closed) && g.holes.is_empty());
        // every character on the keys a machinist uses has a letter; one that has none is left as a space, and counted
        assert!("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.,-+/:#()_=!?*%&'\"<>".chars().all(text::known));
        let mut odd = Geometry::default();
        let (lines, missing) = odd.add_text("A~B", [0.0, 0.0], 6.0, 0.0);
        assert!(missing == 1 && !lines.is_empty() && odd.chains.iter().flat_map(|c| c.pts.iter()).any(|q| q[0] > 12.0));
        // twice the height is twice the size; turned a quarter turn it runs up the page
        let mut big = Geometry::default();
        big.add_text("H", [0.0, 0.0], 12.0, 90.0);
        let (lo, hi) = bounds_of(big.chains.iter().flat_map(|c| c.pts.iter().copied())).unwrap();
        assert!((lo[0] + 12.0).abs() < 1e-9 && hi[0].abs() < 1e-9 && lo[1].abs() < 1e-9 && (hi[1] - 8.0).abs() < 1e-9, "{lo:?} {hi:?}");
        // a second line goes below the first
        let mut two = Geometry::default();
        two.add_text("A\nB", [0.0, 0.0], 6.0, 0.0);
        assert!(bounds_of(two.chains.iter().flat_map(|c| c.pts.iter().copied())).unwrap().0[1] < -9.0);
        // ---- engraved: a Contour on the line follows every stroke, 0.2 deep
        let mut job = Job { geometry: g.clone(), ..Default::default() };
        job.place();
        job.ops = vec![Op { chains: made.clone(), side: Side::On, depth: 0.2, step_down: 0.2, tool_kind: ToolKind::Engraver, diameter: 0.5, ..Op::new(OpKind::Contour) }];
        let p = plan(&job.ops[0], &job.geometry);
        assert!(p.note.is_none() && p.paths.len() == made.len(), "{:?}", p.note);
        let posted = post(&job);
        assert!(posted.notes.is_empty() && posted.text.contains("Z-0.2"), "{:?}", posted.notes);
        check(&posted.text);
    }

    #[test]
    fn changes_to_a_job_can_be_undone_and_redone() {
        let mut job = Job { geometry: plate(), ..Default::default() };
        job.place();
        let mut h = History::default();
        // the first look only takes note of how the job is
        assert!(!h.note(&mut job) && !h.can_undo());
        // ---- a toolpath added, then changed, then another: three steps
        job.ops.push(Op::new(OpKind::Pocket));
        assert!(h.note(&mut job));
        job.ops[0].depth = 7.0;
        assert!(h.note(&mut job));
        // looked at again with nothing changed, there is no new step
        assert!(!h.note(&mut job));
        job.ops.push(Op::new(OpKind::Drill));
        job.post_edit.start = "G54".into();
        // (not looked at yet: undo counts it all the same)
        assert!(h.undo(&mut job));
        assert!(job.ops.len() == 1 && job.ops[0].depth == 7.0 && job.post_edit.start.is_empty());
        assert!(h.undo(&mut job));
        assert_eq!(job.ops[0].depth, Op::new(OpKind::Pocket).depth);
        assert!(h.undo(&mut job) && job.ops.is_empty());
        assert!(!h.undo(&mut job) && !h.can_undo());
        // and forward again, all the way
        assert!(h.redo(&mut job) && job.ops.len() == 1);
        assert!(h.redo(&mut job) && job.ops[0].depth == 7.0);
        assert!(h.redo(&mut job) && job.ops.len() == 2 && job.post_edit.start == "G54");
        assert!(!h.redo(&mut job));
        // a new change after going back drops what was ahead
        h.undo(&mut job);
        job.name = "OTHER".into();
        assert!(h.note(&mut job) && !h.can_redo());
        // ---- the drawing: a shape drawn, an outline deleted, the part turned: each comes back
        let outlines = job.geometry.chains.len();
        job.draw(|g| { g.add_rect([5.0, 5.0], [10.0, 10.0], 0.0); });
        h.note(&mut job);
        job.erase_chain(0);
        h.note(&mut job);
        job.placement.turn = 90.0;
        job.place();
        h.note(&mut job);
        let turned = job.geometry.chains[0].pts[0];
        assert!(h.undo(&mut job) && job.placement.turn == 0.0 && job.geometry.chains[0].pts[0] != turned);
        assert!(h.undo(&mut job) && job.geometry.chains.len() == outlines + 1);
        assert!(h.undo(&mut job) && job.geometry.chains.len() == outlines);
        // the program is the one it was
        let before = post(&job).text;
        job.ops[0].depth = 3.0;
        h.note(&mut job);
        assert_ne!(post(&job).text, before);
        h.undo(&mut job);
        assert_eq!(post(&job).text, before);
        // ---- a job from a 3D model keeps its model through undo, without a copy of it in every step
        let mut solid = Job { geometry: mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap()), ..Default::default() };
        solid.place();
        let tris = solid.geometry.model.as_ref().unwrap().tris.len();
        let mut h = History::default();
        h.note(&mut solid);
        solid.ops.push(Op::new(OpKind::Rough));
        h.note(&mut solid);
        solid.placement.up = Up::Bottom;
        solid.place();
        h.note(&mut solid);
        assert!(h.past.iter().all(|j| j.geometry.model.is_none() && j.source.as_ref().is_none_or(|s| s.model.is_none())));
        assert!(h.undo(&mut solid) && solid.placement.up == Up::Top && solid.ops.len() == 1);
        assert!(solid.geometry.model.as_ref().is_some_and(|m| m.tris.len() == tris) && solid.source.as_ref().unwrap().model.is_some());
        assert!(plan(&solid.ops[0], &solid.geometry).note.is_none());
        assert!(h.undo(&mut solid) && solid.ops.is_empty() && solid.geometry.model.is_some());
        // no more than a hundred steps are kept
        let mut h = History::default();
        let mut job = Job::default();
        h.note(&mut job);
        for k in 0..130 {
            job.program = 2000 + k;
            h.note(&mut job);
        }
        assert_eq!(h.past.len(), 100);
    }

    /// A change of the file's units is undone and done again with the model: the model as it came in and as
    /// placed, its outline and the stock are all one size again, and the units chosen a second time resize the
    /// model once. Before 2026-12-19 Undo gave the outline its old size and left the model and the stock at the
    /// new one, and choosing inch again made the model 25.4 times too big a second time.
    #[test]
    fn undoing_the_file_units_gives_the_model_its_size_back() {
        let cube = crate::cam::step::load(include_str!("../../samples/cube.step")).unwrap().mesh;
        let mut j = Job { geometry: mesh::geometry(cube), ..Default::default() };
        j.place();
        // how far across along X: the model as it came in, as placed, its outline, the stock
        let across = |j: &Job| {
            let x = |b: Option<([f64; 3], [f64; 3])>| b.map_or(0.0, |(lo, hi)| hi[0] - lo[0]);
            [x(j.source.as_ref().and_then(|s| s.model.as_ref()).and_then(|m| m.bounds())), x(j.geometry.model.as_ref().and_then(|m| m.bounds())), j.geometry.chains[0].bounds().map_or(0.0, |(lo, hi)| hi[0] - lo[0]), x(j.stock_box)]
        };
        let was = across(&j);
        assert!(was.iter().all(|v| (v - 25.4).abs() < 0.1), "{was:?}");
        let sized = |j: &Job, k: f64| across(j).iter().zip(was).all(|(now, was)| (now - was * k).abs() < 1e-3 * k.max(1.0));
        let mut h = History::default();
        h.note(&mut j);
        j.set_scale(25.4);
        h.note(&mut j);
        assert!(sized(&j, 25.4), "{:?}", across(&j));
        assert!(h.undo(&mut j));
        assert!((j.scale - 1.0).abs() < 1e-12 && sized(&j, 1.0), "undone: {:?}", across(&j));
        assert!(h.redo(&mut j));
        assert!((j.scale - 25.4).abs() < 1e-12 && sized(&j, 25.4), "redone: {:?}", across(&j));
        assert!(h.undo(&mut j));
        // (chosen again from the Properties panel: resized once)
        j.set_scale(25.4);
        assert!(sized(&j, 25.4), "chosen again: {:?}", across(&j));
    }

    #[test]
    fn a_changed_drawing_is_taken_in_and_the_toolpaths_follow() {
        // a plate with a pocket and two holes, as a DXF would give it
        let drawing = |pocket: [f64; 4], holes: &[[f64; 2]], extra: bool| {
            let mut g = Geometry::default();
            g.add_rect([0.0, 0.0], [100.0, 60.0], 0.0);
            // (the new file lists things in another order)
            if extra {
                g.add_circle([50.0, 50.0], 4.0);
            }
            for h in holes {
                g.add_circle(*h, 6.0);
            }
            g.add_rect([pocket[0], pocket[1]], [pocket[2], pocket[3]], 0.0);
            g
        };
        let first = drawing([30.0, 20.0, 40.0, 20.0], &[[10.0, 10.0], [90.0, 10.0]], false);
        let mut job = Job { geometry: first.clone(), ..Default::default() };
        job.place();
        job.came_from("plate.dxf", b"first");
        assert!(job.source_mark != 0 && job.source_chains == 4 && job.source_mark != mark_of(b"second"));
        // toolpaths on the pocket (outline 3), one hole (outline 1), and the plate's outside (outline 0)
        job.ops = vec![
            Op { chains: vec![3], name: "Pocket".into(), depth: 4.0, ..Op::new(OpKind::Pocket) },
            Op { chains: vec![1], name: "Drill".into(), ..Op::new(OpKind::Drill) },
            Op { chains: vec![0], side: Side::Outside, name: "Outside".into(), ..Op::new(OpKind::Contour) },
        ];
        // and something drawn here since: a slot
        let mut slot = 0;
        job.draw(|g| slot = g.add_slot([20.0, 50.0], [40.0, 50.0], 6.0));
        job.ops.push(Op { chains: vec![slot], side: Side::Inside, diameter: 4.0, name: "Slot".into(), ..Op::new(OpKind::Contour) });
        // ---- the drawing is changed in CAD: the pocket is longer and has moved, a hole has moved 3 mm, another hole is new
        let second = drawing([28.0, 20.0, 50.0, 22.0], &[[10.0, 13.0], [90.0, 10.0]], true);
        let report = job.reload(second, 0.0, &mut History::default());
        assert!(report.lost.is_empty() && report.found == 4, "{report:?}");
        // each toolpath is on its own feature in the new drawing, wherever that now is in the list
        let g = &job.geometry;
        let box_of = |op: &Op| g.chain_box(op.chains[0]).unwrap();
        assert_eq!(box_of(&job.ops[0]), ([28.0, 20.0], [50.0, 22.0]));
        let hole = g.holes.iter().find(|h| h.chain == Some(job.ops[1].chains[0])).unwrap();
        assert!((hole.at[0] - 10.0).abs() < 1e-9 && (hole.at[1] - 13.0).abs() < 1e-9);
        assert_eq!(box_of(&job.ops[2]).1, [100.0, 60.0]);
        // the slot drawn here is still there, after the file's outlines, and its toolpath still on it
        let (lo, size) = box_of(&job.ops[3]);
        assert!((lo[0] - 17.0).abs() < 1e-6 && (size[0] - 26.0).abs() < 1e-6 && g.chains.len() == 6);
        // settings are as they were, and the program is cut from the new shape
        assert!(job.ops[0].depth == 4.0 && job.source_chains == 5);
        let posted = post(&job);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        check(&posted.text);
        let far = plan(&job.ops[0], &job.geometry).paths.iter().flat_map(|p| p.pts.iter()).map(|q| q[0]).fold(0.0, f64::max);
        assert!(far > 74.0 && far < 75.1, "{far}");
        // ---- a feature taken out of the drawing: its toolpath loses it, and is named
        let third = drawing([28.0, 20.0, 50.0, 22.0], &[[90.0, 10.0]], false);
        let report = job.reload(third, 0.0, &mut History::default());
        assert_eq!(report.lost, vec!["Drill".to_string()]);
        assert!(job.ops[1].chains.is_empty() && job.ops[0].chains.len() == 1 && job.ops[3].chains.len() == 1);
        // ---- a model changed for another: the toolpaths that work from the model simply run on the new one
        let (block, top) = read_file("stl", mesh::tests::block_stl().as_bytes()).unwrap();
        let mut solid = Job { geometry: block.clone(), top, ..Default::default() };
        solid.place();
        solid.ops = vec![Op::new(OpKind::Rough)];
        let before = solid.geometry.model.as_ref().unwrap().tris.len();
        let mut smaller = block.clone();
        smaller.scale(0.5);
        let report = solid.reload(smaller, top * 0.5, &mut History::default());
        assert!(report.lost.is_empty() && solid.geometry.model.as_ref().unwrap().tris.len() == before);
        let (lo, hi) = solid.geometry.model.as_ref().unwrap().bounds().unwrap();
        assert!((hi[0] - lo[0] - 30.0).abs() < 1e-6 && plan(&solid.ops[0], &solid.geometry).note.is_none());
        // a drawing file reads the same through this as through import
        assert!(read_file("dxf", b"not a drawing").is_err() || read_file("dxf", b"not a drawing").unwrap().0.chains.is_empty());
    }

    #[test]
    fn repeated_passes_become_sub_programs() {
        // a plate with rounded corners, a pocket in it, and a hole
        let mut g = Geometry::default();
        g.add_rect([0.0, 0.0], [60.0, 40.0], 5.0);
        g.add_rect([15.0, 10.0], [30.0, 20.0], 3.0);
        g.add_circle([8.0, 8.0], 5.0);
        // the plate cut out in five passes, and its pocket in four levels of rings
        let ops = vec![
            Op { chains: vec![0], side: Side::Outside, depth: 10.0, step_down: 2.0, ..Op::new(OpKind::Contour) },
            Op { chains: vec![1], depth: 8.0, step_down: 2.0, diameter: 3.0, tool: 2, ..Op::new(OpKind::Pocket) },
            Op { chains: vec![2], tool: 3, ..Op::new(OpKind::Drill) },
        ];
        let mut job = Job { geometry: g, ops, ..Default::default() };
        let full = post(&job);
        job.post.subs = true;
        let short = post(&job);
        assert!(short.notes.is_empty(), "{:?}", short.notes);
        let (a, b) = (&full.text, &short.text);
        // much shorter, with the passes called from the main program and written once after its end
        assert!((b.lines().count() as f64) < 0.7 * a.lines().count() as f64, "{} {}", b.lines().count(), a.lines().count());
        let calls: Vec<&str> = b.lines().filter(|l| l.starts_with("M98 P")).collect();
        let subs: Vec<&str> = b.lines().filter(|l| l.starts_with('O') && *l != b.lines().nth(1).unwrap()).collect();
        assert!(calls.len() >= 9 && subs.len() >= 2 && calls.iter().filter(|c| **c == "M98 P1001").count() == 5, "{calls:?} {subs:?}");
        let end = b.lines().position(|l| l == "M30").unwrap();
        assert!(b.lines().position(|l| l == "O1001").unwrap() > end && b.lines().filter(|l| *l == "M99").count() == subs.len() && b.trim_end().ends_with('%'));
        // nothing but moves across in a sub-program: no heights, no tool changes
        let mut inside = false;
        for l in b.lines().skip(end + 1) {
            if l.starts_with('O') { inside = true; continue; }
            if l == "M99" { inside = false; continue; }
            assert!(!inside || (!l.contains('Z') && !l.contains('T') && !l.contains("G0 ")), "{l}");
        }
        // run by the control it is the very same cut: the same moves in the same order
        let (x, y) = (check(a), check(b));
        assert!(y.diagnostics.is_empty(), "{:?}", y.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert_eq!(x.segments.len(), y.segments.len());
        assert!(x.segments.iter().zip(&y.segments).all(|(p, q)| p.kind == q.kind && p.tool == q.tool && (0..3).all(|k| (p.to[k] - q.to[k]).abs() < 1e-9)));
        // a toolpath cut only once has nothing to call: the drilling is as it was
        assert!(b.contains("G83") && subs::factor("G1 X1. Y1.\nM30\n%\n", 2000, 6).1 == 0);
        // with numbers on the lines and a start block of the user's own, it still runs the same
        job.post.line_numbers = true;
        job.post_edit.start = "G17 G40 G80".into();
        let numbered = post(&job).text;
        let z = check(&numbered);
        assert!(z.diagnostics.is_empty() && z.segments.len() == x.segments.len(), "{:?}", z.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // a control with no sub-programs gets the program in full, and is told
        job.post = output::PostConfig { subs: true, ..output::PostConfig::preset(output::Control::Grbl) };
        job.post_edit = Default::default();
        let grbl = post(&job);
        assert!(!grbl.text.contains("M98") && grbl.notes.iter().any(|n| n.contains("Sub-programs")));
    }

    #[test]
    fn toolpaths_can_be_cut_as_their_mirror_image() {
        // an L-shaped part, which is not its own mirror image, with a hole near one end
        let mut g = Geometry::default();
        g.add_line(vec![[0.0, 0.0], [40.0, 0.0], [40.0, 10.0], [10.0, 10.0], [10.0, 30.0], [0.0, 30.0]], true);
        g.add_circle([35.0, 5.0], 4.0);
        let op = Op { chains: vec![0], side: Side::Outside, lead: 3.0, ..Op::new(OpKind::Contour) };
        let usual = plan(&op, &g);
        // ---- left for right about X = 50: the foot of the L now points the other way
        let mirrored = plan(&Op { mirror: 1, mirror_at: 50.0, ..op.clone() }, &g);
        assert!(mirrored.note.is_none() && mirrored.paths.len() == 1 && mirrored.leads.len() == 1);
        let (a, b) = (&usual.paths[0], &mirrored.paths[0]);
        let (lo, hi) = bounds_of(b.pts.iter().copied()).unwrap();
        assert!((lo[0] - 57.0).abs() < 0.1 && (hi[0] - 103.0).abs() < 0.1 && (lo[1] + 3.0).abs() < 0.1 && (hi[1] - 33.0).abs() < 0.1, "{lo:?} {hi:?}");
        // every point is the mirror of one of the original's, and it starts at the mirror of the same place
        assert!(b.pts.iter().all(|q| a.pts.iter().any(|p| (100.0 - p[0] - q[0]).abs() < 1e-9 && (p[1] - q[1]).abs() < 1e-9)));
        assert!((b.pts[0][0] - (100.0 - a.pts[0][0])).abs() < 1e-9 && (b.pts[0][1] - a.pts[0][1]).abs() < 1e-9);
        // it still goes clockwise round the outside, which is climb milling: not turned into conventional
        let way = |c: &Path2| Chain { pts: c.pts.clone(), closed: true }.area();
        assert!(way(a) < 0.0 && way(b) < 0.0 && (way(a) - way(b)).abs() < 1e-6);
        // and the arcs on and off are still off the part, with the tool's way on leading into the path
        let (la, lb) = (usual.leads[0].unwrap(), mirrored.leads[0].unwrap());
        assert!((lb.from[0] - (100.0 - la.to[0])).abs() < 1e-9 && (lb.to[0] - (100.0 - la.from[0])).abs() < 1e-9 && (lb.centre[0] - (100.0 - la.centre[0])).abs() < 1e-9);
        let off = |q: [f64; 2], mirror: bool| { let x = if mirror { 100.0 - q[0] } else { q[0] }; !(x > 0.0 && x < 40.0 && q[1] > 0.0 && q[1] < 10.0 || x > 0.0 && x < 10.0 && q[1] > 0.0 && q[1] < 30.0) };
        assert!(off(lb.from, true) && off(lb.to, true) && off(lb.centre, true));
        // the same program shape: as many moves, and it reads clean
        let posted = post(&Job { geometry: g.clone(), ops: vec![Op { mirror: 1, mirror_at: 50.0, ..op.clone() }], ..Default::default() });
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let an = check(&posted.text);
        assert!(an.diagnostics.is_empty() && an.segments.iter().all(|s| s.to[0] > 50.0 || s.kind == crate::gcode::interp::MoveKind::Rapid));
        // ---- top for bottom about Y = 0, keeping the original: both are cut, a matched pair
        let pair = plan(&Op { mirror: 2, mirror_at: -5.0, mirror_keep: true, ..op.clone() }, &g);
        assert!(pair.paths.len() == 2 && pair.leads.len() == 2 && pair.paths[0].pts == a.pts);
        let (lo, hi) = bounds_of(pair.paths[1].pts.iter().copied()).unwrap();
        assert!((hi[1] + 7.0).abs() < 0.1 && (lo[1] + 43.0).abs() < 0.1, "{lo:?} {hi:?}");
        // ---- holes mirror too, and a mirror is repeated like anything else
        let holes = plan(&Op { mirror: 1, mirror_at: 50.0, rep_y: 2, rep_dy: 100.0, ..Op::new(OpKind::Drill) }, &g).holes;
        assert_eq!(holes.iter().map(|h| (h[0].round() as i64, h[1].round() as i64)).collect::<Vec<_>>(), vec![(65, 5), (65, 105)]);
        // ---- with the control's compensation the tool is still on the left: the ways on and off change places
        let comp = plan(&Op { comp: CutComp::Control, lead: 0.0, mirror: 1, mirror_at: 50.0, ..op.clone() }, &g);
        let (from, to) = comp.comp_leads[0].unwrap();
        let (start, next) = (comp.paths[0].pts[0], comp.paths[0].pts[1]);
        let (d, f) = ([next[0] - start[0], next[1] - start[1]], [start[0] - from[0], start[1] - from[1]]);
        // (coming on from behind and to the left of the way the path sets off)
        assert!(d[0] * f[0] + d[1] * f[1] > 0.0 && d[0] * f[1] - d[1] * f[0] < 0.0 && (to[0] - from[0]).hypot(to[1] - from[1]) > 1.0, "{from:?} {start:?} {next:?}");
        // ---- a pocket that spirals down cannot be run backwards: it is mirrored, and says it cuts the other way round
        let pocket = Op { chains: vec![0], adaptive: true, diameter: 3.0, mirror: 1, mirror_at: 50.0, ..Op::new(OpKind::Pocket) };
        let p = plan(&pocket, &g);
        assert!(p.note.is_none() && p.warnings.iter().any(|w| w.contains("other way round")) && p.paths3.iter().flatten().all(|q| q[0] > 60.0 - 1e-6));
        assert!(p.paths3[0][0][2] > p.paths3[0][p.paths3[0].len() - 1][2]);
        // a 3D toolpath is not mirrored: there is only the one model
        let block = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        assert_eq!(plan(&Op { mirror: 1, mirror_at: 100.0, step_over: 0.5, ..Op::new(OpKind::Surface) }, &block).paths3, plan(&Op { step_over: 0.5, ..Op::new(OpKind::Surface) }, &block).paths3);
    }

    #[test]
    fn a_t_slot_is_cut_from_the_edge_and_left_the_way_it_came() {
        use crate::stock::{ToolKind as K, ToolShape, VoxelStock, CUT, SOLID};
        // a plate 60 x 40 x 20 with a line along its middle from one edge to X40
        let mut g = Geometry::default();
        g.add_rect([0.0, 0.0], [60.0, 40.0], 0.0);
        let line = g.add_line(vec![[0.0, 20.0], [40.0, 20.0]], false).unwrap();
        let mut job = Job { geometry: g, ..Default::default() };
        job.stock.thickness = 20.0;
        job.place();
        // first the neck of the slot with a 6 mm end mill, 10 deep; then a 16 mm T-slot cutter along its foot
        let neck = Op { chains: vec![line], side: Side::On, depth: 10.0, step_down: 5.0, ..Op::new(OpKind::Contour) };
        let tee = Op { chains: vec![line], side: Side::On, depth: 10.0, undercut: true, diameter: 16.0, tool_kind: K::TSlot, tool_name: "16 mm T-slot cutter".into(), flute_len: 4.0, tool: 2, ..Op::new(OpKind::Contour) };
        let p = plan(&tee, &job.geometry);
        assert!(p.note.is_none() && p.paths3.len() == 1, "{:?}", p.note);
        let path = &p.paths3[0];
        // it comes down off the stock, more than its radius clear of the edge, and is carried there along the line
        assert!(path[0][0] < -9.0 && (path[0][1] - 20.0).abs() < 1e-9 && p.warnings.iter().any(|w| w.contains("carried on")), "{:?} {:?}", path[0], p.warnings);
        // at one depth all the way, to the end of the line and back out to where it came in
        assert!(path.iter().all(|q| (q[2] + 10.0).abs() < 1e-9));
        assert!(path.iter().any(|q| (q[0] - 40.0).abs() < 1e-9) && (path[path.len() - 1][0] - path[0][0]).abs() < 1e-9);
        // ---- run on the solid: the slot is a T, its roof standing, and nothing hit on the way in or out
        job.ops = vec![neck, tee.clone()];
        let posted = post(&job);
        assert!(posted.summary.iter().all(|s| s.is_some()), "{:?}", posted.notes);
        let a = check(&posted.text);
        let (lo, hi) = job.stock_box.unwrap();
        let mut solid = VoxelStock::new(lo, hi, 180, None);
        let up = [0.0, 0.0, 1.0];
        for s in &a.segments {
            let (tool, len) = if s.tool == 2 { (ToolShape::new(16.0, K::TSlot), 4.0) } else { (ToolShape::flat(6.0), 30.0) };
            solid.cut_move_len(s.from, s.to, up, up, tool, len, s.kind == crate::gcode::interp::MoveKind::Rapid);
        }
        assert_eq!(solid.rapid_hits, 0);
        assert_eq!(solid.at_point([20.0, 26.5, -8.0]), CUT);
        assert_eq!(solid.at_point([20.0, 26.5, -4.0]), SOLID);
        assert_eq!(solid.at_point([20.0, 22.0, -4.0]), CUT);
        // (the round end of the slot, 8 mm past the end of the line, and no further)
        assert_eq!(solid.at_point([46.0, 20.0, -8.0]), CUT);
        assert_eq!(solid.at_point([50.0, 20.0, -8.0]), SOLID);
        // ---- a line right across the plate: in at one edge and out at the other, no going back
        // (drawn onto the placed part as it is: the stock stays the plate)
        let mut g = job.geometry.clone();
        let through = g.add_line(vec![[-12.0, 30.0], [72.0, 30.0]], false).unwrap();
        let across = plan(&Op { chains: vec![through], ..tee.clone() }, &g);
        assert!(across.warnings.is_empty() && across.paths3[0].len() == 2 && across.paths3[0][1][0] > 70.0);
        // ---- a dovetail slot wider than the cutter: along one wall and back along the other, in and out at the same end
        let dove = plan(&Op { slot_width: 24.0, tool_kind: K::Dovetail, ..tee.clone() }, &job.geometry);
        let path = &dove.paths3[0];
        // (a straight run is kept as its two ends: so by the moves, not their ends)
        let run_at = |y: f64| path.windows(2).any(|w| (w[0][1] - y).abs() < 0.05 && (w[1][1] - y).abs() < 0.05 && (w[1][0] - w[0][0]).abs() > 30.0);
        assert!(dove.note.is_none() && run_at(24.0) && run_at(16.0));
        assert!(path[0][0] < -9.0 && (path[0][0] - path[path.len() - 1][0]).abs() < 1e-9 && (path[0][1] - path[path.len() - 1][1]).abs() < 1e-9 && path.iter().all(|q| (q[1] - 20.0).abs() < 4.05));
        // ---- a slot that reaches no edge: down a hole made for the head, and back to it to come up
        let inner = g.add_line(vec![[15.0, 8.0], [45.0, 8.0]], false).unwrap();
        let blind = plan(&Op { chains: vec![inner], undercut_hole: true, ..tee.clone() }, &g);
        let path = &blind.paths3[0];
        assert!(blind.warnings.is_empty() && (path[0][0] - 15.0).abs() < 1e-9 && (path[path.len() - 1][0] - 15.0).abs() < 1e-9 && path.iter().any(|q| (q[0] - 45.0).abs() < 1e-9));
        // a closed outline has no end to go in at
        assert!(plan(&Op { chains: vec![0], ..tee.clone() }, &job.geometry).note.is_some());
    }

    #[test]
    fn a_contour_can_break_its_top_edge() {
        let g = plate();
        let op = Op { chains: vec![0], side: Side::Outside, chamfer: 1.0, tool_kind: ToolKind::ChamferMill, ..Op::new(OpKind::Contour) };
        let p = plan(&op, &g);
        assert!(p.note.is_none(), "{:?}", p.note);
        // one pass: the point of the cutter half a millimetre outside the edge, 1.5 down
        assert!(p.depths.len() == 1 && (p.depths[0] - 1.5).abs() < 1e-9, "{:?}", p.depths);
        for q in p.paths.iter().flat_map(|c| c.pts.iter()) {
            let away = (q[0] - q[0].clamp(0.0, 60.0)).hypot(q[1] - q[1].clamp(0.0, 40.0));
            assert!((away - 0.5).abs() < 0.08, "{q:?}");
        }
        check(&post(&Job { geometry: g, ops: vec![op], ..Default::default() }).text);
    }

    #[test]
    fn a_smaller_tool_cleans_only_the_corners_of_a_pocket() {
        let g = plate();
        let op = Op { chains: vec![0], depth: 5.0, step_down: 2.5, ..Op::new(OpKind::Pocket) };
        // after a 20 mm tool: only near the four corners, which is where its round left material
        let rest = plan(&Op { rest_tool: 20.0, ..op.clone() }, &g);
        assert!(rest.note.is_none() && rest.paths.is_empty() && !rest.paths3.is_empty(), "{:?}", rest.note);
        let corners = [[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]];
        let to_corner = |q: &[f64; 3]| corners.iter().map(|c| (q[0] - c[0]).hypot(q[1] - c[1])).fold(f64::MAX, f64::min);
        assert!(rest.paths3.iter().flatten().all(|q| to_corner(q) < 14.5), "{}", rest.paths3.iter().flatten().map(to_corner).fold(0.0, f64::max));
        // right into each corner, as far as a 6 mm tool goes, at both depths; never nearer a wall than its radius
        for c in corners {
            let want = [c[0] + if c[0] < 30.0 { 3.0 } else { -3.0 }, c[1] + if c[1] < 20.0 { 3.0 } else { -3.0 }];
            for z in [-2.5, -5.0] {
                assert!(rest.paths3.iter().flatten().any(|q| (q[2] - z).abs() < 1e-9 && (q[0] - want[0]).hypot(q[1] - want[1]) < 0.6), "{want:?} {z}");
            }
        }
        assert!(rest.paths3.iter().flatten().all(|q| q[0] > 2.9 && q[0] < 57.1 && q[1] > 2.9 && q[1] < 37.1));
        // far less travel than the whole pocket
        let all = plan(&Op { adaptive: true, ..op.clone() }, &g);
        let length = |p: &Plan| p.paths3.iter().map(|q| q.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>()).sum::<f64>();
        assert!(length(&rest) < 0.4 * length(&all), "{} {}", length(&rest), length(&all));
        check(&post(&Job { geometry: g, ops: vec![Op { rest_tool: 20.0, ..op }], ..Default::default() }).text);
    }

    #[test]
    fn a_surface_can_be_covered_in_other_patterns() {
        // a plate 60 x 40 with a pyramid standing on it and a hole through it
        let mut g = mesh::geometry(mesh::load("stl", mesh::tests::block_stl().as_bytes()).unwrap());
        let (lo, hi) = g.model.as_ref().unwrap().bounds().unwrap();
        let base = Op { step_over: 0.3, ..Op::new(OpKind::Surface) };
        let usual = plan(&base, &g);
        // (a straight stretch is kept as its two ends: so measured to the moves, not their ends)
        let near = |p: &Plan, x: f64, y: f64, by: f64| p.paths3.iter().flat_map(|q| q.windows(2)).any(|w| seg_dist2([x, y], [w[0][0], w[0][1]], [w[1][0], w[1][1]]).sqrt() < by);
        for pattern in [Pattern::Spiral, Pattern::Radial, Pattern::Scallop] {
            let p = plan(&Op { pattern, ..base.clone() }, &g);
            assert!(p.note.is_none() && !p.paths3.is_empty(), "{pattern:?} {:?}", p.note);
            // on the model, never under it, and all over it
            assert!(p.paths3.iter().flatten().all(|q| q[2] >= lo[2] - 1e-6 && q[2] <= hi[2] + 1e-6), "{pattern:?}");
            for ix in 1..=11 {
                for iy in 1..=7 {
                    assert!(near(&p, ix as f64 * 5.0, iy as f64 * 5.0, 2.2), "{pattern:?} misses {} {}", ix * 5, iy * 5);
                }
            }
            // at the height the straight passes find there
            for q in usual.paths3.iter().flatten().step_by(37).filter(|q| q[0] > 2.0 && q[0] < 58.0 && q[1] > 2.0 && q[1] < 38.0) {
                let nearest = p.paths3.iter().flatten().min_by(|a, b| (a[0] - q[0]).hypot(a[1] - q[1]).total_cmp(&(b[0] - q[0]).hypot(b[1] - q[1]))).unwrap();
                assert!((nearest[0] - q[0]).hypot(nearest[1] - q[1]) > 0.3 || (nearest[2] - q[2]).abs() < 1.5, "{pattern:?} {q:?} {nearest:?}");
            }
        }
        // a pencil pass goes only along inside corners: here, round the foot of the pyramid
        let pencil = plan(&Op { pattern: Pattern::Pencil, ..base.clone() }, &g);
        assert!(pencil.note.is_none() && !pencil.paths3.is_empty(), "{:?}", pencil.note);
        let length = |p: &Plan| p.paths3.iter().map(|q| q.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>()).sum::<f64>();
        assert!(length(&pencil) < 0.2 * length(&usual), "{} {}", length(&pencil), length(&usual));
        // (not round the outside of the plate or down the hole, where the tool is on nothing)
        let (plo, phi) = bounds_of(pencil.paths3.iter().flatten().map(|q| [q[0], q[1]])).unwrap();
        assert!(plo[0] > 0.0 && plo[1] > 0.0 && phi[0] < 30.0 && phi[1] < 40.0 && near(&pencil, 12.0, 20.0, 12.0), "{plo:?} {phi:?}");
        // morphing between two lines: passes from one to the other, a stepover apart
        g.chains.push(Chain { pts: vec![[35.0, 5.0], [55.0, 5.0]], closed: false });
        g.chains.push(Chain { pts: vec![[35.0, 35.0], [55.0, 25.0]], closed: false });
        let (a, b) = (g.chains.len() - 2, g.chains.len() - 1);
        let morph = plan(&Op { pattern: Pattern::Morph, chains: vec![a, b], ..base.clone() }, &g);
        assert!(morph.note.is_none(), "{:?}", morph.note);
        assert!(morph.paths3.iter().flatten().all(|q| q[0] > 34.9 && q[0] < 55.1 && q[1] > 4.9 && q[1] < 35.1));
        assert!(near(&morph, 45.0, 5.0, 0.6) && near(&morph, 35.0, 35.0, 0.6) && near(&morph, 55.0, 25.0, 0.6) && near(&morph, 45.0, 17.0, 1.2));
        assert!(plan(&Op { pattern: Pattern::Morph, chains: vec![a], ..base.clone() }, &g).note.is_some());
        // flow: passes that follow one line over the whole surface, each a stepover further from it
        let flow = plan(&Op { pattern: Pattern::Flow, chains: vec![a], ..base.clone() }, &g);
        assert!(flow.note.is_none() && flow.paths3.len() > 10, "{:?} {}", flow.note, flow.paths3.len());
        // the line itself is one of them
        assert!(flow.paths3.iter().any(|q| q.iter().all(|v| (v[1] - 5.0).abs() < 1e-9) && q[0][0].min(q[q.len() - 1][0]) < 35.1 && q[0][0].max(q[q.len() - 1][0]) > 54.9));
        // and nothing of the part is left out
        for ix in 1..=11 {
            for iy in 1..=7 {
                assert!(near(&flow, ix as f64 * 5.0, iy as f64 * 5.0, 2.2), "flow misses {} {}", ix * 5, iy * 5);
            }
        }
        // straight out from the middle of the line the passes run along it: level in Y where the plate is flat
        let beside: Vec<&[f64; 3]> = flow.paths3.iter().flatten().filter(|q| q[0] > 44.0 && q[0] < 46.0 && q[1] > 6.0 && q[1] < 9.5).collect();
        assert!(!beside.is_empty());
        // with no line chosen there is nothing to follow
        assert!(plan(&Op { pattern: Pattern::Flow, ..base.clone() }, &g).note.is_some());
        // across: the passes cross the line instead, a stepover apart along it
        let across = plan(&Op { pattern: Pattern::Flow, flow_across: true, chains: vec![a], ..base.clone() }, &g);
        assert!(across.note.is_none() && across.paths3.len() >= 8, "{:?} {}", across.note, across.paths3.len());
        // where a pass meets the line it is going across it, not along it
        let mut crossings = 0;
        for path in &across.paths3 {
            for w in path.windows(2) {
                if (w[0][1] - 5.0) * (w[1][1] - 5.0) <= 0.0 && w[0][0] > 36.0 && w[0][0] < 54.0 && (w[1][1] - w[0][1]).abs() > 1e-9 {
                    crossings += 1;
                    assert!((w[1][1] - w[0][1]).abs() > (w[1][0] - w[0][0]).abs(), "{w:?}");
                }
            }
        }
        assert!(crossings >= 8, "{crossings}");
        // they reach well away from the line, out over the part
        assert!(across.paths3.iter().flatten().any(|q| q[1] > 30.0) && across.paths3.iter().flatten().any(|q| q[1] < 2.0));
        // projecting a line onto the model, and engraving it half a millimetre in
        let on = plan(&Op { pattern: Pattern::Project, chains: vec![a], ..base.clone() }, &g);
        let cut = plan(&Op { pattern: Pattern::Project, chains: vec![a], engrave: 0.5, ..base.clone() }, &g);
        assert!(on.note.is_none() && on.paths3.len() == 1 && on.paths3[0].iter().all(|q| (q[1] - 5.0).abs() < 1e-9 && q[0] >= 35.0 - 1e-9 && q[0] <= 55.0 + 1e-9));
        assert!((on.paths3[0][0][2] - cut.paths3[0][0][2] - 0.5).abs() < 1e-9);
        // and on a 5-axis machine the projected line is followed with the tool leaned to the surface
        let mut j = Job { geometry: g, ..Default::default() };
        j.place();
        j.rotary = RotaryAxes::Five;
        let lean = plan_oriented(&Op { pattern: Pattern::Project, chains: vec![b], lean: 20.0, ..base.clone() }, &j, None);
        assert!(lean.note.is_none() && lean.on_part && !lean.paths5.is_empty(), "{:?}", lean.note);
    }

    #[test]
    fn flat_toolpaths_wrap_round_a_cylinder() {
        let g = plate();
        let mut j = Job { geometry: g, ..Default::default() };
        j.rotary = RotaryAxes::Four;
        // round a 40 mm bar: 125.66 mm of Y is a full turn
        let contour = Op { chains: vec![0], side: Side::Outside, depth: 4.0, step_down: 2.0, wrap: 40.0, ..Op::new(OpKind::Contour) };
        let p = plan_oriented(&contour, &j, None);
        assert!(p.note.is_none() && p.paths.is_empty() && !p.paths5.is_empty() && !p.on_part, "{:?}", p.note);
        assert!(p.paths5.iter().flatten().all(|q| q[1] == 0.0 && q[4] == 0.0));
        // two depths, 2 and 4 in from the surface
        let mut radii: Vec<i64> = p.paths5.iter().flatten().map(|q| (q[2] * 1000.0).round() as i64).collect();
        radii.sort();
        radii.dedup();
        assert_eq!(radii, vec![16000, 18000]);
        // Y from -3 to 43 (the tool's radius outside the plate) is -8.6 to 123.2 degrees
        let (least, most) = p.paths5.iter().flatten().fold((f64::MAX, f64::MIN), |m, q| (m.0.min(q[3]), m.1.max(q[3])));
        assert!((least + 3.0 / (std::f64::consts::PI * 40.0) * 360.0).abs() < 0.2 && (most - 43.0 / (std::f64::consts::PI * 40.0) * 360.0).abs() < 0.2, "{least} {most}");
        assert!(p.retract5 > 20.0 && p.clear5 > p.retract5);
        // a hole becomes a hole pointing at the axis, at the angle its Y is round the bar
        let drill = Op { wrap: 40.0, depth: 6.0, ..Op::new(OpKind::Drill) };
        let d = plan_oriented(&drill, &j, None);
        assert!(d.holes.is_empty() && d.paths5.len() == 1);
        let hole = &d.paths5[0];
        let angle = 20.0 / (std::f64::consts::PI * 40.0) * 360.0;
        assert!(hole.iter().all(|q| q[0] == 30.0 && (q[3] - angle).abs() < 1e-9) && hole[0][2] > 20.0 && (hole[1][2] - 14.0).abs() < 1e-9, "{hole:?}");
        // a pocket too, adaptive or not
        let pocket = plan_oriented(&Op { chains: vec![0], adaptive: true, wrap: 40.0, ..Op::new(OpKind::Pocket) }, &j, None);
        assert!(pocket.note.is_none() && !pocket.paths5.is_empty());
        for op in [contour.clone(), drill] {
            j.ops = vec![op];
            let posted = post(&j);
            assert!(posted.notes.is_empty(), "{:?}", posted.notes);
            assert!(check(&posted.text).stats.rotary_used[0]);
        }
        // with no rotary axis the drawing stays flat
        j.rotary = RotaryAxes::None;
        assert!(plan_oriented(&contour, &j, None).paths5.is_empty());
    }

    #[test]
    fn a_leaning_wall_is_cut_with_the_side_of_the_tool() {
        let g = plate();
        let mut j = Job { geometry: g, ..Default::default() };
        j.rotary = RotaryAxes::Five;
        let op = Op { chains: vec![0], side: Side::Outside, depth: 6.0, step_down: 6.0, draft: 10.0, ..Op::new(OpKind::Contour) };
        let p = plan_oriented(&op, &j, None);
        assert!(p.note.is_none() && p.paths.is_empty() && p.on_part && !p.paths5.is_empty(), "{:?}", p.note);
        let (sin, cos) = (10f64.to_radians().sin(), 10f64.to_radians().cos());
        for q in p.paths5.iter().flatten() {
            // leaned 10 degrees, its top towards the plate
            assert!((q[3] - 10.0).abs() < 1e-9);
            let d = rot_apply([q[3], 0.0, q[4]], [0.0, 0.0, 1.0]);
            let to_plate = [q[0].clamp(0.0, 60.0) - q[0], q[1].clamp(0.0, 40.0) - q[1]];
            assert!(d[0] * to_plate[0] + d[1] * to_plate[1] > 0.0, "{q:?} {d:?}");
            // its lower corner on the foot of the wall: the tip's middle 3 cos 10 out, and 3 sin 10 up
            assert!((q[2] - (-6.0 + 3.0 * sin)).abs() < 1e-9);
            let away = to_plate[0].hypot(to_plate[1]);
            assert!(away > 3.0 * cos - 0.08 && away < 3.0 + 0.08, "{away}");
        }
        // along a straight side the lean does not change; it swings round at the corners
        assert!(p.paths5.iter().flat_map(|q| q.windows(2)).filter(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]) > 5.0).all(|w| (w[0][4] - w[1][4]).abs() < 1e-9));
        j.ops = vec![op.clone()];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        assert!(check(&posted.text).stats.tcp);
        // on a machine that cannot lean the tool it is an ordinary contour
        j.rotary = RotaryAxes::Four;
        assert!(plan_oriented(&op, &j, None).paths5.is_empty());
    }
}

#[cfg(test)]
mod open_tests {
    use super::*;
    use crate::gcode::interp::MoveKind;

    /// The cube sample turned 30 degrees in its stock: the stock is then a block square to the axes, 34.7 mm
    /// across, that the cube touches with its four corners, with a corner piece of stock 11 mm deep against
    /// the middle of each of its sides. The user's job of 2026-12-20.
    fn turned_cube() -> Job {
        let mut j = Job { geometry: mesh::geometry(step::load(include_str!("../../samples/cube.step")).unwrap().mesh), ..Default::default() };
        j.stock = StockDef { side: 0.0, top: 1.0, bottom: 0.0, ..Default::default() };
        j.placement.turn = 30.0;
        j.place();
        j
    }

    fn contour() -> Op {
        Op { tool: 1, diameter: 6.0, depth: 26.0, step_down: 2.5, lead: 3.0, ..Op::new(OpKind::Contour) }
    }

    /// How far the edge of a 6 mm tool is from a job's stock, seen from above, with its middle at `q`.
    fn gap(j: &Job, q: [f64; 2]) -> f64 {
        let (lo, hi) = j.stock_box.unwrap();
        let (dx, dy) = ((lo[0] - q[0]).max(q[0] - hi[0]), (lo[1] - q[1]).max(q[1] - hi[1]));
        (if dx <= 0.0 && dy <= 0.0 { dx.max(dy) } else { dx.max(0.0).hypot(dy.max(0.0)) }) - 3.0
    }

    /// How near the middle of the tool comes to a job's outlines anywhere on a lead's two arcs.
    fn nearest(j: &Job, l: &Lead, start: [f64; 2]) -> f64 {
        let radius = (l.from[0] - l.centre[0]).hypot(l.from[1] - l.centre[1]);
        let angle = |q: [f64; 2]| (q[1] - l.centre[1]).atan2(q[0] - l.centre[0]);
        // counter-clockwise from where it comes down, by the start, to where it lifts off: half a turn
        let (a, by) = (angle(l.from), angle(start));
        assert!(((by - a).rem_euclid(std::f64::consts::TAU) - std::f64::consts::FRAC_PI_2).abs() < 0.05, "the start is not a quarter turn on from where the tool comes down");
        (0..=200)
            .map(|k| {
                let t = a + std::f64::consts::PI * k as f64 / 200.0;
                let q = [l.centre[0] + radius * t.cos(), l.centre[1] + radius * t.sin()];
                j.geometry.chains.iter().flat_map(|c| (0..c.pts.len()).map(move |i| seg_dist2(q, c.pts[i], c.pts[(i + 1) % c.pts.len()]))).fold(f64::MAX, f64::min).sqrt()
            })
            .fold(f64::MAX, f64::min)
    }

    /// A contour round a part with a good deal more stock on some sides than others begins where its tool
    /// comes down off the stock. Until 2026-12-20 it always began in the middle of its longest straight: on
    /// the cube turned in its stock that is against the thick of a corner piece, and the tool came straight
    /// down into it, almost the whole of it over the stock, at every one of its eleven passes.
    #[test]
    fn a_contour_begins_where_its_tool_comes_down_off_the_stock() {
        let mut j = turned_cube();
        let op = contour();
        // as it was: by the drawing alone, the lead comes down 5.7 mm in over the stock's edge
        let was = plan(&op, &j.geometry);
        let usual = was.leads[0].unwrap();
        assert!(gap(&j, usual.from) < -5.0 && gap(&j, usual.to) < -2.0, "{} {}", gap(&j, usual.from), gap(&j, usual.to));
        // for the job, which knows where its stock is, it comes down and lifts off with the whole tool off it
        let p = plan_oriented(&op, &j, None);
        let l = p.leads[0].unwrap();
        assert!(gap(&j, l.from) >= 2.0 && gap(&j, l.to) >= 2.0, "{} {}", gap(&j, l.from), gap(&j, l.to));
        // the lead is as big as was asked for, and nowhere on it does the tool cut into the part
        assert!(((l.from[0] - l.centre[0]).hypot(l.from[1] - l.centre[1]) - 3.0).abs() < 1e-9);
        assert!(nearest(&j, &l, p.paths[0].pts[0]) > 3.0 - 0.05, "{}", nearest(&j, &l, p.paths[0].pts[0]));
        // the path is the same path, begun somewhere else: as long, and of as many points
        let round = |p: &Plan| { let q = &p.paths[0].pts; (0..q.len()).map(|i| (q[(i + 1) % q.len()][0] - q[i][0]).hypot(q[(i + 1) % q.len()][1] - q[i][1])).sum::<f64>() };
        assert!(p.paths.len() == 1 && p.paths[0].pts.len() == was.paths[0].pts.len() && (round(&p) - round(&was)).abs() < 1e-6, "{} {}", round(&p), round(&was));
        // and so in the program: every move straight down at feed is with the tool off the stock
        j.ops = vec![op];
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
        let a = crate::gcode::analyze(&posted.text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        let downs: Vec<_> = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && (s.from[0] - s.to[0]).abs() < 1e-9 && (s.from[1] - s.to[1]).abs() < 1e-9 && s.to[2] < s.from[2] - 1e-9).collect();
        assert_eq!(downs.len(), 11);
        for s in &downs {
            assert!(gap(&j, [s.to[0], s.to[1]]) >= 2.0, "line {}: {:?} is {} from the stock", s.line + 1, s.to, gap(&j, [s.to[0], s.to[1]]));
        }
    }

    /// A job whose stock is close round its part, or stands well off it all round, is cut just as it was:
    /// the usual place is in the open already, or nowhere is. And so is a mirror image, or a toolpath
    /// repeated, whose copies lie where the same place on the outline need not be open; a contour with tabs,
    /// which goes straight down where it begins whatever its lead, and whose tabs are spaced from there; a
    /// chamfer, which goes along an edge that is cut already; and a wall cut leaning, which has no leads.
    #[test]
    fn a_contour_begins_where_it_always_did_when_nowhere_else_is_better() {
        for side in [0.0, 2.0, 10.0] {
            let mut j = Job { geometry: mesh::geometry(step::load(include_str!("../../samples/cube.step")).unwrap().mesh), ..Default::default() };
            j.stock = StockDef { side, top: 1.0, bottom: 0.0, ..Default::default() };
            j.place();
            assert_eq!(plan_oriented(&contour(), &j, None), plan(&contour(), &j.geometry), "side {side}");
        }
        let j = turned_cube();
        for op in [Op { mirror: 1, mirror_at: 17.0, ..contour() }, Op { rep_x: 2, rep_dx: 60.0, ..contour() }, Op { side: Side::On, ..contour() }, Op { lead: 0.0, ..contour() }, Op { tabs: 3, ..contour() }, Op { chamfer: 1.0, ..contour() }] {
            assert_eq!(plan_oriented(&op, &j, None), plan(&op, &j.geometry), "{} {} {:?} {} {} {}", op.mirror, op.rep_x, op.side, op.lead, op.tabs, op.chamfer);
        }
        // (each of those is a path that would have been begun somewhere else, were it a plain contour)
        assert_ne!(plan_oriented(&contour(), &j, None).paths[0].pts[0], plan(&contour(), &j.geometry).paths[0].pts[0]);
        // a wall cut leaning, on a machine with two rotary axes: its first cut is from where the plain path begins
        let mut five = j.clone();
        five.rotary = RotaryAxes::Five;
        let leaning = plan_oriented(&Op { draft: 5.0, ..contour() }, &five, None);
        let (first, usual) = (leaning.paths5[0][0], plan(&contour(), &j.geometry).paths[0].pts[0]);
        assert!(leaning.paths.is_empty() && (first[0] - usual[0]).hypot(first[1] - usual[1]) < 0.05, "{first:?} {usual:?}");
    }

    /// The straight moves the control's compensation comes on and goes off along are placed the same way,
    /// though never nearer a corner than the tool is wide: the control is to have a decent straight after the
    /// move its compensation comes on along, and before the one it goes off along.
    #[test]
    fn a_contour_compensated_by_the_control_comes_down_off_the_stock_too() {
        // a plate 60 by 40 in stock flush with its right side and 15 mm off the others
        let part = Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 40.0], [0.0, 40.0]], closed: true };
        let g = Geometry { chains: vec![part.clone()], ..Default::default() };
        let open = Open { stock: ([-15.0, -15.0], [60.0, 55.0]), r: 3.0, ..Default::default() };
        let far = |q: [f64; 2]| (0..4).map(|i| seg_dist2(q, part.pts[i], part.pts[(i + 1) % 4])).fold(f64::MAX, f64::min).sqrt();
        for comp in [CutComp::Control, CutComp::Wear] {
            let op = Op { comp, depth: 5.0, ..contour() };
            // (the outline itself for the control to move off, or 3 mm off it with the radius allowed for)
            let off = if comp == CutComp::Control { 0.0 } else { 3.0 };
            // by the drawing alone it begins in the middle of a long side, and comes down in the stock
            let was = plan_for(&op, &g, None, None);
            let begun = was.paths[0].pts[0];
            assert!((begun[0] - 30.0).abs() < 0.5 && open.gap(was.comp_leads[0].unwrap().0) < -1.0, "{comp:?}: {begun:?}");
            // for a job that knows its stock, down the right side, where the tool is off the stock at both ends
            let p = plan_for(&op, &g, None, Some(&open));
            let ((from, to), start) = (p.comp_leads[0].unwrap(), p.paths[0].pts[0]);
            assert!(p.leads[0].is_none() && open.gap(from) >= 2.9 && open.gap(to) >= 2.9, "{comp:?}: {} {}", open.gap(from), open.gap(to));
            assert!((start[0] - 60.0 - off).abs() < 0.05, "{comp:?}: {start:?}");
            // as near where it would have begun as may be: 6 mm short of the corner, and no nearer
            assert!((start[1] - 6.0).abs() < 0.3 || (start[1] - 34.0).abs() < 0.3, "{comp:?}: {start:?}");
            // and nowhere along the two moves is the tool nearer the part than it is on the path
            let on = [60.0 + 3.0, start[1]];
            for end in [from, to] {
                for k in 0..=50 {
                    let q = [end[0] + (on[0] - end[0]) * k as f64 / 50.0, end[1] + (on[1] - end[1]) * k as f64 / 50.0];
                    assert!(far(q) > 3.0 - 0.05, "{comp:?}: {} at {q:?}", far(q));
                }
            }
        }
        // On the cube turned in its stock no straight has such a place: by a corner the tool could come down
        // off the stock and lift off clear of it, and that is nearer a corner than the control is to begin.
        // It begins no nearer one than 6 mm, and comes down no deeper in the stock than it did.
        let j = turned_cube();
        for comp in [CutComp::Control, CutComp::Wear] {
            let op = Op { comp, ..contour() };
            let was = plan(&op, &j.geometry).comp_leads[0].unwrap();
            let p = plan_oriented(&op, &j, None);
            let (from, _) = p.comp_leads[0].unwrap();
            assert!(gap(&j, from) >= gap(&j, was.0) - 1e-9, "{comp:?}: {} {}", gap(&j, from), gap(&j, was.0));
            let (start, next, last) = (p.paths[0].pts[0], p.paths[0].pts[1], *p.paths[0].pts.last().unwrap());
            let ahead = (next[0] - start[0]).hypot(next[1] - start[1]);
            let behind = (last[0] - start[0]).hypot(last[1] - start[1]);
            assert!(ahead >= 6.0 - 1e-6 && behind >= 6.0 - 1e-6, "{comp:?}: {behind} before it and {ahead} after");
        }
    }

    /// Nothing is open where a clamp stands, or behind it, off the stock, where its heel and its stud are;
    /// nor anywhere out past a vise's jaws. A jaw the cut does not go down to is in nobody's way.
    #[test]
    fn a_contour_does_not_begin_by_a_clamp_or_behind_a_jaw() {
        let j = turned_cube();
        let (lo, hi) = j.stock_box.unwrap();
        let free = plan_oriented(&contour(), &j, None);
        let (l, start) = (free.leads[0].unwrap(), free.paths[0].pts[0]);
        // a strap on the stock where the path would begin, half of it out over the stock's edge
        let mut strapped = j.clone();
        strapped.clamps.push(Clamp { name: "strap".into(), at: [start[0] - 8.0, start[1] - 8.0], size: [16.0, 16.0], height: 20.0, drop: 0.0, ..Default::default() });
        let open = Open::of(&strapped, &contour()).unwrap();
        assert!(open.held_at(l.from) && open.held_at(l.to) && open.held_at(start));
        // (and as far out behind it as you like)
        let out = [start[0] - (lo[0] + hi[0]) / 2.0, start[1] - (lo[1] + hi[1]) / 2.0];
        let behind = if out[0].abs() > out[1].abs() { [start[0] + 500.0 * out[0].signum(), start[1]] } else { [start[0], start[1] + 500.0 * out[1].signum()] };
        assert!(open.held_at(behind), "{behind:?} {:?}", open.held);
        let p = plan_oriented(&contour(), &strapped, None);
        let (m, begun) = (p.leads[0].unwrap(), p.paths[0].pts[0]);
        assert!(!open.held_at(m.from) && !open.held_at(m.to) && !open.held_at(begun));
        assert!(gap(&j, m.from) >= 2.0 && gap(&j, m.to) >= 2.0 && (begun[0] - start[0]).hypot(begun[1] - start[1]) > 15.0, "{} {} {begun:?} {start:?}", gap(&j, m.from), gap(&j, m.to));
        // a vise with its jaws along the two sides of the stock the path would begin beside one of: longer than the
        // stock, their tops 5 mm down from the top of it
        let (across, along) = if start[0] < lo[0] || start[0] > hi[0] { (0, 1) } else { (1, 0) };
        let mut vised = j.clone();
        for (name, far) in [("fixed jaw", false), ("moving jaw", true)] {
            let (mut at, mut size) = ([0.0; 2], [0.0; 2]);
            (at[across], size[across]) = (if far { hi[across] } else { lo[across] - 30.0 }, 30.0);
            (at[along], size[along]) = (lo[along] - 20.0, hi[along] - lo[along] + 40.0);
            vised.clamps.push(Clamp { name: name.into(), at, size, height: -5.0, drop: 20.0, ..Default::default() });
        }
        let jaws = Open::of(&vised, &contour()).unwrap();
        assert!(jaws.held_at(l.from) && jaws.held_at(l.to), "the path would not have begun beside a jaw");
        let p = plan_oriented(&contour(), &vised, None);
        let v = p.leads[0].unwrap();
        for q in [v.from, v.to] {
            // off the stock past one of the sides no jaw is on, and between the jaws
            assert!(gap(&j, q) >= 0.0 && (q[along] < lo[along] - 3.0 || q[along] > hi[along] + 3.0) && q[across] > lo[across] + 3.0 && q[across] < hi[across] - 3.0, "{q:?} in {lo:?} {hi:?}");
        }
        // a cut that stops above the jaws begins where it would with no vise at all: beside one of them
        let shallow = Op { depth: 3.0, ..contour() };
        let over = plan_oriented(&shallow, &vised, None);
        assert_eq!(over, plan_oriented(&shallow, &j, None));
        assert!((over.paths[0].pts[0][0] - start[0]).hypot(over.paths[0].pts[0][1] - start[1]) < 1e-9);
    }

    /// What a job says is open: off its stock, a block or a round bar, by the tool's radius.
    #[test]
    fn the_open_is_off_the_stock_by_the_whole_tool() {
        let block = Open { stock: ([0.0, 0.0], [100.0, 60.0]), r: 3.0, ..Default::default() };
        assert!((block.gap([110.0, 30.0]) - 7.0).abs() < 1e-9 && (block.gap([103.0, 30.0])).abs() < 1e-9 && (block.gap([50.0, 30.0]) + 33.0).abs() < 1e-9);
        // (past a corner, the distance to the corner)
        assert!((block.gap([103.0, 64.0]) - 2.0).abs() < 1e-9);
        let bar = Open { bar: Some(([50.0, 30.0], 30.0)), ..block.clone() };
        // (the corner of the bar's box is no part of the bar)
        assert!((bar.gap([80.0, 60.0]) - (30.0 * 2f64.sqrt() - 30.0 - 3.0)).abs() < 1e-9 && bar.gap([80.0, 60.0]) > 0.0 && block.gap([80.0, 60.0]) < 0.0);
    }

    /// A square cut from a round bar begins by one of its corners, where the bar is thinnest about it: the
    /// corner of the bar's box is no part of the bar. And where there is no place with the tool off the bar
    /// at both ends of the lead, it begins where the tool comes down off it at least.
    #[test]
    fn a_square_in_a_round_bar_begins_by_a_corner() {
        let cut = |side: f64| {
            let mut j = Job { geometry: mesh::geometry(step::load(include_str!("../../samples/cube.step")).unwrap().mesh), ..Default::default() };
            j.stock = StockDef { shape: StockShape::Round, side, top: 1.0, bottom: 0.0, ..Default::default() };
            j.place();
            let (c, radius) = j.round_stock().unwrap();
            // how far the edge of the tool is from the bar
            let gap = move |q: [f64; 2]| (q[0] - c[0]).hypot(q[1] - c[1]) - radius - 3.0;
            let (was, p) = (plan(&contour(), &j.geometry).leads[0].unwrap(), plan_oriented(&contour(), &j, None).leads[0].unwrap());
            (gap(was.from), gap(p.from), gap(p.to))
        };
        // (a bar is as big as goes round the corners of its part, and then by what is asked all round)
        // a bar 36.9 mm across: against the middle of a side the tool would come down over it, by a corner it is well off it
        let (was, down, up) = cut(0.5);
        assert!(was < -2.0 && down > 2.0 && up > 2.0, "{was} {down} {up}");
        // a bar 42.9 mm across: the tool can come down off it by a corner, and cannot lift off clear of it anywhere
        let (was, down, up) = cut(3.5);
        assert!(was < -5.0 && down >= -0.01 && up < -0.5, "{was} {down} {up}");
        // a bar 55.9 mm across: nowhere is open, and it begins where it always did
        let (was, down, _) = cut(10.0);
        assert!(was < -10.0 && (down - was).abs() < 1e-9, "{was} {down}");
    }

    /// The lead arcs keep the tool off the part all the way along them, to a few hundredths of a millimetre:
    /// they are measured against the outline itself. Before 2026-12-20 only the far half of their circle was
    /// looked at, and that by the map of distances: arcs begun just past a shallow inside corner had both
    /// their ends clear of the part and cut more than a millimetre into it between them.
    #[test]
    fn lead_arcs_do_not_cut_into_the_part_beside_an_inside_corner() {
        // a block with a shallow V in its top edge
        let part = Chain { pts: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [20.0, 22.0], [0.0, 30.0]], closed: true };
        let field = Field::new(&[&part], 3.0, RESOLUTION).unwrap();
        let path = oriented(field.contours(3.0).remove(0), false);
        let n = path.pts.len();
        // the point of the path in the V: its lowest above the middle of the block
        let k = (0..n).filter(|k| (path.pts[*k][0] - 20.0).abs() < 1.0 && path.pts[*k][1] > 15.0).min_by(|a, b| path.pts[*a][1].total_cmp(&path.pts[*b][1])).unwrap();
        let len = (path.pts[(k + 1) % n][0] - path.pts[k][0]).hypot(path.pts[(k + 1) % n][1] - path.pts[k][1]);
        assert!(len > 10.0, "{len}");
        let far = |q: [f64; 2]| (0..5).map(|i| seg_dist2(q, part.pts[i], part.pts[(i + 1) % 5])).fold(f64::MAX, f64::min).sqrt();
        let near = Off { field: &field, chains: &[&part], reach: 3.0, outside: true };
        // (the ends of arcs of the full 6 mm are clear of the part at a place, which is all that used to be asked)
        let ends_clear = |start: [f64; 2], dir: [f64; 2]| far(arcs_at(start, dir, 6.0).from) > 3.0 && far(arcs_at(start, dir, 6.0).to) > 3.0;
        // Half a millimetre past it there is no room for arcs at all: those of 6 mm cut 1.3 mm into the other
        // side of the V, and the smallest that are tried, of 1.5 mm, still 0.07 mm.
        let (start, dir) = place_on(&path, k, 0.5 / len);
        assert!(ends_clear(start, dir));
        assert_eq!(lead_arcs(start, dir, 6.0, &near, 3.0), None);
        // Two millimetres past it arcs of 6 mm cut 0.3 mm into the other side, and those of 3 mm are clear.
        let (start, dir) = place_on(&path, k, 2.0 / len);
        assert!(ends_clear(start, dir));
        let (l, halved) = lead_arcs(start, dir, 6.0, &near, 3.0).unwrap();
        assert_eq!(halved, 1, "arcs of the full 6 mm cut into the part");
        let radius = (l.from[0] - l.centre[0]).hypot(l.from[1] - l.centre[1]);
        let a = (l.from[1] - l.centre[1]).atan2(l.from[0] - l.centre[0]);
        for i in 0..=400 {
            let t = a + std::f64::consts::PI * i as f64 / 400.0;
            let q = [l.centre[0] + radius * t.cos(), l.centre[1] + radius * t.sin()];
            assert!(far(q) > 3.0 - 0.03, "{} at {q:?} with arcs of {radius}", far(q));
        }
        // Every place along the two sides of the V, a quarter of a millimetre apart: whatever arcs are made
        // there keep off the part, and so does the way straight back across between their ends.
        for seg in [(k + n - 1) % n, k] {
            let len = (path.pts[(seg + 1) % n][0] - path.pts[seg][0]).hypot(path.pts[(seg + 1) % n][1] - path.pts[seg][1]);
            for step in 1..(len / 0.25) as usize {
                let (start, dir) = place_on(&path, seg, step as f64 * 0.25 / len);
                let Some((l, _)) = lead_arcs(start, dir, 6.0, &near, 3.0) else { continue };
                let radius = (l.from[0] - l.centre[0]).hypot(l.from[1] - l.centre[1]);
                let a = (l.from[1] - l.centre[1]).atan2(l.from[0] - l.centre[0]);
                let round = (0..=400).map(|i| far([l.centre[0] + radius * (a + std::f64::consts::PI * i as f64 / 400.0).cos(), l.centre[1] + radius * (a + std::f64::consts::PI * i as f64 / 400.0).sin()])).fold(f64::MAX, f64::min);
                let across = (0..=400).map(|i| far([l.to[0] + (l.from[0] - l.to[0]) * i as f64 / 400.0, l.to[1] + (l.from[1] - l.to[1]) * i as f64 / 400.0])).fold(f64::MAX, f64::min);
                assert!(round > 3.0 - 0.03 && across > 3.0 - 0.03, "{round} {across} with arcs of {radius} at {start:?}");
            }
        }
        // in the middle of a long straight, where a path begins if nothing else is said, they are as they were
        let long = longest_straight(&path);
        let (start, dir) = place_on(&path, long, 0.5);
        assert_eq!(lead_arcs(start, dir, 6.0, &near, 3.0).unwrap().1, 0);
        // and inside an outline, which a tool goes round the other way: in a hole 40 mm across there is room for
        // arcs of 6 mm, and the tool on them keeps inside the hole and off its wall
        let hole = Chain { pts: (0..180).map(|i| [20.0 * (i as f64 * 2.0).to_radians().cos(), 20.0 * (i as f64 * 2.0).to_radians().sin()]).collect(), closed: true };
        let field = Field::new(&[&hole], 3.0, RESOLUTION).unwrap();
        let path = oriented(field.contours(-3.0).remove(0), true);
        let (start, dir) = place_on(&path, longest_straight(&path), 0.5);
        let near = Off { field: &field, chains: &[&hole], reach: 3.0, outside: false };
        let (l, halved) = lead_arcs(start, dir, 6.0, &near, 3.0).unwrap();
        assert_eq!(halved, 0);
        assert!(l.from[0].hypot(l.from[1]) < 17.0 && l.centre[0].hypot(l.centre[1]) < 17.0 && l.to[0].hypot(l.to[1]) < 17.0, "{l:?}");
        // (arcs of 20 mm have no room in it: they are made smaller, as they always were)
        assert!(lead_arcs(start, dir, 20.0, &near, 3.0).is_some_and(|(_, halved)| halved > 0));
        // a tool on the wrong side of an outline is not clear of it, however far from it
        assert!(near.clear([0.0, 0.0], 3.0) && !near.clear([25.0, 0.0], 3.0) && !near.clear([500.0, 0.0], 3.0));
        // (nor however little is wanted, as for the point of a chamfer cutter: less than the map can tell apart)
        let ring = |radius: f64| (0..360).map(move |a| [radius * (a as f64).to_radians().cos(), radius * (a as f64).to_radians().sin()]);
        assert!(ring(20.03).all(|q| !near.clear(q, 0.04)) && ring(19.9).all(|q| near.clear(q, 0.04)));
        let near = Off { outside: true, ..near };
        assert!(!near.clear([0.0, 0.0], 3.0) && near.clear([25.0, 0.0], 3.0) && near.clear([500.0, 0.0], 3.0) && !near.clear([22.9, 0.0], 3.0) && near.clear([23.0, 0.0], 3.0));
        assert!(ring(19.97).all(|q| !near.clear(q, 0.04)) && ring(20.1).all(|q| near.clear(q, 0.04)));
    }

    /// Between one pass and the next the tool goes straight back across at depth, from where it lifted off to
    /// where it comes down. Nothing of the part is to stand in its way there: a boss in the middle of the
    /// lead arcs' circle is clear of the arcs themselves, all the way round, and right in the way of that.
    #[test]
    fn lead_arcs_are_not_made_round_a_boss_the_tool_would_cross_between_them() {
        let block = Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 30.0], [0.0, 30.0]], closed: true };
        // a boss 2 mm square, 15 mm off the middle of the block's top edge
        let boss = Chain { pts: vec![[29.0, 44.0], [31.0, 44.0], [31.0, 46.0], [29.0, 46.0]], closed: true };
        let field = Field::new(&[&block, &boss], 3.0, RESOLUTION).unwrap();
        let near = Off { field: &field, chains: &[&block, &boss], reach: 3.0, outside: true };
        // Arcs of 12 mm from the middle of the top edge have the boss in the middle of their circle: 10 mm and
        // more from the tool all the way round, and under it as it goes back across. Arcs of 6 mm have it at
        // the far side of their circle, 12 mm out from the path, where room is wanted as it always was. Arcs of
        // 3 mm are clear of it.
        let (start, dir) = ([30.0, 33.0], [1.0, 0.0]);
        let round = arcs_at(start, dir, 12.0);
        assert!((0..=64).all(|k| near.clear([round.centre[0] + 12.0 * (k as f64 * std::f64::consts::TAU / 64.0).cos(), round.centre[1] + 12.0 * (k as f64 * std::f64::consts::TAU / 64.0).sin()], 3.0)));
        assert_eq!(lead_arcs(start, dir, 12.0, &near, 3.0).map(|(l, halved)| (l.centre, halved)), Some(([30.0, 36.0], 2)));
        // with no boss there, they are as big as was asked
        let field = Field::new(&[&block], 3.0, RESOLUTION).unwrap();
        assert_eq!(lead_arcs(start, dir, 12.0, &Off { field: &field, chains: &[&block], reach: 3.0, outside: true }, 3.0).map(|(_, halved)| halved), Some(0));
    }

    /// A lead put where the tool comes down off the stock does not touch the part anywhere, by so much as
    /// the map of distances is coarse (a fifth of a millimetre here). The place chosen is the nearest of
    /// several as good, and that is often the last one before the lead would run into some other corner: here
    /// an ear at the end of the block's top edge, which the lead-in of the nearest place passes over. Of a
    /// path the control moves off the outline, the map says nothing at all out where the tool is, since it
    /// reaches no further than the path.
    #[test]
    fn a_lead_put_somewhere_else_does_not_touch_another_corner_of_the_part() {
        // A tall block with an ear at the left end of its top edge, and its bottom right corner cut off so that
        // its left side is the longest straight: a path round it begins half way up that side. The stock is
        // flush with the top of the ear and 20 mm thick on the other three sides: the only places in the open
        // are along the top, and the nearest of them to where the path would begin is beside the ear.
        let part = Chain { pts: vec![[0.0, 0.0], [50.0, 0.0], [60.0, 10.0], [60.0, 80.0], [6.0, 80.0], [3.0, 82.0], [0.0, 80.0]], closed: true };
        let g = Geometry { chains: vec![part.clone()], ..Default::default() };
        let bare = Open { stock: ([-20.0, -20.0], [80.0, 82.0]), r: 3.0, ..Default::default() };
        let far = |q: [f64; 2]| (0..part.pts.len()).map(|i| seg_dist2(q, part.pts[i], part.pts[(i + 1) % part.pts.len()])).fold(f64::MAX, f64::min).sqrt();
        let along = |a: [f64; 2], b: [f64; 2]| (0..=400).map(|k| far([a[0] + (b[0] - a[0]) * k as f64 / 400.0, a[1] + (b[1] - a[1]) * k as f64 / 400.0])).fold(f64::MAX, f64::min);
        let op = Op { depth: 5.0, ..contour() };
        // with nothing known of the stock the path begins half way up the left side, in the thick of it
        let usual = plan_for(&op, &g, None, None);
        assert!((usual.paths[0].pts[0][0] + 3.0).abs() < 0.05 && (usual.paths[0].pts[0][1] - 40.0).abs() < 0.5 && bare.gap(usual.leads[0].unwrap().from) < -3.0, "{:?}", usual.paths[0].pts[0]);
        // (With the radius allowed for in the program the path goes round the tip of the ear, 3 mm off it, and
        // beginning up there is best of all, with the most room. So for the lead arcs something stands over the
        // ear, a clamp say, that keeps the tool from coming down any further left than 4.3.)
        let over = plan_for(&op, &g, None, Some(&bare));
        assert!((over.paths[0].pts[0][0] - 3.0).abs() < 1.0 && (over.paths[0].pts[0][1] - 85.0).abs() < 0.1 && bare.gap(over.leads[0].unwrap().from) > 2.0, "{:?}", over.paths[0].pts[0]);
        let open = Open { held: vec![([-1e9, 75.0], [4.3, 1e9])], ..bare.clone() };
        // lead arcs
        let p = plan_for(&op, &g, None, Some(&open));
        let (l, start) = (p.leads[0].unwrap(), p.paths[0].pts[0]);
        assert!(open.gap(l.from) >= 0.0 && open.gap(l.to) >= 0.0 && (start[1] - 83.0).abs() < 0.05 && start[0] > 6.0, "{l:?} {start:?}");
        let a = (l.from[1] - l.centre[1]).atan2(l.from[0] - l.centre[0]);
        let nearest = (0..=400).map(|k| far([l.centre[0] + 3.0 * (a + std::f64::consts::PI * k as f64 / 400.0).cos(), l.centre[1] + 3.0 * (a + std::f64::consts::PI * k as f64 / 400.0).sin()])).fold(f64::MAX, f64::min);
        assert!(nearest > 3.0 - 0.03 && along(l.to, l.from) > 3.0 - 0.03, "{nearest} {}", along(l.to, l.from));
        // (and no further along the edge than it need be: the first place the ear is out of reach of)
        assert!(start[0] < 9.0, "{start:?}");
        // The control's straight moves, the path being the outline itself. Such a path would begin half way down
        // the right side (it is begun once for lead arcs, which leaves the left side in two halves, and then
        // again). The ear is at the right end of the top edge and taller, the stock flush with its top, and the
        // moves 13 mm long, to have their ends above it: the nearest place the control may begin at is 6 mm
        // short of the ear, and from there the move off the path would go 2 mm deep through the ear's tip.
        let part = Chain { pts: vec![[0.0, 0.0], [50.0, 0.0], [60.0, 10.0], [60.0, 80.0], [57.0, 89.0], [54.0, 80.0], [0.0, 80.0]], closed: true };
        let g = Geometry { chains: vec![part.clone()], ..Default::default() };
        let bare = Open { stock: ([-20.0, -20.0], [80.0, 89.0]), r: 3.0, ..Default::default() };
        let far = |q: [f64; 2]| (0..part.pts.len()).map(|i| seg_dist2(q, part.pts[i], part.pts[(i + 1) % part.pts.len()])).fold(f64::MAX, f64::min).sqrt();
        let along = |a: [f64; 2], b: [f64; 2]| (0..=400).map(|k| far([a[0] + (b[0] - a[0]) * k as f64 / 400.0, a[1] + (b[1] - a[1]) * k as f64 / 400.0])).fold(f64::MAX, f64::min);
        let op = Op { comp: CutComp::Control, lead: 13.0, ..op };
        let usual = plan_for(&op, &g, None, None);
        assert!((usual.paths[0].pts[0][0] - 60.0).abs() < 0.05 && (usual.paths[0].pts[0][1] - 45.0).abs() < 0.5, "{:?}", usual.paths[0].pts[0]);
        // (6 mm short of the ear the move off the path is not clear of it)
        assert!(along([48.0, 83.0], [61.0, 93.0]) < 1.0, "{}", along([48.0, 83.0], [61.0, 93.0]));
        let p = plan_for(&op, &g, None, Some(&bare));
        let ((from, to), start) = (p.comp_leads[0].unwrap(), p.paths[0].pts[0]);
        assert!(bare.gap(from) >= 0.0 && bare.gap(to) >= 0.0 && (start[1] - 80.0).abs() < 0.05 && start[0] > 42.0 && start[0] < 44.4, "{from:?} {to:?} {start:?}");
        let on = [start[0], start[1] + 3.0];
        let nearest = along(from, on).min(along(on, to)).min(along(to, from));
        assert!(nearest > 3.0 - 0.03, "{nearest}");
    }

    /// A plate 44 by 60 in stock that stands 28 mm off it at its left and right and 8 mm at its front and back
    /// (two specks are drawn out at the sides, for the stock to be as wide), and a contour round it with lead
    /// arcs of 10 mm. With the part, the stock's corners.
    fn narrow_plate() -> (Job, Op, ([f64; 2], [f64; 2]), ([f64; 3], [f64; 3])) {
        let speck = |x: f64| Chain { pts: vec![[x, 30.0], [x + 0.1, 30.0], [x + 0.1, 30.1]], closed: true };
        let g = Geometry { chains: vec![Chain { pts: vec![[0.0, 0.0], [44.0, 0.0], [44.0, 60.0], [0.0, 60.0]], closed: true }, speck(-20.0), speck(63.9)], ..Default::default() };
        let mut j = Job { geometry: g, ..Default::default() };
        j.stock = StockDef { side: 8.0, top: 0.0, bottom: 0.0, thickness: 20.0, ..Default::default() };
        j.place();
        let part = bounds_of(j.geometry.chains[0].pts.iter().copied()).unwrap();
        let (lo, hi) = j.stock_box.unwrap();
        assert!((part.0[0] - lo[0] - 28.0).abs() < 1e-6 && (hi[0] - part.1[0] - 28.0).abs() < 1e-6 && (part.0[1] - lo[1] - 8.0).abs() < 1e-6 && (hi[1] - part.1[1] - 8.0).abs() < 1e-6 && (hi[2] - lo[2] - 20.0).abs() < 1e-6, "{part:?} in {lo:?} {hi:?}");
        (j, Op { chains: vec![0], tool: 1, diameter: 6.0, depth: 12.0, step_down: 4.0, lead: 10.0, ..Op::new(OpKind::Contour) }, part, (lo, hi))
    }

    /// Every place the middle of the tool is at on a lead: down its arcs or its straight moves and back across.
    fn lead_places(p: &Plan) -> Vec<[f64; 2]> {
        let start = p.paths[0].pts[0];
        match (p.leads[0], p.comp_leads.first().copied().flatten()) {
            (Some(l), _) => Way { from: l.from, on: start, to: l.to, arcs: true }.places(0.05),
            (None, Some((from, to))) => Way { from, on: start, to, arcs: false }.places(0.05),
            _ => panic!("no lead"),
        }
    }

    /// The vise of the machine itself (Machine, A vise) is none of the job's holding devices, and its jaws
    /// stand against the front and the back of the stock: just where the tool would be off the stock on those
    /// two sides. A contour that goes down below their tops does not begin there.
    #[test]
    fn a_contour_does_not_come_down_on_the_jaws_of_the_machines_own_vise() {
        let (j, op, part, (lo, hi)) = narrow_plate();
        // with no vise the path begins at the front or the back, where its arcs come down 2 mm off the stock:
        // at its sides, where it would begin otherwise, they are 15 mm in over it
        let usual = plan(&op, &j.geometry);
        assert!(gap(&j, usual.leads[0].unwrap().from) < -10.0);
        let free = plan_oriented(&op, &j, None);
        let (l, begun) = (free.leads[0].unwrap(), free.paths[0].pts[0]);
        assert!(gap(&j, l.from) >= 1.9 && gap(&j, l.to) >= 1.9 && ((begun[1] - part.0[1] + 3.0).abs() < 0.05 || (begun[1] - part.1[1] - 3.0).abs() < 0.05), "{l:?} {begun:?}");
        // in the machine's vise, its jaws 10 mm up the 20 mm of stock and the cut 12 mm deep: there the tool
        // would come down 2 mm into the top of a jaw. Nowhere else is open, and it begins where it always did.
        let mut vised = j.clone();
        vised.machine = Machine { on: true, vice: true, grip: 10.0, ..Default::default() };
        let jaws = vised.vice_boxes();
        assert!(jaws.len() == 3 && jaws[0].2[1] == lo[1] && jaws[1].1[1] == hi[1] && (jaws[0].2[2] - (hi[2] - 10.0)).abs() < 1e-9, "{jaws:?}");
        let open = Open::of(&vised, &op).unwrap();
        assert!(open.held.len() == 2 && open.behind.len() == 2 && open.held_at(l.from) && open.held_at(l.to), "{open:?}");
        // Nothing out in front of a jaw is open, nor out behind the other, nor cornerwise past the end of the
        // stock in front of one: the rest of the vise is there. Beside the stock, between the two, is. (Places
        // the jaws themselves do not reach, 35 mm and more beyond them, and well inside the machine's travel.)
        let (mid, (low, high)) = ((lo[0] + hi[0]) / 2.0, open.travel.unwrap());
        let places = [[mid, lo[1] - 60.0], [mid, hi[1] + 60.0], [hi[0] + 40.0, lo[1] - 60.0], [hi[0] + 60.0, (lo[1] + hi[1]) / 2.0]];
        assert!(places.iter().all(|q| q[0] > low[0] + 50.0 && q[0] < high[0] - 50.0 && q[1] > low[1] + 50.0 && q[1] < high[1] - 50.0 && !open.held.iter().any(|(a, b)| q[0] > a[0] && q[0] < b[0] && q[1] > a[1] && q[1] < b[1])));
        assert!(open.held_at(places[0]) && open.held_at(places[1]) && open.held_at(places[2]) && !open.held_at(places[3]));
        assert_eq!(plan_oriented(&op, &vised, None), usual);
        // a cut that stops above the jaws begins as it would with no vise
        let shallow = Op { depth: 5.0, ..op.clone() };
        assert!(Open::of(&vised, &shallow).unwrap().held.is_empty());
        assert_eq!(plan_oriented(&shallow, &vised, None), plan_oriented(&shallow, &j, None));
        assert_ne!(plan_oriented(&shallow, &vised, None), plan(&shallow, &j.geometry));
    }

    /// A lead is not put where the machine does not travel: a job that fitted its machine fits it still.
    #[test]
    fn a_contour_does_not_begin_where_the_machine_does_not_travel() {
        let (j, op, _, (lo, hi)) = narrow_plate();
        let free = plan_oriented(&op, &j, None);
        let front = free.paths[0].pts[0][1] < (lo[1] + hi[1]) / 2.0;
        // the stock 2 mm from the end of the Y travel, at the side the path begins on: its arcs come down 5 mm off the stock
        let mut short = j.clone();
        short.machine = Machine { on: true, stock_at: [300.0, if front { 2.0 } else { 400.0 - (hi[1] - lo[1]) - 2.0 }], ..Default::default() };
        let (low, high) = short.envelope().unwrap();
        assert!(lead_places(&free).iter().any(|q| q[1] < low[1] || q[1] > high[1]));
        let p = plan_oriented(&op, &short, None);
        // it begins at the other side, in the open still, and all of its lead is where the machine can go
        assert!((p.paths[0].pts[0][1] < (lo[1] + hi[1]) / 2.0) != front && gap(&j, p.leads[0].unwrap().from) >= 1.9, "{:?}", p.paths[0].pts[0]);
        assert!(lead_places(&p).iter().all(|q| q[0] > low[0] && q[0] < high[0] && q[1] > low[1] && q[1] < high[1]));
        short.ops = vec![op.clone()];
        assert!(!post(&short).notes.iter().any(|n| n.contains("travel")), "{:?}", post(&short).notes);
        // (with the stock in the middle of the table it begins where it did)
        let mut roomy = j.clone();
        roomy.machine = Machine { on: true, ..Default::default() };
        assert_eq!(plan_oriented(&op, &roomy, None), free);
    }

    /// A lead is looked along all the way for what holds the stock, not at its ends alone: arcs bigger than a
    /// block against the stock is wide have their ends out beyond it, and the way back between them too, and
    /// go straight across it. And where arcs as big as were asked for would go across something, smaller ones
    /// that do not are made.
    #[test]
    fn a_lead_does_not_go_across_what_holds_the_stock() {
        // A plate 40 mm deep, 180 long at its front and 200 at its back (so that by the drawing alone its path
        // begins half way along the back), with 8 mm of stock in front of it and 60 mm on its other sides:
        // more than arcs of 30 mm reach out past, even from a corner.
        let part = Chain { pts: vec![[10.0, 0.0], [190.0, 0.0], [200.0, 40.0], [0.0, 40.0]], closed: true };
        let g = Geometry { chains: vec![part], ..Default::default() };
        let bare = Open { stock: ([-60.0, -8.0], [260.0, 100.0]), r: 3.0, ..Default::default() };
        let op = Op { depth: 5.0, lead: 30.0, ..contour() };
        let usual = plan_for(&op, &g, None, None);
        assert!((usual.paths[0].pts[0][1] - 43.0).abs() < 0.05 && bare.gap(usual.leads[0].unwrap().from) < -20.0, "{:?}", usual.paths[0].pts[0]);
        // with nothing against the stock the path begins along the front, where the arcs come down 22 mm off it
        let free = plan_for(&op, &g, None, Some(&bare));
        let (l, begun) = (free.leads[0].unwrap(), free.paths[0].pts[0]);
        assert!((begun[1] + 3.0).abs() < 0.05 && bare.gap(l.from) > 21.9 && bare.gap(l.to) > 21.9, "{begun:?} {l:?}");
        // a block 20 mm wide against the front of the stock, all the way along, grown by the tool: the ends of
        // those arcs are out past it, the place the path begins is short of it, and so is all the way back
        let blocked = Open { held: vec![([-63.05, -28.0 - 3.05], [263.05, -8.0 + 3.05])], ..bare.clone() };
        assert!(!blocked.held_at(l.from) && !blocked.held_at(l.to) && !blocked.held_at(begun) && (0..=40).all(|k| !blocked.held_at([l.to[0] + (l.from[0] - l.to[0]) * k as f64 / 40.0, l.to[1] + (l.from[1] - l.to[1]) * k as f64 / 40.0])));
        assert!(lead_places(&free).iter().any(|q| blocked.held_at(*q)));
        // nowhere else can the tool come down off the stock: the path begins where it always did
        assert_eq!(plan_for(&op, &g, None, Some(&blocked)), usual);
        // Two blocks, with 40 mm between them in front of the middle of the part (so grown). Arcs of 30 mm are
        // 60 mm from end to end, and would go across one block or the other wherever they began; arcs of 15 mm,
        // begun within 5 mm of the middle, go between the two. The path begins there, with those.
        let between = Open { held: vec![([-63.05, -31.05], [80.0, -4.95]), ([120.0, -31.05], [263.05, -4.95])], ..bare.clone() };
        let p = plan_for(&op, &g, None, Some(&between));
        let (l, begun) = (p.leads[0].unwrap(), p.paths[0].pts[0]);
        assert!((begun[1] + 3.0).abs() < 0.05 && begun[0] > 95.0 && begun[0] < 105.0 && (l.from[1] + 18.0).abs() < 0.05 && between.gap(l.from) >= 6.9 && between.gap(l.to) >= 6.9, "{begun:?} {l:?}");
        assert!(lead_places(&p).iter().all(|q| !between.held_at(*q)));
    }

    /// Behind a clamp is behind it whether or not its box reaches the very edge of the stock: one that stops
    /// short of the edge by less than a tool could pass has its heel and its stud out there all the same. And
    /// round a bar, behind is out from the middle of the bar, whichever way that is.
    #[test]
    fn nothing_is_open_behind_a_clamp_that_stops_short_of_the_stocks_edge() {
        // a plate 40 by 80 with 15 mm of stock all round it; lead arcs of 20 mm, which come down 5 mm off the stock
        let part = Chain { pts: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 80.0], [0.0, 80.0]], closed: true };
        let g = Geometry { chains: vec![part], ..Default::default() };
        let bare = Open { stock: ([-15.0, -15.0], [55.0, 95.0]), r: 3.0, ..Default::default() };
        let op = Op { depth: 5.0, lead: 20.0, ..contour() };
        let usual = plan_for(&op, &g, None, None);
        assert_eq!(plan_for(&op, &g, None, Some(&bare)), usual);
        assert!((usual.paths[0].pts[0][1] - 40.0).abs() < 0.5, "{:?}", usual.paths[0].pts[0]);
        // a clamp on the stock beside the middle of each long side, 6 mm wide and 20 mm long, a millimetre short
        // of the stock's edge: each with the tool's radius added all round
        let clamp = |x: f64| ([x - 3.05, 30.0 - 3.05], [x + 6.0 + 3.05, 50.0 + 3.05]);
        let zones = vec![clamp(-14.0), clamp(48.0)];
        let clamped = Open { held: zones.clone(), behind: zones.clone(), ..bare.clone() };
        // out past the stock behind one, however far, is not open; beside it is
        assert!(clamped.held_at([-23.0, 40.0]) && clamped.held_at([-500.0, 40.0]) && clamped.held_at([63.0, 31.0]) && !clamped.held_at([-23.0, 20.0]) && !clamped.held_at([63.0, 60.0]) && !clamped.held_at([20.0, 120.0]));
        // (looked at along a move, everything is as much bigger as half the way from one look to the next)
        assert!(!clamped.in_the_way([-10.0, 26.9], 0.0) && clamped.in_the_way([-10.0, 26.9], 0.1) && !clamped.in_the_way([-23.0, 26.9], 0.0) && clamped.in_the_way([-23.0, 26.9], 0.1));
        // One 7 mm in from the edge, which the 6 mm tool can pass outside of over the stock, has nothing behind
        // it. One 4.5 mm in, which it cannot, has.
        let zone = |x: f64| vec![([x - 3.05, 26.95], [x + 6.0 + 3.05, 53.05])];
        let (inboard, nearer) = (Open { held: zone(-8.0), behind: zone(-8.0), ..bare.clone() }, Open { held: zone(-10.5), behind: zone(-10.5), ..bare.clone() });
        assert!(!inboard.held_at([-23.0, 40.0]) && nearer.held_at([-23.0, 40.0]) && !nearer.held_at([-23.0, 20.0]));
        // where the path would begin, the way back across from one pass to the next is out behind a clamp
        let was = usual.leads[0].unwrap();
        assert!(clamped.held_at([(was.from[0] + was.to[0]) / 2.0, (was.from[1] + was.to[1]) / 2.0]) && !clamped.held_at(was.from) && !clamped.held_at(was.to) && !clamped.held_at(usual.paths[0].pts[0]));
        let p = plan_for(&op, &g, None, Some(&clamped));
        let l = p.leads[0].unwrap();
        // it begins somewhere else: the tool still comes down off the stock, and nowhere along its lead is it
        // by a clamp or out behind one
        assert!(p != usual && clamped.gap(l.from) >= 4.9 && clamped.gap(l.to) >= 4.9, "{:?} {l:?}", p.paths[0].pts[0]);
        for q in lead_places(&p) {
            assert!(!clamped.held_at(q) && !((q[0] < -15.0 || q[0] > 55.0) && q[1] > 26.95 && q[1] < 53.05), "{q:?}");
        }
        // a round bar 60 mm across with a strap over its rim, half way between two of the axes
        let strap = ([15.0 - 3.05, 15.0 - 3.05], [35.0 + 3.05, 35.0 + 3.05]);
        let bar = Open { stock: ([-30.0, -30.0], [30.0, 30.0]), bar: Some(([0.0, 0.0], 30.0)), r: 3.0, held: vec![strap], behind: vec![strap], ..Default::default() };
        assert!(bar.held_at([25.0, 25.0]) && bar.held_at([60.0, 60.0]) && bar.held_at([400.0, 390.0]) && bar.held_at([50.0, 30.0]));
        assert!(!bar.held_at([60.0, 0.0]) && !bar.held_at([0.0, 60.0]) && !bar.held_at([-60.0, -60.0]) && !bar.held_at([60.0, -10.0]));
        // (out from the middle of the bar, that is, not square to the box round it: this is level with the strap, and not behind it)
        assert!(!bar.held_at([60.0, 12.0]) && !bar.held_at([12.0, 60.0]));
    }

    /// What a job says of what holds its stock: a block the stock sits against is kept as far from as a
    /// clamp is, with nothing behind it; and of the same part at several stations it says nothing at all,
    /// the one program being run at each, with something else beside the part at each.
    #[test]
    fn what_a_job_says_is_in_the_way_of_a_lead() {
        let mut j = turned_cube();
        j.hold_clear = 2.0;
        let (lo, _) = j.stock_box.unwrap();
        j.clamps.push(Clamp { name: "stop".into(), fixture: true, at: [lo[0] - 20.0, lo[1]], size: [20.0, 10.0], height: -10.0, drop: 30.0, ..Default::default() });
        let open = Open::of(&j, &contour()).unwrap();
        // the tool's 3 mm, the 2 mm tools are to keep away, and a twentieth
        assert_eq!((open.held.len(), open.behind.len(), open.travel), (1, 0, None));
        assert!((open.held[0].0[0] - (lo[0] - 20.0 - 5.05)).abs() < 1e-9 && (open.held[0].1[1] - (lo[1] + 10.0 + 5.05)).abs() < 1e-9, "{:?}", open.held);
        assert!(open.held_at([lo[0] - 24.0, lo[1] + 14.0]) && !open.held_at([lo[0] - 200.0, lo[1] + 5.0]));
        // (one the cut stops above is in nobody's way)
        assert!(Open::of(&j, &Op { depth: 5.0, ..contour() }).unwrap().held.is_empty());
        // the same part at two stations of a plate, 200 mm apart
        let j = turned_cube();
        let moved = plan_oriented(&contour(), &j, None);
        assert_ne!(moved, plan(&contour(), &j.geometry));
        let mut many = j.clone();
        let k = many.add_fixture_model("Plate", crate::cam::fixture::Solid::new(mesh::Mesh { tris: crate::cam::fixture::tests::block([0.0, 0.0, 0.0], [300.0, 60.0, 10.0]), face: Vec::new() }, "plate.stl").unwrap());
        // (the plate alone, which the cut stops above, changes nothing)
        assert_eq!(plan_oriented(&contour(), &many, None), moved);
        many.clamps[k].shape.as_mut().unwrap().set_stations_across(&[[200.0, 0.0]]);
        assert_eq!(many.stations_posted().0.len(), 2);
        assert_eq!(Open::of(&many, &contour()), None);
        assert_eq!(plan_oriented(&contour(), &many, None), plan(&contour(), &many.geometry));
    }

    /// Where stock stands well off a part all round there is nowhere to come down in the open, and nothing is
    /// measured against the part to find that out: a contour is planned as quickly as it was before stock was
    /// looked at. (Measuring a lead against the outline itself is slow, and a path is tried at a thousand
    /// places and more: on a part of some thousands of lines that came to seconds.)
    #[test]
    fn a_part_deep_in_its_stock_costs_nothing_to_look_round() {
        let part = Chain { pts: (0..3600).map(|i| [100.0 * (i as f64 * 0.1).to_radians().cos(), 100.0 * (i as f64 * 0.1).to_radians().sin()]).collect(), closed: true };
        let g = Geometry { chains: vec![part], ..Default::default() };
        let op = Op { depth: 5.0, ..contour() };
        let measured = |open: Option<&Open>| {
            MEASURED.with(|m| m.set(0));
            let p = plan_for(&op, &g, None, open);
            (p, MEASURED.with(|m| m.get()))
        };
        let (plain, once) = measured(None);
        // stock 30 mm off the part all round: nowhere is the tool off it
        let deep = Open { stock: ([-130.0, -130.0], [130.0, 130.0]), r: 3.0, ..Default::default() };
        let (looked, twice) = measured(Some(&deep));
        assert_eq!((&plain.paths[0].pts, &plain.leads), (&looked.paths[0].pts, &looked.leads));
        // (the lead where the path usually begins is made twice over: once to see how good a place it is)
        assert!(once > 0 && once < 200 && twice <= 2 * once, "{once} {twice}");
        // stock flush with the part at its right: the places that might do are measured, and no others
        let flush = Open { stock: ([-130.0, -130.0], [100.0, 130.0]), r: 3.0, ..Default::default() };
        let (moved, thrice) = measured(Some(&flush));
        assert!(moved.paths[0].pts[0][0] > 100.0 && flush.gap(moved.leads[0].unwrap().from) >= 0.0, "{:?}", moved.paths[0].pts[0]);
        assert!(thrice < 40 * once, "{once} {thrice}");
    }
}
