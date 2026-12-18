//! Collision detection for the whole job, in one place. The posted program is
//! followed move by move, rapids and all, with the stock cut away as it goes,
//! and everything that moves (the cutter, its shank, its holder) is checked
//! against everything that does not (the stock that is left, and whatever
//! holds it). What holds the stock is also checked against the stock and
//! against itself. The checks the post makes as it writes (the part cut into,
//! the machine's head and travel) are gathered in with the rest, so that every
//! collision the program knows of is in one list.

use super::{Job, Posted};
use crate::gcode::interp::MoveKind;
use serde::{Deserialize, Serialize};

/// Whether collisions are looked for, and what is done about them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Collide {
    pub on: bool,
    /// While there are collisions, the program is not saved or sent.
    pub hold: bool,
    /// Collisions are avoided where they can be: the toolpath is changed so that it keeps clear.
    pub avoid: bool,
}

impl Default for Collide {
    fn default() -> Self {
        Self { on: true, hold: true, avoid: true }
    }
}

/// The parts of a line that lie outside every one of some boxes, seen from above. `None` when the line
/// touches none of them and is to be left as it is. A closed line that is cut comes back as open pieces.
pub fn outside(pts: &[[f64; 2]], closed: bool, boxes: &[([f64; 2], [f64; 2])]) -> Option<Vec<Vec<[f64; 2]>>> {
    let lifted: Vec<[f64; 3]> = pts.iter().map(|p| [p[0], p[1], 0.0]).collect();
    let tall: Vec<([f64; 2], [f64; 2], f64)> = boxes.iter().map(|b| (b.0, b.1, f64::MAX)).collect();
    outside3(&lifted, closed, &tall).map(|pieces| pieces.into_iter().map(|p| p.into_iter().map(|q| [q[0], q[1]]).collect()).collect())
}

/// The same for a line that rises and falls: a stretch of it is inside a box only where it is over the
/// box and lower than the box's top (the third number).
pub fn outside3(pts: &[[f64; 3]], closed: bool, boxes: &[([f64; 2], [f64; 2], f64)]) -> Option<Vec<Vec<[f64; 3]>>> {
    if pts.len() < 2 || boxes.is_empty() {
        return None;
    }
    let n = pts.len();
    let count = if closed { n } else { n - 1 };
    let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
    let mut piece: Vec<[f64; 3]> = Vec::new();
    let mut cut = false;
    for i in 0..count {
        let (a, b) = (pts[i], pts[(i + 1) % n]);
        // the stretches of this move that are inside a box, as shares of its length
        let mut inside: Vec<(f64, f64)> = Vec::new();
        for (lo, hi, top) in boxes {
            if a[2].min(b[2]) >= *top - 1e-9 {
                continue;
            }
            let (mut t0, mut t1) = (0.0f64, 1.0f64);
            let mut misses = false;
            for k in 0..2 {
                let d = b[k] - a[k];
                if d.abs() < 1e-12 {
                    if a[k] <= lo[k] || a[k] >= hi[k] {
                        misses = true;
                    }
                } else {
                    let (mut u, mut v) = ((lo[k] - a[k]) / d, (hi[k] - a[k]) / d);
                    if u > v {
                        std::mem::swap(&mut u, &mut v);
                    }
                    t0 = t0.max(u);
                    t1 = t1.min(v);
                }
            }
            if !misses && t1 - t0 > 1e-9 {
                inside.push((t0, t1));
            }
        }
        inside.sort_by(|x, y| x.0.total_cmp(&y.0));
        let at = |t: f64| [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t);
        let mut from = 0.0;
        let keep = |u: f64, v: f64, piece: &mut Vec<[f64; 3]>, ends: bool, out: &mut Vec<Vec<[f64; 3]>>| {
            if v - u > 1e-9 {
                let (p, q) = (at(u), at(v));
                if piece.last().is_none_or(|l| (l[0] - p[0]).hypot(l[1] - p[1]) > 1e-9) {
                    if piece.len() > 1 {
                        out.push(std::mem::take(piece));
                    }
                    piece.clear();
                    piece.push(p);
                }
                piece.push(q);
            }
            if ends && piece.len() > 1 {
                out.push(std::mem::take(piece));
            } else if ends {
                piece.clear();
            }
        };
        for (u, v) in inside {
            cut = true;
            if u > from {
                keep(from, u, &mut piece, true, &mut out);
            } else if piece.len() > 1 {
                out.push(std::mem::take(&mut piece));
            } else {
                piece.clear();
            }
            from = from.max(v);
        }
        if from < 1.0 {
            keep(from, 1.0, &mut piece, false, &mut out);
        }
    }
    if piece.len() > 1 {
        out.push(piece);
    }
    if !cut {
        return None;
    }
    // a closed line cut somewhere along it: its last piece runs on into its first
    if closed && out.len() > 1 {
        let (first, last) = (out[0][0], out[out.len() - 1][out[out.len() - 1].len() - 1]);
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-9 && (first[0] - pts[0][0]).hypot(first[1] - pts[0][1]) < 1e-9 {
            let mut joined = out.pop().unwrap_or_default();
            joined.extend(out[0].iter().skip(1));
            out[0] = joined;
        }
    }
    // (a scrap too short to be worth a plunge is let go)
    out.retain(|p| p.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum::<f64>() > 0.2);
    Some(out)
}

/// The boxes a cutter of radius `r` must keep its middle out of, for this job's holding devices: each
/// device's own box, grown by the cutter and by how far tools are to stay away, with the height below
/// which it is in the way. Fixtures the stock sits on are left out: they are under the cut, not beside it.
pub fn keep_out(job: &Job, r: f64) -> Vec<(String, [f64; 2], [f64; 2], f64)> {
    let keep = job.hold_clear.max(0.0);
    let grow = r.max(0.0) + keep + 0.05;
    job.clamps.iter().enumerate().filter(|(_, c)| !c.fixture).map(|(k, c)| {
        let (lo, hi) = c.span(job.top);
        (if c.name.trim().is_empty() { format!("holding device {}", k + 1) } else { c.name.clone() }, [lo[0] - grow, lo[1] - grow], [hi[0] + grow, hi[1] + grow], hi[2] + keep)
    }).collect()
}

/// The first of some keep-out boxes a line enters, by name.
pub fn meets(pts: &[[f64; 2]], closed: bool, zones: &[(String, [f64; 2], [f64; 2], f64)]) -> Option<String> {
    zones.iter().find(|z| outside(pts, closed, &[(z.1, z.2)]).is_some()).map(|z| z.0.clone())
}

/// A way round: from one place on the edge of some keep-out boxes to another, along their edges and
/// through none of them, by the shortest way there is. `may` says whether the middle of the tool may be
/// at a place: a way that goes anywhere it may not is no way. `None` when there is none.
pub fn way_round(from: [f64; 2], to: [f64; 2], boxes: &[([f64; 2], [f64; 2])], may: &dyn Fn([f64; 2]) -> bool) -> Option<Vec<[f64; 2]>> {
    const NEAR: f64 = 1e-6;
    let on = |p: [f64; 2], b: &([f64; 2], [f64; 2])| p[0] > b.0[0] - NEAR && p[0] < b.1[0] + NEAR && p[1] > b.0[1] - NEAR && p[1] < b.1[1] + NEAR;
    let within = |p: [f64; 2], b: &([f64; 2], [f64; 2])| p[0] > b.0[0] + NEAR && p[0] < b.1[0] - NEAR && p[1] > b.0[1] + NEAR && p[1] < b.1[1] - NEAR;
    // the boxes the two places are on, and every box that runs into one of those
    let mut group: Vec<usize> = (0..boxes.len()).filter(|k| on(from, &boxes[*k]) || on(to, &boxes[*k])).collect();
    while let Some(k) = (0..boxes.len()).find(|k| !group.contains(k) && group.iter().any(|g| boxes[*g].0[0] < boxes[*k].1[0] && boxes[*k].0[0] < boxes[*g].1[0] && boxes[*g].0[1] < boxes[*k].1[1] && boxes[*k].0[1] < boxes[*g].1[1])) {
        group.push(k);
    }
    if group.is_empty() || group.len() > 40 {
        return None;
    }
    // the places a way may turn at: the two ends, the corners, and where one box's edge crosses another's
    let mut nodes: Vec<[f64; 2]> = vec![from, to];
    let mut add = |p: [f64; 2]| {
        if !nodes.iter().any(|q| (q[0] - p[0]).abs() < NEAR && (q[1] - p[1]).abs() < NEAR) {
            nodes.push(p);
        }
    };
    for a in &group {
        let (lo, hi) = boxes[*a];
        for p in [lo, [hi[0], lo[1]], hi, [lo[0], hi[1]]] {
            add(p);
        }
        for b in group.iter().filter(|b| *b != a) {
            let (l2, h2) = boxes[*b];
            for x in [lo[0], hi[0]] {
                for y in [l2[1], h2[1]] {
                    if x >= l2[0] && x <= h2[0] && y >= lo[1] && y <= hi[1] {
                        add([x, y]);
                    }
                }
            }
        }
    }
    // the stretches of edge between them that are in no box and where the tool may be
    let n = nodes.len();
    let mut next: Vec<Vec<(usize, f64)>> = vec![Vec::new(); n];
    for a in &group {
        let (lo, hi) = boxes[*a];
        for (p, q) in [(lo, [hi[0], lo[1]]), ([hi[0], lo[1]], hi), (hi, [lo[0], hi[1]]), ([lo[0], hi[1]], lo)] {
            let len = (q[0] - p[0]).hypot(q[1] - p[1]);
            if len < NEAR {
                continue;
            }
            let dir = [(q[0] - p[0]) / len, (q[1] - p[1]) / len];
            let mut along: Vec<(f64, usize)> = (0..n)
                .filter_map(|k| {
                    let d = [nodes[k][0] - p[0], nodes[k][1] - p[1]];
                    let (t, off) = (d[0] * dir[0] + d[1] * dir[1], (d[0] * dir[1] - d[1] * dir[0]).abs());
                    (off < NEAR && t > -NEAR && t < len + NEAR).then_some((t, k))
                })
                .collect();
            along.sort_by(|x, y| x.0.total_cmp(&y.0));
            for w in along.windows(2) {
                let ((t0, i), (t1, j)) = (w[0], w[1]);
                if t1 - t0 < NEAR || next[i].iter().any(|e| e.0 == j) {
                    continue;
                }
                let at = |t: f64| [p[0] + dir[0] * t, p[1] + dir[1] * t];
                if group.iter().any(|g| within(at((t0 + t1) / 2.0), &boxes[*g])) {
                    continue;
                }
                let steps = (((t1 - t0) / 0.25).ceil() as usize).clamp(1, 4000);
                if (0..=steps).all(|s| may(at(t0 + (t1 - t0) * s as f64 / steps as f64))) {
                    next[i].push((j, t1 - t0));
                    next[j].push((i, t1 - t0));
                }
            }
        }
    }
    // the shortest way from the one end to the other
    let mut far = vec![f64::MAX; n];
    let mut back = vec![usize::MAX; n];
    let mut done = vec![false; n];
    far[0] = 0.0;
    while let Some(k) = (0..n).filter(|k| !done[*k] && far[*k] < f64::MAX).min_by(|a, b| far[*a].total_cmp(&far[*b])) {
        done[k] = true;
        if k == 1 {
            break;
        }
        for (j, len) in &next[k] {
            if far[k] + len < far[*j] {
                far[*j] = far[k] + len;
                back[*j] = k;
            }
        }
    }
    if !done[1] {
        return None;
    }
    let mut way = vec![to];
    let mut k = 1;
    while k != 0 {
        k = back[k];
        way.push(nodes[k]);
    }
    way.reverse();
    // (a place passed straight through is no turn)
    let mut k = 1;
    while k + 1 < way.len() {
        let (a, b, c) = (way[k - 1], way[k], way[k + 1]);
        if ((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])).abs() < 1e-9 {
            way.remove(k);
        } else {
            k += 1;
        }
    }
    Some(way)
}

/// How far a place is on the side of its outlines where the middle of the tool belongs, for a toolpath
/// that can go round what is in its way; and the least that may be. A facing pass may be anywhere within
/// the reach of its own path; a contour outside its outline, or inside it; a pocket inside its own.
/// `None` for a toolpath that can only lift: one cut on the line it was drawn as.
fn room<'a>(op: &'a super::Op, job: &'a Job, path: Option<&super::Path2>) -> Option<(Box<dyn Fn([f64; 2]) -> f64 + 'a>, f64)> {
    use super::{OpKind, Side};
    let r = (op.diameter / 2.0).max(0.01);
    match op.kind {
        OpKind::Face => {
            let (lo, hi) = super::bounds_of(path?.pts.iter().copied())?;
            Some((Box::new(move |q: [f64; 2]| (q[0] - lo[0]).min(hi[0] - q[0]).min(q[1] - lo[1]).min(hi[1] - q[1])), 0.0))
        }
        OpKind::Contour | OpKind::Pocket => {
            if op.kind == OpKind::Contour && op.side == Side::On {
                return None;
            }
            let chains = super::chosen(op, &job.geometry, true);
            if chains.is_empty() {
                return None;
            }
            let inside = op.kind == OpKind::Pocket || op.side == Side::Inside;
            let by = if op.kind == OpKind::Contour && op.chamfer > 1e-6 { 0.5 } else { r + op.leave.max(0.0) };
            // how far outside the outlines a place is: less than nothing inside them (an outline within another is an island)
            let out = move |q: [f64; 2]| {
                let (mut best, mut within) = (f64::MAX, false);
                for c in &chains {
                    let n = c.pts.len();
                    for i in 0..n {
                        let (a, b) = (c.pts[i], c.pts[(i + 1) % n]);
                        best = best.min(super::seg_dist2(q, a, b));
                        if (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
                            within = !within;
                        }
                    }
                }
                if within { -best.sqrt() } else { best.sqrt() }
            };
            let side = move |q: [f64; 2]| if inside { -out(q) } else { out(q) };
            // (a mirror image is cut from the drawing as it is: the place is looked up where it came from)
            let over = move |q: [f64; 2]| if op.mirror == 1 { [2.0 * op.mirror_at - q[0], q[1]] } else { [q[0], 2.0 * op.mirror_at - q[1]] };
            let mirrored = op.mirror == 1 || op.mirror == 2;
            Some((
                Box::new(move |q: [f64; 2]| match (mirrored, op.mirror_keep) {
                    (false, _) => side(q),
                    (true, false) => side(over(q)),
                    // (kept beside its mirror image: outside both parts, or inside either pocket)
                    (true, true) if inside => side(q).max(side(over(q))),
                    (true, true) => side(q).min(side(over(q))),
                }),
                by,
            ))
        }
        _ => None,
    }
}

/// What a toolpath leaves uncut to keep clear of a holding device.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Kept {
    /// The device.
    pub with: String,
    /// How many places its paths are parted in, the tool lifting over.
    pub places: usize,
    /// How many places its paths go round it in, without lifting.
    pub round: usize,
    /// The holes that are left out.
    pub holes: Vec<[f64; 2]>,
}

impl Kept {
    /// What is left uncut, said of a toolpath by its name and its place in the list. Each begins "Not cut: "
    /// and has "to keep clear of" in it, which is how it is known for a warning.
    /// Places are given as they would be in the program: in inches if it is.
    pub fn says(&self, op: &super::Op, index: usize, inch: bool) -> Vec<String> {
        let (who, mut out) = (format!("Not cut: {} ({})", op.name, index + 1), Vec::new());
        if self.round > 0 {
            out.push(format!("{}: goes round {} in {} place{}, to keep clear of it, without lifting: the stock there is left uncut. Move the holding device, or cut the rest in another setup", who, self.with, self.round, if self.round == 1 { "" } else { "s" }));
        }
        if self.places > 0 {
            out.push(format!("{}: lifts over {} in {} place{}, to keep clear of it, there being no way round: the stock there is left uncut. Move the holding device, or cut the rest in another setup", who, self.with, self.places, if self.places == 1 { "" } else { "s" }));
        }
        let n = self.holes.len();
        if n > 0 {
            let done = match op.cycle {
                _ if op.tool_kind == super::ToolKind::Tap => "tapped",
                super::HoleCycle::Ream => "reamed",
                super::HoleCycle::Bore => "bored",
                _ => "drilled",
            };
            let tidy = |v: f64| super::num(if inch { v / 25.4 } else { v }).trim_end_matches('.').to_string();
            let mut at: Vec<String> = self.holes.iter().take(4).map(|h| format!("X{} Y{}", tidy(h[0]), tidy(h[1]))).collect();
            if n > 4 {
                at.push(format!("{} more", n - 4));
            }
            out.push(format!("{}: {} hole{} not {}, at {}, to keep clear of {}. Move the holding device, or do {} in another setup", who, n, if n == 1 { " is" } else { "s are" }, done, at.join(", "), self.with, if n == 1 { "it" } else { "them" }));
        }
        out
    }
}

/// Change a milling toolpath so that its cutter keeps clear of every holding device. Where a path cut at
/// every depth would pass through one, it goes round it instead, along the edge of what it must keep out
/// of, at the depth it is cutting at: it does not stop, lift or plunge. Where there is no way round (the
/// way would cut into the part, leave the pocket, go off the stock behind the device, meet something else
/// that holds the stock, or be more than three times as far), the path is parted there: the tool lifts, travels over at the clearance
/// height, and comes back down on a ramp. A path that rises and falls does the same: a finishing pass
/// over a model goes round on the model's surface, and one cut at a single height goes round at that
/// height where the model lets it. `model` is the model as the tool rests on it. Holes under a device are
/// not drilled. Says which devices were kept clear of, how, and what is left uncut for it.
pub fn avoid(plan: &mut super::Plan, op: &super::Op, job: &Job, model: Option<&super::mesh::HeightMap>) -> Vec<Kept> {
    let zones = keep_out(job, op.diameter / 2.0);
    if zones.is_empty() {
        return Vec::new();
    }
    let mut met: Vec<Kept> = Vec::new();
    // (a hole left out, or with none a path parted)
    // (a hole left out; or a path that goes round, or is parted)
    #[derive(Clone, Copy, PartialEq)]
    enum Done {
        Hole([f64; 2]),
        Round,
        Lifted,
    }
    let mut note = |name: &str, done: Done| {
        let at = met.iter().position(|m| m.with == name).unwrap_or_else(|| {
            met.push(Kept { with: name.to_string(), ..Default::default() });
            met.len() - 1
        });
        match done {
            Done::Hole(h) => met[at].holes.push(h),
            Done::Round => met[at].round += 1,
            Done::Lifted => met[at].places += 1,
        }
    };
    // which device a place on a path lies in, to say so
    let whose = |p: [f64; 2], z: f64| zones.iter().find(|b| z < b.3 && p[0] > b.1[0] - 1e-6 && p[0] < b.2[0] + 1e-6 && p[1] > b.1[1] - 1e-6 && p[1] < b.2[1] + 1e-6).map(|b| b.0.as_str());
    // ---- flat paths, cut at every depth: those the toolpath goes deep enough to meet ----
    let lowest = job.top - op.depth.max(0.0);
    let flat: Vec<([f64; 2], [f64; 2])> = zones.iter().filter(|b| lowest < b.3).map(|b| (b.1, b.2)).collect();
    // what the stock sits on, where the tool at this depth would be in it: no way round goes there
    let under: Vec<([f64; 2], [f64; 2])> = job.clamps.iter().filter(|c| c.fixture).map(|c| c.span(job.top)).filter(|(_, hi)| lowest < hi[2] - 1e-6).map(|(lo, hi)| ([lo[0] - op.diameter / 2.0, lo[1] - op.diameter / 2.0], [hi[0] + op.diameter / 2.0, hi[1] + op.diameter / 2.0])).collect();
    // How far off the stock a place is, seen from above. Behind a clamp, off the stock, is where its heel and
    // its stud stand, which the job knows nothing of: no way round goes further off the stock than the path
    // itself is where it leaves it and joins it again.
    let stock = job.stock_box.map(|(lo, hi)| ([lo[0], lo[1]], [hi[0], hi[1]])).or(job.geometry.stock_xy).or_else(|| super::bounds_of(job.geometry.chains.iter().flat_map(|c| c.pts.iter().copied())));
    let bar = job.round_stock();
    let off_stock = |q: [f64; 2]| match (bar, stock) {
        (Some((c, r)), _) => ((q[0] - c[0]).hypot(q[1] - c[1]) - r).max(0.0),
        (None, Some((lo, hi))) => (lo[0] - q[0]).max(q[0] - hi[0]).max(0.0).hypot((lo[1] - q[1]).max(q[1] - hi[1]).max(0.0)),
        (None, None) => f64::MAX,
    };
    if !flat.is_empty() {
        let (mut paths, mut leads, mut comps, mut ramps) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for (k, path) in plan.paths.iter().enumerate() {
            let Some(pieces) = outside(&path.pts, path.closed, &flat) else {
                paths.push(path.clone());
                leads.push(plan.leads.get(k).copied().flatten());
                comps.push(plan.comp_leads.get(k).copied().flatten());
                ramps.push(false);
                continue;
            };
            // every device this path met
            let mut here: Vec<&str> = Vec::new();
            let n = path.pts.len();
            for i in 0..if path.closed { n } else { n - 1 } {
                let (a, b) = (path.pts[i], path.pts[(i + 1) % n]);
                for t in 0..=8 {
                    let f = t as f64 / 8.0;
                    if let Some(name) = whose([a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f], lowest) {
                        if !here.contains(&name) {
                            here.push(name);
                        }
                    }
                }
            }
            // ---- from where each piece ends to where the next begins: round, if there is a way ----
            let m = pieces.len();
            let gaps = if path.closed { m } else { m.saturating_sub(1) };
            let rule = room(op, job, Some(path));
            let mut ways: Vec<Option<Vec<[f64; 2]>>> = Vec::with_capacity(gaps);
            let (mut went, mut rose): (Vec<&str>, Vec<&str>) = (Vec::new(), Vec::new());
            for i in 0..gaps {
                let (from, to) = (pieces[i][pieces[i].len() - 1], pieces[(i + 1) % m][0]);
                let way = rule.as_ref().and_then(|(side, by)| {
                    // no nearer the part than the path itself comes, where it leaves it and where it joins it again
                    let least = by.min(side(from)).min(side(to)) - 1e-3;
                    let furthest = off_stock(from).max(off_stock(to)) + 1e-3;
                    let may = |q: [f64; 2]| side(q) >= least && off_stock(q) <= furthest && !under.iter().any(|(lo, hi)| q[0] > lo[0] && q[0] < hi[0] && q[1] > lo[1] && q[1] < hi[1]);
                    let way = way_round(from, to, &flat, &may)?;
                    let long: f64 = way.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
                    (long <= 3.0 * (to[0] - from[0]).hypot(to[1] - from[1]).max(op.diameter)).then_some(way)
                });
                // (said of the device the path ran into there)
                let name = zones.iter().find(|b| lowest < b.3 && from[0] > b.1[0] - 1e-6 && from[0] < b.2[0] + 1e-6 && from[1] > b.1[1] - 1e-6 && from[1] < b.2[1] + 1e-6).map(|b| b.0.as_str());
                if let Some(name) = name {
                    (if way.is_some() { &mut went } else { &mut rose }).push(name);
                }
                ways.push(way);
            }
            // (each place is counted; and a path that only begins or ends in a device is cut short there, which is a lift too)
            for name in here {
                if !went.contains(&name) && !rose.contains(&name) {
                    note(name, Done::Lifted);
                }
            }
            for name in went {
                note(name, Done::Round);
            }
            for name in rose {
                note(name, Done::Lifted);
            }
            if m == 0 {
                continue;
            }
            let join = |line: &mut Vec<[f64; 2]>, more: &[[f64; 2]]| line.extend(more.iter().skip(1));
            if path.closed && ways.iter().all(|w| w.is_some()) {
                // ---- round everything in its way: one closed path still, entered as it was ----
                let mut line = pieces[0].clone();
                for i in 0..m {
                    join(&mut line, ways[i].as_deref().unwrap_or_default());
                    if i + 1 < m {
                        join(&mut line, &pieces[i + 1]);
                    }
                }
                line.pop();
                let first = path.pts[0];
                let begins = line.iter().position(|q| (q[0] - first[0]).abs() < 1e-9 && (q[1] - first[1]).abs() < 1e-9);
                if let Some(at) = begins {
                    line.rotate_left(at);
                }
                paths.push(super::Path2 { pts: line, closed: true });
                leads.push(plan.leads.get(k).copied().flatten().filter(|_| begins.is_some()));
                comps.push(plan.comp_leads.get(k).copied().flatten().filter(|_| begins.is_some()));
                ramps.push(false);
                continue;
            }
            // ---- parted somewhere: each run of pieces joined by ways round is one path, begun after a lift ----
            let start = if path.closed { (ways.iter().position(|w| w.is_none()).unwrap_or(0) + 1) % m } else { 0 };
            let mut line = pieces[start].clone();
            let mut lifted = path.closed || (line[0][0] - path.pts[0][0]).hypot(line[0][1] - path.pts[0][1]) > 1e-9;
            for step in 0..m - 1 {
                let i = (start + step) % m;
                match &ways[i] {
                    Some(way) => {
                        join(&mut line, way);
                        join(&mut line, &pieces[(i + 1) % m]);
                    }
                    None => {
                        paths.push(super::Path2 { pts: std::mem::replace(&mut line, pieces[(i + 1) % m].clone()), closed: false });
                        ramps.push(lifted);
                        lifted = true;
                    }
                }
            }
            paths.push(super::Path2 { pts: line, closed: false });
            ramps.push(lifted);
            while leads.len() < paths.len() {
                leads.push(None);
                comps.push(None);
            }
        }
        (plan.paths, plan.leads, plan.comp_leads, plan.ramp_in) = (paths, leads, comps, ramps);
        plan.holes.retain(|h| match whose(*h, lowest) {
            Some(name) => {
                note(name, Done::Hole(*h));
                false
            }
            None => true,
        });
    }
    // ---- paths that rise and fall: only where they are lower than the device stands ----
    let tall: Vec<([f64; 2], [f64; 2], f64)> = zones.iter().map(|b| (b.1, b.2, b.3)).collect();
    let all: Vec<([f64; 2], [f64; 2])> = zones.iter().map(|b| (b.1, b.2)).collect();
    let sat_on: Vec<([f64; 2], [f64; 2], f64)> = job.clamps.iter().filter(|c| c.fixture).map(|c| c.span(job.top)).map(|(lo, hi)| ([lo[0] - op.diameter / 2.0, lo[1] - op.diameter / 2.0], [hi[0] + op.diameter / 2.0, hi[1] + op.diameter / 2.0], hi[2])).collect();
    // how high the tool rests on the model at a place, with what the toolpath is to leave on it
    let cutter = op.cutter();
    let rests = |q: [f64; 2]| model.map(|m| m.drop_cutter(q[0], q[1], &cutter) + op.leave.max(0.0));
    // A pass that follows the model's surface goes round on the surface. One cut at a height of its own goes
    // round at that height, and only where the model is no higher. A path laid out to take a light cut all the
    // way (adaptive clearing) does not go round: along the edge of what it keeps out of it would be cutting
    // its full width.
    let follows = op.kind == super::OpKind::Surface;
    let light = matches!(op.kind, super::OpKind::Pocket | super::OpKind::Rough) && (op.adaptive || op.trochoidal);
    let drawn = if op.kind.is_3d() { None } else { room(op, job, None) };
    let can = !light && if op.kind.is_3d() { model.is_some() } else { drawn.is_some() };
    // Down onto a path begun in the middle of a cut, after a lift: to and fro along its first stretch, a
    // little lower each way, from above what the passes before it left there.
    let slope = op.ramp_angle.clamp(0.5, 30.0).to_radians().tan();
    let above = if follows { (op.diameter / 2.0).max(1.0) } else { op.step_down.max(0.5) + 0.5 };
    let stock_top = job.stock_box.map_or(job.top, |(_, hi)| hi[2]);
    let ramped = |line: Vec<[f64; 3]>| -> Vec<[f64; 3]> {
        let mut leg = vec![line[0]];
        let (mut run, reach) = (0.0, 4.0 * op.diameter);
        for w in line.windows(2) {
            let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
            if len < 1e-9 {
                continue;
            }
            if run + len > reach {
                let t = (reach - run) / len;
                leg.push([0, 1, 2].map(|a| w[0][a] + (w[1][a] - w[0][a]) * t));
                run = reach;
                break;
            }
            leg.push(w[1]);
            run += len;
        }
        let from = (line[0][2] + above).min(stock_top.max(line[0][2]));
        let lowest = leg.iter().map(|q| q[2]).fold(f64::MAX, f64::min);
        if run < 0.5 || from - lowest < 0.05 {
            return line;
        }
        let n = leg.len();
        let mut out = vec![[leg[0][0], leg[0][1], leg[0][2].max(from)]];
        let (mut gone, mut forward) = (0.0, true);
        for _ in 0..5000 {
            let order: Vec<usize> = if forward { (1..n).collect() } else { (0..n - 1).rev().collect() };
            let mut at = if forward { 0 } else { n - 1 };
            for k in order {
                gone += (leg[k][0] - leg[at][0]).hypot(leg[k][1] - leg[at][1]);
                out.push([leg[k][0], leg[k][1], leg[k][2].max(from - slope * gone)]);
                at = k;
            }
            if from - slope * gone <= lowest + 1e-9 {
                // (down to the path at the far end of the stretch: back along it to where it begins)
                if forward {
                    out.extend(leg.iter().rev().skip(1));
                }
                break;
            }
            forward = !forward;
        }
        out.extend(line.iter().skip(1));
        out
    };
    let (mut paths3, mut hops) = (Vec::new(), Vec::new());
    for (k, path) in plan.paths3.iter().enumerate() {
        let Some(pieces) = outside3(path, false, &tall) else {
            paths3.push(path.clone());
            hops.push(plan.hops.get(k).copied().flatten());
            continue;
        };
        let mut here: Vec<&str> = Vec::new();
        for w in path.windows(2) {
            let mid = [(w[0][0] + w[1][0]) / 2.0, (w[0][1] + w[1][1]) / 2.0];
            if let Some(name) = whose(mid, w[0][2].min(w[1][2])) {
                if !here.contains(&name) {
                    here.push(name);
                }
            }
        }
        // ---- from where each piece ends to where the next begins: round, if there is a way ----
        let m = pieces.len();
        let mut ways: Vec<Option<Vec<[f64; 3]>>> = Vec::with_capacity(m.saturating_sub(1));
        let (mut went, mut rose): (Vec<&str>, Vec<&str>) = (Vec::new(), Vec::new());
        for i in 0..m.saturating_sub(1) {
            let (from, to) = (pieces[i][pieces[i].len() - 1], pieces[i + 1][0]);
            let (p, q) = ([from[0], from[1]], [to[0], to[1]]);
            let way = (|| {
                if !can {
                    return None;
                }
                let low = from[2].min(to[2]);
                let furthest = off_stock(p).max(off_stock(q)) + 1e-3;
                let least = drawn.as_ref().map(|(side, by)| by.min(side(p)).min(side(q)) - 1e-3);
                let may = |c: [f64; 2]| {
                    off_stock(c) <= furthest
                        && !sat_on.iter().any(|(lo, hi, top)| low < top - 1e-6 && c[0] > lo[0] && c[0] < hi[0] && c[1] > lo[1] && c[1] < hi[1])
                        && drawn.as_ref().zip(least).is_none_or(|((side, _), least)| side(c) >= least)
                };
                let way = way_round(p, q, &all, &may)?;
                let long: f64 = way.windows(2).map(|w| (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1])).sum();
                if long > 3.0 * (q[0] - p[0]).hypot(q[1] - p[1]).max(op.diameter) {
                    return None;
                }
                // its heights: from the one end's to the other's, and on the model where that is higher
                let into = (rests(p).map_or(0.0, |r| r - from[2])).max(rests(q).map_or(0.0, |r| r - to[2])).max(0.0) + 0.05;
                let mut line = vec![from];
                let mut gone = 0.0;
                for w in way.windows(2) {
                    let len = (w[1][0] - w[0][0]).hypot(w[1][1] - w[0][1]);
                    let steps = ((len / 0.5).ceil() as usize).clamp(1, 4000);
                    for s in 1..=steps {
                        let t = s as f64 / steps as f64;
                        let c = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
                        let mut z = from[2] + (to[2] - from[2]) * (gone + len * t) / long.max(1e-9);
                        if let Some(r) = rests(c) {
                            if follows {
                                z = z.max(r);
                            } else if r > z + into {
                                // (the model stands in the way at this height)
                                return None;
                            }
                        }
                        line.push([c[0], c[1], z]);
                    }
                    gone += len;
                }
                let n = line.len();
                line[n - 1] = to;
                Some(super::simplify3(&line, 0.005))
            })();
            let name = zones.iter().find(|b| p[0] > b.1[0] - 1e-6 && p[0] < b.2[0] + 1e-6 && p[1] > b.1[1] - 1e-6 && p[1] < b.2[1] + 1e-6).map(|b| b.0.as_str());
            if let Some(name) = name {
                (if way.is_some() { &mut went } else { &mut rose }).push(name);
            }
            ways.push(way);
        }
        for name in here {
            if !went.contains(&name) && !rose.contains(&name) {
                note(name, Done::Lifted);
            }
        }
        for name in went {
            note(name, Done::Round);
        }
        for name in rose {
            note(name, Done::Lifted);
        }
        if m == 0 {
            continue;
        }
        // each run of pieces joined by ways round is one path; one begun after a lift comes down a ramp
        let whole = ways.iter().all(|w| w.is_some());
        let mut line = pieces[0].clone();
        let mut lifted = (0..3).any(|a| (line[0][a] - path[0][a]).abs() > 1e-9);
        for i in 0..m - 1 {
            match &ways[i] {
                Some(way) => {
                    line.extend(way.iter().skip(1));
                    line.extend(pieces[i + 1].iter().skip(1));
                }
                None => {
                    let done = std::mem::replace(&mut line, pieces[i + 1].clone());
                    paths3.push(if lifted { ramped(done) } else { done });
                    // (over a device: back up to the full height before going on)
                    hops.push(None);
                    lifted = true;
                }
            }
        }
        paths3.push(if lifted { ramped(line) } else { line });
        hops.push(plan.hops.get(k).copied().flatten().filter(|_| whole));
    }
    // (a low way across to the next path is not taken through a device: up and over instead)
    for n in 0..paths3.len().saturating_sub(1) {
        if let (Some(h), Some(a), Some(b)) = (hops.get(n).copied().flatten(), paths3[n].last(), paths3[n + 1].first()) {
            if outside3(&[[a[0], a[1], h], [b[0], b[1], h]], false, &tall).is_some() {
                hops[n] = None;
            }
        }
    }
    (plan.paths3, plan.hops) = (paths3, hops);
    met
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HitKind {
    /// A rapid move through stock that has not been cut away.
    RapidInStock,
    /// A wire EDM machine moving at rapid over the stock with its wire still threaded through it.
    ThreadedRapid,
    /// The cutter deeper in the stock than it has flutes.
    ShankInStock,
    HolderInStock,
    ToolInHolding,
    HolderInHolding,
    /// Two holding devices in the same place.
    HoldingOverlap,
    HoldingInStock,
    /// The part itself cut into.
    Gouge,
    /// The machine: its head, its table, its travel.
    Machine,
}

impl HitKind {
    pub fn name(self) -> &'static str {
        match self {
            HitKind::RapidInStock => "Rapid through the stock",
            HitKind::ThreadedRapid => "Rapid with the wire threaded",
            HitKind::ShankInStock => "Shank in the stock",
            HitKind::HolderInStock => "Holder in the stock",
            HitKind::ToolInHolding => "Tool in a holding device",
            HitKind::HolderInHolding => "Holder in a holding device",
            HitKind::HoldingOverlap => "Holding devices overlap",
            HitKind::HoldingInStock => "Holding device in the stock",
            HitKind::Gouge => "Part cut into",
            HitKind::Machine => "Machine",
        }
    }
}

/// One collision: what, in which toolpath, with what, and where.
#[derive(Debug, Clone, PartialEq)]
pub struct Hit {
    pub kind: HitKind,
    /// The toolpath it happens in; empty for what is wrong before any tool moves.
    pub toolpath: String,
    pub tool: u32,
    /// What is run into, or all there is to say where the post said it in its own words.
    pub with: String,
    /// Where the tool's tip is when it first happens, and the line of the program.
    pub at: Option<[f64; 3]>,
    pub line: Option<usize>,
    /// How many moves of the toolpath it happens on, and how deep at the worst.
    pub moves: usize,
    pub deep: f64,
    /// On a lathe: `at` is as the view has it (Z, nothing, radius), and is said as a diameter and Z.
    pub lathe: bool,
    /// What it is that moves, where that is not a numbered tool: "the wire", "the laser head".
    pub mover: String,
    /// Which toolpath of the job's list it happens in, where that is known: two toolpaths may have one name.
    pub op: Option<usize>,
}

impl Hit {
    /// The collision in a sentence.
    pub fn says(&self) -> String {
        let n = |v: f64| super::num(v).trim_end_matches('.').to_string();
        let place = self.at.map_or(String::new(), |p| if self.lathe { format!(", first at X{} Z{}", n((p[2] * 200.0).round() / 100.0), n((p[0] * 100.0).round() / 100.0)) } else { format!(", first at X{} Y{} Z{}", n((p[0] * 100.0).round() / 100.0), n((p[1] * 100.0).round() / 100.0), n((p[2] * 100.0).round() / 100.0)) });
        let often = if self.moves > 1 { format!(" on {} moves", self.moves) } else { String::new() };
        let deep = if self.deep > 0.005 { format!(", up to {} mm deep", n((self.deep * 100.0).round() / 100.0)) } else { String::new() };
        let tool = if self.mover.is_empty() { format!("T{}", self.tool) } else { self.mover.clone() };
        match self.kind {
            HitKind::Gouge if self.at.is_some() => format!("{} cuts into the part's outline{}{}{}: the drawing has metal there", tool, often, deep, place),
            HitKind::ThreadedRapid => format!("the machine moves at rapid with the wire still threaded through the stock{}{}: cut the wire first", often, place),
            HitKind::RapidInStock => format!("T{} goes at rapid through stock that has not been cut away{}{}{}", self.tool, often, deep, place),
            HitKind::ShankInStock => format!("T{} cuts deeper than its flutes are long: its shank rubs the stock{}{}{}", self.tool, often, deep, place),
            HitKind::HolderInStock => format!("the holder of T{} runs into the stock{}{}{}", self.tool, often, deep, place),
            HitKind::ToolInHolding if self.at.is_none() => self.with.clone(),
            HitKind::ToolInHolding => format!("{} runs into {}{}{}", tool, self.with, often, place),
            HitKind::HolderInHolding => format!("the holder of T{} runs into {}{}{}", self.tool, self.with, often, place),
            HitKind::HoldingOverlap | HitKind::HoldingInStock | HitKind::Gouge | HitKind::Machine => self.with.clone(),
        }
    }
}

/// What a scan found, and what it looked at.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Scan {
    pub hits: Vec<Hit>,
    /// How many moves of the program were followed.
    pub moves: usize,
    /// What was checked, and what could not be and why: said to the user as it is.
    pub checked: Vec<String>,
    pub skipped: Vec<String>,
    /// Collisions that were avoided: what was changed, in the post's own words.
    pub avoided: Vec<String>,
}

/// Whether what the machine's own check says (`rest`, a note without its "Machine: ") is among the hits: as it
/// is, or as the same tool or holder running into the same thing, found by following the moves.
pub fn machine_told(rest: &str, hits: &[Hit]) -> bool {
    hits.iter().any(|h| match h.kind {
        HitKind::Machine => h.with == rest,
        _ => found_by_moves(rest, h),
    })
}

fn found_by_moves(rest: &str, h: &Hit) -> bool {
    let (part, what) = match h.kind {
        HitKind::HolderInHolding => ("tool holder", h.with.as_str()),
        HitKind::ToolInHolding => ("tool", h.with.as_str()),
        HitKind::HolderInStock => ("tool holder", "the stock"),
        _ => return false,
    };
    h.at.is_some() && rest.starts_with(&format!("with T{} ", h.tool)) && rest.contains(&format!(" the {} runs into {} on ", part, what))
}

/// The stock that is left, as heights seen from above.
struct Left {
    origin: [f64; 2],
    cell: f64,
    nx: usize,
    ny: usize,
    z: Vec<f64>,
}

impl Left {
    fn new(job: &Job) -> Option<Left> {
        let (lo, hi) = job.stock_box?;
        let (w, d) = (hi[0] - lo[0], hi[1] - lo[1]);
        if w <= 0.0 || d <= 0.0 {
            return None;
        }
        let cell = (w.max(d) / 180.0).max(0.25);
        let (nx, ny) = ((w / cell).ceil() as usize + 1, (d / cell).ceil() as usize + 1);
        let mut z = vec![hi[2]; nx * ny];
        // a round bar: nothing outside its circle
        if let Some((c, r)) = job.round_stock() {
            for j in 0..ny {
                for i in 0..nx {
                    let (x, y) = (lo[0] + (i as f64 + 0.5) * cell, lo[1] + (j as f64 + 0.5) * cell);
                    if (x - c[0]).hypot(y - c[1]) > r {
                        z[j * nx + i] = f64::MIN;
                    }
                }
            }
        }
        Some(Left { origin: [lo[0], lo[1]], cell, nx, ny, z })
    }

    /// The cells whose middles are within `r` of `p`.
    fn under(&self, p: [f64; 2], r: f64) -> impl Iterator<Item = usize> + '_ {
        let span = |v: f64, o: f64, n: usize| {
            let a = (((v - r - o) / self.cell).floor().max(0.0)) as usize;
            let b = (((v + r - o) / self.cell).ceil().max(0.0) as usize).min(n);
            a.min(n)..b
        };
        let (xs, ys) = (span(p[0], self.origin[0], self.nx), span(p[1], self.origin[1], self.ny));
        ys.flat_map(move |j| xs.clone().map(move |i| (i, j))).filter(move |(i, j)| {
            let (x, y) = (self.origin[0] + (*i as f64 + 0.5) * self.cell, self.origin[1] + (*j as f64 + 0.5) * self.cell);
            (x - p[0]).powi(2) + (y - p[1]).powi(2) <= r * r
        }).map(move |(i, j)| j * self.nx + i)
    }
}

/// Which toolpath a line of a program heads, where it is a remark that says a toolpath's name however it is
/// dressed: in capitals, with dashes round it, in a program that came from somewhere else.
fn headed<'a>(line: &str, names: impl Iterator<Item = &'a str>) -> Option<usize> {
    let t = line.trim();
    let inner = t.strip_prefix('(').and_then(|r| r.strip_suffix(')')).or_else(|| t.strip_prefix(';'))?;
    let plain = |s: &str| s.chars().filter(|c| c.is_alphanumeric()).collect::<String>().to_lowercase();
    let said = plain(inner);
    if said.is_empty() {
        return None;
    }
    names.map(plain).position(|n| n == said)
}

fn circle_on_box(c: [f64; 2], r: f64, lo: [f64; 3], hi: [f64; 3]) -> bool {
    let dx = c[0] - c[0].clamp(lo[0], hi[0]);
    let dy = c[1] - c[1].clamp(lo[1], hi[1]);
    dx * dx + dy * dy < r * r - 1e-9
}

/// Look for every collision in the job and its posted program.
pub fn scan(job: &Job, posted: &Posted) -> Scan {
    scan_station(job, posted, None)
}

/// As [`scan`], for a program that works on more than one pallet or work offset while the job in hand is
/// the setup for one of them: only the moves made on that one (its pallet, its work offset, as the moves
/// have them) are followed. The others are other parts, in other setups.
pub fn scan_station(job: &Job, posted: &Posted, station: Option<(u8, u8)>) -> Scan {
    let mut scan = Scan::default();
    if !job.collide.on {
        scan.skipped.push("Collision detection is switched off".into());
        return scan;
    }
    let keep = job.hold_clear.max(0.0);
    scan.avoided = posted.notes.iter().filter(|n| n.contains("to keep clear of")).cloned().collect();
    // ---- before anything moves: what holds the stock, against the stock and against itself ----
    let boxes: Vec<(String, [f64; 3], [f64; 3], bool, u32)> = job.clamps.iter().enumerate().map(|(k, c)| {
        let (lo, hi) = c.span(job.top);
        (if c.name.trim().is_empty() { format!("holding device {}", k + 1) } else { c.name.clone() }, lo, hi, c.fixture, c.vise)
    }).collect();
    // (a fixture read from a model file is known by its shape as well: seen from above, where it stands)
    let shaped: Vec<Option<super::fixture::Placed>> = job.clamps.iter().map(|c| c.placed(job.top)).collect();
    for (k, c) in job.clamps.iter().enumerate() {
        if job.clamp_in_stock(c) {
            scan.hits.push(Hit { kind: HitKind::HoldingInStock, toolpath: String::new(), tool: 0, with: format!("{} stands inside the stock", boxes[k].0), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new(), op: None });
        }
    }
    // (and at every other station the same part is held at: what stands there, where that station's stock is)
    let stations = job.stations_posted().0;
    for (n, (_, at)) in stations.iter().enumerate().skip(1) {
        for (k, c) in job.clamps.iter().enumerate() {
            let there = super::Clamp { at: [c.at[0] - at[0], c.at[1] - at[1]], ..c.clone() };
            if job.clamp_in_stock(&there) {
                scan.hits.push(Hit { kind: HitKind::HoldingInStock, toolpath: String::new(), tool: 0, with: format!("{} stands inside the stock at station {}", boxes[k].0, n + 1), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new(), op: None });
            }
        }
    }
    for a in 0..boxes.len() {
        for b in a + 1..boxes.len() {
            // (the two jaws of one vise are a pair, and never meet)
            if boxes[a].4 != 0 && boxes[a].4 == boxes[b].4 {
                continue;
            }
            // (a fixture read from a file against a box: by how high the fixture stands under the box, for a
            // clamp may sit in a recess of it; and two such fixtures cannot be told apart from above at all)
            let apart = match (&shaped[a], &shaped[b]) {
                (Some(_), Some(_)) => true,
                (Some(shape), None) | (None, Some(shape)) => {
                    let (fixture, other) = if shaped[a].is_some() { (a, b) } else { (b, a) };
                    let in_by = job.clamps[fixture].shape.as_ref().map_or(0.0, |s| s.cell() * 1.5);
                    let (lo, hi) = (boxes[other].1, boxes[other].2);
                    !shape.top_over([lo[0] + in_by, lo[1] + in_by], [hi[0] - in_by, hi[1] - in_by]).is_some_and(|z| z > lo[2] + 0.01)
                }
                _ => false,
            };
            if !apart && (0..3).all(|k| boxes[a].1[k] < boxes[b].2[k] - 0.01 && boxes[a].2[k] > boxes[b].1[k] + 0.01) {
                scan.hits.push(Hit { kind: HitKind::HoldingOverlap, toolpath: String::new(), tool: 0, with: format!("{} and {} are in the same place", boxes[a].0, boxes[b].0), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new(), op: None });
            }
        }
    }
    scan.checked.push(format!("{} holding device{} against the stock and each other", boxes.len(), if boxes.len() == 1 { "" } else { "s" }));
    // ---- what the post found as it wrote the program: the part cut into, the machine ----
    for note in &posted.notes {
        if let Some(rest) = note.strip_prefix("Machine: ") {
            scan.hits.push(Hit { kind: HitKind::Machine, toolpath: String::new(), tool: 0, with: rest.to_string(), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new(), op: None });
        } else if let Some((name, rest)) = note.split_once(": ").filter(|(_, r)| r.contains("into the model")) {
            scan.hits.push(Hit { kind: HitKind::Gouge, toolpath: name.to_string(), tool: 0, with: rest.to_string(), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new(), op: None });
        } else if let Some((name, rest)) = note.split_once(": ").filter(|(_, r)| r.starts_with("left out of the program, because the tool would")) {
            // (a toolpath the post left out, because its cutter would have met what holds the stock)
            let what = rest.trim_start_matches("left out of the program, because the tool would ").split(". Move").next().unwrap_or("");
            scan.hits.push(Hit { kind: HitKind::Gouge, toolpath: name.to_string(), tool: 0, with: format!("left out of the program: the tool would {}", what), at: None, line: None, moves: 0, deep: 0.0, lathe: false, mover: String::new(), op: None });
            if let Some(h) = scan.hits.last_mut() {
                h.kind = HitKind::ToolInHolding;
            }
        }
    }
    scan.checked.push(if job.geometry.model.is_some() { "every toolpath against the 3D model".to_string() } else { "no 3D model to check against".to_string() });
    if job.machine.on {
        scan.checked.push("the machine's travel, table, vice and head".into());
    } else {
        scan.skipped.push("The machine itself (travel, table, head): turn on Machine > Check the job against this machine".into());
    }
    // ---- the program, move by move ----
    if job.turn.is_some() {
        scan.checked.clear();
        scan.skipped.clear();
        scan.hits.retain(|h| h.kind == HitKind::Machine);
        lathe(job, posted, &mut scan, station);
        return scan;
    }
    if job.wire.is_some() || job.torch.is_some() {
        through(job, posted, &boxes, &mut scan, station);
        return scan;
    }
    let Some(mut left) = Left::new(job) else {
        scan.skipped.push("Moves of the program: there is no stock to follow them in".into());
        return scan;
    };
    let lines = crate::gcode::parse::parse_program(&posted.text);
    let out = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    // which toolpath each line of the program belongs to: the post heads each with its name
    let names: Vec<(String, String)> = job.ops.iter().map(|o| (format!("( {} )", super::plain(&o.name)), o.name.clone())).collect();
    let mut owner: Vec<usize> = Vec::with_capacity(posted.text.lines().count() + 1);
    let mut now = usize::MAX;
    for l in posted.text.lines() {
        if let Some(k) = names.iter().position(|n| l.trim() == n.0 || l.trim().ends_with(&n.0)).or_else(|| headed(l, names.iter().map(|n| n.1.as_str()))) {
            now = k;
        }
        owner.push(now);
    }
    // ---- the same part at more than one station of a fixture, each station with a work offset of its own:
    // the program's moves in an offset are as far across the table as that station is from the first ----
    let offset_at: Vec<(u8, [f64; 2])> = if job.stations_by == super::StationsBy::Offsets && station.is_none() {
        job.stations_posted().0.iter().skip(1).map(|(wcs, at)| (((*wcs).clamp(54, 59) - 54) as u8, *at)).collect()
    } else {
        Vec::new()
    };
    let top = job.top;
    let mut tilted = false;
    let mut aloft = false;
    let add = |hits: &mut Vec<Hit>, kind: HitKind, toolpath: &str, tool: u32, with: &str, at: [f64; 3], line: usize, deep: f64| {
        match hits.iter_mut().find(|h| h.kind == kind && h.toolpath == toolpath && h.tool == tool && h.with == with && h.at.is_some()) {
            Some(h) => {
                h.moves += 1;
                h.deep = h.deep.max(deep);
            }
            None => hits.push(Hit { kind, toolpath: toolpath.to_string(), tool, with: with.to_string(), at: Some(at), line: Some(line), moves: 1, deep, lathe: false, mover: String::new(), op: None }),
        }
    };
    for s in &out.segments {
        if station.is_some_and(|k| (s.pallet, s.wcs) != k) {
            continue;
        }
        // (a station with a work offset of its own: its moves are made where that station is on the table)
        let on_the_table;
        let s = match offset_at.iter().find(|(wcs, _)| *wcs == s.wcs) {
            Some((_, d)) => {
                on_the_table = crate::gcode::interp::Segment { from: [s.from[0] + d[0], s.from[1] + d[1], s.from[2]], to: [s.to[0] + d[0], s.to[1] + d[1], s.to[2]], ..*s };
                &on_the_table
            }
            None => s,
        };
        if s.rot_from.iter().chain(s.rot_to.iter()).any(|a| a.abs() > 1e-4) {
            // ---- tilted: the tool followed as it leans, along its length, against whatever holds the stock ----
            tilted = true;
            if !aloft || boxes.is_empty() {
                continue;
            }
            scan.moves += 1;
            let toolpath = owner.get(s.line).and_then(|k| names.get(*k)).map_or("", |n| n.1.as_str());
            let op = owner.get(s.line).and_then(|k| job.ops.get(*k)).filter(|o| o.tool == s.tool).or_else(|| job.ops.iter().find(|o| o.enabled && o.tool == s.tool));
            let r = op.map_or(0.0, |o| o.diameter / 2.0).max(0.05);
            let holder = op.filter(|o| o.stickout > 0.0 && o.holder_dia > o.diameter).map(|o| (o.stickout, o.holder_dia / 2.0));
            // (as far up the tool as it is known to go: to its holder and 40 mm of that, or 60 mm of tool)
            let long = holder.map_or(60.0, |h| h.0 + 40.0);
            let (r0, r1) = (s.rot_from.map(f64::from), s.rot_to.map(f64::from));
            let swing = (0..3).map(|i| (r1[i] - r0[i]).abs()).fold(0.0, f64::max);
            let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
            let steps = ((len / 2.0).max(swing / 3.0).ceil() as usize).clamp(1, 200);
            'moved: for k in 0..=steps {
                let t = k as f64 / steps as f64;
                let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
                let rot = [0, 1, 2].map(|i| r0[i] + (r1[i] - r0[i]) * t);
                // with tool centre point control the program is on the part already; on a table machine it is carried there
                let tip = if out.stats.tcp { p } else { crate::gcode::interp::rot_apply(rot, p) };
                let axis = crate::gcode::interp::rot_apply(rot, [0.0, 0.0, 1.0]);
                let mut d = 0.0;
                while d <= long {
                    let q = [0, 1, 2].map(|i| tip[i] + axis[i] * d);
                    let (wide, kind) = match holder {
                        Some((up, hr)) if d >= up => (hr, HitKind::HolderInHolding),
                        _ => (r, HitKind::ToolInHolding),
                    };
                    for b in &boxes {
                        let near = (0..3).map(|i| (q[i] - q[i].clamp(b.1[i], b.2[i])).powi(2)).sum::<f64>().sqrt();
                        if near < wide + keep - 1e-6 {
                            add(&mut scan.hits, kind, toolpath, s.tool, &b.0, tip, s.line, wide + keep - near);
                            break 'moved;
                        }
                    }
                    d += r.max(1.0);
                }
            }
            continue;
        }
        // (where the tool is before its first move is not known: the program is followed from when it is
        // first up at the height of the stock's top, as every program begins by going)
        if !aloft {
            aloft = s.to[2] >= top - 1e-6;
            continue;
        }
        scan.moves += 1;
        let toolpath = owner.get(s.line).and_then(|k| names.get(*k)).map_or("", |n| n.1.as_str());
        // the toolpath the line belongs to says how its tool is held (two toolpaths may hold the same tool
        // differently); failing that, the first toolpath that uses the tool
        let op = owner.get(s.line).and_then(|k| job.ops.get(*k)).filter(|o| o.tool == s.tool).or_else(|| job.ops.iter().find(|o| o.enabled && o.tool == s.tool));
        let r = op.map_or(0.0, |o| o.diameter / 2.0);
        if r <= 0.0 {
            continue;
        }
        let flutes = op.map_or(0.0, |o| o.flute_len);
        // (the holder: how far above the tip it begins, and its radius, where the toolpath says)
        let holder = op.filter(|o| o.stickout > 0.0 && o.holder_dia > o.diameter).map(|o| (o.stickout, o.holder_dia / 2.0));
        let rapid = s.kind == MoveKind::Rapid;
        let len = ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2) + (s.to[2] - s.from[2]).powi(2)).sqrt();
        let steps = ((len / (left.cell * 0.8)).ceil() as usize).clamp(1, 4000);
        // one hit of each kind is enough to count the move
        let mut seen = [false; 5];
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
            // (well above everything: nothing to find, and most of a rapid's length)
            if p[2] > top + 1e-6 && holder.is_none() && boxes.iter().all(|b| p[2] >= b.2[2] + keep) {
                continue;
            }
            // ---- the stock that is left ----
            let mut deepest: f64 = 0.0;
            for c in left.under([p[0], p[1]], r) {
                deepest = deepest.max(left.z[c] - p[2]);
            }
            if rapid && deepest > 0.05 && !seen[0] {
                seen[0] = true;
                add(&mut scan.hits, HitKind::RapidInStock, toolpath, s.tool, "", p, s.line, deepest);
            }
            if !rapid && flutes > 0.0 && deepest > flutes + 0.05 && !seen[1] {
                seen[1] = true;
                add(&mut scan.hits, HitKind::ShankInStock, toolpath, s.tool, "", p, s.line, deepest - flutes);
            }
            if let Some((up, hr)) = holder {
                let mut into: f64 = 0.0;
                for c in left.under([p[0], p[1]], hr) {
                    into = into.max(left.z[c] - (p[2] + up));
                }
                if into > 0.05 && !seen[2] {
                    seen[2] = true;
                    add(&mut scan.hits, HitKind::HolderInStock, toolpath, s.tool, "", p, s.line, into);
                }
            }
            // ---- whatever holds the stock ----
            for (k, b) in boxes.iter().enumerate() {
                if let Some(shape) = &shaped[k] {
                    // a fixture read from a model file: the tool may come down to its surface anywhere, and go
                    // where it is not; the cutter, its shank and its holder are kept out of the shape itself
                    let wide = holder.map_or(r, |h| h.1.max(r)) + keep;
                    if p[2] >= b.2[2] - 0.01 || p[0] < b.1[0] - wide || p[0] > b.2[0] + wide || p[1] < b.1[1] - wide || p[1] > b.2[1] + wide {
                        continue;
                    }
                    let low = shape.floor(p[0], p[1], r + keep);
                    if p[2] < low - 0.01 {
                        if !seen[3] {
                            seen[3] = true;
                            add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, &b.0, p, s.line, low - p[2]);
                        }
                    } else if let Some((up, hr)) = holder {
                        let low = shape.floor(p[0], p[1], hr + keep);
                        if p[2] + up < low - 0.01 && !seen[4] {
                            seen[4] = true;
                            add(&mut scan.hits, HitKind::HolderInHolding, toolpath, s.tool, &b.0, p, s.line, low - (p[2] + up));
                        }
                    }
                    continue;
                }
                // (a fixture the stock sits on may be come down to; everything else is kept off from above as well)
                let above = b.2[2] + if b.3 { 0.0 } else { keep };
                let (lo, hi) = (b.1, b.2);
                if p[2] < above - 1e-6 && circle_on_box([p[0], p[1]], r + keep, lo, hi) {
                    if !seen[3] {
                        seen[3] = true;
                        add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, &b.0, p, s.line, above - p[2]);
                    }
                } else if let Some((up, hr)) = holder {
                    if p[2] + up < above - 1e-6 && circle_on_box([p[0], p[1]], hr + keep, lo, hi) && !seen[4] {
                        seen[4] = true;
                        add(&mut scan.hits, HitKind::HolderInHolding, toolpath, s.tool, &b.0, p, s.line, above - (p[2] + up));
                    }
                }
            }
            // ---- and the cut itself: what the cutter passes through is gone ----
            if !rapid {
                let cells: Vec<usize> = left.under([p[0], p[1]], r).collect();
                for c in cells {
                    if left.z[c] > p[2] {
                        left.z[c] = p[2];
                    }
                }
            }
        }
    }
    scan.checked.push(format!("{} moves of the program, rapids too: the cutter, its shank and its holder against the stock as it is cut away and against every holding device", scan.moves));
    if tilted {
        scan.checked.push("moves with the tool or the part tilted: the tool along its length, and its holder, against every holding device".into());
        scan.skipped.push("On tilted moves, the stock that is left: the cut is not followed with the tool leaning".into());
    }
    if job.ops.iter().any(|o| o.enabled && !(o.stickout > 0.0 && o.holder_dia > o.diameter)) {
        scan.skipped.push("The holder, on toolpaths that do not say how far the tool sticks out and how wide its holder is".into());
    }
    if job.ops.iter().any(|o| o.enabled && o.flute_len <= 0.0) {
        scan.skipped.push("The shank, on toolpaths that do not give the tool's cutting length".into());
    }
    // (one hit found by both checks is one hit: the one with its toolpath and its line is kept)
    let moves: Vec<Hit> = scan.hits.iter().filter(|h| h.at.is_some()).cloned().collect();
    scan.hits.retain(|h| h.kind != HitKind::Machine || !moves.iter().any(|m| found_by_moves(&h.with, m)));
    scan
}

/// Wire EDM, plasma, laser and waterjet: machines that cut right through the stock along a line. Cutting
/// the stock is their whole work, so the stock is nothing to run into; what holds it is. Every move is
/// followed, and the line of the cut, as wide as its kerf, is kept off every holding device. On a wire
/// machine a move at rapid over the stock with the wire still threaded through it is found as well.
fn through(job: &Job, posted: &Posted, boxes: &[(String, [f64; 3], [f64; 3], bool, u32)], scan: &mut Scan, station: Option<(u8, u8)>) {
    let keep = job.hold_clear.max(0.0);
    let wire = job.wire.as_ref();
    let torch = job.torch.as_ref();
    let (mover, kerf) = match (wire, torch) {
        (Some(w), _) => ("the wire".to_string(), w.wire_dia + 2.0 * w.gap.max(0.0)),
        (_, Some(t)) => (format!("the {} head", t.kind.name().to_lowercase()), t.kerf),
        _ => return,
    };
    let r = (kerf / 2.0).max(0.01);
    let lines = crate::gcode::parse::parse_program(&posted.text);
    let out = crate::gcode::interp::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
    let names: Vec<(String, String)> = job.ops.iter().map(|o| (format!("( {} )", super::plain(&o.name)), o.name.clone())).collect();
    let mut owner: Vec<usize> = Vec::new();
    // on a wire machine: whether the wire is threaded as each line begins
    let mut threaded: Vec<bool> = Vec::new();
    let (mut now, mut in_wire) = (usize::MAX, false);
    let has = |line: &str, code: &str| !code.trim().is_empty() && line.split(|c: char| c.is_whitespace() || c == '(').any(|w| w.eq_ignore_ascii_case(code.trim()));
    for l in posted.text.lines() {
        if let Some(k) = names.iter().position(|n| l.trim() == n.0 || l.trim().ends_with(&n.0)).or_else(|| headed(l, names.iter().map(|n| n.1.as_str()))) {
            now = k;
        }
        owner.push(now);
        threaded.push(in_wire);
        if let Some(w) = wire {
            if has(l, &w.thread) {
                in_wire = true;
            } else if has(l, &w.cut) {
                in_wire = false;
            }
        }
    }
    let stock = job.stock_box;
    let add = |hits: &mut Vec<Hit>, kind: HitKind, toolpath: &str, with: &str, at: [f64; 3], line: usize, deep: f64| {
        match hits.iter_mut().find(|h| h.kind == kind && h.toolpath == toolpath && h.with == with && h.at.is_some()) {
            Some(h) => {
                h.moves += 1;
                h.deep = h.deep.max(deep);
            }
            None => hits.push(Hit { kind, toolpath: toolpath.to_string(), tool: 0, with: with.to_string(), at: Some(at), line: Some(line), moves: 1, deep, lathe: false, mover: mover.clone(), op: None }),
        }
    };
    let mut first = true;
    for s in out.segments.iter().filter(|s| station.is_none_or(|k| (s.pallet, s.wcs) == k)) {
        // (where the machine is before its first move is not known)
        if std::mem::take(&mut first) {
            continue;
        }
        scan.moves += 1;
        let toolpath = owner.get(s.line).and_then(|k| names.get(*k)).map_or("", |n| n.1.as_str());
        let rapid = s.kind == MoveKind::Rapid;
        let len = (s.to[0] - s.from[0]).hypot(s.to[1] - s.from[1]);
        let steps = ((len / 0.5).ceil() as usize).clamp(1, 20_000);
        let mut seen = [false; 2];
        for k in 0..=steps {
            let t = k as f64 / steps as f64;
            let p = [0, 1, 2].map(|i| s.from[i] + (s.to[i] - s.from[i]) * t);
            // ---- a wire still threaded, at rapid, over the stock ----
            if wire.is_some() && rapid && len > 0.05 && threaded.get(s.line).copied().unwrap_or(false) && !seen[0] {
                if stock.is_some_and(|(lo, hi)| p[0] > lo[0] && p[0] < hi[0] && p[1] > lo[1] && p[1] < hi[1]) {
                    seen[0] = true;
                    add(&mut scan.hits, HitKind::ThreadedRapid, toolpath, "", p, s.line, 0.0);
                }
            }
            // ---- whatever holds the stock ----
            for b in boxes {
                if seen[1] || !circle_on_box([p[0], p[1]], r + keep, b.1, b.2) {
                    continue;
                }
                let hit = if wire.is_some() {
                    // the wire runs from guide to guide, above the stock and below it: a device in its line at
                    // any height is in its way while it cuts, and one that stands above the stock is in the way
                    // of the upper guide on any move
                    !rapid || b.2[2] > job.top + 1e-6
                } else if rapid {
                    // the head passes over at the height the program gives it, if it gives one
                    !b.3 && p[2] < b.2[2] + keep - 1e-6
                } else {
                    // a cut goes right through: over anything but a fixture the sheet lies on, it cuts that too
                    !b.3
                };
                if hit {
                    seen[1] = true;
                    add(&mut scan.hits, HitKind::ToolInHolding, toolpath, &b.0, p, s.line, 0.0);
                }
            }
        }
    }
    scan.checked.push(format!("{} moves of the program, rapids too: {}, {} mm wide, against every holding device", scan.moves, mover, super::num(kerf).trim_end_matches('.')));
    if wire.is_some() {
        scan.checked.push("moves at rapid over the stock with the wire still threaded".into());
        scan.skipped.push("The wire against the stock: cutting it is the wire's work. Where the wire is threaded is not checked for a start hole".into());
    } else {
        scan.skipped.push("The cut against the stock and against a fixture the sheet lies on: cutting through is the work".into());
    }
}

/// The lathe: the turning program followed in its own plane, radius against Z, with the bar turned away as
/// it goes. Whatever is cut at a feed is gone all the way round; a rapid with the tool's tip in metal that
/// is still there is a collision, and so is the tip in the chuck's jaws or on the tailstock's centre.
fn lathe(job: &Job, posted: &Posted, scan: &mut Scan, station: Option<(u8, u8)>) {
    use super::turn::TurnKind;
    let Some(t) = &job.turn else { return };
    // what the post said as it wrote: the machine's own checks, holders and blocks among them
    for note in &posted.notes {
        if let Some(rest) = note.strip_prefix("Swiss: ").filter(|r| r.contains("further than")) {
            scan.hits.push(Hit { kind: HitKind::Machine, toolpath: String::new(), tool: 0, with: rest.to_string(), at: None, line: None, moves: 0, deep: 0.0, lathe: true, mover: String::new(), op: None });
        }
    }
    for h in scan.hits.iter_mut() {
        h.lathe = true;
        // (a note that begins with a toolpath's name belongs under that toolpath)
        if let Some((name, rest)) = h.with.split_once(": ").filter(|(n, _)| t.ops.iter().any(|o| o.name == *n)) {
            (h.toolpath, h.with) = (name.to_string(), rest.to_string());
        }
    }
    if t.machine.on {
        scan.checked.push("the lathe itself: chuck, bar, turret, tool holders and travel".into());
    } else {
        scan.skipped.push("The lathe itself (turret, tool holders, travel): turn on Machine > Check the job against this lathe".into());
    }
    let keep = job.hold_clear.max(0.0);
    let bar = t.bar_radius();
    let front = t.face_stock.max(0.0);
    let (jaws, _) = t.chuck_z();
    if bar <= 0.0 || front - jaws <= 0.0 {
        scan.skipped.push("Moves of the program: there is no bar to follow them in".into());
        return;
    }
    // ---- the bar that is left: its outside and its bore, along Z from the jaws to its front ----
    const DZ: f64 = 0.1;
    let n = (((front - jaws) / DZ).ceil() as usize).clamp(1, 200_000);
    let mut outer = vec![bar; n];
    let mut inner = vec![0.0f64; n];
    let cell = |z: f64| -> Option<usize> { (z >= jaws && z < front).then(|| (((z - jaws) / DZ) as usize).min(n - 1)) };
    let lines = crate::gcode::parse::parse_program(&posted.text);
    let out = crate::gcode::lathe::run(&lines, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Lathe, rapid_rate: 5000.0 });
    let names: Vec<String> = t.ops.iter().map(|o| format!("( {} )", super::plain(&o.name))).collect();
    let mut owner: Vec<usize> = Vec::with_capacity(posted.text.lines().count() + 1);
    let mut now = usize::MAX;
    let bare = |s: &str| s.chars().filter(|c| c.is_alphanumeric()).collect::<String>().to_lowercase();
    let called: Vec<String> = t.ops.iter().map(|o| bare(&o.name)).collect();
    for l in posted.text.lines() {
        let line = l.trim();
        // (the line that heads a toolpath, `( TOOLPATH 3: ROUGH TURN | ... )`: the name it gives)
        let heads = line.strip_prefix("( TOOLPATH ").and_then(|r| r.split_once(": ")).map(|(_, r)| bare(r.split(" | ").next().unwrap_or(r).trim_end_matches(')')));
        let found = match &heads {
            // Two toolpaths may have one name: the face at the front and the face at the back, a stretch roughed and
            // the next. A heading is the next toolpath of that name down the list, or the first where there is none
            // further down (a toolpath written a stretch at a time comes round again).
            Some(said) => (0..called.len()).filter(|k| now != usize::MAX && *k > now).find(|k| called[*k] == *said).or_else(|| called.iter().position(|c| c == said)),
            // (the toolpath's name on a line of its own, under its heading or where there are no headings: the one
            // in hand if it is called that, or else found the same way)
            None => {
                let is = |k: usize| line == names[k] || line.ends_with(names[k].as_str());
                let remark = line.strip_prefix('(').and_then(|r| r.strip_suffix(')')).or_else(|| line.strip_prefix(';')).map(bare).filter(|r| !r.is_empty());
                let is = |k: usize| is(k) || remark.as_deref() == Some(called[k].as_str());
                if now != usize::MAX && is(now) { Some(now) } else { (0..called.len()).filter(|k| now != usize::MAX && *k > now).find(|k| is(*k)).or_else(|| (0..called.len()).find(|k| is(*k))) }
            }
        };
        if let Some(k) = found {
            now = k;
        }
        owner.push(now);
    }
    // from which toolpath on the tailstock is in, and the part in the other spindle's hold: from when it picks
    // the part up, through the work on its back, until the main spindle is gone back to
    let (mut tail, mut handed) = (false, false);
    let state: Vec<(bool, bool)> = t.ops.iter().map(|o| {
        if o.enabled {
            match o.kind {
                TurnKind::TailIn => tail = true,
                TurnKind::TailOut => tail = false,
                TurnKind::SubPickup | TurnKind::SubReturn => handed = true,
                TurnKind::MainSpindle => handed = false,
                _ => {}
            }
        }
        (tail, handed)
    }).collect();
    let centre = (t.tail_body / 2.0).max(0.0);
    let jaw_r = t.jaw_radius();
    // the finished part: its outside and its bore at a place along it, taken over the width of a tool's tip so that
    // a square shoulder is not mistaken for metal the tool is in
    let length = t.length();
    let part = |z: f64| -> Option<(f64, f64)> {
        if z > -0.03 || z < -length + 0.03 {
            return None;
        }
        let near = [z - 0.08, z, z + 0.08].map(|q| q.clamp(-length.max(0.0), 0.0));
        Some((near.iter().map(|q| t.radius(*q)).fold(f64::MAX, f64::min), near.iter().map(|q| t.bore_radius(*q)).fold(0.0, f64::max)))
    };
    let (mut aloft, mut live, mut other) = (false, 0usize, false);
    let add = |hits: &mut Vec<Hit>, kind: HitKind, toolpath: &str, tool: u32, with: &str, at: [f64; 3], line: usize, deep: f64| {
        // (which toolpath of the list the line is in: the face at the back is not the face at the front)
        let op = owner.get(line).copied().filter(|k| *k < t.ops.len());
        match hits.iter_mut().find(|h| h.kind == kind && h.toolpath == toolpath && h.op == op && h.tool == tool && h.with == with && h.at.is_some()) {
            Some(h) => {
                h.moves += 1;
                h.deep = h.deep.max(deep);
            }
            None => hits.push(Hit { kind, toolpath: toolpath.to_string(), tool, with: with.to_string(), at: Some(at), line: Some(line), moves: 1, deep, lathe: true, mover: String::new(), op }),
        }
    };
    for s in out.segments.iter().filter(|s| station.is_none_or(|k| (s.pallet, s.wcs) == k)) {
        if s.back {
            // (the program itself has the part at the sub-spindle, whatever the job's list says: the tool is at the
            // back of a part that has left the bar and the main spindle's jaws, which are all that is followed here)
            other = true;
            continue;
        }
        if s.mode != crate::gcode::interp::MODE_TURN {
            // a driven tool: its cut is not followed, but its tip is kept out of the chuck's jaws like any other
            live += 1;
            if aloft {
                let k = owner.get(s.line).copied().unwrap_or(usize::MAX);
                let toolpath = t.ops.get(k).map_or("", |o| o.name.as_str());
                for (z, y, x) in [(s.from[0], s.from[1], s.from[2]), (s.to[0], s.to[1], s.to[2])] {
                    if z < jaws + keep - 1e-6 && y.hypot(x) < jaw_r + keep - 1e-6 {
                        add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, "the chuck's jaws", [z, y, x], s.line, jaws + keep - z);
                        break;
                    }
                }
            }
            continue;
        }
        // (the view lays a lathe's Z along its X and the radius along its Z)
        let (z0, x0, z1, x1) = (s.from[0], s.from[2].abs(), s.to[0], s.to[2].abs());
        // where the tool is before its first move is not known: followed from when it is first clear of the bar
        if !aloft {
            aloft = x1 >= bar - 1e-6 || z1 >= front - 1e-6;
            continue;
        }
        let k = owner.get(s.line).copied().unwrap_or(usize::MAX);
        let op = t.ops.get(k);
        if state.get(k).is_some_and(|st| st.1) {
            other = true;
            continue;
        }
        scan.moves += 1;
        let toolpath = op.map_or("", |o| o.name.as_str());
        let kind = op.map(|o| o.kind);
        let axial = matches!(kind, Some(TurnKind::Drill | TurnKind::Centre | TurnKind::Tap | TurnKind::Ream));
        let inside = matches!(kind, Some(TurnKind::BoreRough | TurnKind::BoreFinish | TurnKind::ThreadIn | TurnKind::GrooveIn));
        if matches!(kind, Some(TurnKind::GrooveFace)) {
            continue;
        }
        // (a blade is as wide as it is; a drill fills its hole; everything else cuts at its tip)
        let wide = match kind {
            Some(TurnKind::Groove | TurnKind::PartOff | TurnKind::GrooveIn) => op.map_or(0.0, |o| o.width.max(0.0)) + 0.15,
            _ => 0.15,
        };
        let drill_r = if axial { op.map_or(0.0, |o| o.width / 2.0).max(0.05) } else { 0.0 };
        let rapid = s.kind == MoveKind::Rapid;
        let len = (z1 - z0).hypot(x1 - x0);
        let steps = ((len / (DZ * 0.8)).ceil() as usize).clamp(1, 20_000);
        let mut seen = [false; 4];
        // (where a move first goes into the part, and how deep it goes at its worst)
        let mut gouge: Option<([f64; 3], f64)> = None;
        // (a thread and a knurl are cut below the diameter the drawing gives; parting off is behind the part)
        let shaped = !matches!(kind, Some(TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Knurl | TurnKind::PartOff | TurnKind::GrooveIn));
        // a round-nosed tool is programmed by the point its two edges would meet at, which on a slope or round a
        // corner lies a little inside the outline its nose is cutting: up to 0.42 of the nose's radius
        let nose = op.map_or(0.0, |o| o.nose.max(0.0)) * 0.45 + 0.05;
        for i in 0..=steps {
            let f = i as f64 / steps as f64;
            let (z, x) = (z0 + (z1 - z0) * f, x0 + (x1 - x0) * f);
            let p = [z, 0.0, x];
            // ---- the part itself: a cut that goes inside the finished outline leaves it undersize ----
            if !rapid && shaped {
                if let Some((outside, bore)) = part(z) {
                    let into = if axial {
                        // a drill bigger than the bore that is drawn there, or where the part is drawn solid. (A centre
                        // drill's small hole for the tailstock is not something a drawing shows)
                        if kind == Some(TurnKind::Centre) { 0.0 } else { drill_r - bore }
                    } else if inside {
                        // a boring bar further out than the bore, or where the part has no bore
                        x - bore
                    } else if kind == Some(TurnKind::Groove) {
                        // a grooving blade cuts its whole width, forward of the edge it is set by: anywhere across
                        // it that the part stands higher than the blade's edge, the blade is in the part
                        let wide = op.map_or(0.0, |o| o.width.max(0.0));
                        (0..=8).map(|k| z + 0.08 + (wide - 0.16).max(0.0) * k as f64 / 8.0).filter(|q| *q < -0.03 && *q > -length + 0.03).map(|q| t.radius(q) - x).fold(outside - x, f64::max)
                    } else {
                        outside - x
                    };
                    if into > nose {
                        gouge = Some(match gouge {
                            Some((first, deep)) => (first, deep.max(into)),
                            None => (p, into),
                        });
                    }
                }
            }
            // ---- the chuck's jaws, and the tailstock's centre when it is in ----
            if z < jaws + keep - 1e-6 && x < jaw_r + keep - 1e-6 && !seen[1] {
                seen[1] = true;
                add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, "the chuck's jaws", p, s.line, jaws + keep - z);
            }
            if state.get(k).is_some_and(|st| st.0) && centre > 0.0 && z > -1e-6 && x < centre + keep - 1e-6 && !seen[2] {
                seen[2] = true;
                add(&mut scan.hits, HitKind::ToolInHolding, toolpath, s.tool, "the tailstock's centre", p, s.line, centre + keep - x);
            }
            // ---- the bar that is left ----
            if rapid {
                if let Some(c) = cell(z) {
                    let into = if axial {
                        // a drill on the centre line: metal in front of it that its own hole has not reached
                        if inner[c] < drill_r - 0.05 && outer[c] > inner[c] + 0.05 { (drill_r - inner[c]).min(outer[c] - inner[c]) } else { 0.0 }
                    } else if x > inner[c] + 0.05 && x < outer[c] - 0.05 {
                        (outer[c] - x).min(x - inner[c])
                    } else {
                        0.0
                    };
                    if into > 0.0 && !seen[0] {
                        seen[0] = true;
                        add(&mut scan.hits, HitKind::RapidInStock, toolpath, s.tool, "", p, s.line, into);
                    }
                }
                continue;
            }
            // ---- and the cut: what the tool passes at a feed is turned away, all the way round ----
            let (a, b) = (cell((z - wide).max(jaws)), cell((z + wide).min(front - 1e-9)));
            let (Some(a), Some(b)) = (a.or(cell(z)), b.or(cell(z))) else { continue };
            if axial {
                // (and everything in front of the drill's point, which it came through)
                for c in a..n {
                    inner[c] = inner[c].max(drill_r);
                }
            } else if inside {
                for c in a..=b {
                    inner[c] = inner[c].max(x);
                }
            } else {
                // (a facing cut takes off all that is in front of it as well)
                let to = if kind == Some(TurnKind::Face) { n - 1 } else { b };
                for c in a..=to {
                    outer[c] = outer[c].min(x);
                }
            }
        }
        if let Some((first, deep)) = gouge {
            add(&mut scan.hits, HitKind::Gouge, toolpath, s.tool, "", first, s.line, deep);
        }
    }
    scan.checked.push(format!("{} turning moves of the program, rapids too: the tool's tip against the bar as it is turned away, a {} mm bar standing {} mm out of the jaws", scan.moves, super::num(bar * 2.0).trim_end_matches('.'), super::num(((front - jaws) * 10.0).round() / 10.0).trim_end_matches('.')));
    scan.checked.push("the tool's tip against the chuck's jaws, and against the tailstock's centre while it is in".into());
    scan.checked.push("every cut against the finished part's outline and bore: a cut that goes inside them is found".into());
    if t.ops.iter().any(|o| o.enabled && matches!(o.kind, TurnKind::Thread | TurnKind::ThreadIn | TurnKind::Knurl | TurnKind::GrooveIn | TurnKind::Centre)) {
        scan.skipped.push("Threads, knurls, inside grooves and centre holes against the part's outline: they are cut below it on purpose".into());
    }
    if live > 0 {
        scan.checked.push(format!("{} moves with driven tools: the tool's tip against the chuck's jaws", live));
        scan.skipped.push("On moves with driven tools, the bar that is left: their cuts are not followed".into());
    }
    if other {
        scan.skipped.push("Work on the sub-spindle, after the part is handed over".into());
    }
    if t.ops.iter().any(|o| o.enabled && o.kind == TurnKind::GrooveFace) {
        scan.skipped.push("Face grooving: the blade's own shape is not followed".into());
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{post, Chain, Clamp, Job, Op, OpKind, Posted};

    fn plate() -> Job {
        let mut j = Job::default();
        j.geometry.chains.push(Chain { pts: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 60.0], [0.0, 60.0]], closed: true, ..Default::default() });
        j.geometry.chains.push(Chain { pts: vec![[30.0, 20.0], [70.0, 20.0], [70.0, 40.0], [30.0, 40.0]], closed: true, ..Default::default() });
        j.stock.thickness = 20.0;
        j.stock.side = 5.0;
        j.place();
        j
    }

    /// A program written by hand, for the same job: what a toolpath would not write.
    fn by_hand(j: &Job, moves: &str) -> Posted {
        let _ = j;
        Posted { text: format!("%\nO1000\nT1 M6\nG0 G90 G54 X-20. Y-20. S6000 M3\nG43 H1 Z30.\n{}M30\n%\n", moves), notes: Vec::new(), summary: Vec::new(), gain: None }
    }

    #[test]
    fn a_sound_job_has_no_collisions() {
        let mut j = plate();
        j.ops.push(Op { depth: 1.0, ..Op::new(OpKind::Face) });
        j.ops.push(Op { chains: vec![0], depth: 12.0, step_down: 3.0, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], depth: 8.0, step_down: 2.0, ..Op::new(OpKind::Pocket) });
        let posted = post(&j);
        let scan = scan(&j, &posted);
        assert!(scan.hits.is_empty(), "{:#?}", scan.hits.iter().map(|h| (h.kind, h.toolpath.clone(), h.says())).collect::<Vec<_>>());
        assert!(scan.moves > 50 && scan.checked.len() >= 3, "{} {:?}", scan.moves, scan.checked);
        // with a vise the cuts stay above, and a clamp out of the way: still none
        j.add_vise(false, crate::cam::Jaw::Step);
        j.clamps.push(Clamp { name: "Far clamp".into(), at: [200.0, 200.0], ..Default::default() });
        let scan2 = super::scan(&j, &post(&j));
        assert!(scan2.hits.is_empty(), "{:?}", scan2.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        // switched off, nothing is looked for and it says so
        j.collide.on = false;
        let off = super::scan(&j, &post(&j));
        assert!(off.hits.is_empty() && off.moves == 0 && off.skipped.len() == 1);
    }

    /// Roughing, finishing and drilling a 3D model, and the sample plate: nothing is cried that is not there.
    #[test]
    fn three_d_and_sample_jobs_raise_no_false_alarm() {
        use crate::cam::mesh;
        let mut j = Job { geometry: mesh::geometry(mesh::load("stl", include_bytes!("../../samples/dome.stl")).unwrap()), ..Default::default() };
        j.stock.top = 1.0;
        j.stock.side = 3.0;
        j.place();
        j.ops.push(Op::new(OpKind::Rough));
        j.ops.push(Op::new(OpKind::Surface));
        j.ops.push(Op::new(OpKind::Waterline));
        let posted = post(&j);
        let found = scan(&j, &posted);
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} {}", h.kind, h.toolpath, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
        assert!(found.moves > 500, "{}", found.moves);
        let mut p = Job { geometry: crate::cam::import::load("dxf", include_str!("../../samples/plate.dxf")).unwrap(), ..Default::default() };
        p.place();
        for kind in [OpKind::Face, OpKind::Contour, OpKind::Pocket, OpKind::Drill] {
            p.ops.push(Op::new(kind));
        }
        let found = scan(&p, &post(&p));
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} {}", h.kind, h.toolpath, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
    }

    #[test]
    fn rapids_shanks_and_holders_in_the_stock_are_found() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        // a rapid straight across the middle of the block, 5 mm down in solid stock
        let hand = by_hand(&j, "G0 X50. Y30.\nG0 Z-5.\nG0 X80.\nG0 Z30.\n");
        let found = scan(&j, &hand);
        let rapid: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::RapidInStock).collect();
        assert_eq!(rapid.len(), 1, "{:?}", found.hits);
        assert!(rapid[0].moves >= 2 && (rapid[0].deep - 5.0).abs() < 0.01 && rapid[0].tool == 1, "{:?}", rapid[0]);
        let at = rapid[0].at.unwrap();
        assert!((at[0] - 50.0).abs() < 1e-6 && at[2] < 0.0 && rapid[0].says().contains("at rapid through stock"), "{}", rapid[0].says());
        // the same moves at a feed are a cut, not a collision; and a rapid back along the slot it cut is clear
        let cut = by_hand(&j, "G0 X50. Y30.\nG1 Z-5. F100.\nG1 X80. F300.\nG0 X50.\nG0 Z30.\n");
        assert!(scan(&j, &cut).hits.is_empty(), "{:?}", scan(&j, &cut).hits);
        // deeper than the flutes are long: the shank is in the stock
        j.ops[0].flute_len = 4.0;
        let deep = by_hand(&j, "G0 X50. Y30.\nG1 Z-9. F100.\nG1 X60. F300.\nG0 Z30.\n");
        let found = scan(&j, &deep);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ShankInStock && (h.deep - 5.0).abs() < 0.01), "{:?}", found.hits);
        // a short tool in a wide holder, down a slot only as wide as the cutter: the holder meets the top of the stock
        j.ops[0].flute_len = 0.0;
        j.ops[0].stickout = 6.0;
        j.ops[0].holder_dia = 30.0;
        let found = scan(&j, &deep);
        let holder = found.hits.iter().find(|h| h.kind == HitKind::HolderInStock).expect("the holder");
        assert!((holder.deep - 3.0).abs() < 0.01 && holder.says().starts_with("the holder of T1 runs into the stock"), "{:?}", holder);
        // sticking out far enough, it clears
        j.ops[0].stickout = 12.0;
        assert!(!scan(&j, &deep).hits.iter().any(|h| h.kind == HitKind::HolderInStock));
        // two toolpaths with the same tool, held differently: each is checked as it is held itself
        let mut k = plate();
        k.ops.push(Op { depth: 1.0, ..Op::new(OpKind::Face) });
        k.ops.push(Op { chains: vec![1], depth: 10.0, step_down: 10.0, stickout: 5.0, holder_dia: 60.0, ..Op::new(OpKind::Pocket) });
        let found = scan(&k, &post(&k));
        let holder: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::HolderInStock).collect();
        assert!(holder.len() == 1 && holder[0].toolpath == "Pocket" && holder[0].line.is_some(), "{:?}", found.hits.iter().map(|h| (h.kind, h.toolpath.clone())).collect::<Vec<_>>());
    }

    #[test]
    fn holding_devices_are_found_by_tool_and_holder_and_among_themselves() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // a rapid at 10 mm above the stock, across a clamp that stands 15 mm above it
        let hand = by_hand(&j, "G0 X50. Y-20.\nG0 Z10.\nG0 Y90.\nG0 Z30.\n");
        let found = scan(&j, &hand);
        let hit = found.hits.iter().find(|h| h.kind == HitKind::ToolInHolding).expect("the clamp");
        assert!(hit.with == "Strap" && hit.says().contains("T1 runs into Strap"), "{:?}", hit);
        // at 20 mm it passes over; asked to keep 6 mm away, it no longer does
        let over = by_hand(&j, "G0 X50. Y-20.\nG0 Z20.\nG0 Y90.\nG0 Z30.\n");
        assert!(scan(&j, &over).hits.is_empty());
        j.hold_clear = 6.0;
        assert!(scan(&j, &over).hits.iter().any(|h| h.kind == HitKind::ToolInHolding));
        j.hold_clear = 0.0;
        // the cutter passes beside the clamp, clear of it; its wide holder, lower than the clamp's top, does not
        let beside = by_hand(&j, "G0 X30. Y-20.\nG0 Z8.\nG0 Y90.\nG0 Z30.\n");
        assert!(scan(&j, &beside).hits.is_empty(), "{:?}", scan(&j, &beside).hits);
        j.ops[0].stickout = 4.0;
        j.ops[0].holder_dia = 40.0;
        let found = scan(&j, &beside);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HolderInHolding && h.with == "Strap"), "{:?}", found.hits);
        // two devices in one place, and one typed into the stock
        j.clamps.push(Clamp { name: "Second strap".into(), at: [45.0, 55.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        j.clamps.push(Clamp { name: "Sunk".into(), at: [10.0, 10.0], drop: 5.0, ..Default::default() });
        let found = scan(&j, &over);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HoldingOverlap && h.with.contains("Strap and Second strap")), "{:?}", found.hits);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HoldingInStock && h.with.contains("Sunk")));
        // a toolpath the post left out for running into a device is listed with the rest
        j.clamps.truncate(1);
        j.ops[0].stickout = 0.0;
        j.clamps[0].at = [-10.0, 20.0];
        // (with collisions avoided the contour lifts over the clamp: nothing left to find, and it is said what was done)
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:?}", found.hits);
        assert!(found.avoided.len() == 1 && found.avoided[0].contains("lifts over Strap"), "{:?}", found.avoided);
        // (not avoided, the post leaves the toolpath out, and that is in the list)
        j.collide.avoid = false;
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.toolpath == "Contour" && h.says().contains("left out of the program")), "{:?}", found.hits);
        assert!(found.avoided.is_empty());
    }

    // ---- the lathe ----

    fn shaft() -> Job {
        use crate::cam::turn::TurnJob;
        let mut g = crate::cam::Geometry::default();
        g.chains.push(Chain { pts: vec![[50.0, 0.0], [50.0, 10.0], [30.0, 10.0], [30.0, 7.0], [27.0, 7.0], [27.0, 10.0], [20.0, 10.0], [20.0, 15.0], [0.0, 15.0], [0.0, 0.0]], closed: false, ..Default::default() });
        let mut j = Job { geometry: g, ..Default::default() };
        let mut t = TurnJob::default();
        t.rebuild(&j.geometry);
        j.turn = Some(t);
        j
    }

    /// A lathe program written by hand for the job: what a toolpath would not write.
    fn turned_by_hand(moves: &str) -> Posted {
        Posted { text: format!("%\nO1000\nG28 U0. W0.\nT0101\nG97 S800 M3\nG0 X60. Z5.\n{}G28 U0. W0.\nM30\n%\n", moves), notes: Vec::new(), summary: Vec::new(), gain: None }
    }

    #[test]
    fn a_sound_lathe_job_has_no_collisions() {
        use crate::cam::turn::{TurnKind, TurnOp};
        let mut j = shaft();
        for kind in [TurnKind::Face, TurnKind::Centre, TurnKind::Rough, TurnKind::Finish, TurnKind::Groove, TurnKind::Thread, TurnKind::PartOff] {
            j.turn.as_mut().unwrap().ops.push(TurnOp::new(kind));
        }
        let posted = post(&j);
        let found = scan(&j, &posted);
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} line {:?}: {}", h.kind, h.toolpath, h.line, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
        assert!(found.moves > 40 && found.checked.iter().any(|c| c.contains("turning moves")), "{} {:?}", found.moves, found.checked);
        // boring a bush, after drilling it: none there either
        let mut g = crate::cam::Geometry::default();
        g.chains.push(Chain { pts: vec![[30.0, 20.0], [0.0, 20.0], [0.0, 6.0], [10.0, 6.0], [10.0, 10.0], [30.0, 10.0]], closed: true, ..Default::default() });
        let mut b = Job { geometry: g, ..Default::default() };
        let mut t = crate::cam::turn::TurnJob::default();
        t.rebuild(&b.geometry);
        b.turn = Some(t);
        for kind in [TurnKind::Face, TurnKind::Drill, TurnKind::BoreRough, TurnKind::BoreFinish, TurnKind::Rough, TurnKind::Finish] {
            let mut op = TurnOp::new(kind);
            if kind == TurnKind::Drill {
                op.width = 10.0;
            }
            b.turn.as_mut().unwrap().ops.push(op);
        }
        let found = scan(&b, &post(&b));
        let moving: Vec<String> = found.hits.iter().filter(|h| h.at.is_some()).map(|h| format!("{:?} {} line {:?}: {}", h.kind, h.toolpath, h.line, h.says())).collect();
        assert!(moving.is_empty(), "{:#?}", moving);
    }

    #[test]
    fn rapids_into_the_bar_the_jaws_and_the_centre_are_found_on_a_lathe() {
        use crate::cam::turn::{TurnKind, TurnOp};
        let mut j = shaft();
        j.turn.as_mut().unwrap().ops.push(TurnOp::new(TurnKind::Rough));
        let bar = j.turn.as_ref().unwrap().bar_radius();
        // a rapid in to a 20 mm diameter, 10 mm back from the face, in solid bar
        let hand = turned_by_hand("G0 Z-10.\nG0 X20.\nG0 X60.\n");
        let found = scan(&j, &hand);
        let rapid: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::RapidInStock).collect();
        assert_eq!(rapid.len(), 1, "{:?}", found.hits);
        assert!(rapid[0].lathe && rapid[0].deep > 1.0 && rapid[0].deep <= bar, "{:?}", rapid[0]);
        // (said as a lathe says it: a diameter and a Z, no Y)
        assert!(rapid[0].says().contains("first at X") && rapid[0].says().contains(" Z-10") && !rapid[0].says().contains(" Y"), "{}", rapid[0].says());
        // the same at a feed is a cut; and a rapid back out the way it came, and along over what was turned, is clear
        let cut = turned_by_hand("G0 Z-10.\nG1 X20. F0.1\nG0 X60.\nG0 Z2.\nG0 X24.\nG1 Z-9.8 F0.2\nG0 X26.\nG0 Z2.\n");
        assert!(scan(&j, &cut).hits.is_empty(), "{:?}", scan(&j, &cut).hits);
        // in front of the bar there is nothing to hit, however near the centre line
        let clear = turned_by_hand("G0 Z3.\nG0 X0.\nG0 X60.\n");
        assert!(scan(&j, &clear).hits.is_empty());
        // a cut along the part at 16 mm diameter, where the finished part is 20: 2 mm inside its outline
        let deep = turned_by_hand("( ROUGH TURN )\nG0 X16. Z2.\nG1 Z-15. F0.2\nG0 X60.\nG0 Z2.\n");
        let found = scan(&j, &deep);
        let gouge = found.hits.iter().find(|h| h.kind == HitKind::Gouge).expect("the cut into the part");
        assert!(gouge.toolpath == "Rough turn" && gouge.at.is_some() && gouge.deep > 1.5 && gouge.deep < 2.6, "{:?}", gouge);
        assert!(gouge.says().contains("cuts into the part's outline") && gouge.says().contains("first at X16"), "{}", gouge.says());
        // a hole drilled up a part that is drawn solid: the drawing has metal there
        {
            let mut solid = shaft();
            solid.turn.as_mut().unwrap().ops.push(TurnOp { width: 8.0, ..TurnOp::new(TurnKind::Drill) });
            let found = scan(&solid, &post(&solid));
            let hole = found.hits.iter().find(|h| h.kind == HitKind::Gouge).expect("the hole");
            assert!(hole.toolpath == "Drill" && (hole.deep - 4.0).abs() < 0.01 && hole.says().contains("the drawing has metal there"), "{:?} {}", hole, hole.says());
        }
        // a grooving blade set where the part has no groove as wide as it is: its tip is in the groove that is
        // drawn, and the rest of its width is in the part beside it
        {
            use crate::cam::turn::TurnOp as Op2;
            let mut g = shaft();
            g.turn.as_mut().unwrap().ops.push(Op2 { width: 3.0, ..Op2::new(TurnKind::Groove) });
            // (the drawing's groove is 3 mm wide, 14 dia, 20 to 23 mm back from the face: the blade belongs at Z-23)
            let right = turned_by_hand("( GROOVE )\nG0 Z-23.\nG0 X34.\nG1 X14. F0.05\nG0 X60.\n");
            assert!(!scan(&g, &right).hits.iter().any(|h| h.kind == HitKind::Gouge), "{:?}", scan(&g, &right).hits);
            // set 1.5 mm too far forward, half the blade is in the 20 dia in front of the groove
            let off = turned_by_hand("( GROOVE )\nG0 Z-21.5\nG0 X34.\nG1 X14. F0.05\nG0 X60.\n");
            let found = scan(&g, &off);
            assert!(found.hits.iter().any(|h| h.kind == HitKind::Gouge && h.toolpath == "Groove" && h.deep > 2.5), "{:?}", found.hits);
        }
        // just outside it, nothing
        let fine = turned_by_hand("( ROUGH TURN )\nG0 X20.2 Z2.\nG1 Z-15. F0.2\nG0 X60.\nG0 Z2.\n");
        assert!(!scan(&j, &fine).hits.iter().any(|h| h.kind == HitKind::Gouge), "{:?}", scan(&j, &fine).hits);
        // right back at the chuck: the jaws
        let (jaws, _) = j.turn.as_ref().unwrap().chuck_z();
        let back = turned_by_hand(&format!("G0 X{:.1}\nG0 Z{:.1}\nG0 Z5.\n", bar * 2.0 + 2.0, jaws - 3.0));
        let found = scan(&j, &back);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "the chuck's jaws"), "{:?}", found.hits);
        // a job whose bar is let out too little: avoided, roughing and finishing stop short of the jaws and say so
        {
            let mut short = shaft();
            let t = short.turn.as_mut().unwrap();
            t.ops.push(TurnOp::new(TurnKind::Rough));
            t.ops.push(TurnOp::new(TurnKind::Finish));
            t.machine.stick_out = t.length() * 0.6;
            let posted = post(&short);
            let found = scan(&short, &posted);
            assert!(!found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
            assert!(found.avoided.len() == 2 && found.avoided.iter().all(|a| a.contains("to keep clear of the chuck's jaws")), "{:?}", found.avoided);
            // not avoided: they run into the jaws, as before
            short.collide.avoid = false;
            let found = scan(&short, &post(&short));
            assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "the chuck's jaws"), "{:?}", found.hits);
        }
        // with the tailstock in, a tool taken to the centre line in front of the face meets its centre
        let t = j.turn.as_mut().unwrap();
        t.tail_body = 20.0;
        t.ops.insert(0, TurnOp::new(TurnKind::TailIn));
        let name = t.ops[1].name.to_uppercase();
        let hand = turned_by_hand(&format!("( {} )\nG0 Z1.\nG0 X4.\nG0 X60.\n", name));
        let found = scan(&j, &hand);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "the tailstock's centre" && h.toolpath == j.turn.as_ref().unwrap().ops[1].name), "{:?}", found.hits);
        // a drill sent at rapid into the face
        let t = j.turn.as_mut().unwrap();
        t.ops.clear();
        t.ops.push(TurnOp { width: 8.0, ..TurnOp::new(TurnKind::Drill) });
        let name = t.ops[0].name.to_uppercase();
        let hand = turned_by_hand(&format!("( {} )\nG0 X0.\nG0 Z-5.\nG0 Z5.\n", name));
        let found = scan(&j, &hand);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::RapidInStock && h.toolpath == j.turn.as_ref().unwrap().ops[0].name), "{:?}", found.hits);
        // drilled at a feed first, the rapid back down its own hole is clear
        let hand = turned_by_hand(&format!("( {} )\nG0 X0.\nG1 Z-12. F0.1\nG0 Z2.\nG0 Z-11.\nG0 Z5.\n", name));
        // (the hole itself is in a part drawn solid, which is another matter: no rapid goes through metal)
        assert!(!scan(&j, &hand).hits.iter().any(|h| h.kind == HitKind::RapidInStock), "{:?}", scan(&j, &hand).hits);
    }

    // ---- machines that cut right through: wire EDM, plasma, laser, waterjet ----

    #[test]
    fn a_wire_machine_keeps_its_wire_off_what_holds_the_stock() {
        use crate::cam::wire::WireJob;
        let mut j = plate();
        j.wire = Some(WireJob::default());
        // the outside of the plate and the window in it, three passes each: a sound job, wire cut between the two
        j.ops.push(Op { chains: vec![0], wire_passes: 3, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], wire_passes: 2, ..Op::new(OpKind::Contour) });
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        assert!(found.moves > 20 && found.checked.iter().any(|c| c.contains("the wire")), "{} {:?}", found.moves, found.checked);
        // a clamp lying across the edge the wire runs round: the wire would cut into it
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // avoided: a wire cannot lift over, so that outline is not cut; the window in the plate still is
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        assert!(found.avoided.len() == 1 && found.avoided[0].starts_with("Contour: an outline is not cut, to keep clear of Strap"), "{:?}", found.avoided);
        assert!(posted.summary[0].is_none() && posted.summary[1].is_some(), "{:?}", posted.summary);
        // not avoided, it is cut, and found
        j.collide.avoid = false;
        let found = scan(&j, &post(&j));
        let hit = found.hits.iter().find(|h| h.kind == HitKind::ToolInHolding).expect("the clamp");
        assert!(hit.with == "Strap" && hit.says().starts_with("the wire runs into Strap") && hit.toolpath == "Contour", "{:?} {}", hit, hit.says());
        // beside the stock and below its top, it is in the wire's way all the same: the wire runs from above to below
        j.clamps[0] = Clamp { name: "Side".into(), at: [106.0, 20.0], size: [20.0, 20.0], height: -5.0, drop: 15.0, ..Default::default() };
        assert!(scan(&j, &post(&j)).hits.is_empty(), "{:?}", scan(&j, &post(&j)).hits);
        j.clamps[0].at[0] = 100.5;
        j.hold_clear = 2.0;
        assert!(scan(&j, &post(&j)).hits.iter().any(|h| h.with == "Side"));
        j.hold_clear = 0.0;
        j.clamps.clear();
        // a rapid over the stock with the wire still threaded
        let w = j.wire.clone().unwrap();
        let hand = Posted { text: format!("%\nO1000\n( WIRE EDM )\nG0 G90 X-10. Y-10.\n{}\nG1 X20. Y20. F5.\nG0 X60. Y30.\n{}\nG0 X80. Y40.\nM30\n%\n", w.thread, w.cut), notes: Vec::new(), summary: Vec::new(), gain: None };
        let found = scan(&j, &hand);
        let rapid: Vec<&Hit> = found.hits.iter().filter(|h| h.kind == HitKind::ThreadedRapid).collect();
        assert!(rapid.len() == 1 && rapid[0].moves == 1 && rapid[0].says().contains("wire still threaded"), "{:?}", found.hits);
    }

    /// A nest for the plate's stock, as a model: a base 170 x 130 x 10 with a wall 10 thick and 10 tall
    /// all round it. The stock sits in the pocket with 20 mm to spare on every side.
    fn nest() -> crate::cam::fixture::Solid {
        use crate::cam::fixture::tests::block;
        let mut tris = block([0.0, 0.0, 0.0], [170.0, 130.0, 10.0]);
        tris.extend(block([0.0, 0.0, 10.0], [10.0, 130.0, 20.0]));
        tris.extend(block([160.0, 0.0, 10.0], [170.0, 130.0, 20.0]));
        tris.extend(block([10.0, 0.0, 10.0], [160.0, 10.0, 20.0]));
        tris.extend(block([10.0, 120.0, 10.0], [160.0, 130.0, 20.0]));
        crate::cam::fixture::Solid::new(crate::cam::mesh::Mesh { tris, face: Vec::new() }, "nest.stl").unwrap()
    }

    #[test]
    fn a_fixture_from_a_model_file_sits_the_stock_in_its_pocket() {
        let mut j = plate();
        let k = j.add_fixture_model("Nest", nest());
        // centred under the stock, and raised until the stock sits on the floor of the pocket: the walls
        // stand 10 mm up its sides, and that is not being inside it
        let (lo, hi) = j.clamps[k].span(j.top);
        assert!((lo[0] - -35.0).abs() < 1e-9 && (lo[1] - -35.0).abs() < 1e-9 && (lo[2] - -30.0).abs() < 1e-6, "{:?}", lo);
        assert!((hi[0] - 135.0).abs() < 1e-9 && (hi[1] - 95.0).abs() < 1e-9 && (hi[2] - -10.0).abs() < 1e-6, "{:?}", hi);
        assert!(j.clamps[k].fixture && !j.clamp_in_stock(&j.clamps[k]));
        assert!(!scan(&j, &post(&j)).hits.iter().any(|h| matches!(h.kind, HitKind::HoldingInStock | HitKind::HoldingOverlap)));
        // the same box with no shape to it is a block the stock is buried in
        let boxed = Clamp { shape: None, ..j.clamps[k].clone() };
        assert!(j.clamp_in_stock(&boxed));
        // raised 5 mm it is in the stock, and is let down again until the stock sits on it
        j.clamps[k].height += 5.0;
        j.clamps[k].fit_shape();
        assert!(j.clamp_in_stock(&j.clamps[k]));
        assert!(j.settle_clamp(k) && !j.settle_clamp(k));
        assert!((j.clamps[k].span(j.top).1[2] - -10.0).abs() < 1e-6);
        // moved until a wall is under the stock: let down until the stock sits on the wall
        j.clamps[k].at[0] += 40.0;
        assert!(j.settle_clamp(k));
        assert!((j.clamps[k].span(j.top).1[2] - -20.0).abs() < 1e-6, "{:?}", j.clamps[k].span(j.top));
        j.clamps[k].at[0] -= 40.0;
        j.clamps[k].height += 10.0;
        j.clamps[k].fit_shape();
        // a quarter turn is about its middle, and its box turns with it
        let before = j.clamps[k].span(j.top);
        j.clamps[k].turn_shape();
        let (lo, hi) = j.clamps[k].span(j.top);
        assert!((hi[0] - lo[0] - 130.0).abs() < 1e-9 && (hi[1] - lo[1] - 170.0).abs() < 1e-9 && (lo[0] + hi[0] - 100.0).abs() < 1e-9 && (lo[1] + hi[1] - 60.0).abs() < 1e-9, "{:?} {:?}", lo, hi);
        assert_eq!((lo[2], hi[2]), (before.0[2], before.1[2]));
        for _ in 0..3 {
            j.clamps[k].turn_shape();
        }
        assert_eq!(j.clamps[k].span(j.top), before);
        // what the library keeps of it: its size, and its model by name
        let item = j.held_item(k, "My nest").unwrap();
        assert!(item.kind == 2 && item.size == [170.0, 130.0] && item.height == 20.0 && item.model.ends_with(".stl") && item.model.len() == 20, "{:?}", item);
        assert_eq!(item.more(), "from a model file");
        // and the job, written to a file and read back, has the same fixture standing in the same place
        let back: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap()).unwrap();
        assert_eq!(back.clamps, j.clamps);
        let (was, now) = (j.clamps[k].placed(j.top).unwrap(), back.clamps[k].placed(back.top).unwrap());
        for at in [[-30.0, 30.0], [-15.0, 30.0], [50.0, 30.0], [200.0, 30.0]] {
            assert_eq!(was.floor(at[0], at[1], 3.0), now.floor(at[0], at[1], 3.0), "{:?}", at);
        }
    }

    #[test]
    fn a_fixture_from_a_model_file_is_kept_out_of_by_its_shape_and_not_its_box() {
        let mut j = plate();
        j.hold_clear = 0.0;
        let k = j.add_fixture_model("Nest", nest());
        // round the outside of the part, right down to the underside of the stock: in the gap between the
        // stock and the walls of the nest, and down to the floor of its pocket
        j.ops.push(Op { chains: vec![0], depth: 20.0, step_down: 5.0, diameter: 6.0, ..Op::new(OpKind::Contour) });
        let posted = post(&j);
        assert!(!posted.notes.iter().any(|n| n.contains("left out")), "{:#?}", posted.notes);
        let found = scan(&j, &posted);
        assert!(!found.hits.iter().any(|h| matches!(h.kind, HitKind::ToolInHolding | HitKind::HolderInHolding)), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        // the same fixture as nothing but its box would have stopped it: the box takes in the gap
        let mut boxed = j.clone();
        boxed.clamps[k].shape = None;
        assert!(post(&boxed).notes.iter().any(|n| n.starts_with("Contour: left out of the program, because the tool would run into Nest")), "{:#?}", post(&boxed).notes);
        // half a millimetre deeper is into the floor of the pocket, and is not posted
        j.ops[0].depth = 20.5;
        assert!(post(&j).notes.iter().any(|n| n.starts_with("Contour: left out of the program, because the tool would run into Nest")), "{:#?}", post(&j).notes);
        j.ops[0].depth = 20.0;
        // (the cutter runs 19 mm from the wall.) With tools kept 15 mm from what holds the stock it still goes;
        // kept 20 mm from it, the cutter in the gap is too near the wall
        j.hold_clear = 15.0;
        assert!(!post(&j).notes.iter().any(|n| n.contains("left out")), "{:#?}", post(&j).notes);
        j.hold_clear = 20.0;
        assert!(post(&j).notes.iter().any(|n| n.contains("left out of the program, because the tool would come within 20 mm of Nest")), "{:#?}", post(&j).notes);
        j.hold_clear = 0.0;
        // an outline drawn out across the left-hand wall: above the wall's top it passes over, below it it is stopped
        j.geometry.chains.push(Chain { pts: vec![[-45.0, 20.0], [-12.0, 20.0], [-12.0, 40.0], [-45.0, 40.0]], closed: true, ..Default::default() });
        j.ops.push(Op { name: "Across".into(), chains: vec![2], depth: 8.0, step_down: 4.0, diameter: 6.0, ..Op::new(OpKind::Contour) });
        assert!(!post(&j).notes.iter().any(|n| n.contains("left out")), "{:#?}", post(&j).notes);
        j.ops[1].depth = 15.0;
        assert!(post(&j).notes.iter().any(|n| n.starts_with("Across: left out of the program, because the tool would run into Nest")), "{:#?}", post(&j).notes);
    }

    #[test]
    fn the_tool_and_its_holder_are_found_in_a_fixture_from_a_model_file() {
        let mut j = plate();
        j.hold_clear = 0.0;
        j.add_fixture_model("Nest", nest());
        j.ops.push(Op { chains: vec![0], depth: 5.0, diameter: 6.0, ..Op::new(OpKind::Contour) });
        // down in the gap beside the stock, to the floor of the pocket: nothing met
        let gap = by_hand(&j, "G0 X-15. Y30.\nG1 Z-20. F100.\nG1 Y40. F300.\nG0 Z30.\n");
        let found = scan(&j, &gap);
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        // half a millimetre further is into the floor
        let floor = by_hand(&j, "G0 X-15. Y30.\nG1 Z-20.5 F100.\nG0 Z30.\n");
        let found = scan(&j, &floor);
        let hit = found.hits.iter().find(|h| h.kind == HitKind::ToolInHolding).expect("the floor of the pocket");
        assert!((hit.deep - 0.5).abs() < 0.01 && hit.with == "Nest", "{:?}", hit);
        // down onto the wall, which stands 10 mm above the floor: 5 mm into it
        let wall = by_hand(&j, "G0 X-30. Y30.\nG1 Z-15. F100.\nG0 Z30.\n");
        let found = scan(&j, &wall);
        let hit = found.hits.iter().find(|h| h.kind == HitKind::ToolInHolding).expect("the wall");
        assert!((hit.deep - 5.0).abs() < 0.01 && hit.with == "Nest" && hit.says().contains("Nest"), "{:?} {}", hit, hit.says());
        // over the wall, above its top, is clear
        let over = by_hand(&j, "G0 X-15. Y30.\nG0 Z-9.\nG1 X-45. F300.\nG0 Z30.\n");
        assert!(!scan(&j, &over).hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:?}", scan(&j, &over).hits);
        // a short tool in a wide holder, down in the gap: the cutter is clear, the holder comes down on the wall
        j.ops[0].stickout = 6.0;
        j.ops[0].holder_dia = 30.0;
        let short = by_hand(&j, "G0 X-15. Y30.\nG1 Z-19. F100.\nG0 Z30.\n");
        let found = scan(&j, &short);
        let hit = found.hits.iter().find(|h| h.kind == HitKind::HolderInHolding).expect("the holder on the wall");
        assert!((hit.deep - 3.0).abs() < 0.01 && hit.with == "Nest", "{:?}", hit);
        assert!(!found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:?}", found.hits);
    }

    #[test]
    fn what_holds_the_stock_goes_with_it_when_the_zero_moves() {
        use crate::cam::{OriginXY, Placement, ZeroZ};
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9);
        let mut j = plate();
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        j.add_fixture_plate(None, 18.0);
        j.add_fixture_model("Nest", nest());
        let before: Vec<([f64; 3], [f64; 3])> = j.clamps.iter().map(|c| c.span(j.top)).collect();
        // the zero moved from the part's corner to the middle of the stock: everything is 50 mm and 30 mm
        // nearer the zero, the strap, the plate and the nest with it
        j.placement.origin = OriginXY::StockCentre;
        j.place();
        assert_eq!(j.stock_box.map(|b| [b.0[0], b.0[1]]), Some([-55.0, -35.0]));
        for (c, was) in j.clamps.iter().zip(&before) {
            let (lo, hi) = c.span(j.top);
            assert!(near(lo, [was.0[0] - 50.0, was.0[1] - 30.0, was.0[2]]) && near(hi, [was.1[0] - 50.0, was.1[1] - 30.0, was.1[2]]), "{}: {:?} {:?}", c.name, lo, hi);
            assert!(!j.clamp_in_stock(c), "{}", c.name);
        }
        // Z0 moved to the bottom of the part: they stand as high against the stock as before
        j.placement.zero = ZeroZ::PartBottom;
        j.place();
        assert_eq!(j.top, 20.0);
        for (c, was) in j.clamps.iter().zip(&before) {
            assert!(near(c.span(j.top).0, [was.0[0] - 50.0, was.0[1] - 30.0, was.0[2] + 20.0]), "{}", c.name);
        }
        // and back again: where they began
        j.placement = Placement::default();
        j.place();
        for (c, was) in j.clamps.iter().zip(&before) {
            assert!(near(c.span(j.top).0, was.0) && near(c.span(j.top).1, was.1), "{}", c.name);
        }
        // more stock left all round moves nothing: the middle of the stock is where it was
        j.stock.side = 12.0;
        j.place();
        assert!(near(j.clamps[0].span(j.top).0, before[0].0));
        j.stock.side = 5.0;
        j.place();
        // each setup has its own holding devices, where they were put against its own stock
        j.placement.origin = OriginXY::StockCentre;
        j.place();
        let first = j.clamps.clone();
        j.add_setup();
        assert!(j.clamps.is_empty());
        j.placement.origin = OriginXY::PartCorner;
        j.place();
        j.clamps.push(Clamp { name: "Other side".into(), at: [10.0, 10.0], ..Default::default() });
        let second = j.clamps.clone();
        j.activate(0);
        assert_eq!(j.clamps, first);
        j.activate(1);
        assert_eq!(j.clamps, second);
        // a job written before any of this was kept reads as it was, and its clamps stay put until its stock moves
        let mut old: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap().replace("\"held_at\":", "\"held_at_was\":")).unwrap();
        assert!(old.held_at.is_none());
        old.place();
        assert_eq!(old.clamps, second);
    }

    #[test]
    fn a_zero_put_on_a_fixture_stays_on_the_fixture() {
        use crate::cam::{OriginXY, ZeroZ};
        let near = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-6);
        let mut j = plate();
        j.hold_clear = 0.0;
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        let k = j.add_fixture_model("Nest", nest());
        assert_eq!(j.zero_on_fixture(), (false, false));
        // the zero put on the nest's front left corner, at the top of its wall: the part's own corner is then
        // 35 mm in from it each way, and the top of the stock 10 mm above it
        assert!(j.set_zero_on_fixture(k, [-35.0, -35.0, -10.0], true, true));
        assert_eq!((j.placement.origin, j.placement.zero), (OriginXY::Fixture, ZeroZ::Fixture));
        j.place();
        assert_eq!(j.zero_on_fixture(), (true, true));
        assert!(near(j.fixture_zero().unwrap().1, [0.0; 3]), "{:?}", j.fixture_zero());
        assert!(near(j.clamps[k].span(j.top).0, [0.0, 0.0, -20.0]) && near(j.clamps[k].span(j.top).1, [170.0, 130.0, 0.0]), "{:?}", j.clamps[k].span(j.top));
        let (slo, shi) = j.stock_box.unwrap();
        assert!(near(slo, [30.0, 30.0, -10.0]) && near(shi, [140.0, 100.0, 10.0]), "{:?} {:?}", slo, shi);
        assert!((j.geometry.chains[0].pts[0][0] - 35.0).abs() < 1e-6 && (j.geometry.chains[0].pts[0][1] - 35.0).abs() < 1e-6 && j.top == 10.0);
        // (the strap is on the stock still, and the stock still sits in the nest)
        assert!(near(j.clamps[0].span(j.top).0, [75.0, 85.0, 10.0]) && !j.clamp_in_stock(&j.clamps[k]));
        // placed again, nothing moves
        let was = (j.clamps.clone(), j.stock_box, j.geometry.clone());
        j.place();
        assert!(near(j.clamps[k].span(j.top).0, was.0[k].span(j.top).0) && j.stock_box == was.1 && j.geometry.chains == was.2.chains);
        // the program is in the fixture's coordinates: the contour round the part runs 35 mm in from the zero
        j.ops.push(Op { chains: vec![0], depth: 20.0, step_down: 5.0, diameter: 6.0, ..Op::new(OpKind::Contour) });
        let posted = post(&j);
        assert!(!posted.notes.iter().any(|n| n.contains("left out")), "{:#?}", posted.notes);
        assert!(posted.text.contains("X0 Y0 ON THE FIXTURE NEST") && posted.text.contains("Z0 ON THE FIXTURE NEST"), "{}", posted.text.lines().take(12).collect::<Vec<_>>().join("\n"));
        assert!(scan(&j, &posted).hits.is_empty(), "{:#?}", scan(&j, &posted).hits.iter().map(|h| (h.kind, h.says())).collect::<Vec<_>>());
        // ---- the fixture moved 7 mm to the right under the part: in the program's coordinates the fixture is
        // where it was, and the part, its stock and the strap on it are 7 mm to the left ----
        j.clamps[k].at[0] += 7.0;
        j.place();
        assert!(near(j.clamps[k].span(j.top).0, [0.0, 0.0, -20.0]) && near(j.fixture_zero().unwrap().1, [0.0; 3]));
        assert!(near(j.stock_box.unwrap().0, [23.0, 30.0, -10.0]) && near(j.clamps[0].span(j.top).0, [68.0, 85.0, 10.0]));
        j.clamps[k].at[0] -= 7.0;
        j.place();
        // ---- turned a quarter turn about its middle: the zero is on the same corner of the fixture, which is
        // now its front right one, and still the zero ----
        j.clamps[k].turn_shape();
        j.place();
        let (lo, hi) = j.clamps[k].span(j.top);
        assert!(near(j.fixture_zero().unwrap().1, [0.0; 3]) && near([hi[0], lo[1], hi[2]], [0.0; 3]), "{:?} {:?}", lo, hi);
        for _ in 0..3 {
            j.clamps[k].turn_shape();
        }
        j.place();
        assert!(near(j.stock_box.unwrap().0, [30.0, 30.0, -10.0]));
        // ---- kept in the library, it takes its zero with it; on another job with the same stock the part is
        // at the same place from the zero ----
        let item = j.held_item(k, "Nest with a zero").unwrap();
        assert!(item.zero_axes == 3 && item.zero.is_some() && item.more() == "from a model file, with X0 Y0 Z0 on it", "{:?}", item);
        let mut other = plate();
        let n = other.add_fixture_model(&item.name, nest());
        assert!(other.give_fixture_zero(n, item.zero.unwrap(), item.zero_axes & 1 != 0, item.zero_axes & 2 != 0));
        other.place();
        assert!(near(other.stock_box.unwrap().0, [30.0, 30.0, -10.0]) && near(other.fixture_zero().unwrap().1, [0.0; 3]));
        // ---- the job written to a file and read back is the same, and placing it moves nothing ----
        let mut back: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap()).unwrap();
        assert_eq!(back.clamps, j.clamps);
        back.place();
        assert!(near(back.stock_box.unwrap().0, [30.0, 30.0, -10.0]) && near(back.fixture_zero().unwrap().1, [0.0; 3]));
        // ---- X0 Y0 put back on the part's corner: Z0 is still the fixture's ----
        j.placement.origin = OriginXY::PartCorner;
        j.place();
        assert_eq!(j.zero_on_fixture(), (false, true));
        let z = j.fixture_zero().unwrap().1;
        assert!((z[0] - -35.0).abs() < 1e-6 && (z[1] - -35.0).abs() < 1e-6 && z[2].abs() < 1e-6 && j.top == 10.0, "{:?}", z);
        assert!(j.held_item(k, "Z only").unwrap().zero_axes == 2);
        // ---- the fixture taken off the job: the zero stays where it is, as a picked height ----
        j.remove_clamp(k);
        assert_eq!(j.placement.zero, ZeroZ::Picked);
        j.place();
        assert!(j.top == 10.0 && j.fixture_zero().is_none() && j.zero_on_fixture() == (false, false));
    }

    #[test]
    fn a_torch_keeps_off_clamps_and_may_cut_over_a_fixture() {
        use crate::cam::torch::{TorchJob, TorchKind};
        let mut j = plate();
        j.torch = Some(TorchJob::new(TorchKind::Plasma));
        j.ops.push(Op { chains: vec![0], ..Op::new(OpKind::Contour) });
        j.ops.push(Op { chains: vec![1], ..Op::new(OpKind::Contour) });
        let found = scan(&j, &post(&j));
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        assert!(found.moves > 8 && found.checked.iter().any(|c| c.contains("plasma head")), "{:?}", found.checked);
        // a clamp on the sheet where the cut goes
        j.clamps.push(Clamp { name: "Hold-down".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // avoided: the cut is parted at the clamp, the head lifts over it, and nothing is left to find
        let whole = post(&Job { clamps: Vec::new(), ..j.clone() });
        let parted = post(&j);
        let found = scan(&j, &parted);
        assert!(found.hits.is_empty(), "{:?}", found.hits.iter().map(|h| (h.line, h.says())).collect::<Vec<_>>());
        assert!(found.avoided.iter().any(|a| a.contains("the cut is parted, to keep clear of Hold-down")), "{:?}", found.avoided);
        // (a little less is cut than without the clamp: the bridge; and the torch is lit once more)
        let (cut_whole, cut_parted) = (whole.summary[0].unwrap().0, parted.summary[0].unwrap().0);
        assert!(cut_parted < cut_whole - 15.0 && cut_parted > cut_whole - 60.0, "{} {}", cut_whole, cut_parted);
        // not avoided, it is cut across, and found
        j.collide.avoid = false;
        let found = scan(&j, &post(&j));
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "Hold-down" && h.says().starts_with("the plasma head runs into Hold-down")), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        // a board under the sheet is cut over without a word
        j.clamps.clear();
        j.add_fixture_plate(None, 18.0);
        assert!(scan(&j, &post(&j)).hits.is_empty(), "{:?}", scan(&j, &post(&j)).hits);
        // the same for a laser and a waterjet, each named as itself
        j.clamps.push(Clamp { name: "Hold-down".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        for (kind, name) in [(TorchKind::Laser, "the laser head"), (TorchKind::Waterjet, "the waterjet head")] {
            j.torch = Some(TorchJob::new(kind));
            let found = scan(&j, &post(&j));
            assert!(found.hits.iter().any(|h| h.says().starts_with(&format!("{} runs into Hold-down", name))), "{:?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        }
    }

    #[test]
    fn a_leaning_tool_is_followed_along_its_length() {
        let mut j = plate();
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 50.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        // the tip well clear of the clamp, 30 mm above the stock and beside it; leant over, the tool's length reaches it
        let upright = by_hand(&j, "G0 X50. Y30. Z30.\nG1 X50. Y40. Z20. F300.\nG0 Z40.\n");
        assert!(scan(&j, &upright).hits.is_empty(), "{:?}", scan(&j, &upright).hits);
        let tip_in = by_hand(&j, "G0 X50. Y30. Z30.\nG1 X50. Y60. Z5. A2. F300.\nG0 Z40. A0.\n");
        let found = scan(&j, &tip_in);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.with == "Strap"), "{:?}", found.hits);
        assert!(found.checked.iter().any(|c| c.contains("tilted")), "{:?}", found.checked);
        // far from the clamp, leaning or not, nothing
        let away = by_hand(&j, "G0 X10. Y10. Z30.\nG1 X10. Y12. Z20. A20. F300.\nG0 Z40. A0.\n");
        assert!(!scan(&j, &away).hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:?}", scan(&j, &away).hits);
    }

    /// Three nests side by side on one plate, 200 mm apart, the first under the stock: the same part at each.
    fn on_three_nests() -> (Job, usize) {
        use crate::cam::fixture::tests::block;
        let mut tris = Vec::new();
        for n in 0..3 {
            let x = 200.0 * n as f32;
            tris.extend(block([x, 0.0, 0.0], [x + 170.0, 130.0, 10.0]));
            tris.extend(block([x, 0.0, 10.0], [x + 10.0, 130.0, 20.0]));
            tris.extend(block([x + 160.0, 0.0, 10.0], [x + 170.0, 130.0, 20.0]));
            tris.extend(block([x + 10.0, 0.0, 10.0], [x + 160.0, 10.0, 20.0]));
            tris.extend(block([x + 10.0, 120.0, 10.0], [x + 160.0, 130.0, 20.0]));
        }
        let mut j = plate();
        j.hold_clear = 0.0;
        let k = j.add_fixture_model("Nests", crate::cam::fixture::Solid::new(crate::cam::mesh::Mesh { tris, face: Vec::new() }, "nests.stl").unwrap());
        // (it comes in with its middle nest under the stock)
        j.clamps[k].at[0] += 200.0;
        j.clamps[k].shape.as_mut().unwrap().set_stations_across(&[[200.0, 0.0], [400.0, 0.0]]);
        j.ops.push(Op { chains: vec![0], depth: 20.0, step_down: 5.0, diameter: 6.0, ..Op::new(OpKind::Contour) });
        j.ops.push(Op { name: "Pocket".into(), chains: vec![1], depth: 6.0, step_down: 3.0, diameter: 6.0, ..Op::new(OpKind::Pocket) });
        j.ops.push(Op { name: "Slot".into(), chains: vec![1], depth: 8.0, step_down: 4.0, diameter: 4.0, tool: 2, ..Op::new(OpKind::Contour) });
        (j, k)
    }

    /// Every cutting move of a program: the work offset it is made in, and where from and to.
    fn cuts(text: &str) -> Vec<(u8, [f64; 3], [f64; 3])> {
        let out = crate::gcode::interp::run(&crate::gcode::parse::parse_program(text), &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        out.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| (s.wcs, s.from, s.to)).collect()
    }

    fn same(a: &[([f64; 3], [f64; 3])], b: &[([f64; 3], [f64; 3])], by: [f64; 2]) -> bool {
        let near = |p: [f64; 3], q: [f64; 3]| (p[0] + by[0] - q[0]).abs() < 2e-3 && (p[1] + by[1] - q[1]).abs() < 2e-3 && (p[2] - q[2]).abs() < 2e-3;
        a.len() == b.len() && a.iter().zip(b).all(|(m, n)| near(m.0, n.0) && near(m.1, n.1))
    }

    #[test]
    fn the_same_part_is_made_at_every_station_with_a_work_offset_each() {
        let (j, k) = on_three_nests();
        assert_eq!((j.stations_on(), j.stations()), (Some(k), vec![[0.0, 0.0], [200.0, 0.0], [400.0, 0.0]]));
        assert_eq!(j.stations_posted(), (vec![(54, [0.0, 0.0]), (55, [200.0, 0.0]), (56, [400.0, 0.0])], Vec::new()));
        // the one part, as it is made with no stations
        let mut alone = j.clone();
        alone.clamps[k].shape.as_mut().unwrap().stations.clear();
        let one = post(&alone);
        assert!(!one.text.contains("STATION") && !one.text.contains("G55"));
        let once: Vec<([f64; 3], [f64; 3])> = cuts(&one.text).into_iter().map(|c| (c.1, c.2)).collect();
        assert!(once.len() > 20);

        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        // not a mark is left in the program
        assert!(!posted.text.contains("(<<") && !posted.text.contains("(>>)") && !posted.text.contains("(-") && !posted.text.contains("(!"), "{}", posted.text);
        // every move of the part is made in G54, in G55 and in G56, the same in each
        let all = cuts(&posted.text);
        for wcs in 0..3u8 {
            let there: Vec<([f64; 3], [f64; 3])> = all.iter().filter(|c| c.0 == wcs).map(|c| (c.1, c.2)).collect();
            assert!(same(&once, &there, [0.0, 0.0]), "G{}: {} moves for {}", 54 + wcs, there.len(), once.len());
        }
        assert_eq!(all.len(), once.len() * 3);
        // each tool is called once, and does all three parts before the next: the first tool's two toolpaths
        // are both done at a station before it goes to the next
        assert_eq!(posted.text.lines().filter(|l| l.ends_with(" M6")).count(), 2);
        let order: Vec<&str> = posted.text.lines().filter(|l| l.starts_with("( STATION ") || *l == "( CONTOUR )" || *l == "( POCKET )" || *l == "( SLOT )").collect();
        assert_eq!(order, [
            "( STATION 1 OF 3 - G54 )", "( CONTOUR )", "( POCKET )", "( STATION 2 OF 3 - G55 )", "( CONTOUR )", "( POCKET )", "( STATION 3 OF 3 - G56 )", "( CONTOUR )", "( POCKET )",
            "( STATION 1 OF 3 - G54 )", "( SLOT )", "( STATION 2 OF 3 - G55 )", "( SLOT )", "( STATION 3 OF 3 - G56 )", "( SLOT )",
        ]);
        // how far each toolpath cuts is for all three, and how many lines it comes to, near enough (a tool is not
        // called and put away at every station)
        for n in 0..3 {
            let (a, b) = (one.summary[n].unwrap(), posted.summary[n].unwrap());
            assert!((b.0 - a.0 * 3.0).abs() < 1e-6 && b.1 + 15 >= a.1 * 3 && b.1 <= a.1 * 3 + 15, "toolpath {}: {:?} {:?}", n + 1, a, b);
        }
        // the tool is followed where each station is on the table: nothing is met, in a nest or out of one
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());

        // ---- part by part: the whole of one part, then the whole of the next ----
        let mut by_part = j.clone();
        by_part.stations_order = crate::cam::StationsOrder::ByPart;
        let posted = post(&by_part);
        let order: Vec<&str> = posted.text.lines().filter(|l| l.starts_with("( STATION ") || *l == "( CONTOUR )" || *l == "( POCKET )" || *l == "( SLOT )").collect();
        assert_eq!(order, [
            "( STATION 1 OF 3 - G54 )", "( CONTOUR )", "( POCKET )", "( SLOT )", "( STATION 2 OF 3 - G55 )", "( CONTOUR )", "( POCKET )", "( SLOT )", "( STATION 3 OF 3 - G56 )", "( CONTOUR )", "( POCKET )", "( SLOT )",
        ]);
        assert_eq!(posted.text.lines().filter(|l| l.ends_with(" M6")).count(), 6);
        assert_eq!(cuts(&posted.text).len(), once.len() * 3);
        assert!(scan(&by_part, &posted).hits.is_empty());

        // ---- said at the head of the program, and listed on the setup sheet to set the offsets by ----
        assert!(post(&j).text.contains("( STATIONS: 3 | G54 TO G56 | TOOL BY TOOL )"), "{}", post(&j).text);
        let sheet = crate::cam::output::setup_sheet(&j);
        assert!(sheet.contains("<h3>Stations</h3>") && sheet.contains("<td class=\"n\">3</td><td>G56</td><td class=\"n\">400 mm</td><td class=\"n\">0 mm</td>"), "{}", sheet);
        assert!(sheet.contains("G54 to G56, a station each") && !crate::cam::output::setup_sheet(&alone).contains("<h3>Stations</h3>"));

        // ---- feeds set from what each move takes off: worked out on the one part, and the same at every station ----
        let mut fed = j.clone();
        fed.feed_opt.on = true;
        let mut fed_alone = alone.clone();
        fed_alone.feed_opt.on = true;
        let (posted, one_fed) = (post(&fed), post(&fed_alone));
        assert!(!posted.text.contains("(<<") && !posted.text.contains("(>>)") && !posted.text.contains("(-") && !posted.text.contains("(!"), "{}", posted.text);
        assert_eq!(posted.gain.is_some(), one_fed.gain.is_some(), "{:#?}", posted.notes);
        // (the times it gives are for all three parts)
        let (all, one) = (posted.gain.unwrap(), one_fed.gain.unwrap());
        assert!(one.before > 0.0 && (all.before - 3.0 * one.before).abs() < 1e-6 && (all.after - 3.0 * one.after).abs() < 1e-6, "{all:?} {one:?}");
        let feeds = |text: &str, wcs: &str| -> Vec<String> {
            // (the F words of the moves made in one work offset, in order)
            let mut now = "G54";
            let mut out = Vec::new();
            for l in text.lines().filter(|l| !l.starts_with('(')) {
                if let Some(w) = l.split_whitespace().find(|w| matches!(*w, "G54" | "G55" | "G56")) {
                    now = w;
                }
                if now == wcs {
                    out.extend(l.split_whitespace().filter(|w| w.starts_with('F')).map(str::to_string));
                }
            }
            out
        };
        let want = feeds(&one_fed.text, "G54");
        assert!(want.len() > 5);
        for wcs in ["G54", "G55", "G56"] {
            assert_eq!(feeds(&posted.text, wcs), want, "{wcs}");
        }

        // ---- a work offset each goes no further than G59 ----
        let mut late = j.clone();
        late.wcs = 58;
        let (stations, said) = late.stations_posted();
        assert_eq!(stations, vec![(58, [0.0, 0.0]), (59, [200.0, 0.0])]);
        assert!(said.iter().any(|n| n.starts_with("Stations: only the first 2 of 3 are in the program")), "{:#?}", said);
        let posted = post(&late);
        assert!(posted.text.contains("( STATION 2 OF 2 - G59 )") && posted.notes.iter().any(|n| n.starts_with("Stations: only the first 2 of 3")));
    }

    #[test]
    fn the_same_part_is_made_at_every_station_with_the_coordinates_moved() {
        let (mut j, k) = on_three_nests();
        j.stations_by = crate::cam::StationsBy::Moved;
        assert_eq!(j.stations_posted().0, vec![(54, [0.0, 0.0]), (54, [200.0, 0.0]), (54, [400.0, 0.0])]);
        let mut alone = j.clone();
        alone.clamps[k].shape.as_mut().unwrap().stations.clear();
        let once: Vec<([f64; 3], [f64; 3])> = cuts(&post(&alone).text).into_iter().map(|c| (c.1, c.2)).collect();
        let posted = post(&j);
        assert!(posted.notes.is_empty(), "{:#?}", posted.notes);
        assert!(!posted.text.contains("G55") && posted.text.contains("( STATION 3 OF 3 )"), "{}", posted.text);
        // all of it in G54: the first tool's moves at each station in turn, then the second tool's
        let all: Vec<([f64; 3], [f64; 3])> = cuts(&posted.text).into_iter().inspect(|c| assert_eq!(c.0, 0)).map(|c| (c.1, c.2)).collect();
        assert_eq!(all.len(), once.len() * 3);
        // (where the second tool's moves start in the one part: the first cutting move of Slot)
        let slot = cuts(&post(&Job { ops: alone.ops[..2].to_vec(), ..alone.clone() }).text).len();
        let (first, second) = (&once[..slot], &once[slot..]);
        for n in 0..3 {
            let by = [200.0 * n as f64, 0.0];
            assert!(same(first, &all[slot * n..slot * (n + 1)], by), "the first tool at station {}", n + 1);
            let from = slot * 3 + second.len() * n;
            assert!(same(second, &all[from..from + second.len()], by), "the second tool at station {}", n + 1);
        }
        // followed as it is on the table: nothing met
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty(), "{:#?}", found.hits.iter().map(|h| (h.kind, h.line, h.says())).collect::<Vec<_>>());
        // sub-programs are for a work offset each: with the coordinates moved they are not written, and it is said
        j.post.subs = true;
        let posted = post(&j);
        assert!(!posted.text.contains("M98") && posted.notes.iter().any(|n| n.starts_with("Sub-programs are not written while the stations")), "{:#?}", posted.notes);
        j.stations_by = crate::cam::StationsBy::Offsets;
        let with_subs = post(&j);
        assert!(!with_subs.notes.iter().any(|n| n.contains("Sub-programs")), "{:#?}", with_subs.notes);
        // (called or written out, the moves made are the same)
        assert_eq!(cuts(&with_subs.text).len(), once.len() * 3);
    }

    /// A holder that runs into a clamp, with the machine's own check on as well: one hit, not two. What only
    /// the machine's check can find is still found.
    #[test]
    fn a_holder_in_a_clamp_is_counted_once() {
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/samples/plate.dxf");
        let (geometry, top) = crate::cam::read_file("dxf", &std::fs::read(file).unwrap()).unwrap();
        let mut j = Job { geometry, top, ..Default::default() };
        j.place();
        j.ops = vec![Op { stickout: 25.0, holder_dia: 50.0, holder_len: 65.0, ..Op::new(OpKind::Contour) }];
        j.clamps.push(Clamp { name: "Clamp 1".into(), at: [110.0, 14.2], size: [36.6, 18.8], height: 35.0, ..Default::default() });
        j.machine.on = true;
        j.machine.head_on = true;
        let posted = post(&j);
        let note = posted.notes.iter().find_map(|n| n.strip_prefix("Machine: ")).expect("the machine's check finds it too");
        let found = scan(&j, &posted);
        assert_eq!(found.hits.iter().map(|h| h.kind).collect::<Vec<_>>(), vec![HitKind::HolderInHolding], "{:?}", found.hits);
        assert!(found.hits[0].toolpath == "Contour" && found.hits[0].line.is_some() && machine_told(note, &found.hits));
        assert!(!machine_told(&note.replace("T1 ", "T11 "), &found.hits) && !machine_told(&note.replace("Clamp 1", "Clamp 12"), &found.hits));
        // sticking out far enough it clears
        j.ops[0].stickout = 45.0;
        assert!(scan(&j, &post(&j)).hits.is_empty());
        // a clamp so tall that the spindle nose meets it as well: that is another thing, and is counted
        j.ops[0].stickout = 25.0;
        j.clamps[0].height = 110.0;
        let found = scan(&j, &post(&j));
        assert!(found.hits.iter().any(|h| h.kind == HitKind::Machine && h.with.contains("the spindle nose runs into Clamp 1")), "{:?}", found.hits);
        assert_eq!(found.hits.iter().filter(|h| h.says().contains("holder")).count(), 1, "{:?}", found.hits);
    }

    /// The sample plate with a clamp over its right-hand edge and just over the hole at X88 Y12.
    #[test]
    fn what_a_clamp_leaves_uncut_is_said_hole_by_hole() {
        let file = concat!(env!("CARGO_MANIFEST_DIR"), "/samples/plate.dxf");
        let (geometry, top) = crate::cam::read_file("dxf", &std::fs::read(file).unwrap()).unwrap();
        let mut j = Job { geometry, top, ..Default::default() };
        j.place();
        j.ops = vec![Op::new(OpKind::Contour), Op { tool: 2, diameter: 6.0, ..Op::new(OpKind::Drill) }];
        assert!(post(&j).notes.is_empty(), "{:?}", post(&j).notes);
        j.clamps.push(Clamp { name: "Clamp 1".into(), at: [79.936, 14.198], size: [36.602, 18.779], height: 20.0, ..Default::default() });
        let posted = post(&j);
        assert_eq!(posted.notes, vec![
            "Not cut: Contour (1): lifts over Clamp 1 in 1 place, to keep clear of it, there being no way round: the stock there is left uncut. Move the holding device, or cut the rest in another setup".to_string(),
            "Not cut: Drill (2): 1 hole is not drilled, at X88 Y12, to keep clear of Clamp 1. Move the holding device, or do it in another setup".to_string(),
        ]);
        assert!(!posted.text.contains("X88. Y12.") && posted.text.contains("X88. Y48."), "{}", posted.text);
        assert_eq!(scan(&j, &posted).avoided.len(), 2);
        // in inches the place is too; and every hole under one big clamp is counted, tapped ones as tapped
        j.post.inch = true;
        assert!(post(&j).notes[1].contains("at X3.4646 Y0.4724,"), "{:?}", post(&j).notes);
        j.post.inch = false;
        j.clamps[0] = Clamp { name: "Lid".into(), at: [5.0, 5.0], size: [90.0, 50.0], height: 20.0, ..Default::default() };
        j.ops[1].tool_kind = crate::stock::ToolKind::Tap;
        let posted = post(&j);
        assert!(posted.notes.iter().any(|n| n.starts_with("Not cut: Drill (2): 4 holes are not tapped, at X12 Y12, ") && n.ends_with("or do them in another setup")), "{:?}", posted.notes);
        assert!(posted.summary[1].is_none());
    }

    #[test]
    fn what_is_in_the_way_at_one_station_stops_the_toolpath_at_all_of_them() {
        let (mut j, k) = on_three_nests();
        // a strap across the left-hand edge of the second part, and nowhere near the first
        j.clamps.push(Clamp { name: "Strap".into(), at: [190.0, 20.0], size: [12.0, 20.0], height: 15.0, ..Default::default() });
        // with collisions avoided the cutter lifts over it, at every station alike: the parts stay the same
        let posted = post(&j);
        assert!(posted.notes.iter().any(|n| n.starts_with("Not cut: Contour (1): lifts over Strap (as it stands at station 2) in 1 place")), "{:#?}", posted.notes);
        assert_eq!(posted.text.matches("( CONTOUR )").count(), 3);
        assert!(!scan(&j, &posted).hits.iter().any(|h| h.kind == HitKind::ToolInHolding), "{:#?}", scan(&j, &posted).hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        // not avoided, the toolpath is left out
        j.collide.avoid = false;
        let posted = post(&j);
        assert!(posted.notes.iter().any(|n| n.starts_with("Contour: left out of the program, because the tool would run into Strap (as it stands at station 2)")), "{:#?}", posted.notes);
        // the toolpath is at no station, and the others are at all three
        assert!(!posted.text.contains("( CONTOUR )") && posted.text.matches("( POCKET )").count() == 3 && posted.text.matches("( SLOT )").count() == 3, "{}", posted.text);
        // the strap is on the second part's stock, which is found too
        let found = scan(&j, &posted);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::ToolInHolding && h.says().contains("Strap (as it stands at station 2)")), "{:#?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        j.clamps.pop();

        // ---- the stations set 150 mm apart where the nests are 200: the second part would sit on a wall ----
        j.clamps[k].shape.as_mut().unwrap().set_stations_across(&[[150.0, 0.0]]);
        let posted = post(&j);
        let found = scan(&j, &posted);
        assert!(found.hits.iter().any(|h| h.kind == HitKind::HoldingInStock && h.says().contains("Nests stands inside the stock at station 2")), "{:#?}", found.hits.iter().map(|h| h.says()).collect::<Vec<_>>());
        assert!(posted.notes.iter().any(|n| n.contains("left out of the program, because the tool would run into Nests (as it stands at station 2)")), "{:#?}", posted.notes);

        // ---- nearer each other than the stock is wide: said ----
        j.clamps[k].shape.as_mut().unwrap().set_stations_across(&[[60.0, 0.0]]);
        assert!(j.stations_posted().1.iter().any(|n| n.starts_with("Stations: the stock at station 1 and at station 2 is in the same place")), "{:#?}", j.stations_posted().1);

        // ---- a tool tilted: the program is for the first station only, and says why ----
        j.clamps[k].shape.as_mut().unwrap().set_stations_across(&[[200.0, 0.0], [400.0, 0.0]]);
        j.ops[2].tilt_a = 20.0;
        let (stations, said) = j.stations_posted();
        assert_eq!(stations, vec![(54, [0.0, 0.0])]);
        assert!(said.iter().any(|n| n.starts_with("Stations: the program is for the first station only, because the toolpath Slot has the tool tilted")), "{:#?}", said);

        // ---- the stations go where the fixture goes: a quarter turn, and they are up the table ----
        j.ops[2].tilt_a = 0.0;
        j.clamps[k].turn_shape();
        let across = j.stations();
        assert!((across[1][0]).abs() < 1e-9 && (across[1][1] - 200.0).abs() < 1e-9 && (across[2][1] - 400.0).abs() < 1e-9, "{:?}", across);
        // and are saved with it
        let read: Job = serde_json::from_str(&serde_json::to_string(&j).unwrap()).unwrap();
        assert_eq!(read.stations(), across);
        assert_eq!(read.held_item(k, "Nests").unwrap().stations, j.clamps[k].shape.as_ref().unwrap().stations);
    }

    /// A posted program, followed: every move, with whether it is a cut.
    fn followed(text: &str) -> Vec<([f64; 3], [f64; 3], bool)> {
        let out = crate::gcode::interp::run(&crate::gcode::parse::parse_program(text), &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        out.segments.iter().skip(1).map(|s| (s.from.map(|v| v as f64), s.to.map(|v| v as f64), s.kind != crate::gcode::interp::MoveKind::Rapid)).collect()
    }

    /// How often the tool is fed straight down into the stock, and how often it is lifted out of a cut.
    fn downs_and_ups(moves: &[([f64; 3], [f64; 3], bool)], top: f64) -> (usize, usize) {
        let still = |m: &([f64; 3], [f64; 3], bool)| (m.0[0] - m.1[0]).hypot(m.0[1] - m.1[1]) < 1e-6;
        (moves.iter().filter(|m| m.2 && still(m) && m.1[2] < m.0[2] - 1e-6 && m.1[2] < top - 1e-6).count(), moves.iter().filter(|m| !m.2 && still(m) && m.0[2] < top - 1e-6 && m.1[2] > top).count())
    }

    /// No move below the top of a device passes nearer it than the cutter's radius and how far tools stay away.
    fn keeps_clear(j: &Job, moves: &[([f64; 3], [f64; 3], bool)], r: f64) {
        for c in j.clamps.iter().filter(|c| !c.fixture) {
            let (lo, hi) = c.span(j.top);
            let grow = r + j.hold_clear;
            for m in moves {
                assert!(m.0[2].min(m.1[2]) >= hi[2] + j.hold_clear - 1e-6 || outside(&[[m.0[0], m.0[1]], [m.1[0], m.1[1]]], false, &[([lo[0] - grow, lo[1] - grow], [hi[0] + grow, hi[1] + grow])]).is_none(), "{:?} -> {:?} runs into {}", m.0, m.1, c.name);
            }
        }
    }

    #[test]
    fn the_cutter_goes_round_what_holds_the_stock_and_lifts_only_where_there_is_no_way_round() {
        let clear_of = keeps_clear;
        // ---- a clamp on the scrap of a wide plate, in the way of a contour: out round it, over the stock, at
        // the depth it cuts at ----
        let mut j = plate();
        j.stock.side = 30.0;
        j.place();
        j.hold_clear = 1.0;
        j.ops.push(Op { chains: vec![0], depth: 5.0, ..Op::new(OpKind::Contour) });
        let plain = downs_and_ups(&followed(&post(&j).text), j.top);
        j.clamps.push(Clamp { name: "Strap".into(), at: [-20.0, 20.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        let posted = post(&j);
        assert_eq!(posted.notes, vec!["Not cut: Contour (1): goes round Strap in 1 place, to keep clear of it, without lifting: the stock there is left uncut. Move the holding device, or cut the rest in another setup".to_string()]);
        let moves = followed(&posted.text);
        // (as few plunges and lifts as with nothing in its way: it never stops in the cut)
        assert_eq!(downs_and_ups(&moves, j.top), plain);
        clear_of(&j, &moves, 3.0);
        // it goes out to the far side of the clamp, 4 mm off it, and never nearer the part than the path itself
        let low: Vec<_> = moves.iter().filter(|m| m.2 && m.1[2] < j.top - 1e-6).collect();
        assert!(low.iter().any(|m| (m.0[0] + 24.05).abs() < 1e-3 && (m.1[0] + 24.05).abs() < 1e-3 && (m.0[1] - 15.95).abs() < 1e-3 && (m.1[1] - 54.05).abs() < 1e-3), "{}", posted.text);
        let in_part = |q: [f64; 3]| (-q[0]).max(q[0] - 100.0).max(0.0).hypot((-q[1]).max(q[1] - 60.0).max(0.0)) < 2.99;
        assert!(!low.iter().any(|m| in_part(m.0) || in_part(m.1)), "{}", posted.text);
        let found = scan(&j, &posted);
        assert!(found.hits.is_empty() && found.avoided.len() == 1, "{:?}", found.hits);
        // the same on a path the control moves off the outline: one closed path still, the compensation left on
        j.ops[0].comp = crate::cam::CutComp::Control;
        let posted = post(&j);
        assert!(posted.text.matches("G41 D1").count() == 2 && posted.notes.len() == 1 && posted.notes[0].contains("goes round Strap"), "{:?}", posted.notes);
        j.ops[0].comp = crate::cam::CutComp::Computed;

        // Where the tool must lift: it comes back down on a ramp along its path. The only moves straight down
        // are to a height already cut to, in the air.
        let ramps_in = |j: &Job, posted: &Posted| {
            let moves = followed(&posted.text);
            clear_of(j, &moves, 3.0);
            assert!(moves.iter().filter(|m| m.2 && m.1[2] < m.0[2] - 1e-6 && (m.0[0] - m.1[0]).hypot(m.0[1] - m.1[1]) > 1.0).count() >= 4, "{}", posted.text);
            for m in moves.iter().filter(|m| m.2 && (m.0[0] - m.1[0]).hypot(m.0[1] - m.1[1]) < 1e-6 && m.1[2] < m.0[2]) {
                assert!(moves.iter().any(|w| w.2 && w.1[2] <= m.1[2] + 1e-6 && (w.1[0] - m.1[0]).hypot(w.1[1] - m.1[1]) < 1e-6 && !std::ptr::eq(w, m)) || m.1[2] >= j.top - 1e-6, "a plunge into the stock at {:?}\n{}", m.1, posted.text);
            }
            assert!(!moves.iter().any(|m| m.2 && m.1[2] < j.top - 1e-6 && (in_part(m.0) || in_part(m.1))), "{}", posted.text);
            assert!(scan(j, posted).hits.is_empty());
        };
        let lifts = |name: &str| vec![format!("Not cut: Contour (1): lifts over {name} in 1 place, to keep clear of it, there being no way round: the stock there is left uncut. Move the holding device, or cut the rest in another setup")];
        // ---- a strap on the edge of the stock, reaching in from off it: behind it, off the stock, is where
        // its heel and its stud stand. The tool does not go there: it lifts over ----
        let mut edge = j.clone();
        edge.stock.side = 5.0;
        edge.place();
        edge.clamps[0].at = [-10.0, 20.0];
        let posted = post(&edge);
        assert_eq!(posted.notes, lifts("Strap"));
        ramps_in(&edge, &posted);
        // (nothing is cut further off the stock than the contour itself runs)
        assert!(followed(&posted.text).iter().all(|m| !m.2 || m.1[0] > -3.01), "{}", posted.text);

        // ---- a bar down a whole side, on the stock: the only way round is far longer than straight across ----
        j.stock.side = 60.0;
        j.place();
        j.clamps[0] = Clamp { name: "Bar".into(), at: [-40.0, -40.0], size: [50.0, 140.0], height: 15.0, ..Default::default() };
        let posted = post(&j);
        assert_eq!(posted.notes, lifts("Bar"));
        ramps_in(&j, &posted);
        // parted, a path the control was to move off the outline has the radius allowed for in the program
        // instead: its pieces, cut with the compensation off, would otherwise be half the tool into the part
        j.ops[0].comp = crate::cam::CutComp::Control;
        let posted = post(&j);
        assert!(!posted.text.contains("G41") && posted.notes.iter().any(|n| n.contains("The control's compensation is not used")), "{:?}", posted.notes);
        ramps_in(&j, &posted);

        // ---- a finger reaching into a pocket: every ring goes round the end of it, inside the pocket ----
        let mut j = plate();
        j.ops.push(Op { chains: vec![1], depth: 4.0, ..Op::new(OpKind::Pocket) });
        let plain = downs_and_ups(&followed(&post(&j).text), j.top);
        j.clamps.push(Clamp { name: "Finger".into(), at: [45.0, 30.0], size: [10.0, 40.0], height: 15.0, ..Default::default() });
        let posted = post(&j);
        assert!(posted.notes.len() == 1 && posted.notes[0].contains("goes round Finger in 4 places") && !posted.notes[0].contains("lifts"), "{:?}", posted.notes);
        let moves = followed(&posted.text);
        assert_eq!(downs_and_ups(&moves, j.top), plain);
        clear_of(&j, &moves, 3.0);
        for m in moves.iter().filter(|m| m.2 && m.1[2] < j.top - 1e-6) {
            for q in [m.0, m.1] {
                assert!(q[0] > 32.99 && q[0] < 67.01 && q[1] > 22.99 && q[1] < 37.01, "{:?} is outside the pocket", q);
            }
        }
        assert!(scan(&j, &posted).hits.is_empty());

        // ---- a strap on top of the stock, in the way of a facing pass: round it, within the pass's own reach ----
        let mut j = plate();
        j.ops.push(Op { depth: 0.5, ..Op::new(OpKind::Face) });
        let plain = (downs_and_ups(&followed(&post(&j).text), j.top), followed(&post(&j).text).iter().fold([f64::MAX, f64::MIN, f64::MAX, f64::MIN], |b, m| [b[0].min(m.1[0]), b[1].max(m.1[0]), b[2].min(m.1[1]), b[3].max(m.1[1])]));
        j.clamps.push(Clamp { name: "Strap".into(), at: [40.0, 45.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        let posted = post(&j);
        // (said once, with every pass that goes round it counted)
        assert!(posted.notes.len() == 1 && posted.notes[0].contains("goes round Strap in 6 places") && !posted.notes[0].contains("lifts"), "{:?}", posted.notes);
        let moves = followed(&posted.text);
        assert_eq!(downs_and_ups(&moves, j.top), plain.0);
        clear_of(&j, &moves, 3.0);
        assert_eq!(moves.iter().fold([f64::MAX, f64::MIN, f64::MAX, f64::MIN], |b, m| [b[0].min(m.1[0]), b[1].max(m.1[0]), b[2].min(m.1[1]), b[3].max(m.1[1])]), plain.1);
        assert!(scan(&j, &posted).hits.is_empty());

        // ---- a contour cut on the line it is drawn as has no scrap side to go round on: it lifts ----
        let mut j = plate();
        j.stock.side = 30.0;
        j.place();
        j.ops.push(Op { chains: vec![0], depth: 2.0, side: crate::cam::Side::On, ..Op::new(OpKind::Contour) });
        j.clamps.push(Clamp { name: "Strap".into(), at: [-20.0, 20.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        let posted = post(&j);
        assert!(posted.notes.len() == 1 && posted.notes[0].contains("lifts over Strap in 1 place"), "{:?}", posted.notes);
    }

    #[test]
    fn a_way_round_keeps_to_the_edges_and_out_of_every_box() {
        let one = [([0.0, 0.0], [10.0, 20.0])];
        let anywhere = |_: [f64; 2]| true;
        // in one side and out the other: the shorter way of the two
        assert_eq!(way_round([0.0, 5.0], [10.0, 5.0], &one, &anywhere), Some(vec![[0.0, 5.0], [0.0, 0.0], [10.0, 0.0], [10.0, 5.0]]));
        assert_eq!(way_round([0.0, 16.0], [10.0, 16.0], &one, &anywhere), Some(vec![[0.0, 16.0], [0.0, 20.0], [10.0, 20.0], [10.0, 16.0]]));
        // the shorter way is where the tool may not be: the longer; and neither: none
        let high = |q: [f64; 2]| q[1] > 1.0;
        assert_eq!(way_round([0.0, 5.0], [10.0, 5.0], &one, &high), Some(vec![[0.0, 5.0], [0.0, 20.0], [10.0, 20.0], [10.0, 5.0]]));
        assert_eq!(way_round([0.0, 5.0], [10.0, 5.0], &one, &|q: [f64; 2]| q[1] > 1.0 && q[1] < 19.0), None);
        // two that run into one another are gone round as one: never through the second
        let two = [([0.0, 0.0], [10.0, 20.0]), ([5.0, -6.0], [30.0, 4.0])];
        let way = way_round([0.0, 2.0], [10.0, 8.0], &two, &|q: [f64; 2]| q[1] < 19.0).unwrap();
        assert_eq!(way, vec![[0.0, 2.0], [0.0, 0.0], [5.0, 0.0], [5.0, -6.0], [30.0, -6.0], [30.0, 4.0], [10.0, 4.0], [10.0, 8.0]]);
        // and a place that is on no box has no way from it
        assert_eq!(way_round([-5.0, 5.0], [10.0, 5.0], &one, &anywhere), None);
    }

    #[test]
    fn paths_over_a_model_go_round_what_holds_the_stock_too() {
        use crate::cam::mesh;
        // a dome on a plate with 20 mm of stock to spare all round, and a clamp on that stock beside the dome
        let mut j = Job { geometry: mesh::geometry(mesh::load("stl", include_bytes!("../../samples/dome.stl")).unwrap()), ..Default::default() };
        j.stock.top = 1.0;
        j.stock.side = 20.0;
        j.place();
        let (lo, hi) = j.stock_box.unwrap();
        let strap = Clamp { name: "Strap".into(), at: [lo[0] + 3.0, (lo[1] + hi[1]) / 2.0 - 6.0], size: [12.0, 12.0], height: 15.0, ..Default::default() };
        // moves that go down as they go along, at the angle of a ramp
        let ramps = |moves: &[([f64; 3], [f64; 3], bool)]| moves.iter().filter(|m| m.2 && (m.0[0] - m.1[0]).hypot(m.0[1] - m.1[1]) > 0.5 && (((m.0[2] - m.1[2]) / (m.0[0] - m.1[0]).hypot(m.0[1] - m.1[1])) - 3.0f64.to_radians().tan()).abs() < 2e-3).count();
        let run = |op: Op| {
            let mut j = j.clone();
            j.ops.push(op);
            let plain = followed(&post(&j).text);
            j.clamps.push(strap.clone());
            let posted = post(&j);
            let moves = followed(&posted.text);
            // nothing passes through the clamp at any height below its top, travelling between cuts included; and
            // nothing is cut into the model or further off the stock than without the clamp
            keeps_clear(&j, &moves, j.ops[0].diameter / 2.0);
            assert!(scan(&j, &posted).hits.is_empty(), "{:?}", scan(&j, &posted).hits.iter().map(|h| h.says()).collect::<Vec<_>>());
            assert!(posted.notes.iter().all(|n| n.starts_with("Not cut: ")), "{:?}", posted.notes);
            let west = |m: &[([f64; 3], [f64; 3], bool)]| m.iter().filter(|m| m.2).map(|m| m.1[0]).fold(f64::MAX, f64::min);
            assert!(west(&moves) >= west(&plain) - 1e-6, "{} {}", west(&moves), west(&plain));
            (posted.notes, (downs_and_ups(&plain, j.top), ramps(&plain)), (downs_and_ups(&moves, j.top), ramps(&moves)))
        };
        // ---- a finishing pass goes round on the surface of the model: every pass, and never a lift ----
        let (notes, plain, now) = run(Op::new(OpKind::Surface));
        assert!(notes.len() == 1 && notes[0].contains("goes round Strap in 31 places") && !notes[0].contains("lifts"), "{:?}", notes);
        assert_eq!(now.0, plain.0);
        // ---- level by level: round at that level where the model is no higher there, and over where it is,
        // coming back down on a ramp. (Before, a lift went only to the retract height, through the clamp.) ----
        let (notes, plain, now) = run(Op::new(OpKind::Rough));
        assert!(notes.len() == 2 && notes[0].contains("goes round Strap in 30 places") && notes[1].contains("lifts over Strap in 31 places"), "{:?}", notes);
        assert!(now.1 >= plain.1 + 28, "{:?} {:?}", plain, now);
        let (notes, _, _) = run(Op::new(OpKind::Waterline));
        assert!(notes.iter().any(|n| n.contains("goes round Strap")) && notes.iter().any(|n| n.contains("lifts over Strap")), "{:?}", notes);
        let (notes, plain, now) = run(Op::new(OpKind::Flats));
        assert!(notes.len() == 1 && notes[0].contains("goes round Strap in 3 places"), "{:?}", notes);
        assert_eq!(now.0, plain.0);
        // ---- adaptive clearing takes a light cut all the way: it does not go round, which would be a full one ----
        let (notes, _, _) = run(Op { adaptive: true, ..Op::new(OpKind::Rough) });
        assert!(!notes.is_empty() && notes.iter().all(|n| n.contains("lifts over Strap")), "{:?}", notes);

        // ---- a contour with tabs rises and falls too: round a clamp on the scrap beside it, on its scrap side ----
        let mut j = plate();
        j.stock.side = 30.0;
        j.place();
        j.ops.push(Op { chains: vec![0], depth: 5.0, tabs: 4, ..Op::new(OpKind::Contour) });
        let plain = followed(&post(&j).text);
        j.clamps.push(Clamp { name: "Strap".into(), at: [-20.0, 20.0], size: [20.0, 30.0], height: 15.0, ..Default::default() });
        let posted = post(&j);
        assert!(posted.notes.iter().any(|n| n.contains("goes round Strap")) && !posted.notes.iter().any(|n| n.contains("lifts over")), "{:?}", posted.notes);
        let moves = followed(&posted.text);
        keeps_clear(&j, &moves, 3.0);
        // (no more plunges or lifts than with nothing in its way: fewer, where a tab would have been at the clamp)
        let (now, plain) = (downs_and_ups(&moves, j.top), downs_and_ups(&plain, j.top));
        assert!(now.0 <= plain.0 && now.1 <= plain.1, "{:?} {:?}", now, plain);
        assert!(!moves.iter().any(|m| m.2 && m.1[2] < j.top - 1e-6 && (-m.1[0]).max(m.1[0] - 100.0).max(0.0).hypot((-m.1[1]).max(m.1[1] - 60.0).max(0.0)) < 2.99), "{}", posted.text);
        assert!(scan(&j, &posted).hits.is_empty());
    }
}
