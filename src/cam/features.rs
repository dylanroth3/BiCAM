//! Feature recognition: looking at a drawing or a 3D model and finding the
//! things there are to machine, such as holes, pockets, open faces and the
//! outside of the part, so toolpaths can be made for them in one go.

use super::{bounds_of, mesh, Chain, Geometry, HoleCycle, Job, Op, OpKind, Side};
use crate::stock::ToolKind;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Kind {
    /// The outside of the part, to cut round.
    Outside,
    /// A closed hollow with walls all round it.
    Pocket,
    /// A level face lower than the top and open to the edge of the part: a step or shoulder.
    OpenFace,
    /// Round holes of one size.
    Hole,
    /// Open lines, to follow or engrave.
    Lines,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Kind::Outside => "Outside",
            Kind::Pocket => "Pocket",
            Kind::OpenFace => "Open face",
            Kind::Hole => "Holes",
            Kind::Lines => "Lines",
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Feature {
    pub kind: Kind,
    /// The outlines it is made of: its own first, then any islands standing in it. For holes, each circle.
    pub chains: Vec<usize>,
    /// Hole diameter.
    pub diameter: f64,
    /// How big it is across, along X and Y.
    pub size: [f64; 2],
    /// How deep, below the top of the part.
    pub depth: f64,
    /// Goes right through the part.
    pub through: bool,
    /// A hole with a flat bottom (milled, not drilled).
    pub flat: bool,
    /// Whether a toolpath is to be made for it.
    pub on: bool,
}

impl Feature {
    /// A short name, for the toolpath made for it.
    pub fn title(&self) -> String {
        let n = |v: f64| format!("{}", (v * 100.0).round() / 100.0);
        match self.kind {
            Kind::Hole => format!("{} {} mm x{}", if self.flat || self.diameter > 13.0 { "Mill" } else { "Drill" }, n(self.diameter), self.chains.len()),
            Kind::Pocket => format!("Pocket {} x {}", n(self.size[0]), n(self.size[1])),
            Kind::OpenFace => format!("Face {} down", n(self.depth)),
            Kind::Outside => "Outside".to_string(),
            Kind::Lines => "Lines".to_string(),
        }
    }

    pub fn says(&self) -> String {
        let deep = if self.through { "through".to_string() } else { format!("{:.2} deep", self.depth) };
        match self.kind {
            Kind::Hole => format!("{} hole{} {:.2} dia, {}{}", self.chains.len(), if self.chains.len() == 1 { "" } else { "s" }, self.diameter, deep, if self.flat { ", flat bottom" } else { "" }),
            Kind::Pocket => format!("Pocket {:.1} x {:.1}, {}{}", self.size[0], self.size[1], deep, if self.chains.len() > 1 { format!(", {} island{}", self.chains.len() - 1, if self.chains.len() == 2 { "" } else { "s" }) } else { String::new() }),
            Kind::OpenFace => format!("Open face, {}{}", deep, if self.chains.len() > 1 { format!(", round {} boss{}", self.chains.len() - 1, if self.chains.len() == 2 { "" } else { "es" }) } else { String::new() }),
            Kind::Outside => format!("Outside {:.1} x {:.1}, {}", self.size[0], self.size[1], deep),
            Kind::Lines => format!("{} open line{}", self.chains.len(), if self.chains.len() == 1 { "" } else { "s" }),
        }
    }
}

fn within(poly: &[[f64; 2]], p: [f64; 2]) -> bool {
    let n = poly.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]) {
            inside = !inside;
        }
    }
    inside
}

fn area(poly: &[[f64; 2]]) -> f64 {
    Chain { pts: poly.to_vec(), closed: true }.area().abs()
}

/// How many of the other outlines each one lies inside, and which is the one just round it.
fn nesting(loops: &[Vec<[f64; 2]>]) -> Vec<(usize, Option<usize>)> {
    (0..loops.len())
        .map(|i| {
            let p = loops[i][0];
            let round: Vec<usize> = (0..loops.len()).filter(|j| *j != i && area(&loops[*j]) > area(&loops[i]) && within(&loops[*j], p)).collect();
            let parent = round.iter().copied().min_by(|a, b| area(&loops[*a]).total_cmp(&area(&loops[*b])));
            (round.len(), parent)
        })
        .collect()
}

/// A circle, if the outline is one: its middle and diameter.
fn circle(poly: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    if poly.len() < 12 {
        return None;
    }
    let (lo, hi) = bounds_of(poly.iter().copied())?;
    let c = [(lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0];
    let radii: Vec<f64> = poly.iter().map(|q| (q[0] - c[0]).hypot(q[1] - c[1])).collect();
    let (least, most) = (radii.iter().copied().fold(f64::MAX, f64::min), radii.iter().copied().fold(0.0, f64::max));
    (most > 1e-6 && (most - least) / most < 0.02).then_some((c, ((most * 2.0) * 1000.0).round() / 1000.0))
}

/// The outline of the drawing most like this one, if it is already there.
fn already(g: &Geometry, poly: &[[f64; 2]]) -> Option<usize> {
    let (lo, hi) = bounds_of(poly.iter().copied())?;
    (0..g.chains.len()).find(|k| {
        g.chains[*k].closed && bounds_of(g.chains[*k].pts.iter().copied()).is_some_and(|(a, b)| (a[0] - lo[0]).abs() < 0.06 && (a[1] - lo[1]).abs() < 0.06 && (b[0] - hi[0]).abs() < 0.06 && (b[1] - hi[1]).abs() < 0.06)
    })
}

/// Find what there is to machine. For a 3D model the outlines of what is
/// found are added to the drawing, so toolpaths can be given them; for a
/// drawing its own outlines are sorted into kinds. Also things to tell the user.
pub fn find(job: &mut Job) -> (Vec<Feature>, Vec<String>) {
    let mut notes = Vec::new();
    let model = job.source.as_ref().unwrap_or(&job.geometry).model.clone();
    let mut found = match model {
        Some(m) => from_model(job, &m, &mut notes),
        None => from_drawing(job),
    };
    // pockets before holes before the outside: the order they are cut in
    found.sort_by_key(|f| match f.kind {
        Kind::OpenFace => 0,
        Kind::Pocket => 1,
        Kind::Hole => 2,
        Kind::Lines => 3,
        Kind::Outside => 4,
    });
    if found.is_empty() {
        notes.push("Nothing to machine was found".into());
    }
    (found, notes)
}

fn group_holes(found: &mut Vec<Feature>, chain: usize, diameter: f64, depth: f64, through: bool, flat: bool) {
    match found.iter_mut().find(|f| f.kind == Kind::Hole && (f.diameter - diameter).abs() < 0.011 && f.through == through && f.flat == flat && (f.depth - depth).abs() < 0.06) {
        Some(f) => {
            if !f.chains.contains(&chain) {
                f.chains.push(chain);
            }
        }
        None => found.push(Feature { kind: Kind::Hole, chains: vec![chain], diameter, size: [diameter, diameter], depth, through, flat, on: true }),
    }
}

fn from_drawing(job: &mut Job) -> Vec<Feature> {
    let g = &job.geometry;
    let thick = job.stock.thickness.max(0.1);
    let closed: Vec<usize> = (0..g.chains.len()).filter(|k| g.chains[*k].closed && g.chains[*k].pts.len() >= 3).collect();
    let loops: Vec<Vec<[f64; 2]>> = closed.iter().map(|k| g.chains[*k].pts.clone()).collect();
    let nest = nesting(&loops);
    let mut found = Vec::new();
    for (n, k) in closed.iter().enumerate() {
        let (depth, _) = nest[n];
        let (lo, hi) = bounds_of(loops[n].iter().copied()).unwrap();
        let size = [hi[0] - lo[0], hi[1] - lo[1]];
        let hole = g.holes.iter().find(|h| h.chain == Some(*k));
        if depth % 2 == 0 {
            // the part itself, or an island standing in a pocket (which belongs to that pocket)
            if depth == 0 {
                found.push(Feature { kind: Kind::Outside, chains: vec![*k], diameter: 0.0, size, depth: thick, through: true, flat: false, on: true });
            }
        } else if let Some(h) = hole {
            // a drawing does not say how deep: through, until told otherwise
            group_holes(&mut found, *k, h.diameter, thick, true, false);
        } else {
            let islands = (0..closed.len()).filter(|m| nest[*m].1 == Some(n)).map(|m| closed[m]);
            found.push(Feature { kind: Kind::Pocket, chains: std::iter::once(*k).chain(islands).collect(), diameter: 0.0, size, depth: (thick / 2.0 * 100.0).round() / 100.0, through: false, flat: true, on: true });
        }
    }
    let open: Vec<usize> = (0..g.chains.len()).filter(|k| !g.chains[*k].closed && g.chains[*k].pts.len() >= 2).collect();
    if !open.is_empty() {
        found.push(Feature { kind: Kind::Lines, chains: open, diameter: 0.0, size: [0.0, 0.0], depth: 0.2, through: false, flat: false, on: false });
    }
    found
}

fn from_model(job: &mut Job, m: &mesh::Mesh, notes: &mut Vec<String>) -> Vec<Feature> {
    let Some((lo, hi)) = m.bounds() else { return Vec::new() };
    let (bottom, top) = (lo[2], hi[2]);
    let Some(hm) = mesh::HeightMap::new(m, 500, 1.0) else { return Vec::new() };
    // the height of the model over a place, or nothing where there is none of it
    let over = |p: [f64; 2]| -> Option<f64> {
        let (i, j) = (((p[0] - hm.origin[0]) / hm.cell).floor(), ((p[1] - hm.origin[1]) / hm.cell).floor());
        if i < 0.0 || j < 0.0 || i as usize >= hm.nx || j as usize >= hm.ny {
            return None;
        }
        hm.covered(i as usize, j as usize).then(|| hm.height(i as usize, j as usize) as f64)
    };
    // heights over a spread of places inside an outline and outside what stands in it
    let sample = |poly: &[[f64; 2]], not: &[&Vec<[f64; 2]>]| -> Vec<Option<f64>> {
        let Some((a, b)) = bounds_of(poly.iter().copied()) else { return Vec::new() };
        let mut out = Vec::new();
        for j in 0..14 {
            for i in 0..14 {
                let p = [a[0] + (b[0] - a[0]) * (i as f64 + 0.5) / 14.0, a[1] + (b[1] - a[1]) * (j as f64 + 0.5) / 14.0];
                if within(poly, p) && !not.iter().any(|n| within(n, p)) {
                    out.push(over(p));
                }
            }
        }
        out
    };
    // (a hair above each level, clear of every corner of the model)
    let lift = 0.0137;
    // what is to be added to the drawing, and the features that use it, by position in that list
    let mut wanted: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut made: Vec<(Kind, Vec<usize>, f64, bool, bool)> = Vec::new();
    let same = |a: &[[f64; 2]], b: &[[f64; 2]]| {
        let (Some((p, q)), Some((r, s))) = (bounds_of(a.iter().copied()), bounds_of(b.iter().copied())) else { return false };
        (p[0] - r[0]).abs() < 0.06 && (p[1] - r[1]).abs() < 0.06 && (q[0] - s[0]).abs() < 0.06 && (q[1] - s[1]).abs() < 0.06
    };
    let keep = |poly: &Vec<[f64; 2]>, wanted: &mut Vec<Vec<[f64; 2]>>| -> usize {
        match wanted.iter().position(|w| same(w, poly)) {
            Some(k) => k,
            None => {
                wanted.push(poly.clone());
                wanted.len() - 1
            }
        }
    };
    // ---- the outside, and what goes right through: where the model is cut just above its foot ----
    let base = m.slice(bottom + lift);
    let nest = nesting(&base);
    let Some(outline) = (0..base.len()).filter(|k| nest[*k].0 == 0).max_by(|a, b| area(&base[*a]).total_cmp(&area(&base[*b]))) else {
        notes.push("The model has no outline to find features inside".into());
        return Vec::new();
    };
    let silhouette = keep(&base[outline], &mut wanted);
    made.push((Kind::Outside, vec![silhouette], top - bottom, true, false));
    let mut through: Vec<Vec<[f64; 2]>> = Vec::new();
    for k in (0..base.len()).filter(|k| nest[*k].0 % 2 == 1) {
        let islands: Vec<usize> = (0..base.len()).filter(|c| nest[*c].1 == Some(k)).collect();
        let heights = sample(&base[k], &islands.iter().map(|c| &base[*c]).collect::<Vec<_>>());
        if heights.is_empty() || heights.iter().filter(|h| h.is_none()).count() * 2 < heights.len() {
            continue;
        }
        through.push(base[k].clone());
        let mut chains = vec![keep(&base[k], &mut wanted)];
        if circle(&base[k]).is_none() {
            chains.extend(islands.iter().map(|c| keep(&base[*c], &mut wanted)));
        }
        made.push((if circle(&base[k]).is_some() { Kind::Hole } else { Kind::Pocket }, chains, top - bottom, true, false));
    }
    // ---- each level floor below the top: the hollows whose floor it is, and open faces at that height ----
    let mut levels: Vec<f64> = m.flat_levels(0.5).into_iter().map(|l| l.0).filter(|z| *z < top - 0.05 && *z > bottom + 0.05).collect();
    levels.sort_by(|a, b| b.total_cmp(a));
    for level in &levels {
        let cut = m.slice(level + lift);
        let nest = nesting(&cut);
        let at_level = |h: &Option<f64>| h.is_some_and(|z| (z - level).abs() < 0.12);
        for k in (0..cut.len()).filter(|k| nest[*k].0 % 2 == 1) {
            if through.iter().any(|t| same(t, &cut[k])) {
                continue;
            }
            let islands: Vec<usize> = (0..cut.len()).filter(|c| nest[*c].1 == Some(k)).collect();
            let heights = sample(&cut[k], &islands.iter().map(|c| &cut[*c]).collect::<Vec<_>>());
            // its floor, or a good part of it, is at this level
            if heights.is_empty() || (heights.iter().filter(|h| at_level(h)).count() as f64) < 0.15 * heights.len() as f64 {
                continue;
            }
            let round = circle(&cut[k]).is_some();
            let mut chains = vec![keep(&cut[k], &mut wanted)];
            if !round {
                chains.extend(islands.iter().map(|c| keep(&cut[*c], &mut wanted)));
            }
            made.push((if round { Kind::Hole } else { Kind::Pocket }, chains, top - level, false, true));
        }
        // level ground at this height outside everything that stands above it, inside the part's outline: an open face
        let standing: Vec<usize> = (0..cut.len()).filter(|k| nest[*k].0 == 0).collect();
        let open = sample(&base[outline], &standing.iter().map(|c| &cut[*c]).collect::<Vec<_>>());
        if open.iter().filter(|h| at_level(h)).count() >= 3 {
            let mut chains = vec![silhouette];
            chains.extend(standing.iter().map(|c| keep(&cut[*c], &mut wanted)));
            made.push((Kind::OpenFace, chains, top - level, false, true));
        }
    }
    // ---- round holes whose bottoms are not flat (drilled): seen as round mouths in the top ----
    let mouths = m.slice(top - lift);
    let nest = nesting(&mouths);
    for k in (0..mouths.len()).filter(|k| nest[*k].0 % 2 == 1) {
        if circle(&mouths[k]).is_none() || wanted.iter().any(|w| same(w, &mouths[k])) {
            continue;
        }
        let heights = sample(&mouths[k], &[]);
        let lowest = heights.iter().flatten().copied().fold(f64::MAX, f64::min);
        if lowest < top - 0.2 && lowest > bottom + 0.05 {
            made.push((Kind::Hole, vec![keep(&mouths[k], &mut wanted)], top - lowest, false, false));
        }
    }
    // ---- into the drawing: circles as holes, the rest as outlines; what is already there is used as it is ----
    let mut index: Vec<usize> = Vec::with_capacity(wanted.len());
    job.draw(|g| {
        for poly in &wanted {
            index.push(match (already(g, poly), circle(poly)) {
                (Some(k), round) => {
                    // there already, traced from above: made true to the model, and a round one made a hole to drill
                    g.chains[k].pts = poly.clone();
                    if let Some((c, d)) = round {
                        match g.holes.iter_mut().find(|h| h.chain == Some(k)) {
                            Some(h) => (h.at, h.diameter) = (c, d),
                            None => g.holes.push(super::Hole { at: c, diameter: d, chain: Some(k) }),
                        }
                    }
                    k
                }
                (None, Some((c, d))) => g.add_circle(c, d),
                (None, None) => g.add_line(poly.clone(), true).unwrap_or(0),
            });
        }
    });
    let mut found: Vec<Feature> = Vec::new();
    for (kind, chains, depth, through, flat) in made {
        // Its size is that of the outline found in the model. (Not read back from the job's outlines by
        // number: a part that lies another way up has outlines of its own, traced afresh, and these numbers
        // are not theirs. Reading them there took the program down, where a part had been turned.)
        let Some(first) = chains.first().and_then(|k| wanted.get(*k)) else { continue };
        let (a, b) = bounds_of(first.iter().copied()).unwrap_or(([0.0; 2], [0.0; 2]));
        let round = circle(first);
        let chains: Vec<usize> = chains.iter().filter_map(|k| index.get(*k).copied()).collect();
        let size = [b[0] - a[0], b[1] - a[1]];
        let depth = (depth * 1000.0).round() / 1000.0;
        if kind == Kind::Hole {
            let d = round.map_or(size[0], |c| c.1);
            group_holes(&mut found, chains[0], d, depth, through, flat);
        } else {
            found.push(Feature { kind, chains, diameter: 0.0, size, depth, through, flat, on: true });
        }
    }
    found
}

/// The biggest of the usual end mills that leaves room to work in a width.
fn mill_for(width: f64) -> f64 {
    [20.0, 16.0, 12.0, 10.0, 8.0, 6.0, 5.0, 4.0, 3.0, 2.0, 1.0].into_iter().find(|d| *d <= 0.6 * width).unwrap_or(1.0)
}

/// Make a toolpath for each feature that is switched on. Returns how many were made: none in a setup that looks
/// at a 3D model from another side, which has outlines of its own, traced for that side and numbered their own
/// way, where the features' are the drawing's. (Before 2026-12-19 they were made there all the same, on whatever
/// outlines of the setup's had those numbers, or on none)
pub fn toolpaths(job: &mut Job, features: &[Feature]) -> usize {
    if !job.shows_drawing() {
        return 0;
    }
    // depths are from the top of the stock, which may stand above the top of the part
    let from_model = job.source.as_ref().unwrap_or(&job.geometry).model.is_some();
    let above = if from_model { job.stock.top.max(0.0) } else { 0.0 };
    let before = job.ops.len();
    for f in features.iter().filter(|f| f.on && !f.chains.is_empty()) {
        // a little further than through, so nothing is left hanging on. (On a model the depth is to
        // its very underside: the checks against the model would count any more as cutting into it)
        let depth = f.depth + above + if f.through && !from_model { 0.5 } else { 0.0 };
        let mut op = match f.kind {
            Kind::Hole if f.flat || f.diameter > 13.0 => {
                // too big to drill, or flat at the bottom: opened out with an end mill
                let d = mill_for(f.diameter / 0.6 * 0.75).min((f.diameter - 0.5).max(1.0));
                Op { cycle: HoleCycle::CircleMill, tool_kind: ToolKind::Flat, diameter: d, tool_name: format!("{d} mm end mill"), feed: 300.0, plunge: 100.0, rpm: 6000.0, step_over: 0.4, ..Op::new(OpKind::Drill) }
            }
            Kind::Hole => Op { diameter: f.diameter, tool_name: format!("{} mm drill", f.diameter), peck: (f.diameter * 0.5).max(0.5), ..Op::new(OpKind::Drill) },
            Kind::Pocket | Kind::OpenFace => {
                // (with something standing in it there is less room than its width says)
                let d = if f.kind == Kind::OpenFace { 10.0 } else { mill_for(f.size[0].min(f.size[1]) / if f.chains.len() > 1 { 3.0 } else { 2.0 }) };
                Op { diameter: d, tool_name: format!("{d} mm end mill"), step_down: (d / 2.0).min(depth), adaptive: f.kind == Kind::Pocket && !f.through, ..Op::new(OpKind::Pocket) }
            }
            Kind::Outside => Op { side: Side::Outside, step_down: 3.0f64.min(depth), ..Op::new(OpKind::Contour) },
            Kind::Lines => Op { side: Side::On, diameter: 0.5, tool_kind: ToolKind::Engraver, tool_name: "60° engraving cutter".into(), step_down: depth, feed: 300.0, plunge: 100.0, rpm: 10000.0, ..Op::new(OpKind::Contour) },
        };
        op.depth = depth;
        if !matches!(f.kind, Kind::Pocket | Kind::OpenFace | Kind::Outside | Kind::Lines) {
            op.step_down = op.step_down.min(depth);
        }
        op.chains = f.chains.clone();
        if f.kind == Kind::OpenFace {
            // open to the edge: the tool must run off the part, so the outline it works inside is the part's, made bigger
            let (outline, by) = (f.chains[0], 1.2 * op.diameter);
            let mut grown = Vec::new();
            job.draw(|g| grown = g.offset_chain(outline, by));
            if let Some(k) = grown.first() {
                op.chains[0] = *k;
            }
        }
        op.name = f.title();
        // the same tool keeps its number; a new one takes the next
        op.tool = match job.ops.iter().find(|o| o.tool_name == op.tool_name && (o.diameter - op.diameter).abs() < 1e-9) {
            Some(o) => o.tool,
            None => job.ops.iter().map(|o| o.tool).max().unwrap_or(0) + 1,
        };
        job.ops.push(op);
    }
    job.ops.len() - before
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{plan, post, Hole, Up};

    /// Toolpaths are made for the features found only where the setup shows the drawing's outlines, by whose
    /// numbers the features know theirs: not in a setup with another side of the model up, which numbers its
    /// outlines its own way. Before 2026-12-19 they were made there too, on outlines the setup does not have.
    #[test]
    fn toolpaths_are_made_for_features_only_where_the_setup_shows_the_drawing() {
        let mut j = Job { geometry: mesh::geometry(part()), ..Default::default() };
        j.place();
        let (found, notes) = find(&mut j);
        assert!(found.len() >= 4 && notes.is_empty(), "{notes:?}");
        j.add_setup();
        assert!(!j.shows_drawing() && j.geometry.chains.len() < j.drawing_len());
        assert_eq!((toolpaths(&mut j, &found), j.ops.len()), (0, 0));
        // back in the setup with the top up, they are made, each on outlines of the drawing
        j.activate(0);
        let made = toolpaths(&mut j, &found);
        assert!(made >= 4 && j.ops.len() == made && j.ops.iter().all(|o| !o.chains.is_empty() && o.chains.iter().all(|c| *c < j.drawing_len())), "{made}");
    }

    /// A plate 60 x 40 x 20 with a pocket 30 x 20 and 8 deep that has a boss standing in it, an
    /// 8 mm hole right through, a 6 mm hole 5 deep with a flat bottom, and a step 4 down along one edge.
    pub(crate) fn part() -> mesh::Mesh {
        let mut m = mesh::Mesh::default();
        let mut tri = |a: [f64; 3], b: [f64; 3], c: [f64; 3]| m.tris.push([a.map(|v| v as f32), b.map(|v| v as f32), c.map(|v| v as f32)]);
        let mut wall = |a: [f64; 2], b: [f64; 2], z0: f64, z1: f64| {
            tri([a[0], a[1], z0], [b[0], b[1], z0], [b[0], b[1], z1]);
            tri([a[0], a[1], z0], [b[0], b[1], z1], [a[0], a[1], z1]);
        };
        let ring = |c: [f64; 2], d: f64| -> Vec<[f64; 2]> { (0..48).map(|k| { let a = k as f64 / 48.0 * std::f64::consts::TAU; [c[0] + d / 2.0 * a.cos(), c[1] + d / 2.0 * a.sin()] }).collect() };
        let rect = |x0: f64, y0: f64, x1: f64, y1: f64| vec![[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
        // the outside, lower along the edge with the step
        wall([0.0, 0.0], [55.0, 0.0], 0.0, 20.0);
        wall([55.0, 0.0], [60.0, 0.0], 0.0, 16.0);
        wall([60.0, 0.0], [60.0, 40.0], 0.0, 16.0);
        wall([60.0, 40.0], [55.0, 40.0], 0.0, 16.0);
        wall([55.0, 40.0], [0.0, 40.0], 0.0, 20.0);
        wall([0.0, 40.0], [0.0, 0.0], 0.0, 20.0);
        wall([55.0, 0.0], [55.0, 40.0], 16.0, 20.0);
        // the walls of the pocket, the boss in it, and the two holes
        for (line, z0) in [(rect(10.0, 10.0, 40.0, 30.0), 12.0), (rect(23.0, 18.0, 27.0, 22.0), 12.0), (ring([50.0, 10.0], 8.0), 0.0), (ring([50.0, 30.0], 6.0), 15.0)] {
            for k in 0..line.len() {
                wall(line[k], line[(k + 1) % line.len()], z0, 20.0);
            }
        }
        drop(wall);
        // level faces, as rectangles between the lines everything is drawn on
        let mut flat = |xs: &[f64], ys: &[f64], z: f64, not: &[[f64; 4]]| {
            for i in 0..xs.len() - 1 {
                for j in 0..ys.len() - 1 {
                    let c = [(xs[i] + xs[i + 1]) / 2.0, (ys[j] + ys[j + 1]) / 2.0];
                    if not.iter().any(|n| c[0] > n[0] && c[0] < n[2] && c[1] > n[1] && c[1] < n[3]) {
                        continue;
                    }
                    tri([xs[i], ys[j], z], [xs[i + 1], ys[j], z], [xs[i + 1], ys[j + 1], z]);
                    tri([xs[i], ys[j], z], [xs[i + 1], ys[j + 1], z], [xs[i], ys[j + 1], z]);
                }
            }
        };
        // the top, with openings for the pocket and the holes; the boss's own top; the step; the pocket's floor round the boss
        flat(&[0.0, 10.0, 40.0, 46.0, 47.0, 53.0, 54.0, 55.0], &[0.0, 6.0, 10.0, 14.0, 27.0, 30.0, 33.0, 40.0], 20.0, &[[10.0, 10.0, 40.0, 30.0], [46.0, 6.0, 54.0, 14.0], [47.0, 27.0, 53.0, 33.0]]);
        flat(&[23.0, 27.0], &[18.0, 22.0], 20.0, &[]);
        flat(&[55.0, 60.0], &[0.0, 40.0], 16.0, &[]);
        flat(&[10.0, 23.0, 27.0, 40.0], &[10.0, 18.0, 22.0, 30.0], 12.0, &[[23.0, 18.0, 27.0, 22.0]]);
        drop(flat);
        // the flat bottom of the blind hole
        let floor = ring([50.0, 30.0], 6.0);
        for k in 0..floor.len() {
            tri([50.0, 30.0, 15.0], [floor[k][0], floor[k][1], 15.0], [floor[(k + 1) % 48][0], floor[(k + 1) % 48][1], 15.0]);
        }
        m
    }

    #[test]
    fn a_model_is_cut_through_and_its_levels_found() {
        let m = part();
        // just above the foot: the outside and the through hole; above the pocket's floor: the pocket and its boss as well
        assert_eq!(m.slice(0.0137).len(), 2);
        let cut = m.slice(12.0137);
        assert_eq!(cut.len(), 4);
        let pocket = cut.iter().find(|l| (area(l) - 600.0).abs() < 1e-6).expect("the pocket's wall");
        assert!(pocket.len() == 4, "{pocket:?}");
        assert!(cut.iter().any(|l| circle(l).is_some_and(|c| (c.0[0] - 50.0).abs() < 1e-6 && (c.1 - 8.0).abs() < 0.01)));
        // its level faces: the top, the step, the hole's bottom, the pocket's floor
        let levels: Vec<f64> = m.flat_levels(0.5).iter().map(|l| l.0).collect();
        assert_eq!(levels, vec![12.0, 15.0, 16.0, 20.0]);
    }

    #[test]
    fn features_are_found_in_a_model_and_machined() {
        let mut job = Job { geometry: mesh::geometry(part()), ..Default::default() };
        job.place();
        let (found, notes) = find(&mut job);
        assert!(notes.is_empty(), "{notes:?}");
        let says: Vec<String> = found.iter().map(|f| f.says()).collect();
        // the step, the pocket with its boss, the two holes, and the outside, in the order they are cut
        assert_eq!(found.iter().map(|f| f.kind).collect::<Vec<_>>(), vec![Kind::OpenFace, Kind::Pocket, Kind::Hole, Kind::Hole, Kind::Outside], "{says:?}");
        let (step, pocket, outside) = (&found[0], &found[1], &found[4]);
        assert!((step.depth - 4.0).abs() < 1e-6 && step.chains.len() == 2);
        assert!((pocket.depth - 8.0).abs() < 1e-6 && pocket.chains.len() == 2 && (pocket.size[0] - 30.0).abs() < 1e-6 && (pocket.size[1] - 20.0).abs() < 1e-6 && !pocket.through, "{says:?}");
        assert!(outside.through && (outside.depth - 20.0).abs() < 1e-6 && (outside.size[0] - 60.0).abs() < 1e-6);
        let through = found.iter().find(|f| f.kind == Kind::Hole && f.through).unwrap();
        let blind = found.iter().find(|f| f.kind == Kind::Hole && !f.through).unwrap();
        assert!((through.diameter - 8.0).abs() < 0.02 && !through.flat && (blind.diameter - 6.0).abs() < 0.02 && blind.flat && (blind.depth - 5.0).abs() < 1e-6, "{says:?}");
        // their outlines are in the drawing now, true to the model: the pocket's wall exactly, the holes as holes
        let g = &job.geometry;
        assert_eq!(g.chain_box(pocket.chains[0]).unwrap(), ([10.0, 10.0], [30.0, 20.0]));
        assert_eq!(g.chain_box(pocket.chains[1]).unwrap(), ([23.0, 18.0], [4.0, 4.0]));
        assert!(g.holes.iter().any(|h: &Hole| h.chain == Some(through.chains[0]) && (h.at[0] - 50.0).abs() < 1e-6 && (h.at[1] - 10.0).abs() < 1e-6));
        // looked for again, nothing is added twice
        let outlines = job.geometry.chains.len();
        let (again, _) = find(&mut job);
        assert!(job.geometry.chains.len() == outlines && again.len() == found.len());
        // ---- a toolpath for each
        assert_eq!(toolpaths(&mut job, &found), 5);
        let ops = &job.ops;
        assert!(ops[1].kind == OpKind::Pocket && (ops[1].depth - 8.0).abs() < 1e-6 && ops[1].chains == pocket.chains && ops[1].diameter <= 6.0);
        // the through hole is drilled a little past the bottom; the flat one is milled to its depth
        let drill = ops.iter().find(|o| o.kind == OpKind::Drill && o.cycle == HoleCycle::Auto).unwrap();
        let mill = ops.iter().find(|o| o.cycle == HoleCycle::CircleMill).unwrap();
        assert!((drill.depth - 20.0).abs() < 1e-6 && (drill.diameter - 8.0).abs() < 0.02 && (mill.depth - 5.0).abs() < 1e-6 && mill.diameter < 6.0);
        assert!(ops[4].kind == OpKind::Contour && ops[4].side == Side::Outside && (ops[4].depth - 20.0).abs() < 1e-6 && ops[4].name == "Outside" && ops[1].name == "Pocket 30 x 20");
        for op in ops {
            let p = plan(op, &job.geometry);
            assert!(p.note.is_none(), "{}: {:?}", op.name, p.note);
        }
        // the pocket's toolpath stays inside its walls and off the boss
        let p = plan(&ops[1], &job.geometry);
        let r = ops[1].diameter / 2.0;
        assert!(p.paths3.iter().flatten().all(|q| q[0] > 10.0 + r - 0.1 && q[0] < 40.0 - r + 0.1 && q[1] > 10.0 + r - 0.1 && q[1] < 30.0 - r + 0.1 && ((q[0] - 25.0).abs() - 2.0).max(0.0).hypot(((q[1] - 20.0).abs() - 2.0).max(0.0)) > r - 0.1));
        // the step is cut out past the edge of the part, where it is open
        let p = plan(&ops[0], &job.geometry);
        assert!(p.paths.iter().flat_map(|c| c.pts.iter()).any(|q| q[0] > 60.0) && p.paths.iter().flat_map(|c| c.pts.iter()).all(|q| !(q[0] > 5.0 && q[0] < 50.0 && q[1] > 5.0 && q[1] < 35.0)));
        let posted = post(&job);
        assert!(posted.summary.iter().all(|s| s.is_some()), "{:?}", posted.notes);
        // ---- the part turned on the table: the same features, their outlines turned with it. (Before 2026-12-06
        // looking for features in a part that had been turned took the program down: found by the walk-through.)
        for turn in [90.0, 33.0, -360.0] {
            let mut turned = Job { geometry: mesh::geometry(part()), ..Default::default() };
            turned.placement.turn = turn;
            turned.place();
            let (same, notes) = find(&mut turned);
            assert!(notes.is_empty(), "turned {turn}: {notes:?}");
            assert_eq!(same.iter().map(|f| (f.kind, f.chains.len(), f.through)).collect::<Vec<_>>(), found.iter().map(|f| (f.kind, f.chains.len(), f.through)).collect::<Vec<_>>(), "turned {turn}");
            assert!(same.iter().zip(&found).all(|(a, b)| (a.depth - b.depth).abs() < 1e-6 && (a.size[0] - b.size[0]).abs() < 1e-6 && (a.diameter - b.diameter).abs() < 1e-6), "turned {turn}");
            // every outline a feature names is an outline of the part as it lies, and is machined
            assert!(same.iter().flat_map(|f| f.chains.iter()).all(|c| *c < turned.geometry.chains.len()), "turned {turn}");
            if turn == 90.0 {
                // (the 30 x 20 pocket lies 20 x 30 now)
                let (_, size) = turned.geometry.chain_box(same[1].chains[0]).unwrap();
                assert!((size[0] - 20.0).abs() < 1e-6 && (size[1] - 30.0).abs() < 1e-6, "{size:?}");
            }
            assert_eq!(toolpaths(&mut turned, &same), 5, "turned {turn}");
            for op in &turned.ops {
                let p = plan(op, &turned.geometry);
                assert!(p.note.is_none(), "turned {turn}, {}: {:?}", op.name, p.note);
            }
            assert!(post(&turned).summary.iter().all(|s| s.is_some()), "turned {turn}");
            // and turning it again leaves each toolpath on its own outlines
            let picks: Vec<Vec<usize>> = turned.ops.iter().map(|o| o.chains.clone()).collect();
            turned.placement.turn += 45.0;
            turned.place();
            assert_eq!(turned.ops.iter().map(|o| o.chains.clone()).collect::<Vec<_>>(), picks, "turned {turn}");
        }
        // another side up: its outlines are traced afresh, and the features are still found without a fault. No
        // toolpaths are made for them there (the window says why, each time it is drawn: find's own note of it,
        // kept from when the window was opened, went 2026-12-19)
        for up in [Up::Bottom, Up::Front, Up::Left] {
            let mut other = Job { geometry: mesh::geometry(part()), ..Default::default() };
            other.placement.up = up;
            other.placement.turn = 90.0;
            other.place();
            let (same, notes) = find(&mut other);
            assert!(same.len() == found.len() && notes.is_empty() && toolpaths(&mut other, &same) == 0 && other.ops.is_empty(), "{up:?}: {notes:?}");
        }
        // one switched off gets no toolpath
        let mut some = found.clone();
        some[4].on = false;
        let mut other = Job { geometry: mesh::geometry(part()), ..Default::default() };
        other.place();
        find(&mut other);
        assert_eq!(toolpaths(&mut other, &some), 4);
    }

    #[test]
    fn features_are_found_in_a_drawing() {
        let mut g = Geometry::default();
        let plate = g.add_rect([0.0, 0.0], [100.0, 60.0], 5.0);
        let pocket = g.add_rect([20.0, 15.0], [50.0, 30.0], 3.0);
        let island = g.add_circle([45.0, 30.0], 10.0);
        g.add_bolt_circle([85.0, 30.0], 16.0, 3, 5.0, 0.0);
        g.add_circle([10.0, 10.0], 8.0);
        g.add_point([10.0, 50.0]);
        g.add_text("A1", [70.0, 50.0], 4.0, 0.0);
        let mut job = Job { geometry: g, ..Default::default() };
        job.stock.thickness = 12.0;
        job.place();
        let (found, notes) = find(&mut job);
        assert!(notes.is_empty());
        // a pocket with the circle in it as an island (not a hole), three 5 mm holes, one 8 mm, the lettering, the outside
        assert_eq!(found.iter().map(|f| f.kind).collect::<Vec<_>>(), vec![Kind::Pocket, Kind::Hole, Kind::Hole, Kind::Lines, Kind::Outside]);
        assert_eq!(found[0].chains, vec![pocket, island]);
        assert!(found[0].depth == 6.0 && !found[0].through);
        let five = found.iter().find(|f| f.kind == Kind::Hole && (f.diameter - 5.0).abs() < 1e-9).unwrap();
        assert!(five.chains.len() == 3 && five.through && five.depth == 12.0);
        assert!(found.iter().any(|f| f.kind == Kind::Hole && (f.diameter - 8.0).abs() < 1e-9 && f.chains.len() == 1));
        assert!(found[4].chains == vec![plate] && found[4].through);
        // lettering is found but left for you to switch on
        assert!(!found[3].on && found[3].chains.len() >= 3);
        // the drawing itself is not added to
        let outlines = job.geometry.chains.len();
        assert_eq!(toolpaths(&mut job, &found), 4);
        assert_eq!(job.geometry.chains.len(), outlines);
        // the two sizes of hole are two drills, each with its own tool number; the outside goes a little past through
        let drills: Vec<&Op> = job.ops.iter().filter(|o| o.kind == OpKind::Drill).collect();
        assert!(drills.len() == 2 && drills[0].tool != drills[1].tool && drills.iter().all(|o| (o.depth - 12.5).abs() < 1e-9));
        assert!(plan(drills.iter().find(|o| o.diameter == 5.0).unwrap(), &job.geometry).holes.len() == 3);
        assert!(job.ops.iter().all(|o| plan(o, &job.geometry).note.is_none()));
        let posted = post(&job);
        assert!(posted.notes.is_empty(), "{:?}", posted.notes);
    }
}
