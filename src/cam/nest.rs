//! Nesting: copies of the drawing's parts laid out on a sheet. Each part is
//! an outline with whatever lies inside it; they are packed in rows by the
//! boxes that hold them, turned a quarter turn where that fits more in, and
//! every toolpath that was given an outline is given its copies too.

use super::wire::inside;
use super::{Chain, Geometry, Hole, Job, Op};

/// What to nest and onto what.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Nest {
    /// The sheet's size, X and Y.
    pub sheet: [f64; 2],
    /// Kept clear at the sheet's edges.
    pub margin: f64,
    /// Kept between one part and the next.
    pub gap: f64,
    /// How many of each part.
    pub copies: u32,
    /// Parts may be turned a quarter turn.
    pub turn: bool,
}

impl Default for Nest {
    fn default() -> Self {
        Self { sheet: [1000.0, 500.0], margin: 10.0, gap: 5.0, copies: 4, turn: true }
    }
}

/// What came of it.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Nested {
    /// Different parts found in the drawing.
    pub parts: usize,
    pub asked: usize,
    pub placed: usize,
    /// How much of the sheet the parts reach over, X and Y, margin included.
    pub used: [f64; 2],
}

fn bounds(pts: impl Iterator<Item = [f64; 2]>) -> Option<([f64; 2], [f64; 2])> {
    let mut b: Option<([f64; 2], [f64; 2])> = None;
    for p in pts {
        b = Some(match b {
            None => (p, p),
            Some((lo, hi)) => ([lo[0].min(p[0]), lo[1].min(p[1])], [hi[0].max(p[0]), hi[1].max(p[1])]),
        });
    }
    b
}

/// The parts of a drawing: for each, its outline and everything inside it (chains, and points to drill).
pub fn parts(g: &Geometry) -> Vec<(Vec<usize>, Vec<usize>)> {
    let n = g.chains.len();
    let within = |k: usize, outer: usize| k != outer && g.chains[outer].closed && g.chains[outer].pts.len() >= 3 && g.chains[k].pts.first().is_some_and(|p| inside(*p, &g.chains[outer].pts));
    // an outline is a part's own when no other closed outline holds it
    let tops: Vec<usize> = (0..n).filter(|k| !g.chains[*k].pts.is_empty() && !(0..n).any(|o| within(*k, o))).collect();
    tops.iter()
        .map(|t| {
            let mut chains = vec![*t];
            chains.extend((0..n).filter(|k| within(*k, *t)));
            let points = (0..g.holes.len()).filter(|h| g.holes[*h].chain.is_none() && g.chains[*t].closed && inside(g.holes[*h].at, &g.chains[*t].pts)).collect();
            (chains, points)
        })
        .collect()
}

/// Lay copies of every part out on the sheet, from the lower left corner of the drawing as it is.
/// `given` is each toolpath's own list of outlines: the copies of any it holds are added to it.
pub fn nest(g: &mut Geometry, given: &mut [&mut Vec<usize>], n: &Nest) -> Nested {
    let found = parts(g);
    let copies = n.copies.max(1) as usize;
    let mut out = Nested { parts: found.len(), asked: found.len() * copies, ..Default::default() };
    if found.is_empty() {
        return out;
    }
    let boxes: Vec<([f64; 2], [f64; 2])> = found.iter().map(|(chains, _)| bounds(chains.iter().flat_map(|c| g.chains[*c].pts.iter().copied())).unwrap_or(([0.0; 2], [0.0; 2]))).collect();
    let origin = [boxes.iter().map(|b| b.0[0]).fold(f64::MAX, f64::min), boxes.iter().map(|b| b.0[1]).fold(f64::MAX, f64::min)];
    let (margin, gap) = (n.margin.max(0.0), n.gap.max(0.0));
    let size = |k: usize| (boxes[k].1[0] - boxes[k].0[0], boxes[k].1[1] - boxes[k].0[1]);
    // how tall a part lies: its shorter side where it may be turned
    let lying = |k: usize| { let (w, h) = size(k); if n.turn { w.min(h) } else { h } };
    // tallest first, so each row is filled with parts of a height
    let mut order: Vec<usize> = (0..found.len()).collect();
    order.sort_by(|a, b| lying(*b).total_cmp(&lying(*a)));
    // ---- where each copy goes: (part, lower left corner on the sheet, turned) -----------------------
    let mut places: Vec<(usize, [f64; 2], bool)> = Vec::new();
    let (mut x, mut y, mut row) = (margin, margin, 0.0f64);
    'all: for k in order {
        let (w, h) = size(k);
        // lying down first where it may be turned (lower rows, more of them); stood up if only that fits
        let ways: Vec<(f64, f64, bool)> = if n.turn && (w - h).abs() > 1e-9 { if h <= w { vec![(w, h, false), (h, w, true)] } else { vec![(h, w, true), (w, h, false)] } } else { vec![(w, h, false)] };
        for _ in 0..copies {
            let fits = |x: f64, y: f64| ways.iter().copied().find(|(pw, ph, _)| x + pw <= n.sheet[0] - margin + 1e-9 && y + ph <= n.sheet[1] - margin + 1e-9);
            let mut way = fits(x, y);
            if way.is_none() && row > 0.0 {
                // a new row above the one just filled
                x = margin;
                y += row + gap;
                row = 0.0;
                way = fits(x, y);
            }
            let Some((pw, ph, turned)) = way else { break 'all };
            places.push((k, [x, y], turned));
            out.used = [out.used[0].max(x + pw + margin), out.used[1].max(y + ph + margin)];
            x += pw + gap;
            row = row.max(ph);
        }
    }
    out.placed = places.len();
    // ---- the drawing remade: each part's first copy is the part itself, moved; the rest are made from it ----
    let before = g.clone();
    let mut seen = vec![false; found.len()];
    for (k, at, turned) in places {
        let (lo, hi) = boxes[k];
        let h = hi[1] - lo[1];
        // turned a quarter turn about its box's corner, then moved into place
        let to = |p: [f64; 2]| -> [f64; 2] {
            let q = [p[0] - lo[0], p[1] - lo[1]];
            let q = if turned { [h - q[1], q[0]] } else { q };
            [origin[0] + at[0] + q[0], origin[1] + at[1] + q[1]]
        };
        let (chains, points) = &found[k];
        if !std::mem::replace(&mut seen[k], true) {
            for c in chains {
                g.chains[*c].pts = before.chains[*c].pts.iter().map(|p| to(*p)).collect();
            }
            for (i, hole) in before.holes.iter().enumerate() {
                if points.contains(&i) || hole.chain.is_some_and(|c| chains.contains(&c)) {
                    g.holes[i].at = to(hole.at);
                }
            }
            continue;
        }
        // which new outline stands for which of the part's own
        let mut made: Vec<(usize, usize)> = Vec::new();
        for c in chains {
            g.chains.push(Chain { pts: before.chains[*c].pts.iter().map(|p| to(*p)).collect(), closed: before.chains[*c].closed });
            made.push((*c, g.chains.len() - 1));
        }
        for (i, hole) in before.holes.iter().enumerate() {
            let on = hole.chain.and_then(|c| made.iter().find(|m| m.0 == c).map(|m| m.1));
            if points.contains(&i) || on.is_some() {
                g.holes.push(Hole { at: to(hole.at), diameter: hole.diameter, chain: on });
            }
        }
        // every toolpath that was given one of the part's outlines is given this copy of it
        for list in given.iter_mut() {
            let more: Vec<usize> = list.iter().filter_map(|c| made.iter().find(|m| m.0 == *c).map(|m| m.1)).collect();
            list.extend(more);
        }
    }
    // a part that found no room at all stays where it was
    out
}

impl Job {
    /// Nest the drawing's parts on a sheet, giving every toolpath the copies of the outlines it was given.
    /// (Not a setup that looks at a 3D model from another side, which is given outlines of its own, traced for
    /// that side; nor a toolpath cut to the setup's own lines, which is told where they are when placed. A
    /// toolpath given one of those lines by hand keeps it: `draw` moves it along, past the copies)
    pub fn nest(&mut self, n: &Nest) -> Nested {
        let picks = |ops: &[Op], drawn: bool| -> Vec<Option<Vec<usize>>> { ops.iter().map(|o| (drawn && o.own.is_empty()).then(|| o.chains.clone())).collect() };
        let mut lists = picks(&self.ops, !self.traced_afresh(&self.placement));
        let mut others: Vec<Vec<Option<Vec<usize>>>> = self.setups.iter().map(|s| picks(&s.ops, !self.traced_afresh(&s.placement))).collect();
        // (how many each had: the copies are added after them)
        let had = |l: &Vec<Option<Vec<usize>>>| -> Vec<usize> { l.iter().map(|o| o.as_ref().map_or(0, |v| v.len())).collect() };
        let (own_had, others_had) = (had(&lists), others.iter().map(had).collect::<Vec<_>>());
        let mut out = Nested::default();
        self.draw(|g| {
            let mut all: Vec<&mut Vec<usize>> = lists.iter_mut().chain(others.iter_mut().flatten()).flatten().collect();
            out = nest(g, &mut all, n);
        });
        // each toolpath given the copies, after the outlines it has: those it had, as `draw` has left them
        let put = |ops: &mut Vec<Op>, lists: Vec<Option<Vec<usize>>>, had: &[usize]| {
            for ((op, list), had) in ops.iter_mut().zip(lists).zip(had) {
                if let Some(list) = list {
                    op.chains.extend_from_slice(&list[(*had).min(list.len())..]);
                }
            }
        };
        put(&mut self.ops, lists, &own_had);
        for ((s, l), h) in self.setups.iter_mut().zip(others).zip(others_had) {
            put(&mut s.ops, l, &h);
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::{post, OpKind, Side};

    /// A 60 x 30 plate with a 10 x 10 window and a point to drill in it, and a separate 20 x 20 square.
    fn drawing() -> Geometry {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [60.0, 0.0], [60.0, 30.0], [0.0, 30.0]], closed: true });
        g.chains.push(Chain { pts: vec![[10.0, 10.0], [20.0, 10.0], [20.0, 20.0], [10.0, 20.0]], closed: true });
        g.chains.push(Chain { pts: vec![[100.0, 0.0], [120.0, 0.0], [120.0, 20.0], [100.0, 20.0]], closed: true });
        g.holes.push(Hole { at: [50.0, 15.0], diameter: 0.0, chain: None });
        g
    }

    fn area(c: &Chain) -> f64 {
        c.area()
    }

    #[test]
    fn parts_are_outlines_with_what_lies_inside_them() {
        let g = drawing();
        let p = parts(&g);
        assert_eq!(p, vec![(vec![0, 1], vec![0]), (vec![2], vec![])]);
    }

    #[test]
    fn copies_are_packed_in_rows_and_toolpaths_follow() {
        let mut g = drawing();
        // one toolpath round the plate, one in its window, one round the square, and one with nothing given
        let (mut a, mut b, mut c, mut d) = (vec![0], vec![1], vec![2], Vec::new());
        let n = Nest { sheet: [200.0, 200.0], margin: 10.0, gap: 5.0, copies: 3, turn: false };
        let out = nest(&mut g, &mut [&mut a, &mut b, &mut c, &mut d], &n);
        assert_eq!((out.parts, out.asked, out.placed), (2, 6, 6));
        // three plates, three windows, three squares; three points to drill
        assert_eq!((g.chains.len(), g.holes.len()), (9, 3));
        // each toolpath has its outline and the two copies of it; the one given nothing still has nothing
        assert_eq!((a.len(), b.len(), c.len(), d.len()), (3, 3, 3, 0));
        assert_eq!((a[0], b[0], c[0]), (0, 1, 2));
        // the plates, the taller part, go first: three of 60 + 5 + 60 + 5 + 60 = 190 are too wide for 180 of sheet,
        // so two in the first row and the third starts the next, with the squares after it
        let corner = |k: usize| bounds(g.chains[k].pts.iter().copied()).unwrap().0;
        assert_eq!((corner(a[0]), corner(a[1]), corner(a[2])), ([10.0, 10.0], [75.0, 10.0], [10.0, 45.0]));
        assert_eq!((corner(c[0]), corner(c[1]), corner(c[2])), ([75.0, 45.0], [100.0, 45.0], [125.0, 45.0]));
        // every copy is the size and the way round of what it was copied from
        for list in [&a, &b, &c] {
            for k in list.iter() {
                assert!((area(&g.chains[*k]) - area(&g.chains[list[0]])).abs() < 1e-9);
            }
        }
        // a window stays 10 mm in from its plate's corner, and the point 50 across and 15 up
        for (plate, window) in a.iter().zip(&b) {
            let (p, w) = (corner(*plate), corner(*window));
            assert!((w[0] - p[0] - 10.0).abs() < 1e-9 && (w[1] - p[1] - 10.0).abs() < 1e-9);
            assert!(g.holes.iter().any(|h| (h.at[0] - p[0] - 50.0).abs() < 1e-9 && (h.at[1] - p[1] - 15.0).abs() < 1e-9));
        }
        // nothing overlaps, nothing is nearer than the gap, all is on the sheet inside its margin
        let boxes: Vec<_> = a.iter().chain(&c).map(|k| bounds(g.chains[*k].pts.iter().copied()).unwrap()).collect();
        for (i, p) in boxes.iter().enumerate() {
            assert!(p.0[0] >= 10.0 - 1e-9 && p.0[1] >= 10.0 - 1e-9 && p.1[0] <= 190.0 + 1e-9 && p.1[1] <= 190.0 + 1e-9, "{p:?}");
            for q in &boxes[i + 1..] {
                let apart = (q.0[0] - p.1[0]).max(p.0[0] - q.1[0]).max(q.0[1] - p.1[1]).max(p.0[1] - q.1[1]);
                assert!(apart >= 5.0 - 1e-9, "{p:?} {q:?}");
            }
        }
        assert_eq!(out.used, [155.0, 85.0]);
    }

    #[test]
    fn a_quarter_turn_fits_more_in_and_a_full_sheet_says_so() {
        // a strip 100 mm wide: the 60 x 30 plate lies along it once a row; an upright part is laid down
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [30.0, 0.0], [30.0, 60.0], [0.0, 60.0]], closed: true });
        // (with a notch, to see which way it has been turned)
        g.chains.push(Chain { pts: vec![[2.0, 50.0], [8.0, 50.0], [8.0, 56.0], [2.0, 56.0]], closed: true });
        let mut list = vec![0];
        let n = Nest { sheet: [100.0, 100.0], margin: 5.0, gap: 5.0, copies: 6, turn: true };
        let out = nest(&mut g, &mut [&mut list], &n);
        // laid down, 60 x 30: one a row in 90 mm of width, two rows in 90 of height... and stood up beside the first of each row
        assert!(out.placed < out.asked && out.placed >= 2, "{out:?}");
        assert_eq!(list.len(), out.placed);
        // the first is turned: its box is 60 wide and 30 tall, and its notch has gone from the top left to the bottom left
        let b = bounds(g.chains[0].pts.iter().copied()).unwrap();
        assert_eq!((b.1[0] - b.0[0], b.1[1] - b.0[1]), (60.0, 30.0));
        let notch = bounds(g.chains[1].pts.iter().copied()).unwrap();
        assert!(notch.0[0] - b.0[0] < 12.0 && notch.0[1] - b.0[1] < 10.0, "{notch:?} {b:?}");
        // turned, not mirrored: it still goes the same way round
        assert!(g.chains[0].area() > 0.0);
        // everything placed is on the sheet
        for k in &list {
            let q = bounds(g.chains[*k].pts.iter().copied()).unwrap();
            assert!(q.0[0] >= b.0[0].min(q.0[0]) && q.1[0] - (b.0[0] - 5.0) <= 95.0 + 1e-9 && q.1[1] - (b.0[1] - 5.0) <= 95.0 + 1e-9, "{q:?}");
        }
        // with turning not allowed it stands as drawn
        let mut g2 = Geometry::default();
        g2.chains.push(Chain { pts: vec![[0.0, 0.0], [30.0, 0.0], [30.0, 60.0], [0.0, 60.0]], closed: true });
        let out2 = nest(&mut g2, &mut [], &Nest { turn: false, copies: 2, ..n });
        let b2 = bounds(g2.chains[0].pts.iter().copied()).unwrap();
        assert_eq!((b2.1[0] - b2.0[0], b2.1[1] - b2.0[1], out2.placed), (30.0, 60.0, 2));
        // a sheet too small for even one: nothing is moved
        let mut g3 = drawing();
        let was = g3.clone();
        let none = nest(&mut g3, &mut [], &Nest { sheet: [20.0, 20.0], ..n });
        assert_eq!((none.placed, g3 == was), (0, true));
    }

    #[test]
    fn a_nested_job_cuts_every_copy() {
        let mut j = Job { geometry: drawing(), torch: Some(Default::default()), ..Default::default() };
        j.place();
        j.ops = vec![
            Op { chains: vec![1], side: Side::Inside, name: "Window".into(), ..Op::new(OpKind::Contour) },
            Op { chains: vec![0, 2], side: Side::Outside, name: "Parts".into(), ..Op::new(OpKind::Contour) },
        ];
        let once = post(&j).text.matches("M3\n").count();
        assert_eq!(once, 3);
        let out = j.nest(&Nest { sheet: [300.0, 200.0], copies: 4, ..Default::default() });
        assert_eq!((out.asked, out.placed), (8, 8));
        assert_eq!((j.ops[0].chains.len(), j.ops[1].chains.len()), (4, 8));
        // four windows, four plates and four squares, each pierced and cut once
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert_eq!(p.text.matches("M3\n").count(), 12);
    }
}
