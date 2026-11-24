//! Wire EDM: outlines cut right through the stock by a wire, programmed on
//! the true profile with the wire's offset left to the control (G41 / G42
//! and one offset number for each pass), a rough cut and skim cuts, and a
//! tab left to hold the slug until it has been secured.

use super::{fit_arcs, num, Chain, Geometry, Job, Move, Op, OpKind, Posted, Side};
use serde::{Deserialize, Serialize};

/// The wire machine and how it is told to do things.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct WireJob {
    /// Diameter of the wire.
    pub wire_dia: f64,
    /// The spark gap: how far the cut stands off the wire on the last pass, each side.
    pub gap: f64,
    /// The codes that thread the wire and cut it.
    pub thread: String,
    pub cut: String,
    /// What stops the machine for the slug to be secured.
    pub stop: String,
    /// Feed for the rough cut and for the skim cuts, mm/min.
    pub feed: f64,
    pub skim_feed: f64,
    /// The offset number the first pass uses; each pass after takes the next.
    pub first_offset: u32,
    /// How far the wire steps aside into the scrap to change its offset, where it cannot go back to its start.
    pub nick: f64,
    /// The letter the taper's angle is written with: A on most machines, T on a Fanuc.
    pub taper_word: String,
    /// 4-axis: U and V are where the top of the wire is, not how far it is from the bottom.
    pub uv_absolute: bool,
}

impl Default for WireJob {
    fn default() -> Self {
        Self { wire_dia: 0.25, gap: 0.02, thread: "M20".into(), cut: "M21".into(), stop: "M0".into(), feed: 3.0, skim_feed: 8.0, first_offset: 1, nick: 0.5, taper_word: "A".into(), uv_absolute: false }
    }
}

impl WireJob {
    /// The offset to put in the control for pass `k` (from 1) of `passes`,
    /// with each skim taking `skim` off: half the wire, the gap, and what the later passes will remove.
    pub fn offset(&self, k: u32, passes: u32, skim: f64) -> f64 {
        self.wire_dia / 2.0 + self.gap + skim.max(0.0) * passes.saturating_sub(k) as f64
    }
}

/// One outline as the wire cuts it.
#[derive(Debug, Clone, PartialEq)]
pub struct Cut {
    /// Where the wire is threaded.
    pub thread: [f64; 2],
    /// All round but the tab (or all of an open line), from the start point.
    pub main: Vec<[f64; 2]>,
    /// The tab, from the start point backwards to where the main cut stopped. Empty when none is left.
    pub tab: Vec<[f64; 2]>,
    /// Going along `main`, the scrap is on the left.
    pub scrap_left: bool,
    /// No offset: the wire runs on the line.
    pub on_line: bool,
    pub closed: bool,
    pub warning: Option<String>,
    /// 4-axis: the bottom outline and the top one, point for point the same way round.
    pub ring: Option<(Vec<[f64; 2]>, Vec<[f64; 2]>)>,
}

impl Cut {
    /// 4-axis: where the top of the wire is when its bottom is at `p`, a point on
    /// the bottom outline (or a little off it: the top is then as far off its own).
    pub fn upper_of(&self, p: [f64; 2]) -> Option<[f64; 2]> {
        let (low, up) = self.ring.as_ref()?;
        let n = low.len();
        let mut best = (f64::MAX, p);
        for i in 0..n {
            let (a, b) = (low[i], low[(i + 1) % n]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let t = (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
            let on = [a[0] + d[0] * t, a[1] + d[1] * t];
            let off = far(p, on);
            if off < best.0 {
                let (ua, ub) = (up[i], up[(i + 1) % n]);
                best = (off, [ua[0] + (ub[0] - ua[0]) * t + p[0] - on[0], ua[1] + (ub[1] - ua[1]) * t + p[1] - on[1]]);
            }
        }
        Some(best.1)
    }
}

/// Two closed outlines made to match point for point: the same number of
/// points each, going the same way round, each bottom point with the top
/// point the wire is to be at when it is there.
pub fn matched(lower: &Chain, upper: &Chain) -> Option<(Vec<[f64; 2]>, Vec<[f64; 2]>)> {
    let clean = |c: &Chain| {
        let mut pts = c.pts.clone();
        pts.dedup_by(|a, b| far(*a, *b) < 1e-9);
        if pts.len() > 2 && far(pts[0], pts[pts.len() - 1]) < 1e-9 {
            pts.pop();
        }
        pts
    };
    let (low, mut up) = (clean(lower), clean(upper));
    if !lower.closed || !upper.closed || low.len() < 3 || up.len() < 3 {
        return None;
    }
    let turn = |pts: &[[f64; 2]]| Chain { pts: pts.to_vec(), closed: true }.area() > 0.0;
    if turn(&low) != turn(&up) {
        up.reverse();
    }
    let (n, m) = (low.len(), up.len());
    if n == m {
        // corner for corner: begun where the corners lie nearest each other all round
        let cost = |r: usize| (0..n).map(|i| far(low[i], up[(i + r) % n])).sum::<f64>();
        let r = (0..n).min_by(|a, b| cost(*a).total_cmp(&cost(*b))).unwrap_or(0);
        return Some((low, (0..n).map(|i| up[(i + r) % n]).collect()));
    }
    // different numbers of points: matched by how far round each has gone, from the top's point nearest the bottom's first
    let r = (0..m).min_by(|a, b| far(low[0], up[*a]).total_cmp(&far(low[0], up[*b]))).unwrap_or(0);
    up.rotate_left(r);
    let shares = |pts: &[[f64; 2]]| {
        let k = pts.len();
        let total: f64 = (0..k).map(|i| far(pts[i], pts[(i + 1) % k])).sum();
        let mut gone = 0.0;
        (0..k)
            .map(|i| {
                let at = gone / total.max(1e-12);
                gone += far(pts[i], pts[(i + 1) % k]);
                at
            })
            .collect::<Vec<f64>>()
    };
    let (sl, su) = (shares(&low), shares(&up));
    let mut all: Vec<f64> = sl.iter().chain(su.iter()).copied().collect();
    all.sort_by(|a, b| a.total_cmp(b));
    all.dedup_by(|a, b| (*a - *b).abs() < 1e-7);
    let place = |pts: &[[f64; 2]], sh: &[f64], t: f64| {
        let k = pts.len();
        let i = sh.iter().rposition(|s| *s <= t + 1e-9).unwrap_or(0);
        let next = if i + 1 < k { sh[i + 1] } else { 1.0 };
        let f = ((t - sh[i]) / (next - sh[i]).max(1e-12)).clamp(0.0, 1.0);
        let (a, b) = (pts[i], pts[(i + 1) % k]);
        [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f]
    };
    Some((all.iter().map(|t| place(&low, &sl, *t)).collect(), all.iter().map(|t| place(&up, &su, *t)).collect()))
}

/// How a pair of outlines is cut with the wire leaning between them: the bottom one as a
/// plain cut would be, and the top one carried along with it.
pub fn plan_pair(op: &Op, g: &Geometry, index: usize, lower: &Chain, upper: &Chain) -> Option<Cut> {
    let (low, up) = matched(lower, upper)?;
    // (corners are not reshaped here: the two outlines have been matched point for point as they are)
    let mut cut = plan_chain(&Op { wire_round_in: 0.0, wire_round_out: 0.0, wire_relief: 0.0, ..op.clone() }, g, index, &Chain { pts: low.clone(), closed: true })?;
    // a start hole has to go right through: inside the top outline as well as the bottom
    if op.side == Side::Inside && !inside(cut.thread, &up) {
        cut.warning = Some(format!("the start hole at X{:.2} Y{:.2} is inside the bottom outline but not the top one: draw a point that is inside both", cut.thread[0], cut.thread[1]));
    }
    cut.ring = Some((low, up));
    Some(cut)
}

pub(crate) fn inside(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let mut odd = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) && p[0] < (b[0] - a[0]) * (p[1] - a[1]) / (b[1] - a[1]) + a[0] {
            odd = !odd;
        }
    }
    odd
}

pub(crate) fn far(a: [f64; 2], b: [f64; 2]) -> f64 {
    (a[0] - b[0]).hypot(a[1] - b[1])
}

/// How far `p` is from the nearest side of `poly`.
pub(crate) fn to_edge(p: [f64; 2], poly: &[[f64; 2]]) -> f64 {
    let n = poly.len();
    (0..n)
        .map(|i| {
            let (a, b) = (poly[i], poly[(i + 1) % n]);
            let d = [b[0] - a[0], b[1] - a[1]];
            let t = (((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
            far(p, [a[0] + d[0] * t, a[1] + d[1] * t])
        })
        .fold(f64::MAX, f64::min)
}

pub fn length(pts: &[[f64; 2]]) -> f64 {
    pts.windows(2).map(|w| far(w[0], w[1])).sum()
}

/// The outline with its sharp corners made what was asked for: a radius put on them, or a
/// round relief cut past those that turn into the scrap. `pts` go round once with the
/// first point not repeated; `scrap_left` is the scrap's side going round. Returns the new
/// outline and how many corners had no room for it.
pub fn shape_corners(pts: &[[f64; 2]], scrap_left: bool, op: &Op) -> (Vec<[f64; 2]>, usize) {
    let n = pts.len();
    let (r_in, r_out, relief) = (op.wire_round_in.max(0.0), op.wire_round_out.max(0.0), op.wire_relief.max(0.0));
    if n < 3 || (r_in <= 0.0 && r_out <= 0.0 && relief <= 0.0) {
        return (pts.to_vec(), 0);
    }
    let sharp = op.wire_corner_angle.clamp(5.0, 170.0).to_radians().cos();
    let unit = |a: [f64; 2], b: [f64; 2]| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0].hypot(d[1]).max(1e-12);
        [d[0] / l, d[1] / l]
    };
    // points round a centre from one angle to another, the given way, not counting the first
    let arc = |c: [f64; 2], r: f64, from: f64, sweep: f64| -> Vec<[f64; 2]> {
        let steps = ((sweep.abs().to_degrees() / 8.0).ceil() as usize).max(4);
        (1..=steps).map(|k| from + sweep * k as f64 / steps as f64).map(|a| [c[0] + r * a.cos(), c[1] + r * a.sin()]).collect()
    };
    let mut out: Vec<[f64; 2]> = Vec::new();
    let mut skipped = 0;
    for i in 0..n {
        let (p, v, q) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
        let (d1, d2) = (unit(p, v), unit(v, q));
        let cos = d1[0] * d2[0] + d1[1] * d2[1];
        let cross = d1[0] * d2[1] - d1[1] * d2[0];
        if cos >= sharp {
            out.push(v);
            continue;
        }
        let turns_left = cross > 0.0;
        // a corner that turns into the scrap is an inside corner of the part
        let inside_corner = turns_left == scrap_left;
        let room = far(p, v).min(far(v, q)) / 2.0;
        if inside_corner && relief > 0.0 {
            // a round pocket about the corner itself, cut on the part's side of it: in along the
            // first wall to a radius short of the corner, round the far side, and out along the second
            if relief > room {
                skipped += 1;
                out.push(v);
                continue;
            }
            let (a, b) = ([v[0] - d1[0] * relief, v[1] - d1[1] * relief], [v[0] + d2[0] * relief, v[1] + d2[1] * relief]);
            let (a0, a1) = ((a[1] - v[1]).atan2(a[0] - v[0]), (b[1] - v[1]).atan2(b[0] - v[0]));
            // the long way round, away from the scrap: the same way as the outline itself goes
            let tau = std::f64::consts::TAU;
            let sweep = if turns_left { (a1 - a0).rem_euclid(tau) } else { -(a0 - a1).rem_euclid(tau) };
            out.push(a);
            out.extend(arc(v, relief, a0, sweep));
            continue;
        }
        let r = if inside_corner { r_in } else { r_out };
        if r <= 0.0 {
            out.push(v);
            continue;
        }
        // a radius: tangent to both sides, the way the corner turns
        let half = (cos.clamp(-1.0, 1.0).acos()) / 2.0;
        let t = r * half.tan();
        if t > room {
            skipped += 1;
            out.push(v);
            continue;
        }
        let t1 = [v[0] - d1[0] * t, v[1] - d1[1] * t];
        let side = if turns_left { 1.0 } else { -1.0 };
        let c = [t1[0] - d1[1] * r * side, t1[1] + d1[0] * r * side];
        let a0 = (t1[1] - c[1]).atan2(t1[0] - c[0]);
        out.push(t1);
        out.extend(arc(c, r, a0, 2.0 * half * side));
    }
    (out, skipped)
}

/// Work out how one outline is cut: where the wire starts, which way the scrap lies, and the tab.
pub fn plan_chain(op: &Op, g: &Geometry, index: usize, c: &Chain) -> Option<Cut> {
    let mut pts = c.pts.clone();
    pts.dedup_by(|a, b| far(*a, *b) < 1e-9);
    if c.closed && pts.len() > 2 && far(pts[0], pts[pts.len() - 1]) < 1e-9 {
        pts.pop();
    }
    let lead = if op.lead > 0.0 { op.lead } else { 5.0 };
    if !c.closed {
        if pts.len() < 2 {
            return None;
        }
        // an open line: threaded a lead's length back from its start, in line with it
        let d = [pts[0][0] - pts[1][0], pts[0][1] - pts[1][1]];
        let l = d[0].hypot(d[1]).max(1e-9);
        let thread = [pts[0][0] + d[0] / l * lead, pts[0][1] + d[1] / l * lead];
        return Some(Cut { thread, main: pts, tab: Vec::new(), scrap_left: op.side == Side::Outside, on_line: op.side == Side::On, closed: false, warning: None, ring: None });
    }
    if pts.len() < 3 {
        return None;
    }
    let ccw = Chain { pts: pts.clone(), closed: true }.area() > 0.0;
    // its sharp corners rounded or relieved, where that is asked for
    let (pts, no_room) = if op.side == Side::On { (pts, 0) } else { shape_corners(&pts, ccw == (op.side == Side::Inside), op) };
    // begun in the middle of the longest straight side, away from the corners
    let n = pts.len();
    // (the first of them, where several are as long)
    let longest = (0..n).fold(0, |best, k| if far(pts[k], pts[(k + 1) % n]) > far(pts[best], pts[(best + 1) % n]) + 1e-9 { k } else { best });
    let (a, b) = (pts[longest], pts[(longest + 1) % n]);
    // (an outline that is all curve has no straight side: it is begun at one of its points)
    let straight = far(a, b) >= 2.0;
    let start = if straight { [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0] } else { a };
    let mut round = vec![start];
    round.extend((1..=n).map(|k| pts[(longest + k) % n]));
    if straight {
        round.push(start);
    }
    // the part kept is inside the outline (a punch: cut outside it) or outside it (a die opening: cut inside it)
    let within = op.side == Side::Inside;
    let d = [b[0] - a[0], b[1] - a[1]];
    let l = d[0].hypot(d[1]).max(1e-9);
    let left = [-d[1] / l, d[0] / l];
    // the scrap side of the first move: inside a counter-clockwise outline is to the left
    let scrap_left = ccw == within;
    let towards = if scrap_left { left } else { [-left[0], -left[1]] };
    let mut warning = None;
    let thread = if within {
        // a start hole: a point or hole drawn inside the outline, or else its middle
        let drawn = g.holes.iter().filter(|h| h.chain != Some(index) && inside(h.at, &pts)).map(|h| h.at).min_by(|p, q| far(*p, start).total_cmp(&far(*q, start)));
        drawn.unwrap_or_else(|| {
            let mid = [pts.iter().map(|p| p[0]).sum::<f64>() / n as f64, pts.iter().map(|p| p[1]).sum::<f64>() / n as f64];
            if inside(mid, &pts) && to_edge(mid, &pts) > 1.0 {
                warning = Some(format!("no start hole is drawn inside the outline: one is assumed at its middle, X{:.2} Y{:.2}. Drill it there, or draw a point where it is", mid[0], mid[1]));
                mid
            } else {
                let near = [start[0] + towards[0] * lead.min(2.0), start[1] + towards[1] * lead.min(2.0)];
                warning = Some(format!("no start hole is drawn inside the outline: one is assumed at X{:.2} Y{:.2}. Drill it there, or draw a point where it is", near[0], near[1]));
                near
            }
        })
    } else {
        [start[0] + towards[0] * lead, start[1] + towards[1] * lead]
    };
    if no_room > 0 && warning.is_none() {
        warning = Some(format!("{} corner{} had no room for the radius or relief asked for (it must fit in half of each side next to the corner) and {} left sharp", no_room, if no_room == 1 { "" } else { "s" }, if no_room == 1 { "is" } else { "are" }));
    }
    // the tab: the last of the way round, left until the slug has been secured
    let whole = length(&round);
    let tab = if op.side == Side::On { 0.0 } else { op.wire_tab.clamp(0.0, 0.8 * whole) };
    let (mut main, mut rest) = (round.clone(), Vec::new());
    if tab > 1e-6 {
        let stop = whole - tab;
        let mut gone = 0.0;
        main = vec![round[0]];
        for w in round.windows(2) {
            let l = far(w[0], w[1]);
            if rest.is_empty() && gone + l >= stop - 1e-9 {
                let t = ((stop - gone) / l.max(1e-12)).clamp(0.0, 1.0);
                let at = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
                if far(at, *main.last().unwrap()) > 1e-9 {
                    main.push(at);
                }
                rest.push(at);
                if far(at, w[1]) > 1e-9 {
                    rest.push(w[1]);
                }
            } else if rest.is_empty() {
                main.push(w[1]);
            } else {
                rest.push(w[1]);
            }
            gone += l;
        }
        // cut from the start point, backwards
        rest.reverse();
    }
    Some(Cut { thread, main, tab: rest, scrap_left, on_line: op.side == Side::On, closed: true, warning, ring: None })
}

/// What is done at a sharp corner, where the wire lags behind its guides and would round it off.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Corner {
    /// Nothing: the corner is cut at the feed of the rest.
    #[default]
    Plain,
    /// The feed is brought down for a little way before and after it.
    Slow,
    /// The wire waits at it to straighten up.
    Dwell,
    /// Where the scrap is on the outside of the turn, the wire runs on past the corner and
    /// comes back to it round a small loop in the scrap; other corners are slowed for.
    Loop,
}

impl Corner {
    pub const ALL: [Corner; 4] = [Corner::Plain, Corner::Slow, Corner::Dwell, Corner::Loop];
    pub fn name(self) -> &'static str {
        match self {
            Corner::Plain => "Nothing special",
            Corner::Slow => "Slow down",
            Corner::Dwell => "Wait",
            Corner::Loop => "Loop in the scrap",
        }
    }
}

/// A stretch of a pass to cut at one feed, or a wait.
#[derive(Debug, Clone, PartialEq)]
pub enum Piece {
    Run(Vec<[f64; 2]>, f64),
    Dwell(f64),
}

/// A run of points parted at a distance along it: both parts have the point where it is parted.
fn part_at(pts: &[[f64; 2]], d: f64) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let mut gone = 0.0;
    let mut head = vec![pts[0]];
    for (k, w) in pts.windows(2).enumerate() {
        let l = far(w[0], w[1]);
        if gone + l >= d - 1e-9 {
            let t = ((d - gone) / l.max(1e-12)).clamp(0.0, 1.0);
            let at = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t];
            if far(at, *head.last().unwrap()) > 1e-9 {
                head.push(at);
            }
            let mut tail = vec![at];
            tail.extend(pts[k + 1..].iter().copied().filter(|q| far(*q, at) > 1e-9));
            return (head, tail);
        }
        head.push(w[1]);
        gone += l;
    }
    (head, vec![pts[pts.len() - 1]])
}

/// One pass along `pts` at `feed`, parted up for what is to be done at its sharp corners.
/// `scrap_on_left` is the side the scrap lies on the way the pass runs.
pub fn cornered(pts: &[[f64; 2]], scrap_on_left: bool, feed: f64, op: &Op) -> Vec<Piece> {
    let n = pts.len();
    if op.wire_corner == Corner::Plain || n < 3 {
        return vec![Piece::Run(pts.to_vec(), feed)];
    }
    let size = op.wire_corner_len.max(0.05);
    let slow = feed * op.wire_corner_pct.clamp(5.0, 100.0) / 100.0;
    let sharp = op.wire_corner_angle.clamp(5.0, 170.0).to_radians().cos();
    let unit = |a: [f64; 2], b: [f64; 2]| {
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0].hypot(d[1]).max(1e-12);
        [d[0] / l, d[1] / l]
    };
    // the corners: where the way turns by more than the angle given. What to do at each
    let mut corners: Vec<(usize, Corner)> = Vec::new();
    for i in 1..n - 1 {
        let (a, b) = (unit(pts[i - 1], pts[i]), unit(pts[i], pts[i + 1]));
        if a[0] * b[0] + a[1] * b[1] < sharp {
            let turns_left = a[0] * b[1] - a[1] * b[0] > 0.0;
            // a loop goes on the outside of the turn: only where that is scrap
            let what = if op.wire_corner == Corner::Loop && turns_left == scrap_on_left { Corner::Slow } else { op.wire_corner };
            corners.push((i, what));
        }
    }
    if corners.is_empty() {
        return vec![Piece::Run(pts.to_vec(), feed)];
    }
    let mut out = Vec::new();
    let mut from = 0;
    for k in 0..=corners.len() {
        let to = corners.get(k).map_or(n - 1, |c| c.0);
        let run = &pts[from..=to];
        let head = k > 0 && corners[k - 1].1 == Corner::Slow;
        let tail = corners.get(k).is_some_and(|c| c.1 == Corner::Slow);
        let len = length(run);
        if (head && tail && len <= 2.0 * size) || (head ^ tail && len <= size) {
            out.push(Piece::Run(run.to_vec(), slow));
        } else {
            let (first, rest) = if head { part_at(run, size) } else { (Vec::new(), run.to_vec()) };
            let (middle, last) = if tail { part_at(&rest, length(&rest) - size) } else { (rest, Vec::new()) };
            if first.len() > 1 {
                out.push(Piece::Run(first, slow));
            }
            if middle.len() > 1 {
                out.push(Piece::Run(middle, feed));
            }
            if last.len() > 1 {
                out.push(Piece::Run(last, slow));
            }
        }
        if let Some((i, what)) = corners.get(k) {
            let c = pts[*i];
            match what {
                Corner::Dwell => out.push(Piece::Dwell(op.wire_corner_dwell.clamp(0.0, 60.0))),
                Corner::Loop => {
                    // on past the corner, across behind it, and back through it the new way
                    let (a, b) = (unit(pts[*i - 1], c), unit(c, pts[*i + 1]));
                    out.push(Piece::Run(vec![c, [c[0] + a[0] * size, c[1] + a[1] * size], [c[0] - b[0] * size, c[1] - b[1] * size], c], feed));
                }
                _ => {}
            }
        }
        from = to;
    }
    out
}

/// No-core cutting: the whole inside of an opening eroded away, so that nothing is left
/// to drop out. Rings a step apart, from the middle outwards to just short of the wall,
/// each begun at its point nearest where the wire is: the wire cuts straight across from
/// one to the next. `from` is the start hole and `keep` how far the last ring stays off
/// the wall. Returns the rings in the order they are cut, and what could not be done.
pub fn no_core(c: &Chain, from: [f64; 2], keep: f64, step: f64) -> (Vec<Vec<[f64; 2]>>, Option<String>) {
    let mut poly = c.pts.clone();
    poly.dedup_by(|a, b| far(*a, *b) < 1e-9);
    let Some(field) = super::Field::new(&[c], 0.0, 900) else { return (Vec::new(), None) };
    let step = step.max(0.02).max(field.cell * 2.0);
    // rings at each depth in from the wall, the deepest last found
    let mut levels: Vec<Vec<Vec<[f64; 2]>>> = Vec::new();
    let mut depth = keep;
    while levels.len() < 3000 {
        let rings: Vec<Vec<[f64; 2]>> = field
            .contours(-depth)
            .into_iter()
            .filter(|r| r.pts.len() >= 3)
            .map(|r| {
                let mut pts = super::simplify(&r.pts, true, 0.003);
                pts.push(pts[0]);
                pts
            })
            .collect();
        if rings.is_empty() {
            break;
        }
        levels.push(rings);
        depth += step;
    }
    // the way from one place to the next must stay in the opening, clear of its wall
    let clear = |a: [f64; 2], b: [f64; 2]| {
        let n = ((far(a, b) / (keep * 0.5).max(0.02)).ceil() as usize).clamp(1, 2000);
        (0..=n).all(|k| {
            let t = k as f64 / n as f64;
            let p = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
            inside(p, &poly) && to_edge(p, &poly) >= keep - 3.0 * field.cell
        })
    };
    let mut out: Vec<Vec<[f64; 2]>> = Vec::new();
    let mut at = from;
    let mut missed = 0usize;
    for rings in levels.into_iter().rev() {
        let mut left = rings;
        while !left.is_empty() {
            // the ring nearest where the wire is, begun at its nearest point
            let near = |r: &Vec<[f64; 2]>| r.iter().map(|p| far(*p, at)).fold(f64::MAX, f64::min);
            let k = (0..left.len()).min_by(|a, b| near(&left[*a]).total_cmp(&near(&left[*b]))).unwrap_or(0);
            let mut ring = left.swap_remove(k);
            ring.pop();
            let s = (0..ring.len()).min_by(|a, b| far(ring[*a], at).total_cmp(&far(ring[*b], at))).unwrap_or(0);
            ring.rotate_left(s);
            ring.push(ring[0]);
            if !clear(at, ring[0]) {
                missed += 1;
                continue;
            }
            at = ring[0];
            out.push(ring);
        }
    }
    let warning = (missed > 0).then(|| format!("the opening narrows so that {} ring{} of the no-core cut could not be reached without crossing its wall: a piece may be left to drop out. Cut it as an ordinary die opening with a tab, or in two toolpaths", missed, if missed == 1 { "" } else { "s" }));
    (out, warning)
}

/// Every outline a wire cut works on, planned: for the setup sheet. Empty where the toolpath has nothing it can cut.
pub fn planned(op: &Op, job: &Job) -> Vec<Cut> {
    let g = &job.geometry;
    if op.wire_four && op.side != Side::On {
        return match (op.chains.first().and_then(|i| g.chains.get(*i)), op.chains.get(1).and_then(|i| g.chains.get(*i))) {
            (Some(low), Some(up)) if op.chains.len() == 2 => plan_pair(op, g, op.chains[0], low, up).into_iter().collect(),
            _ => Vec::new(),
        };
    }
    let picked = if op.chains.is_empty() { super::auto_chains(op, g) } else { op.chains.clone() };
    picked.iter().filter_map(|i| g.chains.get(*i).and_then(|c| plan_chain(op, g, *i, c))).collect()
}

/// The program for a wire machine: Fanuc-style, with the wire's offset left to the control.
pub fn post(job: &Job) -> Posted {
    let Some(w) = &job.wire else { return Posted { text: String::new(), notes: Vec::new(), summary: Vec::new(), gain: None } };
    let mut o = String::new();
    let mut notes = Vec::new();
    let mut summary: Vec<Option<(f64, usize)>> = vec![None; job.ops.len()];
    let plain = |s: &str| s.chars().filter(|c| c.is_ascii() && !matches!(c, '(' | ')' | '\n' | '\r')).collect::<String>().to_ascii_uppercase();
    o.push_str(&format!("%\nO{:04} ({})\n", job.program, plain(&job.name)));
    if job.post.info { o.push_str(&super::output::info_header(job)); }
    o.push_str(&format!("( WIRE EDM, {} MM WIRE )\n", num(w.wire_dia).trim_end_matches('.')));
    // the offsets to set at the machine: each pass of each toolpath has its own number when they differ
    let ops: Vec<(usize, &Op)> = job.ops.iter().enumerate().filter(|(_, op)| op.enabled && op.kind == OpKind::Contour).collect();
    let mut table: Vec<(u32, f64)> = Vec::new();
    for (_, op) in &ops {
        if op.side == Side::On {
            continue;
        }
        let passes = op.wire_passes.clamp(1, 9);
        for k in 1..=passes {
            let (d, v) = (w.first_offset + k - 1, w.offset(k, passes, op.wire_skim));
            match table.iter().find(|t| t.0 == d) {
                Some(t) if (t.1 - v).abs() > 1e-9 => notes.push(format!("{}: offset D{} would have to be {:.3} mm here and {:.3} mm for a toolpath before it. Give the toolpaths the same passes and skim, or cut them in separate programs", op.name, d, v, t.1)),
                Some(_) => {}
                None => table.push((d, v)),
            }
        }
    }
    for (d, v) in &table {
        o.push_str(&format!("( OFFSET D{} = {:.3} )\n", d, v));
    }
    o.push_str(&format!("G21 G90 G40\nG{}\n", job.wcs));
    let at = |p: [f64; 2]| format!("X{} Y{}", num(p[0]), num(p[1]));
    // the moves along a run of points, the wire already at the first of them
    let run = |o: &mut String, pts: &[[f64; 2]], feed: f64, uv: &dyn Fn([f64; 2]) -> String, four: bool| {
        // (with the wire leaning a different way at every point there are no arcs to write)
        let found = if job.arcs && !four { fit_arcs(pts, 0.02) } else { pts[1..].iter().map(|q| Move::Line(*q)).collect() };
        let mut was = pts[0];
        let mut f = Some(feed);
        for m in found {
            let (to, mut line) = match m {
                Move::Line(to) => (to, format!("G1 {}{}", at(to), uv(to))),
                Move::Arc { to, centre, ccw } => (to, format!("{} {} I{} J{}", if ccw { "G3" } else { "G2" }, at(to), num(centre[0] - was[0]), num(centre[1] - was[1]))),
            };
            if let Some(v) = f.take() {
                line.push_str(&format!(" F{}", num(v)));
            }
            o.push_str(&line);
            o.push('\n');
            was = to;
        }
    };
    for (index, op) in &ops {
        let before = o.lines().count();
        let passes = if op.side == Side::On { 1 } else { op.wire_passes.clamp(1, 9) };
        let four = op.wire_four && op.side != Side::On;
        let chains: Vec<(usize, &Chain, Option<&Chain>)> = if four {
            // the bottom outline and then the top one, as picked
            match (op.chains.first().and_then(|i| job.geometry.chains.get(*i)), op.chains.get(1).and_then(|i| job.geometry.chains.get(*i))) {
                (Some(low), Some(up)) if op.chains.len() == 2 && low.closed && up.closed => vec![(op.chains[0], low, Some(up))],
                _ => {
                    notes.push(format!("{}: a 4-axis cut needs two closed outlines picked under Geometry: the bottom's first, then the top's", op.name));
                    Vec::new()
                }
            }
        } else {
            let picked = if op.chains.is_empty() { super::auto_chains(op, &job.geometry) } else { op.chains.clone() };
            picked.iter().filter_map(|i| job.geometry.chains.get(*i).map(|c| (*i, c, None))).collect()
        };
        let mut cut_len = 0.0;
        if job.post.info { o.push_str(&super::output::info_toolpath(job, op, *index + 1)); }
        o.push_str(&format!("( {} )\n", plain(&op.name)));
        if four && !chains.is_empty() {
            let thick = job.stock_box.map_or(String::new(), |(lo, hi)| format!(", {} MM ABOVE IT", num(hi[2] - lo[2]).trim_end_matches('.')));
            o.push_str(&format!("( 4-AXIS: X Y IS THE BOTTOM OF THE PART, U V THE TOP{}{} )\n", thick, if w.uv_absolute { "" } else { ", MEASURED FROM X Y" }));
        }
        if op.wire_taper > 0.0 && op.side != Side::On && !four {
            // which way the wall slopes, in words the setter can check the first cut against
            let wider_up = (op.side == Side::Inside) != op.wire_lean_scrap;
            o.push_str(&format!("( TAPER {} DEG A SIDE: THE {} IS WIDER AT THE {} )\n", num(op.wire_taper.clamp(0.0, 45.0)).trim_end_matches('.'), if op.side == Side::Inside { "OPENING" } else { "PART" }, if wider_up { "TOP" } else { "BOTTOM" }));
            // how far the wall moves over the thickness: the size the other face comes out
            if let Some((lo, hi)) = job.stock_box {
                let shift = (hi[2] - lo[2]) * op.wire_taper.clamp(0.0, 45.0).to_radians().tan();
                if shift > 1e-6 {
                    o.push_str(&format!("( OVER {} MM OF THICKNESS EACH WALL MOVES {:.3} MM )\n", num(hi[2] - lo[2]).trim_end_matches('.'), shift));
                }
            }
        }
        for (ci, c, top) in chains {
            // no-core: the inside of a die opening eroded away first, so no tab is wanted
            let nocore = op.wire_nocore && op.side == Side::Inside && top.is_none() && c.closed;
            let planned = match top {
                Some(up) => plan_pair(op, &job.geometry, ci, c, up),
                None if nocore => plan_chain(&Op { wire_tab: 0.0, ..(*op).clone() }, &job.geometry, ci, c),
                None => plan_chain(op, &job.geometry, ci, c),
            };
            let Some(cut) = planned else { continue };
            // ---- collisions avoided: a wire cannot lift over what is in its way, so an outline whose cut would
            // meet a clamp or a jaw is not cut at all, and the others are ----
            if job.collide.on && job.collide.avoid {
                let zones = super::collide::keep_out(job, (w.wire_dia + 2.0 * w.gap.max(0.0)) / 2.0);
                let mut whole = cut.main.clone();
                whole.extend(cut.tab.iter().rev());
                if let Some(name) = super::collide::meets(&whole, false, &zones).or_else(|| super::collide::meets(&[cut.thread, cut.main.first().copied().unwrap_or(cut.thread)], false, &zones)) {
                    notes.push(format!("{}: an outline is not cut, to keep clear of {}: the wire would run into it. Move the holding device, or cut that outline in another setup", op.name, name));
                    continue;
                }
            }
            if let Some(why) = &cut.warning {
                notes.push(format!("{}: {}", op.name, why));
            }
            if top.is_none() && op.side != Side::On {
                // an inside corner's radius is made by the wire's offset path: it must be bigger than the biggest offset
                let biggest = w.offset(1, passes, op.wire_skim);
                for (r, what) in [(op.wire_relief, "relief"), (if op.wire_relief > 0.0 { 0.0 } else { op.wire_round_in }, "inside corner radius")] {
                    if r > 0.0 && r <= biggest + 1e-9 {
                        notes.push(format!("{}: the {} of {:.3} mm is no bigger than the wire's offset of {:.3} mm: the control cannot make it and will stop. Make it bigger", op.name, what, r, biggest));
                    }
                }
            }
            // 4-axis: the U V words that go with a place on the bottom outline; upright at the start hole
            let uv = |p: [f64; 2]| -> String {
                match cut.upper_of(p) {
                    Some(u) if far(p, cut.thread) > 1e-9 => {
                        let v = if w.uv_absolute { u } else { [u[0] - p[0], u[1] - p[1]] };
                        format!(" U{} V{}", num(v[0]), num(v[1]))
                    }
                    Some(_) => {
                        let v = if w.uv_absolute { p } else { [0.0, 0.0] };
                        format!(" U{} V{}", num(v[0]), num(v[1]))
                    }
                    None => String::new(),
                }
            };
            let four = cut.ring.is_some();
            o.push_str(&format!("G0 {}{}\n{}\n", at(cut.thread), uv(cut.thread), w.thread.trim()));
            if nocore {
                // rings from the middle out to just short of where the first pass will run
                let keep = w.offset(1, passes, op.wire_skim) + 0.05;
                let kerf = w.wire_dia + 2.0 * w.gap;
                if op.wire_step > 0.9 * kerf {
                    notes.push(format!("{}: the no-core rings are {:.2} mm apart, and the wire's slot is only {:.2} mm wide: slivers may be left between them", op.name, op.wire_step, kerf));
                }
                let (rings, why) = no_core(c, cut.thread, keep, op.wire_step);
                if let Some(why) = why {
                    notes.push(format!("{}: {}", op.name, why));
                }
                if !rings.is_empty() {
                    o.push_str(&format!("( NO-CORE: {} RINGS )\n", rings.len()));
                    let mut was = cut.thread;
                    for ring in &rings {
                        o.push_str(&format!("G40 G1 {} F{}\n", at(ring[0]), num(w.feed)));
                        cut_len += far(was, ring[0]) + length(ring);
                        run(&mut o, ring, w.feed, &|_| String::new(), false);
                        was = ring[0];
                    }
                }
            }
            // a stretch of the outline cut in every pass, back and forth. Its first end is
            // where the wire comes in from its start hole; its far end may be shut in the kerf
            let taper = if cut.on_line || four { 0.0 } else { op.wire_taper.clamp(0.0, 45.0) };
            let letter = w.taper_word.trim().chars().next().filter(|c| c.is_ascii_alphabetic()).unwrap_or('A').to_ascii_uppercase();
            let mut stretch = |o: &mut String, pts: &[[f64; 2]], scrap_left: bool, far_end_free: bool| {
                let (first, last) = (pts[0], pts[pts.len() - 1]);
                // beside the far end, a step into the scrap
                let (p, q) = (pts[pts.len() - 2], last);
                let d = [q[0] - p[0], q[1] - p[1]];
                let l = d[0].hypot(d[1]).max(1e-9);
                let side = if scrap_left { 1.0 } else { -1.0 };
                let nick = [last[0] - d[1] / l * side * w.nick, last[1] + d[0] / l * side * w.nick];
                let mut at_far = false;
                for k in 1..=passes {
                    let forward = !at_far;
                    let comp = if cut.on_line { "G40" } else if scrap_left == forward { "G41" } else { "G42" };
                    let feed = if k == 1 { w.feed } else { w.skim_feed };
                    let d = if cut.on_line { String::new() } else { format!(" D{}", w.first_offset + k - 1) };
                    o.push_str(&format!("( PASS {} )\n", k));
                    if taper > 0.0 {
                        // the wire leans to the left or right of the way it is going: G51 or G52.
                        // Its top goes towards the scrap, or away from it, whichever way the pass runs
                        let scrap_on_left = scrap_left == forward;
                        o.push_str(&format!("{} {}{}\n", if scrap_on_left == op.wire_lean_scrap { "G51" } else { "G52" }, letter, num(taper)));
                    }
                    // the pass, parted up for what is done at its sharp corners (not where the wire leans a different way at every point)
                    let go = |o: &mut String, path: &[[f64; 2]]| {
                        let pieces = if four || cut.on_line { vec![Piece::Run(path.to_vec(), feed)] } else { cornered(path, scrap_left == forward, feed, op) };
                        for piece in pieces {
                            match piece {
                                Piece::Run(p, f) => run(o, &p, f, &uv, four),
                                Piece::Dwell(secs) => o.push_str(&format!("G4 X{}\n", num(secs))),
                            }
                        }
                    };
                    if forward {
                        o.push_str(&format!("{}{} G1 {}{} F{}\n", comp, d, at(first), uv(first), num(feed)));
                        go(o, pts);
                    } else {
                        let back: Vec<[f64; 2]> = pts.iter().rev().copied().collect();
                        o.push_str(&format!("{}{} G1 {}{} F{}\n", comp, d, at(last), uv(last), num(feed)));
                        go(o, &back);
                    }
                    cut_len += length(pts);
                    at_far = forward;
                    // off the outline with the offset cancelled, ready for the next pass or to leave
                    if at_far && !far_end_free {
                        o.push_str(&format!("G40 G1 {}{}\n", at(nick), uv(nick)));
                    } else {
                        o.push_str(&format!("G40 G1 {}{}\n", at(cut.thread), uv(cut.thread)));
                    }
                    if taper > 0.0 {
                        o.push_str("G50\n");
                    }
                }
                // left shut in the kerf: the wire is cut and threaded again at the start
                if at_far && !far_end_free {
                    o.push_str(&format!("{}\nG0 {}{}\n{}\n", w.cut.trim(), at(cut.thread), uv(cut.thread), w.thread.trim()));
                }
            };
            let loop_whole = cut.closed && cut.tab.is_empty();
            stretch(&mut o, &cut.main, cut.scrap_left, loop_whole);
            if !cut.tab.is_empty() {
                o.push_str(&format!("{} ( SECURE THE SLUG, THEN CYCLE START )\n", w.stop.trim()));
                // the tab is cut backwards from the start, so the scrap is on the other hand
                stretch(&mut o, &cut.tab, !cut.scrap_left, false);
            }
            o.push_str(&format!("{}\n", w.cut.trim()));
        }
        if cut_len > 0.0 {
            summary[*index] = Some((cut_len, o.lines().count() - before));
        } else {
            notes.push(format!("{}: no outline to cut", op.name));
        }
    }
    o.push_str("M30\n%\n");
    Posted { text: job.post_edit.apply(&o), notes, summary, gain: None }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::interp::MoveKind;

    /// A 40 x 20 rectangle drawn counter-clockwise, with a job set up for wire.
    fn job(side: Side) -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]], closed: true });
        let mut j = Job { geometry: g, wire: Some(WireJob::default()), ..Default::default() };
        j.place();
        j.ops = vec![Op { chains: vec![0], side, name: "Wire cut".into(), ..Op::new(OpKind::Contour) }];
        j
    }

    fn checked(text: &str) -> crate::gcode::Analysis {
        let a = crate::gcode::analyze(text, &crate::gcode::interp::Options { dialect: crate::gcode::reference::Dialect::Fanuc, rapid_rate: 5000.0 });
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Error), "{:?}\n{}", a.diagnostics.iter().take(5).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>(), text);
        a
    }

    #[test]
    fn a_punch_is_cut_from_outside_on_the_true_outline() {
        let mut j = job(Side::Outside);
        // (the program as it is without the remarks that say what it was made from: this is about its own lines)
        j.post.info = false;
        let c = plan_chain(&j.ops[0], &j.geometry, 0, &j.geometry.chains[0]).unwrap();
        // begun in the middle of a long side, threaded 5 mm out from it in the scrap
        assert_eq!(c.main[0], [20.0, 0.0]);
        assert_eq!(c.thread, [20.0, -5.0]);
        assert!(!c.scrap_left && c.tab.is_empty() && c.warning.is_none());
        assert!((length(&c.main) - 120.0).abs() < 1e-9 && c.main[0] == *c.main.last().unwrap());
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        // the offset for the control: half the wire and the gap
        assert!(t.contains("( OFFSET D1 = 0.145 )") && t.contains("0.25 MM WIRE"), "{t}");
        // threaded, in with the wire to the right of the way it goes (the scrap outside a counter-clockwise outline), out with it cancelled, wire cut
        assert!(t.contains("G0 X20. Y-5.\nM20\n( PASS 1 )\nG42 D1 G1 X20. Y0. F3.\nG1 X40. Y0. F3.\nG1 X40. Y20.\nG1 X0. Y20.\nG1 X0. Y0.\nG1 X20. Y0.\nG40 G1 X20. Y-5.\nM21\nM30"), "{t}");
        // no spindle, no tool, no Z
        assert!(!t.contains('Z') && !t.contains("M3\n") && !t.contains("M6") && !t.contains("G43"), "{t}");
        let a = checked(t);
        let cut: f64 = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2)).sqrt()).sum();
        assert!((cut - 130.0).abs() < 1e-6, "{cut}");
        assert_eq!(p.summary[0].map(|s| s.0), Some(120.0));
    }

    #[test]
    fn a_die_opening_starts_in_a_hole_and_skims_back_and_forth() {
        let mut j = job(Side::Inside);
        // with no start hole drawn one is assumed at the middle, and said
        let c = plan_chain(&j.ops[0], &j.geometry, 0, &j.geometry.chains[0]).unwrap();
        assert_eq!(c.thread, [20.0, 10.0]);
        assert!(c.scrap_left && c.warning.as_ref().is_some_and(|w| w.contains("X20.00 Y10.00")));
        assert!(post(&j).notes.iter().any(|n| n.contains("no start hole is drawn")));
        // a point drawn inside is used, and nothing is said
        j.geometry.holes.push(crate::cam::Hole { at: [8.0, 6.0], diameter: 0.0, chain: None });
        let c = plan_chain(&j.ops[0], &j.geometry, 0, &j.geometry.chains[0]).unwrap();
        assert_eq!(c.thread, [8.0, 6.0]);
        assert!(c.warning.is_none());
        // three passes: each its own offset, the skims run the other way with the offset on the other hand
        j.ops[0].wire_passes = 3;
        j.ops[0].wire_skim = 0.02;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        assert!(t.contains("( OFFSET D1 = 0.185 )") && t.contains("( OFFSET D2 = 0.165 )") && t.contains("( OFFSET D3 = 0.145 )"), "{t}");
        assert!(t.contains("( PASS 1 )\nG41 D1 G1 X20. Y0. F3.\nG1 X40. Y0. F3.") && t.contains("( PASS 2 )\nG42 D2 G1 X20. Y0. F8.\nG1 X0. Y0. F8.") && t.contains("( PASS 3 )\nG41 D3 G1 X20. Y0. F8.\nG1 X40. Y0. F8."), "{t}");
        // back to the start hole to change offset each time; one threading, one cut
        assert_eq!(t.matches("G40 G1 X8. Y6.").count(), 3);
        assert_eq!((t.matches("M20").count(), t.matches("M21").count()), (1, 1));
        checked(t);
    }

    #[test]
    fn a_tab_holds_the_slug_until_it_is_secured() {
        let mut j = job(Side::Outside);
        j.ops[0].wire_tab = 6.0;
        j.ops[0].wire_passes = 2;
        let c = plan_chain(&j.ops[0], &j.geometry, 0, &j.geometry.chains[0]).unwrap();
        // all round but the last 6 mm, which ends back at the start
        assert!((length(&c.main) - 114.0).abs() < 1e-9 && (length(&c.tab) - 6.0).abs() < 1e-9);
        assert_eq!((*c.main.last().unwrap(), c.tab[0], *c.tab.last().unwrap()), ([14.0, 0.0], [20.0, 0.0], [14.0, 0.0]));
        let p = post(&j);
        let t = &p.text;
        // rough round to the tab, a step aside into the scrap, the skim back; then the stop, then the tab the same way
        let stop = t.find("M0 ( SECURE THE SLUG, THEN CYCLE START )").expect(t);
        let (first, second) = t.split_at(stop);
        assert!(first.contains("G42 D1 G1 X20. Y0. F3.") && first.contains("G1 X14. Y0.\nG40 G1 X14. Y-0.5\n( PASS 2 )\nG41 D2 G1 X14. Y0. F8."), "{first}");
        assert!(first.trim_end().ends_with("G40 G1 X20. Y-5."), "{first}");
        // the tab is cut backwards from the start, so the offset is on the other hand: still in the scrap
        assert!(second.contains("( PASS 1 )\nG41 D1 G1 X20. Y0. F3.\nG1 X14. Y0. F3.\nG40 G1 X14. Y-0.5\n( PASS 2 )\nG42 D2 G1 X14. Y0. F8.\nG1 X20. Y0. F8.\nG40 G1 X20. Y-5.\nM21"), "{second}");
        // the checker knows a wire program for what it is: nothing about a stopped spindle or the wire's own M codes
        let an = checked(t);
        assert!(an.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Warning), "{:?}", an.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // every bit of the outline is cut in both passes
        assert_eq!(p.summary[0].map(|s| (s.0 * 1000.0).round()), Some(240_000.0));
    }

    #[test]
    fn a_taper_leans_the_wire_the_same_way_whichever_way_it_runs() {
        // a die opening, the wire's top towards the scrap in the middle: clearance below the cutting edge
        let mut j = job(Side::Inside);
        j.stock.thickness = 20.0;
        j.place();
        j.geometry.holes.push(crate::cam::Hole { at: [8.0, 6.0], diameter: 0.0, chain: None });
        j.ops[0].wire_taper = 1.5;
        j.ops[0].wire_passes = 2;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        assert!(t.contains("( TAPER 1.5 DEG A SIDE: THE OPENING IS WIDER AT THE BOTTOM )"), "{t}");
        // 20 mm thick at 1.5 degrees: 0.524 mm a wall
        assert!(t.contains("EACH WALL MOVES 0.524 MM"), "{t}");
        // round counter-clockwise the scrap is on the left: lean left. Coming back, on the right: lean right.
        // Each lean is set before the offset comes on and taken off after it goes
        assert!(t.contains("( PASS 1 )\nG51 A1.5\nG41 D1 G1 X20. Y0. F3.") && t.contains("G40 G1 X8. Y6.\nG50\n( PASS 2 )\nG52 A1.5\nG42 D2 G1 X20. Y0. F8."), "{t}");
        assert_eq!(t.matches("G50\n").count(), 2);
        // the checker takes the angle for what it is: no rotary axis, no scaling, the same path as without
        let with = checked(t);
        assert!(with.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Warning), "{:?}", with.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        assert!(with.segments.iter().all(|s| s.rot_to.iter().all(|a| *a == 0.0)));
        j.ops[0].wire_taper = 0.0;
        let plain = post(&j);
        assert!(!plain.text.contains("G51") && !plain.text.contains("G50") && !plain.text.contains("TAPER"));
        assert_eq!(checked(&plain.text).segments.len(), with.segments.len());
        // leaning the other way, and written with a Fanuc's T
        j.ops[0].wire_taper = 2.0;
        j.ops[0].wire_lean_scrap = false;
        j.wire.as_mut().unwrap().taper_word = "t".into();
        let t = post(&j).text;
        assert!(t.contains("THE OPENING IS WIDER AT THE TOP") && t.contains("( PASS 1 )\nG52 T2.\nG41 D1"), "{t}");
        // a punch whose wire leans to the scrap outside it is wider at the top; a tab's passes lean the same way
        let mut k = job(Side::Outside);
        k.ops[0].wire_taper = 1.0;
        k.ops[0].wire_tab = 6.0;
        let t = post(&k).text;
        assert!(t.contains("THE PART IS WIDER AT THE TOP"), "{t}");
        let stop = t.find("M0 (").unwrap();
        // forwards the scrap is on the right (G42) and the wire leans right; the tab, cut backwards, has both on the left
        assert!(t[..stop].contains("G52 A1.\nG42 D1") && t[stop..].contains("G51 A1.\nG41 D1"), "{t}");
        // a slit on the line is cut upright whatever is asked
        k.ops[0].side = Side::On;
        assert!(!post(&k).text.contains("G51") && !post(&k).text.contains("G52"));
    }

    /// A 40 x 20 rectangle for the bottom and a 36 x 16 one inside it for the top, 2 mm in all round.
    fn pair(side: Side) -> Job {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]], closed: true });
        // (drawn the other way round and from another corner: it is matched all the same)
        g.chains.push(Chain { pts: vec![[38.0, 18.0], [38.0, 2.0], [2.0, 2.0], [2.0, 18.0]], closed: true });
        let mut j = Job { geometry: g, wire: Some(WireJob::default()), ..Default::default() };
        j.stock.thickness = 10.0;
        j.place();
        j.ops = vec![Op { chains: vec![0, 1], side, wire_four: true, name: "Wire cut".into(), ..Op::new(OpKind::Contour) }];
        j
    }

    #[test]
    fn outlines_are_matched_corner_for_corner_or_by_how_far_round() {
        let j = pair(Side::Outside);
        let (low, up) = matched(&j.geometry.chains[0], &j.geometry.chains[1]).unwrap();
        // the same number of corners: each with the one nearest it, the same way round
        assert_eq!(low, vec![[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]]);
        assert_eq!(up, vec![[2.0, 2.0], [38.0, 2.0], [38.0, 18.0], [2.0, 18.0]]);
        // a square and a circle of 72 points: matched by how far round, every point of either with a place on the other
        let square = Chain { pts: vec![[-10.0, -10.0], [10.0, -10.0], [10.0, 10.0], [-10.0, 10.0]], closed: true };
        let circle = Chain { pts: (0..72).map(|k| (k as f64 * 5.0 - 135.0).to_radians()).map(|a| [8.0 * a.cos(), 8.0 * a.sin()]).collect(), closed: true };
        let (low, up) = matched(&square, &circle).unwrap();
        assert_eq!(low.len(), up.len());
        assert!(low.len() >= 72 && low.len() <= 76, "{}", low.len());
        // each corner of the square is with the point of the circle towards that corner
        for corner in &square.pts {
            let k = low.iter().position(|p| far(*p, *corner) < 1e-9).expect("corner kept");
            let want = [corner[0] / 200.0f64.sqrt() * 8.0, corner[1] / 200.0f64.sqrt() * 8.0];
            assert!(far(up[k], want) < 0.05, "{:?} {:?}", up[k], want);
        }
        // and nowhere does the wire lean further than the outlines are apart
        assert!(low.iter().zip(&up).all(|(a, b)| far(*a, *b) < 10.0 * 2.0f64.sqrt() - 8.0 + 1e-6));
        // an open line cannot be matched
        assert!(matched(&square, &Chain { pts: vec![[0.0, 0.0], [5.0, 0.0], [5.0, 5.0]], closed: false }).is_none());
    }

    #[test]
    fn a_four_axis_cut_writes_where_the_top_of_the_wire_is() {
        let mut j = pair(Side::Outside);
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        assert!(t.contains("( 4-AXIS: X Y IS THE BOTTOM OF THE PART, U V THE TOP, 10 MM ABOVE IT, MEASURED FROM X Y )"), "{t}");
        // threaded upright; in to the middle of the bottom's long side, the top over the middle of its own, 2 mm in
        assert!(t.contains("G0 X20. Y-5. U0. V0.\nM20\n( PASS 1 )\nG42 D1 G1 X20. Y0. U0. V2. F3.\n"), "{t}");
        // each bottom corner with its top corner, as how far the top is from the bottom
        assert!(t.contains("G1 X40. Y0. U-2. V2. F3.\nG1 X40. Y20. U-2. V-2.\nG1 X0. Y20. U2. V-2.\nG1 X0. Y0. U2. V2.\nG1 X20. Y0. U0. V2.\nG40 G1 X20. Y-5. U0. V0.\nM21"), "{t}");
        // no taper codes and no arcs with it
        assert!(!t.contains("G51") && !t.contains("G52") && !t.contains("G2 ") && !t.contains("G3 "));
        // the checker reads it without complaint and sees the same path as the bottom outline alone
        let a = checked(t);
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Warning), "{:?}", a.diagnostics.iter().map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        let cut: f64 = a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2)).sqrt()).sum();
        assert!((cut - 130.0).abs() < 1e-6, "{cut}");
        // written as where the top is, for a machine that wants it so
        j.wire.as_mut().unwrap().uv_absolute = true;
        let t = post(&j).text;
        assert!(t.contains("G0 X20. Y-5. U20. V-5.") && t.contains("G1 X40. Y0. U38. V2. F3.") && !t.contains("MEASURED FROM"), "{t}");
        j.wire.as_mut().unwrap().uv_absolute = false;
        // a tab and a skim: the top is carried to the end of the tab and aside with the bottom
        j.ops[0].wire_tab = 6.0;
        j.ops[0].wire_passes = 2;
        let t = post(&j).text;
        assert!(t.contains("G1 X14. Y0. U0.6 V2.\nG40 G1 X14. Y-0.5 U0.6 V2.\n( PASS 2 )\nG41 D2 G1 X14. Y0. U0.6 V2. F8."), "{t}");
        checked(&t);
        // one outline, or an open one, will not do
        j.ops[0].chains = vec![0];
        let p = post(&j);
        assert!(p.notes.iter().any(|n| n.contains("needs two closed outlines")) && !p.text.contains("M20"), "{:?}", p.notes);
        // a die's start hole must be inside both outlines
        let mut d = pair(Side::Inside);
        d.geometry.holes.push(crate::cam::Hole { at: [1.0, 1.0], diameter: 0.0, chain: None });
        assert!(post(&d).notes.iter().any(|n| n.contains("inside the bottom outline but not the top one")), "{:?}", post(&d).notes);
        d.geometry.holes[0].at = [10.0, 10.0];
        assert!(post(&d).notes.is_empty(), "{:?}", post(&d).notes);
    }

    #[test]
    fn the_wire_setup_sheet_lists_offsets_start_holes_and_cuts() {
        let mut j = job(Side::Outside);
        j.name = "Punch".into();
        j.stock.thickness = 15.0;
        j.place();
        j.ops[0].wire_passes = 3;
        j.ops[0].wire_skim = 0.02;
        j.ops[0].wire_tab = 6.0;
        j.ops[0].wire_taper = 1.0;
        let html = crate::cam::output::setup_sheet(&j);
        if let Ok(to) = std::env::var("GM_SHEET_OUT") {
            std::fs::write(to, &html).unwrap();
        }
        assert!(html.contains("Wire EDM setup sheet") && html.contains("15.0 mm thick") && html.contains("0.25 mm, spark gap 0.02 mm a side"), "{html}");
        // each offset once, with its value and what it is for
        for (d, v, what) in [(1, "0.185", "the rough cut"), (2, "0.165", "skim 1"), (3, "0.145", "skim 2")] {
            assert!(html.contains(&format!("<tr><td>D{d}</td><td class=\"n\">{v} mm</td><td>{what}</td>")), "D{d}\n{html}");
        }
        // the cut: what it keeps, where the wire goes in, its passes, tab and wall
        assert!(html.contains("the inside (a punch)") && html.contains("X20 Y-5") && html.contains("3 (D1 to D3)") && html.contains("6 mm, then stop") && html.contains("1&deg; a side, wider at the top"), "{html}");
        // threaded once for the outline and again after the first stretch ends shut in the kerf; one stop for the slug
        let text = post(&j).text;
        assert!(html.contains(&format!("<b>Wire threaded</b>{} times", text.matches("M20").count())) && html.contains("<b>Stops to secure a slug</b>1<"), "{html}");
        // every pass of all 120 mm, and a time for it that is the cutting moves' own
        assert!(html.contains("360 mm, all passes") && html.contains("<td class=\"n\">360 mm</td>"), "{html}");
        assert!(!html.contains("<td class=\"n\">0 s</td>") && html.contains("stroke=\"#c8791a\" stroke-width=\"4\""), "{html}");
        // a die with no start hole drawn carries the warning; a milling toolpath left in the job is mentioned
        let mut d = job(Side::Inside);
        d.ops.push(Op::new(OpKind::Pocket));
        let html = crate::cam::output::setup_sheet(&d);
        assert!(html.contains("no start hole is drawn") && html.contains("1 milling toolpath in the job is left out") && html.contains("the outside (a die)") && html.contains("none: drops free") && html.contains("upright"), "{html}");
        // a slit has no offsets to set
        let mut s = job(Side::On);
        s.ops[0].wire_passes = 3;
        assert!(!crate::cam::output::setup_sheet(&s).contains("Offsets to set"));
    }

    /// How far `p` is from the nearest of the cutting moves of a program.
    fn to_cut(p: [f64; 2], a: &crate::gcode::Analysis) -> f64 {
        a.segments
            .iter()
            .filter(|s| s.kind != MoveKind::Rapid)
            .map(|s| {
                let (u, v) = ([s.from[0], s.from[1]], [s.to[0], s.to[1]]);
                let d = [v[0] - u[0], v[1] - u[1]];
                let t = (((p[0] - u[0]) * d[0] + (p[1] - u[1]) * d[1]) / (d[0] * d[0] + d[1] * d[1]).max(1e-18)).clamp(0.0, 1.0);
                far(p, [u[0] + d[0] * t, u[1] + d[1] * t])
            })
            .fold(f64::MAX, f64::min)
    }

    #[test]
    fn a_no_core_cut_leaves_nothing_to_drop_out() {
        // a 12 x 8 opening with a start hole at its middle
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [12.0, 0.0], [12.0, 8.0], [0.0, 8.0]], closed: true });
        let mut j = Job { geometry: g, wire: Some(WireJob::default()), ..Default::default() };
        j.place();
        j.geometry.holes.push(crate::cam::Hole { at: [6.0, 4.0], diameter: 0.0, chain: None });
        j.ops = vec![Op { chains: vec![0], side: Side::Inside, wire_nocore: true, wire_tab: 3.0, name: "Wire cut".into(), ..Op::new(OpKind::Contour) }];
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        // rings first, with no offset; then the pass round the wall as ever; no stop, though a tab was asked for
        let rings = t.find("( NO-CORE: ").expect(t);
        let pass = t.find("( PASS 1 )").unwrap();
        assert!(rings < pass && t[rings..pass].contains("G40 G1 ") && !t[rings..pass].contains("G41"), "{t}");
        assert!(t[pass..].contains("G41 D1 G1 X6. Y0. F3.") && !t.contains("SECURE THE SLUG"), "{t}");
        assert_eq!((t.matches("M20").count(), t.matches("M21").count()), (1, 1));
        let a = checked(t);
        assert!(a.diagnostics.iter().all(|d| d.severity != crate::gcode::Severity::Warning));
        // the rings keep off the wall: half the wire, the gap and a little more
        let keep = 0.145 + 0.05;
        let poly = &j.geometry.chains[0].pts;
        let before_pass = t[..pass].lines().count();
        for s in a.segments.iter().filter(|s| s.kind != MoveKind::Rapid && s.line < before_pass) {
            for q in [s.from, s.to] {
                let q = [q[0], q[1]];
                assert!(inside(q, poly) && to_edge(q, poly) > keep - 0.03, "{q:?} {}", to_edge(q, poly));
            }
        }
        // and nowhere in the opening is further from a cut than half the slot's width: nothing is left standing
        let half_slot = 0.29 / 2.0;
        let mut worst: f64 = 0.0;
        for i in 0..=120 {
            for k in 0..=80 {
                let q = [i as f64 * 0.1, k as f64 * 0.1];
                worst = worst.max(to_cut(q, &a));
            }
        }
        assert!(worst <= half_slot + 0.02, "{worst}");
        // the length counted is all of it: far more than once round
        assert!(p.summary[0].unwrap().0 > 300.0, "{:?}", p.summary[0]);
        // rings further apart than the slot is wide are warned of
        j.ops[0].wire_step = 0.4;
        assert!(post(&j).notes.iter().any(|n| n.contains("slivers may be left")));
        // a punch, or a 4-axis cut, is cut the ordinary way whatever the box says
        j.ops[0].wire_step = 0.2;
        j.ops[0].side = Side::Outside;
        assert!(!post(&j).text.contains("NO-CORE") && post(&j).text.contains("SECURE THE SLUG"));
        // a dumb-bell: two rooms joined by a neck too narrow for the rings. Each room's rings cannot all be reached
        let mut d = Geometry::default();
        d.chains.push(Chain { pts: vec![[0.0, 0.0], [6.0, 0.0], [6.0, 2.8], [8.0, 2.8], [8.0, 0.0], [14.0, 0.0], [14.0, 6.0], [8.0, 6.0], [8.0, 3.2], [6.0, 3.2], [6.0, 6.0], [0.0, 6.0]], closed: true });
        let mut k = Job { geometry: d, wire: Some(WireJob::default()), ..Default::default() };
        k.place();
        k.geometry.holes.push(crate::cam::Hole { at: [3.0, 3.0], diameter: 0.0, chain: None });
        k.ops = vec![Op { chains: vec![0], side: Side::Inside, wire_nocore: true, ..Op::new(OpKind::Contour) }];
        let p = post(&k);
        assert!(p.notes.iter().any(|n| n.contains("could not be reached without crossing its wall")), "{:?}", p.notes);
        checked(&p.text);
    }

    #[test]
    fn sharp_corners_are_slowed_for_waited_at_or_looped() {
        // a punch: round a 40 x 20 rectangle anticlockwise from the middle of its bottom side, the scrap outside, on the right
        let mut j = job(Side::Outside);
        let plain = post(&j).text;
        // slowed: to half the feed for the last millimetre before each corner and the first after
        j.ops[0].wire_corner = Corner::Slow;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        let t = &p.text;
        assert!(t.contains("G42 D1 G1 X20. Y0. F3.\nG1 X39. Y0. F3.\nG1 X40. Y0. F1.5\nG1 X40. Y1. F1.5\nG1 X40. Y19. F3.\nG1 X40. Y20. F1.5\nG1 X39. Y20. F1.5\nG1 X1. Y20. F3.\n"), "{t}");
        // the last corner, then the full feed back to the start
        assert!(t.contains("G1 X0. Y0. F1.5\nG1 X1. Y0. F1.5\nG1 X20. Y0. F3.\nG40 G1 X20. Y-5."), "{t}");
        // the same outline is cut: the path is no longer or shorter
        let len = |text: &str| checked(text).segments.iter().filter(|s| s.kind != MoveKind::Rapid).map(|s| ((s.to[0] - s.from[0]).powi(2) + (s.to[1] - s.from[1]).powi(2)).sqrt()).sum::<f64>();
        assert!((len(t) - len(&plain)).abs() < 1e-6);
        // and it takes longer
        assert!(checked(t).stats.time > checked(&plain).stats.time);
        // waited at: a dwell at each of the four corners, the moves as they were
        j.ops[0].wire_corner = Corner::Dwell;
        let t = post(&j).text;
        assert_eq!(t.matches("G4 X0.5\n").count(), 4);
        assert!(t.contains("G1 X40. Y0. F3.\nG4 X0.5\nG1 X40. Y20. F3.\nG4 X0.5\n"), "{t}");
        assert!((len(&t) - len(&plain)).abs() < 1e-6);
        // looped: every corner of a punch turns away from the scrap, so each gets a loop outside it:
        // on 1 mm past the corner, across to 1 mm behind it on the new line, and back through it
        j.ops[0].wire_corner = Corner::Loop;
        let t = post(&j).text;
        assert!(t.contains("G1 X40. Y0. F3.\nG1 X41. Y0. F3.\nG1 X40. Y-1.\nG1 X40. Y0.\nG1 X40. Y20. F3.\nG1 X40. Y21. F3.\nG1 X41. Y20.\nG1 X40. Y20.\n"), "{t}");
        assert_eq!(t.matches("F1.5").count(), 0);
        // every point of every loop is outside the part
        let a = checked(&t);
        assert!(a.segments.iter().filter(|s| s.kind != MoveKind::Rapid).all(|s| !(s.to[0] > 1e-6 && s.to[0] < 40.0 - 1e-6 && s.to[1] > 1e-6 && s.to[1] < 20.0 - 1e-6)));
        // a die opening: the scrap is inside, every corner turns into it, so there is nowhere for a loop: slowed instead
        let mut d = job(Side::Inside);
        d.geometry.holes.push(crate::cam::Hole { at: [8.0, 6.0], diameter: 0.0, chain: None });
        d.ops[0].wire_corner = Corner::Loop;
        let t = post(&d).text;
        assert!(t.contains("G1 X39. Y0. F3.\nG1 X40. Y0. F1.5\nG1 X40. Y1. F1.5\n") && !t.contains("X41."), "{t}");
        // a skim running back the other way has its corners treated too, at its own feed
        d.ops[0].wire_passes = 2;
        d.ops[0].wire_corner = Corner::Slow;
        let t = post(&d).text;
        let second = &t[t.find("( PASS 2 )").unwrap()..];
        assert!(second.contains("G1 X1. Y0. F8.\nG1 X0. Y0. F4.\nG1 X0. Y1. F4.\n"), "{second}");
        // a circle is all curve: nothing counts as a corner, and its arcs are kept
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: (0..72).map(|k| (k as f64 * 5.0).to_radians()).map(|a| [30.0 + 10.0 * a.cos(), 30.0 + 10.0 * a.sin()]).collect(), closed: true });
        let mut c = Job { geometry: g, wire: Some(WireJob::default()), arcs: true, ..Default::default() };
        c.place();
        c.ops = vec![Op { chains: vec![0], side: Side::Outside, wire_corner: Corner::Slow, ..Op::new(OpKind::Contour) }];
        let with = post(&c).text;
        c.ops[0].wire_corner = Corner::Plain;
        assert_eq!(with, post(&c).text);
        // a 4-axis cut is left alone
        let mut f = pair(Side::Outside);
        let before = post(&f).text;
        f.ops[0].wire_corner = Corner::Loop;
        assert_eq!(post(&f).text, before);
    }

    #[test]
    fn corners_are_given_a_radius_or_relieved() {
        let square: Vec<[f64; 2]> = vec![[0.0, 0.0], [40.0, 0.0], [40.0, 20.0], [0.0, 20.0]];
        let op = |r_in: f64, r_out: f64, relief: f64| Op { wire_round_in: r_in, wire_round_out: r_out, wire_relief: relief, ..Op::new(OpKind::Contour) };
        // nothing asked: as it was
        assert_eq!(shape_corners(&square, true, &op(0.0, 0.0, 0.0)), (square.clone(), 0));
        // a die opening, round anticlockwise with the scrap inside, on the left: every corner is an inside corner of the part.
        // A 2 mm radius: each begins 2 mm before the corner and ends 2 mm after it, and stays inside the opening
        let (pts, missed) = shape_corners(&square, true, &op(2.0, 0.0, 0.0));
        assert_eq!(missed, 0);
        assert!(pts.iter().any(|p| far(*p, [38.0, 0.0]) < 1e-9) && pts.iter().any(|p| far(*p, [40.0, 2.0]) < 1e-9) && !pts.iter().any(|p| far(*p, [40.0, 0.0]) < 1e-9));
        assert!(pts.iter().all(|p| p[0] > -1e-9 && p[0] < 40.0 + 1e-9 && p[1] > -1e-9 && p[1] < 20.0 + 1e-9));
        // every point of a radius is 2 mm from its centre, and the opening has lost the four corners' worth of area
        assert!(pts.iter().filter(|p| p[0] > 38.0 + 1e-6 && p[1] < 2.0 - 1e-6).all(|p| (far(*p, [38.0, 2.0]) - 2.0).abs() < 1e-9));
        let area = Chain { pts: pts.clone(), closed: true }.area();
        assert!((area - (800.0 - (4.0 - std::f64::consts::PI) * 4.0)).abs() < 0.05, "{area}");
        // an outside radius does nothing here, since no corner of this part is an outside one
        assert_eq!(shape_corners(&square, true, &op(0.0, 2.0, 0.0)).0, square);
        // the same square as a punch, the scrap outside: now it is the outside radius that counts
        assert_eq!(shape_corners(&square, false, &op(2.0, 0.0, 0.0)).0, square);
        assert!((Chain { pts: shape_corners(&square, false, &op(0.0, 2.0, 0.0)).0, closed: true }.area() - (800.0 - (4.0 - std::f64::consts::PI) * 4.0)).abs() < 0.05);
        // relief: a round pocket about each corner, on the part's side of it. Three quarters of a 1 mm circle is added at each
        let (pts, missed) = shape_corners(&square, true, &op(0.0, 0.0, 1.0));
        assert_eq!(missed, 0);
        assert!(pts.iter().any(|p| far(*p, [39.0, 0.0]) < 1e-9) && pts.iter().any(|p| far(*p, [40.0, 1.0]) < 1e-9));
        // it reaches out past the corner into the part: to X41 and to Y-1
        let (right, low) = (pts.iter().map(|p| p[0]).fold(f64::MIN, f64::max), pts.iter().map(|p| p[1]).fold(f64::MAX, f64::min));
        assert!(right > 40.99 && right < 41.0 + 1e-9 && low < -0.99 && low > -1.0 - 1e-9, "{right} {low}");
        let area = Chain { pts, closed: true }.area();
        assert!((area - (800.0 + 4.0 * 0.75 * std::f64::consts::PI)).abs() < 0.05, "{area}");
        // too big for the sides next to the corner: left sharp, and counted
        assert_eq!(shape_corners(&square, true, &op(11.0, 0.0, 0.0)).1, 4);
        // in a program: arcs where the radii are, the offset checked against them
        let mut j = job(Side::Inside);
        j.arcs = true;
        j.geometry.holes.push(crate::cam::Hole { at: [20.0, 10.0], diameter: 0.0, chain: None });
        j.ops[0].wire_round_in = 2.0;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert!(p.text.contains("G1 X38. Y0. F3.\nG3 X40. Y2. I0. J2.\nG1 X40. Y18.\nG3 X38. Y20. I-2. J0.\n"), "{}", p.text);
        checked(&p.text);
        // a relief: in to 1 mm short of the corner, three quarters of a circle about it, and on up the next wall
        j.ops[0].wire_round_in = 0.0;
        j.ops[0].wire_relief = 1.0;
        let p = post(&j);
        assert!(p.notes.is_empty(), "{:?}", p.notes);
        assert!(p.text.contains("G1 X39. Y0. F3.\nG3 X40. Y1. I1. J0.\nG1 X40. Y19.\nG3 X39. Y20. I0. J1.\n"), "{}", p.text);
        checked(&p.text);
        // a radius no bigger than the wire's offset cannot be followed
        j.ops[0].wire_relief = 0.1;
        assert!(post(&j).notes.iter().any(|n| n.contains("relief of 0.100 mm is no bigger than the wire's offset of 0.145 mm")));
        j.ops[0].wire_relief = 0.0;
        j.ops[0].wire_round_in = 0.1;
        assert!(post(&j).notes.iter().any(|n| n.contains("inside corner radius of 0.100 mm is no bigger")));
        // one with no room is said
        j.ops[0].wire_round_in = 11.0;
        assert!(post(&j).notes.iter().any(|n| n.contains("4 corners had no room")), "{:?}", post(&j).notes);
        // a 4-axis cut is not reshaped
        let mut f = pair(Side::Outside);
        let before = post(&f).text;
        f.ops[0].wire_round_out = 2.0;
        assert_eq!(post(&f).text, before);
    }

    #[test]
    fn curves_are_arcs_and_an_open_line_is_cut_on_the_line() {
        let mut g = Geometry::default();
        g.chains.push(Chain { pts: (0..72).map(|k| (k as f64 * 5.0).to_radians()).map(|a| [30.0 + 10.0 * a.cos(), 30.0 + 10.0 * a.sin()]).collect(), closed: true });
        g.chains.push(Chain { pts: vec![[0.0, 0.0], [10.0, 0.0], [10.0, 8.0]], closed: false });
        let mut j = Job { geometry: g, wire: Some(WireJob::default()), arcs: true, ..Default::default() };
        j.place();
        j.ops = vec![Op { chains: vec![0], side: Side::Inside, ..Op::new(OpKind::Contour) }, Op { chains: vec![1], side: Side::On, wire_passes: 3, ..Op::new(OpKind::Contour) }];
        let p = post(&j);
        let t = &p.text;
        assert!(t.contains("G3 ") && t.matches("G3 ").count() <= 6, "{t}");
        // on the line: no offset, one pass whatever was asked, threaded in line with its start
        assert!(t.contains("G0 X-5. Y0.\nM20\n( PASS 1 )\nG40 G1 X0. Y0. F3.\nG1 X10. Y0. F3.\nG1 X10. Y8.\n"), "{t}");
        assert!(!t.contains("( PASS 2 )"), "{t}");
        checked(t);
        // two toolpaths that want different values under one offset number are told so
        j.ops[1].side = Side::Outside;
        assert!(post(&j).notes.iter().any(|n| n.contains("offset D1 would have to be")), "{:?}", post(&j).notes);
    }
}
