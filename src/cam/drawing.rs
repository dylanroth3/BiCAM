//! Whether the toolpaths of a mill job cut what is drawn. A toolpath may be
//! sound in itself, run into nothing and still make the wrong part: a contour
//! round the outside of a pocket cuts away the metal round the pocket, and a
//! drill of another size makes a hole of another size. With a flat drawing
//! there is no model to find this against, so it is told from the outlines.
//!
//! Neither is always a fault (a boss is cut round its outside, a hole may be
//! drilled small to be tapped), so the job's other toolpaths are looked at
//! first, and what is said leaves room for it.

use super::{auto_chains, num, Chain, Geometry, HoleCycle, Job, Op, OpKind, Side};
use crate::stock::ToolKind;

/// A drill this much off the size of the circle is taken to be meant for it (8 mm for 5/16 inch), mm.
const NEAR: f64 = 0.1;

/// What does not agree with the drawing: which toolpath, by its place in the list, and a sentence about it.
pub fn check(job: &Job) -> Vec<(usize, String)> {
    if job.turn.is_some() || job.wire.is_some() || job.torch.is_some() {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (k, op) in job.ops.iter().enumerate().filter(|(_, o)| o.enabled) {
        let said = match op.kind {
            // (with a 3D model, what a toolpath cuts into is found from the model itself when the job is posted)
            OpKind::Contour if op.side == Side::Outside && job.geometry.model.is_none() => round_a_hollow(job, op),
            OpKind::Drill => wrong_size(job, k, op),
            _ => None,
        };
        out.extend(said.map(|s| (k, format!("{} ({}) {}", op.name, k + 1, s))));
    }
    out
}

/// One tool number given to toolpaths set for different tools: a sentence for each such number. The machine has
/// one tool in T1, and the program one line for it, so a toolpath made for another size is cut with the wrong
/// tool and nothing in the program shows it.
pub fn shared_numbers(job: &Job) -> Vec<String> {
    if job.turn.is_some() || job.wire.is_some() || job.torch.is_some() {
        return Vec::new();
    }
    // (number, then each different tool under it with the toolpaths set for it)
    let mut numbers: Vec<(u32, Vec<(&Op, Vec<String>)>)> = Vec::new();
    for (k, op) in job.ops.iter().enumerate().filter(|(_, o)| o.enabled && !matches!(o.kind, OpKind::Probe | OpKind::ToolSet)) {
        let said = format!("{} ({})", op.name, k + 1);
        let at = numbers.iter().position(|n| n.0 == op.tool).unwrap_or_else(|| {
            numbers.push((op.tool, Vec::new()));
            numbers.len() - 1
        });
        let tools = &mut numbers[at].1;
        match tools.iter_mut().find(|(t, _)| (t.diameter - op.diameter).abs() < 0.005 && t.tool_kind == op.tool_kind) {
            Some((_, by)) => by.push(said),
            None => tools.push((op, vec![said])),
        }
    }
    numbers.retain(|n| n.1.len() > 1);
    numbers
        .iter()
        .map(|(t, tools)| {
            let each: Vec<String> = tools.iter().map(|(o, by)| format!("{} mm ({}) in {}", size(o.diameter), o.tool_name, by.join(", "))).collect();
            format!("T{} is {} different tools: {}. The machine has one tool in T{}, and would cut all of these with it. Give each tool a number of its own, or choose the same tool in each", t, tools.len(), each.join("; "), t)
        })
        .collect()
}

/// The outlines a toolpath works on: those picked for it, or the ones it takes by itself.
fn works_on(op: &Op, g: &Geometry) -> Vec<usize> {
    if op.chains.is_empty() { auto_chains(op, g) } else { op.chains.clone() }
}

fn area(c: &Chain) -> f64 {
    c.area().abs()
}

/// Does outline `a` lie wholly inside outline `b`?
fn lies_in(g: &Geometry, a: usize, b: usize) -> bool {
    let (Some(x), Some(y)) = (g.chains.get(a), g.chains.get(b)) else { return false };
    a != b && x.closed && y.closed && !x.pts.is_empty() && area(y) > area(x) && x.pts.iter().all(|p| super::wire::inside(*p, &y.pts))
}

/// Every toolpath that is in the program, of this setup and of the job's others.
fn all_ops(job: &Job) -> impl Iterator<Item = (Option<usize>, &Op)> {
    let here = job.ops.iter().enumerate().map(|(k, o)| (Some(k), o));
    let others = job.setups.iter().enumerate().filter(|(s, _)| *s != job.active).flat_map(|(_, s)| s.ops.iter().map(|o| (None, o)));
    here.chain(others).filter(|(_, o)| o.enabled)
}

fn size(v: f64) -> String {
    num((v * 100.0).round() / 100.0).trim_end_matches('.').to_string()
}

/// A contour round the outside of an outline that has the part's metal round it.
fn round_a_hollow(job: &Job, op: &Op) -> Option<String> {
    let g = &job.geometry;
    let hollow = works_on(op, g).into_iter().find(|&c| {
        // (inside one outline it is a pocket or a window; inside two it is an island standing in one)
        let round = (0..g.chains.len()).filter(|&j| lies_in(g, c, j)).count();
        // (and a pocket cleared round it makes a boss of it, whatever it was drawn inside)
        let boss = || all_ops(job).any(|(_, o)| {
            o.kind == OpKind::Pocket && {
                let picked = works_on(o, g);
                picked.contains(&c) && picked.iter().filter(|&&j| lies_in(g, c, j)).count() % 2 == 1
            }
        });
        round % 2 == 1 && !boss()
    })?;
    let (lo, hi) = g.chains[hollow].bounds()?;
    Some(format!(
        "cuts round the outside of an outline that lies inside the part ({} x {} mm), into the metal round it. For a pocket or a window set Side to Inside; for the edge of the part press Automatic under Geometry. If it is a boss left standing, it is right as it is",
        size(hi[0] - lo[0]),
        size(hi[1] - lo[1])
    ))
}

/// Does this toolpath bring a hole to its size after a drill: tapped, reamed, bored, threaded or milled?
fn finishes(o: &Op, hole: usize, g: &Geometry) -> bool {
    let Some(h) = g.holes.get(hole) else { return false };
    if !h.chain.is_some_and(|c| works_on(o, g).contains(&c)) {
        return false;
    }
    match o.kind {
        OpKind::Pocket => true,
        OpKind::Contour => o.side == Side::Inside,
        OpKind::Drill => {
            (o.diameter - h.diameter).abs() <= NEAR
                || matches!(o.cycle, HoleCycle::Ream | HoleCycle::Bore | HoleCycle::CircleMill | HoleCycle::ThreadMill)
                || matches!(o.tool_kind, ToolKind::Tap | ToolKind::FormTap | ToolKind::ThreadMill | ToolKind::Reamer | ToolKind::BoringBar | ToolKind::FineBore)
        }
        _ => false,
    }
}

/// A drill that is not the size its holes are drawn, with nothing after it to bring them to size.
fn wrong_size(job: &Job, k: usize, op: &Op) -> Option<String> {
    // (a spot drill, a countersink, a tap and the rest are not meant to be the size of the circle)
    if op.cycle != HoleCycle::Auto || !matches!(op.tool_kind, ToolKind::Drill | ToolKind::InsertDrill) {
        return None;
    }
    let name = op.tool_name.to_lowercase();
    if ["spot", "cent", "sink", "csk", "chamfer"].iter().any(|w| name.contains(w)) {
        return None;
    }
    let g = &job.geometry;
    let chains = works_on(op, g);
    let drilled: Vec<usize> = (0..g.holes.len()).filter(|&h| g.holes[h].diameter > 0.01 && g.holes[h].chain.is_some_and(|c| chains.contains(&c))).collect();
    // the sizes that do not agree, and how many holes are of each
    let mut off: Vec<(f64, usize)> = Vec::new();
    for &h in &drilled {
        let (at, drawn) = (g.holes[h].at, g.holes[h].diameter);
        // (a hole with a counterbore is two circles about one middle: the drill need only be the size of one)
        let fits = drilled.iter().any(|&o| (g.holes[o].at[0] - at[0]).hypot(g.holes[o].at[1] - at[1]) < 0.05 && (g.holes[o].diameter - op.diameter).abs() <= NEAR);
        // (too big cannot be put right by what comes after; too small can)
        let finished = op.diameter < drawn && all_ops(job).any(|(j, o)| j != Some(k) && finishes(o, h, g));
        if fits || finished {
            continue;
        }
        match off.iter_mut().find(|(d, _)| (d - drawn).abs() < 0.005) {
            Some((_, n)) => *n += 1,
            None => off.push((drawn, 1)),
        }
    }
    off.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (smallest, largest) = (off.first()?.0, off.last()?.0);
    let holes: Vec<String> = off.iter().map(|(d, n)| format!("{} hole{} drawn {} mm", n, if *n == 1 { "" } else { "s" }, size(*d))).collect();
    let advice = if smallest < op.diameter {
        "They would come out too big: choose a smaller drill"
    } else if (largest - smallest).abs() < 0.005 {
        "Choose a drill of that size, unless the holes are to be tapped, reamed or opened out afterwards"
    } else {
        "Give each size a drill of its own, unless the holes are to be tapped, reamed or opened out afterwards"
    };
    Some(format!("is {} mm and makes {}. {}", size(op.diameter), holes.join(" and "), advice))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A plate 100 x 60 with a pocket 44 x 24 in it and four 6 mm holes: the outlines' numbers are 0, 1 and 2 to 5.
    fn plate() -> Job {
        let mut j = Job::default();
        j.geometry.add_rect([0.0, 0.0], [100.0, 60.0], 8.0);
        j.geometry.add_rect([28.0, 18.0], [44.0, 24.0], 5.0);
        for at in [[12.0, 12.0], [88.0, 12.0], [88.0, 48.0], [12.0, 48.0]] {
            j.geometry.add_circle(at, 6.0);
        }
        j
    }

    fn op(kind: OpKind, name: &str) -> Op {
        Op { name: name.into(), ..Op::new(kind) }
    }

    fn drill(diameter: f64) -> Op {
        Op { diameter, tool_kind: ToolKind::Drill, tool_name: format!("{diameter} mm drill"), ..op(OpKind::Drill, "Drill") }
    }

    #[test]
    fn a_contour_round_the_outside_of_a_pocket_is_told_of() {
        let mut j = plate();
        j.ops = vec![Op { chains: vec![1], ..op(OpKind::Contour, "Contour") }, op(OpKind::Pocket, "Pocket")];
        let said = check(&j);
        assert!(said.len() == 1 && said[0].0 == 0 && said[0].1.starts_with("Contour (1) cuts round the outside of an outline that lies inside the part (44 x 24 mm)"), "{said:?}");
        // the edge of the part, which is also what it takes by itself; the inside of the pocket; and left out
        for sound in [Op { chains: vec![0], ..op(OpKind::Contour, "C") }, op(OpKind::Contour, "C"), Op { chains: vec![1], side: Side::Inside, ..op(OpKind::Contour, "C") }, Op { chains: vec![1], enabled: false, ..op(OpKind::Contour, "C") }] {
            j.ops[0] = sound;
            assert!(check(&j).is_empty(), "{:?}", check(&j));
        }
        // among others picked with it, it is still found
        j.ops[0] = Op { chains: vec![0, 1], ..op(OpKind::Contour, "Both") };
        assert_eq!(check(&j).len(), 1);
    }

    #[test]
    fn a_boss_may_be_cut_round_its_outside() {
        let mut j = plate();
        // an island drawn in the pocket
        let island = j.geometry.add_rect([40.0, 25.0], [10.0, 10.0], 0.0);
        j.ops = vec![Op { chains: vec![island], ..op(OpKind::Contour, "Island") }];
        assert!(check(&j).is_empty(), "{:?}", check(&j));
        // an outline inside the part, the metal between the two cleared by a pocket
        j.ops = vec![Op { chains: vec![0, 1], ..op(OpKind::Pocket, "Round it") }, Op { chains: vec![1], ..op(OpKind::Contour, "Boss") }];
        assert!(check(&j).is_empty(), "{:?}", check(&j));
    }

    #[test]
    fn a_drill_of_another_size_than_its_holes_is_told_of() {
        let mut j = plate();
        j.ops = vec![drill(5.0)];
        let said = check(&j);
        assert!(said.len() == 1 && said[0].1.starts_with("Drill (1) is 5 mm and makes 4 holes drawn 6 mm. Choose a drill of that size"), "{said:?}");
        j.ops = vec![drill(6.0)];
        assert!(check(&j).is_empty());
        j.ops = vec![drill(8.0)];
        assert!(check(&j)[0].1.contains("too big"), "{:?}", check(&j));
        // two sizes of hole and one drill
        j.geometry.add_circle([50.0, 8.0], 10.0);
        j.ops = vec![drill(6.0)];
        assert!(check(&j)[0].1.contains("makes 1 hole drawn 10 mm."), "{:?}", check(&j));
        j.ops = vec![drill(5.0)];
        assert!(check(&j)[0].1.contains("4 holes drawn 6 mm and 1 hole drawn 10 mm. Give each size"), "{:?}", check(&j));
    }

    #[test]
    fn a_hole_drilled_small_to_be_finished_is_let_be() {
        let after = [
            Op { tool_kind: ToolKind::Tap, diameter: 6.0, ..drill(6.0) },
            Op { cycle: HoleCycle::Ream, ..drill(6.0) },
            Op { cycle: HoleCycle::CircleMill, tool_kind: ToolKind::Flat, ..drill(4.0) },
            Op { chains: vec![2, 3, 4, 5], ..op(OpKind::Pocket, "Open out") },
        ];
        for next in after {
            let mut j = plate();
            j.ops = vec![drill(5.0), next];
            assert!(check(&j).is_empty(), "{:?}", check(&j));
            // (but not where that toolpath is left out of the program)
            j.ops[1].enabled = false;
            assert_eq!(check(&j).len(), 1);
        }
        // a spot drill and a countersink are not the size of the hole
        let mut j = plate();
        j.ops = vec![Op { cycle: HoleCycle::Spot, ..drill(10.0) }, Op { tool_name: "90 degree countersink".into(), ..drill(12.0) }, Op { tool_kind: ToolKind::SpotDrill, ..drill(10.0) }, drill(6.0)];
        assert!(check(&j).is_empty(), "{:?}", check(&j));
        // a hole with a counterbore, drawn as two circles
        let mut j = Job::default();
        j.geometry.add_rect([0.0, 0.0], [50.0, 50.0], 0.0);
        j.geometry.add_circle([25.0, 25.0], 6.6);
        j.geometry.add_circle([25.0, 25.0], 11.0);
        j.ops = vec![drill(6.6)];
        assert!(check(&j).is_empty(), "{:?}", check(&j));
    }

    #[test]
    fn one_number_for_two_tools_is_told_of() {
        let mut j = plate();
        let mill = |diameter: f64, tool: u32, kind: OpKind, name: &str| Op { diameter, tool, tool_name: format!("{diameter} mm end mill"), ..op(kind, name) };
        j.ops = vec![mill(8.0, 1, OpKind::Contour, "Contour"), mill(6.0, 1, OpKind::Pocket, "Pocket"), mill(6.0, 1, OpKind::Face, "Face")];
        let said = shared_numbers(&j);
        assert!(said.len() == 1 && said[0].starts_with("T1 is 2 different tools: 8 mm (8 mm end mill) in Contour (1); 6 mm (6 mm end mill) in Pocket (2), Face (3)."), "{said:?}");
        // a number of its own, the same tool in each, or the odd one left out of the program
        for sound in [mill(8.0, 2, OpKind::Contour, "C"), mill(6.0, 1, OpKind::Contour, "C"), Op { enabled: false, ..mill(8.0, 1, OpKind::Contour, "C") }] {
            j.ops[0] = sound;
            assert!(shared_numbers(&j).is_empty(), "{:?}", shared_numbers(&j));
        }
        // a drill and an end mill of one size are two tools
        j.ops = vec![mill(6.0, 1, OpKind::Contour, "Contour"), drill(6.0)];
        assert_eq!(shared_numbers(&j).len(), 1);
    }

    #[test]
    fn a_lathe_or_a_torch_is_not_looked_at() {
        let mut j = plate();
        j.ops = vec![Op { chains: vec![1], ..op(OpKind::Contour, "Cut") }, drill(5.0)];
        j.torch = Some(Default::default());
        assert!(check(&j).is_empty() && shared_numbers(&j).is_empty());
    }
}
