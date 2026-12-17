//! Whether the toolpaths of a job run in a sound order. Each toolpath may be
//! right in itself and the job still be wrong: a hole tapped before it is
//! drilled, a wall finished before it is roughed, a part cut free while work
//! on it is still to come. These are looked for every time the order changes.

use super::turn::TurnKind;
use super::{HoleCycle, Job, Op, OpKind, Side};
use crate::stock::ToolKind;

/// What is wrong with the order the job's toolpaths run in, a sentence for each thing found.
pub fn check(job: &Job) -> Vec<String> {
    match &job.turn {
        Some(t) => lathe(t),
        None if job.wire.is_some() || job.torch.is_some() => Vec::new(),
        None => mill(job),
    }
}

fn mill(job: &Job) -> Vec<String> {
    let mut out = Vec::new();
    // the toolpaths that cut, in the order they run, with their places in the list
    let cut: Vec<(usize, &Op)> = job.ops.iter().enumerate().filter(|(_, o)| o.enabled && !matches!(o.kind, OpKind::Probe | OpKind::ToolSet)).collect();
    let said = |k: usize, o: &Op| format!("{} ({})", o.name, k + 1);
    // ---- the top is faced before anything is cut down from it ----
    if let Some((k, face)) = cut.iter().skip(1).find(|(_, o)| o.kind == OpKind::Face) {
        if let Some((j, first)) = cut.iter().find(|(_, o)| o.kind != OpKind::Face) {
            if j < k {
                out.push(format!("{} runs after {}: face the top first, so that the depths of the other toolpaths are measured from a clean face", said(*k, face), said(*j, first)));
            }
        }
    }
    // ---- a 3D model is roughed before it is finished ----
    let finishing = |o: &Op| matches!(o.kind, OpKind::Surface | OpKind::Waterline | OpKind::Flats);
    if let Some((k, fin)) = cut.iter().find(|(_, o)| finishing(o)) {
        if let Some((j, rough)) = cut.iter().find(|(j, o)| o.kind == OpKind::Rough && j > k) {
            out.push(format!("{} runs before {}: rough the model first, or the finishing tool takes the full depth of stock", said(*k, fin), said(*j, rough)));
        }
    }
    // ---- a hole is drilled before it is tapped, reamed, bored or threaded ----
    let follows = |o: &Op| o.kind == OpKind::Drill && (matches!(o.tool_kind, ToolKind::Tap | ToolKind::ThreadMill | ToolKind::BoringBar) || matches!(o.cycle, HoleCycle::Ream | HoleCycle::Bore | HoleCycle::ThreadMill | HoleCycle::Counterbore));
    let drills = |o: &Op| o.kind == OpKind::Drill && !follows(o) && o.cycle != HoleCycle::Spot;
    let shares = |a: &Op, b: &Op| a.chains.is_empty() || b.chains.is_empty() || a.chains.iter().any(|c| b.chains.contains(c));
    for (k, after) in cut.iter().filter(|(_, o)| follows(o)) {
        if let Some((j, drill)) = cut.iter().find(|(j, o)| j > k && drills(o) && shares(after, o)) {
            out.push(format!("{} runs before {}: the hole must be drilled before it is {}", said(*k, after), said(*j, drill), match (after.tool_kind, after.cycle) {
                (ToolKind::Tap, _) => "tapped",
                (ToolKind::ThreadMill, _) | (_, HoleCycle::ThreadMill) => "threaded",
                (_, HoleCycle::Ream) => "reamed",
                (_, HoleCycle::Counterbore) => "counterbored",
                _ => "bored",
            }));
        }
    }
    // (a spot drill goes before the drill it is for)
    for (k, spot) in cut.iter().filter(|(_, o)| o.kind == OpKind::Drill && o.cycle == HoleCycle::Spot) {
        if let Some((j, drill)) = cut.iter().find(|(j, o)| j < k && drills(o) && shares(spot, o)) {
            out.push(format!("{} runs after {}: spot the hole before it is drilled, not after", said(*k, spot), said(*j, drill)));
        }
    }
    // ---- the part is not cut free while there is still work to do on it ----
    // (it is free once it is cut to the underside of the stock: how thick the stock is, with whatever is left
    // under the part, or only how thick a drawing is said to be when there is no stock yet)
    let through = job.stock_box.map_or(job.stock.thickness, |(lo, _)| job.top - lo[2]) - 1e-6;
    if let Some((k, free)) = cut.iter().find(|(_, o)| o.kind == OpKind::Contour && o.side == Side::Outside && o.tabs == 0 && o.depth >= through) {
        if let Some((j, next)) = cut.iter().find(|(j, _)| j > k) {
            out.push(format!("{} cuts the part free before {} runs: the part will be loose. Run it last, or give it tabs", said(*k, free), said(*j, next)));
        }
    }
    // ---- a tool is not put away and fetched again ----
    let mut runs: Vec<u32> = Vec::new();
    for (_, o) in &cut {
        if runs.last() != Some(&o.tool) {
            runs.push(o.tool);
        }
    }
    let mut told: Vec<u32> = Vec::new();
    for t in &runs {
        let times = runs.iter().filter(|r| *r == t).count();
        if times > 1 && !told.contains(t) {
            told.push(*t);
            out.push(format!("T{} is changed to {} times: toolpaths that use the same tool, run one after the other, save the tool changes", t, times));
        }
    }
    out
}

fn lathe(t: &super::turn::TurnJob) -> Vec<String> {
    use TurnKind::*;
    let mut out = Vec::new();
    let cut: Vec<(usize, &super::turn::TurnOp)> = t.ops.iter().enumerate().filter(|(_, o)| o.enabled && !o.kind.is_support()).collect();
    let said = |k: usize, o: &super::turn::TurnOp| format!("{} ({})", o.name, k + 1);
    let first = |kinds: &[TurnKind]| cut.iter().find(|(_, o)| kinds.contains(&o.kind)).copied();
    // (the front of the part and its back, worked on at the sub-spindle, are each in an order of their own: what is
    // roughed on the back after the front is finished is not out of order)
    let back: Vec<bool> = (0..t.ops.len()).map(|k| t.on_back(k)).collect();
    // ---- roughing before finishing. A part worked a stretch at a time, as a sliding headstock's is, has each
    // stretch roughed and finished before the next is begun: roughing that begins where the finishing before it
    // stopped (or a little back from there, to blend) is of metal that has not been finished ----
    for side in [false, true] {
        let fault = cut.iter().filter(|(k, o)| back[*k] == side && o.kind == Finish).find_map(|(k, fin)| {
            cut.iter().rev().find(|(j, o)| j > k && back[*j] == side && o.kind == Rough && !(fin.length > 0.0 && o.start >= fin.length - 1.0)).map(|(j, rough)| ((*k, *fin), (*j, *rough)))
        });
        if let Some(((k, a), (j, b))) = fault {
            out.push(format!("{} runs before {}: rough the profile first, or the finishing tool takes the full depth of stock", said(k, a), said(j, b)));
        }
    }
    // one thing run before another it should follow, on the same end of the part
    let mut before = |early: &[TurnKind], late: &[TurnKind], why: &str| {
        for side in [false, true] {
            let first = cut.iter().find(|(k, o)| back[*k] == side && early.contains(&o.kind)).copied();
            let last = cut.iter().rev().find(|(k, o)| back[*k] == side && late.contains(&o.kind)).copied();
            if let (Some((k, a)), Some((j, b))) = (first, last) {
                if k < j {
                    out.push(format!("{} runs before {}: {}", said(k, a), said(j, b), why));
                }
            }
        }
    };
    before(&[BoreFinish], &[BoreRough], "rough the bore first, or the finishing bar takes the full depth of stock");
    before(&[BoreRough, BoreFinish, ThreadIn, Tap, Ream, GrooveIn], &[Drill], "drill the hole first: there is nothing yet for the tool to go into");
    before(&[Drill], &[Centre], "centre the end before it is drilled, not after");
    before(&[Thread, Knurl], &[Rough, Finish], "turn the diameter first: a thread or a knurl is cut on a finished diameter");
    before(&[ThreadIn, Tap], &[BoreRough, BoreFinish], "bore the hole to size first: the thread is cut in a finished bore");
    before(&[Thread], &[Groove], "cut the relief groove first, for the threading tool to run out into");
    // ---- the end is faced first ----
    if let (Some((k, face)), Some((j, other))) = (first(&[Face]), cut.iter().find(|(_, o)| o.kind != Face && o.kind != BarFeed && o.kind != MainSpindle).copied()) {
        if j < k {
            out.push(format!("{} runs after {}: face the end first, so that lengths are measured from a clean face", said(k, face), said(j, other)));
        }
    }
    // ---- nothing is cut on the part after it is parted off (unless the sub-spindle has hold of it) ----
    if let Some((k, part)) = first(&[PartOff]) {
        let held = t.ops.iter().take(k).any(|o| o.enabled && o.kind == SubPickup);
        if let Some((j, after)) = cut.iter().find(|(j, o)| *j > k && !matches!(o.kind, SubPickup | SubReturn | MainSpindle | BarFeed)).copied() {
            if !held {
                out.push(format!("{} runs after {}: the part has been cut off the bar by then. Part off last", said(j, after), said(k, part)));
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cam::turn::{TurnJob, TurnOp};

    fn named(kind: OpKind, name: &str, tool: u32) -> Op {
        Op { name: name.into(), tool, ..Op::new(kind) }
    }

    #[test]
    fn a_mill_job_in_a_sound_order_has_nothing_said_of_it() {
        let mut j = Job::default();
        j.stock.thickness = 10.0;
        j.ops = vec![named(OpKind::Face, "Face", 1), named(OpKind::Pocket, "Pocket", 2), named(OpKind::Drill, "Drill", 3), Op { tabs: 0, depth: 10.0, ..named(OpKind::Contour, "Outside", 2) }];
        // (the one thing: T2 is fetched twice, which is a saving to be had, not a fault)
        let said = check(&j);
        assert!(said.len() == 1 && said[0].starts_with("T2 is changed to 2 times"), "{said:?}");
        j.ops.swap(1, 2);
        assert!(check(&j).is_empty(), "{:?}", check(&j));
    }

    /// Before 2026-12-16 a job from a 3D model was told that an outside contour cut the part free whenever it was
    /// deeper than the 10 mm a flat drawing is taken to be, however much stock was left under it.
    #[test]
    fn a_part_is_free_only_when_cut_to_the_underside_of_its_stock() {
        let free = |j: &Job| check(j).iter().any(|s| s.contains("cuts the part free"));
        let mut j = Job::default();
        j.stock.thickness = 10.0;
        j.top = 1.0;
        j.stock_box = Some(([-2.3, -2.3, -33.4], [27.7, 27.7, 1.0]));
        j.ops = vec![Op { depth: 26.9, ..named(OpKind::Contour, "Contour", 1) }, named(OpKind::Surface, "Surface", 2)];
        assert!(!free(&j), "{:?}", check(&j));
        j.ops[0].depth = 34.4;
        assert!(free(&j), "{:?}", check(&j));
        // (thinner than the 10 mm: free sooner)
        j.stock_box = Some(([-2.3, -2.3, -4.0], [27.7, 27.7, 1.0]));
        j.ops[0].depth = 5.0;
        assert!(free(&j), "{:?}", check(&j));
    }

    #[test]
    fn a_mill_job_out_of_order_is_told_of() {
        let has = |j: &Job, what: &str| check(j).iter().any(|s| s.contains(what));
        let mut j = Job::default();
        j.stock.thickness = 10.0;
        // faced after it is pocketed
        j.ops = vec![named(OpKind::Pocket, "Pocket", 1), named(OpKind::Face, "Face", 1)];
        assert!(has(&j, "Face (2) runs after Pocket (1): face the top first"), "{:?}", check(&j));
        // finished before it is roughed
        j.ops = vec![named(OpKind::Surface, "Finish", 2), named(OpKind::Rough, "Rough", 1)];
        assert!(has(&j, "Finish (1) runs before Rough (2): rough the model first"), "{:?}", check(&j));
        // tapped before it is drilled
        j.ops = vec![Op { tool_kind: ToolKind::Tap, ..named(OpKind::Drill, "Tap M6", 2) }, named(OpKind::Drill, "Drill 5", 1)];
        assert!(has(&j, "Tap M6 (1) runs before Drill 5 (2): the hole must be drilled before it is tapped"), "{:?}", check(&j));
        // (holes that are not the same holes do not come into it)
        j.ops[0].chains = vec![0];
        j.ops[1].chains = vec![1];
        assert!(!has(&j, "must be drilled"));
        // cut free with work still to come; tabs, or being last, make it sound
        j.ops = vec![Op { depth: 10.0, ..named(OpKind::Contour, "Outside", 1) }, named(OpKind::Pocket, "Pocket", 1)];
        assert!(has(&j, "Outside (1) cuts the part free before Pocket (2) runs"), "{:?}", check(&j));
        j.ops[0].tabs = 4;
        assert!(!has(&j, "cuts the part free"));
        j.ops[0].tabs = 0;
        j.ops.swap(0, 1);
        assert!(!has(&j, "cuts the part free"));
        // a toolpath left out of the program is left out of this
        j.ops = vec![named(OpKind::Pocket, "Pocket", 1), Op { enabled: false, ..named(OpKind::Face, "Face", 1) }];
        assert!(check(&j).is_empty());
    }

    #[test]
    fn a_lathe_job_out_of_order_is_told_of() {
        let job = |kinds: &[TurnKind]| {
            let mut j = Job::default();
            j.turn = Some(TurnJob { ops: kinds.iter().map(|k| TurnOp::new(*k)).collect(), ..Default::default() });
            j
        };
        use TurnKind::*;
        // the usual order: nothing to say
        assert!(check(&job(&[Face, Rough, Finish, Groove, Thread, Centre, Drill, BoreRough, BoreFinish, ThreadIn, PartOff])).is_empty(), "{:?}", check(&job(&[Face, Rough, Finish, Groove, Thread, Centre, Drill, BoreRough, BoreFinish, ThreadIn, PartOff])));
        let has = |kinds: &[TurnKind], what: &str| check(&job(kinds)).iter().any(|s| s.contains(what));
        assert!(has(&[Face, Finish, Rough], "rough the profile first"));
        // ---- a stretch at a time, as a sliding headstock works: each stretch is roughed and finished before the
        // next is begun, and that is in order. Roughing what has been finished is still told of ----
        let stretches = |lengths: [(f64, f64); 4]| {
            let mut j = job(&[Face, Rough, Finish, Rough, Finish, PartOff]);
            let t = j.turn.as_mut().unwrap();
            for (k, (start, length)) in lengths.into_iter().enumerate() {
                (t.ops[k + 1].start, t.ops[k + 1].length) = (start, length);
            }
            check(&j)
        };
        assert!(stretches([(0.0, 20.0), (0.0, 19.8), (19.5, 40.0), (19.8, 0.0)]).is_empty(), "{:?}", stretches([(0.0, 20.0), (0.0, 19.8), (19.5, 40.0), (19.8, 0.0)]));
        assert!(stretches([(0.0, 20.0), (0.0, 19.8), (10.0, 40.0), (19.8, 0.0)]).iter().any(|s| s.contains("Finish turn (3) runs before Rough turn (4)")));
        assert!(stretches([(0.0, 20.0), (0.0, 0.0), (19.5, 40.0), (19.8, 0.0)]).iter().any(|s| s.contains("rough the profile first")));
        // ---- the back of the part, at the sub-spindle, is in an order of its own: roughed there after the front
        // is finished, it is not out of order; finished there before it is roughed, it is ----
        assert!(check(&job(&[Face, Rough, Finish, SubPickup, PartOff, SubReturn, Face, Rough, Finish, MainSpindle])).is_empty(), "{:?}", check(&job(&[Face, Rough, Finish, SubPickup, PartOff, SubReturn, Face, Rough, Finish, MainSpindle])));
        assert!(has(&[Face, Rough, Finish, SubPickup, PartOff, SubReturn, Finish, Rough, MainSpindle], "Finish turn (7) runs before Rough turn (8)"));
        assert!(has(&[Rough, Face], "face the end first"));
        assert!(has(&[Face, BoreRough, Drill], "drill the hole first"));
        assert!(has(&[Face, Drill, Centre], "centre the end before it is drilled"));
        assert!(has(&[Face, Thread, Rough, Finish], "turn the diameter first"));
        assert!(has(&[Face, Rough, Finish, Thread, Groove], "cut the relief groove first"));
        assert!(has(&[Face, Rough, PartOff, Finish], "the part has been cut off the bar by then"));
        // (with the sub-spindle holding the part, work goes on after parting off)
        assert!(!has(&[Face, Rough, SubPickup, PartOff, Face], "cut off the bar"));
    }
}
