//! Run time with the machine's acceleration taken into account: every move
//! speeds up from, and slows down to, what the corners at its ends allow,
//! the way a control's look-ahead plans it. Without this a program is timed
//! as if every move were made at its full feed from end to end, which is
//! far too quick for work made of many short moves.

use super::interp::{MoveKind, Segment};
use super::Analysis;
use serde::{Deserialize, Serialize};

/// How a machine's axes move, as far as timing goes.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Motion {
    /// Time the program with acceleration.
    pub on: bool,
    /// Acceleration of the axes, mm/s².
    pub accel: f64,
    /// Rapid rate, mm/min.
    pub rapid: f64,
    /// How far the control lets the path round a corner off, mm: the bigger, the faster through corners.
    pub corner: f64,
}

impl Default for Motion {
    fn default() -> Self {
        Self { on: false, accel: 2000.0, rapid: 15000.0, corner: 0.02 }
    }
}

/// The time to cover `len` starting at speed `enter`, ending at `leave`, never
/// faster than `cruise`, at acceleration `a` (mm and seconds).
pub fn move_time(len: f64, enter: f64, leave: f64, cruise: f64, a: f64) -> f64 {
    if len <= 0.0 || cruise <= 0.0 {
        return 0.0;
    }
    // the fastest it gets: the cruise speed, or less on a move too short to reach it
    let peak = cruise.min(((2.0 * a * len + enter * enter + leave * leave) / 2.0).sqrt()).max(enter).max(leave);
    let ramps = (2.0 * peak * peak - enter * enter - leave * leave) / (2.0 * a);
    (peak - enter) / a + (peak - leave) / a + (len - ramps).max(0.0) / peak
}

/// Time every move again with acceleration, and return how long they take
/// together. Moves with no length (a pure turn of a rotary axis) keep the
/// time they had.
pub fn retime(segments: &mut [Segment], m: &Motion) -> f64 {
    let a = m.accel.max(1.0);
    let n = segments.len();
    // each move's length, direction and the speed it is asked to go at (mm/s)
    let mut len = vec![0.0f64; n];
    let mut dir = vec![[0.0f64; 3]; n];
    let mut cruise = vec![0.0f64; n];
    for (k, s) in segments.iter().enumerate() {
        let d = [s.to[0] - s.from[0], s.to[1] - s.from[1], s.to[2] - s.from[2]];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if l > 1e-9 && s.time > 1e-12 {
            len[k] = l;
            dir[k] = [d[0] / l, d[1] / l, d[2] / l];
            cruise[k] = if s.kind == MoveKind::Rapid { m.rapid.max(1.0) / 60.0 } else { l / s.time };
        }
    }
    // the speed at each join: join[k] is between move k-1 and move k
    let mut join = vec![0.0f64; n + 1];
    for k in 1..n {
        let (p, q) = (&segments[k - 1], &segments[k]);
        // a rapid ends in a stop, and so does anything either side of a tool change or a move that goes nowhere
        if len[k - 1] <= 0.0 || len[k] <= 0.0 || p.tool != q.tool || p.kind == MoveKind::Rapid || q.kind == MoveKind::Rapid {
            continue;
        }
        let cos = (dir[k - 1][0] * dir[k][0] + dir[k - 1][1] * dir[k][1] + dir[k - 1][2] * dir[k][2]).clamp(-1.0, 1.0);
        let both = cruise[k - 1].min(cruise[k]);
        join[k] = if cos > 0.999_999 {
            both
        } else if cos < -0.999_999 {
            0.0
        } else {
            // how fast the corner can be taken while cutting it by no more than the tolerance
            let half = ((1.0 + cos) / 2.0).sqrt().acos();
            let s = (std::f64::consts::FRAC_PI_2 - half).sin();
            both.min((a * m.corner.max(1e-4) * s / (1.0 - s).max(1e-9)).sqrt())
        };
    }
    // no faster into a join than the move after it can slow down from, or the move before can get up to
    for k in (0..n).rev() {
        if len[k] > 0.0 {
            join[k] = join[k].min((join[k + 1] * join[k + 1] + 2.0 * a * len[k]).sqrt());
        }
    }
    for k in 0..n {
        if len[k] > 0.0 {
            join[k + 1] = join[k + 1].min((join[k] * join[k] + 2.0 * a * len[k]).sqrt());
        }
    }
    let mut total = 0.0;
    for (k, s) in segments.iter_mut().enumerate() {
        if len[k] > 0.0 {
            s.time = move_time(len[k], join[k], join[k + 1], cruise[k], a);
        }
        total += s.time;
    }
    total
}

/// Time a whole analysed program again: its moves, the running clock kept
/// for each line, and the totals.
pub fn apply(a: &mut Analysis, m: &Motion) {
    if !m.on || a.segments.is_empty() {
        return;
    }
    let before: Vec<(usize, f64)> = a.segments.iter().map(|s| (s.line, s.time)).collect();
    let old: f64 = before.iter().map(|b| b.1).sum();
    let new = retime(&mut a.segments, m);
    a.stats.time = (a.stats.time + new - old).max(0.0);
    // each line's clock moves by what the moves up to it gained or lost
    let mut shift = vec![0.0f64; a.snapshots.len() + 1];
    for (s, (line, was)) in a.segments.iter().zip(&before) {
        let at = (*line).min(a.snapshots.len());
        shift[at] += s.time - was;
    }
    let mut so_far = 0.0;
    for (k, snap) in a.snapshots.iter_mut().enumerate() {
        so_far += shift[k];
        snap.time = (snap.time + so_far).max(0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::interp::Options;
    use crate::gcode::reference::Dialect;

    fn timed(src: &str, m: &Motion) -> (f64, f64) {
        let mut a = crate::gcode::analyze(src, &Options { dialect: Dialect::Fanuc, rapid_rate: 15000.0 });
        let plain = a.stats.time;
        apply(&mut a, m);
        (plain, a.stats.time)
    }

    #[test]
    fn one_move_takes_as_long_as_the_sums_say() {
        // 100 mm at 6000 mm/min (100 mm/s) with 1000 mm/s2: 0.1 s and 5 mm to get up to speed, the same to stop
        assert!((move_time(100.0, 0.0, 0.0, 100.0, 1000.0) - (0.1 + 0.1 + 0.9)).abs() < 1e-9);
        // too short to reach it: 2 mm peaks at sqrt(1000 * 2) mm/s
        let peak = (1000.0f64 * 2.0).sqrt();
        assert!((move_time(2.0, 0.0, 0.0, 100.0, 1000.0) - 2.0 * peak / 1000.0).abs() < 1e-9);
        // already at speed and staying there: just the distance over the speed
        assert!((move_time(50.0, 100.0, 100.0, 100.0, 1000.0) - 0.5).abs() < 1e-9);
        let m = Motion { on: true, accel: 1000.0, rapid: 15000.0, corner: 0.02 };
        let (plain, real) = timed("G21 G90\nG1 X100. F6000.\nM30\n", &m);
        assert!((plain - 1.0).abs() < 1e-6 && (real - 1.1).abs() < 1e-6, "{plain} {real}");
        // switched off, nothing changes
        let (plain, same) = timed("G21 G90\nG1 X100. F6000.\nM30\n", &Motion { on: false, ..m });
        assert_eq!(plain, same);
    }

    #[test]
    fn corners_and_short_moves_cost_time() {
        let m = Motion { on: true, accel: 1000.0, rapid: 15000.0, corner: 0.02 };
        // a straight line in one move or in a hundred: the same, since nothing slows it at the joins
        let whole = timed("G21 G90\nG1 X100. F6000.\nM30\n", &m).1;
        let pieces: String = (1..=100).map(|k| format!("G1 X{}. F6000.\n", k)).collect();
        let cut_up = timed(&format!("G21 G90\n{pieces}M30\n"), &m).1;
        assert!((whole - cut_up).abs() < 1e-6, "{whole} {cut_up}");
        // the same distance as a zigzag of square corners: nearly a stop at each one
        let zigzag: String = (1..=50).map(|k| format!("G1 X{}. F6000.\nG1 Y{}. F6000.\n", k, k)).collect();
        let (plain, real) = timed(&format!("G21 G90\n{zigzag}M30\n"), &m);
        assert!((plain - 1.0).abs() < 1e-6);
        // each 1 mm move from rest to rest takes 2 * sqrt(1/1000) s: 0.063 s, and a little less as the corners are rounded
        assert!(real > 5.0 && real < 100.0 * 2.0 * (1.0f64 / 1000.0).sqrt() + 1e-6, "{real}");
        // a looser corner tolerance is quicker, a livelier machine quicker still
        let loose = timed(&format!("G21 G90\n{zigzag}M30\n"), &Motion { corner: 0.2, ..m }).1;
        let lively = timed(&format!("G21 G90\n{zigzag}M30\n"), &Motion { accel: 5000.0, ..m }).1;
        assert!(loose < real && lively < real, "{loose} {lively} {real}");
        // a circle in many chords is slowed only by what its radius allows, far less than a stop at each
        let chords: String = (1..=360).map(|k| format!("G1 X{:.4} Y{:.4} F6000.\n", 20.0 * (k as f64).to_radians().cos(), 20.0 * (k as f64).to_radians().sin())).collect();
        let (plain, real) = timed(&format!("G21 G90\nG1 X20. Y0. F6000.\n{chords}M30\n"), &m);
        assert!(real > plain && real < plain * 2.5, "{plain} {real}");
    }

    #[test]
    fn rapids_use_the_machines_rate_and_stop_at_each_end() {
        let m = Motion { on: true, accel: 1000.0, rapid: 30000.0, corner: 0.02 };
        // 500 mm at 500 mm/s: half a second up, half a second down, 250 mm at speed
        let (_, real) = timed("G21 G90\nG0 X500.\nM30\n", &m);
        assert!((real - 1.5).abs() < 1e-6, "{real}");
        // the clock each line shows moves with it, and ends at the total
        let mut a = crate::gcode::analyze("G21 G90\nG0 X500.\nG1 X510. F600.\nG4 P2.\nM30\n", &Options { dialect: Dialect::Fanuc, rapid_rate: 15000.0 });
        apply(&mut a, &m);
        let moves: f64 = a.segments.iter().map(|s| s.time).sum();
        assert!(a.stats.dwell_time > 0.0 && (a.stats.time - moves - a.stats.dwell_time).abs() < 1e-6, "{} {}", a.stats.time, moves);
        assert!(a.snapshots.windows(2).all(|w| w[1].time >= w[0].time - 1e-9));
    }
}
