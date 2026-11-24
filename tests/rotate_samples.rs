//! Rotating whole sample programs must keep them valid and the same length.

use bicam::gcode::interp::Options;
use bicam::gcode::reference::Dialect;
use bicam::gcode::transform::rotate;
use bicam::gcode::{analyze, Severity};

const MILL: &str = include_str!("../samples/mill.nc");
const GRBL: &str = include_str!("../samples/grbl.nc");

fn opts(d: Dialect) -> Options {
    Options { dialect: d, rapid_rate: 5000.0 }
}

#[test]
fn mill_sample_rotates_in_xy_without_changing_the_cut() {
    let before = analyze(MILL, &opts(Dialect::Generic));
    // about the origin, so the implicit start point at X0 Y0 stays put and
    // the rapid distance is comparable too
    let r = rotate(MILL, (0, 1), 30.0, [0.0, 0.0], false).unwrap();
    let after = analyze(&r.text, &opts(Dialect::Generic));
    assert_eq!(after.count(Severity::Error), 0, "{:?}", after.diagnostics);
    assert_eq!(after.count(Severity::Warning), 0, "{:?}", after.diagnostics);
    assert!((before.stats.feed_len - after.stats.feed_len).abs() < 0.05);
    assert!((before.stats.rapid_len - after.stats.rapid_len).abs() < 0.05);
    // arcs survive as arcs, and Z is untouched
    assert_eq!(before.stats.arc_moves, after.stats.arc_moves);
    let (z0, z1) = (before.stats.bounds.unwrap(), after.stats.bounds.unwrap());
    assert!((z0.0[2] - z1.0[2]).abs() < 1e-6 && (z0.1[2] - z1.1[2]).abs() < 1e-6);
}

#[test]
fn mill_sample_cannot_tilt_because_of_its_drill_cycles() {
    let e = rotate(MILL, (0, 2), 90.0, [0.0, 0.0], false).err().unwrap();
    assert!(e.contains("drilling cycles"), "{e}");
}

#[test]
fn grbl_sample_tilts_into_xz_and_yz() {
    let before = analyze(GRBL, &opts(Dialect::Grbl));
    for axes in [(0, 2), (1, 2)] {
        let r = rotate(GRBL, axes, 90.0, [0.0, 0.0], false).unwrap();
        assert!(!r.notes.is_empty());
        let after = analyze(&r.text, &opts(Dialect::Grbl));
        assert_eq!(after.count(Severity::Error), 0, "{:?}", after.diagnostics);
        assert_eq!(after.stats.arc_moves, 0);
        // chords are a hair shorter than the arcs they replace
        assert!((before.stats.feed_len - after.stats.feed_len).abs() < 0.2);
        // a 90 degree turn swaps the extents of the two axes
        let (b, a) = (before.stats.bounds.unwrap(), after.stats.bounds.unwrap());
        let size = |v: ([f64; 3], [f64; 3]), i: usize| v.1[i] - v.0[i];
        assert!((size(b, axes.0) - size(a, axes.1)).abs() < 0.01);
        assert!((size(b, axes.1) - size(a, axes.0)).abs() < 0.01);
    }
}
