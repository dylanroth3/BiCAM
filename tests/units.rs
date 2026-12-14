//! A whole program rewritten in the other units, and read again, is the same work: the same reach, the
//! same length of cut, the same tools and much the same time.

use bicam::gcode::interp::Options;
use bicam::gcode::reference::Dialect;
use bicam::gcode::units::{convert, detect, Kind};
use bicam::gcode::{analyze_with, Analysis, Checks, Severity};

fn read(text: &str, lathe: bool) -> Analysis {
    analyze_with(text, &Options { dialect: if lathe { Dialect::Lathe } else { Dialect::Fanuc }, rapid_rate: 5000.0 }, Checks { sequence: true, practice: false })
}

const PROGRAMS: [(&str, &str, bool); 6] = [
    ("mill", include_str!("../samples/mill.nc"), false),
    ("mastercam", include_str!("../samples/mastercam.nc"), false),
    ("recreate_example", include_str!("../samples/recreate_example.nc"), false),
    ("two_offsets", include_str!("../samples/two_offsets.nc"), false),
    ("lathe", include_str!("../samples/lathe.nc"), true),
    ("lathe_wrong_order", include_str!("../samples/lathe_wrong_order.nc"), true),
];

#[test]
fn a_program_in_the_other_units_is_the_same_work() {
    for (name, text, lathe) in PROGRAMS {
        let kind = if lathe { Kind::Lathe } else { Kind::Mill };
        let said = detect(text, kind);
        let metric = said.stated.unwrap_or_else(|| panic!("{name} does not say its units")).0;
        assert!(!said.doubtful(), "{name}: {}", said.says());
        let before = read(text, lathe);
        assert_eq!(before.stats.metric, metric, "{name}");
        let other = convert(text, !metric, kind);
        let after = read(&other.text, lathe);
        // it says the other units now, and still looks like what it says
        let now = detect(&other.text, kind);
        assert_eq!(now.stated.map(|s| s.0), Some(!metric), "{name}");
        assert!(!now.doubtful(), "{name}: {}", now.says());
        assert_eq!(after.stats.metric, !metric, "{name}");
        // the same number of lines, and nothing new for the checker to object to
        assert_eq!(other.text.lines().count(), text.lines().count(), "{name}");
        assert_eq!(after.count(Severity::Error), before.count(Severity::Error), "{name}: {:?}", after.diagnostics.iter().filter(|d| d.severity == Severity::Error).map(|d| (d.line + 1, d.message.clone())).collect::<Vec<_>>());
        // the same reach, to within what the last place written can say
        let (b, a) = (before.stats.bounds.expect("moves"), after.stats.bounds.expect("moves"));
        for k in 0..3 {
            assert!((b.0[k] - a.0[k]).abs() < 0.02 && (b.1[k] - a.1[k]).abs() < 0.02, "{name}: reach {:?} became {:?}", b, a);
        }
        // the same length of cut and of rapid travel, the same tools, the same time
        let near = |x: f64, y: f64, part: f64| (x - y).abs() <= part * x.abs().max(y.abs()) + 0.05;
        assert!(near(before.stats.feed_len, after.stats.feed_len, 0.002), "{name}: cut {} became {}", before.stats.feed_len, after.stats.feed_len);
        assert!(near(before.stats.rapid_len, after.stats.rapid_len, 0.002), "{name}: rapids {} became {}", before.stats.rapid_len, after.stats.rapid_len);
        assert_eq!(before.stats.tools, after.stats.tools, "{name}");
        assert_eq!((before.stats.feed_moves, before.stats.arc_moves, before.stats.rapid_moves), (after.stats.feed_moves, after.stats.arc_moves, after.stats.rapid_moves), "{name}");
        assert!(near(before.stats.time, after.stats.time, 0.02), "{name}: {} s became {} s", before.stats.time, after.stats.time);
        // and back again it is the same work still
        let back = convert(&other.text, metric, kind);
        let again = read(&back.text, lathe);
        let c = again.stats.bounds.expect("moves");
        for k in 0..3 {
            assert!((b.0[k] - c.0[k]).abs() < 0.02 && (b.1[k] - c.1[k]).abs() < 0.02, "{name}: reach {:?} came back as {:?}", b, c);
        }
        assert!(near(before.stats.feed_len, again.stats.feed_len, 0.002), "{name}");
    }
}

#[test]
fn a_program_with_its_units_code_taken_out_is_still_told() {
    // each sample with its G20 or G21 removed: what its numbers look like is what it was
    for (name, text, lathe) in PROGRAMS {
        let kind = if lathe { Kind::Lathe } else { Kind::Mill };
        let metric = detect(text, kind).stated.expect("units").0;
        let bare = text.replace(if metric { "G21 " } else { "G20 " }, "").replace(if metric { "G21" } else { "G20" }, "");
        let said = detect(&bare, kind);
        assert_eq!(said.stated, None, "{name}");
        match &said.guess {
            Some(g) => assert_eq!(g.metric, metric, "{name}: {}", said.says()),
            None => panic!("{name}: nothing was told from its numbers"),
        }
    }
}
