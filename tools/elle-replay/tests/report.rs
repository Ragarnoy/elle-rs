//! The report: what it says about the log it was given.
//!
//!   cargo test -p elle-replay --target x86_64-unknown-linux-gnu --test report

use elle_replay::rate::SampleRate;
use elle_replay::report::{self, Options, Report};
use elle_replay::sim::{self, Config, Segment};

fn analyse(ulog: &[u8], opts: &Options) -> Report {
    report::analyse("test", ulog, opts, None).unwrap().0
}

/// `elle_mag_axes_deg` as the simulator writes it (0), set to `deg`.
fn with_mag_axes(ulog: &[u8], deg: i32) -> Vec<u8> {
    let key = b"int32_t elle_mag_axes_deg";
    let at = ulog.windows(key.len()).position(|w| w == key).unwrap() + key.len();
    let mut out = ulog.to_vec();
    out[at..at + 4].copy_from_slice(&deg.to_le_bytes());
    out
}

#[test]
fn a_mag_what_if_names_the_mapping_it_ran() {
    let f = sim::fly(&Config::default(), &[Segment::Straight { secs: 2.0 }]).unwrap();
    let opts = |deg| Options {
        mag_axes_deg: Some(deg),
        ..Options::default()
    };
    // The option is relative: 90 aligns a log fed at 0°, and is wrong by
    // 180° from the chip on one already aligned.
    for (logged, turn, ran) in [
        (0, 90.0, 90.0),
        (90, 90.0, 180.0),
        (90, -90.0, 0.0),
        (270, 90.0, 0.0),
    ] {
        let r = analyse(&with_mag_axes(&f.ulog, logged), &opts(turn));
        let m = r.mag_axes.unwrap();
        assert_eq!((m.logged_deg, m.what_if_deg), (Some(logged), ran));
    }
    // A log from before the entry was fed at 0°.
    let mut old = f.ulog.clone();
    let at = old.windows(8).position(|w| w == b"elle_mag").unwrap();
    old[at] = b'x';
    let m = analyse(&old, &opts(90.0)).mag_axes.unwrap();
    assert_eq!((m.logged_deg, m.what_if_deg), (None, 90.0));
    assert!(analyse(&f.ulog, &Options::default()).mag_axes.is_none());
}

#[test]
fn reference_coverage_is_told_for_the_turns_alone() {
    // The reference runs 20 s from its anchor, so it misses most of a 60 s
    // turn, which the straight flight around it hides.
    // (The mag what-if scores with the fewest filters.)
    let opts = Options {
        mag_axes_deg: Some(90.0),
        ..Options::default()
    };
    let coverage = |turn_secs| {
        let profile = [
            Segment::Straight { secs: 30.0 },
            Segment::Turn {
                bank_deg: 30.0,
                secs: turn_secs,
            },
            Segment::Straight { secs: 5.0 },
        ];
        let f = sim::fly(&Config::default(), &profile).unwrap();
        let c = analyse(&f.ulog, &opts).comparison.unwrap();
        assert!(
            (c.turn_seconds - turn_secs).abs() < 1.0,
            "{}",
            c.turn_seconds
        );
        (c.reference_coverage_pct, c.turn_coverage_pct.unwrap())
    };
    let (all, turns) = coverage(60.0);
    assert!(all > 50.0, "{all:.0}% of all samples");
    assert!((30.0..36.0).contains(&turns), "{turns:.0}% of the turn");
    let (_, turns) = coverage(15.0);
    assert!(turns > 99.0, "{turns:.0}% of the turn");
    // No turn, no figure.
    let f = sim::fly(&Config::default(), &[Segment::Straight { secs: 5.0 }]).unwrap();
    let c = analyse(&f.ulog, &opts).comparison.unwrap();
    assert_eq!((c.turn_seconds, c.turn_coverage_pct), (0.0, None));
}

#[test]
fn the_sample_rate_is_told_and_times_follow_it() {
    let profile = [
        Segment::Straight { secs: 5.0 },
        Segment::Turn {
            bank_deg: 30.0,
            secs: 10.0,
        },
        Segment::Straight { secs: 5.0 },
    ];
    let opts = Options {
        compare: true,
        ..Options::default()
    };
    let mut roll = Vec::new();
    for rate in SampleRate::ALL {
        let cfg = Config {
            rate,
            ..Config::default()
        };
        let f = sim::fly(&cfg, &profile).unwrap();
        let r = report::analyse("test", &f.ulog, &opts, Some(&f.truth))
            .unwrap()
            .0;
        assert!(r.ok(), "{:?}", r.problems);
        assert!((r.coverage.seconds - 20.0).abs() < 0.02, "{:?}", r.coverage);
        let c = r.comparison.as_ref().unwrap();
        assert!((c.turn_seconds - 10.0).abs() < 1.0, "{}", c.turn_seconds);
        // The firmware's filter as a variant runs at the log's rate too.
        assert_eq!(c.vs_firmware[0].max_deg, [0.0; 3]);
        // The reference holds against the truth, so its step is right.
        let reference = c.reference_vs_truth.as_ref().unwrap();
        assert!(reference.roll_rms_deg < 0.2, "{reference:?}");
        roll.push(c.vs_truth.as_ref().unwrap()[0].roll_rms_deg);

        // As `elle mcp` reads it.
        let json: serde_json::Value =
            serde_json::from_str(&serde_json::to_string_pretty(&r).unwrap()).unwrap();
        let told = &json["sample_rate"];
        assert_eq!(told["hz"], rate.hz());
        assert_eq!(told["period_us"], rate.period_us());
        let measured = told["measured_period_us"].as_f64().unwrap();
        assert!((measured - rate.period_us() as f64).abs() < 1.0);
    }
    assert!((roll[0] - roll[1]).abs() < 0.2, "{roll:?}");
}
