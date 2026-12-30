//! The report: what it says about the log it was given.
//!
//!   cargo test -p elle-replay --target x86_64-unknown-linux-gnu --test report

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
