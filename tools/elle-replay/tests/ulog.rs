//! The ULog reader on damaged files.
//!
//!   cargo test -p elle-replay --target x86_64-unknown-linux-gnu --test ulog

use elle_replay::sim::{self, Config, Segment};
use elle_replay::ulog::ULog;

/// The SD writer's batch: what one failed write loses.
const BATCH: usize = 16 * 1024;

fn log() -> Vec<u8> {
    sim::fly(&Config::default(), &[Segment::Straight { secs: 20.0 }])
        .unwrap()
        .ulog
}

fn records(log: &ULog) -> usize {
    log.series.values().map(|s| s.records.len()).sum()
}

#[test]
fn a_lost_write_costs_only_its_own_stretch() {
    let whole = log();
    let clean = ULog::parse(&whole).unwrap();
    assert_eq!((clean.damaged, clean.truncated), (0, false));
    let samples = elle_replay::replay(&clean).unwrap().coverage.samples;
    // The definitions fit well inside the first batch.
    for k in 0..40 {
        let at = BATCH + k * 9_973;
        let mut data = whole.clone();
        data.drain(at..at + BATCH);
        let log = ULog::parse(&data).unwrap_or_else(|e| panic!("cut at {at}: {e}"));
        assert_eq!((log.damaged, log.truncated), (1, false), "cut at {at}");
        let replay = elle_replay::replay(&log).unwrap();
        let c = &replay.coverage;
        // 16 KB is ~0.6 s, and the replay resumes at the next context.
        assert!(samples - c.samples < 800, "cut at {at}: {c:?}");
        assert!(c.samples - c.synced <= 1000, "cut at {at}: {c:?}");
        let f = elle_replay::faithfulness(&log, &replay);
        assert!(f.ok(), "cut at {at}: {f:?}");
    }
}

#[test]
fn garbage_inside_a_file_is_skipped() {
    let whole = log();
    let n = records(&ULog::parse(&whole).unwrap());
    for fill in [0x00, 0x44, 0x46, 0xff] {
        let mut data = whole.clone();
        data[200_000..200_512].fill(fill);
        let log = ULog::parse(&data).unwrap();
        assert_eq!((log.damaged, log.truncated), (1, false), "{fill:#x}");
        // 512 B of records of 27 B and more, and the ones cut at the ends.
        assert!(n - records(&log) <= 25, "{fill:#x}");
    }
}

#[test]
fn a_power_cut_keeps_every_whole_record() {
    let whole = log();
    let n = records(&ULog::parse(&whole).unwrap());
    // The last record is an imu_raw batch or an attitude: cut inside it.
    for cut in 1..20 {
        let log = ULog::parse(&whole[..whole.len() - cut]).unwrap();
        assert_eq!((log.damaged, log.truncated), (0, true), "{cut} bytes");
        assert_eq!(records(&log), n - 1);
    }
}
