//! End to end on a synthetic log: fly the firmware path (fuse, then record),
//! write it with the firmware's own ULog encoder, read it back with the replay
//! tool's reader, replay it, and check the faithfulness verdict.
//!
//!   cargo test -p elle-replay --target x86_64-unknown-linux-gnu

use elle_control::attitude::{AhrsTurnComp, AttitudePipeline};
use elle_control::imu_raw::{ACCEL_SCALE, Before, GYRO_SCALE, Record, Recorder, decode, encode};
use elle_replay::rate::{self, SampleRate};
use elle_replay::ulog::ULog;
use elle_ulog::{AttitudeMessage, ImuRawCtxMessage, ImuRawMagMessage, ImuRawMessage, ULogWriter};
use embassy_time::Instant;
use nalgebra::{UnitQuaternion, Vector3};

const SAMPLES: u32 = 6000;
/// Batches starting in here are lost (a full queue, say).
const GAP: std::ops::Range<u32> = 2210..3090;
/// The control loop logs the newest attitude every 5 ms, ~2 ms after it was sampled.
const LOG_EVERY_US: u64 = 5_000;
const LOG_DELAY_US: u64 = 2_000;
/// Reading and fusing one sample of a FIFO backlog.
const READ_US: u64 = 80;

/// A deterministic IMU stream as the driver produces it (integers × scale).
fn imu(i: u32) -> ((f32, f32, f32), (f32, f32, f32)) {
    let t = i as f32 * 1e-3;
    let g = |x: f32| decode(encode(x, GYRO_SCALE), GYRO_SCALE);
    let a = |x: f32| decode(encode(x, ACCEL_SCALE), ACCEL_SCALE);
    (
        (
            g(0.5 * (1.7 * t).sin()),
            g(0.3 * (0.9 * t).cos()),
            g(0.2 * (0.4 * t).sin()),
        ),
        (
            a(1.5 * (0.6 * t).sin()),
            a(0.8 * (1.1 * t).cos()),
            a(9.81 + 0.3 * (3.0 * t).sin()),
        ),
    )
}

struct Flown {
    ulog: Vec<u8>,
    /// Indices of the samples whose attitude was logged.
    logged: Vec<u32>,
}

/// What a test changes about the synthetic flight.
struct Opts {
    corrupt_one: bool,
    /// The mag in the sensor frame at each sample.
    mag: fn(u32) -> Option<Vector3<f32>>,
    /// Records that never reach the file (a full queue).
    lost: fn(&Record) -> bool,
    /// Core 1 stalls from this sample on, for this many: they wait in the FIFO
    /// and are read back to back in one wake.
    backlog: std::ops::Range<u32>,
    /// What the MCU's clock sees between two samples, if not the nominal period.
    clock_period_us: Option<u64>,
    /// The heading is set to the mag's at this sample, as when a lost mag comes back.
    align: Option<u32>,
}

impl Default for Opts {
    fn default() -> Self {
        Self {
            corrupt_one: false,
            // The mag drops out during the gap and comes back after it.
            mag: |i| (!(2500..3500).contains(&i)).then(|| Vector3::new(0.2, 0.05, -0.4)),
            lost: |r| matches!(r, Record::Batch(b) if GAP.contains(&b.first_index)),
            backlog: 0..0,
            clock_period_us: None,
            align: None,
        }
    }
}

fn fly(corrupt_one: bool) -> Flown {
    fly_with(&Opts {
        corrupt_one,
        ..Opts::default()
    })
}

/// On rev A, at 1000 Hz.
fn fly_with(opts: &Opts) -> Flown {
    fly_at(1000, opts)
}

/// By a firmware that samples every `period_us`.
fn fly_at(period_us: u64, opts: &Opts) -> Flown {
    let clock_us = opts.clock_period_us.unwrap_or(period_us);
    let mut w = ULogWriter::new();
    let mut out = Vec::new();
    let mut flush = |w: &mut ULogWriter| {
        out.extend_from_slice(w.buffer());
        w.clear_buffer();
    };
    w.initialize(Instant::from_micros(0)).unwrap();
    w.write_definitions("ELLE-RS", "test", "0", "test", 0)
        .unwrap();
    let att_id = w.add_subscription(AttitudeMessage::NAME).unwrap();
    let raw_id = w.add_subscription(ImuRawMessage::NAME).unwrap();
    let mag_id = w.add_subscription(ImuRawMagMessage::NAME).unwrap();
    let ctx_id = w.add_subscription(ImuRawCtxMessage::NAME).unwrap();
    flush(&mut w);

    let mut p = AttitudePipeline::with_period(AhrsTurnComp::Off, None, period_us);
    let mut rec = Recorder::new();
    let mut logged = Vec::new();
    let mut read_us = 0;
    for i in 0..SAMPLES {
        if i == 700 {
            p.gyro_bias = Vector3::new(0.002, -0.001, 0.0005);
        }
        if i == 1500 {
            p.mount = UnitQuaternion::from_euler_angles(0.02, -0.01, 0.0);
        }
        let mag = (opts.mag)(i).map(|m| p.mag_to_airframe(m));
        if opts.align == Some(i) {
            assert!(p.align_heading(&mag.unwrap()));
            rec.force_context();
        }
        let (g, a) = imu(i);
        let before = Before::of(&p);
        let att = p.fuse(
            p.debias(Vector3::new(g.0, g.1, g.2)),
            Vector3::new(a.0, a.1, a.2),
            mag.as_ref(),
        );
        // When the task woke for the sample, and when it had read it.
        let backlog = opts.backlog.contains(&i);
        let wake = if backlog { opts.backlog.end - 1 } else { i };
        let wake_us = 100_000 + u64::from(wake) * clock_us;
        let t_us = if opts.backlog.is_empty() {
            wake_us
        } else {
            wake_us.max(read_us) + READ_US
        };
        read_us = t_us;
        let mut records = Vec::new();
        rec.sample(t_us, g, a, 30.0, mag.as_ref(), &before, &p, |r| {
            if !(opts.lost)(&r) {
                records.push(r);
            }
        });
        for r in records {
            match r {
                Record::Batch(b) => w
                    .write_imu_raw(
                        raw_id,
                        &ImuRawMessage {
                            timestamp: b.t_us,
                            first_index: b.first_index,
                            count: b.count,
                            temp_centi_c: b.temp_centi_c,
                            data: b.data,
                        },
                    )
                    .unwrap(),
                Record::Fix(_) => {}
                Record::Mag(m) => w
                    .write_imu_raw_mag(
                        mag_id,
                        &ImuRawMagMessage {
                            timestamp: m.t_us,
                            index: m.index,
                            valid: m.mag.is_some().into(),
                            mag: m.mag.unwrap_or([0.0; 3]),
                        },
                    )
                    .unwrap(),
                Record::Ctx(c) => w
                    .write_imu_raw_ctx(
                        ctx_id,
                        &ImuRawCtxMessage {
                            timestamp: c.t_us,
                            index: c.index,
                            quat: c.quat,
                            gyro_bias: c.gyro_bias,
                            mount: c.mount,
                            roundtrip_errors: c.roundtrip_errors,
                            aid_state: c.aid_state,
                            turn_comp: c.turn_comp,
                            gate_g: c.gate_g,
                        },
                    )
                    .unwrap(),
            }
        }
        // Only a wake's last sample is published.
        let published = !backlog || i == wake;
        if published && (u64::from(i).is_multiple_of(LOG_EVERY_US / period_us) || backlog) {
            let roll = if opts.corrupt_one && i == 5000 {
                att.roll + 1e-6
            } else {
                att.roll
            };
            w.write_attitude(
                att_id,
                &AttitudeMessage::new(
                    Instant::from_micros(if opts.backlog.is_empty() {
                        t_us + LOG_DELAY_US
                    } else {
                        wake_us
                    }),
                    att.pitch,
                    roll,
                    att.yaw,
                    att.pitch_rate,
                    att.roll_rate,
                    att.yaw_rate,
                ),
            )
            .unwrap();
            logged.push(i);
        }
        flush(&mut w);
    }
    Flown { ulog: out, logged }
}

#[test]
fn replay_reproduces_every_synced_attitude() {
    let flown = fly(false);
    let log = ULog::parse(&flown.ulog).unwrap();
    let replay = elle_replay::replay(&log).unwrap();
    let c = &replay.coverage;

    let lost = (GAP.start.div_ceil(10) * 10..GAP.end.div_ceil(10) * 10).len() as u64;
    assert_eq!(c.samples, u64::from(SAMPLES) - lost);
    assert_eq!((c.gaps, c.lost), (1, lost));
    assert_eq!(c.roundtrip_errors, 0);

    // Synced from the first context (sample 0) to the gap, and again from the
    // first context after it (sample 4000, the next periodic one).
    let resume = 4000;
    let synced = |i: &u32| *i < GAP.start.div_ceil(10) * 10 || *i >= resume;
    assert_eq!(c.synced, (0..SAMPLES).filter(synced).count() as u64);

    let f = elle_replay::faithfulness(&log, &replay);
    let expect_exact = flown.logged.iter().filter(|i| synced(i)).count() as u64;
    assert_eq!(f.mismatched, 0, "{f:?}");
    assert_eq!(f.exact, expect_exact, "{f:?}");
    assert!(f.ok());
}

#[test]
fn a_changed_attitude_is_caught() {
    let log = ULog::parse(&fly(true).ulog).unwrap();
    let replay = elle_replay::replay(&log).unwrap();
    let f = elle_replay::faithfulness(&log, &replay);
    assert_eq!(f.mismatched, 1, "{f:?}");
    assert!(!f.ok());
}

#[test]
fn csv_has_a_row_per_synced_sample() {
    let log = ULog::parse(&fly(false).ulog).unwrap();
    let replay = elle_replay::replay(&log).unwrap();
    let mut buf = Vec::new();
    elle_replay::write_csv(&replay, &mut buf).unwrap();
    let rows = String::from_utf8(buf).unwrap().lines().count() as u64;
    assert_eq!(rows, 1 + replay.coverage.synced);
}

#[test]
fn firmware_filter_as_a_variant_equals_the_exact_replay() {
    let log = ULog::parse(&fly(false).ulog).unwrap();
    let replay = elle_replay::replay_with(&log, &elle_replay::variants::default_specs()).unwrap();
    let cmp = elle_replay::compare(&replay);
    let fw = cmp.iter().find(|c| c.name == "madgwick").unwrap();
    // Same filter, same inputs, seeded at each resync: identical, so the
    // variants are fed exactly what the firmware fused.
    assert_eq!(fw.samples, replay.coverage.synced);
    assert_eq!((fw.max_deg, fw.gated_share), ([0.0; 3], 0.0), "{fw:?}");
    // The others run everywhere the replay is synced. How far they sit from
    // the firmware says nothing here: this stream's gyro and accel are
    // independent sine waves, not a physically consistent motion, so a filter
    // that trusts the accel more (Mahony) follows it further. Accuracy is
    // judged on simulated flights and against the gyro-only reference.
    for c in &cmp {
        assert_eq!(c.samples, replay.coverage.synced, "{c:?}");
        assert!(c.max_deg.iter().all(|d| d.is_finite()), "{c:?}");
    }
}

/// Anywhere in a batch of 10: the replay stays exact, and the variants follow.
#[test]
fn a_heading_set_by_the_firmware_is_followed() {
    for align in [4500, 4503, 4509] {
        let flown = fly_with(&Opts {
            mag: |i| {
                (!(2500..4500).contains(&i)).then(|| {
                    if i < 2500 {
                        Vector3::new(0.2, 0.05, -0.4)
                    } else {
                        Vector3::new(-0.2, 0.05, -0.4)
                    }
                })
            },
            align: Some(align),
            ..Opts::default()
        });
        let log = ULog::parse(&flown.ulog).unwrap();
        let replay =
            elle_replay::replay_with(&log, &elle_replay::variants::default_specs()).unwrap();
        let yaw = |i: u32| {
            let s = replay.samples.iter().find(|s| s.index == i).unwrap();
            s.att.unwrap().yaw
        };
        assert!((yaw(align) - yaw(align - 1)).abs() > 0.1, "{align}");
        let cmp = elle_replay::compare(&replay);
        let fw = cmp.iter().find(|c| c.name == "madgwick").unwrap();
        assert_eq!(fw.max_deg, [0.0; 3], "{align}: {fw:?}");
    }
}

#[test]
fn a_tight_gate_skips_the_accelerometer() {
    let log = ULog::parse(&fly(false).ulog).unwrap();
    let mut specs = elle_replay::variants::default_specs();
    specs.retain(|s| s.gate_g.is_some());
    for s in &mut specs {
        s.gate_g = Some(0.001);
    }
    let replay = elle_replay::replay_with(&log, &specs).unwrap();
    for c in elle_replay::compare(&replay) {
        assert!(c.gated_share > 0.1, "{c:?}");
    }
}

#[test]
fn a_fifo_backlog_is_no_mismatch() {
    // Any backlog length up to IMU_MAX_DRAIN, ending anywhere in a batch.
    for n in [6, 8, 10, 15, 20, elle_config::IMU_MAX_DRAIN] {
        for start in 1200..1210 {
            let flown = fly_with(&Opts {
                backlog: start..start + n,
                lost: |_| false,
                ..Opts::default()
            });
            let log = ULog::parse(&flown.ulog).unwrap();
            let replay = elle_replay::replay(&log).unwrap();
            assert!(replay.samples.is_sorted_by_key(|s| s.t_us));
            let f = elle_replay::faithfulness(&log, &replay);
            assert_eq!(f.mismatched, 0, "{n} from {start}: {f:?}");
            assert!(f.exact >= flown.logged.len() as u64 - 2, "{f:?}");
        }
    }
}

/// Batches lost from 2920 on, for 50 samples.
fn in_short_gap(r: &Record) -> bool {
    matches!(r, Record::Batch(b) if (2920..2970).contains(&b.first_index))
}

/// A 10 Hz mag that changes with every reading.
fn live_mag(i: u32) -> Option<Vector3<f32>> {
    let t = (i.saturating_sub(50) / 100) as f32;
    Some(Vector3::new(0.2 + 0.05 * (0.7 * t).sin(), 0.05, -0.4))
}

#[test]
fn a_mag_change_lost_in_a_gap_is_no_mismatch() {
    // The change at 2950 is lost with the batches around it; the next context
    // (3000) comes before the next change (3050).
    let lost = |r: &Record| in_short_gap(r) || matches!(r, Record::Mag(m) if m.index == 2950);
    // Older captures: no mag record with the context.
    let lost_old = |r: &Record| {
        in_short_gap(r)
            || matches!(r, Record::Mag(m) if m.index == 2950
                || (m.index.is_multiple_of(1000) && m.index > 0))
    };
    for (lost, resume) in [(lost as fn(&Record) -> bool, 3000), (lost_old, 4000)] {
        let flown = fly_with(&Opts {
            mag: live_mag,
            lost,
            ..Opts::default()
        });
        let log = ULog::parse(&flown.ulog).unwrap();
        let replay = elle_replay::replay(&log).unwrap();
        let f = elle_replay::faithfulness(&log, &replay);
        assert_eq!(f.mismatched, 0, "{f:?}");
        assert!(f.ok());
        assert_eq!(replay.coverage.synced, u64::from(2920 + SAMPLES - resume));
    }
}

#[test]
fn an_older_log_without_a_mag_resyncs_after_a_gap() {
    // It says "no mag" once, at the start, and never again.
    let flown = fly_with(&Opts {
        mag: |_| None,
        lost: |r| in_short_gap(r) || matches!(r, Record::Mag(m) if m.index > 0),
        ..Opts::default()
    });
    let log = ULog::parse(&flown.ulog).unwrap();
    let replay = elle_replay::replay(&log).unwrap();
    assert!(elle_replay::faithfulness(&log, &replay).ok());
    assert_eq!(replay.coverage.synced, u64::from(2920 + SAMPLES - 3000));
    assert_eq!(replay.coverage.mag_changes, 1);
}

#[test]
fn a_damaged_mag_record_breaks_sync() {
    // The mag changes at 2956, between the batches at 2950 and 2960: that
    // record is damaged, and the attitude before it goes with it, but no
    // batch, so the sample indices run on without a break.
    let flown = fly_with(&Opts {
        mag: |i| Some(Vector3::new(if i < 2956 { 0.2 } else { 0.1 }, 0.05, -0.4)),
        lost: |_| false,
        ..Opts::default()
    });
    let mut data = flown.ulog.clone();
    let (index, t_us) = (2956u32, 100_000 + 2956 * 1000u64);
    let key = [&t_us.to_le_bytes()[..], &index.to_le_bytes()].concat();
    let at = data.windows(key.len()).position(|w| w == key).unwrap();
    // From the record's size on: size (2), type (1) and id (2) come first.
    data[at - 5..at + key.len()].fill(0xff);

    let log = ULog::parse(&data).unwrap();
    assert_eq!((log.damaged, log.truncated), (1, false));
    let replay = elle_replay::replay(&log).unwrap();
    let c = &replay.coverage;
    assert_eq!((c.gaps, c.dropout_breaks), (0, 1));
    // Out of sync from the batch after the damage to the next context.
    assert_eq!(c.synced, u64::from(SAMPLES - (3000 - 2950)));
    let f = elle_replay::faithfulness(&log, &replay);
    assert!(f.ok(), "{f:?}");
}

#[test]
fn a_repeated_mag_record_is_no_new_reading() {
    // `live_mag` changes at 50, 150, ...; the records at the contexts repeat
    // it, but for the one at 1500, where the mount changes the vector as fed.
    let without_repeats = |r: &Record| matches!(r, Record::Mag(m) if [700, 1000, 2000, 3000, 4000, 5000].contains(&m.index));
    let mut specs = elle_replay::variants::default_specs();
    specs.retain(|s| s.name == "vqf");
    let run = |lost: fn(&Record) -> bool| {
        let flown = fly_with(&Opts {
            mag: live_mag,
            lost,
            ..Opts::default()
        });
        let log = ULog::parse(&flown.ulog).unwrap();
        let records = log.get("imu_raw_mag").unwrap().records.len() as u64;
        let replay = elle_replay::replay_with(&log, &specs).unwrap();
        (records, replay)
    };
    let (records, with) = run(|_| false);
    let (changes, without) = run(without_repeats);
    assert_eq!(records, changes + 6);
    assert_eq!(with.coverage.mag_changes, changes);
    assert_eq!(without.coverage.mag_changes, changes);
    // VQF only takes new readings, so it runs the same on both.
    assert!(with.tracks[0].angles == without.tracks[0].angles);
}

#[test]
fn an_800_hz_log_replays_exactly_at_its_own_rate_only() {
    let flown = fly_at(1250, &Opts::default());
    let log = ULog::parse(&flown.ulog).unwrap();
    assert_eq!(rate::detect(&log).unwrap().rate, SampleRate::Hz800);
    let replay = elle_replay::replay(&log).unwrap();
    assert_eq!(replay.rate, SampleRate::Hz800);
    let resume = 4000;
    let synced = |i: &u32| *i < GAP.start.div_ceil(10) * 10 || *i >= resume;
    let expect = flown.logged.iter().filter(|i| synced(i)).count() as u64;
    let f = elle_replay::faithfulness(&log, &replay);
    assert_eq!((f.exact, f.mismatched), (expect, 0), "{f:?}");
    assert!(f.ok());

    // Integrated as 1 ms samples it is another attitude.
    let wrong = elle_replay::replay_at(&log, &[], SampleRate::Hz1000).unwrap();
    let f = elle_replay::faithfulness(&log, &wrong);
    assert!(!f.ok() && f.mismatched > expect / 2, "{f:?}");
}

#[test]
fn a_fifo_backlog_at_800_hz_is_no_mismatch() {
    for n in [8, 15, elle_config::IMU_MAX_DRAIN] {
        for start in 1200..1210 {
            let flown = fly_at(
                1250,
                &Opts {
                    backlog: start..start + n,
                    lost: |_| false,
                    ..Opts::default()
                },
            );
            let log = ULog::parse(&flown.ulog).unwrap();
            let replay = elle_replay::replay(&log).unwrap();
            assert_eq!(replay.rate, SampleRate::Hz800);
            let f = elle_replay::faithfulness(&log, &replay);
            assert_eq!(f.mismatched, 0, "{n} from {start}: {f:?}");
            assert!(f.exact >= flown.logged.len() as u64 - 2, "{f:?}");
        }
    }
}

#[test]
fn a_1000_hz_log_with_gaps_is_still_1000_hz() {
    // Short and long gaps, most of the log lost.
    let flown = fly_with(&Opts {
        lost: |r| matches!(r, Record::Batch(b) if b.first_index % 700 > 200),
        ..Opts::default()
    });
    let log = ULog::parse(&flown.ulog).unwrap();
    let d = rate::detect(&log).unwrap();
    assert_eq!(d.rate, SampleRate::Hz1000);
    assert!((d.measured_period_us - 1000.0).abs() < 1.0, "{d:?}");
    let replay = elle_replay::replay(&log).unwrap();
    assert!(replay.coverage.gaps > 5);
    assert!(elle_replay::faithfulness(&log, &replay).ok());
}

#[test]
fn a_rate_no_board_uses_is_refused() {
    let detect = |clock_us| {
        let flown = fly_with(&Opts {
            clock_period_us: Some(clock_us),
            ..Opts::default()
        });
        let log = ULog::parse(&flown.ulog).unwrap();
        elle_replay::replay(&log).map(|r| r.rate)
    };
    // The IMU's oscillator is 1.5 % off: the firmware integrates 1000 µs anyway.
    assert_eq!(detect(1015).unwrap(), SampleRate::Hz1000);
    for clock_us in [500, 1100, 2000] {
        let e = detect(clock_us).unwrap_err().to_string();
        assert!(
            e.contains("unknown IMU sample rate") && e.contains(&format!("{clock_us}.0 µs")),
            "{e}"
        );
    }
}
