//! Replay a raw IMU log (`imu-raw-log` build) through the firmware's attitude
//! pipeline on the host.
//!
//! The replay runs `elle_control::imu_raw::Replayer`, the same fusion code the
//! aircraft ran. Its first job is to prove that: every `attitude_data` the
//! firmware logged while the replay is synced must be reproduced exactly
//! ([`Faithfulness`]). Any mismatch means the harness does not reproduce the
//! firmware, and nothing it says about other filters can be trusted.

pub mod rate;
pub mod reference;
pub mod report;
pub mod sim;
pub mod ulog;
pub mod variants;

use anyhow::{Result, bail};
use elle_control::attitude::Attitude;
use elle_control::attitude::{Aid, GnssAid, GnssFix};
use elle_control::imu_raw::{
    ACCEL_SCALE, BATCH_SAMPLES, Ctx, GYRO_SCALE, Mag, Replayer, SAMPLE_BYTES, decode, unpack,
};
use nalgebra::{Quaternion, UnitQuaternion, Vector3};

use crate::rate::SampleRate;
use crate::ulog::ULog;

/// One replayed sample.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub index: u32,
    /// Estimated sample time, µs since boot: the batch's first-sample time
    /// plus one sample period each, but never past the next batch's (samples
    /// drained from a FIFO backlog were read back to back).
    pub t_us: u64,
    /// The attitude while synced (firmware-exact angles); `None` before the
    /// first context and after a gap until the next one.
    pub att: Option<Attitude>,
}

/// What the log contained and what the replay covered.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Coverage {
    /// Samples recorded.
    pub samples: u64,
    /// Samples replayed with firmware-exact angles (after a context, before a gap).
    pub synced: u64,
    /// Breaks in the sample index, and the samples lost in them.
    pub gaps: u64,
    pub lost: u64,
    pub contexts: u64,
    pub mag_changes: u64,
    /// Largest `roundtrip_errors` reported: nonzero means the logged integers
    /// do not reproduce the driver's floats.
    pub roundtrip_errors: u32,
    /// ULog dropout records in the file.
    pub dropouts: usize,
    /// Dropouts that stopped a synced replay: records were lost there, maybe
    /// a mag change or context without any break in the sample indices, so
    /// the replay waits for the next context.
    pub dropout_breaks: u64,
}

/// One alternative filter's output, aligned with [`Replay::samples`].
#[derive(Clone, Debug, Default)]
pub struct Track {
    pub name: String,
    /// (pitch, roll, yaw), radians, firmware convention; `None` where the
    /// replay is not synced (the variant restarts from the firmware's state at
    /// each resynchronisation).
    pub angles: Vec<Option<[f32; 3]>>,
    /// Samples it fused without the accelerometer.
    pub gated: u64,
}

/// The filter-frame inputs at one sample (what the attitude filter fused).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Input {
    /// Gyro, debiased and mounted, rad/s.
    pub gyro: Vector3<f32>,
    /// Accel, mounted, m/s².
    pub accel: Vector3<f32>,
    /// The GNSS aid available at this sample.
    pub aid: Aid,
    /// The mag vector as fed (airframe frame), if any.
    pub mag: Option<Vector3<f32>>,
    /// The logged mount (sensor → airframe) at this sample.
    pub mount: UnitQuaternion<f32>,
}

/// Every recorded sample (synced or not) plus coverage.
#[derive(Clone, Debug, Default)]
pub struct Replay {
    /// The sample rate it was replayed at.
    pub rate: SampleRate,
    pub samples: Vec<Sample>,
    /// Aligned with `samples`.
    pub inputs: Vec<Input>,
    pub coverage: Coverage,
    pub tracks: Vec<Track>,
}

/// How the replay compares with the attitude the firmware logged.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Faithfulness {
    /// Logged attitudes the replay reproduced bit for bit.
    pub exact: u64,
    /// Logged attitudes whose source sample may be missing or unsynced in the
    /// replay (before the first context, around a gap): not checked.
    pub unchecked: u64,
    /// Logged attitudes the replay had every candidate sample for, synced,
    /// and none matched.
    pub mismatched: u64,
    /// For mismatches: the largest angle difference to the nearest-in-time
    /// replayed sample, degrees.
    pub worst_deg: f32,
}

impl Faithfulness {
    #[must_use]
    pub const fn ok(&self) -> bool {
        self.mismatched == 0 && self.exact > 0
    }
}

enum Event {
    Ctx(Ctx),
    Mag(Mag),
    Fix(GnssFix),
    Sample {
        t_us: u64,
        gyro: [i32; 3],
        accel: [i32; 3],
        /// First sample of the first batch written after a ULog dropout.
        after_dropout: bool,
    },
}

/// An event keyed for ordering: (sample index, rank within that index, event).
type Keyed = (u32, u8, Event);

fn events(log: &ULog, rate: SampleRate) -> Result<(Vec<Keyed>, Coverage)> {
    let Some(raw) = log.get("imu_raw") else {
        bail!("no imu_raw records: not an imu-raw-log build, or recording never started");
    };
    let mut cov = Coverage {
        dropouts: log.dropouts.len(),
        ..Coverage::default()
    };
    let mut ev: Vec<Keyed> = Vec::new();
    // Each dropout marks the first imu_raw batch after it: anything lost in it
    // (a mag change, a context) applies from that batch on at the latest.
    let mut drops = log.dropout_order.iter().peekable();
    for (n, (r, &order)) in raw.records.iter().zip(&raw.order).enumerate() {
        let mut after_dropout = false;
        while drops.next_if(|&&d| d < order).is_some() {
            after_dropout = true;
        }
        let first = raw.u32(r, "first_index");
        let t0 = raw.u64(r, "timestamp");
        let next_t0 = raw
            .records
            .get(n + 1)
            .map_or(u64::MAX, |r| raw.u64(r, "timestamp"));
        let count = usize::from(raw.u8(r, "count")).min(BATCH_SAMPLES);
        let data = raw.blob(r, "data");
        for k in 0..count {
            let (gyro, accel) = unpack(&data[k * SAMPLE_BYTES..]);
            ev.push((
                first.wrapping_add(k as u32),
                2,
                Event::Sample {
                    t_us: (t0 + rate.period_us() * k as u64).min(next_t0),
                    gyro,
                    accel,
                    after_dropout: after_dropout && k == 0,
                },
            ));
        }
        cov.samples += count as u64;
    }
    if let Some(c) = log.get("imu_raw_ctx") {
        // Captures from before turn compensation lack its state: they ran
        // without it (mode Off, no gate).
        let has_aid = c.has("aid_state");
        for r in &c.records {
            let ctx = Ctx {
                index: c.u32(r, "index"),
                t_us: c.u64(r, "timestamp"),
                quat: c.f32s(r, "quat"),
                gyro_bias: c.f32s(r, "gyro_bias"),
                mount: c.f32s(r, "mount"),
                roundtrip_errors: c.u32(r, "roundtrip_errors"),
                aid_state: if has_aid {
                    c.f32s(r, "aid_state")
                } else {
                    [0.0, 0.0, 0.0, 0.0, f32::NAN]
                },
                turn_comp: if has_aid { c.u8(r, "turn_comp") } else { 0 },
                gate_g: if has_aid {
                    c.f32(r, "gate_g")
                } else {
                    f32::NAN
                },
            };
            cov.roundtrip_errors = cov.roundtrip_errors.max(ctx.roundtrip_errors);
            cov.contexts += 1;
            ev.push((ctx.index, 0, Event::Ctx(ctx)));
        }
    }
    let (mut last_mag, mut any_mag) = (None, false);
    if let Some(m) = log.get("imu_raw_mag") {
        for r in &m.records {
            let mag = Mag {
                index: m.u32(r, "index"),
                t_us: m.u64(r, "timestamp"),
                mag: (m.u8(r, "valid") != 0).then(|| m.f32s(r, "mag")),
            };
            // Also repeated with every context.
            cov.mag_changes += u64::from(last_mag != Some(mag.mag));
            last_mag = Some(mag.mag);
            any_mag |= mag.mag.is_some();
            ev.push((mag.index, 1, Event::Mag(mag)));
        }
    }
    // A log without one mag reading flew 6-DOF throughout. Older captures say
    // so once, at the start: repeat it with each context, or the replay would
    // wait for a mag record after every gap.
    if !any_mag {
        let none = |(index, _, e): &Keyed| match e {
            Event::Ctx(Ctx { t_us, .. }) => Some((
                *index,
                1,
                Event::Mag(Mag {
                    index: *index,
                    t_us: *t_us,
                    mag: None,
                }),
            )),
            _ => None,
        };
        let nones: Vec<Keyed> = ev.iter().filter_map(none).collect();
        ev.extend(nones);
    }
    // GNSS fixes: as the pipeline received them (turn compensation builds),
    // else from gnss_data by receive time, applied from the first sample read
    // after it (for the variants; the firmware did not use them).
    // (Builds with compensation off subscribe to imu_raw_fix but write none.)
    if let Some(fx) = log.get("imu_raw_fix").filter(|fx| !fx.records.is_empty()) {
        for r in &fx.records {
            let f = GnssFix {
                index: fx.u32(r, "index"),
                t_us: fx.u64(r, "timestamp"),
                vel_ned: fx.f32s(r, "vel_ned"),
                pvt: fx.u8(r, "pvt") != 0,
            };
            ev.push((f.index, 1, Event::Fix(f)));
        }
    } else if let Some(g) = log.get("gnss_data") {
        let mut times: Vec<(u64, u32)> = ev
            .iter()
            .filter_map(|(i, _, e)| match e {
                Event::Sample { t_us, .. } => Some((*t_us, *i)),
                _ => None,
            })
            .collect();
        times.sort_unstable();
        let has_pvt = g.has("pvt_active");
        for r in &g.records {
            let t_us = g.u64(r, "timestamp");
            let vel_ned = [
                g.f32(r, "vel_n_ms"),
                g.f32(r, "vel_e_ms"),
                g.f32(r, "vel_d_ms"),
            ];
            let Some(&(_, index)) = times.get(times.partition_point(|(t, _)| *t < t_us)) else {
                continue;
            };
            let pvt = if has_pvt {
                g.u8(r, "pvt_active") != 0
            } else {
                vel_ned[0].is_finite()
            };
            ev.push((
                index,
                1,
                Event::Fix(GnssFix {
                    index,
                    t_us,
                    vel_ned,
                    pvt,
                }),
            ));
        }
    }
    // Sample order; a context, mag change or fix before the sample it applies to.
    ev.sort_by_key(|(i, k, _)| (*i, *k));
    Ok((ev, cov))
}

/// Replay every raw sample in the log, at the rate it was recorded
/// ([`rate::detect`]).
pub fn replay(log: &ULog) -> Result<Replay> {
    replay_with(log, &[])
}

fn quat(v: [f32; 4]) -> UnitQuaternion<f32> {
    UnitQuaternion::new_unchecked(Quaternion::new(v[0], v[1], v[2], v[3]))
}

/// Replay every raw sample, and run each variant in `specs` alongside.
pub fn replay_with(log: &ULog, specs: &[variants::Spec]) -> Result<Replay> {
    replay_at(log, specs, rate::detect(log)?.rate)
}

/// As [`replay_with`] at a given rate, whatever the log's times say.
pub fn replay_at(log: &ULog, specs: &[variants::Spec], rate: SampleRate) -> Result<Replay> {
    let (ev, mut coverage) = events(log, rate)?;
    let mut rp = Replayer::with_period(rate.period_us());
    let mut runs: Vec<variants::Running> = specs
        .iter()
        .cloned()
        .map(|s| variants::Running::new(s, rate))
        .collect();
    let mut tracks: Vec<Track> = specs
        .iter()
        .map(|s| Track {
            name: s.name.clone(),
            ..Track::default()
        })
        .collect();
    let mut samples = Vec::new();
    let mut inputs = Vec::new();
    let mut aid_src = GnssAid::default();
    let mut last: Option<u32> = None;
    // The variants' inputs, kept the way the Replayer keeps its own.
    let mut bias = Vector3::zeros();
    let mut mount = UnitQuaternion::identity();
    let mut mag: Option<Vector3<f32>> = None;
    let mut mag_new = false;
    let mut seed: Option<UnitQuaternion<f32>> = None;
    let mut was_synced = false;
    let mut moved = false;
    // A what-if synced before the first mag reading: reseat it at that reading.
    let mut reseat_pending = false;
    for (index, _, e) in ev {
        match e {
            Event::Ctx(c) => {
                // In step, the replay is already where the context says, unless the
                // firmware set the attitude itself (a mag that came back, rev B).
                moved |= was_synced && rp.quat() != quat(c.quat);
                rp.ctx(&c);
                bias = Vector3::from(c.gyro_bias);
                mount = quat(c.mount);
                seed = Some(quat(c.quat));
            }
            Event::Mag(m) => {
                rp.mag(&m);
                let fed = m.mag.map(Vector3::from);
                // A repeat (with a context) is not a new reading.
                mag_new |= fed != mag;
                mag = fed;
            }
            Event::Fix(f) => {
                rp.fix(&f);
                aid_src.on_fix(f);
            }
            Event::Sample {
                t_us,
                gyro,
                accel,
                after_dropout,
            } => {
                if after_dropout {
                    coverage.dropout_breaks += u64::from(rp.synced());
                    rp.desync();
                }
                if let Some(prev) = last
                    && index != prev.wrapping_add(1)
                {
                    coverage.gaps += 1;
                    coverage.lost += u64::from(index.wrapping_sub(prev).wrapping_sub(1));
                }
                last = Some(index);
                let att = rp.sample(index, gyro, accel);
                coverage.synced += u64::from(att.is_some());
                samples.push(Sample { index, t_us, att });

                let synced = att.is_some();
                if synced
                    && (!was_synced || moved)
                    && let Some(q) = seed
                {
                    moved = false;
                    reseat_pending = false;
                    for r in &mut runs {
                        let deg = r.spec.mag_axes_deg;
                        let q = match mag {
                            Some(m) if deg != 0.0 => variants::reseat_heading(
                                q,
                                &m,
                                &variants::remap_fed_mag(&m, &mount, deg),
                            ),
                            None if deg != 0.0 => {
                                reseat_pending = true;
                                q
                            }
                            _ => q,
                        };
                        r.seed(q);
                    }
                }
                // Until then the what-if fused no mag and ran like the firmware.
                if reseat_pending && let Some(m) = mag {
                    reseat_pending = false;
                    for r in runs.iter_mut().filter(|r| r.spec.mag_axes_deg != 0.0) {
                        let deg = r.spec.mag_axes_deg;
                        r.reseat_mag(&m, &variants::remap_fed_mag(&m, &mount, deg));
                    }
                }
                was_synced = synced;
                let g = mount * (Vector3::from(gyro.map(|r| decode(r, GYRO_SCALE))) - bias);
                let a = mount * Vector3::from(accel.map(|r| decode(r, ACCEL_SCALE)));
                let aid = aid_src.at_period(index, rate.period_us());
                inputs.push(Input {
                    gyro: g,
                    accel: a,
                    aid,
                    mag,
                    mount,
                });
                for (run, track) in runs.iter_mut().zip(&mut tracks) {
                    let deg = run.spec.mag_axes_deg;
                    let m = mag.map(|m| {
                        if deg == 0.0 {
                            m
                        } else {
                            variants::remap_fed_mag(&m, &mount, deg)
                        }
                    });
                    let out = run.step(g, a, m.as_ref(), mag_new, &aid);
                    track.angles.push(synced.then_some(out));
                    track.gated = run.gated;
                }
                mag_new = false;
            }
        }
    }
    Ok(Replay {
        rate,
        samples,
        inputs,
        coverage,
        tracks,
    })
}

/// A variant against the exact replay, over the samples both have.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Comparison {
    pub name: String,
    pub samples: u64,
    /// Mean, RMS and largest difference (variant − firmware), degrees, for
    /// pitch, roll and yaw.
    pub mean_deg: [f32; 3],
    pub rms_deg: [f32; 3],
    pub max_deg: [f32; 3],
    /// Share of samples fused without the accelerometer.
    pub gated_share: f32,
}

/// Compare every variant track with the firmware replay.
#[must_use]
pub fn compare(replay: &Replay) -> Vec<Comparison> {
    replay
        .tracks
        .iter()
        .map(|t| {
            let mut sum = [0f64; 3];
            let mut sq = [0f64; 3];
            let mut max = [0f32; 3];
            let mut n = 0u64;
            for (s, v) in replay.samples.iter().zip(&t.angles) {
                let (Some(a), Some(v)) = (s.att, v) else {
                    continue;
                };
                let fw = [a.pitch, a.roll, a.yaw];
                for k in 0..3 {
                    let mut d = v[k] - fw[k];
                    // Yaw wraps at ±180°.
                    if k == 2 {
                        d = (d + core::f32::consts::PI).rem_euclid(2.0 * core::f32::consts::PI)
                            - core::f32::consts::PI;
                    }
                    let d = d.to_degrees();
                    sum[k] += f64::from(d);
                    sq[k] += f64::from(d) * f64::from(d);
                    max[k] = max[k].max(d.abs());
                }
                n += 1;
            }
            let nf = n.max(1) as f64;
            Comparison {
                name: t.name.clone(),
                samples: n,
                mean_deg: sum.map(|x| (x / nf) as f32),
                rms_deg: sq.map(|x| (x / nf).sqrt() as f32),
                max_deg: max,
                gated_share: t.gated as f32 / replay.samples.len().max(1) as f32,
            }
        })
        .collect()
}

/// How far before its timestamp a logged attitude can have been sampled, µs:
/// older builds stamped it when logged, and the loop only logs an attitude
/// younger than `IMU_MAX_AGE_MS`.
const MATCH_WINDOW_US: u64 = elle_config::IMU_MAX_AGE_MS * 1000;
/// How far off a replayed sample's estimated time can be, µs: a batch's length.
/// A batch that ends a FIFO backlog is the worst: its samples were read up to
/// about half that before their estimates, and the attitude is stamped at the
/// wake, before the few ms the backlog took to read.
const fn match_slack_us(rate: SampleRate) -> u64 {
    rate.period_us() * BATCH_SAMPLES as u64
}

/// Compare the replay with every `attitude_data` the firmware logged.
///
/// `attitude_data` carries the time its sample was read, or in older builds
/// when it was logged, and the replayed samples' times are estimates, so each
/// one is matched by value: an exact (pitch, roll, yaw) among the samples of
/// the preceding [`MATCH_WINDOW_US`], [`match_slack_us`] either side. It only
/// counts as mismatched when the replay holds that whole window synced, with
/// no gap in it or just after it; otherwise its source sample may be one the
/// replay could not reproduce, and it is unchecked.
#[must_use]
pub fn faithfulness(log: &ULog, replay: &Replay) -> Faithfulness {
    let mut out = Faithfulness::default();
    let Some(att) = log.get("attitude_data") else {
        return out;
    };
    let s = &replay.samples;
    let slack_us = match_slack_us(replay.rate);
    for r in &att.records {
        let t = att.u64(r, "timestamp");
        let want = (att.f32(r, "pitch"), att.f32(r, "roll"), att.f32(r, "yaw"));
        let from = t.saturating_sub(MATCH_WINDOW_US + slack_us);
        let lo = s.partition_point(|x| x.t_us < from);
        let hi = s.partition_point(|x| x.t_us <= t + slack_us);
        let window = &s[lo..hi];
        let angles = |x: &Sample| x.att.map(|a| (a.pitch, a.roll, a.yaw));
        if window.iter().any(|x| angles(x) == Some(want)) {
            out.exact += 1;
            continue;
        }
        // Complete: the window starts early enough, every sample in it is
        // synced, and the samples run on without a break through the one just
        // after it (a gap at the window's end could hide the source sample).
        let complete = window.first().is_some_and(|f| f.t_us <= from + slack_us)
            && window.iter().all(|x| x.att.is_some())
            && s.get(lo..=hi).is_some_and(|w| {
                w.windows(2)
                    .all(|p| p[1].index == p[0].index.wrapping_add(1))
            });
        if !complete {
            out.unchecked += 1;
            continue;
        }
        out.mismatched += 1;
        let nearest = window
            .iter()
            .filter_map(|x| x.att.map(|a| (x.t_us.abs_diff(t), a)))
            .min_by_key(|(d, _)| *d)
            .map(|(_, a)| a)
            .unwrap();
        let d = (nearest.pitch - want.0)
            .abs()
            .max((nearest.roll - want.1).abs())
            .max((nearest.yaw - want.2).abs());
        out.worst_deg = out.worst_deg.max(d.to_degrees());
    }
    out
}

/// The replay as CSV: sample index, time (s), angles (deg), rates (deg/s),
/// then pitch/roll/yaw (deg) for each variant track.
pub fn write_csv(replay: &Replay, mut w: impl std::io::Write) -> Result<()> {
    write!(
        w,
        "index,t_s,pitch_deg,roll_deg,yaw_deg,pitch_rate_dps,roll_rate_dps,yaw_rate_dps"
    )?;
    for t in &replay.tracks {
        write!(w, ",{0}_pitch_deg,{0}_roll_deg,{0}_yaw_deg", t.name)?;
    }
    writeln!(w)?;
    for (i, s) in replay.samples.iter().enumerate() {
        let Some(a) = &s.att else { continue };
        write!(
            w,
            "{},{:.6},{},{},{},{},{},{}",
            s.index,
            s.t_us as f64 * 1e-6,
            a.pitch.to_degrees(),
            a.roll.to_degrees(),
            a.yaw.to_degrees(),
            a.pitch_rate.to_degrees(),
            a.roll_rate.to_degrees(),
            a.yaw_rate.to_degrees()
        )?;
        for t in &replay.tracks {
            match t.angles[i] {
                Some(v) => write!(
                    w,
                    ",{},{},{}",
                    v[0].to_degrees(),
                    v[1].to_degrees(),
                    v[2].to_degrees()
                )?,
                None => write!(w, ",,,")?,
            }
        }
        writeln!(w)?;
    }
    Ok(())
}
