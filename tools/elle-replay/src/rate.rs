//! The IMU sample rate a log was recorded at.
//!
//! The firmware integrates with the nominal sample period, so an exact replay
//! needs the same one. The log does not state it, and this tool is built
//! without the board features that set it: it is measured from the `imu_raw`
//! batches, each of which has its first sample's index and read time.

use anyhow::{Result, bail};

use crate::ulog::ULog;

/// The rates Elle boards sample at.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SampleRate {
    /// Rev A, ICM-42686-P.
    #[default]
    Hz1000,
    /// Rev B, ICM-45686.
    Hz800,
}

impl SampleRate {
    pub const ALL: [Self; 2] = [Self::Hz1000, Self::Hz800];

    /// Nominal time between samples, µs.
    #[must_use]
    pub const fn period_us(self) -> u64 {
        match self {
            Self::Hz1000 => 1000,
            Self::Hz800 => 1250,
        }
    }

    #[must_use]
    pub const fn hz(self) -> u32 {
        (1_000_000 / self.period_us()) as u32
    }

    /// Nominal time between samples, s.
    #[must_use]
    pub const fn dt_s(self) -> f32 {
        self.period_us() as f32 / 1_000_000.0
    }

    /// How long `samples` take, s.
    #[must_use]
    pub fn seconds(self, samples: u64) -> f64 {
        samples as f64 / f64::from(self.hz())
    }

    /// The rate whose period is within [`TOLERANCE`] of `period_us`.
    #[must_use]
    pub fn matching(period_us: f64) -> Option<Self> {
        Self::ALL.into_iter().find(|r| {
            let nominal = r.period_us() as f64;
            (period_us - nominal).abs() <= TOLERANCE * nominal
        })
    }
}

/// How far a measured period may be from the nominal one: the IMU runs on its own
/// oscillator, the times on the MCU's crystal. The ICM-45686's is specified to
/// ±1.25 % at 25 °C and ±1 % more over temperature (DS-000577 table 4). The same
/// limit as the firmware's own check at boot.
pub const TOLERANCE: f64 = 0.03;

/// Most batches between the two ends of one slope (200 samples). A time jump
/// bends every slope across it, so a short span keeps those few; the median over
/// a whole log takes out late wake-ups.
const SPAN_BATCHES: usize = 20;

/// A log's sample rate: the nominal one, and the period measured, µs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Detected {
    pub rate: SampleRate,
    pub measured_period_us: f64,
}

/// The sample period, µs, from `(index, read time)` of each batch's first
/// sample, in file order; `None` without two usable batches.
///
/// The median slope over pairs up to [`SPAN_BATCHES`] apart, an eighth of a
/// short log. Lost batches do not matter:
/// the index counts the samples lost with them. What bends single slopes (a
/// batch read late out of a FIFO backlog, samples lost in the IMU's own FIFO,
/// which no index counts) is outvoted as long as it touches under half of them.
#[must_use]
pub fn measure(batches: &[(u32, u64)]) -> Option<f64> {
    let span = (batches.len() / 8).clamp(1, SPAN_BATCHES);
    let mut slopes: Vec<f64> = batches
        .iter()
        .zip(batches.iter().skip(span))
        .filter_map(|(&(i0, t0), &(i1, t1))| {
            // Signed, so a pair out of order is dropped, not read as a wrap.
            let samples = i1.wrapping_sub(i0).cast_signed();
            (samples > 0 && t1 > t0).then(|| (t1 - t0) as f64 / f64::from(samples))
        })
        .collect();
    slopes.sort_by(f64::total_cmp);
    let n = slopes.len();
    (n > 0).then(|| (slopes[(n - 1) / 2] + slopes[n / 2]) / 2.0)
}

/// Tell the rate `log` was recorded at; an error when it is none Elle uses.
pub fn detect(log: &ULog) -> Result<Detected> {
    let Some(raw) = log.get("imu_raw") else {
        bail!("no imu_raw records: not an imu-raw-log build, or recording never started");
    };
    let batches: Vec<(u32, u64)> = raw
        .records
        .iter()
        .map(|r| (raw.u32(r, "first_index"), raw.u64(r, "timestamp")))
        .collect();
    let Some(measured_period_us) = measure(&batches) else {
        bail!(
            "cannot tell the IMU sample rate: {} imu_raw batch(es), at least two are needed",
            batches.len()
        );
    };
    let Some(rate) = SampleRate::matching(measured_period_us) else {
        let known = SampleRate::ALL
            .map(|r| format!("{} µs ({} Hz)", r.period_us(), r.hz()))
            .join(" or ");
        bail!(
            "unknown IMU sample rate: the imu_raw times give {measured_period_us:.1} µs per \
             sample ({:.0} Hz), expected {known} within {:.0}%",
            1e6 / measured_period_us,
            100.0 * TOLERANCE
        );
    };
    Ok(Detected {
        rate,
        measured_period_us,
    })
}
