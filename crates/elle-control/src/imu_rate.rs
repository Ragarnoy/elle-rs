//! Does the IMU sample at the rate the AHRS integrates at?
//!
//! The AHRS advances a fixed step per sample, so a chip running at another rate
//! turns every rotation into a wrong angle with no other sign of trouble: at
//! 800 Hz read as 1 kHz, all of them come out 20 % short.

/// Largest accepted deviation, percent. The ICM-45686's own oscillator is within
/// 2.25 % (±1.25 %, and ±1 % over temperature, DS-000577 table 4); neighbouring rate settings are at least 20 % apart.
const TOLERANCE_PCT: u64 = 3;

/// Judge `periods` sample intervals (samples minus one) that took `elapsed_us`
/// against `rate_hz`. The error is the measured rate, Hz.
pub fn check(periods: u32, elapsed_us: u64, rate_hz: u32) -> Result<(), u32> {
    let measured = u64::from(periods) * 1_000_000 / elapsed_us.max(1);
    let off = measured.abs_diff(u64::from(rate_hz));
    if off * 100 <= u64::from(rate_hz) * TOLERANCE_PCT {
        Ok(())
    } else {
        Err(u32::try_from(measured).unwrap_or(u32::MAX))
    }
}
