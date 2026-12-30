//! When to try a lost I2C sensor again (rev B, proposal 0013): its GNSS and mag
//! module is on a cable, so a sensor may drop out and come back.
//!
//! One [`Retry`] per sensor. The barometer is tried whenever it is due; the
//! magnetometer only while disarmed, because the heading drifts without it and
//! would turn back once it returned, taking the aircraft along under heading hold.

use elle_config::I2C_RETRY_MS;

#[derive(Clone, Copy, Debug, Default)]
pub struct Retry {
    /// While lost: when to try next, ms since boot.
    next_ms: Option<u64>,
}

impl Retry {
    #[must_use]
    pub const fn new() -> Self {
        Self { next_ms: None }
    }

    /// The sensor failed, or did not start: try again in `I2C_RETRY_MS`.
    pub fn lost(&mut self, now_ms: u64) {
        self.next_ms = Some(now_ms.saturating_add(I2C_RETRY_MS));
    }

    /// The sensor works again.
    pub fn back(&mut self) {
        self.next_ms = None;
    }

    /// Whether to try now. `allowed` false holds the attempt; it is then due as
    /// soon as `allowed` is true again.
    #[must_use]
    pub fn due(&self, now_ms: u64, allowed: bool) -> bool {
        allowed && self.next_ms.is_some_and(|t| now_ms >= t)
    }
}
