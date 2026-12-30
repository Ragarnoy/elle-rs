use elle_config::lut::throttle_curve_lut;
use elle_config::{ARM_THROTTLE_HIGH_RAW, ARMING_ALLOWED};

#[derive(Debug, Default)]
pub struct ArmingState {
    pub armed: bool,
    pub failsafe_active: bool,
    /// The throttle has been above `ARM_THROTTLE_HIGH_RAW` since the last disarm.
    seen_throttle_high: bool,
    /// No engine output exists this boot (ESC-config mode): every arm is refused.
    locked: bool,
    /// A completed gesture was refused because arming is locked, not yet reported.
    refused: bool,
}

impl ArmingState {
    /// Throttle-gesture auto-arm: the stick must go above `ARM_THROTTLE_HIGH_RAW`,
    /// then back to where the throttle curve gives **zero thrust**. Arming at the
    /// first low reading would arm on boot with the stick already down, and an
    /// arm threshold above the curve's deadzone armed with thrust commanded.
    ///
    /// Never while failsafe is active: the caller may be replaying the last
    /// frame received before the link dropped. The failsafe also clears the
    /// gesture, but after `signal_restored()` a stick still up counts as high
    /// again at once.
    pub fn update(&mut self, throttle_raw: u16) {
        if self.armed || self.failsafe_active {
            return;
        }
        if throttle_raw >= ARM_THROTTLE_HIGH_RAW {
            self.seen_throttle_high = true;
        } else if self.seen_throttle_high && throttle_curve_lut(throttle_raw) == 0 {
            self.seen_throttle_high = false;
            if self.is_locked() {
                self.refused = true;
            } else {
                self.armed = true;
            }
        }
    }

    /// Refuse every arm from now on: an ESC-config boot (no engine output
    /// path), or a normal boot with a mode switch pending (the reboot must not
    /// meet an armed aircraft). Only a cancelled switch unlocks.
    pub fn lock(&mut self) {
        self.locked = true;
        self.armed = false;
    }

    /// Undo [`lock`](Self::lock) after a cancelled mode switch. Never in an
    /// ESC-config boot. A gesture refused while locked must be repeated.
    pub fn unlock(&mut self) {
        self.locked = false;
        self.refused = false;
        self.seen_throttle_high = false;
    }

    /// Whether arming is locked: by [`lock`](Self::lock), or for good in a build
    /// that may not arm (`ARMING_ALLOWED`), which [`unlock`](Self::unlock) can't undo.
    pub const fn is_locked(&self) -> bool {
        self.locked || !ARMING_ALLOWED
    }

    /// True once after a gesture was refused by [`lock`](Self::lock), so the
    /// caller can report it.
    pub fn take_refused(&mut self) -> bool {
        core::mem::take(&mut self.refused)
    }

    pub fn signal_loss(&mut self) {
        self.armed = false;
        self.failsafe_active = true;
        self.seen_throttle_high = false;
    }

    pub fn signal_restored(&mut self) {
        self.failsafe_active = false;
    }

    /// Manual arm (for RTT/debug control). Returns false, and stays disarmed,
    /// when arming is locked.
    pub fn arm(&mut self) -> bool {
        if self.is_locked() {
            return false;
        }
        self.armed = true;
        self.failsafe_active = false;
        true
    }

    /// Manual disarm (for RTT/debug control). A new throttle gesture is needed
    /// to auto-arm again.
    pub fn disarm(&mut self) {
        self.armed = false;
        self.seen_throttle_high = false;
    }
}
