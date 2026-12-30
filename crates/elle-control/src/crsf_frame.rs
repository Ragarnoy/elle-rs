//! Check on a CRC-valid CRSF frame before the `crsf` crate interprets it.
//!
//! For an extended frame type (0x28 and up) the crate reads the destination and
//! origin addresses without checking that the payload holds them, so a shorter
//! frame with a matching CRC panics: in flight, a watchdog reset.

/// Shortest frame to interpret, sync byte to CRC: sync, length, type,
/// destination, origin, CRC. Every frame the firmware uses is longer.
pub const MIN_FRAME_LEN: usize = 6;

/// Whether `frame` (whole, sync byte to CRC) is long enough to interpret.
#[must_use]
pub const fn long_enough(frame: &[u8]) -> bool {
    frame.len() >= MIN_FRAME_LEN
}
