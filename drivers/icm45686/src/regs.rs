//! The registers this driver uses.
//!
//! Checked against TDK's datasheet, DS-000577 rev 1.0; section numbers are its.
//! TDK doesn't publish the errata (AN-000364); what other drivers cite from them is
//! in docs/changes/0013-board-rev-b.md. The user guide AN-000478 agrees with this file.

/// Address flag of a read.
pub const READ: u8 = 0x80;

/// Gyro mode in bits 3:2, accel mode in bits 1:0; 3 = low noise, 0 = off.
pub const PWR_MGMT0: u8 = 0x10;
pub const PWR_LOW_NOISE: u8 = 0x0F;
/// Frames in the FIFO, over 0x12 and 0x13 (17.18; section 6 says bytes, but
/// PX4 measured the right rate with a threshold in frames). The register map lists the high byte first, but the chip starts little-endian (section 15).
pub const FIFO_COUNT: u8 = 0x12;
pub const FIFO_DATA: u8 = 0x14;

/// What raises INT1; same bits as [`INT1_STATUS0`]. Reset-done is enabled after a
/// reset.
pub const INT1_CONFIG0: u8 = 0x16;
/// Bit 0 active high, bit 1 latched, bit 2 **open drain** (the ICM-42686's
/// drive bit has the opposite sense). Polarity and mode can only be changed
/// while every INT1 source is disabled (17.23).
pub const INT1_CONFIG2: u8 = 0x18;
pub const INT1_HIGH_LATCHED_PUSH_PULL: u8 = 0x03;
/// Cleared by reading, which releases a latched INT1.
pub const INT1_STATUS0: u8 = 0x19;
/// The FIFO holds at least the threshold.
pub const INT_FIFO_THRESHOLD: u8 = 1 << 1;

/// Full scale in bits 6:4 (0 = ±32 g), rate in bits 3:0.
pub const ACCEL_CONFIG0: u8 = 0x1B;
/// Full scale in bits 7:4 (0 = ±4000 °/s), rate in bits 3:0.
pub const GYRO_CONFIG0: u8 = 0x1C;
/// 3.2 kHz at the largest range. There is no 1 kHz setting: the ICM-42686's code
/// for it, 6, is 800 Hz here.
pub const MAX_RANGE_3200_HZ: u8 = 0x04;

/// Mode in bits 7:6, depth in bits 5:0 (0x1F = 8 KB, allowed while the APEX
/// features are off, as after a reset). The depth changes in bypass only.
pub const FIFO_CONFIG0: u8 = 0x1D;
pub const FIFO_BYPASS_8K: u8 = 0x1F;
/// Stop-on-full: what is waiting is never overwritten. **Never stream mode**: there,
/// reading the last frame corrupts the ones after it until a flush (erratum
/// AN-000364, as cited by Zephyr and iNav), and this driver empties the FIFO.
pub const FIFO_STOP_ON_FULL_8K: u8 = 0x9F;
/// Threshold in frames, low byte then high: writing the high byte applies both.
pub const FIFO_THRESHOLD_LOW: u8 = 0x1E;
pub const FIFO_THRESHOLD_HIGH: u8 = 0x1F;
pub const FIFO_CONFIG2: u8 = 0x20;
pub const FIFO_FLUSH: u8 = 1 << 7;
/// Interrupt at or above the threshold, not only on reaching it. Changes in
/// bypass only.
pub const FIFO_AT_LEAST: u8 = 1 << 3;
/// Bit 3 20-bit data, bit 2 gyro, bit 1 accel, bit 0 sensors write to the FIFO:
/// set after the FIFO is on, cleared before it goes to bypass (17.32).
pub const FIFO_CONFIG3: u8 = 0x21;
pub const FIFO_ACCEL_GYRO: u8 = 0x06;
pub const FIFO_ACCEL_GYRO_ON: u8 = 0x07;

pub const WHO_AM_I: u8 = 0x72;
pub const WHO_AM_I_ICM45686: u8 = 0xE9;
/// Where the ICM-426xx family keeps its identity: read only to name a wrong part.
pub const WHO_AM_I_426XX: u8 = 0x75;

/// Indirect access: address high, address low and data from here in one burst,
/// at least 4 µs between accesses.
pub const IREG_ADDR: u8 = 0x7C;
pub const IREG_DATA: u8 = 0x7E;
pub const REG_MISC2: u8 = 0x7F;
pub const SOFT_RESET: u8 = 1 << 1;

/// Gyro anti-alias filter, bits 6:5; 2 = filter and interpolator on. Off after a
/// reset. Its coefficients are fixed, whatever the output rate (section 5), and
/// the datasheet doesn't give its cut-off. The interpolator is meant for an
/// external clock; it stays on because that is the setting PX4 flies.
pub const GYRO_SRC_CTRL: u16 = 0xA4A6;
pub const GYRO_SRC_MASK: u8 = 0b11 << 5;
pub const GYRO_SRC_FILTERED: u8 = 0b10 << 5;
/// Accel anti-alias filter, bits 1:0; as [`GYRO_SRC_CTRL`].
pub const ACCEL_SRC_CTRL: u16 = 0xA57B;
pub const ACCEL_SRC_MASK: u8 = 0b11;
pub const ACCEL_SRC_FILTERED: u8 = 0b10;
