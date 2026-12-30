//! The registers this driver uses.
//!
//! TDK's datasheet (DS-000577) was **not** available when this was written.
//! Every value was read in two independent drivers that agree, TDK's own Linux
//! driver (`inv_icm45600`) and PX4's (`icm45686`), except where a comment names
//! the one source it has. Check those against the datasheet first.

/// Address flag of a read.
pub const READ: u8 = 0x80;

/// Gyro mode in bits 3:2, accel mode in bits 1:0; 3 = low noise, 0 = off.
pub const PWR_MGMT0: u8 = 0x10;
pub const PWR_LOW_NOISE: u8 = 0x0F;
/// Frames (not bytes) in the FIFO, little-endian over 0x12 and 0x13.
pub const FIFO_COUNT: u8 = 0x12;
pub const FIFO_DATA: u8 = 0x14;

/// What raises INT1; same bits as [`INT1_STATUS0`].
pub const INT1_CONFIG0: u8 = 0x16;
/// Bit 0 active high, bit 1 latched, bit 2 **open drain** (the ICM-42686's
/// drive bit has the opposite sense).
pub const INT1_CONFIG2: u8 = 0x18;
pub const INT1_HIGH_LATCHED_PUSH_PULL: u8 = 0x03;
/// Reading it releases a latched INT1 (Linux).
pub const INT1_STATUS0: u8 = 0x19;
/// The FIFO holds at least the threshold. Used instead of data-ready (bit 2),
/// as both sources do: nothing says a frame is already in the FIFO when
/// data-ready rises, and if it isn't, every read is one sample late.
pub const INT_FIFO_THRESHOLD: u8 = 1 << 1;
pub const INT_FIFO_FULL: u8 = 1 << 0;

/// Full scale in bits 6:4 (0 = ±32 g), rate in bits 3:0.
pub const ACCEL_CONFIG0: u8 = 0x1B;
/// Full scale in bits 7:4 (0 = ±4000 °/s), rate in bits 3:0.
pub const GYRO_CONFIG0: u8 = 0x1C;
/// 800 Hz at the largest range. There is no 1 kHz setting: the ICM-42686's
/// code for 1 kHz is this same 6.
pub const MAX_RANGE_800_HZ: u8 = 0x06;

/// Mode in bits 7:6, depth in bits 5:0 (0x1F = 8 KB).
pub const FIFO_CONFIG0: u8 = 0x1D;
pub const FIFO_BYPASS_8K: u8 = 0x1F;
/// Stop-on-full, as PX4. Linux uses stream mode, where the last frame counted
/// is reported to be unsafe to read.
pub const FIFO_STOP_ON_FULL_8K: u8 = 0x9F;
/// Threshold in frames, low byte then high: PX4 says writing the high byte is
/// what applies both.
pub const FIFO_THRESHOLD_LOW: u8 = 0x1E;
pub const FIFO_THRESHOLD_HIGH: u8 = 0x1F;
pub const FIFO_CONFIG2: u8 = 0x20;
/// Linux only; PX4 empties the FIFO by going through bypass. [`super`] does both.
pub const FIFO_FLUSH: u8 = 1 << 7;
/// Interrupt at or above the threshold, not only on reaching it.
pub const FIFO_AT_LEAST: u8 = 1 << 3;
/// Bit 3 20-bit data, bit 2 gyro, bit 1 accel, bit 0 FIFO on.
pub const FIFO_CONFIG3: u8 = 0x21;
pub const FIFO_ACCEL_GYRO: u8 = 0x06;
pub const FIFO_ACCEL_GYRO_ON: u8 = 0x07;
/// Bit 2 compression (off), bit 1 timestamp in the frame.
pub const FIFO_CONFIG4: u8 = 0x22;
pub const FIFO_TIMESTAMP: u8 = 0x02;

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

/// Gyro anti-alias filter, bits 6:5; 2 = filter and interpolator on. Off after
/// a reset, so the rate would be the bare ADC decimated and motor vibration
/// would fold into the control band. **PX4 only**; Linux leaves it at reset.
pub const GYRO_SRC_CTRL: u16 = 0xA4A6;
pub const GYRO_SRC_MASK: u8 = 0b11 << 5;
pub const GYRO_SRC_FILTERED: u8 = 0b10 << 5;
/// Accel anti-alias filter, bits 1:0; as [`GYRO_SRC_CTRL`]. **PX4 only.**
pub const ACCEL_SRC_CTRL: u16 = 0xA57B;
pub const ACCEL_SRC_MASK: u8 = 0b11;
pub const ACCEL_SRC_FILTERED: u8 = 0b10;
