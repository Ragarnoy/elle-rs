//! Unified event logging — single call site dispatches to defmt, RPC LogTopic, and ULog.
//!
//! Use the [`elle_event!`] macro to emit events. Each invocation:
//! 1. Calls the corresponding `defmt` macro (info!, warn!, etc.) → RTT ch0
//! 2. Sends `(level, code)` to [`EVENT_CHANNEL`] → consumed by `log_publisher_task` → RPC LogTopic
//! 3. Sends `(level, code)` to [`ULOG_EVENT_CHANNEL`] → consumed by `log_flight_data` → ULog flash
//!
//! Channels use `try_send` — if no consumer is running (feature not enabled), events are silently dropped.

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

// ---------------------------------------------------------------------------
// Channels
// ---------------------------------------------------------------------------

/// Events destined for the RPC LogTopic (consumed by `log_publisher_task`).
pub static EVENT_CHANNEL: Channel<CriticalSectionRawMutex, (u8, u16), 16> = Channel::new();

/// Events destined for ULog flash recording (consumed by `log_flight_data`).
pub static ULOG_EVENT_CHANNEL: Channel<CriticalSectionRawMutex, (u8, u16), 16> = Channel::new();

/// Enqueue an event to both channels. Drops silently if either channel is full.
#[inline]
pub fn send(level: u8, code: u16) {
    let _ = EVENT_CHANNEL.try_send((level, code));
    let _ = ULOG_EVENT_CHANNEL.try_send((level, code));
}

// ---------------------------------------------------------------------------
// Event code registry
// ---------------------------------------------------------------------------

// GNSS (1–9)
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_FIRST_FIX: u16 = 1;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_PERIODIC: u16 = 2;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_UART_ERROR: u16 = 3;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_CFG_NAK: u16 = 4;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_PVT_ACQUIRED: u16 = 5;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_NMEA_FALLBACK: u16 = 6;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_BAUD_SWITCHED: u16 = 7;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_BAUD_FALLBACK: u16 = 8;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_NO_DATA: u16 = 9;

// GNSS, continued (140–149) — the 1–9 block is full
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_CFG_TIMEOUT: u16 = 140;
#[cfg(feature = "gnss")]
pub(crate) const EVT_GNSS_CFG_PARTIAL: u16 = 141;

// Safety (10–19)
pub const EVT_MOTORS_ARMED: u16 = 10;
pub const EVT_MOTORS_DISARMED: u16 = 11;
pub const EVT_EMERGENCY_STOP: u16 = 12;
pub const EVT_RC_WARNING: u16 = 13;
pub const EVT_RC_SIGNAL_LOST: u16 = 14;
pub const EVT_RC_RESTORED: u16 = 15;
pub const EVT_KILL_ENGAGED: u16 = 16;
pub const EVT_KILL_RELEASED: u16 = 17;
/// RPC arm refused because the commanded throttle was not zero.
pub const EVT_ARM_REFUSED_THROTTLE: u16 = 18;

// CRSF telemetry (20–29)
pub(crate) const EVT_CRSF_TX_STARTED: u16 = 20;
pub(crate) const EVT_CRSF_TX_FIRST_SEC: u16 = 21;
pub(crate) const EVT_CRSF_TX_ERROR: u16 = 22;
pub(crate) const EVT_CRSF_TX_STATS: u16 = 23;

// ULog (30–39)
pub const EVT_ULOG_STARTED: u16 = 30;
pub const EVT_ULOG_INIT_FAILED: u16 = 31;
// 32 retired: "ULog not compiled in" (ULog is always compiled in now)
pub const EVT_ULOG_STOPPED: u16 = 33;
pub const EVT_ULOG_ERASED: u16 = 34;

// IMU / sensors (40–49)
pub(crate) const EVT_IMU_INIT_FAILED: u16 = 40;
pub(crate) const EVT_IMU_FIFO_OVERFLOW: u16 = 41;
pub(crate) const EVT_IMU_READ_ERRORS: u16 = 42;
pub(crate) const EVT_MAG_INIT_FAILED: u16 = 43;
pub(crate) const EVT_BARO_INIT_FAILED: u16 = 44;
/// Core1 fell behind and drained several queued IMU samples in one wake-up.
pub(crate) const EVT_IMU_CATCHUP: u16 = 45;
/// Boot-time gyro bias measured; the IMU now reports calibrated.
pub(crate) const EVT_GYRO_BIAS_DONE: u16 = 46;
/// No still window (or an implausible offset) at boot; flying with zero bias.
pub(crate) const EVT_GYRO_BIAS_FAILED: u16 = 47;
/// An I2C0 error: the bus is assumed stuck, so mag and baro are both disabled.
#[cfg(not(feature = "board-rev-b"))]
pub(crate) const EVT_I2C_BUS_FAILED: u16 = 48;
/// The magnetometer failed its saturation self-test at boot: it is not used.
pub(crate) const EVT_MAG_SELFTEST_FAILED: u16 = 49;

// CRSF receiver (50–59)
pub(crate) const EVT_CRSF_RX_FIRST_FRAME: u16 = 50;
pub(crate) const EVT_CRSF_RX_UART_ERROR: u16 = 51;

// Flash storage (60–69)
// 60 retired: ULog push to flash failed (ULog writes go to the SD card now)
pub(crate) const EVT_FLASH_ULOG_ERASE_FAILED: u16 = 61;
pub(crate) const EVT_FLASH_ULOG_WRITE_TIMEOUT: u16 = 62;
/// A flash-writing command arrived while armed and was refused: flash writes
/// pause Core 1 and block Core 0 (DShot included).
pub const EVT_FLASH_REFUSED_ARMED: u16 = 63;
/// A stored setting (PID gains, mag cal or level cal) was rejected, unreadable or
/// timed out at boot: running on its default.
pub const EVT_PROFILE_LOAD_FAILED: u16 = 64;
/// A stored setting was not removed from flash: it comes back at the next boot.
pub const EVT_PROFILE_CLEAR_FAILED: u16 = 65;
/// Mag cal flash save failed: in use until reboot (the 110–119 block is full).
pub const EVT_MAG_CAL_SAVE_FAILED: u16 = 66;

// Supervisor / system (70–79)
pub const EVT_CORE1_UNHEALTHY: u16 = 70;
pub const EVT_CORE1_RESTORED: u16 = 71;

// Flight state (80–89)
pub const EVT_ATTITUDE_STALE: u16 = 80;
pub const EVT_ULOG_RC_ON: u16 = 81;
// 82 retired: ULog RC switch off (recording runs until power-off, no RC switch)
/// The attitude controller is flying on a held sample: no new attitude for 2 ticks.
pub const EVT_ATTITUDE_HELD: u16 = 83;

// Autotune (90–99)
pub const EVT_AUTOTUNE_STARTED: u16 = 90;
pub const EVT_AUTOTUNE_COMPLETE: u16 = 91;
pub const EVT_AUTOTUNE_ABORTED: u16 = 92;
pub const EVT_AUTOTUNE_ESTOP: u16 = 93;
/// A finished autotune measurement failed its sanity checks (amplitude,
/// period or gain range); the original gains were restored.
pub const EVT_AUTOTUNE_REJECTED: u16 = 94;

// PID profile persistence (100–109)
pub const EVT_PID_SAVED: u16 = 100;
pub const EVT_PID_SAVE_FAILED: u16 = 101;
pub const EVT_PID_LOADED: u16 = 102;
pub const EVT_PID_LOAD_EMPTY: u16 = 103;
/// RPC PID gains refused: out of the range the flash loader accepts.
pub const EVT_PID_GAINS_REFUSED: u16 = 104;

// Magnetometer calibration and health (110–119)
pub const EVT_MAG_CAL_STARTED: u16 = 110;
pub const EVT_MAG_CAL_COMPLETE: u16 = 111;
pub const EVT_MAG_CAL_FAILED: u16 = 112;
pub const EVT_MAG_CAL_SAVED: u16 = 113;
pub const EVT_MAG_CAL_CLEARED: u16 = 114;
pub const EVT_MAG_CAL_LOADED: u16 = 115;
pub const EVT_MAG_CAL_LOAD_EMPTY: u16 = 116;
/// Corrected mag field implausible or stale for `MAG_DROP_S`. The AHRS stops
/// fusing it only with `MAG_GATE_ENFORCED` (off: reported only).
pub const EVT_MAG_DROPPED: u16 = 117;
/// The field is fit again after a 117 (`MAG_RESTORE_S` plausible).
pub const EVT_MAG_RESTORED: u16 = 118;
/// Single-sample mag spikes were replaced by the median (at most every 10 s).
pub const EVT_MAG_SPIKES: u16 = 119;

// Tap detection (120–129)
pub const EVT_DOUBLE_TAP: u16 = 120;
/// `tap-cal-lock` build: tap detection is off, the double-tap starts nothing
/// (once, at boot).
pub const EVT_TAP_CAL_LOCKED: u16 = 121;

// Heading hold (130–139)
pub const EVT_HEADING_HOLD_ENGAGED: u16 = 130;
pub const EVT_HEADING_HOLD_DISENGAGED: u16 = 131;
pub const EVT_HEADING_HOLD_TARGET_SET: u16 = 132;

// Level calibration (150–159) — IMU mounting offset
pub(crate) const EVT_LEVEL_CAL_STARTED: u16 = 150;
pub(crate) const EVT_LEVEL_CAL_COMPLETE: u16 = 151;
pub const EVT_LEVEL_CAL_FAILED_MOVING: u16 = 152;
pub(crate) const EVT_LEVEL_CAL_FAILED_TILTED: u16 = 153;
pub(crate) const EVT_LEVEL_CAL_SAVED: u16 = 154;
pub(crate) const EVT_LEVEL_CAL_SAVE_FAILED: u16 = 155;
pub(crate) const EVT_LEVEL_CAL_CLEARED: u16 = 156;
pub(crate) const EVT_LEVEL_CAL_LOADED: u16 = 157;
pub(crate) const EVT_LEVEL_CAL_LOAD_EMPTY: u16 = 158;

// ESC link (160–169) — bidirectional DShot replies. The side is in the code,
// since an event carries nothing else.
pub(crate) const EVT_ESC_LEFT_SILENT: u16 = 160;
pub(crate) const EVT_ESC_RIGHT_SILENT: u16 = 161;
pub(crate) const EVT_ESC_LEFT_RECONFIGURED: u16 = 162;
pub(crate) const EVT_ESC_RIGHT_RECONFIGURED: u16 = 163;
pub(crate) const EVT_ESC_LEFT_NO_EDT: u16 = 164;
pub(crate) const EVT_ESC_RIGHT_NO_EDT: u16 = 165;

// ESC configuration (170–179), proposal 0002.
/// Rebooting into ESC-config mode.
pub const EVT_ESC_CONFIG_ENTER: u16 = 170;
/// ESC-config mode refused (armed or an engine target not zero), or cancelled
/// (the ULog file still open after `ESC_REBOOT_SD_WAIT_MS`).
pub const EVT_ESC_CONFIG_REFUSED: u16 = 171;
/// Arming refused: this is an ESC-config boot (no engine output).
pub const EVT_ARM_REFUSED_ESC_CONFIG: u16 = 172;
/// Left ESC's bootloader answered the connect handshake.
pub const EVT_ESC_LEFT_CONNECTED: u16 = 173;
/// Right ESC's bootloader answered the connect handshake.
pub const EVT_ESC_RIGHT_CONNECTED: u16 = 174;
/// A settings write to the left ESC failed (NACK, CRC, no reply, verify).
pub const EVT_ESC_LEFT_WRITE_FAILED: u16 = 175;
/// A settings write to the right ESC failed (NACK, CRC, no reply, verify).
pub const EVT_ESC_RIGHT_WRITE_FAILED: u16 = 176;
/// A settings write was committed and read back identical.
pub const EVT_ESC_WRITE_OK: u16 = 177;
/// A flash-touching RPC (or level cal) refused: this is an ESC-config boot.
pub const EVT_FLASH_REFUSED_ESC_CONFIG: u16 = 178;

// Board revision (180–189), proposal 0013.
/// This build may not arm (`ARMING_ALLOWED`: rev B, bench gates not passed). At
/// boot, and at every refused arm.
pub const EVT_ARM_LOCKED_BOARD: u16 = 180;
// 181 reserved, never sent: an image that stops at boot because the flash chip is
// too small (`board_check`) runs nothing that could send it.
/// The IMU does not deliver samples at the rate the AHRS integrates at: the boot
/// stops there (rev B).
pub const EVT_IMU_RATE_WRONG: u16 = 182;
/// The second IMU (U6) did not answer at boot. Nothing uses it yet (rev B).
pub const EVT_IMU2_MISSING: u16 = 183;
/// The IMU marked samples invalid (rev B). They are left out; without any gyro, the
/// rate from before stands in for up to 50 ms, then the attitude stops (event 42).
/// At most one a second.
pub const EVT_IMU_SAMPLES_INVALID: u16 = 184;
/// Rev B: mag and barometer each drop out alone, instead of event 48. The barometer
/// had an I2C error, reset itself or stopped converting; tried again every 2 s.
pub const EVT_BARO_LOST: u16 = 185;
/// The barometer works again, or for the first time (rev B).
pub const EVT_BARO_BACK: u16 = 186;
/// The mag had an I2C error or its reading froze: the AHRS runs 6-DOF. Tried again
/// every 2 s, **only while disarmed** (rev B).
pub const EVT_MAG_LOST: u16 = 187;
/// The mag works again, or for the first time (rev B).
pub const EVT_MAG_BACK: u16 = 188;

// ---------------------------------------------------------------------------
// Macro
// ---------------------------------------------------------------------------

/// Unified event macro — dispatches to defmt + EVENT_CHANNEL + ULOG_EVENT_CHANNEL.
///
/// ```ignore
/// elle_event!(info, EVT_MOTORS_ARMED, "Motors ARMED via RPC");
/// elle_event!(warn, EVT_GNSS_UART_ERROR, "GNSS UART error (total={})", count);
/// ```
#[macro_export]
macro_rules! elle_event {
    (trace, $code:expr, $($arg:tt)*) => {{
        defmt::trace!($($arg)*);
        $crate::event::send(0, $code);
    }};
    (debug, $code:expr, $($arg:tt)*) => {{
        defmt::debug!($($arg)*);
        $crate::event::send(1, $code);
    }};
    (info, $code:expr, $($arg:tt)*) => {{
        defmt::info!($($arg)*);
        $crate::event::send(2, $code);
    }};
    (warn, $code:expr, $($arg:tt)*) => {{
        defmt::warn!($($arg)*);
        $crate::event::send(3, $code);
    }};
    (error, $code:expr, $($arg:tt)*) => {{
        defmt::error!($($arg)*);
        $crate::event::send(4, $code);
    }};
}
