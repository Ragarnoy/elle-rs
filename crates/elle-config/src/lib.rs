#![no_std]

pub mod flash_map;
pub mod lut;
pub mod profile;

// Re-export LUT functions for easy access
pub use lut::*;

/// Whether this build is for the rev B board (`board-rev-b`); rev A otherwise.
pub const BOARD_REV_B: bool = cfg!(feature = "board-rev-b");

/// Whether this build may arm at all. Not on rev B until its bench gates have
/// passed (proposal 0013): its IMU axes, sensors and flash are unproven.
pub const ARMING_ALLOWED: bool = !BOARD_REV_B;

/// Flash layout of the board this build is for.
pub const FLASH_MAP: flash_map::FlashMap = if BOARD_REV_B {
    flash_map::REV_B
} else {
    flash_map::REV_A
};

// Platform identification (used for ULog ver_hw, etc.)
#[cfg(not(feature = "platform-dart"))]
pub const PLATFORM_NAME: &str = if BOARD_REV_B {
    "RP2350-XFly-Eagle-B"
} else {
    "RP2350-XFly-Eagle"
};
#[cfg(feature = "platform-dart")]
pub const PLATFORM_NAME: &str = if BOARD_REV_B {
    "RP2350-Elle-Dart-B"
} else {
    "RP2350-Elle-Dart"
};

// PWM timing parameters
/// Elevon PWM frame: 200 Hz. Both airframes use digital servos; analog servos
/// need 20_000 (50 Hz) and can jitter or overheat above it. The frame bounds
/// output latency: a new command reaches the servo at the next frame boundary.
pub const REFRESH_INTERVAL_US: u32 = 5_000;

// Servo range (standard 1000-2000μs)
pub const SERVO_MIN_PULSE_US: u32 = 1_000;
pub const SERVO_MAX_PULSE_US: u32 = 2_000;
const SERVO_CENTER_US: u32 = 1_500;

// ESC range
pub const ENGINE_MIN_PULSE_US: u32 = 1_000; // Absolute minimum (motors off)
const ENGINE_START_PULSE_US: u32 = 1_150; // Actual point where motors start spinning
pub const ENGINE_MAX_PULSE_US: u32 = 1_600; // Maximum throttle

// Throttle curve
const THROTTLE_DEADZONE: u32 = 200; // RC values 0-200 = motors off
const THROTTLE_START_POINT: u32 = 300; // RC value where motors start

// Arming parameters
/// RC throttle (0-2047) at which the stick counts as "high" (~30 %); a return to
/// zero thrust then arms. Booting with the stick low doesn't arm. It is a level,
/// not a movement: a stick still above it after a disarm, a restored link or
/// a kill-switch release arms when lowered, and a kill engaged while disarmed keeps
/// a "high" already seen, so its release can arm. In Manual the raw stick is
/// compared; Stabilized and AltitudeHold compare the throttle curve's output, which
/// gives a lower "high" and arms with thrust commanded just above the deadzone.
/// See Known hazards in docs/OPERATIONS.md.
pub const ARM_THROTTLE_HIGH_RAW: u16 = 614;
pub const ARM_DURATION_MS: u32 = 2_000; // Hold at min for 2 seconds during init

// DShot configuration
pub const DSHOT_THROTTLE_MAX: u16 = 1999;
/// DShot send loop period (1 kHz).
pub const DSHOT_LOOP_PERIOD_US: u64 = 1_000;
/// Shortest gap between two DShot frames on one line. A bidirectional DShot300
/// frame takes ~140 µs (TX, turnaround, reply); pushing the next one earlier cuts
/// the first off on the wire (embassy-dshot issue #8), and the ESC can read the
/// splice as a beep command or a throttle pulse.
pub const DSHOT_MIN_FRAME_GAP_US: u64 = 200;
const _: () = assert!(DSHOT_MIN_FRAME_GAP_US < DSHOT_LOOP_PERIOD_US);
/// Arm/disarm beeps (`elle_control::beep`). A beep is a burst of DShot beep
/// commands, which take the frame slot a throttle or stop frame would have used,
/// so one is only ever played with both targets at zero and both engines at rest,
/// and is cancelled the moment a target goes non-zero. A disarm therefore sends
/// MotorStop on the next frame and beeps once the engines have spun down.
/// An engine is at rest below this eRPM (telemetry at MotorStop reads 0).
pub const BEEP_AT_REST_ERPM: u32 = 2_000;
/// Without valid telemetry, an engine counts as at rest this long after its target
/// went to zero.
pub const BEEP_SPINDOWN_FALLBACK_MS: u64 = 2_000;
/// A requested beep not started within this long is dropped.
pub const BEEP_MAX_WAIT_MS: u64 = 4_000;
/// Gap between the disarm beep's two bursts.
pub const BEEP_GAP_MS: u64 = 100;
const _: () = assert!(BEEP_SPINDOWN_FALLBACK_MS < BEEP_MAX_WAIT_MS);
/// After the last beep frame, an ESC that does not answer a telemetry request is
/// not counted as silent for this long: AM32 does not reply while it plays a
/// tone, and its DShot tunes 3 and 4 outlast `ESC_SILENT_FRAMES` (bench: false
/// events 160/161, then a reconfigure 162/163, after each).
pub const BEEP_ESC_QUIET_MS: u64 = 2_000;
/// Consecutive unanswered telemetry requests (~1 per ms) before an ESC counts as
/// silent (lost power or restarted). When it answers again it is sent the boot
/// configuration (spin direction, extended telemetry) again.
pub const ESC_SILENT_FRAMES: u32 = 100;
/// Answered frames (~1 per ms) an ESC that (re)appeared must stay stopped and
/// answering before it is sent its configuration: a restarted ESC plays its
/// startup tones and arms first.
pub const ESC_RECONFIGURE_SETTLE_FRAMES: u32 = 1_000;
/// Answered frames (~1 per ms) without any extended-telemetry frame before the
/// ESC's configuration counts as lost and is re-sent (while stopped). An ESC
/// answers with eRPM whether or not EDT is on, so EDT frames are the only
/// evidence the configuration (EDT enable, spin direction) took.
pub const ESC_EDT_CONFIRM_FRAMES: u32 = 5_000;
/// Configuration re-sends for missing EDT before giving up (event 164/165).
pub const ESC_EDT_MAX_RETRIES: u8 = 5;

// RC parameters (protocol-independent, values in 0–2047 range)
pub const RC_WARNING_MS: u64 = 200;
pub const RC_TIMEOUT_MS: u64 = 300;
const RC_CENTER: u16 = 1024; // CRSF center 992 scaled to 0–2047

// Control loop timing parameters
/// Control loop period: the single source of truth for loop timing. The rate
/// and the PID/autotune dt are derived from it so they cannot disagree (they
/// once did: a "77 Hz" rate gave a 12 ms ticker while dt stayed 0.013).
/// 5 ms: matches the 200 Hz elevon PWM frame (`REFRESH_INTERVAL_US`), so every
/// command reaches the servos.
pub const CONTROL_LOOP_PERIOD_MS: u64 = 5;
pub const CONTROL_LOOP_FREQUENCY_HZ: u32 = (1000 / CONTROL_LOOP_PERIOD_MS) as u32; // 200
pub const CONTROL_LOOP_DT: f32 = CONTROL_LOOP_PERIOD_MS as f32 / 1000.0;
// The integer frequency (tick counts, divisors) must be exact.
const _: () = assert!(1000 % CONTROL_LOOP_PERIOD_MS == 0);
/// IMU sample rate. The only literal: the AHRS step and everything counted in
/// samples derive from it.
///
/// Rev B's ICM-45686 has no 1 kHz setting; 800 Hz gives 4 samples per tick.
pub const IMU_UPDATE_FREQUENCY_HZ: u32 = if BOARD_REV_B { 800 } else { 1000 };
/// ICM-42686 full-scale ranges as its driver configures them (icm426xx
/// `ICM42686`): they fix the scale from 20-bit FIFO integers to physical units,
/// which the raw IMU capture (`elle_control::imu_raw`) reproduces.
pub const IMU_GYRO_FULL_SCALE_DPS: f32 = 4000.0;
pub const IMU_ACCEL_FULL_SCALE_G: f32 = 32.0;

// ULog sub-sampling divisors (relative to CONTROL_LOOP_FREQUENCY_HZ), derived so
// the recorded rates don't change with the loop rate.
pub const ULOG_STATUS_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 8; // 8 Hz (also the loop_stages window)
/// `attitude_data` at the full loop rate, except in `imu-raw-log` builds, where
/// a replay regenerates it from the raw samples and 50 Hz is enough to check
/// that the replay matches.
#[cfg(not(feature = "imu-raw-log"))]
pub const ULOG_ATTITUDE_DIVISOR: u32 = 1;
#[cfg(feature = "imu-raw-log")]
pub const ULOG_ATTITUDE_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 50; // 50 Hz
pub const ULOG_MAG_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 10; // 10 Hz
pub const ULOG_BARO_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 5; // 5 Hz
// Pilot commands and engine telemetry change slowly, so they log at 100 Hz while
// attitude and controller stay at the full loop rate. At 200 Hz everything
// full-rate came to ~40 kB/s and the SD card fell behind in a slow phase
// (LOG_0065: 37 dropouts, 1.4 s lost); this brings it to ~30 kB/s.
pub const ULOG_COMMANDS_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 100; // 100 Hz
pub const ULOG_ENGINE_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 100; // 100 Hz
const _: () = assert!(ULOG_COMMANDS_DIVISOR >= 1 && ULOG_ENGINE_DIVISOR >= 1);
pub const ULOG_ESC_HEALTH_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ; // ~1 Hz
pub const ULOG_CORE1_LOAD_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ; // ~1 Hz window
pub const STALE_EVENT_DRAIN_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ; // ~1 Hz

/// Ticks between choices of the status LED pattern (50 ms). Short enough to show
/// the link warning, which lasts 100 ms before the link counts as lost; the
/// pattern is only sent when it changes.
pub const LED_UPDATE_INTERVAL: u32 = CONTROL_LOOP_FREQUENCY_HZ / 20;
const _: () = assert!(LED_UPDATE_INTERVAL >= 1);

// Performance log interval
pub const PERF_LOG_INTERVAL: u32 = CONTROL_LOOP_FREQUENCY_HZ * 10; // ~10s

// GNSS error log throttling
pub const GNSS_ERROR_LOG_INITIAL: u32 = 3; // Log first N errors
pub const GNSS_ERROR_LOG_INTERVAL: u32 = 1000; // Then every Nth error

// Flight control channel mapping (0-indexed)
pub const ROLL_CH: usize = 0; // Aileron/roll input
pub const PITCH_CH: usize = 1; // Elevator/pitch input
pub const THROTTLE_CH: usize = 2; // Engine throttle
pub const YAW_CH: usize = 3; // Rudder/yaw input

// Channel inversion (sign flip for reversed servo/engine direction)
pub const PITCH_INVERT: f32 = -1.0;
pub const ROLL_INVERT: f32 = 1.0;
pub const YAW_INVERT: f32 = -1.0;

// Elevon mixing parameters
pub const ELEVON_PITCH_GAIN: f32 = 1.0; // How much pitch affects elevons
pub const ELEVON_ROLL_GAIN: f32 = 1.0; // How much roll affects elevons
#[cfg(not(feature = "platform-dart"))]
pub const YAW_TO_DIFF_GAIN: f32 = 1.0; // How much yaw affects differential thrust
#[cfg(feature = "platform-dart")]
pub const YAW_TO_DIFF_GAIN: f32 = 0.0; // Single engine — no yaw via differential thrust
pub const YAW_TO_ELEVON_GAIN: f32 = 0.1; // Small yaw contribution to elevons for coordination

// Yaw damper (`elle_control::yaw_damper`, docs/changes/0001-eagle-yaw-damper.md):
// washed-out yaw rate → differential thrust, Stabilized and AltitudeHold only.
/// Normalized differential-thrust yaw command per rad/s of washed-out yaw rate.
/// 0 = off. Stays 0 on the eagle until a flight log shows a lightly damped
/// Dutch roll (the proposal's gate 1); the dart has no differential thrust.
#[cfg(not(feature = "platform-dart"))]
pub const YAW_DAMPER_GAIN: f32 = 0.0;
#[cfg(feature = "platform-dart")]
pub const YAW_DAMPER_GAIN: f32 = 0.0;
/// Washout (high-pass) time constant: the damper fades out of a steady turn,
/// whose yaw rate is constant, over a few of these.
pub const YAW_DAMPER_WASHOUT_S: f32 = 1.0;
/// Largest damper command, normalized yaw (1.0 = full stick = 20 % differential).
/// Leaves the pilot's stick at least half the range.
pub const YAW_DAMPER_MAX: f32 = 0.5;

// IMU parameters
pub const IMU_I2C_FREQ: u32 = 400_000; // 400kHz I2C fast mode (MMC5616WA + BMP390)
pub const IMU_MAX_AGE_MS: u64 = 100; // Max age for valid attitude data

/// The control tick is phase-locked to the elevon PWM: each tick starts this
/// long before a PWM wrap, so the pulses it writes latch at that wrap instead of
/// anywhere 0–5 ms later. It covers the ideal tick to the PWM write: ~0.2 ms
/// typical, ~0.8 ms for the slowest intake + update seen, plus up to ~1 ms of
/// late tick start (LOG_0065). A write after the wrap waits one more frame;
/// ULog `controller.pwm_counter_us` shows those as small values.
pub const CONTROL_PWM_LEAD_US: u64 = 1_500;
const _: () = assert!(CONTROL_PWM_LEAD_US < REFRESH_INTERVAL_US as u64);
// The lock holds only while the tick and the PWM frame have the same period.
const _: () = assert!(CONTROL_LOOP_PERIOD_MS * 1000 == REFRESH_INTERVAL_US as u64);
/// How long the controller keeps flying on the last attitude sample when no new
/// one arrives. Core 1 publishes every 1 ms (longest wake seen 0.9 ms), so 20 ms
/// (4 control ticks) only runs out when the IMU has really stopped; then the
/// attitude controller falls back to the pilot's inputs (events 83, then 80).
pub const ATTITUDE_HOLD_MAX_MS: u64 = 20;
const _: () = assert!(ATTITUDE_HOLD_MAX_MS <= IMU_MAX_AGE_MS);
const _: () = assert!(ATTITUDE_HOLD_MAX_MS >= 2 * CONTROL_LOOP_PERIOD_MS);
pub const IMU_CALIBRATION_TIMEOUT_S: u64 = 120; // Calibration timeout

// IMU SPI parameters (ICM-42686-P)
pub const IMU_SPI_FREQ: u32 = 8_000_000; // 8 MHz SPI clock (ICM-42686-P rated to 24 MHz reads)
/// The fixed step the AHRS integrates over: one IMU sample.
pub const AHRS_SAMPLE_PERIOD_US: u64 = 1_000_000 / IMU_UPDATE_FREQUENCY_HZ as u64;
const _: () = assert!(AHRS_SAMPLE_PERIOD_US * IMU_UPDATE_FREQUENCY_HZ as u64 == 1_000_000);
/// Madgwick AHRS filter gain (higher = faster convergence, more noise)
pub const AHRS_BETA: f32 = 0.033;
/// How the AHRS removes the aircraft's own acceleration from the accel before
/// fusing it (`elle_control::attitude`). Without it a sustained coordinated
/// turn is slowly "levelled": the accel points through the belly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AhrsTurnComp {
    /// Not at all (every build so far).
    Off = 0,
    /// Centripetal term: gyro rate × GNSS ground speed along the nose. Good in
    /// calm air; off by ω × wind in wind (ground speed is not airspeed).
    Centripetal = 1,
    /// Kinematic acceleration from the GNSS velocity change between fixes,
    /// rotated into the body. Wind-proof; 5 Hz and delayed by the receiver.
    GnssAccel = 2,
}

/// Turn compensation mode. `Off` until replayed flight data (`elle-replay
/// --compare`, TEST_PLAN Part 7) shows which mode helps on this aircraft.
pub const AHRS_TURN_COMP: AhrsTurnComp = AhrsTurnComp::Off;
/// Below this GNSS ground speed there is no turn compensation, m/s.
pub const AHRS_TURN_COMP_MIN_SPEED_MS: f32 = 6.0;
/// A GNSS solution older than this is not used for turn compensation, ms.
pub const AHRS_TURN_COMP_MAX_AGE_MS: u32 = 300;
/// Turn compensation fades in and out over this long, s (no step in attitude).
pub const AHRS_TURN_COMP_RAMP_S: f32 = 1.0;
/// Accel gate: the AHRS skips the accel (gyro-only update) while the low-passed
/// accel magnitude is further than this from 1 g. `None` = never skip.
pub const AHRS_ACCEL_GATE_G: Option<f32> = None;
/// Shape of the accel gate: `false` skips the accel outright beyond the
/// threshold; `true` scales the AHRS gain β linearly from full at 1 g to zero
/// at the threshold (smooth weighting). Only matters with `AHRS_ACCEL_GATE_G`
/// set. A replay does not read this from the log: it uses the build's value.
pub const AHRS_ACCEL_GATE_SMOOTH: bool = false;
/// Corner of the low-pass on the accel magnitude the gate reads, Hz: well
/// below motor vibration, so that does not trip it.
pub const AHRS_ACCEL_GATE_LPF_HZ: f32 = 5.0;
const _: () = assert!(AHRS_TURN_COMP_MIN_SPEED_MS > 0.0 && AHRS_TURN_COMP_RAMP_S > 0.0);
/// Corner of the 2nd-order Butterworth low-pass on the gyro rates handed to the
/// attitude PID, run at the 1 kHz IMU rate. Engine vibration (eagle EDFs:
/// 20-30 deg/s of roll-rate noise at 7-9k rpm) otherwise aliases into the
/// 200 Hz loop and moves the elevons. 30 Hz keeps the 5-8 Hz control band
/// within ~4 % and costs ~7 ms of group delay. Size it from an `imu-raw-log`
/// capture.
pub const GYRO_RATE_LPF_HZ: f32 = 30.0;
/// Magnetometer read interval in IMU ticks (10 Hz)
pub const MAG_READ_INTERVAL_TICKS: u32 = IMU_UPDATE_FREQUENCY_HZ / 10;
/// MMC5616WA continuous-mode rate. At the default bandwidth (BW=00, 6.6 ms)
/// with automatic SET/RESET the datasheet maximum is 75 Hz. Kept well above the
/// read rate so every read gets a fresh sample (≤ 20 ms old).
pub const MAG_ODR_HZ: u8 = 50;
const _: () = assert!(MAG_ODR_HZ >= 1 && MAG_ODR_HZ <= 75);
const _: () = assert!(
    MAG_ODR_HZ as u32 * MAG_READ_INTERVAL_TICKS >= 2 * IMU_UPDATE_FREQUENCY_HZ,
    "MAG_ODR_HZ must be at least twice the mag read rate"
);
/// Magnetometer reads per second (10 Hz).
pub const MAG_READ_HZ: f32 = IMU_UPDATE_FREQUENCY_HZ as f32 / MAG_READ_INTERVAL_TICKS as f32;
/// MMC5616WA sensitivity in 20-bit mode (datasheet p2). Tied to the driver's
/// constant by an assert in `elle-hardware`.
pub const MAG_COUNTS_PER_GAUSS: f32 = 16384.0;
/// Plausible magnitude of the offset-corrected field, gauss. The earth's field
/// is 0.25–0.65 G everywhere; outside this band the reading is dominated by
/// something on the airframe and fusing it would steer yaw to that instead.
pub const MAG_FIELD_MIN_G: f32 = 0.15;
pub const MAG_FIELD_MAX_G: f32 = 0.85;
/// How long the field must read implausible (or stale) before the AHRS stops
/// fusing it, and plausible again before fusing resumes. Resuming is slow on
/// purpose: Madgwick then swings yaw toward the mag heading, which heading hold
/// sees as a heading change.
pub const MAG_DROP_S: f32 = 0.5;
pub const MAG_RESTORE_S: f32 = 5.0;
/// Whether the AHRS stops fusing the mag while `MagHealth` finds the field
/// implausible or stale. Off: the verdict is only reported (events 117/118),
/// and the mag is fused as before. On the dart's older flight logs the
/// corrected field leaves the plausible band for 30–40 % of armed time
/// (engine fields), so enforcing it changes the estimator in flight; that
/// waits for a proposal backed by logs with these events in them.
pub const MAG_GATE_ENFORCED: bool = false;
/// Identical raw readings for this long mean the sensor stopped converting.
/// 20-bit readings never repeat exactly while it converts.
pub const MAG_STALE_S: f32 = 2.0;
/// A reading this far (counts, any axis) from the median of it and its two
/// neighbours is a spike and is replaced by that median. Eagle logs show
/// single-sample jumps of ~(0, +5000, -6000) counts on 2–3 % of reads.
pub const MAG_SPIKE_COUNTS: f32 = 2000.0;
/// Readings collected per hard-iron calibration (~30 s).
pub const MAG_CAL_SAMPLES: u32 = 300;
/// Smallest per-axis span a calibration accepts, counts: proof of rotation.
/// The dart's good calibrations spanned 5 976–13 955 counts on their least
/// covered axis.
pub const MAG_CAL_MIN_SPAN_COUNTS: f32 = 5000.0;
const _: () = assert!(MAG_FIELD_MIN_G > 0.0 && MAG_FIELD_MIN_G < MAG_FIELD_MAX_G);
const _: () = assert!(MAG_DROP_S > 0.0 && MAG_RESTORE_S >= MAG_DROP_S && MAG_STALE_S > 0.0);
const _: () = assert!(MAG_CAL_SAMPLES >= 10 && MAG_CAL_SAMPLES <= u16::MAX as u32);
/// How long a lost mag or barometer is left alone before the next attempt to start
/// it (rev B, proposal 0013). An attempt holds up the other sensor for up to 0.2 s.
pub const I2C_RETRY_MS: u64 = 2000;
const _: () = assert!(I2C_RETRY_MS >= 1000);
/// Barometer read interval in IMU ticks (20 Hz)
pub const BARO_READ_INTERVAL_TICKS: u32 = IMU_UPDATE_FREQUENCY_HZ / 20;
/// Most IMU FIFO samples fused per DATA_RDY wake-up (~250 µs each). Bounds how
/// long a catch-up can hold off Core1 housekeeping; a larger backlog drains
/// over the following wake-ups.
pub const IMU_MAX_DRAIN: u32 = 32;

// Supervisor parameters
pub const WATCHDOG_TIMEOUT_MS: u64 = 500; // Hardware watchdog timeout
/// Watchdog budget the flash manager sets before each request: flash ops pause
/// Core 1 and block Core 0, so the control loop cannot feed the watchdog until
/// they finish. Covers the slowest request (a multi-sector profile erase).
pub const FLASH_OP_WATCHDOG_MS: u64 = 6_000;
pub const CORE1_HEALTH_TIMEOUT_MS: u64 = 2000; // Core 1 health check timeout

// ESC configuration mode (proposal 0002)
/// Watchdog scratch 0 holds this, and scratch 1 its complement, across the
/// reboot into ESC-config mode ("ESCC"). Scratch 4–7 are left to the bootrom.
pub const ESC_CONFIG_MAGIC: u32 = 0x4553_4343;
/// Longest one ESC operation may take before its RPC answers `NoReply`. A
/// 192-byte write with its read-back takes ~0.35 s; with every esc-session retry
/// spent (`Timing::default()`: 3 retries of each step) it reaches ~2.1 s. The
/// host waits `ESC_HOST_TIMEOUT_MS` for the answer.
pub const ESC_OP_TIMEOUT_MS: u64 = 4_000;
/// How long the host waits for an ESC RPC (`elle-rpc-host`): above
/// `ESC_OP_TIMEOUT_MS`, so the firmware's own `NoReply` arrives first.
pub const ESC_HOST_TIMEOUT_MS: u64 = 5_000;
/// While an ESC operation holds the RPC server, the handler stamps the host
/// link this often, so the RPC failsafe (300 ms) does not trip on a host that
/// is waiting for the answer.
pub const ESC_HOST_STAMP_MS: u64 = 100;
/// Delay between accepting a mode switch and the reboot, so the RPC answer and
/// the event reach the host first.
pub const ESC_REBOOT_DELAY_MS: u64 = 200;
/// Bytes of the AM32 settings structure (asserted equal to esc-config-icd's
/// and esc-protocol's where those are used).
pub const ESC_EEPROM_SIZE: usize = 192;
/// Settings byte the AM32 bootloader overwrites with its own version on every
/// write at the EEPROM base; the write verify skips it.
pub const ESC_BOOTLOADER_VERSION_OFFSET: usize = 2;
const _: () = assert!(ESC_BOOTLOADER_VERSION_OFFSET < ESC_EEPROM_SIZE);
/// After `ESC_REBOOT_DELAY_MS`, how much longer the mode-switch reboot waits
/// for the SD writer to close the ULog file before the switch is cancelled (171).
pub const ESC_REBOOT_SD_WAIT_MS: u64 = 2_000;
const _: () = assert!(ESC_HOST_STAMP_MS < RC_WARNING_MS);
const _: () = assert!(ESC_OP_TIMEOUT_MS < ESC_HOST_TIMEOUT_MS);

// Eagle: was left 100 / right -50 (75 us nose-up, 25 us left roll). In level
// Stabilized flight LOG_0082 held ~100 us nose-down and ~50 us left roll in
// every phase, gliding included; that moved both neutrals there (left 50,
// right 100). The linkages have since changed and both elevons sat low at
// those neutrals (right ~7 mm). Both are now set flush by eye on the flight
// build: left 150, right -100. An RPC-build sweep with `direct elevon` had
// suggested ~-150 on the right. Round A checks the flown neutral again.
// 2026-12-04, new servos (horns centred and glued at the old neutrals), zeroed
// on the bench with the servo-zeroing skill, each side approached from above:
// left 150 -> 100 (flush at 1599 us; from below it settles ~5 us high), right
// -100 unchanged (flush at 1401 us from both sides). No binding at +-100.
#[cfg(not(feature = "platform-dart"))]
pub const ELEVON_LEFT_TRIM_US: i32 = 100; // + raises left elevon
#[cfg(not(feature = "platform-dart"))]
pub const ELEVON_RIGHT_TRIM_US: i32 = -100; // + lowers right elevon

// Dart: +50 us nose-up on both (left +, right - on the output pulse) on top of
// the original 5 us left. Airborne, LOG_0052 needed ~20 us nose-up above 60 %
// throttle, ~75 at 30-60 % and ~165 below 30 % (docs/DART_PID.md); the ~257 us
// behind the earlier +95 included time on the ground.
#[cfg(feature = "platform-dart")]
pub const ELEVON_LEFT_TRIM_US: i32 = 55; // Raises left elevon
#[cfg(feature = "platform-dart")]
pub const ELEVON_RIGHT_TRIM_US: i32 = -50; // Raises right elevon

// Individual servo center positions after trim
pub const ELEVON_LEFT_CENTER_US: u32 = (SERVO_CENTER_US as i32 + ELEVON_LEFT_TRIM_US) as u32;
pub const ELEVON_RIGHT_CENTER_US: u32 = (SERVO_CENTER_US as i32 + ELEVON_RIGHT_TRIM_US) as u32;

// Safety bounds for trim values
pub const MAX_TRIM_US: i32 = 150; // Maximum trim adjustment

/// Half the servo range: one unit of mixer output in µs.
const SERVO_HALF_RANGE_US: f32 = (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) as f32 / 2.0;

// Mixer-output range each elevon can reach once its trim is added and the pulse
// is clamped to the servo range. With mixer output m in [-1, 1]:
//   left pulse  = 1500 + 500·m + left trim
//   right pulse = 1500 - 500·m + right trim   (the right servo is inverted)
// so a trim moves one end of the range inside ±1, where the pulse stops at its
// clamp. The mixer limits and judges saturation here, so anti-windup sees the
// stop where the servo actually reaches it (eagle: left 0.8, right 0.8).
pub const ELEVON_LEFT_MIX_MAX: f32 =
    (1.0 - ELEVON_LEFT_TRIM_US as f32 / SERVO_HALF_RANGE_US).min(1.0);
pub const ELEVON_LEFT_MIX_MIN: f32 =
    (-1.0 - ELEVON_LEFT_TRIM_US as f32 / SERVO_HALF_RANGE_US).max(-1.0);
pub const ELEVON_RIGHT_MIX_MAX: f32 =
    (1.0 + ELEVON_RIGHT_TRIM_US as f32 / SERVO_HALF_RANGE_US).min(1.0);
pub const ELEVON_RIGHT_MIX_MIN: f32 =
    (-1.0 + ELEVON_RIGHT_TRIM_US as f32 / SERVO_HALF_RANGE_US).max(-1.0);

// Eagle: the dart's flown gains (below) as a starting point. The previous
// 1.0/0.1/0.25 pitch and 0.5/0.03/0.12 roll were the original shared defaults;
// on the bench their pitch D sustained a 5-8 Hz elevon/airframe oscillation
// (LOG_0033). Autotune in the air sets the real values. A saved flash profile
// still overrides these (IGNORE_PID_FLASH is false on the eagle).
#[cfg(not(feature = "platform-dart"))]
pub const ROLL_KP: f32 = 0.25;
#[cfg(not(feature = "platform-dart"))]
pub const ROLL_KI: f32 = 0.012;
#[cfg(not(feature = "platform-dart"))]
pub const ROLL_KD: f32 = 0.07;

// 0.25 flew a ~4 Hz roll limit cycle growing with throttle (LOG_0050/0052,
// docs/DART_PID.md); 0.125 flew without it.
#[cfg(feature = "platform-dart")]
pub const ROLL_KP: f32 = 0.18;
#[cfg(feature = "platform-dart")]
pub const ROLL_KI: f32 = 0.012;
// 0.07 -> 0.04 did not change the limit cycle above; Kp was the cause.
#[cfg(feature = "platform-dart")]
pub const ROLL_KD: f32 = 0.04;

// Eagle pitch, round A (2026-11-13): 0.45/0.020/0.16 (the dart's) flew a 3-4 Hz
// pitch limit cycle in LOG_0082. The loop delay is ~55 ms (ESTIMATE, closed-loop
// sim and the log), and D is the term that delay punishes, so kd 0.16 -> 0.02 and
// kp 0.45 -> 0.35. Ki unchanged.
#[cfg(not(feature = "platform-dart"))]
pub const PITCH_KP: f32 = 0.35;
#[cfg(not(feature = "platform-dart"))]
pub const PITCH_KI: f32 = 0.020;
#[cfg(not(feature = "platform-dart"))]
pub const PITCH_KD: f32 = 0.02;

// Dart: inverted from LOG_0026 / 0032 / 0035 holds (docs/DART_PID.md).
// 0.25/0.125 flew but sagged; 0.50/0.40 punched / blew roll. I stays low.
#[cfg(feature = "platform-dart")]
pub const PITCH_KP: f32 = 0.45;
#[cfg(feature = "platform-dart")]
pub const PITCH_KI: f32 = 0.020;
#[cfg(feature = "platform-dart")]
pub const PITCH_KD: f32 = 0.16;

// PID operating scale and integral limit (must match SavedGains validation ranges)
pub const PID_SCALE: f32 = 5.0;
pub const PID_I_LIMIT: f32 = 0.5;

// Skip flash PID load/save/clear. Firmware defaults always apply.
// Set on the dart since `clearpid` erased the whole profile region (and once
// crashed the MCU); it now removes only the PID entry. Drop this once the
// per-entry clear passes TEST_PLAN 6.3 on the dart.
#[cfg(feature = "platform-dart")]
pub const IGNORE_PID_FLASH: bool = true;
#[cfg(not(feature = "platform-dart"))]
pub const IGNORE_PID_FLASH: bool = false;

// Control authority limits (0.0 to 1.0).
// NOT APPLIED anywhere: `AttitudeController::update` returns an unclamped
// `scale * (P + I + D)` per axis, and `mix_elevons` clips each axis at +/-1 and
// then each surface at +/-1. Leave it unused until a hop shows one axis
// starving the other (docs/DART_PID.md).
pub const ATTITUDE_MAX_AUTHORITY: f32 = 0.8;

// RC aux channel assignments:
//   CH5 (idx 4) = 2-pos switch left  → Heading hold (modifier on top of Stabilized)
//   CH6 (idx 5) = 3-pos switch left  → Attitude mode (Manual/Stabilized/AltitudeHold)
//   CH7 (idx 6) = 3-pos switch right → Autotune (off/pitch/roll)
//   CH8 (idx 7) = 2-pos switch right → Kill switch (high = disarm, must re-arm)

// Kill switch
pub const KILL_SWITCH_CH: usize = 7; // CH8 - 2-pos switch right: kill (high = disarm)
pub const KILL_SWITCH_THRESHOLD: u16 = 1500; // Above this = kill active

// Attitude control mode
pub const ATTITUDE_ENABLE_CH: usize = 5; // CH6 - 3-pos: Manual/Stabilized/AltitudeHold

// Control mode switch thresholds (3-state switch on CH6)
pub const MANUAL_MODE_THRESHOLD: u16 = 500; // Below this = Full Manual (~306)
pub const STABILIZED_MODE_THRESHOLD: u16 = 1300; // Above this = Stabilized (~1000), above next = AltitudeHold

// Stabilized mode: stick deflection maps to attitude angle
// Eagle: 15°. At full throttle its nose rides 7-8° above the setpoint and full
// nose-down elevon can't bring it back (LOG_0082); the three departures there
// all started from a 22-25° setpoint at launch.
#[cfg(not(feature = "platform-dart"))]
pub const STABILIZED_MAX_PITCH_DEG: f32 = 15.0; // Full stick = ±15° pitch
#[cfg(feature = "platform-dart")]
pub const STABILIZED_MAX_PITCH_DEG: f32 = 25.0; // Full stick = ±25° pitch
pub const STABILIZED_MAX_ROLL_DEG: f32 = 45.0; // Full stick = ±45° roll

// Autotune RC switch (3-position on CH7)
pub const AUTOTUNE_CH: usize = 6; // CH7 - 3-pos: off/pitch/roll
pub const AUTOTUNE_OFF_THRESHOLD: u16 = 500; // Below = off
pub const AUTOTUNE_PITCH_THRESHOLD: u16 = 1300; // Below = pitch, above = roll
pub const AUTOTUNE_DEBOUNCE_TICKS: u32 = CONTROL_LOOP_FREQUENCY_HZ / 2; // 0.5 s

// Heading-hold RC switch (2-position on CH5) — modifier active only while
// AttitudeMode::Stabilized is selected; captures current heading on engage.
pub const HEADING_HOLD_CH: usize = 4; // CH5 - 2-pos: off/on
pub const HEADING_HOLD_THRESHOLD: u16 = 1024; // Above this = engaged
pub const HEADING_HOLD_DEBOUNCE_TICKS: u32 = AUTOTUNE_DEBOUNCE_TICKS; // 0.5 s

// Heading-hold outer loop: P/PI on heading error (deg) -> roll setpoint (deg)
pub const HEADING_HOLD_KP: f32 = 1.2;
pub const HEADING_HOLD_KI: f32 = 0.0; // start P-only; enable after flight-test tuning
pub const HEADING_HOLD_I_LIMIT_DEG: f32 = 10.0; // integral clamp, in roll-degrees
pub const HEADING_HOLD_MAX_ROLL_DEG: f32 = 25.0; // bank angle clamp (< STABILIZED_MAX_ROLL_DEG)
pub const HEADING_HOLD_MAX_ROLL_RATE_DEG_S: f32 = 15.0; // output slew-rate limiter

// Navigation (elle-nav), observation mode: computed and logged as ULog `nav`,
// never applied to the actuators.
/// Navigator update and `nav` log rate.
pub const NAV_UPDATE_DIVISOR: u32 = CONTROL_LOOP_FREQUENCY_HZ / 25; // 25 Hz
const _: () = assert!(NAV_UPDATE_DIVISOR >= 1);
/// L1 period, s: roughly the time to converge onto a path. Shorter tracks more
/// tightly and turns harder; ArduPlane's default is 17 s, small wings fly 12–15.
pub const NAV_L1_PERIOD_S: f32 = 15.0;
/// L1 damping ratio (ArduPlane default).
pub const NAV_L1_DAMPING: f32 = 0.75;
/// Bank demand limit, degrees (< `STABILIZED_MAX_ROLL_DEG`).
pub const NAV_MAX_BANK_DEG: f32 = 30.0;
/// Below this ground speed the velocity direction means nothing: no guidance.
pub const NAV_MIN_GROUND_SPEED_MS: f32 = 4.0;
/// Observation reference path: a loiter around home at this radius, m.
pub const NAV_LOITER_RADIUS_M: f32 = 80.0;
/// Observation loiter direction: true = clockwise seen from above (right turns).
pub const NAV_LOITER_CLOCKWISE: bool = true;
/// A fix with a worse horizontal accuracy estimate is not used for position, m.
pub const NAV_MAX_H_ACC_M: f32 = 10.0;
/// A fix with a worse speed accuracy estimate is not used for velocity, m/s.
pub const NAV_MAX_S_ACC_MS: f32 = 1.5;
/// A GNSS altitude with a worse vertical accuracy estimate is not logged as valid, m.
pub const NAV_MAX_V_ACC_M: f32 = 15.0;
/// Home is only taken from a fix at least this good (while disarmed), m.
pub const NAV_HOME_MAX_H_ACC_M: f32 = 5.0;
/// ... with at least this many satellites in the solution.
pub const NAV_HOME_MIN_SATS: u8 = 6;
/// Position is dropped when the newest usable fix is older than this, ms (5 fixes at 5 Hz).
pub const NAV_FIX_TIMEOUT_MS: u32 = 1_000;
/// Position is extrapolated along the measured ground velocity for at most this long, ms.
pub const NAV_EXTRAPOLATE_MAX_MS: u32 = 400;
/// The navigator reports coasting (`elle_nav::status::COASTING`) once the newest
/// usable fix is older than this, ms: 1.5 intervals of the 5 Hz NAV-PVT stream, so
/// one late fix doesn't count but a missing one does.
pub const NAV_COAST_AFTER_MS: u32 = 300;
/// Baro altitude is dropped when the newest reading is older than this, ms (~10 readings).
pub const NAV_BARO_TIMEOUT_MS: u32 = 500;
const _: () = assert!(NAV_MAX_BANK_DEG > 0.0 && NAV_MAX_BANK_DEG < STABILIZED_MAX_ROLL_DEG);
const _: () = assert!(NAV_HOME_MAX_H_ACC_M <= NAV_MAX_H_ACC_M);
const _: () = assert!(NAV_EXTRAPOLATE_MAX_MS < NAV_FIX_TIMEOUT_MS);
const _: () = assert!(NAV_COAST_AFTER_MS > 200 && NAV_COAST_AFTER_MS < NAV_FIX_TIMEOUT_MS);
const _: () = assert!(NAV_L1_PERIOD_S > 0.0 && NAV_L1_DAMPING > 0.0 && NAV_LOITER_RADIUS_M > 0.0);

// Double-tap mag-cal gesture gating (motor vibration can trip the APEX tap detector,
// so the gesture only starts calibration when the aircraft is demonstrably idle)
pub const TAP_CAL_MAX_GYRO_RAD_S: f32 = 0.5; // ~30°/s — gyro must be quiet
pub const TAP_CAL_THROTTLE_MAX_RAW: u16 = 200; // Raw CRSF throttle must be below this
pub const TAP_CAL_THROTTLE_MAX_NORM: f32 = 0.05; // Normalized throttle must be below this

// Level calibration (IMU mounting offset). Counted in IMU samples.
/// Samples discarded before averaging (0.5 s), so the tap that triggered a field
/// calibration has died out before collection starts.
pub const LEVEL_CAL_SETTLE_SAMPLES: u32 = IMU_UPDATE_FREQUENCY_HZ / 2;
/// Samples averaged into the gravity vector (2 s).
pub const LEVEL_CAL_SAMPLES: u32 = 2 * IMU_UPDATE_FREQUENCY_HZ;
/// Any gyro magnitude above this during collection fails the run as "moving".
/// ~6°/s: well above sensor noise on a still airframe, well below handling.
pub const LEVEL_CAL_MAX_GYRO_RAD_S: f32 = 0.1;
/// A mounting offset larger than this means the aircraft was not at its reference
/// attitude, not that the board is mounted crooked; the run fails as "tilted".
pub const LEVEL_CAL_MAX_TILT_DEG: f32 = 15.0;

/// How the flight controller sits in the airframe: the rotation about the
/// vertical, in degrees, that takes the sensor's axes onto the airframe's
/// (proposal 0003). Applied to accel, gyro and mag before the level-cal tilt.
/// The sign mapping in `elle_control::attitude` was confirmed on the dart's
/// mounting; the eagle's board sits turned round (TEST_PLAN 0.1.2, 2026-10-02:
/// pitch and roll both reversed).
#[cfg(not(feature = "platform-dart"))]
pub const BOARD_YAW_DEG: f32 = 180.0;
#[cfg(feature = "platform-dart")]
pub const BOARD_YAW_DEG: f32 = 0.0;

// A mounting is a quarter turn; anything else is a typo.
const _: () = assert!(
    BOARD_YAW_DEG == 0.0
        || BOARD_YAW_DEG == 90.0
        || BOARD_YAW_DEG == 180.0
        || BOARD_YAW_DEG == 270.0
);

/// How the magnetometer chip sits on the board relative to the IMU: the
/// rotation about the vertical, in degrees, that takes the MMC5616WA's axes onto
/// the ICM-42686's sensor axes (proposal 0010). Applied to the offset-corrected
/// field, before the board rotation and level cal, so the stored hard-iron
/// offsets stay in the chip frame. Rev A: the chip is a quarter turn round,
/// imu = (−my, +mx, +mz) (gyro-consistency fit, MMC5616WA datasheet p. 6, the
/// rev A layout). The dart has the same board but stays at 0 until its magnet is
/// removed and a ground tumble confirms it (proposal 0010, dart gate).
#[cfg(not(feature = "platform-dart"))]
pub const MAG_AXES_YAW_DEG: f32 = 90.0;
#[cfg(feature = "platform-dart")]
pub const MAG_AXES_YAW_DEG: f32 = 0.0;

const _: () = assert!(
    MAG_AXES_YAW_DEG == 0.0
        || MAG_AXES_YAW_DEG == 90.0
        || MAG_AXES_YAW_DEG == 180.0
        || MAG_AXES_YAW_DEG == 270.0
);

// Gyro bias estimation at boot. Counted in IMU samples.
/// Samples averaged into the bias once the board has been still for all of them (1 s).
pub const GYRO_BIAS_SAMPLES: u32 = IMU_UPDATE_FREQUENCY_HZ;
/// Peak-to-peak spread on any axis above which the window restarts as "moving".
/// ~2°/s: several times the ICM-42686 noise at 1 kHz, far below handling.
pub const GYRO_BIAS_MAX_SPREAD_RAD_S: f32 = 0.035;
/// A still-window mean above this on any axis is not a plausible zero-rate
/// offset (the part is specified well under 1°/s); reject it (~5.7°/s).
pub const GYRO_BIAS_MAX_RAD_S: f32 = 0.1;
/// Give up after this many samples without a still window (10 s) and fly with
/// zero bias, flagged as uncalibrated.
pub const GYRO_BIAS_TIMEOUT_SAMPLES: u32 = 10 * IMU_UPDATE_FREQUENCY_HZ;

// Rev A flies these values; a change to the rate must be deliberate.
const _: () = assert!(
    BOARD_REV_B
        || (AHRS_SAMPLE_PERIOD_US == 1000
            && MAG_READ_INTERVAL_TICKS == 100
            && BARO_READ_INTERVAL_TICKS == 50
            && LEVEL_CAL_SETTLE_SAMPLES == 500
            && LEVEL_CAL_SAMPLES == 2000
            && GYRO_BIAS_SAMPLES == 1000
            && GYRO_BIAS_TIMEOUT_SAMPLES == 10_000)
);

// Setpoint smoothing parameters
/// Time constant of the stick-to-setpoint low-pass. Set in seconds so the feel
/// doesn't change with the loop rate: 0.068 s is what the old per-tick alpha of
/// 0.15 gave at 12 ms (tau = dt (1 - alpha) / alpha).
pub const SETPOINT_FILTER_TAU_S: f32 = 0.068;
/// Per-tick EMA weight for `SETPOINT_FILTER_TAU_S` at loop period `dt` seconds.
#[must_use]
pub const fn setpoint_filter_alpha(dt: f32) -> f32 {
    dt / (SETPOINT_FILTER_TAU_S + dt)
}
/// `setpoint_filter_alpha` at the current loop rate (0.15 at 12 ms, ~0.068 at 5 ms).
pub const SETPOINT_FILTER_ALPHA: f32 = setpoint_filter_alpha(CONTROL_LOOP_DT);
/// Max rate the smoothed attitude setpoint may move (°/s). Caps the EMA's
/// initial jump on a stick step (several hundred °/s otherwise): full bank in 0.5 s.
pub const MAX_SETPOINT_RATE_DEG_S: f32 = 90.0;

// Motor specs (eagle): XFly 1413 5000KV, 6-pole (9N6P, 18 cogging steps per turn,
// measured 2026-11-11; agrees with a 59 Hz bench vibration line at eRPM/3 and with
// the throttle/eRPM fit), so mechanical rpm = eRPM / 3. 3S/4S, rated
// 20A/500g/330W (manufacturer test prop).
// Actual setup: 12-blade EDF, draws ~10A at max thrust (well within motor limits)
// rpm_range sweep 26 Sep 2026, 4S at 16.25 V under load: left engine peaks at
// ~149,700 eRPM (DShot 1498) and falls above; right flattens out at ~142,400 eRPM
// from DShot ~1400. (The sweep printed these as 21,389 / 20,340 "RPM", eRPM/7 for
// a 14-pole motor; the real mechanical rpm is ~49,900 / ~47,460.) The ceiling is
// capped at the slower engine (right) to avoid asymmetric thrust. The engines are
// ~5% apart at the top (the previous sweep had them ~2% apart), so the right side
// lost more top-end.
//
// The ceiling is defined in eRPM, the measured quantity: 142,100 eRPM is
// ~47,366 rpm, which is not a whole rpm at 3 pole pairs.
#[cfg(not(feature = "platform-dart"))]
const MOTOR_POLES: u8 = 6;
#[cfg(not(feature = "platform-dart"))]
pub const MAX_ERPM: u32 = 142_100; // right engine plateau, rpm_range sweep 2026-09-26 (~47,366 rpm)

// Motor specs (dart). MOTOR_POLES = 14 (confirmed by the rpm_range sweep).
// 3-blade prop, reversed spin. MAX_RPM is the full-throttle point of the
// 26 Sep 2026 rpm_range sweep (15,360 RPM at DShot 1998, 3S at 11.5 V under
// load), rounded down. It matches the ~103–107 k eRPM ceiling seen in flight
// logs LOG_0020–0035. The curve is still rising at full throttle, so there is
// no stall region above it.
#[cfg(feature = "platform-dart")]
const MOTOR_POLES: u8 = 14;
#[cfg(feature = "platform-dart")]
const MAX_RPM: u32 = 15_300; // 3-blade, rpm_range sweep 2026-09-26
#[cfg(feature = "platform-dart")]
pub const MAX_ERPM: u32 = MAX_RPM * (MOTOR_POLES as u32 / 2); // 107,100

/// ESC spin direction. The dart's prop needs the ESC reversed (sweep-confirmed on the
/// 3-blade: normal direction peaks at DShot ~1773 and then falls). Commanded on every
/// boot, session-only, never `SettingsSave`: no EEPROM wear, and still correct after
/// an ESC swap or factory reset.
#[cfg(feature = "platform-dart")]
pub const ENGINE_SPIN_REVERSED: bool = true;
#[cfg(not(feature = "platform-dart"))]
pub const ENGINE_SPIN_REVERSED: bool = false;

/// Governor PI gains — normalized to eRPM scale.
/// Kp=0.01 gives ~14 DShot counts per 1000 eRPM error — fast enough to reduce
/// overshoot settling time without oscillation.
#[cfg(not(feature = "platform-dart"))]
pub const GOVERNOR_KP: f32 = 0.01;
#[cfg(not(feature = "platform-dart"))]
pub const GOVERNOR_KI: f32 = 0.002;
pub const GOVERNOR_DT: f32 = 0.001; // 1ms (1kHz task rate) — universal
#[cfg(not(feature = "platform-dart"))]
pub const GOVERNOR_DEADBAND_ERPM: f32 = 500.0; // Ignore errors below this (absorbs EDT noise)
#[cfg(not(feature = "platform-dart"))]
pub const GOVERNOR_ERPM_MAX_JUMP: u32 = 20_000; // Reject telemetry jumps larger than this

#[cfg(feature = "platform-dart")]
pub const GOVERNOR_KP: f32 = 0.01;
#[cfg(feature = "platform-dart")]
pub const GOVERNOR_KI: f32 = 0.002;
#[cfg(feature = "platform-dart")]
pub const GOVERNOR_DEADBAND_ERPM: f32 = 500.0;
#[cfg(feature = "platform-dart")]
pub const GOVERNOR_ERPM_MAX_JUMP: u32 = 20_000;

/// Hard ceiling on governor DShot output — independent of `DSHOT_THROTTLE_MAX`.
/// Must match the last `GOVERNOR_FF_TABLE` entry: the PI correction must never push
/// output past the point the feedforward table itself refuses to cross, or the
/// integrator can wind up past it under normal RPM sag (battery/thermal/prop wash),
/// driving DShot further into a region where RPM falls as throttle rises — a runaway
/// positive-feedback loop (eagle left engine peaks at DShot 1498 and falls above;
/// the dart's 3-blade rises through DShot 1998, the last measured point).
#[cfg(not(feature = "platform-dart"))]
pub const GOVERNOR_DSHOT_MAX: u16 = 1_498;
#[cfg(feature = "platform-dart")]
pub const GOVERNOR_DSHOT_MAX: u16 = 1_998;

// The doc comment above is a real contract: enforce it so the two can't drift.
const _: () = assert!(GOVERNOR_DSHOT_MAX == lut::governor_ff_max_dshot());

// ---------------------------------------------------------------------------
// Compile-time validation
// ---------------------------------------------------------------------------
// These mirror the SavedGains::from_bytes() validation ranges (elle-control).
// If a const assert fires, the default config would fail to round-trip through
// flash persistence — exactly the bug we had with scale=5.0 vs range 0..=1.

// PID gains must fit SavedGains range 0.0..=100.0
const _: () = assert!(PITCH_KP >= 0.0 && PITCH_KP <= 100.0);
const _: () = assert!(PITCH_KI >= 0.0 && PITCH_KI <= 100.0);
const _: () = assert!(PITCH_KD >= 0.0 && PITCH_KD <= 100.0);
const _: () = assert!(ROLL_KP >= 0.0 && ROLL_KP <= 100.0);
const _: () = assert!(ROLL_KI >= 0.0 && ROLL_KI <= 100.0);
const _: () = assert!(ROLL_KD >= 0.0 && ROLL_KD <= 100.0);

// Scale must fit SavedGains range 0.0..=100.0
const _: () = assert!(PID_SCALE >= 0.0 && PID_SCALE <= 100.0);

// I-limit must fit SavedGains range 0.0..=1000.0
const _: () = assert!(PID_I_LIMIT >= 0.0 && PID_I_LIMIT <= 1000.0);

// Inversions must be exactly ±1.0 (not arbitrary floats)
const _: () = assert!(PITCH_INVERT == 1.0 || PITCH_INVERT == -1.0);
const _: () = assert!(ROLL_INVERT == 1.0 || ROLL_INVERT == -1.0);
const _: () = assert!(YAW_INVERT == 1.0 || YAW_INVERT == -1.0);

// Yaw damper: never negative (that is positive feedback), never on a single
// engine, washout long compared with the loop, authority within the stick range.
const _: () = assert!(YAW_DAMPER_GAIN >= 0.0);
#[cfg(feature = "platform-dart")]
const _: () = assert!(YAW_DAMPER_GAIN == 0.0);
const _: () = assert!(YAW_DAMPER_WASHOUT_S > 2.0 * CONTROL_LOOP_DT);
const _: () = assert!(YAW_DAMPER_MAX > 0.0 && YAW_DAMPER_MAX <= 1.0);

// Mode thresholds must be ordered
const _: () = assert!(MANUAL_MODE_THRESHOLD < STABILIZED_MODE_THRESHOLD);
const _: () = assert!(AUTOTUNE_OFF_THRESHOLD < AUTOTUNE_PITCH_THRESHOLD);

// Channel indices must be distinct and in 0..16
const _: () = assert!(ROLL_CH < 16 && PITCH_CH < 16 && THROTTLE_CH < 16 && YAW_CH < 16);
const _: () = assert!(ATTITUDE_ENABLE_CH < 16 && AUTOTUNE_CH < 16 && KILL_SWITCH_CH < 16);
const _: () = assert!(HEADING_HOLD_CH < 16);
const _: () = {
    let used = 1u16 << ROLL_CH
        | 1 << PITCH_CH
        | 1 << THROTTLE_CH
        | 1 << YAW_CH
        | 1 << ATTITUDE_ENABLE_CH
        | 1 << AUTOTUNE_CH
        | 1 << KILL_SWITCH_CH
        | 1 << HEADING_HOLD_CH;
    assert!(used.count_ones() == 8, "two functions share an RC channel");
};

// Heading-hold gains/limits must be sane and bank angle must not exceed the
// pilot's own Stabilized-mode authority.
const _: () =
    assert!(HEADING_HOLD_KP >= 0.0 && HEADING_HOLD_KI >= 0.0 && HEADING_HOLD_I_LIMIT_DEG >= 0.0);
const _: () = assert!(
    HEADING_HOLD_MAX_ROLL_DEG > 0.0 && HEADING_HOLD_MAX_ROLL_DEG <= STABILIZED_MAX_ROLL_DEG
);
const _: () = assert!(HEADING_HOLD_MAX_ROLL_RATE_DEG_S > 0.0);
const _: () = assert!(MAX_SETPOINT_RATE_DEG_S > 0.0);

// Motor poles must be even (eRPM = RPM × poles/2)
const _: () = assert!(MOTOR_POLES.is_multiple_of(2));

// Servo range: MIN < CENTER < MAX
const _: () = assert!(SERVO_MIN_PULSE_US < SERVO_CENTER_US);
const _: () = assert!(SERVO_CENTER_US < SERVO_MAX_PULSE_US);

// Trim must not push center outside servo range
const _: () = assert!(ELEVON_LEFT_CENTER_US >= SERVO_MIN_PULSE_US);
const _: () = assert!(ELEVON_LEFT_CENTER_US <= SERVO_MAX_PULSE_US);
const _: () = assert!(ELEVON_RIGHT_CENTER_US >= SERVO_MIN_PULSE_US);
const _: () = assert!(ELEVON_RIGHT_CENTER_US <= SERVO_MAX_PULSE_US);

// Trim within its declared safety bound
const _: () = assert!(ELEVON_LEFT_TRIM_US.abs() <= MAX_TRIM_US);
const _: () = assert!(ELEVON_RIGHT_TRIM_US.abs() <= MAX_TRIM_US);

// Trimmed mixer limits keep center inside the travel on both sides
const _: () = assert!(ELEVON_LEFT_MIX_MIN < 0.0 && ELEVON_LEFT_MIX_MAX > 0.0);
const _: () = assert!(ELEVON_RIGHT_MIX_MIN < 0.0 && ELEVON_RIGHT_MIX_MAX > 0.0);

// ESC range: MIN < START < MAX
const _: () = assert!(ENGINE_MIN_PULSE_US < ENGINE_START_PULSE_US);
const _: () = assert!(ENGINE_START_PULSE_US < ENGINE_MAX_PULSE_US);
// The arm gesture's "high" must be clearly into the thrust range.
const _: () =
    assert!(ARM_THROTTLE_HIGH_RAW as u32 > THROTTLE_START_POINT && ARM_THROTTLE_HIGH_RAW < 2047);

// Throttle curve breakpoints ordered inside the 0-2047 RC range
const _: () = assert!(THROTTLE_DEADZONE < THROTTLE_START_POINT && THROTTLE_START_POINT < 2047);

// RC link: warning stage fires before failsafe
const _: () = assert!(RC_WARNING_MS < RC_TIMEOUT_MS);

// Governor ceiling never exceeds the DShot protocol range
const _: () = assert!(GOVERNOR_DSHOT_MAX <= DSHOT_THROTTLE_MAX);

// Gyro filter corner below the 0.45 x Nyquist clamp in `LowPass2::new`
const _: () =
    assert!(GYRO_RATE_LPF_HZ > 0.0 && GYRO_RATE_LPF_HZ < 0.45 * IMU_UPDATE_FREQUENCY_HZ as f32);

// A still window must fit inside the gyro-bias timeout
const _: () = assert!(GYRO_BIAS_SAMPLES <= GYRO_BIAS_TIMEOUT_SAMPLES);
