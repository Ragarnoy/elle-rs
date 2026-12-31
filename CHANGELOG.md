# Changelog

All notable changes to Elle. Format: [Keep a Changelog](https://keepachangelog.com);
versions follow [`docs/VERSIONING.md`](docs/VERSIONING.md). Breaking entries name
the surface they break: operator behaviour, RPC ICD, flash profile, ULog or event codes.

## [Unreleased]

### Changed
- Status LED follows the state within ~50 ms instead of up to 4 s (operator
  behaviour), so armed, failsafe, the link warning and level-cal collection show when
  they happen.
- Events 114 and 156 (mag / level cal cleared) and 34 (ULog flash erased) are sent
  only when the flash operation succeeded, and a failed mag cal save no longer sends
  112 (event codes).
- RPC builds send events 10 / 11 on every arm and disarm, whatever the cause, as
  flight builds do; 11 is now a warning there too (event codes).
- `imu-raw-log` builds write `imu_raw_mag` with every `imu_raw_ctx` as well as on
  change (ULog, additive, ~25 B/s, no layout change), so a mag change lost in a log
  gap no longer makes a replay resynchronise on the old vector.
- `elle mcp` clock fields (host tool): `link_status` `uptime_s` and `read time`
  `uptime_us` are now `clock_epoch_ms`; the value always was Unix milliseconds, set
  back to the build time at every boot.
- Host tools refuse to guess between several debug probes (host tool): with more than
  one attached they need `--probe VID:PID[:SERIAL]` or `PROBE_RS_PROBE`.
- Host commands answer `requested` instead of stating an outcome (host tool): the
  firmware acks a command when it is queued and may still refuse it. `arm` reads the
  status back and fails unless the firmware reports armed.
- The host checks autotune arguments (host tool): relay 1-10 degrees, and the TUI
  refuses a mistyped relay, cycle count or rule instead of using the default.
- `docs/OPERATIONS.md` has a *Known hazards* section: what the firmware does today
  that a pilot would not expect (no behaviour change). Fixes for the arming and
  IMU-loss entries are proposed in 0011 and 0012.
- Eagle left elevon trim +150 → +100 µs (tuning, eagle only): new servos, zeroed
  flush on the bench with the `servo-zeroing` skill; right stays −100. Upward travel
  now stops at mixer 0.8 on both sides (left was 0.7).
- `elle mcp` `set_elevons` takes `hold_s` (host tool): it keeps the position up to
  120 s by pinging. Without it, while disarmed, the surfaces still return to center
  ~0.3 s after the call. Used by the new `servo-zeroing` skill.
- Eagle elevon trims left +50 → +150 µs, right +100 → −100 µs, `MAX_TRIM_US`
  100 → 150 (tuning, eagle only; round A): after linkage changes both elevons sat
  low at their neutrals (right ~7 mm); the new values are flush on the bench. Upward
  travel now stops at mixer 0.7 left and 0.8 right (`ELEVON_*_MIX_MAX`).
- Eagle pitch gains 0.45 / 0.020 / 0.16 → 0.35 / 0.020 / 0.02 (tuning, eagle only;
  round A): LOG_0082 flew a 3–4 Hz pitch limit cycle, which a closed-loop sim puts
  on kd against the ~55 ms loop delay (estimate). A saved flash PID profile still
  overrides these.
- Control law moved into `elle_control::flight_law::FlightLaw` (internal, no
  surface; proposal 0007): `FlightController::update()` is now one `FlightLaw::step`
  plus the PWM write and events. Behaviour is unchanged, shown by running the old and
  new controllers side by side on a scripted and a flight-derived input stream, bit
  for bit on a mock clock. On target the PWM write and the attitude-age read move by
  a few µs (`controller.pwm_counter_us`, `att_age_us`); on a tick where a held
  attitude ages past its 20 ms limit within those µs, the old and new controllers can
  disagree for that one tick on held attitude versus sticks.
- Control tick phase-locked to the elevon PWM (timing): ticks start 1.5 ms
  (`CONTROL_PWM_LEAD_US`) before a PWM wrap, so a command reaches the servos ~1.3 ms
  after it is written on every boot, instead of anywhere from 0 to 5 ms (fixed per
  boot, re-drawn at each stall resync). The ticker realigns after a stall.
- ULog timing fields (ULog): `attitude_data` is stamped when the IMU sample was
  read (DATA_RDY wake) instead of when it was logged, so it now leads the tick's
  `controller` record by `att_age_us`; `att_age_us` also counts the SPI read and the
  AHRS (~0.1–0.4 ms more). `controller` gains `pwm_counter_us` (59 B): the PWM
  counter at the write, so each tick's latch delay is `5000 − pwm_counter_us`.
- Flight builds no longer count the legacy flash ULog queue ~5 s after boot
  (timing): the count held Core 0 for ~26 ms (LOG_0065, `dt_us` 26 ms at 5.0 s), in
  flight if armed and launched that early. RPC builds still count it for `ulog info`.
- Held-attitude limit 100 → 20 ms (operator behaviour, event codes): when no new
  IMU sample arrives, Stabilized and AltitudeHold keep flying on the last one for
  20 ms instead of 100 ms, then fall back to the sticks. New event 83 when a
  sample is held for 2 ticks; event 80 now also fires once when the held sample
  expires.
- Anti-windup sees trim-limited elevon travel (tuning, both airframes): the mixer
  clamps each elevon and sets the saturation flags at the mix value where its
  trimmed pulse reaches 1000/2000 µs (eagle: left 0.9, right −0.8; dart: left 0.89,
  right 0.9) instead of at ±1, so the I term stops winding while an elevon sits on
  its stop. Output pulses are unchanged (within the LUT's 1 µs step).
- Eagle Stabilized pitch limit ±25° → ±15° (operator behaviour, tuning): full pitch
  stick now asks for 15°. LOG_0082's three departures all began from a 22–25°
  setpoint at a full-throttle launch, where the nose rides above the setpoint and
  full nose-down elevon can't recover it. The dart keeps ±25°.
- Eagle elevon trim (tuning, operator behaviour, every mode): left 100 → 50 µs,
  right −50 → 100 µs, so neutral is 25 µs nose-down and 75 µs left roll instead of
  75 µs nose-up. LOG_0082 held ~100 µs nose-down and ~50 µs left roll in level
  flight, gliding included.

### Fixed
- A CRC-valid CRSF frame too short for its type is dropped as a parse error instead of
  panicking the parser (internal, no surface).
- A read error in the boot directory scan could restart SD log numbering and overwrite
  an existing log (ULog). The scan is tried three times; if it keeps failing, event 31
  is sent and nothing is recorded.
- ULog `system_status.imu_errors` and the RPC `imu_error_count` count FIFO overflows
  and read errors since boot; they were always 0 (ULog, RPC ICD: meaning only, no
  layout change).
- Event 1 'GNSS: first fix' is sent on the first real fix, not on the first NAV-PVT
  frame (event codes).
- Event 44 'baro init failed' is no longer sent on every healthy boot (event codes):
  0x76 is probed first and the event means both addresses failed.
- TUI engine RPM uses the airframe's pole pairs (host tool): the eagle read 7/3 too
  low. The TUI shows `ARMED ?` instead of `DISARMED` while the state is unknown and
  polls status at 2 Hz.
- `elle mcp` (host tool): a dropped link is reported and `connect` replaces it; boot
  events are kept; `wait_for` waits out fields that are not valid yet;
  `build_and_flash` always flashes the ELF it just built.
- `elle-replay` (host tool): the VQF variants use the mag heading (`vqf-ce` scores in
  `docs/ATTITUDE.md` updated); a FIFO backlog is not a mismatch; a damaged stretch of
  a log is skipped and reported; `--simulate` never replaces a flight log; `--compare`
  prints the reference's coverage of the turn time.
- `TEST_PLAN.md` expectations that contradicted the firmware: the pitch correction
  sign in 5.3, the `elevon` commands in 4.2 and the loop-time limits in 5.7.
- Eagle magnetometer axes (operator behaviour, ULog; proposal 0010): the MMC5616WA
  sits a quarter turn round from the IMU on the rev A board, and its field was fused
  as if their axes were parallel, so the eagle's heading read ~90° off and shifted
  with tilt. The offset-corrected field is now turned onto the IMU's axes
  (`MAG_AXES_YAW_DEG`, eagle 90°) before the mount. Stored mag calibrations stay
  valid. Raw mag (TUI, `GetMagnetometer`, `magnetometer_data`) is unchanged. The dart
  keeps 0° until its magnet is removed and a ground tumble confirms the mapping.
  New ULog info entry `elle_mag_axes_deg`; `elle-replay --mag-axes DEG` replays
  older logs with the alignment applied.

### Added
- `elle-replay` (host tool) replays logs recorded at 800 Hz (rev B's ICM-45686) as well
  as 1000 Hz: it measures the rate from the log's sample times, reports it
  (`sample_rate` in `--json` and `elle mcp`'s `replay`) and refuses any other.
- `board-rev-b` build for the rev B board (RPC ICD, additive: build-info bit 5, an
  erase refusal code; event 180; flash profile: settings at 0x1F0000 on rev B only).
  It has the 2 MB flash layout and refuses every arm until the bench gates of
  proposal 0013 pass.
- Boot check for the wrong board (operator behaviour): an image that finds its own program where
  it keeps its settings or logs (the flash chip is too small for it) stops before it touches the
  flash or drives an engine or servo, LED rapid-flashing red. It keeps a rev A image from
  overwriting itself on a rev B board. Every
  rev A build has it; TEST_PLAN Part 10 before flying one.
- ICM-45686 driver for `board-rev-b` builds: 800 samples/s instead of rev A's
  1000 (each the mean of four at 3.2 kHz), no double-tap, events 182 to 184 (event
  codes). Checked against TDK's datasheet, not run on hardware.
- BMP581 barometer driver for `board-rev-b` builds. On rev B the mag and barometer drop out
  one at a time and are started again, the mag only while disarmed; events 185–188 instead
  of 48 (operator behaviour, event codes). Checked
  against Bosch's datasheet, not run on hardware.
- Event 64: a stored setting (PID gains, mag cal, level cal) was rejected, unreadable
  or timed out at boot and its default is in use. Event 65: clearing a stored setting
  failed, so it returns at the next boot. Event 66: a mag cal could not be saved and
  lasts until reboot (event codes).
- CI runs the host tool, sensor driver and RPC framing tests, governor tests for the
  eagle, and tests that pin control directions and limits; it builds with `--locked`.
- Engine beep on demand (RPC ICD, operator behaviour, bench): new endpoint
  `elle/engine/beep` (`u8` 1-5 → `AckResp`), TUI and `elle direct` `beep <1-5>`, MCP
  `beep`. RPC builds send that DShot beep command through the engines, disarmed only,
  played once they are at rest (the 0008 sequencer); refused while armed or in an
  ESC-config boot.
- ESC startup melody (host tool): `esc melody <l|r> <rtttl|file|clear>` in the TUI
  and `elle direct`, and the gated MCP tool `esc_melody` (same gates as `esc_set`),
  write AM32's startup tune (EEPROM bytes 48..176 only, verified by read-back) from
  RTTTL text or a 128-byte binary; `esc show` / `esc_read` show the current one.
  No firmware change.
- PID gains in firmware units over RPC (RPC ICD, operator behaviour, event codes):
  new endpoint `elle/ctrl/pid_f32` (`SetPidGainsF32Req`, eight `f32`), so the
  operating `PID_SCALE` 5.0 can be set and saved without a reflash. The TUI `pid`
  uses it and falls back to `elle/ctrl/pid` only when the firmware doesn't know the
  endpoint (older builds), never on a timeout. Both endpoints now refuse gains the
  flash loader would refuse (non-finite, kp/ki/kd/scale outside 0..=100, i_limit
  outside 0..=1000, a negative scale included): `AckResp` error `PID_ERR_INVALID`
  and event 104.
- `tap-cal-lock` build feature (operator behaviour, event codes, RPC ICD, both
  airframes): the IMU's double-tap detection is never enabled, so the tap starts
  no mag or level calibration and event 120 never appears. Event 121 at boot and
  the `BUILD_FEATURE_TAP_CAL_LOCK` bit in `GetBuildInfo` report the lock. RPC
  `mag cal` / `level cal` still work. Without the feature nothing changes. On the eagle a sharp set-down during a bench session
  started a mag calibration unnoticed (no LED) and overwrote a good one (LOG_0117).
- Build id in the ULog header (ULog, additive): an info record `ver_sw_git` holds
  the build's `git describe`, `-dirty` when the tree had uncommitted changes
  (now also caught for unstaged source edits). `ver_sw` is unchanged.
- AM32 ESC configuration from the TUI, `elle direct esc …` and `elle mcp`
  (operator behaviour, RPC ICD, event codes; proposal 0002). RPC builds can reboot
  into an ESC-config mode: no DShot, the engine pins carry a one-wire UART to each
  ESC's bootloader, arming is locked (172), flash writes and level cal are refused
  (new event 178), LED double blink orange, CRSF `ESCCFG`. New endpoints `elle/esc/mode`,
  `elle/esc/mode/enter`, `elle/esc/mode/exit`, `elle/esc/connect`,
  `elle/esc/eeprom/read`, `elle/esc/eeprom/write` (verified by read-back),
  `elle/esc/name`, `elle/esc/read`, `elle/esc/run`, with `ESC_MODE_REFUSED_ARMED` /
  `ESC_MODE_BUSY` ack codes; events 170–178. Host: settings decoding and the
  esc-config-rs host policy, raw 256-byte backups in the relay CLI's format, a TUI
  ESC panel, and MCP tools `esc_mode`, `esc_connect`, `esc_read`, `esc_backup`,
  `esc_compare`, `esc_set`, `esc_restore`, `esc_run` (writes need
  `--dangerously-allow-esc-write`). Depends on esc-config-rs by git rev. Not yet run
  on hardware (TEST_PLAN 6.11).

- Magnetometer health (operator behaviour, event codes): boot self-test (event 49,
  mag not used on failure); median-of-3 spike filter (event 119) ahead of the
  calibration and the health check;
  `MagHealth` reports a corrected field outside 0.15–0.85 G or frozen for 2.5 s
  (117) and its recovery (118). Reported only: the AHRS fuses the raw corrected
  mag exactly as before (`MAG_GATE_ENFORCED` off) until a proposal decides from
  flight logs.

### Changed
- Dart roll Kd 0.07 → 0.04 (tuning): 0.25 / 0.012 / 0.07 flew a ~4 Hz roll limit
  cycle that grows with throttle (LOG_0050). It flew again at 0.04 (LOG_0052)
  unchanged; see docs/DART_PID.md. Roll Kp 0.25 → 0.18 for the next flight
  (0.125 flew without the oscillation). Pitch unchanged.
- Dart elevon trim (tuning, operator behaviour): both elevons 50 µs more nose-up
  at neutral, in every mode. Airborne, LOG_0052 needed ~20 µs nose-up at high
  throttle and ~165 µs with little throttle.

### Fixed
- DShot bidir telemetry comes back after a fallback (operator behaviour): a run of
  corrupt replies while running could trip the fire-and-forget fallback with the ESC
  link still up, and only a link `Appeared` re-enabled telemetry, so the engine
  stayed without eRPM feedback until reboot. Any answered frame at a commanded stop
  now re-enables it, and a missing reply while a beep may be sounding no longer
  counts toward the fallback.
- TUI `pid` no longer sends a saturated value (operator behaviour, host only): every
  `SetPidGainsReq` field is an `i16`, and a plain cast clamped silently, so
  `pid … 5 0.5` sent scale 3.2767 (`savepid` kept it; every term ~35 % weak).
  Values now round to the nearest step (0.35 had gone out as 0.349). Refused, with
  nothing sent: a value that doesn't fit its field, one the flash loader would
  refuse (negative, non-finite, gains or scale above 100, i_limit above 1000), and
  one the field's step would change by more than 1 % (a non-zero gain rounding to 0
  included). The TUI `heading hold <deg>` now wraps to ±180° and rounds, like MCP
  (`heading hold 400` had sent 327.67°). This fixed-point path is
  now only the fallback for older firmware (the f32 endpoint below carries 5.0).
- Disarm stops the engines at once (operator behaviour, proposal 0008): the DShot
  task played the disarm beep (with ~300 ms of sleeps) before reading the new target,
  so after every disarm, kill switch and failsafe included, the engines kept their
  last throttle for ~330 ms (bench LOG_0094). The target is now read first and
  `MotorStop` goes out on the next frame; beeps play only with zero targets and the
  engines at rest, and a throttle-up cancels one.
- SD writes are batched into multi-block writes (ULog recording): the writer wrote
  each queued chunk as it came, which left the file position off the sector grid, so
  every 512 B cost a sector read, a single-block write and its busy wait. An
  `imu-raw-log` build produced ~47 kB/s and got ~27 kB/s onto the card (LOG_0091:
  7924 dropouts, every stream at ~57 % of its rate); a normal build at ~33 kB/s
  ran at the edge (LOG_0090). Chunks are now collected up to `SD_WRITE_BATCH_SIZE`
  (16 KB) and written as whole sectors in one card command; the tail of less than a
  sector waits in RAM for the next write or the file close. The ~1 s flush now also
  runs while the writer is working through a backlog. +16 KB static RAM. Bench,
  eagle, `imu-raw-log`, armed at 30-70 %: 4 KB still lost 2-8 % of records while
  armed (LOG_0092); 16 KB lost none, and `elle-replay` reproduced the attitude
  exactly (LOG_0093).
- `elle-replay`: a ULog dropout stops the replay's sync until the next context,
  since a lost mag change or context leaves no break in the sample indices.
- A watchdog reset no longer leaves the FC dead (operator behaviour): the AON
  timer survives it, and the boot's `set_counter` on a running timer panicked
  into HardFault (no RTT, no DShot, no elevons) until a power cycle. Any watchdog
  reset hit it, a watchdog timeout included; the ESC-config mode switch made it
  show. The boot now stops the timer before reseeding it.
- ULog keeps its last data on `ulog stop` (ULog): the SD writer now writes the
  chunks still queued for the session before closing the file instead of
  discarding them.
- Mag calibration accepted a disturbed field: it now also requires the readings to
  sit on an earth-sized sphere (RMS radius 0.15–0.85 G) around the fitted centre,
  and filters spikes first. Dart logs had four "successful" calibrations with a
  3.3–7.6 G radius; the eagle's spikes (~(0, +5000, −6000) counts, 2–3 % of reads)
  alone satisfied the old 5000-count span check.
- MMC5616WA status masks: `MEAS_M_DONE` / `MEAS_T_DONE` named bits 0 and 1, which
  are the I3C `_int` flags (datasheet p12). Renamed to `*_INT` (one-shot polling
  unchanged); bits 4–7 added under their real names.
- Mag cal ignored at boot (operator behaviour): stored hard-iron offsets were
  accepted only below 100 000 counts, a 16-bit assumption, while the MMC5616WA
  reads signed 20-bit counts (±524 288). The eagle's x offset (~242 000) was
  rejected on every boot ("invalid data in flash"), so it ran without mag cal and
  its yaw locked onto the uncorrected field. The bound is now the sensor's full
  scale, and a rejection logs the values.
- Eagle attitude signs (operator behaviour, proposal 0003): pitch and roll both read
  reversed because the eagle's controller is mounted turned round, and the firmware
  had one sensor mapping for both airframes. New per-platform `BOARD_YAW_DEG`
  (eagle 180°, dart 0°) rotates accel, gyro and mag before the level-cal tilt. The
  dart is unchanged bit for bit; the eagle's stored level cal stays valid, its
  reported angles are now in the airframe's frame. `imu_raw_ctx.mount` holds the
  composed rotation.
- GNSS configuration on boot (operator behaviour): waiting for each CFG-VALSET
  acknowledgement gave up on the first UART error, and the framing / overrun
  flags left by the baud switch failed every key within milliseconds, so the
  module ran its defaults (1 Hz, default dynamic model, NMEA on). Read errors are
  now skipped until the 400 ms timeout, and event 140's text counts them. On the
  eagle a power-on boot now configures fully (`cfg_mask` 0x3FF, 5 Hz).
- GNSS boot after an MCU-only reset (flash, `cargo run`): the task now listens
  at 115200 for up to 1.2 s first and, when the module is already there, skips
  the 9600-baud reset and baud switch, which reached it as garbage and could
  abandon configuration. A power-on boot reaches GNSS up to 1.2 s later.
- GNSS baud probe: every baud change now discards the RX ring first. Bytes left
  over from 9600 still decoded as valid frames at 115200, so a 9600 module could
  pass for one already at 115200 and lose GNSS for the session.
- GNSS configuration mask after an MCU-only reset: the module does not answer a
  CFG-VALSET that changes nothing, so the dynamic-model group (already set from
  the last session) was reported lost (`cfg_mask` 0x3FE). An unanswered group is
  now read back with CFG-VALGET and counted as applied when the values are in
  place (`sam-m10q`: `build_valget`, `valget_matches`, `poll_matches`).
- RPC transmit over RTT (`elle_system::rpc::RttTx`): encoding a reply no longer
  runs inside a critical section, which held off every interrupt (the DShot
  executor included) for the whole send; a reply near 1 KB no longer panics the
  firmware (the COBS buffer was smaller than the worst-case encoding); a frame and
  its delimiter are written in one RTT write, so a full channel drops whole frames
  instead of gluing two together; an oversized message is an error instead of
  being dropped silently. Internal; no compatibility surface changes.

## [0.3.0] - 2026-10-02

### Added
- Yaw damper (`elle_control::yaw_damper`, proposal 0001): washed-out yaw rate into
  the eagle's differential thrust in Stabilized and AltitudeHold. Ships **inert**
  (`YAW_DAMPER_GAIN` = 0 on both airframes), so flight behaviour is unchanged.

### ULog
- **Breaking:** `nav.status` bit 5 now means *coasting*: no usable fix for more
  than `NAV_COAST_AFTER_MS` (300 ms), until position drops at 1 s. It used to be
  set whenever velocity was valid, which on a live stream was almost always. The
  bit is renamed `elle_nav::status::COASTING`. **RPC ICD:** `NavResp.status` bit 5
  changes meaning in the same way (layout unchanged).
- `controller` gains `yaw_damp` (float, the damper's command, 0 while it is off);
  57 B per message, up from 53. Added field, not breaking.

### Fixed
- Builds with Rust 1.99: `fetch_update` → `try_update` in the flash manager
  (clippy `-D warnings` failed on the deprecation).

## [0.2.0] - 2026-10-01

First tagged version. Everything before it was `0.1.0`; see `git log` for the
history. This entry records the baseline that later breaking changes are measured
against.

### Operator behaviour
- Gesture arming (throttle high, then zero thrust), kill switch, RC failsafe
  (warning 200 ms, timeout 300 ms); explicit arming only in pure RPC mode, where the
  failsafe ages host messages instead.
- Stabilized (±25° pitch, ±45° roll), AltitudeHold as a level hold, heading hold.
- Relay autotune with a ±20° envelope; saves deferred until disarm.
- Mag and level calibration; no flash write while armed.

### RPC ICD
- Control, safety, query, ULog, autotune, calibration and system endpoints as listed
  in `CLAUDE.md`, plus the `LogTopic` event topic. `GetBuildInfo` reports platform,
  features, turn compensation, loop rate and `git describe`.

### Flash profile
- Keys: 1 PID gains, 2 mag cal offsets, 3 level cal quaternion (`MAP_KEY_SLOTS` 4).

### ULog
- Message set and sizes as in `crates/elle-ulog/README.md`, including `nav`
  (observation mode), `esc_health`, `core1_load`, `loop_stages` and the
  `imu-raw-log` messages.

### Event codes
- As in `docs/OPERATIONS.md#event-codes`.

[Unreleased]: https://github.com/Ragarnoy/elle-rs/compare/v0.3.0...HEAD
[0.3.0]: https://github.com/Ragarnoy/elle-rs/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/Ragarnoy/elle-rs/releases/tag/v0.2.0
