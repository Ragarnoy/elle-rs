# Elle Flight Controller

Firmware for two RP2350 flying wings (Embassy async, `no_std`) plus a host tool.
This file is the developer/Claude reference. **How to fly, arm, calibrate and read
events is in [`docs/OPERATIONS.md`](docs/OPERATIONS.md)** — keep the two in sync when
behaviour changes.

## Documentation map

| Doc | What it is for |
|-----|----------------|
| [`README.md`](README.md) | Project overview, quick start |
| [`docs/OPERATIONS.md`](docs/OPERATIONS.md) | Operator guide: arming, failsafe, RC map, modes, calibration, autotune, ULog, LED and event code tables |
| [`TEST_PLAN.md`](TEST_PLAN.md) | Bench and field test procedures |
| [`STATE_DIAGRAMS.md`](STATE_DIAGRAMS.md) | Arming, failsafe, mode, autotune, calibration state machines |
| [`TODO.md`](TODO.md) | Feature backlog and items still awaiting hardware verification |
| [`docs/DART_PID.md`](docs/DART_PID.md) | How the current PID gains were derived from dart flight logs |
| [`docs/NAVIGATION_PLAN.md`](docs/NAVIGATION_PLAN.md) | Navigation plan: observation mode done, next steps |
| [`docs/ATTITUDE.md`](docs/ATTITUDE.md) | Attitude estimation: the turn problem, turn compensation (off), raw capture and replay, simulated results, how a mode gets enabled |
| [`docs/embassy-rp-sio-irq-fifo-flash-bug.md`](docs/embassy-rp-sio-irq-fifo-flash-bug.md) | Why the flash manager masks the SIO FIFO IRQ |
| [`tools/elle-rpc-host/README.md`](tools/elle-rpc-host/README.md) | Host TUI and `direct` commands |
| [`crates/elle-ulog/README.md`](crates/elle-ulog/README.md) | ULog writer and message set |
| [`.claude/skills/governor-calibration/SKILL.md`](.claude/skills/governor-calibration/SKILL.md) | Re-sweeping the RPM governor table |
| [`.claude/skills/flight-logs/SKILL.md`](.claude/skills/flight-logs/SKILL.md) | Reading ULog flight logs: finding files, timing, ESC health, sensor rates, build comparisons (`elle_log.py`) |
| [`.claude/skills/test-plan-runner/SKILL.md`](.claude/skills/test-plan-runner/SKILL.md) | Running TEST_PLAN.md rows through the `elle mcp` tools and recording results |
| [`.claude/skills/servo-zeroing/SKILL.md`](.claude/skills/servo-zeroing/SKILL.md) | Zeroing the elevons on the bench through `elle mcp` (re-zero or brand-new install): flush search, throw check, `ELEVON_*_TRIM_US`, reflash and verify |
| [`docs/VERSIONING.md`](docs/VERSIONING.md) | Semver for the workspace: compatibility surfaces, bump rules, release steps |
| [`CHANGELOG.md`](CHANGELOG.md) | Released versions and `Unreleased` changes |
| [`docs/changes/0002-esc-config-over-rpc.md`](docs/changes/0002-esc-config-over-rpc.md) | AM32 ESC configuration through the FC: ESC-config boot mode, endpoints, host policy, MCP gates |
| [`docs/changes/`](docs/changes/README.md) | Change proposals for flight-safety and breaking changes (process + `TEMPLATE.md`) |
| [`docs/archive/`](docs/archive/) | Superseded design specs (sensor drivers), kept for reference |

## Project Structure

Cargo workspace:

- **`crates/elle-eagle/`** — twin-engine flying wing binary
- **`crates/elle-dart/`** — single-engine binary (same stack, `platform-dart` config)
- **`crates/elle-app/`** — the application both binaries run: boot sequence, flight and RPC control loops, RPC dispatch, ULog per-tick logging, shared tasks. The binaries keep only pins, engine setup, `bind_interrupts!`, `led_task` and `main()` — **make behaviour changes here, once**, not in a binary.
- **`crates/elle-system/`** — `FlightController` (the flight law plus PWM, watchdog, supervisor, RC link state, events) and the RPC transport
- **`crates/elle-hardware/`** — drivers and tasks: `crsf`, `dshot`, `event`, `flash`, `gnss`, `imu`, `led`, `pwm`, `sd_writer`, `timing`, `watchdog`, the ULog logger
- **`crates/elle-control/`** — pure algorithms, host-testable: `arming`, `attitude`, `autotune`, `beep`, `board_check`, `commands`, `filter`, `flight_law`, `frame_buf`, `governor`, `gyro_bias`, `heading`, `level_cal`, `mixing`, `pid`, `sensor_retry`, `write_batch`
- **`crates/elle-config/`** — every tunable constant and per-platform value (`lib.rs`, `lut.rs`, `profile.rs`)
- **`crates/elle-rpc-icd/`** — shared RPC Interface Control Document
- **`crates/elle-ulog/`** — `no_std` ULog encoder
- **`crates/elle-error/`** — error types
- **`crates/elle-nav/`** — navigation, hardware-independent and host-tested: home frame (sguaba NED), estimator, L1 guidance. Runs in **observation mode** only (logged, never applied); see [`docs/NAVIGATION_PLAN.md`](docs/NAVIGATION_PLAN.md)
- **`drivers/`** — vendored sensor drivers: `mmc5616wa` (mag), `sam-m10q` (GNSS), `icm45686` (rev B IMU), `bmp581` (rev B baro), `bmp390` (baro, local fork patched over crates.io)
- **`tools/elle-rpc-host/`** — host CLI (TUI dashboard + `direct` commands) and `elle mcp`, an MCP server on stdio that holds the probe for an agent (engines only with `--dangerously-allow-motors`; see its README)
- **`tools/elle-replay/`** — replays an `imu-raw-log` ULog through the firmware's attitude pipeline on the host and checks it reproduces the logged attitude exactly, at the sample rate the log's `imu_raw` times give (`rate.rs`: 1000 Hz on rev A, 800 Hz on rev B, within 3 %; any other is refused) (`elle-replay LOG.ulg [--csv out.csv] [--compare] [--mag-axes DEG] [--json]`; `report.rs` holds the analysis as a value, which `--json` prints and `elle mcp`'s `replay` tool reads). `--compare` also runs Madgwick, Mahony and VQF from uf-ahrs with and without turn compensation and accel gating on the same inputs, and scores all of them against a gyro-only reference through turns (`reference.rs`: anchored on the accel's gravity direction in straight and level flight, drift closed at the next anchor). `--simulate out.ulg [--wind-north/--wind-east/--vibration/--gyro-bias-dps]` writes a simulated flight (`sim.rs`) and analyses it, adding a score against the simulated truth; `--score-by-rate` scores by turn rate instead of bank, for the vehicle ground test (TEST_PLAN 7.2). `examples/law_stream.rs` rebuilds a flight-law input stream from a flight ULog for the 0007 equivalence oracle; `--mag-axes DEG` adds the firmware filter with the fed mag's chip axes turned DEG more than the log did (proposal 0010; `examples/mag_axes_still.rs` checks it against the accel at still rests)

## Building

### Firmware

Target is RP2350 (`thumbv8m.main-none-eabihf`), set in `.cargo/config.toml`. Same
commands in `crates/elle-dart`.

```sh
cd crates/elle-eagle
cargo build --release                                                          # flight mode (CRSF/ELRS)
cargo build --release --no-default-features --features rpc-control,gnss        # RPC ground test mode
cargo build --release --no-default-features --features rpc-control,rpc-rc,gnss # RPC monitoring + RC flight control
cargo run --release --no-default-features --features rpc-control,gnss          # flash via probe-rs
```

**Do not omit `gnss` from RPC builds.** It is in `default`, and
`--no-default-features` drops it — the GNSS task is then never compiled or spawned,
so the TUI shows no satellites and no GNSS log lines at all, which looks exactly like
a hardware or reception failure.

Feature flags (both binaries; they forward to `elle-app`):
- `rpc-control` — postcard-RPC server over RTT. **Mutually exclusive with `defmt-logging`** (both define `_SEGGER_RTT`), enforced by `compile_error!` in each `main.rs`. Also enables `elle-hardware/esc-config` (the ESC-config boot mode, below). Also enables `elle-hardware/ulog-flash-count`: the one-off legacy flash ULog count ~5 s after boot that `ulog info` reports. It holds Core 0 for ~26 ms, so flight builds don't run it.
- `rpc-rc` — in RPC mode, pilot commands come from the RC receiver (gesture arming, kill switch, RC failsafe) while the TUI monitors. **Requires `rpc-control`** (`compile_error!` in `elle-app`).
- `defmt-logging` — defmt over RTT (default). The macros are always compiled; without this feature they are no-ops.
- `gnss` — SAM-M10Q task (default). Enables `elle-hardware/gnss` and the navigator (`elle-nav`, observation mode). `rpc-control` also enables `gnss-gsv` (satellites in view).
- `performance-monitoring` — timing instrumentation (`TimingMeasurement` is a no-op stub without it).
- `tap-cal-lock` — the double-tap never starts a calibration (mag or level): `elle-hardware` never enables the ICM-42686's tap detection (no event 120, no tap register reads on Core 1). Event 121 at boot and `BUILD_FEATURE_TAP_CAL_LOCK` in `GetBuildInfo` report it. RPC calibration commands are unaffected.
- `imu-raw-log` — every 1 kHz IMU sample as the raw 20-bit FIFO integers (`imu_raw`, batches of 10; rev B: every 800 Hz sample, the mean of four frames) plus the mag as fed (`imu_raw_mag`) and the AHRS/bias/mount state (`imu_raw_ctx`, every 1000 samples and on change), ~20 kB/s: enough for a host replay to reproduce the attitude angles exactly (`elle_control::imu_raw`), and for sizing `GYRO_RATE_LPF_HZ`. `attitude_data` drops to 50 Hz and the ULog queue doubles to 128 slots (+~37 kB RAM). Bench and test flights.

- `board-rev-b` — the rev B board (proposal [0013](docs/changes/0013-board-rev-b.md)): its flash layout and linker limit, `-B` platform name, and **arming refused** (`elle_config::ARMING_ALLOWED`, event 180). The IMU is an ICM-45686 at **800 Hz** (`drivers/icm45686`; 3.2 kHz in the chip, four FIFO frames averaged per sample so engine vibration near 800 Hz doesn't fold into the control band; checked against DS-000577; the errata aren't published, what is known of them is in 0013: never put the FIFO in stream mode; **never run on hardware**), the second one (U6) is put to sleep, and `tap-cal-lock` is implied. The boot stops if the sample rate is not 800 Hz within 3 % (event 182). The barometer is a BMP581 (`drivers/bmp581`, never run on hardware either): it publishes new conversions only, reading each twice. Mag and barometer drop out alone and are started again every 2 s, the mag **only while disarmed** (`elle_control::sensor_retry`, `imu::ARMED`, events 185–188 instead of 48); a mag that comes back sets the heading at once (`AttitudePipeline::align_heading`); `imu/clean_i2c.rs` clears what embassy-rp leaves behind after a failed transfer. Work for it must not change rev A images: compare with `tools/rev-a-identity.sh BASE HEAD` (the one exception, by the owner's decision, is the boot check, below).

CRSF telemetry TX and ULog are always compiled in.

### Feature powerset check

```sh
cargo hack check -p elle-eagle --feature-powerset --exclude-features defmt-logging,default,rpc-rc,board-rev-b --release
cargo hack check -p elle-dart  --feature-powerset --exclude-features defmt-logging,default,rpc-rc,board-rev-b --release
```

### Host tool and tests

The workspace defaults to thumbv8m, so host crates need an explicit target:

```sh
cargo build -p elle-rpc-host --target x86_64-unknown-linux-gnu
cargo test  -p elle-control  --target x86_64-unknown-linux-gnu                          # eagle config
cargo test  -p elle-control  --target x86_64-unknown-linux-gnu --features platform-dart  # dart config
cargo test  -p elle-control  --target x86_64-unknown-linux-gnu --features board-rev-b --test board_rev_b --test attitude --test attitude_seed --test board_orientation --test imu_raw --test imu_rate  # rev B
cargo test  -p elle-nav      --target x86_64-unknown-linux-gnu
cargo test  -p elle-ulog     --target x86_64-unknown-linux-gnu   # header fits the 4 KB buffer
cargo test  -p elle-replay   --target x86_64-unknown-linux-gnu   # synthetic log, end to end
cargo test  -p elle-rpc-host --target x86_64-unknown-linux-gnu   # MCP engine and ESC-write gates, …
cargo test  -p mmc5616wa -p sam-m10q -p icm45686 -p bmp581 --target x86_64-unknown-linux-gnu
cargo test  -p bmp390 --lib --features sync --target x86_64-unknown-linux-gnu  # --lib: its example doesn't build here
cargo test  -p bmp390 --doc --features sync --target x86_64-unknown-linux-gnu
cargo run   -p elle-replay   --target x86_64-unknown-linux-gnu -- logs/LOG_NNNN.ulg
```

### CI

`.github/workflows/ci.yaml` on every PR: release builds of eagle and dart × flight /
`rpc-control,gnss` / `rpc-control,rpc-rc,gnss`, and of `board-rev-b` × flight / RPC+RC; `cargo fmt --check`; both powerset
checks; clippy `-D warnings` on both airframes (flight and RPC+RC) and the host tool;
`elle-rpc-host` tests (MCP engine and ESC-write gates, …);
`elle-control` tests for both platforms (governor step response, control directions, level cal,
autotune, arming, …, the attitude pipeline and raw IMU capture); `elle-nav` tests (geodesy, estimator,
closed-loop L1 line and loiter with wind); `elle-ulog` (header size); `elle-replay` (clippy,
and a synthetic log written by the firmware encoder, replayed end to end); the `mmc5616wa`,
`sam-m10q`, `icm45686`, `bmp581` and `bmp390` driver tests. Every cargo build, check, clippy and test there runs
`--locked`, so commit `Cargo.lock` with any dependency change.

## Pin Map

| Pin | Function | Bus/Peripheral |
|-----|----------|----------------|
| PIN_0 | SPI0 MISO | ICM-42686 IMU |
| PIN_1 | SPI0 CS | ICM-42686 IMU |
| PIN_2 | SPI0 SCLK | ICM-42686 IMU |
| PIN_3 | SPI0 MOSI | ICM-42686 IMU |
| PIN_5 | IMU INT1 | DATA_RDY (async GPIO) |
| PIN_8 | I2C0 SDA | MMC5616WA mag + BMP390 baro |
| PIN_9 | I2C0 SCL | MMC5616WA mag + BMP390 baro |
| PIN_10 | WS2812B LED | PIO0 SM2 + DMA_CH2 |
| PIN_11 | DShot right engine | PIO2 (eagle only) |
| PIN_12 | Elevon right | PWM slice 6 A |
| PIN_13 | Elevon left | PWM slice 6 B |
| PIN_14 | DShot left / single engine | PIO1 |
| PIN_20 | UART1 TX | CRSF telemetry (DMA_CH4) |
| PIN_21 | UART1 RX | CRSF receiver (DMA_CH3) |
| PIN_23 | SD CARD_DETECT | GPIO input (active-low) |
| PIN_24 | SPI1 MISO | SD card |
| PIN_25 | SPI1 CS | SD card |
| PIN_26 | SPI1 SCK | SD card |
| PIN_27 | SPI1 MOSI | SD card |
| PIN_28 | UART0 TX | SAM-M10Q GNSS (config writes) |
| PIN_29 | UART0 RX | SAM-M10Q GNSS (`BufferedUart`, UART0_IRQ) |

On rev B, PIN_6 is the second IMU's chip select (driven high before the first SPI clock, for
good) and PIN_4 a clock input of both IMUs that the firmware leaves alone.

DMA: CH1 flash, CH2 LED, CH3 CRSF RX, CH4 CRSF TX, CH5 SD TX, CH6 SD RX. CH0 and CH7
are free — the GNSS UART is interrupt-buffered because only `BufferedUart` implements
`embedded-io-async`.

## Architecture

### Cores and tasks

- **Core 0, thread executor:** control loop (`elle_app::boot::run` → `flight::run_flight` or `rpc::run_rpc`), flash manager, SD writer, LED, CRSF RX/TX, GNSS, supervisor, RPC server.
- **Core 0, interrupt executor** (`EXECUTOR_DSHOT` on SWI_IRQ_0, priority P2, set up in each binary): the DShot task alone, so thread-executor stalls can't delay its frames. In an ESC-config boot it runs `esc_config_task` instead (below). Flash operations still pause it (interrupts off), which is fine because they only happen disarmed. This makes `executor-interrupt` and the SIO FIFO masking load-bearing ([embassy-rp bug note](docs/embassy-rp-sio-irq-fifo-flash-bug.md)).
- **Core 1:** `imu_task` — ICM-42686 over **blocking** SPI0 (DMA IRQs are bound on Core 0's NVIC), Madgwick AHRS, level cal. `i2c_sensors_task` (spawned by it, `elle_hardware::imu::i2c_sensors`) — MMC5616WA + BMP390 on interrupt-driven I2C0 (`I2C0_IRQ` bound in `elle-app`, enabled on Core 1), shared through an async `I2cDevice`, mag calibration, vario. It publishes the offset-corrected field in `MAG_FIELD`; the IMU task applies the mount and fuses it.

`main()` first asks `elle_hardware::board_check::wrong_board()` (proposal 0013, every build):
`elle_control::board_check::program_repeats_at` compares the program's first 64 words with
what stands at each power of two from the end of the program region to the size the image
was built for. A match means a smaller chip that drops address bits, where a settings save
would overwrite the program: the boot stops with the LED rapid-flashing red and nothing else
started. Plain XIP reads, no JEDEC ID: that takes the flash out of XIP on every boot. A
rev B image has nothing to compare. Keep it ahead of the flash manager and of every pin.

`boot::run` waits for the IMU and the supervisor barrier, loads PID / mag cal / level
cal from flash, builds the `FlightController`, then hands it by `&mut` to the loop.

### Control loop

200 Hz: `CONTROL_LOOP_PERIOD_MS = 5` (matching the 5 ms servo frame) is the source of
truth; `CONTROL_LOOP_FREQUENCY_HZ` and `CONTROL_LOOP_DT` derive from it, and so must
anything time-based (ULog divisors, debounces, filter weights: write them in seconds or
Hz, not ticks). The tick counter runs free (wrapping), so any divisor keeps a steady cadence. The ticker is phase-locked to the elevon PWM:
`support::align_ticker_to_pwm` starts it so every tick falls `CONTROL_PWM_LEAD_US`
(1.5 ms) before a PWM wrap, and the pulses a tick writes latch at that wrap (both run
from the crystal at the same period, so the phase holds). After a stall (flash write)
the ticker realigns instead of bursting (`support::resync_after_stall`).

Each tick: read commands (CRSF in flight mode, `RPC_CMD_CHANNEL` + accumulated RPC state
in RPC mode), kill switch, `FlightController::update` with the latest attitude, publish
engine output via `engines::publish_engine_output` (always both eRPM targets; the
single-engine task reads only the left), autotune step, failsafe check, heading hold,
LED, ULog, deferred flash saves. RPC handlers only send `RpcCommand`s to the loop; they
never touch hardware.

Arming, failsafe and kill-switch *behaviour* is described in
[`docs/OPERATIONS.md`](docs/OPERATIONS.md#arming-and-disarming). Code:
`elle-control/src/arming.rs` (gesture: `ARM_THROTTLE_HIGH_RAW`, then zero thrust via
`throttle_curve_lut`), `FlightController::check_failsafe` / `RcLinkState`
(`RC_WARNING_MS` 200 / `RC_TIMEOUT_MS` 300), kill switch at the top of the loop in
`flight.rs` / `rpc.rs`. In pure RPC mode `explicit_arming_only` disables the gesture and
the failsafe ages `elle_system::rpc::HOST_LAST_RX_MS` instead of RC frames.

### Controller (`elle-control/src/flight_law.rs`, `elle-system/src/system.rs`)

The control law is `elle_control::flight_law::FlightLaw::step(&LawInputs, dt)`
(proposal [0007](docs/changes/0007-host-flight-law.md)): commands, attitude, the tick's
`now` and the Core 1 verdict in; an `ElevonCommand`, the output snapshot and the
held/stale/mode-change events out. It reads no clock and touches no hardware, so it
runs on the host. `FlightController` owns it and does the rest: the clock, the PWM
write (`LawOutputs::write` through `ElevonOutput`), emitting events, the watchdog and
supervisor, and the RC link state machine (`check_failsafe`). The firmware passes
`dt = CONTROL_LOOP_DT`. `crates/elle-control/tests/flight_law_equivalence.rs` runs the
pre-0007 `system.rs` (a hashed copy) and today's file side by side on recorded streams
until 0007 is Implemented.

- Stabilized: stick → attitude setpoint (pitch ±25° dart / ±15° eagle, ±45° roll), EMA with time constant `SETPOINT_FILTER_TAU_S` (68 ms; `SETPOINT_FILTER_ALPHA` is derived per tick) with each step capped at `MAX_SETPOINT_RATE_DEG_S` (90°/s). The autotune override bypasses both.
- AltitudeHold is a 0°/0° level hold for now.
- Heading hold (`elle-control/src/heading.rs`) replaces the roll setpoint in Stabilized.
- Yaw damper (`elle-control/src/yaw_damper.rs`, proposal [0001](docs/changes/0001-eagle-yaw-damper.md)): in Stabilized and AltitudeHold, the yaw rate goes through a washout (`YAW_DAMPER_WASHOUT_S`) and a gain, is clamped to `YAW_DAMPER_MAX`, and is added to the **differential thrust** yaw only, never to `mix_elevons`. It resets whenever the PID is off, at low throttle, and with no attitude. `YAW_DAMPER_GAIN` is 0 on both airframes (inert) until the proposal's gate 1.
- PID outputs are scaled by `PID_SCALE` (5.0). `mix_elevons` reports `MixSaturation`; the PID freezes an axis's integral when its error would push further into a saturated direction (previous tick's flags) and always lets it unwind. Each elevon saturates at its **trimmed** stop (`ELEVON_LEFT_MIX_MAX` etc. in `elle-config`: where trim plus the 1000–2000 µs clamp ends its travel, eagle left 0.8 / right 0.8), not at ±1.
- `PITCH_INVERT` / `ROLL_INVERT` apply to **stick input only** (`elle-control/src/commands.rs`); the PID compares against raw attitude. Anything fed to the autotuner must use raw attitude too.
- Autotune (`elle-control/src/autotune.rs`): `update(pitch_deg, roll_deg, tick)` measures its own axis and enforces the ±20° envelope on both from settling on. Both loops call `support::guard_autotune` before it every tick; it aborts and restores gains once the run loses the aircraft (`check_run_conditions`: kill, disarm/failsafe, attitude controller off, no attitude). A run never changes axis. Crossings and relay flips use `AUTOTUNE_HYSTERESIS_DEG`; `validate_result` also caps the tuned axis's Kp/Kd change at `AUTOTUNE_MAX_GAIN_RATIO` (Ki is exempt, see its doc).
- Elevons are on hardware PWM slice 6 at a 1 MHz count (`elle-hardware/src/pwm.rs`), 200 Hz frames (`REFRESH_INTERVAL_US` = 5 000; digital servos on both airframes); the compare latches at wrap, so output is always the latest command, ≤ 1 frame (5 ms) old; with the tick phase-locked to the wrap it is ~1.3 ms (ULog `controller.pwm_counter_us`).

### IMU pipeline (`elle-hardware/src/imu/driver.rs`, `elle-control/src/attitude.rs`)

Written for rev A (ICM-42686-P, 1 kHz). A `board-rev-b` build runs the same code with the
ICM-45686 at 800 Hz: everything counted in samples derives from `IMU_UPDATE_FREQUENCY_HZ`,
INT1 is the FIFO threshold (the four frames of one sample) instead of DATA_RDY, and there is no double-tap.
Never write 1 kHz or 1 ms into code that counts samples. The shared log lines still say
ICM-42686 on rev B: renaming them would change the rev A images.

Steps 2–6 per sample are `elle_control::attitude::AttitudePipeline` (host-testable,
the code a log replay runs); the driver keeps the FIFO, bias estimation, level-cal
collection and publishing. The pipeline also holds **turn compensation**
(`AHRS_TURN_COMP`: `Off` by default, `Centripetal`, `GnssAccel`) and an optional accel
gate (`AHRS_ACCEL_GATE_G`); with a mode on, the IMU task hands it each new GNSS solution.
Off and ungated it is the plain Madgwick update bit for bit. Why and how it gets turned
on: [`docs/ATTITUDE.md`](docs/ATTITUDE.md), TEST_PLAN Part 7.

1. INT1 DATA_RDY wakes the task; it drains the FIFO, fusing every sample in order, up to `IMU_MAX_DRAIN` (32) per wake-up, publishing only the newest attitude (event 45 on multi-sample drains, rate-limited).
2. Gyro bias (`elle_control::gyro_bias`) is measured over the first still second and subtracted from every sample. `IMU_STATUS.calibrated` means "bias measured".
3. The offset-corrected mag is turned from the MMC5616WA's axes onto the IMU's (`MAG_AXES_YAW_DEG`: eagle 90°, dart 0° until its gate; proposal 0010; an exact axis swap in `attitude::mag_axes`, inside `mag_to_airframe`). Then the level-cal mount quaternion, then the per-airframe board orientation (`BOARD_YAW_DEG`: eagle 180°, dart 0°; proposal 0003), rotate accel, gyro and (offset-corrected) mag into the airframe frame before the AHRS. The pipeline holds the composed rotation (`mount` = board × level; `set_level_mount`); the stored level cal is the raw-sensor tilt alone.
4. Madgwick AHRS (uf-ahrs) at 1 kHz, 9-DOF once a mag reading exists; a zero accel or mag vector falls back to fewer sensors, so every sample is integrated; on a mag I2C error `MAG_FIELD` is set to `None` so a stale vector is never fused.
5. **Roll and roll rate are negated** after the quaternion → Euler conversion (this PCB orientation).
6. Rates published for the PID pass through a 2nd-order Butterworth low-pass (`GYRO_RATE_LPF_HZ` = 30); the AHRS integrates unfiltered gyro.

Any I2C error on mag or baro takes **both** off the bus (`i2c_bus_failed`, event 48; rev B: only the one that failed).
Mag health (`elle_control::mag`, in the mag task before `MAG_FIELD`): a median-of-3 spike filter (event 119) feeding the hard-iron calibration (rejects too little rotation or a non-earth-sized field), and `MagHealth`, which judges the corrected field (0.15–0.85 G, not frozen) and reports 117/118. Only with `MAG_GATE_ENFORCED` (off until a proposal) does the AHRS get the despiked field and lose it when unfit; off, it fuses the raw corrected reading as before: the dart's field leaves the band for much of its flights. The boot runs the MMC5616WA's saturation self-test (datasheet p19); a failure keeps the mag off (event 49).
Mag ~10 Hz, baro ~20 Hz (`MAG_READ_INTERVAL_TICKS` / `BARO_READ_INTERVAL_TICKS` at 1 kHz). The MMC5616WA runs in continuous mode at `MAG_ODR_HZ` (50; datasheet maximum 75 Hz at the default bandwidth with auto SET/RESET), checked by reading ODR back at init.
They run in their own task, so bus transfers never hold up a 1 kHz sample, and every I2C operation has a 20 ms timeout (rev B's barometer read, three transfers: 60 ms) (a stuck bus disables both instead of hanging Core 1). `elle_hardware::timing::CORE1_LOAD` accumulates IMU busy time per wake, the longest mag and baro read durations and the largest FIFO drain; the control loop logs and resets it about once a second as ULog `core1_load`.

### DShot and RPM governor (`elle-hardware/src/dshot.rs`, `elle-control/src/governor.rs`)

- `dshot_task` (eagle, PIO1 + PIO2) / `dshot_single_task` (dart, PIO1) owns the engines: 2 s MotorStop burst to arm the ESCs (`ARM_DURATION_MS`), spin direction asserted every boot from `ENGINE_SPIN_REVERSED` (6 commands, **no** `SettingsSave` — no ESC EEPROM wear), then a 1 kHz loop that takes eRPM targets from `DSHOT_THROTTLE` and sends via `read_extended_telemetry()` (both engines joined), falling back per engine to fire-and-forget while running after 100 telemetry failures (re-enabled on any answered frame at a commanded stop; no reply while a beep may be sounding, `BEEP_ESC_QUIET_MS`, counts as neither a link miss nor a fallback failure). If an ESC doesn't answer right after the boot configuration, it is configured when it first does. Arm/disarm beeps come in via `BEEP_SIGNAL` and are played one frame slot at a time by `elle_control::beep` (proposal 0008): the loop takes the target first, and a beep only takes a slot with zero targets and the engines at rest, so a beep never delays a stop or throttle.
- The governor converts target eRPM to DShot with a feed-forward table (`GOVERNOR_FF_TABLE` in `elle-config/src/lut.rs`) plus PI. **Governor output 0 is DShot 48 = minimum spin, not a stop**: `MotorStop` and the fabricated zero reading are gated on `target_erpm == 0` only.
- All governor clamps use `GOVERNOR_DSHOT_MAX` — the platform's stall/saturation boundary, not `DSHOT_THROTTLE_MAX`. A compile-time assert ties it to the last table entry. Current: eagle 1498 (`MAX_ERPM` 142,100), dart 1998 (107,100; 3-blade prop, ESC reversed).
- The telemetry spike filter (`GOVERNOR_ERPM_MAX_JUMP`) is bounded by `MAX_CONSECUTIVE_SPIKE_REJECTS` (20) so a stale reading can never latch the output shut. Regression tests: `crates/elle-control/tests/governor_step_response.rs`.
- The send loop is paced by `elle_control::dshot_pace::next_deadline_us`, not a `Ticker`: after a stall it skips missed ticks instead of replaying them back to back, and frames stay ≥ `DSHOT_MIN_FRAME_GAP_US` apart. A push while the previous frame is still on the wire truncates it (embassy-dshot issue #8), and the ESC may read the splice as a beep or a throttle pulse.
- A stopped engine gets `MotorStop` **with** a telemetry request (`command_with_extended_telemetry`), so EDT flows at idle. `elle_control::esc_link::EscLink` counts unanswered requests: `ESC_SILENT_FRAMES` in a row → event 160/161; when the ESC answers again (or answers for the first time after missing the boot configuration), it is re-sent spin direction + EDT once it has been stopped and answering for `ESC_RECONFIGURE_SETTLE_FRAMES` (162/163). An ESC answers with eRPM whether or not EDT is on, so `EdtWatch` also re-sends the configuration (while stopped) when `ESC_EDT_CONFIRM_FRAMES` answered frames bring no EDT frame, up to `ESC_EDT_MAX_RETRIES` times, then reports 164/165: on the eagle the boot configuration failed silently in about half the sessions. Reply, timeout, corrupt-reply, EDT-frame and re-configuration counts go to ULog `esc_health`.
- Recalibrate with the `governor-calibration` skill. A sweep in the wrong spin direction peaks early and falls off.

### ESC-config boot mode (`rpc-control` builds; proposal 0002)

AM32 ESC settings are read and written through the FC, ESC leads plugged in. A
second boot mode, entered only by a reboot the firmware forces itself:

- `elle/esc/mode/enter` → handler refuses if armed (171, `ESC_MODE_REFUSED_ARMED`) → `RpcCommand::SwitchBootMode` → the RPC loop refuses if armed or an eRPM target ≠ 0 (171), else event 170, stops ULog, and `watchdog::reboot_into(EscConfig)` after `ESC_REBOOT_DELAY_MS`: magic pair (`ESC_CONFIG_MAGIC` + complement) in watchdog scratch 0/1, `trigger_reset`.
- `main()` calls `elle_hardware::boot_mode::init(&mut watchdog)` first: it reads and **clears** the scratch pair and decides with `elle_control::boot_mode::decide` (pair valid **and** `ResetReason::Forced`; host-tested). `boot_mode::current()` / `is_esc_config()` for the rest of the boot. Any other reset is a normal boot.
- ESC-config boot: the binaries put `esc_onewire_rp::OneWireUart` on PIO1 SM0/1 (`PIN_14`) and, eagle, PIO2 (`PIN_11`) instead of DShot, and spawn `elle_hardware::esc_config::esc_config_task` on `EXECUTOR_DSHOT` (a > ~230 µs gap inside a UART frame splits it). Nothing sends DShot, so each AM32 app resets itself after ~2 s and stays in its bootloader (line high). `boot::run` calls `fc.lock_arming()` (arming refused, 172); the loop refuses `writes_flash()`, level cal and ULog peeks (178); the flash manager skips the ULog count; LED double blink orange; CRSF `ESCCFG`.
- The task runs **one whole `esc_session` operation per request** (`esc_config::request`, sequence-numbered, so a late reply never answers the next request) and keeps each connected ESC's `(ConnectResponse, Layout)` like the esc-config-rs relay. Writes are read back and compared (byte 2 excepted, `esc_write_mismatch`): `EscError::Verify`, events 175–177.
- Handlers (`elle-app/src/rpc_esc.rs`) are **`async`** in `define_dispatch!` (the only ones): they wait up to `ESC_OP_TIMEOUT_MS` (4 s; host waits `ESC_HOST_TIMEOUT_MS`, 5 s) and stamp `HOST_LAST_RX_MS` every `ESC_HOST_STAMP_MS` meanwhile. Normal boot: ESC ops answer `NotConnected`; no reply in time: `NoReply`; dart `Right`: `Link`.
- ESC operations and `enter` / `exit` wait for `flight_state::RPC_LOOP_RUNNING` (boot's flash loads done; `enter` answers `ESC_MODE_BUSY` before), so no boot-time flash access overlaps an ESC frame and an accepted switch reboots within a tick plus `ESC_REBOOT_DELAY_MS` (longer only while the SD writer closes the ULog file, `sd_writer::SD_FILE_OPEN`; still open after `ESC_REBOOT_SD_WAIT_MS` cancels the switch, 171). The host waits that long before reattaching (`esc::REBOOT_WAIT`).
- `elle/esc/mode/exit` connects both ESCs, then sends Run to both back to back (best effort), then reboots normally.
- The firmware never interprets AM32 bytes. Decoding and the host policy (edits bytes 5..48, restores 5..192 with the layout check) are `esc_protocol::am32_config` / `esc_protocol::policy`, used by `tools/elle-rpc-host/src/esc.rs`.

### Watchdog and supervisor

- Hardware watchdog (`elle_hardware::watchdog`), `WATCHDOG_TIMEOUT_MS` = 500, fed every control tick. The flash manager feeds `FLASH_OP_WATCHDOG_MS` (6 s) before each flash request and before the idle ULog count.
- The supervisor sequences startup through the `SUP_*_READY` / `SUP_START_*` signals (LED, then IMU, then flight controller). Core 1 sends a heartbeat; `check_core1_health` disables the attitude controller when it stops for `CORE1_HEALTH_TIMEOUT_MS` (events 70/71), and `supervisor_check` then no longer feeds the watchdog, so the chip resets ~2.5 s after the last IMU sample, armed or not.

### Flash persistence (`elle-hardware/src/flash/`)

- The layout is `elle_config::flash_map` (`REV_A` / `REV_B`), shared with both `build.rs` files, which set the linker's program size from it. Addresses below are rev A's; rev B has settings at 0x1F0000–0x1FFFFF and no legacy ULog region.
- Profile region 0x200000–0x20FFFF: `sequential-storage` MapStorage, `MAP_KEY_SLOTS = 4`. Entries are `elle_config::profile::ProfileEntry` — **1** PID gains (32 B), **2** mag cal offsets (12 B), **3** level cal quaternion (16 B); never renumber. A new entry needs `MAP_KEY_SLOTS` raised.
- **Policy: one setting per key, all access through `sequential-storage`.** Clearing a setting (`clearpid`, `mag cal clear`, `level cal clear`) is `FlashRequest::ClearProfileEntry`, which calls `remove_item` on that key only (the RP flash driver is `MultiwriteNorFlash`); boot then falls back to firmware defaults. Never erase the profile region directly. The loaders still treat zero mag offsets and an identity mount as "not calibrated", which is what older firmware stored on clear.
- ULog region 0x210000–0xFFFFFF: legacy queue, still served by extract/erase RPC.
- **No flash write while armed.** A write pauses Core 1 and blocks Core 0 (DShot included). Autotune saves are deferred until disarm; calibration results are only collected when disarmed; RPC commands with `writes_flash()` are refused while armed (event 63).
- `IGNORE_PID_FLASH` (true on the dart only): PID gains are never loaded or saved; firmware defaults always apply.
- The flash manager masks the SIO FIFO IRQ around writes — see the [embassy-rp bug note](docs/embassy-rp-sio-irq-fifo-flash-bug.md).

### Shared state

**`SignalCache<T>`** (`elle-hardware/src/signal_cache.rs`) — `Signal` + `Mutex<Cell<T>>`: `publish()`, `read_cached()`, `try_take()`.

- `ATTITUDE` (`elle-hardware/src/imu.rs`) — AHRS attitude + filtered rates at 1 kHz; the control loop `try_take()`s it.
- `MAG`, `BARO` (same file) — raw mag counts (~10 Hz), pressure/temp/altitude (~20 Hz); read by CRSF telemetry, RPC and ULog.
- `GNSS` (`elle-hardware/src/gnss.rs`) — latest `GnssData` for the navigator, ULog, RPC and CRSF. `sample_us` is the solution's receive time (new-solution detection and ageing); lat/lon are degrees × 10⁷.
- `FLIGHT_STATE`, `CONTROLLER_OUTPUT` (`elle-app/src/flight_state.rs`) — published by the RPC loop for the status and controller-output handlers.
- `DSHOT_THROTTLE` / `ENGINE_CACHE` / `BEEP_SIGNAL` (`elle-hardware/src/dshot.rs`) — eRPM targets in, per-engine telemetry out.
- `RPC_CMD_CHANNEL` + `RpcCommand` (`elle-app/src/rpc_handlers.rs`) — RPC handler → loop.
- `EVENT_CHANNEL` (`elle-hardware/src/event.rs`) — `elle_event!` → `log_publisher_task` → `LogTopic`.
- `ULOG_ENABLED`, `ULogState` / `ULOG_ITEM_SIGNAL` (`elle-app/src/rpc_app.rs`) — RPC ULog control and legacy flash extraction. `FLASH_REQUEST_SIGNAL` is single-valued: recording must stop before extraction (the host does this).
- Calibration signals: `MAG_CAL_*` / `MAG_CALIBRATION_SIGNAL` and `LEVEL_CAL_*` / `LEVEL_CALIBRATION_SIGNAL` cross Core 0 ↔ Core 1; `MAG_CAL_PROGRESS` is the live sample count. Level-cal Core 0 plumbing is in `elle-hardware/src/imu/level_cal.rs`.

### RPC transport and protocol

postcard-RPC over RTT (`elle-system/src/rpc.rs`):
- Up channel 0: defmt · Up channel 1: RPC TX (COBS) · Down channel 0: RPC RX (COBS). All `NoBlockSkip`: a write that doesn't fit is dropped whole. **Not `BlockIfFull`**, which would spin Core 0 until the watchdog fires once the host stops reading.
- `RttTx` (async mutex, so encoding never runs with interrupts masked; COBS into a worst-case-sized buffer and **one RTT write per frame, delimiter included**, so a full channel loses whole frames, never glues two together; an oversized message or a dropped frame is `WireTxErrorKind::Other`, non-fatal to the server), `RttRx` (frame reassembly, 100 µs poll; stamps `HOST_LAST_RX_MS`), `ElleWireSpawn` stub (no spawned handlers: all blocking, the ESC ones async).
- ICD in `crates/elle-rpc-icd/src/lib.rs` (`endpoints!` / `topics!`); dispatch via `define_dispatch!` in `elle-app/src/rpc_app.rs`; server loop in `elle-app/src/tasks.rs` `rpc_server_task()`.

Endpoints — control: SetThrottle, SetElevons, SetControlMode, SetPidGainsF32 (firmware units; both PID endpoints refuse gains `SavedGains::is_valid` rejects, event 104), SetPidGains (fixed-point, older hosts), SetHeadingHold ·
safety: Arm, Disarm, EmergencyStop · query: GetStatus, GetAttitude, GetPerformance,
ResetPerformance, GetMagnetometer, GetBarometer, GetGnss, GetRcChannels,
GetControllerOutput, GetEngine, GetNav (navigator's last update), GetCore1Load (last ~1 s window, closed by the loop whether or not ULog records) · bench: EngineBeep (DShot beep 1–5, disarmed, played at rest) · ULog: StartULog, StopULog, ReadULogChunk, EraseULog,
GetULogInfo · autotune: StartAutotune (axis `0xFF`/`0xFE` = save/erase PID), AbortAutotune · calibration: StartMagCal, ClearMagCal, GetMagCal, StartLevelCal,
ClearLevelCal, GetLevelCal · system: Ping, GetVersion, GetTime, GetBuildInfo (platform, features, turn compensation, loop rate, `git describe` from `elle-app/build.rs`) · ESC config (`elle/esc/…`, types re-exported from `esc-config-icd` as `Esc*`): EscMode, EscEnter, EscExit, EscConnect, EscReadEeprom, EscWriteEeprom, EscName, EscRead, EscRun.
One outgoing topic: `LogTopic` `(level: u8, code: u16)`.

**Host `probe.rs` reads RTT up channel 1, not 0.**

### Host tool (`tools/elle-rpc-host/`)

TUI dashboard (default) or `direct <cmd>`. `esc.rs` (ESC configuration: settings, host policy, backups, reattach after the mode reboot; shared by the TUI `esc …` commands and ESC panel, `direct esc …` and the MCP `esc_*` tools, whose writes need `--dangerously-allow-esc-write`). `probe.rs` (probe-rs + RTT worker thread),
`wire.rs` (tokio ↔ HostClient), `tui/` (event loop, state, ui, commands), `direct.rs`
(one-shot commands; holds the link with 100 ms pings after commands that leave
something moving). Event code labels: `src/events.rs` `label()` — add one for every
new `EVT_*`. Poll rates: attitude 10 Hz, status 2 Hz, mag 5 Hz, baro 1 Hz, GNSS 1 Hz,
engine 5 Hz, RC 20 Hz, controller output 10 Hz.

### GNSS (`elle-hardware/src/gnss.rs`)

- Primary source UBX-NAV-PVT at 5 Hz (parsed by the `ublox` crate); NMEA GGA is the fallback if configuration fails or PVT is stale for 3 s.
- The module keeps its RAM configuration (115200 baud included) across an MCU-only reset such as `cargo run`, and the boot's GNSS-only CFG-RST doesn't change that. The baud probe after the switch therefore skips UART errors (stale data and latched flags from the 9600 period) and waits for a checksum-valid frame, so it finds a module that is already at 115200.
- Boot: GNSS-only hot reset (CFG-RST, config kept) → baud switch to 115200 → probe; no frame falls back to 9600 → CFG-VALSET groups (Airborne <4g, 5 Hz, NAV-PVT on, GLL/GSA/GSV/VTG/RMC off), each ACKed. The accepted groups are reported as `cfg_mask`.
- **RAM layer only**: reapplied every boot, no config-write wear. `DYNMODEL` and `FIXMODE` constrain each other and must go in one VALSET (UBX-21035062 §3.10.5.1).
- `gnss-gsv` requests GSV only on the 115200 link (it would eat 69 % of 9600).
- `hdop` is only meaningful on the GGA path; `h_acc_m` is the real quality gate.
- On the GGA path the velocity and accuracy fields are NaN (never the last NAV-PVT values), so a GGA fix never passes the navigator's gates.

### Navigation (`crates/elle-nav`, `elle-app/src/nav.rs`)

**Observation mode only**: `NavObserver` (both loops, `gnss` builds) feeds each new
GNSS and baro sample (by `sample_us`) to `elle_nav::Navigator` every tick and, every
`NAV_UPDATE_DIVISOR` ticks (25 Hz), logs its state and the L1 bank demand for a loiter
around home as ULog `nav`. Nothing reaches `FlightController`. Home follows good fixes
(`NAV_HOME_*`) while disarmed, locks on arming, releases on disarm. sguaba converts a
fix into the typed `HomeNed` frame (`f64`, software float: once per fix, never per
tick); guidance works on `f32` `Ne`. Bank demand is positive right, like the
heading-hold roll setpoint. While disarmed the CRSF flight-mode text shows `WAIT H` /
`NOHOME` (`CrsfFlightMode::home_set`; `WAIT` without GNSS). Plan and next steps: [`docs/NAVIGATION_PLAN.md`](docs/NAVIGATION_PLAN.md).

### Logging

| System | Transport | Audience |
|--------|-----------|----------|
| defmt | RTT up 0 | Developer at the probe (flight builds) |
| `LogTopic` | RTT up 1 (RPC) | TUI log panel; numeric event codes |
| ULog | SD card, FAT32 over SPI1 | Post-flight analysis |

Event codes are listed in [`docs/OPERATIONS.md`](docs/OPERATIONS.md#event-codes); the
constants and their ranges are in `elle-hardware/src/event.rs`. ULog goes
`ULogLogger` (`elle-hardware`) → `ULOG_WRITE_CHANNEL` → `sd_writer_task` (its SPI device is wrapped in `YieldingSpi`: sdspi's busy-card poll otherwise never yields and stalls every thread-mode task for tens of ms; it collects chunks in an `elle_control::write_batch::WriteBatch` of `SD_WRITE_BATCH_SIZE` and writes whole sectors only, so the file position stays sector-aligned and each write is one multi-block card write instead of a read plus a single-block write per sector, see the module docs); message set
and sizes in [`crates/elle-ulog/README.md`](crates/elle-ulog/README.md). `commands`
logs the pre-filter setpoint; `controller` logs what the PID used and did each tick
(dt, attitude age, filtered setpoint, scaled P/I/D per axis, saturation bits, final
elevon pulses, and `pwm_counter_us`, the PWM counter at the write: the pulses latch `5000 − pwm_counter_us` µs later); `attitude_data` is stamped with the sample's read time (the IMU's DATA_RDY wake), not the log time; `pid_gains` is written per file and whenever
`FlightController::gains_version()` changes. `loop_stages` (flight loop only,
`elle-app/src/stages.rs`) splits the tick into stages with mean/max per 25 ticks (`ULOG_STATUS_DIVISOR`),
next to the DShot executor's interrupt time (`timing::DSHOT_EXEC_TIME`, recorded in
the binaries' SWI handler).

## Conventions

- **Behaviour changes go in `elle-app` (or below), once.** A binary change is a hardware change.
- **Constants live in `elle-config`**, with `const _: () = assert!(…)` for invariants; per-platform values are `#[cfg(feature = "platform-dart")]` pairs.
- **Lend large structs to async fns, don't move them.** Passing `FlightController` or `ULogLogger` by value duplicates their storage in every enclosing future (+7.3 kB .bss once); `boot::run` builds the controller and lends `&mut`.
- No `const fn` on `&mut self` methods.
- New event: add the `EVT_*` constant in `event.rs`, a host label in `tools/elle-rpc-host/src/events.rs`, and a row in the OPERATIONS.md table. Retired codes stay reserved.
- New pure logic goes in `elle-control` with host tests in `crates/elle-control/tests/`.
- **Flight-safety changes start from a proposal** in `docs/changes/` (arming, failsafe, kill switch, modes, anything that newly moves a surface or engine, any breaking change); see its README.
- **Versioning:** one workspace version, semver per [`docs/VERSIONING.md`](docs/VERSIONING.md). A PR that changes a compatibility surface (operator behaviour, RPC ICD, flash profile, ULog, event codes) or tunes the aircraft adds a line under `Unreleased` in `CHANGELOG.md`, naming the surface.
- Commit and PR text carries no AI attribution.

## Key Dependencies

| Crate | Firmware | Host | Purpose |
|-------|----------|------|---------|
| embassy-* (git) | yes | - | Async runtime, RP2350 HAL |
| postcard-rpc 0.12 | server (`define_dispatch!`) | `HostClient` | RPC framework |
| probe-rs 0.32 | - | yes | Debug probe + RTT |
| rtt-target 0.6 | yes | - | RTT channels |
| cobs 0.5 | yes | yes | Frame encoding |
| ratatui 0.30 | - | yes | TUI |
| icm426xx (git `ProfFan/icm426xx` rev `7e22a5a`) | yes | - | ICM-42686-P driver. The 42686-P support postdates the 0.4.0 release; switch to crates.io once upstream releases again. |
| uf-ahrs 0.2 · nalgebra 0.35 | yes | - | Madgwick AHRS (also Mahony and VQF, compared in `elle-replay`), linear algebra (`libm`). One nalgebra version across the workspace (sguaba needs 0.35). |
| embassy-dshot 0.5.1 | yes | - | DShot over PIO (own crate). One `BidirDshotProgram` per PIO block; every send is fallible. 0.5.1 adds `command_with_extended_telemetry` (EDT from a stopped motor) and fixes issue #8: every push waits out the previous frame's cycle. |
| ublox 0.10 (`ubx_proto33`) | yes | - | UBX parsing and CFG-VALSET building |
| sequential-storage 8.0 | yes | - | Flash MapStorage (profile) and queue (legacy ULog) |
| embedded-fatfs / sdspi (git `MabezDev/embedded-fatfs` rev `7961cd4e`) | yes | - | FAT32 on the SD card |
| embedded-hal-bus 0.3 | yes | - | I2C/SPI bus sharing |
| bmp390 (`drivers/bmp390`) | yes | - | Barometer, local fork patched over crates.io |
| esc-session · esc-onewire-rp · esc-config-icd · esc-protocol (git `Ragarnoy/esc-config-rs` rev `822a8a4`, branch `elle-integration`) | yes (`esc-config`) | esc-protocol (`std,serde`), esc-config-icd (`use-std`) | AM32 bootloader session, PIO one-wire UART, ESC RPC types, settings decoding and host policy. Switch to a tag once esc-config-rs releases; don't rebase or delete the branch until then. |
