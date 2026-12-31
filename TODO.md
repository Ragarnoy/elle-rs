# Elle TODO

Open work only — finished work is in git history. Current behaviour is documented in
[`CLAUDE.md`](CLAUDE.md) (developer reference) and
[`docs/OPERATIONS.md`](docs/OPERATIONS.md) (operator guide).

When proposing new event codes, take one no constant in
`crates/elle-hardware/src/event.rs` uses: that file is the source, and the compiler
does not catch a duplicate. The highest today is 188 (181 is reserved); 180–189 is the board-revision block (proposal
0013), so **179 and 190 and up are free**. Below
that, 19 is reserved by proposal 0009, and 32, 60 and 82 are retired. Flash MapStorage keys 1–3 are taken (PID,
mag cal, level cal) and `MAP_KEY_SLOTS = 4`, so a new key means raising it.

## Pending verification

Implemented, but not yet confirmed on hardware (an item stays here until its own check has
passed, even if a build containing it has flown). [TEST_PLAN Part 0](TEST_PLAN.md#part-0-untested-changes-bench-session-before-the-next-flight)
is the ordered bench session that covers them before the next flight, and holds the
eagle's no-Stabilized gate (proposal [0010](docs/changes/0010-mag-axis-alignment.md)).

- [ ] **Boot check for the wrong board** (proposal 0013, every rev A build, TEST_PLAN Part 10): boots normally every time on both airframes, and stops when the program shows up in the log region. Before any flight with a build that has it.
- [ ] **RC failsafe, TX off** (dart): expect event 14 within ~300 ms, disarm, orange rapid flash; then re-arm needs the gesture.
- [ ] **Host-link failsafe**: kill the TUI / unplug the probe while armed in RPC mode → disarm within ~300 ms. `direct throttle` holds the link until Ctrl-C.
- [ ] **Arming gesture** on both airframes: boot with stick low does not arm; up-then-down arms at zero thrust (CH6 in Manual); after a kill or failsafe with the stick at zero, a new gesture is needed ([Known hazards](docs/OPERATIONS.md#known-hazards)).
- [ ] **GNSS: no satellites on either airframe — test before relying on GNSS.** The link
  works (115200, `cfg_mask` 0x3FF, NAV-PVT at 5 Hz) but the module reports 0 satellites
  and 0 in view. Dart: last fix in LOG_0045 (2026-09-26, 17 sats), none in any log since,
  including outdoor flights on 2026-10-03 (LOG_0047–0052). Eagle: none since its April logs
  (0012/0013), including the 2026-10-03 field session (LOG_0073–0082). Nothing in the
  firmware writes the module's BBR/flash and the RAM config is unchanged since 2026-09-10,
  so the cause isn't obvious from the code. Test, outdoors, 5 min still, kill switch on:
  dart flight build from `0ea6096` (2026-09-14, ground test only: never arm or fly it) vs
  current, same spot. Old sees satellites → bisect the firmware. Both zero → hardware or
  environment: nothing over the module, then SD card out and ESC unpowered (the SD SPI's
  25 MHz has a harmonic 0.4 MHz from GPS L1).
- [ ] **GNSS UBX path**: 115200 baud switch, 5 Hz NAV-PVT, velocity/accuracy fields, GGA fallback.
- [ ] **Elevon latency**: scope PIN_12/13 against a stick step — expect ≤ one 5 ms frame (200 Hz servo PWM). Servos confirmed fine at 200 Hz (no jitter, cool).
- [ ] **Pitch autotune** since the measurement-invert fix, and autotune in general since the latency fixes (gains derived before them were compensating for delay). Check the save lands after disarm and that a bad run is rejected (event 94).
- [ ] **Governor** at sustained full throttle on the dart's re-swept table (2026-09-26): RPM should hold flat.
- [ ] **Autotune hysteresis and gain cap** in flight: a normal run still completes with ±0.5° hysteresis (not timing out), and the 3× Kp/Kd cap doesn't reject reasonable results (check `autotune_status` and event 94 in ULog).
- [ ] **Autotune ownership aborts**: Manual, kill, failsafe, CH7 pitch→roll and a 20° off-axis excursion each abort the run and restore gains (TEST_PLAN 3.4.4, 3.4.4b, 3.4.6).
- [ ] **Per-entry flash clear**: `clearpid`, `mag cal clear`, `level cal clear` each remove only their own entry (TEST_PLAN 6.3).
- [ ] **DShot ESC re-configuration** (TEST_PLAN 6.8 rows 1, 2, 4, 5): scope the DShot lines across a stall; FC on USB then battery → events 162/163; ESC power cut → 160/161 then 162/163. Already confirmed (LOG_0043, 13 min armed idle): no twitches or beeps, 1000 frames/s per ESC, 0 timeouts / corrupt replies.
- [ ] **Mag rate** (branch `mag-odr-fix`): `magnetometer_data` changes on every ~10 Hz read (it changed once a second before: `CMM_FREQ_EN` was the wrong bit); log shows `MMC5616WA: ... continuous mode at 50 Hz`; mag cal still completes. The async I2C task itself is verified (LOG_0047: mag/baro at their rates, no event 48).
- [x] **GNSS after `cargo run`** (branch `gnss-cfg-ack`, eagle 2026-10-02): power-on boots and MCU-only resets both configure fully (`cfg_mask` 0x3FF, 200 ms solution); MCU-only resets now listen at 115200 first, and the dynamic-model group, which the module leaves unanswered when it already holds the values, is confirmed by CFG-VALGET (4/4 boots, 0/5 before). Not yet re-run on the dart.
- [ ] **EDT retry** (branch `esc-edt-retry`): across several boots, `esc_health` `*_edt_frames` climbs on both ESCs every time, and voltage/temperature appear in `engine_data`; a session where the boot configuration missed shows event 162/163 about 5 s after boot. On the dart, confirm the spin direction on each boot.
- [ ] **ULog buffering** (branch `ulog-buffering`): a long armed log shows no ULog dropouts after boot (`elle_log.py timing` reports no logging gaps; LOG_0058 had four of 95–180 ms with 8 channel slots).
- [ ] **200 Hz control loop** (branch `loop-200hz`): bench log shows a 5.00 ms median tick, no late ticks after boot, no ULog dropouts at ~30 kB/s over a session long enough to reach the card's slow phase (LOG_0065 dropped 1.4 s ~3.3 MB in at ~40 kB/s, before `commands`/`engine_data` went to 100 Hz); Stabilized on the stand feels unchanged and doesn't oscillate; elevon pulse within one 5 ms frame of a stick step (TEST_PLAN 6.7). Then a cautious first flight and an autotune pass.
- [ ] **Navigation observation** (branch `nav-observe`, TEST_PLAN 6.9): home captured before arming and locked in flight; `nav` at 25 Hz with fix age < 250 ms; `gnss_data` at ~5 Hz; bank demand agrees with measured roll when circling clockwise at ~80 m. Check the `log` stage in `loop_stages` did not grow noticeably (sguaba's f64 conversion runs in software, once per fix).
- [ ] **Raw IMU capture** (branch `imu-replay`, `imu-raw-log` build, TEST_PLAN 6.10): a bench log over ~4 MB has no ULog dropouts; `imu_raw` first indices run without gaps; `imu_raw_ctx.roundtrip_errors` stays 0 (the logged integers reproduce the driver's floats); `core1_load` busy time close to a normal build's; attitude and PID behave as before (the fusion moved to `elle_control::attitude`, bit-identical on the host, and the Madgwick filter now comes from uf-ahrs instead of `ahrs`, within 3e-5° on the host).
- [ ] **Turn compensation** (branch `imu-replay`, off by default, TEST_PLAN Part 7): vehicle test first (7.2: with compensation the variants stay level through curves; confirms the forward axis and signs on real sensors), then data flights and the decision (7.3–7.4). The simulated numbers in `docs/ATTITUDE.md` (firmware ~5–7° roll RMS in turns; `Centripetal` 0.1° calm but ~5–7° in 6 m/s wind; `GnssAccel` ~2° either way) are not measurements.
- [ ] **`elle mcp`** (branch `mcp-headless`, TEST_PLAN Part 8): only tested against a fake flight controller. On the eagle, props off: flash and reattach, `read build` matches the checkout, the engine gates (refused without `--dangerously-allow-motors`, needs `props_off_confirmed`, throttle cap, armed timer disarms), disarm when the client closes, the firmware's host failsafe when the server is killed, defmt decoding on the flight build. The three new endpoints (`GetBuildInfo`, `GetNav`, `GetCore1Load`) are firmware changes too.
- [ ] **I2C fault handling**: an I2C error drops both mag and baro (event 48) without stalling Core 1.
- [ ] **Flight law move** (proposal [0007](docs/changes/0007-host-flight-law.md), branch `flight-law`): host-proven identical to the old controller. On one airframe, props off: TEST_PLAN 1.1–1.4 (elevon and thrust direction, Stabilized PID direction, arming gesture and kill switch), and `loop_stages` `Update` mean/max against a log from `3438ced` (the Manual fast path moved across a crate boundary). `controller.pwm_counter_us` may read a few µs later than before; apart from that, only a tick whose held attitude ages past 20 ms within those µs can differ (held attitude versus sticks, one tick).

## Near term

- **Flight law regression test** (proposal 0007): before deleting the equivalence oracle (`crates/elle-control/tests/flight_law_equivalence*`), add `FlightLaw` golden outputs for `scripted.stream`, so the law keeps a host test once the old copy goes.

**1. Pre-arm checks (~1 h)**
- Attitude freshness: `ATTITUDE` age < 100 ms (proves Core 1 and the IMU are alive).
- Gyro bias measured (`IMU_STATUS.calibrated`) — refuse to arm on an unmeasured bias.
- ESC arming complete: gate on an `ESCS_READY` flag set after the 2 s MotorStop burst.
- A specific error code per failed check (RPC `ArmEndpoint` already returns `error_code`), for both gesture and RPC arming.
- Not EDT voltage (reads high, 0 before the first frame) — handle that as a runtime warning (2).

**2. Low battery warning (~1 h)**
- Voltage thresholds in `elle-config` (per cell or absolute), from EDT voltage in `ENGINE_CACHE`.
- Warn only (LED, event, CRSF flight-mode text), at a first and at a critical threshold.
  **Never the failsafe, never a disarm or an engine cut in the air:** the failsafe stops
  the engines and centres the surfaces, and a voltage sag in a full-throttle climb would
  trigger it at low height.
- Filter the voltage and hold the warning off for a few seconds; ignore 0 (no EDT frame
  yet). EDT reads high, so set the thresholds from a bench comparison.

**3. LED coverage (~30 min)**
- Autotune active, ULog recording and low battery have no LED pattern yet.

**4. Stick-to-setpoint latch**
- A switch that makes the pitch/roll sticks set target angles and latches them when released (hands-off hold). CH5–CH8 are all taken; needs a new channel.

## DShot follow-up

- **Beep use cases** — arm/disarm beeps exist (`BEEP_SIGNAL`); still missing: lost-model alarm (after failsafe + timeout), low battery on the ground, calibration done/failed. Never while armed or with throttle > 0.
- **Motor health detection** — alert when the governor can't correct: DShot at `GOVERNOR_DSHOT_MAX` with RPM still low (obstruction, dying motor), RPM to zero with DShot > 0 (desync), sustained integrator windup. New event range, optional `health: u8` in the ICD `EngineUnit`.

## Field readiness

**Eagle power pitch-up (hardware)**
- At full throttle the nose rides 7–8° above the setpoint and full nose-down elevon
  can't hold it (LOG_0082, 385 s: setpoint −17°, pitch +20°). Check the thrust line
  against the CG: add 2–3° of down-thrust on both motors, or move the CG slightly
  forward. Re-check with a Stabilized pass at full throttle and setpoint 0.

**Crash detection / auto-disarm (~2–3 h)** — rev A only as written: on rev B, GPIO4 is the IMUs' clock input and no INT2 reaches the MCU.
- ICM-42686 APEX Wake-on-Motion + Significant Motion Detection routed to INT2 (GPIO4, wired, unused).
- Core 1 waits on GPIO4, confirms `INT_STATUS3.smd_int`, signals Core 0 → disarm + event + MotorStop. Only while armed; threshold in `elle-config` high enough to ignore flight loads.
- `crash_detected` in `FlightState` / ULog.

**Ground level reference / AGL (~30 min)**
- `SetGroundLevel` RPC (or auto on arm) captures baro altitude; `agl_m` in `StatusResp` and ULog. Prerequisite for the navigation safety layers.

**Battery mAh tracking (~1.5 h)** — integrate EDT current in the DShot task; fill the zeroed CRSF capacity/remaining fields; expose over RPC. (The dart's ESC has no current sensor.)

**Flight timer + boot counter (~1 h)** — armed time in `StatusResp` and ULog; persistent boot counter in flash (new key).

**Flash crash blackbox** — ULog now goes to SD only. A low-rate status + events stream in the legacy flash region would survive SD failure or ejection.

**Servo trim via RPC (~1.5 h)** — `SetTrimReq { left_us, right_us }`, persisted (new flash key), TUI `trim left 10`.

**Expo curves (~1.5 h)** — per-axis expo on pitch/roll/yaw via compile-time LUTs.

**EdgeTX Lua telemetry script (~2–3 h)** — mode, RPM, battery, ULog state, link quality on the LiteRadio 3 Pro from the CRSF frames already sent.

## Waypoint navigation

See [`docs/NAVIGATION_PLAN.md`](docs/NAVIGATION_PLAN.md) for the steps and what
each needs before it may fly. Step 1, observation mode (`crates/elle-nav`: home frame,
estimator, L1 line/loiter guidance, logged as ULog `nav`, never applied), is done.

2. Validate observation logs (TEST_PLAN 6.9)
3. Safety and arbitration: nav mode switch, stick override, RC and GNSS loss, distance fence, demand deadline; upset recovery (bank > 60° or pitch < −30° → wings level + climb)
4. Lateral guidance engaged (loiter around home, bank only)
5. Altitude: climb-rate controller on baro height above home → pitch (AltitudeHold is a level hold today)
6. Line segments and waypoint sequencing
7. Mission upload over RPC + TUI
8. Return-to-home (route + loiter; landing separate)
9. TECS (needs airspeed)

## Pitot tube / airspeed

Needed for safe autonomous flight: GPS groundspeed is the only speed reference today and
breaks down in wind. Enables stall protection, wind-aware guidance and proper TECS. Low
priority until navigation reaches the outer loops.
