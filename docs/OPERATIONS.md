# Operating Elle

How to arm, fly, calibrate, tune and record with the Elle flight controller, and how to
read what the aircraft tells you (LED, beeps, event codes). Applies to both airframes
(eagle: twin engine, dart: single engine) unless noted.

Build and architecture details are in [`CLAUDE.md`](../CLAUDE.md); the host tool is
described in [`tools/elle-rpc-host/README.md`](../tools/elle-rpc-host/README.md).

The constants quoted here live in `crates/elle-config/src/lib.rs` unless another file is
named. If this page and the code disagree, the code is right — fix the page.

## Known hazards

What the firmware does today that a pilot would not expect. All but the last two were
found by reading the code and running it on the host, and are not tested on the aircraft
yet. The fixes change flight behaviour, so they go through proposals first: drafts
[0011](changes/0011-arming-gesture.md) (arming), [0012](changes/0012-imu-loss.md)
(IMU loss) and 0006 (yaw sign, for heading hold; on its own branch, not merged).

- **Do not use heading hold** (CH5, or `SetHeadingHold` over RPC). Its correction has
  the wrong sign: the aircraft banks away from the target heading, up to 25°, and keeps
  turning, with the roll stick ignored. Keep CH5 off. Way out: CH6 to Manual (at once),
  or CH5 off (0.5 s, flight builds only: RPC builds don't read CH5). In `rpc-rc` builds
  Manual only suspends a hold set over RPC: it comes back with Stabilized, and a failsafe
  doesn't clear it either. End it with `heading off` in the TUI; `disarm` ends it too, but
  stops the engines.
- **Losing the IMU resets the flight controller**, in every mode. When the samples stop,
  Stabilized and AltitudeHold fall back to the sticks after 20 ms and event 70 follows at
  2 s, but the watchdog is then no longer fed: about 2.5 s after the last sample the
  controller resets. The engines stop and it boots disarmed. If the IMU is still dead,
  the boot waits for it forever, with no control of surfaces or engines (0012).
- **After a failsafe, Stabilized and AltitudeHold ignore the pitch and roll sticks** even
  though the link is back: the aircraft is disarmed, so the elevons stay centred with no
  levelling. The same after a kill switch released in the air. CH6 to Manual gives the
  sticks back at once; the engines, and Stabilized, need a re-arm.
- **Lowering the throttle can arm the aircraft.** The gesture looks at where the stick is,
  not at a movement. If the stick is still above ~30 % when the link returns, the kill
  switch is released, an RPC `disarm` or `stop` is sent (`rpc-rc`) or the power comes on,
  then just pulling it to zero arms (0011).
- **Releasing the kill switch can arm the aircraft.** A kill engaged while *disarmed* does
  not clear a half-done gesture: throttle above ~30 % (kill off), kill on, throttle to
  zero, kill off arms at that instant (0011). A kill that disarms an armed aircraft does
  clear it.
- **Arm with CH6 in Manual.** In Stabilized and AltitudeHold the gesture is looser: ~20 %
  throttle counts as "high" (raw 418 instead of 614), and it arms with the stick up to
  ~12 % (raw 239 instead of 200), where the engines are already commanded to spin (up to
  ~13,800 eRPM on the eagle, ~10,400 on the dart) (0011).
- **RPC `arm` in `rpc-rc` builds checks neither the throttle nor the link.** The engines
  start at the throttle stick's position. After a link loss they start at the last one
  received, and the failsafe does not trip again until the link has come back. Don't use
  it: arm with the gesture. To stop: `disarm` or `stop` over RPC (0011).
- **Autotune disconnects the pitch and roll sticks** for the whole run, up to 60 s, and
  moving them does not abort it. Way out: CH6 to Manual (at once) or CH7 off (0.5 s;
  flight builds only), or `autotune abort` over RPC.
- **The attitude can be wrong for the first minute after power-up**, by up to ~45°, with
  the LED already green. Wait for it to settle before arming or selecting Stabilized:
  see [Boot](#boot).
- **Eagle: no Stabilized or AltitudeHold flight yet on a build from master.** The
  magnetometer axes were turned by 90° (proposal
  [0010](changes/0010-mag-axis-alignment.md)), which can change pitch and roll in turns,
  and the gate for it has not passed: TEST_PLAN [Part 0](../TEST_PLAN.md).

## Firmware modes

| Build | Pilot input | Arming |
|-------|-------------|--------|
| Flight (default features) | CRSF/ELRS receiver | Throttle gesture |
| `rpc-control,gnss` | Host TUI / `direct` over the debug probe | RPC `arm` command only |
| `rpc-control,rpc-rc,gnss` | CRSF receiver, host monitors | Throttle gesture (RPC `arm` also accepted, but unchecked: see [Known hazards](#known-hazards)) |

Either RPC build can reboot into **ESC-config mode** for AM32 ESC settings (no
DShot, arming locked): see [ESC configuration](#esc-configuration-bench).

### Rev B boards

A rev B board (2 MB flash, two IMUs, GNSS on a cable) needs a `board-rev-b` build, e.g.
`cargo run --release --features board-rev-b`; its name in `GetBuildInfo` and in the log ends
in `-B`. That build **cannot arm** yet (event 180). The status and the open decisions are in
proposal [0013](changes/0013-board-rev-b.md).

- **No double-tap calibration.** Start a mag or level calibration over RPC.
- **Read the sensors as unproven.** The IMU and barometer drivers have never run on a
  board.
- **A mag lost in flight stays off until you disarm** (event 187): the heading drifts from then on, so
  don't rely on heading hold. A lost barometer comes back by itself.
- **Never flash a rev A build on a rev B board.** Its settings and log addresses lie past the
  end of the chip, and a save or an erase may overwrite the program. A build that has the
  [boot check](#boot) should stop instead (rapid flash red), but no rev B board has confirmed it: the LED
  may stay dark, or the boot may go on and drive the servo and engine pins until the IMU check stops it.
  Older builds don't have the check.
- **Don't plug a bought GPS cable into J10 without checking every wire.** As drawn, J10 is not in
  the usual autopilot order: such a cable puts 5 V on a data pin.
- **Don't plug the debug probe in by habit.** Where rev A has its SWD header, rev B has OUT6,
  with 5 V where the probe expects 3.3 V.

## Arming and disarming

### Throttle gesture (RC)

The aircraft boots **disarmed** and never arms on its own. Before the first arm after
power-up, wait until the attitude has settled ([Boot](#boot)): nothing in the firmware
checks it. To arm:

1. Raise the throttle to at least ~30 % (`ARM_THROTTLE_HIGH_RAW` = 614 raw CRSF).
2. Bring it back down to **zero thrust** — the bottom of the stick, where the throttle
   curve outputs 0 (raw ≤ `THROTTLE_DEADZONE` = 200).

Those numbers hold with CH6 in Manual, where it always arms with the engines at zero;
Stabilized and AltitudeHold accept a looser gesture (see [Known hazards](#known-hazards)).
Booting with the stick already low does nothing: the "high" half of the gesture has to
be seen first.

Every disarm of an armed aircraft — kill switch, RC failsafe, RPC disarm or emergency
stop — forgets the gesture. A stick still above ~30 % (~20 % in Stabilized and
AltitudeHold) counts as "high" again straight away and arms when lowered; from anywhere
below that, the full up-and-down is needed. The gesture cannot complete while failsafe
is active. Code: `crates/elle-control/src/arming.rs`.

### Home position (GNSS builds)

Home is set automatically; there is nothing to press. While disarmed it follows every
good fix (h_acc ≤ 5 m, ≥ 6 satellites) with the baro altitude at that moment; arming
locks it for the flight, and disarming releases it. Arm where you want home to be,
after the fix is good. The radio's flight-mode text says whether arming would lock one:

| FM text (disarmed) | Meaning |
|---|---|
| `WAIT H` | Home set: arming locks it |
| `NOHOME` | No fix good enough yet; a flight armed now has no home |
| `WAIT` | Build without GNSS |

An EdgeTX logical switch on the FM sensor can announce the change. The radio's own
GPS "home" (first fix it received) is a different point.

Navigation only observes today (logged as ULog `nav`, never applied), so a missing
home costs nothing but the navigation log for that flight.

### RPC (`rpc-control` without `rpc-rc`)

Arming is explicit: `arm` in the TUI or `direct arm`. The gesture is not used. `arm` is
**refused while the commanded throttle is above zero** (event 18) — set throttle 0 first.
`disarm` also zeroes the commanded throttle, so the next `arm` never spins the engines
back up. `stop` (emergency stop, event 12) disarms and zeroes throttle and surfaces.

### Kill switch (CH8)

CH8 high (raw > 1500) disarms an armed aircraft, and on every control tick centres the
elevons, sends zero to the engines and skips the controller entirely. Releasing it after
such a kill, with the throttle at zero, does not re-arm: do the throttle gesture again.
Released with the throttle still up, or after a kill engaged while disarmed, it can arm
(see [Known hazards](#known-hazards)). Events 16 (engaged) / 17 (released). Honoured in flight mode and
with `rpc-rc`.

### Beeps

The ESCs beep through the motors: one beep sequence on arm, a double beep on disarm.
A disarm (any path: gesture, kill switch, failsafe, RPC) stops the engines on the next
DShot frame; the double beep follows once they have spun down, so after a run at power
it comes a second or two late. Throttle up during the arm beep cuts it short. A beep
that cannot play within 4 s (an engine never reads at rest) is dropped.

On the bench (RPC builds), `beep <1-5>` in the TUI (`elle direct beep 3`, MCP `beep`)
sends one DShot beep command through the engines, disarmed only, once they are at
rest. AM32 plays 1 and 5 as its default tone, 2 as the "changed" tone, 3 and 4 as two
short tunes; `beep_volume` sets the loudness. The startup melody is not one of them:
AM32 plays it only when its app starts (`esc run` in ESC-config mode).
Engine arming at power-up is a separate 2 s MotorStop burst (`ARM_DURATION_MS`) that
the ESCs need before they accept throttle; it is not the flight-controller arm.

## Failsafe

**RC link (flight mode and `rpc-rc`).** Link age is measured from the last CRSF frame:

| Age | State | Effect |
|-----|-------|--------|
| > 200 ms (`RC_WARNING_MS`) | Warning | Event 13, LED fast-blinks orange while armed |
| > 300 ms (`RC_TIMEOUT_MS`) | Lost | Event 14: disarm, zero thrust, PID reset, surfaces centred, LED rapid-flashes orange |
| Frames resume | Restored | Event 15. Still disarmed: re-arm with the gesture (a stick still above ~30 % arms when it is lowered). Until then the sticks move the elevons only in Manual |

**Host link (pure RPC mode).** The same thresholds apply to the time since the host last
sent anything (`HOST_LAST_RX_MS` in `crates/elle-system/src/rpc.rs`). A crashed TUI,
unplugged probe or killed `direct` disarms the aircraft and forgets the commanded
throttle and surfaces. The TUI polls continuously, so it holds the link by itself.
`direct throttle` (non-zero), `direct elevon` and `direct arm` then ping every 100 ms and hold the
link until Ctrl-C, then send throttle 0 and disarm before exiting.

## RC channel map

| Channel | Function | Positions |
|---------|----------|-----------|
| CH1–CH4 | Roll, pitch, throttle, yaw | — |
| CH5 | Heading hold (flight builds only) | 2-pos: > 1024 = on (0.5 s debounce) |
| CH6 | Flight mode | < 500 Manual · < 1300 Stabilized · above AltitudeHold |
| CH7 | Autotune | < 500 off · < 1300 pitch · above roll |
| CH8 | Kill switch | > 1500 = kill (disarm) |

Radio-side setup (LiteRadio 3 Pro / EdgeTX) is not in the repo.

## Flight modes

- **Manual** — sticks drive the elevons directly; attitude controller off.
- **Stabilized** — sticks command an attitude: up to ±25° pitch on the dart, ±15° on
  the eagle (`STABILIZED_MAX_PITCH_DEG`) and ±45° roll (`STABILIZED_MAX_ROLL_DEG`). Setpoints are
  smoothed and slewed at no more than 90°/s.
- **AltitudeHold** — currently a **level hold** (0° pitch, 0° roll), throttle stays
  manual. There is no barometric altitude loop yet.

### Launch (eagle)

The eagle pitches up with power: at full throttle the nose rides 7–8° above the
setpoint, and once it is high and slow the elevons can't bring it down (LOG_0082:
three departures in five launches, each from full throttle with up-stick).

- Launch at **60–70% throttle with the pitch stick centred**. Let it accelerate in
  level flight before climbing, then climb gently and add throttle.
- If a wing drops while slow, **centre the roll stick and lower the nose**. More
  opposite roll on a stalled wing can deepen the stall.
- There is no airspeed or stall protection; GNSS ground speed isn't available
  either while GNSS has no fix (TODO, *Pending verification*).

### Heading hold (CH5, Stabilized only)

**Do not use it:** it steers away from the target heading (see
[Known hazards](#known-hazards)). What it is meant to do:

Switching CH5 on while in Stabilized captures the current yaw as the target (event 130)
and replaces the roll stick with a P heading controller: bank limited to ±25°
(`HEADING_HOLD_MAX_ROLL_DEG`), bank command slewed at 15°/s. Leaving Stabilized or
switching CH5 off disengages it (event 131). Needs a calibrated magnetometer to hold a
true heading. In RPC mode the `SetHeadingHold` endpoint sets an explicit target heading
instead (event 132).

## Boot

Keep the aircraft **still for about a second after power-up**. Core 1 averages the
gyro to measure its bias (`GYRO_BIAS_SAMPLES` = 1 s at 1 kHz), restarting whenever it
sees movement, and gives up after 10 s.

- Success: event 46, LED goes solid green (purple in RPC mode), TUI shows "Cal". This
  means the gyro bias is measured, **not** that the attitude has settled (below).
- Failure (never still, or bias implausibly large): event 47, the IMU runs with zero
  bias and the LED keeps pulsing. Power-cycle and try again rather than fly it.

**Then wait for the attitude.** The filter starts level at a fixed heading (yaw 0),
whichever way the aircraft points, and swings pitch and roll while it turns to the real
heading. Eagle logs show 17–45° of pitch error on a
still aircraft, gone after 40–50 s (sometimes almost none); the dart runs the same filter.
Before every flight, leave the aircraft still until the attitude on the radio (CRSF) reads
level, pitch and roll within ~2° of their usual value there, and only then arm or select
Stabilized. Watch the reading, not a clock: how long it takes depends on the heading.
Armed in Stabilized before that, the controller flies the wrong attitude. Proposal
[0009](changes/0009-attitude-boot-seed.md) is the fix, not merged into the flight code yet.

The LED slow-blinks blue while the IMU initialises.

**LED rapid-flashing red: wrong build for this board.** The first thing every build does is look
for its own program where it keeps its settings or logs. Finding it means that the flash chip is too
small for the build, and that saving a setting would overwrite the program. The boot stops there: no
engine or servo output, no SD card, no radio telemetry, and an RPC build doesn't answer the host. A
flight build says `Wrong board` on the probe. Flash the right build (`board-rev-b` for a
[rev B board](#rev-b-boards)); nothing was written.

## Calibration

Both calibrations are stored in flash, reload at every boot, and are **refused while
armed**. Collection runs only while disarmed. Each is stored separately: clearing one
(`… clear`) removes only that one, and `clearpid` touches neither.

### Magnetometer (hard iron)

Removes the PCB's own magnetic offset. Collect 300 samples (~30 s at 10 Hz) while
rotating the aircraft through every orientation. The result is rejected (event 112) if any
axis spans less than 5000 counts (too little rotation), or if the readings don't sit on an
earth-sized sphere around the fitted centre (RMS radius outside 0.15–0.85 G: a magnet or
moving part nearby, or the engines' field). Single-sample spikes are filtered out first. The offsets are subtracted before the AHRS; the TUI mag panel keeps
showing **raw** counts, so check the result with `mag cal` and by watching yaw.
Offsets and raw counts are in the magnetometer chip's own axes, which on the rev A
board sit a quarter turn round from the IMU's. The AHRS turns the corrected field
onto the IMU's axes (`MAG_AXES_YAW_DEG`, eagle 90°, dart 0° for now; proposal 0010).
A heading worked out by hand from raw x/y is therefore 90° off on the eagle.

- TUI: `mag cal start` · `mag cal clear` · `mag cal` (status)
- Direct: `direct mag-cal start|clear|status`
- Field: double-tap the airframe (see below) with CH7 **off**.
- LED fast-blinks yellow while collecting. Events 110–116.

### Level (IMU mounting offset)

Without it, 0° means the circuit board is level, not the airframe. Hold the aircraft
still at its reference (level-flight) attitude: Core 1 waits 0.5 s for the trigger to
settle, then averages the accelerometer for 2 s. Rejected if it moves or if the board is
tilted more than 15° (which also catches an upside-down board); the previous correction
stays.

Reported angles are what the *uncorrected* attitude reads with the airframe level:
"pitch −2.1°" means the board sits 2.1° nose-down.

Before the level offset there is a fixed **board orientation** per airframe
(`BOARD_YAW_DEG` in `elle-config`, proposal 0003): the eagle's controller sits turned
round (180°), the dart's does not. It is a build constant, not a calibration; the level
offset is measured on the raw sensor and stays valid across it, and its reported angles
are in the airframe's frame.

- TUI: `level cal start` · `level cal clear` · `level cal`
- Direct: `direct level-cal start|clear|status`
- Field: double-tap with CH7 in **pitch or roll**.
- LED fast-blinks cyan while collecting. Events 150–158.

### Elevon neutral (servo trim)

Not stored in flash: `ELEVON_LEFT_TRIM_US` / `ELEVON_RIGHT_TRIM_US` in `elle-config`
are build constants (at most ±`MAX_TRIM_US`, 150 µs). Pulse = 1500 µs + trim at
neutral, and the trim costs the same amount of throw on one side. Set them on the bench
with the `servo-zeroing` skill (`.claude/skills/servo-zeroing/`, through `elle mcp` on
an `rpc-control,gnss` build, disarmed). It does a re-zero after a linkage change, or a
brand-new zero (servo at a true 1500 µs, horn and pushrod set from there). Then it
reflashes and checks the throws. Flash the flight build again before flying.

### Field double-tap

Available in flight mode and with `rpc-rc`. Requires all of:

- kill switch **on** and aircraft disarmed;
- throttle low (raw < 200);
- gyro quiet (< 0.5 rad/s) — hold it still, then tap twice sharply.

Event 120 confirms the tap. CH7 selects which calibration starts. This cannot start an
autotune: autotune only starts while armed, on an off→pitch/roll transition.

Setting the aircraft down sharply can count as a double-tap, and with the LED out of
sight a calibration can start (and save) unnoticed. Builds with the `tap-cal-lock`
feature never enable tap detection: no event 120, nothing starts. They log event 121
once at boot (in the SD log; it fires before a host attaches), and `elle mcp`'s build
info lists `tap-cal-lock`. Calibrate those over RPC (`mag cal start`, `level cal
start`), or flash a build without the feature.

## PID autotune

A relay test: the controller swings the attitude setpoint ± the relay amplitude and
measures the resulting oscillation, then derives gains (Tyreus–Luyben by default).

The **pitch and roll sticks do nothing during a run**, settling included, and moving them
does not end it; throttle and yaw stay live. CH6 to Manual ends the run at once and gives
the sticks back.

**RC (flight mode):** armed, in Stabilized or AltitudeHold, move CH7 from off to pitch
or roll. Relay 5°, 6 cycles. Back to off — or straight across to the other axis — aborts
and restores the previous gains (event 92); a run never changes axis. After a successful pitch tune, pitch is locked until reboot so that parking CH7 in
the middle position doesn't retune it; roll can be run again.

**TUI (RPC mode):** `autotune pitch|roll [relay_deg] [cycles] [tl|zn|so]` (defaults 5°,
6, `tl`; relay 1–10°; cycles 1–14, the most one run can measure) · `autotune abort` · `savepid` (save the current gains) · `clearpid` (back to
firmware defaults on next boot; calibrations are kept). `clearpid` does nothing on the
dart.

**Outcome:**

- Zero crossings (and relay flips) use a ±0.5° hysteresis band, so attitude noise near
  level neither chatters the relay nor counts as oscillation. Noise alone ends in the
  no-oscillation timeout (event 93).
- The result is validated before use: oscillation amplitude ≥ max(0.5°, 20 % of the
  relay), period 0.1–5 s, gains inside the sane range, and the tuned axis's Kp and Kd
  within 3× (up or down) of the gains flown before the run. Ki is not ratio-limited —
  the flown Ki is deliberately far below what the tuning rules give. A failed check
  restores the previous gains and fires event 94 (*rejected*). To move gains further
  than 3×, set them by hand (`pid`; any gain the flash loader accepts, scale 5.0 included, event 104 if not) or tune again from the new result.
- Safety abort, event 93, gains restored and setpoint override cleared:
  - timeout (60 s, or 10 s after settling with no oscillation);
  - pitch or roll beyond ±20° (or non-finite) at any point, settling included;
  - an unusable measurement at the end: the period varied by more than 30 % between
    cycles, or too few cycles were recorded;
  - the run loses the aircraft: kill switch, disarm (including failsafe), Manual mode or
    Core 1 unhealthy (attitude controller off), or no valid attitude.
- Success (event 91): the new gains apply **immediately**, and are written to flash
  **after the next disarm** — never in the air, since a flash write stalls both cores.
- On the dart, `IGNORE_PID_FLASH` is set: tuned gains are used until power-off but never
  saved or loaded; the firmware defaults are always used at boot.

Going back to Stabilized after an abort does not resume the test; start a new run.

## ESC configuration (bench)

RPC builds only, **props off**. Reads and changes the AM32 ESCs' settings through
the FC, with the ESC leads left plugged in ([proposal 0002](changes/0002-esc-config-over-rpc.md)).
It has run on the eagle; the dart and part of the checks (TEST_PLAN 6.11) are still to do.

1. **Enter.** Disarmed, throttle 0: TUI `esc enter`, `elle direct esc enter`, or
   `elle mcp` `esc_mode enter`. Event 170, the ULog file closes and the FC reboots
   into ESC-config mode; the host reattaches by itself (a few seconds). Armed or an
   engine commanded: refused, event 171, no reboot (the host says the switch did not
   take). The same if the SD card has not closed the ULog file within 2 s.
2. **In ESC-config mode** the engine pins carry a one-wire UART instead of DShot. The
   LED double-blinks orange, the CRSF flight-mode text is `ESCCFG`, the TUI header
   shows `ESC CONFIG` and its flight panels give way to an ESC panel. Arming is
   refused (event 172). Flash writes, level cal and ULog peeks are refused (event 178). Elevons
   still move in Manual, as in any RPC build. The battery stays connected: the FC runs off the
   ESCs' 5 V. With `direct` or `elle mcp` (nothing sent between commands) the host
   failsafe events 13/14/15 appear between commands; expected here, the TUI pings.
3. **Wait ~2 s.** An AM32 ESC without DShot resets itself and, with the line held
   high, stays in its bootloader. A `NoReply` right after entering is the ESC still
   timing out: try again.
4. **Connect and read:** `esc connect left` (or `right`, eagle only) → event 173/174
   and the ESC's id and firmware name; `esc show` prints the settings.
5. **Back up before any change:** `esc backup left [file]` saves the 256 bytes at the
   EEPROM base (default `logs/esc/left-<id>-<time>.bin`), the same format as the
   esc-config-rs relay CLI's `backup`. An existing file is never overwritten.
6. **Change:** `esc set left beep_volume=5 …` (names as `esc show` / `esc_read` print
   them, or the CLI's short names). Only the settings bytes (5..48) change; the
   firmware writes, reads back and compares (event 177; a failure is 175/176). The
   host prints what changed.
   **Startup melody:** `esc melody left <rtttl|file|clear>` writes the tune AM32
   plays when its app starts (bytes 48..176 only, verified the same way). RTTTL text
   (`name:d=4,o=5,b=140:c,e,g,2c6`, at most 62 notes and pauses), a file holding
   RTTTL or the 128-byte binary the relay CLI downloads, or `clear` for the default
   tones. `esc run left` plays it (the app starts, then drops back to the bootloader
   ~2 s later); `esc show` prints the current one.
7. **Restore:** `esc restore left <file>`: settings, melody and CAN from the backup;
   boot and version bytes from the ESC. A backup from another EEPROM layout version is
   refused.
8. **Exit:** `esc exit` connects each ESC, sends each Run and reboots normally.
   This is best effort: an ESC that missed its Run stays in its bootloader although
   the exit succeeded. Check that events 160–165 stay absent and the governor
   behaves (TEST_PLAN 6.8) before flying. `esc run`
   alone is transient: without DShot the app drops back into its bootloader ~2 s
   later. A plain FC reset also gives a normal boot.

After any change to timing, PWM frequency, motor KV, poles or direction, the
governor table may no longer fit. Compare the ESC with the backup taken at the last
sweep (`esc_compare`): if any of those fields differ, re-sweep (the
`governor-calibration` skill) before flying. Only an identical comparison keeps the
old table.

`elle mcp` can read (`esc_connect`, `esc_read`, `esc_backup`, `esc_compare`) without
any flag. `esc_set` and `esc_restore` need the server started with
`--dangerously-allow-esc-write`, and `esc_set` a backup of that ESC taken by the same
server on the current link (it forgets them on disconnect, reset or mode switch).

## Flight recording (ULog)

Recordings go to the **SD card** as `.ulg` files (open with PlotJuggler, pyulog or
Flight Review).

- **Flight mode:** starts automatically once the SD card is detected and initialised,
  and runs until power-off. Insert the card before power-up.
- **RPC mode:** `ulog start` / `ulog stop` in the TUI.

Logged at the 200 Hz control rate: attitude and controller internals (PID terms,
setpoints, saturation, elevon pulses, loop dt); pilot commands and engine telemetry at
100 Hz; status at 8 Hz; mag at 10 Hz, its read rate; baro at 5 Hz (it is read at 20 Hz); every GNSS solution (5 Hz); PID gains
once per file and on every change. The navigator (`nav`, 25 Hz, GNSS builds) runs in
observation mode: it logs what it would bank for a loiter around home and never moves
a surface (home: see [Home position](#home-position-gnss-builds)). ESC link health (`esc_health`, ~1 Hz) counts DShot telemetry replies, timeouts,
corrupt replies and re-configurations per ESC: corrupt replies point at wiring noise, and
timeouts climbing at idle mean an ESC is silent. Core 1 load (`core1_load`, ~1 Hz) gives
the IMU task's mean and max busy time per wake-up (one per 1 ms sample; on rev B one or two per 1.25 ms sample) and its longest mag and baro reads.
The `imu-raw-log` build adds every
IMU sample (1 kHz, rev B 800 Hz; raw integers, with the AHRS state) for replaying the attitude
estimate on a computer and for vibration analysis; it logs `attitude_data` at 50 Hz.
See [`crates/elle-ulog/README.md`](../crates/elle-ulog/README.md).

`ulog extract [file]` and `ulog erase` operate on the legacy on-board flash store only.

## LED

| Situation | Flight mode | RPC mode |
|-----------|-------------|----------|
| Booting, IMU initialising | Slow blink blue | Slow blink blue |
| Boot stopped: wrong build for this board ([Boot](#boot)) | Rapid flash red | Rapid flash red |
| Disarmed, gyro bias measured | Solid green | Solid purple |
| Disarmed, bias not measured | Pulse cyan | Pulse purple |
| Armed, Manual | Double blink green | Double blink purple |
| Armed, Stabilized / AltitudeHold | Pulse cyan | Double blink purple |
| Armed, heading hold | Pulse blue | Pulse blue |
| Armed, link warning | Fast blink orange | Fast blink orange |
| Failsafe (link lost) | Rapid flash orange | Rapid flash orange |
| Mag cal collecting | Fast blink yellow | — |
| Level cal collecting | Fast blink cyan | Fast blink cyan |
| ESC-config boot | — | Double blink orange |

The pattern follows the state within ~50 ms (`LED_UPDATE_INTERVAL`).
Code: `led_pattern` logic in `crates/elle-app/src/flight.rs` and `rpc.rs`.

## Event codes

Firmware events travel to the TUI log panel as numeric codes
(`crates/elle-hardware/src/event.rs`; host labels in
`tools/elle-rpc-host/src/events.rs` `label()`). They also appear in defmt output
when built with `defmt-logging`.

| Code | Meaning |
|------|---------|
| 1–9 | GNSS: fix, configuration, baud, fallback to NMEA |
| 10 / 11 | Armed / disarmed |
| 12 | Emergency stop (RPC) |
| 13 / 14 / 15 | Link warning / link lost (failsafe) / link restored |
| 16 / 17 | Kill switch engaged / released |
| 18 | RPC arm refused: throttle not at zero |
| 20–23 | CRSF telemetry TX |
| 30 / 31 / 33 / 34 | ULog started (RPC) / init failed / stopped / flash erased |
| 40–44 | IMU init failed, FIFO overflow, read errors, mag init failed, baro init failed |
| 45 | IMU catch-up: more than one sample drained per wake-up |
| 46 / 47 | Gyro bias measured / failed |
| 48 | I2C bus failed: mag and baro both taken offline (rev A; rev B: 185, 187) |
| 49 | Mag self-test failed, at boot or (rev B) when a lost mag was started again: the mag is not used until the next boot (AHRS 6-DOF) |
| 50 / 51 | First CRSF frame / CRSF UART error |
| 61 / 62 | ULog flash erase failed / flash write timeout |
| 63 | Flash write refused while armed |
| 64 | A stored setting (PID gains, mag cal or level cal) was rejected or could not be read at boot: running on its default. The setting with no loaded / nothing-saved event (102/103, 115/116, 157/158) is the one; the dart never loads PID gains |
| 65 | Clearing a stored setting (`clearpid`, `mag cal clear`, `level cal clear`) failed: it is still in flash and returns at the next boot |
| 66 | Mag cal could not be saved to flash: in use until reboot |
| 70 / 71 | Core 1 (IMU) unhealthy: no sample fused for 2 s, and the watchdog resets the controller ~0.5 s later unless it recovers / restored |
| 80 | Attitude data stale: a sample older than 100 ms, or the held sample expired after 20 ms with no new one (attitude control falls back to the sticks until the IMU returns, or until the reset ~2.5 s after the last sample) |
| 81 | ULog auto-started on SD (flight mode) |
| 83 | Attitude held: no new IMU sample for 2 control ticks; the controller flies on the last one for up to 20 ms |
| 90–94 | Autotune started / complete / aborted / safety abort / rejected |
| 100–103 | PID saved / save failed / loaded / nothing saved |
| 104 | PID gains refused over RPC: out of the range the flash loader accepts (kp/ki/kd/scale 0–100, i_limit 0–1000) |
| 110–116 | Mag cal started, complete, failed, saved, cleared, loaded, nothing saved |
| 117 / 118 | Mag field implausible (corrected magnitude outside 0.15–0.85 G) for 0.5 s, or the raw reading frozen for 2 s and still frozen 0.5 s later / fit again for 5 s. Reported only: the AHRS keeps fusing it (`MAG_GATE_ENFORCED` off) |
| 119 | Mag spikes rejected (median-of-3; at most one event per 10 s) |
| 120 | Double-tap detected |
| 121 | Tap calibration locked: a `tap-cal-lock` build or any rev B build, at boot; tap detection is off, so 120 never appears |
| 130 / 131 / 132 | Heading hold engaged / disengaged / target set |
| 140 / 141 | GNSS configuration timeout / partially accepted |
| 150–158 | Level cal started, complete, failed moving (or refused armed), failed tilted, saved, save failed, cleared, loaded, nothing saved |
| 160 / 161 | Left / right ESC stopped replying to DShot telemetry (power loss or restart) |
| 162 / 163 | Left / right ESC re-sent spin direction and extended telemetry: it reappeared (restart, late power), or it answers but sent no EDT |
| 164 / 165 | Left / right ESC still sends no EDT after the retries: its spin direction is unconfirmed |
| 170 | Rebooting into ESC-config mode |
| 171 | ESC-config mode switch refused: armed, or an engine commanded; or cancelled: the ULog file was still open 2 s later |
| 172 | Arming refused: this is an ESC-config boot (no engine output), or a mode switch is pending (accepted, rebooting) |
| 173 / 174 | Left / right ESC bootloader connected |
| 175 / 176 | Left / right ESC settings write failed (NACK, CRC, no reply, or read-back mismatch) |
| 177 | ESC settings write committed and read back identical |
| 178 | Flash command (PID save, calibration, ULog peek/erase) or level cal refused: this is an ESC-config boot (exit it first) |
| 180 | Arming locked: a `board-rev-b` build, whose bench gates have not passed (proposal 0013). Sent at boot and at every refused arm |
| 182 | IMU sample rate more than 3 % off, or no samples: the boot stops there (rev B) |
| 183 | The second IMU (U6) did not answer at boot. Nothing uses it yet (rev B) |
| 184 | The IMU marked samples invalid. They are left out; without any gyro, the rate from before stands in for up to 50 ms, then the attitude stops (event 42). At most one a second, not during boot; the IMU error counter counts them all (rev B) |
| 185 | Barometer lost: an I2C error, it reset itself, or it stopped converting. Tried again every 2 s (rev B) |
| 186 | The barometer works again, or for the first time (rev B) |
| 187 | Mag lost: an I2C error or a frozen reading. The attitude goes on without it and the heading drifts. Tried again every 2 s, only while disarmed, unless its self-test fails (49) (rev B) |
| 188 | The mag works again, or for the first time. The heading is set to it at once, so expect it to jump (rev B) |

Codes 32, 60 and 82 are retired and never sent.
