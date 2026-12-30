# 0012: Keep flying on the sticks when the IMU or Core 1 is lost

| | |
|-|-|
| Status | Draft |
| Airframes | both |
| Date | 2026-12-30 |
| Version impact | breaking, so a 0.x minor bump ([rules](../VERSIONING.md#bump-rules)): what the failsafe does on IMU loss changes, one arming refusal is added |
| Surfaces | operator behaviour (IMU loss, boot without an IMU, first arm, LED, flight-mode text), event codes (72–76 added; 61, 101, 112, 155 also for refused clears and erases). RPC gains a bench-only endpoint; no flash or ULog layout change |

## Motivation

[`OPERATIONS.md`](../OPERATIONS.md#event-codes) (event 80) says that when the IMU stops,
"attitude control falls back to the sticks until the IMU returns". It does, for about
2.5 s. Then the flight controller resets itself, and if the IMU is really dead the next
boot never gives control back. Four audit findings make up the chain (severities as
verified, not as first reported):

| Finding | What the code does |
|---------|--------------------|
| **F181** (high) | `FlightController::supervisor_check` feeds the watchdog only while Core 1 is "healthy". The heartbeat is sent only after a fused sample (`imu/driver.rs`), so a silent IMU, a lost INT1 line and a hung Core 1 all look the same. No heartbeat for `CORE1_HEALTH_TIMEOUT_MS` (2000) → no feed → `WATCHDOG_TIMEOUT_MS` (500) → reset. |
| **F182** (high) | `imu_task` tries `initialize()` once and panics Core 1 if it fails. `boot::run` then polls `IMU_STATUS.initialized` for ever, before the watchdog is installed and before any control loop exists. Elevons stay centred, engines get `MotorStop`, the receiver is never acted on. The LED keeps the normal slow blue blink. |
| **F196** (medium) | An all-zero SPI burst (MISO low) parses as a valid packet with `accel: None, gyro: None`. `fuse_sample` turns both into zeros, the quaternion stops moving, and it is published as fresh with a heartbeat. In Stabilized the PID holds a deflection against a frozen angle. No event. |
| **F197** (medium) | The INT1 wait has no timeout and the ICM-42686 is initialised once per boot. An IMU that resets itself never comes back. The driver's error handling (10 errors, stale marker, 1 s back-off) can't run: `embassy-rp`'s SPI error type is empty, so the only error `read_sample` returns is `FifoOverflow`, which has its own arm that neither counts nor rate-limits its event. |

Together, in the air: IMU fault at 0 s; sticks from 0.02 s (`ATTITUDE_HOLD_MAX_MS`);
event 70 at 2.0 s; reset at ~2.5 s, disarmed; then either a boot that needs a fresh
arming gesture, or, with a dead IMU, no control for the rest of the flight. **Manual and
the stick fallback need no IMU at all**, so each of these resets throws away an aircraft
that was still flyable.

Evidence so far is code reading and host probes: the real `system.rs` through host shims
stops feeding 2000 ms after the last heartbeat while armed; the pinned `icm426xx` against
a mock SPI returns `Ok(Some(None, None))` for 0x00 and `FifoOverflow` for 0xFF; a 15° bank
stays at 15.00° through 5 s of zero samples with 0 events. **Nothing here has been run on
hardware**, and no IMU loss in flight is on record. It takes a hardware fault or a Core 1
hang first; the point is what follows one.

## Options

What the watchdog should do when Core 1 or the IMU stops:

| | Option | Pros | Cons |
|-|--------|------|------|
| A | Leave the code, correct the docs | No risk of a new bug | Loses a flyable aircraft on a single sensor fault |
| B | Feed while armed, withhold only while disarmed | One-line change; still clears a hung Core 1 on the ground | **A trap, see below** |
| C | **Feed whenever the control loop runs; Core 1's verdict only keeps attitude control off** | Matches the documented fallback; the watchdog guards the core that owns the surfaces, engines and receiver; no state to get wrong | A hung Core 1 is not restarted: no attitude, mag or baro until the next power cycle |
| D | Keep the reset, make the reboot fast and able to run without an IMU | Also recovers a hung Core 1 | Every IMU fault still cuts the engines, disarms and centres the surfaces for the length of a boot; the attitude afterwards is unseeded ([0009](0009-attitude-boot-seed.md)) and worse than none |
| E | Restart Core 1 alone | Recovers a hang without touching Core 0 | Core 1 owns SPI0, I2C0 and may hold a cross-core lock when it is stopped; embassy has no supported way to do it. Not now |
| F | Second IMU as a hot spare | Keeps Stabilized | Needs the Rev B board and a voting policy, which [0005](0005-dual-imu-cross-check.md) puts out of scope; does nothing for a hung Core 1 |

**Why not B.** "Disarmed" is not "on the ground". An RC failsafe and the kill switch both
disarm in the air:

1. The IMU has died; the pilot is flying on the sticks, armed, and the watchdog is fed.
2. The link drops for 300 ms: event 14, disarmed.
3. The heartbeat is long overdue, so feeding stops at once and the chip resets 500 ms
   later, while the link is already back.
4. The boot meets a dead IMU, and there is no control again.

The same applies to any rule here that reads "only while disarmed". The one state that is
certainly on the ground is **before the first arm of a boot that a watchdog timeout did
not cause**, and this proposal uses only that one. A deliberate reset could be limited to
it, but it would buy nothing: the pilot is standing next to the aircraft, and a red LED
says more than a reboot loop.

**Recommended: C**, plus recovery in place on Core 1 (re-initialise the chip, not the
flight controller) and a boot that reaches the loop without an IMU. C alone already turns
the common chain into a landing on the sticks; the rest is separate steps.

## Steps

Each step is its own PR, leaves the aircraft no worse than the step before, and can stay
the last one for as long as needed. The order matters: the later steps make Core 1 go
quiet in cases where it doesn't today, which is only safe once the watchdog no longer
punishes it.

| Step | Finding | Change | Needs | Gate before the next |
|------|---------|--------|-------|----------------------|
| 1 | — | Refuse the **first** arm of a boot without a live IMU; red LED | — | Bench rows 1a–1c |
| 2 | F181 | Feed the watchdog from the control loop; attitude control ends until power-off after too much missing attitude, red LED; no flash write while Core 1 is silent; `NOATT` flight-mode text | 1 | Bench rows 2a–2i, one normal flight per airframe |
| 3 | F196 | Reject empty and all-zero samples, and count them as missing | 2 | Bench rows 3a–3c, one normal flight |
| 4 | F197 | INT1 timeout and in-place re-initialisation | 3; resume limit settled (open question 3) | Bench rows 4a–4d, one normal flight |
| 5 | F182 | Boot without an IMU; arming allowed in that state only after a watchdog reset | 1–4 | Bench rows 5a–5e |
| 6 | — | Optional, not proposed for acceptance yet: attitude control returns in flight after event 76 | 4, 0009 Part B | Its own decision, on the logs so far |

Step 1 comes first because step 2 alone would open a hole. Today an IMU that dies on the
bench after boot resets the board into the endless IMU wait, which happens to make arming
impossible. With the watchdog fed, the loop carries on and the gesture would arm.

Step 2 brings the rule that withdraws trust from the attitude, not step 4. Today's reset
also limits how long an attitude gap can last. Without it, a stalled Core 1 or a loose
joint that recovers after 5 or 300 s would put Stabilized straight back on a quaternion
that missed all of it.

## Behaviour delta

| Situation | Before | After | Step |
|-----------|--------|-------|------|
| IMU silent or Core 1 hung, armed, Stabilized / AltitudeHold | Sticks after 20 ms, reset at ~2.5 s, disarmed | Sticks after 20 ms, and they stay. Armed, engines unchanged. Radio shows `NOATT` | 2 |
| Attitude back after more than 100 ms missing (one gap, or several within 10 s), having armed once this boot | Up to ~2.5 s: Stabilized resumes at once, on an attitude that missed the gap | Attitude logged and sent to the radio, **not** used for control until power-off (event 76, `NOATT`), also after a disarm and re-arm | 2 |
| Same, up to 100 ms missing | Resumes at once | Same as before | 2 |
| IMU silent or Core 1 hung, armed, Manual | Reset at ~2.5 s although Manual needs no IMU | Nothing changes for the pilot | 2 |
| IMU silent or Core 1 hung, then RC failsafe or kill switch, then link back / kill released | Reset | Failsafe and kill as today; re-arm with the gesture, fly on the sticks | 1, 2 |
| IMU or Core 1 lost on the ground before the first arm | Reset into an endless wait | Loop runs, LED flashes red, arming refused (event 75) | 1, 2 |
| PID or calibration save or clear, or ULog erase, while Core 1 is silent | Core 0 waits for ever for Core 1 to pause; reset after 6 s | Refused: nothing changes, live or stored, and a failure event is sent (101, 112, 155 or 61) | 2 |
| MISO stuck low (all-zero samples) | Frozen attitude flown as fresh, no event | Rejected, event 42; sticks after 20 ms | 3 |
| Intermittent IMU: more than ~1 % of the samples empty | Each one is rotation that is never integrated; Stabilized follows the drifting attitude, no event | Event 42, then 76: sticks until power-off. Before the first arm: arming refused (75) | 3 |
| INT1 line lost, SPI fine | As a dead IMU | Samples are polled instead; Stabilized keeps working, event 45 (catch-up) repeats at 1/s | 4 |
| IMU resets itself, back within 100 ms | As a dead IMU | Sticks for less than 0.1 s, then Stabilized again (events 72, 73) | 4 |
| Power-on, IMU doesn't answer | Endless wait, LED slow blue | Retried; then the loop runs (event 74), LED flashes red, arming refused (75). Arms once the IMU answers | 5 |
| Watchdog reset in the air, IMU dead | No control | Boots, sticks live, a fresh gesture arms, all modes fly on the sticks | 5 |
| Watchdog reset in the air, IMU fine | Boots; Stabilized flies on an unseeded attitude, tens of degrees wrong (0009) | Boots; all modes fly on the sticks until power-off (76, `NOATT`) | 5 |
| Watchdog reset **on the ground**, IMU fine | Boots; normal green LED | The same boot as in the air: arming works, no stabilisation in any mode. LED flashes red while disarmed, `NOATT`. Remedy: power cycle | 5 |
| On the ground after a flight in which the attitude was withdrawn (76) | — | Same: red flash while disarmed, `NOATT`, power cycle before the next flight | 2 |

Unchanged: the arming gesture, RC failsafe timing and action, kill switch, mode switch,
gains, trims, and everything while the IMU is healthy.

`OPERATIONS.md`: Arming and disarming, Failsafe (a new "IMU loss" part), Boot, LED table,
flight-mode text, event table. `STATE_DIAGRAMS.md`: a guard on the *Armed* transition of
the arming diagram and a new IMU state diagram.

## Design

### Step 1: first-arm guard (`elle-control/src/arming.rs`, `elle-system/src/system.rs`)

- `ArmingState` gains `imu_block: bool`, set each tick by `FlightController`, and
  `armed_once: bool`, set on every arm and never cleared. A completed gesture or an
  explicit `arm()` is refused when `imu_block && !armed_once`. The gesture is used up, as
  with the ESC-config lock.
- `imu_block` = no attitude sample younger than `IMU_MAX_AGE_MS` (100 ms), from step 2
  on also too much missing time in the last 10 s; and this boot was **not** caused by a
  watchdog timeout. `boot_mode::init` already reads the reset cause; it keeps it in a static
  (F185 needs the same one, whichever lands first).
- `take_arm_refused()` returns the reason instead of a bool, so 75 and 172 are told apart.
  Only `rpc.rs` polls it today; `flight.rs` has to as well.
- LED while disarmed with no live IMU: rapid flash red (new `colors::RED`), ahead of the
  solid and pulsing patterns, behind failsafe and ESC-config.
- It never disarms, and it never refuses a re-arm. This is the first item of TODO's
  "Pre-arm checks"; the gyro-bias and ESC items stay there.

### Step 2: watchdog (`elle-system/src/system.rs`, `elle-app`, `elle-hardware/src/flash/manager.rs`)

- `supervisor_check` always calls `kick_watchdog()`. `check_core1_health` is unchanged:
  events 70/71, `disable_attitude()`, and `core1_healthy: false` into the law.
- What still resets the chip: a control loop stuck for 500 ms, a panic or fault on Core 0,
  and Core 1 stopping **inside a critical section** (the lock is shared between the cores,
  so Core 0 stops with it). These are the cases where a reset is the only way out.
- **Nothing on Core 0 may wait for Core 1.** Two kinds of place do today:
  - The LED block of both loops awaits `IMU_STATUS.read()`, a lock that Core 1 takes
    1000 times a second. It becomes `try_read()` and keeps the previous pattern on a miss.
  - A flash write calls `pause_core1()`, which spins until Core 1 answers. The flash
    manager checks for a sample younger than `IMU_MAX_AGE_MS` before any write or erase,
    waiting up to `FLASH_IMU_WAIT_MS` (100 ms, for the first sample after the previous
    pause), and otherwise refuses. The check is on samples, so it also refuses while Core 1
    is alive with a dead IMU: more than needed, but with no second signal to maintain.
  - The boot-time loads are not checked. They only read, which doesn't pause Core 1, **as
    long as the map is intact**: `sequential-storage` repairs a corrupt one inside
    `fetch_item`, and that writes. A corrupt profile region **and** a Core 1 that doesn't
    run would hang such a load and reset the board again and again (after 6 s each time).
    Two faults at once, and not covered. A ULog peek can repair too, so it is checked like
    a write.
- **A refused request must not look like a success.** The three saves already report a
  failed answer. The others don't look at it, which is wrong today for any failed write:
  - `RpcCommand::ClearMagCal` (`rpc.rs`) zeroes the live offsets and sends 114 "cleared"
    whatever the answer. It must wait for `ProfileEntryCleared` first; otherwise the live
    offsets stay and it sends 112.
  - `level_cal::clear()` applies the identity first and ignores the answer. Flash first,
    then the live mount and 156; otherwise 155.
  - `clear_pid_from_flash()` only logs over defmt. It sends 101 as well.
  - `RpcCommand::EraseULog` sends 34 "erased" whatever the answer. It must check for
    `ULogEraseSuccess`; otherwise 61, sent by the flash manager when it refuses.
  - `PopULog` has no failure answer: a failed pop says `ULogEmpty`, which its caller
    ignores. `PopAndPeekULog` must check for `ULogPopSuccess`, or the host gets the same
    item again; otherwise it ends the extraction, as it does while armed. A refused pop or
    peek sends 61, to say that the extraction was cut short.
  - The texts of 61, 101, 112 and 155 widen from "save" or "erase" to "write refused or
    failed" (OPERATIONS.md, host labels).
- `CrsfFlightMode` gains `attitude_ok`. While false the text is `NOATT` instead of
  `STAB`, `AHLD`, `HDG` and the disarmed texts; `MANU`, `!FS!` and `ESCCFG` stay. The
  LED is no use in the air, so the pilot has to **hear** it. Whether the radio can announce
  a text sensor is not verified: EdgeTX logical switches may only compare numeric sensors,
  and OPERATIONS.md's advice for `WAIT H` rests on the same assumption. Bench row 2i
  settles it. If it can't, a small Lua script on the radio reads the text. Until one of the
  two works, count `NOATT` as something the pilot sees only when looking at the radio.
- **When attitude control comes back.** The aircraft turned while no attitude arrived and
  nobody integrated it, so the quaternion is wrong by up to body rate × missing time, and
  takes tens of seconds to converge (0009). **Nothing bounds the rate.** The 90°/s
  setpoint slew limit is not a limit on it, least of all here: after 20 ms the law is on
  direct sticks, where a held bank stick is a roll command. 100 ms is 9° at 90°/s and 36°
  at 360°/s.
  - Core 1 keeps a running total of missing time, `IMU_MISSING_MS`. A gap between two
    published attitudes longer than `ATTITUDE_HOLD_MAX_MS` counts in full when it ends,
    added **before** the new attitude is published. Measured there and not in the control
    loop, a stalled Core 0 doesn't look like a gap. If the FIFO kept the samples of a gap,
    counting them is unnecessary, but errs towards the sticks.
  - Core 0 keeps a new pure `AttitudeTrust` (`elle-control/src/imu_health.rs`). It sums the
    missing time of the last `IMU_MISSING_WINDOW_S` (10 s). Above `IMU_MISSING_MAX_MS`
    (100 ms, open question 3) `attitude_trusted` goes false until power-off, event 76. One
    rule covers a long gap and a series of short ones, whose errors add up.
  - It latches only after the first arm of the boot, or at any time after a watchdog
    timeout. Before that the aircraft is on the ground: the time counts towards `imu_block`
    instead, and clears itself after 10 s.
  - **Not "only while armed".** After a failsafe or kill in the air the aircraft is disarmed
    and flying; a gap that ends there would hand the re-arm a wrong attitude. The one
    harmless gap is a flash write, which pauses Core 1. The flash manager adds up the time
    of its writes and erases before it yields, and `AttitudeTrust` subtracts it.
  - The limit used is never below `ATTITUDE_HOLD_MAX_MS`, so `IMU_MISSING_MAX_MS` = 0 means:
    once the hold has run out, no return.
  - Both loops then keep **two values**. `valid_attitude` stays what it is, fresh by
    `support::validate_attitude`: for ULog and the navigator. The new `control_attitude` is
    the same, or `None` while not trusted: for `fc.update`, the autotune guard and update,
    and engaging heading hold. The law behaves as with no IMU and doesn't change. One value
    for both would drop `attitude_data` from the log and the attitude from `nav` just when
    they are wanted. CRSF gets its attitude straight from Core 1 and is not affected.
  - The loops' per-tick "stale" event (80) keeps testing `valid_attitude`, so an attitude
    that is fresh but not trusted doesn't repeat it.
- The red pattern of step 1 also shows while disarmed whenever `attitude_trusted` is false,
  with a healthy IMU too. Red then always means "Stabilized will not stabilise". There is no
  other remedy than a power cycle, and OPERATIONS.md says so: never launch on red.
- The restart that is given up: see option C. Side benefit: an IMU fault in ESC-config
  mode no longer resets the board in the middle of an EEPROM write.

### Step 3: sample check (`elle-control/src/imu_health.rs`, `elle-hardware/src/imu/driver.rs`)

- New pure `sample_ok(accel, gyro) -> bool`: both present, all finite, accel not exactly
  zero on all three axes. A live 20-bit accelerometer does not produce that: 1 LSB is
  61 µg, well under its noise.
- A rejected sample is not fused, published, recorded or counted as a heartbeat. The check
  comes before the level cal, which today averages the zeros in: a few only
  shorten the mean, an all-zero run ends as "tilted" (153), which sends the operator looking for the
  wrong fault. The gyro-bias estimator already skips a sample without gyro data.
- Each rejected sample adds 1 ms to the missing time of step 2, unless it lies in a gap
  that counts in full anyway. This is for the likeliest bad joint, one that comes and
  goes: the AHRS integrates 1 ms per **fused** sample, so with every second sample empty
  the attitude stays fresh and drifts by half of every turn. It is never `Lost` (step 4),
  and is untrusted after 0.2 s. The limit works out at 1 % of the samples, sustained.
- Event 42 for rejected samples and event 41 for overflows, each at most once a second.
  `IMU_STATUS.error_count` (`system_status.imu_errors`, always 0 today) counts both.
- Runs of identical non-zero samples are not checked: no known fault gives them, and it is
  one more rule that could fire wrongly. Open question 4.

Step 3 must not land before step 2. Withholding the heartbeat under today's watchdog rule
would turn a frozen attitude, which Manual can still fly, into a reset.

### Step 4: re-initialise in place (`elle-control/src/imu_health.rs`, `elle-hardware/src/imu/driver.rs`)

- The INT1 wait gets a timeout, `IMU_INT_TIMEOUT_MS` (3 ms). On a timeout the driver reads
  the FIFO anyway. Good samples mean only the interrupt line is lost, and the task simply
  goes on at that pace; every queued sample is still fused in order, and the 20 ms hold is
  never reached.
- **Judge the samples, not the errors.** A silent chip shows up as a timeout, `Ok(None)`,
  `FifoOverflow` or zeros depending on how it fails. `ImuHealth::on_wake(now, got_sample)`
  reports `Lost` after at least 3 wakes in a row without a good sample **and**
  `IMU_LOST_MS` (10 ms) since the first of them. It is measured from the first failed
  wake, not from the last good sample, so the long pause of a flash write (Core 1 stopped,
  then one overflow flush) is not taken for a dead IMU.
- `Lost` → event 72, once per episode. Then `initialize()` again, plus the INT1 and tap
  register writes that follow it, which move into one shared function. Retried every
  `IMU_REINIT_PERIOD_MS` (100 ms) for as long as it fails.
  - `ICM42686::initialize` consumes the driver and drops the SPI device when it fails. It
    is given `&mut SpiDev` (`embedded-hal` implements `SpiDevice` for it) and `Imu` keeps
    the device itself. `REG_BANK_SEL` is set to 0 first: the soft reset is a bank 0
    register.
  - An attempt blocks Core 1 for ~1.5 ms (estimate: 1.2 ms of delays plus SPI). Mag and
    baro have a 20 ms I²C timeout and are not affected.
  - Samples of the first `IMU_REINIT_SETTLE_MS` (50 ms) are discarded while the gyro
    starts up (30 ms typical, to confirm in the datasheet), then the FIFO is flushed.
    A shorter value may do; row 4b measures the whole gap.
- Gyro bias, mount, quaternion and the rate filter's state are all kept. Not resetting the
  filter keeps an `imu-raw-log` replay exact without a new record, and a 30 Hz low-pass
  forgets its old state in ~30 ms. A bias window or level cal in progress starts over or
  fails (152), instead of continuing across the gap.
- The unreachable error arm, with its 1 s sleep, is removed.
- Whether attitude control resumes is step 2's rule, unchanged. An IMU that resets itself
  is back after ~60 ms (10 ms to notice, 1.5 ms, 50 ms to settle), inside the limit; a
  second time within 10 s is not. The discarded samples are part of the gap, so a silence
  that would have ended by itself after 50 ms now also goes over the limit: sticks, not a
  wrong attitude.
- Before the first arm of a normal boot a re-initialisation is a new start: bias window
  again, attitude converging as after any boot.

### Step 5: boot without an IMU (`elle-app/src/tasks.rs`, `boot.rs`, `elle-system/src/system.rs`)

- `imu_task` no longer panics. After `IMU_BOOT_TRIES` (3) failed attempts it reports event
  40, sets `IMU_STATUS.absent`, spawns the mag and baro task as usual, signals
  `SUP_IMU_READY` and enters `run()` in the *Lost* state, where step 4 keeps trying.
  Core 1 has to stay alive: a panicked core never answers `pause_core1()`.
- `boot::run` waits for `initialized` or `absent`, at most `IMU_BOOT_WAIT_MS` (500 ms) in
  all, and the supervisor's barrier gives up on `SUP_IMU_READY` after the same time. A
  Core 1 that never starts is then the same case as an IMU that never answers. Event 74.
- Power-on: arming is refused by step 1 until the IMU delivers. The aircraft then comes up
  as usual: gyro bias over the first still second and, with 0009, the seed.
- After a watchdog timeout: arming is allowed, because the alternative is an aircraft
  coming down without engines. `attitude_trusted` starts **false** in that boot even if
  the IMU is fine: there was no still second for the bias and no seed. The board can't tell
  whether that reset happened in the air, so on the ground it is the same: it arms and would
  be launched without stabilisation. The red flash and `NOATT` are the warning. Only a
  watchdog **timeout** counts; the ESC-config reboots are forced resets and boot normally.
- The boot stays the same length when the IMU works.

### Step 6 (later): attitude control back in flight

Sketch only, so that step 2 leaves room for it. `attitude_trusted` returns to true when
the AHRS tilt has agreed with the low-passed accelerometer within 5° for 2 s with |a|
within 10 % of 1 g (`attitude::tilt_disagreement`, and the filter 0009 Part B adds),
**and** the pilot has put CH6 through Manual since. The second condition makes the return
a choice instead of a surprise, clears the PID and re-captures the heading. Known weakness:
in a steady turn the accelerometer agrees with a wings-level estimate, so the pilot has to
do it in straight flight. Whether this is worth having depends on how often event 76
shows up at all.

### Constants (`elle-config`)

`IMU_INT_TIMEOUT_MS` 3, `IMU_LOST_MS` 10, `IMU_REINIT_PERIOD_MS` 100 (0 = never
re-initialise), `IMU_REINIT_SETTLE_MS` 50, `IMU_MISSING_MAX_MS` 100 (0 = no return once the
hold has run out), `IMU_MISSING_WINDOW_S` 10, `IMU_BOOT_TRIES` 3, `IMU_BOOT_WAIT_MS` 500,
`FLASH_IMU_WAIT_MS` 100. Same on both airframes. Asserts:
`IMU_INT_TIMEOUT_MS < IMU_LOST_MS`, `IMU_LOST_MS < ATTITUDE_HOLD_MAX_MS`,
`IMU_MISSING_MAX_MS == 0 || IMU_REINIT_SETTLE_MS < IMU_MISSING_MAX_MS`,
`IMU_REINIT_PERIOD_MS == 0 || IMU_REINIT_PERIOD_MS > IMU_REINIT_SETTLE_MS`.

### Timing

Healthy IMU: a few comparisons and one timer per 1 kHz wake on Core 1, two flag reads per
tick on Core 0. Check `core1_load` and `loop_stages` against the previous build.

### With 0007's equivalence oracle

`flight_law_equivalence.rs` runs today's `system.rs` against the old copy, and step 1
changes on purpose when it arms. Finish 0007 and delete the oracle first (TODO asks for
`FlightLaw` golden outputs before that).

## Relation to other proposals

- **[0005](0005-dual-imu-cross-check.md) (dual IMU).** Independent, and this one first.
  0012 catches an IMU that is silent, absent or sends nothing; 0005 catches one that is
  plausible and wrong, which a single IMU can't show.
  - 0005 says a disagreement "disarms via the existing attitude-controller-off path (same
    effect as `check_core1_health` losing the heartbeat today)". That path does not
    disarm: today it resets the chip 0.5 s later, and after step 2 it means sticks, armed.
    Its wording should change to **attitude control off, still armed**: cutting the engines
    in the air because two IMUs disagree is worse than flying Manual.
  - Both of its IMUs sit on SPI0, so a shorted MISO silences both. 0012 is what covers it.
  - `ImuHealth` is one instance per sensor and can be reused. Its event range (170+) is
    taken now.
- **[0009](0009-attitude-boot-seed.md) (boot seed, arming guard).** They share the question
  0009 leaves open, what its guard does after a reboot in the air. The two need one answer.
  This proposal takes 0009's option (a): **after a watchdog timeout, no arming check that
  assumes the ground applies.** The wrong attitude that remains is handled by
  `attitude_trusted`: the aircraft arms, and flies on the sticks.
  - 0009's guard latches once the attitude has settled, which without an IMU never
    happens. With step 5 it must therefore also skip after a watchdog timeout, or it
    blocks the re-arm this proposal is for.
  - On the ground without an IMU, event 75 comes before 19.
  - An IMU that comes back on the ground needs the seed again: the re-seed trigger list in
    0009 (mag offsets, level mount) gains "IMU re-initialised", still and disarmed.
  - Steps 1–4 don't need 0009, and 0009 doesn't need them. Step 6 needs its Part B.
- **0011** (arming gesture low-high-low, sticks after a failsafe; a draft on its own
  branch). Either can land first, but both change `arming.rs` and `system.rs`.
  - `imu_block` is checked on the last step of the gesture, whichever gesture it is. A
    refused arm uses the gesture up: today it takes another up-down, under 0011 it goes back
    to `NeedLow`, with the stick already there. 0011's RPC arm check comes on top.
  - 0011 wants the attitude controller to run while disarmed. It gets `control_attitude`, so
    it falls back to the sticks when the attitude is not trusted, as when armed. That also
    lets the pilot see it before arming: tilt the airframe, nothing moves.
  - FM text while disarmed: 0011's `LOWTHR` before `NOATT`, since it lasts only as long as
    the stick is up.
  - Both need the 0007 oracle gone; do that once, with the golden outputs 0011 describes.
  - F199 (autotune save after a disarm in the air) is a prerequisite there and closes a gap
    here.
- **F185** (reset cause reported at boot) is separate and small. It is worth landing with
  step 1, since the static is shared.

## Interfaces

- **Events:** 61, 101, 112 and 155 are also sent for refused or failed clears and erases.
- **New events** (block 70–79; whoever lands first takes the number): 72 IMU lost, no good
  sample; 73 IMU delivering again; 74 booted without an IMU; 75 arming refused, IMU not
  delivering; 76 attitude control withheld until power-off (step 2). Host labels and
  OPERATIONS.md rows for each. 70 and 71 keep their meaning. 40, 41 and 42 keep theirs,
  rate-limited.
- **RPC:** `arm` can be refused with event 75. New endpoint `elle/bench/imu-fault`,
  answered only by `imu-fault` builds (Verification). No existing type changes.
- **Flash:** none.
- **ULog:** no layout change. `system_status.imu_errors` starts counting.
- **CRSF / LED:** `NOATT` text; rapid red flash while disarmed without a live IMU, or with an
  attitude that is not trusted.

## Flight-safety risks

| Risk | Effect | Mitigation |
|------|--------|------------|
| Core 1 hangs in software and is no longer cleared by a reset (step 2) | Sticks until landing; no mag, baro or attitude | Better than a reset, which cuts the engines and needs a new gesture. No such hang is on record |
| A Core 0 path waits for Core 1 and was missed | Loop stalls, the watchdog resets as today | Step 2 lists the two found; bench rows 2c and 2d hang and panic Core 1 for minutes, with a save attempt |
| Fallback in the middle of a manoeuvre: a stick held for a bank **angle** becomes elevon **deflection** | Sudden roll or pitch, full stick being full throw | As today after 20 ms, but it now lasts. `NOATT` tells the pilot, by voice if row 2i works out; OPERATIONS.md: on `NOATT`, ease the sticks to centre, select Manual, land |
| First-arm guard refuses a good aircraft (step 1) | Pilot can't take off | Ground only, before the first arm; needs a 100 ms gap in a 1 kHz stream; red LED and event 75 say why |
| Guard blocks a re-arm in the air | No engines | `armed_once`, and no guard at all after a watchdog timeout; host tests for both |
| **Brown-out** in the air: it looks like a power-on | Guard applies. With a dead IMU too, arming is refused; surfaces are live | Two faults at once; today it ends in no control at all. Open question 1 |
| Watchdog reset **on the ground**, then an arm without an IMU | Take-off on the sticks | Red LED and `NOATT` stay on; the pilot has to do the gesture past both |
| Watchdog reset **on the ground** with a healthy IMU, or a second flight after event 76 | Armed and launched in Stabilized with no stabilisation | The same red flash and `NOATT`, not the green LED; OPERATIONS.md: check LED and FM text before each launch; red or `NOATT` means power cycle, not fly. Bench rows 2f, 4c, 5d |
| `sample_ok` rejects good samples (step 3) | Sticks although the IMU is fine | Only missing, non-finite or exactly-zero data; an `imu-raw-log` capture must show no rejects |
| Step 4 takes a slow wake for a loss | Needless re-initialisation, a gap of ~60 ms | 3 wakes **and** 10 ms from the first failed one; longest wake seen is 0.9 ms; bench row 4d across flash writes |
| Attitude resumed after up to 100 ms missing is off by rate × missing time, with no bound on the rate (36° at 360°/s) | Stabilized flies to the wrong angle and holds it until the filter converges | Today there is no limit at all. Limit settled from measured rates before step 4 (open question 3); 0 disables the resume. Manual always works |
| Attitude control withdrawn although the attitude was good (step 2): a slow Core 1, a FIFO that kept every sample | Sticks for the rest of the flight | Needs 100 ms in 10 s, and only gaps over 20 ms count; the normal flights of steps 2–4 must show no 76 |
| Re-initialised chip configured differently from boot | Wrong rate or range, wrong attitude | One shared configuration function; row 4b compares accel and rates before and after |

- **Sensor loss:** the subject. Mag and baro loss are unchanged.
- **RC loss:** unchanged, and it no longer resets the chip when the IMU is dead as well.
- **Core 1 stall:** sticks after 20 ms. If Core 1 runs again, attitude control resumes only
  within the 100 ms of step 2, about as much as the FIFO holds (~100 samples).
- **Flash write:** disarmed only, as today; refused while Core 1 is silent. An autotune save
  after a failsafe or kill in the air (F199) also pauses Core 1, and step 2 forgives that
  gap like one on the ground. As today; fixing F199 closes it.
- **Reboot in the air:** step 5. Still engines off and surfaces centred for the
  length of the boot, which row 5c measures.

## Verification

### Host tests (`elle-control`, both platforms)

- `tests/arming.rs`: no live IMU → gesture and `arm()` refused with the reason, gesture
  used up; IMU back → arms; armed once, then disarmed by failsafe or kill, IMU dead →
  **arms**; watchdog-timeout boot with no IMU → arms; ESC-config lock still wins.
- `tests/imu_health.rs`: `sample_ok` on real, missing, NaN, all-zero and single-zero-axis
  samples. `ImuHealth` for each way of failing (timeouts, `Ok(None)`, overflows, zeros);
  one overflow after a 400 ms pause is not a loss; one `Lost` per episode; retry period.
- `tests/attitude_trust.rs`: gaps of 99 and 101 ms keep and lose the trust; gaps of 5, 30
  and 300 s lose it; **two 60 ms gaps** 1 s apart lose it, 11 s apart don't; **alternating
  good and zero samples** lose it within 0.25 s, one zero in 200 never does; limit 0: a
  21 ms gap loses it, a single zero sample doesn't; a long gap before the first arm blocks
  the arm for 10 s and keeps the trust; one that starts armed and ends after a failsafe
  loses it; a 400 ms flash write doesn't, a 5 s gap with a 400 ms write in it does; trust
  starts false after a watchdog timeout and never returns.
- The five callers above are async code on hardware signals with no host harness. If the
  step moves their decision (answer → event, apply or keep) into a small pure function,
  test that; the end-to-end check is bench row 2d.
- `tests/imu_bursts.rs`: the pinned `icm426xx` (dev-dependency) on a mock SPI: 0x00, 0xFF
  and a real packet through `sample_ok`. It pins the driver behaviour F196 and F197 rest on.
- `FlightLaw`: Stabilized in a bank, attitude stops, `core1_healthy` drops 2 s later →
  sticks at 20 ms and still sticks at 60 s, armed, engine output following the throttle.
  Attitude back after 5 s through `AttitudeTrust` → still sticks.
- `system.rs` on the shims that `flight_law_equivalence` uses today (keep them when the
  oracle goes; their `watchdog::feed` is a no-op and has to count): **the watchdog is fed on
  every tick** with no heartbeat for 60 s, in the
  order IMU loss → RC loss → restored → re-arm, and the same with the kill switch. This is
  the test that fails for option B.

### Replay

`elle-replay` on an existing `imu-raw-log` capture: attitude identical to the logged one
(steps 3 and 4 change nothing for good samples).

### Bench fault injection (new TEST_PLAN 6.12)

The lines can't be cut cleanly on an assembled board, so a bench-only feature `imu-fault`
injects faults inside the driver, below the code under test. `compile_error!` without
`rpc-control`, so it can't get into a flight build; listed in `GetBuildInfo`. Faults, by
`elle direct imu-fault <kind>`: `silent` (no interrupt, no data), `int` (interrupt ignored,
data fine), `zero`, `ones` (every byte 0x00 / 0xFF), `zero2` (every second
sample 0x00), `reset` (a **real** soft reset of the chip), `hang` and `panic` (Core 1),
`hang0` (Core 0 loop), each until cleared or for a given time, and `boot` (the IMU doesn't
answer after the next reset either, kept in watchdog scratch 2). The feature lands with step 1; each step adds the faults its rows need.

**Props off.** RPC+RC build with `imu-fault`, transmitter on, SD card in. "Sticks" means:
surfaces follow the sticks directly and motors follow the throttle.

| # | Step | Action | Expected |
|---|------|--------|----------|
| 1a | 1 | Before the first arm: `silent`, gesture at once | Refused, 75, red flash. (Until step 2 the board resets after 2.5 s) |
| 1b | 1 | Clear it, gesture | Arms |
| 1c | 1 | Arm, disarm, `silent`, gesture within 2 s | Arms |
| 2a | 2 | Armed, Stabilized, throttle ~20 %: `silent` for 5 min | 83 and 80 at once, 70 at 2 s, `NOATT`; sticks throughout, no reset, stays armed |
| 2b | 2 | During 2a: transmitter off 5 s, then on, gesture. Again with the kill switch | 14 / 15 or 16 / 17, motors stop, **no reset**, re-arms, sticks |
| 2c | 2 | `hang`, then `panic`, armed, 5 min each | As 2a. Each needs a power cycle afterwards |
| 2d | 2 | During 2c, disarmed, both calibrations stored: `mag cal clear`, `level cal clear`, `ulog erase`; eagle also `savepid`, `clearpid` (the dart ignores both, `IGNORE_PID_FLASH`) | 112, 155, 61; eagle 101 twice. Never 114, 156 or 34. `mag cal` and `level cal` still show the calibration, and it loads (115, 157) after the power cycle. Loop keeps running, no reset |
| 2e | 2 | `hang0` | Reset within ~0.5 s: the watchdog still works |
| 2f | 2 | Armed, Stabilized: `silent` for 5 s, then clear; disarm, re-arm | 83, 80, 70, then 71 and 76. The attitude on the radio moves again, surfaces **stay on the sticks**, also after the re-arm. Red flash while disarmed although the IMU is fine, `NOATT`. A power cycle clears both. ULog `attitude_data` and `nav` go on after the gap, `controller` shows no attitude control |
| 2g | 2 | Armed: `silent` for 60 ms; again after 15 s; then twice within 5 s | Stabilized returns each time until the last, which gives 76 |
| 2h | 2 | Armed once, disarmed: a mag cal save, both cal clears, 10 times | No 76: a flash pause is not a loss |
| 2i | 2 | On the real radio: a logical switch and voice alert on FM = `NOATT`; if the radio doesn't offer it, a Lua script. Then `silent` | The alert sounds within a few seconds, not in normal use. Record which of the two worked, and correct OPERATIONS.md |
| 3a | 3 | Armed, Stabilized, airframe held banked: `zero` | Sticks within 20 ms, 42 at ≤ 1/s, no deflection held against the bank |
| 3b | 3 | Same, `ones` | Sticks within 20 ms, 41 at ≤ 1/s |
| 3c | 3 | Armed, Stabilized: `zero2` | 42, then 76 within ~0.3 s; sticks. Before the first arm: arming refused (75), possible again ~10 s after clearing it |
| 4a | 4 | `int` | Stabilized keeps working; no 72 |
| 4b | 4 | `reset`, still and then while rotating by hand, 20 times | Once every 15 s: 72, 73, attitude control back each time (with the limit at 100). Record the missing time and the angle error after it. Accel and rates as before |
| 4c | 4 | `silent` for 2 s, then clear | 72, 73, 76; surfaces on the sticks, red flash and `NOATT` as in 2f |
| 4d | 4 | As 2h | No 72 and no 76 |
| 5a | 5 | `boot`, probe reset (must read as a power-on, not a watchdog timeout) | 40, 74, red flash, surfaces follow the sticks, arming refused (75), mag and baro alive |
| 5b | 5 | Clear it | 73, 46 after a still second, arms, Stabilized works |
| 5c | 5 | `boot`, then `hang0` while armed | Boots by itself, gesture arms, sticks. Record the time from reset to the first surface response |
| 5d | 5 | `hang0` while armed, IMU fine | As 5c, with 76: Stabilized selected but on the sticks. Red flash while disarmed, not green; normal again after a power cycle |
| 5e | 5 | Normal power-on, 10 times | Boot as long as before, no 74 |

Then on the **flight build**: rows 2a–2b once with a real fault. On a spare board, short SPI0
MISO (PIN_0) to ground for a few seconds at a time; it also shows what an open MISO reads,
which the audit could not say. Then TEST_PLAN 1.3, 1.4, 6.1, 6.3 and 6.4 unchanged.

### Flight

No fault is injected in flight. After each of steps 2–4, one normal Stabilized flight per
airframe: no event 70, 72 or 76, events 83 and 80 no more often than before, `core1_load`
and `loop_stages` within ~10 % of the previous build. With step 2 also a minute of Manual
in the same flight, since it is now the plan for a dead IMU, with a few full-stick rolls and
pitches at a safe height: their peak rates settle open question 3.

## Rollback

| Step | Off without a revert | Otherwise |
|------|----------------------|-----------|
| 1 | — | Revert; **not on its own once step 2 is in** (arming without an IMU) |
| 2 | `IMU_MISSING_MAX_MS` 0: attitude control never returns once the 20 ms hold has run out | Revert steps 3–5 with it: they rely on it |
| 3 | — | Revert its commit |
| 4 | `IMU_MISSING_MAX_MS` 0: re-initialises, never resumes control. `IMU_REINIT_PERIOD_MS` 0: no re-initialisation | Revert its commit |
| 5 | — | Revert its commit; a dead IMU then waits for ever at boot again |

Nothing is written to flash, so a rollback leaves nothing behind.

## Until this lands

An IMU or Core 1 fault in flight means a reset ~2.5 s later, in every mode, and nothing the
pilot does prevents it. If the board comes back, it needs the arming gesture and the
attitude is not to be trusted: stay in Manual. OPERATIONS.md events 70 and 80 should say so
now; that is a doc fix and doesn't wait for this proposal.

## Open questions

1. **Brown-out.** `Watchdog::reset_reason()` can't tell a brown-out in flight from plugging
   in the battery. Can the RP2350's `POWMAN` reset flags, on the bench with a real battery
   plug-in and a supply dip? If yes, a brown-out counts as a reset in the air. If no, is a
   guard that applies after a brown-out acceptable (0009 has the same gap)?
2. **After a watchdog reset, sticks until power-off** even with a healthy IMU (step 5).
   The alternative is to trust the attitude as today. Recommended as written; the user's
   decision, together with 0009's.
3. **100 ms resume limit.** Provisional; settle it before step 4 from **both** factors: the
   missing time of a chip reset (row 4b, on a branch) and the highest body rates, from
   `attitude_data` of existing flights and the full-stick Manual rolls of step 2's flight.
   Proposed rule: limit × highest rate ≤ 10°. At ~60 ms per reset no limit passes above
   ~170°/s; the resume is then dropped (constant 0) and a reset IMU means sticks.
4. Log runs of identical samples (count only, no action) in the `imu-raw-log` build, to
   learn whether the check is ever needed?

## Doc updates

- [ ] `docs/OPERATIONS.md`: arming refusal, IMU loss, boot without an IMU, LED, `NOATT`,
  events 72–76, wider 61/101/112/155; how the radio announces the FM text, as row 2i found
  it (also for `WAIT H`); events 70 and 80 corrected now
- [ ] `STATE_DIAGRAMS.md`: arming guard; IMU state diagram
- [ ] `TEST_PLAN.md`: 6.12
- [ ] `CLAUDE.md`: watchdog and supervisor, IMU pipeline, boot, `imu-fault` feature
- [ ] `crates/elle-ulog/README.md`: `imu_errors` counts
- [ ] `TODO.md`: pre-arm check 1 done; free event ranges
- [ ] `docs/changes/0005-dual-imu-cross-check.md`, `0009-attitude-boot-seed.md`: the points above
- [ ] `CHANGELOG.md`: operator behaviour, event codes
