# 0011: One arming rule, and the sticks after a failsafe

| | |
|-|-|
| Status | Draft: two decisions for the owner (below), accepted [step by step](#landing-order); no code written |
| Airframes | both |
| Date | 2026-12-30 |
| Version impact | breaking ([rules](../VERSIONING.md#bump-rules)): the arming gesture and what Stabilized does while disarmed |
| Surfaces | operator behaviour (arming gesture, RPC `arm` with `rpc-rc`, surfaces while disarmed, FM text), event codes (24 added, 18 also sent by `rpc-rc`) |

**Decision 1 (arming).** Recommended: the gesture is **low, high, low**, read from the
raw stick in every mode, and starts again from nothing after every disarm, kill,
failsafe and boot. The cost is one extra down-up of the throttle to restart the
engines in the air.

**Decision 2 (sticks).** Recommended: with an RC pilot, Stabilized and AltitudeHold keep
flying the surfaces while disarmed, engines off, and in both the sticks command the
attitude. It decides what the pilot has during that extra down-up, so it lands
**before or with** decision 1's gesture change, never after. Its price: with the sticks
centred it holds the nose level, and a wing without thrust held level slows down until
it stalls. The pilot has to lower the nose.

## Motivation

[`OPERATIONS.md`](../OPERATIONS.md#arming-and-disarming) promises three things: the
aircraft always arms with the engines at zero, every re-arm needs a fresh up-and-down,
and releasing the kill switch does not re-arm. The December 2026 audit found a case
that breaks each of them. The F numbers are its findings. "Host run" means the real
`FlightLaw` or `ArmingState` (F242: the real `system.rs` through the 0007 shims),
with the loop code around it copied or read. None has been tried on hardware.

| # | What happens today | Evidence |
|---|--------------------|----------|
| F242 | `rpc-rc`: RPC `arm` checks neither stick nor link. After a link loss it clears the failsafe flag, the engines run at the last stick position received, and no new failsafe comes, because `check_failsafe` only acts on a *change* of link state. The kill switch can't help, since no frames arrive. An RPC `disarm`/`stop`, the transmitter coming back or the battery ends it | Host run: stick at half, TX off, `arm`: DShot 1120 on both engines, still running 10 s later |
| F212 | In Stabilized and AltitudeHold the gesture sees the throttle *after* the throttle curve, and applies the curve again. "High" needs raw 418 (20 %) instead of 614 (30 %), and it arms anywhere up to raw 239 | Host run: DShot 194 on both engines on the arming tick at raw 239. Manual: 614 / 200 / 0, as documented |
| F202 | A kill only clears the gesture if the aircraft was armed. Disarmed, throttle up, kill on, throttle down, kill off: it arms on the release | Host run, all three modes; the kill block is `flight.rs` and `rpc.rs` |
| F2 | "High" is a level, not a movement. After a failsafe, kill or RPC `disarm`/`stop` (`rpc-rc`) with the stick still up, the stick that never moved counts as the "up", and **pulling the throttle to zero arms**. A boot with the stick up does the same | Host run |
| F195 | Disarmed in Stabilized or AltitudeHold, the attitude controller is off and its zeros go to the mixer: the elevons sit centred whatever the sticks do. After a dropout longer than 300 ms or a kill in the air, the link is back but pitch and roll are dead until the re-arm, or until CH6 goes to Manual. Losing the IMU as well gives *more* control: that falls back to the sticks | Host run, 400 ticks after the restore |

F2 is the one with a real trade-off. Pulling the throttle to zero is what a pilot does
to make an aircraft safe, for example after a dropout that ended in the grass, and it
leaves the aircraft armed. The same movement is also today's quickest engine restart in
the air.

## Decision 1: the arming rule

### Which throttle value

The raw channel, `raw.channels[THROTTLE_CH]`, in every mode, as Manual does now. The
curve is then applied once, inside `ArmingState`, and the two documented thresholds
hold everywhere. The alternative, thresholds in curve units, moves the Manual gesture
and needs a new constant. Normalized (RPC) commands never drive the gesture. No
firmware path relies on that today: pure RPC sets `explicit_arming_only`.

### Which gesture

How many throttle strokes it takes to get thrust back, link restored, stick where it
was at the loss (arming part of A and B from host runs):

| Stick at the loss | A, today | B, low-high-low | C, B plus a window |
|-------------------|----------|-----------------|--------------------|
| Above 30 % (raw ≥ 614; in Stabilized ≥ 418 today) | 2: down, up | 4: down, up, down, up | 2 inside the window, then 4 |
| Below that, engines on | 3: up, down, up; pulling down first does nothing | 4 | 3 inside the window, then 4 |
| Zero | 3: up, down, up | 3 | 3 |

| Option | For | Against |
|--------|-----|---------|
| **A. High-low, as now** (fix F212, F202 and F242 only) | Quickest restart from cruise | Pulling to zero after a failsafe or kill arms (F2). Whether the short restart works depends on where the stick was |
| **B. Low-high-low** | Pulling to zero never arms, whatever came before. One rule for boot, kill, failsafe and restore. Unchanged for a normal pre-flight: the stick is already at zero | One extra down-up to restart from cruise; a boot with the stick up needs it too, including a reboot in the air. Every loss starts it over, so it needs a longer stretch of clean link than A: at the edge of range the engines may stay off |
| **C. B, but for `RELIGHT_WINDOW_MS` (say 5 s) after a loss while armed, A applies** | Quick restart after a short dropout. Kill, disarm and boot get B | The likeliest F2 case is a dropout at low height, a crash, and a pull to zero within seconds: exactly inside the window, and the aircraft then stays armed with no limit. A rule that depends on time is hard to practise, and `ArmingState` needs a clock |
| **D. Re-arm by itself when the link returns** | No restart needed | Engines start without the pilot asking, on the ground too. Rejected |
| **E. An arm switch** | Unambiguous, no stick movement | CH5–CH8 are taken; needs a free channel and a radio change on both aircraft. Worth its own proposal; it would replace this gesture |

**Recommended: B.** The hazard in A and C is a live aircraft that the pilot has just
made safe, found by whoever picks it up. The cost of B is time, at a moment where the
pilot has surfaces (decision 2) and has to look, decide and wait for the props anyway.
It also fails in the right direction: a pilot who forgets and only does down-up gets no
thrust, and repeating the same pump gives it. Nothing refuses a restart in the air
otherwise: no timer, no attitude check (0009's guard is latched on the ground).

**Repeated dropouts** are B's real cost. At the edge of range one loss is rarely the
only one, and each gap over 300 ms clears the gesture. From cruise, A needs the link for
one pull to zero; B needs it for down, up, down without a gap. Keeping the progress over
a gap would not be safe: the stick may have moved unseen, and "stick low when the link
returns" would arm, which is F2 again. What helps is flying back towards the pilot,
which decision 2 allows between the gaps.

What B costs in seconds and height is **not known**. The extra stroke pair is probably
around a second, but nobody has timed it, and neither aircraft's unpowered sink rate is
measured. So the gesture carries a gate: the glide flight and the relight drill below,
both possible on today's firmware, **before** the owner chooses. If the extra time is
unacceptable, C is the fallback, with its window as short as the drill allows; the state
machine is the same plus one entry.

### What clears it

`ArmingState` replaces its flag with three steps: `NeedLow` → `NeedHigh` →
`NeedReturn` → armed. "Clear" means back to `NeedLow`. Low is where the throttle curve
gives zero (raw ≤ 200), high is raw ≥ `ARM_THROTTLE_HIGH_RAW` (614).

| Event | Armed | Gesture | Failsafe flag |
|-------|-------|---------|---------------|
| Boot | off | clear | off |
| Kill switch on | off | clear, **on every killed tick**, armed or not | unchanged |
| Kill switch released | off | starts from `NeedLow`: a stick that is up has to come down, go up and come down | unchanged |
| Link lost (> 300 ms) | off | clear, and held clear while lost: the loop replays the last frame | set |
| Link restored | off | starts from `NeedLow` | off |
| RPC `disarm` / `stop` | off | clear | unchanged |
| Arming lock / unlock (0002) | off | clear | unchanged |
| Armed by gesture or RPC | on | clear | off |

A warning (200–300 ms) clears nothing: a replayed frame repeats the stick and can't
advance the gesture. A complete low-high-low made after the kill is released arms, as
now; the kill switch only guards while it is on.

### What RPC `arm` requires

| | Pure RPC (`rpc-control`) | `rpc-rc` |
|-|--------------------------|----------|
| Gesture | Not used | Works as in flight; `arm` skips it |
| Throttle | Commanded throttle 0 (event 18), unchanged | Raw stick at zero thrust in the last frame (event 18) |
| Link | Unchanged: the `arm` frame itself is fresh host traffic | A frame has been received and is ≤ `RC_WARNING_MS` old (event 24) |
| Kill switch | None | Off (event 24) |
| Arming lock (0002) | Refused, event 172, unchanged | Same |

Dropping RPC `arm` from `rpc-rc` would be simpler and just as safe, and the operator
has the transmitter anyway. It is kept because `direct arm`, the TUI and `elle mcp` use
it in both builds.

Second barrier, for any path to "armed" with a dead link: `check_failsafe` acts on the
level too. Lost **and** armed runs the loss again (disarm, safe positions, event 14). By
reading, it also closes the pure-RPC version of F242: an `arm` still queued when a
stalled loop resumes, after the host has gone.

`arm()` keeps clearing the failsafe flag. Refusing while the flag is set looks tidier,
but in pure RPC the first `arm` after a silent host is processed before
`check_failsafe` has seen the new frame, and would be refused for no visible reason.

## Decision 2: the surfaces while disarmed (F195)

Failsafe and kill are not part of this. While either is active the surfaces are
centred, as now. The question is what follows, with the link good and the engines off.
It is a question about an RC pilot in the air, so it covers flight builds and `rpc-rc`.
Pure RPC and ESC-config boots keep centred surfaces ([below](#rpc-builds-and-stop)).

Host run on the eagle, 45° right bank, roll stick well right (asking for ~34°),
elevons left/right in µs before trim: Stabilized held 1622 / 1377 before the loss, a
gentle roll back to the left.

| Option | Elevons after the restore | For | Against |
|--------|---------------------------|-----|---------|
| **A. As now**, documented | 1499 / 1499 | Nothing moves on the bench. Centred elevons don't fight a glide: the nose is free to drop and keep speed (trimmed glide not measured) | No pitch or roll control in the air until the re-arm or CH6 Manual; a bank is never levelled |
| **B. Sticks drive the elevons**, as in Manual | 1120 / 1878: near full throw, rolling **further right** | Simple; a stick always does something; nothing moves unless a stick does | The same stick means something else than half a second before, on an aircraft already banked, and changes back at the re-arm. In AltitudeHold sticks that did nothing suddenly do everything |
| **C. The attitude controller keeps running**, engines off | 1615 / 1384 | The pilot has the aircraft from before the loss, minus thrust. In Stabilized the sticks mean the same before, during and after the re-arm. It is what `STATE_DIAGRAMS.md` already says ("the mode follows CH6 armed or not"). Surface directions can be checked before flight without arming | Elevons react to handling on the ground, disarmed, kill off, CH6 not in Manual. Until 0009 lands they also follow the false tilt after boot. **Centred sticks hold 0° pitch without thrust, which ends in a stall unless the pilot lowers the nose** |
| **D. C, only after a disarm in the air** | 1615 / 1384 | Quiet bench | Nothing tells the air from the ground, so it becomes "was armed since boot": the same movement, with a hidden condition |

The dart gives the same picture (1592 / 1407 before; B 1120 / 1878; C 1582 / 1416). C
is not identical to "before" because the integrators are held at zero while disarmed.

**Recommended: C.** The audit's reviewers leaned towards B, because C moves surfaces
during handling and touches the code that reads `is_attitude_enabled`. The numbers
above are why this proposal differs: B hands over a stick position chosen for another
control law. On the second point, both autotune checks and the LED also test
`is_armed()` first, so they don't change. On the first, with the kill switch on or CH6
in Manual the elevons don't react to handling; engines are off throughout.

### Airspeed

This is C's weak point, and the reason it needs a trained pilot. Nothing here measures
airspeed or protects against a stall. The eagle has departed three times in five
launches when high and slow ([`OPERATIONS.md`](../OPERATIONS.md#launch-eagle)).

- Stabilized, sticks centred: 0° pitch is held, speed bleeds off, the angle of attack
  grows, the wing stalls. A gives a passive aircraft instead: worse in a bank, better
  for a pilot who does nothing.
- C is still recommended because it gives the pilot the means: levelling at once, and
  nose down on the stick, to −15° on the eagle and −25° on the dart. A gives neither.
- This is not new behaviour of the law: armed in Stabilized with the throttle at zero
  does the same today (host run: identical elevons, integrators zero).
- **AltitudeHold is different, and must not hold level while disarmed.** Its setpoint is
  fixed at 0°/0°, so the pilot could not lower the nose at all. Decided here:
  **while disarmed, AltitudeHold uses the Stabilized setpoints**, i.e. the sticks (host
  run, full pitch range on both airframes). Sticks that did nothing before the loss now
  act, but as an attitude demand, smoothed and slew-limited, not as raw deflection. At
  the re-arm it holds level again, before there is thrust, so the procedure says to leave
  AltitudeHold first. Alternatives: centred elevons in that mode only (the pilot has to
  find CH6 to get anything), or level hold as when armed (rejected: a stall the pilot
  can't prevent).
- Not proposed: a nose-down setpoint while disarmed. It would help a pilot who does
  nothing, but the glide attitude isn't known. The glide flight below shows which pitch
  holds speed; the owner can then add it before accepting step 3.

**Engines back in the air** (for OPERATIONS.md):

1. **Lower the nose at once** and level the wings. Leave AltitudeHold for Stabilized.
2. If the surfaces don't answer, the link is still lost or the kill is on.
3. Throttle down, up past 30 %, down to zero: it arms. Then throttle up, wait for speed,
   and only then raise the nose.
4. Low, or no thrust after the second try: fly the landing, nose down until the flare.

### What stays on, what stays off

Under C, while disarmed:

- The integrators stay at zero (`low_throttle` is already true when disarmed), the yaw
  damper stays off and the engine outputs stay 0.
- **Heading hold must not run.** Today it survives a link loss and would take the roll
  stick in the glide (F18), with the wrong sign (F12). F18's fix, hold only while
  armed, is a prerequisite in both loops.
- CH6 Manual gives direct control, as now.
- Events 80 and 83 can now fire. They report only while the controller is on, which
  today means armed (host run: disarmed, held sample at 10 ms → 83, expired at 20 ms →
  80; neither today). A flash save while disarmed pauses Core 1, so a PID or calibration
  save can bring them, and when the sample expires the sticks drive the elevons directly
  until the next one. Kept, not silenced: in a glide they are real.

### RPC builds and `stop`

`FlightLaw` is shared, so C applied to every disarmed tick would reach further than the
RC pilot. The condition for the controller is therefore: mode is Stabilized or
AltitudeHold, Core 1 healthy, and **armed, or neither `explicit_arming_only` nor the
arming lock set**. Host run with exactly that condition, both airframes:

| Build | Disarmed in Stabilized or AltitudeHold | `stop` |
|-------|----------------------------------------|--------|
| Pure RPC | Centred, as now. There is no pilot in the air, and `mode stabilized` should not wake the surfaces on a bench | Unchanged: engines off, surfaces centred and they stay centred |
| ESC-config boot, either build | Centred, as now (arming is locked) | Unchanged |
| `rpc-rc` | C, as in flight | Engines off. The surfaces centre for one write, then the same tick's update hands them back to the pilot |

For `rpc-rc` the last cell is a choice, not an accident: whoever types `stop` is not the
pilot, and freezing the surfaces of an aircraft in the air would undo decision 2. Manual
already behaves that way in this build. To centre them there, use the **kill switch**.
OPERATIONS.md says today that `stop` zeroes the surfaces, in its pure-RPC section, where
it stays true; the `rpc-rc` case gets its own line. The alternative, holding safe
positions until the next arm, needs a new latch in the law and a rule for clearing it.

## Behaviour delta

| Situation | Before | After |
|-----------|--------|-------|
| Normal pre-flight: stick at zero, up past 30 %, back to zero | Arms | Arms. In Stabilized and AltitudeHold it now takes 30 %, not 20 %, and the bottom of the stick |
| Arm in Stabilized with the stick or trim resting at raw 201–239 (10–12 %) | Arms, engines start | Doesn't arm |
| Power on, stick up, lower it | Arms | Doesn't arm; full gesture needed |
| Failsafe or kill in the air, link back or kill off, throttle to zero | Arms if the stick was above ~30 % | Doesn't arm; down, up, down arms |
| Throttle up while disarmed, kill on, throttle down, kill off | Arms | Doesn't arm |
| `rpc-rc`: `arm` with TX off, no frame yet, or kill on | Arms (kill on: disarmed again in the same tick) | Refused, event 24 |
| `rpc-rc`: `arm` with the stick up | Engines go to the stick | Refused, event 18 |
| Flight and `rpc-rc`: disarmed, Stabilized, link good, kill off | Elevons centred | Elevons fly the attitude the sticks ask for, engines off; sticks centred = level, **which stalls without thrust** |
| Same in AltitudeHold | Elevons centred | As Stabilized while disarmed: the sticks command the attitude. Level hold again once armed |
| `rpc-rc`: `stop` in Stabilized or AltitudeHold | Engines off, elevons centred | Engines off, elevons stay with the pilot; kill switch centres them |
| Pure RPC, disarmed or after `stop`, any mode | Stabilized/AltitudeHold centred; Manual follows `elevon` | Unchanged |
| ESC-config boot, Stabilized or AltitudeHold | Elevons centred | Unchanged |
| Flash save or IMU gap while disarmed in Stabilized or AltitudeHold | Silent | Events 83 / 80 possible (flight, `rpc-rc`) |
| FM text, disarmed, stick up, gesture waiting for low | `WAIT H` / `NOHOME` / `WAIT` | `LOWTHR` |

OPERATIONS.md: firmware modes table, *Throttle gesture*, *RPC*, *Kill switch*,
*Failsafe* (the "Restored" row plus the "engines back in the air" procedure above),
*Flight modes*, `stop` with `rpc-rc`, events 24, 80 and 83. STATE_DIAGRAMS.md: the
arming diagram gains the low step, and `K → D` and `H → D` really clear.

## Design

- `elle-control/src/arming.rs`: the three-step gesture; `needs_low()` for the FM text
  (`FlightLaw` answers false with `explicit_arming_only`); a pure
  `explicit_arm_check(last raw throttle, frame age, kill) -> Result<(), ArmRefusal>`.
- `elle-control/src/flight_law.rs`: `arming.update` takes the raw channel for `Raw`
  commands in every mode; `norm.throttle * 2047` goes. For decision 2, `armed` in the
  controller's condition becomes `armed || (!explicit_arming_only && !locked)`, and
  AltitudeHold takes the Stabilized setpoints while that holds and it is disarmed.
- `elle-system/src/system.rs`: `check_failsafe` handles Lost-and-armed.
- `elle-app/src/flight.rs`, `rpc.rs`: `fc.disarm()` on every killed tick, without the
  `is_armed()` test; the `rpc-rc` `Arm` branch calls the check. `disarm()` also drops
  heading hold, so F18 goes first or with it.
- Constants: none new (C of decision 1 would add `RELIGHT_WINDOW_MS`).
- Timing: a few comparisons per tick on Core 0. Decision 2 runs the PID while disarmed,
  at the cost it already has while armed.

### Landing order

The steps are **accepted one by one**, because they wait for different things. The
status row names the accepted ones (for example "Accepted: steps 1–2; 3–4 draft"), and
only those may be implemented. `Implemented` and `Verified` apply once all have landed,
or the rest is withdrawn.

| Step | Content | Can be accepted when |
|------|---------|----------------------|
| 1 | The oracle (next section), test only | Now; needs no proposal |
| 2 | F202 and F242: the kill clears on every tick, the RPC check, the second barrier; F18's fix with them | Now: independent of both decisions, and it costs the pilot nothing in the air |
| 3 | Decision 2 | Glide flight flown and read; F18 and F199 fixed |
| 4 | Decision 1: F212 and the low step. Never before 3: it would lengthen the time without sticks | Glide flight and relight drill done, B or C chosen |

### The 0007 oracle (F157)

`flight_law_equivalence.rs` runs the pre-0007 controller next to today's and wants
identical bits. Each change was tried alone against it, on both airframes:

| Change | Oracle |
|--------|--------|
| F212, `Raw` from the channel, normalized conversion kept | Passes: the stream never crosses the wrong band |
| F212, conversion removed (recommended) | **Fails** (op 6468): the last ticks arm by gesture from normalized commands, which no firmware does |
| Low-high-low | Passes, and **proves nothing**: the old copy uses the same `ArmingState`, so both sides change |
| Second barrier in `check_failsafe` | Passes: the stream never arms with a dead link |
| Decision 2, B or C, C also with the pure-RPC and lock exceptions | **Fails** (op 4730): first disarmed Stabilized tick |
| F202, F242 check | Not covered: that code is in the loops, not in `system.rs` |

So it blocks two intended changes and can't judge the rest. 0007's own plan applies: it
is merged with its host tests passing, which is what `Implemented` means. Record the
scripted stream's `FlightLaw` outputs as a golden file for both platforms **from the
unchanged law**, then delete the old copy. Each step above then shows its effect as a
reviewed change to that file, and a line that moves outside the expected ticks is a
bug. Keep the shims: they are the only way to run `check_failsafe` on the host, and the
second barrier needs a test. The scenario's normalized gesture at the end becomes "does
not arm". Do not patch exceptions into the oracle: it would no longer prove anything,
and would still need deleting.

## Interfaces

- **Events:** 18 also from `rpc-rc`. New 24 `EVT_ARM_REFUSED_LINK`, "RPC arm refused:
  no live RC link, or kill switch on". It belongs with the safety events, but 10–18 are
  used and 0009 takes 19, so that block is full; 24 is the next free code, inside the
  CRSF block (20–29), whose subject is at least the same link. `event.rs` gets a "Safety,
  continued" comment there, as GNSS has at 140. Check that the unmerged 0006 uses
  neither. Host label and OPERATIONS.md row.
- **RPC:** no type or endpoint changes. `arm` still answers "queued"; the result is the
  event and `GetStatus`.
- **Flash:** none.
- **Events 80 / 83:** also while disarmed (decision 2); OPERATIONS.md rows.
- **ULog:** no layout change. `controller` P and D terms are no longer always zero while
  disarmed in Stabilized (decision 2).
- **CRSF telemetry / LED:** FM text `LOWTHR`, only while disarmed with the kill off, the
  link good and the gesture in `NeedLow`, which then means the stick is up. It hides
  `WAIT H` / `NOHOME` no longer than that; `!FS!` and `ESCCFG` still win. LED unchanged.
  In pure RPC the gesture never runs and would sit in `NeedLow` for the whole boot, so
  `FlightLaw::needs_low()` is false with `explicit_arming_only`: no `LOWTHR` there.

## Flight-safety risks

| Risk | Effect | Mitigation |
|------|--------|------------|
| Dropout at low height, engines come back one pump later | Longer glide, possibly a landing that a quick restart would have avoided | Decision 2 first; drill as a gate; FM text; the procedure in OPERATIONS.md. Residual risk, accepted knowingly or C chosen |
| Pilot does the old down-up | No thrust | The same pump again gives it; `LOWTHR` while the stick is up |
| Stick or trim never reaches raw 200 | Can't arm in Stabilized, as in Manual today | Found at pre-flight, not in the air: the first arming needs it too. Radio check in the bench rows |
| Pump past 30 % while pulling up | None: engines are off until armed | Arming still only happens at zero thrust |
| RC loss during the gesture, or one dropout after another | The gesture starts over each time; the engines may never come back at the edge of range | Accepted cost of B, larger than A's: measured by the second drill. Sticks between the gaps (decision 2): turn back, nose down |
| Decision 2: **level hold without thrust** | Speed bleeds off, then a stall; the eagle departs when slow | Procedure: nose down first, leave AltitudeHold. Sticks work in AltitudeHold while disarmed. Glide flight before the decision. Residual risk for a pilot who does nothing: worse than today in level flight, better in a bank |
| Decision 2: re-arm in AltitudeHold | Nose comes up to 0° before there is thrust | Procedure; the throttle is at zero for a moment only |
| Decision 2: attitude wrong (boot transient, IMU fault) | Surfaces follow it while disarmed | Same as armed Stabilized, engines off; CH6 Manual or kill. Stale attitude falls back to the sticks, as now |
| Decision 2: elevons move during handling | Pinched finger, startled operator | Kill on or CH6 Manual when handling; a line in OPERATIONS.md |
| Core 1 stall | Attitude control off, as now | `core1_healthy` still gates it, armed or not |
| Flash write | None while armed. A pending autotune save runs on the first disarmed tick, in the air too (F199), and freezes the surfaces for its duration; then events 83/80 and raw sticks until the next sample | Not caused here, but it now lands while the pilot is gliding on the surfaces: fix F199 before step 3 |
| Reboot in the air | Disarmed, stick up: full low-high-low instead of one pull | The boot itself takes longer; same procedure. 0009's open question about reboots also applies |
| Re-arm in the air moves home (F82) | Navigation log only | Unchanged; needed before navigation leaves observation mode |

## Verification

**Host tests** (`elle-control`, both platforms):

- `arming.rs`: for every way to clear (boot, disarm, loss and restore, lock and
  unlock, RPC arm then disarm): stick held at 1400 for 100 updates, then 0: not armed;
  then low-high-low: armed. The shared `gesture()` helper starts from zero; three
  existing tests need that (`up_then_down_arms`, `never_arms_with_thrust_commanded`,
  `locked_arming_refuses_gesture_and_explicit_arm`), no test gets weaker.
- `arming.rs`: `disarm()` on every tick between high and low, as the kill does: not armed.
- `arming.rs`, property: over random stick streams with random clears, the new rule
  never arms earlier after a clear than a copy of today's high-low rule on raw values.
  The change only removes ways to arm.
- New `FlightLaw` test: all 2048 raw values in the three modes: high from 614, arms at
  ≤ 200 only, DShot 0 / 0 on the arming tick; normalized commands never arm.
- `needs_low()`: true at boot with the stick up, after each clear with the stick up,
  false once it has been down; always false with `explicit_arming_only`, armed or not.
- `explicit_arm_check`: no frame; age 200 / 201 ms; kill on; raw 200 / 201.
- `check_failsafe` through the shims: Lost, `arm()`, next check: disarmed, safe
  positions, event 14. Pure RPC: `arm` as the first frame after silence still arms.
- Decision 2: disarmed after a loss and restore, bank held: corrections match the armed
  law's P and D, integrators 0, engines 0; centred while the failsafe lasts; sticks
  when the attitude expires, with events 83 and 80; heading hold inactive.
- Decision 2, AltitudeHold: disarmed, the setpoint follows both sticks over the full
  Stabilized range; armed, 0°/0°.
- Decision 2, exceptions: `explicit_arming_only`, and arming locked, each disarmed in
  Stabilized and AltitudeHold with a tilt: elevons centred, controller off. Disarm
  followed by a step (what `stop` does): centred with `explicit_arming_only`, flying the
  attitude without.
- The golden file, reviewed line by line at steps 3 and 4.

**Bench**, props off, one airframe complete and the arming rows on the other:

| Row | Action | Expected |
|-----|--------|----------|
| 1.4, existing 1–8 | In Manual, then in Stabilized | As written |
| 1.4 new | Boot with the stick at 50 %, lower it | Stays disarmed; FM `LOWTHR`, then `WAIT H` / `NOHOME`; full gesture arms |
| 1.4 new | Disarmed: throttle up, kill on, throttle to zero, kill off | Stays disarmed, no event 10 |
| 1.4 new | Armed at 50 %: kill on, kill off, throttle to zero | Stays disarmed; full gesture arms |
| 1.4 new | Stabilized: gesture, but stop at 10–12 % (raw 201–239, `rc`) | Stays disarmed, engines at 0; arms on reaching the bottom |
| 6.1 new | Armed at 50 %, TX off, stick left there, TX on, throttle to zero | Event 14, 15; stays disarmed; full gesture arms |
| 6.1 new | `rpc-rc`: `arm` with the TX off; with kill on; with the stick at 50 % | 24; 24; 18. Never event 10, engine targets 0 |
| 6.1 new | `rpc-rc`: `arm`, stick at zero, link good | Arms |
| 6.1 new | `rpc-rc`: armed at 50 %, `stop`, throttle to zero | Stays disarmed |
| 6.1 new | Stabilized, disarmed after TX off/on: tilt, then sticks | Elevons correct and follow as in 1.3, engines 0; centred while the TX is off |
| 6.1 new | Same in AltitudeHold, then with the sticks | Follows the sticks while disarmed; once armed, level hold, sticks ignored |
| 6.1 new | `rpc-rc`: armed in Stabilized at 20 %, tilted, `stop`; then kill on | Engines stop, event 12, elevons keep correcting the tilt; kill centres them |
| 6.2, existing | Pure RPC, all rows | Unchanged |
| 6.2 new | Pure RPC: `mode stabilized`, armed, tilted, `stop`; keep tilting. Same with `disarm`, and in AltitudeHold | Elevons centre and stay centred |
| 6.11 new | ESC-config boot, Stabilized, tilted (pure RPC and `rpc-rc`) | Elevons stay centred |
| 6.3 new | `rpc-rc`, disarmed in Stabilized: `savepid`, `level cal clear` | Saved; events 83 / 80 at most once each; elevons back on the attitude at once |

In `rpc-rc` builds a gesture sends no event 10 yet (F219): read `status` there.

**Glide flight (gate for steps 3 and 4; today's firmware, no new code).** Armed in
Stabilized with the throttle at zero, the engines are off and the integrators at zero:
exactly the disarmed state of decision 2. So the flight comes first, and the owner
decides with its numbers. **It has the stall hazard described under *Airspeed*:** at a
safe height, wings level, enter with speed, never from a climb; **lower the nose as the
throttle closes**, never AltitudeHold; at the first wing drop or mushing, nose down and
throttle up. A few glides of about 5 s, each at a steady nose-down stick, per airframe.
A centred-stick glide is not required; if one is tried, last, high, and ended at once
when the sink grows. From the log: sink rate (baro), pitch held, time from throttle up
to thrust. No dropout is provoked in the air, and the aircraft stays armed.

**Relight drill (gate for step 4; today's firmware).** On the simulator or the bench,
props off, with the real transmitter: stick at cruise, a helper calls the dropout, the
pilot does the strokes that would give thrust back. Timed from the RC log (`commands`):

1. One dropout: ten tries with two strokes (A), ten with four (B).
2. Repeated dropouts: the helper calls a second one at a random moment during the
   gesture, which has to start over. Ten tries each. Also note how long the link must
   stay up for each gesture.

Record the medians and the worst cases. Times the sink rate, they are metres. The owner
decides B or C on those numbers.

**First flight after steps 3 and 4.** Before launch, disarmed in Stabilized: elevons
correct a tilt and follow the sticks. No dropout is provoked in the air.

## Rollback

Each step is its own commit. Reverting step 4 restores the high-low rule and leaves
steps 2 and 3 standing. Step 3 can be reverted only together with step 4. Nothing is
stored.

## Until this lands

- After a dropout or a kill in the air in Stabilized or AltitudeHold, once `!FS!` is
  gone, the elevons are centred and the sticks dead. Two ways out:
  - **Throttle to zero.** If the stick was above ~30 % at the loss this re-arms, and
    Stabilized is back **at the same moment**, because the attitude controller runs only
    while armed. It flies whatever the sticks then ask for (AltitudeHold: level). Nose
    down for speed, then throttle up.
  - If it doesn't answer: **centre the sticks, then CH6 to Manual**, then fly. In that
    order: a stick held over for an attitude in Stabilized is a near-full deflection in
    Manual, rolling further into the bank (table in decision 2). Then throttle up past
    30 %, to zero, and up again for the engines.
- After a crash or a landing without engines: **kill switch on before touching the
  throttle**, and leave it on until the battery is out. Pulling the throttle to zero may
  arm, and so may releasing the kill.
- Arm in Manual, with the stick right at the bottom.
- `rpc-rc`: never send `arm` with the transmitter off or the stick up.

## Doc updates

- [ ] `docs/OPERATIONS.md`: sections listed under *Behaviour delta*
- [ ] `STATE_DIAGRAMS.md`: arming diagram, link state notes
- [ ] `TEST_PLAN.md`: conventions (line on arming), 1.4, 6.1, 6.2, 6.3, 6.11; with decision
      2, 1.3 can run disarmed in `rpc-rc` and flight builds
- [ ] `CLAUDE.md`: arming paragraph, controller section, 0007 oracle
- [ ] `tools/elle-rpc-host/README.md`: `arm` refusals with `rpc-rc`
- [ ] `docs/changes/0009-attitude-boot-seed.md`: its Stabilized-while-disarmed remarks
      become true with decision 2; the guard sits on the last step of the gesture
- [ ] `crates/elle-ulog/README.md`: note on `controller` while disarmed
- [ ] `CHANGELOG.md`: operator behaviour (breaking), event codes
