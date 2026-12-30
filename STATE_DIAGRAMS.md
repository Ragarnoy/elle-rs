# State Diagrams

The state machines behind [`docs/OPERATIONS.md`](docs/OPERATIONS.md). Arming, flight
mode, autotune, link state and ULog are **independent** machines: arming does not depend
on the mode switch, and the mode can change while disarmed.

Code: arming `crates/elle-control/src/arming.rs`; link state
`FlightController::check_failsafe` (`crates/elle-system/src/system.rs`); mode, heading
hold, autotune and ULog in `crates/elle-app/src/flight.rs` (flight mode) and `rpc.rs`
(RPC mode).

## Arming (flight mode and `rpc-rc`)

```mermaid
stateDiagram-v2
    state "Disarmed" as D
    state "Disarmed, throttle seen high" as H
    state "Armed" as A
    state "Killed (CH8 high)" as K

    [*] --> D: Power on
    D --> H: throttle ≥ ARM_THROTTLE_HIGH_RAW (~30 %)
    H --> A: throttle back to zero thrust\n(event 10, single beep)
    A --> D: RC failsafe (event 14)\ngesture cleared
    A --> K: CH8 high (event 16)\nengines stop at once, double beep after spin-down
    H --> K: CH8 high
    D --> K: CH8 high
    K --> D: CH8 low (event 17)\nif the kill disarmed it, or came from Disarmed
    K --> H: CH8 low, if the kill came from throttle seen high
    H --> D: RC failsafe
```

- Booting with the stick low does not arm: the "high" half must be seen first.
- "Seen high" is the stick's position, not a movement: a stick still up after a disarm,
  a restored link or a kill release goes straight to it, and lowering the stick arms.
- The thresholds shown are Manual's; Stabilized and AltitudeHold use looser ones. Both
  are in [Known hazards](docs/OPERATIONS.md#known-hazards).
- A kill disarms an armed aircraft. While killed, every tick centres the elevons, sends
  zero to the engines and skips the controller; a gesture half done before the kill is
  kept.
- The gesture cannot progress while the failsafe is active.
- Pure RPC mode has no gesture: `arm` / `disarm` / `stop` over RPC, and `arm` is refused
  while the commanded throttle is above zero (event 18).
- In an ESC-config boot (below) arming is locked for the whole boot: the gesture and
  RPC `arm` never leave Disarmed (event 172). The same lock holds from an accepted
  mode switch to its reboot; a switch cancelled because the ULog file stayed open
  (171) releases it.

## Boot mode (RPC builds)

```mermaid
stateDiagram-v2
    state "Normal boot (DShot)" as N
    state "ESC-config boot (one-wire UART, arming locked)" as E

    [*] --> N: power on, probe reset,\nwatchdog timeout
    N --> E: elle/esc/mode/enter, disarmed, eRPM targets 0\n(event 170, reboot)
    N --> N: same, armed or engine commanded, or the ULog file\nstill open 2 s later (event 171, no reboot)
    E --> N: elle/esc/mode/exit (Run sent to the ESCs, reboot)\nor any other reset
```

- The only way in is a reboot the firmware forces itself, with the watchdog scratch
  flag set (`elle_control::boot_mode::decide`); the flag is cleared as the next boot
  reads it. Flight builds have no ESC-config mode.
- Code: `elle-hardware/src/boot_mode.rs`, `watchdog::reboot_into`, the
  `SwitchBootMode` command in `crates/elle-app/src/rpc.rs`.

## Link state and failsafe

```mermaid
stateDiagram-v2
    direction LR
    state "Link OK" as OK
    state "Warning" as W
    state "Lost (failsafe)" as L

    [*] --> OK
    OK --> W: no frame > 200 ms (event 13)
    W --> L: no frame > 300 ms (event 14)
    W --> OK: frame received
    L --> OK: frame received (event 15)\nstill disarmed
```

- **Lost:** disarm, zero thrust, PID reset, elevons centred, LED rapid-flash orange.
  Warning while armed: LED fast-blink orange.
- The link is the CRSF receiver in flight mode and with `rpc-rc`. In pure RPC mode it is
  the **host**: age since the last RPC frame (`HOST_LAST_RX_MS`); losing it also zeroes the
  commanded throttle and surfaces so they don't return on reconnect.

## Flight mode and heading hold

```mermaid
stateDiagram-v2
    state "Manual" as M
    state "Stabilized" as S
    state "Stabilized + heading hold" as HH
    state "AltitudeHold (level hold)" as AH

    [*] --> M
    M --> S: CH6 mid
    M --> AH: CH6 high
    S --> M: CH6 low
    S --> AH: CH6 high
    AH --> M: CH6 low
    AH --> S: CH6 mid
    S --> HH: CH5 on for 0.5 s\ncaptures current yaw (event 130)
    HH --> S: CH5 off (event 131)
    HH --> M: CH6 low (event 131)
    HH --> AH: CH6 high (event 131)
```

- The mode follows CH6 armed or not. In RPC mode it comes from `mode` commands and
  heading hold from `SetHeadingHold` (explicit target, event 132).
- With `rpc-rc` the mode follows CH6 but CH5 is not read: heading hold still comes from
  `SetHeadingHold`, and Manual only suspends it (it resumes in Stabilized).
- Manual: PID off. Stabilized: sticks set attitude (pitch ±25° dart / ±15° eagle, ±45° roll). AltitudeHold:
  0°/0° setpoint, throttle manual.
- Heading hold replaces the roll stick with a heading controller (bank ≤ 25°).

## Autotune

```mermaid
stateDiagram-v2
    state "Idle" as I
    state "Relay test" as R
    state "Gains applied, save pending" as P

    [*] --> I
    I --> R: CH7 off → pitch/roll\n(armed, Stabilized or AltitudeHold;\npitch locked after a pitch success)
    R --> I: CH7 off or other axis (event 92)\ngains restored
    R --> I: timeout / attitude > 20° /\nkill, disarm, failsafe, Manual /\nattitude lost (event 93)\ngains restored
    R --> I: result fails validation (event 94)\ngains restored, nothing saved
    R --> P: complete (event 91)\nnew gains active
    P --> I: next disarm → flash save (event 100)\n(dart: never saved)
```

- RPC mode uses `autotune pitch|roll|abort` instead of CH7; there is no pitch lock.
- The relay swings the setpoint ±5° (default) and needs 2 discarded + 6 measured cycles.
- The run aborts as soon as it stops owning the aircraft (kill, disarm, failsafe, Manual,
  Core 1 unhealthy, no attitude), so no pilot or ground motion is measured as the test
  response. Returning to Stabilized does not resume it.
- The ±20° envelope applies to both axes from the start of settling.
- Flash is never written while armed, hence the pending state.

## Calibrations

```mermaid
stateDiagram-v2
    state "Idle" as I
    state "Mag cal: collecting 300 samples" as MC
    state "Level cal: settle 0.5 s, average 2 s" as LC

    [*] --> I
    I --> MC: double-tap with CH7 off,\nor `mag cal start` (event 110)
    I --> LC: double-tap with CH7 pitch/roll,\nor `level cal start` (event 150)
    MC --> I: done → saved (111, 113)\nor rejected (112)
    LC --> I: done → saved (151, 154)\nor moving / tilted (152, 153)
```

The double-tap needs: kill switch on, disarmed, throttle low, gyro quiet. Both are
refused while armed and only complete while disarmed.

## ULog

```mermaid
stateDiagram-v2
    direction LR
    state "Idle" as I
    state "Recording LOG_NNNN.ulg" as R

    [*] --> I: Power on
    I --> R: flight mode: SD ready (auto, event 81)\nRPC mode: `ulog start` (event 30)
    R --> I: RPC mode: `ulog stop` (event 33)
    R --> [*]: power off
```

Flight mode records until power-off. Each boot writes a new file; existing files are
never overwritten.

## LED

The full table is in [`docs/OPERATIONS.md`](docs/OPERATIONS.md#led). The disarmed colour
tells you whether the gyro bias was measured at boot: solid green (RPC: solid purple)
when it was, pulsing when not.
