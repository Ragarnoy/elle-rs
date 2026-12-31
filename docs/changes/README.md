# Change proposals

A short written proposal comes before a change that could hurt the aircraft or
surprise the pilot. Its purpose: settle what changes and how it gets proven *before*
writing code, and leave a record of why. Once the change is verified, the proposal is
folded into the docs that describe current behaviour and archived.

## When one is required

- Arming, disarming, failsafe or the kill switch
- Flight modes: adding one, or changing what one does
- Anything that newly moves a control surface or an engine: navigation leaving
  observation mode, turning on turn compensation (`AHRS_TURN_COMP`), a new
  autotune behaviour
- Any **breaking** change under [`VERSIONING.md`](../VERSIONING.md#compatibility-surfaces)

Anything else may have one when it helps; most changes don't need it.

## Lifecycle

| Status | Meaning |
|--------|---------|
| `Draft` | Being written; open questions remain |
| `Accepted` | Design and verification agreed; implementation can start |
| `Implemented` | Merged; host tests pass; hardware verification still due |
| `Verified` | The listed TEST_PLAN rows passed on hardware |

On **Verified**:

1. Fold the behaviour delta into [`OPERATIONS.md`](../OPERATIONS.md) and
   [`STATE_DIAGRAMS.md`](../../STATE_DIAGRAMS.md) (and `CLAUDE.md` if the
   architecture changed). Those docs, not the proposal, describe current
   behaviour.
2. Make sure the `CHANGELOG.md` entry exists.
3. Move the file to `docs/archive/changes/`.

A proposal that is dropped gets `Status: Withdrawn` and a line saying why, and is
archived the same way.

## Writing one

Copy [`TEMPLATE.md`](TEMPLATE.md) to `NNNN-short-name.md`. Number in sequence across
this folder and the archive; a number is never reused. Keep it short: a section that
doesn't apply gets "None", not padding.

## Open proposals

| # | Title | Status |
|---|-------|--------|
| [0001](0001-eagle-yaw-damper.md) | Yaw damper on the eagle | Accepted: code inert (gain 0); enabling waits for an eagle flight log (gate 1) |
| [0002](0002-esc-config-over-rpc.md) | AM32 ESC configuration from the TUI and MCP | Implemented (firmware, TUI, direct, MCP): run on the eagle 2026-11-11, both open questions answered; the rest of TEST_PLAN 6.11, the dart and the esc-config-rs bench regression due |
| [0003](0003-board-orientation.md) | Per-airframe board orientation | Implemented: eagle 0.1.2 passed; Part 1.3 on the eagle due |
| [0004](0004-throttle-gain-schedule.md) | Throttle-scheduled attitude gains | Draft: waits on the dart's roll Kp 0.18 flight (gate 1) |
| [0005](0005-dual-imu-cross-check.md) | Dual-IMU cross-check | Draft: hardware (Rev B second ICM-45686) ahead of this firmware proposal |
| [0007](0007-host-flight-law.md) | Host-buildable flight law | Implemented: merged to master; bench 1.1 (as round-A B4), 1.3, 1.4 passed 2026-11-14 on `round-a`; 1.2 and the `loop_stages` compare due |
| [0009](0009-attitude-boot-seed.md) | Seed the attitude at boot; refuse arming until settled | Draft: replay passed (19° → 0.7° on LOG_0119); reboot-in-air behaviour to decide |
| [0010](0010-mag-axis-alignment.md) | Magnetometer axis alignment | Draft, but **merged and active in every eagle build from master**: bench 0.1.5 a passed, tilted dip confirms the alignment; b (settled headings) and c (tilted rests, missed its criteria) to redo, and no Stabilized flight on the eagle until its gate passes (TEST_PLAN Part 0); dart after its magnet is removed |
| [0011](0011-arming-gesture.md) | One arming rule, and the sticks after a failsafe | Draft, accepted step by step: the F202/F242 fixes can go first; surfaces while disarmed wait on a glide flight, the low-high-low gesture on that and a timed relight drill |
| [0012](0012-imu-loss.md) | Keep flying on the sticks when the IMU or Core 1 is lost | Draft: six steps, the last optional, no code; brown-out, reboot-in-air and the 100 ms resume limit to decide |
| [0013](0013-board-rev-b.md) | Rev B board support | Draft: `board-rev-b` build exists with arming locked; its drivers are checked against the datasheets, not run on hardware; six hardware decisions open. **Its boot check is in every rev A build**: TEST_PLAN Part 10 before flying one |

## Archived

| # | Title | Status |
|---|-------|--------|
| [0008](../archive/changes/0008-disarm-stop-before-beep.md) | Stop the engines before the disarm beep | Verified 2026-11-14 |
