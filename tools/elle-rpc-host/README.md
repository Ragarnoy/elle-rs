# elle-rpc-host

Host-side CLI for the Elle flight controller. Talks postcard-RPC over RTT through a
debug probe, so the firmware must be built with the `rpc-control` feature. List `gnss`
too — `--no-default-features` drops it, and without it there is no GNSS at all:

```sh
# firmware (ground test mode); elle-eagle works the same
cargo run --release -p elle-dart --no-default-features --features rpc-control,gnss

# host tool — the workspace defaults to thumbv8m, so name the host target
cargo build -p elle-rpc-host --release --target x86_64-unknown-linux-gnu
```

Two modes:

- **`elle`** (no subcommand) — the TUI monitoring dashboard.
- **`elle direct <cmd>`** — one RPC call and exit, for scripting.
  `ping`, `version`, `status`, `attitude`, `throttle`, `elevon`, `arm`, `disarm`, `beep`,
  `stop`, `perf`, `mag`, `gnss`, `engine`, `mag-cal {start|clear|status}`,
  `level-cal {start|clear|status}`, `esc {mode|enter|exit|connect|show|set|backup|restore|melody|run}`
  (see [ESC configuration](#esc-configuration)).

With one debug probe attached the tool uses it. With several it refuses and lists them
(the wrong one could arm or flash the other aircraft): name one with
`--probe VID:PID[:SERIAL]`, in every mode (`elle --probe … direct arm`, or in `args` in
`.mcp.json`), or with `PROBE_RS_PROBE`, which `cargo run` (probe-rs) reads too.

Arming, calibration, autotune and the event codes shown in the Logs panel are explained
in [`docs/OPERATIONS.md`](../../docs/OPERATIONS.md).

## MCP server (`elle mcp`)

An MCP server on stdio that holds the probe, so an agent (Claude Code) can
interrogate and command the flight controller and run most of `TEST_PLAN.md`:
read any query endpoint, sample a source for statistics, wait for a condition
while the operator acts (tilt, switch, TX off), wait for firmware events, set
surfaces, modes, calibrations and ULog. It needs an RPC build
(`rpc-control,gnss` or `rpc-control,rpc-rc,gnss`); the probe has one owner, so
the TUI cannot run at the same time (`disconnect` hands it over).

To use it, copy `mcp.example.json` to `.mcp.json` at the repo root (Claude
Code asks before starting it), then ask for `connect`. Connecting takes up to
~20 s (probe attach, RTT scan, the firmware's first reply); `connect` and the
reattach after `build_and_flash` / `reset_target` retry every stage for 30 s
(`timeout_s` up to 120) and report how long each took (`connect_timing`). When the
board loses power or the probe goes, tools answer `link lost` and `connect` attaches
again. `events` starts each link with a `link attached` note: events queued since boot,
before the link was up, follow it.

The firmware acknowledges a command once it is queued, so commands answer `requested`:
the control loop may still refuse one (events 18, 63, 152, 171, 172, 178), or drop it
without an event. No event: a `beep` while armed or in ESC-config mode, an `autotune`
run that cannot start (not armed, Manual, or one already running; event 90 means it
started), and `set_throttle`, `set_elevons` and `set_mode` on an `rpc-rc` build. Check
those with `read status` / `read controller`.

**Engines are off limits by default.** `arm` and `set_throttle` refuse unless
the server is started with `--dangerously-allow-motors` (add it to `args` in
`.mcp.json` yourself, for a props-off session). Even then:

- `arm` needs `props_off_confirmed: true`, and fails unless the firmware then reports
  armed (the armed timer runs either way);
- throttle is capped (`--max-throttle`, 30 %);
- an armed timer (`--max-armed-s`, 60 s) commands throttle 0 and disarms unless
  `extend_armed` renews it;
- the server pings every 100 ms while armed and disarms before disconnecting or
  exiting (Ctrl-C or the client closing stdin);
- `disarm` and `emergency_stop` always work.

**Builds and flight firmware.** `build_and_flash` builds a profile (`flight`,
`rpc`, `rpc_rc`; the RPC ones always keep `gnss`) plus extras such as
`imu-raw-log`, flashes it through the probe, resets, and reattaches: RPC builds
get the RPC link, the flight build gets its defmt log decoded with the ELF
(`log`, `wait_log`, e.g. wait for `115200 baud` after `reset_target`).
`connect_defmt` attaches to a flight build already running.

`read` covers every query endpoint, including `build` (platform, features, turn
compensation, git describe: which build is flashed), `nav` (home, validity,
bank demand) and `core1` (IMU task load).

**After a session.** `card_logs` lists the ULog files on the mounted SD card,
`copy_logs` copies them into `logs/` (never over a different file of the same
name), `analyse_log` runs the flight-logs skill's `elle_log.py` (`summary`,
`timing`, `esc`, `nav`, `window`, …), and `replay` runs `elle-replay --json` on
an `imu-raw-log` log (or a simulated one) and returns its report. `test_record`
appends a TEST_PLAN result (pass / fail / skip / inconclusive, note, evidence,
and the connected firmware's build info) to `logs/test-runs/<date>.jsonl`;
`test_report` gives the latest outcome per row.

**ESC EEPROM writes are off limits by default too.** The `esc_*` tools read
freely; `esc_set`, `esc_melody` and `esc_restore` refuse unless the server is started with
`--dangerously-allow-esc-write` (add it to `args` in `.mcp.json` yourself), and
`esc_set` and `esc_melody` also need an `esc_backup` of that ESC taken on the current link (forgotten on disconnect, reset or mode switch); ESC writes run one at a time.
`link_status` reports `esc_write_allowed`.

Tools:

| Group | Tools |
|---|---|
| Link | `connect`, `disconnect`, `link_status` |
| Read | `read`, `sample`, `wait_for`, `events`, `wait_event` |
| Firmware | `build_and_flash`, `reset_target`, `connect_defmt`, `log`, `wait_log` |
| Engines (gated) | `arm`, `extend_armed`, `set_throttle`, `disarm`, `emergency_stop` |
| Engine beeps | `beep` (DShot beep 1–5; sound only, ignored while armed) |
| Commands | `set_elevons`, `set_mode`, `set_heading_hold`, `mag_cal`, `level_cal`, `ulog`, `autotune` |
| Logs and results | `card_logs`, `copy_logs`, `analyse_log`, `replay`, `test_record`, `test_report` |
| ESC configuration | `esc_mode`, `esc_connect`, `esc_read`, `esc_backup`, `esc_compare`, `esc_set` (gated), `esc_melody` (gated), `esc_restore` (gated), `esc_run` |

`set_elevons` takes `hold_s` (at most 120 s). While disarmed, a pure RPC build
fails safe to center ~0.3 s after the host goes quiet. The hold pings every 100 ms so
the position stays long enough to judge (the `servo-zeroing` skill). A new
`set_elevons`, `disarm`, `emergency_stop`, `arm` or any link teardown ends the hold.

Tests (`tests/mcp.rs`) run the RPC tools against a fake flight controller on the
real RPC client path; `src/analysis.rs` tests the card copy and the results file.

## ESC configuration

AM32 ESC settings through the FC ([proposal 0002](../../docs/changes/0002-esc-config-over-rpc.md);
operator steps in [OPERATIONS.md](../../docs/OPERATIONS.md#esc-configuration-bench)).
`enter` reboots the FC into ESC-config mode (disarmed, throttle 0; no DShot, arming
locked), `exit` starts the ESCs and reboots normally; both reattach by themselves
and report if the switch did not take. Every other command connects to the ESC's
bootloader first. The engine is `left` (default) or `right` (eagle only).

| TUI | `direct` | MCP | Does |
|-----|----------|-----|------|
| `esc` | `esc mode` | `esc_mode get` | This boot's mode |
| `esc enter` / `esc exit` | `esc enter` / `esc exit` | `esc_mode enter` / `exit` | Switch mode (reboot, reattach) |
| `esc connect [l\|r]` | `esc connect -e l` | `esc_connect` | Bootloader handshake: id, layout, firmware name |
| `esc show [l\|r]` | `esc show -e l` | `esc_read` | Decoded settings (`esc_read`: plus raw hex) |
| `esc set [l\|r] k=v …` | `esc set -e l k=v …` | `esc_set` (gated) | Edit settings bytes 5..48, write, verify, print the changes |
| `esc melody [l\|r] <rtttl\|file\|clear>` | `esc melody -e l <rtttl\|file\|clear>` | `esc_melody` (gated) | Write the startup melody (bytes 48..176 only), verify; AM32 plays it when its app starts (`esc run`) |
| `esc backup [l\|r] [file]` | `esc backup -e l [-o file]` | `esc_backup` | Raw 256 bytes at the EEPROM base (relay CLI format), default `logs/esc/`; never overwrites a file |
| — | — | `esc_compare` | Diff an ESC against a backup |
| `esc restore [l\|r] <file>` | `esc restore -e l <file>` | `esc_restore` (gated) | Settings, melody, CAN from a backup; boot and version bytes kept |
| `esc run [l\|r]` | `esc run -e l` | `esc_run` | Connect, then start the ESC's app (transient: back in the bootloader ~2 s later without DShot) |

In ESC-config mode the TUI header shows `ESC CONFIG`, an ESC panel replaces the
telemetry and RC panels (PgUp / PgDn scroll it), the flight polls stop and a
100 ms ping keeps the link. If the first mode query fails the TUI retries it on the
next few status polls.
ESC operations take up to ~5 s (`ESC_HOST_TIMEOUT_MS`). The logic is in
`src/esc.rs`, on `esc_protocol`'s settings decoding and host policy.

## Link keepalive

In pure RPC mode the firmware treats the host like an RC transmitter: if nothing arrives
for 300 ms it fails safe — disarm, throttle and surfaces zeroed (events 13/14). The TUI
polls continuously, so it holds the link by itself. `direct throttle` (non-zero),
`direct elevon` and `direct arm` keep running after the command, pinging every 100 ms,
until Ctrl-C; they then send throttle 0 and disarm before releasing the probe. Other
`direct` commands exit immediately. `arm` is refused while the commanded throttle is
above zero (event 18).

## Dashboard layout

```
┌ header: version · armed · mode · failsafe · autotune · REC · link · device clock ┐
├ Telemetry ─────────────┬ RC Channels ──────┬ Logs ────────────────────────────────┤
│ attitude, mag, baro,   │ per-channel bars  │ timestamped events, repeats          │
│ GNSS, loop, IMU, RC age│                   │ collapsed as ×N                      │
│ PID / elevon / engine  │                   │                                      │
├ Horizon ───────────────┤                   │                                      │
│ artificial horizon     │                   │                                      │
├ Command ───────────────┴───────────────────┴──────────────────────────────────────┤
│ > input                                                                           │
│ transient status message                                                          │
│ permanent key + command help bar                                                  │
└───────────────────────────────────────────────────────────────────────────────────┘
```

Values are health-coloured where a threshold is meaningful (satellites, HDOP, ESC
temperature, control-loop time against the loop period (5 ms at 200 Hz, read from `elle-config`), RC age against the
firmware's warning/timeout staging). Missing data is dimmed rather than shown at full
brightness, and so are the last values once the link has dropped. The armed state reads
`ARMED ?` until a status has been read, once it is over 3 s old, and without a link.
Engine speed is mechanical RPM for the airframe `GetBuildInfo` names, else eRPM. The
`Elevon mix` pulses are the mixer's, before the trim.

Keys: `Enter` run · `Tab` complete · `↑↓` history · `Esc` clear · `^C`/`^D` quit.
Commands come from the `COMMANDS` table in `src/tui/commands.rs` — adding an entry
there updates tab completion, `help`, and the help bar together.

Poll rates: attitude and controller 10 Hz, RC 20 Hz, mag and engine 5 Hz, baro and
GNSS 1 Hz, status 2 Hz; UI redraw 10 Hz.

## Artificial horizon

`src/tui/horizon.rs` is a plain `Widget` rather than a `Canvas`: canvas cells can only
be set, not filled, and a horizon without a sky/ground fill reads as a stray line on
black. It writes cell backgrounds directly and uses `▀` half-blocks to get half-row
vertical resolution on the fill edge.

**Unverified:** `ROLL_SIGN` assumes the aviation convention — positive roll is
right-wing-down, so the ground swings to the right. The previous canvas version drew
the opposite. Bank the airframe right and check; if the display is mirrored, flip that
one constant. `positive_roll_puts_ground_to_the_right` documents the assumption.

`cargo test -p elle-rpc-host --target x86_64-unknown-linux-gnu --bin elle` covers the
geometry. For a visual check:

```sh
cargo test -p elle-rpc-host --target x86_64-unknown-linux-gnu --bin elle dump \
  -- --nocapture --ignored
```

## Not done yet

Ordered by effort. Everything below is deliberately outstanding, not forgotten.

### Small — an afternoon each

- **Roll scale**: tick arc at 0/±10/±20/±30/±45/±60 above the horizon with a moving
  pointer, so bank angle is readable without reading the digits.
- **Split the Telemetry panel** into titled sub-blocks (Attitude / Sensors / GNSS /
  Control / Engine). It is currently 14 undifferentiated lines.
- **RC channel semantics**: CH1/2/4 are bipolar and want centre-zero bars; CH5-8 are
  switches (heading hold, flight mode, autotune, kill) and want LOW/MID/HIGH pills,
  not 0→2047 gauges.
- **Engine block** with a target-vs-actual RPM bar — the number that matters most now
  that the governor is closed-loop.

### Medium — a day or two

- **PFD chrome** inside the horizon: heading tape across the top, altitude and vario
  tape right, throttle/RPM left.
- **Sparklines.** `AppState::attitude_history` and `pid_history` are already populated
  on every poll and read by nothing. Attitude error, PID corrections, RPM vs target,
  loop time and pack voltage are all worth a trace.
- **Theme module**: replace the scattered `Color::*` literals with semantic roles
  (`ok`/`warn`/`crit`/`muted`/`accent`). `src/tui/ui.rs` has a partial set at the top;
  finishing it makes a palette change one file and light terminals possible.
- **Responsive and tabbed layout** (F1 Flight / F2 Sensors / F3 Tuning / F4 Logs). The
  40/25/35 split and fixed row heights mean a small terminal loses the horizon.
- **Smooth attitude**: interpolate between the 10 Hz samples and redraw at ~30 Hz. The
  horizon is visibly stepped today.

### Large — project-scale

- **Live tuning view**: command a step and plot the RPM/attitude response inline.
- **Mag-cal coverage visualiser**: three projections of sample coverage, replacing
  "rotate for 30 s and hope".
- **ULog replay** through the same dashboard for post-flight review.
- **GPS track plot**.
