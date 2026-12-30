# 0013: Rev B board support

| | |
|-|-|
| Status | Draft: groundwork built (`board-rev-b`, arming locked); sensors, boot check and first flight wait on the decisions below and on hardware |
| Airframes | both |
| Date | 2026-12-30 |
| Version impact | minor (a new, separate build; rev A builds unchanged) |
| Surfaces | operator behaviour, RPC ICD (additive), flash profile (rev B layout), event codes |

## Motivation

Rev B of the PCB replaces parts the firmware is tied to. Read from the board files:

| | Rev A | Rev B |
|---|---|---|
| MCU | RP2350A + 16 MB flash | **RP2354A, 2 MB flash inside** |
| IMU | One (`ICM-42686-P` as the firmware drives it) | **Two ICM-45686**: U5 (CS GPIO1, INT GPIO5), U6 (CS GPIO6, INT GPIO7), same SPI0, shared clock input on GPIO4 |
| Barometer | BMP390 | **BMP581** at 0x46 |
| GNSS and mag | On the board | **External module** on J10 (GPIO28/29 UART, GPIO8/9 I2C) |
| Extra I2C | – | J7 (Qwiic), same bus |

Everything else the firmware uses keeps its pin. A rev A image must never be flown on rev B:
its settings and log regions lie past the end of a 2 MB chip.

## Decisions for the owner

| # | Decision | Recommendation | Cost of the recommendation |
|---|---|---|---|
| 1 | IMU | **ICM-45686 only with TDK's datasheet and errata in hand; otherwise ICM-42686-P**, which fits the same pads | The 45686 needs a new driver, has no 1 kHz rate (it would run at 800 Hz) and no compatible double-tap. The 42686-P is noisier; stock not checked |
| 2 | Tie GPIO22 to ground as a rev B marker | **Yes** | One pin, a small layout edit. Without it, telling the boards apart relies on unconfirmed flash behaviour |
| 3 | J7 and J10 on their own I2C bus (GPIO18/19) | **Yes** | Two pull-ups and routing. On the shared bus, a shorted cable also stops the barometer |
| 4 | J10 pin order | **5V, TX, RX, SCL, SDA, GND**, the usual autopilot order | Some rerouting. As drawn, a standard GPS cable puts 5 V on GPIO29 and ground on GPIO8 |
| 5 | Pull-ups on both IMU chip selects | **Yes, if there is room** | Two parts. Without them both chips are selected during reset and flashing |
| 6 | External mag on the first flights | **Logged, not fused**, until a ground tumble has measured how it is mounted | Heading drifts |
| 7 | Board mounted as on rev A | **Yes**, so `BOARD_YAW_DEG` carries over | The new mount must follow it |

Before ordering: `Manufacturing/JLCPCB/Elle_JLCPCB_gerbers.zip` is obsolete (no mounting
holes). `Manufacturing/Fabrication/Elle-GERBERS.zip` has them, but was not compared with the
current board file: run a clean DRC and export again.

Also read the marking on the IMU of a flying rev A board. The schematic says ICM-45686, and the
firmware accepts only an ICM-42686-P.

## Behaviour delta

| Situation | Before | After |
|-----------|--------|-------|
| Any build without `board-rev-b` | – | Unchanged |
| `board-rev-b` build, any arm (gesture or RPC) | – | Refused, event 180; also sent at boot |
| `ulog erase` / `ulog info` on `board-rev-b` | – | Refused: nothing to erase / 0 bytes |

## Design

**Built now**, needing neither hardware nor a decision:

- One feature, `board-rev-b`, off by default, independent of the airframe. No board trait and no
  run-time detection of drivers: flash layout and linker limit are fixed when building.
- `elle-config/src/flash_map.rs` holds both layouts, with compile-time checks, and both
  `build.rs` files take the program size from it. Rev B: program 0x000000–0x1EFFFF (1,984 KB;
  images are ~650 KB), settings 0x1F0000–0x1FFFFF, no legacy ULog region.
- `ARMING_ALLOWED` (`elle-config`) is false on rev B. `ArmingState::is_locked` includes it, so
  `unlock` (a cancelled ESC-config switch) cannot open it. Flipping it is its own commit, linking
  the bench results.
- Every IMU timing constant derives from `IMU_UPDATE_FREQUENCY_HZ`.
- `GetBuildInfo` feature bit 5, and `-B` at the end of the platform name (RPC, ULog header).
- `tools/rev-a-identity.sh BASE HEAD` compares the flashed bytes of the rev A images.

The rev B build still has rev A's sensor drivers. With an ICM-45686 fitted it stops at the IMU
identity check, on purpose. **Keep that check**: it is also what stops a released rev A image
on such a board.

**Next, once decisions 1–3 are made:**

1. **IMU.** For the ICM-45686: 800 Hz, chip selects of both parts driven high before the first SPI
   clock, U6 put to sleep, GPIO4 clock left alone. The replay tool must then take the sample
   period from the log. A check that counts samples against the MCU timer (within 3 %) must
   pass before arming: 1.25 ms samples integrated as 1 ms leave every rotation 20 % short. With
   the ICM-42686-P the current driver and rate stay.
2. **BMP581.** Publish only a new conversion. An unstarted chip otherwise reads about −2,190 m.
3. **I2C faults.** Only the failing device drops out, and it is retried, because the module is on
   a cable. Rev A keeps its rule.
4. **Boot check, in every build:** a rev A image on a 2 MB chip stops before it touches the
   flash or an output. This is the one planned change to rev A, and needs its own bench run.

## Interfaces

- **Events:** block 180–189. 180 = arming locked (built). Reserved: 181 wrong board, 182 IMU rate
  out of range, 183 second IMU missing.
- **RPC:** `BUILD_FEATURE_BOARD_REV_B`; `EraseULog` error `ULOG_ERR_NO_REGION`.
- **Flash:** same keys and formats, at a new address on rev B. Settings don't move with a board swap.
- **ULog, CRSF, LED:** none.

## Flight-safety risks

| Risk | Effect | Mitigation |
|------|--------|------------|
| Rev A image on a rev B board | If addresses wrap at 2 MB (**unconfirmed**), saving a setting or erasing the log overwrites the program | IMU identity check stops it on an ICM-45686. With an ICM-42686-P **nothing does** until step 4: choose the marker (decision 2) with that part |
| `board-rev-b` forgotten when building | A rev A image, as above | Same; the build name says which one it is |
| IMU axes differ from rev A | Stabilisation reversed | Arming stays locked until all four tilts pass on each airframe |
| Different IMU noise and filter delay | Gains from rev A not proven | Vibration and gain check before the first Stabilized flight |
| Module cable comes loose | GNSS and mag lost; with the shared bus, the barometer too | Decision 3; F76 (a GNSS fix that stays marked live after UART errors) fixed first |
| IMU lost in flight | As rev A today: reset after ~2.5 s | Proposal 0012 before the first rev B flight |

## Verification

- **Host tests:** `elle-control/tests/board_rev_b.rs` (nothing arms, nothing unlocks, layout
  inside 2 MB); all rev A tests unchanged. CI builds and lints both.
- **Rev A:** `tools/rev-a-identity.sh`, every difference explained. For the groundwork
  (e1ec509 against this change) the images are not byte-identical, and shifted addresses make
  many words differ. Function by function (eagle flight and RPC+RC, dart flight) one changed: the
  flash manager task, 2–6 bytes shorter, whose legacy-log functions now take their range from the
  flash map. No control, arming, IMU or output function changed.
- **Bench, before arming is unlocked**, per airframe: settings survive a power cycle and stay in
  0x1F0000–0x1FFFFF; IMU rate within 3 %; all four tilts and a yaw turn with the right signs;
  barometer against a known height step; J10 and J7 shorted and unplugged while running; ESC and
  servo outputs, props off; 0012's rows.
- **Flight:** Manual first, with vibration logged, then Stabilized.

## Rollback

Don't build with `board-rev-b`. Nothing on rev A depends on it.

## Doc updates

- [x] `docs/OPERATIONS.md` (event 180, rev B wiring warnings)
- [ ] `STATE_DIAGRAMS.md` (when arming is unlocked)
- [ ] `TEST_PLAN.md` (rev B bench rows, with the drivers)
- [x] `CLAUDE.md`
- [ ] `crates/elle-ulog/README.md` (none so far)
- [x] `CHANGELOG.md`
