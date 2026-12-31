# 0013: Rev B board support

| | |
|-|-|
| Status | Draft: groundwork, the ICM-45686 and BMP581 drivers and I2C fault handling built (`board-rev-b`, arming locked), and the boot check in every build; none of it run on hardware. First flight waits on the decisions below |
| Airframes | both |
| Date | 2026-12-30 |
| Version impact | minor (a new, separate build; rev A builds gain the boot check and nothing else) |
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
| 1 | IMU | **Decided 2026-12-30: ICM-45686.** The recommendation was to take it only with TDK's datasheet and errata in hand, otherwise the ICM-42686-P; the datasheet has since been checked, the errata can't be had, see [What the driver rests on](#what-the-driver-rests-on) | The 45686 needs a new driver, has no 1 kHz rate (it would run at 800 Hz) and no compatible double-tap. The 42686-P is noisier; stock not checked |
| 2 | Tie GPIO22 to ground as a rev B marker | **Yes**, still: the boot check protects the program, but only a marker says which board this is. The firmware doesn't read it yet | One pin, a small layout edit |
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
| Rev A build on a rev A board | – | Unchanged, apart from the check's few reads at boot |
| Rev A build on a board whose flash repeats below 16 MB (rev B) | Boots as far as the IMU's identity check | Stops before the flash manager and every output, LED rapid-flashing red |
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

**The IMU, built:**

- `drivers/icm45686`: 800 samples/s (the chip has no 1 kHz), each the mean of four at 3.2 kHz,
  ±4000 °/s and ±32 g as on rev A, scaled so a raw log decodes with rev A's constants. Every
  setting is read back at boot.
- Both chip selects go high before the first SPI clock and stay driven. U6 is reset and left
  with its sensors off; if it doesn't answer, event 183 and the boot goes on. GPIO4 is left alone.
- At boot, half a second of samples is counted against the MCU timer. More than 3 % off, or no
  samples: event 182 and the boot stops, because 1.25 ms samples integrated as 1 ms leave every
  rotation 20 % short.
- INT1 is the FIFO threshold, at the four frames of one sample.
- The chip's anti-alias filters are switched on; they are off after a reset.
- An invalid gyro sample is replaced by the smoothed rate from before for at most 50 ms; after
  that there is no attitude until the first valid one (event 42). An invalid accel is left out of the attitude; after 1 s of
  them event 42 says so, and none valid at boot stops it (event 40).
- No double-tap calibration: the driver doesn't use the chip's own gesture detection.
- **Keep the identity check** at boot, in every build: it is also what stops a rev A image
  released before the boot check on a rev B board.

### What the driver rests on

TDK's datasheet, **DS-000577 rev 1.0**, read register by register on 2026-12-30, and its user
guide for this chip, **AN-000478 rev 1.0**, which agrees with the driver on everything it covers
(FIFO set-up order, both sensors in low-noise mode, the filter setting). The guide's own FIFO
example uses stream mode; see the errata below for why the driver must not.

Confirmed: every register and bit used, little-endian data and FIFO count, the 16-byte frame and
its header, both scales, the temperature scale, a FIFO count and threshold in frames (section 6 says
bytes, but PX4 measured the right rate that way), SPI mode 0 (our 8 MHz against 24), INT1 on pin 4,
status cleared by reading, FIFO order and depth, the indirect-access timing, start-up times.

**Axes.** The drawing (figures 4 and 14) puts +X to the right and +Y up with pin 1 at the top left.
Rev A's footprint is this part's, so the drawing gives X and Y directions on that board; the
ICM-42686-P that flies there was measured against the magnetometer
([0010](0010-mag-axis-alignment.md)) and has the same ones. Rev B places U5 and U6 at the same
rotation as rev A's U5. The four-tilt gate stays.

The datasheet changed three things:

- **INT1 setup.** Its polarity and mode only change while every INT1 source is off, and reset-done
  is on after a reset. The driver as first written changed them with it on: the read-back would
  have stopped the boot.
- **Sensors on last.** Most settings, the anti-alias filters among them, must not change while a
  sensor is on, and a read-back doesn't show whether they took effect. They are now written first.
- **3.2 kHz, four frames averaged per sample.** At a bare 800 Hz the eagle's engines (up to
  789 Hz, 47,366 rpm) fold to 11 Hz, inside the control band, and the dart's blade pass (765 Hz) to
  35 Hz. The chip's anti-alias filter has fixed coefficients whatever the rate, and its cut-off
  isn't given, so it can't be relied on for this. The mean of four has nulls at 800, 1600 and
  2400 Hz: at least 27 dB on whatever would fold to below 30 Hz from there, for 0.5 ms of delay.
  Rev A at 1 kHz folds 789 Hz to 211 Hz, outside the band.

**The errata (AN-000364)** are named in the datasheet and in TDK's own driver, but TDK
doesn't offer them for download. PX4 and ArduPilot developers quote them by section, up to 2.5, so
there are probably at least two more than the three known from their work:

| Erratum | Cited by | Here |
|---|---|---|
| In **stream** mode, reading the last frame in the FIFO corrupts the frames after it, until a flush | Zephyr; iNav, which chose stop-on-full because of it | Not affected, as far as anyone reports: stop-on-full, as in PX4 and ArduPilot, which also empty the FIFO. Never switch to stream mode |
| 2.2: the first read of the FIFO count can be stale | PX4 | Read twice, the second one is used |
| 2.5: an external clock with 6.4 kHz output can corrupt samples | ArduPilot | Not affected: internal clock, 3.2 kHz |

The driver doesn't wait for the rest, but the bench gates matter more.

ArduPilot also reports samples **marked invalid on every axis for 15 to 30 ms, often as a motor
starts or stops** (its PR 35372; cause not given). The driver leaves such frames
out and reports event 184. Without any gyro, the smoothed rate from before stands in for up to 50 ms.
In a simulated 30 ms run that costs nothing at rest and about 2° in the middle of a hard roll (300 °/s). Starting
and stopping the engines is the test for it.

Still open:

| Item | Known from | If it is wrong |
|---|---|---|
| Other errata | Not published | Unknown |
| Cut-off and delay of the chip's own filter | Not in the datasheet or AN-000478. ArduPilot, from the family guide (AN-000365): 0.96 ms through the gyro path at 3.2 kHz, 0.33 ms with the filter off. With the averaging, about 1.4 ms | More delay than the gains expect; vibration within 30 Hz of 3.2 kHz gets through |
| Interpolator left on with that filter | PX4's and ArduPilot's setting; Zephyr leaves it off, as both TDK documents describe it for an external clock or I3C sync only | A little more delay |
| −32768 marks an invalid axis | Linux, PX4 and ArduPilot; not in the datasheet | Invalid readings would be used as real ones |

Left at their reset values, though another driver sets them: the second (AUX1) interface and the I3C
clock control, both off; the SPI edges, the fastest of the chip's settings (0.5 ns typical). If the
bench shows SPI errors, slow the edges (`DRIVE_CONFIG0`) first.

The chip's own oscillator may be 2.25 % off (±1.25 %, and ±1 % over temperature), and the attitude
integrates a fixed step, so a full turn can be up to 8° out before the accel and mag correct it. The
rate checks (boot and `elle-replay`) allow 3 %. A clock from GPIO4 would remove
the error, and could sample both IMUs at the same instant for 0005. AN-000478 section 7 gives the
set-up: 32.000 kHz keeps the nominal rates, pin 9 switched to CLKIN, `ACCEL_LP_CLK_SEL` before
`RTC_MODE`, the interpolator on. Not planned before the first bench runs.

For the board, from the datasheet: it asks for 0.1 µF at VDDIO (pin 5), and rev B has 10 nF
there (C29, C32), with the nearest 0.1 µF 3 mm away. The chip has weak pull-ups on its chip select, of
no stated value, against the RP2350's pull-down at reset: decision 5 stands. It also has pull-ups on
pins 7 and 11, which the board ties to ground, and wants them switched off or the pins left open;
the driver leaves them on, which costs a little current.

**The barometer, built:** `drivers/bmp581`, from Bosch's datasheet (BST-BMP581-DS004-13, rev 1.13).

- 50 Hz and the same pressure filter as the BMP390 on rev A (coefficient 3, 2.3 Hz), so climb rate
  and navigation see the same dynamics. ×16 oversampling instead of ×8: 0.21 Pa of noise, about 2 cm.
- Every setting is read back, and the boot waits for a first plausible conversion.
- Only new conversions are published, and only if the pressure is within the chip's 300 to 1250 hPa. A
  chip that never converted reads 1305.6 hPa, about −2,190 m.
- Each one is read twice and dropped if the two differ: I2C has no checksum, and ArduPilot reads this chip
  twice after reports of corrupted data. One flipped bit could otherwise show a 1,300 m jump. It costs about
  one reading in a hundred.
- A chip that reset itself (a supply dip), or gives nothing new for half a second, counts as lost
  (below).

Four things in the datasheet that are easy to get wrong: the chip never acknowledges its reset
command; its data registers hold the unfiltered pressure unless told otherwise; the data-ready flag
stays 0 unless its interrupt is enabled, even with the pin unused; and the text gives both filter
fields the same position, where the register map does not.

For the board: address, chip select and both 100 nF capacitors are as Bosch asks. A ground via and its
track sit under the middle of the chip (IC2), and Bosch recommends neither vias, traces nor solder mask there
(section 8.2), because contact with the chip can disturb the reading. Move them out if the layout is
opened again.

**I2C faults, built.** The mag is on the GNSS module's cable. On rev A one error takes the mag and the
barometer off until the next boot (event 48); that stays. On rev B each drops out alone and is started again:

| | Lost when | Tried again | Events |
|---|---|---|---|
| Barometer | I2C error, reset itself, nothing new for 0.5 s | Every 2 s, armed or not | 185, 186 |
| Mag | I2C error, same reading for 2 s (it has reset itself) | Every 2 s, **only while disarmed** | 187, 188 |

- **Decided by the owner:** a mag lost in flight stays off until disarm. The heading drifts without it,
  and heading hold would turn the aircraft along when it came back. The attitude goes on without a mag.
- One failed read is enough to lose the mag for the rest of a flight. The logs will show how often that happens; if it
  does, allow a few failures in a row, too short for the heading to drift.
- When it comes back, the heading is set to it at once (`align_heading`), after three readings to pass over a
  spike. Left to settle, a 90° error would take half a minute and pull pitch and roll off by up to 15° meanwhile.
  If the aircraft is armed before the third reading, the mag stays off.
- A sensor missing at boot is treated the same way, so a module plugged in late is found. A mag that
  *fails its self-test* (event 49) stays off for the boot, as on rev A.
- **To fix before rev B may arm:** heading hold is not tied to arming (audit F18, both boards). It can keep a target
  through a failsafe and the next arming; one captured on a drifted heading is wrong once the mag is back, and
  the aircraft would bank to it. Until then the rule in OPERATIONS.md holds: don't use heading hold.
- The boot itself still settles slowly, as on rev A (proposal [0009](0009-attitude-boot-seed.md)).
- A start attempt holds up the other sensor for up to 0.2 s. The attitude runs on.
- embassy-rp leaves flags behind after a refused or cancelled transfer that break the next one, which
  would have taken the other sensor down too. `imu/clean_i2c.rs` clears them.
- If the implausible-field gate (`MAG_GATE_ENFORCED`, off) is ever turned on, it needs the same rule: today it
  would let the mag back in flight.

**The boot check, built, in every build** (approved by the owner; the one change to rev A). Right after
the reset reason is read, before the flash manager and any output, `main()` compares the program's first
64 words with what stands at 2, 4 and 8 MB, where a rev A image keeps its settings and logs. If the
program shows up there, writing there would overwrite it, and the boot stops: LED rapid-flashing red,
nothing else started, the watchdog not running, so no reset loop.

- **It looks for the danger itself, not for a part number.** The question left open, whether addresses wrap
  at 2 MB, no longer matters for the program:

  | A 2 MB chip, read past its end | Then |
  |---|---|
  | Wraps | The check stops the boot |
  | Faults | The processor halts there: no output, LED dark |
  | Reads as something else | The boot goes on, but a save there can't reach the program. The IMU's identity check stops it on an ICM-45686 |

- **Reading the chip's ID was rejected.** It is the usual way, but it takes the flash out of
  execute-in-place on every boot of a flying aircraft, and embassy-rp offers it on the RP2040 only. The
  check only does ordinary memory-mapped reads, as the processor does to run the program.
- **New for a rev A flight build:** reading 4 and 8 MB at boot (RPC builds count the old logs there, through
  the flash controller's streaming port). If that faulted it would do so on every boot, so the first
  bench power-up would show it. The 8 MB read is also what lets TEST_PLAN Part 10 test the stop
  without touching the settings.
- **A false stop** needs all 256 bytes of the vector table at one of those addresses. Settings, logs or
  erased flash can't look like that; a second copy of the firmware flashed there would.
- **Not covered:** a rev B board whose flash doesn't wrap *and* that carries an ICM-42686-P. Nobody plans one;
  the marker of decision 2 would.
- A rev B image uses nothing past 2 MB, so it has nothing to compare. On a rev A board its IMU check stops it.

**Next:** the family user guide (AN-000365) for the filter's cut-off and delay. Not blocking.

## Interfaces

- **Events:** block 180–189. 180 = arming locked (built). 182 = IMU rate
  wrong, 183 = second IMU missing, 184 = IMU samples marked invalid, 185–188 = barometer and mag lost and back (built). Reserved: 181, wrong board: the boot check stops
  before anything that could send it.
- **RPC:** `BUILD_FEATURE_BOARD_REV_B`; `EraseULog` error `ULOG_ERR_NO_REGION`.
- **Flash:** same keys and formats, at a new address on rev B. Settings don't move with a board swap.
- **ULog:** the IMU error counter also counts samples marked invalid. **LED:** rapid flash red, wrong board. **CRSF:** none.

## Flight-safety risks

| Risk | Effect | Mitigation |
|------|--------|------------|
| Rev A image on a rev B board | If addresses wrap at 2 MB (**unconfirmed**), saving a setting or erasing the log overwrites the program | The boot check stops it if they do. Images from before it: the IMU identity check, on an ICM-45686 only |
| The boot check stops a working rev A board | No flight, or no restart after a reset in the air | Needs the program's 256 first bytes in the settings or log region; host tests down to one differing bit; TEST_PLAN Part 10 on each airframe before it flies |
| `board-rev-b` forgotten when building | A rev A image, as above | Same; the build name says which one it is |
| IMU axes differ from rev A | Stabilisation reversed | Arming stays locked until all four tilts pass on each airframe |
| Different IMU noise and filter delay | Gains from rev A not proven | Vibration and gain check before the first Stabilized flight |
| Module cable comes loose | GNSS and mag lost; with the shared bus, the barometer too | Decision 3; F76 (a GNSS fix that stays marked live after UART errors) fixed first |
| IMU lost in flight | As rev A today: reset after ~2.5 s | Proposal 0012 before the first rev B flight |

## Verification

- **Host tests:** `elle-control/tests/board_rev_b.rs` (nothing arms, nothing unlocks, layout
  inside 2 MB); the attitude, raw-log and rate-check tests at 800 Hz; `drivers/icm45686` against a
  simulated chip built from the datasheet, which proves the driver follows it, not the silicon. CI builds
  and lints both boards.
- **Rev A:** `tools/rev-a-identity.sh`, every difference explained. For the groundwork
  (e1ec509 against this change) the images are not byte-identical, and shifted addresses make
  many words differ. Function by function (eagle flight and RPC+RC, dart flight) one changed: the
  flash manager task, 2–6 bytes shorter, whose legacy-log functions now take their range from the
  flash map. No control, arming, IMU or output function changed. For the IMU driver (0eb9eef
  against 4381625) all six images are **byte-identical**. The
  boot check changes all six on purpose (4c4a171 against 9ebebbf): about 4 KB more program, mostly a second copy
  of the LED start-up code, and no more than 8 bytes of RAM. `main` and the LED task are the only functions whose source changed.
  The compiler also gave some others different registers and static addresses, but every
  floating-point sequence, so the control law and the attitude, is the same in all six.
- **Boot check:** `elle-control/tests/board_check.rs` against simulated chips of 1 to 16 MB; on hardware,
  TEST_PLAN Part 10 on each airframe before it flies such a build.
- **Bench, before arming is unlocked**, per airframe: settings survive a power cycle and stay in
  0x1F0000–0x1FFFFF; IMU rate within 3 %; all four tilts and a yaw turn with the right signs;
  barometer against a known height step; J10 and J7 shorted and unplugged while running; ESC and
  servo outputs, props off;
  0012's rows.
- **First engine runs, once arming is unlocked,** props off, before any flight: TEST_PLAN Part 9,
  rows 13 to 15.
- **Flight:** Manual first, with vibration logged, then Stabilized.

## Rollback

Rev B: don't build with `board-rev-b`; nothing on rev A depends on it. The boot check is in every build and
has no switch: revert its commit ("stop at boot when the flash chip is too small for the build") or flash an
earlier image. It writes nothing, so nothing is left behind.

## Doc updates

- [x] `docs/OPERATIONS.md` (event 180, rev B wiring warnings)
- [ ] `STATE_DIAGRAMS.md` (when arming is unlocked)
- [x] `TEST_PLAN.md` (Part 9: IMU rows; barometer rows with its driver; Part 10: boot check)
- [x] `CLAUDE.md`
- [ ] `crates/elle-ulog/README.md` (none so far)
- [x] `CHANGELOG.md`
