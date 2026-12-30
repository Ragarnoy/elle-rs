//! Governor step-response regression tests.
//!
//! These exist because of a latch-up found on the bench: dropping the TUI throttle
//! from 40% to 10% left the engine commanded off permanently (`cmd:0`, `0 RPM`,
//! against a live 1336 RPM target), while 20% -> 10% behaved fine (the dart, with
//! the prop it had then). Three pieces closed a loop:
//!
//!   1. `dshot.rs` sent `MotorStop` whenever the *governor output* was 0 and then
//!      fabricated `erpm = 0, valid = true` for the cache;
//!   2. the spike filter here rejected that fabricated 0 (jump > GOVERNOR_ERPM_MAX_JUMP)
//!      and kept the stale pre-chop `last_measured` forever, since no telemetry is
//!      read while MotorStop is going out;
//!   3. the frozen huge negative error clamped the output back to 0. Repeat forever.
//!
//! Each platform runs against its own measured sweep, and the eagle against each of
//! its two engines: they are up to ~5% apart, and the feedforward table is their
//! average, so on neither one is the feedforward alone exact.
//!
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --test governor_step_response
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --features platform-dart --test governor_step_response

use elle_config::{GOVERNOR_DSHOT_MAX, MAX_ERPM};
use elle_control::governor::RpmGovernor;

/// Motor + prop spin-up/down time constant, seconds.
const TAU: f32 = 0.15;
const DT: f32 = 0.001;
/// Settled means this close to the target, eRPM: a little over the governor's
/// deadband (`GOVERNOR_DEADBAND_ERPM`, 500), inside which it does not correct.
const SETTLED_ERPM: u32 = 700;

/// Steady-state (eRPM, DShot) of one engine, used as the plant model.
type Curve = &'static [(f32, f32)];

/// The 3-blade rpm_range sweep (2026-09-26) that `GOVERNOR_FF_TABLE` was built from.
/// Same points, except the last row keeps the measured value (15,360 RPM × 7)
/// instead of the table's `MAX_ERPM` pin, so full stick is reachable with a small
/// margin.
#[cfg(feature = "platform-dart")]
const ENGINES: [(&str, Curve); 1] = [(
    "single",
    &[
        (2814., 48.),
        (10437., 148.),
        (18984., 248.),
        (26264., 348.),
        (33614., 448.),
        (40831., 548.),
        (47796., 648.),
        (54502., 748.),
        (59920., 848.),
        (66311., 948.),
        (72205., 1048.),
        (77182., 1148.),
        (81704., 1248.),
        (86037., 1348.),
        (90195., 1448.),
        (94066., 1548.),
        (97615., 1648.),
        (101010., 1748.),
        (103901., 1848.),
        (106379., 1948.),
        (107520., 1998.),
    ],
)];

/// The rpm_range sweep (2026-09-26) of each engine, from the per-engine readings in
/// `GOVERNOR_FF_TABLE`'s comments (sweep RPM × 7) and the measured values at its
/// ceiling. The left engine loses RPM above that ceiling, so [`Rig`] checks the
/// governor never goes there.
#[cfg(not(feature = "platform-dart"))]
const ENGINES: [(&str, Curve); 2] = [
    (
        "left",
        &[
            (6370., 48.),
            (19278., 148.),
            (31248., 248.),
            (43120., 348.),
            (53998., 448.),
            (64764., 548.),
            (76153., 648.),
            (87773., 748.),
            (98147., 848.),
            (107569., 948.),
            (115423., 1048.),
            (123599., 1148.),
            (131943., 1248.),
            (139587., 1348.),
            (149723., 1498.),
        ],
    ),
    (
        "right",
        &[
            (6272., 48.),
            (19012., 148.),
            (30877., 248.),
            (42735., 348.),
            (53452., 448.),
            (64344., 548.),
            (75453., 648.),
            (86989., 748.),
            (97244., 848.),
            (106624., 948.),
            (114499., 1048.),
            (122241., 1148.),
            (130326., 1248.),
            (138341., 1348.),
            (142359., 1498.),
        ],
    ),
];

fn erpm_steady_state(curve: Curve, dshot: u16) -> f32 {
    let d = f32::from(dshot);
    if d <= curve[0].1 {
        return curve[0].0 * d / curve[0].1;
    }
    for i in 1..curve.len() {
        if d <= curve[i].1 {
            let (e0, d0) = curve[i - 1];
            let (e1, d1) = curve[i];
            return e0 + (d - d0) * (e1 - e0) / (d1 - d0);
        }
    }
    curve[curve.len() - 1].0
}

/// Stick percentage -> governor target eRPM, mirroring `FlightController::engine_output`
/// scaling in `system.rs` and the `MAX_ERPM` rescale in the platform mains.
fn target_for(stick_pct: f32) -> u32 {
    (stick_pct * 1999.0) as u32 * MAX_ERPM / 1999
}

/// One engine plus the parts of the DShot task that close the loop around the governor.
struct Rig {
    engine: &'static str,
    curve: Curve,
    gov: RpmGovernor,
    erpm: f32,
}

impl Rig {
    fn new((engine, curve): (&'static str, Curve)) -> Self {
        Self {
            engine,
            curve,
            gov: RpmGovernor::new(),
            erpm: 0.0,
        }
    }

    /// Hold a target for `secs`, returning the final commanded DShot value.
    ///
    /// Post-fix `update_engine_unit` behaviour: a zero reading is only reported when a
    /// stop was actually commanded (target == 0). Otherwise the engine keeps spinning
    /// at minimum throttle and real telemetry keeps flowing.
    fn hold(&mut self, target: u32, secs: f32) -> u16 {
        self.run(target, secs, false)
    }

    /// As `hold`, but with `report_zero_on_zero_cmd` reproducing the *old* DShot task:
    /// a governor output of 0 meant MotorStop, no telemetry was read, and `erpm = 0`
    /// was fabricated for the cache while the prop was still spinning. The governor
    /// must survive that on its own — a caller reporting a bogus measurement should
    /// cost a few ticks, not the engine.
    fn run(&mut self, target: u32, secs: f32, report_zero_on_zero_cmd: bool) -> u16 {
        let mut cmd = 0;
        for _ in 0..(secs / DT) as usize {
            let stopped = target == 0 || (report_zero_on_zero_cmd && cmd == 0);
            let reported = if stopped { 0 } else { self.erpm as u32 };
            cmd = self.gov.update(target, reported, true);
            assert!(
                cmd <= GOVERNOR_DSHOT_MAX,
                "{}: output {cmd} past the ceiling",
                self.engine
            );
            self.erpm += (erpm_steady_state(self.curve, cmd) - self.erpm) * DT / TAU;
        }
        cmd
    }

    fn assert_settled(&self, target: u32, tolerance: u32) {
        assert!(
            (self.erpm as u32).abs_diff(target) < tolerance,
            "{} engine did not settle at {target} eRPM: {}",
            self.engine,
            self.erpm
        );
    }
}

/// A large downward step must settle at the new target, not latch the engine off.
/// This is the exact 40% -> 10% case that failed on the bench.
#[test]
fn large_step_down_settles_and_does_not_latch_off() {
    let hi = target_for(0.40);
    let lo = target_for(0.10);
    for engine in ENGINES {
        let mut rig = Rig::new(engine);

        rig.hold(hi, 3.0);
        rig.assert_settled(hi, SETTLED_ERPM);

        let cmd = rig.hold(lo, 5.0);
        assert!(cmd > 0, "engine latched off (cmd 0) with a live target");
        rig.assert_settled(lo, SETTLED_ERPM);
    }
}

/// The small step that worked on the bench — kept so a fix to the large-step case
/// can't regress the case that was already fine.
#[test]
fn small_step_down_settles() {
    let lo = target_for(0.10);
    for engine in ENGINES {
        let mut rig = Rig::new(engine);

        rig.hold(target_for(0.20), 3.0);
        let cmd = rig.hold(lo, 5.0);

        assert!(cmd > 0, "engine latched off (cmd 0) with a live target");
        rig.assert_settled(lo, SETTLED_ERPM);
    }
}

/// Full stick reaches `MAX_ERPM` on every engine (the eagle's slower one has only
/// ~0.2% to spare) without the output passing `GOVERNOR_DSHOT_MAX` (checked in
/// [`Rig::run`] on every tick).
#[test]
fn full_stick_reaches_max_erpm_within_the_ceiling() {
    for engine in ENGINES {
        let mut rig = Rig::new(engine);
        rig.hold(MAX_ERPM, 5.0);
        assert!(
            rig.erpm as u32 + SETTLED_ERPM > MAX_ERPM,
            "{} engine only reaches {} of {MAX_ERPM} eRPM",
            rig.engine,
            rig.erpm
        );
    }
}

/// A commanded stop must still stop the engine.
#[test]
fn zero_target_commands_stop() {
    for engine in ENGINES {
        let mut rig = Rig::new(engine);
        rig.hold(target_for(0.40), 3.0);
        assert_eq!(rig.hold(0, 1.0), 0, "zero target must command 0");
    }
}

/// The spike filter must not be able to latch shut on a stale reading: once a
/// plausible-but-distant value keeps arriving, it has to be adopted. Guards the
/// `MAX_CONSECUTIVE_SPIKE_REJECTS` bound directly, independent of the plant model.
#[test]
fn spike_filter_cannot_latch_on_stale_reading() {
    let target = target_for(0.10);
    let mut gov = RpmGovernor::new();

    // Establish a high `last_measured`, then jump far away from it — more than
    // GOVERNOR_ERPM_MAX_JUMP (20_000) so every reading looks like a spike.
    gov.update(target_for(0.40), 37_000, true);

    let mut cmd = 0;
    for _ in 0..200 {
        cmd = gov.update(target, 0, true);
    }
    assert!(
        cmd > 0,
        "spike filter latched on the stale reading: still commanding {cmd}"
    );
}

/// Defense in depth for the original bench failure: even with a caller that
/// fabricates `erpm = 0` whenever it sees a zero command — the pre-fix DShot task —
/// the governor must claw its way back rather than sitting at 0 forever.
#[test]
fn large_step_down_recovers_even_if_caller_reports_zero() {
    let lo = target_for(0.10);
    for engine in ENGINES {
        let mut rig = Rig::new(engine);

        rig.run(target_for(0.40), 3.0, true);
        let cmd = rig.run(lo, 5.0, true);

        assert!(
            cmd > 0,
            "governor latched off against a caller that reports zero on zero command"
        );
        rig.assert_settled(lo, 2 * SETTLED_ERPM);
    }
}
