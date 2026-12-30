//! Which way the controls move, through the whole `FlightLaw`, against the bench
//! results in TEST_PLAN 1.1–1.3, and the safety limits as literal values.
//!
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --test control_directions
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --features platform-dart --test control_directions
//!
//! Channels, directions and limits are written out here instead of taken from
//! `elle-config`: a flipped constant must fail, not move both sides. A deliberate
//! change to one of them needs an edit here and, for a direction, TEST_PLAN Part 1.
//!
//! Elevon pulses are the mixer's (before trim and the right servo's inversion in
//! `elle_hardware::pwm`): on both sides a larger pulse raises the elevon.

use elle_config::{
    CONTROL_LOOP_DT, CONTROL_LOOP_PERIOD_MS, HEADING_HOLD_MAX_ROLL_DEG,
    HEADING_HOLD_MAX_ROLL_RATE_DEG_S, KILL_SWITCH_CH, KILL_SWITCH_THRESHOLD, RC_TIMEOUT_MS,
    RC_WARNING_MS, STABILIZED_MAX_PITCH_DEG, STABILIZED_MAX_ROLL_DEG,
};
use elle_control::commands::{PilotCommands, RawCommands};
use elle_control::flight_law::{
    Attitude, ControlMode, ElevonCommand, FlightLaw, LawInputs, LawOutputs,
};
use elle_control::heading::HeadingController;
use embassy_time::Instant;

// RC channels (OPERATIONS "RC channel map"), 0-indexed.
const ROLL: usize = 0;
const PITCH: usize = 1;
const THROTTLE: usize = 2;
const YAW: usize = 3;
const MODE: usize = 5;

const CENTER: u16 = 1024;
const HALF: u16 = 512;

// The mode switch's three positions (CH6).
const MANUAL: u16 = 306;
const STABILIZED: u16 = 1000;
const ALTITUDE_HOLD: u16 = 1694;

/// Long enough for the setpoint filter and its slew limit to settle.
const SETTLE_TICKS: u32 = 400;

/// Sticks centred, half throttle.
fn sticks(mode: u16) -> [u16; 16] {
    let mut ch = [0; 16];
    ch[ROLL] = CENTER;
    ch[PITCH] = CENTER;
    ch[THROTTLE] = CENTER;
    ch[YAW] = CENTER;
    ch[MODE] = mode;
    ch
}

fn with(mut channels: [u16; 16], channel: usize, value: u16) -> [u16; 16] {
    channels[channel] = value;
    channels
}

/// The flight law on a clock of its own, with a new attitude sample every tick.
struct Rig {
    law: FlightLaw,
    tick: u64,
}

impl Rig {
    fn disarmed() -> Self {
        Self {
            law: FlightLaw::new(),
            tick: 0,
        }
    }

    fn armed() -> Self {
        let mut rig = Self::disarmed();
        assert!(rig.law.arm());
        rig
    }

    fn step(&mut self, channels: [u16; 16], attitude: Attitude) -> LawOutputs {
        self.tick += 1;
        let now = Instant::from_millis(self.tick * CONTROL_LOOP_PERIOD_MS);
        self.law.step(
            &LawInputs {
                now,
                commands: &PilotCommands::Raw(RawCommands {
                    channels,
                    timestamp: now,
                }),
                attitude: Some(&Attitude {
                    timestamp: now,
                    ..attitude
                }),
                core1_healthy: true,
            },
            CONTROL_LOOP_DT,
        )
    }
}

/// Outputs of a fresh armed law after one tick (disturbances: no integral yet).
fn once(channels: [u16; 16], attitude: Attitude) -> LawOutputs {
    Rig::armed().step(channels, attitude)
}

/// Outputs of a fresh armed law once the setpoint has settled, held level.
fn settled(channels: [u16; 16]) -> LawOutputs {
    let mut rig = Rig::armed();
    for _ in 1..SETTLE_TICKS {
        rig.step(channels, Attitude::zero());
    }
    rig.step(channels, Attitude::zero())
}

/// How far each elevon is above (+) or below (-) its centred-stick position, µs.
fn elevons(out: &LawOutputs) -> (i32, i32) {
    let ElevonCommand::Trimmed { left_us, right_us } = out.elevons else {
        panic!("expected a mixed elevon command, got {:?}", out.elevons);
    };
    // The mixer's integer tables put centred sticks at 1499.
    (left_us as i32 - 1499, right_us as i32 - 1499)
}

fn engines(out: &LawOutputs) -> (u16, u16) {
    (
        out.snapshot.engine_left_dshot,
        out.snapshot.engine_right_dshot,
    )
}

/// Expected motion of (left, right): 1 up, -1 down.
fn assert_elevons_move(out: &LawOutputs, expected: (i32, i32), what: &str) {
    let (left, right) = elevons(out);
    assert!(
        left * expected.0 > 10 && right * expected.1 > 10,
        "{what}: left {left:+} us, right {right:+} us, expected directions {expected:?}"
    );
}

/// TEST_PLAN 1.1, in Manual and in Stabilized (aircraft level).
#[test]
fn pitch_and_roll_sticks_move_the_elevons_the_right_way() {
    for (mode, name) in [(MANUAL, "Manual"), (STABILIZED, "Stabilized")] {
        assert_eq!(elevons(&settled(sticks(mode))), (0, 0), "{name}, centred");
        for (channel, value, expected, stick) in [
            (PITCH, CENTER + HALF, (-1, -1), "pitch forward"),
            (PITCH, CENTER - HALF, (1, 1), "pitch back"),
            (ROLL, CENTER - HALF, (1, -1), "roll left"),
            (ROLL, CENTER + HALF, (-1, 1), "roll right"),
        ] {
            let out = settled(with(sticks(mode), channel, value));
            assert_elevons_move(&out, expected, &format!("{name}, {stick}"));
        }
    }
}

/// TEST_PLAN 1.2: the engine on the side of the turn slows. The dart has one
/// engine, fed the left target, which yaw must leave alone. The small elevon share
/// of yaw (`YAW_TO_ELEVON_GAIN`) banks into the same turn.
#[test]
fn yaw_stick_turns_towards_the_stick() {
    for mode in [MANUAL, STABILIZED] {
        let (base, base_right) = engines(&settled(sticks(mode)));
        assert!(base > 0 && base == base_right, "{base} {base_right}");

        let yaw_left = settled(with(sticks(mode), YAW, CENTER - HALF));
        let yaw_right = settled(with(sticks(mode), YAW, CENTER + HALF));
        if cfg!(feature = "platform-dart") {
            assert_eq!(engines(&yaw_left), (base, base));
            assert_eq!(engines(&yaw_right), (base, base));
        } else {
            let (left, right) = engines(&yaw_left);
            assert!(left < base && right == base, "yaw left: {left} {right}");
            let (left, right) = engines(&yaw_right);
            assert!(left == base && right < base, "yaw right: {left} {right}");
        }
        assert_elevons_move(&yaw_left, (1, -1), "yaw left");
        assert_elevons_move(&yaw_right, (-1, 1), "yaw right");
    }
}

/// TEST_PLAN 1.3 rows 1–4: the elevons oppose a tilt. Nose up and right wing down
/// are positive.
#[test]
fn elevons_correct_against_a_tilt() {
    let tilt = 10f32.to_radians();
    for (mode, name) in [(STABILIZED, "Stabilized"), (ALTITUDE_HOLD, "AltitudeHold")] {
        for (pitch, roll, expected, what) in [
            (tilt, 0.0, (-1, -1), "nose up"),
            (-tilt, 0.0, (1, 1), "nose down"),
            (0.0, -tilt, (-1, 1), "left wing down"),
            (0.0, tilt, (1, -1), "right wing down"),
        ] {
            let attitude = Attitude {
                pitch,
                roll,
                ..Attitude::zero()
            };
            let out = once(sticks(mode), attitude);
            assert_elevons_move(&out, expected, &format!("{name}, {what}"));
        }
    }
}

/// TEST_PLAN 1.3 rows 6–7: the D term opposes a rotation.
#[test]
fn elevons_damp_a_rotation() {
    let rate = 2.0; // rad/s
    for (pitch_rate, roll_rate, expected, what) in [
        (rate, 0.0, (-1, -1), "pitching up"),
        (-rate, 0.0, (1, 1), "pitching down"),
        (0.0, -rate, (-1, 1), "rolling left"),
        (0.0, rate, (1, -1), "rolling right"),
    ] {
        let attitude = Attitude {
            pitch_rate,
            roll_rate,
            ..Attitude::zero()
        };
        let out = once(sticks(STABILIZED), attitude);
        assert_elevons_move(&out, expected, what);
    }
}

/// Full stick asks for the documented attitude and the setpoint stops there.
#[test]
fn full_stick_asks_for_the_attitude_limit() {
    let max_pitch = if cfg!(feature = "platform-dart") {
        25.0
    } else {
        15.0
    };
    let max_roll = 45.0;
    assert_eq!(STABILIZED_MAX_PITCH_DEG, max_pitch);
    assert_eq!(STABILIZED_MAX_ROLL_DEG, max_roll);

    for (pitch_raw, roll_raw, pitch, roll) in [
        (0, 2047, max_pitch, max_roll),   // back, right
        (2047, 0, -max_pitch, -max_roll), // forward, left
    ] {
        let channels = with(with(sticks(STABILIZED), PITCH, pitch_raw), ROLL, roll_raw);
        let used = settled(channels).snapshot;
        assert!((used.pitch_sp_used_deg - pitch).abs() < 0.1, "{used:?}");
        assert!((used.roll_sp_used_deg - roll).abs() < 0.1, "{used:?}");
    }
}

/// CH6 selects the mode, and AltitudeHold is a level hold whatever the sticks do.
#[test]
fn mode_switch_positions() {
    for (raw, expected) in [
        (0, ControlMode::Manual),
        (MANUAL, ControlMode::Manual),
        (STABILIZED, ControlMode::Stabilized),
        (ALTITUDE_HOLD, ControlMode::AltitudeHold),
        (2047, ControlMode::AltitudeHold),
    ] {
        let mut rig = Rig::armed();
        rig.step(sticks(raw), Attitude::zero());
        assert_eq!(rig.law.current_control_mode(), expected, "CH6 {raw}");
    }
    let channels = with(with(sticks(ALTITUDE_HOLD), PITCH, 0), ROLL, 0);
    assert_eq!(elevons(&settled(channels)), (0, 0));
}

/// Engines follow the throttle only while armed.
#[test]
fn engines_need_arming_and_throttle() {
    for mode in [MANUAL, STABILIZED, ALTITUDE_HOLD] {
        let full = with(sticks(mode), THROTTLE, 2047);
        let zero = with(sticks(mode), THROTTLE, 0);
        let mut rig = Rig::disarmed();
        assert_eq!(engines(&rig.step(full, Attitude::zero())), (0, 0));
        let mut rig = Rig::armed();
        assert_eq!(engines(&rig.step(zero, Attitude::zero())), (0, 0));
        assert_eq!(engines(&rig.step(full, Attitude::zero())), (1999, 1999));
        rig.law.disarm();
        assert_eq!(engines(&rig.step(full, Attitude::zero())), (0, 0));
    }
}

/// Link lost: the last frame's sticks no longer reach the surfaces or the engines.
#[test]
fn failsafe_centres_the_elevons_and_stops_the_engines() {
    for mode in [MANUAL, STABILIZED, ALTITUDE_HOLD] {
        let deflected = with(with(sticks(mode), PITCH, 0), THROTTLE, 2047);
        let mut rig = Rig::armed();
        rig.step(deflected, Attitude::zero());
        rig.law.signal_loss();
        for _ in 0..10 {
            let out = rig.step(deflected, Attitude::zero());
            assert_eq!(out.elevons, ElevonCommand::Safe);
            assert_eq!(engines(&out), (0, 0));
            assert!(!rig.law.is_armed());
        }
    }
}

/// The comparisons themselves are in `elle-app` (kill switch) and `elle-system`
/// (`check_failsafe`), which don't build on the host; this pins their values.
#[test]
fn kill_switch_and_failsafe_values() {
    assert_eq!(KILL_SWITCH_CH, 7, "CH8");
    assert_eq!(KILL_SWITCH_THRESHOLD, 1500);
    assert_eq!(RC_WARNING_MS, 200);
    assert_eq!(RC_TIMEOUT_MS, 300);
}

/// Heading errors go the short way round through ±180°. Size only: the sign
/// depends on the AHRS yaw convention.
#[test]
fn heading_error_wraps() {
    let heading = HeadingController::new(
        1.0,
        0.0,
        0.0,
        HEADING_HOLD_MAX_ROLL_DEG,
        HEADING_HOLD_MAX_ROLL_RATE_DEG_S,
    );
    for (target, current) in [(179.0f32, -179.0f32), (-179.0, 179.0), (350.0, 348.0)] {
        let error = heading.heading_error_deg(target.to_radians(), current.to_radians());
        assert!(
            (error.abs() - 2.0).abs() < 0.01,
            "{target} {current}: {error}"
        );
    }
}
