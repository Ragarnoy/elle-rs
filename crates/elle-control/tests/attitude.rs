//! Host tests for the shared attitude pipeline (`elle_control::attitude`).
//!
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu --test attitude

use elle_control::attitude::AttitudePipeline;
use nalgebra::{UnitQuaternion, Vector3};

const G: f32 = 9.81;

/// Gravity reaction as the accelerometer sees it for a board at `roll`/`pitch`
/// (degrees) in the AHRS's Euler convention, sensor frame.
fn accel_for(roll_deg: f32, pitch_deg: f32) -> Vector3<f32> {
    let board =
        UnitQuaternion::from_euler_angles(roll_deg.to_radians(), pitch_deg.to_radians(), 0.0);
    board.inverse() * Vector3::new(0.0, 0.0, G)
}

/// Run `n` still samples at a fixed accel.
fn settle(
    p: &mut AttitudePipeline,
    accel: Vector3<f32>,
    n: usize,
) -> elle_control::attitude::Attitude {
    let mut last = None;
    for _ in 0..n {
        last = Some(p.fuse(p.debias(Vector3::zeros()), accel, None));
    }
    last.expect("AHRS accepted the samples")
}

/// Madgwick at β 0.033 converges slowly; start near the answer.
fn seeded(roll_deg: f32, pitch_deg: f32) -> AttitudePipeline {
    let mut p = AttitudePipeline::new();
    p.set_quat(UnitQuaternion::from_euler_angles(
        roll_deg.to_radians(),
        pitch_deg.to_radians(),
        0.0,
    ));
    p
}

#[test]
fn level_board_reads_level() {
    let a = settle(&mut AttitudePipeline::new(), accel_for(0.0, 0.0), 1000);
    assert!(a.pitch.abs() < 1e-3 && a.roll.abs() < 1e-3, "{a:?}");
}

#[test]
fn nose_up_is_positive_pitch() {
    let a = settle(&mut seeded(0.0, 10.0), accel_for(0.0, 10.0), 2000);
    assert!((a.pitch.to_degrees() - 10.0).abs() < 0.5, "{a:?}");
}

#[test]
fn roll_is_negated_for_this_pcb() {
    // A sensor-frame roll of +10° reads as -10°: the board is mounted so the
    // sensor's positive roll is the airframe's left wing down.
    let a = settle(&mut seeded(10.0, 0.0), accel_for(10.0, 0.0), 2000);
    assert!((a.roll.to_degrees() + 10.0).abs() < 0.5, "{a:?}");
}

#[test]
fn rates_are_filtered_and_signed_like_attitude() {
    let mut p = AttitudePipeline::new();
    let mut last = None;
    for _ in 0..500 {
        // Sensor +x rate: roll rate reads negative, like roll; +y is pitch rate.
        last = Some(p.fuse(
            p.debias(Vector3::new(0.2, 0.1, 0.05)),
            accel_for(0.0, 0.0),
            None,
        ));
    }
    let a = last.unwrap();
    assert!((a.roll_rate + 0.2).abs() < 1e-3, "{a:?}");
    assert!(
        (a.pitch_rate - 0.1).abs() < 1e-3 && (a.yaw_rate - 0.05).abs() < 1e-3,
        "{a:?}"
    );
    // The filter lags: from rest, the first sample of a step is far below it.
    let mut p = AttitudePipeline::new();
    let _ = p.fuse(Vector3::zeros(), accel_for(0.0, 0.0), None);
    let first = p.fuse(Vector3::new(0.0, 0.1, 0.0), accel_for(0.0, 0.0), None);
    assert!(first.pitch_rate < 0.05, "{first:?}");
}

#[test]
fn bias_is_subtracted_before_the_mount() {
    let mut p = AttitudePipeline::new();
    p.gyro_bias = Vector3::new(0.01, -0.02, 0.03);
    assert_eq!(p.debias(Vector3::new(0.01, -0.02, 0.03)), Vector3::zeros());
    // With a 90° yaw mount, a sensor-x rate becomes an airframe-y (pitch) rate.
    p.mount = UnitQuaternion::from_euler_angles(0.0, 0.0, core::f32::consts::FRAC_PI_2);
    let mut last = None;
    for _ in 0..500 {
        last = Some(p.fuse(
            p.debias(Vector3::new(0.11, -0.02, 0.03)),
            Vector3::new(0.0, 0.0, G),
            None,
        ));
    }
    let a = last.unwrap();
    assert!(
        (a.pitch_rate - 0.1).abs() < 1e-3 && a.roll_rate.abs() < 1e-3,
        "{a:?}"
    );
}

#[test]
fn seeded_pipelines_replay_identically() {
    // The replay contract: same seed, same inputs → bit-identical outputs.
    let seed = UnitQuaternion::from_euler_angles(0.1, -0.05, 1.2);
    let mut a = AttitudePipeline::new();
    let mut b = AttitudePipeline::new();
    a.set_quat(seed);
    b.set_quat(seed);
    let mag = Vector3::new(0.2, 0.05, -0.4);
    for i in 0..2000 {
        let t = i as f32 / elle_config::IMU_UPDATE_FREQUENCY_HZ as f32;
        let gyro = Vector3::new(0.3 * (7.0 * t).sin(), 0.1 * (3.0 * t).cos(), 0.05);
        let accel = Vector3::new(0.5 * (5.0 * t).sin(), 0.3, G);
        let m = (i % 100 < 50).then_some(&mag);
        assert_eq!(a.fuse(gyro, accel, m), b.fuse(gyro, accel, m));
    }
    assert_eq!(a.quat(), b.quat());
}

mod turn_comp {
    use elle_control::attitude::{AccelGate, TurnComp, forward, usable_ground_speed};
    use nalgebra::Vector3;

    const G: f32 = 9.806_65;
    const SAMPLES_PER_S: usize = elle_config::IMU_UPDATE_FREQUENCY_HZ as usize;

    #[test]
    fn usable_speed_needs_fresh_pvt_and_flying_speed() {
        let (v, age) = (15.0, 100);
        assert_eq!(usable_ground_speed(v, age, true), Some(v));
        assert_eq!(usable_ground_speed(v, age, false), None, "GGA fallback");
        assert_eq!(
            usable_ground_speed(v, elle_config::AHRS_TURN_COMP_MAX_AGE_MS + 1, true),
            None
        );
        assert_eq!(
            usable_ground_speed(elle_config::AHRS_TURN_COMP_MIN_SPEED_MS - 0.1, age, true),
            None
        );
        assert_eq!(usable_ground_speed(f32::NAN, age, true), None);
    }

    #[test]
    fn fades_in_and_out_over_the_ramp() {
        let mut tc = TurnComp::new();
        let ramp = (elle_config::AHRS_TURN_COMP_RAMP_S * SAMPLES_PER_S as f32) as usize;
        for _ in 0..ramp / 2 {
            tc.update(Some(15.0));
        }
        assert!((tc.weight() - 0.5).abs() < 0.01, "{}", tc.weight());
        for _ in 0..ramp {
            tc.update(Some(15.0));
        }
        assert_eq!(tc.weight(), 1.0);
        // Summed steps land within one step of zero; the clamp then lands it
        // exactly on zero, where `correct` stops touching the accel.
        for _ in 0..=ramp {
            tc.update(None);
        }
        assert_eq!(tc.weight(), 0.0);
    }

    #[test]
    fn inactive_correction_leaves_the_accel_bit_identical() {
        let tc = TurnComp::new();
        let a = Vector3::new(-0.0, 0.3, 9.7);
        let out = tc.correct(&Vector3::new(0.1, 0.2, 0.3), &a);
        assert!(
            out.iter()
                .zip(a.iter())
                .all(|(x, y)| x.to_bits() == y.to_bits())
        );
    }

    #[test]
    fn removes_the_centripetal_term_of_a_steady_turn() {
        // A level coordinated turn seen in the filter frame (forward -x):
        // yaw rate r about up (+z) at speed V gives centripetal acceleration
        // r × V·forward, which is what the accel reads on top of gravity.
        let (v, r) = (15.0f32, 0.3f32);
        let gyro = Vector3::new(0.0, 0.0, r);
        let centripetal = gyro.cross(&(forward() * v));
        let accel = Vector3::new(0.0, 0.0, G) + centripetal;
        let mut tc = TurnComp::new();
        for _ in 0..2 * SAMPLES_PER_S {
            tc.update(Some(v));
        }
        let out = tc.correct(&gyro, &accel);
        assert!((out - Vector3::new(0.0, 0.0, G)).norm() < 1e-4, "{out:?}");
        // The centripetal term is sideways (along ±y), as a turn's should be.
        assert!(centripetal.x.abs() < 1e-6 && centripetal.y.abs() > 4.0);
    }

    #[test]
    fn gate_trips_on_sustained_load_not_on_vibration() {
        let mut gate = AccelGate::new(Some(0.25));
        // 3 m/s² of 150 Hz vibration on 1 g: stays open.
        let tripped = (0..SAMPLES_PER_S).any(|i| {
            let vib =
                3.0 * (2.0 * core::f32::consts::PI * 150.0 * i as f32 / SAMPLES_PER_S as f32).sin();
            gate.skip(&Vector3::new(vib, vib, G))
        });
        assert!(!tripped);
        // A sustained 1.5 g pull-up: trips once the low-pass catches up.
        let tripped_after = (0..SAMPLES_PER_S)
            .position(|_| gate.skip(&Vector3::new(0.0, 0.0, 1.5 * G)))
            .expect("gate never tripped");
        assert!(tripped_after < 200, "{tripped_after} ms");
        // No threshold: never skips.
        let mut off = AccelGate::new(None);
        assert!(!(0..100).any(|_| off.skip(&Vector3::new(0.0, 0.0, 3.0 * G))));
    }

    #[test]
    fn smooth_weight_falls_linearly_to_zero_at_the_threshold() {
        let weight_at = |g: f32| {
            let mut gate = AccelGate::new(Some(0.5)).smooth(true);
            // Settle the low-pass on a steady magnitude.
            (0..2000)
                .map(|_| gate.weight(&Vector3::new(0.0, 0.0, g * G)))
                .last()
                .unwrap()
        };
        assert!((weight_at(1.0) - 1.0).abs() < 1e-4);
        assert!((weight_at(1.25) - 0.5).abs() < 1e-3);
        assert_eq!(weight_at(1.5), 0.0);
        assert_eq!(weight_at(2.5), 0.0);
        // The hard gate stays open until the threshold, then shuts at once.
        let mut hard = AccelGate::new(Some(0.5));
        assert_eq!(
            (0..2000)
                .map(|_| hard.weight(&Vector3::new(0.0, 0.0, 1.25 * G)))
                .last(),
            Some(1.0)
        );
    }
}

/// With the accel pulling 1.25 g, smooth weighting corrects the tilt towards
/// the (wrong) accel direction more slowly than no gate, and more than a gate
/// that has shut.
#[test]
fn smooth_weighting_corrects_between_full_and_none() {
    let tilt = |gate: Option<f32>, smooth: bool| {
        let mut p = AttitudePipeline::with_modes(elle_control::attitude::AhrsTurnComp::Off, gate);
        p.set_gate_smooth(smooth);
        // 1.25 g reaction, tilted 20° in roll.
        let a = accel_for(20.0, 0.0) * 1.25;
        settle(&mut p, a, 3000).roll.abs()
    };
    let ungated = tilt(None, false);
    let smooth = tilt(Some(0.5), true);
    let shut = tilt(Some(0.1), true);
    assert!(smooth > 0.0 && smooth < ungated, "{smooth} vs {ungated}");
    assert!(shut < smooth, "{shut} vs {smooth}");
}

use elle_control::attitude::{AhrsTurnComp, AidState, Attitude};

/// `secs` with a gyro, accel and GNSS velocity that all move, on a pipeline
/// for samples `period_us` apart: the attitude and compensation state after each.
fn fly_period(mut p: AttitudePipeline, period_us: u64, secs: u64) -> Vec<(Attitude, AidState)> {
    (0..secs * 1_000_000 / period_us)
        .map(|i| {
            let t_us = i * period_us;
            let t = t_us as f32 * 1e-6;
            // Solutions stop after 1.5 s, so their ages matter.
            if t_us.is_multiple_of(200_000) && t_us < 1_500_000 {
                let vel = [15.0 * (2.0 * t).cos(), 15.0 * (2.0 * t).sin(), 0.0];
                p.on_gnss_fix(t_us, vel, true);
            }
            let gyro = Vector3::new(0.5 * (30.0 * t).sin(), 0.3 * (20.0 * t).cos(), 1.0);
            let accel = Vector3::new(3.0 * (5.0 * t).sin(), 0.3, G);
            let att = p.fuse(gyro, accel, Some(&Vector3::new(0.2, 0.05, -0.4)));
            // The low-pass is empty (NaN) without a gate.
            (
                att,
                p.aid_state().map(|v| if v.is_nan() { -1.0 } else { v }),
            )
        })
        .collect()
}

const MODES: [(AhrsTurnComp, Option<f32>); 4] = [
    (AhrsTurnComp::Off, None),
    (AhrsTurnComp::Off, Some(0.03)),
    (AhrsTurnComp::Centripetal, None),
    (AhrsTurnComp::GnssAccel, None),
];

#[test]
fn an_explicit_period_equal_to_the_builds_changes_nothing() {
    let period_us = elle_config::AHRS_SAMPLE_PERIOD_US;
    for (mode, gate) in MODES {
        let a = AttitudePipeline::with_modes(mode, gate);
        let b = AttitudePipeline::with_period(mode, gate, period_us);
        assert_eq!(fly_period(a, period_us, 2), fly_period(b, period_us, 2));
    }
}

#[test]
fn at_800_hz_the_filters_keep_their_time_constants() {
    for (mode, gate) in MODES {
        let fly = |period_us| {
            let p = AttitudePipeline::with_period(mode, gate, period_us);
            fly_period(p, period_us, 3)
        };
        let (a, b) = (fly(1000), fly(1250));
        // The same instants, 5 ms apart: 5 samples of one, 4 of the other.
        let mut worst = [0f32; 3];
        for ((x, xs), (y, ys)) in a.iter().step_by(5).zip(b.iter().step_by(4)).skip(20) {
            let yaw = (x.yaw - y.yaw + core::f32::consts::PI)
                .rem_euclid(2.0 * core::f32::consts::PI)
                - core::f32::consts::PI;
            for d in [x.pitch - y.pitch, x.roll - y.roll, yaw] {
                worst[0] = worst[0].max(d.abs());
            }
            for d in [x.pitch_rate - y.pitch_rate, x.roll_rate - y.roll_rate] {
                worst[1] = worst[1].max(d.abs());
            }
            for (p, q) in xs.iter().zip(ys) {
                worst[2] = worst[2].max((p - q).abs());
            }
        }
        // rad, rad/s, and weights, m/s and m/s² in the state.
        assert!(
            worst[0] < 0.001 && worst[1] < 0.001 && worst[2] < 0.005,
            "{mode:?} {gate:?}: {worst:?}"
        );
    }
}

#[test]
fn time_constants_are_in_seconds_at_any_period() {
    use elle_control::attitude::{AccelGate, GnssAid, GnssFix, TurnComp};
    let mut aid = GnssAid::default();
    aid.on_fix(GnssFix {
        index: 0,
        t_us: 0,
        vel_ned: [15.0, 0.0, 0.0],
        pvt: true,
    });
    let max_us = u64::from(elle_config::AHRS_TURN_COMP_MAX_AGE_MS + 1) * 1000;
    let mut shut_s = Vec::new();
    for period_us in [1000, 1250] {
        // A fix is used while it is at most AHRS_TURN_COMP_MAX_AGE_MS old.
        let too_old = max_us.div_ceil(period_us) as u32;
        assert!(aid.at_period(too_old - 1, period_us).speed.is_some());
        assert!(aid.at_period(too_old, period_us).speed.is_none());
        // Half the ramp fades the correction halfway in.
        let samples = |s: f32| (s * 1e6) as u64 / period_us;
        let mut turn = TurnComp::with_period(period_us);
        for _ in 0..samples(elle_config::AHRS_TURN_COMP_RAMP_S / 2.0) {
            turn.update(Some(15.0));
        }
        assert!((turn.weight() - 0.5).abs() < 0.01, "{}", turn.weight());
        // A sustained 1.5 g shuts the gate after the same time.
        let mut gate = AccelGate::with_period(Some(0.25), period_us);
        gate.weight(&Vector3::new(0.0, 0.0, 9.806_65));
        let load = Vector3::new(0.0, 0.0, 1.5 * 9.806_65);
        let n = (0..1000).position(|_| gate.skip(&load)).unwrap();
        shut_s.push(n as f32 * period_us as f32 * 1e-6);
    }
    assert!((shut_s[0] - shut_s[1]).abs() < 0.002, "{shut_s:?}");
}
