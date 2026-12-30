//! The alternative filters on their own, fed directly.
//!
//!   cargo test -p elle-replay --target x86_64-unknown-linux-gnu --test variants

use elle_control::attitude::Aid;
use elle_replay::rate::SampleRate;
use elle_replay::variants::{self, Running, Turn};
use nalgebra::{UnitQuaternion, Vector3};

#[test]
fn every_filter_turns_to_the_mag_heading() {
    // Level and still, started 40° off the heading the mag gives. The gyro
    // says nothing moves, so only the mag can bring the yaw round. The `-ce`
    // filters are also accelerating steadily north, as their GNSS aid says:
    // turned into the body with any other heading it would leave a tilt.
    let heading = 40f32.to_radians();
    let truth = UnitQuaternion::from_euler_angles(0.0, 0.0, heading);
    let mag = truth.inverse() * Vector3::new(0.21, 0.0, -0.43);
    let gravity = Vector3::new(0.0, 0.0, 9.806_65);
    let north = Vector3::new(2.0, 0.0, 0.0);
    let mut specs = variants::default_specs();
    specs.retain(|s| s.turn != Turn::Centripetal && s.gate_g.is_none());
    assert_eq!(specs.len(), 5);
    let runs = SampleRate::ALL.map(|rate| specs.iter().cloned().map(move |s| (s, rate)));
    for (spec, rate) in runs.into_iter().flatten() {
        let (accel_earth, accel) = match spec.turn {
            Turn::Earth => (Some(north), truth.inverse() * (gravity + north)),
            _ => (None, gravity),
        };
        let aid = Aid {
            accel_earth,
            ..Aid::default()
        };
        let mut run = Running::new(spec, rate);
        run.seed(UnitQuaternion::identity());
        let mut out = [0.0; 3];
        // 60 s, with a mag reading every 100 ms.
        for i in 0..60 * rate.hz() {
            let mag_new = i % (rate.hz() / 10) == 0;
            out = run.step(Vector3::zeros(), accel, Some(&mag), mag_new, &aid);
        }
        let [pitch, roll, yaw] = out.map(f32::to_degrees);
        assert!(
            (yaw - 40.0).abs() < 2.0 && pitch.abs() < 1.0 && roll.abs() < 1.0,
            "{} at {} Hz: pitch {pitch:.1}°, roll {roll:.1}°, yaw {yaw:.1}°",
            run.spec.name,
            rate.hz()
        );
    }
}
