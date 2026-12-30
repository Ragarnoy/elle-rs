use elle_config::I2C_RETRY_MS;
use elle_control::sensor_retry::Retry;

#[test]
fn a_working_sensor_is_never_tried() {
    let mut r = Retry::new();
    assert!(!r.due(u64::MAX, true));
    r.lost(5);
    r.back();
    assert!(!r.due(u64::MAX, true));
}

#[test]
fn a_lost_sensor_is_tried_once_per_period() {
    let mut r = Retry::new();
    r.lost(1_000);
    let mut tries = 0;
    for now in 1_000..1_000 + 10 * I2C_RETRY_MS {
        if r.due(now, true) {
            tries += 1;
            r.lost(now);
        }
    }
    assert_eq!(tries, 9);
}

/// The mag in flight: lost, held off for as long as the aircraft is armed, tried at
/// the first chance after that.
#[test]
fn nothing_is_tried_while_not_allowed() {
    let mut r = Retry::new();
    r.lost(0);
    assert!((0..100 * I2C_RETRY_MS).all(|now| !r.due(now, false)));
    assert!(r.due(100 * I2C_RETRY_MS, true));
}
