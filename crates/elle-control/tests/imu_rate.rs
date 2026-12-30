use elle_control::imu_rate::check;

#[test]
fn the_right_rate_passes_with_a_real_oscillator() {
    for rate in [800, 1000] {
        let us = u64::from(rate / 2) * 1_000_000 / u64::from(rate);
        for permille in [975, 990, 1000, 1010, 1028] {
            assert_eq!(
                check(rate / 2, us * permille / 1000, rate),
                Ok(()),
                "{permille}"
            );
        }
    }
}

#[test]
fn the_other_chip_and_the_neighbouring_settings_fail() {
    // (periods in half a second, expected rate)
    for (periods, rate) in [(500, 800), (400, 1000), (200, 800), (800, 800)] {
        assert_eq!(check(periods, 500_000, rate), Err(periods * 2));
    }
    assert!(check(400, 500_000 * 105 / 100, 800).is_err(), "5 % slow");
}

#[test]
fn no_samples_and_no_time_fail() {
    assert_eq!(check(0, 500_000, 800), Err(0));
    assert_eq!(check(0, 0, 800), Err(0));
    assert!(check(400, 0, 800).is_err());
}
