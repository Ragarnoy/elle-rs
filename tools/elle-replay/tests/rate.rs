//! Telling the IMU sample rate from the times in a log.
//!
//!   cargo test -p elle-replay --target x86_64-unknown-linux-gnu --test rate

use elle_replay::rate::{SampleRate, measure};

/// Batches of 10 as `(first index, read time)`, `period_us` apart.
fn batches(n: u32, period_us: f64) -> Vec<(u32, u64)> {
    (0..n)
        .map(|k| (10 * k, 100_000 + (f64::from(10 * k) * period_us) as u64))
        .collect()
}

fn rate(batches: &[(u32, u64)]) -> Option<SampleRate> {
    SampleRate::matching(measure(batches)?)
}

#[test]
fn only_the_two_rates_within_three_percent_match() {
    for r in SampleRate::ALL {
        let nominal = r.period_us() as f64;
        for f in [0.971, 1.0, 1.029] {
            assert_eq!(SampleRate::matching(nominal * f), Some(r));
        }
        for f in [0.969, 1.031] {
            assert_eq!(SampleRate::matching(nominal * f), None);
        }
    }
    for period in [0.0, 500.0, 1100.0, 2000.0, f64::NAN] {
        assert_eq!(SampleRate::matching(period), None, "{period}");
    }
}

#[test]
fn what_a_flight_does_to_the_times_does_not_change_the_rate() {
    for r in SampleRate::ALL {
        let period = r.period_us();
        let clean = batches(1500, period as f64);

        // Every batch read late by up to 3 ms.
        let mut late = clean.clone();
        for (k, b) in late.iter_mut().enumerate() {
            b.1 += (k as u64 * 7919) % 3000;
        }

        // Every second, 32 samples wait in the FIFO and are read in one wake:
        // the batches in it are stamped within ~1 ms.
        let mut backlog = clean.clone();
        for k in (50..1400).step_by(100) {
            let end = backlog[k + 3].1;
            for (j, b) in backlog[k..k + 3].iter_mut().enumerate() {
                b.1 = end + 300 * j as u64;
            }
        }

        // Nine batches in ten lost, in stretches: the index counts them.
        let mut gaps = clean.clone();
        gaps.retain(|(i, _)| i % 2000 < 200);

        // The IMU's own FIFO overflows twice: time passes, the index doesn't.
        let mut overflow = clean.clone();
        for from in [400, 900] {
            for b in &mut overflow[from..] {
                b.1 += 300_000;
            }
        }

        // The index wraps.
        let mut wrap = clean.clone();
        for b in &mut wrap {
            b.0 = b.0.wrapping_sub(7_000);
        }

        for (name, b) in [
            ("clean", clean),
            ("late", late),
            ("backlog", backlog),
            ("gaps", gaps),
            ("overflow", overflow),
            ("wrap", wrap),
        ] {
            assert_eq!(rate(&b), Some(r), "{name}: {:?}", measure(&b));
        }
    }
}

/// One IMU FIFO overflow anywhere: time passes that the index doesn't count.
#[test]
fn one_overflow_does_not_spoil_a_short_log() {
    for r in SampleRate::ALL {
        for n in [20, 50, 100, 200, 300] {
            for from in 1..n as usize {
                let mut b = batches(n, r.period_us() as f64);
                for x in &mut b[from..] {
                    x.1 += 100_000;
                }
                assert_eq!(rate(&b), Some(r), "{n} batches, jump at {from}");
            }
        }
    }
}

#[test]
fn a_short_log_needs_two_batches() {
    assert_eq!(measure(&[]), None);
    assert_eq!(measure(&batches(1, 1000.0)), None);
    for r in SampleRate::ALL {
        for n in [2, 3, 10] {
            assert_eq!(rate(&batches(n, r.period_us() as f64)), Some(r), "{n}");
        }
    }
}
