//! A `board-rev-b` build can't arm (proposal 0013), and its flash layout stays
//! inside the 2 MB chip. Nothing to run in a rev A build.
//!
//!   cargo test -p elle-control --target x86_64-unknown-linux-gnu \
//!       --features board-rev-b --test board_rev_b
#![cfg(feature = "board-rev-b")]

use elle_config::{ARM_THROTTLE_HIGH_RAW, FLASH_MAP, PLATFORM_NAME};
use elle_control::arming::ArmingState;

fn gesture(a: &mut ArmingState) {
    for raw in [0, ARM_THROTTLE_HIGH_RAW + 1, 0] {
        a.update(raw);
    }
}

#[test]
fn neither_the_gesture_nor_a_command_arms() {
    let mut a = ArmingState::default();
    gesture(&mut a);
    assert!(!a.armed);
    assert!(a.take_refused(), "the refusal is reported");
    assert!(!a.arm() && !a.armed);
}

/// A cancelled ESC-config switch, a failsafe or a kill must not open the lock.
#[test]
fn nothing_unlocks_it() {
    let mut a = ArmingState::default();
    a.lock();
    a.unlock();
    assert!(a.is_locked());
    a.signal_loss();
    a.signal_restored();
    a.disarm();
    gesture(&mut a);
    assert!(!a.armed && !a.arm());
}

#[test]
fn flash_layout_stays_inside_the_chip() {
    assert_eq!(FLASH_MAP.size, 2 * 1024 * 1024);
    assert!(FLASH_MAP.code_end <= FLASH_MAP.profile.0);
    assert!(FLASH_MAP.profile.1 <= FLASH_MAP.size);
    assert_eq!(FLASH_MAP.legacy_ulog, None);
}

/// `GetBuildInfo` carries the name in 24 bytes, and hosts tell the airframe from it.
#[test]
fn the_name_says_rev_b() {
    assert!(PLATFORM_NAME.ends_with("-B") && PLATFORM_NAME.len() <= 24);
}
