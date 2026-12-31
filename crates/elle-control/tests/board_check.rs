//! The boot check that keeps an image off a board whose flash chip is too small
//! for it (proposal 0013), against simulated chips.

use elle_config::flash_map::{FlashMap, REV_A, REV_B};
use elle_control::board_check::program_repeats_at;
use std::cell::Cell;
use std::collections::HashMap;

const MB: u32 = 1024 * 1024;

/// A flash chip holding a program at 0. Unwritten words read as erased.
struct Chip {
    size: u32,
    /// Address bits past the end are dropped, so the chip repeats.
    repeats: bool,
    words: HashMap<u32, u32>,
}

/// Something like a vector table: a stack pointer, then handler addresses.
fn program(i: u32) -> u32 {
    if i == 0 {
        0x2008_0000
    } else {
        0x1000_0201 + 16 * i
    }
}

impl Chip {
    fn new(size: u32) -> Self {
        let words = (0..256).map(|i| (4 * i, program(i))).collect();
        Self {
            size,
            repeats: true,
            words,
        }
    }

    fn read(&self, at: u32) -> u32 {
        assert!(at.is_multiple_of(4) && at < 16 * MB, "read at {at:#x}");
        if at >= self.size && !self.repeats {
            return u32::MAX;
        }
        *self.words.get(&(at % self.size)).unwrap_or(&u32::MAX)
    }

    fn check(&self, map: &FlashMap) -> Option<u32> {
        program_repeats_at(map, |at| self.read(at))
    }
}

#[test]
fn a_rev_a_image_stops_on_any_smaller_chip() {
    assert_eq!(Chip::new(2 * MB).check(&REV_A), Some(2 * MB));
    assert_eq!(Chip::new(4 * MB).check(&REV_A), Some(4 * MB));
    assert_eq!(Chip::new(8 * MB).check(&REV_A), Some(8 * MB));
    assert!(Chip::new(MB).check(&REV_A).is_some());
}

/// The settings start at the first address tried: what matters most is that
/// *they* are not the program.
#[test]
fn the_settings_address_itself_is_checked() {
    let first = Cell::new(None);
    program_repeats_at(&REV_A, |at| {
        if at >= REV_A.code_end && first.get().is_none() {
            first.set(Some(at));
        }
        at
    });
    assert_eq!(first.get(), Some(REV_A.profile.0));
}

/// A working rev A board must never be refused, whatever the settings and log
/// regions hold: erased, zeroed, or all but one word of the program itself.
#[test]
fn a_rev_a_image_runs_on_its_own_chip() {
    let mut chip = Chip::new(16 * MB);
    assert_eq!(chip.check(&REV_A), None, "erased");

    for at in [2 * MB, 4 * MB, 8 * MB] {
        for i in 0..64 {
            chip.words.insert(at + 4 * i, 0);
        }
    }
    assert_eq!(chip.check(&REV_A), None, "zeroed");

    for odd in [0, 1, 31, 63] {
        for at in [2 * MB, 4 * MB, 8 * MB] {
            for i in 0..64 {
                let flip = u32::from(i == odd);
                chip.words.insert(at + 4 * i, program(i) ^ flip);
            }
        }
        assert_eq!(chip.check(&REV_A), None, "one bit off in word {odd}");
    }
}

/// The bench test for the stop (TEST_PLAN Part 10): the program's first 256
/// bytes copied into the old log region of a rev A board.
#[test]
fn a_copy_of_the_program_in_the_log_region_stops_it() {
    let mut chip = Chip::new(16 * MB);
    for i in 0..64 {
        chip.words.insert(8 * MB + 4 * i, program(i));
    }
    assert_eq!(chip.check(&REV_A), Some(8 * MB));
}

/// Known limit: a small chip that doesn't repeat is let through. A save can't
/// reach the program there; the IMU's identity check is what stops the boot.
#[test]
fn a_small_chip_that_does_not_repeat_passes() {
    let mut chip = Chip::new(2 * MB);
    chip.repeats = false;
    assert_eq!(chip.check(&REV_A), None);
}

/// Everything a rev B image uses is inside 2 MB, so there is nothing to look for.
#[test]
fn a_rev_b_image_reads_nothing() {
    assert_eq!(
        program_repeats_at(&REV_B, |at| panic!("read {at:#x}")),
        None
    );
}
