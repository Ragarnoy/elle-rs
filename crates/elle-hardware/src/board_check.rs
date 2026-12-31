//! Boot check that this image fits the board's flash chip (proposal 0013).
//! The decision is `elle_control::board_check` (host-tested); this reads the
//! flash for it.

use elle_config::FLASH_MAP;
use embassy_rp::flash::FLASH_BASE;

/// Whether this image must not run here: the flash chip is smaller than its
/// layout, and what it takes for settings or logs is its own program.
///
/// Call first thing in `main()`, before the flash manager and every output.
/// Nothing is written, and the flash stays in execute-in-place mode.
pub fn wrong_board() -> bool {
    let repeat = elle_control::board_check::program_repeats_at(&FLASH_MAP, |offset| {
        // SAFETY: aligned, and inside the 16 MB flash window, which is always
        // mapped. Volatile, because the compiler knows what the program holds.
        unsafe {
            FLASH_BASE
                .wrapping_byte_add(offset as usize)
                .read_volatile()
        }
    });
    if let Some(at) = repeat {
        defmt::error!(
            "Wrong board: this image needs {} KB of flash, the chip repeats at {} KB. Boot stopped",
            FLASH_MAP.size / 1024,
            at / 1024
        );
    }
    repeat.is_some()
}
