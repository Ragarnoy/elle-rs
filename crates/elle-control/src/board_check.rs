//! Is the flash chip big enough for this image? (proposal 0013)
//!
//! A rev A image keeps its settings and log regions past 2 MB. A rev B board has
//! 2 MB of flash, and on a chip that drops the address bits it doesn't have,
//! those regions *are* the program: saving a setting would overwrite it.
//!
//! So the boot looks for exactly that: the start of the program showing up again
//! at an address this image treats as something else. Ordinary reads, no flash
//! command, and nothing to assume about the part. A chip that doesn't repeat
//! passes, whatever its size: writes past its end can't reach the program.

use elle_config::flash_map::FlashMap;

/// Words compared: the vector table, whose handler addresses and stack pointer
/// no settings page, log or erased sector looks like.
const WORDS: u32 = 64;

/// The lowest address at which the program's first words repeat, if they do
/// anywhere below the size the image was built for. `None`: carry on booting.
///
/// Tries every power of two from the end of the program region up, so any
/// smaller power-of-two chip is found. `read` takes a byte offset into flash.
pub fn program_repeats_at(map: &FlashMap, read: impl Fn(u32) -> u32) -> Option<u32> {
    let mut at = map.code_end.next_power_of_two();
    while at < map.size {
        if (0..WORDS).all(|i| read(at + 4 * i) == read(4 * i)) {
            return Some(at);
        }
        at *= 2;
    }
    None
}
