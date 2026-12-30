//! Constants for flash memory operations
//!
//! These constants define the characteristics of the flash memory used in the system.
//! Using these values correctly helps ensure reliable flash operations and reduces the chance of errors.

/// Flash erase size.
/// This is the size of a flash sector that must be erased at once.
pub(crate) const ERASE_SIZE: usize = 4096;

// The layout itself is `elle_config::flash_map`, shared with the linker script
// and checked there (order, sector boundaries, chip size).
use elle_config::FLASH_MAP;

/// Settings region (map storage)
pub(crate) const PROFILE_FLASH_START: u32 = FLASH_MAP.profile.0;

/// Settings region end (exclusive)
pub(crate) const PROFILE_FLASH_END: u32 = FLASH_MAP.profile.1;

/// Legacy ULog region, end exclusive. `None` on a board with no room for one:
/// the queue code must then return before it touches the flash.
pub(crate) const LEGACY_ULOG: Option<(u32, u32)> = FLASH_MAP.legacy_ulog;

/// Legacy ULog region size: 14,614,528 bytes on rev A, 0 without a region.
pub const ULOG_FLASH_SIZE: usize = match LEGACY_ULOG {
    Some((start, end)) => (end - start) as usize,
    None => 0,
};

const _: () = assert!(ERASE_SIZE == elle_config::flash_map::FLASH_SECTOR as usize);
