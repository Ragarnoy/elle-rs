// Flash layout of each board revision: one source for the firmware and for the
// linker. Both binaries' `build.rs` `include!` this file, so it depends on
// nothing and has no inner doc comment.

/// Erase sector: every region starts and ends on one.
pub const FLASH_SECTOR: u32 = 4096;

/// Byte offsets from the start of flash; ends are exclusive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FlashMap {
    /// Size of the flash chip.
    pub size: u32,
    /// The program runs from 0 to here (the linker's `FLASH` length).
    pub code_end: u32,
    /// Stored settings (`ProfileEntry`): PID gains, mag cal, level cal.
    pub profile: (u32, u32),
    /// Queue of ULog recordings from before the SD card, where the chip has room.
    pub legacy_ulog: Option<(u32, u32)>,
}

/// Rev A: RP2350A with a 16 MB W25Q128.
pub const REV_A: FlashMap = FlashMap {
    size: 0x100_0000,
    code_end: 0x20_0000,
    profile: (0x20_0000, 0x21_0000),
    legacy_ulog: Some((0x21_0000, 0x100_0000)),
};

/// Rev B (proposal 0013): RP2354A with 2 MB inside the package. An address past
/// 2 MB may wrap onto the program, so nothing here may reach past `size`.
pub const REV_B: FlashMap = FlashMap {
    size: 0x20_0000,
    code_end: 0x1F_0000,
    profile: (0x1F_0000, 0x20_0000),
    legacy_ulog: None,
};

const fn on_sector(at: u32) -> bool {
    at.is_multiple_of(FLASH_SECTOR)
}

/// Regions in order, on sector boundaries and inside the chip, and settings with
/// the two pages sequential-storage needs.
const fn valid(m: &FlashMap) -> bool {
    let (start, end) = m.profile;
    let ulog_ok = match m.legacy_ulog {
        Some((s, e)) => s >= end && s < e && e <= m.size && on_sector(s) && on_sector(e),
        None => true,
    };
    m.code_end > 0
        && m.code_end <= start
        && start + 2 * FLASH_SECTOR <= end
        && end <= m.size
        && on_sector(m.code_end)
        && on_sector(start)
        && on_sector(end)
        && ulog_ok
}

const _: () = assert!(valid(&REV_A), "rev A flash map");
const _: () = assert!(valid(&REV_B), "rev B flash map");
