//! Bosch BMP581 barometer over async I2C: pressure and temperature at 50 Hz.
//!
//! Written for the rev B board (proposal 0013), **not yet run on hardware**.
//! Where the register values come from: [`regs`].
//!
//! [`Bmp581::init`] resets the chip, configures it, reads every setting back and
//! waits for a first plausible conversion. [`Bmp581::read`] then returns the
//! latest conversion if it is new, and says so when the chip has reset itself (it would be idle,
//! still showing plausible bus traffic) or has stopped converting.
//!
//! Same rate and pressure filter as the BMP390 on rev A (50 Hz, IIR coefficient 3:
//! 2.3 Hz), so climb rate and navigation see the same dynamics. Oversampling is
//! ×16 instead of ×8: 0.21 Pa of noise (about 2 cm), and a conversion takes 11.4 ms
//! of the 20 ms period.
#![cfg_attr(not(test), no_std)]

pub mod regs;

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

use regs::*;

/// Conversions per second. The chip's own clock may be 10 % off.
pub const RATE_HZ: u32 = 50;
/// The range the chip measures, Pa. Its data registers hold 130,558 Pa until the
/// first conversion, which this also keeps out.
const PRESSURE_RANGE_PA: core::ops::RangeInclusive<f32> = 30_000.0..=125_000.0;
/// Reads in a row without a usable conversion before the chip counts as stopped.
pub const MAX_EMPTY_READS: u8 = 10;

/// Power-up and soft reset take 2 ms, any mode to standby 2.5 ms (table 4).
const RESET_MS: u32 = 4;
const STANDBY_MS: u32 = 4;
/// The first conversion is done 3 + 11.4 ms after the start.
const FIRST_DATA_POLL_MS: u32 = 5;
const FIRST_DATA_POLLS: u32 = 12;

/// Written in standby (4.3.8 loses some of them in any other mode), then read back.
const SETTINGS: [(u8, u8); 5] = [
    (INT_CONFIG, INT_PIN_UNCONNECTED),
    (INT_SOURCE, DATA_READY),
    (DSP_CONFIG, COMPENSATED | PRESSURE_DATA_FILTERED),
    (DSP_IIR, PRESSURE_IIR_COEF_3),
    (OSR_CONFIG, PRESSURE_ON | OVERSAMPLING),
];
const RATE: u8 = DEEP_STANDBY_OFF | ODR_50_HZ;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    Bus(E),
    /// Not a BMP581.
    ChipId(u8),
    /// The soft reset left no trace.
    NoReset,
    /// The chip's own memory failed to load: STATUS.
    Memory(u8),
    /// A register did not read back as set.
    Setting {
        reg: u8,
        expected: u8,
        read: u8,
    },
    /// The chip reset itself: it is idle with default settings. [`Bmp581::init`]
    /// starts it again.
    ChipReset,
    /// No usable conversion for [`MAX_EMPTY_READS`] reads, or after the start.
    NoData,
}

#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sample {
    pub pressure_pa: f32,
    pub temperature_c: f32,
}

impl Sample {
    /// Pressure altitude, m: NOAA's formula at 1013.25 hPa, as the BMP390 driver.
    pub fn altitude_m(&self) -> f32 {
        44_307.694 * (1.0 - libm::powf(self.pressure_pa / 101_325.0, 0.190_284))
    }
}

pub struct Bmp581<I> {
    i2c: I,
    empty_reads: u8,
}

impl<I: I2c> Bmp581<I> {
    /// Reset, configure and start the chip.
    pub async fn init(i2c: I, delay: &mut impl DelayNs) -> Result<Self, Error<I::Error>> {
        let mut chip = Self {
            i2c,
            empty_reads: 0,
        };
        delay.delay_ms(RESET_MS).await;
        chip.check_id().await?;
        // Clears an earlier reset flag: the one below must be from this reset.
        chip.read_reg(INT_STATUS).await?;
        // Never acknowledged, so an error here means nothing. The flag tells.
        let _ = chip.write_reg(CMD, SOFT_RESET).await;
        delay.delay_ms(RESET_MS).await;
        chip.check_id().await?;
        let status = chip.read_reg(STATUS).await?;
        if status & (NVM_READY | NVM_ERROR) != NVM_READY {
            return Err(Error::Memory(status));
        }
        if chip.read_reg(INT_STATUS).await? & POWER_ON_RESET == 0 {
            return Err(Error::NoReset);
        }

        // Out of deep standby, where it is after a reset, before anything else.
        chip.write_reg(ODR_CONFIG, RATE | STANDBY).await?;
        delay.delay_ms(STANDBY_MS).await;
        for (reg, value) in SETTINGS {
            chip.write_reg(reg, value).await?;
        }
        for (reg, value) in SETTINGS {
            chip.expect(reg, value).await?;
        }
        chip.expect(ODR_CONFIG, RATE | STANDBY).await?;
        chip.write_reg(ODR_CONFIG, RATE | NORMAL).await?;

        for _ in 0..FIRST_DATA_POLLS {
            delay.delay_ms(FIRST_DATA_POLL_MS).await;
            if chip.read().await?.is_some() {
                chip.expect(ODR_CONFIG, RATE | NORMAL).await?;
                // The chip took the oversampling as asked, not its fallback.
                let read = chip.read_reg(OSR_EFF).await? & !OSR_EFF_RESERVED;
                let expected = ODR_VALID | OVERSAMPLING;
                if read != expected {
                    return Err(Error::Setting {
                        reg: OSR_EFF,
                        expected,
                        read,
                    });
                }
                return Ok(chip);
            }
        }
        Err(Error::NoData)
    }

    /// The latest conversion, or `None` if there is none since the last call (or it
    /// can't be trusted: implausible, or two reads of it differ). Call it
    /// less often than [`RATE_HZ`]: more often, `None` is normal and ten in a row are
    /// [`Error::NoData`].
    pub async fn read(&mut self) -> Result<Option<Sample>, Error<I::Error>> {
        // Status first: a conversion that ends between the two reads is then returned
        // now and once more, never missed. In one burst with the data, the flag could
        // be newer than the data.
        let status = self.read_reg(INT_STATUS).await?;
        if status & POWER_ON_RESET != 0 {
            return Err(Error::ChipReset);
        }
        if status & DATA_READY != 0 {
            // One burst, so all six bytes are from one conversion (4.5.1). Twice,
            // because I2C has no checksum and ArduPilot has reports of corrupted
            // data from this chip. A conversion that ends between the two differs as
            // well: at 20 reads a second about one in a hundred is lost to that.
            let mut b = [0u8; 6];
            self.read_regs(TEMP_DATA, &mut b).await?;
            let mut again = [0u8; 6];
            self.read_regs(TEMP_DATA, &mut again).await?;
            let sample = Sample {
                temperature_c: i24(b[0], b[1], b[2]) as f32 / 65_536.0,
                pressure_pa: i24(b[3], b[4], b[5]) as f32 / 64.0,
            };
            if b == again && PRESSURE_RANGE_PA.contains(&sample.pressure_pa) {
                self.empty_reads = 0;
                return Ok(Some(sample));
            }
        }
        self.empty_reads += 1;
        if self.empty_reads >= MAX_EMPTY_READS {
            self.empty_reads = 0;
            return Err(Error::NoData);
        }
        Ok(None)
    }

    async fn check_id(&mut self) -> Result<(), Error<I::Error>> {
        match self.read_reg(CHIP_ID).await? {
            CHIP_ID_VALUE => Ok(()),
            id => Err(Error::ChipId(id)),
        }
    }

    async fn expect(&mut self, reg: u8, expected: u8) -> Result<(), Error<I::Error>> {
        let read = self.read_reg(reg).await?;
        if read == expected {
            Ok(())
        } else {
            Err(Error::Setting {
                reg,
                expected,
                read,
            })
        }
    }

    async fn write_reg(&mut self, reg: u8, value: u8) -> Result<(), Error<I::Error>> {
        self.i2c
            .write(ADDRESS, &[reg, value])
            .await
            .map_err(Error::Bus)
    }

    async fn read_reg(&mut self, reg: u8) -> Result<u8, Error<I::Error>> {
        let mut b = [0u8];
        self.read_regs(reg, &mut b).await?;
        Ok(b[0])
    }

    async fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<(), Error<I::Error>> {
        self.i2c
            .write_read(ADDRESS, &[reg], buf)
            .await
            .map_err(Error::Bus)
    }
}

/// Signed, low byte first.
fn i24(low: u8, mid: u8, high: u8) -> i32 {
    i32::from_le_bytes([0, low, mid, high]) >> 8
}
