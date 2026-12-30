//! TDK ICM-45686 over blocking SPI: accel and gyro at 800 samples/s.
//!
//! Written for the rev B board (proposal 0013), **not yet run on hardware**.
//! Where the register values come from: [`regs`].
//!
//! [`Icm45686::init`] resets the chip, configures it and reads every setting
//! back, so a wrong register stops the boot. INT1 then goes high when a sample is
//! in the FIFO, until [`Icm45686::read_sample`] reads the status register.
//!
//! The chip runs at 3.2 kHz and a sample is the mean of four FIFO frames. At a
//! bare 800 Hz, vibration near 800 Hz would read as a slow rotation: the eagle's
//! engines turn at up to 789 Hz, which folds to 11 Hz, inside the control band.
//! The mean of four has its nulls at 800, 1600 and 2400 Hz, so whatever would fold
//! to below 30 Hz from there is at least 27 dB down. It adds 0.5 ms of delay.
//!
//! Units and axes are the chip's own. Values are 16-bit, and scaled as the
//! ICM-42686 driver scales its 20-bit ones (`n × 16`), so a raw log of either
//! chip decodes with the same constants.
#![cfg_attr(not(test), no_std)]

pub mod regs;

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::SpiDevice;

use regs::*;

/// Samples per second.
pub const RATE_HZ: u32 = 800;
/// FIFO frames averaged into a sample.
const FRAMES: usize = 4;
pub const GYRO_FULL_SCALE_DPS: f32 = 4000.0;
pub const ACCEL_FULL_SCALE_G: f32 = 32.0;
/// 20-bit full scale, one side: see the crate docs.
const FULL_1SIDE_RANGE: f32 = (1 << 19) as f32;
const GYRO_SCALE: f32 = core::f32::consts::PI / 180.0 * GYRO_FULL_SCALE_DPS / FULL_1SIDE_RANGE;
const ACCEL_SCALE: f32 = 9.806_65 * ACCEL_FULL_SCALE_G / FULL_1SIDE_RANGE;

/// Header, accel and gyro (3 × i16 each), temperature (i8), timestamp (u16).
const FRAME_BYTES: usize = 16;
/// Frames the 8 KB FIFO can hold. A larger count is a bus fault, not a count.
const FIFO_FRAMES: u16 = 512;
/// From here on the FIFO counts as overflowed (150 ms).
const FIFO_OVERFLOW_FRAMES: u16 = 480;
/// Header (6.2): one byte long (7 clear), accel (6) and gyro (5) present, 20-bit
/// data (4) absent. The timestamp and rate-changed bits say nothing about validity.
const HEADER_MASK: u8 = 0b1111_0000;
const HEADER_ACCEL_GYRO: u8 = 0b0110_0000;
/// The chip writes this on an axis that has no valid value, say Linux, PX4 and
/// ArduPilot; the datasheet doesn't mention it. ArduPilot users saw runs of 15 to
/// 30 ms on every axis, often as a motor starts or stops (its PR 35372).
const INVALID: i16 = i16::MIN;
/// The last good rate stands in for invalid gyro samples this long (50 ms).
/// ArduPilot reports runs of 15–30 ms after a motor step.
const GYRO_HOLD_SAMPLES: u32 = RATE_HZ / 20;
/// INT1 high this many times in a row with nothing in the FIFO is a fault. One
/// is normal: INT1 can rise again for a sample that is being read.
const MAX_EMPTY_READS: u32 = 10;

const RESET_POLLS: u32 = 10;
/// At least 2 µs each.
const FLUSH_POLLS: u32 = 50;
/// The gyro takes 35 ms to start (typical), the accel 10 ms.
const SENSOR_START_MS: u32 = 60;
/// Between indirect register accesses (at least 4 µs).
const IREG_GAP_US: u32 = 10;

/// One FIFO sample, chip axes.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Sample {
    /// m/s²; `None` when the chip marked it invalid.
    pub accel: Option<(f32, f32, f32)>,
    /// rad/s; while the chip marks it invalid, for at most 50 ms, the smoothed rate
    /// from before.
    pub gyro: Option<(f32, f32, f32)>,
    /// The chip marked at least one of the sample's frames invalid, on either
    /// sensor.
    pub invalid: bool,
    pub temperature_celsius: f32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error<E> {
    Bus(E),
    /// Not an ICM-45686: what 0x72 holds, and 0x75, where the ICM-426xx family
    /// keeps its identity (0x44: ICM-42686-P).
    WrongChip {
        id: u8,
        id_426xx: u8,
    },
    /// The soft reset did not finish.
    Reset,
    /// A setting did not read back as written.
    Setting {
        reg: u16,
        want: u8,
        got: u8,
    },
    FifoOverflow,
    /// More frames than the FIFO holds: the bus returned nonsense.
    FifoCount(u16),
    /// A frame header this configuration never produces; the FIFO was flushed.
    FifoHeader(u8),
    /// INT1 keeps firing but no sample arrives.
    NoData,
    /// Invalid gyro samples for longer than the last rate may stand in.
    GyroInvalid,
}

pub struct Icm45686<SPI> {
    spi: SPI,
    /// What stands in for an invalid gyro sample: the rate of the samples without
    /// an invalid frame, low-passed so that a run doesn't hold on to one instant of
    /// a vibration. 1/16 of a 20-bit count.
    steady_gyro: Option<[i32; 3]>,
    /// Samples since the last one that went into it.
    steady_age: u32,
    empty_reads: u32,
}

type Res<T, SPI> = Result<T, Error<<SPI as embedded_hal::spi::ErrorType>::Error>>;

impl<SPI: SpiDevice> Icm45686<SPI> {
    pub const fn new(spi: SPI) -> Self {
        Self {
            spi,
            steady_gyro: None,
            steady_age: 0,
            empty_reads: 0,
        }
    }

    /// Reset and configure the chip, and check every setting. INT1 is live and
    /// the FIFO fills from here on.
    pub fn init(&mut self, delay: &mut impl DelayNs) -> Res<(), SPI> {
        self.reset(delay)?;

        // Everything before the sensors go on: most of these fields must not
        // change after that (16.6), and reading them back wouldn't show it.
        self.modify_ireg(delay, GYRO_SRC_CTRL, GYRO_SRC_MASK, GYRO_SRC_FILTERED)?;
        self.modify_ireg(delay, ACCEL_SRC_CTRL, ACCEL_SRC_MASK, ACCEL_SRC_FILTERED)?;

        self.write(GYRO_CONFIG0, MAX_RANGE_3200_HZ)?;
        self.write(ACCEL_CONFIG0, MAX_RANGE_3200_HZ)?;
        self.reset_fifo()?;
        // Every source off first, or INT1's polarity and mode don't change.
        self.write(INT1_CONFIG0, 0)?;
        self.write(INT1_CONFIG2, INT1_HIGH_LATCHED_PUSH_PULL)?;
        // Forget the reset itself.
        self.read(INT1_STATUS0)?;
        self.write(INT1_CONFIG0, INT_FIFO_THRESHOLD)?;
        self.write(PWR_MGMT0, PWR_LOW_NOISE)?;
        delay.delay_ms(SENSOR_START_MS);

        // Only the documented bits: another one may read as anything.
        for (reg, want, mask) in [
            (PWR_MGMT0, PWR_LOW_NOISE, 0x0F),
            (GYRO_CONFIG0, MAX_RANGE_3200_HZ, 0xFF),
            (ACCEL_CONFIG0, MAX_RANGE_3200_HZ, 0x7F),
            (FIFO_CONFIG0, FIFO_STOP_ON_FULL_8K, 0xFF),
            (FIFO_CONFIG3, FIFO_ACCEL_GYRO_ON, 0x0F),
            (INT1_CONFIG0, INT_FIFO_THRESHOLD, 0xFF),
            (INT1_CONFIG2, INT1_HIGH_LATCHED_PUSH_PULL, 0x07),
            (FIFO_THRESHOLD_LOW, FRAMES as u8, 0xFF),
            (FIFO_THRESHOLD_HIGH, 0, 0xFF),
            (FIFO_CONFIG2, FIFO_AT_LEAST, FIFO_AT_LEAST),
        ] {
            let got = self.read(reg)?;
            if got & mask != want {
                return Err(Error::Setting {
                    reg: reg.into(),
                    want,
                    got,
                });
            }
        }
        Ok(())
    }

    /// Reset the chip and leave both sensors off, so it stays quiet on a shared
    /// bus.
    pub fn sleep(&mut self, delay: &mut impl DelayNs) -> Res<(), SPI> {
        self.reset(delay)?;
        self.write(PWR_MGMT0, 0)?;
        match self.read(PWR_MGMT0)? {
            got if got & PWR_LOW_NOISE == 0 => Ok(()),
            got => Err(Error::Setting {
                reg: PWR_MGMT0.into(),
                want: 0,
                got,
            }),
        }
    }

    /// Drop everything in the FIFO and start it again. The time dropped is
    /// unknown, so the last rate may no longer stand in for an invalid one.
    pub fn reset_fifo(&mut self) -> Res<(), SPI> {
        self.steady_gyro = None;
        // Its other bits are reserved, and one is set: keep them.
        let config2 = self.read(FIFO_CONFIG2)?;
        // Only the FIFO bit: what goes into it can't change with the sensors on.
        self.write(FIFO_CONFIG3, FIFO_ACCEL_GYRO)?;
        self.write(FIFO_CONFIG0, FIFO_BYPASS_8K)?;
        self.write(FIFO_CONFIG2, config2 | FIFO_FLUSH | FIFO_AT_LEAST)?;
        // The bit clears when the flush is done, say iNav and ArduPilot. The
        // datasheet doesn't, so go on if it stays set.
        for _ in 0..FLUSH_POLLS {
            if self.read(FIFO_CONFIG2)? & FIFO_FLUSH == 0 {
                break;
            }
        }
        self.write(FIFO_THRESHOLD_LOW, FRAMES as u8)?;
        self.write(FIFO_THRESHOLD_HIGH, 0)?;
        self.write(FIFO_CONFIG0, FIFO_STOP_ON_FULL_8K)?;
        self.write(FIFO_CONFIG3, FIFO_ACCEL_GYRO_ON)
    }

    /// Release INT1 and take the oldest sample, with whether more are waiting.
    /// `None`: no whole sample is in the FIFO yet.
    pub fn read_sample(&mut self) -> Res<Option<(Sample, bool)>, SPI> {
        // Status first: a sample that arrives after this raises INT1 again.
        self.read(INT1_STATUS0)?;
        // The first read of the count can be stale (erratum AN-000364 2.2, as
        // cited by PX4): use the second.
        self.fifo_count()?;
        let count = self.fifo_count()?;
        if count > FIFO_FRAMES {
            return Err(Error::FifoCount(count));
        }
        if count >= FIFO_OVERFLOW_FRAMES {
            return Err(Error::FifoOverflow);
        }
        if count < FRAMES as u16 {
            self.empty_reads = self.empty_reads.saturating_add(1);
            return if self.empty_reads > MAX_EMPTY_READS {
                Err(Error::NoData)
            } else {
                Ok(None)
            };
        }

        let mut buf = [0u8; 1 + FRAMES * FRAME_BYTES];
        buf[0] = FIFO_DATA | READ;
        self.spi.transfer_in_place(&mut buf).map_err(Error::Bus)?;
        let (mut accel, mut gyro) = (Mean::default(), Mean::default());
        let mut temperature = 0;
        for f in buf[1..].as_chunks::<FRAME_BYTES>().0 {
            if f[0] & HEADER_MASK != HEADER_ACCEL_GYRO {
                // Out of step with the frames: only a flush realigns.
                self.reset_fifo()?;
                return Err(Error::FifoHeader(f[0]));
            }
            let axis = |i: usize| i16::from_le_bytes([f[1 + 2 * i], f[2 + 2 * i]]);
            accel.add([axis(0), axis(1), axis(2)]);
            gyro.add([axis(3), axis(4), axis(5)]);
            temperature = f[13] as i8;
        }
        self.empty_reads = 0;

        let invalid = accel.n.min(gyro.n) < FRAMES as i32;
        if gyro.n == FRAMES as i32 {
            let new = gyro.counts().map(|x| 16 * x);
            // A quarter of the way each time: 4 ms.
            self.steady_gyro = Some(match self.steady_gyro {
                Some(old) if self.steady_age == 0 => {
                    core::array::from_fn(|i| old[i] + (new[i] - old[i]) / 4)
                }
                _ => new,
            });
            self.steady_age = 0;
        } else {
            self.steady_age = self.steady_age.saturating_add(1);
        }
        let gyro = match self.steady_gyro {
            _ if gyro.n > 0 => gyro.counts(),
            Some(steady) if self.steady_age <= GYRO_HOLD_SAMPLES => steady.map(|x| (x + 8) >> 4),
            _ => return Err(Error::GyroInvalid),
        };
        Ok(Some((
            Sample {
                accel: (accel.n > 0).then(|| scaled(accel.counts(), ACCEL_SCALE)),
                gyro: Some(scaled(gyro, GYRO_SCALE)),
                invalid,
                // 8-bit in the frame: 0.5 °C steps about 25 °C.
                temperature_celsius: f32::from(temperature) / 2.0 + 25.0,
            },
            count >= 2 * FRAMES as u16,
        )))
    }

    fn reset(&mut self, delay: &mut impl DelayNs) -> Res<(), SPI> {
        let mut id = self.read(WHO_AM_I)?;
        for _ in 0..2 {
            if id != WHO_AM_I_ICM45686 {
                delay.delay_ms(1);
                id = self.read(WHO_AM_I)?;
            }
        }
        if id != WHO_AM_I_ICM45686 {
            let id_426xx = self.read(WHO_AM_I_426XX)?;
            return Err(Error::WrongChip { id, id_426xx });
        }
        self.write(REG_MISC2, SOFT_RESET)?;
        for _ in 0..RESET_POLLS {
            delay.delay_ms(1);
            if self.read(WHO_AM_I)? == WHO_AM_I_ICM45686 && self.read(REG_MISC2)? & SOFT_RESET == 0
            {
                return Ok(());
            }
        }
        Err(Error::Reset)
    }

    fn fifo_count(&mut self) -> Res<u16, SPI> {
        let mut buf = [FIFO_COUNT | READ, 0, 0];
        self.spi.transfer_in_place(&mut buf).map_err(Error::Bus)?;
        Ok(u16::from_le_bytes([buf[1], buf[2]]))
    }

    fn read(&mut self, reg: u8) -> Res<u8, SPI> {
        let mut buf = [reg | READ, 0];
        self.spi.transfer_in_place(&mut buf).map_err(Error::Bus)?;
        Ok(buf[1])
    }

    fn write(&mut self, reg: u8, value: u8) -> Res<(), SPI> {
        self.spi.write(&[reg, value]).map_err(Error::Bus)
    }

    fn read_ireg(&mut self, delay: &mut impl DelayNs, reg: u16) -> Res<u8, SPI> {
        let [hi, lo] = reg.to_be_bytes();
        self.spi.write(&[IREG_ADDR, hi, lo]).map_err(Error::Bus)?;
        delay.delay_us(IREG_GAP_US);
        let value = self.read(IREG_DATA)?;
        delay.delay_us(IREG_GAP_US);
        Ok(value)
    }

    /// Set the `mask` bits of an indirect register to `bits` and check them.
    fn modify_ireg(
        &mut self,
        delay: &mut impl DelayNs,
        reg: u16,
        mask: u8,
        bits: u8,
    ) -> Res<(), SPI> {
        let want = self.read_ireg(delay, reg)? & !mask | bits;
        let [hi, lo] = reg.to_be_bytes();
        self.spi
            .write(&[IREG_ADDR, hi, lo, want])
            .map_err(Error::Bus)?;
        delay.delay_us(IREG_GAP_US);
        let got = self.read_ireg(delay, reg)?;
        if got & mask == bits {
            Ok(())
        } else {
            Err(Error::Setting { reg, want, got })
        }
    }
}

/// The mean of one sensor over a sample's frames, without those the chip marked
/// invalid on any axis.
#[derive(Default)]
struct Mean {
    sum: [i32; 3],
    n: i32,
}

impl Mean {
    fn add(&mut self, v: [i16; 3]) {
        if !v.contains(&INVALID) {
            for (sum, x) in self.sum.iter_mut().zip(v) {
                *sum += i32::from(x);
            }
            self.n += 1;
        }
    }

    /// In 20-bit counts; only with a valid frame. Whole counts: the raw log stores
    /// them, and a replay must be exact.
    fn counts(&self) -> [i32; 3] {
        self.sum.map(|x| x * 16 / self.n)
    }
}

fn scaled(counts: [i32; 3], scale: f32) -> (f32, f32, f32) {
    let [x, y, z] = counts.map(|x| x as f32 * scale);
    (x, y, z)
}
