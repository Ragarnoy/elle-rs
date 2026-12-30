//! The registers this driver uses, from Bosch's datasheet BST-BMP581-DS004-13
//! (rev 1.13); section numbers are its.

/// SDO low; 0x47 with SDO high (5.6).
pub const ADDRESS: u8 = 0x46;

pub const CHIP_ID: u8 = 0x01;
pub const CHIP_ID_VALUE: u8 = 0x50;

/// Interrupt pin (7.5). For a pin that is not connected, 6.2 asks for the output
/// on, push-pull, at the lowest drive. Bit 0 (latched) stays as after a reset: it
/// may only change with every source off.
pub const INT_CONFIG: u8 = 0x14;
pub const INT_PIN_UNCONNECTED: u8 = 0b0000_1001;
/// Which events are reported (7.6). [`INT_STATUS`] shows a source only while it is
/// enabled here (4.7.1).
pub const INT_SOURCE: u8 = 0x15;
/// A new conversion is in the data registers.
pub const DATA_READY: u8 = 1 << 0;

/// Temperature then pressure, 24 bits each, low byte first (7.11 to 7.16). They read
/// 0x7F7F7F until the first conversion.
pub const TEMP_DATA: u8 = 0x1D;

/// Cleared by reading (7.21).
pub const INT_STATUS: u8 = 0x27;
/// The chip came out of a power-on or soft reset.
pub const POWER_ON_RESET: u8 = 1 << 4;
/// 7.22.
pub const STATUS: u8 = 0x28;
pub const NVM_READY: u8 = 1 << 1;
pub const NVM_ERROR: u8 = 1 << 2;

/// Compensation (bits 1:0, on after a reset) and, for each output, whether it is
/// taken after the IIR filter. **Before it, by default** (7.27).
pub const DSP_CONFIG: u8 = 0x30;
pub const COMPENSATED: u8 = 0b11;
pub const PRESSURE_DATA_FILTERED: u8 = 1 << 5;
/// Filter coefficients: pressure in bits 5:3, temperature in 2:0 (7.28; its text
/// gives both fields bit offset 0, the register map does not).
pub const DSP_IIR: u8 = 0x31;
pub const PRESSURE_IIR_COEF_3: u8 = 0b010 << 3;
/// Pressure on (bit 6), pressure oversampling (5:3), temperature oversampling (2:0),
/// both as powers of two (7.33).
pub const OSR_CONFIG: u8 = 0x36;
pub const OVERSAMPLING: u8 = 0b100 << 3;
pub const PRESSURE_ON: u8 = 1 << 6;
/// Deep standby off (bit 7), data rate (6:2), power mode (1:0). Reads back the mode
/// the chip is in (7.34).
pub const ODR_CONFIG: u8 = 0x37;
pub const DEEP_STANDBY_OFF: u8 = 1 << 7;
pub const ODR_50_HZ: u8 = 0x0F << 2;
pub const STANDBY: u8 = 0;
pub const NORMAL: u8 = 1;
/// The oversampling in use, laid out as [`OSR_CONFIG`]; the chip picks its own when
/// the rate can't be met, and clears bit 7 (7.35).
pub const OSR_EFF: u8 = 0x38;
pub const ODR_VALID: u8 = 1 << 7;
pub const OSR_EFF_RESERVED: u8 = 1 << 6;

pub const CMD: u8 = 0x7E;
/// Not acknowledged over I2C (7.36).
pub const SOFT_RESET: u8 = 0xB6;
