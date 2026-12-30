//! I2C0 on rev B, cleaned up after every transfer that failed or was cancelled.
//!
//! embassy-rp (rev 340bf1de) returns from a refused write as soon as it sees the
//! refusal, before the stop condition is on the wire. The controller's "stop seen"
//! flag is then set later, nothing clears it, and the next transfer takes it for its
//! own and returns early. A transfer cancelled by a timeout likewise leaves an abort
//! that fails the next one. Rev A ends all I2C at the first error, so it never gets
//! there. Rev B goes on with the other sensor, and the BMP581 refuses its reset
//! command every time.

use embassy_rp::i2c::{Error, I2c};
use embassy_rp::mode::Async;
use embassy_rp::pac;
use embassy_time::Timer;
use embedded_hal_async::i2c::{ErrorType, I2c as I2cBus, Operation};

/// Longer than an aborted transfer still needs to put its stop on the wire: one
/// byte, 25 µs at 400 kHz.
const SETTLE_US: u64 = 200;

pub struct CleanI2c {
    i2c: I2c<'static, Async>,
    /// The last transfer didn't end well. Set before each one, so a cancelled
    /// transfer leaves it set.
    dirty: bool,
}

impl CleanI2c {
    /// `i2c` must be on I2C0.
    pub fn new(i2c: I2c<'static, Async>) -> Self {
        Self { i2c, dirty: false }
    }

    async fn begin(&mut self) {
        if self.dirty {
            Timer::after_micros(SETTLE_US).await;
            // Reading it clears every latched flag and the abort reason.
            let _ = pac::I2C0.ic_clr_intr().read();
        }
        self.dirty = true;
    }

    fn end(&mut self, result: Result<(), Error>) -> Result<(), Error> {
        self.dirty = result.is_err();
        result
    }
}

impl ErrorType for CleanI2c {
    type Error = Error;
}

impl I2cBus for CleanI2c {
    async fn read(&mut self, address: u8, read: &mut [u8]) -> Result<(), Error> {
        self.begin().await;
        let r = self.i2c.read(address, read).await;
        self.end(r)
    }

    async fn write(&mut self, address: u8, write: &[u8]) -> Result<(), Error> {
        self.begin().await;
        let r = self.i2c.write(address, write).await;
        self.end(r)
    }

    async fn write_read(
        &mut self,
        address: u8,
        write: &[u8],
        read: &mut [u8],
    ) -> Result<(), Error> {
        self.begin().await;
        let r = self.i2c.write_read(address, write, read).await;
        self.end(r)
    }

    async fn transaction(
        &mut self,
        address: u8,
        operations: &mut [Operation<'_>],
    ) -> Result<(), Error> {
        self.begin().await;
        let r = I2cBus::transaction(&mut self.i2c, address, operations).await;
        self.end(r)
    }
}
