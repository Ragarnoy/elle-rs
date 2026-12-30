//! The driver against a simulated chip that follows the datasheet's rules
//! (BST-BMP581-DS004-13), the unhelpful ones included.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::future::Future;
use std::pin::pin;
use std::rc::Rc;
use std::task::{Context, Poll, Waker};

use bmp581::{Bmp581, Error, MAX_EMPTY_READS, RATE_HZ, Sample};
use embedded_hal::i2c::{ErrorKind, ErrorType, NoAcknowledgeSource, Operation};
use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

/// Nothing in these tests ever waits.
fn block_on<F: Future>(f: F) -> F::Output {
    match pin!(f).poll(&mut Context::from_waker(Waker::noop())) {
        Poll::Ready(v) => v,
        Poll::Pending => panic!("the driver waited on something that never comes"),
    }
}

/// 20 °C and 1000 hPa.
const TEMP: i32 = 20 << 16;
const PRESSURE: i32 = 100_000 << 6;
const EMPTY: i32 = 0x7F_7F7F;

struct Chip {
    regs: BTreeMap<u8, u8>,
    /// Temperature and pressure in the data registers.
    data: (i32, i32),
    /// What it measures; the second pressure is the one after the filter.
    input: (i32, i32, i32),
    now_us: u64,
    /// Until then it answers nothing.
    busy_until: u64,
    /// End of the running or next conversion.
    next: Option<u64>,
    in_standby_from: u64,
    absent: bool,
    /// Registers whose writes are lost, and forced contents.
    stuck: Vec<u8>,
    forced: BTreeMap<u8, u8>,
    ignores_reset: bool,
    stopped: bool,
    writes: Vec<(u8, u8)>,
    bursts: Vec<(u8, usize)>,
    /// Flips this bit of this byte in the next data burst.
    flip: Option<(usize, u8)>,
    /// Added to the pressure at each conversion.
    step: i32,
}

impl Chip {
    fn new() -> Self {
        let mut c = Self {
            regs: BTreeMap::new(),
            data: (EMPTY, EMPTY),
            input: (TEMP, PRESSURE + 6400, PRESSURE),
            now_us: 0,
            busy_until: 2_000,
            next: None,
            in_standby_from: 0,
            absent: false,
            stuck: vec![],
            forced: BTreeMap::new(),
            ignores_reset: false,
            stopped: false,
            writes: vec![],
            bursts: vec![],
            flip: None,
            step: 0,
        };
        c.reset();
        c
    }
    fn reset(&mut self) {
        self.regs = BTreeMap::from([
            (0x01, 0x50),
            (0x02, 0x32),
            (0x13, 0x30),
            (0x14, 0x35),
            (0x27, 0x10),
            (0x28, 0x02),
            (0x30, 0x03),
            (0x37, 0x70),
        ]);
        self.data = (EMPTY, EMPTY);
        self.next = None;
        self.in_standby_from = 0;
        self.busy_until = self.now_us + 2_000;
    }
    fn reg(&self, r: u8) -> u8 {
        let v = self.regs.get(&r).copied().unwrap_or(0);
        self.forced.get(&r).copied().unwrap_or(v)
    }
    fn mode(&self) -> u8 {
        self.reg(0x37) & 3
    }
    fn conversion_us(&self) -> u64 {
        let osr = self.reg(0x38);
        let p = [1.0, 1.7, 2.9, 5.4, 10.4, 20.4, 40.4, 80.4][usize::from(osr >> 3 & 7)];
        let t = [1.0, 1.1, 1.5, 2.1, 3.3, 5.8, 10.8, 20.8][usize::from(osr & 7)];
        ((p + t) * 1050.0) as u64
    }
    fn advance(&mut self, us: u64) {
        self.now_us += us;
        while let Some(at) = self.next.filter(|at| *at <= self.now_us && !self.stopped) {
            self.input.2 += self.step;
            let (t, raw, filtered) = self.input;
            let p = if self.reg(0x30) & 1 << 5 != 0 {
                filtered
            } else {
                raw
            };
            self.data.0 = t;
            // Temperature only, unless told otherwise (4.4.1).
            if self.reg(0x36) & 1 << 6 != 0 {
                self.data.1 = p;
            }
            // Only an enabled source has a status (4.7.1).
            if self.reg(0x15) & 1 != 0 {
                *self.regs.entry(0x27).or_default() |= 1;
            }
            assert_eq!(self.reg(0x37) >> 2 & 0x1F, 0x0F, "only 50 Hz is simulated");
            self.next = Some(at + 20_000);
        }
    }
    fn write(&mut self, r: u8, v: u8) {
        self.writes.push((r, v));
        if self.stuck.contains(&r) {
            return;
        }
        let standby = self.mode() == 0;
        let reached = standby && self.now_us >= self.in_standby_from;
        match r {
            0x14 => {
                assert!(
                    (v ^ self.reg(r)) & 1 == 0 || self.reg(0x15) == 0,
                    "latched or pulsed changed with a source on (4.7.3.2)"
                );
                self.regs.insert(r, v);
            }
            0x15 => _ = self.regs.insert(r, v & 0x0F),
            // Lost before standby is reached (4.3.8).
            0x30 if reached => _ = self.regs.insert(r, v),
            0x31 if reached => _ = self.regs.insert(r, v & 0x3F),
            0x30 | 0x31 => {}
            0x36 => _ = self.regs.insert(r, v & 0x7F),
            0x37 => {
                if v & 3 == 0 {
                    self.regs.insert(r, v);
                    self.next = None;
                    self.in_standby_from = self.now_us + 2_500;
                } else {
                    assert!(standby, "modes change through standby (4.3)");
                    assert!(
                        self.now_us >= self.in_standby_from,
                        "started before standby was reached (4.3.7)"
                    );
                    self.regs.insert(r, v);
                    // Table 7: at ×1 temperature, 50 Hz allows up to ×16.
                    let osr = self.reg(0x36);
                    let valid = osr >> 3 & 7 <= 4 && osr & 7 <= 4;
                    let eff = if valid { 0x80 | osr & 0x3F } else { 0b001_001 };
                    self.regs.insert(0x38, eff);
                    self.next = Some(self.now_us + 3_000 + self.conversion_us());
                }
            }
            0x7E if v == 0xB6 => {
                if !self.ignores_reset {
                    self.reset();
                }
            }
            _ => panic!("write to {r:#x}"),
        }
    }
    fn read(&mut self, start: u8, buf: &mut [u8]) {
        self.bursts.push((start, buf.len()));
        // Shadowed for the whole burst (4.5.1).
        let (t, p) = (self.data.0.to_le_bytes(), self.data.1.to_le_bytes());
        for (r, b) in (start..).zip(buf.iter_mut()) {
            *b = match r {
                0x1D..=0x1F => t[usize::from(r - 0x1D)],
                0x20..=0x22 => p[usize::from(r - 0x20)],
                _ => self.reg(r),
            };
            if r == 0x27 {
                self.regs.insert(0x27, 0);
            }
        }
        if start == 0x1D
            && let Some((byte, bit)) = self.flip.take()
        {
            buf[byte] ^= 1 << bit;
        }
    }
}

#[derive(Clone)]
struct Bus(Rc<RefCell<Chip>>);

impl ErrorType for Bus {
    type Error = ErrorKind;
}

const NACK: ErrorKind = ErrorKind::NoAcknowledge(NoAcknowledgeSource::Unknown);

impl I2c for Bus {
    async fn transaction(&mut self, addr: u8, ops: &mut [Operation<'_>]) -> Result<(), ErrorKind> {
        let mut c = self.0.borrow_mut();
        let bytes: usize = ops
            .iter()
            .map(|o| match o {
                Operation::Read(b) => b.len() + 1,
                Operation::Write(b) => b.len() + 1,
            })
            .sum();
        if addr != 0x46 || c.absent || c.now_us < c.busy_until {
            c.advance(25);
            return Err(NACK);
        }
        let mut result = Ok(());
        match ops {
            [Operation::Write(w)] => {
                c.write(w[0], w[1]);
                // The one write it never acknowledges (7.36).
                if **w == [0x7E, 0xB6] {
                    result = Err(NACK);
                }
            }
            [Operation::Write(w), Operation::Read(r)] => {
                assert_eq!(w.len(), 1);
                c.read(w[0], r);
            }
            _ => panic!("unexpected transfer"),
        }
        // 9 bits a byte at 400 kHz.
        c.advance(bytes as u64 * 23);
        result
    }
}

struct Delay(Rc<RefCell<Chip>>);

impl DelayNs for Delay {
    async fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().advance(u64::from(ns) / 1000);
    }
}

type Shared = Rc<RefCell<Chip>>;

fn chip() -> Shared {
    Rc::new(RefCell::new(Chip::new()))
}

fn init(c: &Shared) -> Result<Bmp581<Bus>, Error<ErrorKind>> {
    block_on(Bmp581::init(Bus(c.clone()), &mut Delay(c.clone())))
}

/// 20 reads a second, as the firmware.
fn read(d: &mut Bmp581<Bus>, c: &Shared) -> Result<Option<Sample>, Error<ErrorKind>> {
    c.borrow_mut().advance(50_000);
    block_on(d.read())
}

fn setting(c: &Shared) -> Error<ErrorKind> {
    match init(c) {
        Err(e @ Error::Setting { .. }) => e,
        other => panic!("{:?}", other.err()),
    }
}

#[test]
fn starts_and_reads_the_filtered_pressure() {
    let c = chip();
    let mut d = init(&c).unwrap();
    for _ in 0..100 {
        let s = read(&mut d, &c).unwrap().unwrap();
        assert_eq!((s.pressure_pa, s.temperature_c), (100_000.0, 20.0));
    }
}

/// The register contents worked out by hand from chapter 7.
#[test]
fn settings_are_as_intended() {
    let c = chip();
    init(&c).unwrap();
    let c = c.borrow();
    let got = [0x14, 0x15, 0x18, 0x30, 0x31, 0x36, 0x37, 0x38].map(|r| c.reg(r));
    assert_eq!(got, [0x09, 0x01, 0x00, 0x23, 0x10, 0x60, 0xBD, 0xA0]);
}

#[test]
fn is_quick_enough_for_its_start_up_timeout() {
    let c = chip();
    init(&c).unwrap();
    assert!(c.borrow().now_us < 60_000, "{} µs", c.borrow().now_us);
}

/// The controller restarts, the barometer keeps running.
#[test]
fn starts_again_from_a_running_chip() {
    let c = chip();
    init(&c).unwrap();
    c.borrow_mut().advance(123_456);
    let mut d = init(&c).unwrap();
    assert!(read(&mut d, &c).unwrap().is_some());
}

#[test]
fn a_conversion_is_returned_once() {
    let c = chip();
    let mut d = init(&c).unwrap();
    assert!(read(&mut d, &c).unwrap().is_some());
    assert_eq!(block_on(d.read()), Ok(None));
    c.borrow_mut().advance(21_000);
    assert!(block_on(d.read()).unwrap().is_some());
}

/// At any phase between reads and conversions, 20 reads a second find a new one,
/// except the few where it ends between the two reads of the data; never twice in
/// a row. The pressure changes with every conversion.
#[test]
fn few_reads_come_up_empty_at_the_firmware_rate() {
    let (mut reads, mut empty) = (0, 0);
    for phase in (0..20_000).step_by(37) {
        let c = chip();
        c.borrow_mut().step = 64;
        let mut d = init(&c).unwrap();
        c.borrow_mut().advance(phase);
        let mut last_empty = false;
        for _ in 0..4 {
            let none = read(&mut d, &c).unwrap().is_none();
            assert!(!(none && last_empty), "{phase}");
            last_empty = none;
            reads += 1;
            empty += u32::from(none);
        }
    }
    assert!((1..reads / 50).contains(&empty), "{empty} of {reads}");
    assert!(RATE_HZ * 9 / 10 >= 2 * 20);
}

/// The six bytes in one burst (4.5.1), and never the status after the data.
#[test]
fn data_comes_in_whole_bursts_after_the_status() {
    let c = chip();
    let mut d = init(&c).unwrap();
    c.borrow_mut().bursts.clear();
    read(&mut d, &c).unwrap().unwrap();
    assert_eq!(c.borrow().bursts, [(0x27, 1), (0x1D, 6), (0x1D, 6)]);
}

#[test]
fn negative_temperature() {
    let c = chip();
    let mut d = init(&c).unwrap();
    c.borrow_mut().input.0 = -10 * 65_536 - 32_768;
    assert_eq!(read(&mut d, &c).unwrap().unwrap().temperature_c, -10.5);
}

/// A supply dip: idle, default settings, and still answering.
#[test]
fn a_chip_that_reset_itself_is_noticed_at_once_and_can_be_restarted() {
    let c = chip();
    let mut d = init(&c).unwrap();
    read(&mut d, &c).unwrap().unwrap();
    c.borrow_mut().reset();
    assert_eq!(read(&mut d, &c), Err(Error::ChipReset));
    let mut d = init(&c).unwrap();
    assert!(read(&mut d, &c).unwrap().is_some());
}

#[test]
fn a_chip_that_stops_converting_is_noticed() {
    let c = chip();
    let mut d = init(&c).unwrap();
    read(&mut d, &c).unwrap().unwrap();
    c.borrow_mut().stopped = true;
    c.borrow_mut().regs.insert(0x27, 0);
    for _ in 1..MAX_EMPTY_READS {
        assert_eq!(read(&mut d, &c), Ok(None));
    }
    assert_eq!(read(&mut d, &c), Err(Error::NoData));
}

/// Nothing outside the chip's range is passed on, and one such value is not a fault.
/// I2C has no checksum: a flipped bit is only seen by reading twice.
#[test]
fn a_corrupted_read_is_left_out() {
    let c = chip();
    let mut d = init(&c).unwrap();
    for byte in 0..6 {
        for bit in 0..8 {
            c.borrow_mut().flip = Some((byte, bit));
            assert_eq!(read(&mut d, &c), Ok(None), "byte {byte} bit {bit}");
            assert!(read(&mut d, &c).unwrap().is_some());
        }
    }
}

#[test]
fn implausible_pressure_is_left_out() {
    let c = chip();
    let mut d = init(&c).unwrap();
    for bad in [EMPTY, 0, -6400, 29_999 << 6, 125_001 << 6] {
        c.borrow_mut().input.2 = bad;
        for _ in 1..MAX_EMPTY_READS {
            assert_eq!(read(&mut d, &c), Ok(None), "{bad}");
        }
        c.borrow_mut().input.2 = PRESSURE;
        assert!(read(&mut d, &c).unwrap().is_some());
    }
}

#[test]
fn faults_at_the_start_are_told_apart() {
    let c = chip();
    c.borrow_mut().absent = true;
    assert_eq!(init(&c).err(), Some(Error::Bus(NACK)));

    let c = chip();
    c.borrow_mut().forced.insert(0x01, 0x51); // BMP585
    assert_eq!(init(&c).err(), Some(Error::ChipId(0x51)));

    for status in [0x00, 0x06] {
        let c = chip();
        c.borrow_mut().forced.insert(0x28, status);
        assert_eq!(init(&c).err(), Some(Error::Memory(status)));
    }

    // Power-on set the flag too: only the soft reset's own counts.
    let c = chip();
    c.borrow_mut().ignores_reset = true;
    assert_eq!(init(&c).err(), Some(Error::NoReset));

    let c = chip();
    c.borrow_mut().stopped = true;
    assert_eq!(init(&c).err(), Some(Error::NoData));
}

#[test]
fn every_setting_is_verified() {
    for reg in [0x14, 0x15, 0x30, 0x31, 0x36, 0x37] {
        let c = chip();
        c.borrow_mut().stuck.push(reg);
        let Error::Setting { reg: named, .. } = setting(&c) else {
            unreachable!()
        };
        assert_eq!(named, reg);
    }
    // The chip fell back to its own oversampling.
    let c = chip();
    c.borrow_mut().forced.insert(0x38, 0b001_001);
    assert_eq!(
        setting(&c),
        Error::Setting {
            reg: 0x38,
            expected: 0xA0,
            read: 0x09
        }
    );
}

/// The BMP390 driver's own test value, and the standard atmosphere.
#[test]
fn altitude() {
    let at = |pressure_pa| {
        Sample {
            pressure_pa,
            temperature_c: 15.0,
        }
        .altitude_m()
    };
    assert!(at(101_325.0).abs() < 0.01);
    assert!((at(89_874.6) - 1000.0).abs() < 1.0);
    // What an unstarted chip would show.
    assert!((at(130_558.0) + 2_190.0).abs() < 5.0);
}
