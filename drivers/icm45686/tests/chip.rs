//! The driver against a simulated ICM-45686: registers with their reset
//! values, indirect access, the FIFO and the latched INT1, as TDK's datasheet
//! (DS-000577) describes them. These tests prove the driver follows it, not that
//! it describes the silicon. Addresses and bits are literals here, so
//! a typo in the driver's constants can't be on both sides.

use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::rc::Rc;

use embedded_hal::delay::DelayNs;
use embedded_hal::spi::{ErrorKind, ErrorType, Operation, SpiDevice};
use icm45686::{Error, Icm45686, RATE_HZ, Sample};

#[derive(Default)]
struct Chip {
    id: u8,
    id_426xx: u8,
    regs: HashMap<u8, u8>,
    iregs: HashMap<u16, u8>,
    ireg_addr: u16,
    /// ns since the last indirect access.
    since_ireg: u64,
    fifo: VecDeque<[u8; 16]>,
    /// What the first of two count reads returns.
    stale_count: Option<u16>,
    count_reads: u32,
    count_override: Option<u16>,
    int1: bool,
    reset_done: bool,
    /// The threshold interrupt follows the FIFO level, instead of firing on each
    /// frame written. The datasheet doesn't say which.
    level_int: bool,
    /// Writes to these registers don't stick.
    stuck: Vec<u16>,
    writes: Vec<(u16, u8)>,
    now_ns: u64,
    started_at: Option<u64>,
    bus_dead: bool,
    reset_hangs: bool,
    /// Threshold in effect: taken over when the high byte is written.
    threshold: usize,
    /// Until then the identity and every other register read as 0.
    busy_until: u64,
    /// A sample arrives right after the count has been read.
    late_sample: bool,
    /// Reads of 0x20 until a flush is done.
    flushing: u32,
}

impl Chip {
    fn new() -> Self {
        let mut c = Self {
            id: 0xE9,
            since_ireg: u64::MAX / 2,
            ..Self::default()
        };
        c.reset();
        c
    }
    fn reset(&mut self) {
        self.regs.clear();
        self.iregs.clear();
        for (reg, value) in [
            (0x16, 0x80),
            (0x18, 0x04),
            (0x1B, 0x06),
            (0x1C, 0x06),
            (0x20, 0x20),
            (0x7F, 0x01),
        ] {
            self.regs.insert(reg, value);
        }
        self.iregs.insert(0xA4A6, 0x1B);
        self.iregs.insert(0xA57B, 0x14);
        // Reset done is flagged on INT1.
        self.reset_done = true;
        self.fifo.clear();
        self.int1 = false;
        self.threshold = 0;
        self.started_at = None;
    }
    fn reg(&self, r: u8) -> u8 {
        self.regs.get(&r).copied().unwrap_or(0)
    }
    /// 16.6: with a sensor on, only fields marked "on-the-fly" may change.
    fn on_the_fly(&self, reg: u16, old: u8, new: u8) {
        let allowed = match reg {
            0x10 | 0x14 | 0x16 | 0x17 | 0x1B..=0x1F | 0x7F => 0xFF,
            0x18 => 0x03,
            0x20 => 0x80,
            0x21 => 0x01,
            _ => 0,
        };
        assert!(
            self.started_at.is_none() || (old ^ new) & !allowed == 0,
            "{reg:#x}: {old:#x} to {new:#x} with the sensors on"
        );
    }
    fn write(&mut self, r: u8, v: u8) {
        self.on_the_fly(r.into(), self.reg(r), v);
        self.writes.push((r.into(), v));
        if self.stuck.contains(&r.into()) {
            return;
        }
        match r {
            0x7F if v & 0x02 != 0 => {
                self.reset();
                self.busy_until = self.now_ns + 3_500_000;
                if self.reset_hangs {
                    self.regs.insert(r, v);
                }
            }
            0x20 => {
                let changed = (v ^ self.reg(r)) & 0x08 != 0;
                assert!(
                    !changed || self.bypass(),
                    "0x20 bit 3 changed outside bypass"
                );
                if v & 0x80 != 0 {
                    self.fifo.clear();
                    self.flushing = 5;
                }
                self.regs.insert(r, v & !0x80);
            }
            // Polarity and mode stay as they are while a source is enabled.
            0x18 if self.reg(0x16) != 0 || self.reg(0x17) != 0 => {
                self.regs.insert(r, v & 0x04 | self.reg(r) & 0x03);
            }
            0x21 => {
                assert!(
                    v & 1 == 0 || !self.bypass() || self.stuck.contains(&0x1D),
                    "writing to a FIFO in bypass"
                );
                self.regs.insert(r, v);
            }
            0x1F => {
                self.regs.insert(r, v);
                self.threshold = usize::from(self.reg(0x1E)) | usize::from(v) << 8;
            }
            0x1D => {
                let old = self.reg(r);
                assert!(v >> 6 == 0 || self.flushing == 0, "FIFO on during a flush");
                assert!(
                    v & 0x3F == old & 0x3F || old >> 6 == 0,
                    "FIFO depth changed outside bypass"
                );
                assert!(
                    v >> 6 != 0 || self.reg(0x21) & 1 == 0,
                    "bypass while the sensors write"
                );
                self.regs.insert(r, v);
            }
            0x10 => {
                self.started_at = (v == 0x0F).then_some(self.now_ns);
                self.regs.insert(r, v);
            }
            _ => {
                self.regs.insert(r, v);
            }
        }
    }
    fn bypass(&self) -> bool {
        self.reg(0x1D) >> 6 == 0
    }
    fn on(&self) -> bool {
        self.reg(0x21) == 0x07 && self.reg(0x1D) >> 6 == 2
    }
    /// Four equal frames: what the driver averages into one sample.
    fn sample(&mut self, accel: [i16; 3], gyro: [i16; 3], temp: i8) {
        for _ in 0..4 {
            self.frame(accel, gyro, temp);
        }
    }
    fn frame(&mut self, accel: [i16; 3], gyro: [i16; 3], temp: i8) {
        assert!(self.on(), "a sample needs a running FIFO");
        let mut f = [0u8; 16];
        f[0] = 0b0110_1000;
        for (i, v) in accel.iter().chain(&gyro).enumerate() {
            f[1 + 2 * i..3 + 2 * i].copy_from_slice(&v.to_le_bytes());
        }
        f[13] = temp as u8;
        self.fifo.push_back(f);
        self.int1 |= self.threshold();
    }
    fn threshold(&self) -> bool {
        self.reg(0x16) & 0x02 != 0
            && self.reg(0x20) & 0x08 != 0
            && self.threshold > 0
            && self.fifo.len() >= self.threshold
    }
    fn ireg_gap_ok(&mut self) {
        assert!(
            self.now_ns.saturating_sub(self.since_ireg) >= 4000 || self.since_ireg > self.now_ns,
            "indirect accesses less than 4 us apart"
        );
        self.since_ireg = self.now_ns;
    }
    fn transfer(&mut self, buf: &mut [u8]) {
        if self.bus_dead {
            buf.fill(0xFF);
            return;
        }
        let reg = buf[0] & 0x7F;
        if buf[0] & 0x80 == 0 {
            if reg == 0x7C {
                self.ireg_gap_ok();
                self.ireg_addr = u16::from_be_bytes([buf[1], buf[2]]);
                if let Some(&v) = buf.get(3) {
                    let old = self.iregs.get(&self.ireg_addr).copied().unwrap_or(0);
                    self.on_the_fly(self.ireg_addr, old, v);
                    self.writes.push((self.ireg_addr, v));
                    if !self.stuck.contains(&self.ireg_addr) {
                        self.iregs.insert(self.ireg_addr, v);
                    }
                }
            } else {
                assert_eq!(buf.len(), 2);
                self.write(reg, buf[1]);
            }
            return;
        }
        if self.now_ns < self.busy_until {
            assert!(
                self.busy_until - self.now_ns <= 2_500_000,
                "read within 1 ms of a reset"
            );
            buf[1..].fill(0);
            return;
        }
        match reg {
            0x72 => buf[1] = self.id,
            0x75 => buf[1] = self.id_426xx,
            0x7E => {
                self.ireg_gap_ok();
                buf[1] = self.iregs.get(&self.ireg_addr).copied().unwrap_or(0);
            }
            0x20 => {
                buf[1] = self.reg(0x20) | u8::from(self.flushing > 0) << 7;
                self.flushing = self.flushing.saturating_sub(1);
            }
            0x19 => {
                buf[1] = u8::from(self.int1) << 1 | u8::from(self.reset_done) << 7;
                self.reset_done = false;
                self.int1 = self.level_int && self.threshold();
            }
            0x12 => {
                self.count_reads += 1;
                let real = self.count_override.unwrap_or(self.fifo.len() as u16);
                let n = match self.stale_count {
                    Some(old) if self.count_reads % 2 == 1 => old,
                    _ => real,
                };
                buf[1..3].copy_from_slice(&n.to_le_bytes());
                if self.late_sample && self.count_reads.is_multiple_of(2) {
                    self.late_sample = false;
                    self.sample([7, 0, 0], [0; 3], 0);
                }
            }
            0x14 => {
                for out in buf[1..].chunks_mut(16) {
                    // An empty FIFO reads as the register's reset value.
                    let f = self.fifo.pop_front().unwrap_or([0x7F; 16]);
                    out.copy_from_slice(&f);
                }
            }
            r => buf[1] = self.reg(r),
        }
    }
}

#[derive(Clone)]
struct Bus(Rc<RefCell<Chip>>);
impl ErrorType for Bus {
    type Error = ErrorKind;
}
impl SpiDevice for Bus {
    fn transaction(&mut self, ops: &mut [Operation<'_, u8>]) -> Result<(), ErrorKind> {
        assert_eq!(ops.len(), 1, "one operation per chip select");
        match &mut ops[0] {
            Operation::TransferInPlace(b) => self.0.borrow_mut().transfer(b),
            Operation::Write(b) => self.0.borrow_mut().transfer(&mut b.to_vec()),
            _ => unreachable!(),
        }
        Ok(())
    }
}
impl DelayNs for Bus {
    fn delay_ns(&mut self, ns: u32) {
        self.0.borrow_mut().now_ns += u64::from(ns);
    }
}

type Driver = Icm45686<Bus>;

fn with(chip: Chip) -> (Driver, Bus) {
    let bus = Bus(Rc::new(RefCell::new(chip)));
    (Icm45686::new(bus.clone()), bus)
}
fn ready() -> (Driver, Bus) {
    let (mut d, mut bus) = with(Chip::new());
    d.init(&mut bus).unwrap();
    (d, bus)
}
fn close(a: (f32, f32, f32), b: (f32, f32, f32)) {
    for (x, y) in [(a.0, b.0), (a.1, b.1), (a.2, b.2)] {
        assert!((x - y).abs() < 1e-3, "{a:?} != {b:?}");
    }
}
fn one(d: &mut Driver) -> Sample {
    d.read_sample().unwrap().expect("a sample").0
}

#[test]
fn init_leaves_3200_hz_filtered_with_int1_push_pull() {
    let (_, bus) = ready();
    let c = bus.0.borrow();
    assert_eq!(c.reg(0x10), 0x0F, "both sensors in low noise");
    assert_eq!(
        (c.reg(0x1B), c.reg(0x1C)),
        (0x04, 0x04),
        "3.2 kHz, 32 g, 4000 dps"
    );
    assert_eq!(c.reg(0x1D), 0x9F, "8 KB, stop on full");
    assert_eq!((c.reg(0x21), c.reg(0x22)), (0x07, 0x00));
    assert_eq!((c.reg(0x16), c.reg(0x18)), (0x02, 0x03));
    assert_eq!((c.reg(0x1E), c.reg(0x1F), c.reg(0x20)), (4, 0, 0x28));
    assert_eq!(c.iregs[&0xA4A6], 0b0101_1011, "filter on, other bits kept");
    assert_eq!(c.iregs[&0xA57B], 0b0001_0110, "filter on, other bits kept");
    assert_eq!(c.writes[0], (0x7F, 0x02), "reset first");
    assert!(!c.reset_done, "the reset's own flag is cleared");
    let started = c.started_at.unwrap();
    assert!(
        c.now_ns - started >= 60_000_000,
        "sensor start-up waited out"
    );
}

#[test]
fn every_setting_is_read_back() {
    for reg in [
        0x10, 0x1B, 0x1C, 0x1D, 0x21, 0x16, 0x18, 0x1E, 0x20, 0xA4A6, 0xA57B,
    ] {
        let mut chip = Chip::new();
        chip.stuck.push(reg);
        let (mut d, mut bus) = with(chip);
        match d.init(&mut bus) {
            Err(Error::Setting { reg: r, .. }) => assert_eq!(r, reg),
            other => panic!("{reg:#x}: {other:?}"),
        }
    }
}

/// 17.28 to 17.32. The reserved bit 5 of 0x20 is set after a reset and stays.
#[test]
fn the_fifo_restarts_in_the_documented_order() {
    let (mut d, bus) = ready();
    bus.0.borrow_mut().writes.clear();
    d.reset_fifo().unwrap();
    let want = [
        (0x21, 0x06),
        (0x1D, 0x1F),
        (0x20, 0xA8),
        (0x1E, 4),
        (0x1F, 0),
        (0x1D, 0x9F),
        (0x21, 0x07),
    ];
    assert_eq!(bus.0.borrow().writes, want);
}

#[test]
fn a_rev_a_imu_and_a_dead_bus_are_named() {
    let (mut d, mut bus) = with(Chip {
        id: 0,
        id_426xx: 0x44,
        ..Chip::new()
    });
    let wrong = |id, id_426xx| Err(Error::WrongChip { id, id_426xx });
    assert_eq!(d.init(&mut bus), wrong(0, 0x44));
    assert!(bus.0.borrow().writes.is_empty(), "nothing written to it");
    bus.0.borrow_mut().bus_dead = true;
    assert_eq!(d.init(&mut bus), wrong(0xFF, 0xFF));
}

#[test]
fn a_reset_that_never_ends_fails() {
    let (mut d, mut bus) = with(Chip {
        reset_hangs: true,
        ..Chip::new()
    });
    assert_eq!(d.init(&mut bus), Err(Error::Reset));
}

/// One marked axis at a time: catches a swapped axis, sensor or byte.
#[test]
fn axes_signs_and_scales() {
    let (mut d, bus) = ready();
    let g = 9.80665;
    let mut read = |a, w| {
        bus.0.borrow_mut().sample(a, w, 0);
        let s = one(&mut d);
        (s.accel.unwrap(), s.gyro.unwrap())
    };
    // 1024 LSB/g; 32768 LSB = 4000 dps.
    close(read([1024, 0, 0], [0; 3]).0, (g, 0.0, 0.0));
    close(read([0, -1024, 0], [0; 3]).0, (0.0, -g, 0.0));
    close(read([0, 0, 2048], [0; 3]).0, (0.0, 0.0, 2.0 * g));
    let w90 = 90f32.to_radians();
    let n = (90.0 * 32768.0 / 4000.0) as i16;
    let lsb = (4000.0f32 / 32768.0).to_radians();
    for (raw, i) in [([n, 0, 0], 0), ([0, n, 0], 1), ([0, 0, -n], 2)] {
        let w = read([0, 0, 1024], raw).1;
        let v = [w.0, w.1, w.2];
        for (j, x) in v.iter().enumerate() {
            let want = if j != i {
                0.0
            } else {
                w90.copysign(f32::from(raw[i]))
            };
            assert!((x - want).abs() <= lsb, "{v:?}");
        }
    }
    let full = read([32767, -32767, 1], [32767, -32767, 1]);
    assert!(full.0.0 > 313.7 && full.0.1 < -313.7 && full.1.0 > 69.8 && full.1.1 < -69.8);
}

#[test]
fn temperature_is_half_degrees_about_25() {
    let (mut d, bus) = ready();
    for (raw, want) in [(0, 25.0), (20, 35.0), (-70, -10.0)] {
        bus.0.borrow_mut().sample([0; 3], [0; 3], raw);
        assert_eq!(one(&mut d).temperature_celsius, want);
    }
}

#[test]
fn a_backlog_drains_in_order_and_releases_int1() {
    let (mut d, bus) = ready();
    for i in 1..=5 {
        bus.0.borrow_mut().sample([i, 0, 0], [0; 3], 0);
    }
    assert!(bus.0.borrow().int1);
    let mut x = vec![];
    loop {
        let (s, more) = d.read_sample().unwrap().unwrap();
        x.push((s.accel.unwrap().0 / 9.80665 * 1024.0).round() as i32);
        if !more {
            break;
        }
    }
    assert_eq!(x, [1, 2, 3, 4, 5]);
    assert!(!bus.0.borrow().int1);
    assert_eq!(d.read_sample(), Ok(None), "empty is not an error");
}

/// The IMU task's loop, for an interrupt that follows the FIFO level and one
/// that fires per frame: every sample is read at its own interrupt, and at most
/// one wake-up per sample finds nothing.
#[test]
fn every_sample_is_read_at_its_own_interrupt() {
    for level_int in [false, true] {
        let (mut d, bus) = ready();
        bus.0.borrow_mut().level_int = level_int;
        for i in 0..100 {
            bus.0.borrow_mut().sample([i, 0, 0], [0; 3], 0);
            let (mut read, mut empty) = (vec![], 0);
            while bus.0.borrow().int1 {
                match d.read_sample().unwrap() {
                    Some((s, more)) => {
                        assert!(!more);
                        read.push((s.accel.unwrap().0 / 9.80665 * 1024.0).round() as i16);
                    }
                    None => empty += 1,
                }
            }
            assert_eq!(read, [i]);
            assert!(empty <= 1, "{empty} empty wake-ups");
        }
    }
}

/// A sample that arrives while another is read must raise INT1 again, or it
/// waits for the next one.
#[test]
fn a_sample_during_a_read_keeps_int1_high() {
    let (mut d, bus) = ready();
    let mut c = bus.0.borrow_mut();
    c.sample([1, 0, 0], [0; 3], 0);
    c.count_reads = 0;
    c.late_sample = true;
    drop(c);
    assert!(!d.read_sample().unwrap().unwrap().1);
    assert!(bus.0.borrow().int1);
    one(&mut d);
}

#[test]
fn a_stale_first_count_is_ignored() {
    let (mut d, bus) = ready();
    // Stale zero: the sample must not wait. Stale two: no empty frame is read.
    for stale in [0, 2] {
        let mut c = bus.0.borrow_mut();
        c.stale_count = Some(stale);
        c.count_reads = 0;
        c.sample([1024, 0, 0], [0; 3], 0);
        drop(c);
        assert!(!d.read_sample().unwrap().unwrap().1);
    }
    assert_eq!(d.read_sample(), Ok(None));
}

#[test]
fn an_overflow_is_reported_and_a_flush_recovers() {
    let (mut d, bus) = ready();
    for _ in 0..119 {
        bus.0.borrow_mut().sample([0; 3], [0; 3], 0);
    }
    one(&mut d);
    for _ in 0..2 {
        bus.0.borrow_mut().sample([0; 3], [0; 3], 0);
    }
    assert_eq!(d.read_sample(), Err(Error::FifoOverflow));
    d.reset_fifo().unwrap();
    assert_eq!(d.read_sample(), Ok(None));
    bus.0.borrow_mut().sample([0; 3], [0; 3], 0);
    one(&mut d);
}

/// Frames beyond a whole sample wait for the rest of theirs.
#[test]
fn a_sample_is_the_mean_of_four_frames_in_order() {
    let (mut d, bus) = ready();
    for i in 1..=11 {
        assert_eq!(bus.0.borrow().int1, i > 4, "INT1 at the fourth frame");
        let v = 16 * i;
        bus.0.borrow_mut().frame([v, -v, 0], [0, v, -v], i as i8);
    }
    let lsb = |x: f32| (x / 9.80665 * 1024.0).round() as i32;
    for (mean, last, waiting) in [(40, 4, true), (104, 8, false)] {
        let (s, more) = d.read_sample().unwrap().unwrap();
        let a = s.accel.unwrap();
        assert_eq!((lsb(a.0), lsb(a.1), lsb(a.2)), (mean, -mean, 0));
        assert_eq!(s.temperature_celsius, 25.0 + last as f32 / 2.0);
        assert_eq!(more, waiting);
    }
    assert_eq!(d.read_sample(), Ok(None));
    bus.0.borrow_mut().frame([16 * 12, 0, 0], [0; 3], 0);
    assert!(bus.0.borrow().int1);
    assert_eq!(lsb(one(&mut d).accel.unwrap().0), (9 + 10 + 11 + 12) * 4);
}

/// Vibration near a multiple of 800 Hz must not read as a slow rotation: the
/// eagle's engines reach 789 Hz, which folds to 11 Hz.
#[test]
fn vibration_that_folds_into_the_control_band_is_removed() {
    let peak = |hz: f32| {
        let (mut d, bus) = ready();
        let mut max = 0f32;
        for i in 0..3200 {
            let t = i as f32 / 3200.0;
            let x = (core::f32::consts::TAU * hz * t).sin() * 8000.0;
            bus.0.borrow_mut().frame([0; 3], [x as i16, 0, 0], 0);
            if i % 4 == 3 {
                max = max.max(one(&mut d).gyro.unwrap().0.abs());
            }
        }
        max / (8000.0 * 4000.0 / 32768.0f32).to_radians()
    };
    for hz in [770.0, 789.0, 830.0, 1579.0, 1630.0, 2370.0, 2430.0] {
        assert!(peak(hz) < 0.045, "{hz} Hz: {}", peak(hz));
    }
    // What the aircraft does passes.
    assert!(peak(30.0) > 0.99);
}

#[test]
fn a_frame_marked_invalid_is_left_out_of_the_mean() {
    let (mut d, bus) = ready();
    let bad = [i16::MIN, 0, 0];
    for (a, w) in [
        ([1024, 0, 0], bad),
        (bad, [0, 0, 300]),
        ([2048, 0, 0], [0, 0, 600]),
        ([3072, 0, 0], bad),
    ] {
        bus.0.borrow_mut().frame(a, w, 0);
    }
    let s = one(&mut d);
    close(s.accel.unwrap(), (2.0 * 9.80665, 0.0, 0.0));
    let lsb = (4000.0f32 / 32768.0).to_radians();
    close(s.gyro.unwrap(), (0.0, 0.0, 450.0 * lsb));
}

/// The raw log stores samples as whole 20-bit counts; a replay needs the same
/// number back, also when a frame was left out.
#[test]
fn a_sample_is_a_whole_number_of_20_bit_counts() {
    let (mut d, bus) = ready();
    for frames in [
        [[5, 7, 1]; 4],
        [[5, 0, 0], [6, 0, 0], [6, 0, 0], [6, 0, 0]],
        [[5, 0, 0], [6, 0, 0], [6, 0, 0], [i16::MIN; 3]],
    ] {
        for a in frames {
            bus.0.borrow_mut().frame(a, [0; 3], 0);
        }
        let count = one(&mut d).accel.unwrap().0 / 9.80665 * 16384.0;
        assert!((count - count.round()).abs() < 1e-3, "{count}");
    }
}

#[test]
fn a_dead_bus_gives_errors_never_samples() {
    let (mut d, bus) = ready();
    bus.0.borrow_mut().bus_dead = true;
    for _ in 0..50 {
        assert_eq!(d.read_sample(), Err(Error::FifoCount(0xFFFF)));
    }
}

/// INT1 stuck high with nothing behind it (MISO low reads as an empty FIFO)
/// must become an error, or the IMU task would spin without ever yielding.
#[test]
fn a_silent_chip_becomes_an_error_until_it_answers() {
    let (mut d, bus) = ready();
    for _ in 0..10 {
        assert_eq!(d.read_sample(), Ok(None));
    }
    assert_eq!(d.read_sample(), Err(Error::NoData));
    assert_eq!(d.read_sample(), Err(Error::NoData));
    bus.0.borrow_mut().sample([0; 3], [0; 3], 0);
    one(&mut d);
    assert_eq!(d.read_sample(), Ok(None));
}

#[test]
fn a_misaligned_fifo_is_flushed() {
    let (mut d, bus) = ready();
    for bad in [
        0xFF,
        0x7F,
        0x00,
        0b1110_1000,
        0b0111_1000,
        0b0100_1000,
        0b0010_1000,
    ] {
        let mut c = bus.0.borrow_mut();
        c.sample([0; 3], [0; 3], 0);
        c.sample([0; 3], [0; 3], 0);
        // Any of the four frames, not only the first.
        c.fifo[usize::from(bad) % 4][0] = bad;
        drop(c);
        assert_eq!(d.read_sample(), Err(Error::FifoHeader(bad)));
        assert!(bus.0.borrow().fifo.is_empty() && bus.0.borrow().on());
    }
    // The rate-changed flags of the first frames after a start are not faults.
    bus.0.borrow_mut().sample([0; 3], [0; 3], 0);
    bus.0.borrow_mut().fifo[0][0] = 0b0110_1011;
    one(&mut d);
}

#[test]
fn an_invalid_accel_is_none_and_the_gyro_goes_on() {
    let (mut d, bus) = ready();
    for i in 0..3 {
        let mut a = [100i16; 3];
        a[i] = i16::MIN;
        bus.0.borrow_mut().sample(a, [10, 20, 30], 0);
        let s = one(&mut d);
        assert_eq!(s.accel, None);
        assert!(s.gyro.unwrap().0 > 0.0);
    }
}

#[test]
fn an_invalid_gyro_holds_the_last_rate_for_50_ms_only() {
    let (mut d, bus) = ready();
    let send = |g| bus.0.borrow_mut().sample([0, 0, 1024], g, 0);
    let bad = [5, i16::MIN, 5];
    send(bad);
    assert_eq!(
        d.read_sample(),
        Err(Error::GyroInvalid),
        "nothing to hold yet"
    );
    let mut good = None;
    for _ in 0..40 {
        send([1000, 0, -1000]);
        let s = one(&mut d);
        assert!(!s.invalid);
        good = s.gyro;
    }
    for _ in 0..RATE_HZ / 20 {
        send(bad);
        let s = one(&mut d);
        assert_eq!((s.gyro, s.invalid), (good, true));
    }
    for _ in 0..3 {
        send(bad);
        assert_eq!(d.read_sample(), Err(Error::GyroInvalid));
    }
    send([2000, 0, 0]);
    let s = one(&mut d);
    assert!(s.gyro.unwrap().0 > good.unwrap().0 && !s.invalid);
    send(bad);
    one(&mut d);
}

/// A run often starts as a motor does. What stands in for the gyro must be the
/// motion, not the vibration of that instant, wherever in a sample the run starts.
#[test]
fn a_held_rate_leaves_vibration_out() {
    for hz in [200.0f32, 789.0] {
        for phase in 0..16 {
            for valid_before in 0..4 {
                let (mut d, bus) = ready();
                for i in 0..160 {
                    let t = i as f32 / 3200.0 + phase as f32 / 16.0 / hz;
                    let x = 1000.0 + (core::f32::consts::TAU * hz * t).sin() * 400.0;
                    bus.0.borrow_mut().frame([0; 3], [x as i16, 0, 0], 0);
                    if i % 4 == 3 {
                        one(&mut d);
                    }
                }
                for _ in 0..valid_before {
                    bus.0.borrow_mut().frame([0; 3], [1400, 0, 0], 0);
                }
                for _ in valid_before..8 {
                    bus.0.borrow_mut().frame([0; 3], [i16::MIN; 3], 0);
                }
                if valid_before > 0 {
                    assert!(one(&mut d).invalid, "one bad frame is enough");
                } else {
                    one(&mut d);
                }
                let held = one(&mut d).gyro.unwrap().0 / (4000.0f32 / 32768.0).to_radians();
                assert!((held - 1000.0).abs() < 100.0, "{hz} Hz: {held}");
            }
        }
    }
}

/// Samples with a few valid frames don't extend the hold.
#[test]
fn the_hold_counts_from_the_last_whole_sample() {
    let (mut d, bus) = ready();
    bus.0.borrow_mut().sample([0; 3], [1000, 0, 0], 0);
    one(&mut d);
    for _ in 0..RATE_HZ / 40 {
        bus.0.borrow_mut().sample([0; 3], [i16::MIN; 3], 0);
        one(&mut d);
        bus.0.borrow_mut().frame([0; 3], [900, 0, 0], 0);
        for _ in 0..3 {
            bus.0.borrow_mut().frame([0; 3], [i16::MIN; 3], 0);
        }
        one(&mut d);
    }
    bus.0.borrow_mut().sample([0; 3], [i16::MIN; 3], 0);
    assert_eq!(d.read_sample(), Err(Error::GyroInvalid));
}

/// After a run, the rate from before it is out of date: start again.
#[test]
fn the_smoothed_rate_starts_again_after_a_run() {
    let (mut d, bus) = ready();
    let mut rate = None;
    for x in [1000, i16::MIN, 2000, i16::MIN] {
        bus.0.borrow_mut().sample([0; 3], [x, 0, 0], 0);
        rate = one(&mut d).gyro;
    }
    let held = rate.unwrap().0 / (4000.0f32 / 32768.0).to_radians();
    assert!((held - 2000.0).abs() < 1.0, "{held}");
}

/// After a flush nobody knows how old the last rate is.
#[test]
fn a_flush_ends_the_hold() {
    let (mut d, bus) = ready();
    bus.0.borrow_mut().sample([0; 3], [8192, 0, 0], 0);
    one(&mut d);
    d.reset_fifo().unwrap();
    bus.0.borrow_mut().sample([0; 3], [i16::MIN; 3], 0);
    assert_eq!(d.read_sample(), Err(Error::GyroInvalid));
}

#[test]
fn sleep_leaves_both_sensors_off() {
    let (mut d, mut bus) = ready();
    d.sleep(&mut bus).unwrap();
    let c = bus.0.borrow();
    assert_eq!((c.reg(0x10), c.reg(0x16), c.reg(0x21)), (0, 0x80, 0));
}
