//! Magnetometer (MMC5616WA) and barometer (BMP390; BMP581 on rev B) on I2C0, as
//! their own task on Core 1.
//!
//! These used to be blocking reads inside the 1 kHz IMU wake-up: ~250 µs each
//! at 400 kHz, a quarter of the IMU's 1 ms slot, during which it could not read
//! new samples. Here the bus is interrupt-driven: while bytes are on the wire
//! this task is suspended and the IMU task runs. Every operation is bounded by
//! a timeout, so a stuck bus disables both sensors instead of hanging Core 1.
//!
//! Outputs: raw counts to [`MAG`], offset-corrected field (sensor frame) to
//! [`MAG_FIELD`] for the AHRS, and [`BARO`]. Mag calibration runs here. Each
//! reading goes through a median-of-3 spike filter before calibration and the
//! health check (and, with the gate enforced, before fusion). [`elle_control::mag::MagHealth`] judges the corrected field and
//! reports when it turns implausible or stale (events 117/118); the AHRS only
//! stops fusing it when `elle_config::MAG_GATE_ENFORCED` is on (off for now).

use core::cell::Cell;

use defmt::{Debug2Format, info, warn};
use elle_control::mag::{CalStep, Calibration, Despike, MagChange, MagHealth};
#[cfg(feature = "board-rev-b")]
use elle_control::sensor_retry::Retry;
use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_rp::i2c::I2c;
use embassy_rp::mode::Async;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Instant, Ticker, with_timeout};
use mmc5616wa::asynch::Mmc5616waAsync;
use mmc5616wa::types::SelfTest;
use static_cell::StaticCell;

use super::{
    BARO, BaroReading, MAG, MAG_CAL_PROGRESS, MAG_CAL_RESULT_SIGNAL, MAG_CAL_START_SIGNAL,
    MAG_CALIBRATION_SIGNAL, MagReading,
};

/// Latest offset-corrected magnetic field in the sensor frame, for the AHRS.
/// `None` until the first reading and once the bus has failed (and, with
/// `MAG_GATE_ENFORCED`, while the field is judged implausible or stale): the
/// AHRS then runs 6-DOF instead of fusing a wrong or frozen vector. The IMU task applies the level-cal mount
/// when it fuses.
pub static MAG_FIELD: BlockingMutex<CriticalSectionRawMutex, Cell<Option<[f32; 3]>>> =
    BlockingMutex::new(Cell::new(None));

/// Rev B: the despiked field of a mag that has just come back, once. The IMU task
/// turns the heading to it; see `AttitudePipeline::align_heading`.
#[cfg(feature = "board-rev-b")]
pub static MAG_ALIGN: BlockingMutex<CriticalSectionRawMutex, Cell<Option<[f32; 3]>>> =
    BlockingMutex::new(Cell::new(None));

/// Readings of a mag that came back before it is used: enough for the spike filter.
#[cfg(feature = "board-rev-b")]
const MAG_RETURN_READINGS: u8 = 3;

const _: () = core::assert!(
    elle_config::MAG_COUNTS_PER_GAUSS == mmc5616wa::registers::COUNTS_PER_GAUSS,
    "elle_config::MAG_COUNTS_PER_GAUSS out of step with the driver"
);

/// At most one spike event (119) per this long.
const SPIKE_EVENT_INTERVAL: Duration = Duration::from_secs(10);

/// Longest a single register read or write may take. A 9-byte read is ~0.3 ms
/// at 400 kHz; anything near this bound means the bus is stuck.
const I2C_OP_TIMEOUT: Duration = Duration::from_millis(20);

/// The BMP581's read is three transfers. With one limit for all, a pause of Core 1
/// (a flash erase) longer than `I2C_OP_TIMEOUT` would look like a stuck bus.
#[cfg(feature = "board-rev-b")]
const BARO_READ_TIMEOUT: Duration = Duration::from_millis(60);

/// Baro read period (the loop period) and mag read period, from the intervals
/// the IMU used to count in its 1 kHz ticks.
const BARO_PERIOD_US: u64 = elle_config::BARO_READ_INTERVAL_TICKS as u64 * 1_000_000
    / elle_config::IMU_UPDATE_FREQUENCY_HZ as u64;
const MAG_PERIOD_US: u64 = elle_config::MAG_READ_INTERVAL_TICKS as u64 * 1_000_000
    / elle_config::IMU_UPDATE_FREQUENCY_HZ as u64;
const _: () = core::assert!(BARO_PERIOD_US > 0 && MAG_PERIOD_US >= BARO_PERIOD_US);

#[cfg(not(feature = "board-rev-b"))]
type I2c0 = I2c<'static, Async>;
#[cfg(feature = "board-rev-b")]
type I2c0 = super::clean_i2c::CleanI2c;
type Bus = Mutex<NoopRawMutex, I2c0>;
type Dev = I2cDevice<'static, NoopRawMutex, I2c0>;

#[cfg(not(feature = "board-rev-b"))]
type Baro = bmp390::Bmp390<Dev>;
#[cfg(feature = "board-rev-b")]
type Baro = bmp581::Bmp581<Dev>;

// There is a new conversion for every read, even with the chip's clock 10 % slow.
#[cfg(feature = "board-rev-b")]
const _: () = core::assert!(bmp581::RATE_HZ as u64 * 9 / 10 * BARO_PERIOD_US >= 2_000_000);

static BUS: StaticCell<Bus> = StaticCell::new();

/// Run the I2C sensors forever. Call from a Core 1 task.
pub async fn run(i2c: I2c<'static, Async>) -> ! {
    #[cfg(feature = "board-rev-b")]
    let i2c = super::clean_i2c::CleanI2c::new(i2c);
    let bus: &'static Bus = BUS.init(Mutex::new(i2c));

    let mut mag = Mmc5616waAsync::new_default(I2cDevice::new(bus));
    // Failed its self-test: not used, and not tried again, for this boot.
    #[cfg(feature = "board-rev-b")]
    let mut mag_broken = false;
    // Readings left before a mag that came back is used.
    #[cfg(feature = "board-rev-b")]
    let mut mag_returning: u8 = 0;
    let mut mag_ok = init_mag(
        &mut mag,
        #[cfg(feature = "board-rev-b")]
        true,
        #[cfg(feature = "board-rev-b")]
        &mut mag_broken,
    )
    .await;
    let mut baro = init_baro(
        bus,
        #[cfg(feature = "board-rev-b")]
        true,
    )
    .await;

    let mut mag_offset = [0.0f32; 3];
    let mut mag_cal: Option<Calibration> = None;
    let mut despike = Despike::new();
    let mut health = MagHealth::new();
    let mut spikes: u32 = 0;
    let mut last_spike_event: Option<Instant> = None;
    let mut prev_baro: Option<(f32, Instant)> = None;
    let mut vario_filtered = 0.0f32;
    let mut since_mag_us = MAG_PERIOD_US; // read the mag on the first pass
    #[cfg(feature = "board-rev-b")]
    let (mut mag_retry, mut baro_retry) = (Retry::new(), Retry::new());
    #[cfg(feature = "board-rev-b")]
    {
        let now = Instant::now().as_millis();
        if !mag_ok && !mag_broken {
            mag_retry.lost(now);
        }
        if baro.is_none() {
            baro_retry.lost(now);
        }
    }
    #[cfg(feature = "board-rev-b")]
    let mut last_pass = Instant::now();

    #[cfg(feature = "board-rev-b")]
    let armed = || super::ARMED.load(core::sync::atomic::Ordering::Relaxed);

    let mut ticker = Ticker::every(Duration::from_micros(BARO_PERIOD_US));
    loop {
        ticker.next().await;

        // After a stall (a flash write, a sensor being started) go on from here:
        // catching up on missed passes finds no new conversions.
        #[cfg(feature = "board-rev-b")]
        {
            if last_pass.elapsed().as_micros() > 2 * BARO_PERIOD_US {
                ticker.reset();
            }
            last_pass = Instant::now();
        }

        // A lost sensor is tried again: the mag only while disarmed (its heading
        // would jump under heading hold), the barometer at any time.
        #[cfg(feature = "board-rev-b")]
        {
            let now = Instant::now().as_millis();
            if mag_retry.due(now, !armed()) {
                if init_mag(&mut mag, false, &mut mag_broken).await {
                    mag_ok = true;
                    mag_returning = MAG_RETURN_READINGS;
                    mag_retry.back();
                    despike = Despike::new();
                    health = MagHealth::new();
                    since_mag_us = MAG_PERIOD_US;
                } else if mag_broken {
                    mag_retry.back();
                } else {
                    mag_retry.lost(Instant::now().as_millis());
                }
            }
            if baro_retry.due(now, true) {
                baro = init_baro(bus, false).await;
                if baro.is_some() {
                    baro_retry.back();
                    crate::elle_event!(info, crate::event::EVT_BARO_BACK, "BMP581: started again");
                } else {
                    baro_retry.lost(Instant::now().as_millis());
                }
            }
        }

        // Offsets loaded or cleared by Core 0, and calibration requests.
        if let Some((ox, oy, oz)) = MAG_CALIBRATION_SIGNAL.try_take() {
            mag_offset = [ox, oy, oz];
            health.reset();
            info!(
                "Core1: Mag cal offsets applied: ({}, {}, {})",
                ox as i32, oy as i32, oz as i32
            );
        }
        #[cfg(feature = "board-rev-b")]
        if !mag_ok && MAG_CAL_START_SIGNAL.try_take().is_some() {
            // Would otherwise start by itself when the mag comes back.
            warn!("Core1: Mag cal refused: no mag");
            MAG_CAL_RESULT_SIGNAL.signal(None);
        }
        if MAG_CAL_START_SIGNAL.try_take().is_some() {
            mag_cal = Some(Calibration::new());
            MAG_CAL_PROGRESS.store(0, core::sync::atomic::Ordering::Relaxed);
            info!("Core1: Mag calibration started — rotate board in all orientations");
        }

        let mut failed: Option<&str> = None;

        since_mag_us += BARO_PERIOD_US;
        if mag_ok && since_mag_us >= MAG_PERIOD_US {
            since_mag_us = 0;
            let started = Instant::now();
            let read = with_timeout(I2C_OP_TIMEOUT, mag.read_magnetic()).await;
            crate::timing::CORE1_LOAD.record_mag(started.elapsed().as_micros() as u32);
            match read {
                Ok(Ok(data)) => {
                    MAG.publish(MagReading {
                        x: data.x,
                        y: data.y,
                        z: data.z,
                    });
                    let raw = [data.x as f32, data.y as f32, data.z as f32];
                    let (reading, spike) = despike.push(raw);
                    if spike {
                        spikes += 1;
                        if last_spike_event.is_none_or(|t| t.elapsed() >= SPIKE_EVENT_INTERVAL) {
                            crate::elle_event!(
                                warn,
                                crate::event::EVT_MAG_SPIKES,
                                "MMC5616WA: {} spike(s) rejected, latest raw ({}, {}, {})",
                                spikes,
                                data.x,
                                data.y,
                                data.z
                            );
                            spikes = 0;
                            last_spike_event = Some(Instant::now());
                        }
                    }
                    if let Some(cal) = mag_cal.as_mut() {
                        let step = cal.step(&reading);
                        if let Some(o) = mag_cal_result(step) {
                            mag_offset = o;
                            health.reset();
                        }
                        if !matches!(step, CalStep::Collecting(_)) {
                            mag_cal = None;
                        }
                    }
                    // Hard-iron offsets are sensor-frame; the mount is applied at fusion.
                    let corrected = |v: &[f32; 3]| core::array::from_fn(|i| v[i] - mag_offset[i]);
                    let field: [f32; 3] = corrected(&reading);
                    match health.update(&raw, &field) {
                        Some(MagChange::Dropped(reason)) => crate::elle_event!(
                            warn,
                            crate::event::EVT_MAG_DROPPED,
                            "Mag field unfit: {} ({})",
                            reason,
                            if elle_config::MAG_GATE_ENFORCED {
                                "dropped, AHRS 6-DOF"
                            } else {
                                "observed only, still fused"
                            }
                        ),
                        Some(MagChange::Restored) => crate::elle_event!(
                            info,
                            crate::event::EVT_MAG_RESTORED,
                            "Mag field fit again"
                        ),
                        None => {}
                    }
                    // Observing (gate off), the AHRS gets the reading exactly as
                    // before: unfiltered. The despiked field, like dropping it,
                    // is part of the enforced behaviour.
                    let fused = if elle_config::MAG_GATE_ENFORCED {
                        health.fused().then_some(field)
                    } else {
                        Some(corrected(&raw))
                    };
                    // One that came back: a few readings first, and not if the
                    // aircraft has been armed meanwhile.
                    #[cfg(feature = "board-rev-b")]
                    let fused = if mag_returning == 0 {
                        fused
                    } else if armed() {
                        failed = Some("MMC5616WA");
                        None
                    } else {
                        // With the gate enforced, `fused` is `None` until it has judged
                        // the field: wait for that too.
                        if mag_returning > 1 || fused.is_some() {
                            mag_returning -= 1;
                        }
                        if mag_returning == 0 {
                            MAG_ALIGN.lock(|c| c.set(Some(field)));
                            crate::elle_event!(
                                info,
                                crate::event::EVT_MAG_BACK,
                                "MMC5616WA: started again, heading set to it"
                            );
                            fused
                        } else {
                            None
                        }
                    };
                    MAG_FIELD.lock(|c| c.set(fused));
                    // Answers, but no longer measures: it has reset itself.
                    #[cfg(feature = "board-rev-b")]
                    if health.stale() {
                        warn!("MMC5616WA: reading frozen");
                        failed = Some("MMC5616WA");
                    }
                }
                Ok(Err(e)) => {
                    warn!("MMC5616WA: read error: {}", Debug2Format(&e));
                    failed = Some("MMC5616WA");
                }
                Err(_) => {
                    warn!("MMC5616WA: read timed out");
                    failed = Some("MMC5616WA");
                }
            }
        }

        // Rev A: one error can leave the shared bus stuck, so both devices go. Rev B:
        // each on its own, or a loose module would take the barometer with it.
        #[cfg(feature = "board-rev-b")]
        if failed.take().is_some() {
            mag_ok = false;
            MAG_FIELD.lock(|c| c.set(None));
            mag_retry.lost(Instant::now().as_millis());
            if mag_cal.take().is_some() {
                warn!("Core1: Mag cal FAILED: mag lost");
                MAG_CAL_RESULT_SIGNAL.signal(None);
            }
            // Not when it never quite came back: 187 was sent then.
            if mag_returning == 0 {
                crate::elle_event!(
                    error,
                    crate::event::EVT_MAG_LOST,
                    "MMC5616WA: lost, AHRS on 6-DOF; tried again once disarmed"
                );
            }
            mag_returning = 0;
        }

        if failed.is_none()
            && let Some(b) = baro.as_mut()
        {
            let started = Instant::now();
            #[cfg(not(feature = "board-rev-b"))]
            let read = with_timeout(I2C_OP_TIMEOUT, b.measure()).await;
            #[cfg(feature = "board-rev-b")]
            let read = with_timeout(BARO_READ_TIMEOUT, b.read()).await;
            crate::timing::CORE1_LOAD.record_baro(started.elapsed().as_micros() as u32);
            match read {
                #[cfg(feature = "board-rev-b")]
                Ok(Ok(None)) => {}
                #[cfg(not(feature = "board-rev-b"))]
                Ok(Ok(s)) => publish_baro(&s, &mut prev_baro, &mut vario_filtered),
                #[cfg(feature = "board-rev-b")]
                Ok(Ok(Some(s))) => publish_baro(&s, &mut prev_baro, &mut vario_filtered),
                #[cfg(not(feature = "board-rev-b"))]
                Ok(Err(e)) => {
                    warn!("BMP390: measure error: {}", Debug2Format(&e));
                    failed = Some("BMP390");
                }
                #[cfg(not(feature = "board-rev-b"))]
                Err(_) => {
                    warn!("BMP390: measure timed out");
                    failed = Some("BMP390");
                }
                #[cfg(feature = "board-rev-b")]
                Ok(Err(e)) => {
                    warn!("BMP581: read error: {}", Debug2Format(&e));
                    failed = Some("BMP581");
                }
                #[cfg(feature = "board-rev-b")]
                Err(_) => {
                    warn!("BMP581: read timed out");
                    failed = Some("BMP581");
                }
            }
        }

        #[cfg(feature = "board-rev-b")]
        if failed.is_some() {
            baro = None;
            baro_retry.lost(Instant::now().as_millis());
            crate::elle_event!(
                error,
                crate::event::EVT_BARO_LOST,
                "BMP581: lost, trying again"
            );
        }

        #[cfg(not(feature = "board-rev-b"))]
        if let Some(who) = failed {
            // One error can leave the shared bus stuck, so both devices go.
            mag_ok = false;
            baro = None;
            MAG_FIELD.lock(|c| c.set(None));
            crate::elle_event!(
                error,
                crate::event::EVT_I2C_BUS_FAILED,
                "I2C0 error on {}: mag and baro disabled, AHRS on 6-DOF",
                who
            );
        }
    }
}

/// Publish a calibration step: progress while collecting; the offsets (to
/// apply) when done; `None` and a warning when it failed.
fn mag_cal_result(step: CalStep) -> Option<[f32; 3]> {
    match step {
        CalStep::Collecting(n) => {
            MAG_CAL_PROGRESS.store(n as u16, core::sync::atomic::Ordering::Relaxed);
            None
        }
        CalStep::Done(o) => {
            MAG_CAL_PROGRESS.store(
                elle_config::MAG_CAL_SAMPLES as u16,
                core::sync::atomic::Ordering::Relaxed,
            );
            info!(
                "Core1: Mag cal complete: offsets ({}, {}, {})",
                o[0] as i32, o[1] as i32, o[2] as i32
            );
            MAG_CAL_RESULT_SIGNAL.signal(Some((o[0], o[1], o[2])));
            Some(o)
        }
        CalStep::Failed(why) => {
            MAG_CAL_PROGRESS.store(
                elle_config::MAG_CAL_SAMPLES as u16,
                core::sync::atomic::Ordering::Relaxed,
            );
            warn!("Core1: Mag cal FAILED: {}", why);
            MAG_CAL_RESULT_SIGNAL.signal(None);
            None
        }
    }
}

/// How the magnetometer start-up ended, short of a bus error.
enum MagInit {
    Running { product_id: u8, self_test: SelfTest },
    SelfTestFailed(SelfTest),
}

/// Reset, identify, self-test and start the magnetometer in continuous mode.
///
/// Rev B: `report` false (trying a lost one again) sends no event for a failure, which
/// would repeat every two seconds; `broken` is set when the self-test fails.
async fn init_mag(
    mag: &mut Mmc5616waAsync<Dev>,
    #[cfg(feature = "board-rev-b")] report: bool,
    #[cfg(feature = "board-rev-b")] broken: &mut bool,
) -> bool {
    let mut delay = embassy_time::Delay;
    let step = async {
        mag.soft_reset(&mut delay)
            .await
            .map_err(|e| ("soft reset", e))?;
        mag.init(&mut delay).await.map_err(|e| ("init", e))?;
        mag.validate()
            .await
            .map_err(|e| ("chip ID validation", e))?;
        let product_id = mag.product_id().await.map_err(|e| ("product ID", e))?;
        // Before continuous mode: the test takes one measurement of its own.
        let self_test = mag
            .self_test(&mut delay)
            .await
            .map_err(|e| ("self-test", e))?;
        if self_test.completed && !self_test.passed() {
            return Ok(MagInit::SelfTestFailed(self_test));
        }
        mag.start_continuous(elle_config::MAG_ODR_HZ)
            .await
            .map_err(|e| ("start continuous", e))?;
        // ODR is readable; confirm the rate took rather than trusting the write.
        let odr = mag.odr().await.map_err(|e| ("ODR readback", e))?;
        if odr != elle_config::MAG_ODR_HZ {
            return Err(("ODR readback", mmc5616wa::error::Error::BadParam));
        }
        Ok(MagInit::Running {
            product_id,
            self_test,
        })
    };
    match with_timeout(Duration::from_millis(200), step).await {
        Ok(Ok(MagInit::Running {
            product_id,
            self_test,
        })) => {
            if product_id != mmc5616wa::registers::PRODUCT_ID_VALUE {
                warn!(
                    "MMC5616WA: product ID {=u8:#x}, expected {=u8:#x}",
                    product_id,
                    mmc5616wa::registers::PRODUCT_ID_VALUE
                );
            }
            if !self_test.completed {
                warn!(
                    "MMC5616WA: self-test measurement never reported done (status {=u8:#x}); not judged",
                    self_test.status
                );
            }
            info!(
                "MMC5616WA: initialized, continuous mode at {} Hz (chip ID OK, self-test factory {}, status {=u8:#x})",
                elle_config::MAG_ODR_HZ,
                self_test.factory,
                self_test.status
            );
            true
        }
        Ok(Ok(MagInit::SelfTestFailed(st))) => {
            #[cfg(feature = "board-rev-b")]
            {
                *broken = true;
            }
            crate::elle_event!(
                error,
                crate::event::EVT_MAG_SELFTEST_FAILED,
                "MMC5616WA: self-test FAILED (Sat_sensor set; status {=u8:#x}, factory {}): mag not used",
                st.status,
                st.factory
            );
            false
        }
        #[cfg(feature = "board-rev-b")]
        _ if !report => false,
        Ok(Err((what, e))) => {
            crate::elle_event!(
                warn,
                crate::event::EVT_MAG_INIT_FAILED,
                "MMC5616WA: {} failed: {}",
                what,
                Debug2Format(&e)
            );
            false
        }
        Err(_) => {
            crate::elle_event!(
                warn,
                crate::event::EVT_MAG_INIT_FAILED,
                "MMC5616WA: init timed out"
            );
            false
        }
    }
}

#[cfg(not(feature = "board-rev-b"))]
type BaroSample = bmp390::Measurement;
#[cfg(feature = "board-rev-b")]
type BaroSample = bmp581::Sample;

#[inline(always)]
fn altitude_m(s: &BaroSample) -> f32 {
    #[cfg(not(feature = "board-rev-b"))]
    return s.altitude.get::<uom::si::length::meter>();
    #[cfg(feature = "board-rev-b")]
    s.altitude_m()
}

#[inline(always)]
fn pressure_hpa(s: &BaroSample) -> f32 {
    #[cfg(not(feature = "board-rev-b"))]
    return s.pressure.get::<uom::si::pressure::hectopascal>();
    #[cfg(feature = "board-rev-b")]
    return s.pressure_pa / 100.0;
}

#[inline(always)]
fn temperature_c(s: &BaroSample) -> f32 {
    #[cfg(not(feature = "board-rev-b"))]
    return s
        .temperature
        .get::<uom::si::thermodynamic_temperature::degree_celsius>();
    #[cfg(feature = "board-rev-b")]
    s.temperature_c
}

/// Publish a barometer reading with its climb rate.
#[inline(always)]
fn publish_baro(s: &BaroSample, prev_baro: &mut Option<(f32, Instant)>, vario_filtered: &mut f32) {
    let alt = altitude_m(s);
    let now = Instant::now();
    // Vario from altitude differentiation + EMA (alpha 0.3, ~150 ms at 20 Hz)
    let raw_vario = match *prev_baro {
        Some((prev_alt, prev_time)) => {
            let dt_s = (now - prev_time).as_micros() as f32 / 1_000_000.0;
            if dt_s > 0.001 {
                (alt - prev_alt) / dt_s
            } else {
                0.0
            }
        }
        None => 0.0,
    };
    *vario_filtered = *vario_filtered * 0.7 + raw_vario * 0.3;
    *prev_baro = Some((alt, now));
    BARO.publish(BaroReading {
        pressure_hpa: pressure_hpa(s),
        temperature_c: temperature_c(s),
        altitude_m: alt,
        vario_ms: *vario_filtered,
        sample_us: now.as_micros(),
    });
}

/// Start the barometer (rev B: BMP581 at 0x46, 50 Hz; see the driver).
#[cfg(feature = "board-rev-b")]
async fn init_baro(bus: &'static Bus, report: bool) -> Option<Baro> {
    let mut delay = embassy_time::Delay;
    let start = Baro::init(I2cDevice::new(bus), &mut delay);
    match with_timeout(Duration::from_millis(200), start).await {
        Ok(Ok(baro)) => {
            info!("BMP581: initialized at 0x46 (pressure + temperature)");
            return Some(baro);
        }
        Ok(Err(e)) => warn!("BMP581: init failed: {}", Debug2Format(&e)),
        Err(_) => warn!("BMP581: init timed out"),
    }
    if report {
        crate::elle_event!(
            warn,
            crate::event::EVT_BARO_INIT_FAILED,
            "BMP581: init failed, trying again"
        );
    }
    None
}

/// Find the barometer and configure it (osrs_p x8, osrs_t x1, IIR coef 3, ODR
/// 50 Hz: datasheet standard resolution). The board straps it to 0x76; 0x77 is
/// tried after that.
#[cfg(not(feature = "board-rev-b"))]
async fn init_baro(bus: &'static Bus) -> Option<Baro> {
    let config = bmp390::Configuration {
        iir_filter: bmp390::Config {
            iir_filter: bmp390::IirFilter::coef_3,
        },
        ..bmp390::Configuration::default()
    };
    for (addr, addr_str) in [
        (bmp390::Address::Down, "0x76"),
        (bmp390::Address::Up, "0x77"),
    ] {
        let attempt =
            bmp390::Bmp390::try_new(I2cDevice::new(bus), addr, embassy_time::Delay, &config);
        match with_timeout(Duration::from_millis(200), attempt).await {
            Ok(Ok(baro)) => {
                info!(
                    "BMP390: initialized at {} (pressure + temperature)",
                    addr_str
                );
                return Some(baro);
            }
            Ok(Err(e)) => {
                warn!("BMP390: init failed at {}: {}", addr_str, Debug2Format(&e));
            }
            Err(_) => {
                warn!("BMP390: init timed out at {}", addr_str);
            }
        }
    }
    crate::elle_event!(
        warn,
        crate::event::EVT_BARO_INIT_FAILED,
        "BMP390: init failed at both addresses"
    );
    None
}
