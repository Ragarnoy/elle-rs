//! SD card ULog writer — drains ULOG_WRITE_CHANNEL to FAT32 files on SPI1 SD card.
//!
//! Uses the async `sdspi` + `embedded-fatfs` + `block-device-adapters` stack for
//! DMA-driven SPI transfers. If this stack proves unreliable, the fallback plan is
//! `embedded-sdmmc` 0.8 (blocking SPI, same channel interface, ~1ms/s overhead).
//!
//! Fallback switch in elle-hardware/Cargo.toml:
//!   Remove: sdspi, embedded-fatfs, block-device-adapters, embassy-embedded-hal, aligned
//!   Add: embedded-sdmmc = "0.8"
//!   See git tag `sd-blocking-fallback` for the blocking sd_writer.rs implementation.
//!
//! # Why writes are batched
//!
//! How a `write_all` reaches the card (embedded-fatfs rev `7961cd4e`):
//! `File::write` cuts it at the cluster boundary and hands the rest to the disk
//! in one call; `BufStream::write` passes it straight to the block device only
//! if the disk position is on a sector boundary **and** the length is a whole
//! number of sectors; `SdSpi::write` then sends more than one block as a single
//! multi-block write (ACMD23 + CMD25). Anything else goes through `BufStream`'s
//! one-sector cache: per sector, a read of the sector about to be filled
//! (CMD17), a single-block write (CMD24), its busy wait and a status read
//! (CMD13).
//!
//! The logger's chunks end in a partial one on every flush, so writing them as
//! they came left the file position off the sector grid for the whole file and
//! every 512 B paid that full cycle (LOG_0091: ~27 kB/s written of ~47 kB/s
//! produced, 7924 dropouts; LOG_0090 at ~33 kB/s was at the edge). The
//! recording loop therefore collects chunks in a [`WriteBatch`]
//! (`SD_WRITE_BATCH_SIZE`) and writes **whole sectors only**;
//! the tail, less than a sector, stays in RAM until more data completes it or
//! the file closes. A batch goes out when it is full or the queue is empty, so
//! at low rates data waits no longer than it did, and under backlog the writes
//! grow to the full batch.

use defmt::*;
use embassy_embedded_hal::shared_bus::asynch::spi::SpiDeviceWithConfig;
use embassy_rp::gpio::{Input, Output};
use embassy_rp::mode::Async;
use embassy_rp::spi::{Config, Spi};
use embassy_rp::time::Hertz;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use embedded_fatfs::{Date, DateTime, FsOptions, Time, TimeProvider};
use embedded_hal_async::spi::{ErrorType, Operation, SpiDevice};
use embedded_io_async::{Seek, SeekFrom, Write};
use static_cell::StaticCell;

use block_device_adapters::{BufStream, BufStreamError};
use sdspi::SdSpi;

use core::sync::atomic::{AtomicBool, Ordering};

use elle_config::profile::{SD_SECTOR_SIZE, SD_WRITE_BATCH_SIZE, ULOG_WRITE_CHUNK_SIZE};
use elle_control::write_batch::WriteBatch;

use crate::flash::ULOG_WRITE_CHANNEL;

/// Commands sent to the SD writer task
#[derive(Clone, Copy, defmt::Format)]
pub enum SdCommand {
    /// Start a new log file
    Start,
    /// Flush and close the current file
    Stop,
}

/// Signal for controlling the SD writer from the main loop
pub static SD_CMD_SIGNAL: Signal<CriticalSectionRawMutex, SdCommand> = Signal::new();

/// SD card ready status — true when the writer task has mounted FAT32 and is draining the channel.
/// Check this before starting ULog recording to avoid writing into a dead channel.
pub static SD_READY: AtomicBool = AtomicBool::new(false);

/// A ULog file is being created, is open (recording) or is closing after a
/// Stop. A deliberate reboot waits for it to clear, so the file is closed first.
pub static SD_FILE_OPEN: AtomicBool = AtomicBool::new(false);

/// Backing store for the recording loop's [`WriteBatch`]: static, so it is not
/// part of the task's future.
static WRITE_BATCH_BUF: StaticCell<[u8; SD_WRITE_BATCH_SIZE]> = StaticCell::new();

static SPI_BUS: StaticCell<Mutex<CriticalSectionRawMutex, Spi<'static, Async>>> = StaticCell::new();

/// SPI device that yields to the executor after every transaction.
///
/// While the card is busy after a write, `sdspi` polls it one byte at a time
/// (`while read_byte().await != 0xFF`). At 25 MHz a 1-byte DMA transfer is done
/// before its future is first polled, so that loop never suspends and holds the
/// thread executor for as long as the card stays busy — tens of ms during its
/// internal housekeeping. The control loop and the CRSF receiver wait with it
/// (LOG_0041: 136 ticks late by 12–52 ms, an RC link warning). One yield per
/// transaction lets them run between polls.
struct YieldingSpi<D>(D);

impl<D> YieldingSpi<D> {
    fn inner(&mut self) -> &mut D {
        &mut self.0
    }
}

impl<D: ErrorType> ErrorType for YieldingSpi<D> {
    type Error = D::Error;
}

impl<D: SpiDevice> SpiDevice for YieldingSpi<D> {
    async fn transaction(
        &mut self,
        operations: &mut [Operation<'_, u8>],
    ) -> Result<(), Self::Error> {
        let result = self.0.transaction(operations).await;
        embassy_futures::yield_now().await;
        result
    }
}

/// AON-backed time provider for FAT32 file timestamps.
/// Stores boot epoch; derives wall-clock from Embassy monotonic clock.
#[derive(Debug)]
struct AonTimeProvider {
    epoch_ms: u64,
}

impl TimeProvider for AonTimeProvider {
    fn get_current_date(&self) -> Date {
        self.get_current_date_time().date
    }

    fn get_current_date_time(&self) -> DateTime {
        let total_ms = self.epoch_ms + Instant::now().as_millis();
        let total_secs = total_ms / 1000;
        let days = total_secs / 86400;
        let time_of_day = total_secs % 86400;

        let (year, month, day) = days_to_ymd(days);

        let date = Date::new(year as u16, month as u16, day as u16);
        let time = Time::new(
            (time_of_day / 3600) as u16,
            ((time_of_day % 3600) / 60) as u16,
            (time_of_day % 60) as u16,
            0,
        );
        DateTime::new(date, time)
    }
}

fn days_to_ymd(mut days: u64) -> (u32, u32, u32) {
    let mut year = 1970u32;
    loop {
        let dy: u64 = if is_leap(year) { 366 } else { 365 };
        if days < dy {
            break;
        }
        days -= dy;
        year += 1;
    }
    let leap = is_leap(year);
    let md: [u64; 12] = [
        31,
        if leap { 29 } else { 28 },
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    let mut month = 1u32;
    for &m in &md {
        if days < m {
            break;
        }
        days -= m;
        month += 1;
    }
    (year, month, days as u32 + 1)
}

const fn is_leap(y: u32) -> bool {
    (y.is_multiple_of(4) && !y.is_multiple_of(100)) || y.is_multiple_of(400)
}

/// Session file counter — seeded from existing files on SD card after mount.
static FILE_COUNTER: core::sync::atomic::AtomicU16 = core::sync::atomic::AtomicU16::new(0);

/// Times the boot directory scan is tried before recording is given up.
const DIR_SCAN_ATTEMPTS: u32 = 3;

/// Format a log filename as LOG_NNNN.ulg using the session counter.
///
/// The extension is lowercase to match the ULog convention, which case-sensitive
/// host tooling cares about. This only reaches the card because `embedded-fatfs`
/// is built with the `lfn` feature: FAT 8.3 short names are uppercase by
/// definition (`copy_short_name_part` uppercases unconditionally and the crate
/// never sets the NT lowercase flags), so without a long-name entry this string
/// would be stored as `LOG_NNNN.ULG` regardless of what we write here.
fn next_log_name() -> heapless::String<16> {
    let n = FILE_COUNTER.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    let mut s = heapless::String::new();
    let _ = core::fmt::Write::write_fmt(&mut s, format_args!("LOG_{:04}.ulg", n));
    s
}

/// Drain and discard all pending messages from the ULog write channel.
fn drain_channel() {
    while ULOG_WRITE_CHANNEL.try_receive().is_ok() {}
}

/// Write the batch's whole sectors and keep its tail. Returns the bytes written.
///
/// The file position stays sector-aligned as long as every write goes through
/// here, which is what makes each one a single multi-block card write (module
/// docs). On an error the batch is discarded: how much of it reached the card
/// is unknown, and a retry would duplicate records.
async fn write_whole_sectors<W: Write>(
    file: &mut W,
    batch: &mut WriteBatch<'_>,
) -> Result<u32, W::Error> {
    let n = batch.whole_sectors().len();
    if n == 0 {
        return Ok(0);
    }
    match file.write_all(batch.whole_sectors()).await {
        Ok(()) => {
            batch.consume(n);
            Ok(n as u32)
        }
        Err(e) => {
            batch.clear();
            Err(e)
        }
    }
}

/// Write everything in the batch, tail included: only when the file closes.
/// The tail is a partial sector, so the file position is unaligned afterwards.
async fn write_all_pending<W: Write>(
    file: &mut W,
    batch: &mut WriteBatch<'_>,
) -> Result<u32, W::Error> {
    // Two writes: one unaligned length would send every sector through the
    // one-sector cache.
    let mut written = write_whole_sectors(file, batch).await?;
    let result = file.write_all(batch.pending()).await;
    written += batch.len() as u32;
    batch.clear();
    result.map(|()| written)
}

/// SD card writer task — drains ULOG_WRITE_CHANNEL and writes to FAT32.
///
/// Runs on Core0 alongside the flash manager. The flash manager handles only
/// PID profiles and mag calibration; this task handles all ULog data via SD card.
#[embassy_executor::task]
pub async fn sd_writer_task(
    mut spi: Spi<'static, Async>,
    mut cs: Output<'static>,
    mut card_detect: Input<'static>,
    epoch_ms: u64,
) {
    info!("SD: writer task starting");

    // Wait for card insertion (CARD_DETECT is active-low: low = card present)
    if card_detect.is_high() {
        info!("SD: no card detected, waiting for insertion...");
        card_detect.wait_for_low().await;
        // Small debounce after insertion
        embassy_time::Timer::after_millis(100).await;
    }
    info!("SD: card detected");

    // SD cards need 74+ clock cycles without CS asserted before init
    loop {
        match sdspi::sd_init(&mut spi, &mut cs).await {
            Ok(()) => break,
            Err(e) => {
                warn!("SD: pre-init retry: {}", defmt::Debug2Format(&e));
                embassy_time::Timer::after_millis(100).await;
            }
        }
    }
    info!("SD: pre-init clocking done");

    // Move SPI bus into shared mutex (SpiDeviceWithConfig requires this).
    // SD identification phase requires <=400kHz — Config::default() is 1MHz,
    // which some cards reject with init timeouts.
    let mut init_config = Config::default();
    init_config.frequency = Hertz::khz(400);
    let spi_bus = SPI_BUS.init(Mutex::new(spi));
    let spid = YieldingSpi(SpiDeviceWithConfig::new(spi_bus, cs, init_config));
    let mut sd = SdSpi::<_, _, aligned::A1>::new(spid, embassy_time::Delay);

    // Initialize the SD card protocol
    loop {
        match sd.init().await {
            Ok(()) => break,
            Err(e) => {
                warn!("SD: card init retry: {}", defmt::Debug2Format(&e));
                embassy_time::Timer::after_millis(100).await;
            }
        }
    }

    // Increase SPI clock to 25MHz after successful init
    let mut fast_config = Config::default();
    fast_config.frequency = Hertz::mhz(25);
    sd.spi().inner().set_config(fast_config);
    info!("SD: card initialized at 25MHz");

    // Wrap in buffered block stream for embedded-fatfs
    let inner = BufStream::<_, SD_SECTOR_SIZE>::new(sd);

    // Mount FAT filesystem with wall-clock time provider
    let tp = AonTimeProvider { epoch_ms };
    let opts = FsOptions::new().time_provider(tp);
    let fs = match embedded_fatfs::FileSystem::new(inner, opts).await {
        Ok(fs) => fs,
        Err(e) => {
            error!("SD: FAT mount failed: {}", defmt::Debug2Format(&e));
            return;
        }
    };

    // Scan existing LOG_NNNN.ulg files to seed the counter past them.
    //
    // Matched case-insensitively: this reads the 8.3 *short* name, which FAT
    // stores uppercase even for files we create as lowercase, and cards written
    // by older firmware hold literal `LOG_NNNN.ULG`. Missing them would reset
    // the counter to 0 and overwrite existing logs.
    //
    // A failed scan is repeated: a partial one would seed the counter with a
    // number already used.
    let mut scan_attempt = 1;
    let start = loop {
        let scan: Result<u16, embedded_fatfs::Error<BufStreamError<sdspi::Error>>> = async {
            // After a failed read, `BufStream` can hold a damaged copy of the
            // sector it had cached. Reading the FAT, away from the directory,
            // replaces it.
            fs.read_status_flags().await?;
            let root = fs.root_dir();
            let mut max_num: i32 = -1;
            let mut iter = root.iter();
            while let Some(entry) = iter.next().await {
                let entry = entry?;
                let raw_name = entry.short_file_name_as_bytes();
                // Match "LOG_NNNN.ULG" (12 bytes with dot separator)
                if raw_name.len() >= 12
                    && raw_name[..4].eq_ignore_ascii_case(b"LOG_")
                    && raw_name[8..12].eq_ignore_ascii_case(b".ULG")
                    && let Ok(s) = core::str::from_utf8(&raw_name[4..8])
                    && let Ok(n) = s.parse::<i32>()
                    && n > max_num
                {
                    max_num = n;
                }
            }
            Ok((max_num + 1).max(0) as u16)
        }
        .await;
        match scan {
            Ok(start) => break start,
            Err(e) => warn!("SD: directory scan failed: {}", defmt::Debug2Format(&e)),
        }
        if scan_attempt >= DIR_SCAN_ATTEMPTS {
            // Creating a file reads the same directory, so nothing could be
            // recorded either.
            crate::elle_event!(
                error,
                crate::event::EVT_ULOG_INIT_FAILED,
                "SD: directory unreadable, not recording"
            );
            return;
        }
        scan_attempt += 1;
        embassy_time::Timer::after_millis(100).await;
    };
    FILE_COUNTER.store(start, core::sync::atomic::Ordering::Relaxed);
    if start > 0 {
        info!("SD: found existing logs, next file: LOG_{:04}.ulg", start);
    }

    SD_READY.store(true, Ordering::Release);
    info!("SD: FAT32 mounted, waiting for commands");

    let mut batch = WriteBatch::new(
        WRITE_BATCH_BUF
            .init([0; SD_WRITE_BATCH_SIZE])
            .as_mut_slice(),
        SD_SECTOR_SIZE,
    );

    // Main loop: wait for start/stop, write ULog data to files.
    // `start_pending`: a Start arrived while recording — rotate straight to a new
    // file instead of waiting for another Start.
    let mut start_pending = false;
    loop {
        // Wait for Start command, discarding any stale ULog data
        while !start_pending {
            match embassy_futures::select::select(
                SD_CMD_SIGNAL.wait(),
                ULOG_WRITE_CHANNEL.receive(),
            )
            .await
            {
                embassy_futures::select::Either::First(SdCommand::Start) => start_pending = true,
                embassy_futures::select::Either::First(SdCommand::Stop) => {}
                embassy_futures::select::Either::Second(_discard) => {
                    drain_channel();
                }
            }
        }

        start_pending = false;

        // Busy from here: creating the file writes the directory and FAT too.
        SD_FILE_OPEN.store(true, Ordering::Release);

        // Open a new log file. `create_file` opens an existing file at its start
        // without truncating it, so skip a name that already holds data.
        let (filename, created) = loop {
            let filename = next_log_name();
            let created = match fs.root_dir().create_file(filename.as_str()).await {
                Ok(mut f) => match f.seek(SeekFrom::End(0)).await {
                    Ok(0) => Ok(f),
                    Ok(size) => {
                        warn!("SD: {} holds {} bytes, skipped", filename.as_str(), size);
                        continue;
                    }
                    Err(e) => Err(e),
                },
                Err(e) => Err(e),
            };
            break (filename, created);
        };

        let mut file = match created {
            Ok(f) => f,
            Err(e) => {
                SD_FILE_OPEN.store(false, Ordering::Release);
                error!(
                    "SD: create {} failed: {}",
                    filename.as_str(),
                    defmt::Debug2Format(&e)
                );
                continue;
            }
        };

        info!("SD: recording to {}", filename.as_str());
        let mut bytes_written: u32 = 0;
        let mut last_flush = Instant::now();
        batch.clear();

        // Recording loop
        'recording: loop {
            // Commands are awaited alongside data, not checked only after a chunk
            // arrives: with nothing to write, a Stop would otherwise sit unread
            // until the next Start overwrote it in the single-slot signal, and
            // that session's header would land in this (old) file.
            // The signal is polled first, so a pending command wins over data.
            let req = match embassy_futures::select::select(
                SD_CMD_SIGNAL.wait(),
                ULOG_WRITE_CHANNEL.receive(),
            )
            .await
            {
                embassy_futures::select::Either::First(cmd) => {
                    // Stop: the session's last chunks may still be queued (the
                    // logger flushed them just before). Write them out before
                    // closing, but only those queued now: the producer runs on
                    // this core and enqueues only after a Start is signalled,
                    // so a session started while these writes await stays out
                    // of this file. A Start's queued data belongs to the next file.
                    // The batch's tail was received before the command either
                    // way, so it belongs to this file.
                    let queued = if matches!(cmd, SdCommand::Stop) {
                        ULOG_WRITE_CHANNEL.len()
                    } else {
                        0
                    };
                    let mut close_result = Ok(());
                    for _ in 0..queued {
                        let Ok(extra) = ULOG_WRITE_CHANNEL.try_receive() else {
                            break;
                        };
                        batch.push(&extra.data[..extra.len]);
                        if batch.free() < ULOG_WRITE_CHUNK_SIZE {
                            match write_whole_sectors(&mut file, &mut batch).await {
                                Ok(n) => bytes_written += n,
                                Err(e) => {
                                    close_result = Err(e);
                                    break;
                                }
                            }
                        }
                    }
                    if close_result.is_ok() {
                        match write_all_pending(&mut file, &mut batch).await {
                            Ok(n) => bytes_written += n,
                            Err(e) => close_result = Err(e),
                        }
                    }
                    if let Err(e) = close_result {
                        warn!("SD: write error on close: {}", defmt::Debug2Format(&e));
                    }
                    batch.clear();
                    if let Err(e) = file.flush().await {
                        warn!("SD: flush error on close: {}", defmt::Debug2Format(&e));
                    }
                    info!(
                        "SD: {} bytes to {}, closing",
                        bytes_written,
                        filename.as_str()
                    );
                    // Start while recording = begin a new file right away.
                    start_pending = matches!(cmd, SdCommand::Start);
                    SD_FILE_OPEN.store(false, Ordering::Release);
                    break 'recording;
                }
                embassy_futures::select::Either::Second(req) => req,
            };

            // A whole chunk always fits here: every pass below leaves less
            // than a sector in the batch (or an empty one after an error).
            batch.push(&req.data[..req.len]);

            let mut write_failed = false;
            loop {
                // Collect what else is queued, while a whole chunk still fits
                // and not past a pending command: data queued after a Start
                // belongs to the next file.
                while batch.free() >= ULOG_WRITE_CHUNK_SIZE
                    && !SD_CMD_SIGNAL.signaled()
                    && let Ok(extra) = ULOG_WRITE_CHANNEL.try_receive()
                {
                    batch.push(&extra.data[..extra.len]);
                }

                // The batch is full or the queue is empty: write its whole
                // sectors as one multi-block write, keep the tail.
                match write_whole_sectors(&mut file, &mut batch).await {
                    Ok(n) => bytes_written += n,
                    Err(e) => {
                        warn!("SD: write error: {}", defmt::Debug2Format(&e));
                        write_failed = true;
                        break;
                    }
                }

                // Periodic flush (~1s) to protect against power loss. Inside
                // this loop, so a backlog that keeps it turning cannot put the
                // flush off. The tail (< 1 sector) stays in RAM: writing it
                // would take the file position off the sector grid.
                if last_flush.elapsed().as_secs() >= 1 {
                    if let Err(e) = file.flush().await {
                        warn!("SD: flush error: {}", defmt::Debug2Format(&e));
                    }
                    last_flush = Instant::now();
                }

                // More arrived during the write: go round again. A pending
                // command is handled by the select above.
                if SD_CMD_SIGNAL.signaled() || ULOG_WRITE_CHANNEL.is_empty() {
                    break;
                }
            }

            // On write failure, check if card was ejected
            if write_failed && card_detect.is_high() {
                error!("SD: card ejected during recording!");
                SD_READY.store(false, Ordering::Release);
                SD_FILE_OPEN.store(false, Ordering::Release);
                batch.clear();
                drain_channel();
                break 'recording;
            }
        }
    }
}
