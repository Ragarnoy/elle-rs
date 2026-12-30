//! Probe-rs connection and RTT attach logic
//!
//! Shared between direct mode and TUI mode.

use std::fmt::Display;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};
use std::time::Duration;

use anyhow::Result;
use cobs::{decode_vec, encode_vec};
use probe_rs::probe::list::Lister;
use probe_rs::probe::{DebugProbeInfo, DebugProbeSelector};
use probe_rs::rtt::{Rtt, ScanRegion};
use probe_rs::{Permissions, Session};
use tokio::sync::mpsc;

/// The probe named with `--probe` (or `PROBE_RS_PROBE`), if any.
static SELECTOR: OnceLock<DebugProbeSelector> = OnceLock::new();

/// Use only this probe from now on. Call once, at startup.
pub fn set_selector(selector: DebugProbeSelector) {
    let _ = SELECTOR.set(selector);
}

/// More than one probe to choose from. Nothing is opened: the wrong one could
/// arm or flash the other aircraft. Not worth retrying, unlike a missing probe.
#[derive(Debug)]
pub struct SeveralProbes(String);

impl Display for SeveralProbes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "several debug probes match: {}. Unplug the others, or name one with \
             --probe VID:PID[:SERIAL] (or PROBE_RS_PROBE)",
            self.0
        )
    }
}

impl std::error::Error for SeveralProbes {}

/// Whether `probes` are one device's debug interfaces (a probe can list
/// several); two identical devices repeat the interface number.
fn one_device(probes: &[&DebugProbeInfo]) -> bool {
    probes.iter().enumerate().all(|(i, a)| {
        probes[..i].iter().all(|b| {
            (a.vendor_id, a.product_id, &a.serial_number)
                == (b.vendor_id, b.product_id, &b.serial_number)
                && a.interface != b.interface
        })
    })
}

/// The one probe to use: the selected one, or the only one attached.
fn choose<'a>(
    probes: &'a [DebugProbeInfo],
    selector: Option<&DebugProbeSelector>,
) -> Result<&'a DebugProbeInfo> {
    let list = |p: &[&DebugProbeInfo]| {
        let names: Vec<String> = p
            .iter()
            .map(|i| format!("{} ({})", DebugProbeSelector::from(*i), i.identifier))
            .collect();
        names.join(", ")
    };
    let all: Vec<&DebugProbeInfo> = probes.iter().collect();
    let matching: Vec<&DebugProbeInfo> = all
        .iter()
        .copied()
        .filter(|p| selector.is_none_or(|s| s.matches_probe(p)))
        .collect();
    match (matching.first(), selector) {
        (Some(p), _) if one_device(&matching) => Ok(p),
        (Some(_), _) => Err(SeveralProbes(list(&matching)).into()),
        (None, Some(s)) if !all.is_empty() => {
            anyhow::bail!("Debug probe {s} not found; attached: {}", list(&all))
        }
        (None, _) => anyhow::bail!("No debug probes found"),
    }
}

/// Open the probe [`choose`] picks and attach to the target.
pub fn open_session() -> Result<Session> {
    let probes = Lister::new().list_all();
    let info = choose(&probes, SELECTOR.get())?;
    eprintln!("Connecting to {info:?}...");
    Ok(info.open()?.attach("RP235x", Permissions::default())?)
}

/// Connect to a debug probe and attach RTT, retrying until the firmware's
/// RTT control block appears (it does once the firmware has booted).
///
/// Returns the session and RTT instance ready for I/O.
pub fn connect() -> Result<(Session, Rtt)> {
    connect_within(None)
}

/// As [`connect`], giving up after `limit` without an RTT control block
/// (no firmware running, or a build without RTT).
pub fn connect_within(limit: Option<Duration>) -> Result<(Session, Rtt)> {
    let started = std::time::Instant::now();
    let out_of_time = || limit.is_some_and(|l| started.elapsed() > l);

    // With a limit, a probe that is not there yet (USB enumerating) or a
    // target that refuses the attach (booting, just reset) is retried too.
    let mut session = loop {
        match open_session() {
            Ok(s) => break s,
            Err(e) if limit.is_none() || out_of_time() || e.is::<SeveralProbes>() => {
                return Err(e);
            }
            Err(e) => {
                eprintln!("probe not ready ({e}), retrying...");
                std::thread::sleep(Duration::from_millis(500));
            }
        }
    };

    // Attach RTT without halting the core to avoid corrupting PIO/ESC state.
    // SWD can read target memory while the core is running on Cortex-M.
    let rtt = {
        let mut core = session.core(0)?;
        eprintln!("Scanning for RTT control block (no halt)...");
        loop {
            match Rtt::attach_region(&mut core, &ScanRegion::Ram) {
                Ok(r) => break r,
                Err(e) => {
                    if let Some(l) = limit.filter(|_| out_of_time()) {
                        anyhow::bail!("no RTT control block after {l:?}: {e}");
                    }
                    eprintln!("RTT not ready, retrying...");
                    std::thread::sleep(Duration::from_millis(500));
                }
            }
        }
    };
    eprintln!("RTT attached at {:#010x}", rtt.ptr());

    Ok((session, rtt))
}

/// Shared shutdown flag for the RTT worker thread.
pub fn shutdown_flag() -> Arc<AtomicBool> {
    Arc::new(AtomicBool::new(false))
}

/// RTT worker thread that bridges blocking probe-rs I/O to async mpsc channels.
///
/// Reads from RTT up channel 1, COBS-decodes frames, and sends them via `inc_tx`.
/// Receives outbound messages from `out_rx`, COBS-encodes, and writes to RTT down channel 0.
///
/// Exits when `shutdown` is set to `true`, `out_rx` disconnects, or the probe
/// or target stops answering (unplugged, reset, powered off): dropping
/// `inc_tx` then closes the client's receive side, which callers see as a
/// lost link rather than a crashed process.
pub fn rtt_worker(
    mut session: Session,
    mut rtt: Rtt,
    inc_tx: mpsc::Sender<Vec<u8>>,
    mut out_rx: mpsc::Receiver<Vec<u8>>,
    shutdown: Arc<AtomicBool>,
) {
    let Ok(mut core) = session.core(0) else {
        return;
    };
    let mut buf = [0u8; 1024];
    let mut inc_staging = vec![];
    let mut pending_out: Option<Vec<u8>> = None;

    loop {
        if shutdown.load(Ordering::Relaxed) {
            return;
        }

        let mut progress = false;

        // Read from device (up channel 1 = RPC TX; channel 0 is defmt)
        let Some(up) = rtt.up_channel(1) else {
            return;
        };
        let Ok(got) = up.read(&mut core, &mut buf) else {
            return;
        };
        if got != 0 {
            progress = true;
            let mut window = &buf[..got];
            while !window.is_empty() {
                if let Some(pos) = window.iter().position(|b| *b == 0) {
                    let (now, later) = window.split_at(pos + 1);
                    inc_staging.extend_from_slice(now);
                    if let Ok(frame) = decode_vec(&inc_staging) {
                        let _ = inc_tx.blocking_send(frame);
                    }
                    inc_staging.clear();
                    window = later;
                } else {
                    inc_staging.extend_from_slice(window);
                    window = &[];
                }
            }
        }

        // Send to device (down channel 0)
        if pending_out.is_none() {
            match out_rx.try_recv() {
                Ok(msg) => {
                    let mut out = encode_vec(&msg);
                    out.push(0);
                    pending_out = Some(out);
                }
                Err(mpsc::error::TryRecvError::Empty) => {}
                Err(mpsc::error::TryRecvError::Disconnected) => return,
            }
        }

        if let Some(tx) = pending_out.take() {
            let Some(down) = rtt.down_channel(0) else {
                return;
            };
            let Ok(ct) = down.write(&mut core, &tx) else {
                return;
            };
            if ct == tx.len() {
                progress = true;
            } else if ct != 0 {
                progress = true;
                let remaining = tx[ct..].to_vec();
                pending_out = Some(remaining);
            } else {
                pending_out = Some(tx);
            }
        }

        if !progress {
            std::thread::sleep(Duration::from_millis(5));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use probe_rs::probe::cmsisdap::CmsisDapFactory;

    fn probe(serial: Option<&str>, interface: Option<u8>) -> DebugProbeInfo {
        DebugProbeInfo::new(
            "Debugprobe",
            0x2e8a,
            0x000c,
            serial.map(Into::into),
            &CmsisDapFactory,
            interface,
            false,
        )
    }

    #[test]
    fn the_only_probe_needs_no_selector() {
        assert!(choose(&[], None).is_err());
        let one = [probe(Some("A"), Some(0))];
        assert_eq!(choose(&one, None).unwrap(), &one[0]);
        // One probe with two debug interfaces is still one probe.
        let one = [probe(Some("A"), Some(0)), probe(Some("A"), Some(1))];
        assert_eq!(choose(&one, None).unwrap(), &one[0]);
    }

    #[test]
    fn two_probes_need_one_named() {
        let two = [probe(Some("A"), Some(0)), probe(Some("B"), Some(0))];
        let e = choose(&two, None).unwrap_err();
        assert!(e.is::<SeveralProbes>());
        let text = e.to_string();
        assert!(
            text.contains("2e8a:000c-0:A") && text.contains("2e8a:000c-0:B"),
            "{text}"
        );
        // Not specific enough is refused like none at all.
        let sel = "2e8a:000c".parse().unwrap();
        assert!(choose(&two, Some(&sel)).unwrap_err().is::<SeveralProbes>());
        let sel = "2e8a:000c:B".parse().unwrap();
        assert_eq!(choose(&two, Some(&sel)).unwrap(), &two[1]);
        // Two identical probes without a serial number.
        let twins = [probe(None, Some(0)), probe(None, Some(0))];
        assert!(choose(&twins, None).is_err());
    }

    #[test]
    fn a_named_probe_is_never_replaced_by_another() {
        let one = [probe(Some("A"), Some(0))];
        let sel = "2e8a:000c:B".parse().unwrap();
        let e = choose(&one, Some(&sel)).unwrap_err();
        // Retried within a time limit: it may still be enumerating.
        assert!(!e.is::<SeveralProbes>());
        assert!(e.to_string().contains("not found"), "{e}");
    }
}
