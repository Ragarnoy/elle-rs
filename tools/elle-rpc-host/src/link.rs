//! A postcard-RPC client over the probe's RTT link.
//!
//! [`Link::connect`] attaches to the debug probe (without halting the
//! core), starts the RTT worker thread and builds the `HostClient`. Dropping
//! the link stops the worker and releases the probe.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;

use anyhow::Result;
use elle_rpc_icd::{LogMsg, LogTopic};
use postcard_rpc::header::VarSeqKind;
use postcard_rpc::host_client::{HostClient, MultiSubscription};
use postcard_rpc::standard_icd::WireError;
use tokio::sync::mpsc;

use crate::probe;
use crate::wire::{ProbeRttRx, ProbeRttTx, TokSpawn};

/// Firmware events kept until they are read. More than the firmware's RTT
/// buffer holds, so nothing queued since its boot is lost while attaching.
pub const EVENT_DEPTH: usize = 512;

/// The firmware's events (`LogTopic`), in order.
pub type EventSub = MultiSubscription<LogMsg>;

pub struct Link {
    pub client: HostClient<WireError>,
    /// The events from the link's first frame on; `None` once taken.
    pub events: Option<EventSub>,
    shutdown: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

/// A client over the RTT worker's channels, subscribed to events. Call before
/// anything feeds `inc_rx`: the client drops an event nobody is subscribed to,
/// and those queued since boot arrive ahead of the first reply.
fn subscribed_client(
    out_tx: mpsc::Sender<Vec<u8>>,
    inc_rx: mpsc::Receiver<Vec<u8>>,
) -> Result<(HostClient<WireError>, EventSub)> {
    let client = HostClient::<WireError>::new_with_wire(
        ProbeRttTx { out: out_tx },
        ProbeRttRx { inc: inc_rx },
        TokSpawn,
        VarSeqKind::Seq2,
        "error",
        64,
    );
    // Only takes an uncontended lock: this never waits.
    let events = tokio::task::unconstrained(client.subscribe_multi::<LogTopic>(EVENT_DEPTH));
    let events = futures::executor::block_on(events)
        .map_err(|e| anyhow::anyhow!("event subscription failed: {e:?}"))?;
    Ok((client, events))
}

impl Link {
    /// Attach to the probe and the firmware's RPC channels. Blocks until the
    /// RTT control block is found.
    pub fn connect() -> Result<Self> {
        Self::connect_within(None)
    }

    /// As [`Self::connect`], giving up after `limit` without an RTT control block.
    pub fn connect_within(limit: Option<std::time::Duration>) -> Result<Self> {
        let (session, rtt) = probe::connect_within(limit)?;
        let (out_tx, out_rx) = mpsc::channel(64);
        let (inc_tx, inc_rx) = mpsc::channel(64);
        let (client, events) = subscribed_client(out_tx, inc_rx)?;
        let shutdown = probe::shutdown_flag();
        let flag = shutdown.clone();
        let worker =
            std::thread::spawn(move || probe::rtt_worker(session, rtt, inc_tx, out_rx, flag));
        Ok(Self {
            client,
            events: Some(events),
            shutdown,
            worker: Some(worker),
        })
    }

    /// Whether the RTT worker is still running (it stops when the probe or
    /// the target goes away).
    #[must_use]
    pub fn alive(&self) -> bool {
        self.worker.as_ref().is_some_and(|w| !w.is_finished())
    }

    /// Stop the worker and release the probe.
    pub fn close(mut self) {
        self.stop();
    }

    fn stop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
        self.client.close();
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}

impl Drop for Link {
    fn drop(&mut self) {
        self.stop();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use elle_rpc_icd::PingEndpoint;
    use postcard_rpc::header::{VarHeader, VarKey, VarSeq};
    use postcard_rpc::{Endpoint, Topic};

    fn frame(key: VarKey, seq: u8, body: &[u8]) -> Vec<u8> {
        let mut f = VarHeader {
            key,
            seq_no: VarSeq::Seq2(seq.into()),
        }
        .write_to_vec();
        f.extend_from_slice(body);
        f
    }

    /// The firmware's RTT buffer after a boot: events first, then the reply to
    /// the first ping.
    #[tokio::test]
    async fn events_queued_before_the_first_reply_are_kept() {
        let (out_tx, mut out_rx) = mpsc::channel(64);
        let (inc_tx, inc_rx) = mpsc::channel(64);
        let boot = LogMsg {
            level: 2,
            code: 162,
        };
        let body = postcard::to_stdvec(&boot).unwrap();
        let topic = VarKey::Key8(LogTopic::TOPIC_KEY);
        inc_tx.send(frame(topic, 0, &body)).await.unwrap();

        let (client, mut events) = subscribed_client(out_tx, inc_rx).unwrap();
        let device = async {
            out_rx.recv().await.unwrap();
            let reply = frame(VarKey::Key8(PingEndpoint::RESP_KEY), 0, &[]);
            inc_tx.send(reply).await.unwrap();
        };
        let (pong, ()) = tokio::join!(client.send_resp::<PingEndpoint>(&()), device);
        pong.unwrap();
        assert_eq!(events.recv().await.unwrap(), boot);
    }
}
