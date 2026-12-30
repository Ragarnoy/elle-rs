//! Whether an accepted `Arm` armed the aircraft.
//!
//! The firmware answers `Arm` as soon as the command is queued; its control
//! loop decides afterwards, and may refuse (event 18 or 172).

use std::time::{Duration, Instant};

use elle_rpc_icd::GetStatusEndpoint;
use postcard_rpc::host_client::HostClient;
use postcard_rpc::standard_icd::WireError;
use tokio::time::timeout;

/// How long the control loop (200 Hz) gets to take the command.
const CONFIRM_LIMIT: Duration = Duration::from_millis(300);
const POLL: Duration = Duration::from_millis(20);
/// Longest wait for one status reply.
const REPLY_LIMIT: Duration = Duration::from_millis(100);

/// Event codes that say why an arm was refused.
pub const REFUSED_EVENTS: [u16; 2] = [18, 172];

/// What the firmware reports after an accepted `Arm`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Armed,
    /// It still answers "not armed".
    NotArmed,
    /// It stopped answering.
    Unknown,
}

impl Outcome {
    #[must_use]
    pub const fn text(self) -> &'static str {
        match self {
            Self::Armed => "ARMED",
            Self::NotArmed => {
                "NOT ARMED: the firmware took the command but does not report armed (event 18: \
                 throttle not at zero; 172: ESC-config boot; no refusal event: the kill switch or a \
                 lost RC link disarmed it at once, rpc-rc builds). If it was only busy it may still arm"
            }
            Self::Unknown => {
                "armed state UNKNOWN: the firmware took the command, then stopped answering. \
                 Treat the engines as live"
            }
        }
    }
}

/// After an accepted `Arm`: read the status until it says armed. Only reads.
pub async fn outcome(client: &HostClient<WireError>) -> Outcome {
    let started = Instant::now();
    let mut seen = Outcome::Unknown;
    while started.elapsed() < CONFIRM_LIMIT {
        match timeout(REPLY_LIMIT, client.send_resp::<GetStatusEndpoint>(&())).await {
            Ok(Ok(s)) if s.armed => return Outcome::Armed,
            Ok(Ok(_)) => seen = Outcome::NotArmed,
            // Refused at first, silent now: its last word may be out of date.
            _ => seen = Outcome::Unknown,
        }
        tokio::time::sleep(POLL).await;
    }
    seen
}
