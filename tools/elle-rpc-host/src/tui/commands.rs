//! TUI command parsing and execution

use elle_rpc_host::{arm, esc};
use elle_rpc_icd::*;

use super::state::EscView;
use postcard_rpc::host_client::HostClient;
use postcard_rpc::standard_icd::WireError;
use std::time::Duration;
use tokio::io::AsyncWriteExt;
use tokio::time::timeout;

const CMD_TIMEOUT: Duration = Duration::from_secs(2);

// ── Single source of truth for command names, aliases, and subcommands ──────
// Add new commands here — tab completion and help are derived automatically.

struct CmdDef {
    /// Primary name (used in match dispatch)
    name: &'static str,
    /// Alternative names (e.g. "thr" for "throttle")
    aliases: &'static [&'static str],
    /// Known subcommands for tab completion (e.g. "start", "stop")
    subs: &'static [&'static str],
}

/// Command names for the help bar, in table order, minus the two that are obvious
/// from the key hints next to it.
pub fn command_names() -> Vec<&'static str> {
    COMMANDS
        .iter()
        .filter(|c| c.name != "help" && c.name != "quit")
        .map(|c| c.name)
        .collect()
}

const COMMANDS: &[CmdDef] = &[
    CmdDef {
        name: "arm",
        aliases: &[],
        subs: &[],
    },
    CmdDef {
        name: "autotune",
        aliases: &["atune"],
        subs: &["pitch", "roll", "abort"],
    },
    CmdDef {
        name: "beep",
        aliases: &[],
        subs: &["1", "2", "3", "4", "5"],
    },
    CmdDef {
        name: "disarm",
        aliases: &[],
        subs: &[],
    },
    CmdDef {
        name: "elevon",
        aliases: &["elv"],
        subs: &[],
    },
    CmdDef {
        name: "esc",
        aliases: &[],
        subs: &[
            "enter", "exit", "connect", "show", "set", "backup", "restore", "melody", "run",
        ],
    },
    CmdDef {
        name: "estop",
        aliases: &["stop"],
        subs: &[],
    },
    CmdDef {
        name: "heading",
        aliases: &["hdg"],
        subs: &["hold", "off"],
    },
    CmdDef {
        name: "help",
        aliases: &["?"],
        subs: &[],
    },
    CmdDef {
        name: "level",
        aliases: &[],
        subs: &["cal", "cal start", "cal clear"],
    },
    CmdDef {
        name: "mag",
        aliases: &[],
        subs: &["cal", "cal start", "cal clear"],
    },
    CmdDef {
        name: "mode",
        aliases: &[],
        subs: &["manual", "stabilized", "althold"],
    },
    CmdDef {
        name: "pid",
        aliases: &[],
        subs: &[],
    },
    CmdDef {
        name: "quit",
        aliases: &["q", "exit"],
        subs: &[],
    },
    CmdDef {
        name: "savepid",
        aliases: &[],
        subs: &[],
    },
    CmdDef {
        name: "clearpid",
        aliases: &[],
        subs: &[],
    },
    CmdDef {
        name: "throttle",
        aliases: &["thr"],
        subs: &[],
    },
    CmdDef {
        name: "ulog",
        aliases: &[],
        subs: &["info", "start", "stop", "extract", "erase"],
    },
];

/// Resolve a user-typed command to its canonical name via the COMMANDS table.
fn resolve_command(input: &str) -> Option<&'static str> {
    COMMANDS
        .iter()
        .find(|c| c.name == input || c.aliases.contains(&input))
        .map(|c| c.name)
}

/// Tab-complete the given input. Returns the completed string (may be unchanged).
pub fn tab_complete(input: &str) -> String {
    let lower = input.to_lowercase();

    // Build all completable strings from the COMMANDS table
    let mut candidates: Vec<String> = Vec::new();
    for cmd in COMMANDS {
        // Primary name and aliases as top-level candidates
        candidates.push(cmd.name.to_string());
        for alias in cmd.aliases {
            candidates.push((*alias).to_string());
        }
        // "name sub" for each subcommand
        for sub in cmd.subs {
            candidates.push(format!("{} {sub}", cmd.name));
        }
    }

    let matches: Vec<&str> = candidates
        .iter()
        .filter(|c| c.starts_with(&lower) && c.as_str() != lower)
        .map(String::as_str)
        .collect();

    match matches.len() {
        0 => input.to_string(),
        1 => format!("{} ", matches[0]),
        _ => {
            // Complete to longest common prefix
            let mut prefix = matches[0].to_string();
            for m in &matches[1..] {
                while !m.starts_with(prefix.as_str()) {
                    prefix.pop();
                }
            }
            if prefix.len() > input.len() {
                prefix
            } else {
                input.to_string()
            }
        }
    }
}

/// Common handler for RPC commands that return `AckResp`.
fn handle_ack(
    result: Result<Result<AckResp, impl std::fmt::Display>, tokio::time::error::Elapsed>,
    name: &str,
    success_msg: String,
) -> CommandResult {
    match result {
        Ok(Ok(ack)) if ack.success => CommandResult::Ok(success_msg),
        Ok(Ok(ack)) => CommandResult::Err(format!("{name} failed (error: {})", ack.error_code)),
        Ok(Err(e)) => CommandResult::Err(format!("{name} failed: {e}")),
        Err(_) => CommandResult::Err(format!("{name} timeout")),
    }
}

pub enum CommandResult {
    Ok(String),
    Err(String),
    Quit,
    Unknown(String),
    /// Long-running task spawned in background (status message, join handle)
    Background(String, tokio::task::JoinHandle<String>),
    /// The flight controller is rebooting (ESC-config mode switch): reattach
    /// and expect this mode.
    Reboot(EscBootMode),
    /// New ESC panel contents for one engine, and a status message.
    Esc(EscEngine, Box<EscView>, String),
}

pub async fn execute(input: &str, client: &HostClient<WireError>) -> CommandResult {
    let parts: Vec<&str> = input.split_whitespace().collect();
    if parts.is_empty() {
        return CommandResult::Ok(String::new());
    }

    let cmd = parts[0].to_lowercase();
    let canonical = resolve_command(&cmd);

    match canonical {
        Some("quit") => CommandResult::Quit,
        Some("arm") => cmd_arm(client).await,
        Some("esc") => cmd_esc(&parts[1..], client).await,
        Some("beep") => cmd_beep(parts.get(1).copied(), client).await,
        Some("disarm") => cmd_disarm(client).await,
        Some("estop") => cmd_estop(client).await,
        Some("throttle") => {
            if parts.len() < 2 {
                return CommandResult::Err("Usage: throttle <0-100>".into());
            }
            match parts[1].parse::<u8>() {
                Ok(p) if p <= 100 => cmd_throttle(client, p).await,
                _ => CommandResult::Err("Throttle must be 0-100".into()),
            }
        }
        Some("elevon") => {
            if parts.len() < 3 {
                return CommandResult::Err("Usage: elevon <left> <right>".into());
            }
            let left = parts[1].parse::<i8>();
            let right = parts[2].parse::<i8>();
            match (left, right) {
                (Ok(l), Ok(r)) if (-100..=100).contains(&l) && (-100..=100).contains(&r) => {
                    cmd_elevon(client, l, r).await
                }
                _ => CommandResult::Err("Elevon values must be -100 to 100".into()),
            }
        }
        Some("mode") => {
            if parts.len() < 2 {
                return CommandResult::Err("Usage: mode <manual|stab|althold>".into());
            }
            match parts[1].to_lowercase().as_str() {
                "manual" | "man" => cmd_mode(client, ControlMode::Manual).await,
                "stabilized" | "stab" => cmd_mode(client, ControlMode::Stabilized).await,
                "althold" | "altitudehold" => cmd_mode(client, ControlMode::AltitudeHold).await,
                _ => CommandResult::Err("Mode must be: manual, stab, or althold".into()),
            }
        }
        Some("heading") => {
            if parts.len() < 2 {
                return CommandResult::Err("Usage: heading hold [deg] | heading off".into());
            }
            match parts[1].to_lowercase().as_str() {
                "hold" => match parts.get(2) {
                    Some(deg_str) => match deg_str
                        .parse::<f32>()
                        .ok()
                        .and_then(elle_rpc_host::pid::heading_cdeg)
                    {
                        Some(cdeg) => cmd_heading_hold(client, cdeg).await,
                        None => CommandResult::Err("Heading degrees must be a number".into()),
                    },
                    None => cmd_heading_hold_current(client).await,
                },
                "off" => cmd_heading_off(client).await,
                _ => CommandResult::Err("Usage: heading hold [deg] | heading off".into()),
            }
        }
        Some("ulog") => {
            if parts.len() < 2 {
                return CommandResult::Err(
                    "Usage: ulog <info|start|stop|extract [file]|erase>".into(),
                );
            }
            match parts[1].to_lowercase().as_str() {
                "info" => cmd_ulog_info(client).await,
                "start" => cmd_ulog_start(client).await,
                "stop" => cmd_ulog_stop(client).await,
                "extract" => {
                    let filename = parts.get(2).map(|s| s.to_string()).unwrap_or_else(|| {
                        format!(
                            "flight_{}.ulg",
                            chrono::Local::now().format("%Y%m%d_%H%M%S")
                        )
                    });
                    let client_clone = client.clone();
                    let fname = filename.clone();
                    let handle =
                        tokio::spawn(
                            async move { cmd_ulog_extract_bg(&client_clone, &fname).await },
                        );
                    CommandResult::Background(format!("Extracting ULog to {filename}..."), handle)
                }
                "erase" => cmd_ulog_erase(client).await,
                _ => CommandResult::Err(
                    "ulog subcommand must be: info, start, stop, extract, or erase".into(),
                ),
            }
        }
        Some("pid") => {
            if parts.len() < 9 {
                return CommandResult::Err(
                    "Usage: pid <Pkp> <Pki> <Pkd> <Rkp> <Rki> <Rkd> <scale> <ilimit>".into(),
                );
            }
            let parse = || -> Option<elle_rpc_host::pid::PidGains> {
                Some(elle_rpc_host::pid::PidGains {
                    pitch_kp: parts[1].parse().ok()?,
                    pitch_ki: parts[2].parse().ok()?,
                    pitch_kd: parts[3].parse().ok()?,
                    roll_kp: parts[4].parse().ok()?,
                    roll_ki: parts[5].parse().ok()?,
                    roll_kd: parts[6].parse().ok()?,
                    scale: parts[7].parse().ok()?,
                    i_limit: parts[8].parse().ok()?,
                })
            };
            match parse() {
                Some(gains) => cmd_set_pid_gains(client, &gains).await,
                None => CommandResult::Err("All PID arguments must be valid floats".into()),
            }
        }
        Some("autotune") => {
            if parts.len() < 2 {
                return CommandResult::Err(AUTOTUNE_USAGE.into());
            }
            match parts[1].to_lowercase().as_str() {
                "abort" | "stop" => cmd_autotune_abort(client).await,
                "pitch" | "roll" => {
                    let axis: u8 = if parts[1].to_lowercase() == "pitch" {
                        elle_rpc_icd::AUTOTUNE_AXIS_PITCH
                    } else {
                        elle_rpc_icd::AUTOTUNE_AXIS_ROLL
                    };
                    match parse_autotune(&parts[2..]) {
                        Ok(run) => cmd_autotune_start(client, axis, run).await,
                        Err(e) => CommandResult::Err(e),
                    }
                }
                _ => {
                    CommandResult::Err("autotune subcommand must be: pitch, roll, or abort".into())
                }
            }
        }
        Some("savepid") => cmd_savepid(client).await,
        Some("clearpid") => cmd_clearpid(client).await,
        Some("mag") => {
            if parts.len() >= 2 && parts[1].to_lowercase() == "cal" {
                if parts.len() >= 3 {
                    match parts[2].to_lowercase().as_str() {
                        "start" => cmd_mag_cal_start(client).await,
                        "clear" => cmd_mag_cal_clear(client).await,
                        _ => CommandResult::Err("Usage: mag cal [start|clear]".into()),
                    }
                } else {
                    cmd_mag_cal_status(client).await
                }
            } else {
                CommandResult::Err("Usage: mag cal [start|clear]".into())
            }
        }
        Some("level") => {
            if parts.len() >= 2 && parts[1].to_lowercase() == "cal" {
                if parts.len() >= 3 {
                    match parts[2].to_lowercase().as_str() {
                        "start" => cmd_level_cal_start(client).await,
                        "clear" => cmd_level_cal_clear(client).await,
                        _ => CommandResult::Err("Usage: level cal [start|clear]".into()),
                    }
                } else {
                    cmd_level_cal_status(client).await
                }
            } else {
                CommandResult::Err("Usage: level cal [start|clear]".into())
            }
        }
        Some("help") => {
            // Generate help from COMMANDS table
            let names: Vec<&str> = COMMANDS
                .iter()
                .filter(|c| c.name != "help" && c.name != "quit")
                .map(|c| c.name)
                .collect();
            CommandResult::Ok(format!("{} | help | quit", names.join(" ")))
        }
        _ => CommandResult::Unknown(cmd),
    }
}

async fn cmd_arm(client: &HostClient<WireError>) -> CommandResult {
    let ack = timeout(CMD_TIMEOUT, client.send_resp::<ArmEndpoint>(&())).await;
    match handle_ack(ack, "Arm", String::new()) {
        CommandResult::Ok(_) => match arm::outcome(client).await {
            arm::Outcome::Armed => CommandResult::Ok(arm::Outcome::Armed.text().into()),
            o => CommandResult::Err(o.text().into()),
        },
        refused => refused,
    }
}

/// `beep <1-5>`: DShot beep command on the engines (disarmed; plays once
/// they are at rest). AM32: 1 and 5 are the same tone.
async fn cmd_beep(arg: Option<&str>, client: &HostClient<WireError>) -> CommandResult {
    let Some(tone) = arg
        .and_then(|a| a.parse::<u8>().ok())
        .filter(|t| (1..=5).contains(t))
    else {
        return CommandResult::Err("Usage: beep <1-5>".into());
    };
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<EngineBeepEndpoint>(&tone)).await,
        "Beep",
        format!("Beep{tone} sent (refused while armed)"),
    )
}

async fn cmd_disarm(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<DisarmEndpoint>(&())).await,
        "Disarm",
        "DISARMED".into(),
    )
}

async fn cmd_estop(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<EmergencyStopEndpoint>(&())).await,
        "E-Stop",
        "EMERGENCY STOP EXECUTED".into(),
    )
}

async fn cmd_throttle(client: &HostClient<WireError>, percent: u8) -> CommandResult {
    handle_ack(
        timeout(
            CMD_TIMEOUT,
            client.send_resp::<SetThrottleEndpoint>(&SetThrottleReq { percent }),
        )
        .await,
        "Throttle",
        format!("Throttle requested: {percent}% (ignored by rpc-rc builds)"),
    )
}

async fn cmd_elevon(client: &HostClient<WireError>, left: i8, right: i8) -> CommandResult {
    handle_ack(
        timeout(
            CMD_TIMEOUT,
            client.send_resp::<SetElevonsEndpoint>(&SetElevonsReq { left, right }),
        )
        .await,
        "Elevon",
        format!("Elevons requested: L={left} R={right} (ignored by rpc-rc builds)"),
    )
}

async fn cmd_mode(client: &HostClient<WireError>, mode: ControlMode) -> CommandResult {
    handle_ack(
        timeout(
            CMD_TIMEOUT,
            client.send_resp::<SetControlModeEndpoint>(&SetControlModeReq { mode }),
        )
        .await,
        "Mode",
        format!("Mode requested: {mode:?} (ignored by rpc-rc builds)"),
    )
}

async fn cmd_heading_hold(client: &HostClient<WireError>, heading_cdeg: i16) -> CommandResult {
    handle_ack(
        timeout(
            CMD_TIMEOUT,
            client.send_resp::<SetHeadingHoldEndpoint>(&SetHeadingHoldReq {
                enabled: true,
                heading_cdeg,
            }),
        )
        .await,
        "Heading hold",
        format!(
            "Heading hold: ENGAGED @ {:.1}\u{00B0}",
            heading_cdeg as f32 / 100.0
        ),
    )
}

/// Lock heading hold to the current attitude's yaw (mirrors the RC "engage on current
/// heading" behavior for bench testing without a transmitter).
async fn cmd_heading_hold_current(client: &HostClient<WireError>) -> CommandResult {
    match timeout(CMD_TIMEOUT, client.send_resp::<GetAttitudeEndpoint>(&())).await {
        Ok(Ok(att)) => cmd_heading_hold(client, att.yaw_cdeg).await,
        Ok(Err(e)) => CommandResult::Err(format!("Heading hold failed: {e}")),
        Err(_) => CommandResult::Err("Heading hold: attitude query timeout".into()),
    }
}

async fn cmd_heading_off(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(
            CMD_TIMEOUT,
            client.send_resp::<SetHeadingHoldEndpoint>(&SetHeadingHoldReq {
                enabled: false,
                heading_cdeg: 0,
            }),
        )
        .await,
        "Heading hold",
        "Heading hold: DISENGAGED".into(),
    )
}

async fn cmd_set_pid_gains(
    client: &HostClient<WireError>,
    g: &elle_rpc_host::pid::PidGains,
) -> CommandResult {
    use elle_rpc_host::pid::{Sent, send_gains};
    match send_gains(client, g, CMD_TIMEOUT).await {
        Ok(sent) => CommandResult::Ok(format!(
            "PID: P({}/{}/{}) R({}/{}/{}) scale={} ilim={}{}",
            g.pitch_kp,
            g.pitch_ki,
            g.pitch_kd,
            g.roll_kp,
            g.roll_ki,
            g.roll_kd,
            g.scale,
            g.i_limit,
            if sent == Sent::Fixed {
                " (older firmware: fixed-point endpoint)"
            } else {
                ""
            }
        )),
        Err(e) => CommandResult::Err(format!("PID gains not set: {e}")),
    }
}

async fn cmd_ulog_info(client: &HostClient<WireError>) -> CommandResult {
    match timeout(CMD_TIMEOUT, client.send_resp::<GetULogInfoEndpoint>(&())).await {
        Ok(Ok(info)) => {
            let region_mb = info.region_total as f64 / (1024.0 * 1024.0);
            let used_kb = info.bytes_used as f64 / 1024.0;
            let remaining_mb =
                info.region_total.saturating_sub(info.bytes_used) as f64 / (1024.0 * 1024.0);
            let pct = if info.region_total > 0 {
                info.bytes_used as f64 / info.region_total as f64 * 100.0
            } else {
                0.0
            };
            let rec = if info.recording { "YES" } else { "no" };
            CommandResult::Ok(format!(
                "ULog: rec={rec} | {used_kb:.1} KB used ({pct:.1}%) | {remaining_mb:.1}/{region_mb:.1} MB free | {items} items",
                items = info.items_stored,
            ))
        }
        Ok(Err(e)) => CommandResult::Err(format!("ULog info failed: {e}")),
        Err(_) => CommandResult::Err("ULog info timeout".into()),
    }
}

async fn cmd_ulog_start(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StartULogEndpoint>(&())).await,
        "ULog start",
        "ULog start requested (REC shows it running)".into(),
    )
}

async fn cmd_ulog_stop(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StopULogEndpoint>(&())).await,
        "ULog stop",
        "ULog stop requested (REC goes out)".into(),
    )
}

/// Background ULog extraction — runs in a spawned tokio task, returns a status string.
async fn cmd_ulog_extract_bg(client: &HostClient<WireError>, filename: &str) -> String {
    const POLL_TIMEOUT: Duration = Duration::from_secs(10);
    const RETRY_DELAY: Duration = Duration::from_millis(50); // Flash ops complete in <20ms
    const MAX_RETRIES: u32 = 200; // 10 seconds max wait for pending (200 × 50ms)

    // Stop recording first to avoid signal contention on FLASH_REQUEST_SIGNAL
    let _ = timeout(CMD_TIMEOUT, client.send_resp::<StopULogEndpoint>(&())).await;
    // Brief delay to let firmware flush its buffer
    tokio::time::sleep(Duration::from_millis(500)).await;

    let mut file = match tokio::fs::File::create(filename).await {
        Ok(f) => f,
        Err(e) => return format!("ERROR: Failed to create file: {e}"),
    };

    let mut total_bytes: u64 = 0;
    let mut chunk_count: u32 = 0;
    let start_time = std::time::Instant::now();

    loop {
        // Poll with retries for pending/timeout states
        let mut retries = 0;
        let mut rpc_timeouts = 0u32;
        let resp = loop {
            match timeout(POLL_TIMEOUT, client.send_resp::<ReadULogChunkEndpoint>(&())).await {
                Ok(Ok(resp)) => {
                    if resp.pending {
                        retries += 1;
                        if retries >= MAX_RETRIES {
                            if total_bytes > 0 {
                                // Got some data before stalling — finish gracefully
                                break None;
                            }
                            return "ERROR: ULog read timed out (device not responding)".into();
                        }
                        tokio::time::sleep(RETRY_DELAY).await;
                        continue;
                    }
                    break Some(resp);
                }
                Ok(Err(e)) => return format!("ERROR: ULog read failed: {e}"),
                Err(_) => {
                    // RPC timeout — retry a few times before giving up
                    rpc_timeouts += 1;
                    if rpc_timeouts >= 3 {
                        if total_bytes > 0 {
                            break None; // finish with what we have
                        }
                        return "ERROR: ULog read timeout (no RPC response)".into();
                    }
                    tokio::time::sleep(RETRY_DELAY).await;
                    continue;
                }
            }
        };

        let Some(resp) = resp else { break };

        if !resp.data.is_empty() {
            if let Err(e) = file.write_all(&resp.data).await {
                return format!("ERROR: File write failed: {e}");
            }
            total_bytes += resp.data.len() as u64;
            chunk_count += 1;
        }

        if !resp.has_more {
            break;
        }
    }

    if let Err(e) = file.flush().await {
        return format!("ERROR: File flush failed: {e}");
    }

    let elapsed = start_time.elapsed();

    if total_bytes == 0 {
        let _ = tokio::fs::remove_file(filename).await;
        "No ULog data on device".into()
    } else {
        let rate_kbs = total_bytes as f64 / elapsed.as_secs_f64() / 1024.0;
        format!(
            "Extracted {} bytes ({} chunks) to {} in {:.1}s ({:.1} KB/s)",
            total_bytes,
            chunk_count,
            filename,
            elapsed.as_secs_f64(),
            rate_kbs
        )
    }
}

async fn cmd_ulog_erase(client: &HostClient<WireError>) -> CommandResult {
    const ERASE_TIMEOUT: Duration = Duration::from_secs(30);
    let result = timeout(ERASE_TIMEOUT, client.send_resp::<EraseULogEndpoint>(&())).await;
    if let Ok(Ok(ack)) = &result
        && !ack.success
        && ack.error_code == ULOG_ERR_NO_REGION
    {
        return CommandResult::Err("this board keeps no recordings in flash".into());
    }
    handle_ack(
        result,
        "ULog erase",
        "ULog flash erase requested (refused while armed)".into(),
    )
}

const AUTOTUNE_USAGE: &str =
    "Usage: autotune <pitch|roll> [relay_deg] [cycles] [tl|zn|so] | autotune abort";

/// What an autotune run starts with.
#[derive(Debug, PartialEq)]
struct AutotuneRun {
    relay_deg_x10: u8,
    cycles: u8,
    rule: u8,
}

/// `[relay_deg] [cycles] [rule]`. A missing argument gets its default; one that
/// does not parse is an error, never the default (`3deg` must not run at 5°).
fn parse_autotune(args: &[&str]) -> Result<AutotuneRun, String> {
    let bad = |a: &str| format!("unexpected {a:?}. {AUTOTUNE_USAGE}");
    let relay_deg = args
        .first()
        .map_or(Ok(5.0), |a| a.parse::<f32>().map_err(|_| bad(a)))?;
    let cycles = args
        .get(1)
        .map_or(Ok(6), |a| a.parse::<u8>().map_err(|_| bad(a)))?;
    let rule = match args.get(2).map(|a| a.to_lowercase()).as_deref() {
        None | Some("tl") => 0, // TyreusLuyben
        Some("zn") => 1,
        Some("so") => 2,
        Some(a) => return Err(bad(a)),
    };
    if let Some(a) = args.get(3) {
        return Err(bad(a));
    }
    if !(1..=AUTOTUNE_MAX_CYCLES).contains(&cycles) {
        return Err(format!("autotune cycles must be 1-{AUTOTUNE_MAX_CYCLES}"));
    }
    Ok(AutotuneRun {
        relay_deg_x10: elle_rpc_host::pid::relay_deg_x10(relay_deg)?,
        cycles,
        rule,
    })
}

async fn cmd_autotune_start(
    client: &HostClient<WireError>,
    axis: u8,
    run: AutotuneRun,
) -> CommandResult {
    let AutotuneRun {
        relay_deg_x10,
        cycles,
        rule,
    } = run;
    let relay_deg = f32::from(relay_deg_x10) / 10.0;
    let req = StartAutotuneReq {
        axis,
        relay_deg_x10,
        num_cycles: cycles,
        rule,
    };
    let axis_name = if axis == elle_rpc_icd::AUTOTUNE_AXIS_PITCH {
        "pitch"
    } else {
        "roll"
    };
    let rule_name = match rule {
        1 => "ZieglerNichols",
        2 => "SomeOvershoot",
        _ => "TyreusLuyben",
    };
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StartAutotuneEndpoint>(&req)).await,
        "Autotune start",
        format!(
            "Autotune requested: {axis_name} relay={relay_deg}° cycles={cycles} rule={rule_name}"
        ),
    )
}

async fn cmd_autotune_abort(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<AbortAutotuneEndpoint>(&())).await,
        "Autotune abort",
        "Autotune abort requested".into(),
    )
}

async fn cmd_savepid(client: &HostClient<WireError>) -> CommandResult {
    let req = StartAutotuneReq {
        axis: elle_rpc_icd::AUTOTUNE_AXIS_SAVE_PID,
        relay_deg_x10: 0,
        num_cycles: 0,
        rule: 0,
    };
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StartAutotuneEndpoint>(&req)).await,
        "PID save",
        "PID gains save requested (refused while armed)".into(),
    )
}

async fn cmd_clearpid(client: &HostClient<WireError>) -> CommandResult {
    let req = StartAutotuneReq {
        axis: elle_rpc_icd::AUTOTUNE_AXIS_ERASE_PID,
        relay_deg_x10: 0,
        num_cycles: 0,
        rule: 0,
    };
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StartAutotuneEndpoint>(&req)).await,
        "PID clear",
        "PID gains clear requested (calibrations kept; refused while armed)".into(),
    )
}

async fn cmd_mag_cal_start(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StartMagCalEndpoint>(&())).await,
        "Mag cal start",
        "Mag cal requested (refused while armed) — rotate board in all orientations for ~30s"
            .into(),
    )
}

async fn cmd_mag_cal_clear(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<ClearMagCalEndpoint>(&())).await,
        "Mag cal clear",
        "Mag cal clear requested (refused while armed)".into(),
    )
}

async fn cmd_mag_cal_status(client: &HostClient<WireError>) -> CommandResult {
    match timeout(CMD_TIMEOUT, client.send_resp::<GetMagCalEndpoint>(&())).await {
        Ok(Ok(cal)) => {
            let status = if cal.collecting {
                format!("COLLECTING ({} samples)", cal.samples)
            } else if cal.calibrated {
                "CALIBRATED".into()
            } else {
                "UNCALIBRATED".into()
            };
            CommandResult::Ok(format!(
                "Mag cal: {} | Offsets: X={:.0} Y={:.0} Z={:.0}",
                status, cal.offset_x, cal.offset_y, cal.offset_z
            ))
        }
        Ok(Err(e)) => CommandResult::Err(format!("Mag cal status failed: {e}")),
        Err(_) => CommandResult::Err("Mag cal status timeout".into()),
    }
}

async fn cmd_level_cal_start(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<StartLevelCalEndpoint>(&())).await,
        "Level cal start",
        "Level cal requested (refused while armed) — hold the aircraft still at its reference attitude (~3s)".into(),
    )
}

async fn cmd_level_cal_clear(client: &HostClient<WireError>) -> CommandResult {
    handle_ack(
        timeout(CMD_TIMEOUT, client.send_resp::<ClearLevelCalEndpoint>(&())).await,
        "Level cal clear",
        "Level cal clear requested (refused while armed)".into(),
    )
}

async fn cmd_level_cal_status(client: &HostClient<WireError>) -> CommandResult {
    match timeout(CMD_TIMEOUT, client.send_resp::<GetLevelCalEndpoint>(&())).await {
        Ok(Ok(cal)) => CommandResult::Ok(format_level_cal(&cal)),
        Ok(Err(e)) => CommandResult::Err(format!("Level cal status failed: {e}")),
        Err(_) => CommandResult::Err("Level cal status timeout".into()),
    }
}

/// One-line level cal status, shared with `direct level-cal status`.
pub fn format_level_cal(cal: &LevelCalResp) -> String {
    let status = if cal.collecting {
        "COLLECTING"
    } else if cal.calibrated {
        "CALIBRATED"
    } else {
        "UNCALIBRATED"
    };
    // Sign convention: what the uncorrected attitude reads with the airframe level.
    format!(
        "Level cal: {status} | Board offset: roll {:+.2}° pitch {:+.2}°",
        cal.roll_deg, cal.pitch_deg
    )
}

const ESC_USAGE: &str =
    "esc [enter|exit|connect|show|set|backup|restore|melody|run] [left|right] ...";

/// `esc ...`: ESC configuration (proposal 0002). Every operation on one ESC
/// starts with the bootloader handshake, which also identifies it.
async fn cmd_esc(args: &[&str], client: &HostClient<WireError>) -> CommandResult {
    let Some((&sub, rest)) = args.split_first() else {
        return match esc::mode(client).await {
            Ok(EscBootMode::EscConfig) => CommandResult::Ok("ESC CONFIG boot".into()),
            Ok(EscBootMode::Normal) => {
                CommandResult::Ok("normal boot (esc enter: reboot into ESC config)".into())
            }
            Err(e) => CommandResult::Err(format!("{e:#}")),
        };
    };
    // Optional engine (default left), then the rest. A word that is neither an
    // engine nor what the subcommand takes next is an error, never "left":
    // `esc run rigth` must not run the left ESC.
    let (engine, rest) = match rest.first().map(|s| esc::parse_engine(s)) {
        Some(Ok(e)) => (e, &rest[1..]),
        _ => (EscEngine::Left, rest),
    };
    let looks_like_path = |a: &str| a.contains('/') || a.contains('.');
    let bad = match sub {
        "connect" | "show" | "run" | "enter" | "exit" => rest.first().copied(),
        "set" => rest.iter().copied().find(|a| !a.contains('=')),
        // At most one file, and it must look like one.
        "backup" | "restore" => match rest {
            [] => None,
            [file, extra @ ..] if looks_like_path(file) => extra.first().copied(),
            [word, ..] => Some(*word),
        },
        _ => None,
    };
    if let Some(a) = bad {
        return CommandResult::Err(format!(
            "unexpected {a:?} (engine is left or right; files need a / or .). Usage: {ESC_USAGE}"
        ));
    }
    let name = esc::engine_name(engine);
    let r: anyhow::Result<CommandResult> = async {
        Ok(match sub {
            "enter" => {
                esc::enter(client).await?;
                CommandResult::Reboot(EscBootMode::EscConfig)
            }
            "exit" => {
                esc::exit(client).await?;
                CommandResult::Reboot(EscBootMode::Normal)
            }
            "connect" | "show" => {
                let c = esc::connect(client, engine).await?;
                let block = esc::read(client, engine).await?;
                let msg = format!("{name} ESC 0x{:04X} {}", c.info.device_id, c.name);
                CommandResult::Esc(
                    engine,
                    Box::new(EscView {
                        connected: Some(c),
                        settings: Some(block),
                    }),
                    msg,
                )
            }
            "set" => {
                let owned: Vec<String> = rest.iter().map(|s| (*s).to_string()).collect();
                let edits = esc::parse_edits(&owned)?;
                let c = esc::connect(client, engine).await?;
                let changes = esc::set(client, engine, &edits).await?;
                let block = esc::read(client, engine).await?;
                let msg = if changes.is_empty() {
                    format!("{name}: no change")
                } else {
                    let list: Vec<String> = changes
                        .iter()
                        .map(|c| format!("{} {} -> {}", c.field, c.before, c.after))
                        .collect();
                    format!("{name}: {} (written, verified)", list.join(", "))
                };
                CommandResult::Esc(
                    engine,
                    Box::new(EscView {
                        connected: Some(c),
                        settings: Some(block),
                    }),
                    msg,
                )
            }
            "backup" => {
                let c = esc::connect(client, engine).await?;
                let data = esc::read_backup(client, engine, &c.info).await?;
                let path = match rest.first() {
                    Some(p) => std::path::PathBuf::from(p),
                    None => {
                        let dir = esc::backup_dir();
                        std::fs::create_dir_all(&dir)?;
                        dir.join(esc::backup_name(engine, &c.info))
                    }
                };
                esc::save_backup(&path, &data)?;
                CommandResult::Ok(format!("{name} backup saved to {}", path.display()))
            }
            "restore" => {
                let Some(file) = rest.first() else {
                    return Ok(CommandResult::Err(
                        "Usage: esc restore <left|right> <file>".into(),
                    ));
                };
                let data = std::fs::read(file)?;
                let c = esc::connect(client, engine).await?;
                let changes = esc::restore(client, engine, &data).await?;
                let block = esc::read(client, engine).await?;
                CommandResult::Esc(
                    engine,
                    Box::new(EscView {
                        connected: Some(c),
                        settings: Some(block),
                    }),
                    format!("{name}: restored, {} field(s) changed", changes.len()),
                )
            }
            "melody" => {
                if rest.is_empty() {
                    return Ok(CommandResult::Err(
                        "Usage: esc melody <left|right> <rtttl|file|clear>".into(),
                    ));
                }
                let bytes = esc::melody_arg(&rest.join(" "))?;
                let c = esc::connect(client, engine).await?;
                let change = esc::set_melody(client, engine, &bytes).await?;
                let block = esc::read(client, engine).await?;
                CommandResult::Esc(
                    engine,
                    Box::new(EscView {
                        connected: Some(c),
                        settings: Some(block),
                    }),
                    format!(
                        "{name} melody: {} (was {}); esc run {name} plays it",
                        change.after, change.before
                    ),
                )
            }
            "run" => {
                esc::connect(client, engine).await?;
                esc::run(client, engine).await?;
                CommandResult::Esc(
                    engine,
                    Box::default(),
                    format!("{name}: app started (it resets into the bootloader without DShot)"),
                )
            }
            _ => CommandResult::Err(format!("Usage: {ESC_USAGE}")),
        })
    }
    .await;
    r.unwrap_or_else(|e| CommandResult::Err(format!("{e:#}")))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn autotune_defaults_only_fill_missing_arguments() {
        let run = |relay_deg_x10, cycles, rule| {
            Ok(AutotuneRun {
                relay_deg_x10,
                cycles,
                rule,
            })
        };
        assert_eq!(parse_autotune(&[]), run(50, 6, 0));
        assert_eq!(parse_autotune(&["3"]), run(30, 6, 0));
        assert_eq!(parse_autotune(&["2.5", "8", "ZN"]), run(25, 8, 1));
        for bad in [
            &["3deg"][..],
            &["tl"],
            &["3", "six"],
            &["3", "6", "xx"],
            &["3", "6", "tl", "7"],
            &["3", "0"],
            &["15"],
        ] {
            assert!(parse_autotune(bad).is_err(), "{bad:?}");
        }
    }
}
