//! TUI monitoring dashboard
//!
//! Streams live telemetry and logs from the flight controller with interactive commands.

pub(crate) mod commands;
mod horizon;
mod state;
mod ui;

use std::io;
use std::time::Duration;

use anyhow::Result;
use crossterm::ExecutableCommand;
use crossterm::event::{Event, KeyCode, KeyEventKind, KeyModifiers};
use crossterm::terminal::{
    EnterAlternateScreen, LeaveAlternateScreen, disable_raw_mode, enable_raw_mode,
};
use elle_rpc_icd::*;
use futures::StreamExt;
use postcard_rpc::host_client::MultiSubRxError;
use ratatui::Terminal;
use ratatui::backend::CrosstermBackend;

use elle_rpc_host::esc;
use elle_rpc_host::link::Link;

use self::commands::CommandResult;
use self::state::AppState;

/// How many slow (2 s) polls retry an unanswered ESC-mode query.
const ESC_MODE_TRIES: u8 = 5;

pub async fn run() -> Result<()> {
    // Connect to probe and set up RTT
    let mut first = Link::connect()?;
    let mut client = first.client.clone();
    let mut log_sub = first.events.take().expect("fresh link");
    let mut link = Some(first);

    // Initialize terminal
    enable_raw_mode()?;
    io::stdout().execute(EnterAlternateScreen)?;

    // Install panic hook to restore terminal
    let original_hook = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let _ = disable_raw_mode();
        let _ = io::stdout().execute(LeaveAlternateScreen);
        original_hook(info);
    }));

    let backend = CrosstermBackend::new(io::stdout());
    let mut terminal = Terminal::new(backend)?;

    let mut state = AppState::new();
    state.connected = true;

    // Fetch initial version
    let client_ref = &client;
    if let Ok(Ok(v)) = tokio::time::timeout(
        Duration::from_secs(2),
        client_ref.send_resp::<GetVersionEndpoint>(&()),
    )
    .await
    {
        state.version = Some(v);
    }

    // Fetch initial status
    if let Ok(Ok(s)) = tokio::time::timeout(
        Duration::from_secs(2),
        client_ref.send_resp::<GetStatusEndpoint>(&()),
    )
    .await
    {
        state.set_status(s);
    }
    // Older firmware never answers: don't wait long.
    if let Ok(Ok(b)) = tokio::time::timeout(
        Duration::from_millis(500),
        client_ref.send_resp::<GetBuildInfoEndpoint>(&()),
    )
    .await
    {
        state.pole_pairs = state::pole_pairs(&b.platform);
    }
    // Firmware without ESC configuration never answers: don't wait long.
    if let Ok(Ok(m)) = tokio::time::timeout(Duration::from_millis(500), esc::mode(&client)).await {
        state.esc_mode = Some(m);
    } else {
        state.esc_mode_tries = 1;
    }

    let mut tick_interval = tokio::time::interval(Duration::from_millis(100)); // 10Hz UI refresh
    let mut attitude_interval = tokio::time::interval(Duration::from_millis(100)); // 10Hz attitude poll
    let mut status_interval = tokio::time::interval(Duration::from_millis(500)); // 2Hz status poll
    let mut slow_interval = tokio::time::interval(Duration::from_secs(2)); // ULog info, time, perf
    let mut mag_interval = tokio::time::interval(Duration::from_millis(200)); // 5Hz mag poll
    let mut baro_interval = tokio::time::interval(Duration::from_secs(1)); // 1Hz baro poll
    let mut gnss_interval = tokio::time::interval(Duration::from_secs(1)); // 1Hz GNSS poll
    let mut rc_interval = tokio::time::interval(Duration::from_millis(50)); // 20Hz RC poll
    let mut ctrl_interval = tokio::time::interval(Duration::from_millis(100)); // 10Hz controller poll
    let mut engine_interval = tokio::time::interval(Duration::from_millis(200)); // 5Hz engine poll
    // ESC-config boot: the flight polls stop, so ping to keep the host link
    // fresh (the pure-RPC failsafe warns after 200 ms of silence).
    let mut esc_ping_interval = tokio::time::interval(Duration::from_millis(100));
    let mut event_stream = crossterm::event::EventStream::new();

    let mut log_sub_closed = false;
    // A retried ESC-mode query, run off the loop so an unanswered one never
    // holds up polling or the UI.
    let mut esc_mode_query: Option<tokio::task::JoinHandle<Option<EscBootMode>>> = None;

    let result = loop {
        tokio::select! {
            // Log subscription. Once the subscription reports IoClosed it stays
            // closed forever, so disable the branch to avoid a busy loop.
            result = log_sub.recv(), if !log_sub_closed => {
                match result {
                    Ok(msg) => state.push_log(msg),
                    Err(MultiSubRxError::Lagged(n)) => {
                        state.set_status_message(format!("log stream lagged, dropped {n}"));
                    }
                    Err(MultiSubRxError::IoClosed) => {
                        log_sub_closed = true;
                        state.set_status_message("log stream closed (device disconnected?)".to_string());
                    }
                }
            }

            // Keyboard input
            Some(Ok(evt)) = event_stream.next() => {
                if let Event::Key(key) = evt {
                    if key.kind != KeyEventKind::Press {
                        continue;
                    }
                    match (key.code, key.modifiers) {
                        (KeyCode::Char('c'), KeyModifiers::CONTROL) => break Ok(()),
                        (KeyCode::Char('d'), KeyModifiers::CONTROL) => break Ok(()),
                        (KeyCode::Enter, _) => {
                            let input = state.command_input.clone();
                            state.command_input.clear();
                            if !input.trim().is_empty() {
                                state.push_command_history(input.clone());
                                if input.trim_start().starts_with("esc") {
                                    // ESC operations take up to a few seconds: say so first.
                                    state.set_status_message(format!("{}...", input.trim()));
                                    terminal.draw(|f| ui::draw(f, &state))?;
                                }
                                match commands::execute(&input, &client).await {
                                    CommandResult::Ok(msg) => {
                                        if !msg.is_empty() {
                                            state.set_status_message(msg);
                                        }
                                    }
                                    CommandResult::Err(msg) => {
                                        state.set_status_message(format!("ERROR: {msg}"));
                                    }
                                    CommandResult::Quit => break Ok(()),
                                    CommandResult::Unknown(cmd) => {
                                        state.set_status_message(
                                            format!("Unknown command: {cmd} (? for help)")
                                        );
                                    }
                                    CommandResult::Background(msg, handle) => {
                                        state.set_status_message(msg);
                                        state.background_task = Some(handle);
                                    }
                                    CommandResult::Esc(engine, view, msg) => {
                                        state.esc[engine as usize] = *view;
                                        state.set_status_message(msg);
                                    }
                                    CommandResult::Reboot(want) => {
                                        state.set_status_message(
                                            "Rebooting the flight controller, reattaching...".into(),
                                        );
                                        terminal.draw(|f| ui::draw(f, &state))?;
                                        let old = link.take().expect("link held");
                                        let (mut new, mode) = match esc::reconnect(old).await {
                                            Ok(v) => v,
                                            Err(e) => break Err(e.context("reattach after the reboot")),
                                        };
                                        client = new.client.clone();
                                        log_sub = new.events.take().expect("fresh link");
                                        log_sub_closed = false;
                                        link = Some(new);
                                        state.esc_mode = Some(mode);
                                        state.esc = Default::default();
                                        state.esc_scroll = 0;
                                        state.esc_mode_tries = 0;
                                        if let Some(q) = esc_mode_query.take() {
                                            q.abort();
                                        }
                                        state.set_status_message(if mode == want {
                                            match mode {
                                                EscBootMode::EscConfig => "ESC CONFIG: esc connect left|right".into(),
                                                EscBootMode::Normal => "Normal boot".into(),
                                            }
                                        } else {
                                            "ERROR: the switch did not take (armed, an engine commanded, or the ULog file still closing?)".into()
                                        });
                                    }
                                }
                            }
                        }
                        (KeyCode::Char(c), _) => {
                            state.command_input.push(c);
                            state.history_index = None;
                        }
                        (KeyCode::PageDown, _) if state.esc_config() => {
                            state.esc_scroll = state.esc_scroll.saturating_add(state.esc_page.get());
                        }
                        (KeyCode::PageUp, _) if state.esc_config() => {
                            state.esc_scroll = state.esc_scroll.saturating_sub(state.esc_page.get());
                        }
                        (KeyCode::Tab, _) => {
                            state.command_input = commands::tab_complete(&state.command_input);
                        }
                        (KeyCode::Backspace, _) => {
                            state.command_input.pop();
                        }
                        (KeyCode::Esc, _) => {
                            state.command_input.clear();
                            state.history_index = None;
                        }
                        (KeyCode::Up, _) => {
                            if !state.command_history.is_empty() {
                                let idx = match state.history_index {
                                    Some(i) => (i + 1).min(state.command_history.len() - 1),
                                    None => 0,
                                };
                                state.history_index = Some(idx);
                                state.command_input = state.command_history[idx].clone();
                            }
                        }
                        (KeyCode::Down, _) => {
                            if let Some(idx) = state.history_index {
                                if idx == 0 {
                                    state.history_index = None;
                                    state.command_input.clear();
                                } else {
                                    state.history_index = Some(idx - 1);
                                    state.command_input =
                                        state.command_history[idx - 1].clone();
                                }
                            }
                        }
                        _ => {}
                    }
                }
            }

            // UI refresh tick
            _ = tick_interval.tick() => {
                // Check for stale connection
                if let Some(last) = state.last_poll {
                    state.connected = last.elapsed() < Duration::from_secs(5);
                }

                // A retried ESC-mode query has finished.
                if let Some(q) = &esc_mode_query
                    && q.is_finished()
                    && let Some(q) = esc_mode_query.take()
                {
                    match q.await {
                        Ok(Some(m)) => state.esc_mode = Some(m),
                        _ => state.esc_mode_tries += 1,
                    }
                }

                // Poll background task for completion
                if let Some(handle) = &mut state.background_task
                    && handle.is_finished()
                    && let Some(handle) = state.background_task.take()
                {
                    match handle.await {
                        Ok(msg) => state.set_status_message(msg),
                        Err(e) => state.set_status_message(format!("ERROR: Task failed: {e}")),
                    }
                }
            }

            // Periodic attitude poll (paused during background tasks to avoid RTT congestion)
            _ = attitude_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(a)) = tokio::time::timeout(
                    Duration::from_millis(200),
                    client.send_resp::<GetAttitudeEndpoint>(&()),
                ).await {
                    state.push_attitude(a);
                }
            }

            // Periodic status poll (armed, failsafe, mode)
            _ = status_interval.tick(), if state.background_task.is_none() => {
                if let Ok(Ok(s)) = tokio::time::timeout(
                    Duration::from_millis(200),
                    client.send_resp::<GetStatusEndpoint>(&()),
                ).await {
                    state.set_status(s);
                }
            }

            // Periodic ULog info + time + perf poll
            _ = slow_interval.tick(), if state.background_task.is_none() => {
                // Mode unknown (the first query failed): retry a few times, at
                // this slow rate, so an ESC-config boot is still noticed. Firmware
                // without the endpoint stops being asked after the last try.
                if state.esc_mode.is_none()
                    && esc_mode_query.is_none()
                    && (1..=ESC_MODE_TRIES).contains(&state.esc_mode_tries)
                {
                    let client = client.clone();
                    esc_mode_query = Some(tokio::spawn(async move {
                        tokio::time::timeout(Duration::from_millis(500), esc::mode(&client))
                            .await
                            .ok()
                            .and_then(Result::ok)
                    }));
                }
                if let Ok(Ok(info)) = tokio::time::timeout(
                    Duration::from_secs(1),
                    client.send_resp::<GetULogInfoEndpoint>(&()),
                ).await {
                    state.ulog_recording = info.recording;
                }
                if let Ok(Ok(ms)) = tokio::time::timeout(
                    Duration::from_secs(1),
                    client.send_resp::<GetTimeEndpoint>(&()),
                ).await {
                    state.device_time_ms = Some(ms);
                }
                if let Ok(Ok(p)) = tokio::time::timeout(
                    Duration::from_secs(1),
                    client.send_resp::<GetPerformanceEndpoint>(&()),
                ).await {
                    state.performance = Some(p);
                }
            }

            _ = esc_ping_interval.tick(), if state.background_task.is_none() && state.esc_config() => {
                if let Ok(Ok(())) = tokio::time::timeout(
                    Duration::from_millis(200),
                    client.send_resp::<PingEndpoint>(&()),
                ).await {
                    state.mark_poll_success();
                }
            }

            // Periodic magnetometer poll
            _ = mag_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(m)) = tokio::time::timeout(
                    Duration::from_millis(500),
                    client.send_resp::<GetMagnetometerEndpoint>(&()),
                ).await {
                    state.magnetometer = Some(m);
                    state.mark_poll_success();
                }
            }

            // Periodic barometer poll
            _ = baro_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(b)) = tokio::time::timeout(
                    Duration::from_secs(1),
                    client.send_resp::<GetBarometerEndpoint>(&()),
                ).await {
                    state.barometer = Some(b);
                    state.mark_poll_success();
                }
            }

            // Periodic GNSS poll
            _ = gnss_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(g)) = tokio::time::timeout(
                    Duration::from_secs(1),
                    client.send_resp::<GetGnssEndpoint>(&()),
                ).await {
                    state.gnss = Some(g);
                    state.mark_poll_success();
                }
            }

            // Periodic RC channels poll
            _ = rc_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(rc)) = tokio::time::timeout(
                    Duration::from_millis(100),
                    client.send_resp::<GetRcChannelsEndpoint>(&()),
                ).await {
                    state.rc_channels = Some(rc);
                    state.mark_poll_success();
                }
            }

            // Periodic controller output poll
            _ = ctrl_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(c)) = tokio::time::timeout(
                    Duration::from_millis(200),
                    client.send_resp::<GetControllerOutputEndpoint>(&()),
                ).await {
                    state.push_controller_output(c);
                    state.mark_poll_success();
                }
            }

            // Periodic engine telemetry poll
            _ = engine_interval.tick(), if state.background_task.is_none() && !state.esc_config() => {
                if let Ok(Ok(e)) = tokio::time::timeout(
                    Duration::from_millis(200),
                    client.send_resp::<GetEngineEndpoint>(&()),
                ).await {
                    state.engine = Some(e);
                    state.mark_poll_success();
                }
            }
        }

        // Render
        terminal.draw(|f| ui::draw(f, &state))?;
    };

    // Restore terminal
    disable_raw_mode()?;
    io::stdout().execute(LeaveAlternateScreen)?;

    // Signal the RTT worker to stop and wait for it to release the probe
    if let Some(link) = link {
        link.close();
    }

    result
}
