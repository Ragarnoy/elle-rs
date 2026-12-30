//! postcard-RPC dispatch using define_dispatch! macro
//!
//! Replaces the hand-rolled dispatch_rpc_request() with macro-generated dispatch.

use core::cell::Cell;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, Ordering};
use defmt::info;
use elle_config::profile::ULOG_CHUNK_SIZE;
use elle_rpc_icd::*;
use embassy_rp::aon_timer::AonTimer;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Sender;
use embassy_sync::signal::Signal;
use postcard_rpc::header::VarHeader;

use crate::rpc_esc::{
    handle_esc_connect, handle_esc_enter, handle_esc_exit, handle_esc_mode, handle_esc_name,
    handle_esc_read, handle_esc_read_eeprom, handle_esc_run, handle_esc_write_eeprom,
};
use crate::rpc_handlers::RpcCommand;

/// Radians to centidegrees: (180/PI) * 100
const RAD_TO_CDEG: f32 = 5729.578;

// ULog recording enable flag (checked by main loop before logging)
pub(crate) static ULOG_ENABLED: AtomicBool = AtomicBool::new(false);

// ULog transfer state machine
#[repr(u8)]
pub(crate) enum ULogState {
    Idle = 0,
    Reading = 1,
    Ready = 2,
    Empty = 3,
}

/// ULog transfer state (atomic for cross-context access)
pub(crate) static ULOG_STATE: AtomicU8 = AtomicU8::new(ULogState::Idle as u8);

/// Full queue item buffer (up to ULOG_CHUNK_SIZE bytes) from flash peek
pub(crate) static ULOG_ITEM_SIGNAL: Signal<
    CriticalSectionRawMutex,
    ([u8; ULOG_CHUNK_SIZE], usize),
> = Signal::new();

/// Fragment tracking: offset within current item
pub(crate) static ULOG_OFFSET: AtomicU16 = AtomicU16::new(0);
/// Total length of current item
pub(crate) static ULOG_ITEM_LEN: AtomicU16 = AtomicU16::new(0);

// Mag calibration observability statics
/// Mag cal offsets (readable by GetMagCal handler)
pub(crate) static MAG_CAL_OFFSET: Mutex<CriticalSectionRawMutex, Cell<(f32, f32, f32)>> =
    Mutex::new(Cell::new((0.0, 0.0, 0.0)));
/// One of `MAG_CAL_UNCALIBRATED`, `MAG_CAL_COLLECTING`, `MAG_CAL_CALIBRATED`.
pub(crate) static MAG_CAL_STATUS: AtomicU8 = AtomicU8::new(MAG_CAL_UNCALIBRATED);
pub(crate) const MAG_CAL_UNCALIBRATED: u8 = 0;
pub(crate) const MAG_CAL_COLLECTING: u8 = 1;
pub(crate) const MAG_CAL_CALIBRATED: u8 = 2;
/// Context passed to all RPC handlers
pub(crate) struct RpcContext {
    pub(crate) cmd_sender: Sender<'static, CriticalSectionRawMutex, RpcCommand, 16>,
    pub(crate) aon_timer: &'static AonTimer<'static>,
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Load the current ULog state from the atomic, converting to the enum.
fn load_ulog_state() -> ULogState {
    match ULOG_STATE.load(Ordering::Acquire) {
        0 => ULogState::Idle,
        1 => ULogState::Reading,
        2 => ULogState::Ready,
        3 => ULogState::Empty,
        _ => ULogState::Idle,
    }
}

/// Convert an `EngineUnitReading` (hardware) to an `EngineUnit` (ICD).
const fn engine_unit_from(r: &elle_hardware::dshot::EngineUnitReading) -> EngineUnit {
    EngineUnit {
        erpm: r.erpm,
        throttle: r.throttle,
        valid: r.valid,
        target_erpm: r.target_erpm,
        temperature: r.temperature,
        voltage_mv: r.voltage_mv,
        current_ma: r.current_ma,
    }
}

/// Send an RpcCommand via the context channel, returning AckResp.
fn send_cmd(ctx: &mut RpcContext, cmd: RpcCommand) -> AckResp {
    match ctx.cmd_sender.try_send(cmd) {
        Ok(()) => AckResp::ok(),
        Err(_) => AckResp::error(1),
    }
}

// ---------------------------------------------------------------------------
// Handlers
// ---------------------------------------------------------------------------

fn handle_set_throttle(ctx: &mut RpcContext, _hdr: VarHeader, req: SetThrottleReq) -> AckResp {
    send_cmd(ctx, RpcCommand::SetThrottle(req.percent))
}

fn handle_set_elevons(ctx: &mut RpcContext, _hdr: VarHeader, req: SetElevonsReq) -> AckResp {
    send_cmd(
        ctx,
        RpcCommand::SetElevons {
            left: req.left,
            right: req.right,
        },
    )
}

fn handle_set_control_mode(
    ctx: &mut RpcContext,
    _hdr: VarHeader,
    req: SetControlModeReq,
) -> AckResp {
    send_cmd(ctx, RpcCommand::SetMode(req.mode))
}

fn handle_set_heading_hold(
    ctx: &mut RpcContext,
    _hdr: VarHeader,
    req: SetHeadingHoldReq,
) -> AckResp {
    send_cmd(
        ctx,
        RpcCommand::SetHeadingHold {
            enabled: req.enabled,
            target_cdeg: req.heading_cdeg,
        },
    )
}

/// `AckResp` error code: beep tone outside 1-5.
pub const BEEP_BAD_TONE: u8 = 2;

/// Play DShot beep command 1-5 on the engines (bench). The loop refuses it
/// while armed; the DShot task plays it only with the engines at rest.
fn handle_engine_beep(ctx: &mut RpcContext, _hdr: VarHeader, tone: u8) -> AckResp {
    if !(1..=5).contains(&tone) {
        return AckResp::error(BEEP_BAD_TONE);
    }
    send_cmd(ctx, RpcCommand::Beep(tone))
}

fn handle_arm(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::Arm)
}

fn handle_disarm(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::Disarm)
}

fn handle_emergency_stop(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::EmergencyStop)
}

fn handle_get_status(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> StatusResp {
    let imu_status = elle_hardware::imu::IMU_STATUS.try_read();
    let state = crate::flight_state::FLIGHT_STATE.read_cached();
    StatusResp {
        armed: state.armed,
        failsafe: state.failsafe,
        mode: state.mode,
        imu_calibrated: imu_status.as_ref().is_ok_and(|s| s.calibrated),
        imu_error_count: imu_status.as_ref().map_or(0, |s| s.error_count),
        rc_age_ms: state.rc_age_ms,
        autotune_state: state.autotune_state,
    }
}

fn handle_get_attitude(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AttitudeResp {
    let att = elle_hardware::imu::ATTITUDE.read_cached();
    AttitudeResp {
        pitch_cdeg: (att.pitch * RAD_TO_CDEG) as i16,
        roll_cdeg: (att.roll * RAD_TO_CDEG) as i16,
        yaw_cdeg: (att.yaw * RAD_TO_CDEG) as i16,
        pitch_rate_cdeg: (att.pitch_rate * RAD_TO_CDEG) as i16,
        roll_rate_cdeg: (att.roll_rate * RAD_TO_CDEG) as i16,
        yaw_rate_cdeg: (att.yaw_rate * RAD_TO_CDEG) as i16,
    }
}

fn handle_get_performance(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> PerformanceResp {
    #[cfg(feature = "performance-monitoring")]
    {
        let pm = unsafe { &*core::ptr::addr_of!(elle_system::PERFORMANCE_MONITOR) };
        let imu = elle_hardware::timing::IMU_TIMING.snapshot();
        PerformanceResp {
            control_loop_avg_us: pm.control_loop.avg_us,
            control_loop_max_us: pm.control_loop.max_us,
            imu_avg_us: imu.avg_us,
            imu_max_us: imu.max_us,
        }
    }
    #[cfg(not(feature = "performance-monitoring"))]
    {
        PerformanceResp {
            control_loop_avg_us: 0,
            control_loop_max_us: 0,
            imu_avg_us: 0,
            imu_max_us: 0,
        }
    }
}

fn handle_reset_performance(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    info!("RPC: Reset performance counters");
    #[cfg(feature = "performance-monitoring")]
    unsafe {
        (*core::ptr::addr_of_mut!(elle_system::PERFORMANCE_MONITOR)).reset_all();
    }
    AckResp::ok()
}

fn handle_ping(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) {
    // Echo - nothing to do for () -> ()
}

/// Parse a decimal version component at compile time. Fails the build if it
/// is empty, not a number, or over 255 (VersionResp carries u8s).
const fn version_component(s: &str) -> u8 {
    let bytes = s.as_bytes();
    assert!(!bytes.is_empty(), "empty version component");
    let mut value: u32 = 0;
    let mut i = 0;
    while i < bytes.len() {
        let digit = bytes[i];
        assert!(digit.is_ascii_digit(), "non-numeric version component");
        value = value * 10 + (digit - b'0') as u32;
        assert!(value <= u8::MAX as u32, "version component over 255");
        i += 1;
    }
    value as u8
}

/// The workspace version (every crate shares it, so this is the firmware's).
const VERSION: VersionResp = VersionResp {
    major: version_component(env!("CARGO_PKG_VERSION_MAJOR")),
    minor: version_component(env!("CARGO_PKG_VERSION_MINOR")),
    patch: version_component(env!("CARGO_PKG_VERSION_PATCH")),
};

fn handle_get_version(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> VersionResp {
    VERSION
}

fn handle_get_magnetometer(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> MagnetometerResp {
    let mag = elle_hardware::imu::MAG.read_cached();
    MagnetometerResp {
        x: mag.x,
        y: mag.y,
        z: mag.z,
    }
}

fn handle_get_rc_channels(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> RcChannelsResp {
    if let Some(channels) = crate::rc_signal::RC_SIGNAL.try_take() {
        crate::rc_signal::RC_SIGNAL.signal(channels); // put back
        RcChannelsResp { channels }
    } else {
        RcChannelsResp { channels: [0; 16] }
    }
}

fn handle_get_barometer(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> BarometerResp {
    let baro = elle_hardware::imu::BARO.read_cached();
    BarometerResp {
        pressure_hpa: baro.pressure_hpa,
        temperature_c: baro.temperature_c,
        altitude_m: baro.altitude_m,
        vario_ms: baro.vario_ms,
    }
}

fn handle_get_engine(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> EngineResp {
    let eng = elle_hardware::dshot::ENGINE_CACHE.lock(|c| c.get());
    EngineResp {
        left: engine_unit_from(&eng.left),
        right: engine_unit_from(&eng.right),
    }
}

fn handle_start_ulog(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::StartULog)
}

fn handle_stop_ulog(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::StopULog)
}

fn handle_read_ulog_chunk(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> ULogReadResp {
    match load_ulog_state() {
        ULogState::Ready => {
            let offset = ULOG_OFFSET.load(Ordering::Acquire) as usize;
            let total = ULOG_ITEM_LEN.load(Ordering::Acquire) as usize;

            if let Some((item_data, _)) = ULOG_ITEM_SIGNAL.try_take() {
                let chunk_len = (total - offset).min(512);
                let mut data = heapless::Vec::new();
                let _ = data.extend_from_slice(&item_data[offset..offset + chunk_len]);
                let new_offset = offset + chunk_len;

                if new_offset >= total {
                    // Item fully sent — pop it and prefetch next
                    ULOG_STATE.store(ULogState::Reading as u8, Ordering::Release);
                    ULOG_OFFSET.store(0, Ordering::Release);
                    let _ = ctx.cmd_sender.try_send(RpcCommand::PopAndPeekULog);
                } else {
                    // More fragments of this item remain
                    ULOG_OFFSET.store(new_offset as u16, Ordering::Release);
                    ULOG_ITEM_SIGNAL.signal((item_data, total));
                }

                ULogReadResp {
                    data,
                    has_more: true,
                    pending: false,
                }
            } else {
                // Signal was taken between state check and try_take
                ULogReadResp {
                    data: heapless::Vec::new(),
                    has_more: true,
                    pending: true,
                }
            }
        }
        ULogState::Empty => {
            ULOG_STATE.store(ULogState::Idle as u8, Ordering::Release);
            ULogReadResp {
                data: heapless::Vec::new(),
                has_more: false,
                pending: false,
            }
        }
        ULogState::Idle => {
            // Start first read
            ULOG_STATE.store(ULogState::Reading as u8, Ordering::Release);
            let _ = ctx.cmd_sender.try_send(RpcCommand::ReadULogChunk);
            ULogReadResp {
                data: heapless::Vec::new(),
                has_more: true,
                pending: true,
            }
        }
        ULogState::Reading => {
            // Not ready yet
            ULogReadResp {
                data: heapless::Vec::new(),
                has_more: true,
                pending: true,
            }
        }
    }
}

fn handle_erase_ulog(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    if elle_hardware::flash::ULOG_FLASH_SIZE == 0 {
        // Rev B keeps no recordings in flash.
        return AckResp::error(ULOG_ERR_NO_REGION);
    }
    info!("RPC: ULog erase requested");
    send_cmd(ctx, RpcCommand::EraseULog)
}

fn handle_get_ulog_info(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> ULogInfoResp {
    use elle_hardware::flash::ULOG_FLASH_SIZE;
    use elle_hardware::flash::{ULOG_BYTES_USED, ULOG_ITEMS_STORED};

    ULogInfoResp {
        recording: ULOG_ENABLED.load(Ordering::Relaxed),
        region_total: ULOG_FLASH_SIZE as u32,
        bytes_used: ULOG_BYTES_USED.load(Ordering::Relaxed),
        items_stored: ULOG_ITEMS_STORED.load(Ordering::Relaxed),
    }
}

fn handle_get_time(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> u64 {
    ctx.aon_timer.now()
}

fn handle_get_controller_output(
    _ctx: &mut RpcContext,
    _hdr: VarHeader,
    _req: (),
) -> ControllerOutputResp {
    let out = crate::flight_state::CONTROLLER_OUTPUT.read_cached();
    ControllerOutputResp {
        pitch_correction_cp: (out.pitch_correction * 10000.0) as i16,
        roll_correction_cp: (out.roll_correction * 10000.0) as i16,
        pitch_setpoint_cdeg: (out.pitch_setpoint_deg * 100.0) as i16,
        roll_setpoint_cdeg: (out.roll_setpoint_deg * 100.0) as i16,
        elevon_left_us: out.elevon_left_us as u16,
        elevon_right_us: out.elevon_right_us as u16,
        engine_left_dshot: out.engine_left_dshot,
        engine_right_dshot: out.engine_right_dshot,
        heading_hold_active: out.heading_hold_active,
        heading_target_cdeg: (out.heading_target_deg * 100.0) as i16,
        heading_error_cdeg: (out.heading_error_deg * 100.0) as i16,
    }
}

/// Both PID endpoints: refuse gains the flash loader would refuse
/// (`SavedGains::is_valid`), so no client can apply, or `savepid` keep, gains
/// that the next boot would throw away (or a negative scale).
fn set_pid_gains(ctx: &mut RpcContext, config: elle_control::PidConfig) -> AckResp {
    if !elle_control::SavedGains::from(config).is_valid() {
        elle_hardware::elle_event!(
            warn,
            elle_hardware::event::EVT_PID_GAINS_REFUSED,
            "PID gains refused: out of range"
        );
        return AckResp::error(PID_ERR_INVALID);
    }
    send_cmd(ctx, RpcCommand::SetPidGains { config })
}

fn handle_set_pid_gains(ctx: &mut RpcContext, _hdr: VarHeader, req: SetPidGainsReq) -> AckResp {
    set_pid_gains(
        ctx,
        elle_control::PidConfig {
            kp_pitch: req.pitch_kp_x1000 as f32 / 1000.0,
            ki_pitch: req.pitch_ki_x1000 as f32 / 1000.0,
            kd_pitch: req.pitch_kd_x1000 as f32 / 1000.0,
            kp_roll: req.roll_kp_x1000 as f32 / 1000.0,
            ki_roll: req.roll_ki_x1000 as f32 / 1000.0,
            kd_roll: req.roll_kd_x1000 as f32 / 1000.0,
            scale: req.scale_x10000 as f32 / 10000.0,
            i_limit: req.i_limit_x10 as f32 / 10.0,
        },
    )
}

fn handle_set_pid_gains_f32(
    ctx: &mut RpcContext,
    _hdr: VarHeader,
    req: SetPidGainsF32Req,
) -> AckResp {
    set_pid_gains(
        ctx,
        elle_control::PidConfig {
            kp_pitch: req.pitch_kp,
            ki_pitch: req.pitch_ki,
            kd_pitch: req.pitch_kd,
            kp_roll: req.roll_kp,
            ki_roll: req.roll_ki,
            kd_roll: req.roll_kd,
            scale: req.scale,
            i_limit: req.i_limit,
        },
    )
}

// The ICD's cycle limit is what the autotuner can actually measure.
const _: () = assert!(AUTOTUNE_MAX_CYCLES as usize == elle_control::autotune::AUTOTUNE_MAX_CYCLES);

fn handle_start_autotune(ctx: &mut RpcContext, _hdr: VarHeader, req: StartAutotuneReq) -> AckResp {
    if !matches!(
        req.axis,
        AUTOTUNE_AXIS_PITCH | AUTOTUNE_AXIS_ROLL | AUTOTUNE_AXIS_SAVE_PID | AUTOTUNE_AXIS_ERASE_PID
    ) {
        return AckResp::error(AUTOTUNE_ERR_BAD_AXIS);
    }
    if matches!(req.axis, AUTOTUNE_AXIS_PITCH | AUTOTUNE_AXIS_ROLL)
        && !(1..=AUTOTUNE_MAX_CYCLES).contains(&req.num_cycles)
    {
        return AckResp::error(AUTOTUNE_ERR_BAD_CYCLES);
    }
    send_cmd(
        ctx,
        RpcCommand::StartAutotune {
            axis: req.axis,
            relay_deg_x10: req.relay_deg_x10,
            num_cycles: req.num_cycles,
            rule: req.rule,
        },
    )
}

fn handle_abort_autotune(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::AbortAutotune)
}

/// ASCII into a NUL-padded fixed field (truncated if longer).
const fn ascii_field<const N: usize>(s: &str) -> [u8; N] {
    let b = s.as_bytes();
    let mut out = [0u8; N];
    let mut i = 0;
    while i < N && i < b.len() {
        out[i] = b[i];
        i += 1;
    }
    out
}

fn handle_get_build_info(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> BuildInfoResp {
    let mut features = 0;
    if cfg!(feature = "rpc-rc") {
        features |= BUILD_FEATURE_RPC_RC;
    }
    if cfg!(feature = "gnss") {
        features |= BUILD_FEATURE_GNSS;
    }
    if cfg!(feature = "imu-raw-log") {
        features |= BUILD_FEATURE_IMU_RAW_LOG;
    }
    if cfg!(feature = "performance-monitoring") {
        features |= BUILD_FEATURE_PERF_MON;
    }
    if cfg!(feature = "tap-cal-lock") {
        features |= BUILD_FEATURE_TAP_CAL_LOCK;
    }
    if elle_config::BOARD_REV_B {
        features |= BUILD_FEATURE_BOARD_REV_B;
    }
    BuildInfoResp {
        platform: ascii_field(elle_config::PLATFORM_NAME),
        features,
        turn_comp: elle_config::AHRS_TURN_COMP as u8,
        accel_gate_g_x100: elle_config::AHRS_ACCEL_GATE_G.map_or(0, |g| (g * 100.0) as u16),
        loop_hz: elle_config::CONTROL_LOOP_FREQUENCY_HZ as u16,
        git: ascii_field(env!("ELLE_GIT_DESCRIBE")),
    }
}

fn handle_get_nav(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> NavResp {
    #[cfg(feature = "gnss")]
    if let Some(n) = crate::nav::NAV_LAST.lock(core::cell::Cell::get) {
        return NavResp {
            available: true,
            status: n.status,
            fix_age_ms: n.fix_age_ms,
            pos_n_m: n.pos_n_m,
            pos_e_m: n.pos_e_m,
            home_dist_m: n.home_dist_m,
            home_bearing_deg: n.home_bearing_deg,
            alt_rel_m: n.alt_rel_m,
            track_error_m: n.track_error_m,
            bank_demand_deg: n.bank_demand_deg,
        };
    }
    NavResp {
        available: false,
        status: 0,
        fix_age_ms: u16::MAX,
        pos_n_m: f32::NAN,
        pos_e_m: f32::NAN,
        home_dist_m: f32::NAN,
        home_bearing_deg: f32::NAN,
        alt_rel_m: f32::NAN,
        track_error_m: f32::NAN,
        bank_demand_deg: f32::NAN,
    }
}

fn handle_get_core1_load(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> Core1LoadResp {
    let w = elle_hardware::timing::core1_last_window();
    Core1LoadResp {
        wakes: w.wakes,
        busy_avg_us: w.busy_avg_us(),
        busy_max_us: w.busy_max_us,
        mag_max_us: w.mag_max_us,
        baro_max_us: w.baro_max_us,
        max_drain: w.max_drain,
    }
}

fn handle_start_mag_cal(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::StartMagCal)
}

fn handle_clear_mag_cal(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::ClearMagCal)
}

fn handle_start_level_cal(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::StartLevelCal)
}

fn handle_clear_level_cal(ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> AckResp {
    send_cmd(ctx, RpcCommand::ClearLevelCal)
}

fn handle_get_level_cal(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> LevelCalResp {
    let s = elle_hardware::imu::level_cal::status();
    LevelCalResp {
        roll_deg: s.roll_deg,
        pitch_deg: s.pitch_deg,
        calibrated: s.calibrated,
        collecting: s.collecting,
    }
}

fn handle_get_mag_cal(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> MagCalResp {
    let (ox, oy, oz) = MAG_CAL_OFFSET.lock(|c| c.get());
    let status = MAG_CAL_STATUS.load(Ordering::Relaxed);
    let samples = elle_hardware::imu::MAG_CAL_PROGRESS.load(Ordering::Relaxed);
    MagCalResp {
        offset_x: ox,
        offset_y: oy,
        offset_z: oz,
        calibrated: status == MAG_CAL_CALIBRATED,
        collecting: status == MAG_CAL_COLLECTING,
        samples,
    }
}

// `cfg_mask` is produced by the firmware against its own group list and read by
// the host against the ICD's name list. Nothing else ties the two together, so
// adding a group on one side would silently shift every key label on the other.
#[cfg(feature = "gnss")]
const _: () = assert!(
    elle_hardware::gnss::CFG_GROUP_COUNT == elle_rpc_icd::GNSS_CFG_KEY_COUNT,
    "GNSS config group count is out of step with GNSS_CFG_KEY_NAMES"
);

fn handle_get_gnss(_ctx: &mut RpcContext, _hdr: VarHeader, _req: ()) -> GnssResp {
    #[cfg(feature = "gnss")]
    {
        let gnss = elle_hardware::gnss::GNSS.read_cached();
        if gnss.sample_us != 0 || gnss.link_baud != 0 {
            return GnssResp {
                latitude: gnss.latitude_deg() as f32,
                longitude: gnss.longitude_deg() as f32,
                altitude_m: gnss.altitude_m,
                fix_quality: gnss.fix_quality,
                num_satellites: gnss.num_satellites,
                hdop: gnss.hdop,
                vel_n_ms: gnss.vel_n_ms,
                vel_e_ms: gnss.vel_e_ms,
                vel_d_ms: gnss.vel_d_ms,
                ground_speed_ms: gnss.ground_speed_ms,
                heading_motion_deg: gnss.heading_motion_deg,
                h_acc_m: gnss.h_acc_m,
                v_acc_m: gnss.v_acc_m,
                s_acc_ms: gnss.s_acc_ms,
                pvt_active: gnss.pvt_active,
                link_baud: gnss.link_baud,
                nav_rate_ms: gnss.nav_rate_ms,
                cfg_mask: gnss.cfg_mask,
                sats_in_view: gnss.sats_in_view,
            };
        }
    }
    GnssResp {
        latitude: 0.0,
        longitude: 0.0,
        altitude_m: 0.0,
        fix_quality: 0,
        num_satellites: 0,
        hdop: 99.9,
        vel_n_ms: 0.0,
        vel_e_ms: 0.0,
        vel_d_ms: 0.0,
        ground_speed_ms: 0.0,
        heading_motion_deg: 0.0,
        h_acc_m: 0.0,
        v_acc_m: 0.0,
        s_acc_ms: 0.0,
        pvt_active: false,
        link_baud: 0,
        nav_rate_ms: 0,
        cfg_mask: 0,
        sats_in_view: 0,
    }
}

// ---------------------------------------------------------------------------
// Dispatch table
// ---------------------------------------------------------------------------

use elle_system::rpc::{ElleWireSpawn, RttTx};

postcard_rpc::define_dispatch! {
    app: ElleApp;

    spawn_fn: elle_spawn;
    tx_impl: RttTx;
    spawn_impl: ElleWireSpawn;
    context: RpcContext;

    endpoints: {
        list: ENDPOINT_LIST;

        | EndpointTy                | kind      | handler                   |
        | ----------                | ----      | -------                   |
        | SetThrottleEndpoint       | blocking  | handle_set_throttle       |
        | SetElevonsEndpoint        | blocking  | handle_set_elevons        |
        | SetControlModeEndpoint    | blocking  | handle_set_control_mode   |
        | ArmEndpoint               | blocking  | handle_arm                |
        | DisarmEndpoint            | blocking  | handle_disarm             |
        | EmergencyStopEndpoint     | blocking  | handle_emergency_stop     |
        | GetStatusEndpoint         | blocking  | handle_get_status         |
        | GetAttitudeEndpoint       | blocking  | handle_get_attitude       |
        | GetPerformanceEndpoint    | blocking  | handle_get_performance    |
        | ResetPerformanceEndpoint  | blocking  | handle_reset_performance  |
        | PingEndpoint              | blocking  | handle_ping               |
        | GetVersionEndpoint        | blocking  | handle_get_version        |
        | GetMagnetometerEndpoint   | blocking  | handle_get_magnetometer   |
        | GetBarometerEndpoint      | blocking  | handle_get_barometer      |
        | GetEngineEndpoint         | blocking  | handle_get_engine         |
        | GetGnssEndpoint           | blocking  | handle_get_gnss           |
        | GetRcChannelsEndpoint     | blocking  | handle_get_rc_channels    |
        | StartULogEndpoint         | blocking  | handle_start_ulog         |
        | StopULogEndpoint          | blocking  | handle_stop_ulog          |
        | ReadULogChunkEndpoint     | blocking  | handle_read_ulog_chunk    |
        | EraseULogEndpoint         | blocking  | handle_erase_ulog         |
        | GetULogInfoEndpoint       | blocking  | handle_get_ulog_info      |
        | GetTimeEndpoint           | blocking  | handle_get_time           |
        | GetControllerOutputEndpoint | blocking | handle_get_controller_output |
        | SetPidGainsEndpoint       | blocking  | handle_set_pid_gains      |
        | SetPidGainsF32Endpoint    | blocking  | handle_set_pid_gains_f32  |
        | StartAutotuneEndpoint     | blocking  | handle_start_autotune       |
        | AbortAutotuneEndpoint     | blocking  | handle_abort_autotune       |
        | StartMagCalEndpoint       | blocking  | handle_start_mag_cal        |
        | ClearMagCalEndpoint       | blocking  | handle_clear_mag_cal        |
        | GetMagCalEndpoint         | blocking  | handle_get_mag_cal          |
        | StartLevelCalEndpoint     | blocking  | handle_start_level_cal      |
        | ClearLevelCalEndpoint     | blocking  | handle_clear_level_cal      |
        | GetLevelCalEndpoint       | blocking  | handle_get_level_cal        |
        | SetHeadingHoldEndpoint    | blocking  | handle_set_heading_hold     |
        | GetBuildInfoEndpoint      | blocking  | handle_get_build_info       |
        | GetNavEndpoint            | blocking  | handle_get_nav              |
        | GetCore1LoadEndpoint      | blocking  | handle_get_core1_load       |
        | EngineBeepEndpoint        | blocking  | handle_engine_beep          |
        | EscModeEndpoint           | blocking  | handle_esc_mode             |
        | EscEnterEndpoint          | blocking  | handle_esc_enter            |
        | EscExitEndpoint           | async     | handle_esc_exit             |
        | EscConnectEndpoint        | async     | handle_esc_connect          |
        | EscReadEepromEndpoint     | async     | handle_esc_read_eeprom      |
        | EscWriteEepromEndpoint    | async     | handle_esc_write_eeprom     |
        | EscNameEndpoint           | async     | handle_esc_name             |
        | EscReadEndpoint           | async     | handle_esc_read             |
        | EscRunEndpoint            | async     | handle_esc_run              |
    };
    topics_in: {
        list: TOPICS_IN_LIST;

        | TopicTy           | kind      | handler               |
        | ----------        | ----      | -------               |
    };
    topics_out: {
        list: TOPICS_OUT_LIST;
    };
}
