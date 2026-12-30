//! Attitude estimation from one IMU sample at a time, shared by the firmware
//! (Core 1 IMU task) and host replay, so a replay runs exactly the code that flew.
//!
//! Per sample: subtract the gyro bias, rotate gyro and accel from the sensor
//! frame into the airframe frame (level-cal tilt, then the board orientation,
//! proposal 0003), step the Madgwick AHRS on
//! the unfiltered gyro, and low-pass the rates handed to the PID. The level
//! calibration itself (collection, signals) stays in the driver, which runs it
//! between [`AttitudePipeline::debias`] and [`AttitudePipeline::fuse`].

use core::time::Duration;

use nalgebra::{UnitQuaternion, Vector3};
use uf_ahrs::{Ahrs, Madgwick, MadgwickParams};

use crate::filter::GyroFilter;

pub use elle_config::AhrsTurnComp;

/// Attitude and rates after one sample, in the airframe frame.
///
/// Board flat: pitch ≈ 0, roll ≈ 0; nose up: pitch > 0; right wing down: roll > 0.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Attitude {
    /// Radians.
    pub pitch: f32,
    pub roll: f32,
    pub yaw: f32,
    /// Rad/s, low-passed (`GYRO_RATE_LPF_HZ`).
    pub pitch_rate: f32,
    pub roll_rate: f32,
    pub yaw_rate: f32,
}

/// Turn compensation state that is not in the AHRS quaternion: the fades
/// (`TurnComp` weight and speed for both modes) and the accel gate's
/// low-passed magnitude (NaN before the first sample). A replay context
/// carries it so a resumed replay matches exactly.
pub type AidState = [f32; 5];

/// The platform's board orientation (`elle_config::BOARD_YAW_DEG`) as a rotation
/// about the sensor's Z axis: sensor axes onto the airframe's.
#[must_use]
pub fn board_rotation() -> UnitQuaternion<f32> {
    UnitQuaternion::from_axis_angle(&Vector3::z_axis(), elle_config::BOARD_YAW_DEG.to_radians())
}

/// The mag chip's axes onto the IMU's sensor axes: a rotation of `yaw_deg`
/// (a quarter turn) about the vertical, done as an exact axis swap so 0 is the
/// identity bit for bit. Proposal 0010; the firmware passes
/// `elle_config::MAG_AXES_YAW_DEG`. Any exact multiple of 90 is accepted (a
/// replay's what-if may be relative and negative); anything else, a fraction
/// such as 90.5 included, is treated as 0.
#[must_use]
pub fn mag_axes(m: Vector3<f32>, yaw_deg: f32) -> Vector3<f32> {
    // Reduce the float itself: casting first would truncate 90.5 to 90.
    let r = yaw_deg % 360.0;
    let r = if r < 0.0 { r + 360.0 } else { r };
    if r == 90.0 {
        Vector3::new(-m.y, m.x, m.z)
    } else if r == 180.0 {
        Vector3::new(-m.x, -m.y, m.z)
    } else if r == 270.0 {
        Vector3::new(m.y, -m.x, m.z)
    } else {
        m
    }
}

pub struct AttitudePipeline {
    ahrs: Madgwick,
    rate_filter: GyroFilter,
    /// Rotation from the IMU frame to the airframe frame, applied to every
    /// sensor vector before the AHRS: the board orientation after the level-cal
    /// tilt (`board × level`). Identity = uncorrected. Set through
    /// [`Self::set_level_mount`]; written directly only by a replay restoring a
    /// logged value.
    pub mount: UnitQuaternion<f32>,
    /// Board orientation (see [`board_rotation`]); identity unless built with
    /// [`Self::with_board`].
    board: UnitQuaternion<f32>,
    /// Mag chip axes onto the IMU's ([`mag_axes`]); 0 unless built with
    /// [`Self::with_mag_axes`].
    mag_axes_deg: f32,
    /// Gyro zero-rate offset (sensor frame), subtracted before everything else.
    /// Zero until the boot-time estimate completes.
    pub gyro_bias: Vector3<f32>,
    mode: AhrsTurnComp,
    gate_g: Option<f32>,
    aid: GnssAid,
    turn: TurnComp,
    earth: TurnComp,
    gate: AccelGate,
    /// Samples fused so far (the raw capture's sample index).
    index: u32,
    /// Time between samples, µs: `AHRS_SAMPLE_PERIOD_US` unless built with
    /// [`Self::with_period`].
    #[cfg(not(target_os = "none"))]
    period_us: u64,
}

impl Default for AttitudePipeline {
    fn default() -> Self {
        Self::new()
    }
}

impl AttitudePipeline {
    /// The firmware's filter configuration: `AHRS_BETA` at
    /// `AHRS_SAMPLE_PERIOD_US`, rates filtered at `GYRO_RATE_LPF_HZ`,
    /// `AHRS_TURN_COMP` and `AHRS_ACCEL_GATE_G`, no mount, no bias. The sensor
    /// frame is taken as the airframe frame (no board orientation): what host
    /// tests, replays and simulations use.
    #[must_use]
    pub fn new() -> Self {
        Self::with_modes(elle_config::AHRS_TURN_COMP, elle_config::AHRS_ACCEL_GATE_G)
    }

    /// As [`Self::new`] for a board mounted at `board` (the firmware passes
    /// [`board_rotation`]).
    #[must_use]
    pub fn with_board(board: UnitQuaternion<f32>) -> Self {
        let mut p = Self::new();
        p.board = board;
        p.mount = board;
        p
    }

    /// The mag chip sits `deg` round from the IMU (the firmware passes
    /// `elle_config::MAG_AXES_YAW_DEG`); [`Self::mag_to_airframe`] swaps its axes.
    #[must_use]
    pub const fn with_mag_axes(mut self, deg: f32) -> Self {
        self.mag_axes_deg = deg;
        self
    }

    #[must_use]
    pub const fn mag_axes_deg(&self) -> f32 {
        self.mag_axes_deg
    }

    /// Use smooth accel weighting instead of the hard gate (the build's
    /// `AHRS_ACCEL_GATE_SMOOTH` by default); for tests and comparisons.
    pub fn set_gate_smooth(&mut self, smooth: bool) {
        self.gate = self.gate.smooth(smooth);
    }

    /// Apply a level calibration (`None` clears it): the mount becomes the board
    /// orientation after the level-cal tilt. The tilt is measured on raw sensor
    /// accel, so it is applied first.
    pub fn set_level_mount(&mut self, level: Option<&UnitQuaternion<f32>>) {
        self.mount = level.map_or(self.board, |l| self.board * l);
    }

    /// As [`Self::new`] with another turn compensation mode and accel gate
    /// (for a replay of a build configured differently, or a simulation).
    #[must_use]
    pub fn with_modes(mode: AhrsTurnComp, gate_g: Option<f32>) -> Self {
        Self::build(mode, gate_g, elle_config::AHRS_SAMPLE_PERIOD_US)
    }

    /// As [`Self::with_modes`] for samples `period_us` apart: a replay or
    /// simulation of a board whose IMU runs at another rate than this build's.
    #[cfg(not(target_os = "none"))]
    #[must_use]
    pub fn with_period(mode: AhrsTurnComp, gate_g: Option<f32>, period_us: u64) -> Self {
        Self::build(mode, gate_g, period_us)
    }

    /// A fresh pipeline for the same sample period with other modes.
    #[must_use]
    pub fn reconfigured(&self, mode: AhrsTurnComp, gate_g: Option<f32>) -> Self {
        Self::build(mode, gate_g, self.period_us())
    }

    /// Time between samples, µs. The firmware's is the build's constant, so it
    /// carries no field for it; only on the host can another be chosen.
    const fn period_us(&self) -> u64 {
        #[cfg(target_os = "none")]
        return elle_config::AHRS_SAMPLE_PERIOD_US;
        #[cfg(not(target_os = "none"))]
        self.period_us
    }

    /// The GNSS aid at the sample being fused.
    fn aid_now(&self) -> Aid {
        // Same thing either way; going through `at` keeps the firmware image
        // what it was before the period could be chosen.
        #[cfg(target_os = "none")]
        return self.aid.at(self.index);
        #[cfg(not(target_os = "none"))]
        self.aid.at_period(self.index, self.period_us)
    }

    fn build(mode: AhrsTurnComp, gate_g: Option<f32>, period_us: u64) -> Self {
        Self {
            ahrs: Madgwick::new(
                Duration::from_micros(period_us),
                MadgwickParams {
                    beta: elle_config::AHRS_BETA,
                },
            ),
            rate_filter: GyroFilter::new(
                elle_config::GYRO_RATE_LPF_HZ,
                1_000_000.0 / period_us as f32,
            ),
            mount: UnitQuaternion::identity(),
            board: UnitQuaternion::identity(),
            mag_axes_deg: 0.0,
            gyro_bias: Vector3::zeros(),
            mode,
            gate_g,
            aid: GnssAid::default(),
            turn: TurnComp::with_period(period_us),
            earth: TurnComp::with_period(period_us),
            gate: AccelGate::with_period(gate_g, period_us)
                .smooth(elle_config::AHRS_ACCEL_GATE_SMOOTH),
            index: 0,
            #[cfg(not(target_os = "none"))]
            period_us,
        }
    }

    #[must_use]
    pub const fn mode(&self) -> AhrsTurnComp {
        self.mode
    }

    #[must_use]
    pub const fn gate_g(&self) -> Option<f32> {
        self.gate_g
    }

    /// Whether the pipeline uses GNSS at all (so the driver can skip feeding it).
    #[must_use]
    pub fn wants_gnss(&self) -> bool {
        self.mode != AhrsTurnComp::Off
    }

    /// The AHRS state (its whole state: seeding it reproduces the filter exactly).
    #[must_use]
    pub fn quat(&self) -> UnitQuaternion<f32> {
        self.ahrs.orientation()
    }

    /// Replace the AHRS state, e.g. to start a replay where a log starts.
    pub fn set_quat(&mut self, q: UnitQuaternion<f32>) {
        self.ahrs.set_orientation(q);
    }

    /// The index the next fused sample gets.
    #[must_use]
    pub const fn index(&self) -> u32 {
        self.index
    }

    /// Continue counting from `index` (a replay resuming at a context).
    pub fn set_index(&mut self, index: u32) {
        self.index = index;
    }

    /// Turn compensation state beyond the quaternion ([`AidState`]).
    #[must_use]
    pub fn aid_state(&self) -> AidState {
        [
            self.turn.weight,
            self.turn.speed,
            self.earth.weight,
            self.earth.speed,
            self.gate.norm_lp.unwrap_or(f32::NAN),
        ]
    }

    pub fn set_aid_state(&mut self, s: AidState) {
        self.turn.weight = s[0];
        self.turn.speed = s[1];
        self.earth.weight = s[2];
        self.earth.speed = s[3];
        self.gate.norm_lp = (!s[4].is_nan()).then_some(s[4]);
    }

    /// A new GNSS solution (receive time, NED velocity, whether from NAV-PVT).
    /// It applies from the next fused sample; the returned fix, with that
    /// sample's index, is what a raw capture records.
    pub fn on_gnss_fix(&mut self, t_us: u64, vel_ned: [f32; 3], pvt: bool) -> GnssFix {
        let fix = GnssFix {
            index: self.index,
            t_us,
            vel_ned,
            pvt,
        };
        self.aid.on_fix(fix);
        fix
    }

    /// Apply a recorded fix (a replay; its index is where the firmware got it).
    pub fn apply_fix(&mut self, fix: GnssFix) {
        self.aid.on_fix(fix);
    }

    /// The GNSS fixes held (to carry over when a replay rebuilds the pipeline).
    #[must_use]
    pub const fn gnss_aid(&self) -> GnssAid {
        self.aid
    }

    pub fn set_gnss_aid(&mut self, aid: GnssAid) {
        self.aid = aid;
    }

    /// Gyro with the bias removed, still in the sensor frame.
    #[must_use]
    pub fn debias(&self, gyro: Vector3<f32>) -> Vector3<f32> {
        gyro - self.gyro_bias
    }

    /// A mag vector (offset-corrected, mag chip frame) in the airframe frame:
    /// the chip's axes onto the IMU's, then the mount.
    #[must_use]
    pub fn mag_to_airframe(&self, mag: Vector3<f32>) -> Vector3<f32> {
        self.mount * mag_axes(mag, self.mag_axes_deg)
    }

    /// An accel vector (sensor frame, as [`Self::fuse`] takes it) in the
    /// airframe frame, as the AHRS sees it: the input for
    /// [`tilt_disagreement`].
    #[must_use]
    pub fn accel_to_airframe(&self, accel: Vector3<f32>) -> Vector3<f32> {
        self.mount * accel
    }

    /// Seed the AHRS from one still sample (proposal 0009), taking exactly what
    /// [`Self::fuse`] takes: `accel` raw in the sensor frame (the mount is
    /// applied here), `mag` already through [`Self::mag_to_airframe`]. A driver
    /// passes the same two vectors it would fuse, so nothing is mounted twice.
    /// Returns the seed, or `None` (AHRS untouched) when [`seed`] refuses.
    pub fn seed_from(
        &mut self,
        accel: Vector3<f32>,
        mag: &Vector3<f32>,
    ) -> Option<UnitQuaternion<f32>> {
        let q = seed(&self.accel_to_airframe(accel), mag)?;
        self.set_quat(q);
        Some(q)
    }

    /// Turn the attitude about the vertical until its heading agrees with `mag`
    /// (through [`Self::mag_to_airframe`]); pitch and roll stay as they are. For a
    /// mag that comes back after the heading has drifted: left to converge, the
    /// heading takes up to a minute and drags pitch and roll along by up to 15°
    /// (the transient of proposal 0009). Unlike [`Self::seed_from`] it needs no
    /// stillness. `false`, and nothing changed, for a zero or nearly vertical field.
    pub fn align_heading(&mut self, mag: &Vector3<f32>) -> bool {
        let q = self.quat();
        let Some(m) = (q * mag).try_normalize(1e-6) else {
            return false;
        };
        if libm::hypotf(m.x, m.y) < SEED_MIN_SIN {
            return false;
        }
        let turn = UnitQuaternion::from_axis_angle(&Vector3::z_axis(), -libm::atan2f(m.y, m.x));
        self.set_quat(turn * q);
        true
    }

    /// Step the filters with one sample: `gyro` from [`Self::debias`] and the
    /// raw accel, both in the sensor frame; `mag` already in the airframe frame
    /// (9-DOF when given, else 6-DOF). A zero accel or mag vector falls back to
    /// fewer sensors (gyro only at worst), so every sample is integrated.
    ///
    /// With turn compensation off and no accel gate this is the plain
    /// Madgwick update, bit for bit.
    pub fn fuse(
        &mut self,
        gyro: Vector3<f32>,
        accel: Vector3<f32>,
        mag: Option<&Vector3<f32>>,
    ) -> Attitude {
        // Into the airframe frame; everything downstream (AHRS, rates)
        // then sees a level-mounted IMU.
        let gyro = self.mount * gyro;
        let mut accel = self.mount * accel;
        let rates = self.rate_filter.apply(&gyro);

        match self.mode {
            AhrsTurnComp::Off => {}
            AhrsTurnComp::Centripetal => {
                self.turn.update(self.aid_now().speed);
                accel = self.turn.correct(&gyro, &accel);
            }
            AhrsTurnComp::GnssAccel => {
                let a = self.aid_now().accel_earth;
                // The fade only; its "speed" is unused here.
                self.earth.update(a.map(|_| 1.0));
                if let Some(a) = a
                    && self.earth.weight > 0.0
                {
                    accel -= self.ahrs.orientation().inverse() * a * self.earth.weight;
                }
            }
        }
        let w = if self.gate_g.is_some() {
            self.gate.weight(&accel)
        } else {
            1.0
        };
        let skip_accel = w <= 0.0;
        if self.gate.smooth && !skip_accel {
            self.ahrs.set_params(MadgwickParams {
                beta: elle_config::AHRS_BETA * w,
            });
        }
        self.index = self.index.wrapping_add(1);

        let q = match (skip_accel, mag) {
            (true, _) => self.ahrs.update_gyro(gyro),
            (false, Some(mag)) => self.ahrs.update(gyro, accel, *mag),
            (false, None) => self.ahrs.update_imu(gyro, accel),
        };
        // Roll negated: see `angles`.
        let (pitch, roll, yaw) = angles(&q);
        Attitude {
            pitch,
            roll,
            yaw,
            pitch_rate: rates.y,
            roll_rate: -rates.x,
            yaw_rate: rates.z,
        }
    }
}

/// An attitude from one accelerometer and one magnetometer reading (TRIAD),
/// both in the airframe frame: tilt from the accel (taken as gravity, so the
/// aircraft must be still), heading from the mag's horizontal part. Returns
/// the AHRS quaternion (body to the filter's earth frame: north, west, up), or
/// `None` when either vector is zero or the field is within ~6° of the
/// vertical (`SEED_MIN_SIN`: its horizontal part is then too small to give a
/// heading). The firmware calls it through [`AttitudePipeline::seed_from`],
/// which puts both vectors in this frame.
///
/// Proposal 0009: starting the Madgwick filter here instead of at identity
/// removes the boot transient (the heading converging from north drags pitch
/// and roll with it).
#[must_use]
pub fn seed(accel: &Vector3<f32>, mag: &Vector3<f32>) -> Option<UnitQuaternion<f32>> {
    // Still: the accelerometer reads +1 g along earth's up.
    let up = accel.try_normalize(1e-6)?;
    let m = mag.try_normalize(1e-6)?;
    // Relative test on unit vectors: |up × m| is the sine of the angle between
    // them, whatever the units of the mag.
    if up.cross(&m).norm() < SEED_MIN_SIN {
        return None;
    }
    let north = (m - up * m.dot(&up)).normalize();
    let west = up.cross(&north);
    // Rows: the earth axes in body coordinates, i.e. body to earth.
    let m = nalgebra::Matrix3::from_rows(&[north.transpose(), west.transpose(), up.transpose()]);
    Some(UnitQuaternion::from_rotation_matrix(
        &nalgebra::Rotation3::from_matrix_unchecked(m),
    ))
}

/// Smallest sine of the angle between accel and mag that [`seed`] accepts
/// (~6°): below it the field is nearly vertical, or nearly parallel to the
/// accel, and the heading would be built from noise.
pub const SEED_MIN_SIN: f32 = 0.1;

/// Euler angles of an AHRS quaternion in the firmware's convention: (pitch,
/// roll, yaw). Roll is negated: the sign is inverted relative to the
/// ICM-42686's raw frame on this PCB orientation (field-confirmed rolling the
/// wrong way with the identity mapping). The one place this convention lives;
/// [`AttitudePipeline::fuse`] reports these.
#[must_use]
pub fn angles(q: &UnitQuaternion<f32>) -> (f32, f32, f32) {
    let (roll, pitch, yaw) = q.euler_angles();
    (pitch, -roll, yaw)
}

/// Angle (radians) between the AHRS's up direction in the body frame and an
/// accel reading in the airframe frame ([`AttitudePipeline::accel_to_airframe`]):
/// how far the filter's tilt is from the one gravity gives, when still. No
/// Euler angles and no roll sign, so no convention to get wrong (proposal
/// 0009, Part B). `None` for a zero accel.
#[must_use]
pub fn tilt_disagreement(q: &UnitQuaternion<f32>, accel_airframe: &Vector3<f32>) -> Option<f32> {
    let a = accel_airframe.try_normalize(1e-6)?;
    let body_up = q.inverse() * Vector3::z();
    Some(libm::atan2f(body_up.cross(&a).norm(), body_up.dot(&a)))
}

/// A GNSS solution as the pipeline received it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GnssFix {
    /// The first sample it applied to.
    pub index: u32,
    /// Receive time, µs since boot.
    pub t_us: u64,
    /// North, east, down, m/s.
    pub vel_ned: [f32; 3],
    /// From NAV-PVT (the GGA fallback has no velocity).
    pub pvt: bool,
}

/// What GNSS offers the attitude filter at one sample.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Aid {
    /// Ground speed usable for turn compensation (fresh, PVT, fast enough).
    pub speed: Option<f32>,
    /// Kinematic acceleration from the last two fixes, in the filter's earth
    /// frame (north, west, up), while fresh.
    pub accel_earth: Option<Vector3<f32>>,
}

/// The acceleration from two fixes stays usable this long, ms.
const ACCEL_FRESH_MS: u32 = 300;
/// Two fixes further apart than this give no acceleration, µs.
const ACCEL_MAX_SPAN_US: u64 = 500_000;

/// The last two GNSS fixes, turned into an [`Aid`] at any later sample. Ages
/// are counted in samples (of the pipeline's period), so a replay decides
/// freshness exactly as the aircraft did.
#[derive(Clone, Copy, Debug, Default)]
pub struct GnssAid {
    prev: Option<GnssFix>,
    last: Option<GnssFix>,
}

impl GnssAid {
    pub fn on_fix(&mut self, fix: GnssFix) {
        self.prev = self.last;
        self.last = Some(fix);
    }

    /// The aid at sample `index`, with samples `AHRS_SAMPLE_PERIOD_US` apart.
    #[must_use]
    pub fn at(&self, index: u32) -> Aid {
        self.at_period(index, elle_config::AHRS_SAMPLE_PERIOD_US)
    }

    /// As [`Self::at`], with samples `period_us` apart.
    #[inline]
    #[must_use]
    pub fn at_period(&self, index: u32, period_us: u64) -> Aid {
        let Some(last) = self.last else {
            return Aid::default();
        };
        let age_us = u64::from(index.wrapping_sub(last.index)) * period_us;
        let age_ms = u32::try_from(age_us / 1000).unwrap_or(u32::MAX);
        let v = Vector3::from(last.vel_ned);
        let speed = usable_ground_speed(v.norm(), age_ms, last.pvt);
        let accel_earth = self
            .prev
            .filter(|prev| {
                prev.pvt
                    && last.pvt
                    && last.t_us > prev.t_us
                    && last.t_us - prev.t_us <= ACCEL_MAX_SPAN_US
                    && age_ms <= ACCEL_FRESH_MS
            })
            .map(|prev| {
                let dt = (last.t_us - prev.t_us) as f32 * 1e-6;
                let a = (v - Vector3::from(prev.vel_ned)) / dt;
                // NED -> the filter's north-west-up.
                Vector3::new(a.x, -a.y, -a.z)
            });
        Aid { speed, accel_earth }
    }
}

/// Standard gravity, m/s².
const G: f32 = 9.806_65;

/// The attitude filter's forward axis, in its body frame (after the mount).
///
/// Derived from the firmware's hardware-verified conventions: pitch positive
/// nose up and roll positive right wing down (after `fuse` negates it), with
/// +1 g on z when level, make the filter's body axes forward −x, right +y,
/// up +z. `elle-replay`'s simulator checks the derivation against those
/// conventions; a wrong sign would show in a replay as more error, not less.
#[must_use]
pub fn forward() -> Vector3<f32> {
    Vector3::new(-1.0, 0.0, 0.0)
}

/// A GNSS ground speed usable for turn compensation: fresh, from NAV-PVT,
/// and fast enough that the aircraft is flying.
#[must_use]
pub fn usable_ground_speed(speed_ms: f32, age_ms: u32, pvt: bool) -> Option<f32> {
    (pvt && speed_ms.is_finite()
        && age_ms <= elle_config::AHRS_TURN_COMP_MAX_AGE_MS
        && speed_ms >= elle_config::AHRS_TURN_COMP_MIN_SPEED_MS)
        .then_some(speed_ms)
}

/// Turn compensation: in a coordinated turn the accelerometer reads gravity
/// plus the centripetal acceleration ω × v, with v the velocity along the
/// nose. Removing it leaves gravity, so the AHRS stops levelling the turn.
///
/// Without an airspeed sensor, v is the GNSS ground speed: in wind that is off
/// by the wind speed, and the correction by ω × wind (≈ 1 m/s² at 0.2 rad/s in
/// 5 m/s of wind). It fades in and out over `AHRS_TURN_COMP_RAMP_S`.
#[derive(Clone, Copy, Debug)]
pub struct TurnComp {
    weight: f32,
    speed: f32,
    step: f32,
}

impl Default for TurnComp {
    fn default() -> Self {
        Self::new()
    }
}

impl TurnComp {
    /// Updated once per firmware sample (`AHRS_SAMPLE_PERIOD_US`).
    #[must_use]
    pub fn new() -> Self {
        Self::with_period(elle_config::AHRS_SAMPLE_PERIOD_US)
    }

    /// Updated every `period_us`.
    #[must_use]
    pub fn with_period(period_us: u64) -> Self {
        Self {
            weight: 0.0,
            speed: 0.0,
            step: period_us as f32 / 1_000_000.0 / elle_config::AHRS_TURN_COMP_RAMP_S,
        }
    }

    /// Once per sample: the usable ground speed ([`usable_ground_speed`]), or
    /// `None`, which fades the correction out on the last speed.
    pub fn update(&mut self, speed: Option<f32>) {
        let target = match speed {
            Some(v) => {
                self.speed = v;
                1.0
            }
            None => 0.0,
        };
        self.weight += (target - self.weight).clamp(-self.step, self.step);
    }

    /// How much of the correction applies, 0..=1.
    #[must_use]
    pub const fn weight(&self) -> f32 {
        self.weight
    }

    /// The accel with the centripetal term removed (both in the filter frame,
    /// gyro debiased). Unchanged while the weight is zero.
    #[must_use]
    pub fn correct(&self, gyro: &Vector3<f32>, accel: &Vector3<f32>) -> Vector3<f32> {
        if self.weight == 0.0 {
            return *accel;
        }
        accel - gyro.cross(&(forward() * self.speed)) * self.weight
    }
}

/// Accel gate: says when the accel is too far from 1 g to trust for tilt.
#[derive(Clone, Copy, Debug)]
pub struct AccelGate {
    threshold_ms2: Option<f32>,
    smooth: bool,
    alpha: f32,
    norm_lp: Option<f32>,
}

impl AccelGate {
    /// `threshold_g`: skip while the low-passed magnitude is further than this
    /// from 1 g; `None` never skips. Fed once per firmware sample
    /// (`AHRS_SAMPLE_PERIOD_US`).
    #[must_use]
    pub fn new(threshold_g: Option<f32>) -> Self {
        Self::with_period(threshold_g, elle_config::AHRS_SAMPLE_PERIOD_US)
    }

    /// As [`Self::new`], fed every `period_us`.
    #[must_use]
    pub fn with_period(threshold_g: Option<f32>, period_us: u64) -> Self {
        let dt = period_us as f32 / 1_000_000.0;
        let rc = 1.0 / (2.0 * core::f32::consts::PI * elle_config::AHRS_ACCEL_GATE_LPF_HZ);
        Self {
            threshold_ms2: threshold_g.map(|g| g * G),
            smooth: false,
            alpha: dt / (rc + dt),
            norm_lp: None,
        }
    }

    /// Smooth weighting instead of a hard skip (see [`Self::weight`]).
    #[must_use]
    pub const fn smooth(mut self, smooth: bool) -> Self {
        self.smooth = smooth;
        self
    }

    /// Once per sample: how much to trust the accel, 0 to 1. Hard gate: 1, or
    /// 0 beyond the threshold. Smooth: falls linearly from 1 at 1 g to 0 at
    /// the threshold. Always 1 with no threshold.
    pub fn weight(&mut self, accel: &Vector3<f32>) -> f32 {
        let n = accel.norm();
        let lp = self.norm_lp.map_or(n, |p| p + self.alpha * (n - p));
        self.norm_lp = Some(lp);
        let Some(t) = self.threshold_ms2 else {
            return 1.0;
        };
        let dev = (lp - G).abs();
        if self.smooth {
            (1.0 - dev / t).clamp(0.0, 1.0)
        } else if dev > t {
            0.0
        } else {
            1.0
        }
    }

    /// Once per sample: `true` when the accel should be skipped.
    pub fn skip(&mut self, accel: &Vector3<f32>) -> bool {
        self.weight(accel) <= 0.0
    }
}
