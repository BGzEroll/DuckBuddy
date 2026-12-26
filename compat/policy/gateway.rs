use duck_control::{JOINT_NAMES, feetech::*, imu::SflpDecoder, io::*};
use serde::{Deserialize, Serialize};
use std::{array::from_fn, ffi::c_void, ptr::NonNull};

#[path = "tilt.rs"]
pub mod tilt;
#[path = "travel.rs"]
pub mod travel;

pub const N: usize = 15;
pub const ALL: u16 = 0x7fff;
pub const DRIVEN: u16 = ALL ^ (1 << 9);

#[derive(Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Map {
    pub axes: String,
    pub median: bool,
    pub id: [u8; N],
    pub joint: [String; N],
    pub cad: [String; N],
    pub offset: [i16; N],
    pub sign: [i8; N],
    pub kp: [u8; N],
    pub kd: u8,
    pub ma_per_count: f64,
    pub limit_ma: f64,
}
impl Map {
    pub fn config(&self) -> Result<FeetechConfig> {
        let cad = [
            "left_yaw",
            "left_roll",
            "left_pitch",
            "left_knee",
            "left_ankle",
            "neck",
            "nod",
            "pan",
            "tilt",
            "beak",
            "right_yaw",
            "right_roll",
            "right_pitch",
            "right_knee",
            "right_ankle",
        ];
        if self.joint != JOINT_NAMES || self.cad != cad {
            return Err(error("joint order"));
        }
        let c = FeetechConfig {
            ids: self.id,
            signs: self.sign,
            offsets: self.offset,
            imu: true,
            current_limit_ma: self.limit_ma,
            current_ma_per_count: self.ma_per_count,
            limp: from_fn(|j| j == 9),
            imu_mount: duck_control::imu::mount_from_axes(&self.axes).map_err(IoError::Bus)?,
            imu_median: self.median,
            position_kp: self.kp,
            position_kd: self.kd,
            hd1910_kissqy_profile: true,
            hd1910_kissqy_use_local_goal: true,
        };
        c.validate().map_err(IoError::Bus)?;
        Ok(c)
    }
}

#[repr(C)]
#[derive(Debug, Default, Clone, Copy, Serialize, Deserialize)]
pub struct Sample {
    pub start_ns: u64,
    pub finish_ns: u64,
    pub ticks: [u64; 2],
    pub seq: u32,
    pub granted: u32,
    pub published: [u32; 2],
    pub imu_seq: [u32; 2],
    pub tick: u32,
    pub ticket: u32,
    pub late_ns: u32,
    pub tick_us: f32,
    pub dt: [f32; 2],
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    pub q: [f32; 4],
    pub gravity: [f32; 3],
    pub bias: [f32; 3],
    pub fast: [u32; N],
    pub slow: [u32; N],
    pub pos: [i16; N],
    pub speed: [i16; N],
    pub load: [i16; N],
    pub current: [i16; N],
    pub target: [i16; N],
    pub request: u16,
    pub written: u16,
    pub updated: u16,
    pub slow_mask: u16,
    pub voltage: [u8; N],
    pub temp: [u8; N],
    pub status: [u8; N],
    pub queued: [u8; N],
    pub moving: [u8; N],
    #[serde(default)]
    pub direct: bool,
    #[serde(default)]
    pub servo_done_ns: u64,
}

type Handle = *mut c_void;
unsafe extern "C" {
    fn ro_open_v1(out: *mut Handle, ids: *const u8, regs: *mut u8, size: u32) -> i32;
    fn sample_on_tick(h: Handle);
    fn ro_seed_v1(h: Handle, v: *mut Sample) -> i32;
    fn ro_next_v1(h: Handle, v: *mut Sample, last: i32) -> i32;
    fn ro_finish_v1(h: Handle) -> i32;
    fn ro_close_v1(h: Handle);
    fn live_mode(h: Handle, limit: u16, ground: bool) -> i32;
    fn live_power(h: Handle, mask: u16, kp: *const u8) -> i32;
    fn live_gain(h: Handle, kp: *const u8) -> i32;
    fn live_goals(h: Handle, pos: *const u16) -> i32;
}
fn error(msg: &str) -> IoError {
    IoError::Bus(msg.into())
}
fn check(rc: i32) -> Result<()> {
    match rc {
        0 => Ok(()),
        255 => Err(error("PDB handover unknown; stop for manual inspection")),
        9 => Err(error("powered servo: manual intervention required")),
        n if n < 0 => Err(IoError::Bus(
            std::io::Error::from_raw_os_error(-n).to_string(),
        )),
        n => Err(IoError::Bus(format!("PDB result {n}"))),
    }
}

// NonNull keeps the handle on one thread. Only C++ owns the worker and its mailbox.
pub struct Board(NonNull<c_void>);
impl Drop for Board {
    fn drop(&mut self) {
        unsafe { ro_close_v1(self.0.as_ptr()) }
    }
}
impl Board {
    pub fn open(ids: &[u8; N], regs: &mut [[u8; 71]; N]) -> Result<Self> {
        let mut p = std::ptr::null_mut();
        check(unsafe {
            ro_open_v1(
                &mut p,
                ids.as_ptr(),
                regs.as_mut_ptr().cast(),
                size_of::<Sample>() as u32,
            )
        })?;
        Ok(Self(NonNull::new(p).unwrap()))
    }
    pub fn sample_on_tick(&mut self) {
        unsafe { sample_on_tick(self.0.as_ptr()) }
    }
    pub fn seed(&mut self) -> Result<Sample> {
        let mut s = Sample::default();
        check(unsafe { ro_seed_v1(self.0.as_ptr(), &mut s) })?;
        Ok(s)
    }
    pub fn next(&mut self, last: bool) -> Result<Sample> {
        let mut s = Sample::default();
        check(unsafe { ro_next_v1(self.0.as_ptr(), &mut s, last.into()) })?;
        if now().saturating_sub(s.finish_ns) > 20_000_000 {
            return Err(error("expired host feedback"));
        }
        Ok(s)
    }
    pub fn finish(self) -> Result<()> {
        check(unsafe { ro_finish_v1(self.0.as_ptr()) })
    }
}
pub fn now() -> u64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_MONOTONIC, &mut t);
    }
    (t.tv_sec as u64) * 1_000_000_000 + t.tv_nsec as u64
}

#[derive(Clone, Copy)]
struct Drive {
    limits: [[f64; 2]; N],
    kp: [u8; N],
    limp: [bool; N],
    powered: bool,
}
impl Drive {
    fn mask(&self) -> u16 {
        if !self.powered {
            return 0;
        }
        self.limp
            .iter()
            .enumerate()
            .fold(0, |m, (j, limp)| m | ((!*limp as u16) << j))
    }
}
pub struct GatewayIo {
    drive: Option<Drive>,
    pub config: FeetechConfig,
    pub board: Option<Board>,
    imu: SflpDecoder,
    pub tilt: Option<tilt::Tilt>,
    stale: ImuStale,
    pub sample: Option<Sample>,
    pending: bool,
    velocity: Option<(u64, [f64; N])>,
    slow: Option<SlowSensors>,
}
fn advances(x: u32, old: u32) -> bool {
    (1..=i32::MAX as u32).contains(&x.wrapping_sub(old))
}
impl GatewayIo {
    pub fn new(config: FeetechConfig, board: Option<Board>) -> Self {
        Self {
            tilt: None,
            imu: SflpDecoder::new(config.imu_mount).with_median(config.imu_median),
            config,
            board,
            drive: None,
            stale: ImuStale::default(),
            sample: None,
            pending: false,
            velocity: None,
            slow: None,
        }
    }
    pub fn live(&mut self, limits: [[f64; 2]; N], ground: bool) -> Result<()> {
        let c = &self.config;
        for (j, [lo, hi]) in limits.iter().copied().enumerate() {
            if !(lo.is_finite()
                && hi.is_finite()
                && lo < hi
                && (lo..=hi).contains(&duck_control::DEFAULT_POSITION[j]))
            {
                return Err(error("Home outside measured range"));
            }
            for angle in [lo, hi] {
                let pos = rad_to_counts(angle, c.signs[j], c.offsets[j]);
                if (angle - counts_to_rad(pos, c.signs[j], c.offsets[j])).abs() > 0.0008 {
                    return Err(error("physical limit outside encoder range"));
                }
            }
        }
        let handle = self
            .board
            .as_ref()
            .ok_or_else(|| error("physical board required"))?
            .0
            .as_ptr();
        let block = c.goal_block(2048);
        let limit = u16::from_le_bytes([block[2], block[3]]);
        check(unsafe { live_mode(handle, limit, ground) })?;
        self.drive = Some(Drive {
            limits,
            kp: c.position_kp,
            limp: c.limp,
            powered: false,
        });
        Ok(())
    }
    fn power(&mut self, on: bool, limp: [bool; N]) -> Result<()> {
        let mut d = self.drive.ok_or_else(denied)?;
        let old = d.mask();
        d.powered = on;
        d.limp = from_fn(|j| limp[j] || self.config.limp[j]);
        let mask = d.mask();
        if mask == old {
            self.drive = Some(d);
            return Ok(());
        }
        if mask & !old != 0 {
            let s = self.sample.ok_or_else(|| error("no arming feedback"))?;
            if !self.imu.ready() || now() - s.start_ns > 20_000_000 {
                return Err(error("not ready to arm"));
            }
            let angles = from_fn(|j| {
                counts_to_rad(
                    s.pos[j] as u16,
                    self.config.signs[j],
                    self.config.offsets[j],
                )
            });
            let bounded = travel::constrain(angles);
            for (j, angle) in angles.into_iter().enumerate() {
                let [lo, hi] = d.limits[j];
                // One count of jitter was observed on the jig after a power cycle.
                let tick = std::f64::consts::TAU / 4096.;
                // The passive beak rests a few counts past zero when closed.
                // This only affects the start check, never a driven target.
                if j == 9 && self.config.limp[j] && (-4. * tick..0.).contains(&angle) {
                    continue;
                }
                if angle < lo - tick || angle > hi + tick || (bounded[j] - angle).abs() > tick {
                    return Err(IoError::Bus(format!(
                        "{} outside calibrated range",
                        JOINT_NAMES[j]
                    )));
                }
            }
        }
        check(unsafe { live_power(self.board.as_ref().unwrap().0.as_ptr(), mask, d.kp.as_ptr()) })?;
        self.drive = Some(d);
        Ok(())
    }
    // Consume every completed exchange. Only policy ticks advance HD-1910's velocity delay.
    pub fn accept(&mut self, s: Sample) -> Result<()> {
        if let Some(p) = self.sample {
            if (0..2).any(|i| {
                !advances(s.imu_seq[i], p.imu_seq[i])
                    || s.ticks[i] <= p.ticks[i]
                    || !advances(s.published[i], p.published[i])
            }) {
                self.stale.total += 1;
                self.stale.run += 1;
                return Err(error("frozen IMU or clock reset"));
            }
            if s.seq != p.seq.wrapping_add(1)
                || !advances(s.granted, p.granted)
                || s.start_ns <= p.start_ns
            {
                return Err(error("exchange gap or clock reset"));
            }
            if (0..N).any(|i| s.pos[i].abs_diff(p.pos[i]) > 2048) {
                return Err(error("encoder wrap"));
            }
        }
        let last = s.fast[N - 1];
        let start = if s.direct {
            (s.start_ns / 1000) as u32
        } else {
            s.granted
        };
        let snapshot = if s.direct { s.granted } else { last };
        if s.updated != ALL
            || s.written != 0
            || s.finish_ns <= s.start_ns
            || s.fast.iter().any(|&v| v.wrapping_sub(start) > 15000)
            || s.slow
                .iter()
                .any(|&v| (last.wrapping_sub(v) as i32).unsigned_abs() > 100000)
            || s.published
                .iter()
                .any(|&v| (snapshot.wrapping_sub(v) as i32).unsigned_abs() > 6000)
            || !s.dt.iter().all(|x| *x > 0. && *x < 0.01)
            || !(20.0..24.0).contains(&s.tick_us)
            || s.bias.iter().any(|x| !x.is_finite())
            || s.voltage.contains(&0)
            || s.queued != [0; N]
            || s.status != [0; N]
            || s.pos.iter().any(|p| !(0..4096).contains(p))
        {
            return Err(IoError::Bus(format!("invalid sample: {s:?}")));
        }
        if s.finish_ns - s.start_ns > 20_000_000 {
            // Only an intact, decoded completion can arrive here. Remember its
            // sequence but do not expose it as a fresh policy sample.
            self.pending = false;
            self.sample = Some(s);
            self.slow = None;
            self.velocity = None;
            return Err(error("late completed exchange"));
        }
        self.stale.run = 0;
        self.sample = Some(s);
        self.pending = true;
        Ok(())
    }
    pub fn counts(&self, positions: [f64; N]) -> Result<[u16; N]> {
        if !positions.iter().all(|x| x.is_finite()) {
            return Err(error("non-finite target"));
        }
        Ok(from_fn(|j| {
            rad_to_counts(positions[j], self.config.signs[j], self.config.offsets[j])
        }))
    }
}
fn denied() -> IoError {
    error("read-only GatewayIo")
}
impl RobotIo for GatewayIo {
    fn read(&mut self) -> Result<Sensors> {
        if !self.pending {
            let s = self
                .board
                .as_mut()
                .ok_or_else(|| error("no new feedback"))?
                .next(false)?;
            self.accept(s)?;
        }
        self.pending = false;
        let s = self.sample.unwrap();
        let c = &self.config;
        // Direct snapshots contain raw angular rates and a separate SFLP bias.
        let gyro = if s.direct {
            from_fn(|i| s.gyro[i] - s.bias[i])
        } else {
            s.gyro
        };
        let q = match self.tilt.as_mut() {
            Some(t) => t
                .correct(s.published[0], s.accel, gyro, s.q)
                .ok_or_else(|| error("invalid six-face tilt input"))?,
            None => s.q,
        };
        let imu = self
            .imu
            .gateway(q, gyro, s.accel, s.gravity)
            .ok_or_else(|| error("bad SFLP"))?;
        let mut v = from_fn(|j| c.signs[j] as f64 * s.speed[j] as f64 * RAD_PER_SEC_PER_COUNT);
        if let Some((at, old)) = self.velocity.replace((s.finish_ns, v))
            && s.finish_ns - at <= 100_000_000
        {
            v = old;
        }
        self.slow = Some(SlowSensors {
            volts: s.voltage.iter().map(|&x| x as f64 * 0.1).sum::<f64>() / N as f64,
            temps_c: s.temp.map(f64::from),
        });
        Ok(Sensors {
            positions: from_fn(|j| counts_to_rad(s.pos[j] as u16, c.signs[j], c.offsets[j])),
            velocities: v,
            currents_ma: s
                .current
                .map(|x| x.unsigned_abs() as f64 * c.current_ma_per_count),
            imu,
        })
    }
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.slow.ok_or_else(|| error("no slow sample"))
    }
    fn imu_ready(&self) -> bool {
        self.imu.ready() && self.stale.run == 0
    }
    fn imu_stale(&self) -> ImuStale {
        self.stale
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        let limp = self.drive.as_ref().ok_or_else(denied)?.limp;
        self.power(on, limp)
    }
    fn set_gain(&mut self, gain: u16) -> Result<()> {
        let d = self.drive.as_mut().ok_or_else(denied)?;
        d.kp = self.config.position_kp.map(|kp| kp_for_gain(gain, kp));
        if !d.powered {
            return Ok(());
        }
        check(unsafe { live_gain(self.board.as_ref().unwrap().0.as_ptr(), d.kp.as_ptr()) })
    }
    fn set_limp(&mut self, limp: [bool; N]) -> Result<()> {
        let on = self.drive.as_ref().ok_or_else(denied)?.powered;
        self.power(on, limp)
    }
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        let d = self.drive.as_ref().ok_or_else(denied)?;
        if !d.powered {
            return Ok(());
        }
        if !targets.positions.iter().all(|v| v.is_finite()) {
            return Err(error("invalid target"));
        }
        let sample = self.sample.ok_or_else(|| error("no feedback"))?;
        let angles = |counts: [i16; N]| {
            from_fn(|j| {
                counts_to_rad(
                    counts[j] as u16,
                    self.config.signs[j],
                    self.config.offsets[j],
                )
            })
        };
        let bounded =
            travel::transition(targets.positions, angles(sample.pos), angles(sample.target));
        if bounded
            .iter()
            .zip(d.limits)
            .any(|(angle, [lo, hi])| !(lo..=hi).contains(angle))
        {
            return Err(error("target outside measured travel"));
        }
        let pos = self.counts(bounded)?;
        check(unsafe { live_goals(self.board.as_ref().unwrap().0.as_ptr(), pos.as_ptr()) })
    }
}

/// Supported, two-foot stance only. At small yaw the average sole normal
/// supplies a low-frequency reference. The live gyro tracks faster motion.
#[derive(Default)]
pub struct Stance {
    down: Option<[f64; 3]>,
    last: Option<[f64; N]>,
}

impl Stance {
    pub fn observe(&mut self, s: &mut Sensors, dt: f64) {
        let q = s.positions;
        let pitch = (q[2] - q[3] + q[4] - q[12] + q[13] - q[14]) * 0.5;
        let roll = (q[1] + q[11]) * 0.5;
        let foot = [
            -pitch.sin(),
            roll.sin() * pitch.cos(),
            -roll.cos() * pitch.cos(),
        ];
        let mut down = foot;
        if let Some([x, y, z]) = self.down {
            let [a, b, c] = s.imu.gyro;
            let rate = [y * c - z * b, z * a - x * c, x * b - y * a];
            let last = [x, y, z];
            for j in 0..3 {
                down[j] = last[j] + dt * (rate[j] + foot[j] - last[j]);
            }
            let norm = down.iter().map(|v| v * v).sum::<f64>().sqrt();
            down = down.map(|v| v / norm);
        }
        s.imu.gravity = down;
        self.down = Some(down);
    }

    pub fn limit(&mut self, target: &mut [f64; N], measured: &[f64; N], walking: bool) {
        let tick = std::f64::consts::TAU / 4096.;
        let last = self.last.unwrap_or(duck_control::DEFAULT_POSITION);
        for (i, ((v, home), prev)) in target
            .iter_mut()
            .zip(duck_control::DEFAULT_POSITION)
            .zip(last)
            .enumerate()
        {
            let leg = walking && !(5..10).contains(&i);
            let band = if leg { 200. } else { 80. } * tick;
            let step = if leg { 35. } else { 12. } * tick;
            // Keep a reversing command from running ahead of the loaded knee.
            if leg {
                *v = v.clamp(measured[i] - band, measured[i] + band);
            }
            *v = v
                .clamp(home - band, home + band)
                .clamp(prev - step, prev + step);
        }
        self.last = Some(*target);
    }
}
