// DuckBuddy Gateway adapter. Uses r16's Feetech joint, goal and gain conversions.
use super::*;
use std::array::from_fn;
use std::ffi::c_void;
const N: usize = NUM_JOINTS;
type Handle = *mut c_void;

#[repr(C)]
#[derive(Default)]
struct Motion {
    ticks: [u64; 2],
    seq: [u32; 2],
    published: [u32; 2],
    granted: u32,
    tick_us: f32,
    gyro: [f32; 3],
    accel: [f32; 3],
    q: [f32; 4],
    gravity: [f32; 3],
}
#[repr(C)]
#[derive(Default, Clone, Copy)]
struct Motor {
    velocity: f32,
    volts: f32,
    position: i16,
    current: i16,
    temperature: u8,
    status: u8,
}

#[link(name = "duckgateway")]
unsafe extern "C" {
    fn gw_open(out: *mut Handle, ids: *const u8, count: u32) -> i32;
    fn gw_close(h: Handle);
    fn gw_exchange(h: Handle, motors: *mut Motor, motion: *mut Motion) -> i32;
    fn gw_read(h: Handle, ids: *const u8, count: u32, reg: u8, width: u32, out: *mut u8) -> i32;
    fn gw_write(h: Handle, ids: *const u8, count: u32, reg: u8, width: u32, data: *const u8)
    -> i32;
}
fn check(rc: i32) -> Result<()> {
    match rc {
        0 => Ok(()),
        255 => Err(IoError::Bus(
            "Gateway handover unknown, cut servo power and reset both boards".into(),
        )),
        n if n < 0 => Err(IoError::Bus(
            std::io::Error::from_raw_os_error(-n).to_string(),
        )),
        n => Err(IoError::Bus(format!("PDB result {n}"))),
    }
}
pub struct GatewayIo {
    h: Handle,
    config: FeetechConfig,
    imu: SflpDecoder,
    last: Option<[u32; 2]>,
    stale: ImuStale,
    slow: Option<SlowSensors>,
    velocity: Option<(Instant, [f64; N])>,
    status: [u8; N],
    limp: [bool; N],
    powered: bool,
    sample: Option<Instant>,
    sent: bool,
}

impl Drop for GatewayIo {
    fn drop(&mut self) {
        unsafe { gw_close(self.h) }
    }
}

impl GatewayIo {
    pub fn open(config: FeetechConfig) -> Result<Self> {
        config.validate().map_err(IoError::Bus)?;
        if !config.imu || !config.hd1910_kissqy_profile || !config.hd1910_kissqy_use_local_goal {
            return Err(IoError::Bus(
                "Gateway requires HD-1910 local goal and IMU".into(),
            ));
        }
        let mut h = std::ptr::null_mut();
        check(unsafe { gw_open(&mut h, config.ids.as_ptr(), N as u32) })?;
        Ok(Self {
            h,
            imu: SflpDecoder::new(config.imu_mount).with_median(config.imu_median),
            limp: config.limp,
            config,
            last: None,
            stale: ImuStale::default(),
            slow: None,
            velocity: None,
            status: [0; N],
            powered: false,
            sample: None,
            sent: false,
        })
    }
    fn registers<const W: usize>(&self, reg: u8) -> Result<[[u8; W]; N]> {
        let mut rows = [[0; W]; N];
        check(unsafe {
            gw_read(
                self.h,
                self.config.ids.as_ptr(),
                N as u32,
                reg,
                W as u32,
                rows.as_mut_ptr().cast(),
            )
        })?;
        Ok(rows)
    }
    fn send<const W: usize>(&self, reg: u8, selected: [bool; N], rows: [[u8; W]; N]) -> Result<()> {
        let mut ids = [0; N];
        let mut data = [[0; W]; N];
        let mut n = 0;
        for j in 0..N {
            if selected[j] {
                ids[n] = self.config.ids[j];
                data[n] = rows[j];
                n += 1;
            }
        }
        if n == 0 {
            return Ok(());
        }
        check(unsafe {
            gw_write(
                self.h,
                ids.as_ptr(),
                n as u32,
                reg,
                W as u32,
                data.as_ptr().cast(),
            )
        })
    }
    fn configure<const W: usize>(&self, reg: u8, rows: [[u8; W]; N]) -> Result<()> {
        self.send(reg, [true; N], rows)?;
        if self.registers::<W>(reg)? != rows {
            return Err(IoError::Bus(format!("register {reg} readback mismatch")));
        }
        Ok(())
    }
    pub fn check_registers(&mut self) -> Result<usize> {
        for (i, b) in self.registers::<34>(0)?.iter().enumerate() {
            if le16(b, 3) != 0x1f0a
                || b[5] != self.config.ids[i]
                || b[6] != 0
                || b[33] != 0
                || le16(b, 9) != 0
                || le16(b, 11) != 4095
            {
                return Err(IoError::Bus(format!(
                    "ID {}: need HD-1910, 1 Mbps, mode 0, limits 0..4095",
                    self.config.ids[i]
                )));
            }
        }
        self.set_torque(false)?;
        self.configure(48, [1000u16.to_le_bytes(); N])?;
        let [a, b] = self.config.current_limit_counts().to_le_bytes();
        let [c, d] = RUNNING_SPEED.to_le_bytes();
        self.configure(GOAL_CURRENT, [[a, b, c, d]; N])?;
        self.configure(
            KP,
            self.config
                .position_kp
                .map(|p| [p, self.config.position_kd]),
        )?;
        Ok(0)
    }
    fn counts(&self) -> Result<[u16; N]> {
        let counts = self
            .registers::<2>(PRESENT_POSITION)?
            .map(u16::from_le_bytes);
        if counts.iter().any(|&v| v > 4095) {
            return Err(IoError::Bus("position outside one turn".into()));
        }
        Ok(counts)
    }
    pub fn present_positions(&mut self) -> Result<[f64; N]> {
        let c = self.counts()?;
        Ok(from_fn(|i| {
            counts_to_rad(c[i], self.config.signs[i], self.config.offsets[i])
        }))
    }
    fn goals(&self, selected: [bool; N], counts: [u16; N]) -> Result<()> {
        self.send::<6>(
            GOAL_POSITION,
            selected,
            counts.map(|v| self.config.goal_block(v).try_into().unwrap()),
        )
    }
    fn fresh(&self) -> Result<()> {
        if self
            .sample
            .is_some_and(|t| t.elapsed() < Duration::from_millis(20))
        {
            Ok(())
        } else {
            Err(IoError::Bus("no current feedback".into()))
        }
    }
    fn switch(&self, selected: [bool; N], on: bool) -> Result<()> {
        if !selected.contains(&true) {
            return Ok(());
        }
        if on {
            self.fresh()?;
            let here = self.counts()?;
            self.fresh()?;
            self.goals(selected, here)?;
        }
        self.send(TORQUE_ENABLE, selected, [[on as u8]; N])?;
        let actual = self.registers::<1>(TORQUE_ENABLE)?;
        if (0..N).any(|j| selected[j] && actual[j][0] != on as u8) {
            return Err(IoError::Bus("torque readback mismatch".into()));
        }
        Ok(())
    }
    pub fn interpolate_to(
        &mut self,
        target: &[f64; N],
        duration: Duration,
        step: Duration,
    ) -> Result<()> {
        let start = self.present_positions()?;
        let steps = (duration.as_secs_f64() / step.as_secs_f64()).ceil().max(1.) as u32;
        for i in 1..=steps {
            let now = Instant::now();
            self.read()?;
            let t = i as f64 / steps as f64;
            self.write(&JointTargets::new(from_fn(|j| {
                start[j] + (target[j] - start[j]) * t
            })))?;
            std::thread::sleep(step.saturating_sub(now.elapsed()));
        }
        Ok(())
    }
    fn sample(&mut self) -> Result<Sensors> {
        let started = Instant::now();
        let mut m = Motion::default();
        let mut f = [Motor::default(); N];
        check(unsafe { gw_exchange(self.h, f.as_mut_ptr(), &mut m) })?;
        if self.last.is_some_and(|last| {
            (0..2).any(|i| !matches!(m.seq[i].wrapping_sub(last[i]), 1..=0x7fffffff))
        }) || m
            .published
            .iter()
            .any(|&us| m.granted.wrapping_sub(us) as i32 > 20_000)
        {
            self.stale.total += 1;
            self.stale.run += 1;
            return Err(IoError::Bus("stale PDB IMU".into()));
        }
        if started.elapsed() >= Duration::from_millis(20) {
            return Err(IoError::Bus("late Gateway exchange".into()));
        }
        self.last = Some(m.seq);
        self.stale.run = 0;
        if f.iter().any(|v| !(0..4096).contains(&v.position)) {
            return Err(IoError::Bus("position outside one turn".into()));
        }
        let imu = self
            .imu
            .gateway(m.q, m.gyro, m.accel, m.gravity)
            .ok_or_else(|| IoError::Bus("invalid PDB IMU".into()))?;
        let mut volts = 0.;
        let mut count = 0;
        for (i, v) in f.iter().enumerate() {
            if v.status != self.status[i] {
                tracing::warn!(
                    id = self.config.ids[i],
                    status = v.status,
                    "HD-1910 status changed"
                );
                self.status[i] = v.status;
            }
            if v.volts > 0. {
                volts += f64::from(v.volts);
                count += 1;
            }
        }
        if count > 0 {
            self.slow = Some(SlowSensors {
                volts: volts / f64::from(count),
                temps_c: f.map(|v| f64::from(v.temperature)),
            });
        }
        let mut velocities =
            from_fn(|i| f64::from(f[i].velocity) * f64::from(self.config.signs[i]));
        let now = Instant::now();
        if let Some((at, previous)) = self.velocity.replace((now, velocities))
            && now.duration_since(at) <= Duration::from_millis(100)
        {
            velocities = previous
        }
        self.sample = Some(now);
        self.sent = false;
        Ok(Sensors {
            positions: from_fn(|i| {
                counts_to_rad(
                    f[i].position as u16,
                    self.config.signs[i],
                    self.config.offsets[i],
                )
            }),
            velocities,
            currents_ma: f
                .map(|v| f64::from(v.current.unsigned_abs()) * self.config.current_ma_per_count),
            imu,
        })
    }
}
impl RobotIo for GatewayIo {
    fn read(&mut self) -> Result<Sensors> {
        self.sample = None;
        self.slow = None;
        let r = self.sample();
        if r.is_err() {
            self.velocity = None
        }
        r
    }
    fn write(&mut self, targets: &JointTargets) -> Result<()> {
        if !self.powered {
            return Ok(());
        }
        self.fresh()?;
        if self.sent {
            return Err(IoError::Bus(
                "target already submitted for this sample".into(),
            ));
        }
        self.sent = true;
        self.goals(
            self.limp.map(|x| !x),
            from_fn(|j| {
                rad_to_counts(
                    targets.positions[j],
                    self.config.signs[j],
                    self.config.offsets[j],
                )
            }),
        )
    }
    fn set_torque(&mut self, on: bool) -> Result<()> {
        self.powered = false;
        let result = self.switch(self.limp.map(|x| !on || !x), on);
        if on && result.is_err() {
            self.switch([true; N], false)?;
        }
        result?;
        self.powered = on;
        Ok(())
    }
    fn set_limp(&mut self, mask: [bool; N]) -> Result<()> {
        let next = from_fn(|i| mask[i] || self.config.limp[i]);
        if self.powered && next != self.limp {
            let off = from_fn(|i| next[i] && !self.limp[i]);
            let on = from_fn(|i| !next[i] && self.limp[i]);
            if let Err(e) = self.switch(off, false) {
                self.set_torque(false)?;
                return Err(e);
            }
            self.limp = from_fn(|i| self.limp[i] || next[i]);
            if let Err(e) = self.switch(on, true) {
                self.switch(on, false)?;
                return Err(e);
            }
        }
        self.limp = next;
        Ok(())
    }
    fn set_gain(&mut self, kp: u16) -> Result<()> {
        self.configure(KP, self.config.position_kp.map(|p| [kp_for_gain(kp, p)]))
    }
    fn slow_sensors(&mut self) -> Result<SlowSensors> {
        self.slow
            .ok_or_else(|| IoError::Bus("no current voltage sample".into()))
    }
    fn imu_ready(&self) -> bool {
        self.sample.is_some() && self.imu.ready()
    }
    fn imu_stale(&self) -> ImuStale {
        self.stale
    }
}
