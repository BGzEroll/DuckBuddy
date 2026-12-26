// r16 monitor. Only the control thread owns Board. IPC only sees immutable frames.
use super::*;
use crate::gateway::{Board, GatewayIo, Sample, now};
use arc_swap::ArcSwapOption;
use duck_control::{IoError, JointTargets, Sensors, SlowSensors, io::ImuStale};
use serde_json::{Value, json};
use std::{
    fs::File,
    io::{BufWriter, Write},
    sync::OnceLock,
};

pub static SESSION: OnceLock<Monitor> = OnceLock::new();
#[derive(serde::Deserialize)]
pub struct Profile {
    state: String,
    source: String,
    mapping: crate::gateway::Map,
    physical_limits: [[f64; 2]; 15],
}
pub struct Monitor {
    pub live: Option<(Profile, bool)>,
    pub trace: Option<PathBuf>,
    pub replay: Option<PathBuf>,
    pub shadow: bool,
    pub six_face: bool,
    pub failed: AtomicBool,
    outputs: ArcSwapOption<Outputs>,
    powered: AtomicBool,
    pub hold_requested: AtomicU64,
    pub bracing: AtomicBool,
    head_low_ticks: AtomicU64,
    pub action_request: ArcSwapOption<String>,
    record_until: AtomicU64,
    pub locked: AtomicU64,
    pub info: OnceLock<Value>,
    sample: ArcSwapOption<Sample>,
    last: ArcSwapOption<Value>,
    command: ArcSwapOption<(Instant, PolicyCommand)>,
}
pub fn readonly() -> bool {
    SESSION.get().is_some_and(|m| m.live.is_none())
}
pub fn live() -> bool {
    SESSION.get().is_some_and(|m| m.live.is_some())
}
impl Monitor {
    pub fn install(
        trace: Option<PathBuf>,
        shadow: bool,
        six_face: bool,
        replay: Option<PathBuf>,
        live: Option<(Profile, bool)>,
    ) {
        assert!(
            SESSION
                .set(Self {
                    live,
                    trace,
                    replay,
                    shadow,
                    six_face,
                    failed: false.into(),
                    outputs: ArcSwapOption::empty(),
                    powered: false.into(),
                    hold_requested: 0.into(),
                    bracing: false.into(),
                    head_low_ticks: 0.into(),
                    action_request: ArcSwapOption::empty(),
                    record_until: 0.into(),
                    locked: 0.into(),
                    info: OnceLock::new(),
                    sample: ArcSwapOption::empty(),
                    last: ArcSwapOption::empty(),
                    command: ArcSwapOption::empty()
                })
                .is_ok()
        );
    }
    fn head_low(&self) -> bool {
        self.head_low_ticks.load(Ordering::Acquire) >= 15
    }
    pub fn last_target(&self) -> Option<[f64; 15]> {
        self.outputs.load().as_ref().map(|o| o.bounded)
    }
    pub fn rpc(&self, request: &proto::Request) -> Option<proto::Response> {
        let id = request.id.clone();
        let err = |message: &str| {
            Some(proto::Response::err(
                id.clone(),
                proto::Error::new(proto::code::INVALID_REQUEST, message),
            ))
        };
        let head_low = self.head_low();
        let powered = self.powered.load(Ordering::Acquire);
        let params = request.params.as_ref();
        let rest = request.method == "robot.rest" && params.is_some_and(|p| p["on"] == true);
        if self.live.is_some()
            && powered
            && !head_low
            && (request.method == "robot.relax"
                || rest
                || (request.method == "robot.do"
                    && params.is_some_and(|p| p["skill"] == "rest_toggle")))
            && self.outputs.load().as_ref().is_none_or(|o| o.mask != 0)
        {
            return err("head still raised or moving; use duck rest to lower first");
        }
        match request.method.as_str() {
            "robot.health"
            | "robot.subscribe"
            | "robot.mode"
            | "robot.modelApi"
            | "robot.safeToRestart" => None,
            "robot.init" | "robot.enable" | "robot.relax" | "robot.stop" | "robot.move"
            | "robot.head" | "robot.pose" | "robot.rest" | "robot.do"
                if self.live.is_some() =>
            {
                None
            }
            "gateway.hold" | "gateway.brace" if self.live.is_some() => {
                let kind = if request.method == "gateway.brace" {
                    2
                } else {
                    1
                };
                self.hold_requested.store(kind, Ordering::Release);
                Some(proto::Response::ok(id, &json!({"accepted":true})))
            }
            "gateway.staged" | "gateway.abort" | "gateway.rejoin" | "gateway.park"
                if self.live.is_some() =>
            {
                // Abort supersedes a queued start/rejoin, never the reverse.
                let pending = Some(Arc::new(request.method.clone()));
                if request.method == "gateway.abort" {
                    self.action_request.store(pending);
                } else if self
                    .action_request
                    .compare_and_swap(&None::<Arc<String>>, pending)
                    .is_some()
                {
                    return err("action request already pending");
                }
                Some(proto::Response::ok(id, &json!({"accepted":true})))
            }
            "gateway.record" if self.live.is_some() && self.trace.is_none() => {
                let Some(ms) = request.params.as_ref().and_then(|v| v["ms"].as_u64()) else {
                    return err("expected ms");
                };
                let end = now().saturating_add(ms.saturating_mul(1_000_000));
                if self
                    .record_until
                    .compare_exchange(0, end, Ordering::AcqRel, Ordering::Acquire)
                    .is_err()
                {
                    return err("recording in progress");
                }
                Some(proto::Response::ok(
                    id,
                    &json!({"path":record_path(end),"end_ns":end}),
                ))
            }
            "gateway.status" => {
                let feedback_age = self
                    .sample
                    .load()
                    .as_ref()
                    .map_or(u64::MAX, |s| now().saturating_sub(s.finish_ns) / 1_000_000);
                let last = self.last.load();
                let age = last
                    .as_ref()
                    .and_then(|v| v["end_ns"].as_u64())
                    .map(|t| now().saturating_sub(t) / 1000);
                Some(proto::Response::ok(
                    id,
                    &json!({"head_low":head_low,"pid":std::process::id(),"backend":if self.live.is_some(){"direct-live"}else if self.replay.is_some(){"recording-replay"}else{"gateway-read-only"},"shadow":self.shadow,
                    "feedback_age_ms":feedback_age,"powered":self.powered.load(Ordering::Relaxed),
                    "recording":self.record_until.load(Ordering::Acquire)!=0,"bracing":self.bracing.load(Ordering::Acquire),"motion_allowed":self.live.is_some(),"six_face":self.six_face,"writes_blocked":self.locked.load(Ordering::Relaxed),
                    "startup":self.info.get(),"outputs":self.outputs.load().as_deref(),"age_us":age,"frame":last.as_deref()}),
                ))
            }
            "shadow.command" if self.shadow => {
                #[derive(serde::Deserialize, Default)]
                #[serde(default, deny_unknown_fields)]
                struct Virtual {
                    twist: [f64; 3],
                    head: [f64; 4],
                    body: [f64; 3],
                }
                let Ok(v) = serde_json::from_value::<Virtual>(
                    request.params.clone().unwrap_or(Value::Null),
                ) else {
                    return err("expected twist[3], head[4], body[3]");
                };
                if !v
                    .twist
                    .iter()
                    .chain(&v.head)
                    .chain(&v.body)
                    .all(|x| x.abs() <= 2.)
                {
                    return err("invalid virtual command");
                }
                let c = PolicyCommand {
                    twist: v.twist,
                    head: v.head,
                    body: BodyPose {
                        z: v.body[0],
                        roll: v.body[1],
                        pitch: v.body[2],
                    },
                };
                self.command.store(Some(Arc::new((Instant::now(), c))));
                Some(proto::Response::ok(id, &json!({"virtual_only":true})))
            }
            _ => {
                self.locked.fetch_add(1, Ordering::Relaxed);
                err("Gateway read-only: motion, writes and power control locked")
            }
        }
    }
}

type IoResult<T> = duck_control::io::Result<T>;
pub struct Reader {
    io: GatewayIo,
    good: bool,
    replay: Vec<Sample>,
    cursor: usize,
}
impl Reader {
    pub fn open(bus: &params::Bus) -> IoResult<Self> {
        let BusConfig::Feetech(c) = bus_config(bus).map_err(IoError::Bus)? else {
            return Err(IoError::Bus("HD-1910 required".into()));
        };
        if !c.imu
            || !c.hd1910_kissqy_profile
            || !c.hd1910_kissqy_use_local_goal
            || bus.port != "/dev/pdb-uart7"
        {
            return Err(IoError::Bus("requires the HD-1910 Gateway profile".into()));
        }
        let mut regs = [[0u8; 71]; 15];
        let mut replay = Vec::new();
        let board = if let Some(path) = &SESSION.get().unwrap().replay {
            let err = |e: std::io::Error| IoError::Bus(e.to_string());
            let text = std::fs::read_to_string(path).map_err(err)?;
            let mut lines = text.lines();
            let header: Value = serde_json::from_str(lines.next().unwrap_or(""))
                .map_err(|_| IoError::Bus("bad recording".into()))?;
            if header["ids"] != json!(c.ids) {
                return Err(IoError::Bus("capture ID order mismatch".into()));
            }
            for (j, row) in regs.iter_mut().enumerate() {
                let v: Vec<u8> = serde_json::from_value(header["registers"][j].clone())
                    .map_err(|_| IoError::Bus("invalid register snapshot".into()))?;
                *row = v
                    .try_into()
                    .map_err(|_| IoError::Bus("short snapshot".into()))?;
            }
            #[derive(serde::Deserialize)]
            struct Recorded {
                sample: Sample,
            }
            for line in lines {
                let r: Recorded = serde_json::from_str(line)
                    .map_err(|_| IoError::Bus("invalid recording".into()))?;
                replay.push(r.sample);
            }
            if replay.is_empty() {
                return Err(IoError::Bus("empty replay".into()));
            }
            None
        } else {
            let mut board = Board::open(&c.ids, &mut regs)?;
            board.sample_on_tick();
            Some(board)
        };
        let mut io = GatewayIo::new(c, board);
        if SESSION.get().unwrap().six_face {
            io.tilt = Some(Default::default());
        }
        Self::check_registers(&io, &regs)?;
        if let Some((p, ground)) = &SESSION.get().unwrap().live {
            let expected = p.mapping.config()?;
            io.config.limp[9] = true;
            if p.state != "verified"
                || p.source != "physical"
                || expected != io.config
                || expected.position_kd != 0
                || regs
                    .iter()
                    .any(|r| r[8] != 1 || r[48..50] != 1000u16.to_le_bytes())
            {
                return Err(IoError::Bus(
                    "profile not verified or does not match RAM/config".into(),
                ));
            }
            io.live(p.physical_limits, *ground)?;
        }
        Ok(Self {
            io,
            good: false,
            replay,
            cursor: 0,
        })
    }
    fn check_registers(io: &GatewayIo, regs: &[[u8; 71]; 15]) -> IoResult<()> {
        let c = &io.config;
        let expected = c.goal_block(2048);
        let mut mismatch = Vec::new();
        for (i, r) in regs.iter().enumerate() {
            if r[3..5] != [10, 31]
                || (if io.board.is_some() {
                    r[6] != 1
                } else {
                    r[6] > 1
                })
                || r[33] != 0
                || r[9..13] != [0, 0, 255, 15]
                || r[40] != 0
                || r[55] != 1
                || r[65] != 0
            {
                return Err(IoError::Bus(format!(
                    "ID {}: incompatible or faulted HD-1910",
                    c.ids[i]
                )));
            }
            if r[44..48] != expected[2..6]
                || r[48..50] != 1000u16.to_le_bytes()
                || r[50] != c.position_kp[i]
                || r[51] != c.position_kd
            {
                mismatch.push(c.ids[i]);
            }
        }
        let info = json!({"source":if io.board.is_some(){"physical"}else{"replay"},"ids":c.ids,"signs":c.signs,"offsets":c.offsets,"home":DEFAULT_POSITION,"sit":duck_control::SIT_POSITION,"seat_distance":SEATED_BOOT_RAD,
            "limits":duck_control::model::JOINT_LIMITS,"names":duck_control::JOINT_NAMES,
            "mount":c.imu_mount,"six_face":io.tilt.is_some(),"registers":regs.iter().map(|r|r.as_slice()).collect::<Vec<_>>(),
            "ram_mismatch":mismatch,"torque_checked_off":true,"configuration_written":false});
        SESSION.get().unwrap().info.set(info).unwrap();
        tracing::info!(
            ?mismatch,
            "read-only discovery: torque off; RAM left unchanged"
        );
        Ok(())
    }
}
impl Drop for Reader {
    fn drop(&mut self) {
        let m = SESSION.get().unwrap();
        if self.io.board.is_some() && (live() || (self.good && !m.failed.load(Ordering::Relaxed))) {
            match self.io.board.take().unwrap().finish() {
                Ok(()) => tracing::info!("final torque check: all 15 off"),
                Err(e) => {
                    m.failed.store(true, Ordering::Relaxed);
                    tracing::error!(%e,"final torque check failed")
                }
            }
        }
    }
}
impl RobotIo for Reader {
    fn read(&mut self) -> IoResult<Sensors> {
        self.good = false;
        if !self.replay.is_empty() {
            if self.cursor == self.replay.len() {
                self.cursor = 0;
                self.io = GatewayIo::new(self.io.config.clone(), None);
                self.io.tilt = SESSION.get().unwrap().six_face.then(Default::default);
            }
            self.io.accept(self.replay[self.cursor])?;
            self.cursor += 1;
        }
        let s = self.io.read().inspect_err(|e| {
            if let Some(sample)=self.io.sample{
                tracing::error!(%e,seq=sample.seq,io_us=(sample.finish_ns-sample.start_ns)/1000,"last validated completion");
            }
        })?;
        SESSION
            .get()
            .unwrap()
            .sample
            .store(Some(Arc::new(self.io.sample.unwrap())));
        if live() {
            let m = SESSION.get().unwrap();
            if gateway::travel::head_low(s.positions, s.imu.gravity, s.imu.gyro, s.velocities) {
                m.head_low_ticks.fetch_add(1, Ordering::Release);
            } else {
                m.head_low_ticks.store(0, Ordering::Release);
            }
        }
        self.good = true;
        Ok(s)
    }
    fn slow_sensors(&mut self) -> IoResult<SlowSensors> {
        self.io.slow_sensors()
    }
    fn imu_ready(&self) -> bool {
        self.io.imu_ready()
    }
    fn imu_stale(&self) -> ImuStale {
        self.io.imu_stale()
    }
    fn set_gain(&mut self, g: u16) -> IoResult<()> {
        self.io.set_gain(g)
    }
    fn set_torque(&mut self, t: bool) -> IoResult<()> {
        let m = SESSION.get().unwrap();
        if !t {
            m.bracing.store(false, Ordering::Release);
            self.io.brace = None;
        } else if m.bracing.load(Ordering::Acquire) {
            let c = &self.io.config;
            let pos = self.io.sample.unwrap().pos;
            self.io.brace = Some((
                now(),
                std::array::from_fn(|j| {
                    duck_control::feetech::counts_to_rad(pos[j] as u16, c.signs[j], c.offsets[j])
                }),
            ));
        }
        self.io
            .set_torque(t)
            .inspect(|_| SESSION.get().unwrap().powered.store(t, Ordering::Relaxed))
            .inspect_err(|_| SESSION.get().unwrap().failed.store(true, Ordering::Relaxed))
    }
    fn set_limp(&mut self, l: [bool; 15]) -> IoResult<()> {
        // The rest machine can wait for stillness after the RPC. Recheck
        // the actual neck release here, at the mask transition.
        let m = SESSION.get().unwrap();
        if l[5]
            && !m.head_low()
            && m.outputs
                .load()
                .as_ref()
                .is_some_and(|o| o.mask & (1 << 5) != 0)
        {
            return Err(IoError::Bus(
                "head moved during rest; keeping torque".into(),
            ));
        }
        self.io
            .set_limp(l)
            .inspect_err(|_| SESSION.get().unwrap().failed.store(true, Ordering::Relaxed))
    }
    fn write(&mut self, t: &JointTargets) -> IoResult<()> {
        let m = SESSION.get().unwrap();
        self.io.write(t)?;
        if live() {
            let (mask, sent) = self.io.outputs();
            m.bracing.store(self.io.brace.is_some(), Ordering::Release);
            m.outputs.store(Some(Arc::new(Outputs {
                mask,
                sent,
                safe: t.positions,
                bounded: self.io.bounded,
                kp: self.io.live_kp(),
            })));
        }
        Ok(())
    }
}

#[derive(serde::Serialize)]
struct Outputs {
    mask: u16,
    sent: [u16; 15],
    safe: [f64; 15],
    bounded: [f64; 15],
    kp: [u8; 15],
}

fn record_path(end: u64) -> PathBuf {
    PathBuf::from(format!("/dev/shm/duck-rise-{end}.jsonl"))
}

pub struct Trace {
    log: Option<BufWriter<File>>,
    sink: Safety<FakeIo>,
    held: [f64; 15],
    clipped: [u64; 15],
    peak: [f64; 15],
    upstream_clipped: [u64; 15],
}
impl Trace {
    pub fn new(held: [f64; 15]) -> std::io::Result<Self> {
        let mut log = None;
        if let Some(m) = SESSION.get()
            && let Some(path) = &m.trace
        {
            let mut f = BufWriter::new(File::options().write(true).create_new(true).open(path)?);
            writeln!(f, "{}", m.info.get().unwrap())?;
            log = Some(f);
        }
        Ok(Self {
            log,
            sink: Safety::new(FakeIo::new().frozen(), Default::default()),
            held,
            clipped: [0; 15],
            peak: [0.; 15],
            upstream_clipped: [0; 15],
        })
    }
    pub fn timing(
        &mut self,
        raw: Option<[f32; 14]>,
        targets: [f64; 15],
        stage: [u64; 3],
        write: u64,
        policy: &str,
        action: Option<staged::Progress>,
        details: impl FnOnce() -> Value,
    ) -> std::io::Result<()> {
        let m = SESSION.get().unwrap();
        let Some(o) = m.outputs.load_full() else {
            return Ok(());
        };
        let s = m.sample.load_full().unwrap();
        let end = now();
        // Align the sent setpoint with the encoder read from this cycle.
        let mut tracking = None;
        for j in 0..15 {
            if o.mask & (1 << j) == 0 {
                continue;
            }
            let gap = i32::from(o.sent[j]).abs_diff(i32::from(s.pos[j]));
            tracking = tracking.max(Some((gap, j)));
            let delta = (o.safe[j] - o.bounded[j]).abs();
            self.clipped[j] += u64::from(delta > 1e-8);
            self.peak[j] = self.peak[j].max(delta);
            self.upstream_clipped[j] += u64::from((targets[j] - o.safe[j]).abs() > 1e-8);
        }
        m.last.store(Some(Arc::new(
            json!({"seq":s.seq,"end_ns":end,"policy":policy,"action":action,"tracking":tracking,
            "raw":raw,"author":targets,"clipped":self.clipped,"peak_rad":self.peak,
            "r16_clipped":self.upstream_clipped,"elapsed_us":(end-s.start_ns)/1000}),
        )));
        let until = m.record_until.load(Ordering::Acquire);
        if until != 0 {
            if end >= until {
                self.log = None;
                m.record_until.store(0, Ordering::Release);
            } else if self.log.is_none() {
                match File::options()
                    .create_new(true)
                    .write(true)
                    .open(record_path(until))
                {
                    Ok(file) => self.log = Some(BufWriter::new(file)),
                    Err(e) => {
                        m.record_until.store(0, Ordering::Release);
                        tracing::warn!(%e,"cannot start capture");
                    }
                }
            }
        }
        let Some(log) = &mut self.log else {
            return Ok(());
        };
        let result = writeln!(
            log,
            "{}",
            json!({"sample":s.as_ref(),"details":details(),
            "corrected_accel":gateway::tilt::corrected_accel(s.accel),
            "start":s.start_ns,"servo":s.servo_done_ns,"imu":s.finish_ns,
            "age_us":s.published.map(|v|s.granted.wrapping_sub(v)), "stage":stage,
            "write":write,"end":end,"policy":policy,"action":action,"tracking":tracking,"raw":raw,"author":targets,"output":&*o,"pos":s.pos,"current":s.current,"target":s.target})
        );
        if let Err(e) = result {
            self.log = None;
            m.record_until.store(0, Ordering::Release);
            tracing::warn!(%e,"capture stopped");
        }
        Ok(())
    }
    pub fn tick(
        &mut self,
        s: &Sensors,
        ctrl: Option<&mut Controller>,
        ready: bool,
        fallen: bool,
        hot: bool,
    ) -> Result<(), Box<dyn std::error::Error>> {
        let m = SESSION.get().unwrap();
        let raw = m.sample.load_full().unwrap();
        let mut output = Value::Null;
        if ready && m.shadow {
            let command = m.command.load();
            let mut c = command
                .as_ref()
                .filter(|x| x.0.elapsed() < Duration::from_millis(500))
                .map_or_else(PolicyCommand::default, |x| x.1);
            if hot {
                c.twist = [0.; 3];
            }
            let pose = c.body != BodyPose::default();
            let step = ctrl
                .ok_or("policy unavailable")?
                .step(s, &c, pose, 0.02, 1.)?;
            if !step.raw.iter().chain(&step.obs).all(|v| v.is_finite())
                || !step.targets.iter().all(|v| v.is_finite())
            {
                return Err("nonfinite shadow".into());
            }
            let applied = self.sink.apply(step.targets, self.held, step.gain)?;
            let requested = self.sink.virtual_output().unwrap().positions;
            self.held = crate::gateway::travel::transition(requested, s.positions, self.held);
            let travel_limited = self
                .held
                .iter()
                .zip(requested)
                .any(|(v, u)| (v - u).abs() > 1e-9);
            output = json!({"obs":step.obs.as_slice(),"action":step.raw,"policy":step.label,"scale":step.scale,
                "unfiltered":step.unfiltered,"filtered":step.targets,"virtual":self.held,
                "limited":travel_limited || !applied.limits.is_empty(),"travel_limited":travel_limited,"stage_ns":step.stage_ns});
        }
        let frame = json!({"sample":raw.as_ref(),"ready":ready,"fallen":fallen,"hot":hot,
            "joints":s.positions,"velocity":s.velocities,"gravity":s.imu.gravity,"gyro":s.imu.gyro,
            "quat":s.imu.quat,"ramp_refusal":ramp_refusal(&s.positions),"shadow":output,"end_ns":now()});
        if let Some(log) = &mut self.log {
            writeln!(log, "{frame}")?;
            if raw.tick % 50 == 0 {
                log.flush()?;
            }
        }
        m.last.store(Some(Arc::new(frame)));
        Ok(())
    }
}
