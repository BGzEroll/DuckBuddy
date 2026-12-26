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
pub struct Monitor {
    pub trace: Option<PathBuf>,
    pub replay: Option<PathBuf>,
    pub shadow: bool,
    pub failed: AtomicBool,
    pub locked: AtomicU64,
    pub info: OnceLock<Value>,
    sample: ArcSwapOption<Sample>,
    last: ArcSwapOption<Value>,
    command: ArcSwapOption<(Instant, PolicyCommand)>,
}
pub fn readonly() -> bool {
    SESSION.get().is_some()
}
impl Monitor {
    pub fn install(trace: Option<PathBuf>, shadow: bool, replay: Option<PathBuf>) {
        assert!(
            SESSION
                .set(Self {
                    trace,
                    replay,
                    shadow,
                    failed: false.into(),
                    locked: 0.into(),
                    info: OnceLock::new(),
                    sample: ArcSwapOption::empty(),
                    last: ArcSwapOption::empty(),
                    command: ArcSwapOption::empty()
                })
                .is_ok()
        );
    }
    pub fn rpc(&self, request: &proto::Request) -> Option<proto::Response> {
        let id = request.id.clone();
        let err = |message: &str| {
            Some(proto::Response::err(
                id.clone(),
                proto::Error::new(proto::code::INVALID_REQUEST, message),
            ))
        };
        match request.method.as_str() {
            "robot.health"
            | "robot.subscribe"
            | "robot.mode"
            | "robot.modelApi"
            | "robot.safeToRestart" => None,
            "gateway.status" => {
                let last = self.last.load();
                let age = last
                    .as_ref()
                    .and_then(|v| v["end_ns"].as_u64())
                    .map(|t| now().saturating_sub(t) / 1000);
                Some(proto::Response::ok(
                    id,
                    &json!({"backend":if self.replay.is_some(){"recording-replay"}else{"gateway-read-only"},"shadow":self.shadow,
                    "motion_allowed":false,"writes_blocked":self.locked.load(Ordering::Relaxed),
                    "startup":self.info.get(),"age_us":age,"frame":last.as_deref()}),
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
            Some(Board::open(&c.ids, &mut regs)?)
        };
        let io = GatewayIo::new(c, board);
        Self::check_registers(&io, &regs)?;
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
                || (if io.board.is_some() { r[6] != 1 } else { r[6] > 1 })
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
        let info = json!({"source":if io.board.is_some(){"physical"}else{"replay"},"ids":c.ids,"signs":c.signs,"offsets":c.offsets,"home":DEFAULT_POSITION,
            "limits":duck_control::model::JOINT_LIMITS,"names":duck_control::JOINT_NAMES,
            "mount":c.imu_mount,"registers":regs.iter().map(|r|r.as_slice()).collect::<Vec<_>>(),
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
        if self.io.board.is_some() && self.good && !m.failed.load(Ordering::Relaxed) {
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
        self.io.set_torque(t)
    }
    fn set_limp(&mut self, l: [bool; 15]) -> IoResult<()> {
        self.io.set_limp(l)
    }
    fn write(&mut self, t: &JointTargets) -> IoResult<()> {
        self.io.write(t)
    }
}

pub struct Trace {
    log: Option<BufWriter<File>>,
    sink: Safety<FakeIo>,
    held: [f64; 15],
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
        })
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
            self.held = self.sink.virtual_output().unwrap().positions;
            output = json!({"obs":step.obs.as_slice(),"action":step.raw,"policy":step.label,"scale":step.scale,
                "unfiltered":step.unfiltered,"filtered":step.targets,"virtual":self.held,
                "limited":!applied.limits.is_empty(),"stage_ns":step.stage_ns});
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
