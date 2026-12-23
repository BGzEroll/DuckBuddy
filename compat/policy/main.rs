#[allow(dead_code)]
#[path = "../../build/policy-r16/robotd/src/control.rs"]
mod control;
use duck_control::{
    fall::*, feetech::*, model::JOINT_LIMITS, policy::*, safety::*, thermal::ThermalGuard, *,
};
use gateway_io::*;
use serde_json::json;
use sha2::{Digest, Sha256};
use std::{
    array::from_fn,
    fs::{self, File},
    io::{BufRead, BufReader, BufWriter, Write},
    path::Path,
    time::Duration,
};

// Pure startup checks extracted verbatim from the pinned daemon, without the daemon.
include!("../../build/policy-r16/robotd/src/startup.rs");

type Result<T> = std::result::Result<T, Box<dyn std::error::Error>>;
const PERIOD: Duration = Duration::from_millis(20);

fn bundle() -> Result<(Policy, robotd_params::ResolvedPolicy)> {
    let root = if cfg!(test) {
        Path::new("build")
    } else {
        Path::new(".")
    };
    for line in include_str!("models.sha256").lines() {
        let (expected, path) = line.split_once("  ").unwrap();
        if Sha256::digest(fs::read(root.join(path))?)
            .iter()
            .map(|v| format!("{v:02x}"))
            .collect::<String>()
            != expected
        {
            return Err(format!("hash mismatch {path}").into());
        }
    }
    let params: robotd_params::Params =
        toml::from_str(&fs::read_to_string(root.join("walk-hd1910.toml"))?)?;
    let p = params.policy.resolved();
    let local = |path: &Path| root.join("policies").join(path.file_name().unwrap());
    let paths = PolicyPaths {
        walk: local(&p.walk),
        stand: p.stand.as_deref().map(local),
        sitstand: p.sitstand.as_deref().map(local),
        ground_pick: p.ground_pick.as_deref().map(local),
        roulade: p.roulade.as_deref().map(local),
        lie: None,
        kick_left: None,
        kick_right: None,
    };
    Ok((Policy::load(&paths, DEFAULT_STANDING_THRESHOLD)?, p))
}
macro_rules! controller {
    ($m:ident,$policy:expr,$p:expr) => {{
        let p = &$p;
        $m::Controller::new(
            $policy,
            $m::Tuning {
                kissqy_skill_passthrough: true,
                action_scale: p.action_scale,
                standing_action_scale: p.standing_action_scale,
                standing_gain_ratio: p.standing_gain_ratio,
                gain: p.gain,
                head_lowpass: p.head_lowpass,
                head_deadband: p.head_deadband,
                legs_lowpass: p.legs_lowpass,
                walk_settle_s: p.walk_settle_s,
                walk_stands: p.walk_stands,
            },
            $m::SkillTuning {
                ground_pick_period: p.ground_pick_period,
                ground_pick_action_scale: p.ground_pick_action_scale,
                ground_pick_gain_ratio: p.ground_pick_gain_ratio,
                kick_duration: p.kick_duration,
                roulade_duration: p.roulade_duration,
                roulade_action_scale: p.roulade_action_scale,
                roulade_gain_ratio: p.roulade_gain_ratio,
            },
        )
    }};
}
fn synthetic(i: u32, c: &FeetechConfig) -> Sample {
    let ns = i as u64 * 20_000_000;
    let t = (ns / 1000) as u32;
    Sample {
        start_ns: ns,
        finish_ns: ns + 8_000_000,
        granted: t,
        seq: i,
        request: i as u16,
        tick: i,
        tick_us: 21.78636,
        dt: [0.001002, 0.002004],
        ticks: [920 * i as u64, 920 * i as u64],
        imu_seq: [20 * i, 10 * i],
        published: [t + 3900, t + 3300],
        updated: ALL,
        slow_mask: ALL,
        fast: from_fn(|j| t + 1000 + j as u32 * 200),
        slow: [t + 3600; N],
        temp: [28; N],
        voltage: [75; N],
        accel: [0., 0., -9.80665],
        gyro: [0.01, -0.02, 0.03],
        q: c.imu_mount.map(|x| x as f32),
        gravity: [0., 0., -9.80665],
        pos: from_fn(|j| rad_to_counts(DEFAULT_POSITION[j], c.signs[j], c.offsets[j]) as i16),
        speed: from_fn(|j| ((i + j as u32) % 5) as i16 - 2),
        ..Default::default()
    }
}
fn command(script: &str, i: u32) -> (Command, bool) {
    let mut c = Command::default();
    let mut pose = false;
    if matches!(script, "sweep" | "handoff") {
        match (i / 100) % 8 {
            0 => c.twist[0] = 0.15,
            1 => c.twist[0] = -0.10,
            2 => c.twist[1] = 0.08,
            3 => c.twist[2] = 0.35,
            4 => c.head = [0.05, -0.1, 0.15, 0.05],
            6 => {
                pose = true;
                c.body = obs::BodyPose {
                    z: 0.005,
                    roll: 0.05,
                    pitch: -0.05,
                }
            }
            _ => (),
        }
    }
    (c, pose)
}
fn finite(s: &control::Step) -> Result<()> {
    if s.obs.iter().chain(&s.raw).all(|x| x.is_finite())
        && s.targets.iter().chain(&s.unfiltered).all(|x| x.is_finite())
    {
        Ok(())
    } else {
        Err("non-finite policy trace".into())
    }
}
fn cpu_seconds() -> f64 {
    let mut t = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe {
        libc::clock_gettime(libc::CLOCK_PROCESS_CPUTIME_ID, &mut t);
    }
    t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
}
fn temp() -> Option<i32> {
    (0..5)
        .filter_map(|i| {
            fs::read_to_string(format!("/sys/class/thermal/thermal_zone{i}/temp"))
                .ok()?
                .trim()
                .parse()
                .ok()
        })
        .max()
}
fn run() -> Result<()> {
    let args: Vec<_> = std::env::args().collect();
    if args.len() < 5 {
        return Err("policy-shadow synthetic|paced|sync|async|replay N zero|sweep|skills|handoff OUT [samples.jsonl]".into());
    }
    let mode = args[1].as_str();
    let frames: u32 = args[2].parse()?;
    let script = args[3].as_str();
    let out = Path::new(&args[4]);
    if frames == 0
        || frames > u32::MAX - 24
        || !matches!(script, "zero" | "sweep" | "skills" | "handoff")
        || !matches!(mode, "synthetic" | "paced" | "sync" | "async" | "replay")
    {
        return Err("invalid scenario".into());
    }
    let mut replay = if mode == "replay" {
        Some(BufReader::new(File::open(args.get(5).ok_or("missing replay file")?)?).lines())
    } else {
        None
    };
    let map: Map = toml::from_str(&fs::read_to_string("mapping.toml")?)?;
    let cfg = map.config()?;
    fs::create_dir(out)?;
    if let Err(e) = record(mode, frames, script, out, &mut replay, map, cfg) {
        if !out.join("failure.json").exists() {
            let msg = e.to_string();
            let marker = if msg.contains("handover unknown") {
                "unknown"
            } else {
                "not confirmed"
            };
            let _ = fs::write(
                out.join("failure.json"),
                json!({"stage":"record","handover":marker,"error":msg}).to_string(),
            );
        }
        return Err(e);
    }
    Ok(())
}
fn record(
    mode: &str,
    frames: u32,
    script: &str,
    out: &Path,
    replay: &mut Option<std::io::Lines<BufReader<File>>>,
    map: Map,
    cfg: FeetechConfig,
) -> Result<()> {
    let live = matches!(mode, "sync" | "async");
    let mut samples = BufWriter::with_capacity(262144, File::create(out.join("samples.jsonl"))?);
    let mut trace = BufWriter::with_capacity(262144, File::create(out.join("trace.jsonl"))?);
    let t = now();
    let (policy, p) = bundle().inspect_err(|e| {
        let _ = fs::write(
            out.join("failure.json"),
            json!({"stage":"onnx","error":e.to_string()}).to_string(),
        );
    })?;
    let mut controller = controller!(control, policy, p);
    // The recorded steady-state scenarios start with Controller::new. The
    // handoff scenario also models the daemon's fresh-enable transition.
    let handoff = script == "handoff";
    if handoff {
        controller.reset();
    }
    let mut ema = Command::default();
    let load_ns = now() - t;
    // The real reader never becomes Safety's writer. Only observe after the
    // real decoder has completed its 25 samples.
    let mut safety = Safety::new(FakeIo::new().frozen(), SafetyConfig::default());
    let mut fall = FallPredictor::new(FallPredictorConfig::default());
    let mut thermal = ThermalGuard::new(55., 70., 0., 5.);
    let mut regs = [[0u8; 71]; N];
    let board = if live {
        Some(Board::open(&cfg.ids, &mut regs).inspect_err(|e| {
            let _ = fs::write(
                out.join("failure.json"),
                json!({"stage":"discover","error":e.to_string()}).to_string(),
            );
        })?)
    } else {
        None
    };
    let mut io = GatewayIo::new(cfg, board);
    let meta = json!({"mode":mode,"frames":frames,"script":script,"load_ns":load_ns,"map":map,
        "home":DEFAULT_POSITION,"author_limits":JOINT_LIMITS,"virtual_mask":DRIVEN,
        "goal_at_center":io.config.goal_block(2048),
        "regs":live.then(||regs.iter().map(|r|r.to_vec()).collect::<Vec<_>>())});
    fs::write(out.join("meta.json"), serde_json::to_vec_pretty(&meta)?)?;
    let mut peak_temp = temp();
    let mut hold = None;
    let mut pack_samples = Vec::with_capacity(3);
    let start_cpu = cpu_seconds();
    let mut due = now();
    let start = due;
    if mode == "async" {
        let seed = io.board.as_mut().unwrap().seed()?;
        fs::write(out.join("seed.json"), serde_json::to_vec(&seed)?)?;
    }
    for k in 0..frames + 24 {
        if matches!(mode, "sync" | "paced") && due > now() {
            std::thread::sleep(Duration::from_nanos(due.saturating_sub(now())))
        }
        let sample = if let Some(lines) = replay.as_mut() {
            let first: Sample = serde_json::from_str(&lines.next().ok_or("short replay")??)?;
            if first.ticket != 0 {
                io.accept(first)?;
                serde_json::to_writer(&mut samples, &first)?;
                samples.write_all(b"\n")?;
                serde_json::from_str(&lines.next().ok_or("short replay")??)?
            } else {
                first
            }
        } else if let Some(b) = io.board.as_mut() {
            if mode == "async" {
                let mid = b.next(false)?;
                serde_json::to_writer(&mut samples, &mid)?;
                samples.write_all(b"\n")?;
                io.accept(mid)?;
            }
            io.board.as_mut().unwrap().next(k == frames + 23)?
        } else {
            synthetic(k + 1, &io.config)
        };
        let read_ns = now();
        io.accept(sample)?;
        let sensors = io.read()?;
        let slow = io.slow_sensors()?;
        let ready = io.imu_ready();
        if live && k % 50 == 0 && pack_samples.len() < 3 {
            pack_samples.push(slow.volts);
        }
        if ready {
            safety.observe(&sensors, PERIOD);
            thermal.update(slow.temps_c.into_iter().fold(0., f64::max));
            let prediction = fall.observe(&sensors.imu, PERIOD);
            let i = k - 24;
            if script == "skills" {
                match i {
                    0 | 60 => {
                        controller.sit_toggle()?;
                    }
                    130 => controller.start_ground_pick()?,
                    300 => {
                        controller.request_roulade()?;
                    }
                    _ => (),
                }
            }
            let (c, pose) = command(script, i);
            let (mut cmd, _) = safety.gate(c, Duration::ZERO);
            if thermal.walk_blocked() {
                cmd.twist = [0.; 3];
            }
            if handoff {
                for (v, x) in ema.twist.iter_mut().zip(cmd.twist) {
                    *v += 0.2 * (x - *v);
                }
                for (v, x) in ema.head.iter_mut().zip(cmd.head) {
                    *v += 0.2 * (x - *v);
                }
                if pose {
                    ema.body.z += 0.2 * (cmd.body.z - ema.body.z);
                    ema.body.roll += 0.2 * (cmd.body.roll - ema.body.roll);
                    ema.body.pitch += 0.2 * (cmd.body.pitch - ema.body.pitch);
                } else {
                    ema.body = Default::default();
                }
                cmd = ema;
            }
            let step = controller.step(&sensors, &cmd, pose, 0.02, 1.)?;
            finite(&step)?;
            let previous = hold.unwrap_or(if handoff {
                DEFAULT_POSITION
            } else {
                sensors.positions
            });
            let mut proposed = step.targets;
            if handoff && i < 40 {
                let mix = i as f64 * 0.02 / 0.8;
                for j in LEG_JOINTS.into_iter().chain(5..9) {
                    proposed[j] =
                        DEFAULT_POSITION[j] + mix * (step.targets[j] - DEFAULT_POSITION[j]);
                }
            }
            let applied = safety.apply(proposed, previous, step.gain)?;
            let target = safety.virtual_output().unwrap().positions;
            let counts = io.counts(target)?;
            let delta: [f64; N] = from_fn(|j| target[j] - previous[j]);
            let kp = io.config.position_kp.map(|v| kp_for_gain(step.gain, v));
            let end = now();
            if i % 50 == 0 {
                peak_temp = peak_temp.max(temp());
            }
            let row = json!({"ramp_refusal":if i==0{ramp_refusal(&sensors.positions)}else{None},"i":i,"seq":sample.seq,"label":step.label,"busy":step.busy,"settle":step.settle,
                "gain":step.gain,"kp":kp,"scale":step.scale,"obs":step.obs.as_slice(),"raw":step.raw,
                "unfiltered":step.unfiltered,"filtered":step.targets,"proposed":proposed,"virtual":target,"counts":counts,"delta":delta,
                "positions":sensors.positions,"velocity":sensors.velocities,"current_ma_candidate":sensors.currents_ma,
                "quat":sensors.imu.quat,"gravity":sensors.imu.gravity,"gyro":sensors.imu.gyro,
                "volts":slow.volts,"ready":ready,"fallen":safety.fallen(),"predicted":prediction,"hot":thermal.walk_blocked(),
                "limited":applied.limited_by(Limit::Range),"stage_ns":step.stage_ns,
                "read_ns":read_ns,"end_ns":end,"due_ns":if matches!(mode,"sync"|"paced"){due}else{sample.start_ns.saturating_sub(sample.late_ns as u64)}});
            serde_json::to_writer(&mut trace, &row)?;
            trace.write_all(b"\n")?;
            hold = Some(target);
        }
        serde_json::to_writer(&mut samples, &sample)?;
        samples.write_all(b"\n")?;
        due += 20_000_000;
    }
    let seconds = (now() - start) as f64 * 1e-9;
    let cpu = (cpu_seconds() - start_cpu) / seconds;
    if let Some(b) = io.board.take() {
        b.finish()?;
    }
    samples.flush()?;
    trace.flush()?;
    let mut usage: libc::rusage = unsafe { std::mem::zeroed() };
    unsafe {
        libc::getrusage(libc::RUSAGE_SELF, &mut usage);
    }
    let battery = if pack_samples.len() == 3 {
        pack_samples.sort_by(f64::total_cmp);
        let verdict = judge_pack(pack_samples[1], &[2], 8.4);
        Some(
            json!({"volts":pack_samples[1],"problem":verdict.problem,"cells":verdict.pack.map(|p|p.cells)}),
        )
    } else {
        None
    };
    let summary = json!({"mode":mode,"count":frames,"elapsed":seconds,"cpu_cores":cpu,"rss_kib":usage.ru_maxrss,
        "battery":battery,"peak_mC":peak_temp,"final_torque_all_zero":live.then_some(true)});
    fs::write(out.join("done.json"), summary.to_string())?;
    println!("{summary}");
    Ok(())
}

fn main() {
    if let Err(e) = run() {
        eprintln!(
            "{}",
            json!({"status":"FAIL","error":e.to_string(),"motion_allowed":false})
        );
        std::process::exit(1)
    }
}

#[cfg(test)]
#[allow(dead_code)]
#[path = "../../build/policy-r16/robotd/src/reference.rs"]
mod original;
#[cfg(test)]
mod tests;
