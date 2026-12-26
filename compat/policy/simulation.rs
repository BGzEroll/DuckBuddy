// Lock-step MuJoCo adapter. No Board, serial device or real-time waits.
use super::*;
#[path = "staged.rs"]
mod staged;
use std::io::{stdin, stdout};

#[derive(serde::Deserialize)]
struct Input {
    // Physical register order, IDs 10..24. IMU already in the trunk frame.
    pos: [u16; N],
    speed: [i16; N],
    gyro: [f64; 3],
    gravity: [f64; 3],
    quat: [f64; 4],
    vx: f64,
    #[serde(default)]
    vy: f64,
    #[serde(default)]
    neck: f64,
    #[serde(default)]
    yaw: f64,
    #[serde(default)]
    sit_toggle: bool,
    #[serde(default)]
    seated_start: bool,
    #[serde(default)]
    recover: bool,
    #[serde(default)]
    boot: bool,
    #[serde(default)]
    stand_up: bool,
    #[serde(default)]
    steady: bool,
    #[serde(default)]
    staged: bool,
    #[serde(default)]
    abort: bool,
    #[serde(default)]
    rejoin: bool,
    #[serde(default)]
    park: bool,
    #[serde(default)]
    hold: bool,
}

pub fn run(mode: &str, ramp: u32) -> Result<()> {
    let map: Map = toml::from_str(&fs::read_to_string("mapping.toml")?)?;
    let c = map.config()?;
    let (policy, p) = bundle()?;
    let mut controller = controller!(control, policy, p);
    controller.reset();
    let mut command = Command::default();
    let mut action = staged::Action::default();
    let mut resume_tick = ramp;
    let mut last_speed = None;
    let mut last_pos = None;
    let mut start = None;
    let mut brace = DEFAULT_POSITION;
    let mut out = stdout().lock();
    let decode = |raw: [u16; N]| from_fn(|j| counts_to_rad(raw[j], c.signs[j], c.offsets[j]));
    let mut safety = Safety::new(FakeIo::new().frozen(), SafetyConfig::default());
    for (tick, line) in stdin().lock().lines().enumerate() {
        let u: Input = serde_json::from_str(&line?)?;
        let raw = from_fn(|j| u.pos[usize::from(c.ids[j] - 10)]);
        let velocity = from_fn(|j| {
            f64::from(u.speed[usize::from(c.ids[j] - 10)])
                * f64::from(c.signs[j])
                * RAD_PER_SEC_PER_COUNT
        });
        let positions = decode(raw);
        let sensors = Sensors {
            positions,
            velocities: last_speed.replace(velocity).unwrap_or(velocity),
            imu: ImuData {
                gyro: u.gyro,
                gravity: u.gravity,
                quat: u.quat,
            },
            ..Default::default()
        };
        let first = *start.get_or_insert(positions);
        let prev = last_pos.unwrap_or(raw);
        let previous = decode(prev);
        if u.rejoin
            && let Some(seat) = action.rejoin(&sensors, 0.25)
        {
            controller.reset();
            if seat {
                controller.begin_shutdown_sit();
            }
            brace = positions;
            resume_tick = tick as u32;
        }
        if u.park && !action.parking() {
            action.lower(previous, travel::park_pose());
        }
        if tick == 0 && u.staged {
            action.start();
        }
        let (mut target, gain, label) = if let Some((q, label, done)) =
            action.step(&sensors, controller.is_sitting(), u.abort)
        {
            if done {
                resume_tick = tick as u32 + 1;
                brace = q;
            }
            (q, p.gain, label)
        } else if (tick as u32) < ramp {
            let a = tick as f64 / f64::from(ramp);
            (
                from_fn(|j| first[j] + a * (DEFAULT_POSITION[j] - first[j])),
                p.gain,
                "homing",
            )
        } else if u.hold {
            (DEFAULT_POSITION, p.gain, "held")
        } else {
            for (v, request) in command.twist.iter_mut().zip([u.vx, u.vy, u.yaw]) {
                *v += 0.2 * (request - *v);
            }
            command.head[0] += 0.2 * (u.neck - command.head[0]);

            if u.boot && tick as u32 == ramp {
                brace = positions;
                controller.begin_boot_rise();
            }
            if u.stand_up {
                controller.rise_on_standing()?;
            }
            if u.recover && tick as u32 == ramp {
                brace = positions;
                controller.rise_on_standing()?;
            }
            if u.seated_start && tick as u32 == ramp {
                brace = positions;
                controller.begin_shutdown_sit();
            }
            if u.sit_toggle {
                controller.sit_toggle()?;
            }
            let step = controller.step(&sensors, &command, false, 0.02, 1.)?;
            finite(&step)?;
            let a = if u.steady {
                1.
            } else {
                ((tick as u32 - resume_tick) as f64 / 40.).min(1.)
            };
            (
                from_fn(|j| brace[j] + a * (step.targets[j] - brace[j])),
                step.gain,
                step.label,
            )
        };
        target[9] = 0.;
        safety.observe(&sensors, PERIOD);
        safety.apply(target, previous, gain)?;
        let desired = safety.virtual_output().unwrap().positions;
        let bounded = if mode == "reference" {
            desired
        } else {
            travel::transition(desired, positions, previous)
        };
        let counts = from_fn(|j| rad_to_counts(bounded[j], c.signs[j], c.offsets[j]));
        last_pos = Some(counts);
        let mut by_id = [0u16; N];
        for j in 0..N {
            by_id[usize::from(c.ids[j] - 10)] = counts[j];
        }
        let limited: [bool; N] = from_fn(|j| (bounded[j] - desired[j]).abs() > 1e-8);
        writeln!(
            out,
            "{}",
            json!({"goal":by_id,"desired":desired,"limited":limited,"policy":label,"action":action.progress,"head_low":travel::head_low(positions, u.gravity, u.gyro, sensors.velocities),
             "kp":c.position_kp.map(|v|kp_for_gain(gain,v))})
        )?;
    }
    Ok(())
}
