// Lock-step MuJoCo adapter. No Board, serial device or real-time waits.
use super::*;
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
    hold: bool,
    #[serde(default)]
    balance: bool,
    #[serde(default)]
    steps: bool,
}

pub fn run(mode: &str, ramp: u32) -> Result<()> {
    let map: Map = toml::from_str(&fs::read_to_string("mapping.toml")?)?;
    let c = map.config()?;
    let (policy, p) = bundle()?;
    let mut controller = controller!(control, policy, p);
    controller.reset();
    let mut command = Command::default();
    let mut last_speed = None;
    let mut last_pos = None;
    let mut start = None;
    let mut stance = Stance::default();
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
        let mut sensors = Sensors {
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
        let (mut target, gain, label) = if (tick as u32) < ramp {
            let a = tick as f64 / f64::from(ramp);
            (
                from_fn(|j| first[j] + a * (DEFAULT_POSITION[j] - first[j])),
                p.gain,
                "homing",
            )
        } else if u.hold {
            (DEFAULT_POSITION, p.gain, "held")
        } else {
            command.twist[0] += 0.2 * (u.vx - command.twist[0]);
            if u.balance {
                stance.observe(&mut sensors, 0.02);
            }
            let step = controller.step(&sensors, &command, false, 0.02, 1.)?;
            finite(&step)?;
            let a = ((tick as u32 - ramp) as f64 / 40.).min(1.);
            (
                from_fn(|j| DEFAULT_POSITION[j] + a * (step.targets[j] - DEFAULT_POSITION[j])),
                step.gain,
                step.label,
            )
        };
        if (u.balance || u.steps) && label != "homing" {
            stance.limit(
                &mut target,
                &positions,
                u.steps && matches!(label, "walk" | "settle"),
            );
        }
        target[9] = 0.;
        safety.observe(&sensors, PERIOD);
        safety.apply(target, previous, gain)?;
        let desired = safety.virtual_output().unwrap().positions;
        let bounded = if mode == "reference" {
            desired
        } else {
            travel::transition(desired, positions, previous)
        };
        let mut counts = from_fn(|j| rad_to_counts(bounded[j], c.signs[j], c.offsets[j]));
        let before = counts;
        if mode == "full" {
            unsafe {
                slew_counts(counts.as_mut_ptr(), prev.as_ptr(), DRIVEN);
            }
        }
        last_pos = Some(counts);
        let mut by_id = [0u16; N];
        for j in 0..N {
            by_id[usize::from(c.ids[j] - 10)] = counts[j];
        }
        let limited: [bool; N] = from_fn(|j| (bounded[j] - desired[j]).abs() > 1e-8);
        let slew: [bool; N] = from_fn(|j| before[j] != counts[j]);
        writeln!(
            out,
            "{}",
            json!({"goal":by_id,"limited":limited,"slew":slew,"policy":label,
             "kp":c.position_kp.map(|v|kp_for_gain(gain,v))})
        )?;
    }
    Ok(())
}

unsafe extern "C" {
    fn slew_counts(pos: *mut u16, previous: *const u16, mask: u16);
}
