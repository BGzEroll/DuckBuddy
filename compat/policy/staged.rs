// Ground rise for the physical HD-1910 build, at 50 Hz. Each support
// transition needs measured progress. No foot switches on this machine.
use duck_control::Sensors;
type Pose = [f64; 10];
// Left roll, hip, knee, ankle, mirrored right, neck, nod in degrees.
// Each row pair describes the middle and end of one transfer. Values
// are pre-feedback references from the M6 contact optimization.
const START: Pose = [2., -26., 68., 6., 2., -26., 68., 6., 12., 19.];
#[rustfmt::skip]
const REFS:[Pose;6]=[
[11.6769228, -37.6965604, 54.1574525, 46.491444, 4.4717936, -42.3094332, 70.4504819, 1.5171484, -4.4368452, 29.580772],
[-9.1584006, 14.1711864, 69.2972475, 66.1163632, 13.4244576, -42.6285296, 60.4360545, 9.1690373, 32.215038, 6.2725984],
[-12.4407959, 12.6140628, 68.1862697, 76.179461, 8.0388696, -48.9737328, 61.9882474, 50.4818148, -18.9284276, 9.2034516],
[-12.2722812, 20.4525844, 64.3881957, 69.615129, -7.4608259, 18.822992, 55.111743, 58.307377, -1.2931332, 14.8847184],
[-6.1290357, -6.1327861, 19.81641, 46.8962899, -8.6826622, -11.9383304, 19.9742098, 49.7431145, 11.0176774, 12.1470829],
[-1.2206498, -24.7958302, -5.1659868, 28.6633521, -5.1359188, -28.8315113, -3.6446797, 26.9689038, 18.9485005, 16.8848672],
];
fn smooth(t: f64) -> f64 {
    let a = t.clamp(0., 1.);
    a * a * (3. - 2. * a)
}

fn transfer(q: &mut Pose, stage: usize, phase: f64) -> f64 {
    let a = smooth(phase * 2.);
    let b = smooth(phase * 2. - 1.);
    for (j, v) in q.iter_mut().enumerate() {
        let mid = REFS[stage * 2][j];
        *v += a * (mid - *v) + b * (REFS[stage * 2 + 1][j] - mid);
    }
    a
}

// Feedback matrices fitted independently for the three support patterns.
fn first(z: &mut Pose, t: f64, p: f64, r: f64, left: f64) {
    transfer(z, 0, t);
    let e = p - 10. * t;
    let side = r - 10. * t;
    let foot = left + 90. * (1. - t);
    z[1] += 2.3315277 * e - 0.0331995 * side;
    z[5] += 1.8916745 * e + 2.344892 * side;
    z[8] += 1.7275555 * e;
    z[0] += 0.5800182 * side;
    z[4] += -1.5756148 * side;
    z[3] += 0.3759452 * e - 1.0715378 * foot;
    z[2] += 0.6382117 * foot;
    z[6] += -1.274823 * e;
}
fn second(z: &mut Pose, t: f64, p: f64, r: f64, left: f64, right: f64, dp: f64) {
    let a = transfer(z, 1, t);
    let e = p - 9.;
    let side = r - 10. * (1. - t);
    let foot = right + 90. * (1. - t);
    z[1] += a * (0.260324 * e + 0.9697074 * side);
    z[5] += a * (0.009131 * e - 0.0027068 * side);
    z[8] += a * 0.1277087 * e;
    z[0] += a * -0.7666852 * side;
    z[4] += a * -0.2311389 * side;
    z[3] += a * (-0.0875296 * e + 0.2374184 * left);
    z[2] += a * -0.1842909 * left;
    z[6] += a * 0.0409205 * foot;
    z[7] += a * -0.2826088 * foot;
    // Correct the measured lead-foot pitch while the other leg comes under
    // the body. During final placement both hips can participate.
    let u = smooth((t - 0.46) / 0.24);
    let v = smooth((t - 0.70) / 0.30);
    let mid = u - v;
    let pitch = p - 1. + 0.013 * dp;
    let roll = r - 9. * (1. - t);
    z[1] +=
        u * (-0.21749 * left - 0.199595 * pitch + 0.145713 * roll) + 1.363427 * mid + 3.309807 * v;
    z[2] += u * 0.080482 * left + 4.656209 * v;
    z[3] += u * (0.164269 * left - 0.166403 * pitch) - 1.247569 * v;
    z[5] +=
        v * (0.269629 * left - 0.13429 * pitch + 0.091213 * roll) + 10.082789 * mid + 2.090185 * v;
    z[6] += v * (0.119955 * pitch - 2.56582);
    z[7] += v * (0.362795 * left + 0.600198 * pitch - 1.391842);
    z[8] += u * (0.187928 * pitch - 0.459242 * left) - 8.291072 * mid - 2.296087 * v;
    z[0] += u * 0.62742 * roll + 2.769243 * v;
    z[4] += u * -0.496109 * roll - 2.088398 * v;
}
fn extend(z: &mut Pose, t: f64, p: f64, r: f64, left: f64, right: f64) {
    let a = transfer(z, 2, t);
    let e = p - 3.;
    for (i, side, foot) in [(0, r, left), (4, -r, right)] {
        z[i] += a * 0.2082437 * side;
        z[i + 1] += a * (0.9246038 * e - 1.7661743 * side - 0.6925377 * foot);
        z[i + 2] += a * (0.9854261 * e + 3.4553668 * side - 2.1169169 * foot);
        z[i + 3] += a * (2.6276288 * e - 0.8127463 * side - 1.0619781 * foot);
    }
    z[8] += a * 0.5913466 * e;
    z[9] += a * -0.7655777 * e;
}

// The reference may finish before the measured support reaches its gate.
// Only count *stalled* samples after that endpoint, never the motion itself.
#[derive(Clone, Copy, Default, serde::Serialize)]
pub struct Progress {
    pub phase: &'static str,
    pub fraction: f64,
    pub sole_pitch_deg: [f64; 2],
    pub neck_recovery_deg: f64,
    pub waiting_for: Option<&'static str>,
    pub gap: f64,
    pub idle_ticks: u32,
    pub stopped: Option<&'static str>,
}

impl Progress {
    fn running(phase: &'static str, fraction: f64) -> Self {
        Self {
            phase,
            fraction,
            ..Self::default()
        }
    }
}

#[derive(Default)]
pub struct Rise {
    first: f64,
    second: Option<f64>,
    extension: Option<f64>,
    pub progress: Progress,
    best_gap: [Option<f64>; 2],
    neck_recovery: f64,
}
fn sole_pitch(pitch: f64, q: &[f64; 15]) -> [f64; 2] {
    [pitch + q[2] - q[3] + q[4], pitch - q[12] + q[13] - q[14]]
}

impl Rise {
    fn advance(
        &mut self,
        phase: &'static str,
        fraction: f64,
        gate: Option<(&'static str, f64)>,
    ) -> bool {
        if fraction < 1. {
            self.progress = Progress::running(phase, fraction);
            return false;
        }
        let Some((reason, gap)) = gate else {
            self.best_gap = [None; 2];
            return true;
        };
        // Track new bests, not oscillation around an unchanged foot angle.
        // 1 degree exceeds encoder jitter. Successful captures waited less
        // than 0.3 s at the reference end. Allow a full second without gain.
        let p = &mut self.progress;
        let best =
            &mut self.best_gap[usize::from(matches!(reason, "right_fold" | "angular_speed"))];
        if best.is_none_or(|v| gap <= v - 1.) {
            *best = Some(gap);
            p.idle_ticks = 0;
        }
        p.phase = phase;
        p.fraction = 1.;
        p.waiting_for = Some(reason);
        p.gap = gap;
        p.idle_ticks += 1;
        false
    }

    pub fn target(&mut self, s: &Sensors) -> ([f64; 15], &'static str, bool) {
        let [gx, gy, gz] = s.imu.gravity;
        let p = gx.clamp(-1., 1.).asin().to_degrees();
        let r = (-gy).atan2(-gz).to_degrees();
        let dp = s.imu.gyro[1].to_degrees();
        let dr = s.imu.gyro[0].to_degrees();
        let q = s.positions.map(f64::to_degrees);
        let [left, right] = sole_pitch(p, &q);
        let mut z = START;
        let mut name = "plant_left";
        first(&mut z, self.first, p + 0.08 * dp, r + 0.07 * dr, left);
        // Training rollouts: the left sole bears load near horizontal,
        // while the right shin and heel still carry the other side.
        if self.second.is_none() {
            let gate = if left <= -7. || left >= 8. {
                Some(("left_sole", (-7. - left).max(left - 8.)))
            } else if right >= -60. {
                Some(("right_fold", right + 60.))
            } else {
                None
            };
            if self.advance(name, self.first, gate) {
                self.second = Some(0.);
            }
        }
        self.first = (self.first
            + (1. + 0.01 * (left + 90. * (1. - self.first))).clamp(0.6, 1.2) / 48.)
            .min(1.);
        if let Some(t) = self.second {
            name = "plant_right";
            second(&mut z, t, p + 0.07 * dp, r + 0.07 * dr, left, right, dp);
            if self.extension.is_none() {
                // Observe projected pitch while the trailing foot rotates.
                // On this machine the successful transfers were below -7.5°
                // in the stable series. Brake an early forward swing only.
                if right > -37.5 && right < -28. {
                    self.neck_recovery = self
                        .neck_recovery
                        .max((7. * (p + 0.10 * dp + 7.5)).min(14.));
                }
                // Keep that one correction through the transfer. Releasing
                // it mid-swing was too early for the measured neck response.
                if right < -20. {
                    z[8] += self.neck_recovery;
                }
                // A rolled chassis can leave one heel raised under load.
                // The contact sweep still showed ~4 N per side here.
                let feet = left.hypot(right);
                let rate = dp.abs().max(dr.abs());
                let gate = if feet >= 11. {
                    Some(("both_soles", feet - 11.))
                } else if rate >= 54. {
                    Some(("angular_speed", rate - 54.))
                } else {
                    None
                };
                if self.advance(name, t, gate) {
                    self.extension = Some(0.);
                }
            }
            self.second =
                Some((t + (1. + 0.009 * (right + 90. * (1. - t))).clamp(0.6, 1.2) / 28.).min(1.));
        }
        if let Some(t) = self.extension {
            name = "extend";
            self.progress = Progress::running(name, t);
            extend(&mut z, t, p + 0.10 * dp, r + 0.08 * dr, left, right);
            let k = (q[3] - q[13]) * 0.5;
            self.extension =
                Some((t + (1. + 0.01 * (66. * (1. - t) - k)).clamp(0.6, 1.2) / 64.).min(1.));
        }
        self.progress.sole_pitch_deg = [left, right];
        self.progress.neck_recovery_deg = self.neck_recovery;
        let mut target = [0.; 15];
        for (i, base, sign) in [(0, 0, 1.), (4, 10, -1.)] {
            // Domain of the fitted support references. Combined shell
            // clearance (including the knee) is applied by travel::transition.
            z[i] = z[i].clamp(-13., 14.);
            z[i + 1] = z[i + 1].clamp(-70., 20.);
            z[i + 3] = z[i + 3].clamp(-15., 67.);
            for j in 0..4 {
                target[base + j + 1] = sign * z[i + j];
            }
        }
        target[5] = z[8].clamp(-48., 38.);
        target[6] = z[9].clamp((target[5] - 20.).max(-15.), 46.);
        (
            target.map(f64::to_radians),
            name,
            self.extension == Some(1.),
        )
    }
}

#[derive(Default)]
pub struct Action {
    rise: Option<Rise>,
    park: Option<([f64; 15], [f64; 15], u32)>,
    held: Option<[f64; 15]>,
    pub progress: Option<Progress>,
}

impl Action {
    pub fn start(&mut self) {
        self.park = None;
        self.rise = Some(Rise::default());
    }

    // Return the support to blend back into. An ambiguous crouch stays held.
    pub fn rejoin(&mut self, s: &Sensors, tolerance: f64) -> Option<bool> {
        if !self.paused() || s.imu.gravity[2] >= -0.94 {
            return None;
        }
        let seated =
            duck_control::leg_distance(&s.positions, &duck_control::SIT_POSITION) < tolerance;
        if !seated
            && duck_control::leg_distance(&s.positions, &duck_control::DEFAULT_POSITION)
                >= tolerance
        {
            return None;
        }
        *self = Self::default();
        Some(seated)
    }

    pub fn lower(&mut self, from: [f64; 15], to: [f64; 15]) {
        self.park.get_or_insert((from, to, 0));
    }
    pub fn parking(&self) -> bool {
        self.park.is_some()
    }

    pub fn paused(&self) -> bool {
        self.held.is_some()
    }

    // Freeze one measured pose, not the unreachable reference. Torque and
    // the normal fall/thermal handling remain under robotd's ownership.
    pub fn step(
        &mut self,
        s: &Sensors,
        sitting: bool,
        abort: bool,
    ) -> Option<([f64; 15], &'static str, bool)> {
        if let Some(q) = self.held {
            return Some((q, "paused", false));
        }
        let mut result = None;
        let mut progress = if let Some((from, to, tick)) = &mut self.park {
            let phase = f64::from(*tick) / 150.;
            let mix = smooth(phase);
            *tick = (*tick + 1).min(150);
            let q = std::array::from_fn(|i| from[i] + (to[i] - from[i]) * mix);
            result = Some((q, "sit", false));
            Progress::running("park", phase)
        } else if let Some(plan) = self.rise.as_mut() {
            let step = plan.target(s);
            let p = plan.progress;
            if step.2 {
                self.rise = None;
            }
            result = Some(step);
            p
        } else if sitting && abort {
            let mut p = Progress::running("sit", 0.);
            let pitch = s.imu.gravity[0].clamp(-1., 1.).asin().to_degrees();
            let q = s.positions.map(f64::to_degrees);
            p.sole_pitch_deg = sole_pitch(pitch, &q);
            p
        } else {
            self.progress = None;
            return None;
        };
        if abort || progress.idle_ticks >= 50 {
            self.held = Some(s.positions);
            self.park = None;
            self.rise = None;
            progress.stopped = Some(if abort { "abort" } else { "stalled" });
            result = Some((s.positions, "paused", false));
        }
        self.progress = Some(progress);
        result
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn support_changes_need_measured_progress() {
        let mut s = Sensors::default();
        s.imu.gravity = [0., 0., -1.];
        s.positions[2] = -24_f64.to_radians();
        s.positions[3] = 66_f64.to_radians();
        s.positions[12] = -s.positions[2];
        s.positions[13] = -s.positions[3];
        let mut rise = Rise::default();
        for _ in 0..120 {
            assert_eq!(rise.target(&s).1, "plant_left");
        }
        s.positions[2] = 0.;
        s.positions[4] = s.positions[3];
        for _ in 0..120 {
            assert_eq!(rise.target(&s).1, "plant_right");
        }
        s.positions[12] = 0.;
        s.positions[14] = s.positions[13];
        s.imu.gyro[1] = 1.;
        assert_eq!(rise.target(&s).1, "plant_right");
        s.imu.gyro[1] = 0.;
        assert_eq!(rise.target(&s).1, "extend");
        s.positions = [0.; 15];
        for _ in 0..65 {
            let (q, name, done) = rise.target(&s);
            assert_eq!(name, "extend");
            assert_eq!(q[9], 0.);
            if done {
                return;
            }
        }
        panic!("extension never reached handover");
    }

    #[test]
    fn a_stalled_gate_holds_the_sample_until_explicit_rejoin() {
        for left_down in [false, true] {
            let mut s = Sensors::default();
            s.imu.gravity = [0., 0., -1.];
            s.positions[2] = if left_down { 0. } else { -1.4 };
            s.positions[12] = 1.4;
            let mut action = Action::default();
            action.start();
            for _ in 0..250 {
                let (_, label, done) = action.step(&s, false, false).unwrap();
                assert!(!done);
                if label == "paused" {
                    break;
                }
            }
            let p = action.progress.unwrap();
            assert_eq!(p.stopped, Some("stalled"));
            assert_eq!(
                p.waiting_for,
                Some(if left_down { "both_soles" } else { "left_sole" })
            );
            assert_eq!(p.idle_ticks, 50);
            let captured = s.positions;
            s.positions = [0.; 15];
            assert_eq!(
                action.step(&s, false, false),
                Some((captured, "paused", false))
            );
        }
    }

    #[test]
    fn abort_takes_effect_before_sending_another_reference() {
        for sitting in [false, true] {
            let mut action = Action::default();
            let mut s = Sensors::default();
            s.imu.gravity = [0., 0., -1.];
            if !sitting {
                action.start();
            }
            s.positions[4] = 0.25;
            assert_eq!(
                action.step(&s, sitting, true),
                Some((s.positions, "paused", false))
            );
            assert!(action.paused());
            assert_eq!(action.progress.unwrap().stopped, Some("abort"));
        }
    }
}
