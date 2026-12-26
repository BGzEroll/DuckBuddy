// Add a tilt-only rotation to the PDB orientation. Gyro bias comes from SFLP.
// Opposing face midpoints and half spans / g, sensor XYZ. This PDB only.
// docs/measurements/pdb/six-faces.csv, compat/bringup/imu_check.py::fit
const BIAS: [f64; 3] = [0.4009535, 0.763158, 5.8482515];
const GAIN: [f64; 3] = [0.99002427, 0.98975053, 0.99059715];

#[derive(Default)]
pub struct Tilt {
    previous: Option<(u32, [f64; 3], [f64; 3])>,
}

fn cross([x, y, z]: [f64; 3], [a, b, c]: [f64; 3]) -> [f64; 3] {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}
fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn corrected_accel(accel: [f32; 3]) -> [f64; 3] {
    std::array::from_fn(|j| (f64::from(accel[j]) - BIAS[j]) / GAIN[j])
}

impl Tilt {
    pub fn correct(
        &mut self,
        time: u32,
        accel: [f32; 3],
        gyro: [f32; 3],
        q: [f32; 4],
    ) -> Option<[f32; 4]> {
        let len = q.iter().map(|x| x * x).sum::<f32>().sqrt();
        if !(0.98..=1.02).contains(&len) {
            return None;
        }
        let q = q.map(|x| x / len);
        let a = corrected_accel(accel);
        let magnitude = dot(a, a).sqrt();
        let rate = gyro.map(f64::from);
        let dt = self
            .previous
            .map_or(0., |(t, _, _)| time.wrapping_sub(t) as f64 * 1e-6);
        let up = match self.previous {
            Some((_, old, prior)) if dt > 0. && dt < 0.1 => {
                // A fixed world vector rotates by minus the body increment.
                let step = std::array::from_fn(|i| -0.5 * dt * (prior[i] + rate[i]));
                let d = cross(step, old);
                let d2 = cross(step, d);
                let weight = if (magnitude - 9.80665).abs() < 1.3 {
                    dt / (0.6 + dt)
                } else {
                    0.
                };
                let v = std::array::from_fn(|i| {
                    let predicted = old[i] + d[i] + 0.5 * d2[i];
                    if weight > 0. {
                        predicted + weight * (a[i] / magnitude - predicted)
                    } else {
                        predicted
                    }
                });
                v.map(|x| x / dot(v, v).sqrt())
            }
            _ if (magnitude - 9.80665).abs() < 1.3 => a.map(|v| v / magnitude),
            _ => return None,
        };
        let [w, x, y, z] = q.map(f64::from);
        let raw = [
            2. * (x * z - w * y),
            2. * (y * z + w * x),
            1. - 2. * (x * x + y * y),
        ];
        // Right-multiply by the shortest rotation from corrected up to raw up.
        let s = 1. + dot(up, raw);
        let u = cross(up, raw);
        let norm = (s * s + dot(u, u)).sqrt();
        if !norm.is_finite() || norm <= 1e-6 {
            return None;
        }
        let [a, b, c] = u;
        let updated = [
            w * s - x * a - y * b - z * c,
            w * a + x * s + y * c - z * b,
            w * b - x * c + y * s + z * a,
            w * c + x * b - y * a + z * s,
        ];
        self.previous = Some((time, up, rate));
        Some(updated.map(|v| (v / norm) as f32))
    }
}
