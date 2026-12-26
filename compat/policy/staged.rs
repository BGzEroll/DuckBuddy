// Seated recovery, 50 Hz. The soles start almost vertical on the heels.
// Bring the trunk over them, roll one sole down at a time, then extend.
use duck_control::DEFAULT_POSITION;

pub const TICKS: u32 = 74;

fn interpolate<const N: usize>(t: u32, keys: &[(u32, [f64; N])]) -> [f64; N] {
    for pair in keys.windows(2) {
        let [(a, x), (b, y)] = [pair[0], pair[1]];
        if t <= b {
            let k = f64::from(t - a) / f64::from(b - a);
            return std::array::from_fn(|i| x[i] + k * (y[i] - x[i]));
        }
    }
    keys.last().unwrap().1
}

fn leg(t: u32) -> [f64; 4] {
    // Roll, hip pitch, knee and ankle in the left leg frame (degrees).
    interpolate(
        t,
        &[
            (0, [0., -26., 68., 6.]),
            (8, [0., -26., 68., 6.]),
            (20, [0., -68., 55., 39.]),
            (27, [-2., -64., 56., 66.]),
            (40, [-4., -16., 48., 66.]),
            (55, [-5., -11., 45., 56.]),
            (100, [-5., -26., 0., 26.]),
        ],
    )
}

#[derive(Default)]
pub struct Rise {
    error: f64,
}

impl Rise {
    pub fn target(&mut self, t: u32, gravity: [f64; 3]) -> [f64; 15] {
        let [pitch] = interpolate(
            t.max(40),
            &[(40, [11.]), (48, [4.]), (56, [7.]), (70, [7.]), (92, [0.])],
        );
        let error = gravity[0].clamp(-1., 1.).asin().to_degrees() - pitch;
        // Correct weight transfer only once the first sole is rolling flat.
        let trim = if t >= 43 {
            (0.8 * (error + 3. * (error - self.error))).clamp(-16., 16.)
        } else {
            0.
        };
        self.error = error;
        let mut q = [0.; 15];
        for (i, sign, step) in [(0, 1., t), (10, -1., t.saturating_sub(5))] {
            let [r, h, k, a] = leg(step);
            q[i + 1] = sign * r;
            q[i + 2] = sign * (h + 0.6 * trim);
            q[i + 3] = sign * (k - 0.3 * trim);
            q[i + 4] = sign * (a + 0.4 * trim).min(67.);
        }
        [q[5], q[6]] = interpolate(
            t,
            &[
                (0, [-10., 15.]),
                (24, [-21., 15.]),
                (46, [-6., 15.]),
                (90, [20., 20.]),
            ],
        );
        let weight = f64::from(t.saturating_sub(61).min(13)) / 13.;
        std::array::from_fn(|j| (1. - weight) * q[j].to_radians() + weight * DEFAULT_POSITION[j])
    }
}
