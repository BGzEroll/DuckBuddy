// r16 joint coordinates, degrees relative to the jig. The CAD reference
// corresponds to Home. These are commissioning limits, not mechanical stops.
const LEG: [[f64; 2]; 5] = [
    [-12., 18.],
    [-13., 13.],
    [-70., 20.],
    [-55., 58.],
    [-18., 60.],
];
const HEAD: [[f64; 2]; 5] = [
    [-23., 48.],
    [-24., 55.],
    [-145., 145.],
    [-9., 13.],
    [0., 21.],
];

pub fn constrain(target: [f64; 15]) -> [f64; 15] {
    let mut q = target.map(f64::to_degrees);
    for (i, mirror) in [(0, 1.), (10, -1.)] {
        // Express both legs in the left leg's coordinates.
        let [yaw, roll, pitch, knee, ankle] = std::array::from_fn(|j| {
            let [lo, hi] = LEG[j];
            (mirror * q[i + j]).clamp(lo, hi)
        });
        // Inward roll reduces toe clearance. Outward yaw also approaches
        // the trunk shell and battery, depending on roll and thigh pitch.
        let toes = 1.6 * (roll + 13.);
        let shell = (0.65 * roll - 9.).max(0.17 * pitch - 7.);
        let yaw = yaw.clamp(shell.max(-toes), toes);
        // Avoid folding the foot into the hip bracket.
        let knee = knee.min(51. + 0.5 * ankle);
        q[i..i + 5].copy_from_slice(&[yaw, roll, pitch, knee, ankle].map(|v| mirror * v));
    }
    for (v, [lo, hi]) in q[5..10].iter_mut().zip(HEAD) {
        *v = v.clamp(lo, hi);
    }
    // The head shell approaches the case when the neck and head
    // both tip backwards. Pan stays in one absolute turn, never modulo.
    q[5] = q[5].min(q[6] + 20.);
    // PitchFork and HeadBase intersect for some combinations of yaw and roll.
    if q[7].abs() > 10. {
        q[8] = q[8].clamp(-2., 2.);
    }
    q.map(f64::to_radians)
}

// The two head regions are individually convex. Pass through their overlap
// before switching, so the slew limiter cannot cut across the fork.
pub fn transition(target: [f64; 15], measured: [f64; 15], previous: [f64; 15]) -> [f64; 15] {
    let mut q = constrain(target);
    let beyond =
        |j: usize, limit: f64| measured[j].abs().max(previous[j].abs()).to_degrees() > limit;
    if q[7].abs().to_degrees() > 10. && beyond(8, 2.1) {
        q[7] = previous[7].clamp(-10_f64.to_radians(), 10_f64.to_radians());
        q[8] = 0.;
    } else if q[8].abs().to_degrees() > 2. && beyond(7, 10.1) {
        q[8] = 0.;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn zero_home_and_leg_mirror() {
        for q in [[0.; 15], duck_control::DEFAULT_POSITION] {
            assert!(
                constrain(q)
                    .iter()
                    .zip(q)
                    .all(|(a, b)| (a - b).abs() < 1e-12)
            );
        }
        let mut q = [0.; 15];
        q[..5].copy_from_slice(&[18., -13., -65., 50., -12.]);
        for j in 0..5 {
            q[10 + j] = -q[j];
        }
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!(v[0].abs() < 1e-9 && v[3] <= 45.01);
        for j in 0..5 {
            assert_eq!(v[j], -v[10 + j]);
        }
    }

    #[test]
    fn head_crosses_overlap_first() {
        let mut tilted = [0.; 15];
        tilted[8] = -9_f64.to_radians();
        let mut turned = tilted;
        turned[7] = -45_f64.to_radians();
        let middle = transition(turned, tilted, tilted);
        assert_eq!(middle, [0.; 15]);
        assert_eq!(transition(turned, tilted, middle), middle);
        let far = transition(turned, middle, middle);
        assert!((far[8].to_degrees() + 2.).abs() < 1e-9);
        assert_eq!(transition(tilted, far, far), middle);
        assert_eq!(transition(tilted, middle, middle), tilted);
    }
    #[test]
    fn shell_and_single_turn() {
        let mut q = [0.; 15];
        q[0] = -12.;
        q[1] = 13.;
        q[2] = 15.;
        q[7] = 155.;
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!(v[0] > -1. && (v[7] - 145.).abs() < 1e-9);
        q[5..9].copy_from_slice(&[35., -15., -355., 10.]);
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!((v[7] + 145.).abs() < 1e-9);
        assert!((v[5] - 5.).abs() < 1e-9);
    }
}
