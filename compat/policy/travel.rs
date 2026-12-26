// r16 joint coordinates, degrees relative to the jig. The CAD reference
// corresponds to Home. Knee clearance depends on hip and ankle pitch.
const LEG: [[f64; 2]; 5] = [
    [-19., 18.],
    [-13., 22.],
    [-75., 65.],
    [-55., 70.],
    [-18., 67.],
];
const HEAD: [[f64; 2]; 5] = [
    [-50., 48.],
    [-45., 90.],
    [-145., 145.],
    [-9., 13.],
    [0., 21.],
];

// Mirrored settled sitstand pose, rounded inward to clear the foot shells.
// Used only for picking up a slumped robot, never to drive a live policy.
pub fn brace_pose() -> [f64; 15] {
    [
        0., 0., -26., 68., 6., 20., 20., 0., 0., 0., 0., 0., 26., -68., -6.,
    ]
    .map(f64::to_radians)
}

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
        // At yaw zero the thigh approaches the case with outward roll
        // beyond 20 degrees of pitch. Preserve the free sagittal sweep.
        let roll = roll.min(14. - 0.24 * (pitch - 20.));
        let toes = 1.6 * (roll + 13.);
        let shell = (0.65 * roll - 9.).max(0.17 * pitch - 7.).min(0.);
        let yaw = yaw.clamp(shell.max(-toes), toes.min(18.));
        // Avoid folding the foot into the hip bracket.
        // CAD: at -30° hip pitch, 60° knee and 0° ankle clear the yoke;
        // 70° contacts the foot shell. More ankle pitch opens the gap.
        let knee = knee
            .min(65. + 0.66 * ankle)
            .min(70. + (pitch + 35.).min(0.) * 0.45);
        q[i..i + 5].copy_from_slice(&[yaw, roll, pitch, knee, ankle].map(|v| mirror * v));
    }
    for (v, [lo, hi]) in q[5..10].iter_mut().zip(HEAD) {
        *v = v.clamp(lo, hi);
    }
    // The head shell approaches the case when the neck and head
    // both tip backwards. Pan stays in one absolute turn, never modulo.
    // The foot and lower bill enter the same space only at combined extremes.
    q[6] = q[6].min(90. - q[9]);
    let reach = (-q[2]).max(q[12]);
    let neck_min = (-50_f64).max(reach - 91.).max(q[6] - 100.);
    q[5] = q[5].min(q[6] + 20.).max(neck_min);
    // PitchFork and HeadBase intersect for some combinations of yaw and roll.
    if q[7].abs() > 10. {
        q[8] = q[8].clamp(-2., 2.);
    }
    q.map(f64::to_radians)
}

// The two head regions are individually convex. Pass through their overlap
// before switching so the head cannot cut across the fork.
pub fn transition(target: [f64; 15], measured: [f64; 15], previous: [f64; 15]) -> [f64; 15] {
    // ID 24 is passive, so use its measured opening for beak clearance.
    let mut input = target;
    input[6] = input[6].min(90_f64.to_radians() - measured[9].max(0.));
    let mut q = constrain(input);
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
        let mut seat = duck_control::SIT_POSITION;
        seat[6] = 90_f64.to_radians();
        seat[9] = 0.;
        for (before, after) in seat.into_iter().zip(constrain(seat)) {
            assert!((before - after).abs() < 1e-9);
        }
        let mut q = [0.; 15];
        q[..5].copy_from_slice(&[18., -13., -65., 50., -12.]);
        for j in 0..5 {
            q[10 + j] = -q[j];
        }
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!(v[0].abs() < 1e-9 && v[3] <= 57.1);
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
