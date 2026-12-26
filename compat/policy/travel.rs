// r16 joint coordinates, degrees relative to the jig. The CAD reference
// corresponds to Home. Knee clearance depends on hip and ankle pitch.
const LEG: [[f64; 2]; 5] = [
    [-19., 27.],
    [-22., 22.],
    [-82., 65.],
    [-55., 70.],
    [-18., 67.],
];
const HEAD: [[f64; 2]; 5] = [
    [-65., 48.],
    [-45., 90.],
    [-145., 145.],
    [-9., 13.],
    [0., 21.],
];

// Mirrored settled sitstand pose, rounded inward to clear the foot shells.
// Used only for picking up a slumped robot, never to drive a live policy.
pub fn brace_pose() -> [f64; 15] {
    [
        0., 0., -26., 68., 6., -4., 18., 0., 0., 0., 0., 0., 26., -68., -6.,
    ]
    .map(f64::to_radians)
}

// With the toes folded back, straight interpolation sweeps the foot shell
// through the hip yoke. Open the ankle before closing the knee. Keep both
// endpoints and the existing pickup duration, including for a sagging neck.
pub fn pickup(from: [f64; 15], to: [f64; 15], t: f64) -> [f64; 15] {
    let mut q = std::array::from_fn(|j| from[j] + (to[j] - from[j]) * t);
    for (knee, sign) in [(3, 1.), (13, -1.)] {
        let ankle = knee + 1;
        if sign * from[ankle] < 0. && sign * (to[knee] - from[knee]) > 0. {
            q[knee] = from[knee] + (to[knee] - from[knee]) * t * t;
            q[ankle] = from[ankle] + (to[ankle] - from[ankle]) * t * (2. - t);
        }
    }
    q
}

// Lower the head while both legs still support the trunk. From the
// seated M6 contact sweep, with this build's rear converter and battery.
pub fn park_pose() -> [f64; 15] {
    [
        0., 7., -22., 66., 7., -54., 40., 0., 0., 0., 0., -7., 22., -66., -7.,
    ]
    .map(f64::to_radians)
}

pub fn head_low(
    positions: [f64; 15],
    gravity: [f64; 3],
    gyro: [f64; 3],
    velocities: [f64; 15],
) -> bool {
    // Low releases measured on this unit: -1.3° trunk / -59.7° neck
    // and +9° / -58°. Include half a degree for the resting IMU variation.
    // A folded neck on a rear-leaning trunk can still be high.
    let q = positions.map(f64::to_degrees);
    let pitch = gravity[0].clamp(-1., 1.).asin().to_degrees();
    pitch - q[5] >= 57.5
        && (14. ..=60.).contains(&q[6])
        && gravity[2] < -0.60
        && q[3] - q[13] > 110.
        && gyro.iter().map(|w| w * w).sum::<f64>() < 0.15 * 0.15
        && velocities[5..9].iter().all(|v| v.abs() < 0.15)
}

pub fn constrain(target: [f64; 15]) -> [f64; 15] {
    let mut q = target.map(f64::to_degrees);
    // The stand-up network splits the legs fore/aft to roll off a side.
    // Their toes no longer face one another in that configuration.
    let split = ((q[2] + q[12]).abs() - 55.).clamp(0., 35.) / 35.;
    // With both shins folded under the trunk, the soles are below the
    // hip pivots. The rising network tucks the thighs and turns the toes out.
    let tuck = ((q[3].min(-q[13]) - 30.) / 30.).clamp(0., 1.);
    // In a supine get-up one ankle swings past the other. Estimate
    // fore/aft ankle separation from the two sagittal links (mm).
    let ankle_x = |hip: f64, knee: f64| {
        42. * (-58. - hip).to_radians().sin() + 45. * (knee - hip - 2.).to_radians().sin()
    };
    let gap = (ankle_x(q[2], q[3]) - ankle_x(-q[12], -q[13])).abs();
    let straight = (1. - q[0].abs().max(q[10].abs()) / 12.).max(0.);
    let apart = ((gap - 53.) / 20.).clamp(0., 1.) * straight;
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
        let clearance = (yaw.max(0.) / 15.).min(1.) * split;
        let roll = roll
            .max(-13. - 9. * tuck.max(apart))
            .min(14. - 0.24 * (pitch - 20.) + 8. * clearance);
        let toes = 1.6 * (roll + 13.).max(0.) + split * 30. + apart * 8.;
        let shell = (0.65 * roll - 9.).max(0.17 * pitch - 7.).min(0.);
        let yaw = yaw.clamp(
            (shell - tuck * 4. * (-pitch / 20.).clamp(0., 1.)).max(-toes - tuck * 15.),
            toes.min(18. + 9. * split),
        );
        // Avoid folding the foot into the hip bracket.
        // CAD: at -30° hip pitch, 60° knee and 0° ankle clear the yoke;
        // 70° contacts the foot shell. More ankle pitch opens the gap.
        let knee = knee
            .min(64.5 + 0.66 * ankle)
            .min(70. + (pitch + 35.).min(0.) * 0.45)
            .min(70. - (pitch + 15.).max(0.) * 0.24 + (ankle - 7.).max(0.) * 0.3);
        q[i..i + 5].copy_from_slice(&[yaw, roll, pitch, knee, ankle].map(|v| mirror * v));
    }
    for (v, [lo, hi]) in q[5..10].iter_mut().zip(HEAD) {
        *v = v.clamp(lo, hi);
    }
    // The head shell approaches the case when the neck and head
    // both tip backwards. Pan stays in one absolute turn, never modulo.
    // The foot and lower bill enter the same space only at combined extremes.
    q[6] = q[6].min(90. - q[9]);
    // Side recovery brings the neck forward as the thighs lift. The
    // previous reach rule cut this to -16 degrees even with feet clear.
    let mut neck_min = q[6] - 105.;
    for (pitch, knee, ankle) in [(q[2], q[3], q[4]), (-q[12], -q[13], -q[14])] {
        // In a side get-up the lifted toe points away from the bill.
        let clear = (ankle - 35.).clamp(0., 25.) * 2.;
        let room = ((35. - q[6] - q[9]) * 3.).clamp(0., clear);
        neck_min = neck_min.max(knee - pitch - 142. - room);
    }
    q[5] = q[5].min(q[6] + 20.).max(neck_min);
    // PitchFork and HeadBase intersect for some combinations of yaw and roll.
    if q[7].abs() > 10. {
        q[8] = q[8].clamp(-3., 3.);
    }
    q.map(f64::to_radians)
}

// The two head regions are individually convex. Pass through their overlap
// before switching so the head cannot cut across the fork.
pub fn transition(target: [f64; 15], measured: [f64; 15], previous: [f64; 15]) -> [f64; 15] {
    // ID 24 is passive, so use its measured opening for beak clearance.
    let mut input = target;
    input[9] = measured[9].max(0.);
    input[6] = input[6].min(90_f64.to_radians() - measured[9].max(0.));
    let mut q = constrain(input);
    let beyond =
        |j: usize, limit: f64| measured[j].abs().max(previous[j].abs()).to_degrees() > limit;
    if q[7].abs().to_degrees() > 10. && beyond(8, 3.1) {
        q[7] = previous[7].clamp(-10_f64.to_radians(), 10_f64.to_radians());
        q[8] = 0.;
    } else if q[8].abs().to_degrees() > 3. && beyond(7, 10.1) {
        q[8] = 0.;
    }
    q
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn park_and_pickup() {
        let mut from = brace_pose();
        from[3] = 50_f64.to_radians();
        from[4] = (-37_f64).to_radians();
        let to = brace_pose();
        assert_eq!(pickup(from, to, 0.), from);
        assert!(
            pickup(from, to, 1.)
                .iter()
                .zip(to)
                .all(|(a, b)| (a - b).abs() < 1e-12)
        );
        let mid = pickup(from, to, 0.5);
        assert!(mid[4] > (from[4] + to[4]) * 0.5);
        assert!(mid[3] < (from[3] + to[3]) * 0.5);
        let park = park_pose();
        for (a, b) in constrain(park).iter().zip(park) {
            assert!((a - b).abs() < 1e-9);
        }
    }

    #[test]
    fn support_uses_world_pitch_and_motion() {
        let mut q = brace_pose();
        let level = [0., 0., -1.];
        let still = [0.; 15];
        assert!(!head_low(q, level, [0.; 3], still));
        q[5] = (-59.7_f64).to_radians();
        q[6] = 42.1_f64.to_radians();
        assert!(head_low(q, [-0.023, 0., -0.999], [0.; 3], still));
        let mut moving = still;
        moving[5] = 0.6;
        assert!(!head_low(q, level, [0.; 3], moving));
        q[5] = (-58.4_f64).to_radians();
        q[6] = 46.8_f64.to_radians();
        let up = [0.16, 0., -0.987];
        assert!(head_low(q, up, [0.; 3], still));
        assert!(!head_low(q, [-0.4, 0., -0.91], [0.; 3], still));
        assert!(!head_low(q, up, [0., 1., 0.], still));
        q[5] = (-21.7_f64).to_radians();
        q[6] = 15.5_f64.to_radians();
        assert!(head_low(q, [0.725, 0., -0.689], [0.; 3], still));
    }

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
        q[..5].copy_from_slice(&[18., -13., -65., 25., -12.]);
        for j in 0..5 {
            q[10 + j] = -q[j];
        }
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!(v[0].abs() < 1e-9 && v[3] <= 25.1);
        for j in 0..5 {
            assert_eq!(v[j], -v[10 + j]);
        }
    }

    #[test]
    fn rise_and_side_recovery() {
        let mut q = [0.; 15];
        q[..5].copy_from_slice(&[-15., -22., -24., 68., 24.]);
        q[10..].copy_from_slice(&[10., 22., 38., -60., -11.]);
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!(v[0] < -14. && v[1] < -21. && v[11] > 21.);
        q[..5].copy_from_slice(&[30., -8., -75., 31., 56.]);
        q[10..].copy_from_slice(&[-30., -22., -50., -12., -15.]);
        let v = constrain(q.map(f64::to_radians)).map(f64::to_degrees);
        assert!(v[0] > 26. && v[10] < -26. && v[11] < -13.);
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
        assert!((far[8].to_degrees() + 3.).abs() < 1e-9);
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
