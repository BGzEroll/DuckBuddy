use super::*;

fn mapping() -> Map {
    toml::from_str(include_str!("mapping.toml")).unwrap()
}
fn gateway() -> GatewayIo {
    GatewayIo::new(mapping().config().unwrap(), None)
}

#[test]
fn no_writer_or_stale_cache() {
    let mut io = gateway();
    assert!(io.write(&JointTargets::new(DEFAULT_POSITION)).is_err());
    assert!(io.set_limp([true; N]).is_err());
    assert!(io.set_gain(200).is_err());
    for on in [true, false] {
        assert!(io.set_torque(on).is_err())
    }
    assert!(io.slow_sensors().is_err());
    for i in 1..=25 {
        io.accept(synthetic(i, &io.config)).unwrap();
        io.read().unwrap();
        assert_eq!(io.imu_ready(), i >= 25);
        assert!(io.read().is_err());
    }
    assert_eq!(io.slow_sensors().unwrap().volts, 7.5);
    assert!(io.accept(synthetic(25, &io.config)).is_err());
    assert!(!io.imu_ready());
    assert_eq!(io.imu_stale().run, 1);
}

#[test]
fn map_errors_and_round_trip() {
    let mut m = mapping();
    m.id[1] = m.id[0];
    assert!(m.config().is_err());
    let mut m = mapping();
    m.joint.swap(0, 1);
    assert!(m.config().is_err());
    let mut m = mapping();
    m.sign[4] = 0;
    assert!(m.config().is_err());
    let io = gateway();
    for k in 0..4096 {
        let q = from_fn(|j| counts_to_rad(k, io.config.signs[j], io.config.offsets[j]));
        assert_eq!(io.counts(q).unwrap(), [k; N]);
    }
    assert_eq!(io.config.goal_block(2048), [0, 8, 208, 7, 250, 0]);
    assert_eq!(kp_for_gain(50, 10), 3);
    assert_eq!(kp_for_gain(200, 8), 8);
    assert_eq!(DRIVEN, 0x7dff);
}
#[test]
fn hd1910_current_scale() {
    let mut io = gateway();
    assert_eq!(io.config.current_ma_per_count, 0.65);
    assert_eq!(io.config.current_limit_ma, 1300.0);
    let block = io.config.goal_block(2048);
    assert_eq!(u16::from_le_bytes([block[2], block[3]]), 2000);
    let mut sample = synthetic(1, &io.config);
    sample.current[..4].copy_from_slice(&[200, -200, 2000, -2000]);
    io.accept(sample).unwrap();
    let s = io.read().unwrap();
    assert_eq!(&s.currents_ma[..4], &[130.0, 130.0, 1300.0, 1300.0]);
}

#[test]
fn reject_missing_expired_and_broken() {
    for i in 0..11 {
        let mut io = gateway();
        let a = synthetic(1, &io.config);
        let mut b = synthetic(2, &io.config);
        io.accept(a).unwrap();
        io.read().unwrap();
        match i {
            0 => b.updated = 0x7ffe,
            1 => b.imu_seq[0] = a.imu_seq[0],
            2 => b.ticks[1] = a.ticks[1],
            3 => b.seq += 1,
            4 => b.published[0] = 0,
            5 => b.slow[5] = b.granted.wrapping_sub(200_000),
            6 => b.pos[0] = 4096,
            7 => b.gyro[0] = f32::NAN,
            8 => b.q = [0.; 4],
            9 => b.written = 2,
            _ => b.dt[1] = 0.,
        }
        assert!(io.accept(b).and_then(|_| io.read()).is_err(), "fault {i}");
    }
}
#[test]
fn wrap_and_velocity_delay() {
    let mut io = gateway();
    let mut a = synthetic(1, &io.config);
    a.granted = u32::MAX - 5000;
    a.fast = [a.granted + 3000; N];
    a.slow = a.fast;
    a.published = [a.granted + 2600; 2];
    a.imu_seq = [u32::MAX; 2];
    a.seq = u32::MAX;
    let mut b = synthetic(2, &io.config);
    b.seq = 0;
    b.imu_seq = [0, 1];
    io.accept(a).unwrap();
    let v = io.read().unwrap().velocities;
    io.accept(b).unwrap();
    assert_eq!(io.read().unwrap().velocities, v);
    let mut c = synthetic(12, &io.config);
    c.seq = 1;
    c.speed = [9; N];
    io.accept(c).unwrap();
    assert_eq!(
        io.read().unwrap().velocities[0],
        -9. * RAD_PER_SEC_PER_COUNT
    );
}
#[test]
fn sflp_against_original_block() {
    use duck_control::imu::SflpDecoder;
    let mount = gateway().config.imu_mount;
    for median in [true, false] {
        let mut a = SflpDecoder::new(mount).with_median(median);
        let mut b = SflpDecoder::new(mount).with_median(median);
        for j in 0..36 {
            let mut raw = [0u8; 12];
            raw[0] = 2;
            raw[6 + (j % 3) * 2 + 1] = 0x38; // binary16 0.5
            let mut q = [0.; 4];
            q[0] = 0.75f32.sqrt();
            q[1 + j % 3] = 0.5;
            let r = a.decode(&raw);
            let s = b
                .gateway(q, [0.035f32.to_radians(), 0., 0.], [0.; 3], [0.; 3])
                .unwrap();
            assert_eq!(a.ready(), b.ready());
            for k in 0..3 {
                assert!((r.gravity[k] - s.gravity[k]).abs() < 1e-6);
                assert!((r.gyro[k] - s.gyro[k]).abs() < 1e-9);
            }
        }
    }
}
#[test]
fn refuse_nonfinite_and_limit() {
    let mut gate = Safety::new(FakeIo::new(), SafetyConfig::default());
    for bad in [f64::NAN, f64::INFINITY] {
        assert!(gateway().counts([bad; N]).is_err());
        assert!(
            gate.apply([bad; N], DEFAULT_POSITION, 200)
                .unwrap()
                .limited_by(Limit::NotFinite)
        );
        assert_eq!(gate.virtual_output().unwrap().positions, DEFAULT_POSITION);
    }
    assert!(
        gate.apply([12.; N], DEFAULT_POSITION, 200)
            .unwrap()
            .limited_by(Limit::Range)
    );
}

#[test]
fn same_as_upstream() -> Result<()> {
    let run = |input: Vec<Sample>| -> Result<()> {
        let (policy, p) = bundle()?;
        let mut traced = controller!(control, policy, p);
        let mut original = controller!(original, bundle()?.0, p);

        let mut independent = bundle()?.0;
        let mut io = gateway();
        let mut last = [0.; 14];
        let mut n = 0;
        for s in input {
            io.accept(s)?;
            if s.ticket != 0 && s.tick % 2 == 1 {
                continue;
            }
            let sensors = io.read()?;
            if !io.imu_ready() {
                continue;
            }
            let (mut cmd, pose) = command("sweep", n);
            if pose {
                cmd.twist = [0.; 3];
            }
            let step = traced.step(&sensors, &cmd, pose, 0.02, 1.)?;
            let orig = original.step(&sensors, &cmd, pose, 0.02, 1.)?;
            assert_eq!(
                (step.label, step.targets, step.gain),
                (orig.label, orig.targets, orig.gain)
            );
            let obs = Observation::build(
                &sensors.imu,
                &sensors.positions,
                &sensors.velocities,
                &DEFAULT_POSITION,
                &last,
                &cmd,
            );
            assert_eq!(step.obs.as_slice(), obs.as_slice());
            last = independent.infer(
                &obs,
                if orig.label == "stand" {
                    Net::Stand
                } else {
                    Net::Walk
                },
            )?;
            assert_eq!(step.raw, last);
            n += 1;
        }
        assert!(n > 0);
        Ok(())
    };
    let cfg = mapping().config()?;
    run((1..=824).map(|i| synthetic(i, &cfg)).collect())?;
    for path in std::env::split_paths(
        &std::env::var_os("POLICY_SAMPLES").ok_or("set POLICY_SAMPLES to unpacked evidence")?,
    ) {
        run(BufReader::new(File::open(path)?)
            .lines()
            .map(|l| serde_json::from_str(&l.unwrap()).unwrap())
            .collect())?;
    }
    Ok(())
}

#[test]
fn startup_gates() {
    assert!(ramp_refusal(&DEFAULT_POSITION).is_none());
    let mut angled = DEFAULT_POSITION;
    angled[9] += 101f64.to_radians();
    assert!(ramp_refusal(&angled).is_some());
    assert!(judge_pack(7.4, &[2], 8.4).problem.is_none());
    assert!(judge_pack(11.1, &[2], 8.4).problem.is_some());
}
#[test]
fn invalid_model_and_action() -> Result<()> {
    let (p, tuning) = bundle()?;
    let mut ctrl = controller!(control, p, tuning);
    let mut s = ctrl.step(&Sensors::default(), &Command::default(), false, 0.02, 1.)?;
    s.raw[0] = f32::NAN;
    assert!(finite(&s).is_err());
    s.raw[0] = f32::INFINITY;
    assert!(finite(&s).is_err());
    let paths = PolicyPaths {
        walk: "Cargo.toml".into(),
        stand: None,
        sitstand: None,
        lie: None,
        kick_left: None,
        kick_right: None,
        roulade: None,
        ground_pick: None,
    };
    assert!(Policy::load(&paths, DEFAULT_STANDING_THRESHOLD).is_err());
    Ok(())
}

#[test]
fn discard_late_completed_sample_without_losing_sequence() {
    let mut io = gateway();
    let a = synthetic(1, &io.config);
    io.accept(a).unwrap();
    io.read().unwrap();
    let mut b = synthetic(2, &io.config);
    b.finish_ns = b.start_ns + 20_001_000;
    assert!(
        io.accept(b)
            .unwrap_err()
            .to_string()
            .contains("late completed")
    );
    assert!(io.read().is_err());
    assert!(io.slow_sensors().is_err());
    let c = synthetic(3, &io.config);
    io.accept(c).unwrap();
    io.read().unwrap();
}

#[test]
fn direct_snapshot_uses_separate_clock_domains() {
    let mut io = gateway();
    for i in 1..=4 {
        let mut s = synthetic(i, &io.config);
        s.direct = true;
        s.granted = (i * 20000).wrapping_sub(41000);
        s.published = [s.granted.wrapping_sub(900), s.granted.wrapping_sub(1200)];
        io.accept(s).unwrap();
    }
    let mut bad = synthetic(5, &io.config);
    bad.direct = true;
    bad.granted = 59000;
    bad.published = [58000, 52000];
    assert!(io.accept(bad).is_err());
}

#[test]
fn direct_gyro_bias_before_mount_and_fault_status() {
    let mut io = gateway();
    let mut s = synthetic(1, &io.config);
    s.direct = true;
    s.bias = [0.01, -0.02, 0.015];
    s.granted += 4_000;
    io.accept(s).unwrap();
    let imu = io.read().unwrap().imu;
    for (v, expected) in imu.gyro.into_iter().zip([0., 0., -0.015]) {
        assert!((v - expected).abs() < 1e-6);
    }
    let mut next = synthetic(2, &io.config);
    next.direct = true;
    next.granted += 4_000;
    next.accel = [0.6, 0.8, -3.5];
    next.bias = [0.0, -0.01, 0.02];
    io.accept(next).unwrap();
    let updated = io.read().unwrap().imu;
    assert_eq!(updated.quat, imu.quat);
    assert_eq!(updated.gravity, imu.gravity);
    for (v, expected) in updated.gyro.into_iter().zip([-0.01, 0.01, -0.01]) {
        assert!((v - expected).abs() < 1e-6);
    }
    let mut bad = synthetic(3, &io.config);
    bad.status[14] = 8;
    assert!(io.accept(bad).is_err());
}

#[test]
fn live_requires_hardware_and_reachable_home() {
    let mut io = gateway();
    let mut limits = duck_control::model::JOINT_LIMITS.map(|(l, h)| [l, h]);
    assert!(
        io.live(limits, false)
            .unwrap_err()
            .to_string()
            .contains("physical board")
    );
    limits[2] = [0., 0.3];
    assert!(
        io.live(limits, false)
            .unwrap_err()
            .to_string()
            .contains("Home")
    );
    io.config.offsets[0] = 2000;
    assert!(
        io.live(limits, false)
            .unwrap_err()
            .to_string()
            .contains("encoder")
    );
}

#[test]
fn six_face_compensation_is_opt_in_and_precedes_the_mount() {
    let mut io = gateway();
    assert!(io.tilt.is_none());
    io.tilt = Some(Default::default());
    let mut s = synthetic(1, &io.config);
    s.direct = true;
    s.granted += 4000;
    s.bias = s.gyro;
    s.accel = [0.505693, 1.020614, -3.498127];
    s.q = [0.11979719, 0.3930664, -0.9067383, -0.09472656];
    io.accept(s).unwrap();
    let imu = io.read().unwrap().imu;
    assert_eq!(imu.gyro, [0.; 3]);
    assert!(imu.gravity[2] < -0.999);
    assert!((imu.gravity[0] + 0.0275).abs() < 0.001);
    assert!((imu.gravity[1] + 0.0112).abs() < 0.001);
    let mut tilt = tilt::Tilt::default();
    assert!(tilt.correct(1, s.accel, [0.; 3], [0.; 4]).is_none());
    let q = tilt.correct(u32::MAX - 9999, s.accel, [0.; 3], s.q).unwrap();
    let next = tilt.correct(10000, [20.; 3], [0.; 3], s.q).unwrap();
    assert!(q.iter().zip(next).all(|(a, b)| (a - b).abs() < 1e-5));
}

#[test]
fn reversing_knee_waits_for_measurement() {
    let mut stance = Stance::default();
    let mut measured = DEFAULT_POSITION;
    let mut goal = DEFAULT_POSITION;
    measured[3] = counts_to_rad(1929, -1, 0);
    for _ in 0..10 {
        goal[3] = counts_to_rad(2251, -1, 0);
        stance.limit(&mut goal, &measured, true);
    }
    assert_eq!(rad_to_counts(goal[3], -1, 0), 2129);
    measured[3] = counts_to_rad(2010, -1, 0);
    goal[3] = counts_to_rad(2251, -1, 0);
    stance.limit(&mut goal, &measured, true);
    assert_eq!(rad_to_counts(goal[3], -1, 0), 2164);
}
