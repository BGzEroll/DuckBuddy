// Driven by tests/simulator.py through the real C ABI, UART and codec.
use duck_control::{
    JointTargets, RobotIo,
    feetech::{FeetechConfig, gateway::GatewayIo},
    imu::mount_from_axes,
};

fn main() {
    let mut io = GatewayIo::open(FeetechConfig {
        ids: std::array::from_fn(|i| i as u8 + 1),
        signs: [-1; 15],
        offsets: [10; 15],
        imu: true,
        current_limit_ma: 1300.,
        current_ma_per_count: 0.65,
        limp: [false; 15],
        imu_mount: mount_from_axes("y,x,-z").unwrap(),
        imu_median: false,
        position_kp: [8; 15],
        position_kd: 0,
        hd1910_kissqy_profile: true,
        hd1910_kissqy_use_local_goal: true,
    })
    .unwrap();
    io.check_registers().unwrap();
    let target = JointTargets::new([0.; 15]);
    io.write(&target).unwrap();
    let first = io.read().unwrap();
    assert!((first.positions[0] - 10. * std::f64::consts::TAU / 4096.).abs() < 1e-9);
    assert!((first.velocities[0] - 0.732 * std::f64::consts::TAU / 60.).abs() < 1e-6);
    assert!((first.currents_ma[0] - 6.5).abs() < 1e-6);
    let slow = io.slow_sensors().unwrap();
    assert_eq!(slow.temps_c, [32.; 15]);
    assert!((slow.volts - 7.4).abs() < 1e-5);
    assert_eq!(io.read().unwrap().velocities, first.velocities);
    for _ in 2..25 {
        io.read().unwrap();
    }
    assert!(io.imu_ready());
    io.set_gain(100).unwrap();
    io.set_torque(true).unwrap();
    let mut mask = [false; 15];
    mask[9] = true;
    io.set_limp(mask).unwrap();
    io.write(&target).unwrap();
    assert!(io.write(&target).is_err());
    assert!(io.read().is_err()); // frozen sequence
    assert_eq!(io.imu_stale().run, 1);
    assert!(io.slow_sensors().is_err());
    assert!(!io.imu_ready());
    assert!(io.write(&target).is_err());
    io.read().unwrap();
    io.set_limp([false; 15]).unwrap();
    io.write(&target).unwrap();
    io.set_torque(false).unwrap();
    io.read().unwrap();
    io.write(&target).unwrap();
}
