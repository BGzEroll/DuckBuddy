"""与 r16 simulate.py 共用实测映射、碰撞网格、背板与 M6。"""

from pathlib import Path
import numpy as np
import mujoco as mj
import simulate as s

kp = np.array([8, 8, 8, 10, 8, 10, 8, 5, 5, 8, 8, 8, 10, 8], dtype="f")
poses = Path(__file__).with_name("starts.csv")
starts = dict(zip(poses.read_text().splitlines()[0].split()[1:], np.loadtxt(poses, delimiter=",")))


def scene(shin=3.5, load=40, rear=None):
    def board(spec):
        # 外接板下缘接触的待验证近似。按实测后仰静置姿态定位，不额外施力。
        distance = rear * 0.001
        tilt = -np.radians(starts["held"][-2])
        height = (0.004 - 0.06855358 + np.sin(tilt) * distance) / np.cos(tilt)
        for side in [-1, 1]:
            spec.body("trunk_base").add_geom(
                name=f"support{side}",
                type=mj.mjtGeom.mjGEOM_SPHERE,
                pos=[-distance, side * 0.015, height],
                size=[0.004, 0, 0],
                mass=0,
                contype=4,
                conaffinity=1,
            )

    assert list(s.ids) == [0, 1, 2, 3, 4, 10, 11, 12, 13, 5, 6, 7, 8, 9]
    assert np.all(s.zero == 2048) and np.all(s.sign == -1)
    m, d = s.plant.load_scene(
        str(s.src / "hardware/rev-a/mjcf-hd1910/scene.xml"),
        True,
        0.002,
        edit=board if rear is not None else None,
        backlash=np.ones(14) * np.pi / 180,
    )
    s.rear_load(m, d, load * 0.001)
    m.geom_margin[[26, 76] if rear is None else [28, 78]] = shin * 0.001
    m.dof_armature[6::2] = 0.001781905
    m.dof_damping[6::2] = 0.0003101648
    # 训练 XML 无法放入本机自然垂颈及被动髋侧摆，仅扩展被动初态。
    for i, j in enumerate(s.sw.POLICY_JOINTS):
        joint = m.joint(j)
        assert joint.qposadr[0] == 7 + 2 * i
        if i in (1, 5, 10):
            joint.range[:] = np.radians([(-25 if i != 5 else -144), 25 if i != 5 else 60])
    mj.mj_setConst(m, d)
    return m, d


def seed(m, d, row):
    mj.mj_resetData(m, d)
    p, r = np.radians(row[-2:]) * 0.5
    d.qpos[3:7] = [
        np.cos(p) * np.cos(r),
        np.cos(p) * np.sin(r),
        np.sin(p) * np.cos(r),
        -np.sin(p) * np.sin(r),
    ]
    d.qpos[2] = 0.35
    d.qpos[7::2] = np.radians(row[14:28])
    mj.mj_forward(m, d)
    d.qpos[2] -= (
        min(
            mj.mj_geomDistance(m, d, 0, g, 1.0, None) - m.geom_margin[g]
            for g in range(1, m.ngeom)
            if m.geom_contype[g]
        )
        - 0.0001
    )
    return d.qpos.copy()
