"""独立核对 CAD 快照、SI 零件表、MuJoCo 编译结果和短时运行。"""

import csv
import json
from hashlib import file_digest
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from inertia import Mass, combine

HERE = Path(__file__).resolve().parent
MODEL = HERE.parent


def tensor(six):
    a, b, c, d, e, f = six
    return np.array([[a, d, e], [d, b, f], [e, f, c]])


def close(a, b):
    np.testing.assert_allclose(a, b, rtol=1e-8, atol=1e-12)


def verify():
    source = MODEL / "cad/DuckBuddy.FCStd"
    with source.open("rb") as f:
        digest = file_digest(f, "sha256").hexdigest()
    with ZipFile(source) as z:
        xml = ET.fromstring(z.read("Document.xml"))
    props = {
        o.get("name"): {
            p.get("name"): p[0].get("value") for p in o.findall("Properties/Property") if len(p)
        }
        for o in xml.findall("ObjectData/Object")
    }
    model = json.loads((HERE / "links.json").read_text(encoding="utf8"))
    with (HERE / "parts.csv").open(encoding="utf8") as f:
        rows = list(csv.DictReader(f))
    assert model["source_fcstd_sha256"] == digest, "links.json 与 FreeCAD 源文件不匹配"
    assert {row["source_fcstd_sha256"] for row in rows} == {digest}, "parts.csv 与 FreeCAD 源文件不匹配"
    mjcf = MODEL / "mjcf"
    for name in ("robot.xml", "scene.xml"):
        note = f"<!-- source_fcstd_sha256={digest} -->"
        assert note in (mjcf / name).read_text(encoding="utf8"), f"{name} 与 FreeCAD 源文件不匹配"
    used = {e.attrib["file"] for e in ET.parse(mjcf / "robot.xml").findall("asset/mesh")}
    files = {
        p.name for p in (mjcf / "assets").iterdir() if p.is_file() and p.suffix.lower() in {".stl", ".obj"}
    }
    assert used == files, f"网格缺失或过期: {used ^ files}"
    print(f"FreeCAD SHA-256 {digest}，已核对四份导出和 {len(used)} 个网格引用")

    def cad(n, k):
        return float(props[n][k])

    links = model["links"]
    pieces = {}
    for row in rows:

        def get(keys):
            return np.array([float(row[k]) for k in keys])

        obj = Mass(
            float(row["mass_kg"]),
            get(["com_" + a + "_m" for a in "xyz"]),
            tensor(get(["I" + a + "_kg_m2" for a in ("xx", "yy", "zz", "xy", "xz", "yz")])),
        )
        obj.check(row["part"])
        transform = np.eye(4)
        transform[:3, 3] = get(["p" + a + "_m" for a in "xyz"])
        transform[:3, :3] = Rotation.from_quat(get(["q" + a for a in "xyzw"])).as_matrix()
        pieces[row["part"]] = obj.in_frame(transform)
    assert len(rows) == len(pieces)
    assert sorted(k for link in links.values() for k in link["parts"]) == sorted(pieces)
    robot = mj.MjModel.from_xml_path(str(MODEL / "mjcf/robot.xml"))
    free = mj.MjData(robot)
    m = mj.MjModel.from_xml_path(str(MODEL / "mjcf/scene.xml"))
    assert (robot.nbody, robot.njnt, robot.nu) == (17, 16, 15) == (m.nbody, m.njnt, m.nu)
    assert all(m.jnt_type[1:] == mj.mjtJoint.mjJNT_HINGE) and m.jnt_type[0] == mj.mjtJoint.mjJNT_FREE
    d = mj.MjData(m)
    mj.mj_forward(m, d)
    assert d.ncon == 0
    combined = []
    residual = []
    for name, item in links.items():
        i = m.body(name).id
        n = item["cad"]
        j = item["joint"]
        data = combine(pieces[k] for k in item["parts"])
        data.check(name)
        close(data.m, cad(n, "DynMass_g") / 1000)
        close(data.c, [cad(n, "DynCoM" + a + "_mm") / 1000 for a in "XYZ"])
        close(
            data.six(), [cad(n, "DynI" + a + "_gmm2") * 1e-9 for a in ("xx", "yy", "zz", "xy", "xz", "yz")]
        )
        close(data.m, item["mass_kg"])
        close(data.c, item["com_m"])
        close(data.I, tensor(item["inertia_kg_m2"]))
        close(m.body_mass[i], data.m)
        close(m.body_ipos[i], data.c)
        r = d.ximat[i].reshape(3, 3)
        I = r @ np.diag(m.body_inertia[i]) @ r.T
        world = d.xmat[i].reshape(3, 3)
        close(world @ data.I @ world.T, I)
        residual.append(abs(world @ data.I @ world.T - I).max())
        combined.append(Mass(m.body_mass[i], d.xipos[i].copy(), I))
        if j["type"] == "hinge":
            h = m.joint(name).id
            close(d.xanchor[h], j["anchor_ref_m"])
            close(d.xaxis[h], j["axis_ref"])
            close(m.jnt_range[h], j["range_rad"])
            for suffix, owner in [
                ("", j["case_link"]),
                ("Flange", j["drive_link"]),
                ("Idler", j["idler_link"]),
            ]:
                if owner:
                    assert m.geom(j["servo"] + suffix).bodyid[0] == m.body(owner).id
    total = combine(combined)
    whole = model["whole"]
    close(total.m, sum(p.m for p in pieces.values()))
    close(total.m, whole["mass_kg"])
    close(total.m, sum(model["mass_budget_kg"].values()))
    close(total.c, d.subtree_com[0])
    datum = model["datum"]
    R = Rotation.from_quat(np.roll(datum["quat_wxyz"], -1)).as_matrix()
    close(total.c, datum["pos_m"] + R @ whole["com_m"])
    close(total.I, R @ tensor(whole["inertia_kg_m2"]) @ R.T)
    close(
        total.six(),
        [cad("DuckBuddyHD", "DynI" + a + "_gmm2") * 1e-9 for a in ("xx", "yy", "zz", "xy", "xz", "yz")],
    )
    close(total.c - datum["pos_m"], [cad("DuckBuddyHD", "DynCoM" + a + "_mm") / 1000 for a in "XYZ"])
    # 对称腿的轴线间距，排除沿旋转轴的安装偏移。
    reflect = np.diag([1, -1, 1])
    for key in ["yaw", "roll", "pitch", "knee", "ankle"]:
        l, r = [m.body(s + "_" + key).id for s in ("left", "right")]
        close(d.xpos[l], reflect @ d.xpos[r])
        close(m.body_mass[l], m.body_mass[r])
        assert np.linalg.norm(d.xipos[l] - reflect @ d.xipos[r]) < 0.0002
        a, b = [d.xaxis[m.joint(s + "_" + key).id] for s in ("left", "right")]
        close(abs(a @ reflect @ b), 1)
    for side in ("left", "right"):
        hip, knee, ankle = [m.joint(side + "_" + j).id for j in ("pitch", "knee", "ankle")]
        for u, v, dim in [(hip, knee, "ThighPitch"), (knee, ankle, "ShinPitch")]:
            dist = np.linalg.norm(np.cross(d.xanchor[v] - d.xanchor[u], d.xaxis[u]))
            assert abs(dist * 1000 - cad("DuckBuddyHD", dim)) < 0.01
    close(
        np.linalg.norm(d.xpos[m.body("left_yaw").id] - d.xpos[m.body("right_yaw").id]),
        cad("DuckBuddyHD", "HipSpacing") / 1000,
    )
    # 单轴正转及整条运动链。检查动侧和固定侧，包含反装在子刚体上的舵机。
    ref = d.xmat.copy()
    beak_z = d.geom("LowerBeakPad").xpos[2]
    fixed = d.geom("UpperBeakPad").xpos.copy()
    for name, item in links.items():
        if not item["parent"]:
            continue
        # 无地面时单独检查两个限位和小幅正指令，排除落地反力。
        for stop in robot.joint(name).range:
            mj.mj_resetData(robot, free)
            free.qpos[robot.joint(name).qposadr[0]] = stop
            mj.mj_forward(robot, free)
            assert free.ncon == 0, (name, stop)
        mj.mj_resetData(robot, free)
        free.ctrl[robot.actuator(name).id] = 0.05
        mj.mj_step(robot, free, nstep=15)
        assert free.qpos[robot.joint(name).qposadr[0]] > 0 and not free.warning.number.any(), name
        joint = m.joint(name)
        axis = d.xaxis[joint.id].copy()
        angle = 0.08
        d.qpos[joint.qposadr[0]] = angle
        mj.mj_forward(m, d)
        for key in links:
            p = key
            while p and p != name:
                p = links[p]["parent"]
            i = m.body(key).id
            change = d.xmat[i].reshape(3, 3) @ ref[i].reshape(3, 3).T
            close(change, Rotation.from_rotvec(axis * (angle if p else 0)).as_matrix())
        if name == "beak":
            assert d.geom("LowerBeakPad").xpos[2] < beak_z
            close(d.geom("UpperBeakPad").xpos, fixed)
        mj.mj_resetData(m, d)
        mj.mj_forward(m, d)
    print(f"总质量 {total.m:.9f} kg，世界质心 {total.c} m，最大惯量误差 {max(residual):.3g} kg m²")
    forces = []
    worst = 0
    for i in range(round(3 / m.opt.timestep)):
        mj.mj_step(m, d)
        if d.ncon:
            worst = min(worst, min(c.dist for c in d.contact))
        if d.time >= 2:
            forces.append([d.sensor(s + "_sole_touch").data[0] for s in ["left", "right"]])
    assert not d.warning.number.any() and np.isfinite(d.sensordata).all() and np.isfinite(d.qpos).all()
    assert d.time > 2.99 and worst > -0.003 and d.qpos[2] > 0.09
    loads = np.mean(forces, 0)
    assert min(loads) > 0 and abs(loads.sum() - total.m * 9.81) < 0.1
    print("3 s 零目标，末秒左右脚平均法向力", loads, "N，最大接触深度", -worst, "m")


if __name__ == "__main__":
    verify()
