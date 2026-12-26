"""Offline geometry screen of the actual r16 target limiter on DuckBuddy's CAD."""

import csv
import itertools
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path

import fcl
import mujoco as mj
import numpy as np

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "build/bring/src/tools/joint_align"))
import server as align

mapping = tomllib.loads((root / "compat/policy/mapping.toml").read_text())
home = np.array(align.HOME)
model = mj.MjModel.from_xml_path(str(root / "model/mjcf/robot.xml"))
data = mj.MjData(model)
joints = [model.joint(name) for name in mapping["cad"]]
indices = [j.qposadr[0] for j in joints]


def cad_signs():
    # Match axes in the same pose. Servo signs describe a different transform.
    spec = mj.MjSpec.from_file(align.MODEL)
    spec.meshdir = align.MESHDIR
    ref = spec.compile()
    state = mj.MjData(ref)
    state.qpos[:3] = data.qpos[:3]
    for i, name in enumerate(align.JOINT_NAMES):
        if name != "mouth":
            state.joint(name).qpos[0] = home[i]
    mj.mj_forward(ref, state)
    mj.mj_forward(model, data)
    signs = np.ones(15)
    for i, name in enumerate(align.JOINT_NAMES):
        if name == "mouth":
            continue
        a, b = ref.joint(name).id, joints[i].id
        axis = data.xaxis[b]
        dot = state.xaxis[a] @ axis
        assert (
            abs(dot) > 0.99999
            and np.linalg.norm(np.cross(axis, state.xanchor[a] - data.xanchor[b]))
            < 0.0015
        )
        signs[i] = np.sign(dot)
    return signs


def constrain(request):
    # Compile the same function used by the controller. No duplicate clipping rules.
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp) / "travel"
        src = (
            '''include!("'''
            + str(root / "compat/policy/travel.rs")
            + """");
fn main() {
    for line in std::io::stdin().lines() {
        let q:Vec<f64>=line.unwrap().split_whitespace().map(|s|s.parse().unwrap()).collect();
        for v in constrain(q.try_into().unwrap()) {print!("{v} ");}
        println!();
    }
}"""
        )
        subprocess.run(
            ["rustc", "-O", "--edition=2024", "-", "-o", exe],
            input=src,
            text=True,
            check=True,
        )
        rows = "".join(" ".join(map(str, q)) + "\n" for q in request)
        result = subprocess.run(
            [exe], input=rows, text=True, capture_output=True, check=True
        )
        return np.fromstring(result.stdout, sep=" ").reshape(request.shape)


def poses():
    with (root / "docs/measurements/direct/joints.csv").open() as f:
        records = list(csv.DictReader(f))
    limits = []
    for i, r in enumerate(records):
        assert r["joint"] == mapping["joint"][i] == align.JOINT_NAMES[i]
        assert int(r["id"]) == mapping["id"][i] and int(r["sign"]) == mapping["sign"][
            i
        ] == np.sign(int(r["delta"]))
        zero = int(r["zero"])
        assert zero == 2048 + mapping["offset"][i]
        limits.append(
            [
                (int(r[k]) - zero) * int(r["sign"]) * np.pi / 2048
                for k in ("negative", "positive")
            ]
        )
    lo, hi = np.array(limits).T
    rng = np.random.default_rng(20261226)
    random = rng.uniform(lo, hi, (8000, 15))
    random[:3000] = np.where(rng.integers(2, size=(3000, 15)), lo, hi)
    random[3000:5000, 10:] = -random[3000:5000, :5]
    q = constrain(np.vstack((np.zeros(15), home, random)))
    assert np.allclose(q[0], 0) and np.allclose(q[1], home)
    # Quantize before screening as in the single-turn position servo.
    q = np.round(q * (2048 / np.pi)) * (np.pi / 2048)
    assert ((q >= lo) & (q <= hi)).all()
    assert (np.ptp(q, axis=0) < 2 * np.pi).all()
    return q


def pose(q):
    data.qpos[indices] = (q - home) * signs
    mj.mj_fwdPosition(model, data)


def screen(qs):
    pose(home)
    geoms = np.flatnonzero(model.geom_group == 3)
    pairs = []
    for i, j in itertools.combinations(geoms, 2):
        a, b = model.geom_bodyid[[i, j]]
        if a == b or model.body_parentid[b] == a or model.body_parentid[a] == b:
            continue
        # Some convex proxies intersect even at Home. The jaw is concave:
        # check its fit around the neck and pitch fork using triangles below.
        if {model.geom(i).name, model.geom(j).name} == {
            "contact_neck",
            "contact_lower_bill",
        }:
            continue
        if mj.mj_geomDistance(model, data, i, j, 0.01, None) > 0:
            pairs.append((i, j))
    a, b = np.array(pairs).T
    reach = model.geom_rbound[a] + model.geom_rbound[b] + 0.005
    minimum = (0.005, None)
    for q in qs:
        pose(q)
        delta = data.geom_xpos[a] - data.geom_xpos[b]
        for k in np.flatnonzero(np.einsum("ij,ij->i", delta, delta) < reach**2):
            i, j = pairs[k]
            gap = mj.mj_geomDistance(model, data, i, j, 0.005, None)
            if gap < minimum[0]:
                minimum = (gap, (model.geom(i).name, model.geom(j).name))
    print(
        len(qs),
        "poses,",
        len(pairs),
        "proxy pairs, minimum mm",
        minimum[0] * 1000,
        minimum[1],
    )
    assert minimum[0] > 0


def triangles(i):
    mesh = model.mesh(model.geom_dataid[i])
    v, f = int(mesh.vertadr[0]), int(mesh.faceadr[0])
    nv, nf = int(mesh.vertnum[0]), int(mesh.facenum[0])
    bvh = fcl.BVHModel()
    bvh.beginModel(nf, nv)
    bvh.addSubModel(
        model.mesh_vert[v : v + nv].astype(float), model.mesh_face[f : f + nf]
    )
    bvh.endModel()
    return fcl.CollisionObject(bvh)


def mesh_check(fixed, moving, angles):
    objects = {n: triangles(model.geom(n).id) for n in fixed + moving}
    minimum = (float("inf"),)
    for pitch, yaw, roll, opening in angles:
        q = home.copy()
        q[6:10] = np.radians([pitch, yaw, roll, opening])
        pose(q)
        for name, obj in objects.items():
            i = model.geom(name).id
            obj.setTransform(
                fcl.Transform(data.geom_xmat[i].reshape(3, 3), data.geom_xpos[i])
            )
        for a, b in itertools.product(fixed, moving):
            gap = fcl.distance(
                objects[a], objects[b], fcl.DistanceRequest(), fcl.DistanceResult()
            )
            minimum = min(minimum, (gap * 1000, a, b, pitch, yaw, roll, opening))
    print("mesh min mm, parts, pitch/yaw/roll/open", minimum)
    return minimum[0]


if __name__ == "__main__":
    signs = cad_signs()
    screen(poses())
    # Check the collision seen before limiting and the whole passage across yaw.
    fork, base = ["PitchFork"], ["HeadBase"]
    assert mesh_check(fork, base, [(20, -45, -9, 0)]) <= 0
    sweep = itertools.product([20], range(-145, 146), [-9, 0, 13], [0])
    targets = np.tile(np.degrees(home), (291 * 3, 1))
    targets[:, 6:10] = list(sweep)
    clipped = constrain(np.radians(targets))
    angles = np.round(clipped[:, 6:10] * (2048 / np.pi)) * (360 / 4096)
    assert mesh_check(fork, base, angles) > 0
    fixed = [
        "RightNeckPlate",
        "LeftNeckPlate",
        "NeckPitchServo",
        "HeadPitchServo",
        "PitchFork",
        "HeadYawServo",
        "Rotator",
    ]
    angles = itertools.product(
        [-24, 0, 20, 40, 55], range(-145, 146, 5), [-9, 0, 13], [21]
    )
    assert mesh_check(fixed, ["LowerBeak", "LowerBeakPad"], angles) > 0
