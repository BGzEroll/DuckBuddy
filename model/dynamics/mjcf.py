"""生成 MJCF。外观保留 CAD 三角面，独立的碰撞代理和显式惯量参与仿真。"""

from hashlib import sha256
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import trimesh
from scipy.spatial.transform import Rotation


def numbers(seq):
    return " ".join(f"{x:.13g}" for x in seq)


def transform(T):
    q = Rotation.from_matrix(T[:3, :3]).as_quat()
    return dict(pos=numbers(T[:3, 3] / 1000), quat=numbers(q[[3, 0, 1, 2]]))


def xml_file(path, root, digest):
    root.insert(0, ET.Comment(f" source_fcstd_sha256={digest} "))
    ET.indent(root)
    path.write_text(ET.tostring(root, encoding="unicode") + "\n", encoding="utf8")


class Assets:
    def __init__(self, folder, xml):
        self.folder = folder
        self.xml = xml
        self.names = {}
        folder.mkdir(exist_ok=True)

    def add(self, name, mesh):
        # MuJoCo 按米读取 STL。相同的轴承、舵机本体等共用资源。
        metric = mesh.copy().apply_scale(0.001)
        if len(metric.faces) > 200000:  # MuJoCo 的 STL 解码上限，保留头壳全部三角形
            suffix = ".obj"
            text = trimesh.exchange.obj.export_obj(
                metric, digits=12, include_normals=False, include_color=False, header=None
            )
            raw = (text.rstrip() + "\n").encode()
        else:
            suffix = ".stl"
            raw = trimesh.exchange.stl.export_stl(metric)
        key = sha256(raw).digest()
        if key not in self.names:
            self.names[key] = name
            (self.folder / (name + suffix)).write_bytes(raw)
            ET.SubElement(self.xml, "mesh", name=name, file=name + suffix, inertia="shell")
        return self.names[key]


def proxy(vertices, sole):
    # 脚底使用完整支撑凸包，其余取球面各方向的极点，保留外廓。
    hull = trimesh.convex.convex_hull(vertices)
    if sole:
        return hull
    dirs = trimesh.creation.icosphere(subdivisions=1).vertices
    keep = np.unique(np.argmax(hull.vertices @ dirs.T, axis=0))
    return trimesh.convex.convex_hull(hull.vertices[keep])


def collision_sets(link):
    if link == "trunk":
        return [
            ("case", ["LeftCover", "RightCover", "BasePlate"]),
            ("battery", ["BatteryShell", "BatteryLid"]),
        ]
    if link in ("neck", "nod", "pan", "tilt", "beak"):
        return {
            "neck": [("neck", ["NeckPitchServo", "HeadPitchServo"])],
            "nod": [("fork", ["PitchFork"])],
            "pan": [("turn", ["Rotator"])],
            "tilt": [
                ("head", ["Crown", "HeadBase", "Face"]),
                ("camera", ["LensTrim", "Lens"]),
                ("upper_bill", ["UpperBeakPad"]),
            ],
            "beak": [("lower_bill", ["LowerBeak", "LowerBeakPad"])],
        }[link]
    side, joint = link.split("_")
    prefix = side.capitalize()
    groups = {
        "yaw": [["Adapter", "RollServo"]],
        "roll": [["Yoke"]],
        "pitch": [["ThighFrame", "ThighPlate", "KneeServo", "PitchServo"]],
        "knee": [["LowerLink", "AnkleServo"]],
        "ankle": [["AnkleFrame", "FootShell"], ["Sole"]],
    }
    return [(side + "_sole" if ns == ["Sole"] else link, [prefix + n for n in ns]) for ns in groups[joint]]


def write_model(folder: Path, model, visual):
    robot = ET.Element("mujoco", model="DuckBuddy HD-1910")
    add = ET.SubElement
    add(robot, "compiler", angle="radian", meshdir="assets", inertiafromgeom="false", autolimits="true")
    add(
        robot,
        "option",
        gravity="0 0 -9.81",
        timestep="0.001",
        integrator="implicitfast",
        cone="elliptic",
        solver="Newton",
        impratio="3",
    )
    add(robot, "statistic", center="0 0 0.135", extent="0.38")
    defaults = add(robot, "default")
    add(defaults, "joint", damping="0.012", armature="0.00006")
    add(
        add(defaults, "default", {"class": "appearance"}),
        "geom",
        type="mesh",
        contype="0",
        conaffinity="0",
        group="2",
        density="0",
    )
    add(
        add(defaults, "default", {"class": "contact"}),
        "geom",
        type="mesh",
        group="3",
        contype="2",
        conaffinity="1",
        condim="3",
        friction="0.45 0.002 0.0001",
        solref="0.006 1",
        rgba=".9 .35 .1 0",
    )
    asset = Assets(folder / "assets", add(robot, "asset"))
    world = add(robot, "worldbody")
    act = add(robot, "actuator")
    sensors = add(robot, "sensor")
    bodies = {}
    for key, spec in model["links"].items():
        p, j = spec["pose"], spec["joint"]
        parent = bodies[spec["parent"]] if spec["parent"] else world
        b = bodies[key] = add(
            parent, "body", name=key, pos=numbers(p["pos_m"]), quat=numbers(p["quat_wxyz"])
        )
        add(
            b,
            "inertial",
            pos=numbers(spec["com_m"]),
            mass=str(spec["mass_kg"]),
            fullinertia=numbers(spec["inertia_kg_m2"]),
        )
        if j["type"] == "free":
            add(b, "freejoint", name="base")
        else:
            limits = numbers(j["range_rad"])
            add(b, "joint", name=key, type="hinge", axis=numbers(j["axis"]), range=limits)
            # 用于检查运动的限力位置执行器，未辨识。
            kp, kv, tau = (0.4, 0.006, 0.1) if key == "beak" else (3.0, 0.055, 0.8)
            add(
                act,
                "position",
                name=key,
                joint=key,
                kp=str(kp),
                kv=str(kv),
                ctrlrange=limits,
                forcerange=numbers([-tau, tau]),
            )
            for sensor, suffix in [("jointpos", "pos"), ("jointvel", "vel"), ("actuatorfrc", "effort")]:
                target = "actuator" if sensor == "actuatorfrc" else "joint"
                add(sensors, sensor, {"name": key + "_" + suffix, target: key})

    for name, (link, T, meshes) in visual.items():
        for i, (rgb, mesh) in enumerate(meshes.items()):
            ident = name if i == 0 else name + "_" + str(i)
            ref = asset.add(ident, mesh)
            color = np.array(list(bytes.fromhex(rgb))) / 255
            add(
                bodies[link],
                "geom",
                {
                    "class": "appearance",
                    "name": ident,
                    "mesh": ref,
                    "rgba": numbers([*color, 1]),
                    **transform(T),
                },
            )
    for key, b in bodies.items():
        for label, names in collision_sets(key):
            pts = []
            for name in names:
                owner, T, meshes = visual[name]
                if owner != key:
                    raise ValueError(f"{name} belongs to {owner}, not {key}")
                pts.extend(m.vertices @ T[:3, :3].T + T[:3, 3] for m in meshes.values())
            sole = label.endswith("_sole")
            coll = proxy(np.vstack(pts), sole)
            name = "contact_" + label
            attrs = {"class": "contact", "name": name, "mesh": asset.add(name, coll)}
            if key.startswith(("left_", "right_")):
                # 两条腿互撞，同链相邻处不让代理凸包挤压同轴装配。
                left = key.startswith("left_")
                attrs.update(contype="4" if left else "8", conaffinity="9" if left else "5")
            if sole:
                attrs.update(
                    condim="4", friction="0.9 0.003 0.0001", solref="0.008 1", solimp="0.85 0.95 0.001"
                )
                site = label + "_touch"
                add(
                    b,
                    "site",
                    name=site,
                    type="box",
                    pos=numbers(coll.bounds.mean(0) / 1000),
                    size=numbers((coll.extents / 2 + 1) / 1000),
                    rgba="0 0 0 0",
                    group="4",
                )
                add(sensors, "touch", name=site, site=site)
            add(b, "geom", attrs)
    # IMU 示意位置取 PDB 板中心，轴向与躯干一致，未标定安装外参。
    _, T, shapes = visual["PowerIMUPCB"]
    center = next(iter(shapes.values())).bounds.mean(0)
    imu = (T[:3, :3] @ center + T[:3, 3]) / 1000
    add(bodies["trunk"], "site", name="imu", pos=numbers(imu), size=".002", group="4", rgba="0 0 0 0")
    for sensor in ("accelerometer", "gyro"):
        add(sensors, sensor, name="imu_" + sensor, site="imu")
    add(sensors, "framequat", name="attitude", objtype="site", objname="imu")
    xml_file(folder / "robot.xml", robot, model["source_fcstd_sha256"])

    scene = ET.Element("mujoco", model="DuckBuddy")
    add(scene, "include", file="robot.xml")
    vis = add(scene, "visual")
    add(vis, "global", azimuth="142", elevation="-16", offwidth="1200", offheight="1000")
    add(vis, "headlight", diffuse=".65 .65 .65", ambient=".35 .35 .35", specular=".12 .12 .12")
    a = add(scene, "asset")
    add(
        a,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".38 .53 .68",
        rgb2=".84 .89 .93",
        width="512",
        height="512",
    )
    add(
        a,
        "texture",
        type="2d",
        name="tiles",
        builtin="checker",
        mark="edge",
        rgb1=".29 .35 .42",
        rgb2=".34 .41 .49",
        markrgb=".47 .51 .56",
        width="256",
        height="256",
    )
    add(a, "material", name="floor_mat", texture="tiles", texrepeat="4 4", texuniform="true")
    w = add(scene, "worldbody")
    add(w, "light", pos="0.5 -0.4 1.1", dir="-.5 .4 -1", diffuse=".55 .55 .55")
    add(
        w,
        "geom",
        name="floor",
        type="plane",
        size="0 0 .05",
        material="floor_mat",
        contype="1",
        conaffinity="14",
        friction=".6 .002 .0001",
        solref="0.008 1",
    )
    xml_file(folder / "scene.xml", scene, model["source_fcstd_sha256"])

    # 两份 XML 写完后，只清理本目录中已不再引用的导出网格。
    used = {mesh.attrib["file"] for mesh in asset.xml.findall("mesh")}
    for path in asset.folder.iterdir():
        if path.suffix.lower() in {".stl", ".obj"} and path.name not in used and path.is_file():
            path.unlink()
