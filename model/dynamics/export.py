"""从 DuckBuddy.FCStd 计算质量属性并导出独立 SI 模型。"""

import argparse
import csv
import json
from collections import defaultdict
from hashlib import file_digest
from pathlib import Path

import numpy as np
from cad import CAD
from inertia import combine, properties
from mjcf import write_model
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
MODEL = HERE.parent
ROOT = "DuckBuddyHD"


def transform(a, b):
    """b 系到 a 系。"""
    return np.linalg.inv(a) @ b


def pose(T):
    x, y, z, w = Rotation.from_matrix(T[:3, :3]).as_quat()
    return dict(pos_m=T[:3, 3] * 0.001, quat_wxyz=np.array([w, x, y, z]))


def dumpable(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    raise TypeError(type(value))


def summarize(cad):
    data, world = cad.data, cad.world
    cfg = data[ROOT]
    groups = {d["RigidBody"]: n for n, d in data.items() if "JointServo" in d}
    children = defaultdict(list)
    for n, parent in cad.parent.items():
        children[parent].append(n)

    def local(a, b):
        return transform(world[a], world[b])

    parts, visual, totals, cache = {}, {}, {}, {}
    links = {}
    rows = []
    for name, n in groups.items():
        p = data[n]
        parent = cad.parent[n]
        jid = p["JointServo"]
        rec = dict(
            cad=n,
            parent=None if parent == ROOT else data[parent]["RigidBody"],
            pose=pose(world[n] if parent == ROOT else local(parent, n)),
        )
        if jid != "free":
            axis = np.array([p["Axis" + a] for a in "XYZ"])
            if not np.isclose(np.linalg.norm(axis), 1) or not p["Min_rad"] <= 0 <= p["Max_rad"]:
                raise ValueError(f"{n} 轴方向或限位无效")
            flange = jid + "Flange"
            sides = [data[jid]["RigidBody"], data[flange]["RigidBody"]]
            if set(sides) != {name, rec["parent"]}:
                raise ValueError((name, sides))
            # CAD 舵机的本地 Z 轴穿过输出盘，盘端面在 z=6.5 mm。
            for obj in (jid, flange):
                T = local(n, obj)
                if abs(abs(axis @ T[:3, 2]) - 1) > 1e-7 or np.linalg.norm(T[:3, 3] + T[:3, 2] * 6.5) > 1e-4:
                    raise ValueError(f"{obj} 输出轴与 {n} 不同轴")
            rec["joint"] = dict(
                type="hinge",
                axis=axis,
                anchor_m=np.zeros(3),
                zero_rad=0.0,
                anchor_ref_m=world[n][:3, 3] * 0.001,
                axis_ref=world[n][:3, :3] @ axis,
                range_rad=[p["Min_rad"], p["Max_rad"]],
                status=p["JointBasis"],
                servo=jid,
                case_link=sides[0],
                drive_link=sides[1],
                idler_link=data.get(jid + "Idler", {}).get("RigidBody"),
            )
        else:
            rec["joint"] = dict(type="free")
        links[name] = rec

    # 每个几何叶节点仅在此处积分一次。模组内部先按相对质量计算，再统一归一化。
    for n, p in cad.props.items():
        if "Mesh" not in p and "Shape" not in p:
            continue
        solids, vis = cad.geometry(n)
        m, origin, method, vol, state = properties(n, data[n], solids, vis, cfg)
        parts[n] = [m, origin, method, vol, state]
        visual[n] = (data[n]["RigidBody"], local(groups[data[n]["RigidBody"]], n), vis)
    for n, p in data.items():
        if n in parts or "Mass_g" not in p:
            continue
        members = children[n]
        factor = p["Mass_g"] / sum(parts[k][0].m for k in members)
        for k in members:
            m = parts[k][0]
            parts[k][0] = m.scaled(m.m * factor)
        result = combine(parts[k][0].in_frame(local(n, k)) for k in members)
        result.check(n)
        totals[n] = result
        cache[n] = dict(
            result.fields(), MassStatus="实测", InertiaBasis="模组称重，子件按相对密度和几何分配"
        )
        link = p["RigidBody"]
        links[link].setdefault("modules", {})[n] = dict(
            **result.si(), pose=pose(local(groups[link], n)), members=members, basis=p["MassBasis"]
        )

    def record(n, label, link, T, m, origin, method, vol, state, source):
        m.check(n)
        p = pose(T)
        row = dict(
            part=n,
            label=label,
            link=link,
            mass_kg=m.m * 0.001,
            volume_m3=vol * 1e-9 if vol else "",
            mesh_check=state,
            mass_status=origin,
            mass_basis=source,
            inertia_basis=method,
        )
        if vol and n in data and "PrintSource" in data[n]:
            row["density_kg_m3"] = m.m * 1e6 / vol
        row.update(zip(("p" + a + "_m" for a in "xyz"), p["pos_m"]))
        row.update(zip(("q" + a for a in "wxyz"), p["quat_wxyz"]))
        row.update(zip(("com_" + a + "_m" for a in "xyz"), m.c * 0.001))
        row.update(zip(("I" + a + "_kg_m2" for a in ("xx", "yy", "zz", "xy", "xz", "yz")), m.six() * 1e-9))
        rows.append(row)

    members = defaultdict(list)
    for n, (m, status, method, vol, check) in parts.items():
        p = data[n]
        link = p["RigidBody"]
        T = local(groups[link], n)
        if cad.parent[n] in totals:
            basis = cad.parent[n] + " 整体称重按建模体积分配"
        elif n.endswith("Servo"):
            basis = "双盘总成减输出盘套重和副盘套重"
        elif n.endswith("ServoFlange"):
            basis = "输出盘含螺丝，参照副盘套重及 STEP 体积差估计"
        elif n.endswith("ServoIdler"):
            basis = "副盘及中心螺丝单套实测"
        else:
            basis = p.get("MassBasis") or p.get("Label2") or status
        if p.get("PrintSource"):
            basis += " · " + p["PrintSource"]
        record(n, p["Label"], link, T, m, status, method, vol, check, basis)
        members[link].append(m.in_frame(T))
        cache[n] = dict(m.fields(), MassStatus=status, InertiaBasis=method)

    # 零散质量沿所属刚体已建模材料分布，单列，后续可用装机称重修正。
    rigid, subtree = {}, {}
    for link, n in groups.items():
        p = data[n]
        body = combine(members[link])
        allowances = dict(
            fasteners_kg=p["Screws"] * cfg["FastenerUnit_g"] * 0.001,
            jumpers_kg=p["Jumpers"] * cfg["CableUnitMass_g"] * 0.001,
            other_kg=p["Misc_g"] * 0.001,
        )
        extra = body.scaled(sum(allowances.values()) * 1000)
        if extra.m:
            record(
                n + "_extra",
                "线束及零件余量",
                link,
                np.eye(4),
                extra,
                "估算",
                "按本刚体质量分布等比例分摊",
                None,
                "equivalent",
                "紧固件及线束估算，见 links.json",
            )
        rigid[link] = combine([body, extra])
        rigid[link].check(link)
        cache[n] = dict(
            rigid[link].fields(),
            **extra.fields("Extra"),
            MassStatus="汇总含估算",
            InertiaBasis="本刚体各项旋转和平行轴合成，含余量，不含子刚体",
        )
        links[link].update(
            **rigid[link].si(), allowances=allowances, parts=[r["part"] for r in rows if r["link"] == link]
        )

    def tree(link):
        n = groups[link]
        nodes = [rigid[link]]
        for j, child in links.items():
            if child["parent"] == link:
                nodes.append(tree(j).in_frame(local(n, groups[j])))
        aggregate = combine(nodes)
        aggregate.check(n)
        subtree[link] = aggregate.si()
        cache[n].update(aggregate.fields("Tree"))
        return aggregate

    whole = tree("trunk").in_frame(local(ROOT, groups["trunk"]))
    # 对账只用装配件称重输入，避免再加一次模组内的基板、元件和镜头。
    measured = sum(p.get("Mass_g", 0) for p in data.values())
    for n in data:
        if n.endswith("Servo"):
            measured += cfg["DualServo_g"] - (0 if n + "Idler" in data else cfg["IdlerKitMass_g"])
    extras = sum(sum(link["allowances"].values()) for link in links.values())
    unweighed = sum(p[0].m for p in parts.values() if p[1] == "待确认")
    if abs(measured + extras * 1000 + unweighed - whole.m) > 1e-6:
        raise ValueError("称重分配与刚体合计不一致")
    cache[ROOT] = dict(
        whole.fields(),
        MeasuredSubtotal_g=measured,
        MassStatus="汇总含估算",
        InertiaBasis="参考姿态，16 个刚体在根坐标系中合成",
    )
    if set(cache) != set(data) or len(subtree) != 16:
        raise ValueError("装配树与动力学映射不完整")
    if abs(sum(r["mass_kg"] for r in rows) * 1000 - whole.m) > 1e-7:
        raise ValueError("零件与整机质量不符")
    meta = dict(
        units="kg, m, s, rad",
        frame="X forward, Y left, Z up; pose maps local to parent",
        inertia="about local COM; xx yy zz xy xz yz, signed matrix entries",
        reference="CAD standing pose, hinges at zero; mechanical stops and encoder offsets unverified",
        datum=pose(world[ROOT]),
        whole=whole.si(),
        links=links,
        subtree=subtree,
        pending=[n for n in parts if parts[n][1] == "待确认"],
        mass_budget_kg=dict(
            weighed_and_inferred=measured * 0.001, unweighed_geometry=unweighed * 0.001, allowances=extras
        ),
        assumptions=[
            "关节限位按参考姿态单轴扫描保守取值，待实测",
            "舵机内部配重、轴承随动方式、板卡分配和安装位置待复核",
            "线束及紧固件为等效质量，待装机称重复核",
            "接触、关节和执行器参数为仿真初值，未辨识",
        ],
    )
    return meta, rows, visual, cache


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--update-cad", action="store_true", help="刷新已关闭的 FCStd 中的动力学属性")
    args = cli.parse_args()
    cad = CAD(MODEL / "cad" / "DuckBuddy.FCStd")
    model, rows, visual, values = summarize(cad)
    cad.sync(values, args.update_cad)
    # --update-cad 可能重写档案，所有产物都引用同步后的文件。
    with cad.path.open("rb") as f:
        digest = file_digest(f, "sha256").hexdigest()
    model["source_fcstd_sha256"] = digest
    for row in rows:
        row["source_fcstd_sha256"] = digest
    (HERE / "links.json").write_text(
        json.dumps(model, default=dumpable, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
        encoding="utf8",
    )
    with (HERE / "parts.csv").open("w", encoding="utf8", newline="") as f:
        writer = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for r in rows for k in r)), lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)
    write_model(MODEL / "mjcf", model, visual)
    print(f"FreeCAD SHA-256 {digest}")
    print(f"{len(rows)} 项，{len(model['links'])} 个刚体，质量 {model['whole']['mass_kg']:.9f} kg")


if __name__ == "__main__":
    main()
