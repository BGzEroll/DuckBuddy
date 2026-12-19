"""在 CAD 的 g、mm 制中进行质心惯量运算，在导出边界转成 SI。"""

from dataclasses import dataclass

import numpy as np
import trimesh


@dataclass
class Mass:
    m: float
    c: np.ndarray
    I: np.ndarray  # 相对于自身质心，矩阵非对角元已包含负号

    def scaled(self, mass):
        return Mass(mass, self.c, self.I * (mass / self.m))

    def in_frame(self, T):
        r = T[:3, :3]
        return Mass(self.m, r @ self.c + T[:3, 3], r @ self.I @ r.T)

    def check(self, name):
        eig = np.linalg.eigvalsh(self.I)
        if not (
            self.m > 0
            and np.isfinite(self.c).all()
            and np.allclose(self.I, self.I.T, rtol=0, atol=1e-8)
            and eig[0] > 0
            and eig[0] + eig[1] >= eig[2] - 1e-9
        ):
            raise ValueError(f"{name}: 非物理质量属性 {self.m}, {self.c}, {eig}")

    def six(self):
        return self.I[[0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]]

    def si(self):
        return dict(mass_kg=self.m * 1e-3, com_m=self.c * 1e-3, inertia_kg_m2=self.six() * 1e-9)

    def fields(self, prefix="Dyn"):
        values = {
            "Mass_g": self.m,
            **dict(zip(("CoM" + a + "_mm" for a in "XYZ"), self.c)),
            **dict(zip(("I" + a + "_gmm2" for a in ("xx", "yy", "zz", "xy", "xz", "yz")), self.six())),
        }
        return {prefix + k: v for k, v in values.items()}


def combine(items):
    items = list(items)
    total = sum(p.m for p in items)
    center = sum(p.m * p.c for p in items) / total
    inertia = np.zeros((3, 3))
    for p in items:
        d = p.c - center
        inertia += p.I + p.m * (np.eye(3) * (d @ d) - np.outer(d, d))
    return Mass(total, center, inertia)


def cylinder(m, xyz, radius, length, inner=0):
    rr = radius**2 + inner**2
    side = m * (3 * rr + length**2) / 12
    return Mass(m, np.array(xyz), np.diag([side, side, m * rr / 2]))


def integrated(mesh):
    if not mesh.is_volume:
        raise ValueError("质量积分要求封闭正体积网格")
    return Mass(mesh.volume, mesh.center_mass, mesh.moment_inertia)


def mesh_integral(mesh):
    if mesh.is_volume:
        return integrated(mesh), "closed"
    # 仅操作内存副本。先补三角形或四边形，剩余狭缝用 MeshFix 边界补面。
    from pymeshfix import PyTMesh

    copy = mesh.copy()
    copy.fill_holes()
    if not copy.is_volume:
        fix = PyTMesh()
        fix.set_quiet(True)
        fix.load_array(copy.vertices.copy(), copy.faces.astype(np.int32))
        fix.fill_small_boundaries(nbe=0, refine=False)
        copy = trimesh.Trimesh(*fix.return_arrays(), process=False)
    return integrated(copy), "filled_copy"


def servo(mesh, name, settings):
    # STEP 派生网格在电机局部坐标中，轴线 x=y=0，输出朝 +Z。
    copy = mesh.copy()
    copy.update_faces(copy.nondegenerate_faces())
    pieces = [integrated(m) for m in copy.split(only_watertight=False, repair=False)]
    volume = sum(p.m for p in pieces)
    drive, idle = settings["DriveKit_g"], settings["IdlerKitMass_g"]
    if name.endswith("Servo"):
        # 小体积长螺钉用钢密度，其余用塑料等效密度，内件按布局近似。
        shell = [p.scaled(p.m * (0.0078 if p.m < 50 else 0.00125)) for p in pieces]
        motor = cylinder(8.5, [0, -16, -8.5], 6, 15)
        gears = cylinder(6, [0, -2, -2.5], 7.5, 7)
        pcb = Mass(
            1.4, np.array([0, -7.5, -17.5]), np.diag([30**2 + 1, 16**2 + 1, 30**2 + 16**2]) * 1.4 / 12
        )
        mass = settings["DualServo_g"] - idle - drive
        return (
            combine(shell + [motor, gears, pcb]).scaled(mass),
            "推算",
            "STEP 分体积分，电机和齿轮按圆柱、内板按长方体分配，归一到本体质量",
            volume,
        )
    # 中心固定螺丝包含在盘的套重里。
    plastic, screw = sorted(pieces, key=lambda p: p.m, reverse=True)
    total = idle if name.endswith("Idler") else drive
    steel = screw.m * 0.0078
    return (
        combine([screw.scaled(steel), plastic.scaled(total - steel)]),
        "实测" if name.endswith("Idler") else "估算",
        "舵盘与中心螺丝分别按 STEP 几何积分，钢螺丝估重后按套重扣除",
        volume,
    )


def board_weight(n, i):
    # 分配模组称重值用的相对密度，安装孔金属环和连接器均为近似实体。
    if n.endswith("PCB"):
        return 1.85
    if n == "Speaker":
        return [2.7, 1.2, 1.1, 5.0, 2.7][i]
    if n == "CoolingFan":
        return 3.5 if i == 1 else 1.2
    return 1.65


def properties(n, src, solids, visual, settings):
    """返回质量属性、质量来源、惯量依据、有效积分体积、网格检查结果。"""
    if solids:
        raw = combine(Mass(m, c, I).scaled(m * board_weight(n, i)) for i, (m, c, I) in enumerate(solids))
        vol = sum(s[0] for s in solids)
        if "Mass_g" in src:
            return (
                raw.scaled(src["Mass_g"]),
                "实测",
                "按 CAD 简化实体分配实测质量，安装位置及外形待复核",
                vol,
                "brep",
            )
        return raw, "估算", "逐实体体积积分，按相对密度分配模组实测质量", vol, "brep"
    (mesh,) = visual.values()
    if n.endswith(("Servo", "ServoFlange", "ServoIdler")):
        return (*servo(mesh, n, settings), "closed_solids" if mesh.is_volume else "split_clean_copy")
    raw, state = mesh_integral(mesh)
    if n.startswith("Bearing"):
        r = round(mesh.extents[0] / 2, 1)
        inner = round(np.linalg.norm(mesh.vertices[:, :2], axis=1).min(), 1)
        result = cylinder(src["Mass_g"], mesh.bounds.mean(0), r, round(mesh.extents[2], 2), inner)
        return result, "折算", "按同规格称重和同轴圆环计算，滚动体随外圈等效", raw.m, state
    if n == "Lens":
        return raw.scaled(raw.m * 1.35), "估算", "镜头修复网格体积分配相机总质量", raw.m, state
    if "Mass_g" in src:
        status = "折算" if "折算" in src["MassBasis"] else "实测"
        return raw.scaled(src["Mass_g"]), status, "打印网格体积积分，按称重折算均匀等效密度", raw.m, state
    density = 0.95 if n.endswith("PDBPad") else 1.1
    return (
        raw.scaled(density * raw.m / 1000),
        "待确认",
        f"未称重，网格体积 × {density:g} g/cm³",
        raw.m,
        state,
    )
