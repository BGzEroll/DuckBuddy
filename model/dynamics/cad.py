"""DuckBuddy 的 FreeCAD 26.3 档案读取器。几何和 Placement 的长度单位为 mm。"""

from collections import defaultdict
from io import BytesIO
from pathlib import Path
from struct import unpack_from
from xml.etree import ElementTree as ET
from zipfile import ZipFile

import numpy as np
import trimesh
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepTools import BRepTools
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Shape
from OCP.gp import gp_Vec
from scipy.spatial.transform import Rotation


def placement(p):
    T = np.eye(4)
    T[:3, 3] = [float(p["P" + c]) for c in "xyz"]
    T[:3, :3] = Rotation.from_quat([float(p["Q" + c]) for c in "0123"]).as_matrix()
    return T


def read_mesh(data):
    # 本工程的 MeshKernel v1，小端 32 位。每片后 3 个数为相邻三角形编号。
    if data[:8] != bytes.fromhex("d0c0b0a000000100"):
        raise ValueError("未知的 FreeCAD MeshKernel 格式")
    nv, nf = unpack_from("<II", data, 264)
    vertices = np.frombuffer(data, "<f4", 3 * nv, 272).reshape(-1, 3)
    faces = np.frombuffer(data, "<u4", 6 * nf, 272 + 12 * nv).reshape(-1, 6)[:, :3]
    return trimesh.Trimesh(vertices, faces, process=False)


def children(shape, kind):
    it = TopExp_Explorer(shape, kind)
    while it.More():
        yield it.Current()
        it.Next()


def brep(data, colors):
    """逐实体用 OpenCascade 积分，按面色三角化仅用于显示。"""
    shape = TopoDS_Shape()
    BRepTools.Read_s(shape, BytesIO(data), BRep_Builder())
    shape.Location(TopLoc_Location())  # 顶层位姿已由 Document.xml 给出
    solids = []
    for solid in children(shape, TopAbs_SOLID):
        props = GProp_GProps()
        BRepGProp.VolumeProperties_s(solid, props)
        mat = props.MatrixOfInertia()
        I = np.array([[mat.Value(i, j) for j in range(1, 4)] for i in range(1, 4)])
        solids.append((props.Mass(), np.array(props.CentreOfMass().Coord()), I))
    BRepMesh_IncrementalMesh(shape, 0.03, False, 0.22, False)
    triangles = defaultdict(list)
    for i, obj in enumerate(children(shape, TopAbs_FACE)):
        face = TopoDS.Face(obj)
        loc = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, loc)
        tr = loc.Transformation()
        v = np.array([mesh.Node(k + 1).Transformed(tr).Coord() for k in range(mesh.NbNodes())])
        f = np.array([mesh.Triangle(k + 1).Get() for k in range(mesh.NbTriangles())]) - 1
        if face.Orientation() == TopAbs_REVERSED:
            f = f[:, ::-1]
        color = colors[i] if len(colors) > 1 else colors[0]
        triangles[color].append(v[f])
    visual = {}
    for color, blocks in triangles.items():
        vertices = np.concatenate(blocks).reshape(-1, 3)
        visual[color] = trimesh.Trimesh(vertices, np.arange(len(vertices)).reshape(-1, 3))
    return solids, visual


class CAD:
    def __init__(self, path: Path):
        self.path = path
        self.archive = ZipFile(path)
        self.xml = ET.fromstring(self.archive.read("Document.xml"))
        self.props, self.parent, self.local, self.data = {}, {}, {}, {}
        guides = set()
        for obj in self.xml.findall("./ObjectData/Object"):
            p = {a.get("name"): a[0] for a in obj.findall("Properties/Property") if len(a)}
            if "IsGuide" in p and p["IsGuide"].get("value") == "true":
                guides.add(obj.get("name"))
            if "RigidBody" not in p:
                continue
            name = obj.get("name")
            self.props[name] = p
            self.data[name] = {
                k: float(el.get("value")) if el.tag == "Float" else el.get("value")
                for k, el in p.items()
                if "value" in el.attrib
            }
            self.local[name] = placement(p["Placement"].attrib)
            self.parent.update({e.get("value"): name for e in p.get("Group", [])})
        self.world = {n: self.pose(n) for n in self.data}
        gui = ET.fromstring(self.archive.read("GuiDocument.xml"))
        self.color = {
            v.get("name"): v.find(".//MaterialList").get("file")
            for v in gui.findall(".//ViewProvider")
            if v.find(".//MaterialList") is not None
        }
        geometry = {
            o.get("name")
            for o in self.xml.findall("Objects/Object")
            if o.get("type") in ("Mesh::Feature", "Part::Feature") and o.get("name") not in guides
        }
        if geometry - self.data.keys():
            raise ValueError(f"CAD 零件未指定刚体: {geometry - self.data.keys()}")

    def pose(self, n):
        return self.pose(self.parent[n]) @ self.local[n] if n in self.parent else self.local[n]

    def geometry(self, n):
        p = self.props[n]
        raw = self.archive.read(self.color[n])
        (count,) = unpack_from("<I", raw)
        # ShapeAppearance v3，块首为 24 字节的材质记录序列，漫反射以 ABGR 排列。
        colors = [raw[i + 11 : i + 8 : -1].hex() for i in range(0, 24 * count, 24)]
        if "Mesh" in p:
            return [], {colors[0]: read_mesh(self.archive.read(p["Mesh"].get("file")))}
        return brep(self.archive.read(p["Shape"].get("file")), colors)

    def sync(self, values, update):
        """更新派生属性和质心辅助球的位置，不改物理几何。"""
        changed = set()
        markers = {}
        for n, fields in values.items():
            for k, value in fields.items():
                text = value if isinstance(value, str) else f"{value:.12g}"
                el = self.props[n][k]
                if el.get("value") == text:
                    continue
                if not isinstance(value, str) and np.isclose(
                    float(el.get("value")), value, atol=1e-9, rtol=1e-10
                ):
                    continue
                el.set("value", text)
                changed.add(n)
        # 离线更新不会触发 FreeCAD 的表达式引擎，同时更新球心的两份位置缓存。
        for obj in self.xml.findall("./ObjectData/Object"):
            key = obj.get("name")
            if not (key.startswith("Guide") and key.endswith("CoM")):
                continue
            n = key[5:-3]
            T = self.world[n]
            pos = T[:3, :3] @ [values[n][f"DynCoM{k}_mm"] for k in "XYZ"] + T[:3, 3]
            loc = obj.find('Properties/Property[@name="Placement"]/PropertyPlacement')
            if np.linalg.norm(placement(loc.attrib)[:3, 3] - pos) < 1e-8:
                continue
            changed.add(n)
            for axis, v in zip("xyz", pos):
                loc.set("P" + axis, str(v))
            path = obj.find('Properties/Property[@name="Shape"]/Part').get("file")
            shape = TopoDS_Shape()
            BRepTools.Read_s(shape, BytesIO(self.archive.read(path)), BRep_Builder())
            tr = shape.Location().Transformation()
            tr.SetTranslationPart(gp_Vec(*pos))
            shape.Location(TopLoc_Location(tr))
            buf = BytesIO()
            BRepTools.Write_s(shape, buf)
            markers[path] = buf.getvalue()
        if changed and not update:
            raise ValueError(
                f"{len(changed)} 个 CAD 对象的动力学结果已过期，请关闭文档后用 --update-cad 刷新"
            )
        if changed:
            tmp = self.path.with_suffix(".FCStd.tmp")
            with ZipFile(tmp, "w") as out:
                for info in self.archive.infolist():
                    buf = (
                        ET.tostring(self.xml, encoding="utf-8", xml_declaration=True)
                        if info.filename == "Document.xml"
                        else self.archive.read(info)
                    )
                    out.writestr(info, markers.get(info.filename, buf))
            self.archive.close()
            tmp.replace(self.path)
        self.archive.close()
