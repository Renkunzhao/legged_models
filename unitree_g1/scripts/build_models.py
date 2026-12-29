#!/usr/bin/env python3
"""由上游原件、params.yaml 和 hands.yaml 生成 urdf/ 与 xml/，不要手改生成结果。

  python scripts/build_models.py                                    # 生成全部组合
  python scripts/build_models.py --hand dex1_base --mass measured   # 只生成一种

URDF：官方 mode_15，只改网格路径、头部相机和雷达的位姿，以及关节力矩上限（后两项取自 params.yaml）。
XML ：以 SuperMimic 的 g1.xml 为模板（命名、脚以外的碰撞体、踝耦合限位、传感器），
      质量、惯量、连杆位姿、关节范围取自官方 mode_15 URDF，
      力矩上限和转子折算惯量取自 params.yaml。
手  ：形状和质量分布取自官方文件，每只的质量按 hands.yaml 选官方值或实测值，换质量时惯量同比缩放。
"""
import argparse
import re
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
NAME = "g1_29dof_mode_15"
SENSOR_SITES = {"depth_camera": "d435i", "lidar": "mid360"}
SENSOR_JOINTS = {"depth_camera": "d435_joint", "lidar": "mid360_joint"}
# 脚底是一块平底凸棱柱：后跟到前掌为梯形，鞋头、鞋跟切角。轮廓为 (x, 半宽)，左右对称，取自官方脚部网格；
# 后跟和前掌的宽度取自 params.yaml 的 foot。
SOLE_Z = (-0.0354, -0.0154)
SOLE_OUTLINE = ((-0.062, 0.016), (-0.050, 0.027), (-0.036, "heel_width"), (0.045, "forefoot_width"),
                (0.090, "forefoot_width"), (0.118, 0.033), (0.135, 0.0235))
MESHES = {  # 模板中的网格 -> mode_15 的网格
    "pelvis": "pelvis_ver0529.STL",
    **{f"{s}_wrist_{a}_link": f"{s}_wrist_{a}_link_5010.STL"
       for s in ("left", "right") for a in ("roll", "pitch", "yaw")},
}


HAND_X = 0.0415              # 手的安装面，取自官方 URDF
DEX1_FINGER = (0.0633, 0.024916, 0.010658)   # 手指关节在底座上的位置，取自 dex1_1.urdf；两指关于底座轴线对称
STL = np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attribute", "<u2")])


def variants():
    """hands.yaml 中称过或有官方质量的全部组合。"""
    hands = yaml.safe_load((ROOT / "hands.yaml").read_text())["hands"]
    return [(hand, mass) for hand, masses in hands.items() for mass in ("official", "measured")
            if masses[mass] is not None and not (hand == "no_hand" and mass == "measured")]


def model_name(hand="rubber_hand", mass="official") -> str:
    return NAME + (f"_{hand}" if (hand, mass) != ("rubber_hand", "official") else "") + ("_measured" if mass == "measured" else "")


def read_stl(name):
    raw = (ROOT / "meshes" / name).read_bytes()
    return np.frombuffer(raw[84:], STL, struct.unpack("<I", raw[80:84])[0])


def solid(triangles):
    """密度为 1 的实体：体积、质心、绕质心的惯量矩阵。"""
    a, b, c = triangles.astype(float).transpose(1, 0, 2)
    det = np.einsum("ij,ij->i", a, np.cross(b, c))
    volume, total = det.sum() / 6, a + b + c
    com = det @ total / 24 / volume
    second = sum(np.einsum("i,ij,ik->jk", det, p, p) for p in (a, b, c, total)) / 120 - volume * np.outer(com, com)
    return volume, com, np.trace(second) * np.eye(3) - second


def split_finger(name):
    """官方把滑轨和手指做成一个零件。按连通块拆开，手指是伸到滑轨前面 9 mm 以外的那几块。"""
    stl = read_stl(name)
    _, index = np.unique(stl["v"].reshape(-1, 3).round(5), axis=0, return_inverse=True)
    index, parent = index.reshape(-1, 3), np.arange(index.max() + 1)
    def find(i):
        while parent[i] != i:
            i = parent[i]
        return i
    for triangle in index:
        roots = [find(i) for i in triangle]
        parent[roots] = min(roots)
    piece = np.array([find(t[0]) for t in index])
    front = [p for p in np.unique(piece) if stl["v"][piece == p][..., 0].max() > 0.009]
    finger = np.isin(piece, front)
    return stl[~finger], stl[finger]


def inertial(link):
    node = link.find("inertial")
    i = {k: float(v) for k, v in node.find("inertia").attrib.items()}
    full = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
    return float(node.find("mass").get("value")), np.array(node.find("origin").get("xyz").split(), float), full


def hand_parts(hand: str, side: str):
    """一只手的各个零件：(名称, 网格, 相对腕偏航连杆的位置, 质量, 质心, 惯量)，质量为官方值。"""
    if hand == "no_hand":
        return []
    if hand == "rubber_hand":
        root = ET.parse(ROOT / f"upstream/unitree_ros/{NAME}.urdf").getroot()
        name = f"{side}_rubber_hand"
        joint = next(j for j in root.iter("joint") if j.find("child") is not None and j.find("child").get("link") == name)
        link = next(l for l in root.findall("link") if l.get("name") == name)
        return [(name, f"{name}.STL", np.array(joint.find("origin").get("xyz").split(), float), *inertial(link))]
    links = {l.get("name"): l for l in ET.parse(ROOT / "upstream/unitree_ros_dex1/dex1_1.urdf").getroot().findall("link")}
    travel = yaml.safe_load((ROOT / "hands.yaml").read_text())["dex1_travel"]
    parts = [(f"{side}_dex1_base", "Dex1_base_link.STL", np.array([HAND_X, 0, 0]), *inertial(links["Dex1_base_link"]))]
    for k, sign in ((1, 1), (2, -1)):
        x, y, z = DEX1_FINGER
        pos = np.array([HAND_X + x, sign * (y - travel), sign * z])
        mass, com, full = inertial(links[f"Dex1_finger_link_{k}"])
        mesh, label = f"Dex1_finger_link_{k}.STL", "finger"
        if hand == "dex1_base":
            # 官方质心在滑轨和手指质心的连线附近，由它在连线上的位置得到滑轨占的质量。
            (volume, rail, shape), (_, finger, _) = (solid(p["v"]) for p in split_finger(mesh))
            mass *= (com - finger) @ (rail - finger) / ((rail - finger) @ (rail - finger))
            com, full = rail, shape * mass / volume
            mesh, label = f"Dex1_rail_{k}.STL", "rail"
        parts.append((f"{side}_dex1_{label}_{k}", mesh, pos, mass, com, full))
    return parts


def hand_scale(hand: str, mass: str) -> float:
    official = sum(p[3] for p in hand_parts(hand, "left"))
    wanted = yaml.safe_load((ROOT / "hands.yaml").read_text())["hands"][hand][mass]
    if wanted is None:
        raise SystemExit(f"{hand} 没有实测质量，称过以后填进 hands.yaml 再生成")
    return wanted / official if mass == "measured" and official else 1.0


def hand_urdf(hand: str, mass: str, side: str) -> str:
    text, scale, parent = "", hand_scale(hand, mass), f"{side}_wrist_yaw_link"
    number = lambda values: " ".join(f"{v:.10g}" for v in np.atleast_1d(values))
    for name, mesh, pos, m, com, full in hand_parts(hand, side):
        i = full * scale
        text += f"""  <joint name="{name}_joint" type="fixed">
    <origin xyz="{number(pos)}" rpy="0 0 0"/>
    <parent link="{parent}"/>
    <child link="{name}"/>
  </joint>
  <link name="{name}">
    <inertial>
      <origin xyz="{number(com)}" rpy="0 0 0"/>
      <mass value="{m * scale:.10g}"/>
      <inertia ixx="{i[0, 0]:.10g}" ixy="{i[0, 1]:.10g}" ixz="{i[0, 2]:.10g}" iyy="{i[1, 1]:.10g}" iyz="{i[1, 2]:.10g}" izz="{i[2, 2]:.10g}"/>
    </inertial>
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="meshes/{mesh}"/>
      </geometry>
      <material name="{'white' if 'rubber' in name else 'dark'}"/>
    </visual>
  </link>
"""
    return text


def build_urdf(hand="rubber_hand", mass="official") -> Path:
    text = (ROOT / f"upstream/unitree_ros/{NAME}.urdf").read_text()
    if (hand, mass) != ("rubber_hand", "official"):
        for side in ("left", "right"):
            old = rf'  <joint name="{side}_hand_palm_joint".*?</joint>\n  <link name="{side}_rubber_hand">.*?</link>\n'
            text, n = re.subn(old, lambda _: hand_urdf(hand, mass, side), text, flags=re.S)
            assert n == 1
    text = text.replace('filename="meshes/', 'filename="../meshes/')
    text, n = re.subn(r'<compiler meshdir="meshes"',
                      '<compiler meshdir="../meshes" strippath="true"', text)
    assert n == 1
    params = yaml.safe_load((ROOT / "params.yaml").read_text())
    for name, joint in params["joints"].items():
        text, n = re.subn(rf'(<joint name="(?:left_|right_)?{name}_joint" type="revolute">(?:(?!</joint>).)*?effort=")[^"]*',
                          rf'\g<1>{joint["effort"]:g}', text, flags=re.S)
        assert n == (1 if name.startswith("waist") else 2), name
    sensors = params["sensors"]
    for key, joint in SENSOR_JOINTS.items():
        xyz, rpy = (" ".join(f"{v:.10g}" for v in sensors[key][k]) for k in ("xyz", "rpy"))
        text, n = re.subn(rf'(<joint name="{joint}" type="fixed">\s*)<origin [^>]*/>',
                          rf'\g<1><origin xyz="{xyz}" rpy="{rpy}"/>', text)
        assert n == 1
    out = ROOT / f"urdf/{model_name(hand, mass)}.urdf"
    out.write_text(text)
    return out


def build_xml(urdf: Path, hand="rubber_hand", mass="official") -> Path:
    params = yaml.safe_load((ROOT / "params.yaml").read_text())
    ref = mujoco.MjModel.from_xml_path(str(urdf))
    spec = mujoco.MjSpec.from_file(str(ROOT / "upstream/supermimic/g1.xml"))
    spec.modelname = model_name(hand, mass)

    # mode_15 的骨盆外壳是单个网格，不再有 pelvis_contour_link。
    for geom in list(spec.geoms):
        if geom.meshname == "pelvis_contour_link":
            spec.delete(geom)
    for mesh in list(spec.meshes):
        if mesh.name == "pelvis_contour_link":
            spec.delete(mesh)
        elif mesh.name in MESHES:
            mesh.file = MESHES[mesh.name]
    spec.meshdir = "../meshes"
    spec.modelfiledir = str(ROOT / "xml")

    for body in spec.bodies:
        if body.name in ("", "world"):
            continue
        # URDF 的根连杆 pelvis 会被并入 world，单独从 URDF 文本取惯量。
        if body.name == "pelvis":
            set_inertial(body, *pelvis_inertial(urdf))
            continue
        i = ref.body(body.name).id
        body.pos, body.quat = ref.body_pos[i], ref.body_quat[i]
        body.mass, body.inertia = ref.body_mass[i], ref.body_inertia[i]
        body.ipos, body.iquat = ref.body_ipos[i], ref.body_iquat[i]

    for joint in spec.joints:
        if joint.type == mujoco.mjtJoint.mjJNT_FREE:
            continue
        p = params["joints"][re.sub(r"^(left|right)_|_joint$", "", joint.name)]
        joint.range = ref.jnt_range[ref.joint(joint.name).id]
        joint.actfrcrange = [-p["effort"], p["effort"]]
        joint.actfrclimited = mujoco.mjtLimited.mjLIMITED_TRUE
        joint.armature = p["motor_count"] * params["motors"][p["motor"]]["armature"]

    if hand != "rubber_hand":
        replace_hands(spec, hand)

    for geom in list(spec.geoms):
        if re.fullmatch(r"(left|right)_foot\d_collision", geom.name):
            spec.delete(geom)
    outline = [(x, params["foot"][y] / 2 if isinstance(y, str) else y) for x, y in SOLE_OUTLINE]
    spec.add_mesh(name="sole", uservert=[v for x, y in outline for s in (1, -1) for z in SOLE_Z for v in (x, s * y, z)])
    for side in ("left", "right"):
        spec.body(f"{side}_ankle_roll_link").add_geom(
            spec.find_default("collision"), name=f"{side}_foot1_collision",
            type=mujoco.mjtGeom.mjGEOM_MESH, meshname="sole")

    for key, site in SENSOR_SITES.items():
        s = params["sensors"][key]
        quat = np.zeros(4)
        mujoco.mju_euler2Quat(quat, np.array(s["rpy"], float), "XYZ")
        spec.body(s["parent"]).add_site(name=site, pos=s["xyz"], quat=quat, size=[0.01] * 3)

    spec.compile()
    out = ROOT / f"xml/{model_name(hand, mass)}.xml"
    header = "<!-- 由 scripts/build_models.py 生成，不要手改。 -->\n"
    out.write_text(header + spec.to_xml())
    return out


def replace_hands(spec, hand: str):
    """换掉模板里橡胶手的外形和碰撞体。质量已经随 URDF 并进腕偏航连杆，关节和连杆不变。"""
    for item in [*spec.geoms, *spec.meshes]:
        if "rubber_hand" in (getattr(item, "meshname", "") or item.name) or item.name.endswith("hand_collision"):
            spec.delete(item)
    for side in ("left", "right"):
        body = spec.body(f"{side}_wrist_yaw_link")
        for name, mesh, pos, *_ in hand_parts(hand, side):
            stem = Path(mesh).stem
            if not any(m.name == stem for m in spec.meshes):
                spec.add_mesh(name=stem, file=mesh)
            body.add_geom(spec.find_default("visual"), type=mujoco.mjtGeom.mjGEOM_MESH, meshname=stem, pos=pos, material="black")
            # 每个零件用一个外接盒子做碰撞体，滑轨和手指分开。
            pieces = {"": read_stl(mesh)} if name.endswith("base") else dict(zip(("rail", "finger"), split_finger(mesh)))
            for label, part in pieces.items():
                if not len(part):
                    continue
                low, high = (f(part["v"].reshape(-1, 3), axis=0) + pos for f in (np.min, np.max))
                index = f"_{label}{name[-1]}" if label else ""
                body.add_geom(spec.find_default("collision"), name=f"{side}_hand{index}_collision",
                              type=mujoco.mjtGeom.mjGEOM_BOX, pos=(low + high) / 2, size=(high - low) / 2)


def pelvis_inertial(urdf: Path):
    node = next(l for l in ET.parse(urdf).getroot().iter("link") if l.get("name") == "pelvis").find("inertial")
    com = [float(v) for v in node.find("origin").get("xyz").split()]
    i = {k: float(v) for k, v in node.find("inertia").attrib.items()}
    full = np.array([[i["ixx"], i["ixy"], i["ixz"]], [i["ixy"], i["iyy"], i["iyz"]], [i["ixz"], i["iyz"], i["izz"]]])
    return float(node.find("mass").get("value")), com, full


def set_inertial(body, mass, com, full):
    val, vec = np.linalg.eigh(full)
    vec = vec[:, ::-1]
    if np.linalg.det(vec) < 0:
        vec[:, 2] *= -1
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, vec.flatten())
    body.mass, body.ipos, body.iquat, body.inertia = mass, com, quat, val[::-1]


def write_rails():
    """从官方手指网格里拆出滑轨，供不带手指的夹爪使用。"""
    for k in (1, 2):
        rail, _ = split_finger(f"Dex1_finger_link_{k}.STL")
        (ROOT / f"meshes/Dex1_rail_{k}.STL").write_bytes(b"\0" * 80 + struct.pack("<I", len(rail)) + rail.tobytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--hand", choices=["rubber_hand", "dex1", "dex1_base", "no_hand"])
    parser.add_argument("--mass", choices=["official", "measured"], help="手的质量用官方值还是实测值；不写就两种都生成")
    args = parser.parse_args()
    wanted = [(h, m) for h, m in variants() if args.hand in (None, h) and args.mass in (None, m)]
    if not wanted:
        raise SystemExit(f"hands.yaml 里没有 {args.hand} 的 {args.mass} 质量")
    write_rails()
    for hand, mass in wanted:
        urdf = build_urdf(hand, mass)
        print(urdf.relative_to(ROOT), build_xml(urdf, hand, mass).relative_to(ROOT))
