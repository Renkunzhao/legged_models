#!/usr/bin/env python3
"""由上游原件和 params.yaml 生成 urdf/ 与 xml/，不要手改生成结果。

URDF：官方 mode_15，只改网格路径、头部相机和雷达的位姿，以及关节力矩上限（后两项取自 params.yaml）。
XML ：以 SuperMimic 的 g1.xml 为模板（命名、脚以外的碰撞体、踝耦合限位、传感器），
      质量、惯量、连杆位姿、关节范围取自官方 mode_15 URDF，
      力矩上限和转子折算惯量取自 params.yaml。
"""
import re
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


def build_urdf() -> Path:
    text = (ROOT / f"upstream/unitree_ros/{NAME}.urdf").read_text()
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
    out = ROOT / f"urdf/{NAME}.urdf"
    out.write_text(text)
    return out


def build_xml(urdf: Path) -> Path:
    params = yaml.safe_load((ROOT / "params.yaml").read_text())
    ref = mujoco.MjModel.from_xml_path(str(urdf))
    spec = mujoco.MjSpec.from_file(str(ROOT / "upstream/supermimic/g1.xml"))
    spec.modelname = NAME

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
    out = ROOT / f"xml/{NAME}.xml"
    header = "<!-- 由 scripts/build_models.py 生成，不要手改。 -->\n"
    out.write_text(header + spec.to_xml())
    return out


def pelvis_inertial(urdf: Path):
    import xml.etree.ElementTree as ET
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


if __name__ == "__main__":
    urdf = build_urdf()
    print(urdf.relative_to(ROOT), build_xml(urdf).relative_to(ROOT))
