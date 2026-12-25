#!/usr/bin/env python3
"""由上游原件和 params.yaml 生成 urdf/ 与 xml/，不要手改生成结果。

URDF：官方 mode_15，只改网格路径。
XML ：以 SuperMimic 的 g1.xml 为模板（命名、碰撞体、脚底胶囊、踝耦合限位、传感器），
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
