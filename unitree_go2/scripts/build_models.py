#!/usr/bin/env python3
"""由上游原件和 params.yaml 生成 urdf/ 与 xml/，不要手改生成结果。

URDF：官方原件，改网格路径和髋限位，给没写质量的连杆补上零质量，左前小腿碰撞体与其余三条腿统一。
XML ：以官方 MuJoCo 模型为模板（命名、外观、碰撞体），质量、惯量、连杆位姿、关节范围取自上面的 URDF，
      力矩上限和转子折算惯量取自 params.yaml。
"""
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
LEGS = ("FL", "FR", "RL", "RR")
ZERO_INERTIAL = ('<inertial><mass value="0" /><inertia ixx="0" ixy="0" ixz="0" iyy="0" iyz="0" izz="0" /></inertial>')


def build_urdf(params) -> Path:
    text = (ROOT / "upstream/unitree_ros/go2_description.urdf").read_text()

    def sub(pattern, repl, count, flags=0):
        nonlocal text
        text, n = re.subn(pattern, repl, text, flags=flags)
        assert n == count, f"{pattern}: 期望替换 {count} 处，实际 {n} 处"

    sub(r"package://go2_description/dae/", "../dae/", 17)
    # 这两类连杆只有碰撞体、没写质量，MuJoCo 会按体积补成每条腿 0.047 kg。
    sub(r'(<link name="(?:F|R)[LR]_calflower1?">)', r"\1\n    " + ZERO_INERTIAL, 8)
    # 小腿外观用了两种中文名材质，Isaac Gym 无法解析。
    color = r'<material name="%s[^"]*"><color[^>]*/></material>'
    sub(color % "黑色足端" + color % "深色橡胶", '<material name=""><color rgba="1 1 1 1" /></material>', 4)
    # 官方左前小腿碰撞体比其余三条腿细 1 mm，会带来左右不对称。
    sub(r'rpy="0 -0\.21 0" xyz="0\.008 0 -0\.06"', 'rpy="0 -0.2 0" xyz="0.01 0 -0.06"', 1)
    sub(r'length="0\.12" radius="0\.012"', 'length="0.12" radius="0.013"', 1)
    for joint, p in params["joints"].items():
        if p["position_limit"]:
            lo, hi = p["position_limit"]
            sub(rf'(<joint name="[FR][LR]_{joint}_joint" type="revolute">(?:(?!</joint>).)*?<limit) lower="[^"]*" upper="[^"]*"',
                rf'\1 lower="{lo}" upper="{hi}"', 4, re.S)
    out = ROOT / "urdf/go2.urdf"
    out.write_text(text)
    return out


def load_urdf(path: Path) -> mujoco.MjModel:
    """只取动力学：去掉几何，保留固定连杆，并加浮动基座使根连杆不并入 world。"""
    root = ET.parse(path).getroot()
    for link in root.iter("link"):
        for tag in ("visual", "collision"):
            for node in link.findall(tag):
                link.remove(node)
    ext = ET.SubElement(root, "mujoco")
    ET.SubElement(ext, "compiler", fusestatic="false")
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    spec.body("base").add_freejoint()
    return spec.compile()


def lumped_inertial(m, d, body: int, members):
    """把 members 合并成一个刚体，返回质量、质心和惯量张量（body 坐标系）。"""
    rot = d.xmat[body].reshape(3, 3)
    mass = m.body_mass[members]
    pos = (d.xipos[members] - d.xpos[body]) @ rot
    com = mass @ pos / mass.sum()
    full = np.zeros((3, 3))
    for i, p in zip(members, pos - com):
        r = rot.T @ d.ximat[i].reshape(3, 3)
        full += r @ np.diag(m.body_inertia[i]) @ r.T + m.body_mass[i] * (p @ p * np.eye(3) - np.outer(p, p))
    return mass.sum(), com, full


def set_inertial(body, mass, com, full):
    val, vec = np.linalg.eigh(full)
    val, vec = val[::-1], vec[:, ::-1].copy()
    if np.linalg.det(vec) < 0:
        vec[:, 2] *= -1
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, vec.flatten())
    body.mass, body.ipos, body.iquat, body.inertia = mass, com, quat, val
    body.explicitinertial = True  # 否则加载时会按几何体重新推算


def clear_passive(joint):
    joint.armature, joint.frictionloss = 0, 0
    joint.damping = joint.damping * 0  # 新旧 MuJoCo 中分别为标量和数组


def build_xml(urdf: Path, params) -> Path:
    ref = load_urdf(urdf)
    data = mujoco.MjData(ref)
    mujoco.mj_forward(ref, data)
    spec = mujoco.MjSpec.from_file(str(ROOT / "upstream/unitree_mujoco/go2.xml"))
    spec.modelname = params["robot"]["name"]
    spec.meshdir = "../meshes"
    spec.modelfiledir = str(ROOT / "xml")
    for item in (*spec.actuators, *spec.sensors, *spec.keys):
        spec.delete(item)

    # 模板把脚并进了小腿，这里让脚成为独立刚体，质量、外观和碰撞体都归它。
    for leg in LEGS:
        calf, foot = spec.body(f"{leg}_calf"), spec.body(f"{leg}_foot")
        for geom in list(calf.geoms):
            if geom.name == leg or geom.meshname == "foot":
                spec.delete(geom)
        foot.add_geom(spec.find_default("visual"), type=mujoco.mjtGeom.mjGEOM_MESH, meshname="foot", material="black")
        foot.add_geom(spec.find_default("foot"), name=f"{leg}_foot_collision", pos=[-0.002, 0, 0])
    spec.find_default("foot").geom.pos = [-0.002, 0, 0]

    name_of = lambda b: "base" if b == "base_link" else b
    kept = {ref.body(name_of(b.name)).id: b for b in spec.bodies if b.name not in ("", "world")}
    members = {i: [] for i in kept}
    for i in range(1, ref.nbody):  # 转子、头部等固定件并入最近的保留连杆
        owner = i
        while owner not in kept:
            owner = ref.body_parentid[owner]
        members[owner].append(i)
    for i, body in kept.items():
        if body.name != "base_link":
            body.pos, body.quat = ref.body_pos[i], ref.body_quat[i]
        set_inertial(body, *lumped_inertial(ref, data, i, members[i]))

    # 关节摩擦和阻尼只记录在 params.yaml，由使用方添加。
    for name in ("go2", "abduction", "hip", "front_hip", "back_hip", "knee", "visual", "collision", "foot"):
        clear_passive(spec.find_default(name).joint)
    for joint in spec.joints:
        clear_passive(joint)
        if joint.type == mujoco.mjtJoint.mjJNT_FREE:
            continue
        p = params["joints"][joint.name.split("_")[1]]
        joint.range = ref.jnt_range[ref.joint(joint.name).id]
        joint.actfrcrange = [-p["effort"], p["effort"]]
        joint.actfrclimited = mujoco.mjtLimited.mjLIMITED_TRUE
        joint.armature = params["motors"][p["motor"]]["armature"]

    # 碰撞体统一以 _collision 结尾。
    for body in kept.values():
        hits = [g for g in body.geoms if g.meshname == "" and not g.name]
        for k, geom in enumerate(hits, 1):
            geom.name = f"{body.name.removesuffix('_link')}{k if len(hits) > 1 else ''}_collision"
    fl, fr = spec.geom("FL_calf1_collision"), spec.geom("FR_calf1_collision")
    fl.size, fl.pos, fl.quat = fr.size, fr.pos, fr.quat

    for key in ("lidar", "front_camera"):
        s = params["sensors"][key]
        quat = np.zeros(4)
        mujoco.mju_euler2Quat(quat, np.array(s["rpy"], float), "XYZ")
        spec.body("base_link").add_site(name=key, pos=s["xyz"], quat=quat, size=[0.01] * 3)
    spec.site("imu").pos = params["sensors"]["imu"]["xyz"]

    spec.compile()
    out = ROOT / "xml/go2.xml"
    out.write_text("<!-- 由 scripts/build_models.py 生成，不要手改。 -->\n" + spec.to_xml())
    return out


if __name__ == "__main__":
    params = yaml.safe_load((ROOT / "params.yaml").read_text())
    urdf = build_urdf(params)
    print(urdf.relative_to(ROOT), build_xml(urdf, params).relative_to(ROOT))
