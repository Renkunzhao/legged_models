#!/usr/bin/env python3
"""检查模型是否自洽；可附带其他 G1 模型路径，与本仓库的版本对比。

  python scripts/check_models.py
  python scripts/check_models.py ~/code/xxx/g1.xml ~/code/yyy/g1_29dof.urdf
"""
import hashlib
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

import build_models

ROOT = Path(__file__).resolve().parents[1]
NAME = "g1_29dof_mode_15"
failed = False

# params.yaml 的固定结构：NUM 为数值，OPT 为数值或 null，RANGE 为非负的 [下限, 上限] 或 null，OPT_SPAN 可以为负。
# 改动结构必须递增 schema_version。
NUM, OPT, STR, VEC, RANGE, SPAN, OPT_SPAN, POSITIVE = "num", "opt", "str", "vec3", "range", "span", "opt_span", "positive"
POSE = {"parent": STR, "xyz": VEC, "rpy": VEC}
IMU = {**POSE, **dict.fromkeys(("gyro_noise", "gyro_bias", "accel_noise", "accel_bias"), OPT)}
MOTOR = {**dict.fromkeys(("torque_drive", "torque_brake", "speed_full_torque", "speed_no_load", "armature"), NUM),
         **dict.fromkeys(("loss_coefficient", "torque_constant", "current_limit"), OPT)}
JOINTS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll", "waist_yaw", "waist_roll",
          "waist_pitch", "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch",
          "wrist_yaw")
MOTORS = ("N7520-22.5", "N7520-14.3", "N5020-16", "N5010-16")
SCHEMA_VERSION = 7
SCHEMA = {
    "schema_version": NUM,
    "robot": {"name": STR, "mode_machine": NUM, "mode_machine_lowstate": NUM, "mass": NUM,
              "idle_power": OPT},
    "motors": dict.fromkeys(MOTORS, MOTOR),
    "joints": dict.fromkeys(JOINTS, {"motor": STR, "motor_count": NUM, "effort": NUM, "velocity": NUM, "friction": RANGE}),
    "measured": {"mass": NUM,
                 "kd_scale": dict.fromkeys([j for j in JOINTS if j not in ("wrist_pitch", "wrist_yaw")],
                                           {"offset": NUM, "slope": NUM, "range": OPT_SPAN}),
                 "effort": {"waist_pitch": NUM},
                 "joint_loss": dict.fromkeys(("drive_efficiency", "motor_torque"), dict.fromkeys(MOTORS, OPT)),
                 "loss_coefficient": dict.fromkeys(("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll"), NUM),
                 "imu_pelvis": dict.fromkeys(("accel_range", "gyro_range"), OPT)},
    "foot": dict.fromkeys(("forefoot_width", "arch_width", "heel_width"), OPT),
    "battery": {**dict.fromkeys(("capacity", "voltage_nominal", "voltage_full", "discharge_current_limit",
                                 "discharge_duration", "regen_current_limit", "regen_duration",
                                 "overvoltage_limit"), NUM), "resistance": OPT},
    "sensors": {
        "depth_camera": {**POSE, "intrinsics": dict.fromkeys(("width", "height", "fx", "fy", "cx", "cy"), OPT),
                         "baseline": OPT, "min_range": OPT, "depth_noise": OPT, "chest_shell": {"xyz": VEC, "semi_axes": VEC}},
        "lidar": {**POSE, "range_noise": OPT},
        "imu_pelvis": IMU,
        "imu_torso": IMU,
        "joint_encoder": dict.fromkeys(("position_noise", "position_bias", "velocity_noise"), OPT),
    },
    "latency": dict.fromkeys(("motor_round_trip", "depth_camera"), OPT),
}

# randomization.yaml 的固定结构：[下限, 上限] 或单个数值，不能为 null；POSITIVE 不能为负，SPAN 可以为负。
RANDOMIZATION_VERSION = 2
RANDOMIZATION = {
    "schema_version": NUM,
    "joints": {**dict.fromkeys(("stiffness_scale", "damping_scale", "unmeasured_friction"), POSITIVE),
               "viscous_friction": dict.fromkeys(("leg", "waist", "arm"), POSITIVE)},
    "torso": {"mass_scale": POSITIVE, "com_offset": dict.fromkeys(("x", "y", "z"), SPAN)},
    "sensors": dict.fromkeys(("joint_position_bias", "imu_tilt", "joint_position_noise", "joint_velocity_noise",
                              "gyro_noise", "gravity_noise"), SPAN),
    "depth_camera": {**dict.fromkeys(("scale", "min_range", "matching_window"), POSITIVE),
                     **dict.fromkeys(("disparity_noise", "pixel_loss", "frame_loss"), NUM),
                     "holes": dict.fromkeys(("cell", "threshold", "correlation"), NUM)},
    "latency": {"command": POSITIVE},
}


def schema_errors(value, schema, path=""):
    if isinstance(schema, dict):
        if not isinstance(value, dict):
            return [f"{path} 应为映射"]
        errors = [f"{path}.{k} {'缺失' if k in schema else '未定义'}" for k in value.keys() ^ schema.keys()]
        return errors + [e for k in value.keys() & schema.keys() for e in schema_errors(value[k], schema[k], f"{path}.{k}")]
    number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool)
    span = isinstance(value, list) and len(value) == 2 and all(map(number, value)) and value[0] <= value[1]
    ok = {NUM: number(value), OPT: value is None or number(value), STR: isinstance(value, str),
          VEC: isinstance(value, list) and len(value) == 3 and all(map(number, value)),
          RANGE: value is None or (span and value[0] >= 0), SPAN: span, OPT_SPAN: value is None or span,
          POSITIVE: span and value[0] >= 0}[schema]
    return [] if ok else [f"{path} 类型错误"]


def check(name, ok, detail=""):
    global failed
    failed |= not ok
    print(f"[{'通过' if ok else '失败'}] {name} {detail}")


def key(joint):
    return re.sub(r"^(left|right)_|_joint$", "", joint)


def load(path: Path) -> mujoco.MjModel:
    """加载 MJCF 或 URDF；URDF 只取动力学，去掉几何以免依赖网格路径。"""
    if path.suffix != ".urdf":
        return mujoco.MjModel.from_xml_path(str(path))
    root = ET.parse(path).getroot()
    for link in root.iter("link"):
        for tag in ("visual", "collision"):
            for node in link.findall(tag):
                link.remove(node)
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def hinges(m):
    return {m.joint(j).name: j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE}


def total_mass(path: Path) -> float:
    if path.suffix == ".urdf":
        return sum(float(e.get("value")) for e in ET.parse(path).getroot().iter("mass"))
    return float(load(path).body_mass.sum())


def check_upstream():
    src = yaml.safe_load((ROOT / "upstream/SOURCES.yaml").read_text())["sources"]
    bad = [f"{d}/{f}" for d, s in src.items() for f, h in s["files"].items()
           if hashlib.sha256((ROOT / "upstream" / d / f).read_bytes()).hexdigest() != h]
    check("上游原件未被改动", not bad, str(bad or ""))

    listed = {"SOURCES.yaml"} | {f"{d}/{f}" for d, s in src.items() for f in (*s["files"], "LICENSE")}
    found = {str(f.relative_to(ROOT / "upstream")) for f in (ROOT / "upstream").rglob("*") if f.is_file()}
    check("上游只含已登记的文件", listed == found, str(listed ^ found or ""))
    names = [build_models.model_name(*v) for v in build_models.variants()]
    models = "".join((ROOT / f).read_text() for n in names for f in (f"urdf/{n}.urdf", f"xml/{n}.xml"))
    extra = {f.stem for d in ("urdf", "xml") for f in (ROOT / d).iterdir()} ^ set(names)
    check("urdf/ 和 xml/ 与 hands.yaml 的组合一一对应", not extra, str(extra or f"{len(names)} 种"))
    unused = [f.name for f in (ROOT / "meshes").iterdir() if f.name not in models]
    check("没有未使用的网格", not unused, str(unused or ""))


def check_randomization():
    values = yaml.safe_load((ROOT / "randomization.yaml").read_text())
    errors = schema_errors(values, RANDOMIZATION)
    check("randomization.yaml 结构符合约定", not errors and values["schema_version"] == RANDOMIZATION_VERSION, str(errors or ""))


def check_hands():
    """hands.yaml 的官方质量与上游一致；生成的模型里，手的质量等于所选的值，质心和惯量按比例。"""
    values = yaml.safe_load((ROOT / "hands.yaml").read_text())
    number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool)
    ok = values.keys() == {"schema_version", "hands", "dex1_travel"} and 0 <= values["dex1_travel"] <= 0.041 and all(
        h.keys() == {"official", "measured"} and number(h["official"]) and (h["measured"] is None or number(h["measured"]))
        for h in values["hands"].values())
    check("hands.yaml 结构符合约定", ok)
    bad = [h for h, m in values["hands"].items() if abs(sum(p[3] for p in build_models.hand_parts(h, "left")) - m["official"]) > 1e-3]
    check("hands.yaml 的官方质量与上游一致", not bad, str(bad or ""))
    bare = load(ROOT / f"xml/{build_models.model_name('no_hand')}.xml")
    for hand, mass in build_models.variants():
        m = load(ROOT / f"xml/{build_models.model_name(hand, mass)}.xml")
        added = {i: m.body_mass[i] - bare.body_mass[i] for i in range(m.nbody) if abs(m.body_mass[i] - bare.body_mass[i]) > 1e-9}
        wrists = {m.body(f"{s}_wrist_yaw_link").id for s in ("left", "right")}
        want = values["hands"][hand][mass]
        check(f"{hand} / {mass}：手的质量正确，其他连杆不变", (set(added) == wrists if want else not added)
              and np.allclose(list(added.values()), want, atol=1e-4), f"每只 {want:g} kg，整机 {m.body_mass.sum():.3f} kg")


def check_params(params, urdf: Path):
    errors = schema_errors(params, SCHEMA)
    check("params.yaml 结构符合约定", not errors and params["schema_version"] == SCHEMA_VERSION, str(errors or ""))
    if errors:
        sys.exit(1)
    check("params.yaml 的电机引用有效", all(j["motor"] in params["motors"] for j in params["joints"].values()))
    ends = {k: [v["offset"] + v["slope"] * q for q in (v["range"] or (0.0,))] for k, v in params["measured"]["kd_scale"].items()}
    check("measured.kd_scale 随角度变的都有范围，两端为正", all(0 < min(e) and max(e) < 3 for e in ends.values())
          and all(v["range"] or not v["slope"] for v in params["measured"]["kd_scale"].values()),
          "，".join(f"{k} " + "–".join(f"{x:.2f}" for x in e) for k, e in ends.items()))
    loss = params["measured"]["joint_loss"]
    left = {m: loss["motor_torque"][m] * e for m, e in loss["drive_efficiency"].items() if e and loss["motor_torque"][m]}
    check("measured.joint_loss 成对给出，扣损耗后不低于官方的驱动上限",
          all((e is None) == (loss["motor_torque"][m] is None) and (e is None or 0 < e <= 1) for m, e in loss["drive_efficiency"].items())
          and all(v > 0.99 * params["motors"][m]["torque_drive"] for m, v in left.items()),
          "，".join(f"{m} {v:.1f} / {params['motors'][m]['torque_drive']:g}" for m, v in left.items()))
    same = total_mass(ROOT / f"urdf/{build_models.model_name('dex1_base', 'measured')}.urdf")
    check("measured.mass 与装同样手的模型相差不到 1%", abs(params["measured"]["mass"] / same - 1) < 0.01,
          f"称重 {params['measured']['mass']:g} kg，模型 {same:.2f} kg")
    check("params.yaml 的整机质量与 URDF 一致", abs(params["robot"]["mass"] - total_mass(urdf)) < 1e-3)
    root = ET.parse(urdf).getroot()
    bad = []
    for j in root.iter("joint"):
        if j.get("type") == "revolute":
            p, lim = params["joints"][key(j.get("name"))], j.find("limit")
            if (p["effort"], p["velocity"]) != (float(lim.get("effort")), float(lim.get("velocity"))):
                bad.append(j.get("name"))
    check("params.yaml 的力矩、速度上限与 URDF 一致", not bad, str(bad or ""))

    origin = {j.get("name"): j.find("origin").attrib for j in root.iter("joint")}
    bad = []
    for sensor, joint in {"depth_camera": "d435_joint", "lidar": "mid360_joint",
                          "imu_pelvis": "imu_in_pelvis_joint", "imu_torso": "imu_in_torso_joint"}.items():
        for k in ("xyz", "rpy"):
            if not np.allclose([float(v) for v in origin[joint][k].split()], params["sensors"][sensor][k]):
                bad.append(f"{sensor}.{k}")
    check("params.yaml 的传感器位姿与 URDF 一致", not bad, str(bad or ""))


def check_xml(params, urdf: Path, xml: Path):
    a, b = load(urdf), load(xml)
    ja, jb = hinges(a), hinges(b)
    check("XML 与 URDF 关节名一致", ja.keys() == jb.keys(), f"{len(jb)} 个")
    check("XML 整机质量与 URDF 一致", abs(b.body_mass.sum() - total_mass(urdf)) < 2e-3, f"{b.body_mass.sum():.3f} kg")
    names = list(ja)
    check("XML 关节范围与 URDF 一致",
          np.allclose([a.jnt_range[ja[n]] for n in names], [b.jnt_range[jb[n]] for n in names], atol=1e-4))
    check("XML 力矩上限与 params.yaml 一致",
          all(np.isclose(b.jnt_actfrcrange[jb[n]][1], params["joints"][key(n)]["effort"]) for n in names))

    # 随机姿态下比较连杆位置和关节空间质量矩阵（去掉转子惯量），等价于同时检查位姿、质心和惯量。
    da, db = mujoco.MjData(a), mujoco.MjData(b)
    va, vb = [a.jnt_dofadr[ja[n]] for n in names], [b.jnt_dofadr[jb[n]] for n in names]
    qa, qb = [a.jnt_qposadr[ja[n]] for n in names], [b.jnt_qposadr[jb[n]] for n in names]
    bodies = [a.body(i).name for i in range(1, a.nbody)]
    rng, lo, hi = np.random.default_rng(0), *np.array([a.jnt_range[ja[n]] for n in names]).T
    e_pos = e_mass = 0.0
    for _ in range(200):
        q = rng.uniform(lo, hi)
        da.qpos[qa], db.qpos[qb] = q, q
        mujoco.mj_forward(a, da), mujoco.mj_forward(b, db)
        base = db.body("pelvis").xpos
        e_pos = max(e_pos, max(np.abs(da.body(n).xpos - (db.body(n).xpos - base)).max() for n in bodies))
        ma, mb = np.zeros((a.nv, a.nv)), np.zeros((b.nv, b.nv))
        mujoco.mj_fullM(a, da, ma), mujoco.mj_fullM(b, db, mb)
        mb -= np.diag(b.dof_armature)
        e_mass = max(e_mass, np.abs(ma[np.ix_(va, va)] - mb[np.ix_(vb, vb)]).max())
    check("正运动学与 URDF 一致", e_pos < 1e-4, f"最大误差 {e_pos:.1e} m")
    check("质量矩阵与 URDF 一致", e_mass < 1e-4, f"最大误差 {e_mass:.1e} kg·m²")

    root = ET.parse(urdf).getroot()
    pel = next(l for l in root.iter("link") if l.get("name") == "pelvis").find("inertial")
    com = [float(v) for v in pel.find("origin").get("xyz").split()]
    check("骨盆质量与质心一致", np.isclose(b.body("pelvis").mass[0], float(pel.find("mass").get("value")))
          and np.allclose(b.body("pelvis").ipos, com))
    for sensor, site in {"depth_camera": "d435i", "lidar": "mid360"}.items():
        s = params["sensors"][sensor]
        r, p, y = s["rpy"]
        cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
        want = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]] @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
        got = np.zeros(9)
        mujoco.mju_quat2Mat(got, b.site(site).quat)
        check(f"XML 中 {site} 位姿正确", np.allclose(got.reshape(3, 3), want, atol=1e-4) and np.allclose(b.site(site).pos, s["xyz"], atol=1e-6))

    check_ankle(b, db, jb)
    check_foot(params, b)

    mujoco.mj_resetData(b, db)
    mujoco.mj_forward(b, db)
    hits = {tuple(sorted((b.geom(c.geom1).name, b.geom(c.geom2).name))) for c in db.contact if c.dist < 0}
    check("零位没有自碰撞", not hits, str(hits or ""))


def check_ankle(m, d, joints):
    """踝耦合限位：侧倾越大，可用俯仰范围越小。"""
    def violated(side, pitch, roll):
        mujoco.mj_resetData(m, d)
        for axis, q in (("pitch", pitch), ("roll", roll)):
            d.qpos[m.jnt_qposadr[joints[f"{side}_ankle_{axis}_joint"]]] = np.deg2rad(q)
        mujoco.mj_forward(m, d)
        return bool((d.efc_type == mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON).any())

    inside = [(29.5, 0), (-49.5, 0), (14.5, 14.9), (14.5, -14.9), (-41, 14.9), (-41, -14.9)]
    outside = [(16, 14.9), (16, -14.9), (-42, 14.9), (-42, -14.9)]
    ok = all(not violated(s, *q) for s in ("left", "right") for q in inside) and all(
        violated(s, *q) for s in ("left", "right") for q in outside)
    check("踝耦合限位生效", ok, f"{m.ntendon} 条")


def check_foot(params, m):
    """脚底碰撞体与官方脚部网格比较：底面齐平，宽度与 params.yaml 一致，轮廓最多超出 5 mm、重合度 0.9 以上。"""
    ok, detail = True, ""
    for side in ("left", "right"):
        raw = (ROOT / f"meshes/{side}_ankle_roll_link.STL").read_bytes()
        shoe = np.frombuffer(raw[84:], np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))["v"].reshape(-1, 3)
        g = m.geom(f"{side}_foot1_collision")
        k = g.dataid[0]
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, g.quat)
        sole = m.mesh_vert[m.mesh_vertadr[k]:][:m.mesh_vertnum[k]] @ rot.reshape(3, 3).T + g.pos
        # 只取鞋底附近的顶点比较水平轮廓。
        shoe = shoe[shoe[:, 2] < shoe[:, 2].min() + 0.02]
        xs = np.arange(shoe[:, 0].min(), shoe[:, 0].max(), 1e-3)
        real, ours = half_width(shoe, xs), half_width(sole, xs)
        outside = (ours - real).max()
        iou = np.minimum(ours, real).sum() / np.maximum(ours, real).sum()
        ok &= abs(sole[:, 2].min() - shoe[:, 2].min()) < 1e-3 and outside < 5e-3 and iou > 0.9
        ok &= shoe[:, 0].min() <= sole[:, 0].min() and sole[:, 0].max() <= shoe[:, 0].max()
        ok &= np.isclose(2 * ours.max(), params["foot"]["forefoot_width"], atol=1e-4)
        ok &= np.isclose(2 * np.abs(sole[np.isclose(sole[:, 0], -0.036, atol=1e-4), 1]).max(), params["foot"]["heel_width"], atol=1e-4)
        detail = f"重合度 {iou:.2f}，最多超出 {outside * 1e3:.1f} mm"
    check("脚底与官方网格和 params.yaml 一致", ok, detail)


def half_width(points, xs):
    """俯视凸包在各 x 处的半宽（左右取大）。"""
    top = {}
    for x, y in np.round(np.abs(points[:, :2]) * [0, 1] + points[:, :2] * [1, 0], 5):
        top[x] = max(y, top.get(x, 0))
    hull = []
    for p in sorted(top.items()):
        while len(hull) > 1 and (hull[-1][0] - hull[-2][0]) * (p[1] - hull[-2][1]) >= (hull[-1][1] - hull[-2][1]) * (p[0] - hull[-2][0]):
            hull.pop()
        hull.append(p)
    return np.interp(xs, *zip(*hull), left=0, right=0)


def compare(ref: Path, paths):
    a = load(ref)
    ja = hinges(a)
    print(f"\n对比基准 {NAME}：{total_mass(ref):.3f} kg")
    for path in paths:
        try:
            m = load(path)
        except ValueError as err:
            print(f"- {path}: 无法加载（{str(err).splitlines()[0]}）")
            continue
        print(f"- {path}: {total_mass(path):.3f} kg")
        for i in range(1, a.nbody):
            n = a.body(i).name
            j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, n)
            if j >= 0 and abs(m.body_mass[j] - a.body_mass[i]) > 1e-2 and not n.startswith("right_"):
                print(f"    {n}: 质量 {m.body_mass[j]:.3f}，基准 {a.body_mass[i]:.3f} kg")
        for n, j in hinges(m).items():
            if n in ja and not n.startswith("right_"):
                r, l0, l1 = m.jnt_actfrcrange[j][1], m.jnt_range[j], a.jnt_range[ja[n]]
                if r > 0 and abs(r - a.jnt_actfrcrange[ja[n]][1]) > 0.1:
                    print(f"    {n}: 力矩上限 {r:g}，基准 {a.jnt_actfrcrange[ja[n]][1]:g} N·m")
                if not np.allclose(l0, l1, atol=1e-2):
                    print(f"    {n}: 范围 {l0}，基准 {l1}")


if __name__ == "__main__":
    params = yaml.safe_load((ROOT / "params.yaml").read_text())
    urdf, xml = ROOT / f"urdf/{NAME}.urdf", ROOT / f"xml/{NAME}.xml"
    check_upstream()
    check_params(params, urdf)
    check_randomization()
    check_hands()
    for hand, mass in build_models.variants():
        name = build_models.model_name(hand, mass)
        print(f"\n{name}")
        mujoco.MjModel.from_xml_path(str(ROOT / f"urdf/{name}.urdf"))
        check("URDF 连同网格可被 MuJoCo 加载", True)
        check_xml(params, ROOT / f"urdf/{name}.urdf", ROOT / f"xml/{name}.xml")
    if sys.argv[1:]:
        compare(xml, [Path(p).expanduser() for p in sys.argv[1:]])
    sys.exit(failed)
