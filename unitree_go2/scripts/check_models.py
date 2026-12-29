#!/usr/bin/env python3
"""检查模型是否自洽；可附带其他 Go2 模型路径，与本仓库的版本对比。

  python scripts/check_models.py
  python scripts/check_models.py ~/code/xxx/go2.xml ~/code/yyy/go2.urdf
"""
import hashlib
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
LEGS = ("FL", "FR", "RL", "RR")
JOINTS = [f"{leg}_{j}_joint" for leg in LEGS for j in ("hip", "thigh", "calf")]
BODIES = ["base", *(f"{leg}_{b}" for leg in LEGS for b in ("hip", "thigh", "calf", "foot"))]
failed = False

# params.yaml 的固定结构：NUM 为数值，OPT 为数值或 null。改动结构必须递增 schema_version。
NUM, OPT, STR, VEC, OPTVEC, OPTPAIR = "num", "opt", "str", "vec3", "optvec3", "optpair"
POSE = {"parent": STR, "xyz": VEC, "rpy": VEC}
MOTOR = dict.fromkeys(("torque_drive", "torque_brake", "speed_full_torque", "speed_no_load", "voltage", "armature",
                       "friction_static", "friction_viscous", "torque_constant", "resistance"), NUM)
SCHEMA_VERSION = 2
SCHEMA = {
    "schema_version": NUM,
    "robot": {"name": STR, "mass": NUM, "mass_measured": OPT, "com_measured": OPTVEC, "idle_power": NUM},
    "motors": dict.fromkeys(("GO-6.33", "GO-12.13"), MOTOR),
    "drive_efficiency": NUM,
    "joints": dict.fromkeys(("hip", "thigh", "calf"),
                            {"motor": STR, "effort": NUM, "velocity": NUM, "position_limit": OPTPAIR}),
    "measured": {"joint_loss": dict.fromkeys(("hip", "thigh", "calf"),
                                             dict.fromkeys(("peak", "gain", "fade", "drive", "brake", "friction"), NUM))},
    "battery": dict.fromkeys(("capacity", "voltage_nominal", "voltage_full", "resistance", "discharge_current_limit",
                              "discharge_duration", "regen_current_limit", "regen_duration", "overvoltage_limit"), NUM),
    "sensors": {
        "imu": {**POSE, "gyro_range": NUM, "accel_range": NUM,
                **dict.fromkeys(("gyro_noise", "gyro_bias", "accel_noise", "accel_bias"), OPT)},
        "lidar": {**POSE, "range_noise": OPT},
        "front_camera": POSE,
        "joint_encoder": dict.fromkeys(("position_noise", "position_bias", "velocity_noise"), OPT),
    },
    "latency": dict.fromkeys(("command", "joint_state"), OPT),
}


def schema_errors(value, schema, path=""):
    if isinstance(schema, dict):
        if not isinstance(value, dict):
            return [f"{path} 应为映射"]
        errors = [f"{path}.{k} {'缺失' if k in schema else '未定义'}" for k in value.keys() ^ schema.keys()]
        return errors + [e for k in value.keys() & schema.keys() for e in schema_errors(value[k], schema[k], f"{path}.{k}")]
    number = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool)
    vector = lambda n: isinstance(value, list) and len(value) == n and all(map(number, value))
    ok = {NUM: number(value), OPT: value is None or number(value), STR: isinstance(value, str), VEC: vector(3),
          OPTVEC: value is None or vector(3), OPTPAIR: value is None or vector(2)}[schema]
    return [] if ok else [f"{path} 类型错误"]


def check(name, ok, detail=""):
    global failed
    failed |= not ok
    print(f"[{'通过' if ok else '失败'}] {name} {detail}")


def written_mass(urdf: Path) -> float:
    return sum(float(e.get("value")) for e in ET.parse(urdf).getroot().iter("mass"))


def load(path: Path) -> mujoco.MjModel:
    """加载 MJCF 或 URDF。URDF 去掉几何、保留固定连杆，并加浮动基座，使根连杆不并入 world。"""
    if path.suffix != ".urdf":
        return mujoco.MjModel.from_xml_path(str(path))
    root = ET.parse(path).getroot()
    for link in root.iter("link"):
        for tag in ("visual", "collision"):
            for node in link.findall(tag):
                link.remove(node)
    ET.SubElement(ET.SubElement(root, "mujoco"), "compiler", fusestatic="false")
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"))
    spec.bodies[1].add_freejoint()
    return spec.compile()


class Robot:
    """按关节名统一次序，屏蔽根连杆命名（base / base_link）的差别。"""

    def __init__(self, m):
        self.m, self.d = m, mujoco.MjData(m)
        self.jnt = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINTS]
        assert min(self.jnt) >= 0, "关节名不匹配"
        self.qadr, self.vadr = m.jnt_qposadr[self.jnt], m.jnt_dofadr[self.jnt]
        self.root = m.body_rootid[m.jnt_bodyid[self.jnt[0]]]
        free = next(j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
        self.dofs = np.r_[m.jnt_dofadr[free] + np.arange(6), self.vadr]

    def body(self, name):
        return self.root if name == "base" else mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, name)

    def set(self, q):
        mujoco.mj_resetData(self.m, self.d)
        self.d.qpos[:7] = (0, 0, 0, 1, 0, 0, 0)
        self.d.qpos[self.qadr] = q
        mujoco.mj_forward(self.m, self.d)

    def inertia(self):
        """含浮动基座的 18×18 质量矩阵，不含转子折算惯量；同时反映质量、质心和惯量。"""
        eye, out = np.eye(self.m.nv), np.zeros((self.m.nv, self.m.nv))
        for i in range(self.m.nv):
            mujoco.mj_mulM(self.m, self.d, out[i], eye[i])
        return (out - np.diag(self.m.dof_armature))[np.ix_(self.dofs, self.dofs)]

    def summary(self):
        """名义站姿下的整机质量、质心、单腿末端质量和各关节处的杆件惯量。"""
        self.set(np.tile([0.0, 0.9, -1.8], 4))
        calf = self.m.body_subtreemass[self.body("FL_calf")]
        return (self.m.body_subtreemass[self.root], self.d.subtree_com[self.root], calf, np.diag(self.inertia())[6:9])


def check_upstream():
    src = yaml.safe_load((ROOT / "upstream/SOURCES.yaml").read_text())["sources"]
    bad = [f"{d}/{f}" for d, s in src.items() for f, h in s["files"].items()
           if hashlib.sha256((ROOT / "upstream" / d / f).read_bytes()).hexdigest() != h]
    check("上游原件未被改动", not bad, str(bad or ""))
    listed = {"SOURCES.yaml"} | {f"{d}/{f}" for d, s in src.items() for f in (*s["files"], "LICENSE")}
    found = {str(f.relative_to(ROOT / "upstream")) for f in (ROOT / "upstream").rglob("*") if f.is_file()}
    check("上游只含已登记的文件", listed == found, str(listed ^ found or ""))
    for folder, model in (("dae", "urdf/go2.urdf"), ("meshes", "xml/go2.xml")):
        text = (ROOT / model).read_text()
        unused = [f.name for f in (ROOT / folder).iterdir() if f.name not in text]
        check(f"{folder}/ 没有未使用的网格", not unused, str(unused or ""))


def check_params(params, urdf: Path):
    errors = schema_errors(params, SCHEMA)
    check("params.yaml 结构符合约定", not errors and params["schema_version"] == SCHEMA_VERSION, str(errors or ""))
    if errors:
        sys.exit(1)
    check("params.yaml 的电机引用有效", all(j["motor"] in params["motors"] for j in params["joints"].values()))
    root = ET.parse(urdf).getroot()
    bad = []
    for j in root.iter("joint"):
        if j.get("type") == "revolute":
            p, lim = params["joints"][j.get("name").split("_")[1]], j.find("limit")
            want = [p["effort"], p["velocity"], *(p["position_limit"] or [])]
            got = [float(lim.get(k)) for k in ("effort", "velocity", *(("lower", "upper") if p["position_limit"] else ()))]
            if want != got:
                bad.append(j.get("name"))
    check("params.yaml 的力矩、速度、位置上限与 URDF 一致", not bad, str(bad or ""))
    origin = {j.get("name"): j.find("origin").attrib for j in root.iter("joint")}
    bad = [f"{s}.{k}" for s, j in {"imu": "imu_joint", "lidar": "radar_joint", "front_camera": "front_camera_joint"}.items()
           for k in ("xyz", "rpy") if not np.allclose([float(v) for v in origin[j][k].split()], params["sensors"][s][k])]
    check("params.yaml 的传感器位姿与 URDF 一致", not bad, str(bad or ""))


def check_mass(params, urdf: Path, xml: Robot):
    """MuJoCo 会给只有碰撞体的连杆按体积补质量，这里保证所有加载方式得到的都是 URDF 写明的质量。"""
    official = written_mass(ROOT / "upstream/unitree_ros/go2_description.urdf")
    root = ET.parse(urdf).getroot()
    for link in root.iter("link"):
        for node in link.findall("visual"):
            link.remove(node)
    ET.SubElement(ET.SubElement(root, "mujoco"), "compiler", fusestatic="false")
    direct = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode")).body_mass.sum()
    values = {"官方 URDF": official, "URDF": written_mass(urdf), "带碰撞体加载 URDF": direct,
              "XML": xml.m.body_mass.sum(), "params.yaml": params["robot"]["mass"]}
    check("整机质量处处一致", np.ptp(list(values.values())) < 1e-4,
          f"{official:.3f} kg" if np.ptp(list(values.values())) < 1e-4 else str(values))
    bare = [l.get("name") for l in ET.parse(urdf).getroot().iter("link")
            if l.find("collision") is not None and l.find("inertial") is None]
    check("有碰撞体的连杆都写明了质量", not bare, str(bare or ""))


def check_xml(params, a: Robot, b: Robot):
    m = b.m
    check("XML 关节范围与 URDF 一致", np.allclose(a.m.jnt_range[a.jnt], m.jnt_range[b.jnt], atol=1e-4))
    joint = [params["joints"][n.split("_")[1]] for n in JOINTS]
    check("XML 力矩上限和转子惯量与 params.yaml 一致",
          np.allclose(m.jnt_actfrcrange[b.jnt][:, 1], [p["effort"] for p in joint])
          and np.allclose(m.dof_armature[b.vadr], [params["motors"][p["motor"]]["armature"] for p in joint]))
    check("XML 不含关节摩擦、阻尼和执行器", not m.dof_frictionloss.any() and not m.dof_damping.any() and m.nu == 0)

    # 左右镜像：交换左右腿，髋关节反号；y 方向平移与 x、z 方向转动反号。
    swap = np.r_[np.arange(6), 6 + np.r_[3:6, 0:3, 9:12, 6:9]]
    sign = np.r_[1, -1, 1, -1, 1, -1, np.tile([-1, 1, 1], 4)]
    rng, (lo, hi) = np.random.default_rng(0), a.m.jnt_range[a.jnt].T
    e_pos = e_mass = e_mirror = 0.0
    legs = np.arange(6, 18)
    for _ in range(200):
        q = rng.uniform(lo, hi)
        a.set(q), b.set(q)
        e_pos = max(e_pos, *(np.abs(a.d.xpos[a.body(n)] - b.d.xpos[b.body(n)]).max() for n in BODIES))
        ma = b_m = b.inertia()
        e_mass = max(e_mass, np.abs(a.inertia() - ma).max())
        b.set((sign * np.r_[np.zeros(6), q])[swap][6:])
        mirrored = b.inertia()[np.ix_(swap, swap)] * np.outer(sign, sign)
        e_mirror = max(e_mirror, np.abs(mirrored - b_m)[np.ix_(legs, legs)].max())
    check("正运动学与 URDF 一致", e_pos < 1e-6, f"最大误差 {e_pos:.1e} m")
    check("质量矩阵（含浮动基座）与 URDF 一致", e_mass < 1e-6, f"最大误差 {e_mass:.1e}")
    check("四条腿的动力学左右对称", e_mirror < 1e-6, f"最大误差 {e_mirror:.1e} kg·m²")

    bad = []
    for g in range(m.ngeom):
        n = m.geom(g).name
        if n[:2] in ("FL", "RL"):
            r = m.geom(n[0] + "R" + n[2:]).id
            if not np.allclose(m.geom_size[g], m.geom_size[r]) or not np.allclose(m.geom_pos[g] * [1, -1, 1], m.geom_pos[r]):
                bad.append(n)
    check("碰撞体左右对称", not bad, str(bad or ""))
    names = [m.geom(g).name for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g]]
    check("碰撞体都以 _collision 结尾", len(names) == 23 and all(n.endswith("_collision") for n in names), f"{len(names)} 个")

    for sensor in ("imu", "lidar", "front_camera"):
        s, quat, want, got = params["sensors"][sensor], np.zeros(4), np.zeros(9), np.zeros(9)
        mujoco.mju_euler2Quat(quat, np.array(s["rpy"], float), "XYZ")
        mujoco.mju_quat2Mat(want, quat), mujoco.mju_quat2Mat(got, m.site(sensor).quat)
        check(f"XML 中 {sensor} 位姿正确", np.allclose(got, want, atol=1e-5) and np.allclose(m.site(sensor).pos, s["xyz"], atol=1e-6))
    b.set(np.tile([0.0, 0.9, -1.8], 4))
    hits = {tuple(sorted((m.geom(c.geom1).name, m.geom(c.geom2).name))) for c in b.d.contact if c.dist < 0}
    check("名义站姿没有自碰撞", not hits, str(hits or ""))


def compare(base: Robot, paths):
    print("\n名义站姿对比：整机质量、小腿加脚质量、髋/大腿/小腿关节处的杆件惯量（不含转子）")
    rows = [("本仓库", base)]
    for path in paths:
        try:
            rows.append((str(path), Robot(load(path))))
        except (ValueError, AssertionError, StopIteration) as err:
            print(f"- {path}: 无法对比（{str(err).splitlines()[0] if str(err) else '缺少浮动基座'}）")
    for name, robot in rows:
        mass, com, calf, link = robot.summary()
        print(f"- {name}\n    {mass:.4f} kg，质心 {np.round(com * 1e3, 1)} mm，小腿加脚 {calf:.4f} kg，"
              f"杆件惯量 {np.round(link, 5)}，关节范围{'一致' if np.allclose(robot.m.jnt_range[robot.jnt], base.m.jnt_range[base.jnt], atol=1e-3) else '不同'}")


if __name__ == "__main__":
    params = yaml.safe_load((ROOT / "params.yaml").read_text())
    urdf, xml = ROOT / "urdf/go2.urdf", ROOT / "xml/go2.xml"
    check_upstream()
    check_params(params, urdf)
    model = Robot(load(xml))
    check_mass(params, urdf, model)
    check_xml(params, Robot(load(urdf)), model)
    if sys.argv[1:]:
        compare(model, [Path(p).expanduser() for p in sys.argv[1:]])
    sys.exit(failed)
