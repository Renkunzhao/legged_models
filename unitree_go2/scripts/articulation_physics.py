#!/usr/bin/env python3
"""Articulation physics loader + comparer for URDF and MuJoCo MJCF.

Design goal
- Parse *physical* properties only (mass, COM, inertia), ignoring all visual-only
  structure (meshes/materials/visual geoms).
- Provide a shared in-memory representation (Articulation) that can be created
  from a URDF or MJCF XML file.
- Provide a stable diff report useful for regression tests.

Notes on frames
- For each rigid body, we store:
  - mass
  - com_xyz: inertial origin position in the body/link frame
  - inertia_body: 3x3 inertia about COM, expressed in the body/link frame

URDF
- <inertial><origin xyz/rpy> describes inertial frame pose in link frame.
- <inertia ixx..izz> is expressed in the inertial frame.
- We rotate inertia into the link frame.

MJCF (MuJoCo)
- <inertial pos/quat diaginertia mass>
- diaginertia are principal moments in the inertial frame.
- quat is inertial frame orientation relative to body frame.
- We rotate inertia into the body frame.

This module is dependency-free (no numpy).
"""

from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple


Vec3 = Tuple[float, float, float]
Mat3 = Tuple[Tuple[float, float, float], Tuple[float, float, float], Tuple[float, float, float]]


@dataclass(frozen=True)
class RigidBodyPhysics:
    name: str
    mass: float
    com_xyz: Vec3
    inertia_body: Mat3  # inertia about COM, expressed in the body/link frame


@dataclass(frozen=True)
class JointPhysics:
    name: str
    joint_type: str
    parent: Optional[str]
    child: Optional[str]
    origin_xyz: Vec3
    origin_rpy: Vec3
    axis: Vec3
    limit_lower: Optional[float]
    limit_upper: Optional[float]
    limit_effort: Optional[float]
    limit_velocity: Optional[float]
    damping: Optional[float]
    friction: Optional[float]
    armature: Optional[float]
    actuator_ctrlrange: Optional[Tuple[float, float]]


@dataclass
class Articulation:
    bodies: Dict[str, RigidBodyPhysics]
    joints: Dict[str, JointPhysics]

    @staticmethod
    def from_file(path: Path) -> "Articulation":
        root = ET.parse(path).getroot()
        tag = root.tag
        if tag == "robot":
            return Articulation.from_urdf(path)
        if tag == "mujoco":
            return Articulation.from_mjcf(path)
        # Fallback by extension
        if path.suffix.lower() in {".urdf", ".xml"}:
            raise ValueError(f"Unrecognized root tag <{tag}> in {path}")
        raise ValueError(f"Unsupported file type: {path}")

    @staticmethod
    def from_urdf(path: Path) -> "Articulation":
        root = ET.parse(path).getroot()
        if root.tag != "robot":
            raise ValueError(f"Expected URDF <robot> root, got <{root.tag}> in {path}")

        bodies: Dict[str, RigidBodyPhysics] = {}
        for link_el in root.findall("link"):
            name = link_el.attrib.get("name")
            if not name:
                continue
            inertial_el = _child(link_el, "inertial")
            if inertial_el is None:
                bodies[name] = RigidBodyPhysics(
                    name=name,
                    mass=0.0,
                    com_xyz=(0.0, 0.0, 0.0),
                    inertia_body=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                )
                continue

            origin_el = _child(inertial_el, "origin")
            com_xyz = _parse_vec3(origin_el.attrib.get("xyz") if origin_el is not None else None, default=(0.0, 0.0, 0.0))
            rpy = _parse_vec3(origin_el.attrib.get("rpy") if origin_el is not None else None, default=(0.0, 0.0, 0.0))
            R_link_inertial = rpy_to_R(rpy)

            mass_el = _child(inertial_el, "mass")
            mass = float(mass_el.attrib.get("value", "0")) if mass_el is not None else 0.0

            inertia_el = _child(inertial_el, "inertia")
            if inertia_el is None:
                I_inertial = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
            else:
                ixx = float(inertia_el.attrib.get("ixx", "0"))
                ixy = float(inertia_el.attrib.get("ixy", "0"))
                ixz = float(inertia_el.attrib.get("ixz", "0"))
                iyy = float(inertia_el.attrib.get("iyy", "0"))
                iyz = float(inertia_el.attrib.get("iyz", "0"))
                izz = float(inertia_el.attrib.get("izz", "0"))
                I_inertial = ((ixx, ixy, ixz), (ixy, iyy, iyz), (ixz, iyz, izz))

            # Convert inertia from inertial frame -> link frame.
            # URDF origin rotation is inertial frame pose relative to link: R_link_inertial.
            # To express inertia in link frame (mapping inertial->link): I_link = R * I_inertial * R^T.
            I_link = mat_mul(mat_mul(R_link_inertial, I_inertial), mat_T(R_link_inertial))

            bodies[name] = RigidBodyPhysics(name=name, mass=mass, com_xyz=com_xyz, inertia_body=I_link)

        joints: Dict[str, JointPhysics] = {}
        for joint_el in root.findall("joint"):
            jname = joint_el.attrib.get("name")
            jtype = joint_el.attrib.get("type", "")
            if not jname:
                continue

            parent_el = joint_el.find("parent")
            child_el = joint_el.find("child")
            parent = parent_el.attrib.get("link") if parent_el is not None else None
            child = child_el.attrib.get("link") if child_el is not None else None

            origin_el = joint_el.find("origin")
            origin_xyz = _parse_vec3(origin_el.attrib.get("xyz") if origin_el is not None else None, default=(0.0, 0.0, 0.0))
            origin_rpy = _parse_vec3(origin_el.attrib.get("rpy") if origin_el is not None else None, default=(0.0, 0.0, 0.0))

            axis_el = joint_el.find("axis")
            axis = _parse_vec3(axis_el.attrib.get("xyz") if axis_el is not None else None, default=(0.0, 0.0, 0.0))

            limit_el = joint_el.find("limit")
            limit_lower = float(limit_el.attrib["lower"]) if (limit_el is not None and "lower" in limit_el.attrib) else None
            limit_upper = float(limit_el.attrib["upper"]) if (limit_el is not None and "upper" in limit_el.attrib) else None
            limit_effort = float(limit_el.attrib["effort"]) if (limit_el is not None and "effort" in limit_el.attrib) else None
            limit_velocity = float(limit_el.attrib["velocity"]) if (limit_el is not None and "velocity" in limit_el.attrib) else None

            dyn_el = joint_el.find("dynamics")
            damping = float(dyn_el.attrib["damping"]) if (dyn_el is not None and "damping" in dyn_el.attrib) else None
            friction = float(dyn_el.attrib["friction"]) if (dyn_el is not None and "friction" in dyn_el.attrib) else None

            joints[jname] = JointPhysics(
                name=jname,
                joint_type=jtype,
                parent=parent,
                child=child,
                origin_xyz=origin_xyz,
                origin_rpy=origin_rpy,
                axis=axis,
                limit_lower=limit_lower,
                limit_upper=limit_upper,
                limit_effort=limit_effort,
                limit_velocity=limit_velocity,
                damping=damping,
                friction=friction,
                armature=None,
                actuator_ctrlrange=None,
            )

        return Articulation(bodies=bodies, joints=joints)

    @staticmethod
    def from_mjcf(path: Path) -> "Articulation":
        root = ET.parse(path).getroot()
        if root.tag != "mujoco":
            raise ValueError(f"Expected MJCF <mujoco> root, got <{root.tag}> in {path}")

        worldbody = root.find("worldbody")
        if worldbody is None:
            raise ValueError(f"MJCF missing <worldbody>: {path}")

        bodies: Dict[str, RigidBodyPhysics] = {}
        joints: Dict[str, JointPhysics] = {}

        # Build default-class inheritance for joint and motor attributes.
        default_joint_by_class, default_motor_by_class = _parse_mjcf_defaults(root)
        motor_ctrlrange_by_joint = _parse_mjcf_actuators(root, default_motor_by_class)

        def visit_body(body_el: ET.Element, *, parent_name: Optional[str]) -> None:
            name = body_el.attrib.get("name")
            inertial_el = body_el.find("inertial")
            if name:
                if inertial_el is None:
                    bodies[name] = RigidBodyPhysics(
                        name=name,
                        mass=0.0,
                        com_xyz=(0.0, 0.0, 0.0),
                        inertia_body=((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
                    )
                else:
                    com_xyz = _parse_vec3(inertial_el.attrib.get("pos"), default=(0.0, 0.0, 0.0))
                    quat_wxyz = _parse_quat_wxyz(inertial_el.attrib.get("quat"), default=(1.0, 0.0, 0.0, 0.0))
                    # MuJoCo quat describes inertial frame orientation relative body.
                    # This rotation maps inertial->body.
                    R_inertial_to_body = quat_wxyz_to_R(quat_wxyz)

                    mass = float(inertial_el.attrib.get("mass", "0"))

                    diaginertia = _parse_vec3(inertial_el.attrib.get("diaginertia"), default=(0.0, 0.0, 0.0))
                    I_inertial = ((diaginertia[0], 0.0, 0.0), (0.0, diaginertia[1], 0.0), (0.0, 0.0, diaginertia[2]))

                    # Express inertia in body frame: I_body = R * I_inertial * R^T.
                    I_body = mat_mul(mat_mul(R_inertial_to_body, I_inertial), mat_T(R_inertial_to_body))

                    bodies[name] = RigidBodyPhysics(name=name, mass=mass, com_xyz=com_xyz, inertia_body=I_body)

                # MJCF joints: each <joint> inside this body connects parent body -> this body.
                # Use body's pos/quat as the relative transform for the joint origin (best-effort).
                body_pos = _parse_vec3(body_el.attrib.get("pos"), default=(0.0, 0.0, 0.0))
                body_quat = _parse_quat_wxyz(body_el.attrib.get("quat"), default=(1.0, 0.0, 0.0, 0.0))
                # Convert quat to rpy for reporting (not for inertia).
                body_rpy = quat_to_rpy(body_quat)

                body_childclass = body_el.attrib.get("childclass")
                for joint_el in body_el.findall("joint"):
                    jname = joint_el.attrib.get("name")
                    if not jname:
                        continue

                    jclass = joint_el.attrib.get("class") or body_childclass
                    defaults = default_joint_by_class.get(jclass, {}) if jclass else {}
                    attrs = dict(defaults)
                    attrs.update(joint_el.attrib)

                    axis = _parse_vec3(attrs.get("axis"), default=(0.0, 0.0, 0.0))
                    rng = attrs.get("range")
                    if rng is not None:
                        parts = rng.replace(",", " ").split()
                        if len(parts) != 2:
                            raise ValueError(f"Expected 2 floats for joint range, got {rng!r}")
                        limit_lower = float(parts[0])
                        limit_upper = float(parts[1])
                    else:
                        limit_lower = None
                        limit_upper = None

                    damping = float(attrs["damping"]) if "damping" in attrs else None
                    armature = float(attrs["armature"]) if "armature" in attrs else None
                    friction = float(attrs["frictionloss"]) if "frictionloss" in attrs else None

                    # MJCF doesn't directly encode URDF's velocity/effort limits on joints. Use actuator ctrlrange if available.
                    ctrl = motor_ctrlrange_by_joint.get(jname)

                    joints[jname] = JointPhysics(
                        name=jname,
                        joint_type=("revolute" if attrs.get("type", "hinge") in ("hinge", "") else attrs.get("type", "hinge")),
                        parent=parent_name,
                        child=name,
                        origin_xyz=_parse_vec3(attrs.get("pos"), default=body_pos),
                        origin_rpy=_parse_vec3(attrs.get("rpy"), default=body_rpy),
                        axis=axis,
                        limit_lower=limit_lower,
                        limit_upper=limit_upper,
                        limit_effort=None,
                        limit_velocity=None,
                        damping=damping,
                        friction=friction,
                        armature=armature,
                        actuator_ctrlrange=ctrl,
                    )

            for child in body_el.findall("body"):
                visit_body(child, parent_name=name)

        for top in worldbody.findall("body"):
            visit_body(top, parent_name=None)

        return Articulation(bodies=bodies, joints=joints)

    def total_mass(self) -> float:
        return sum(b.mass for b in self.bodies.values())

    def joint_count(self) -> int:
        return len(self.joints)

    def diff(
        self,
        other: "Articulation",
        *,
        abs_tol: float = 1e-9,
        rel_tol: float = 1e-8,
        body_tol: float = 1e-3,
        name_map: Optional[Dict[str, str]] = None,
        auto_name_hints: bool = True,
        ignore_missing: bool = False,
    ) -> Dict[str, Any]:
        """Diff this articulation vs another.

        name_map maps names in A -> names in B. It is applied to both bodies and joints.
        """

        name_map = dict(name_map or {})

        # Heuristic for common base naming mismatch.
        if auto_name_hints:
            if "base" in self.bodies and "base_link" in other.bodies and "base" not in name_map:
                name_map["base"] = "base_link"
            if "base_link" in self.bodies and "base" in other.bodies and "base_link" not in name_map:
                name_map["base_link"] = "base"

        def map_name(n: str) -> str:
            return name_map.get(n, n)

        def isclose(a: float, b: float) -> bool:
            return math.isclose(a, b, abs_tol=abs_tol, rel_tol=rel_tol)

        def body_close(a: float, b: float) -> bool:
            # Body mass/inertia are often exported with limited precision.
            # Use a pure absolute threshold so we only report meaningful changes.
            return abs(a - b) <= body_tol

        diffs_by_body: Dict[str, List[Dict[str, Any]]] = {}

        all_self = sorted(self.bodies.keys())
        matched_other_names = set()

        for self_name in all_self:
            other_name = map_name(self_name)
            sb = self.bodies.get(self_name)
            ob = other.bodies.get(other_name)

            if sb is None:
                continue

            if ob is None:
                if not ignore_missing:
                    diffs_by_body[self_name] = [{"field": "missing_in_other", "self": self_name, "other": other_name}]
                continue
            matched_other_names.add(other_name)

            d: List[Dict[str, Any]] = []
            if not body_close(sb.mass, ob.mass):
                d.append({"field": "mass", "a": sb.mass, "b": ob.mass, "delta": ob.mass - sb.mass})

            for i, (av, bv) in enumerate(zip(sb.com_xyz, ob.com_xyz)):
                if not isclose(av, bv):
                    d.append({"field": f"com_xyz[{i}]", "a": av, "b": bv, "delta": bv - av})

            for r in range(3):
                for c in range(3):
                    av = sb.inertia_body[r][c]
                    bv = ob.inertia_body[r][c]
                    if not body_close(av, bv):
                        d.append({"field": f"inertia_body[{r},{c}]", "a": av, "b": bv, "delta": bv - av})

            if d:
                diffs_by_body[self_name] = d

        if not ignore_missing:
            # Bodies present in other but not self (after mapping) – report.
            for other_name in sorted(other.bodies.keys()):
                if other_name in matched_other_names:
                    continue
                # If the other_name is a target of mapping, don't double-report.
                if other_name in set(name_map.values()):
                    continue
                if other_name not in self.bodies:
                    diffs_by_body[f"(other-only){other_name}"] = [{"field": "missing_in_self", "self": None, "other": other_name}]

        # ---- joint diffs ----
        diffs_by_joint: Dict[str, List[Dict[str, Any]]] = {}
        all_self_joints = sorted(self.joints.keys())
        matched_other_joints = set()

        def vec_diff(label: str, a: Vec3, b: Vec3, out: List[Dict[str, Any]]) -> None:
            for i, (av, bv) in enumerate(zip(a, b)):
                if not isclose(av, bv):
                    out.append({"field": f"{label}[{i}]", "a": av, "b": bv, "delta": bv - av})

        for jn in all_self_joints:
            on = map_name(jn)
            aj = self.joints.get(jn)
            bj = other.joints.get(on)
            if aj is None:
                continue
            if bj is None:
                if not ignore_missing:
                    diffs_by_joint[jn] = [{"field": "missing_in_other", "self": jn, "other": on}]
                continue
            matched_other_joints.add(on)

            d: List[Dict[str, Any]] = []
            if aj.joint_type != bj.joint_type:
                d.append({"field": "joint_type", "a": aj.joint_type, "b": bj.joint_type})

            # Parent/child names can differ between URDF and MJCF; compare if both non-null.
            if aj.parent is not None and bj.parent is not None:
                if map_name(aj.parent) != bj.parent:
                    d.append({"field": "parent", "a": aj.parent, "b": bj.parent})
            if aj.child is not None and bj.child is not None:
                if map_name(aj.child) != bj.child:
                    d.append({"field": "child", "a": aj.child, "b": bj.child})

            vec_diff("origin_xyz", aj.origin_xyz, bj.origin_xyz, d)
            vec_diff("origin_rpy", aj.origin_rpy, bj.origin_rpy, d)
            vec_diff("axis", aj.axis, bj.axis, d)

            for field in ["limit_lower", "limit_upper", "limit_effort", "limit_velocity", "damping", "friction", "armature"]:
                av = getattr(aj, field)
                bv = getattr(bj, field)

                # Special-case effort: MJCF often encodes torque limit via motor ctrlrange.
                if field == "limit_effort" and (av is None) != (bv is None):
                    # If A lacks effort but has ctrlrange and B has effort, compare those.
                    if av is None and aj.actuator_ctrlrange is not None and bv is not None:
                        eff = max(abs(aj.actuator_ctrlrange[0]), abs(aj.actuator_ctrlrange[1]))
                        # If matches, suppress diff; if not, also suppress the missing-effort diff
                        # and let actuator_vs_effort report the mismatch.
                        continue
                    # If B lacks effort but has ctrlrange and A has effort, compare those.
                    if bv is None and bj.actuator_ctrlrange is not None and av is not None:
                        eff = max(abs(bj.actuator_ctrlrange[0]), abs(bj.actuator_ctrlrange[1]))
                        continue

                if av is None and bv is None:
                    continue
                if (av is None) != (bv is None):
                    d.append({"field": field, "a": av, "b": bv})
                    continue
                if av is not None and bv is not None and not isclose(float(av), float(bv)):
                    d.append({"field": field, "a": float(av), "b": float(bv), "delta": float(bv) - float(av)})

            # Actuator handling:
            # - MJCF motors provide ctrlrange; URDF often provides effort in <limit>.
            # - If only one side has ctrlrange but the other has effort, compare max(|ctrl|) to effort and suppress
            #   the ctrlrange presence diff when they match.
            if aj.actuator_ctrlrange is None and bj.actuator_ctrlrange is None:
                pass
            elif aj.actuator_ctrlrange is not None and bj.actuator_ctrlrange is None:
                if bj.limit_effort is not None:
                    eff = max(abs(aj.actuator_ctrlrange[0]), abs(aj.actuator_ctrlrange[1]))
                    if not isclose(eff, float(bj.limit_effort)):
                        d.append({"field": "actuator_vs_effort", "a": eff, "b": float(bj.limit_effort), "delta": float(bj.limit_effort) - eff})
                else:
                    d.append({"field": "actuator_ctrlrange", "a": aj.actuator_ctrlrange, "b": None})
            elif aj.actuator_ctrlrange is None and bj.actuator_ctrlrange is not None:
                if aj.limit_effort is not None:
                    eff = max(abs(bj.actuator_ctrlrange[0]), abs(bj.actuator_ctrlrange[1]))
                    if not isclose(float(aj.limit_effort), eff):
                        d.append({"field": "actuator_vs_effort", "a": float(aj.limit_effort), "b": eff, "delta": eff - float(aj.limit_effort)})
                else:
                    d.append({"field": "actuator_ctrlrange", "a": None, "b": bj.actuator_ctrlrange})
            else:
                assert aj.actuator_ctrlrange is not None and bj.actuator_ctrlrange is not None
                if not (isclose(aj.actuator_ctrlrange[0], bj.actuator_ctrlrange[0]) and isclose(aj.actuator_ctrlrange[1], bj.actuator_ctrlrange[1])):
                    d.append({"field": "actuator_ctrlrange[0]", "a": aj.actuator_ctrlrange[0], "b": bj.actuator_ctrlrange[0], "delta": bj.actuator_ctrlrange[0] - aj.actuator_ctrlrange[0]})
                    d.append({"field": "actuator_ctrlrange[1]", "a": aj.actuator_ctrlrange[1], "b": bj.actuator_ctrlrange[1], "delta": bj.actuator_ctrlrange[1] - aj.actuator_ctrlrange[1]})

            if d:
                diffs_by_joint[jn] = d

        if not ignore_missing:
            for on in sorted(other.joints.keys()):
                if on in matched_other_joints:
                    continue
                if on in set(name_map.values()):
                    continue
                if on not in self.joints:
                    diffs_by_joint[f"(other-only){on}"] = [{"field": "missing_in_self", "self": None, "other": on}]

        return {
            "summary": {
                "self_body_count": len(self.bodies),
                "other_body_count": len(other.bodies),
                "self_joint_count": len(self.joints),
                "other_joint_count": len(other.joints),
                "self_total_mass": self.total_mass(),
                "other_total_mass": other.total_mass(),
                "total_mass_delta": other.total_mass() - self.total_mass(),
                "diff_body_count": len([k for k, v in diffs_by_body.items() if v]),
                "diff_joint_count": len([k for k, v in diffs_by_joint.items() if v]),
                "abs_tol": abs_tol,
                "rel_tol": rel_tol,
                "body_tol": body_tol,
                "ignore_missing": ignore_missing,
                "auto_name_hints": auto_name_hints,
                "name_map": name_map,
            },
            "diffs_by_body": diffs_by_body,
            "diffs_by_joint": diffs_by_joint,
        }


def _child(el: ET.Element, tag: str) -> Optional[ET.Element]:
    for c in el:
        if c.tag == tag:
            return c
    return None


def _parse_vec3(s: Optional[str], *, default: Vec3) -> Vec3:
    if s is None:
        return default
    parts = s.replace(",", " ").split()
    if len(parts) != 3:
        raise ValueError(f"Expected 3 floats, got {len(parts)} from {s!r}")
    return (float(parts[0]), float(parts[1]), float(parts[2]))


def _parse_quat_wxyz(s: Optional[str], *, default: Tuple[float, float, float, float]) -> Tuple[float, float, float, float]:
    if s is None:
        return default
    parts = s.replace(",", " ").split()
    if len(parts) != 4:
        raise ValueError(f"Expected 4 floats, got {len(parts)} from {s!r}")
    return (float(parts[0]), float(parts[1]), float(parts[2]), float(parts[3]))


def rpy_to_R(rpy: Vec3) -> Mat3:
    roll, pitch, yaw = rpy
    cr = math.cos(roll)
    sr = math.sin(roll)
    cp = math.cos(pitch)
    sp = math.sin(pitch)
    cy = math.cos(yaw)
    sy = math.sin(yaw)

    # R = Rz(yaw) * Ry(pitch) * Rx(roll)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp, cp * sr, cp * cr),
    )


def quat_wxyz_to_R(q: Tuple[float, float, float, float]) -> Mat3:
    w, x, y, z = q
    # Normalize defensively
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0.0:
        return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    w, x, y, z = (w / n, x / n, y / n, z / n)

    xx = x * x
    yy = y * y
    zz = z * z
    xy = x * y
    xz = x * z
    yz = y * z
    wx = w * x
    wy = w * y
    wz = w * z

    return (
        (1.0 - 2.0 * (yy + zz), 2.0 * (xy - wz), 2.0 * (xz + wy)),
        (2.0 * (xy + wz), 1.0 - 2.0 * (xx + zz), 2.0 * (yz - wx)),
        (2.0 * (xz - wy), 2.0 * (yz + wx), 1.0 - 2.0 * (xx + yy)),
    )


def quat_to_rpy(q: Tuple[float, float, float, float]) -> Vec3:
    # Best-effort conversion; returned angles are in radians.
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n == 0.0:
        return (0.0, 0.0, 0.0)
    w, x, y, z = (w / n, x / n, y / n, z / n)

    # roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)

    # yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return (roll, pitch, yaw)


def _parse_mjcf_defaults(root: ET.Element) -> Tuple[Dict[str, Dict[str, str]], Dict[str, Dict[str, str]]]:
    """Parse MJCF <default> tree into per-class joint/motor default attributes.

    Returns:
      joint_defaults_by_class, motor_defaults_by_class
    """

    top = root.find("default")
    joint_by_class: Dict[str, Dict[str, str]] = {}
    motor_by_class: Dict[str, Dict[str, str]] = {}

    def merge(a: Dict[str, str], b: Dict[str, str]) -> Dict[str, str]:
        out = dict(a)
        out.update(b)
        return out

    def visit(default_el: ET.Element, inherited_joint: Dict[str, str], inherited_motor: Dict[str, str]) -> None:
        class_name = default_el.attrib.get("class")

        joint_el = default_el.find("joint")
        motor_el = default_el.find("motor")

        this_joint = inherited_joint
        this_motor = inherited_motor

        if joint_el is not None:
            this_joint = merge(this_joint, joint_el.attrib)
        if motor_el is not None:
            this_motor = merge(this_motor, motor_el.attrib)

        if class_name:
            joint_by_class[class_name] = dict(this_joint)
            motor_by_class[class_name] = dict(this_motor)

        for child in default_el.findall("default"):
            visit(child, this_joint, this_motor)

    if top is None:
        return joint_by_class, motor_by_class

    # The top <default> may not have a class; visit its nested defaults.
    visit(top, {}, {})
    return joint_by_class, motor_by_class


def _parse_mjcf_actuators(
    root: ET.Element,
    motor_defaults_by_class: Dict[str, Dict[str, str]],
) -> Dict[str, Tuple[float, float]]:
    actuator = root.find("actuator")
    out: Dict[str, Tuple[float, float]] = {}
    if actuator is None:
        return out
    for motor in actuator.findall("motor"):
        joint = motor.attrib.get("joint")
        if not joint:
            continue
        mclass = motor.attrib.get("class")
        attrs: Dict[str, str] = {}
        if mclass and mclass in motor_defaults_by_class:
            attrs.update(motor_defaults_by_class[mclass])
        attrs.update(motor.attrib)

        ctrl = attrs.get("ctrlrange")
        if ctrl is None:
            continue
        parts = ctrl.replace(",", " ").split()
        if len(parts) != 2:
            continue
        out[joint] = (float(parts[0]), float(parts[1]))
    return out


def mat_T(A: Mat3) -> Mat3:
    return (
        (A[0][0], A[1][0], A[2][0]),
        (A[0][1], A[1][1], A[2][1]),
        (A[0][2], A[1][2], A[2][2]),
    )


def mat_mul(A: Mat3, B: Mat3) -> Mat3:
    def dot_row_col(r: int, c: int) -> float:
        return A[r][0] * B[0][c] + A[r][1] * B[1][c] + A[r][2] * B[2][c]

    return (
        (dot_row_col(0, 0), dot_row_col(0, 1), dot_row_col(0, 2)),
        (dot_row_col(1, 0), dot_row_col(1, 1), dot_row_col(1, 2)),
        (dot_row_col(2, 0), dot_row_col(2, 1), dot_row_col(2, 2)),
    )


def write_json(path: Path, obj: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(obj, indent=2, sort_keys=True))
