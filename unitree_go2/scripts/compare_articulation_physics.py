#!/usr/bin/env python3
"""CLI wrapper to compare physics between two articulations (URDF or MJCF).

Examples:
  python3 scripts/compare_articulation_physics.py --a path/to/a.urdf --b path/to/b.xml
  python3 scripts/compare_articulation_physics.py --a a.xml --b b.urdf --json_out /tmp/diff.json

For common naming mismatches (e.g., base vs base_link), we apply small heuristics;
use --name_map_json to force explicit mapping.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

from articulation_physics import Articulation, write_json


def _format_float(x: float) -> str:
    if x == 0.0:
        return "0"
    ax = abs(x)
    if ax < 1e-3 or ax >= 1e4:
        return f"{x:.6g}"
    return f"{x:.6f}".rstrip("0").rstrip(".")


def print_report(report: Dict[str, Any], *, max_bodies: int) -> None:
    s = report["summary"]
    print("=== Articulation inertial comparison (URDF/MJCF) ===")
    print(f"bodies: a={s['self_body_count']} b={s['other_body_count']}")
    print(f"joints: a={s['self_joint_count']} b={s['other_joint_count']}")
    print(
        "total_mass: "
        f"a={_format_float(s['self_total_mass'])}  "
        f"b={_format_float(s['other_total_mass'])}  "
        f"delta={_format_float(s['total_mass_delta'])}"
    )
    print(
        f"diff_bodies: {s['diff_body_count']}  diff_joints: {s['diff_joint_count']} "
        f"(body_tol={s.get('body_tol')}, abs_tol={s['abs_tol']}, rel_tol={s['rel_tol']})"
    )

    diffs_by_body: Dict[str, List[Dict[str, Any]]] = report.get("diffs_by_body", {})
    diffs_by_joint: Dict[str, List[Dict[str, Any]]] = report.get("diffs_by_joint", {})
    if not diffs_by_body and not diffs_by_joint:
        print("No differences found.")
        return

    shown = 0
    if diffs_by_body:
        print("\n--- Body diffs ---")
    for name in sorted(diffs_by_body.keys()):
        shown += 1
        if shown > max_bodies:
            remaining = len(diffs_by_body) - max_bodies
            print(f"... ({remaining} more bodies differ; use --max_bodies to show more)")
            break
        print(f"\n[{name}]")
        for d in diffs_by_body[name]:
            field = d.get("field")
            if "delta" in d:
                print(f"- {field}: a={_format_float(d['a'])} b={_format_float(d['b'])} delta={_format_float(d['delta'])}")
            else:
                print(f"- {field}: {d}")

    if diffs_by_joint:
        print("\n--- Joint diffs ---")
        shown_j = 0
        for name in sorted(diffs_by_joint.keys()):
            shown_j += 1
            if shown_j > max_bodies:
                remaining = len(diffs_by_joint) - max_bodies
                print(f"... ({remaining} more joints differ; use --max_bodies to show more)")
                break
            print(f"\n[{name}]")
            for d in diffs_by_joint[name]:
                field = d.get("field")
                if "delta" in d and isinstance(d.get("a"), (int, float)) and isinstance(d.get("b"), (int, float)):
                    print(f"- {field}: a={_format_float(d['a'])} b={_format_float(d['b'])} delta={_format_float(d['delta'])}")
                else:
                    print(f"- {field}: {d}")


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Compare physical (inertial) properties between URDF and/or MJCF.")
    p.add_argument("--a", required=True, help="Path to URDF or MJCF XML")
    p.add_argument("--b", required=True, help="Path to URDF or MJCF XML")
    p.add_argument("--body_tol", type=float, default=1e-3, help="Absolute threshold for reporting body mass/inertia diffs")
    p.add_argument("--abs_tol", type=float, default=1e-9)
    p.add_argument("--rel_tol", type=float, default=1e-8)
    p.add_argument("--ignore_missing", action="store_true", help="Ignore missing bodies on either side")
    p.add_argument("--no_auto_name_hints", action="store_true", help="Disable base/base_link heuristic mapping")
    p.add_argument("--name_map_json", default=None, help="Optional JSON file mapping names in A -> names in B")
    p.add_argument("--json_out", default=None, help="Write full report JSON to this path")
    p.add_argument("--max_bodies", type=int, default=50)
    return p


def main(argv: List[str]) -> int:
    args = build_parser().parse_args(argv)

    a_path = Path(args.a)
    b_path = Path(args.b)
    if not a_path.exists():
        print(f"ERROR: --a not found: {a_path}", file=sys.stderr)
        return 2
    if not b_path.exists():
        print(f"ERROR: --b not found: {b_path}", file=sys.stderr)
        return 2

    name_map: Optional[Dict[str, str]] = None
    if args.name_map_json:
        p = Path(args.name_map_json)
        name_map = json.loads(p.read_text())
        if not isinstance(name_map, dict):
            raise ValueError("--name_map_json must contain a JSON object")

    try:
        A = Articulation.from_file(a_path)
        B = Articulation.from_file(b_path)
    except Exception as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2

    report = A.diff(
        B,
        body_tol=float(args.body_tol),
        abs_tol=float(args.abs_tol),
        rel_tol=float(args.rel_tol),
        name_map=name_map,
        auto_name_hints=(not bool(args.no_auto_name_hints)),
        ignore_missing=bool(args.ignore_missing),
    )

    if args.json_out:
        write_json(Path(args.json_out), report)

    print_report(report, max_bodies=int(args.max_bodies))
    return 0 if report["summary"]["diff_body_count"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
