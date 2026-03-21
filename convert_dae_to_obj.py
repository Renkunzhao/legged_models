#!/usr/bin/env python3

import argparse
import shutil
import subprocess
import sys
from pathlib import Path


SUPPORTED_BACKENDS = ("assimp", "meshlabserver")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Batch convert all DAE files in a directory tree to OBJ."
    )
    parser.add_argument(
        "-i",
        "--input-dir",
        required=True,
        type=Path,
        help="Directory containing .dae files. Scanned recursively.",
    )
    parser.add_argument(
        "-o",
        "--output-dir",
        required=True,
        type=Path,
        help="Directory where converted .obj files will be written.",
    )
    parser.add_argument(
        "-b",
        "--backend",
        choices=SUPPORTED_BACKENDS,
        default="assimp",
        help="Converter backend to use. Default: assimp.",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Overwrite existing output .obj files.",
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Show planned conversions without executing them.",
    )
    return parser.parse_args()


def ensure_backend_available(backend: str) -> None:
    if shutil.which(backend) is not None:
        return

    if backend == "assimp":
        message = (
            "Required backend 'assimp' was not found in PATH.\n"
            "Install it first, or rerun with '--backend meshlabserver' if MeshLab is installed."
        )
    else:
        message = (
            "Required backend 'meshlabserver' was not found in PATH.\n"
            "Install MeshLab first, or rerun with '--backend assimp' if Assimp is installed."
        )
    raise FileNotFoundError(message)


def build_command(backend: str, src: Path, dst: Path) -> list[str]:
    if backend == "assimp":
        return [backend, "export", str(src), str(dst)]
    return [backend, "-i", str(src), "-o", str(dst)]


def collect_dae_files(input_dir: Path) -> list[Path]:
    return sorted(path for path in input_dir.rglob("*") if path.is_file() and path.suffix.lower() == ".dae")


def convert_one(backend: str, src: Path, dst: Path, dry_run: bool) -> None:
    command = build_command(backend, src, dst)
    print(f"[convert] {src} -> {dst}")
    if dry_run:
        print(f"          {' '.join(command)}")
        return

    dst.parent.mkdir(parents=True, exist_ok=True)
    result = subprocess.run(command, capture_output=True, text=True)
    if result.returncode != 0:
        if dst.exists():
            dst.unlink()
        stderr = result.stderr.strip()
        stdout = result.stdout.strip()
        detail = stderr or stdout or "no tool output"
        raise RuntimeError(f"Conversion failed for {src}: {detail}")


def main() -> int:
    args = parse_args()
    input_dir = args.input_dir.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()

    if not input_dir.exists():
        print(f"Input directory does not exist: {input_dir}", file=sys.stderr)
        return 2
    if not input_dir.is_dir():
        print(f"Input path is not a directory: {input_dir}", file=sys.stderr)
        return 2

    ensure_backend_available(args.backend)

    dae_files = collect_dae_files(input_dir)
    if not dae_files:
        print(f"No .dae files found under: {input_dir}")
        return 0

    converted = 0
    skipped = 0
    failures = 0

    for src in dae_files:
        rel_path = src.relative_to(input_dir)
        dst = output_dir / rel_path.with_suffix(".obj")

        if dst.exists() and not args.overwrite:
            print(f"[skip]    {dst} already exists")
            skipped += 1
            continue

        try:
            convert_one(args.backend, src, dst, args.dry_run)
            converted += 1
        except Exception as exc:
            failures += 1
            print(f"[error]   {exc}", file=sys.stderr)

    print(
        f"Finished. converted={converted} skipped={skipped} failures={failures} "
        f"backend={args.backend} dry_run={args.dry_run}"
    )
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
