#!/usr/bin/env python3
"""Build a Blender 4.2+ extension zip for Phobos.

Pipeline:
  1. `uv build --wheel --out-dir dist/wheels/` (or `python -m build`
     if uv is not available).
  2. Stage the extension directory layout Blender expects under
     extensions/user_default/<id>/:
         blender_manifest.toml
         wheels/phobos-<version>-py3-none-any.whl
         __init__.py        # entry stub: from phobos import register
         README.md
         LICENSE
  3. Zip the staged tree to dist/<id>.zip.

The legacy `install_requirements.py` and `Makefile install:` paths
remain untouched - this script is an opt-in alternative for users on
Blender 4.2+ who want the modern Extensions manager workflow.

Usage:
    uv run python build_extension.py
    uv run python build_extension.py --ensure-cp311   # pin to 3.11
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
EXT_ID = "phobos"
WHEEL_NAME_GLOB = f"{EXT_ID}-*-py3-none-any.whl"


def run(cmd, **kw):
    """Run a subprocess with streaming output."""
    print(f"\n>>> {' '.join(cmd)}", flush=True)
    subprocess.check_call(cmd, **kw)


def build_wheel(out_dir, python_pin):
    """Build the phobos wheel into out_dir. Returns the wheel path."""
    out_dir.mkdir(parents=True, exist_ok=True)
    if shutil.which("uv"):
        cmd = ["uv", "build", "--wheel", "--out-dir", str(out_dir)]
        if python_pin:
            cmd += ["--python", python_pin]
        run(cmd, cwd=str(ROOT))
    else:
        run([sys.executable, "-m", "build", "--wheel", "--outdir", str(out_dir)],
            cwd=str(ROOT))
    wheels = sorted(out_dir.glob(WHEEL_NAME_GLOB))
    if not wheels:
        sys.exit(f"ERROR: no wheel matching {WHEEL_NAME_GLOB} in {out_dir}")
    return wheels[-1]  # newest


def stage_extension(stage_dir, wheel):
    """Stage the extension tree under stage_dir/blender-extension/."""
    ext_dir = stage_dir / "blender-extension"
    if ext_dir.exists():
        shutil.rmtree(ext_dir)
    ext_dir.mkdir(parents=True)

    # Manifest
    shutil.copy(ROOT / "blender_manifest.toml", ext_dir / "blender_manifest.toml")

    # Wheels subdir (referenced by blender_manifest.toml wheels[])
    wheels_dir = ext_dir / "wheels"
    wheels_dir.mkdir()
    shutil.copy(wheel, wheels_dir / wheel.name)

    # Entry stub: import the package and call its register() / unregister().
    (ext_dir / "__init__.py").write_text(
        '''"""Phobos Blender extension entry stub.

This stub imports the phobos package (installed via the bundled
wheel) and delegates register/unregister to it. The real
registration logic lives in phobos/__init__.py inside the wheel.
"""
from phobos import register, unregister

bl_info = {
    "name": "Phobos",
    "blender": (4, 2, 0),
}
'''
    )

    # README + LICENSE
    for name in ("README.md", "LICENSE"):
        src = ROOT / name
        if src.exists():
            shutil.copy(src, ext_dir / name)


def zip_extension(stage_dir, out_zip):
    """Zip the staged extension tree into out_zip."""
    if out_zip.exists():
        out_zip.unlink()
    with zipfile.ZipFile(out_zip, "w", zipfile.ZIP_DEFLATED) as zf:
        for path in (stage_dir / "blender-extension").rglob("*"):
            arc = path.relative_to(stage_dir)
            zf.write(path, arc)
    return out_zip


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ensure-cp311", action="store_true",
        help="Pin wheel build to Python 3.11.",
    )
    parser.add_argument("--out-dir", default=str(ROOT / "dist"),
                        help="Where to put the final extension zip.")
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    wheels_dir = out_dir / "wheels"
    stage_dir = out_dir / "_stage"

    wheel = build_wheel(wheels_dir, "3.11" if args.ensure_cp311 else None)
    stage_extension(stage_dir, wheel)
    zip_path = zip_extension(stage_dir, out_dir / f"{EXT_ID}.zip")

    print(f"\nBuilt: {zip_path}  ({zip_path.stat().st_size // 1024} KB)")
    print(f"Wheel: {wheel.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
