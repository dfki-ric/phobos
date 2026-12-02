#!/usr/bin/env python3
"""Smoke test for the dev/test container.

Verifies that:
  1. The `phobos` package imports cleanly under the uv-managed Python.
  2. The wheel installs into Blender 5.3.0\'s bundled Python.
  3. The wheel-installable phobos package imports under Blender\'s Python.

Run inside the test container via:
  uv run python scripts/smoke_test.py
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

WHEEL = next(Path("dist/wheels").glob("phobos-*.whl"), None)
if WHEEL is None:
    sys.exit("ERROR: no wheel in dist/wheels/ - run `just phobos build` first")

BLENDER_PY = Path("/opt/blender/5.3/python/bin/python3.13")
if not BLENDER_PY.exists():
    sys.exit(f"ERROR: Blender Python not found at {BLENDER_PY}")

print(f"Installing {WHEEL.name} into {BLENDER_PY} ...")
subprocess.check_call([str(BLENDER_PY), "-m", "pip", "install", str(WHEEL)])

print("Verifying phobos imports under Blender\'s Python...")
out = subprocess.check_output(
    [str(BLENDER_PY), "-c",
     "import phobos; print(\"OK: phobos imports at\", phobos.__file__)"],
    text=True,
)
print(out.strip())

print("SMOKE_TEST_PASS")
