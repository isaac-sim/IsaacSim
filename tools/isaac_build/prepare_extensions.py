# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Prepare extension-owned USD schema resources."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
SCHEMA_PACKAGES = {
    "isaacsim.robot.schema": ("usd", "omni"),
    "isaacsim.robot_motion.schema": ("isaacsim",),
    "isaacsim.robot_setup.virtual_gantry_schema": ("isaacsim",),
}


def generate_schemas(repository_root: Path, configuration: str) -> None:
    """Generate codeless schemas with the same OpenUSD used by the application."""
    dependencies = repository_root / "_build" / "target-deps"
    python = dependencies / "python" / ("python.exe" if sys.platform == "win32" else "python3")
    usd_root = dependencies / "usd" / configuration
    generator = repository_root / "tools" / "isaac_build" / "generate_usd_schema.py"
    usd_generator = usd_root / "lib" / "python" / "pxr" / "Usd" / "usdGenSchema.py"
    if not usd_generator.is_file():
        raise RuntimeError(f"Kit OpenUSD schema generator is missing: {usd_generator}")
    environment = os.environ.copy()
    if sys.platform.startswith("linux"):
        python_library = str(python.parent / "lib")
        inherited = environment.get("LD_LIBRARY_PATH", "")
        environment["LD_LIBRARY_PATH"] = os.pathsep.join(path for path in (python_library, inherited) if path)
    for extension, packages in SCHEMA_PACKAGES.items():
        source = repository_root / "source" / "extensions" / extension
        target = repository_root / "_build" / "generated" / "usd-schemas" / configuration / extension
        files = sorted(
            path
            for package in packages
            for path in (source / package).rglob("*")
            if path.is_file() and "__pycache__" not in path.parts and path.suffix not in {".pyc", ".pyo"}
        )
        digest = hashlib.sha256(str(usd_root.resolve()).encode())
        digest.update(Path(__file__).read_bytes())
        for path in (repository_root / "deps" / "pip_schema_build.toml", generator, usd_generator, *files):
            digest.update(str(path.relative_to(repository_root)).encode())
            digest.update(path.read_bytes())
        fingerprint = digest.hexdigest()
        state = target / "schema-state.json"
        schemas = [path for path in files if path.suffix == ".usda"]
        outputs = [
            target / path.relative_to(source).parent / filename
            for path in schemas
            for filename in ("generatedSchema.usda", "plugInfo.json")
        ]
        try:
            current = json.loads(state.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            current = {}
        if current.get("fingerprint") == fingerprint and all(path.is_file() for path in outputs):
            continue
        if target.exists():
            shutil.rmtree(target)
        for package in packages:
            shutil.copytree(
                source / package, target / package, ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "*.pyo")
            )
        for schema in schemas:
            subprocess.run(
                [
                    str(python),
                    "-E",
                    "-s",
                    str(generator),
                    "--usd-root",
                    str(usd_root),
                    "--python-deps",
                    str(dependencies / "pip_schema_build"),
                    "--schema",
                    str(schema),
                    "--output",
                    str(target / schema.relative_to(source).parent),
                ],
                cwd=repository_root,
                env=environment,
                check=True,
            )
        state.write_text(json.dumps({"fingerprint": fingerprint}) + "\n", encoding="utf-8")


def main() -> None:
    """Prepare only the configurations requested by Repo Build."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", nargs="+", choices=("debug", "release"), default=["release"])
    args = parser.parse_args()
    for configuration in args.config:
        generate_schemas(REPOSITORY_ROOT, configuration)


if __name__ == "__main__":
    main()
