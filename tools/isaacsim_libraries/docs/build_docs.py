# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Build library documentation with public Doxygen and Sphinx packages."""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

from tools.isaacsim_libraries.docs import isaacsim_libraries as inputs
from tools.isaacsim_libraries.docs.incremental import capture_source_state
from tools.isaacsim_libraries.docs.isaacsim_libraries_versions import OUTPUT_ROOT

CONFIG_ROOT = Path(__file__).resolve().parent


def build_environment() -> dict[str, str]:
    """Prepare staged library imports and native runtime paths.

    Returns:
        Environment for the Sphinx process.
    """
    stage = inputs.STAGING_PREFIX
    python_paths = [
        inputs.REPOSITORY_ROOT,
        stage / "python",
        stage / "dependencies/lib/python",
        stage / "dependencies/python",
        stage / "lib/third-party-schemas",
        # `PYTHONPATH` does not process the staged Pinocchio dependency's `cmeel.pth`.
        *sorted((stage / "dependencies/python").glob("cmeel.prefix/lib/python*/site-packages")),
    ]
    environment = os.environ.copy()
    environment.pop("PYTHONHOME", None)
    environment["PYTHONPATH"] = os.pathsep.join(str(path) for path in python_paths)
    library_paths = [
        stage / "lib",
        stage / "python/isaacsim/lib",
        stage / "dependencies/lib",
        Path(sys.prefix) / "lib",
        inputs.PIXI_BUILD_PREFIX / "lib",
    ]
    environment["LD_LIBRARY_PATH"] = os.pathsep.join(str(path) for path in library_paths)
    return environment


def build_parser() -> argparse.ArgumentParser:
    """Describe full and incremental documentation builds.

    Returns:
        Argument parser.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--no-build", action="store_true", help="Restage an existing library build and regenerate docs.")
    mode.add_argument(
        "--sphinx-only",
        action="store_true",
        help="Refresh authored pages using staged libraries, catalogs, and Doxygen XML.",
    )
    parser.add_argument("--jobs", default="auto", help="Sphinx worker count (default: auto).")
    parser.add_argument(
        "--allow-warnings", action="store_true", help="Report Sphinx warnings without failing the build."
    )
    parser.add_argument(
        "--linkcheck",
        action="store_true",
        help="Check external links instead of rendering HTML; broken links fail the command.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    """Prepare library inputs, generate native API XML, and render HTML.

    Args:
        argv: Command arguments; defaults to process arguments.

    Returns:
        Zero on success, nonzero when preparation or rendering fails.
    """  # noqa: DOC501
    args = build_parser().parse_args(argv)
    try:
        capture_source_state(inputs.SOURCE_ROOT)
        if not args.sphinx_only:
            inputs.prepare(build_libraries=not args.no_build)
            catalog = json.loads(inputs.LIBRARY_CATALOG.read_text(encoding="utf-8"))
            if any(
                "export_macro" not in module
                for distribution in catalog["distributions"]
                if distribution.get("complete")
                for module in distribution["modules"]
            ):
                raise RuntimeError("Outdated documentation catalog. Run ./tools/build_docs.sh to regenerate it.")
            macros = sorted(
                {
                    module["export_macro"]
                    for distribution in catalog["distributions"]
                    if distribution.get("complete")
                    for module in distribution["modules"]
                    if module.get("export_macro")
                }
            )
            configuration = (
                (CONFIG_ROOT / "Doxyfile.in")
                .read_text(encoding="utf-8")
                .format(
                    build=inputs.BUILD_ROOT,
                    export_macros="\n".join(f'PREDEFINED += "{macro}="' for macro in macros),
                )
            )
            doxyfile = inputs.BUILD_ROOT / "Doxyfile"
            doxyfile.write_text(configuration, encoding="utf-8")
            subprocess.run(["doxygen", str(doxyfile)], cwd=inputs.REPOSITORY_ROOT, check=True)
        for required in (
            inputs.SOURCE_ROOT / "index.rst",
            inputs.STAGING_PREFIX / "python",
            inputs.BUILD_ROOT / "doxygen/xml/index.xml",
        ):
            if not required.exists():
                raise RuntimeError(f"Missing documentation input: {required}. Run ./tools/build_docs.sh first.")
        if args.sphinx_only:
            inputs.generate_site(
                inputs.REPOSITORY_ROOT,
                inputs.AUTHORED_ROOT,
                inputs.SOURCE_ROOT,
                inputs.LIBRARY_CATALOG,
                inputs.EXAMPLE_CATALOG,
                inputs.STAGING_PREFIX / "share/isaacsim/packages",
            )
        native = inputs.SOURCE_ROOT / "native-api"
        if native.is_symlink():
            native.unlink()
        elif native.exists():
            shutil.rmtree(native)
        # The link check keeps its own output and cache so it never replaces rendered pages.
        output = inputs.BUILD_ROOT / "linkcheck" if args.linkcheck else OUTPUT_ROOT
        doctrees = inputs.BUILD_ROOT / ("linkcheck-doctrees" if args.linkcheck else "doctrees")
        if not args.sphinx_only and not args.linkcheck and OUTPUT_ROOT.exists():
            shutil.rmtree(OUTPUT_ROOT)
        command = [
            sys.executable,
            "-m",
            "sphinx",
            "-b",
            "linkcheck" if args.linkcheck else "html",
            "-j",
            args.jobs,
            "-c",
            str(CONFIG_ROOT),
            "-d",
            str(doctrees),
            "-w",
            str(inputs.BUILD_ROOT / ("linkcheck_warnings.txt" if args.linkcheck else "sphinx_warnings.txt")),
            "--keep-going",
        ]
        # Sphinx reports each broken link as a warning and exits nonzero itself; the
        # regular build already rejects every other warning.
        if not args.allow_warnings and not args.linkcheck:
            command.append("-W")
        command.extend([str(inputs.SOURCE_ROOT), str(output)])
        result = subprocess.run(command, cwd=inputs.REPOSITORY_ROOT, env=build_environment(), check=False).returncode
        # Sphinx caches doctrees even when warnings fail the build. Do not let a
        # later incremental run skip those warnings or inherit diagnostic output.
        if result or args.allow_warnings:
            shutil.rmtree(doctrees, ignore_errors=True)
        return result
    except (OSError, RuntimeError, subprocess.CalledProcessError) as error:
        print(f"Documentation build failed: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
