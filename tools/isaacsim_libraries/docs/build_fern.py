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

"""Build all Isaac Sim guides, examples, applications, and APIs for Fern."""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

from tools.isaacsim_libraries.docs import build_docs

ROOT = Path(__file__).resolve().parents[3]
FERN = ROOT / "fern"


def render(output: Path) -> int:
    """Run the Fern builder in the staged runtime environment."""
    from sphinx.application import Sphinx
    from sphinx.config import Config

    config = Config.read(build_docs.CONFIG_ROOT)
    app = Sphinx(
        srcdir=build_docs.inputs.SOURCE_ROOT,
        confdir=build_docs.CONFIG_ROOT,
        outdir=output,
        doctreedir=build_docs.inputs.BUILD_ROOT / "fern-doctrees",
        buildername="fern",
        confoverrides={
            "extensions": [
                *config.extensions,
                "tools.isaacsim_libraries.docs.fern_builder",
            ]
        },
        warningiserror=True,
        # Exhale regenerates native sources during builder initialization. Reusing
        # its cached C++ domain can retain stale parent-symbol identities.
        freshenv=True,
        parallel=1,
        keep_going=True,
    )
    app.build(force_all=True)
    if app.statuscode:
        shutil.rmtree(build_docs.inputs.BUILD_ROOT / "fern-doctrees", ignore_errors=True)
    return app.statuscode


def main(argv: list[str] | None = None) -> int:
    """Prepare current documentation, then replace the served Fern site after successful validation.

    Args:
        argv: Command-line arguments; defaults to ``sys.argv[1:]``.

    Returns:
        Zero on success, otherwise the failing build or render exit code.

    Raises:
        RuntimeError: The pending export directory or existing site output is a symlink.
        subprocess.CalledProcessError: Fern rejected the generated site; the previous site is restored.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--no-build",
        action="store_true",
        help="Restage the existing native build before exporting.",
    )
    mode.add_argument(
        "--sphinx-only",
        action="store_true",
        help="Reuse prepared runtime inputs for guide-only edits.",
    )
    parser.add_argument("--jobs", default="auto", help="Worker count for the canonical source build.")
    parser.add_argument("--render", type=Path, help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    if args.render:
        return render(args.render)
    recover_site()
    prepare_args = ["--jobs", args.jobs]
    if args.no_build:
        prepare_args.append("--no-build")
    if args.sphinx_only:
        prepare_args.append("--sphinx-only")
    result = build_docs.main(prepare_args)
    if result:
        return result
    pending = FERN / ".site-pending"
    if pending.is_symlink():
        raise RuntimeError(f"Refusing to replace a symlink: {pending}")
    shutil.rmtree(pending, ignore_errors=True)
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "tools.isaacsim_libraries.docs.build_fern",
            "--render",
            str(pending),
        ],
        cwd=ROOT,
        env=build_docs.build_environment(),
        check=False,
    ).returncode
    if result:
        return result
    return install_site(pending)


def recover_site() -> None:
    """Restore an interrupted installation before starting another replacement.

    Raises:
        RuntimeError: The site, its backup, or the recovery record is a symlink.
    """
    previous = FERN / ".site-previous"
    record = FERN / ".site-previous.json"
    destination = FERN / "site"
    if any(path.is_symlink() for path in (previous, record, destination)):
        raise RuntimeError("Refusing to replace symlinked Fern output")
    if record.exists():
        state = json.loads(record.read_text(encoding="utf-8"))
        if previous.exists():
            shutil.rmtree(destination, ignore_errors=True)
            previous.rename(destination)
        elif not state["had_site"]:
            shutil.rmtree(destination, ignore_errors=True)
        if state["docs"] is None:
            (FERN / "docs.yml").unlink(missing_ok=True)
        else:
            (FERN / "docs.yml").write_text(state["docs"], encoding="utf-8")
        record.unlink()
    # The recovery record is removed only after both validation commands pass.
    # A remaining backup without that record is from a completed installation.
    shutil.rmtree(previous, ignore_errors=True)


def install_site(pending: Path) -> int:
    """Validate a completed export and recover the working site after failure or interruption."""
    recover_site()
    configuration = json.loads((FERN / "site-config.json").read_text(encoding="utf-8"))
    configuration["navigation"] = json.loads((pending / "navigation.json").read_text(encoding="utf-8"))
    destination = FERN / "site"
    previous = FERN / ".site-previous"
    record = FERN / ".site-previous.json"
    docs = FERN / "docs.yml"
    state = {"had_site": destination.exists(), "docs": docs.read_text(encoding="utf-8") if docs.exists() else None}
    temporary_record = record.with_suffix(".tmp")
    temporary_record.write_text(json.dumps(state), encoding="utf-8")
    temporary_record.replace(record)
    try:
        if destination.exists():
            destination.rename(previous)
        pending.rename(destination)
        docs.write_text(json.dumps(configuration, indent=2) + "\n", encoding="utf-8")
        command = FERN / "node_modules/.bin/fern"
        for arguments in (["check"], ["docs", "md", "check"]):
            subprocess.run([str(command), *arguments], cwd=ROOT, check=True)
        record.unlink()
    except BaseException:
        # Keep rejected generated files for diagnostics without replacing a newer
        # pending export after recovery from a previous process interruption.
        if record.exists():
            if not pending.exists() and destination.exists() and (previous.exists() or not state["had_site"]):
                destination.rename(pending)
            recover_site()
        raise
    shutil.rmtree(previous, ignore_errors=True)
    print(f"Full Fern documentation is ready: {destination}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
