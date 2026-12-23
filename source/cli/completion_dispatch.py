# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Route shell completion and commands to the owning checkout without bootstrapping on Tab."""

from __future__ import annotations

import os
import shlex
import subprocess
import sys
from pathlib import Path

WINDOWS = os.name == "nt"
_INSTALLED_PACKAGE = """
import importlib.util, runpy, sys
if importlib.util.find_spec("isaacsim_cli") is None:
    sys.exit(f"isaacsim-cli: no checkout contains this directory and {sys.executable} has no isaacsim_cli package; "
             "run a checkout launcher, or bypass this function to run a CLI on PATH")
runpy.run_module("isaacsim_cli", run_name="__main__", alter_sys=True)
"""


def checkout(start: Path) -> Path | None:
    """Find the nearest checkout with a CLI loader and launcher."""
    for root in (start, *start.parents):
        if (
            (root / "source/cli/_run.py").is_file()
            and (root / ("isaacsim-cli.bat" if WINDOWS else "isaacsim-cli.sh")).is_file()
            and (root / "source/cli/core/_worker.py").is_file()
        ):
            return root
    return None


def main() -> int:
    """Dispatch the adapter protocol using the supplied installer interpreter."""
    if len(sys.argv) < 4 or sys.argv[1] not in {"complete", "run"}:
        return 2
    mode, interpreter, launcher, *arguments = sys.argv[1:]
    if mode == "complete" and not launcher and len(arguments) == 2 and arguments[1].startswith("--line="):
        try:
            line = arguments[1][7:]
            prefix = arguments[0].removeprefix("--prefix=")
            first = shlex.split(line[: -len(prefix)] if prefix else line)[0]
            if first.endswith(("/isaacsim-cli.sh", "\\isaacsim-cli.bat")):
                launcher = first
        except (ValueError, IndexError):
            pass
    if launcher:
        path = Path(launcher).expanduser().resolve()
        root = checkout(path.parent)
        if root != path.parent or path.name not in {"isaacsim-cli.sh", "isaacsim-cli.bat"} or not path.is_file():
            root = None
    else:
        root = checkout(Path.cwd().resolve())
    if root is None and not launcher:
        command = [
            interpreter,
            "-E",  # not -I: pip install --user packages live in the user site
            "-P",
            "-B",
            "-c",
            _INSTALLED_PACKAGE,
            *(["_complete"] if mode == "complete" else []),
            *arguments,
        ]
    elif root is None:
        if mode == "run":
            print(
                "isaacsim-cli: no compatible checkout found; run a checkout launcher to install or repair completion",
                file=sys.stderr,
            )
        return 0 if mode == "complete" else 1
    elif mode == "complete":
        command = [
            interpreter,
            "-I",
            "-S",
            "-B",
            str(root / "source/cli/_run.py"),
            "_complete",
            *arguments,
        ]
    elif WINDOWS:
        # The launcher only acquires Python; run its repository driver with the captured interpreter instead.
        command = [interpreter, str(root / "tools/pixi_run.py"), "cli", "--", *arguments]
    else:
        command = [str(root / "isaacsim-cli.sh"), *arguments]
    try:
        if mode == "complete":
            subprocess.run(command, stderr=subprocess.DEVNULL, check=False)
            return 0
        if not WINDOWS:
            os.execv(command[0], command)
        # The batch launcher sets these Python defaults before it starts the driver.
        environment = os.environ | {"PYTHONDONTWRITEBYTECODE": "1"}
        environment.setdefault("PYTHONNOUSERSITE", "1")
        environment.setdefault("PYTHONUNBUFFERED", "1")
        process = subprocess.Popen(command, env=environment)
        while True:
            try:
                return process.wait()
            except KeyboardInterrupt:  # The child handles the interrupt and sets the exit status.
                pass
    except OSError as error:
        if mode == "run":
            print(
                f"isaacsim-cli: cannot start the command: {error}",
                file=sys.stderr,
            )
        return 0 if mode == "complete" else 1


def entrypoint() -> int:
    """Run the dispatcher as the installed wheel's console script, which PowerShell aliases as the bare command."""
    sys.argv[1:1] = ["run", sys.executable, ""]
    return main()


if __name__ == "__main__":
    raise SystemExit(main())
