# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Open the Electron shell before loading simulation or rendering libraries."""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
from pathlib import Path

from sim_viewer.cli import content_writes_enabled


def launch_desktop(arguments: argparse.Namespace, argv: list[str]) -> int:
    """Run Electron from this lightweight launcher, which owns the host process.

    The examples runner has already prepared the interpreter and library paths. Reuse
    them for the child host instead of invoking the runner and acquiring its locks again.

    Args:
        arguments: Validated viewer options.
        argv: Original host options, preserved for the Electron-owned child.

    Returns:
        An error status if the desktop prerequisites are missing; otherwise the desktop exit status.
    """
    from isaacsim.application.client import launch_desktop as launch_application

    port = arguments.port
    if port == 0:
        # Electron needs the host URL before serving begins. Reserve an available port
        # briefly; if another process takes it first, the host's server fails with EADDRINUSE.
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            probe.bind((arguments.host, 0))
            port = probe.getsockname()[1]
    extra = [*argv, "--ui-backend", "web", "--port", str(port)]
    if content_writes_enabled(arguments):
        extra.append("--content-writes")
    environment: dict[str, str | None] = dict(os.environ)
    # These belong to externally attached windows, not a fresh desktop launch.
    environment["SIM_VIEWER_ATTACH_URL"] = None
    environment["SIM_VIEWER_ATTACH_TOKEN"] = None
    environment["SIM_VIEWER_PORT"] = str(port)
    environment["SIM_VIEWER_HOST"] = socket.gethostbyname(arguments.host)
    environment["SIM_VIEWER_HOST_LAUNCH"] = json.dumps(
        {
            "command": sys.executable,
            "launcher": [str(Path(__file__).resolve().parents[1] / "host.py")],
            "extraArgs": extra,
        }
    )
    client_main = Path(__file__).resolve().parents[2] / "client" / "dist" / "main.cjs"
    try:
        return launch_application(client_main, environment=environment)
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        return 2
