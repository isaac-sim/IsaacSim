# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Paths to the bundled Electron runtime and optional native texture bridge."""

import sys
from importlib.resources import files
from pathlib import Path

__all__ = ["executable", "texture_transport"]


def executable() -> Path:
    """Return the bundled Electron executable, rejecting incomplete installations.

    Returns:
        Path to the bundled Electron executable.

    Raises:
        RuntimeError: If the bundled Electron executable is not installed.
    """
    path = (
        Path(str(files("isaacsim.application_runtime.runtime")))
        / "electron"
        / ("electron.exe" if sys.platform == "win32" else "electron")
    )
    if not path.is_file():
        raise RuntimeError(f"The installed Electron runtime is incomplete: {path}")
    return path


def texture_transport() -> Path:
    """Return the optional native bridge path; the client falls back if it is absent.

    Returns:
        Expected native bridge path; it may be absent.
    """
    return Path(str(files("isaacsim.application_runtime.runtime"))) / "texture_transport.node"
