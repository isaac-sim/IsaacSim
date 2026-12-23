# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install the unmodified upstream Electron distribution into a Pixi prefix."""

from __future__ import annotations

import os
import shutil
from pathlib import Path


def main() -> None:
    """Preserve the complete Electron payload and its executable permissions."""
    source = Path(os.environ["SRC_DIR"])
    executable = "electron.exe" if os.name == "nt" else "electron"
    if not (source / executable).is_file():
        raise RuntimeError(f"Unexpected Electron archive layout: {source}")
    destination = Path(os.environ["PREFIX"]) / "electron"
    if destination.exists():
        shutil.rmtree(destination)
    # Rattler writes build metadata and scripts alongside the extracted distribution.
    shutil.copytree(
        source,
        destination,
        symlinks=True,
        ignore=shutil.ignore_patterns(
            ".source_info.json",
            "build_env.bat",
            "build_env.sh",
            "conda_build.bat",
            "conda_build.log",
            "conda_build.sh",
        ),
    )


if __name__ == "__main__":
    main()
