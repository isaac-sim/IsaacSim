# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install the pinned MDL SDK binary release into a Pixi build prefix."""

from __future__ import annotations

import os
import shutil
from pathlib import Path


def main() -> None:
    """Copy the headers, runtime libraries and notices below the package prefix."""
    source_directory = Path(os.environ["SRC_DIR"])
    if not (source_directory / "include" / "mi").is_dir():
        # Some extractors keep the archive's top-level directory.
        candidates = [path for path in source_directory.iterdir() if (path / "include" / "mi").is_dir()]
        if len(candidates) != 1:
            raise RuntimeError(f"The MDL SDK archive has an unexpected layout: {source_directory}")
        source_directory = candidates[0]

    destination = Path(os.environ["PREFIX"]) / "mdl-sdk"
    if destination.exists():
        shutil.rmtree(destination)
    destination.mkdir(parents=True)
    shutil.copytree(source_directory / "include", destination / "include")
    # Windows releases keep their DLLs in bin.
    runtime = "bin" if os.name == "nt" else "lib"
    shutil.copytree(source_directory / runtime, destination / runtime, ignore=shutil.ignore_patterns("python"))
    for notice in ("LICENSE.md", "LICENSE_IMAGES.md", "LICENSE_THIRDPARTY.md"):
        shutil.copy2(source_directory / notice, destination / notice)


if __name__ == "__main__":
    main()
