# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install meshoptimizer's cluster LOD header and license into a Pixi build prefix."""

from __future__ import annotations

import os
import shutil
from pathlib import Path


def main() -> None:
    """Copy the header into its own include directory, beside its license."""
    source_directory = Path(os.environ["SRC_DIR"])
    prefix = Path(os.environ["PREFIX"])
    include_directory = (prefix / "Library" / "include" if os.name == "nt" else prefix / "include") / "meshoptimizer-clusterlod"
    license_directory = prefix / "licenses" / "meshoptimizer-clusterlod"
    include_directory.mkdir(parents=True, exist_ok=True)
    license_directory.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source_directory / "demo" / "clusterlod.h", include_directory / "clusterlod.h")
    shutil.copy2(source_directory / "LICENSE.md", license_directory / "LICENSE.md")


if __name__ == "__main__":
    main()
