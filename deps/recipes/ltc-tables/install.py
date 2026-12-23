# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install the pinned LTC lookup tables and license into a Pixi build prefix."""

from __future__ import annotations

import os
import shutil
from pathlib import Path


def main() -> None:
    """Copy the two fitted tables, unmodified, beside their license."""
    source_directory = Path(os.environ["SRC_DIR"])
    prefix = Path(os.environ["PREFIX"])
    data_directory = prefix / "share" / "ltc-tables"
    license_directory = prefix / "licenses" / "ltc-tables"
    data_directory.mkdir(parents=True, exist_ok=True)
    license_directory.mkdir(parents=True, exist_ok=True)
    for table in ("ltc_1.dds", "ltc_2.dds"):
        shutil.copy2(source_directory / "fit" / "results" / table, data_directory / table)
    shutil.copy2(source_directory / "LICENSE", license_directory / "LICENSE")


if __name__ == "__main__":
    main()
