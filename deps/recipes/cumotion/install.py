# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install the pinned cuMotion Python 3.12 package and release notices into a Pixi build prefix."""

from __future__ import annotations

import os
import shutil
import zipfile
from pathlib import Path


def main() -> None:
    """Unpack the ``cumotion`` package from the Python 3.12 wheel and copy the license and notice."""
    source = Path(os.environ["SRC_DIR"])
    destination = Path(os.environ["PREFIX"]) / "cumotion"
    (wheel,) = (source / "python_wheels").glob("cumotion-*-cp312-*.whl")
    # The wheel stores copies, not symlinks, of the linker names; the binding loads only the SONAME.
    duplicates = {
        f"cumotion/_libs/libcumotion.so{suffix}"
        for suffix in ("", f".{os.environ['PKG_VERSION']}")
    }
    shutil.rmtree(destination, ignore_errors=True)
    with zipfile.ZipFile(wheel) as archive:
        names = [
            name
            for name in archive.namelist()
            if name.startswith("cumotion/") and name not in duplicates
        ]
        archive.extractall(destination / "python", names)
    for name in ("LICENSE", "NOTICE"):
        shutil.copy2(source / name, destination)


if __name__ == "__main__":
    main()
