# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install Apache DataSketches' portable MurmurHash3 header and notices into a Pixi prefix."""

from __future__ import annotations

import os
import shutil
from pathlib import Path

# Marked so the deviation from upstream is visible in the installed header.
ADDED_INCLUDE = "#include <cstdint> // Added by the Isaac Sim recipe: the MSVC branch uses uint16_t."


def main() -> None:
    """Install the header with the one include its MSVC branch lacks, plus the upstream notices.

    Raises:
        RuntimeError: The upstream header no longer has the include the patch anchors on.
    """
    source_directory = Path(os.environ["SRC_DIR"])
    prefix = Path(os.environ["PREFIX"])
    include_directory = (prefix / "Library" / "include" if os.name == "nt" else prefix / "include") / "murmurhash3"
    license_directory = prefix / "licenses" / "murmurhash3"
    include_directory.mkdir(parents=True, exist_ok=True)
    license_directory.mkdir(parents=True, exist_ok=True)
    header = (source_directory / "common" / "include" / "MurmurHash3.h").read_text(encoding="utf-8")
    # Under MSVC the header declares its own uint8_t, uint32_t and uint64_t but uses uint16_t undeclared.
    if "#include <cstring>\n" not in header:
        raise RuntimeError("MurmurHash3.h no longer includes <cstring>; review the <cstdint> insertion.")
    header = header.replace("#include <cstring>\n", f"#include <cstring>\n{ADDED_INCLUDE}\n", 1)
    (include_directory / "MurmurHash3.h").write_text(header, encoding="utf-8", newline="\n")
    for notice in ("LICENSE", "NOTICE"):
        shutil.copy2(source_directory / notice, license_directory / notice)


if __name__ == "__main__":
    main()
