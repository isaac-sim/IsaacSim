# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Install the pinned TinyEXR headers, license and embedded OpenEXR notices into a Pixi build prefix."""

from __future__ import annotations

import os
import shutil
from pathlib import Path

# tinyexr.h embeds OpenEXR code under Industrial Light & Magic's BSD notices, which TinyEXR's LICENSE file omits.
_OPENEXR_NOTICES = (
    ("// TinyEXR contains some OpenEXR code", "// End of OpenEXR license"),
    ("// PIZ compress/uncompress", "// (3 clause BSD license)"),
)


def openexr_notice(header: str) -> str:
    """Return the OpenEXR notices in the TinyEXR header, each from its first line through its last."""
    notices = []
    for first, last in _OPENEXR_NOTICES:
        start = header.index(first)
        end = header.index("\n", header.index(last, start))
        notices.append(header[start:end])
    return "\n\n".join(notices) + "\n"


def main() -> None:
    """Copy the header-only reader into its own include directory, beside its license."""
    source_directory = Path(os.environ["SRC_DIR"])
    prefix = Path(os.environ["PREFIX"])
    # tinyexr.h includes its readers by quoted name, so the three headers share a directory.
    include_directory = (prefix / "Library" / "include" if os.name == "nt" else prefix / "include") / "tinyexr"
    license_directory = prefix / "licenses" / "tinyexr"
    include_directory.mkdir(parents=True, exist_ok=True)
    license_directory.mkdir(parents=True, exist_ok=True)
    for header in ("tinyexr.h", "exr_reader.hh", "streamreader.hh"):
        shutil.copy2(source_directory / header, include_directory / header)
    shutil.copy2(source_directory / "LICENSE", license_directory / "LICENSE")
    header = (source_directory / "tinyexr.h").read_text(encoding="utf-8")
    (license_directory / "OpenEXR-NOTICE").write_text(openexr_notice(header), encoding="utf-8")


if __name__ == "__main__":
    main()
