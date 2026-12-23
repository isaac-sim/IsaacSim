# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check that every native read site of the library chooses how it reads declared strings.

Population stores the string names Isaac's schemas declare as dictionary ids, which reads present as text
(``details::presentedView()``). A call that borrows a native read column, or walks the groups of a native read,
carries a ``// presented column: <reason>`` comment when its values reach a caller through the presentation, or a
``// native column: <reason>`` comment when it reads structure, presence or the stored layout. The comment is on the
call's line or on one of the two lines before it.
"""

import argparse
import re
import sys
from pathlib import Path

CALL = re.compile(r"\b(?:readColumnView|singleColumnView)\(|(?:\.|->)(?:next|nextGroup)\(")
MARK = re.compile(r"// (?:presented|native) column: \S")


def unmarked(source: Path) -> list[str]:
    """List the read sites under a source directory that carry no choice.

    Args:
        source: Directory of the library's sources.

    Returns:
        One ``path:line: text`` entry per unmarked site.
    """
    found = []
    for path in sorted([*source.rglob("*.cpp"), *source.rglob("*.hpp")]):
        lines = path.read_text(encoding="utf-8").splitlines()
        for index, line in enumerate(lines):
            if line.lstrip().startswith("//") or not CALL.search(line):
                continue
            if not any(MARK.search(near) for near in lines[max(0, index - 2) : index + 1]):
                found.append(f"{path}:{index + 1}: {line.strip()}")
    return found


def main() -> int:
    """Report unmarked read sites.

    Returns:
        Zero when every site is marked, one otherwise.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Directory of the library's sources")
    sites = unmarked(parser.parse_args().source)
    for site in sites:
        print(f"{site}: mark the read '// presented column: <reason>' or '// native column: <reason>'")
    return 1 if sites else 0


if __name__ == "__main__":
    sys.exit(main())
