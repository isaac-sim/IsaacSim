# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Format maintained Python and C/C++ sources without Repo.

The default selection is the maintained source scope that linting checks. Full Python runs use native
directory traversal, including untracked files while respecting Git ignores. Modified runs, explicit
files, C++, and listing use file selection instead. Modified runs also skip excluded directories; explicit
files are always formatted.
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
from pathlib import Path

from repo_helpers import REPO_ROOT
from source_scope import (
    CPP_SUFFIXES,
    EXCLUDED_PARTS,
    EXCLUDED_TREE_TAILS,
    PYTHON_SUFFIXES,
    default_targets,
    is_excluded,
    is_source,
)

# Black and isort settings; passing the file keeps package pyproject.toml files from shadowing it.
PYPROJECT = REPO_ROOT / "pyproject.toml"
# Black matches this against each path relative to the traversal root, with a leading and trailing "/".
BLACK_EXCLUDE = "/({})/".format(
    "|".join(re.escape(part) for part in sorted(EXCLUDED_PARTS) + sorted(EXCLUDED_TREE_TAILS))
)


def python_targets(root: Path = REPO_ROOT) -> list[str]:
    """List the maintained roots that a full Python run traverses.

    Args:
        root: Repository root to select from.

    Returns:
        Directories and Python files, relative to the root.
    """
    return [
        target.relative_to(root).as_posix()
        for target in default_targets(root)
        if target.is_dir() or target.suffix in PYTHON_SUFFIXES
    ]


def select_files(paths: list[str], modified: bool = False, root: Path = REPO_ROOT) -> list[Path]:
    """Select existing sources, including explicitly requested untracked files.

    Args:
        paths: Explicit file paths relative to the repository root.
        modified: Select staged and unstaged changes instead of all tracked files.
        root: Repository root used for Git queries and relative paths.

    Returns:
        Sorted source files matching the requested selection.

    Raises:
        ValueError: An explicitly selected file does not exist.
    """
    if paths:
        files = [Path(path) if Path(path).is_absolute() else root / path for path in paths]
        missing = [str(path) for path in files if not path.is_file()]
        if missing:
            raise ValueError(f"Selected files do not exist: {missing}")
    else:
        command = (
            ["git", "diff", "--name-only", "--diff-filter=ACMR", "-z", "HEAD"]
            if modified
            else ["git", "ls-files", "-z"]
        )
        names = subprocess.check_output(command, cwd=root).decode().split("\0")
        files = [root / name for name in names if name and (root / name).is_file()]
    selected = [
        path
        for path in files
        if path.suffix in CPP_SUFFIXES | PYTHON_SUFFIXES
        and (paths or not is_excluded(path.relative_to(root)))
        and (paths or modified or is_source(path, root))
    ]
    return sorted(set(selected))


def main(argv: list[str] | None = None) -> int:
    """Run pinned formatters, returning nonzero for changes in verification mode.

    Args:
        argv: Command arguments, or None to read the process arguments.

    Returns:
        Zero on success, or one when any formatter fails.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-v", "--verify", action="store_true")
    parser.add_argument("-m", "--modified", action="store_true", help="Format staged and unstaged Git changes.")
    parser.add_argument(
        "-l", "--list", action="store_true", dest="list_only", help="List Git-selected files without formatting."
    )
    language = parser.add_mutually_exclusive_group()
    language.add_argument("-p", "--python-only", action="store_true")
    language.add_argument("-c", "--cpp-only", action="store_true")
    parser.add_argument("files", nargs="*")
    args = parser.parse_args(argv)
    try:
        files = select_files(args.files, args.modified)
    except ValueError as error:
        parser.error(str(error))
    python_files = [str(path) for path in files if path.suffix in PYTHON_SUFFIXES and not args.cpp_only]
    cpp_files = [str(path) for path in files if path.suffix in CPP_SUFFIXES and not args.python_only]
    if args.list_only:
        print("\n".join(python_files + cpp_files))
        return 0
    commands = []
    traverse_python = not (args.files or args.modified or args.cpp_only)
    if traverse_python:
        # One invocation lets Black traverse and parallelize the whole Python tree.
        python_batches = [python_targets()]
        black_options = ["--include", r"\.py$", "--extend-exclude", BLACK_EXCLUDE]
        isort_options = ["--gitignore", "--ext", "py", "--blocked-extension", "pyi"]
        for part in sorted(EXCLUDED_PARTS):
            isort_options.extend(["--extend-skip", part])
        for tail in sorted(EXCLUDED_TREE_TAILS):
            isort_options.extend(["--extend-skip-glob", f"*/{tail}/*"])
    else:
        # Bound argument length for explicit selections on Windows.
        python_batches = [python_files[start : start + 20] for start in range(0, len(python_files), 20)]
        black_options = []
        isort_options = []
    for chunk in python_batches:
        if not chunk:
            continue
        commands.append(
            [
                sys.executable,
                "-m",
                "black",
                "--config",
                str(PYPROJECT),
                "--workers",
                str(min(os.cpu_count() or 1, 8)),
                *black_options,
                *(["--check"] if args.verify else []),
                *chunk,
            ]
        )
        commands.append(
            [
                sys.executable,
                "-m",
                "isort",
                "--settings-path",
                str(PYPROJECT),
                *isort_options,
                *(["--check-only"] if args.verify else []),
                *chunk,
            ]
        )
    for path in cpp_files:
        commands.append(["clang-format", *(["--dry-run", "--Werror"] if args.verify else ["-i"]), path])
    failed = False
    for command in commands:
        failed |= subprocess.run(command, cwd=REPO_ROOT, check=False).returncode != 0
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
