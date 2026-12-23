# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Lint maintained Python and C/C++ sources in the pinned tool environment."""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import run_cpp_linting
import run_python_linting
from repo_helpers import get_uncommitted_files
from source_scope import EXCLUDED_PARTS, default_targets, is_excluded_path, is_source


def _positive_int(value: str) -> int:
    """Parse a strictly positive integer command-line value.

    Args:
        value: Raw option text.

    Returns:
        The parsed integer.

    Raises:
        argparse.ArgumentTypeError: The value is not an integer of at least one.
    """
    try:
        number = int(value)
    except ValueError:
        number = 0
    if number < 1:
        raise argparse.ArgumentTypeError(f"expected a positive integer, got {value!r}")
    return number


def _remap(value: str) -> tuple[Path, Path]:
    """Parse a ``COPY=ORIGINAL`` source directory pair.

    Args:
        value: Raw option text.

    Returns:
        The copied and original directories.

    Raises:
        argparse.ArgumentTypeError: The value is not two directories separated by ``=``.
    """
    copy, separator, original = value.partition("=")
    if not separator or not copy or not original:
        raise argparse.ArgumentTypeError(f"expected COPY=ORIGINAL, got {value!r}")
    return Path(copy), Path(original)


def _contains_cpp(directory: Path) -> bool:
    """Check whether a directory holds C/C++ sources outside excluded trees.

    Args:
        directory: Directory to search.

    Returns:
        Whether any C/C++ source or header was found.
    """
    for parent, directories, files in os.walk(directory):
        directories[:] = [
            name
            for name in directories
            if name not in EXCLUDED_PARTS and not name.startswith(".") and not is_excluded_path(Path(parent) / name)
        ]
        if any(Path(name).suffix in run_cpp_linting.CPP_SUFFIXES for name in files):
            return True
    return False


def main(argv: list[str] | None = None) -> int:
    """Dispatch lint checks by language while preserving Python tool options.

    Args:
        argv: Command arguments, or None to read the process arguments.

    Returns:
        Zero on success, or one when any selected check fails.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    run_python_linting.add_arguments(parser)
    parser.description = __doc__
    language = parser.add_mutually_exclusive_group()
    language.add_argument("--cpp-only", action="store_true", help="Run only clang-tidy.")
    language.add_argument("--python-only", action="store_true", help="Run only Python checks.")
    parser.add_argument("--cpp", action="store_true", help="Include clang-tidy when selecting individual Python tools.")
    parser.add_argument(
        "--compile-commands",
        type=Path,
        action="extend",
        nargs="+",
        default=[],
        help="Compilation database files or build directories; repeat or list several for multiple builds.",
    )
    parser.add_argument(
        "--remap-source",
        type=_remap,
        action="append",
        default=[],
        metavar="COPY=ORIGINAL",
        help="Check ORIGINAL sources in place of the byte-identical COPY directory that the databases compile.",
    )
    parser.add_argument(
        "--jobs",
        type=_positive_int,
        help="Maximum concurrent clang-tidy processes (default: available CPUs; --fix always uses one). "
        "There is no -j short form; -j means --json-output.",
    )
    parser.add_argument(
        "--config",
        choices=("Release", "Debug"),
        default="Release",
        help="Build configuration used for automatic database discovery.",
    )
    args = parser.parse_args(argv)
    if args.python_only and args.cpp:
        parser.error("--python-only cannot be combined with --cpp")
    python_selected = any(
        (args.ruff, args.mypy, args.interrogate, args.pydoclint, args.attribute_comments, args.ruff_select)
    )
    cpp_enabled = not args.python_only and (args.cpp_only or args.cpp or not python_selected)
    roots = [path.resolve() for path in (args.path or default_targets())]
    for path in roots:
        if not path.exists():
            parser.error(f"Path does not exist: {path}")
    # Excluded directories stay unchecked even when a path names them or a file inside them.
    paths = [path for path in roots if not is_excluded_path(path)]
    for path in sorted(set(roots) - set(paths)):
        print(f"Skipping {path}: code checks exclude it (tools/checks/source_scope.py)", file=sys.stderr)
    if args.diff_only:
        paths = [
            path.resolve()
            for path in sorted(get_uncommitted_files())
            if path.is_file()
            and not is_excluded_path(path)
            and (args.path or is_source(path))
            and any(path.resolve() == root or root in path.resolve().parents for root in roots)
        ]
    cpp_paths = [
        path
        for path in paths
        if (path.is_file() and path.suffix in run_cpp_linting.CPP_SUFFIXES) or (path.is_dir() and _contains_cpp(path))
    ]
    python_paths = [path for path in paths if path.is_dir() or path.suffix == ".py"]
    if args.ruff_list_groups:
        return run_python_linting.run(args)
    if args.json_output and cpp_enabled and cpp_paths:
        parser.error("--json-output currently supports Python checks only; use --python-only")
    failed = False
    if not args.cpp_only and python_paths:
        args.path = python_paths
        args.diff_only = False
        failed |= run_python_linting.run(args) != 0
    if cpp_enabled and cpp_paths:
        failed |= (
            run_cpp_linting.run(
                cpp_paths, args.compile_commands, args.config, fix=args.fix, jobs=args.jobs, remaps=args.remap_source
            )
            != 0
        )
    return int(failed and not args.keep_going)


if __name__ == "__main__":
    raise SystemExit(main())
