# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Validate changed library metadata, Python/C++ code, and formatting.

Run without flags for library validation.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import check_example_imports
from repo_helpers import _IS_WINDOWS, REPO_ROOT, get_all_modified_files, get_uncommitted_files
from source_scope import WEB_SUFFIXES, is_source
from term_helpers import log_fail, log_info, log_pass
from validate_library_changes import validate_library_changes


def check_lint_paths(
    paths: list[Path],
    label: str,
    fix: bool = False,
    compile_commands: list[Path] | None = None,
    configuration: str = "Release",
) -> int:
    """Run Ruff, pydoclint, and clang-tidy via ``lint_code.sh --path`` on arbitrary directories/files.

    Checks maintained libraries, examples, applications, benchmarks, CLI sources, and repository tooling.

    Args:
        paths: Directories and/or files to lint.
        label: Human-readable name for this section (used in status messages).
        fix: Whether to auto-fix issues.
        compile_commands: Explicit C/C++ compilation databases or build directories.
        configuration: Configuration used to discover compilation databases.

    Returns:
        Exit code (0 if clean, 1 if issues).
    """
    existing = [p for p in paths if p.exists()]
    if not existing:
        log_info(f"No {label} files to lint.")
        return 0

    lint_script = REPO_ROOT / ("lint_code.bat" if _IS_WINDOWS else "lint_code.sh")
    cmd = ["cmd.exe", "/c", str(lint_script)] if _IS_WINDOWS else ["bash", str(lint_script)]
    cmd.extend(
        [
            "--ruff",
            "--pydoclint",
            "--attribute-comments",
            "--cpp",
            "--config",
            configuration,
            "--path",
            *(str(path) for path in existing),
        ]
    )
    for database in compile_commands or []:
        cmd.extend(["--compile-commands", str(database)])
    if fix:
        cmd.append("--fix")

    try:
        proc = subprocess.run(cmd, cwd=REPO_ROOT, check=False)
    except OSError as error:
        log_fail(f"Cannot run lint checks: {error}")
        return 1
    if proc.returncode != 0:
        log_fail(f"Linting reported issues in {label}.")
        return 1

    log_pass(f"Linting clean ({label}).")
    return 0


def check_format_paths(files: list[Path], fix: bool = False) -> int:
    """Check or fix formatting of the selected existing source files.

    Args:
        files: Source files selected by the pre-merge scope.
        fix: Whether to rewrite files instead of checking them.

    Returns:
        Zero on success, one on formatting or execution failure.
    """
    script = REPO_ROOT / ("format_code.bat" if _IS_WINDOWS else "format_code.sh")
    if not script.is_file():
        log_fail(f"Formatter not found: {script}")
        return 1
    command = ["cmd.exe", "/c", str(script)] if _IS_WINDOWS else ["bash", str(script)]
    if not fix:
        command.append("--verify")
    command.extend(str(path) for path in files)
    try:
        result = subprocess.run(command, cwd=REPO_ROOT, check=False)
    except OSError as error:
        log_fail(f"Cannot run formatter: {error}")
        return 1
    if result.returncode:
        log_fail("Formatting failed. Run ./format_code.sh on the reported files to apply fixes.")
        return 1
    log_pass("Code formatting OK.")
    return 0


def check_examples(configuration: str) -> int:
    """Check that example manifests declare the modules of their Isaac Sim imports.

    Args:
        configuration: Configuration of the library build that holds the package manifests.

    Returns:
        Exit code (0 if clean or skipped, 1 if an import is not declared).
    """
    build = REPO_ROOT / f"_build/isaacsim-libraries-{configuration.lower()}"
    if not (build / "packages").is_dir():
        log_info(f"Skipping the example import check: {build} has no library build.")
        return 0
    if check_example_imports.main(["--build", str(build)]):
        log_fail("Example imports are missing from isaacsim.toml.")
        return 1
    log_pass("Example imports are declared.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    """Describe the library pre-merge checks.

    Returns:
        Command argument parser.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-branch", help="Compare changes with this Git reference.")
    parser.add_argument("--lint", action="store_true", help="Run only Python and C/C++ lint checks.")
    parser.add_argument("--format", action="store_true", help="Run only formatting checks.")
    parser.add_argument("--skip-format", action="store_true", help="Skip repository formatting.")
    parser.add_argument("--modified", action="store_true", help="Check only staged, unstaged, and untracked changes.")
    parser.add_argument("--fix", action="store_true", help="Apply lint and formatting fixes.")
    parser.add_argument("--compile-commands", type=Path, action="append", default=[])
    parser.add_argument("--config", choices=("Release", "Debug"), default="Release")
    return parser


def _run(args: argparse.Namespace) -> int:
    """Validate the selected source changes.

    Args:
        args: Parsed pre-merge arguments.

    Returns:
        One when any selected check fails, otherwise zero.
    """
    try:
        if args.modified:
            modified, base = sorted(get_uncommitted_files()), None
        else:
            modified, base = get_all_modified_files(args.base_branch)
    except (ValueError, OSError) as error:
        log_fail(str(error))
        return 1
    run_all = not (args.lint or args.format)
    errors = 0
    sources = [path for path in modified if path.is_file() and is_source(path)]
    # The formatter and linters cover Python and C/C++ only; client code is checked by `pixi run clients-check`.
    web = [path for path in sources if path.suffix in WEB_SUFFIXES]
    existing = [path for path in sources if path.suffix not in WEB_SUFFIXES]
    if web:
        log_info(f"Skipping {len(web)} JavaScript/TypeScript file(s); run `pixi run clients-check` to check them.")
    formatting = [path for path in modified if path.is_file() and path.suffix not in WEB_SUFFIXES and is_source(path)]
    if not args.skip_format and (run_all or args.format) and formatting:
        errors += check_format_paths(formatting, fix=args.fix)
    if run_all or args.lint:
        targets = existing
        if targets:
            errors += check_lint_paths(
                targets,
                "libraries, examples, applications, benchmarks, CLI, and tools",
                fix=args.fix,
                compile_commands=args.compile_commands,
                configuration=args.config,
            )
    if run_all:
        errors += validate_library_changes(modified, base)
        catalogs = [REPO_ROOT / "source" / top for top in check_example_imports.CATALOG_ROOTS]
        if any(path.is_relative_to(top) for path in modified for top in catalogs):
            errors += check_examples(args.config)
    return int(errors > 0)


def main() -> int:
    """Run the requested pre-merge checks.

    Returns:
        Combined check exit status.
    """
    return _run(build_parser().parse_args())


if __name__ == "__main__":
    sys.exit(main())
