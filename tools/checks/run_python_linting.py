# SPDX-FileCopyrightText: Copyright (c) 2025 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Run Python quality checks on maintained source roots or explicitly selected paths.

Use ``--ruff --pydoclint`` for library pre-merge checks, ``--path`` to select files,
and ``--diff-only`` to restrict checks to uncommitted Python changes.
"""

from __future__ import annotations

import argparse
import fnmatch
import functools
import glob
import json
import os
import re
import shutil
import subprocess
import sys
import time
import tomllib
from pathlib import Path
from typing import Any

import attribute_comments
import mypy_staging
from repo_helpers import LIBRARIES_DIR, REPO_ROOT, get_uncommitted_files
from source_scope import (
    EXCLUDED_PARTS,
    EXCLUDED_TREE_TAILS,
    EXCLUDED_TREES,
    default_targets,
    is_excluded_path,
    is_source,
)
from term_helpers import Colors, colorize

# Matches a path inside any directory that source selection skips; tools that walk directories apply it themselves.
EXCLUDED_DIRECTORY_PATTERN = "/(?:{})/".format(
    "|".join(re.escape(part) for part in sorted(EXCLUDED_PARTS) + sorted(EXCLUDED_TREE_TAILS))
)

# =============================================================================
# Tool Configurations (hardcoded defaults when config files not supported)
# =============================================================================

# interrogate configuration
INTERROGATE_CONFIG: dict[str, Any] = {
    "ignore_init_method": True,
    "ignore_init_module": True,
    "ignore_magic": False,  # We want __del__ documented
    "ignore_private": True,
    "fail_under": 0,  # Don't fail, just report coverage
    "exclude": ["_vendor"],
}

# pydoclint configuration (enforces no types in docstrings - types belong in signatures)
# See docs/isaacsim_libraries/development/coding-standards/python-api-docs.rst for the rationale
PYDOCLINT_CONFIG: dict[str, Any] = {
    "style": "google",
    "arg_type_hints_in_docstring": False,  # Types should NOT be in docstrings
    "arg_type_hints_in_signature": True,  # Types should be in function signatures
    "check_return_types": False,  # Disabled: we don't put types in docstrings
    "check_yield_types": False,  # Disabled: we don't put types in docstrings
    "require_return_section_when_returning_nothing": False,  # Don't require Returns for void functions
    "skip_checking_short_docstrings": True,  # One-line summaries pass; any docstring with sections must be complete
    "skip_checking_raises": True,  # Ruff DOC501 checks Raises sections and honors `# noqa`; see pyproject.toml
    "check_class_attributes": False,  # Skip DOC602/DOC603 - Attributes sections are optional
    "show_filenames_in_every_violation_message": True,  # Prefix file path to each violation so reports show file:line
    # Regexes joined into pydoclint's single --exclude pattern. The pydoclint CLI ignores `# noqa`, so the
    # deprecated-API shims that document `self`-taking nested functions as bound methods are excluded instead.
    "exclude": [
        "_vendor",
        r"isaacsim_deprecated/core/experimental/prims/python/impl/_(definition_arguments|scalar_first_poses|transform_arguments)\.py",
    ],
}

# ruff rules (docstring style, modern Python, naming, and code quality) live in the repository
# pyproject.toml so editors and direct ruff runs apply the same settings as lint_code.
PYPROJECT = REPO_ROOT / "pyproject.toml"


@functools.cache
def ruff_config() -> dict[str, Any]:
    """Read ruff's settings from the repository pyproject.toml on first use.

    Returns:
        The ``[tool.ruff]`` table.
    """
    return tomllib.loads(PYPROJECT.read_text(encoding="utf-8"))["tool"]["ruff"]


# ruff cleanup rules for auto-fixable code hygiene
RUFF_CLEANUP_SELECT = [
    "F401",  # unused-import
    "PIE790",  # unnecessary-pass
]

# Named rule groups for --ruff-select (prefix -> human-readable description).
# Each key is matched as a prefix against the configured ruff rules and
# RUFF_CLEANUP_SELECT so users can test one category at a time.
RUFF_RULE_GROUPS: dict[str, str] = {
    "D": "pydocstyle – docstring style (Google convention)",
    "DOC": "pydoclint (Ruff preview) – exceptions missing from Raises sections",
    "ANN": "flake8-annotations – type annotations on functions/methods",
    "UP": "pyupgrade – modern type annotations, syntax, f-strings",
    "E": "pycodestyle errors – None comparisons, bare except",
    "W": "pycodestyle warnings – invalid escape sequences",
    "B": "flake8-bugbear – likely bugs: mutable defaults, unused loop variables, zip strictness, exception chaining",
    "N": "pep8-naming – PascalCase classes, snake_case functions",
    "C4": "flake8-comprehensions – unnecessary generators/comprehensions",
    "RET": "flake8-return – return statement hygiene",
    "SIM": "flake8-simplify – code simplifications",
    "F": "pyflakes – undefined, unused, and redefined names (F401 in cleanup)",
    "PIE": "flake8-pie – container builtins, startswith tuples (PIE790 in cleanup)",
    "RUF": "Ruff-specific – implicit Optional, first-element allocation",
}


# =============================================================================
# Result Classes
# =============================================================================


class ToolResult:
    """Results from running a single tool on a source target.

    Args:
        tool_name: Name of the tool that produced these results.
        errors: Number of errors reported.
        warnings: Number of warnings reported.
        messages: List of error/warning messages.
        coverage: Docstring coverage percentage, if applicable.
        duration_seconds: Time taken to run the tool.
        skipped: Whether the tool was skipped.
        skip_reason: Reason for skipping, if skipped.
    """

    def __init__(
        self,
        tool_name: str,
        errors: int = 0,
        warnings: int = 0,
        messages: list[str] | None = None,
        coverage: float | None = None,
        duration_seconds: float = 0.0,
        skipped: bool = False,
        skip_reason: str = "",
    ) -> None:
        self.tool_name = tool_name
        self.errors = errors
        self.warnings = warnings
        self.messages: list[str] = messages if messages is not None else []
        self.coverage = coverage
        self.duration_seconds = duration_seconds
        self.skipped = skipped
        self.skip_reason = skip_reason


class TargetResult:
    """Results from running all tools on a single source target.

    Args:
        name: Target name.
        path: Path to the source file or directory.
        files_checked: Number of Python files checked.
        tool_results: Dictionary mapping tool names to ToolResult objects.
        duration_seconds: Total time taken across all tools.
        skipped: Whether the target was skipped.
        skip_reason: Reason for skipping, if skipped.
    """

    def __init__(
        self,
        name: str,
        path: str,
        files_checked: int = 0,
        tool_results: dict[str, ToolResult] | None = None,
        duration_seconds: float = 0.0,
        skipped: bool = False,
        skip_reason: str = "",
    ) -> None:
        self.name = name
        self.path = path
        self.files_checked = files_checked
        self.tool_results: dict[str, ToolResult] = tool_results if tool_results is not None else {}
        self.duration_seconds = duration_seconds
        self.skipped = skipped
        self.skip_reason = skip_reason

    @property
    def total_errors(self) -> int:
        """Get total errors across all tools."""
        return sum(r.errors for r in self.tool_results.values())

    @property
    def has_errors(self) -> bool:
        """Check if any tool reported errors."""
        return self.total_errors > 0


# =============================================================================
# Tool Discovery
# =============================================================================


class ToolInfo:
    """Information about an available tool.

    Args:
        name: Tool name.
        binary_path: Path to the tool binary.
        available: Whether the tool was found.
        version: Tool version string.
        error_message: Error message if tool was not found.
    """

    def __init__(
        self,
        name: str,
        binary_path: str | None = None,
        available: bool = False,
        version: str = "",
        error_message: str = "",
    ) -> None:
        self.name = name
        self.binary_path = binary_path
        self.available = available
        self.version = version
        self.error_message = error_message


def find_tool(name: str) -> ToolInfo:
    """Find a tool in the active quality environment.

    Args:
        name: Executable name.

    Returns:
        Tool availability and executable path.
    """
    binary = shutil.which(name)
    return ToolInfo(
        name=name,
        binary_path=binary,
        available=bool(binary),
        error_message="" if binary else f"{name} not found; run ./lint_code.sh to use pinned tools.",
    )


def discover_tools() -> dict[str, ToolInfo]:
    """Discover the supported Python tools.

    Returns:
        Availability by tool name.
    """
    tools = {name: find_tool(name) for name in ("mypy", "interrogate", "pydoclint", "ruff")}
    tools["attribute-comments"] = ToolInfo("attribute-comments", binary_path="built-in", available=True)
    return tools


# =============================================================================
# Tool Process Helpers
# =============================================================================


def _get_tool_environment() -> dict[str, str]:
    """Build an isolated environment for a Python-based lint tool.

    The repository launcher adds its own Python dependencies to `PYTHONPATH`.
    Tools discovered outside that environment, such as user-installed
    `interrogate` and `pydoclint`, can import incompatible packages and crash
    unless that launcher state is removed.

    Returns:
        Subprocess environment without the launcher's Python runtime state.
    """
    environment = os.environ.copy()
    environment.pop("PYTHONPATH", None)
    environment.pop("PYTHONHOME", None)
    environment.pop("PYTHONNOUSERSITE", None)
    return environment


def _get_process_output(process: subprocess.CompletedProcess[str]) -> str:
    """Combine captured standard output and standard error.

    Args:
        process: Completed subprocess with captured text output.

    Returns:
        Non-empty output streams joined in their conventional display order.
    """
    return "\n".join(output.strip() for output in (process.stdout, process.stderr) if output and output.strip())


def _record_process_failure(
    result: ToolResult,
    tool_name: str,
    process: subprocess.CompletedProcess[str],
    output: str,
) -> None:
    """Record an abnormal tool exit as a lint-runner error.

    Args:
        result: Result object receiving the failure.
        tool_name: Name shown in the failure message.
        process: Failed subprocess.
        output: Combined subprocess output.
    """
    result.errors += 1
    result.messages.append(f"{tool_name} exited unexpectedly with code {process.returncode}.")
    if output:
        result.messages.extend(line for line in output.splitlines() if line.strip() and line not in result.messages)


# =============================================================================
# Source Discovery
# =============================================================================


def _matches_exclude(path: Path, root: Path, exclude_patterns: list[str] | None = None) -> bool:
    """Return whether a path should be excluded from linting.

    Args:
        path: File path to check.
        root: Root directory used to calculate relative paths.
        exclude_patterns: Glob-style path, filename, or directory-name patterns.

    Returns:
        True if the path matches an exclude pattern.
    """
    exclude_patterns = exclude_patterns or []
    try:
        relative = path.relative_to(root)
    except ValueError:
        relative = path
    relative_path = str(relative)

    for pattern in exclude_patterns:
        if fnmatch.fnmatch(relative_path, pattern) or fnmatch.fnmatch(path.name, pattern):
            return True
        if not any(char in pattern for char in "*?[]/\\") and pattern in relative.parts:
            return True
    return False


def list_python_files(directory: Path, exclude_patterns: list[str] | None = None) -> list[Path]:
    """List the Python files in a directory, skipping excluded patterns and directories.

    Args:
        directory: Directory to search recursively.
        exclude_patterns: Glob patterns to exclude in addition to the excluded source directories.

    Returns:
        Sorted Python files that match no exclude pattern.
    """
    exclude_patterns = [*(exclude_patterns or []), *EXCLUDED_PARTS]
    return sorted(
        path
        for path in directory.rglob("*.py")
        if not _matches_exclude(path, directory, exclude_patterns) and not is_excluded_path(path)
    )


def count_python_files(directory: Path, exclude_patterns: list[str] | None = None) -> int:
    """Count Python files in a directory, excluding certain patterns.

    Args:
        directory: Directory to search recursively.
        exclude_patterns: Glob patterns to exclude from the count.

    Returns:
        Number of Python files not matching any exclude pattern.
    """
    return len(list_python_files(directory, exclude_patterns))


# =============================================================================
# Tool Runners
# =============================================================================


_MYPY_SUMMARY = re.compile(r"^Found \d+ errors? in \d+ files?")
_WARP_SUGGESTION = re.compile(r"note: Suggestion: use (?:wp|warp)\.\w*array\w*\[")


def _drop_warp_annotation_errors(lines: list[str]) -> list[str]:
    """Remove mypy errors for Warp kernel array annotations.

    Warp kernels annotate arguments with calls such as ``wp.array(dtype=float)``, which Warp
    requires at runtime but mypy rejects as an invalid type. mypy pairs each such error with a
    note suggesting ``wp.array[...]``; only errors carrying that note are removed.

    Args:
        lines: mypy output lines.

    Returns:
        The lines without Warp annotation errors and their notes.
    """
    kept: list[str] = []
    skip_next = False
    for index, line in enumerate(lines):
        if skip_next:
            skip_next = False
            continue
        following = lines[index + 1] if index + 1 < len(lines) else ""
        if line.endswith("[valid-type]") and _WARP_SUGGESTION.search(following):
            skip_next = True
            continue
        kept.append(line)
    return kept


def run_library_mypy(
    target: Path,
    config_file: Path | None,
    exclude_patterns: list[str],
    tool_info: ToolInfo,
) -> ToolResult | None:
    """Run mypy on library packages under their import names.

    Library packages are staged into their import layout so that cross-package imports and
    compiled binding stubs resolve. Other Python files under the target are checked in place.
    Only targets at or below the library root are staged; broader targets, such as the repository
    root, check library packages in place.

    Args:
        target: Directory or Python file inside the library source root.
        config_file: Path to the repository mypy configuration.
        exclude_patterns: Patterns to exclude from checking.
        tool_info: Information about the mypy tool.

    Returns:
        Combined mypy results, or None when the target contains no library package.
    """
    packages = mypy_staging.discover_packages()
    resolved = target.resolve()
    within = [package for package in packages if resolved == package.source or package.source in resolved.parents]
    contained = [package for package in packages if resolved in package.source.parents]
    if not within and not contained:
        return None
    try:
        base = resolved if resolved.is_dir() else resolved.parent
        staged = mypy_staging.stage(packages, config_file, working_dir=base)
        configured_exclude = _read_mypy_exclude(config_file)
        exclude = re.compile(configured_exclude) if configured_exclude else None
    except (OSError, ValueError, re.error) as error:
        return ToolResult(tool_name="mypy", errors=1, messages=[f"Unable to stage library packages: {error}"])
    # A target inside one package is checked alone; a directory is checked package by package.
    check_paths = [package.import_path / resolved.relative_to(package.source) for package in within] or [
        package.import_path for package in contained
    ]
    result = run_mypy(
        staged.root,
        check_paths,
        staged.config,
        exclude_patterns,
        tool_info,
        staged.root,
        explicit_package_bases=True,
    )
    result.messages = [staged.remap(line, base) for line in result.messages]

    if resolved.is_dir():
        sources = {package.source for package in packages}
        # The configured exclude is matched against source paths here, while the staged run
        # matches it against staged paths, so only layout-independent patterns apply to both.
        others = [
            path
            for path in sorted(resolved.rglob("*.py"))
            if not any(source in path.parents for source in sources)
            and not any(part.startswith(".") or part in EXCLUDED_PARTS for part in path.relative_to(resolved).parts)
            and not is_excluded_path(path)
            and not _matches_exclude(path, resolved, exclude_patterns)
            and not (exclude and exclude.search(path.as_posix()))
        ]
        if others:
            rest = run_mypy(
                resolved, others, config_file, exclude_patterns, tool_info, resolved, explicit_package_bases=True
            )
            result.errors += rest.errors
            result.warnings += rest.warnings
            result.messages.extend(rest.messages)
            result.duration_seconds += rest.duration_seconds
    return result


def _read_mypy_exclude(config_file: Path | None) -> str:
    """Read the ``exclude`` pattern from a mypy configuration.

    Args:
        config_file: mypy configuration file, if any.

    Returns:
        The exclude regular expression, or an empty string.

    Raises:
        ValueError: The configuration is malformed.
    """
    parser = mypy_staging.read_config(config_file)
    return parser.get("mypy", "exclude", fallback="").strip()


def run_mypy(
    python_dir: Path,
    python_files: list[Path] | None,
    config_file: Path | None,
    exclude_patterns: list[str],
    tool_info: ToolInfo,
    cwd: Path,
    explicit_package_bases: bool = False,
) -> ToolResult:
    """Run mypy on a directory.

    Args:
        python_dir: Directory containing Python files to check.
        python_files: Specific Python files to check, or None for all files in python_dir.
        config_file: Path to mypy configuration file.
        exclude_patterns: Patterns to exclude from checking.
        tool_info: Information about the mypy tool.
        cwd: Current working directory for running the command.
        explicit_package_bases: Whether the current directory defines the
            package base for namespace packages.

    Returns:
        ToolResult with errors, warnings, and messages.
    """
    result = ToolResult(tool_name="mypy")

    if not tool_info.available:
        result.skipped = True
        result.skip_reason = tool_info.error_message
        return result

    assert tool_info.binary_path is not None
    cmd = [tool_info.binary_path]
    if explicit_package_bases:
        cmd.append("--explicit-package-bases")
    if config_file and config_file.exists():
        cmd.extend(["--config-file", str(config_file)])

    for pattern in exclude_patterns:
        cmd.extend(["--exclude", pattern])

    if python_files:
        cmd.extend([str(p) for p in python_files])
    else:
        cmd.append(str(python_dir))

    env = _get_tool_environment()

    start_time = time.time()
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, cwd=cwd, env=env)
        result.duration_seconds = time.time() - start_time

        output = _get_process_output(proc)
        lines = output.splitlines()
        kept = _drop_warp_annotation_errors(lines)
        dropped_errors = sum(": error:" in line for line in lines) - sum(": error:" in line for line in kept)
        for line in kept:
            if _MYPY_SUMMARY.match(line):
                # The summary counts filtered errors; the runner reports its own totals.
                continue
            if ": error:" in line:
                result.errors += 1
                result.messages.append(line)
            elif ": warning:" in line:
                result.warnings += 1
                result.messages.append(line)
            elif line.strip() and not line.startswith("Success"):
                result.messages.append(line)

        # Exit code 1 with no remaining errors is expected when every error was filtered.
        if proc.returncode not in (0, 1) or (proc.returncode == 1 and result.errors == 0 and not dropped_errors):
            _record_process_failure(result, "mypy", proc, output)

    except Exception as e:
        result.errors = 1
        result.messages.append(f"Unable to run mypy: {e}")

    return result


def run_interrogate(
    python_dir: Path,
    python_files: list[Path] | None,
    tool_info: ToolInfo,
    cwd: Path,
) -> ToolResult:
    """Run interrogate on a directory.

    Args:
        python_dir: Directory containing Python files to check.
        python_files: Specific Python files to check, or None for all files in python_dir.
        tool_info: Information about the interrogate tool.
        cwd: Current working directory for running the command.

    Returns:
        ToolResult with errors, coverage, and messages.
    """
    result = ToolResult(tool_name="interrogate")

    if not tool_info.available:
        result.skipped = True
        result.skip_reason = tool_info.error_message
        return result

    assert tool_info.binary_path is not None
    cmd = [
        tool_info.binary_path,
        "--verbose",
        "--fail-under={}".format(INTERROGATE_CONFIG["fail_under"]),
    ]

    if INTERROGATE_CONFIG["ignore_init_method"]:
        cmd.append("--ignore-init-method")
    if INTERROGATE_CONFIG["ignore_init_module"]:
        cmd.append("--ignore-init-module")
    if INTERROGATE_CONFIG["ignore_magic"]:
        cmd.append("--ignore-magic")
    if INTERROGATE_CONFIG["ignore_private"]:
        cmd.append("--ignore-private")

    for exclude in INTERROGATE_CONFIG["exclude"]:
        cmd.extend(["--exclude", exclude])
    # interrogate resolves each exclude to an absolute path and matches it as a prefix of every walked file, so anchor
    # both a direct child and a nested directory at python_dir; the trailing "*" keeps "dist" from matching "dist_utils".
    # Resolve first so interrogate has no symlinks left to resolve, then keep wildcard characters in the path literal.
    root = Path(glob.escape(str(python_dir.resolve())))
    for part in sorted(EXCLUDED_PARTS):
        cmd.extend(["--exclude", str(root / part / "*"), "--exclude", str(root / "*" / part / "*")])
    for tree in EXCLUDED_TREES:
        cmd.extend(["--exclude", str(Path(glob.escape(str((REPO_ROOT / tree).resolve()))) / "*")])

    if python_files:
        cmd.extend([str(p) for p in python_files])
    else:
        cmd.append(str(python_dir))

    start_time = time.time()
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            cwd=cwd,
            env=_get_tool_environment(),
        )
        result.duration_seconds = time.time() - start_time

        output = _get_process_output(proc)

        # Parse output for coverage percentage
        if output:
            for line in output.splitlines():
                result.messages.append(line)
                # Look for coverage line like "TOTAL ... 85.0%"
                if "%" in line and "TOTAL" in line:
                    match = re.search(r"(\d+(?:\.\d+)?)%", line)
                    if match:
                        result.coverage = float(match.group(1))
                elif "actual" in line.lower():
                    match = re.search(r"actual:\s*(\d+(?:\.\d+)?)%", line, flags=re.IGNORECASE)
                    if match:
                        result.coverage = float(match.group(1))

        # interrogate returns non-zero when coverage is below the threshold.
        if proc.returncode != 0:
            if result.coverage is not None and result.coverage < INTERROGATE_CONFIG["fail_under"]:
                result.errors = 1
            else:
                _record_process_failure(result, "interrogate", proc, output)

    except Exception as e:
        result.errors = 1
        result.messages.append(f"Unable to run interrogate: {e}")

    return result


def run_pydoclint(
    python_dir: Path,
    python_files: list[Path] | None,
    tool_info: ToolInfo,
    cwd: Path,
) -> ToolResult:
    """Run pydoclint on a directory.

    pydoclint validates that docstrings match function signatures and enforces
    that types are NOT included in docstrings (types belong in signatures only).

    Args:
        python_dir: Directory containing Python files to check.
        python_files: Specific Python files to check, or None for all files in python_dir.
        tool_info: Information about the pydoclint tool.
        cwd: Current working directory for running the command.

    Returns:
        ToolResult with errors and messages.
    """
    result = ToolResult(tool_name="pydoclint")

    if not tool_info.available:
        result.skipped = True
        result.skip_reason = tool_info.error_message
        return result

    assert tool_info.binary_path is not None
    cmd = [
        tool_info.binary_path,
        "--style={}".format(PYDOCLINT_CONFIG["style"]),
        "--arg-type-hints-in-docstring={}".format(str(PYDOCLINT_CONFIG["arg_type_hints_in_docstring"]).lower()),
        "--arg-type-hints-in-signature={}".format(str(PYDOCLINT_CONFIG["arg_type_hints_in_signature"]).lower()),
        "--check-return-types={}".format(str(PYDOCLINT_CONFIG["check_return_types"]).lower()),
        "--check-yield-types={}".format(str(PYDOCLINT_CONFIG["check_yield_types"]).lower()),
        "--require-return-section-when-returning-nothing={}".format(
            str(PYDOCLINT_CONFIG["require_return_section_when_returning_nothing"]).lower()
        ),
        "--skip-checking-short-docstrings={}".format(str(PYDOCLINT_CONFIG["skip_checking_short_docstrings"]).lower()),
        "--skip-checking-raises={}".format(str(PYDOCLINT_CONFIG["skip_checking_raises"]).lower()),
        "--check-class-attributes={}".format(str(PYDOCLINT_CONFIG["check_class_attributes"]).lower()),
        "--show-filenames-in-every-violation-message={}".format(
            str(PYDOCLINT_CONFIG["show_filenames_in_every_violation_message"]).lower()
        ),
    ]

    cmd.extend(["--exclude", "|".join([*PYDOCLINT_CONFIG["exclude"], EXCLUDED_DIRECTORY_PATTERN])])

    if python_files:
        cmd.extend([str(p) for p in python_files])
    else:
        cmd.append(str(python_dir))

    start_time = time.time()
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            cwd=cwd,
            env=_get_tool_environment(),
        )
        result.duration_seconds = time.time() - start_time

        output = _get_process_output(proc)
        if output:
            for line in output.splitlines():
                if re.search(r":\s+DOC\d+:", line):
                    result.errors += 1
                    result.messages.append(line)

        # pydoclint returns 1 for violations. Any other non-zero exit, or an
        # exit without a parseable violation, is a tool execution failure.
        has_traceback = bool(re.search(r"(?m)^Traceback \(most recent call last\):", output))
        if proc.returncode not in (0, 1) or has_traceback or (proc.returncode == 1 and result.errors == 0):
            _record_process_failure(result, "pydoclint", proc, output)

    except Exception as e:
        result.errors = 1
        result.messages.append(f"Unable to run pydoclint: {e}")

    return result


def run_attribute_comments(python_dir: Path, files: list[Path] | None) -> ToolResult:
    """Report ``#:`` attribute comments that Sphinx does not attach to an attribute.

    Args:
        python_dir: Directory containing Python files to check.
        files: Specific Python files to check, or None for all files in python_dir.

    Returns:
        ToolResult with one message per misplaced comment block.
    """
    result = ToolResult(tool_name="attribute-comments")
    start_time = time.time()
    for path in files if files is not None else list_python_files(python_dir):
        result.messages.extend(attribute_comments.check_file(path))
    result.errors = len(result.messages)
    result.duration_seconds = time.time() - start_time
    return result


def _rule_in_group(rule: str, group: str) -> bool:
    """Check whether a Ruff rule code or prefix belongs to a rule group.

    Args:
        rule: Rule code or prefix from the selection, for example ``D``, ``DOC501``, or ``C4``.
        group: Rule group prefix, for example ``D`` or ``DOC``.

    Returns:
        True if the rule is the group itself or the group followed by a number, so ``D`` does not
        match ``DOC501``.
    """
    return rule.startswith(group) and (len(rule) == len(group) or rule[len(group)].isdigit())


def run_ruff(
    python_dir: Path,
    python_files: list[Path] | None,
    tool_info: ToolInfo,
    cwd: Path,
    fix: bool = False,
    cleanup: bool = False,
    ruff_select: list[str] | None = None,
) -> ToolResult:
    """Run ruff on a directory.

    ruff checks for docstring style, type annotations, naming, and code quality:
    - D: pydocstyle rules for docstring style (Google convention)
    - DOC: exceptions missing from Raises sections (Ruff preview DOC501)
    - ANN: flake8-annotations rules (require type annotations on all functions/methods)
    - UP: pyupgrade rules for modern annotations, syntax, and f-strings
    - E: pycodestyle error rules (None comparisons, bare except)
    - B: flake8-bugbear rules (mutable defaults)
    - N: pep8-naming conventions (PascalCase classes, snake_case functions)
    - C4: flake8-comprehensions rules
    - RET: return statement hygiene
    - SIM: flake8-simplify rules
    Cleanup rules (enabled by default, disable with --no-ruff-clean):
    - F401: Remove unused imports
    - PIE790: Remove unnecessary pass statements

    Args:
        python_dir: Directory containing Python files to check.
        python_files: Specific Python files to check, or None for all files in python_dir.
        tool_info: Information about the ruff tool.
        cwd: Current working directory for running the command.
        fix: If True, automatically fix issues.
        cleanup: If True, include cleanup rules.
        ruff_select: If provided, only include rules whose code starts with one of
            these prefixes (e.g. ``["D", "ANN"]``).

    Returns:
        ToolResult with errors, warnings, and messages.
    """
    result = ToolResult(tool_name="ruff")

    if not tool_info.available:
        result.skipped = True
        result.skip_reason = tool_info.error_message
        return result

    # Build select rules string
    select_rules = list(ruff_config()["lint"]["select"])
    if cleanup:
        select_rules.extend(RUFF_CLEANUP_SELECT)
    select_rules = sorted(set(select_rules))

    # Filter to only the requested rule groups
    if ruff_select:
        prefixes = [p.upper() for p in ruff_select]
        select_rules = [r for r in select_rules if any(_rule_in_group(r, p) for p in prefixes)]
        if not select_rules:
            result.skipped = True
            result.skip_reason = (
                f"No rules match --ruff-select {' '.join(ruff_select)}. "
                "Use --ruff-list-groups to see available groups."
            )
            return result
    select_rules_arg = ",".join(select_rules)

    assert tool_info.binary_path is not None
    # A command-line selection replaces the configured selection, so rule groups and cleanup rules apply. It
    # also drops the configured ignores, which are repeated here; per-file ignores and other settings still apply.
    cmd = [
        tool_info.binary_path,
        "check",
        "--no-cache",
        f"--config={PYPROJECT}",
        f"--select={select_rules_arg}",
        "--ignore={}".format(",".join(ruff_config()["lint"]["ignore"])),
        "--output-format=concise",
        "--fix" if fix else "--no-fix",
    ]
    for exclude in sorted(EXCLUDED_PARTS):
        cmd.extend(["--exclude", exclude])
    # Ruff matches relative patterns from its working directory, which may lie inside an excluded tree's parent.
    for tree in EXCLUDED_TREES:
        cmd.extend(["--exclude", glob.escape(str(REPO_ROOT / tree))])

    if python_files:
        cmd.extend([str(p) for p in python_files])
    else:
        cmd.append(str(python_dir))

    start_time = time.time()
    try:
        proc = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            cwd=cwd,
            env=_get_tool_environment(),
        )
        result.duration_seconds = time.time() - start_time

        output = _get_process_output(proc)
        diagnostic_pattern = re.compile(r"^.+:\d+:\d+:\s+[A-Z]+\d+\s+")
        for line in output.splitlines():
            if diagnostic_pattern.match(line):
                result.errors += 1
                result.messages.append(line)

        # Ruff returns 1 for lint violations and 2 for configuration or
        # execution failures.
        if proc.returncode not in (0, 1) or (proc.returncode == 1 and result.errors == 0):
            _record_process_failure(result, "ruff", proc, output)

    except Exception as e:
        result.errors = 1
        result.messages.append(f"Unable to run ruff: {e}")

    return result


# =============================================================================
# Main Runner
# =============================================================================


def run_tools_on_directory(
    target: Path,
    tools: dict[str, ToolInfo],
    enabled_tools: set[str],
    mypy_config: Path | None,
    exclude_patterns: list[str],
    fix: bool = False,
    cleanup: bool = False,
    ruff_select: list[str] | None = None,
) -> TargetResult:
    """Run all enabled tools directly on an arbitrary directory or file.

    Each target is checked using its own directory as the working directory.

    Args:
        target: Path to a directory (recursively scanned) or single .py file.
        tools: Dictionary mapping tool names to ToolInfo objects.
        enabled_tools: Set of tool names to run.
        mypy_config: Path to mypy configuration file.
        exclude_patterns: List of patterns to exclude from checking.
        fix: If True, automatically fix issues where supported.
        cleanup: If True, include ruff cleanup rules.
        ruff_select: If provided, only run these ruff rule groups.

    Returns:
        TargetResult with results from all enabled tools.
    """
    result = TargetResult(name=target.name, path=str(target))

    if target.is_file():
        python_dir = target.parent
        python_files: list[Path] | None = [target]
        result.files_checked = 1
    else:
        python_dir = target
        python_files = None
        result.files_checked = count_python_files(target, exclude_patterns)
        if result.files_checked == 0:
            result.skipped = True
            result.skip_reason = "No Python files found"
            return result

    cwd = target if target.is_dir() else target.parent
    start_time = time.time()

    if "mypy" in enabled_tools:
        library_result = None
        resolved = target.resolve()
        libraries = LIBRARIES_DIR.resolve()
        if tools["mypy"].available and (resolved == libraries or libraries in resolved.parents):
            library_result = run_library_mypy(target, mypy_config, exclude_patterns, tools["mypy"])
        result.tool_results["mypy"] = library_result or run_mypy(
            python_dir,
            python_files,
            mypy_config,
            exclude_patterns,
            tools["mypy"],
            cwd,
            explicit_package_bases=True,
        )

    if "interrogate" in enabled_tools:
        result.tool_results["interrogate"] = run_interrogate(python_dir, python_files, tools["interrogate"], cwd)

    if "pydoclint" in enabled_tools:
        result.tool_results["pydoclint"] = run_pydoclint(python_dir, python_files, tools["pydoclint"], cwd)

    if "attribute-comments" in enabled_tools:
        result.tool_results["attribute-comments"] = run_attribute_comments(python_dir, python_files)

    if "ruff" in enabled_tools:
        result.tool_results["ruff"] = run_ruff(
            python_dir, python_files, tools["ruff"], cwd, fix=fix, cleanup=cleanup, ruff_select=ruff_select
        )

    result.duration_seconds = time.time() - start_time
    return result


# =============================================================================
# Output Formatting
# =============================================================================


def print_tool_availability(tools: dict[str, ToolInfo], use_color: bool = True) -> None:
    """Print tool availability status.

    Args:
        tools: Dictionary mapping tool names to ToolInfo objects.
        use_color: Whether to use colored output.
    """
    print("\nTool availability:")
    for name, info in tools.items():
        if info.available:
            status = colorize("available", Colors.GREEN, use_color)
            path = colorize(f"({info.binary_path})", Colors.DIM, use_color)
            print(f"  {name}: {status} {path}")
        else:
            status = colorize("NOT FOUND", Colors.RED, use_color)
            print(f"  {name}: {status} - {info.error_message}")


def print_summary(
    results: list[TargetResult],
    enabled_tools: set[str],
    use_color: bool = True,
    errors_only: bool = False,
) -> None:
    """Print a summary of all results.

    Args:
        results: List of TargetResult objects from each target.
        enabled_tools: Set of tool names that were run.
        use_color: Whether to use colored output.
        errors_only: If True, only show targets with errors in the summary table.
    """
    total_targets = len(results)
    passed = sum(1 for r in results if not r.has_errors and not r.skipped)
    failed = sum(1 for r in results if r.has_errors)
    skipped = sum(1 for r in results if r.skipped)
    total_time = sum(r.duration_seconds for r in results)

    # Print errors grouped by tool and target
    failed_results = [r for r in results if r.has_errors]
    if failed_results:
        for tool_name in enabled_tools:
            tool_errors = [
                (r, r.tool_results[tool_name])
                for r in failed_results
                if tool_name in r.tool_results and r.tool_results[tool_name].errors > 0
            ]

            if tool_errors:
                print("\n" + "=" * 80)
                print(f"{tool_name.upper()} ERRORS")
                print("=" * 80)

                for ext_result, tool_result in tool_errors:
                    print(f"\n## {ext_result.name} ({tool_result.errors} errors)")
                    for msg in tool_result.messages:
                        print(f"  {msg}")

    # Print skipped tools summary
    skipped_tools_info: dict[str, list[tuple[str, str]]] = {}  # tool_name -> [(ext_name, reason), ...]
    for r in results:
        for tool_name, tr in r.tool_results.items():
            if tr.skipped:
                if tool_name not in skipped_tools_info:
                    skipped_tools_info[tool_name] = []
                skipped_tools_info[tool_name].append((r.name, tr.skip_reason))

    if skipped_tools_info:
        print("\n" + "=" * 80)
        print("SKIPPED TOOLS")
        print("=" * 80)
        for tool_name, skip_list in sorted(skipped_tools_info.items()):
            print(f"\n  {tool_name} ({len(skip_list)} skipped):")
            # Show unique skip reasons
            reasons = {reason for _, reason in skip_list}
            for reason in reasons:
                print(f"    - {colorize(reason, Colors.YELLOW, use_color)}")

    # Print coverage summary for interrogate
    if "interrogate" in enabled_tools:
        coverage_results = [
            (r.name, r.tool_results["interrogate"].coverage)
            for r in results
            if "interrogate" in r.tool_results
            and r.tool_results["interrogate"].coverage is not None
            and not r.tool_results["interrogate"].skipped
        ]
        if coverage_results:
            print("\n" + "=" * 80)
            print("DOCSTRING COVERAGE (interrogate)")
            print("=" * 80)
            for name, coverage in sorted(coverage_results, key=lambda x: x[1] or 0):
                color = Colors.GREEN if coverage >= 80 else Colors.YELLOW if coverage >= 50 else Colors.RED
                print("  {}: {}".format(name, colorize(f"{coverage:.1f}%", color, use_color)))

    # Print summary table
    print("\n" + "=" * 80)
    print("SUMMARY")
    print("=" * 80)

    for result in results:
        if errors_only and not result.has_errors and not result.skipped:
            continue

        if result.skipped:
            status = colorize("SKIP", Colors.YELLOW, use_color)
            detail = result.skip_reason
        elif not result.has_errors:
            status = colorize("PASS", Colors.GREEN, use_color)
            tool_summary = []
            for tool_name in enabled_tools:
                if tool_name in result.tool_results:
                    tr = result.tool_results[tool_name]
                    if not tr.skipped:
                        if tool_name == "interrogate" and tr.coverage is not None:
                            tool_summary.append(f"{tool_name}:{tr.coverage:.0f}%")
                        else:
                            tool_summary.append(f"{tool_name}:ok")
            detail = ", ".join(tool_summary) if tool_summary else f"{result.files_checked} files"
        else:
            status = colorize("FAIL", Colors.RED, use_color)
            err_labels: list[str] = []
            tool_skipped: list[str] = []
            for tool_name in enabled_tools:
                if tool_name in result.tool_results:
                    tr = result.tool_results[tool_name]
                    if tr.errors > 0:
                        err_labels.append(f"{tool_name}:{tr.errors}")
                    elif tr.skipped:
                        tool_skipped.append(f"{tool_name}:skip")
            parts: list[str] = err_labels + tool_skipped
            detail = ", ".join(parts) if parts else "errors found"

        print(f"  [{status}] {result.name}: {detail}")

    print(f"\nTotal: {total_targets} targets, {passed} passed, {failed} failed, {skipped} skipped")
    print(f"Time: {total_time:.2f}s")


def save_json_report(results: list[TargetResult], output_path: Path) -> None:
    """Save results as a JSON report.

    Args:
        results: List of TargetResult objects to serialize.
        output_path: Path to write the JSON file.
    """
    report = {
        "summary": {
            "total_targets": len(results),
            "passed": sum(1 for r in results if not r.has_errors and not r.skipped),
            "failed": sum(1 for r in results if r.has_errors),
            "skipped": sum(1 for r in results if r.skipped),
        },
        "targets": [
            {
                "name": r.name,
                "path": r.path,
                "files_checked": r.files_checked,
                "total_errors": r.total_errors,
                "duration_seconds": r.duration_seconds,
                "skipped": r.skipped,
                "skip_reason": r.skip_reason,
                "tools": {
                    name: {
                        "errors": tr.errors,
                        "warnings": tr.warnings,
                        "messages": tr.messages,
                        "coverage": tr.coverage,
                        "duration_seconds": tr.duration_seconds,
                        "skipped": tr.skipped,
                        "skip_reason": tr.skip_reason,
                    }
                    for name, tr in r.tool_results.items()
                },
            }
            for r in results
        ],
    }

    with open(output_path, "w") as f:
        json.dump(report, f, indent=2)

    print(f"\nJSON report saved to: {output_path}")


# =============================================================================
# Command-line interface
# =============================================================================


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Configure the standalone lint command.

    Args:
        parser: ArgumentParser to configure with command-line arguments.
    """
    parser.description = (
        "Run Python linting tools on libraries, examples, applications, benchmarks, CLI sources, and tools "
        "(mypy, interrogate, pydoclint, attribute-comments, ruff). "
        "Ruff enforces docstring style (Google convention), type annotations (ANN), modern annotations, "
        "naming, pycodestyle, bugbear, comprehensions, return hygiene, and simplify rules by default. "
        "Ruff cleanup rules for unused imports/pass removal are enabled by default; "
        "use --no-ruff-clean to disable."
    )

    # Target selection
    parser.add_argument(
        "--path",
        action="extend",
        nargs="+",
        type=Path,
        help="Run linting on one or more arbitrary directories/files instead of "
        "the maintained source roots (e.g., tools/checks). Repeat to add more paths.",
    )

    parser.add_argument(
        "--diff-only",
        action="store_true",
        help="Only run tools on files with a diff (staged, unstaged, or untracked)",
    )

    # Tool selection (if none specified, all are enabled)
    parser.add_argument(
        "--mypy",
        action="store_true",
        help="Run mypy type checking",
    )
    parser.add_argument(
        "--interrogate",
        action="store_true",
        help="Run interrogate docstring coverage",
    )
    parser.add_argument(
        "--pydoclint",
        action="store_true",
        help="Run pydoclint to validate docstrings don't contain types (types belong in signatures)",
    )
    parser.add_argument(
        "--attribute-comments",
        action="store_true",
        help="Check that each Sphinx '#:' attribute comment is directly above the attribute it documents",
    )
    parser.add_argument(
        "--ruff",
        action="store_true",
        help="Run ruff to check docstring style, modern type annotations, and code quality",
    )
    parser.add_argument(
        "--ruff-clean",
        dest="ruff_clean",
        action="store_true",
        default=True,
        help="Include ruff cleanup rules (enabled by default)",
    )
    parser.add_argument(
        "--no-ruff-clean",
        dest="ruff_clean",
        action="store_false",
        help="Disable ruff cleanup rules",
    )
    parser.add_argument(
        "--ruff-select",
        nargs="+",
        metavar="GROUP",
        help="Only check specific ruff rule groups (e.g., D ANN UP). "
        "Use --ruff-list-groups to see available groups.",
    )
    parser.add_argument(
        "--ruff-list-groups",
        action="store_true",
        help="List available ruff rule groups and exit",
    )

    # Configuration
    parser.add_argument(
        "--mypy-config",
        help="Path to mypy configuration file (default: tools/checks/.mypy.ini)",
    )
    parser.add_argument(
        "--exclude",
        nargs="+",
        default=[],
        help="Regex patterns to exclude from mypy checking",
    )

    # Fix options
    parser.add_argument(
        "--fix",
        action="store_true",
        help="Automatically fix issues where supported (currently: ruff)",
    )

    # Output options
    parser.add_argument(
        "--errors-only",
        action="store_true",
        help="Only show targets with errors in summary",
    )
    parser.add_argument(
        "--json-output",
        "-j",
        help="Save results to JSON file",
    )
    parser.add_argument(
        "--no-color",
        action="store_true",
        help="Disable colored output",
    )
    parser.add_argument(
        "--keep-going",
        "-k",
        action="store_true",
        help="Return exit code 0 even if errors are found (report all issues without failing)",
    )


def run(args: argparse.Namespace) -> int:
    """Run selected Python checks.

    Args:
        args: Parsed lint command arguments.

    Returns:
        Nonzero when checks fail, unless reporting-only mode was requested.
    """
    use_color = not args.no_color

    # Handle --ruff-list-groups: print groups and exit
    if args.ruff_list_groups:
        print("\nAvailable ruff rule groups (use with --ruff-select):\n")
        all_rules = list(ruff_config()["lint"]["select"]) + RUFF_CLEANUP_SELECT
        for prefix, description in sorted(RUFF_RULE_GROUPS.items()):
            matching = sorted(r for r in all_rules if _rule_in_group(r, prefix))
            rules_str = ", ".join(matching) if len(matching) <= 8 else f"{len(matching)} rules"
            print(f"  {prefix:5s}  {description}")
            print(f"         rules: {rules_str}")
        return 0

    # --ruff-select implies --ruff
    if args.ruff_select:
        args.ruff = True

    # Determine which tools to run
    tool_flags = {
        "mypy": args.mypy,
        "interrogate": args.interrogate,
        "pydoclint": args.pydoclint,
        "attribute-comments": args.attribute_comments,
        "ruff": args.ruff,
    }
    # If no specific tools requested, run all
    if not any(tool_flags.values()):
        enabled_tools = set(tool_flags.keys())
    else:
        enabled_tools = {name for name, enabled in tool_flags.items() if enabled}

    # Discover available tools
    tools = discover_tools()

    # Print tool availability
    print_tool_availability(tools, use_color)

    # Check if any enabled tools are missing
    missing_tools = [name for name in enabled_tools if not tools[name].available]
    if missing_tools:
        print(
            colorize(
                "\nWarning: Some tools not available: {}".format(", ".join(missing_tools)), Colors.YELLOW, use_color
            )
        )
        print("Run lint through ./lint_code.sh or lint_code.bat to install the required tools.\n")
        return 1

    # Determine mypy config file
    mypy_config = None
    if args.mypy_config:
        mypy_config = Path(args.mypy_config)
    else:
        mypy_config = Path(__file__).with_name(".mypy.ini")

    if "mypy" in enabled_tools and not mypy_config.is_file():
        print(f"Error: mypy configuration does not exist: {mypy_config}")
        return 1

    exclude_patterns = args.exclude

    # ---- Path mode: lint arbitrary directories/files ----
    targets = [p.resolve() for p in (args.path or default_targets())]
    if args.diff_only:
        targets = [
            path
            for path in sorted(get_uncommitted_files())
            if path.is_file()
            and path.suffix == ".py"
            and not is_excluded_path(path)
            and (args.path or is_source(path))
            and any(path.resolve() == root or root in path.resolve().parents for root in targets)
        ]
    if targets:
        for t in targets:
            if not t.exists():
                print(f"Error: path does not exist: {t}")
                return 1

        # Excluded directories stay unchecked even when a path names them or a file inside them.
        for path in targets:
            if is_excluded_path(path):
                print(f"Skipping {path}: code checks exclude it (tools/checks/source_scope.py)", file=sys.stderr)
        targets = [path for path in targets if (path.is_dir() or path.suffix == ".py") and not is_excluded_path(path)]
        print(
            colorize(
                "\nRunning {} on {} path(s)...".format(", ".join(sorted(enabled_tools)), len(targets)),
                Colors.CYAN,
                use_color,
            )
        )
        if args.fix:
            print(colorize("Fix mode enabled: ruff will auto-fix issues", Colors.YELLOW, use_color))
            if args.ruff_clean:
                print(colorize("Ruff cleanup enabled: unused imports and pass removal", Colors.DIM, use_color))
        if args.ruff_select and "ruff" in enabled_tools:
            print(colorize(f"Ruff rule groups: {' '.join(args.ruff_select)}", Colors.DIM, use_color))
        if mypy_config and "mypy" in enabled_tools:
            print(colorize(f"Using mypy config: {mypy_config}", Colors.DIM, use_color))

        results: list[TargetResult] = []
        for i, target in enumerate(targets, 1):
            progress = f"[{i}/{len(targets)}]"
            print(f"  {progress} Checking {target}...", end=" ", flush=True)

            result = run_tools_on_directory(
                target=target,
                tools=tools,
                enabled_tools=enabled_tools,
                mypy_config=mypy_config,
                exclude_patterns=exclude_patterns,
                fix=args.fix,
                cleanup=args.ruff_clean,
                ruff_select=args.ruff_select,
            )
            results.append(result)

            if result.skipped:
                print(colorize("skipped", Colors.YELLOW, use_color))
            elif not result.has_errors:
                print(colorize("ok", Colors.GREEN, use_color))
            else:
                error_summary = ", ".join(
                    f"{name}:{tr.errors}" for name, tr in result.tool_results.items() if tr.errors > 0
                )
                print(colorize(error_summary, Colors.RED, use_color))

        # Print summary
        print_summary(results, enabled_tools, use_color=use_color, errors_only=args.errors_only)

        if args.json_output:
            save_json_report(results, Path(args.json_output))

        total_errors = sum(r.total_errors for r in results)
        if args.keep_going:
            return 0
        return 1 if total_errors > 0 else 0

    return 0


def main() -> int:
    """Main entry point for standalone execution.

    Returns:
        0 on success, 1 if linting errors were found.
    """
    parser = argparse.ArgumentParser(
        description="Run Python linting tools on library sources.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__,
    )

    add_arguments(parser)
    args = parser.parse_args()

    return run(args)


if __name__ == "__main__":
    sys.exit(main())
