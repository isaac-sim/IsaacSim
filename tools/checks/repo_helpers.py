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

"""Repository layout, TOML parsing, and Git helpers for Isaac Sim tools.

Provides shared helpers for library pre-merge checks and repository validators.
"""

from __future__ import annotations

import platform
import subprocess
from pathlib import Path

# ---------------------------------------------------------------------------
# Repository layout
# ---------------------------------------------------------------------------

REPO_ROOT = Path(__file__).resolve().parents[2]

LIBRARIES_DIR = REPO_ROOT / "source" / "libraries"
_IS_WINDOWS = platform.system() == "Windows"


def get_merge_base(base_ref: str, repo_root: Path | None = None) -> str | None:
    """Return the merge base between ``base_ref`` and ``HEAD``.

    Args:
        base_ref: Base branch or ref to compare against.
        repo_root: Repository in which to run Git. Defaults to :data:`REPO_ROOT`.

    Returns:
        Merge-base commit hash, or None when it cannot be resolved.
    """
    root = REPO_ROOT if repo_root is None else repo_root
    proc = subprocess.run(
        ["git", "merge-base", base_ref, "HEAD"], capture_output=True, text=True, cwd=root, check=False
    )
    return proc.stdout.strip() if proc.returncode == 0 else None


def read_text_at_ref(ref: str, path: Path, repo_root: Path | None = None) -> str | None:
    """Read a text file from a Git tree.

    Args:
        ref: Git tree-ish containing the file.
        path: Repository-relative path to read.
        repo_root: Repository in which to run Git. Defaults to :data:`REPO_ROOT`.

    Returns:
        File contents, or None when the file cannot be read.
    """
    root = REPO_ROOT if repo_root is None else repo_root
    proc = subprocess.run(
        ["git", "show", f"{ref}:{path.as_posix()}"], capture_output=True, text=True, cwd=root, check=False
    )
    return proc.stdout if proc.returncode == 0 else None


def _git_diff_names(extra_args: list[str]) -> set[Path]:
    """Return added, deleted, and modified paths, treating renames as both sides.

    Args:
        extra_args: Extra arguments to pass to git diff.

    Returns:
        Set of resolved file paths.
    """
    return _git_paths(["diff", "--no-renames", "--name-only", "--diff-filter=ADMT", *extra_args])


def _git_paths(arguments: list[str]) -> set[Path]:
    """Read NUL-separated Git paths, raising on failed discovery.

    Args:
        arguments: Git subcommand and options.

    Returns:
        Absolute repository paths.

    Raises:
        ValueError: Git change discovery exits with a nonzero status.
    """
    proc = subprocess.run(["git", *arguments, "-z"], capture_output=True, text=True, cwd=REPO_ROOT)
    if proc.returncode:
        raise ValueError(f"Git change discovery failed: {proc.stderr.strip()}")
    return {REPO_ROOT / name for name in proc.stdout.split("\0") if name}


def _uncommitted_files() -> set[Path]:
    """Return staged and unstaged tracked working-tree changes.

    Returns:
        Set of modified file paths.
    """
    return _git_diff_names([]) | _git_diff_names(["--staged"])


def _untracked_files() -> set[Path]:
    """Return new files that are not yet tracked by git.

    Returns:
        Set of untracked file paths.
    """
    return _git_paths(["ls-files", "--others", "--exclude-standard"])


def get_uncommitted_files() -> set[Path]:
    """Return staged, unstaged, and untracked files in the working tree.

    This is useful for ``--diff-only`` modes that need the full set of
    locally-changed files (modified *and* newly created).

    Returns:
        Set of file paths.
    """
    return _uncommitted_files() | _untracked_files()


def _ref_exists(ref: str) -> bool:
    """Check whether a git ref (branch, tag, or commit) exists.

    Args:
        ref: Git ref to verify.

    Returns:
        True if the ref exists, otherwise False.
    """
    proc = subprocess.run(
        ["git", "rev-parse", "--verify", "--quiet", ref],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
    )
    return proc.returncode == 0


def _list_remotes() -> list[str]:
    """List configured git remote names.

    Returns:
        List of remote names.
    """
    proc = subprocess.run(
        ["git", "remote"],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
    )
    if proc.returncode != 0:
        return []
    return [r.strip() for r in proc.stdout.strip().splitlines() if r.strip()]


def _current_branch() -> str | None:
    """Return the current branch's short name, or None when detached/unavailable.

    Returns:
        The current branch name (e.g. ``feature/my-change``), or None when
        HEAD is detached or the name cannot be resolved.
    """
    proc = subprocess.run(
        ["git", "rev-parse", "--abbrev-ref", "HEAD"],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
    )
    if proc.returncode != 0:
        return None
    name = proc.stdout.strip()
    if not name or name == "HEAD":
        return None
    return name


def _tracking_branch() -> str | None:
    """Return the current branch's configured upstream ref, if any.

    Resolves the symbolic ``@{u}`` ref (e.g. ``upstream/develop``) so the
    branch's own tracking configuration takes priority over remote-name
    heuristics. This keeps auto-detection accurate even when a stale remote
    (such as a fork's ``origin``) is far behind the integration branch.

    Returns:
        The upstream ref name if configured and resolvable, otherwise None.
    """
    proc = subprocess.run(
        ["git", "rev-parse", "--abbrev-ref", "--symbolic-full-name", "@{u}"],
        capture_output=True,
        text=True,
        cwd=REPO_ROOT,
    )
    if proc.returncode != 0:
        return None
    ref = proc.stdout.strip()
    if not ref or not _ref_exists(ref):
        return None
    return ref


def _upstream_is_current_branch(tracking_ref: str) -> bool:
    """Return True if the upstream ref is the remote copy of the current branch.

    A feature branch that has been pushed normally tracks
    ``<remote>/<same-branch-name>`` (e.g. ``origin/feature/my-change`` while
    on ``feature/my-change``). That upstream is the branch itself, not an
    integration branch, so diffing against it yields no changes and it must not
    be used as the base. A genuine integration upstream (e.g.
    ``upstream/develop``) does not match the current branch name and is kept.

    Args:
        tracking_ref: Upstream ref resolved from ``@{u}`` (e.g.
            ``origin/feature/my-change``).

    Returns:
        True when ``tracking_ref`` equals ``<remote>/<current-branch>`` for any
        configured remote, otherwise False.
    """
    branch = _current_branch()
    if not branch:
        return False
    return any(tracking_ref == f"{remote}/{branch}" for remote in _list_remotes())


def detect_base_branch() -> str | None:
    """Auto-detect the mainline integration branch this feature branch diverged from.

    Detection order:
      1. The current branch's configured upstream (``@{u}``), when set and when
         it is *not* the remote copy of the current branch itself. This honors a
         real integration upstream (e.g. ``upstream/develop``) while ignoring the
         common case of a pushed feature branch tracking ``<remote>/<same-name>``
         (e.g. ``origin/feature/my-change``), which would otherwise diff the
         branch against itself and report no changes.
      2. Fallback heuristic per remote: develop, main, master.
         Remote priority: ``upstream``, ``origin``, then any others alphabetically.

    Returns:
        Base branch ref if found, otherwise None.
    """
    tracking = _tracking_branch()
    if tracking and not _upstream_is_current_branch(tracking):
        return tracking

    remotes = _list_remotes()
    if not remotes:
        for name in ["develop", "main", "master"]:
            if _ref_exists(name):
                return name
        return None

    preferred = []
    for pref in ["upstream", "origin"]:
        if pref in remotes:
            preferred.append(pref)
    rest = sorted(r for r in remotes if r not in preferred)
    ordered_remotes = preferred + rest

    for remote in ordered_remotes:
        for branch in ["develop", "main", "master"]:
            candidate = f"{remote}/{branch}"
            if _ref_exists(candidate):
                return candidate

    return None


def get_branch_files(base_ref: str) -> set[Path]:
    """Return files that differ from base at ``HEAD`` since the merge-base.

    Uses a direct tree diff from ``merge-base(base_ref, HEAD)`` to ``HEAD``,
    so files that were touched and later reverted are not reported.

    Args:
        base_ref: Base branch or ref to compare against.

    Returns:
        Set of changed file paths.

    Raises:
        ValueError: No merge base can be resolved for the base reference.
    """
    merge_base = get_merge_base(base_ref)
    if not merge_base:
        raise ValueError(f"Cannot resolve a merge base for {base_ref!r}; check --base-branch and fetch the reference.")
    return _git_diff_names([f"{merge_base}..HEAD"])


def get_all_modified_files(base_branch: str | None) -> tuple[list[Path], str | None]:
    """Return sorted file list and resolved base branch.

    Collects the union of branch-level changes (since the merge-base) and
    uncommitted working-tree changes.  If base_branch is None, attempts
    auto-detection via :func:`detect_base_branch`.

    Args:
        base_branch: Base branch to compare against, or None for auto-detection.

    Returns:
        Tuple of (sorted list of modified file paths, resolved base branch ref).
    """
    resolved_base = base_branch or detect_base_branch()

    paths: set[Path] = set()
    if resolved_base:
        paths |= get_branch_files(resolved_base)
    paths |= get_uncommitted_files()

    return sorted(paths), resolved_base
