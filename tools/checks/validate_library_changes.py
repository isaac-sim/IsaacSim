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

"""Validate changed standalone-library metadata."""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

from repo_helpers import REPO_ROOT, get_all_modified_files, get_merge_base
from term_helpers import log_fail, log_info, log_pass


def _relative_to(path: Path, root: Path) -> Path | None:
    """Return ``path`` relative to ``root`` without requiring either to exist."""
    try:
        return path.absolute().relative_to(root.absolute())
    except ValueError:
        return None


def _run_version_check(repo_root: Path) -> int:
    """Run the canonical shared-version and dependency metadata check."""
    script = repo_root / "source" / "libraries" / "tools" / "update_version.py"
    proc = subprocess.run([sys.executable, str(script), "--check"], cwd=repo_root, check=False)
    if proc.returncode != 0:
        log_fail("Standalone library version metadata is inconsistent.")
        return 1
    log_pass("Standalone library version metadata is synchronized.")
    return 0


def validate_library_changes(
    modified_files: list[Path],
    base_ref: str | None,
    repo_root: Path = REPO_ROOT,
    *,
    check_version: bool = True,
) -> int:
    """Validate shared metadata without inspecting changelog content."""
    relative_files = {
        relative
        for path in modified_files
        if (relative := _relative_to(path, repo_root)) is not None
        and (relative == Path("source/libraries") or Path("source/libraries") in relative.parents)
    }
    if not relative_files:
        log_info("No standalone library changes to validate.")
        return 0

    errors = _run_version_check(repo_root) if check_version else 0
    base_commit = get_merge_base(base_ref, repo_root) if base_ref else None
    if base_ref and not base_commit:
        log_fail(f"Could not resolve a merge base for {base_ref!r}.")
        return errors + 1
    return errors


def main() -> int:
    """Run library validation for the current branch delta."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-branch", default=None, help="Base branch or ref used for branch-delta validation")
    arguments = parser.parse_args()
    modified, resolved_base = get_all_modified_files(arguments.base_branch)
    return 1 if validate_library_changes(modified, resolved_base) else 0


if __name__ == "__main__":
    raise SystemExit(main())
