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

"""Preserve Sphinx's source cache when generators reproduce identical files."""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
from typing import Any


def capture_source_state(source: Path) -> None:
    """Record content hashes and timestamps before regenerating the source tree.

    Args:
        source: Generated Sphinx source directory.
    """
    state = {}
    for path in source.rglob("*"):
        if path.is_file() and not path.is_symlink():
            stat = path.stat()
            state[path.relative_to(source).as_posix()] = [
                hashlib.sha256(path.read_bytes()).hexdigest(),
                stat.st_atime_ns,
                stat.st_mtime_ns,
            ]
    source.parent.mkdir(parents=True, exist_ok=True)
    (source.parent / "source-state.json").write_text(json.dumps(state), encoding="utf-8")


def restore_source_times(source: Path) -> None:
    """Restore unchanged source timestamps after all generators have finished.

    Changed and removed pages remain visible to Sphinx's dependency tracking.

    Args:
        source: Generated Sphinx source directory.
    """
    state_path = source.parent / "source-state.json"
    if not state_path.is_file():
        return
    state = json.loads(state_path.read_text(encoding="utf-8"))
    for path in source.rglob("*"):
        previous = state.get(path.relative_to(source).as_posix())
        if previous and path.is_file() and not path.is_symlink():
            if hashlib.sha256(path.read_bytes()).hexdigest() == previous[0]:
                os.utime(path, ns=(previous[1], previous[2]))
    state_path.unlink()


def remove_deleted_pages(app: Any, env: Any, added: set[str], changed: set[str], removed: set[str]) -> list[str]:
    """Remove HTML for deleted source pages before an incremental rebuild.

    Args:
        app: Sphinx application.
        env: Documentation environment.
        added: Added document names.
        changed: Changed document names.
        removed: Removed document names.

    Returns:
        No additional documents need to be reread.
    """
    if app.builder.format == "html":
        for docname in removed:
            Path(app.builder.get_outfilename(docname)).unlink(missing_ok=True)
    return []
