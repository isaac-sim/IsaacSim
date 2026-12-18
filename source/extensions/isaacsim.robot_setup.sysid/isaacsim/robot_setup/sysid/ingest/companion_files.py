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

"""Locate recordings and metadata files stored next to a telemetry source."""

from __future__ import annotations

from pathlib import Path

_PHASE_EVENTS_FILE = "phase_events.jsonl"
_MANIFEST_FILE = "collection_manifest.json"


def find_companion_root(source_path: str | Path) -> Path:
    """Return the likely run-folder root for a source file or folder.

    Args:
        source_path: Telemetry file, bag directory, or run directory.

    Returns:
        Directory expected to contain companion run metadata.
    """
    path = Path(source_path).expanduser()
    if path.is_file():
        parent = path.parent
        if parent.name.lower() == "bag":
            return parent.parent
        return parent
    if path.is_dir():
        if (path / _PHASE_EVENTS_FILE).is_file() or (path / _MANIFEST_FILE).is_file():
            return path
        if path.name.lower() == "bag":
            return path.parent
    return path


def find_companion_topic_mapping_path(source_path: str | Path) -> str:
    """Find a nearby topic-map file for ROS 2 bag/MCAP ingestion.

    Args:
        source_path: Telemetry path from which to locate the run directory.

    Returns:
        Nearby topic-map path, or an empty string when none exists.
    """
    root = find_companion_root(source_path)
    candidates = [
        root / "topic_map.yaml",
        root / "topic_map.yml",
        root / "topic_map.json",
        root / "franka_sysid_topic_map.yaml",
    ]
    candidates.extend(sorted(root.glob("*topic*map*.yaml")))
    candidates.extend(sorted(root.glob("*topic*map*.yml")))
    candidates.extend(sorted(root.glob("*topic*map*.json")))
    for candidate in candidates:
        if _is_safe_discovered_file(candidate, root):
            return str(candidate)
    return ""


def find_companion_mcap_path(source_path: str | Path) -> str:
    """Resolve a run folder, bag folder, or MCAP file to an MCAP file path.

    Args:
        source_path: MCAP file, bag directory, or run directory.

    Returns:
        Resolved MCAP path, or the original path when no recording is found.
    """
    path = Path(source_path).expanduser()
    if path.is_file() and path.suffix.lower() == ".mcap":
        return str(path)
    if not path.is_dir():
        return str(path)
    candidates: list[Path] = []
    candidates.extend(sorted(path.glob("*.mcap")))
    bag_dir = path / "bag"
    if bag_dir.is_dir():
        candidates.extend(sorted(bag_dir.glob("*.mcap")))
    # Depth-limited search (max 3 levels) avoids scanning large data trees.
    for pattern in ("*/*.mcap", "*/*/*.mcap"):
        candidates.extend(sorted(path.glob(pattern)))

    unique: dict[Path, Path] = {}
    for candidate in candidates:
        if _is_safe_discovered_file(candidate, path):
            unique.setdefault(candidate.resolve(), candidate)
    if len(unique) > 1:
        choices = ", ".join(str(candidate) for candidate in sorted(unique.values()))
        raise ValueError(
            "Multiple companion MCAP files were found; pass an explicit MCAP file path instead: " + choices
        )
    if unique:
        return str(next(iter(unique.values())))
    return str(path)


def _is_safe_discovered_file(candidate: Path, root: Path) -> bool:
    """Return whether a discovered file is safe to consume.

    Args:
        candidate: Discovered companion-file path.
        root: Directory that must contain the resolved candidate.

    Returns:
        Whether the path is a regular, non-symlinked file contained by the root.
    """
    try:
        resolved_root = root.resolve(strict=True)
        resolved_candidate = candidate.resolve(strict=True)
    except OSError:
        return False
    return candidate.is_file() and not candidate.is_symlink() and resolved_candidate.is_relative_to(resolved_root)
