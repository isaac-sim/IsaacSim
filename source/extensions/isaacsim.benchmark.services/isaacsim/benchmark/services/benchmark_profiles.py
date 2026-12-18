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

"""Read the packaged per-benchmark start and validation declarations without importing Kit."""

from __future__ import annotations

import json
import re
from pathlib import Path

SCHEMA_VERSION = 3
"""Profile file schema: top-level ``defaults`` and per-benchmark overrides keyed by benchmark name."""
START_MODES = ("timeline_playback", "explicit_stepping")
"""Supported values of a profile's ``start_mode``."""
VALIDATION_CHECKS = (
    "rgb_golden",
    "segmentation",
    "depth",
    "pointcloud",
    "pointcloud_summary",
    "raycast",
    "robot_endpoints",
    "dataset",
)
"""Supported entries of a profile's ``validation_checks``."""
SHARING = ("alone", "shared")
"""Reference parts of a render-sharing split, which variant names must not use."""
VARIANT_NAME = re.compile(r"[a-z0-9]+(_[a-z0-9]+)*")
"""Pattern of a variant name, which is also its reference directory name."""
PROFILES_PATH = Path(__file__).resolve().parents[3] / "data" / "benchmark_profiles.json"
"""Location of the packaged profile file."""


def _check_start(name: str, profile: dict) -> None:
    mode = profile.get("start_mode")
    updates = profile.get("warmup_updates")
    if (
        mode not in START_MODES
        or type(updates) is not int
        or updates < 0
        # Explicit-stepping workloads advance physics themselves and declare no playing warmup.
        or (mode == "explicit_stepping" and updates != 0)
    ):
        raise ValueError(f"Invalid benchmark start declaration for {name}: {profile}")
    checks = profile.get("validation_checks")
    if (
        not isinstance(checks, list)
        or not checks
        or len(set(checks)) != len(checks)
        or any(check not in VALIDATION_CHECKS for check in checks)
    ):
        raise ValueError(f"Invalid validation checks for {name}: {checks}")
    variants = profile.get("variants")
    if not isinstance(variants, dict) or any(
        not isinstance(variant, str)
        or not VARIANT_NAME.fullmatch(variant)
        or not isinstance(arguments, str)
        or not arguments.strip()
        for variant, arguments in variants.items()
    ):
        raise ValueError(f"Invalid variants for {name}: {variants}")
    parts = profile.get("reference_parts", {})
    if not isinstance(parts, dict) or any(
        variant not in variants
        or not isinstance(names, list)
        or not names
        or any(not isinstance(part, str) or not VARIANT_NAME.fullmatch(part) for part in names)
        for variant, names in parts.items()
    ):
        raise ValueError(f"Invalid reference parts for {name}: {parts}")
    # Split references are named alone/shared (or <variant>_alone/_shared); variants must not take those names.
    if any(variant in SHARING or variant.endswith(tuple(f"_{part}" for part in SHARING)) for variant in variants):
        raise ValueError(f"Variant names of {name} collide with render-sharing references: {sorted(variants)}")
    split = profile.get("render_sharing_split", {})
    if not isinstance(split, dict) or any(
        variant not in variants or not isinstance(reason, str) or not reason.strip()
        for variant, reason in split.items()
    ):
        raise ValueError(f"Invalid render-sharing split for {name}: {split}")


def read_profiles(path: Path = PROFILES_PATH) -> dict[str, dict]:
    """Return every benchmark's start declaration with the file's defaults applied.

    Args:
        path: Profile file to read; defaults to the packaged file.

    Returns:
        ``start_mode``, ``warmup_updates``, ``validation_checks``, ``variants`` (canonical variant name to
        its arguments), optional ``reference_parts`` (variant to the parts it validates separately, such as
        evobot's populations), and optional ``render_sharing_split`` (variant to the reason its references
        are split into ``alone`` and ``shared`` by whether another render product shares the first product's
        GPU; a documented exception to hardware-agnostic references) keyed by benchmark name.

    Raises:
        ValueError: If the file has another schema or an invalid declaration.

    Example:

    .. code-block:: python

        >>> read_profiles()["benchmark_camera"]["warmup_updates"]
        20
    """
    manifest = json.loads(Path(path).read_text())
    if manifest.get("schema_version") != SCHEMA_VERSION or not manifest.get("profiles"):
        raise ValueError(f"Unsupported or empty benchmark profile file: {path}")
    defaults = manifest.get("defaults", {})
    profiles = {}
    for name, overrides in manifest["profiles"].items():
        if not name.startswith("benchmark_") or not isinstance(overrides, dict):
            raise ValueError(f"Invalid benchmark profile: {name}")
        profile = {**defaults, **overrides}
        _check_start(name, profile)
        profiles[name] = profile
    return profiles
