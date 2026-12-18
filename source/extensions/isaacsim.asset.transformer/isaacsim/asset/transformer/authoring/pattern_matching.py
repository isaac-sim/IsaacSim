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

"""Shared pure regex matching used by batch rules and targeted authoring."""

from __future__ import annotations

import re
from collections.abc import Callable

__all__ = ["compile_patterns", "matches_any_pattern", "matches_prim_filter"]


def compile_patterns(
    patterns: list[str] | None,
    logger: Callable[[str], None] | None = None,
) -> list[re.Pattern[str]]:
    """Compile patterns in order, skipping invalid entries as batch rules do.

    Args:
        patterns: Regular expressions to compile.
        logger: Optional invalid-pattern reporter.

    Returns:
        Successfully compiled patterns in original order.
    """
    if not patterns:
        return []
    compiled: list[re.Pattern[str]] = []
    for pattern in patterns:
        if not pattern:
            continue
        try:
            compiled.append(re.compile(pattern))
        except re.error as exc:
            if logger:
                logger(f"Invalid regex pattern '{pattern}': {exc}, skipping")
    return compiled


def matches_any_pattern(value: str, compiled_patterns: list[re.Pattern[str]]) -> bool:
    """Match the complete value against at least one compiled pattern.

    Args:
        value: String to match.
        compiled_patterns: Patterns tested in order.

    Returns:
        Whether any pattern matches the whole value.
    """
    return any(pattern.fullmatch(value) for pattern in compiled_patterns)


def matches_prim_filter(
    prim_name: str,
    include_patterns: list[str],
    exclude_patterns: list[str] | None = None,
) -> bool:
    """Apply the batch rules' prim-name include and exclude semantics.

    Args:
        prim_name: Name to test.
        include_patterns: Positive regular expressions.
        exclude_patterns: Negative regular expressions.

    Returns:
        Whether the name passes both filters.
    """
    compiled_include = compile_patterns(include_patterns)
    if not compiled_include or not matches_any_pattern(prim_name, compiled_include):
        return False
    if exclude_patterns and matches_any_pattern(prim_name, compile_patterns(exclude_patterns)):
        return False
    return True
