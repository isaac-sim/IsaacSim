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

"""Schema validation issues shared by run-spec, report, and ingest-mapping validation."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any


@dataclass(frozen=True)
class SysIdSchemaIssue:
    """One schema validation issue surfaced as a warning in v1."""

    path: str
    message: str
    severity: str = "warning"

    def to_dict(self) -> dict[str, Any]:
        """Return a JSON-ready representation of this schema issue.

        Returns:
            Dataclass fields as a JSON-compatible mapping.
        """
        return asdict(self)


def warn_unknown_keys(
    payload: dict[str, Any],
    allowed: set[str],
    path: str,
    issues: list[SysIdSchemaIssue],
) -> None:
    """Warn about keys a loader will ignore.

    Args:
        payload: Object being validated.
        allowed: Keys the loader understands.
        path: JSON path of ``payload``.
        issues: Issue list to append to.
    """
    for key in sorted(set(payload) - allowed):
        issues.append(
            SysIdSchemaIssue(
                f"{path}.{key}",
                "Unknown field will be ignored by current SysID loaders.",
            )
        )


def validate_enum(value: Any, allowed: set[str], path: str, issues: list[SysIdSchemaIssue]) -> None:
    """Report an error when ``value`` is not one of ``allowed``.

    Args:
        value: Value to check.
        allowed: Accepted values.
        path: JSON path of ``value``.
        issues: Issue list to append to.
    """
    if str(value) not in allowed:
        issues.append(
            SysIdSchemaIssue(
                path,
                f"Unsupported value {value!r}; expected one of {sorted(allowed)}.",
                "error",
            )
        )
