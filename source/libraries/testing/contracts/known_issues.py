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

"""Known departures from the context contract, each pinned to the exact outcome it has today.

A check listed here must fail with the text recorded for it: a part of the StatusError's message, or of the
assertion's. Any other outcome fails the test, including success, so a fix removes its entry and a change that breaks
the case differently is still caught. ``test_known_issues.py`` checks that every entry names a check the tests run.
"""

from __future__ import annotations

from collections.abc import Iterator
from contextlib import contextmanager
from dataclasses import dataclass

import pytest


@dataclass(frozen=True)
class KnownIssue:
    """How a check fails today.

    Attributes:
        reason: What is wrong, for the reader.
        failure: A substring of the failure's text: the StatusError's message, or the assertion's.
    """

    reason: str
    failure: str


@dataclass(frozen=True)
class KnownIssueGroup:
    """Checks of one context case that fail the same way today.

    Attributes:
        case: The context case's name, from cases.CASE_NAMES.
        reason: What is wrong, for the reader.
        failure: A substring of each check's failure text.
        checks: The checks: "Class.setter" for a setter's round trip, or a name from :mod:`cases` for the others.
    """

    case: str
    reason: str
    failure: str
    checks: tuple[str, ...]


# Each group is one problem, listed with every check it breaks.
_GROUPS = (
    KnownIssueGroup(
        case="joined_simulating",
        reason="A joined write of a relative asset path is refused, as the host's run takes absolute paths or URIs only, where OpenUSD keeps a relative path.",
        failure="Asset values must be absolute paths or URIs",
        checks=(
            "DomeLight.set_texture_files",
            "RectLight.set_texture_files",
        ),
    ),
    KnownIssueGroup(
        case="local_context_simulating",
        reason="A write of a relative asset path while a simulation runs is refused, as the run takes absolute paths or URIs only, where OpenUSD keeps a relative path.",
        failure="Asset values must be absolute paths or URIs",
        checks=(
            "DomeLight.set_texture_files",
            "RectLight.set_texture_files",
        ),
    ),
)

# Keyed by (case name, check).
KNOWN_ISSUES: dict[tuple[str, str], KnownIssue] = {
    (group.case, check): KnownIssue(group.reason, group.failure) for group in _GROUPS for check in group.checks
}


@contextmanager
def expect(case_name: str, check: str) -> Iterator[None]:
    """Run a check, holding it to its known issue if it has one.

    Args:
        case_name: The context case's name.
        check: The check's key in :data:`KNOWN_ISSUES`.

    Yields:
        Control to the check.

    Raises:
        AssertionError: If a check with a known issue fails with a different text.
        pytest.xfail.Exception: If a check with a known issue fails with its text, to report an expected failure.
        pytest.fail.Exception: If a check with a known issue passes.
    """
    issue = KNOWN_ISSUES.get((case_name, check))
    if issue is None:
        yield
        return
    try:
        yield
    # A known issue may be any failure, including a pytest one such as pytest.raises finding no error.
    except (Exception, pytest.fail.Exception) as error:  # noqa: BLE001 - its text is checked below.
        if issue.failure not in str(error):
            raise AssertionError(
                f"{check} on {case_name} fails differently than its known issue ({issue.reason}): {error}"
            ) from error
        pytest.xfail(issue.reason)
    pytest.fail(f"{check} on {case_name} now passes; remove its known issue: {issue.reason}")
