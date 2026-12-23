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

"""Every known issue names a check the tests run, and a check with a known issue must fail as recorded."""

from __future__ import annotations

import known_issues
import pytest
from cases import (
    CASE_NAMES,
    MISSING_ATTRIBUTE_CHECK,
    MISSING_PRIM_CHECK,
    PRIM_CASES,
    READ_ATTRIBUTES,
    WRITE_CHECK,
    getter_of,
    read_shape_check,
    read_type_check,
)
from test_prim_setters import SETTERS

# The checks every case runs.
_DATA_CHECKS = (
    {WRITE_CHECK, MISSING_PRIM_CHECK, MISSING_ATTRIBUTE_CHECK}
    | {read_shape_check(attribute) for attribute in READ_ATTRIBUTES}
    | {read_type_check(attribute) for attribute in READ_ATTRIBUTES}
)

# The checks only the cases with prim structure run: each setter's round trip and its getter's reads.
_SETTER_CHECKS = {
    check
    for prim_class, setter in SETTERS
    for check in (
        f"{prim_class.__name__}.{setter}",
        read_shape_check(f"{prim_class.__name__}.{getter_of(setter)}"),
        read_type_check(f"{prim_class.__name__}.{getter_of(setter)}"),
    )
}

_CASE = "usd_openusd"
_CHECK = "probe"


def test_every_known_issue_names_a_check_its_case_runs() -> None:
    """Verify each known issue names a check its case runs, so a renamed class, setter, or check leaves none behind."""
    reachable = {(case, check) for case in CASE_NAMES for check in _DATA_CHECKS} | {
        (case, check) for case in PRIM_CASES for check in _SETTER_CHECKS
    }
    unreachable = sorted(set(known_issues.KNOWN_ISSUES) - reachable)
    assert not unreachable, f"Known issues of no check: {unreachable}"


@pytest.fixture
def known_issue(monkeypatch: pytest.MonkeyPatch) -> None:
    """List a known issue of the probe check, which fails with the text "refused".

    Args:
        monkeypatch: Restores the known issues after the test.
    """
    monkeypatch.setitem(known_issues.KNOWN_ISSUES, (_CASE, _CHECK), known_issues.KnownIssue("probe reason", "refused"))


@pytest.mark.usefixtures("known_issue")
def test_a_known_issue_with_its_text_is_an_expected_failure() -> None:
    """Verify a check that fails with its known issue's text is reported as an expected failure."""
    with pytest.raises(pytest.xfail.Exception, match="probe reason"):
        with known_issues.expect(_CASE, _CHECK):
            raise RuntimeError("refused")


@pytest.mark.usefixtures("known_issue")
def test_a_known_issue_can_be_a_pytest_failure() -> None:
    """Verify a pytest failure, such as pytest.raises finding no error, can be a known issue."""
    with pytest.raises(pytest.xfail.Exception, match="probe reason"):
        with known_issues.expect(_CASE, _CHECK):
            pytest.fail("refused")


@pytest.mark.usefixtures("known_issue")
def test_a_known_issue_with_other_text_fails() -> None:
    """Verify a check that fails differently than its known issue fails the test."""
    with pytest.raises(AssertionError, match="fails differently"):
        with known_issues.expect(_CASE, _CHECK):
            raise RuntimeError("another error")


@pytest.mark.usefixtures("known_issue")
def test_a_known_issue_that_passes_fails() -> None:
    """Verify a check with a known issue that passes fails the test, so its entry is removed."""
    with pytest.raises(pytest.fail.Exception, match="now passes"):
        with known_issues.expect(_CASE, _CHECK):
            pass


def test_a_check_without_a_known_issue_fails_as_it_fails() -> None:
    """Verify a check without a known issue lets its failure through unchanged."""
    with pytest.raises(RuntimeError, match="refused"):
        with known_issues.expect(_CASE, _CHECK):
            raise RuntimeError("refused")
