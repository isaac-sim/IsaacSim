# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Shared CTest partition names for local builds and CI launchers."""

from __future__ import annotations

import os

LIBRARY_TEST_GROUPS = frozenset({"native", "python", "snippets"})


def read_library_test_group() -> str:
    """Read and validate the optional CTest partition before preparing a build.

    Returns:
        Selected test group, or an empty string when none is selected.

    Raises:
        ValueError: ``ISAACSIM_LIBRARY_TEST_GROUP`` names an unknown group.
    """
    group = os.environ.get("ISAACSIM_LIBRARY_TEST_GROUP", "")
    if group and group not in LIBRARY_TEST_GROUPS:
        raise ValueError(f"Unknown library test group: {group}. Use native, python, or snippets.")
    return group


def partition_for_test(name: str) -> str | None:
    """Select a CTest partition for one configured test.

    Args:
        name: Exact CTest name.

    Returns:
        The owning partition, or None for the separate examples job.
    """
    if name == "tests-examples":
        return None
    if name.startswith("tests-snippets-"):
        return "snippets"
    # Keep Newton with native tests, separate from PhysX's Windows physics resource lock.
    if name == "tests-context-contracts" or (
        name.startswith("tests-python-") and name != "tests-python-isaacsim-physics_engines-newton"
    ):
        return "python"
    return "native"


def case_report_name(name: str) -> str | None:
    """Find the detailed JUnit file for a CTest wrapper.

    Args:
        name: Exact CTest name.

    Returns:
        The filename for a Python, snippet or context contract report, or None for other tests.
    """
    if name == "tests-context-contracts" or name.startswith(("tests-python-", "tests-snippets-")):
        return f"source-libraries-{name.removeprefix('tests-')}.xml"
    return None
