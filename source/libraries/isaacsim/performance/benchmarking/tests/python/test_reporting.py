# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Test human-readable benchmark result summaries."""

from typing import Any

import pytest
from isaacsim.performance.benchmarking.impl.reporting import format_summary


def test_summary_includes_duration_statistics_and_warmup() -> None:
    """Include sample count, duration distribution and warmup without repeating errors."""
    document = {
        "benchmark": {"id": "tests.summary"},
        "status": {"valid": True, "errors": []},
        "metrics": {
            "duration_ms": {
                "statistics": {"count": 2, "mean": 1.5, "p50": 1.5, "p99": 1.99, "minimum": 1.0, "maximum": 2.0}
            }
        },
        "lifecycle": {"warmup_ms": 5.0},
    }

    assert format_summary(document) == (
        "tests.summary: valid, n=2, mean 1.5 ms, p50 1.5 ms, " "p99 1.99 ms, min 1 ms, max 2 ms, warmup 5 ms"
    )


@pytest.mark.parametrize("metrics", [{}, {"duration_ms": {"statistics": None}}])
def test_summary_reports_errors_without_duration_statistics(metrics: dict[str, Any]) -> None:
    """Report each failure even when no duration statistics or warmup timing exist.

    Args:
        metrics: Missing or empty duration statistics.
    """
    document = {
        "benchmark": {"id": "tests.summary"},
        "status": {"valid": False, "errors": ["Workload failed", "Collector failed"]},
        "metrics": metrics,
        "lifecycle": {},
    }

    assert format_summary(document) == "tests.summary: invalid\nError: Workload failed\nError: Collector failed"
