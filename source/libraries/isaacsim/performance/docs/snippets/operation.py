# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Declare an operation benchmark and run it in memory."""

# [start-operation]
from isaacsim.performance.benchmarking import benchmark


@benchmark.operation(
    "isaacsim.example.increment",
    warmup_samples=2,
    measured_samples=10,
)
def increment(value: int = 1) -> int:
    """Return ``value`` plus one."""
    return value + 1


result = benchmark.run(increment, save=False)
print(result["status"]["valid"])
# [end-operation]

assert result["status"]["valid"], result["status"]
# Ten measured samples; the two warmup samples are excluded from the statistics.
assert len(result["metrics"]["duration_ms"]["samples"]) == 10
assert result["lifecycle"]["warmup_ms"] > 0
