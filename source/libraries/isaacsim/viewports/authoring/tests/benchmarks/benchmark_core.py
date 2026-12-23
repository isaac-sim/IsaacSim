# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Measure installed authoring bindings; reports CPU cost, not viewport latency.

Run with an interpreter that can import the built isaacsim.viewports package.
The no-op backend deliberately isolates bookkeeping from physics and rendering.
"""

from __future__ import annotations

from collections.abc import Callable
from copy import deepcopy
from time import perf_counter
from types import SimpleNamespace
from typing import Any

import numpy as np
from isaacsim.viewports.authoring import LiveManipulation, PropertyInspection, pose_values


class Backend:
    """Minimal adapter for isolated core tests."""

    def capture(self, path: str) -> tuple[np.ndarray, np.ndarray]:
        """Return the initial pose for the requested object.

        Args:
            path: Object identifier.

        Returns:
            Captured position and orientation arrays.
        """
        return np.array([[float(path), 0, 0]], np.float32), np.array([[0, 0, 0, 1]], np.float32)

    def hold(self, *args: Any) -> None:
        """Accept a pose from the native controller.

        Args:
            *args: Unused adapter arguments.
        """

    def restore(self, *args: Any) -> None:
        """Accept cancellation of an active gesture.

        Args:
            *args: Unused adapter arguments.
        """

    def flush(self, *args: Any) -> None:
        """Complete the activation without a simulation backend.

        Args:
            *args: Unused adapter arguments.
        """


def measure(name: str, fn: Callable[[int], Any], n: int = 20000) -> None:
    """Report median wall-clock time per operation over five samples.

    Args:
        name: Measurement label.
        fn: Operation to measure.
        n: Iterations per sample.
    """
    samples = []
    for _ in range(5):
        t = perf_counter()
        for i in range(n):
            fn(i)
        samples.append((perf_counter() - t) * 1e6 / n)
    print(name, "median_us", sorted(samples)[2])


measure("pose_values", lambda i: pose_values([1, 2, 3], [0, 0, 0, 1]))
for count in (0, 1, 32):
    live = LiveManipulation(Backend(), lease_seconds=3600)
    view = SimpleNamespace(current_time=0)
    for j in range(count):
        live.apply("owner", {"action": "begin", "path": str(j), "gesture": str(j), "sequence": 0}, view)

    def tick(i: int) -> None:
        """Advance the activation ordinal and hold all active poses.

        Args:
            i: Activation index.
        """
        view.current_time = i + 1
        live.tick(view)

    measure("tick_" + str(count), tick)


cache = PropertyInspection()
paths = [f"object_{index}" for index in range(32)]
names = [f"attribute_{index}" for index in range(32)]
cache.request("owner", paths, names)
snapshot = {"state": "ready", "objects": {path: {name: [1.0, 2.0, 3.0] for name in names} for path in paths}}
cache.publish(cache.collect()[0], snapshot)
measure("inspection_32_objects_32_attributes", lambda i: cache.request("owner", paths, names), n=1000)
measure("python_deepcopy_snapshot_only", lambda i: deepcopy(snapshot), n=1000)
