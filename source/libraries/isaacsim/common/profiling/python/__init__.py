# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Provide optional collector annotations through ``ovpc``.

When installed, ``ovpc`` is the unchanged ``ovperf_collector`` module. Without the collector, only
``ovpc.profile`` and the ``NVTX`` and ``RECORD`` instrumentation modes are available; annotations return the original
callable.
Applications that require collector initialization or collection must import ``ovperf_collector`` directly.
"""

from __future__ import annotations

from collections.abc import Callable
from types import SimpleNamespace
from typing import ParamSpec, TypeVar

__all__ = ["ovpc"]

_P = ParamSpec("_P")
_R = TypeVar("_R")


def _identity(function: Callable[_P, _R]) -> Callable[_P, _R]:
    """Return the original function without a profiling wrapper."""
    return function


def _disabled_profile(*, name: str, category: str, modes: int) -> Callable[[Callable[_P, _R]], Callable[_P, _R]]:
    """Accept the libraries' profiling annotations without wrapping their functions."""
    return _identity


try:
    import ovperf_collector as ovpc
except ModuleNotFoundError as error:
    if error.name != "ovperf_collector":
        raise
    # Keep the libraries' annotation API available without loading a collector runtime.
    ovpc = SimpleNamespace(  # type: ignore[assignment]
        profile=_disabled_profile, InstrumentationMode=SimpleNamespace(NVTX=4, RECORD=2)
    )
