# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Resolve dependencies between manifest targets without selecting their tests."""

from __future__ import annotations

from graphlib import CycleError, TopologicalSorter
from typing import TYPE_CHECKING

from .models import ExampleError

if TYPE_CHECKING:
    from .manifest import _Example


def expand_targets(examples: tuple[_Example, ...], selected: tuple[_Example, ...]) -> tuple[_Example, ...]:
    """Return the selected manifest objects and their transitive dependencies.

    Args:
        examples: Available manifest targets.
        selected: Explicitly selected targets.

    Returns:
        Target closure in dependency order.

    Raises:
        ExampleError: A target is missing or dependencies contain a cycle.
    """
    by_id = {example.id: example for example in examples}
    graph = {}
    pending = [example.id for example in reversed(selected)]
    while pending:
        name = pending.pop()
        if name in graph:
            continue
        if name not in by_id:
            raise ExampleError(f"Unknown required target: {name}")
        graph[name] = by_id[name].requirements.depends
        pending.extend(reversed(graph[name]))
    try:
        return tuple(by_id[name] for name in TopologicalSorter(graph).static_order())
    except CycleError as error:
        raise ExampleError(f"Target dependency cycle: {' -> '.join(error.args[1])}") from error
