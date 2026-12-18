# SPDX-FileCopyrightText: Copyright (c) 2020-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Manage process-local object handles with explicit producer ownership and graph scope."""

from __future__ import annotations

import itertools
import math
import threading
from dataclasses import dataclass
from typing import Any


@dataclass
class _Entry:
    scope: tuple[str, int]
    value: object
    time: float | None


class _Registry:
    def __init__(self) -> None:
        self.lock = threading.RLock()
        self.ids = itertools.count(1)
        self.entries: dict[int, _Entry] = {}
        self.claims: dict[int, tuple[object, object]] = {}


_REGISTRY = _Registry()


class ObjectSlot:
    """Own one graph-scoped object handle; close on producer reset or removal.

    Handles retain objects without copying, including Warp arrays and custom signals.
    They are transient: saved graphs must recreate them through producer nodes.
    Use a separate slot for each output and graph instance. Consumers must not mutate
    published states. A slot may replace its value each tick without accumulating handles.

    Args:
        scope: Graph path and graph instance ID, as supplied to node init_instance.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_motion.nodes import ObjectSlot, resolve_object

        >>> scope = ("/World/ControllerGraph", 0)
        >>> slot = ObjectSlot(scope)
        >>> target = [1.0, 0.0]
        >>> handle = slot.publish(target, time=0.5)
        >>> resolve_object(handle, scope, list, time=0.5) is target
        True
        >>> slot.close()
    """

    def __init__(self, scope: tuple[str, int]) -> None:
        self.scope = scope
        self.handle = 0

    def publish(self, value: object, *, time: float | None = None) -> int:
        """Publish an object and optionally stamp it with simulation time.

        Args:
            value: Live Python object to publish.
            time: Required for state outputs consumed as current-tick commands.

        Returns:
            Managed handle to connect to graph inputs.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_motion.nodes import ObjectSlot, resolve_object

            >>> scope = ("/World/ControllerGraph", 0)
            >>> slot = ObjectSlot(scope)
            >>> handle = slot.publish([0.5], time=0.25)
            >>> resolve_object(handle, scope, list, time=0.25)
            [0.5]
            >>> slot.close()
        """
        if time is not None and not math.isfinite(time):
            raise ValueError("State time must be finite.")
        with _REGISTRY.lock:
            if not self.handle:
                self.handle = next(_REGISTRY.ids)
            _REGISTRY.entries[self.handle] = _Entry(self.scope, value, time)
            return self.handle

    def invalidate(self) -> None:
        """Invalidate the current value before executing a producer.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_motion.nodes import ObjectSlot

            >>> slot = ObjectSlot(("/World/ControllerGraph", 0))
            >>> handle = slot.publish([0.5], time=0.25)
            >>> slot.invalidate()
            >>> slot.publish([0.6], time=0.5) == handle
            True
            >>> slot.close()
        """
        with _REGISTRY.lock:
            _REGISTRY.entries.pop(self.handle, None)

    def close(self) -> None:
        """Invalidate this slot and retire its handle permanently.

        Example:

        .. code-block:: python

            >>> from isaacsim.robot_motion.nodes import ObjectSlot

            >>> slot = ObjectSlot(("/World/ControllerGraph", 0))
            >>> handle = slot.publish([0.5])
            >>> slot.close()
            >>> slot.publish([0.6]) != handle
            True
            >>> slot.close()
        """
        self.invalidate()
        self.handle = 0


def resolve_object(handle: int, scope: tuple[str, int], expected_type: type, *, time: float | None = None) -> Any:
    """Resolve a live object, rejecting stale, foreign-graph, or mistyped handles.

    Args:
        handle: Managed handle from an upstream producer.
        scope: Consumer graph path and instance ID.
        expected_type: Required Python type.
        time: If supplied, require an exactly matching producer timestamp.

    Returns:
        The original Python object without conversion or copying.

    Raises:
        ValueError: If the handle is invalid, foreign, mistyped, or from another tick.

    Example:

    .. code-block:: python

        >>> from isaacsim.robot_motion.nodes import ObjectSlot, resolve_object

        >>> scope = ("/World/ControllerGraph", 0)
        >>> slot = ObjectSlot(scope)
        >>> handle = slot.publish([0.5, 0.1], time=0.25)
        >>> resolve_object(handle, scope, list, time=0.25)
        [0.5, 0.1]
        >>> slot.close()
    """
    with _REGISTRY.lock:
        entry = _REGISTRY.entries.get(int(handle))
        if entry is None or entry.scope != scope:
            raise ValueError("Missing, expired, or foreign-graph object handle.")
        if not isinstance(entry.value, expected_type):
            raise ValueError(f"Expected {expected_type.__name__}, got {type(entry.value).__name__}.")
        if time is not None and (not math.isfinite(time) or entry.time != time):
            raise ValueError("RobotState was not produced for the current simulation time.")
        return entry.value


def claim_controller(controller: object, owner: object) -> None:
    """Claim exclusive runtime ownership of a controller instance.

    Args:
        controller: Controller being executed.
        owner: Runtime instance requesting ownership.
    """
    with _REGISTRY.lock:
        claim = _REGISTRY.claims.get(id(controller))
        if claim is not None and claim[1] is not owner:
            raise ValueError("A controller instance can be executed by only one runtime; construct another instance.")
        _REGISTRY.claims[id(controller)] = (controller, owner)


def release_controller(controller: object, owner: object) -> None:
    """Release a controller claim held by the given runtime.

    Args:
        controller: Previously claimed controller.
        owner: Runtime instance releasing ownership.
    """
    with _REGISTRY.lock:
        claim = _REGISTRY.claims.get(id(controller))
        if claim is not None and claim[1] is owner:
            del _REGISTRY.claims[id(controller)]
