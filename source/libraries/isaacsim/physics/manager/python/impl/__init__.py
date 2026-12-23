# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Provide the backend-neutral physics simulation manager.

Nanobind bindings provide simulation lifecycle, stepping and scene queries,
and load with the package. Shared data types and
the engine registration API live in ``isaacsim.physics.registration``.

The Warp entity-view data plane (``create_entity``, ``EntityView`` and the native
tensor adapter API) loads from :mod:`.entity_views` on first access, because it
installs Warp dispatch on the ``EntityView`` binding class.
"""

from __future__ import annotations

# isort: off
# Load the OVStage runtime the native module resolves at import, before anything imports the bindings.
import isaacsim.usd.ovstage  # noqa: F401
from isaacsim.physics.manager.bindings._bindings import *  # noqa: F401,F403

# isort: on

import sys
from importlib import import_module
from typing import Any

from .physics_event import PhysicsEvent
from .physics_manager import PhysicsManager

# Resolve EntityView through __getattr__ so every lookup installs the Warp data plane first.
del EntityView  # noqa: F821

_PUBLIC_PACKAGE = __name__.rpartition(".")[0]

# Names served by the Warp data plane, loaded on first access.
_ENTITY_VIEW_NAMES = frozenset(
    {
        "EntityView",
        "NativeTensorAdapter",
        "attach_warp_dispatch",
        "create_entity",
        "invalid_fill_value",
        "register_native_tensor_adapter",
        "unregister_native_tensor_adapter",
    }
)

__all__ = [
    "PhysicsParticipant",
    "PhysicsConfig",
    "PhysicsManager",
    "PhysicsEvent",
    "make_physics",
    "initialize",
    "close",
    "get_attached_stage",
    "simulate_asynchronously",
    "simulate",
    "fetch_results",
    "check_results",
    "publish_transforms_to_stage",
    "flush_changes",
    "pause_change_tracking",
    "is_change_tracking_paused",
    "subscribe_physics_contact_report_events",
    "get_simulation_time_steps_per_second",
    "get_simulation_timestamp",
    "get_simulation_step_count",
    "subscribe_physics_on_step_events",
    "is_capable_of_simulating",
    "raycast_closest",
    "raycast_any",
    "raycast_all",
    "sweep_sphere_closest",
    "sweep_sphere_any",
    "sweep_sphere_all",
    "overlap_sphere",
    "overlap_sphere_any",
    "overlap_box",
    "overlap_box_any",
    "sweep_box_closest",
    "sweep_box_any",
    "sweep_box_all",
    "EntityView",
    "NativeTensorAdapter",
    "attach_warp_dispatch",
    "create_entity",
    "invalid_fill_value",
    "register_native_tensor_adapter",
    "unregister_native_tensor_adapter",
]


def __getattr__(name: str) -> Any:
    """Load a public manager API name on first access.

    Args:
        name: Public API name.

    Returns:
        The requested API.

    Raises:
        AttributeError: If the name is not a public API.
    """
    if name in _ENTITY_VIEW_NAMES:
        value = getattr(import_module(".entity_views", __name__), name)
        globals()[name] = value
    elif name in __all__:
        value = globals()[name]
    else:
        raise AttributeError(f"module {_PUBLIC_PACKAGE!r} has no attribute {name!r}")
    # Cache on the public package, which forwards to this function, so later lookups skip it.
    package = sys.modules.get(_PUBLIC_PACKAGE)
    if package is not None:
        setattr(package, name, value)
    return value


def __dir__() -> list[str]:
    """List public API names without loading their implementations.

    Returns:
        Public API names.
    """
    return sorted(__all__)
