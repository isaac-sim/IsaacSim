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

"""Reusable Python host for Isaac Sim desktop and browser clients.

Serves the HTTP protocol of ``@isaacsim/application`` over ``isaacsim.simulation`` runs of ``isaacsim.context.local``
stages, rendered through ``isaacsim.rendering`` and presented with ``isaacsim.viewports``.
See "Build an application host" in the Isaac Sim application documentation for the HTTP protocol.
"""

from importlib import import_module
from typing import Any

# Keep the HTTP host usable without importing simulation, authoring or renderer adapters.
_EXPORTS = {
    "application_host": ("ApplicationHost",),
    "authoring_sync": ("AuthoringSync",),
    "clock": ("SimulationClock",),
    "commands": ("Command", "CommandInbox", "LatePolicy", "TimeTarget"),
    "gizmo_capture": ("GizmoCapture",),
    "host_launch": ("LAUNCH_TOKEN_VARIABLE", "add_host_arguments"),
    "inspection": ("PropertyInspection",),
    "managed_frames": ("ManagedFrames",),
    "manipulation": ("RigidBodyPoseBackend",),
    "picking": ("PickSupersededError",),
    "renderer_picking": ("RendererPicker",),
    "scene_commands": ("CommandSnapshot", "SceneCommands"),
    "selection_manipulation": ("SelectionManipulation",),
    "service": ("STARTUP_MARKER", "AppHost"),
    "selection": ("Selection", "normalize_paths"),
    "session": ("Capabilities", "Role", "Session"),
    "stage_access": ("StageAccess",),
    "transport": ("Access", "ReloadingError", "Request", "Route", "Router", "ServiceError", "StreamResponse"),
    "viewport_routes": ("ViewportRoutes",),
    "viewports": ("ViewportSpec",),
    "world": (
        "AttachedRenderer",
        "NativeParticipant",
        "PipelinePositions",
        "RendererMode",
        "RendererPlan",
        "World",
    ),
    "world_setup": ("attach_viewports", "attach_inspection", "attach_editing"),
    "world_reader": ("PublishedReader", "TimestampedReader", "WorldReader"),
    "worldstate": ("WORLD_STATE_SCHEMA_VERSION", "WorldState"),
}
_MODULES = {name: module for module, names in _EXPORTS.items() for name in names}
__all__ = sorted(_MODULES)


def __getattr__(name: str) -> Any:
    """Load a public host component when requested.

    Args:
        name: Exported component name.

    Returns:
        The requested public component.

    Raises:
        AttributeError: The name is not a public host component.
    """
    if name not in _MODULES:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    value = getattr(import_module(f".{_MODULES[name]}", __name__), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    """List public exports without loading their implementations.

    Returns:
        Available module attributes and public components.
    """
    return sorted(set(globals()) | set(__all__))
