# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

from importlib import import_module

from isaacsim.viewports.authoring.impl.navigation import (
    OrbitCamera,
    angles_for_forward,
    apply_navigation,
    framing_distance,
    standard_view_angles,
)

# Names that load native bindings or USD on first use, and the module that defines each.
_MODULES = {
    "ActivationView": "impl.manipulation",
    "AttributeInfo": "impl.session",
    "AuthoringSession": "impl.session",
    "CommandQueue": "impl.commands",
    "CommandReceipts": "impl.commands",
    "GestureCommands": "impl.commands",
    "LiveManipulation": "impl.manipulation",
    "PoseBackend": "impl.manipulation",
    "PropertyInspection": "bindings._bindings",
    "SelectionFrame": "impl.selection_transforms",
    "TransformPose": "impl.selection_transforms",
    "parent_world_matrix": "impl.transforms",
    "pose_values": "impl.manipulation",
    "read_capture_value": "bindings._bindings",
    "rotation": "impl.selection_transforms",
    "scale_factors": "impl.selection_transforms",
    "world_matrix": "impl.transforms",
}

__all__ = [
    "ActivationView",
    "AttributeInfo",
    "AuthoringSession",
    "CommandQueue",
    "CommandReceipts",
    "GestureCommands",
    "LiveManipulation",
    "OrbitCamera",
    "PoseBackend",
    "PropertyInspection",
    "SelectionFrame",
    "TransformPose",
    "angles_for_forward",
    "apply_navigation",
    "framing_distance",
    "parent_world_matrix",
    "pose_values",
    "read_capture_value",
    "rotation",
    "scale_factors",
    "standard_view_angles",
    "world_matrix",
]


def __getattr__(name: str) -> object:
    """Load native authoring services only when requested.

    Args:
        name: Public export to resolve.

    Returns:
        Requested authoring API.

    Raises:
        AttributeError: ``name`` is not a public authoring export.
    """
    # The package re-exports this hook, so these globals are this module's eagerly imported navigation names.
    if name in __all__ and name in globals():
        return globals()[name]
    if name not in _MODULES:
        raise AttributeError(name)
    value = getattr(import_module(f"isaacsim.viewports.authoring.{_MODULES[name]}"), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    """List the public authoring and navigation APIs.

    Returns:
        Exported API names.
    """
    return sorted(__all__)
