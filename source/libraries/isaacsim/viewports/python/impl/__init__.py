# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Common viewport types, loaded when requested without starting a renderer or viewer."""

from importlib import import_module

_MODULES = {
    "CallbackSource": "adapters",
    "CameraNavigation": "adapters",
    "DemandCallback": "adapters",
    "RenderProductSource": "adapters",
    "RenderVarDescription": "adapters",
    "SensorOutputSource": "adapters",
    "Viewport": "adapters",
    "ViewportFrame": "manager",
}

__all__ = list(_MODULES)


def __getattr__(name: str) -> object:
    """Resolve a public viewport type.

    Args:
        name: Exported type to load.

    Returns:
        The type from its owning submodule.

    Raises:
        AttributeError: The name is not a public viewport export.
    """
    if name not in _MODULES:
        raise AttributeError(f"module 'isaacsim.viewports' has no attribute {name!r}")
    # The package re-exports this hook, so these globals are this module's cache of resolved exports.
    if name in globals():
        return globals()[name]
    value = getattr(import_module(f"isaacsim.viewports.{_MODULES[name]}"), name)
    globals()[name] = value
    return value


def __dir__() -> list[str]:
    """List the common viewport types.

    Returns:
        Public export names.
    """
    return sorted(__all__)
