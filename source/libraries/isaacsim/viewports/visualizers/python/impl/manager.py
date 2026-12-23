# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Debug scenes and transactional authoring shared by visualizer adapters.

Backends render the manager's objects. They do not own the simulation: scene-bound edits
are committed through an injected, generation-checked host writer. Drag updates remain
previews until commit; cancel never needs to undo an already submitted simulation write.
"""

from __future__ import annotations

from typing import Any, Protocol

from isaacsim.viewports.manager import ViewportConnection

__all__ = ["VisualizerBackend", "VisualizerManager"]


class VisualizerBackend(ViewportConnection, Protocol):
    """Adapter for an interactive viewer that draws a visualizer's debug scene.

    A :class:`~isaacsim.viewports.manager.ViewportConnection` that also receives the scene. The manager calls
    ``replace_scene``, ``set_demand``, ``close`` and the optional viewport methods of one visualizer one at a time,
    separately from scene-state access; ``describe()`` can run at the same time as them. A backend shared by several
    visualizers gets their calls concurrently. Descriptors declare native/composited presentation independently of
    supported interaction tools. Preview state belongs to the editing owner, not this shared scene.

    A backend may also implement :class:`~isaacsim.viewports.manager.ImageConnection` and
    :class:`~isaacsim.viewports.manager.PickingConnection`. Without their methods, the backend provides no image frames
    and supports no picking operation. A backend that the factory returns for several connections gets ``close()``
    once per connection and must stay usable until the last one.

    Example:

    .. code-block:: python

        >>> from typing import Any

        >>> class PrintingBackend:
        ...     def describe(self) -> dict[str, Any]:
        ...         return {"type": "embedded"}
        ...
        ...     def replace_scene(self, objects: dict[str, dict[str, Any]]) -> None:
        ...         print(objects)
        ...
        ...     def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        ...         pass
        ...
        ...     def close(self) -> None:
        ...         pass
    """

    def replace_scene(self, objects: dict[str, dict[str, Any]]) -> None:
        """Apply the complete authoritative debug scene, using stable object ids.

        Args:
            objects: Complete debug scene keyed by stable object identifiers.
        """
        ...


from isaacsim.viewports.visualizers.bindings._bindings import VisualizerManager
