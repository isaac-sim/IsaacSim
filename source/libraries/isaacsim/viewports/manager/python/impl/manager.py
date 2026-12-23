# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Source-independent viewport subscriptions and lazy, shared output lifetimes.

A connection is a subscription to an output, not ownership of its producer. Closing the
last pane releases that connection; a sensor or externally owned viewer may keep running.
Factories run off the caller thread, and late results are released after their last pane closes.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Any, Protocol

if TYPE_CHECKING:
    from isaacsim.viewports.manager.impl.frames import ViewportFrame

__all__ = [
    "ImageConnection",
    "PickingConnection",
    "ResourceNotFound",
    "ViewportConnection",
    "ViewportManager",
    "ViewportPermissionError",
    "ViewportSource",
]


class ViewportConnection(Protocol):
    """One shared output subscription. Implementations serialize their own external callbacks.

    An image connection also implements :class:`ImageConnection`, and a connection that supports picking also
    implements :class:`PickingConnection`.
    """

    def describe(self) -> dict[str, Any]:
        """Return a JSON presentation descriptor, including its ``type``.

        Returns:
            JSON-compatible metadata describing the client presentation.
        """
        ...

    def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        """Apply aggregate visible demand; this must not stop independent acquisition.

        Args:
            visible: Whether any consumer currently displays the output.
            width: Requested image width in pixels.
            height: Requested image height in pixels.
        """
        ...

    def close(self) -> None:
        """Release this subscription, safely once its final consumer leaves."""
        ...


class ImageConnection(ViewportConnection, Protocol):
    """A connection whose frames the manager reads with ``read_frame``."""

    def read_frame(self) -> ViewportFrame | None:
        """Return the latest retained frame.

        Returns:
            The latest frame, or None while no frame is available.
        """
        ...


class PickingConnection(ViewportConnection, Protocol):
    """A connection that supports picking; connections without picking omit these methods."""

    def picking_capabilities(self) -> dict[str, bool]:
        """Return optional point, region, multiple_hits, exact_capture and native_events support.

        Returns:
            Supported picking operations and capture guarantees.
        """
        ...

    def pick(self, request: dict[str, Any]) -> dict[str, Any]:
        """Return hits with stable object_id and optional prim_path, world_position and distance.

        Args:
            request: Normalized x/y or left/top/right/bottom, optional maximum_hits and capture identity.

        Returns:
            A dictionary containing a hits array. Empty means a miss, not an unsupported operation.

        Raises:
            ValueError: Unsupported operation or invalid request.
            RuntimeError: An explicitly requested capture is no longer available.
        """
        ...


@dataclass(frozen=True)
class ViewportSource:
    """A registered output and its lazy connection factory."""

    #: Stable, opaque output identifier; independent of USD prim paths.
    source_id: str
    #: User-facing output name.
    label: str
    #: Provider name, for example ``full.rtx``, ``viser`` or ``lite.gl``.
    provider: str
    #: Called on a background thread when the first pane subscribes.
    connect: Callable[[], ViewportConnection]
    #: Optional operations the presenter supports, rather than promises shared by all backends.
    capabilities: tuple[str, ...] = ()
    #: Clock identity; None means the source has not declared a clock.
    clock: str | None = None


from isaacsim.viewports.manager.bindings._bindings import ResourceNotFound, ViewportManager, ViewportPermissionError
