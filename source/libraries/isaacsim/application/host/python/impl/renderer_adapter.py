# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Connect allocated renderer outputs to managed viewport subscriptions."""

from __future__ import annotations

import uuid
from typing import Any

from isaacsim.application.host.impl.viewports import ViewportSet

__all__ = ["RendererViewportAdapter"]


class RendererViewportAdapter:
    """Connect one host-owned renderer output to a managed viewport subscription.

    Args:
        viewports: Host viewport and streaming service.
        view: Allocated output identity.
        owner: Optional session identity used to reject stale subscription callbacks.
    """

    def __init__(self, viewports: ViewportSet, view: int, *, owner: str | None = None) -> None:
        self._viewports = viewports
        self._view = view
        self._owner = owner
        self._consumer = uuid.uuid4().hex

    def describe(self) -> dict[str, Any]:
        """Describe the renderer client presentation.

        Returns:
            Presentation metadata describing the supported client surface.
        """
        return {"type": "renderer", "renderer": self._viewports.renderer_name, "view": self._view}

    def set_demand(self, *, visible: bool, width: int, height: int) -> None:
        """Forward consumer visibility to the host-owned output.

        Args:
            visible: Whether any consumer currently displays the output.
            width: Requested image width in pixels; ignored because displays scale the authored resolution.
            height: Requested image height in pixels; ignored because displays scale the authored resolution.
        """
        self._viewports.set_demand(self._view, self._consumer, visible, owner=self._owner)

    def picking_capabilities(self) -> dict[str, bool]:
        """Advertise the active renderer adapter's picking operations.

        Returns:
            Supported picking modes.
        """
        return self._viewports.picking_capabilities(self._view)

    def pick(self, request: dict[str, Any]) -> dict[str, Any]:
        """Route a source-independent request to this renderer output.

        Args:
            request: Pick region and capture identity.

        Returns:
            Pick results for this viewport.
        """
        return self._viewports.pick(self._view, request)

    def close(self) -> None:
        """Release this consumer without stopping the shared renderer."""
        self._viewports.set_demand(self._view, self._consumer, None, owner=self._owner)
