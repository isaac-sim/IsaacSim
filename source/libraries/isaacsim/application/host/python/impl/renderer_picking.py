# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Renderer picking adapters borrowing the application's world lifetime and command queue."""

from __future__ import annotations

import itertools
from typing import Any

from isaacsim.application.host.impl import picking


def maximum_hits(body: dict[str, Any]) -> int:
    """Validate the requested hit limit.

    Args:
        body: Source-independent pick request.

    Returns:
        Positive, bounded number of hits.

    Raises:
        ValueError: The limit is not an integer in the supported range.
    """
    maximum = body.get("maximum_hits", 32)
    if isinstance(maximum, bool) or not isinstance(maximum, int) or not 1 <= maximum <= 4096:
        raise ValueError("maximum_hits must be an integer between 1 and 4096")
    return maximum


def validate_generation(host: Any, body: dict[str, Any]) -> None:
    """Reject a stale displayed scene while the caller holds the world gate.

    Args:
        host: Application owning the world lifetime.
        body: Request with an optional displayed scene generation.

    Raises:
        isaacsim.application.host.impl.picking.PickSupersededError: The scene has been replaced.
    """
    if "generation" in body and body["generation"] != host.progress.generation:
        raise picking.PickSupersededError("Scene changed since the displayed frame")


#: Smallest half-extent of a point pick's region, so a click on the viewport's edge still asks for a nonempty region.
_MINIMUM_HALF_EXTENT = 1e-6


def centered_rect(body: dict[str, Any]) -> tuple[float, float, float, float]:
    """Return a region centered on a point pick, shrunk rather than slid at the viewport edges.

    A renderer that picks at the center of the region then picks the clicked point.

    Args:
        body: ``{x, y[, tolerance]}``, normalized to the rendered frame.

    Returns:
        ``(left, top, right, bottom)`` within ``[0, 1]``, centered on the clamped point.

    Raises:
        ValueError: The point or tolerance is invalid.

    Example:

        .. code-block:: python

            print(centered_rect({"x": 0.0, "y": 0.5}))  # (0.0, 0.494, 1e-06, 0.506), about
    """
    # Validates the point and tolerance the same way as any other point pick. Its region, slid but never shrunk, is
    # twice the tolerance high, with the tolerance capped at 0.5.
    _, top, _, bottom = picking.normalized_rect(body)
    tolerance = (bottom - top) / 2
    x = min(max(float(body.get("x", 0.0)), 0.0), 1.0)
    y = min(max(float(body.get("y", 0.0)), 0.0), 1.0)
    half_x = max(min(tolerance, x, 1.0 - x), _MINIMUM_HALF_EXTENT)
    half_y = max(min(tolerance, y, 1.0 - y), _MINIMUM_HALF_EXTENT)
    return max(x - half_x, 0.0), max(y - half_y, 0.0), min(x + half_x, 1.0), min(y + half_y, 1.0)


class RendererPicker:
    """Adapt the renderer participant's picks to the shared viewport picking contract.

    The participant answers a pick request at the product's next rendered frame.

    Args:
        regions: Whether the renderer library answers a region with every prim in it. OpenGL answers only the nearest
            prim at the region's center, so its picker accepts points only.

    Example:

        .. code-block:: python

            picker = RendererPicker(regions=False)
            print(picker.capabilities["region"])  # False
    """

    def __init__(self, regions: bool = True) -> None:
        #: Operations this picker supports, as the viewport picking contract reports them.
        self.capabilities = {
            "point": True,
            "region": regions,
            "multiple_hits": regions,
            "exact_capture": False,
            "native_events": False,
        }
        self._ids = itertools.count(1)

    def pick(self, host: Any, product: str, body: dict[str, Any]) -> dict[str, Any]:
        """Pick through the orchestration queue, rejecting replaced worlds and superseded requests.

        Args:
            host: Application owning the world lifetime and command queue.
            product: Selected RenderProduct path.
            body: Normalized picking request with optional generation and capture identity.

        Returns:
            Shared hit records and the answered simulation time.

        Raises:
            ValueError: The request is malformed.
            NotImplementedError: The requested picking operation is unsupported.
            isaacsim.application.host.impl.picking.PickSupersededError: The requested scene or capture is no longer current.
            isaacsim.application.host.impl.transport.ReloadingError: The world is loading or was replaced while
                waiting for the answer.
            RuntimeError: The simulation stops while waiting for the answer.
            TimeoutError: The pick is not applied or answered within 5 seconds.

        Example:

            .. code-block:: python

                result = RendererPicker().pick(host, "/Render/Product", {"x": 0.5, "y": 0.5})
                print([hit["path"] for hit in result["hits"]])
        """
        if body.get("capture") is not None:
            raise NotImplementedError("The renderer does not retain historical captures for picking")
        regions = self.capabilities["region"]
        if not regions and any(key in body for key in ("left", "top", "right", "bottom")):
            raise NotImplementedError("This source supports point picking, not region picking")
        from isaacsim.rendering.manager import PICK_REQUEST_ATTRIBUTE, PickRequest, read_pick, request_pick

        left, top, right, bottom = picking.normalized_rect(body) if regions else centered_rect(body)
        maximum = maximum_hits(body)
        request_id = next(self._ids)
        if product is None:
            raise ValueError("the selected camera has no supported render output")
        with host.reading() as world:
            validate_generation(host, body)
            generation = host.progress.generation
            future = world.commands.submit(
                product,
                PICK_REQUEST_ATTRIBUTE,
                lambda view_data: request_pick(view_data, product, PickRequest(request_id, left, top, right, bottom)),
            )
        applied_at = future.result(timeout=5.0)
        progress = host.wait_for_time(applied_at, generation, 5.0)
        with host.reading() as world:
            if host.progress.generation != generation:
                raise picking.PickSupersededError("Scene changed while picking")
            answer = read_pick(world.local_context, product)
        if int(answer.id) != request_id:
            raise picking.PickSupersededError(f"pick {request_id} was superseded by pick {int(answer.id)}")
        return picking.pick_payload(
            request_id, list(answer.paths), maximum_hits=maximum, sim_time_ns=progress.sim_time_ns
        )
