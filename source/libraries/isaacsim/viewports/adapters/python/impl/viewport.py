# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""A viewer pane's source: frames to show, and the camera navigation and clicks that the source supports."""

from __future__ import annotations

import threading
from collections.abc import Callable, Sequence
from contextlib import suppress
from types import TracebackType
from typing import TYPE_CHECKING, Any

import numpy as np
from isaacsim.viewports.adapters.impl.camera import CameraNavigation
from isaacsim.viewports.adapters.impl.sources import CallbackSource, RenderProductSource, _Source
from isaacsim.viewports.authoring import OrbitCamera, apply_navigation
from isaacsim.viewports.manager import ViewportSource

if TYPE_CHECKING:
    from isaacsim.common.interfaces import IContext
    from isaacsim.viewports.manager import ViewportManager


class Viewport:
    """Show a source's frames in a viewer, and navigate its camera when the source has one.

    This object never creates a renderer, extracts a native context or owns simulation execution.
    A ``Viewer`` registers it with the viewer's viewport manager, or :meth:`register` registers it with one you own;
    until then no client can display it and ``visible`` is False. The viewport owns its source and closes it; close
    the viewport before releasing what the source reads, such as a borrowed context.

    Args:
        source: Frames to show: a :class:`RenderProductSource` reads a RenderProduct from a context, and a
            :class:`CallbackSource` returns frames from an application callback. A viewport owns its source and closes
            it; a viewport that raises leaves the source with the caller.
        navigation: Camera prim to navigate and its initial placement; omit to keep the authored camera pose and disable
            navigation. Requires a :class:`RenderProductSource` whose product renders that camera.
        on_click: Called from ``navigate``, which ``Viewer`` runs on its control thread, with the world-space
            ``(origin, direction)`` ray of a viewer click. Requires ``navigation``. Return quickly: frame delivery
            waits for the callback. Do not call ``Viewer.control`` from it. The lens and resolution are read when the
            viewport is created; only perspective cameras without aperture offsets and products without a
            ``dataWindowNDC`` crop are supported.
        source_id: Identifier of this viewport's source in a viewer; defaults to the RenderVar a
            :class:`RenderProductSource` shows first, and is required for a :class:`CallbackSource`. Viewports shown
            by one viewer need distinct identifiers.
        label: Name that clients show for this source.

    Raises:
        TypeError: ``source`` is not a :class:`RenderProductSource` or :class:`CallbackSource`.
        ValueError: ``navigation`` does not match the product or the source has no camera, ``on_click`` is given
            without ``navigation`` or with an unsupported lens or crop, or ``source_id`` is omitted for a
            :class:`CallbackSource`.
        RuntimeError: ``source`` is closed or belongs to another viewport.
        isaacsim.common.exceptions.StatusError: The RenderProduct camera or lens cannot be read from the context.
    """

    def __init__(
        self,
        source: RenderProductSource | CallbackSource,
        *,
        navigation: CameraNavigation | None = None,
        on_click: Callable[[np.ndarray, np.ndarray], None] | None = None,
        source_id: str | None = None,
        label: str = "Viewport",
    ) -> None:
        if not isinstance(source, _Source):
            raise TypeError("Viewport source must be a RenderProductSource or CallbackSource")
        # Claim first, so a closed source or one another viewport owns is refused before it is read.
        source._claim()
        try:
            source_id = source._default_id if source_id is None else source_id
            if source_id is None:
                raise ValueError("A viewport over a CallbackSource needs a source_id")
            if navigation is not None:
                source._check_navigation(navigation)
            if on_click is not None:
                if navigation is None:
                    raise ValueError("on_click requires navigation")
                self._lens = source._click_lens(navigation.path)
        except BaseException:
            source._release()
            raise
        orbit = navigation.orbit if navigation is not None else None
        self._source = source
        self._on_click = on_click
        self._navigation = navigation
        self._orbit = orbit
        self._camera_pending = orbit is not None
        self._closed = False
        # Serializes camera writes with close so a write never reaches a closed source.
        self._lock = threading.RLock()
        self._source_id = source_id
        self._label = label
        self._manager: ViewportManager | None = None

    def register(self, manager: ViewportManager) -> None:
        """Register this viewport as a source of ``manager``; ``Viewer`` calls this for each of its viewports.

        Args:
            manager: Manager whose clients display this viewport.

        Raises:
            RuntimeError: The viewport is closed or already registered.
            ValueError: ``manager`` already has a source with this viewport's ``source_id``.
        """
        with self._lock:
            if self.closed:
                raise RuntimeError("Viewport is closed")
            if self._manager is not None:
                raise RuntimeError("Viewport is already registered with a viewport manager")
            manager.register(ViewportSource(self.source_id, self.label, self._source.provider, self._source._connect))
            self._manager = manager

    def unregister(self) -> None:
        """Forget the manager given to ``register()``, so another viewer can register this viewport.

        A source whose manager still runs is removed from it; a stopped manager has already released it.

        Raises:
            ValueError: The manager still has open subscriptions to this source.
        """
        with self._lock:
            manager = self._manager
            if manager is None:
                return
            with suppress(KeyError):
                manager.unregister(self.source_id)
            self._manager = None

    @property
    def source_id(self) -> str:
        """Identifier of this viewport's source in the manager it is registered with."""
        return self._source_id

    @property
    def label(self) -> str:
        """Name that clients show for this source."""
        return self._label

    @property
    def source(self) -> RenderProductSource | CallbackSource:
        """Source whose frames this viewport shows; list and switch a product's outputs through it."""
        return self._source

    @property
    def manager(self) -> ViewportManager | None:
        """Viewport manager given to :meth:`register`, or None while unregistered."""
        return self._manager

    @property
    def closed(self) -> bool:
        """Whether the viewport or its source has been closed; a closed viewport cannot be registered again."""
        return self._closed or self._source._closed

    @property
    def navigation(self) -> CameraNavigation | None:
        """Camera prim and initial placement that clients navigate, or None when navigation is disabled."""
        return self._navigation

    @property
    def on_click(self) -> Callable[[np.ndarray, np.ndarray], None] | None:
        """Click-ray callback given at construction, or None when clicks are disabled."""
        return self._on_click

    def navigation_state(self) -> dict[str, Any]:
        """Read the current orbit state without accessing the scene context.

        Returns:
            Navigation state for the client, or an empty mapping when navigation is disabled.
        """
        with self._lock:
            return self._orbit.as_dict() if self._orbit is not None else {}

    def navigate(self, operations: dict[str, Any]) -> dict[str, Any]:
        """Apply orbit, look, pan, dolly or fly gestures, or a ``click`` at a normalized image point.

        Gestures only queue the new pose. Viewer.control flushes it before rendering; applications
        without a viewer call flush_camera themselves. Repeated gestures combine into one write.
        A click calls on_click on the calling thread, after the gestures are queued and without holding
        this viewport's lock. Its ray uses the pose before the gestures in the same request.

        Args:
            operations: Relative camera gestures accepted by the shared viewport client.

        Returns:
            Updated navigation state.

        Raises:
            RuntimeError: The viewport is closed, or on_click raised; the callback's error is the cause.
            ValueError: Navigation is disabled or the gestures are invalid, including a gesture value that is a
                string that does not parse as a number.
            TypeError: A gesture value is neither a number nor a string (for example None or a list), or a
                multi-value gesture is not iterable.
        """
        ray = None
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport is closed")
            if self._orbit is None:
                raise ValueError("Viewport camera navigation is disabled")
            if self._on_click is not None and "click" in operations:
                operations = dict(operations)
                x, y = (float(value) for value in operations.pop("click"))
                if not (0 <= x <= 1 and 0 <= y <= 1):
                    raise ValueError("click requires two numbers from 0 to 1")
                tangent, aspect = self._lens
                right, up, back, eye = np.reshape(self._orbit.matrix(), (4, 4))[:, :3]
                direction = (2 * x - 1) * tangent * right + (1 - 2 * y) * tangent * aspect * up - back
                ray = eye, direction / np.linalg.norm(direction)
            if operations:
                self._orbit = apply_navigation(self._orbit, operations)
                self._camera_pending = True
            state = self._orbit.as_dict()
        if ray is not None:
            # Outside the lock, so the callback may close or navigate this viewport. Wrapping keeps an
            # application error from being reported as an invalid gesture.
            try:
                self._on_click(*ray)
            except Exception as error:
                raise RuntimeError(f"on_click failed: {error}") from error
        return state

    def flush_camera(self, *, context: IContext | None = None) -> bool:
        """Write the latest pending camera pose once before rendering.

        Viewer.control calls this automatically after routing queued input. Creating another viewer
        never resets the camera. With no navigation since the last flush, this performs no scene work.

        Args:
            context: Active SimulationView for scheduled writes; omit for direct context authoring.

        Returns:
            Whether a pending pose was written.

        Raises:
            RuntimeError: The viewport is closed.
            StatusError: The context rejected the camera pose.
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport is closed")
            if self._camera_pending:
                self._source._write_camera(self._navigation.path, self._orbit.matrix(), context=context)
                self._camera_pending = False
                return True
            return False

    def read_capture_id(self, *, context: IContext | None = None) -> int:
        """Read the latest capture ordinal without reading pixel storage.

        Args:
            context: Active simulation view for ordered participant reads; omit to read completed output.

        Returns:
            Latest visible capture ordinal, or zero before the first publication.

        Raises:
            RuntimeError: The viewport is closed.
            StatusError: The context rejected the metadata read.
            TypeError: The context is not a native simulation reader.
            ValueError: Publication metadata is malformed.
        """
        return self.read_publication(context=context)[1]

    def read_publication(self, *, context: IContext | None = None) -> tuple[int, int]:
        """Read the producer generation and capture ordinal without reading pixel storage.

        Compare both values when detecting new output; a replacement producer can reuse an ordinal.

        Args:
            context: Active simulation view for ordered participant reads; omit to read completed output.

        Returns:
            Producer generation and capture ordinal, or two zeros before the first publication. A
            :class:`CallbackSource` reports the newest frame its callback returned and ignores ``context``.

        Raises:
            RuntimeError: The viewport is closed.
            StatusError: The context rejected the metadata read.
            TypeError: The context is not a native simulation reader.
            ValueError: Publication metadata is malformed.
        """
        if self.closed:
            raise RuntimeError("Viewport is closed")
        return self._source.read_publication(context=context)

    @property
    def visible(self) -> bool:
        """Whether a consumer currently requests frames from this viewport; False until a manager registers it."""
        manager = self._manager
        return not self.closed and manager is not None and manager.is_visible(self.source_id)

    def write_camera_transform(self, transform: Sequence[float], *, context: IContext | None = None) -> None:
        """Write the navigation camera's row-major world transform through the client context.

        Args:
            transform: Sixteen row-vector matrix components, including translation in the last row.
            context: Active simulation view for scheduled writes; omit for direct context authoring.

        Raises:
            RuntimeError: The viewport is closed.
            ValueError: The transform is not finite, affine, rigid or representable by orbit navigation.
            StatusError: The context rejected the camera pose.
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("Viewport is closed")
            if self._navigation is None:
                raise ValueError("Viewport camera navigation is disabled")
            matrix = np.asarray(transform, dtype=np.float64).reshape(4, 4)
            if not np.isfinite(matrix).all():
                raise ValueError("Camera transform must contain finite components")
            if not np.allclose(matrix[:, 3], (0.0, 0.0, 0.0, 1.0), atol=1e-6):
                raise ValueError("Camera transform must be affine")
            rotation = matrix[:3, :3]
            if not np.allclose(rotation @ rotation.T, np.eye(3), atol=1e-5) or np.linalg.det(rotation) < 0:
                raise ValueError("Camera transform must contain a rigid rotation")
            orbit = OrbitCamera.from_matrix(
                matrix.ravel(), world_up=self._orbit.world_up, distance=self._orbit.distance
            )
            if not np.allclose(np.asarray(orbit.matrix()).reshape(4, 4), matrix, rtol=0, atol=1e-5):
                raise ValueError(
                    "Camera transform must have no roll and stay at least one degree from the world-up axis"
                )
            self._source._write_camera(self._navigation.path, matrix, context=context)
            self._orbit = orbit
            self._camera_pending = False

    def close(self) -> None:
        """Close the source, waiting for running opens and reads; a :class:`RenderProductSource` releases its context.

        Close the viewer first; a manager that still runs fails to connect this viewport's source afterwards.
        """
        with self._lock:
            if self._closed:
                return
            # After this, camera writes are refused, so none reaches the source while it closes.
            self._closed = True
            self._orbit = None
            self._camera_pending = False
        self._source.close()

    def __enter__(self) -> Viewport:
        """Return the source owner.

        Returns:
            This resource owner.
        """
        return self

    def __exit__(
        self,
        kind: type[BaseException] | None,
        error: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        """Close frame readers before leaving the context scope.

        Args:
            kind: Exception type, or None on normal exit.
            error: Raised exception, or None on normal exit.
            traceback: Exception traceback, or None on normal exit.
        """
        try:
            self.close()
        except Exception as cleanup_error:
            if error is None:
                raise
            error.add_note(f"Viewport cleanup also failed: {cleanup_error}")
