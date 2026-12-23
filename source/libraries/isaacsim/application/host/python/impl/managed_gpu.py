# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Bridge borrowed viewport frames to the shared local texture broker."""

from __future__ import annotations

import threading
from collections.abc import Collection
from contextlib import suppress
from typing import Any

from isaacsim.application.host.impl.gpu_presentation import GpuPresenter
from isaacsim.application.host.impl.presentation import WebRtcPresenter, video_frame


class ManagedGpu:
    """Read completed viewport frames for authenticated native consumers on request.

    Args:
        frames: Owner of managed frame routes and display acknowledgements.
        sources: Identifiers of the viewport sources supplying optional native image references.
        video: Whether to offer the slots as WebRTC video when the video runtime loads.
    """

    def __init__(self, frames: Any, sources: Collection[str], *, video: bool = False) -> None:
        self.frames = frames
        self.sources = frozenset(sources)
        self._lock = threading.RLock()
        self._slots: dict[int, tuple[str, str]] = {}
        self._closed = False
        self._visible: set[tuple[str, str]] = set()
        self.presenter = GpuPresenter(self)
        self.presenter.register_routes(frames.host.router)
        frames.host.add_session_cleanup(self.presenter.close_owner)
        self.video: WebRtcPresenter | None = None
        # Without the video runtime, panes keep native and image presentation.
        with suppress(ImportError, OSError):
            self.video = WebRtcPresenter(self.read_video, authorize=self.authorize_gpu) if video else None
        if self.video is not None:
            self.video.register_routes(frames.host.router)
            frames.host.add_session_cleanup(self.video.close_owner)

    def describe(self, owner: str, pane: str) -> int | None:
        """Return a stable local presentation slot for an owned pane.

        Args:
            owner: Session owning the pane.
            pane: Manager pane identifier.

        Returns:
            Slot index, or None when all native slots are occupied.
        """
        key = (owner, pane)
        with self._lock:
            if self._closed:
                return None
            for slot, current in self._slots.items():
                if current == key:
                    return slot
            for slot in range(16):
                if slot not in self._slots:
                    self._slots[slot] = key
                    return slot
        return None

    def authorize_gpu(self, owner: str, view: int) -> None:
        """Reject slots not owned by the requesting live session.

        Args:
            owner: Requesting session.
            view: Native slot index.

        Raises:
            ValueError: The slot belongs to another session or no longer exists.
        """
        with self._lock:
            key = self._slots.get(view)
        if key is None or key[0] != owner:
            raise ValueError("GPU viewport belongs to another session")
        self.frames.host.viewport_manager.state(key[1], owner=owner)

    def uses_gpu(self, key: tuple[str, str]) -> bool:
        """Check whether this pane has an active native consumer.

        Args:
            key: Session and pane identifiers.

        Returns:
            Whether native presentation is enabled for this pane.
        """
        with self._lock:
            slots = [slot for slot, current in self._slots.items() if current == key]
        return any(self.presenter.has_view(slot) for slot in slots)

    def read_frame(self, view: int) -> Any:
        """Read the latest completed frame for a visible, authorized pane.

        Args:
            view: Native slot index.

        Returns:
            Retained frame, or None when the pane cannot supply one.
        """
        key = self._visible_pane(view)
        if key is None:
            return None
        try:
            # The manager retains the provider through this read. Do not hold session or broker locks while
            # a context read waits for publication; capture and teardown must be able to make progress.
            frame = self.frames.host.viewport_manager.read_frame(key[1], owner=key[0])
        except KeyError:
            # Closing or replacing a pane can invalidate an in-flight provider callback.
            return None
        return frame if self._visible_pane(view) == key else None

    def read_video(self, view: int) -> Any:
        """Read a video frame and keep the producer rendering for the open peer.

        Args:
            view: Native slot index.

        Returns:
            Frame prepared for the video encoder, or None when the pane cannot supply one.
        """
        frame = self.read_frame(view)
        # Keep only a producer-rendered source rendering; another source supplies frames on its own.
        if frame is not None and frame.source in self.frames.render_sources:
            self.frames.request_frame()
        return video_frame(frame)

    def _visible_pane(self, view: int) -> tuple[str, str] | None:
        """Validate the live pane without renewing its HTTP session lease."""
        with self._lock:
            key = self._slots.get(view)
            if self._closed or self.frames._closed or key not in self._visible:
                return None
        session = self.frames.host.sessions.peek(key[0])
        if session is None or not session.active:
            return None
        try:
            pane = self.frames.host.viewport_manager.state(key[1], owner=key[0])
        except KeyError:
            return None
        descriptor = pane.get("presentation") or {}
        if (
            pane["source"] not in self.sources
            # A previewed output, such as depth, is delivered as converted images, never as raw native textures.
            or self.frames.needs_preview(pane["source"])
            or not pane["visible"]
            or pane["phase"] != "ready"
            or descriptor.get("type") != "image"
            or descriptor.get("url")
        ):
            return None
        return key

    def offer_frame(self, view: int, frame: Any) -> str:
        """Record a native offer using the same identity as the CPU transport.

        Args:
            view: Native slot index.
            frame: Captured frame being offered to the client.

        Returns:
            Opaque acknowledgement token.
        """
        key = self._visible_pane(view)
        if key is None:
            return ""
        return self.frames.offer(key, self.frames.capture_identity(frame), source=frame.source, native=True)

    def update(self, panes: list[tuple[Any, dict]]) -> None:
        """Refresh visibility and release expired native presentation slots.

        Args:
            panes: The owner's current session/pane snapshot, shared with frame delivery.
        """
        live, visible = set(), set()
        for session, pane in panes:
            with session.lock:
                if not session.active or pane["source"] not in self.sources:
                    continue
                key = (session.session_id, pane["id"])
                live.add(key)
                if pane["visible"]:
                    visible.add(key)
        with self._lock:
            stale = [(slot, key) for slot, key in self._slots.items() if key not in live]
        # The broker calls back into us while closing; do not invert its lock order.
        for slot, key in stale:
            # A pane can open on an HTTP thread after the owner's snapshot was taken. Absence from that snapshot
            # does not prove closure: validate against the live manager before retiring its presentation lease.
            session = self.frames.host.sessions.peek(key[0])
            if session is not None and session.active:
                try:
                    self.frames.host.viewport_manager.state(key[1], owner=key[0])
                except (LookupError, ValueError):
                    pass
                else:
                    continue
            self.presenter.close_view(slot)
            if self.video is not None:
                self.video.close_view(slot)
            with self._lock:
                self._slots.pop(slot, None)
        with self._lock:
            self._visible = visible

    def close(self) -> None:
        """Stop native and video requests and retire outstanding image leases."""
        with self._lock:
            self._closed = True
            self._visible.clear()
        self.presenter.stop()
        if self.video is not None:
            self.video.stop()
        with self._lock:
            self._slots.clear()
