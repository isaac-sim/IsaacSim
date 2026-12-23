# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Application signaling and lifetime management for shared WebRTC providers."""

from __future__ import annotations

import threading
import time
import uuid
from collections.abc import Callable
from dataclasses import replace
from typing import Any

from isaacsim.application.host.impl.transport import Access, Request, Router
from isaacsim.viewports.manager import ViewportFrame, to_rgba8


def video_frame(frame: ViewportFrame | None) -> ViewportFrame | None:
    """Prepare a frame for the video encoder, keeping CUDA RGBA8 storage for NVENC.

    Args:
        frame: Retained frame, or None when none is available.

    Returns:
        The frame itself for CUDA RGBA8 pixels, a CPU RGBA8 copy otherwise, or None without pixels.
    """
    if frame is None or frame.pixels is None:
        return None
    if (
        frame.memory == "cuda"
        and getattr(frame.pixels.dtype, "__name__", None) == "uint8"
        and frame.pixels.shape[-1] == 4
    ):
        return frame
    # Video and HTTP previews share the same explicit display conversion.
    return replace(frame, pixels=to_rgba8(frame.read_pixels()), memory="cpu")


class WebRtcPresenter:
    """Authorize signaling through the application's existing session routes.

    Args:
        read: Read the newest retained frame for an active viewport slot.
        reader_factory: Optional per-session reader that waits for producer progress.
        authorize: Optional ownership check before signaling and each frame read.
    """

    def __init__(
        self,
        read: Callable[[int], ViewportFrame | None],
        *,
        reader_factory: Callable[[int], Callable[[], ViewportFrame | None]] | None = None,
        authorize: Callable[[str, int], None] | None = None,
    ) -> None:
        from isaacsim.viewports.video import WebRtcSession

        self._session_type = WebRtcSession
        self._read = read
        self._reader_factory = reader_factory
        self._authorize = authorize
        self._session_views: dict[str, int] = {}
        self._sessions: dict[str, tuple[str, Any, float]] = {}
        self._lock = threading.Lock()
        self._stopping = threading.Event()
        self._thread = threading.Thread(target=self._reap, name="viewport-webrtc", daemon=True)
        self._thread.start()

    def register_routes(self, router: Router) -> None:
        """Register session-authorized offer and teardown routes.

        Args:
            router: Host router enforcing session access before dispatch.
        """
        router.add("GET", "/presentation/stats", self._stats, access=Access.SESSION)
        router.add("POST", "/presentation/offer", self._offer, access=Access.SESSION)
        router.add("POST", "/presentation/close", self._close, access=Access.SESSION)

    def stop(self) -> None:
        """Close peers and stop the connection reaper. Safe to call repeatedly."""
        self._stopping.set()
        with self._lock:
            sessions = list(self._sessions.values())
            self._sessions.clear()
            self._session_views.clear()
        for _, session, _ in sessions:
            session.close()
        self._thread.join(timeout=5)

    def close_owner(self, owner: str) -> None:
        """Close all video peers belonging to a disconnected client.

        Args:
            owner: Owning session identifier.
        """
        with self._lock:
            identifiers = [key for key, entry in self._sessions.items() if entry[0] == owner]
        for identifier in identifiers:
            self._release(identifier, owner)

    def close_view(self, view: int) -> None:
        """Close video peers belonging to a closed viewport.

        Args:
            view: Physical viewport index.
        """
        with self._lock:
            peers = [(key, entry[0]) for key, entry in self._sessions.items() if self._session_views.get(key) == view]
        for identifier, owner in peers:
            self._release(identifier, owner)

    def _offer(self, request: Request) -> dict[str, Any]:
        body = request.json()
        sdp = body.get("sdp")
        if not isinstance(sdp, str) or not 1 <= len(sdp) <= 65536:
            raise ValueError("An SDP offer of at most 65536 characters is required")
        encoder = body.get("encoder", "auto")
        if encoder not in ("auto", "cpu"):
            raise ValueError("Video encoder must be auto or cpu")
        view = request.view()
        owner = request.session.session_id
        if self._authorize is not None:
            self._authorize(owner, view)
        # Validate that this output is active before creating peer resources.
        self._read(view)
        reader = self._reader_factory(view) if self._reader_factory else lambda: self._read(view)

        def read_owned() -> ViewportFrame | None:
            if self._authorize is not None:
                self._authorize(owner, view)
            frame = reader()
            if self._authorize is not None:
                self._authorize(owner, view)
            return frame

        identifier = uuid.uuid4().hex
        with self._lock:
            if self._stopping.is_set() or len(self._sessions) >= 16:
                raise ValueError("Video presentation is unavailable or at capacity")
            session = self._session_type(read_owned, encoder=encoder)
            self._sessions[identifier] = (owner, session, time.monotonic() + 60)
            self._session_views[identifier] = view
        try:
            answer = session.answer(sdp)
        except BaseException:
            self._release(identifier, owner)
            raise
        statistics = session.statistics()
        return {"id": identifier, "type": "answer", "sdp": answer, "codec": statistics["codec"], "encoder": encoder}

    def _stats(self, request: Request) -> dict[str, Any]:
        return self._statistics(request.param("id"), request.session.session_id)

    def _statistics(self, identifier: str, owner: str) -> dict[str, Any]:
        with self._lock:
            entry = self._sessions.get(identifier)
            if entry is None or entry[0] != owner:
                raise ValueError("No presentation owned by this session")
        return entry[1].statistics()

    def _close(self, request: Request) -> dict[str, bool]:
        identifier = request.json().get("id")
        if not isinstance(identifier, str):
            raise ValueError("A presentation id is required")
        self._release(identifier, request.session.session_id)
        return {"closed": True}

    def _release(self, identifier: str, owner: str) -> None:
        with self._lock:
            entry = self._sessions.get(identifier)
            if entry is None:
                return
            if entry[0] != owner:
                raise ValueError("Presentation belongs to another session")
            del self._sessions[identifier]
            self._session_views.pop(identifier, None)
        entry[1].close()

    def _reap(self) -> None:
        while not self._stopping.wait(1):
            with self._lock:
                sessions = list(self._sessions.items())
            for identifier, (owner, session, deadline) in sessions:
                phase = session.statistics()["state"]
                if phase in ("failed", "closed", "disconnected") or (
                    phase != "connected" and time.monotonic() >= deadline
                ):
                    self._release(identifier, owner)
