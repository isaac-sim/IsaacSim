# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Session-scoped local GPU presentation of configured renderer output."""

from __future__ import annotations

import json
import secrets
import threading
import time
from typing import Any

from isaacsim.application.host.impl.transport import Access, Request, Router
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.presentation import LocalTextureServer

_LOGGER = Logger(__name__)


def _dtype_name(dtype: Any) -> str:
    """Normalize NumPy/array dtype names, scalar classes, and string metadata.

    Args:
        dtype: Dtype metadata or a scalar class describing the frame's elements.

    Returns:
        Dtype name, or an empty string when no name is available.
    """
    if isinstance(dtype, str):
        return dtype
    return getattr(dtype, "__name__", None) or getattr(dtype, "name", "")


class GpuPresenter:
    """Authorize local texture consumers and release idle texture leases.

    Args:
        views: Application viewport owner.
    """

    def __init__(self, views: Any) -> None:
        self._views = views
        self._lock = threading.RLock()
        self._demand_gate = threading.Lock()
        self._update_demand = getattr(views, "set_gpu_demand", None)
        self._demand: dict[int, bool | None] = {}
        self._demand_errors: dict[int, str] = {}
        self._demand_revision = 0
        self._sessions: dict[str, tuple[str, int, float]] = {}
        self._frames: dict[str, dict[str, Any]] = {}
        self._missing_since: dict[str, float] = {}
        self._server = None
        self._stopping = threading.Event()
        self._reaper = None

    def register_routes(self, router: Router) -> None:
        """Add authorized open/close routes.

        Args:
            router: Application request router.
        """
        router.add("POST", "/presentation/gpu/open", self._open, access=Access.SESSION)
        router.add("POST", "/presentation/gpu/close", self._close, access=Access.SESSION)

    def close_owner(self, owner: str) -> None:
        """Release native presentation tokens before their client's slots are reused.

        Args:
            owner: Owning session identifier.
        """
        changed = set()
        with self._lock:
            for token, entry in list(self._sessions.items()):
                if entry[0] == owner:
                    changed.add(entry[1])
                    self._release(token)
        for view in changed:
            self._refresh_demand(view)

    def close_view(self, view: int) -> None:
        """Release texture leases belonging to a closed viewport.

        Args:
            view: Physical viewport index.
        """
        with self._lock:
            for token, entry in list(self._sessions.items()):
                if entry[1] == view:
                    self._release(token)
        self._refresh_demand(view)

    def _open(self, request: Request) -> dict[str, str]:
        view = request.view()
        authorize = getattr(self._views, "authorize_gpu", None)
        if authorize is not None:
            authorize(request.session.session_id, view)
        with self._lock:
            if self._stopping.is_set():
                raise RuntimeError("GPU presentation is stopping")
            if len(self._sessions) >= 16:
                raise ValueError("Too many GPU presentation sessions")
            if self._server is None:
                self._server = LocalTextureServer(self._read)
                self._reaper = threading.Thread(target=self._reap, name="viewport-texture-leases", daemon=True)
                self._reaper.start()
            token = secrets.token_hex(24)
            self._sessions[token] = (request.session.session_id, view, time.monotonic())
            self._frames[token] = {}
            result = {"path": self._server.path, "id": token}
        self._refresh_demand(view)
        return result

    def invalidate_demand(self, view: int | None = None) -> None:
        """Reapply native demand after the renderer or selected output changes.

        Args:
            view: Changed viewport, or all viewports after a world rebuild.
        """
        with self._lock:
            self._demand_revision += 1
            if view is None:
                self._demand.clear()
                self._demand_errors.clear()
            else:
                self._demand.pop(view, None)
                self._demand_errors.pop(view, None)

    def _refresh_demand(self, view: int) -> bool | None:
        """Apply the viewport's current native presentation demand.

        Renderer failures are retained for image fallback. Unexpected failures are
        also logged so they do not interrupt texture lease cleanup.

        Args:
            view: Physical viewport index whose demand should be updated.

        Returns:
            True when demand is applied, False when unsupported or the update fails,
            or None while loading, awaiting registration, or after concurrent invalidation.
        """
        # Serialize updates, but never hold the broker lock across world access. A concurrent close must
        # apply after an in-flight enable, and renderer publication must remain able to release leases.
        with self._demand_gate:
            with self._lock:
                revision = self._demand_revision
            enabled = self.has_view(view)
            error = None
            try:
                result = self._update_demand(view, enabled) if self._update_demand is not None else False
            except ValueError as failure:
                result, error = False, str(failure)
            except Exception as failure:  # noqa: BLE001 - renderer teardown must not stop lease cleanup
                result, error = False, f"Native texture demand failed: {type(failure).__name__}: {failure}"
                _LOGGER.warning(f"GPU presentation for viewport {view} could not update demand: {failure}")
            with self._lock:
                if revision != self._demand_revision:
                    return None
                if enabled:
                    self._demand[view] = result
                    if error is not None:
                        self._demand_errors[view] = error
                    else:
                        self._demand_errors.pop(view, None)
                else:
                    self._demand.pop(view, None)
                    self._demand_errors.pop(view, None)
            return result

    @ovpc.profile(name="GpuPresenter._read", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX)
    def _read(self, packet: dict[str, Any]) -> tuple[dict[str, Any], list[int], Any]:
        token = packet.get("id")
        with self._lock:
            if not isinstance(token, str) or token not in self._sessions:
                raise ValueError("Unknown GPU presentation")
            releases = packet.get("releases", [])
            if not isinstance(releases, list) or len(releases) > 3 or any(not isinstance(v, str) for v in releases):
                raise ValueError("Invalid texture releases")
            for allocation in releases:
                self._frames[token].pop(allocation, None)
            if "release" in packet:
                if not isinstance(packet["release"], str):
                    raise ValueError("Invalid texture allocation")
                self._frames[token].pop(packet["release"], None)
                return {"released": True}, [], None
            if len(self._frames[token]) >= 3:
                return {"pending": True}, [], None
            owner, view, _ = self._sessions[token]
            self._sessions[token] = (owner, view, time.monotonic())
            demand = self._demand.get(view)
        if demand is None:
            demand = self._refresh_demand(view)
        with self._lock:
            error = self._demand_errors.get(view)
        if error is not None:
            raise ValueError(f"{error}; use image presentation")
        demand_driven = demand is not False
        frame = self._views.read_frame(view)
        if frame is not None and not packet.get("probe"):
            identity = json.dumps([frame.source, str(frame.generation), str(frame.frame_id)], separators=(",", ":"))
            if packet.get("after") == identity:
                with self._lock:
                    self._missing_since.pop(token, None)
                return {"unchanged": True}, [], None
        native = None if frame is None else frame.owner
        info = getattr(native, "texture_info", None)
        if info is None:
            # An established native stream can temporarily exhaust its export pool.
            # A new demand also needs one render before a texture exists. Retry briefly, then fall back
            # if the renderer has permanently disabled export rather than freezing an established pane.
            if frame is not None and frame.pixels is not None:
                if not packet.get("after") and not demand_driven:
                    return {"imageFallback": "This renderer published pixels without a native texture"}, [], None
                pixels = frame.pixels
                dtype = pixels.dtype
                if len(pixels.shape) != 3 or pixels.shape[-1] != 4 or _dtype_name(dtype) != "uint8":
                    raise ValueError("Native texture export requires RGBA8 color output; use image presentation")
                with self._lock:
                    if token not in self._sessions:
                        raise ValueError("GPU presentation closed during capture")
                    missing = self._missing_since.setdefault(token, time.monotonic())
                if time.monotonic() - missing >= 4.0:
                    raise ValueError("Native texture export remained unavailable; use image presentation")
            return {"pending": True}, [], None
        with self._lock:
            self._missing_since.pop(token, None)
        descriptors = [plane.pop("fd") for plane in info["handle"]["nativePixmap"]["planes"]]
        result = {
            "textureInfo": info,
            "sequence": str(frame.frame_id),
            "capture": frame.metadata(),
            "synchronization": "producer-complete",
        }
        offer = getattr(self._views, "offer_frame", None)
        if offer is not None:
            result["capture"]["offer_id"] = offer(view, frame)
            if not result["capture"]["offer_id"]:
                return {"pending": True}, [], None
        if packet.get("probe") and frame.pixels is not None:
            pixels = frame.read_pixels()
            height, width = pixels.shape[:2]
            points = [(int((width - 1) * x / 4), int((height - 1) * y / 4)) for y in range(5) for x in range(5)]
            result["samples"] = [[x, y, *map(int, pixels[y, x, :4])] for x, y in points]
        with self._lock:
            if token not in self._sessions:
                raise ValueError("GPU presentation closed during capture")
            allocation = secrets.token_hex(12)
            self._frames[token][allocation] = native
            result["allocation"] = allocation
        return result, descriptors, native

    def _close(self, request: Request) -> dict[str, bool]:
        token = request.json().get("id")
        with self._lock:
            entry = self._sessions.get(token)
            if entry is not None:
                if entry[0] != request.session.session_id:
                    raise ValueError("Presentation belongs to another session")
                self._release(token)
        if entry is not None:
            self._refresh_demand(entry[1])
        return {"closed": True}

    def _release(self, token: str) -> None:
        self._sessions.pop(token)
        self._missing_since.pop(token, None)
        for frame in self._frames.pop(token).values():
            frame.retire_texture()

    def has_view(self, view: int) -> bool:
        """Whether a native presentation session is open for this slot.

        Args:
            view: Viewport slot index.

        Returns:
            Whether any live texture lease belongs to the slot.
        """
        with self._lock:
            return any(entry[1] == view for entry in self._sessions.values())

    def _reap(self) -> None:
        while not self._stopping.wait(1):
            changed = set()
            with self._lock:
                for token, (_, view, updated) in list(self._sessions.items()):
                    if time.monotonic() - updated > 5:
                        changed.add(view)
                        self._release(token)
            for view in changed:
                self._refresh_demand(view)

    def stop(self) -> None:
        """Release texture leases and stop the local broker."""
        self._stopping.set()
        if self._reaper is not None:
            self._reaper.join(timeout=2)
        if self._server is not None:
            self._server.close()
        with self._lock:
            views = {entry[1] for entry in self._sessions.values()}
            for token in list(self._sessions):
                self._release(token)
        for view in views:
            self._refresh_demand(view)
