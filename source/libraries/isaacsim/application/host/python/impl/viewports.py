# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Viewports: frames, picking, render vars and their HTTP routes.

Renderer participants render active viewer products and supported scene products; each viewer product renders with
the render mode its viewport selected, and scene products with the default renderer. Inactive viewer products are
suspended without changing their authored resolution. A pane subscribes to its free-camera product or an authored
camera output, whose settings remain unchanged. Frames are read from the owner's renderer frame attributes through a
cached ``ContextOutput`` after each step, encoded when someone watches, and published to a newest-wins stream. Picks
are written by the capture participant and answered by the renderer in the same frame.
"""

from __future__ import annotations

import itertools
import json
import math
import struct
import threading
import time
from collections.abc import Callable, MutableSequence, Sequence
from concurrent.futures import Future
from dataclasses import dataclass, replace
from http import HTTPStatus
from typing import TYPE_CHECKING, Any, NamedTuple

import numpy as np
from isaacsim.application.host.impl import picking
from isaacsim.application.host.impl.camera import CameraRig
from isaacsim.application.host.impl.presentation import video_frame
from isaacsim.application.host.impl.selection import Selection
from isaacsim.application.host.impl.streams import StreamId, StreamRegistry
from isaacsim.application.host.impl.transport import (
    Access,
    NoSuchViewError,
    RawResponse,
    ReloadingError,
    Request,
    Router,
    ServiceError,
    StreamResponse,
    ViewportInactiveError,
)
from isaacsim.application.host.impl.world import DEFAULT_RENDERER_MODES, RendererMode, RendererPlan
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.manager import to_rgba8
from isaacsim.viewports.presentation import FrameEncoder

if TYPE_CHECKING:
    from isaacsim.application.host.impl.run_loop import SimulationHost
    from isaacsim.application.host.impl.stage_access import StageAccess
    from isaacsim.application.host.impl.world import World

__all__ = ["ViewportSet", "ViewportSpec"]

_LOGGER = Logger(__name__)

#: How often a publisher re-checks for demand and new frames without a step.
POLL_SECONDS = 0.1

#: Reads of a frame and the step it follows before the newest pair is used, if steps keep completing in between.
LABEL_ATTEMPTS = 3

#: How long ``/frame`` waits for a first frame.
FRAME_WAIT_SECONDS = 2.0

#: Long-poll ceiling of ``/frame``.
MAX_POLL_SECONDS = 30.0

#: Most frames per second a subscription may declare.
MAX_RATE_HZ = 1000.0

#: Color data types a stream can display: 8-bit, or floating point converted to 8-bit by :func:`to_rgba8`.
_DISPLAYABLE_TYPES = frozenset({"color4f", "color4h", "color3f", "color3h", "color4b", "uchar4", ""})


@dataclass(frozen=True)
class ViewportSpec:
    """One viewport slot as authored by the app.

    Each viewport needs its own ``camera`` and ``product``: restoring a world writes every viewport's camera pose and
    product binding in one batch, which cannot write the same prim twice.
    """

    #: Slot index.
    index: int
    #: RenderProduct path; listed in the viewport participant's configuration.
    product: str
    #: Viewer-owned Camera prim with ``xformOpOrder = ["xformOp:transform"]``.
    camera: str
    #: Name of the default RenderVar under the product, such as ``LdrColor``.
    render_var: str = "LdrColor"
    #: Initial render size of an active slot.
    resolution: tuple[int, int] = (1280, 720)
    #: Initial built-in view.
    standard_view: str = "perspective"
    #: Orbit radius of the free camera in meters, converted to the stage's units per scene.
    distance: float = 15.0


class _FramePublisher:
    """Encode one slot's newest frame for active consumers.

    Args:
        slot: Viewport state supplying the frame.
        host: Simulation host owning the renderer.
        streams: Registry publishing encoded frames.
        encoder: Shared image encoder.
    """

    def __init__(
        self,
        slot: _Slot,
        host: SimulationHost,
        streams: StreamRegistry,
        encoder: FrameEncoder,
    ) -> None:
        self._slot = slot
        self._host = host
        self._streams = streams
        self._encoder = encoder
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._encoded: tuple[int, str, int, int] | None = None
        self._encoded_steps = -1
        self.completed = 0
        self.failed = 0
        self.idle_skipped = 0
        self.presented: tuple[int, int] = (-1, -1)
        self.last_error: str | None = None
        self.on_first_frame: Callable[[], None] | None = None

    @property
    def alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    @property
    def current(self) -> bool:
        """Whether the newest published frame was read after the newest step."""
        return self._encoded_steps >= self._host.progress.steps

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name=f"viewport-{self._slot.spec.index}-frames", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5.0)

    def _run(self) -> None:
        steps = -1
        next_publish = 0.0
        interval = 0.0
        while not self._stop.is_set():
            steps = self._host.wait_for_progress(steps, POLL_SECONDS).steps
            stream = self._slot.stream_id
            if stream is None:
                continue
            wanted = self._streams.wanted(stream)
            if not wanted and self.completed > 0:
                self.idle_skipped += 1
                continue
            requested_interval = self._streams.publish_interval(stream)
            if requested_interval != interval:
                interval, next_publish = requested_interval, 0.0
            now = time.monotonic()
            if wanted and now < next_publish:
                continue
            completed = self.completed
            try:
                self._publish_newest(stream)
                if self.completed != completed:
                    next_publish = max(next_publish + interval, now) if next_publish else now + interval
            except ReloadingError:
                continue
            except Exception as error:  # noqa: BLE001 - one bad frame must not stop the publisher
                self.failed += 1
                self.last_error = f"{type(error).__name__}: {error}"

    @ovpc.profile(
        name="_FramePublisher._publish_newest",
        category="isaacsim.application.host",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def _publish_newest(self, stream: StreamId) -> None:
        with self._host.reading(wait=False) as world:
            if world.frames_stepped == 0:
                # Only the renderer's initial frame exists; it predates the first captured edits.
                return
            progress = self._host.progress
            if (
                self._encoded is not None
                and self._encoded_steps == progress.steps
                and self._encoded[:2] == (progress.generation, str(stream))
                and self._streams.latest(stream) is not None
            ):
                return
            # A step completing between reading the progress and the frame would label a newer render with the
            # older simulation time; read again until both come from the same step.
            for _ in range(LABEL_ATTEMPTS):
                progress = self._host.progress
                path = stream.render_var_path
                try:
                    output = world.renderer_output(path, product=stream.render_product)
                except StatusError as error:
                    if error.code != StatusCode.NOT_FOUND and (
                        error.code != StatusCode.INVALID_ARGUMENT or "absent" not in error.details
                    ):
                        raise
                    return  # The product is still being cloned or registered, so it has no frame yet.
                frame = output.read_frame() if output is not None else None
                if frame is None or frame.pixels is None:
                    return
                if self._host.progress.steps == progress.steps:
                    break
            else:
                return  # Retry next tick rather than mislabel a capture during continuous stepping.
        with self._slot.lock:
            if self._slot.stream_id != stream:
                return
            source_name = (self._slot.output or {}).get("source_name", "")
            source_type = (self._slot.output or {}).get("source_type", "raw")
            generation = progress.generation
            key = (generation, str(stream), int(frame.frame_id), int(progress.sim_time_ns))
            if key == self._encoded and self._streams.latest(stream) is not None:
                self._encoded_steps = progress.steps
                return
        frame = replace(frame, source=str(stream), generation=generation)
        pixels = to_rgba8(output.preview_pixels(frame, source_name, source_type))
        payload, encoding = self._encoder.encode(pixels)
        # The frame was rendered at owner time; label it with the simulation time of the step it was read after.
        sim_time_ns = int(progress.sim_time_ns)
        with self._slot.lock:
            if self._slot.stream_id != stream:
                return
            self._streams.publish(
                stream,
                payload,
                sim_time_ns=sim_time_ns,
                width=pixels.shape[1],
                height=pixels.shape[0],
                encoding=encoding,
                capture=frame.metadata(),
            )
        del frame, pixels
        self._encoded = key
        self._encoded_steps = progress.steps
        self.presented = (key[2], sim_time_ns)
        self.completed += 1
        self.last_error = None
        if self.completed == 1 and self.on_first_frame is not None:
            self.on_first_frame()


class _Move(NamedTuple):
    """A viewport's move to another renderer of the same world."""

    #: Completes once the move is published; it can fail although the move applied, when a later command fails.
    future: Future[Any]
    #: World the move was submitted to, which records the renderer that renders the product.
    world: World
    #: World generation the move was submitted to.
    generation: int
    #: Render mode moved to.
    mode: RendererMode


class _Slot:
    """One viewport slot's state.

    Args:
        spec: Output identity and initial viewport settings.
        camera: Navigation rig owned by this slot.
    """

    def __init__(self, spec: ViewportSpec, camera: CameraRig) -> None:
        self.spec = spec
        self.camera = camera
        self.lock = threading.RLock()
        self.active = False
        self.render_var = spec.render_var
        self.product: str | None = spec.product
        self.output: dict[str, Any] | None = None
        self.pending_output_selection = False
        self.publisher: _FramePublisher | None = None
        # Renderer state, guarded by the viewport set's renderer lock.
        #: Render mode the viewport's product renders with.
        self.renderer_mode: RendererMode | None = None
        #: Render mode a switch in progress moves to.
        self.requested_mode: RendererMode | None = None
        #: When the switch in progress was requested, relative to other slots' switches; later ones apply last.
        self.request_order = 0
        #: Why the last switch failed; None after a successful one.
        self.renderer_error: str | None = None
        #: An in-place move in progress.
        self.move: _Move | None = None
        #: Whether the switch in progress asked the host to reload, so the reload's error is this viewport's.
        self.reload_requested = False
        #: Completed moves, successful or not; each re-registered the product, which drops its native export.
        self.completed_moves = 0

    @property
    def stream_id(self) -> StreamId | None:
        with self.lock:
            return StreamId(self.product, self.render_var) if self.active and self.product else None


def _check_distinct_paths(spec: ViewportSpec, others: Sequence[ViewportSpec]) -> None:
    """Refuse a viewport whose free camera or RenderProduct another viewport already uses.

    Restoring a world writes every viewport's camera pose and product binding in one batch, which cannot hold two
    writes of the same prim.

    Args:
        spec: Viewport to add.
        others: Viewports it joins.

    Raises:
        ValueError: The spec reuses another viewport's camera or RenderProduct.
    """
    for other in others:
        if spec.camera == other.camera or spec.product == other.product:
            raise ValueError(f"viewport {spec.index} reuses the camera or RenderProduct of viewport {other.index}")


class ViewportSet:
    """Every viewport slot of the app.

    Args:
        host: The simulation host.
        stage: Stage access.
        streams: Stream registry the frames are published to.
        specs: Slots, in index order.
        encoder: Frame encoder.
        world_up: Stage up axis, for the orbit cameras.
        renderer_name: Default renderer supplied by the world opener (full.rtx, lite.vk or lite.gl); it also names the
            client viewport source. Its first mode renders new viewports and the scene's own RenderProducts.
        renderer_modes: Render modes each viewport may switch to through ``POST /renderer``. Without them, the mode
            of ``renderer_name`` is the only one. Switching to a mode that shares a participant with a running one
            applies its settings without reopening the world, and switches every viewport that participant renders.
        preload_modes: Render modes every world opens even while no viewport renders with them, so switching a
            viewport to them never reopens the world.
        presentation: Requested transport policy for viewport images.
        factory: Optional factory for independent camera and product paths per new pane.
        private_camera_roots: Application-owned camera subtrees excluded from scene-camera choices.

    Raises:
        ValueError: The specs are out of order or two of them share a camera or RenderProduct, or the renderer
            options are inconsistent.
    """

    def __init__(
        self,
        host: SimulationHost,
        stage: StageAccess,
        streams: StreamRegistry,
        specs: Sequence[ViewportSpec],
        *,
        encoder: FrameEncoder | None = None,
        world_up: tuple[float, float, float] = (0.0, 0.0, 1.0),
        renderer_name: str = "full.rtx",
        renderer_modes: Sequence[RendererMode] = (),
        preload_modes: Sequence[RendererMode] = (),
        presentation: str = "http",
        factory: Callable[[int], ViewportSpec] | None = None,
        private_camera_roots: Sequence[str] = (),
    ) -> None:
        if [spec.index for spec in specs] != list(range(len(specs))):
            raise ValueError("viewport specs must be indexed 0..N-1 in order")
        for index, spec in enumerate(specs):
            _check_distinct_paths(spec, specs[:index])
        if renderer_name not in DEFAULT_RENDERER_MODES:
            raise ValueError(f"unsupported renderer: {renderer_name}")
        self.renderer_name = renderer_name
        self._renderer_modes = tuple(renderer_modes) or (DEFAULT_RENDERER_MODES[renderer_name],)
        self._default_mode = next((mode for mode in self._renderer_modes if mode.renderer == renderer_name), None)
        if self._default_mode is None:
            raise ValueError(f"renderer_modes offers no mode of {renderer_name}")
        if not set(preload_modes) <= set(self._renderer_modes):
            raise ValueError("preload_modes must be offered by renderer_modes")
        self._preload_modes = tuple(preload_modes)
        # Guards the slots' renderer state; taken after the output lock, before the host's own locks.
        self._renderer_lock = threading.RLock()
        # Orders switch requests across viewports.
        self._request_orders = itertools.count(1)
        self._loaded_modes: frozenset[RendererMode] = frozenset()
        # Viewports already warned about rendering with a mode the host does not offer.
        self._unoffered_modes: set[tuple[int, RendererMode]] = set()
        self._factory = factory
        self._private_camera_roots = tuple(root.rstrip("/") for root in private_camera_roots)
        # The scene opener shares its mutable list with us. Fixed initial sequences can be tuples.
        self._specs = specs if isinstance(specs, MutableSequence) else list(specs)
        self._next_index = len(specs)
        self._started = False
        self._world_up = world_up
        self._meters_per_unit = 1.0
        self._host = host
        self._stage = stage
        self._streams = streams
        self._encoder = encoder or FrameEncoder()
        self.selection = Selection()
        self._owners: dict[int, str] = {}
        # Acquire demand, output, then the world read gate when locks overlap.
        # Holding a read lease while waiting for demand can deadlock a pending reset.
        # Keep camera/output changes and shared-stream release atomic across concurrent HTTP requests.
        # Reentrant because a camera change calls the public output discovery and selection methods.
        self._output_lock = threading.RLock()
        self._slots = [
            _Slot(
                spec,
                CameraRig(
                    host,
                    stage,
                    product=spec.product,
                    free_camera=spec.camera,
                    standard_view=spec.standard_view,
                    world_up=world_up,
                    distance=spec.distance,
                    bind_product=False,
                    is_private_camera=self.is_private_camera,
                ),
            )
            for spec in specs
        ]
        self._slots = {slot.spec.index: slot for slot in self._slots}
        for slot in tuple(self._slots.values()):
            slot.publisher = _FramePublisher(slot, host, streams, self._encoder)
            slot.renderer_mode = self._default_mode
        self._demand_lock = threading.RLock()
        self._managed_demand: dict[int, dict[str, bool]] = {}
        self._native_demand: dict[int, tuple[int, int, int, bool]] = {}
        self._stopping = threading.Event()
        self._scene: str | None = None
        self._deferred_removals: list[ViewportSpec] = []
        host.add_world_listener(self._restore)
        host.add_world_listener(self._remove_deferred, after_first_step=True)
        self.on_first_frame: Callable[[], None] | None = None
        self._gpu = None
        import sys

        if sys.platform == "linux" and presentation in {"auto", "gpu"} and self._encoder.encoding != "png":
            from isaacsim.application.host.impl.gpu_presentation import GpuPresenter

            self._gpu = GpuPresenter(self)
        self._media = None
        self._auto_presentation = presentation == "auto"
        if presentation == "webrtc" or (self._auto_presentation and self._encoder.encoding != "png"):
            from isaacsim.application.host.impl.presentation import WebRtcPresenter

            try:
                self._media = WebRtcPresenter(self._read_video_frame, reader_factory=self._video_reader)
            except (ImportError, OSError):
                if not self._auto_presentation:
                    raise
        elif presentation not in ("auto", "gpu", "http"):
            raise ValueError(f"Unsupported presentation: {presentation}")

    @property
    def native_textures(self) -> bool:
        """Whether this deployment permits a local GPU presentation probe."""
        return self._gpu is not None

    def spectator_camera(self, owner: str, path: str) -> CameraRig | None:
        """Find an active spectator camera owned by the requesting session."""
        return next(
            (
                slot.camera
                for index, slot in tuple(self._slots.items())
                if slot.active and self._owners.get(index) == owner and slot.camera.free_camera == path
            ),
            None,
        )

    def navigation_camera(self, owner: str, view: int) -> CameraRig | None:
        """Find the active navigation rig for a physical viewport owned by a session."""
        slot = self._slots.get(view)
        return slot.camera if slot is not None and slot.active and self._owners.get(view) == owner else None

    def read_frame(self, view: int) -> Any:
        """Borrow the newest renderer frame for an independent presentation session.

        Args:
            view: Active viewport slot index.

        Returns:
            A retained frame, or None while its world is loading.
        """
        slot = self._active_slot(view)
        try:
            with self._host.reading(wait=False) as world:
                if slot.product != slot.spec.product:
                    return None  # Authored outputs use the HTTP preview path.
                output = world.renderer_output(f"{slot.spec.product}/{slot.render_var}", product=slot.spec.product)
                frame = output.read_frame() if output is not None else None
                return (
                    None
                    if frame is None
                    else replace(
                        frame,
                        source=str(StreamId(slot.spec.product, slot.render_var)),
                        generation=self._host.progress.generation,
                    )
                )
        except (ReloadingError, KeyError, StatusError):
            return None

    def authorize_gpu(self, owner: str, view: int) -> None:
        """Validate a native consumer without changing renderer configuration.

        Args:
            owner: Requesting session identifier.
            view: Active viewport slot index.

        Raises:
            ValueError: The slot belongs to another session or displays an authored output.
        """
        with self._demand_lock:
            assigned = self._owners.get(view)
            if assigned is not None and assigned != owner:
                raise ValueError("GPU viewport belongs to another session")
            slot = self._active_slot(view)
            if slot.product != slot.spec.product:
                raise ValueError("Authored camera outputs use HTTP previews")

    def set_gpu_demand(self, view: int, enabled: bool) -> bool | None:
        """Enable native copies only for products with local texture consumers.

        Args:
            view: Physical viewport slot.
            enabled: Whether any native consumer still owns this slot.

        Returns:
            True when applied, False when no demand hook exists, or None while loading or registration is pending.

        Raises:
            ValueError: Native export is unsupported for the selected output or renderer storage.
        """
        with self._demand_lock:
            slot = self._slots.get(view)
            if slot is None:
                return False
            reason = None if slot.product == slot.spec.product else "Authored camera outputs use HTTP previews"
            requested = enabled
            try:
                with self._host.reading(wait=False) as world:
                    if requested and reason is None:
                        path = f"{slot.spec.product}/{slot.render_var}"
                        source = self._text(world, path, "sourceName") or slot.render_var
                        data_type = self._text(world, path, "dataType")
                        # LdrColor is emitted as RGBA8 even when the RenderVar declares a floating-point color.
                        # Unknown formats can still be probed; the broker checks actual published pixel metadata.
                        if source != "LdrColor" and data_type and data_type not in {"color4b", "uchar4"}:
                            reason = "Native texture export requires RGBA8 color output"
                    enabled = requested and reason is None
                    attached = world.renderer_of(slot.spec.product)
                    renderer = attached.participant if attached is not None else None
                    setter = getattr(renderer, "set_product_gpu_presentation", None)
                    if setter is None or slot.spec.product not in renderer.render_products:
                        if requested and reason is not None:
                            raise ValueError(reason)
                        return False if setter is None else None
                    # Every move re-registers the product, which drops its native export, also when the move fails
                    # and the product returns to the same renderer.
                    demand = (self._host.progress.generation, id(renderer), slot.completed_moves, enabled)
                    changed = self._native_demand.get(view) != demand
                    if changed:
                        setter(slot.spec.product, enabled)
                        self._native_demand[view] = demand
            except (ReloadingError, StatusError):
                return None
            if requested and reason is not None:
                raise ValueError(reason)
        if enabled and changed:
            self._host.request_redraw()
        return True

    def _video_reader(self, view: int) -> Callable[[], Any]:
        steps = -1

        def read() -> Any:
            nonlocal steps
            self._host.wait_for_progress(steps, 0.25)
            # Sample before reading: a concurrent step must wake the next read,
            # including edits while paused. Each session owns its own cursor.
            steps = self._host.progress.steps
            return self._read_video_frame(view)

        return read

    def _read_video_frame(self, view: int) -> Any:
        # Keep read_frame() native for presenters that can consume device storage directly.
        return video_frame(self.read_frame(view))

    def presentations(self) -> tuple[dict[str, Any], ...]:
        """Describe enabled WebRTC providers and their client selection policy.

        ``remote_only`` reserves automatic video selection for non-loopback host URLs;
        it does not change session authorization.

        Returns:
            Available video capabilities for each active slot.
        """
        return (
            tuple(
                {"index": view, "codecs": ["h264", "vp8"], "encoder": "auto", "remote_only": self._auto_presentation}
                for view in self.active_views()
            )
            if self._media is not None
            else ()
        )

    @property
    def supports_dynamic_views(self) -> bool:
        """Whether client panes can allocate independent camera and product resources."""
        return self._factory is not None

    @property
    def allocated_count(self) -> int:
        """Number of currently allocated viewports, including hidden panes."""
        return len(self._slots)

    @property
    def encodings(self) -> tuple[str, ...]:
        """Encodings the streams produce, best first."""
        return ("jpeg", "png") if self._encoder.encoding == "jpeg" else ("png",)

    def active_views(self) -> tuple[int, ...]:
        """Indices of active slots.

        Returns:
            Indices of active viewport slots.
        """
        return tuple(slot.spec.index for slot in tuple(self._slots.values()) if slot.active)

    def supports_selection_outline(self, view: int) -> bool:
        """Whether the renderer of a viewport's output supports outlines; unavailable while a world is loading.

        Args:
            view: Viewport slot index.

        Returns:
            Whether selected prims are outlined in the viewport.
        """
        product = self._slot(view).product
        try:
            with self._host.reading(wait=False) as world:
                attached = world.renderer_of(product) if product is not None else None
                return attached is not None and attached.participant.supports_selection_outline
        except ReloadingError:
            return False

    def renderer_plan(self, requested: bool) -> RendererPlan:
        """Plan the renderers of the next world from the render mode of each viewport.

        The plan opens the default mode, every preloaded mode, and each mode a viewport renders with, in offered order.

        Args:
            requested: Plan each viewport's requested mode while a switch is in progress. Without it, plan its current
                mode, or the mode it is moving to when the world already runs that mode.

        Returns:
            Renderer plan whose assignment names each viewport product not on the default mode.

        Example:

            .. code-block:: python

                plan = host.viewports.renderer_plan(True)
                print([mode.label for mode in plan.modes])
        """
        with self._renderer_lock:
            slots = tuple(self._slots.values())
            # A finished switch must not be planned again, even when no client has polled since it finished.
            for slot in slots:
                self._settle(slot)
            switching = {
                # A move in progress already runs in this world, so even the fallback keeps it. The newest request
                # comes first: the world applies moves in request order, so its settings are the ones that stay.
                slot.spec.product: slot.requested_mode
                for slot in sorted(slots, key=lambda slot: slot.request_order, reverse=True)
                if slot.requested_mode and (requested or slot.move is not None)
            }
            assignment = {slot.spec.product: switching.get(slot.spec.product, slot.renderer_mode) for slot in slots}
        # A world runs one mode of a participant with settings: the one a viewport switched to last, else the one
        # viewports render with, else the default or a preloaded one.
        chosen: list[RendererMode] = []
        for mode in (*switching.values(), *assignment.values(), self._default_mode, *self._preload_modes):
            if not any(other == mode or other.shares_participant(mode) for other in chosen):
                chosen.append(mode)

        def variant(mode: RendererMode) -> RendererMode:
            return next((other for other in chosen if other.shares_participant(mode)), mode)

        assignment = {product: variant(mode) for product, mode in assignment.items()}
        default = variant(self._default_mode)
        used = {default, *(variant(mode) for mode in self._preload_modes), *assignment.values()}
        modes = (default,) + tuple(m for m in self._renderer_modes if m in used and m != default)
        return RendererPlan(modes, {product: mode for product, mode in assignment.items() if mode != default})

    def view_streams(self) -> tuple[dict[str, Any], ...]:
        """Mapping of active slots to their streams.

        Returns:
            Active slots and their stream identifiers.
        """
        return tuple(
            {"index": slot.spec.index, "stream": str(slot.stream_id)}
            for slot in tuple(self._slots.values())
            if slot.stream_id is not None
        )

    def start(self) -> None:
        """Start the frame publishers."""
        # HTTP can allocate a pane as soon as the listener starts, before this transition.
        with self._demand_lock, self._output_lock:
            self._started = True
            for slot in self._slots.values():
                slot.publisher.on_first_frame = self._first_frame
                slot.publisher.start()

    def stop(self) -> None:
        """Stop the frame publishers, end the open streams and release the encoder."""
        self._stopping.set()
        # An allocation admitted just before stop may still be creating its publisher.
        with self._demand_lock, self._output_lock:
            slots = tuple(self._slots.values())
        if self._gpu is not None:
            self._gpu.stop()
        for slot in slots:
            slot.publisher.stop()
        if self._media is not None:
            self._media.stop()
        self._encoder.close()

    def allocate_view(self, owner: str) -> int:
        """Allocate independent navigation and presentation state for one new pane.

        Args:
            owner: Owning session identifier.

        Returns:
            Unique physical viewport index.

        Raises:
            ValueError: If this host does not support dynamic viewports, or the factory's spec reuses another
                viewport's camera or RenderProduct.
            RuntimeError: If the viewports are stopping.
            ReloadingError: If scene loading or simulation failed and the world needs recovery.
        """
        if self._factory is None:
            raise ValueError("This host does not support dynamic viewports")
        # Reserve only local state here. The HTTP request must return while the first step owns the world.
        with self._demand_lock, self._output_lock:
            if self._stopping.is_set():
                raise RuntimeError("Viewports are stopping")
            _, failure = self._host.world_load_state()
            if failure:
                raise ReloadingError(f"Scene unavailable: {failure}")
            index = self._next_index
            spec = self._factory(index)
            _check_distinct_paths(spec, [slot.spec for slot in self._slots.values()])
            self._next_index += 1
            camera = CameraRig(
                self._host,
                self._stage,
                product=spec.product,
                free_camera=spec.camera,
                world_up=self._world_up,
                distance=spec.distance / self._meters_per_unit,
                standard_view="perspective",
                bind_product=False,
                is_private_camera=self.is_private_camera,
            )
            slot = _Slot(spec, camera)
            slot.publisher = _FramePublisher(slot, self._host, self._streams, self._encoder)
            slot.publisher.on_first_frame = self._first_frame
            slot.renderer_mode = self._default_mode
            self._slots[index] = slot
            self._owners[index] = owner
            if self._started:
                slot.publisher.start()
            return index

    def prepare_view(self, index: int, *, subscribed: Callable[[], bool] | None = None) -> None:
        """Create the runtime subtree before a provider can activate its output.

        Args:
            index: Physical viewport index.
            subscribed: Check whether this pane still has a subscription while waiting for the world.

        Raises:
            NoSuchViewError: If the pane closed or expired before creation.
            RuntimeError: If the viewports are stopping or the world cannot create viewports.
            ReloadingError: If no world could open, or the world stays unavailable past the deadline.
            TimeoutError: If the runtime viewport is not created within 30 seconds after the world is ready.
        """
        # Cold shader compilation can occupy the first simulation step for several minutes.
        # Wait outside the viewport locks and start the publication timeout only after that step.
        started = time.monotonic()
        wait_for_world, _ = self._host.world_load_state()
        while True:
            if self._stopping.is_set():
                raise RuntimeError("Viewports are stopping")
            try:
                with self._demand_lock, self._output_lock:
                    # A closed pane must stop waiting even when the world is still loading.
                    spec = self._slot(index).spec
                    if subscribed is not None and not subscribed():
                        raise NoSuchViewError(f"Viewport {index} expired before creation")
                    with self._host.reading(wait=False) as world:
                        # Leave the pane pending for reset without submitting to a failed command queue.
                        waiting, failure = self._host.world_load_state()
                        if waiting or failure:
                            raise ReloadingError(failure or "the world is loading")
                        if world.create_viewport is None:
                            raise RuntimeError(
                                "This world cannot create viewports; attach editing with a viewport template"
                            )
                        # Only submitted panes belong in the next scene's snapshot.
                        # This provider can win the race with the ready listener and reuse a closed pane's paths.
                        if self._deferred_removals:
                            self._remove_deferred(world)
                        pending = world.create_viewport(spec)
                        if spec not in self._specs:
                            self._specs.append(spec)
                # Wait outside the locks so closing can cancel publication.
                pending.result(timeout=30)
                return
            except ReloadingError:
                retryable, failure = self._host.world_load_state()
                if failure and not retryable:
                    raise ReloadingError(f"Scene unavailable: {failure}") from None
                wait_for_world = wait_for_world or retryable
                if time.monotonic() - started >= (600 if wait_for_world else 30):
                    raise
                self._stopping.wait(POLL_SECONDS)

    def remove_view(self, index: int) -> None:
        """Release one pane's publisher, native output, and runtime camera subtree.

        Cleanup continues past individual failures; the failures are logged and raised together.

        Args:
            index: Physical viewport index.

        Raises:
            ExceptionGroup: If stopping the publisher, removing the runtime viewport, or closing a presenter fails.
        """
        errors = []
        with self._demand_lock, self._output_lock:
            slot = self._slots.get(index)
        if slot is None:
            return
        # Stop reading first, so the publisher cannot re-create an output for the product being retired.
        try:
            slot.publisher.stop()
        except Exception as error:
            errors.append(error)
        with self._demand_lock, self._output_lock:
            if self._slots.get(index) is not slot:
                return
            self._owners.pop(index, None)
            self._managed_demand.pop(index, None)
            self._native_demand.pop(index, None)
            self._set_active(slot, False)
            self._slots.pop(index)
            if slot.spec in self._specs:
                self._specs.remove(slot.spec)
                try:
                    with self._host.reading(wait=False) as world:
                        if world.remove_viewport is not None:
                            world.remove_viewport(slot.spec)
                except ReloadingError:
                    # The new world may already have restored this pane before its first frame.
                    self._deferred_removals.append(slot.spec)
                except Exception as error:
                    errors.append(error)
        for presenter in (self._gpu, self._media):
            if presenter is not None:
                try:
                    presenter.close_view(index)
                except Exception as error:
                    errors.append(error)
        for error in errors:
            _LOGGER.error(f"Viewport {index} cleanup failed: {error}")
        if errors:
            raise ExceptionGroup(f"Viewport {index} cleanup failed", errors)

    def states(self, indices: tuple[int, ...] | None = None) -> list[dict[str, Any]]:
        """Return every slot's ``/state`` entry.

        Args:
            indices: Optional subset of physical slots; all slots when omitted.

        Returns:
            Current state for each accessible viewport.
        """
        try:
            with self._host.reading(wait=False) as world:
                available = [path for path in self._stage.scene_cameras(world) if not self.is_private_camera(path)]
        except ReloadingError:
            available = []
        slots = tuple(self._slots.values()) if indices is None else [self._slot(index) for index in indices]
        return [self._state(slot, available) for slot in slots]

    def register_routes(self, router: Router) -> None:
        """Add the viewport routes to ``router``.

        Args:
            router: Application route registry.
        """
        if self._gpu is not None:
            self._gpu.register_routes(router)
        if self._media is not None:
            self._media.register_routes(router)
        router.add("GET", "/viewport", lambda request: self.viewport_state(request.view()))
        router.add("POST", "/viewport", self._viewport_route, access=Access.SESSION)
        router.add("POST", "/pick", self._pick_route, access=Access.SESSION)
        router.add("POST", "/selection", self._selection_route, access=Access.SESSION)
        router.add("GET", "/renderer", lambda request: self.renderer_state(request.view()))
        router.add("POST", "/renderer", self._renderer_route, access=Access.COMMAND)
        router.add("GET", "/rendervars", lambda request: self.render_vars(request.view()))
        router.add("POST", "/rendervars", self._render_var_route, access=Access.COMMAND)
        router.add(
            "GET",
            "/streams",
            lambda request: {"streams": [str(s) for s in self._streams.streams()], "stats": self._streams.stats()},
        )
        router.add("GET", "/frame", self._frame_route)
        router.add("GET", "/stream", self._stream_route)

    def viewport_state(self, view: int) -> dict[str, Any]:
        """Return a slot's render size, renderer, and camera selection.

        Args:
            view: Viewport slot index.

        Returns:
            Render dimensions, backend state, and current/free-camera identities for the slot.
        """
        slot = self._active_slot(view)
        size = slot.output["resolution"] if slot.output is not None else slot.spec.resolution
        return {
            "width": size[0],
            "height": size[1],
            "renderer": self.renderer_state(view),
            "cameras": slot.camera.cameras(),
        }

    def assign_view(self, view: int, owner: str) -> None:
        """Lease a renderer slot to a session; stale provider callbacks cannot reuse it.

        Args:
            view: Physical renderer slot.
            owner: Owning session identifier.
        """
        with self._demand_lock:
            self._owners[view] = owner

    def set_demand(self, view: int, consumer: str, visible: bool | None, *, owner: str | None = None) -> None:
        """Add, update or release an output subscription.

        Args:
            view: Viewport slot index.
            consumer: Identifier of the independent output subscription.
            visible: Whether the subscription currently displays frames, or None to release it. Pane sizes only scale
                the displayed image, so they are not part of the demand.
            owner: Optional session lease to reject late callbacks after disconnect.
        """
        with self._demand_lock:
            if owner is not None and self._owners.get(view) != owner:
                return
            slot = self._slot(view)
            consumers = self._managed_demand.setdefault(view, {})
            if visible is None:
                consumers.pop(consumer, None)
            else:
                consumers[consumer] = visible
            self._apply_demand(slot)

    def _apply_demand(self, slot: _Slot) -> None:
        view = slot.spec.index
        visible = any(self._managed_demand.get(view, {}).values())
        activated = self._set_active(slot, visible)
        if activated:
            try:
                with self._host.reading(wait=False) as world:
                    if slot.active:
                        slot.camera.restore(world)
                    self._update_owned_product(world, slot)
            except ReloadingError:
                pass

    def pick(self, view: int, body: dict[str, Any]) -> dict[str, Any]:
        """Ask which prims are under a region of a slot's frame.

        Args:
            view: Slot index.
            body: ``{x, y[, tolerance]}`` or ``{left, top, right, bottom}``, plus optional ``maximum_hits``.

        Returns:
            The hits, nearest first.

        Raises:
            ValueError: The request is malformed, or the selected camera has no supported render output.
            NoSuchViewError: ``view`` is not an open viewport.
            ViewportInactiveError: ``view`` is inactive.
            ServiceError: With status 501 if the source does not support picking or the requested picking operation.
            ReloadingError: The world is loading or was replaced while picking.
            RuntimeError: The renderer fails to pick, or the simulation stops while waiting for the answer.
            picking.PickSupersededError: A newer pick of the same product was answered.
            TimeoutError: No answer in time.
        """
        if not isinstance(body, dict):
            raise ValueError("Pick request must be an object")
        if "x" in body or "y" in body:
            if any(key in body for key in ("left", "top", "right", "bottom")):
                raise ValueError("Pick request cannot mix a point and a region")
            for name in ("x", "y"):
                value = body.get(name)
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                    or not 0 <= value <= 1
                ):
                    raise ValueError("Pick coordinates must be finite numbers within [0, 1]")
        slot = self._active_slot(view)
        product = slot.product
        if product is None:
            raise ValueError("The selected camera has no supported render output")
        with self._host.reading(wait=False) as world:
            attached = world.renderer_of(product)
            provider = attached.picker if attached is not None else None
            generation = self._host.progress.generation
        if provider is None:
            raise ServiceError(HTTPStatus.NOT_IMPLEMENTED, "unsupported_pick", "This source does not support picking")
        request = {"generation": generation, **body}
        try:
            return provider.pick(self._host, product, request)
        except NotImplementedError as error:
            raise ServiceError(HTTPStatus.NOT_IMPLEMENTED, "unsupported_pick", str(error)) from error

    def picking_capabilities(self, view: int) -> dict[str, bool]:
        """Return the picking operations of the renderer of a viewport's output, without renderer-specific checks.

        Args:
            view: Viewport slot index.

        Returns:
            Supported point and rectangle picking modes.
        """
        unavailable = dict.fromkeys(("point", "region", "multiple_hits", "exact_capture", "native_events"), False)
        product = self._slot(view).product
        try:
            with self._host.reading(wait=False) as world:
                attached = world.renderer_of(product) if product is not None else None
                provider = attached.picker if attached is not None else None
                return unavailable | dict(provider.capabilities) if provider is not None else unavailable
        except ReloadingError:
            return unavailable

    def renderer_state(self, view: int) -> dict[str, Any]:
        """Return a slot's renderer block: its render mode, a switch in progress, and the modes offered.

        Each viewport renders with its own mode. An authored camera output renders with the default renderer, with
        the settings that renderer runs with.

        Args:
            view: Viewport slot index.

        Returns:
            Renderer mode and settings for the slot.
        """
        slot = self._slot(view)
        with self._renderer_lock:
            self._settle(slot)
            current = slot.renderer_mode
            requested, error, moving = slot.requested_mode, slot.renderer_error, slot.move is not None
        capabilities = self.picking_capabilities(view)
        try:
            with self._host.reading(wait=False) as world:
                self._loaded_modes = frozenset(attached.mode for attached in world.renderers)
        except ReloadingError:
            pass  # While a world reopens, report the modes the last one ran.
        loaded = self._loaded_modes
        if slot.output is not None:
            # An authored camera output renders with the default renderer, with the settings it runs with.
            current = next((mode for mode in loaded if mode.shares_participant(self._default_mode)), self._default_mode)
        return {
            "current": current.mode,
            "renderer": current.renderer,
            "interactive": current.mode,
            "picking": capabilities.get("point", False),
            "pick_capabilities": capabilities,
            "selection_outline": self.supports_selection_outline(view) and slot.output is None,
            "requested": requested.mode if requested else None,
            "requested_renderer": requested.renderer if requested else None,
            # Preparing moves the viewport to a renderer the world already runs; loading reopens the world.
            "phase": ("preparing" if moving else "loading") if requested else "idle",
            "pending": requested is not None,
            "error": error,
            # Switching to a mode the world does not run reopens the world, which resets the simulation.
            "modes": [
                {
                    "mode": mode.mode,
                    "renderer": mode.renderer,
                    "label": mode.label,
                    # A mode that shares a running participant switches without reopening the world.
                    "loaded": any(other == mode or other.shares_participant(mode) for other in loaded),
                }
                for mode in self._renderer_modes
            ],
        }

    def _settle(self, slot: _Slot) -> None:
        """Finish a slot's switch once its move or the world reload has completed.

        Hold the renderer lock. A switch succeeds when the slot renders with the requested mode afterwards and, for a
        reload, the host reports no error.

        Args:
            slot: Viewport whose switch may have completed.
        """
        requested = slot.requested_mode
        if requested is None:
            return
        error = None
        failed_reload = False
        if slot.move is not None:
            future, world, generation, mode = slot.move
            # A world replaced since the move was submitted places the product itself; _restore records where and
            # clears the move, and the switch then settles like a reload.
            if not future.done() or generation != self._host.progress.generation:
                return
            slot.move = None
            # The world records where the product renders, also when the future failed after the move applied.
            self._adopt_rendered_mode(slot, world)
            # A move to a mode that shares a participant may have applied its settings, switching every viewport that
            # participant renders, even when the move itself then failed; the world records which settings it runs.
            # A pane that shows an authored camera output keeps its own product on the participant too.
            for other in self._slots.values():
                if other is slot or other.requested_mode is not None:
                    continue
                if other.renderer_mode is not None and other.renderer_mode.shares_participant(mode):
                    self._adopt_rendered_mode(other, world)
            failure = future.exception()
            if failure is not None:
                error = f"{type(failure).__name__}: {failure}"
        else:
            reloading, error = self._host.renderer_reload()
            if reloading:
                return
            if not slot.reload_requested:
                # Another viewport's reload replaced the world while this one moved; its error is not this one's.
                error = "the world was replaced before the switch finished"
            # Retrying the mode the viewport last showed, with no world open, can fail while the modes still match.
            failed_reload = slot.reload_requested and error is not None
        slot.requested_mode = None
        slot.reload_requested = False
        if failed_reload or slot.renderer_mode != requested:
            slot.renderer_error = error or f"{requested.label} could not be loaded"
        else:
            slot.renderer_error = None

    def _adopt_rendered_mode(self, slot: _Slot, world: World) -> None:
        """Record the offered mode the world renders a slot's product with; hold the renderer lock.

        A world opened with a mode the host does not offer is a configuration error: clients could neither select
        nor leave it. The slot keeps its previous mode, and the error is logged once per viewport and mode.

        Args:
            slot: Viewport whose product the world renders.
            world: World that renders it.
        """
        attached = world.renderer_of(slot.spec.product)
        if attached is None:
            return
        if attached.mode in self._renderer_modes:
            slot.renderer_mode = attached.mode
        elif (slot.spec.index, attached.mode) not in self._unoffered_modes:
            self._unoffered_modes.add((slot.spec.index, attached.mode))
            _LOGGER.warning(
                f"Viewport {slot.spec.index} renders with {attached.mode.label}, which the host does not offer; it "
                f"reports {slot.renderer_mode.label} until it switches. Attach renderers with the host's render modes."
            )

    def render_vars(self, view: int) -> dict[str, Any]:
        """List viewport outputs and the bound camera's authored RenderVars.

        Args:
            view: Slot index.

        Returns:
            ``{"view", "vars", "camera", "pending", "sources"}``.
        """
        with self._output_lock, self._host.reading(wait=False) as world:
            report = self._render_vars(world, view)
            slot = self._active_slot(view)
            if slot.pending_output_selection:
                output = next((entry for entry in report["vars"] if entry["selectable"]), None)
                if output is not None:
                    self._select_render_var(world, view, output["result_id"])
                    output["active"] = True
            return report

    def _render_vars(self, world: World, view: int) -> dict[str, Any]:
        """Describe the slot's outputs while its world and output state are held.

        Args:
            world: Current simulation world.
            view: Physical viewport index.

        Returns:
            Available render outputs for the selected camera.
        """
        slot = self._active_slot(view)
        camera = slot.camera.bound_camera
        entries = self._camera_render_vars(world, slot, camera) if camera else self._viewport_render_vars(world, slot)
        return {
            "view": view,
            "vars": entries,
            "camera": camera or slot.spec.camera,
            "pending": False,
            "sources": {"presentation": not camera, "stage": True},
        }

    def _viewport_render_vars(self, world: World, slot: _Slot) -> list[dict[str, Any]]:
        """Describe the viewer-owned product while the slot uses its free camera.

        Args:
            world: Current simulation world.
            slot: Viewport owning the free camera.

        Returns:
            Outputs available from the viewport product.
        """
        entries = []
        for path in self._ordered_vars(world, slot.spec.product):
            name = path.rsplit("/", 1)[-1]
            data_type = self._text(world, path, "dataType")
            selectable = data_type in _DISPLAYABLE_TYPES
            default = name == slot.spec.render_var
            entries.append(
                {
                    "source": "presentation" if default else "stage",
                    "name": name,
                    "output": self._text(world, path, "sourceName") or name,
                    "product": slot.spec.product,
                    "result_id": None if default else path,
                    "camera": slot.spec.camera,
                    "resolution": list(slot.spec.resolution),
                    "active": slot.output is None and name == slot.render_var,
                    "selectable": selectable,
                    "unsupported_reason": None if selectable else f"{data_type} is not a displayable color",
                }
            )
        return entries

    def _camera_render_vars(self, world: World, slot: _Slot, camera: str) -> list[dict[str, Any]]:
        """Read AOVs only for products bound to the active camera, using the startup product inventory.

        Args:
            world: Current simulation world.
            slot: Viewport inspecting the camera.
            camera: Selected scene camera path.

        Returns:
            Authored outputs associated with the camera.
        """  # noqa: DOC501
        entries = []
        for product in world.scene_render_products:
            if self._text(world, product, "camera") != camera:
                continue
            resolution = []
            resolution_error = None
            try:
                values = np.asarray(self._stage.read_one(world, product, "resolution"))
                if values.shape != (2,) or values.dtype.kind not in "iu" or np.any(values <= 0):
                    raise ValueError("expected two positive integers")
                resolution = [int(value) for value in values]
            except (StatusError, RuntimeError, ValueError, TypeError, IndexError, KeyError) as error:
                resolution_error = f"Invalid render product resolution: {error}"
            for path in self._ordered_vars(world, product):
                entry = self._describe_camera_render_var(world, product, path)
                if resolution_error is not None:
                    entry.update(selectable=False, unsupported_reason=resolution_error)
                entries.append(
                    entry
                    | {
                        "camera": camera,
                        "resolution": resolution,
                        "active": slot.output is not None and slot.output["result_id"] == entry["result_id"],
                    }
                )
        return entries

    def _describe_camera_render_var(self, world: World, product: str, path: str) -> dict[str, Any]:
        """Build one dropdown entry, separating renderer availability from preview support.

        Args:
            world: Current simulation world.
            product: Render product path.
            path: Render variable path.

        Returns:
            Output descriptor for the client.
        """
        source_name = self._text(world, path, "sourceName")
        source_type = self._text(world, path, "sourceType") or "raw"
        data_type = self._text(world, path, "dataType")
        preview = {}
        reason = None
        try:
            # Listing must not retain a decoded frame for every enumerated RenderVar.
            with world.renderer_output_probe(path, product) as output:
                preview = output.describe_preview(source_name, source_type) if output is not None else {}
                if not source_name:
                    reason = "RenderVar has no sourceName"
                elif preview:
                    data_type = preview["data_type"]
                elif not data_type and source_name not in {"LdrColor", "HdrColor"}:
                    reason = "RenderVar has no color dataType; numeric previews are not supported"
                elif data_type not in _DISPLAYABLE_TYPES:
                    reason = f"{data_type} is not a displayable color"
                if reason is None and output is not None and output.read_frame() is None:
                    reason = "The renderer has not produced this output"
        except (StatusError, RuntimeError, ValueError, IndexError) as error:
            # A failed output keeps its own reason rather than a later classification.
            reason = reason or str(error)
        return {
            "source": "stage",
            "name": source_name or path.rsplit("/", 1)[-1],
            "output": path,
            "product": product,
            "result_id": json.dumps([product, path], separators=(",", ":")),
            "selectable": reason is None,
            "unsupported_reason": reason,
            "preview_description": preview.get("description", "Color at the authored product resolution"),
            "source_name": source_name,
            "source_type": source_type,
            "data_type": data_type or "color4f",
        }

    def select_render_var(self, view: int, result_id: Any) -> dict[str, Any]:
        """Subscribe to a viewport or bound-camera output without authoring render settings.

        Args:
            view: Slot index.
            result_id: Output identifier from :meth:`render_vars`, or None to clear the selected camera output.

        Returns:
            ``{"accepted", "reason"}``.

        Raises:
            ValueError: The RenderVar is not a displayable output for this camera.
        """
        with self._output_lock, self._host.reading(wait=False) as world:
            return self._select_render_var(world, view, result_id)

    def _select_render_var(self, world: World, view: int, result_id: Any) -> dict[str, Any]:
        """Validate and select an output while its world and output state are held.

        Args:
            world: Current simulation world.
            view: Physical viewport index.
            result_id: Client-selected output identifier.

        Returns:
            Output selection result.

        Raises:
            NoSuchViewError: ``view`` is not an open viewport.
            ViewportInactiveError: ``view`` is inactive.
            ValueError: ``result_id`` is not a string or None, or does not name a displayable output for this
                camera.
        """
        slot = self._active_slot(view)
        if result_id is not None and not isinstance(result_id, str):
            raise ValueError("result_id must be a string, or null for the viewport color")
        name = slot.spec.render_var
        product = None if slot.camera.bound_camera else slot.spec.product
        output = None
        if result_id is not None:
            entry = next(
                (item for item in self._render_vars(world, view)["vars"] if item["result_id"] == result_id), None
            )
            if entry is None or not entry["selectable"]:
                raise ValueError(f"{result_id} is not a displayable RenderVar for this camera")
            name = entry["name"]
            product = entry["product"]
            if entry["product"] != slot.spec.product:
                output = entry | {"active": True}
                path = entry["output"]
                name = path.rsplit("/", 1)[-1] if path.rsplit("/", 1)[0] == product else path
        if slot.product == product and slot.render_var == name:
            slot.pending_output_selection = False
            return self.renderer_state(view) | {"accepted": False, "reason": "already-current"}
        self._replace_output(slot, product, name, output)
        self._update_owned_product(world, slot)
        self._host.request_redraw()
        return self.renderer_state(view) | {"accepted": True}

    def _replace_output(self, slot: _Slot, product: str | None, name: str, output: dict[str, Any] | None) -> None:
        """Move a pane's subscription, retaining streams still watched by another pane.

        Args:
            slot: Viewport whose output changes.
            product: Selected product path, if available.
            name: Render variable name.
            output: Selected output metadata, if available.
        """
        with slot.lock:
            previous = slot.stream_id
            slot.product = product
            slot.render_var = name
            slot.output = output
            slot.pending_output_selection = False
            if slot.stream_id is not None:
                self._streams.register(slot.stream_id)
        self._release_unused_stream(previous)
        if self._gpu is not None:
            self._gpu.invalidate_demand(slot.spec.index)

    def _release_unused_stream(self, previous: StreamId | None) -> None:
        if previous is not None and not any(s.stream_id == previous for s in tuple(self._slots.values())):
            self._streams.unregister(previous)

    def _slot_of(self, stream: StreamId) -> _Slot:
        slot = next((slot for slot in tuple(self._slots.values()) if slot.stream_id == stream), None)
        if slot is None:
            raise KeyError(f"stream {stream} is not registered")
        return slot

    def is_private_camera(self, path: str) -> bool:
        """Identify camera paths reserved by viewport slots or application roots."""
        return any(path == slot.spec.camera for slot in tuple(self._slots.values())) or any(
            path == root or path.startswith(root + "/") for root in self._private_camera_roots
        )

    def _first_frame(self) -> None:
        if self.on_first_frame is not None:
            callback, self.on_first_frame = self.on_first_frame, None
            callback()

    def _slot(self, view: int) -> _Slot:
        if view not in self._slots:
            raise NoSuchViewError(f"no view {view}; this host has {len(self._slots)} open viewports")
        return self._slots[view]

    def _active_slot(self, view: int) -> _Slot:
        slot = self._slot(view)
        if not slot.active:
            raise ViewportInactiveError(f"view {view} is inactive")
        return slot

    def _set_active(self, slot: _Slot, active: bool) -> bool:
        with self._output_lock:
            with slot.lock:
                if slot.active == active:
                    return False
                previous = slot.stream_id
                slot.active = active
                if slot.stream_id is not None:
                    self._streams.register(slot.stream_id)
            self._release_unused_stream(previous)
        return True

    def _remove_deferred(self, world: World) -> None:
        with self._output_lock:
            removals, self._deferred_removals = self._deferred_removals, []
            if world.remove_viewport is not None:
                for spec in removals:
                    try:
                        world.remove_viewport(spec)
                    except Exception as error:  # noqa: BLE001 - keep retiring the other panes.
                        _LOGGER.error(f"Viewport {spec.index} cleanup failed: {error}")

    def _restore(self, world: World) -> None:
        # World listeners run after the rebuild releases the world gate, so serialize with HTTP selectors.
        if self._gpu is not None:
            self._gpu.invalidate_demand()
        with self._output_lock:
            # A replacement's snapshot supersedes any removals queued for the previous world.
            self._deferred_removals = [spec for spec in world.viewport_specs if spec.index not in self._slots]
            self._remove_deferred(world)
            self._world_up, self._meters_per_unit = world.up, world.meters_per_unit
            new_scene = world.scene != self._scene
            self._scene = world.scene
            if new_scene:
                self.selection.replace([])
            self._apply_selection(world)
            with self._renderer_lock:
                for slot in tuple(self._slots.values()):
                    # The new world placed each product; a move submitted to the old world no longer applies.
                    self._adopt_rendered_mode(slot, world)
                    slot.move = None
            for slot in tuple(self._slots.values()):
                if new_scene:
                    self._replace_output(slot, slot.spec.product, slot.spec.render_var, None)
                    # Another scene may have another up axis and unit: start from the initial view.
                    slot.camera.reset(
                        world_up=world.up,
                        distance=slot.spec.distance / world.meters_per_unit,
                        standard_view=slot.spec.standard_view,
                    )
                self._update_owned_product(world, slot)
            # Restore every active camera in one batch, so each viewport's first frame shows its own camera.
            CameraRig.restore_all(world, [slot.camera for slot in self._slots.values() if slot.active])

    def _update_owned_product(self, world: World, slot: _Slot) -> None:
        """Suspend only our preview product; external sensors retain their own acquisition policy."""
        demand = world.set_render_product_enabled
        if demand is not None:
            demand(slot.spec.product, slot.active and slot.product == slot.spec.product)

    def _state(self, slot: _Slot, available: list[str]) -> dict[str, Any]:
        publisher = slot.publisher
        stream = slot.stream_id
        with slot.lock:
            output = dict(slot.output) if slot.output is not None else None
        width, height = output["resolution"] if output else slot.spec.resolution
        return {
            "index": slot.spec.index,
            "active": slot.active,
            "phase": "active" if slot.active else "inactive",
            "attached": slot.active,
            "alive": publisher.alive,
            "died": publisher.completed > 0 and not publisher.alive,
            "completed": publisher.completed,
            "failed": publisher.failed,
            "idle_skipped": publisher.idle_skipped,
            "presented_frame": publisher.presented[0],
            "presented_sim_time_ns": publisher.presented[1],
            "subscribers": self._streams.subscriber_count(stream) if stream else 0,
            "stream_id": str(stream) if stream else None,
            "render_product_path": slot.product,
            "fallback_encoding": self._encoder.encoding,
            "jpeg_error": self._encoder.jpeg_error,
            "renderer": self.renderer_state(slot.spec.index),
            "output": output,
            "viewport": {"width": width, "height": height},
            "last_error": publisher.last_error,
            "cameras": slot.camera.cameras() | {"available": list(available)},
        }

    def _ordered_vars(self, world: World, product: str) -> list[str]:
        try:
            values = self._stage.read_one(world, product, "orderedVars")
        except Exception:  # noqa: BLE001 - a product without vars
            return []
        return [str(item) for item in (values if isinstance(values, list) else [values])]

    def _text(self, world: World, path: str, name: str) -> str:
        try:
            value = self._stage.read_one(world, path, name)
        except Exception:  # noqa: BLE001 - unauthored
            return ""
        return str(value[0] if isinstance(value, list) and value else value)

    # -- routes ---------------------------------------------------------------------------------------------------

    def _viewport_route(self, request: Request) -> dict[str, Any]:
        slot = self._active_slot(request.view())

        try:
            with self._output_lock:
                previous = slot.camera.bound_camera
                body = request.json()
                if set(body) != {"camera"} or (body["camera"] is not None and not isinstance(body["camera"], str)):
                    raise ValueError("Viewport updates require a camera path or null")
                slot.camera.apply({"bind": body["camera"]})
                if previous != slot.camera.bound_camera:
                    entries = self.render_vars(request.view())["vars"]
                    output = next((entry for entry in entries if entry["selectable"]), None)
                    self.select_render_var(request.view(), output["result_id"] if output else None)
                    slot.pending_output_selection = slot.camera.bound_camera is not None and output is None
                return self.viewport_state(request.view())
        except (TypeError, ValueError, KeyError) as error:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "bad_viewport_config", f"{type(error).__name__}: {error}"
            ) from error

    def _pick_route(self, request: Request) -> dict[str, Any]:
        body = request.json()
        try:
            return self.pick(request.view(), body)
        except picking.PickSupersededError as error:
            raise ServiceError(HTTPStatus.CONFLICT, "pick_superseded", str(error)) from error
        except TimeoutError as error:
            raise ServiceError(HTTPStatus.GATEWAY_TIMEOUT, "pick_timeout", str(error)) from error
        except (KeyError, TypeError, ValueError) as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_pick_region", f"{type(error).__name__}: {error}") from error

    def _selection_route(self, request: Request) -> dict[str, Any]:
        with self._output_lock, self._host.reading(wait=False) as world:
            try:
                paths = self.selection.replace(request.json().get("paths"))
            except ValueError as error:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_selection", str(error)) from error
            supported = self._apply_selection(world)
            return {"paths": paths, "views": len(self.active_views()) if supported else 0, "supported": supported}

    def _apply_selection(self, world: World) -> bool:
        """Queue the shared selection through the backend capability and wake paused presentation.

        Args:
            world: Current simulation world.

        Returns:
            Whether selection outlines are supported.
        """
        capture = world.gizmo_capture
        if capture is not None:
            capture.select(self.selection.paths)
            self._host.request_redraw()
        if not world.set_selection_outline(self.selection.paths):
            return False
        self._host.request_redraw()
        return True

    def _renderer_route(self, request: Request) -> tuple[dict[str, Any], HTTPStatus]:
        body = request.json()
        if "mode" not in body:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "no_renderer_mode", "renderer switch requires 'mode'")
        view = request.view()
        slot = self._slot(view)
        renderer = body.get("renderer")
        matches = [
            mode
            for mode in self._renderer_modes
            if mode.mode == body["mode"] and (renderer is None or mode.renderer == renderer)
        ]
        if not matches:
            offered = f" by {renderer!r}" if renderer is not None else ""
            raise ServiceError(
                HTTPStatus.BAD_REQUEST, "bad_renderer_mode", f"renderer mode {body['mode']!r} is not supported{offered}"
            )
        if len(matches) > 1:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST,
                "ambiguous_renderer_mode",
                f"renderer mode {body['mode']!r} is offered by several renderers; name one with 'renderer'",
            )
        mode = matches[0]
        result = self._switch_renderer(slot, mode)
        if not result["accepted"] and result["reason"] != "already-current":
            raise ServiceError(HTTPStatus.CONFLICT, "renderer_switch_refused", result["reason"])
        return self.renderer_state(view) | result, HTTPStatus.ACCEPTED if result["accepted"] else HTTPStatus.OK

    def _switch_renderer(self, slot: _Slot, mode: RendererMode) -> dict[str, Any]:
        """Move a viewport to a renderer the world runs, or reopen the world with that renderer.

        Args:
            slot: Viewport to switch.
            mode: Offered render mode.

        Returns:
            ``{"accepted"}`` and a ``reason`` when refused.

        Raises:
            ServiceError: With status 400 when the host cannot reload renderers.
        """
        with self._renderer_lock:
            self._settle(slot)
            if slot.output is not None:
                return {"accepted": False, "reason": "an authored camera output renders with the default renderer"}
            if slot.requested_mode is not None:
                return {"accepted": False, "reason": "this viewport is already switching renderers"}
            try:
                with self._host.reading(wait=False) as world:
                    if mode == slot.renderer_mode:
                        return {"accepted": False, "reason": "already-current"}
                    runs = any(
                        attached.mode == mode or attached.mode.shares_participant(mode) for attached in world.renderers
                    )
                    if world.move_viewport is not None and runs:
                        future = world.move_viewport(slot.spec, mode)
                        slot.move = _Move(future, world, self._host.progress.generation, mode)
                        slot.requested_mode, slot.renderer_error = mode, None
                        slot.request_order = next(self._request_orders)
                        future.add_done_callback(lambda _: self._moved(slot))
                        return {"accepted": True}
            except ReloadingError:
                # No world is open, or one is being replaced. The host admits a reload only after a finished failure,
                # which then retries any mode, including the one the pane last rendered with.
                pass
            # The planner reads the requested mode, so record it before the reload is admitted.
            slot.requested_mode, slot.renderer_error, slot.reload_requested = mode, None, True
            slot.request_order = next(self._request_orders)
            try:
                result = self._host.reload_renderers()
            except ValueError as error:
                slot.requested_mode, slot.reload_requested = None, False
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_renderer_mode", str(error)) from error
            if not result["accepted"]:
                slot.requested_mode, slot.reload_requested = None, False
            return result

    def _moved(self, slot: _Slot) -> None:
        """Reapply native presentation and redraw once a viewport's product has moved to another renderer.

        Args:
            slot: Viewport that moved.
        """
        # This runs where the move's future completes, which may be the loop thread closing the world while an HTTP
        # thread holds the demand lock and waits for that world, so it takes no demand lock. The native demand key
        # counts moves, so the next refresh enables export again wherever the product now renders.
        with self._renderer_lock:
            slot.completed_moves += 1
            self._settle(slot)
        if self._gpu is not None:
            self._gpu.invalidate_demand(slot.spec.index)
        self._host.request_redraw()

    def _render_var_route(self, request: Request) -> tuple[dict[str, Any], HTTPStatus]:
        body = request.json()
        if "result_id" not in body:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "no_result_id", "output selection requires 'result_id'")
        try:
            result = self.select_render_var(request.view(), body["result_id"])
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_render_output", str(error)) from error
        return result, HTTPStatus.ACCEPTED if result["accepted"] else HTTPStatus.OK

    def _stream(self, request: Request) -> StreamId:
        raw = request.param("id")
        if not raw:
            raise ServiceError(
                HTTPStatus.BAD_REQUEST,
                "no_stream",
                "this route requires ?id=<product>:<var>",
                streams=[str(s) for s in self._streams.streams()],
            )
        try:
            stream = StreamId.parse(raw)
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "malformed_stream_id", str(error)) from error
        if stream not in self._streams.streams():
            raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_stream", f"stream {stream} is not registered")
        return stream

    def _frame_route(self, request: Request) -> Any:
        stream = self._stream(request)
        newer_than = request.param("newer_than")
        try:
            timeout = min(float(request.param("timeout_s") or 0.0), MAX_POLL_SECONDS)
            cursor = int(newer_than) if newer_than else None
            if not math.isfinite(timeout) or timeout < 0:
                raise ValueError("timeout_s must be a non-negative number")
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_query", str(error)) from error
        try:
            self._streams.note_demand(stream)
            if cursor is None and not timeout:
                # Nobody was watching, so the newest frame may not be encoded yet: wait briefly for it.
                latest = self._streams.latest(stream)
                if latest is None or not self._slot_of(stream).publisher.current:
                    cursor = latest.frame_id if latest is not None else None
                    timeout = FRAME_WAIT_SECONDS
                frame = self._streams.latest(stream, newer_than=cursor, timeout_s=timeout) or latest
            else:
                frame = self._streams.latest(stream, newer_than=cursor, timeout_s=timeout)
        except KeyError as error:
            raise ServiceError(HTTPStatus.NOT_FOUND, "unknown_stream", f"stream {stream} is not registered") from error
        if frame is None:
            return RawResponse(b"", "application/octet-stream", HTTPStatus.NO_CONTENT)
        headers = {
            f"X-Frame-{key.replace('_', '-')}": str(value)
            for key, value in frame.identity().items()
            if key != "capture"
        }
        headers["X-Frame-Metadata"] = json.dumps(frame.identity(), separators=(",", ":"))
        return RawResponse(frame.payload, f"image/{frame.encoding}", headers=headers | {"Cache-Control": "no-store"})

    def _stream_route(self, request: Request) -> StreamResponse:
        stream = self._stream(request)
        policy = request.param("policy", "newest-wins")
        if policy != "newest-wins":
            raise ServiceError(
                HTTPStatus.BAD_REQUEST,
                "bad_policy",
                f"unknown subscription policy {policy!r}",
                policies=["newest-wins"],
            )
        raw_rate = request.param("max_rate_hz")
        try:
            rate = float(raw_rate) if raw_rate else None
        except ValueError as error:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_max_rate_hz", "max_rate_hz must be a number") from error
        if rate is not None and not 0 < rate <= MAX_RATE_HZ:
            raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_max_rate_hz", f"max_rate_hz must be in (0, {MAX_RATE_HZ}]")
        interval = 1.0 / rate if rate else 0.0

        def write(request: Request) -> None:
            headers = {
                "Content-Type": "application/x-isaacsim-frames",
                "Cache-Control": "no-store",
                "X-Subscription-policy": policy,
            }
            if rate is not None:
                headers["X-Subscription-max-rate-hz"] = str(rate)
            self._streams.subscribe(stream, rate)
            try:
                request.send_headers(HTTPStatus.OK, headers)
                last: int | None = None
                next_frame = time.monotonic()
                while not self._stopping.is_set():
                    if hasattr(request, "check_stream"):
                        request.check_stream()
                    if self._stopping.wait(max(0, next_frame - time.monotonic())):
                        return
                    try:
                        frame = self._streams.latest(stream, newer_than=last, timeout_s=5.0)
                    except KeyError:
                        # The slot was deactivated; end the stream so the client rebinds.
                        return
                    if frame is None:
                        continue
                    if hasattr(request, "check_stream"):
                        request.check_stream()
                    last = frame.frame_id
                    metadata = json.dumps(frame.identity(), separators=(",", ":"), allow_nan=False).encode("utf-8")
                    request.wfile.write(struct.pack("!II", len(metadata), len(frame.payload)))
                    request.wfile.write(metadata)
                    request.wfile.write(frame.payload)
                    request.wfile.flush()
                    next_frame = max(next_frame + interval, time.monotonic())
            except ConnectionError:
                return
            finally:
                self._streams.unsubscribe(stream, rate)

        return StreamResponse(write)
