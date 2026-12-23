# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Route input, cache browser images, and deliver published GPU frames on consumer requests."""

from __future__ import annotations

import queue
import threading
import time
from collections.abc import Callable, Collection, Mapping
from concurrent.futures import CancelledError, Future, TimeoutError
from contextlib import ExitStack
from http import HTTPStatus
from typing import Any, NamedTuple

from isaacsim.application.host.impl.transport import Access, RawResponse, ServiceError
from isaacsim.common.exceptions import StatusError
from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc
from isaacsim.viewports.manager import to_rgba8
from isaacsim.viewports.presentation import FrameEncoder

_LOGGER = Logger(__name__)

# A retained read may race publication or output replacement briefly; longer failures stop that subscription.
# The viewer documentation describes these intervals as "a few seconds".
_READ_RETRY_SECONDS = 2.0
# A stopped subscription is retried with one read at this interval, so repaired output resumes without a client action.
_STOPPED_RETRY_SECONDS = 5.0


class _Navigation(NamedTuple):
    read_state: Callable[[], dict]
    navigate: Callable[[dict], dict]
    navigable: bool
    clickable: bool


class _Outputs(NamedTuple):
    describe: Callable[[], list[dict]]
    select: Callable[[str], None]
    preview: Callable[[Any], Any]


class ManagedFrames:
    """Producer-thread controls and independent, bounded latest-frame delivery.

    Args:
        host: Owner of sessions, routes and viewport subscriptions.
        sources: Identifiers of the viewport sources supplying frames and navigation.
        render_sources: Sources whose frames the producer renders, such as context viewports; only these are tracked by
            ``needs_render``, ``request_render`` and ``observe_publications``. Defaults to every source. Leave out
            sources whose frames come from elsewhere, such as an application callback, which no render produces.
        on_submit: Nonblocking callback to wake the producer after input is queued.
        video: Whether to also offer native panes as WebRTC video when the video runtime loads.
        image_codec: HTTP image codec accepted by ``FrameEncoder``.

    Raises:
        ValueError: If ``image_codec`` is not ``auto``, ``jpeg`` or ``png``, or ``render_sources`` names a source
            that ``sources`` does not.
    """

    def __init__(
        self,
        host: Any,
        *,
        sources: Collection[str],
        render_sources: Collection[str] | None = None,
        on_submit: Callable[[], None] | None = None,
        video: bool = False,
        image_codec: str = "auto",
    ) -> None:
        if image_codec not in ("auto", "jpeg", "png"):
            raise ValueError(f"Unsupported image codec: {image_codec}")
        self.host = host
        self._sources = frozenset(sources)
        self._render_sources = self._sources if render_sources is None else frozenset(render_sources)
        if not self._render_sources <= self._sources:
            raise ValueError("Render sources must be among the sources")
        self._on_submit = on_submit
        self._lock = threading.RLock()
        self._work: queue.Queue = queue.Queue(maxsize=128)
        self._frames: dict[tuple[str, str], tuple[Any, RawResponse]] = {}
        self._offered: dict[tuple[str, str], str] = {}
        self._requested: set[tuple[str, str]] = set()
        self._encoded: dict[str, tuple[Any, RawResponse]] = {}
        self._visible_panes: set[tuple[str, str]] = set()
        # Sources whose next render a client needs, until each publishes a new frame.
        self._pending_renders = set(self._render_sources)
        self._render_credits = 0
        self._publications: dict[str, tuple[int, int]] = {}
        self._navigation: dict[str, _Navigation] = {}
        self._image_codec = image_codec
        # Written under the lock; read without it, as a single dict lookup, by threads that then call the entry.
        self._outputs: dict[str, _Outputs] = {}
        # Bumped when a source switches output, so a frame read before the switch is never cached after it.
        self._output_epochs: dict[str, int] = {}
        # Sources whose output is switching; a frame read meanwhile may belong to either output.
        self._switching: set[str] = set()
        # Source of each cached pane frame, so a switch drops the frames of that source's panes.
        self._frame_sources: dict[tuple[str, str], str] = {}
        self._encoder = None
        self._update_lock = threading.Lock()
        self._wake = threading.Event()
        self._worker: threading.Thread | None = None
        self._failure: Exception | None = None
        # Worker-owned start of each pane's consecutive read failures; never accessed by other threads while running.
        self._read_errors: dict[tuple[str, str], float] = {}
        # Stopped panes mapped to their source and stop time; shared with HTTP and producer threads under _lock.
        self._failed_reads: dict[tuple[str, str], tuple[str, float]] = {}
        self._closed = False
        self._cleanup_complete = False
        self.presented = threading.Event()
        add = host.router.add
        add("GET", "/managed-frame", self._frame, access=Access.SESSION)
        add("POST", "/managed-frame/presented", self._presented, access=Access.SESSION)
        add("GET", "/managed-camera", self._camera_state, access=Access.SESSION)
        add("POST", "/managed-camera", self._camera, access=Access.AUTHOR)
        add("POST", "/managed-output", self._output, access=Access.AUTHOR)
        from isaacsim.application.host.impl.managed_gpu import ManagedGpu

        self._gpu = ManagedGpu(self, self._sources, video=video)
        host.add_session_cleanup(lambda owner: self._wake.set())

    def start(self) -> None:
        """Start delivery of completed images independently of producer controls.

        Raises:
            RuntimeError: Frame delivery has already closed.
        """
        with self._lock:
            if self._closed:
                raise RuntimeError("Cannot start closed frame delivery")
            if self._worker is None:
                self._worker = threading.Thread(target=self._run, name="viewer-frames", daemon=True)
                self._worker.start()

    def check_error(self) -> None:
        """Raise a fatal presentation failure on the producer thread.

        Raises:
            RuntimeError: Encoding or another nonrecoverable delivery operation failed.
        """
        with self._lock:
            failure = self._failure
        if failure is not None:
            raise RuntimeError(f"Viewer frame delivery failed: {failure}") from failure

    @property
    def render_sources(self) -> frozenset[str]:
        """Sources whose frames the producer renders; ``render_sources`` when given, otherwise every source."""
        return self._render_sources

    @property
    def needs_render(self) -> bool:
        """Whether a source has not yet published the render that navigation or a new pane requested."""
        with self._lock:
            return bool(self._pending_renders)

    def request_render(self, source: str) -> None:
        """Mark that clients need a new frame from ``source``.

        Args:
            source: Identifier of one of the render sources.

        Raises:
            ValueError: ``source`` is not one of this delivery's render sources.
        """
        if source not in self._render_sources:
            raise ValueError(f"Unknown viewport source: {source}")
        with self._lock:
            self._pending_renders.add(source)

    def observe_publications(self, publications: Mapping[str, tuple[int, int]]) -> None:
        """Account for completed renders before applying the next controls.

        Args:
            publications: Generation and capture id of each render source, or ``(0, 0)`` before its first frame;
                other sources are ignored.
        """
        with self._lock:
            published = False
            for source, publication in publications.items():
                if source in self._render_sources and publication[1] and publication != self._publications.get(source):
                    self._publications[source] = publication
                    self._pending_renders.discard(source)
                    published = True
            # One consumer credit per control pass, however many sources rendered in it.
            if published:
                self._render_credits = max(0, self._render_credits - 1)

    def _run(self) -> None:
        """Poll pending image requests and sleep while consumers have no work."""
        try:
            while not self._closed:
                # Clear before taking the snapshot so concurrent requests cannot lose their wakeup.
                self._wake.clear()
                pending = self._deliver(self._panes())
                if not self._closed:
                    self._wake.wait(1 / 60 if pending else self._next_retry_delay())
        except Exception as error:  # noqa: BLE001 - surface worker failures on the owning loop.
            with self._lock:
                self._failure = error

    @property
    def has_pending_input(self) -> bool:
        """Whether control must run to apply queued input."""
        return not self._work.empty()

    def register_navigation(
        self,
        source: str,
        read_state: Callable[[], dict],
        navigate: Callable[[dict], dict],
        *,
        navigable: bool,
        clickable: bool,
    ) -> None:
        """Route client input to navigation owned by a viewport.

        Args:
            source: Identifier of one of the render sources, since a gesture asks the producer for a render.
            read_state: Thread-safe callback returning the current navigation state.
            navigate: Control-thread callback applying relative gestures and returning the new state. A render is
                requested only when that state differs from ``read_state()``.
            navigable: Whether clients may send camera gestures; gesture requests are refused otherwise.
            clickable: Whether clients may send left-click points; click requests are refused otherwise.

        Raises:
            ValueError: ``source`` is not one of the render sources.
        """
        if source not in self._render_sources:
            raise ValueError(f"Navigation needs a render source: {source}")
        with self._lock:
            self._navigation[source] = _Navigation(read_state, navigate, navigable, clickable)

    def register_outputs(
        self,
        source: str,
        describe: Callable[[], list[dict]],
        select: Callable[[str], None],
        preview: Callable[[Any], Any],
    ) -> None:
        """Let clients choose which output of a source a pane shows.

        Args:
            source: Registered source identifier.
            describe: Thread-safe callback listing the outputs, each with a ``path`` and whether it is ``active``,
                ``selectable`` or needs a ``preview``, and the ``reason`` an unselectable one cannot be displayed; it
                must not read the simulation.
            select: Control-thread callback that switches the source to the output path; raises ValueError for one
                that clients cannot display.
            preview: Delivery-thread callback converting a frame of the active output to displayable pixels; raises
                ValueError for a frame that does not match it.
        """
        with self._lock:
            self._outputs[source] = _Outputs(describe, select, preview)

    def describe(self, session: Any, pane: dict) -> dict:
        """Adapt CPU images to the browser transport descriptor.

        Args:
            session: Requesting client.
            pane: Manager pane state.

        Returns:
            Pane state with authorized presentation metadata.
        """
        descriptor = pane.get("presentation") or {}
        navigation = self._navigation.get(pane["source"])
        outputs = self._outputs.get(pane["source"])
        entries = outputs.describe() if outputs is not None else []
        # Native images carry raw data, so an output that needs a preview, such as depth, is delivered as images.
        raw = any(entry["active"] and entry.get("preview") for entry in entries)
        # Only sessions that may switch outputs get the menu, like navigation.
        offered = entries if len(entries) > 1 and session.role.may_author else []
        if descriptor.get("type") == "image" and not descriptor.get("url"):
            gpu_view = (
                self._gpu.describe(session.session_id, pane["id"])
                if pane["source"] in self._gpu.sources and not raw
                else None
            )
            return {
                **pane,
                "presentation": {
                    "type": "managed-image",
                    "id": pane["id"],
                    "navigation": bool(navigation and navigation.navigable and session.role.may_author),
                    **({"picking": True} if navigation and navigation.clickable and session.role.may_author else {}),
                    **({"gpu_view": gpu_view} if gpu_view is not None else {}),
                    **({"video_view": gpu_view} if gpu_view is not None and self._gpu.video is not None else {}),
                    **({"outputs": offered} if offered else {}),
                },
            }
        return pane

    def _pane(self, request: Any) -> dict:
        identifier = request.param("id") if request.method == "GET" else request.json().get("id")
        for pane in self.host.viewport_manager.states(owner=request.session.session_id):
            if pane["id"] == identifier:
                return pane
        raise ServiceError(HTTPStatus.NOT_FOUND, "viewport_owner", "No accessible viewport with that id")

    def _frame(self, request: Any) -> RawResponse:
        pane = self._pane(request)
        with self._lock:
            if self._failure is not None:
                raise ServiceError(HTTPStatus.INTERNAL_SERVER_ERROR, "presentation_failed", "Frame delivery failed")
            key = (request.session.session_id, pane["id"])
            if self._stopped(key, pane["source"]):
                raise ServiceError(
                    HTTPStatus.SERVICE_UNAVAILABLE, "frame_read_failed", "Frame reads for this viewport failed"
                )
            entry = self._frames.get(key)
            if entry is None:
                # Native presentation may have disconnected while producer controls are idle.
                self._wake.set()
                raise ServiceError(HTTPStatus.CONFLICT, "no_frame", "The producer has not published a frame")
            token = self.offer(key, entry[0], source=pane["source"])
            if request.param("after") == token:
                return RawResponse(b"", entry[1].content_type, headers=entry[1].headers, status=HTTPStatus.NO_CONTENT)
            return entry[1]

    @staticmethod
    def capture_identity(frame: Any) -> tuple[int, int, int, int]:
        """Return the identity shared by CPU and native acknowledgements.

        Args:
            frame: Captured producer frame.

        Returns:
            Generation, capture, frame and simulation-time identity.
        """
        return frame.generation, frame.capture_id, frame.frame_id, frame.time_ns

    @staticmethod
    def capture_token(identity: tuple[int, int, int, int]) -> str:
        """Serialize a capture identity as an opaque client token.

        Args:
            identity: Identity returned by capture_identity.

        Returns:
            Transport acknowledgement token.
        """
        return ":".join(map(str, identity))

    def offer(
        self, key: tuple[str, str], identity: tuple[int, int, int, int], *, source: str, native: bool = False
    ) -> str:
        """Offer a new capture once, acknowledging a bounded frame request.

        Args:
            key: Session and pane identifiers.
            identity: Capture identity shared by both transports.
            source: Source of the pane; only an offer of a render source asks the producer for another render.
            native: Whether the native broker delivers this pane, so the image worker need not wake.

        Returns:
            Opaque acknowledgement token, or an empty string after input has stopped.
        """
        token = self.capture_token(identity)
        with self._lock:
            if self._closed:
                return ""
            if self._offered.get(key) != token:
                self._offered[key] = token
                self._requested.add(key)
                if source in self._render_sources:
                    self._render_credits = 2
                # Native panes keep the request so a later image fallback starts from a fresh read.
                if not native:
                    self._wake.set()
        return token

    @property
    def frame_requested(self) -> bool:
        """Whether the consumer has room for a new image or one prefetched image."""
        with self._lock:
            return self._render_credits > 0

    def request_frame(self) -> None:
        """Allow one image in flight and one ready without queueing obsolete frames."""
        with self._lock:
            self._render_credits = 2

    def panes_changed(self) -> None:
        """Wake delivery after a subscription changes, without running producer controls."""
        with self._lock:
            if not self._closed:
                self._wake.set()

    def _presented(self, request: Any) -> dict:
        pane = self._pane(request)
        with self._lock:
            offered = self._offered.get((request.session.session_id, pane["id"]))
            if offered is not None and request.json().get("capture") == offered:
                self.presented.set()
        return {"ready": self.presented.is_set()}

    def _camera_state(self, request: Any) -> dict:
        pane = self._pane(request)
        with self._lock:
            entry = self._navigation.get(pane["source"])
            return {**(entry.read_state() if entry else {}), "locked": False, "lockable": False}

    def _camera(self, request: Any) -> dict:
        pane = self._pane(request)
        operations = request.json().get("operations", {})

        def apply() -> dict:
            # A queued gesture must not outlive the pane that authorized it.
            self._pane(request)
            with self._lock:
                entry = self._navigation.get(pane["source"])
            if entry is None:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "no_camera", "This source has no navigation writer")
            if not isinstance(operations, dict):
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_camera", "Camera operations must be an object")
            if not entry.navigable and operations.keys() - {"click"}:
                raise ServiceError(HTTPStatus.FORBIDDEN, "navigation_disabled", "This source does not accept gestures")
            if not entry.clickable and "click" in operations:
                raise ServiceError(HTTPStatus.FORBIDDEN, "clicks_disabled", "This source does not accept clicks")
            # Navigation and click callbacks run without the frames lock, so cached frame reads and camera state
            # requests do not wait for them. Frame delivery still waits, because this runs under the session lock.
            before = entry.read_state()
            try:
                state = entry.navigate(operations)
            except (TypeError, ValueError) as error:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_camera", str(error)) from error
            if state != before:
                self.request_render(pane["source"])
            return {**state, "locked": False, "lockable": False}

        return self.call(request.session, apply)

    def _output(self, request: Any) -> dict:
        pane = self._pane(request)
        render_var = request.json().get("render_var")

        def apply() -> dict:
            # A queued switch must not outlive the pane that authorized it.
            self._pane(request)
            source = pane["source"]
            entry = self._outputs.get(source)
            if entry is None:
                raise ServiceError(HTTPStatus.BAD_REQUEST, "no_outputs", "This source has no selectable outputs")
            if not isinstance(render_var, str):
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_output", "render_var must be a RenderVar path")
            # Refuse an output that is unknown or cannot be displayed before dropping the frames of the current one;
            # `select` still decides, for a listing that changes meanwhile.
            listed = {output["path"]: output for output in entry.describe()}
            if render_var not in listed:
                raise ServiceError(
                    HTTPStatus.BAD_REQUEST, "bad_output", f"{render_var} is not an output of this source"
                )
            if not listed[render_var].get("selectable", True):
                reason = listed[render_var].get("reason") or "clients cannot display it"
                raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_output", f"{render_var} cannot be displayed: {reason}")
            # Every output of a product publishes at the same ordinals, so a frame of the previous output looks
            # current. Forget cached frames before the switch, so a client that sees the new active output never
            # receives one, and count the switch on both sides, so no frame read across it is cached or encoded.
            with self._lock:
                self._switching.add(source)
            try:
                self._forget_output(source)
                try:
                    entry.select(render_var)
                except ValueError as error:
                    raise ServiceError(HTTPStatus.BAD_REQUEST, "bad_output", str(error)) from error
                finally:
                    self._forget_output(source)
            finally:
                with self._lock:
                    self._switching.discard(source)
            if source in self._render_sources:
                with self._lock:
                    self._pending_renders.add(source)
            return {"outputs": entry.describe()}

        return self.call(request.session, apply)

    def _forget_output(self, source: str) -> None:
        """Drop the cached frames of a source's panes and invalidate frames read before this call.

        Args:
            source: Source switching output.
        """
        with self._lock:
            self._output_epochs[source] = self._output_epochs.get(source, 0) + 1
            self._encoded.pop(source, None)
            stale = {key for key, cached in self._frame_sources.items() if cached == source}
            self._frames = {key: value for key, value in self._frames.items() if key not in stale}
            self._offered = {key: value for key, value in self._offered.items() if key not in stale}
            self._requested.update(stale)
            if source in self._render_sources:
                self._render_credits = 2
            self._wake.set()

    def needs_preview(self, source: str) -> bool:
        """Whether the active output of a source is converted for display, so it cannot use native images.

        Args:
            source: Registered source identifier.

        Returns:
            True when a registered output listing marks the active output as previewed.
        """
        outputs = self._outputs.get(source)
        return outputs is not None and any(entry["active"] and entry.get("preview") for entry in outputs.describe())

    def _uses_native(self, key: tuple[str, str], source: str) -> bool:
        """Whether a pane reads native images rather than encoded ones.

        A pane that switched to a previewed output, such as depth, keeps its native consumer until the client polls
        its new descriptor, but native reads refuse it, so it gets images meanwhile.

        Args:
            key: Session and pane identifiers.
            source: Source the pane shows.

        Returns:
            True when a native consumer reads this pane and its active output needs no preview.
        """
        return self._gpu.uses_gpu(key) and not self.needs_preview(source)

    def call(self, session: Any, callback: Any) -> Any:
        """Wait for a bounded producer-thread interaction.

        Args:
            session: Client authorizing this operation, or None for work that needs no session, such as reads.
            callback: Work to execute during update.

        Returns:
            Callback result after the producer applies it.

        Raises:
            ServiceError: With status 503 if the viewer is closed, 429 if the producer input queue is full, 504 if
                the producer does not run the callback within 5 seconds, or 401 if ``session`` disconnected first.
            Exception: Any exception that ``callback`` raises.
        """
        future = Future()
        with self._lock:
            if self._closed:
                raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "closed", "Viewer is closed")
            try:
                self._work.put_nowait((session, future, callback))
            except queue.Full as error:
                raise ServiceError(HTTPStatus.TOO_MANY_REQUESTS, "busy", "Producer input queue is full") from error
        if self._on_submit is not None:
            self._on_submit()
        try:
            return future.result(timeout=5)
        except CancelledError as error:
            raise ServiceError(HTTPStatus.SERVICE_UNAVAILABLE, "closed", "Viewer is closed") from error
        except TimeoutError as error:
            future.cancel()
            raise ServiceError(
                HTTPStatus.GATEWAY_TIMEOUT, "producer_timeout", "The producer must run the control phase"
            ) from error

    def update(self) -> None:
        """Apply queued controls and refresh pane visibility without reading images.

        Raises:
            RuntimeError: Another control update is running, or frame delivery failed permanently.
        """
        if not self._update_lock.acquire(blocking=False):
            raise RuntimeError("Control updates must not run concurrently")
        try:
            self.check_error()
            self._update()
        finally:
            self._update_lock.release()

    @ovpc.profile(
        name="ManagedFrames._update", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def _update(self) -> None:
        """Process one serialized phase; the caller owns the update lock."""  # noqa: DOC501
        if self._closed:
            return
        for _ in range(128):
            try:
                session, future, callback = self._work.get_nowait()
            except queue.Empty:
                break
            if not future.set_running_or_notify_cancel():
                continue
            try:
                if session is None:
                    result = callback()
                else:
                    with session.lock:
                        if not session.active:
                            raise ServiceError(HTTPStatus.UNAUTHORIZED, "unknown_session", "Client disconnected")
                        result = callback()
                future.set_result(result)
            except Exception as error:
                future.set_exception(error)
        panes = self._panes()
        self._gpu.update(panes)
        visible = {
            (session.session_id, pane["id"])
            for session, pane in panes
            if pane.get("visible", True) and pane["phase"] == "ready"
        }
        newly_visible = visible - self._visible_panes
        if newly_visible:
            sources = {pane["source"] for session, pane in panes if (session.session_id, pane["id"]) in newly_visible}
            with self._lock:
                self._pending_renders.update(sources & self._render_sources)
                self._requested.update(newly_visible)
                # Only a pane the producer renders asks for frames; another source supplies its own.
                if sources & self._render_sources:
                    self._render_credits = 2
        if visible != self._visible_panes:
            self._visible_panes = visible
            self._wake.set()
        # Native consumers can disconnect without changing pane visibility. Wake image fallback if it
        # has outstanding work, but leave offscreen viewers and satisfied consumers asleep.
        cpu_panes = [
            ((session.session_id, pane["id"]), pane["source"])
            for session, pane in panes
            if self._is_local_image(pane) and not self._uses_native((session.session_id, pane["id"]), pane["source"])
        ]
        with self._lock:
            if any(
                not self._stopped(key, source) and (key not in self._frames or key in self._requested)
                for key, source in cpu_panes
            ):
                self._wake.set()

    def _next_retry_delay(self) -> float | None:
        """Return the time until the earliest stopped pane is due for a retry.

        Returns:
            Seconds to wait, or None to sleep until woken when no pane is stopped.
        """
        with self._lock:
            if not self._failed_reads:
                return None
            due = min(stopped_at for _, stopped_at in self._failed_reads.values()) + _STOPPED_RETRY_SECONDS
        return max(0.0, due - time.monotonic())

    def _stopped(self, key: tuple[str, str], source: str) -> bool:
        """Check whether persistent read failures stopped a pane on its current source; the caller holds _lock.

        Args:
            key: Session and pane identifiers.
            source: Source the pane currently displays.

        Returns:
            Whether delivery stopped this subscription.
        """
        failure = self._failed_reads.get(key)
        return failure is not None and failure[0] == source

    def _panes(self) -> list[tuple[Any, dict]]:
        """Snapshot active subscriptions without retaining session locks during delivery.

        Returns:
            Active sessions paired with their pane states.
        """
        panes = []
        for session in self.host.sessions.all():
            with session.lock:
                if session.active:
                    panes.extend(
                        (session, pane) for pane in self.host.viewport_manager.states(owner=session.session_id)
                    )
        return panes

    @ovpc.profile(
        name="ManagedFrames._deliver", category="isaacsim.application.host", modes=ovpc.InstrumentationMode.NVTX
    )
    def _deliver(self, panes: list[tuple[Any, dict]]) -> bool:
        """Read and encode the latest requested images on the delivery worker.

        Args:
            panes: Active sessions and their snapshotted pane states.

        Returns:
            Whether a CPU consumer is still waiting for a newer image.

        Raises:
            ValueError: A frame that no output switch explains does not convert to displayable color.
        """
        live = set()
        live_sources = set()
        retrying = set()
        failed = set()
        pending = False
        for session, pane in panes:
            if self._closed:
                return False
            if not session.active:
                continue
            key = (session.session_id, pane["id"])
            live.add(key)
            live_sources.add(pane["source"])
            if pane.get("visible", True) and pane["phase"] == "starting":
                pending = True
                continue
            if not self._is_local_image(pane):
                continue
            if self._uses_native(key, pane["source"]):
                # Native consumers acquire the latest completed frame through the broker when they request it.
                continue
            with self._lock:
                stopped = self._stopped(key, pane["source"])
                if stopped and time.monotonic() - self._failed_reads[key][1] < _STOPPED_RETRY_SECONDS:
                    # Keep a failed subscription stopped between periodic retries, or until it is hidden or closed.
                    failed.add(key)
                    continue
                previous = self._frames.get(key)
                epoch = self._output_epochs.get(pane["source"], 0)
                if not stopped and previous is not None and key not in self._requested:
                    continue
            try:
                frame = self.host.viewport_manager.read_frame(pane["id"], owner=session.session_id)
            except KeyError:
                # HTTP threads may close a pane after update's snapshot, including during a capture.
                live.discard(key)
                continue
            except (StatusError, RuntimeError, OSError) as error:
                # Publication and output replacement can race a retained read, so retry consecutive failures
                # briefly. A persistent failure stops only this subscription; malformed frames and encoding
                # errors remain fatal and surface through update().
                now = time.monotonic()
                since = self._read_errors.get(key)
                if since is None and not stopped:
                    _LOGGER.warning(f"Frame read for viewport {pane['id']} failed; retrying: {error}")
                    since = now
                if stopped or now - since >= _READ_RETRY_SECONDS:
                    # A periodic retry of a stopped subscription stops again without another retry budget.
                    if not stopped:
                        _LOGGER.error(f"Frame delivery for viewport {pane['id']} stopped: {error}")
                    with self._lock:
                        self._failed_reads[key] = (pane["source"], now)
                    failed.add(key)
                    continue
                self._read_errors[key] = since
                retrying.add(key)
                pending = True
                continue
            if frame is None or frame.pixels is None:
                pending = True
                continue
            identity = self.capture_identity(frame)
            if previous is not None and previous[0] == identity:
                pending = True
                continue
            cached = self._encoded.get(pane["source"])
            if cached is not None and cached[0] == identity:
                self._store(session, pane, cached, epoch)
                continue
            if self._encoder is None:
                self._encoder = FrameEncoder(self._image_codec)
            outputs = self._outputs.get(pane["source"])
            try:
                pixels = to_rgba8(outputs.preview(frame) if outputs is not None else frame.pixels)
            except ValueError:
                # A frame read across an output switch matches neither output; the next read will. Any other
                # mismatch is a malformed frame and stays fatal.
                with self._lock:
                    source = pane["source"]
                    switched = source in self._switching or self._output_epochs.get(source, 0) != epoch
                if not switched:
                    raise
                pending = True
                continue
            payload, encoding = self._encoder.encode(pixels)
            headers = {
                "X-Frame-capture": self.capture_token(identity),
                "X-Frame-frame-id": str(frame.frame_id),
                "X-Frame-sim-time-ns": str(frame.time_ns),
                "X-Frame-width": str(pixels.shape[1]),
                "X-Frame-height": str(pixels.shape[0]),
                "Cache-Control": "no-store",
            }
            response = RawResponse(bytes(payload), "image/" + encoding, headers=headers)
            self._store(session, pane, (identity, response), epoch)
            if stopped:
                _LOGGER.info(f"Frame delivery for viewport {pane['id']} resumed")
        with self._lock:
            self._frames = {key: value for key, value in self._frames.items() if key in live}
            self._frame_sources = {key: value for key, value in self._frame_sources.items() if key in live}
            self._offered = {key: value for key, value in self._offered.items() if key in live}
            self._requested.intersection_update(live)
            self._encoded = {key: value for key, value in self._encoded.items() if key in live_sources}
            # Retry budgets span consecutive attempts only; skipped or successful reads start a new budget.
            self._read_errors = {key: value for key, value in self._read_errors.items() if key in retrying}
            self._failed_reads = {key: value for key, value in self._failed_reads.items() if key in failed}
        return pending

    @staticmethod
    def _is_local_image(pane: dict) -> bool:
        """Check whether a visible pane uses local image delivery.

        Args:
            pane: Current pane state.

        Returns:
            Whether the pane can request a managed image.
        """
        descriptor = pane.get("presentation") or {}
        return bool(
            pane.get("visible", True)
            and pane["phase"] == "ready"
            and descriptor.get("type") == "image"
            and not descriptor.get("url")
        )

    def _store(self, session: Any, pane: dict, entry: tuple[Any, RawResponse], epoch: int) -> None:
        """Cache an encoded frame only while its subscription and its source's output are still valid.

        Args:
            session: Session owning the subscription.
            pane: Pane state captured before encoding.
            entry: Retained frame identity and encoded response.
            epoch: Output switches of the source counted before the frame was read.
        """
        with session.lock:
            if not session.active:
                return
            try:
                current = self.host.viewport_manager.state(pane["id"], owner=session.session_id)
            except KeyError:
                return
            if current["source"] != pane["source"] or not current.get("visible", True):
                return
            with self._lock:
                if (
                    self._closed
                    or pane["source"] in self._switching
                    or self._output_epochs.get(pane["source"], 0) != epoch
                ):
                    return
                key = (session.session_id, pane["id"])
                self._frames[key] = entry
                self._frame_sources[key] = pane["source"]
                self._encoded[pane["source"]] = entry
                self._requested.discard(key)

    def stop_input(self) -> None:
        """Reject new input and cancel queued requests without waiting for presentation resources."""
        with self._lock:
            self._closed = True
            self._wake.set()
            while True:
                try:
                    _, future, _ = self._work.get_nowait()
                except queue.Empty:
                    break
                future.cancel()

    def drain(self) -> None:
        """Stop admission and wait for retained image reads to finish.

        Raises:
            RuntimeError: The delivery worker did not finish within the shutdown timeout.
        """
        self.stop_input()
        if self._worker is not None:
            self._worker.join(timeout=5.0)
            if self._worker.is_alive():
                raise RuntimeError("Viewer frame delivery did not finish shutting down")

    def close(self) -> None:
        """Drain delivery and attempt each retained resource cleanup once.

        Raises:
            RuntimeError: The delivery worker did not finish, or a presentation resource could not close.
        """
        self.drain()
        with self._lock:
            if self._cleanup_complete:
                return
            self._cleanup_complete = True
            encoder, self._encoder = self._encoder, None
            self._frames.clear()
            self._offered.clear()
            self._requested.clear()
            self._encoded.clear()
            self._visible_panes.clear()
            self._read_errors.clear()
            self._failed_reads.clear()
            self._navigation.clear()
            self._outputs.clear()
            self._frame_sources.clear()
        with ExitStack() as cleanup:
            if encoder is not None:
                cleanup.callback(encoder.close)
            cleanup.callback(self._gpu.close)
