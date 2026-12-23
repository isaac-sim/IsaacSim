# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify independent frame delivery, retained output, and shutdown boundaries."""

from __future__ import annotations

import queue
import threading
import time
from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
from http import HTTPStatus
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import numpy as np
import pytest
from fakes import route_request
from isaacsim.application.host.impl import managed_frames, managed_gpu
from isaacsim.application.host.impl.managed_frames import ManagedFrames
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.common.exceptions import StatusCode, StatusError


class _Source:
    """Provide mutable publication identity with immutable retained pixel snapshots."""

    def __init__(self) -> None:
        self.sequence = 1
        self.pane = {
            "id": "pane",
            "source": "source",
            "visible": True,
            "phase": "ready",
            "presentation": {"type": "image"},
        }
        self.reads: list[int] = []

    def states(self, *, owner: str) -> list[dict]:
        return [dict(self.pane)] if self.pane else []

    def state(self, pane: str, *, owner: str) -> dict:
        if not self.pane:
            raise KeyError(pane)
        return dict(self.pane)

    def read_frame(self, pane: str, *, owner: str) -> Any:
        sequence = self.sequence
        self.reads.append(sequence)
        # The manager stamps every frame with the source of its pane.
        return SimpleNamespace(
            source=self.pane["source"] if self.pane else "source",
            generation=1,
            capture_id=sequence,
            frame_id=sequence,
            time_ns=sequence * 10,
            pixels=np.full((2, 2, 4), sequence, dtype=np.uint8),
        )


def _frames(
    sources: tuple[str, ...] = ("source",),
    *,
    video: bool = False,
    image_codec: str = "auto",
    render_sources: tuple[str, ...] | None = None,
) -> tuple[ManagedFrames, _Source, Any]:
    source = _Source()
    session = SimpleNamespace(session_id="owner", lock=threading.RLock(), active=True)
    host = SimpleNamespace(
        router=SimpleNamespace(add=lambda *args, **kwargs: None),
        sessions=SimpleNamespace(all=lambda: [session], peek=lambda owner: session),
        viewport_manager=source,
        add_session_cleanup=lambda callback: None,
    )
    frames = ManagedFrames(host, sources=sources, render_sources=render_sources, video=video, image_codec=image_codec)
    return frames, source, session


def test_invalid_codec_fails_before_resources_or_routes(monkeypatch: pytest.MonkeyPatch) -> None:
    """Reject an invalid direct codec before the host or GPU presenter receives work."""
    host = Mock()
    gpu = Mock()
    monkeypatch.setattr(managed_gpu, "ManagedGpu", gpu)
    with pytest.raises(ValueError, match="Unsupported image codec: webp"):
        ManagedFrames(host, sources=["source"], image_codec="webp")
    assert not host.mock_calls
    gpu.assert_not_called()


def _wait_frame(frames: ManagedFrames, sequence: int) -> None:
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        frames.check_error()
        with frames._lock:
            current = frames._frames.get(("owner", "pane"))
            if current is not None and current[0][1] == sequence:
                return
        time.sleep(0.001)
    raise AssertionError(f"Frame {sequence} was not delivered")


@pytest.mark.parametrize("failure", [ImportError("video runtime unavailable"), OSError("video library unavailable")])
def test_missing_video_runtime_keeps_image_delivery(monkeypatch: pytest.MonkeyPatch, failure: Exception) -> None:
    """Optional video runtime failures do not prevent the Viewer from delivering images."""
    monkeypatch.setattr(managed_gpu, "WebRtcPresenter", Mock(side_effect=failure))
    frames, _, _ = _frames(video=True)
    frames.start()
    try:
        assert frames._gpu.video is None
        _wait_frame(frames, 1)
    finally:
        frames.close()


def test_slow_encoding_does_not_block_controls_and_skips_obsolete_frames() -> None:
    """An encoder may retain an old frame while controls and producer publications advance."""
    frames, source, session = _frames()
    entered, release = threading.Event(), threading.Event()
    encoded = []

    def encode(pixels: Any) -> tuple[bytes, str]:
        encoded.append(int(pixels[0, 0, 0]))
        if len(encoded) == 1:
            entered.set()
            assert release.wait(2)
        return b"image", "png"

    frames._encoder = SimpleNamespace(encode=encode, close=lambda: None)
    frames.start()
    try:
        assert entered.wait(2)
        pending = Future()
        frames._work.put((session, pending, lambda: "applied"))
        with ThreadPoolExecutor(1) as executor:
            control = executor.submit(frames.update)
            try:
                control.result(timeout=0.5)
                assert pending.result(timeout=0.5) == "applied"
                source.sequence = 4
                frames.request_render("source")
            finally:
                release.set()
        _wait_frame(frames, 1)
        assert frames.needs_render
        frames.offer(("owner", "pane"), (1, 1, 1, 10), source="source")
        _wait_frame(frames, 4)
        assert encoded == [1, 4]
        assert len(frames._frames) == len(frames._encoded) == 1
    finally:
        release.set()
        frames.close()


def test_close_drains_encoding_before_closing_encoder() -> None:
    """Shutdown must retain encoding resources until their last reader finishes."""
    frames, _, _ = _frames()
    entered, release, closed = threading.Event(), threading.Event(), threading.Event()

    def encode(pixels: Any) -> tuple[bytes, str]:
        entered.set()
        assert release.wait(2)
        assert not closed.is_set()
        return b"image", "png"

    frames._encoder = SimpleNamespace(encode=encode, close=closed.set)
    frames.start()
    try:
        assert entered.wait(2)
        with ThreadPoolExecutor(1) as executor:
            stopping = executor.submit(frames.close)
            try:
                assert not closed.wait(0.05)
                assert not stopping.done()
            finally:
                release.set()
            stopping.result(timeout=2)
        assert closed.is_set()
        assert not frames._worker.is_alive()
        assert not frames._frames
    finally:
        release.set()
        frames.close()


def test_closed_pane_is_not_republished_after_encoding() -> None:
    """A pane removed during a retained read cannot regain a cached image."""
    frames, source, _ = _frames()
    entered, release, stored = threading.Event(), threading.Event(), threading.Event()
    original_store = frames._store

    def store(*args: Any) -> None:
        original_store(*args)
        stored.set()

    frames._store = store

    def encode(pixels: Any) -> tuple[bytes, str]:
        entered.set()
        assert release.wait(2)
        return b"image", "png"

    frames._encoder = SimpleNamespace(encode=encode, close=lambda: None)
    frames.start()
    try:
        assert entered.wait(2)
        source.pane = {}
        release.set()
        assert stored.wait(2)
        assert not frames._frames
        frames.check_error()
    finally:
        release.set()
        frames.close()


def test_delivery_failure_is_observable_from_controls() -> None:
    """A failed worker must surface its error instead of silently freezing the image."""
    frames, _, _ = _frames()

    def encode(pixels: Any) -> tuple[bytes, str]:
        raise ValueError("encoder failure")

    frames._encoder = SimpleNamespace(encode=encode, close=lambda: None)
    frames.start()
    try:
        frames._worker.join(timeout=2)
        assert not frames._worker.is_alive()
        with pytest.raises(RuntimeError, match="encoder failure"):
            frames.update()
        request = SimpleNamespace(
            method="GET", session=frames.host.sessions.all()[0], param=lambda name: "pane" if name == "id" else None
        )
        with pytest.raises(ServiceError) as failure:
            frames._frame(request)
        assert failure.value.status == HTTPStatus.INTERNAL_SERVER_ERROR
        assert failure.value.code == "presentation_failed"
    finally:
        frames.close()


@pytest.mark.parametrize(
    "failure", [RuntimeError("read failed"), OSError("read failed"), StatusError("read failed", StatusCode.NOT_FOUND)]
)
def test_transient_read_failure_recovers(failure: Exception) -> None:
    """A reconfigured source can resume delivery after a failed retained read.

    Args:
        failure: Transient source failure injected on the first read.
    """
    frames, source, _ = _frames()
    original_read = source.read_frame
    attempts = 0

    def read(*args: Any, **kwargs: Any) -> Any:
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            raise failure
        return original_read(*args, **kwargs)

    source.read_frame = read
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        _wait_frame(frames, 1)
        assert attempts == 2
        assert frames._worker.is_alive()
        frames.update()
    finally:
        frames.close()


def _frame_request(session: Any) -> Any:
    """Build a managed-image request for the test pane."""
    return SimpleNamespace(method="GET", session=session, param=lambda name: "pane" if name == "id" else None)


def test_persistent_read_failure_stops_only_its_subscription(monkeypatch: pytest.MonkeyPatch) -> None:
    """A source that never becomes readable reports its pane failure without stopping delivery or controls.

    Args:
        monkeypatch: Shortens the retry budget.
    """
    monkeypatch.setattr(managed_frames, "_READ_RETRY_SECONDS", 0.05)
    frames, source, session = _frames()
    original_read = source.read_frame
    broken = True

    def read(*args: Any, **kwargs: Any) -> Any:
        if broken:
            raise RuntimeError("This source does not provide image frames")
        return original_read(*args, **kwargs)

    source.read_frame = read
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        deadline = time.monotonic() + 2
        while ("owner", "pane") not in frames._failed_reads:
            assert time.monotonic() < deadline, "Persistent read failure was not reported"
            time.sleep(0.001)
        with pytest.raises(ServiceError) as failure:
            frames._frame(_frame_request(session))
        assert failure.value.status == HTTPStatus.SERVICE_UNAVAILABLE
        assert failure.value.code == "frame_read_failed"
        assert "does not provide image frames" not in str(failure.value)
        assert frames._worker.is_alive()
        frames.update()
        frames._wake.clear()
        frames.update()
        assert not frames._wake.is_set(), "A stopped pane must not wake delivery on every control tick"
        broken = False
        source.pane["visible"] = False
        frames.panes_changed()
        deadline = time.monotonic() + 2
        while frames._failed_reads:
            assert time.monotonic() < deadline, "Hiding the pane did not clear its failure"
            time.sleep(0.001)
        source.pane["visible"] = True
        frames.panes_changed()
        _wait_frame(frames, 1)
    finally:
        frames.close()


def _fail_until_reported(frames: ManagedFrames, source: _Source) -> Callable[[bool], None]:
    """Make a pane's reads fail until delivery stops it.

    Args:
        frames: Delivery under test, already configured with an encoder.
        source: Source whose reads fail.

    Returns:
        Callback toggling whether reads fail.
    """
    original_read = source.read_frame
    broken = True

    def read(*args: Any, **kwargs: Any) -> Any:
        if broken:
            raise RuntimeError("output unavailable")
        return original_read(*args, **kwargs)

    def set_broken(value: bool) -> None:
        nonlocal broken
        broken = value

    source.read_frame = read
    frames.start()
    deadline = time.monotonic() + 2
    while ("owner", "pane") not in frames._failed_reads:
        assert time.monotonic() < deadline, "Persistent read failure was not reported"
        time.sleep(0.001)
    return set_broken


def test_stopped_pane_retries_periodically(monkeypatch: pytest.MonkeyPatch) -> None:
    """A stopped pane makes one read per retry interval and resumes once its output is readable.

    Args:
        monkeypatch: Shortens the retry budget and stopped-pane retry interval.
    """
    monkeypatch.setattr(managed_frames, "_READ_RETRY_SECONDS", 0.05)
    monkeypatch.setattr(managed_frames, "_STOPPED_RETRY_SECONDS", 0.2)
    frames, source, _ = _frames()
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    try:
        set_broken = _fail_until_reported(frames, source)
        stopped_at = frames._failed_reads[("owner", "pane")][1]
        deadline = time.monotonic() + 2
        while frames._failed_reads[("owner", "pane")][1] == stopped_at:
            assert time.monotonic() < deadline, "A stopped pane was not retried"
            time.sleep(0.001)
        assert frames._failed_reads[("owner", "pane")][1] - stopped_at >= 0.2
        set_broken(False)
        _wait_frame(frames, 1)
        assert not frames._failed_reads
    finally:
        frames.close()


def test_reopened_pane_on_another_source_is_read(monkeypatch: pytest.MonkeyPatch) -> None:
    """A stopped pane failure belongs to its source, so reusing the pane id elsewhere starts fresh.

    Args:
        monkeypatch: Shortens the retry budget.
    """
    monkeypatch.setattr(managed_frames, "_READ_RETRY_SECONDS", 0.05)
    frames, source, session = _frames()
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    try:
        set_broken = _fail_until_reported(frames, source)
        set_broken(False)
        source.pane["source"] = "other"
        frames.panes_changed()
        _wait_frame(frames, 1)
        assert not frames._failed_reads
        assert frames._frame(_frame_request(session)).status == HTTPStatus.OK
    finally:
        frames.close()


def test_native_takeover_clears_failed_pane(monkeypatch: pytest.MonkeyPatch) -> None:
    """Native presentation clears a stopped image fallback, which retries after native disconnects.

    Args:
        monkeypatch: Shortens the retry budget.
    """
    monkeypatch.setattr(managed_frames, "_READ_RETRY_SECONDS", 0.05)
    frames, source, _ = _frames()
    native = False
    frames._gpu.uses_gpu = lambda key: native
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    try:
        set_broken = _fail_until_reported(frames, source)
        native = True
        frames.panes_changed()
        deadline = time.monotonic() + 2
        while frames._failed_reads:
            assert time.monotonic() < deadline, "Native takeover did not clear the image failure"
            time.sleep(0.001)
        set_broken(False)
        native = False
        frames.update()
        _wait_frame(frames, 1)
    finally:
        frames.close()


def test_stopped_pane_does_not_stop_healthy_panes(monkeypatch: pytest.MonkeyPatch) -> None:
    """A pane on an unreadable source stops while another pane keeps receiving new captures.

    Args:
        monkeypatch: Shortens the retry budget.
    """
    monkeypatch.setattr(managed_frames, "_READ_RETRY_SECONDS", 0.05)
    frames, source, _ = _frames()
    broken = {**source.pane, "id": "broken", "source": "broken-source"}
    original_read = source.read_frame
    source.states = lambda *, owner: [dict(source.pane), dict(broken)]
    source.state = lambda pane, *, owner: dict(broken if pane == "broken" else source.pane)

    def read(pane: str, *, owner: str) -> Any:
        if pane == "broken":
            raise RuntimeError("output unavailable")
        return original_read(pane, owner=owner)

    source.read_frame = read
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        deadline = time.monotonic() + 2
        while ("owner", "broken") not in frames._failed_reads:
            assert time.monotonic() < deadline, "Persistent read failure was not reported"
            time.sleep(0.001)
        _wait_frame(frames, 1)
        source.sequence = 7
        frames.offer(("owner", "pane"), (1, 1, 1, 10), source="source")
        _wait_frame(frames, 7)
        assert set(frames._failed_reads) == {("owner", "broken")}
    finally:
        frames.close()


def test_skipped_reads_restart_the_retry_budget(monkeypatch: pytest.MonkeyPatch) -> None:
    """A failure after a hidden interval gets a full retry budget instead of inheriting an old one.

    Args:
        monkeypatch: Shortens the retry budget.
    """
    monkeypatch.setattr(managed_frames, "_READ_RETRY_SECONDS", 0.1)
    frames, source, _ = _frames()
    original_read = source.read_frame
    failures = 1

    def read(*args: Any, **kwargs: Any) -> Any:
        nonlocal failures
        if failures:
            failures -= 1
            raise RuntimeError("read raced publication")
        return original_read(*args, **kwargs)

    source.read_frame = read
    source.pane["visible"] = False
    frames._read_errors[("owner", "pane")] = time.monotonic() - 1
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        deadline = time.monotonic() + 2
        while frames._read_errors:
            assert time.monotonic() < deadline, "A skipped read kept its retry budget"
            time.sleep(0.001)
        source.pane["visible"] = True
        frames.panes_changed()
        _wait_frame(frames, 1)
        assert not frames._failed_reads
    finally:
        frames.close()


def test_native_offer_does_not_wake_image_delivery() -> None:
    """Native offers grant render credits without waking CPU reads for broker-delivered panes."""
    frames, _, _ = _frames()
    try:
        key = ("owner", "pane")
        frames._wake.clear()
        assert frames.offer(key, (1, 1, 1, 10), source="source", native=True) == "1:1:1:10"
        assert frames.frame_requested
        assert not frames._wake.is_set()
        frames.offer(key, (1, 2, 2, 20), source="source")
        assert frames._wake.is_set()
    finally:
        frames.close()


def test_native_fallback_reads_a_fresh_image() -> None:
    """A pane leaving native presentation replaces its pre-native image instead of serving it."""
    frames, source, session = _frames()
    native = False
    frames._gpu.uses_gpu = lambda key: native
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        _wait_frame(frames, 1)
        native = True
        source.sequence = 50
        frames.offer(("owner", "pane"), (1, 50, 50, 500), source="source", native=True)
        native = False
        frames.update()
        _wait_frame(frames, 50)
        assert frames._frame(_frame_request(session)).headers["X-Frame-capture"] == "1:50:50:500"
    finally:
        frames.close()


def test_closed_delivery_cannot_restart() -> None:
    """Starting after shutdown reports a clear lifecycle error."""
    frames, _, _ = _frames()
    frames.close()
    with pytest.raises(RuntimeError, match="Cannot start closed"):
        frames.start()


@pytest.mark.parametrize("failed_resource", ["gpu", "encoder"])
def test_resource_cleanup_attempts_every_resource_only_once(failed_resource: str) -> None:
    """One failed close must neither skip other resources nor repeat them on retry.

    Args:
        failed_resource: Resource whose close operation fails.
    """
    frames, _, _ = _frames()
    calls = []

    def close(resource: str) -> None:
        calls.append(resource)
        if resource == failed_resource:
            raise RuntimeError(f"{resource} failed")

    frames._gpu.close = lambda: close("gpu")
    frames._encoder = SimpleNamespace(close=lambda: close("encoder"))
    with pytest.raises(RuntimeError, match=f"{failed_resource} failed"):
        frames.close()
    frames.close()
    assert calls == ["gpu", "encoder"]
    assert frames._encoder is None


def test_drain_timeout_leaves_resources_available_for_retry() -> None:
    """A still-running worker keeps its resources until a later successful drain."""
    frames, _, _ = _frames()
    closed = []
    running = True
    frames._worker = SimpleNamespace(join=lambda timeout: None, is_alive=lambda: running)
    frames._gpu.close = lambda: closed.append("gpu")
    frames._encoder = SimpleNamespace(close=lambda: closed.append("encoder"))
    with pytest.raises(RuntimeError, match="did not finish"):
        frames.close()
    assert closed == []
    running = False
    frames.close()
    assert closed == ["gpu", "encoder"]


def test_idle_delivery_sleeps_until_subscription_change() -> None:
    """Offscreen viewers sleep indefinitely, then deliver a new pane without a control tick."""
    frames, source, session = _frames()
    frames.host.sessions.all = list
    idle, wake, starting = threading.Event(), threading.Event(), threading.Event()
    original_deliver = frames._deliver

    def deliver(panes: list[tuple[Any, dict]]) -> bool:
        pending = original_deliver(panes)
        if pending:
            starting.set()
        return pending

    def wait(timeout: float | None = None) -> bool:
        if timeout is None:
            idle.set()
        return wake.wait(timeout)

    frames._wake = SimpleNamespace(wait=wait, clear=wake.clear, set=wake.set)
    frames._deliver = deliver
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        assert idle.wait(2)
        assert not source.reads
        frames.host.sessions.all = lambda: [session]
        source.pane["phase"] = "starting"
        frames.panes_changed()
        assert starting.wait(2)
        source.pane["phase"] = "ready"
        _wait_frame(frames, 1)
    finally:
        frames.close()


def test_native_disconnect_wakes_cpu_fallback() -> None:
    """An image request resumes fallback while native presentation and producer controls are idle."""
    frames, _, session = _frames()
    native = True
    idle, wake = threading.Event(), threading.Event()

    def wait(timeout: float | None = None) -> bool:
        if timeout is None:
            idle.set()
        return wake.wait(timeout)

    frames._wake = SimpleNamespace(wait=wait, clear=wake.clear, set=wake.set)
    frames._gpu.uses_gpu = lambda key: native
    frames._encoder = SimpleNamespace(encode=lambda pixels: (b"image", "png"), close=lambda: None)
    frames.start()
    try:
        assert idle.wait(2)
        native = False
        request = SimpleNamespace(method="GET", session=session, param=lambda name: "pane" if name == "id" else None)
        with pytest.raises(ServiceError) as failure:
            frames._frame(request)
        assert failure.value.status == HTTPStatus.CONFLICT
        assert failure.value.code == "no_frame"
        _wait_frame(frames, 1)
        assert frames._frame(request).status == HTTPStatus.OK
    finally:
        frames.close()


def test_publication_accounting_preserves_new_control_changes() -> None:
    """Observing an old publication cannot clear edits awaiting the next render."""
    frames, _, _ = _frames()
    try:
        frames.request_frame()
        frames.observe_publications({"source": (1, 1)})
        assert frames.frame_requested and not frames.needs_render
        frames.request_render("source")
        frames.observe_publications({"source": (1, 1)})
        assert frames.frame_requested and frames.needs_render
        frames.observe_publications({"source": (1, 2)})
        assert not frames.frame_requested and not frames.needs_render
        frames.request_render("source")
        frames.observe_publications({"source": (2, 2)})
        assert not frames.needs_render
    finally:
        frames.close()


def test_a_newly_visible_pane_requests_a_render_of_its_own_source_only() -> None:
    """Opening a pane marks its source; panes of other sources and unregistered sources mark nothing."""
    frames, source, _ = _frames(("left", "right"))
    try:
        frames.observe_publications({"left": (1, 1), "right": (1, 1)})
        assert not frames.needs_render
        source.pane = {**source.pane, "source": "right"}
        frames.update()
        assert frames.needs_render
        frames.observe_publications({"left": (1, 1), "right": (1, 2)})
        assert not frames.needs_render, "only the right source was asked for a render"
        # A pane of a source this delivery does not serve never blocks rendering.
        source.pane = {**source.pane, "id": "other", "source": "unregistered"}
        frames.update()
        assert not frames.needs_render
        with pytest.raises(ValueError, match="Unknown viewport source"):
            frames.request_render("unregistered")
    finally:
        frames.close()


def test_publication_accounting_waits_for_every_source_that_needs_a_render() -> None:
    """A render of one source neither clears another source's request nor spends more than one credit."""
    frames, _, _ = _frames(("left", "right"))
    try:
        frames.request_frame()
        frames.observe_publications({"left": (1, 1), "right": (0, 0)})
        assert frames.needs_render, "the right source has not published yet"
        frames.observe_publications({"left": (1, 1), "right": (1, 1)})
        assert not frames.needs_render
        # Both sources rendering in one control pass spend one credit.
        frames.request_frame()
        frames.observe_publications({"left": (1, 2), "right": (1, 2)})
        assert frames.frame_requested
        frames.request_render("right")
        frames.observe_publications({"left": (1, 3), "right": (1, 2)})
        assert frames.needs_render
        frames.observe_publications({"left": (1, 3), "right": (1, 3)})
        assert not frames.needs_render
        # Requests of both sources need both renders.
        frames.request_render("left")
        frames.request_render("right")
        frames.observe_publications({"left": (1, 4), "right": (1, 3)})
        assert frames.needs_render
        with pytest.raises(ValueError, match="Unknown viewport source"):
            frames.request_render("unregistered")
    finally:
        frames.close()


def test_only_render_sources_wait_for_a_render() -> None:
    """A source the producer does not render, such as a callback, never makes the producer render."""
    frames, source, _ = _frames(("scene", "drawn"), render_sources=("scene",))
    assert frames.render_sources == {"scene"}
    try:
        # At startup only the rendered source needs a render.
        frames.observe_publications({"scene": (1, 1)})
        assert not frames.needs_render
        # Leave one credit, so a publication of the other source that spent one would be seen.
        frames.request_frame()
        frames.observe_publications({"scene": (1, 2)})
        frames.observe_publications({"drawn": (1, 5)})
        assert frames.frame_requested
        frames.observe_publications({"scene": (1, 3)})
        assert not frames.frame_requested
        # While the scene's consumer is backed up, offering a frame of the other source, natively or as an image,
        # neither refills the credits nor asks for a render.
        frames.offer(("owner", "drawn-pane"), (1, 7, 7, 70), source="drawn")
        frames.offer(("owner", "drawn-native"), (1, 7, 7, 70), source="drawn", native=True)
        assert not frames.frame_requested and not frames.needs_render
        # Neither does a newly visible pane of the other source.
        source.pane = {**source.pane, "source": "drawn"}
        frames.update()
        assert not frames.frame_requested and not frames.needs_render
        # An offer of the scene does refill them.
        frames.offer(("owner", "scene-pane"), (1, 3, 3, 30), source="scene")
        assert frames.frame_requested
        with pytest.raises(ValueError, match="Unknown viewport source"):
            frames.request_render("drawn")
        # Navigation asks for renders, so it needs a source the producer renders.
        with pytest.raises(ValueError, match="needs a render source"):
            frames.register_navigation("drawn", dict, dict, navigable=True, clickable=False)
        frames.request_render("scene")
        assert frames.needs_render
    finally:
        frames.close()
    with pytest.raises(ValueError, match="among the sources"):
        _frames(("scene",), render_sources=("scene", "other"))
    # Every source is rendered unless the producer is told otherwise.
    frames, _, _ = _frames(("scene", "drawn"))
    assert frames.render_sources == {"scene", "drawn"}
    frames.close()


_KEY = ("owner", "pane")


def _route_request(
    session: Any, *, method: str = "GET", pane: str = "pane", params: dict[str, str] | None = None, body: Any = None
) -> Any:
    """Build a request for a managed-frame route for ``pane``: GET reads it from the query, POST from the body."""
    request = route_request(session, {"id": pane, **(body or {})}, params={"id": pane, **(params or {})})
    request.method = method
    return request


def _count_encodes(frames: ManagedFrames) -> list[int]:
    """Install a fake encoder and return the list of first pixel values it encoded."""
    encoded: list[int] = []

    def encode(pixels: Any) -> tuple[bytes, str]:
        encoded.append(int(pixels[0, 0, 0]))
        return b"image", "png"

    frames._encoder = SimpleNamespace(encode=encode, close=lambda: None)
    return encoded


def _deliver_once(frames: ManagedFrames) -> bool:
    """Run one delivery pass on the calling thread."""
    return frames._deliver(frames._panes())


def test_start_is_idempotent_and_panes_changed_ignores_closed_delivery() -> None:
    """Starting twice keeps one worker and a closed delivery is not woken by subscription changes."""
    frames, _, _ = _frames()
    frames.start()
    try:
        worker = frames._worker
        frames.start()
        assert frames._worker is worker
        frames.stop_input()
        frames._wake.clear()
        frames.panes_changed()
        assert not frames._wake.is_set()
    finally:
        frames.close()


def test_pending_input_and_stop_input_cancel_queued_work() -> None:
    """Queued controls are reported as pending input and cancelled when input stops."""
    frames, _, session = _frames()
    future: Future = Future()
    assert not frames.has_pending_input
    frames._work.put((session, future, lambda: "never"))
    assert frames.has_pending_input
    frames.stop_input()
    assert future.cancelled()
    assert not frames.has_pending_input
    assert frames.offer(_KEY, (1, 1, 1, 10), source="source") == ""
    assert _KEY not in frames._offered
    frames.close()


@pytest.mark.parametrize(
    ("pane_update", "navigation", "gpu_view", "expected"),
    [
        ({}, True, None, {"navigation": True}),
        ({}, "clickable", None, {"navigation": True, "picking": True}),
        ({}, "clicks-only", None, {"navigation": False, "picking": True}),
        ({}, False, None, {"navigation": False}),
        ({}, True, {"id": "gpu"}, {"navigation": True, "gpu_view": {"id": "gpu"}}),
        ({"source": "other"}, False, {"id": "gpu"}, {"navigation": False}),
    ],
    ids=["navigable", "clickable", "clicks-only", "no-navigation", "gpu-view", "gpu-view-other-source"],
)
def test_describe_adapts_cpu_images(
    pane_update: dict, navigation: bool | str, gpu_view: dict | None, expected: dict[str, Any]
) -> None:
    """CPU image panes become managed images carrying navigation and optional GPU view metadata."""
    frames, source, session = _frames()
    session.role = SimpleNamespace(may_author=True)
    frames._gpu.describe = lambda owner, pane_id: gpu_view
    if navigation:
        frames.register_navigation(
            pane_update.get("source", "source"),
            dict,
            dict,
            navigable=navigation != "clicks-only",
            clickable=navigation in ("clickable", "clicks-only"),
        )
    pane = {**source.pane, **pane_update}
    described = frames.describe(session, pane)
    assert described["presentation"] == {"type": "managed-image", "id": "pane", **expected}
    assert described["source"] == pane["source"]
    frames.close()


def test_describe_leaves_other_presentations_and_read_only_sessions_unchanged() -> None:
    """Panes with their own URL are returned as-is and read-only sessions cannot navigate."""
    frames, source, session = _frames()
    session.role = SimpleNamespace(may_author=False)
    frames.register_navigation("source", dict, dict, navigable=True, clickable=True)
    remote = {**source.pane, "presentation": {"type": "image", "url": "/stream"}}
    assert frames.describe(session, remote) is remote
    assert frames.describe(session, {"id": "p", "source": "source"}) == {"id": "p", "source": "source"}
    presentation = frames.describe(session, source.pane)["presentation"]
    assert presentation["navigation"] is False and "picking" not in presentation
    frames.close()


def test_frame_route_rejects_unknown_pane() -> None:
    """A pane the session does not own is reported as not found."""
    frames, _, session = _frames()
    with pytest.raises(ServiceError) as failure:
        frames._frame(_route_request(session, pane="other"))
    assert failure.value.status == HTTPStatus.NOT_FOUND
    assert failure.value.code == "viewport_owner"
    frames.close()


@pytest.mark.parametrize("codec, encoding", [("auto", "jpeg"), ("auto", "png"), ("jpeg", "jpeg"), ("png", "png")])
def test_frame_route_returns_no_content_for_the_acknowledged_capture(
    monkeypatch: pytest.MonkeyPatch, codec: str, encoding: str
) -> None:
    """Use the selected encoder and preserve its actual content type for an unchanged capture."""
    factory = Mock(return_value=SimpleNamespace(encode=lambda pixels: (b"image", encoding), close=lambda: None))
    monkeypatch.setattr(managed_frames, "FrameEncoder", factory)
    frames, _, session = _frames(image_codec=codec)
    assert _deliver_once(frames) is False
    factory.assert_called_once_with(codec)
    image = frames._frame(_route_request(session))
    assert image.status == HTTPStatus.OK
    assert image.content_type == f"image/{encoding}"
    token = image.headers["X-Frame-capture"]
    unchanged = frames._frame(_route_request(session, params={"after": token}))
    assert unchanged.status == HTTPStatus.NO_CONTENT
    assert unchanged.content_type == image.content_type
    assert unchanged.headers == image.headers
    frames.close()


def test_presented_acknowledges_only_the_offered_capture() -> None:
    """Presentation becomes ready once the client echoes the capture most recently offered."""
    frames, _, session = _frames()
    token = frames.offer(_KEY, (1, 1, 1, 10), source="source")
    stale = _route_request(session, method="POST", body={"capture": "0:0:0:0"})
    assert frames._presented(stale) == {"ready": False}
    assert not frames.presented.is_set()
    assert frames._presented(_route_request(session, method="POST", body={"capture": token})) == {"ready": True}
    assert frames.presented.is_set()
    frames.close()


def test_camera_state_reports_navigation_state() -> None:
    """Camera state merges the registered navigation state and is empty without a writer."""
    frames, _, session = _frames()
    request = _route_request(session)
    assert frames._camera_state(request) == {"locked": False, "lockable": False}
    frames.register_navigation("source", lambda: {"yaw": 3}, dict, navigable=True, clickable=False)
    assert frames._camera_state(request) == {"yaw": 3, "locked": False, "lockable": False}
    frames.close()


def test_camera_route_applies_gestures_on_the_producer_and_requests_a_render() -> None:
    """A navigation gesture runs during the control phase and marks the scene for rendering."""
    frames, _, session = _frames()
    frames._on_submit = frames.update
    frames.observe_publications({"source": (1, 1)})
    received = []
    frames.register_navigation(
        "source", dict, lambda operations: received.append(operations) or {"yaw": 1}, navigable=True, clickable=False
    )
    state = frames._camera(_route_request(session, method="POST", body={"operations": {"orbit": [1, 0]}}))
    assert state == {"yaw": 1, "locked": False, "lockable": False}
    assert received == [{"orbit": [1, 0]}]
    assert frames.needs_render
    frames.close()


def test_camera_route_navigates_without_the_frames_lock_and_renders_only_moves() -> None:
    """Click callbacks cannot stall frame requests, and a request that leaves the pose unchanged needs no render."""
    frames, _, session = _frames()
    frames._on_submit = frames.update
    # Settle pane visibility first; newly visible panes request their own render.
    frames.update()
    frames.observe_publications({"source": (1, 1)})
    pose = {"yaw": 0}
    unlocked = []

    def navigate(operations: dict) -> dict:
        # Another thread, such as an HTTP frame request, must still be able to take the frames lock.
        def try_lock() -> bool:
            if not frames._lock.acquire(timeout=0):
                return False
            frames._lock.release()
            return True

        with ThreadPoolExecutor() as pool:
            unlocked.append(pool.submit(try_lock).result())
        pose["yaw"] += operations.get("orbit", [0])[0]
        return dict(pose)

    frames.register_navigation("source", lambda: dict(pose), navigate, navigable=True, clickable=True)
    frames._camera(_route_request(session, method="POST", body={"operations": {"click": [0.5, 0.5]}}))
    assert unlocked == [True] and not frames.needs_render
    frames._camera(_route_request(session, method="POST", body={"operations": {"orbit": [1, 0]}}))
    assert frames.needs_render
    frames.close()


def _reject_gesture(operations: dict) -> dict:
    """Reject a gesture the way navigation validates operations."""
    raise ValueError("bad orbit")


@pytest.mark.parametrize(
    ("navigate", "code", "message"),
    [(None, "no_camera", "no navigation writer"), (_reject_gesture, "bad_camera", "bad orbit")],
    ids=["no-writer", "invalid-gesture"],
)
def test_camera_route_reports_bad_requests(navigate: Callable | None, code: str, message: str) -> None:
    """Missing navigation or a rejected gesture is reported to the client as a bad request."""
    frames, _, session = _frames()
    frames._on_submit = frames.update
    if navigate is not None:
        frames.register_navigation("source", dict, navigate, navigable=True, clickable=False)
    with pytest.raises(ServiceError) as failure:
        frames._camera(_route_request(session, method="POST", body={"operations": {}}))
    assert failure.value.status == HTTPStatus.BAD_REQUEST
    assert failure.value.code == code
    assert message in str(failure.value)
    frames.close()


@pytest.mark.parametrize(
    ("navigable", "clickable", "operations", "status", "code"),
    [
        (False, True, {"orbit": [1, 0]}, HTTPStatus.FORBIDDEN, "navigation_disabled"),
        (False, True, {"click": [0.5, 0.5], "orbit": [1, 0]}, HTTPStatus.FORBIDDEN, "navigation_disabled"),
        (True, False, {"click": [0.5, 0.5]}, HTTPStatus.FORBIDDEN, "clicks_disabled"),
        (False, False, ["click"], HTTPStatus.BAD_REQUEST, "bad_camera"),
        (True, True, "click", HTTPStatus.BAD_REQUEST, "bad_camera"),
    ],
    ids=["gesture-without-navigation", "mixed-without-navigation", "click-disabled", "list", "string"],
)
def test_camera_route_refuses_disabled_and_malformed_operations(
    navigable: bool, clickable: bool, operations: Any, status: HTTPStatus, code: str
) -> None:
    """Disabled interactions and non-object operations never reach the navigation callback."""
    frames, _, session = _frames()
    frames._on_submit = frames.update
    received = []
    frames.register_navigation(
        "source", dict, lambda value: received.append(value) or {}, navigable=navigable, clickable=clickable
    )
    with pytest.raises(ServiceError) as failure:
        frames._camera(_route_request(session, method="POST", body={"operations": operations}))
    assert (failure.value.status, failure.value.code) == (status, code)
    assert received == []
    frames.close()


def test_call_rejects_closed_and_full_queues() -> None:
    """Producer interactions fail fast once input stopped or the bounded queue is full."""
    frames, _, session = _frames()
    frames._work = queue.Queue(maxsize=1)
    frames._work.put((session, Future(), lambda: None))
    with pytest.raises(ServiceError) as busy:
        frames.call(session, lambda: None)
    assert (busy.value.status, busy.value.code) == (HTTPStatus.TOO_MANY_REQUESTS, "busy")
    frames.stop_input()
    with pytest.raises(ServiceError) as closed:
        frames.call(session, lambda: None)
    assert (closed.value.status, closed.value.code) == (HTTPStatus.SERVICE_UNAVAILABLE, "closed")
    frames.close()


def test_session_less_calls_run_on_the_producer_thread() -> None:
    """Reads that need no session run, and fail, on the thread that runs the control phase."""
    frames, _, _ = _frames()
    producer = threading.get_ident()

    def failing() -> None:
        raise ValueError("bad read")

    with ThreadPoolExecutor(max_workers=2) as pool:
        ran = pool.submit(frames.call, None, threading.get_ident)
        failed = pool.submit(frames.call, None, failing)
        while not (ran.done() and failed.done()):
            frames.update()
            time.sleep(0.001)
    assert ran.result() == producer
    with pytest.raises(ValueError, match="bad read"):
        failed.result()
    frames.stop_input()
    with pytest.raises(ServiceError) as closed:
        frames.call(None, lambda: None)
    assert (closed.value.status, closed.value.code) == (HTTPStatus.SERVICE_UNAVAILABLE, "closed")
    frames.close()


def test_call_reports_cancellation_when_input_stops_while_waiting() -> None:
    """A caller waiting on the producer is released with a closed error when input stops."""
    frames, _, session = _frames()
    submitted = []
    frames._on_submit = lambda: (submitted.append(True), frames.stop_input())
    with pytest.raises(ServiceError) as closed:
        frames.call(session, lambda: "never")
    assert submitted == [True]
    assert (closed.value.status, closed.value.code) == (HTTPStatus.SERVICE_UNAVAILABLE, "closed")
    frames.close()


def test_call_times_out_and_cancels_when_the_producer_does_not_run(monkeypatch: pytest.MonkeyPatch) -> None:
    """A producer that never runs the control phase yields a gateway timeout and cancels the work.

    Args:
        monkeypatch: Replaces the future with one that times out immediately.
    """
    created: list[Any] = []

    class _TimedOut(Future):
        def result(self, timeout: float | None = None) -> Any:
            created.append(self)
            raise managed_frames.TimeoutError

    monkeypatch.setattr(managed_frames, "Future", _TimedOut)
    frames, _, session = _frames()
    with pytest.raises(ServiceError) as failure:
        frames.call(session, lambda: "never")
    assert (failure.value.status, failure.value.code) == (HTTPStatus.GATEWAY_TIMEOUT, "producer_timeout")
    assert created[0].cancelled()
    frames.close()


def test_update_rejects_concurrent_and_ignores_closed_delivery() -> None:
    """Control updates are serialized and do nothing after input stopped."""
    frames, _, session = _frames()
    ran = []
    future: Future = Future()
    frames._work.put((session, future, lambda: ran.append(True)))
    assert frames._update_lock.acquire(blocking=False)
    try:
        with pytest.raises(RuntimeError, match="concurrently"):
            frames.update()
    finally:
        frames._update_lock.release()
    frames._closed = True
    frames.update()
    assert not ran and not future.done()
    frames._closed = False
    frames.close()


def test_update_runs_each_queued_control_with_its_outcome() -> None:
    """Cancelled work is skipped while disconnected sessions and failing callbacks fail their futures."""
    frames, _, session = _frames()
    gone = SimpleNamespace(lock=threading.RLock(), active=False)
    cancelled, disconnected, failing, passing = Future(), Future(), Future(), Future()
    cancelled.cancel()
    ran = []

    def fail() -> None:
        raise ValueError("callback failed")

    for item in (
        (session, cancelled, lambda: ran.append("cancelled")),
        (gone, disconnected, lambda: ran.append("disconnected")),
        (session, failing, fail),
        (session, passing, lambda: "done"),
    ):
        frames._work.put(item)
    frames.update()
    assert ran == []
    with pytest.raises(ServiceError) as error:
        disconnected.result(timeout=0)
    assert (error.value.status, error.value.code) == (HTTPStatus.UNAUTHORIZED, "unknown_session")
    with pytest.raises(ValueError, match="callback failed"):
        failing.result(timeout=0)
    assert passing.result(timeout=0) == "done"
    frames.close()


def test_update_processes_a_bounded_batch_of_controls() -> None:
    """One control phase applies at most 128 queued controls so the producer loop is not starved."""
    frames, _, session = _frames()
    ran = []
    for _ in range(128):
        frames._work.put((session, Future(), lambda: ran.append(True)))
    frames.update()
    assert len(ran) == 128
    assert not frames.has_pending_input
    frames.close()


def test_deliver_skips_inactive_sessions_and_stops_when_closed() -> None:
    """Delivery ignores disconnected sessions and abandons the pass once closed."""
    frames, source, session = _frames()
    gone = SimpleNamespace(session_id="gone", lock=threading.RLock(), active=False)
    encoded = _count_encodes(frames)
    assert frames._deliver([(gone, source.pane)]) is False
    assert source.reads == [] and not frames._frames
    frames._closed = True
    assert frames._deliver([(session, source.pane)]) is False
    assert source.reads == []
    assert encoded == []
    frames._closed = False
    frames.close()


def test_deliver_drops_panes_closed_during_the_read() -> None:
    """A pane closed while its frame is read is forgotten without failing delivery."""
    frames, source, _ = _frames()
    _count_encodes(frames)

    def read(*args: Any, **kwargs: Any) -> Any:
        raise KeyError("pane")

    source.read_frame = read
    frames._offered[_KEY] = "stale"
    assert _deliver_once(frames) is False
    assert not frames._frames and not frames._offered and not frames._read_errors
    assert not frames._failed_reads
    frames.check_error()
    frames.close()


@pytest.mark.parametrize("missing", ["frame", "pixels"])
def test_deliver_waits_for_an_image_the_source_has_not_published(missing: str) -> None:
    """A source without a frame or pixels keeps delivery pending without encoding."""
    frames, source, _ = _frames()
    encoded = _count_encodes(frames)
    source.read_frame = lambda *args, **kwargs: None if missing == "frame" else SimpleNamespace(pixels=None)
    assert _deliver_once(frames) is True
    assert encoded == []
    assert not frames._frames
    frames.close()


def test_deliver_waits_when_a_requested_capture_has_not_advanced() -> None:
    """A requested pane whose source still shows the delivered capture is not re-encoded."""
    frames, _, _ = _frames()
    encoded = _count_encodes(frames)
    assert _deliver_once(frames) is False
    frames._requested.add(_KEY)
    assert _deliver_once(frames) is True
    assert encoded == [1]
    assert _KEY in frames._requested
    frames.close()


def test_deliver_reuses_an_image_encoded_for_the_same_source_capture() -> None:
    """A pane without a retained image receives the already-encoded response of its source."""
    frames, _, _ = _frames()
    encoded = _count_encodes(frames)
    assert _deliver_once(frames) is False
    cached = frames._frames.pop(_KEY)
    assert _deliver_once(frames) is False
    assert frames._frames[_KEY] is cached
    assert encoded == [1]
    frames.close()


def test_store_discards_images_for_stale_subscriptions() -> None:
    """Images are cached only for connected sessions and panes still visible on the encoded source."""
    frames, source, session = _frames()
    pane = dict(source.pane)
    entry = ((1, 1, 1, 10), SimpleNamespace())
    source.pane["source"] = "replaced"
    frames._store(session, pane, entry, 0)
    source.pane.update(source="source", visible=False)
    frames._store(session, pane, entry, 0)
    source.pane.update(visible=True)
    session.active = False
    frames._store(session, pane, entry, 0)
    assert not frames._frames and not frames._encoded
    session.active = True
    frames._store(session, pane, entry, 0)
    assert frames._frames[_KEY] is entry
    frames.close()


def test_panes_snapshot_skips_disconnected_sessions() -> None:
    """Only connected sessions contribute pane subscriptions to a delivery pass."""
    frames, source, session = _frames()
    assert [(owner.session_id, pane["id"]) for owner, pane in frames._panes()] == [_KEY]
    session.active = False
    assert frames._panes() == []
    frames.close()


def test_video_reads_renew_renders_only_for_render_sources(monkeypatch: pytest.MonkeyPatch) -> None:
    """A video peer of a callback pane streams without asking the producer to render; a scene peer still does."""
    monkeypatch.setattr(managed_gpu, "video_frame", lambda frame: frame)
    frames, source, session = _frames(("scene", "drawn"), render_sources=("scene",))
    try:
        for name in ("drawn", "scene"):
            source.pane = {**source.pane, "source": name}
            view = frames.describe(session, source.pane)["presentation"]["gpu_view"]
            frames._gpu.update(frames._panes())
            frames._render_credits = 0
            assert frames._gpu.read_video(view).source == name
            assert frames.frame_requested == (name == "scene"), name
    finally:
        frames.close()


def test_video_pane_streams_its_slot_until_the_pane_closes(monkeypatch: pytest.MonkeyPatch) -> None:
    """A video-enabled pane offers its native slot as video; the peer renews renders and closes with the pane."""
    pytest.importorskip("isaacsim.viewports.video")
    monkeypatch.setattr(managed_gpu, "video_frame", lambda frame: frame)
    frames, source, session = _frames(video=True)
    session.role = SimpleNamespace(may_author=False)
    peer = Mock(
        answer=Mock(return_value="answer"), statistics=Mock(return_value={"state": "connected", "codec": "vp8"})
    )
    video = frames._gpu.video
    video._session_type = Mock(return_value=peer)
    presentation = frames.describe(session, source.pane)["presentation"]
    assert presentation["video_view"] == presentation["gpu_view"]
    frames._gpu.update(frames._panes())
    request = SimpleNamespace(json=lambda: {"sdp": "offer"}, view=lambda: presentation["video_view"], session=session)
    foreign = SimpleNamespace(**{**vars(request), "session": SimpleNamespace(session_id="other")})
    with pytest.raises(ValueError, match="another session"):
        video._offer(foreign)
    video._session_type.assert_not_called()
    assert video._offer(request)["sdp"] == "answer"
    read = video._session_type.call_args.args[0]
    frames._render_credits = 0
    assert read().capture_id == 1 and frames.frame_requested
    source.pane = {}
    frames._gpu.update(frames._panes())
    peer.close.assert_called_once()
    with pytest.raises(ValueError, match="another session"):
        read()
    frames.close()


_COLOR = "/Render/Product/LdrColor"
_DEPTH = "/Render/Product/DistanceToImagePlaneSD"


def _outputs(active: str) -> list[dict]:
    """Describe a product with a color and a depth output, as ``RenderProductSource.describe_render_vars`` does."""
    return [
        {
            "path": path,
            "name": path.rsplit("/", 1)[-1],
            "source_name": path.rsplit("/", 1)[-1],
            "active": path == active,
            "selectable": True,
            "preview": preview,
            "reason": None,
        }
        for path, preview in ((_COLOR, None), (_DEPTH, "Distance as grayscale"))
    ]


def _unselectable_output() -> dict:
    """Describe a listed output that clients cannot display, as ``RenderProductSource.describe_render_vars`` does."""
    return {
        **_outputs(_COLOR)[0],
        "path": "/Render/Product/Camera3dPositionSD",
        "name": "Camera3dPositionSD",
        "source_name": "Camera3dPositionSD",
        "active": False,
        "selectable": False,
        "reason": "float3 output has no color preview",
    }


def test_describe_lists_outputs_and_keeps_previewed_outputs_off_native_images() -> None:
    """A product with several outputs lists them; an output that needs a preview is delivered as images."""
    frames, source, session = _frames()
    session.role = SimpleNamespace(may_author=True)
    frames._gpu.describe = lambda owner, pane_id: {"id": "gpu"}
    active = [_COLOR]
    frames.register_outputs("source", lambda: _outputs(active[0]), lambda path: None, lambda frame: frame.pixels)
    presentation = frames.describe(session, source.pane)["presentation"]
    assert presentation["outputs"] == _outputs(_COLOR)
    assert presentation["gpu_view"] == {"id": "gpu"}
    active[0] = _DEPTH
    presentation = frames.describe(session, source.pane)["presentation"]
    assert presentation["outputs"] == _outputs(_DEPTH)
    assert "gpu_view" not in presentation
    # A single output needs no menu.
    frames.register_outputs("source", lambda: _outputs(_COLOR)[:1], lambda path: None, lambda frame: frame.pixels)
    assert "outputs" not in frames.describe(session, source.pane)["presentation"]
    frames.close()


def test_output_route_switches_on_the_producer_and_redelivers_the_new_output() -> None:
    """A switch runs on the producer, requests a render, and drops frames whose identity the new output repeats."""
    frames, source, session = _frames()
    frames._on_submit = frames.update
    encoded = _count_encodes(frames)
    active = [_COLOR]
    selected = []
    closed = [False]
    position = _unselectable_output()
    # Listed as selectable, but `select` refuses it; the callback contract allows that, for a listing that changes.
    stale = {**_outputs(_COLOR)[0], "path": "/Render/Product/NormalSD", "name": "NormalSD", "source_name": "NormalSD"}
    stale["active"] = False

    def select(path: str) -> None:
        if closed[0]:
            raise RuntimeError("Viewport is closed")
        if path == stale["path"]:
            raise ValueError(f"{path} is not an output of the product")
        selected.append(threading.get_ident())
        active[0] = path

    # Depth previews as a constant image, so its encoding is distinguishable from color.
    frames.register_outputs(
        "source",
        lambda: [*_outputs(active[0]), position, stale],
        select,
        lambda frame: frame.pixels * 0 + (7 if active[0] == _DEPTH else 1),
    )
    frames.start()
    try:
        _wait_frame(frames, 1)
        assert encoded == [1]
        frames.observe_publications({"source": (1, 1)})
        assert not frames.needs_render
        result = frames._output(_route_request(session, method="POST", body={"render_var": _DEPTH}))
        assert result == {"outputs": [*_outputs(_DEPTH), position, stale]}
        assert selected == [threading.get_ident()] and frames.needs_render
        # Every output of a product publishes at the same ordinals, so the same identity is encoded again.
        deadline = time.monotonic() + 2
        while encoded[-1] != 7:
            assert time.monotonic() < deadline, "the new output was not delivered"
            time.sleep(0.001)
        for body in (
            {"render_var": "/Render/Product/Missing"},
            {"render_var": 3},
            {"render_var": position["path"]},
            {"render_var": stale["path"]},
        ):
            with pytest.raises(ServiceError) as failure:
                frames._output(_route_request(session, method="POST", body=body))
            assert (failure.value.status, failure.value.code) == (HTTPStatus.BAD_REQUEST, "bad_output")
            # A refused switch must not leave the source marked as switching, which would stop all caching.
            assert "source" not in frames._switching
        closed[0] = True
        with pytest.raises(RuntimeError, match="closed"):
            frames._output(_route_request(session, method="POST", body={"render_var": _COLOR}))
        assert "source" not in frames._switching
        source.pane = {**source.pane, "source": "other"}
        with pytest.raises(ServiceError) as failure:
            frames._output(_route_request(session, method="POST", body={"render_var": _COLOR}))
        assert failure.value.code == "no_outputs"
    finally:
        frames.close()


def test_switching_the_output_of_another_source_asks_for_no_render() -> None:
    """Switching a source the producer does not render neither waits for a render nor refills frame requests."""
    frames, source, session = _frames(("scene", "drawn"), render_sources=("scene",))
    frames._on_submit = frames.update
    source.pane = {**source.pane, "source": "drawn"}
    active = [_COLOR]

    def select(path: str) -> None:
        active[0] = path

    frames.register_outputs("drawn", lambda: _outputs(active[0]), select, lambda frame: frame.pixels)
    frames.start()
    try:
        frames.update()
        # Drain the scene's render request and both frame credits.
        frames.request_frame()
        for capture in (1, 2):
            frames.observe_publications({"scene": (1, capture)})
        assert not frames.needs_render and not frames.frame_requested
        result = frames._output(_route_request(session, method="POST", body={"render_var": _DEPTH}))
        assert result == {"outputs": _outputs(_DEPTH)} and active == [_DEPTH]
        assert not frames.needs_render and not frames.frame_requested
    finally:
        frames.close()


@pytest.mark.parametrize("direction", ["color-to-depth", "depth-to-color"])
def test_delivery_skips_a_frame_read_across_an_output_switch(direction: str) -> None:
    """A frame read before a switch matches neither output and is skipped, whichever way the switch goes.

    Args:
        direction: Switch made while the frame is in flight; a depth frame reaching color conversion is not color.
    """
    frames, source, _ = _frames()
    encoded = _count_encodes(frames)
    switching = [True]

    def preview(frame: Any) -> Any:
        if switching[0]:
            # The producer switches output while this frame is being delivered.
            switching[0] = False
            frames._forget_output("source")
            if direction == "color-to-depth":
                raise ValueError("frame shape does not match the output")
            return np.zeros((2, 2, 1), dtype=np.float32)
        return frame.pixels

    frames.register_outputs("source", lambda: _outputs(_DEPTH), lambda path: None, preview)
    frames.start()
    try:
        _wait_frame(frames, 1)
        frames.check_error()
        assert encoded == [1]
    finally:
        frames.close()


def test_a_malformed_frame_without_a_switch_stays_fatal() -> None:
    """Only a switch excuses a frame that does not convert to color."""
    frames, _, _ = _frames()
    _count_encodes(frames)
    frames.register_outputs(
        "source", lambda: _outputs(_COLOR), lambda path: None, lambda frame: np.zeros((2, 2, 1), dtype=np.float32)
    )
    frames.start()
    try:
        deadline = time.monotonic() + 2
        while frames._failure is None:
            assert time.monotonic() < deadline, "the malformed frame was not reported"
            time.sleep(0.001)
        with pytest.raises(RuntimeError, match="delivery failed"):
            frames.check_error()
    finally:
        frames._failure = None
        frames.close()


def test_outputs_are_offered_to_authors_and_previewed_outputs_never_use_native_images() -> None:
    """Observers see no menu, and a previewed active output closes native presentation even for an open slot."""
    frames, source, session = _frames()
    session.role = SimpleNamespace(may_author=False)
    active = [_COLOR]
    frames.register_outputs("source", lambda: _outputs(active[0]), lambda path: None, lambda frame: frame.pixels)
    assert "outputs" not in frames.describe(session, source.pane)["presentation"]
    assert not frames.needs_preview("source")
    active[0] = _DEPTH
    assert frames.needs_preview("source") and not frames.needs_preview("other")
    slot = frames._gpu.describe("owner", "pane")
    frames._gpu.update([(session, source.pane)])
    assert frames._gpu._visible_pane(slot) is None
    active[0] = _COLOR
    assert frames._gpu._visible_pane(slot) == ("owner", "pane")
    frames.close()


def test_a_native_pane_gets_images_until_its_client_sees_a_previewed_output() -> None:
    """A native pane switched to depth gets images before its client polls the descriptor that drops native frames."""
    frames, _, _ = _frames()
    frames._gpu.uses_gpu = lambda key: True
    encoded = _count_encodes(frames)
    active = [_COLOR]
    frames.register_outputs(
        "source", lambda: _outputs(active[0]), lambda path: None, lambda frame: frame.pixels * 0 + 7
    )
    try:
        # A native consumer reads color itself, so control never wakes image delivery for it and none is encoded.
        frames.update()
        frames._wake.clear()
        frames.update()
        assert not frames._wake.is_set()
        _deliver_once(frames)
        assert encoded == []
        # Native reads refuse a previewed output, so control wakes delivery and the pane gets images instead of nothing.
        active[0] = _DEPTH
        frames.update()
        assert frames._wake.is_set()
        _deliver_once(frames)
        assert encoded == [7]
        # Back on color, the native consumer reads frames again and no more images are encoded.
        active[0] = _COLOR
        frames._requested.add(("owner", "pane"))
        frames._wake.clear()
        frames.update()
        assert not frames._wake.is_set()
        _deliver_once(frames)
        assert encoded == [7]
    finally:
        frames.close()


def test_delivery_during_a_switch_neither_fails_nor_caches_the_previous_output() -> None:
    """A frame read while a switch runs, after the viewport already reports the new output, is skipped."""
    frames, source, session = _frames()
    frames._on_submit = frames.update
    encoded = _count_encodes(frames)
    active = [_COLOR]

    def preview(frame: Any) -> Any:
        # The source still publishes color frames, which do not match a depth preview.
        if active[0] == _DEPTH:
            raise ValueError("frame does not match the active output")
        return frame.pixels

    def select(path: str) -> None:
        # The viewport reports the new output before its subscriptions finish switching, and delivery runs meanwhile.
        active[0] = path
        # The mismatched frame is skipped and reported as still pending, rather than failing delivery.
        assert _deliver_once(frames)
        with frames._lock:
            assert ("owner", "pane") not in frames._frames

    frames.register_outputs("source", lambda: _outputs(active[0]), select, preview)
    try:
        assert not _deliver_once(frames)
        assert encoded == [1]
        frames._output(_route_request(session, method="POST", body={"render_var": _DEPTH}))
        frames.check_error()
        assert encoded == [1]
    finally:
        frames.close()


def test_a_frame_of_the_previous_output_is_not_cached_after_a_switch() -> None:
    """A frame read before a switch and converted while it completes is dropped, not cached for the new output."""
    frames, _, session = _frames()
    frames._on_submit = frames.update
    _count_encodes(frames)
    active = [_COLOR]
    switching = [True]

    def preview(frame: Any) -> Any:
        if switching[0]:
            # The whole switch runs while this frame of the previous output is being converted.
            switching[0] = False
            frames._output(_route_request(session, method="POST", body={"render_var": _DEPTH}))
        return frame.pixels

    frames.register_outputs("source", lambda: _outputs(active[0]), lambda path: active.__setitem__(0, path), preview)
    try:
        _deliver_once(frames)
        frames.check_error()
        with frames._lock:
            assert ("owner", "pane") not in frames._frames
            assert "source" not in frames._encoded
    finally:
        frames.close()


def test_a_frame_read_while_a_switch_runs_is_not_cached() -> None:
    """Delivery during a switch may convert a frame of either output, so it caches none until the switch ends."""
    frames, _, session = _frames()
    frames._on_submit = frames.update
    _count_encodes(frames)
    active = [_COLOR]
    cached = []

    def select(path: str) -> None:
        active[0] = path
        # Both outputs have the same shape here, so conversion succeeds and only the switch guard can refuse it.
        _deliver_once(frames)
        with frames._lock:
            cached.append(("owner", "pane") in frames._frames)

    frames.register_outputs("source", lambda: _outputs(active[0]), select, lambda frame: frame.pixels)
    try:
        _deliver_once(frames)
        frames._output(_route_request(session, method="POST", body={"render_var": _DEPTH}))
        frames.check_error()
        assert cached == [False]
    finally:
        frames.close()


@pytest.mark.parametrize("render_var", ["/Render/Product/Missing", "/Render/Product/Camera3dPositionSD"])
def test_a_refused_output_keeps_cached_frames(render_var: str) -> None:
    """An output that is unknown or cannot be displayed is refused without dropping the panes' cached frames.

    Args:
        render_var: An output the source does not list, or one it lists but clients cannot display.
    """
    frames, _, session = _frames()
    frames._on_submit = frames.update
    _count_encodes(frames)
    selected = []
    position = _unselectable_output()
    frames.register_outputs(
        "source", lambda: [*_outputs(_COLOR), position], selected.append, lambda frame: frame.pixels
    )
    try:
        _deliver_once(frames)
        with frames._lock:
            cached = frames._frames.get(("owner", "pane"))
            encoded = frames._encoded.get("source")
            epochs = dict(frames._output_epochs)
        assert cached is not None and encoded is not None
        with pytest.raises(ServiceError) as failure:
            frames._output(_route_request(session, method="POST", body={"render_var": render_var}))
        assert failure.value.code == "bad_output" and selected == []
        with frames._lock:
            assert frames._frames.get(("owner", "pane")) is cached
            assert frames._encoded.get("source") is encoded
            assert frames._output_epochs == epochs
    finally:
        frames.close()
