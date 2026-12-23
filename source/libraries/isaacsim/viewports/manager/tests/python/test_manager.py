# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Heterogeneous output lifetimes and visualizer authoring, without a GPU or optional SDK."""

from __future__ import annotations

import threading
import time
from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.manager import (
    DepthAttachment,
    ResourceNotFound,
    ViewportFrame,
    ViewportManager,
    ViewportPermissionError,
    ViewportSource,
)


class Backend:
    """Test double for Backend."""

    def __init__(self) -> None:
        self.closed = threading.Event()
        self.demands: list[dict[str, Any]] = []
        self.objects: dict[str, Any] = {}

    def describe(self) -> dict[str, Any]:
        """Provide describe behavior for the test.

        Returns:
            Presentation metadata describing the supported client surface.
        """
        return {"type": "embedded", "url": "http://127.0.0.1:8080"}

    def set_demand(self, **demand: Any) -> None:
        """Provide set demand behavior for the test.

        Args:
            **demand: Requested output demand, or None to release the subscription.
        """
        self.demands.append(demand)

    def replace_scene(self, objects: dict[str, Any]) -> None:
        """Provide replace scene behavior for the test.

        Args:
            objects: Complete debug scene keyed by stable object identifiers.
        """
        self.objects = objects

    def close(self) -> None:
        """Provide close behavior for the test."""
        self.closed.set()


def ready(manager: ViewportManager, viewport_id: str, owner: str = "client") -> dict[str, Any]:
    """Provide ready behavior for the test.

    Args:
        manager: Manager receiving the registered viewport sources.
        viewport_id: Pane identifier; None generates one for a new subscription.
        owner: Session identifier owning the interaction.

    Returns:
        Value supplied by the test fixture.
    """
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        state = manager.state(viewport_id, owner=owner)
        if state["phase"] != "starting":
            return state
        time.sleep(0.005)
    pytest.fail("The provider did not finish starting")


def test_shared_output_closes_only_after_last_consumer_and_aggregates_demand() -> None:
    """Verify shared output closes only after last consumer and aggregates demand."""
    manager = ViewportManager()
    backend = Backend()
    starts = []

    def connect() -> Backend:
        starts.append(True)
        return backend

    manager.register(ViewportSource("debug", "Debug", "viser", connect))
    a = manager.open("debug", owner="client")["id"]
    b = manager.open("debug", owner="other")["id"]
    assert ready(manager, a)["phase"] == "ready"
    manager.update(a, owner="client", visible=True, width=1600, height=400)
    manager.update(b, owner="other", visible=True, width=800, height=900)
    deadline = time.monotonic() + 3
    while backend.demands[-1] != {"visible": True, "width": 800, "height": 900}:
        assert time.monotonic() < deadline
        time.sleep(0.005)
    manager.close(a, owner="client")
    assert not backend.closed.is_set() and len(starts) == 1
    assert manager.states(owner="client") == []
    assert len(manager.states(owner="other")) == 1
    manager.close(b, owner="other")
    assert backend.closed.wait(3)
    manager.stop()


def test_close_while_starting_releases_late_result_without_blocking_other_sources() -> None:
    """Verify close while starting releases late result without blocking other sources."""
    manager = ViewportManager()
    entered, release = threading.Event(), threading.Event()
    slow, fast = Backend(), Backend()

    def connect() -> Backend:
        entered.set()
        assert release.wait(3)
        return slow

    manager.register(ViewportSource("slow", "Slow", "lite.gl", connect))
    manager.register(ViewportSource("fast", "Fast", "viser", lambda: fast))
    a = manager.open("slow", owner="client")["id"]
    assert entered.wait(3)
    b = manager.open("fast", owner="client")["id"]
    assert ready(manager, b)["phase"] == "ready"
    manager.close(a, owner="client")
    release.set()
    assert slow.closed.wait(3)
    manager.stop()
    assert fast.closed.wait(3)


def test_failure_isolated_and_owner_checks_and_idempotent_retries() -> None:
    """Verify failure isolated and owner checks and idempotent retries."""
    manager = ViewportManager()

    def fail() -> Backend:
        raise RuntimeError("No renderer")

    manager.register(ViewportSource("bad", "Bad", "custom", fail))
    first = manager.open("bad", owner="client", viewport_id="retry")
    assert manager.open("bad", owner="client", viewport_id="retry")["id"] == first["id"]
    state = ready(manager, "retry")
    assert state["phase"] == "failed" and "No renderer" in state["error"]
    with pytest.raises(PermissionError):
        manager.close("retry", owner="other")
    with pytest.raises(ValueError):
        manager.unregister("bad")
    manager.close("retry", owner="client")
    manager.close("retry", owner="client")
    manager.unregister("bad")
    manager.stop()
    with pytest.raises(RuntimeError):
        manager.open("bad", owner="client")


def test_subscription_checks_do_not_renew_an_idle_pane() -> None:
    """Background checks preserve the idle deadline, including for hidden panes."""
    manager = ViewportManager()
    try:
        manager.register(ViewportSource("test", "Test", "image", Backend))
        idle = manager.open("test", owner="client")["id"]
        manager.update(idle, owner="client", visible=False, width=100, height=100)
        # The native lease uses a steady clock independent of Python's time functions.
        time.sleep(0.3)
        assert manager.has_subscription(idle, owner="client", source_id="test")
        manager.expire(idle_seconds=0.2)
        assert not manager.has_subscription(idle, owner="client", source_id="test")
    finally:
        manager.stop()


def test_abandoned_client_lease_releases_output(monkeypatch: pytest.MonkeyPatch) -> None:
    """Verify abandoned client lease releases output.

    Args:
        monkeypatch: Fixture for isolated dependency overrides.
    """
    manager = ViewportManager()
    backend = Backend()
    manager.register(ViewportSource("test", "Test", "image", lambda: backend))
    pane = manager.open("test", owner="gone")["id"]
    assert ready(manager, pane, "gone")["phase"] == "ready"
    # Renew and expire in the same clock tick, as can happen on Windows.
    monkeypatch.setattr(time, "monotonic", lambda: 100.0)
    manager.state(pane, owner="gone")
    manager.expire(idle_seconds=0)
    assert manager.states(owner="gone") == []
    assert backend.closed.wait(3)
    manager.stop()


def test_capture_identity_changes_when_a_source_reconnects() -> None:
    """Scope repeated sequences to both connection and producer lifetimes."""
    from isaacsim.viewports.adapters import RendererOutput
    from isaacsim.viewports.manager import DepthAttachment, ViewportFrame

    frame = ViewportFrame(None, 1, depth=DepthAttachment(None, "", 0, 1))
    manager = ViewportManager()
    manager.register(ViewportSource("camera", "Camera", "test", lambda: RendererOutput(lambda: frame)))
    try:
        first = manager.open("camera", owner="client")["id"]
        ready(manager, first)
        before = manager.read_frame(first, owner="client")
        frame = ViewportFrame(None, 1, generation=5, depth=DepthAttachment(None, "", 5, 1))
        replaced = manager.read_frame(first, owner="client")
        assert replaced.generation > before.generation
        assert replaced.depth.generation == replaced.generation
        assert manager.read_frame(first, owner="client").generation == replaced.generation
        manager.close(first, owner="client")
        second = manager.open("camera", owner="client")["id"]
        ready(manager, second)
        after = manager.read_frame(second, owner="client")
        assert before.source == after.source == "camera"
        assert before.frame_id == after.frame_id == 1
        assert replaced.generation < after.generation
        assert after.depth.generation == after.generation
    finally:
        manager.stop()


@pytest.mark.parametrize("timeout", [-1.0, float("nan"), float("inf"), 1e30])
def test_shutdown_rejects_unrepresentable_timeout(timeout: float) -> None:
    """Reject values that cannot safely convert to the native wait duration.

    Args:
        timeout: Invalid duration supplied through the Python binding.
    """
    manager = ViewportManager()
    manager.stop()
    try:
        with pytest.raises(ValueError, match="Timeout"):
            manager.wait_stopped(timeout)
    finally:
        assert manager.wait_stopped(5)


class PickingBackend(Backend):
    """A visualizer source with object IDs that are not USD paths."""

    def picking_capabilities(self) -> dict[str, bool]:
        """Advertise native point interaction.

        Returns:
            Supported picking operations and capture guarantees.
        """
        return {"point": True, "region": False, "multiple_hits": False, "exact_capture": False}

    def pick(self, request: dict[str, Any]) -> dict[str, Any]:
        """Return a source-owned object, without requiring a rendering engine.

        Args:
            request: Source-relative picking request.

        Returns:
            Matching source-owned object identifiers.
        """
        return {"hits": [{"object_id": "debug-marker"}] if request["x"] < 0.5 else []}


def test_picking_routes_to_source_and_enforces_owner() -> None:
    """Picking is source-independent and cannot use another client's viewport lease."""
    manager = ViewportManager()
    backend = PickingBackend()
    manager.register(ViewportSource("debug", "Debug", "custom-visualizer", lambda: backend))
    viewport = manager.open("debug", owner="client")["id"]
    try:
        assert ready(manager, viewport)["phase"] == "ready"
        assert manager.picking_capabilities(viewport, owner="client")["point"]
        assert manager.pick(viewport, owner="client", request={"x": 0.2, "y": 0.3}) == {
            "hits": [{"object_id": "debug-marker"}]
        }
        assert manager.pick(viewport, owner="client", request={"x": 0.8, "y": 0.3}) == {"hits": []}
        with pytest.raises(PermissionError):
            manager.pick(viewport, owner="other", request={"x": 0.2, "y": 0.3})
        for request in [
            {"x": -1, "y": 0.3},
            {"x": 0.2},
            {"x": 0.2, "y": 0.3, "maximum_hits": 0},
            {"left": 0.1, "top": 0.1, "right": 0.2, "bottom": 0.2},
            {"x": 0.2, "y": 0.3, "capture": {"sequence": 1}},
        ]:
            with pytest.raises(ValueError):
                manager.pick(viewport, owner="client", request=request)
        manager.close(viewport, owner="client")
        with pytest.raises(KeyError):
            manager.pick(viewport, owner="client", request={"x": 0.2, "y": 0.3})
    finally:
        manager.stop()


def test_pick_translates_managed_capture_identity_back_to_the_provider() -> None:
    """Preserve the producer's identity when the manager renames a displayed frame."""
    from isaacsim.viewports.manager import ViewportFrame

    class CapturedBackend(PickingBackend):
        def read_frame(self) -> ViewportFrame:
            return ViewportFrame(None, 7, source="producer", generation=42)

        def picking_capabilities(self) -> dict[str, bool]:
            return {**super().picking_capabilities(), "exact_capture": True}

        def pick(self, request: dict[str, Any]) -> dict[str, Any]:
            assert request["capture"] == {"source": "producer", "generation": "42", "sequence": "7"}
            return super().pick(request)

    manager = ViewportManager()
    backend = CapturedBackend()
    manager.register(ViewportSource("debug", "Debug", "test", lambda: backend))
    viewport = manager.open("debug", owner="client")["id"]
    try:
        assert ready(manager, viewport)["phase"] == "ready"
        frame = manager.read_frame(viewport, owner="client")
        request = {
            "x": 0.2,
            "y": 0.3,
            "capture": {"source": frame.source, "generation": str(frame.generation), "sequence": "7"},
        }
        assert manager.pick(viewport, owner="client", request=request)["hits"]
        assert request["capture"]["source"] == "debug"
        with pytest.raises(ValueError, match="source must be a string"):
            manager.pick(viewport, owner="client", request={**request, "capture": {"source": 1}})
        request["capture"]["generation"] = "0"
        with pytest.raises(ValueError, match="obsolete"):
            manager.pick(viewport, owner="client", request=request)
    finally:
        manager.stop()


def test_close_during_a_frame_read_discards_the_late_frame_and_drains() -> None:
    """A closed pane cannot receive a frame that was already in flight."""
    from concurrent.futures import ThreadPoolExecutor

    from isaacsim.viewports.manager import ViewportFrame

    entered, release = threading.Event(), threading.Event()

    class SlowBackend(Backend):
        def read_frame(self) -> ViewportFrame:
            entered.set()
            assert release.wait(3)
            return ViewportFrame(None, 1)

    manager = ViewportManager()
    backend = SlowBackend()
    manager.register(ViewportSource("slow", "Slow", "test", lambda: backend))
    pane = manager.open("slow", owner="client")["id"]
    try:
        assert ready(manager, pane)["phase"] == "ready"
        with ThreadPoolExecutor(max_workers=1) as pool:
            reading = pool.submit(manager.read_frame, pane, owner="client")
            assert entered.wait(3)
            manager.close(pane, owner="client")
            release.set()
            with pytest.raises(KeyError):
                reading.result(timeout=3)
        assert backend.closed.wait(3)
    finally:
        release.set()
        manager.stop()
        assert manager.wait_stopped()


def test_wrong_argument_types_raise_type_error_and_ranges_raise_value_error() -> None:
    """A wrong type is a TypeError; a value of the right type outside its range is a ValueError."""
    manager = ViewportManager()
    try:
        with pytest.raises(TypeError, match="callable"):
            manager.register(ViewportSource("bad", "Bad", "test", None))  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="requires a connect"):
            manager.register(5)  # type: ignore[arg-type]

        class Unlabeled:
            source_id, provider, capabilities, clock = "bad", "test", (), None
            connect = Backend

            @property
            def label(self) -> str:
                raise LookupError("label store unavailable")

        with pytest.raises(LookupError, match="label store"):
            manager.register(Unlabeled())  # type: ignore[arg-type]
        del Unlabeled.label
        with pytest.raises(TypeError, match="requires a label"):
            manager.register(Unlabeled())  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="source_id"):
            manager.register(ViewportSource(123, "Bad", "test", Backend))  # type: ignore[arg-type]
        with pytest.raises(TypeError, match="clock"):
            manager.register(ViewportSource("bad", "Bad", "test", Backend, (), 5))  # type: ignore[arg-type]
        manager.register(ViewportSource("test", "Test", "image", Backend))
        pane = manager.open("test", owner="client")["id"]
        for arguments in (
            {"visible": 1, "width": 4, "height": 4},
            {"visible": True, "width": 4.0, "height": 4},
            {"visible": True, "width": 4, "height": True},
            {"visible": True, "width": "4", "height": 4},
        ):
            with pytest.raises(TypeError):
                manager.update(pane, owner="client", **arguments)
        for width in (0, 8193, 2**80, np.int64(-1)):
            with pytest.raises(ValueError, match=r"width must be in \[1, 8192\]"):
                manager.update(pane, owner="client", visible=True, width=width, height=4)
        with pytest.raises(ValueError, match=r"height must be in \[1, 8192\]"):
            manager.update(pane, owner="client", visible=True, width=4, height=8193)
        # Any integer type is accepted, such as a NumPy integer.
        state = manager.update(pane, owner="client", visible=True, width=np.int64(8192), height=np.uint16(3))
        assert (state["width"], state["height"]) == (8192, 3)
        for value in (True, "1", None):
            with pytest.raises(TypeError, match="idle_seconds"):
                manager.expire(idle_seconds=value)  # type: ignore[arg-type]
            with pytest.raises(TypeError, match="timeout"):
                manager.wait_stopped(value)  # type: ignore[arg-type]
        # An integer too large for a double is out of range, not an overflow error.
        for value in (-1, 2**2000, float("nan")):
            with pytest.raises(ValueError):
                manager.expire(idle_seconds=value)
            with pytest.raises(ValueError):
                manager.wait_stopped(value)
        manager.expire(idle_seconds=np.float32(60))
        assert manager.state(pane, owner="client")["id"] == pane
    finally:
        manager.stop()


def test_errors_use_the_exported_exception_types() -> None:
    """Unknown identifiers and other owners raise the exported KeyError and PermissionError subclasses."""
    manager = ViewportManager()
    try:
        manager.register(ViewportSource("test", "Test", "image", Backend, ("pick",), "sim"))
        assert manager.sources() == [
            {"id": "test", "label": "Test", "provider": "image", "capabilities": ["pick"], "clock": "sim"}
        ]
        with pytest.raises(ResourceNotFound, match="Unknown viewport 'missing'"):
            manager.state("missing", owner="client")
        with pytest.raises(KeyError, match="Unknown source 'missing'"):
            manager.unregister("missing")
        pane = manager.open("test", owner="client")["id"]
        with pytest.raises(ViewportPermissionError, match="another owner"):
            manager.state(pane, owner="other")
        assert manager.is_visible("test")
        manager.update(pane, owner="client", visible=False, width=4, height=4)
        assert not manager.is_visible("test")
    finally:
        manager.stop()


def test_connection_without_read_frame_and_invalid_pick_requests() -> None:
    """A connection without frames refuses reads; a request that is not JSON is a TypeError."""
    manager = ViewportManager()
    try:
        manager.register(ViewportSource("debug", "Debug", "test", PickingBackend))
        pane = manager.open("debug", owner="client")["id"]
        assert ready(manager, pane)["phase"] == "ready"
        with pytest.raises(RuntimeError, match="image frames"):
            manager.read_frame(pane, owner="client")
        with pytest.raises(TypeError):
            manager.pick(pane, owner="client", request={"x": float("nan"), "y": 0.5})
        # A lone surrogate serializes but is not valid JSON text.
        with pytest.raises(TypeError):
            manager.pick(pane, owner="client", request={"x": 0.5, "y": 0.5, "capture": "\ud800"})
    finally:
        manager.stop()


def test_optional_method_getter_errors_propagate() -> None:
    """Only a missing attribute selects the default; an exception raised by a property getter propagates."""

    class Faulty(PickingBackend):
        mode = "pick"

        @property
        def read_frame(self) -> Any:
            raise LookupError("frame store unavailable")

        @property
        def picking_capabilities(self) -> Any:
            if Faulty.mode == "capabilities":
                raise LookupError("capability store unavailable")
            return super().picking_capabilities

        @property
        def pick(self) -> Any:
            raise LookupError("pick store unavailable")

    manager = ViewportManager()
    try:
        manager.register(ViewportSource("faulty", "Faulty", "test", Faulty))
        pane = manager.open("faulty", owner="client")["id"]
        assert ready(manager, pane)["phase"] == "ready"
        with pytest.raises(RuntimeError, match="frame store unavailable"):
            manager.read_frame(pane, owner="client")
        with pytest.raises(LookupError, match="pick store unavailable"):
            manager.pick(pane, owner="client", request={"x": 0.25, "y": 0.5})
        Faulty.mode = "capabilities"
        with pytest.raises(RuntimeError, match="capability store unavailable"):
            manager.picking_capabilities(pane, owner="client")
    finally:
        manager.stop()


def test_relayed_frames_keep_storage_without_pixels_or_strides() -> None:
    """A relayed frame without pixels keeps the producer texture; pixels without strides are imported as is."""

    class Texture:
        """Producer texture owner."""

        texture_info = {"type": "test-texture"}

        def retire_texture(self) -> None:
            """Retire nothing."""

    class Strideless:
        """An array-interface exporter whose strides attribute is None."""

        strides = None

        def __init__(self, array: np.ndarray) -> None:
            self.array = array
            self.shape = array.shape
            self.__array_interface__ = array.__array_interface__

        def __dlpack__(self, *args: Any, **kwargs: Any) -> Any:
            return self.array.__dlpack__(*args, **kwargs)

        def __dlpack_device__(self) -> tuple[int, int]:
            return self.array.__dlpack_device__()

    frames: dict[str, Any] = {}

    class RelayBackend(Backend):
        def __init__(self, name: str) -> None:
            super().__init__()
            self.name = name

        def read_frame(self) -> ViewportFrame:
            return frames[self.name]

    manager = ViewportManager()
    try:
        frames["first"] = ViewportFrame(None, 1, owner=Texture())
        for name in ("first", "relay", "strideless"):
            manager.register(ViewportSource(name, name, "test", lambda name=name: RelayBackend(name)))
        first = manager.open("first", owner="client")["id"]
        assert ready(manager, first)["phase"] == "ready"
        frames["relay"] = manager.read_frame(first, owner="client")
        relay = manager.open("relay", owner="client")["id"]
        assert ready(manager, relay)["phase"] == "ready"
        relayed = manager.read_frame(relay, owner="client")
        assert relayed.pixels is None
        assert relayed.owner.texture_info == {"type": "test-texture"}

        pixels = np.arange(16, dtype=np.uint8).reshape(2, 2, 4)
        frames["strideless"] = ViewportFrame(Strideless(pixels), 1)
        strideless = manager.open("strideless", owner="client")["id"]
        assert ready(manager, strideless)["phase"] == "ready"
        assert np.array_equal(manager.read_frame(strideless, owner="client").read_pixels(), pixels)
    finally:
        manager.stop()


def test_native_frame_lease_exposes_the_producer_texture() -> None:
    """A frame whose owner exports a texture keeps that texture through the manager."""

    class Texture:
        """Producer texture owner."""

        texture_info = {"type": "test-texture"}
        retired = 0

        def retire_texture(self) -> None:
            """Count retirements."""
            Texture.retired += 1

    class TextureBackend(Backend):
        def read_frame(self) -> ViewportFrame:
            return ViewportFrame(None, 1, owner=Texture())

    manager = ViewportManager()
    try:
        manager.register(ViewportSource("texture", "Texture", "test", TextureBackend))
        pane = manager.open("texture", owner="client")["id"]
        assert ready(manager, pane)["phase"] == "ready"
        lease = manager.read_frame(pane, owner="client").owner
        assert lease.texture_info == {"type": "test-texture"}
        lease.retire_texture()
        assert Texture.retired == 1
        assert manager.read_frame(pane, owner="client").owner.texture_info == {"type": "test-texture"}

        # A frame exported by the manager, with color and depth, keeps its native color storage through another source.
        class RelayBackend(Backend):
            def read_frame(self) -> ViewportFrame:
                return exported

        exported = ViewportFrame(
            np.zeros((2, 2, 4), np.uint8),
            1,
            owner=Texture(),
            depth=DepthAttachment(np.ones((2, 2), np.float32), "", 0, 1),
        )
        manager.register(ViewportSource("first", "First", "test", RelayBackend))
        first = manager.open("first", owner="client")["id"]
        assert ready(manager, first)["phase"] == "ready"
        exported = manager.read_frame(first, owner="client")
        manager.register(ViewportSource("relay", "Relay", "test", RelayBackend))
        relay = manager.open("relay", owner="client")["id"]
        assert ready(manager, relay)["phase"] == "ready"
        relayed = manager.read_frame(relay, owner="client")
        assert relayed.owner.texture_info == {"type": "test-texture"}
        assert np.shares_memory(relayed.depth.pixels, exported.depth.pixels)
    finally:
        manager.stop()
