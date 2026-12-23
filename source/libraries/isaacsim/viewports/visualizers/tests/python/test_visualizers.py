# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Visualizer debug scenes, edit transactions and Python backends, without a GPU or viewer SDK."""

from __future__ import annotations

import threading
import time
from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.manager import ViewportFrame, ViewportManager
from isaacsim.viewports.visualizers import VisualizerManager


class Backend:
    """Python backend that records the scenes and demand it receives."""

    def __init__(self) -> None:
        self.closed = threading.Event()
        self.demands: list[dict[str, Any]] = []
        self.objects: dict[str, Any] = {}

    def describe(self) -> dict[str, Any]:
        """Describe an embedded presentation.

        Returns:
            Presentation descriptor.
        """
        return {"type": "embedded", "url": "http://127.0.0.1:8080"}

    def set_demand(self, **demand: Any) -> None:
        """Record the requested demand.

        Args:
            **demand: Visibility and size requested by the manager.
        """
        self.demands.append(demand)

    def replace_scene(self, objects: dict[str, Any]) -> None:
        """Record the complete scene.

        Args:
            objects: Complete debug scene keyed by stable object identifiers.
        """
        self.objects = objects

    def close(self) -> None:
        """Record that the manager released the backend."""
        self.closed.set()


def ready(manager: ViewportManager, viewport_id: str, owner: str = "client") -> dict[str, Any]:
    """Wait until a viewport has finished starting.

    Args:
        manager: Manager that owns the viewport.
        viewport_id: Viewport to wait for.
        owner: Owner of the viewport.

    Returns:
        Viewport state once its phase is no longer ``"starting"``.
    """
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        state = manager.state(viewport_id, owner=owner)
        if state["phase"] != "starting":
            return state
        time.sleep(0.005)
    pytest.fail("The provider did not finish starting")


def test_visualizer_debug_previews_cancel_and_commit_are_distinct() -> None:
    """Keep previews private until a commit, and let cancel discard them."""
    viewports = ViewportManager()
    manager = VisualizerManager(viewports)
    backend = Backend()
    source = manager.register("debug", lambda: backend, label="Debug", provider="viser")
    manager.put_object("debug", "marker", {"kind": "point", "value": [0, 0, 0]})
    pane = viewports.open(source, owner="client")["id"]
    assert ready(viewports, pane)["phase"] == "ready"
    edit = manager.begin_edit("debug", "marker", owner="client")
    manager.update_edit("debug", edit, [1, 2, 3], owner="client")
    assert backend.objects["marker"]["value"] == [0, 0, 0]
    manager.cancel_edit("debug", edit, owner="client")
    edit = manager.begin_edit("debug", "marker", owner="client")
    manager.update_edit("debug", edit, [1, 2, 3], owner="client")
    assert manager.commit_edit("debug", edit, owner="client")["target"] == "debug"
    assert backend.objects["marker"]["value"] == [1, 2, 3]
    viewports.stop()
    assert backend.closed.wait(3)


def test_scene_edits_are_authoritative_generation_checked_and_single_submission() -> None:
    """Write bound edits once through the scene writer, with the generation in which they began."""
    viewports = ViewportManager()
    generation = [1]
    writes = []

    def write(path: str, attribute: str, value: Any, epoch: int) -> dict[str, Any]:
        writes.append((path, attribute, value, epoch))
        return {"applied": True}

    manager = VisualizerManager(viewports, generation=lambda: generation[0], write_property=write)
    manager.register("debug", Backend, label="Debug", provider="viser")
    manager.put_object("debug", "cube", {"value": [0, 0, 0]})
    manager.bind_property("debug", "cube", path="/World/Cube", attribute="xformOp:translate")
    edit = manager.begin_edit("debug", "cube", owner="client")
    with pytest.raises(PermissionError):
        manager.update_edit("debug", edit, [1, 0, 0], owner="other")
    manager.update_edit("debug", edit, [1, 0, 0], owner="client")
    assert writes == []
    manager.commit_edit("debug", edit, owner="client")
    assert writes == [("/World/Cube", "xformOp:translate", [1, 0, 0], 1)]
    with pytest.raises(KeyError):
        manager.commit_edit("debug", edit, owner="client")
    edit = manager.begin_edit("debug", "cube", owner="client")
    generation[0] += 1
    with pytest.raises(ValueError, match="changed"):
        manager.commit_edit("debug", edit, owner="client")
    manager.cancel_edit("debug", edit, owner="client")
    with pytest.raises(ValueError, match="rebind"):
        manager.begin_edit("debug", "cube", owner="client")
    viewports.stop()


def test_concurrent_commits_conflict_and_rejected_writes_do_not_update_debug_scene() -> None:
    """Reject a second commit on a changed object, and keep a rejected write out of the debug scene."""
    manager = VisualizerManager(ViewportManager(), write_property=lambda *args: {"applied": False})
    manager.register("test", Backend, label="Test", provider="custom")
    manager.put_object("test", "object", {"value": 0})
    a = manager.begin_edit("test", "object", owner="a")
    b = manager.begin_edit("test", "object", owner="b")
    manager.update_edit("test", a, 1, owner="a")
    manager.commit_edit("test", a, owner="a")
    with pytest.raises(ValueError, match="changed"):
        manager.commit_edit("test", b, owner="b")
    manager.bind_property("test", "object", path="/Cube", attribute="value")
    c = manager.begin_edit("test", "object", owner="a")
    manager.update_edit("test", c, 2, owner="a")
    assert not manager.commit_edit("test", c, owner="a")["applied"]
    assert manager.snapshot("test")["objects"]["object"]["value"] == 1


def test_pending_edits_are_bounded_expire_and_release_removed_objects() -> None:
    """Bound abandoned edits while preserving renewed transactions."""
    now = [0.0]
    manager = VisualizerManager(ViewportManager(), clock=lambda: now[0])
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    edits = [manager.begin_edit("debug", "marker", owner="client") for _ in range(16)]
    for edit in edits:
        manager.update_edit("debug", edit, 1, owner="client")
    with pytest.raises(ValueError, match="Too many"):
        manager.begin_edit("debug", "marker", owner="client")
    now[0] = 45
    manager.update_edit("debug", edits[0], 2, owner="client")
    now[0] = 61
    with pytest.raises(ValueError, match="expired"):
        manager.commit_edit("debug", edits[1], owner="client")
    manager.begin_edit("debug", "marker", owner="client")
    assert len(manager.previews("debug", owner="client")) == 2
    assert manager.commit_edit("debug", edits[0], owner="client")["applied"]
    manager.remove_object("debug", "marker")
    assert not manager.previews("debug", owner="client")
    manager.cancel_edit("debug", edits[0], owner="client")


def test_edit_capacity_is_bounded_across_owners() -> None:
    """Keep distinct owners from exceeding the scene's pending-edit budget."""
    manager = VisualizerManager(ViewportManager())
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    for index in range(128):
        manager.begin_edit("debug", "marker", owner=f"client-{index}")
    with pytest.raises(ValueError, match="Too many"):
        manager.begin_edit("debug", "marker", owner="another-client")


def test_unrelated_debug_updates_preserve_owner_local_previews() -> None:
    """Scope edit conflicts to the edited object and keep previews private."""
    manager = VisualizerManager(ViewportManager())
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    edit = manager.begin_edit("debug", "marker", owner="a")
    manager.update_edit("debug", edit, 4, owner="a")
    manager.put_object("debug", "line", {"value": 9})
    assert manager.previews("debug", owner="a")[edit]["value"] == 4
    assert manager.previews("debug", owner="b") == {}
    assert manager.snapshot("debug")["objects"]["marker"]["value"] == 0
    assert manager.commit_edit("debug", edit, owner="a")["applied"]


def test_host_writer_does_not_hold_the_visualizer_state_lock() -> None:
    """Allow readers and cancellation while the authoritative writer is delayed."""
    entered, release = threading.Event(), threading.Event()

    def write(*args: Any) -> dict[str, Any]:
        entered.set()
        assert release.wait(3)
        return {"applied": True}

    manager = VisualizerManager(ViewportManager(), write_property=write)
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    manager.bind_property("debug", "marker", path="/Cube", attribute="value")
    edit = manager.begin_edit("debug", "marker", owner="a")
    worker = threading.Thread(target=lambda: manager.commit_edit("debug", edit, owner="a"))
    worker.start()
    assert entered.wait(3)
    try:
        assert manager.snapshot("debug")["objects"]["marker"]["value"] == 0
        with pytest.raises(ValueError, match="in progress"):
            manager.remove_object("debug", "marker")
    finally:
        release.set()
        worker.join(3)
    assert not worker.is_alive()


def test_visualizer_picking_routes_through_the_shared_viewport_api() -> None:
    """Forward picking through both the visualizer manager and its Python adapter."""

    class PickingBackend(Backend):
        def picking_capabilities(self) -> dict[str, bool]:
            return {"point": True, "native_events": True}

        def pick(self, request: dict[str, Any]) -> dict[str, Any]:
            return {"hits": [{"object_id": "marker"}] if request["x"] < 0.5 else []}

    viewports = ViewportManager()
    visualizers = VisualizerManager(viewports)
    visualizers.register("debug", PickingBackend, label="Debug", provider="custom")
    viewport = viewports.open("visualizer:debug", owner="client")["id"]
    try:
        assert ready(viewports, viewport)["phase"] == "ready"
        assert viewports.picking_capabilities(viewport, owner="client")["native_events"]
        assert viewports.pick(viewport, owner="client", request={"x": 0.2, "y": 0.3}) == {
            "hits": [{"object_id": "marker"}]
        }
        assert viewports.pick(viewport, owner="client", request={"x": 0.8, "y": 0.3}) == {"hits": []}
    finally:
        viewports.stop()


def test_missing_visualizers_objects_and_edits_raise_key_error() -> None:
    """Report every missing visualizer, object or edit as KeyError naming the visualizer."""
    manager = VisualizerManager(ViewportManager(), write_property=lambda *args: {"applied": True})
    manager.register("first", Backend, label="First", provider="test")
    manager.register("second", Backend, label="Second", provider="test")
    manager.put_object("first", "marker", {"value": 0})
    with pytest.raises(KeyError, match="Unknown object 'marker' in visualizer 'second'"):
        manager.remove_object("second", "marker")
    with pytest.raises(KeyError, match="Unknown object"):
        manager.bind_property("second", "marker", path="/World/Marker", attribute="size")
    with pytest.raises(KeyError, match="Unknown object"):
        manager.begin_edit("second", "marker", owner="client")
    with pytest.raises(KeyError, match="Unknown edit 'missing' in visualizer 'first'"):
        manager.commit_edit("first", "missing", owner="client")
    with pytest.raises(KeyError, match="Unknown visualizer 'third'"):
        manager.snapshot("third")
    with pytest.raises(KeyError, match="Unknown visualizer 'third'"):
        manager.unregister("third")
    assert manager.snapshot("first")["objects"] == {"marker": {"value": 0}}


def test_unregister_removes_a_visualizer_and_frees_its_name() -> None:
    """Remove a visualizer without open viewports, so its name can be registered again."""
    viewports = ViewportManager()
    manager = VisualizerManager(viewports)
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.unregister(name="debug")
    with pytest.raises(KeyError):
        manager.snapshot("debug")
    assert manager.register("debug", Backend, label="Debug", provider="test") == "visualizer:debug"
    assert [source["id"] for source in viewports.sources()] == ["visualizer:debug"]


@pytest.mark.parametrize(
    "arguments",
    [{"generation": 1}, {"write_property": "writer"}, {"clock": 0.0}],
    ids=["generation", "write_property", "clock"],
)
def test_callbacks_that_are_not_callable_raise_type_error(arguments: dict[str, Any]) -> None:
    """Reject a callback that is neither callable nor None when the manager is created."""
    with pytest.raises(TypeError):
        VisualizerManager(ViewportManager(), **arguments)


@pytest.mark.parametrize("factory", [None, Backend()], ids=["none", "backend-instance"])
def test_register_rejects_a_factory_that_is_not_callable(factory: Any) -> None:
    """Raise TypeError for a factory that is not callable, and register nothing."""
    manager = VisualizerManager(ViewportManager())
    with pytest.raises(TypeError, match="(?i)callable"):
        manager.register("debug", factory, label="Debug", provider="test")
    with pytest.raises(KeyError):
        manager.snapshot("debug")


def test_invalid_objects_bindings_and_edits_are_rejected() -> None:
    """Reject invalid objects, bindings and owners with the documented exception types."""
    unbound = VisualizerManager(ViewportManager())
    unbound.register("debug", Backend, label="Debug", provider="test")
    with pytest.raises(ValueError, match="non-empty id"):
        unbound.put_object("debug", "", {"value": 0})
    with pytest.raises(ValueError, match="must be a JSON object, got array"):
        unbound.put_object("debug", "marker", [0])
    with pytest.raises(TypeError):
        unbound.put_object("debug", "marker", {"value": float("nan")})
    unbound.put_object("debug", "marker", {"value": 0})
    with pytest.raises(ValueError, match="no scene writer"):
        unbound.bind_property("debug", "marker", path="/World/Marker", attribute="size")
    with pytest.raises(ValueError, match="owner"):
        unbound.begin_edit("debug", "marker", owner="")
    edit = unbound.begin_edit("debug", "marker", owner="a")
    with pytest.raises(TypeError):
        unbound.update_edit("debug", edit, [float("inf")], owner="a")
    with pytest.raises(PermissionError, match="another owner"):
        unbound.cancel_edit("debug", edit, owner="b")

    bound = VisualizerManager(ViewportManager(), write_property=lambda *args: {"applied": True})
    bound.register("debug", Backend, label="Debug", provider="test")
    bound.put_object("debug", "marker", {"value": 0})
    with pytest.raises(ValueError, match="absolute prim path"):
        bound.bind_property("debug", "marker", path="World/Marker", attribute="size")
    with pytest.raises(ValueError, match="absolute prim path"):
        bound.bind_property("debug", "marker", path="/World/Marker", attribute="")
    bound.bind_property("debug", "marker", path="/World/Marker", attribute="size")
    with pytest.raises(ValueError, match="bound to a scene property"):
        bound.put_object("debug", "marker", {"value": 1})


def test_a_failing_writer_consumes_the_edit_and_releases_the_object() -> None:
    """Report a writer exception as RuntimeError; the edit is consumed and the object can change again."""

    def write(*args: Any) -> dict[str, Any]:
        raise LookupError("Write failed")

    manager = VisualizerManager(ViewportManager(), write_property=write)
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    manager.bind_property("debug", "marker", path="/World/Marker", attribute="size")
    edit = manager.begin_edit("debug", "marker", owner="a")
    with pytest.raises(RuntimeError, match="Write failed"):
        manager.commit_edit("debug", edit, owner="a")
    with pytest.raises(KeyError):
        manager.commit_edit("debug", edit, owner="a")
    manager.remove_object("debug", "marker")


def test_a_backend_that_rejects_a_committed_scene_reports_a_presentation_error() -> None:
    """Keep the committed value and report the delivery failure in the receipt."""

    class RejectingBackend(Backend):
        reject = False

        def replace_scene(self, objects: dict[str, Any]) -> None:
            if self.reject:
                raise ValueError("Scene rejected")
            super().replace_scene(objects)

    viewports = ViewportManager()
    manager = VisualizerManager(viewports)
    backend = RejectingBackend()
    manager.register("debug", lambda: backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    viewport = viewports.open("visualizer:debug", owner="client")["id"]
    try:
        assert ready(viewports, viewport)["phase"] == "ready"
        edit = manager.begin_edit("debug", "marker", owner="client")
        manager.update_edit("debug", edit, 1, owner="client")
        backend.reject = True
        receipt = manager.commit_edit("debug", edit, owner="client")
        assert receipt["applied"] and "Scene rejected" in receipt["presentation_error"]
        assert manager.snapshot("debug")["objects"]["marker"]["value"] == 1
        # put_object and remove_object keep the change when delivery fails.
        with pytest.raises(RuntimeError, match="Scene rejected"):
            manager.put_object("debug", "line", {"value": 2})
        assert manager.snapshot("debug")["objects"]["line"] == {"value": 2}
        with pytest.raises(RuntimeError, match="Scene rejected"):
            manager.remove_object("debug", "line")
        assert "line" not in manager.snapshot("debug")["objects"]
    finally:
        viewports.stop()


class CountingBackend(Backend):
    """Backend whose optional viewport methods are properties, so each attribute read is counted."""

    def __init__(self, errors: dict[str, Exception] | None = None, frame: ViewportFrame | None = None) -> None:
        super().__init__()
        self.errors = errors or {}
        self.frame = frame
        self.reads: dict[str, int] = dict.fromkeys(OPTIONAL_METHODS, 0)

    def _read(self, name: str, method: Any) -> Any:
        self.reads[name] += 1
        if name in self.errors:
            raise self.errors[name]
        return method

    @property
    def read_frame(self) -> Any:
        """Count the read and return a reader of the backend's frame."""
        return self._read("read_frame", lambda: self.frame)

    @property
    def picking_capabilities(self) -> Any:
        """Count the read and return a reader of point-picking support."""
        return self._read("picking_capabilities", lambda: {"point": True})

    @property
    def pick(self) -> Any:
        """Count the read and return a picker that never hits."""
        return self._read("pick", lambda request: {"hits": []})


OPTIONAL_METHODS = {
    "read_frame": lambda viewports, viewport: viewports.read_frame(viewport, owner="client"),
    "picking_capabilities": lambda viewports, viewport: viewports.picking_capabilities(viewport, owner="client"),
    "pick": lambda viewports, viewport: viewports.pick(viewport, owner="client", request={"x": 0.5, "y": 0.5}),
}
# Reading pick keeps the original exception type, like pick itself; the other methods report RuntimeError.
GETTER_ERRORS = {"read_frame": RuntimeError, "picking_capabilities": RuntimeError, "pick": LookupError}


def call_optional_method(backend: CountingBackend, name: str) -> Any:
    """Connect a visualizer viewport to ``backend`` and call one optional method through the viewport manager.

    Args:
        backend: Backend to connect.
        name: Optional method to call.

    Returns:
        Result of the viewport manager call.
    """
    viewports = ViewportManager()
    manager = VisualizerManager(viewports)
    manager.register("debug", lambda: backend, label="Debug", provider="test")
    viewport = viewports.open("visualizer:debug", owner="client")["id"]
    try:
        assert ready(viewports, viewport)["phase"] == "ready"
        before = backend.reads[name]
        try:
            return OPTIONAL_METHODS[name](viewports, viewport)
        finally:
            assert backend.reads[name] - before == 1, f"{name} was read {backend.reads[name] - before} times"
    finally:
        viewports.stop()


@pytest.mark.parametrize("name", OPTIONAL_METHODS)
def test_python_backend_optional_methods_are_read_once_per_call(name: str) -> None:
    """Read each optional backend method once per viewport call."""
    result = call_optional_method(CountingBackend(), name)
    if name == "picking_capabilities":
        assert result["point"]
    else:
        assert result == {"read_frame": None, "pick": {"hits": []}}[name]


def test_python_backend_frames_reach_the_viewport_manager() -> None:
    """Return the frame of a Python backend's ``read_frame``."""
    frame = ViewportFrame(np.zeros((2, 2, 4), np.uint8), 7)
    assert call_optional_method(CountingBackend(frame=frame), "read_frame").frame_id == 7


@pytest.mark.parametrize("name", OPTIONAL_METHODS)
def test_python_backend_getter_errors_propagate(name: str) -> None:
    """Report an exception other than AttributeError raised while reading an optional method."""
    backend = CountingBackend({name: LookupError("getter failed")})
    with pytest.raises(GETTER_ERRORS[name], match="getter failed"):
        call_optional_method(backend, name)


@pytest.mark.parametrize("name", OPTIONAL_METHODS)
def test_python_backend_attribute_errors_mean_the_method_is_absent(name: str) -> None:
    """Fall back to the default of a method whose read raises AttributeError."""
    backend = CountingBackend({name: AttributeError("absent")})
    if name == "picking_capabilities":
        assert not call_optional_method(backend, name)["point"]
    else:
        # Without the method, reading frames is unsupported, and picking rejects the request.
        error, message = {
            "read_frame": (RuntimeError, "does not provide image frames"),
            "pick": (ValueError, "does not support picking"),
        }[name]
        with pytest.raises(error, match=message):
            call_optional_method(backend, name)


def test_a_raising_factory_fails_the_viewport_and_reports_the_error() -> None:
    """Report a factory exception in the viewport state, since the factory runs on a background thread."""

    def factory() -> Backend:
        raise LookupError("factory failed")

    viewports = ViewportManager()
    manager = VisualizerManager(viewports)
    manager.register("debug", factory, label="Debug", provider="test")
    viewport = viewports.open("visualizer:debug", owner="client")["id"]
    try:
        state = ready(viewports, viewport)
        assert state["phase"] == "failed"
        assert "factory failed" in state["error"]
    finally:
        viewports.stop()


@pytest.mark.parametrize("callback", ["generation", "clock"])
def test_raising_generation_and_clock_callbacks_raise_runtime_error(callback: str) -> None:
    """Report an exception from the generation or clock callback as RuntimeError to the caller."""

    def fail() -> int:
        raise LookupError(f"{callback} failed")

    manager = VisualizerManager(ViewportManager(), **{callback: fail})
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    with pytest.raises(RuntimeError, match=f"{callback} failed"):
        manager.begin_edit("debug", "marker", owner="client")


def test_canceling_an_unknown_edit_does_nothing() -> None:
    """Ignore a cancel of an edit that never existed, and of one that was already committed."""
    manager = VisualizerManager(ViewportManager())
    manager.register("debug", Backend, label="Debug", provider="test")
    manager.put_object("debug", "marker", {"value": 0})
    manager.cancel_edit("debug", "missing", owner="client")
    edit = manager.begin_edit("debug", "marker", owner="client")
    manager.commit_edit("debug", edit, owner="client")
    manager.cancel_edit("debug", edit, owner="client")
    assert manager.previews("debug", owner="client") == {}
