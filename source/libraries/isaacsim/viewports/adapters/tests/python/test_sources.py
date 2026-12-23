# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""A viewport shows a RenderProduct read from a context, or frames that an application callback returns."""

from __future__ import annotations

import threading
import time
from collections.abc import Iterator
from typing import Any

import numpy as np
import pytest
from isaacsim.viewports.adapters import CallbackSource, CameraNavigation, ContextOutput, RenderProductSource, Viewport
from isaacsim.viewports.manager import ViewportFrame, ViewportManager
from isaacsim_test import SIMULATION_STAGE_HEADER


@pytest.fixture
def manager() -> Iterator[ViewportManager]:
    """Run a viewport manager for one test and stop it afterwards."""
    manager = ViewportManager()
    yield manager
    manager.stop()
    assert manager.wait_stopped()


def _wait(condition: Any, message: str) -> None:
    deadline = time.monotonic() + 3
    while not condition():
        assert time.monotonic() < deadline, message
        time.sleep(0.005)


class Producer:
    """Application renderer stand-in: the newest frame, the demand it was given, and frames from two lifetimes."""

    def __init__(self) -> None:
        self.frame: ViewportFrame | None = None
        self.demands: list[tuple[bool, int, int]] = []
        self.lock = threading.Lock()

    def produce(self, value: int, *, generation: int = 0, capture_id: int | None = None) -> None:
        pixels = np.full((3, 4, 4), value, dtype=np.uint8)
        frame = ViewportFrame(pixels=pixels, frame_id=value, generation=generation, capture_id=capture_id)
        with self.lock:
            self.frame = frame

    def read(self) -> ViewportFrame | None:
        with self.lock:
            return self.frame

    def demand(self, *, visible: bool, width: int, height: int) -> None:
        with self.lock:
            self.demands.append((visible, width, height))


def test_a_callback_viewport_shows_frames_and_reports_what_it_read(manager: ViewportManager) -> None:
    """Frames, demand and publication flow through the manager; closing hides the producer and refuses reconnects."""
    producer = Producer()
    viewport = Viewport(CallbackSource(producer.read, demand=producer.demand), source_id="lab", label="Lab")
    assert viewport.source.context is None and viewport.source.render_var is None and viewport.source.render_vars == ()
    assert viewport.source.describe_render_vars() == [] and viewport.navigation is None
    assert viewport.read_publication() == (0, 0)
    viewport.register(manager)
    assert manager.sources()[0]["provider"] == "callback"
    pane = manager.open("lab", owner="a")["id"]
    manager.update(pane, owner="a", visible=True, width=40, height=30)
    _wait(lambda: manager.state(pane, owner="a")["phase"] == "ready", "the callback source never connected")
    _wait(lambda: (True, 40, 30) in producer.demands, "the producer was never told the pane size")
    assert manager.read_frame(pane, owner="a") is None and viewport.read_publication() == (0, 0)
    producer.produce(7)
    frame = manager.read_frame(pane, owner="a")
    assert frame.frame_id == 7 and int(frame.pixels[0, 0, 0]) == 7
    assert np.array_equal(viewport.source.preview_pixels(frame), frame.pixels)
    # The capture defaults to the frame sequence; a replacement producer is told apart by its generation.
    assert viewport.read_publication() == (0, 7)
    producer.produce(8, generation=2, capture_id=3)
    manager.read_frame(pane, owner="a")
    assert viewport.read_publication() == (2, 3)
    assert viewport.read_capture_id() == 3
    with pytest.raises(ValueError, match="not an output"):
        viewport.source.select_render_var("/Render/Product/LdrColor")
    output = viewport.source._outputs[0]
    viewport.close()
    viewport.close()
    assert output.closed and producer.demands[-1][0] is False
    # A closed source keeps no reference to the application's producer.
    assert viewport.source._read is None and viewport.source._demand is None
    with pytest.raises(RuntimeError, match="closed"):
        viewport.read_publication()
    with pytest.raises(RuntimeError, match="closed"):
        viewport.source._connect()


def test_a_callback_viewport_only_displays_frames() -> None:
    """A callback source has no identifier, camera or click lens of its own."""
    with pytest.raises(ValueError, match="source_id"):
        Viewport(CallbackSource(lambda: None))
    with pytest.raises(ValueError, match="no camera"):
        Viewport(CallbackSource(lambda: None), source_id="lab", navigation=CameraNavigation(path="/Camera"))
    with pytest.raises(ValueError, match="requires navigation"):
        Viewport(CallbackSource(lambda: None), source_id="lab", on_click=print)
    with pytest.raises(TypeError, match="read must be callable, got NoneType"):
        CallbackSource(None)
    with pytest.raises(TypeError, match="demand must be callable or None, got int"):
        CallbackSource(lambda: None, demand=1)
    with pytest.raises(ValueError, match="memory must be cpu or cuda, got 'gpu'"):
        CallbackSource(lambda: None, memory="gpu")


def test_a_callback_source_reports_its_memory_domain(manager: ViewportManager) -> None:
    """Clients learn the memory domain before the first frame, so a CUDA producer is not presented as CPU."""
    with Viewport(CallbackSource(lambda: None, memory="cuda"), source_id="lab") as viewport:
        viewport.register(manager)
        pane = manager.open("lab", owner="a")["id"]
        manager.update(pane, owner="a", visible=True, width=4, height=3)
        _wait(lambda: manager.state(pane, owner="a")["phase"] == "ready", "the callback source never connected")
        assert manager.state(pane, owner="a")["presentation"]["memory"] == "cuda"


def test_a_source_belongs_to_one_viewport() -> None:
    """A viewport closes its source, so a second viewport, a refused one, or a closed source cannot reuse it."""
    source = CallbackSource(lambda: None)
    # A viewport whose arguments are refused does not take the source.
    with pytest.raises(ValueError):
        Viewport(source, source_id="lab", navigation=CameraNavigation(path="/Camera"))
    first = Viewport(source, source_id="first")
    with pytest.raises(RuntimeError, match="already belongs"):
        Viewport(source, source_id="second")
    first.close()
    with pytest.raises(RuntimeError, match="closed"):
        Viewport(source, source_id="third")
    with pytest.raises(TypeError, match="RenderProductSource or CallbackSource"):
        Viewport(object(), source_id="other")


def test_a_failing_callback_fails_that_read_and_later_frames_still_arrive(manager: ViewportManager) -> None:
    """An exception from the callback fails that read on the manager, and later frames still arrive."""
    producer = Producer()
    failing = threading.Event()

    def read() -> ViewportFrame | None:
        if failing.is_set():
            raise RuntimeError("renderer lost its device")
        return producer.read()

    with Viewport(CallbackSource(read), source_id="lab") as viewport:
        viewport.register(manager)
        pane = manager.open("lab", owner="a")["id"]
        manager.update(pane, owner="a", visible=True, width=4, height=3)
        _wait(lambda: manager.state(pane, owner="a")["phase"] == "ready", "the callback source never connected")
        producer.produce(1)
        assert manager.read_frame(pane, owner="a").frame_id == 1
        failing.set()
        with pytest.raises(RuntimeError, match="lost its device"):
            manager.read_frame(pane, owner="a")
        assert viewport.read_publication() == (0, 1)
        failing.clear()
        producer.produce(2)
        assert manager.read_frame(pane, owner="a").frame_id == 2
        assert viewport.read_publication() == (0, 2)


def test_render_product_sources_report_the_context_provider(manager: ViewportManager) -> None:
    """A RenderProduct viewport registers as a context source named after the output it shows first."""
    from isaacsim.context.usd import Backend, make_usd_context
    from test_viewport import PRODUCT, define_camera

    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        source = RenderProductSource(stage, PRODUCT)
        assert source.product == PRODUCT and source.context is stage
        # A refused viewport leaves the source with the caller, who can give it to another viewport.
        with pytest.raises(ValueError, match="must match"):
            Viewport(source, navigation=CameraNavigation(path="/Elsewhere"))
        with Viewport(source, navigation=CameraNavigation(path="/ViewportCamera")) as viewport:
            assert viewport.source is source and viewport.source_id == source.render_var
            # A source another viewport owns is refused before it is read.
            with pytest.raises(RuntimeError, match="already belongs"):
                Viewport(source, navigation=CameraNavigation(path="/ViewportCamera"))
            assert viewport.manager is None and not viewport.closed
            viewport.register(manager)
            assert manager.sources()[0]["provider"] == "context" and viewport.manager is manager
        assert source.context is None and viewport.closed
        # A closed source is refused as closed, not read through its released context.
        with pytest.raises(RuntimeError, match="closed"):
            Viewport(source, navigation=CameraNavigation(path="/ViewportCamera"), on_click=print)
    finally:
        stage.close()


_OUTPUTS_SCENE = SIMULATION_STAGE_HEADER + """def Camera "Camera"
{
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </Camera>
        rel orderedVars = [</Render/Product/Pos>, </Render/Product/Untyped>, </Render/Product/Depth>]
        uniform int2 resolution = (32, 24)
        def RenderVar "Pos"
        {
            uniform string sourceName = "Camera3dPositionSD"
            uniform token dataType = "float3"
        }
        def RenderVar "Untyped"
        {
            uniform string sourceName = "LdrColor"
        }
        def RenderVar "Depth"
        {
            uniform string sourceName = "DepthSD"
            uniform token dataType = "float"
        }
    }
    def RenderProduct "Positions"
    {
        rel camera = </Camera>
        rel orderedVars = [</Render/Product/Pos>]
        uniform int2 resolution = (32, 24)
    }
}
"""


class RecordingOutput:
    """Context output that records the RenderVar it opened at and each one it switched to."""

    def __init__(self, context: Any, render_var: str, product: str) -> None:
        self.output = ContextOutput(context, render_var, product)
        self.render_vars = [render_var]

    @property
    def closed(self) -> bool:
        return self.output.closed

    def select_render_var(self, render_var: str) -> None:
        self.render_vars.append(render_var)
        self.output.select_render_var(render_var)

    def close(self) -> None:
        self.output.close()


def test_render_product_sources_list_and_switch_outputs_of_every_open_subscription(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The first displayable output is shown first, and a switch reaches every subscription a pane holds open."""
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.viewports.adapters.impl import sources

    monkeypatch.setattr(sources, "ContextOutput", RecordingOutput)
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUTS_SCENE)
    try:
        with pytest.raises(ValueError, match="no output that clients can display"):
            RenderProductSource(stage, "/Render/Positions")
        with pytest.raises(ValueError, match="cannot be displayed"):
            RenderProductSource(stage, "/Render/Product", render_var="/Render/Product/Pos")
        source = RenderProductSource(stage, "/Render/Product")
        # Positions have no color preview; an untyped LdrColor is color, and depth is previewed in grayscale.
        untyped, depth = "/Render/Product/Untyped", "/Render/Product/Depth"
        assert source.render_var == untyped
        entries = {entry["name"]: entry for entry in source.describe_render_vars()}
        assert [name for name, entry in entries.items() if entry["selectable"]] == ["Untyped", "Depth"]
        assert entries["Pos"]["reason"] == "float3 output has no color preview"
        assert entries["Untyped"]["active"] and entries["Untyped"]["preview"] is None
        assert entries["Depth"]["preview"]
        with pytest.raises(ValueError, match="not an output"):
            source.select_render_var("/Render/Elsewhere")
        with pytest.raises(ValueError, match="cannot be displayed"):
            source.select_render_var("/Render/Product/Pos")
        # Two panes, or a pane and a capture, each hold a subscription; the manager closes one when its pane closes.
        first, second = source._connect(), source._connect()
        source.select_render_var(depth)
        assert first.render_vars == second.render_vars == [untyped, depth]
        assert [entry["name"] for entry in source.describe_render_vars() if entry["active"]] == ["Depth"]
        first.close()
        # A subscription opened after a switch starts on the current output and follows the next switch; a closed
        # one is no longer switched.
        third = source._connect()
        source.select_render_var(untyped)
        assert first.render_vars == [untyped, depth]
        assert second.render_vars == [untyped, depth, untyped] and third.render_vars == [depth, untyped]
        source.close()
        assert second.closed and third.closed and source.context is None
        with pytest.raises(RuntimeError, match="closed"):
            source.select_render_var(depth)
    finally:
        stage.close()


def test_render_product_sources_read_the_context_without_holding_their_lock(monkeypatch: pytest.MonkeyPatch) -> None:
    """Opens and publication reads that wait for a simulation step leave camera writes free; close waits for them."""
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.viewports.adapters.impl import sources

    entered, proceed = threading.Event(), threading.Event()
    published = (3, 4)

    def blocked(result: Any) -> Any:
        def wait(*args: Any) -> Any:
            entered.set()
            assert proceed.wait(3)
            return result(*args)

        return wait

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUTS_SCENE)
    try:
        source = RenderProductSource(stage, "/Render/Product")
        monkeypatch.setattr(sources, "ContextOutput", blocked(RecordingOutput))
        monkeypatch.setattr(sources, "_read_publication", blocked(lambda *args: published))
        for call in (source._connect, source.read_publication):
            entered.clear()
            proceed.clear()
            worker = _Call(call)
            assert entered.wait(3)
            free = source._lock.acquire(timeout=1)
            if free:
                source._lock.release()
            proceed.set()
            assert free and worker.result(3) is not None
        assert _Call(source.read_publication).result(3) == published
        # A close during a publication read waits for it.
        entered.clear()
        proceed.clear()
        reader = _Call(source.read_publication)
        assert entered.wait(3)
        closer = _Call(source.close)
        assert not closer.done.wait(0.2)
        proceed.set()
        assert reader.result(3) == published and closer.result(3) is None
    finally:
        stage.close()


def test_render_product_sources_close_waits_for_an_open_and_closes_its_output(monkeypatch: pytest.MonkeyPatch) -> None:
    """A close during an open waits for it, then closes the output and refuses the connect."""
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.viewports.adapters.impl import sources

    entered, proceed = threading.Event(), threading.Event()
    created: list[RecordingOutput] = []

    def blocked(*args: Any) -> RecordingOutput:
        entered.set()
        assert proceed.wait(3)
        created.append(RecordingOutput(*args))
        return created[-1]

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUTS_SCENE)
    try:
        source = RenderProductSource(stage, "/Render/Product")
        monkeypatch.setattr(sources, "ContextOutput", blocked)
        worker = _Call(source._connect)
        assert entered.wait(3)
        closer = _Call(source.close)
        assert not closer.done.wait(0.2)
        proceed.set()
        closer.result(3)
        assert isinstance(worker.result(3), RuntimeError)
        assert created[0].closed and not source._opened and source.context is None
    finally:
        stage.close()


def test_render_product_sources_switch_outputs_that_open_during_a_switch(monkeypatch: pytest.MonkeyPatch) -> None:
    """Switches before and during an open, including one back to the original output, reach the new output."""
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.viewports.adapters.impl import sources

    untyped, depth = "/Render/Product/Untyped", "/Render/Product/Depth"
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUTS_SCENE)
    try:
        source = RenderProductSource(stage, "/Render/Product")
        opening, proceed = threading.Event(), threading.Event()

        def blocked(context: Any, render_var: str, product: str) -> RecordingOutput:
            opening.set()
            assert proceed.wait(3)
            return RecordingOutput(context, render_var, product)

        monkeypatch.setattr(sources, "ContextOutput", blocked)
        for switches in ([depth], [untyped, depth], [untyped]):
            opening.clear()
            proceed.clear()
            worker = _Call(source._connect)
            assert opening.wait(3)
            for render_var in switches:
                source.select_render_var(render_var)
            proceed.set()
            output = worker.result(3)
            assert output.render_vars[-1] == source.render_var == switches[-1]
        source.close()
    finally:
        stage.close()


class _Call:
    """Run a call on another thread and keep its result or exception."""

    def __init__(self, call: Any) -> None:
        self.done = threading.Event()
        self._outcome: Any = None

        def run() -> None:
            try:
                self._outcome = call()
            except Exception as error:
                self._outcome = error
            self.done.set()

        threading.Thread(target=run, daemon=True).start()

    def result(self, timeout: float) -> Any:
        assert self.done.wait(timeout), "the call did not finish"
        return self._outcome


def test_closed_sources_refuse_reads_and_camera_writes() -> None:
    """Closing a source is idempotent, and later publication reads and camera writes raise RuntimeError."""
    from isaacsim.context.usd import Backend, make_usd_context
    from test_viewport import PRODUCT, define_camera

    callback = CallbackSource(lambda: None)
    callback.close()
    callback.close()
    with pytest.raises(RuntimeError, match="closed"):
        callback.read_publication()
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage)
        source = RenderProductSource(stage, PRODUCT)
        source.close()
        source.close()
        with pytest.raises(RuntimeError, match="closed"):
            source.read_publication()
        with pytest.raises(RuntimeError, match="closed"):
            source._write_camera("/ViewportCamera", np.eye(4).ravel())
    finally:
        stage.close()


def test_a_callback_source_opens_one_output_per_connection() -> None:
    """Each connection reads the callback and records its newest frame; closing the source closes them."""
    producer = Producer()
    producer.produce(4, generation=2, capture_id=9)
    source = CallbackSource(producer.read, demand=producer.demand, memory="cuda")
    first, second = source._connect(), source._connect()
    assert first is not second and first.describe()["memory"] == "cuda"
    assert first.read_frame().frame_id == 4
    assert source.read_publication() == (2, 9)
    second.set_demand(visible=True, width=8, height=6)
    source.close()
    assert first.closed and second.closed
    # Each output hides at its own last size: the first was never shown.
    assert producer.demands == [(True, 8, 6), (False, 1, 1), (False, 8, 6)]


_UNNAMED_SCENE = SIMULATION_STAGE_HEADER + """def Camera "Camera"
{
}
def RenderProduct "Product"
{
    rel camera = </Camera>
    rel orderedVars = [</Product/Unnamed>, </Product/Color>]
    uniform int2 resolution = (4, 3)
    def RenderVar "Unnamed"
    {
    }
    def RenderVar "Color"
    {
        uniform string sourceName = "LdrColor"
    }
}
"""


@pytest.mark.parametrize("backend", ["OPENUSD", "OVSTAGE"])
def test_an_output_without_a_source_name_cannot_be_displayed(backend: str) -> None:
    """A RenderVar without sourceName is listed with the reason, and the next displayable output is shown.

    Args:
        backend: Stage backend, which reports an unauthored attribute as empty or as absent.
    """
    from isaacsim.context.usd import Backend, make_usd_context

    stage = make_usd_context(Backend[backend])
    stage.create_from_string(_UNNAMED_SCENE)
    try:
        source = RenderProductSource(stage, "/Product")
        assert source.render_var == "/Product/Color"
        unnamed = source.describe_render_vars()[0]
        assert unnamed["source_name"] == "" and not unnamed["selectable"]
        assert unnamed["reason"] == "RenderVar has no sourceName"
        source.close()
    finally:
        stage.close()


def test_depth_outputs_are_previewed_in_grayscale() -> None:
    """A depth output's frames are converted for display, while a color output's pixels are returned unchanged."""
    from isaacsim.context.usd import Backend, make_usd_context

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_OUTPUTS_SCENE)
    try:
        source = RenderProductSource(stage, "/Render/Product")
        color = ViewportFrame(np.full((2, 2, 4), 7, np.uint8), 1)
        assert source.preview_pixels(color) is color.pixels
        source.select_render_var("/Render/Product/Depth")
        depth = ViewportFrame(np.array([[1, 3]], np.float32), 2)
        np.testing.assert_array_equal(source.preview_pixels(depth)[0, :, 0], [1, 0])
        source.close()
    finally:
        stage.close()


def test_an_owner_without_output_relationships_needs_an_explicit_output(monkeypatch: pytest.MonkeyPatch) -> None:
    """When the product's outputs cannot be listed, only an explicit output can be shown, and it is the only one."""
    from isaacsim.common.exceptions import StatusCode, StatusError
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.viewports.adapters.impl import sources
    from test_viewport import PRODUCT, define_camera

    targets = sources._targets

    def unlisted(context: Any, product: str, name: str) -> list[str]:
        if name == "orderedVars":
            raise StatusError("Relationships are not exposed", StatusCode.NOT_SUPPORTED)
        return targets(context, product, name)

    monkeypatch.setattr(sources, "_targets", unlisted)
    stage = make_usd_context(Backend.OPENUSD)
    stage.create()
    try:
        define_camera(stage, outputs=("LdrColor", "DistanceToImagePlaneSD"))
        with pytest.raises(StatusError, match="not exposed"):
            RenderProductSource(stage, PRODUCT)
        source = RenderProductSource(stage, PRODUCT, render_var=f"{PRODUCT}/DistanceToImagePlaneSD")
        assert source.render_vars == (f"{PRODUCT}/DistanceToImagePlaneSD",)
        assert source.render_var == f"{PRODUCT}/DistanceToImagePlaneSD"
        source.close()
    finally:
        stage.close()


def test_a_data_only_context_without_relationships_shows_only_an_explicit_output() -> None:
    """When a data-only context cannot read the product's outputs, only an explicit output is shown.

    A context that is no stage reads the product's outputs as attributes, not as relationships.
    """
    from types import SimpleNamespace
    from unittest.mock import patch

    from isaacsim.common.exceptions import StatusCode, StatusError

    attributes = {"sourceName": ["LdrColor"], "sourceType": ["raw"], "dataType": ["color4f"]}

    def read(path: str, name: str) -> list[str]:
        if name == "orderedVars":
            raise StatusError("Relationships are not exposed", StatusCode.NOT_SUPPORTED)
        return attributes[name]

    context = SimpleNamespace(read=read)
    # The fake context renders nothing, so the output that the source opens to check the RenderVar is a stand-in.
    with patch("isaacsim.viewports.adapters.impl.sources.ContextOutput"):
        with pytest.raises(StatusError, match="not exposed"):
            RenderProductSource(context, "/Product")
        source = RenderProductSource(context, "/Product", render_var="/Product/Color")
    assert source.render_vars == ("/Product/Color",)
    assert source.render_var == "/Product/Color"


def test_click_rays_need_a_readable_lens() -> None:
    """Optional lens attributes fall back to defaults; a lens without an aperture cannot report click rays."""
    from isaacsim.common.exceptions import StatusError
    from isaacsim.context.usd import Backend, make_usd_context

    stage = make_usd_context(Backend.OVSTAGE)
    # The product's camera is a plain transform, which has none of the lens attributes.
    stage.create_from_string(_UNNAMED_SCENE.replace('def Camera "Camera"', 'def Xform "Camera"'))
    try:
        with pytest.raises(StatusError):
            Viewport(
                RenderProductSource(stage, "/Product"), navigation=CameraNavigation(path="/Camera"), on_click=print
            )
    finally:
        stage.close()


def test_relationships_are_read_structurally_on_a_stage_and_as_rows_otherwise(monkeypatch: pytest.MonkeyPatch) -> None:
    """Both product sources read relationships with one rule: a stage's structure first, then rows."""
    from types import SimpleNamespace

    import isaacsim.common.interfaces as interfaces
    from isaacsim.common.exceptions import StatusCode, StatusError
    from isaacsim.viewports.adapters.impl import sources

    class Stage:
        """Stands in for a context that implements both IStage and IPrim."""

        def __init__(self, structural: list[str] | StatusCode, rows: bool = True) -> None:
            self.structural = structural
            self.rows = rows

        def get_prim_relationship_targets(self, path: str, name: str) -> tuple[list[str], ...]:
            if isinstance(self.structural, StatusCode):
                raise StatusError("No structure", self.structural)
            return (self.structural,)

        def read(self, path: str, name: str) -> tuple[list[str], ...]:
            if not self.rows:
                raise StatusError("No row", StatusCode.INVALID_ARGUMENT)
            return (["/Row"],)

    monkeypatch.setattr(interfaces, "IStage", Stage)
    monkeypatch.setattr(interfaces, "IPrim", Stage)
    assert sources._targets(Stage(["/Structural"]), "/Product", "camera") == ["/Structural"]
    # A stage that does not support structural reads, such as a stage-free remote context, answers with rows.
    assert sources._targets(Stage(StatusCode.NOT_SUPPORTED), "/Product", "camera") == ["/Row"]
    # A product the stage lacks is read as rows, such as a host-only product over a stage-backed remote context.
    assert sources._targets(Stage(StatusCode.NOT_FOUND), "/Product", "camera") == ["/Row"]
    # When the rows fail too, the structural NOT_FOUND propagates, not the row read's error.
    with pytest.raises(StatusError) as failure:
        sources._targets(Stage(StatusCode.NOT_FOUND, rows=False), "/Product", "camera")
    assert failure.value.code == StatusCode.NOT_FOUND
    # Any other structural error propagates with its code, without a row read.
    with pytest.raises(StatusError) as failure:
        sources._targets(Stage(StatusCode.INTERNAL_ERROR), "/Product", "camera")
    assert failure.value.code == StatusCode.INTERNAL_ERROR
    # Another context, such as a view, answers with rows.
    assert sources._targets(SimpleNamespace(read=lambda path, name: (["/Row"],)), "/Product", "camera") == ["/Row"]


@pytest.mark.parametrize("backend", ["OPENUSD", "OVSTAGE"])
def test_a_missing_product_on_a_stage_is_not_found(backend: str) -> None:
    """The structural read's NOT_FOUND for a missing product reaches the caller, not a row read's error.

    Args:
        backend: Stage backend.
    """
    from isaacsim.common.exceptions import StatusCode, StatusError
    from isaacsim.context.usd import Backend, make_usd_context

    stage = make_usd_context(Backend[backend])
    stage.create_from_string(_UNNAMED_SCENE)
    try:
        with pytest.raises(StatusError) as failure:
            RenderProductSource(stage, "/Missing")
        assert failure.value.code == StatusCode.NOT_FOUND
    finally:
        stage.close()


def test_unauthored_render_var_strings_read_as_empty() -> None:
    """A RenderVar string the context cannot read, such as an unauthored ``sourceType``, is empty, and raw by default."""
    from types import SimpleNamespace

    from isaacsim.common.exceptions import StatusCode, StatusError
    from isaacsim.viewports.adapters.impl.sources import _describe_output

    def read(path: str, name: str) -> list[str]:
        if name == "sourceName":
            return ["LdrColor"]
        raise StatusError(f"{name} is not authored", StatusCode.NOT_FOUND)

    entry = _describe_output(SimpleNamespace(read=read), "/Product/Color")
    assert (entry["source_name"], entry["source_type"], entry["reason"]) == ("LdrColor", "raw", None)
