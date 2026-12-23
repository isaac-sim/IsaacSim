# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""A viewport shows a camera sensor's color output read through a context, in the sensor's process or another one."""

from __future__ import annotations

import threading
from collections.abc import Iterator
from contextlib import contextmanager
from typing import Any

# Isaac Sim's native libraries first: they need Isaac Sim's OpenUSD build loaded before any other.
import isaacsim.usd.ovstage  # noqa: F401
import numpy as np
import pytest
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.context.local import make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim.sensors.outputs.bindings._bindings import (
    FRAME_END_TIME_ATTRIBUTE,
    FRAME_ID_ATTRIBUTE,
    FRAME_SCHEMA_VERSION_ATTRIBUTE,
    FRAME_START_TIME_ATTRIBUTE,
    FRAME_VALID_ATTRIBUTE,
    MISSING_DIMENSION,
    OUTPUT_SCHEMA_VERSION,
    SHAPE_SUFFIX,
    SIMPLE_FIELD,
    VALUE_SUFFIX,
    output_attribute,
)
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim.viewports.adapters import CameraNavigation, RenderProductSource, SensorOutputSource, Viewport
from isaacsim.viewports.adapters.impl.frame_fetch import _FrameRecord, _Payload
from isaacsim.viewports.authoring import world_matrix
from isaacsim_test import SIMULATION_STAGE_HEADER

PRODUCT = "/Render/Product"
COLOR = PRODUCT + "/Color"
COLOR_SD = PRODUCT + "/ColorSD"
CAMERA = "/Camera"
_TICK_NS = 10_000_000

# The first output is depth, so the default must skip it; /Render/Shared/Foreign is listed but is not a child.
_SCENE = SIMULATION_STAGE_HEADER + """def Camera "Camera"
{
    float focalLength = 20
    float horizontalAperture = 40
}
def Scope "Render"
{
    def RenderProduct "Product"
    {
        rel camera = </Camera>
        rel orderedVars = [</Render/Product/Depth>, </Render/Product/Color>, </Render/Product/ColorSD>,
            </Render/Product/Hdr>, </Render/Shared/Foreign>]
        uniform int2 resolution = (4, 2)
        def RenderVar "Depth"
        {
            uniform string sourceName = "DistanceToImagePlaneSD"
        }
        def RenderVar "Color"
        {
            uniform string sourceName = "LdrColor"
        }
        def RenderVar "ColorSD"
        {
            uniform string sourceName = "LdrColorSD"
        }
        def RenderVar "Hdr"
        {
            uniform string sourceName = "HdrColor"
        }
    }
    def Scope "Shared"
    {
        def RenderVar "Foreign"
        {
            uniform string sourceName = "LdrColor"
        }
    }
    def RenderProduct "DepthOnly"
    {
        rel camera = </Camera>
        rel orderedVars = [</Render/Product/Depth>]
    }
    def RenderProduct "TwoCameras"
    {
        rel camera = [</Camera>, </Render>]
        rel orderedVars = [</Render/TwoCameras/Color>]
        def RenderVar "Color"
        {
            uniform string sourceName = "LdrColor"
        }
    }
}
"""


def _publish(
    view: Any,
    frame_id: int | None,
    pixels: np.ndarray | None,
    *,
    path: str = COLOR,
    source: str = "LdrColor",
    valid: bool = True,
    schema: int = OUTPUT_SCHEMA_VERSION,
    shape: list[int] | None = None,
    identities: int = 1,
) -> None:
    """Write one frame of a color output as the sensor participant does; None pixels mark the field missing.

    ``shape`` replaces the shape written for the pixels, and ``identities`` repeats the frame identity, to break the
    output attribute contract.
    """
    view.write([path], FRAME_VALID_ATTRIBUTE, np.array([valid]))
    if frame_id is not None:
        view.write(
            [path],
            FRAME_ID_ATTRIBUTE,
            (
                np.full((1, identities), frame_id, dtype=np.uint64).reshape(1, -1)
                if identities > 1
                else np.array([frame_id], dtype=np.uint64)
            ),
        )
        view.write([path], FRAME_START_TIME_ATTRIBUTE, np.array([frame_id * _TICK_NS], dtype=np.int64))
        view.write([path], FRAME_END_TIME_ATTRIBUTE, np.array([(frame_id + 1) * _TICK_NS], dtype=np.int64))
    view.write([path], FRAME_SCHEMA_VERSION_ATTRIBUTE, np.array([schema], dtype=np.uint32))
    if shape is None:
        shape = [MISSING_DIMENSION] if pixels is None else list(pixels.shape)
    values = np.zeros((1, 0), dtype=np.uint8) if pixels is None else pixels.reshape(1, -1)
    view.write([path], output_attribute(source, SIMPLE_FIELD, VALUE_SUFFIX), values)
    view.write([path], output_attribute(source, SIMPLE_FIELD, SHAPE_SUFFIX), np.array([shape], dtype=np.int64))


def _image(value: int, height: int = 2, width: int = 3) -> np.ndarray:
    return np.full((height, width, 4), value, dtype=np.uint8)


@contextmanager
def _running() -> Iterator[tuple[Any, Any, Any]]:
    """Run the scene with a ``sensors`` slot that publishes, and yield the run, the slot's view and a host context."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_SCENE)
    simulation = make_simulation(stage.stage_id)
    simulation.create()
    simulation.attach_participant("sensors", position=1)
    simulation.play()
    view = simulation.bind_view(SimulationViewContext("sensors", rate=RationalRate(100)))
    # While the run is in progress, a context over the stage serves the published state.
    context = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        yield simulation, view, context
    finally:
        context.close()
        simulation.close()
        stage.close()


class _Spy:
    """Count the seam's calls and the readers it was given, around a real or scripted fetch."""

    def __init__(self, inner: Any) -> None:
        self.inner = inner
        self.latest_readers: list[Any] = []
        self.payloads = 0

    def latest(self, reader: Any) -> _FrameRecord | None:
        self.latest_readers.append(reader)
        return self.inner.latest(reader)

    def payload(self, reader: Any, record: _FrameRecord) -> _Payload | None:
        self.payloads += 1
        return self.inner.payload(reader, record)

    def close(self) -> None:
        self.inner.close()


def test_frames_carry_the_sensor_identity_and_a_nonzero_capture() -> None:
    """Frame zero is a publication; an unchanged frame reads no pixels; each frame takes its own size."""
    with _running() as (_, view, context):
        source = SensorOutputSource(context, PRODUCT)
        spy = source._fetch = _Spy(source._fetch)
        assert source.render_var == COLOR and source.read_publication() == (0, 0)
        assert source._read_frame() is None
        assert view.step()
        _publish(view, 0, _image(7))
        assert view.step()
        frame = source._read_frame()
        assert (frame.frame_id, frame.capture_id, frame.generation) == (0, 1, 1)
        assert frame.pixels.shape == (2, 3, 4) and int(frame.pixels[1, 2, 3]) == 7
        assert frame.time_ns == _TICK_NS and source.read_publication() == (1, 1)
        reads, payloads = len(spy.latest_readers), spy.payloads
        assert source._read_frame() is frame
        assert (len(spy.latest_readers), spy.payloads) == (reads + 1, payloads)
        # A later frame of another size, as after a resolution change.
        _publish(view, 1, _image(9, height=1, width=1))
        assert view.step()
        frame = source._read_frame()
        assert frame.pixels.shape == (1, 1, 4) and frame.capture_id == 2 and spy.payloads == payloads + 1
        source.close()


# Each case names whether the frame's own attributes are unreadable: those have no publication to report.
@pytest.mark.parametrize(
    ("write", "message", "frame_unreadable"),
    [
        pytest.param(lambda view: _publish(view, 3, None), "no color image.*MISSING", False, id="missing-field"),
        pytest.param(
            lambda view: _publish(view, 3, _image(1), source="LdrColorSD"),
            "no color image.*NOT_HELD",
            False,
            id="not-held",
        ),
        pytest.param(lambda view: _publish(view, 3, _image(1).astype(np.float32)), "uint8", False, id="float-pixels"),
        pytest.param(
            lambda view: _publish(view, 3, np.zeros((2, 3, 3), np.uint8)), "uint8", False, id="three-channels"
        ),
        pytest.param(lambda view: _publish(view, 3, np.zeros((6, 4), np.uint8)), "uint8", False, id="rank-two"),
        # A field of more than four dimensions reads as a NumPy array rather than a tensor.
        pytest.param(
            lambda view: _publish(view, 3, np.zeros((1, 2, 3, 1, 4), np.uint8)), "uint8", False, id="rank-five"
        ),
        pytest.param(lambda view: _publish(view, 3, _image(1, height=0)), "uint8", False, id="zero-height"),
        pytest.param(lambda view: _publish(view, 3, _image(1, width=0)), "uint8", False, id="zero-width"),
        pytest.param(
            lambda view: _publish(view, 3, _image(1), shape=[2, 3, 5]), "MALFORMED", False, id="malformed-field"
        ),
        pytest.param(lambda view: _publish(view, 3, _image(1), identities=2), "MALFORMED", True, id="malformed-frame"),
        pytest.param(lambda view: _publish(view, 3, _image(1), schema=2), "UNSUPPORTED_SCHEMA", True, id="schema"),
    ],
)
def test_frames_that_are_not_color_images_fail_the_read(write: Any, message: str, frame_unreadable: bool) -> None:
    """A valid frame without a uint8 (height, width, 4) image, or of another schema, is an error, not a blank frame.

    The error belongs to the pane: reading the publication, as every viewer control does, never raises for it.
    """
    with _running() as (_, view, context):
        source = SensorOutputSource(context, PRODUCT)
        assert view.step()
        write(view)
        assert view.step()
        with pytest.raises(ValueError, match=message):
            source._read_frame()
        # Only a frame whose own attributes are unreadable leaves the publication unchanged; a valid frame with a
        # bad field is published, and its pane's read fails.
        assert source.read_publication() == ((0, 0) if frame_unreadable else (1, 4))
        assert source._frame is None
        source.close()


def test_invalid_and_unpublished_frames_show_nothing_new() -> None:
    """An invalidation keeps the last publication and returns no frame; a frame without an identity is unpublished."""
    with _running() as (_, view, context):
        source = SensorOutputSource(context, PRODUCT)
        assert view.step()
        _publish(view, None, _image(1), path=COLOR)
        assert view.step()
        assert source._read_frame() is None and source.read_publication() == (0, 0)
        _publish(view, 4, _image(2))
        assert view.step()
        assert source._read_frame().frame_id == 4 and source.read_publication() == (1, 5)
        _publish(view, 5, None, valid=False)
        assert view.step()
        assert source._read_frame() is None and source.read_publication() == (1, 5)
        source.close()


def test_a_closed_source_reads_no_frame_and_refuses_a_switch() -> None:
    """After close, a frame read returns nothing without reading, and even the shown output cannot be selected."""
    with _running() as (_, view, context):
        source = SensorOutputSource(context, PRODUCT)
        assert view.step()
        _publish(view, 2, _image(3))
        assert view.step()
        source.close()
        assert source._read_frame() is None
        with pytest.raises(RuntimeError, match="closed"):
            source.select_render_var(COLOR)


def test_pixels_of_a_frame_invalidated_after_its_record_are_not_read() -> None:
    """A frame invalidated between the record read and the pixel read has no payload, rather than an error."""
    from isaacsim.viewports.adapters.impl.frame_fetch import _InlineFetch

    with _running() as (_, view, context):
        fetch = _InlineFetch(COLOR)
        assert view.step()
        _publish(view, 2, _image(3))
        assert view.step()
        record = fetch.latest(context)
        assert record is not None and record.frame_id == 2
        _publish(view, 3, None, valid=False)
        assert view.step()
        assert fetch.payload(context, record) is None


def test_the_menu_offers_only_the_shown_color_output() -> None:
    """The default is the first color child; other outputs are listed but cannot be selected or shown here."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        menu = {entry["path"]: entry for entry in source.describe_render_vars()}
        assert [path for path, entry in menu.items() if entry["selectable"]] == [COLOR]
        assert menu[COLOR_SD]["reason"] == "a SensorOutputSource shows one output"
        assert menu[PRODUCT + "/Depth"]["reason"] == "not a color sensor output"
        assert menu[PRODUCT + "/Hdr"]["reason"] == "not a color sensor output"
        assert menu["/Render/Shared/Foreign"]["reason"] == "not a child of the product"
        source.select_render_var(COLOR)
        with pytest.raises(ValueError, match="shows one output"):
            source.select_render_var(COLOR_SD)
        # An output opened during a switch is never asked to switch: a callback output has nothing to switch.
        output = source._connect()
        source._adopt(output)
        assert source.render_var == COLOR
        source.close()
        assert SensorOutputSource(context, PRODUCT, render_var=COLOR_SD).render_var == COLOR_SD
        with pytest.raises(ValueError, match="not a color sensor output"):
            SensorOutputSource(context, PRODUCT, render_var=PRODUCT + "/Hdr")
        with pytest.raises(ValueError, match="not a child of the product"):
            SensorOutputSource(context, PRODUCT, render_var="/Render/Shared/Foreign")
        with pytest.raises(ValueError, match="not an output"):
            SensorOutputSource(context, PRODUCT, render_var="/Render/TwoCameras/Color")
        with pytest.raises(ValueError, match="no color sensor output"):
            SensorOutputSource(context, "/Render/DepthOnly")
        with pytest.raises(ValueError, match="exactly one camera"):
            SensorOutputSource(context, "/Render/TwoCameras")


def test_an_authoring_context_answers_relationships_structurally() -> None:
    """Before a context is finalized its relationships are not data rows, so the source reads them from the stage."""
    from isaacsim.client.prims.sensors.rendered import CameraSensor

    context = make_local_context()
    context.create()
    try:
        CameraSensor.define(context, "/Viewer/Camera")
        with pytest.raises(StatusError):
            context.read("/Viewer/Camera/RenderProduct", "camera")
        source = SensorOutputSource(context, "/Viewer/Camera/RenderProduct")
        assert source.render_var == "/Viewer/Camera/RenderProduct/LdrColor"
        source.close()
    finally:
        context.close()


class _Script:
    """A fetch that returns scripted records and payloads."""

    def __init__(self, record: _FrameRecord | None, payload: _Payload | None) -> None:
        self.record, self.payload_result, self.readers = record, payload, []

    def latest(self, reader: Any) -> _FrameRecord | None:
        self.readers.append(reader)
        return self.record

    def payload(self, reader: Any, record: _FrameRecord) -> _Payload | None:
        return self.payload_result

    def close(self) -> None:
        pass


class _Gone(_Script):
    """A fetch whose reads find the state no longer retained."""

    def latest(self, reader: Any) -> _FrameRecord | None:
        raise StatusError("gone", StatusCode.OUT_OF_RANGE)


class _Failing(_Script):
    """A fetch whose record or payload read fails with ``code``."""

    def __init__(self, record: _FrameRecord | None, code: StatusCode, *, in_payload: bool) -> None:
        super().__init__(record, None)
        self.code, self.in_payload = code, in_payload

    def latest(self, reader: Any) -> _FrameRecord | None:
        if not self.in_payload:
            raise StatusError("failed", self.code)
        return super().latest(reader)

    def payload(self, reader: Any, record: _FrameRecord) -> _Payload | None:
        raise StatusError("failed", self.code)


def test_the_frame_shown_is_the_one_whose_pixels_were_read() -> None:
    """A payload newer than the record it was asked for wins; the reader is the one given to each call."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        newer = _FrameRecord(6, 60, 70, 70, width=3, height=2, format="rgba8")
        source._fetch = _Script(_FrameRecord(5, 50, 60, 60), _Payload(newer, _image(6), "cpu", None))
        frame = source._read_frame()
        assert (frame.frame_id, frame.capture_id, frame.time_ns) == (6, 7, 70) and int(frame.pixels[0, 0, 0]) == 6
        # No payload: nothing new, and the cached frame is kept for the record it belongs to.
        source._fetch = _Script(_FrameRecord(7, 70, 80, 80), None)
        assert source._read_frame() is None and source._frame is frame
        source._fetch = _Script(newer, None)
        assert source._read_frame() is frame
        reader = object()
        assert source.read_publication(context=reader) == (1, 7) and source._fetch.readers[-1] is reader
        assert source._fetch.readers[0] is context
        # A state the host no longer retains keeps what was shown, also when only the pixel read finds it gone.
        source._fetch = _Gone(None, None)
        assert source._read_frame() is frame and source.read_publication() == (1, 7)
        source._fetch = _Failing(_FrameRecord(8, 80, 90, 90), StatusCode.OUT_OF_RANGE, in_payload=True)
        assert source._read_frame() is frame and source._frame is frame
        source.close()


@pytest.mark.parametrize("in_payload", [False, True], ids=["record", "pixels"])
def test_other_read_failures_reach_the_caller(in_payload: bool) -> None:
    """A read the context rejects for another reason than a state no longer retained raises, for the app to decide."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        source._fetch = _Failing(_FrameRecord(5, 50, 60, 60), StatusCode.UNAVAILABLE, in_payload=in_payload)
        with pytest.raises(StatusError) as raised:
            source._read_frame()
        assert raised.value.code == StatusCode.UNAVAILABLE
        if not in_payload:
            with pytest.raises(StatusError) as raised:
                source.read_publication()
            assert raised.value.code == StatusCode.UNAVAILABLE
        source.close()


def _record(frame_id: int, end_ns: int) -> _FrameRecord:
    return _FrameRecord(frame_id, 0, end_ns, end_ns, width=3, height=2, format="rgba8")


def _scripted(frame_id: int, end_ns: int, value: int = 0) -> _Script:
    """A fetch whose newest frame is ``frame_id``, with pixels."""
    record = _record(frame_id, end_ns)
    return _Script(record, _Payload(record, _image(value), "cpu", None))


def test_publications_follow_the_frame_identity_and_a_lower_one_is_a_new_generation() -> None:
    """The sensor's frameId orders publications, whatever the capture end; a lower one is another RenderVar's."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        publications = []
        # A run on a reused stage, or a replacement producer, continues the identity with an earlier capture end.
        for frame_id, end_ns in ((9, 100), (9, 100), (12, 50), (0, 200), (1, 10)):
            source._fetch = _Script(_record(frame_id, end_ns), None)
            publications.append(source.read_publication())
        assert publications == [(1, 10), (1, 10), (1, 13), (2, 1), (2, 2)]
        source.close()


def test_a_new_run_on_a_reused_stage_is_shown() -> None:
    """Frames that end earlier than the shown one are shown when their identity is newer, or restarts lower."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        source._fetch = _scripted(500, 5_000_000_000, 1)
        assert source._read_frame().frame_id == 500
        source._fetch = _scripted(501, 10_000_000, 2)
        frame = source._read_frame()
        assert (frame.frame_id, frame.generation, frame.capture_id) == (501, 1, 502)
        assert source.read_publication() == (1, 502)
        for frame_id in range(3):
            source._fetch = _scripted(frame_id, (frame_id + 1) * 10_000_000, 3)
            frame = source._read_frame()
            assert (frame.frame_id, frame.generation, frame.capture_id) == (frame_id, 2, frame_id + 1)
            assert source.read_publication() == (2, frame_id + 1)
        source.close()


class _Overtaken(_Script):
    """A fetch whose pixel read of ``frame_id`` finishes after another read of the source saw the next frame.

    ``reader`` is the source method that reads meanwhile, as the control thread or another pane's frame thread does.
    """

    def __init__(self, source: SensorOutputSource, frame_id: int, reader: str) -> None:
        super().__init__(_record(frame_id, (frame_id + 1) * 10), None)
        self.source, self.frame_id, self.reader = source, frame_id, reader

    def payload(self, reader: Any, record: _FrameRecord) -> _Payload | None:
        own, self.source._fetch = self.source._fetch, _scripted(self.frame_id + 1, (self.frame_id + 2) * 10)
        getattr(self.source, self.reader)()
        self.source._fetch = own
        return _Payload(self.record, _image(self.frame_id), "cpu", None)


def test_pixels_overtaken_by_a_control_read_are_still_shown() -> None:
    """A control read that sees a newer frame while a pane's pixels are in flight neither hides them nor bumps."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        shown = []
        for frame_id in range(5):
            source._fetch = _Overtaken(source, frame_id, "read_publication")
            frame = source._read_frame()
            shown.append((frame.frame_id, frame.generation, frame.capture_id))
        assert shown == [(frame_id, 1, frame_id + 1) for frame_id in range(5)]
        source._fetch = _Script(_record(5, 60), None)
        assert source.read_publication() == (1, 6)
        source.close()


def test_pixels_overtaken_by_another_pane_keep_the_newer_frame() -> None:
    """Pixels older than the frame another pane showed meanwhile are not shown, and are no new generation."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        source._fetch = _Overtaken(source, 3, "_read_frame")
        frame = source._read_frame()
        assert (frame.frame_id, frame.generation) == (4, 1) and source._frame is frame
        source._fetch = _Script(_record(4, 50), None)
        assert source.read_publication() == (1, 5)
        source.close()


def test_a_view_gets_what_it_sees() -> None:
    """With ``context=``, the publication is what that reader sees; the source-wide value is never changed by it."""
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        source._fetch = _Script(_record(12, 130), None)
        assert source.read_publication() == (1, 13)
        view = object()
        source._fetch = _Script(_record(11, 120), None)
        assert source.read_publication(context=view) == (1, 12)
        source._fetch = _Script(_record(14, 150), None)
        assert source.read_publication(context=view) == (1, 15)
        source._fetch = _Script(None, None)
        assert source.read_publication(context=view) == (1, 13)
        # A lower identity seen by a view, such as an activation's lagging input, is not a new generation.
        source._fetch = _Script(_record(0, 10), None)
        assert source.read_publication(context=view) == (1, 1)
        source._fetch = _Script(_record(12, 130), None)
        assert source.read_publication() == (1, 13)
        source.close()


def test_navigation_and_clicks_match_a_render_product_source() -> None:
    """The sensor source navigates and computes click rays exactly as a RenderProductSource over the product does."""
    with _running() as (_, _view, context):
        navigation = CameraNavigation(path=CAMERA, eye=(4.0, -6.0, 3.0))
        rays: dict[str, Any] = {}
        sources = {
            "sensor": SensorOutputSource(context, PRODUCT),
            "renderer": RenderProductSource(context, PRODUCT, render_var=COLOR),
        }
        for name, source in sources.items():
            with Viewport(source, navigation=navigation, on_click=lambda o, d, n=name: rays.setdefault(n, (o, d))) as v:
                v.navigate({"click": [0.25, 0.75]})
        np.testing.assert_allclose(rays["sensor"][0], rays["renderer"][0])
        np.testing.assert_allclose(rays["sensor"][1], rays["renderer"][1])
        with pytest.raises(ValueError, match="must match"):
            Viewport(SensorOutputSource(context, PRODUCT), navigation=CameraNavigation(path="/Elsewhere"))


class _Host:
    """Stand-in for the camera write of a context: refuses direct writes while ``conflict`` is set, records the rest."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.conflict: StatusCode | None = StatusCode.WRITE_CONFLICT
        self.writes: list[tuple[float, bool, int]] = []
        self.holds: _Holds | None = None
        host = self

        def write(source: Any, camera_path: str, transform: Any, *, context: Any = None) -> None:
            if context is None and host.conflict is not None:
                raise StatusError("refused", host.conflict)
            releases = host.holds.releases if host.holds is not None else -1
            host.writes.append((float(np.reshape(transform, (4, 4))[3, 0]), context is not None, releases))

        monkeypatch.setattr(RenderProductSource, "_write_camera", write)


def _pose(x: float) -> np.ndarray:
    pose = np.eye(4)
    pose[3, 0] = x
    return pose.ravel()


class _Holds:
    """A source lock that counts the times it is released entirely, to tell one lock hold from two."""

    def __init__(self, inner: Any) -> None:
        self.inner, self.releases = inner, 0

    def __enter__(self) -> _Holds:
        self.inner.acquire()
        return self

    def __exit__(self, *exc: object) -> None:
        self.inner.release()
        # _is_owned is a private CPython RLock method; the test needs it to tell an inner release from the last.
        if not self.inner._is_owned():
            self.releases += 1


class _WatchedSource(SensorOutputSource):
    """Records, for each read of a waiting pose, whether the lock was held and how many holds had ended."""

    @property
    def _deferred(self) -> Any:
        value = self.__dict__.get("_waiting")
        holds = self.__dict__.get("_holds")
        if value is not None and holds is not None:
            self.__dict__.setdefault("deferred_reads", []).append(
                (float(value[1][3, 0]), holds.inner._is_owned(), holds.releases)
            )
        return value

    @_deferred.setter
    def _deferred(self, value: Any) -> None:
        self.__dict__["_waiting"] = value


def test_a_refused_pose_is_written_again_in_the_lock_hold_that_finds_it(monkeypatch: pytest.MonkeyPatch) -> None:
    """The waiting pose is read and written in one hold of the source lock, so no newer pose can land in between."""
    host = _Host(monkeypatch)
    with _running() as (_, _view, context):
        source = _WatchedSource(context, PRODUCT)
        source._fetch = _Script(None, None)
        source._write_camera(CAMERA, _pose(1.0))
        host.conflict = None
        host.holds = source.__dict__["_holds"] = source._lock = _Holds(source._lock)
        source.read_publication()
        assert source._deferred is None
        source.__dict__["_holds"] = None
        [(x, scheduled, hold)] = host.writes
        assert (x, scheduled) == (1.0, False)
        assert (1.0, True, hold) in source.deferred_reads
        source.close()


def test_the_newest_pose_wins_over_a_waiting_one(monkeypatch: pytest.MonkeyPatch) -> None:
    """A newer refused pose replaces the waiting one, and a scheduled write of the camera supersedes it."""
    host = _Host(monkeypatch)
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        source._fetch = _Script(None, None)
        source._write_camera(CAMERA, _pose(1.0))
        source._write_camera(CAMERA, _pose(2.0))
        host.conflict = None
        source.read_publication()
        assert [x for x, _, _ in host.writes] == [2.0] and source._deferred is None
        # A pose written into an activation after a refusal leaves nothing for the next direct read to write again.
        host.conflict = StatusCode.WRITE_CONFLICT
        source._write_camera(CAMERA, _pose(3.0))
        source._write_camera(CAMERA, _pose(4.0), context=object())
        host.conflict = None
        source.read_publication()
        assert [(x, scheduled) for x, scheduled, _ in host.writes] == [(2.0, False), (4.0, True)]
        assert source._deferred is None
        source.close()


def test_a_pose_refused_for_another_reason_raises(monkeypatch: pytest.MonkeyPatch) -> None:
    """Only a second write at one input is written again later; any other refusal reaches the caller."""
    host = _Host(monkeypatch)
    host.conflict = StatusCode.UNAVAILABLE
    with _running() as (_, _view, context):
        source = SensorOutputSource(context, PRODUCT)
        with pytest.raises(StatusError) as raised:
            source._write_camera(CAMERA, _pose(1.0))
        assert raised.value.code == StatusCode.UNAVAILABLE and source._deferred is None
        source.close()


@contextmanager
def _served() -> Iterator[tuple[Any, Any, Any, Any]]:
    """Serve the scene from a host stepped by the test, publishing a frame at each step, over loopback gRPC.

    Yields:
        A stage-free remote context, the host run, the host's context, and the list of published frame identities.
    """
    from isaacsim.context.remote import make_remote_context
    from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
    from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig

    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_SCENE)
    hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
    published: list[int] = []
    try:
        with make_simulation(stage.stage_id) as host:
            host.create()
            host.attach_participant("sensors", position=1)
            sensors = host.bind_view(SimulationViewContext("sensors", rate=RationalRate(100)))

            def publish() -> None:
                while sensors.step():
                    _publish(sensors, len(published), _image(len(published) % 256))
                    published.append(len(published))

            worker = threading.Thread(target=publish)
            worker.start()
            try:
                listener = GrpcListener.create(GrpcListenerConfig())
                with SimulationServer.start(host, hosted, SimulationServerConfig("sensor-view", [listener])):
                    connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                    context = make_remote_context(connection, "sensor-view", stage_free=True)
                    try:
                        host.step(_TICK_NS)
                        host.step(_TICK_NS)
                        yield context, host, hosted, published
                    finally:
                        context.close()
            finally:
                host.stop()
                worker.join(timeout=30)
                assert not worker.is_alive()
    finally:
        hosted.close()
        stage.close()


def _camera_eye(context: Any) -> np.ndarray:
    return world_matrix(context, CAMERA)[3, :3]


def test_a_stage_free_remote_viewer_shows_frames_navigates_and_survives_write_conflicts() -> None:
    """A stage-free viewer process finds the product, reads its frames, moves the host's camera and clicks."""
    with _served() as (context, host, hosted, published):
        rays = []
        source = SensorOutputSource(context, PRODUCT)
        assert source.render_var == COLOR
        navigation = CameraNavigation(path=CAMERA, eye=(4.0, -6.0, 3.0))
        with Viewport(source, navigation=navigation, on_click=lambda o, d: rays.append((o, d))) as viewport:
            frame = source._read_frame()
            assert frame is not None and frame.frame_id in published and frame.capture_id == frame.frame_id + 1
            viewport.navigate({"click": [0.5, 0.5]})
            np.testing.assert_allclose(rays[0][0], navigation.eye)
            # The first flush writes the initial pose to the host; a second pose before the host advances is the
            # same row and field at one input, which the host refuses. The source keeps it and writes it later.
            assert viewport.flush_camera() and source._deferred is None
            viewport.navigate({"orbit": [90.0, 0.0]})
            assert viewport.flush_camera() and source._deferred is not None
            # Written again before each read; refused again until the host advances.
            assert source.read_publication()[1] >= 1 and source._deferred is not None
            host.step(_TICK_NS)
            source.read_publication()
            assert source._deferred is None
            host.step(_TICK_NS)
            expected = np.reshape(viewport._orbit.matrix(), (4, 4))[3, :3]
            np.testing.assert_allclose(_camera_eye(hosted), expected, atol=1e-6)


def test_close_waits_for_a_running_remote_read_while_the_camera_is_written() -> None:
    """A frame read blocked in the fetch does not stop a camera write, and close waits for the read to finish."""
    with _served() as (context, host, _hosted, _published):
        source = SensorOutputSource(context, PRODUCT)
        entered, release = threading.Event(), threading.Event()
        inner = source._fetch

        class _Blocking(_Spy):
            def latest(self, reader: Any) -> _FrameRecord | None:
                entered.set()
                assert release.wait(timeout=20)
                return inner.latest(reader)

        source._fetch = _Blocking(inner)
        viewport = Viewport(source, navigation=CameraNavigation(path=CAMERA, eye=(4.0, -6.0, 3.0)))
        results: dict[str, Any] = {}
        reader = threading.Thread(target=lambda: results.setdefault("frame", source._read_frame()))
        reader.start()
        assert entered.wait(timeout=20)
        assert viewport.flush_camera()
        closer = threading.Thread(target=viewport.close)
        closer.start()
        closer.join(timeout=0.5)
        assert closer.is_alive(), "close returned while a read was running"
        release.set()
        reader.join(timeout=20)
        closer.join(timeout=20)
        assert not reader.is_alive() and not closer.is_alive()
        assert results["frame"] is not None and source.context is None
        host.step(_TICK_NS)


def test_a_pane_shows_frames_while_control_reads_overtake_slow_pixel_reads() -> None:
    """A remote viewer whose pixel reads outlast the frame period still shows frames while control polls publications.

    The control thread reads publications every 5 ms and the host steps every 10 ms, while each pixel read takes 30 ms,
    as the viewer's control loop and frame thread do over a slow link.
    """
    import time

    with _served() as (context, host, _hosted, _published):
        source = SensorOutputSource(context, PRODUCT)
        inner = source._fetch

        class _Slow(_Spy):
            def payload(self, reader: Any, record: _FrameRecord) -> _Payload | None:
                # The state is read first; its pixels then take 30 ms to arrive, as over a slow link.
                payload = inner.payload(reader, record)
                time.sleep(0.03)
                return payload

        source._fetch = _Slow(inner)
        stop = threading.Event()
        errors: list[BaseException] = []

        def loop(action: Any, period: float) -> None:
            try:
                while not stop.is_set():
                    action()
                    time.sleep(period)
            except BaseException as error:  # noqa: BLE001 - reported by the test below
                errors.append(error)

        threads = [
            threading.Thread(target=loop, args=(source.read_publication, 0.005)),
            threading.Thread(target=loop, args=(lambda: host.step(_TICK_NS), 0.01)),
        ]
        for thread in threads:
            thread.start()
        try:
            frames = [source._read_frame() for _ in range(20)]
        finally:
            stop.set()
            for thread in threads:
                thread.join(timeout=20)
        assert not errors and not any(thread.is_alive() for thread in threads)
        shown = [frame for frame in frames if frame is not None]
        assert shown and len({frame.frame_id for frame in shown}) > 1
        assert all(frame.generation == 1 for frame in shown)
        source.close()
