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
"""Tests for reading the current frames that sensors publish on their RenderVars."""

from __future__ import annotations

import contextlib

# Isaac Sim's native libraries first: they need Isaac Sim's OpenUSD build loaded before any other.
import isaacsim.usd.ovstage  # noqa: F401
import numpy as np
import pytest

simulation_module = pytest.importorskip("isaacsim.simulation")
usd_context = pytest.importorskip("isaacsim.context.usd")
local_context = pytest.importorskip("isaacsim.context.local")

import isaacsim.common.exceptions as exceptions  # noqa: E402
from isaacsim.common.interfaces import Query  # noqa: E402
from isaacsim.sensors.outputs import (  # noqa: E402
    OutputFieldStatus,
    OutputFrame,
    OutputFrameStatus,
    OutputSelection,
    read_output_frames,
)
from isaacsim.sensors.outputs.bindings._bindings import (  # noqa: E402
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


def _render_vars(stage, sources: dict[str, str | None]) -> None:
    """Define a RenderVar at each path, with the ``sourceName`` given, or none for None."""
    for path, source in sources.items():
        stage.define_prim(path, "RenderVar")
        if source is not None:
            stage.write([path], "sourceName", [source])


@contextlib.contextmanager
def _running(sources: dict[str, str | None], prims: dict[str, str] | None = None):
    """Run a simulation over the RenderVars given, after the other prims, and yield it, its view and a context."""
    stage = usd_context.make_usd_context(usd_context.Backend.OVSTAGE)
    stage.create()
    for path, prim_type in (prims or {}).items():
        stage.define_prim(path, prim_type)
    _render_vars(stage, sources)
    simulation = simulation_module.make_simulation(stage.stage_id)
    simulation.create()
    simulation.attach_participant("sensors", position=1)
    simulation.play()
    view = simulation.bind_view(
        simulation_module.SimulationViewContext("sensors", rate=simulation_module.RationalRate(60))
    )
    # While the run is in progress, a context over the stage serves the published state.
    context = local_context.make_local_context(stage.stage_id, usd_context.Backend.OVSTAGE)
    try:
        yield simulation, view, context
    finally:
        context.close()
        simulation.close()
        stage.close()


def _publish(view, path: str, frame_id: int, valid: bool, force: np.ndarray | None) -> None:
    """Write one frame of a composite ``imu`` output, as the sensor participant does."""
    view.write([path], FRAME_VALID_ATTRIBUTE, np.array([valid]))
    view.write([path], FRAME_ID_ATTRIBUTE, np.array([frame_id], dtype=np.uint64))
    view.write([path], FRAME_START_TIME_ATTRIBUTE, np.array([(frame_id - 1) * 10_000_000], dtype=np.int64))
    view.write([path], FRAME_END_TIME_ATTRIBUTE, np.array([frame_id * 10_000_000], dtype=np.int64))
    view.write([path], FRAME_SCHEMA_VERSION_ATTRIBUTE, np.array([OUTPUT_SCHEMA_VERSION], dtype=np.uint32))
    shape = [MISSING_DIMENSION] if force is None else list(force.shape)
    values = np.zeros((1, 0), dtype=np.float32) if force is None else force.reshape(1, -1).astype(np.float32)
    view.write([path], output_attribute("imu", "SpecificForce", VALUE_SUFFIX), values)
    view.write([path], output_attribute("imu", "SpecificForce", SHAPE_SUFFIX), np.array([shape], dtype=np.int64))
    view.write([path], output_attribute("imu", "Rate", VALUE_SUFFIX), np.array([200.0]))


def test_frames_read_from_one_state_with_each_tensor_in_its_shape() -> None:
    with _running({"/Imu0": "imu", "/Imu1": "imu", "/Other": None}) as (_, view, context):
        assert view.step()
        _publish(view, "/Imu0", 1, True, np.array([[0.0, 0.0, 9.81]]))
        _publish(view, "/Imu1", 1, True, None)
        assert view.step()
        _publish(view, "/Imu0", 2, False, None)
        _publish(view, "/Imu1", 2, True, np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]))
        assert view.step()

        frames = read_output_frames(context, ["/Imu1", "/Imu0", "/Other"], ["SpecificForce", "Rate"])
        assert frames.time > 0
        assert [frame.path for frame in frames.frames] == ["/Imu1", "/Imu0", "/Other"]
        imu1, imu0, other = frames.frames
        assert imu1.valid and imu1.frame_id == 2
        assert (imu1.start_time, imu1.end_time) == (10_000_000, 20_000_000)
        assert imu1.field("SpecificForce").numpy().tolist() == [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]
        assert imu1.field("Rate").numpy().tolist() == [200.0]
        assert [field.name for field in imu1.fields] == ["SpecificForce", "Rate"]
        # An invalid frame names its publication only.
        assert not imu0.valid and imu0.frame_id == 2
        assert imu0.field("SpecificForce") is None
        assert imu0.status == OutputFrameStatus.INVALID
        assert imu0.fields[0].status == OutputFieldStatus.FRAME_NOT_VALID
        # A RenderVar that nothing published on has no frame, and needs no sourceName.
        assert not other.valid and other.frame_id is None
        assert other.status == OutputFrameStatus.UNPUBLISHED
        assert imu1.fields[0].status == OutputFieldStatus.PRESENT
        # A field the AOV does not have is not held; one marked missing is missing.
        statuses = read_output_frames(context, ["/Imu1"], ["Rate", "Rat"]).frames[0].fields
        assert [field.status for field in statuses] == [OutputFieldStatus.PRESENT, OutputFieldStatus.NOT_HELD]

        # A participant's view reads the frames in its activation's input.
        own = read_output_frames(view, ["/Imu0", "/Imu1"], ["SpecificForce"])
        assert own.frames[0].frame_id == 2

        # RenderVars read different fields together, one selection each.
        mixed = read_output_frames(
            context, [OutputSelection("/Imu1", ["Rate"]), OutputSelection("/Imu0", ["SpecificForce"])]
        ).frames
        assert [frame.path for frame in mixed] == ["/Imu1", "/Imu0"]
        assert mixed[0].field("Rate").numpy().tolist() == [200.0]
        assert mixed[1].fields[0].name == "SpecificForce"
        with pytest.raises(exceptions.StatusError) as twice:
            read_output_frames(context, [OutputSelection("/Imu0"), OutputSelection("/Imu0")])
        assert twice.value.code == exceptions.StatusCode.INVALID_ARGUMENT

        with pytest.raises(exceptions.StatusError) as repeated:
            read_output_frames(context, ["/Imu0"], ["Rate", "Rate"])
        assert repeated.value.code == exceptions.StatusCode.INVALID_ARGUMENT

        # A string where the fields go is refused, not read as a list of one-letter fields.
        with pytest.raises(TypeError):
            read_output_frames(context, ["/Imu0"], "imu")
        with pytest.raises(TypeError):
            OutputSelection("/Imu0", "imu")


def _write_field(view, path: str, field: str, values: np.ndarray, shape: list[int]) -> None:
    """Write one tensor field of the ``imu`` output: its flat values and its logical shape."""
    view.write([path], output_attribute("imu", field, VALUE_SUFFIX), values.reshape(1, -1).astype(np.float32))
    view.write([path], output_attribute("imu", field, SHAPE_SUFFIX), np.array([shape], dtype=np.int64).reshape(1, -1))


def test_fields_of_any_rank_read_and_a_malformed_render_var_reads_alone() -> None:
    with _running({"/Imu": "imu", "/Torn": "imu"}) as (_, view, context):
        assert view.step()
        for path in ("/Imu", "/Torn"):
            _publish(view, path, 1, True, np.array([[0.0, 0.0, 9.0]]))
        # Warp holds 1 to 4 dimensions; a scalar of 0 dimensions and a tensor of 5 read as NumPy arrays.
        _write_field(view, "/Imu", "Scalar", np.array([7.0]), [])
        cube = np.arange(8, dtype=np.float32).reshape(1, 2, 1, 2, 2)
        _write_field(view, "/Imu", "Cube", cube, list(cube.shape))
        # /Torn's shape holds three values, but it has two.
        _write_field(view, "/Torn", "Scalar", np.array([1.0, 2.0]), [1, 3])
        assert view.step()

        imu, torn = read_output_frames(context, ["/Imu", "/Torn"], ["SpecificForce", "Scalar", "Cube"]).frames
        assert imu.status == OutputFrameStatus.VALID and imu.error == ""
        scalar = imu.field("Scalar")
        assert isinstance(scalar, np.ndarray) and scalar.shape == () and float(scalar) == 7.0
        read_cube = imu.field("Cube")
        assert isinstance(read_cube, np.ndarray) and read_cube.shape == cube.shape
        np.testing.assert_array_equal(read_cube, cube)
        assert imu.fields[2].values.shape == cube.shape
        # Within warp's ranks, values stay warp arrays.
        assert imu.field("SpecificForce").numpy().tolist() == [[0.0, 0.0, 9.0]]

        assert torn.status == OutputFrameStatus.MALFORMED and not torn.valid
        assert "/Torn" in torn.error
        assert [field.status for field in torn.fields] == [OutputFieldStatus.FRAME_NOT_VALID] * 3
        assert torn.field("SpecificForce") is None


def _fields(frame: OutputFrame) -> list[tuple]:
    """Describe each field of a frame by its name and status, and its values' shape, element type and contents."""
    described = []
    for field in frame.fields:
        if field.values is None:
            described.append((field.name, field.status))
            continue
        values = field.values if isinstance(field.values, np.ndarray) else field.values.numpy()
        described.append((field.name, field.status, values.shape, values.dtype, values.tolist()))
    return described


def test_a_context_reads_the_frames_as_published_during_and_after_a_run() -> None:
    # A context lays out each array of a frame as a column of one component, shapes included.
    with _running({"/Imu": "imu"}) as (simulation, view, context):
        assert view.step()
        _publish(view, "/Imu", 1, True, np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]))
        # A one-element tensor, an empty one, one marked missing, and one of no dimensions; `Rate` is a parameter.
        _write_field(view, "/Imu", "One", np.array([5.0]), [1])
        _write_field(view, "/Imu", "Empty", np.zeros(0), [0, 3])
        _write_field(view, "/Imu", "Missing", np.zeros(0), [MISSING_DIMENSION])
        _write_field(view, "/Imu", "Scalar", np.array([7.0]), [])
        assert view.step()
        names = ["SpecificForce", "One", "Empty", "Missing", "Scalar", "Rate", "Absent"]
        present, missing, absent = OutputFieldStatus.PRESENT, OutputFieldStatus.MISSING, OutputFieldStatus.NOT_HELD
        # Each field as published: its values in their logical shape and element type.
        expected = [
            ("SpecificForce", present, (2, 3), np.dtype(np.float32), [[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]),
            ("One", present, (1,), np.dtype(np.float32), [5.0]),
            ("Empty", present, (0, 3), np.dtype(np.float32), []),
            ("Missing", missing),
            ("Scalar", present, (), np.dtype(np.float32), 7.0),
            ("Rate", present, (1,), np.dtype(np.float64), [200.0]),
            ("Absent", absent),
        ]

        # While the run is in progress, the context serves the published state; after it ends, the stage.
        for stop in (False, True):
            if stop:
                simulation.stop()
            frame = read_output_frames(context, ["/Imu"], names).frames[0]
            assert frame.status == OutputFrameStatus.VALID, frame.error
            assert (frame.frame_id, frame.start_time, frame.end_time) == (1, 0, 10_000_000)
            assert _fields(frame) == expected
            # A one-element tensor keeps its shape column's dimensions, as a scalar parameter reads as one value.
            assert frame.field("One").numpy().shape == (1,) and frame.field("Rate").numpy().shape == (1,)
            assert frame.field("Empty").numpy().shape == (0, 3)
            assert frame.field("Scalar").shape == ()


# Simple outputs of different AOVs, each with its own element type and shape: an image, a depth map and an IMU vector.
_SIMPLE_OUTPUTS = {
    "/Render/LdrColor": ("LdrColor", np.arange(16, dtype=np.uint8).reshape(2, 2, 4)),
    "/Render/Depth": ("DistanceToImagePlaneSD", np.array([[1.5], [2.5]], dtype=np.float32)),
    "/Render/Force": ("SpecificForce", np.array([0.5, -0.25, 9.81], dtype=np.float32)),
}


def _publish_simple(view, path: str, source: str, values: np.ndarray) -> None:
    """Write one valid frame of a simple output, as the sensor participant does."""
    view.write([path], FRAME_VALID_ATTRIBUTE, np.array([True]))
    view.write([path], FRAME_ID_ATTRIBUTE, np.array([1], dtype=np.uint64))
    view.write([path], FRAME_START_TIME_ATTRIBUTE, np.array([0], dtype=np.int64))
    view.write([path], FRAME_END_TIME_ATTRIBUTE, np.array([10_000_000], dtype=np.int64))
    view.write([path], FRAME_SCHEMA_VERSION_ATTRIBUTE, np.array([OUTPUT_SCHEMA_VERSION], dtype=np.uint32))
    view.write([path], output_attribute(source, SIMPLE_FIELD, VALUE_SUFFIX), values.reshape(1, -1))
    view.write([path], output_attribute(source, SIMPLE_FIELD, SHAPE_SUFFIX), np.array([values.shape], dtype=np.int64))


def _check_simple(frames) -> None:
    """Check that each frame holds its simple output in its own element type and shape."""
    assert [frame.path for frame in frames.frames] == list(_SIMPLE_OUTPUTS)
    for frame, (_, values) in zip(frames.frames, _SIMPLE_OUTPUTS.values(), strict=True):
        assert frame.status == OutputFrameStatus.VALID, frame.error
        read = frame.field().numpy()
        assert (read.dtype, read.shape) == (values.dtype, values.shape)
        np.testing.assert_array_equal(read, values)


def test_simple_outputs_of_different_aovs_and_types_read_together() -> None:
    paths = list(_SIMPLE_OUTPUTS)
    sources = {path: source for path, (source, _) in _SIMPLE_OUTPUTS.items()}
    with _running(sources, {"/Render": "Scope"}) as (simulation, view, context):
        assert view.step()
        for path, (source, values) in _SIMPLE_OUTPUTS.items():
            _publish_simple(view, path, source, values)
        assert view.step()
        published = simulation.current_time

        # Through the participant's view, a context serving the run, and a context at a time.
        _check_simple(read_output_frames(view, paths))
        _check_simple(read_output_frames(context, paths))
        _check_simple(read_output_frames(context, paths, time=published))
        # While the run is paused, and after it ends, the context reads the stage.
        simulation.pause()
        _check_simple(read_output_frames(context, paths))
        simulation.stop()
        _check_simple(read_output_frames(context, paths))


def test_a_render_var_reads_the_aov_its_source_name_selects() -> None:
    color = np.arange(4, dtype=np.uint8).reshape(1, 1, 4)
    # /Unnamed is a RenderVar without an authored sourceName, /Xform a prim without one at all.
    sources = {"/Color": "LdrColor", "/Other": "LdrColor", "/Unnamed": None}
    with _running(sources, {"/Xform": "Xform"}) as (simulation, view, context):
        assert view.step()
        for path in ("/Color", "/Other", "/Unnamed", "/Xform"):
            _publish_simple(view, path, "LdrColor", color)
        assert view.step()
        published = simulation.current_time

        # A valid frame on a RenderVar without a sourceName to select its AOV is malformed; the others read normally.
        for data in (view, context):
            current, unnamed, xform = read_output_frames(data, ["/Color", "/Unnamed", "/Xform"]).frames
            assert current.status == OutputFrameStatus.VALID, current.error
            for frame in (unnamed, xform):
                assert frame.status == OutputFrameStatus.MALFORMED
                assert frame.path in frame.error and "sourceName" in frame.error
                assert [field.status for field in frame.fields] == [OutputFieldStatus.FRAME_NOT_VALID]
            # Read without fields, a valid frame needs no sourceName.
            assert read_output_frames(data, ["/Xform"], []).frames[0].status == OutputFrameStatus.VALID

        # /Other then selects another AOV, whose fields the frame published before does not hold.
        context.write(["/Other"], "sourceName", ["DistanceToImagePlaneSD"])
        assert view.step()
        for data in (view, context):
            current, other = read_output_frames(data, ["/Color", "/Other"]).frames
            np.testing.assert_array_equal(current.field().numpy(), color)
            assert other.status == OutputFrameStatus.VALID
            assert other.fields[0].status == OutputFieldStatus.NOT_HELD and other.field() is None
        # A read at the earlier time reads the frames of that time with each RenderVar's sourceName as now authored:
        # /Color, whose sourceName did not change, reads as before.
        current, other = read_output_frames(context, ["/Color", "/Other"], time=published).frames
        np.testing.assert_array_equal(current.field().numpy(), color)
        assert other.status == OutputFrameStatus.VALID and other.fields[0].status == OutputFieldStatus.NOT_HELD


def test_filters_that_select_no_render_var_read_no_frames_through_an_idle_context() -> None:
    stage = usd_context.make_usd_context(usd_context.Backend.OVSTAGE)
    stage.create()
    _render_vars(stage, {"/Color": "LdrColor"})
    # No simulation runs, so the context reads the stage, where nothing was published.
    context = local_context.make_local_context(stage.stage_id, usd_context.Backend.OVSTAGE)
    try:
        for fields in ([SIMPLE_FIELD], []):
            assert read_output_frames(context, Query().has(FRAME_VALID_ATTRIBUTE), fields).frames == []
    finally:
        context.close()
        stage.close()
