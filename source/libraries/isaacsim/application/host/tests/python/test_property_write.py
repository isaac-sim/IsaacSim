# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Validate complete property batches before native publication."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
from isaacsim.application.host.impl.external_client import ExternalWrite, validate_writes
from isaacsim.application.host.impl.property_write import prepare_properties
from isaacsim.application.host.impl.stage_access import StageAccess
from isaacsim.application.host.impl.transport import ServiceError
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim_test import SIMULATION_STAGE_HEADER


def prepare(
    values: dict, writes: list, *, component: int | None = None, metadata: dict | None = None, arms: dict | None = None
) -> tuple:
    """Prepare an isolated batch against native-shaped arrays, optional declarations and the server's arms."""

    def read(paths: list[str], name: str) -> object:
        selected = [values[path, name] for path in paths]
        if isinstance(selected[0], np.ndarray):
            if any(value.dtype != selected[0].dtype or value.shape != selected[0].shape for value in selected):
                raise StatusError("Mixed storage layouts", StatusCode.INVALID_ARGUMENT)
            return np.stack(selected)
        return selected

    view = SimpleNamespace(read=read, write=Mock())
    world = SimpleNamespace(
        authoring=SimpleNamespace(attributes=lambda path: metadata) if metadata is not None else None
    )
    stage = StageAccess(SimpleNamespace())
    try:
        publication = prepare_properties(stage, world, view, writes, authoring=None, component=component, arms=arms)
    except ServiceError:
        view.write.assert_not_called()
        raise
    return publication, view


def test_nonfinite_current_values_can_be_repaired() -> None:
    """Type inference must not serialize NaN or infinity from the current value."""
    for current in (np.nan, np.inf, -np.inf):
        apply, view = prepare(
            {("/A", "size"): np.array(current)}, [ExternalWrite(("/A",), "size", np.array([2.0]), "double")]
        )
        apply()
        np.testing.assert_array_equal(view.write.call_args.args[2], [2])


def test_component_merges_each_current_row_and_preserves_unedited_nonfinite_half() -> None:
    """Placeholders cannot overwrite a different prim's lanes, including non-finite retained lanes."""
    values = {
        ("/A", "value"): np.array([1, 2, np.nan], dtype=np.float16),
        ("/B", "value"): np.array([4, 5, 6], dtype=np.float16),
    }
    apply, view = prepare(
        values,
        [ExternalWrite(("/A", "/B"), "value", np.array([[9, 0, 0], [9, 0, 0]], dtype=np.float16), "half3")],
        component=0,
    )
    apply()
    np.testing.assert_array_equal(view.write.call_args.args[2], [[9, 2, np.nan], [9, 5, 6]])


def test_component_edit_authors_unedited_nonfinite_lanes(tmp_path: Path) -> None:
    """A component edit with durable authoring authors the merged value, keeping an unedited NaN lane.

    Args:
        tmp_path: Temporary scene directory.
    """
    from isaacsim.viewports.authoring import AuthoringSession
    from pxr import Sdf, Usd

    path = tmp_path / "scene.usda"
    stage = Usd.Stage.CreateNew(str(path))
    stage.DefinePrim("/A", "Xform").CreateAttribute("value", Sdf.ValueTypeNames.Half3).Set((1, 2, float("nan")))
    stage.GetRootLayer().Save()
    session = AuthoringSession(str(path))
    current = {("/A", "value"): np.array([1, 2, np.nan], dtype=np.float16)}
    view = SimpleNamespace(read=lambda paths, name: np.stack([current[item, name] for item in paths]), write=Mock())
    publish = prepare_properties(
        StageAccess(SimpleNamespace()),
        SimpleNamespace(authoring=session),
        view,
        [ExternalWrite(("/A",), "value", np.array([[9, 0, 0]], dtype=np.float16), "half3")],
        authoring=session,
        component=0,
    )
    publish()
    authored = session.stage.GetPrimAtPath("/A").GetAttribute("value").Get()
    assert tuple(authored)[:2] == (9.0, 2.0) and np.isnan(authored[2])
    np.testing.assert_array_equal(view.write.call_args.args[2], [[9, 2, np.nan]])
    assert session.revision == 1


@pytest.mark.parametrize(
    "failure", ["type", "component", "allowed", "empty_allowed", "stack", "shape", "derived", "matrix_component"]
)
def test_rejected_batches_do_not_publish(failure: str) -> None:
    """Exercise each rejection before a publication callback can be returned."""
    name, kind, component, metadata = "value", "double3", None, None
    values = {("/A", name): np.array([1.0, 2.0, 3.0]), ("/B", name): np.array([4.0, 5.0, 6.0])}
    rows = np.array([[9.0, 8.0, 7.0], [9.0, 8.0, 7.0]])
    if failure == "type":
        kind = "float3"
    elif failure == "component":
        component = 3
    elif failure in ("allowed", "empty_allowed"):
        name, kind = "mode", "token"
        values = {("/A", name): "a", ("/B", name): "b"}
        rows = ["c", "c"]
        metadata = {
            name: {
                "type_name": "token",
                "writable": True,
                "allowed_values": [] if failure == "empty_allowed" else ["a", "b"],
            }
        }
    elif failure in ("stack", "derived"):
        name = "xformOp:translate"
        values = {(path, name): value for (path, _), value in values.items()}
    elif failure == "shape":
        values["/B", name] = np.array([1.0, 2.0])
        metadata = {name: {"type_name": "double3", "writable": True}}
    elif failure == "matrix_component":
        values = {(path, name): np.eye(4) for path in ("/A", "/B")}
        kind, rows, component = "matrix4d", np.array([np.eye(4).reshape(-1)] * 2), 0
    writes = [ExternalWrite(("/A", "/B"), name, rows, kind)]
    if failure == "derived":
        writes = [
            ExternalWrite(("/B",), name, rows[:1], kind),
            ExternalWrite(("/A",), "omni:xform", np.eye(4).reshape(1, 16), "matrix4d"),
        ]
    with pytest.raises(ServiceError) as error:
        prepare(values, writes, component=component, metadata=metadata)
    assert error.value.code in ("INVALID_ARGUMENT", "NOT_SUPPORTED")


@pytest.mark.parametrize(
    ("current", "kind", "arm", "component", "value", "written"),
    [
        (np.array([1.0, 2.0, 3.0], np.float32), "float3", None, 1, [0, 9, 0], [1, 9, 3]),
        (np.array([1.0, 2.0, 3.0], np.float32), "float_array", "packed_float_array", 2, [0, 0, 9], [1, 2, 9]),
        (
            np.array([[1.0], [2.0], [3.0]], np.float32),
            "float_array",
            "packed_float_array",
            1,
            [0, 9, 0],
            [[1], [9], [3]],
        ),
        (np.array([5.0], np.float32), "float_array", "packed_float_array", 0, [9], [9]),
        (np.array(2.0), "double", None, 0, 9.0, 9.0),
        (np.array(True), "bool", None, 0, False, False),
        (np.array([True, True]), "bool_array", "packed_bool_array", 1, [True, False], [True, False]),
        (
            np.array([2**53 + 1, 7], np.int64),
            "int64_array",
            "packed_int64_array",
            1,
            [0, 2**53 + 3],
            [2**53 + 1, 2**53 + 3],
        ),
    ],
)
def test_component_edits_follow_the_stored_shape(
    current: np.ndarray, kind: str, arm: str | None, component: int, value: object, written: object
) -> None:
    """A scalar edits lane 0; a vector or a one-dimensional array, past a trailing unit axis, edits one element.

    Args:
        current: The stored value, without the prim axis.
        kind: The packed kind the write carries.
        arm: The server's wire arm, or None.
        component: The edited component.
        value: The written value.
        written: The value the runtime receives, without the prim axis.
    """
    arms = None if arm is None else {("/A", "value"): arm}
    rows = np.array([value], dtype=current.dtype)
    apply, view = prepare(
        {("/A", "value"): current}, [ExternalWrite(("/A",), "value", rows, kind)], component=component, arms=arms
    )
    apply()
    stored = view.write.call_args.args[2]
    assert stored.dtype == current.dtype and stored.shape == (1, *current.shape)
    assert stored[0].tolist() == written


@pytest.mark.parametrize(
    ("current", "kind", "arm", "component"),
    [
        (np.array(2.0), "double", None, 1),
        (np.array([1.0, 2.0, 3.0], np.float32), "float3", None, 3),
        (np.array([[1.0, 2.0, 3.0]], np.float32), "float3_array", "packed_float3_array", 0),
        (np.eye(4), "matrix4d", None, 0),
        (np.eye(4).reshape(16), "matrix4d", "packed_matrix4d", 0),
        (np.array([[[1.0], [2.0]]]), "double_array", "packed_double_array", 0),
    ],
)
def test_component_edits_outside_the_stored_shape_are_refused(
    current: np.ndarray, kind: str, arm: str | None, component: int
) -> None:
    """A scalar's lane 1, an element past the end, an array of vectors, a matrix and a nested array are refused.

    Args:
        current: The stored value, without the prim axis.
        kind: The packed kind the write carries.
        arm: The server's wire arm, or None.
        component: The edited component.
    """
    arms = None if arm is None else {("/A", "value"): arm}
    rows = current.reshape(1, -1) if kind == "matrix4d" else current.reshape(1, *current.shape)
    with pytest.raises(ServiceError, match="no editable component"):
        prepare(
            {("/A", "value"): current}, [ExternalWrite(("/A",), "value", rows, kind)], component=component, arms=arms
        )


def test_text_component_edits_take_lane_zero_only() -> None:
    """A token edits lane 0 as its whole value; a token array has no component."""
    arms = {("/A", "mode"): "packed_token", ("/A", "tags"): "packed_token_array"}
    apply, view = prepare(
        {("/A", "mode"): "a"}, [ExternalWrite(("/A",), "mode", ["b"], "token")], component=0, arms=arms
    )
    apply()
    assert view.write.call_args.args[2] == ["b"]
    for component in (0, 1):
        with pytest.raises(ServiceError, match="no editable component"):
            prepare(
                {("/A", "tags"): ["x", "y"]},
                [ExternalWrite(("/A",), "tags", [["x", "z"]], "token_array")],
                component=component,
                arms=arms,
            )


def test_writes_require_the_stored_kind() -> None:
    """The server's arm names the kind: an unauthored ``float[3]`` is ``float_array``, not ``float3``."""
    values = {("/A", "arr3"): np.array([1.0, 2.0, 3.0], np.float32)}
    rows = np.array([[4.0, 5.0, 6.0]], np.float32)
    arms = {("/A", "arr3"): "packed_float_array"}
    with pytest.raises(ServiceError, match="requires packed_float_array"):
        prepare(values, [ExternalWrite(("/A",), "arr3", rows, "float3")], arms=arms)
    apply, view = prepare(values, [ExternalWrite(("/A",), "arr3", rows, "float_array")], arms=arms)
    apply()
    assert view.write.call_args.args[2].tolist() == [[4, 5, 6]]
    # Without an arm, the value's own layout decides, as before.
    with pytest.raises(ServiceError, match="requires packed_float3"):
        prepare(values, [ExternalWrite(("/A",), "arr3", rows, "float_array")])


def test_plain_validation_requires_the_stored_kind() -> None:
    """Validation without a property transaction takes the arm too, and the value's layout where it has none."""
    view = SimpleNamespace(read=lambda paths, name: np.ones((1, 3), np.float32))
    write = ExternalWrite(("/A",), "arr3", np.zeros((1, 3), np.float32), "float_array")
    validate_writes(view, [write], {("/A", "arr3"): "packed_float_array"})
    with pytest.raises(ServiceError, match="requires packed_float3"):
        validate_writes(view, [write])


def test_a_declared_string_is_not_written_as_a_token() -> None:
    """A string the authoring session declares keeps ``string`` where the runtime names its text ``token``."""
    values = {("/A", "label"): "abc"}
    metadata = {"label": {"type_name": "string", "writable": True}}
    arms = {("/A", "label"): "packed_token"}
    with pytest.raises(ServiceError, match="requires packed_string"):
        prepare(values, [ExternalWrite(("/A",), "label", ["xyz"], "token")], metadata=metadata, arms=arms)
    apply, view = prepare(values, [ExternalWrite(("/A",), "label", ["xyz"], "string")], metadata=metadata, arms=arms)
    apply()
    assert view.write.call_args.args[2] == ["xyz"]


def test_storage_dtypes_are_not_promoted() -> None:
    """Declared types can match while underlying prim storage uses distinct dtypes."""
    values = {
        ("/A", "value"): np.array([1, 2, 3], dtype=np.float32),
        ("/B", "value"): np.array([4, 5, 6], dtype=np.float64),
    }
    apply, view = prepare(
        values,
        [ExternalWrite(("/A", "/B"), "value", np.array([[10.0, 20.0, 30.0]] * 2), "double3")],
        metadata={"value": {"type_name": "double3", "writable": True}},
    )
    apply()
    calls = view.write.call_args_list
    assert [call.args[0] for call in calls] == [["/A"], ["/B"]]
    assert [call.args[2].dtype for call in calls] == [np.dtype("float32"), np.dtype("float64")]


def test_runtime_storage_overflow_is_rejected_before_publication() -> None:
    """A declared double cannot overflow narrower runtime storage during preparation."""
    with pytest.raises(ServiceError, match="overflow"):
        prepare(
            {("/A", "value"): np.array(1, dtype=np.float32)},
            [ExternalWrite(("/A",), "value", np.array([1e100]), "double")],
            metadata={"value": {"type_name": "double", "writable": True}},
        )


def test_dtype_groups_publish_through_a_native_view() -> None:
    """Publish disjoint rows of one attribute using their actual native storage dtypes."""
    from isaacsim.application.host.impl.world import World
    from isaacsim.simulation import RationalRate

    world = World.open(
        SIMULATION_STAGE_HEADER
        + 'def Xform "A" {\n float3 value = (1,2,3)\n}\ndef Xform "B" {\n double3 value = (4,5,6)\n}',
        scene="",
        rate=RationalRate(60),
    )
    # Simulate one declared wire type over distinct native storage types. Reads and writes
    # below use the real participant view; only the metadata declaration is supplied here.
    policy = SimpleNamespace(
        authoring=SimpleNamespace(attributes=lambda path: {"value": {"type_name": "double3", "writable": True}})
    )
    stage = StageAccess(SimpleNamespace())
    try:
        writes = [ExternalWrite(("/A", "/B"), "value", np.array([[10.0, 20.0, 30.0], [40.0, 50.0, 60.0]]), "double3")]
        future = world.external_client.write(
            writes,
            prepare=lambda view, batch: prepare_properties(stage, policy, view, batch, authoring=None, component=None),
        )
        world.step_frame()
        future.result(timeout=2)
        for path, dtype, expected in [("/A", np.float32, [10, 20, 30]), ("/B", np.float64, [40, 50, 60])]:
            actual = world.published.read([path], "value").numpy()
            assert actual.dtype == dtype
            np.testing.assert_array_equal(actual, [expected])
        assert world.external_client._commands.failure is None
    finally:
        world.close()


def test_native_view_rejects_repeated_prim_attribute_pair() -> None:
    """A second write conflicts when its prim and attribute both match the first."""
    from typing import Any

    from isaacsim.application.host.impl.world import World
    from isaacsim.common.exceptions import StatusError
    from isaacsim.simulation import RationalRate

    world = World.open(
        SIMULATION_STAGE_HEADER + 'def Xform "A" {\n double value = 0\n}',
        scene="",
        rate=RationalRate(60),
    )
    try:

        def publish(view: Any) -> None:
            view.write(["/A"], "value", np.array([1.0]))
            with pytest.raises(StatusError, match="Repeated or non-monotonic write"):
                view.write(["/A"], "value", np.array([2.0]))

        future = world.commands.submit_command("repeat-pair", "repeat-pair", ("value",), publish)
        world.step_frame()
        future.result(timeout=2)
        np.testing.assert_array_equal(world.published.read(["/A"], "value").numpy(), [1])
    finally:
        world.close()


@pytest.mark.parametrize("kind", ["double3", "token"])
def test_large_selection_reads_and_transfers_one_column(kind: str) -> None:
    """A supported 4096-prim edit reads once and transfers a numeric column only once."""
    paths = tuple(f"/P{index}" for index in range(4096))
    numeric = kind == "double3"
    current = np.arange(len(paths) * 3, dtype=np.float64).reshape(-1, 3) if numeric else ["inherited"] * len(paths)
    transfer = Mock(return_value=current)
    view = SimpleNamespace(
        read=Mock(return_value=SimpleNamespace(numpy=transfer) if numeric else current), write=Mock()
    )
    name = "value" if numeric else "visibility"
    values = np.zeros_like(current) if numeric else ["invisible"] * len(paths)
    apply = prepare_properties(
        StageAccess(SimpleNamespace()),
        SimpleNamespace(authoring=None),
        view,
        [ExternalWrite(paths, name, values, kind)],
        authoring=None,
        component=0 if numeric else None,
    )
    view.read.assert_called_once_with(list(paths), name)
    assert transfer.call_count == int(numeric)
    view.write.assert_not_called()
    apply()
    assert view.write.call_count == 1
    actual = view.write.call_args.args[2]
    if numeric:
        np.testing.assert_array_equal(actual[:, 0], 0)
        np.testing.assert_array_equal(actual[:, 1:], current[:, 1:])
    else:
        assert actual == values


def test_incomplete_bulk_column_falls_back_without_losing_targets() -> None:
    """A partial column cannot shift values between targets or omit a selected prim."""
    view = SimpleNamespace(read=Mock(side_effect=[np.array([1.0]), np.array([1.0]), np.array([2.0])]), write=Mock())
    apply = prepare_properties(
        StageAccess(SimpleNamespace()),
        SimpleNamespace(authoring=None),
        view,
        [ExternalWrite(("/A", "/B"), "size", np.array([3.0, 4.0]), "double")],
        authoring=None,
        component=None,
    )
    assert [call.args[0] for call in view.read.call_args_list] == [["/A", "/B"], ["/A"], ["/B"]]
    apply()
    np.testing.assert_array_equal(view.write.call_args.args[2], [3.0, 4.0])


@pytest.mark.parametrize(
    "code,expected", [(StatusCode.NOT_FOUND, "NOT_FOUND"), (StatusCode.INTERNAL_ERROR, "INTERNAL")]
)
def test_bulk_read_errors_preserve_native_status_without_publication(code: StatusCode, expected: str) -> None:
    """Missing values and backend failures remain errors rather than partial successful writes."""
    view = SimpleNamespace(read=Mock(side_effect=StatusError("Read failed", code)), write=Mock())
    with pytest.raises(ServiceError) as error:
        prepare_properties(
            StageAccess(SimpleNamespace()),
            SimpleNamespace(authoring=None),
            view,
            [ExternalWrite(("/A", "/B"), "size", np.array([3.0, 4.0]), "double")],
            authoring=None,
            component=None,
        )
    assert error.value.code == expected
    view.read.assert_called_once()
    view.write.assert_not_called()


def test_a_batch_places_a_reset_body_under_its_edited_parent() -> None:
    """A body whose stack physics resets moves with a parent edited in the same batch, as with separate edits."""

    def translation(x: float) -> np.ndarray:
        matrix = np.eye(4)
        matrix[3, 0] = x
        return matrix.reshape(-1)

    values = {
        ("/P", "xformOpOrder"): ["xformOp:translate"],
        ("/P", "xformOp:translate"): np.array([10.0, 0, 0]),
        ("/P", "omni:xform"): translation(10),
        ("/P", "omni:fabric:worldMatrix"): translation(10),
        ("/P/B", "xformOpOrder"): ["xformOp:translate"],
        ("/P/B", "xformOp:translate"): np.array([1.0, 0, 0]),
        ("/P/B", "omni:resetXformStack"): np.array([True]),
        ("/P/B", "omni:xform"): translation(11),
    }

    def read(paths: list[str], name: str) -> object:
        rows = [values[path, name] for path in paths]
        return np.stack(rows) if isinstance(rows[0], np.ndarray) else rows

    view = SimpleNamespace(read=read, write=Mock())
    publish = prepare_properties(
        StageAccess(SimpleNamespace()),
        SimpleNamespace(authoring=None),
        view,
        [ExternalWrite(("/P/B", "/P"), "xformOp:translate", np.array([[1.0, 0, 0], [20.0, 0, 0]]), "double3")],
        authoring=None,
        component=None,
    )
    publish()
    (paths, matrices), *_ = [call.args[::2] for call in view.write.call_args_list if call.args[1] == "omni:xform"]
    translations = dict(zip(paths, np.asarray(matrices).reshape(-1, 4, 4)[:, 3, 0], strict=True))
    assert translations == {"/P/B": 21.0, "/P": 20.0}


@pytest.mark.parametrize("edit_parent", [False, True], ids=["body", "body-and-parent"])
def test_a_reset_body_two_levels_below_a_prim_without_a_world_keeps_its_ancestors(edit_parent: bool) -> None:
    """Edited alone or with its parent, a body is placed under the nearest ancestor that has a world matrix.

    Args:
        edit_parent: Whether the batch also edits the body's parent, with its current value.
    """

    def translation(x: float) -> np.ndarray:
        matrix = np.eye(4)
        matrix[3, 0] = x
        return matrix.reshape(-1)

    # /G/S has no world matrix, as for a prim that population leaves without transform inputs.
    values = {
        ("/G", "omni:xform"): translation(100),
        ("/G", "omni:fabric:worldMatrix"): translation(100),
        ("/G/S/X", "xformOpOrder"): ["xformOp:translate"],
        ("/G/S/X", "xformOp:translate"): np.array([10.0, 0, 0]),
        ("/G/S/X", "omni:xform"): translation(10),
        ("/G/S/X", "omni:fabric:worldMatrix"): translation(110),
        ("/G/S/X/B", "xformOpOrder"): ["xformOp:translate"],
        ("/G/S/X/B", "xformOp:translate"): np.array([1.0, 0, 0]),
        ("/G/S/X/B", "omni:resetXformStack"): np.array([True]),
        ("/G/S/X/B", "omni:xform"): translation(111),
    }

    def read(paths: list[str], name: str) -> object:
        try:
            rows = [values[path, name] for path in paths]
        except KeyError as error:
            raise RuntimeError("No value for attribute") from error
        return np.stack(rows) if isinstance(rows[0], np.ndarray) else rows

    paths = ("/G/S/X", "/G/S/X/B") if edit_parent else ("/G/S/X/B",)
    rows = np.array([[10.0, 0, 0], [1.0, 0, 0]]) if edit_parent else np.array([[1.0, 0, 0]])
    view = SimpleNamespace(read=read, write=Mock())
    prepare_properties(
        StageAccess(SimpleNamespace()),
        SimpleNamespace(authoring=None),
        view,
        [ExternalWrite(paths, "xformOp:translate", rows, "double3")],
        authoring=None,
        component=None,
    )()
    (written, matrices), *_ = [call.args[::2] for call in view.write.call_args_list if call.args[1] == "omni:xform"]
    translations = dict(zip(written, np.asarray(matrices).reshape(-1, 4, 4)[:, 3, 0], strict=True))
    assert translations["/G/S/X/B"] == 111.0
