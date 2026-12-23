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

"""Stage access: property rows, edit encoding, transform composition, reads, metadata, guarded writes, frame rates."""

from __future__ import annotations

import math
from concurrent.futures import Future
from contextlib import nullcontext
from types import SimpleNamespace
from typing import Any
from unittest.mock import Mock

import numpy as np
import pytest
from fakes import FakeHost, world_double
from isaacsim.application.host.impl.stage_access import (
    DECLARED_STRING_REASON,
    DEFAULT_HIDDEN_ROOTS,
    WRITE_TIMEOUT_SECONDS,
    StageAccess,
    WriteRejectedError,
    compose_xform_ops,
    describe_attribute,
    encode_value,
)
from isaacsim.application.host.impl.transport import ReloadingError
from isaacsim.simulation import Period, RationalRate


def test_hidden_roots_add_supplied_roots_to_the_defaults() -> None:
    """Supplied roots extend the default hidden roots in an immutable set."""
    assert StageAccess().hidden_roots == DEFAULT_HIDDEN_ROOTS
    roots = StageAccess(hidden_roots=("/Viewer", "/Viewer")).hidden_roots
    assert roots == DEFAULT_HIDDEN_ROOTS | {"/Viewer"}
    assert isinstance(roots, frozenset)


def test_describe_scalars_vectors_arrays_and_text() -> None:
    """Verify describe scalars vectors arrays and text."""
    size = describe_attribute("size", np.asarray(2.0))
    assert (size["value_type"], size["lanes"], size["is_array"]) == ("number", 1, False)
    assert size["group"] == "general" and size["writable"]
    translate = describe_attribute("xformOp:translate", np.array([1.0, 2.0, 3.0]))
    assert translate["lanes"] == 3 and translate["group"] == "xformOp"
    assert translate["display_name"] == "Translate"
    colors = describe_attribute("primvars:displayColor", np.ones((2, 3), np.float32))
    assert colors["is_array"] and colors["lanes"] == 3 and colors["total_value_count"] == 6
    many = describe_attribute("points", np.zeros((10, 3)))
    assert many["total_value_count"] == 30 and "value" not in many and "ambiguous" not in many
    assert describe_attribute("doubleSided", np.asarray(True))["value_type"] == "boolean"
    assert describe_attribute("count", np.asarray(3, np.int32))["value_type"] == "integer"
    assert describe_attribute("visibility", "inherited")["value_type"] == "token"
    assert describe_attribute("sourceName", "LdrColor")["value_type"] == "string"
    camera = describe_attribute("camera", ["/World/Camera"])
    assert camera["value_type"] == "relationship" and not camera["is_array"]
    order = describe_attribute("xformOpOrder", ["xformOp:translate"])
    assert order["is_array"] and not order["writable"]


def test_encode_keeps_the_stored_type_and_shape() -> None:
    """Verify encode keeps the stored type and shape."""
    scalar = encode_value(np.asarray(1.0, np.float32), 2.5, "inputs:intensity")
    assert scalar.dtype == np.float32 and scalar.shape == (1,) and scalar[0] == 2.5
    vector = encode_value(np.zeros(3), [1, 2, 3], "xformOp:translate")
    assert vector.dtype == np.float64 and vector.shape == (1, 3)
    array = encode_value(np.zeros((1, 3), np.float32), [1, 2, 3, 4, 5, 6], "primvars:displayColor")
    assert array.shape == (1, 2, 3)
    assert encode_value(np.asarray(True), False, "doubleSided").dtype == bool
    assert encode_value(np.asarray(1, np.int32), 4.0, "count")[0] == 4
    assert encode_value("inherited", "invisible", "visibility") == ["invisible"]
    assert encode_value(["/a"], "/b", "camera") == [["/b"]]
    assert encode_value(["/a"], ["/b", "/c"], "orderedVars") == [["/b", "/c"]]


@pytest.mark.parametrize(
    ("current", "value", "name"),
    [
        (np.zeros(3), [1, 2], "xformOp:translate"),
        (np.asarray(1.0), [1, 2], "size"),
        (np.asarray(1.0), "big", "size"),
        (np.asarray(1.0), float("inf"), "size"),
        (np.asarray(1, np.int32), 1.5, "count"),
        (np.asarray(1, np.uint32), -1, "count"),
        (np.asarray(True), 2, "doubleSided"),
        (np.zeros((1, 3)), [1, 2], "points"),
        ("inherited", 3, "visibility"),
        (["/a"], [1], "camera"),
        (["xformOp:translate"], ["xformOp:scale"], "xformOpOrder"),
        (np.asarray(1), 2, "usd-prim-type"),
    ],
)
def test_encode_refuses_values_that_do_not_fit(current: object, value: object, name: str) -> None:
    """Verify encode refuses values that do not fit.

    Args:
        current: Test input for current.
        value: Value to validate and apply.
        name: Registered resource name.
    """
    with pytest.raises(WriteRejectedError):
        encode_value(current, value, name)


def test_composition_applies_the_first_operation_last() -> None:
    """Verify composition applies the first operation last."""
    order = ["xformOp:translate", "xformOp:rotateZ", "xformOp:scale"]
    matrix = compose_xform_ops(
        order, {"xformOp:translate": [1, 2, 3], "xformOp:rotateZ": 90, "xformOp:scale": [2, 2, 2]}
    )
    point = np.array([1.0, 0.0, 0.0, 1.0]) @ matrix
    # Scaled to (2, 0, 0), rotated to (0, 2, 0), then translated.
    assert np.allclose(point[:3], [1.0, 4.0, 3.0])


def test_composition_matches_quaternions_and_euler_rotations() -> None:
    """Verify composition matches quaternions and euler rotations."""
    half = math.sqrt(0.5)
    by_quaternion = compose_xform_ops(["xformOp:orient"], {"xformOp:orient": [0.0, 0.0, half, half]})
    by_angle = compose_xform_ops(["xformOp:rotateXYZ"], {"xformOp:rotateXYZ": [0, 0, 90]})
    assert np.allclose(by_quaternion, by_angle)


def test_composition_inverts_missing_and_reset_ops() -> None:
    """Verify composition inverts missing and reset ops."""
    order = ["!resetXformStack!", "xformOp:translate:pivot", "xformOp:orient", "!invert!xformOp:translate:pivot"]
    matrix = compose_xform_ops(order, {"xformOp:translate:pivot": [1, 0, 0]})
    assert np.allclose(matrix, np.eye(4))
    with pytest.raises(ValueError):
        compose_xform_ops(["xformOp:shear"], {"xformOp:shear": [1]})


def test_transform_ops_pass_through() -> None:
    """Verify transform ops pass through."""
    values = np.arange(16.0)
    assert np.allclose(compose_xform_ops(["xformOp:transform"], {"xformOp:transform": values}), values.reshape(4, 4))


def test_frame_rate_activation_times_match_the_scheduler() -> None:
    """Verify frame rate activation times match the scheduler."""
    rate = RationalRate(60)
    period = Period(rate)
    # Each exact multiple of the period rounds to the nearest nanosecond, half ties later.
    assert [period.time_at(index) for index in range(4)] == [0, 16_666_667, 33_333_333, 50_000_000]
    assert (
        period.index_at_or_after(0) == 0
        and period.index_at_or_after(1) == 1
        and period.index_at_or_after(16_666_667) == 1
    )
    assert period.index_at_or_after(16_666_668) == 2
    assert Period(RationalRate(617, 50)).time_at(1) == 81_037_277
    assert rate.hz == 60 and rate.period_s == pytest.approx(1 / 60)
    with pytest.raises(ValueError):
        RationalRate(0)


class Scene:
    """A fake stage answering the simulation data interface from tables.

    Args:
        children: Child paths of every existing prim.
        values: Runtime value of each ``(path, attribute)``.
        types: Type name of each prim; prims absent here fail type reads.
    """

    def __init__(
        self,
        children: dict[str, list[str]] | None = None,
        values: dict[tuple[str, str], Any] | None = None,
        types: dict[str, str] | None = None,
    ) -> None:
        self.tree = children or {}
        self.values = values or {}
        self.types = types or {}
        self.type_reads: list[list[str]] = []

    def read(self, paths: list[str], name: str) -> list[Any]:
        """Return one value per path; unknown prims or attributes raise ``KeyError``."""
        if name == "usd-children":
            return [self.tree[path] for path in paths]
        return [self.values[(path, name)] for path in paths]

    def read_context(self, query: list[str], name: str) -> list[Any]:
        """Return prim types or schemas for a query, which the tests replace with its path list."""
        if name == "usd-prim-type":
            self.type_reads.append(list(query))
            return [self.types[path] for path in query]
        return [self.values[(path, name)] for path in query]


def make_read_stage(
    scene: Scene, monkeypatch: pytest.MonkeyPatch, **world: Any
) -> tuple[StageAccess, SimpleNamespace, Any]:
    """Build stage access over ``scene``, returning it with its world and host."""
    monkeypatch.setattr("isaacsim.common.interfaces.Query", list)
    world_ns = world_double(published=scene, local_context=SimpleNamespace(read=scene.read_context), **world)
    host = SimpleNamespace(
        reading=lambda: nullcontext(world_ns),
        progress=SimpleNamespace(generation=1),
        run_state=SimpleNamespace(value="stopped"),
    )
    return StageAccess(host), world_ns, host


def test_read_one_drops_the_prim_axis_of_tensor_reads(monkeypatch: pytest.MonkeyPatch) -> None:
    """Tensor-like reads are transferred to host memory and return the single prim's value."""
    scene = Scene()
    scene.read = lambda paths, name: SimpleNamespace(numpy=lambda: np.array([[1.0, 2.0, 3.0]]))
    stage, world, _ = make_read_stage(scene, monkeypatch)
    np.testing.assert_array_equal(stage.read_one(world, "/A", "size"), [1.0, 2.0, 3.0])


def test_prim_types_reads_all_paths_at_once_and_skips_empty_requests(monkeypatch: pytest.MonkeyPatch) -> None:
    """One query serves every path, and an empty selection costs no read."""
    scene = Scene(types={"/A": "Cube", "/B": "Camera"})
    stage, world, _ = make_read_stage(scene, monkeypatch)
    assert stage.prim_types(world, ["/A", "/B"]) == ["Cube", "Camera"]
    assert stage.prim_types(world, []) == []
    assert scene.type_reads == [["/A", "/B"]]


def test_prim_types_falls_back_to_one_read_per_prim(monkeypatch: pytest.MonkeyPatch) -> None:
    """A path whose type cannot be read gets an empty name without hiding the others."""
    scene = Scene(types={"/A": "Cube", "/C": "Sphere"})
    stage, world, _ = make_read_stage(scene, monkeypatch)
    assert stage.prim_types(world, ["/A", "/Missing", "/C"]) == ["Cube", "", "Sphere"]
    assert scene.type_reads == [["/A", "/Missing", "/C"], ["/A"], ["/Missing"], ["/C"]]


def test_world_matrix_reads_the_live_fabric_matrix_of_manipulated_prims(monkeypatch: pytest.MonkeyPatch) -> None:
    """Prims under live manipulation report the physics-driven world matrix directly."""
    live = np.eye(4)
    live[3, :3] = [4, 5, 6]
    scene = Scene(values={("/Body", "omni:fabric:worldMatrix"): live.reshape(-1)})
    stage, world, _ = make_read_stage(
        scene, monkeypatch, manipulation=SimpleNamespace(backend=SimpleNamespace(paths={"/Body"}))
    )
    np.testing.assert_array_equal(stage.world_matrix(world, "/Body"), live)


def test_world_matrix_composes_ancestor_transforms_and_skips_untransformed_ancestors(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    """The world matrix is the product of every ancestor's local matrix, children applied first (row vectors)."""
    scale = np.diag([2.0, 2.0, 2.0, 1.0])
    shift = np.eye(4)
    shift[3, :3] = [0, 3, 0]
    scene = Scene(
        children={"/World/Group/Prim": []},
        values={("/World", "omni:xform"): scale.reshape(-1), ("/World/Group/Prim", "omni:xform"): shift.reshape(-1)},
    )
    stage, world, _ = make_read_stage(scene, monkeypatch)
    matrix = stage.world_matrix(world, "/World/Group/Prim")  # "/World/Group" is not Xformable
    np.testing.assert_allclose(matrix, shift @ scale)
    np.testing.assert_allclose(matrix[3, :3], [0, 6, 0])


def test_world_matrix_stops_at_a_prim_that_resets_the_transform_stack(monkeypatch: pytest.MonkeyPatch) -> None:
    """A prim whose stack is reset, such as a physics body, holds its world pose in ``omni:xform``."""
    scale = np.diag([2.0, 2.0, 2.0, 1.0])
    shift = np.eye(4)
    shift[3, :3] = [0, 3, 0]
    child = np.eye(4)
    child[3, :3] = [1, 0, 0]
    scene = Scene(
        children={"/World/Body/Child": []},
        values={
            ("/World", "omni:xform"): scale.reshape(-1),
            ("/World/Body", "omni:xform"): shift.reshape(-1),
            ("/World/Body", "omni:resetXformStack"): np.array([True]),
            ("/World/Body/Child", "omni:xform"): child.reshape(-1),
            ("/World/Body/Child", "omni:resetXformStack"): np.array([False]),
        },
    )
    stage, world, _ = make_read_stage(scene, monkeypatch)
    np.testing.assert_allclose(stage.world_matrix(world, "/World/Body/Child"), child @ shift)


def test_world_matrix_of_a_missing_prim_raises_key_error(monkeypatch: pytest.MonkeyPatch) -> None:
    """Absent prims are reported rather than answered with an identity matrix."""
    stage, world, _ = make_read_stage(Scene(), monkeypatch)
    with pytest.raises(KeyError, match="no prim at /Nowhere"):
        stage.world_matrix(world, "/Nowhere")


def test_children_of_nothing_is_empty(monkeypatch: pytest.MonkeyPatch) -> None:
    """An empty path list returns no groups, and groups come back in input order."""
    stage, world, _ = make_read_stage(Scene(children={"/A": ["/A/x"], "/B": []}), monkeypatch)
    assert stage.children(world, []) == []
    assert stage.children(world, ["/B", "/A"]) == [[], ["/A/x"]]


def _camera_scene() -> Scene:
    """A small tree with cameras at several depths, one inside a hidden ``__`` subtree."""
    return Scene(
        children={
            "/": ["/World", "/Viewer", "/__internal"],
            "/World": ["/World/Rig", "/World/Cube"],
            "/World/Rig": ["/World/Rig/Cam"],
            "/World/Cube": [],
            "/Viewer": ["/Viewer/Cam"],
            "/Viewer/Cam": [],
            "/World/Rig/Cam": [],
            "/__internal": ["/__internal/Cam"],
            "/__internal/Cam": [],
        },
        types={
            "/World": "Xform",
            "/Viewer": "Xform",
            "/__internal": "Scope",
            "/World/Rig": "Xform",
            "/World/Cube": "Cube",
            "/World/Rig/Cam": "Camera",
            "/Viewer/Cam": "Camera",
            "/__internal/Cam": "Camera",
        },
    )


def test_scene_cameras_walk_the_tree_sorted_without_entering_hidden_prims(monkeypatch: pytest.MonkeyPatch) -> None:
    """Cameras are collected breadth first; ``__`` prims are listed but never expanded."""
    stage, world, _ = make_read_stage(_camera_scene(), monkeypatch)
    assert stage.scene_cameras(world) == ["/Viewer/Cam", "/World/Rig/Cam"]


def test_scene_cameras_exclude_viewer_owned_prefixes(monkeypatch: pytest.MonkeyPatch) -> None:
    """Cameras under the excluded prefix are dropped from the result."""
    stage, world, _ = make_read_stage(_camera_scene(), monkeypatch)
    assert stage.scene_cameras(world, exclude_prefix="/Viewer") == ["/World/Rig/Cam"]


def test_scene_cameras_stop_after_the_visit_limit(monkeypatch: pytest.MonkeyPatch) -> None:
    """The traversal visits at most ``limit`` prims before returning what it found."""
    stage, world, _ = make_read_stage(_camera_scene(), monkeypatch)
    assert stage.scene_cameras(world, limit=3) == []


def test_scene_cameras_are_cached_per_generation(monkeypatch: pytest.MonkeyPatch) -> None:
    """A cached answer is returned as a copy until the scene generation changes."""
    scene = _camera_scene()
    stage, world, host = make_read_stage(scene, monkeypatch)
    first = stage.scene_cameras(world)
    first.append("/mutated")
    scene.tree["/World/Cube"] = ["/World/Cube/Cam"]
    scene.tree["/World/Cube/Cam"] = []
    scene.types["/World/Cube/Cam"] = "Camera"
    assert stage.scene_cameras(world) == ["/Viewer/Cam", "/World/Rig/Cam"]
    host.progress.generation = 2
    assert stage.scene_cameras(world) == ["/Viewer/Cam", "/World/Cube/Cam", "/World/Rig/Cam"]


def test_scene_cameras_cache_honors_each_calls_arguments(monkeypatch: pytest.MonkeyPatch) -> None:
    """Within one generation, repeated arguments hit the cache and different arguments walk the tree again."""
    scene = _camera_scene()
    stage, world, _ = make_read_stage(scene, monkeypatch)
    assert stage.scene_cameras(world, exclude_prefix="/Viewer") == ["/World/Rig/Cam"]
    scene.tree["/World/Cube"] = ["/World/Cube/Cam"]
    scene.tree["/World/Cube/Cam"] = []
    scene.types["/World/Cube/Cam"] = "Camera"
    assert stage.scene_cameras(world, exclude_prefix="/Viewer") == ["/World/Rig/Cam"]
    assert stage.scene_cameras(world) == ["/Viewer/Cam", "/World/Cube/Cam", "/World/Rig/Cam"]
    assert stage.scene_cameras(world, limit=3) == []
    assert stage.scene_cameras(world, exclude_prefix="/Viewer") == ["/World/Cube/Cam", "/World/Rig/Cam"]


def _metadata_scene() -> Scene:
    """Two prims sharing ``size`` plus attributes that only some of them can read."""
    return Scene(
        children={"/A": [], "/B": []},
        values={
            ("/A", "size"): np.asarray(2.0),
            ("/B", "size"): np.asarray(3.0),
            ("/A", "radius"): np.asarray(1.0),
            ("/B", "radius"): np.asarray(1.0),
            ("/A", "usd-schemas"): ["PhysicsRigidBodyAPI"],
        },
    )


def test_metadata_lists_xform_ops_and_skips_attributes_without_values(monkeypatch: pytest.MonkeyPatch) -> None:
    """An Xformable prim lists its ops right after the op order; reset markers and unreadable attributes are omitted."""
    scene = _metadata_scene()
    scene.values[("/A", "xformOpOrder")] = ["!resetXformStack!", "xformOp:translate"]
    scene.values[("/A", "xformOp:translate")] = np.array([1.0, 2.0, 3.0])
    stage, world, _ = make_read_stage(scene, monkeypatch)
    names = [row["name"] for row in stage.prim_metadata(world, ["/A"])["attributes"]]
    assert names == ["xformOpOrder", "xformOp:translate", "size", "radius"]


def test_metadata_omits_interned_text_the_runtime_stage_cannot_resolve(monkeypatch: pytest.MonkeyPatch) -> None:
    """Declared text read as identifiers is left out when no runtime stage can resolve them, not shown as numbers.

    Args:
        monkeypatch: Replaces the structural query type.
    """
    scene = _metadata_scene()
    scene.values[("/A", "label")] = np.array([7], np.uint64)
    authoring = Authoring({"label": {"type_name": "string"}, "size": {"type_name": "double"}})
    stage, world, _ = make_read_stage(scene, monkeypatch, authoring=authoring)
    rows = {row["name"]: row for row in stage.prim_metadata(world, ["/A"])["attributes"]}
    assert rows["size"]["readable"] is True
    assert rows["label"]["readable"] is False and rows["label"]["writable"] is False


def test_metadata_reports_schemas_only_when_every_read_succeeds(monkeypatch: pytest.MonkeyPatch) -> None:
    """Schemas come from the data interface and are empty for prims that cannot report them."""
    stage, world, _ = make_read_stage(_metadata_scene(), monkeypatch)
    assert stage.prim_metadata(world, ["/A"])["schemas"] == ["PhysicsRigidBodyAPI"]
    assert stage.prim_metadata(world, ["/B"])["schemas"] == []


def test_metadata_marks_undeclared_and_unreadable_attributes_not_writable(monkeypatch: pytest.MonkeyPatch) -> None:
    """With authoring, an attribute needs both a declaration and a runtime value to be editable."""
    scene = _metadata_scene()
    declared = {"/A": {"size": {"writable": True}, "ghost": {"writable": True}}, "/B": {"size": {"writable": True}}}
    stage, world, _ = make_read_stage(
        scene, monkeypatch, authoring=SimpleNamespace(attributes=lambda path: declared[path])
    )
    rows = {row["name"]: row for row in stage.prim_metadata(world, ["/A"])["attributes"]}
    assert rows["size"]["writable"] and rows["size"]["write_reason"] == ""
    assert not rows["radius"]["writable"] and rows["radius"]["write_reason"] == "No durable authoring support"
    assert not rows["ghost"]["readable"] and not rows["ghost"]["writable"]
    assert rows["ghost"]["write_reason"] == "No runtime value is available"


@pytest.mark.parametrize(
    ("choices", "expected", "writable"),
    [
        ([["inherited", "invisible"], ["invisible", "other"]], ["invisible"], True),
        ([["a"], ["b"]], [], False),
    ],
    ids=["intersection", "disjoint"],
)
def test_metadata_intersects_allowed_values_across_the_selection(
    monkeypatch: pytest.MonkeyPatch, choices: list[list[str]], expected: list[str], writable: bool
) -> None:
    """Only values every selected prim accepts remain; with none left the row is not writable."""
    declared = {
        path: {"size": {"writable": True, "allowed_values": allowed}}
        for path, allowed in zip(("/A", "/B"), choices, strict=True)
    }
    stage, world, _ = make_read_stage(
        _metadata_scene(), monkeypatch, authoring=SimpleNamespace(attributes=lambda path: declared[path])
    )
    row = next(row for row in stage.prim_metadata(world, ["/A", "/B"])["attributes"] if row["name"] == "size")
    assert row["allowed_values"] == expected and row["writable"] is writable
    if not writable:
        assert row["write_reason"] == "Selected prims have no common allowed values"


def test_metadata_remains_writable_while_the_simulation_runs(monkeypatch: pytest.MonkeyPatch) -> None:
    """Editable attributes remain writable for runtime-only edits during playback."""
    declared = {"/A": {"size": {"writable": True}}}
    stage, world, host = make_read_stage(
        _metadata_scene(), monkeypatch, authoring=SimpleNamespace(attributes=lambda path: declared[path])
    )
    host.run_state.value = "playing"
    row = next(row for row in stage.prim_metadata(world, ["/A"])["attributes"] if row["name"] == "size")
    assert row["writable"] and row["write_reason"] == ""


def test_metadata_of_a_missing_prim_is_invalid(monkeypatch: pytest.MonkeyPatch) -> None:
    """Any selected prim that no longer exists invalidates the whole selection's metadata."""
    stage, world, _ = make_read_stage(_metadata_scene(), monkeypatch)
    payload = stage.prim_metadata(world, ["/A", "/Gone"])
    assert payload == {
        "paths": ["/A", "/Gone"],
        "valid": False,
        "schemas": [],
        "schemas_available": False,
        "attributes": [],
    }


def test_metadata_flags_selected_prims_whose_attribute_types_differ(monkeypatch: pytest.MonkeyPatch) -> None:
    """A shared name with different value shapes is incompatible, not writable, and says why."""
    scene = _metadata_scene()
    scene.values[("/B", "size")] = np.array([1.0, 2.0, 3.0])
    stage, world, _ = make_read_stage(scene, monkeypatch)
    row = next(row for row in stage.prim_metadata(world, ["/A", "/B"])["attributes"] if row["name"] == "size")
    assert row["compatible"] is False and row["writable"] is False
    assert row["write_reason"] == "Selected prims have incompatible attribute types or shapes"


PATH = "/World/Cube"


class Sim:
    """Simulation data interface over a table that records every write in order."""

    def __init__(self, values: dict[str, Any]) -> None:
        self.values = values
        self.writes: list[tuple[list[str], str, Any]] = []

    def read(self, paths: list[str], name: str) -> list[Any]:
        """Return the value of one attribute for every path; unknown attributes raise ``KeyError``."""
        return [self.values[name] for _ in paths]

    def write(self, paths: list[str], name: str, values: Any) -> None:
        """Record a write and store the first row as the new value."""
        self.writes.append((list(paths), name, values))
        self.values[name] = values[0]


class Commands:
    """Command queue that runs commands inline and records how each was submitted."""

    def __init__(self, sim: Sim) -> None:
        self.sim = sim
        self.submitted: list[tuple[str, str, tuple]] = []
        self.before_apply: Any = None

    def submit(self, path: str, name: str, apply: Any) -> Future:
        """Run a plain edit immediately."""
        self.submitted.append(("plain", name, ()))
        future: Future = Future()
        try:
            apply(self.sim)
            future.set_result(5)
        except Exception as error:
            future.set_exception(error)
        return future

    def submit_command(self, identifier: str, signature: str, columns: tuple, apply: Any, *, validate: Any) -> Future:
        """Validate and apply a recoverable edit immediately."""
        self.submitted.append((identifier, signature, columns))
        future: Future = Future()
        try:
            if self.before_apply is not None:
                self.before_apply()
            validate(self.sim)
            apply(self.sim)
            future.set_result(5)
        except Exception as error:
            future.set_exception(error)
        return future


def make_write_stage(values: dict[str, Any], **world: Any) -> tuple[StageAccess, Sim, Commands, SimpleNamespace]:
    """Build stage access over a stopped, writable host."""
    sim = Sim(values)
    commands = Commands(sim)
    world_ns = world_double(published=sim, commands=commands, **world)
    host = SimpleNamespace(
        reading=lambda: nullcontext(world_ns),
        progress=SimpleNamespace(generation=3),
        run_state=SimpleNamespace(value="stopped"),
        wait_for_time=Mock(),
    )
    return StageAccess(host), sim, commands, host


class Authoring:
    """Authoring capability with one declared attribute per prim, recording edits."""

    def __init__(self, metadata: dict[str, Any]) -> None:
        self.metadata = metadata
        self.edits: list[tuple[str, str, Any]] = []
        self.idle_checks = 0

    def attributes(self, path: str) -> dict[str, Any]:
        """Return the declared attributes."""
        return self.metadata

    def require_idle(self) -> None:
        """Count idle checks."""
        self.idle_checks += 1

    def edit(self, path: str, name: str, value: Any, *, apply: Any) -> None:
        """Record the edit and apply it."""
        self.edits.append((path, name, value))
        apply()


def test_stale_visualizer_generation_is_rejected_before_reading_or_submitting() -> None:
    """Verify stale visualizer generation is rejected before reading or submitting."""
    host = FakeHost()
    stage = StageAccess(host)
    with pytest.raises(ReloadingError, match="scene changed"):
        stage.write_property("/Cube", "xformOp:translate", [1, 2, 3], expected_generation=host.progress.generation - 1)
    assert host.world.commands.writes == []


def test_plain_edit_writes_through_the_capture_participant_and_waits_for_confirmation() -> None:
    """Without authoring the edit is queued directly and confirmed at its activation time."""
    stage, sim, commands, host = make_write_stage({"size": np.asarray(1.0, np.float32)})
    result = stage.write_property(PATH, "size", 2.5)
    assert result == {"applied": True, "path": PATH, "name": "size", "lifecycle": "applied", "outcome": "success"}
    assert [(paths, name) for paths, name, _ in sim.writes] == [([PATH], "size")]
    assert sim.writes[0][2].dtype == np.float32 and sim.writes[0][2][0, ...] == 2.5
    assert commands.submitted == [("plain", "size", ())]
    host.wait_for_time.assert_called_once_with(5, 3, WRITE_TIMEOUT_SECONDS)


def test_visualizer_edit_of_a_declared_string_is_refused_before_reading_or_writing() -> None:
    """A string name Isaac's schemas declare is read-only: the edit is refused before any authoring or runtime write."""
    authoring = Authoring({"isaac:description": {"writable": True, "allowed_values": None}})
    stage, sim, commands, _ = make_write_stage({"isaac:description": "robot"}, authoring=authoring)
    with pytest.raises(WriteRejectedError, match=DECLARED_STRING_REASON):
        stage.write_property(PATH, "isaac:description", "x")
    assert (authoring.edits, sim.writes, commands.submitted) == ([], [], [])


_LIVE_ONLY = "changed the live stage only: physics reads it at start, so edit it while stopped"


@pytest.mark.parametrize(
    ("name", "schemas", "run_state", "outcome"),
    [
        ("physics:mass", ["PhysicsMassAPI"], "playing", _LIVE_ONLY),
        ("physics:mass", ["PhysicsMassAPI"], "paused", _LIVE_ONLY),
        ("physics:mass", ["PhysicsMassAPI"], "stopped", "success"),
        ("drive:angular:physics:stiffness", ["PhysicsDriveAPI:angular"], "playing", _LIVE_ONLY),
        ("drive:linear:physics:stiffness", ["PhysicsDriveAPI:angular"], "playing", "success"),
        ("physics:lowerLimit", [], "playing", _LIVE_ONLY),
        ("physics:mass", [], "playing", "success"),
        ("size", ["PhysicsMassAPI"], "playing", "success"),
    ],
)
def test_a_physics_schema_edit_during_a_run_says_it_changed_the_live_stage_only(
    name: str, schemas: list[str], run_state: str, outcome: str
) -> None:
    """Physics reads its schemas' attributes at a start, and a run's edit is live only, so it never reaches physics.

    Args:
        name: Edited attribute.
        schemas: The prim's applied schemas.
        run_state: The host's run state during the edit.
        outcome: The outcome the edit reports.
    """
    columns = {"usd-prim-type": ["PhysicsRevoluteJoint" if name == "physics:lowerLimit" else "Cube"]}
    columns["usd-schemas"] = [schemas]
    context = SimpleNamespace(read=lambda query, column: columns[column])
    stage, _, _, host = make_write_stage({name: np.asarray(1.0, np.float32)}, local_context=context)
    host.run_state.value = run_state
    assert stage.write_property(PATH, name, 2.0)["outcome"] == outcome


@pytest.mark.parametrize(
    ("name", "schema"),
    [("physxRigidBody:linearDamping", "PhysxRigidBodyAPI"), ("newton:contactMargin", "NewtonCollisionAPI")],
)
def test_an_engine_schema_edit_during_a_run_is_plain_success(
    monkeypatch: pytest.MonkeyPatch, name: str, schema: str
) -> None:
    """Engine schemas are not recognized, even where the registry declares them.

    The host's schema registry is built before the engines register their schema plugins, so it never declares them
    in production; a registry that does is not consulted for them either.

    Args:
        monkeypatch: Replaces the schema registry with one that declares every attribute.
        name: Edited attribute.
        schema: The engine schema the prim applies.
    """
    from pxr import Usd

    definition = SimpleNamespace(GetPropertyNames=lambda: [name])
    registry = SimpleNamespace(
        FindAppliedAPIPrimDefinition=lambda family: definition, FindConcretePrimDefinition=lambda family: definition
    )
    monkeypatch.setattr(Usd, "SchemaRegistry", lambda: registry)
    columns = {"usd-prim-type": ["Cube"], "usd-schemas": [[schema]]}
    context = SimpleNamespace(read=lambda query, column: columns[column])
    stage, _, _, host = make_write_stage({name: np.asarray(1.0, np.float32)}, local_context=context)
    host.run_state.value = "playing"
    assert stage.write_property(PATH, name, 2.0)["outcome"] == "success"


def test_a_physics_schema_the_registry_does_not_define_declares_no_attribute() -> None:
    """An applied ``Physics*`` schema without a registered definition is skipped; the prim's other schemas count."""
    columns = {"usd-prim-type": ["Cube"], "usd-schemas": [["PhysicsNotRegisteredAPI", "PhysicsRigidBodyAPI"]]}
    world = SimpleNamespace(local_context=SimpleNamespace(read=lambda query, column: columns[column]))
    stage = StageAccess()
    assert stage._is_physics_schema_attribute(world, PATH, "physics:velocity")
    columns["usd-schemas"] = [["PhysicsNotRegisteredAPI"]]
    assert not stage._is_physics_schema_attribute(world, PATH, "physics:velocity")


def test_a_visibility_edit_of_a_physics_body_during_a_run_is_plain_success() -> None:
    """Visibility belongs to no physics schema, so a run's edit of it on a rigid body reports plain success."""
    columns = {"usd-prim-type": ["Cube"], "usd-schemas": [["PhysicsRigidBodyAPI", "PhysicsMassAPI"]]}
    context = SimpleNamespace(read=lambda query, column: columns[column])
    stage, _, _, host = make_write_stage({"visibility": "inherited"}, local_context=context)
    host.run_state.value = "playing"
    assert stage.write_property(PATH, "visibility", "invisible")["outcome"] == "success"


def test_edit_of_a_missing_value_raises_key_error() -> None:
    """An attribute the simulation cannot read has nothing to edit."""
    stage, sim, _, _ = make_write_stage({})
    with pytest.raises(KeyError, match="no value for 'size'"):
        stage.write_property(PATH, "size", 2.0)
    assert sim.writes == []


@pytest.mark.parametrize(
    ("state", "value", "applied"),
    [("playing", "invisible", True), ("paused", "inherited", True), ("playing", "hidden", False)],
)
def test_visibility_during_playback_is_a_runtime_edit(state: str, value: str, applied: bool) -> None:
    """Playback visibility bypasses durable authoring but accepts only the two USD tokens."""
    authoring = Authoring({"visibility": {"writable": True, "allowed_values": None}})
    stage, sim, _, host = make_write_stage({"visibility": "inherited"}, authoring=authoring)
    host.run_state.value = state
    if applied:
        assert stage.write_property(PATH, "visibility", value)["applied"]
        assert sim.writes == [([PATH], "visibility", [value])]
        assert authoring.edits == []
    else:
        with pytest.raises(WriteRejectedError, match="inherited or invisible"):
            stage.write_property(PATH, "visibility", value)
        assert sim.writes == []


@pytest.mark.parametrize(
    ("state", "metadata", "value", "message"),
    [
        ("stopped", {}, 2.0, "does not support durable authoring"),
        ("stopped", {"size": {"writable": False, "allowed_values": None}}, 2.0, "does not support durable authoring"),
        ("stopped", {"size": {"writable": True, "allowed_values": [1.0, 3.0]}}, 2.0, r"Expected one of \[1.0, 3.0\]"),
    ],
    ids=["undeclared", "read-only", "disallowed-value"],
)
def test_authoring_edits_are_refused_unless_declared_and_allowed(
    state: str, metadata: dict[str, Any], value: float, message: str
) -> None:
    """Durable edits raise WriteRejectedError before anything is queued."""
    stage, sim, commands, host = make_write_stage({"size": np.asarray(1.0)}, authoring=Authoring(metadata))
    host.run_state.value = state
    with pytest.raises(WriteRejectedError, match=message):
        stage.write_property(PATH, "size", value)
    assert sim.writes == [] and commands.submitted == []


def test_authored_edit_checks_idle_and_records_the_durable_opinion() -> None:
    """A stopped authoring edit confirms the scene is idle and writes inside the authoring edit."""
    authoring = Authoring({"size": {"writable": True, "allowed_values": [1.0, 2.0]}})
    stage, sim, commands, _ = make_write_stage({"size": np.asarray(1.0)}, authoring=authoring)
    result = stage.write_property(PATH, "size", 2.0)
    assert result["applied"], result
    assert authoring.idle_checks == 1 and authoring.edits == [(PATH, "size", 2.0)]
    assert [(paths, name) for paths, name, _ in sim.writes] == [([PATH], "size")]
    assert commands.submitted[0][2] == ("size",)


def test_authored_edit_becomes_runtime_only_when_simulation_starts_before_it_applies() -> None:
    """Choose persistence at activation so a race with play leaves the authored scene untouched."""
    authoring = Authoring({"size": {"writable": True, "allowed_values": None}})
    stage, sim, commands, host = make_write_stage({"size": np.asarray(1.0)}, authoring=authoring)
    commands.before_apply = lambda: setattr(host.run_state, "value", "playing")
    result = stage.write_property(PATH, "size", 2.0)
    assert result["applied"] is True and result["lifecycle"] == "applied"
    assert len(sim.writes) == 1 and authoring.edits == [] and host.wait_for_time.call_count == 1
    np.testing.assert_array_equal(sim.writes[0][2], [2.0])


def _transform_values(order: list[str], **ops: Any) -> dict[str, Any]:
    """Runtime values for a prim with the given op order and op attributes."""
    return {"xformOpOrder": order, **{f"xformOp:{key}": np.asarray(value, float) for key, value in ops.items()}}


def test_transform_edit_also_writes_the_recomposed_local_matrix() -> None:
    """Editing translate rewrites ``omni:xform`` from the new value and the other operations' current values."""
    values = _transform_values(["xformOp:translate", "xformOp:scale"], translate=[0, 0, 0], scale=[2, 2, 2])
    stage, sim, commands, _ = make_write_stage(values)
    result = stage.write_property(PATH, "xformOp:translate", [1, 2, 3])
    assert result["applied"], result
    assert [(paths, name) for paths, name, _ in sim.writes] == [([PATH], "xformOp:translate"), ([PATH], "omni:xform")]
    matrix = sim.writes[1][2].reshape(4, 4)
    np.testing.assert_allclose(matrix[3, :3], [1, 2, 3])
    np.testing.assert_allclose(np.diag(matrix), [2, 2, 2, 1])
    assert commands.submitted[0][2] == ("xformOp:translate", "omni:xform", "omni:resetXformStack")


@pytest.mark.parametrize("authored_reset", [False, True], ids=["physics-reset", "authored-reset"])
def test_transform_edit_of_a_reset_body_keeps_its_world_pose_in_the_local_matrix(authored_reset: bool) -> None:
    """A body whose stack physics resets gets its edited local transform placed under its parent's world.

    Args:
        authored_reset: Whether the body's own operations reset the stack, which already makes them a world pose.
    """
    order = ["!resetXformStack!", "xformOp:translate"] if authored_reset else ["xformOp:translate"]
    parent = np.eye(4)
    parent[3, :3] = [10, 0, 0]
    values = _transform_values(order, translate=[0, 0, 0])
    values["omni:resetXformStack"] = np.array([True])
    values["omni:fabric:worldMatrix"] = parent.reshape(-1)
    stage, sim, _, _ = make_write_stage(values)
    assert stage.write_property(PATH, "xformOp:translate", [1, 2, 3])["applied"]
    expected = [1, 2, 3] if authored_reset else [11, 2, 3]
    np.testing.assert_allclose(sim.writes[1][2].reshape(4, 4)[3, :3], expected)


def test_a_reset_body_is_placed_under_the_nearest_ancestor_with_a_world_matrix() -> None:
    """Ancestors without a world matrix, such as a non-physics Xform, are skipped when a reset body is recomposed."""
    grandparent = np.eye(4)
    grandparent[3, :3] = [10, 0, 0]
    values = {
        ("/A/B/Body", "xformOpOrder"): ["xformOp:translate"],
        ("/A/B/Body", "omni:resetXformStack"): np.array([True]),
        ("/A", "omni:fabric:worldMatrix"): grandparent.reshape(1, 16),
    }

    def read(paths: list[str], name: str) -> Any:
        """Read one value of the only prim, raising for a value the prim does not have."""
        return [values[(paths[0], name)]]

    matrix = StageAccess()._recomposed(SimpleNamespace(read=read), "/A/B/Body", "xformOp:translate", [[1, 2, 3]])
    np.testing.assert_allclose(matrix.reshape(4, 4)[3, :3], [11, 2, 3])


def test_authored_transform_edit_publishes_the_new_world_poses() -> None:
    """With authoring, a transform edit publishes the poses below the prim, without rewriting the prim itself."""
    requests: list[tuple[list[str], set[str]]] = []

    def world_pose_columns(view: Any, roots: list[str], *, local_paths: set[str]) -> list[Any]:
        requests.append((roots, set(local_paths)))
        return [(["/World/Cube/Body"], "omni:xform", np.eye(4).reshape(1, 16))]

    authoring = Authoring({"xformOp:translate": {"writable": True, "allowed_values": None}})
    sync = SimpleNamespace(world_pose_columns=world_pose_columns)
    values = _transform_values(["xformOp:translate"], translate=[0, 0, 0])
    stage, sim, _, _ = make_write_stage(values, authoring=authoring, authoring_sync=sync)
    assert stage.write_property(PATH, "xformOp:translate", [4, 5, 6])["applied"]
    assert requests == [([PATH], {PATH})]
    assert [(paths, name) for paths, name, _ in sim.writes] == [
        ([PATH], "xformOp:translate"),
        ([PATH], "omni:xform"),
        (["/World/Cube/Body"], "omni:xform"),
    ]
    assert authoring.edits == [(PATH, "xformOp:translate", [4, 5, 6])]


def test_transform_edit_is_rejected_when_the_op_stack_changes_before_execution() -> None:
    """The activation recomposes from fresh values and refuses to write a stale matrix."""
    values = _transform_values(["xformOp:translate"], translate=[0, 0, 0])
    stage, sim, commands, _ = make_write_stage(values)
    commands.before_apply = lambda: sim.values.update(xformOpOrder=["xformOp:scale"])
    result = stage.write_property(PATH, "xformOp:translate", [1, 2, 3])
    assert result["applied"] is False
    assert "Transform operations changed before execution" in result["outcome"]
    assert sim.writes == []


def test_ops_without_values_compose_as_identity() -> None:
    """An op listed in the order but unreadable contributes nothing to the recomposed matrix."""
    values = _transform_values(["xformOp:translate", "xformOp:scale"], translate=[0, 0, 0])
    stage, sim, _, _ = make_write_stage(values)
    assert stage.write_property(PATH, "xformOp:translate", [1, 2, 3])["applied"]
    expected = np.eye(4)
    expected[3, :3] = [1, 2, 3]
    np.testing.assert_allclose(sim.writes[1][2].reshape(4, 4), expected)


@pytest.mark.parametrize(
    "order",
    [["xformOp:scale"], ["xformOp:translate", "xformOp:shear"]],
    ids=["op-not-in-order", "unsupported-op"],
)
def test_transform_edits_that_cannot_be_composed_leave_the_rendered_matrix_alone(order: list[str]) -> None:
    """Only the edited attribute is written when the op stack cannot be recomposed."""
    values = _transform_values(order, translate=[0, 0, 0], scale=[1, 1, 1], shear=[1])
    stage, sim, commands, _ = make_write_stage(values)
    assert stage.write_property(PATH, "xformOp:translate", [1, 2, 3])["applied"]
    assert [name for _, name, _ in sim.writes] == ["xformOp:translate"]
    assert commands.submitted == [("plain", "xformOp:translate", ())]


@pytest.mark.parametrize("error", [TimeoutError("not confirmed"), ReloadingError("world replaced")])
def test_unconfirmed_or_replaced_edits_propagate(error: Exception) -> None:
    """Timeouts and reloads reach the caller, since the edit may still apply or no longer matters."""
    stage, _, commands, host = make_write_stage({"size": np.asarray(1.0)})
    pending = Mock(spec=Future)
    pending.result.side_effect = error
    commands.submit = lambda *args: pending
    with pytest.raises(type(error), match=str(error)):
        stage.write_property(PATH, "size", 2.0)
    pending.result.assert_called_once_with(timeout=WRITE_TIMEOUT_SECONDS)
    host.wait_for_time.assert_not_called()


def test_a_refused_write_is_reported_as_rejected_with_the_simulation_message() -> None:
    """Failures from the simulation become a rejected receipt instead of an exception."""
    stage, sim, _, host = make_write_stage({"size": np.asarray(1.0)})
    sim.write = Mock(side_effect=RuntimeError("tensor is read-only"))
    result = stage.write_property(PATH, "size", 2.0)
    assert result == {
        "applied": False,
        "path": PATH,
        "name": "size",
        "lifecycle": "rejected",
        "outcome": "tensor is read-only",
    }
    host.wait_for_time.assert_not_called()


def test_reset_pose_columns_reset_only_the_prims_that_need_it() -> None:
    """Prims already below a reset stack get only their pose, so their hierarchy input is not restamped."""
    from isaacsim.application.host.impl.stage_access import reset_pose_columns

    resets = {"/A": True, "/B": False, "/C": True}
    view = SimpleNamespace(read=lambda paths, name: np.array([resets[path] for path in paths]))
    matrices = np.tile(np.eye(4).reshape(1, 16), (3, 1))
    columns = reset_pose_columns(view, ["/A", "/B", "/C"], matrices)
    assert [(paths, name) for paths, name, _ in columns] == [
        (["/B"], "omni:resetXformStack"),
        (["/A", "/B", "/C"], "omni:xform"),
    ]
    np.testing.assert_array_equal(columns[0][2], [True])
    assert reset_pose_columns(SimpleNamespace(read=lambda paths, name: np.ones(1, bool)), ["/A"], matrices[:1])[0][
        1
    ] == ("omni:xform")


@pytest.mark.parametrize("name", ["omni:fabric:worldMatrix", "worldMatrix"])
def test_world_matrices_are_derived_and_not_writable(name: str) -> None:
    """World matrices are derived from local transforms, so the property API reports and refuses them as read-only.

    Args:
        name: World matrix attribute.
    """
    from isaacsim.application.host.impl.stage_access import describe_attribute, encode_value

    assert describe_attribute(name, np.eye(4).reshape(1, 16))["writable"] is False
    with pytest.raises(WriteRejectedError, match="is not writable"):
        encode_value(np.eye(4).reshape(1, 16), np.eye(4).reshape(-1).tolist(), name)


@pytest.mark.parametrize("name", ["omni:resetXformStack", "omni:fabric:resetXformStack"])
def test_transform_stack_resets_are_not_writable(name: str) -> None:
    """Physics engines reset a body's stack once, so the property API refuses edits that would clear it.

    Args:
        name: Reset flag attribute.
    """
    from isaacsim.application.host.impl.stage_access import describe_attribute, encode_value

    assert describe_attribute(name, np.array([True]))["writable"] is False
    with pytest.raises(WriteRejectedError, match="is not writable"):
        encode_value(np.array([True]), False, name)


def test_reset_pose_columns_reset_every_prim_when_the_flags_cannot_be_read() -> None:
    """A read that fails because one prim has no flag resets every prim, which leaves each pose correct."""
    from isaacsim.application.host.impl.stage_access import reset_pose_columns

    def read(paths: list[str], name: str) -> Any:
        raise RuntimeError("No value for attribute 'omni:resetXformStack'")

    matrices = np.tile(np.eye(4).reshape(1, 16), (2, 1))
    columns = reset_pose_columns(SimpleNamespace(read=read), ["/A", "/B"], matrices)
    assert [(paths, name) for paths, name, _ in columns] == [
        (["/A", "/B"], "omni:resetXformStack"),
        (["/A", "/B"], "omni:xform"),
    ]


def _authoring_scene(tmp_path: Any) -> Any:
    """Open a real authoring session over a cube with bool, int, float, vector and time code attributes.

    Args:
        tmp_path: Temporary scene directory.

    Returns:
        The authoring session.
    """
    from isaacsim.viewports.authoring import AuthoringSession
    from pxr import Sdf, Usd

    path = tmp_path / "scene.usda"
    stage = Usd.Stage.CreateNew(str(path))
    prim = stage.DefinePrim(PATH, "Cube")
    for name, kind in AUTHORED_TYPES.items():
        prim.CreateAttribute(name, getattr(Sdf.ValueTypeNames, kind))
    stage.GetRootLayer().Save()
    return AuthoringSession(str(path))


# Attribute name, USD type, and the NumPy value the simulation reads for it.
AUTHORED_TYPES = {
    "custom:flag": "Bool",
    "custom:count": "Int",
    "custom:unsigned": "UInt",
    "custom:weight": "Half",
    "custom:scale": "Float",
    "custom:length": "Double",
    "custom:cell": "Int3",
    "custom:offset": "Double3",
    "custom:color": "Float3",
    "custom:frame": "Matrix4d",
    "custom:time": "TimeCode",
}
CURRENT_VALUES = {
    "custom:flag": np.asarray(False),
    "custom:count": np.asarray(0, np.int32),
    "custom:unsigned": np.asarray(0, np.uint32),
    "custom:weight": np.asarray(0.0, np.float16),
    "custom:scale": np.asarray(0.0, np.float32),
    "custom:length": np.asarray(0.0),
    "custom:cell": np.zeros(3, np.int32),
    "custom:offset": np.zeros(3),
    "custom:color": np.zeros(3, np.float32),
    "custom:frame": np.zeros(16),
    "custom:time": np.asarray(0.0),
}


@pytest.mark.parametrize(
    ("name", "value"), [("custom:flag", 1), ("custom:flag", 0), ("custom:flag", 1.0), ("custom:count", True)]
)
def test_authored_edit_accepts_client_numbers_for_bools_and_bools_for_numbers(
    tmp_path: Any, name: str, value: Any
) -> None:
    """With durable authoring, a client's 0 or 1 for a bool and a bool for a number are authored like the runtime value.

    Args:
        tmp_path: Temporary scene directory.
        name: Edited attribute.
        value: Client value.
    """
    session = _authoring_scene(tmp_path)
    stage, sim, _, _ = make_write_stage(dict(CURRENT_VALUES), authoring=session)
    assert stage.write_property(PATH, name, value)["applied"]
    authored = session.stage.GetPrimAtPath(PATH).GetAttribute(name).Get()
    assert authored == sim.writes[-1][2][0].item() and type(authored) is type(sim.writes[-1][2][0].item())


def _client_values() -> list[Any]:
    """Client values of every shape the host can receive, including ones encode_value refuses."""
    return [
        0, 1, 2, -1, 2.0, 2.5, True, False, "3", "2.5", "x", [1], (0.0,), [True], [1, 2, 3], [1.0, 2.0, 3.0],
        [1.5, 2, 3], [True, 2, 3], [[1, 2], [3]], ["1", "2", "3"], list(range(16)), [[1.0] * 4] * 4, None,
        float("nan"), 1e6, 300, [True, "2", 3], [2.0, "3", 1], ["2", 2.0, 2.0],
    ]  # fmt: skip


@pytest.mark.parametrize("name", list(AUTHORED_TYPES))
def test_every_value_encode_value_accepts_is_authored_with_the_same_meaning(tmp_path: Any, name: str) -> None:
    """Durable authoring accepts each client value the runtime encoding accepts, and authors the same value.

    Args:
        tmp_path: Temporary scene directory.
        name: Attribute under test.
    """
    session = _authoring_scene(tmp_path)
    attr = session.stage.GetPrimAtPath(PATH).GetAttribute(name)
    for value in _client_values():
        try:
            with np.errstate(over="ignore"):
                encoded = np.asarray(encode_value(CURRENT_VALUES[name], value, name), dtype=float).reshape(-1)
        except WriteRejectedError:
            continue
        session.edit(PATH, name, value)
        authored = attr.Get()
        if hasattr(authored, "GetValue"):  # A time code.
            authored = authored.GetValue()
        elif name == "custom:frame":
            authored = [component for row in authored for component in row]
        np.testing.assert_array_equal(np.asarray(authored, dtype=float).reshape(-1), encoded, err_msg=repr(value))
