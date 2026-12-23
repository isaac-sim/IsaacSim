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

"""Exercise Newton publication, stage ownership, and participant failure handling."""

from __future__ import annotations

import re
import threading
from itertools import pairwise
from pathlib import Path
from types import SimpleNamespace
from typing import Any, NamedTuple

import numpy as np
import pytest
from isaacsim.physics_engines.newton import NewtonConfig, NewtonStage
from isaacsim.physics_engines.newton.impl import execution as execution_module
from isaacsim.physics_engines.newton.impl.execution import NewtonExecution
from isaacsim.physics_engines.runtime import setup
from isaacsim.usd.ovstage import get_stage_pointer
from isaacsim_test import SIMULATION_STAGE_HEADER

_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Sphere "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
) {
    double radius = 0.1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    uniform token[] xformOpOrder = ["xformOp:translate"]
}
"""


class _Column(NamedTuple):
    """One prim's attribute value with the storage properties consumers check."""

    value: np.ndarray
    is_array: bool
    semantic: int


def _read(stage: Any, path: str, attribute_name: str, ordinal: int) -> _Column | None:
    """Read one prim's attribute value as a flat array.

    Args:
        stage: Native OVStage wrapper owned by the test host.
        path: Prim path.
        attribute_name: Attribute to read.
        ordinal: Sealed version to read.

    Returns:
        The value and its storage properties, or None when the prim has no such attribute.
    """
    import ovstage

    with ovstage.PathDictionary(stage) as paths:
        attribute = paths.intern_token(attribute_name)
        with paths.create_path_list_from_strings([path]) as path_list:
            with stage.query_from_path_list(path_list) as query:
                with stage.read_attributes(query, [attribute], ovstage.OrdinalRange.latest(ordinal)) as read:
                    read.wait()
                    group = read.fetch_next()
                    if group is None:
                        return None
                    with group:
                        column = group.columns[0]
                        tensor = column.data_row_index(0) if column.is_array else 0
                        value = np.array(column.array(tensor), copy=True).reshape(-1)
                        return _Column(value, column.is_array, int(column.semantic))


def _world_matrix(stage: Any, path: str, ordinal: int) -> np.ndarray | None:
    """Read one prim's world matrix.

    Args:
        stage: Native OVStage wrapper owned by the test host.
        path: Prim path.
        ordinal: Sealed version to read.

    Returns:
        The 4x4 world matrix, or None when the prim has none.
    """
    column = _read(stage, path, "omni:fabric:worldMatrix", ordinal)
    return None if column is None else column.value.reshape(4, 4)


def _journal(stage: Any, ordinal: int) -> tuple[np.ndarray, np.ndarray]:
    """Decode the transform journal with the layout that the native-header test pins.

    Args:
        stage: Native OVStage wrapper owned by the test host.
        ordinal: Sealed version to read.

    Returns:
        The header record and the entry records.
    """
    column = _read(stage, execution_module._JOURNAL_PRIM, execution_module._JOURNAL_ATTRIBUTE, ordinal)
    # The renderer accepts only an untyped uint8 array column.
    assert column.is_array and column.semantic == 0 and column.value.dtype == np.uint8
    payload = column.value
    header_type, entry_type = execution_module._JOURNAL_HEADER, execution_module._JOURNAL_ENTRY
    header = payload[: header_type.itemsize].view(header_type)[0]
    return header, payload[header_type.itemsize :].view(entry_type)


def test_journal_layout_matches_the_native_header() -> None:
    """The Python journal writer uses the constants and record layout that native readers compile against."""
    # The header ships in the source tree and in the build's developer environment; staged tests reach either.
    candidates = [
        parent / layout / "isaacsim/common/ovstage/TransformJournal.hpp"
        for parent in (*Path(__file__).resolve().parents, *Path(__file__).absolute().parents)
        for layout in ("common/ovstage/include", "developer-environment/include")
    ]
    header_file = next((candidate for candidate in candidates if candidate.is_file()), None)
    if header_file is None:
        pytest.skip("TransformJournal.hpp is not available next to these tests")
    source = header_file.read_text()

    def constant(name: str) -> str:
        return re.search(rf"\b{name}(?:\[\])?\s*=\s*([^;]+);", source).group(1).strip()

    def fields(struct: str) -> list[tuple[str, str, str]]:
        body = re.search(rf"struct {struct}\s*{{(.*?)\n}};", source, re.S).group(1)
        body = re.sub(r"/\*.*?\*/", "", body, flags=re.S)
        return re.findall(r"(uint64_t|double)\s+(\w+)(\[\d+\])?\s*\{", body)

    def snake(name: str) -> str:
        return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()

    def dtype(struct: str) -> np.dtype:
        kinds = {"uint64_t": "<u8", "double": "<f8"}
        return np.dtype(
            [
                (snake(name), kinds[kind], (int(extent[1:-1]),)) if extent else (snake(name), kinds[kind])
                for kind, name, extent in fields(struct)
            ]
        )

    assert constant("g_kTransformJournalPrimPath") == f'"{execution_module._JOURNAL_PRIM}"'
    assert constant("g_kTransformJournalAttribute") == f'"{execution_module._JOURNAL_ATTRIBUTE}"'
    assert int(constant("g_kTransformJournalMagic").removesuffix("ULL"), 16) == execution_module._JOURNAL_MAGIC
    assert int(constant("g_kTransformJournalVersion")) == execution_module._JOURNAL_VERSION
    for struct, layout in (
        ("TransformJournalHeader", execution_module._JOURNAL_HEADER),
        ("TransformJournalEntry", execution_module._JOURNAL_ENTRY),
    ):
        assert dtype(struct) == layout
        assert f"sizeof({struct}) == {layout.itemsize})" in source


def _writes_at(stage: Any, ordinal: int) -> dict[str, int]:
    """Count the prims each attribute was written on at exactly one sealed ordinal, across the whole stage.

    An exact-range read of an ordinal needs it to be the newest change, so call this right after sealing it.

    Args:
        stage: Native OVStage wrapper owned by the test host.
        ordinal: Sealed version to inspect.

    Returns:
        Prim counts keyed by attribute name.
    """
    import ovstage

    writes: dict[str, int] = {}
    with ovstage.PathDictionary(stage) as paths, stage.query() as query:
        attributes = list(query.result().attributes)
        # Query discovery hides reserved rows and can omit columns created after population, so name them too.
        # OVStage stores omni:xform and omni:resetXformStack under their Fabric names; listing both would count twice.
        for hidden in (
            "usd-prim-type",
            "usd-schemas",
            "omni:fabric:localMatrix",
            "omni:fabric:resetXformStack",
            "omni:fabric:worldMatrix",
            "omni:isaac:transformJournal",
        ):
            token = paths.intern_token(hidden)
            if token not in attributes:
                attributes.append(token)
        with stage.read_attributes(query, attributes, ovstage.OrdinalRange.between(ordinal, ordinal)) as read:
            read.wait()
            group = read.fetch_next()
            while group is not None:
                with group:
                    for column in group.columns:
                        name = paths.token_to_string(column.attribute)
                        writes[name] = writes.get(name, 0) + group.prim_count
                group = read.fetch_next()
    return writes


def _height(stage: Any, ordinal: int) -> float:
    """Read the height of the body world matrix published to the host's stage.

    Args:
        stage: Native OVStage wrapper owned by the test host.
        ordinal: Sealed version to read.

    Returns:
        Published height of the body.
    """
    return float(_world_matrix(stage, "/Body", ordinal)[3, 2])


@pytest.mark.parametrize("hierarchy_model", ["auto", "cpu", "gpu"])
def test_execution_publishes_without_sealing_or_owning_stage(hierarchy_model: str) -> None:
    """Read a nondefault input version, skip zero-time integration, and publish later versions.

    Args:
        hierarchy_model: World-transform computation model used for this execution.
    """
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    execution.set_hierarchy_computation_model(hierarchy_model)
    with ovstage.Stage("newton-participant") as stage:
        if hierarchy_model == "gpu" and execution_module._BodyPoses._offered_gpu_model(stage) is None:
            pytest.skip("OVStage does not offer GPU incremental hierarchy evaluation")
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=7, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(7).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 7, 8)
            if hierarchy_model != "auto":
                selected = (
                    ovstage.HierarchyComputationModel.CPU_INCREMENTAL
                    if hierarchy_model == "cpu"
                    else ovstage.HierarchyComputationModel.GPU_INCREMENTAL
                )
                assert execution._world_matrices._hierarchy_model == selected
            with pytest.raises(RuntimeError, match="after Newton is attached"):
                execution.set_hierarchy_computation_model("cpu")
            assert engine.model.body_count == 1
            assert engine.state_0 is not None
            # Native participants do not require a second, process-wide pxr stage.
            from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView

            assert engine.usd_stage is None
            body_view = NewtonSimView(engine).create_rigid_body_view("/Body")
            assert body_view.count == 1
            assert body_view.body_paths == ["/Body"]
            with stage.get_attribute_write_floor() as floor:
                assert floor.fetch() == 7
            stage.advance_write_floor(8).wait()
            assert _height(stage, 8) == pytest.approx(2.0)
            assert execution.execute(0, 0, 8, 9)
            assert engine.step_count == 0
            stage.advance_write_floor(9).wait()
            assert _height(stage, 9) == pytest.approx(2.0)
            for step in range(1, 11):
                ordinal = step + 9
                assert execution.execute(step * 10_000_000, 10_000_000, ordinal - 1, ordinal)
                with stage.get_attribute_write_floor() as floor:
                    assert floor.fetch() == ordinal - 1
                stage.advance_write_floor(ordinal).wait()
            assert engine.step_count == 10
            assert _height(stage, 19) < 1.99
            assert _height(stage, 19) == pytest.approx(engine.get_body_position("/Body")[2], abs=1.0e-5)
        finally:
            execution.close()
        # Closing the execution must not destroy the host's native instance.
        with stage.get_attribute_write_floor() as floor:
            assert floor.fetch() == 19
        assert not engine.has_attached_stage()
        execution.close()


_SCALED_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Sphere "Body" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
) {
    double radius = 0.1
    float physics:mass = 1
    double3 xformOp:translate = (0, 0, 2)
    float3 xformOp:scale = (2, 2, 2)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]

    def Xform "Marker" {
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""

_PARENTED_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Xform "Parent" {
    double3 xformOp:translate = (5, 0, 0)
    uniform token[] xformOpOrder = ["xformOp:translate"]
    def Sphere "Body" (
        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
    ) {
        double radius = 0.1
        float physics:mass = 1
        double3 xformOp:translate = (0, 0, 2)
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }
}
"""


def test_a_body_below_a_moved_parent_keeps_the_engine_pose() -> None:
    """The reset transform stack keeps a body's derived world at the engine pose, not composed with its parent."""
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-parented-body") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _PARENTED_SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        np.testing.assert_allclose(_world_matrix(stage, "/Parent/Body", 1)[3, :3], [5, 0, 2])
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            stage.advance_write_floor(2).wait()
            for step in range(1, 6):
                ordinal = step + 2
                assert execution.execute(step * 10_000_000, 10_000_000, ordinal - 1, ordinal)
                stage.advance_write_floor(ordinal).wait()
            body = _world_matrix(stage, "/Parent/Body", 7)
            np.testing.assert_allclose(body[3, :3], engine.get_body_position("/Parent/Body"), atol=1.0e-5)
            assert body[3, 0] == pytest.approx(5.0, abs=1.0e-4)
        finally:
            execution.close()


def test_a_failed_gpu_hierarchy_computation_leaves_worlds_to_the_floor_advance() -> None:
    """Publication survives a failed GPU hierarchy computation and stops retrying it after the first failure."""
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-hierarchy-failure") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _PARENTED_SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        execution.initialize(get_stage_pointer(stage), 0, 1, 2)
        stage.advance_write_floor(2).wait()
        poses = execution._world_matrices
        native = poses._stage
        try:
            attempts = []

            def fail(*args: object) -> None:
                attempts.append(args)
                raise RuntimeError("Injected hierarchy failure")

            poses._hierarchy_model = ovstage.HierarchyComputationModel.GPU_INCREMENTAL
            poses._stage = SimpleNamespace(compute_hierarchy=fail, write_attribute=native.write_attribute)
            for step in range(1, 4):
                ordinal = step + 2
                assert execution.execute(step * 10_000_000, 10_000_000, ordinal - 1, ordinal)
                stage.advance_write_floor(ordinal).wait()
            assert len(attempts) == 1 and poses._hierarchy_model is None
            # The floor advance derived the world matrix from the published pose.
            np.testing.assert_allclose(
                _world_matrix(stage, "/Parent/Body", 5)[3, :3], engine.get_body_position("/Parent/Body"), atol=1.0e-5
            )
        finally:
            poses._stage = native
            execution.close()


def test_gpu_hierarchy_discovery_is_optional() -> None:
    """Bodies use the GPU incremental model only when offered, and a failed discovery leaves worlds to the floor."""
    setup()
    import ovstage

    gpu = ovstage.HierarchyComputationModel.GPU_INCREMENTAL
    cpu = ovstage.HierarchyComputationModel.CPU_INCREMENTAL

    def offering(*models: Any) -> SimpleNamespace:
        return SimpleNamespace(
            get_hierarchy_computation_models=lambda: [SimpleNamespace(model_id=model) for model in models]
        )

    def unavailable() -> list[Any]:
        raise RuntimeError("Injected discovery failure")

    offered = execution_module._BodyPoses._offered_gpu_model
    assert offered(offering(cpu, gpu)) == gpu
    assert offered(offering(cpu)) is None
    assert offered(SimpleNamespace(get_hierarchy_computation_models=unavailable)) is None


@pytest.mark.parametrize("requested", ["auto", "cpu", "gpu"])
def test_pose_publisher_selects_the_requested_hierarchy_model(requested: str, monkeypatch: pytest.MonkeyPatch) -> None:
    """Select explicit CPU/GPU independently of the stage's default model.

    Args:
        requested: Requested hierarchy evaluation model.
        monkeypatch: Fixture for replacing GPU model discovery.
    """
    setup()
    import ovnewton
    import ovstage

    gpu = ovstage.HierarchyComputationModel.GPU_INCREMENTAL
    cpu = ovstage.HierarchyComputationModel.CPU_INCREMENTAL
    discoveries = []

    def offered(stage: Any) -> Any:
        discoveries.append(stage)
        return gpu

    monkeypatch.setattr(execution_module._BodyPoses, "_offered_gpu_model", staticmethod(offered))
    with ovstage.Stage("newton-hierarchy-selection") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        poses = execution_module._BodyPoses(
            stage, ["/Body"], np.array([[0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0]]), 1, requested
        )
        try:
            assert poses._hierarchy_model == (cpu if requested == "cpu" else gpu)
            assert len(discoveries) == (0 if requested == "cpu" else 1)
        finally:
            poses.close()


def test_explicit_gpu_rejects_missing_support_and_auto_keeps_the_fallback(monkeypatch: pytest.MonkeyPatch) -> None:
    """Keep automatic fallback optional while rejecting an unavailable explicit GPU request.

    Args:
        monkeypatch: Fixture for replacing GPU model discovery.
    """
    setup()
    import ovnewton
    import ovstage

    monkeypatch.setattr(execution_module._BodyPoses, "_offered_gpu_model", staticmethod(lambda stage: None))
    body_q = np.array([[0.0, 0.0, 2.0, 0.0, 0.0, 0.0, 1.0]])
    with ovstage.Stage("newton-hierarchy-unavailable") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        with pytest.raises(RuntimeError, match="GPU incremental hierarchy evaluation is unavailable"):
            execution_module._BodyPoses(stage, ["/Body"], body_q, 1, "gpu")
        poses = execution_module._BodyPoses(stage, ["/Body"], body_q, 1, "auto")
        try:
            assert poses._hierarchy_model is None
        finally:
            poses.close()


@pytest.mark.parametrize("requested", ["cpu", "gpu"])
def test_explicit_hierarchy_failure_propagates_and_failed_gpu_is_not_retried(requested: str) -> None:
    """Propagate explicit-model failures and disable a failed GPU model for that attachment.

    Args:
        requested: Explicit hierarchy evaluation model.
    """
    setup()
    import ovstage

    attempts = []

    def fail(*args: object) -> None:
        attempts.append(args)
        raise ValueError("Injected hierarchy failure")

    poses = object.__new__(execution_module._BodyPoses)
    poses._stage = SimpleNamespace(compute_hierarchy=fail)
    poses._hierarchy_computation_model = requested
    selected = (
        ovstage.HierarchyComputationModel.CPU_INCREMENTAL
        if requested == "cpu"
        else ovstage.HierarchyComputationModel.GPU_INCREMENTAL
    )
    poses._hierarchy_model = selected
    with pytest.raises(ValueError, match="Injected hierarchy failure"):
        poses._compute_hierarchy(1, 2)
    assert attempts == [(1, 2, selected)]
    if requested == "gpu":
        assert poses._hierarchy_model is None
        with pytest.raises(RuntimeError, match="GPU incremental hierarchy evaluation is unavailable"):
            poses._compute_hierarchy(1, 2)
        assert len(attempts) == 1
    else:
        assert poses._hierarchy_model == selected


def test_execution_hierarchy_choices_are_independent_and_invalid_values_leave_them_unchanged() -> None:
    """Keep requests local to an execution and reject unknown names without replacing the request."""
    first = NewtonExecution(NewtonStage())
    second = NewtonExecution(NewtonStage())
    first.set_hierarchy_computation_model("cpu")
    second.set_hierarchy_computation_model("gpu")
    with pytest.raises(ValueError, match="Hierarchy computation model must be"):
        first.set_hierarchy_computation_model("cuda")
    assert first._hierarchy_computation_model == "cpu"
    assert second._hierarchy_computation_model == "gpu"


_STATIC_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Cube "Ground" (
    prepend apiSchemas = ["PhysicsCollisionAPI"]
) {
    double size = 1
}
"""


@pytest.mark.parametrize("hierarchy_model", ["auto", "gpu"])
def test_execution_without_transform_publication_steps_without_writing(hierarchy_model: str) -> None:
    """Integrate bodies without writing poses, the journal, or derived world matrices to the stage.

    Args:
        hierarchy_model: Hierarchy selection, which is not evaluated when nothing is published.
    """
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    execution.set_hierarchy_computation_model(hierarchy_model)
    execution.set_publish_transforms(False)
    with ovstage.Stage("newton-participant-unpublished") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCALED_SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        authored = _world_matrix(stage, "/Body", 1)
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            with pytest.raises(RuntimeError, match="after Newton is attached"):
                execution.set_publish_transforms(True)
            stage.advance_write_floor(2).wait()
            assert _writes_at(stage, 2) == {}
            for step in range(1, 11):
                ordinal = step + 2
                assert not execution.execute(step * 10_000_000, 10_000_000, ordinal - 1, ordinal)
                stage.advance_write_floor(ordinal).wait()
                assert _writes_at(stage, ordinal) == {}
            assert engine.step_count == 10
            assert engine.get_body_position("/Body")[2] < 1.99
            np.testing.assert_array_equal(_world_matrix(stage, "/Body", 12), authored)
        finally:
            execution.close()
        assert not engine.has_attached_stage()


def test_solver_advances_between_transform_outputs() -> None:
    """Advance engine state every step and publish the latest body pose on the fourth step."""
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    execution.set_hierarchy_computation_model("cpu")
    with ovstage.Stage("newton-sparse-transform-output") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            stage.advance_write_floor(2).wait()
            initial = _world_matrix(stage, "/Body", 2)
            for step in range(1, 5):
                ordinal = step + 2
                output_due = step == 4
                assert (
                    execution.execute(
                        step * 10_000_000,
                        10_000_000,
                        ordinal - 1,
                        ordinal if output_due else None,
                    )
                    == output_due
                )
                stage.advance_write_floor(ordinal).wait()
                assert engine.get_body_position("/Body")[2] < initial[3, 2]
                if not output_due:
                    assert _writes_at(stage, ordinal) == {}
                    np.testing.assert_array_equal(_world_matrix(stage, "/Body", ordinal), initial)
            assert engine.step_count == 4
            assert _world_matrix(stage, "/Body", 6)[3, 2] == pytest.approx(engine.get_body_position("/Body")[2])
        finally:
            execution.close()


@pytest.mark.parametrize("publish_transforms", [True, False])
def test_execution_reports_structure_only_for_its_first_publication(publish_transforms: bool) -> None:
    """Report structure for the initial publication of each attachment, existing values after it, and none without one.

    Args:
        publish_transforms: Whether the execution writes body transforms at all.
    """
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    execution.set_publish_transforms(publish_transforms)
    # The same execution attaches again for a second run, which starts with its own first publication.
    for run in range(2):
        with ovstage.Stage(f"newton-output-writes-{run}") as stage:
            ovstage.population.open_usd_from_string_with_desc(
                stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
            )
            stage.advance_write_floor(1).wait()
            published = "existing_values" if publish_transforms else "none"
            try:
                execution.initialize(get_stage_pointer(stage), 0, 1, 2)
                assert execution.last_output_writes() == ("structure" if publish_transforms else "none")
                stage.advance_write_floor(2).wait()
                # Outputs alternate with steps that publish nothing, which report nothing written.
                for step in range(1, 5):
                    ordinal = step + 2
                    output_due = step % 2 == 0
                    wrote = execution.execute(
                        step * 10_000_000, 10_000_000, ordinal - 1, ordinal if output_due else None
                    )
                    assert wrote == (output_due and publish_transforms)
                    assert execution.last_output_writes() == (published if output_due else "none"), step
                    stage.advance_write_floor(ordinal).wait()
            finally:
                execution.close()


def test_execution_publishes_body_poses_as_reset_local_transforms() -> None:
    """Publish body poses through ``omni:xform`` under a reset stack, keeping authored scale, as OVPhysX does."""
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-world-matrices") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCALED_SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        # The physics description also selects descendant geometry and its authored world matrix.
        np.testing.assert_allclose(_world_matrix(stage, "/Body/Marker", 1)[3, :3], [2, 0, 2])
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            stage.advance_write_floor(2).wait()
            # Like OVPhysX, each publication writes the body's local transform (stored as omni:fabric:localMatrix)
            # and the journal, and OVStage derives the body's world matrix when the floor advances. Only the
            # first publication resets the body's transform stack.
            expected = {"omni:fabric:localMatrix": 1, "omni:fabric:worldMatrix": 2, "omni:isaac:transformJournal": 1}
            assert _writes_at(stage, 2) == {**expected, "omni:fabric:resetXformStack": 1}
            for step in range(1, 11):
                ordinal = step + 2
                assert execution.execute(step * 10_000_000, 10_000_000, ordinal - 1, ordinal)
                stage.advance_write_floor(ordinal).wait()
                assert _writes_at(stage, ordinal) == expected
            body = _world_matrix(stage, "/Body", 12)
            np.testing.assert_allclose(body[:3, :3], 2.0 * np.eye(3), atol=1.0e-5)
            assert body[3, 2] == pytest.approx(engine.get_body_position("/Body")[2], abs=1.0e-5)
            assert body[3, 2] < 1.99
            marker = _world_matrix(stage, "/Body/Marker", 12)
            np.testing.assert_allclose(marker[3, :3], body[3, :3] + [2, 0, 0], atol=1.0e-5)
            # The journal chain starts at the initial input and stays unbroken across consecutive outputs.
            header, entries = _journal(stage, 12)
            assert header["magic"] == 0x4A4E525458465349 and header["version"] == 1
            assert (header["base_ordinal"], header["ordinal"], header["entry_count"]) == (1, 12, 1)
            # Native producers keep the high bit clear; Newton's generations keep it set.
            assert header["generation"] >> 63 == 1
            with ovstage.PathDictionary(stage) as paths:
                assert entries[0]["prim_path"] == paths.intern_path("/Body").raw_id
            np.testing.assert_array_equal(entries[0]["world_matrix"], body.reshape(16))
            # A skipped ordinal breaks the chain, which restarts at the activation's input.
            stage.advance_write_floor(13).wait()
            assert execution.execute(110_000_000, 10_000_000, 13, 14)
            stage.advance_write_floor(14).wait()
            restarted, _ = _journal(stage, 14)
            assert (restarted["base_ordinal"], restarted["ordinal"]) == (13, 14)
            assert restarted["generation"] == header["generation"]
            # Descendant worlds remain coherent after the journal chain restarts.
            np.testing.assert_allclose(
                _world_matrix(stage, "/Body/Marker", 14)[3, :3],
                _world_matrix(stage, "/Body", 14)[3, :3] + [2, 0, 0],
                atol=1.0e-5,
            )
        finally:
            execution.close()


_ROTATED_SCENE = SIMULATION_STAGE_HEADER + """def PhysicsScene "Scene" {}
def Cube "Box" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
) {
    double size = 0.2
    float physics:mass = 1
    double3 xformOp:translate = (1, 0, 2)
    float3 xformOp:rotateXYZ = (30, 0, 45)
    float3 xformOp:scale = (1, 2, 3)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ", "xformOp:scale"]
}
def Capsule "Pill" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI", "PhysicsMassAPI"]
) {
    double radius = 0.1
    double height = 0.3
    float physics:mass = 1
    double3 xformOp:translate = (-1, 0, 3)
    float3 xformOp:rotateXYZ = (0, 60, 0)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
}
"""


def test_execution_maps_several_bodies_by_path() -> None:
    """World matrices and journal entries stay paired with their bodies across prim types and rotations."""
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-bodies") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _ROTATED_SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        authored = {path: _world_matrix(stage, path, 1) for path in ("/Box", "/Pill")}
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            stage.advance_write_floor(2).wait()
            # Before any step, publication reproduces each body's authored world matrix exactly.
            for path, matrix in authored.items():
                np.testing.assert_allclose(_world_matrix(stage, path, 2), matrix, atol=1.0e-5)
            for step in range(1, 6):
                assert execution.execute(step * 10_000_000, 10_000_000, step + 1, step + 2)
                stage.advance_write_floor(step + 2).wait()
            _, entries = _journal(stage, 7)
            with ovstage.PathDictionary(stage) as paths:
                journal = {
                    paths.path_to_string(ovstage.PrimPath(int(entry["prim_path"]))): entry["world_matrix"]
                    for entry in entries
                }
            assert set(journal) == {"/Box", "/Pill"}
            for path in journal:
                published = _world_matrix(stage, path, 7)
                np.testing.assert_array_equal(journal[path], published.reshape(16))
                np.testing.assert_allclose(published[3, :3], engine.get_body_position(path), atol=1.0e-5)
                # Falling preserves each body's authored scale.
                np.testing.assert_allclose(
                    np.linalg.svd(published[:3, :3], compute_uv=False),
                    np.linalg.svd(authored[path][:3, :3], compute_uv=False),
                    atol=1.0e-5,
                )
        finally:
            execution.close()


@pytest.mark.parametrize("hierarchy_model", ["auto", "cpu", "gpu"])
@pytest.mark.parametrize("gpu_available", [False, True])
def test_execution_steps_a_model_without_rigid_bodies(
    hierarchy_model: str, gpu_available: bool, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Keep explicit GPU availability checks consistent even when there are no body poses to publish.

    Args:
        hierarchy_model: Requested world-transform computation model.
        gpu_available: Whether the stage offers GPU incremental evaluation.
        monkeypatch: Override hierarchy discovery independently of the host GPU.
    """
    setup()
    import ovnewton
    import ovstage

    monkeypatch.setattr(
        execution_module._BodyPoses,
        "_offered_gpu_model",
        staticmethod(lambda _: ovstage.HierarchyComputationModel.GPU_INCREMENTAL if gpu_available else None),
    )
    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    execution.set_hierarchy_computation_model(hierarchy_model)
    with ovstage.Stage("newton-participant-static") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _STATIC_SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        try:
            if hierarchy_model == "gpu" and not gpu_available:
                with pytest.raises(RuntimeError, match="GPU incremental hierarchy evaluation is unavailable"):
                    execution.initialize(get_stage_pointer(stage), 0, 1, 2)
                with stage.get_attribute_write_floor() as floor:
                    assert floor.fetch() == 1
                return
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            assert engine.model.body_count == 0
            stage.advance_write_floor(2).wait()
            assert not execution.execute(10_000_000, 10_000_000, 2, 3)
            assert engine.step_count == 1
            assert not engine.last_step_failed
        finally:
            execution.close()


def test_execution_propagates_solver_failure(monkeypatch: pytest.MonkeyPatch) -> None:
    """A solver exception reaches the host and invalidates the captured graph."""
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-failure") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            stage.advance_write_floor(2).wait()

            def fail_step(dt: float) -> None:
                raise RuntimeError("Injected solver failure")

            monkeypatch.setattr(engine, "_advance_physics", fail_step)
            with pytest.raises(RuntimeError, match="Injected solver failure"):
                execution.execute(10_000_000, 10_000_000, 2, 3)
            assert engine.last_step_failed
            assert engine.step_count == 0
            assert engine._graph is None
            with stage.get_attribute_write_floor() as floor:
                assert floor.fetch() == 2
        finally:
            execution.close()


def test_execution_rejects_missing_runtime(monkeypatch: pytest.MonkeyPatch) -> None:
    """Missing optional dependencies cannot turn a physics participant into a silent no-op."""
    setup()
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu"))
    execution = NewtonExecution(engine)

    def missing_runtime() -> tuple[Any, Any, Any]:
        raise ImportError("Injected unavailable Newton runtime")

    monkeypatch.setattr(engine, "_import_engine", missing_runtime)
    with ovstage.Stage("newton-participant-missing-runtime") as stage:
        try:
            with pytest.raises(RuntimeError, match="requires the Newton, Warp, and OVNewton runtimes"):
                execution.initialize(get_stage_pointer(stage), 0, 0, 1)
        finally:
            execution.close()
        assert not engine.has_attached_stage()
        assert get_stage_pointer(stage)


@pytest.mark.parametrize(
    ("pattern", "expected"),
    [
        ("/World/Cube", ["/World/Cube"]),
        ("/World/*", ["/World/Cube", "/World/Robot"]),
        ("/World/**/link_[12]", ["/World/Robot/link_1", "/World/Robot/Branch/link_2"]),
        ("/World/Robot/link_2", ["/World/Robot/Branch/link_2"]),
        # A leading ** spans at least one prim, as USD excludes the pseudo-root.
        ("/**/World", []),
        ("/**/Cube", ["/World/Cube"]),
    ],
)
def test_model_label_patterns_without_usd(pattern: str, expected: list[str]) -> None:
    """Keep direct, wildcard, and recursive-leaf queries usable without pxr.

    Args:
        pattern: Entity query pattern.
        expected: Matching model paths.
    """
    from isaacsim.physics_engines.newton.impl.tensors.utils import find_matching_labels

    labels = ["/World/Cube", "/World/Robot", "/World/Robot/link_1", "/World/Robot/Branch/link_2"]
    assert find_matching_labels(labels, pattern) == expected


def test_direct_calls_cannot_mutate_owned_participant() -> None:
    """Direct manager calls and a second attach leave a participant's state and ownership intact."""
    from isaacsim.physics_engines.newton.impl.simulation_functions import NewtonSimulationFunctions

    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    second_execution = NewtonExecution(engine)
    direct = NewtonSimulationFunctions(engine)
    with ovstage.Stage("newton-participant-ownership") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        handle = get_stage_pointer(stage)
        try:
            execution.initialize(handle, 0, 1, 2)
            stage.advance_write_floor(2).wait()
            with pytest.raises(RuntimeError, match="already attached"):
                second_execution.initialize(handle, 0, 2, 3)
            second_execution.close()
            assert engine.participant_owned
            assert not direct.initialize(handle, "0")
            assert not direct.close()
            direct.simulate(0.1, 0)
            direct.simulate_asynchronously(0.1, 0)
            direct.fetch_results()
            direct.flush_changes()
            assert direct.check_results()
            assert engine.step_count == 0
            assert engine.get_body_position("/Body")[2] == pytest.approx(2.0)
            assert engine.has_attached_stage()
            assert execution.execute(10_000_000, 10_000_000, 2, 3)
            stage.advance_write_floor(3).wait()
            assert engine.step_count == 1
            assert engine.get_body_position("/Body")[2] < 2.0
        finally:
            execution.close()
        assert not engine.participant_owned
        assert direct.initialize(0, "")
        assert direct.close()


def test_native_contact_selection_includes_static_shape_ancestors() -> None:
    """Native-stage contact queries resolve sensors and exact or wildcard static filters."""
    from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView

    setup()
    import ovnewton
    import ovstage

    scene = _SCENE + """
    def Xform "Ground" {
        def Plane "CollisionPlane" (prepend apiSchemas = ["PhysicsCollisionAPI"]) {
            uniform token axis = "Z"
            double width = 10
            double length = 10
        }
    }
    """
    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-contacts") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage,
            scene,
            ordinal=1,
            descs=[ovnewton.population_desc(), ovstage.population.Desc(domains=ovstage.PopulationDomain.RENDERING)],
            time=0.0,
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            assert engine.usd_stage is None
            assert "/Ground/CollisionPlane" in engine.model.shape_label
            backend = NewtonSimView(engine)
            for filter_path in ("/Ground", "/Ground/CollisionPlane", "/Ground/*", "/Body"):
                view = backend.create_rigid_contact_view("/Body", [[filter_path]])
                assert view is not None
                assert view.sensor_count == 1
                assert view.filter_count == 1
                assert view.sensor_paths == ["/Body"]
                assert view.filter_indices.numpy().tolist() == [
                    [0 if filter_path == "/Body" else engine.model.body_count]
                ]
                assert view.filter_names == [["/Body" if filter_path == "/Body" else "world"]]
        finally:
            execution.close()


# Authored and type-grouped model order both pair S_left with F_z; natural name order pairs it with F_a.
_SHARED_PRIMS = (("Sphere", "S_left", 0), ("Cube", "S_right", 5), ("Sphere", "F_z", 10), ("Cube", "F_a", 15))


@pytest.mark.parametrize("environments", [("Env0", "Env1"), ("Env01", "Env1"), ("Env1", "Env01")])
def test_native_contact_filters_pair_with_sensors_in_the_same_environment(environments: tuple[str, str]) -> None:
    """Native-stage filters pair with sensors by hierarchy, not by Newton's per-type model order."""
    from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView

    setup()
    import ovnewton
    import ovstage

    def env(name: str, sensor_type: str, target_type: str, x: int) -> str:
        return f"""
        def Xform "{name}" {{
            double3 xformOp:translate = ({x}, 0, 1)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def {sensor_type} "Sensor" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {{}}
            def {target_type} "Target" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {{
                double3 xformOp:translate = (0, 0, 3)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
        }}"""

    def shape(kind: str, name: str, x: int) -> str:
        return f"""
            def {kind} "{name}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {{
                double3 xformOp:translate = ({x}, 20, 1)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}"""

    scene = SIMULATION_STAGE_HEADER + f"""    def PhysicsScene "Scene" {{}}
    def Xform "World" {{{env(environments[0], "Sphere", "Cube", 0)}{env(environments[1], "Cube", "Sphere", 10)}
        def Xform "Shared" {{{"".join(shape(kind, name, x) for kind, name, x in _SHARED_PRIMS)}
        }}
    }}
    """
    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-native-contact-pairing") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage,
            scene,
            ordinal=1,
            descs=[ovnewton.population_desc(), ovstage.population.Desc(domains=ovstage.PopulationDomain.RENDERING)],
            time=0.0,
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            assert engine.usd_stage is None
            view = NewtonSimView(engine).create_rigid_contact_view("/World/*/Sensor", [["/World/*/Target"]])
            assert view is not None
            pairs = dict(zip(view.sensor_paths, (names[0] for names in view.filter_names), strict=True))
            assert pairs == {f"/World/{name}/Sensor": f"/World/{name}/Target" for name in environments}
            # The native stage keeps authored order only within a prim type, so prims sharing a parent pair by name.
            view = NewtonSimView(engine).create_rigid_contact_view("/World/Shared/S_*", [["/World/Shared/F_*"]])
            pairs = dict(zip(view.sensor_paths, (names[0] for names in view.filter_names), strict=True))
            assert pairs == {"/World/Shared/S_left": "/World/Shared/F_a", "/World/Shared/S_right": "/World/Shared/F_z"}
        finally:
            execution.close()


def test_hierarchy_sort_key_orders_parents_first_and_numbers_naturally() -> None:
    """Environment numbers compare numerically, and a parent sorts before its children."""
    from isaacsim.physics_engines.newton.impl.tensors.utils import hierarchy_sort_key

    paths = ["/World/env_10/Body", "/World/env_2/Body", "/World/env_2", "/World/env_2/Arm"]
    assert sorted(paths, key=hierarchy_sort_key) == [
        "/World/env_2",
        "/World/env_2/Arm",
        "/World/env_2/Body",
        "/World/env_10/Body",
    ]


def test_model_label_recursive_leaf_suppresses_repeated_ancestor_names() -> None:
    """Model-label selection mirrors the USD named-leaf suppression contract."""
    from isaacsim.physics_engines.newton.impl.tensors.utils import find_matching_labels

    labels = [
        "/envs/env0/cartpole",
        "/envs/env0/cartpole/inner/cartpole",
        "/envs/env0/rack/cartpole",
        "/envs/env1/cartpole",
        "/envs/env1/rack/cartpole",
    ]
    assert find_matching_labels(labels, "/envs/*/cartpole") == [labels[0], *labels[2:]]
    # Ancestor prims need not themselves be Newton bodies for the USD rule to apply.
    assert find_matching_labels([labels[1]], "/envs/*/cartpole") == []


@pytest.mark.parametrize("rate", [60, 120, 144, 240, 480])
def test_nanosecond_cadence_keeps_solver_timestep_stable(monkeypatch: pytest.MonkeyPatch, rate: int) -> None:
    """Quantize clock jitter without hiding actual timestep changes.

    Args:
        monkeypatch: Fixture restoring solver instrumentation.
        rate: Physics cadence in hertz.
    """
    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-cadence") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            # Keep the real CPU solver active and record its graph-key timestep input.
            timesteps = []
            advance = engine._advance_physics

            def record_timestep(dt: float) -> None:
                timesteps.append(dt)
                advance(dt)

            monkeypatch.setattr(engine, "_advance_physics", record_timestep)
            monkeypatch.setattr(execution, "_publish", lambda _input, _output: True)
            # The host's grid: each exact multiple of the period rounded to the nearest nanosecond.
            times = [(2 * index * 1_000_000_000 + rate) // (2 * rate) for index in range(121)]
            for previous, current in pairwise(times):
                execution.execute(current, current - previous, 2, 3)
            assert len(set(timesteps)) == 1
            anchor = engine.step_count
            # Gradual changes may reuse the first neighboring interval, but cannot
            # move the comparison anchor and hide accumulated timestep drift.
            for elapsed in (times[1] + 1, times[1] + 2):
                execution.execute(times[-1] + elapsed, elapsed, 2, 3)
            assert timesteps[anchor] == timesteps[0]
            assert timesteps[anchor + 1] != timesteps[0]
            shorter = 1_000_000_000 // (rate * 2)
            execution.execute(times[-1] + shorter, shorter, 2, 3)
            assert timesteps[-1] != timesteps[0]
            # A nanosecond is a material change at a short interval and must not
            # be treated as cadence jitter merely because the absolute delta is one.
            execution.execute(times[-1] + 333, 333, 2, 3)
            execution.execute(times[-1] + 334, 334, 2, 3)
            assert timesteps[-1] != timesteps[-2]
        finally:
            execution.close()


def test_execution_claims_ownership_before_runtime_setup(monkeypatch: pytest.MonkeyPatch) -> None:
    """Runtime setup cannot let another participant attach before ownership is claimed."""
    import isaacsim.physics_engines.runtime as runtime

    engine = NewtonStage()
    first = NewtonExecution(engine)
    second = NewtonExecution(engine)

    def fail_setup() -> None:
        assert engine.participant_owned
        with pytest.raises(RuntimeError, match="already attached"):
            second.initialize(0, 0, 0, 1)
        second.close()
        assert engine.participant_owned
        raise RuntimeError("Injected setup failure")

    monkeypatch.setattr(runtime, "setup", fail_setup)
    try:
        with pytest.raises(RuntimeError, match="Injected setup failure"):
            first.initialize(0, 0, 0, 1)
    finally:
        first.close()
    assert not engine.participant_owned
    assert not engine.initialized


def test_execution_rejects_initialized_empty_direct_session() -> None:
    """A failed participant attach must preserve an initialized empty direct session."""
    from isaacsim.physics_engines.newton.impl.simulation_functions import NewtonSimulationFunctions

    engine = NewtonStage()
    direct = NewtonSimulationFunctions(engine)
    execution = NewtonExecution(engine)
    assert direct.initialize(0, "")
    try:
        with pytest.raises(RuntimeError, match="already attached"):
            execution.initialize(0, 0, 0, 1)
        execution.close()
        assert engine.initialized
        assert not engine.participant_owned
    finally:
        direct.close()


def test_participant_cannot_claim_during_direct_initialize(monkeypatch: pytest.MonkeyPatch) -> None:
    """A participant claim made while a direct initialization runs is refused without waiting for it."""
    from isaacsim.physics_engines.newton.impl.simulation_functions import NewtonSimulationFunctions

    engine = NewtonStage()
    direct = NewtonSimulationFunctions(engine)
    initializing = threading.Event()
    finish = threading.Event()
    initialize = engine.initialize

    def slow_initialize(*args: Any, **kwargs: Any) -> bool:
        initializing.set()
        assert finish.wait(30)
        return initialize(*args, **kwargs)

    monkeypatch.setattr(engine, "initialize", slow_initialize)
    results: list[bool] = []
    direct_thread = threading.Thread(target=lambda: results.append(direct.initialize(0, "")))
    direct_thread.start()
    try:
        assert initializing.wait(30)
        assert not engine.claim_participant()
    finally:
        finish.set()
        direct_thread.join(30)
    try:
        assert results == [True]
        assert not engine.participant_owned
        assert not engine.claim_participant()
    finally:
        direct.close()
    assert engine.claim_participant()
    engine.release_participant()


def test_unregistering_detaches_a_directly_attached_stage() -> None:
    """Unregistering releases the caller's stage, so its owner can destroy it after Newton is gone."""
    from isaacsim.physics_engines.newton.impl.register_simulation import NewtonSimulationRegistry

    setup()
    import ovnewton
    import ovstage

    registry = NewtonSimulationRegistry(NewtonConfig(device="cpu", use_cuda_graph=False), "newton-unregister")
    registry.register()
    with ovstage.Stage("newton-unregister") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        try:
            assert registry.sim_fns.initialize(get_stage_pointer(stage), "0")
            view = registry.stage.ovstage
            assert get_stage_pointer(view) == get_stage_pointer(stage)
        finally:
            registry.unregister()
        assert not registry.stage.has_attached_stage()
        with pytest.raises(RuntimeError, match="destroyed"):
            get_stage_pointer(view)


def test_direct_calls_do_not_report_a_participant_stage() -> None:
    """A refused direct initialize does not see the participant's stage as its own attachment."""
    from isaacsim.physics_engines.newton.impl.simulation_functions import NewtonSimulationFunctions

    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    direct = NewtonSimulationFunctions(engine)
    with ovstage.Stage("newton-participant-attachment") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 7, 1, 2)
            assert engine.has_attached_stage()
            assert not direct.initialize(get_stage_pointer(stage), "0")
            assert not direct.has_attached_stage()
            assert direct.get_attached_stage() == 0
        finally:
            execution.close()


def test_close_detaches_when_releasing_publication_queries_fails(monkeypatch: pytest.MonkeyPatch) -> None:
    """A failed query release still detaches the view and releases the claim before reporting the error."""
    from isaacsim.physics_engines.newton.impl import execution as execution_module

    setup()
    import ovnewton
    import ovstage

    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-participant-close-failure") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage, _SCENE, ordinal=1, descs=ovnewton.population_desc(), time=0.0
        )
        stage.advance_write_floor(1).wait()
        execution.initialize(get_stage_pointer(stage), 0, 1, 2)
        view = engine.ovstage

        def fail_close(self: object) -> None:
            raise RuntimeError("Injected query release failure")

        monkeypatch.setattr(execution_module._BodyPoses, "close", fail_close)
        with pytest.raises(RuntimeError, match="Injected query release failure"):
            execution.close()
        assert not engine.participant_owned
        assert not engine.has_attached_stage()
        with pytest.raises(RuntimeError, match="destroyed"):
            get_stage_pointer(view)
        execution.close()


def test_native_exact_nonbody_paths_take_precedence_over_recursive_leaf_matches() -> None:
    """Exact populated Xforms must not select unrelated bodies with the same leaf name."""
    from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView

    setup()
    import ovnewton
    import ovstage

    scene = SIMULATION_STAGE_HEADER + """    def PhysicsScene "Scene" {}
    def Xform "World" {
        def Xform "Robot" {
            def Sphere "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {
                double radius = 0.1
            }
        }
        def Xform "Empty" {
            double3 xformOp:translate = (0, 0, 1)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
        def Xform "Other" {
            def Sphere "Robot" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {
                double radius = 0.1
            }
            def Sphere "Empty" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]) {
                double radius = 0.1
            }
        }
    }
    """
    engine = NewtonStage(NewtonConfig(device="cpu", use_cuda_graph=False))
    execution = NewtonExecution(engine)
    with ovstage.Stage("newton-native-exact-paths") as stage:
        ovstage.population.open_usd_from_string_with_desc(
            stage,
            scene,
            ordinal=1,
            descs=[ovnewton.population_desc(), ovstage.population.Desc(domains=ovstage.PopulationDomain.RENDERING)],
            time=0.0,
        )
        stage.advance_write_floor(1).wait()
        try:
            execution.initialize(get_stage_pointer(stage), 0, 1, 2)
            backend = NewtonSimView(engine)
            for path in ("/World/Robot", "/World/Empty"):
                assert path not in engine.model.body_label
                predicate = ovstage.Predicate("usd-path", ovstage.FilterOp.IN, [path])
                with stage.query(ovstage.Filter([predicate])) as query:
                    query.wait()
                    assert stage.fetch_query_result(query).total_prim_count == 1
                assert backend.create_rigid_body_view(path).count == 0
                assert backend.create_rigid_contact_view(path) is None
            assert backend.create_rigid_body_view("/World/Other/Robot").count == 1
            assert backend.create_rigid_body_view("/World/*/Robot").body_paths == ["/World/Other/Robot"]
        finally:
            execution.close()


def test_uninitialized_tensor_views_keep_no_match_behavior() -> None:
    """Uninitialized rigid selections remain empty while articulations retain their diagnostic."""
    from isaacsim.physics_engines.newton.impl.tensors.backend import NewtonSimView

    backend = NewtonSimView(NewtonStage())
    assert backend.create_rigid_body_view("/Body").count == 0
    assert backend.create_rigid_contact_view("/Body") is None
    with pytest.raises(RuntimeError, match="model is not initialized"):
        backend.create_articulation_view("/Robot")


def test_registered_newton_runs_through_make_physics(monkeypatch: pytest.MonkeyPatch) -> None:
    """Drive the registered engine through the native host and release every execution afterward."""
    import gc
    import weakref
    from contextlib import closing

    import isaacsim.physics_engines.newton.impl.register_simulation as registration
    import isaacsim.simulation as runtime
    from isaacsim.common.interfaces import RationalRate
    from isaacsim.context.local import make_local_context
    from isaacsim.context.usd import Backend, make_usd_context
    from isaacsim.physics.manager import PhysicsConfig, make_physics
    from isaacsim.physics_engines.newton import register, unregister

    executions = []

    class RecordedExecution(NewtonExecution):
        def __init__(self, stage: NewtonStage) -> None:
            super().__init__(stage)
            executions.append(weakref.ref(self))

    monkeypatch.setattr(registration, "NewtonExecution", RecordedExecution)
    simulation_id = register(NewtonConfig(device="cpu", use_cuda_graph=False))
    usd_context = None
    try:
        created = make_usd_context(Backend.OVSTAGE)
        created.create_from_string(_SCENE)
        usd_context = created
        config = PhysicsConfig()
        config.engine = "newton"
        config.rate = RationalRate(60)
        # The first step JIT-compiles Newton's CPU kernels, which can exceed the default activation timeout.
        with (
            closing(make_local_context(usd_context.stage_id, Backend.OVSTAGE)) as reader,
            runtime.make_simulation(
                usd_context.stage_id, startup_timeout_ns=420_000_000_000, activation_timeout_ns=420_000_000_000
            ) as simulation,
        ):
            simulation.create()
            simulation.attach_participant("physics", make_physics(config), position=1)
            try:
                simulation.step(500_000_000)
            finally:
                simulation.stop()
            pose = reader.read("/Body", "omni:fabric:worldMatrix", time=simulation.current_time)
            published = pose.numpy().reshape(4, 4)
        assert published[3, 2] < 1.9
        assert len(executions) == 1
    finally:
        unregister(simulation_id)
        if usd_context is not None:
            usd_context.close()
    gc.collect()
    assert all(execution() is None for execution in executions)
