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

"""Test articulation behavior."""

from typing import Any

import hypothesis
import hypothesis.extra.numpy
import hypothesis.strategies
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims.physics import Articulation
from isaacsim.client.stage import Stage
from isaacsim.common.exceptions import StatusError
from isaacsim.context.local import LocalContext, make_local_context
from isaacsim.context.usd import Backend, make_usd_context
from isaacsim_test import SIMULATION_STAGE_HEADER

from ..fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

USD_PATH = isaacsim_test.resolve_resource_path("ant.usda")

# the referenced articulation ('ant.usda') is composed of 8 revolute joints (all of them DOFs) and 9 links
NUM_PRIMS = 5
NUM_DOFS = 8
NUM_LINKS = 9

"""
Utility functions.
"""


def _get_paths(context: Any) -> Any:
    for path in [f"/World/Prim{i}" for i in range(NUM_PRIMS)]:
        Stage(context).add_reference(USD_PATH, path)
    return "/World/Prim.*"


def _float_arrays(shape: Any, *, min_value: Any = -1e6, max_value: Any = 1e6) -> Any:
    return hypothesis.extra.numpy.arrays(
        dtype=np.float32,
        shape=shape,
        elements=isaacsim_test.finite_float_elements(min_value=min_value, max_value=max_value),
    )


"""
Test cases.
"""


def test_metadata(context: Any) -> None:
    """Test metadata.

    Args:
        context: Simulation context used by the test.
    """
    prims = Articulation(context, _get_paths(context))
    # articulation roots
    assert len(prims.root_paths) == NUM_PRIMS
    # DOFs
    assert prims.num_dofs == NUM_DOFS
    assert len(prims.dof_names) == NUM_DOFS
    assert len(prims.dof_types) == NUM_DOFS
    assert prims.dof_types == ["rotation"] * NUM_DOFS
    assert [len(paths) for paths in prims.dof_paths] == [NUM_DOFS] * NUM_PRIMS
    # joints
    assert prims.num_joints == NUM_DOFS
    assert len(prims.joint_names) == NUM_DOFS
    assert prims.joint_types == ["revolute"] * NUM_DOFS
    assert [len(paths) for paths in prims.joint_paths] == [NUM_DOFS] * NUM_PRIMS
    # links
    assert prims.num_links == NUM_LINKS
    assert len(prims.link_names) == NUM_LINKS
    assert [len(paths) for paths in prims.link_paths] == [NUM_LINKS] * NUM_PRIMS


def test_articulation_across_finalize() -> None:
    """Read the same articulation through the OpenUSD and OVStage phases of its context."""
    context = LocalContext()
    context.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "Robot" (
    prepend apiSchemas = ["PhysicsArticulationRootAPI"]
) {
    def PhysicsRevoluteJoint "a" {
        float physics:lowerLimit = -90
        float physics:upperLimit = 90
    }
    def PhysicsPrismaticJoint "b" {
        float physics:lowerLimit = -2
        float physics:upperLimit = 2
    }
}""")
    try:
        articulation = Articulation(context, "/Robot")
        lower, _ = articulation.get_dof_limits(dof_indices=articulation.get_dof_indices(["a", "b"]))
        np.testing.assert_allclose(lower.numpy(), [[-np.pi / 2, -2]], rtol=1e-6)
        context.finalize()
        assert dict(zip(articulation.dof_names, articulation.dof_types, strict=True)) == {
            "a": "rotation",
            "b": "translation",
        }
        revolute, prismatic = articulation.get_dof_indices(["a", "b"]).numpy().tolist()

        articulation.set_dof_limits(upper_limits=np.array([[4]], dtype=np.float32), dof_indices=[prismatic])
        _, upper = articulation.get_dof_limits(dof_indices=[revolute, prismatic])
        np.testing.assert_allclose(upper.numpy(), [[np.pi / 2, 4]], rtol=1e-6)
        articulation.set_dof_drive_model_properties(
            speed_effort_gradients=np.array([[5]], dtype=np.float32), dof_indices=[revolute]
        )
        for getter in (
            articulation.get_dof_limits,
            articulation.get_dof_friction_properties,
            articulation.get_dof_drive_model_properties,
        ):
            assert all(value.shape == (1, 0) for value in getter(dof_indices=[]))
        gradients, velocities, _ = articulation.get_dof_drive_model_properties(dof_indices=[revolute, prismatic])
        np.testing.assert_allclose(gradients.numpy(), [[5, 0]], rtol=1e-6)
        np.testing.assert_array_equal(velocities.numpy(), [[np.inf, 0]])
    finally:
        context.close()


def test_selected_limits_and_mixed_numeric_inputs() -> None:
    """Selected reads tolerate unrelated missing values and paired writes preserve fractional limits."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(
        SIMULATION_STAGE_HEADER + """def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    float3 sample = (4, 5, 6)
    def PhysicsPrismaticJoint "Available" {
        float physics:lowerLimit = -1
        float physics:upperLimit = 1
    }
    def PhysicsPrismaticJoint "Missing" {
    }
}"""
    )
    try:
        projected = context.read_columns("/Robot", "sample", [2, 0, -1, 1])
        np.testing.assert_equal(projected.numpy(), [[6, 4, 6, 5]])
        assert context.read_columns("/Robot", "sample", []).shape == (1, 0)
        assert context.read_columns([], "articulation:dof-limits", [1]).shape == (0, 1, 2)
        robot = Articulation(context, "/Robot")
        i = robot.dof_names.index("Available")
        low, high = robot.get_dof_limits(dof_indices=[i, i - 2])
        np.testing.assert_equal(low.numpy(), [[-1, -1]])
        np.testing.assert_equal(high.numpy(), [[1, 1]])
        raw = context.read_columns("/Robot", "articulation:dof-limits", [])
        assert raw.shape == (1, 0, 2)
        robot.set_dof_limits(np.array([[-2]], dtype=np.int32), np.array([[0.75]], dtype=np.float32), dof_indices=[i])
        low, high = robot.get_dof_limits(dof_indices=[i])
        np.testing.assert_equal(low.numpy(), [[-2]])
        np.testing.assert_equal(high.numpy(), [[0.75]])
    finally:
        context.close()


def test_read_columns_pairs_each_row_with_its_own_members() -> None:
    """Column selection keeps every row's members on repeated, reordered rows and repeated, negative columns."""
    context = make_usd_context(Backend.OPENUSD)
    robots = "\n".join(f"""def Xform "Robot{i}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {{
    float3 sample = ({10 * i}, {10 * i + 1}, {10 * i + 2})
    def PhysicsPrismaticJoint "A" {{
        float physics:lowerLimit = {-i - 1}
        float physics:upperLimit = {i + 1}
    }}
    def PhysicsPrismaticJoint "B" {{
        float physics:lowerLimit = {-i - 10}
        float physics:upperLimit = {i + 10}
    }}
}}""" for i in range(2))
    context.create_from_string(SIMULATION_STAGE_HEADER + f"{robots}")
    try:
        paths = ["/Robot1", "/Robot0", "/Robot1"]
        projected = context.read_columns(paths, "sample", [2, 0, -1])
        np.testing.assert_equal(projected.numpy(), [[12, 10, 12], [2, 0, 2], [12, 10, 12]])
        limits = context.read_columns(paths, "articulation:dof-limits", [1, -2, 1]).numpy()
        assert limits.shape == (3, 3, 2)
        np.testing.assert_equal(limits[:, :, 1], [[11, 2, 11], [10, 1, 10], [11, 2, 11]])
        robot = Articulation(context, ["/Robot0", "/Robot1"])
        low, _ = robot.get_dof_limits(indices=[1, 0], dof_indices=[1, 0])
        np.testing.assert_equal(low.numpy(), [[-11, -2], [-10, -1]])
        with pytest.raises(IndexError):
            robot.get_dof_limits(dof_indices=[2])
        # A wrapper selects at least one prim, so its metadata always has a row to read.
        with pytest.raises(RuntimeError):
            Articulation(context, [])
    finally:
        context.close()


def test_indices_by_name(context: Any) -> None:
    """Test indices by name.

    Args:
        context: Simulation context used by the test.
    """
    prims = Articulation(context, _get_paths(context))
    # all names, in order
    for names, indices in [
        (prims.dof_names, prims.get_dof_indices(prims.dof_names)),
        (prims.joint_names, prims.get_joint_indices(prims.joint_names)),
        (prims.link_names, prims.get_link_indices(prims.link_names)),
    ]:
        isaacsim_test.check_array(indices, shape=(len(names),), dtype=wp.int32)
        isaacsim_test.check_equal(indices.numpy(), np.arange(len(names), dtype=np.int32))
    # single name
    isaacsim_test.check_equal(prims.get_dof_indices(prims.dof_names[2]).numpy(), np.array([2], dtype=np.int32))
    isaacsim_test.check_equal(prims.get_link_indices([prims.link_names[3]]).numpy(), np.array([3], dtype=np.int32))
    # unknown names
    with pytest.raises(ValueError):
        prims.get_dof_indices("undefined")
    with pytest.raises(ValueError):
        prims.get_joint_indices("undefined")
    with pytest.raises(ValueError):
        prims.get_link_indices("undefined")


@hypothesis.given(
    lower=_float_arrays((NUM_PRIMS, NUM_DOFS)),
    upper=_float_arrays((NUM_PRIMS, NUM_DOFS)),
)
def test_dof_limits(context: Any, lower: Any, upper: Any) -> None:
    """Test dof limits.

    Args:
        context: Simulation context used by the test.
        lower: Lower values.
        upper: Upper values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output_lower, output_upper = prims.get_dof_limits()
    isaacsim_test.check_array(output_lower, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_array(output_upper, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_limits(lower, upper)
    output_lower, output_upper = prims.get_dof_limits()
    isaacsim_test.check_allclose(lower, output_lower)
    isaacsim_test.check_allclose(upper, output_upper)
    # undefined values
    with pytest.raises(ValueError, match="'lower_limits' and 'upper_limits'"):
        prims.set_dof_limits()
    # an empty selection reads empty arrays and writes nothing
    empty = np.array([], dtype=np.int32)
    output_lower, output_upper = prims.get_dof_limits(indices=empty)
    isaacsim_test.check_array([output_lower, output_upper], shape=(0, NUM_DOFS))
    prims.set_dof_limits(lower_limits=np.zeros((1, NUM_DOFS), dtype=np.float32), indices=empty)
    isaacsim_test.check_allclose(lower, prims.get_dof_limits()[0])


def test_world_poses(context: Any) -> None:
    """Test the root world poses over a USD stage, which are the poses of the wrapped prims.

    Args:
        context: Simulation context used by the test.
    """
    prims = Articulation(context, _get_paths(context))
    prims.reset_xform_op_properties()
    positions = np.arange(3 * NUM_PRIMS, dtype=np.float32).reshape(NUM_PRIMS, 3)
    prims.set_world_poses(positions=positions)
    output_positions, output_orientations = prims.get_world_poses()
    isaacsim_test.check_allclose(positions, output_positions, atol=1e-5)
    isaacsim_test.check_array(output_orientations, shape=(NUM_PRIMS, 4))
    # An empty selection keeps the float32 precision of the root poses.
    assert output_positions.numpy().dtype == np.float32
    for result, width in zip(prims.get_world_poses(indices=[]), (3, 4), strict=True):
        assert tuple(result.shape) == (0, width)
        assert result.numpy().dtype == np.float32
    with pytest.raises(StatusError, match="articulation:dof-positions"):
        prims.get_dof_positions()


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
@pytest.mark.parametrize("local", [False, True], ids=["usd", "local"])
def test_engine_fields_from_stage_attributes(backend: Backend, local: bool) -> None:
    """Read and edit root and link fields that a stage holds as ``float[]`` attributes, in the engine's shapes.

    The stage holds one flat array per prim. An ovstage stage reads it as ``(rows, elements, 1)``, an OpenUSD stage as
    ``(rows, elements)``, and only an ovstage stage takes attribute names with a hyphen.

    Args:
        backend: Stage implementation under test.
        local: Read through a local context over the stage instead of the stage itself.
    """
    stage = make_usd_context(backend)
    stage.create_from_string(SIMULATION_STAGE_HEADER + f"""def "R0" (prepend references = @{USD_PATH}@) {{}}
def "R1" (prepend references = @{USD_PATH}@) {{}}
""")
    paths = ["/R0", "/R1"]
    fields = {
        "articulation:root-velocities": (6,),
        "articulation:link-transforms": (NUM_LINKS, 7),
        "articulation:link-incoming-joint-force": (NUM_LINKS, 6),
        "articulation:coms": (NUM_LINKS, 7),
    }
    # distinct values for every prim, link and component
    expected = {
        name: np.arange(2 * np.prod(shape), dtype=np.float32).reshape(2, *shape)
        for name, shape in fields.items()
        if backend == Backend.OVSTAGE or "-" not in name
    }
    for name, values in expected.items():
        for path, row in zip(paths, values, strict=True):
            stage.create_prim_attribute(path, name, "float[]")
            stage.write(path, name, row.reshape(1, -1))
    context = make_local_context(stage.stage_id, backend) if local else stage
    try:
        prims = Articulation(context, paths)
        getters = {
            "articulation:root-velocities": prims.get_velocities,
            "articulation:link-transforms": prims.get_link_world_poses,
            "articulation:link-incoming-joint-force": prims.get_link_incoming_joint_forces,
            "articulation:coms": prims.get_link_coms,
        }
        for name, values in expected.items():
            first, second = getters[name](indices=[1, 0])
            np.testing.assert_array_equal(first.numpy(), values[[1, 0], ..., :3])
            np.testing.assert_array_equal(second.numpy(), values[[1, 0], ..., 3:])
        for result, width in zip(prims.get_link_coms(indices=[]), (3, 4), strict=True):
            assert tuple(result.shape) == (0, NUM_LINKS, width)

        # an edit of one part keeps the other, and the stage keeps one flat array per prim
        prims.set_link_coms(positions=np.array([[[-4, -5, -6]]], dtype=np.float32), indices=[0], link_indices=[2])
        expected["articulation:coms"][0, 2, :3] = [-4, -5, -6]
        if backend == Backend.OVSTAGE:
            positions, orientations = prims.get_link_world_poses(link_indices=[8, 0], rotation_format="wxyz")
            links = expected["articulation:link-transforms"][:, [8, 0]]
            np.testing.assert_array_equal(positions.numpy(), links[..., :3])
            np.testing.assert_array_equal(orientations.numpy(), links[..., [6, 3, 4, 5]])
            prims.set_velocities(angular_velocities=np.array([[-1, -2, -3]], dtype=np.float32), indices=[1])
            expected["articulation:root-velocities"][1, 3:] = [-1, -2, -3]
        layout = (2, -1, 1) if backend == Backend.OVSTAGE else (2, -1)
        for name in ("articulation:root-velocities", "articulation:coms"):
            if name in expected:
                first, second = getters[name]()
                np.testing.assert_array_equal(first.numpy(), expected[name][..., :3])
                np.testing.assert_array_equal(second.numpy(), expected[name][..., 3:])
                np.testing.assert_array_equal(stage.read(paths, name).numpy(), expected[name].reshape(layout))

        # a flat array holding whole records of another number of links than the articulation has
        for num_links in (NUM_LINKS - 1, NUM_LINKS + 1):
            record = np.zeros((1, num_links * 7), dtype=np.float32)
            message = f"hold {num_links} columns per row, not {NUM_LINKS}"
            for name in expected.keys() - {"articulation:root-velocities"}:
                stage.write("/R1", name, record[:, : num_links * fields[name][1]])
                for link_indices in (None, [num_links - 1]):
                    with pytest.raises(StatusError, match=message):
                        getters[name](indices=[1], link_indices=link_indices)
            with pytest.raises(StatusError, match=message):
                prims.set_link_coms(positions=np.zeros((1, 1, 3), dtype=np.float32), indices=[1], link_indices=[0])
            np.testing.assert_array_equal(stage.read("/R1", "articulation:coms").numpy().reshape(1, -1), record)
        # an empty selection reads empty values whatever the first prim holds
        stage.write("/R0", "articulation:coms", record)
        for result in prims.get_link_coms(indices=[]):
            assert result.shape[0] == 0
    finally:
        if local:
            context.close()
        stage.close()


def test_non_homogeneous_articulations(context: Any) -> None:
    """Test that articulations with different DOF, joint or link counts are rejected over a USD stage.

    Args:
        context: Simulation context used by the test.
    """
    _get_paths(context)
    # an articulation root without joints or links
    context.define_prim("/World/Empty", "Xform")
    Prim(context, "/World/Empty").apply_api("PhysicsArticulationRootAPI")
    assert Articulation(context, "/World/Empty").num_dofs == 0
    with pytest.raises(StatusError, match="Non-homogeneous articulation counts"):
        Articulation(context, ["/World/Prim0", "/World/Empty"])


@hypothesis.given(
    static_frictions=_float_arrays((NUM_PRIMS, NUM_DOFS)),
    dynamic_frictions=_float_arrays((NUM_PRIMS, NUM_DOFS)),
    viscous_frictions=_float_arrays((NUM_PRIMS, NUM_DOFS)),
)
def test_dof_friction_properties(
    context: Any, static_frictions: Any, dynamic_frictions: Any, viscous_frictions: Any
) -> None:
    """Test dof friction properties.

    Args:
        context: Simulation context used by the test.
        static_frictions: Static frictions values.
        dynamic_frictions: Dynamic frictions values.
        viscous_frictions: Viscous frictions values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_friction_properties()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_friction_properties(static_frictions, dynamic_frictions, viscous_frictions)
    output = prims.get_dof_friction_properties()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose([static_frictions, dynamic_frictions, viscous_frictions], output)
    # undefined values
    with pytest.raises(ValueError):
        prims.set_dof_friction_properties()


@hypothesis.given(
    speed_effort_gradients=_float_arrays((NUM_PRIMS, NUM_DOFS)),
    maximum_actuator_velocities=_float_arrays((NUM_PRIMS, NUM_DOFS)),
    velocity_dependent_resistances=_float_arrays((NUM_PRIMS, NUM_DOFS)),
)
def test_dof_drive_model_properties(
    context: Any, speed_effort_gradients: Any, maximum_actuator_velocities: Any, velocity_dependent_resistances: Any
) -> None:
    """Test dof drive model properties.

    Args:
        context: Simulation context used by the test.
        speed_effort_gradients: Speed effort gradients values.
        maximum_actuator_velocities: Maximum actuator velocities values.
        velocity_dependent_resistances: Velocity dependent resistances values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_drive_model_properties()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_drive_model_properties(
        speed_effort_gradients, maximum_actuator_velocities, velocity_dependent_resistances
    )
    output = prims.get_dof_drive_model_properties()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose(
        [speed_effort_gradients, maximum_actuator_velocities, velocity_dependent_resistances], output
    )
    # undefined values
    with pytest.raises(ValueError):
        prims.set_dof_drive_model_properties()


def test_dof_drive_model_properties_without_envelope(context: Any) -> None:
    """Test dof drive model properties without envelope.

    Args:
        context: Simulation context used by the test.
    """
    prims = Articulation(context, _get_paths(context))
    # DOFs without the performance envelope applied report zero without mutating the stage
    output = prims.get_dof_drive_model_properties()
    isaacsim_test.check_allclose([np.zeros((NUM_PRIMS, NUM_DOFS), dtype=np.float32)] * 3, output)


def test_dof_drive_model_properties_partial_envelope(context: Any) -> None:
    """Test dof drive model properties when only some articulations have the envelope applied.

    Args:
        context: Simulation context used by the test.
    """
    prims = Articulation(context, _get_paths(context))
    # setting the properties applies the envelope to the selected articulations only
    selected = np.array([1, 3])
    values = np.full((len(selected), NUM_DOFS), 2.0, dtype=np.float32)
    prims.set_dof_drive_model_properties(values, values, values, indices=selected)
    expected = np.zeros((NUM_PRIMS, NUM_DOFS), dtype=np.float32)
    expected[selected] = 2.0
    isaacsim_test.check_allclose([expected] * 3, prims.get_dof_drive_model_properties())


def test_partial_drive_model_write_preserves_unselected_schemas(context: Any) -> None:
    """Only joints selected by a property write acquire the performance envelope.

    Args:
        context: Simulation context used by the test.
    """
    articulation = Articulation(context, _get_paths(context))
    articulation.set_dof_drive_model_properties(
        maximum_actuator_velocities=np.array([[4.0, 2.0]], dtype=np.float32), indices=[1], dof_indices=[3, 0]
    )
    _, velocities, _ = articulation.get_dof_drive_model_properties(indices=[1], dof_indices=[0, 3])
    np.testing.assert_allclose(velocities.numpy(), [[2.0, 4.0]])
    untouched = Prim(context, [articulation.dof_paths[1][2], articulation.dof_paths[0][3]])
    assert not untouched.has_api("PhysxDrivePerformanceEnvelopeAPI", instance_name="angular").numpy().any()


@hypothesis.given(armatures=_float_arrays((NUM_PRIMS, NUM_DOFS)))
def test_dof_armatures(context: Any, armatures: Any) -> None:
    """Test dof armatures.

    Args:
        context: Simulation context used by the test.
        armatures: Armatures values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_armatures()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_armatures(armatures)
    output = prims.get_dof_armatures()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose(armatures, output)


@hypothesis.given(
    types=hypothesis.strategies.lists(
        hypothesis.strategies.lists(
            hypothesis.strategies.sampled_from(["force", "acceleration"]),
            min_size=NUM_DOFS,
            max_size=NUM_DOFS,
        ),
        min_size=NUM_PRIMS,
        max_size=NUM_PRIMS,
    ),
)
def test_dof_drive_types(context: Any, types: Any) -> None:
    """Test dof drive types.

    Args:
        context: Simulation context used by the test.
        types: Value type identifiers.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_drive_types()
    assert [len(row) for row in output] == [NUM_DOFS] * NUM_PRIMS
    # round-trip values
    prims.set_dof_drive_types(types)
    output = prims.get_dof_drive_types()
    isaacsim_test.check_equal(types, output)
    # broadcast a single type to all the prims/DOFs
    prims.set_dof_drive_types("acceleration")
    output = prims.get_dof_drive_types()
    isaacsim_test.check_equal([["acceleration"] * NUM_DOFS] * NUM_PRIMS, output)
    # broadcast a single row to all the prims
    prims.set_dof_drive_types([types[0]])
    output = prims.get_dof_drive_types()
    isaacsim_test.check_equal([types[0]] * NUM_PRIMS, output)
    # broadcast a single type per prim to all the DOFs
    prims.set_dof_drive_types([[row[0]] for row in types])
    output = prims.get_dof_drive_types()
    isaacsim_test.check_equal([[row[0]] * NUM_DOFS for row in types], output)
    # non-broadcastable values
    with pytest.raises(ValueError):
        prims.set_dof_drive_types(types[:2])
    with pytest.raises(ValueError):
        prims.set_dof_drive_types([row[:2] for row in types])


@hypothesis.given(max_velocities=_float_arrays((NUM_PRIMS, NUM_DOFS)))
def test_dof_max_velocities(context: Any, max_velocities: Any) -> None:
    """Test dof max velocities.

    Args:
        context: Simulation context used by the test.
        max_velocities: Max velocities values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_max_velocities()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_max_velocities(max_velocities)
    output = prims.get_dof_max_velocities()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose(max_velocities, output)


@hypothesis.given(max_efforts=_float_arrays((NUM_PRIMS, NUM_DOFS)))
def test_dof_max_efforts(context: Any, max_efforts: Any) -> None:
    """Test dof max efforts.

    Args:
        context: Simulation context used by the test.
        max_efforts: Maximum efforts value.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_max_efforts()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_max_efforts(max_efforts)
    output = prims.get_dof_max_efforts()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose(max_efforts, output)


@hypothesis.given(
    stiffnesses=_float_arrays((NUM_PRIMS, NUM_DOFS)),
    dampings=_float_arrays((NUM_PRIMS, NUM_DOFS)),
)
def test_dof_gains(context: Any, stiffnesses: Any, dampings: Any) -> None:
    """Test dof gains.

    Args:
        context: Simulation context used by the test.
        stiffnesses: Stiffnesses values.
        dampings: Dampings values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output_stiffnesses, output_dampings = prims.get_dof_gains()
    isaacsim_test.check_array(output_stiffnesses, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_array(output_dampings, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_gains(stiffnesses, dampings)
    output_stiffnesses, output_dampings = prims.get_dof_gains()
    isaacsim_test.check_allclose(stiffnesses, output_stiffnesses)
    isaacsim_test.check_allclose(dampings, output_dampings)
    # undefined values
    with pytest.raises(ValueError):
        prims.set_dof_gains()


@hypothesis.given(
    stiffnesses=_float_arrays((NUM_PRIMS, NUM_DOFS), min_value=1.0, max_value=1e6),
    dampings=_float_arrays((NUM_PRIMS, NUM_DOFS), min_value=1.0, max_value=1e6),
)
def test_switch_dof_control_mode(context: Any, stiffnesses: Any, dampings: Any) -> None:
    """Test switch dof control mode.

    Args:
        context: Simulation context used by the test.
        stiffnesses: Stiffnesses values.
        dampings: Dampings values.
    """
    prims = Articulation(context, _get_paths(context))
    zeros = np.zeros((NUM_PRIMS, NUM_DOFS), dtype=np.float32)
    # author the gains that the 'position' control mode is expected to restore
    prims.set_dof_gains(stiffnesses, dampings)
    # velocity control: null stiffnesses, default dampings
    prims.switch_dof_control_mode("velocity")
    output_stiffnesses, output_dampings = prims.get_dof_gains()
    isaacsim_test.check_allclose(zeros, output_stiffnesses)
    isaacsim_test.check_allclose(dampings, output_dampings)
    # effort control: null gains
    prims.switch_dof_control_mode("effort")
    output_stiffnesses, output_dampings = prims.get_dof_gains()
    isaacsim_test.check_allclose(zeros, output_stiffnesses)
    isaacsim_test.check_allclose(zeros, output_dampings)
    # position control: default gains
    prims.switch_dof_control_mode("position")
    output_stiffnesses, output_dampings = prims.get_dof_gains()
    isaacsim_test.check_allclose(stiffnesses, output_stiffnesses)
    isaacsim_test.check_allclose(dampings, output_dampings)
    # invalid control mode
    with pytest.raises(ValueError):
        prims.switch_dof_control_mode("undefined")


@hypothesis.given(positions=_float_arrays((NUM_PRIMS, NUM_DOFS)))
def test_dof_position_targets(context: Any, positions: Any) -> None:
    """Test dof position targets.

    Args:
        context: Simulation context used by the test.
        positions: Positions values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_position_targets()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_position_targets(positions)
    output = prims.get_dof_position_targets()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose(positions, output)


@hypothesis.given(velocities=_float_arrays((NUM_PRIMS, NUM_DOFS)))
def test_dof_velocity_targets(context: Any, velocities: Any) -> None:
    """Test dof velocity targets.

    Args:
        context: Simulation context used by the test.
        velocities: Velocities values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_dof_velocity_targets()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    # round-trip values
    prims.set_dof_velocity_targets(velocities)
    output = prims.get_dof_velocity_targets()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_DOFS), dtype=wp.float32)
    isaacsim_test.check_allclose(velocities, output)


@hypothesis.given(masses=_float_arrays((NUM_PRIMS, NUM_LINKS)))
def test_link_masses(context: Any, masses: Any) -> None:
    """Test link masses.

    Args:
        context: Simulation context used by the test.
        masses: Masses values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_link_masses()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_LINKS), dtype=wp.float32)
    # round-trip values
    prims.set_link_masses(masses)
    output = prims.get_link_masses()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_LINKS), dtype=wp.float32)
    isaacsim_test.check_allclose(masses, output)
    # inverse masses
    output = prims.get_link_masses(inverse=True)
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_LINKS), dtype=wp.float32)
    isaacsim_test.check_allclose(1.0 / (masses + 1e-8), output)


@hypothesis.given(values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(NUM_PRIMS, NUM_LINKS)))
def test_link_enabled_gravities(context: Any, values: Any) -> None:
    """Test link enabled gravities.

    Args:
        context: Simulation context used by the test.
        values: Values exercised by the test.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_link_enabled_gravities()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_LINKS), dtype=wp.bool)
    # round-trip values
    prims.set_link_enabled_gravities(values)
    output = prims.get_link_enabled_gravities()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, NUM_LINKS), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


@hypothesis.given(
    position_counts=hypothesis.extra.numpy.arrays(
        dtype=np.int32, shape=(NUM_PRIMS, 1), elements=hypothesis.strategies.integers(min_value=0, max_value=255)
    ),
    velocity_counts=hypothesis.extra.numpy.arrays(
        dtype=np.int32, shape=(NUM_PRIMS, 1), elements=hypothesis.strategies.integers(min_value=0, max_value=255)
    ),
)
def test_solver_iteration_counts(context: Any, position_counts: Any, velocity_counts: Any) -> None:
    """Test solver iteration counts.

    Args:
        context: Simulation context used by the test.
        position_counts: Position counts values.
        velocity_counts: Velocity counts values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output_position_counts, output_velocity_counts = prims.get_solver_iteration_counts()
    isaacsim_test.check_array(output_position_counts, shape=(NUM_PRIMS, 1), dtype=wp.int32)
    isaacsim_test.check_array(output_velocity_counts, shape=(NUM_PRIMS, 1), dtype=wp.int32)
    # round-trip values
    prims.set_solver_iteration_counts(position_counts, velocity_counts)
    output_position_counts, output_velocity_counts = prims.get_solver_iteration_counts()
    isaacsim_test.check_equal(position_counts, output_position_counts)
    isaacsim_test.check_equal(velocity_counts, output_velocity_counts)
    # undefined values
    with pytest.raises(ValueError):
        prims.set_solver_iteration_counts()


@hypothesis.given(thresholds=_float_arrays((NUM_PRIMS, 1)))
def test_stabilization_thresholds(context: Any, thresholds: Any) -> None:
    """Test stabilization thresholds.

    Args:
        context: Simulation context used by the test.
        thresholds: Thresholds values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_stabilization_thresholds()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, 1), dtype=wp.float32)
    # round-trip values
    prims.set_stabilization_thresholds(thresholds)
    output = prims.get_stabilization_thresholds()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(thresholds, output)


@hypothesis.given(values=hypothesis.extra.numpy.arrays(dtype=np.bool_, shape=(NUM_PRIMS, 1)))
def test_enabled_self_collisions(context: Any, values: Any) -> None:
    """Test enabled self collisions.

    Args:
        context: Simulation context used by the test.
        values: Values exercised by the test.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_enabled_self_collisions()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, 1), dtype=wp.bool)
    # round-trip values
    prims.set_enabled_self_collisions(values)
    output = prims.get_enabled_self_collisions()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, 1), dtype=wp.bool)
    isaacsim_test.check_equal(values, output)


@hypothesis.given(thresholds=_float_arrays((NUM_PRIMS, 1)))
def test_sleep_thresholds(context: Any, thresholds: Any) -> None:
    """Test sleep thresholds.

    Args:
        context: Simulation context used by the test.
        thresholds: Thresholds values.
    """
    prims = Articulation(context, _get_paths(context))
    # get values
    output = prims.get_sleep_thresholds()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, 1), dtype=wp.float32)
    # round-trip values
    prims.set_sleep_thresholds(thresholds)
    output = prims.get_sleep_thresholds()
    isaacsim_test.check_array(output, shape=(NUM_PRIMS, 1), dtype=wp.float32)
    isaacsim_test.check_allclose(thresholds, output)


@hypothesis.given(armatures=_float_arrays((2, 3)))
def test_indexed_dofs(context: Any, armatures: Any) -> None:
    """Test indexed dofs.

    Args:
        context: Simulation context used by the test.
        armatures: Armatures values.
    """
    prims = Articulation(context, _get_paths(context))
    indices = [0, 2]
    dof_indices = [1, 3, 5]
    prims.set_dof_armatures(np.zeros((NUM_PRIMS, NUM_DOFS), dtype=np.float32))
    # get/set the selected (prim, DOF) pairs only
    prims.set_dof_armatures(armatures, indices=indices, dof_indices=dof_indices)
    output = prims.get_dof_armatures(indices=indices, dof_indices=dof_indices)
    isaacsim_test.check_array(output, shape=(2, 3), dtype=wp.float32)
    isaacsim_test.check_allclose(armatures, output)
    # the non-selected pairs are left untouched
    expected = np.zeros((NUM_PRIMS, NUM_DOFS), dtype=np.float32)
    expected[np.ix_(indices, dof_indices)] = armatures
    isaacsim_test.check_allclose(expected, prims.get_dof_armatures())
    # negative indices count from the end
    output = prims.get_dof_armatures(indices=[-NUM_PRIMS], dof_indices=[-NUM_DOFS])
    isaacsim_test.check_allclose(expected[:1, :1], output)
    # out-of-range indices
    with pytest.raises(IndexError):
        prims.get_dof_armatures(dof_indices=[NUM_DOFS])
    with pytest.raises(IndexError):
        prims.get_link_masses(link_indices=[NUM_LINKS])


@hypothesis.given(masses=_float_arrays((NUM_PRIMS, 1)))
def test_value_broadcasting(context: Any, masses: Any) -> None:
    """Test value broadcasting.

    Args:
        context: Simulation context used by the test.
        masses: Masses values.
    """
    prims = Articulation(context, _get_paths(context))
    # broadcast a single value to all the prims/links
    prims.set_link_masses(masses[:1, :1])
    isaacsim_test.check_allclose(np.broadcast_to(masses[:1, :1], (NUM_PRIMS, NUM_LINKS)), prims.get_link_masses())
    # broadcast a single value per prim to all the links
    prims.set_link_masses(masses)
    isaacsim_test.check_allclose(np.broadcast_to(masses, (NUM_PRIMS, NUM_LINKS)), prims.get_link_masses())


def test_are_of_type(context: Any) -> None:
    """Test are of type.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Robots", "Xform")
    Stage(context).add_reference(USD_PATH, "/World/Robots/Prim0")
    context.define_prim("/World/Other", "Cube")
    context.define_prim("/World/Scope", "Scope")
    # the articulation root (/World/Robots/Prim0/torso) is only searched for on the prim itself and on its
    # direct children, so /World/Robots (two levels above the root) does not match; prims that are not
    # transformable never match
    paths = ["/World/Robots/Prim0/torso", "/World/Robots/Prim0", "/World/Robots", "/World/Other", "/World/Scope"]
    output = Articulation.are_of_type(context, paths)
    isaacsim_test.check_array(output, shape=(5, 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([[1], [1], [0], [0], [0]], dtype=np.bool_), output)
    # every flagged path is accepted by the constructor and resolves to the same articulation root
    assert (
        Articulation(context, "/World/Robots/Prim0/torso").root_paths
        == Articulation(context, "/World/Robots/Prim0").root_paths
    )
    # the constructor's search is unbounded, so it still accepts ancestors that are_of_type does not flag
    assert Articulation(context, "/World/Robots").root_paths == Articulation(context, "/World/Robots/Prim0").root_paths
    # non-existing prims
    with pytest.raises(RuntimeError):
        Articulation.are_of_type(context, "/World/NonExistent")


def test_apply(context: Any) -> None:
    """Test that 'apply' wraps the articulations like the constructor.

    Args:
        context: Simulation context used by the test.
    """
    paths = _get_paths(context)
    prims = Articulation.apply(context, paths)
    expected = Articulation(context, paths)
    assert isinstance(prims, Articulation)
    assert prims.paths == expected.paths
    assert prims.root_paths == expected.root_paths
    # prims are defined through isaacsim.client.prims, not through the physics wrappers
    with pytest.raises(TypeError, match="Articulation cannot define prims"):
        Articulation.define(context, "/World/New")
    with pytest.raises(RuntimeError):
        Articulation.apply(context, "/World/NonExistent")
