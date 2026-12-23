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

"""Test prim behavior."""

from typing import Any

import isaacsim.client.prims as prims_module
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim
from isaacsim.client.prims import composites as prims_composites
from isaacsim.client.prims import lights as prims_lights
from isaacsim.client.prims import meshes as prims_meshes
from isaacsim.client.prims import physics_scenes as prims_physics_scenes
from isaacsim.client.prims import shapes as prims_shapes
from isaacsim.client.stage import Stage
from isaacsim.common.exceptions import StatusCode, StatusError
from isaacsim.context.usd import Backend, UsdContext, make_usd_context

from .fixtures import context  # noqa: F401 - imported so pytest can discover the fixture

"""
Test cases.
"""


def test_get_stage(context: UsdContext) -> None:
    """Test get stage.

    Args:
        context: Simulation context used by the test.
    """
    stage = Prim(context, [], resolve_paths=False).get_stage()
    assert isinstance(stage, Stage)
    assert stage.get_context() is context


def test_context(context: UsdContext) -> None:
    """Test that a simulation data context is required.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Xform")
    assert Prim(context, "/World/A").paths == ["/World/A"]
    assert Prim(context, "/World/A").get_context() is context
    assert Stage(context).get_context() is context
    with pytest.raises(TypeError):
        Prim(None, "/World/A")
    with pytest.raises(TypeError):
        Prim.resolve_paths(None, "/World/A")
    with pytest.raises(TypeError):
        Stage(None)
    with pytest.raises(TypeError):
        Prim(object(), "/World/A")
    with pytest.raises(TypeError):
        Stage(object())
    with pytest.raises(TypeError):
        Prim("/World/A")


@pytest.mark.parametrize(
    "wrapper_class",
    [
        prims_module.Camera,
        prims_shapes.Cube,
        prims_lights.DomeLight,
        prims_composites.GroundPlane,
        prims_meshes.Mesh,
        prims_physics_scenes.NewtonMjcScene,
        prims_physics_scenes.PhysicsScene,
        prims_physics_scenes.PhysxScene,
        prims_module.Xform,
    ],
)
def test_context_none(context: UsdContext, wrapper_class: Any) -> None:
    """Test that the wrapper constructors and static methods reject a None context.

    Args:
        context: Simulation context used by the test.
        wrapper_class: Wrapper class whose context arguments are exercised.
    """
    with pytest.raises(TypeError):
        wrapper_class(None, "/World/A")
    with pytest.raises(TypeError):
        wrapper_class.define(None, "/World/A")
    with pytest.raises(TypeError):
        wrapper_class.are_of_type(None, "/World/A")


def test_paths(context: UsdContext) -> None:
    """Test paths.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A", "Xform")
    context.define_prim("/World/B", "Xform")
    # single prim
    assert Prim(context, "/World/A").paths == ["/World/A"]
    # multiple prims
    assert Prim(context, ["/World/A", "/World/B"]).paths == ["/World/A", "/World/B"]
    # unresolved paths (non-existing prims are kept as-is)
    assert Prim(context, "/World/C", resolve_paths=False).paths == ["/World/C"]
    # property is read-only
    with pytest.raises(AttributeError):
        Prim(context, "/World/A").paths = ["/World/B"]


def test_resolve_paths(context: UsdContext) -> None:
    """Test resolve paths.

    Args:
        context: Simulation context used by the test.
    """
    for i in range(3):
        context.define_prim(f"/World/A_{i}", "Xform")
        context.define_prim(f"/World/A_{i}/B", "Cube")
    # valid cases
    # - single path
    existing_paths, nonexistent_paths = Prim.resolve_paths(context, "/World/A_0")
    assert len(existing_paths) == 1 and len(nonexistent_paths) == 0
    # - single path (non-existing)
    existing_paths, nonexistent_paths = Prim.resolve_paths(context, "/World/C")
    assert len(existing_paths) == 0 and len(nonexistent_paths) == 1
    # - regex
    existing_paths, nonexistent_paths = Prim.resolve_paths(context, "/World/A_.*/B")
    assert len(existing_paths) == 3 and len(nonexistent_paths) == 0
    # exceptions
    # - mixed paths
    with pytest.raises(RuntimeError):
        Prim.resolve_paths(context, ["/World/A_.*", "/World/C"])
    # - no existing or non-existing paths exist
    with pytest.raises(RuntimeError):
        Prim.resolve_paths(context, "/World/A_.*/C")
    # - incomplete existing paths
    with pytest.raises(RuntimeError):
        Prim.resolve_paths(context, ["/World/A_.*/B", "/World/A_.*/C"])
    # - incomplete non-existing paths
    with pytest.raises(RuntimeError):
        Prim.resolve_paths(context, ["/World/C", "/World/A_.*/C"])


def test_get_name(context: UsdContext) -> None:
    """Test get name.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A/B", "Xform")
    # single prim
    assert Prim(context, "/World/A/B").get_name() == ["B"]
    assert Prim(context, "/World/A").get_name() == ["A"]
    # multiple prims
    assert Prim(context, ["/World/A/B", "/World/A"]).get_name() == ["B", "A"]


def test_get_type_name(context: UsdContext) -> None:
    """Test get type name.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Cube", "Cube")
    context.define_prim("/World/Xform", "Xform")
    # single prim
    assert Prim(context, "/World/Cube").get_type_name() == ["Cube"]
    assert Prim(context, "/World/Xform").get_type_name() == ["Xform"]
    # multiple prims
    assert Prim(context, ["/World/Cube", "/World/Xform"]).get_type_name() == ["Cube", "Xform"]


def test_get_parent(context: UsdContext) -> None:
    """Test get parent.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A/B/C", "Xform")
    # single prim
    assert Prim(context, "/World/A/B/C").get_parent() == ["/World/A/B"]
    assert Prim(context, "/World/A").get_parent() == ["/World"]
    # multiple prims
    assert Prim(context, ["/World/A/B/C", "/World/A", "/"]).get_parent() == ["/World/A/B", "/World", ""]


def test_get_children(context: UsdContext) -> None:
    """Test get children.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/A/X", "Xform")
    context.define_prim("/World/A/Y", "Xform")
    context.define_prim("/World/B", "Xform")
    # single prim with children
    assert Prim(context, "/World/A").get_children() == [["/World/A/X", "/World/A/Y"]]
    # leaf prim has no children
    assert Prim(context, "/World/B").get_children() == [[]]
    # multiple prims
    assert Prim(context, ["/World", "/World/B"]).get_children() == [["/World/A", "/World/B"], []]


@pytest.mark.parametrize("context", [{"usd_path": isaacsim_test.resolve_resource_path("variant.usda")}], indirect=True)
def test_variants(context: UsdContext) -> None:
    # get variant sets
    # - single prim
    """Test variants.

    Args:
        context: Simulation context used by the test.
    """
    result = Prim(context, "/World/Sphere").get_variant_sets()
    assert len(result) == 1
    assert set(result[0].keys()) == {"color", "radius"}
    assert result[0]["color"] == ["blue", "red"]
    assert result[0]["radius"] == ["large", "small"]
    # - multiple prims
    result = Prim(context, ["/World/Sphere", "/World/Sphere"]).get_variant_sets()
    assert len(result) == 2
    for entry in result:
        assert set(entry.keys()) == {"color", "radius"}
        assert entry["color"] == ["blue", "red"]
        assert entry["radius"] == ["large", "small"]

    # get variant selection
    # - single prim
    result = Prim(context, "/World/Sphere").get_variant_selection()
    assert len(result) == 1
    assert set(result[0].keys()) == {"color", "radius"}
    assert result[0]["color"] == "red"
    assert result[0]["radius"] == "small"
    # - multiple prims
    result = Prim(context, ["/World/Sphere", "/World/Sphere"]).get_variant_selection()
    assert len(result) == 2
    for entry in result:
        assert set(entry.keys()) == {"color", "radius"}
        assert entry["color"] == "red"
        assert entry["radius"] == "small"

    # set variant selection
    prim = Prim(context, "/World/Sphere")
    prim.set_variant_selection({"color": "blue", "radius": "large"})
    result = prim.get_variant_selection()
    assert result[0]["color"] == "blue"
    assert result[0]["radius"] == "large"

    # set variant selection: invalid variant set/selection
    prim = Prim(context, "/World/Sphere")
    with pytest.raises(StatusError) as error:
        prim.set_variant_selection({"NonExistent": "red"})
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as error:
        prim.set_variant_selection({"radius": "Invalid"})
    assert error.value.code == StatusCode.INVALID_ARGUMENT


def test_get_applied_schemas(context: UsdContext) -> None:
    """Test get applied schemas.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Cube", "Cube")
    context.define_prim("/World/Sphere", "Sphere")

    # no applied schemas
    assert Prim(context, "/World/Cube").get_applied_schemas() == [[]]

    # apply schemas and get them
    prim = Prim(context, "/World/Cube")
    prim.apply_api("PhysicsRigidBodyAPI")
    prim.apply_api("PhysicsDriveAPI", instance_name="linear")
    prim.apply_api("PhysicsDriveAPI", instance_name="angular")
    result = prim.get_applied_schemas()
    assert len(result) == 1 and len(result[0]) == 3
    assert "PhysicsRigidBodyAPI" in result[0]
    assert "PhysicsDriveAPI:linear" in result[0]
    assert "PhysicsDriveAPI:angular" in result[0]

    # multiple prims
    prims = Prim(context, ["/World/Cube", "/World/Sphere"])
    result = prims.get_applied_schemas()
    assert len(result) == 2
    assert len(result[0]) == 3 and len(result[1]) == 0


def test_is_a(context: UsdContext) -> None:
    """Test is a.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Cube", "Cube")
    context.define_prim("/World/Sphere", "Sphere")

    prim = Prim(context, "/World/Cube")
    prims = Prim(context, ["/World/Cube", "/World/Sphere"])

    # flags are reported per prim, one row each
    output = prim.is_a("Cube")
    isaacsim_test.check_array(output, shape=(1, 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([[1]], dtype=np.bool_), output)

    output = prims.is_a("Cube")
    isaacsim_test.check_array(output, shape=(2, 1), dtype=wp.bool)
    isaacsim_test.check_equal(np.array([[1], [0]], dtype=np.bool_), output)

    # the abstract base schema matches both
    isaacsim_test.check_equal(np.array([[1], [1]], dtype=np.bool_), prims.is_a("Gprim"))

    # subset of prims
    isaacsim_test.check_array(prims.is_a("Cube", indices=[1]), shape=(1, 1), dtype=wp.bool)

    # unknown schema type
    with pytest.raises(StatusError) as error:
        prim.is_a("NonExistentType")
    assert error.value.code == StatusCode.INVALID_ARGUMENT


def test_api(context: UsdContext) -> None:
    """Test api.

    Args:
        context: Simulation context used by the test.
    """
    context.define_prim("/World/Cube", "Cube")
    context.define_prim("/World/Sphere", "Sphere")

    prim = Prim(context, "/World/Cube")
    prims = Prim(context, ["/World/Cube", "/World/Sphere"])

    # flags are reported per prim, one row each
    isaacsim_test.check_array(prim.has_api("PhysicsRigidBodyAPI"), shape=(1, 1), dtype=wp.bool)
    isaacsim_test.check_array(prims.has_api("PhysicsRigidBodyAPI"), shape=(2, 1), dtype=wp.bool)
    isaacsim_test.check_array(prims.apply_api("PhysicsRigidBodyAPI"), shape=(2, 1), dtype=wp.bool)
    isaacsim_test.check_array(prims.remove_api("PhysicsRigidBodyAPI"), shape=(2, 1), dtype=wp.bool)

    # single-apply API: PhysicsRigidBodyAPI
    has_api = prim.has_api("PhysicsRigidBodyAPI")
    isaacsim_test.check_array(has_api, shape=(1, 1), dtype=wp.bool)
    assert not any(has_api.numpy())
    assert all(prim.apply_api("PhysicsRigidBodyAPI").numpy())
    assert all(prim.has_api("PhysicsRigidBodyAPI").numpy())
    assert all(prim.remove_api("PhysicsRigidBodyAPI").numpy())
    assert not any(prim.has_api("PhysicsRigidBodyAPI").numpy())

    assert not any(prims.has_api("PhysicsRigidBodyAPI").numpy())
    assert all(prims.apply_api("PhysicsRigidBodyAPI").numpy())
    assert all(prims.has_api("PhysicsRigidBodyAPI").numpy())
    assert all(prims.remove_api("PhysicsRigidBodyAPI").numpy())
    assert not any(prims.has_api("PhysicsRigidBodyAPI").numpy())

    # multi-apply API: PhysicsDriveAPI
    assert not any(prim.has_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert all(prim.apply_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert all(prim.has_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert not any(prim.has_api("PhysicsDriveAPI", instance_name="angular").numpy())
    assert all(prim.remove_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert not any(prim.has_api("PhysicsDriveAPI", instance_name="linear").numpy())

    assert not any(prims.has_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert all(prims.apply_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert all(prims.has_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert not any(prims.has_api("PhysicsDriveAPI", instance_name="angular").numpy())
    assert all(prims.remove_api("PhysicsDriveAPI", instance_name="linear").numpy())
    assert not any(prims.has_api("PhysicsDriveAPI", instance_name="linear").numpy())

    # unknown schema type
    with pytest.raises(StatusError) as error:
        prim.has_api("NonExistentAPI")
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as error:
        prim.apply_api("NonExistentAPI")
    assert error.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as error:
        prim.remove_api("NonExistentAPI")
    assert error.value.code == StatusCode.INVALID_ARGUMENT


@pytest.mark.parametrize("populate", [True, False])
@pytest.mark.parametrize("indices", [True, False])
def test_attribute_values(context: UsdContext, populate: bool, indices: bool) -> None:
    """Test attribute values.

    Args:
        context: Simulation context used by the test.
        populate: Whether to populate the test stage.
        indices: Indices values.
    """
    paths = [f"/World/Prim{i}" for i in range(5)]
    if populate:
        for path in paths:
            context.define_prim(path, "Cube")
        paths = "/World/Prim.*"

    if not populate:
        with pytest.raises(RuntimeError):
            Prim(context, paths)
        return

    prim = Prim(context, paths)
    values = prim.get_attribute_values("size")
    prim.set_attribute_values("size", values)
    values = prim.get_attribute_values("size")


def test_len_and_remove_attribute(context: UsdContext) -> None:
    """Test the number of wrapped prims, and removing an attribute created on the selected prims.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Prim{index}" for index in range(3)]
    for path in paths:
        context.define_prim(path, "Xform")
    prims = Prim(context, paths)
    assert len(prims) == 3
    assert len(Prim(context, "/World/Prim0")) == 1
    # created attributes can be removed, from every prim or from the selected ones
    isaacsim_test.check_equal(np.ones((3, 1), dtype=np.bool_), prims.create_attribute("custom:value", "int"))
    prims.set_attribute_values("custom:value", 7)
    isaacsim_test.check_equal(np.ones((1, 1), dtype=np.bool_), prims.remove_attribute("custom:value", indices=[1]))
    isaacsim_test.check_equal(np.array([[7], [7]]), prims.get_attribute_values("custom:value", indices=[0, 2]))
    with pytest.raises(StatusError):
        prims.get_attribute_values("custom:value", indices=[1])
    prims.remove_attribute("custom:value", indices=[0, 2])
    with pytest.raises(StatusError):
        prims.get_attribute_values("custom:value", indices=[0])


def test_empty_selection(context: UsdContext) -> None:
    """Test that an empty selection reads empty values and writes nothing.

    Args:
        context: Simulation context used by the test.
    """
    paths = [f"/World/Mesh{index}" for index in range(3)]
    context.define_prim(paths, "Mesh")
    prims = Prim(context, paths)
    # numbers read as no rows, with the dtype and trailing dimensions of the attribute's values
    flags = prims.get_attribute_values("doubleSided", indices=[])
    isaacsim_test.check_array(flags, shape=(0, 1), dtype=prims.get_attribute_values("doubleSided").dtype)
    assert prims.get_attribute_values("visibility", indices=[]) == []
    # setters write nothing, whatever the values
    prims.set_attribute_values("visibility", ["invisible", "invisible"], indices=[])
    assert prims.get_attribute_values("visibility") == ["inherited"] * 3
    prims.set_property_metadata("points", "interpolation", ["vertex", "vertex"], indices=[])
    prims.set_relationship_targets("proxyPrim", [["/World/Mesh0"], ["/World/Mesh1"]], indices=[])
    assert prims.get_relationship_targets("proxyPrim") == [[], [], []]


@pytest.mark.parametrize("backend", [Backend.OPENUSD, Backend.OVSTAGE])
def test_property_metadata(backend: Backend) -> None:
    """Author per-prim, broadcast and indexed property metadata on both stage backends.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    context.create()
    try:
        paths = [f"/World/Mesh{index}" for index in range(3)]
        context.define_prim(paths, "Mesh")
        context.create_prim_attribute(paths, "normals", "normal3f[]")
        prims = Prim(context, paths)
        prims.set_property_metadata("normals", "interpolation", ["vertex", "faceVarying", "uniform"])
        assert prims.get_property_metadata("normals", "interpolation") == ["vertex", "faceVarying", "uniform"]
        prims.set_property_metadata("normals", "interpolation", "constant", indices=[0, 2])
        assert prims.get_property_metadata("normals", "interpolation") == ["constant", "faceVarying", "constant"]
        prims.set_property_metadata("normals", "interpolation", ["varying"])
        assert prims.get_property_metadata("normals", "interpolation", indices=[1]) == ["varying"]
        with pytest.raises(StatusError) as error:
            prims.set_property_metadata("normals", "interpolation", ["vertex", "vertex"])
        assert error.value.code == StatusCode.INVALID_ARGUMENT
        prims.set_property_metadata("normals", "elementSize", np.array([[2], [3], [4]], dtype=np.int32))
        assert prims.get_property_metadata("normals", "elementSize").numpy().ravel().tolist() == [2, 3, 4]
        with pytest.raises(StatusError) as error:
            prims.get_property_metadata("missing", "interpolation")
        assert error.value.code == StatusCode.NOT_FOUND
    finally:
        context.close()


def test_set_attribute_values_converts_no_numbers_for_an_undeclared_attribute_while_paused() -> None:
    """Keep the refusal of another dtype for an attribute no schema declares while a run pauses.

    Host code's reads name no stored type here, so Prim does not retry; values in the stored element dtype, and a
    schema-declared attribute, which the context converts, are taken.
    """
    import threading

    from isaacsim.context.local import LocalContext
    from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation

    context = LocalContext()
    context.create_from_string(isaacsim_test.SIMULATION_STAGE_HEADER + """def Xform "X"
{
    float custom:f = 1
    int custom:i = 1
    color3f custom:c = (0, 0, 0)
}
def SphereLight "Light"
{
}
""")
    context.finalize()
    tick = 10_000_000
    try:
        with make_simulation(context.stage_id) as simulation:
            simulation.create()
            simulation.attach_participant("holder", position=1)
            holder = simulation.bind_view(SimulationViewContext("holder", rate=RationalRate(100)))
            worker = threading.Thread(target=lambda: [None for _ in iter(holder.step, False)])
            worker.start()
            try:
                simulation.step(tick)
                prim = Prim(context, "/X")
                for attribute, values in (
                    ("custom:f", np.array([[2.0]])),
                    ("custom:i", np.array([[2]], dtype=np.int64)),
                    ("custom:c", np.array([[0.1, 0.2, 0.3]])),
                ):
                    with pytest.raises(StatusError) as error:
                        prim.set_attribute_values(attribute, values)
                    assert error.value.code == StatusCode.INVALID_ARGUMENT, attribute
                prim.set_attribute_values("custom:f", np.array([[2.0]], dtype=np.float32))
                prim.set_attribute_values("custom:i", np.array([[2]], dtype=np.int32))
                prim.set_attribute_values("custom:c", np.array([[0.1, 0.2, 0.3]], dtype=np.float32))
                light = Prim(context, "/Light")
                light.set_attribute_values("inputs:intensity", np.array([[5.0]]))
                simulation.step(tick)
                assert prim.get_attribute_values("custom:f").numpy().tolist() == [[2.0]]
                assert prim.get_attribute_values("custom:i").numpy().tolist() == [[2]]
                np.testing.assert_allclose(prim.get_attribute_values("custom:c").numpy(), [[0.1, 0.2, 0.3]], rtol=1e-6)
                intensity = light.get_attribute_values("inputs:intensity").numpy()
                assert (intensity.dtype, intensity.tolist()) == (np.float32, [[5.0]])
            finally:
                simulation.stop()
                worker.join(timeout=30)
            assert not worker.is_alive(), "the holder did not end with the run"
    finally:
        context.close()
