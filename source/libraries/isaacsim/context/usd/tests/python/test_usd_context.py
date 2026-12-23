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

"""Test the Python bindings of the USD simulation stage."""

from __future__ import annotations

import contextlib
import json
import pathlib
import subprocess
import sys
import threading
import time
from collections.abc import Iterator

import isaacsim.common.exceptions as exceptions
import isaacsim_test
import numpy as np
import pytest
import warp as wp
from isaacsim.common.interfaces import IContext, IPrim, IStage
from isaacsim.context.usd import (
    Backend,
    StatusCode,
    StatusError,
    UsdContext,
    make_usd_context,
)
from isaacsim_test import SIMULATION_STAGE_HEADER, simulation_stage_header

BACKENDS = [Backend.OPENUSD, Backend.OVSTAGE]


def _make_created_context(backend: Backend) -> UsdContext:
    """Make a simulation context holding a created, empty stage.

    Args:
        backend: USD runtime that stores the stage content.

    Returns:
        The created simulation context.
    """
    context = make_usd_context(backend)
    context.create()
    return context


@contextlib.contextmanager
def _raises(code: StatusCode) -> Iterator[None]:
    """Expect the block to raise a StatusError with the given code.

    Args:
        code: Expected status code.

    Yields:
        Control to the block under test.
    """
    with pytest.raises(StatusError) as raised:
        yield
    assert raised.value.code == code


@pytest.mark.parametrize("backend", BACKENDS)
def test_rigid_body_mass_fields(backend: Backend) -> None:
    """Project selected rigid-body mass properties while preserving raw USD attribute semantics.

    Args:
        backend: USD runtime under test.
    """
    stage = _make_created_context(backend)
    try:
        paths = ["/A", "/B"]
        for path in paths:
            stage.define_prim(path, "Cube")
        fields = ["rigid-body:masses", "rigid-body:inv-masses", "rigid-body:densities"]
        stage.write([paths[0]], fields[0], 4.0)
        stage.write([paths[0]], fields[2], 2.0)
        assert stage.has_api(paths, "PhysicsMassAPI") == [True, False]
        with _raises(StatusCode.INVALID_ARGUMENT):
            stage.read([paths[1]], "physics:mass")
        assert stage.has_api(paths, "PhysicsMassAPI") == [True, False]

        with _raises(StatusCode.NOT_SUPPORTED):
            stage.read_batch(paths, fields)
        masses, inverse, densities = (stage.read(paths, field) for field in fields)
        np.testing.assert_array_equal(masses.numpy(), [[4.0], [0.0]])
        np.testing.assert_allclose(inverse.numpy(), [[0.25], [1e8]])
        np.testing.assert_array_equal(densities.numpy(), [[2.0], [0.0]])
        # Reads report the schema fallback without authoring the MassAPI.
        assert stage.has_api(paths, "PhysicsMassAPI") == [True, False]
        stage.write(paths[::-1], fields[0], [[5.0], [3.0]])
        np.testing.assert_allclose(stage.read(paths, "physics:mass").numpy().reshape(-1), [3.0, 5.0])
        with _raises(StatusCode.INVALID_ARGUMENT):
            stage.write(paths, fields[1], 7.0)
    finally:
        stage.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_mass_presence_queries_select_bodies_without_authoring(backend: Backend) -> None:
    """Select only rigid bodies and mass-carrying prims, and leave every prim's schemas unchanged.

    Args:
        backend: USD runtime under test.
    """
    from isaacsim.common.interfaces import Query

    stage = make_usd_context(backend)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Scope "Other" {}
def Xform "Robot" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    def PhysicsRevoluteJoint "Hinge" {}
    def Xform "Body" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
    def Cube "Weighted" (prepend apiSchemas = ["PhysicsMassAPI"]) {
        float physics:mass = 2
    }
}
""")
    try:
        everything = ["/Other", "/Robot", "/Robot/Hinge", "/Robot/Body", "/Robot/Weighted"]
        before = stage.has_api(everything, "PhysicsMassAPI")
        for field in ("rigid-body:masses", "rigid-body:inv-masses", "rigid-body:densities"):
            selected = Query().has(field)
            assert sorted(stage.read(selected, "usd-path")) == ["/Robot/Body", "/Robot/Weighted"]
            stage.read(selected, field)
        masses = stage.read(["/Robot/Body", "/Robot/Weighted", "/Robot/Hinge"], "rigid-body:masses")
        np.testing.assert_array_equal(masses.numpy(), [[0.0], [2.0], [0.0]])
        assert stage.has_api(everything, "PhysicsMassAPI") == before
    finally:
        stage.close()


_PRECEDENCE_ROBOT = """
def Xform "{name}" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {{
    def PhysicsRevoluteJoint "Hinge" (
        prepend apiSchemas = ["PhysxJointAxisAPI:angular", "NewtonJointAPI"]
    ) {{
{hinge}
    }}
    def PhysicsPrismaticJoint "Slide" {{
{slide}
    }}
}}
"""


@pytest.mark.parametrize("backend", BACKENDS)
def test_armatures_and_velocity_limits_follow_physics_precedence(backend: Backend) -> None:
    """Read and write the armature and velocity limit that the PhysX parser resolves.

    Per-axis opinions win over Newton's joint attributes, which win over legacy ones.

    Args:
        backend: USD runtime under test.
    """
    tuned = _PRECEDENCE_ROBOT.format(
        name="Tuned",
        hinge="""        float physxJointAxis:angular:armature = 0.9
        float physxJointAxis:angular:maxJointVelocity = 30
        float newton:armature = 0.4
        float physxJoint:armature = 7
        float physxJoint:maxJointVelocity = 50""",
        slide="""        float physxJoint:armature = 8
        float physxJoint:maxJointVelocity = 60""",
    )
    plain = _PRECEDENCE_ROBOT.format(name="Plain", hinge="", slide="")
    stage = make_usd_context(backend)
    stage.create_from_string(SIMULATION_STAGE_HEADER + tuned + plain)
    try:
        roots = ["/Tuned", "/Plain"]
        names = stage.read(roots, "articulation:dof-names")
        hinge, slide = names[0].index("Hinge"), names[0].index("Slide")

        def by_dof(hinge_value: float, slide_value: float) -> list[float]:
            row = [0.0, 0.0]
            row[hinge], row[slide] = hinge_value, slide_value
            return row

        # A positive per-axis armature wins; the legacy armature is ignored.
        armatures = stage.read(roots, "articulation:dof-armatures").numpy()
        np.testing.assert_allclose(armatures, [by_dof(0.9, 0.0), by_dof(0.0, 0.0)], rtol=1e-6)
        # A finite per-axis limit wins over the legacy limit; an unauthored limit is unlimited.
        velocities = stage.read(roots, "articulation:dof-max-velocities").numpy()
        np.testing.assert_allclose(velocities, [by_dof(np.radians(30), 60.0), by_dof(np.inf, np.inf)], rtol=1e-6)

        requested_armatures = np.array([by_dof(0.0, 0.5), by_dof(0.25, 0.0)], dtype=np.float32)
        stage.write(roots, "articulation:dof-armatures", requested_armatures)
        np.testing.assert_allclose(stage.read(roots, "articulation:dof-armatures").numpy(), requested_armatures)
        requested_velocities = np.array([by_dof(np.radians(20), np.inf), by_dof(np.inf, 2.0)], dtype=np.float32)
        stage.write(roots, "articulation:dof-max-velocities", requested_velocities)
        np.testing.assert_allclose(
            stage.read(roots, "articulation:dof-max-velocities").numpy(), requested_velocities, rtol=1e-6
        )

        def value(path: str, attribute: str) -> float:
            return float(stage.read([path], attribute).numpy().reshape(-1)[0])

        # Newton's joint attributes carry the request, and a per-axis opinion that would win over them follows it.
        assert value("/Tuned/Hinge", "newton:armature") == 0.0
        assert value("/Tuned/Hinge", "physxJointAxis:angular:armature") == 0.0
        assert value("/Tuned/Slide", "newton:armature") == 0.5
        assert value("/Tuned/Slide", "physxJoint:armature") == 8.0
        assert stage.has_api(["/Tuned/Slide", "/Plain/Slide"], "NewtonJointAPI") == [True, True]
        np.testing.assert_allclose(value("/Tuned/Hinge", "newton:velocityLimit"), 20.0, rtol=1e-5)
        np.testing.assert_allclose(value("/Tuned/Hinge", "physxJointAxis:angular:maxJointVelocity"), 20.0, rtol=1e-5)
        # A finite Newton limit wins over the legacy limit, which changes only to unmask an unlimited request.
        assert value("/Tuned/Hinge", "physxJoint:maxJointVelocity") == 50.0
        assert value("/Tuned/Slide", "newton:velocityLimit") == np.inf
        assert value("/Tuned/Slide", "physxJoint:maxJointVelocity") == np.inf
        assert value("/Plain/Slide", "newton:velocityLimit") == 2.0
    finally:
        stage.close()


_TOPOLOGY = SIMULATION_STAGE_HEADER + """def Xform "World" {
    def Xform "Robot" {
        def Xform "Root" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
            def PhysicsFixedJoint "RootJoint" {
                rel physics:body1 = </World/Robot/Root/Base>
            }
            def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
            def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
            def Xform "Tip" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
            def PhysicsPrismaticJoint "B_Slide" {
                rel physics:body0 = </World/Robot/Root/Link>
                rel physics:body1 = </World/Robot/Root/Tip>
                float physics:lowerLimit = -1
                float physics:upperLimit = 1
            }
            def PhysicsRevoluteJoint "A_Hinge" {
                rel physics:body0 = </World/Robot/Root/Base>
                rel physics:body1 = </World/Robot/Root/Link>
                float physics:lowerLimit = -90
                float physics:upperLimit = 90
            }
        }
    }
    def Xform "Spinner" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
        def PhysicsRevoluteJoint "Hinge" {}
        def PhysicsSphericalJoint "Ball" {}
    }
}
"""


@pytest.mark.parametrize("backend", BACKENDS)
def test_articulation_topology_selection_and_order(backend: Backend) -> None:
    """Select articulation roots without their ancestors and keep DOF metadata and properties paired.

    Args:
        backend: USD runtime under test.
    """
    from isaacsim.common.interfaces import Query

    stage = make_usd_context(backend)
    stage.create_from_string(_TOPOLOGY)
    try:
        assert sorted(stage.read(Query().has("articulation:prim-paths"), "usd-path")) == [
            "/World/Robot/Root",
            "/World/Spinner",
        ]
        # DOF fields skip the articulation whose joints the stage does not resolve.
        assert stage.read(Query().has("articulation:dof-limits"), "usd-path") == ["/World/Robot/Root"]
        # A literal wrapper path still resolves its root, repeated rows included.
        wrappers = ["/World/Robot", "/World/Robot/Root"]
        assert stage.read(wrappers, "articulation:prim-paths") == ["/World/Robot/Root"] * 2

        # The root fixed joint is a joint but not a DOF.
        np.testing.assert_array_equal(stage.read(wrappers, "articulation:num-joints").numpy().reshape(-1), [3, 3])
        np.testing.assert_array_equal(stage.read(wrappers, "articulation:num-dofs").numpy().reshape(-1), [2, 2])
        names = stage.read(wrappers, "articulation:dof-names")
        paths = stage.read(wrappers, "articulation:dof-paths")
        types = stage.read(wrappers, "articulation:dof-types")
        assert names[0] == names[1] and sorted(names[0]) == ["A_Hinge", "B_Slide"]
        if backend == Backend.OPENUSD:
            # The stage reports joints in namespace order, not in the order the bodies connect them.
            assert names[0] == ["B_Slide", "A_Hinge"]
        assert [path.rsplit("/", 1)[-1] for path in paths[0]] == names[0]
        assert types[0] == ["translation" if name == "B_Slide" else "rotation" for name in names[0]]
        limits = stage.read(wrappers, "articulation:dof-limits").numpy()
        expected = [[-1.0, 1.0] if name == "B_Slide" else [-np.pi / 2, np.pi / 2] for name in names[0]]
        np.testing.assert_allclose(limits, [expected, expected], rtol=1e-6)
        if backend == Backend.OPENUSD:
            # A joint without a drive reports the drive schema's default type, force.
            np.testing.assert_array_equal(stage.read(wrappers, "articulation:drive-types").numpy(), [[1, 1], [1, 1]])

        spinner = ["/World/Spinner"]
        assert stage.read(spinner, "articulation:joint-types") == [["revolute", "spherical"]]
        for field in ("articulation:num-dofs", "articulation:dof-names", "articulation:dof-limits"):
            with _raises(StatusCode.NOT_SUPPORTED):
                stage.read(spinner, field)
        with _raises(StatusCode.NOT_SUPPORTED):
            stage.write(spinner, "articulation:dof-stiffnesses", 1.0)
    finally:
        stage.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_rigid_body_poses_are_float32(backend: Backend) -> None:
    """Report packed rigid-body poses with the engines' float32 dtype.

    Args:
        backend: USD runtime under test.
    """
    stage = make_usd_context(backend)
    stage.create_from_string(SIMULATION_STAGE_HEADER + """def Xform "Body" {
    double3 xformOp:translate = (1, 2, 3)
    quatd xformOp:orient = (1, 0, 0, 0)
    double3 xformOp:scale = (1, 1, 1)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
}
""")
    try:
        poses = stage.read(["/Body", "/Body"], "rigid-body:transforms").numpy()
        assert poses.dtype == np.float32
        np.testing.assert_allclose(poses, [[1, 2, 3, 0, 0, 0, 1]] * 2)
    finally:
        stage.close()


def _reattach_during_generated_field_notice(operation: str) -> None:
    """Reattach the calling context from a synchronous notice on the original stage.

    Args:
        operation: Generated read or write that triggers the notice.
    """
    from pxr import Tf, Usd, UsdUtils

    source = make_usd_context(Backend.OPENUSD)
    source.create_from_string(
        SIMULATION_STAGE_HEADER + """def Xform "Body" (prepend apiSchemas = ["PhysicsArticulationRootAPI"]) {
    double3 xformOp:translate = (0, 0, 0)
    quatd xformOp:orient = (1, 0, 0, 0)
    double3 xformOp:scale = (1, 1, 1)
    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
    def PhysicsPrismaticJoint "Slide" {}
}
"""
    )
    replacement = _make_created_context(Backend.OPENUSD)
    replacement.define_prim("/Body", "Xform")
    original_contents = replacement.export_to_string()
    context = source
    if operation != "close-owner":
        context = make_usd_context(Backend.OPENUSD)
        context.attach(source.stage_id)
    stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(source.stage_id))
    reattached = False

    def on_change(_notice, _sender):
        nonlocal reattached
        if not reattached:
            context.close()
            context.attach(replacement.stage_id)
            reattached = True

    listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, on_change, stage)
    try:
        if operation == "close-owner":
            # Closing the owner evicts the original ID from the USD stage cache.
            with pytest.raises(StatusError):
                context.write("/Body", "rigid-body:masses", 2.0)
        elif operation == "mass-write":
            context.write("/Body", "rigid-body:masses", 2.0)
            np.testing.assert_array_equal(source.read("/Body", "physics:mass").numpy().reshape(-1), [2.0])
        elif operation == "pose-write":
            context.write("/Body", "rigid-body:transforms", [[1.0, 2.0, 3.0]])
            np.testing.assert_allclose(source.read("/Body", "rigid-body:transforms").numpy()[0, :3], [1, 2, 3])
        else:
            context.write("/Body", "articulation:dof-stiffnesses", 3.0)
            np.testing.assert_allclose(source.read("/Body", "articulation:dof-stiffnesses").numpy(), [[3.0]])
        assert reattached
        assert replacement.export_to_string() == original_contents
    finally:
        listener.Revoke()
        context.close()
        replacement.close()
        if context is not source:
            source.close()


def test_generated_field_notices_can_reattach_the_context() -> None:
    """Check generated USD operations can finish on their original stage when a notice closes their context."""
    operations = ["close-owner", "mass-write", "pose-write", "articulation-write"]
    code = (
        "import runpy, sys\n"
        "check = runpy.run_path(sys.argv[1])['_reattach_during_generated_field_notice']\n"
        "for operation in sys.argv[2:]: check(operation)"
    )
    subprocess.run([sys.executable, "-c", code, __file__, *operations], check=True, timeout=30)


def _read_from_a_listener_while_close_waits() -> None:
    """Read the context from a notice listener of its own write while another thread's `close()` waits for the write."""
    from pxr import Tf, Usd, UsdUtils

    context = make_usd_context(Backend.OPENUSD)
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Body"\n{\n    float x = 1\n}\n')
    stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
    closer = threading.Thread(target=context.close, daemon=True)
    read: list[np.ndarray] = []

    def on_change(_notice, _sender):
        if closer.is_alive() or read:
            return
        closer.start()
        # Give `close()` time to wait for the write, which holds the context shared.
        time.sleep(0.2)
        read.append(context.read("/Body", "x").numpy())

    listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, on_change, stage)
    try:
        context.write("/Body", "x", np.array([[2.0]], np.float32))
    finally:
        listener.Revoke()
    closer.join()
    np.testing.assert_array_equal(read[0].reshape(-1), [2.0])
    # `close()` ran once the write returned.
    with pytest.raises(StatusError):
        context.read("/Body", "x")


@pytest.mark.xfail(
    sys.platform == "win32",
    reason="std::shared_mutex is an SRW lock on Windows; a nested shared hold waits behind a waiting exclusive one",
    strict=True,
)
def test_a_listener_reads_while_close_waits_for_the_write_it_listens_to() -> None:
    """Check a notice listener can read the context during a write while `close()` waits on another thread."""
    isaacsim_test.run_in_subprocess(__file__, "_read_from_a_listener_while_close_waits", timeout=30)


_EDITS = {
    "write": lambda context: context.write("/Body", "x", np.array([[2.0]], np.float32)),
    "remove_prim": lambda context: context.remove_prim("/Body"),
    "remove_prim_attribute": lambda context: context.remove_prim_attribute("/Body", "x"),
}


def _edits_hold_off_close() -> None:
    """Close the context from another thread while each edit notifies a listener, which checks the close waits."""
    from pxr import Tf, Usd, UsdUtils

    for name, edit in _EDITS.items():
        context = make_usd_context(Backend.OPENUSD)
        context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Body"\n{\n    float x = 1\n}\n')
        stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
        closer = threading.Thread(target=context.close, daemon=True)
        waited: list[bool] = []

        def on_change(_notice, _sender):
            if closer.is_alive() or waited:
                return
            closer.start()
            # Give `close()` time to close the stage, which it must not do while the edit runs.
            time.sleep(0.2)
            waited.append(closer.is_alive() and context.stage_id != -1)

        listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, on_change, stage)
        try:
            edit(context)
        finally:
            listener.Revoke()
        assert waited == [True], name
        closer.join()
        assert context.stage_id == -1, name


def test_close_waits_for_the_edits_in_progress() -> None:
    """Check `close()` on another thread waits for a prim edit to finish before it closes the stage."""
    isaacsim_test.run_in_subprocess(__file__, "_edits_hold_off_close")


def _close_from_a_listener_of_an_edit() -> None:
    """Close the context from a notice listener of its own edit, which must raise instead of waiting for the edit."""
    from pxr import Tf, Usd, UsdUtils

    context = make_usd_context(Backend.OPENUSD)
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "Body"\n{\n}\n')
    stage = UsdUtils.StageCache.Get().Find(Usd.StageCache.Id.FromLongInt(context.stage_id))
    codes: list[StatusCode] = []

    def on_change(_notice, _sender):
        if codes:
            return
        try:
            context.close()
        except StatusError as error:
            codes.append(error.code)

    listener = Tf.Notice.Register(Usd.Notice.ObjectsChanged, on_change, stage)
    try:
        context.remove_prim("/Body")
    finally:
        listener.Revoke()
    try:
        assert codes == [StatusCode.PRECONDITION_FAILED]
        assert context.stage_id != -1
    finally:
        context.close()


def test_close_from_a_listener_of_an_edit_fails() -> None:
    """Check `close()` from a notice listener of the context's own edit raises instead of waiting for the edit."""
    isaacsim_test.run_in_subprocess(__file__, "_close_from_a_listener_of_an_edit")


def test_api_exposes_status_types() -> None:
    """Verify the package re-exports the common status types."""
    assert StatusError is exceptions.StatusError
    assert StatusCode is exceptions.StatusCode


def test_context_is_a_context() -> None:
    """Verify the USD context is registered as a common context with data, prim and stage capabilities."""
    for interface in (IContext, IPrim, IStage):
        assert issubclass(UsdContext, interface), interface
    assert callable(UsdContext.read) and callable(UsdContext.read_with_timestamps)
    # The context binds its own read and write, so the data operations must not add a second overload of them.
    assert len(UsdContext.read.__nb_signature__) == 1
    assert len(UsdContext.write.__nb_signature__) == 1
    assert isinstance(make_usd_context(), IContext)


def test_context_binds_every_stage_and_prim_operation() -> None:
    """Verify the context binds the IStage and IPrim operations, which the interfaces do not bind themselves."""
    for name in (
        "create",
        "create_from_string",
        "close",
        "finalize",
        "save",
        "export_to_string",
        "add_reference_to_stage",
        "set_parameter",
        "get_parameter",
        "get_variant_sets",
        "get_variant_selection",
        "set_variant_selection",
        "apply_api",
        "remove_api",
        "is_a",
        "has_api",
        "define_prim",
        "remove_prim",
        "clone_prim",
        "move_prim",
        "create_prim_attribute",
        "remove_prim_attribute",
        "get_prim_attribute_connections",
        "set_prim_attribute_connections",
        "get_prim_relationship_targets",
        "set_prim_relationship_targets",
        "get_prim_property_metadata",
        "set_prim_property_metadata",
    ):
        assert callable(getattr(UsdContext, name)), name


@pytest.mark.parametrize("backend", BACKENDS)
def test_create(backend: Backend) -> None:
    """Verify creation, the backend accessors, and the precondition on uncreated stages.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    assert context.backend == backend
    assert context.stage_id == -1
    assert context.stage_pointer == 0
    with _raises(StatusCode.PRECONDITION_FAILED):
        context.define_prim("/World", "Xform")
    context.create()
    assert context.stage_id != -1
    assert context.stage_pointer != 0
    with _raises(StatusCode.PRECONDITION_FAILED):
        context.create()


@pytest.mark.parametrize("backend", BACKENDS)
def test_finalize(backend: Backend) -> None:
    """Verify finalizing does nothing, with or without a created stage.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    context.finalize()
    context.create()
    context.finalize()
    context.finalize()


@pytest.mark.parametrize("backend", BACKENDS)
def test_close(backend: Backend) -> None:
    """Verify closing releases the stage, which can be created again, and only detaches an attached stage.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    with _raises(StatusCode.PRECONDITION_FAILED):
        context.close()
    context.create()
    context.close()
    assert context.stage_id == -1
    with _raises(StatusCode.PRECONDITION_FAILED):
        context.define_prim("/World", "Xform")
    context.create()
    context.define_prim("/World", "Xform")

    attached = make_usd_context(backend)
    attached.attach(context.stage_id)
    attached.close()
    assert context.read("/", "usd-children") == [["/World"]]


@pytest.mark.parametrize("backend", BACKENDS)
def test_attach(backend: Backend) -> None:
    """Verify attaching to an existing stage shares its content without taking ownership.

    Args:
        backend: USD runtime under test.
    """
    owner = _make_created_context(backend)
    owner.define_prim("/World", "Xform")

    attached = make_usd_context(backend)
    attached.attach(owner.stage_id)
    assert attached.stage_id == owner.stage_id
    assert attached.stage_pointer == owner.stage_pointer
    assert attached.read("/", "usd-children") == [["/World"]]
    with _raises(StatusCode.PRECONDITION_FAILED):
        attached.attach(owner.stage_id)

    # Releasing the attached stage leaves the owner's stage usable
    del attached
    assert owner.read("/", "usd-children") == [["/World"]]
    with _raises(StatusCode.NOT_FOUND):
        make_usd_context(backend).attach(-1)


@pytest.mark.parametrize("backend", BACKENDS)
def test_is_a_has_api(backend: Backend) -> None:
    """Verify schema type and applied API schema queries, including schema inheritance.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    context.define_prim("/World/Cube", "Cube")
    context.define_prim("/World/Group", "Xform")
    paths = ["/World/Cube", "/World/Group"]
    assert context.is_a(paths, "Cube") == [True, False]
    assert context.is_a(paths, "Xformable") == [True, True]
    context.apply_api("/World/Cube", "PhysicsRigidBodyAPI")
    assert context.has_api(paths, "PhysicsRigidBodyAPI") == [True, False]
    context.apply_api("/World/Group", "PhysicsDriveAPI", "angular")
    assert context.has_api("/World/Group", "PhysicsDriveAPI", "angular") == [True]
    with _raises(StatusCode.NOT_FOUND):
        context.is_a("/World/Missing", "Cube")


def test_default_backend_is_openusd() -> None:
    """Verify the factory defaults to the OpenUSD backend."""
    assert make_usd_context().backend == Backend.OPENUSD


@pytest.mark.parametrize("backend", BACKENDS)
def test_create_from_sources(backend: Backend) -> None:
    """Verify creation from a file and from USD text, and their failures.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    context.create(isaacsim_test.resolve_resource_path("variant.usda"))
    context.create_prim_attribute("/World/Sphere/Cube", "mass", "double")

    context = make_usd_context(backend)
    context.create_from_string(SIMULATION_STAGE_HEADER + 'def Xform "World"\n{\n}\n')
    context.create_prim_attribute("/World", "mass", "double")

    context = make_usd_context(backend)
    with _raises(StatusCode.NOT_FOUND):
        context.create("missing.usda")
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.create_from_string("This is not USD")
    with _raises(StatusCode.NOT_SUPPORTED):
        context.create_from_string(SIMULATION_STAGE_HEADER, asset_base_uri="/assets/scene.usda")


def test_save_and_export(tmp_path: pathlib.Path) -> None:
    """Verify saving to the source file, to another file, and to a string.

    Args:
        tmp_path: Temporary directory for the saved files.
    """
    source = tmp_path / "source.usda"
    source.write_text(pathlib.Path(isaacsim_test.resolve_resource_path("reference.usda")).read_text())
    copy = tmp_path / "copy.usda"

    context = make_usd_context(Backend.OPENUSD)
    context.create(str(source))
    context.define_prim("/Root/Added", "Xform")
    context.save()
    context.save(str(copy))
    assert 'def Xform "Added"' in context.export_to_string()
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.save(str(tmp_path / "copy.json"))

    for path in (source, copy):
        reopened = make_usd_context(Backend.OPENUSD)
        reopened.create(str(path))
        reopened.remove_prim("/Root/Added")

    with _raises(StatusCode.NOT_SUPPORTED):
        _make_created_context(Backend.OPENUSD).save()
    with _raises(StatusCode.NOT_SUPPORTED):
        _make_created_context(Backend.OVSTAGE).export_to_string()


@pytest.mark.parametrize("backend", BACKENDS)
def test_read_write_numeric(backend: Backend) -> None:
    """Verify numeric values round trip as warp arrays from array-likes and scalars.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Cube")
    context.create_prim_attribute(paths, "mass", "double")

    context.write(paths, "mass", np.array([1.0, 2.0]))
    values = context.read(paths, "mass")
    assert isinstance(values, wp.array)
    np.testing.assert_array_equal(values.numpy().reshape(-1), [1.0, 2.0])

    context.write(paths, "mass", [3.0, 4.0])
    context.write("/World/A", "mass", 5.0)
    np.testing.assert_array_equal(context.read(paths, "mass").numpy().reshape(-1), [5.0, 4.0])


@pytest.mark.parametrize("backend", BACKENDS)
def test_read_write_typed_arrays(backend: Backend) -> None:
    """Verify integer and vector values round trip from arrays whose dtype matches the attribute.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Xform")
    context.create_prim_attribute(paths, "count", "int")
    context.create_prim_attribute(paths, "offset", "double3")

    context.write(paths, "count", np.array([1, 2], dtype=np.int32))
    np.testing.assert_array_equal(context.read(paths, "count").numpy().reshape(-1), [1, 2])
    offsets = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
    context.write(paths, "offset", wp.array(offsets, dtype=wp.float64))
    np.testing.assert_array_equal(context.read(paths, "offset").numpy(), offsets)


@pytest.mark.parametrize("backend", BACKENDS)
def test_extent_reads_and_writes_as_float_points(backend: Backend) -> None:
    """Verify a gprim's extent reads as two float points per prim and takes float or double points, on each backend.

    OVStage stores the extent as six doubles, the type its rendering domain pins it in; it reads as OpenUSD reads it.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    try:
        context.create_from_string(SIMULATION_STAGE_HEADER + """        def Cube "Cube" {
            float3[] extent = [(-1, -2, -3), (4, 5, 6)]
        }
        def Cube "Fallback" {
        }
        def Mesh "Mesh" {
            point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
            float3[] extent = [(0, 0, 0), (1, 1, 0)]
            float3[] custom:v = [(1, 2, 3), (4, 5, 6)]
        }
        """)
        paths = ["/Cube", "/Mesh"]
        extents = context.read(paths, "extent").numpy()
        assert extents.dtype == np.float32
        assert extents.tolist() == [[[-1, -2, -3], [4, 5, 6]], [[0, 0, 0], [1, 1, 0]]]
        assert context.read(["/Fallback"], "extent").numpy().tolist() == [[[-1, -1, -1], [1, 1, 1]]]
        custom = context.read(["/Mesh"], "custom:v").numpy()
        assert (custom.dtype, custom.shape) == (np.float32, (1, 2, 3))

        scaled = extents * 2
        context.write(paths, "extent", scaled)
        np.testing.assert_array_equal(context.read(paths, "extent").numpy(), scaled)
        context.write(paths, "extent", (extents * 3).astype(np.float64))
        np.testing.assert_array_equal(context.read(paths, "extent").numpy(), extents * 3)
    finally:
        context.close()


def test_write_converts_python_input() -> None:
    """Verify OpenUSD converts lists and NumPy scalars to the attribute type, and unsupported input is rejected."""
    context = _make_created_context(Backend.OPENUSD)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Xform")
    context.create_prim_attribute(paths, "count", "int")
    context.create_prim_attribute(paths, "mass", "float")

    context.write(paths, "count", [3, 4])
    np.testing.assert_array_equal(context.read(paths, "count").numpy().reshape(-1), [3, 4])
    context.write("/World/A", "mass", np.float32(7.5))
    context.write("/World/B", "mass", np.int64(2))
    np.testing.assert_array_equal(context.read(paths, "mass").numpy().reshape(-1), [7.5, 2.0])

    with pytest.raises(StatusError):
        context.write("/World/A", "mass", object())


def test_read_write_string_arrays() -> None:
    """Verify string-array values round trip as lists of string lists."""
    context = _make_created_context(Backend.OPENUSD)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Xform")
    context.create_prim_attribute(paths, "tags", "string[]")

    context.write(paths, "tags", [["a", "b"], ["c"]])
    assert context.read(paths, "tags") == [["a", "b"], ["c"]]


@pytest.mark.parametrize("backend", BACKENDS)
def test_read_write_strings(backend: Backend) -> None:
    """Verify string values round trip as lists of strings.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Xform")
    context.create_prim_attribute(paths, "label", "string")

    context.write(paths, "label", ["first", "second"])
    context.write("/World/B", "label", "third")
    assert context.read(paths, "label") == ["first", "third"]


@pytest.mark.parametrize("backend", BACKENDS)
def test_read_write_failures(backend: Backend) -> None:
    """Verify read and write failures raise StatusError with the matching code.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Cube")
    context.create_prim_attribute(paths, "mass", "double")

    with _raises(StatusCode.NOT_SUPPORTED):
        context.read(paths, "mass", time=0)
    with _raises(StatusCode.NOT_SUPPORTED):
        context.write(paths, "mass", [1.0, 2.0], time=0)
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.read("/World/Missing", "mass")
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.write("/World/A", "mass", [1.0, 2.0])
    with _raises(StatusCode.WRITE_CONFLICT):
        context.write(["/World/A", "/World/A"], "mass", [1.0, 2.0])
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.read(paths, "missing")


@pytest.mark.parametrize("backend", BACKENDS)
def test_structure(backend: Backend) -> None:
    """Verify prim, attribute, and API schema authoring.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    paths = ["/World/A", "/World/B"]
    context.define_prim(paths, "Xform")
    with _raises(StatusCode.ALREADY_EXISTS):
        context.define_prim("/World/A", "Cube")

    context.create_prim_attribute(paths, "mass", "float")
    context.remove_prim_attribute("/World/A", "mass")
    with _raises(StatusCode.NOT_FOUND):
        context.remove_prim_attribute("/World/A", "mass")

    assert context.apply_api(paths, "PhysicsRigidBodyAPI") == [True, True]
    assert context.apply_api("/World/A", "PhysicsDriveAPI", "angular") == [True]
    assert context.remove_api(paths, "PhysicsRigidBodyAPI") == [True, True]
    assert context.remove_api("/World/A", "PhysicsRigidBodyAPI") == [True]

    context.remove_prim("/World/A")
    with _raises(StatusCode.NOT_FOUND):
        context.remove_prim("/World/A")


def test_move_prim() -> None:
    """Verify moving a prim and its failures."""
    context = _make_created_context(Backend.OPENUSD)
    context.define_prim(["/World/A", "/World/B"], "Xform")
    context.move_prim("/World/A", "/World/C")
    with _raises(StatusCode.ALREADY_EXISTS):
        context.move_prim("/World/C", "/World/B")
    with _raises(StatusCode.NOT_FOUND):
        context.move_prim("/World/A", "/World/D")

    ov_context = _make_created_context(Backend.OVSTAGE)
    ov_context.define_prim("/World/A", "Xform")
    with _raises(StatusCode.NOT_SUPPORTED):
        ov_context.move_prim("/World/A", "/World/C")


def test_attribute_connections() -> None:
    """Verify attribute connections and their failures."""
    context = _make_created_context(Backend.OPENUSD)
    context.define_prim(["/World/A", "/World/B"], "Material")
    context.define_prim(["/World/A/Shader", "/World/B/Shader"], "Shader")
    context.create_prim_attribute(["/World/A/Shader", "/World/B/Shader"], "outputs:surface", "token")
    sources = [["/World/A/Shader.outputs:surface"], ["/World/B/Shader.outputs:surface"]]
    context.set_prim_attribute_connections(["/World/A", "/World/B"], "outputs:surface", sources)
    assert context.get_prim_attribute_connections(["/World/A", "/World/B"], "outputs:surface") == sources
    context.set_prim_attribute_connections("/World/A", "outputs:surface", [[]])
    assert context.get_prim_attribute_connections("/World/A", "outputs:surface") == [[]]
    assert context.get_prim_attribute_connections("/World/A", "outputs:missing") == [[]]
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_prim_attribute_connections(["/World/A", "/World/B"], "outputs:surface", sources[:1])
    with _raises(StatusCode.NOT_FOUND):
        context.set_prim_attribute_connections("/World/A", "outputs:missing", [[]])

    ov_context = _make_created_context(Backend.OVSTAGE)
    ov_context.define_prim("/World/A", "Material")
    with _raises(StatusCode.NOT_SUPPORTED):
        ov_context.get_prim_attribute_connections("/World/A", "outputs:surface")
    with _raises(StatusCode.NOT_SUPPORTED):
        ov_context.set_prim_attribute_connections("/World/A", "outputs:surface", [[]])


def test_attribute_connections_override_referenced_layer(
    tmp_path: pathlib.Path,
) -> None:
    """Verify an empty connection list overrides the connections authored in a referenced layer.

    Args:
        tmp_path: Temporary directory for the referenced file.
    """
    referenced = tmp_path / "material.usda"
    referenced.write_text(
        simulation_stage_header(defaultPrim="Material") + "\n"
        'def Material "Material"\n{\n    token outputs:surface.connect = </Material/Shader.outputs:surface>\n'
        '    def Shader "Shader"\n    {\n        token outputs:surface\n    }\n}\n'
    )
    context = _make_created_context(Backend.OPENUSD)
    context.add_reference_to_stage(str(referenced), "/World/Material", "Material")
    assert context.get_prim_attribute_connections("/World/Material", "outputs:surface") == [
        ["/World/Material/Shader.outputs:surface"]
    ]
    context.set_prim_attribute_connections("/World/Material", "outputs:surface", [[]])
    assert context.get_prim_attribute_connections("/World/Material", "outputs:surface") == [[]]


def test_variants() -> None:
    """Verify variant sets and selections."""
    context = make_usd_context(Backend.OPENUSD)
    context.create(isaacsim_test.resolve_resource_path("variant.usda"))
    path = "/World/Sphere"

    assert context.get_variant_sets(path) == [{"color": ["blue", "red"], "radius": ["large", "small"]}]
    assert context.get_variant_selection(path) == [{"color": "red", "radius": "small"}]
    context.set_variant_selection(path, {"color": "blue"})
    assert context.get_variant_selection([path, "/World"]) == [
        {"color": "blue", "radius": "small"},
        {},
    ]
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_variant_selection(path, {"color": "green"})


def test_add_reference_to_stage() -> None:
    """Verify adding a reference defines the prims and composes the referenced content."""
    context = _make_created_context(Backend.OPENUSD)
    context.add_reference_to_stage(isaacsim_test.resolve_resource_path("reference.usda"), ["/A", "/B"], "Xform")
    context.create_prim_attribute(["/A/Child", "/B/Child"], "mass", "float")
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.add_reference_to_stage("", "/C", "Xform")
    with _raises(StatusCode.INTERNAL_ERROR):
        context.add_reference_to_stage("missing.usda", "/C", "Xform")
    with _raises(StatusCode.NOT_SUPPORTED):
        _make_created_context(Backend.OVSTAGE).add_reference_to_stage("reference.usda", "/C", "Xform")


@pytest.mark.parametrize(
    ("name", "value"),
    [
        ("kilograms-per-unit", 1),
        ("meters-per-unit", 1.0),
        ("start-time-code", 10.0),
        ("end-time-code", 100),
        ("time-codes-per-second", 30.0),
    ],
)
def test_numeric_parameters(name: str, value: int | float) -> None:
    """Verify numeric stage parameters accept integers and floats and read back as floats.

    Args:
        name: Parameter name.
        value: Value to set.
    """
    context = _make_created_context(Backend.OPENUSD)
    context.set_parameter("stage", name, value)
    stored = context.get_parameter("stage", name)
    assert isinstance(stored, float)
    assert stored == pytest.approx(value)


def test_parameters() -> None:
    """Verify the up axis parameter and parameter failures."""
    context = _make_created_context(Backend.OPENUSD)
    context.set_parameter("stage", "up-axis", "z")
    assert context.get_parameter("stage", "up-axis") == "Z"
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_parameter("stage", "up-axis", "X")
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_parameter("stage", "unknown", 1.0)

    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_parameter("stage", "meters-per-unit", True)
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_parameter("physics", "meters-per-unit", 1.0)
    with _raises(StatusCode.NOT_FOUND):
        context.get_parameter("stage", "unknown")
    with _raises(StatusCode.NOT_FOUND):
        context.get_parameter("physics", "meters-per-unit")
    with _raises(StatusCode.NOT_SUPPORTED):
        _make_created_context(Backend.OVSTAGE).get_parameter("stage", "up-axis")


# Root layer metadata of a simulation stage, and stages that depart from it in one field, or author none of it.
_CONVENTION = 'upAxis = "Z"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1'
_DEPARTING_STAGES = {
    "y-up": 'upAxis = "Y"\n    metersPerUnit = 1\n    kilogramsPerUnit = 1',
    "centimeters": 'upAxis = "Z"\n    metersPerUnit = 0.01\n    kilogramsPerUnit = 1',
    "grams": 'upAxis = "Z"\n    metersPerUnit = 1\n    kilogramsPerUnit = 0.001',
    "unauthored": "",
}


def _stage_text(metadata: str) -> str:
    """Return USD text with the given root layer metadata and one prim.

    Args:
        metadata: Root layer metadata fields, one per line.

    Returns:
        The USD text.
    """
    return f'#usda 1.0\n(\n    {metadata}\n)\ndef Xform "World"\n{{\n}}\n'


@pytest.mark.parametrize("backend", BACKENDS)
@pytest.mark.parametrize(
    ("name", "value"),
    [("up-axis", "Y"), ("meters-per-unit", 0.01), ("meters-per-unit", 1.00001), ("kilograms-per-unit", 2)],
)
def test_parameters_refuse_other_than_the_stage_convention(backend: Backend, name: str, value: str | float) -> None:
    """Verify the up-axis and unit parameters accept only the simulation stage convention, on either backend.

    Args:
        backend: USD runtime under test.
        name: Parameter name.
        value: Value outside the convention.
    """
    context = _make_created_context(backend)
    with pytest.raises(StatusError) as raised:
        context.set_parameter("stage", name, value)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    required = {"up-axis": '"Z" (simulation stages are Z-up)', "meters-per-unit": "1 (simulation stages are in meters)"}
    got = f'"{value}"' if isinstance(value, str) else f"{value}"
    expected = f"Parameter '{name}' must be {required.get(name, '1 (simulation stages are in kilograms)')}; got {got}"
    assert expected in str(raised.value)


def test_unit_parameters_accept_values_within_the_tolerance() -> None:
    """Verify the unit parameters accept values within 1e-6 of 1 as stored, and OVStage still authors no parameter."""
    context = _make_created_context(Backend.OPENUSD)
    context.set_parameter("stage", "meters-per-unit", 1.0000005)
    context.set_parameter("stage", "kilograms-per-unit", 0.9999995)
    assert context.get_parameter("stage", "meters-per-unit") == pytest.approx(1.0)
    # Units are stored in single precision, so a value within 1e-6 that stores outside it is refused, and the stage
    # keeps a value that an OVStage stage accepts.
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.set_parameter("stage", "meters-per-unit", 0.99999901)
    make_usd_context(Backend.OVSTAGE).create_from_string(context.export_to_string())
    with _raises(StatusCode.NOT_SUPPORTED):
        _make_created_context(Backend.OVSTAGE).set_parameter("stage", "up-axis", "Z")


@pytest.mark.parametrize("backend", BACKENDS)
def test_empty_create_authors_the_stage_convention(backend: Backend) -> None:
    """Verify an empty stage is Z-up in meters and kilograms on either backend, and OVStage holds it on the root prim.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    if backend == Backend.OPENUSD:
        assert context.get_parameter("stage", "up-axis") == "Z"
        assert context.get_parameter("stage", "meters-per-unit") == 1.0
        assert context.get_parameter("stage", "kilograms-per-unit") == 1.0
        return
    assert context.read("/", "usd-metadata:upAxis") == ["Z"]
    for field in ("metersPerUnit", "kilogramsPerUnit"):
        assert context.read("/", "usd-metadata:" + field).numpy().tolist() == [[1.0]]
    attached = make_usd_context(Backend.OVSTAGE)
    attached.attach(context.stage_id)
    assert attached.stage_id == context.stage_id


@pytest.mark.parametrize("departure", sorted(_DEPARTING_STAGES))
def test_ovstage_create_refuses_stages_outside_the_convention(
    departure: str, tmp_path: pathlib.Path, capfd: pytest.CaptureFixture[str]
) -> None:
    """Verify OVStage refuses a file or USD text whose own metadata departs from the convention, and stays uncreated.

    The refusal is logged. OpenUSD opens the same stage, and the referenced layers of a stage that follows the
    convention are not checked.

    Args:
        departure: Key of the departing metadata in ``_DEPARTING_STAGES``.
        tmp_path: Temporary directory for the stage file.
        capfd: Captures the error log.
    """
    text = _stage_text(_DEPARTING_STAGES[departure])
    source = tmp_path / "stage.usda"
    source.write_text(text)
    context = make_usd_context(Backend.OVSTAGE)
    for create in (lambda: context.create_from_string(text), lambda: context.create(str(source))):
        with pytest.raises(StatusError) as raised:
            create()
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
        found, required = str(raised.value).split(", and simulation stages require ")
        assert required.startswith('upAxis = "Z", metersPerUnit = 1, kilogramsPerUnit = 1')
        expected = {
            "y-up": ('upAxis = "Y"', 'Author upAxis = "Z" in'),
            "centimeters": ("metersPerUnit = 0.01", "Author metersPerUnit = 1 in"),
            "grams": ("kilogramsPerUnit = 0.001", "Author kilogramsPerUnit = 1 in"),
            # OVStage reads unauthored metadata as USD's fallbacks.
            "unauthored": ('upAxis = "Y", metersPerUnit = 0.01', 'Author upAxis = "Z", metersPerUnit = 1 in'),
        }[departure]
        assert expected[0] in found
        assert expected[1] in required
        assert context.stage_id == -1
        logged = capfd.readouterr()
        assert "[Error] [isaacsim.usd.ovstage]" in logged.out + logged.err
        assert found in logged.out + logged.err

    authoring = make_usd_context(Backend.OPENUSD)
    authoring.create(str(source))
    assert authoring.read("/World", "usd-prim-type") == ["Xform"]

    # The convention is the stage's own metadata: a referenced layer that departs from it is not checked.
    context.create_from_string(
        f'#usda 1.0\n(\n    {_CONVENTION}\n)\ndef Xform "World" (\n    references = @{source.as_posix()}@</World>\n)\n{{\n}}\n'
    )
    assert context.read("/World", "usd-prim-type") == ["Xform"]


@pytest.mark.parametrize(("value", "accepted"), [(1.0000009, True), (0.9999991, True), (1.000002, False)])
def test_ovstage_create_compares_units_within_a_tolerance(value: float, accepted: bool) -> None:
    """Verify OVStage accepts metersPerUnit and kilogramsPerUnit within 1e-6 of 1.

    Args:
        value: Unit value to author in both fields.
        accepted: Whether the stage follows the convention.
    """
    text = _stage_text(f'upAxis = "Z"\n    metersPerUnit = {value}\n    kilogramsPerUnit = {value}')
    context = make_usd_context(Backend.OVSTAGE)
    if accepted:
        context.create_from_string(text)
        assert context.stage_id != -1
        return
    with _raises(StatusCode.INVALID_ARGUMENT):
        context.create_from_string(text)


def test_ovstage_attach_refuses_stages_outside_the_convention() -> None:
    """Verify OVStage attach refuses a stage whose root metadata departs from the convention, or lacks it."""
    owner = _make_created_context(Backend.OVSTAGE)
    owner.write("/", "usd-metadata:upAxis", ["Y"])
    attached = make_usd_context(Backend.OVSTAGE)
    with pytest.raises(StatusError) as raised:
        attached.attach(owner.stage_id)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    assert 'it has upAxis = "Y", metersPerUnit = 1, kilogramsPerUnit = 1' in str(raised.value)
    assert attached.stage_id == -1

    # Without the axis, a native stage reads as unauthored, and the remedy is the native one.
    owner.remove_prim_attribute("/", "usd-metadata:upAxis")
    with pytest.raises(StatusError) as raised:
        attached.attach(owner.stage_id)
    assert "it has upAxis unauthored, metersPerUnit = 1, kilogramsPerUnit = 1" in str(raised.value)
    assert (
        "Create the stage with createSimulationStage() in C++ or make_usd_context(Backend.OVSTAGE).create() without "
        'a source in Python, or write "Z" to usd-metadata:upAxis on its root prim.'
    ) in str(raised.value)
    assert attached.stage_id == -1

    # An unauthored kilogramsPerUnit reads as its fallback, 1, so a stage without it is attached.
    owner.write("/", "usd-metadata:upAxis", ["Z"])
    owner.remove_prim_attribute("/", "usd-metadata:kilogramsPerUnit")
    attached.attach(owner.stage_id)
    assert attached.stage_id == owner.stage_id
    attached.close()

    # A kilogramsPerUnit that the root prim holds but that is not one number is unreadable, not unauthored: refused.
    owner.write("/", "usd-metadata:kilogramsPerUnit", ["heavy"])
    with pytest.raises(StatusError) as raised:
        attached.attach(owner.stage_id)
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    assert (
        "kilogramsPerUnit unreadable (its root prim attribute usd-metadata:kilogramsPerUnit does not hold one number)"
    ) in str(raised.value)
    assert "or write 1 to usd-metadata:kilogramsPerUnit on its root prim." in str(raised.value)
    assert attached.stage_id == -1

    # An OpenUSD stage is attached whatever its metadata.
    authoring = make_usd_context(Backend.OPENUSD)
    authoring.create_from_string(_stage_text(_DEPARTING_STAGES["y-up"]))
    make_usd_context(Backend.OPENUSD).attach(authoring.stage_id)


@pytest.mark.parametrize("backend", BACKENDS)
def test_queries_discover_imported_render_products_and_vars(backend: Backend) -> None:
    """Select rendering prims directly, including products omitted by OVStage's child hierarchy.

    Args:
        backend: USD runtime under test.
    """
    from isaacsim.common.interfaces import Query

    context = make_usd_context(backend)
    try:
        context.create_from_string(SIMULATION_STAGE_HEADER + """def Camera "Camera" {}
def Scope "Render" {
    def RenderProduct "Product" {
        rel camera = </Camera>
        rel orderedVars = [</Outputs/Color>]
        int2 resolution = (64, 48)
    }
}
def Scope "Outputs" {
    def RenderVar "Color" {
        string sourceName = "LdrColor"
    }
}
""")
        products = Query().in_("usd-prim-type", ["RenderProduct"])
        assert context.read(products, "usd-path") == ["/Render/Product"]
        assert context.read(products, "usd-prim-type") == ["RenderProduct"]
        variables = Query().in_("usd-prim-type", ["RenderVar"])
        assert context.read(variables, "usd-path") == ["/Outputs/Color"]
        assert context.read(variables, "sourceName") == ["LdrColor"]
        assert set(context.read(Query().in_("usd-prim-type", ["RenderProduct", "RenderVar"]), "usd-path")) == {
            "/Render/Product",
            "/Outputs/Color",
        }
        assert context.read(Query().in_("usd-prim-type", ["Render"]), "usd-path") == []
        assert context.read(Query().in_("usd-prim-type", []), "usd-path") == []
        assert context.read(products.prefix("usd-path", "/Outputs"), "usd-path") == []
        assert set(context.read(Query().contains("usd-prim-type", "Render"), "usd-path")) == {
            "/Render/Product",
            "/Outputs/Color",
        }
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_reusable_query_selection(backend: Backend) -> None:
    """Exercise Query and path convenience inputs against current authoring content.

    Args:
        backend: USD runtime under test.
    """
    from isaacsim.common.interfaces import PrimPaths, Query

    context = _make_created_context(backend)
    try:
        context.define_prim(["/A", "/B"], "Xform")
        for selection in ("/A", ["/A"], PrimPaths(["/A"]), Query("/A")):
            assert context.read(selection, "usd-prim-type") == ["Xform"]
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.read(PrimPaths(["/missing"]), "usd-path")
        ordered = PrimPaths(["/B", "/A", "/B"])
        assert context.read(ordered, "usd-path") == ["/B", "/A", "/B"]
        assert context.read(PrimPaths([]), "usd-path") == []
        assert set(context.read(Query(), "usd-path")) == {"/A", "/B"}
        query = Query().prefix("usd-path", "/A")
        assert context.read(query, "usd-path") == ["/A"]
        context.define_prim("/Another", "Cube")
        assert set(context.read(query, "usd-path")) == {"/A", "/Another"}
        assert context.read(Query().contains("usd-prim-type", "Cube"), "usd-path") == ["/Another"]
        assert set(context.read(Query().contains("usd-prim-type-hierarchy", "Xformable"), "usd-path")) == {
            "/A",
            "/B",
            "/Another",
        }
        context.create_prim_attribute("/A", "empty", "float")
        # A declared attribute has no value until its first write.
        assert context.read(Query().has("empty"), "usd-path") == []
        context.write("/A", "empty", np.array([0.0], dtype=np.float32))
        assert context.read(Query().has("empty"), "usd-path") == ["/A"]
        with _raises(StatusCode.NOT_SUPPORTED):
            context.write(query, "empty", np.array([1.0], dtype=np.float32))
        for unsupported in (
            Query().lt("empty", 1),
            Query().has("empty").negate(),
            Query().prefix("empty", "0"),
        ):
            with _raises(StatusCode.NOT_SUPPORTED):
                context.read(unsupported, "usd-path")
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.read(Query().has(""), "usd-path")
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_relationship_targets(backend: Backend) -> None:
    """Author, replace, and clear ordered targets independently on each prim.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    try:
        context.define_prim(["/ProductA", "/ProductB"], "RenderProduct")
        paths = ["/ProductA", "/ProductB"]
        assert context.get_prim_relationship_targets(paths, "orderedVars") == [[], []]
        targets = [["/Vars/Depth", "/Vars/Color"], ["/Vars/Color"]]
        context.set_prim_relationship_targets(paths, "orderedVars", targets)
        assert context.get_prim_relationship_targets(paths, "orderedVars") == targets
        assert context.get_prim_relationship_targets(paths[::-1], "orderedVars") == targets[::-1]
        context.set_prim_relationship_targets([paths[0]], "orderedVars", [["/Vars/Color", "/Vars/Depth"]])
        assert context.get_prim_relationship_targets(paths, "orderedVars") == [
            targets[0][::-1],
            targets[1],
        ]
        context.set_prim_relationship_targets([paths[0]], "orderedVars", [[]])
        assert context.get_prim_relationship_targets(paths, "orderedVars") == [
            [],
            targets[1],
        ]
        context.set_prim_relationship_targets(paths, "camera", [["/CameraA"], ["/CameraB"]])
        assert context.get_prim_relationship_targets(paths, "camera") == [
            ["/CameraA"],
            ["/CameraB"],
        ]
        # Read and write a namespaced relationship, including a forward reference.
        context.set_prim_relationship_targets([paths[0]], "custom:target", [["/FuturePrim"]])
        assert context.get_prim_relationship_targets([paths[0]], "custom:target") == [["/FuturePrim"]]
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_property_metadata(backend: Backend) -> None:
    """Author per-prim and broadcast property metadata, and reject invalid values.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    try:
        paths = ["/MeshA", "/MeshB"]
        context.define_prim(paths, "Mesh")
        context.create_prim_attribute(paths, "normals", "normal3f[]")
        context.set_prim_property_metadata(paths, "normals", "interpolation", ["vertex", "faceVarying"])
        assert context.get_prim_property_metadata(paths[::-1], "normals", "interpolation") == ["faceVarying", "vertex"]
        context.set_prim_property_metadata(paths, "normals", "interpolation", "constant")
        assert context.get_prim_property_metadata(paths, "normals", "interpolation") == ["constant", "constant"]
        # numeric and token array fields are given and returned like attribute values
        context.set_prim_property_metadata(paths, "normals", "elementSize", np.array([3], dtype=np.int32))
        assert context.get_prim_property_metadata(paths, "normals", "elementSize").numpy().ravel().tolist() == [3, 3]
        # a scalar applies to every prim, converted to the field's type
        context.set_prim_property_metadata(paths, "normals", "elementSize", 4)
        assert context.get_prim_property_metadata(paths, "normals", "elementSize").numpy().ravel().tolist() == [4, 4]
        context.set_prim_property_metadata(paths, "normals", "allowedTokens", [["low", "high"], ["high"]])
        assert context.get_prim_property_metadata(paths, "normals", "allowedTokens") == [["low", "high"], ["high"]]
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.set_prim_property_metadata(paths, "normals", "interpolation", ["vertex", "vertex", "vertex"])
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.set_prim_property_metadata(paths, "normals", "interpolation", np.zeros(2, dtype=np.float32))
        with _raises(StatusCode.NOT_FOUND):
            context.get_prim_property_metadata(paths, "missing", "interpolation")
    finally:
        context.close()


@pytest.fixture(scope="module")
def weights_metadata_key(tmp_path_factory: pytest.TempPathFactory) -> str:
    """Register a ``float[]`` metadata field of attributes, which no field that OpenUSD registers holds.

    Args:
        tmp_path_factory: Factory of the directory that holds the plugin manifest.

    Returns:
        The field's key.
    """
    from pxr import Plug

    directory = tmp_path_factory.mktemp("metadata")
    manifest = {
        "Plugins": [
            {
                "Info": {"SdfMetadata": {"isaacsimTestWeights": {"appliesTo": ["attributes"], "type": "float[]"}}},
                "Name": "isaacsimTestMetadata",
                "ResourcePath": ".",
                "Root": ".",
                "Type": "resource",
            }
        ]
    }
    (directory / "plugInfo.json").write_text(json.dumps(manifest))
    Plug.Registry().RegisterPlugins(str(directory))
    return "isaacsimTestWeights"


@pytest.mark.parametrize("backend", BACKENDS)
def test_reads_refuse_arrays_of_different_lengths(
    backend: Backend, weights_metadata_key: str, tmp_path: pathlib.Path
) -> None:
    """Refuse attribute and metadata arrays of different lengths with the same details on either backend.

    Args:
        backend: USD runtime under test.
        weights_metadata_key: Key of a registered ``float[]`` metadata field.
        tmp_path: Temporary directory for the stage file.
    """
    stage = tmp_path / "uneven.usda"
    stage.write_text(
        SIMULATION_STAGE_HEADER + 'def Mesh "A" {\n    point3f[] points = [(1, 2, 3), (4, 5, 6)]\n}\n'
        'def Mesh "B" {\n    point3f[] points = [(7, 8, 9)]\n}\n'
        'def Mesh "C" {\n    point3f[] points = [(10, 11, 12), (13, 14, 15)]\n}\n'
    )
    context = make_usd_context(backend)
    context.create(str(stage))
    try:
        for paths in (["/A", "/B"], ["/B", "/A"]):
            with pytest.raises(StatusError) as raised:
                context.read(paths, "points")
            assert raised.value.code == StatusCode.INVALID_ARGUMENT
            assert raised.value.details == {"attribute": "points", "incompatible_rows": True}
        assert context.read(["/A", "/C"], "points").numpy().shape == (2, 2, 3)

        weights = {"/A": [0.25, 0.75], "/B": [0.5, 0.25, 0.25], "/C": [0.5, 0.5]}
        for path, values in weights.items():
            context.set_prim_property_metadata([path], "points", weights_metadata_key, np.array([values], np.float32))
        with pytest.raises(StatusError) as raised:
            context.get_prim_property_metadata(["/A", "/B"], "points", weights_metadata_key)
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
        assert raised.value.details == {"attribute": "points", "incompatible_rows": True}
        assert weights_metadata_key in str(raised.value)
        read = context.get_prim_property_metadata(["/C", "/A"], "points", weights_metadata_key)
        assert read.numpy().reshape(-1).tolist() == [0.5, 0.5, 0.25, 0.75]
    finally:
        context.close()


@pytest.mark.parametrize("targets", [["relative"], ["/"], ["/Prim.attribute"], ["/A", "/A"], ["/A B"]])
def test_openusd_relationship_targets_reject_invalid_paths(targets: list[str]) -> None:
    """Validate OpenUSD names and targets before replacing the existing relationship.

    Args:
        targets: Invalid target list.
    """
    context = _make_created_context(Backend.OPENUSD)
    try:
        context.define_prim("/Product", "RenderProduct")
        context.set_prim_relationship_targets(["/Product"], "camera", [["/Camera"]])
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.set_prim_relationship_targets(["/Product"], "camera", [targets])
        assert context.get_prim_relationship_targets(["/Product"], "camera") == [["/Camera"]]
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.set_prim_relationship_targets(["/Product"], "bad name", [[]])
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_relationship_targets_reject_invalid_requests(backend: Backend) -> None:
    """Reject wrong row counts and missing prims independently of backend target validation.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    try:
        context.define_prim("/Product", "RenderProduct")
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.set_prim_relationship_targets(["/Product"], "camera", [])
        with _raises(StatusCode.NOT_FOUND):
            context.get_prim_relationship_targets(["/Missing"], "camera")
        with _raises(StatusCode.NOT_FOUND):
            context.set_prim_relationship_targets(["/Missing"], "camera", [[]])
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_relationship_targets_accept_unicode(backend: Backend) -> None:
    """Accept Unicode identifiers in relationship names and forward target paths.

    Args:
        backend: USD runtime under test.
    """
    context = _make_created_context(backend)
    try:
        context.define_prim("/Product", "RenderProduct")
        targets = [["/相机", "/世界/カメラ"]]
        for relationship in ("camera", "关系:目标"):
            context.set_prim_relationship_targets(["/Product"], relationship, targets)
            assert context.get_prim_relationship_targets(["/Product"], relationship) == targets
    finally:
        context.close()


@pytest.mark.parametrize(
    ("first_type", "second_type", "values"),
    [
        ("token", "string", ["new_a", "new_b"]),
        ("float", "int", np.array([[3], [4]], dtype=np.float32)),
        ("float", "float[]", np.array([[3], [4]], dtype=np.float32)),
        ("point3f", "vector3f", np.ones((2, 3), dtype=np.float32)),
    ],
)
def test_ovstage_rejects_incompatible_attribute_batches(
    first_type: str,
    second_type: str,
    values: list[str] | np.ndarray,
) -> None:
    """Reject mixed storage before changing any value, regardless of selection order.

    Args:
        first_type: USD storage type on the first prim.
        second_type: Incompatible USD storage type on the second prim.
        values: Proposed replacement values.
    """
    context = _make_created_context(Backend.OVSTAGE)
    try:
        paths = ["/A", "/B"]
        context.define_prim(paths, "Xform")
        context.create_prim_attribute(["/A"], "value", first_type)
        context.create_prim_attribute(["/B"], "value", second_type)
        for selection in (paths, paths[::-1]):
            with _raises(StatusCode.INVALID_ARGUMENT):
                context.write(selection, "value", values)
            # The declared attributes still have no value.
            for path in paths:
                with _raises(StatusCode.INVALID_ARGUMENT):
                    context.read([path], "value")
        # Stored values of incompatible types are refused the same way, and keep their values.
        initial = {
            "token": ["a"],
            "string": ["b"],
            "float": np.array([[1]], dtype=np.float32),
            "int": np.array([[2]], dtype=np.int32),
            "float[]": np.array([[1, 2]], dtype=np.float32),
            "point3f": np.zeros((1, 3), dtype=np.float32),
            "vector3f": np.full((1, 3), 2, dtype=np.float32),
        }
        for path, type_name in zip(paths, (first_type, second_type), strict=True):
            context.write([path], "value", initial[type_name])
        before = [context.read([path], "value") for path in paths]
        for selection in (paths, paths[::-1]):
            with _raises(StatusCode.INVALID_ARGUMENT):
                context.write(selection, "value", values)
            for path, expected in zip(paths, before, strict=True):
                actual = context.read([path], "value")
                if isinstance(expected, list):
                    assert actual == expected
                else:
                    np.testing.assert_array_equal(actual.numpy(), expected.numpy())
        context.create_prim_attribute(["/A"], "value", first_type)
        context.create_prim_attribute(["/B"], "value", second_type)
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_relationship_targets_wrap_existing(backend: Backend) -> None:
    """Read targets imported from USD and replace them without creating attributes.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    try:
        context.create_from_string(SIMULATION_STAGE_HEADER + """        def RenderProduct "Product" {
            rel camera = </Camera>
            rel orderedVars = [</Vars/Color>, </Vars/Depth>]
            string existingAttribute = "keep"
        }
        """)
        assert context.get_prim_relationship_targets(["/Product"], "camera") == [["/Camera"]]
        assert context.get_prim_relationship_targets(["/Product"], "orderedVars") == [["/Vars/Color", "/Vars/Depth"]]
        context.set_prim_relationship_targets(["/Product"], "orderedVars", [[]])
        assert context.get_prim_relationship_targets(["/Product"], "orderedVars") == [[]]
        with _raises(StatusCode.INVALID_ARGUMENT):
            context.set_prim_relationship_targets(["/Product"], "existingAttribute", [["/Target"]])
        assert context.read(["/Product"], "existingAttribute") == ["keep"]
    finally:
        context.close()


@pytest.mark.parametrize("backend", BACKENDS)
def test_render_tokens_keep_their_types(backend: Backend) -> None:
    """Read token defaults and preserve token semantics when writing strings.

    Args:
        backend: USD runtime under test.
    """
    context = make_usd_context(backend)
    try:
        context.create_from_string(SIMULATION_STAGE_HEADER + """        def RenderVar "Color" {
            token dataType = "color3f"
            token sourceType = "raw"
            string sourceName = "LdrColor"
        }
        """)
        assert context.read(["/Color"], "dataType") == ["color3f"]
        assert context.read(["/Color"], "sourceType") == ["raw"]
        assert context.read(["/Color"], "sourceName") == ["LdrColor"]
        context.write(["/Color"], "dataType", ["float"])
        context.write(["/Color"], "sourceType", ["primvar"])
        context.write(["/Color"], "sourceName", ["depth"])
        assert context.read(["/Color"], "dataType") == ["float"]
        assert context.read(["/Color"], "sourceType") == ["primvar"]
        assert context.read(["/Color"], "sourceName") == ["depth"]
        # Re-creating with the declared type is idempotent only if the storage type survived.
        context.create_prim_attribute(["/Color"], "dataType", "token")
    finally:
        context.close()


def test_ovstage_is_a_uses_population_and_direct_authoring_fallback() -> None:
    """Resolve populated external types and directly authored built-in sensor types."""
    context = make_usd_context(Backend.OVSTAGE)
    context.create_from_string(
        SIMULATION_STAGE_HEADER + 'def OmniNuRecFieldAsset "Field" {}\ndef OmniLidar "Lidar" {}\n'
    )
    context.define_prim("/DirectLidar", "OmniLidar")
    context.define_prim("/DirectField", "OmniNuRecFieldAsset")
    paths = ["/Field", "/Lidar", "/DirectLidar", "/DirectField"]
    assert context.is_a(paths, "Xformable") == [True, True, True, False]
    assert context.is_a(paths, "OmniLidar") == [False, True, True, False]
    assert context.is_a(paths, "OmniNuRecFieldAsset") == [True, False, False, True]
    assert context.is_a(paths, "Gprim") == [False, False, False, False]
    assert context.is_a(paths, "UsdGeomXformable") == [False, False, False, False]
    context.close()


def test_ovstage_api_hierarchy_is_not_supported() -> None:
    """Reject API hierarchy predicates even on an empty OVStage stage."""
    from isaacsim.common.interfaces import Query

    context = _make_created_context(Backend.OVSTAGE)
    try:
        for query in (
            Query().has("usd-schemas-hierarchy"),
            Query().contains("usd-schemas-hierarchy", "PhysicsDriveAPI"),
        ):
            with _raises(StatusCode.NOT_SUPPORTED):
                context.read(query, "usd-path")
    finally:
        context.close()
