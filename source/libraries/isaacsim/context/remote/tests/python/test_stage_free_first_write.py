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

"""Stage-free writes from typed prim wrappers against a running simulation host."""

from __future__ import annotations

from collections.abc import Callable, Iterator
from contextlib import contextmanager
from threading import Thread
from typing import Any, NamedTuple

import numpy as np
import pytest
from isaacsim.client.prims import Camera, Xform
from isaacsim.client.prims.lights import DomeLight, SphereLight
from isaacsim.client.prims.meshes import Mesh, Points, TetMesh
from isaacsim.client.prims.physics import RigidBody
from isaacsim.client.prims.render import RenderProduct, RenderVar
from isaacsim.client.prims.shapes import Capsule, Cone, Cube, Cylinder, Plane, Sphere
from isaacsim.context.local import make_local_context
from isaacsim.context.remote import RemoteContext, StatusCode, StatusError, make_remote_context
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, Simulation, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import GrpcConnection, GrpcConnectionConfig, GrpcListener, GrpcListenerConfig
from isaacsim_test import SIMULATION_STAGE_HEADER, read_stored_column


class _Write(NamedTuple):
    wrapper: type
    method: str
    args: tuple[Any, ...]
    properties: tuple[tuple[str, list[Any]], ...]
    authored: str = ""


def _array(values: Any, dtype: Any = np.float64) -> np.ndarray:
    return np.array(values, dtype=dtype)


def _unit(values: list[Any]) -> list[Any]:
    """Values of a one-component type as host code reads them: with a unit component axis, ``[2.5]`` as ``[[2.5]]``."""
    return np.expand_dims(np.asarray(values), -1).tolist()


def _extent(half_x: float, half_y: float, half_z: float) -> tuple[str, list[Any]]:
    return "extent", [[[-half_x, -half_y, -half_z], [half_x, half_y, half_z]]]


class _SeededScene(NamedTuple):
    usda: str
    attribute: str
    values: np.ndarray


_TICK_NS = 10_000_000
_RGB = [0.8, 0.2, 0.1]
_XYZ = [[1, 2, 3], [4, 5, 6], [1, 4, 1]]
_TRIANGLE = [0, 1, 2]
_CASES = (
    _Write(Xform, "set_visibilities", ([False],), (("visibility", ["invisible"]),)),
    _Write(Cube, "set_display_colors", (_array(_RGB),), (("primvars:displayColor", [[_RGB]]),)),
    _Write(Cube, "set_sizes", (_array([2.5]),), (("size", _unit([2.5])), _extent(1.25, 1.25, 1.25))),
    _Write(Sphere, "set_radii", (_array([2.5]),), (("radius", _unit([2.5])), _extent(2.5, 2.5, 2.5))),
    _Write(Capsule, "set_radii", (_array([2.5]),), (("radius", _unit([2.5])), _extent(2.5, 2.5, 3))),
    _Write(Capsule, "set_heights", (_array([3.5]),), (("height", _unit([3.5])), _extent(0.5, 0.5, 2.25))),
    _Write(Capsule, "set_axes", (["X"],), (("axis", ["X"]), _extent(1, 0.5, 0.5))),
    _Write(Cylinder, "set_radii", (_array([2.5]),), (("radius", _unit([2.5])), _extent(2.5, 2.5, 1))),
    _Write(Cylinder, "set_heights", (_array([3.5]),), (("height", _unit([3.5])), _extent(1, 1, 1.75))),
    _Write(
        Cylinder,
        "set_axes",
        (["X"],),
        (("axis", ["X"]), _extent(2, 1, 1)),
        authored="double height = 4",
    ),
    _Write(Cone, "set_radii", (_array([2.5]),), (("radius", _unit([2.5])), _extent(2.5, 2.5, 1))),
    _Write(Cone, "set_heights", (_array([3.5]),), (("height", _unit([3.5])), _extent(1, 1, 1.75))),
    _Write(
        Cone,
        "set_axes",
        (["X"],),
        (("axis", ["X"]), _extent(2, 1, 1)),
        authored="double height = 4",
    ),
    _Write(Plane, "set_widths", (_array([2.5]),), (("width", _unit([2.5])), _extent(1.25, 1, 0))),
    _Write(Plane, "set_lengths", (_array([3.5]),), (("length", _unit([3.5])), _extent(1, 1.75, 0))),
    _Write(Plane, "set_axes", (["X"],), (("axis", ["X"]), _extent(0, 1, 1))),
    _Write(Mesh, "set_display_colors", (_array(_RGB),), (("primvars:displayColor", [[_RGB]]),)),
    _Write(Mesh, "set_normals", ([_array(_XYZ)],), (("normals", [_XYZ]),)),
    _Write(
        Mesh,
        "set_face_specifications",
        ([_array(_TRIANGLE, np.int32)], [_array([3], np.int32)]),
        (("faceVertexIndices", _unit([_TRIANGLE])), ("faceVertexCounts", _unit([[3]]))),
    ),
    _Write(Points, "set_display_colors", (_array(_RGB),), (("primvars:displayColor", [[_RGB]]),)),
    _Write(Points, "set_normals", ([_array(_XYZ)],), (("normals", [_XYZ]),)),
    _Write(
        Mesh,
        "set_crease_specifications",
        ([_array(_TRIANGLE, np.int32)], [_array([3], np.int32)], [_array([0.4])]),
        (("creaseIndices", _unit([_TRIANGLE])), ("creaseLengths", _unit([[3]])), ("creaseSharpnesses", _unit([[0.4]]))),
    ),
    _Write(
        Mesh,
        "set_corner_specifications",
        ([_array([0], np.int32)], [_array([0.5])]),
        (("cornerIndices", _unit([[0]])), ("cornerSharpnesses", _unit([[0.5]]))),
    ),
    _Write(
        Mesh,
        "set_subdivision_specifications",
        (["loop"], ["edgeOnly"], ["smooth"]),
        (
            ("subdivisionScheme", ["loop"]),
            ("interpolateBoundary", ["edgeOnly"]),
            ("triangleSubdivisionRule", ["smooth"]),
        ),
    ),
    _Write(Points, "set_ids", ([_array([1, 2, 3], np.int64)],), (("ids", _unit([[1, 2, 3]])),)),
    _Write(
        TetMesh,
        "set_tet_vertex_indices",
        ([_array([[0, 1, 2, 3]], np.int32)],),
        (
            ("tetVertexIndices", [[[0, 1, 2, 3]]]),
            ("surfaceFaceVertexIndices", [[[0, 1, 3], [0, 2, 1], [0, 3, 2], [1, 2, 3]]]),
        ),
    ),
    _Write(Camera, "set_stereo_roles", (["left"],), (("stereoRole", ["left"]),)),
    _Write(Camera, "set_projections", (["orthographic"],), (("projection", ["orthographic"]),)),
    _Write(Camera, "set_clipping_ranges", (_array([1]), _array([10])), (("clippingRange", [[1, 10]]),)),
    _Write(Camera, "set_focal_lengths", (_array([40]),), (("focalLength", _unit([400])),)),
    _Write(Camera, "set_focus_distances", (_array([25]),), (("focusDistance", _unit([25])),)),
    _Write(
        Camera,
        "set_apertures",
        (_array([8]), _array([12])),
        (("horizontalAperture", _unit([80])), ("verticalAperture", _unit([120]))),
    ),
    _Write(
        Camera,
        "set_aperture_offsets",
        (_array([2]), _array([3])),
        (("horizontalApertureOffset", _unit([20])), ("verticalApertureOffset", _unit([30]))),
    ),
    _Write(
        Camera,
        "set_shutter_times",
        (_array([-0.25]), _array([0.5])),
        (("shutter:open", _unit([-0.25])), ("shutter:close", _unit([0.5]))),
    ),
    _Write(Camera, "set_fstops", (_array([2.5]),), (("fStop", _unit([2.5])),)),
    _Write(SphereLight, "set_colors", (_array([_RGB]),), (("inputs:color", [_RGB]),)),
    _Write(SphereLight, "set_intensities", (_array([2.5]),), (("inputs:intensity", _unit([2.5])),)),
    _Write(SphereLight, "set_exposures", (_array([2.5]),), (("inputs:exposure", _unit([2.5])),)),
    _Write(
        SphereLight,
        "set_multipliers",
        (_array([0.5]), _array([0.25])),
        (("inputs:diffuse", _unit([0.5])), ("inputs:specular", _unit([0.25]))),
    ),
    _Write(
        SphereLight,
        "set_enabled_color_temperatures",
        (_array([True], np.bool_),),
        (("inputs:enableColorTemperature", _unit([True])),),
    ),
    _Write(SphereLight, "set_color_temperatures", (_array([4500]),), (("inputs:colorTemperature", _unit([4500])),)),
    _Write(
        SphereLight, "set_enabled_normalizations", (_array([True], np.bool_),), (("inputs:normalize", _unit([True])),)
    ),
    _Write(DomeLight, "set_guide_radii", (_array([2.5]),), (("guideRadius", _unit([2.5])),)),
    _Write(DomeLight, "set_texture_formats", (["latlong"],), (("inputs:texture:format", ["latlong"]),)),
    _Write(DomeLight, "set_texture_files", (["/tmp/test.hdr"],), (("inputs:texture:file", ["/tmp/test.hdr"]),)),
)


@contextmanager
def _serve(
    definition: str | _SeededScene | Callable[[UsdContext], None],
) -> Iterator[tuple[RemoteContext, Simulation, UsdContext]]:
    """Serve a scene from a stepped host, through the host's context, over loopback gRPC.

    Args:
        definition: The scene's USDA, a USDA with a value a participant publishes at the first step, or a callable
            that defines the scene on the host's stage.

    Yields:
        A stage-free context of the host's simulation, the host, and the host's stage.
    """
    seed = definition if isinstance(definition, _SeededScene) else None
    stage = make_usd_context(Backend.OVSTAGE)
    if callable(definition):
        stage.create()
        definition(stage)
    else:
        usda = seed.usda if seed is not None else definition
        stage.create_from_string(SIMULATION_STAGE_HEADER + f"{usda}\n")
    # The server serves the host's run through the host's context over its stage, closed after the host.
    hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
    try:
        with make_simulation(stage.stage_id) as host:
            host.create()
            host.attach_participant("clock", position=1, initialization=seed is not None)
            clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))

            def drive_clock() -> None:
                if seed is not None and clock.step():
                    clock.write("/Subject", seed.attribute, seed.values)
                while clock.step():
                    pass

            worker = Thread(target=drive_clock)
            worker.start()
            try:
                listener = GrpcListener.create(GrpcListenerConfig())
                with SimulationServer.start(host, hosted, SimulationServerConfig("first-write", [listener])):
                    connection = GrpcConnection.create(GrpcConnectionConfig(f"127.0.0.1:{listener.port}"))
                    context = make_remote_context(connection, "first-write", stage_free=True)
                    try:
                        host.step(_TICK_NS)
                        yield context, host, stage
                    finally:
                        context.close()
            finally:
                host.stop()
                worker.join()
    finally:
        hosted.close()
        stage.close()


@pytest.fixture
def scene(request: pytest.FixtureRequest) -> Iterator[tuple[RemoteContext, Simulation]]:
    """Serve the supplied scene from a stepped host, through the host's context, over loopback gRPC."""
    with _serve(request.param) as (context, host, _):
        yield context, host


@pytest.fixture
def scene_and_stage(request: pytest.FixtureRequest) -> Iterator[tuple[RemoteContext, Simulation, UsdContext]]:
    """Serve the supplied scene as ``scene`` does, and also give the host's stage, for reads of what its run stored."""
    with _serve(request.param) as served:
        yield served


@pytest.mark.parametrize(
    ("scene", "case"),
    [
        pytest.param(
            f'def {case.wrapper.__name__} "Subject" {{\n{case.authored}\n}}',
            case,
            id=f"{case.wrapper.__name__}.{case.method}",
        )
        for case in _CASES
    ],
    indirect=["scene"],
)
def test_stage_free_first_write(scene: tuple[RemoteContext, Simulation], case: _Write) -> None:
    """Publish the first write to a typed attribute and any derived attributes."""
    context, host = scene
    getattr(case.wrapper(context, "/Subject"), case.method)(*case.args)
    host.step(_TICK_NS)
    for attribute, expected in case.properties:
        _assert_published(context, "/Subject", attribute, expected)


def _assert_published(
    context: RemoteContext,
    paths: str | list[str],
    attribute: str,
    expected: list[Any] | np.ndarray,
    *,
    dtype: Any = None,
) -> None:
    actual, timestamps = context.read_with_timestamps(paths, attribute)
    assert timestamps and all(timestamp > 0 for timestamp in timestamps)
    if isinstance(expected[0], str):
        assert actual == expected
    else:
        if dtype is not None:
            assert actual.numpy().dtype == dtype
        np.testing.assert_allclose(actual.numpy(), expected)


@pytest.mark.parametrize(
    ("scene", "attribute", "values", "expected", "dtype"),
    [
        # Render setters that call createAttribute and related stage operations require a local stage.
        # The runtime data route can still write their attributes directly on the live host.
        pytest.param(
            'def RenderProduct "Subject" {}',
            "resolution",
            _array([[16, 12]], np.int32),
            [[16, 12]],
            np.int32,
            id="render-product-int2",
        ),
        pytest.param(
            'def RenderProduct "Subject" {}',
            "productType",
            ["deepRaster"],
            ["deepRaster"],
            None,
            id="render-product-token",
        ),
        pytest.param(
            'def RenderVar "Subject" {}',
            "sourceName",
            ["depth"],
            ["depth"],
            None,
            id="render-var-string",
        ),
        pytest.param(
            'def Camera "Subject" (prepend apiSchemas = ["PhysicalCameraResponsivityAPI"]) {}',
            "physical:responsivity:cameraToXYZ",
            _array([np.eye(3) * 2]),
            (np.eye(3) * 2).reshape(1, 9),
            np.float64,
            id="applied-schema-matrix3d",
        ),
        pytest.param(
            'def Skeleton "Subject" {}',
            "restTransforms",
            _array([np.eye(4)[None, :, :] * 2]),
            (np.eye(4) * 2).reshape(1, 1, 16),
            np.float64,
            id="matrix4d-array",
        ),
    ],
    indirect=["scene"],
)
def test_stage_free_data_first_write(
    scene: tuple[RemoteContext, Simulation],
    attribute: str,
    values: list[str] | np.ndarray,
    expected: list[Any] | np.ndarray,
    dtype: Any,
) -> None:
    """Check shared type handling through IData, including matrix-valued writes."""
    context, host = scene
    context.write("/Subject", attribute, values)
    host.step(_TICK_NS)
    _assert_published(context, "/Subject", attribute, expected, dtype=dtype)


@pytest.mark.parametrize("scene", ['def Cube "A" {}\ndef Cube "B" {}'], indirect=True)
@pytest.mark.parametrize(
    ("values", "expected"),
    [pytest.param([2.5, 3.5], [2.5, 3.5], id="distinct"), pytest.param([2.5], [2.5, 2.5], id="broadcast")],
)
def test_stage_free_first_write_to_multiple_prims(
    scene: tuple[RemoteContext, Simulation], values: list[float], expected: list[float]
) -> None:
    """Send per-prim or shared first-write values to two matching prims in a batch."""
    context, host = scene
    prims = ["/A", "/B"]
    Cube(context, prims).set_sizes(_array(values, np.float32))
    host.step(_TICK_NS)
    _assert_published(context, prims, "size", _unit(expected), dtype=np.float64)
    _assert_published(context, prims, "extent", [[[-size / 2] * 3, [size / 2] * 3] for size in expected])


@pytest.mark.parametrize(
    ("scene", "case"),
    [
        pytest.param(
            'def Mesh "Subject" {}',
            _Write(Mesh, "set_points", ([_array(_XYZ)],), (("points", [_XYZ]), ("extent", [[[1, 2, 1], [4, 5, 6]]]))),
            id="mesh-points",
        ),
        pytest.param(
            'def Points "Subject" {\n    float[] widths = [2, 4, 6]\n}',
            _Write(
                Points, "set_points", ([_array(_XYZ)],), (("points", [_XYZ]), ("extent", [[[-2, 1, -2], [6, 7, 8]]]))
            ),
            id="points-points",
        ),
        pytest.param(
            'def Points "Subject" {\n    point3f[] points = [(0, 0, 0), (1, 1, 1)]\n}',
            _Write(
                Points,
                "set_widths",
                ([_array([2, 4])],),
                (("widths", _unit([[2, 4]])), ("extent", [[[-1, -1, -1], [3, 3, 3]]])),
            ),
            id="points-widths",
        ),
    ],
    indirect=["scene"],
)
def test_stage_free_first_write_recomputes_extents(scene: tuple[RemoteContext, Simulation], case: _Write) -> None:
    """Check the published points or widths and the extent computed from the new values."""
    context, host = scene
    getattr(case.wrapper(context, "/Subject"), case.method)(*case.args)
    host.step(_TICK_NS)
    for attribute, expected in case.properties:
        _assert_published(context, "/Subject", attribute, expected)


@pytest.mark.parametrize(
    "scene",
    [_SeededScene('def Mesh "Subject" {}', "primvars:displayColor", _array([[0.1, 0.2, 0.3]], np.float32))],
    indirect=True,
)
def test_stage_free_write_preserves_existing_attribute_type(scene: tuple[RemoteContext, Simulation]) -> None:
    """Preserve a host-published float3 even when the USD schema declares color3f[]."""
    context, host = scene
    attribute = "primvars:displayColor"
    # Host code reads the published float32 values as one-component elements, with a unit component axis.
    np.testing.assert_allclose(context.read("/Subject", attribute).numpy(), _unit([[0.1, 0.2, 0.3]]))
    context.write("/Subject", attribute, _array([[0.4, 0.5, 0.6]], np.float32))
    host.step(_TICK_NS)
    _assert_published(context, "/Subject", attribute, _unit([[0.4, 0.5, 0.6]]), dtype=np.float32)


@pytest.mark.parametrize(
    ("scene", "wrapper", "method", "value"),
    [
        pytest.param('def RenderProduct "Subject" {}', RenderProduct, "set_product_types", "deepRaster", id="product"),
        pytest.param('def RenderVar "Subject" {}', RenderVar, "set_source_names", "depth", id="var"),
    ],
    indirect=["scene"],
)
def test_render_setter_that_authors_properties_requires_stage(
    scene: tuple[RemoteContext, Simulation],
    wrapper: type,
    method: str,
    value: str,
) -> None:
    """Check the stage-only boundary for render setters that create USD properties."""
    context, _ = scene
    with pytest.raises(StatusError) as unsupported:
        getattr(wrapper(context, "/Subject"), method)(value)
    assert unsupported.value.code == StatusCode.NOT_SUPPORTED


@pytest.mark.parametrize("scene", ['def Xform "Subject" {}'], indirect=True)
@pytest.mark.parametrize(
    ("setter", "getter", "values"),
    [
        pytest.param(
            Xform.set_local_poses,
            Xform.get_local_poses,
            ([[1, 2, 3]], [[0, 0, 2**-0.5, 2**-0.5]]),
            id="local-pose",
        ),
        pytest.param(
            Xform.set_world_poses,
            Xform.get_world_poses,
            ([[4, 5, 6]], [[0, 2**-0.5, 0, 2**-0.5]]),
            id="world-pose",
        ),
        pytest.param(
            Xform.set_local_scales,
            Xform.get_local_scales,
            ([[2, 3, 4]],),
            id="local-scale",
        ),
    ],
)
def test_stage_free_first_transform_write(
    scene: tuple[RemoteContext, Simulation],
    setter: Callable[..., None],
    getter: Callable[[Xform], Any],
    values: tuple[list[list[float]], ...],
) -> None:
    """Read back the first transform edit on a prim with no authored transform ops."""
    context, host = scene
    prim = Xform(context, "/Subject")
    setter(prim, *(_array(value) for value in values))
    host.step(_TICK_NS)
    published = getter(prim)
    outputs = published if isinstance(published, tuple) else (published,)
    for actual, expected in zip(outputs, values, strict=True):
        np.testing.assert_allclose(actual.numpy(), expected, atol=1e-6)


@pytest.mark.parametrize(
    "scene_and_stage",
    ['def Cube "Subject" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {}'],
    indirect=True,
)
def test_stage_free_rigid_body_pose_and_velocities(
    scene_and_stage: tuple[RemoteContext, Simulation, UsdContext],
) -> None:
    """A body reads the host's published matrices and writes pose and velocity through its context."""
    context, host, host_stage = scene_and_stage
    body = RigidBody(context, "/Subject")
    for velocity in body.get_velocities():
        np.testing.assert_array_equal(velocity.numpy(), np.zeros((1, 3)))
    # The host's context reads engine data in a batch or a table only from a physics engine, which this host has none
    # of, and allows the scalar fallback, which the class takes above.
    fields = ["physics:velocity", "physics:angularVelocity"]
    with pytest.raises(StatusError) as no_engine:
        context.read_batch("/Subject", fields)
    assert no_engine.value.code == StatusCode.PRECONDITION_FAILED
    assert dict(no_engine.value.details).get("scalar_fallback") is True
    for field in fields:
        np.testing.assert_array_equal(context.read("/Subject", field).numpy(), np.zeros((1, 3)))
    with pytest.raises(StatusError) as no_engine:
        context.read_attributes("/Subject", ["physics:velocity"])
    assert no_engine.value.code == StatusCode.PRECONDITION_FAILED
    assert dict(no_engine.value.details).get("scalar_fallback") is True
    with pytest.raises(StatusError):
        context.read_batch("/Subject", ["physics:velocity"], time=host.current_time)
    body.set_world_poses(_array([[1.0, 2.0, 3.0]]))
    body.set_velocities(_array([[4.0, 5.0, 6.0]]), _array([[0.0, 0.0, np.pi / 2]]))
    body.set_masses(_array([[2.0]]))
    host.step(_TICK_NS)
    # The host stores the angular velocity in degrees; its context would serve a velocity from an engine.
    stored = read_stored_column(host_stage.stage_pointer, "/Subject", "physics:angularVelocity")
    assert stored is not None
    np.testing.assert_allclose(stored[0], [0.0, 0.0, 90.0])
    np.testing.assert_allclose(body.get_world_poses()[0].numpy(), [[1.0, 2.0, 3.0]])
    np.testing.assert_allclose(Xform(context, "/Subject").get_world_poses()[0].numpy(), [[1.0, 2.0, 3.0]])
    linear, angular = body.get_velocities()
    np.testing.assert_allclose(linear.numpy(), [[4.0, 5.0, 6.0]])
    np.testing.assert_allclose(angular.numpy(), [[0.0, 0.0, np.pi / 2]])
    np.testing.assert_allclose(body.get_masses(inverse=True).numpy(), [[0.5]])

    context.close()
    with pytest.raises(StatusError) as closed:
        body.set_world_poses(positions=_array([[0, 0, 0]], np.float32))
    assert closed.value.code == StatusCode.PRECONDITION_FAILED


@pytest.mark.parametrize(
    "scene",
    [
        'def Xform "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}\ndef Xform "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}'
    ],
    indirect=True,
)
def test_published_pose_edits_preserve_other_components(
    scene: tuple[RemoteContext, Simulation],
) -> None:
    """Write only the positions or the rotations of published poses, including reversed paths, through the host's context.

    A stage-free context sends each edit as given, and the host's context plans the components it leaves out from the
    published poses, as for host code; a repeated edit of one input conflicts.
    """
    context, host = scene
    paths = ["/A", "/B"]
    pose_field = "rigid-body:transforms"
    bodies = RigidBody(context, paths[::-1])
    bodies.set_world_poses(
        positions=_array([[7, 8, 9], [10, 11, 12]], np.float32),
        orientations=_array([[0, 0, 1, 0], [0, 0, 0, 1]], np.float32),
    )
    host.step(_TICK_NS)
    poses = _array([[10, 11, 12, 0, 0, 0, 1], [7, 8, 9, 0, 0, 1, 0]], np.float32)
    np.testing.assert_allclose(context.read(paths, pose_field).numpy(), poses, atol=1e-6)

    bodies.set_world_poses(positions=_array([[51, 52, 53], [61, 62, 63]], np.float32))
    with pytest.raises(StatusError) as repeated_pose:
        bodies.set_world_poses(orientations=_array([[0, 0, 0, 1]], np.float32))
    assert repeated_pose.value.code == StatusCode.WRITE_CONFLICT
    host.step(_TICK_NS)
    poses[:, :3] = [[61, 62, 63], [51, 52, 53]]
    np.testing.assert_allclose(context.read(paths, pose_field).numpy(), poses, atol=1e-6)

    context.close()
    with pytest.raises(StatusError) as closed_read:
        context.read(paths, pose_field)
    assert closed_read.value.code == StatusCode.PRECONDITION_FAILED
    assert dict(closed_read.value.details).get("run_retired") is True
    with pytest.raises(StatusError) as closed:
        bodies.set_world_poses(positions=_array([[0, 0, 0]], np.float32))
    assert closed.value.code == StatusCode.PRECONDITION_FAILED
    assert dict(closed.value.details).get("run_retired") is True


@pytest.mark.parametrize(
    "scene",
    [
        'def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}\ndef Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}'
    ],
    indirect=True,
)
def test_stage_free_velocity_batch_broadcasts_and_fills_schema_defaults(
    scene: tuple[RemoteContext, Simulation],
) -> None:
    """Combine a broadcast linear velocity, one authored angular row and one fallback from the host prim's schema."""
    context, host = scene
    bodies = RigidBody(context, ["/A", "/B"])
    linear = _array([[1, 2, 3]])
    angular = _array([0, 0, 1.5])
    bodies.set_velocities(linear_velocities=linear)
    bodies.set_velocities(angular_velocities=angular, indices=[1])
    host.step(_TICK_NS)
    actual_linear, actual_angular = bodies.get_velocities(indices=[1, 0, 1])
    np.testing.assert_allclose(actual_linear.numpy(), np.tile(linear, (3, 1)))
    np.testing.assert_allclose(actual_angular.numpy(), np.stack([angular, np.zeros(3), angular]))


@pytest.mark.parametrize(
    "scene",
    ["""def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"]) {
    float physics:mass = 2
}"""],
    indirect=True,
)
def test_stage_free_mass_fields_read_one_column_per_body(scene: tuple[RemoteContext, Simulation]) -> None:
    """Bodies without MassAPI read the MassAPI fallback in a `(rows, 1)` column, as a USD context reads them."""
    context, _ = scene
    paths = ["/A", "/B", "/A"]
    masses = context.read(paths, "rigid-body:masses").numpy()
    assert masses.shape == (3, 1) and masses.dtype == np.float32
    np.testing.assert_allclose(masses, [[0.0], [2.0], [0.0]])
    inverse = context.read(paths, "rigid-body:inv-masses").numpy()
    assert inverse.shape == (3, 1)
    np.testing.assert_allclose(inverse[1], [0.5])
    densities = context.read(["/A"], "rigid-body:densities").numpy()
    assert densities.shape == (1, 1)
    np.testing.assert_allclose(RigidBody(context, ["/A", "/B"]).get_masses().numpy(), [[0.0], [2.0]])


@pytest.mark.parametrize(
    "scene", ['def Cube "Subject" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}'], indirect=True
)
def test_stage_free_batch_reads_fields_the_host_serves(scene: tuple[RemoteContext, Simulation]) -> None:
    """Batch what the host's context batches, and pass on its refusal of engine fields without an engine.

    The host has no physics engine, so its context declines a batch of engine fields, as host code's batch, and allows
    the scalar fallback; single reads then serve what the host's context derives, such as masses and poses.
    """
    context, _ = scene
    for fields in (
        ["articulation:dof-limits", "physics:velocity"],
        ["rigid-body:masses", "physics:velocity"],
        ["rigid-body:transforms", "rigid-body:masses"],
    ):
        with pytest.raises(StatusError) as refused:
            context.read_batch("/Subject", fields)
        assert refused.value.code == StatusCode.PRECONDITION_FAILED, fields
        assert dict(refused.value.details).get("scalar_fallback") is True, fields
    # A separate read of a field the host's context has no value of fails as absent, as host code's read does.
    with pytest.raises(StatusError) as single:
        context.read("/Subject", "articulation:dof-limits")
    assert single.value.code == StatusCode.INVALID_ARGUMENT
    np.testing.assert_array_equal(context.read("/Subject", "rigid-body:masses").numpy(), [[0.0]])
    np.testing.assert_array_equal(context.read("/Subject", "physics:velocity").numpy(), np.zeros((1, 3)))
    (pose,) = context.read_batch("/Subject", ["rigid-body:transforms"])
    np.testing.assert_allclose(pose.numpy(), [[0, 0, 0, 0, 0, 0, 1]], atol=1e-6)
    np.testing.assert_array_equal(pose.numpy(), context.read("/Subject", "rigid-body:transforms").numpy())


@pytest.mark.parametrize(
    "scene", [pytest.param(lambda stage: stage.define_prim("/Subject", "Cube"), id="native-cube")], indirect=True
)
def test_stage_free_first_write_to_native_ovstage_prim(scene: tuple[RemoteContext, Simulation]) -> None:
    """Use the typed prim's schema even when the host created it without a USD import."""
    context, host = scene
    Cube(context, "/Subject").set_display_colors(_array(_RGB))
    host.step(_TICK_NS)
    _assert_published(context, "/Subject", "primvars:displayColor", [[_RGB]], dtype=np.float32)


@pytest.mark.parametrize(
    "scene", [pytest.param(lambda stage: stage.define_prim("/Subject", "Capsule"), id="native-capsule")], indirect=True
)
def test_stage_free_first_geometry_write_uses_schema_defaults(scene: tuple[RemoteContext, Simulation]) -> None:
    """Use missing companion dimensions in a bounds calculation without assigning them publication times."""
    context, host = scene
    assert context.read("/Subject", "axis") == ["Z"]
    # The host's context stamps a schema fallback, which no step published, with time zero.
    assert context.read_with_timestamps("/Subject", "axis") == (["Z"], [0])
    Capsule(context, "/Subject").set_radii(_array([2.5]))
    host.step(_TICK_NS)
    _assert_published(context, "/Subject", "radius", _unit([2.5]))
    _assert_published(context, "/Subject", *_extent(2.5, 2.5, 3))


def _define_meshes_with_ragged_display_colors(stage: UsdContext) -> None:
    for path, values in (("/A", [[0.2, 0.3, 0.4]]), ("/B", [[0.5, 0.6, 0.7], [0.8, 0.9, 1.0]])):
        stage.define_prim(path, "Mesh")
        stage.create_prim_attribute(path, "primvars:displayColor", "float3[]")
        stage.write(path, "primvars:displayColor", _array([values], np.float32))


@pytest.mark.parametrize("scene", [_define_meshes_with_ragged_display_colors], indirect=True)
def test_stage_free_write_preserves_existing_ragged_type(scene: tuple[RemoteContext, Simulation]) -> None:
    """Use the shared stored type even when the paths currently have different array lengths."""
    context, host = scene
    paths = ["/A", "/B"]
    attribute = "primvars:displayColor"
    assert [context.read(path, attribute).numpy().shape for path in paths] == [(1, 1, 3), (1, 2, 3)]
    replacement = [[[0.1, 0.2, 0.3]], [[0.4, 0.5, 0.6]]]
    context.write(paths, attribute, _array(replacement, np.float32))
    host.step(_TICK_NS)
    _assert_published(context, paths, attribute, replacement, dtype=np.float32)


def _define_xforms_with_ragged_custom_points(stage: UsdContext) -> None:
    for path, values in (("/A", [[0.2, 0.3, 0.4]]), ("/B", [[0.5, 0.6, 0.7], [0.8, 0.9, 1.0]])):
        stage.define_prim(path, "Xform")
        stage.create_prim_attribute(path, "custom:points", "float3[]")
        stage.write(path, "custom:points", _array([values], np.float32))


@pytest.mark.parametrize("scene", [_define_xforms_with_ragged_custom_points], indirect=True)
def test_stage_free_write_to_ragged_attributes_no_schema_declares_keeps_the_stored_element_type(
    scene: tuple[RemoteContext, Simulation],
) -> None:
    """Refuse untyped float64 values for ragged ``float3[]`` attributes that no schema declares, as host code does.

    The host refuses the values as not its stored element type, and the client reads each prim's stored type, since
    the read of both prims' values is refused as rows that cannot form one array. Naming that type would convert the
    values to float32, so the client returns the refusal instead, and nothing is written.
    """
    context, host = scene
    paths = ["/A", "/B"]
    with pytest.raises(StatusError) as refused:
        context.write(paths, "custom:points", _array([[[0.1, 0.2, 0.3]], [[0.4, 0.5, 0.6]]]))
    assert refused.value.code == StatusCode.INVALID_ARGUMENT
    host.step(_TICK_NS)
    for path, before in (("/A", [[[0.2, 0.3, 0.4]]]), ("/B", [[[0.5, 0.6, 0.7], [0.8, 0.9, 1.0]]])):
        stored = context.read(path, "custom:points").numpy()
        assert stored.dtype == np.float32, path
        np.testing.assert_allclose(stored, before, rtol=1e-6)


@pytest.mark.parametrize("scene", [_define_xforms_with_ragged_custom_points], indirect=True)
def test_stage_free_write_takes_the_stored_type_of_ragged_attributes_no_schema_declares(
    scene: tuple[RemoteContext, Simulation],
) -> None:
    """Read each prim's stored type when no schema declares the attribute and the stored arrays differ in length.

    The host refuses the untyped float32 rows, one point per prim, as not the stored ``float3[]``, and the read of both
    prims' values is refused as rows that cannot form one array, so the client names the type from each prim's own
    read, which keeps the values' element type.
    """
    context, host = scene
    paths = ["/A", "/B"]
    context.write(paths, "custom:points", _array([[0.1, 0.2, 0.3], [0.4, 0.5, 0.6]], np.float32))
    host.step(_TICK_NS)
    _assert_published(context, paths, "custom:points", [[[0.1, 0.2, 0.3]], [[0.4, 0.5, 0.6]]], dtype=np.float32)


@pytest.mark.parametrize("scene", ['def SphereLight "A" {}\ndef SphereLight "B" {}'], indirect=True)
def test_stage_free_first_write_broadcasts_tuple(scene: tuple[RemoteContext, Simulation]) -> None:
    """Copy one RGB tuple to both prims while keeping its three components together."""
    context, host = scene
    paths = ["/A", "/B"]
    SphereLight(context, paths).set_colors(_array([_RGB]))
    host.step(_TICK_NS)
    _assert_published(context, paths, "inputs:color", [_RGB, _RGB], dtype=np.float32)


@pytest.mark.parametrize(
    "scene",
    ['def Cube "A" {\n    double size = 4\n    custom int count = 2\n}\ndef Cube "B" {\n    double size = 8\n}'],
    indirect=True,
)
def test_stage_free_read_attributes(scene: tuple[RemoteContext, Simulation]) -> None:
    """Read multiple host attributes together, preserving path order and missing rows."""
    context, host = scene
    for time in (None, 0):
        table = context.read_attributes(["/B", "/A"], ["size", "count"], time=time)
        assert table.time == (host.current_time if time is None else time)
        assert table.paths == ["/B", "/A"]
        sizes, counts = table.columns
        assert [row.numpy().item() for row in sizes.rows] == [8.0, 4.0]
        assert counts.rows[0] is None
        assert counts.rows[1].numpy().item() == 2
    for paths, attributes in ((["/A"], []), ([], ["size"])):
        assert context.read_attributes(paths, attributes, time=host.current_time).time == host.current_time
        with pytest.raises(StatusError) as future:
            context.read_attributes(paths, attributes, time=host.current_time + _TICK_NS)
        assert future.value.code == StatusCode.OUT_OF_RANGE
    with pytest.raises(StatusError) as invalid_path:
        context.read_attributes(["relative"], [])
    assert invalid_path.value.code == StatusCode.INVALID_ARGUMENT


@pytest.mark.parametrize("scene", ['def Cube "Subject" {}'], indirect=True)
def test_stage_free_cube_publishes_size_and_extent_together(scene: tuple[RemoteContext, Simulation]) -> None:
    """Reject the size if its extent conflicts, and publish both attributes for a successful edit."""
    context, host = scene
    path = "/Subject"
    cube = Cube(context, path)
    original = context.read(path, "size").numpy().copy()
    context.write(path, "extent", _array([[[-1, -1, -1], [1, 1, 1]]]))
    with pytest.raises(StatusError) as conflict:
        cube.set_sizes(_array([8.0]))
    assert conflict.value.code == StatusCode.WRITE_CONFLICT

    host.step(_TICK_NS)
    np.testing.assert_allclose(context.read(path, "size").numpy(), original)

    cube.set_sizes(_array([8.0]))
    host.step(_TICK_NS)
    size, size_times = context.read_with_timestamps(path, "size")
    bounds, bounds_times = context.read_with_timestamps(path, "extent")
    np.testing.assert_allclose(size.numpy(), [[8.0]])
    np.testing.assert_allclose(bounds.numpy(), [[[-4, -4, -4], [4, 4, 4]]])
    assert size_times == bounds_times and size_times[0] > 0


@pytest.mark.parametrize("scene", ['def Cube "Subject" {}'], indirect=True)
def test_stage_free_write_batch_refuses_an_explicit_time(scene: tuple[RemoteContext, Simulation]) -> None:
    """Refuse an edit at an explicit simulation time whole: a client has no participant identity, so it sets no time."""
    context, host = scene
    path = "/Subject"
    original = context.read(path, "size").numpy().copy()
    with pytest.raises(StatusError) as refused:
        context.write_batch(
            [(path, "size", _array([6.0])), (path, "extent", _array([[[-3, -3, -3], [3, 3, 3]]]))],
            time=host.current_time + 2 * _TICK_NS,
        )
    assert refused.value.code == StatusCode.INVALID_ARGUMENT
    host.step(3 * _TICK_NS)
    np.testing.assert_allclose(context.read(path, "size").numpy(), original)


@pytest.mark.parametrize("scene", ['def Cube "Subject" {}'], indirect=True)
def test_stage_free_write_batch_rejects_aliased_columns(scene: tuple[RemoteContext, Simulation]) -> None:
    """Reject aliases of the same attribute within and across requests."""
    context, host = scene
    path = "/Subject"
    original_size = context.read(path, "size").numpy().copy()
    public = (path, "omni:resetXformStack", _array([False], np.bool_))
    stored = (path, "omni:fabric:resetXformStack", _array([True], np.bool_))

    with pytest.raises(StatusError) as repeated:
        context.write_batch([public, stored])
    assert repeated.value.code == StatusCode.WRITE_CONFLICT

    context.write(*stored)
    with pytest.raises(StatusError) as queued:
        context.write_batch([(path, "size", _array([8.0])), public])
    assert queued.value.code == StatusCode.WRITE_CONFLICT
    host.step(_TICK_NS)

    np.testing.assert_allclose(context.read(path, "size").numpy(), original_size)
    np.testing.assert_array_equal(context.read(path, "omni:resetXformStack").numpy(), [[True]])


@pytest.mark.parametrize("scene", ['def Cube "Subject" {}'], indirect=True)
def test_stage_free_write_batch_rejects_a_read_only_column(scene: tuple[RemoteContext, Simulation]) -> None:
    """Reject edits to derived parent identity before accepting any column in the batch."""
    context, host = scene
    path = "/Subject"
    original_size = context.read(path, "size").numpy().copy()
    with pytest.raises(StatusError) as rejected:
        context.write_batch([(path, "size", _array([8.0])), (path, "usd-parent", "/Other")])
    assert rejected.value.code == StatusCode.INVALID_ARGUMENT
    host.step(_TICK_NS)
    np.testing.assert_allclose(context.read(path, "size").numpy(), original_size)


@pytest.mark.parametrize("scene", ['def Mesh "A" {}\ndef Mesh "B" {}'], indirect=True)
def test_stage_free_mesh_publishes_ragged_points_with_extents(scene: tuple[RemoteContext, Simulation]) -> None:
    """Submit distinct ragged rows and a shared extent column in one request."""
    context, host = scene
    paths = ["/A", "/B"]
    points = [_array([[0, 0, 0], [1, 2, 3]]), _array([[-1, -2, -3]])]
    Mesh(context, paths).set_points(points)
    host.step(_TICK_NS)

    extents, extent_times = context.read_with_timestamps(paths, "extent")
    np.testing.assert_allclose(extents.numpy(), [[[0, 0, 0], [1, 2, 3]], [[-1, -2, -3], [-1, -2, -3]]])
    for path, expected, extent_time in zip(paths, points, extent_times, strict=True):
        published, point_times = context.read_with_timestamps(path, "points")
        np.testing.assert_allclose(published.numpy()[0], expected)
        assert point_times == [extent_time] and extent_time > 0
