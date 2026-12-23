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

"""The context of a process that joins a simulation another process hosts, from Python."""

from __future__ import annotations

import gc
import importlib.util
import subprocess
import sys
import threading
from collections.abc import Callable, Iterator
from typing import Any

import isaacsim.physics.registration as registration
import numpy as np
import pytest
import warp as wp
from isaacsim.client.prims import Prim, Xform
from isaacsim.client.prims.meshes import Mesh
from isaacsim.client.prims.physics import Articulation, RigidBody
from isaacsim.client.prims.shapes import Cube
from isaacsim.client.stage import Stage
from isaacsim.common.interfaces import IContext, IPrim, IStage, Query, SimulationState
from isaacsim.context.local import make_local_context
from isaacsim.context.remote import (
    RemoteContext,
    StatusCode,
    StatusError,
    make_remote_context,
)
from isaacsim.context.usd import Backend, UsdContext, make_usd_context
from isaacsim.physics.manager import EntityView, PhysicsManager
from isaacsim.server.simulation import SimulationServer, SimulationServerConfig
from isaacsim.simulation import RationalRate, SimulationViewContext, make_simulation
from isaacsim.transport.grpc import (
    GrpcConnection,
    GrpcConnectionConfig,
    GrpcListener,
    GrpcListenerConfig,
)
from isaacsim_test import (
    SIMULATION_STAGE_HEADER,
    find_mapped_grpc_libraries,
    read_stored_column,
)

_STAGES: list[UsdContext] = []


@pytest.fixture(autouse=True)
def _close_stages() -> Iterator[None]:
    """Close the stages created by a test after its simulations are released."""
    yield
    gc.collect()
    while _STAGES:
        _STAGES.pop().close()


def connect(address: str) -> GrpcConnection:
    """Create a gRPC connection to an address; nothing is sent before the first call.

    Args:
        address: Address of the host's server, as ``host:port``.

    Returns:
        The connection.
    """
    return GrpcConnection.create(GrpcConnectionConfig(address))


def test_make_remote_context_checks_its_settings() -> None:
    """Verify invalid settings raise INVALID_ARGUMENT and a valid context starts in authoring."""
    connection = connect("127.0.0.1:1")
    with pytest.raises(StatusError) as raised:
        make_remote_context(connection, "")
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    with pytest.raises(StatusError) as raised:
        make_remote_context(connection, "sim", access_token="short")
    assert raised.value.code == StatusCode.INVALID_ARGUMENT
    for deadline_ns in (0, -1):
        with pytest.raises(StatusError) as raised:
            make_remote_context(connection, "sim", deadline_ns=deadline_ns)
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
    # Only a connection handle passes, so an address alone is refused.
    for not_a_connection in (None, "127.0.0.1:1"):
        with pytest.raises(TypeError):
            make_remote_context(not_a_connection, "sim")  # type: ignore[arg-type]
    # A positive deadline below a millisecond rounds up to one.
    make_remote_context(connection, "sim", deadline_ns=1)
    context = make_remote_context(connection, "sim")
    assert isinstance(context, RemoteContext)
    for interface in (IContext, IPrim, IStage):
        assert isinstance(context, interface), interface
    # The context binds its own close, so the stage operations must not add a second overload of it.
    assert len(RemoteContext.close.__nb_signature__) == 1
    # Contexts may share one connection, which each keeps.
    assert context.connection is connection
    assert context.simulation_id == "sim"
    assert not context.is_simulating
    assert context.stage_id == -1


@pytest.mark.parametrize("package", ["isaacsim.server.simulation", "isaacsim.transport.grpc"])
def test_client_package_does_not_import_the_server_or_the_transport(package: str) -> None:
    """Verify importing the client package loads neither the server package nor the gRPC transport.

    Args:
        package: The package the client must not import.
    """
    # The package is installed here, so the check below would catch the client importing it.
    assert importlib.util.find_spec(package) is not None
    code = f"import sys, isaacsim.context.remote; sys.exit(int({package!r} in sys.modules))"
    assert subprocess.run([sys.executable, "-c", code], check=False).returncode == 0


@pytest.mark.skipif(not sys.platform.startswith("linux"), reason="reads the process's memory map")
def test_importing_the_client_package_maps_no_grpc_library() -> None:
    """Verify importing the client package maps no gRPC library and no library of the gRPC transport."""
    assert find_mapped_grpc_libraries("isaacsim.context.remote") == []


def test_finalize_refuses_a_stage_outside_the_convention_and_stays_authoring() -> None:
    """Verify finalize refuses a stage that is not Z-up in meters and kilograms before it joins the host's data.

    The local stage is checked, so no host is needed, and the context keeps authoring.
    """
    context = make_remote_context(connect("127.0.0.1:1"), "sim")
    context.create_from_string('#usda 1.0\n(upAxis = "Y"; metersPerUnit = 0.01)\ndef Xform "Body"\n{\n}\n')
    try:
        authoring_stage = context.stage_id
        with pytest.raises(StatusError) as raised:
            context.finalize()
        assert raised.value.code == StatusCode.INVALID_ARGUMENT
        assert 'it has upAxis = "Y", metersPerUnit = 0.01, kilogramsPerUnit = 1' in str(raised.value)
        assert not context.is_simulating
        assert context.stage_id == authoring_stage
        context.define_prim("/Body/Child", "Xform")
        assert context.read("/Body/Child", "usd-prim-type") == ["Xform"]
    finally:
        context.close()


def test_remote_context_reads_and_writes_the_hosts_data_after_finalize() -> None:
    """Verify authoring stays local, and reads, writes and batches reach the host's data after finalize."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create()
    stage.define_prim("/Body", "Xform")
    _STAGES.append(stage)
    host = make_simulation(stage.stage_id)
    host.create()
    # A run needs a participant; the clock only steps.
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        # Before the first start, input at time zero.
        hosted.write("/Body", "mass", [5.0])
        host.step(10_000_000)

        context = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
        context.create()
        context.define_prim("/Body", "Xform")
        # While authoring, a batch is the local stage's: one column is written as its single write, and several are
        # refused whole with the scalar-fallback detail, as LocalContext refuses them.
        context.write_batch([(["/Body"], "visibility", ["invisible"])])
        assert context.read(["/Body"], "visibility") == ["invisible"]
        with pytest.raises(StatusError) as raised:
            context.write_batch([(["/Body"], "visibility", ["inherited"]), (["/Body"], "purpose", ["guide"])])
        assert raised.value.code == StatusCode.NOT_SUPPORTED
        assert dict(raised.value.details).get("scalar_fallback")
        assert context.read(["/Body"], "visibility") == ["invisible"]
        assert context.read(["/Body"], "purpose") == ["default"]
        context.finalize()
        assert context.read(["/Body"], "visibility") == ["inherited"]
        assert context.is_simulating
        assert context.stage_id >= 0
        assert context.read(["/Body"], "mass").numpy().flatten().tolist() == [5.0]
        values, timestamps = context.read_with_timestamps(["/Body"], "mass")
        assert values.numpy().flatten().tolist() == [5.0]
        assert len(timestamps) == 1
        assert context.read(["/Body"], "usd-prim-type") == ["Xform"]
        # Only the host keeps the history of structural attributes.
        assert context.read(["/Body"], "usd-prim-type", 10_000_000) == ["Xform"]
        types, _ = context.read_with_timestamps(["/Body"], "usd-prim-type")
        assert types == ["Xform"]
        context.write(["/Body"], "mass", [7.0])
        host.step(10_000_000)
        assert hosted.read("/Body", "mass", time=host.current_time).numpy().flatten().tolist() == [7.0]
        # A batch reaches the host's run as one input.
        context.write_batch([(["/Body"], "visibility", ["invisible"]), (["/Body"], "purpose", ["guide"])])
        host.step(10_000_000)
        assert hosted.read("/Body", "visibility") == ["invisible"]
        assert hosted.read("/Body", "purpose") == ["guide"]
        assert context.is_a(["/Body"], "Xform") == [True]
        with pytest.raises(StatusError) as raised:
            context.define_prim("/Other", "Xform")
        assert raised.value.code == StatusCode.NOT_SUPPORTED
        context.close()
        assert not context.is_simulating
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()


def test_joined_and_stage_free_contexts_read_the_tables_of_the_hosts_context() -> None:
    """Verify read_attributes of a joined and a stage-free context return the table the host's context reads."""
    scene = SIMULATION_STAGE_HEADER + """def Xform "A"
{
    float mass = 2.5
    int[] ids = [1, 2, 3]
}
def Xform "B"
{
    float mass = 4
    int[] ids = [4]
}
def Xform "Empty"
{
}
"""
    hosted = make_local_context()
    hosted.create_from_string(scene)
    hosted.finalize()
    host = make_simulation(hosted.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        host.step(20_000_000)
        joined = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
        joined.create_from_string(scene)
        joined.finalize()
        stage_free = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim", stage_free=True)

        def rows(table: Any) -> list[list[Any]]:
            # The protocol carries an array row's elements, not a trailing axis of one component.
            return [
                [None if row is None else row.numpy().ravel().tolist() for row in column.rows]
                for column in table.columns
            ]

        paths = ["/B", "/Empty", "/A"]
        expected = hosted.read_attributes(paths, ["mass", "ids"])
        assert rows(expected) == [[[4.0], None, [2.5]], [[4], None, [1, 2, 3]]]
        for context in (joined, stage_free):
            table = context.read_attributes(paths, ["mass", "ids"])
            assert table.paths == expected.paths == paths
            assert [column.attribute for column in table.columns] == ["mass", "ids"]
            assert rows(table) == rows(expected)
            assert table.time == expected.time == host.current_time
            # As the host's context reads it, a missing prim fails the read.
            with pytest.raises(StatusError) as missing:
                context.read_attributes(["/A", "/Missing"], ["mass"])
            assert missing.value.code == StatusCode.INVALID_ARGUMENT
        with pytest.raises(StatusError) as missing:
            hosted.read_attributes(["/A", "/Missing"], ["mass"])
        assert missing.value.code == StatusCode.INVALID_ARGUMENT
        joined.close()
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()
        hosted.close()


def test_prim_classes_edit_transforms_and_tokens_through_a_joined_context() -> None:
    """Verify prim classes read and write poses, scales, visibility and colors through a joined context's host data."""

    def populate(context: Any) -> None:
        stage = Stage(context)
        stage.define_prim("/World")
        stage.define_prim("/World/Light", "SphereLight")
        Xform.define(context, "/World/Parent")
        Cube.define(context, ["/World/Parent/Cube", "/World/Cube"])
        prim = Prim(context, "/World/Parent/Cube")
        prim.apply_api("PhysicsRigidBodyAPI")
        prim.apply_api("PhysicsArticulationRootAPI")
        stage.define_prim("/World/Parent/Cube/Joint", "PhysicsPrismaticJoint")
        prim.apply_api("PhysicsMassAPI")
        prim.set_attribute_values("physics:mass", np.array([1.0], np.float32))

    authored = make_local_context()
    authored.create()
    populate(authored)
    Prim(authored, "/World/Light").set_attribute_values("inputs:color", np.array([[1.0, 1.0, 1.0]], np.float32))
    # An attribute no schema declares, which the host stores as `float`.
    authored.create_prim_attribute(["/World/Cube"], "custom:f", "float")
    authored.write(["/World/Cube"], "custom:f", np.array([[1.0]], np.float32))
    authored.finalize()
    host = make_simulation(authored.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, authored, SimulationServerConfig("sim", [listener]))
    try:
        host.step(10_000_000)
        context = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
        context.create()
        populate(context)
        context.finalize()
        parent = Xform(context, "/World/Parent")
        cubes = Cube(context, ["/World/Parent/Cube", "/World/Cube"])
        quarter_turn = [0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)]

        # The host takes each write at its next step, and derives the world transforms from the local ones.
        parent.set_local_poses(np.array([[10.0, 0.0, 0.0]]), np.array([quarter_turn]))
        cubes.set_local_poses(np.array([[1.0, 2.0, 3.0]]))
        cubes.set_visibilities(np.array([[False], [True]]))
        host.step(10_000_000)
        assert np.allclose(cubes.get_local_poses()[0].numpy(), [[1.0, 2.0, 3.0]] * 2)
        positions, orientations = cubes.get_world_poses()
        assert np.allclose(positions.numpy(), [[8.0, 1.0, 3.0], [1.0, 2.0, 3.0]])
        assert np.allclose(orientations.numpy(), [quarter_turn, [0.0, 0.0, 0.0, 1.0]])
        assert cubes.get_visibilities().numpy().tolist() == [[False], [True]]

        body = RigidBody(context, "/World/Parent/Cube")
        robot = Articulation(context, "/World/Parent/Cube")
        assert robot.root_paths == ["/World/Parent/Cube"]
        np.testing.assert_allclose(robot.get_world_poses()[0].numpy(), [[8.0, 1.0, 3.0]])
        body.set_velocities(np.array([[0.0, 0.0, 2.0]], np.float32), np.array([[0.5, 0.0, 0.0]], np.float32))
        body.set_world_poses(np.array([[2.0, 3.0, 4.0]]))
        robot.set_link_masses(np.array([[2.5]], np.float32), link_indices=np.array([0], np.int64))
        robot.set_dof_limits(np.array([[-2.0]], np.float32), np.array([[3.0]], np.float32))
        host.step(10_000_000)
        np.testing.assert_allclose(cubes.get_world_poses()[0].numpy()[0], [2.0, 3.0, 4.0])
        np.testing.assert_allclose(robot.get_world_poses()[0].numpy(), [[2.0, 3.0, 4.0]])
        np.testing.assert_allclose(robot.get_link_masses().numpy(), [[2.5]])
        lower, upper = robot.get_dof_limits()
        np.testing.assert_allclose(lower.numpy(), [[-2.0]])
        np.testing.assert_allclose(upper.numpy(), [[3.0]])
        # The host has no physics engine, so its context declines a batch with engine data to the scalar fallback,
        # as host code's batch; each field then reads on its own, the joint limits as the host's context derives them.
        with pytest.raises(StatusError) as declined:
            context.read_batch(["/World/Parent/Cube"], ["articulation:dof-limits", "physics:velocity"])
        assert dict(declined.value.details).get("scalar_fallback") is True, declined.value
        velocity = context.read(["/World/Parent/Cube"], "physics:velocity").numpy()
        np.testing.assert_allclose(velocity.ravel(), [0.0, 0.0, 2.0])
        hosts = authored.read(["/World/Parent/Cube"], "physics:velocity").numpy()
        assert (velocity.dtype, velocity.shape) == (hosts.dtype, hosts.shape)
        np.testing.assert_allclose(
            context.read(["/World/Parent/Cube"], "articulation:dof-limits").numpy(),
            [[[-2.0, 3.0]]],
        )
        np.testing.assert_allclose(body.get_masses().numpy().reshape(-1), [2.5])
        # The class falls back to single reads, as with host code, and gets host code's layout: the host created the
        # velocities with their declared vector3f type, so each reads one row of three numbers per body.
        linear, angular = body.get_velocities()
        np.testing.assert_allclose(linear.numpy(), [[0.0, 0.0, 2.0]])
        np.testing.assert_allclose(angular.numpy(), [[0.5, 0.0, 0.0]])
        for remote, local in zip(
            (linear, angular), RigidBody(authored, "/World/Parent/Cube").get_velocities(), strict=True
        ):
            assert remote.numpy().shape == local.numpy().shape

        # Each cube reaches its world position, through the rotated parent for the first one.
        cubes.set_world_poses(np.array([[0.0, 0.0, 5.0], [0.0, 0.0, 6.0]]))
        host.step(10_000_000)
        cubes.set_local_scales(np.array([[2.0, 3.0, 4.0]]))
        host.step(10_000_000)
        positions, orientations = cubes.get_world_poses()
        assert np.allclose(positions.numpy(), [[0.0, 0.0, 5.0], [0.0, 0.0, 6.0]])
        assert np.allclose(orientations.numpy(), [quarter_turn, [0.0, 0.0, 0.0, 1.0]])
        assert np.allclose(cubes.get_local_scales().numpy(), [[2.0, 3.0, 4.0]] * 2)
        # A scalar reads as one row per prim, as it does on a stage.
        assert cubes.get_sizes().numpy().shape == (2, 1)
        # An extent, which the host's OVStage stores as six doubles, reads as two float points per prim, and the
        # cubes write it as such. The setter sends the sizes with the extents derived from them, which the host takes
        # together at its next step; update_extents() then recomputes the same extents from the stored sizes.
        extents = context.read(["/World/Parent/Cube", "/World/Cube"], "extent").numpy()
        assert (extents.dtype, extents.shape) == (np.float32, (2, 2, 3))
        cubes.set_sizes(np.array([[4.0], [6.0]]))
        host.step(10_000_000)
        assert cubes.get_sizes().numpy().tolist() == [[4.0], [6.0]]
        extents = context.read(["/World/Parent/Cube", "/World/Cube"], "extent").numpy()
        assert extents.tolist() == [[[-2, -2, -2], [2, 2, 2]], [[-3, -3, -3], [3, 3, 3]]]
        cubes.update_extents()
        host.step(10_000_000)
        extents = context.read(["/World/Parent/Cube", "/World/Cube"], "extent").numpy()
        assert extents.tolist() == [[[-2, -2, -2], [2, 2, 2]], [[-3, -3, -3], [3, 3, 3]]]

        # A color given as float32 numbers is written as the light's float color.
        light = Prim(context, "/World/Light")
        light.set_attribute_values("inputs:color", np.array([[0.0, 1.0, 0.0]], dtype=np.float32))
        host.step(10_000_000)
        assert np.allclose(light.get_attribute_values("inputs:color").numpy(), [[0.0, 1.0, 0.0]])
        # Prim converts no numbers, but the light's schema declares its color, and a write names a declared type on
        # the first send, converting float64 numbers to its float element, as host code's does.
        light.set_attribute_values("inputs:color", np.array([[1.0, 0.0, 0.5]]))
        host.step(10_000_000)
        color = light.get_attribute_values("inputs:color").numpy()
        assert (color.dtype, color.tolist()) == (np.float32, [[1.0, 0.0, 0.5]])
        # No schema declares the cube's `custom:f`, so neither the client nor Prim's retry converts float64 to it: the
        # host refuses the values, as it refuses host code's; float32 values are taken.
        custom = Prim(context, "/World/Cube")
        with pytest.raises(StatusError) as refused:
            custom.set_attribute_values("custom:f", np.array([[2.0]]))
        assert refused.value.code == StatusCode.INVALID_ARGUMENT
        custom.set_attribute_values("custom:f", np.array([[3.0]], np.float32))
        host.step(10_000_000)
        assert custom.get_attribute_values("custom:f").numpy().tolist() == [[3.0]]
        context.close()
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()
        authored.close()


def test_a_companions_geometry_setter_over_the_hosts_request_limit_is_refused_and_stores_nothing() -> None:
    """A geometry setter sends its edit and extents as one request, which the host refuses whole over its size limit.

    Each mesh's points fit the 1 KiB limit alone, so writing them one by one would store them; the setter falls back
    only on the scalar-fallback hint, which a transport refusal does not carry.
    """
    scene = SIMULATION_STAGE_HEADER + "".join(f'def Mesh "Mesh{index}"\n{{\n}}\n' for index in range(2))
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(scene)
    _STAGES.append(stage)
    with make_simulation(stage.stage_id) as host:
        host.create()
        hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
        listener = GrpcListener.create(GrpcListenerConfig(maximum_request_bytes=1024))
        with SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener])):
            context = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
            context.create_from_string(scene)
            context.finalize()
            points = np.arange(48 * 3, dtype=np.float32).reshape(48, 3)
            with pytest.raises(StatusError) as refused:
                Mesh(context, ["/Mesh0", "/Mesh1"]).set_points([points])
            assert refused.value.code == StatusCode.RESOURCE_EXHAUSTED
            for path in ("/Mesh0", "/Mesh1"):
                assert hosted.read(path, "points").numpy().size == 0
            context.close()


def test_stage_free_remote_context_checks_prim_types_and_wraps_a_cube() -> None:
    """Check remote schema inheritance and edit a typed cube without opening a local stage."""
    stage = make_usd_context(Backend.OVSTAGE)
    scene = SIMULATION_STAGE_HEADER + """def Cube "Cube"
{
}
def Xform "Group"
{
}
def "Untyped" {}
over "Over" {}
"""
    scene += "".join(f'def Cube "BatchCube{index:04d}" {{\n}}\n' for index in range(80))
    stage.create_from_string(scene)
    _STAGES.append(stage)
    with make_simulation(stage.stage_id) as host:
        host.create()
        host.attach_participant("clock", position=1)
        clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
        hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
        listener = GrpcListener.create(GrpcListenerConfig(maximum_request_bytes=1024))
        with SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener])):
            connection = connect(f"127.0.0.1:{listener.port}")
            unopened = make_remote_context(connection, "sim")
            with pytest.raises(StatusError) as missing_stage:
                unopened.read("/Cube", "visibility")
            assert missing_stage.value.code == StatusCode.PRECONDITION_FAILED

            context = make_remote_context(connection, "sim", stage_free=True)
            assert context.stage_id == -1
            assert not context.is_simulating
            stage_operations = (
                context.create,
                lambda: context.create_from_string(scene),
                context.finalize,
                context.save,
                lambda: context.has_api("/Cube", "PhysicsRigidBodyAPI"),
                lambda: context.define_prim("/New", "Cube"),
                lambda: context.clone_prim("/Cube", ["/Clone"]),
                lambda: context.remove_prim("/Cube"),
                lambda: context.move_prim("/Cube", "/Moved"),
                lambda: context.get_variant_selection("/Cube"),
                lambda: context.get_prim_relationship_targets("/Cube", "material:binding"),
                lambda: context.get_prim_property_metadata("/Cube", "visibility", "documentation"),
                lambda: context.set_prim_property_metadata("/Cube", "visibility", "documentation", "test"),
            )
            for operation in stage_operations:
                with pytest.raises(StatusError) as unsupported:
                    operation()
                assert unsupported.value.code == StatusCode.NOT_SUPPORTED
            with pytest.raises(StatusError) as invalid_sync:
                make_remote_context(connection, "sim", stage_free=True, sync=[(["/Cube"], "visibility")])
            assert invalid_sync.value.code == StatusCode.INVALID_ARGUMENT

            paths = ["/Cube", "/Group", "/Cube"]
            assert context.is_a(paths, "Cube") == [True, False, True]
            assert context.is_a(paths, "Xformable") == [True, True, True]
            assert context.is_a(paths, "Sphere") == [False] * len(paths)
            assert context.is_a(Query().prefix("usd-path", "/Cube"), "Xformable") == [True]
            # Keep the prefix query compact even when the selection would exceed the request limit as a path list.
            assert context.is_a(Query().prefix("usd-path", "/BatchCube"), "Cube") == [True] * 80
            assert context.is_a([], "Cube") == []
            with pytest.raises(StatusError) as missing:
                context.is_a(["/Cube", "/Missing"], "Cube")
            assert missing.value.code == StatusCode.NOT_FOUND
            # The host's context finds an untyped prim on its stage, but not a prim that is only an override.
            assert context.is_a("/Untyped", "Cube") == [False]
            with pytest.raises(StatusError) as not_discoverable:
                context.is_a("/Over", "Cube")
            assert not_discoverable.value.code == StatusCode.NOT_FOUND
            with pytest.raises(StatusError) as malformed:
                context.is_a(["not/abs"], "Cube")
            assert malformed.value.code == StatusCode.INVALID_ARGUMENT
            with pytest.raises(RuntimeError, match="is not a USD Cube"):
                Cube(context, "/Group")

            cube = Cube(context, "/Cube")
            cube.set_visibilities(np.array([[False]]))
            rgb = np.array([0.8, 0.2, 0.1], dtype=np.float64)
            # Untyped numbers of rank three travel as the tuple array that decodes to their shape, which creates a
            # typed attribute where host code refuses a new attribute of rank three.
            context.write("/Cube", "custom:untyped", rgb.reshape(1, 1, 3))
            cube.set_display_colors(rgb)

            def drive_clock() -> None:
                while clock.step():
                    pass

            worker = threading.Thread(target=drive_clock)
            worker.start()
            try:
                host.step(10_000_000)
                assert cube.get_visibilities().numpy().tolist() == [[False]]
                values, times = context.read_with_timestamps("/Cube", "primvars:displayColor")
                np.testing.assert_allclose(values.numpy(), rgb.reshape(1, 1, 3))
                assert times == [0]
                untyped = context.read("/Cube", "custom:untyped").numpy()
                assert untyped.dtype == np.float64
                np.testing.assert_array_equal(untyped, rgb.reshape(1, 1, 3))
                context.simulation.create()
                context.close()
                context.close()
                assert context.simulation.state == SimulationState.COMPLETED
                assert host.state == SimulationState.PAUSED
                with pytest.raises(StatusError) as closed_read:
                    context.read("/Cube", "primvars:displayColor")
                assert closed_read.value.code == StatusCode.PRECONDITION_FAILED
                assert dict(closed_read.value.details).get("run_retired") is True
                with pytest.raises(StatusError) as closed_write:
                    cube.set_visibilities(np.array([[True]]))
                assert closed_write.value.code == StatusCode.PRECONDITION_FAILED
            finally:
                host.stop()
                worker.join()


_LIGHTS_USDA = SIMULATION_STAGE_HEADER + """def DomeLight "Unauthored"
{
}

def DomeLight "Authored"
{
    float guideRadius = 3
}

def Cube "Cube"
{
}
"""


def test_remote_context_reads_the_schema_fallback_of_values_the_host_lacks() -> None:
    """Verify a joined read returns the schema fallback for the prims whose value the host lacks, until one is written."""
    stage = make_usd_context(Backend.OVSTAGE)
    stage.create_from_string(_LIGHTS_USDA)
    _STAGES.append(stage)
    host = make_simulation(stage.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    hosted = make_local_context(stage.stage_id, Backend.OVSTAGE)
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        host.step(10_000_000)
        context = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
        context.create_from_string(_LIGHTS_USDA)
        context.finalize()
        # The host holds the authored radius only, and reads one value per prim.
        # One value per prim, with the unit component axis that host code's read of a declared float keeps.
        radii = context.read(["/Unauthored", "/Authored", "/Unauthored"], "guideRadius")
        assert radii.numpy().tolist() == [[100000.0], [3.0], [100000.0]]
        for paths, attribute in ((["/Missing"], "guideRadius"), (["/Cube"], "missing"), (["/Cube"], "guideRadius")):
            with pytest.raises(StatusError) as raised:
                context.read(paths, attribute)
            assert raised.value.code == StatusCode.INVALID_ARGUMENT and "absent" in raised.value.details, (
                paths,
                attribute,
            )
        # Written one row per prim, as the prim classes write a scalar, in float64, the host creates the radius with
        # its declared float type, not as an array of one double, so it reads in one column with the authored radius.
        context.write(["/Unauthored", "/Authored"], "guideRadius", np.array([[5.0], [6.0]]))
        host.step(10_000_000)
        radii = context.read(["/Unauthored", "/Authored"], "guideRadius").numpy()
        assert radii.dtype == np.float32
        # One value per prim, as host code reads a declared float, not an array of one float per prim.
        assert radii.shape == (2, 1)
        assert radii.tolist() == [[5.0], [6.0]]
        context.close()
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()


_ROBOTS = SIMULATION_STAGE_HEADER + """
def Xform "World"
{
    def Xform "A" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/A/Base>
            rel physics:body1 = </World/A/Link>
            float physxJoint:maxJointVelocity = 10
        }
        def PhysicsPrismaticJoint "Push" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/A/Link>
            rel physics:body1 = </World/A/End>
            float physxJoint:maxJointVelocity = 20
        }
    }

    def Xform "B" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "End" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/B/Base>
            rel physics:body1 = </World/B/Link>
            float physxJoint:maxJointVelocity = 30
        }
        def PhysicsPrismaticJoint "Push" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/B/Link>
            rel physics:body1 = </World/B/End>
            float physxJoint:maxJointVelocity = 40
        }
    }

    def Xform "C" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/C/Base>
            rel physics:body1 = </World/C/Link>
            float physxJoint:maxJointVelocity = 50
        }
    }

    def Xform "D" (prepend apiSchemas = ["PhysicsArticulationRootAPI"])
    {
        def Xform "Base" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def Xform "Link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {}
        def PhysicsPrismaticJoint "Slide" (prepend apiSchemas = ["PhysxJointAPI"])
        {
            rel physics:body0 = </World/D/Base>
            rel physics:body1 = </World/D/Link>
            float physxJoint:maxJointVelocity = 60
        }
    }
}
"""


def _articulation_reads(context: Any) -> dict[str, Any]:
    """Read the DOF velocity limits of the fixture's robots through a context, in every selection form.

    Args:
        context: The context to read through.

    Returns:
        Each form's values as their shape and a list, or the name of the exception it raised.
    """

    def outcome(read: Any) -> Any:
        try:
            value = read().numpy()
            return (value.shape, value.tolist())
        except Exception as error:  # noqa: BLE001 - the kind of failure is what is compared
            return type(error).__name__

    equal = Articulation(context, ["/World/A", "/World/B"])

    def unequal() -> Articulation:
        # Articulations of different DOF counts: a context with their topology refuses to wrap them, and every read
        # of them fails.
        return Articulation(context, ["/World/A", "/World/C"])

    forms: dict[str, Any] = {"whole": lambda: equal.get_dof_max_velocities()}
    for name, dofs in {"valid": [1, 0], "repeated": [1, 1], "negative": [-1], "past the end": [2], "empty": []}.items():
        forms[f"columns {name}"] = lambda dofs=dofs: equal.get_dof_max_velocities(dof_indices=np.array(dofs, np.int64))
        forms[f"one articulation, columns {name}"] = lambda dofs=dofs: equal.get_dof_max_velocities(
            indices=np.array([1], np.int64), dof_indices=np.array(dofs, np.int64)
        )
    # One DOF each: an array of one element per articulation keeps its axis.
    single = Articulation(context, ["/World/C", "/World/D"])
    forms["one DOF each, whole"] = lambda: single.get_dof_max_velocities()
    forms["one DOF each, columns"] = lambda: single.get_dof_max_velocities(dof_indices=np.array([0, 0], np.int64))
    forms["unequal counts whole"] = lambda: unequal().get_dof_max_velocities()
    forms["unequal counts, columns"] = lambda: unequal().get_dof_max_velocities(dof_indices=np.array([0], np.int64))
    attribute = "articulation:dof-max-velocities"
    both = ["/World/A", "/World/C"]
    forms["unequal counts, read"] = lambda: context.read(both, attribute)
    forms["unequal counts, read_columns"] = lambda: context.read_columns(both, attribute, [0])
    return {name: outcome(read) for name, read in forms.items()}


# The outcomes a joined context's DOF selections gave alike on a host served with its context and on one served
# without it, frozen before every server served through its context.
_FROZEN_DOF_OUTCOMES: dict[str, Any] = {
    "whole": ((2, 2), [[10.0, 20.0], [30.0, 40.0]]),
    "columns valid": ((2, 2), [[20.0, 10.0], [40.0, 30.0]]),
    "one articulation, columns valid": ((1, 2), [[40.0, 30.0]]),
    "columns repeated": ((2, 2), [[20.0, 20.0], [40.0, 40.0]]),
    "one articulation, columns repeated": ((1, 2), [[40.0, 40.0]]),
    "columns negative": ((2, 1), [[20.0], [40.0]]),
    "one articulation, columns negative": ((1, 1), [[40.0]]),
    "columns past the end": "IndexError",
    "one articulation, columns past the end": "IndexError",
    "columns empty": ((2, 0), [[], []]),
    "one articulation, columns empty": ((1, 0), [[]]),
    "one DOF each, whole": ((2, 1), [[50.0], [60.0]]),
    "one DOF each, columns": ((2, 2), [[50.0, 50.0], [60.0, 60.0]]),
    "unequal counts whole": "StatusError",
    "unequal counts, columns": "StatusError",
    "unequal counts, read": "StatusError",
    "unequal counts, read_columns": "StatusError",
}


def test_dof_selections_of_an_articulation_property_read_alike_through_a_joined_and_the_hosts_context() -> None:
    """Verify a joined context's DOF selections of an articulation property match the host's own context.

    Whole reads and DOF selections that are valid, repeated, negative, empty or past the end give the same values, or
    the same kind of failure, through a joined context of a host served with its context and through the host's own
    context, as they gave on hosts served with and without their context. Articulations of different DOF counts fail;
    only the kind of failure is compared.
    """
    hosted = make_local_context()
    hosted.create_from_string(_ROBOTS)
    hosted.finalize()
    host = make_simulation(hosted.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        host.step(20_000_000)
        joined = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
        joined.create_from_string(_ROBOTS)
        joined.finalize()
        outcomes = _articulation_reads(joined)
        assert outcomes == _FROZEN_DOF_OUTCOMES
        # The host's own context reads them as the joined one does.
        assert _articulation_reads(hosted) == outcomes
        joined.close()
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()
        hosted.close()


@pytest.mark.parametrize("masked", [False, True], ids=["whole", "masked"])
@pytest.mark.parametrize("stepped", [False, True], ids=["created", "paused"])
def test_a_joined_context_writes_an_articulation_property_to_the_joints_of_the_hosts_articulations(
    stepped: bool, masked: bool
) -> None:
    """Verify an articulation property a joined context writes reaches the joints of the host's articulations.

    The joined context sends the property as given, and the host's context writes it to the joints' columns, as for
    host code, and derives the property for a read without a time. The write takes effect at the host's next step,
    before which the host may not have started.

    Args:
        stepped: Whether the host has completed steps when the context joins.
        masked: Whether the write is a masked update of some DOFs.
    """
    attribute = "articulation:dof-max-velocities"
    roots = ["/World/A", "/World/B"]
    hosted = make_local_context()
    hosted.create_from_string(_ROBOTS)
    hosted.finalize()
    host = make_simulation(hosted.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        if stepped:
            host.step(20_000_000)
        joined = make_remote_context(connect(f"127.0.0.1:{listener.port}"), "sim")
        joined.create_from_string(_ROBOTS)
        joined.finalize()
        if masked:
            # Each DOF pairs its value with a flag; only /World/A/Slide and /World/B/Push are written.
            joined.write(roots, f"{attribute}:masked", np.array([[[5, 1], [0, 0]], [[0, 0], [8, 1]]], np.float32))
            written = {"/World/A/Slide": 5.0, "/World/B/Push": 8.0}
            expected = [[5.0, 20.0], [30.0, 8.0]]
        else:
            joined.write(roots, attribute, np.array([[1, 2], [3, 4]], np.float32))
            written = {"/World/A/Slide": 1.0, "/World/A/Push": 2.0, "/World/B/Slide": 3.0, "/World/B/Push": 4.0}
            expected = [[1.0, 2.0], [3.0, 4.0]]
        host.step(20_000_000)
        # The host's run stores the limits on the joints, where its context reads them, and no column of the property,
        # which the context derives from them.
        stored = {joint: read_stored_column(hosted.stage_pointer, joint, "newton:velocityLimit") for joint in written}
        assert all(column is not None for column in stored.values()), stored
        assert {joint: column[0].tolist() for joint, column in stored.items()} == {
            joint: [value] for joint, value in written.items()
        }
        np.testing.assert_array_equal(hosted.read(roots, attribute).numpy(), expected)
        assert [read_stored_column(hosted.stage_pointer, root, attribute) for root in roots] == [None, None]
        joined.close()
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()
        hosted.close()


class _PythonEngineView(EntityView):
    """Rigid-body view whose ``velocities`` getter and setter run Python, so they need the host thread's lock."""

    def __init__(self, selection: list[str], written: list[np.ndarray]) -> None:
        super().__init__(selection)
        self.count = len(selection)
        spec = registration.TensorSpecification(dtype=wp.float32, shape_hint=[self.count, 6], device="cpu")
        self._register_implementation(
            "velocities",
            registration.ImplementationKind.Get,
            lambda indices, out: np.full((self.count, 6), 2.0, np.float32),
            spec,
        )
        self._register_implementation(
            "velocities",
            registration.ImplementationKind.Set,
            lambda data, indices: written.append(np.from_dlpack(data).copy()),
            spec,
        )


@pytest.fixture
def python_engine() -> Iterator[list[np.ndarray]]:
    """Register a mock engine whose rigid-body views run Python getters and setters, for the duration of a test.

    Yields:
        The values written to the mock engine's setters, while it is registered.
    """
    engine = "remote-context-python-engine"
    simulation_id = registration.register_simulation(registration.SimulationBackend(), engine)
    assert PhysicsManager.get_instance().switch_physics_engine(engine)
    registry = registration.get_registry()
    written: list[np.ndarray] = []
    registry.register_entity(
        engine,
        "rigid-body",
        lambda selection, options=None: _PythonEngineView(selection, written),
    )
    registry.register_entity_type_resolver(engine, lambda selection: ["rigid-body"])
    yield written
    registry.unregister_entity(engine, "rigid-body")
    registry.unregister_entity_type_resolver(engine)
    registration.unregister_simulation(simulation_id)


def test_a_prim_reads_engine_data_that_python_serves_from_a_context_host_in_the_same_process(
    python_engine: list[np.ndarray],
) -> None:
    """Verify a prim method that holds the interpreter lock reads engine data a same-process host serves in Python.

    The host's server reads the value from its context, whose engine getter runs Python on the server's thread. The
    caller's thread holds the interpreter lock when the prim method calls the host, so the call must release it while
    it waits, or the getter waits for it until the call's deadline.

    Args:
        python_engine: Active mock physics engine.
    """
    hosted = make_local_context()
    hosted.create_from_string(SIMULATION_STAGE_HEADER + 'def Cube "A" {}\ndef Cube "B" {}\n')
    hosted.finalize()
    host = make_simulation(hosted.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        host.step(20_000_000)
        context = make_remote_context(
            connect(f"127.0.0.1:{listener.port}"),
            "sim",
            stage_free=True,
            deadline_ns=5_000_000_000,
        )
        values = Prim(context, ["/A", "/B"]).get_attribute_values("velocities")
        np.testing.assert_array_equal(values.numpy(), np.full((2, 6), 2.0, np.float32))
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()
        hosted.close()


def test_a_prim_writes_engine_data_that_python_takes_on_a_paused_context_host_in_the_same_process(
    python_engine: list[np.ndarray],
) -> None:
    """Verify a prim method that holds the interpreter lock writes engine data a paused same-process host takes in Python.

    The paused host's server writes the value through its context at once, whose engine setter runs Python on the
    server's thread. The caller's thread holds the interpreter lock when the prim method calls the host, so the call
    must release it while it waits, or the setter waits for it until the call's deadline.

    Args:
        python_engine: Values written to the active mock physics engine.
    """
    hosted = make_local_context()
    hosted.create_from_string(SIMULATION_STAGE_HEADER + 'def Cube "A" {}\ndef Cube "B" {}\n')
    hosted.finalize()
    host = make_simulation(hosted.stage_id)
    host.create()
    host.attach_participant("clock", position=1)
    clock = host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
    worker = threading.Thread(target=lambda: [None for _ in iter(clock.step, False)])
    worker.start()
    listener = GrpcListener.create(GrpcListenerConfig())
    server = SimulationServer.start(host, hosted, SimulationServerConfig("sim", [listener]))
    try:
        host.step(20_000_000)
        context = make_remote_context(
            connect(f"127.0.0.1:{listener.port}"),
            "sim",
            stage_free=True,
            deadline_ns=5_000_000_000,
        )
        velocities = np.full((2, 6), 3.0, np.float32)
        Prim(context, ["/A", "/B"]).set_attribute_values("velocities", velocities)
        assert len(python_engine) == 1
        np.testing.assert_array_equal(python_engine[0], velocities)
    finally:
        host.stop()
        worker.join()
        server.shutdown()
        host.close()
        hosted.close()


class _StatefulBodyView(EntityView):
    """Rigid-body view that keeps its velocities and poses, and counts each call of their Python getters and setters.

    It also serves ``limits``, two rows of two numbers per body, which the wire carries as ``float2[]`` to a client that
    opts in to the host's context, and ``links``, two rows of seven numbers, which no type the wire carries fits.
    """

    def __init__(self, selection: list[str], state: dict[str, Any]) -> None:
        super().__init__(selection, resolved_prim_paths=selection)
        count = self.count = len(selection)
        for name, shape in (
            ("velocities", [count, 6]),
            ("transforms", [count, 7]),
            ("limits", [count, 2, 2]),
            ("links", [count, 2, 7]),
        ):
            spec = registration.TensorSpecification(dtype=wp.float32, shape_hint=shape, device="cpu")
            state.setdefault(name, np.zeros(shape, np.float32))

            def get(indices: Any, out: Any, name: str = name) -> np.ndarray:
                state["gets"].append(name)
                return state[name].copy()

            def set_(data: Any, indices: Any, name: str = name) -> None:
                if name in state.get("failing", ()):
                    raise RuntimeError(f"the engine refuses {name}")
                state[name] = np.from_dlpack(data).copy()
                state["calls"].append(name)

            self._register_implementation(name, registration.ImplementationKind.Get, get, spec)
            self._register_implementation(name, registration.ImplementationKind.Set, set_, spec)


class _Execution:
    """Execution of the stateful test engine: it attaches to the host's stage and never steps."""

    def initialize(self, handle: int, stage_id: int, input_ordinal: int, output_ordinal: int) -> None:
        pass

    def execute(self, time: int, elapsed: int, input_ordinal: int, output_ordinal: int) -> bool:
        return False

    def close(self) -> None:
        pass


_STATEFUL_SCENE = (
    SIMULATION_STAGE_HEADER
    + 'def Cube "A" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])\n{\n}\n'
    + 'def Cube "B" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])\n{\n}\n'
    + 'def Cube "Plain"\n{\n}\n'
)


class _StatefulHost:
    """A host in this process that simulates its stage with the stateful test engine and serves it.

    The engine resolves every selection as rigid bodies, except one with ``/Plain``, which it finds no entity for. A
    clock at position 1 holds each activation open until released, so the host serves other processes' calls as calls
    outside an activation during a run, and physics, at position 2, cannot step during them.

    Args:
        slot: A participant slot to attach at position 3, with an initialization activation, or None.
    """

    def __init__(self, slot: str | None = None) -> None:
        import ovstage
        from isaacsim.physics.manager import PhysicsConfig, make_physics
        from isaacsim.usd.ovstage import register_population

        self.engine = "remote-context-stateful-engine"
        # Created first, as it can fail without anything to release; what follows is released by close() on failure.
        self.listener = GrpcListener.create(GrpcListenerConfig())
        try:
            # The test selects its engine for the process; the engines active before it are active again afterwards.
            self._active = [
                simulation
                for simulation in registration.get_simulation_ids()
                if registration.is_simulation_active(simulation)
            ]
            backend = registration.SimulationBackend()
            backend.execution_factory = _Execution
            self._simulation_id = registration.register_simulation(backend, self.engine)
            register_population(self.engine, ovstage.population.Desc())
            assert PhysicsManager.get_instance().switch_physics_engine(self.engine)
            self.registry = registration.get_registry()
            self.state: dict[str, Any] = {"calls": [], "gets": []}
            self.registry.register_entity(
                self.engine,
                "rigid-body",
                lambda selection, options=None: _StatefulBodyView(selection, self.state),
            )
            self.registry.register_entity_type_resolver(
                self.engine,
                lambda selection: [] if "/Plain" in selection else ["rigid-body"],
            )
            self.hosted = make_local_context()
            self.hosted.create_from_string(_STATEFUL_SCENE)
            self.hosted.finalize()
            self.host = make_simulation(self.hosted.stage_id)
            self.host.create()
            config = PhysicsConfig()
            config.engine = self.engine
            self.physics = make_physics(config)
            self.host.attach_participant("clock", position=1)
            self.host.attach_participant("physics", self.physics, position=2)
            if slot is not None:
                self.host.attach_participant(slot, position=3, initialization=True)
            self.clock = self.host.bind_view(SimulationViewContext("clock", rate=RationalRate(100)))
            self.opened = threading.Event()
            self.proceed = threading.Event()
            self.stopping = threading.Event()
            self._worker = threading.Thread(target=self._tick)
            self._worker.start()
            self.server = SimulationServer.start(self.host, self.hosted, SimulationServerConfig("sim", [self.listener]))
            self.address = f"127.0.0.1:{self.listener.port}"
        except BaseException:
            self.close()
            raise

    def _tick(self) -> None:
        while self.clock.step():
            self.opened.set()
            if not self.stopping.is_set():
                self.proceed.wait()
                self.proceed.clear()

    def step_until(self, condition: Callable[[], bool], steps: int = 10) -> None:
        """Release the clock's activations one at a time until @p condition holds, physics stepping between them.

        Args:
            condition: What physics' steps make true.
            steps: The most clock activations to release.
        """
        for _ in range(steps):
            if condition():
                return
            self.opened.clear()
            self.proceed.set()
            assert self.opened.wait(timeout=30)
        assert condition()

    def connect(self, **options: Any) -> RemoteContext:
        """Join the host from a context of another process, with a long deadline.

        Args:
            **options: Options of `make_remote_context`, such as ``stage_free=True``.

        Returns:
            The context.
        """
        return make_remote_context(connect(self.address), "sim", deadline_ns=10_000_000_000, **options)

    def close(self) -> None:
        """Stop the run and release everything this host registered, also what a failed construction got to."""
        from isaacsim.usd.ovstage import unregister_population

        has = self.__dict__.__contains__
        if has("_worker"):
            self.stopping.set()
            self.proceed.set()
            self.host.stop()
            self._worker.join()
        if has("server"):
            self.server.shutdown()
        if has("host"):
            self.host.close()
        if has("physics"):
            self.physics.close()
        if has("hosted"):
            self.hosted.close()
        if has("registry"):
            self.registry.unregister_entity(self.engine, "rigid-body")
            self.registry.unregister_entity_type_resolver(self.engine)
        if has("_simulation_id"):
            unregister_population(self.engine)
            registration.unregister_simulation(self._simulation_id)
        for simulation in self.__dict__.get("_active", []):
            registration.activate_simulation(simulation)


@pytest.fixture
def stateful_host() -> Iterator[_StatefulHost]:
    """A running host whose clock's first activation is open (`_StatefulHost`).

    Yields:
        The host.
    """
    host = _StatefulHost()
    try:
        host.host.play()
        assert host.opened.wait(timeout=30)
        assert host.host.state == SimulationState.RUNNING
        yield host
    finally:
        host.close()


def test_engine_writes_from_other_processes_during_a_run_reach_the_engine_at_physics_next_step(
    stateful_host: _StatefulHost,
) -> None:
    """File a remote client's engine writes during a run, which the host's physics applies before its next step.

    A stage-free and a joined context send both velocity components of `RigidBody.set_velocities` as one batch, which
    the engine takes with one setter call. A full packed
    pose from a stage-free context is filed too. The clock's activation is held open meanwhile, so the host serves the
    calls as calls outside an activation during a run: physics cannot step, and the writes stay filed until the clock
    is released and physics takes its first step after it.
    """
    state = stateful_host.state
    stage_free = stateful_host.connect(stage_free=True)
    joined = stateful_host.connect()
    try:
        joined.create_from_string(_STATEFUL_SCENE)
        joined.finalize()
        linear = np.array([1.0, 2.0, 3.0], np.float32)
        angular = np.array([0.5, 0.25, 0.125], np.float32)
        for context in (stage_free, joined):
            state["calls"].clear()
            state["velocities"] = np.zeros((1, 6), np.float32)
            RigidBody(context, "/A").set_velocities(linear, angular)
            # The clock's activation stays open: physics did not step, so the writes are filed, not applied.
            assert state["calls"] == []
            assert stateful_host.host.state == SimulationState.RUNNING
            stateful_host.step_until(lambda: bool(state["calls"]))
            assert state["calls"] == ["velocities"]
            np.testing.assert_allclose(state["velocities"][0, :3], linear)
            assert np.all(state["velocities"][0, 3:] != 0)
        state["calls"].clear()
        pose = np.array([[1.0, 2.0, 3.0, 0.0, 0.0, 0.0, 1.0]], np.float32)
        stage_free.write("/A", "rigid-body:transforms", pose)
        assert state["calls"] == []
        stateful_host.step_until(lambda: bool(state["calls"]))
        assert state["calls"] == ["transforms"]
        np.testing.assert_array_equal(state["transforms"], pose)
    finally:
        joined.close()
        stage_free.close()


def test_a_joined_participants_batch_applies_whole_at_physics_next_step() -> None:
    """A joined participant's two-column batch in its activation is filed whole, and physics' next step applies it.

    ``RigidBody.set_velocities`` on a joined context writes the two velocity components as one batch. Written in one
    activation of a participant after physics, it is filed, and physics' next step applies it with one setter call:
    the first activation that sees a write applied sees both components.
    """
    hosted = _StatefulHost(slot="remote")
    joined = hosted.connect()
    view = hosted.host.bind_view(SimulationViewContext("remote", rate=RationalRate(100)))
    seen: list[Any] = []

    def participate() -> None:
        try:
            # The initialization activation, then the activation at time zero, after physics' time-zero step.
            assert view.step() and view.step()
            RigidBody(joined, "/A").set_velocities(
                np.array([[1.0, 2.0, 3.0]], np.float32), np.array([[0.0, 0.0, 1.0]], np.float32)
            )
            seen.append(list(hosted.state["calls"]))
            # The first activation after physics applied anything sees what one physics step applied.
            while view.step():
                if hosted.state["calls"] and len(seen) == 1:
                    seen.append(list(hosted.state["calls"]))
        except BaseException as error:  # noqa: BLE001 - reported by the test thread
            seen.append(error)

    worker = threading.Thread(target=participate)
    worker.start()
    try:
        hosted.host.play()
        assert hosted.opened.wait(timeout=30)
        joined.create_from_string(_STATEFUL_SCENE)
        joined.finalize()
        hosted.step_until(lambda: len(seen) >= 2, steps=20)
    finally:
        hosted.close()
        worker.join(timeout=30)
        joined.close()
    assert seen[:2] == [[], ["velocities"]], seen
    np.testing.assert_allclose(hosted.state["velocities"], [[1.0, 2.0, 3.0, 0.0, 0.0, 1.0]])


def test_a_filed_write_whose_setter_throws_is_counted_as_failed_and_the_run_steps_on(
    stateful_host: _StatefulHost,
) -> None:
    """A Python engine's setter that throws when physics applies a filed write fails that write only.

    The write was accepted at the call, so its failure is counted when physics applies it: a single write as failed, a
    batch as failed and possibly partial, as the engine may have applied the columns before the failing one. The run
    steps on, and a later write is applied.
    """
    from isaacsim.context.local import run_command_statistics

    state = stateful_host.state
    context = stateful_host.hosted

    def statistics() -> dict[str, int]:
        return run_command_statistics(context.stage_id)

    state["failing"] = {"velocities"}
    context.write("/A", "velocities", np.ones((1, 6), np.float32))
    stateful_host.step_until(lambda: statistics()["failed"] == 1)
    assert statistics()["failed_possibly_partial"] == 0, statistics()
    context.write_batch(
        [
            (["/A"], "velocities", np.ones((1, 6), np.float32)),
            (["/B"], "velocities", np.ones((1, 6), np.float32)),
        ]
    )
    stateful_host.step_until(lambda: statistics()["failed"] == 2)
    assert statistics()["failed_possibly_partial"] == 1, statistics()
    state["failing"] = set()
    state["calls"].clear()
    context.write("/A", "velocities", np.full((1, 6), 2.0, np.float32))
    stateful_host.step_until(lambda: bool(state["calls"]))
    assert state["calls"] == ["velocities"]
    assert stateful_host.host.state == SimulationState.RUNNING
    assert statistics()["pending"] == 0, statistics()


def test_engine_reads_from_other_processes_during_a_run_come_from_the_engine_at_once(
    stateful_host: _StatefulHost,
) -> None:
    """Read engine data from other processes during a run from the host's engine, attached in its process.

    Single reads and `RigidBody.get_velocities`, which reads both velocity components as one table, come from the
    engine's state, never from the stage. Engine data that physics does not find for a selection is refused as during a
    run. Untyped rows of two numbers travel as a tuple array, and a value no type the wire carries fits is refused, so
    neither is derived from the stage instead.
    """
    state = stateful_host.state
    state["velocities"] = np.array([[1.0, 2.0, 3.0, 0.5, 0.25, 0.125]], np.float32)
    state["limits"] = np.array([[[-1.0, 1.0], [-2.0, 2.0]]], np.float32)
    stage_free = stateful_host.connect(stage_free=True)
    joined = stateful_host.connect()
    try:
        joined.create_from_string(_STATEFUL_SCENE)
        joined.finalize()
        for context in (stage_free, joined):
            np.testing.assert_array_equal(context.read("/A", "velocities").numpy(), state["velocities"])
            # Both components come from one engine read.
            state["gets"].clear()
            linear, angular = RigidBody(context, "/A").get_velocities()
            np.testing.assert_array_equal(np.asarray(linear).ravel(), state["velocities"][0, :3])
            np.testing.assert_array_equal(np.asarray(angular).ravel(), state["velocities"][0, 3:])
            assert state["gets"] == ["velocities"]
            for selection in (["/A", "/Plain"], ["/Plain", "/A"]):
                with pytest.raises(StatusError) as refused:
                    context.read(selection, "velocities")
                assert refused.value.code == StatusCode.PRECONDITION_FAILED, refused.value
                assert "unavailable outside a participant" in str(refused.value)
            np.testing.assert_array_equal(context.read("/A", "limits").numpy(), state["limits"])
            with pytest.raises(StatusError) as uncarried:
                context.read("/A", "links")
            assert uncarried.value.code == StatusCode.NOT_SUPPORTED, uncarried.value
            assert "running engine" in str(uncarried.value)
        # The clock's activation stayed open: physics did not step during the reads.
        assert stateful_host.host.state == SimulationState.RUNNING
    finally:
        joined.close()
        stage_free.close()


def test_a_remote_participants_initialization_reads_engine_data_from_the_engine() -> None:
    """Read engine data from another process in a participant's initialization activation, once physics attached.

    Participants initialize in position order, so physics at position 2 has attached when the slot at 3 initializes.
    The participant's calls are plain calls to the host's context outside its activations during the run's first start,
    which read the engine's state as during the run; no physics step waits while the initialization is open. A read
    whose path list also names ``/__sp`` reads one sealed state, the initial world at that time, so the engine is not
    read and its data is refused, as the published state refuses it.
    """
    hosted = _StatefulHost(slot="remote")
    velocities = np.array([[4.0, 5.0, 6.0, 0.0, 0.0, 1.0]], np.float32)
    hosted.state["velocities"] = velocities
    stage_free = hosted.connect(stage_free=True)
    view = hosted.host.bind_view(SimulationViewContext("remote", rate=RationalRate(100)))
    seen: list[Any] = []

    def participate() -> None:
        try:
            # The first step is the initialization activation, at time -1.
            if view.step():
                seen.append((view.current_time, stage_free.read("/A", "velocities").numpy().copy()))
                gets = len(hosted.state["gets"])
                try:
                    stage_free.read(["/__sp", "/A"], "velocities")
                    seen.append((view.current_time, None))
                except StatusError as error:
                    seen.append((view.current_time, error))
                seen.append(hosted.state["gets"][gets:])
            while view.step():
                pass
        except BaseException as error:  # noqa: BLE001 - reported by the test thread
            seen.append(error)

    worker = threading.Thread(target=participate)
    worker.start()
    try:
        hosted.host.play()
        assert hosted.opened.wait(timeout=30)
    finally:
        hosted.close()
        worker.join(timeout=30)
        stage_free.close()
    assert len(seen) == 3 and not isinstance(seen[0], BaseException), f"initialization: the reads failed: {seen}"
    time_of, values = seen[0]
    assert time_of == -1, f"initialization: the first activation was at {time_of}"
    np.testing.assert_array_equal(values, velocities)
    time_of, refused = seen[1]
    assert time_of == -1, f"initialization: the second read was at {time_of}"
    assert isinstance(refused, StatusError), f"a path list naming /__sp read the engine: {refused}"
    assert refused.code == StatusCode.PRECONDITION_FAILED
    assert dict(refused.details) == {"simulation_running": True}
    assert seen[2] == [], f"a path list naming /__sp called the engine's getters: {seen[2]}"
