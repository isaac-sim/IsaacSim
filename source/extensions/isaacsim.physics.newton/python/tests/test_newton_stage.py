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

"""Verify Newton simulation stage lifecycle behavior."""

import math
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import carb
import isaacsim.core.experimental.utils.app as app_utils
import newton
import numpy as np
import omni.kit.test
import omni.timeline
import omni.usd
import usdrt
import warp as wp
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.physics.newton import (
    MuJoCoSolverConfig,
    NewtonConfig,
    NewtonSolverOutputConfig,
    XPBDSolverConfig,
    acquire_stage,
    switch_newton_solver,
)
from isaacsim.physics.newton.impl import carb_config
from isaacsim.physics.newton.impl.newton_stage import NewtonStage
from isaacsim.physics.newton.impl.solvers.mujoco import MuJoCoSolverAdapter
from isaacsim.physics.newton.impl.usd import UsdManager
from isaacsim.physics.newton.impl.utils import create_solver_adapter, newton_solver_to_api_schema
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdPhysics


class TestJointForceObservables(omni.kit.test.AsyncTestCase):
    """Keep first-use force reporting compatible with solver-owned observables."""

    def test_first_use_preserves_existing_observable_buffers(self) -> None:
        """Request native joint forces without replacing cached acceleration or contact arrays."""
        self.addCleanup(wp.set_device, wp.get_device())
        wp.set_device("cpu")
        config = NewtonConfig(
            solver_cfg=XPBDSolverConfig(),
            solver_outputs=NewtonSolverOutputConfig(body_acceleration=True),
        )
        adapter = create_solver_adapter(config)
        builder = newton.ModelBuilder()
        builder.add_body(mass=1.0, inertia=wp.mat33(1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0))
        adapter.bind_model(builder.finalize("cpu"))
        adapter.initialize_solver()
        acceleration = adapter.body_qdd
        contacts = adapter.contact_f
        self.assertIsNotNone(acceleration)
        self.assertIsNotNone(contacts)
        acceleration.fill_(wp.spatial_vector(1.0, 2.0, 3.0, 4.0, 5.0, 6.0))

        stage = NewtonStage.__new__(NewtonStage)
        stage.model = adapter.model
        stage.state_0 = adapter.model.state()
        stage.state_1 = adapter.model.state()
        stage.solver_adapter = adapter
        stage.graph = object()
        stage._joint_force_output_requested = False

        self.assertTrue(stage.ensure_joint_force_output())
        self.assertIs(adapter.body_qdd, acceleration)
        self.assertIs(adapter.contact_f, contacts)
        np.testing.assert_array_equal(acceleration.numpy()[0], [1, 2, 3, 4, 5, 6])
        np.testing.assert_array_equal(adapter.body_parent_f.numpy(), 0.0)
        self.assertTrue(adapter.observables.is_requested(newton.solvers.SolverBase.ObservableKind.BODY_PARENT_F))
        adapter.solver.validate_observables(adapter.observables, adapter.contacts)
        self.assertTrue(stage._joint_force_output_requested)
        self.assertIsNone(stage.graph)

        force_buffer = adapter.body_parent_f
        graph = object()
        stage.graph = graph
        self.assertTrue(stage.ensure_joint_force_output())
        self.assertIs(adapter.body_parent_f, force_buffer)
        self.assertIs(stage.graph, graph)


class TestNewtonStageCoordinates(omni.kit.test.AsyncTestCase):
    """Keep solver, Fabric, and USD world coordinates consistent."""

    async def setUp(self) -> None:
        """Create an isolated Newton lifecycle without advancing the app timeline."""
        settings = carb.settings.get_settings()
        capture_setting = "/exts/isaacsim.physics.newton/capture_graph_physics_step"
        self.addCleanup(settings.set, capture_setting, settings.get(capture_setting))
        self.addCleanup(wp.set_device, wp.get_device())
        self.lifecycle = NewtonStage(
            NewtonConfig(use_cuda_graph=False, disable_physx_fabric_tracker=False), device="cpu"
        )

    async def tearDown(self) -> None:
        """Release the model and timeline subscription before closing USD."""
        self.lifecycle.init()
        self.lifecycle.timeline_event_sub = None
        if omni.usd.get_context().get_stage() is not None:
            await omni.usd.get_context().close_stage_async()

    async def _create_scene(self, axis: str | None, solver: str = "mujoco") -> UsdPhysics.Scene:
        """Create a meter-scale stage with a selected solver and zero gravity.

        Args:
            axis: Stage up axis, or None to use USD's fallback.
            solver: Newton solver identifier.

        Returns:
            The authored physics scene.
        """
        self.lifecycle.init()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        if axis is not None:
            UsdGeom.SetStageUpAxis(self.stage, axis)
        else:
            self.stage.ClearMetadata("upAxis")
            self.assertFalse(self.stage.HasAuthoredMetadata("upAxis"))
        scene = UsdPhysics.Scene.Define(self.stage, "/World/PhysicsScene")
        scene.GetPrim().ApplyAPI("NewtonSceneAPI")
        self.assertTrue(switch_newton_solver(solver, scene.GetPrim()))
        scene.CreateGravityMagnitudeAttr(0.0)
        return scene

    def _add_cube(self, path: str, position: Gf.Vec3d, dynamic: bool = True) -> UsdGeom.Cube:
        """Add a small collider with an explicit mass for dynamic bodies.

        Args:
            path: Cube prim path.
            position: Cube translation in its parent's coordinates.
            dynamic: Whether to add rigid-body and mass APIs.

        Returns:
            The authored cube.
        """
        cube = UsdGeom.Cube.Define(self.stage, path)
        cube.GetSizeAttr().Set(0.2)
        cube.AddTranslateOp().Set(position)
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        collision = PhysxSchema.PhysxCollisionAPI.Apply(cube.GetPrim())
        collision.CreateContactOffsetAttr(0.001)
        collision.CreateRestOffsetAttr(0.0)
        if dynamic:
            UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
            UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)
        return cube

    def _initialize(self, device: str) -> None:
        """Initialize the full import, solver, and Fabric path.

        Args:
            device: Warp device on which to initialize the simulation.
        """
        self.lifecycle.initialize_newton(device)
        self.assertTrue(self.lifecycle.initialized)
        self.assertIsNotNone(self.lifecycle.model)

    def _assert_fabric_pose(self, path: str, expected: Gf.Matrix4d) -> None:
        """Compare the rendered world matrix, including rotation and translation.

        Args:
            path: Body prim path.
            expected: Expected stage-space world matrix.
        """
        fabric = usdrt.Usd.Stage.Attach(omni.usd.get_context().get_stage_id())
        actual = fabric.GetPrimAtPath(path).GetAttribute("omni:fabric:worldMatrix").Get()
        np.testing.assert_allclose(np.array(actual), np.array(expected), rtol=0.0, atol=2e-5)

    async def test_import_preserves_stage_coordinates(self) -> None:
        """Preserve nonidentity nested poses for explicit and fallback USD up axes."""
        for axis in ("Y", "Z", None):
            for solver in ("mujoco", "xpbd", "kamino"):
                for device in ("cpu", "cuda:0"):
                    with self.subTest(axis=axis, solver=solver, device=device):
                        await self._create_scene(axis, solver)
                        parent = UsdGeom.Xform.Define(self.stage, "/World/Parent")
                        parent.AddTranslateOp().Set(Gf.Vec3d(1, 2, 3))
                        parent.AddRotateXYZOp().Set(Gf.Vec3f(17, 29, 41))
                        cube = self._add_cube("/World/Parent/Cube", Gf.Vec3d(2, 3, 4))
                        expected = cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                        self._initialize(device)
                        self._assert_fabric_pose(str(cube.GetPath()), expected)
                        self.assertEqual(str(self.lifecycle.model.up_axis), UsdGeom.GetStageUpAxis(self.stage))

    async def test_flattened_import_preserves_stage_coordinates(self) -> None:
        """Apply the same coordinate policy on the composition-cycle retry path."""
        add_usd = newton.ModelBuilder.add_usd
        for axis in ("Y", "Z"):
            with self.subTest(axis=axis):
                await self._create_scene(axis)
                cube = self._add_cube("/World/Cube", Gf.Vec3d(1, 2, 3))
                expected = cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                sources = []

                def import_after_cycle(builder: newton.ModelBuilder, source: Usd.Stage, **kwargs: object) -> dict:
                    sources.append(source)
                    if len(sources) == 1:
                        raise RuntimeError("Cycle detected")
                    return add_usd(builder, source=source, **kwargs)

                with patch.object(newton.ModelBuilder, "add_usd", new=import_after_cycle):
                    self._initialize("cpu")
                self.assertEqual(len(sources), 2)
                self.assertIsNot(sources[0], sources[1])
                self._assert_fabric_pose(str(cube.GetPath()), expected)

    async def test_gravity_and_contacts_use_stage_coordinates(self) -> None:
        """Fall along authored gravity and support a resting body on a stage-aligned floor."""
        for axis, up in (("Y", 1), ("Z", 2)):
            for solver in ("mujoco", "xpbd", "kamino"):
                for device in ("cpu", "cuda:0"):
                    with self.subTest(axis=axis, solver=solver, device=device):
                        scene = await self._create_scene(axis, solver)
                        direction = Gf.Vec3f(0)
                        direction[up] = -1
                        scene.CreateGravityDirectionAttr(direction)
                        scene.GetGravityMagnitudeAttr().Set(9.81)
                        position = Gf.Vec3d(0)
                        position[up] = 2
                        cube = self._add_cube("/World/Cube", position)
                        floor_position = Gf.Vec3d(0)
                        floor_position[up] = -0.1
                        floor = self._add_cube("/World/Floor", floor_position, dynamic=False)
                        scale = Gf.Vec3f(50)
                        scale[up] = 1
                        floor.AddScaleOp().Set(scale)
                        self._initialize(device)
                        np.testing.assert_allclose(self.lifecycle.model.gravity.numpy()[0], direction * 9.81, atol=1e-5)
                        for _ in range(10):
                            self.lifecycle.simulate(num_substeps=4, dt=0.01)
                        velocity = self.lifecycle.state_0.body_qd.numpy()[0, :3]
                        np.testing.assert_allclose(velocity, direction * 0.981, atol=1e-4)
                        # Start at rest to isolate contact coordinates from impact response.
                        self.lifecycle.init()
                        position[up] = 0.1
                        cube.GetOrderedXformOps()[0].Set(position)
                        self._initialize(device)
                        for _ in range(100):
                            self.lifecycle.simulate(num_substeps=4, dt=0.01)
                        actual_position = self.lifecycle.state_0.body_q.numpy()[0, :3]
                        self.assertAlmostEqual(actual_position[up], 0.1, delta=0.04)
                        np.testing.assert_allclose(np.delete(actual_position, up), [0, 0], atol=1e-4)
                        self.lifecycle.update_fabric_attrs()
                        expected = Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(*actual_position.astype(float)))
                        self._assert_fabric_pose(str(cube.GetPath()), expected)

    async def test_joint_writeback_and_reinitialization_preserve_stage_coordinates(self) -> None:
        """Drive a hinge and reimport authored or preserved poses after Stop."""
        for axis, up in (("Y", 1), ("Z", 2)):
            for device in ("cpu", "cuda:0"):
                with self.subTest(axis=axis, device=device):
                    await self._create_scene(axis)
                    position = Gf.Vec3d(0)
                    position[up] = 2
                    base = UsdGeom.Xform.Define(self.stage, "/World/Base")
                    base.AddTransformOp().Set(Gf.Matrix4d(1).SetTranslate(position))
                    UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
                    mass = UsdPhysics.MassAPI.Apply(base.GetPrim())
                    mass.CreateMassAttr(1.0)
                    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1))
                    fixed = UsdPhysics.FixedJoint.Define(self.stage, "/World/Fixed")
                    fixed.CreateBody1Rel().SetTargets([base.GetPath()])
                    fixed.CreateLocalPos0Attr(Gf.Vec3f(position))
                    UsdPhysics.ArticulationRootAPI.Apply(fixed.GetPrim())
                    cube = self._add_cube("/World/Cube", position)
                    cube.AddOrientOp().Set(Gf.Quatf(1.0))
                    cube.AddScaleOp().Set(Gf.Vec3f(1.0))
                    joint = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/Hinge")
                    joint.CreateBody0Rel().SetTargets([base.GetPath()])
                    joint.CreateBody1Rel().SetTargets([cube.GetPath()])
                    joint.CreateAxisAttr("X")
                    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
                    drive.CreateTargetPositionAttr(45.0)
                    drive.CreateStiffnessAttr(100.0)
                    drive.CreateDampingAttr(10.0)
                    authored = cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                    self._initialize(device)
                    self._assert_fabric_pose(str(cube.GetPath()), authored)
                    self.assertAlmostEqual(self.lifecycle.state_0.joint_q.numpy()[0], 0.0, places=5)
                    for _ in range(100):
                        self.lifecycle.simulate(dt=0.01)
                    angle = float(self.lifecycle.state_0.joint_q.numpy()[0])
                    self.assertAlmostEqual(angle, math.radians(45), delta=0.01)
                    self.lifecycle.update_fabric_attrs()
                    stopped = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(1, 0, 0), math.degrees(angle)))
                    stopped.SetTranslateOnly(position)
                    self._assert_fabric_pose(str(cube.GetPath()), stopped)
                    event = SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP))
                    with patch.object(carb_config, "reset_on_stop", return_value=True):
                        self.lifecycle.on_timeline_event(event)
                    np.testing.assert_allclose(
                        np.array(cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
                        np.array(authored),
                        atol=2e-5,
                    )
                    self.lifecycle.init()
                    self._initialize(device)
                    self._assert_fabric_pose(str(cube.GetPath()), authored)
                    for _ in range(100):
                        self.lifecycle.simulate(dt=0.01)
                    with patch.object(carb_config, "reset_on_stop", return_value=False):
                        self.lifecycle.on_timeline_event(event)
                    np.testing.assert_allclose(
                        np.array(cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
                        np.array(stopped),
                        atol=2e-5,
                    )
                    self.lifecycle.init()
                    self._initialize(device)
                    self._assert_fabric_pose(str(cube.GetPath()), stopped)
                    with tempfile.TemporaryDirectory() as directory:
                        path = str(Path(directory) / "stopped_pose.usda")
                        self.assertTrue(self.stage.GetRootLayer().Export(path))
                        self.lifecycle.init()
                        await omni.usd.get_context().close_stage_async()
                        success, error = await omni.usd.get_context().open_stage_async(path)
                        self.assertTrue(success, error)
                        self.stage = omni.usd.get_context().get_stage()
                        self._initialize(device)
                        self._assert_fabric_pose("/World/Cube", stopped)
                        self.assertAlmostEqual(self.lifecycle.state_0.joint_q.numpy()[0], angle, delta=1e-5)
                        self.lifecycle.simulate(dt=0.01)
                        self.lifecycle.update_fabric_attrs()
                        self._assert_fabric_pose("/World/Cube", stopped)
                        self.lifecycle.init()
                        await omni.usd.get_context().close_stage_async()


class TestNewtonStageStopTransforms(omni.kit.test.AsyncTestCase):
    """Tests for Newton timeline Stop transform handling."""

    async def setUp(self) -> None:
        """Create a stage with nested transform prims."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()

        parent = UsdGeom.Xform.Define(stage, "/World/Parent")
        parent.MakeMatrixXform().Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(10.0, 0.0, 0.0)))
        UsdPhysics.RigidBodyAPI.Apply(parent.GetPrim())
        child = UsdGeom.Xform.Define(stage, "/World/Parent/Child")
        child.MakeMatrixXform().Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(2.0, 0.0, 0.0)))
        UsdPhysics.RigidBodyAPI.Apply(child.GetPrim())

        self.body_paths = ["/World/Parent", "/World/Parent/Child"]

    async def tearDown(self) -> None:
        """Close the test stage."""
        await omni.usd.get_context().close_stage_async()

    def _make_newton_stage(self, solver_type: str = "mujoco") -> NewtonStage:
        """Create a lifecycle object with a stopped Newton pose.

        Args:
            solver_type: Solver identifier to configure.

        Returns:
            Newton stage lifecycle object backed by the current USD stage.
        """
        stage = omni.usd.get_context().get_stage()
        newton_stage = object.__new__(NewtonStage)
        newton_stage.solver_adapter = None
        newton_stage.interaction = Mock()
        newton_stage.playing = True
        newton_stage.graph = object()
        newton_stage._init_failed = True
        newton_stage.initialized = True
        newton_stage.cfg = SimpleNamespace(solver_cfg=SimpleNamespace(solver_type=solver_type))
        newton_stage.solver_adapter = SimpleNamespace(solver_cfg=SimpleNamespace(config=newton_stage.cfg))
        newton_stage.solver_adapter.supports_pose_writeback = True
        newton_stage.solver_adapter.supports_simulation_resume = True
        newton_stage.model = SimpleNamespace(
            body_label=self.body_paths,
            joint_label=[],
            joint_q_start=wp.array([0], dtype=wp.int32, device=str(wp.get_device())),
            joint_type=wp.array([], dtype=wp.int32, device=str(wp.get_device())),
        )
        newton_stage.state_0 = SimpleNamespace(
            body_q=wp.array(
                [
                    wp.transform((1.0, 0.0, 0.0), wp.quat_identity()),
                    wp.transform((4.0, 0.0, 0.0), wp.quat_identity()),
                ],
                dtype=wp.transformf,
                device=str(wp.get_device()),
            ),
            joint_q=wp.array([], dtype=wp.float32, device=str(wp.get_device())),
        )
        newton_stage.scene_scale = 1.0
        newton_stage.stage_id = omni.usd.get_context().get_stage_id()
        newton_stage.usd_manager = UsdManager(stage)
        return newton_stage

    async def test_stop_without_reset_authors_nested_body_transforms_to_usd(
        self,
    ) -> None:
        """Author final nested body transforms without replacing their xform ops."""
        expected_worlds = {
            "/World/Parent": Gf.Matrix4d().SetIdentity().SetTranslate(Gf.Vec3d(1.0, 0.0, 0.0)),
            "/World/Parent/Child": Gf.Matrix4d().SetIdentity().SetTranslate(Gf.Vec3d(4.0, 0.0, 0.0)),
        }
        expected_locals = {
            "/World/Parent": Gf.Matrix4d().SetIdentity().SetTranslate(Gf.Vec3d(1.0, 0.0, 0.0)),
            "/World/Parent/Child": Gf.Matrix4d().SetIdentity().SetTranslate(Gf.Vec3d(3.0, 0.0, 0.0)),
        }
        stage = omni.usd.get_context().get_stage()
        original_op_orders = {
            path: UsdGeom.Xformable(stage.GetPrimAtPath(path)).GetXformOpOrderAttr().Get() for path in self.body_paths
        }

        newton_stage = self._make_newton_stage()
        with patch.object(carb_config, "reset_on_stop", return_value=False):
            newton_stage.on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP)))

        for path, expected in expected_locals.items():
            xformable = UsdGeom.Xformable(stage.GetPrimAtPath(path))
            actual = xformable.GetLocalTransformation(Usd.TimeCode.Default())
            np.testing.assert_allclose(np.array(actual), np.array(expected), rtol=0.0, atol=1.0e-12)
            self.assertEqual(xformable.GetXformOpOrderAttr().Get(), original_op_orders[path])
            self.assertEqual(len(xformable.GetOrderedXformOps()), 1)

        for path, expected in expected_worlds.items():
            actual = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
            np.testing.assert_allclose(np.array(actual), np.array(expected), rtol=0.0, atol=1.0e-12)

        reloaded_stage = Usd.Stage.CreateInMemory()
        reloaded_stage.GetRootLayer().TransferContent(stage.GetRootLayer())
        for path, expected in expected_worlds.items():
            actual = UsdGeom.Xformable(reloaded_stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(
                Usd.TimeCode.Default()
            )
            np.testing.assert_allclose(np.array(actual), np.array(expected), rtol=0.0, atol=1.0e-12)

    async def test_stop_updates_child_local_when_only_parent_world_moves(self) -> None:
        """Update a nested child's local pose when its target world pose is unchanged."""
        newton_stage = self._make_newton_stage()
        newton_stage.state_0.body_q = wp.array(
            [
                wp.transform((1.0, 0.0, 0.0), wp.quat_identity()),
                wp.transform((12.0, 0.0, 0.0), wp.quat_identity()),
            ],
            dtype=wp.transformf,
            device=str(wp.get_device()),
        )

        with patch.object(carb_config, "reset_on_stop", return_value=False):
            newton_stage.on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP)))

        stage = omni.usd.get_context().get_stage()
        child = UsdGeom.Xformable(stage.GetPrimAtPath(self.body_paths[1]))
        expected_local = Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(11.0, 0.0, 0.0))
        expected_world = Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(12.0, 0.0, 0.0))
        np.testing.assert_allclose(
            np.array(child.GetLocalTransformation(Usd.TimeCode.Default())),
            np.array(expected_local),
            rtol=0.0,
            atol=1.0e-12,
        )
        np.testing.assert_allclose(
            np.array(child.ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
            np.array(expected_world),
            rtol=0.0,
            atol=1.0e-12,
        )

    async def test_stop_with_reset_uses_existing_restore_path(self) -> None:
        """Use the existing reset path without authoring the simulated pose."""
        newton_stage = self._make_newton_stage()
        newton_stage._restore_fabric_transforms = Mock()
        newton_stage._write_usd_state_on_stop = Mock()

        with patch.object(carb_config, "reset_on_stop", return_value=True):
            newton_stage.on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP)))

        newton_stage._restore_fabric_transforms.assert_called_once_with()
        newton_stage._write_usd_state_on_stop.assert_not_called()

    async def test_stop_without_reset_skips_stale_stage(self) -> None:
        """Skip USD preservation when the stage manager is stale."""
        newton_stage = self._make_newton_stage()
        newton_stage.initialized = False
        newton_stage.usd_manager = Mock(wraps=newton_stage.usd_manager)

        with (
            patch.object(carb_config, "reset_on_stop", return_value=False),
            patch("isaacsim.physics.newton.impl.newton_stage.carb.log_warn") as log_warn,
        ):
            newton_stage.on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP)))

        newton_stage.usd_manager.snapshot_body_world_transforms.assert_not_called()
        self.assertIn("stale", log_warn.call_args.args[0])

    async def test_snapshot_joint_positions_skips_trailing_fixed_joint(self) -> None:
        """Skip a trailing fixed joint without indexing beyond joint coordinates."""
        model = SimpleNamespace(
            joint_label=["/World/Revolute", "/World/Fixed"],
            joint_q_start=wp.array([0, 1, 1], dtype=wp.int32, device=str(wp.get_device())),
            joint_type=wp.array(
                [int(newton.JointType.REVOLUTE), int(newton.JointType.FIXED)],
                dtype=wp.int32,
                device=str(wp.get_device()),
            ),
        )
        state = SimpleNamespace(joint_q=wp.array([math.pi / 4.0], dtype=wp.float32, device=str(wp.get_device())))

        positions = UsdManager(omni.usd.get_context().get_stage()).snapshot_joint_positions(model, state, 1.0)

        self.assertEqual(set(positions), {"/World/Revolute"})
        self.assertAlmostEqual(positions["/World/Revolute"][1], 45.0, places=5)

    async def test_snapshot_joint_positions_warns_for_unsupported_coordinates(
        self,
    ) -> None:
        """Warn when a coordinate-bearing joint type cannot be persisted."""
        model = SimpleNamespace(
            joint_label=["/World/Ball"],
            joint_q_start=wp.array([0, 4], dtype=wp.int32, device=str(wp.get_device())),
            joint_type=wp.array(
                [int(newton.JointType.BALL)],
                dtype=wp.int32,
                device=str(wp.get_device()),
            ),
        )
        state = SimpleNamespace(joint_q=wp.zeros(4, dtype=wp.float32, device=str(wp.get_device())))

        with patch("isaacsim.physics.newton.impl.usd.carb.log_warn") as log_warn:
            positions = UsdManager(omni.usd.get_context().get_stage()).snapshot_joint_positions(model, state, 1.0)

        self.assertEqual(positions, {})
        self.assertIn("/World/Ball", log_warn.call_args.args[0])

    async def test_write_simulation_state_preserves_joint_velocity(self) -> None:
        """Preserve an authored joint velocity while updating its position."""
        stage = omni.usd.get_context().get_stage()
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/Joint")
        joint_state = PhysxSchema.JointStateAPI.Apply(joint.GetPrim(), "angular")
        joint_state.CreateVelocityAttr().Set(12.0)

        UsdManager(stage).write_simulation_state({}, {str(joint.GetPath()): ("angular", 45.0)})

        self.assertEqual(joint_state.GetPositionAttr().Get(), 45.0)
        self.assertEqual(joint_state.GetVelocityAttr().Get(), 12.0)

    async def test_write_simulation_state_preserves_existing_matrix_op(self) -> None:
        """Update an existing matrix op without replacing it or its reset flag."""
        stage = omni.usd.get_context().get_stage()
        body = UsdGeom.Xform.Define(stage, "/World/MatrixBody")
        matrix_op = body.MakeMatrixXform()
        matrix_op.Set(Gf.Matrix4d(1.0))
        body.SetXformOpOrder([matrix_op], resetXformStack=True)
        target = Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(2.0, 3.0, 4.0))

        UsdManager(stage).write_simulation_state({str(body.GetPath()): target}, {})

        self.assertEqual(body.GetOrderedXformOps()[0].GetName(), matrix_op.GetName())
        self.assertTrue(body.GetResetXformStack())
        np.testing.assert_allclose(np.array(matrix_op.Get()), np.array(target), rtol=0.0, atol=1.0e-12)

    async def test_write_simulation_state_supports_static_xform_stacks(self) -> None:
        """Persist static stacks, including pivots and empty stacks, across repeated writes and disk reload."""
        stage = omni.usd.get_context().get_stage()
        parent = UsdGeom.Xformable(stage.GetPrimAtPath(self.body_paths[0]))
        parent_world = parent.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        for stack in ("trs", "euler", "pivot", "empty", "named_matrix"):
            for reset in (False, True):
                with self.subTest(stack=stack, reset=reset):
                    body = UsdGeom.Xform.Define(stage, f"/World/Parent/{stack}_{reset}")
                    if stack == "named_matrix":
                        body.AddTransformOp(opSuffix="pose").Set(Gf.Matrix4d(1.0))
                    elif stack != "empty":
                        body.AddTranslateOp().Set(Gf.Vec3d(1.0, 2.0, 3.0))
                        if stack == "pivot":
                            body.AddTranslateOp(opSuffix="pivot").Set(Gf.Vec3d(0.5, 0.0, 0.0))
                        if stack == "trs":
                            body.AddOrientOp().Set(Gf.Quatf(1.0))
                        else:
                            body.AddRotateXYZOp().Set(Gf.Vec3f(10.0, 20.0, 30.0))
                        body.AddScaleOp().Set(Gf.Vec3f(2.0))
                        if stack == "pivot":
                            body.AddTranslateOp(opSuffix="pivot", isInverseOp=True)
                    body.SetResetXformStack(reset)
                    transform = Gf.Transform()
                    transform.SetTranslation(Gf.Vec3d(4.0, 5.0, 6.0))
                    transform.SetRotation(Gf.Rotation(Gf.Vec3d.YAxis(), 37.0))
                    transform.SetScale(Gf.Vec3d(2.0))
                    target = transform.GetMatrix()
                    body_path = str(body.GetPath())
                    manager = UsdManager(stage)
                    for offset in (0.0, 1.0):
                        target.SetTranslateOnly(Gf.Vec3d(4.0 + offset, 5.0, 6.0))
                        manager.write_simulation_state({body_path: target}, {})
                        self.assertEqual(body.GetResetXformStack(), reset)
                        self.assertEqual(len(body.GetOrderedXformOps()), 1)
                        expected_local = target if reset else target * parent_world.GetInverse()
                        np.testing.assert_allclose(
                            np.array(body.GetLocalTransformation()), np.array(expected_local), atol=1e-12, rtol=0.0
                        )
                    if stack == "named_matrix":
                        self.assertEqual(body.GetOrderedXformOps()[0].GetName(), "xformOp:transform:pose")
                    with tempfile.TemporaryDirectory() as directory:
                        path = str(Path(directory) / "pose.usda")
                        self.assertTrue(stage.GetRootLayer().Export(path))
                        reloaded = Usd.Stage.Open(path)
                        actual = UsdGeom.Xformable(reloaded.GetPrimAtPath(body_path))
                        self.assertEqual(actual.GetResetXformStack(), reset)
                        np.testing.assert_allclose(
                            np.array(actual.ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
                            np.array(target),
                            atol=1e-12,
                            rtol=0.0,
                        )

    async def test_write_simulation_state_validates_joints_before_changing_xform_stacks(self) -> None:
        """Leave static stacks untouched when another target cannot be written."""
        stage = omni.usd.get_context().get_stage()
        body = UsdGeom.Cube.Define(stage, "/World/Cube")
        body.AddTranslateOp().Set(Gf.Vec3d(1.0, 2.0, 3.0))
        original = stage.GetRootLayer().ExportToString()

        with self.assertRaisesRegex(RuntimeError, "Newton cannot write to prim"):
            UsdManager(stage).write_simulation_state(
                {str(body.GetPath()): Gf.Matrix4d(1.0)}, {"/World/MissingJoint": ("angular", 45.0)}
            )

        self.assertEqual(stage.GetRootLayer().ExportToString(), original)

    async def test_write_simulation_state_rejects_time_sampled_ops(self) -> None:
        """Reject time-sampled transforms before authoring any body pose."""
        stage = omni.usd.get_context().get_stage()
        safe_body = UsdGeom.Xform.Define(stage, "/World/SafeBody")
        safe_matrix = safe_body.MakeMatrixXform()
        safe_matrix.Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(1.0)))
        for stack in ("matrix", "trs", "unused_matrix"):
            with self.subTest(stack=stack):
                body = UsdGeom.Xform.Define(stage, f"/World/Animated_{stack}")
                if stack == "trs":
                    body.AddTranslateOp().Set(Gf.Vec3d(1.0))
                    animated_op = body.AddOrientOp()
                    animated_op.Set(Gf.Quatf(1.0), Usd.TimeCode(1.0))
                else:
                    animated_op = body.MakeMatrixXform()
                    animated_op.Set(Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(1.0)), Usd.TimeCode(1.0))
                    if stack == "unused_matrix":
                        body.ClearXformOpOrder()
                        body.AddTranslateOp().Set(Gf.Vec3d(1.0))
                original = stage.GetRootLayer().ExportToString()

                with self.assertRaises(RuntimeError):
                    UsdManager(stage).write_simulation_state(
                        {
                            str(safe_body.GetPath()): Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(3.0)),
                            str(body.GetPath()): Gf.Matrix4d(1.0).SetTranslate(Gf.Vec3d(2.0)),
                        },
                        {},
                    )

                self.assertEqual(stage.GetRootLayer().ExportToString(), original)
                self.assertEqual(animated_op.GetTimeSamples(), [1.0])

    async def test_snapshot_body_transforms_rejects_nonuniform_world_scale(
        self,
    ) -> None:
        """Reject lossy pose persistence for a rotated non-uniformly scaled body."""
        stage = omni.usd.get_context().get_stage()
        parent = UsdGeom.Xformable(stage.GetPrimAtPath(self.body_paths[0]))
        transform = Gf.Transform()
        transform.SetRotation(Gf.Rotation(Gf.Vec3d.ZAxis(), 30.0))
        transform.SetScale(Gf.Vec3d(1.0, 2.0, 1.0))
        parent.GetOrderedXformOps()[0].Set(transform.GetMatrix())
        model = SimpleNamespace(body_label=[self.body_paths[0]])
        state = SimpleNamespace(
            body_q=wp.array(
                [wp.transform((1.0, 0.0, 0.0), wp.quat_identity())],
                dtype=wp.transformf,
                device=str(wp.get_device()),
            )
        )

        with self.assertRaises(RuntimeError):
            UsdManager(stage).snapshot_body_world_transforms(model, state, 1.0)


class TestNewtonStageTimeline(omni.kit.test.AsyncTestCase):
    """Exercise pose preservation through the registered engine and real timeline."""

    async def setUp(self) -> None:
        """Create a cube and a scene supported by both registered physics engines."""
        self.original_engine = SimulationManager.get_active_physics_engine()
        self.newton_stage = acquire_stage()
        self.assertIsNotNone(self.newton_stage)
        original_capture = self.newton_stage.cfg.use_cuda_graph
        self.addCleanup(setattr, self.newton_stage.cfg, "use_cuda_graph", original_capture)
        self.newton_stage.cfg.use_cuda_graph = False
        settings = carb.settings.get_settings()
        reset_setting = "/physics/resetOnStop"
        original_reset = settings.get(reset_setting)
        if original_reset is None:
            self.addCleanup(settings.destroy_item, reset_setting)
        else:
            self.addCleanup(settings.set, reset_setting, original_reset)
        settings.set_bool(reset_setting, False)
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(self.stage, "Z")
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        self.scene = UsdPhysics.Scene.Define(self.stage, "/World/PhysicsScene")
        self.scene.CreateGravityDirectionAttr(Gf.Vec3f(0.0, 0.0, -1.0))
        self.scene.CreateGravityMagnitudeAttr(9.81)
        PhysxSchema.PhysxSceneAPI.Apply(self.scene.GetPrim()).CreateTimeStepsPerSecondAttr(60)
        self.scene.GetPrim().ApplyAPI("NewtonSceneAPI")
        self.assertTrue(switch_newton_solver("mujoco", self.scene.GetPrim()))
        cube = UsdGeom.Cube.Define(self.stage, "/World/Cube")
        cube.GetSizeAttr().Set(0.2)
        cube.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, 3.0))
        cube.AddOrientOp().Set(Gf.Quatf(1.0))
        cube.AddScaleOp().Set(Gf.Vec3f(1.0))
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)

    async def tearDown(self) -> None:
        """Stop playback, close the stage, and restore the selected engine."""
        if not app_utils.is_stopped():
            app_utils.stop()
            await app_utils.update_app_async()
        if omni.usd.get_context().get_stage() is not None:
            await omni.usd.get_context().close_stage_async()
        SimulationManager.switch_physics_engine(self.original_engine)

    async def test_subscription_follows_stage_attachment(self) -> None:
        """Subscribe once on attach, unsubscribe on detach, and ignore a queued late event."""
        lifecycle = NewtonStage(NewtonConfig(use_cuda_graph=False), device="cpu")
        self.assertIsNone(lifecycle.timeline_event_sub)
        try:
            stage_id = omni.usd.get_context().get_stage_id()
            lifecycle.on_attach(stage_id, 1.0)
            subscription = lifecycle.timeline_event_sub
            self.assertIsNotNone(subscription)
            lifecycle.on_attach(stage_id, 1.0)
            self.assertIs(lifecycle.timeline_event_sub, subscription)
            lifecycle.on_detach()
            self.assertIsNone(lifecycle.timeline_event_sub)
            self.assertFalse(lifecycle.playing)
            with patch.object(lifecycle, "_write_usd_state_on_stop") as write_pose:
                lifecycle.on_timeline_event(SimpleNamespace(type=int(omni.timeline.TimelineEventType.STOP)))
            write_pose.assert_not_called()
        finally:
            lifecycle.on_detach()

    async def test_physx_timeline_does_not_reach_detached_newton(self) -> None:
        """Play and stop PhysX without a Newton subscription or pose-save warning."""
        self.assertTrue(SimulationManager.switch_physics_engine("physx"))
        self.assertIsNone(self.newton_stage.timeline_event_sub)
        with (
            patch.object(self.newton_stage, "_write_usd_state_on_stop") as write_pose,
            patch("isaacsim.physics.newton.impl.newton_stage.carb.log_warn", wraps=carb.log_warn) as log_warn,
        ):
            app_utils.play()
            await app_utils.update_app_async(steps=3)
            self.assertFalse(self.newton_stage.playing)
            app_utils.stop()
            await app_utils.update_app_async(steps=2)
        write_pose.assert_not_called()
        self.assertFalse(any("Final simulation pose" in call.args[0] for call in log_warn.call_args_list))

    async def test_real_timeline_stop_and_reopen_preserve_pose(self) -> None:
        """Save and reopen the stopped pose of a body composed from a reference."""
        asset_directory = tempfile.TemporaryDirectory()
        self.addCleanup(asset_directory.cleanup)
        asset_path = str(Path(asset_directory.name) / "body.usda")
        self.assertTrue(self.stage.GetRootLayer().Export(asset_path))
        self.stage.RemovePrim("/World/Cube")
        world = self.stage.GetPrimAtPath("/World")
        self.assertTrue(world.GetReferences().AddReference(asset_path, "/World"))
        self.assertIsNone(self.stage.GetRootLayer().GetPrimAtPath("/World/Cube"))
        self.assertTrue(SimulationManager.switch_physics_engine("newton"))
        self.assertIsNotNone(self.newton_stage.timeline_event_sub)
        with patch("isaacsim.physics.newton.impl.newton_stage.carb.log_warn", wraps=carb.log_warn) as log_warn:
            app_utils.play()
            await app_utils.update_app_async(steps=20)
            self.assertTrue(self.newton_stage.initialized)
            expected = self.newton_stage.usd_manager.snapshot_body_world_transforms(
                self.newton_stage.model, self.newton_stage.state_0, self.newton_stage.scene_scale
            )["/World/Cube"]
            self.assertLess(expected.ExtractTranslation()[2], 2.999)
            app_utils.stop()
            await app_utils.update_app_async(steps=2)
            cube = UsdGeom.Xformable(self.stage.GetPrimAtPath("/World/Cube"))
            self.assertEqual([op.GetOpName() for op in cube.GetOrderedXformOps()], ["xformOp:transform"])
            np.testing.assert_allclose(
                np.array(cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
                np.array(expected),
                rtol=0.0,
                atol=2e-5,
            )
            # Freeze the saved body so the first resumed frames also expose any pose reset.
            self.scene.GetGravityMagnitudeAttr().Set(0.0)
            with tempfile.TemporaryDirectory() as directory:
                path = str(Path(directory) / "timeline_pose.usda")
                self.assertTrue(self.stage.GetRootLayer().Export(path))
                await omni.usd.get_context().close_stage_async()
                success, error = await omni.usd.get_context().open_stage_async(path)
                self.assertTrue(success, error)
                self.stage = omni.usd.get_context().get_stage()
                app_utils.play()
                await app_utils.update_app_async(steps=3)
                self.assertTrue(self.newton_stage.initialized)
                actual = self.newton_stage.usd_manager.snapshot_body_world_transforms(
                    self.newton_stage.model, self.newton_stage.state_0, self.newton_stage.scene_scale
                )["/World/Cube"]
                np.testing.assert_allclose(np.array(actual), np.array(expected), rtol=0.0, atol=2e-5)
                app_utils.stop()
                await app_utils.update_app_async()
                await omni.usd.get_context().close_stage_async()
        self.assertFalse(
            any("Final simulation pose was not written" in call.args[0] for call in log_warn.call_args_list)
        )

    async def test_real_timeline_reset_restores_authored_pose(self) -> None:
        """Keep USD and rendered poses at their authored values when reset-on-stop is enabled."""
        self.assertTrue(SimulationManager.switch_physics_engine("newton"))
        carb.settings.get_settings().set_bool("/physics/resetOnStop", True)
        cube = UsdGeom.Xformable(self.stage.GetPrimAtPath("/World/Cube"))
        expected = cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        app_utils.play()
        await app_utils.update_app_async(steps=20)
        self.assertTrue(self.newton_stage.initialized)
        app_utils.stop()
        await app_utils.update_app_async(steps=2)
        np.testing.assert_allclose(
            np.array(cube.ComputeLocalToWorldTransform(Usd.TimeCode.Default())),
            np.array(expected),
            rtol=0.0,
            atol=2e-5,
        )
        fabric = usdrt.Usd.Stage.Attach(omni.usd.get_context().get_stage_id())
        actual = fabric.GetPrimAtPath("/World/Cube").GetAttribute("omni:fabric:worldMatrix").Get()
        np.testing.assert_allclose(np.array(actual), np.array(expected), rtol=0.0, atol=2e-5)


class TestNewtonStageInitialization(omni.kit.test.AsyncTestCase):
    """Tests for deriving Newton's initial joint state from body poses."""

    @staticmethod
    def _make_revolute_model() -> newton.Model:
        """Create a single-link revolute articulation.

        Returns:
            Finalized Newton model.
        """
        builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        link = builder.add_link(label="/World/Link")
        joint = builder.add_joint_revolute(parent=-1, child=link, axis=newton.Axis.Z)
        builder.add_articulation([joint])
        return builder.finalize(device=str(wp.get_device()))

    @staticmethod
    def _make_authored_pose(model: newton.Model, joint_position: float) -> newton.State:
        """Create a state whose body pose and joint coordinate disagree.

        Args:
            model: Newton model for the state.
            joint_position: Position used to create the authored body pose.

        Returns:
            State with the requested body pose and the model's original joint coordinate.
        """
        posed_state = model.state()
        posed_joint_q = posed_state.joint_q.numpy()
        posed_joint_q[0] = joint_position
        posed_state.joint_q.assign(posed_joint_q)
        newton.eval_fk(model, posed_state.joint_q, posed_state.joint_qd, posed_state, None)

        authored_state = model.state()
        authored_state.body_q.assign(posed_state.body_q)
        authored_state.body_qd.assign(posed_state.body_qd)
        return authored_state

    async def test_initialize_joint_state_trusts_authored_body_pose(self) -> None:
        """Derive initial joint coordinates without changing the authored body pose."""
        model = self._make_revolute_model()
        state = self._make_authored_pose(model, 0.6)
        authored_body_q = state.body_q.numpy().copy()
        newton_stage = object.__new__(NewtonStage)
        newton_stage.model = model
        newton_stage.state_0 = state

        newton_stage._initialize_joint_state_from_body_poses()

        np.testing.assert_allclose(state.joint_q.numpy(), [0.6], rtol=0.0, atol=1.0e-6)
        np.testing.assert_allclose(model.joint_q.numpy(), [0.6], rtol=0.0, atol=1.0e-6)
        np.testing.assert_allclose(state.body_q.numpy(), authored_body_q, rtol=0.0, atol=1.0e-7)

    async def test_initialize_joint_state_keeps_nearest_revolute_angle(self) -> None:
        """Keep an IK revolute coordinate on the branch nearest its parsed value."""
        model = self._make_revolute_model()
        state = self._make_authored_pose(model, 0.6)
        newton_stage = object.__new__(NewtonStage)
        newton_stage.model = model
        newton_stage.state_0 = state
        eval_ik = newton.eval_ik

        def eval_ik_on_next_branch(*args: object, **kwargs: object) -> None:
            eval_ik(*args, **kwargs)
            joint_q = state.joint_q.numpy()
            joint_q[0] += math.tau
            state.joint_q.assign(joint_q)

        with patch("isaacsim.physics.newton.impl.newton_stage.newton.eval_ik", side_effect=eval_ik_on_next_branch):
            newton_stage._initialize_joint_state_from_body_poses()

        np.testing.assert_allclose(state.joint_q.numpy(), [0.6], rtol=0.0, atol=1.0e-6)

    async def test_mujoco_cone_override_is_forwarded_to_solver(self) -> None:
        """Forward an explicit friction-cone override while preserving scene settings by default."""
        model = Mock()
        solver_factory = Mock()
        self.assertIsNone(MuJoCoSolverConfig().cone)

        with patch.dict(
            "isaacsim.physics.newton.impl.utils.newton_solver_to_solver_object",
            {"mujoco": solver_factory},
            clear=True,
        ):
            adapter = create_solver_adapter(NewtonConfig(solver_cfg=MuJoCoSolverConfig(cone="elliptic")))
            adapter.model = model
            adapter.contacts = Mock()
            super(MuJoCoSolverAdapter, adapter).initialize_solver()

        solver_factory.assert_called_once()
        self.assertEqual(solver_factory.call_args.kwargs["cone"], "elliptic")

    @staticmethod
    def _make_mujoco_drive(
        device: str,
        mode: newton.JointTargetMode,
        *,
        stiffness: float = 0.0,
        damping: float = 0.0,
        effort_limit: float = 100.0,
        ball: bool = False,
    ) -> tuple[MuJoCoSolverAdapter, newton.State, newton.State, newton.Control]:
        """Create a unit-mass drive and solver with zero gravity.

        Args:
            device: CPU or CUDA device for the model and solver.
            mode: Initial drive mode.
            stiffness: Initial position gain.
            damping: Initial velocity gain.
            effort_limit: Maximum actuator effort.
            ball: Use a ball joint instead of a prismatic joint along X.

        Returns:
            Adapter, two simulation states, and control inputs.
        """
        builder = newton.ModelBuilder(gravity=(0.0, 0.0, 0.0))
        body = builder.add_link(mass=1.0, inertia=wp.mat33(np.eye(3)))
        if ball:
            joint = builder.add_joint_ball(parent=-1, child=body, actuator_mode=mode)
        else:
            joint = builder.add_joint_prismatic(parent=-1, child=body, axis=newton.Axis.X, actuator_mode=mode)
        builder.add_articulation([joint])
        model = builder.finalize(device=device)
        model.joint_target_ke.fill_(stiffness)
        model.joint_target_kd.fill_(damping)
        model.joint_effort_limit.fill_(effort_limit)
        np.testing.assert_array_equal(model.joint_target_mode.numpy(), int(mode))
        config = NewtonConfig(
            solver_cfg=MuJoCoSolverConfig(use_mujoco_cpu=device == "cpu", use_mujoco_contacts=True),
            solver_outputs=NewtonSolverOutputConfig(contact_forces=False),
        )
        adapter = MuJoCoSolverAdapter(config)
        adapter.bind_model(model)
        adapter.initialize_solver()
        np.testing.assert_array_equal(model.joint_target_ke.numpy(), stiffness)
        np.testing.assert_array_equal(model.joint_target_kd.numpy(), damping)
        return adapter, model.state(), model.state(), model.control()

    async def test_mujoco_drive_modes_preserve_inactive_inputs(self) -> None:
        """Stored gains and targets must not activate inputs disabled by the initial drive mode."""
        devices = ["cpu"] + (["cuda:0"] if wp.is_cuda_available() else [])
        for device in devices:
            for mode in (
                newton.JointTargetMode.NONE,
                newton.JointTargetMode.EFFORT,
                newton.JointTargetMode.POSITION,
                newton.JointTargetMode.VELOCITY,
            ):
                with self.subTest(device=device, mode=mode):
                    adapter, state, next_state, control = self._make_mujoco_drive(
                        device, mode, stiffness=100.0, damping=20.0
                    )
                    model, solver = adapter.model, adapter.solver
                    position_mode = mode == newton.JointTargetMode.POSITION
                    control.joint_target_q.fill_(0.0 if position_mode else 1.0)
                    control.joint_target_qd.fill_(1.0 if position_mode else 0.0)
                    newton.eval_fk(model, state.joint_q, state.joint_qd, state)
                    solver.step(state, next_state, control, None, 0.01)
                    np.testing.assert_allclose(next_state.joint_qd.numpy(), [0.0], atol=1.0e-6)

    async def test_mujoco_ball_drive_preserves_combined_effort_limit(self) -> None:
        """Reserving slots must not split one torque-limited PD actuator into independently limited terms."""
        devices = ["cpu"] + (["cuda:0"] if wp.is_cuda_available() else [])
        for device in devices:
            with self.subTest(device=device):
                adapter, state, next_state, control = self._make_mujoco_drive(
                    device, newton.JointTargetMode.POSITION, stiffness=100.0, effort_limit=1.0, ball=True
                )
                model, solver = adapter.model, adapter.solver
                state.joint_qd.assign(np.array([-1.0, 0.0, 0.0], dtype=np.float32))
                control.joint_target_q.assign(np.array([math.sin(0.5), 0.0, 0.0, math.cos(0.5)], dtype=np.float32))
                newton.eval_fk(model, state.joint_q, state.joint_qd, state)
                model.joint_target_kd.fill_(20.0)
                adapter.notify_joint_dof_properties_changed(state, next_state)
                solver.step(state, next_state, control, None, 0.001)
                # Both P and D demand positive torque; their sum must obey the single 1 N m limit.
                acceleration = (next_state.joint_qd.numpy()[0] + 1.0) / 0.001
                self.assertGreater(acceleration, 0.9)
                self.assertLessEqual(acceleration, 1.01)

    async def test_mujoco_single_mode_drives_accept_runtime_control_changes(self) -> None:
        """Activate position or velocity tracking when the initial drive only supported the other mode."""
        devices = ["cpu"] + (["cuda:0"] if wp.is_cuda_available() else [])
        for device in devices:
            for mode in (newton.JointTargetMode.VELOCITY, newton.JointTargetMode.POSITION):
                with self.subTest(device=device, mode=mode):
                    starts_with_position = mode == newton.JointTargetMode.POSITION
                    stiffness = 100.0 if starts_with_position else 0.0
                    damping = 0.0 if starts_with_position else 20.0
                    adapter, state, next_state, control = self._make_mujoco_drive(
                        device, mode, stiffness=stiffness, damping=damping
                    )
                    model, solver = adapter.model, adapter.solver
                    newton.eval_fk(model, state.joint_q, state.joint_qd, state)

                    # Enable the control input that was absent from the initial drive mode.
                    model.joint_target_ke.fill_(0.0 if starts_with_position else 100.0)
                    model.joint_target_kd.fill_(20.0)
                    control.joint_target_q.fill_(1.0)
                    control.joint_target_qd.fill_(0.5 if starts_with_position else 0.0)
                    adapter.notify_joint_dof_properties_changed(state, next_state)
                    for _ in range(400):
                        state.clear_forces()
                        solver.step(state, next_state, control, None, 0.005)
                        state, next_state = next_state, state
                    if starts_with_position:
                        np.testing.assert_allclose(state.joint_qd.numpy(), [0.5], atol=0.01)
                    else:
                        np.testing.assert_allclose(state.joint_q.numpy(), [1.0], atol=0.01)

    async def test_mujoco_zero_gain_drives_accept_runtime_gains(self) -> None:
        """Preserve effort control and activate position tracking after zero-gain initialization."""
        devices = ["cpu"] + (["cuda:0"] if wp.is_cuda_available() else [])
        for device in devices:
            for mode in (newton.JointTargetMode.NONE, newton.JointTargetMode.EFFORT):
                with self.subTest(device=device, mode=mode):
                    adapter, state, next_state, control = self._make_mujoco_drive(device, mode)
                    model, solver = adapter.model, adapter.solver
                    control.joint_target_q.fill_(1.0)
                    newton.eval_fk(model, state.joint_q, state.joint_qd, state)

                    # Reserved servos must remain inert until the caller supplies gains.
                    for _ in range(20):
                        state.clear_forces()
                        solver.step(state, next_state, control, None, 0.005)
                        state, next_state = next_state, state
                    np.testing.assert_allclose(state.joint_q.numpy(), [0.0], atol=1.0e-6)

                    # A zero-gain drive must still accept direct efforts.
                    control.joint_f.fill_(1.0)
                    for _ in range(100):
                        state.clear_forces()
                        solver.step(state, next_state, control, None, 0.005)
                        state, next_state = next_state, state
                    self.assertGreater(float(state.joint_qd.numpy()[0]), 0.1)

                    control.joint_f.zero_()
                    model.joint_target_ke.fill_(100.0)
                    model.joint_target_kd.fill_(20.0)
                    adapter.notify_joint_dof_properties_changed(state, next_state)
                    for _ in range(400):
                        state.clear_forces()
                        solver.step(state, next_state, control, None, 0.005)
                        state, next_state = next_state, state
                    np.testing.assert_allclose(state.joint_q.numpy(), [1.0], atol=0.01)


class TestNewtonStagePhysicsSceneSelection(omni.kit.test.AsyncTestCase):
    """Tests for resolving which physics scene Newton initializes from."""

    async def setUp(self) -> None:
        """Open an empty stage to author physics scenes onto."""
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()

    async def tearDown(self) -> None:
        """Close the test stage."""
        await omni.usd.get_context().close_stage_async()

    def _lifecycle(self) -> NewtonStage:
        """Create a lifecycle object carrying only the scene-lookup state.

        Returns:
            Newton stage lifecycle object bound to the current USD stage.
        """
        newton_stage = object.__new__(NewtonStage)
        newton_stage.usd_stage = self.stage
        newton_stage.physics_scene_prim = None
        return newton_stage

    def _define_scene(self, path: str) -> Usd.Prim:
        """Author a physics scene.

        Args:
            path: Prim path for the physics scene.

        Returns:
            The authored physics scene prim, carrying the solver APIs that
            ``UsdPhysics.Scene`` auto-applies.
        """
        return UsdPhysics.Scene.Define(self.stage, path).GetPrim()

    def _parser_order(self) -> list[Usd.Prim]:
        """List the physics scenes in the order Newton's USD parser reports them.

        The preference tests strip APIs relative to this order rather than to
        prim-path sorting, so they stay valid if parser order changes.

        Returns:
            Physics scene prims in parser order.
        """
        return [scene.GetPrim() for scene in newton.usd.get_physics_scenes(self.stage)]

    def _strip_solver_apis(self, prim: Usd.Prim) -> Usd.Prim:
        """Remove the auto-applied solver APIs to model a scene Newton cannot drive.

        Args:
            prim: Physics scene prim to strip.

        Returns:
            The same prim, with every known Newton solver API removed.
        """
        for api in newton_solver_to_api_schema.values():
            if prim.HasAPI(api):
                prim.RemoveAPI(api)
        return prim

    async def test_prefers_scene_declaring_a_newton_solver_api(self) -> None:
        """Skip a bare scene that the parser reports first for a Newton-capable one."""
        self._define_scene("/World/AScene")
        self._define_scene("/World/BScene")
        order = self._parser_order()
        self.assertEqual(len(order), 2)
        bare = self._strip_solver_apis(order[0])
        expected = order[1]
        newton_stage = self._lifecycle()

        newton_stage._get_physics_scene()

        self.assertEqual(newton_stage.physics_scene_prim.GetPath(), expected.GetPath())
        self.assertNotEqual(newton_stage.physics_scene_prim.GetPath(), bare.GetPath())

    async def test_skips_scene_declaring_multiple_newton_solver_apis(self) -> None:
        """Skip a scene that declares conflicting Newton solver APIs."""
        self._define_scene("/World/AScene")
        self._define_scene("/World/BScene")
        order = self._parser_order()
        invalid = order[0]
        additional_api = next(api for api in newton_solver_to_api_schema.values() if not invalid.HasAPI(api))
        invalid.ApplyAPI(additional_api)
        expected = order[1]
        newton_stage = self._lifecycle()

        newton_stage._get_physics_scene()

        self.assertEqual(newton_stage.physics_scene_prim.GetPath(), expected.GetPath())
        self.assertNotEqual(newton_stage.physics_scene_prim.GetPath(), invalid.GetPath())

    async def test_leaves_scene_unset_when_no_scene_declares_a_solver_api(self) -> None:
        """Leave scene selection unset when no scene declares a solver API."""
        self._define_scene("/World/AScene")
        self._define_scene("/World/BScene")
        order = self._parser_order()
        for prim in order:
            self._strip_solver_apis(prim)
        newton_stage = self._lifecycle()

        newton_stage._get_physics_scene()

        self.assertIsNone(newton_stage.physics_scene_prim)

    async def test_clears_a_stale_selection(self) -> None:
        """Drop a previously selected scene that the current stage no longer has."""
        newton_stage = self._lifecycle()
        newton_stage.physics_scene_prim = UsdGeom.Xform.Define(self.stage, "/World/Stale").GetPrim()

        newton_stage._get_physics_scene()

        self.assertIsNone(newton_stage.physics_scene_prim)

    async def test_missing_usd_stage_is_not_an_error(self) -> None:
        """Leave the selection unset when no stage has been bound yet."""
        newton_stage = self._lifecycle()
        newton_stage.usd_stage = None

        newton_stage._get_physics_scene()

        self.assertIsNone(newton_stage.physics_scene_prim)


class TestKaminoStageStopTransforms(TestNewtonStageStopTransforms):
    """Apply the shared stop/writeback contract to Kamino."""

    def _make_newton_stage(self, solver_type: str = "kamino") -> NewtonStage:
        return super()._make_newton_stage(solver_type)
