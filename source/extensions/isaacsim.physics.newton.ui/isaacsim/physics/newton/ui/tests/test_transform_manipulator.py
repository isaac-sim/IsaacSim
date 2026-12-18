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

"""Exercise Newton gizmo routing and runtime transforms with the real tensor backend."""

from __future__ import annotations

import copy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import carb.settings
import isaacsim.physics.newton as physics
import numpy as np
import omni.kit.app
import omni.kit.test
import omni.timeline
import omni.usd
from isaacsim.core.simulation_manager import SimulationManager
from omni.kit.manipulator.selector import get_manipulator_selector
from omni.kit.manipulator.transform import Constants, Operation
from pxr import Gf, Sdf, UsdGeom, UsdPhysics
from usdrt import Gf as RtGf

from .. import transform_manipulator as gizmo


class TestNewtonTransformManipulator(omni.kit.test.AsyncTestCase):
    """Verify translation, rotation, articulation selection, and lifecycle boundaries."""

    DEVICE = "cuda:0"
    METERS_PER_UNIT = 1.0

    async def setUp(self) -> None:
        """Load a local Ant plus an unrelated cube in zero gravity."""
        self.saved_config = copy.deepcopy(physics.get_newton_config())
        self.saved_engine = physics.get_active_physics_engine()
        self.settings = carb.settings.get_settings()
        self.saved_op = self.settings.get(Constants.TRANSFORM_OP_SETTING)
        self.saved_reset = self.settings.get("/physics/resetOnStop")
        self.settings.set("/physics/resetOnStop", True)
        self.settings.set(Constants.TRANSFORM_OP_SETTING, Constants.TRANSFORM_OP_MOVE)
        self.manipulator = None
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.stop()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(self.stage, self.METERS_PER_UNIT)
        scene = UsdPhysics.Scene.Define(self.stage, "/PhysicsScene")
        scene.CreateGravityMagnitudeAttr(0.0)
        physics.switch_newton_solver("mujoco", scene.GetPrim())
        manager = omni.kit.app.get_app().get_extension_manager()
        asset = Path(manager.get_extension_path_by_module("isaacsim.physics.newton.tensors")) / "data/usd/Ant.usda"
        self.stage.DefinePrim("/Ant").GetReferences().AddReference(str(asset))
        cube = UsdGeom.Cube.Define(self.stage, "/Cube")
        cube.CreateSizeAttr(0.2)
        cube.AddTranslateOp().Set(Gf.Vec3d(5.0 / self.METERS_PER_UNIT, 0, 1.0 / self.METERS_PER_UNIT))
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)
        UsdGeom.Xform.Define(self.stage, "/Decoration")
        for name, fixed in (("FloatingRobot", False), ("FixedRobot", True)):
            container = UsdGeom.Xform.Define(self.stage, f"/{name}")
            for link, height in (("base", 0.0), ("child", 0.5)):
                body = UsdGeom.Cube.Define(self.stage, f"/{name}/{link}")
                body.CreateSizeAttr(0.1)
                body.AddTranslateOp().Set(Gf.Vec3d(8.0, 0.0, height))
                UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
                UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(1.0)
            joint = UsdPhysics.RevoluteJoint.Define(self.stage, f"/{name}/hinge")
            joint.CreateBody0Rel().SetTargets([f"/{name}/base"])
            joint.CreateBody1Rel().SetTargets([f"/{name}/child"])
            joint.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0.5))
            if fixed:
                anchor = UsdPhysics.FixedJoint.Define(self.stage, f"/{name}/anchor")
                anchor.CreateBody1Rel().SetTargets([f"/{name}/base"])
                anchor.CreateLocalPos0Attr(Gf.Vec3f(8, 0, 0))
                UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
            else:
                UsdPhysics.ArticulationRootAPI.Apply(container.GetPrim())
        self.assertTrue(SimulationManager.switch_physics_engine("newton"))
        await omni.kit.app.get_app().next_update_async()
        self.runtime = physics.acquire_stage()
        self.runtime.initialize_newton(self.DEVICE)
        self.assertTrue(self.runtime.initialized)
        self.runtime.cfg.use_cuda_graph = self.DEVICE.startswith("cuda")
        self.timeline.play()
        await omni.kit.app.get_app().next_update_async()
        self.runtime.playing = True
        for _ in range(3):
            self.runtime.step_sim(1.0 / 120.0)
        self.runtime.update_fabric()
        self.targets = gizmo._TransformTargets(self.runtime)
        self.original_usd = self.stage.GetRootLayer().ExportToString()

    async def tearDown(self) -> None:
        """Release the gizmo and restore simulation/UI configuration."""
        if self.manipulator is not None:
            self.manipulator.destroy()
            self.manipulator = None
        self.timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        await omni.usd.get_context().close_stage_async()
        if self.saved_config is not None:
            physics.configure_newton(self.saved_config)
        SimulationManager.switch_physics_engine(self.saved_engine)
        self.settings.set(Constants.TRANSFORM_OP_SETTING, self.saved_op)
        self.settings.set("/physics/resetOnStop", self.saved_reset)

    def _body_pose(self, path: str) -> np.ndarray:
        index = list(self.runtime.model.body_label).index(path)
        return self.runtime.state_0.body_q.numpy()[index].copy()

    def _session(self, paths: list[str]) -> gizmo._TransformSession:
        targets = self.targets.resolve([Sdf.Path(path) for path in paths])
        self.assertTrue(targets)
        return gizmo._TransformSession(self.runtime, targets)

    def test_translate_axes_survive_simulation_steps(self) -> None:
        """Each axis edit persists through solver steps and captured CUDA graph replay."""
        session = self._session(["/Cube"])
        expected = self._body_pose("/Cube")
        for axis in range(3):
            offset = [0.0, 0.0, 0.0]
            offset[axis] = 0.25 / self.METERS_PER_UNIT
            session.apply(RtGf.Matrix4d(1.0).SetTranslate(RtGf.Vec3d(*offset)))
            expected[axis] += 0.25
            for _ in range(3):
                self.runtime.step_sim(1.0 / 120.0)
            np.testing.assert_allclose(self._body_pose("/Cube"), expected, atol=1e-4)
        if self.DEVICE.startswith("cuda"):
            self.assertIsNotNone(self.runtime.graph)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), self.original_usd)

    def test_rotate_body_about_pivot(self) -> None:
        """Rotation changes orientation around the requested world pivot and persists after stepping."""
        session = self._session(["/Cube"])
        before = self._body_pose("/Cube")
        pivot = RtGf.Vec3d(*(float(v) / self.METERS_PER_UNIT for v in before[:3]))
        rotate = RtGf.Matrix4d(1.0).SetRotate(RtGf.Rotation(RtGf.Vec3d(0, 0, 1), 90))
        delta = RtGf.Matrix4d(1.0).SetTranslate(-pivot) * rotate * RtGf.Matrix4d(1.0).SetTranslate(pivot)
        session.apply(delta)
        for _ in range(3):
            self.runtime.step_sim(1.0 / 120.0)
        after = self._body_pose("/Cube")
        np.testing.assert_allclose(after[:3], before[:3], atol=1e-4)
        self.assertAlmostEqual(abs(float(after[5])), 2**-0.5, delta=1e-4)
        self.assertAlmostEqual(abs(float(after[6])), 2**-0.5, delta=1e-4)

    def test_ant_container_link_and_visual_resolve_once(self) -> None:
        """A robot container, a link, and its geometry all resolve to one articulation root."""
        paths = [str(path) for path in self.targets.body_targets if path.HasPrefix(Sdf.Path("/Ant"))]
        self.assertGreater(len(paths), 1)
        root = self.targets.resolve([Sdf.Path("/Ant")])
        self.assertEqual(len(root), 1)
        self.assertTrue(root[0][1])
        self.assertEqual(self.targets.resolve([Sdf.Path(paths[-1])]), root)
        self.assertEqual(self.targets.resolve([Sdf.Path(paths[-1] + "/collisions")]), root)
        session = self._session(["/Ant", *paths])
        self.assertEqual(len(session.views), 1)
        before = {path: self._body_pose(path) for path in paths}
        cube = self._body_pose("/Cube")
        delta = RtGf.Matrix4d(1.0).SetTranslate(RtGf.Vec3d(0, 0, 0.5 / self.METERS_PER_UNIT))
        session.apply(delta)
        for path in paths:
            np.testing.assert_allclose(self._body_pose(path)[:3], before[path][:3] + [0, 0, 0.5], atol=1e-4)
        np.testing.assert_array_equal(self._body_pose("/Cube"), cube)
        # Rotation about the origin must rigidly rotate every link, not just the root body_q.
        before = {path: self._body_pose(path) for path in paths}
        session.apply(RtGf.Matrix4d(1.0).SetRotate(RtGf.Rotation(RtGf.Vec3d(0, 0, 1), 90)))
        for path in paths:
            x, y, z = before[path][:3]
            np.testing.assert_allclose(self._body_pose(path)[:3], [-y, x, z], atol=1e-4)
        root_before_step = self._body_pose(root[0][0])
        dt = 1.0 / 120
        for _ in range(3):
            self.runtime.step_sim(dt)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), self.original_usd)

    def test_articulation_labels_differ_from_root_body(self) -> None:
        """Container and fixed-joint articulation labels support translating and rotating all links."""
        self.manipulator = gizmo.NewtonTransformManipulator()
        for name, label in (("FloatingRobot", "/FloatingRobot"), ("FixedRobot", "/FixedRobot/anchor")):
            paths = [f"/{name}/base", f"/{name}/child"]
            self.assertEqual(self.targets.resolve([Sdf.Path(paths[1])]), [(label, True)])
            gizmo._update_hierarchy(self.runtime)
            self.assertTrue(self.manipulator.on_selection_changed(self.stage, [Sdf.Path(paths[1])]))
            model = self.manipulator.model
            self.assertEqual(str(model._pivot_prim.GetPath()), paths[0])
            np.testing.assert_allclose(
                model._no_scale_transform_manipulator.ExtractTranslation(), self._body_pose(paths[0])[:3], atol=1e-4
            )
            session = self._session([f"/{name}", *paths])
            self.assertEqual(len(session.views), 1)
            before = [self._body_pose(path) for path in paths]
            session.apply(RtGf.Matrix4d(1.0).SetTranslate(RtGf.Vec3d(0, 0, 0.5)))
            for path, pose in zip(paths, before):
                np.testing.assert_allclose(self._body_pose(path)[:3], pose[:3] + [0, 0, 0.5], atol=1e-4)
            before = [self._body_pose(path) for path in paths]
            session.apply(RtGf.Matrix4d(1.0).SetRotate(RtGf.Rotation(RtGf.Vec3d(0, 0, 1), 90)))
            for path, pose in zip(paths, before):
                np.testing.assert_allclose(self._body_pose(path)[:3], [-pose[1], pose[0], pose[2]], atol=1e-4)
            root_pose = self._body_pose(paths[0])
            for _ in range(3):
                self.runtime.step_sim(1.0 / 120.0)
            np.testing.assert_allclose(self._body_pose(paths[0]), root_pose, atol=1e-4)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), self.original_usd)

    async def test_gesture_routing_and_pause(self) -> None:
        """Kit's model moves the solver, ends without USD commands, and drops stale drags on pause."""
        self.manipulator = gizmo.NewtonTransformManipulator()
        self.assertTrue(self.manipulator.on_selection_changed(self.stage, [Sdf.Path("/Cube")]))
        model = self.manipulator.model
        payload = SimpleNamespace(changing_item=SimpleNamespace(operation=Operation.TRANSLATE))
        model.on_began(payload)
        self.assertIsNotNone(model.session)
        before = self._body_pose("/Cube")
        delta = RtGf.Matrix4d(1.0).SetTranslate(RtGf.Vec3d(0.5 / self.METERS_PER_UNIT, 0, 0))
        for _ in range(2):
            target = model._no_scale_transform_manipulator * delta
            model.set_floats(model.get_item("translate"), [target[row][col] for row in range(4) for col in range(4)])
        self.assertAlmostEqual(float(self._body_pose("/Cube")[0]), float(before[0] + 1.0), delta=1e-4)
        model.on_ended(payload)
        self.assertIsNone(model.session)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), self.original_usd)
        model.on_began(payload)
        self.timeline.pause()
        await omni.kit.app.get_app().next_update_async()
        model._transform_selected_prims(delta, RtGf.Matrix4d(1.0), RtGf.Vec3d(1), gizmo.OpFlag.TRANSLATE)
        self.assertIsNone(model.session)
        self.assertAlmostEqual(float(self._body_pose("/Cube")[0]), float(before[0] + 1.0), delta=1e-4)

    def test_yields_for_physx_scaling_and_nonphysics_selection(self) -> None:
        """Newton's runtime gizmo leaves other engines and authoring operations to their existing handlers."""
        self.manipulator = gizmo.NewtonTransformManipulator()
        with patch.object(gizmo, "get_active_physics_engine", return_value="physx"):
            self.assertFalse(self.manipulator.on_selection_changed(self.stage, [Sdf.Path("/Cube")]))
        self.assertFalse(self.manipulator.on_selection_changed(self.stage, [Sdf.Path("/Decoration")]))
        self.settings.set(Constants.TRANSFORM_OP_SETTING, Constants.TRANSFORM_OP_SCALE)
        self.assertFalse(self.manipulator.on_selection_changed(self.stage, [Sdf.Path("/Cube")]))
        self.settings.set(Constants.TRANSFORM_OP_SETTING, Constants.TRANSFORM_OP_MOVE)
        self.assertTrue(self.manipulator.on_selection_changed(self.stage, [Sdf.Path("/Ant")]))

    async def test_registered_viewport_gizmo_and_reset(self) -> None:
        """Use the automatically registered viewport gizmo, including rotate mode and stop/reset."""
        selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths(["/Cube"], False)
        for _ in range(2):
            await omni.kit.app.get_app().next_update_async()
        selector = get_manipulator_selector("")
        self.assertIn("omni.physxsupportui", selector._manipulators)
        active = [
            manipulator
            for name, group in selector._manipulators.items()
            if name in (gizmo._MANIPULATOR_NAME, "omni.kit.manipulator.prim.core", "omni.physxsupportui")
            for manipulator in group
            if manipulator.enabled
        ]
        self.assertTrue(active)
        self.assertTrue(
            all(isinstance(manipulator, gizmo.NewtonTransformManipulator) for manipulator in active),
            f"Active {[type(m).__name__ for m in active]}, order {selector._order_manager.orders_dict}, "
            f"registered {list(selector._manipulators)}",
        )
        model = active[0].model
        original = self._body_pose("/Cube")
        payload = SimpleNamespace(changing_item=SimpleNamespace(operation=Operation.TRANSLATE))
        model.on_began(payload)
        delta = RtGf.Matrix4d(1.0).SetTranslate(RtGf.Vec3d(1, 0, 0))
        target = model._no_scale_transform_manipulator * delta
        model.set_floats(model.get_item("translate"), [target[row][col] for row in range(4) for col in range(4)])
        model.on_ended(payload)
        self.assertAlmostEqual(
            float(model._no_scale_transform_manipulator.ExtractTranslation()[0]),
            float(self._body_pose("/Cube")[0]),
            delta=1e-4,
            msg=f"Pivot {model._pivot_prim!r}, world {model._pivot_prim.GetAttribute('omni:fabric:worldMatrix').Get()}",
        )
        self.settings.set(Constants.TRANSFORM_OP_SETTING, Constants.TRANSFORM_OP_ROTATE)
        await omni.kit.app.get_app().next_update_async()
        self.assertTrue(active[0].enabled)
        payload.changing_item.operation = Operation.ROTATE
        model.on_began(payload)
        pivot = model._no_scale_transform_manipulator.ExtractTranslation()
        delta = (
            RtGf.Matrix4d(1).SetTranslate(-pivot)
            * RtGf.Matrix4d(1).SetRotate(RtGf.Rotation(RtGf.Vec3d(0, 1, 0), 45))
            * RtGf.Matrix4d(1).SetTranslate(pivot)
        )
        target = model._no_scale_transform_manipulator * delta
        model.set_floats(model.get_item("rotate"), [target[row][col] for row in range(4) for col in range(4)])
        model.on_ended(payload)
        moved = self._body_pose("/Cube")
        np.testing.assert_allclose(moved[:3], original[:3] + [1, 0, 0], atol=1e-4)
        self.assertAlmostEqual(abs(float(moved[4])), float(np.sin(np.pi / 8)), delta=1e-4)
        self.assertEqual(self.stage.GetRootLayer().ExportToString(), self.original_usd)
        model.on_began(payload)
        self.timeline.stop()
        await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(model.session)
        self.assertFalse(active[0].enabled)
        self.timeline.play()
        await omni.kit.app.get_app().next_update_async()
        np.testing.assert_allclose(self._body_pose("/Cube"), original, atol=1e-4)


class TestNewtonTransformManipulatorCPU(TestNewtonTransformManipulator):
    """Run the same runtime interactions on CPU."""

    DEVICE = "cpu"
