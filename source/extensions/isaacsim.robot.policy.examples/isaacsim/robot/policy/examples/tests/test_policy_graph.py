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

"""Graph execution, robot selection, artifact resolution, and lifecycle regressions."""

from __future__ import annotations

import hashlib
import tempfile
from contextlib import chdir
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
from typing import Any
from unittest.mock import MagicMock, patch

import numpy as np
import omni.graph.core as og
import omni.kit.app
import omni.kit.test
import omni.usd
import torch
import yaml
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.experimental.utils import app as app_utils
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot.policy.examples import PolicyArtifact, PolicySpec, RobotPolicyRunner, create_policy_graph
from isaacsim.robot.policy.examples.env_config import PolicyEnvConfig
from isaacsim.robot.policy.examples.graph import authoring
from isaacsim.robot.policy.examples.graph.authoring import resolve_artifact_path
from isaacsim.robot.policy.examples.graph.state import PolicyState
from isaacsim.robot.policy.examples.spec import read_artifact_bytes
from isaacsim.robot.policy.examples.usd_props import spawn_policy_robot
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics


class _FeedbackPolicy(torch.nn.Module):
    """Small deterministic policy whose previous-action input makes reset observable."""

    def forward(self, observation: torch.Tensor) -> torch.Tensor:
        """Return a joint target based on the command and previous action."""
        return observation[:1] * 0.25 + observation[3:4] * 0.5


def _write_artifact(directory: Path) -> PolicyArtifact:
    model_path = directory / "policy.pt"
    torch.jit.trace(_FeedbackPolicy(), torch.zeros(4)).save(str(model_path))
    env = {
        "sim": {"dt": 0.005, "render_interval": 1},
        "decimation": 2,
        "scene": {
            "robot": {
                "init_state": {"pos": [100, 200, 300], "joint_pos": {".*": 0.0}, "joint_vel": {".*": 0.0}},
                "actuators": {
                    "joints": {
                        "class_type": "isaaclab.actuators:ImplicitActuator",
                        "joint_names_expr": [".*"],
                        "stiffness": 40.0,
                        "damping": 4.0,
                        "effort_limit_sim": 100.0,
                        "velocity_limit_sim": 20.0,
                    }
                },
            }
        },
    }
    descriptor = {
        "observations": {
            "policy": [
                {"full_path": "isaaclab.envs.mdp.observations.generated_commands", "shape": [3]},
                {"full_path": "isaaclab.envs.mdp.observations.last_action", "shape": [1]},
            ]
        },
        "actions": [
            {
                "full_path": "isaaclab.envs.mdp.actions.joint_actions.JointPositionAction",
                "shape": [1],
                "joint_names": ["hinge"],
                "scale": 1.0,
                "offset": [0.0],
            }
        ],
    }
    (directory / "env.yaml").write_text(yaml.safe_dump(env))
    (directory / "IO_descriptors.yaml").write_text(yaml.safe_dump(descriptor))
    return PolicyArtifact.from_bundle(str(directory), model_sha256=hashlib.sha256(model_path.read_bytes()).hexdigest())


def _author_robot(stage: Usd.Stage, path: str, x: float) -> None:
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(x, 0.0, 1.0))
    root.AddRotateZOp().Set(30.0)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    for name in ("base", "link"):
        body = UsdGeom.Xform.Define(stage, f"{path}/{name}").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(body)
        mass = UsdPhysics.MassAPI.Apply(body)
        mass.CreateMassAttr(1.0)
        mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.1))
    fixed = UsdPhysics.FixedJoint.Define(stage, f"{path}/fixed")
    fixed.CreateBody1Rel().SetTargets([f"{path}/base"])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(x, 0.0, 1.0))
    fixed.CreateLocalRot0Attr(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 0, 1), 30.0).GetQuat()))
    joint = UsdPhysics.RevoluteJoint.Define(stage, f"{path}/hinge")
    joint.CreateBody0Rel().SetTargets([f"{path}/base"])
    joint.CreateBody1Rel().SetTargets([f"{path}/link"])
    joint.CreateAxisAttr("Z")
    joint.CreateLowerLimitAttr(-170.0)
    joint.CreateUpperLimitAttr(170.0)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(40.0)
    drive.CreateDampingAttr(4.0)
    drive.CreateMaxForceAttr(100.0)


class TestPolicyGraph(omni.kit.test.AsyncTestCase):
    """Exercise the generated node with a local model on the configured physics engine."""

    async def setUp(self) -> None:
        """Create an isolated local policy fixture and physics stage."""
        self._directory = tempfile.TemporaryDirectory()
        self.directory = Path(self._directory.name)
        self.artifact = _write_artifact(self.directory)
        self._device = SimulationManager.get_physics_sim_device()
        self._dt = SimulationManager.get_physics_dt() if omni.usd.get_context().get_stage() is not None else None
        app_utils.stop()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdPhysics.Scene.Define(self.stage, "/World/PhysicsScene").CreateGravityMagnitudeAttr().Set(0.0)
        SimulationManager.set_physics_sim_device("cuda")
        SimulationManager.set_physics_dt(0.005)

    async def tearDown(self) -> None:
        """Release the stage and restore simulation settings."""
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()
        await omni.usd.get_context().new_stage_async()
        SimulationManager.set_physics_sim_device(self._device)
        if self._dt is not None:
            SimulationManager.set_physics_dt(self._dt)
        self._directory.cleanup()

    def _state(self, robot_path: str) -> PolicyState:
        from isaacsim.robot.policy.examples.ogn.OgnRunRobotPolicyDatabase import OgnRunRobotPolicyDatabase

        node = og.Controller.node(f"{robot_path}/ControllerGraph/Policy")
        return OgnRunRobotPolicyDatabase.get_internal_state(node, node.get_graph_instance_id())

    async def _play_steps(self, count: int = 20) -> None:
        app_utils.play()
        for _ in range(count):
            await omni.kit.app.get_app().next_update_async()

    async def test_spawn_variants_preserve_active_physics_engine(self) -> None:
        """An export from the other engine cannot replace the active physics representation."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        prim = self.stage.GetPrimAtPath("/World/Robot")
        physics = prim.GetVariantSets().AddVariantSet("Physics")
        for name in ("physx", "mujoco"):
            physics.AddVariant(name)
        colliders = prim.GetVariantSets().AddVariantSet("Colliders")
        colliders.AddVariant("primitives")
        active = "mujoco" if SimulationManager.get_active_physics_engine() == "newton" else "physx"
        other = "physx" if active == "mujoco" else "mujoco"
        data = yaml.safe_load((self.directory / "env.yaml").read_text())
        data["scene"]["robot"]["spawn"] = {"variants": {"Physics": other, "Colliders": "primitives"}}
        config = PolicyEnvConfig(data)
        spawn_policy_robot("/World/Robot", "/unused.usda", config.spawn, {})
        self.assertEqual(physics.GetVariantSelection(), active)
        self.assertEqual(colliders.GetVariantSelection(), "primitives")

    async def test_spawn_skips_missing_variant_sets(self) -> None:
        """Deployment assets without training-only variant sets retain their authored configuration."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        prim = self.stage.GetPrimAtPath("/World/Robot")
        colliders = prim.GetVariantSets().AddVariantSet("Colliders")
        colliders.AddVariant("primitives")
        data = yaml.safe_load((self.directory / "env.yaml").read_text())
        data["scene"]["robot"]["spawn"] = {
            "variants": {"collision_profile": "feet_only", "hands": "none", "Colliders": "primitives"}
        }
        spawn_policy_robot("/World/Robot", "/unused.usda", PolicyEnvConfig(data).spawn, {})
        self.assertEqual(prim.GetVariantSets().GetNames(), ["Colliders"])
        self.assertEqual(colliders.GetVariantSelection(), "primitives")

    async def test_spawn_rejects_unknown_variant_selection(self) -> None:
        """A typo in an existing variant set must not silently remove its physics configuration."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        colliders = self.stage.GetPrimAtPath("/World/Robot").GetVariantSets().AddVariantSet("Colliders")
        colliders.AddVariant("primitives")
        colliders.SetVariantSelection("primitives")
        data = yaml.safe_load((self.directory / "env.yaml").read_text())
        data["scene"]["robot"]["spawn"] = {"variants": {"Colliders": "missing"}}
        with self.assertRaisesRegex(ValueError, "does not provide variant Colliders='missing'"):
            spawn_policy_robot("/World/Robot", "/unused.usda", PolicyEnvConfig(data).spawn, {})
        self.assertEqual(colliders.GetVariantSelection(), "primitives")

    async def test_graph_existing_robot_does_not_require_exported_variants(self) -> None:
        """A graph can attach to an existing robot without the training asset's variant sets."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        path = self.directory / "env.yaml"
        data = yaml.safe_load(path.read_text())
        data["scene"]["robot"]["spawn"] = {"variants": {"Physics": "mujoco", "Colliders": "primitives"}}
        path.write_text(yaml.safe_dump(data))
        create_policy_graph("/World/Robot", self.artifact)
        self.assertTrue(self.stage.GetPrimAtPath("/World/Robot/ControllerGraph"))
        self.assertEqual(self.stage.GetPrimAtPath("/World/Robot").GetVariantSets().GetNames(), [])

    def _export_external_forces(self, value: bool) -> None:
        """Rewrite the fixture so it exports the PhysX force-integration setting."""
        path = self.directory / "env.yaml"
        data = yaml.safe_load(path.read_text())
        data["sim"]["physics"] = {"enable_external_forces_every_iteration": value}
        path.write_text(yaml.safe_dump(data))

    async def test_exported_force_integration_default_needs_no_scene_change(self) -> None:
        """An export that keeps the PhysX default authors nothing, whatever the number of scenes."""
        if SimulationManager.get_active_physics_engine() != "physx":
            self.skipTest("The force-integration setting is a PhysX scene property")
        attribute = "physxScene:enableExternalForcesEveryIteration"
        self._export_external_forces(False)
        for name, scene_paths in (("none", []), ("two", ["/World/PhysicsScene", "/World/OtherScene"])):
            with self.subTest(scenes=name):
                await omni.usd.get_context().new_stage_async()
                self.stage = omni.usd.get_context().get_stage()
                for path in scene_paths:
                    UsdPhysics.Scene.Define(self.stage, path)
                await omni.kit.app.get_app().next_update_async()
                self.assertEqual(len(SimulationManager.get_physics_scenes()), len(scene_paths))
                _author_robot(self.stage, "/World/Robot", 0.0)
                create_policy_graph("/World/Robot", self.artifact)
                self.assertTrue(self.stage.GetPrimAtPath("/World/Robot/ControllerGraph"))
                for path in scene_paths:
                    self.assertFalse(self.stage.GetPrimAtPath(path).GetAttribute(attribute).HasAuthoredValue())

    async def test_exported_force_integration_is_authored_on_the_only_scene(self) -> None:
        """An export that changes the setting authors it on the single scene and refuses an ambiguous stage."""
        if SimulationManager.get_active_physics_engine() != "physx":
            self.skipTest("The force-integration setting is a PhysX scene property")
        attribute = "physxScene:enableExternalForcesEveryIteration"
        self._export_external_forces(True)
        await omni.kit.app.get_app().next_update_async()
        _author_robot(self.stage, "/World/Robot", 0.0)
        create_policy_graph("/World/Robot", self.artifact)
        self.assertIs(self.stage.GetPrimAtPath("/World/PhysicsScene").GetAttribute(attribute).Get(), True)

        other = UsdPhysics.Scene.Define(self.stage, "/World/OtherScene").GetPrim()
        await omni.kit.app.get_app().next_update_async()
        _author_robot(self.stage, "/World/Second", 2.0)
        with self.assertRaisesRegex(ValueError, "enable_external_forces_every_iteration=True .* 2 physics scenes"):
            create_policy_graph("/World/Second", self.artifact)
        self.assertFalse(other.GetAttribute(attribute).HasAuthoredValue())

        # Scenes that already use the exported value need no decision from the runner.
        other.CreateAttribute(attribute, Sdf.ValueTypeNames.Bool).Set(True)
        create_policy_graph("/World/Second", self.artifact)
        self.assertTrue(self.stage.GetPrimAtPath("/World/Second/ControllerGraph"))

    async def test_exported_force_integration_change_requires_a_scene(self) -> None:
        """An export that changes the setting cannot be honored on a stage without a physics scene."""
        if SimulationManager.get_active_physics_engine() != "physx":
            self.skipTest("The force-integration setting is a PhysX scene property")
        self._export_external_forces(True)
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        await omni.kit.app.get_app().next_update_async()
        _author_robot(self.stage, "/World/Robot", 0.0)
        with self.assertRaisesRegex(ValueError, "0 physics scenes"):
            create_policy_graph("/World/Robot", self.artifact)

    async def test_two_robots_stop_replay_and_removal(self) -> None:
        """Two graphs keep independent feedback and release their runners on Stop/removal."""
        for name, x, command in (("A", 2.0, 1.0), ("B", -2.0, -1.0)):
            path = f"/World/{name}"
            _author_robot(self.stage, path, x)
            before = UsdGeom.Xformable(self.stage.GetPrimAtPath(path)).GetLocalTransformation()
            create_policy_graph(path, self.artifact, command=(command, 0.0, 0.0))
            self.assertEqual(before, UsdGeom.Xformable(self.stage.GetPrimAtPath(path)).GetLocalTransformation())
        await self._play_steps()
        a, b = self._state("/World/A"), self._state("/World/B")
        self.assertFalse(a.failed)
        self.assertFalse(b.failed)
        self.assertIsNotNone(a.runner)
        self.assertIsNotNone(b.runner)
        self.assertIsNot(a.runner, b.runner)
        self.assertGreater(float(a.runner.articulation.get_dof_position_targets().numpy()[0, 0]), 0.0)
        self.assertLess(float(b.runner.articulation.get_dof_position_targets().numpy()[0, 0]), 0.0)
        self.assertEqual(a.runner._position, [2.0, 0.0, 1.0])
        old_runner = a.runner
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(a.runner)
        self.assertIsNone(b.runner)
        await self._play_steps()
        self.assertIsNot(a.runner, old_runner)
        self.assertFalse(a.failed)
        self.stage.RemovePrim("/World/A/ControllerGraph")
        await omni.kit.app.get_app().next_update_async()
        self.assertIsNone(a.runner)
        self.assertIsNotNone(b.runner)

    async def test_existing_robot_preserves_placement_and_default_reset_pose(self) -> None:
        """Existing robots reset to the scene pose, never the training config's root pose."""
        _author_robot(self.stage, "/World/Robot", 3.0)
        robot = Articulation("/World/Robot", reset_xform_op_properties=False)
        runner = RobotPolicyRunner(
            PolicySpec(engines={SimulationManager.get_active_physics_engine(): self.artifact}),
            prim_path="/World/Robot",
            articulation=robot,
        )
        try:
            await self._play_steps(5)
            runner.initialize()
            runner.restart_from_default_state([0.0, 0.0, 0.0])
            np.testing.assert_allclose(robot.get_world_poses()[0].numpy()[0], [3.0, 0.0, 1.0], atol=1e-5)
        finally:
            runner.close()

    async def test_manual_graph_uses_physics_step_scheduling(self) -> None:
        """Adding the policy node to a default graph enables real physics-triggered commands."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        keys = og.Controller.Keys
        graph, _, _, _ = og.Controller.edit(
            {"graph_path": "/World/Robot/ControllerGraph", "evaluator_name": "execution"},
            {},
        )
        self.assertEqual(graph.get_pipeline_stage(), og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_SIMULATION)
        og.Controller.edit(
            graph,
            {
                keys.CREATE_NODES: [
                    ("Policy", "isaacsim.robot.policy.examples.RunRobotPolicy"),
                    ("PhysicsStep", "isaacsim.core.nodes.OnPhysicsStep"),
                ],
                keys.CONNECT: [
                    ("PhysicsStep.outputs:step", "Policy.inputs:execIn"),
                ],
                keys.SET_VALUES: [
                    ("Policy.inputs:targetPrim", [Sdf.Path("/World/Robot")]),
                    ("Policy.inputs:modelPath", self.artifact.model_path),
                    ("Policy.inputs:envConfigPath", self.artifact.env_config_path),
                    ("Policy.inputs:descriptorPath", self.artifact.descriptor_path),
                    ("Policy.inputs:modelSha256", self.artifact.model_sha256),
                    ("Policy.inputs:command", [1.0, 0.0, 0.0]),
                ],
            },
        )
        self.assertEqual(graph.get_pipeline_stage(), og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND)
        self.assertFalse(self.stage.GetPrimAtPath("/World/Robot/ControllerGraph/Policy").HasAttribute("inputs:dt"))
        await self._play_steps()
        state = self._state("/World/Robot")
        self.assertFalse(state.failed)
        self.assertIsNotNone(state.runner)
        self.assertGreater(float(state.runner.articulation.get_dof_position_targets().numpy()[0, 0]), 0.0)

    async def test_saved_asset_references_remap_targets_and_relative_files(self) -> None:
        """A saved graph's internal target remaps separately in two references."""
        _author_robot(self.stage, "/Robot", 0.0)
        create_policy_graph("/Robot", self.artifact)
        node = self.stage.GetPrimAtPath("/Robot/ControllerGraph/Policy")
        for name, filename in (
            ("modelPath", "policy.pt"),
            ("envConfigPath", "env.yaml"),
            ("descriptorPath", "IO_descriptors.yaml"),
        ):
            node.GetAttribute(f"inputs:{name}").Set(filename)
        self.stage.SetDefaultPrim(self.stage.GetPrimAtPath("/Robot"))
        asset_path = self.directory / "robot.usda"
        self.stage.GetRootLayer().Export(str(asset_path))
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(self.stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        UsdPhysics.Scene.Define(self.stage, "/World/PhysicsScene").CreateGravityMagnitudeAttr().Set(0.0)
        SimulationManager.set_physics_dt(0.005)
        for name in ("First", "Second"):
            root = self.stage.DefinePrim(f"/World/{name}", "Xform")
            root.GetReferences().AddReference(str(asset_path))
            node = self.stage.GetPrimAtPath(f"/World/{name}/ControllerGraph/Policy")
            self.assertEqual(node.GetRelationship("inputs:targetPrim").GetTargets(), [root.GetPath()])
            # USD uses forward slashes even when native Windows paths use backslashes.
            self.assertEqual(
                Path(resolve_artifact_path(node, "modelPath", "policy.pt")), Path(self.artifact.model_path)
            )
        await self._play_steps()
        self.assertIsNotNone(self._state("/World/First").runner)
        self.assertIsNotNone(self._state("/World/Second").runner)

    async def test_invalid_target_and_artifacts_fail_before_graph_creation(self) -> None:
        """Reject missing robots, multiple articulations, and unsupported descriptors."""
        with self.assertRaisesRegex(ValueError, "does not exist"):
            create_policy_graph("/World/Missing", self.artifact)
        _author_robot(self.stage, "/World/Group/A", 0.0)
        _author_robot(self.stage, "/World/Group/B", 1.0)
        with self.assertRaisesRegex(ValueError, "exactly one articulation"):
            create_policy_graph("/World/Group", self.artifact)
        descriptor = yaml.safe_load(Path(self.artifact.descriptor_path).read_text())
        descriptor["observations"]["policy"][0]["full_path"] = "custom.unsupported_observation"
        Path(self.artifact.descriptor_path).write_text(yaml.safe_dump(descriptor))
        with self.assertRaisesRegex(ValueError, "not supported"):
            create_policy_graph("/World/Group/A", self.artifact)
        self.assertFalse(self.stage.GetPrimAtPath("/World/Group/A/ControllerGraph"))

    async def test_timing_and_runtime_input_validation(self) -> None:
        """Reject rate mismatch and input changes without advancing the existing runner."""
        state = PolicyState()
        signature = (
            "/World/Robot",
            self.artifact.model_path,
            self.artifact.env_config_path,
            self.artifact.descriptor_path,
            self.artifact.model_sha256,
        )
        try:
            SimulationManager.set_physics_dt(1.0 / 60.0)
            with self.assertRaisesRegex(ValueError, "requires 200 Hz.*configured for 60 Hz"):
                state.step(signature, (0, 0, 0))
            self.assertIsNone(state.runner)
            state.runner = MagicMock(physics_dt=0.005)
            state.signature = signature
            with self.assertRaisesRegex(ValueError, "Time Steps Per Second to 200"):
                state.step(signature, (0, 0, 0))
            SimulationManager.set_physics_dt(0.005)
            with self.assertRaisesRegex(ValueError, "finite"):
                state.step(signature, (float("nan"), 0, 0))
            with self.assertRaisesRegex(RuntimeError, "Stop playback"):
                state.step(("/World/Other", *signature[1:]), (0, 0, 0))
            state.runner.step.assert_not_called()
        finally:
            state.dispose()

    async def test_scene_timestep_mismatch_latches_until_corrected_and_restarted(self) -> None:
        """Reject 60 Hz physics for a 200 Hz policy, even with a stale authored dt value."""
        from isaacsim.robot.policy.examples.ogn.OgnRunRobotPolicyDatabase import OgnRunRobotPolicyDatabase

        _author_robot(self.stage, "/World/Robot", 0.0)
        create_policy_graph("/World/Robot", self.artifact)
        node = self.stage.GetPrimAtPath("/World/Robot/ControllerGraph/Policy")
        self.assertFalse(node.HasAttribute("inputs:dt"))
        # Old saved graphs may still contain the removed input; it must never override scene timing.
        node.CreateAttribute("inputs:dt", Sdf.ValueTypeNames.Double).Set(0.005)
        SimulationManager.set_physics_dt(1.0 / 60.0)
        with patch.object(OgnRunRobotPolicyDatabase, "log_error") as log_error:
            await self._play_steps()
            state = self._state("/World/Robot")
            self.assertTrue(state.failed)
            self.assertIsNone(state.runner)
            log_error.assert_called_once()
            self.assertIn("requires 200 Hz", log_error.call_args.args[0])
            self.assertIn("configured for 60 Hz", log_error.call_args.args[0])
            self.assertIn("Time Steps Per Second to 200", log_error.call_args.args[0])
        app_utils.stop()
        await omni.kit.app.get_app().next_update_async()
        SimulationManager.set_physics_dt(0.005)
        await self._play_steps()
        self.assertFalse(state.failed)
        self.assertIsNotNone(state.runner)

    async def test_compute_latches_error_and_releases_runner(self) -> None:
        """Execution failures close resources and log once until a stop event clears the latch."""
        from isaacsim.robot.policy.examples.ogn.OgnRunRobotPolicyDatabase import OgnRunRobotPolicyDatabase

        OgnRunRobotPolicy = OgnRunRobotPolicyDatabase.NODE_TYPE_CLASS

        state = PolicyState()
        state.runner = MagicMock()
        runner = state.runner
        db = SimpleNamespace(per_instance_state=state, inputs=SimpleNamespace(targetPrim=[]), log_error=MagicMock())
        try:
            with patch.object(SimulationManager, "get_physics_simulation_view", return_value=object()):
                self.assertFalse(OgnRunRobotPolicy.compute(db))
                self.assertFalse(OgnRunRobotPolicy.compute(db))
            runner.close.assert_called_once()
            db.log_error.assert_called_once()
            self.assertIsNone(state.runner)
            state.on_stop(None)
            self.assertFalse(state.failed)
        finally:
            state.dispose()

    async def test_relative_paths_require_saved_layer(self) -> None:
        """Anonymous stages cannot silently resolve artifact paths against the process cwd."""
        node = self.stage.DefinePrim("/Node")
        node.CreateAttribute("inputs:modelPath", Sdf.ValueTypeNames.String).Set("policy.pt")
        with self.assertRaisesRegex(ValueError, "saved authoring layer"):
            resolve_artifact_path(node, "modelPath", "policy.pt")
        with self.assertRaisesRegex(ValueError, "must name"):
            resolve_artifact_path(node, "modelPath", "")

    async def test_missing_relative_files_do_not_use_working_directory(self) -> None:
        """Missing bundle files fail even if matching filenames exist in the process cwd."""
        bundle = self.directory / "bundle"
        bundle.mkdir()
        stage = Usd.Stage.CreateNew(str(bundle / "graph.usda"))
        node = stage.DefinePrim("/Policy")
        for name, filename in (
            ("modelPath", "policy.pt"),
            ("envConfigPath", "env.yaml"),
            ("descriptorPath", "IO_descriptors.yaml"),
        ):
            node.CreateAttribute(f"inputs:{name}", Sdf.ValueTypeNames.String).Set(filename)
            # The fixture directory already contains valid files with these names.
            with self.subTest(input=name), chdir(self.directory):
                resolved = resolve_artifact_path(node, name, filename)
                self.assertEqual(Path(resolved), bundle / filename)
                with self.assertRaises(FileNotFoundError):
                    read_artifact_bytes(resolved)
                (bundle / filename).write_bytes(b"bundle file")
                self.assertEqual(read_artifact_bytes(resolve_artifact_path(node, name, filename)), b"bundle file")
        stage.GetRootLayer().Save()

    async def test_model_backend_is_validated_before_robot_edits(self) -> None:
        """Nonstandard filenames and explicit backend mismatches fail before robot preparation."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        before = self.stage.GetRootLayer().ExportToString()
        for filename, backend in (
            ("policy.ts", "torchscript"),
            ("weights.bin", "onnx"),
            ("policy.pt", "onnx"),
            ("policy.onnx", "torchscript"),
        ):
            artifact = replace(self.artifact, model_path=str(self.directory / filename), backend=backend)
            with self.subTest(filename=filename, backend=backend):
                with self.assertRaisesRegex(ValueError, "matching backend"):
                    create_policy_graph("/World/Robot", artifact)
                self.assertEqual(self.stage.GetRootLayer().ExportToString(), before)

    async def test_failed_setup_restores_robot_materials_and_graph(self) -> None:
        """Failures during preparation or graph creation restore the root or session edit layer."""
        _author_robot(self.stage, "/World/Robot", 0.0)
        original_spawn = authoring.spawn_policy_robot
        original_materials = RobotPolicyRunner.apply_scene_properties
        original_edit = og.Controller.edit
        root = self.stage.GetRootLayer()
        session = self.stage.GetSessionLayer()
        try:
            for layer in (root, session):
                self.stage.SetEditTarget(layer)
                for failure in ("spawn", "materials", "graph"):
                    before = {item: item.ExportToString() for item in (root, session)}

                    def fail_spawn(*args: Any, **kwargs: Any) -> None:
                        """Fail after writing a robot property."""
                        original_spawn(*args, **kwargs)
                        self.stage.GetPrimAtPath("/World/Robot").CreateAttribute(
                            "rollbackProbe", Sdf.ValueTypeNames.Bool
                        ).Set(True)
                        raise RuntimeError("injected spawn failure")

                    def fail_materials(runner: RobotPolicyRunner) -> None:
                        """Fail after creating material opinions beneath the robot."""
                        original_materials(runner)
                        self.stage.DefinePrim("/World/Robot/PolicyMaterials/TestMaterial", "Material")
                        raise RuntimeError("injected materials failure")

                    def fail_graph(*args: Any, **kwargs: Any) -> None:
                        """Fail after creating a fully populated graph."""
                        original_edit(*args, **kwargs)
                        raise RuntimeError("injected graph failure")

                    target, name, effect = {
                        "spawn": (authoring, "spawn_policy_robot", fail_spawn),
                        "materials": (RobotPolicyRunner, "apply_scene_properties", fail_materials),
                        "graph": (og.Controller, "edit", fail_graph),
                    }[failure]
                    with self.subTest(layer=layer.identifier, failure=failure):
                        with patch.object(target, name, effect):
                            with self.assertRaisesRegex(RuntimeError, "injected"):
                                create_policy_graph("/World/Robot", self.artifact)
                        for item, content in before.items():
                            self.assertEqual(item.ExportToString(), content)
                        self.assertFalse(self.stage.GetPrimAtPath("/World/Robot/ControllerGraph"))
        finally:
            self.stage.SetEditTarget(root)
