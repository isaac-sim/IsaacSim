# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Verify sparse drive commands, freshness checks, and physical motion without teleporting."""

from __future__ import annotations

from importlib import import_module
from unittest.mock import Mock, patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.robot_motion.experimental.motion_generation as mg
import numpy as np
import omni.graph.core as og
import omni.kit.test
import omni.usd
import warp as wp
from isaacsim.core.experimental.prims import Articulation
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.robot_motion.nodes import ObjectSlot
from isaacsim.robot_motion.nodes.ogn.OgnApplyJointStateDatabase import OgnApplyJointStateDatabase
from pxr import Gf, UsdGeom, UsdPhysics


class TestApplyJointState(omni.kit.test.AsyncTestCase):
    """Submit named targets through the graph and verify the articulation moves through physics."""

    async def setUp(self) -> None:
        """Create an isolated stage and track external producer handles."""
        await omni.usd.get_context().new_stage_async()
        self.slots = []

    async def tearDown(self) -> None:
        """Stop physics and release external handles before closing the stage."""
        app_utils.stop()
        await app_utils.update_app_async(steps=2)
        for slot in self.slots:
            slot.close()
        await omni.usd.get_context().new_stage_async()

    def _create_graph(self, robot_path: str) -> tuple[og.Graph, ObjectSlot]:
        """Create an impulse-driven application graph and an external state producer.

        Args:
            robot_path: Articulation root selected by the application node.

        Returns:
            The graph and a producer scoped to its Apply node.
        """
        keys = og.Controller.Keys
        graph, nodes, _, _ = og.Controller.edit(
            {
                "graph_path": "/ApplyGraph",
                "evaluator_name": "execution",
                "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND,
            },
            {
                keys.CREATE_NODES: [
                    ("Impulse", "omni.graph.action.OnImpulseEvent"),
                    ("Apply", "isaacsim.robot_motion.nodes.ApplyJointState"),
                ],
                keys.SET_VALUES: [
                    ("Impulse.inputs:onlyPlayback", False),
                    ("Apply.inputs:robotPath", robot_path),
                    ("Apply.inputs:time", 1.0),
                ],
                keys.CONNECT: [("Impulse.outputs:execOut", "Apply.inputs:execIn")],
            },
        )
        scope = (graph.get_path_to_graph(), nodes[1].get_graph_instance_id())
        slot = ObjectSlot(scope)
        self.slots.append(slot)
        return graph, slot

    async def _evaluate(self, graph: og.Graph) -> None:
        """Trigger one graph execution.

        Args:
            graph: Impulse-driven graph to execute.
        """
        og.Controller.attribute("Impulse.state:enableImpulse", graph_id=graph).set(True)
        await og.Controller.evaluate(graph)

    async def test_sparse_commands_and_invalid_states_do_not_write_unrequested_targets(self) -> None:
        """Map sparse quantities by joint name and reject stale or invalid commands before writes."""
        graph, slot = self._create_graph("/Robot")
        spec = mg.RobotSpec(joint_space=["arm", "wheel", "gripper"])
        desired = spec.joint_state(
            positions=(["arm"], wp.array([0.0], device="cpu")),
            velocities=(["wheel"], wp.array([2.0], device="cpu")),
            efforts=(["gripper"], wp.array([0.3], device="cpu")),
            as_robot_state=True,
        )
        state_input = og.Controller.attribute("Apply.inputs:robotState", graph_id=graph)
        state_input.set(slot.publish(desired, time=1.0))
        articulation = Mock()
        articulation.get_dof_indices.return_value.numpy.return_value = np.array([2, 0, 1])
        module = import_module(OgnApplyJointStateDatabase.NODE_TYPE_CLASS.__module__)
        with patch.object(module, "Articulation", return_value=articulation) as constructor:
            await self._evaluate(graph)
            for setter, expected_value, expected_index in (
                ("set_dof_position_targets", 0.0, 2),
                ("set_dof_velocity_targets", 2.0, 0),
                ("set_dof_efforts", 0.3, 1),
            ):
                call = getattr(articulation, setter).call_args
                np.testing.assert_allclose(call.args[0], [expected_value])
                np.testing.assert_array_equal(call.kwargs["dof_indices"], [expected_index])
            # Repeated execution reuses the articulation binding.
            await self._evaluate(graph)
            constructor.assert_called_once_with("/Robot")
            articulation.set_dof_positions.assert_not_called()
            articulation.set_dof_velocities.assert_not_called()
            articulation.set_world_poses.assert_not_called()

            for state, timestamp in (
                (desired, 0.0),
                (
                    spec.joint_state(positions=wp.array([float("inf"), 0.0, 0.0], device="cpu"), as_robot_state=True),
                    1.0,
                ),
            ):
                articulation.reset_mock()
                state_input.set(slot.publish(state, time=timestamp))
                with patch.object(OgnApplyJointStateDatabase, "log_error") as log_error:
                    await self._evaluate(graph)
                    log_error.assert_called_once()
                articulation.set_dof_position_targets.assert_not_called()
                articulation.set_dof_velocity_targets.assert_not_called()
                articulation.set_dof_efforts.assert_not_called()

            articulation.reset_mock()
            state_input.set(slot.publish(mg.RobotState(spec), time=1.0))
            await self._evaluate(graph)
            self.assertFalse(articulation.mock_calls)

    async def test_position_targets_move_through_physics_without_teleporting(self) -> None:
        """A target changes no measured position immediately, then the drive moves the joint."""
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
        scene.CreateGravityMagnitudeAttr().Set(0.0)
        root = "/World/TargetRobot"
        UsdPhysics.ArticulationRootAPI.Apply(UsdGeom.Xform.Define(stage, root).GetPrim())
        for name in ("base", "slider"):
            body = UsdGeom.Xform.Define(stage, root + "/" + name)
            UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
            mass = UsdPhysics.MassAPI.Apply(body.GetPrim())
            mass.CreateMassAttr().Set(1.0)
            mass.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(0.01))
        fixed = UsdPhysics.FixedJoint.Define(stage, root + "/fixed")
        fixed.CreateBody1Rel().SetTargets([root + "/base"])
        joint = UsdPhysics.PrismaticJoint.Define(stage, root + "/slide")
        joint.CreateBody0Rel().SetTargets([root + "/base"])
        joint.CreateBody1Rel().SetTargets([root + "/slider"])
        joint.CreateAxisAttr().Set("X")
        joint.CreateLowerLimitAttr().Set(-1.0)
        joint.CreateUpperLimitAttr().Set(1.0)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateStiffnessAttr().Set(100.0)
        drive.CreateDampingAttr().Set(20.0)
        drive.CreateMaxForceAttr().Set(100.0)
        self.assertTrue(SimulationManager.switch_physics_engine("physx"))
        SimulationManager.setup_simulation(dt=1.0 / 60.0)
        app_utils.play()
        await app_utils.update_app_async(steps=2)
        robot = Articulation(root)
        graph, slot = self._create_graph(root)
        spec = mg.RobotSpec(joint_space=["slide"])
        desired = spec.joint_state(positions=wp.array([0.4], device="cpu"), as_robot_state=True)
        og.Controller.attribute("Apply.inputs:robotState", graph_id=graph).set(slot.publish(desired, time=1.0))
        before = robot.get_dof_positions().numpy().copy()
        await self._evaluate(graph)
        np.testing.assert_allclose(robot.get_dof_positions().numpy(), before, atol=1e-6)
        await app_utils.update_app_async(steps=60)
        position = float(robot.get_dof_positions().numpy().reshape(-1)[0])
        self.assertGreater(position, 0.1)
        self.assertAlmostEqual(position, 0.4, delta=0.05)
