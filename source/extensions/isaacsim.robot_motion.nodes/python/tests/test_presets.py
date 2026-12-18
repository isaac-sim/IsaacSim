# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES.
# SPDX-License-Identifier: Apache-2.0

"""Check the graph preset with an existing USD articulation."""

import isaacsim.core.experimental.utils.app as app_utils
import omni.graph.core as og
import omni.kit.test
import omni.usd
from isaacsim.robot_motion.nodes import create_controller_graph
from pxr import Gf, UsdGeom, UsdPhysics


class TestControllerPreset(omni.kit.test.AsyncTestCase):
    """Verify that a preset binds the selected articulation without starting playback."""

    async def setUp(self) -> None:
        """Create a fixed-base robot whose articulation root is below the selected prim."""
        app_utils.stop()
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        for path in ("/Robot/base", "/Robot/arm"):
            body = UsdGeom.Xform.Define(stage, path).GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(body)
            mass = UsdPhysics.MassAPI.Apply(body)
            mass.CreateMassAttr(1.0)
            mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.01))
        anchor = UsdPhysics.FixedJoint.Define(stage, "/Robot/anchor")
        anchor.CreateBody1Rel().SetTargets(["/Robot/base"])
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/shoulder")
        joint.CreateBody0Rel().SetTargets(["/Robot/base"])
        joint.CreateBody1Rel().SetTargets(["/Robot/arm"])

    async def tearDown(self) -> None:
        """Discard the fixture and its graphs."""
        await omni.usd.get_context().new_stage_async()

    async def test_wired_joint_and_spatial_presets(self) -> None:
        """Choose a goal shape independently of the factory and wire optional feedback."""
        joint_graph = create_controller_graph("/Robot", goal="joint")
        spatial_graph = create_controller_graph("/Robot/anchor", goal="spatial", read_feedback=True)
        self.assertNotEqual(joint_graph.GetPath(), spatial_graph.GetPath())
        self.assertTrue(app_utils.is_stopped())
        for prim, composer in ((joint_graph, "JointState"), (spatial_graph, "SpatialState")):
            path = str(prim.GetPath())
            composer_name = "ComposeRobotStateFrom" + composer
            self.assertTrue(og.Controller.node(f"{path}/{composer_name}").is_valid())
            for node_prim in prim.GetChildren():
                node = og.Controller.node(str(node_prim.GetPath()))
                self.assertEqual(node_prim.GetName(), node.get_type_name().rsplit(".", 1)[-1])
            self.assertEqual(og.Controller.attribute(path + "/CreateRobotSpec.inputs:jointNames").get(), ["shoulder"])
            self.assertEqual(og.Controller.attribute(path + "/ApplyJointState.inputs:robotPath").get(), "/Robot/anchor")
            self.assertFalse(og.Controller.attribute(path + "/CreateController.inputs:factory").get())
        self.assertFalse(joint_graph.GetChild("ReadRobotState"))
        reader = str(spatial_graph.GetPath()) + "/ReadRobotState"
        self.assertEqual(og.Controller.attribute(reader + ".inputs:robotPath").get(), "/Robot/anchor")
        estimated = og.Controller.attribute(str(spatial_graph.GetPath()) + "/ControllerRuntime.inputs:estimatedState")
        self.assertEqual(
            estimated.get_upstream_connections(), [og.Controller.attribute(reader + ".outputs:robotState")]
        )
