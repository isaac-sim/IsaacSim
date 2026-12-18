# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""DD100 existing-camera binding and build regressions."""

import omni.kit.test
import omni.usd
from isaacsim.core.experimental.utils.prim import join_prim_paths
from isaacsim.replicator.experimental.mobility_gen import MobilityGenCamera
from isaacsim.replicator.mobility_gen.examples import DD100MultiSensorRobot, DD100Robot
from pxr import UsdGeom


class TestDD100(omni.kit.test.AsyncTestCase):
    async def test_existing_camera_transform_is_preserved(self) -> None:
        """Binding a DD100 camera must not reset its asset-authored optical pose."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        DD100Robot.build("/World/dd100")
        path = join_prim_paths("/World/dd100", DD100Robot.front_camera_base_path)
        prim = stage.GetPrimAtPath(path)
        self.assertTrue(prim.IsA(UsdGeom.Camera))
        transform = UsdGeom.Xformable(prim).GetLocalTransformation()
        camera = DD100Robot.build_front_camera("/World/dd100")
        self.assertIsInstance(camera, MobilityGenCamera)
        self.assertEqual(UsdGeom.Xformable(prim).GetLocalTransformation(), transform)
        self.assertEqual(stage.GetPrimAtPath("/World/dd100").GetVariantSets().GetVariantSelection("Sensors"), "Enabled")

    async def test_build_disables_ros_and_keeps_sensors(self) -> None:
        """Both ordinary builders exclude ROS drive while retaining the existing sensors."""
        for robot_type in (DD100Robot, DD100MultiSensorRobot):
            with self.subTest(robot_type=robot_type.__name__):
                await omni.usd.get_context().new_stage_async()
                stage = omni.usd.get_context().get_stage()
                stage.GetRootLayer().expressionVariables = {"unrelated": True}
                robot_type.build("/World/dd100")
                self.assertEqual(stage.GetRootLayer().expressionVariables, {"unrelated": True, "ROS": False})
                self.assertFalse(stage.GetPrimAtPath("/World/dd100/ROS_Drive"))
                robot = stage.GetPrimAtPath("/World/dd100")
                self.assertEqual(robot.GetVariantSets().GetVariantSelection("Sensors"), "Enabled")
                camera_path = join_prim_paths("/World/dd100", DD100Robot.front_camera_base_path)
                self.assertTrue(stage.GetPrimAtPath(camera_path).IsA(UsdGeom.Camera))
