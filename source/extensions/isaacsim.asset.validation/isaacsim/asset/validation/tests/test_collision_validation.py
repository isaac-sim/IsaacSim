# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Regression tests for joint adjacency and contact reporting inside native instances."""

import omni.kit.test
from isaacsim.asset.validation.collision_validation import NonAdjacentCollisionMeshesDoNotClash
from pxr import Gf, Usd, UsdGeom, UsdPhysics


class TestCollisionValidation(omni.kit.test.AsyncTestCase):
    """Exercise BA.002 on overlapping cubes with and without a connecting joint."""

    async def test_contacts_in_instance(self) -> None:
        """Keep touching bodies visible to the validator and restore the authored stage."""
        stage = Usd.Stage.CreateInMemory()
        world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
        stage.SetDefaultPrim(world)
        UsdPhysics.Scene.Define(stage, "/World/Scene")
        template = stage.CreateClassPrim("/Template")
        for index in range(2):
            cube = UsdGeom.Cube.Define(stage, f"/Template/Body{index}")
            cube.CreateSizeAttr(1)
            cube.AddTranslateOp().Set(Gf.Vec3d(index * 0.99, 0, 0))
            UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
            UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())

        instance = UsdGeom.Xform.Define(stage, "/World/Robot").GetPrim()
        instance.GetReferences().AddInternalReference(template.GetPath())
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            instance.SetInstanceable(True)
        joint = UsdPhysics.RevoluteJoint.Define(stage, "/Template/Joint")
        joint.CreateBody0Rel().SetTargets(["/Template/Body0"])
        joint.CreateBody1Rel().SetTargets(["/Template/Body1"])
        joint.CreateLocalPos0Attr(Gf.Vec3f(0.495, 0, 0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(-0.495, 0, 0))
        joint.CreateCollisionEnabledAttr(True)

        for joint_present in (True, False):
            with self.subTest(joint_present=joint_present):
                joint.GetPrim().SetActive(joint_present)
                original_layer = stage.GetRootLayer().ExportToString()
                original_session = stage.GetSessionLayer().ExportToString()
                original_target = stage.GetEditTarget()
                checker = NonAdjacentCollisionMeshesDoNotClash()
                checker.CheckStage(stage)
                self.assertEqual(checker.collisions_pairs, {("/World/Robot/Body0", "/World/Robot/Body1")})
                issues = checker.GetIssues()
                self.assertEqual(len(issues), 0 if joint_present else 1)
                if issues:
                    self.assertIn("are not adjacent", issues[0].message)
                self.assertEqual(stage.GetEditTarget(), original_target)
                self.assertEqual(stage.GetSessionLayer().ExportToString(), original_session)
                self.assertEqual(stage.GetRootLayer().ExportToString(), original_layer)
                self.assertTrue(stage.GetPrimAtPath("/World/Robot/Body0").IsInstanceProxy())
