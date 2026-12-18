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

"""USD mechanisms shared by Newton solver and query tests."""

from pxr import Gf, Usd, UsdGeom, UsdPhysics


def add_four_bar(stage: Usd.Stage) -> None:
    """Author an actuated four-bar loop with one excluded closing joint.

    Args:
        stage: USD stage supplying the scene to import.
    """
    root = UsdGeom.Xform.Define(stage, "/World/Fourbar").GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    poses = ((0, 0, 2), (-0.5, 0, 2.5), (0, 0, 3), (0.5, 0, 2.5))
    for index, pose in enumerate(poses):
        cube = UsdGeom.Cube.Define(stage, f"/World/Fourbar/Link{index}")
        cube.GetSizeAttr().Set(0.1)
        cube.AddTranslateOp().Set(Gf.Vec3d(*pose))
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(1.0)
    fixed = UsdPhysics.FixedJoint.Define(stage, "/World/Fourbar/Fixed")
    fixed.CreateBody1Rel().SetTargets(["/World/Fourbar/Link0"])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 2))
    anchors = (
        ((-0.5, 0, 0), (0, 0, -0.5)),
        ((0, 0, 0.5), (-0.5, 0, 0)),
        ((0.5, 0, 0), (0, 0, 0.5)),
        ((0, 0, -0.5), (0.5, 0, 0)),
    )
    for index, (anchor0, anchor1) in enumerate(anchors):
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"/World/Fourbar/Joint{index}")
        joint.CreateBody0Rel().SetTargets([f"/World/Fourbar/Link{index}"])
        joint.CreateBody1Rel().SetTargets([f"/World/Fourbar/Link{(index + 1) % 4}"])
        joint.CreateAxisAttr("Y")
        joint.CreateLocalPos0Attr(Gf.Vec3f(*anchor0))
        joint.CreateLocalPos1Attr(Gf.Vec3f(*anchor1))
        if index == 3:
            joint.CreateExcludeFromArticulationAttr(True)
        if index == 0:
            drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
            drive.CreateStiffnessAttr(100.0)
            drive.CreateDampingAttr(10.0)
