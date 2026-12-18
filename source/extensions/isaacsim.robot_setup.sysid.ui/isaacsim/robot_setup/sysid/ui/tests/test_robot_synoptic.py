# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Robot synoptic layout and the stage data it is built from."""

from __future__ import annotations

import numpy as np
import omni.kit.test
from isaacsim.robot_setup.sysid.ui.robot_synoptic import (
    axes_from_view_matrix,
    build_link_silhouettes,
    build_synoptic_layout,
    mass_heat_color,
    reproject_silhouettes,
)
from isaacsim.robot_setup.sysid.ui.robot_synoptic_stage import (
    LinkGeometry,
    owning_body_path,
    read_robot_synoptic,
)
from isaacsim.robot_setup.sysid.ui.robot_synoptic_view import mass_range, normalized_point
from pxr import Gf, Usd, UsdGeom, UsdPhysics


def _two_link_stage() -> Usd.Stage:
    """A base and an arm cube joined by a revolute joint one meter up."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    for name, height, mass in (("base", 0.5, 4.0), ("arm", 1.5, 1.0)):
        link = UsdGeom.Xform.Define(stage, f"/robot/{name}")
        link.AddTranslateOp().Set(Gf.Vec3d(0.0, 0.0, height))
        UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())
        UsdPhysics.MassAPI.Apply(link.GetPrim()).CreateMassAttr(mass)
        cube = UsdGeom.Cube.Define(stage, f"/robot/{name}/collision")
        cube.CreateSizeAttr(1.0)
        # A collider that carries its own mass is not a second body.
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(0.1)
    joint = UsdPhysics.RevoluteJoint.Define(stage, "/robot/base/elbow")
    joint.CreateBody0Rel().SetTargets(["/robot/base"])
    joint.CreateBody1Rel().SetTargets(["/robot/arm"])
    joint.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, -0.5))
    return stage


class RobotSynopticTests(omni.kit.test.AsyncTestCase):
    async def test_stage_reader_draws_only_rigid_bodies_and_places_joints(self) -> None:
        stage = _two_link_stage()
        links = ["/robot/base", "/robot/arm", "/robot/base/collision", "/robot/arm/collision"]
        data = read_robot_synoptic(stage, links, ["/robot/base/elbow"])

        self.assertEqual({body.path for body in data.silhouettes}, {"/robot/base", "/robot/arm"})
        self.assertEqual(
            {path: mass.mass for path, mass in data.masses.items()}, {"/robot/base": 4.0, "/robot/arm": 1.0}
        )
        np.testing.assert_allclose(data.world_com, (0.0, 0.0, 0.7))
        joint = data.joints[0]
        self.assertEqual((joint.kind, joint.parent_path, joint.child_path), ("revolute", "/robot/base", "/robot/arm"))
        np.testing.assert_allclose(joint.origin(), (0.0, 0.0, 1.0))
        self.assertEqual(owning_body_path(stage, "/robot/arm/collision"), "/robot/arm")

    async def test_layout_keeps_joints_on_their_pivots_inside_the_view(self) -> None:
        data = read_robot_synoptic(_two_link_stage(), ["/robot/base", "/robot/arm"], ["/robot/base/elbow"])
        layout = build_synoptic_layout(data.joints, data.up_axis, data.silhouettes, data.axes)

        self.assertEqual(layout.projection, "mesh-three-quarter")
        self.assertEqual(len(layout.bodies), 2)
        for body in layout.bodies:
            for x, y in body.points:
                self.assertLessEqual(abs(x), 0.85)
                self.assertLessEqual(abs(y), 0.85)
        node = layout.nodes[0]
        # The pivot sits between the two cubes, at the center of the view.
        self.assertAlmostEqual(node.x, 0.0, places=6)
        self.assertAlmostEqual(node.y, 0.0, places=6)
        np.testing.assert_allclose(normalized_point((0.0, 0.0, 1.0), data), (node.x, node.y), atol=1e-9)

    async def test_layout_falls_back_to_joint_origins_without_geometry(self) -> None:
        data = read_robot_synoptic(_two_link_stage(), [], ["/robot/base/elbow"])
        layout = build_synoptic_layout(data.joints, data.up_axis, data.silhouettes, data.axes)
        self.assertEqual(layout.bodies, ())
        self.assertEqual(len(layout.nodes), 1)
        self.assertEqual(build_synoptic_layout(()).projection, "empty")

    async def test_match_viewport_reprojects_cached_geometry(self) -> None:
        meshes = {"/robot/base": LinkGeometry(np.array([[0, 0, 0], [2, 0, 0], [2, 1, 0], [0, 1, 0], [0, 0, 3.0]]))}
        _axes, bodies = build_link_silhouettes(meshes, 2)
        top_down = axes_from_view_matrix(np.eye(4))
        self.assertEqual(top_down, ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0)))
        hull = reproject_silhouettes(bodies, top_down)[0].points
        self.assertEqual(sorted(hull), [(0.0, 0.0), (0.0, 1.0), (2.0, 0.0), (2.0, 1.0)])
        with self.assertRaises(ValueError):
            axes_from_view_matrix(np.zeros((4, 4)))

    async def test_mass_scale_runs_from_light_to_heavy_and_grays_missing_mass(self) -> None:
        self.assertEqual(mass_range([None, 2.0, -1.0, float("nan"), 0.5]), (0.5, 2.0))
        self.assertEqual(mass_range([None]), (0.0, 0.0))
        light, heavy = mass_heat_color(0.5, 0.5, 2.0), mass_heat_color(2.0, 0.5, 2.0)
        self.assertGreater(light[2], light[0])
        self.assertGreater(heavy[0], heavy[2])
        self.assertEqual(mass_heat_color(None, 0.5, 2.0), mass_heat_color(0.0, 0.5, 2.0))
