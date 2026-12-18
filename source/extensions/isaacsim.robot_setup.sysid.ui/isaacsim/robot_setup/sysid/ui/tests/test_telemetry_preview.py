# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Viewport preview of recorded motion."""

from __future__ import annotations

import numpy as np
import omni.kit.test
from isaacsim.robot_setup.sysid.contracts.trajectory import TrajectoryDataset, TrajectoryDatasetMetadata
from isaacsim.robot_setup.sysid.ui.telemetry_preview import (
    PREVIEW_ROOT_PATH,
    clear_gt_preview,
    preview_gt_link_positions,
)
from pxr import Gf, Usd, UsdGeom, UsdPhysics


def _one_joint_stage() -> Usd.Stage:
    """A base and an arm that swings about X through the origin; the arm's visual sits at Y = 1."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/World/Robot")
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath("/World/Robot"))
    for name in ("base", "arm"):
        UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(stage, f"/World/Robot/{name}").GetPrim())
        UsdGeom.Cube.Define(stage, f"/World/Robot/{name}/visual").CreateSizeAttr(0.1)
    UsdGeom.Xformable(stage.GetPrimAtPath("/World/Robot/arm/visual")).AddTranslateOp().Set(Gf.Vec3d(0.0, 1.0, 0.0))
    joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/Robot/base/hinge")
    joint.CreateAxisAttr("X")
    joint.CreateBody0Rel().SetTargets(["/World/Robot/base"])
    joint.CreateBody1Rel().SetTargets(["/World/Robot/arm"])
    return stage


def _two_joint_stage() -> Usd.Stage:
    """A base, a lower arm, and an upper arm; the elbow joint comes before the shoulder in the stage."""
    stage = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(stage, "/World/Robot")
    UsdPhysics.ArticulationRootAPI.Apply(stage.GetPrimAtPath("/World/Robot"))
    for name, offset in (("base", 0.0), ("lower", 1.0), ("upper", 2.0)):
        UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Xform.Define(stage, f"/World/Robot/{name}").GetPrim())
        UsdGeom.Cube.Define(stage, f"/World/Robot/{name}/visual").CreateSizeAttr(0.1)
        UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/Robot/{name}/visual")).AddTranslateOp().Set(
            Gf.Vec3d(0.0, offset, 0.0)
        )
    for name, parent, child in (("a_elbow", "lower", "upper"), ("b_shoulder", "base", "lower")):
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"/World/Robot/joints/{name}")
        joint.CreateAxisAttr("X")
        joint.CreateBody0Rel().SetTargets([f"/World/Robot/{parent}"])
        joint.CreateBody1Rel().SetTargets([f"/World/Robot/{child}"])
    return stage


class TelemetryPreviewTests(omni.kit.test.AsyncTestCase):
    async def test_joint_positions_follow_the_recording_joint_order(self) -> None:
        """Each joint takes its own column of the recording, whatever order the stage lists the joints in."""
        stage = _two_joint_stage()
        trajectory = TrajectoryDataset(
            times=np.array([0.0, 1.0]),
            # Columns are shoulder, elbow: only the shoulder turns.
            positions=np.array([[0.0, 0.0], [np.pi / 2.0, 0.0]]),
            velocities=np.zeros((2, 2)),
            commands=np.zeros((2, 2)),
            metadata=TrajectoryDatasetMetadata(
                source_type="csv",
                source_path="",
                num_samples=2,
                num_joints=2,
                duration_seconds=1.0,
                extra={"joint_names": ["b_shoulder", "a_elbow"]},
            ),
        )
        result = preview_gt_link_positions(stage, trajectory, 1.0, robot_path="/World/Robot")
        self.assertTrue(result.previewed, result.message)
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        centers = {
            name: tuple(cache.ComputeWorldBound(prim).ComputeCentroid())
            for prim in Usd.PrimRange(stage.GetPrimAtPath(PREVIEW_ROOT_PATH), Usd.TraverseInstanceProxies())
            if prim.IsA(UsdGeom.Gprim)
            for name in ("lower", "upper")
            if name in str(prim.GetPath())
        }
        # The shoulder's quarter turn about X carries both arms from +Y to +Z.
        np.testing.assert_allclose(centers["lower"], (0.0, 0.0, 1.0), atol=1e-6)
        np.testing.assert_allclose(centers["upper"], (0.0, 0.0, 2.0), atol=1e-6)
        clear_gt_preview(stage)

    async def test_preview_is_transient_and_restores_source_visibility(self) -> None:
        """Preview meshes and markers without editing the robot's persistent layer."""
        stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(stage, "/World/Robot")
        body = UsdGeom.Xform.Define(stage, "/World/Robot/end_effector")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdGeom.Cube.Define(stage, "/World/Robot/end_effector/visual")
        original = stage.GetRootLayer().ExportToString()
        trajectory = TrajectoryDataset(
            times=np.array([0.0, 1.0]),
            positions=np.zeros((2, 1)),
            velocities=np.zeros((2, 1)),
            commands=np.zeros((2, 1)),
            end_effector_poses=np.array([[0, 0, 0, 1, 0, 0, 0], [1, 2, 3, 1, 0, 0, 0]], dtype=float),
        )
        for robot_path, expected_meshes in (("/World/Robot", 1), ("", 0)):
            with self.subTest(meshes=expected_meshes):
                result = preview_gt_link_positions(stage, trajectory, 0.9, robot_path=robot_path, hide_source_prim=True)
                self.assertTrue(result.previewed)
                self.assertEqual(result.sample_index, 1)
                self.assertEqual(result.mesh_count, expected_meshes)
                self.assertEqual(result.marker_count, 1 - expected_meshes)
                self.assertIsNotNone(stage.GetSessionLayer().GetPrimAtPath(PREVIEW_ROOT_PATH))
                self.assertEqual(stage.GetRootLayer().ExportToString(), original)
                self.assertEqual(stage.GetEditTarget().GetLayer(), stage.GetRootLayer())
                if robot_path:
                    self.assertEqual(robot.GetVisibilityAttr().Get(), UsdGeom.Tokens.invisible)
                clear_gt_preview(stage)
                clear_gt_preview(stage)
                self.assertFalse(stage.GetPrimAtPath(PREVIEW_ROOT_PATH).IsValid())
                self.assertEqual(robot.GetVisibilityAttr().Get(), UsdGeom.Tokens.inherited)
                self.assertEqual(stage.GetRootLayer().ExportToString(), original)

    async def test_preview_leaves_a_prim_with_a_session_variant_selection_untouched(self) -> None:
        """A robot whose variant is selected only on the session layer is hidden through its children.

        Kit's physics variant switcher keeps its selection on the session layer and drops it when the
        prim resyncs, which a first visibility opinion on that prim causes.
        """
        stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(stage, "/World/Robot")
        geometry = UsdGeom.Scope.Define(stage, "/World/Robot/Geometry")
        body = UsdGeom.Xform.Define(stage, "/World/Robot/Geometry/end_effector")
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        UsdGeom.Cube.Define(stage, "/World/Robot/Geometry/end_effector/visual")
        stage.DefinePrim("/World/Robot/Physics", "Scope")
        robot.GetPrim().GetVariantSets().AddVariantSet("Physics").AddVariant("physx")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            robot.GetPrim().GetVariantSet("Physics").SetVariantSelection("physx")
        session_robot = stage.GetSessionLayer().GetPrimAtPath("/World/Robot")
        trajectory = TrajectoryDataset(
            times=np.array([0.0, 1.0]),
            positions=np.zeros((2, 1)),
            velocities=np.zeros((2, 1)),
            commands=np.zeros((2, 1)),
            end_effector_poses=np.array([[0, 0, 0, 1, 0, 0, 0], [1, 2, 3, 1, 0, 0, 0]], dtype=float),
        )

        result = preview_gt_link_positions(stage, trajectory, 0.9, robot_path="/World/Robot", hide_source_prim=True)

        self.assertTrue(result.previewed)
        self.assertEqual(result.mesh_count, 1)
        # The robot prim gets no property on the session layer, so it does not resync.
        self.assertEqual(list(session_robot.properties), [])
        self.assertEqual(dict(session_robot.variantSelections), {"Physics": "physx"})
        self.assertFalse(robot.GetVisibilityAttr().HasAuthoredValueOpinion())
        self.assertEqual(geometry.GetVisibilityAttr().Get(), UsdGeom.Tokens.invisible)
        self.assertEqual(UsdGeom.Imageable(body.GetPrim()).ComputeVisibility(), UsdGeom.Tokens.invisible)
        # The preview references the visual below the hidden scope, so it stays visible.
        preview_visual = next(
            prim for prim in Usd.PrimRange(stage.GetPrimAtPath(PREVIEW_ROOT_PATH)) if prim.IsA(UsdGeom.Cube)
        )
        self.assertEqual(UsdGeom.Imageable(preview_visual).ComputeVisibility(), UsdGeom.Tokens.inherited)

        clear_gt_preview(stage)

        self.assertFalse(geometry.GetVisibilityAttr().HasAuthoredValueOpinion())
        self.assertEqual(dict(session_robot.variantSelections), {"Physics": "physx"})

    async def test_joint_positions_pose_the_links_when_no_link_poses_are_recorded(self) -> None:
        """A recording with joint positions only is shown by posing the robot's own links."""
        stage = _one_joint_stage()
        original = stage.GetRootLayer().ExportToString()
        trajectory = TrajectoryDataset(
            times=np.array([0.0, 1.0]),
            positions=np.array([[0.0], [np.pi / 2.0]]),
            velocities=np.zeros((2, 1)),
            commands=np.zeros((2, 1)),
        )
        heights = []
        for sample_time in (0.0, 1.0):
            result = preview_gt_link_positions(stage, trajectory, sample_time, robot_path="/World/Robot")
            self.assertTrue(result.previewed, result.message)
            self.assertEqual(result.mesh_count, 2)
            cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
            arm = next(
                prim
                for prim in Usd.PrimRange(stage.GetPrimAtPath(PREVIEW_ROOT_PATH), Usd.TraverseInstanceProxies())
                if prim.IsA(UsdGeom.Gprim) and "arm" in str(prim.GetPath())
            )
            heights.append(cache.ComputeWorldBound(arm).ComputeCentroid())
        # A quarter turn about X carries the arm's visual from +Y to +Z.
        np.testing.assert_allclose(tuple(heights[0]), (0.0, 1.0, 0.0), atol=1e-6)
        np.testing.assert_allclose(tuple(heights[1]), (0.0, 0.0, 1.0), atol=1e-6)
        clear_gt_preview(stage)
        self.assertEqual(stage.GetRootLayer().ExportToString(), original)
