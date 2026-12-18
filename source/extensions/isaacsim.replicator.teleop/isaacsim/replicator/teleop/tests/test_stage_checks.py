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

"""Regression checks for read-only stage inspection and stale findings."""

from __future__ import annotations

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
from isaacsim.replicator.teleop.stage_checks import StageCheckSession
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


class TestStageChecks(omni.kit.test.AsyncTestCase):
    """Keep checks read-only and invalidate findings after scene changes."""

    async def setUp(self) -> None:
        """Create one bare cube on an isolated stopped stage."""
        await stage_utils.create_new_stage_async()
        self.stage = stage_utils.get_current_stage()
        self.body = UsdGeom.Cube.Define(self.stage, "/World/Body").GetPrim()
        self.session = StageCheckSession()

    async def tearDown(self) -> None:
        """Release notices before closing the procedural stage."""
        self.session.close()
        app_utils.stop()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    def _snapshot(self) -> tuple[str, str, str]:
        """Capture authoring layers and current edit target."""
        return (
            self.stage.GetRootLayer().ExportToString(),
            self.stage.GetSessionLayer().ExportToString(),
            self.stage.GetEditTarget().GetLayer().identifier,
        )

    def test_inspection_never_adds_physics(self) -> None:
        """Raw geometry is inspected but never offered automatic physics conversion."""
        before = self._snapshot()
        report = self.session.inspect("/World/Body", "floating")
        self.assertFalse(report.structural_ready)
        self.assertEqual(self._snapshot(), before)
        self.assertFalse(self.body.HasAPI(UsdPhysics.RigidBodyAPI))
        self.assertIn("not a rigid body", report.issues[0].message)
        self.assertEqual(report.issues[0].suggestion, "Select a prim with Rigid Body physics.")
        self.assertTrue(app_utils.is_stopped())

    def _prepare_disabled_body(self) -> None:
        """Provide an existing physical body whose enable flag needs explicit correction."""
        UsdPhysics.RigidBodyAPI.Apply(self.body).CreateRigidBodyEnabledAttr(False)

    def test_nested_search_retains_offset_and_never_adds_parent_body(self) -> None:
        """A placement transform cannot become an enclosing body around existing physics."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        report = self.session.inspect("/World", "floating")
        self.assertFalse(report.structural_ready)
        before = self._snapshot()
        report = self.session.inspect("/World", "floating", search_children=True)
        self.assertTrue(report.structural_ready)
        self.assertEqual(report.selected_path, "/World")
        self.assertEqual(report.target_path, "/World/Body")
        self.assertEqual(self._snapshot(), before)

    def test_multiple_children_require_an_explicit_choice(self) -> None:
        """Traversal order never selects a controller target."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        other = UsdGeom.Cube.Define(self.stage, "/World/Other").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(other)
        report = self.session.inspect("/World", "floating", search_children=True)
        self.assertIsNone(report.target_path)
        self.assertEqual(report.candidate_paths, ["/World/Body", "/World/Other"])

    def test_box_cannot_become_an_ik_robot(self) -> None:
        """Neither missing nor empty root metadata can trigger robot construction."""
        before = self._snapshot()
        report = self.session.inspect("/World/Body", "ik", ee_link="Body")
        self.assertFalse(report.structural_ready)
        self.assertEqual(self._snapshot(), before)
        UsdPhysics.ArticulationRootAPI.Apply(self.body)
        report = self.session.inspect("/World/Body", "ik", ee_link="Body")
        self.assertFalse(report.structural_ready)

    def test_articulation_structure_requires_real_links_and_reports_joint_paths(self) -> None:
        """A root tag alone cannot pass the general articulation check."""
        UsdPhysics.ArticulationRootAPI.Apply(self.body)
        report = self.session.inspect("/World/Body", "articulation")
        self.assertFalse(report.structural_ready)
        self.assertIn("missing_links", [issue.code for issue in report.issues])
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        tip = UsdGeom.Cube.Define(self.stage, "/World/Tip").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(tip)
        joint = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/Axis")
        joint.CreateBody0Rel().SetTargets(["/World/Body"])
        joint.CreateBody1Rel().SetTargets(["/World/Tip"])
        report = self.session.inspect("/World/Body", "articulation")
        self.assertTrue(report.structural_ready, report.issues)
        self.assertEqual(report.joint_paths, ["/World/Axis"])

    def test_stage_edit_invalidates_displayed_findings(self) -> None:
        """Changing inspected physics marks findings stale without authoring repairs."""
        self._prepare_disabled_body()
        report = self.session.inspect("/World/Body", "floating")
        self.assertFalse(report.structural_ready)
        UsdPhysics.RigidBodyAPI(self.body).CreateRigidBodyEnabledAttr(True)
        self.assertTrue(self.session.stale)
        self.assertIs(self.session.report, report)
        self.assertFalse(report.structural_ready)

    def test_stale_check_notifies_once_until_inspected_again(self) -> None:
        """Later edits, such as physics write-back during Play, do not repeat the stale notification."""
        notifications = []
        session = StageCheckSession(lambda: notifications.append(True))
        try:
            session.inspect("/World/Body", "floating")
            for value in (1.0, 2.0, 3.0):
                self.body.CreateAttribute("test:changed", Sdf.ValueTypeNames.Float).Set(value)
            self.assertTrue(session.stale)
            self.assertEqual(len(notifications), 1)
            session.inspect("/World/Body", "floating")
            self.body.CreateAttribute("test:changed", Sdf.ValueTypeNames.Float).Set(4.0)
            self.assertEqual(len(notifications), 2)
        finally:
            session.close()

    def test_unrelated_edits_retain_findings_but_new_connections_invalidate(self) -> None:
        """Only edits to the inspected physical assembly invalidate its findings."""
        self._prepare_disabled_body()
        self.session.inspect("/World/Body", "floating")
        UsdGeom.Xform.Define(self.stage, "/World/Unrelated")
        self.assertFalse(self.session.stale)
        joint = UsdPhysics.FixedJoint.Define(self.stage, "/World/NewMount")
        joint.CreateBody0Rel().SetTargets(["/World/Body"])
        self.assertTrue(self.session.stale)

    def test_nested_body_and_empty_transform_do_not_offer_automatic_physics(self) -> None:
        """Only a physical selection with geometry can acquire a new rigid body."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        UsdGeom.Cube.Define(self.stage, "/World/Body/Visual")
        self.session.inspect("/World/Body/Visual", "floating")
        UsdGeom.Xform.Define(self.stage, "/Empty")
        self.session.inspect("/Empty", "floating")

    def test_mesh_reference_wrapper_requires_prepared_physics(self) -> None:
        """Raw references are refused; an already prepared rigid body remains a supported target."""
        asset = Usd.Stage.CreateInMemory()
        asset.SetDefaultPrim(UsdGeom.Xform.Define(asset, "/Model").GetPrim())
        UsdGeom.Cube.Define(asset, "/Model/Mesh")
        wrapper = UsdGeom.Xform.Define(self.stage, "/World/Handle").GetPrim()
        visual = self.stage.DefinePrim("/World/Handle/Visual")
        visual.GetReferences().AddReference(asset.GetRootLayer().identifier)
        before = self._snapshot()
        source = asset.GetRootLayer().ExportToString()
        report = self.session.inspect("/World/Handle", "floating")
        self.assertEqual(self._snapshot(), before)
        self.assertFalse(report.structural_ready)
        self.assertFalse(wrapper.HasAPI(UsdPhysics.RigidBodyAPI))
        UsdPhysics.RigidBodyAPI.Apply(wrapper)
        before = self._snapshot()
        report = self.session.inspect("/World/Handle", "floating")
        self.assertTrue(report.structural_ready)
        self.assertEqual(self._snapshot(), before)
        self.assertEqual(report.target_path, "/World/Handle")
        self.assertTrue(wrapper.HasAPI(UsdPhysics.RigidBodyAPI))
        bodies = [str(prim.GetPath()) for prim in Usd.PrimRange(wrapper) if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
        self.assertEqual(bodies, ["/World/Handle"])
        self.assertEqual(asset.GetRootLayer().ExportToString(), source)

    def test_articulated_reference_parent_requires_a_separate_handle(self) -> None:
        """A referenced gripper cannot acquire an enclosing body through its placement parent."""
        asset = Usd.Stage.CreateInMemory()
        root = UsdGeom.Xform.Define(asset, "/Gripper").GetPrim()
        asset.SetDefaultPrim(root)
        UsdPhysics.ArticulationRootAPI.Apply(root)
        for name in ("base", "finger"):
            UsdPhysics.RigidBodyAPI.Apply(UsdGeom.Cube.Define(asset, f"/Gripper/{name}").GetPrim())
        joint = UsdPhysics.PrismaticJoint.Define(asset, "/Gripper/slide")
        joint.CreateBody0Rel().SetTargets(["/Gripper/base"])
        joint.CreateBody1Rel().SetTargets(["/Gripper/finger"])
        parent = UsdGeom.Xform.Define(self.stage, "/World/Placement").GetPrim()
        reference = self.stage.DefinePrim("/World/Placement/Gripper")
        reference.GetReferences().AddReference(asset.GetRootLayer().identifier)
        before = self._snapshot()
        source = asset.GetRootLayer().ExportToString()
        report = self.session.inspect("/World/Placement", "floating")
        self.assertIsNone(report.target_path)
        self.assertEqual(report.candidate_paths, [])
        self.assertFalse(parent.HasAPI(UsdPhysics.RigidBodyAPI))
        guidance = " ".join(issue.suggestion for issue in report.issues)
        self.assertEqual(guidance, "Select a prim with Rigid Body physics.")
        self.assertEqual(self._snapshot(), before)
        self.assertEqual(asset.GetRootLayer().ExportToString(), source)

    def test_invalid_path_produces_diagnostics(self) -> None:
        """Invalid selections produce diagnostics rather than authoring candidates."""
        for path in ("", "relative", "/World/Body.attr", "not a path"):
            with self.subTest(path=path):
                report = self.session.inspect(path, "floating")
                self.assertFalse(report.structural_ready)

    def test_scope_with_joints_does_not_become_one_rigid_body(self) -> None:
        """Authored joints mean the scope is a mechanism whose links need explicit bodies."""
        UsdGeom.Xform.Define(self.stage, "/Mechanism")
        UsdGeom.Cube.Define(self.stage, "/Mechanism/Link")
        UsdPhysics.RevoluteJoint.Define(self.stage, "/Mechanism/Joint")
        report = self.session.inspect("/Mechanism", "floating")
        self.assertFalse(report.structural_ready)
