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

"""Read-only controller checks for existing stage prims."""

from __future__ import annotations

from unittest.mock import patch

import isaacsim.core.experimental.utils.app as app_utils
import isaacsim.core.experimental.utils.stage as stage_utils
import omni.kit.test
import omni.usd
from isaacsim.core.experimental.prims import Articulation, RigidPrim, XformPrim
from isaacsim.replicator.teleop.interactive_runtime import shutdown_interactive_runtime
from isaacsim.replicator.teleop.ui.setup_window import TeleopSetupWindow
from pxr import Sdf, UsdGeom, UsdPhysics


class TestStageCheckPanel(omni.kit.test.AsyncTestCase):
    """Verify that scene checks stay read-only and findings remain independent of controller configuration."""

    async def setUp(self) -> None:
        """Create a stage and independent check window."""
        shutdown_interactive_runtime()
        await stage_utils.create_new_stage_async()
        self.stage = stage_utils.get_current_stage()
        self.body = UsdGeom.Cube.Define(self.stage, "/World/Body").GetPrim()
        self.window = TeleopSetupWindow("Stage prim test")
        self.panel = self.window._stage_panel
        asset = UsdGeom.Xform.Define(self.stage, "/World/Asset")
        base = UsdGeom.Xform.Define(self.stage, "/World/Asset/base")
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
        mount = UsdPhysics.FixedJoint.Define(self.stage, "/World/Asset/mount")
        mount.CreateBody0Rel().SetTargets(["/World/Body"])
        mount.CreateBody1Rel().SetTargets(["/World/Asset/base"])
        UsdPhysics.ArticulationRootAPI.Apply(mount.GetPrim())
        self.panel._asset.model.set_value(str(asset.GetPath()))

    async def tearDown(self) -> None:
        """Release window and runtime observers before closing the stage."""
        app_utils.stop()
        self.window.destroy()
        shutdown_interactive_runtime()
        stage_utils.close_stage()
        await app_utils.update_app_async()

    def _snapshot(self) -> tuple[str, str]:
        """Capture the root and session authoring layers."""
        return self.stage.GetRootLayer().ExportToString(), self.stage.GetSessionLayer().ExportToString()

    def _prepare_disabled_body(self) -> None:
        """Provide an existing control body needing an enable correction."""
        UsdPhysics.RigidBodyAPI.Apply(self.body).CreateRigidBodyEnabledAttr(False)

    def test_visual_mesh_has_no_conversion_or_assignment_action(self) -> None:
        """Existing-stage setup stops at physics preparation guidance for a visual-only asset."""
        before = self._snapshot()
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/World/Body"], False)
        self.panel._load_selection()
        self.panel._inspect()
        self.assertFalse(self.body.HasAPI(UsdPhysics.RigidBodyAPI))
        self.assertEqual(self.panel._session.report.issues[0].suggestion, "Select a prim with Rigid Body physics.")
        self.assertEqual(self._snapshot(), before)

    def test_check_is_default_and_never_initializes_wrappers_or_authors(self) -> None:
        """Checking the exact body never initializes simulation or edits USD."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        before = self._snapshot()
        self.assertFalse(hasattr(self.window, "_mode"))
        self.panel._path.model.set_value("/World/Body")
        with (
            patch.object(Articulation, "__init__", side_effect=AssertionError("No native wrapper")),
            patch.object(RigidPrim, "__init__", side_effect=AssertionError("No native wrapper")),
            patch.object(XformPrim, "__init__", side_effect=AssertionError("No native wrapper")),
        ):
            self.panel._inspect()
        self.assertTrue(self.panel._session.report.structural_ready)
        self.assertEqual(self.panel._session.report.target_path, "/World/Body")
        self.assertIn("prerequisites passed", self.panel._status.text)
        self.assertEqual(self._snapshot(), before)

    def test_success_explains_the_checked_attachment_in_the_window_and_terminal(self) -> None:
        """A passing result identifies the connection and explains why Floating needs it."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        self.panel._body.model.set_value("/World/Body")
        before = self._snapshot()
        with patch("builtins.print") as output:
            self.panel._inspect()
        details = self.panel._checked_details.text
        self.assertIn("Rigid body '/World/Body'", details)
        self.assertIn("Enabled fixed joint '/World/Asset/mount'", details)
        self.assertIn("articulation rooted at '/World/Asset/mount'", details)
        self.assertIn("attached asset follows", details)
        self.assertIn("No enabled joint anchors", details)
        terminal = output.call_args.args[0]
        for paragraph in details.split("\n\n"):
            self.assertIn(paragraph, terminal)
        self.assertEqual(self._snapshot(), before)
        self.stage.RemovePrim("/World/Asset/mount")
        self.assertEqual(self.panel._checked_details.text, "")
        self.panel._inspect()
        self.assertEqual(self.panel._checked_details.text, "")

    def test_resetting_a_path_invalidates_the_check_without_changing_the_other_path(self) -> None:
        """Native default indicators reset just their field and require a fresh check."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        self.panel._body.model.set_value("/World/Body")
        self.panel._inspect()
        before = self._snapshot()
        reset = self.panel._body_buttons["reset"]
        self.assertEqual(reset.name, "modified_value")
        reset.call_clicked_fn()
        self.assertEqual(self.panel._body.model.as_string, "")
        self.assertEqual(self.panel._asset.model.as_string, "/World/Asset")
        self.assertEqual(reset.name, "default_value")
        self.assertFalse(self.panel._check.enabled)
        self.assertIsNone(self.panel._session.report)
        self.assertEqual(self._snapshot(), before)

    def test_success_explains_shared_roots_and_clears_when_a_path_changes(self) -> None:
        """An asset sharing its handle's root must not be described as attaching the body to itself."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        UsdPhysics.ArticulationRootAPI.Apply(self.body)
        self.stage.GetPrimAtPath("/World/Asset/mount").RemoveAPI(UsdPhysics.ArticulationRootAPI)
        self.panel._body.model.set_value("/World/Body")
        self.panel._inspect()
        self.assertIn("attaches the selected asset to this body", self.panel._checked_details.text)
        self.assertIn("share articulation root '/World/Body'", self.panel._checked_details.text)
        self.panel._asset.model.set_value("/World/Other")
        self.assertEqual(self.panel._checked_details.text, "")

    def test_parent_selection_does_not_discover_or_choose_a_child_body(self) -> None:
        """The UI keeps the exact loaded path and explains which prim to choose."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        second = UsdGeom.Cube.Define(self.stage, "/World/Second").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(second)
        self.panel._path.model.set_value("/World")
        self.panel._inspect()
        self.assertIsNone(self.panel._session.report.target_path)
        self.assertEqual(self.panel._session.report.candidate_paths, [])
        self.assertIn("not a rigid body", self.panel._status.text)
        self.assertFalse(hasattr(self.panel, "_children"))

    def test_multiple_stage_selections_do_not_pick_the_first(self) -> None:
        """Loading from stage requires one intentional target and never checks implicitly."""
        UsdGeom.Cube.Define(self.stage, "/World/Second")
        selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths(["/World/Body", "/World/Second"], False)
        self.panel._load_selection()
        self.assertIn("exactly one", self.panel._status.text)
        self.assertEqual(self.panel._path.model.as_string, "")
        self.assertIsNone(self.panel._session.report)

    def test_floating_requires_both_paths_and_preserves_them_on_edits(self) -> None:
        """The fixed floating form never fills or clears the other selection automatically."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        self.panel._asset.model.set_value("")
        self.panel._body.model.set_value("/World/Body")
        self.assertFalse(self.panel._check.enabled)
        self.panel._asset.model.set_value("/World/Asset")
        self.assertTrue(self.panel._check.enabled)
        self.panel._check.call_clicked_fn()
        self.assertTrue(self.panel._session.report.structural_ready)
        self.panel._body.model.set_value("/World/Other")
        self.assertEqual(self.panel._asset.model.as_string, "/World/Asset")
        self.assertIsNone(self.panel._session.report)

    def test_explicit_checks_log_paths_without_a_full_report_ui(self) -> None:
        """Checking emits copyable diagnostics; loading and refreshing stay quiet."""
        selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths(["/World/Body"], False)
        before = self._snapshot()
        with patch("builtins.print") as output:
            self.panel._load_selection()
            self.panel._refresh_controls()
        output.assert_not_called()
        with patch("builtins.print") as output:
            self.panel._inspect()
        output.assert_called_once()
        text = output.call_args.args[0]
        self.assertIn("[Teleop Setup] Check: Floating body", text)
        self.assertIn("/World/Body", text)
        self.assertIn("Error:", text)
        self.assertIn("not a rigid body", text)
        self.assertNotIn("missing_rigid_body", text)
        self.assertNotIn("RigidBodyAPI", text)
        self.assertNotIn("joint_paths:", text)
        self.assertFalse(hasattr(self.panel, "_details_frame"))
        self.assertEqual(self._snapshot(), before)

    def test_path_edits_keep_explicit_tool_choice_and_require_rechecking(self) -> None:
        """Path edits invalidate the check without silently clearing another field."""
        self._author_arm()
        selection = omni.usd.get_context().get_selection()
        selection.set_selected_prim_paths(["/World/Arm/anchor"], False)
        self.panel.select_kind("ik")
        self.panel._load_selection()
        selection.set_selected_prim_paths(["/World/Arm/tip"], False)
        self.panel._ee_buttons["plus"].call_clicked_fn()
        self.assertEqual(self.panel._path.model.as_string, "/World/Arm/anchor")
        self.assertEqual(self.panel._ee.model.as_string, "/World/Arm/tip")
        self.panel._inspect()
        self.assertTrue(self.panel._session.report.structural_ready)
        self.panel._path.model.set_value("/World/Body")
        self.assertEqual(self.panel._ee.model.as_string, "/World/Arm/tip")
        self.assertIsNone(self.panel._session.report)

    def test_every_selection_button_reports_errors_in_the_window(self) -> None:
        """Secondary path fields reject multiple selections in the status line, like the main path."""
        UsdGeom.Cube.Define(self.stage, "/World/Second")
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/World/Body", "/World/Second"], False)
        for field, buttons in (
            (self.panel._asset, self.panel._asset_buttons),
            (self.panel._gripper, self.panel._gripper_buttons),
            (self.panel._ee, self.panel._ee_buttons),
        ):
            with self.subTest(field=field):
                before = field.model.as_string
                self.panel._status.text = ""
                buttons["plus"].call_clicked_fn()
                self.assertIn("exactly one", self.panel._status.text)
                self.assertEqual(field.model.as_string, before)

    def test_rejected_selection_keeps_the_displayed_result(self) -> None:
        """A failed selection does not mark an unchanged stage stale or clear the last result."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        self.panel._body.model.set_value("/World/Body")
        self.panel._inspect()
        details = self.panel._checked_details.text
        self.assertTrue(details)
        UsdGeom.Cube.Define(self.stage, "/World/Second")
        omni.usd.get_context().get_selection().set_selected_prim_paths(["/World/Body", "/World/Second"], False)
        self.panel._load_selection()
        self.assertFalse(self.panel._session.stale)
        self.assertEqual(self.panel._checked_details.text, details)
        self.assertNotIn("Stage changed", self.panel._status.text)

    async def test_opening_a_stage_enables_checks_without_editing_fields(self) -> None:
        """The Check button follows the stage that is open, not the last field edit."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        self.panel._body.model.set_value("/World/Body")
        stage_utils.close_stage()
        await app_utils.update_app_async()
        self.panel._body.model.set_value("/World/Body")
        self.panel._asset.model.set_value("/World/Asset")
        self.assertFalse(self.panel._check.enabled)
        await stage_utils.create_new_stage_async()
        await app_utils.update_app_async()
        self.assertTrue(self.panel._check.enabled)
        self.assertNotIn("Stage closed", self.panel._status.text)

    def test_stage_close_clears_assessment_without_reusing_old_paths(self) -> None:
        """A replacement stage must be checked explicitly."""
        self.panel._path.model.set_value("/World/Body")
        self.panel._inspect()
        self.panel.stage_closed()
        self.assertIsNone(self.panel._session.report)
        self.assertTrue(self.panel._session.stale)
        self.assertIn("Stage closed", self.panel._status.text)

    def _author_arm(self) -> None:
        for path in ("/World/Arm/base", "/World/Arm/tip"):
            prim = UsdGeom.Cube.Define(self.stage, path).GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(prim)
        anchor = UsdPhysics.FixedJoint.Define(self.stage, "/World/Arm/anchor")
        anchor.CreateBody1Rel().SetTargets(["/World/Arm/base"])
        UsdPhysics.ArticulationRootAPI.Apply(anchor.GetPrim())
        axis = UsdPhysics.RevoluteJoint.Define(self.stage, "/World/Arm/axis")
        axis.CreateBody0Rel().SetTargets(["/World/Arm/base"])
        axis.CreateBody1Rel().SetTargets(["/World/Arm/tip"])
        UsdPhysics.DriveAPI.Apply(axis.GetPrim(), "angular")

    def test_unexpected_assessment_failure_is_shown_as_status(self) -> None:
        """An unexpected exception from the assessment never escapes the button callback."""
        self.panel._path.model.set_value("/World/Body")
        with patch.object(self.panel._session, "inspect", side_effect=KeyError("broken report")):
            self.panel._inspect()
        self.assertIn("broken report", self.panel._status.text)
        self.assertIsNone(self.panel._session.report)

    def test_real_scene_edit_marks_results_stale(self) -> None:
        """A USD change marks the displayed findings stale until checked again."""
        self.panel._path.model.set_value("/World/Body")
        self.panel._inspect()
        self.assertFalse(self.panel._session.stale)
        self.assertFalse(self.panel._session.stale)
        self.body.CreateAttribute("test:changed", Sdf.ValueTypeNames.Bool).Set(True)
        self.assertTrue(self.panel._session.stale)
        self.assertTrue(self.panel._session.stale)
        self.assertIn("Stage changed", self.panel._status.text)

    def test_window_has_only_stage_checks_and_does_not_create_an_input_session(self) -> None:
        """Opening the checker needs no Teleop runtime, authoring workflow, or input resources."""
        self.window.destroy()
        before = self._snapshot()
        with patch(
            "isaacsim.replicator.teleop.interactive_runtime.InteractiveTeleopRuntime.__init__",
            side_effect=AssertionError("Read-only checks need no input session"),
        ):
            self.window = TeleopSetupWindow("Stage checks only")
        self.panel = self.window._stage_panel
        for attribute in ("_runtime", "_source", "_definitions", "_guided_panel"):
            self.assertFalse(hasattr(self.window, attribute))
        for attribute in ("_apply", "_setup_fields", "_accept", "_steps"):
            self.assertFalse(hasattr(self.panel, attribute))
        self.assertEqual(self._snapshot(), before)

    def test_disabled_body_is_reported_without_changing_physics(self) -> None:
        """Even a repairable body remains untouched by the checks-only window."""
        self._prepare_disabled_body()
        self.panel._body.model.set_value("/World/Body")
        before = self._snapshot()
        with patch("builtins.print"):
            self.panel._check.call_clicked_fn()
        self.assertFalse(self.panel._session.report.structural_ready)
        self.assertIn("set false", self.panel._status.text)
        self.assertEqual(self._snapshot(), before)

    def test_equivalent_roots_are_explained_for_base_and_articulation_checks(self) -> None:
        """Root-joint and handle annotations are evidence of one graph in the checker."""
        UsdPhysics.RigidBodyAPI.Apply(self.body)
        UsdPhysics.ArticulationRootAPI.Apply(self.body)
        for kind, path in (
            ("base", "/World/Body"),
            ("articulation", "/World/Body"),
            ("articulation", "/World/Asset/mount"),
            ("articulation", "/World/Asset/base"),
        ):
            with self.subTest(kind=kind, path=path):
                self.panel.select_kind(kind)
                self.panel._path.model.set_value(path)
                with patch("builtins.print") as output:
                    self.panel._check.call_clicked_fn()
                self.assertTrue(self.panel._session.report.structural_ready, self.panel._status.text)
                self.assertIn("same connected bodies and base", self.panel._checked_details.text)
                self.assertIn("same connected bodies and base", output.call_args.args[0])

    def test_arm_gripper_check_names_the_connection_without_configuring_or_authoring(self) -> None:
        """The independent attachment check accepts the arm anchor and reports the actual mounting link."""
        self._author_arm()
        mount = UsdPhysics.Joint(self.stage.GetPrimAtPath("/World/Asset/mount"))
        mount.CreateBody0Rel().SetTargets(["/World/Arm/tip"])
        self.panel.select_kind("attachment")
        self.assertTrue(self.panel._arm_row.visible)
        self.assertTrue(self.panel._gripper_row.visible)
        self.assertFalse(self.panel._prim_row.visible)
        self.panel._arm.model.set_value("/World/Arm/anchor")
        self.assertFalse(self.panel._check.enabled)
        self.panel._gripper.model.set_value("/World/Asset")
        self.assertTrue(self.panel._check.enabled)
        before = self._snapshot()
        with patch("builtins.print") as output:
            self.panel._check.call_clicked_fn()
        self.assertTrue(self.panel._session.report.structural_ready, self.panel._status.text)
        details = self.panel._checked_details.text
        self.assertIn("arm link '/World/Arm/tip'", details)
        self.assertIn("gripper body '/World/Asset/base'", details)
        self.assertIn("fixed joint '/World/Asset/mount'", details)
        self.assertIn("arm's base may be world-anchored", details)
        self.assertIn("Arm: /World/Arm/anchor", output.call_args.args[0])
        self.assertIn("Gripper asset: /World/Asset", output.call_args.args[0])
        self.assertEqual(self._snapshot(), before)
        mount.CreateJointEnabledAttr(False)
        self.assertTrue(self.panel._session.stale)
        self.assertEqual(self.panel._checked_details.text, "")
