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

"""MPM creation commands and solver selection in Kit."""

import omni.kit.commands
import omni.kit.test
import omni.kit.undo
import omni.timeline
import omni.usd
from pxr import Sdf, UsdGeom, UsdPhysics

from ..newton_menu import NewtonMenu
from ..newton_schemas import NewtonUiDefinitions


class TestMPMAuthoring(omni.kit.test.AsyncTestCase):
    """Validate complete authoring transactions rather than only menu registration."""

    async def setUp(self) -> None:
        """Stop playback, create a stage, set its units, and clear the undo history."""
        super().setUp()
        omni.timeline.get_timeline_interface().stop()
        await omni.usd.get_context().new_stage_async()
        self.stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageMetersPerUnit(self.stage, 1.0)
        omni.kit.undo.clear_history()

    async def tearDown(self) -> None:
        """Release simulation state and close the test stage."""
        omni.kit.undo.clear_history()
        await omni.usd.get_context().close_stage_async()
        super().tearDown()

    async def test_create_undo_redo_and_shared_scene(self) -> None:
        """Verify create undo redo and shared scene."""
        before = self.stage.GetRootLayer().ExportToString()
        success, domain = omni.kit.commands.execute("CreateNewtonMPMDomainCommand", path="/MPM", material="snow")
        self.assertTrue(success)
        self.assertTrue(domain)
        self.assertTrue(self.stage.GetPrimAtPath("/MPM/PhysicsScene").HasAPI("NewtonMPMSceneAPI"))
        authored = self.stage.GetRootLayer().ExportToString()
        omni.kit.undo.undo()
        self.assertEqual(before, self.stage.GetRootLayer().ExportToString())
        omni.kit.undo.redo()
        self.assertEqual(authored, self.stage.GetRootLayer().ExportToString())
        success, _ = omni.kit.commands.execute(
            "CreateNewtonMPMDomainCommand", path="/Second", shape="sphere", material="jelly", ground=False
        )
        self.assertTrue(success)
        self.assertEqual(
            self.stage.GetPrimAtPath("/Second/Particles").GetRelationship("omniphysics:simulationOwner").GetTargets(),
            [self.stage.GetPrimAtPath("/MPM/PhysicsScene").GetPath()],
        )
        omni.kit.undo.undo()
        self.assertEqual(authored, self.stage.GetRootLayer().ExportToString())

    async def test_redo_after_placeholder_session_spec(self) -> None:
        """Redo a create even when another subsystem leaves an empty session-layer spec."""
        success, _ = omni.kit.commands.execute("CreateNewtonMPMDomainCommand", path="/MPM")
        self.assertTrue(success)
        omni.kit.undo.undo()
        self.assertFalse(self.stage.GetPrimAtPath("/MPM").IsValid())

        # A stage resync deletes a variant opinion but can leave the empty prim spec behind.
        Sdf.CreatePrimInLayer(self.stage.GetSessionLayer(), Sdf.Path("/MPM"))
        self.assertTrue(self.stage.GetPrimAtPath("/MPM").IsValid())
        self.assertFalse(self.stage.GetPrimAtPath("/MPM").IsDefined())

        self.assertTrue(omni.kit.undo.redo(), "redo failed after a placeholder session spec appeared")
        self.assertTrue(self.stage.GetPrimAtPath("/MPM/Particles").IsValid())

    async def test_switch_from_kamino_and_undo_after_widget_close(self) -> None:
        """Reuse the shared solver widget for MPM, preserving Kamino settings through undo."""
        import omni.ui as ui
        from isaacsim.physics.newton import switch_newton_solver
        from omni.kit.property.physics.widgets import UiProp

        prim = UsdPhysics.Scene.Define(self.stage, "/Scene").GetPrim()
        switch_newton_solver("kamino", prim)
        prim.GetAttribute("newton:maxSolverIterations").Set(37)
        before = self.stage.GetRootLayer().ExportToString()
        prop = UiProp().from_custom("newton:solver", "Solver", "", "token", "kamino", "Solver used by Newton")
        constructor, *args = NewtonUiDefinitions.property_builders["newton:solver"]
        choices = [token for token, _ in args[-1]]
        frame = ui.Frame()
        with frame:
            model = constructor(self.stage, prop, [prim.GetPath()], {}, {}, *args)
        try:
            omni.kit.undo.clear_history()
            model.get_item_value_model(None, 0).set_value(choices.index("mpm"))
            self.assertTrue(prim.HasAPI("NewtonMPMSceneAPI"))
            self.assertFalse(prim.HasAPI("NewtonKaminoSceneAPI"))
            self.assertEqual(prim.GetAttribute("newton:solver").Get(), "mpm")
            authored = self.stage.GetRootLayer().ExportToString()
            model.clean()
            frame.destroy()
            omni.kit.undo.undo()
            self.assertEqual(before, self.stage.GetRootLayer().ExportToString())
            omni.kit.undo.redo()
            self.assertEqual(authored, self.stage.GetRootLayer().ExportToString())
        finally:
            model.clean()
            frame.destroy()

    async def test_dialog_and_solver_choice(self) -> None:
        """Verify dialog and solver choice."""
        self.assertIn(("mpm", "MPM"), NewtonUiDefinitions.property_builders["newton:solver"][2])
        menu = NewtonMenu()
        try:
            menu._show_mpm_dialog("box")
            self.assertTrue(menu._mpm_window.visible)
            menu._show_mpm_dialog("sphere")
            self.assertTrue(menu._mpm_window.visible)
        finally:
            if menu._mpm_window is not None:
                menu._mpm_window.destroy()
