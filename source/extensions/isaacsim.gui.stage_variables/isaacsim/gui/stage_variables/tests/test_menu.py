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

"""Validate live viewport synchronization and command callbacks."""

from __future__ import annotations

import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import omni.kit.app
import omni.kit.test
import omni.kit.undo
import omni.usd
from omni.kit.viewport.menubar.core.viewport_menu_model import get_item
from pxr import Sdf, Usd

from ..discovery import find_variables
from ..registry import register_variable, unregister_variable
from .common import use_variables


class TestStageVariableMenu(omni.kit.test.AsyncTestCase):
    """Exercise independent viewport contexts and external USD edits."""

    async def setUp(self) -> None:
        """Create a dedicated USD context and viewport."""
        from omni.kit.viewport.window import ViewportWindow

        self.directory = tempfile.TemporaryDirectory()
        self.folder = Path(self.directory.name)
        self.context_name = "stage_variables_test"
        self.context = omni.usd.create_context(self.context_name)
        await self.context.new_stage_async()
        self.window = ViewportWindow("Stage Variables Test", self.context_name, width=800, height=600)
        self.menu = get_item("Stage Variables")
        await self._frames()
        self.view = self.menu._views[self.window.viewport_api.id]

    async def tearDown(self) -> None:
        """Remove test registrations, stage, and viewport."""
        unregister_variable("TEST_SENSORS")
        omni.kit.undo.clear_stack()
        await self.context.close_stage_async()
        await self._frames()
        self.window.destroy()
        self.window = None
        self.view = None
        await self._frames()
        self.context = None
        omni.usd.destroy_context(self.context_name)
        await self._frames()
        self.directory.cleanup()

    async def _frames(self) -> None:
        for _ in range(8):
            await omni.kit.app.get_app().next_update_async()

    async def test_rootless_stage_refresh_hides_controls_until_stage_recovers(self) -> None:
        """Treat a transient missing root layer like a closed stage in both refresh paths."""
        stage = self.context.get_stage()
        use_variables(stage, "ROS")
        stage.GetRootLayer().expressionVariables = {"ROS": True}
        for transient_stage in (None, SimpleNamespace(GetRootLayer=lambda: None)):
            for method in ("_refresh", "_on_update"):
                with self.subTest(stage_is_none=transient_stage is None, method=method):
                    context = SimpleNamespace(get_stage=Mock(return_value=transient_stage))
                    viewport = SimpleNamespace(stage=transient_stage, usd_context=context)
                    view = SimpleNamespace(
                        viewport=viewport,
                        stage=stage,
                        states=(object(),),
                        expression_cache={object(): {"OLD"}},
                        revision=-1,
                        editable=True,
                        block_reason="Old block reason",
                        menu=Mock(visible=True),
                    )
                    with patch.object(self.menu, "_views", {1: view}), patch.object(self.menu, "_dirty", True):
                        if method == "_refresh":
                            self.menu._refresh(view)
                        else:
                            self.menu._on_update(None)
                        self.assertIsNone(view.stage)
                        self.assertEqual(view.states, ())
                        self.assertEqual(view.expression_cache, {})
                        self.assertFalse(view.editable)
                        self.assertEqual(view.block_reason, "")
                        self.assertFalse(view.menu.visible)
                        view.menu.invalidate.assert_called_once_with()

                        viewport.stage = stage
                        context.get_stage.return_value = stage
                        self.menu._on_update(None)
                        self.assertIs(view.stage, stage)
                        self.assertTrue(view.editable)
                        self.assertTrue(view.menu.visible)
                        self.assertEqual([state.variable.name for state in view.states], ["ROS"])

    async def test_numeric_edits_preserve_discovery_until_an_expression_changes(self) -> None:
        """Ignore numeric defaults and samples while discovering asset edits in the same change block."""
        stage = self.context.get_stage()
        prim = stage.DefinePrim("/Body")
        speed = prim.CreateAttribute("speed", Sdf.ValueTypeNames.Double)
        asset = prim.CreateAttribute("file", Sdf.ValueTypeNames.Asset)
        speed.Set(0.0)
        asset.Set(Sdf.AssetPath("plain.usd"))
        await self._frames()
        root = stage.GetRootLayer()
        with patch("isaacsim.gui.stage_variables.model.find_variables", wraps=find_variables) as discover:
            for value in (1.0, 2.0):
                speed.Set(value)
                speed.Set(value, Usd.TimeCode(value))
                await self._frames()
            self.assertNotIn((root,), [call.args for call in discover.call_args_list])
            speed_spec = root.GetAttributeAtPath(speed.GetPath())
            asset_spec = root.GetAttributeAtPath(asset.GetPath())
            with Sdf.ChangeBlock():
                speed_spec.default = 3.0
                asset_spec.default = Sdf.AssetPath('`if(defined("ROS"), "feature.usd")`')
            await self._frames()
            self.assertIn((root,), [call.args for call in discover.call_args_list])
            self.assertEqual([state.variable.name for state in self.view.states], ["ROS"])
            discover.reset_mock()
            owner = asset_spec.owner
            with Sdf.ChangeBlock():
                owner.RemoveProperty(asset_spec)
                Sdf.AttributeSpec(owner, "file", Sdf.ValueTypeNames.Double).default = 1.0
            await self._frames()
            self.assertIn((root,), [call.args for call in discover.call_args_list])
            self.assertFalse(self.view.states)

    async def test_discover_changes_in_asset_arrays_and_asset_samples(self) -> None:
        """Refresh cached names when an asset expression appears or disappears in either value form."""
        prim = self.context.get_stage().DefinePrim("/Assets")
        files = prim.CreateAttribute("files", Sdf.ValueTypeNames.AssetArray)
        sampled = prim.CreateAttribute("sampled", Sdf.ValueTypeNames.Asset)
        expression = Sdf.AssetPath('`if(defined("ROS"), "feature.usd")`')
        await self._frames()
        for attr, value, time in (
            (files, Sdf.AssetPathArray([expression]), Usd.TimeCode.Default()),
            (sampled, expression, Usd.TimeCode(1)),
        ):
            with self.subTest(attribute=attr.GetName()):
                attr.Set(value, time)
                await self._frames()
                self.assertEqual([state.variable.name for state in self.view.states], ["ROS"])
                attr.ClearAtTime(time)
                await self._frames()
                self.assertFalse(self.view.states)

    async def test_external_edits_registration_and_stage_replacement(self) -> None:
        """Refresh visible controls without authoring on registration."""
        root = self.context.get_stage().GetRootLayer()
        self.assertFalse(self.view.menu.visible)
        use_variables(self.context.get_stage(), "ROS", "TEST_SENSORS", "PRIVATE")
        root.expressionVariables = {"ROS": False, "TEST_SENSORS": True, "PRIVATE": True}
        await self._frames()
        self.assertEqual([state.variable.name for state in self.view.states], ["ROS"])
        before = root.ExportToString()
        register_variable("TEST_SENSORS", label="Sensors")
        await self._frames()
        self.assertEqual([state.variable.name for state in self.view.states], ["ROS", "TEST_SENSORS"])
        self.assertEqual(root.ExportToString(), before)
        root.expressionVariables = {"ROS": True, "TEST_SENSORS": False}
        await self._frames()
        self.assertEqual([state.value for state in self.view.states], [True, False])
        unregister_variable("TEST_SENSORS")
        await self._frames()
        self.assertEqual(len(self.view.states), 1)
        await self.context.new_stage_async()
        await self._frames()
        self.assertFalse(self.view.menu.visible)

    async def test_stale_popup_cannot_modify_replacement_stage(self) -> None:
        """Ignore callbacks whose stage has already been replaced."""
        old_stage = self.context.get_stage()
        old_root = old_stage.GetRootLayer()
        old_root.expressionVariables = {"ROS": False}
        use_variables(old_stage, "ROS")
        await self._frames()
        await self.context.new_stage_async()
        new_stage = self.context.get_stage()
        use_variables(new_stage, "ROS")
        new_stage.GetRootLayer().expressionVariables = {"ROS": False}
        self.menu._toggle(self.view, "ROS", old_stage)
        self.assertFalse(new_stage.GetRootLayer().expressionVariables["ROS"])

    async def test_payload_load_unload_refreshes_controls(self) -> None:
        """Discover payload variables when load rules change without layer edits."""
        payload = Usd.Stage.CreateInMemory()
        use_variables(payload, "ROS")
        payload.GetRootLayer().expressionVariables = {"ROS": True}
        stage = self.context.get_stage()
        robot = stage.DefinePrim("/Robot")
        stage.Unload(robot.GetPath())
        robot.GetPayloads().AddPayload(payload.GetRootLayer().identifier, "/VariableAssets")
        await self._frames()
        self.assertFalse(self.view.menu.visible)
        before = stage.GetRootLayer().ExportToString()
        for loaded in (True, False, True):
            if loaded:
                stage.Load(robot.GetPath())
            else:
                stage.Unload(robot.GetPath())
            await self._frames()
            self.assertEqual(self.view.menu.visible, loaded)
            self.assertEqual([state.value for state in self.view.states], [True] if loaded else [])
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    async def test_layer_muting_refreshes_controls(self) -> None:
        """Hide and restore controls when their expression layer is muted."""
        feature = Usd.Stage.CreateInMemory()
        use_variables(feature, "ROS")
        layer = feature.GetRootLayer()
        stage = self.context.get_stage()
        root = stage.GetRootLayer()
        root.expressionVariables = {"ROS": True}
        root.subLayerPaths = [layer.identifier]
        await self._frames()
        self.assertTrue(self.view.menu.visible)
        before = root.ExportToString(), layer.ExportToString()
        for muted in (True, False, True, False):
            if muted:
                stage.MuteLayer(layer.identifier)
            else:
                stage.UnmuteLayer(layer.identifier)
            await self._frames()
            self.assertEqual(self.view.menu.visible, not muted)
            self.assertEqual([state.value for state in self.view.states], [] if muted else [True])
        self.assertEqual((root.ExportToString(), layer.ExportToString()), before)

    async def test_toggle_uses_viewport_context_and_session_lock(self) -> None:
        """Author into the owning viewport, and respect stronger session opinions."""
        stage = self.context.get_stage()
        use_variables(stage, "ROS")
        stage.GetRootLayer().expressionVariables = {"ROS": False}
        await self._frames()
        self.menu._toggle(self.view, "ROS", stage)
        self.assertTrue(stage.GetRootLayer().expressionVariables["ROS"])
        stage.GetSessionLayer().expressionVariables = {"ROS": False}
        await self._frames()
        self.assertFalse(self.view.states[0].value)
        self.assertTrue(self.view.states[0].reason)
        self.menu._toggle(self.view, "ROS", stage)
        self.assertTrue(stage.GetRootLayer().expressionVariables["ROS"])

    async def test_failed_edit_reports_feedback(self) -> None:
        """Keep the displayed value truthful if Kit rejects an edit."""
        stage = self.context.get_stage()
        use_variables(stage, "ROS")
        stage.GetRootLayer().expressionVariables = {"ROS": False}
        await self._frames()
        with (
            patch("omni.kit.commands.execute", return_value=(False, None)),
            patch.object(self.menu, "_notify") as notify,
        ):
            self.menu._toggle(self.view, "ROS", stage)
        notify.assert_called_once()
        self.assertFalse(self.view.states[0].value)

    async def test_dirty_layer_toggle_reports_save_action_without_executing_command(self) -> None:
        """Explain a blocked unload before it can alter layers or enter command history."""
        stage = self.context.get_stage()
        root = stage.GetRootLayer()
        path = self.folder / "ros.usda"
        layer = Sdf.Layer.CreateNew(str(path))
        layer.ImportFromString('#usda 1.0\ndef Scope "ROSGraph" {}')
        layer.Save()
        disk_before = path.read_bytes()
        root.expressionVariables = {"ROS": True}
        root.subLayerPaths = [f'`if(${{ROS}}, "{layer.identifier}")`']
        Sdf.AttributeSpec(layer.GetPrimAtPath("/ROSGraph"), "authoringNote", Sdf.ValueTypeNames.String).default = (
            "keep this unsaved edit"
        )
        await self._frames()
        self.assertTrue(self.view.states[0].value)
        root_before = root.ExportToString()
        session_before = stage.GetSessionLayer().ExportToString()
        layer_before = layer.ExportToString()
        undo_before = list(omni.kit.undo.get_undo_stack())
        redo_before = list(omni.kit.undo.get_redo_stack())
        with patch("omni.kit.commands.execute") as execute, patch.object(self.menu, "_notify") as notify:
            self.menu._toggle(self.view, "ROS", stage)
        execute.assert_not_called()
        notify.assert_called_once()
        self.assertIn("Save Layer", notify.call_args.args[0])
        self.assertIn(path.as_posix(), notify.call_args.args[0])
        self.assertEqual(root.ExportToString(), root_before)
        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)
        self.assertEqual(layer.ExportToString(), layer_before)
        self.assertEqual(path.read_bytes(), disk_before)
        self.assertEqual(list(omni.kit.undo.get_undo_stack()), undo_before)
        self.assertEqual(list(omni.kit.undo.get_redo_stack()), redo_before)
        self.assertTrue(self.view.states[0].value)
        self.assertEqual(stage.GetPrimAtPath("/ROSGraph").GetAttribute("authoringNote").Get(), "keep this unsaved edit")

    async def test_two_viewports_have_independent_values(self) -> None:
        """Keep an edit in one USD context out of the other context."""
        from omni.kit.viewport.window import ViewportWindow

        other_name = "stage_variables_test_other"
        other = omni.usd.create_context(other_name)
        await other.new_stage_async()
        other_window = ViewportWindow("Other Stage Variables Test", other_name)
        try:
            stage = self.context.get_stage()
            use_variables(stage, "ROS")
            use_variables(other.get_stage(), "ROS")
            stage.GetRootLayer().expressionVariables = {"ROS": False}
            other.get_stage().GetRootLayer().expressionVariables = {"ROS": True}
            await self._frames()
            other_view = self.menu._views[other_window.viewport_api.id]
            self.assertFalse(self.view.states[0].value)
            self.assertTrue(other_view.states[0].value)
            self.menu._toggle(other_view, "ROS", other.get_stage())
            await self._frames()
            self.assertFalse(other_view.states[0].value)
            self.assertFalse(self.view.states[0].value)
            self.assertFalse(stage.GetRootLayer().expressionVariables["ROS"])
        finally:
            await other.close_stage_async()
            await self._frames()
            other_window.destroy()
            other_window = None
            other_view = None
            await self._frames()
            omni.usd.destroy_context(other_name)

    async def test_undefined_expression_refresh_toggle_and_undo(self) -> None:
        """Discover a guarded variable and keep its control after disabling it."""
        stage = self.context.get_stage()
        root = stage.GetRootLayer()
        child = Sdf.Layer.CreateNew(str(self.folder / "ros.usda"))
        child.ImportFromString('#usda 1.0\ndef Scope "ROSGraph" {}')
        child.Save()
        root.subLayerPaths = [f'`if(defined("ROS"), if(${{ROS}}, "{child.identifier}"))`']
        before = root.ExportToString()
        await self._frames()
        self.assertTrue(self.view.menu.visible)
        self.assertFalse(self.view.states[0].value)
        self.assertFalse(self.view.states[0].reason)
        self.assertEqual(root.ExportToString(), before)
        self.menu._toggle(self.view, "ROS", stage)
        await self._frames()
        self.assertTrue(root.expressionVariables["ROS"])
        self.assertTrue(stage.GetPrimAtPath("/ROSGraph"))
        self.menu._toggle(self.view, "ROS", stage)
        await self._frames()
        self.assertFalse(root.expressionVariables["ROS"])
        self.assertFalse(stage.GetPrimAtPath("/ROSGraph"))
        self.assertTrue(self.view.menu.visible)
        omni.kit.undo.undo()
        omni.kit.undo.undo()
        await self._frames()
        self.assertFalse(root.HasExpressionVariables())
        self.assertTrue(self.view.menu.visible)
        self.assertFalse(self.view.states[0].value)
        root.subLayerPaths = []
        await self._frames()
        self.assertFalse(self.view.menu.visible)
