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

"""Exercise real USD composition, registry selection, and undo behavior."""

from __future__ import annotations

import tempfile
from pathlib import Path

import omni.kit.commands
import omni.kit.test
import omni.kit.undo
from pxr import Sdf, Usd

from ..discovery import _expression_variables, find_variables
from ..model import SetStageVariableCommand, read_variables
from ..registry import Registry, Variable
from .common import use_variables

ROS = Variable("ROS", "ROS", "Include ROS.")


class TestStageVariables(omni.kit.test.AsyncTestCase):
    """Validate edits against real USD layers."""

    async def setUp(self) -> None:
        """Create an isolated stage."""
        self.directory = tempfile.TemporaryDirectory()
        self.folder = Path(self.directory.name)
        self.stage = Usd.Stage.CreateInMemory()
        self.root = self.stage.GetRootLayer()

    async def tearDown(self) -> None:
        """Release stage and command history."""
        omni.kit.undo.clear_stack()
        self.stage = None
        self.root = None
        self.directory.cleanup()

    async def test_registration_is_explicit_and_replaceable(self) -> None:
        """Keep unregistered variables hidden and update duplicate registrations."""
        registry = Registry()
        registry.register("ROS", "ROS", "")
        registry.register("ROS", "ROS 2", "Updated")
        self.assertEqual(len(registry.variables), 1)
        self.assertEqual(registry.variables["ROS"].label, "ROS 2")
        self.root.expressionVariables = {"ROS": True, "PRIVATE": False}
        use_variables(self.stage, "ROS", "PRIVATE")
        states = read_variables(self.stage, list(registry.variables.values()))
        self.assertEqual([state.variable.name for state in states], ["ROS"])
        registry.unregister("ROS")
        self.assertEqual(read_variables(self.stage, list(registry.variables.values())), ())
        self.assertEqual(self.root.expressionVariables, {"ROS": True, "PRIVATE": False})

    async def test_invalid_registration(self) -> None:
        """Reject invalid variable identifiers and presentation types."""
        registry = Registry()
        for name in ("", "two words", "9ROS"):
            with self.assertRaises(ValueError):
                registry.register(name, "", "")
        with self.assertRaises(TypeError):
            registry.register("ROS", 42, "")

    async def test_missing_variables_do_not_dirty_stage(self) -> None:
        """Keep empty stages unmodified and free of controls."""
        before = self.root.ExportToString()
        self.assertEqual(read_variables(None, [ROS]), ())
        self.assertEqual(read_variables(self.stage, [ROS]), ())
        self.assertEqual(before, self.root.ExportToString())

    async def test_root_edit_preserves_types_and_edit_target(self) -> None:
        """Author only the root opinion while preserving unrelated metadata."""
        values = {"ROS": False, "COUNT": 7, "PATH": "asset.usd", "OTHER": True}
        self.root.expressionVariables = values
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        command = SetStageVariableCommand(self.stage, "ROS", True)
        command.do()
        self.assertEqual(self.root.expressionVariables, dict(values, ROS=True))
        self.assertEqual(self.stage.GetSessionLayer().expressionVariables, {})
        self.assertEqual(self.stage.GetEditTarget().GetLayer(), self.stage.GetSessionLayer())
        command.undo()
        self.assertEqual(self.root.expressionVariables, values)

    async def test_undo_restores_absent_field_and_preserves_later_edits(self) -> None:
        """Restore absence without deleting independently authored variables."""
        command = SetStageVariableCommand(self.stage, "ROS", True)
        command.do()
        command.undo()
        self.assertFalse(self.root.HasExpressionVariables())
        command.do()
        self.root.expressionVariables = {"ROS": True, "OTHER": 42}
        command.undo()
        self.assertEqual(self.root.expressionVariables, {"OTHER": 42})

    async def test_undo_preserves_explicit_empty_dictionary(self) -> None:
        """Preserve explicitly authored empty metadata on undo."""
        self.root.expressionVariables = {}
        command = SetStageVariableCommand(self.stage, "ROS", True)
        command.do()
        command.undo()
        self.assertTrue(self.root.HasExpressionVariables())

    async def test_session_override_disables_root_toggle(self) -> None:
        """Show effective session values without offering an ineffective root edit."""
        self.root.expressionVariables = {"ROS": False}
        use_variables(self.stage, "ROS")
        self.stage.GetSessionLayer().expressionVariables = {"ROS": True}
        state = read_variables(self.stage, [ROS])[0]
        self.assertTrue(state.value)
        self.assertIn("session-layer", state.reason)

    async def test_non_boolean_is_not_coerced(self) -> None:
        """Reject strings and integers as boolean toggles."""
        use_variables(self.stage, "ROS")
        for value in ("false", 1, 0):
            self.root.expressionVariables = {"ROS": value}
            state = read_variables(self.stage, [ROS])[0]
            self.assertTrue(state.reason)
            self.assertIsNone(state.value)
        with self.assertRaises(TypeError):
            SetStageVariableCommand(self.stage, "ROS", 1)

    async def test_read_only_root(self) -> None:
        """Disable editing when the root layer is locked."""
        self.root.expressionVariables = {"ROS": False}
        use_variables(self.stage, "ROS")
        self.root.SetPermissionToEdit(False)
        try:
            self.assertIn("read-only", read_variables(self.stage, [ROS])[0].reason)
            with self.assertRaises(RuntimeError):
                SetStageVariableCommand(self.stage, "ROS", True).do()
        finally:
            self.root.SetPermissionToEdit(True)

    async def test_conditional_sublayer_and_command_undo_redo(self) -> None:
        """Verify real conditional composition through Kit's undo stack."""
        with tempfile.TemporaryDirectory() as directory:
            directory = Path(directory)
            (directory / "ros.usda").write_text('#usda 1.0\ndef Xform "ROSGraph" {}\n')
            (directory / "root.usda").write_text(
                "#usda 1.0\n(\nexpressionVariables = { bool ROS = false }\n"
                'subLayers = [@`if(${ROS}, "./ros.usda")`@]\n)\n'
            )
            stage = Usd.Stage.Open(str(directory / "root.usda"))
            self.assertFalse(stage.GetPrimAtPath("/ROSGraph"))
            success, _ = omni.kit.commands.execute("SetStageVariable", stage=stage, variable_name="ROS", value=True)
            self.assertTrue(success)
            self.assertTrue(stage.GetPrimAtPath("/ROSGraph"))
            omni.kit.undo.undo()
            self.assertFalse(stage.GetPrimAtPath("/ROSGraph"))
            omni.kit.undo.redo()
            self.assertTrue(stage.GetPrimAtPath("/ROSGraph"))
            self.assertFalse(stage.GetCompositionErrors())
            omni.kit.undo.clear_stack()
            stage = None

    async def test_referenced_defaults_and_root_override(self) -> None:
        """Override referenced defaults without editing the asset."""
        asset = Usd.Stage.CreateInMemory()
        asset.GetRootLayer().expressionVariables = {"ROS": False}
        use_variables(asset, "ROS")
        prim = self.stage.DefinePrim("/Robot")
        prim.GetReferences().AddReference(asset.GetRootLayer().identifier, "/VariableAssets")
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)
        command = SetStageVariableCommand(self.stage, "ROS", True)
        command.do()
        self.assertTrue(read_variables(self.stage, [ROS])[0].value)
        self.assertEqual(asset.GetRootLayer().expressionVariables, {"ROS": False})
        command.undo()
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)

    async def test_undefined_guarded_sublayer_toggle_and_undo(self) -> None:
        """Keep an undefined control visible through composition and undo."""
        child = Sdf.Layer.CreateNew(str(self.folder / "ros.usda"))
        child.ImportFromString('#usda 1.0\ndef Scope "ROSGraph" {}')
        child.Save()
        self.root.subLayerPaths = [f'`if(defined("ROS"), if(${{ROS}}, "{child.identifier}"))`']
        before = self.root.ExportToString()
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)
        self.assertEqual(self.root.ExportToString(), before)
        self.assertFalse(self.root.HasExpressionVariables())
        success, _ = omni.kit.commands.execute("SetStageVariable", stage=self.stage, variable_name="ROS", value=True)
        self.assertTrue(success)
        self.assertTrue(self.stage.GetPrimAtPath("/ROSGraph"))
        self.assertTrue(read_variables(self.stage, [ROS])[0].value)
        omni.kit.undo.undo()
        self.assertFalse(self.stage.GetPrimAtPath("/ROSGraph"))
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)
        self.assertFalse(self.root.HasExpressionVariables())
        omni.kit.undo.redo()
        self.assertTrue(self.stage.GetPrimAtPath("/ROSGraph"))
        SetStageVariableCommand(self.stage, "ROS", False).do()
        self.assertFalse(self.stage.GetPrimAtPath("/ROSGraph"))
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)
        self.assertFalse(self.stage.GetCompositionErrors())

    async def test_unused_declarations_stay_hidden(self) -> None:
        """Require expression usage as well as Python registration."""
        self.root.expressionVariables = {"ROS": True}
        self.assertEqual(read_variables(self.stage, [ROS]), ())

    async def test_first_override_of_referenced_sublayers_undo_redo(self) -> None:
        """Recompose the first override and restore inherited content on undo."""
        for default in (True, False):
            for count in (1, 5):
                with self.subTest(default=default, references=count):
                    child = Usd.Stage.CreateNew(str(self.folder / f"ros_{default}_{count}.usda"))
                    child.DefinePrim("/Robot/ROS", "Scope")
                    child.GetRootLayer().Save()
                    asset = Usd.Stage.CreateInMemory()
                    asset.DefinePrim("/Robot", "Xform")
                    asset_root = asset.GetRootLayer()
                    asset_root.defaultPrim = "Robot"
                    asset_root.expressionVariables = {"ROS": default}
                    asset_root.subLayerPaths = [f'`if(${{ROS}}, "{child.GetRootLayer().identifier}")`']
                    stage = Usd.Stage.CreateInMemory()
                    root = stage.GetRootLayer()
                    root.expressionVariables = {"OTHER": 7}
                    for index in range(count):
                        stage.DefinePrim(f"/Robot{index}").GetReferences().AddReference(asset_root.identifier)
                    original_asset = asset_root.ExportToString()

                    def count_ros() -> int:
                        return sum(prim.GetName() == "ROS" for prim in stage.Traverse())

                    self.assertEqual(count_ros(), count if default else 0)
                    success, _ = omni.kit.commands.execute(
                        "SetStageVariable", stage=stage, variable_name="ROS", value=not default
                    )
                    self.assertTrue(success)
                    self.assertEqual(count_ros(), 0 if default else count)
                    self.assertEqual(root.expressionVariables, {"OTHER": 7, "ROS": not default})
                    # Independent metadata edits must survive the workaround and undo.
                    root.expressionVariables = dict(root.expressionVariables, LATER="keep")
                    for _ in range(2):
                        omni.kit.undo.undo()
                        self.assertEqual(root.expressionVariables, {"OTHER": 7, "LATER": "keep"})
                        self.assertEqual(count_ros(), count if default else 0)
                        omni.kit.undo.redo()
                        self.assertEqual(count_ros(), 0 if default else count)
                    self.assertEqual(asset_root.ExportToString(), original_asset)
                    self.assertFalse(stage.GetCompositionErrors())
                    omni.kit.undo.clear_stack()

    async def test_first_override_restores_absent_dictionary_and_composition(self) -> None:
        """Undo the temporary seed without leaving an authored dictionary."""
        child = Usd.Stage.CreateNew(str(self.folder / "ros.usda"))
        child.DefinePrim("/Robot/ROS", "Scope")
        child.GetRootLayer().Save()
        asset = Usd.Stage.CreateInMemory()
        asset.DefinePrim("/Robot")
        asset_root = asset.GetRootLayer()
        asset_root.expressionVariables = {"ROS": True}
        asset_root.subLayerPaths = [f'`if(defined("ROS"), if(${{ROS}}, "{child.GetRootLayer().identifier}"))`']
        self.stage.DefinePrim("/Robot").GetReferences().AddReference(asset_root.identifier, "/Robot")
        command = SetStageVariableCommand(self.stage, "ROS", False)
        command.do()
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROS"))
        command.undo()
        self.assertFalse(self.root.HasExpressionVariables())
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROS"))

    async def test_mixed_defaults_first_toggle_undo_redo(self) -> None:
        """Restore distinct true, false, and undefined asset defaults after the first override."""
        for value in (True, False):
            with self.subTest(value=value):
                stage = Usd.Stage.CreateInMemory()
                root = stage.GetRootLayer()
                assets = []
                graphs = []
                for index, default in enumerate((True, False, None)):
                    graph = Usd.Stage.CreateNew(str(self.folder / f"ros_{value}_{index}.usda"))
                    graph.DefinePrim("/Robot/ROS", "Scope")
                    graph.DefinePrim("/Robot/ROS/Unsaved", "Scope")
                    graph.GetRootLayer().Save()
                    graphs.append(graph)
                    asset = Usd.Stage.CreateInMemory()
                    asset.DefinePrim("/Robot/Geometry", "Scope")
                    layer = asset.GetRootLayer()
                    layer.defaultPrim = "Robot"
                    if default is not None:
                        layer.expressionVariables = {"ROS": default}
                    layer.subLayerPaths = [f'`if(defined("ROS"), if(${{ROS}}, "{graph.GetRootLayer().identifier}"))`']
                    assets.append(asset)
                    for instance in range(3):
                        stage.DefinePrim(f"/Robot{index}_{instance}").GetReferences().AddReference(layer.identifier)
                before = [asset.GetRootLayer().ExportToString() for asset in assets]
                self.assertIsNone(read_variables(stage, [ROS])[0].value)
                success, _ = omni.kit.commands.execute(
                    "SetStageVariable", stage=stage, variable_name="ROS", value=value
                )
                self.assertTrue(success)

                def check(expected: tuple[bool, bool, bool]) -> None:
                    for index, included in enumerate(expected):
                        for instance in range(3):
                            path = f"/Robot{index}_{instance}"
                            self.assertTrue(stage.GetPrimAtPath(path + "/Geometry"))
                            self.assertEqual(bool(stage.GetPrimAtPath(path + "/ROS/Unsaved")), included)
                    self.assertFalse(stage.GetCompositionErrors())
                    self.assertEqual(stage.GetMutedLayers(), [])

                check((value, value, value))
                root.expressionVariables = dict(root.expressionVariables, LATER="keep")
                for _ in range(2):
                    omni.kit.undo.undo()
                    check((True, False, False))
                    self.assertEqual(root.expressionVariables, {"LATER": "keep"})
                    self.assertIsNone(read_variables(stage, [ROS])[0].value)
                    omni.kit.undo.redo()
                    check((value, value, value))
                self.assertEqual([asset.GetRootLayer().ExportToString() for asset in assets], before)
                omni.kit.undo.clear_stack()

    async def test_same_count_conditional_layer_swap(self) -> None:
        """Compare layer identities when both expression branches contain one sublayer."""
        enabled = Usd.Stage.CreateNew(str(self.folder / "enabled.usda"))
        enabled.DefinePrim("/Robot/Enabled", "Scope")
        enabled.GetRootLayer().Save()
        disabled = Usd.Stage.CreateNew(str(self.folder / "disabled.usda"))
        disabled.DefinePrim("/Robot/Disabled", "Scope")
        disabled.GetRootLayer().Save()
        assets = []
        for index, default in enumerate((True, False)):
            asset = Usd.Stage.CreateInMemory()
            asset.DefinePrim("/Robot", "Xform")
            layer = asset.GetRootLayer()
            layer.defaultPrim = "Robot"
            layer.expressionVariables = {"ROS": default}
            layer.subLayerPaths = [
                f'`if(${{ROS}}, "{enabled.GetRootLayer().identifier}", "{disabled.GetRootLayer().identifier}")`'
            ]
            assets.append(asset)
            for instance in range(3):
                self.stage.DefinePrim(f"/Robot{index}_{instance}").GetReferences().AddReference(layer.identifier)
        for value in (True, False):
            command = SetStageVariableCommand(self.stage, "ROS", value)
            command.do()
            for index in range(2):
                for instance in range(3):
                    path = f"/Robot{index}_{instance}"
                    self.assertEqual(bool(self.stage.GetPrimAtPath(path + "/Enabled")), value)
                    self.assertEqual(bool(self.stage.GetPrimAtPath(path + "/Disabled")), not value)
            command.undo()
            self.assertFalse(self.root.HasExpressionVariables())
            for index, default in enumerate((True, False)):
                for instance in range(3):
                    path = f"/Robot{index}_{instance}"
                    self.assertEqual(bool(self.stage.GetPrimAtPath(path + "/Enabled")), default)
                    self.assertEqual(bool(self.stage.GetPrimAtPath(path + "/Disabled")), not default)
            self.assertFalse(self.stage.GetCompositionErrors())

    async def test_override_preserves_muting_load_rules_and_unsaved_assets(self) -> None:
        """Keep existing composition restrictions and unsaved asset contents through refresh."""
        ros = Usd.Stage.CreateNew(str(self.folder / "ros.usda"))
        ros.DefinePrim("/Robot/ROS", "Scope")
        ros.GetRootLayer().Save()
        muted = Usd.Stage.CreateInMemory()
        muted.DefinePrim("/Robot/Hidden", "Scope")
        geometry = Usd.Stage.CreateInMemory()
        geometry.DefinePrim("/Geometry/Mesh", "Mesh")
        asset = Usd.Stage.CreateInMemory()
        asset.DefinePrim("/Robot", "Xform")
        asset.DefinePrim("/Robot/Geometry").GetPayloads().AddPayload(geometry.GetRootLayer().identifier, "/Geometry")
        asset_root = asset.GetRootLayer()
        asset_root.defaultPrim = "Robot"
        asset_root.expressionVariables = {"ROS": True}
        asset_root.subLayerPaths = [
            muted.GetRootLayer().identifier,
            f'`if(${{ROS}}, "{ros.GetRootLayer().identifier}")`',
        ]
        self.assertTrue(asset_root.dirty)
        self.stage.DefinePrim("/Robot").GetReferences().AddReference(asset_root.identifier)
        self.stage.MuteLayer(muted.GetRootLayer().identifier)
        self.stage.Unload("/Robot/Geometry")
        self.stage.SetPopulationMask(Usd.StagePopulationMask(["/Robot"]))
        before = asset_root.ExportToString()
        load_rules = self.stage.GetLoadRules().GetRules()
        mask = self.stage.GetPopulationMask().GetPaths()
        command = SetStageVariableCommand(self.stage, "ROS", False)
        for _ in range(2):
            command.do()
            self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROS"))
            command.undo()
            self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROS"))
            self.assertFalse(self.stage.GetPrimAtPath("/Robot/Hidden"))
            self.assertFalse(self.stage.GetPrimAtPath("/Robot/Geometry/Mesh"))
            self.assertEqual(self.stage.GetMutedLayers(), [muted.GetRootLayer().identifier])
            self.assertEqual(self.stage.GetLoadRules().GetRules(), load_rules)
            self.assertEqual(self.stage.GetPopulationMask().GetPaths(), mask)
            self.assertEqual(asset_root.ExportToString(), before)
            self.assertTrue(asset_root.dirty)

    async def test_sublayer_declarations_do_not_supply_defaults(self) -> None:
        """Respect USD's restriction on sublayer variable declarations."""
        child = Usd.Stage.CreateInMemory()
        use_variables(child, "ROS")
        child.GetRootLayer().expressionVariables = {"ROS": True}
        self.root.subLayerPaths = [child.GetRootLayer().identifier]
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)

    async def test_mixed_referenced_and_undefined_defaults(self) -> None:
        """Include an undefined asset's off state when comparing referenced defaults."""
        assets = [Usd.Stage.CreateInMemory(), Usd.Stage.CreateInMemory()]
        assets[0].GetRootLayer().expressionVariables = {"ROS": True}
        for index, asset in enumerate(assets):
            use_variables(asset, "ROS")
            self.stage.DefinePrim(f"/Robot{index}").GetReferences().AddReference(
                asset.GetRootLayer().identifier, "/VariableAssets"
            )
        self.assertIsNone(read_variables(self.stage, [ROS])[0].value)
        SetStageVariableCommand(self.stage, "ROS", False).do()
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)

    async def test_expression_discovery_is_static_and_exact(self) -> None:
        """Find guarded names and unevaluated branches without matching literal text."""
        cases = {
            '`if(defined("ROS"), if(${ROS}, "./ros.usda"))`': {"ROS"},
            "`defined('ROS', 'SENSORS')`": {"ROS", "SENSORS"},
            "`if(${OTHER}, ${ROS}, ${SENSORS})`": {"OTHER", "ROS", "SENSORS"},
            "`\"defined('ROS')\"`": set(),
            r'`"\${ROS}"`': set(),
            '`"${ROS}/asset.usda"`': {"ROS"},
            '`if(defined("ROS_EXTRA"), "./ros.usda")`': {"ROS_EXTRA"},
            'if(defined("ROS"), "./ros.usda")': set(),
            "`if(`": set(),
        }
        for expression, expected in cases.items():
            with self.subTest(expression=expression):
                self.assertEqual(_expression_variables(expression), expected)

    async def test_discovery_in_references_payloads_and_asset_values(self) -> None:
        """Inspect authored paths even when conditional arcs contribute no prims."""
        prim = self.stage.DefinePrim("/Robot")
        prim.GetReferences().AddReference('`if(defined("ROS"), if(${ROS}, "./ros.usda"))`')
        prim.CreateRelationship("target").SetTargets(["/Other"])
        prim.CreateAttribute("input", Sdf.ValueTypeNames.Float).AddConnection("/Other.output")
        prim.GetPayloads().AddPayload('`if(defined("PAYLOAD"), if(${PAYLOAD}, "./payload.usda"))`')
        prim.CreateAttribute("textures", Sdf.ValueTypeNames.AssetArray).Set(
            [Sdf.AssetPath('`if(defined("TEXTURE"), "./texture.png")`')]
        )
        prim.CreateAttribute("animated", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath('`if(defined("ANIMATED"), "./texture.png")`'), 1
        )
        prim.SetCustomDataByKey("asset", Sdf.AssetPath('`if(defined("METADATA"), "./asset.usda")`'))
        self.assertEqual(find_variables(self.root), {"ROS", "PAYLOAD", "TEXTURE", "ANIMATED", "METADATA"})
        self.assertFalse(read_variables(self.stage, [ROS])[0].value)
        self.assertFalse(self.stage.GetCompositionErrors())
