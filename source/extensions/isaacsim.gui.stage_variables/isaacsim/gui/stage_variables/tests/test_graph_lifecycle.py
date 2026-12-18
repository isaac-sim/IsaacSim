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

"""Exercise preflight and stopped conditional-graph changes through real Kit commands."""

from __future__ import annotations

import gc
import tempfile
from pathlib import Path

import omni.graph.core as og
import omni.kit.commands
import omni.kit.test
import omni.kit.undo
import omni.usd
from isaacsim.core.experimental.utils import app
from isaacsim.gui.stage_variables.graph_lifecycle import plan_graph_edit
from isaacsim.gui.stage_variables.model import SetStageVariableCommand, read_variables
from isaacsim.gui.stage_variables.registry import Variable
from pxr import Gf, Sdf, Usd


class TestStageVariableGraphLifecycle(omni.kit.test.AsyncTestCase):
    """Keep native graph state aligned with conditional USD composition."""

    @staticmethod
    def _write_graph(layer: Sdf.Layer, path: str) -> None:
        """Author complete native Counter and tick declarations without Kit edits."""
        graph = Sdf.CreatePrimInLayer(layer, path)
        graph.specifier = Sdf.SpecifierDef
        graph.typeName = "OmniGraph"
        for name, value in (
            ("evaluator:type", "execution"),
            ("fabricCacheBacking", "Shared"),
            ("pipelineStage", "pipelineStageSimulation"),
        ):
            Sdf.AttributeSpec(graph, name, Sdf.ValueTypeNames.Token).default = value
        Sdf.AttributeSpec(graph, "fileFormatVersion", Sdf.ValueTypeNames.Int2).default = Gf.Vec2i(1, 9)
        for name, node_type, attributes in (
            (
                "Tick",
                "omni.graph.action.OnPlaybackTick",
                (
                    ("outputs:deltaSeconds", "double"),
                    ("outputs:frame", "double"),
                    ("outputs:tick", "uint"),
                    ("outputs:time", "double"),
                ),
            ),
            (
                "Counter",
                "omni.graph.action.Counter",
                (
                    ("inputs:execIn", "uint"),
                    ("inputs:reset", "uint"),
                    ("outputs:execOut", "uint"),
                    ("outputs:count", "int"),
                    ("state:count", "int"),
                ),
            ),
        ):
            node = Sdf.CreatePrimInLayer(layer, f"{path}/{name}")
            node.specifier = Sdf.SpecifierDef
            node.typeName = "OmniGraphNode"
            node.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["NodeGraphNodeAPI"]))
            Sdf.AttributeSpec(node, "node:type", Sdf.ValueTypeNames.Token).default = node_type
            Sdf.AttributeSpec(node, "node:typeVersion", Sdf.ValueTypeNames.Int).default = 2
            for attribute_name, type_name in attributes:
                attribute = Sdf.AttributeSpec(
                    node, attribute_name, Sdf.ValueTypeNames.Find(type_name), Sdf.VariabilityVarying, True
                )
                if type_name == "uint":
                    attribute.customData = {"isExecution": True}
            if name == "Counter":
                node.attributes["inputs:execIn"].connectionPathList.prependedItems = [f"{path}/Tick.outputs:tick"]

    async def setUp(self) -> None:
        """Open an isolated stopped stage with conditional and persistent graphs."""
        app.stop()
        self.directory = tempfile.TemporaryDirectory()
        self.folder = Path(self.directory.name)
        ros = Sdf.Layer.CreateNew(str(self.folder / "ros.usda"))
        self._write_graph(ros, "/Robot/ROSGraph")
        ros.Save()
        always = Sdf.Layer.CreateNew(str(self.folder / "always.usda"))
        self._write_graph(always, "/Always")
        always.Save()
        base = Sdf.Layer.CreateNew(str(self.folder / "base.usda"))
        base.defaultPrim = "Robot"
        base.expressionVariables = {"ROS": False}
        base.subLayerPaths = ['`if(${ROS}, "./ros.usda")`']
        prim = Sdf.CreatePrimInLayer(base, "/Robot")
        prim.specifier = Sdf.SpecifierDef
        prim.typeName = "Xform"
        base.Save()
        sample = Sdf.Layer.CreateNew(str(self.folder / "sample.usda"))
        sample.expressionVariables = {"ROS": True, "OTHER": 7}
        sample.subLayerPaths = ["./always.usda"]
        prim = Sdf.CreatePrimInLayer(sample, "/Robot")
        prim.specifier = Sdf.SpecifierDef
        prim.typeName = "Xform"
        prim.referenceList.prependedItems = [Sdf.Reference("./base.usda")]
        sample.Save()
        self.disk_contents = {path: path.read_bytes() for path in self.folder.iterdir()}
        context = omni.usd.get_context()
        success, error = await context.open_stage_async(str(self.folder / "sample.usda"))
        self.assertTrue(success, error)
        self.stage = context.get_stage()
        await app.update_app_async(steps=3)
        self.assertTrue(app.is_stopped())
        self.root = self.stage.GetRootLayer()
        self.root_before = self.root.ExportToString()
        self.session_before = self.stage.GetSessionLayer().ExportToString()
        self.assertTrue(og.get_graph_by_path("/Robot/ROSGraph").is_valid())
        self.assertTrue(og.get_graph_by_path("/Always").is_valid())
        og.Controller.set(og.Controller.attribute("/Always/Counter.state:count"), 41, update_usd=False)
        og.Controller.set(og.Controller.attribute("/Robot/ROSGraph/Counter.state:count"), 17, update_usd=False)
        self.assertEqual(og.Controller.get(og.Controller.attribute("/Always/Counter.state:count")), 41)
        self.assertEqual(self.root.ExportToString(), self.root_before)
        self.assertEqual(self.stage.GetSessionLayer().ExportToString(), self.session_before)

    async def tearDown(self) -> None:
        """Close only the stage owned by this test and remove temporary files."""
        app.stop()
        omni.kit.undo.clear_stack()
        await omni.usd.get_context().close_stage_async()
        self.stage = None
        self.root = None
        self.directory.cleanup()

    def _assert_state(self, enabled: bool, *, expected_count: int | None = None) -> None:
        """Check native lifetime, unaffected state, and absence of extra USD writes."""
        prim = self.stage.GetPrimAtPath("/Robot/ROSGraph")
        self.assertEqual(bool(prim), enabled)
        graph = og.get_graph_by_path("/Robot/ROSGraph")
        if enabled:
            self.assertTrue(graph and graph.is_valid())
            self.assertEqual(len(graph.get_nodes()), 2)
            if expected_count is not None:
                self.assertEqual(
                    og.Controller.get(og.Controller.attribute("/Robot/ROSGraph/Counter.state:count")), expected_count
                )
        else:
            # Native reload may retain an empty graph handle after releasing its nodes.
            self.assertFalse(graph.get_nodes() if graph and graph.is_valid() else [])
        self.assertEqual(og.Controller.get(og.Controller.attribute("/Always/Counter.state:count")), 41)
        expected = Sdf.Layer.CreateAnonymous()
        expected.ImportFromString(self.root_before)
        expected.expressionVariables = {"ROS": enabled, "OTHER": 7}
        self.assertEqual(self.root.ExportToString(), expected.ExportToString())
        self.assertEqual(self.stage.GetSessionLayer().ExportToString(), self.session_before)
        for path, contents in self.disk_contents.items():
            self.assertEqual(path.read_bytes(), contents)
        self.assertFalse(self.stage.GetCompositionErrors())

    async def test_conditional_native_graph_shutdown_undo_redo(self) -> None:
        """Release native nodes with USD definitions and recreate them on undo."""
        success, _ = omni.kit.commands.execute("SetStageVariable", stage=self.stage, variable_name="ROS", value=False)
        self.assertTrue(success)
        await app.update_app_async(steps=3)
        self._assert_state(False)
        for _ in range(2):
            omni.kit.undo.undo()
            await app.update_app_async(steps=3)
            self._assert_state(True, expected_count=0)
            omni.kit.undo.redo()
            await app.update_app_async(steps=3)
            self._assert_state(False)

    async def test_fresh_ros_off_stage_enables_and_disables_native_nodes(self) -> None:
        """Import a graph from a cold off stage, then release its nodes again."""
        await omni.usd.get_context().close_stage_async()
        self.root.expressionVariables = {"ROS": False, "OTHER": 7}
        self.root.Save()
        sample_path = self.folder / "sample.usda"
        self.disk_contents[sample_path] = sample_path.read_bytes()
        success, error = await omni.usd.get_context().open_stage_async(str(sample_path))
        self.assertTrue(success, error)
        self.stage = omni.usd.get_context().get_stage()
        await app.update_app_async(steps=3)
        self.root = self.stage.GetRootLayer()
        self.root_before = self.root.ExportToString()
        self.session_before = self.stage.GetSessionLayer().ExportToString()
        og.Controller.set(og.Controller.attribute("/Always/Counter.state:count"), 41, update_usd=False)
        self.assertNotIn("/Robot/ROSGraph", [graph.get_path_to_graph() for graph in og.get_all_graphs()])
        self._assert_state(False)
        SetStageVariableCommand(self.stage, "ROS", True).do()
        await app.update_app_async(steps=3)
        self._assert_state(True, expected_count=0)
        SetStageVariableCommand(self.stage, "ROS", False).do()
        await app.update_app_async(steps=3)
        self._assert_state(False)

    async def test_unchanged_variable_preserves_native_graph_state(self) -> None:
        """Leave both affected-path and unrelated graphs alone for a no-op edit."""
        SetStageVariableCommand(self.stage, "ROS", True).do()
        await app.update_app_async(steps=3)
        self._assert_state(True)
        self.assertEqual(og.Controller.get(og.Controller.attribute("/Robot/ROSGraph/Counter.state:count")), 17)

    async def test_dirty_graph_layer_blocks_unload_until_saved(self) -> None:
        """Keep graph edits and native nodes intact until the departing layer has been saved."""
        path = self.folder / "ros.usda"
        layer = Sdf.Layer.Find(str(path))
        Sdf.AttributeSpec(
            layer.GetPrimAtPath("/Robot/ROSGraph"), "authoringNote", Sdf.ValueTypeNames.String
        ).default = "preserve this graph edit"
        self.stage.SetEditTarget(self.root)
        layer = None
        gc.collect()
        await app.update_app_async(steps=3)
        before = self._runtime_snapshot()
        command = SetStageVariableCommand(self.stage, "ROS", False)
        with self.assertRaisesRegex(RuntimeError, "Save Layer") as error:
            command.do()
        self.assertIn(path.as_posix(), str(error.exception))
        self.assertEqual(self._runtime_snapshot(), before)
        self.assertEqual(
            self.stage.GetPrimAtPath("/Robot/ROSGraph").GetAttribute("authoringNote").Get(),
            "preserve this graph edit",
        )
        self.assertEqual(path.read_bytes(), self.disk_contents[path])
        Sdf.Layer.Find(str(path)).Save()
        self.disk_contents[path] = path.read_bytes()
        command.do()
        await app.update_app_async(steps=3)
        gc.collect()
        self._assert_state(False)
        SetStageVariableCommand(self.stage, "ROS", True).do()
        await app.update_app_async(steps=3)
        self._assert_state(True, expected_count=0)
        self.assertEqual(
            self.stage.GetPrimAtPath("/Robot/ROSGraph").GetAttribute("authoringNote").Get(),
            "preserve this graph edit",
        )

    async def test_undo_cannot_unload_a_dirty_graph_layer(self) -> None:
        """Apply the same save requirement when undo would remove an edited graph layer."""
        SetStageVariableCommand(self.stage, "ROS", False).do()
        await app.update_app_async(steps=3)
        command = SetStageVariableCommand(self.stage, "ROS", True)
        command.do()
        await app.update_app_async(steps=3)
        path = self.folder / "ros.usda"
        layer = Sdf.Layer.Find(str(path))
        Sdf.AttributeSpec(
            layer.GetPrimAtPath("/Robot/ROSGraph"), "authoringNote", Sdf.ValueTypeNames.String
        ).default = "edit after enabling ROS"
        self.stage.SetEditTarget(self.root)
        layer = None
        gc.collect()
        await app.update_app_async(steps=3)
        before = self._runtime_snapshot()
        with self.assertRaisesRegex(RuntimeError, "Save Layer"):
            command.undo()
        self.assertEqual(self._runtime_snapshot(), before)
        self.assertEqual(
            self.stage.GetPrimAtPath("/Robot/ROSGraph").GetAttribute("authoringNote").Get(),
            "edit after enabling ROS",
        )
        Sdf.Layer.Find(str(path)).Save()
        self.disk_contents[path] = path.read_bytes()
        command.undo()
        await app.update_app_async(steps=3)
        self._assert_state(False)

    async def test_dirty_root_and_retained_layer_do_not_block_switching(self) -> None:
        """Allow edits when every dirty layer remains available after ROS is disabled."""
        self.root.customLayerData = {"unsavedRootSetting": "preserve"}
        layer = Sdf.Layer.Find(str(self.folder / "always.usda"))
        Sdf.AttributeSpec(layer.GetPrimAtPath("/Always"), "authoringNote", Sdf.ValueTypeNames.String).default = (
            "persistent graph edit"
        )
        self.assertTrue(self.root.dirty)
        self.assertTrue(layer.dirty)
        self.root_before = self.root.ExportToString()
        layer_before = layer.ExportToString()
        SetStageVariableCommand(self.stage, "ROS", False).do()
        await app.update_app_async(steps=3)
        self._assert_state(False)
        self.assertEqual(layer.ExportToString(), layer_before)
        self.assertTrue(self.root.dirty)
        self.assertTrue(layer.dirty)
        SetStageVariableCommand(self.stage, "ROS", True).do()
        await app.update_app_async(steps=3)
        self._assert_state(True, expected_count=0)
        self.assertEqual(layer.ExportToString(), layer_before)

    async def test_other_stage_does_not_refresh_default_context_graphs(self) -> None:
        """Keep global native graphs untouched when editing an independent stage."""
        other = Usd.Stage.CreateInMemory()
        other.GetRootLayer().expressionVariables = {"ROS": True}
        other.DefinePrim("/Robot", "Xform").GetReferences().AddReference(str(self.folder / "base.usda"))
        self.assertTrue(other.GetPrimAtPath("/Robot/ROSGraph"))
        command = SetStageVariableCommand(other, "ROS", False)
        command.do()
        self.assertFalse(other.GetPrimAtPath("/Robot/ROSGraph"))
        self._assert_state(True)
        self.assertEqual(og.Controller.get(og.Controller.attribute("/Robot/ROSGraph/Counter.state:count")), 17)
        command.undo()
        self.assertTrue(other.GetPrimAtPath("/Robot/ROSGraph"))
        self._assert_state(True)

    def _runtime_snapshot(self) -> tuple:
        """Capture native identities/state without evaluating either graph."""
        return (
            self.root.ExportToString(),
            self.stage.GetSessionLayer().ExportToString(),
            tuple(
                (
                    path,
                    graph.get_handle(),
                    tuple(sorted(node.get_handle() for node in graph.get_nodes() if node.is_valid())),
                    og.Controller.get(og.Controller.attribute(path + "/Counter.state:count")),
                )
                for path in ("/Always", "/Robot/ROSGraph")
                if (graph := og.get_graph_by_path(path)) and graph.is_valid() and graph.get_nodes()
            ),
        )

    async def test_playing_and_paused_edits_refuse_without_usd_or_native_mutation(self) -> None:
        """Reject do and undo before recomposition, including no-op and off-to-on edits."""
        command = SetStageVariableCommand(self.stage, "ROS", True)
        command.do()
        try:
            app.play()
            await app.update_app_async(steps=3)
            for paused in (False, True):
                if paused:
                    app.pause()
                    self.assertTrue(app.is_paused())
                else:
                    self.assertTrue(app.is_playing())
                before = self._runtime_snapshot()
                for value in (False, True):
                    with self.assertRaisesRegex(RuntimeError, "Stop simulation"):
                        SetStageVariableCommand(self.stage, "ROS", value).do()
                    self.assertEqual(self._runtime_snapshot(), before)
                with self.assertRaisesRegex(RuntimeError, "Stop simulation"):
                    command.undo()
                self.assertEqual(self._runtime_snapshot(), before)
                state = read_variables(self.stage, [Variable("ROS", "ROS", "Include ROS.")])[0]
                self.assertIn("Stop simulation", state.reason)
            app.stop()
            await app.update_app_async(steps=3)
            SetStageVariableCommand(self.stage, "ROS", False).do()
            await app.update_app_async(steps=3)
            app.play()
            await app.update_app_async(steps=3)
            before = self._runtime_snapshot()
            with self.assertRaisesRegex(RuntimeError, "Stop simulation"):
                SetStageVariableCommand(self.stage, "ROS", True).do()
            self.assertEqual(self._runtime_snapshot(), before)
            self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        finally:
            app.stop()

    async def test_play_stop_then_repeated_switch_preserves_unrelated_graph(self) -> None:
        """Release a graph that has executed before recomposition, then restore it."""
        app.play()
        await app.update_app_async(steps=5)
        self.assertGreater(og.Controller.get(og.Controller.attribute("/Robot/ROSGraph/Counter.state:count")), 17)
        app.stop()
        await app.update_app_async(steps=3)
        og.Controller.set(og.Controller.attribute("/Always/Counter.state:count"), 41, update_usd=False)
        # Playback may author renderer settings. Compare each ROS edit against the settled stopped stage.
        self.root_before = self.root.ExportToString()
        self.session_before = self.stage.GetSessionLayer().ExportToString()
        for _ in range(2):
            SetStageVariableCommand(self.stage, "ROS", False).do()
            await app.update_app_async(steps=3)
            self._assert_state(False)
            SetStageVariableCommand(self.stage, "ROS", True).do()
            await app.update_app_async(steps=3)
            self._assert_state(True, expected_count=0)


class TestStageVariableGraphPreflight(omni.kit.test.AsyncTestCase):
    """Predict source/override composition without changing the active Kit stage."""

    async def setUp(self) -> None:
        """Create local relative-path reference and payload variants."""
        self.directory = tempfile.TemporaryDirectory()
        self.folder = Path(self.directory.name)
        (self.folder / "ros.usda").write_text('#usda 1.0\ndef Xform "Robot"\n{\n def OmniGraph "ROSGraph" {}\n}\n')
        (self.folder / "base.usda").write_text(
            '#usda 1.0\n(defaultPrim = "Robot"\nexpressionVariables = { bool ROS = false }\n'
            'subLayers = [@`if(${ROS}, "./ros.usda")`@])\ndef Xform "Robot" {}\n'
        )
        (self.folder / "sample.usda").write_text(
            "#usda 1.0\n(expressionVariables = { bool ROS = true })\n"
            'def Xform "Robot" (prepend references = @./base.usda@) {}\n'
            'def Xform "PayloadRobot" (prepend payload = @./base.usda@) {}\n'
        )
        self.stage = Usd.Stage.Open(str(self.folder / "sample.usda"))
        self.disk_contents = {path: path.read_bytes() for path in self.folder.iterdir()}

    async def tearDown(self) -> None:
        """Release local layers without touching Kit's default context."""
        self.stage = None
        self.directory.cleanup()

    def _snapshot(self) -> tuple:
        """Capture layer contents and composition scope for mutation checks."""
        return (
            self.stage.GetRootLayer().ExportToString(),
            self.stage.GetSessionLayer().ExportToString(),
            self.stage.GetLoadRules().GetRules(),
            self.stage.GetPopulationMask().GetPaths(),
            self.stage.GetMutedLayers(),
        )

    def _assert_plan(self, values: dict | None, removed: set[str], added: set[str]) -> None:
        """Check the predicted graph changes and preserve every source layer."""
        before = self._snapshot()
        plan = plan_graph_edit(self.stage, values)
        self.assertEqual(plan.removed, removed)
        self.assertEqual(plan.added, added)
        self.assertEqual(self._snapshot(), before)
        for path, contents in self.disk_contents.items():
            self.assertEqual(path.read_bytes(), contents)

    async def test_root_unset_and_session_override_preserve_layers(self) -> None:
        """Unset/undo uses referenced defaults while a session opinion remains strongest."""
        both = {"/Robot/ROSGraph", "/PayloadRobot/ROSGraph"}
        for values in ({"ROS": False}, {}, None):
            self._assert_plan(values, both, set())
        self.stage.GetSessionLayer().expressionVariables = {"ROS": True}
        for values in ({"ROS": False}, {}, None):
            self._assert_plan(values, set(), set())
        self.stage.GetSessionLayer().expressionVariables = {"ROS": False}
        self._assert_plan({"ROS": True}, set(), set())

    async def test_load_rules_population_mask_and_muting_limit_graph_scope(self) -> None:
        """Honor the actual populated and loaded scene during preflight."""
        self.stage.Unload("/PayloadRobot")
        self._assert_plan({"ROS": False}, {"/Robot/ROSGraph"}, set())
        self.stage.SetPopulationMask(Usd.StagePopulationMask(["/PayloadRobot"]))
        self._assert_plan({"ROS": False}, set(), set())
        self.stage.Load("/PayloadRobot")
        self._assert_plan({"ROS": False}, {"/PayloadRobot/ROSGraph"}, set())
        self.stage.MuteLayer(str(self.folder / "ros.usda"))
        self._assert_plan({"ROS": False}, set(), set())

    async def test_non_default_stage_cannot_unload_dirty_layer(self) -> None:
        """Protect edits in independent USD stages before conditional layers leave composition."""
        path = self.folder / "ros.usda"
        layer = Sdf.Layer.Find(str(path))
        Sdf.AttributeSpec(
            layer.GetPrimAtPath("/Robot/ROSGraph"), "authoringNote", Sdf.ValueTypeNames.String
        ).default = "independent stage edit"
        self.stage.SetEditTarget(self.stage.GetRootLayer())
        layer = None
        gc.collect()
        before = self._snapshot()
        command = SetStageVariableCommand(self.stage, "ROS", False)
        with self.assertRaisesRegex(RuntimeError, "Save Layer") as error:
            command.do()
        self.assertIn(path.as_posix(), str(error.exception))
        self.assertEqual(self._snapshot(), before)
        for graph in ("/Robot/ROSGraph", "/PayloadRobot/ROSGraph"):
            self.assertEqual(
                self.stage.GetPrimAtPath(graph).GetAttribute("authoringNote").Get(), "independent stage edit"
            )
        self.assertEqual(path.read_bytes(), self.disk_contents[path])
        Sdf.Layer.Find(str(path)).Save()
        command.do()
        gc.collect()
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        self.assertFalse(self.stage.GetPrimAtPath("/PayloadRobot/ROSGraph"))
        command.undo()
        for graph in ("/Robot/ROSGraph", "/PayloadRobot/ROSGraph"):
            self.assertEqual(
                self.stage.GetPrimAtPath(graph).GetAttribute("authoringNote").Get(), "independent stage edit"
            )
