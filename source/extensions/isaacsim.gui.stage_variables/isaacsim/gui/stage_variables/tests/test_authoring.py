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

"""Validate optional ROS-layer authoring against real USD and Kit graph lifetime."""

from __future__ import annotations

import gc
import shutil
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest import mock

import omni.graph.core as og
import omni.kit.commands
import omni.kit.test
import omni.kit.ui_test as ui_test
import omni.kit.undo
import omni.usd
from isaacsim.core.experimental.utils import app
from isaacsim.gui.stage_variables.authoring import (
    ConfigureRosLayerCommand,
    get_authoring_block_reason,
    get_ros_layer_setup_error,
)
from isaacsim.gui.stage_variables.authoring_window import RosAuthoringWindow
from isaacsim.gui.stage_variables.model import SetStageVariableCommand
from isaacsim.gui.stage_variables.tests import test_graph_lifecycle
from pxr import Gf, Sdf, Usd, UsdUtils


class TestRosLayerAuthoring(omni.kit.test.AsyncTestCase):
    """Keep authoring portable, reversible, and limited to the selected ROS layer."""

    async def setUp(self) -> None:
        """Create a saved robot with physical content and a separate graph layer."""
        app.stop()
        self.directory = tempfile.TemporaryDirectory(ignore_cleanup_errors=True)
        self.folder = Path(self.directory.name)
        self.ros_path = self.folder / "Payloads" / "Ros" / "ros.usd"
        self.ros_path.parent.mkdir(parents=True)
        self.ros = Sdf.Layer.CreateNew(str(self.ros_path))
        test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(self.ros, "/Robot/ROSGraph")
        self.ros.Save()

        self.appearance = Sdf.Layer.CreateNew(str(self.folder / "appearance.usda"))
        self.appearance.ImportFromString('#usda 1.0\nover "Robot"\n{\n custom string appearance = "keep"\n}\n')
        self.appearance.Save()
        self.root = Sdf.Layer.CreateNew(str(self.folder / "robot.usda"))
        self.root.defaultPrim = "Robot"
        self.root.expressionVariables = {"OTHER": True, "COUNT": 7}
        self.root.customLayerData = {"fixture": "preserve"}
        self.root.subLayerPaths = ["./appearance.usda"]
        self.root.subLayerOffsets[0] = Sdf.LayerOffset(3.0, 2.0)
        robot = Sdf.CreatePrimInLayer(self.root, "/Robot")
        robot.specifier = Sdf.SpecifierDef
        robot.typeName = "Xform"
        link = Sdf.CreatePrimInLayer(self.root, "/Robot/base_link")
        link.specifier = Sdf.SpecifierDef
        link.typeName = "Xform"
        Sdf.AttributeSpec(link, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(1, 2, 3)
        Sdf.AttributeSpec(link, "xformOpOrder", Sdf.ValueTypeNames.TokenArray).default = ["xformOp:translate"]
        self.root.Save()
        self.stage = Usd.Stage.Open(self.root)
        self.default_stage_opened = False
        self.dialog = None
        self.disk_contents = {path: path.read_bytes() for path in self.folder.rglob("*") if path.is_file()}

    async def tearDown(self) -> None:
        """Release only test-owned stages and clear command history."""
        app.stop()
        if self.dialog is not None:
            self.dialog.destroy()
            self.dialog = None
            await app.update_app_async(steps=2)
        omni.kit.undo.clear_stack()
        # Execution history retains stage arguments separately from the undo stack.
        omni.kit.undo.clear_history()
        if self.default_stage_opened:
            await omni.usd.get_context().close_stage_async()
        self.stage = None
        self.root = None
        self.ros = None
        self.appearance = None
        gc.collect()
        try:
            self.assertIsNone(
                Sdf.Layer.Find(self.ros_path.as_posix()), "The fixture ROS layer is still retained at teardown"
            )
        finally:
            self.directory.cleanup()

    def _assert_robot(self) -> None:
        """Check that robot placement, unrelated opinions, and defaults survive."""
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/base_link").IsDefined())
        self.assertEqual(
            self.stage.GetPrimAtPath("/Robot/base_link").GetAttribute("xformOp:translate").Get(), Gf.Vec3d(1, 2, 3)
        )
        self.assertEqual(self.stage.GetDefaultPrim().GetPath(), Sdf.Path("/Robot"))
        self.assertEqual(self.root.customLayerData, {"fixture": "preserve"})
        self.assertEqual(self.root.expressionVariables["OTHER"], True)
        self.assertEqual(self.root.expressionVariables["COUNT"], 7)
        self.assertEqual(self.stage.GetPrimAtPath("/Robot").GetAttribute("appearance").Get(), "keep")
        index = list(self.root.subLayerPaths).index("./appearance.usda")
        self.assertEqual(self.root.subLayerOffsets[index], Sdf.LayerOffset(3.0, 2.0))
        self.assertFalse(self.stage.GetCompositionErrors())

    def _assert_unsaved(self) -> None:
        """Ensure authoring neither saves the robot nor changes dependencies."""
        for path, content in self.disk_contents.items():
            self.assertEqual(path.read_bytes(), content, str(path))

    def _assert_rejected(self, stage: Usd.Stage, path: str, enabled: bool = False) -> None:
        """Require a rejected authoring request to leave both stage layers unchanged."""
        root_before = stage.GetRootLayer().ExportToString()
        session_before = stage.GetSessionLayer().ExportToString()
        with self.assertRaises((RuntimeError, ValueError, TypeError)):
            ConfigureRosLayerCommand(stage, path, enabled).do()
        self.assertEqual(stage.GetRootLayer().ExportToString(), root_before)
        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)
        self._assert_unsaved()

    async def _open_default_stage(self) -> None:
        """Open the saved fixture in the test application's USD context."""
        success, error = await omni.usd.get_context().open_stage_async(self.root.identifier)
        self.assertTrue(success, error)
        self.default_stage_opened = True
        self.stage = omni.usd.get_context().get_stage()
        self.root = self.stage.GetRootLayer()
        await app.update_app_async(steps=3)

    def _create_dialog(self) -> RosAuthoringWindow:
        """Create a test-owned dialog that the fixture destroys before closing the stage."""
        self.dialog = RosAuthoringWindow()
        return self.dialog

    def _authoring_snapshot(self) -> tuple:
        """Capture layer contents and command history for read-only validation checks."""
        return (
            tuple(layer.ExportToString() for layer in (self.root, self.stage.GetSessionLayer(), self.ros)),
            tuple(omni.kit.undo.get_undo_stack()),
            tuple(omni.kit.undo.get_redo_stack()),
        )

    async def test_default_off_authors_portable_expression_without_saving(self) -> None:
        """Create an off-by-default conditional layer without replacing robot data."""
        self.stage.SetEditTarget(self.stage.GetSessionLayer())
        session_before = self.stage.GetSessionLayer().ExportToString()
        ConfigureRosLayerCommand(self.stage, str(self.ros_path)).do()
        self.assertIs(self.root.expressionVariables["ROS"], False)
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        expressions = [path for path in self.root.subLayerPaths if Sdf.VariableExpression.IsExpression(path)]
        self.assertEqual(len(expressions), 1)
        expression = Sdf.VariableExpression(expressions[0])
        enabled = expression.Evaluate({"ROS": True})
        self.assertFalse(enabled.errors)
        self.assertFalse(Path(enabled.value).is_absolute())
        self.assertEqual(Path(Sdf.ComputeAssetPathRelativeToLayer(self.root, enabled.value)), self.ros_path)
        self.assertFalse(expression.Evaluate({"ROS": False}).value)
        self.assertEqual(self.stage.GetEditTarget().GetLayer(), self.stage.GetSessionLayer())
        self.assertEqual(self.stage.GetSessionLayer().ExportToString(), session_before)
        self._assert_robot()
        self._assert_unsaved()

    async def test_registered_command_undo_redo_restores_exact_root(self) -> None:
        """Restore prior root metadata and offsets through the registered command."""
        before = self.root.ExportToString()
        success, _ = omni.kit.commands.execute(
            "ConfigureRosLayer", stage=self.stage, layer_path=str(self.ros_path), enabled=True
        )
        self.assertTrue(success)
        configured = self.root.ExportToString()
        for _ in range(2):
            omni.kit.undo.undo()
            self.assertEqual(self.root.ExportToString(), before)
            self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
            omni.kit.undo.redo()
            self.assertEqual(self.root.ExportToString(), configured)
            self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROSGraph").IsDefined())
        self._assert_robot()
        self._assert_unsaved()

    async def test_reapply_same_layer_does_not_duplicate_and_updates_default(self) -> None:
        """Treat relative and absolute spellings of the same layer as one setup."""
        ConfigureRosLayerCommand(self.stage, str(self.ros_path), False).do()
        before = self.root.ExportToString()
        ConfigureRosLayerCommand(self.stage, "./Payloads/Ros/ros.usd", False).do()
        self.assertEqual(self.root.ExportToString(), before)
        ConfigureRosLayerCommand(self.stage, "./Payloads/Ros/ros.usd", True).do()
        self.assertEqual(len(self.root.subLayerPaths), 2)
        self.assertIs(self.root.expressionVariables["ROS"], True)
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROSGraph").IsDefined())
        self._assert_robot()

    async def test_registered_validation_failure_preserves_previous_undo_entry(self) -> None:
        """Reject invalid setup without a secondary rollback error or losing prior undo."""
        before = self.root.ExportToString()
        success, _ = omni.kit.commands.execute(
            "ConfigureRosLayer", stage=self.stage, layer_path=str(self.ros_path), enabled=False
        )
        self.assertTrue(success)
        configured = self.root.ExportToString()
        session_before = self.stage.GetSessionLayer().ExportToString()
        for _ in range(2):
            with (
                mock.patch("omni.kit.commands._log_error") as command_error,
                mock.patch("carb.log_error") as rollback_error,
            ):
                success, _ = omni.kit.commands.execute(
                    "ConfigureRosLayer", stage=self.stage, layer_path=self.appearance.identifier, enabled=False
                )
            self.assertFalse(success)
            command_error.assert_called_once()
            self.assertIn("must contain defined OmniGraph graphs", command_error.call_args.args[0])
            rollback_error.assert_not_called()
            self.assertEqual(self.root.ExportToString(), configured)
            self.assertEqual(self.stage.GetSessionLayer().ExportToString(), session_before)
        omni.kit.undo.undo()
        self.assertEqual(self.root.ExportToString(), before)
        omni.kit.undo.redo()
        self.assertEqual(self.root.ExportToString(), configured)
        self._assert_robot()
        self._assert_unsaved()

    async def test_graph_tool_containers_toggle_without_removing_robot(self) -> None:
        """Allow empty organizational parents created by the native graph tools."""
        for container_type in ("", "Xform", "Scope"):
            with self.subTest(container_type=container_type):
                self.ros.Clear()
                test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(
                    self.ros, "/Robot/Graph/ROS_JointStates"
                )
                container = self.ros.GetPrimAtPath("/Robot/Graph")
                container.specifier = Sdf.SpecifierDef
                if container_type:
                    container.typeName = container_type
                self.ros.Save()
                command = ConfigureRosLayerCommand(self.stage, str(self.ros_path))
                command.do()
                self.assertFalse(self.stage.GetPrimAtPath("/Robot/Graph"))
                SetStageVariableCommand(self.stage, "ROS", True).do()
                self.assertTrue(self.stage.GetPrimAtPath("/Robot/Graph/ROS_JointStates").IsDefined())
                self._assert_robot()
                command.undo()

    async def test_graph_containers_reject_physical_content_and_collisions(self) -> None:
        """Keep organization-container support from admitting physical or unrelated content."""
        for invalid_content in ("transform", "physics_api", "physical_collision", "unrelated_sibling"):
            with self.subTest(invalid_content=invalid_content):
                self.ros.Clear()
                path = "/Robot/base_link" if invalid_content == "physical_collision" else "/Robot/Graph"
                test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(self.ros, path + "/ROS_JointStates")
                container = self.ros.GetPrimAtPath(path)
                container.specifier = Sdf.SpecifierDef
                container.typeName = "Xform"
                if invalid_content == "transform":
                    Sdf.AttributeSpec(container, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(1)
                elif invalid_content == "physics_api":
                    container.SetInfo("apiSchemas", Sdf.TokenListOp.CreateExplicit(["PhysicsRigidBodyAPI"]))
                elif invalid_content == "unrelated_sibling":
                    sibling = Sdf.CreatePrimInLayer(self.ros, "/Robot/Unrelated")
                    sibling.specifier = Sdf.SpecifierDef
                    sibling.typeName = "Scope"
                for enabled in (False, True):
                    self._assert_rejected(self.stage, str(self.ros_path), enabled)
                    self._assert_robot()

    async def test_undo_preserves_absent_or_empty_variable_metadata(self) -> None:
        """Distinguish an absent variables field from an explicitly authored empty field."""
        for authored_empty in (False, True):
            with self.subTest(authored_empty=authored_empty):
                if authored_empty:
                    self.root.expressionVariables = {}
                else:
                    self.root.ClearExpressionVariables()
                before = self.root.ExportToString()
                command = ConfigureRosLayerCommand(self.stage, str(self.ros_path))
                command.do()
                command.undo()
                self.assertEqual(self.root.ExportToString(), before)
                self.assertEqual(self.root.HasExpressionVariables(), authored_empty)

    async def test_undo_preserves_unrelated_variables_added_after_configuration(self) -> None:
        """Remove only the ROS opinion when another edit adds unrelated variables."""
        command = ConfigureRosLayerCommand(self.stage, str(self.ros_path))
        command.do()
        self.root.expressionVariables = {**dict(self.root.expressionVariables), "LATER": "preserve"}
        command.undo()
        self.assertEqual(self.root.expressionVariables, {"OTHER": True, "COUNT": 7, "LATER": "preserve"})
        self.assertEqual(list(self.root.subLayerPaths), ["./appearance.usda"])
        self._assert_robot()
        self._assert_unsaved()

    async def test_undo_and_redo_reject_unexpected_sublayer_changes(self) -> None:
        """Refuse to overwrite sublayer edits made outside the authoring command."""
        extra = Sdf.Layer.CreateNew(str(self.folder / "extra.usda"))
        extra.Save()
        command = ConfigureRosLayerCommand(self.stage, str(self.ros_path))
        command.do()
        self.root.subLayerPaths.append("./extra.usda")
        before = self.root.ExportToString()
        with self.assertRaises((RuntimeError, ValueError)):
            command.undo()
        self.assertEqual(self.root.ExportToString(), before)
        del self.root.subLayerPaths[-1]
        command.undo()
        self.root.subLayerPaths.append("./extra.usda")
        before = self.root.ExportToString()
        with self.assertRaises((RuntimeError, ValueError)):
            command.do()
        self.assertEqual(self.root.ExportToString(), before)
        self._assert_unsaved()

    async def test_direct_sublayer_conversion_preserves_position_and_offset(self) -> None:
        """Replace an unconditional graph layer without changing its strength or timing."""
        self.root.subLayerPaths.append("./Payloads/Ros/ros.usd")
        self.root.subLayerOffsets[1] = Sdf.LayerOffset(9.0, 0.5)
        before = self.root.ExportToString()
        command = ConfigureRosLayerCommand(self.stage, str(self.ros_path), False)
        command.do()
        self.assertEqual(self.root.subLayerPaths[0], "./appearance.usda")
        self.assertTrue(Sdf.VariableExpression.IsExpression(self.root.subLayerPaths[1]))
        self.assertEqual(self.root.subLayerOffsets[1], Sdf.LayerOffset(9.0, 0.5))
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        self._assert_robot()
        command.undo()
        self.assertEqual(self.root.ExportToString(), before)
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROSGraph").IsDefined())

    async def test_saved_configuration_survives_folder_relocation(self) -> None:
        """Keep relative paths, including spaces and Unicode, portable after copying a robot."""
        path = self.ros_path.with_name("rös graph.usda")
        self.ros.Export(str(path))
        ConfigureRosLayerCommand(self.stage, str(path), True).do()
        self.root.Save()
        with tempfile.TemporaryDirectory() as relocated:
            destination = Path(relocated) / "robot_package"
            shutil.copytree(self.folder, destination)
            stage = Usd.Stage.Open(str(destination / "robot.usda"))
            self.assertFalse(stage.GetCompositionErrors())
            self.assertTrue(stage.GetPrimAtPath("/Robot/ROSGraph").IsDefined())
            self.assertIn(
                (destination / "Payloads/Ros/rös graph.usda").as_posix(),
                {layer.identifier for layer in stage.GetUsedLayers()},
            )
            SetStageVariableCommand(stage, "ROS", False).do()
            self.assertFalse(stage.GetPrimAtPath("/Robot/ROSGraph"))
            self.assertTrue(stage.GetPrimAtPath("/Robot/base_link").IsDefined())

    async def test_ros_layer_formats_compose_without_rewriting_contents(self) -> None:
        """Read text, binary, and packaged graph layers through the same conditional setup."""
        for filename, encoding in (
            ("ascii.usd", "usda"),
            ("binary.usd", "usdc"),
            ("text.usda", "usda"),
            ("crate.usdc", "usdc"),
            ("package.usdz", "usdc"),
        ):
            with self.subTest(filename=filename):
                path = self.ros_path.parent / filename
                source = path.with_name("package_root.usdc") if path.suffix == ".usdz" else path
                layer = Sdf.Layer.CreateNew(str(source), {"format": encoding})
                test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(layer, "/Robot/ROSGraph")
                layer.Save()
                if path.suffix == ".usdz":
                    self.assertTrue(UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(str(source)), str(path)))
                contents = path.read_bytes()
                command = ConfigureRosLayerCommand(self.stage, str(path))
                command.do()
                self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
                SetStageVariableCommand(self.stage, "ROS", True).do()
                self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROSGraph").IsDefined())
                self.assertEqual(path.read_bytes(), contents)
                command.undo()

    async def test_packaged_robot_roots_require_a_writable_stage(self) -> None:
        """Explain immutable package roots without attempting to rewrite their archives."""
        path = self.folder / "robot.usdz"
        self.assertTrue(UsdUtils.CreateNewUsdzPackage(Sdf.AssetPath(self.root.identifier), str(path)))
        contents = path.read_bytes()
        for identifier in (str(path), f"{path}[robot.usda]"):
            with self.subTest(identifier=identifier):
                stage = Usd.Stage.Open(identifier)
                self.assertTrue(stage.GetPrimAtPath("/Robot/base_link").IsDefined())
                reason = get_authoring_block_reason(stage)
                self.assertIn("Create a writable USD stage", reason)
                self.assertIn("references this robot", reason)
                self._assert_rejected(stage, str(self.ros_path))
                self.assertEqual(path.read_bytes(), contents)

    async def test_invalid_paths_and_empty_graph_layer_make_no_changes(self) -> None:
        """Reject missing, self-referential, and graph-free candidate layers."""
        for path in ("", str(self.folder / "missing.usd"), self.root.identifier, self.appearance.identifier):
            with self.subTest(path=path):
                self._assert_rejected(self.stage, path)

    async def test_physical_content_and_missing_graph_ancestor_are_rejected(self) -> None:
        """Reject layers that can remove physical prims or fail to attach to the robot."""
        candidate = Sdf.Layer.CreateNew(str(self.folder / "invalid.usda"))
        for content in (
            '#usda 1.0\ndef Xform "Robot"\n{\n def OmniGraph "ROSGraph" {}\n}\n',
            '#usda 1.0\nover "Robot"\n{\n def Xform "Sensor" {}\n def OmniGraph "ROSGraph" {}\n}\n',
            '#usda 1.0\nover "Missing"\n{\n def OmniGraph "ROSGraph" {}\n}\n',
            '#usda 1.0\nover "Robot"\n{\n custom double mass = 4\n def OmniGraph "ROSGraph" {}\n}\n',
        ):
            with self.subTest(content=content):
                candidate.ImportFromString(content)
                candidate.Save()
                self._assert_rejected(self.stage, candidate.identifier)

    async def test_simulation_state_outside_graphs_has_recovery_guidance_without_edits(self) -> None:
        """Recognize joint state without changing layers or command history."""
        original = self.ros.ExportToString()
        for name in (
            "state:angular:physics:position",
            "state:angular:physics:velocity",
            "state:linear:physics:position",
            "state:linear:physics:velocity",
        ):
            with self.subTest(attribute=name):
                self.ros.ImportFromString(original)
                prim = Sdf.CreatePrimInLayer(self.ros, "/Robot/base_link")
                Sdf.AttributeSpec(prim, name, Sdf.ValueTypeNames.Float).default = 1.25
                before = self._authoring_snapshot()
                reason = get_ros_layer_setup_error(self.stage, str(self.ros_path))
                self.assertIn("Did you click Play", reason)
                self.assertIn("Root Layer", reason)
                self.assertIn(name, reason)
                self.assertEqual(self._authoring_snapshot(), before)
        self._assert_unsaved()

    async def test_graph_node_state_attributes_are_not_simulation_contamination(self) -> None:
        """Limit the playback hint to robot properties outside graph nodes."""
        node = self.ros.GetPrimAtPath("/Robot/ROSGraph/Counter")
        Sdf.AttributeSpec(node, "state:angular:physics:position", Sdf.ValueTypeNames.Float).default = 1.25
        self.ros.Save()
        self.assertEqual(get_ros_layer_setup_error(self.stage, str(self.ros_path)), "")

    async def test_external_composition_arcs_are_rejected(self) -> None:
        """Keep the first authoring workflow limited to prepared graph-only layers."""
        candidate = Sdf.Layer.CreateNew(str(self.folder / "indirect.usda"))
        candidate.subLayerPaths = ["./Payloads/Ros/ros.usd"]
        candidate.Save()
        self._assert_rejected(self.stage, candidate.identifier)
        candidate.ImportFromString(
            '#usda 1.0\nover "Robot" (prepend references = @./robot.usda@)\n{\n def OmniGraph "ROSGraph" {}\n}\n'
        )
        candidate.Save()
        self._assert_rejected(self.stage, candidate.identifier)

    async def test_layer_relocations_cannot_move_physical_robot_prims(self) -> None:
        """Reject layer relocation metadata before it can move referenced robot parts."""
        model = Sdf.Layer.CreateNew(str(self.folder / "model.usda"))
        for path in ("/Robot", "/Robot/Link"):
            prim = Sdf.CreatePrimInLayer(model, path)
            prim.specifier = Sdf.SpecifierDef
            prim.typeName = "Xform"
        model.Save()
        root = Sdf.Layer.CreateNew(str(self.folder / "referenced_robot.usda"))
        robot = Sdf.CreatePrimInLayer(root, "/Robot")
        robot.specifier = Sdf.SpecifierDef
        robot.typeName = "Xform"
        robot.referenceList.prependedItems = [Sdf.Reference("./model.usda", Sdf.Path("/Robot"))]
        root.Save()
        stage = Usd.Stage.Open(root)
        self.ros.relocates = [(Sdf.Path("/Robot/Link"), Sdf.Path("/Robot/Moved"))]
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                self._assert_rejected(stage, str(self.ros_path), enabled)
                self.assertTrue(stage.GetPrimAtPath("/Robot/Link").IsDefined())
                self.assertFalse(stage.GetPrimAtPath("/Robot/Moved"))
                self.assertFalse(stage.GetCompositionErrors())

    async def test_stage_units_and_up_axis_metadata_are_rejected(self) -> None:
        """Reject stage-wide metadata that is not already authored in the robot root."""
        for field, value in (("metersPerUnit", 0.01), ("upAxis", "Y")):
            with self.subTest(field=field):
                self.ros.pseudoRoot.SetInfo(field, value)
                try:
                    self._assert_rejected(self.stage, str(self.ros_path), False)
                    self._assert_rejected(self.stage, str(self.ros_path), True)
                    self._assert_robot()
                finally:
                    self.ros.pseudoRoot.ClearInfo(field)

    async def test_layer_ui_metadata_copy_allows_configuration_and_toggle(self) -> None:
        """Accept Create Sublayer metadata while preserving root settings and physical content."""
        metadata = {
            "metersPerUnit": 0.01,
            "upAxis": "Z",
            "framesPerSecond": 60.0,
            "timeCodesPerSecond": 60.0,
            "startTimeCode": 1.0,
            "endTimeCode": 120.0,
            "colorConfiguration": Sdf.AssetPath("/tmp/ros_authoring_config.ocio"),
            "colorManagementSystem": "ocio",
            "renderSettingsPrimPath": "/Render/Settings",
        }
        for field, value in metadata.items():
            self.root.pseudoRoot.SetInfo(field, value)
        self.assertTrue(UsdUtils.CopyLayerMetadata(self.root, self.ros, True))
        self.assertFalse(self.ros.subLayerPaths)
        self.assertEqual(self.ros.expressionVariables, self.root.expressionVariables)
        self.ros.Save()
        self.disk_contents[self.ros_path] = self.ros_path.read_bytes()
        self.root.subLayerPaths.insert(0, "./Payloads/Ros/ros.usd")
        before = self.root.ExportToString()
        ros_before = self.ros.ExportToString()
        command = ConfigureRosLayerCommand(self.stage, str(self.ros_path), False)
        command.do()
        for enabled in (True, False):
            SetStageVariableCommand(self.stage, "ROS", enabled).do()
            self.assertEqual(bool(self.stage.GetPrimAtPath("/Robot/ROSGraph")), enabled)
            for field, value in metadata.items():
                self.assertEqual(self.stage.GetMetadata(field), value)
                self.assertEqual(self.root.pseudoRoot.GetInfo(field), value)
            self._assert_robot()
        command.undo()
        self.assertEqual(self.root.ExportToString(), before)
        self.assertEqual(self.ros.ExportToString(), ros_before)
        self._assert_unsaved()

    async def test_copied_ros_default_allows_reconfiguring_enabled_root(self) -> None:
        """Keep a copied ROS default subordinate to the root value on subsequent setup edits."""
        self.root.expressionVariables = {**dict(self.root.expressionVariables), "ROS": False}
        self.assertTrue(UsdUtils.CopyLayerMetadata(self.root, self.ros, True))
        self.ros.Save()
        self.disk_contents[self.ros_path] = self.ros_path.read_bytes()
        ros_before = self.ros.ExportToString()
        for enabled in (True, False, True):
            ConfigureRosLayerCommand(self.stage, str(self.ros_path), enabled).do()
            self.assertIs(self.root.expressionVariables["ROS"], enabled)
            self.assertEqual(bool(self.stage.GetPrimAtPath("/Robot/ROSGraph")), enabled)
            self._assert_robot()
        self.assertEqual(self.ros.ExportToString(), ros_before)
        self._assert_unsaved()

    async def test_differing_copied_stage_settings_and_variables_are_rejected(self) -> None:
        """Reject conflicting settings or variables introduced by a purported metadata copy."""
        for field, root_value, layer_value in (
            ("metersPerUnit", 1.0, 0.01),
            ("colorConfiguration", Sdf.AssetPath("/tmp/root.ocio"), Sdf.AssetPath("/tmp/other.ocio")),
            ("colorManagementSystem", "ocio", "other"),
            ("renderSettingsPrimPath", "/Render/Settings", "/Render/OtherSettings"),
        ):
            with self.subTest(field=field):
                self.root.pseudoRoot.SetInfo(field, root_value)
                self.ros.pseudoRoot.SetInfo(field, layer_value)
                self._assert_rejected(self.stage, str(self.ros_path))
                self.ros.pseudoRoot.ClearInfo(field)
                self.root.pseudoRoot.ClearInfo(field)
        for values in ({"OTHER": False}, {"OTHER": True, "EXTRA": True}, {"ROS": False}):
            with self.subTest(values=values):
                self.ros.expressionVariables = values
                self._assert_rejected(self.stage, str(self.ros_path))
        self.ros.ClearExpressionVariables()

    async def test_duplicate_unconditional_graph_definition_is_rejected(self) -> None:
        """Refuse a setup whose graph would remain defined with ROS disabled."""
        test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(self.root, "/Robot/ROSGraph")
        self._assert_rejected(self.stage, str(self.ros_path))

    async def test_hidden_conditional_graph_collision_is_rejected(self) -> None:
        """Reject graph ownership shared with another currently disabled ROS layer."""
        hidden = Sdf.Layer.CreateNew(str(self.folder / "hidden.usda"))
        test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(hidden, "/Robot/ROSGraph")
        hidden.Save()
        self.root.expressionVariables = {**dict(self.root.expressionVariables), "ROS": False}
        self.root.subLayerPaths.append('`if(${ROS}, "./hidden.usda")`')
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                self._assert_rejected(self.stage, str(self.ros_path), enabled)

    async def test_physical_ancestor_owned_by_conditional_ros_layer_is_rejected(self) -> None:
        """Require graph ancestors to remain defined when every ROS layer is disabled."""
        physical = Sdf.Layer.CreateNew(str(self.folder / "conditional_robot.usda"))
        ancestor = Sdf.CreatePrimInLayer(physical, "/Robot/OnlyWithRos")
        ancestor.specifier = Sdf.SpecifierDef
        ancestor.typeName = "Xform"
        physical.Save()
        self.root.expressionVariables = {**dict(self.root.expressionVariables), "ROS": True}
        self.root.subLayerPaths.append('`if(${ROS}, "./conditional_robot.usda")`')
        self.ros.Clear()
        test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(self.ros, "/Robot/OnlyWithRos/ROSGraph")
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/OnlyWithRos").IsDefined())
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                self._assert_rejected(self.stage, str(self.ros_path), enabled)

    async def test_inactive_candidate_is_rejected_even_when_defaulting_off(self) -> None:
        """Validate the enabled composition before accepting an initially disabled setup."""
        self.ros.GetPrimAtPath("/Robot/ROSGraph").active = False
        for enabled in (False, True):
            with self.subTest(enabled=enabled):
                self._assert_rejected(self.stage, str(self.ros_path), enabled)

    async def test_invalid_values_and_layer_permissions_make_no_changes(self) -> None:
        """Reject non-boolean defaults, session opinions, and non-editable roots."""
        for enabled in (1, 0, "false"):
            with self.subTest(enabled=enabled):
                self._assert_rejected(self.stage, str(self.ros_path), enabled)
        self.root.expressionVariables = {"ROS": "false", "COUNT": 7, "OTHER": True}
        self.assertTrue(get_authoring_block_reason(self.stage))
        self._assert_rejected(self.stage, str(self.ros_path))
        self.root.expressionVariables = {"COUNT": 7, "OTHER": True}
        self.stage.GetSessionLayer().expressionVariables = {"ROS": False}
        self.assertTrue(get_authoring_block_reason(self.stage))
        self._assert_rejected(self.stage, str(self.ros_path))
        self.stage.GetSessionLayer().ClearExpressionVariables()
        self.root.SetPermissionToEdit(False)
        try:
            self.assertTrue(get_authoring_block_reason(self.stage))
            self._assert_rejected(self.stage, str(self.ros_path))
        finally:
            self.root.SetPermissionToEdit(True)

    async def test_missing_and_anonymous_stages_have_actionable_block_reasons(self) -> None:
        """Require a saved destination before authoring relative graph-layer paths."""
        self.assertTrue(get_authoring_block_reason(None))
        anonymous = Usd.Stage.CreateInMemory()
        self.assertTrue(get_authoring_block_reason(anonymous))
        self._assert_rejected(anonymous, str(self.ros_path))
        self.assertEqual(get_authoring_block_reason(self.stage), "")

    async def test_dialog_handles_transient_stage_without_root_layer(self) -> None:
        """Disable authoring while stage replacement temporarily exposes no root layer."""
        stage = SimpleNamespace(GetRootLayer=lambda: None)
        context = SimpleNamespace(get_stage=lambda: stage)
        self.assertEqual(get_authoring_block_reason(stage), "Open the robot asset first.")
        dialog = self._create_dialog()
        with (
            mock.patch("omni.usd.get_context", return_value=context),
            mock.patch("omni.kit.commands.execute") as execute,
        ):
            dialog.show()
            self.assertEqual(dialog._path_model.as_string, "")
            self.assertFalse(dialog._apply_button.enabled)
            self.assertEqual(dialog._status.text, "Open the robot asset first.")
            dialog._apply()
            execute.assert_not_called()

    async def test_playing_and_paused_authoring_is_rejected_without_writes(self) -> None:
        """Block live default-stage authoring while either playing or paused."""
        await self._open_default_stage()
        try:
            app.play()
            await app.update_app_async(steps=3)
            for paused in (False, True):
                if paused:
                    app.pause()
                self.assertTrue(get_authoring_block_reason(self.stage))
                self._assert_rejected(self.stage, str(self.ros_path))
        finally:
            app.stop()

    async def test_live_authoring_undo_releases_native_graph_nodes(self) -> None:
        """Release newly attached native nodes on undo and restore them on redo."""
        await self._open_default_stage()
        success, _ = omni.kit.commands.execute(
            "ConfigureRosLayer", stage=self.stage, layer_path=str(self.ros_path), enabled=True
        )
        self.assertTrue(success)
        await app.update_app_async(steps=3)
        graph = og.get_graph_by_path("/Robot/ROSGraph")
        self.assertTrue(graph and graph.is_valid())
        self.assertEqual(len(graph.get_nodes()), 2)
        app.play()
        await app.update_app_async(steps=3)
        app.stop()
        await app.update_app_async(steps=3)
        omni.kit.undo.undo()
        await app.update_app_async(steps=3)
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        graph = og.get_graph_by_path("/Robot/ROSGraph")
        self.assertFalse(graph.get_nodes() if graph and graph.is_valid() else [])
        self._assert_robot()
        omni.kit.undo.redo()
        await app.update_app_async(steps=3)
        graph = og.get_graph_by_path("/Robot/ROSGraph")
        self.assertTrue(graph and graph.is_valid())
        self.assertEqual(len(graph.get_nodes()), 2)
        self._assert_robot()

    async def test_dialog_discovers_actual_graph_layer_and_preserves_path_on_reopen(self) -> None:
        """Select a sibling graph layer by its actual location, even when ROS is disabled."""
        graph_path = self.folder / "Payloads" / "ros.usda"
        self.ros.Export(str(graph_path))
        self.ros = Sdf.Layer.FindOrOpen(str(graph_path))
        robot_folder = self.folder / "Franka"
        robot_folder.mkdir()
        self.root.Export(str(robot_folder / "robot.usda"))
        self.root = Sdf.Layer.FindOrOpen(str(robot_folder / "robot.usda"))
        relative = "../Payloads/ros.usda"
        self.root.subLayerPaths = ["../appearance.usda", relative]
        self.root.Save()
        await self._open_default_stage()
        dialog = self._create_dialog()
        for configured in (False, True):
            if configured:
                ConfigureRosLayerCommand(self.stage, relative).do()
                self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
            before = self._authoring_snapshot()
            dialog.show()
            self.assertEqual(
                Sdf.ComputeAssetPathRelativeToLayer(self.root, dialog._path_model.as_string), self.ros.identifier
            )
            self.assertEqual(self._authoring_snapshot(), before)
            dialog._hide()

    async def test_dialog_requires_selection_when_graph_layers_are_ambiguous(self) -> None:
        """Avoid choosing an arbitrary graph layer unless it is the current authoring target."""
        await self._open_default_stage()
        other = Sdf.Layer.CreateNew(str(self.folder / "another_graph.usda"))
        test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(other, "/Robot/OtherGraph")
        other.Save()
        self.root.subLayerPaths = [*self.root.subLayerPaths, "./Payloads/Ros/ros.usd", "./another_graph.usda"]
        self.stage.SetEditTarget(self.root)
        dialog = self._create_dialog()
        before = self.root.ExportToString()
        dialog.show()
        self.assertEqual(dialog._path_model.as_string, "")
        self.assertFalse(dialog._apply_button.enabled)
        self.assertEqual(self.root.ExportToString(), before)
        dialog._hide()
        self.stage.SetEditTarget(other)
        dialog.show()
        self.assertEqual(Sdf.ComputeAssetPathRelativeToLayer(self.root, dialog._path_model.as_string), other.identifier)
        self.assertEqual(self.root.ExportToString(), before)

    async def test_dialog_picker_accepts_full_paths_and_optional_directory(self) -> None:
        """Preserve picker selections that arrive as complete paths or remote URLs."""
        await self._open_default_stage()
        dialog = self._create_dialog()
        dialog.show()
        remote = "https://example.com/Isaac/Payloads/ros.usda"
        for filename, directory, expected in (
            (str(self.ros_path), None, self.ros_path.as_posix()),
            (str(self.ros_path), str(self.folder), self.ros_path.as_posix()),
            (remote, None, remote),
            (remote, "https://example.com/other/", remote),
            ("ros.usd", str(self.ros_path.parent), self.ros_path.as_posix()),
            ("ros.usda", "https://example.com/Isaac/Payloads", remote),
            (None, None, remote),
        ):
            with self.subTest(filename=filename, directory=directory):
                dialog._on_layer_selected(filename, directory)
                self.assertEqual(dialog._path_model.as_string, expected)

    async def test_picker_accepts_registered_readable_usd_layer_formats(self) -> None:
        """Offer every USD reader registered in the running application, including packages."""
        formats = [
            extension
            for extension in Sdf.FileFormat.FindAllFileFormatExtensions()
            if Sdf.FileFormat.FormatSupportsReading(extension)
        ]
        self.assertTrue({"usd", "usda", "usdc", "usdz"}.issubset(formats))
        dialog = self._create_dialog()
        for extension in formats:
            with self.subTest(extension=extension):
                item = SimpleNamespace(path=f"https://example.com/Isaac/ros.{extension}", is_folder=False)
                self.assertTrue(dialog._filter_layer(item))
        self.assertTrue(dialog._filter_layer(None))
        self.assertTrue(dialog._filter_layer(SimpleNamespace(path="/Robots", is_folder=True)))
        item = SimpleNamespace(path="/tmp/ros.new_usd_reader", is_folder=False)
        with mock.patch("omni.usd.is_usd_readable_filetype", return_value=True) as readable:
            self.assertTrue(dialog._filter_layer(item))
            readable.assert_called_once_with(item.path)
        with mock.patch("omni.usd.is_usd_readable_filetype", return_value=False) as readable:
            self.assertFalse(dialog._filter_layer(item))
            readable.assert_called_once_with(item.path)
        dialog._picker = mock.Mock()
        dialog._picker.get_file_extension.return_value = "*.*"
        with mock.patch("omni.usd.is_usd_readable_filetype", return_value=False):
            self.assertTrue(dialog._filter_layer(item))

    async def test_dialog_requires_saving_graph_layer_before_disabling_ros(self) -> None:
        """Keep unsaved graphs loaded until saved, then restore their contents after switching."""
        await self._open_default_stage()
        path = self.folder / "Payloads" / "new_ros.usda"
        graph_layer = Sdf.Layer.CreateNew(str(path))
        graph_layer.Save()
        disk_before = path.read_bytes()
        self.root.subLayerPaths.append("./Payloads/new_ros.usda")
        self.stage.SetEditTarget(graph_layer)
        test_graph_lifecycle.TestStageVariableGraphLifecycle._write_graph(graph_layer, "/Robot/UnsavedGraph")
        self.stage.SetEditTarget(self.root)
        await app.update_app_async(steps=3)
        graph_before = graph_layer.ExportToString()
        dialog = self._create_dialog()
        dialog.show()
        root_before = self.root.ExportToString()
        undo_before = list(omni.kit.undo.get_undo_stack())
        redo_before = list(omni.kit.undo.get_redo_stack())
        with mock.patch("omni.kit.commands.execute") as execute:
            dialog._apply()
        execute.assert_not_called()
        self.assertIn("Save Layer", dialog._status.text)
        self.assertEqual(self.root.ExportToString(), root_before)
        self.assertEqual(list(omni.kit.undo.get_undo_stack()), undo_before)
        self.assertEqual(list(omni.kit.undo.get_redo_stack()), redo_before)
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/UnsavedGraph").IsDefined())
        self.assertEqual(graph_layer.ExportToString(), graph_before)
        self.assertEqual(path.read_bytes(), disk_before)
        graph_layer.Save()
        disk_before = path.read_bytes()
        self.disk_contents[path] = disk_before
        dialog._apply()
        self.assertIn("applied", dialog._message)
        self.assertIs(self.root.expressionVariables["ROS"], False)
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/UnsavedGraph"))
        await app.update_app_async(steps=3)
        graph_layer = None
        gc.collect()
        await app.update_app_async(steps=5)
        gc.collect()
        SetStageVariableCommand(self.stage, "ROS", True).do()
        await app.update_app_async(steps=3)
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/UnsavedGraph").IsDefined())
        self.assertEqual(Sdf.Layer.Find(str(path)).ExportToString(), graph_before)
        self.assertEqual(path.read_bytes(), disk_before)
        self._assert_robot()
        self._assert_unsaved()

    async def test_dialog_validation_errors_do_not_execute_commands_or_modify_layers(self) -> None:
        """Show actionable errors without writes, including state hidden behind an invalid empty prim."""
        await self._open_default_stage()
        dialog = self._create_dialog()
        dialog.show()
        original = self.ros.ExportToString()
        for case, expected in (
            ("missing", "Use Browse"),
            ("physical", "non-graph opinions"),
            ("simulation", "Did you click Play"),
        ):
            with self.subTest(case=case):
                self.ros.ImportFromString(original)
                selected = str(self.ros_path)
                if case == "missing":
                    selected = "./Missing/Ros/ros.usd"
                elif case == "physical":
                    Sdf.AttributeSpec(self.ros.GetPrimAtPath("/Robot"), "mass", Sdf.ValueTypeNames.Double).default = 4
                else:
                    Sdf.CreatePrimInLayer(self.ros, "/Robot/BeforeState")
                    prim = Sdf.CreatePrimInLayer(self.ros, "/Robot/base_link")
                    Sdf.AttributeSpec(prim, "state:angular:physics:position", Sdf.ValueTypeNames.Float).default = 1.25
                    order = []
                    self.ros.Traverse(Sdf.Path.absoluteRootPath, order.append)
                    self.assertLess(order.index(Sdf.Path("/Robot/BeforeState")), order.index(prim.path))
                dialog._path_model.set_value(selected)
                before = self._authoring_snapshot()
                with mock.patch("omni.kit.commands.execute") as execute:
                    dialog._apply()
                execute.assert_not_called()
                self.assertIn(expected, dialog._status.text)
                if case == "missing":
                    self.assertIn((self.folder / "Missing/Ros/ros.usd").as_posix(), dialog._status.text)
                if case == "physical":
                    self.assertNotIn("Did you click Play", dialog._status.text)
                self.assertEqual(self._authoring_snapshot(), before)
                self._assert_unsaved()

    async def test_dialog_without_graph_layer_does_not_invent_a_path(self) -> None:
        """Leave the field empty instead of assuming a conventional ROS file exists."""
        await self._open_default_stage()
        dialog = self._create_dialog()
        before = self.root.ExportToString()
        dialog.show()
        self.assertEqual(dialog._path_model.as_string, "")
        self.assertFalse(dialog._apply_button.enabled)
        self.assertIn("Choose", dialog._status.text)
        self.assertEqual(self.root.ExportToString(), before)

    async def test_dialog_apply_authors_setup_and_allows_existing_toggle(self) -> None:
        """Apply the visible dialog's inputs through its registered command callback."""
        await self._open_default_stage()
        dialog = self._create_dialog()
        dialog.show()
        await app.update_app_async(steps=3)
        field = ui_test.find("ROS Layer Setup//Frame/**/StringField[*].identifier=='ros_authoring_layer_path'")
        self.assertIsNotNone(field)
        field.widget.model.set_value(str(self.ros_path))
        await app.update_app_async(steps=2)
        apply = ui_test.find("ROS Layer Setup//Frame/**/Button[*].identifier=='ros_authoring_apply'")
        self.assertIsNotNone(apply)
        self.assertTrue(apply.widget.enabled)
        await apply.click()
        await app.update_app_async(steps=3)
        self.assertIs(self.root.expressionVariables["ROS"], False)
        self.assertFalse(self.stage.GetPrimAtPath("/Robot/ROSGraph"))
        status = ui_test.find("ROS Layer Setup//Frame/**/Label[*].identifier=='ros_authoring_status'")
        self.assertIn("applied", status.widget.text)
        SetStageVariableCommand(self.stage, "ROS", True).do()
        await app.update_app_async(steps=3)
        self.assertTrue(self.stage.GetPrimAtPath("/Robot/ROSGraph").IsDefined())
        self._assert_robot()
        self._assert_unsaved()

    async def test_dialog_blocks_stale_apply_after_stage_replacement(self) -> None:
        """Keep an old dialog from authoring either the old or replacement stage."""
        await self._open_default_stage()
        dialog = self._create_dialog()
        dialog.show()
        await app.update_app_async(steps=3)
        old_root = self.root.ExportToString()
        await omni.usd.get_context().new_stage_async()
        await app.update_app_async(steps=3)
        current_root = omni.usd.get_context().get_stage().GetRootLayer()
        current_before = current_root.ExportToString()
        apply = ui_test.find("ROS Layer Setup//Frame/**/Button[*].identifier=='ros_authoring_apply'")
        self.assertIsNotNone(apply)
        self.assertFalse(apply.widget.enabled)
        status = ui_test.find("ROS Layer Setup//Frame/**/Label[*].identifier=='ros_authoring_status'")
        self.assertIn("stage changed", status.widget.text)
        dialog._apply()
        self.assertEqual(self.root.ExportToString(), old_root)
        self.assertEqual(current_root.ExportToString(), current_before)
        self._assert_unsaved()
