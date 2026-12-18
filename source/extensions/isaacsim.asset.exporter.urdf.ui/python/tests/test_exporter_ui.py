# SPDX-FileCopyrightText: Copyright (c) 2025-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Verify URDF exporter UI registration and dialog behavior.

Cover option defaults, value updates, package-name sanitization, and delegated robot export.
"""

from __future__ import annotations

import gc
import os
import tempfile
import xml.etree.ElementTree as ET
from unittest import mock

import omni.kit.app
import omni.kit.ui_test as ui_test
import omni.usd
from isaacsim.asset.exporter.urdf.ui.impl import extension as urdf_ui_ext
from isaacsim.asset.exporter.urdf.ui.impl.option_widget import OptionWidget
from isaacsim.core.experimental.utils import stage as stage_utils
from isaacsim.storage.native import get_assets_root_path
from isaacsim.test.utils import MenuUITestCase
from pxr import Gf, Usd, UsdGeom, UsdPhysics


class TestExporterUI(MenuUITestCase):
    """Test URDF exporter UI menu integration, dialog lifecycle, and widget interactions."""

    async def setUp(self) -> None:
        """Prepare the Exporter UI test fixture."""
        await super().setUp()
        self._tmpdir = tempfile.mkdtemp(prefix="urdf_export_ui_test_")

    async def tearDown(self) -> None:
        """Clean up the Exporter UI test fixture."""
        while omni.usd.get_context().get_stage_loading_status()[2] > 0:
            await omni.kit.app.get_app().next_update_async()
        await omni.kit.app.get_app().next_update_async()
        self._stage = None
        gc.collect()
        await super().tearDown()

    # ------------------------------------------------------------------
    # Extension lifecycle
    # ------------------------------------------------------------------

    async def test_extension_instance(self) -> None:
        """Verify the extension singleton is available after startup."""
        instance = urdf_ui_ext.get_instance()
        self.assertIsNotNone(instance)
        self.assertIsInstance(instance, urdf_ui_ext.Extension)

    async def test_file_menu_item_registered(self) -> None:
        """Verify 'URDF Exporter' appears in the File menu."""
        menu_widget = await self.menu_click_with_retry("File/URDF Exporter", window_name="Export As ...")
        self.assertIsNotNone(menu_widget, "Export dialog did not open from File menu")

    # ------------------------------------------------------------------
    # Export dialog open / close
    # ------------------------------------------------------------------

    async def test_show_export_dialog(self) -> None:
        """Opening the dialog via the menu should create the Export As window."""
        await self.menu_click_with_retry("File/URDF Exporter", window_name="Export As ...")
        await self.wait_n_frames(5)

        export_window = ui_test.find("Export As ...")
        self.assertIsNotNone(export_window, "Export As ... window not found")

    async def test_hide_export_dialog(self) -> None:
        """Calling _hide_dialog should close the export window."""
        instance = urdf_ui_ext.get_instance()
        instance._show_dialog()
        await self.wait_n_frames(5)

        instance._hide_dialog()
        await self.wait_n_frames(5)

        export_window = ui_test.find("Export As ...")
        self.assertIsNone(export_window, "Export window should be hidden after _hide_dialog")

    # ------------------------------------------------------------------
    # OptionWidget defaults and property accessors
    # ------------------------------------------------------------------

    async def test_option_widget_defaults(self) -> None:
        """Verify OptionWidget initial property values."""
        w = OptionWidget()
        self.assertFalse(w.make_urdf_1_0_compatible)
        self.assertEqual(w.mesh_dir_name, "meshes")
        self.assertEqual(w.mesh_path_prefix, "./")
        self.assertIsNone(w.root_prim_path)
        self.assertIsNone(w.variant_root_prim_path)
        self.assertFalse(w.visualize_collision_meshes)
        self.assertEqual(w.package_name, "")
        self.assertTrue(w.use_physx_inertia)
        self.assertFalse(w.export_duplicate_ghost_links)
        self.assertEqual(w.variant_selections, {})

    async def test_option_widget_mesh_dir_fallback(self) -> None:
        """mesh_dir_name should fall back to 'meshes' when internal value is empty."""
        w = OptionWidget()
        w._mesh_dir = ""
        self.assertEqual(w.mesh_dir_name, "meshes")
        w._mesh_dir = None
        self.assertEqual(w.mesh_dir_name, "meshes")

    async def test_option_widget_value_change(self) -> None:
        """_on_value_changed should update the corresponding private attribute."""
        w = OptionWidget()
        w._on_value_changed("make_urdf_1_0_compatible", True)
        self.assertTrue(w.make_urdf_1_0_compatible)

        w._on_value_changed("root", "/World/robot")
        self.assertEqual(w.root_prim_path, "/World/robot")

        w._on_value_changed("variant_root", "/World/variants")
        self.assertEqual(w.variant_root_prim_path, "/World/variants")

        w._on_value_changed("mesh_dir", "custom_meshes")
        self.assertEqual(w.mesh_dir_name, "custom_meshes")

        w._on_value_changed("visualize_collision_meshes", True)
        self.assertTrue(w.visualize_collision_meshes)

        w._on_value_changed("export_duplicate_ghost_links", True)
        self.assertTrue(w.export_duplicate_ghost_links)

        w._on_variant_selection_changed("Physics", "Newton")
        w._on_variant_selection_changed("EndEffector", "gripper")
        self.assertEqual(w.variant_selections, {"Physics": "Newton", "EndEffector": "gripper"})

        w._on_variant_selection_changed("Physics", "Current Stage")
        self.assertEqual(w.variant_selections, {"EndEffector": "gripper"})

    async def test_unchanged_default_variant_root_preserves_variant_selections(self) -> None:
        """Do not clear dropdown selections for a repeated empty variant-root callback."""
        widget = OptionWidget()
        widget._on_variant_selection_changed("Gripper", "Robotiq_2F_140")

        widget._on_variant_root_changed("")

        self.assertEqual(widget.variant_selections, {"Gripper": "Robotiq_2F_140"})

        widget._on_variant_root_changed("/World/Robot")
        self.assertEqual(widget.variant_selections, {})

    async def test_export_root_change_preserves_variant_selections(self) -> None:
        """Keep variant selections when only the articulation root changes."""
        widget = OptionWidget()
        widget._on_variant_selection_changed("Gripper", "Robotiq_2F_140")

        widget._on_root_changed("/World/Robot")

        self.assertEqual(widget.variant_selections, {"Gripper": "Robotiq_2F_140"})

    async def test_option_widget_lists_all_variant_sets(self) -> None:
        """List every variant set and its available selections."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        root = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(root.GetPrim())
        physics = root.GetPrim().GetVariantSets().AddVariantSet("Physics")
        for name in ("None", "Newton", "PhysX"):
            physics.AddVariant(name)
        end_effector = root.GetPrim().GetVariantSets().AddVariantSet("EndEffector")
        for name in ("gripper", "suction"):
            end_effector.AddVariant(name)

        available = OptionWidget()._get_available_variant_sets()

        self.assertEqual(set(available["Physics"]), {"None", "Newton", "PhysX"})
        self.assertEqual(set(available["EndEffector"]), {"gripper", "suction"})

    async def test_option_widget_uses_explicit_variant_root(self) -> None:
        """Discover variant sets on a prim separate from the stage default."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        default = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(default.GetPrim())
        variant_root = UsdGeom.Xform.Define(stage, "/World/VariantRoot")
        tool = variant_root.GetPrim().GetVariantSets().AddVariantSet("Tool")
        tool.AddVariant("gripper")

        widget = OptionWidget()
        widget._on_variant_root_changed("/World/VariantRoot")

        self.assertEqual(widget._get_available_variant_sets(), {"Tool": ["gripper"]})

    async def test_variant_selection_exposes_nested_variant_sets_without_changing_stage(self) -> None:
        """Refresh controls from requested parent variants while preserving the active stage."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        root = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(root.GetPrim())

        configuration = root.GetPrim().GetVariantSets().AddVariantSet("Configuration")
        configuration.AddVariant("none")
        configuration.AddVariant("with_tool")
        configuration.SetVariantSelection("with_tool")
        with configuration.GetVariantEditContext():
            tool = root.GetPrim().GetVariantSets().AddVariantSet("Tool")
            tool.AddVariant("gripper")
            tool.AddVariant("suction")
        configuration.SetVariantSelection("none")

        session_before = stage.GetSessionLayer().ExportToString()
        widget = OptionWidget()
        widget._variant_frame = mock.Mock()

        self.assertNotIn("Tool", widget._get_available_variant_sets())

        widget._on_variant_selection_changed("Configuration", "with_tool")

        widget._variant_frame.rebuild.assert_called_once()
        available = widget._get_available_variant_sets()
        self.assertEqual(set(available["Tool"]), {"gripper", "suction"})

        widget._on_variant_selection_changed("Tool", "suction")

        self.assertEqual(
            widget.variant_selections,
            {"Configuration": "with_tool", "Tool": "suction"},
        )
        self.assertIn("Tool", widget._get_available_variant_sets())

        dropdowns: dict[str, mock.Mock] = {}

        def create_dropdown(**kwargs: object) -> mock.Mock:
            dropdown = mock.Mock()
            dropdowns[str(kwargs["label"])] = dropdown
            return dropdown

        with (
            mock.patch(
                "isaacsim.asset.exporter.urdf.ui.impl.option_widget.DropDown",
                side_effect=create_dropdown,
            ),
            mock.patch("isaacsim.asset.exporter.urdf.ui.impl.option_widget.ui.VStack"),
        ):
            widget._build_variant_dropdowns()

        dropdowns["Configuration Variant"].set_selection.assert_called_once_with("with_tool")
        dropdowns["Tool Variant"].set_selection.assert_called_once_with("suction")
        self.assertEqual(configuration.GetVariantSelection(), "none")
        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)

    async def test_option_widget_cleanup(self) -> None:
        """cleanup() should reset mutable state."""
        w = OptionWidget()
        w._on_value_changed("make_urdf_1_0_compatible", True)
        w._on_value_changed("root", "/World/robot")
        w._on_value_changed("variant_root", "/World/variants")
        w._on_value_changed("mesh_dir", "custom")
        w._on_value_changed("visualize_collision_meshes", True)
        w._on_value_changed("export_duplicate_ghost_links", True)
        w._on_variant_selection_changed("EndEffector", "gripper")

        w.cleanup()
        self.assertFalse(w.make_urdf_1_0_compatible)
        self.assertEqual(w.mesh_dir_name, "meshes")
        self.assertEqual(w.mesh_path_prefix, "")
        self.assertIsNone(w.root_prim_path)
        self.assertIsNone(w.variant_root_prim_path)
        self.assertFalse(w.visualize_collision_meshes)
        self.assertFalse(w.export_duplicate_ghost_links)
        self.assertEqual(w.variant_selections, {})

    # ------------------------------------------------------------------
    # Export options panel rendering
    # ------------------------------------------------------------------

    async def test_export_options_panel_renders(self) -> None:
        """Export options panel should contain expected widgets after dialog opens."""
        await self.menu_click_with_retry("File/URDF Exporter", window_name="Export As ...")
        await self.wait_n_frames(10)

        urdf_1_0_compatible = ui_test.find("Export As ...//Frame/**/Label[*].text=='Make URDF 1.0 Compatible'")
        mesh_folder = ui_test.find("Export As ...//Frame/**/Label[*].text=='Mesh Folder Name'")
        root_prim = ui_test.find("Export As ...//Frame/**/Label[*].text=='Root Prim Path'")
        variant_root_prim = ui_test.find("Export As ...//Frame/**/Label[*].text=='Variant Root Prim Path'")
        vis_collision = ui_test.find("Export As ...//Frame/**/Label[*].text=='Visualize Collisions'")
        duplicate_ghost_links = ui_test.find("Export As ...//Frame/**/Label[*].text=='Export Duplicate Ghost Links'")
        variant_sets = ui_test.find("Export As ...//Frame/**/Label[*].text=='Variant Sets'")

        self.assertIsNotNone(urdf_1_0_compatible, "Make URDF 1.0 Compatible label not found")
        self.assertIsNotNone(mesh_folder, "Mesh Folder Name label not found")
        self.assertIsNotNone(root_prim, "Root Prim Path label not found")
        self.assertIsNotNone(variant_root_prim, "Variant Root Prim Path label not found")
        self.assertIsNotNone(vis_collision, "Visualize Collisions label not found")
        self.assertIsNotNone(duplicate_ghost_links, "Export Duplicate Ghost Links label not found")
        self.assertIsNotNone(variant_sets, "Variant Sets label not found")

    async def test_export_options_panel_renders_all_variant_sets(self) -> None:
        """Render one dropdown for every variant set on the default prim."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        root = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(root.GetPrim())
        for set_name, variants in {
            "Physics": ("Newton", "PhysX"),
            "Collider": ("convexHull", "sdf"),
            "EndEffector": ("gripper", "suction"),
        }.items():
            variant_set = root.GetPrim().GetVariantSets().AddVariantSet(set_name)
            for variant in variants:
                variant_set.AddVariant(variant)

        await self.menu_click_with_retry("File/URDF Exporter", window_name="Export As ...")
        await self.wait_n_frames(5)

        for set_name in ("Physics", "Collider", "EndEffector"):
            label = ui_test.find(f"Export As ...//Frame/**/Label[*].text=='{set_name} Variant'")
            self.assertIsNotNone(label, f"{set_name} Variant label not found")

    # ------------------------------------------------------------------
    # Package name sanitization (logic in UrdfExporterDelegate._do_export)
    # ------------------------------------------------------------------

    async def test_package_name_sanitization(self) -> None:
        """Verify package:// prefix sanitization follows expected rules."""
        import re

        cases = [
            ("My-Robot", "my_robot"),
            ("  UPPER  ", "upper"),
            ("a", "a_pkg"),
            ("robot 2.0!!", "robot_2_0"),
            ("___test___", "test"),
            ("a-b--c", "a_b_c"),
        ]
        for raw, expected in cases:
            sanitized = re.sub(r"[^a-z0-9_]", "_", raw.lower())
            sanitized = re.sub(r"_+", "_", sanitized).strip("_")
            if len(sanitized) < 2:
                sanitized += "_pkg"
            self.assertEqual(
                sanitized,
                expected,
                f"Sanitization of {raw!r}: got {sanitized!r}, expected {expected!r}",
            )

    # ------------------------------------------------------------------
    # End-to-end export through the delegate (headless, no UI interaction)
    # ------------------------------------------------------------------

    async def test_delegate_passes_explicit_variant_selection(self) -> None:
        """Pass the selected Physics variant to the converter."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        root = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(root.GetPrim())

        delegate = urdf_ui_ext.UrdfExporterDelegate()
        delegate._option_widget._use_physx_inertia = False
        delegate._option_widget._make_urdf_1_0_compatible = True
        delegate._option_widget._variant_root = "/World"
        delegate._option_widget._variant_selections = {
            "Physics": "Newton",
            "EndEffector": "gripper",
        }

        with mock.patch.object(urdf_ui_ext, "UsdToUrdfConverter") as converter_class:
            result = delegate._do_export(self._tmpdir, "variant")

        self.assertTrue(result)
        self.assertEqual(
            converter_class.call_args.kwargs["variant_selections"],
            {"Physics": "Newton", "EndEffector": "gripper"},
        )
        self.assertEqual(converter_class.call_args.kwargs["urdf_version"], "1.0")
        self.assertEqual(converter_class.call_args.kwargs["variant_root_prim_path"], "/World")
        converter_class.return_value.convert.assert_called_once_with(
            os.path.join(self._tmpdir, "variant.urdf"), stage_preprocess=None
        )
        delegate.cleanup()

    async def test_delegate_resolves_default_variant_root_independently(self) -> None:
        """Pass the stage default as the variant root when exporting a nested robot."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())
        UsdGeom.Xform.Define(stage, "/World/Robot")

        delegate = urdf_ui_ext.UrdfExporterDelegate()
        delegate._option_widget._use_physx_inertia = False
        delegate._option_widget._root = "/World/Robot"

        with mock.patch.object(urdf_ui_ext, "UsdToUrdfConverter") as converter_class:
            result = delegate._do_export(self._tmpdir, "variant")

        self.assertTrue(result)
        self.assertEqual(converter_class.call_args.kwargs["root_prim_path"], "/World/Robot")
        self.assertEqual(converter_class.call_args.kwargs["variant_root_prim_path"], "/World")
        delegate.cleanup()

    async def test_delegate_resolves_variants_before_physx_inertia(self) -> None:
        """Keep explicit variants composed while PhysX inertia is written and exported."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)

        robot = UsdGeom.Xform.Define(stage, "/Robot")
        stage.SetDefaultPrim(robot.GetPrim())
        UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())

        base = UsdGeom.Xform.Define(stage, "/Robot/base_link")
        UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
        base_mass = UsdPhysics.MassAPI.Apply(base.GetPrim())
        base_mass.GetMassAttr().Set(1.0)
        base_mass.GetCenterOfMassAttr().Set(Gf.Vec3f(0.0))
        base_mass.GetDiagonalInertiaAttr().Set(Gf.Vec3f(0.1))
        base_mass.GetPrincipalAxesAttr().Set(Gf.Quatf(1.0))

        world_joint = UsdPhysics.FixedJoint.Define(stage, "/Robot/world_joint")
        world_joint.CreateBody1Rel().SetTargets([base.GetPath()])

        variant_set = robot.GetPrim().GetVariantSets().AddVariantSet("Tool")
        variant_set.AddVariant("none")
        variant_set.AddVariant("gripper")
        variant_set.SetVariantSelection("gripper")
        with variant_set.GetVariantEditContext():
            gripper = UsdGeom.Xform.Define(stage, "/Robot/gripper_link")
            UsdPhysics.RigidBodyAPI.Apply(gripper.GetPrim())
            UsdPhysics.MassAPI.Apply(gripper.GetPrim())

            gripper_joint = UsdPhysics.FixedJoint.Define(stage, "/Robot/gripper_joint")
            gripper_joint.CreateBody0Rel().SetTargets([base.GetPath()])
            gripper_joint.CreateBody1Rel().SetTargets([gripper.GetPath()])
        variant_set.SetVariantSelection("none")

        session_sublayers = list(stage.GetSessionLayer().subLayerPaths)
        selections_during_inertia: list[str] = []

        def write_selected_inertia(selected_stage: Usd.Stage) -> None:
            selections_during_inertia.append(variant_set.GetVariantSelection())
            gripper_prim = selected_stage.GetPrimAtPath("/Robot/gripper_link")
            self.assertTrue(gripper_prim.IsValid())
            mass_api = UsdPhysics.MassAPI(gripper_prim)
            mass_api.GetMassAttr().Set(2.0)
            mass_api.GetCenterOfMassAttr().Set(Gf.Vec3f(0.0))
            mass_api.GetDiagonalInertiaAttr().Set(Gf.Vec3f(0.2, 0.3, 0.4))
            mass_api.GetPrincipalAxesAttr().Set(Gf.Quatf(1.0))

        delegate = urdf_ui_ext.UrdfExporterDelegate()
        delegate._option_widget._root = "/Robot"
        delegate._option_widget._use_physx_inertia = True
        delegate._option_widget._variant_selections = {"Tool": "gripper"}
        try:
            with mock.patch.object(urdf_ui_ext, "_write_physx_inertia", side_effect=write_selected_inertia):
                result = delegate._do_export(self._tmpdir, "variant_inertia")
        finally:
            delegate.cleanup()

        self.assertTrue(result)
        self.assertEqual(selections_during_inertia, ["gripper"])
        self.assertEqual(variant_set.GetVariantSelection(), "none")
        self.assertEqual(list(stage.GetSessionLayer().subLayerPaths), session_sublayers)

        root = ET.parse(os.path.join(self._tmpdir, "variant_inertia.urdf")).getroot()
        inertia = root.find("./link[@name='gripper_link']/inertial/inertia")
        self.assertIsNotNone(inertia)
        self.assertAlmostEqual(float(inertia.get("ixx")), 0.2)
        self.assertAlmostEqual(float(inertia.get("iyy")), 0.3)
        self.assertAlmostEqual(float(inertia.get("izz")), 0.4)

    async def test_delegate_export_ur10e(self) -> None:
        """UrdfExporterDelegate._do_export should produce a valid URDF for the UR10e robot."""
        assets_root = get_assets_root_path()
        if not assets_root:
            self.skipTest("Assets root not available")
            return

        robot_usd = f"{assets_root}/Isaac/Robots_Multiphysics/UniversalRobots/ur10e/ur10e.usda"
        await stage_utils.open_stage_async(robot_usd)
        stage = stage_utils.get_current_stage()
        if stage is None:
            self.skipTest("Could not open UR10e asset")
            return

        await self.wait_n_frames(5)

        delegate = urdf_ui_ext.UrdfExporterDelegate()
        delegate._option_widget._use_physx_inertia = False
        delegate._option_widget._make_urdf_1_0_compatible = True

        result = delegate._do_export(self._tmpdir, "ur10e")

        self.assertTrue(result, "Export returned False")

        urdf_path = os.path.join(self._tmpdir, "ur10e.urdf")
        self.assertTrue(os.path.exists(urdf_path), f"URDF file not created at {urdf_path}")
        self.assertGreater(os.path.getsize(urdf_path), 0, "URDF file is empty")
        self.assertEqual(ET.parse(urdf_path).getroot().get("version"), "1.0")

        delegate.cleanup()

    async def test_delegate_export_ur10e_with_robotiq_gripper(self) -> None:
        """Export links composed by the selected UR10e Gripper variant."""
        assets_root = get_assets_root_path()
        if not assets_root:
            self.skipTest("Assets root not available")
            return

        robot_usd = f"{assets_root}/Isaac/Robots_Multiphysics/UniversalRobots/ur10e/ur10e.usda"
        await stage_utils.open_stage_async(robot_usd)
        stage = stage_utils.get_current_stage()
        if stage is None:
            self.skipTest("Could not open UR10e asset")
            return

        gripper_variants = stage.GetDefaultPrim().GetVariantSet("Gripper")
        if "Robotiq_2F_140" not in gripper_variants.GetVariantNames():
            self.skipTest("UR10e asset does not provide the Robotiq_2F_140 variant")
            return
        original_selection = gripper_variants.GetVariantSelection()
        original_load_rules = stage.GetLoadRules()

        delegate = urdf_ui_ext.UrdfExporterDelegate()
        delegate._option_widget._use_physx_inertia = False
        delegate._option_widget._variant_selections = {"Gripper": "Robotiq_2F_140"}
        try:
            result = delegate._do_export(self._tmpdir, "ur10e_robotiq")
        finally:
            delegate.cleanup()

        self.assertTrue(result, "Export returned False")
        root = ET.parse(os.path.join(self._tmpdir, "ur10e_robotiq.urdf")).getroot()
        link_names = {link.get("name") for link in root.findall("link")}
        self.assertIn("robotiq_base_link", link_names)
        self.assertIn("left_outer_knuckle", link_names)
        self.assertEqual(gripper_variants.GetVariantSelection(), original_selection)
        self.assertEqual(stage.GetLoadRules(), original_load_rules)

    async def test_delegate_export_uses_physx_inertia(self) -> None:
        """Verify PhysX-computed inertia remains composed until the converter reads it."""
        await omni.usd.get_context().new_stage_async()
        stage = omni.usd.get_context().get_stage()

        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        world = UsdGeom.Xform.Define(stage, "/World")
        stage.SetDefaultPrim(world.GetPrim())

        robot = UsdGeom.Xform.Define(stage, "/World/Robot")
        UsdPhysics.ArticulationRootAPI.Apply(robot.GetPrim())

        def make_link(path: str, x: float) -> Usd.Prim:
            """Create a rigid link with cube collision geometry."""
            link = UsdGeom.Xform.Define(stage, path)
            link.AddTranslateOp().Set(Gf.Vec3d(x, 0.0, 0.0))
            UsdPhysics.RigidBodyAPI.Apply(link.GetPrim())

            collider = UsdGeom.Cube.Define(stage, f"{path}/geom")
            collider.GetSizeAttr().Set(0.2)
            UsdPhysics.CollisionAPI.Apply(collider.GetPrim())
            return link.GetPrim()

        base = make_link("/World/Robot/base_link", 0.0)
        moving = make_link("/World/Robot/link_1", 0.5)
        mass_api = UsdPhysics.MassAPI.Apply(moving)
        mass_api.GetMassAttr().Set(3.0)
        self.assertFalse(mass_api.GetDiagonalInertiaAttr().HasAuthoredValue())

        joint = UsdPhysics.RevoluteJoint.Define(stage, "/World/Robot/joint_1")
        joint.CreateBody0Rel().SetTargets([base.GetPath()])
        joint.CreateBody1Rel().SetTargets([moving.GetPath()])
        joint.CreateAxisAttr().Set("Z")

        await self.wait_n_frames(10)

        session_sublayers = list(stage.GetSessionLayer().subLayerPaths)
        edit_target = stage.GetEditTarget()
        delegate = urdf_ui_ext.UrdfExporterDelegate()
        delegate._option_widget._use_physx_inertia = True
        delegate._option_widget._root = "/World/Robot"

        try:
            result = delegate._do_export(self._tmpdir, "physx_inertia")
        finally:
            delegate.cleanup()

        self.assertTrue(result, "Export returned False")
        self.assertEqual(list(stage.GetSessionLayer().subLayerPaths), session_sublayers)
        self.assertEqual(stage.GetEditTarget(), edit_target)

        urdf_path = os.path.join(self._tmpdir, "physx_inertia.urdf")
        inertia = ET.parse(urdf_path).find("./link[@name='link_1']/inertial/inertia")
        self.assertIsNotNone(inertia, "link_1 has no <inertia> element")

        diagonal = tuple(float(inertia.get(name, "0")) for name in ("ixx", "iyy", "izz"))
        self.assertTrue(all(value > 0.0 for value in diagonal), f"Expected positive PhysX inertia, got {diagonal}")
