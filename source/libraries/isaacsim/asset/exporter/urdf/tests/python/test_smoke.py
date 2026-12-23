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

"""Standalone smoke tests for the URDF exporter module."""

from __future__ import annotations

import sys
import unittest

from usd.schema.isaac import robot_schema


class TestSmoke(unittest.TestCase):
    """Import and namespace validation."""

    def test_import_public_api(self) -> None:
        """Verify URDF exporter class is importable."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter

        self.assertTrue(callable(UsdToUrdfConverter))

    def test_import_joint_reader(self) -> None:
        """Verify joint_reader functions are importable."""
        from isaacsim.asset.exporter.urdf.converter.joint_reader import (
            _read_armature,
            _read_physx_friction,
        )

        self.assertTrue(callable(_read_armature))
        self.assertTrue(callable(_read_physx_friction))

    def test_no_omni_modules(self) -> None:
        """No omni.* modules should be loaded after import."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter  # noqa: F401

        omni_mods = [m for m in sys.modules if m.startswith("omni.")]
        self.assertEqual(omni_mods, [], f"Unexpected omni modules: {omni_mods}")


class TestVariantPreprocessing(unittest.TestCase):
    """Stage preprocessing observes the requested variant composition."""

    def test_stage_preprocess_runs_with_selected_variants(self) -> None:
        """Compose and load explicit variants before invoking the stage preprocessor."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        stage.SetDefaultPrim(robot)

        variant_set = robot.GetVariantSets().AddVariantSet("Tool")
        variant_set.AddVariant("none")
        variant_set.AddVariant("gripper")
        variant_set.SetVariantSelection("gripper")
        with variant_set.GetVariantEditContext():
            stage.DefinePrim("/Robot/Gripper", "Xform")
        variant_set.ClearVariantSelection()

        session_before = stage.GetSessionLayer().ExportToString()
        load_rules_before = stage.GetLoadRules()

        def inspect_selected_stage(selected_stage: Usd.Stage) -> None:
            self.assertIs(selected_stage, stage)
            self.assertEqual(variant_set.GetVariantSelection(), "gripper")
            self.assertTrue(selected_stage.GetPrimAtPath("/Robot/Gripper").IsValid())
            raise RuntimeError("stage preprocessing complete")

        converter = UsdToUrdfConverter(stage, variant_selections={"Tool": "gripper"})
        with self.assertRaisesRegex(RuntimeError, "stage preprocessing complete"):
            converter.convert("unused.urdf", stage_preprocess=inspect_selected_stage)

        self.assertEqual(variant_set.GetVariantSelection(), "")
        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)
        self.assertEqual(stage.GetLoadRules(), load_rules_before)

    def test_stage_preprocess_uses_robot_root_when_variant_root_is_omitted(self) -> None:
        """Preserve the articulation root as the variant root for existing callers."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        world = stage.DefinePrim("/World", "Xform")
        stage.SetDefaultPrim(world)
        robot = stage.DefinePrim("/World/Robot", "Xform")
        tool = robot.GetVariantSets().AddVariantSet("Tool")
        tool.AddVariant("gripper")
        tool.AddVariant("suction")
        tool.SetVariantSelection("gripper")

        def inspect_selected_stage(_selected_stage: Usd.Stage) -> None:
            self.assertEqual(tool.GetVariantSelection(), "suction")
            raise RuntimeError("legacy variant root composed")

        converter = UsdToUrdfConverter(
            stage,
            root_prim_path="/World/Robot",
            variant_selections={"Tool": "suction"},
        )
        with self.assertRaisesRegex(RuntimeError, "legacy variant root composed"):
            converter.convert("unused.urdf", stage_preprocess=inspect_selected_stage)

        self.assertEqual(tool.GetVariantSelection(), "gripper")

    def test_stage_preprocess_uses_explicit_variant_root(self) -> None:
        """Apply variants from a prim separate from the stage default."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        default = stage.DefinePrim("/Asset", "Xform")
        stage.SetDefaultPrim(default)
        variant_root = stage.DefinePrim("/Asset/VariantRoot", "Xform")
        tool = variant_root.GetVariantSets().AddVariantSet("Tool")
        tool.AddVariant("none")
        tool.AddVariant("gripper")

        def inspect_selected_stage(_selected_stage: Usd.Stage) -> None:
            self.assertEqual(tool.GetVariantSelection(), "gripper")
            raise RuntimeError("explicit variant root composed")

        converter = UsdToUrdfConverter(
            stage,
            variant_selections={"Tool": "gripper"},
            variant_root_prim_path="/Asset/VariantRoot",
        )
        with self.assertRaisesRegex(RuntimeError, "explicit variant root composed"):
            converter.convert("unused.urdf", stage_preprocess=inspect_selected_stage)

        self.assertEqual(tool.GetVariantSelection(), "")

    def test_stage_preprocess_applies_newly_exposed_variant_set(self) -> None:
        """Apply requests exposed by explicit or fallback parent selections."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        stage.SetDefaultPrim(robot)

        configuration = robot.GetVariantSets().AddVariantSet("Configuration")
        configuration.AddVariant("none")
        configuration.AddVariant("with_tool")
        configuration.SetVariantSelection("with_tool")
        with configuration.GetVariantEditContext():
            tool = robot.GetVariantSets().AddVariantSet("Tool")
            tool.AddVariant("gripper")
            tool.AddVariant("suction")
            tool.SetVariantSelection("gripper")
            with tool.GetVariantEditContext():
                stage.DefinePrim("/Robot/Gripper", "Xform")
            tool.SetVariantSelection("suction")
            with tool.GetVariantEditContext():
                stage.DefinePrim("/Robot/Suction", "Xform")
            tool.ClearVariantSelection()
        configuration.ClearVariantSelection()

        session_before = stage.GetSessionLayer().ExportToString()
        load_rules_before = stage.GetLoadRules()

        def inspect_selected_stage(selected_stage: Usd.Stage) -> None:
            selected_robot = selected_stage.GetDefaultPrim()
            self.assertEqual(selected_robot.GetVariantSet("Configuration").GetVariantSelection(), "with_tool")
            self.assertEqual(selected_robot.GetVariantSet("Tool").GetVariantSelection(), "suction")
            self.assertTrue(selected_stage.GetPrimAtPath("/Robot/Suction").IsValid())
            self.assertFalse(selected_stage.GetPrimAtPath("/Robot/Gripper").IsValid())
            raise RuntimeError("nested variants composed")

        selections_to_test = (
            {"Tool": "suction", "Configuration": "with_tool"},
            {"Tool": "suction"},
        )
        for variant_selections in selections_to_test:
            with self.subTest(variant_selections=variant_selections):
                converter = UsdToUrdfConverter(stage, variant_selections=variant_selections)
                with self.assertRaisesRegex(RuntimeError, "nested variants composed"):
                    converter.convert("unused.urdf", stage_preprocess=inspect_selected_stage)

                self.assertEqual(configuration.GetVariantSelection(), "")
                self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)
                self.assertEqual(stage.GetLoadRules(), load_rules_before)

    def test_stage_preprocess_rejects_unresolved_variant_selection(self) -> None:
        """Fail clearly when no composition exposes an explicit request."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        stage.SetDefaultPrim(robot)
        session_before = stage.GetSessionLayer().ExportToString()
        load_rules_before = stage.GetLoadRules()

        converter = UsdToUrdfConverter(stage, variant_selections={"Tool": "suction"})
        with self.assertRaisesRegex(
            ValueError,
            r"Could not compose requested variant selection.*'Tool' = 'suction'",
        ):
            converter.convert("unused.urdf")

        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)
        self.assertEqual(stage.GetLoadRules(), load_rules_before)

    def test_stage_preprocess_loads_matching_current_variant(self) -> None:
        """Load payloads even when the explicit selection already matches."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Sdf, Usd

        payload_layer = Sdf.Layer.CreateAnonymous("robot_payload.usda")
        payload_stage = Usd.Stage.Open(payload_layer)
        payload_root = payload_stage.DefinePrim("/Payload", "Xform")
        payload_stage.SetDefaultPrim(payload_root)
        payload_stage.DefinePrim("/Payload/Link", "Xform")

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        stage.SetDefaultPrim(robot)
        mode = robot.GetVariantSets().AddVariantSet("Mode")
        mode.AddVariant("payload")
        mode.SetVariantSelection("payload")
        with mode.GetVariantEditContext():
            robot.GetPayloads().AddPayload(payload_layer.identifier, payload_root.GetPath())

        stage.Unload(robot.GetPath())
        self.assertFalse(stage.GetPrimAtPath("/Robot/Link").IsValid())
        load_rules_before = stage.GetLoadRules()

        def inspect_loaded_stage(selected_stage: Usd.Stage) -> None:
            self.assertEqual(mode.GetVariantSelection(), "payload")
            self.assertTrue(selected_stage.GetPrimAtPath("/Robot/Link").IsValid())
            raise RuntimeError("payload loaded")

        converter = UsdToUrdfConverter(stage, variant_selections={"Mode": "payload"})
        with self.assertRaisesRegex(RuntimeError, "payload loaded"):
            converter.convert("unused.urdf", stage_preprocess=inspect_loaded_stage)

        self.assertEqual(stage.GetLoadRules(), load_rules_before)
        self.assertFalse(stage.GetPrimAtPath("/Robot/Link").IsValid())

    def test_stage_preprocess_restores_session_variant_block(self) -> None:
        """Restore a session-layer variant block after an explicit override."""
        from isaacsim.asset.exporter.urdf import UsdToUrdfConverter
        from pxr import Usd

        stage = Usd.Stage.CreateInMemory()
        robot = stage.DefinePrim("/Robot", "Xform")
        stage.SetDefaultPrim(robot)
        tool = robot.GetVariantSets().AddVariantSet("Tool")
        tool.AddVariant("gripper")
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            tool.BlockVariantSelection()
        session_before = stage.GetSessionLayer().ExportToString()

        def inspect_selected_stage(_selected_stage: Usd.Stage) -> None:
            self.assertEqual(tool.GetVariantSelection(), "gripper")
            raise RuntimeError("session block overridden")

        converter = UsdToUrdfConverter(stage, variant_selections={"Tool": "gripper"})
        with self.assertRaisesRegex(RuntimeError, "session block overridden"):
            converter.convert("unused.urdf", stage_preprocess=inspect_selected_stage)

        self.assertIsNotNone(tool.HasAuthoredVariantSelection())
        self.assertEqual(tool.GetVariantSelection(), "")
        self.assertEqual(stage.GetSessionLayer().ExportToString(), session_before)


class TestJointOrientation(unittest.TestCase):
    """Joint body relationships are oriented as a URDF tree."""

    def test_reversed_usd_joint_is_oriented_from_root(self) -> None:
        """Swap authored joint bodies when ``body1`` is the tree parent."""
        from isaacsim.asset.exporter.urdf.converter.joint_reader import read_joints
        from isaacsim.asset.exporter.urdf.converter.robot_finder import find_robot
        from isaacsim.asset.exporter.urdf.converter.urdf_frames import build_urdf_frames
        from pxr import Usd, UsdGeom, UsdPhysics

        stage = Usd.Stage.CreateInMemory()
        robot = UsdGeom.Xform.Define(stage, "/Robot")
        stage.SetDefaultPrim(robot.GetPrim())

        links = {}
        for name in ("base", "knuckle", "finger"):
            link = UsdGeom.Xform.Define(stage, f"/Robot/{name}").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(link)
            links[name] = link
        UsdPhysics.ArticulationRootAPI.Apply(links["base"])

        knuckle_joint = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/knuckle_joint")
        knuckle_joint.CreateBody0Rel().SetTargets([links["base"].GetPath()])
        knuckle_joint.CreateBody1Rel().SetTargets([links["knuckle"].GetPath()])

        finger_joint = UsdPhysics.RevoluteJoint.Define(stage, "/Robot/finger_joint")
        finger_joint.CreateBody0Rel().SetTargets([links["finger"].GetPath()])
        finger_joint.CreateBody1Rel().SetTargets([links["knuckle"].GetPath()])

        description = find_robot(stage)
        finger_joint_path = str(finger_joint.GetPath())
        self.assertEqual(
            description.joint_parent_child[finger_joint_path],
            (links["knuckle"].GetPath(), links["finger"].GetPath()),
        )
        self.assertIn(finger_joint_path, description.reversed_joints)

        urdf_frames, axis_flips = build_urdf_frames(description)
        self.assertIn(str(links["finger"].GetPath()), urdf_frames)
        link_name_map = {str(link.GetPath()): link.GetName() for link in links.values()}
        joints, _ghost_links = read_joints(description, link_name_map, urdf_frames, axis_flips)
        finger_data = next(joint for joint in joints if joint.name == "finger_joint")
        self.assertEqual((finger_data.parent_link, finger_data.child_link), ("knuckle", "finger"))
        self.assertEqual(finger_data.axis, (-1.0, 0.0, 0.0))


class TestNameOverrides(unittest.TestCase):
    """Exporter naming preserves canonical precedence and legacy compatibility."""

    def test_joint_names(self) -> None:
        """Check fallback, empty and blocked canonical values, and user warnings."""
        import warnings

        from isaacsim.asset.exporter.urdf.converter.transform_utils import get_prim_name
        from pxr import Sdf, Usd

        for canonical, expected, warns in (
            (None, "legacy", True),
            ("new", "new", False),
            ("", "Joint", False),
            (Sdf.ValueBlock(), "Joint", False),
        ):
            with self.subTest(canonical=canonical):
                stage = Usd.Stage.CreateInMemory()
                prim = stage.DefinePrim("/Joint", "PhysicsRevoluteJoint")
                prim.CreateAttribute("isaac:nameOverride", Sdf.ValueTypeNames.String).Set("legacy")
                if canonical is not None:
                    prim.CreateAttribute("isaac:NameOverride", Sdf.ValueTypeNames.String).Set(canonical)
                with warnings.catch_warnings(record=True) as caught:
                    warnings.simplefilter("always")
                    self.assertEqual(get_prim_name(prim), expected)
                self.assertEqual(len(caught), int(warns))
                if warns:
                    self.assertIn("legacy support will be removed in a future version", str(caught[0].message))

    def test_link_names_and_display_name(self) -> None:
        """Link metadata is not deprecated and displayName keeps export precedence."""
        import warnings

        from isaacsim.asset.exporter.urdf.converter.transform_utils import get_prim_name
        from pxr import Sdf, Usd

        stage = Usd.Stage.CreateInMemory()
        prim = stage.DefinePrim("/Link", "Xform")
        prim.ApplyAPI(robot_schema.Classes.LINK_API.value)
        prim.ApplyAPI(robot_schema.Classes.JOINT_API.value)
        prim.CreateAttribute("isaac:nameOverride", Sdf.ValueTypeNames.String).Set("link")
        prim.CreateAttribute("isaac:NameOverride", Sdf.ValueTypeNames.String).Set("joint")
        with warnings.catch_warnings(record=True) as caught:
            warnings.simplefilter("always")
            self.assertEqual(get_prim_name(prim), "link")
        self.assertEqual(caught, [])
        prim.SetMetadata("displayName", "display")
        self.assertEqual(get_prim_name(prim), "display")


if __name__ == "__main__":
    unittest.main()
