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

"""Mapped, reversible property editing contracts (F03, F06, F08, F09, F14)."""

import unittest
from unittest.mock import patch

from isaacsim.asset.transformer.authoring import (
    EditConflictError,
    ValueEditError,
    commit_property_edit,
    get_property_edit_list_mode,
    plan_property_edit,
    read_property_edit_value,
)
from isaacsim.common.exceptions import IsaacSimException
from pxr import Sdf, Usd


class TestAuthoringEditTransaction(unittest.TestCase):
    """Author through a renamed reference without guessing the source path."""

    def setUp(self) -> None:
        """Create two occurrences of one source layer."""
        self.source = Usd.Stage.CreateInMemory("edit-source.usda")
        robot = self.source.DefinePrim("/Robot", "Xform")
        self.source.SetDefaultPrim(robot)
        robot.CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(1.0)
        robot.CreateRelationship("body").SetTargets([Sdf.Path("/Robot/Body")])
        self.source.DefinePrim("/Robot/Body", "Xform")
        self.scene = Usd.Stage.CreateInMemory("edit-scene.usda")
        for name in ("Left", "Right"):
            self.scene.DefinePrim(f"/World/{name}", "Xform").GetReferences().AddReference(
                self.source.GetRootLayer().identifier
            )
        self.layer = self.source.GetRootLayer()

    def test_inline_reader_uses_masked_local_default(self) -> None:
        """A stronger scene value never becomes the initial weak-layer edit."""
        self.scene.GetPrimAtPath("/World/Left").GetAttribute("mass").Set(9.0)
        before = self.layer.ExportToString()
        self.assertEqual(read_property_edit_value(self.scene, "/World/Left", "mass", self.layer.identifier), "1.0")
        self.assertEqual(self.layer.ExportToString(), before)

    def test_inline_reader_maps_relationship_targets_to_occurrence(self) -> None:
        """A renamed reference's local target round-trips without namespace loss."""
        text = read_property_edit_value(self.scene, "/World/Left", "body", self.layer.identifier)
        self.assertEqual(text, "['/World/Left/Body']")
        plan = plan_property_edit(self.scene, "/World/Left", "body", self.layer.identifier, text)
        self.assertEqual(plan.mapped_targets, ("/Robot/Body",))

    def test_inline_reader_preserves_nonexplicit_list_mode(self) -> None:
        """Reading a prepend opinion never converts it to explicit replacement."""
        spec = self.layer.GetRelationshipAtPath("/Robot.body")
        spec.targetPathList.ClearEdits()
        spec.targetPathList.prependedItems = [Sdf.Path("/Robot/Body")]
        self.assertEqual(
            get_property_edit_list_mode(self.scene, "/World/Left", "body", self.layer.identifier), "prepended"
        )
        with self.assertRaisesRegex(ValueEditError, "list operation"):
            read_property_edit_value(self.scene, "/World/Left", "body", self.layer.identifier)
        self.assertEqual(
            read_property_edit_value(self.scene, "/World/Left", "body", self.layer.identifier, list_mode="prepended"),
            "['/World/Left/Body']",
        )

    def test_inline_reader_rejects_protected_and_unsupported_opinions(self) -> None:
        """Blocked, sampled, missing and locked opinions do not open a default editor."""
        with self.assertRaises(IsaacSimException) as error:
            read_property_edit_value(self.scene, "/World/Left", "mass", self.layer.identifier, can_edit=lambda _: False)
        self.assertIsInstance(error.exception, EditConflictError)
        self.assertIsInstance(error.exception, RuntimeError)
        spec = self.layer.GetAttributeAtPath("/Robot.mass")
        spec.default = Sdf.ValueBlock()
        with self.assertRaises(ValueEditError):
            read_property_edit_value(self.scene, "/World/Left", "mass", self.layer.identifier)
        spec.ClearDefaultValue()
        with self.assertRaises(ValueEditError):
            read_property_edit_value(self.scene, "/World/Left", "mass", self.layer.identifier)
        spec.default = 1.0
        self.layer.SetTimeSample(spec.path, 1.0, 2.0)
        with self.assertRaises(ValueEditError):
            read_property_edit_value(self.scene, "/World/Left", "mass", self.layer.identifier)

    def test_mapped_attribute_edit_and_undo_redo(self) -> None:
        """Changing one source opinion affects both occurrences and leaves no scene orphan."""
        before_scene = self.scene.GetRootLayer().ExportToString()
        plan = plan_property_edit(self.scene, "/World/Left", "mass", self.layer.identifier, "4.0")
        self.assertEqual(plan.spec_property_path, "/Robot.mass")
        self.assertEqual(self.source.GetPrimAtPath("/Robot").GetAttribute("mass").Get(), 1.0)
        undo = commit_property_edit(self.scene, plan)
        self.assertEqual(self.scene.GetPrimAtPath("/World/Right").GetAttribute("mass").Get(), 4.0)
        self.assertEqual(self.scene.GetRootLayer().ExportToString(), before_scene)
        self.assertIsNone(self.layer.GetAttributeAtPath("/World/Left.mass"))
        undo.undo(self.layer)
        self.assertEqual(self.scene.GetPrimAtPath("/World/Left").GetAttribute("mass").Get(), 1.0)
        undo.redo(self.layer)
        self.assertEqual(self.scene.GetPrimAtPath("/World/Left").GetAttribute("mass").Get(), 4.0)

    def test_relationship_target_translation_and_mode_guard(self) -> None:
        """Translate composed targets and reject silent replacement of explicit intent."""
        with self.assertRaisesRegex(ValueEditError, "explicit target list"):
            plan_property_edit(
                self.scene,
                "/World/Left",
                "body",
                self.layer.identifier,
                "['/World/Left/Body']",
                list_mode="prepended",
            )
        plan = plan_property_edit(
            self.scene,
            "/World/Left",
            "body",
            self.layer.identifier,
            "['/World/Left/Body']",
        )
        self.assertEqual(plan.mapped_targets, ("/Robot/Body",))
        commit_property_edit(self.scene, plan)
        self.assertEqual(
            tuple(
                map(
                    str,
                    self.layer.GetRelationshipAtPath("/Robot.body").targetPathList.explicitItems,
                )
            ),
            ("/Robot/Body",),
        )
        with self.assertRaisesRegex(ValueEditError, "cannot map"):
            plan_property_edit(
                self.scene,
                "/World/Left",
                "body",
                self.layer.identifier,
                "['/World/Right/Body']",
            )

    def test_nonexplicit_list_edit_preserves_other_operations(self) -> None:
        """Editing a prepended sublist keeps an existing delete operation."""
        rel = self.layer.GetRelationshipAtPath("/Robot.body")
        rel.targetPathList.ClearEdits()
        rel.targetPathList.deletedItems = [Sdf.Path("/Robot/Old")]
        plan = plan_property_edit(
            self.scene,
            "/World/Left",
            "body",
            self.layer.identifier,
            "['/World/Left/Body']",
            list_mode="prepended",
        )
        commit_property_edit(self.scene, plan)
        self.assertEqual(tuple(map(str, rel.targetPathList.deletedItems)), ("/Robot/Old",))
        self.assertEqual(tuple(map(str, rel.targetPathList.prependedItems)), ("/Robot/Body",))

    def test_stale_or_protected_destination_never_mutates(self) -> None:
        """Recheck host policy and composition changes after the edit preview."""
        before = self.layer.ExportToString()
        with self.assertRaises(EditConflictError):
            plan_property_edit(
                self.scene,
                "/World/Left",
                "mass",
                self.layer.identifier,
                "2",
                can_edit=lambda _: False,
            )
        self.assertEqual(self.layer.ExportToString(), before)
        plan = plan_property_edit(self.scene, "/World/Left", "mass", self.layer.identifier, "2")
        self.scene.DefinePrim("/World/New", "Xform")
        with self.assertRaisesRegex(EditConflictError, "changed since preview"):
            commit_property_edit(self.scene, plan)
        self.assertEqual(self.layer.ExportToString(), before)
        plan = plan_property_edit(self.scene, "/World/Left", "mass", self.layer.identifier, "2")
        with self.assertRaisesRegex(EditConflictError, "no longer editable"):
            commit_property_edit(self.scene, plan, can_edit=lambda _: False)
        self.assertEqual(self.layer.ExportToString(), before)

    def test_failed_new_spec_write_restores_layer_snapshot(self) -> None:
        """A failure after creating an opinion restores its property and ancestors."""
        plan = plan_property_edit(self.scene, "/World/Left", "visibility", self.layer.identifier, "invisible")
        before = self.layer.ExportToString()
        make_spec = Sdf.AttributeSpec

        def create_then_fail(*args: object, **kwargs: object) -> Sdf.AttributeSpec:
            make_spec(*args, **kwargs)
            raise RuntimeError("injected failure after spec creation")

        with patch(
            "isaacsim.asset.transformer.authoring.edit_transaction.Sdf.AttributeSpec",
            side_effect=create_then_fail,
        ):
            with self.assertRaisesRegex(RuntimeError, "injected failure"):
                commit_property_edit(self.scene, plan)
        self.assertEqual(self.layer.ExportToString(), before)
        self.assertIsNone(self.layer.GetAttributeAtPath("/Robot.visibility"))

    def test_missing_scene_ancestors_are_created_and_undone(self) -> None:
        """A mapped local override can create its missing prim and property specs."""
        scene_layer = self.scene.GetRootLayer()
        before = scene_layer.ExportToString()
        self.assertIsNone(scene_layer.GetPrimAtPath("/World/Left/Body"))
        plan = plan_property_edit(
            self.scene,
            "/World/Left/Body",
            "visibility",
            scene_layer.identifier,
            "invisible",
        )
        self.assertEqual(plan.spec_property_path, "/World/Left/Body.visibility")
        undo = commit_property_edit(self.scene, plan)
        self.assertIsNotNone(scene_layer.GetAttributeAtPath("/World/Left/Body.visibility"))
        undo.undo(scene_layer)
        self.assertEqual(scene_layer.ExportToString(), before)
        self.assertIsNone(scene_layer.GetPrimAtPath("/World/Left/Body"))

    def test_missing_nonlocal_child_spec_uses_ancestor_mapping(self) -> None:
        """A referenced sublayer with no child spec maps through its active root."""
        shared = Sdf.Layer.CreateAnonymous("missing-child-shared.usda")
        Sdf.CreatePrimInLayer(shared, "/Robot")
        self.layer.subLayerPaths.append(shared.identifier)
        before = shared.ExportToString()
        plan = plan_property_edit(self.scene, "/World/Left/Body", "visibility", shared.identifier, "invisible")
        self.assertEqual(plan.spec_property_path, "/Robot/Body.visibility")
        undo = commit_property_edit(self.scene, plan)
        self.assertIsNotNone(shared.GetAttributeAtPath("/Robot/Body.visibility"))
        undo.undo(shared)
        self.assertEqual(shared.ExportToString(), before)
        self.assertIsNone(shared.GetPrimAtPath("/Robot/Body"))

    def test_variant_target_translation_and_protected_undo(self) -> None:
        """Explicit variant site resolves targets without authoring variant tokens in a list."""
        source = Usd.Stage.CreateInMemory("variant-edit-source.usda")
        robot = source.DefinePrim("/Robot", "Xform")
        source.SetDefaultPrim(robot)
        variants = robot.GetVariantSets().AddVariantSet("physics")
        variants.AddVariant("rigid")
        variants.SetVariantSelection("rigid")
        with variants.GetVariantEditContext():
            source.DefinePrim("/Robot/Body", "Xform")
            source.GetPrimAtPath("/Robot").CreateRelationship("body").SetTargets([Sdf.Path("/Robot/Body")])
        scene = Usd.Stage.CreateInMemory("variant-edit-scene.usda")
        scene.DefinePrim("/World/A", "Xform").GetReferences().AddReference(source.GetRootLayer().identifier)
        with self.assertRaisesRegex(EditConflictError, "found 2"):
            plan_property_edit(
                scene,
                "/World/A",
                "body",
                source.GetRootLayer().identifier,
                "['/World/A/Body']",
            )
        plan = plan_property_edit(
            scene,
            "/World/A",
            "body",
            source.GetRootLayer().identifier,
            "['/World/A/Body']",
            target_spec_prim_path="/Robot{physics=rigid}",
        )
        self.assertEqual(plan.mapped_targets, ("/Robot/Body",))
        undo = commit_property_edit(scene, plan)
        self.assertEqual(
            tuple(
                map(
                    str,
                    source.GetRootLayer().GetRelationshipAtPath(plan.spec_property_path).targetPathList.explicitItems,
                )
            ),
            ("/Robot/Body",),
        )
        with self.assertRaisesRegex(EditConflictError, "not editable"):
            undo.undo(source.GetRootLayer(), can_edit=lambda _: False)
        undo.undo(source.GetRootLayer(), can_edit=lambda _: True)

    def test_undo_rejects_later_edits(self) -> None:
        """A guarded undo cannot erase unrelated work added after the commit."""
        plan = plan_property_edit(self.scene, "/World/Left", "mass", self.layer.identifier, "2")
        undo = commit_property_edit(self.scene, plan)
        self.source.DefinePrim("/Robot/Other", "Xform")
        with self.assertRaisesRegex(EditConflictError, "changed since this edit"):
            undo.undo(self.layer)
        self.assertTrue(self.source.GetPrimAtPath("/Robot/Other"))


if __name__ == "__main__":
    unittest.main()
