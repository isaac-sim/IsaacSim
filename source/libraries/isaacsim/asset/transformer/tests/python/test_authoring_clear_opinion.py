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

"""Exact mapped Clear Opinion with weaker-value exposure and guarded undo."""

import unittest
from unittest.mock import patch

from isaacsim.asset.transformer.authoring import (
    EditConflictError,
    ValueEditError,
    commit_clear_property_opinion,
    plan_clear_property_opinion,
)
from pxr import Sdf, Usd


class TestClearOpinion(unittest.TestCase):
    """Delete only the clicked property spec from the exact local layer site."""

    def setUp(self) -> None:
        """Create a referenced weak source and stronger scene occurrence."""
        self.source = Usd.Stage.CreateInMemory("clear-source.usda")
        robot = self.source.DefinePrim("/Robot", "Xform")
        self.source.SetDefaultPrim(robot)
        robot.CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(2.0)
        robot.CreateRelationship("body").SetTargets([Sdf.Path("/Robot/Body")])
        self.source.DefinePrim("/Robot/Body", "Xform")
        self.scene = Usd.Stage.CreateInMemory("clear-scene.usda")
        prim = self.scene.DefinePrim("/World/Left", "Xform")
        prim.GetReferences().AddReference(self.source.GetRootLayer().identifier)
        self.layer = self.scene.GetRootLayer()
        self.prim = self.scene.GetPrimAtPath("/World/Left")

    def test_attribute_spec_deletion_exposes_weaker_value_and_removes_metadata_and_connection(self) -> None:
        """Delete a local spec with values, connection and metadata; keep siblings."""
        attribute = self.prim.GetAttribute("mass")
        attribute.Set(5.0)
        attribute.Set(6.0, 1.0)
        attribute.AddConnection(Sdf.Path("/World/Left/Body.mass"))
        spec = self.layer.GetAttributeAtPath("/World/Left.mass")
        spec.documentation = "keep this metadata"
        self.prim.CreateAttribute("other", Sdf.ValueTypeNames.Float).Set(11.0)
        before = self.layer.ExportToString()
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        self.assertIn("default", plan.authored_fields)
        self.assertIn("timeSamples", plan.authored_fields)
        self.assertIn("connectionPaths", plan.authored_fields)
        self.assertEqual(plan.spec_property_path, "/World/Left.mass")
        undo = commit_clear_property_opinion(self.scene, plan)
        self.assertIsNone(self.layer.GetAttributeAtPath("/World/Left.mass"))
        self.assertEqual(self.layer.GetAttributeAtPath("/World/Left.other").default, 11.0)
        self.assertEqual(attribute.Get(), 2.0)
        undo.undo(self.layer)
        self.assertEqual(self.layer.ExportToString(), before)
        undo.redo(self.layer)
        self.assertIsNone(self.layer.GetAttributeAtPath("/World/Left.mass"))

    def test_value_block_clear_reveals_weaker_default(self) -> None:
        """A local block is an authored value opinion and can be removed."""
        attribute = self.prim.GetAttribute("mass")
        attribute.Block()
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        self.assertIn("default", plan.authored_fields)
        commit_clear_property_opinion(self.scene, plan)
        self.assertEqual(attribute.Get(), 2.0)
        self.assertIsNone(self.layer.GetAttributeAtPath("/World/Left.mass"))

    def test_relationship_spec_deletion_removes_all_listops_and_metadata(self) -> None:
        """Deleting a local relationship spec reveals the weaker target opinion."""
        rel = self.prim.GetRelationship("body")
        rel.SetTargets([Sdf.Path("/World/Left")])
        spec = self.layer.GetRelationshipAtPath("/World/Left.body")
        spec.documentation = "target note"
        spec.targetPathList.ClearEdits()
        spec.targetPathList.prependedItems = [Sdf.Path("/World/Left")]
        spec.targetPathList.deletedItems = [Sdf.Path("/World/Left/Body")]
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "body", self.layer.identifier)
        self.assertIn("targetPaths", plan.authored_fields)
        undo = commit_clear_property_opinion(self.scene, plan)
        self.assertIsNone(self.layer.GetRelationshipAtPath("/World/Left.body"))
        self.assertEqual(tuple(map(str, rel.GetTargets())), ("/World/Left/Body",))
        undo.undo(self.layer)
        self.assertTrue(self.layer.GetRelationshipAtPath("/World/Left.body").HasInfo("targetPaths"))

    def test_missing_local_spec_rejects_but_metadata_only_spec_can_delete(self) -> None:
        """Absent local specs reject; metadata-only local specs can be removed."""
        with self.assertRaisesRegex(ValueEditError, "no matching property opinion"):
            plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        attribute = self.prim.GetAttribute("mass")
        attribute.Set(5.0)
        spec = self.layer.GetAttributeAtPath("/World/Left.mass")
        spec.ClearDefaultValue()
        spec.documentation = "metadata only"
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        self.assertIn("documentation", plan.authored_fields)
        commit_clear_property_opinion(self.scene, plan)
        self.assertIsNone(self.layer.GetAttributeAtPath("/World/Left.mass"))
        self.assertEqual(attribute.Get(), 2.0)

    def test_silent_property_removal_failure_is_detected_and_rolled_back(self) -> None:
        """A backend no-op during spec deletion never reports success."""
        attribute = self.prim.GetAttribute("mass")
        attribute.Set(5.0)
        attribute.Set(6.0, 1.0)
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        before = self.layer.ExportToString()
        with patch.object(Sdf.PrimSpec, "RemoveProperty", return_value=None):
            with self.assertRaisesRegex(EditConflictError, "did not delete completely"):
                commit_clear_property_opinion(self.scene, plan)
        self.assertEqual(self.layer.ExportToString(), before)

    def test_stale_mapping_permission_and_injected_failure_restore(self) -> None:
        """Commit rechecks context and policy; a failed deletion rolls back."""
        attribute = self.prim.GetAttribute("mass")
        attribute.Set(5.0)
        attribute.Set(6.0, 1.0)
        before = self.layer.ExportToString()
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        with self.assertRaisesRegex(EditConflictError, "no longer editable"):
            commit_clear_property_opinion(self.scene, plan, can_edit=lambda _: False)
        self.assertEqual(self.layer.ExportToString(), before)
        self.scene.DefinePrim("/World/Other", "Xform")
        with self.assertRaisesRegex(EditConflictError, "changed since preview"):
            commit_clear_property_opinion(self.scene, plan)
        self.assertEqual(self.layer.GetAttributeAtPath("/World/Left.mass").default, 5.0)
        plan = plan_clear_property_opinion(self.scene, "/World/Left", "mass", self.layer.identifier)
        before = self.layer.ExportToString()
        with patch.object(Sdf.PrimSpec, "RemoveProperty", side_effect=RuntimeError("injected delete failure")):
            with self.assertRaisesRegex(RuntimeError, "injected delete failure"):
                commit_clear_property_opinion(self.scene, plan)
        self.assertEqual(self.layer.ExportToString(), before)


if __name__ == "__main__":
    unittest.main()
