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

"""Pre-edit effective-value guards for translated duplicate USD defaults."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.transformer.authoring import targeted_save
from isaacsim.asset.transformer.authoring.targeted_save import AuthoringBaseline, collect_authored_deltas
from pxr import Gf, Sdf, Usd, UsdGeom


class TestSemanticNoOps(unittest.TestCase):
    """Only proven duplicate newly authored defaults disappear from Review Save."""

    def setUp(self) -> None:
        """Build a persisted root that references a weaker xform layer."""
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        root = Path(self.directory.name)
        base = Usd.Stage.CreateNew(str(root / "base.usda"))
        base_prim = UsdGeom.Xform.Define(base, "/Robot")
        self.base_scale = base_prim.AddScaleOp()
        self.base_scale.Set(Gf.Vec3f(2, 2, 2))
        base_prim.GetPrim().CreateAttribute("test:value", Sdf.ValueTypeNames.Int).Set(1)
        base.SetDefaultPrim(base_prim.GetPrim())
        base.GetRootLayer().Save()
        self.base = base
        self.stage = Usd.Stage.CreateNew(str(root / "root.usda"))
        prim = self.stage.DefinePrim("/Robot", "Xform")
        prim.GetReferences().AddReference("base.usda")
        self.stage.SetDefaultPrim(prim)
        self.stage.GetRootLayer().Save()
        self.prim = prim
        self.baseline = AuthoringBaseline.capture(self.stage)

    def _attribute_rows(self) -> list:
        """Return grouped attribute review units from the original baseline.

        Returns:
            Grouped changed attribute units.
        """
        return [d for d in collect_authored_deltas(self.stage, self.baseline) if d.field == "attributeSpec"]

    def test_copied_scale_and_order_are_not_review_rows(self) -> None:
        """Copied xform defaults resolve identically through the weaker reference."""
        scale = self.prim.GetAttribute("xformOp:scale")
        order = self.prim.GetAttribute("xformOpOrder")
        scale.Set(scale.Get())
        order.Set(order.Get())
        with patch.object(targeted_save, "_clone", wraps=targeted_save._clone) as clone:
            self.assertEqual(self._attribute_rows(), [])
        self.assertLessEqual(clone.call_count, 1)
        self.assertTrue(self.stage.GetRootLayer().dirty)

    def test_inherited_child_new_over_scaffold_is_not_topology_change(self) -> None:
        """A new property over on a referenced child can still be a no-op."""
        child = UsdGeom.Xform.Define(self.base, "/Robot/Body")
        child.AddScaleOp().Set(Gf.Vec3f(3, 3, 3))
        self.base.GetRootLayer().Save()
        self.baseline = AuthoringBaseline.capture(self.stage)
        inherited = self.stage.GetPrimAtPath("/Robot/Body")
        inherited.GetAttribute("xformOp:scale").Set(Gf.Vec3f(3, 3, 3))
        self.assertIsNotNone(self.stage.GetRootLayer().GetPrimAtPath("/Robot/Body"))
        self.assertNotIn("/Robot/Body.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_unchanged_dirty_session_layer_allows_noop_proof(self) -> None:
        """Kit-like dirty anonymous session state need not block a copied default."""
        session = self.stage.GetSessionLayer()
        Sdf.CreatePrimInLayer(session, "/SessionOnly")
        self.baseline = AuthoringBaseline.capture(self.stage)
        self.assertNotIn(session.identifier, dict(self.baseline.verified_clean_tokens))
        self.prim.GetAttribute("xformOp:scale").Set(Gf.Vec3f(2, 2, 2))
        self.assertNotIn("/Robot.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_changed_session_layer_keeps_new_default_reviewable(self) -> None:
        """An anonymous session mutation invalidates the effective-value proof."""
        session = self.stage.GetSessionLayer()
        Sdf.CreatePrimInLayer(session, "/SessionOnly")
        self.baseline = AuthoringBaseline.capture(self.stage)
        Sdf.CreatePrimInLayer(session, "/LaterSessionEdit")
        self.prim.GetAttribute("xformOp:scale").Set(Gf.Vec3f(2, 2, 2))
        self.assertIn("/Robot.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_new_source_default_reverted_to_baseline_effective_value(self) -> None:
        """Edit then restore of an inherited value leaves no Review Save unit."""
        scale = self.prim.GetAttribute("xformOp:scale")
        scale.Set(Gf.Vec3f(9, 9, 9))
        scale.Set(Gf.Vec3f(2, 2, 2))
        self.assertNotIn("/Robot.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_existing_source_default_round_trip_is_not_a_delta(self) -> None:
        """An authored source value restored to its exact before-image is absent."""
        scale = self.prim.GetAttribute("xformOp:scale")
        scale.Set(Gf.Vec3f(4, 4, 4))
        self.stage.GetRootLayer().Save()
        self.baseline = AuthoringBaseline.capture(self.stage)
        scale.Set(Gf.Vec3f(5, 5, 5))
        scale.Set(Gf.Vec3f(4, 4, 4))
        scale.SetDisplayName("Restored scale")
        self.assertNotIn("/Robot.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_changed_existing_source_default_is_reviewed(self) -> None:
        """A source default changed to match a weaker value remains actionable."""
        value = self.prim.GetAttribute("test:value")
        value.Set(5)
        self.stage.GetRootLayer().Save()
        self.baseline = AuthoringBaseline.capture(self.stage)
        value.Set(1)
        self.assertEqual([d.spec_path for d in self._attribute_rows()], ["/Robot.test:value"])

    def test_changed_weak_layer_prevents_suppression(self) -> None:
        """A dirty weaker layer cannot supply a trusted pre-edit value."""
        self.base_scale.Set(Gf.Vec3f(3, 3, 3))
        self.prim.GetAttribute("xformOp:scale").Set(Gf.Vec3f(2, 2, 2))
        self.assertIn("/Robot.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_variant_or_reference_topology_change_prevents_suppression(self) -> None:
        """A changed composition arc keeps copied defaults visible."""
        self.prim.GetVariantSets().AddVariantSet("Test").AddVariant("A")
        self.prim.GetAttribute("xformOp:scale").Set(Gf.Vec3f(2, 2, 2))
        self.assertEqual([d.spec_path for d in self._attribute_rows()], ["/Robot.xformOp:scale"])

    def test_repeated_reference_mapping_keeps_source_default_visible(self) -> None:
        """One source opinion mapped to two composed prims is not suppressed."""
        base_prim = UsdGeom.Xform.Define(self.base, "/Part")
        self.base.SetDefaultPrim(base_prim.GetPrim())
        self.base.GetRootLayer().Save()
        other = self.stage.DefinePrim("/Other", "Xform")
        other.GetReferences().AddReference("base.usda", "/Part")
        self.prim.GetReferences().ClearReferences()
        self.prim.GetReferences().AddReference("base.usda", "/Part")
        self.stage.GetRootLayer().Save()
        self.baseline = AuthoringBaseline.capture(self.stage)
        visibility = base_prim.GetPrim().GetAttribute("visibility")
        visibility.Set(visibility.Get())
        self.assertIn("/Part.visibility", [d.spec_path for d in self._attribute_rows()])

    def test_weaker_samples_prevent_default_suppression(self) -> None:
        """A matching default cannot hide a pre-edit animated opinion."""
        self.base_scale.Set(Gf.Vec3f(4, 4, 4), Usd.TimeCode(1))
        self.base.GetRootLayer().Save()
        self.baseline = AuthoringBaseline.capture(self.stage)
        self.prim.GetAttribute("xformOp:scale").Set(Gf.Vec3f(2, 2, 2))
        self.assertIn("/Robot.xformOp:scale", [d.spec_path for d in self._attribute_rows()])

    def test_value_block_and_samples_remain_reviewed(self) -> None:
        """Blocks and animation samples are meaningful data operations."""
        scale = self.prim.GetAttribute("xformOp:scale")
        scale.Set(Sdf.ValueBlock())
        self.assertEqual([d.spec_path for d in self._attribute_rows()], ["/Robot.xformOp:scale"])
        scale.Clear()
        scale.Set(Gf.Vec3f(2, 2, 2), Usd.TimeCode(1))
        self.assertTrue(any(d.spec_path == "/Robot.xformOp:scale" for d in self._attribute_rows()))


if __name__ == "__main__":
    unittest.main()
