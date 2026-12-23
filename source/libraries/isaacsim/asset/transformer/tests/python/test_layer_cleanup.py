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

"""Conservative routed-layer cleanup regressions using plain USD."""

import unittest

from isaacsim.asset.transformer.authoring.layer_cleanup import remove_empty_overrides
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


class TestLayerCleanup(unittest.TestCase):
    """Preserve authored scene and physics opinions during scaffolding cleanup."""

    def test_remove_empty_chains_inside_and_outside_default_prim(self) -> None:
        """Remove empty chains while retaining the default prim anchor."""
        layer = Sdf.Layer.CreateAnonymous()
        layer.defaultPrim = "Root"
        Sdf.CreatePrimInLayer(layer, "/Root/SectionTools/Section_Tool_Object")
        Sdf.CreatePrimInLayer(layer, "/DistantLight")
        self.assertEqual(remove_empty_overrides(layer), 3)
        self.assertIsNotNone(layer.GetPrimAtPath("/Root"))
        self.assertIsNone(layer.GetPrimAtPath("/Root/SectionTools"))
        self.assertIsNone(layer.GetPrimAtPath("/DistantLight"))
        self.assertEqual(remove_empty_overrides(layer), 0)

    def test_preserve_meaningful_opinions_and_ancestors(self) -> None:
        """Keep all authored opinions and the ancestors carrying them."""
        layer = Sdf.Layer.CreateAnonymous()
        definition = Sdf.CreatePrimInLayer(layer, "/Definition")
        definition.specifier = Sdf.SpecifierDef
        typed = Sdf.CreatePrimInLayer(layer, "/Typed")
        typed.typeName = "Xform"
        metadata = Sdf.CreatePrimInLayer(layer, "/Metadata")
        metadata.SetInfo("active", False)
        listed = Sdf.CreatePrimInLayer(layer, "/EmptyList")
        listed.SetInfo("references", Sdf.ReferenceListOp.CreateExplicit([]))
        property_prim = Sdf.CreatePrimInLayer(layer, "/Parent/Property")
        Sdf.AttributeSpec(property_prim, "declared", Sdf.ValueTypeNames.Float)
        arc = Sdf.CreatePrimInLayer(layer, "/Arc")
        arc.referenceList.prependedItems = [Sdf.Reference("other.usda")]
        variant_prim = Sdf.CreatePrimInLayer(layer, "/Variant")
        variants = Sdf.VariantSetSpec(variant_prim, "choice")
        Sdf.VariantSpec(variants, "empty")
        before = layer.ExportToString()
        self.assertEqual(remove_empty_overrides(layer), 0)
        self.assertEqual(layer.ExportToString(), before)

    def test_cleanup_preserves_fixed_leaf_inferred_mass_and_authored_density(self) -> None:
        """Preserve fixed-leaf bodies, parent mass, collider density and joint targets."""
        stage = Usd.Stage.CreateInMemory()
        root = UsdGeom.Xform.Define(stage, "/Robot").GetPrim()
        stage.SetDefaultPrim(root)
        parent = UsdGeom.Xform.Define(stage, "/Robot/shank").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(parent)
        UsdPhysics.MassAPI.Apply(parent).CreateMassAttr(3.0)
        leaf = UsdGeom.Xform.Define(stage, "/Robot/foot").GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(leaf)
        collision = UsdGeom.Cube.Define(stage, "/Robot/foot/collision").GetPrim()
        UsdPhysics.CollisionAPI.Apply(collision)
        UsdPhysics.MassAPI.Apply(collision).CreateDensityAttr(450.0)
        joint = UsdPhysics.FixedJoint.Define(stage, "/Robot/fixed")
        joint.CreateBody0Rel().SetTargets([parent.GetPath()])
        joint.CreateBody1Rel().SetTargets([leaf.GetPath()])
        before = stage.GetRootLayer().ExportToString()
        self.assertEqual(remove_empty_overrides(stage.GetRootLayer()), 0)
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)
        self.assertTrue(leaf.HasAPI(UsdPhysics.RigidBodyAPI))
        self.assertFalse(leaf.HasAPI(UsdPhysics.MassAPI))
        self.assertEqual(UsdPhysics.MassAPI(collision).GetDensityAttr().Get(), 450.0)
        self.assertEqual(UsdPhysics.MassAPI(parent).GetMassAttr().Get(), 3.0)

    def test_prune_variant_children_preserving_variant_declaration(self) -> None:
        """Remove empty variant children while preserving the variant declaration."""
        layer = Sdf.Layer.CreateAnonymous()
        root = Sdf.CreatePrimInLayer(layer, "/Root")
        variants = Sdf.VariantSetSpec(root, "choice")
        variant = Sdf.VariantSpec(variants, "empty")
        Sdf.PrimSpec(variant.primSpec, "Empty", Sdf.SpecifierOver)
        self.assertEqual(remove_empty_overrides(layer), 1)
        self.assertIsNotNone(layer.GetPrimAtPath("/Root"))
        self.assertIn("choice", root.variantSets)
        self.assertIn("empty", variants.variants)
