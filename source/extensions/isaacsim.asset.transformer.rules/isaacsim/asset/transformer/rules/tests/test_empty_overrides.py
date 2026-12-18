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

"""Plain-USD regressions for emitted override scaffolding and source physics."""

import tempfile
from pathlib import Path

import omni.kit.test
from isaacsim.asset.transformer.rules.core.properties import PropertyRoutingRule
from isaacsim.asset.transformer.rules.core.schemas import SchemaRoutingRule
from isaacsim.asset.transformer.rules.structure.variants import VariantRoutingRule
from pxr import Sdf, Usd, UsdGeom, UsdPhysics


class TestEmptyOverrides(omni.kit.test.AsyncTestCase):
    """Exercise actual routing save paths without launching a simulator."""

    def test_variant_outputs_prune_empty_overs_for_delta_and_external_sources(self) -> None:
        """Prune empty payload scaffolding in both variant output branches."""
        for external_source in (False, True):
            with self.subTest(external_source=external_source), tempfile.TemporaryDirectory() as tmp:
                stage = Usd.Stage.CreateInMemory()
                root = UsdGeom.Xform.Define(stage, "/Root").GetPrim()
                stage.SetDefaultPrim(root)
                variant_set = root.GetVariantSets().AddVariantSet("Physics")
                variant_set.AddVariant("physx")
                variant_set.SetVariantSelection("physx")
                with variant_set.GetVariantEditContext():
                    stage.OverridePrim("/Root/SectionTools/Section_Tool_Object")
                    stage.OverridePrim("/Root/Useful").SetCustomDataByKey("keep", 1)
                root_spec = stage.GetRootLayer().GetPrimAtPath("/Root")
                variants = root_spec.variantSets["Physics"]
                if external_source:
                    external = Sdf.Layer.CreateNew(str(Path(tmp) / "external.usda"))
                    external.defaultPrim = "Root"
                    Sdf.CreatePrimInLayer(external, "/Root").specifier = Sdf.SpecifierDef
                    Sdf.CreatePrimInLayer(external, "/DistantLight")
                    Sdf.CreatePrimInLayer(external, "/Root/SectionTools/Section_Tool_Object")
                    external.Save()
                    variants.variants["physx"].primSpec.payloadList.prependedItems = [Sdf.Payload(external.identifier)]
                rule = VariantRoutingRule(stage, tmp, "", {"params": {}})
                result = rule._process_variant(
                    variants,
                    "physx",
                    str(Path(tmp) / "output"),
                    stage.GetRootLayer(),
                    "/Root",
                    {},
                    {},
                    collect_dependencies=False,
                )
                output = Sdf.Layer.FindOrOpen(result)
                self.assertIsNone(output.GetPrimAtPath("/DistantLight"))
                self.assertIsNone(output.GetPrimAtPath("/Root/SectionTools"))
                self.assertEqual(output.GetPrimAtPath("/Root/Useful").customData["keep"], 1)
                self.assertIsNotNone(output.GetPrimAtPath("/Root"))

    def test_schema_and_property_routing_prune_scaffolding_preserving_source_mass(self) -> None:
        """Keep source physics while pruning residue from schema and property routing."""
        with tempfile.TemporaryDirectory() as tmp:
            stage = Usd.Stage.CreateNew(str(Path(tmp) / "source.usda"))
            root = UsdGeom.Xform.Define(stage, "/Root").GetPrim()
            stage.SetDefaultPrim(root)
            parent = UsdGeom.Xform.Define(stage, "/Root/shank").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(parent)
            UsdPhysics.MassAPI.Apply(parent).CreateMassAttr(3.0)
            leaf = UsdGeom.Cube.Define(stage, "/Root/foot").GetPrim()
            UsdPhysics.RigidBodyAPI.Apply(leaf)
            UsdPhysics.CollisionAPI.Apply(leaf)
            joint = UsdPhysics.FixedJoint.Define(stage, "/Root/fixed")
            joint.CreateBody0Rel().SetTargets([parent.GetPath()])
            joint.CreateBody1Rel().SetTargets([leaf.GetPath()])
            stage.GetRootLayer().Save()
            output_path = Path(tmp) / "payloads/Physics/physics.usda"
            output_path.parent.mkdir(parents=True)
            output = Sdf.Layer.CreateNew(str(output_path))
            output.defaultPrim = "Root"
            Sdf.CreatePrimInLayer(output, "/DistantLight")
            Sdf.CreatePrimInLayer(output, "/Root/SectionTools/Section_Tool_Object")
            output.Save()
            rule = SchemaRoutingRule(
                stage, tmp, "payloads/Physics", {"params": {"schemas": ["Physics.*"], "stage_name": "physics.usda"}}
            )
            rule.process_rule()
            self.assertIsNone(output.GetPrimAtPath("/DistantLight"))
            self.assertIsNone(output.GetPrimAtPath("/Root/SectionTools"))
            composed = Usd.Stage.Open(output)
            composed.GetRootLayer().subLayerPaths.append(stage.GetRootLayer().identifier)
            body = composed.GetPrimAtPath("/Root/foot")
            self.assertTrue(body.HasAPI(UsdPhysics.RigidBodyAPI))
            self.assertFalse(body.HasAPI(UsdPhysics.MassAPI))
            self.assertEqual(UsdPhysics.MassAPI(composed.GetPrimAtPath("/Root/shank")).GetMassAttr().Get(), 3.0)
            self.assertEqual(
                UsdPhysics.FixedJoint(composed.GetPrimAtPath("/Root/fixed")).GetBody1Rel().GetTargets(),
                [Sdf.Path("/Root/foot")],
            )
            base = Usd.Stage.CreateInMemory()
            base.DefinePrim("/Root/Temporary/Property", "Xform")
            stage.GetRootLayer().subLayerPaths.append(base.GetRootLayer().identifier)
            source_prim = stage.OverridePrim("/Root/Temporary/Property")
            source_prim.CreateAttribute("route:value", Sdf.ValueTypeNames.Float).Set(1.0)
            property_rule = PropertyRoutingRule(
                stage,
                tmp,
                "payloads/Physics",
                {"params": {"properties": ["route:.*"], "stage_name": "properties.usda"}},
            )
            property_rule.process_rule()
            self.assertIsNone(stage.GetRootLayer().GetPrimAtPath("/Root/Temporary"))
            property_output = Sdf.Layer.FindOrOpen(str(output_path.parent / "properties.usda"))
            self.assertIsNotNone(property_output.GetPropertyAtPath("/Root/Temporary/Property.route:value"))
