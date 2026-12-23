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

"""Portable authoring inspection contracts over real USD composition."""

import builtins
import os
import subprocess
import sys
import unittest
from dataclasses import FrozenInstanceError
from unittest import mock

from isaacsim.asset.transformer.authoring import inspect_prim, inspect_property, map_occurrence_to_layer
from pxr import Sdf, Usd, Vt


class TestAuthoringInspection(unittest.TestCase):
    """Inspect two occurrences of one source without depending on a Kit stage context."""

    def setUp(self) -> None:
        """Build a source layer with attribute and relationship opinions."""
        self.source = Usd.Stage.CreateInMemory("authoring-source.usda")
        robot = self.source.DefinePrim("/Robot", "Xform")
        self.source.SetDefaultPrim(robot)
        robot.CreateAttribute("mass", Sdf.ValueTypeNames.Float, custom=True).Set(3.0)
        robot.CreateRelationship("subject", custom=True).SetTargets([Sdf.Path("/Robot/Body")])
        self.source.DefinePrim("/Robot/Body", "Xform")
        self.scene = Usd.Stage.CreateInMemory("authoring-scene.usda")
        for name in ("Left", "Right"):
            self.scene.DefinePrim(f"/World/{name}", "Xform").GetReferences().AddReference(
                self.source.GetRootLayer().identifier
            )

    def test_occurrences_map_to_same_source_spec(self) -> None:
        """Keep each composed path while mapping both occurrences to ``/Robot``."""
        layer_id = self.source.GetRootLayer().identifier
        left = map_occurrence_to_layer(self.scene, "/World/Left", layer_id)
        right = map_occurrence_to_layer(self.scene, "/World/Right", layer_id)
        self.assertEqual(tuple(site.spec_path for site in left), ("/Robot",))
        self.assertEqual(tuple(site.spec_path for site in right), ("/Robot",))
        self.assertEqual(left[0].composed_path, "/World/Left")
        self.assertEqual(right[0].composed_path, "/World/Right")
        self.assertIn("Reference", left[0].arc_type)
        self.assertEqual(map_occurrence_to_layer(self.scene, "/World/Left/Body", layer_id)[0].spec_path, "/Robot/Body")
        with self.assertRaises(FrozenInstanceError):
            left[0].spec_path = "/Changed"

    def test_prim_and_property_inspection_preserve_authored_paths(self) -> None:
        """Include schema properties, composed values, and source-layer opinions."""
        prim = inspect_prim(self.scene, "/World/Left")
        self.assertIn("mass", prim.properties)
        self.assertIn("visibility", prim.properties)
        self.assertEqual(prim.type_name, "Xform")
        mass = inspect_property(self.scene, "/World/Left", "mass")
        self.assertEqual((mass.kind, mass.value_text, mass.value_source), ("attribute", "3.0", "custom"))
        self.assertEqual(mass.opinions[0].spec_path, "/Robot.mass")
        self.assertEqual(mass.opinions[0].layer_identifier, self.source.GetRootLayer().identifier)
        self.assertTrue(mass.opinions[0].strongest)
        subject = inspect_property(self.scene, "/World/Left", "subject")
        self.assertEqual(subject.kind, "relationship")
        self.assertEqual(subject.opinions[0].spec_path, "/Robot.subject")
        self.assertEqual(subject.value_text, repr(["/World/Left/Body"]))
        self.assertEqual(subject.connections_or_targets, ("/World/Left/Body",))

    def test_large_values_and_path_lists_have_bounded_display_text(self) -> None:
        """Rows summarize large USD values without formatting the full array."""
        stage = Usd.Stage.CreateInMemory("authoring-large-inspection.usda")
        robot = stage.DefinePrim("/Robot", "Xform")
        points = Vt.Vec3fArray([(1, 2, 3)] * 200000)
        robot.CreateAttribute("points", Sdf.ValueTypeNames.Point3fArray).Set(points)
        robot.CreateAttribute("label", Sdf.ValueTypeNames.String).Set("x" * 100000)
        robot.CreateAttribute("small", Sdf.ValueTypeNames.IntArray).Set(Vt.IntArray([1, 2, 3]))
        target_paths = [Sdf.Path(f"/Robot/Target{index}") for index in range(40)]
        robot.CreateRelationship("targets").SetTargets(target_paths)
        robot.CreateRelationship("longTargets").SetTargets(
            [Sdf.Path(f"/Robot/{'Long' * 50}{index}") for index in range(3)]
        )
        original_repr = builtins.repr

        def guarded_repr(value: object) -> str:
            """Reject a full repr of the deliberately large array.

            Args:
                value: Value passed to inspection's formatter.

            Returns:
                Normal repr for bounded values.
            """
            if isinstance(value, Vt.Vec3fArray) and len(value) > 8:
                raise AssertionError("Full large-array repr reached display path")
            return original_repr(value)

        before = stage.GetRootLayer().ExportToString()
        with mock.patch("isaacsim.asset.transformer.authoring.inspection.repr", guarded_repr, create=True):
            large = inspect_property(stage, "/Robot", "points")
            label = inspect_property(stage, "/Robot", "label")
            small = inspect_property(stage, "/Robot", "small")
            targets = inspect_property(stage, "/Robot", "targets")
            long_targets = inspect_property(stage, "/Robot", "longTargets")
        self.assertIn("Vec3fArray(200000 items", large.value_text)
        self.assertLess(len(large.value_text), 240)
        self.assertLess(len(large.opinions[0].value_text), 240)
        self.assertIn("100000 characters", label.value_text)
        self.assertLess(len(label.value_text), 150)
        self.assertEqual(small.value_text, repr(Vt.IntArray([1, 2, 3])))
        self.assertIn("40 items", targets.value_text)
        self.assertLess(len(targets.value_text), 240)
        self.assertEqual(len(targets.connections_or_targets), 40)
        self.assertLess(len(targets.opinions[0].value_text), 240)
        self.assertLess(len(long_targets.value_text), 240)
        self.assertLess(len(long_targets.opinions[0].value_text), 240)
        self.assertEqual(stage.GetRootLayer().ExportToString(), before)

    def test_missing_paths_fail_explicitly(self) -> None:
        """Do not infer selection from a host or accept an unrelated layer."""
        with self.assertRaisesRegex(ValueError, "absolute prim path"):
            inspect_prim(self.scene, "World/Left")
        with self.assertRaisesRegex(ValueError, "Prim does not exist"):
            inspect_prim(self.scene, "/World/Missing")
        with self.assertRaisesRegex(ValueError, "Property does not exist"):
            inspect_property(self.scene, "/World/Left", "missing")
        self.assertEqual(map_occurrence_to_layer(self.scene, "/World/Left", "unrelated"), ())

    def test_variant_site_keeps_authored_variant_path(self) -> None:
        """Map a composed child through a selected variant to its authored site."""
        stage = Usd.Stage.CreateInMemory("authoring-variant.usda")
        robot = stage.DefinePrim("/Robot", "Xform")
        variants = robot.GetVariantSets().AddVariantSet("physics")
        variants.AddVariant("rigid")
        variants.SetVariantSelection("rigid")
        with variants.GetVariantEditContext():
            stage.DefinePrim("/Robot/Body", "Xform").CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(5.0)
        site = map_occurrence_to_layer(stage, "/Robot/Body", stage.GetRootLayer().identifier)[0]
        self.assertEqual(site.spec_path, "/Robot{physics=rigid}Body")
        self.assertIn("Variant", site.arc_type)
        self.assertEqual(inspect_property(stage, "/Robot/Body", "mass").opinions[0].spec_path, f"{site.spec_path}.mass")

    def test_payload_and_sublayer_mapping_leave_stage_unchanged(self) -> None:
        """Read through different arc types without authoring, saving, or loading prims."""
        payload = Usd.Stage.CreateInMemory("authoring-payload.usda")
        payload.SetDefaultPrim(payload.DefinePrim("/PayloadRobot", "Xform"))
        payload.DefinePrim("/PayloadRobot/Body", "Xform")
        stage = Usd.Stage.CreateInMemory("authoring-payload-scene.usda")
        stage.DefinePrim("/World/Payload", "Xform").GetPayloads().AddPayload(payload.GetRootLayer().identifier)
        sublayer = Sdf.Layer.CreateAnonymous("authoring-sublayer.usda")
        Sdf.CreatePrimInLayer(sublayer, "/World/Sub")
        stage.GetRootLayer().subLayerPaths.append(sublayer.identifier)
        root_before = stage.GetRootLayer().ExportToString()
        sub_before = sublayer.ExportToString()
        payload_before = payload.GetRootLayer().ExportToString()
        dirty_before = (stage.GetRootLayer().dirty, sublayer.dirty, payload.GetRootLayer().dirty)
        load_before = set(stage.GetLoadSet())
        payload_sites = map_occurrence_to_layer(stage, "/World/Payload/Body", payload.GetRootLayer().identifier)
        sub_sites = map_occurrence_to_layer(stage, "/World/Sub", sublayer.identifier)
        self.assertEqual(payload_sites[0].spec_path, "/PayloadRobot/Body")
        self.assertIn("Payload", payload_sites[0].arc_type)
        self.assertEqual(sub_sites[0].spec_path, "/World/Sub")
        inspect_prim(stage, "/World/Payload")
        self.assertEqual(stage.GetRootLayer().ExportToString(), root_before)
        self.assertEqual(sublayer.ExportToString(), sub_before)
        self.assertEqual(payload.GetRootLayer().ExportToString(), payload_before)
        self.assertEqual((stage.GetRootLayer().dirty, sublayer.dirty, payload.GetRootLayer().dirty), dirty_before)
        self.assertEqual(set(stage.GetLoadSet()), load_before)
        stage.Unload("/World/Payload")
        unloaded_before = set(stage.GetLoadSet())
        inspect_prim(stage, "/World/Payload")
        self.assertEqual(set(stage.GetLoadSet()), unloaded_before)

    def test_sampled_and_blocked_values_follow_requested_time(self) -> None:
        """Distinguish authored sample opinions from a resolved default-time value."""
        stage = Usd.Stage.CreateInMemory("authoring-times.usda")
        attr = stage.DefinePrim("/Robot", "Xform").CreateAttribute("mass", Sdf.ValueTypeNames.Float)
        attr.Set(4.0, Usd.TimeCode(1))
        default = inspect_property(stage, "/Robot", "mass")
        sampled = inspect_property(stage, "/Robot", "mass", Usd.TimeCode(1))
        self.assertEqual((default.value_source, default.value_text), ("no_value", "<no value>"))
        self.assertEqual((sampled.value_source, sampled.value_text), ("time_samples", "4.0"))
        self.assertEqual(default.opinions[0].value_source, "time_samples")
        attr.Block()
        blocked = inspect_property(stage, "/Robot", "mass")
        self.assertEqual((blocked.value_source, blocked.value_text), ("no_value", "<no value>"))
        self.assertEqual(blocked.opinions[0].value_source, "blocked")
        self.assertTrue(blocked.opinions[0].strongest)

    def test_import_without_host_modules(self) -> None:
        """A fresh process rejects direct and transitive Kit, omni, and carb imports."""
        script = """
import importlib.abc
import sys
class BlockHost(importlib.abc.MetaPathFinder):
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'omni', 'carb', 'kit'}:
            raise AssertionError('Host import: ' + fullname)
sys.meta_path.insert(0, BlockHost())
from isaacsim.asset.transformer.authoring import inspect_prim
from pxr import Usd
stage = Usd.Stage.CreateInMemory()
stage.DefinePrim('/Robot', 'Xform')
assert inspect_prim(stage, '/Robot').path == '/Robot'
assert not any(name.split('.')[0] in {'omni', 'carb', 'kit'} for name in sys.modules)
"""
        result = subprocess.run(
            [sys.executable, "-c", script],
            capture_output=True,
            check=False,
            env=os.environ.copy(),
            text=True,
        )
        self.assertEqual(result.returncode, 0, result.stderr)


if __name__ == "__main__":
    unittest.main()
