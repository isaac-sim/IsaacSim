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

"""F10: distinguish the effective value supplier from metadata-only opinions."""

import unittest

from isaacsim.asset.transformer.authoring import inspect_property
from pxr import Sdf, Usd


class TestAuthoringValueSources(unittest.TestCase):
    """Resolve source identity across mapped references and time domains."""

    def setUp(self) -> None:
        """Compose an asset below a stronger scene metadata opinion."""
        self.asset = Usd.Stage.CreateInMemory()
        prim = self.asset.DefinePrim("/Robot", "Xform")
        self.asset.SetDefaultPrim(prim)
        self.attribute = prim.CreateAttribute("mass", Sdf.ValueTypeNames.Float)
        self.attribute.Set(3.0)
        self.scene = Usd.Stage.CreateInMemory()
        occurrence = self.scene.DefinePrim("/World/Arm")
        occurrence.GetReferences().AddReference(self.asset.GetRootLayer().identifier)
        self.composed = occurrence.GetAttribute("mass")
        self.composed.SetDocumentation("A stronger metadata-only spec")

    def test_metadata_only_strongest_is_not_value_source(self) -> None:
        """Identify mapped source and preserve read-only layer contents."""
        before = [layer.ExportToString() for layer in self.scene.GetUsedLayers()]
        record = inspect_property(self.scene, "/World/Arm", "mass")
        self.assertEqual(record.value_layer_identifier, self.asset.GetRootLayer().identifier)
        self.assertEqual(record.value_spec_path, "/Robot.mass")
        self.assertTrue(record.opinions[0].strongest)
        self.assertFalse(record.opinions[0].supplies_value)
        self.assertFalse(record.opinions[0].masked)
        self.assertTrue(record.opinions[1].supplies_value)
        self.assertEqual(before, [layer.ExportToString() for layer in self.scene.GetUsedLayers()])

    def test_stronger_default_masks_asset_value(self) -> None:
        """Distinguish a masking authored value from a metadata-only opinion."""
        self.composed.Set(9.0)
        record = inspect_property(self.scene, "/World/Arm", "mass")
        self.assertEqual(record.value_layer_identifier, self.scene.GetRootLayer().identifier)
        self.assertEqual(record.value_spec_path, "/World/Arm.mass")
        self.assertTrue(record.opinions[0].supplies_value)
        self.assertTrue(record.opinions[1].masked)

    def test_default_and_numeric_times_have_different_sources(self) -> None:
        """Ignore a stronger sample-only spec at default time."""
        self.composed.Set(9.0, Usd.TimeCode(1))
        default = inspect_property(self.scene, "/World/Arm", "mass")
        sampled = inspect_property(self.scene, "/World/Arm", "mass", Usd.TimeCode(1))
        self.assertEqual(default.value_layer_identifier, self.asset.GetRootLayer().identifier)
        self.assertEqual(sampled.value_layer_identifier, self.scene.GetRootLayer().identifier)
        self.assertEqual(sampled.value_source, "time_samples")

    def test_block_and_schema_fallback_do_not_claim_first_spec(self) -> None:
        """Keep a blocking site identifiable and fallback without a fake owner."""
        self.composed.Block()
        blocked = inspect_property(self.scene, "/World/Arm", "mass")
        self.assertEqual(blocked.value_layer_identifier, self.scene.GetRootLayer().identifier)
        self.assertTrue(blocked.opinions[0].supplies_value)
        fallback = inspect_property(self.scene, "/World/Arm", "visibility")
        self.assertEqual(fallback.value_source, "fallback")
        self.assertEqual(fallback.value_layer_identifier, "")
        self.assertEqual(fallback.value_spec_path, "")
