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

"""Notice-backed context revisions and exact dirty-layer fingerprints."""

import gc
import hashlib
import tempfile
import unittest
import weakref
from pathlib import Path
from unittest.mock import patch

from isaacsim.asset.transformer.authoring import edit_transaction as edits
from pxr import Sdf, Usd


class TestLayerDigestCache(unittest.TestCase):
    """Exercise Sdf notices and wrapper lifetime without a Kit runtime."""

    def setUp(self) -> None:
        """Clear only test-owned cache entries while keeping the notice live."""
        with edits._layer_digest_lock:
            edits._clean_layer_digests.clear()
            edits._layer_revisions.clear()
            edits._stage_layer_handles.clear()

    def test_clean_layer_reuses_digest_and_dirty_layer_does_not(self) -> None:
        """Large unchanged layers serialize once, while direct edits invalidate."""
        layer = Sdf.Layer.CreateAnonymous("cache-hit.usda")
        original_export = Sdf.Layer.ExportToString
        with patch.object(Sdf.Layer, "ExportToString", side_effect=lambda: original_export(layer)) as export:
            first = edits._layer_digest(layer)
            self.assertEqual(edits._layer_digest(layer), first)
            self.assertEqual(export.call_count, 1)
            Sdf.CreatePrimInLayer(layer, "/Changed")
            second = edits._layer_digest(layer)
            self.assertNotEqual(second, first)
            self.assertEqual(export.call_count, 2)
            self.assertEqual(edits._layer_digest(layer), second)
            self.assertEqual(export.call_count, 3)

    def test_live_stage_retains_clean_wrappers_without_external_layer_handles(self) -> None:
        """GC between context reads cannot force huge unchanged layer exports."""
        with tempfile.TemporaryDirectory() as directory:
            heavy_path = Path(directory) / "heavy.usda"
            root_path = Path(directory) / "root.usda"
            heavy = Sdf.Layer.CreateNew(str(heavy_path))
            Sdf.CreatePrimInLayer(heavy, "/Heavy")
            self.assertTrue(heavy.Save())
            root = Sdf.Layer.CreateNew(str(root_path))
            root.subLayerPaths.append(str(heavy_path))
            self.assertTrue(root.Save())
            del heavy, root
            stage = Usd.Stage.Open(str(root_path))
            gc.collect()
            original_export = Sdf.Layer.ExportToString

            def guarded_export(layer: Sdf.Layer) -> str:
                """Reject serialization of the unrelated clean fixture layer.

                Args:
                    layer: Layer passed to USD's export method.

                Returns:
                    Exact authored text for other layers.
                """
                if layer.identifier == str(heavy_path):
                    raise AssertionError("clean heavy layer was serialized")
                return original_export(layer)

            with patch.object(Sdf.Layer, "ExportToString", guarded_export):
                first = edits._context_digest(stage)
                gc.collect()
                self.assertEqual(edits._context_digest(stage), first)
            stage_ref = weakref.ref(stage)
            del stage
            gc.collect()
            self.assertIsNone(stage_ref())
            self.assertEqual(len(edits._stage_layer_handles), 0)

    def test_context_revision_catches_clean_reload_without_full_export(self) -> None:
        """A reload changes the context token even when the layer stays clean."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "reload.usda"
            stage = Usd.Stage.CreateNew(str(path))
            stage.DefinePrim("/Before", "Xform")
            self.assertTrue(stage.GetRootLayer().Save())
            layer = stage.GetRootLayer()
            before = edits._context_digest(stage)
            path.write_text(path.read_text().replace("Before", "After"))
            self.assertTrue(layer.Reload(force=True))
            self.assertFalse(layer.dirty)
            self.assertNotEqual(edits._context_digest(stage), before)

    def test_context_dirty_layer_changes_inside_change_block(self) -> None:
        """Deferred notices do not mask an unsaved authored change."""
        stage = Usd.Stage.CreateInMemory("dirty-context.usda")
        layer = stage.GetRootLayer()
        before = edits._context_digest(stage)
        with Sdf.ChangeBlock():
            Sdf.CreatePrimInLayer(layer, "/Inside")
            self.assertNotEqual(edits._context_digest(stage), before)

    def test_change_during_export_retries_before_cache_store(self) -> None:
        """A notice during serialization never installs the older fingerprint."""
        layer = Sdf.Layer.CreateAnonymous("cache-race.usda")
        original_export = Sdf.Layer.ExportToString
        exports = 0

        def export_then_mutate() -> str:
            nonlocal exports
            exports += 1
            old = original_export(layer)
            if exports == 1:
                Sdf.CreatePrimInLayer(layer, "/Late")
            return old

        with patch.object(Sdf.Layer, "ExportToString", side_effect=export_then_mutate):
            digest = edits._layer_digest(layer)
        self.assertEqual(exports, 2)
        self.assertEqual(digest, hashlib.sha256(original_export(layer).encode()).hexdigest())

    def test_change_block_direct_edit_cannot_reuse_clean_digest(self) -> None:
        """Dirty state protects a direct edit before its deferred notice fires."""
        with tempfile.TemporaryDirectory() as directory:
            layer = Sdf.Layer.CreateNew(str(Path(directory) / "change-block.usda"))
            self.assertFalse(layer.dirty)
            before = edits._layer_digest(layer)
            with Sdf.ChangeBlock():
                Sdf.CreatePrimInLayer(layer, "/Direct")
                self.assertTrue(layer.dirty)
                self.assertNotEqual(edits._layer_digest(layer), before)

    def test_context_catches_saved_change_after_change_block_exits(self) -> None:
        """Deferred authored notices invalidate clean tokens on block exit."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "saved-after-block.usda"
            stage = Usd.Stage.CreateNew(str(path))
            layer = stage.GetRootLayer()
            before = edits._context_digest(stage)
            with Sdf.ChangeBlock():
                Sdf.CreatePrimInLayer(layer, "/Inside")
                self.assertTrue(layer.Save())
            self.assertFalse(layer.dirty)
            self.assertNotEqual(edits._context_digest(stage), before)

    def test_import_reload_and_inactive_variant_change_invalidate(self) -> None:
        """Authored changes outside composed prims and disk reloads remain visible."""
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "variants.usda"
            stage = Usd.Stage.CreateNew(str(path))
            prim = stage.DefinePrim("/Robot", "Xform")
            variants = prim.GetVariantSets().AddVariantSet("engine")
            for name in ("a", "b"):
                variants.AddVariant(name)
            variants.SetVariantSelection("a")
            with variants.GetVariantEditContext():
                stage.DefinePrim("/Robot/Active", "Xform")
            stage.GetRootLayer().Save()
            layer = stage.GetRootLayer()
            before = edits._layer_digest(layer)

            # An inactive variant has no composed ObjectsChanged dependency.
            inactive_path = Sdf.Path("/Robot{engine=b}Inactive")
            Sdf.CreatePrimInLayer(layer, inactive_path)
            after_inactive = edits._layer_digest(layer)
            self.assertNotEqual(after_inactive, before)

            # ImportFromString and Reload replace authored contents directly.
            self.assertTrue(layer.ImportFromString(layer.ExportToString().replace("Inactive", "Imported")))
            after_import = edits._layer_digest(layer)
            self.assertNotEqual(after_import, after_inactive)
            layer.Save()
            self.assertEqual(edits._layer_digest(layer), after_import)
            disk_text = path.read_text().replace("Imported", "Reloaded")
            path.write_text(disk_text)
            self.assertTrue(layer.Reload(force=True))
            self.assertNotEqual(edits._layer_digest(layer), after_import)

    def test_stale_plan_detects_unrelated_inactive_variant_edit(self) -> None:
        """A preview cannot commit after an Sdf edit hidden from composition."""
        stage = Usd.Stage.CreateInMemory("inactive-plan.usda")
        robot = stage.DefinePrim("/Robot", "Xform")
        robot.CreateAttribute("mass", Sdf.ValueTypeNames.Float).Set(1.0)
        other = stage.DefinePrim("/Other", "Xform")
        variants = other.GetVariantSets().AddVariantSet("engine")
        variants.AddVariant("a")
        variants.AddVariant("b")
        variants.SetVariantSelection("a")
        layer = stage.GetRootLayer()
        plan = edits.plan_property_edit(stage, "/Robot", "mass", layer.identifier, "2")
        Sdf.CreatePrimInLayer(layer, Sdf.Path("/Other{engine=b}Hidden"))
        with self.assertRaisesRegex(edits.EditConflictError, "changed since preview"):
            edits.commit_property_edit(stage, plan)

    def test_weak_cache_releases_layers_and_new_stage_has_own_digest(self) -> None:
        """The process-wide listener never retains a discarded stage layer."""
        layer = Sdf.Layer.CreateAnonymous("released.usda")
        old_digest = edits._layer_digest(layer)
        old_ref = weakref.ref(layer)
        self.assertIn(layer, edits._clean_layer_digests)
        del layer
        gc.collect()
        self.assertIsNone(old_ref())
        self.assertEqual(len(edits._clean_layer_digests), 0)
        new_stage = Usd.Stage.CreateInMemory("replacement.usda")
        new_stage.DefinePrim("/Replacement", "Xform")
        self.assertNotEqual(edits._layer_digest(new_stage.GetRootLayer()), old_digest)


if __name__ == "__main__":
    unittest.main()
