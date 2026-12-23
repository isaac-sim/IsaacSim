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

"""Portable schema list editing and composition regressions."""

import unittest

from isaacsim.asset.transformer.authoring.schema_list_ops import (
    set_schema_list_op,
    strip_schema_tokens,
    update_schema_list_op,
)
from pxr import Sdf, Usd, UsdPhysics


class TestSchemaListOps(unittest.TestCase):
    """Check authored opinions as well as their composed USD result."""

    def test_owned_removal_cancels_each_positive_bucket(self) -> None:
        """A removal clears the owning application without a redundant delete."""
        for field in ("prependedItems", "appendedItems", "addedItems", "explicitItems"):
            with self.subTest(field=field):
                existing = Sdf.TokenListOp()
                setattr(existing, field, ["PhysicsMassAPI", "PhysicsCollisionAPI"])
                updated = update_schema_list_op(existing, remove=["PhysicsMassAPI"])
                self.assertEqual(list(updated.ApplyOperations([])), ["PhysicsCollisionAPI"])
                self.assertEqual(list(updated.deletedItems), [])
                self.assertEqual(updated.isExplicit, existing.isExplicit)
                self.assertIn("PhysicsMassAPI", existing.GetAddedOrExplicitItems())

    def test_apply_clears_delete_and_preserves_unrelated_buckets(self) -> None:
        """Reapplying a schema resolves only its conflicting destination opinion."""
        existing = Sdf.TokenListOp.Create(
            prependedItems=["PhysicsMassAPI"],
            appendedItems=["PhysicsCollisionAPI"],
            deletedItems=["PhysicsMassAPI", "PhysicsRigidBodyAPI"],
        )
        existing.addedItems = ["PhysicsArticulationRootAPI"]
        existing.orderedItems = ["PhysicsCollisionAPI", "PhysicsMassAPI"]
        updated = update_schema_list_op(existing, apply=["PhysicsMassAPI"])
        self.assertEqual(list(updated.deletedItems), ["PhysicsRigidBodyAPI"])
        self.assertEqual(list(updated.addedItems), list(existing.addedItems))
        self.assertEqual(list(updated.appendedItems), list(existing.appendedItems))
        self.assertEqual(list(updated.orderedItems), list(existing.orderedItems))

    def test_explicit_empty_survives_removal_of_absent_token(self) -> None:
        """An empty explicit list continues to suppress weaker applications."""
        updated = update_schema_list_op(Sdf.TokenListOp.CreateExplicit([]), remove=["PhysicsMassAPI"])
        self.assertTrue(updated.isExplicit)
        self.assertEqual(updated.ApplyOperations(["PhysicsCollisionAPI"]), [])

    def test_unowned_removal_retains_mask_on_weaker_layer(self) -> None:
        """A delete targeting another layer is required for the composed result."""
        weaker = Usd.Stage.CreateInMemory()
        prim = weaker.DefinePrim("/Robot", "Xform")
        UsdPhysics.MassAPI.Apply(prim)
        stronger = Sdf.Layer.CreateAnonymous()
        stronger.subLayerPaths = [weaker.GetRootLayer().identifier]
        spec = Sdf.CreatePrimInLayer(stronger, "/Robot")
        set_schema_list_op(spec, update_schema_list_op(None, remove=["PhysicsMassAPI"]))
        composed = Usd.Stage.Open(stronger)
        self.assertNotIn("PhysicsMassAPI", composed.GetPrimAtPath("/Robot").GetAppliedSchemas())
        self.assertEqual(list(spec.GetInfo("apiSchemas").deletedItems), ["PhysicsMassAPI"])
        set_schema_list_op(spec, update_schema_list_op(spec.GetInfo("apiSchemas"), apply=["PhysicsMassAPI"]))
        self.assertIn("PhysicsMassAPI", composed.GetPrimAtPath("/Robot").GetAppliedSchemas())
        self.assertEqual(list(spec.GetInfo("apiSchemas").deletedItems), [])

    def test_cleared_field_and_explicit_barrier_are_distinct(self) -> None:
        """An owned nonexplicit application disappears; explicit empty is authored."""
        layer = Sdf.Layer.CreateAnonymous()
        prim = Sdf.CreatePrimInLayer(layer, "/Robot")
        set_schema_list_op(prim, update_schema_list_op(None, apply=["PhysicsMassAPI"]))
        set_schema_list_op(prim, update_schema_list_op(prim.GetInfo("apiSchemas"), remove=["PhysicsMassAPI"]))
        self.assertFalse(prim.HasInfo("apiSchemas"))
        set_schema_list_op(prim, Sdf.TokenListOp.CreateExplicit([]))
        self.assertTrue(prim.HasInfo("apiSchemas"))

    def test_source_cleanup_preserves_unselected_deletes_and_ordering(self) -> None:
        """Moving one token never drops other source opinions."""
        existing = Sdf.TokenListOp.Create(
            prependedItems=["PhysicsMassAPI"], deletedItems=["PhysicsMassAPI", "PhysicsCollisionAPI"]
        )
        existing.addedItems = ["PhysicsRigidBodyAPI"]
        existing.orderedItems = ["PhysicsMassAPI", "PhysicsRigidBodyAPI"]
        updated = strip_schema_tokens(existing, ["PhysicsMassAPI"])
        self.assertEqual(list(updated.deletedItems), ["PhysicsCollisionAPI"])
        self.assertEqual(list(updated.addedItems), ["PhysicsRigidBodyAPI"])
        self.assertEqual(list(updated.orderedItems), ["PhysicsRigidBodyAPI"])

    def test_prepend_merge_deduplicates_all_positive_buckets(self) -> None:
        """Batch prepends cancel deletes and do not duplicate appended tokens."""
        existing = Sdf.TokenListOp.Create(appendedItems=["PhysicsMassAPI"], deletedItems=["PhysicsCollisionAPI"])
        updated = update_schema_list_op(existing, apply=["PhysicsMassAPI", "PhysicsCollisionAPI"], prepend=True)
        self.assertEqual(list(updated.prependedItems), ["PhysicsMassAPI", "PhysicsCollisionAPI"])
        self.assertEqual(list(updated.appendedItems), [])
        self.assertEqual(list(updated.deletedItems), [])
