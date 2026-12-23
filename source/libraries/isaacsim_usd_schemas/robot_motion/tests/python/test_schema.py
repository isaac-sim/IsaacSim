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

"""Tests for robot motion planning USD schema registration and the apply helper."""

import unittest

from isaacsim.robot_motion.schema import (
    MOTION_PLANNING_API_NAME,
    MOTION_PLANNING_ENABLED_ATTR,
    apply_motion_planning_api,
)
from pxr import Plug, Usd


class TestRobotMotionSchema(unittest.TestCase):
    """Test schema registration and apply_motion_planning_api without an Isaac Sim runtime."""

    def _new_prim(self) -> Usd.Prim:
        # The test keeps the stage alive; a prim whose stage is released is invalid.
        self._stage = Usd.Stage.CreateInMemory()
        return self._stage.DefinePrim("/World/Robot", "Xform")

    def test_import_registers_schema_plugin(self) -> None:
        """Importing the package registers the codeless plugin and the applied API definition."""
        self.assertIsNotNone(Plug.Registry().GetPluginWithName("RobotMotionSchema"))

        registry = Usd.SchemaRegistry()
        self.assertTrue(registry.IsAppliedAPISchema(MOTION_PLANNING_API_NAME))
        self.assertFalse(registry.IsConcrete(MOTION_PLANNING_API_NAME))
        api_def = registry.FindAppliedAPIPrimDefinition(MOTION_PLANNING_API_NAME)
        self.assertTrue(api_def)
        self.assertIn(MOTION_PLANNING_ENABLED_ATTR, api_def.GetPropertyNames())
        self.assertIs(api_def.GetAttributeFallbackValue(MOTION_PLANNING_ENABLED_ATTR), True)

    def test_serialized_names_are_fixed(self) -> None:
        """The API and attribute names that USD files store are these literals, whatever the package constants say."""
        self.assertEqual(MOTION_PLANNING_API_NAME, "IsaacMotionPlanningAPI")
        self.assertEqual(MOTION_PLANNING_ENABLED_ATTR, "isaac:motionPlanning:collisionEnabled")
        prim = self._new_prim()
        apply_motion_planning_api(prim, enabled=False)
        self.assertTrue(prim.HasAPI("IsaacMotionPlanningAPI"))
        self.assertIsNotNone(prim.GetPrimDefinition().GetPropertyDefinition("isaac:motionPlanning:collisionEnabled"))
        self.assertIs(prim.GetAttribute("isaac:motionPlanning:collisionEnabled").Get(), False)

    def test_apply_authors_requested_value(self) -> None:
        """The helper applies the API and authors the value; None authors True."""
        for enabled, expected in ((None, True), (True, True), (False, False)):
            with self.subTest(enabled=enabled):
                prim = self._new_prim()

                result = apply_motion_planning_api(prim, enabled=enabled)

                self.assertEqual(result, prim)
                self.assertTrue(prim.HasAPI(MOTION_PLANNING_API_NAME))
                self.assertIn(MOTION_PLANNING_API_NAME, prim.GetAppliedSchemas())
                attribute = prim.GetAttribute(MOTION_PLANNING_ENABLED_ATTR)
                self.assertTrue(attribute.HasAuthoredValue())
                self.assertIs(attribute.Get(), expected)

    def test_apply_replaces_authored_value(self) -> None:
        """A second call replaces the value the first call authored."""
        for first, second, expected in ((False, None, True), (True, False, False)):
            with self.subTest(first=first, second=second):
                prim = self._new_prim()
                apply_motion_planning_api(prim, enabled=first)

                apply_motion_planning_api(prim, enabled=second)

                self.assertIs(prim.GetAttribute(MOTION_PLANNING_ENABLED_ATTR).Get(), expected)
                self.assertEqual(list(prim.GetAppliedSchemas()).count(MOTION_PLANNING_API_NAME), 1)

    def test_apply_rejects_invalid_prim(self) -> None:
        """The helper raises ValueError for a default-constructed or removed prim."""
        stage = Usd.Stage.CreateInMemory()
        stage.DefinePrim("/World/Removed")
        removed = stage.GetPrimAtPath("/World/Removed")
        stage.RemovePrim("/World/Removed")

        for prim in (Usd.Prim(), removed):
            with self.subTest(prim=prim):
                with self.assertRaisesRegex(ValueError, "Prim is invalid"):
                    apply_motion_planning_api(prim)


if __name__ == "__main__":
    unittest.main()
