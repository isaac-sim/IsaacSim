# SPDX-FileCopyrightText: Copyright (c) 2022-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""Schema tests."""

import omni.kit.test
from pxr import Plug, Usd


class MujocoSchemaTests(omni.kit.test.AsyncTestCaseFailOnLogError):
    """Mujoco schema tests."""

    async def setUp(self) -> None:
        """Set up test fixtures."""

    async def tearDown(self) -> None:
        """Tear down test fixtures."""

    async def test_schema_api_types(self) -> None:
        """Test schema api types."""
        physics_plugin = Plug.Registry().GetPluginWithName("mjcPhysics")
        self.assertTrue(physics_plugin is not None)

        reg = Usd.SchemaRegistry()

        typeName = "MjcSceneAPI"
        self.assertTrue(reg.IsAppliedAPISchema(typeName))

    async def test_mujoco_41_schema_properties(self) -> None:
        """Expose sleeping controls and remove the retired contact mixing weight."""
        stage = Usd.Stage.CreateInMemory()
        scene = stage.DefinePrim("/Scene", "PhysicsScene")
        self.assertTrue(scene.ApplyAPI("MjcSceneAPI"))
        self.assertEqual(scene.GetAttribute("mjc:flag:sleep").Get(), False)
        self.assertEqual(scene.GetAttribute("mjc:option:sleep_tolerance").Get(), 0.001)

        collider = stage.DefinePrim("/Collider", "Sphere")
        self.assertTrue(collider.ApplyAPI("MjcCollisionAPI"))
        self.assertFalse(collider.GetAttribute("mjc:solmix"))
