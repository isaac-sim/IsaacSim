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


class NewtonSchemaTests(omni.kit.test.AsyncTestCaseFailOnLogError):
    """Newton schema tests."""

    async def setUp(self) -> None:
        """Set up test fixtures."""

    async def tearDown(self) -> None:
        """Tear down test fixtures."""

    async def test_schema_api_types(self) -> None:
        """Test schema api types."""
        physics_plugin = Plug.Registry().GetPluginWithName("newton")
        self.assertTrue(physics_plugin is not None)

        reg = Usd.SchemaRegistry()

        typeName = "NewtonSceneAPI"
        self.assertTrue(reg.IsAppliedAPISchema(typeName))
        typeName = "NewtonCollisionAPI"
        self.assertTrue(reg.IsAppliedAPISchema(typeName))

        for typeName in (
            "NewtonDCMotorAPI",
            "NewtonCurrentDutyClampingAPI",
            "NewtonCollisionPipelineAPI",
            "NewtonCurvesDeformableMaterialAPI",
            "NewtonKaminoSccSceneAPI",
            "NewtonMPMSceneAPI",
            "NewtonPointsDeformableSimAPI",
        ):
            self.assertTrue(reg.IsAppliedAPISchema(typeName), msg=typeName)

    async def test_power_supply_schema_types(self) -> None:
        """Register the concrete actuator power supplies from schemas 0.9."""
        stage = Usd.Stage.CreateInMemory()
        for type_name in ("NewtonDCSource", "NewtonBattery"):
            with self.subTest(type_name=type_name):
                prim = stage.DefinePrim("/Supply", type_name)
                self.assertTrue(prim.GetAttribute("newton:resistance"))
