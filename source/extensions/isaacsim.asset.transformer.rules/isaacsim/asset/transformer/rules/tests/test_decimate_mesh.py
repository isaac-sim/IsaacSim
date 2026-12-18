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

"""Tests for DecimateMeshRule."""

import tempfile
from unittest.mock import patch

import omni.kit.test
from isaacsim.asset.transformer.rules.isaac_sim.decimate_mesh import DecimateMeshRule
from pxr import Usd


class TestDecimateMeshRule(omni.kit.test.AsyncTestCase):
    """Async tests for DecimateMeshRule."""

    def _create_rule(self, stage: Usd.Stage, params: dict | None = None) -> DecimateMeshRule:
        return DecimateMeshRule(
            source_stage=stage,
            package_root=tempfile.gettempdir(),
            destination_path="",
            args={"params": params or {}},
        )

    async def test_get_configuration_parameters(self) -> None:
        """Expose a 1 millimeter maximum mean error by default."""
        rule = self._create_rule(Usd.Stage.CreateInMemory())

        params = rule.get_configuration_parameters()

        self.assertEqual(len(params), 1)
        self.assertEqual(params[0].name, "max_mean_error_mm")
        self.assertIs(params[0].param_type, float)
        self.assertEqual(params[0].default_value, 1.0)

    async def test_process_rule_uses_configured_max_mean_error(self) -> None:
        """Pass the configured maximum mean error to the decimation operation."""
        stage = Usd.Stage.CreateInMemory()
        rule = self._create_rule(stage, {"max_mean_error_mm": 0.5})

        with patch(
            "isaacsim.asset.transformer.rules.isaac_sim.decimate_mesh.merge_mesh_utils.decimate_meshes_operation"
        ) as decimate:
            result = rule.process_rule()

        self.assertIsNone(result)
        decimate.assert_called_once_with(stage, 0.5)
        self.assertTrue(any("max mean error 0.5 mm" in entry for entry in rule.get_operation_log()))

    async def test_process_rule_uses_default_max_mean_error(self) -> None:
        """Use the default maximum mean error when the parameter is omitted."""
        stage = Usd.Stage.CreateInMemory()
        rule = self._create_rule(stage)

        with patch(
            "isaacsim.asset.transformer.rules.isaac_sim.decimate_mesh.merge_mesh_utils.decimate_meshes_operation"
        ) as decimate:
            rule.process_rule()

        decimate.assert_called_once_with(stage, 1.0)
