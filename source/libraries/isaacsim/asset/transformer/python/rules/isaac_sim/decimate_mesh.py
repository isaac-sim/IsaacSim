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

"""Rule for decimating mesh prims within a geometric error tolerance."""

from __future__ import annotations

from isaacsim.asset.transformer import RuleConfigurationParam, RuleInterface

_DEFAULT_MAX_MEAN_ERROR_MM = 1.0


class DecimateMeshRule(RuleInterface):
    """Decimate all mesh prims within a maximum mean geometric error."""

    def get_configuration_parameters(self) -> list[RuleConfigurationParam]:
        """Return the configuration parameters for this rule.

        Returns:
            List containing the maximum mean error parameter.

        Example:

        .. code-block:: python

            params = rule.get_configuration_parameters()

        """
        return [
            RuleConfigurationParam(
                name="max_mean_error_mm",
                display_name="Max Mean Error (mm)",
                param_type=float,
                description="Maximum allowed mean geometric error in millimeters.",
                default_value=_DEFAULT_MAX_MEAN_ERROR_MM,
            )
        ]

    def process_rule(self) -> str | None:
        """Decimate all mesh prims within the configured error tolerance.

        Returns:
            None (this rule does not change the working stage).

        Raises:
            ValueError: If the configured maximum mean error is outside the supported range.
            RuntimeError: If USD Optimize is unavailable or mesh decimation fails.

        Example:

        .. code-block:: python

            rule.process_rule()

        """
        from isaacsim.asset.importer.utils import merge_mesh_utils

        params = self.args.get("params", {}) or {}
        max_mean_error_mm = params.get("max_mean_error_mm", _DEFAULT_MAX_MEAN_ERROR_MM)

        self.log_operation(f"DecimateMeshRule start max_mean_error_mm={max_mean_error_mm}")
        merge_mesh_utils.decimate_meshes_operation(self.source_stage, max_mean_error_mm)
        self.log_operation(f"DecimateMeshRule completed: max mean error {max_mean_error_mm} mm")
        return None
