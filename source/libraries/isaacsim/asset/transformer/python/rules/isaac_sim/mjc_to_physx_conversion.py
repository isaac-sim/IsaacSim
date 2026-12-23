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

"""Rule for converting MJCF actuators to standard drives and preparing PhysX D6 joints."""

from __future__ import annotations

from isaacsim.asset.importer.utils.impl import mjc_to_physx_conversion_utils
from isaacsim.asset.transformer import RuleConfigurationParam, RuleInterface
from isaacsim.common.profiling import ovpc


class MjcToPhysxConversionRule(RuleInterface):
    """Convert MJCF actuators to standard drives and prepare PhysX D6 joints.

    Walks all ``MjcActuator`` prims and revolute/prismatic joints in the
    stage, converting MJCF gain/bias parameters to USD drive stiffness
    and damping and ``mjc:ref`` to the drive target. Newton joint properties
    authored by the MJCF importer remain unchanged. Mimic joints are left as
    ``NewtonMimicAPI`` on the joint prim and consumed directly by the runtime;
    no equivalent ``PhysxMimicJointAPI`` is authored. When over-constrained
    joints are collapsed into a PhysX D6 joint, their tuning is authored per
    axis with ``PhysxJointAxisAPI``.
    """

    def get_configuration_parameters(self) -> list[RuleConfigurationParam]:
        """Return the configuration parameters for this rule.

        Returns:
            List of configuration parameters.

        Example:

        .. code-block:: python

            params = rule.get_configuration_parameters()

        """
        return []

    @ovpc.profile(
        name="MjcToPhysxConversionRule.process_rule",
        category="isaacsim.asset.transformer",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def process_rule(self) -> str | None:
        """Convert MJCF actuators and prepare solver-specific joint data.

        Returns:
            None (this rule does not change the working stage).

        Example:

        .. code-block:: python

            rule.process_rule()

        """
        self.log_operation("MjcToPhysxConversionRule start")

        mjc_to_physx_conversion_utils.convert_mjc_to_physx(self.source_stage)

        self.log_operation("MjcToPhysxConversionRule completed")
        return None
