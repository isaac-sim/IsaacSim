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

"""Profile adapters for independently usable mimic-joint repairs."""

from __future__ import annotations

from isaacsim.asset.transformer import RuleConfigurationParam, RuleInterface
from isaacsim.asset.transformer.mimic_joints import derive_mimic_limits, disable_mimic_drives


class MimicJointLimitsRule(RuleInterface):
    """Derive absent or unbounded Newton or PhysX follower limits, preserving authored finite bounds."""

    def get_configuration_parameters(self) -> list[RuleConfigurationParam]:
        """Return this rule's empty configuration.

        Returns:
            An empty list because the rule has no configurable parameters.
        """
        return []

    def process_rule(self) -> str | None:
        """Author safe derived bounds before physics schema routing.

        Returns:
            None so subsequent rules continue processing the current working stage.
        """
        count = derive_mimic_limits(self.source_stage, self.log_operation)
        if count:
            self.add_affected_stage(self.source_stage.GetEditTarget().GetLayer().identifier)
        self.log_operation(f"MimicJointLimitsRule: updated {count} joints")
        return None


class MimicJointDrivesRule(RuleInterface):
    """Zero conflicting angular drive gains on supported revolute mimic followers."""

    def get_configuration_parameters(self) -> list[RuleConfigurationParam]:
        """Return this rule's empty configuration.

        Returns:
            An empty list because the rule has no configurable parameters.
        """
        return []

    def process_rule(self) -> str | None:
        """Disable conflicting drives before routing joint drive schemas.

        Returns:
            None so subsequent rules continue processing the current working stage.
        """
        count = disable_mimic_drives(self.source_stage, self.log_operation)
        if count:
            self.add_affected_stage(self.source_stage.GetEditTarget().GetLayer().identifier)
        self.log_operation(f"MimicJointDrivesRule: updated {count} joints")
        return None
