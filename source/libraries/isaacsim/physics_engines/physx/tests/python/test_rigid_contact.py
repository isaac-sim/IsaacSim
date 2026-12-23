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

"""Validate ``RigidContact`` against the OvPhysX engine with the shared contact scenarios.

Each scenario is the one that :mod:`test_contacts` runs through an entity view; here its contact views are
``RigidContact`` objects, so the same assertions cover the class that the contact sensor reads through. The CPU and GPU
pipelines run, and the GPU one reads on a DirectGPU simulation. ``RigidContact`` reads at the engine's default record
capacity and without contact filters, so the scenarios that need a capacity, filters or caller-owned arrays stay in
:mod:`test_contacts`.
"""

from __future__ import annotations

import os
import sys

import pytest

_TENSORS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _TENSORS_DIR not in sys.path:
    sys.path.append(_TENSORS_DIR)

from _legacy_runner import cpu_device, gpu_device, gpu_only, run_scenario  # noqa: E402
from common.contacts import (  # noqa: E402
    ArticulationContactsCommon,
    RawContactConventionCommon,
    RawContactDataCommon,
    RigidContactsCommon,
)
from common.rigid_contact_adapter import RigidContactScenarioMixin  # noqa: E402
from physx_usd_schemas import PhysxSchema  # noqa: E402

pytest.importorskip("isaacsim.client.prims.physics")


class _PhysxContactReportMixin:
    """Configure PhysX contact reporting for each scenario body."""

    def _apply_engine_specifics(self) -> None:
        super()._apply_engine_specifics()
        for tmpl_path in self._contact_body_paths:
            tmpl_str = str(tmpl_path)
            tmpl_prefix = str(self.env_template_path)
            rel = tmpl_str[len(tmpl_prefix) :].lstrip("/") if tmpl_str.startswith(tmpl_prefix) else tmpl_path.name
            for i in range(self.num_envs):
                prim = self.stage.GetPrimAtPath(f"/envs/env{i}/{rel}")
                if not prim:
                    continue
                rigid_body = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                rigid_body.CreateSleepThresholdAttr().Set(0)
                contact_report = PhysxSchema.PhysxContactReportAPI.Apply(prim)
                contact_report.CreateThresholdAttr().Set(0)


class _RigidContactsScenario(RigidContactScenarioMixin, _PhysxContactReportMixin, RigidContactsCommon):
    pass


class _ArticulationContactsScenario(RigidContactScenarioMixin, _PhysxContactReportMixin, ArticulationContactsCommon):
    pass


class _RawContactDataScenario(RigidContactScenarioMixin, _PhysxContactReportMixin, RawContactDataCommon):
    pass


class _RawContactConventionScenario(RigidContactScenarioMixin, _PhysxContactReportMixin, RawContactConventionCommon):
    pass


class TestRigidContact:
    """Resting boxes report their weight and overlapping boxes report raw records, through ``RigidContact``."""

    def test_rigid_contacts_cc(self) -> None:
        """Check net contact forces with CPU simulation and CPU tensors."""
        run_scenario(self, _RigidContactsScenario, "physx", cpu_device())

    @gpu_only
    def test_rigid_contacts_gg(self) -> None:
        """Check net contact forces with GPU simulation and GPU tensors."""
        run_scenario(self, _RigidContactsScenario, "physx", gpu_device())

    def test_articulation_contacts_cc(self) -> None:
        """Check companion-box ground reactions with CPU simulation and CPU tensors."""
        run_scenario(self, _ArticulationContactsScenario, "physx", cpu_device())

    @gpu_only
    def test_articulation_contacts_gg(self) -> None:
        """Check companion-box ground reactions with GPU simulation and GPU tensors."""
        run_scenario(self, _ArticulationContactsScenario, "physx", gpu_device())

    def test_raw_contact_data_cc(self) -> None:
        """Check overlapping-box raw records with CPU simulation and CPU tensors."""
        run_scenario(self, _RawContactDataScenario, "physx", cpu_device())

    @gpu_only
    def test_raw_contact_data_gg(self) -> None:
        """Check overlapping-box raw records with GPU simulation and GPU tensors."""
        run_scenario(self, _RawContactDataScenario, "physx", gpu_device())

    def test_raw_contact_convention_cc(self) -> None:
        """Check the raw record convention with CPU simulation and CPU tensors."""
        run_scenario(self, _RawContactConventionScenario, "physx", cpu_device())

    @gpu_only
    def test_raw_contact_convention_gg(self) -> None:
        """Check the raw record convention with GPU simulation and GPU tensors."""
        run_scenario(self, _RawContactConventionScenario, "physx", gpu_device())
