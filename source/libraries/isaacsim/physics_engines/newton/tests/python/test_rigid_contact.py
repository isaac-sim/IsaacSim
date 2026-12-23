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

"""Validate ``RigidContact`` against the Newton engine with the shared contact scenarios.

Each scenario is the one that :mod:`test_contacts` runs through an entity view; here its contact views are
``RigidContact`` objects, so the same assertions cover the class that the contact sensor reads through. ``RigidContact``
reads at the engine's default record capacity and without contact filters, so the scenarios that need a capacity,
filters or caller-owned arrays stay in :mod:`test_contacts`.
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

pytest.importorskip("isaacsim.client.prims.physics")

# Request the `newton_solver` fixture so each test runs once per named Newton solver configuration.
pytestmark = pytest.mark.usefixtures("newton_solver")

_GAP_FEATHERSTONE_CONTACT_FORCE = "Featherstone doesn't support contact force."
_GAP_MUJOCO_CPU_CONTACT_FORCE = "MuJoCo CPU doesn't support contact force until Newton 1.8."


class _RigidContactsScenario(RigidContactScenarioMixin, RigidContactsCommon):
    pass


class _ArticulationContactsScenario(RigidContactScenarioMixin, ArticulationContactsCommon):
    pass


class _RawContactDataScenario(RigidContactScenarioMixin, RawContactDataCommon):
    pass


class _RawContactConventionScenario(RigidContactScenarioMixin, RawContactConventionCommon):
    pass


@pytest.mark.skip_newton_solver("featherstone", reason=_GAP_FEATHERSTONE_CONTACT_FORCE)
class TestRigidContactNetForces:
    """Resting boxes report their weight through ``RigidContact``."""

    def test_rigid_contacts_cc(self) -> None:
        """Check net contact forces with CPU simulation and CPU tensors."""
        run_scenario(self, _RigidContactsScenario, "newton", cpu_device())

    @gpu_only
    def test_rigid_contacts_gg(self) -> None:
        """Check net contact forces with GPU simulation and GPU tensors."""
        run_scenario(self, _RigidContactsScenario, "newton", gpu_device())

    def test_articulation_contacts_cc(self) -> None:
        """Check companion-box ground reactions with CPU simulation and CPU tensors."""
        run_scenario(self, _ArticulationContactsScenario, "newton", cpu_device())

    @gpu_only
    def test_articulation_contacts_gg(self) -> None:
        """Check companion-box ground reactions with GPU simulation and GPU tensors."""
        run_scenario(self, _ArticulationContactsScenario, "newton", gpu_device())


@pytest.mark.skip_newton_solver("featherstone", reason=_GAP_FEATHERSTONE_CONTACT_FORCE)
@pytest.mark.skip_newton_solver("mujoco-cpu", reason=_GAP_MUJOCO_CPU_CONTACT_FORCE, until_newton="1.8")
class TestRigidContactRecords:
    """Overlapping boxes report raw contact records through ``RigidContact``."""

    def test_raw_contact_data_cc(self) -> None:
        """Check overlapping-box raw records with CPU simulation and CPU tensors."""
        run_scenario(self, _RawContactDataScenario, "newton", cpu_device())

    @gpu_only
    def test_raw_contact_data_gg(self) -> None:
        """Check overlapping-box raw records with GPU simulation and GPU tensors."""
        run_scenario(self, _RawContactDataScenario, "newton", gpu_device())

    def test_raw_contact_convention_cc(self) -> None:
        """Check the raw-record convention with CPU simulation and CPU tensors."""
        run_scenario(self, _RawContactConventionScenario, "newton", cpu_device())
