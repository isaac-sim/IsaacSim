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

"""Provide an engine-neutral scenario for entity-type resolution on a running simulation.

The scenario resolves path patterns through the physics manager while a simulation has its stage attached, so it
covers the engine's lookup of that stage as well as the classification itself.
"""

from __future__ import annotations

import os
import sys

_PARENT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _PARENT_DIR not in sys.path:
    sys.path.append(_PARENT_DIR)

from _scenario import (  # noqa: E402
    DeviceParams,
    GridParams,
    GridTestBase,
    SimParams,
    SimulationEntities,
    Transform,
)
from isaacsim.physics.manager import PhysicsManager  # noqa: E402
from pxr import Gf  # noqa: E402


class EntityTypeResolverCommon(GridTestBase):
    """Resolve the entity types of rigid bodies with and without contact reporting.

    Args:
        test_case: Test instance associated with the scenario.
        device_params: Simulation and tensor device selection.

    """

    def __init__(self, test_case: object, device_params: DeviceParams) -> None:
        super().__init__(test_case, GridParams(num_envs=4, env_spacing=2.0), SimParams(), device_params)
        self.create_rigid_ball(self.env_template_path.AppendChild("ball"), Transform((0.0, 0.0, 1.0)), 0.1)
        sensor = self.create_rigid_box(
            self.env_template_path.AppendChild("sensor"), Transform((0.5, 0.0, 1.0)), Gf.Vec3f(0.1, 0.1, 0.1)
        )
        sensor.AddAppliedSchema("PhysxContactReportAPI")

    def on_start(self, sim: SimulationEntities) -> None:
        """Check the entity types reported for patterns over the attached stage.

        Args:
            sim: Entity-view factory for the running simulation.

        """
        manager = PhysicsManager.get_instance()

        def resolve(paths: list[str]) -> list[str]:
            return manager.resolve_entity_types(simulation_name=sim.engine, paths=paths)

        # ovphysx accepts only prims with PhysxContactReportAPI as contact sensors; Newton accepts any rigid body.
        ball_types = ["rigid-body"] if sim.engine == "physx" else ["rigid-body", "rigid-contact"]
        assert resolve(["/envs/env[0-9]+/ball"]) == ball_types
        assert resolve(["/envs/env0/ball", "/envs/env1/ball"]) == ball_types
        assert resolve(["/envs/env[0-9]+/sensor"]) == ["rigid-body", "rigid-contact"]
        assert resolve(["/envs/env[0-9]+/.*"]) == ball_types
        assert resolve(["/envs/env0/missing"]) == []
        assert resolve(["/envs"]) == []
        self.finish()

    def on_physics_step(self, sim: SimulationEntities, stepno: int, dt: float) -> None:
        """Do nothing; the checks run in :meth:`on_start`, which finishes the scenario.

        Args:
            sim: Entity-view factory for the running simulation.
            stepno: Zero-based simulation step number.
            dt: Simulated time interval in seconds.

        """
