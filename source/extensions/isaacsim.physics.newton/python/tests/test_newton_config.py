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

"""Verify public Newton runtime configuration behavior."""

import copy
import inspect
from dataclasses import asdict

import newton
import numpy as np
import omni.kit.test
import warp as wp
from isaacsim.physics.newton import (
    HydroelasticConfig,
    KaminoSolverConfig,
    MuJoCoSolverConfig,
    NewtonConfig,
    NewtonSolverOutputConfig,
    VBDSolverConfig,
    XPBDSolverConfig,
    configure_newton,
    get_newton_config,
)
from isaacsim.physics.newton.impl.utils import create_solver_adapter, newton_solver_to_solver_object
from newton.geometry import HydroelasticSDF


class TestNewtonConfig(omni.kit.test.AsyncTestCase):
    """Tests for ``configure_newton()`` runtime configuration."""

    def test_compatibility_reexports_remain_available(self) -> None:
        """Retain historical import paths while making reexport intent explicit to lint tools."""
        from isaacsim.core.simulation_manager.impl import newton_solver
        from isaacsim.physics import newton as public
        from isaacsim.physics.newton import impl
        from isaacsim.physics.newton.impl import newton_config, solver_config, solvers, utils

        self.assertIs(public.VBDSolverConfig, solver_config.VBDSolverConfig)
        self.assertIs(newton_config.MuJoCoSolverConfig, solver_config.MuJoCoSolverConfig)
        self.assertIs(solvers.NewtonSolverConfig, solver_config.NewtonSolverConfig)
        self.assertIs(utils.NewtonSolverConfig, solver_config.NewtonSolverConfig)
        self.assertIs(utils.switch_newton_solver, newton_solver.switch_newton_solver)
        self.assertIs(impl.get_newton_solver, utils.get_newton_solver)
        self.assertIs(impl.get_newton_solver_to_physics_scene_object, utils.get_newton_solver_to_physics_scene_object)
        self.assertIs(impl.newton_solver_to_api_schema, newton_solver.newton_solver_to_api_schema)

    async def setUp(self) -> None:
        """Save the current Newton configuration."""
        super().setUp()
        self._saved_config = copy.deepcopy(get_newton_config()) or NewtonConfig()

    async def tearDown(self) -> None:
        """Restore the previous Newton configuration."""
        configure_newton(self._saved_config)
        super().tearDown()

    async def test_configure_newton_updates_solver_outputs(self) -> None:
        """Configure optional solver-computed outputs before initialization."""
        config = NewtonConfig(
            solver_outputs=NewtonSolverOutputConfig(
                contact_forces=False,
                link_incoming_joint_force=True,
            ),
        )
        configure_newton(config)

        live = get_newton_config()
        self.assertIsNotNone(live)
        self.assertFalse(live.solver_outputs.contact_forces)
        self.assertTrue(live.solver_outputs.link_incoming_joint_force)

    async def test_solver_configs_match_newton_signatures(self) -> None:
        """Forward only supported constructor arguments for every rigid-body solver."""
        for config_type in (KaminoSolverConfig, MuJoCoSolverConfig, VBDSolverConfig, XPBDSolverConfig):
            config = config_type()
            with self.subTest(solver=config.solver_type):
                adapter = create_solver_adapter(NewtonConfig(solver_cfg=config))
                signature = inspect.signature(newton_solver_to_solver_object[config.solver_type])
                signature.bind(object(), **adapter._solver_kwargs())

    async def test_hydroelastic_config_matches_newton(self) -> None:
        """Keep every exposed hydroelastic option supported by the bundled Newton."""
        options = asdict(HydroelasticConfig())
        options.pop("enabled")
        native = HydroelasticSDF.Config(**options)
        for name, value in options.items():
            with self.subTest(option=name):
                self.assertEqual(getattr(native, name), value)

    async def test_kamino_rejects_mimic_reference_to_joint_zero(self) -> None:
        """Reject unsupported mimic joints, including a reference to joint index zero."""
        devices = ["cpu", "cuda:0"] if wp.is_cuda_available() else ["cpu"]
        for device in devices:
            with self.subTest(device=device):
                builder = newton.ModelBuilder()
                first = builder.add_link(mass=1.0, inertia=wp.mat33(np.eye(3)))
                second = builder.add_link(mass=1.0, inertia=wp.mat33(np.eye(3)))
                reference = builder.add_joint_revolute(parent=-1, child=first)
                follower = builder.add_joint_revolute(parent=first, child=second)
                builder.add_articulation([reference, follower])
                builder.set_joint_mimic(follower, reference)
                model = builder.finalize(device=device)
                adapter = create_solver_adapter(NewtonConfig(solver_cfg=KaminoSolverConfig()))
                with self.assertRaisesRegex(ValueError, "Kamino does not support mimic constraints"):
                    adapter.bind_model(model)
