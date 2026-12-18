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

# ruff: noqa: ANN001, ANN202, D101, D102

"""Guard that the Newton/MuJoCo stack this extension depends on really is usable.

``isaacsim.pip.newton`` is a hard dependency, yet every genuine Newton test
skips when the stack cannot be loaded, so a broken or mismatched stack would
leave the suite green with most of its physics coverage silently gone. These
tests query the real environment (nothing is patched) and fail instead.
"""

from __future__ import annotations

import importlib

import numpy as np
import omni.kit.test

from ..runtimes.newton_mujoco import (
    _installed_distribution_version,
    newton_core_modules_available,
    newton_dependency_compatibility,
    newton_modules_available,
)
from .test_newton_mujoco_bridge import _mujoco_solver_available

_DT = 0.002
_NUM_STEPS = 100
# Distribution name and corresponding import package.
_PINNED_DISTRIBUTIONS = (
    ("newton", "newton"),
    ("mujoco-core", "mujoco"),
    ("mujoco-warp", "mujoco_warp"),
)


def _build_pendulum():
    """Build a fixed-base pendulum that starts horizontal, so gravity must move it.

    Returns:
        Newton model builder holding the pendulum.
    """
    import newton
    import warp as wp

    builder = newton.ModelBuilder()
    link = builder.add_link(mass=1.0, com=(0.2, 0.0, 0.0), inertia=np.diag([0.01, 0.01, 0.01]).tolist())
    joint = builder.add_joint_revolute(
        parent=-1,
        child=link,
        axis=(0.0, 1.0, 0.0),
        parent_xform=wp.transform((0.0, 0.0, 1.0), wp.quat_identity()),
        child_xform=wp.transform((0.0, 0.0, 0.0), wp.quat_identity()),
    )
    builder.add_articulation([joint], label="pendulum")
    return builder


class NewtonStackAvailableTests(omni.kit.test.AsyncTestCase):
    async def test_installed_versions_satisfy_the_pinned_family(self) -> None:
        compatible, reason = newton_dependency_compatibility()

        self.assertTrue(compatible, msg=reason)
        self.assertEqual(reason, "")

    async def test_imported_modules_are_the_installed_distributions(self) -> None:
        """The pins are checked against package metadata; the code that runs must be that same version."""
        for distribution, module_name in _PINNED_DISTRIBUTIONS:
            module = importlib.import_module(module_name)
            imported = getattr(module, "__version__", None)
            self.assertIsNotNone(imported, msg=f"{module_name} does not report a version")
            self.assertEqual(
                str(imported),
                _installed_distribution_version(distribution, module_name),
                msg=f"imported {module_name} differs from the installed {distribution} distribution",
            )

    async def test_warp_is_importable_and_initializes(self) -> None:
        import warp as wp

        wp.init()

        self.assertTrue(str(wp.config.version))
        self.assertIsNotNone(wp.get_device("cpu"))

    async def test_newton_modules_are_available(self) -> None:
        core_available, core_reason = newton_core_modules_available()
        self.assertTrue(core_available, msg=core_reason)

        available, reason = newton_modules_available()
        self.assertTrue(available, msg=reason)
        self.assertEqual(reason, "")

    async def test_mujoco_solver_probe_used_by_the_skip_guards_passes(self) -> None:
        """The probe whose failure makes the Newton MuJoCo bridge tests skip."""
        available, reason = _mujoco_solver_available()

        self.assertTrue(available, msg=f"SolverMuJoCo cannot be built and stepped here: {reason}")

    async def test_solver_mujoco_steps_a_pendulum_on_cpu(self) -> None:
        await self._assert_pendulum_falls("cpu")

    async def test_solver_mujoco_steps_a_pendulum_on_the_default_device(self) -> None:
        await self._assert_pendulum_falls(None)

    async def _assert_pendulum_falls(self, device: str | None) -> None:
        import newton
        from newton.solvers import SolverMuJoCo

        model = _build_pendulum().finalize(device=device)
        solver = SolverMuJoCo(model)
        state_in, state_out = model.state(), model.state()
        control = model.control()
        newton.eval_fk(model, model.joint_q, model.joint_qd, state_in)

        for _ in range(_NUM_STEPS):
            solver.step(state_in, state_out, control, None, _DT)
            state_in, state_out = state_out, state_in

        joint_q = np.asarray(state_in.joint_q.numpy(), dtype=np.float64).reshape(-1)
        joint_qd = np.asarray(state_in.joint_qd.numpy(), dtype=np.float64).reshape(-1)
        self.assertEqual(joint_q.shape, (1,))
        self.assertTrue(np.all(np.isfinite(joint_q)) and np.all(np.isfinite(joint_qd)))
        # 0.2 s of free fall from horizontal: gravity torque m*g*l over the pivot
        # inertia gives roughly 38 rad/s^2, so the joint has clearly moved.
        self.assertGreater(abs(float(joint_q[0])), 0.2)
        self.assertGreater(abs(float(joint_qd[0])), 1.0)
