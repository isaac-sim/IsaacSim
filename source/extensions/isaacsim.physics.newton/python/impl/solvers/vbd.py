# SPDX-FileCopyrightText: Copyright (c) 2024-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

"""VBD model preprocessing and optional-output capabilities."""

from __future__ import annotations

import carb
import newton
import warp as wp

from .base import SolverAdapter
from .kamino_kernels import (
    compute_body_accelerations,
)


class VBDSolverAdapter(SolverAdapter):
    """Color the VBD model and advertise unavailable incoming-joint forces."""

    def prepare_builder(self, builder: newton.ModelBuilder) -> None:
        """Color the model before finalization as required by VBD.

        Args:
            builder: Newton model builder being prepared for finalization.
        """
        builder.color()

    def bind_model(self, model: newton.Model) -> None:
        """Validate the finalized model and request supported state outputs.

        Args:
            model: Finalized Newton model used by this adapter.
        """
        super().bind_model(model)
        self.state_prev = model.state()

    def initialize_solver(self) -> newton.solvers.SolverBase | None:
        """Construct the solver once, allowing adapters to initialize before contact allocation.

        Returns:
            The initialized Newton solver.
        """
        solver = super().initialize_solver()
        # Create body_qdd vector, it has the same format as body_qd
        if self.outputs.body_acceleration:
            self.observables.body_qdd = wp.clone(self.model.body_qd)
        return solver

    def sync_joint_state(
        self, state_0: newton.State, state_1: newton.State, articulation_indices: list[int] | None = None
    ) -> bool:
        """Evaluate FK to sync set joint state to the body state.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer.
            articulation_indices: Articulation indices requested by the tensor operation; None denotes all articulations. Unused by this implementation.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        return self.eval_forward_kinematics(state_0, state_1, notify_joint_properties=False)

    def export_step_outputs(self, state_in: newton.State, state_out: newton.State, dt: float) -> None:
        """Compute additional output data.

        Args:
            state_in: State before the final solver substep. Unused by this implementation.
            state_out: State after the final solver substep.
            dt: Duration of the simulated interval in seconds.
        """
        if self.outputs.body_acceleration:
            wp.launch(
                compute_body_accelerations,
                dim=self.model.body_count,
                inputs=[self.state_prev.body_qd, state_out.body_qd, 1.0 / dt],
                outputs=[self.observables.body_qdd],
                device=self.model.device,
            )
        # convert maximal coordinate to joint state
        self.eval_inverse_kinematics(state_out, state_out)

    def after_step(self, state: newton.State, dt: float) -> None:
        """Apply solver-specific postprocessing after each substep.

        Args:
            state: Newton state for the current simulation interval.
            dt: Duration of the simulated interval in seconds. Unused by this implementation.
        """
        # VBD solver overrides the current state, we need to manually store the previous timestep state
        self.state_prev.assign(state)

    def _check_observable(self, observable: str) -> bool:
        """Check if the solver supports the provided observable.

        Args:
            observable: Newton observable identifier to check.

        Returns:
            Whether the solver provides the requested observable directly.
        """
        # VBD Does not officially supports qdd, but it can be easily computed
        if observable == newton.solvers.SolverBase.ObservableKind.BODY_QDD:
            # We still want it to be removed from the observable list so newton won't try to compute it and error out
            return False
        from ..utils import newton_solver_to_solver_object

        solver_type = newton_solver_to_solver_object[self.config.solver_type]
        if not observable in solver_type.SUPPORTED_OBSERVABLES:
            carb.log_warn(
                f"[Newton] {observable} is not supported by {self.config.solver_type}, output will remain unavailable."
            )
            return False
        return True
