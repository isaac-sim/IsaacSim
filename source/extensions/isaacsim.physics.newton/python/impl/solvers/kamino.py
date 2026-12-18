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

"""Kamino lifecycle, tensor synchronization, and solved-output adaptation."""

from __future__ import annotations

from copy import deepcopy

import carb
import newton
import warp as wp

from ..newton_config import NewtonConfig
from .base import SolverAdapter
from .kamino_kernels import (
    build_body_subtrees,
    compute_incoming_joint_wrenches,
    loop_connected_articulations,
    restore_tree_joint_state,
    restore_unselected_bodies,
    update_actuation_modes,
)


class KaminoSolverAdapter(SolverAdapter):
    """Keep Kamino history and constraint-layout details outside the stage.

    Args:
        config: Kamino configuration selected by the stage.
    """

    def __init__(self, config: NewtonConfig) -> None:
        super().__init__(config)
        self._loop_articulations: dict[int, set[int]] = {}
        self._tree_mask: wp.array | None = None
        self._force_snapshot: wp.array | None = None
        self._body_subtrees: tuple[wp.array, wp.array] | None = None
        self._use_internal_contacts = False

    def bind_model(self, model: newton.Model) -> None:
        """Detect closed loops, validate constraints, and prepare optional joint-wrench export.

        Args:
            model: Finalized Newton model used by this adapter.

        Raises:
            ValueError: The model contains mimic constraints.
        """
        if (model.joint_mimic_joint.numpy() >= 0).any():
            raise ValueError("Kamino does not support mimic constraints")
        self._loop_articulations = loop_connected_articulations(model)
        self._tree_mask = wp.array(
            [i not in self._loop_articulations for i in range(model.articulation_count)],
            dtype=wp.bool,
            device=model.device,
        )
        self.align_initial_joint_state = not self._loop_articulations
        super().bind_model(model)

    def initialize_solver(self) -> newton.solvers.SolverBase | None:
        """Construct the solver once, allowing adapters to initialize before contact allocation.

        Returns:
            The initialized Newton solver.
        """
        solver = super().initialize_solver()
        if self.outputs.link_incoming_joint_force:
            self.prepare_joint_force_output()
        return solver

    def prepare_joint_force_output(self) -> bool:
        """Allocate adapter-computed tree wrenches without replacing an existing force buffer.

        Returns:
            True, since tree-joint wrenches are computed by the adapter.

        Example:

        .. code-block:: python

            >>> enabled = adapter.prepare_joint_force_output()
        """
        if self.body_parent_f is not None:
            return True
        if self._body_subtrees is None:
            excluded = set().union(*self._loop_articulations.values())
            self._body_subtrees = build_body_subtrees(self.model, excluded)
        self.observables.body_parent_f = wp.zeros_like(self.model.body_qd)
        self.outputs.link_incoming_joint_force = True
        return True

    def prepare_states(self, state_0: newton.State, state_1: newton.State) -> None:
        """Construct before contact allocation and allocate history in both state buffers.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer.
        """
        self.initialize_solver()
        config = self.config.config
        self._use_internal_contacts = config is not None and config.use_collision_detector
        self._force_snapshot = wp.empty_like(state_0.body_f)
        for state in (state_0, state_1):
            self._reset_preserving_forces(state, newton.solvers.SolverKamino.ResetConfig.preserve())

    def prepare_contacts(self, state: newton.State) -> newton.Contacts | None:
        """Reuse external contacts across substeps, or defer to the explicitly enabled internal detector.

        Args:
            state: Newton state for the current simulation interval.

        Returns:
            Contact buffer retained for the solver and requested observables.
        """
        if self._use_internal_contacts:
            # We still need to export contacts for the observable. But Kamino will handle the collision detection
            return self.contacts
        return super().prepare_contacts(state)

    def _reset_preserving_forces(self, state: newton.State, config: newton.solvers.SolverKamino.ResetConfig) -> None:
        """Reset solver history without consuming forces submitted through tensor APIs.

        Args:
            state: Newton state for the current simulation interval.
            config: Kamino reset configuration controlling retained solver history.
        """
        wp.copy(self._force_snapshot, state.body_f)
        try:
            self.solver.reset(state, config=config)
        finally:
            wp.copy(state.body_f, self._force_snapshot)

    def eval_forward_kinematics(
        self,
        state_0: newton.State,
        state_1: newton.State,
        notify_joint_properties: bool = True,
        articulation_indices: list[int] | None = None,
    ) -> bool:
        """Apply tree coordinates and solve only the requested loop-connected mechanisms.

        Kamino FK uses actuated coordinates. Independent trees must use Newton FK
        so their passive coordinates remain writable even when another mechanism loops.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer.
            notify_joint_properties: Whether to notify the solver that joint properties changed.
            articulation_indices: Articulation indices requested by the tensor operation; None denotes all articulations.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        if notify_joint_properties:
            self.solver.notify_model_changed(newton.ModelFlags.JOINT_PROPERTIES)
        state_1.assign(state_0)
        selected = self._loop_articulations.keys() if articulation_indices is None else articulation_indices
        loop_bodies = set().union(*(self._loop_articulations.get(i, set()) for i in selected))
        if loop_bodies:
            self._reset_preserving_forces(state_0, newton.solvers.SolverKamino.ResetConfig.from_joints())
            # Upstream FK selects worlds, not individual mechanisms within a world.
            # Restore every unrelated mechanism before refreshing solver history.
            mask = wp.array(
                [i in loop_bodies for i in range(self.model.body_count)], dtype=wp.bool, device=self.model.device
            )
            wp.launch(
                restore_unselected_bodies,
                dim=self.model.body_count,
                inputs=[mask, state_1.body_q, state_1.body_qd],
                outputs=[state_0.body_q, state_0.body_qd],
                device=self.model.device,
            )
        newton.eval_fk(self.model, state_1.joint_q, state_1.joint_qd, state_0, mask=self._tree_mask)
        self._reset_preserving_forces(state_0, newton.solvers.SolverKamino.ResetConfig.preserve())
        # Reset derives angles from poses, discarding complete revolutions. Keep the
        # submitted tree coordinates and velocities, including passive DOFs.
        wp.launch(
            restore_tree_joint_state,
            dim=self.model.joint_count,
            inputs=[
                self._tree_mask,
                self.model.joint_articulation,
                self.model.joint_q_start,
                self.model.joint_qd_start,
                state_1.joint_q,
                state_1.joint_qd,
            ],
            outputs=[state_0.joint_q, state_0.joint_qd],
            device=self.model.device,
        )
        wp.copy(state_0.joint_q_prev, state_0.joint_q)
        state_1.assign(state_0)
        return True

    def eval_inverse_kinematics(self, state_0: newton.State, state_1: newton.State) -> bool:
        """Preserve edited body state and queued forces while resetting solver history.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        self._reset_preserving_forces(state_0, newton.solvers.SolverKamino.ResetConfig.preserve())
        state_1.assign(state_0)
        return True

    def sync_joint_state(
        self, state_0: newton.State, state_1: newton.State, articulation_indices: list[int] | None = None
    ) -> bool:
        """Apply joint-state writes and invalidate captured solver history.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer.
            articulation_indices: Articulation indices requested by the tensor operation; None denotes all articulations.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        return self.eval_forward_kinematics(
            state_0, state_1, notify_joint_properties=False, articulation_indices=articulation_indices
        )

    def notify_body_inertial_properties_changed(self) -> bool:
        """Refresh derived inertia, joint frames, and geometry after inertial-property tensor edits.

        Returns:
            Whether captured physics graphs must be invalidated after the inertia update.
        """
        self.solver.notify_model_changed(newton.ModelFlags.BODY_INERTIAL_PROPERTIES)
        return True

    def notify_joint_dof_properties_changed(
        self, state_0: newton.State, state_1: newton.State, actuation_dofs: list[int] | None = None
    ) -> bool:
        """Update actuation and rebuild changed constraint layouts without replacing native tensor buffers.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer.
            actuation_dofs: DOF indices whose actuation modes should be refreshed; None or an empty list requests no mode refresh.

        Returns:
            Whether captured physics graphs must be invalidated after the joint update.

        Raises:
            RuntimeError: The solver rejects the update for a reason other than requiring solver recreation.
        """
        if actuation_dofs:
            wp.launch(
                update_actuation_modes,
                dim=len(actuation_dofs),
                inputs=[
                    wp.array(actuation_dofs, dtype=wp.int32, device=self.model.device),
                    self.model.joint_target_ke,
                    self.model.joint_target_kd,
                ],
                outputs=[self.model.joint_target_mode],
                device=self.model.device,
            )
        try:
            self.solver.notify_model_changed(newton.ModelFlags.JOINT_DOF_PROPERTIES)
        except RuntimeError as error:
            if "recreate SolverKamino" not in str(error):
                raise
            # Warning: repeatly triggering the solver recreation will lead to excessive GPU memory use
            # Keep model/state/control buffers alive: native tensor views cache their pointers.
            joint_q = wp.clone(state_0.joint_q)
            joint_qd = wp.clone(state_0.joint_qd)
            # Keep the arrays cached for tensor view
            if self.outputs.link_incoming_joint_force:
                body_parent_f = self.observables.body_parent_f
            if self.outputs.body_acceleration:
                body_qdd = self.observables.body_qdd
            if self.outputs.contact_forces:
                contact_f = self.observables.contact_f
            self.solver = None
            self.initialize_solver()
            if self.outputs.link_incoming_joint_force:
                self.observables.body_parent_f = body_parent_f
            if self.outputs.body_acceleration:
                self.observables.body_qdd = body_qdd
            if self.outputs.contact_forces:
                self.observables.contact_f = contact_f
            # Changed constraint counts require new warm-start multiplier containers.
            for state in (state_0, state_1):
                for attribute in ("joint_lambdas", "joint_lambdas_dyn", "joint_lambdas_f", "joint_lambdas_tau"):
                    if hasattr(state, attribute):
                        delattr(state, attribute)
                self._reset_preserving_forces(state, newton.solvers.SolverKamino.ResetConfig.preserve())
            wp.copy(state_0.joint_q, joint_q)
            wp.copy(state_0.joint_qd, joint_qd)
            self.eval_forward_kinematics(state_0, state_1, notify_joint_properties=False, articulation_indices=[])
        return True

    def export_step_outputs(self, state_in: newton.State, state_out: newton.State, dt: float) -> None:
        """Populate accelerations and requested tree-joint wrenches without collision detection.

        Args:
            state_in: State before the final solver substep.
            state_out: State after the final solver substep.
            dt: Duration of the simulated interval in seconds. Unused by this implementation.
        """
        if self.body_parent_f is not None and self._body_subtrees is not None:
            bodies = self.solver._solver_kamino._data.bodies
            wp.launch(
                compute_incoming_joint_wrenches,
                dim=self.model.body_count,
                inputs=[
                    *self._body_subtrees,
                    state_in.body_q,
                    state_out.body_q,
                    self.model.body_com,
                    bodies.w_a_i,
                    bodies.w_j_i,
                    bodies.w_f_i,
                    bodies.w_l_i,
                ],
                outputs=[self.observables.body_parent_f],
                device=self.model.device,
            )

    def validate_articulation_dynamics(self, articulation_indices: list[int]) -> None:
        """Reject only views that include loop-connected mechanisms.

        Args:
            articulation_indices: Articulation indices requested by the tensor operation.

        Raises:
            NotImplementedError: A requested articulation is part of a closed-loop mechanism.
        """
        if any(i in self._loop_articulations for i in articulation_indices):
            raise NotImplementedError(
                "Articulation dynamics tensors are unavailable for Kamino closed-loop articulations"
            )

    def validate_joint_force_output(self, articulation_indices: list[int]) -> None:
        """Tree incoming wrenches cannot represent a loop's multiple reaction paths.

        Args:
            articulation_indices: Articulation indices requested by the tensor operation.

        Raises:
            NotImplementedError: A requested articulation is part of a closed-loop mechanism.
        """
        if any(i in self._loop_articulations for i in articulation_indices):
            raise NotImplementedError("Incoming joint forces are unavailable for Kamino closed-loop articulations")

    def _construct_solver(self, model: newton.Model) -> newton.solvers.SolverBase:
        options = self._solver_kwargs()
        config = options.pop("config", None)
        if config is None:
            config = newton.solvers.SolverKamino.Config.from_model(model, use_fk_solver=bool(self._loop_articulations))
        else:
            config = deepcopy(config)
        solver = newton.solvers.SolverKamino(model, config=config, **options)
        if model.device.is_cpu and config.use_fk_solver:
            # Newton 1.6.1 FK masks passive counts through NumPy views, mutating its CPU
            # model. Restore structural counts before tensor property notifications.
            q_starts = model.joint_q_start.numpy()
            qd_starts = model.joint_qd_start.numpy()
            solver._model_kamino.joints.num_coords.assign(q_starts[1:] - q_starts[:-1])
            solver._model_kamino.joints.num_dofs.assign(qd_starts[1:] - qd_starts[:-1])
        return solver

    def _check_observable(self, observable: str) -> bool:
        """Check if the solver supports the provided observable.

        Args:
            observable: Newton observable identifier to check.

        Returns:
            Whether the solver provides the requested observable directly.
        """
        # Kamino Does not officially supports parent_force, but we are comping it ourselves
        if observable == newton.solvers.SolverBase.ObservableKind.BODY_PARENT_F:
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
