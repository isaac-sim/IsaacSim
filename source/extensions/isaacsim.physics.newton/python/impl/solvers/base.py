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

"""Default Newton solver lifecycle used by the Isaac Sim stage adapter."""

from __future__ import annotations

import copy
from collections.abc import Iterable

import carb
import newton
import warp as wp
from newton.usd import SchemaResolverNewton, SchemaResolverPhysx
from pxr import Usd

from .._warning_logging import _log_python_warnings
from ..fabric import FabricManager
from ..newton_config import NewtonConfig


class SolverAdapter:
    """Adapt a Newton solver to stage initialization, contacts, and tensor updates.

    The adapter owns solver-specific derived state. It never owns the stage, its
    state buffers, or its CUDA graph. Tensor update hooks return whether the tensor integration
    must invalidate the stage graph; the supplied model and state buffers remain alive.

    Initialization follows USD registration, builder preprocessing, model binding,
    state preparation, then solver construction. State preparation may construct
    the solver early when its history must exist before contact allocation.

    Args:
        config: Solver configuration selected by the stage.
    """

    def __init__(self, config: NewtonConfig) -> None:
        self.supports_pose_writeback = True
        self.align_initial_joint_state: bool = True
        self.requires_collision_pipeline: bool = True
        self.supports_cuda_graph: bool = True
        self.pin_state_buffers: bool = True
        self.supports_tensor_views: bool = True
        self.supports_simulation_resume: bool = True
        self.config = copy.deepcopy(config.solver_cfg)
        self.collision_config = copy.deepcopy(config.collision_cfg)
        self.outputs = copy.deepcopy(config.solver_outputs)
        self.model: newton.Model | None = None
        self.solver: newton.solvers.SolverBase | None = None
        self.collision_pipeline: newton.CollisionPipeline | None = None
        self.contacts: newton.Contacts | None = None
        self.observable_list = []

    def prepare_stage(self, stage: Usd.Stage, scene_prim: Usd.Prim) -> Usd.Stage:
        """Return the USD stage to import, allowing private schema adaptation.

        Args:
            stage: USD stage supplying the scene to import.
            scene_prim: USD physics scene prim supplying solver configuration. Unused by this implementation.

        Returns:
            Stage to import, which may be a private adapted copy of the source stage.
        """
        return stage

    def schema_resolvers(self) -> list[object]:
        """Return the USD schema resolvers accepted by this solver.

        Returns:
            Ordered USD schema resolvers accepted by the solver.
        """
        return [SchemaResolverNewton(), SchemaResolverPhysx()]

    def register_custom_attributes(self, builder: newton.ModelBuilder) -> None:
        """Register the solver's USD attributes before parsing the stage.

        Args:
            builder: Newton model builder being prepared for finalization.
        """
        from ..utils import newton_solver_to_solver_object

        newton_solver_to_solver_object[self.config.solver_type].register_custom_attributes(builder)

    def prepare_builder(self, builder: newton.ModelBuilder) -> None:
        """Apply any solver preprocessing before finalizing the model.

        Args:
            builder: Newton model builder being prepared for finalization. Unused by this implementation.
        """

    def bind_model(self, model: newton.Model) -> None:
        """Validate the finalized model and request supported state outputs.

        Args:
            model: Finalized Newton model used by this adapter.
        """
        self.model = model
        if self.requires_collision_pipeline or self.outputs.contact_forces:
            self.collision_pipeline = self._build_collision_pipeline(self.model)
            self.contacts = self.collision_pipeline.contacts()
        else:
            self.collision_pipeline = None
            self.contacts = None
        # register observables
        self.observable_list = []
        if self.outputs.link_incoming_joint_force:
            self.observable_list.append(newton.solvers.SolverBase.ObservableKind.BODY_PARENT_F)
        if self.outputs.body_acceleration:
            self.observable_list.append(newton.solvers.SolverBase.ObservableKind.BODY_QDD)
        if self.outputs.contact_forces:
            self.observable_list.append(newton.solvers.SolverBase.ObservableKind.CONTACT_F)
        self.observable_list = self._check_observables(self.observable_list)

    def bind_fabric(self, fabric_manager: FabricManager, stage: Usd.Stage, parsing_results: dict[str]) -> None:
        """Bind with fabric manager if needed.

        Args:
            fabric_manager: Fabric manager receiving simulation geometry bindings. Unused by this implementation.
            stage: USD stage supplying the scene to import. Unused by this implementation.
            parsing_results: USD importer results, including prim-to-model index mappings. Unused by this implementation.
        """

    def prepare_joint_force_output(self) -> bool:
        """Enable joint-force observables while preserving arrays cached by tensor views.

        Returns:
            Whether the configured solver supports incoming joint wrenches.

        Example:

        .. code-block:: python

            >>> enabled = adapter.prepare_joint_force_output()
        """
        if self.body_parent_f is not None:
            return True
        kind = newton.solvers.SolverBase.ObservableKind.BODY_PARENT_F
        if kind not in self.solver.supported_observables:
            return False
        observables = self.solver.observables([*self.observable_list, kind], contacts=self.contacts)
        # Existing tensor views retain these arrays, including adapter-computed accelerations.
        observables.body_qdd = self.observables.body_qdd
        observables.contact_f = self.observables.contact_f
        self.observables = observables
        self.observable_list.append(kind)
        self.outputs.link_incoming_joint_force = True
        return True

    def prepare_states(self, state_0: newton.State, state_1: newton.State) -> None:
        """Prepare solver state before collision-pipeline allocation when required.

        Args:
            state_0: First Newton state buffer. Unused by this implementation.
            state_1: Second Newton state buffer. Unused by this implementation.
        """

    def initialize_solver(self) -> newton.solvers.SolverBase | None:
        """Construct the solver once, allowing adapters to initialize before contact allocation.

        Returns:
            The initialized Newton solver.

        Raises:
            RuntimeError: No model has been bound.
        """
        if self.model is None:
            raise RuntimeError("Bind a model before initializing the solver.")
        if self.solver is None:
            with _log_python_warnings():
                self.solver = self._construct_solver(self.model)

            self.observables = self.solver.observables(self.observable_list, contacts=self.contacts)
        return self.solver

    @property
    def contact_f(self) -> wp.array[wp.spatial_vector] | None:
        """Return the contact froce array."""
        if self.observables:
            return self.observables.contact_f
        return None

    @property
    def body_parent_f(self) -> wp.array[wp.spatial_vector] | None:
        """Return the parent force array."""
        if self.observables:
            return self.observables.body_parent_f
        return None

    @property
    def body_qdd(self) -> wp.array[wp.spatial_vector] | None:
        """Return the body acceleration array."""
        if self.observables:
            return self.observables.body_qdd
        return None

    def prepare_contacts(self, state: newton.State) -> newton.Contacts | None:
        """Detect external contacts once per physics frame, before any substeps.

        Args:
            state: Newton state for the current simulation interval.

        Returns:
            Contact buffer retained for the solver and requested observables.
        """
        self.collision_pipeline.collide(state, self.contacts)
        return self.contacts

    def after_step(self, state: newton.State, dt: float) -> None:
        """Apply solver-specific postprocessing after each substep.

        Args:
            state: Newton state for the current simulation interval. Unused by this implementation.
            dt: Duration of the simulated interval in seconds. Unused by this implementation.
        """

    def export_step_outputs(self, state_in: newton.State, state_out: newton.State, dt: float) -> None:
        """Fill optional tensor outputs after the final solver substep.

        Args:
            state_in: State before the final solver substep. Unused by this implementation.
            state_out: State after the final solver substep. Unused by this implementation.
            dt: Duration of the simulated interval in seconds. Unused by this implementation.
        """

    def eval_forward_kinematics(
        self,
        state_0: newton.State,
        state_1: newton.State,
        notify_joint_properties: bool = True,
        articulation_indices: list[int] | None = None,
    ) -> bool:
        """Apply body state from joint coordinates and report whether to invalidate the graph.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer. Unused by this implementation.
            notify_joint_properties: Whether to notify the solver that joint properties changed. Unused by this implementation.
            articulation_indices: Articulation indices requested by the tensor operation; None denotes all articulations. Unused by this implementation.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        newton.eval_fk(self.model, state_0.joint_q, state_0.joint_qd, state_0)
        return False

    def eval_inverse_kinematics(self, state_0: newton.State, state_1: newton.State) -> bool:
        """Apply joint state from body poses and report whether to invalidate the graph.

        Args:
            state_0: First Newton state buffer.
            state_1: Second Newton state buffer. Unused by this implementation.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        newton.eval_ik(self.model, state_0, state_0.joint_q, state_0.joint_qd)
        return False

    def sync_joint_state(
        self, state_0: newton.State, state_1: newton.State, articulation_indices: list[int] | None = None
    ) -> bool:
        """Synchronize tensor joint-state writes when required by the solver.

        Args:
            state_0: First Newton state buffer. Unused by this implementation.
            state_1: Second Newton state buffer. Unused by this implementation.
            articulation_indices: Articulation indices requested by the tensor operation; None denotes all articulations. Unused by this implementation.

        Returns:
            Whether captured physics graphs must be invalidated after the state update.
        """
        return False

    def notify_model_properties_changed(self) -> bool:
        """Refresh derived model properties after edits such as runtime gravity changes.

        Returns:
            Whether captured physics graphs must be invalidated after the model update.
        """
        self.solver.notify_model_changed(newton.ModelFlags.MODEL_PROPERTIES)
        return False

    def validate_joint_force_output(self, articulation_indices: list[int]) -> None:
        """Reject joint-force queries that cannot represent the selected mechanism.

        Args:
            articulation_indices: Articulation indices requested by the tensor operation. Unused by this implementation.
        """

    def notify_body_inertial_properties_changed(self) -> bool:
        """Refresh derived inertia when required and report whether to invalidate the graph.

        Returns:
            Whether captured physics graphs must be invalidated after the inertia update.
        """
        self.solver.notify_model_changed(newton.ModelFlags.BODY_INERTIAL_PROPERTIES)
        return False

    def notify_joint_dof_properties_changed(
        self, state_0: newton.State, state_1: newton.State, actuation_dofs: list[int] | None = None
    ) -> bool:
        """Refresh joint properties after tensor edits and report whether to invalidate the graph.

        Args:
            state_0: First Newton state buffer. Unused by this implementation.
            state_1: Second Newton state buffer. Unused by this implementation.
            actuation_dofs: DOF indices whose actuation modes should be refreshed; None or an empty list requests no mode refresh. Unused by this implementation.

        Returns:
            Whether captured physics graphs must be invalidated after the joint update.
        """
        self.solver.notify_model_changed(newton.ModelFlags.JOINT_DOF_PROPERTIES)
        return False

    def validate_articulation_dynamics(self, articulation_indices: list[int]) -> None:
        """Reject unsupported articulation dynamics queries before their kernels run.

        Args:
            articulation_indices: Articulation indices requested by the tensor operation. Unused by this implementation.
        """

    def validate_parsing_result(
        self, parsing_results: dict[str], scene_prim: Usd.Prim, builder: newton.ModelBuilder
    ) -> None:
        """Provide a solver-specific hook for validating the imported scene.

        Args:
            parsing_results: USD importer results, including prim-to-model index mappings. Unused by this implementation.
            scene_prim: USD physics scene prim supplying solver configuration. Unused by this implementation.
            builder: Newton model builder being prepared for finalization. Unused by this implementation.
        """

    def _solver_kwargs(self) -> dict[str, object]:
        options = vars(self.config).copy()
        options.pop("solver_type")
        options.pop("num_substeps", None)
        return options

    def _construct_solver(self, model: newton.Model) -> newton.solvers.SolverBase:
        from ..utils import newton_solver_to_solver_object

        return newton_solver_to_solver_object[self.config.solver_type](model, **self._solver_kwargs())

    def _build_collision_pipeline(self, model: newton.Model) -> newton.CollisionPipeline:
        """Build the collision pipeline from runtime configuration.

        Args:
            model: Finalized Newton model.

        Returns:
            Configured collision pipeline instance.
        """
        from newton.geometry import HydroelasticSDF

        cc = self.collision_config
        flags = model.shape_flags.numpy()
        has_hydro = bool((flags & int(newton.ShapeFlags.HYDROELASTIC)).any())

        sdf_cfg = None
        if has_hydro and cc.hydroelastic.enabled:
            h = cc.hydroelastic
            sdf_cfg = HydroelasticSDF.Config(
                reduce_contacts=h.reduce_contacts,
                buffer_fraction=h.buffer_fraction,
                buffer_mult_broad=h.buffer_mult_broad,
                buffer_mult_iso=h.buffer_mult_iso,
                buffer_mult_contact=h.buffer_mult_contact,
                normal_matching=h.normal_matching,
                anchor_contact=h.anchor_contact,
                output_contact_surface=h.output_contact_surface,
                mc_edge_clamp_min=h.mc_edge_clamp_min,
            )

        # CollisionPipeline builds the hydroelastic narrow phase whenever any
        # shape carries the HYDROELASTIC flag, independent of
        # sdf_hydroelastic_config. Honor a runtime opt-out by masking the flag
        # for construction only, then restoring it so the parsed model is unchanged.
        saved_flags = None
        if has_hydro and not cc.hydroelastic.enabled:
            saved_flags = model.shape_flags
            hydro_bit = flags.dtype.type(int(newton.ShapeFlags.HYDROELASTIC))
            model.shape_flags = wp.array(
                flags & ~hydro_bit,
                dtype=saved_flags.dtype,
                device=saved_flags.device,
            )

        try:
            return newton.CollisionPipeline(
                model,
                rigid_contact_max=cc.rigid_contact_max,
                broad_phase=cc.broad_phase,
                sdf_hydroelastic_config=sdf_cfg,
            )
        finally:
            if saved_flags is not None:
                model.shape_flags = saved_flags

    def _check_observable(self, observable: str) -> bool:
        """Check if the solver supports the provided observable.

        Args:
            observable: Newton observable identifier to check.

        Returns:
            Whether the solver provides the requested observable directly.
        """
        from ..utils import newton_solver_to_solver_object

        solver_type = newton_solver_to_solver_object[self.config.solver_type]
        if not observable in solver_type.SUPPORTED_OBSERVABLES:
            carb.log_warn(
                f"[Newton] {observable} is not supported by {self.config.solver_type}, output will remain unavailable."
            )
            return False
        return True

    def _check_observables(self, observables: Iterable[str]) -> Iterable[str]:
        """Check if the solver supports the provided observables, if not, provide a warning then remove the observable.

        Args:
            observables: Observable identifiers to filter in place.

        Returns:
            The supplied sequence after unsupported observables have been removed.
        """
        observables[:] = [item for item in observables if self._check_observable(item)]
        return observables
