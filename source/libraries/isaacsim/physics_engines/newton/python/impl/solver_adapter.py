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

"""Adapt supported solvers without importing optional runtimes at module import time."""

from __future__ import annotations

from dataclasses import replace
from typing import TYPE_CHECKING, ClassVar

from isaacsim.common.logging import Logger
from isaacsim.common.profiling import ovpc

from .solver_config import (
    FeatherstoneSolverConfig,
    MuJoCoSolverConfig,
    SolverConfig,
    XPBDSolverConfig,
)

if TYPE_CHECKING:
    from types import ModuleType

    import newton
    from newton.solvers import SolverBase, SolverMuJoCo

    from .newton_config import NewtonSolverOutputConfig

_log = Logger("isaacsim.physics_engines.newton.impl")


class SolverAdapter:
    """Own solver-specific model preparation, observable allocation, and contact policy.

    Args:
        config: Solver family and constructor settings.
        solver_class: Newton solver implementation selected by the configuration.
    """

    #: Whether stepping requires recovery of generalized coordinates from body state.
    is_maximal: ClassVar[bool] = False

    def __init__(self, config: SolverConfig, solver_class: type[SolverBase]) -> None:
        self.config = config
        self.solver_class = solver_class
        self.solver: SolverBase | None = None

    @property
    def supports_cuda_graph(self) -> bool:
        """Return whether the solver's stepping policy supports CUDA capture.

        Returns:
            True when the solver can replay a captured physics step.
        """
        return True

    def prepare_import(self, builder: newton.ModelBuilder) -> None:
        """Register solver attributes before importing authored values.

        Args:
            builder: Builder that will receive the imported scene.
        """
        self.solver_class.register_custom_attributes(builder)

    def prepare_builder(self, builder: newton.ModelBuilder) -> None:
        """Prepare the imported builder before finalization.

        Args:
            builder: Builder containing the imported scene.
        """

    def initialize_solver(self, model: newton.Model, pipeline: newton.CollisionPipeline) -> SolverBase:
        """Construct the solver after collision capacity is known.

        Args:
            model: Finalized model used by the solver.
            pipeline: Collision pipeline providing the initial contact capacity.

        Returns:
            Initialized Newton solver.
        """
        self.solver = self.solver_class(model, **vars(self.config))
        return self.solver

    def required_contact_capacity(self) -> int:
        """Return the minimum contact capacity required by this solver.

        Returns:
            Required contact count, or zero when the solver imposes no minimum.
        """
        return 0

    def allocate_observables(
        self, solver_outputs: NewtonSolverOutputConfig, contacts: newton.Contacts | None
    ) -> SolverBase.Observables:
        """Allocate observables for the outputs this solver can publish.

        Unsupported outputs are omitted. The returned container is valid even when every requested output is omitted.

        Args:
            solver_outputs: Requested solver-computed outputs.
            contacts: Contact buffer used when contact forces are requested.

        Returns:
            Observables for the requested outputs this solver can publish.

        Raises:
            RuntimeError: If contact forces are requested without a contact buffer.
        """
        import newton

        ObservableKind = newton.solvers.SolverBase.ObservableKind

        kinds: set[str] = {ObservableKind.BODY_QDD}
        if solver_outputs.contact_forces:
            kinds.add(ObservableKind.CONTACT_F)
        if solver_outputs.link_incoming_joint_force:
            kinds.add(ObservableKind.BODY_PARENT_F)

        # Keep only the kinds this solver instance supports.
        kinds.intersection_update(self.solver.supported_observables)

        if ObservableKind.CONTACT_F in kinds:
            if contacts is None:
                raise RuntimeError("Contacts buffer is not allocated while contact forces are requested")
            observables = self.solver.observables(kinds, contacts=contacts)
        else:
            observables = self.solver.observables(kinds)

        return observables

    def prepare_contacts(
        self, pipeline: newton.CollisionPipeline, state: newton.State, contacts: newton.Contacts
    ) -> None:
        """Detect contacts once per outer physics step.

        Args:
            pipeline: Collision pipeline used for detection.
            state: Current simulation state.
            contacts: Contact buffer to populate.
        """
        pipeline.collide(state, contacts)

    def export_contacts(self, contacts: newton.Contacts, observables: SolverBase.Observables | None) -> None:
        """Export solved contact reactions after the last substep.

        Args:
            contacts: Contact buffer receiving solved reactions.
            observables: Solver outputs for this frame.
        """


class XPBDSolverAdapter(SolverAdapter):
    """Recover generalized coordinates after maximal-coordinate stepping."""

    is_maximal = True


class FeatherstoneSolverAdapter(SolverAdapter):
    """Preserve Featherstone's body-order and particle-coloring requirements."""

    def prepare_builder(self, builder: newton.ModelBuilder) -> None:
        """Align child-body and joint indices before finalization.

        Args:
            builder: Imported builder to reorder and color for the solver.
        """
        from .featherstone import order_bodies_by_joint

        order_bodies_by_joint(builder)
        if builder.particle_count:
            builder.color(include_bending=True)


class MuJoCoSolverAdapter(SolverAdapter):
    """Configure MuJoCo initialization and contact ownership."""

    config: MuJoCoSolverConfig
    solver_class: type[SolverMuJoCo]
    solver: SolverMuJoCo | None

    @property
    def supports_cuda_graph(self) -> bool:
        """Allow capture for MuJoCo Warp with a fixed state-synchronization policy.

        Returns:
            True for MuJoCo Warp when state is synchronized every step or never.
        """
        settings = self.solver if self.solver is not None else self.config
        # Periodic synchronization branches on a Python counter that does not advance during graph replay.
        return not settings.use_mujoco_cpu and settings.update_data_interval in (0, 1)

    def prepare_import(self, builder: newton.ModelBuilder) -> None:
        """Register MuJoCo attributes and default friction impedance.

        Args:
            builder: Builder that will receive the imported scene.
        """
        from .mujoco import use_near_rigid_friction_impedance

        super().prepare_import(builder)
        use_near_rigid_friction_impedance(builder)

    @ovpc.profile(
        name="MuJoCoSolverAdapter.initialize_solver",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def initialize_solver(self, model: newton.Model, pipeline: newton.CollisionPipeline) -> SolverMuJoCo:
        """Size MuJoCo from the collision pipeline and use its native sparse-capacity reservation.

        Args:
            model: Finalized model used by the solver.
            pipeline: Collision pipeline providing the initial contact capacity.

        Returns:
            Initialized MuJoCo solver.
        """
        config = self.config

        if config.use_mujoco_cpu and not config.use_mujoco_contacts:
            _log.warning(
                "The pure MuJoCo backend always uses MuJoCo contact computation, "
                "so the `use_mujoco_contacts` flag is ignored."
            )
            config = replace(config, use_mujoco_contacts=True)

        if config.nconmax is None:
            config = replace(config, nconmax=pipeline.rigid_contact_max)

        self.solver = self.solver_class(model, **vars(config))
        return self.solver

    def required_contact_capacity(self) -> int:
        """Reserve enough contacts for both configured and reported capacities.

        Returns:
            Minimum capacity needed by the initialized solver.

        Raises:
            RuntimeError: If the solver has not been initialized.
        """
        if self.solver is None:
            raise RuntimeError("Initialize the solver before querying contact capacity")
        reported = self.solver.get_max_contact_count()
        return max(self.config.nconmax or 0, reported)

    def prepare_contacts(
        self, pipeline: newton.CollisionPipeline, state: newton.State, contacts: newton.Contacts
    ) -> None:
        """Detect Newton contacts only when MuJoCo does not own collision.

        Args:
            pipeline: Collision pipeline used for external detection.
            state: Current simulation state.
            contacts: Contact buffer to populate when external collision is enabled.
        """
        # The pure MuJoCo backend only supports MuJoCo contact computation, so skip the Newton collision detection.
        if not self.config.use_mujoco_cpu and not self.config.use_mujoco_contacts:
            super().prepare_contacts(pipeline, state, contacts)

    @ovpc.profile(
        name="MuJoCoSolverAdapter.export_contacts",
        category="isaacsim.physics_engines.newton",
        modes=ovpc.InstrumentationMode.NVTX,
    )
    def export_contacts(self, contacts: newton.Contacts, observables: SolverBase.Observables | None) -> None:
        """Copy MuJoCo contact geometry when contact forces were not published.

        When Newton owns collision, geometry already comes from the collision pipeline.
        Native MuJoCo always owns collision, independently of the configured contact-source flag.

        Args:
            contacts: Contact buffer receiving MuJoCo geometry.
            observables: Solver outputs from the step, or None when none were allocated.
        """
        import newton

        if (self.solver.use_mujoco_cpu or self.config.use_mujoco_contacts) and not (
            observables is not None and observables.is_requested(newton.solvers.SolverBase.ObservableKind.CONTACT_F)
        ):
            self.solver.update_contacts(contacts)


def create_solver_adapter(config: SolverConfig, solvers: ModuleType) -> SolverAdapter:
    """Select an adapter from a supported solver configuration.

    Args:
        config: Solver family and constructor settings.
        solvers: Newton solver module providing the selected implementation.

    Returns:
        Adapter for the configured solver family.

    Raises:
        ValueError: If the solver configuration is unsupported.
    """
    if isinstance(config, MuJoCoSolverConfig):
        return MuJoCoSolverAdapter(config, solvers.SolverMuJoCo)
    if isinstance(config, XPBDSolverConfig):
        return XPBDSolverAdapter(config, solvers.SolverXPBD)
    if isinstance(config, FeatherstoneSolverConfig):
        return FeatherstoneSolverAdapter(config, solvers.SolverFeatherstone)
    raise ValueError(f"Unexpected solver config: {type(config).__name__}")
