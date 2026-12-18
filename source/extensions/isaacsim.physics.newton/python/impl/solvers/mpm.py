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

"""Implicit MPM adaptation to Kit's scene and simulation lifecycle."""

from __future__ import annotations

import copy

import newton
from newton.solvers import SolverImplicitMPM
from pxr import Usd

from ..fabric import FabricManager
from ..newton_config import NewtonConfig
from .base import SolverAdapter


class MPMSolverAdapter(SolverAdapter):
    """Import one MPM scene, with fixed particle topology and static colliders.

    Args:
        config: Simulation configuration selecting the solver and requested outputs.
    """

    def __init__(self, config: NewtonConfig) -> None:
        super().__init__(config)
        self.supports_pose_writeback: bool = False
        self.requires_collision_pipeline: bool = False
        self.supports_cuda_graph: bool = False
        # MPM attaches variable-sized collider scratch arrays to each output state.
        # State.assign() cannot copy these into the other buffer. No particle tensor
        # view or captured graph borrows these buffers, so retain Newton's ping-pong.
        self.pin_state_buffers: bool = False
        self.supports_tensor_views: bool = False
        self.align_initial_joint_state: bool = False
        # We can't support resume simulation due to collider scratch array
        self.supports_simulation_resume: bool = False

    def prepare_stage(self, stage: Usd.Stage, scene_prim: Usd.Prim) -> Usd.Stage:
        """Translate Kit deformable schemas on a private import stage.

        Newton currently consumes the proposed PhysicsDeformableBodyAPI. Kit
        registers OmniPhysicsDeformableBodyAPI instead. Never author an unknown
        API, or duplicate physical properties, into the user's stage.

        Args:
            stage: USD stage supplying the scene to import.
            scene_prim: USD physics scene prim supplying solver configuration.

        Returns:
            Stage to import, which may be a private adapted copy of the source stage.

        Raises:
            ValueError: The stage does not contain exactly one physics scene, or an enabled deformable body
                sets kinematicEnabled or startsAsleep.
        """
        scenes = list(newton.usd.get_physics_scenes(stage))
        if len(scenes) != 1:
            raise ValueError("MPM currently requires exactly one PhysicsScene; mixed solvers are not supported")
        self._mpm_config = (
            copy.deepcopy(self.config.config)
            if self.config.config is not None
            else SolverImplicitMPM.Config.create_from_usd(scene_prim)
        )
        aliases = [
            prim
            for prim in stage.Traverse()
            if prim.HasAPI("OmniPhysicsDeformableBodyAPI")
            and "PhysicsDeformableBodyAPI" not in prim.GetMetadata("apiSchemas").GetAppliedItems()
        ]
        disabled = []
        for prim in stage.Traverse():
            metadata = prim.GetMetadata("apiSchemas")
            standard = metadata and "PhysicsDeformableBodyAPI" in metadata.GetAppliedItems()
            if not standard and not prim.HasAPI("OmniPhysicsDeformableBodyAPI"):
                continue
            prefix = "physics" if standard else "omniphysics"
            enabled = prim.GetAttribute(f"{prefix}:bodyEnabled" if standard else "omniphysics:deformableBodyEnabled")
            if enabled and enabled.Get() is False:
                disabled.append(prim.GetPath())
                continue
            for flag in ("kinematicEnabled", "startsAsleep"):
                attr = prim.GetAttribute(f"{prefix}:{flag}")
                if attr and attr.Get():
                    raise ValueError(f"{prim.GetPath()}: MPM does not yet support {flag}")
        if not aliases and not disabled:
            return stage
        imported = Usd.Stage.Open(stage.Flatten())
        for original in aliases:
            prim = imported.GetPrimAtPath(original.GetPath())
            prim.AddAppliedSchema("PhysicsDeformableBodyAPI")
            names = {
                "deformableBodyEnabled": "bodyEnabled",
                "kinematicEnabled": "kinematicEnabled",
                "startsAsleep": "startsAsleep",
                "mass": "mass",
            }
            for source, target in names.items():
                attr = original.GetAttribute(f"omniphysics:{source}")
                if attr and attr.HasAuthoredValue():
                    prim.CreateAttribute(f"physics:{target}", attr.GetTypeName(), custom=False).Set(attr.Get())
            owner = original.GetRelationship("omniphysics:simulationOwner")
            if owner:
                prim.CreateRelationship("physics:simulationOwner", custom=False).SetTargets(owner.GetTargets())
        # Newton's Points importer does not yet honor body-enable flags. Exclude
        # disabled bodies only from this private simulation stage, retaining the
        # user's visible geometry and all authored opinions.
        for path in disabled:
            imported.GetPrimAtPath(path).SetActive(False)
        return imported

    def prepare_builder(self, builder: newton.ModelBuilder) -> None:
        """Fail clearly instead of silently freezing unsupported bodies.

        Args:
            builder: Newton model builder being prepared for finalization.

        Raises:
            ValueError: The scene contains rigid bodies or joints, or contains no particles.
        """
        if builder.body_count or builder.joint_count:
            raise ValueError(
                "MPM supports static colliders only; remove rigid bodies and articulations from this scene"
            )
        if not builder.particle_count:
            raise ValueError("MPM scene has no enabled Points simulation geometry with a deformable body and MPM owner")

    def bind_model(self, model: newton.Model) -> None:
        """Validate the execution device; MPM owns its contact and history data.

        Args:
            model: Finalized Newton model used by this adapter.

        Raises:
            ValueError: The model is not on a CUDA device.
        """
        if not model.device.is_cuda:
            raise ValueError("Isaac Sim MPM currently requires a CUDA device")
        super().bind_model(model)

    def bind_fabric(self, fabric_manager: FabricManager, stage: Usd.Stage, parsing_results: dict[str]) -> None:
        """Bind particle geometry through the Fabric manager.

        Args:
            fabric_manager: Fabric manager receiving simulation geometry bindings.
            stage: USD stage supplying the scene to import.
            parsing_results: USD importer results, including prim-to-model index mappings.
        """
        fabric_manager.bind_particles(stage, parsing_results["path_particle_map"])

    def prepare_contacts(self, state: newton.State) -> None:
        """MPM samples colliders internally and accepts no external contact buffer.

        Args:
            state: Newton state for the current simulation interval. Unused by this implementation.
        """

    def _construct_solver(self, model: newton.Model) -> SolverImplicitMPM:
        return SolverImplicitMPM(model, self._mpm_config)

    def after_step(self, state: newton.State, dt: float) -> None:
        """Match Newton's MPM examples by projecting residual collider penetration.

        Args:
            state: Newton state for the current simulation interval.
            dt: Duration of the simulated interval in seconds.
        """
        if self.config.project_particles:
            self.solver.project_outside(state, state, dt)

    def validate_parsing_result(
        self, parsing_results: dict[str], scene_prim: Usd.Prim, builder: newton.ModelBuilder
    ) -> None:
        """Validate particle ownership and require supported Points geometry.

        Args:
            parsing_results: USD importer results, including prim-to-model index mappings.
            scene_prim: USD physics scene prim supplying solver configuration.
            builder: Newton model builder being prepared for finalization.

        Raises:
            ValueError: The particles are not owned by the selected physics scene, or some particles do not
                come from Points geometry.
        """
        if parsing_results.get("particle_scene_path") != str(scene_prim.GetPath()):
            raise ValueError("MPM particles must be owned by the selected MPM PhysicsScene")
        ranges = parsing_results["path_particle_map"]
        if sum(end - start for start, end in ranges.values()) != builder.particle_count:
            raise ValueError("MPM currently supports only Points simulation geometry; remove other deformables")
