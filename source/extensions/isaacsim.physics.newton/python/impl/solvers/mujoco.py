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

"""MuJoCo solver initialization and contact-export policy."""

from __future__ import annotations

import newton
import numpy as np
from newton.usd import SchemaResolverMjc, SchemaResolverNewton, SchemaResolverPhysx

from .base import SolverAdapter


class MuJoCoSolverAdapter(SolverAdapter):
    """Adapt native MuJoCo and MuJoCo Warp to Newton stage lifecycle hooks.

    Args:
        config: Simulation configuration selecting the solver and requested outputs.
    """

    def __init__(self, config: NewtonConfig) -> None:
        super().__init__(config)
        if self.config.use_mujoco_cpu:
            self.supports_cuda_graph = False
        # sync up the max contact for external contact construct and mujoco internal contact construct
        if self.collision_config.rigid_contact_max:
            max_contact = max(self.collision_config.rigid_contact_max, self.config.nconmax)
            self.collision_config.rigid_contact_max = max_contact
            self.config.nconmax = max_contact
        else:
            self.collision_config.rigid_contact_max = self.config.nconmax

    def schema_resolvers(self) -> list[object]:
        """Accept MuJoCo attributes in addition to shared Newton and PhysX attributes.

        Returns:
            Ordered USD schema resolvers accepted by the solver.
        """
        return [SchemaResolverNewton(), SchemaResolverMjc(), SchemaResolverPhysx()]

    def bind_model(self, model: newton.Model) -> None:
        """Validate the model and reserve drive slots for runtime tensor gain updates.

        Args:
            model: Finalized Newton model used by this adapter.

        Raises:
            RuntimeError: The model has no joints.
        """
        if model.joint_count == 0:
            raise RuntimeError(
                "Newton model has rigid bodies but no joints. Dynamic bodies need non-zero "
                "mass (UsdPhysics MassAPI, or CollisionAPI with density) so Newton can attach "
                "free joints for the MuJoCo solver. RigidBodyAPI alone is not sufficient."
            )
        super().bind_model(model)
        self._reserve_tensor_drives(model)

    def _reserve_tensor_drives(self, model: newton.Model) -> None:
        """Allocate position and velocity slots before MuJoCo fixes its actuator layout.

        Tensor clients may enable initially zero-gain inputs after construction.
        Preserve modes that intentionally disable nonzero gains. Active ball drives
        keep their layout because MuJoCo limits their P and D actuators separately.
        Free joints and DOFs with authored MuJoCo actuators retain their controls.

        Args:
            model: Finalized Newton model used by this adapter.
        """
        modes = model.joint_target_mode.numpy().copy()
        zero_stiffness = model.joint_target_ke.numpy() == 0.0
        zero_damping = model.joint_target_kd.numpy() == 0.0
        passive = (
            np.isin(modes, (int(newton.JointTargetMode.NONE), int(newton.JointTargetMode.EFFORT)))
            & zero_stiffness
            & zero_damping
        )
        reserve = (
            passive
            | ((modes == int(newton.JointTargetMode.POSITION)) & zero_damping)
            | ((modes == int(newton.JointTargetMode.VELOCITY)) & zero_stiffness)
        )
        starts = model.joint_qd_start.numpy()
        for joint, joint_type in enumerate(model.joint_type.numpy()):
            dofs = slice(starts[joint], starts[joint + 1])
            if joint_type == newton.JointType.BALL:
                reserve[dofs] = passive[dofs]
            elif joint_type not in (
                newton.JointType.REVOLUTE,
                newton.JointType.PRISMATIC,
                newton.JointType.D6,
            ):
                reserve[dofs] = False

        mujoco = getattr(model, "mujoco", None)
        if mujoco is not None and hasattr(mujoco, "actuator_trnid"):
            targets = mujoco.actuator_trnid.numpy()[:, 0].copy()
            transmissions = mujoco.actuator_trntype.numpy()
            dof_labels = getattr(mujoco, "joint_dof_label", [])
            for actuator, label in enumerate(getattr(mujoco, "actuator_target_label", [])):
                if targets[actuator] < 0 and label in dof_labels:
                    targets[actuator] = dof_labels.index(label)
            joint_targets = np.isin(
                transmissions,
                (
                    int(newton.solvers.SolverMuJoCo.TrnType.JOINT),
                    int(newton.solvers.SolverMuJoCo.TrnType.JOINT_IN_PARENT),
                ),
            )
            reserve[targets[joint_targets & (targets >= 0) & (targets < len(modes))]] = False

        modes[reserve] = int(newton.JointTargetMode.POSITION_VELOCITY)
        model.joint_target_mode.assign(modes)

    def joint_force_warning(self) -> str | None:
        """Request incoming joint forces only with MuJoCo Warp.

        Returns:
            Warning text when the configured backend cannot report incoming joint forces, or None otherwise.
        """
        if self.config.use_mujoco_cpu:
            return (
                "[Newton] Link incoming joint force reporting is not supported by native MuJoCo CPU; "
                "use MuJoCo Warp or XPBD."
            )
        return None

    def prepare_contacts(self, state: newton.State) -> newton.Contacts:
        """Keep the contact buffer while detecting externally only when configured.

        Args:
            state: Newton state for the current simulation interval.

        Returns:
            Contact buffer retained for the solver and requested observables.
        """
        if not self.config.use_mujoco_contacts:
            self.collision_pipeline.collide(state, self.contacts)
        return self.contacts
