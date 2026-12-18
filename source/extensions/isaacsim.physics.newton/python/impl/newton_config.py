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

"""Main configuration for Newton simulation in Isaac Sim."""

from dataclasses import dataclass, field

from .collision_config import CollisionConfig
from .solver_config import MuJoCoSolverConfig as MuJoCoSolverConfig
from .solver_config import NewtonSolverConfig


@dataclass
class NewtonSolverOutputConfig:
    """Optional outputs computed by the Newton solver during simulation steps.

    Enabling an output can add state storage and per-step computation. Configure
    the required outputs before initializing physics.
    """

    body_acceleration: bool = False
    """Whether to compute rigid-body accelerations for tensor queries."""

    contact_forces: bool = True
    """Whether to compute contact forces for contact tensor queries."""

    link_incoming_joint_force: bool = False
    """Whether to compute joint wrenches used by incoming-link and projected-DOF-force queries from the first step.

    When ``False``, the first such query enables the joint wrenches. That query reads zeros, and later steps report
    the solver's values.
    """


@dataclass
class NewtonConfig:
    """Configuration for Newton physics simulation in Isaac Sim.

    This configuration follows IsaacLab's pattern of separating simulation-level
    parameters from solver-specific parameters.
    """

    # ========== Simulation-Level Settings ==========

    num_substeps: int = 1
    """Number of substeps to use for the solver."""

    debug_mode: bool = False
    """Whether to enable debug mode for the solver."""

    use_cuda_graph: bool = True
    """Whether to use CUDA graph capture for performance optimization.

    When enabled, the simulation loop is captured as a CUDA graph for faster execution.
    Highly recommended for production use.
    """

    time_step_app: bool = True
    """Whether the application should drive simulation time stepping.

    If True, the stage update node calls step_sim(). If False, external code must step.
    """

    update_fabric: bool = True
    """Whether to synchronize Newton state to USD Fabric each frame."""

    disable_physx_fabric_tracker: bool = True
    """Whether to pause PhysX fabric change tracking (if PhysX is loaded)."""

    # ========== USD Parsing Settings ==========

    collapse_fixed_joints: bool = False
    """Whether to merge bodies connected by fixed joints during USD parsing.

    When enabled, reduces body count and improves performance.
    """

    fix_missing_xform_ops: bool = True
    """Whether to add missing identity xform operations to geometry prims to suppress USD warnings."""

    # ========== Physics Material Defaults ==========
    # For properties that exist in the USD schema as -inf, these need to match the config's default values in newton builder, so we won't override USD default
    # For properties that does not exist in the USD schema, we can set our own default

    contact_ke: float = 2.5e3
    """Default contact stiffness (spring constant)."""

    contact_kd: float = 100.0
    """Default contact damping coefficient."""

    contact_kf: float = 1000.0
    """Default contact friction force coefficient."""

    contact_mu: float = 1.0
    """Default friction coefficient (Coulomb friction)."""

    contact_ka: float = 0.0
    """Default contact adhesion coefficient."""

    restitution: float = 0.0
    """Default coefficient of restitution (bounciness). 0 = no bounce, 1 = perfectly elastic."""

    contact_margin: float = 0.01
    """Contact margin for rigid body collision detection."""

    soft_contact_margin: float = 0.01
    """Contact margin for soft body collision detection."""

    # ========== Joint Defaults ==========

    joint_limit_ke: float = 1e4
    """Default joint limit stiffness."""

    joint_limit_kd: float = 1e1
    """Default joint limit damping."""

    armature: float = 0
    """Default joint armature (rotor inertia)."""

    pd_scale: float = 1.0
    """Scaling factor for PD controller gains when parsing USD joint drives."""

    # ========== Solver Configuration ==========

    # Do not give it a default solver.
    # It need to be properly initialized with the correct newton solver in newton_stage's initialization
    solver_cfg: NewtonSolverConfig = field(default_factory=NewtonSolverConfig)
    """Solver-specific configuration."""

    solver_outputs: NewtonSolverOutputConfig = field(default_factory=NewtonSolverOutputConfig)
    """Optional solver-computed outputs."""

    # ========== Collision Pipeline Configuration ==========

    collision_cfg: CollisionConfig = field(default_factory=CollisionConfig)
    """Collision pipeline configuration, including hydroelastic contact."""
