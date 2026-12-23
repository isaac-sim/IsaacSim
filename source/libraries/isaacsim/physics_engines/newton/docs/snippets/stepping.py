# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Configure Newton solver substeps and collision allocation before backend initialization."""

# [start-config]
from isaacsim.physics_engines.newton import CollisionConfig, HydroelasticConfig, NewtonConfig, NewtonStage

stage = NewtonStage(
    NewtonConfig(
        num_substeps=4,
        use_cuda_graph=True,
        collision=CollisionConfig(
            broad_phase="sap",
            rigid_contact_max=4096,
            hydroelastic=HydroelasticConfig(buffer_mult_contact=2),
        ),
    )
)
# [end-config]

# The stage keeps the configuration for backend initialization.
assert stage.config.num_substeps == 4 and stage.config.use_cuda_graph
assert stage.config.collision.broad_phase == "sap" and stage.config.collision.rigid_contact_max == 4096
assert stage.config.collision.hydroelastic.buffer_mult_contact == 2
