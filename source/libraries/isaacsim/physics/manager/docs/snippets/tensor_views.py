# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Create rigid-body and contact tensor views through the manager and read their data."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

from pathlib import Path

import isaacsim.physics.manager as manager
import isaacsim.physics_engines.physx  # noqa: F401
import numpy as np
from isaacsim.context.local import LocalContext

USDA = (Path(__file__).parent / "scene.usda").read_text(encoding="utf-8")

stage = LocalContext()
stage.create_from_string(USDA)
stage.finalize()
assert manager.initialize(stage.stage_pointer, "", owner=stage)

# [start-rigid-bodies]
from isaacsim.physics.manager import create_entity

rigid_bodies = create_entity("physx", "rigid-body", "/World/envs/*/Cube")
transforms = rigid_bodies.get_data("transforms")
# [end-rigid-bodies]

# Both environment cubes, in pattern order, each with a position and an xyzw quaternion.
np.testing.assert_allclose(transforms.numpy()[:, :3], [[0.0, 0.0, 0.5], [3.0, 0.0, 0.5]], atol=1e-3)

# [start-device]
rigid_bodies.device = "cuda:0"
# [end-device]

# Later reads return the same transforms on the device that the caller selected.
assert rigid_bodies.device == "cuda:0"
moved = rigid_bodies.get_data("transforms")
assert str(moved.device) == "cuda:0"
np.testing.assert_allclose(moved.numpy(), transforms.numpy(), atol=1e-6)

# [start-contacts]
contacts = create_entity(
    "physx",
    "rigid-contact",
    "/World/envs/*/Cube",
    {"filter-patterns": ["/World/ground"], "max-contact-data-count": 128},
)
forces = contacts.get_data("contact-force-matrix")
# [end-contacts]

# Before any step there is no contact; after the cubes settle, the ground carries their weight.
for step in range(10):
    manager.simulate(1.0 / 60.0, step / 60.0)
    manager.fetch_results()
forces = contacts.get_data("contact-force-matrix").numpy()
assert forces.shape == (2, 1, 3)
assert np.all(forces[:, 0, 2] > 0.0), forces
assert manager.close()
stage.close()
