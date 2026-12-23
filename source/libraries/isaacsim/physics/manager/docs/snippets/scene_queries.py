# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Cast a ray down onto a cube with a scene query."""

# doc-snippet: requires=cuda
# doc-snippet: locks=physics_backend

import contextlib
import io
from pathlib import Path

import isaacsim.physics.manager
import isaacsim.physics_engines.physx
from isaacsim.context.local import LocalContext

USDA = (Path(__file__).parent / "scene.usda").read_text(encoding="utf-8")

stage = LocalContext()
stage.create_from_string(USDA)
stage.finalize()
assert isaacsim.physics.manager.initialize(stage.stage_pointer, "", owner=stage)

output = io.StringIO()
with contextlib.redirect_stdout(output):
    # [start-raycast]
    import isaacsim.physics.manager as manager
    import isaacsim.physics.registration as registration

    origin = registration.Float3(0.0, 0.0, 10.0)
    direction = registration.Float3(0.0, 0.0, -1.0)
    hit_found, hit = manager.raycast_closest(
        origin=origin,
        unit_direction=direction,
        distance=100.0,
        both_sides=False,
    )
    if hit_found:
        print(hit.distance, hit.position)
    # [end-raycast]

# The ray hits the top face of the unit cube that rests at the origin, 9 units below the ray origin.
assert hit_found and abs(hit.distance - 9.0) < 1e-3, output.getvalue()
assert output.getvalue().startswith("9.0")
assert manager.close()
stage.close()
