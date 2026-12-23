# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Check the viewer's GPU PhysX stack before the first impact and without a launch."""

from unittest.mock import patch

import numpy as np
from main import ANIMATED_PATH, BLOCK_PATHS, HEIGHT, HIT_DISTANCE, PROJECTILE_PATH, WIDTH, Workload, scene_root_layer
from pxr import Gf, Sdf


def check_stack(*, launch: bool) -> None:
    """Check for an impact or a full second of settling without a launch.

    Args:
        launch: Play both projectiles. Otherwise omit the sphere and drop the cube at its distant start position.

    Raises:
        AssertionError: The stack scatters before contact or the launched cube fails to hit it.
    """
    workload = Workload(
        renderer="none",
        physics_device="gpu",
        headless=True,
        uncapped=True,
        kinematic_sphere=launch,
        usd_animation=launch,
    )
    layer = scene_root_layer("gpu", WIDTH, HEIGHT, kinematic_sphere=launch)
    if not launch:
        cube = Sdf.CreatePrimInLayer(layer, PROJECTILE_PATH)
        Sdf.AttributeSpec(cube, "physics:velocity", Sdf.ValueTypeNames.Vector3f).default = Gf.Vec3f(0)

    try:
        with patch("main.scene_root_layer", return_value=layer):
            workload.setup()
        reached_stack = False
        for step in range(1, 61):
            workload.run()
            blocks = workload._positions(BLOCK_PATHS)
            displacement = np.linalg.norm(blocks - workload.initial_blocks, axis=1).max()
            assert np.isfinite(displacement), f"Invalid block position at step {step}"
            if launch:
                # The animated sphere approaches from +X. It must still be clear when the cube hits.
                assert (
                    workload._positions([ANIMATED_PATH])[0, 0] > 3.5 + 0.65
                ), f"Sphere reached the stack before the cube knocked out a block at step {step}"
                cube = workload._positions([PROJECTILE_PATH])[0]
                # Before impact the cube and blocks are axis aligned. Their half widths are 0.75 and 0.25 m.
                if np.any(np.all(np.abs(workload.initial_blocks - cube) <= 1.0, axis=1)):
                    assert step > 1, "Expected a free flight before impact"
                    reached_stack = True
            if not reached_stack:
                # Allow settling up to a tenth of the block width.
                assert displacement < 0.05, f"Block moved {displacement:.4f} m without impact at step {step}"
            elif displacement > HIT_DISTANCE:
                return
        assert not launch, "No block was knocked out by the cube"
    finally:
        workload.teardown()


if __name__ == "__main__":
    check_stack(launch=True)
    check_stack(launch=False)
    print("GPU pyramid impact test passed.")
