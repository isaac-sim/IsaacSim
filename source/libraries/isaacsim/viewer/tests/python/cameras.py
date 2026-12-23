# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0
"""Author the camera and render product that viewer tests display."""

from __future__ import annotations

from typing import Any

#: RenderProduct that `define_camera` authors by default.
PRODUCT = "/Render/ViewportProduct"


def define_camera(
    stage: Any,
    *,
    camera: str = "/ViewportCamera",
    product: str = PRODUCT,
    resolution: tuple[int, int] = (1280, 720),
) -> None:
    """Define a viewport camera with a wide lens and its render product, whose LdrColor output is its child.

    Args:
        stage: Authoring context.
        camera: Camera prim path.
        product: RenderProduct path.
        resolution: Product width and height in pixels.
    """
    from isaacsim.client.prims.sensors.rendered import CameraSensor

    # The OpenGL renderer's ID, spelled out so that the tests that draw nothing do not import the renderer.
    sensor = CameraSensor.define(stage, camera, product_paths=[product], provider="lite.gl")
    sensor.get_render_products().set_resolutions(list(resolution))
    lens = sensor.get_cameras()
    lens.set_focal_lengths([1.8147562])
    lens.set_clipping_ranges(near_distances=[1.0], far_distances=[10_000_000.0])
    lens.set_local_poses(translations=[0.0, 0.0, 7.0], orientations=[0.0, 0.0, 0.0, 1.0])
