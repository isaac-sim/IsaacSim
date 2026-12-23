# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Frame a unit sphere with an orbit camera, navigate it, and read its camera-to-world matrix."""

import math

# [start-orbit]
from isaacsim.viewports.authoring import (
    OrbitCamera,
    apply_navigation,
    framing_distance,
    standard_view_angles,
)

camera = OrbitCamera((0.0, 0.0, 0.0), framing_distance(1.0), *standard_view_angles("perspective"))
camera = apply_navigation(camera, {"orbit": [15.0, -5.0], "dolly": 0.9})
matrix = camera.matrix()  # 16 row-major values, camera-to-world
# [end-orbit]

assert math.isclose(camera.azimuth_deg, 45.0 + 15.0) and math.isclose(camera.elevation_deg, 30.0 - 5.0)
assert math.isclose(camera.distance, 0.9 * framing_distance(1.0))
assert len(matrix) == 16
# Row-major with row vectors: the last row holds the camera position.
assert all(math.isclose(a, b) for a, b in zip(matrix[12:15], camera.eye, strict=True))
