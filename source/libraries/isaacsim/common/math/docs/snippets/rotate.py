# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Rotate a vector by an unnormalized xyzw quaternion on the CPU."""

import numpy as np

# [start-rotate]
import warp as wp
from isaacsim.common.math import rotate_by_quaternion

q = wp.array([[0.0, 0.0, 1.0, 1.0]], dtype=wp.float32, device="cpu")
v = wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cpu")
result = rotate_by_quaternion(q, v)
# result.numpy() is approximately [[0.0, 1.0, 0.0]].
# [end-rotate]

assert result.dtype == wp.float64 and result.device == wp.get_device("cpu")
assert np.allclose(result.numpy(), [[0.0, 1.0, 0.0]], atol=1e-6), result.numpy()
