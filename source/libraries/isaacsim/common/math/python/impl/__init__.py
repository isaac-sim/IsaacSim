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

"""Rigid transforms and quaternion operations on CPU and CUDA arrays."""

from __future__ import annotations

from .orientation import (
    interpolate_quaternions,
    inverse_quaternion,
    normalize_quaternion,
    quaternion_from_rotation_vector,
    quaternion_from_rpy,
    quaternion_to_rotation_matrix,
    quaternion_to_rotation_vector,
    quaternion_to_rpy,
)
from .pose_arrays import compose_poses, compute_pose_error, interpolate_poses, invert_pose, relative_pose
from .rotation import (
    conjugate_quaternion,
    multiply_quaternions,
    rotate_by_quaternion,
    rotate_by_quaternion_inverse,
)
from .spatial import (
    rotate_jacobian,
    shift_jacobian,
    transform_spatial_velocity,
    transform_spatial_wrench,
)
from .transforms import (
    pose_from_matrix,
    pose_to_matrix,
    transform_point,
)

__all__ = [
    "rotate_jacobian",
    "shift_jacobian",
    "transform_spatial_velocity",
    "transform_spatial_wrench",
    "pose_from_matrix",
    "pose_to_matrix",
    "quaternion_from_rpy",
    "quaternion_to_rotation_matrix",
    "quaternion_to_rpy",
    "transform_point",
    "compose_poses",
    "compute_pose_error",
    "interpolate_poses",
    "interpolate_quaternions",
    "invert_pose",
    "inverse_quaternion",
    "normalize_quaternion",
    "quaternion_from_rotation_vector",
    "quaternion_to_rotation_vector",
    "relative_pose",
    "conjugate_quaternion",
    "multiply_quaternions",
    "rotate_by_quaternion",
    "rotate_by_quaternion_inverse",
]
