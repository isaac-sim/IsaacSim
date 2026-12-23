..
   Copyright (c) 2026, NVIDIA CORPORATION. All rights reserved.

   SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
   SPDX-License-Identifier: Apache-2.0

   Licensed under the Apache License, Version 2.0 (the "License");
   you may not use this file except in compliance with the License.
   You may obtain a copy of the License at

   http://www.apache.org/licenses/LICENSE-2.0

   Unless required by applicable law or agreed to in writing, software
   distributed under the License is distributed on an "AS IS" BASIS,
   WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
   See the License for the specific language governing permissions and
   limitations under the License.

.. _isaacsim-common-math-python-api:

Python API
==========

The Python API provides Warp pose, quaternion, Jacobian, velocity, and wrench
operations on CPU or CUDA.

.. _isaacsim-common-math-python-warp:

Warp quaternion operations
--------------------------

These functions provide quaternion conjugation, multiplication, and forward and inverse vector
rotation. Warp arrays keep their device. Python lists and NumPy arrays use CPU. Both inputs of a
binary operation must be on the same device. These functions return float64 Warp arrays.

Quaternions use ``xyzw`` by default. Pass ``rotation_format="wxyz"`` for scalar-first inputs and
quaternion outputs. ``rotate_by_quaternion`` and ``rotate_by_quaternion_inverse`` normalize their
quaternion inputs and interpret zero quaternions as identity. ``multiply_quaternions`` and
``conjugate_quaternion`` preserve quaternion magnitude.

Inputs may be single quaternions or vectors, or two-dimensional batches. A single row broadcasts
against a batch. Results keep a batch axis when either input has one. Kernel compilation can add
latency on first use. Before you measure repeated calls or capture a CUDA graph, run each required
dtype and device combination once to warm it up.

For example:

.. literalinclude:: snippets/rotate.py
   :language: python
   :start-after: # [start-rotate]
   :end-before: # [end-rotate]

.. _isaacsim-common-math-python-warp-poses:

Warp pose operations
--------------------

``compose_poses``, ``relative_pose``, and ``compute_pose_error`` accept position and XYZW quaternion
components as separate operands. Positions have shape ``(3,)`` or ``(N, 3)``. Orientations have
shape ``(4,)`` or ``(N, 4)``. Each single row broadcasts independently. The result has a batch
axis if any input has one.

Lists and NumPy arrays use CPU. Warp arrays stay on their device, and all operands must be on
the same device. Composition and relative transforms return a pair of float64 Warp arrays.
The pose error returns one float64 Warp array with six components per pose. Its translation
and shortest rotation vector are expressed in the shared input frame.

The kernels normalize nonzero quaternions and use identity for zero quaternions. Nonfinite
rows and translations outside the finite range produce NaN rows on the input device. Inspect
the results for finiteness if upstream data may contain invalid samples.

``invert_pose`` reverses a rigid transform. ``interpolate_poses`` interpolates positions
linearly and orientations along the shortest arc at a shared fraction in ``[0, 1]``.
The same array conventions apply to quaternion normalization, inversion, interpolation,
and conversions to rotation vectors or roll, pitch, and yaw. These quaternion helpers use
``rotation_format``. ``inverse_quaternion`` computes the conjugate divided by squared norm.

``pose_to_matrix`` returns column-vector transforms with translation in the last column.
Transpose at a USD/Gf row-vector boundary. ``pose_from_matrix`` accepts ``(4, 4)`` or
``(N, 4, 4)`` and returns NaN pose rows for matrices with scale, shear, reflection,
perspective, or nonfinite values. It checks rigidity with absolute tolerance ``1e-6``.
``transform_point`` rotates and translates points. Use ``rotate_by_quaternion`` for directions.

``quaternion_from_rpy`` composes fixed-axis X/Y/Z rotations as ``Rz(yaw) Ry(pitch) Rx(roll)``.
At gimbal lock the inverse returns zero yaw and a roll that recovers the rotation.
For a half-turn, ``quaternion_to_rotation_vector`` chooses the axis whose first nonzero
component is positive.

.. _isaacsim-common-math-python-rotation-matrices:

Quaternion rotation matrices
----------------------------

``quaternion_to_rotation_matrix`` accepts quaternions shaped ``(..., 4)`` with up to
two batch axes and returns float64 Warp matrices shaped ``(..., 3, 3)`` on the input
device. The matrices act on column vectors. Zero quaternions represent identity by
default. Pass ``zero_as_identity=False`` to produce NaN matrices for those rows.

.. _isaacsim-common-math-python-spatial:

Geometric Jacobians, spatial velocities, and wrenches
-----------------------------------------------------

The spatial helpers use linear components followed by angular components. Angular rates use radians.
``shift_jacobian`` moves the point at which the linear velocity is measured. Its offset points from
the old point to the new point, in the input axes. ``rotate_jacobian`` changes the axes at that same
point; its XYZW rotation maps input components to output components. It does not translate the point.
``transform_spatial_velocity`` shifts a rigid-body velocity and then rotates both vector components.
These operations do not subtract a moving reference frame's velocity.

``transform_spatial_wrench`` takes force followed by torque. It shifts the reference point and
then rotates both vectors. With the old-to-new offset ``r`` and rotation ``R``, the result is
``(R F, R (tau - r × F))``. Apply the velocity and wrench transforms with the same offset and
rotation to preserve mechanical power ``F · v + tau · omega``.

Jacobian operations accept up to two leading batch axes. Velocity and wrench transforms accept up to three.
Leading axes broadcast. Lists and NumPy inputs use CPU, and all explicit operands must share a device.
Results are float64 Warp arrays on the input device. Omitted offsets and orientations use zero and identity
on that device. Zero quaternions represent identity. Nonfinite inputs or results yield NaNs for the affected
Jacobian columns or spatial vector rows.
Use the same translation units for a Jacobian, its point offset, and the corresponding linear velocity.

.. _isaacsim-common-math-python-reference:

API reference
-------------

.. automodule:: isaacsim.common.math
    :members: conjugate_quaternion, multiply_quaternions, rotate_by_quaternion, rotate_by_quaternion_inverse, compose_poses, compute_pose_error, interpolate_poses, interpolate_quaternions, invert_pose, inverse_quaternion, normalize_quaternion, quaternion_from_rotation_vector, quaternion_to_rotation_vector, relative_pose, pose_to_matrix, pose_from_matrix, quaternion_from_rpy, quaternion_to_rotation_matrix, quaternion_to_rpy, transform_point, shift_jacobian, rotate_jacobian, transform_spatial_velocity, transform_spatial_wrench
