# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Verify raw contact normals independently of solver pair ordering."""

from __future__ import annotations

import numpy as np
import pytest
import warp as wp
from isaacsim.physics_engines.newton.impl.tensors.contact_kernels import (
    net_contact_forces_kernel,
    raw_contact_data_kernel,
)


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
@pytest.mark.parametrize("swap_pair", [False, True])
@pytest.mark.parametrize("magnitude", [0.0, 4.5])
@pytest.mark.parametrize("axis", [(0.0, 0.0, 1.0), (2.0 / 7.0, -3.0 / 7.0, 6.0 / 7.0)])
def test_raw_contact_normals_follow_body_force(
    device: str, swap_pair: bool, magnitude: float, axis: tuple[float, float, float]
) -> None:
    """Keep normal-force records body-relative when the solver swaps the shape pair, including zero force."""
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA device unavailable")

    direction = np.asarray(axis, dtype=np.float32)
    normal = -direction if swap_pair else direction
    first, second = (1, 0) if swap_pair else (0, 1)
    with wp.ScopedDevice(device):
        contact_count = wp.array([1], dtype=wp.int32)
        shape0 = wp.array([first], dtype=wp.int32)
        shape1 = wp.array([second], dtype=wp.int32)
        normals = wp.array([normal], dtype=wp.vec3)
        forces = wp.array([-magnitude * normal], dtype=wp.vec3)
        shape_body = wp.array([0, 1], dtype=wp.int32)
        sensor_map = wp.array([0, 1], dtype=wp.int32)
        zero = wp.zeros(1, dtype=wp.float32)
        raw_forces = wp.zeros((2, 1), dtype=wp.float32)
        raw_points = wp.zeros((2, 3), dtype=wp.float32)
        raw_normals = wp.zeros((2, 3), dtype=wp.float32)
        raw_separations = wp.zeros((2, 1), dtype=wp.float32)
        raw_counts = wp.zeros(2, dtype=wp.uint32)
        raw_starts = wp.array([0, 1], dtype=wp.int32)
        raw_actors = wp.zeros(2, dtype=wp.uint64)
        net_forces = wp.zeros((2, 3), dtype=wp.float32)

        wp.launch(
            raw_contact_data_kernel,
            dim=1,
            inputs=[
                contact_count,
                shape0,
                shape1,
                wp.array([0.1 * normal], dtype=wp.vec3),
                wp.array([-0.1 * normal], dtype=wp.vec3),
                normals,
                forces,
                zero,
                zero,
                shape_body,
                wp.array([wp.transform_identity(), wp.transform_identity()], dtype=wp.transform),
                sensor_map,
                2,
                1.0,
                2,
            ],
            outputs=[raw_forces, raw_points, raw_normals, raw_separations, raw_counts, raw_starts, raw_actors],
        )
        wp.launch(
            net_contact_forces_kernel,
            dim=1,
            inputs=[contact_count, shape0, shape1, forces, shape_body, sensor_map, 2, 1.0],
            outputs=[net_forces],
        )

    # Body identity is fixed; only the solver's ordering of the two shapes changes.
    expected_normals = np.stack([-direction, direction])
    np.testing.assert_allclose(raw_normals.numpy(), expected_normals, atol=1e-6)
    np.testing.assert_allclose(raw_forces.numpy(), magnitude, atol=1e-6)
    assert not np.signbit(raw_forces.numpy()).any()
    np.testing.assert_allclose(raw_separations.numpy(), -0.2, atol=1e-6)
    np.testing.assert_array_equal(raw_counts.numpy(), [1, 1])
    np.testing.assert_array_equal(raw_actors.numpy(), [1, 0])
    np.testing.assert_allclose(net_forces.numpy(), magnitude * expected_normals, atol=1e-6)
    np.testing.assert_allclose(raw_forces.numpy() * raw_normals.numpy(), net_forces.numpy(), atol=1e-6)


@pytest.mark.parametrize("device", ["cpu", "cuda:0"])
def test_raw_contact_force_is_the_normal_component_of_the_solver_force(device: str) -> None:
    """Keep friction out of a record's force, so that force * normal is the normal force on the body."""
    if device.startswith("cuda") and not wp.is_cuda_available():
        pytest.skip("CUDA device unavailable")

    normal = np.asarray((0.0, 0.0, 1.0), dtype=np.float32)
    # A solver force of (3, 0, -4): 4 along the normal and 3 of friction.
    solver_force = np.asarray((3.0, 0.0, -4.0), dtype=np.float32)
    with wp.ScopedDevice(device):
        zero = wp.zeros(1, dtype=wp.float32)
        raw_forces = wp.zeros((2, 1), dtype=wp.float32)
        wp.launch(
            raw_contact_data_kernel,
            dim=1,
            inputs=[
                wp.array([1], dtype=wp.int32),
                wp.array([0], dtype=wp.int32),
                wp.array([1], dtype=wp.int32),
                wp.array([0.1 * normal], dtype=wp.vec3),
                wp.array([-0.1 * normal], dtype=wp.vec3),
                wp.array([normal], dtype=wp.vec3),
                wp.array([solver_force], dtype=wp.vec3),
                zero,
                zero,
                wp.array([0, 1], dtype=wp.int32),
                wp.array([wp.transform_identity(), wp.transform_identity()], dtype=wp.transform),
                wp.array([0, 1], dtype=wp.int32),
                2,
                1.0,
                2,
            ],
            outputs=[
                raw_forces,
                wp.zeros((2, 3), dtype=wp.float32),
                wp.zeros((2, 3), dtype=wp.float32),
                wp.zeros((2, 1), dtype=wp.float32),
                wp.zeros(2, dtype=wp.uint32),
                wp.array([0, 1], dtype=wp.int32),
                wp.zeros(2, dtype=wp.uint64),
            ],
        )

    np.testing.assert_allclose(raw_forces.numpy(), 4.0, atol=1e-6)
