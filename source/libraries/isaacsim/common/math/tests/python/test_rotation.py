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

"""Exercise the public Warp rotation functions and quaternion layout contracts."""

import subprocess
import sys
from collections.abc import Callable

import isaacsim.common.math as rotations
import numpy as np
import pytest
import warp as wp


@pytest.mark.parametrize("rotation_format", ["xyzw", "wxyz"])
@pytest.mark.parametrize("container", [list, np.asarray, lambda value: wp.array(value, dtype=wp.float64, device="cpu")])
def test_quarter_turn_and_inverse(rotation_format: str, container: Callable) -> None:
    """Both layouts and supported input containers describe the same rotation.

    Args:
        rotation_format: Quaternion component ordering under test.
        container: Factory for the tested array-like input.
    """
    s = 2**-0.5
    quaternion = [0.0, 0.0, s, s] if rotation_format == "xyzw" else [s, 0.0, 0.0, s]
    result = rotations.rotate_by_quaternion(container(quaternion), [1.0, 0.0, 0.0], rotation_format=rotation_format)
    assert result.dtype == wp.float64
    assert result.device.is_cpu
    np.testing.assert_allclose(result.numpy(), [0.0, 1.0, 0.0], atol=1e-14)
    inverse = rotations.rotate_by_quaternion_inverse(container(quaternion), result, rotation_format=rotation_format)
    np.testing.assert_allclose(inverse.numpy(), [1.0, 0.0, 0.0], atol=1e-14)


def test_noncommuting_composition_and_broadcast() -> None:
    """Quaternion composition applies the right operand first and broadcasts over vectors."""
    s = 2**-0.5
    x = [s, 0.0, 0.0, s]
    z = [0.0, 0.0, s, s]
    vectors = [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0]]
    composed = rotations.multiply_quaternions(z, x)
    actual = rotations.rotate_by_quaternion(composed, vectors).numpy()
    np.testing.assert_allclose(actual, [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0]], atol=1e-14)
    reversed_result = rotations.rotate_by_quaternion(rotations.multiply_quaternions(x, z), vectors).numpy()
    assert not np.allclose(actual, reversed_result)


@pytest.mark.parametrize("rotation_format", ["xyzw", "wxyz"])
def test_nonunit_and_zero_quaternions(rotation_format: str) -> None:
    """Non-unit inputs normalize for rotation; zero is identity in either layout.

    Args:
        rotation_format: Component order under test.
    """
    q = np.array([[0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 2.0, 2.0]])
    if rotation_format == "wxyz":
        q = q[:, [3, 0, 1, 2]]
    actual = rotations.rotate_by_quaternion(q, [1.0, 0.0, 0.0], rotation_format=rotation_format)
    np.testing.assert_allclose(actual.numpy(), [[1, 0, 0], [0, 1, 0]], atol=1e-14)
    inverse = rotations.rotate_by_quaternion_inverse(q, actual, rotation_format=rotation_format)
    np.testing.assert_allclose(inverse.numpy(), [[1, 0, 0], [1, 0, 0]], atol=1e-14)


def test_invalid_layout_and_shapes() -> None:
    """Invalid arguments fail before kernel execution."""
    with pytest.raises(ValueError):
        rotations.conjugate_quaternion([0, 0, 0, 1], rotation_format="invalid")
    with pytest.raises(ValueError):
        rotations.rotate_by_quaternion([0, 0, 1], [1, 0, 0])


def test_import_without_deprecated_or_kit() -> None:
    """The native math facade does not load legacy or Kit modules."""
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import sys; import isaacsim.common.math; "
            "assert not any(m == 'carb' or m.startswith(('omni.', 'isaacsim.core.experimental', 'isaacsim.deprecated', 'isaacsim.common.math.bindings')) for m in sys.modules)",
        ],
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert result.returncode == 0, result.stderr


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA device required")
def test_cuda_output_device() -> None:
    """Native rotation calls return results on their CUDA input device."""
    q = wp.array([[0.0, 0.0, 1.0, 1.0]], dtype=wp.float32, device="cuda:0")
    v = wp.array([[1.0, 0.0, 0.0]], dtype=wp.float32, device="cuda:0")
    result = rotations.rotate_by_quaternion(q, v)
    assert result.device == q.device
    np.testing.assert_allclose(result.numpy(), [[0.0, 1.0, 0.0]], atol=1e-14)


@pytest.mark.parametrize("rotation_format", ["xyzw", "wxyz"])
@pytest.mark.parametrize("dtype", [wp.float32, wp.float64])
@pytest.mark.parametrize(
    "device",
    ["cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required"))],
)
def test_random_batches_against_reference(rotation_format: str, dtype: type, device: str) -> None:
    """Check composition and rotations against independent NumPy vector formulas.

    Args:
        rotation_format: Component order under test.
        dtype: Input scalar type.
        device: Execution device.
    """
    rng = np.random.default_rng(107)
    q = wp.array(rng.normal(size=(128, 4)), dtype=dtype, device="cpu").numpy().astype(np.float64)
    p = wp.array(rng.normal(size=(128, 4)), dtype=dtype, device="cpu").numpy().astype(np.float64)
    v = rng.normal(size=(128, 3))
    order = [3, 0, 1, 2] if rotation_format == "wxyz" else [0, 1, 2, 3]
    q_input = wp.array(q[:, order], dtype=dtype, device=device)
    p_input = wp.array(p[:, order], dtype=dtype, device=device)
    conjugate = q * [-1, -1, -1, 1]
    np.testing.assert_allclose(
        rotations.conjugate_quaternion(q_input, rotation_format=rotation_format).numpy(), conjugate[:, order]
    )
    product = np.column_stack(
        (
            q[:, 3, None] * p[:, :3] + p[:, 3, None] * q[:, :3] + np.cross(q[:, :3], p[:, :3]),
            q[:, 3] * p[:, 3] - np.sum(q[:, :3] * p[:, :3], axis=1),
        )
    )
    np.testing.assert_allclose(
        rotations.multiply_quaternions(q_input, p_input, rotation_format=rotation_format).numpy(),
        product[:, order],
        atol=1e-13,
    )
    unit = q / np.linalg.norm(q, axis=1, keepdims=True)
    expected = v + 2 * (unit[:, 3, None] * np.cross(unit[:, :3], v) + np.cross(unit[:, :3], np.cross(unit[:, :3], v)))
    actual = rotations.rotate_by_quaternion(
        q_input, wp.array(v, dtype=wp.float64, device=device), rotation_format=rotation_format
    )
    np.testing.assert_allclose(actual.numpy(), expected, atol=1e-13)
    np.testing.assert_allclose(
        rotations.rotate_by_quaternion_inverse(q_input, actual, rotation_format=rotation_format).numpy(), v, atol=1e-13
    )


def test_empty_strided_and_broadcast_inputs() -> None:
    """Preserve batch shapes and handle non-contiguous arrays without changing values."""
    empty = np.empty((0, 4))
    assert rotations.conjugate_quaternion(empty).shape == (0, 4)
    assert rotations.multiply_quaternions(empty, [0, 0, 0, 1]).shape == (0, 4)
    assert rotations.rotate_by_quaternion(empty, [1, 2, 3]).shape == (0, 3)
    assert rotations.rotate_by_quaternion([0, 0, 0, 1], np.empty((0, 3))).shape == (0, 3)
    values = np.arange(32, dtype=np.float64).reshape(4, 8)[:, ::2]
    q = wp.array(np.arange(32).reshape(4, 8), dtype=wp.float64, device="cpu")[:, ::2]
    np.testing.assert_allclose(rotations.conjugate_quaternion(q).numpy(), values * [-1, -1, -1, 1])
    np.testing.assert_allclose(rotations.conjugate_quaternion(values).numpy(), values * [-1, -1, -1, 1])
    np.testing.assert_allclose(rotations.multiply_quaternions([0, 0, 0, 1], q).numpy(), values)
    result = rotations.rotate_by_quaternion([[0, 0, 0, 1], [0, 0, 0, 1]], [1, 2, 3])
    np.testing.assert_allclose(result.numpy(), [[1, 2, 3], [1, 2, 3]])
    with pytest.raises(ValueError):
        rotations.multiply_quaternions(np.zeros((2, 4)), np.zeros((3, 4)))
    with pytest.raises(TypeError):
        rotations.conjugate_quaternion(["x", "y", "z", "w"])


@pytest.mark.parametrize("rotation_format", ["xyzw", "wxyz"])
@pytest.mark.parametrize(
    "device",
    ["cpu", pytest.param("cuda:0", marks=pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA required"))],
)
def test_single_row_strided_inputs(rotation_format: str, device: str) -> None:
    """Strided quaternion and vector views preserve values and device in every operation.

    Args:
        rotation_format: Quaternion component order.
        device: Device owning the strided input and output arrays.
    """
    q_values = [0.0, 0.0, 1.0, 1.0] if rotation_format == "xyzw" else [1.0, 0.0, 0.0, 1.0]
    conjugate = [0.0, 0.0, -1.0, 1.0] if rotation_format == "xyzw" else [1.0, 0.0, 0.0, -1.0]
    product = [0.0, 0.0, 2.0, 0.0] if rotation_format == "xyzw" else [0.0, 0.0, 0.0, 2.0]
    q = wp.array(np.column_stack((q_values, [9.0] * 4)).ravel(), dtype=wp.float64, device=device)[::2]
    v = wp.array([1.0, 9.0, 0.0, 9.0, 0.0, 9.0], dtype=wp.float64, device=device)[::2]
    assert not q.is_contiguous and not v.is_contiguous
    results = (
        (rotations.conjugate_quaternion(q, rotation_format=rotation_format), conjugate),
        (rotations.multiply_quaternions(q, q, rotation_format=rotation_format), product),
        (rotations.rotate_by_quaternion(q, v, rotation_format=rotation_format), [0.0, 1.0, 0.0]),
        (rotations.rotate_by_quaternion_inverse(q, v, rotation_format=rotation_format), [0.0, -1.0, 0.0]),
    )
    for result, expected in results:
        assert result.device == q.device
        assert result.shape == (len(expected),)
        np.testing.assert_allclose(result.numpy(), expected, atol=1e-14)


@pytest.mark.skipif(not wp.is_cuda_available(), reason="CUDA device required")
def test_cuda_capture_and_mixed_devices() -> None:
    """Execute a warmed chain in a CUDA graph without host transfers or synchronization."""
    q = wp.array([[0, 0, 1, 1], [0, 0, 0, 0]], dtype=wp.float32, device="cuda:0")
    v = wp.array([[1, 0, 0]], dtype=wp.float64, device="cuda:0")
    # Warm all specializations before capture.
    for capture in (False, True):
        if capture:
            wp.capture_begin(device=q.device)
        conjugate = rotations.conjugate_quaternion(q)
        product = rotations.multiply_quaternions(q, conjugate)
        forward = rotations.rotate_by_quaternion(q, v)
        inverse = rotations.rotate_by_quaternion_inverse(q, forward)
        if capture:
            graph = wp.capture_end(device=q.device)
    wp.capture_launch(graph)
    np.testing.assert_allclose(product.numpy(), [[0, 0, 0, 2], [0, 0, 0, 0]], atol=1e-13)
    np.testing.assert_allclose(inverse.numpy(), [[1, 0, 0], [1, 0, 0]], atol=1e-13)
    with pytest.raises(ValueError, match="same device"):
        rotations.rotate_by_quaternion(q, [1, 0, 0])


@pytest.mark.parametrize("dtype", [wp.bool, wp.vec3])
def test_quaternions_reject_non_real_warp_dtypes(dtype: object) -> None:
    """Warp boolean and compound arrays cannot be interpreted as real components."""
    values = wp.zeros((1, 4), dtype=dtype, device="cpu")
    with pytest.raises(TypeError, match="real numeric"):
        rotations.conjugate_quaternion(values)
