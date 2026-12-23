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

"""Test the Python IMU model against hand-computed values on CPU and CUDA."""

from __future__ import annotations

import numpy as np
import pytest
import warp as wp
from isaacsim.sensors.models import ImuModel

wp.config.quiet = True
_DEVICES = ["cpu"] + (["cuda:0"] if wp.get_cuda_device_count() else [])


def _arr(values, device):
    return wp.array(values, dtype=wp.float64, device=device)


@pytest.mark.parametrize("device", _DEVICES)
def test_ideal_imu_at_rest_reads_minus_gravity(device) -> None:
    """Verify a body at rest with the identity orientation measures +g upward and keeps its device."""
    model = ImuModel(_arr([0.0, 0.0, -9.81], device))
    sample = model.measure(
        _arr([0.0, 0.0, 0.0, 1.0], device), _arr([0.0, 0.0, 0.0], device), _arr([0.0, 0.0, 0.5], device)
    )
    assert str(sample.specific_force.device) == device
    np.testing.assert_allclose(sample.specific_force.numpy(), [0.0, 0.0, 9.81], atol=1e-9)
    np.testing.assert_allclose(sample.angular_velocity.numpy(), [0.0, 0.0, 0.5], atol=1e-9)
    # The orientation is (x, y, z, w), as the body state gives it.
    np.testing.assert_allclose(sample.orientation.numpy(), [0.0, 0.0, 0.0, 1.0], atol=1e-9)


@pytest.mark.parametrize("device", _DEVICES)
def test_rotated_body_reports_all_outputs_in_the_sensor_frame(device) -> None:
    """Verify a body turned 90 degrees about z reports every output in its own frame, from an unnormalized quaternion."""
    model = ImuModel(_arr([0.0, 0.0, -9.81], device))
    # Body-to-world rotation of +90 degrees about z maps the body x axis to the world y axis.
    sample = model.measure(
        _arr([0.0, 0.0, 1.0, 1.0], device), _arr([1.0, 2.0, 3.0], device), _arr([0.1, 0.2, 0.3], device)
    )
    np.testing.assert_allclose(sample.coordinate_acceleration.numpy(), [2.0, -1.0, 3.0], atol=1e-9)
    np.testing.assert_allclose(sample.specific_force.numpy(), [2.0, -1.0, 12.81], atol=1e-9)
    np.testing.assert_allclose(sample.angular_velocity.numpy(), [0.2, -0.1, 0.3], atol=1e-9)
    # Normalized, in the (x, y, z, w) order of the input.
    np.testing.assert_allclose(sample.orientation.numpy(), [0.0, 0.0, np.sqrt(0.5), np.sqrt(0.5)], atol=1e-9)


def test_measure_rejects_a_wrongly_shaped_argument() -> None:
    """Verify a quaternion with three components raises ValueError."""
    model = ImuModel(_arr([0.0, 0.0, -9.81], "cpu"))
    with pytest.raises(ValueError):
        model.measure(_arr([0.0, 0.0, 1.0], "cpu"), _arr([0.0, 0.0, 0.0], "cpu"), _arr([0.0, 0.0, 0.0], "cpu"))


@pytest.mark.skipif(len(_DEVICES) < 2, reason="needs a CUDA device")
def test_measure_rejects_arguments_on_different_devices() -> None:
    """Verify mixing a CPU and a CUDA argument raises ValueError."""
    model = ImuModel(_arr([0.0, 0.0, -9.81], "cpu"))
    with pytest.raises(ValueError):
        model.measure(_arr([0.0, 0.0, 0.0, 1.0], "cuda:0"), _arr([0.0, 0.0, 0.0], "cpu"), _arr([0.0, 0.0, 0.0], "cpu"))
