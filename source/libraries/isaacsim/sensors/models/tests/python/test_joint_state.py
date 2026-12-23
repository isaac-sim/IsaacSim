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

"""Test the Python joint state sample on CPU and CUDA."""

from __future__ import annotations

import math

import isaacsim.sensors.models as models
import numpy as np
import pytest
import warp as wp
from isaacsim.sensors.models import JointStateSample

wp.config.quiet = True
_DEVICES = ["cpu"] + (["cuda:0"] if wp.get_cuda_device_count() else [])


def _arr(values, device, dtype=wp.float64):
    return wp.array(values, dtype=dtype, device=device)


@pytest.mark.parametrize("device", _DEVICES)
def test_joint_state_sample_keeps_each_array_and_its_device(device) -> None:
    """Verify each field returns the values it was given, on the device it was given."""
    state = JointStateSample(_arr([0.5, 0.1], device), _arr([1.0, -2.0], device), _arr([3.0, 4.0], device))
    for field, expected in (
        (state.positions, [0.5, 0.1]),
        (state.velocities, [1.0, -2.0]),
        (state.efforts, [3.0, 4.0]),
    ):
        assert str(field.device) == device
        np.testing.assert_allclose(field.numpy(), expected)


@pytest.mark.parametrize("device", _DEVICES)
@pytest.mark.parametrize("dtype", [wp.float64, wp.float32])
def test_finite_state_with_the_dof_count_is_usable(device, dtype) -> None:
    """Verify a finite state with one element per DOF is usable, also in float32 as an articulation reports it."""
    values = _arr([0.0, 1.0, -1.0], device, dtype)
    assert JointStateSample(values, values, values).is_usable(3)


@pytest.mark.parametrize("device", _DEVICES)
@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
@pytest.mark.parametrize("field", ["positions", "velocities", "efforts"])
def test_a_non_finite_element_makes_the_state_unusable(device, bad, field) -> None:
    """Verify one non-finite element in any field makes the state unusable."""
    arrays = {name: _arr([0.0, 0.0], device) for name in ("positions", "velocities", "efforts")}
    arrays[field] = _arr([0.0, bad], device)
    assert not JointStateSample(**arrays).is_usable(2)


def test_a_field_with_the_wrong_dof_count_makes_the_state_unusable() -> None:
    """Verify a field that does not hold one element per DOF makes the state unusable."""
    two = _arr([0.0, 0.0], "cpu")
    assert not JointStateSample(two, two, _arr([0.0], "cpu")).is_usable(2)
    assert not JointStateSample(two, two, two).is_usable(3)


@pytest.mark.parametrize("device", _DEVICES)
def test_a_sample_without_efforts_checks_the_other_fields(device) -> None:
    """Verify a sample without efforts, from an engine that does not serve them, has None and checks the rest."""
    values = _arr([0.0, 1.0], device)
    state = JointStateSample(values, values)
    assert state.efforts is None
    assert JointStateSample(values, values, None).efforts is None
    assert state.is_usable(2)
    assert not state.is_usable(3)
    assert not JointStateSample(_arr([0.0, math.nan], device), values).is_usable(2)


def test_the_check_is_a_method_of_the_sample() -> None:
    """Verify the package exports the sample with its check, and no longer a module-level check or a JointState."""
    assert "JointStateSample" in models.__all__
    assert not hasattr(models, "JointState")
    assert not hasattr(models, "is_usable")
