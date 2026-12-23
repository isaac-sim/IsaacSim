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

"""Test the Python contact model on CPU and CUDA."""

from __future__ import annotations

import math

import numpy as np
import pytest
import warp as wp
from isaacsim.sensors.models import (
    ContactChannel,
    ContactModel,
    ContactRecords,
    ContactThreshold,
    is_valid_threshold,
)

wp.config.quiet = True
_DEVICES = ["cpu"] + (["cuda:0"] if wp.get_cuda_device_count() else [])


def _records(device, forces=(3.0, 4.0), points=((1.5, 2.0, 3.25), (4.5, 2.0, 3.0)), normals=((1, 0, 0), (0, 1, 0))):
    """Records that push along x with 3 N at (1.5, 2, 3.25) and along y with 4 N at (4.5, 2, 3)."""
    return ContactRecords(
        wp.array(list(forces), dtype=wp.float64, device=device),
        wp.array(np.array(points, dtype=np.float64).reshape(-1, 3), dtype=wp.float64, device=device),
        wp.array(np.array(normals, dtype=np.float64).reshape(-1, 3), dtype=wp.float64, device=device),
    )


def test_threshold_defaults_to_the_schema_values() -> None:
    """Verify the default threshold is the schema's."""
    threshold = ContactThreshold()
    assert (threshold.minimum, threshold.maximum) == (0.01, 100000.0)


@pytest.mark.parametrize(
    ("minimum", "maximum", "valid"),
    [
        (0.0, 0.0, True),
        (0.5, 20.0, True),
        (-1.0, 1.0, False),
        (2.0, 1.0, False),
        (math.nan, 1.0, False),
        (0.0, math.inf, False),
    ],
)
def test_threshold_is_valid_when_finite_not_negative_and_ascending(minimum, maximum, valid) -> None:
    """Verify which thresholds can be used."""
    assert is_valid_threshold(ContactThreshold(minimum, maximum)) is valid


def test_model_keeps_its_settings_and_refuses_ones_that_cannot_be_used() -> None:
    """Verify the defaults, the properties and the refusals of the constructor."""
    model = ContactModel()
    assert model.radius is None
    assert (model.threshold.minimum, model.threshold.maximum) == (0.01, 100000.0)
    assert ContactModel(ContactThreshold(1.0, 2.0), 0.5).radius == 0.5
    # Each refusal names the values it refuses.
    with pytest.raises(ValueError, match="minimum of 2 and a maximum of 1"):
        ContactModel(ContactThreshold(2.0, 1.0))
    for radius, text in ((0.0, "not 0"), (-1.0, "not -1"), (math.nan, "not nan"), (math.inf, "not inf")):
        with pytest.raises(ValueError, match=text):
            ContactModel(radius=radius)


def test_model_clamps_to_the_maximum_and_drops_a_force_below_the_minimum() -> None:
    """Verify the reading for a force in range, above the maximum, below the minimum and of 0."""
    model = ContactModel(ContactThreshold(1.0, 10.0))
    reading = model.measure(5.0)
    assert (reading.force, reading.in_contact) == (5.0, True)
    reading = model.measure(50.0)
    assert (reading.force, reading.in_contact) == (10.0, True)
    reading = model.measure(0.5)
    assert (reading.force, reading.in_contact) == (0.0, False)
    assert not ContactModel(ContactThreshold(0.0, 10.0)).measure(0.0).in_contact
    # With the same minimum and maximum, a force reaches that value or is no contact.
    equal = ContactModel(ContactThreshold(5.0, 5.0))
    assert equal.measure(7.0).force == 5.0
    assert equal.measure(5.0).in_contact
    assert not equal.measure(4.9).in_contact


@pytest.mark.parametrize("device", _DEVICES)
def test_select_keeps_the_records_closer_than_the_radius(device) -> None:
    """Verify the selection by distance, a record at exactly the radius, and all records without a radius."""
    records = _records(device)
    sensor = [1.5, 2.0, 3.0]
    np.testing.assert_allclose(ContactModel(radius=1.0).select(records, sensor).forces.numpy(), [3.0])
    np.testing.assert_allclose(ContactModel(radius=5.0).select(records, sensor).forces.numpy(), [3.0, 4.0])
    assert ContactModel(radius=0.25).select(records, sensor).forces.numpy().size == 0
    np.testing.assert_allclose(ContactModel(radius=1.0).select(records, sensor).points.numpy(), [[1.5, 2.0, 3.25]])
    np.testing.assert_allclose(ContactModel().select(records, sensor).forces.numpy(), [3.0, 4.0])


@pytest.mark.parametrize("device", _DEVICES)
def test_measure_records_adds_the_force_vectors(device) -> None:
    """Verify perpendicular forces combine, opposite forces cancel, and no records have no force."""
    model = ContactModel()
    assert model.measure(_records(device)).force == pytest.approx(5.0)
    opposite = _records(device, (3.0, 3.0), ((1, 2, 3), (1, 2, 3)), ((0, 0, 1), (0, 0, -1)))
    assert not model.measure(opposite).in_contact
    assert model.measure(_records(device, (), (), ())).force == 0.0


@pytest.mark.parametrize("device", _DEVICES)
def test_contacts_tensor_has_a_vector_for_each_channel_of_each_record(device) -> None:
    """Verify the shape, the order of the channels and the impulse."""
    model = ContactModel()
    # Half a second, in integer nanoseconds of simulation time.
    tensor = model.contacts_tensor(
        _records(device), [ContactChannel.POSITION, ContactChannel.IMPULSE], 500_000_000
    ).numpy()
    assert tensor.shape == (2, 2, 3)
    np.testing.assert_allclose(tensor[0], [[1.5, 2.0, 3.25], [1.5, 0.0, 0.0]])
    np.testing.assert_allclose(tensor[1], [[4.5, 2.0, 3.0], [0.0, 2.0, 0.0]])
    # The step length is the keyword elapsed, as Sensor.compute names it.
    empty = model.contacts_tensor(_records(device, (), (), ()), [ContactChannel.NORMAL], elapsed=500_000_000)
    assert empty.numpy().shape == (0, 1, 3)


@pytest.mark.parametrize("device", _DEVICES)
def test_contact_results_are_on_the_cpu_whatever_the_device_of_the_records(device) -> None:
    """Verify the documented placement: the contacts tensor and the records within a radius are CPU arrays."""
    model = ContactModel(radius=10.0)
    assert str(model.contacts_tensor(_records(device), [ContactChannel.NORMAL], 1).device) == "cpu"
    assert str(model.select(_records(device), [1.5, 2.0, 3.0]).forces.device) == "cpu"


def test_contacts_tensor_refuses_a_step_length_in_seconds() -> None:
    """Verify a float step length, as seconds would be, is refused rather than read as nanoseconds."""
    # Held here: a Warp array freed inside the failed call would clear its TypeError in Warp's DLPack deleter.
    records = _records("cpu")
    with pytest.raises(TypeError):
        ContactModel().contacts_tensor(records, [ContactChannel.IMPULSE], 0.5)


def test_records_of_different_sizes_are_refused() -> None:
    """Verify one force for two points is refused."""
    mismatched = _records("cpu", forces=(1.0,))
    with pytest.raises(ValueError, match="not 1 forces, 6 point values and 6 normal values"):
        ContactModel().measure(mismatched)


@pytest.mark.parametrize(("force", "text"), [(math.nan, "not nan"), (math.inf, "not inf")])
def test_force_that_is_not_finite_is_refused(force, text) -> None:
    """Verify a force that is not finite is an error and not a reading of no contact."""
    with pytest.raises(ValueError, match=text):
        ContactModel().measure(force)


def test_records_whose_net_force_is_not_finite_are_refused() -> None:
    """Verify records whose forces add up to a force that is not finite are refused, as the docstring says."""
    records = _records("cpu", forces=(math.inf, 1.0))
    with pytest.raises(ValueError, match="the contact force must be finite"):
        ContactModel().measure(records)
