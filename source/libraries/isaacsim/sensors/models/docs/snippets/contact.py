# SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
# SPDX-License-Identifier: Apache-2.0

"""Apply a contact model to the contact records of a body: select, read and report them."""

import numpy as np

# [start-contact]
import warp as wp
from isaacsim.sensors.models import ContactChannel, ContactModel, ContactRecords, ContactThreshold

records = ContactRecords(
    forces=wp.array([3.0, 4.0], dtype=wp.float64),
    points=wp.array([[1.5, 2.0, 3.25], [4.5, 2.0, 3.0]], dtype=wp.float64),
    normals=wp.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=wp.float64),
)
model = ContactModel(ContactThreshold(minimum=1.0, maximum=10.0), radius=1.0)
near = model.select(records, sensor_position=[1.5, 2.0, 3.0])  # the first record only
reading = model.measure(near)
# reading.force is 3.0 and reading.in_contact is True.
tensor = model.contacts_tensor(near, [ContactChannel.POSITION, ContactChannel.IMPULSE], elapsed=500_000_000)
# tensor.numpy() is [[[1.5, 2.0, 3.25], [1.5, 0.0, 0.0]]]: the impulse over half a second.
# [end-contact]

assert near.forces.numpy().tolist() == [3.0]
assert (reading.force, reading.in_contact) == (3.0, True)
assert np.allclose(tensor.numpy(), [[[1.5, 2.0, 3.25], [1.5, 0.0, 0.0]]]), tensor.numpy()
assert model.measure(records).force == 5.0
