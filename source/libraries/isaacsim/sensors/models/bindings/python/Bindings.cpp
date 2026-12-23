// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/sensors/models/RigidBodyState.hpp>
#include <isaacsim/sensors/models/contact/ContactModel.hpp>
#include <isaacsim/sensors/models/imu/ImuModel.hpp>
#include <isaacsim/sensors/models/joint_state/JointStateSample.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/vector.h>

#include <chrono>
#include <cstdint>
#include <new>
#include <optional>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace isaacsim::sensors::models;

NB_MODULE(_bindings, module)
{
    module.doc() = "Measurement models over Warp arrays. The C++ models are the only implementation.";

    nb::class_<ImuSample>(module, "ImuSample", R"doc(One IMU sample.

Each field is a float64 ``warp.array`` on the device of the inputs that produced the sample. The vectors are in the
sensor frame, which is the frame of the rigid body.)doc")
        .def_ro("specific_force", &ImuSample::specificForce,
                "Acceleration of the body less gravity, shaped ``(3,)``, in m/s^2.")
        .def_ro("coordinate_acceleration", &ImuSample::coordinateAcceleration,
                "Acceleration of the body, shaped ``(3,)``, in m/s^2.")
        .def_ro("angular_velocity", &ImuSample::angularVelocity, "Angular velocity, shaped ``(3,)``, in rad/s.")
        .def_ro("orientation", &ImuSample::orientation,
                "Body-to-world unit quaternion, shaped ``(4,)``, in (x, y, z, w) order.");

    nb::class_<ImuModel>(module, "ImuModel", R"doc(Ideal IMU at the origin of a rigid body, with no noise, bias or latency.

The model keeps no state. Each sample depends only on the body state that you pass to :meth:`measure`.

Args:
    gravity: World gravity vector, a float64 ``warp.array`` shaped ``(3,)``, in m/s^2. A zero vector means no gravity.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ImuModel

    >>> model = ImuModel(wp.array([0.0, 0.0, -9.81], dtype=wp.float64))
    >>> model.measure(
    ...     wp.array([0.0, 0.0, 0.0, 1.0], dtype=wp.float64),
    ...     wp.array([0.0, 0.0, 0.0], dtype=wp.float64),
    ...     wp.array([0.0, 0.0, 0.0], dtype=wp.float64),
    ... ).specific_force.numpy()
    array([0.  , 0.  , 9.81])
)doc")
        .def(nb::init<isaacsim::common::array::Array>(), nb::arg("gravity"),
             R"doc(Create a model for a world with a given gravity.

Args:
    gravity: World gravity vector, a float64 ``warp.array`` shaped ``(3,)``, in m/s^2.)doc")
        .def(
            "measure",
            [](const ImuModel& model, const isaacsim::common::array::Array& orientation,
               const isaacsim::common::array::Array& linearAcceleration,
               const isaacsim::common::array::Array& angularVelocity) -> ImuSample
            {
                RigidBodyState state;
                state.orientation = orientation;
                state.linearAcceleration = linearAcceleration;
                state.angularVelocity = angularVelocity;
                return model.measure(state);
            },
            nb::arg("orientation"), nb::arg("linear_acceleration"), nb::arg("angular_velocity"),
            R"doc(Compute the IMU sample for a rigid-body state.

The IMU is at the origin of the body and has the axes of the body. The model adds no lever-arm term for a center of
mass that is not at the origin. All arguments are float64 ``warp.array`` objects on the same device, and all components
must be finite.

Args:
    orientation: Body-to-world rotation, shaped ``(4,)``, as an (x, y, z, w) quaternion. The model normalizes it and
        reads a zero quaternion as the identity.
    linear_acceleration: Acceleration of the body in the world frame, shaped ``(3,)``, in m/s^2, as the physics engine
        reports it. It includes gravity: a body in free fall reports the gravity vector, and a body at rest reports zero.
    angular_velocity: Angular velocity of the body in the world frame, shaped ``(3,)``, in rad/s.

Returns:
    The sample, with its vectors in the sensor frame and its orientation in (x, y, z, w) order. Its arrays are on the
    device of the arguments.

Raises:
    ValueError: If an argument has the wrong shape, or the arguments are on different devices.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ImuModel

    >>> model = ImuModel(wp.array([0.0, 0.0, -9.81], dtype=wp.float64))
    >>> sample = model.measure(
    ...     wp.array([0.0, 0.0, 0.0, 1.0], dtype=wp.float64),
    ...     wp.array([0.0, 0.0, 0.0], dtype=wp.float64),
    ...     wp.array([0.0, 0.0, 0.5], dtype=wp.float64),
    ... )
    >>> sample.specific_force.numpy()
    array([0.  , 0.  , 9.81])
)doc");

    nb::class_<JointStateSample>(module, "JointStateSample",
                                 R"doc(State of the degrees of freedom (DOFs) of one articulation at one sample.

Each field is a ``warp.array`` shaped ``(D,)``, where D is the number of DOFs, in articulation order. A revolute DOF is
in radians, with efforts in N·m, and a prismatic DOF in meters, with efforts in N, as the engine reports them on a
simulation stage, which is in meters and kilograms.

Args:
    positions: Position of each DOF.
    velocities: Velocity of each DOF.
    efforts: Applied effort of each DOF (projected joint force), in N·m or N, or ``None`` where the engine does not
        serve projected joint forces.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import JointStateSample

    >>> sample = JointStateSample(
    ...     wp.array([0.5, 0.1], dtype=wp.float64),
    ...     wp.array([1.0, 0.0], dtype=wp.float64),
    ...     wp.array([2.0, -3.0], dtype=wp.float64),
    ... )
    >>> sample.is_usable(2)
    True
)doc")
        .def(
            "__init__",
            [](JointStateSample* self, isaacsim::common::array::Array positions,
               isaacsim::common::array::Array velocities, std::optional<isaacsim::common::array::Array> efforts) {
                new (self) JointStateSample{ std::move(positions), std::move(velocities), std::move(efforts) };
            },
            nb::arg("positions"), nb::arg("velocities"), nb::arg("efforts") = nb::none(),
            R"doc(Create a joint state sample from the DOF arrays of one articulation.

Args:
    positions: Position of each DOF, a ``warp.array`` shaped ``(D,)``.
    velocities: Velocity of each DOF, a ``warp.array`` shaped ``(D,)``.
    efforts: Applied effort of each DOF, a ``warp.array`` shaped ``(D,)``, or ``None``.)doc")
        .def_ro("positions", &JointStateSample::positions, "Position of each DOF, shaped ``(D,)``.")
        .def_ro("velocities", &JointStateSample::velocities, "Velocity of each DOF, shaped ``(D,)``.")
        .def_ro("efforts", &JointStateSample::efforts, "Applied effort of each DOF, shaped ``(D,)``, or ``None``.")
        .def("is_usable", &JointStateSample::isUsable, nb::arg("dof_count"),
             R"doc(Check that the sample can be used, as the joint state sensor does.

Args:
    dof_count: Number of DOFs of the articulation.

Returns:
    True if each field that is not ``None`` holds exactly ``dof_count`` elements and every element is finite.

Example:

.. code-block:: python

    >>> import math
    >>> import warp as wp
    >>> from isaacsim.sensors.models import JointStateSample

    >>> values = wp.array([0.0, math.nan], dtype=wp.float64)
    >>> JointStateSample(values, values, values).is_usable(2)
    False
)doc");

    nb::class_<ContactThreshold>(
        module, "ContactThreshold", R"doc(The minimum and the maximum force that a contact sensor reports.

Args:
    minimum: Force below which there is no contact. The default is 0.01.
    maximum: Force at which the reading is clamped. The default is 100000.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactThreshold

    >>> ContactThreshold(0.5, 20.0).maximum
    20.0
)doc")
        .def(nb::init<>())
        .def(
            "__init__",
            [](ContactThreshold* self, double minimum, double maximum) {
                new (self) ContactThreshold{ minimum, maximum };
            },
            nb::arg("minimum"), nb::arg("maximum"))
        .def_rw("minimum", &ContactThreshold::minimum, R"doc(Force below which there is no contact.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactThreshold

    >>> ContactThreshold(0.5, 20.0).minimum
    0.5
)doc")
        .def_rw("maximum", &ContactThreshold::maximum, R"doc(Force at which the reading is clamped.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactThreshold

    >>> ContactThreshold(0.5, 20.0).maximum
    20.0
)doc");

    module.def(
        "is_valid_threshold", [](const ContactThreshold& threshold) { return isValidThreshold(threshold); },
        nb::arg("threshold"),
        R"doc(Check that a contact threshold is finite, not negative and ascending.

Args:
    threshold: Threshold to check.

Returns:
    True if the threshold can be used.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactThreshold, is_valid_threshold

    >>> is_valid_threshold(ContactThreshold(2.0, 1.0))
    False
)doc");

    nb::class_<ContactReading>(module, "ContactReading", R"doc(What a contact sensor reports for one step.)doc")
        .def_ro("force", &ContactReading::force,
                R"doc(Force magnitude, clamped to the maximum of the threshold. It is 0 when there is no contact.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactModel

    >>> ContactModel().measure(0.001).force
    0.0
)doc")
        .def_ro("in_contact", &ContactReading::inContact, R"doc(True if the force reaches the minimum of the threshold.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactModel

    >>> ContactModel().measure(5.0).in_contact
    True
)doc");

    nb::class_<ContactRecords>(module, "ContactRecords", R"doc(The contact records of one body.

The force of a record times its normal is the force that the other body exerts on the body.

Args:
    forces: Force magnitude of each of the C records, shaped ``(C,)``.
    points: World-frame point of each contact, shaped ``(C, 3)``.
    normals: Unit normal of each contact, shaped ``(C, 3)``.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactModel, ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0, 4.0], dtype=wp.float64),
    ...     wp.array([[1.5, 2.0, 3.25], [4.5, 2.0, 3.0]], dtype=wp.float64),
    ...     wp.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=wp.float64),
    ... )
    >>> ContactModel().measure(records).force
    5.0
)doc")
        .def(
            "__init__",
            [](ContactRecords* self, isaacsim::common::array::Array forces, isaacsim::common::array::Array points,
               isaacsim::common::array::Array normals) {
                new (self) ContactRecords{ std::move(forces), std::move(points), std::move(normals) };
            },
            nb::arg("forces"), nb::arg("points"), nb::arg("normals"))
        .def_ro("forces", &ContactRecords::forces, R"doc(Force magnitude of each record, shaped ``(C,)``.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0], dtype=wp.float64),
    ...     wp.array([[1.0, 2.0, 3.0]], dtype=wp.float64),
    ...     wp.array([[0.0, 0.0, 1.0]], dtype=wp.float64),
    ... )
    >>> records.forces.shape
    (1,)
)doc")
        .def_ro("points", &ContactRecords::points, R"doc(Point of each contact in the world frame, shaped ``(C, 3)``.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0], dtype=wp.float64),
    ...     wp.array([[1.0, 2.0, 3.0]], dtype=wp.float64),
    ...     wp.array([[0.0, 0.0, 1.0]], dtype=wp.float64),
    ... )
    >>> records.points.shape
    (1, 3)
)doc")
        .def_ro("normals", &ContactRecords::normals, R"doc(Unit normal of each contact, shaped ``(C, 3)``.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0], dtype=wp.float64),
    ...     wp.array([[1.0, 2.0, 3.0]], dtype=wp.float64),
    ...     wp.array([[0.0, 0.0, 1.0]], dtype=wp.float64),
    ... )
    >>> records.normals.shape
    (1, 3)
)doc");

    nb::enum_<ContactChannel>(module, "ContactChannel", R"doc(A channel of the contacts tensor.)doc")
        .value("POSITION", ContactChannel::ePosition, "The point of the contact, in the world frame.")
        .value("NORMAL", ContactChannel::eNormal, "The normal of the contact, along the force on the body.")
        .value("IMPULSE", ContactChannel::eImpulse,
               "The record's force along its contact normal, ``force * normal``, times the length of the step.");

    nb::class_<ContactModel>(module, "ContactModel", R"doc(The threshold and the radius of a contact sensor.

The model keeps no state. It applies the threshold to a force, selects the contacts that count, and builds the contacts
tensor. It builds its results on the CPU, whatever the device of the records.

Args:
    threshold: Minimum and maximum force that the model reports. The default is ``ContactThreshold()``.
    radius: Distance from the sensor within which a contact counts, or ``None`` to count every contact.

Raises:
    ValueError: If the threshold is not valid, or the radius is not finite and above 0.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactModel, ContactThreshold

    >>> reading = ContactModel(ContactThreshold(1.0, 10.0)).measure(50.0)
    >>> reading.force, reading.in_contact
    (10.0, True)
)doc")
        .def(nb::init<ContactThreshold, std::optional<double>>(), nb::arg("threshold") = ContactThreshold{},
             nb::arg("radius") = nb::none())
        .def_prop_ro("threshold", &ContactModel::threshold, R"doc(Minimum and maximum force that the model reports.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactModel, ContactThreshold

    >>> ContactModel(ContactThreshold(1.0, 10.0)).threshold.maximum
    10.0
)doc")
        .def_prop_ro("radius", &ContactModel::radius, R"doc(Distance within which a contact counts, or ``None``.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactModel

    >>> ContactModel(radius=0.5).radius
    0.5
)doc")
        .def("measure", nb::overload_cast<double>(&ContactModel::measure, nb::const_), nb::arg("force"),
             R"doc(Apply the threshold to the length of a net contact force.

Args:
    force: Length of the force.

Returns:
    The force clamped to the maximum, in contact if it reaches the minimum. Below the minimum, there is no force and
    no contact.

Raises:
    ValueError: If ``force`` is not finite.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.models import ContactModel

    >>> ContactModel().measure(0.001).in_contact
    False
)doc")
        .def("measure", nb::overload_cast<const ContactRecords&>(&ContactModel::measure, nb::const_), nb::arg("records"),
             R"doc(Apply the threshold to the net force of the records.

Args:
    records: Records to add.

Returns:
    The reading of the length of the sum of ``force * normal``.

Raises:
    ValueError: If the fields of ``records`` disagree in size, or the net force is not finite.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactModel, ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0, 3.0], dtype=wp.float64),
    ...     wp.array([[1.0, 2.0, 3.0], [1.0, 2.0, 3.0]], dtype=wp.float64),
    ...     wp.array([[0.0, 0.0, 1.0], [0.0, 0.0, -1.0]], dtype=wp.float64),
    ... )
    >>> ContactModel().measure(records).in_contact
    False
)doc")
        .def("select", &ContactModel::select, nb::arg("records"), nb::arg("sensor_position"),
             R"doc(Select the records that count.

Args:
    records: Records to select from.
    sensor_position: World-frame position of the sensor prim, three numbers. It is not used without a radius.

Returns:
    The records whose points are closer than the radius to ``sensor_position``, in order, as float64 arrays on the CPU,
    or ``records`` as given if the model has no radius.

Raises:
    ValueError: If the fields of ``records`` disagree in size.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactModel, ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0, 4.0], dtype=wp.float64),
    ...     wp.array([[1.5, 2.0, 3.25], [4.5, 2.0, 3.0]], dtype=wp.float64),
    ...     wp.array([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=wp.float64),
    ... )
    >>> ContactModel(radius=1.0).select(records, [1.5, 2.0, 3.0]).forces.numpy().tolist()
    [3.0]
)doc")
        .def(
            "contacts_tensor",
            [](const ContactModel& model, const ContactRecords& records, const std::vector<ContactChannel>& channels,
               std::int64_t elapsed)
            { return model.contactsTensor(records, channels, std::chrono::nanoseconds(elapsed)); },
            nb::arg("records"), nb::arg("channels"), nb::arg("elapsed"),
            R"doc(Build the contacts tensor of the records.

Args:
    records: Records to report.
    channels: Channels to report, in order.
    elapsed: Length of the step, in integer nanoseconds of simulation time.

Returns:
    A float64 tensor on the CPU, whatever the device of ``records``, shaped ``(N, C, 3)``: a vector for each of the C
    channels of each of the N records. The impulse is ``force * normal * elapsed``, with ``elapsed`` converted
    from nanoseconds to seconds, so the impulse is in newton-seconds for forces in newtons.

Raises:
    ValueError: If the fields of ``records`` disagree in size.
    RuntimeError: If the tensor would hold a value that is not finite.

Example:

.. code-block:: python

    >>> import warp as wp
    >>> from isaacsim.sensors.models import ContactChannel, ContactModel, ContactRecords

    >>> records = ContactRecords(
    ...     wp.array([3.0], dtype=wp.float64),
    ...     wp.array([[1.5, 2.0, 3.25]], dtype=wp.float64),
    ...     wp.array([[1.0, 0.0, 0.0]], dtype=wp.float64),
    ... )
    >>> channels = [ContactChannel.POSITION, ContactChannel.IMPULSE]
    >>> ContactModel().contacts_tensor(records, channels, 500_000_000).numpy().tolist()
    [[[1.5, 2.0, 3.25], [1.5, 0.0, 0.0]]]
)doc");
}
