// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "BindingUtils.hpp"

#include <isaacsim/client/prims/sensors/Sensor.hpp>
#include <isaacsim/client/prims/sensors/physics/PhysicsSensor.hpp>
#include <isaacsim/client/prims/sensors/physics/Sensors.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <string>
#include <vector>

namespace nb = nanobind;
namespace bindings = isaacsim::client::prims::bindings;
namespace interfaces = isaacsim::common::interfaces;

using namespace isaacsim::client::prims::sensors::physics;
using isaacsim::client::prims::sensors::OutputChannels;

namespace
{

template <class T>
nb::class_<T, PhysicsSensor> bindPhysicsSensor(nb::module_& m, const char* name)
{
    return nb::class_<T, PhysicsSensor>(m, name, R"doc(Batched physics sensor authoring.

Construction wraps existing OmniSensor prims or physics sensor subtypes without mutations.
Required model and base APIs are validated. Products and variables are validated only when accessed,
so assets without products can still be wrapped. Use define() for new sensors and products.
This API authors configuration; it does not run a physics engine or return readings.

Args:
    context: Simulation data context retained by the wrapper.
    paths: Sensor paths or regular expressions resolving to existing sensors.
    product_paths: One product per sensor, or empty for <sensor>/RenderProduct.

Raises:
    ValueError: If required schemas do not match or multiple physics models are applied.
    RuntimeError: If a path is missing or has the wrong type.
    StatusError: If schema inspection or stage access fails.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.sensors.physics import ContactSensor, ImuSensor, JointStateSensor, RaycastSensor

    >>> contact = ContactSensor.define(context, "/Contact")
    >>> imu = ImuSensor.define(context, "/Imu")
    >>> joint_state = JointStateSensor.define(context, "/Robot/JointState")
    >>> rays = RaycastSensor.define(context, "/Rays")
    >>> existing = ContactSensor(context, "/Contact")
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&, const std::vector<std::string>&>(),
             nb::arg("context"), nb::arg("paths"), nb::kw_only(), nb::arg("product_paths") = std::vector<std::string>{})
        .def_static("define", &T::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("product_paths") = std::vector<std::string>{}, nb::arg("outputs") = nb::none(),
                    nb::arg("output_channels") = OutputChannels{},
                    nb::arg("provider") = PhysicsSensor::s_kDefaultProvider, nb::arg("host") = nb::none(),
                    nb::arg("enabled") = nb::none(), nb::arg("frame_rate") = nb::none(),
                    R"doc(Create sensor prims, products, and selected measurement RenderVars.

Args:
    context: Simulation data context retained by the wrapper.
    paths: New distinct literal sensor paths.
    product_paths: One new product path per sensor, or empty for sensor children.
    outputs: Ordered source names shared across the batch. None selects the model defaults.
    output_channels: Channel selections keyed by selected source name. Omitted entries use default channels.
    provider: Token of the sensor participant provider that serves every product, authored as
        ``isaac:sensor:provider``. The default, ``DEFAULT_PROVIDER`` (``"physics"``), is the token of the physics
        provider of ``isaacsim.sensors.physics.sensor``. None authors no token, which leaves routing to the provider
        that claims the model schema.
    host: Host whose sensor participant serves every product, authored as ``isaac:sensor:host``. None leaves host 0.
    enabled: Whether sensor participants serve every product, authored as ``isaac:sensor:enabled``. None leaves
        them enabled. The products get ``IsaacSensorPublicationAPI`` when any of ``provider``, ``host`` and
        ``enabled`` is authored; ``get_render_products().set_publication`` changes them later.
    frame_rate: Frame rate of every sensor, a ``RationalRate`` authored as ``omni:sensor:frameRate``. None authors
        none, so the sensors keep their model's default. ``set_frame_rates`` changes it later.

Returns:
    Wrapper over the new sensors and their output prims.

Raises:
    ValueError: If paths, outputs, or channel selections are empty, duplicated, unsupported, or incompatible, or
        ``frame_rate`` has a numerator or denominator above 2^53.
    RuntimeError: If the context cannot apply ``IsaacSensorPublicationAPI`` to a product, or authoring fails and the
        created prims cannot all be removed.
    StatusError: If the backend cannot author the requested prims.

Example:

.. code-block:: python

    >>> from isaacsim.client.prims.sensors.physics import RaycastSensor

    >>> point_cloud = RaycastSensor.define(context, "/PointCloudRays", outputs=["PointCloud"],
    ...     output_channels={"PointCloud": ["Coordinates", "Flags", "ObjectId"]})
    >>> point_cloud.get_render_vars().get_source_names()
    ['PointCloud']
)doc");
}

void bindPhysicsSensorBase(nb::module_& m)
{
    auto physicsSensor = nb::class_<PhysicsSensor, isaacsim::client::prims::sensors::Sensor>(
        m, "PhysicsSensor", "Abstract physics sensor authoring base with shared transforms and frame rates.");
    bindings::bindAbstractDefine(physicsSensor, "the 'define' method of a concrete physics sensor class");
    // The token that every define() authors when no provider is given.
    physicsSensor.attr("DEFAULT_PROVIDER") = PhysicsSensor::s_kDefaultProvider;
}

void bindContactSensor(nb::module_& m)
{
    auto contact = bindPhysicsSensor<ContactSensor>(m, "ContactSensor");
    // The names of the outputs and of the Contacts channels, to select and read them.
    contact.attr("FORCE_MAGNITUDE") = ContactSensor::s_kForceMagnitude;
    contact.attr("IN_CONTACT") = ContactSensor::s_kInContact;
    contact.attr("CONTACTS") = ContactSensor::s_kContacts;
    contact.attr("POSITION_CHANNEL") = ContactSensor::s_kPositionChannel;
    contact.attr("NORMAL_CHANNEL") = ContactSensor::s_kNormalChannel;
    contact.attr("IMPULSE_CHANNEL") = ContactSensor::s_kImpulseChannel;
    contact
        .def("set_thresholds", &ContactSensor::setThresholds, nb::arg("thresholds"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set minimum and maximum contact force thresholds.

Args:
    thresholds: Finite nonnegative bounds broadcastable to (N, 2), with minimum <= maximum.
        Forces are in newtons, as every simulation stage is in meters and kilograms
        (:ref:`isaacsim-libraries-conventions-stages`).
    indices: Optional sensor indices; None selects all sensors.

Raises:
    ValueError: If bounds are unordered, negative, nonfinite, or have an incompatible shape.
    StatusError: If the backend cannot write the attributes.

Example:

.. code-block:: python

    >>> import numpy as np

    >>> contact.set_thresholds(np.array([[0.1, 100.0]], dtype=np.float32))
)doc")
        .def("get_thresholds", &ContactSensor::getThresholds, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Read minimum and maximum contact force thresholds.

Args:
    indices: Optional sensor indices; None selects all sensors.

Returns:
    Float32 (N, 2) array in newtons.

Raises:
    StatusError: If the attributes are unavailable or cannot be read. On OVStage, which applies no schema defaults,
        a value that was never written is unavailable; OpenUSD returns the schema default.

Example:

.. code-block:: python

    >>> thresholds = contact.get_thresholds().numpy()
)doc")
        .def("set_radii", &ContactSensor::setRadii, nb::arg("radii"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the contact region radii.

Args:
    radii: Finite radii in meters, broadcastable to (N, 1), as every simulation stage is in meters
        (:ref:`isaacsim-libraries-conventions-stages`).
        Use nonnegative values, or -1 to include all body contacts.
    indices: Optional sensor indices; None selects all sensors.

Raises:
    ValueError: If radii are invalid or have an incompatible shape.
    StatusError: If the backend cannot write the attributes.

Example:

.. code-block:: python

    >>> import numpy as np

    >>> contact.set_radii(np.array([[-1.0]], dtype=np.float32))
)doc")
        .def("get_radii", &ContactSensor::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Read the contact region radii.

Args:
    indices: Optional sensor indices; None selects all sensors.

Returns:
    Float32 (N, 1) array in meters; -1 includes all body contacts.

Raises:
    StatusError: If the attributes are unavailable or cannot be read. On OVStage, which applies no schema defaults,
        a value that was never written is unavailable; OpenUSD returns the schema default.

Example:

.. code-block:: python

    >>> radii = contact.get_radii().numpy()
)doc");
}

void bindImuSensor(nb::module_& m)
{
    auto imu = bindPhysicsSensor<ImuSensor>(m, "ImuSensor");
    // The names of the outputs, to select and read them.
    imu.attr("SPECIFIC_FORCE") = ImuSensor::s_kSpecificForce;
    imu.attr("ANGULAR_VELOCITY") = ImuSensor::s_kAngularVelocity;
    imu.attr("ORIENTATION") = ImuSensor::s_kOrientation;
    imu.attr("COORDINATE_ACCELERATION") = ImuSensor::s_kCoordinateAcceleration;
    imu.def("set_filter_widths", &ImuSensor::setFilterWidths, nb::arg("filter_widths"), nb::kw_only(),
            nb::arg("indices") = nb::none(),
            R"doc(Set IMU rolling-average filter widths.

Args:
    filter_widths: Positive int32 measurement counts for acceleration, angular velocity, and orientation,
        in that order; broadcastable to (N, 3).
    indices: Optional sensor indices; None selects all sensors.

Raises:
    ValueError: If widths are invalid or have an incompatible shape.
    StatusError: If the backend cannot write the attributes. Earlier writes can remain applied.

Example:

.. code-block:: python

    >>> import numpy as np

    >>> imu.set_filter_widths(np.array([[4, 4, 1]], dtype=np.int32))
)doc")
        .def("get_filter_widths", &ImuSensor::getFilterWidths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Read IMU rolling-average filter widths.

Args:
    indices: Optional sensor indices; None selects all sensors.

Returns:
    Int32 (N, 3) measurement counts for acceleration, angular velocity, and orientation.

Raises:
    StatusError: If the attributes are unavailable or cannot be read. On OVStage, which applies no schema defaults,
        a value that was never written is unavailable; OpenUSD returns the schema default.

Example:

.. code-block:: python

    >>> widths = imu.get_filter_widths().numpy()
)doc");
}

void bindJointStateSensor(nb::module_& m)
{
    auto jointState = bindPhysicsSensor<JointStateSensor>(m, "JointStateSensor");
    // The names of the outputs, to select and read them.
    jointState.attr("POSITIONS") = JointStateSensor::s_kPositions;
    jointState.attr("VELOCITIES") = JointStateSensor::s_kVelocities;
    jointState.attr("EFFORTS") = JointStateSensor::s_kEfforts;
}

void bindRaycastSensor(nb::module_& m)
{
    bindPhysicsSensor<RaycastSensor>(m, "RaycastSensor")
        .def("set_rays", &RaycastSensor::setRays, nb::arg("origins"), nb::arg("directions"), nb::kw_only(),
             nb::arg("time_offsets") = nb::none(), nb::arg("indices") = nb::none(),
             R"doc(Set one ray pattern for every selected sensor and derive numRays.

Validation precedes writes. Attribute writes are not transactional: a backend failure can leave
partial updates. Select sensors in separate calls to assign different ray patterns. Since sensors can hold
patterns with different ray counts, read them with ``get_attribute_values`` for ``"rayOrigins"``,
``"rayDirections"``, and ``"rayTimeOffsets"``.

Args:
    origins: Finite nonempty (R, 3) local origins in meters, as every simulation stage is in meters
        (:ref:`isaacsim-libraries-conventions-stages`).
    directions: Finite nonzero (R, 3) local directions; unit length is not required.
    time_offsets: Optional finite (R,) offsets in seconds. None or empty means zero offsets.
    indices: Optional sensor indices; None selects all sensors.

Raises:
    ValueError: If the pattern is invalid or array shapes do not match.
    StatusError: If the backend cannot write the attributes. Earlier writes can remain applied.

Example:

.. code-block:: python

    >>> import numpy as np

    >>> rays.set_rays(np.array([[0, 0, 0]], dtype=np.float32),
    ...     np.array([[1, 0, 0]], dtype=np.float32))
)doc")
        .def("set_ranges", &RaycastSensor::setRanges, nb::arg("ranges"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set minimum and maximum ray hit ranges.

Args:
    ranges: Finite nonnegative bounds in meters, broadcastable to (N, 2), with minimum <= maximum, as
        every simulation stage is in meters (:ref:`isaacsim-libraries-conventions-stages`).
    indices: Optional sensor indices; None selects all sensors.

Raises:
    ValueError: If ranges are unordered, negative, nonfinite, or have an incompatible shape.
    StatusError: If the backend cannot write the attributes. Earlier writes can remain applied.

Example:

.. code-block:: python

    >>> import numpy as np

    >>> rays.set_ranges(np.array([[0.0, 50.0]], dtype=np.float32))
)doc")
        .def("get_ranges", &RaycastSensor::getRanges, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Read minimum and maximum ray hit ranges.

Args:
    indices: Optional sensor indices; None selects all sensors.

Returns:
    Float32 (N, 2) array in meters.

Raises:
    StatusError: If the attributes are unavailable or cannot be read. On OVStage, which applies no schema defaults,
        a value that was never written is unavailable; OpenUSD returns the schema default.

Example:

.. code-block:: python

    >>> ranges = rays.get_ranges().numpy()
)doc")
        .def("set_output_frames", &RaycastSensor::setOutputFrames, nb::arg("output_frames"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the coordinate frame for ray hit positions and normals.

Args:
    output_frames: SENSOR or WORLD; one shared string or one string per selected sensor.
    indices: Optional sensor indices; None selects all sensors.

Raises:
    ValueError: If a frame is unsupported or the number of values is incompatible.
    StatusError: If the backend cannot write the attributes.

Example:

.. code-block:: python

    >>> rays.set_output_frames("WORLD")
)doc")
        .def("get_output_frames", &RaycastSensor::getOutputFrames, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Read the coordinate frame for ray hit positions and normals.

Args:
    indices: Optional sensor indices; None selects all sensors.

Returns:
    SENSOR or WORLD, one per selected sensor.

Raises:
    StatusError: If the attribute is unavailable or cannot be read. On OVStage, which applies no schema defaults,
        a value that was never written is unavailable; OpenUSD returns the schema default.

Example:

The default frame reads on OpenUSD only: OVStage applies no schema defaults, so it cannot read a frame that was never
set.

.. code-block:: python

    >>> rays.get_output_frames()  # doctest: +OPENUSD_ONLY
    ['SENSOR']
)doc");
}

} // namespace

void bindPhysicsSensors(nb::module_& m)
{
    bindPhysicsSensorBase(m);
    bindContactSensor(m);
    bindImuSensor(m);
    bindJointStateSensor(m);
    bindRaycastSensor(m);
}
