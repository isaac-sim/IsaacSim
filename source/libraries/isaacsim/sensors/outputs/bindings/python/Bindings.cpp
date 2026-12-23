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

/**
 * @file
 * @brief Python bindings of the names and reading of the runtime output attributes of sensors.
 */

#include <dlpack/dlpack.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/sensors/outputs/OutputFrames.hpp>
#include <isaacsim/sensors/outputs/details/OutputAttributes.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;

namespace
{

// Most dimensions a warp.array holds.
constexpr size_t g_kMaxWarpDimensions = 4;

/**
 * @brief Convert field values to Python: a warp.array of 1 to 4 dimensions, or else a NumPy array.
 * @details Warp holds neither scalars of 0 dimensions nor more than 4 dimensions, so such a field reads as a NumPy
 * array on the host, in its true shape.
 */
nb::object toPython(const std::optional<isaacsim::common::array::Array>& values)
{
    namespace array = isaacsim::common::array;
    if (!values)
    {
        return nb::none();
    }
    if (values->ndim() >= 1 && values->ndim() <= g_kMaxWarpDimensions)
    {
        return nb::cast(*values);
    }
    auto host = std::make_unique<array::Array>(values->toDevice(array::Device::Cpu()).contiguous());
    const DLTensor tensor = array::toDLPackBorrowed(*host);
    std::vector<size_t> shape(static_cast<size_t>(tensor.ndim));
    for (size_t axis = 0; axis < shape.size(); ++axis)
    {
        shape[axis] = static_cast<size_t>(tensor.shape[axis]);
    }
    nb::capsule owner(host.get(), [](void* pointer) noexcept { delete static_cast<array::Array*>(pointer); });
    host.release();
    nb::ndarray<nb::numpy> converted(tensor.data, shape.size(), shape.data(), owner, nullptr,
                                     nb::dlpack::dtype{ tensor.dtype.code, tensor.dtype.bits, tensor.dtype.lanes });
    return nb::cast(converted);
}

} // namespace

NB_MODULE(_bindings, module)
{
    namespace outputs = isaacsim::sensors::outputs;
    module.doc() = "Names and reading of the runtime output attributes of sensors.";

    // Names of the output attributes that the sensor participant writes on each RenderVar, for this package's tests and
    // snippet; isaacsim.sensors.outputs exports none of them but SIMPLE_FIELD.
    module.attr("OUTPUT_SCHEMA_VERSION") = outputs::details::g_kOutputSchemaVersion;
    module.attr("FRAME_SCHEMA_VERSION_ATTRIBUTE") = outputs::details::g_kFrameSchemaVersionAttribute;
    module.attr("FRAME_VALID_ATTRIBUTE") = outputs::details::g_kFrameValidAttribute;
    module.attr("FRAME_ID_ATTRIBUTE") = outputs::details::g_kFrameIdAttribute;
    module.attr("FRAME_START_TIME_ATTRIBUTE") = outputs::details::g_kFrameStartTimeAttribute;
    module.attr("FRAME_END_TIME_ATTRIBUTE") = outputs::details::g_kFrameEndTimeAttribute;
    module.attr("VALUE_SUFFIX") = outputs::details::g_kValueSuffix;
    module.attr("SHAPE_SUFFIX") = outputs::details::g_kShapeSuffix;
    module.attr("MISSING_DIMENSION") = outputs::details::g_kMissingDimension;
    module.attr("SIMPLE_FIELD") = outputs::g_kSimpleField;
    module.def(
        "output_attribute",
        [](const std::string& sourceName, const std::string& field, const std::string& suffix)
        { return outputs::details::outputAttribute(sourceName, field, suffix); },
        nb::arg("source_name"), nb::arg("field"), nb::arg("suffix"),
        R"doc(Name the attribute of one field of the AOV that a RenderVar requests.

The attribute is ``sensor:output:<source_name>:<field>:<suffix>``, with each name encoded as one namespace component:
an identifier that does not start with ``_e_`` as itself, and any other name as ``_e_`` followed by the lowercase
hexadecimal digits of its UTF-8 bytes. An empty ``field`` names the field of a simple output, whose single tensor is the
whole AOV: ``sensor:output:<source_name>:<suffix>``.

Args:
    source_name: The ``sourceName`` of the RenderVar, which identifies the AOV.
    field: Name of the field within the AOV, or an empty string for a simple output.
    suffix: ``VALUE_SUFFIX`` for the values, or ``SHAPE_SUFFIX`` for the logical dimensions.

Returns:
    The attribute name.
)doc");

    nb::enum_<outputs::OutputFrameStatus>(
        module, "OutputFrameStatus", "What the stage holds for the current frame of a RenderVar.")
        .value("UNPUBLISHED", outputs::OutputFrameStatus::eUnpublished, "The RenderVar holds no frame.")
        .value("INVALID", outputs::OutputFrameStatus::eInvalid,
               "The frame is not a valid measurement; only its ``frame_id`` is meaningful.")
        .value("VALID", outputs::OutputFrameStatus::eValid, "The frame is a complete, valid measurement.")
        .value("UNSUPPORTED_SCHEMA", outputs::OutputFrameStatus::eUnsupportedSchema,
               "The frame follows another version of the output attribute contract than this package reads.")
        .value("MALFORMED", outputs::OutputFrameStatus::eMalformed,
               "The RenderVar's attributes break the output attribute contract, for example a shape that does not "
               "match its values or a valid frame read with fields whose RenderVar has no ``sourceName`` to select its "
               "AOV; ``error`` says how.");
    nb::enum_<outputs::OutputFieldStatus>(module, "OutputFieldStatus", "What the stage holds for one field of a frame.")
        .value("PRESENT", outputs::OutputFieldStatus::ePresent,
               "The field has values: a tensor in its logical shape, possibly empty, or a parameter.")
        .value("MISSING", outputs::OutputFieldStatus::eMissing, "The field is marked missing: its shape is (-1,).")
        .value("NOT_HELD", outputs::OutputFieldStatus::eNotHeld,
               "The RenderVar holds no such field, for example a field name the AOV does not have, or a field of "
               "an AOV that the RenderVar's ``sourceName`` no longer selects.")
        .value("FRAME_NOT_VALID", outputs::OutputFieldStatus::eFrameNotValid,
               "The frame is not valid, so its fields are not read.");
    nb::class_<outputs::OutputField>(module, "OutputField", "One field of a frame.")
        .def_ro("name", &outputs::OutputField::name, "Field name as requested; ``SIMPLE_FIELD`` for a simple output.")
        .def_ro("status", &outputs::OutputField::status, "What the stage holds for the field.")
        .def_prop_ro(
            "values", [](const outputs::OutputField& self) { return toPython(self.values); },
            nb::for_getter(nb::sig("def values(self, /) -> warp.array | numpy.ndarray | None")),
            "Values in the field's logical shape when ``status`` is ``PRESENT``, otherwise None: a ``warp.array`` of 1 "
            "to 4 dimensions, or a ``numpy.ndarray`` on the host for a tensor of 0 or more than 4 dimensions, which "
            "warp cannot hold. A scalar parameter reads as one value of shape (1,).");
    nb::class_<outputs::OutputFrame>(module, "OutputFrame", "The current frame of one RenderVar.")
        .def_ro("path", &outputs::OutputFrame::path, "RenderVar prim.")
        .def_ro("status", &outputs::OutputFrame::status, "What the stage holds for the frame.")
        .def_prop_ro("valid", &outputs::OutputFrame::valid, "Whether ``status`` is ``VALID``.")
        .def_ro("frame_id", &outputs::OutputFrame::frameId,
                "Identity of the publication, or None if nothing was published on the RenderVar.")
        .def_ro("start_time", &outputs::OutputFrame::startTime,
                "Start of the capture interval, in simulation nanoseconds; 0 unless the frame is valid.")
        .def_ro("end_time", &outputs::OutputFrame::endTime,
                "End of the capture interval, in simulation nanoseconds; 0 unless the frame is valid.")
        .def_ro("fields", &outputs::OutputFrame::fields, "One per requested field, in request order.")
        .def_ro("error", &outputs::OutputFrame::error,
                "How the RenderVar breaks the output attribute contract when ``status`` is ``MALFORMED``; otherwise "
                "empty.")
        .def(
            "field",
            [](const outputs::OutputFrame& self, const std::string& name)
            {
                const auto* values = self.field(name);
                return toPython(values ? std::optional<isaacsim::common::array::Array>(*values) : std::nullopt);
            },
            nb::arg("name") = outputs::g_kSimpleField,
            nb::sig("def field(self, name: str = '') -> warp.array | numpy.ndarray | None"),
            R"doc(Get the values of a field.

Args:
    name: Field name, or ``SIMPLE_FIELD`` for a simple output.

Returns:
    The values in the field's logical shape, as ``OutputField.values`` gives them, or None if the field is not present
    or was not requested.

Example:

.. code-block:: python

    frame = read_output_frames(context, "/Render/Lidar/PointCloud", ["Coordinates", "Counts"]).frames[0]
    if frame.valid:
        count = int(frame.field("Counts").numpy().reshape(-1)[0])
)doc");
    nb::class_<outputs::OutputFrames>(
        module, "OutputFrames", "The current frames of several RenderVars, read from one state.")
        .def_ro("frames", &outputs::OutputFrames::frames, "One per selected RenderVar, in selection order.")
        .def_ro("time", &outputs::OutputFrames::time,
                "Simulation time, in nanoseconds, of the state read or, for a table that a context composes from live "
                "reads while no run is in progress, the latest published time observed before the reads. Each frame's "
                "own time is its capture interval, which can end before this time.");
    nb::class_<outputs::OutputSelection>(module, "OutputSelection", "One RenderVar to read, and the fields to read.")
        .def(
            "__init__",
            [](outputs::OutputSelection* self, std::string path, std::vector<std::string> fields) {
                new (self) outputs::OutputSelection{ std::move(path), std::move(fields) };
            },
            nb::arg("path"), nb::arg("fields") = std::vector<std::string>{ outputs::g_kSimpleField },
            R"doc(Select one RenderVar to read with ``read_output_frames``.

Args:
    path: RenderVar prim.
    fields: Fields to read, each once: ``[SIMPLE_FIELD]`` for a simple output, such as an IMU's ``SpecificForce``, or
        the tensor and parameter names of a composite output, such as a lidar's ``PointCloud``.

Example:

.. code-block:: python

    >>> from isaacsim.sensors.outputs import OutputSelection

    >>> selection = OutputSelection("/Render/Lidar/PointCloud", ["Coordinates", "Counts"])
    >>> selection.fields
    ['Coordinates', 'Counts']
)doc")
        .def_rw("path", &outputs::OutputSelection::path, "RenderVar prim.")
        .def_rw(
            "fields", &outputs::OutputSelection::fields,
            "The fields to read, each once; ``[SIMPLE_FIELD]`` for a simple output, or the composite output's names.");
    module.def(
        "read_output_frames",
        [](const isaacsim::common::interfaces::IContext& context, isaacsim::common::interfaces::Query renderVars,
           const std::vector<std::string>& fields, std::optional<int64_t> time)
        {
            namespace interfaces = isaacsim::common::interfaces;
            const interfaces::IData& data = interfaces::bindings::requireData(context);
            std::optional<interfaces::Result<outputs::OutputFrames>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(outputs::readOutputFrames(data, renderVars, fields, time));
            }
            return interfaces::bindings::checked(std::move(*result));
        },
        nb::arg("data"), nb::arg("render_vars"),
        nb::arg("fields") = std::vector<std::string>{ outputs::g_kSimpleField }, nb::arg("time") = nb::none(),
        R"doc(Read the current frame of each selected RenderVar, with the same fields, from one consistent state.

Every attribute of every frame comes from the same state in one ``read_attributes`` call, so a frame's metadata and
values belong to the same publication, even while the simulation steps; a provider that composes a table from live
reads, as a context does while no run is in progress, is only as consistent as it documents. A read with fields first
reads each RenderVar's ``sourceName``, as currently authored, with ``read``; it selects the AOV whose fields the
RenderVar holds.

Each frame and field reports its ``status``. A present tensor field is reshaped to the dimensions in its ``shape``
attribute, which holds them as a list or, as a context lays it out, as a column. A RenderVar whose attributes break the
output attribute contract reads as a ``MALFORMED`` frame with the reason in its ``error``; the others read normally.

Args:
    data: Data to read, such as a context over the simulated stage or a ``SimulationView``.
    render_vars: RenderVar prims: a Query, one path, or a list of paths, each once. They can select different AOVs.
    fields: Fields to read, each once: ``[SIMPLE_FIELD]`` for a simple output, such as an IMU's ``SpecificForce``, or
        the tensor and parameter names of a composite output, such as a lidar's ``PointCloud``.
    time: Earlier simulation time in nanoseconds to read the state after, or None for the current state.

Returns:
    An ``OutputFrames`` with one ``OutputFrame`` per RenderVar, in selection order.

Raises:
    StatusError: If a field is repeated (INVALID_ARGUMENT), or the read fails.

Example:

.. code-block:: python

    frames = read_output_frames(context, ["/Render/Imu/SpecificForce"])
    frame = frames.frames[0]
    if frame.valid:
        force = frame.field().numpy()  # shape (1, 3)
)doc");
    module.def(
        "read_output_frames",
        [](const isaacsim::common::interfaces::IContext& context,
           const std::vector<outputs::OutputSelection>& selections, std::optional<int64_t> time)
        {
            namespace interfaces = isaacsim::common::interfaces;
            const interfaces::IData& data = interfaces::bindings::requireData(context);
            std::optional<interfaces::Result<outputs::OutputFrames>> result;
            {
                nb::gil_scoped_release release;
                result.emplace(outputs::readOutputFrames(data, selections, time));
            }
            return interfaces::bindings::checked(std::move(*result));
        },
        nb::arg("data"), nb::arg("selections"), nb::arg("time") = nb::none(),
        R"doc(Read the current frames of RenderVars with different fields, such as simple and composite outputs, together.

As the other form, in one ``read_attributes`` call for all ``selections``, so the frames describe the same state,
unless the provider documents a table composed from live reads.

Args:
    data: Data to read, such as a context over the simulated stage or a ``SimulationView``.
    selections: ``OutputSelection`` per RenderVar, each RenderVar once.
    time: Earlier simulation time in nanoseconds to read the state after, or None for the current state.

Returns:
    An ``OutputFrames`` with one ``OutputFrame`` per selection, in order.

Raises:
    StatusError: If a RenderVar is repeated, or as the other form.

Example:

.. code-block:: python

    force, cloud = read_output_frames(
        context,
        [
            OutputSelection("/Render/Imu/SpecificForce"),
            OutputSelection("/Render/Lidar/PointCloud", ["Coordinates", "Counts"]),
        ],
    ).frames
    if force.valid and cloud.valid:
        print(force.end_time, force.field().numpy(), cloud.field("Counts").numpy())
)doc");
}
