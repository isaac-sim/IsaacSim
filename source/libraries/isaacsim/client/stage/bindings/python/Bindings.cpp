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

#include "isaacsim/client/stage/Stage.hpp"

#include <isaacsim/common/interfaces/IContext.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>

#include <memory>

namespace nb = nanobind;
using namespace isaacsim::client::stage;

NB_MODULE(_bindings, m)
{
    m.doc() = "Scene-level operations on the stage behind a simulation data context.";
    // Register the context base type and the StatusError translator.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.common.exceptions");

    // Stage.hpp
    nb::class_<Stage>(m, "Stage", R"doc(Provide scene-level operations on the stage behind a simulation data context.

The view shares the context and does not create or open a stage: create the stage through the context implementation
first. ``close_stage`` closes the context's stage. Prim edits require a context that implements IPrim, and stage
metadata, references, and saving require a context that implements IStage; other contexts raise ``StatusError`` with
code ``NOT_SUPPORTED``.

Args:
    context: Simulation context.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>>(), nb::arg("context"))
        .def("get_context", &Stage::getContext, R"doc(Get the retained simulation data context.

Returns:
    The context passed to the constructor.
)doc")
        .def("save_stage", &Stage::saveStage, nb::arg("usd_path"), R"doc(Save the stage to a USD file.

Args:
    usd_path: Destination URI.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED) or the save fails, for example for a closed
        stage (PRECONDITION_FAILED) or an invalid destination (INVALID_ARGUMENT).
)doc")
        .def("export_stage_to_string", &Stage::exportStageToString, R"doc(Serialize the stage to a USDA string.

Returns:
    The USDA text of the stage.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED) or the export fails.
)doc")
        .def("close_stage", &Stage::closeStage, nb::call_guard<nb::gil_scoped_release>(),
             R"doc(Close the stage of the context and release its resources.

Unsaved changes are discarded. The context can create a stage again. Releases the GIL, as closing waits for the
context's operations in progress, which may need it, for example for a notice listener.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED) or the stage is not created
        (PRECONDITION_FAILED).
)doc")
        .def("add_reference", &Stage::addReference, nb::arg("usd_path"), nb::arg("path"), nb::kw_only(),
             nb::arg("type_name") = "Xform", nb::arg("variants") = nb::none(),
             R"doc(Add a USD reference to a file at a prim path.

Args:
    usd_path: URI of the USD file to reference.
    path: Stage path of the prim that holds the reference.
    type_name: USD type name to assign to the reference prim.
    variants: Variant set names mapped to the variant selections to set on the prim after the reference is added,
        or ``None`` to set no variant selection.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED), if ``variants`` is given and the context
        does not implement IPrim (NOT_SUPPORTED), or if adding the reference or setting a variant selection
        fails. A failure while setting variants leaves the reference added.
)doc")
        .def("define_prim", &Stage::definePrim, nb::arg("path"), nb::arg("type_name") = "Xform",
             R"doc(Define a prim on the stage.

Defining an existing prim with the same type has no effect.

Args:
    path: Absolute stage path of the prim to define.
    type_name: USD schema type name of the prim.

Raises:
    StatusError: If the context does not implement IPrim (NOT_SUPPORTED) or the prim cannot be defined, for example
        for an invalid path (INVALID_ARGUMENT) or an existing prim of another type (ALREADY_EXISTS).
)doc")
        .def("move_prim", &Stage::movePrim, nb::arg("path"), nb::arg("destination_path"),
             R"doc(Move a prim and its descendants to another stage path.

Args:
    path: Current absolute path of the prim to move.
    destination_path: Absolute destination path, which must not exist and whose parent must exist.

Raises:
    StatusError: If the context does not implement IPrim (NOT_SUPPORTED) or the prim cannot be moved, for example
        for a missing prim (NOT_FOUND) or an existing destination (ALREADY_EXISTS).
)doc")
        .def("remove_prim", &Stage::removePrim, nb::arg("path"), R"doc(Remove a prim and all of its descendants.

Args:
    path: Absolute stage path of the prim to remove.

Raises:
    StatusError: If the context does not implement IPrim (NOT_SUPPORTED) or the prim cannot be removed, for example
        for a missing prim (NOT_FOUND).
)doc")
        .def("get_up_axis", &Stage::getUpAxis, R"doc(Get the stage up-axis token.

Returns:
    The up-axis token, for example ``"Y"`` or ``"Z"``.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED), the value cannot be read, or the context
        reports a value that is not a string (INVALID_ARGUMENT).
)doc")
        .def("set_up_axis", &Stage::setUpAxis, nb::arg("up_axis"), R"doc(Set the stage up-axis token.

Simulation stages are Z-up, so the USD contexts of ``isaacsim.context`` accept only ``"Z"``.

Args:
    up_axis: Up-axis token, ``"Z"`` for a simulation stage.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED) or the value cannot be written, for
        example for an axis that the context refuses, such as ``"Y"`` on a USD context (INVALID_ARGUMENT).
)doc")
        .def("get_units", &Stage::getUnits, R"doc(Get the stage unit scales.

Returns:
    Tuple of (meters per unit, kilograms per unit).

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED), a value cannot be read, or the context
        reports a value that is not a number (INVALID_ARGUMENT).
)doc")
        .def("set_units", &Stage::setUnits, nb::kw_only(), nb::arg("meters_per_unit") = nb::none(),
             nb::arg("kilograms_per_unit") = nb::none(), R"doc(Set one or both stage unit scales.

Simulation stages are in meters and kilograms, so the USD contexts of ``isaacsim.context`` accept only 1, within
1e-6.

Args:
    meters_per_unit: Meters per scene length unit, or ``None`` to keep the current value.
    kilograms_per_unit: Kilograms per scene mass unit, or ``None`` to keep the current value.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED) or a value cannot be written, for example
        a value other than 1 on a USD context (INVALID_ARGUMENT). When the second write fails, the first value stays
        written.
)doc")
        .def("get_time_code", &Stage::getTimeCode, R"doc(Get the stage time-code metadata.

Returns:
    Tuple of (start time code, end time code, time codes per second).

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED), a value cannot be read, or the context
        reports a value that is not a number (INVALID_ARGUMENT).
)doc")
        .def("set_time_code", &Stage::setTimeCode, nb::kw_only(), nb::arg("start_time_code") = nb::none(),
             nb::arg("end_time_code") = nb::none(), nb::arg("time_codes_per_second") = nb::none(),
             R"doc(Set any provided stage time-code values.

Args:
    start_time_code: Start time code, or ``None`` to keep the current value.
    end_time_code: End time code, or ``None`` to keep the current value.
    time_codes_per_second: Time codes per second, or ``None`` to keep the current value.

Raises:
    StatusError: If the context does not implement IStage (NOT_SUPPORTED) or a value cannot be written. Values
        written before a failed write stay written.
)doc")
        .def("generate_string_representation", &Stage::generateStringRepresentation, nb::kw_only(),
             nb::arg("mode") = "tree", R"doc(Generate a text representation of the stage hierarchy.

Each prim is listed with its type name, in stage traversal order.

Args:
    mode: ``"tree"`` for an indented tree of prim names under the pseudo-root, or ``"list"`` for one full prim path
        per line.

Returns:
    The text representation of the stage hierarchy.

Raises:
    ValueError: If ``mode`` is not ``"tree"`` or ``"list"``.
    StatusError: If the prims cannot be read.
)doc")
        .def(
            "__str__", [](const Stage& self) { return self.generateStringRepresentation("tree"); },
            "Return a tree representation of the stage hierarchy.");
}
