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

#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/interfaces/nanobind/InterfaceBindings.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <isaacsim/context/usd/Backend.hpp>
#include <isaacsim/context/usd/UsdContext.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/string_view.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>

namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;
namespace usd = isaacsim::context::usd;

using isaacsim::common::interfaces::bindings::checked;

namespace
{

namespace array = isaacsim::common::array;

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "USD stage behind the common simulation stage interface.";
    // isaacsim.common.exceptions registers the translator that raises StatusError in Python.
    nb::module_::import_("isaacsim.common.exceptions");
    // isaacsim.common.interfaces registers the IContext base class.
    nb::module_::import_("isaacsim.common.interfaces");

    nb::enum_<usd::Backend>(module, "Backend", "USD runtime that stores the stage content.")
        .value("OPENUSD", usd::Backend::eOpenUsd, "OpenUSD stage, through isaacsim.usd.openusd.")
        .value("OVSTAGE", usd::Backend::eOvStage, "OVStage instance, through isaacsim.usd.ovstage.");

    auto contextClass =
        nb::class_<usd::UsdContext, interfaces::IContext>(module, "UsdContext",
                                                          R"doc(USD stage behind the common simulation stage interface.

The object owns one stage of its backend, created by ``create()`` or ``create_from_string()``, or uses a stage given
to ``attach()``. ``close()`` or releasing the object closes an owned stage; after ``close()``, a stage can be created
or attached again. Operations raise ``StatusError``; its ``code`` classifies the failure. Operations the backend does
not provide, and reads or writes at an explicit time, raise ``NOT_SUPPORTED``.

Prim selections accept one path string, a list of path strings, which may repeat, or a ``Query`` with predicates.
``write()`` accepts only path strings, or a ``Query`` that is exactly a path list, such as ``Query("/a")`` or
``Query().in_("usd-path", [...])``, and raises NOT_SUPPORTED for other queries. Unsupported or negated predicates raise
NOT_SUPPORTED, and malformed queries, such as an invalid path in a predicate, raise INVALID_ARGUMENT (see ``read()`` for
malformed paths in a path list). Batched edits keep the path order and are not atomic: a failure does not undo edits
already applied to earlier paths.

The class implements ``IData``, ``IPrim`` and ``IStage``. Behavior of this class:

- ``close()`` only detaches a stage given to ``attach()``, and leaves it open.
- ``create_from_string()`` does not support ``asset_base_uri`` (NOT_SUPPORTED).
- ``save()`` without a path raises NOT_SUPPORTED unless the stage was created from a file.
- OVStage does not save or export stages, move prims, or get or set stage parameters (NOT_SUPPORTED).
- On OVStage, ``create()`` from a source, ``create_from_string()`` and ``attach()`` raise INVALID_ARGUMENT, and log
  an error, for a stage outside the :ref:`simulation stage convention <isaacsim-libraries-conventions-stages>`.
  ``create()`` without a source authors the convention on either backend.
- The ``"stage"`` parameter provider has the parameters ``"meters-per-unit"``, ``"kilograms-per-unit"``,
  ``"up-axis"``, ``"start-time-code"``, ``"end-time-code"`` and ``"time-codes-per-second"``. ``"up-axis"``,
  ``"meters-per-unit"`` and ``"kilograms-per-unit"`` accept only the convention's values (INVALID_ARGUMENT otherwise).
  Numeric parameters accept integers or floats, are stored in single precision and read back as floats.
- OVStage does not author references or resolve API hierarchy predicates (NOT_SUPPORTED). It checks literal API
  identifiers without registry validation. ``is_a()`` and typed hierarchy predicates use populated ancestry,
  with a built-in type table when ancestry metadata is absent.

Example:

.. code-block:: python

    >>> from isaacsim.context.usd import Backend, make_usd_context
    >>>
    >>> usd_context = make_usd_context(Backend.OPENUSD)
    >>> usd_context.create()
    >>> usd_context.define_prim("/World", "Xform")
    >>> usd_context.read("/", "usd-children")
    [['/World']]
    >>> usd_context.close()
)doc")
            .def_prop_ro("backend", &usd::UsdContext::getBackend, "USD runtime that stores the stage content.")
            .def_prop_ro("stage_id", &usd::UsdContext::getStageId,
                         R"doc(Backend stage identifier, or -1 before creation.

Use it for direct calls into the backend. This object keeps ownership: do not close the stage through the backend.)doc")
            .def_prop_ro(
                "stage_pointer",
                [](const usd::UsdContext& self) { return reinterpret_cast<std::uintptr_t>(self.getStagePointer()); },
                R"doc(Address of the backend's native stage object, or 0 before creation or after ``close()``.

It addresses a UsdStage for the OpenUSD backend and an ovstage instance for the OVStage backend, for native
integrations such as renderers. For a stage this object created, it stays valid until ``close()`` or until this
object is released. For an attached stage, it stays valid while the stage's owner keeps it open.)doc")
            .def(
                "attach", [](usd::UsdContext& self, int64_t stageId) { checked(self.attach(stageId)); },
                nb::arg("stage_id"),
                R"doc(Use an existing backend stage instead of creating one, without taking ownership.

The stage stays open when this object is released or ``close()`` is called; its owner must keep it open while this
object is used. It fails while a stage is created or attached; after ``close()``, a stage can be attached again.

Args:
    stage_id: Identifier of an open stage of this object's backend, such as an OpenUSD stage-cache identifier.

Raises:
    StatusError: If the stage was already created or attached (PRECONDITION_FAILED), no open stage has the
        identifier (NOT_FOUND), or, on OVStage, the stage is not Z-up with ``metersPerUnit = 1`` and
        ``kilogramsPerUnit = 1`` (INVALID_ARGUMENT).

Example:

.. code-block:: python

    >>> from isaacsim.context.usd import make_usd_context
    >>>
    >>> owner = make_usd_context()
    >>> owner.create()
    >>> attached = make_usd_context()
    >>> attached.attach(owner.stage_id)
    >>> attached.stage_id == owner.stage_id
    True
)doc")
            .def(
                "read",
                [](const usd::UsdContext& self, const interfaces::Query& paths, std::string_view attribute,
                   std::optional<interfaces::Timestamp> time)
                { return interfaces::bindings::valuesToPython(checked(self.read(paths, attribute, time))); },
                nb::arg("paths"), nb::arg("attribute"), nb::arg("time") = nb::none(),
                R"doc(Read the values of one attribute, one per path.

On OVStage, a read that selects prims storing the attribute together with prims that show an unauthored schema fallback
of another type can return the fallback's bytes read as the stored type, or read that prim as if it had no value. Read
such prims separately.

Args:
    paths: Prims to read: a path string, a list of path strings or a ``Query``.
    attribute: Attribute name.
    time: Simulation time in integer nanoseconds. Only None is supported.

Returns:
    The values in path order, as a ``warp.array`` whose first dimension indexes the prims for numeric attributes, a
    list of strings for string attributes, a list of string lists for string-array attributes, or, on the OVStage
    backend, a tuple of ``warp.array`` for multi-array attributes. An empty selection returns an empty list.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED), a prim or the attribute value does not exist
        (INVALID_ARGUMENT, with ``absent`` in ``details``), a query is malformed (INVALID_ARGUMENT), or a time is
        given or a predicate is unsupported or negated (NOT_SUPPORTED). A malformed path string raises
        INVALID_ARGUMENT on OpenUSD and NOT_FOUND on OVStage.

Example:

.. code-block:: python

    >>> context.define_prim("/World", "Xform")
    >>> context.read(["/World"], "usd-prim-type")
    ['Xform']
)doc")
            .def(
                "write",
                [](usd::UsdContext& self, interfaces::Query paths, std::string_view attribute, nb::handle values,
                   std::optional<interfaces::Timestamp> time)
                {
                    auto converted = interfaces::bindings::valuesFromPython(values);
                    // A write during a run waits for the run's publication, which may need the GIL.
                    std::optional<interfaces::Result<void>> result;
                    {
                        nb::gil_scoped_release release;
                        result.emplace(self.write(paths, attribute, std::move(converted), time));
                    }
                    checked(std::move(*result));
                },
                nb::arg("paths"), nb::arg("attribute"), nb::arg("values"), nb::arg("time") = nb::none(),
                R"doc(Write the values of one attribute, one per path.

The OVStage backend stores numeric values as given, without converting them to the attribute type: pass arrays
whose dtype and shape match the attribute. While a simulation runs over an OVStage stage, the write is input to its
run: it becomes readable after the run's next step, numeric values must hold one row per path, and the generated
``xform:`` attributes, which author transform operations, cannot be written (NOT_SUPPORTED); write ``omni:xform``
instead.

A write edits the stage; a running physics engine may not take it. Use a ``LocalContext`` for live physics commands.

Args:
    paths: Prims to write: a path string, a list of path strings or a path-list ``Query``, each path at most once.
    attribute: Attribute name.
    values: Values in path order: an array-like (``warp.array``, NumPy array or list of numbers) whose first
        dimension indexes the prims for numeric attributes; a string or list of strings for string attributes; a
        list of string lists for string-array attributes; or, on the OVStage backend only, a tuple of arrays for
        multi-array attributes. A Python or NumPy scalar for a non-array numeric attribute, a single string, or a
        one-element string list is written to every path.
    time: Simulation time in integer nanoseconds. Only None is supported.

Raises:
    StatusError: If the stage was not created (PRECONDITION_FAILED), the value count does not match the paths, a
        path string is malformed, a value has the wrong type or an unsupported input kind is supplied,
        or on OVStage lists of string lists (string-array values) target an undeclared attribute, which must be declared
        as ``token[]`` or ``asset[]`` (INVALID_ARGUMENT), a prim is written twice (WRITE_CONFLICT), the attribute does
        not exist (NOT_FOUND; on OVStage, string and multi-array values, and any values during a run, create it
        instead), a prim does not exist, a time is given, ``paths`` is a ``Query`` other than a path list, or
        multi-array values are written on the OpenUSD backend (NOT_SUPPORTED), or the backend fails to store a value
        (INTERNAL_ERROR).

Example:

.. code-block:: python

    >>> paths = ["/World/A", "/World/B"]
    >>> context.define_prim(paths, "Xform")
    >>> context.create_prim_attribute(paths, "label", "string")
    >>> context.write(paths, "label", "shared")
    >>> context.read(paths, "label")
    ['shared', 'shared']
)doc");
    interfaces::bindings::bindDataOperations(contextClass, { "read", "write" });
    interfaces::bindings::bindPrimOperations(contextClass);
    interfaces::bindings::bindStageOperations(contextClass);

    module.def("make_usd_context", &usd::makeUsdContext, nb::arg("backend") = usd::Backend::eOpenUsd,
               R"doc(Construct an uncreated USD simulation stage.

Args:
    backend: USD runtime that stores the stage content.

Returns:
    The stage; call ``create()`` or ``create_from_string()`` once before accessing content.

Example:

.. code-block:: python

    >>> from isaacsim.context.usd import Backend, make_usd_context
    >>>
    >>> context = make_usd_context(Backend.OVSTAGE)
    >>> context.stage_id
    -1
)doc");
}
