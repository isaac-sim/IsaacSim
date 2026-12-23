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

#include "BindingsPhysics.hpp"
#include "RegistrationNanobindHelpers.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/array/nanobind/DeviceCaster.hpp>
#include <isaacsim/common/array/nanobind/DtypeCaster.hpp>
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/Metadata.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/TensorTypes.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
using namespace isaacsim::physics::manager;
using namespace isaacsim::physics::registration;

namespace
{
// Wrap a Python callable as a C++ implementation callback. The Array type caster moves each argument
// across the boundary as a warp.array (zero-copy, sharing the same memory) and converts the Python result
// back the same way, so these wrappers only marshal presence and arity. The converted argument arrays own
// the Python objects they alias, which is what keeps a result that aliases one of them from dangling.
// Entity views may copy or destroy these callbacks on threads without the GIL, so each wrapper shares one
// GilSafeCallable holder rather than capturing the raw nb::callable.
using isaacsim::physics::registration::details::GilSafeCallable;

GetImplementationFunction wrapPythonGetCallback(nb::callable callback)
{
    return [callback = std::make_shared<GilSafeCallable>(std::move(callback))](
               const std::optional<array::Array>& indices, const std::optional<array::Array>& output) -> array::Array
    {
        nb::gil_scoped_acquire globalInterpreterLockGuard;
        nb::object result = callback->function(nb::cast(indices), nb::cast(output));
        if (result.is_none())
        {
            throw std::runtime_error("get implementation returned None; a read must produce an array");
        }
        return nb::cast<array::Array>(result);
    };
}

SetImplementationFunction wrapPythonSetCallback(nb::callable callback)
{
    return [callback = std::make_shared<GilSafeCallable>(std::move(callback))](
               const array::Array& data, const std::optional<array::Array>& indices)
    {
        nb::gil_scoped_acquire globalInterpreterLockGuard;
        callback->function(nb::cast(data), nb::cast(indices));
    };
}

GetMultiImplementationFunction wrapPythonMultiGetCallback(nb::callable callback)
{
    return [callback = std::make_shared<GilSafeCallable>(std::move(callback))](
               const std::optional<array::Array>& indices,
               const std::optional<std::vector<array::Array>>& output) -> std::vector<array::Array>
    {
        nb::gil_scoped_acquire globalInterpreterLockGuard;
        nb::object result = callback->function(nb::cast(indices), nb::cast(output));
        return nb::cast<std::vector<array::Array>>(result);
    };
}

SetMultiImplementationFunction wrapPythonMultiSetCallback(nb::callable callback)
{
    return [callback = std::make_shared<GilSafeCallable>(std::move(callback))](
               const std::vector<array::Array>& data, const std::optional<array::Array>& indices)
    {
        nb::gil_scoped_acquire globalInterpreterLockGuard;
        callback->function(nb::cast(data), nb::cast(indices));
    };
}

// Reject a non-int32 INTEGER `indices` array at the raw EntityView boundary, mirroring the Python
// `_require_int32_indices` guard so the whole API rejects int64 identically -- a raw `EntityView` bypasses
// the Python dispatch wrapper, so without this an int64 index would be misread as int32. A float dtype
// passes (the SDF view rides its float32 query points through the indices slot); int32, bool, and an
// omitted index pass through to the implementation. Uses std::invalid_argument, which nanobind maps to a
// Python ValueError.
void validateInt32IndexDataType(const std::optional<array::Array>& indices, const char* operation)
{
    if (!indices.has_value() || indices->dtype().isFloating() || indices->dtype() == array::Dtype::Bool())
    {
        return;
    }
    if (indices->dtype() != array::Dtype::Int32())
    {
        throw std::invalid_argument(std::string(operation) + ": indices must be int32 (the manager's convention)");
    }
}
} // namespace

void isaacsim::physics::manager::details::bindTensorViews(nb::module_& module)
{
    nb::class_<EntityView, IEntityView>(module, "EntityView", nb::dynamic_attr(),
                                        "Expose tensor operations for a resolved collection of physics entities.")
        .def(nb::init<>(), "Create an empty entity view.")
        .def(nb::init<std::vector<std::string>>(), nb::arg("paths"), "Create an entity view from prim path patterns.")
        .def(nb::init<std::vector<std::string>, std::vector<std::string>>(), nb::arg("paths"), nb::kw_only(),
             nb::arg("resolved_prim_paths"),
             R"doc(Create an entity view whose engine already resolved its prim paths.

Engines implemented in Python use this to report which USD prim each tensor row belongs to.

Args:
    paths: Prim-path patterns used to create the view.
    resolved_prim_paths: USD prim path of each entity, in tensor row order.)doc")
        .def_prop_ro("paths", &EntityView::getPrimPathPatterns, "Patterns used to create the view.")
        .def_prop_ro("resolved_prim_paths", &EntityView::getResolvedPrimPaths, "USD prim paths resolved by the engine.")
        .def_prop_ro("usd_stage_id", &EntityView::getUsdStageId, "Identifier of the view's USD stage.")
        .def_prop_rw("count", &EntityView::getEntityCount, &EntityView::setEntityCount, "Number of entities in the view.")
        .def_prop_rw("device", &EntityView::getDevice, &EntityView::setDevice,
                     "Device holding this view's tensors, as a device string such as ``cpu`` or ``cuda:0``.")
        .def(
            "_register_implementation",
            [](EntityView& self, const std::string& operationName, ImplementationKind kind, nb::callable callback,
               TensorSpecification specification)
            {
                // Forward to whichever overload of registerImplementation matches. The
                // single-tensor variants are the common case; multi-tensor
                // variants are exposed via separate methods below.
                if (kind == ImplementationKind::eGet)
                {
                    return self.registerImplementation(
                        operationName, wrapPythonGetCallback(std::move(callback)), std::move(specification));
                }
                return self.registerImplementation(
                    operationName, wrapPythonSetCallback(std::move(callback)), std::move(specification));
            },
            nb::arg("impl"), nb::arg("kind"), nb::arg("fn"), nb::arg("spec") = TensorSpecification{},
            "Register a single-buffer tensor operation.")
        .def(
            "_register_multi_implementation",
            [](EntityView& self, const std::string& operationName, ImplementationKind kind, nb::callable callback,
               TensorSpecification specification)
            {
                if (kind == ImplementationKind::eGet)
                {
                    return self.registerImplementation(
                        operationName, wrapPythonMultiGetCallback(std::move(callback)), std::move(specification));
                }
                return self.registerImplementation(
                    operationName, wrapPythonMultiSetCallback(std::move(callback)), std::move(specification));
            },
            nb::arg("impl"), nb::arg("kind"), nb::arg("fn"), nb::arg("spec") = TensorSpecification{},
            "Register a multi-buffer tensor operation.")
        .def(
            "_register_metadata",
            [](EntityView& self, const std::string& operationName, nb::callable callback)
            {
                return self.registerMetadata(
                    operationName,
                    [callback = std::make_shared<GilSafeCallable>(std::move(callback))]() -> Metadata
                    {
                        nb::gil_scoped_acquire globalInterpreterLockGuard;
                        nb::object metadataObject = callback->function();
                        if (metadataObject.is_none())
                        {
                            return Metadata{};
                        }
                        try
                        {
                            return Metadata{ nb::cast<bool>(metadataObject) };
                        }
                        catch (const nb::cast_error&)
                        {
                        }
                        try
                        {
                            return Metadata{ nb::cast<int64_t>(metadataObject) };
                        }
                        catch (const nb::cast_error&)
                        {
                        }
                        try
                        {
                            return Metadata{ nb::cast<double>(metadataObject) };
                        }
                        catch (const nb::cast_error&)
                        {
                        }
                        try
                        {
                            return Metadata{ nb::cast<std::string>(metadataObject) };
                        }
                        catch (const nb::cast_error&)
                        {
                        }
                        try
                        {
                            return Metadata{ nb::cast<std::vector<std::string>>(metadataObject) };
                        }
                        catch (const nb::cast_error&)
                        {
                        }
                        try
                        {
                            return Metadata{ nb::cast<std::vector<int64_t>>(metadataObject) };
                        }
                        catch (const nb::cast_error&)
                        {
                        }
                        return Metadata{};
                    });
            },
            nb::arg("impl"), nb::arg("fn"), "Register a metadata provider.")
        .def("list_implementations", &EntityView::listImplementations, nb::arg("kind"),
             R"doc(Return the registered operation names for an operation kind.

Args:
    kind: Read or write operation kind.

Returns:
    Names of the registered single-buffer and multi-buffer operations, in no particular order. Operations that
    report that they are not supported are included.)doc")
        .def("list_metadata", &EntityView::listMetadata,
             R"doc(Return the registered metadata-provider names.

Returns:
    Names of the registered metadata providers, in no particular order.)doc")
        .def("has_implementation", &EntityView::hasImplementation, nb::arg("impl"), nb::arg("kind"),
             R"doc(Return whether a supported operation is registered.

Args:
    impl: Operation name.
    kind: Read or write operation kind.

Returns:
    True if the operation is registered and reports that it is supported; otherwise False.)doc")
        .def("get_implementation_specification", &EntityView::getImplementationSpecification, nb::arg("impl"),
             nb::arg("kind"),
             R"doc(Return the tensor specification of an operation.

For a multi-buffer operation, this is the aggregate specification.

Args:
    impl: Operation name.
    kind: Read or write operation kind.

Returns:
    The operation's tensor specification.

Raises:
    IndexError: If no operation of ``kind`` is registered under ``impl``.)doc")
        .def("get_multi_implementation_specifications", &EntityView::getMultiImplementationSpecifications,
             nb::arg("impl"), nb::arg("kind"),
             R"doc(Return the per-output tensor specifications of a multi-buffer read operation.

Args:
    impl: Operation name.
    kind: Operation kind; only the read kind can match.

Returns:
    One specification per output, or an empty list if the operation was registered with one aggregate
    specification, is not a multi-buffer read, or is not registered.)doc")
        .def("get_metadata", &EntityView::getMetadata, nb::arg("impl"),
             R"doc(Return the metadata supplied by a registered provider.

Exceptions raised by the provider propagate.

Args:
    impl: Metadata-provider name.

Returns:
    The provider's metadata, or None if no provider is registered.)doc")
        .def(
            "get_data",
            [](EntityView& self, const std::string& operationName, const std::optional<array::Array>& indices,
               const std::optional<array::Array>& output) -> array::Array
            {
                validateInt32IndexDataType(indices, "get_data");
                return self.getData(operationName, indices, output);
            },
            nb::arg("impl"), nb::arg("indices") = nb::none(), nb::arg("out") = nb::none(),
            R"doc(Read a tensor operation, optionally for selected entity indices.

Exceptions raised by the registered implementation propagate.

Args:
    impl: Operation name.
    indices: Selector array, normally int32 entity indices, or None for all entities.
    out: Buffer to read into, or None to let the implementation allocate one.

Returns:
    The array the implementation returns.

Raises:
    IndexError: If ``impl`` is not registered as a single-buffer read operation.
    RuntimeError: If ``impl`` is registered but reports that it is not supported.
    ValueError: If ``indices`` is an integer array that is not int32, or ``indices`` is given and ``impl`` does not
        support indexed reads.)doc")
        .def(
            "set_data",
            [](EntityView& self, const std::string& operationName, const array::Array& data,
               const std::optional<array::Array>& indices)
            {
                validateInt32IndexDataType(indices, "set_data");
                self.setData(operationName, data, indices);
            },
            nb::arg("impl"), nb::arg("data"), nb::arg("indices") = nb::none(),
            R"doc(Write a tensor operation, optionally for selected entity indices.

Exceptions raised by the registered implementation propagate.

Args:
    impl: Operation name.
    data: Values to write.
    indices: Selector array, normally int32 entity indices, or None for all entities.

Raises:
    IndexError: If ``impl`` is not registered as a single-buffer write operation.
    RuntimeError: If ``impl`` is registered but reports that it is not supported.
    ValueError: If ``indices`` is an integer array that is not int32, or ``indices`` is given and ``impl`` does not
        support indexed writes.)doc")
        .def(
            "get_data_multi",
            [](EntityView& self, const std::string& operationName, const std::optional<array::Array>& indices,
               const std::optional<std::vector<array::Array>>& output) -> std::vector<array::Array>
            {
                validateInt32IndexDataType(indices, "get_data_multi");
                return self.getDataMulti(operationName, indices, output);
            },
            nb::arg("impl"), nb::arg("indices") = nb::none(), nb::arg("out") = nb::none(),
            R"doc(Read a multi-buffer tensor operation, optionally for selected entity indices.

Exceptions raised by the registered implementation propagate.

Args:
    impl: Operation name.
    indices: Selector array, normally int32 entity indices, or None for all entities.
    out: Buffers to read into, one per output, or None to let the implementation allocate them.

Returns:
    The arrays the implementation returns, one per output.

Raises:
    IndexError: If ``impl`` is not registered as a multi-buffer read operation.
    RuntimeError: If ``impl`` is registered but reports that it is not supported.
    ValueError: If ``indices`` is an integer array that is not int32, or ``indices`` is given and ``impl`` does not
        support indexed reads.)doc")
        .def(
            "set_data_multi",
            [](EntityView& self, const std::string& operationName, const std::vector<array::Array>& data,
               const std::optional<array::Array>& indices)
            {
                validateInt32IndexDataType(indices, "set_data_multi");
                self.setDataMulti(operationName, data, indices);
            },
            nb::arg("impl"), nb::arg("data"), nb::arg("indices") = nb::none(),
            R"doc(Write a multi-buffer tensor operation, optionally for selected entity indices.

Exceptions raised by the registered implementation propagate.

Args:
    impl: Operation name.
    data: Values to write, one array per buffer.
    indices: Selector array, normally int32 entity indices, or None for all entities.

Raises:
    IndexError: If ``impl`` is not registered as a multi-buffer write operation.
    RuntimeError: If ``impl`` is registered but reports that it is not supported.
    ValueError: If ``indices`` is an integer array that is not int32, or ``indices`` is given and ``impl`` does not
        support indexed writes.)doc");
}
