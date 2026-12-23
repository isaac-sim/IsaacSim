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

#include "isaacsim/common/exceptions/Exceptions.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <exception>
#include <optional>
#include <string>
#include <vector>

namespace nb = nanobind;
using namespace isaacsim::common::exceptions;
namespace interfaces = isaacsim::common::interfaces;

namespace
{

/**
 * @brief Register a translator that raises a Python exception instance carrying the C++ exception's fields as
 * attributes.
 * @tparam ExceptionType The C++ exception type to translate.
 * @tparam AttributeSetter A type exposing `static void apply(nb::object&, const ExceptionType&)`, copying
 * @p ExceptionType's fields onto the Python instance.
 * @param[in] pythonExceptionType The Python exception type previously created with nb::exception.
 */
template <typename ExceptionType, typename AttributeSetter>
void registerAttributeCarryingTranslator(nb::exception<ExceptionType>& pythonExceptionType)
{
    nb::register_exception_translator(
        [](const std::exception_ptr& originalException, void* payload)
        {
            try
            {
                std::rethrow_exception(originalException);
            }
            catch (const ExceptionType& error)
            {
                PyObject* exceptionType = static_cast<PyObject*>(payload);
                nb::object instance = nb::borrow(exceptionType)(error.what());
                AttributeSetter::apply(instance, error);
                PyErr_SetObject(exceptionType, instance.ptr());
            }
        },
        pythonExceptionType.ptr());
}

struct PrimPathErrorAttributeSetter
{
    static void apply(nb::object& instance, const PrimPathError& error)
    {
        instance.attr("prim_path") = error.getPrimPath();
    }
};

struct PrimPathStringErrorAttributeSetter
{
    static void apply(nb::object& instance, const PrimPathStringError& error)
    {
        instance.attr("prim_path") = error.getPrimPath();
    }
};

struct AttributeNameErrorAttributeSetter
{
    static void apply(nb::object& instance, const AttributeNameError& error)
    {
        instance.attr("attribute_name") = error.getAttributeName();
        instance.attr("valid_attribute_names") = error.getValidAttributeNames();
    }
};

struct ValueTypeErrorAttributeSetter
{
    static void apply(nb::object& instance, const ValueTypeError& error)
    {
        instance.attr("attribute_name") = error.getAttributeName();
        instance.attr("expected_type") = error.getExpectedType();
        instance.attr("actual_type") = error.getActualType();
    }
};

/**
 * @brief Python StatusError class registered by the package, which defines it in Python so that
 * Python code can raise it with a code and details. Retained for the interpreter lifetime.
 */
nb::handle g_statusErrorType;

/**
 * @brief Register the translator that raises a failed status as the registered Python StatusError.
 * @param[in] isaacSimException The Python IsaacSimException type, raised if no class is registered.
 */
void registerStatusErrorTranslator(nb::exception<IsaacSimException>& isaacSimException)
{
    nb::register_exception_translator(
        [](const std::exception_ptr& originalException, void* payload)
        {
            try
            {
                std::rethrow_exception(originalException);
            }
            catch (const interfaces::StatusError& error)
            {
                PyObject* fallbackType = static_cast<PyObject*>(payload);
                if (!g_statusErrorType)
                {
                    PyErr_SetString(fallbackType, error.what());
                    return;
                }
                try
                {
                    const interfaces::Status& failure = error.getStatus();
                    nb::object instance =
                        g_statusErrorType(failure.message, nb::cast(failure.code), nb::cast(failure.details));
                    PyErr_SetObject(g_statusErrorType.ptr(), instance.ptr());
                }
                catch (const std::exception&)
                {
                    // Details or codes that cannot be converted still raise with the message.
                    PyErr_Clear();
                    PyErr_SetString(fallbackType, error.what());
                }
            }
        },
        isaacSimException.ptr());
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "Custom exceptions raised by Isaac Sim.";

    nb::enum_<interfaces::StatusCode>(module, "StatusCode", "Classification of an operation failure.")
        .value("INVALID_ARGUMENT", interfaces::StatusCode::eInvalidArgument,
               "An argument is malformed or outside its domain.")
        .value("NOT_FOUND", interfaces::StatusCode::eNotFound, "A referenced entity does not exist.")
        .value("ALREADY_EXISTS", interfaces::StatusCode::eAlreadyExists, "The entity to create already exists.")
        .value("WRITE_CONFLICT", interfaces::StatusCode::eWriteConflict, "A write collides with another write.")
        .value("OUT_OF_RANGE", interfaces::StatusCode::eOutOfRange, "A value lies outside the supported range.")
        .value("PRECONDITION_FAILED", interfaces::StatusCode::ePreconditionFailed,
               "The system is not in the state the operation requires.")
        .value("TIMEOUT", interfaces::StatusCode::eTimeout, "The operation did not complete in time.")
        .value("NOT_SUPPORTED", interfaces::StatusCode::eNotSupported,
               "The operation is not supported by this implementation.")
        .value("INTERNAL_ERROR", interfaces::StatusCode::eInternalError,
               "An unrecoverable implementation failure occurred.")
        .value("DATA_LOSS", interfaces::StatusCode::eDataLoss, "Data was lost or corrupted.")
        .value("CANCELLED", interfaces::StatusCode::eCancelled, "The caller cancelled the operation.")
        .value("UNAVAILABLE", interfaces::StatusCode::eUnavailable, "The service or endpoint is not available.")
        .value("RESOURCE_EXHAUSTED", interfaces::StatusCode::eResourceExhausted,
               "A bounded resource is full, or a request exceeds a size limit.")
        .value("AMBIGUOUS_WRITE", interfaces::StatusCode::eAmbiguousWrite,
               "The outcome of a write could not be determined.")
        .value("FENCED", interfaces::StatusCode::eFenced,
               "The endpoint stopped serving its participant after a failure it could not contain.")
        .value("STOPPED", interfaces::StatusCode::eStopped, "The run stopped normally.");

    // Common base class for every Isaac Sim exception.
    nb::exception<IsaacSimException> exception(module, "IsaacSimException");
    exception.attr("__doc__") = "Common base class for every Isaac Sim exception.";

    // Raised when a USD prim path refers to an invalid prim.
    nb::exception<PrimPathError> primPathError(module, "PrimPathError", exception);
    primPathError.attr("__doc__") = R"doc(Raised when a USD prim path refers to an invalid prim.

Attributes:
    prim_path: The offending prim path. Set when the exception is raised by native code.
)doc";
    registerAttributeCarryingTranslator<PrimPathError, PrimPathErrorAttributeSetter>(primPathError);

    // Raised when a string does not parse as a valid USD prim path.
    nb::exception<PrimPathStringError> primPathStringError(module, "PrimPathStringError", exception);
    primPathStringError.attr("__doc__") = R"doc(Raised when a string does not parse as a valid USD prim path.

Attributes:
    prim_path: The offending prim path string. Set when the exception is raised by native code.
)doc";
    registerAttributeCarryingTranslator<PrimPathStringError, PrimPathStringErrorAttributeSetter>(primPathStringError);

    // Raised when a caller references an attribute name that does not exist or is not accepted.
    nb::exception<AttributeNameError> attributeNameError(module, "AttributeNameError", exception);
    attributeNameError.attr("__doc__") =
        R"doc(Raised when a caller references an attribute name that does not exist or is not accepted.

Attributes:
    attribute_name: The offending attribute name. Set when the exception is raised by native code.
    valid_attribute_names: The accepted attribute names, or an empty list when they are not known. Set when the
        exception is raised by native code.
)doc";
    registerAttributeCarryingTranslator<AttributeNameError, AttributeNameErrorAttributeSetter>(attributeNameError);

    // Raised when a value's type does not match the type expected for an attribute.
    nb::exception<ValueTypeError> valueTypeError(module, "ValueTypeError", exception);
    valueTypeError.attr("__doc__") = R"doc(Raised when a value's type does not match the type expected for an attribute.

Attributes:
    attribute_name: The attribute the value was provided for. Set when the exception is raised by native code.
    expected_type: A human-readable description of the expected type. Set when the exception is raised by
        native code.
    actual_type: A human-readable description of the type that was provided. Set when the exception is raised
        by native code.
)doc";
    registerAttributeCarryingTranslator<ValueTypeError, ValueTypeErrorAttributeSetter>(valueTypeError);

    // Raised when an operation that reports failure through a status result fails at a throwing boundary.
    registerStatusErrorTranslator(exception);
    module.def(
        "_register_status_error", [](nb::handle statusErrorType) { g_statusErrorType = statusErrorType.inc_ref(); },
        nb::arg("status_error_type"), "Register the Python StatusError class raised for C++ StatusError.");

    // Test-only helpers used to trigger each C++ exception from Python.
    module.def("_raise_prim_path_error", [](const std::string& primPath) { throw PrimPathError(primPath); });
    module.def("_raise_prim_path_string_error",
               [](const std::string& primPathString) { throw PrimPathStringError(primPathString); });
    module.def(
        "_raise_attribute_name_error",
        [](const std::string& attributeName, const std::optional<std::vector<std::string>>& validAttributeNames)
        { throw AttributeNameError(attributeName, validAttributeNames); },
        nb::arg("attribute_name"), nb::arg("valid_attribute_names") = nb::none());
    module.def("_raise_value_type_error",
               [](const std::string& attributeName, const std::string& expectedType, const std::string& actualType)
               { throw ValueTypeError(attributeName, expectedType, actualType); });
    module.def(
        "_raise_status_error",
        [](const std::string& message, interfaces::StatusCode code, const interfaces::StatusDetails& details) {
            throw interfaces::StatusError(interfaces::Status{ code, message, details });
        },
        nb::arg("message"), nb::arg("code"), nb::arg("details") = interfaces::StatusDetails{});
}
