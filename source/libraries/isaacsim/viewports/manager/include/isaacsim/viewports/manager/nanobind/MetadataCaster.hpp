// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

/// @cond INTERNAL_BINDINGS
// Binding support shared by the isaacsim.viewports modules' Python bindings; not a supported API for other libraries.

#include <isaacsim/common/array/DLPack.hpp>
#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/string.h>

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace isaacsim
{
namespace viewports
{
namespace manager
{
namespace bindings
{
/** @brief Retain an optional Python adapter with GIL-safe destruction on native workers. */
inline std::shared_ptr<nanobind::object> retain(nanobind::handle value)
{
    return { new nanobind::object(nanobind::borrow(value)), [](nanobind::object* object)
             {
                 nanobind::gil_scoped_acquire guard;
                 delete object;
             } };
}
/** @brief Invoke Python under the GIL and translate exceptions before leaving the interpreter. */
template <typename Function>
auto invokePython(Function&& function) -> decltype(function())
{
    nanobind::gil_scoped_acquire guard;
    try
    {
        return function();
    }
    catch (nanobind::python_error& error)
    {
        throw std::runtime_error(error.what());
    }
}
/** @brief Return the Python type name of a value, for error messages. */
inline std::string typeName(nanobind::handle value)
{
    return nanobind::cast<std::string>(nanobind::type_name(value.type()));
}
/**
 * @brief Return an attribute of a Python object, or an invalid object when it has none.
 * @details Only AttributeError means absent. Any other exception, such as one raised by a property getter, propagates
 * as nanobind::python_error instead of being mistaken for a missing optional method.
 */
inline nanobind::object findAttribute(nanobind::handle object, const char* name)
{
    PyObject* value = PyObject_GetAttrString(object.ptr(), name);
    if (!value)
    {
        if (!PyErr_ExceptionMatches(PyExc_AttributeError))
        {
            throw nanobind::python_error();
        }
        PyErr_Clear();
        return {};
    }
    return nanobind::steal(value);
}
/**
 * @brief Whether a value is a number of the given numbers ABC ("Integral" or "Real"); a bool never is.
 * @details Python arguments of native calls follow one rule: a bool, numpy.bool_, str or other value of the wrong kind
 * raises TypeError, and a value outside the documented range, including one the native type cannot hold, raises
 * ValueError naming the value.
 */
inline bool isNumber(nanobind::handle value, const char* kind)
{
    return !PyBool_Check(value.ptr()) && nanobind::isinstance(value, nanobind::module_::import_("numbers").attr(kind));
}
/** @brief Return the ValueError for an argument outside its documented range, such as "[1, 8192]". */
inline nanobind::builtin_exception rangeError(const std::string& name, const std::string& range, nanobind::handle value)
{
    return nanobind::value_error(
        (name + " must be in " + range + ", got " + nanobind::cast<std::string>(nanobind::str(value))).c_str());
}
/**
 * @brief Read an integer argument in [low, high], such as an int or numpy.int64.
 * @tparam T Native integer type that holds every value in [low, high].
 * @param[in] value Python argument.
 * @param[in] name Argument name used in the error messages.
 * @param[in] low Smallest accepted value.
 * @param[in] high Largest accepted value.
 * @return The value as T.
 * @throws nanobind::type_error If the value is a bool or not an integer.
 * @throws nanobind::value_error If the value is outside [low, high].
 */
template <typename T>
T toInteger(nanobind::handle value, const std::string& name, int64_t low, int64_t high)
{
    if (!isNumber(value, "Integral"))
    {
        throw nanobind::type_error((name + " must be an integer, got " + typeName(value)).c_str());
    }
    const nanobind::object integer = nanobind::steal(PyNumber_Index(value.ptr()));
    if (!integer.is_valid())
    {
        throw nanobind::python_error();
    }
    int overflow = 0;
    const long long result = PyLong_AsLongLongAndOverflow(integer.ptr(), &overflow);
    if (result == -1 && PyErr_Occurred())
    {
        throw nanobind::python_error();
    }
    if (overflow != 0 || result < low || result > high)
    {
        throw rangeError(name, "[" + std::to_string(low) + ", " + std::to_string(high) + "]", integer);
    }
    return static_cast<T>(result);
}
/**
 * @brief Read a real argument, such as an int, float or numpy.float32.
 * @details An integer too large for a double becomes an infinity of its sign, so the caller's range check reports it.
 * @param[in] value Python argument.
 * @param[in] name Argument name used in the error message.
 * @param[in] expected Description of the accepted values used in the TypeError message.
 * @return The value as a double.
 * @throws nanobind::type_error If the value is a bool or not a real number.
 */
inline double toDouble(nanobind::handle value, const std::string& name, const std::string& expected = "a number")
{
    if (!isNumber(value, "Real"))
    {
        throw nanobind::type_error((name + " must be " + expected + ", got " + typeName(value)).c_str());
    }
    const double result = PyFloat_AsDouble(value.ptr());
    if (result == -1.0 && PyErr_Occurred())
    {
        if (!PyErr_ExceptionMatches(PyExc_OverflowError))
        {
            throw nanobind::python_error();
        }
        PyErr_Clear();
        const int negative = PyObject_RichCompareBool(value.ptr(), nanobind::int_(0).ptr(), Py_LT);
        if (negative < 0)
        {
            throw nanobind::python_error();
        }
        return negative ? -std::numeric_limits<double>::infinity() : std::numeric_limits<double>::infinity();
    }
    return result;
}
/** @brief Retain an immutable CPU or CUDA array, including read-only NumPy exports. */
inline common::array::Array readArray(nanobind::handle value)
{
    namespace nb = nanobind;
    namespace ca = common::array;
    auto array = nb::cast<nb::ndarray<nb::ro>>(value);
    const auto dtype = array.dtype();
    DLTensor tensor{};
    tensor.data = const_cast<void*>(array.data());
    tensor.device = { static_cast<DLDeviceType>(array.device_type()), array.device_id() };
    tensor.ndim = static_cast<int32_t>(array.ndim());
    tensor.dtype = { dtype.code, dtype.bits, dtype.lanes };
    tensor.shape = const_cast<int64_t*>(array.shape_ptr());
    tensor.strides = const_cast<int64_t*>(array.stride_ptr());
    const auto borrowed = ca::fromDLPackBorrowed(tensor);
    auto* retained = new nb::ndarray<nb::ro>(array);
    std::shared_ptr<std::byte[]> owner(static_cast<std::byte*>(tensor.data),
                                       [retained, source = retain(value)](std::byte*)
                                       {
                                           nb::gil_scoped_acquire guard;
                                           delete retained;
                                       });
    const auto pixels = ca::Array::fromBuffer(std::move(owner), borrowed.capacity(), borrowed.shape(), borrowed.dtype(),
                                              borrowed.device(), 0, borrowed.strides());
    auto managed = ca::toDLPackVersioned(pixels);
    managed->flags |= DLPACK_FLAG_BITMASK_READ_ONLY;
    return ca::fromDLPackVersioned(managed);
}
/** @brief Export a retained array without exposing writable producer storage. */
inline nanobind::object exportArray(const common::array::Array& array)
{
    namespace nb = nanobind;
    if (array.device() != common::array::Device::Cpu())
    {
        return nb::cast(array);
    }
    auto managed = [retained = array]
    {
        nb::gil_scoped_release guard;
        return common::array::toDLPackVersioned(retained);
    }();
    nb::capsule owner(managed,
                      [](void* pointer) noexcept
                      {
                          auto* tensor = static_cast<DLManagedTensorVersioned*>(pointer);
                          tensor->deleter(tensor);
                      });
    const auto& tensor = managed->dl_tensor;
    std::vector<size_t> shape(tensor.shape, tensor.shape + tensor.ndim);
    nb::dlpack::dtype dtype{ tensor.dtype.code, tensor.dtype.bits, tensor.dtype.lanes };
    nb::ndarray<nb::numpy> pixels(tensor.data, shape.size(), shape.data(), owner, tensor.strides, dtype);
    auto result = nb::cast(pixels);
    result.attr("setflags")(nb::arg("write") = false);
    return result;
}
/** @brief Copy JSON metadata at a language boundary; rejects nonfinite values. */
inline Metadata fromPython(nanobind::handle value)
{
    auto text = nanobind::module_::import_("json").attr("dumps")(value, nanobind::arg("allow_nan") = false);
    return Metadata::parse(nanobind::cast<std::string>(text));
}
/** @brief Materialize an independent Python metadata value. */
inline nanobind::object toPython(const Metadata& value)
{
    return nanobind::module_::import_("json").attr("loads")(value.dump());
}
}
}
}
}

namespace nanobind
{
namespace detail
{
/** @brief Binding-only JSON conversion; the native metadata contract has no Python dependency. */
template <>
struct type_caster<isaacsim::viewports::manager::Metadata>
{
    NB_TYPE_CASTER(isaacsim::viewports::manager::Metadata, const_name("typing.Any"))
    bool from_python(handle source, uint8_t, cleanup_list*) noexcept
    {
        try
        {
            value = isaacsim::viewports::manager::bindings::fromPython(source);
            return true;
        }
        catch (python_error& error)
        {
            error.restore();
            return false;
        }
        catch (const std::exception& error)
        {
            PyErr_SetString(PyExc_ValueError, error.what());
            return false;
        }
    }
    static handle from_cpp(const Value& value, rv_policy, cleanup_list*)
    {
        return isaacsim::viewports::manager::bindings::toPython(value).release();
    }
};
}
}

/// @endcond
