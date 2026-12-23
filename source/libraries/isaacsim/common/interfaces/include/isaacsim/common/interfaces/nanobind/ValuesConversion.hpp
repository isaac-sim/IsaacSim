// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

/// @cond INTERNAL_BINDINGS

#include <isaacsim/common/array/nanobind/ArrayCaster.hpp>
#include <isaacsim/common/interfaces/StatusError.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

namespace isaacsim
{
namespace common
{
namespace interfaces
{
namespace bindings
{
namespace nb = nanobind;
namespace interfaces = isaacsim::common::interfaces;
/**
 * @brief Convert values to Python.
 * @param[in] values Values to convert.
 * @return An array for numbers, a tuple of arrays for multi-array values, or str, list[str], or list[list[str]] for
 *         text.
 */
inline nb::object valuesToPython(const interfaces::Values& values)
{
    // A tuple, so multi-array values read back the way they are written.
    if (const auto* arrays = std::get_if<interfaces::Values::ArrayList>(&values.getStorage()))
    {
        return nb::tuple(nb::cast(*arrays));
    }
    return std::visit([](const auto& storage) { return nb::cast(storage); }, values.getStorage());
}

/**
 * @brief Convert Python input to values.
 * @details Text stays text, a nonempty tuple of array objects becomes multi-array values, and everything else
 * becomes an array.
 * @param[in] source Python object to convert.
 * @return The converted values.
 * @throws isaacsim::common::interfaces::StatusError With StatusCode::eInvalidArgument for bytes or bytearray input,
 *         or for input that converts to neither text nor an array.
 */
inline interfaces::Values valuesFromPython(nb::handle source)
{
    const auto invalid = [](const std::string& message) {
        return interfaces::StatusError(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, message, {} });
    };
    // Bytes would otherwise convert to a uint8 array.
    if (nb::isinstance<nb::bytes>(source) || nb::isinstance<nb::bytearray>(source))
    {
        throw invalid("Values must be text or array-like, not bytes");
    }
    const auto isSequence = [](nb::handle value)
    { return nb::isinstance<nb::list>(value) || nb::isinstance<nb::tuple>(value); };
    try
    {
        if (nb::isinstance<nb::str>(source))
        {
            return interfaces::Values(nb::cast<std::string>(source));
        }
        if (isSequence(source) && nb::len(source) > 0)
        {
            // Decide by the first element that has one, so empty rows may come first; the cast validates the rest.
            if (nb::isinstance<nb::str>(source[0]))
            {
                return interfaces::Values(nb::cast<interfaces::Values::StringList>(source));
            }
            // A tuple of array objects, such as warp or NumPy arrays, holds separate buffers; a list of them stays
            // rows of one array.
            if (nb::isinstance<nb::tuple>(source))
            {
                bool arrays = true;
                for (nb::handle item : source)
                {
                    if (isSequence(item) || !nb::hasattr(item, "__dlpack__"))
                    {
                        arrays = false;
                        break;
                    }
                }
                if (arrays)
                {
                    return interfaces::Values(nb::cast<interfaces::Values::ArrayList>(source));
                }
            }
            // Rows of empty lists hold no numbers either, so they are empty text arrays.
            bool text = true;
            for (nb::handle row : source)
            {
                if (!isSequence(row) || (nb::len(row) > 0 && !nb::isinstance<nb::str>(row[0])))
                {
                    text = false;
                    break;
                }
                if (nb::len(row) > 0)
                {
                    break;
                }
            }
            if (text)
            {
                return interfaces::Values(nb::cast<interfaces::Values::NestedStringList>(source));
            }
        }
        // NumPy scalars have neither the Python scalar type nor a DLPack export.
        if (nb::hasattr(source, "dtype") && nb::hasattr(source, "ndim") && nb::cast<int>(source.attr("ndim")) == 0 &&
            !nb::hasattr(source, "__dlpack__"))
        {
            return interfaces::Values(
                nb::cast<isaacsim::common::array::Array>(nb::module_::import_("numpy").attr("asarray")(source)));
        }
        return interfaces::Values(nb::cast<isaacsim::common::array::Array>(source));
    }
    catch (const nb::cast_error&)
    {
        throw invalid("Values must be a str, a list of str, a list of str lists, a tuple of arrays, or array-like");
    }
}

}
}
}
}

/// @endcond
