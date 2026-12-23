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

#pragma once

#include <nanobind/nanobind.h>

#include <string>

namespace isaacsim
{
namespace client
{
namespace prims
{
namespace bindings
{

/**
 * @brief Binds a @c define static method that always raises TypeError, for a base class that cannot define prims.
 * @param[in,out] cls         The class binding.
 * @param[in]     alternative What to use instead, such as @c "the 'define' method of a concrete light class".
 */
template <typename Class>
void bindAbstractDefine(Class& cls, const std::string& alternative)
{
    namespace nb = nanobind;
    const std::string className = nb::cast<std::string>(cls.attr("__name__"));
    const std::string message = className + " cannot define prims: use " + alternative + ".";
    const std::string docstring = "Not supported; use " + alternative +
                                  ".\n\nArgs:\n    *args: Ignored.\n    **kwargs: Ignored.\n\nRaises:\n"
                                  "    TypeError: Always.\n";
    cls.def_static(
        "define", [message](nb::args, nb::kwargs) -> void { throw nb::type_error(message.c_str()); },
        nb::sig("def define(*args, **kwargs) -> typing.NoReturn"), docstring.c_str());
}

} // namespace bindings
} // namespace prims
} // namespace client
} // namespace isaacsim
