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
 * @brief Python bindings of the rendered provider.
 */

#include <isaacsim/common/interfaces/nanobind/Checked.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/sensors/rendered/RenderProvider.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>

#include <filesystem>
#include <optional>
#include <string>

namespace nb = nanobind;

NB_MODULE(_bindings, module)
{
    using isaacsim::common::interfaces::bindings::checked;
    // Register StatusError and SensorProvider, the types the factory raises and returns.
    nb::module_::import_("isaacsim.common.interfaces");
    nb::module_::import_("isaacsim.sensors.interfaces");
    module.doc() =
        R"doc(The provider that renders sensors, such as cameras, lidars and radars, for a sensor participant.)doc";
    module.def(
        "_make_render_provider",
        [](const std::string& library) { return checked(isaacsim::sensors::rendered::makeRenderProvider(library)); },
        nb::arg("library"),
        R"doc(Create the rendered provider over an absolute renderer library path; see ``make_render_provider``.)doc");
    module.def(
        "_loaded_library_path",
        [](const std::string& fileName, const std::string& symbol) -> std::optional<std::string>
        {
            namespace system = isaacsim::common::system;
            const system::SharedLibrary loaded = system::SharedLibrary::findLoaded(fileName);
            const void* address = loaded.isLoaded() ? loaded.getSymbol(symbol.c_str()) : nullptr;
            if (address == nullptr)
            {
                return std::nullopt;
            }
            const std::filesystem::path path = system::getModulePath(address);
            if (path.empty())
            {
                return std::nullopt;
            }
            return std::filesystem::absolute(path).u8string();
        },
        nb::arg("file_name"), nb::arg("symbol"),
        R"doc(The absolute path of the library of this file name that the process already loaded, found by one of its
symbols, or ``None`` if it loaded none.)doc");
}
