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

#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/string.h>

#include <string>

namespace nb = nanobind;

namespace registration = isaacsim::rendering::registration;

NB_MODULE(_bindings, module)
{
    module.doc() = "Renderer library configuration that renderer libraries derive their settings from.";

    nb::class_<registration::ProviderConfig>(module, "ProviderConfig", R"doc(The renderer library of a renderer participant.

Libraries with settings, such as Vulkan, derive from it. Renderers of different libraries render in one process.
Each library is loaded once and stays loaded, however an absolute path to it is spelled. Every library exports the
same OVRTX C ABI names, so a library opened with local symbols must bind calls to its own functions (on Linux, for
example, linked with ``-Bsymbolic-functions`` and with no SONAME that matches another library's file name). On Windows,
each library needs its own file name.

Args:
    library: Absolute path of an OVRTX C ABI library, or a file name that the configuration resolves.

Example:

.. code-block:: python

    >>> from isaacsim.rendering.registration import ProviderConfig

    >>> config = ProviderConfig("/opt/renderers/librenderer.so")
    >>> config.library
    '/opt/renderers/librenderer.so')doc")
        .def(nb::init<std::string>(), nb::arg("library"))
        .def_prop_ro("library", &registration::ProviderConfig::getLibrary,
                     R"doc(Absolute path or file name of the renderer library.

Example:

.. code-block:: python

    >>> ProviderConfig("librenderer.so").library
    'librenderer.so')doc")
        .def_prop_ro("supports_selection_outline", &registration::ProviderConfig::supportsSelectionOutline,
                     R"doc(Whether the library draws selection outlines; true unless a derived configuration says otherwise.

Example:

.. code-block:: python

    >>> ProviderConfig("librenderer.so").supports_selection_outline
    True)doc");
}
