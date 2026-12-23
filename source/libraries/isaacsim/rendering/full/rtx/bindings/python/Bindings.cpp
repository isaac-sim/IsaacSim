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

#include <isaacsim/rendering/full/rtx/RtxConfig.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <nanobind/nanobind.h>

namespace nb = nanobind;

namespace rtx = isaacsim::rendering::full::rtx;
namespace registration = isaacsim::rendering::registration;

NB_MODULE(_bindings, module)
{
    module.doc() = "The RTX renderer library of the ovrtx distribution.";
    // The base configuration is registered by the registration bindings.
    nb::module_::import_("isaacsim.rendering.registration");
    module.attr("RENDERER_ID") = rtx::g_kRendererId;

    nb::class_<rtx::RtxConfig, registration::ProviderConfig>(module, "RtxConfig", R"doc(The RTX renderer library.

Assign it to ``RendererConfig.provider_config`` of ``isaacsim.rendering.manager`` to render with RTX. The library has
no settings of its own. Renderers use the copy of the ovrtx distribution's library that importing this module loads.
Without that copy, as in native applications, they use the library the ``ISAACSIM_FULL_RTX_LIBRARY`` environment
variable names when that is set and not empty, and otherwise the library on the search path.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> from isaacsim.rendering.full import rtx
    >>> config = manager.RendererConfig()
    >>> config.provider_config = rtx.RtxConfig())doc")
        .def(nb::init<>(), "Name the RTX renderer library.");
}
