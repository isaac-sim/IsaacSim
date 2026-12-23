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

#include <isaacsim/rendering/lite/gl/GlConfig.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <nanobind/nanobind.h>

namespace nb = nanobind;

namespace gl = isaacsim::rendering::lite::gl;
namespace registration = isaacsim::rendering::registration;

NB_MODULE(_bindings, module)
{
    module.doc() = "The OpenGL renderer library and its settings.";
    // The base configuration is registered by the registration bindings.
    nb::module_::import_("isaacsim.rendering.registration");
    module.attr("RENDERER_ID") = gl::g_kRendererId;

    nb::class_<gl::GlConfig, registration::ProviderConfig>(module, "GlConfig", R"doc(The OpenGL renderer library.

OpenGL is an OpenGL rasterizer that needs no CUDA. Assign this configuration to ``RendererConfig.provider_config`` of
``isaacsim.rendering.manager`` to render with it, through the renderer participant or a ``StageRenderer``. It names the
library installed with this module and carries its settings; every renderer applies all of them when it is created and
when ``Renderer.set_provider_config()`` replaces them. OpenGL draws no selection outlines.

Example:

.. code-block:: python

    >>> from isaacsim.rendering import manager
    >>> from isaacsim.rendering.lite import gl
    >>> settings = gl.GlConfig()
    >>> settings.grid_overlay = True
    >>> config = manager.RendererConfig()
    >>> config.provider_config = settings)doc")
        .def(nb::init<>(), "Name the OpenGL renderer library, with the default settings.")
        .def_rw("ambient_occlusion", &gl::GlConfig::ambientOcclusion,
                R"doc(Darken creases with screen-space ambient occlusion of ambient light; on by default.

Example:

.. code-block:: python

    >>> gl.GlConfig().ambient_occlusion
    True)doc")
        .def_rw("ambient_occlusion_radius", &gl::GlConfig::ambientOcclusionRadius,
                R"doc(Distance in stage units within which geometry occludes; positive, 0.6 by default.

Suit it to the scene's scale: 0.6 suits a scene in meters, and a scene in centimeters wants about 60.

Example:

.. code-block:: python

    >>> settings = gl.GlConfig()
    >>> settings.ambient_occlusion_radius = 60.0)doc")
        .def_rw("ambient_occlusion_bias", &gl::GlConfig::ambientOcclusionBias,
                R"doc(Cosine threshold in [0, 1] below which grazing occluders are ignored; 0.02 by default.

Example:

.. code-block:: python

    >>> round(gl.GlConfig().ambient_occlusion_bias, 2)
    0.02)doc")
        .def_rw("ambient_occlusion_intensity", &gl::GlConfig::ambientOcclusionIntensity,
                R"doc(Scale of the occlusion in [0, 8]; 1 by default.

Example:

.. code-block:: python

    >>> gl.GlConfig().ambient_occlusion_intensity
    1.0)doc")
        .def_rw("ambient_occlusion_strength", &gl::GlConfig::ambientOcclusionStrength,
                R"doc(Blend of the effect into the frame in [0, 1]; 1 by default.

Example:

.. code-block:: python

    >>> gl.GlConfig().ambient_occlusion_strength
    1.0)doc")
        .def_rw("grid_overlay", &gl::GlConfig::gridOverlay,
                R"doc(Draw the ground grid and axes; off by default.

Example:

.. code-block:: python

    >>> gl.GlConfig().grid_overlay
    False)doc");
}
