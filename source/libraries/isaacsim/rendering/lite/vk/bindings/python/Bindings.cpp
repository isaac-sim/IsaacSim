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

#include <isaacsim/rendering/lite/vk/VkConfig.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/operators.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>

#include <cstdio>
#include <functional>
#include <optional>
#include <string>
#include <utility>

namespace nb = nanobind;

namespace
{

namespace vk = isaacsim::rendering::lite::vk;
namespace registration = isaacsim::rendering::registration;

const char* modeName(vk::ShadingMode mode)
{
    switch (mode)
    {
    case vk::ShadingMode::eLit:
        return "LIT";
    case vk::ShadingMode::eUnlit:
        return "UNLIT";
    case vk::ShadingMode::eDiffuse:
        return "DIFFUSE";
    case vk::ShadingMode::eFlatDiffuse:
        return "FLAT_DIFFUSE";
    }
    return "UNKNOWN";
}

std::string shadingRepr(const vk::ShadingSettings& settings)
{
    return std::string("ShadingSettings(mode=ShadingMode.") + modeName(settings.mode) +
           ", global_illumination=" + (settings.globalIllumination ? "True" : "False") +
           ", shadows=" + (settings.shadows ? "True" : "False") +
           ", reflections=" + (settings.reflections ? "True" : "False") + ")";
}

/** @brief A float with the digits it was written with, such as 0.6 rather than its double expansion. */
std::string shortest(float value)
{
    char text[32];
    std::snprintf(text, sizeof(text), "%.7g", static_cast<double>(value));
    return text;
}

std::string occlusionRepr(const vk::AmbientOcclusionSettings& settings)
{
    return std::string("AmbientOcclusionSettings(enabled=") + (settings.enabled ? "True" : "False") +
           ", radius=" + shortest(settings.radius) + ", bias=" + shortest(settings.bias) +
           ", intensity=" + shortest(settings.intensity) + ", strength=" + shortest(settings.strength) + ")";
}

/** @brief Hash of every setting, matching equality. */
size_t hashOf(const vk::VkConfig& config)
{
    const auto& shading = config.getShading();
    const auto& ao = config.getAmbientOcclusion();
    size_t hash = std::hash<std::string>()(config.getLibrary());
    const auto mix = [&hash](size_t value) { hash ^= value + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2); };
    mix(static_cast<size_t>(shading.mode));
    mix(shading.globalIllumination);
    mix(shading.shadows);
    mix(shading.reflections);
    mix(ao.enabled);
    for (const float value : { ao.radius, ao.bias, ao.intensity, ao.strength })
    {
        mix(std::hash<float>()(value));
    }
    return hash;
}

bool equal(const vk::VkConfig& first, const vk::VkConfig& second)
{
    return first.getLibrary() == second.getLibrary() && first.getShading() == second.getShading() &&
           first.getAmbientOcclusion() == second.getAmbientOcclusion();
}

} // namespace

NB_MODULE(_bindings, module)
{
    module.doc() = "Settings of the Vulkan renderer library.";
    // ProviderConfig, the base of VkConfig, is registered by the registration bindings.
    nb::module_::import_("isaacsim.rendering.registration");
    module.attr("RENDERER_ID") = vk::g_kRendererId;

    nb::enum_<vk::ShadingMode>(module, "ShadingMode", "How Vulkan shades surfaces.")
        .value("LIT", vk::ShadingMode::eLit, "Materials, lights, shadows, reflections and global illumination.")
        .value("UNLIT", vk::ShadingMode::eUnlit, "Base color only, without lighting.")
        .value("DIFFUSE", vk::ShadingMode::eDiffuse,
               "Base color with direct Lambert lighting and an approximate dome tint; the fastest lit mode.")
        .value("FLAT_DIFFUSE", vk::ShadingMode::eFlatDiffuse, "Diffuse shading with each triangle's geometric normal.");

    nb::class_<vk::ShadingSettings>(module, "ShadingSettings", R"doc(Shading of a Vulkan renderer.

The defaults are the provider's. Unlit and the diffuse modes override the effect switches without changing them, so
switching back to Lit restores them.

Args:
    mode: How surfaces are shaded.
    global_illumination: Indirect diffuse and ambient light.
    shadows: Direct and environment light visibility.
    reflections: Environment specular and clearcoat reflections.)doc")
        .def(
            "__init__",
            [](vk::ShadingSettings* self, vk::ShadingMode mode, bool globalIllumination, bool shadows, bool reflections) {
                new (self) vk::ShadingSettings{ mode, globalIllumination, shadows, reflections };
            },
            nb::kw_only(), nb::arg("mode") = vk::ShadingMode::eLit, nb::arg("global_illumination") = true,
            nb::arg("shadows") = true, nb::arg("reflections") = true)
        .def_rw("mode", &vk::ShadingSettings::mode, "How surfaces are shaded.")
        .def_rw("global_illumination", &vk::ShadingSettings::globalIllumination, "Indirect diffuse and ambient light.")
        .def_rw("shadows", &vk::ShadingSettings::shadows, "Direct and environment light visibility.")
        .def_rw("reflections", &vk::ShadingSettings::reflections, "Environment specular and clearcoat reflections.")
        .def(nb::self == nb::self, nb::sig("def __eq__(self, arg: object, /) -> bool"))
        .def("__repr__", &shadingRepr)
        // Mutable and compared by value, so unhashable.
        .attr("__hash__") = nb::none();

    nb::class_<vk::AmbientOcclusionSettings>(
        module, "AmbientOcclusionSettings", R"doc(Screen-space ambient occlusion of a Vulkan renderer.

Ambient occlusion is disabled by default. VkConfig validates the ranges.

Args:
    enabled: Whether ambient occlusion darkens creases and contacts; set explicitly, so ``OVR_SSAO`` has no effect.
    radius: Sampling radius in world units, in [1e-4, 1e4].
    bias: Depth bias that suppresses self-occlusion, in [0, 1].
    intensity: Occlusion intensity, in [0, 8].
    strength: Blend of the occlusion into lighting, in [0, 1].)doc")
        .def(
            "__init__",
            [](vk::AmbientOcclusionSettings* self, bool enabled, float radius, float bias, float intensity,
               float strength) {
                new (self) vk::AmbientOcclusionSettings{ enabled, radius, bias, intensity, strength };
            },
            nb::kw_only(), nb::arg("enabled") = false, nb::arg("radius") = 0.6f, nb::arg("bias") = 0.02f,
            nb::arg("intensity") = 1.0f, nb::arg("strength") = 1.0f)
        .def_rw("enabled", &vk::AmbientOcclusionSettings::enabled, "Whether ambient occlusion is applied.")
        .def_rw("radius", &vk::AmbientOcclusionSettings::radius, "Sampling radius in world units, in [1e-4, 1e4].")
        .def_rw("bias", &vk::AmbientOcclusionSettings::bias, "Depth bias that suppresses self-occlusion, in [0, 1].")
        .def_rw("intensity", &vk::AmbientOcclusionSettings::intensity, "Occlusion intensity, in [0, 8].")
        .def_rw("strength", &vk::AmbientOcclusionSettings::strength, "Blend of the occlusion into lighting, in [0, 1].")
        .def(nb::self == nb::self, nb::sig("def __eq__(self, arg: object, /) -> bool"))
        .def("__repr__", &occlusionRepr)
        .attr("__hash__") = nb::none();

    nb::class_<vk::VkConfig, registration::ProviderConfig>(
        module, "VkConfig", R"doc(The Vulkan provider library and its settings.

Assign it to ``RendererConfig.provider_config`` of ``isaacsim.rendering.manager`` to render with Vulkan, through
the renderer participant or a ``StageRenderer``. Every setting applies when the renderer is created, and again when
``Renderer.set_provider_config()`` replaces the configuration; each takes effect at the next frame. A
configuration is immutable, compares by value and is hashable; build a new one to change settings.

Args:
    shading: Shading settings.
    ambient_occlusion: Ambient occlusion settings.
    library: Absolute path of the provider library; None selects the provider installed with this module.

Raises:
    ValueError: If an ambient occlusion value is not finite or out of its range.)doc")
        .def(
            "__init__",
            [](vk::VkConfig* self, const vk::ShadingSettings& shading,
               const vk::AmbientOcclusionSettings& ambientOcclusion, std::optional<std::string> library)
            {
                if (library)
                {
                    new (self) vk::VkConfig(std::move(*library), shading, ambientOcclusion);
                }
                else
                {
                    new (self) vk::VkConfig(shading, ambientOcclusion);
                }
            },
            nb::kw_only(), nb::arg("shading") = vk::ShadingSettings{},
            nb::arg("ambient_occlusion") = vk::AmbientOcclusionSettings{}, nb::arg("library").none() = nb::none())
        .def_prop_ro(
            "shading", [](const vk::VkConfig& self) { return self.getShading(); }, "A copy of the shading settings.")
        .def_prop_ro(
            "ambient_occlusion", [](const vk::VkConfig& self) { return self.getAmbientOcclusion(); },
            "A copy of the ambient occlusion settings.")
        .def(
            "__eq__",
            [](const vk::VkConfig& self, nb::handle other)
            { return nb::isinstance<vk::VkConfig>(other) && equal(self, nb::cast<const vk::VkConfig&>(other)); },
            nb::sig("def __eq__(self, arg: object, /) -> bool"))
        .def("__hash__", &hashOf)
        .def("__repr__",
             [](const vk::VkConfig& self)
             {
                 return "VkConfig(shading=" + shadingRepr(self.getShading()) +
                        ", ambient_occlusion=" + occlusionRepr(self.getAmbientOcclusion()) +
                        ", library=" + nb::repr(nb::str(self.getLibrary().c_str())).c_str() + ")";
             });
}
