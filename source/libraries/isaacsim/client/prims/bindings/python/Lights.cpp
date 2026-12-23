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

#include "BindingUtils.hpp"
#include "isaacsim/client/prims/Xform.hpp"
#include "isaacsim/client/prims/lights/CylinderLight.hpp"
#include "isaacsim/client/prims/lights/DiskLight.hpp"
#include "isaacsim/client/prims/lights/DistantLight.hpp"
#include "isaacsim/client/prims/lights/DomeLight.hpp"
#include "isaacsim/client/prims/lights/Light.hpp"
#include "isaacsim/client/prims/lights/RectLight.hpp"
#include "isaacsim/client/prims/lights/SphereLight.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/nanobind/ValuesConversion.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <string>

namespace nb = nanobind;
using namespace isaacsim::client::prims;

// Keep registrations separate so optimizing module initialization stays inexpensive.
namespace
{

void bindLight(nb::module_& m)
{
    nb::class_<lights::Light, Xform> light(m, "Light", R"doc(Base wrapper for batched USD light prims.

This class cannot be constructed or define prims; use a concrete light class such as ``SphereLight``.
)doc");
    bindings::bindAbstractDefine(light, "the 'define' method of a concrete light class");
    light
        .def_static("are_of_type", &lights::Light::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify light prims (prims with ``LightAPI`` applied).

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_intensities", &lights::Light::setIntensities, nb::arg("intensities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the intensities (linear power scale) of the selected lights.

Args:
    intensities: Intensities shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_intensities", &lights::Light::getIntensities, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the intensities (linear power scale) of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Intensities shaped ``(N, 1)``.
)doc")
        .def("set_exposures", &lights::Light::setExposures, nb::arg("exposures"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the exposures (power-of-two power scale) of the selected lights.

Args:
    exposures: Exposures in stops shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_exposures", &lights::Light::getExposures, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the exposures (power-of-two power scale) of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Exposures in stops shaped ``(N, 1)``.
)doc")
        .def("set_multipliers", &lights::Light::setMultipliers, nb::arg("diffuse_multipliers") = nb::none(),
             nb::arg("specular_multipliers") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the diffuse and/or specular response multipliers of the selected lights.

Args:
    diffuse_multipliers: Diffuse multipliers shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    specular_multipliers: Specular multipliers shaped ``(N, 1)``, or ``None`` to leave them unchanged.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If both ``diffuse_multipliers`` and ``specular_multipliers`` are ``None``.
)doc")
        .def("get_multipliers", &lights::Light::getMultipliers, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the diffuse and specular response multipliers of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Tuple of (diffuse multipliers, specular multipliers), each shaped ``(N, 1)``.
)doc")
        .def("set_enabled_normalizations", &lights::Light::setEnabledNormalizations, nb::arg("enabled"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Enable or disable power normalization by surface area for the selected lights.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_normalizations", &lights::Light::getEnabledNormalizations, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the power-normalization states of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_enabled_color_temperatures", &lights::Light::setEnabledColorTemperatures, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable color-temperature mode for the selected lights.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_color_temperatures", &lights::Light::getEnabledColorTemperatures, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the color-temperature mode states of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_color_temperatures", &lights::Light::setColorTemperatures, nb::arg("color_temperatures"),
             nb::kw_only(), nb::arg("indices") = nb::none(), R"doc(Set the color temperatures of the selected lights.

The temperature takes effect only where color-temperature mode is enabled.

Args:
    color_temperatures: Color temperatures in kelvin shaped ``(N, 1)``, or a single value that applies to every selected
        prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_color_temperatures", &lights::Light::getColorTemperatures, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the color temperatures of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Color temperatures in kelvin shaped ``(N, 1)``.
)doc")
        .def("set_colors", &lights::Light::setColors, nb::arg("colors"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the emitted colors of the selected lights.

Args:
    colors: Normalized RGB triples shaped ``(N, 3)``, a single color token, or a list of tokens. Tokens are hex codes,
        X11/CSS4 color names, or any other format supported by Matplotlib. A single color applies to every selected
        prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Raises:
    ValueError: If a color token is not recognized, or the colors cannot be broadcast to the selected prims.
)doc")
        .def("get_colors", &lights::Light::getColors, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the emitted colors of the selected lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    RGB colors shaped ``(N, 3)``.
)doc");
}

void bindSphereLight(nb::module_& m)
{
    nb::class_<lights::SphereLight, lights::Light>(m, "SphereLight",
                                                   R"doc(Wrap one or more existing USD SphereLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD SphereLight.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &lights::SphereLight::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("intensities") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD SphereLight prims and wrap them.

The optional values are authored after the prims are defined.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Sphere radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    intensities: Intensities shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Emitted colors, as ``set_colors`` takes them. If not defined, the USD default is kept.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &lights::SphereLight::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD SphereLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &lights::SphereLight::setRadii, nb::arg("radii"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the radii of the selected sphere lights.

Args:
    radii: Radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_radii", &lights::SphereLight::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the radii of the selected sphere lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_enabled_treat_as_points", &lights::SphereLight::setEnabledTreatAsPoints, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable treating the selected sphere lights as point lights.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_treat_as_points", &lights::SphereLight::getEnabledTreatAsPoints, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the point-light treatment states of the selected sphere lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc");
}

void bindDistantLight(nb::module_& m)
{
    nb::class_<lights::DistantLight, lights::Light>(m, "DistantLight",
                                                    R"doc(Wrap one or more existing USD DistantLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD DistantLight.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &lights::DistantLight::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("angles") = nb::none(), nb::arg("intensities") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD DistantLight prims and wrap them.

The optional values are authored after the prims are defined.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    angles: Angular diameters in degrees shaped ``(N, 1)``. If not defined, the USD default is kept.
    intensities: Intensities shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Emitted colors, as ``set_colors`` takes them. If not defined, the USD default is kept.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &lights::DistantLight::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD DistantLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_angles", &lights::DistantLight::setAngles, nb::arg("angles"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the angular diameters of the selected distant lights.

Args:
    angles: Angular diameters in degrees shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_angles", &lights::DistantLight::getAngles, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the angular diameters of the selected distant lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Angular diameters in degrees shaped ``(N, 1)``.
)doc");
}

void bindCylinderLight(nb::module_& m)
{
    nb::class_<lights::CylinderLight, lights::Light>(m, "CylinderLight",
                                                     R"doc(Wrap one or more existing USD CylinderLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD CylinderLight.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &lights::CylinderLight::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("lengths") = nb::none(), nb::arg("intensities") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD CylinderLight prims and wrap them.

The optional values are authored after the prims are defined.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Cylinder radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    lengths: Cylinder lengths in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    intensities: Intensities shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Emitted colors, as ``set_colors`` takes them. If not defined, the USD default is kept.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &lights::CylinderLight::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD CylinderLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &lights::CylinderLight::setRadii, nb::arg("radii"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the radii of the selected cylinder lights.

Args:
    radii: Radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_radii", &lights::CylinderLight::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the radii of the selected cylinder lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_lengths", &lights::CylinderLight::setLengths, nb::arg("lengths"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the lengths of the selected cylinder lights.

Args:
    lengths: Lengths in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_lengths", &lights::CylinderLight::getLengths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the lengths of the selected cylinder lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Lengths in stage units shaped ``(N, 1)``.
)doc")
        .def("set_enabled_treat_as_lines", &lights::CylinderLight::setEnabledTreatAsLines, nb::arg("enabled"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable treating the selected cylinder lights as line lights.

Args:
    enabled: Boolean flags shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_enabled_treat_as_lines", &lights::CylinderLight::getEnabledTreatAsLines, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the line-light treatment states of the selected cylinder lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc");
}

void bindRectLight(nb::module_& m)
{
    nb::class_<lights::RectLight, lights::Light>(m, "RectLight", R"doc(Wrap one or more existing USD RectLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD RectLight.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &lights::RectLight::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("widths") = nb::none(), nb::arg("heights") = nb::none(),
                    nb::arg("texture_files") = nb::none(), nb::arg("intensities") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD RectLight prims and wrap them.

The optional values are authored after the prims are defined.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    widths: Widths in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    heights: Heights in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    texture_files: Emission-texture asset paths, one per prim or a single path for all. If not defined, the USD default
        is kept.
    intensities: Intensities shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Emitted colors, as ``set_colors`` takes them. If not defined, the USD default is kept.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &lights::RectLight::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD RectLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_widths", &lights::RectLight::setWidths, nb::arg("widths"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the widths of the selected rectangular lights.

Args:
    widths: Widths in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_widths", &lights::RectLight::getWidths, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the widths of the selected rectangular lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Widths in stage units shaped ``(N, 1)``.
)doc")
        .def("set_heights", &lights::RectLight::setHeights, nb::arg("heights"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the heights of the selected rectangular lights.

Args:
    heights: Heights in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_heights", &lights::RectLight::getHeights, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the heights of the selected rectangular lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Heights in stage units shaped ``(N, 1)``.
)doc")
        .def("set_texture_files", &lights::RectLight::setTextureFiles, nb::arg("texture_files"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the emission-texture asset paths of the selected rectangular lights.

Args:
    texture_files: Asset paths, one per selected prim, or a single path that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_texture_files", &lights::RectLight::getTextureFiles, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the emission-texture asset paths of the selected rectangular lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Asset paths, one per selected prim.
)doc");
}

void bindDomeLight(nb::module_& m)
{
    nb::class_<lights::DomeLight, lights::Light>(m, "DomeLight", R"doc(Wrap one or more existing USD DomeLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD DomeLight.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &lights::DomeLight::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("guide_radii") = nb::none(), nb::arg("texture_files") = nb::none(),
                    nb::arg("texture_formats") = nb::none(), nb::arg("intensities") = nb::none(),
                    nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD DomeLight prims and wrap them.

The optional values are authored after the prims are defined.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    guide_radii: Guide-sphere radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    texture_files: Environment-texture asset paths, one per prim or a single path for all. If not defined, the USD
        default is kept.
    texture_formats: Texture-coordinate format tokens, such as ``"latlong"``, one per prim or a single token for all. If
        not defined, the USD default is kept.
    intensities: Intensities shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Emitted colors, as ``set_colors`` takes them. If not defined, the USD default is kept.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &lights::DomeLight::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD DomeLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_guide_radii", &lights::DomeLight::setGuideRadii, nb::arg("radii"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the guide-sphere radii of the selected dome lights.

Args:
    radii: Guide-sphere radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_guide_radii", &lights::DomeLight::getGuideRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the guide-sphere radii of the selected dome lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Guide-sphere radii in stage units shaped ``(N, 1)``.
)doc")
        .def("set_texture_files", &lights::DomeLight::setTextureFiles, nb::arg("texture_files"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the environment-texture asset paths of the selected dome lights.

Args:
    texture_files: Asset paths, one per selected prim, or a single path that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_texture_files", &lights::DomeLight::getTextureFiles, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the environment-texture asset paths of the selected dome lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Asset paths, one per selected prim.
)doc")
        .def("set_texture_formats", &lights::DomeLight::setTextureFormats, nb::arg("texture_formats"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the texture-coordinate formats of the selected dome lights.

Args:
    texture_formats: Format tokens, such as ``"latlong"``, ``"mirroredBall"`` or ``"angular"``, one per selected prim,
        or a single token that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_texture_formats", &lights::DomeLight::getTextureFormats, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get the texture-coordinate formats of the selected dome lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Format tokens, one per selected prim.
)doc");
}

void bindDiskLight(nb::module_& m)
{
    nb::class_<lights::DiskLight, lights::Light>(m, "DiskLight", R"doc(Wrap one or more existing USD DiskLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing prim, or a resolved prim is not a USD DiskLight.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &lights::DiskLight::define, nb::arg("context"), nb::arg("paths"), nb::kw_only(),
                    nb::arg("radii") = nb::none(), nb::arg("intensities") = nb::none(), nb::arg("colors") = nb::none(),
                    R"doc(Define one or more new USD DiskLight prims and wrap them.

The optional values are authored after the prims are defined.

Args:
    context: Simulation context.
    paths: A prim path or list of paths. The prims must not exist.
    radii: Disk radii in stage units shaped ``(N, 1)``. If not defined, the USD default is kept.
    intensities: Intensities shaped ``(N, 1)``. If not defined, the USD default is kept.
    colors: Emitted colors, as ``set_colors`` takes them. If not defined, the USD default is kept.

Returns:
    A wrapper over the defined prims.

Raises:
    RuntimeError: If a path corresponds to an existing prim or is invalid.
    ValueError: If a color token is not recognized. The prims are already defined when this is raised.
    StatusError: If the context does not support resetting the transform operation order. The prims are already defined
        when this is raised.
)doc")
        .def_static("are_of_type", &lights::DiskLight::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether the resolved paths identify USD DiskLight prims.

Args:
    context: Simulation context.
    paths: A prim path or list of paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, one per resolved prim.

Raises:
    RuntimeError: If the paths do not resolve to existing prims.
)doc")
        .def("set_radii", &lights::DiskLight::setRadii, nb::arg("radii"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set the radii of the selected disk lights.

Args:
    radii: Radii in stage units shaped ``(N, 1)``, or a single value that applies to every selected prim.
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.
)doc")
        .def("get_radii", &lights::DiskLight::getRadii, nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the radii of the selected disk lights.

Args:
    indices: Indices of prims to process. If not defined, all wrapped prims are processed.

Returns:
    Radii in stage units shaped ``(N, 1)``.
)doc");
}

} // namespace

void bindLights(nb::module_& m)
{
    bindLight(m);
    bindSphereLight(m);
    bindDistantLight(m);
    bindCylinderLight(m);
    bindRectLight(m);
    bindDomeLight(m);
    bindDiskLight(m);
}
