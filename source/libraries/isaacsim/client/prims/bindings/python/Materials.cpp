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
#include "isaacsim/client/prims/Prim.hpp"
#include "isaacsim/client/prims/materials/non_visual_materials/NonVisualMaterial.hpp"
#include "isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp"
#include "isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp"
#include "isaacsim/client/prims/materials/physics_materials/RigidBodyMaterial.hpp"
#include "isaacsim/client/prims/materials/physics_materials/SurfaceDeformableMaterial.hpp"
#include "isaacsim/client/prims/materials/physics_materials/VolumeDeformableMaterial.hpp"
#include "isaacsim/client/prims/materials/visual_materials/OmniGlassMaterial.hpp"
#include "isaacsim/client/prims/materials/visual_materials/OmniPbrMaterial.hpp"
#include "isaacsim/client/prims/materials/visual_materials/PreviewSurfaceMaterial.hpp"
#include "isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp"
#include "isaacsim/common/array/nanobind/ArrayCaster.hpp"

#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <memory>
#include <string>

namespace nb = nanobind;
namespace bindings = isaacsim::client::prims::bindings;
using namespace isaacsim::client::prims::materials;
using isaacsim::client::prims::Prim;

namespace
{

void bindPhysicsMaterial(nb::module_& m)
{
    // physics_materials/PhysicsMaterial.hpp
    auto physicsMaterial = nb::class_<physics_materials::PhysicsMaterial, Prim>(
        m, "PhysicsMaterial", "Base wrapper for batched USD physics material prims.");
    bindings::bindAbstractDefine(physicsMaterial, "the 'define' method of a concrete physics material class");
    physicsMaterial.def_static("are_of_type", &physics_materials::PhysicsMaterial::areOfType, nb::arg("context"),
                               nb::arg("paths"),
                               R"doc(Check whether paths resolve to rigid-body or deformable physics material prims.

A prim matches when it is a USD Material with a rigid-body or deformable material API.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
}

void bindRigidBodyMaterial(nb::module_& m)
{
    // physics_materials/RigidBodyMaterial.hpp
    nb::class_<physics_materials::RigidBodyMaterial, physics_materials::PhysicsMaterial>(
        m, "RigidBodyMaterial", R"doc(Wrap one or more existing USD Material prims as rigid-body physics materials.

Each method applies the ``PhysicsMaterialAPI`` (friction, restitution, density) or ``PhysxMaterialAPI`` (combine
modes, compliant contacts) schema that holds its properties, if not applied yet.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing USD Material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &physics_materials::RigidBodyMaterial::define, nb::arg("context"), nb::arg("paths"),
                    nb::kw_only(), nb::arg("static_frictions") = nb::none(), nb::arg("dynamic_frictions") = nb::none(),
                    nb::arg("restitutions") = nb::none(), nb::arg("densities") = nb::none(),
                    R"doc(Define one or more new rigid-body material prims, optionally configure them, and wrap them.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.
    static_frictions: Optional static friction coefficients shaped ``(N, 1)``.
    dynamic_frictions: Optional dynamic friction coefficients shaped ``(N, 1)``.
    restitutions: Optional restitution coefficients shaped ``(N, 1)``.
    densities: Optional densities shaped ``(N, 1)``.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
)doc")
        .def_static("are_of_type", &physics_materials::RigidBodyMaterial::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to rigid-body physics material prims.

A prim matches when it is a USD Material with ``PhysicsMaterialAPI`` or ``PhysxMaterialAPI``.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("set_friction_coefficients", &physics_materials::RigidBodyMaterial::setFrictionCoefficients,
             nb::arg("static_frictions") = nb::none(), nb::arg("dynamic_frictions") = nb::none(), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set static and/or dynamic friction coefficients on the selected materials.

Args:
    static_frictions: Static friction coefficients shaped ``(N, 1)``, or ``None`` to preserve them.
    dynamic_frictions: Dynamic friction coefficients shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If both coefficient arrays are ``None``.
)doc")
        .def("get_friction_coefficients", &physics_materials::RigidBodyMaterial::getFrictionCoefficients, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get static and dynamic friction coefficients for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Static and dynamic friction coefficients, each shaped ``(N, 1)``.
)doc")
        .def("set_restitution_coefficients", &physics_materials::RigidBodyMaterial::setRestitutionCoefficients,
             nb::arg("restitutions"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set restitution coefficients on the selected materials.

Args:
    restitutions: Restitution coefficients shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_restitution_coefficients", &physics_materials::RigidBodyMaterial::getRestitutionCoefficients,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get restitution coefficients for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Restitution coefficients shaped ``(N, 1)``.
)doc")
        .def("set_densities", &physics_materials::RigidBodyMaterial::setDensities, nb::arg("densities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set densities on the selected materials.

Args:
    densities: Densities shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_densities", &physics_materials::RigidBodyMaterial::getDensities, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get densities for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Densities shaped ``(N, 1)``.
)doc")
        .def("set_combine_modes", &physics_materials::RigidBodyMaterial::setCombineModes,
             nb::arg("frictions") = nb::none(), nb::arg("restitutions") = nb::none(), nb::arg("dampings") = nb::none(),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set how two material properties are combined to yield a coefficient for a collision.

Supported modes are ``"average"``, ``"max"``, ``"min"`` and ``"multiply"``. Every mode list is validated before
the ``PhysxMaterialAPI`` schema is applied or any value is written.

Args:
    frictions: Friction combine mode, or one mode per selected material, or ``None`` to preserve them.
    restitutions: Restitution combine mode, or one mode per selected material, or ``None`` to preserve them.
    dampings: Damping combine mode (compliant contacts only), or one mode per selected material, or ``None`` to
        preserve them.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If all combine modes are ``None``, a combine mode is not supported, or a list of modes holds
        neither one mode nor one mode per selected material.
)doc")
        .def("get_combine_modes", &physics_materials::RigidBodyMaterial::getCombineModes, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the friction, restitution and damping combine modes for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Friction, restitution and damping combine modes, each with one mode per selected material.
)doc")
        .def("set_enabled_compliant_contacts", &physics_materials::RigidBodyMaterial::setEnabledCompliantContacts,
             nb::arg("enabled"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Enable or disable the compliant (spring-damper) contact effects of the selected materials.

The spring stiffnesses (see :py:meth:`set_compliant_contact_gains`) must be greater than 0 before enabling compliant
contact effects.

Args:
    enabled: Boolean flags shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_enabled_compliant_contacts", &physics_materials::RigidBodyMaterial::getEnabledCompliantContacts,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get the compliant contact enabled states for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Boolean flags shaped ``(N, 1)``.
)doc")
        .def("set_compliant_contact_gains", &physics_materials::RigidBodyMaterial::setCompliantContactGains,
             nb::arg("stiffnesses") = nb::none(), nb::arg("dampings") = nb::none(), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set compliant contact spring stiffnesses and/or damping coefficients on the selected materials.

Args:
    stiffnesses: Spring stiffnesses shaped ``(N, 1)``, or ``None`` to preserve them.
    dampings: Damping coefficients shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If both gain arrays are ``None``.
)doc")
        .def("get_compliant_contact_gains", &physics_materials::RigidBodyMaterial::getCompliantContactGains,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get compliant contact spring stiffnesses and damping coefficients for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Spring stiffnesses and damping coefficients, each shaped ``(N, 1)``.
)doc");
}

void bindDeformableMaterial(nb::module_& m)
{
    // physics_materials/DeformableMaterial.hpp
    auto deformableMaterial = nb::class_<physics_materials::DeformableMaterial, physics_materials::PhysicsMaterial>(
        m, "DeformableMaterial", "Base wrapper for batched USD deformable-body physics material prims.");
    bindings::bindAbstractDefine(deformableMaterial, "the 'define' method of a concrete deformable material class");
    deformableMaterial
        .def_static(
            "are_of_type", &physics_materials::DeformableMaterial::areOfType, nb::arg("context"), nb::arg("paths"),
            R"doc(Check whether paths resolve to USD Material prims with the ``OmniPhysicsDeformableMaterialAPI``.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("set_friction_coefficients", &physics_materials::DeformableMaterial::setFrictionCoefficients,
             nb::arg("static_frictions") = nb::none(), nb::arg("dynamic_frictions") = nb::none(), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set static and/or dynamic friction coefficients on the selected materials.

Args:
    static_frictions: Static friction coefficients shaped ``(N, 1)``, or ``None`` to preserve them.
    dynamic_frictions: Dynamic friction coefficients shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If both coefficient arrays are ``None``.
)doc")
        .def("get_friction_coefficients", &physics_materials::DeformableMaterial::getFrictionCoefficients,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get static and dynamic friction coefficients for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Static and dynamic friction coefficients, each shaped ``(N, 1)``.
)doc")
        .def("set_youngs_moduli", &physics_materials::DeformableMaterial::setYoungsModuli, nb::arg("youngs_moduli"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set Young's moduli (elastic stiffness) on the selected materials.

Args:
    youngs_moduli: Young's moduli shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_youngs_moduli", &physics_materials::DeformableMaterial::getYoungsModuli, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get Young's moduli (elastic stiffness) for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Young's moduli shaped ``(N, 1)``.
)doc")
        .def("set_poissons_ratios", &physics_materials::DeformableMaterial::setPoissonsRatios,
             nb::arg("poissons_ratios"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set Poisson's ratios on the selected materials.

Args:
    poissons_ratios: Poisson's ratios shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_poissons_ratios", &physics_materials::DeformableMaterial::getPoissonsRatios, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get Poisson's ratios for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Poisson's ratios shaped ``(N, 1)``.
)doc")
        .def("set_densities", &physics_materials::DeformableMaterial::setDensities, nb::arg("densities"), nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Set densities on the selected materials.

Args:
    densities: Densities shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_densities", &physics_materials::DeformableMaterial::getDensities, nb::kw_only(),
             nb::arg("indices") = nb::none(), R"doc(Get densities for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Densities shaped ``(N, 1)``.
)doc");
}

void bindSurfaceDeformableMaterial(nb::module_& m)
{
    // physics_materials/SurfaceDeformableMaterial.hpp
    nb::class_<physics_materials::SurfaceDeformableMaterial, physics_materials::DeformableMaterial>(
        m, "SurfaceDeformableMaterial", R"doc(Wrap one or more existing surface deformable material prims.

Surface deformable materials carry the ``OmniPhysicsDeformableMaterialAPI`` and
``OmniPhysicsSurfaceDeformableMaterialAPI`` schemas.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing surface deformable material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &physics_materials::SurfaceDeformableMaterial::define, nb::arg("context"),
                    nb::arg("paths"), nb::kw_only(), nb::arg("static_frictions") = nb::none(),
                    nb::arg("dynamic_frictions") = nb::none(), nb::arg("youngs_moduli") = nb::none(),
                    nb::arg("poissons_ratios") = nb::none(), nb::arg("densities") = nb::none(),
                    R"doc(Define new surface deformable material prims, optionally configure them, and wrap them.

Properties that are not given are initialized to the physics defaults.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.
    static_frictions: Optional static friction coefficients shaped ``(N, 1)``.
    dynamic_frictions: Optional dynamic friction coefficients shaped ``(N, 1)``.
    youngs_moduli: Optional Young's moduli shaped ``(N, 1)``.
    poissons_ratios: Optional Poisson's ratios shaped ``(N, 1)``.
    densities: Optional densities shaped ``(N, 1)``.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
)doc")
        .def_static("are_of_type", &physics_materials::SurfaceDeformableMaterial::areOfType, nb::arg("context"),
                    nb::arg("paths"),
                    R"doc(Check whether paths resolve to surface deformable material prims.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def("set_surface_thicknesses", &physics_materials::SurfaceDeformableMaterial::setSurfaceThicknesses,
             nb::arg("thicknesses"), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set surface thicknesses on the selected materials.

Args:
    thicknesses: Surface thicknesses in stage units shaped ``(N, 1)``.
    indices: Wrapped-material indices to modify, or ``None`` for all.
)doc")
        .def("get_surface_thicknesses", &physics_materials::SurfaceDeformableMaterial::getSurfaceThicknesses,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get surface thicknesses for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Surface thicknesses in stage units shaped ``(N, 1)``.
)doc")
        .def("set_surface_stiffnesses", &physics_materials::SurfaceDeformableMaterial::setSurfaceStiffnesses,
             nb::arg("stretch_stiffnesses") = nb::none(), nb::arg("shear_stiffnesses") = nb::none(),
             nb::arg("bend_stiffnesses") = nb::none(), nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set surface stretch, shear and/or bend stiffnesses on the selected materials.

Args:
    stretch_stiffnesses: Surface stretch stiffnesses shaped ``(N, 1)``, or ``None`` to preserve them.
    shear_stiffnesses: Surface shear stiffnesses shaped ``(N, 1)``, or ``None`` to preserve them.
    bend_stiffnesses: Surface bend stiffnesses shaped ``(N, 1)``, or ``None`` to preserve them.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If all stiffness arrays are ``None``.
)doc")
        .def("get_surface_stiffnesses", &physics_materials::SurfaceDeformableMaterial::getSurfaceStiffnesses,
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Get surface stretch, shear and bend stiffnesses for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Surface stretch, shear and bend stiffnesses, each shaped ``(N, 1)``.
)doc");
}

void bindVolumeDeformableMaterial(nb::module_& m)
{
    // physics_materials/VolumeDeformableMaterial.hpp
    nb::class_<physics_materials::VolumeDeformableMaterial, physics_materials::DeformableMaterial>(
        m, "VolumeDeformableMaterial", R"doc(Wrap one or more existing volume deformable material prims.

Volume deformable materials carry the ``OmniPhysicsDeformableMaterialAPI`` schema, without the
``OmniPhysicsSurfaceDeformableMaterialAPI`` schema.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing volume deformable material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &physics_materials::VolumeDeformableMaterial::define, nb::arg("context"),
                    nb::arg("paths"), nb::kw_only(), nb::arg("static_frictions") = nb::none(),
                    nb::arg("dynamic_frictions") = nb::none(), nb::arg("youngs_moduli") = nb::none(),
                    nb::arg("poissons_ratios") = nb::none(), nb::arg("densities") = nb::none(),
                    R"doc(Define new volume deformable material prims, optionally configure them, and wrap them.

Properties that are not given are initialized to the physics defaults.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.
    static_frictions: Optional static friction coefficients shaped ``(N, 1)``.
    dynamic_frictions: Optional dynamic friction coefficients shaped ``(N, 1)``.
    youngs_moduli: Optional Young's moduli shaped ``(N, 1)``.
    poissons_ratios: Optional Poisson's ratios shaped ``(N, 1)``.
    densities: Optional densities shaped ``(N, 1)``.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
)doc")
        .def_static("are_of_type", &physics_materials::VolumeDeformableMaterial::areOfType, nb::arg("context"),
                    nb::arg("paths"),
                    R"doc(Check whether paths resolve to volume deformable material prims.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
}

void bindVisualMaterial(nb::module_& m)
{
    // visual_materials/VisualMaterial.hpp
    auto visualMaterial = nb::class_<visual_materials::VisualMaterial, Prim>(
        m, "VisualMaterial", R"doc(Base wrapper for batched USD visual material prims.

The shader of each material is the source of its ``outputs:mdl:surface`` or ``outputs:surface`` connection, or else
its child Shader prim named ``Shader`` (or ``shader``).
)doc");
    bindings::bindAbstractDefine(visualMaterial, "the 'define' method of a concrete visual material class");
    visualMaterial
        .def_static("are_of_type", &visual_materials::VisualMaterial::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to USD Material prims with a surface shader, of any type.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def_prop_ro("shaders", &visual_materials::VisualMaterial::getShaders, nb::rv_policy::reference_internal,
                     nb::sig("def shaders(self) -> isaacsim.client.prims.Prim"),
                     "Get the surface-shader wrapper, whose lifetime is tied to this material wrapper.")
        .def("set_input_values", &visual_materials::VisualMaterial::setInputValues, nb::arg("name"), nb::arg("values"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the values of a shader input on the selected materials.

The input attribute is created on the shaders that do not have it yet. Numeric values outside the valid range of
the input are clipped, with a warning. The supported inputs are listed in the documentation of each material class.

Args:
    name: Shader input name, without the ``inputs:`` namespace (e.g. ``"diffuse_color_constant"``).
    values: Asset paths for asset inputs (a single path or one per selected material), or numeric values for other
        inputs, shaped ``(N, 1)`` for scalars or ``(N, K)`` for K-component vectors.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If the input name is not supported, or the values do not match the input type.
)doc")
        .def("get_input_values", &visual_materials::VisualMaterial::getInputValues, nb::arg("name"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the values of a shader input on the selected materials.

Args:
    name: Shader input name, without the ``inputs:`` namespace (e.g. ``"diffuse_color_constant"``).
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    Asset paths, one per selected material, for asset inputs, or numeric values shaped ``(N, 1)`` or ``(N, K)``.

Raises:
    ValueError: If the input name is not supported.
    StatusError: If the input is not authored on a selected shader (INVALID_ARGUMENT, naming the shader in
        ``details``).
)doc");
}

void bindPreviewSurfaceMaterial(nb::module_& m)
{
    // visual_materials/PreviewSurfaceMaterial.hpp
    nb::class_<visual_materials::PreviewSurfaceMaterial, visual_materials::VisualMaterial>(
        m, "PreviewSurfaceMaterial", R"doc(Wrap one or more existing USD Preview Surface material prims.

The shader inputs below are supported by
:py:meth:`~isaacsim.client.prims.materials.visual_materials.VisualMaterial.set_input_values`. Each entry gives the
input name, data type, shape, and valid range, followed by a description.

* ``diffuseColor`` (float, (N, 3), range ``[0.0, 1.0]``): Color reflected from the material surface when light hits it.
* ``emissiveColor`` (float, (N, 3), range ``[0.0, 1.0]``): Color of the light emitted by the material.
* ``specularColor`` (float, (N, 3), range ``[0.0, 1.0]``): Color of the highlights that appear on a surface when it
  reflects light.
* ``useSpecularWorkflow`` (int, (N, 1), range ``[0, 1]``): Operation mode (specular workflow: 1, metallic workflow: 0).
* ``metallic`` (float, (N, 1), range ``[0.0, 1.0]``): Metallic (1.0 for metallic surfaces and 0.0 for non-metallic
  surfaces, in between for mixed surfaces).
* ``roughness`` (float, (N, 1), range ``[0.0, 1.0]``): Roughness (specular lobe).
* ``clearcoat`` (float, (N, 1), range ``[0.0, 1.0]``): Clearcoat (second specular lobe amount).
* ``clearcoatRoughness`` (float, (N, 1), range ``[0.0, 1.0]``): Clearcoat roughness (second specular lobe roughness).
* ``opacity`` (float, (N, 1), range ``[0.0, 1.0]``): Opacity (0.0 for fully transparent, 1.0 for fully opaque, in
  between for translucent).
* ``opacityThreshold`` (float, (N, 1), range ``[0.0, 1.0]``): Opacity threshold.
* ``ior`` (float, (N, 1)): Index of refraction (IOR).
* ``normal`` (float, (N, 3), range ``[-1.0, 1.0]``): Normal vector.
* ``displacement`` (float, (N, 1)): Displacement (in the direction of the normal).

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing USD Preview Surface material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &visual_materials::PreviewSurfaceMaterial::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define one or more new USD Preview Surface material prims and wrap them.

Each material gets a child USD Preview Surface Shader prim named ``Shader``, connected to the
material's surface and displacement outputs.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
    StatusError: If the context does not support attribute connections (NOT_SUPPORTED).
)doc")
        .def_static("are_of_type", &visual_materials::PreviewSurfaceMaterial::areOfType, nb::arg("context"),
                    nb::arg("paths"),
                    R"doc(Check whether paths resolve to USD Material prims with a USD Preview Surface surface shader.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
}

void bindOmniPbrMaterial(nb::module_& m)
{
    // visual_materials/OmniPbrMaterial.hpp
    nb::class_<visual_materials::OmniPbrMaterial, visual_materials::VisualMaterial>(
        m, "OmniPbrMaterial", R"doc(Wrap one or more existing OmniPBR material prims.

The shader inputs below are supported by
:py:meth:`~isaacsim.client.prims.materials.visual_materials.VisualMaterial.set_input_values`. Each entry gives the
input name, data type, shape, and valid range, followed by a description.

* ``diffuse_color_constant`` (float, (N, 3), range ``[0.0, 1.0]``): Albedo base color.
* ``diffuse_texture`` (str, (N,)): Albedo map.
* ``albedo_desaturation`` (float, (N, 1)): Albedo map desaturation.
* ``albedo_add`` (float, (N, 1)): Adds constant value to the diffuse color.
* ``albedo_brightness`` (float, (N, 1)): Multiplier for the diffuse color.
* ``diffuse_tint`` (float, (N, 3), range ``[0.0, 1.0]``): Color tint (when enabled, this color value is multiplied over
  the final albedo color).
* ``reflection_roughness_constant`` (float, (N, 1), range ``[0.0, 1.0]``): Roughness amount (Higher values lead to more
  blurry reflections).
* ``reflection_roughness_texture_influence`` (float, (N, 1), range ``[0.0, 1.0]``): Roughness map influence (blends
  between the constant value and the lookup of the roughness texture).
* ``reflectionroughness_texture`` (str, (N,)): Roughness map.
* ``metallic_constant`` (float, (N, 1), range ``[0.0, 1.0]``): Metallic amount.
* ``metallic_texture_influence`` (float, (N, 1), range ``[0.0, 1.0]``): Metallic map influence (blends between the
  constant value and the lookup of the metallic texture).
* ``metallic_texture`` (str, (N,)): Metallic map.
* ``specular_level`` (float, (N, 1)): Specular level (intensity) of the material.
* ``enable_ORM_texture`` (bool, (N, 1)): Enable ORM texture (extracts occlusion, roughness and metallic textures from
  the RGB channels).
* ``ORM_texture`` (str, (N,)): ORM map (texture that has occlusion, roughness and metallic maps stored in the RGB
  channels).
* ``ao_to_diffuse`` (float, (N, 1), range ``[0.0, 1.0]``): AO to diffuse (amount of ambient occlusion multiplied against
  the diffuse color channel).
* ``ao_texture`` (str, (N,)): Ambient occlusion map (texture for the material).
* ``enable_emission`` (bool, (N, 1)): Enable emission (enables the emission of light from the material).
* ``emissive_color`` (float, (N, 3), range ``[0.0, 1.0]``): Emission color.
* ``emissive_color_texture`` (str, (N,)): Emission color map.
* ``emissive_mask_texture`` (str, (N,)): Emission color mask map.
* ``emissive_intensity`` (float, (N, 1)): Emission intensity.
* ``enable_opacity`` (bool, (N, 1)): Enable the use of cutout opacity.
* ``opacity_texture`` (str, (N,)): Opacity map.
* ``opacity_constant`` (float, (N, 1), range ``[0.0, 1.0]``): Opacity amount, when opacity map is not valid.
* ``enable_opacity_texture`` (bool, (N, 1)): Enable or disable the usage of the opacity texture map.
* ``opacity_mode`` (int, (N, 1)): Determines how to lookup opacity from the supplied texture.
* ``opacity_threshold`` (float, (N, 1), range ``[0.0, 1.0]``): Opacity threshold.
* ``geometry_normal_roughness_strength`` (float, (N, 1), range ``[0.0, 1.0]``): Normal map to roughness weight (enables
  and weights roughness induced by normal maps).
* ``bump_factor`` (float, (N, 1)): Normal strength.
* ``normalmap_texture`` (str, (N,)): Normal map.
* ``detail_bump_factor`` (float, (N, 1)): Detail normal strength.
* ``detail_normalmap_texture`` (str, (N,)): Detail normal map.
* ``flip_tangent_u`` (bool, (N, 1)): Flip tangent U.
* ``flip_tangent_v`` (bool, (N, 1)): Flip tangent V.
* ``project_uvw`` (bool, (N, 1)): Enable Project UVW Coordinates (UV coordinates will be generated by projecting them
  from a coordinate system).
* ``world_or_object`` (bool, (N, 1)): Enable world space (when enabled, uses world space for projection, otherwise
  object space is used).
* ``uv_space_index`` (int, (N, 1), range ``[0, 3]``): UV space index.
* ``texture_translate`` (float, (N, 2)): Controls position of texture.
* ``texture_rotate`` (float, (N, 1)): Rotates angle of texture (in degrees).
* ``texture_scale`` (float, (N, 2)): Controls the repetition of the texture.
* ``detail_texture_translate`` (float, (N, 2)): Controls the position of the detail texture.
* ``detail_texture_rotate`` (float, (N, 1)): Rotates angle of the detail texture (in degrees).
* ``detail_texture_scale`` (float, (N, 2)): Controls the repetition of the detail texture.
* ``round_edges_radius`` (float, (N, 1)): Influence radius around the edges (in meters).
* ``round_edges_roundness`` (float, (N, 1), range ``[0.0, 1.0]``): Determines how round the edge will look.
* ``round_edges_across_materials`` (bool, (N, 1)): Round edge across materials.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing OmniPBR material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &visual_materials::OmniPbrMaterial::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define one or more new OmniPBR material prims and wrap them.

Each material gets a child OmniPBR MDL Shader prim named ``Shader``, connected to the material's MDL
surface, volume and displacement outputs.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
    StatusError: If the context does not support attribute connections (NOT_SUPPORTED).
)doc")
        .def_static("are_of_type", &visual_materials::OmniPbrMaterial::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to USD Material prims with a OmniPBR surface shader.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
}

void bindOmniGlassMaterial(nb::module_& m)
{
    // visual_materials/OmniGlassMaterial.hpp
    nb::class_<visual_materials::OmniGlassMaterial, visual_materials::VisualMaterial>(
        m, "OmniGlassMaterial", R"doc(Wrap one or more existing OmniGlass material prims.

The shader inputs below are supported by
:py:meth:`~isaacsim.client.prims.materials.visual_materials.VisualMaterial.set_input_values`. Each entry gives the
input name, data type, shape, and valid range, followed by a description.

* ``glass_color`` (float, (N, 3), range ``[0.0, 1.0]``): Color of the glass.
* ``glass_color_texture`` (str, (N,)): Texture to be used for the glass color.
* ``depth`` (float, (N, 1), range ``[0.0, 1000.0]``): Volume absorption scale (control how much light is absorbed
  through the surface).
* ``frosting_roughness`` (float, (N, 1), range ``[0.0, 1.0]``): Roughness of the glass material.
* ``roughness_texture_influence`` (float, (N, 1), range ``[0.0, 1.0]``): Influence of the roughness texture on the glass
  material.
* ``roughness_texture`` (str, (N,)): Roughness texture.
* ``glass_ior`` (float, (N, 1)): Glass Index of refraction (IOR).
* ``thin_walled`` (bool, (N, 1)): Whether the glass is thin-walled (when enabled, the material is considered
  thin-walled).
* ``reflection_color_texture`` (str, (N,)): Reflection color texture.
* ``reflection_color`` (float, (N, 3), range ``[0.0, 1.0]``): Reflection color.
* ``normal_map_texture`` (str, (N,)): Normal map texture.
* ``normal_map_strength`` (float, (N, 1)): Strength of the normal map.
* ``geometry_normal_roughness_strength`` (float, (N, 1), range ``[0.0, 1.0]``): Normal map to roughness weight (enables
  and weights roughness induced by normal maps).
* ``flip_tangent_u`` (bool, (N, 1)): Flip tangent U.
* ``flip_tangent_v`` (bool, (N, 1)): Flip tangent V.
* ``enable_opacity`` (bool, (N, 1)): Enable the use of cutout opacity.
* ``cutout_opacity`` (float, (N, 1), range ``[0.0, 1.0]``): Opacity value, when opacity map is not valid.
* ``cutout_opacity_texture`` (str, (N,)): Opacity map.
* ``cutout_opacity_mono_source`` (int, (N, 1)): Determines how to lookup opacity from the supplied texture.
* ``opacity_threshold`` (float, (N, 1), range ``[0.0, 1.0]``): Opacity threshold.
* ``project_uvw`` (bool, (N, 1)): Enable Project UVW Coordinates (UV coordinates will be generated by projecting them
  from a coordinate system).
* ``world_or_object`` (bool, (N, 1)): Enable world space (when enabled, uses world space for projection, otherwise
  object space is used).
* ``uv_space_index`` (int, (N, 1), range ``[0, 3]``): UV space index.
* ``texture_translate`` (float, (N, 2)): Controls position of texture.
* ``texture_rotate`` (float, (N, 1)): Rotates angle of texture (in degrees).
* ``texture_scale`` (float, (N, 2)): Controls the repetition of the texture.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing OmniGlass material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &visual_materials::OmniGlassMaterial::define, nb::arg("context"), nb::arg("paths"),
                    R"doc(Define one or more new OmniGlass material prims and wrap them.

Each material gets a child OmniGlass MDL Shader prim named ``Shader``, connected to the material's
MDL surface, volume and displacement outputs.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
    StatusError: If the context does not support attribute connections (NOT_SUPPORTED).
)doc")
        .def_static("are_of_type", &visual_materials::OmniGlassMaterial::areOfType, nb::arg("context"), nb::arg("paths"),
                    R"doc(Check whether paths resolve to USD Material prims with a OmniGlass surface shader.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc");
}

void bindNonVisualMaterial(nb::module_& m)
{
    // NonVisualMaterial.hpp
    nb::class_<non_visual_materials::NonVisualMaterial, Prim>(
        m, "NonVisualMaterial",
        R"doc(Wrap one or more existing USD Material prims with SimReady non-visual (sensor) material semantics.

The semantics follow the SimReady non-visual materials specification: ``base`` and ``coating`` are single tokens
(``omni:simready:nonvisual:base`` and ``omni:simready:nonvisual:coating``), while ``attributes`` is a token array
(``omni:simready:nonvisual:attributes``). The base material is required, while the coatings and attributes are
optional. A non-visual material defines no surface shader: the semantics can also be authored on a visual material to
create a single material with both visual and non-visual properties.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Raises:
    RuntimeError: If a path does not resolve to an existing USD Material prim.
)doc")
        .def(nb::init<std::shared_ptr<interfaces::IContext>, const interfaces::Paths&>(), nb::arg("context"),
             nb::arg("paths"))
        .def_static("define", &non_visual_materials::NonVisualMaterial::define, nb::arg("context"), nb::arg("paths"),
                    nb::kw_only(), nb::arg("bases") = nb::none(), nb::arg("coatings") = nb::none(),
                    nb::arg("attributes") = nb::none(),
                    R"doc(Define one or more new non-visual material prims, optionally configure them, and wrap them.

Semantics that are not given are initialized to ``"none"``.

Args:
    context: Simulation context.
    paths: USD prim path or paths. The prims must not exist.
    bases: Optional base material, or one per material.
    coatings: Optional coating, or one per material.
    attributes: Optional attributes: a single attribute or a list of attributes shared by all materials, or a list
        of attribute lists, one per material.

Returns:
    A wrapper over the defined materials.

Raises:
    RuntimeError: If a path already exists or is invalid.
    ValueError: If a base, coating or attribute is not supported.
)doc")
        .def_static("are_of_type", &non_visual_materials::NonVisualMaterial::areOfType, nb::arg("context"),
                    nb::arg("paths"),
                    R"doc(Check whether paths resolve to non-visual material prims.

A prim matches when it is a USD Material with an authored ``omni:simready:nonvisual:base``, the semantics that the
SimReady non-visual materials specification requires.

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Boolean flags shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def_static("encode_material_ids", &non_visual_materials::NonVisualMaterial::encodeMaterialIds,
                    nb::arg("context"), nb::arg("paths"),
                    R"doc(Encode the non-visual material semantics of the prims at the given paths into material IDs.

Each ID packs the base (bits 0-7), the coating (bits 8-10) and the attribute flags (bits 11-15). Missing or
unsupported semantics are encoded as ``"none"`` (0).

Args:
    context: Simulation context.
    paths: USD prim path or paths, optionally containing regular expressions.

Returns:
    Material IDs (dtype uint16) shaped ``(N, 1)``, allocated on the CPU.

Raises:
    RuntimeError: If a path does not resolve to an existing prim.
)doc")
        .def_static("decode_material_ids", &non_visual_materials::NonVisualMaterial::decodeMaterialIds, nb::arg("ids"),
                    R"doc(Decode material IDs into non-visual material semantics.

Args:
    ids: Material IDs shaped ``(N, 1)``.

Returns:
    One ``(base, coating, attributes)`` tuple per ID. Unknown values decode as ``"none"``.

Raises:
    ValueError: If an ID is outside the unsigned 16-bit integer range.
)doc")
        .def("set_bases", &non_visual_materials::NonVisualMaterial::setBases, nb::arg("bases"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the base materials of the selected materials.

Args:
    bases: Base material, or one per selected material.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If a base is not supported, or the number of bases is neither 1 nor the number of selected
        materials.
)doc")
        .def("get_bases", &non_visual_materials::NonVisualMaterial::getBases, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the base materials for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    One base material per selected material, ``"none"`` where it is not authored.
)doc")
        .def("set_coatings", &non_visual_materials::NonVisualMaterial::setCoatings, nb::arg("coatings"), nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Set the coatings of the selected materials.

Args:
    coatings: Coating, or one per selected material.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If a coating is not supported, or the number of coatings is neither 1 nor the number of selected
        materials.
)doc")
        .def("get_coatings", &non_visual_materials::NonVisualMaterial::getCoatings, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the coatings for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    One coating per selected material, ``"none"`` where it is not authored.
)doc")
        .def("set_attributes", &non_visual_materials::NonVisualMaterial::setAttributes, nb::arg("attributes"),
             nb::kw_only(), nb::arg("indices") = nb::none(),
             R"doc(Set the attributes of the selected materials.

Args:
    attributes: A single attribute or a list of attributes shared by all selected materials, or a list of attribute
        lists, one per selected material.
    indices: Wrapped-material indices to modify, or ``None`` for all.

Raises:
    ValueError: If an attribute is not supported.
)doc")
        .def("get_attributes", &non_visual_materials::NonVisualMaterial::getAttributes, nb::kw_only(),
             nb::arg("indices") = nb::none(),
             R"doc(Get the attribute lists for the selected materials.

Args:
    indices: Wrapped-material indices to query, or ``None`` for all.

Returns:
    One attribute list per selected material, ``["none"]`` where none is authored.
)doc");
}

} // namespace

void bindMaterials(nb::module_& m)
{
    bindPhysicsMaterial(m);
    bindRigidBodyMaterial(m);
    bindDeformableMaterial(m);
    bindSurfaceDeformableMaterial(m);
    bindVolumeDeformableMaterial(m);
    bindVisualMaterial(m);
    bindPreviewSurfaceMaterial(m);
    bindOmniPbrMaterial(m);
    bindOmniGlassMaterial(m);
    bindNonVisualMaterial(m);
}
