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

#include "TestContext.hpp"

#include <doctest/doctest.h>
#include <isaacsim/client/prims/materials/non_visual_materials/NonVisualMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/DeformableMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/PhysicsMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/RigidBodyMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/SurfaceDeformableMaterial.hpp>
#include <isaacsim/client/prims/materials/physics_materials/VolumeDeformableMaterial.hpp>
#include <isaacsim/client/prims/materials/visual_materials/OmniGlassMaterial.hpp>
#include <isaacsim/client/prims/materials/visual_materials/OmniPbrMaterial.hpp>
#include <isaacsim/client/prims/materials/visual_materials/PreviewSurfaceMaterial.hpp>
#include <isaacsim/client/prims/materials/visual_materials/VisualMaterial.hpp>
#include <isaacsim/client/stage/Stage.hpp>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IContext.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

using namespace isaacsim::client::prims::materials;

namespace
{

const std::vector<std::string> g_kPaths{ "/World/A", "/World/B" };

std::vector<bool> getFlags(const array::Array& flags)
{
    return flags.flatten().get<std::vector<bool>>();
}

std::vector<float> getValues(const array::Array& values)
{
    return values.flatten().get<std::vector<float>>();
}

std::vector<std::vector<std::string>> getConnections(const std::shared_ptr<interfaces::IContext>& context,
                                                     const std::vector<std::string>& paths,
                                                     const std::string& attribute)
{
    auto& prim = dynamic_cast<interfaces::IPrim&>(*context);
    return prim.getPrimAttributeConnections(paths, attribute).getValue();
}

} // namespace

TEST_SUITE("Materials")
{
    TEST_CASE("RigidBodyMaterial")
    {
        const auto context = test::makeTestContext();
        isaacsim::client::stage::Stage(context).definePrim("/World/Plain", "Material");

        auto materials = physics_materials::RigidBodyMaterial::define(
            context, g_kPaths, /*staticFrictions=*/array::Array(0.5f), /*dynamicFrictions=*/std::nullopt,
            /*restitutions=*/array::Array(std::vector<float>{ 0.1f, 0.2f }));
        // The plain material is defined first, so it is resolved first.
        CHECK_EQ(getFlags(physics_materials::RigidBodyMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ false, true, true });
        CHECK_EQ(getFlags(physics_materials::PhysicsMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ false, true, true });
        CHECK_EQ(getValues(std::get<0>(materials.getFrictionCoefficients())), std::vector<float>{ 0.5f, 0.5f });
        CHECK_EQ(getValues(materials.getRestitutionCoefficients()), std::vector<float>{ 0.1f, 0.2f });

        materials.setCombineModes(/*frictions=*/std::string("max"), /*restitutions=*/std::nullopt,
                                  /*dampings=*/std::vector<std::string>{ "min", "multiply" });
        const auto [frictions, restitutions, dampings] = materials.getCombineModes();
        CHECK_EQ(frictions, std::vector<std::string>{ "max", "max" });
        CHECK_EQ(dampings, std::vector<std::string>{ "min", "multiply" });
        CHECK_THROWS_AS(materials.setCombineModes(std::string("invalid")), std::invalid_argument);
        CHECK_THROWS_AS(materials.setCombineModes(), std::invalid_argument);
        CHECK_THROWS_AS(materials.setFrictionCoefficients(), std::invalid_argument);

        // A plain material gets the API schemas on first access.
        physics_materials::RigidBodyMaterial plain(context, "/World/Plain");
        plain.setDensities(array::Array(1000.0f));
        CHECK_EQ(getValues(plain.getDensities()), std::vector<float>{ 1000.0f });
        CHECK_EQ(getFlags(physics_materials::RigidBodyMaterial::areOfType(context, "/World/Plain")),
                 std::vector<bool>{ true });

        isaacsim::client::stage::Stage(context).definePrim("/World/Xform", "Xform");
        CHECK_THROWS_AS(physics_materials::RigidBodyMaterial(context, "/World/Xform"), std::runtime_error);
    }

    TEST_CASE("SurfaceDeformableMaterial | VolumeDeformableMaterial")
    {
        const auto context = test::makeTestContext();

        auto surfaces = physics_materials::SurfaceDeformableMaterial::define(
            context, "/World/Surface", /*staticFrictions=*/std::nullopt, /*dynamicFrictions=*/std::nullopt,
            /*youngsModuli=*/array::Array(1.0e6f));
        auto volumes = physics_materials::VolumeDeformableMaterial::define(context, "/World/Volume");
        // Defaults are authored for the properties that are not given.
        CHECK_EQ(getValues(std::get<0>(surfaces.getFrictionCoefficients())), std::vector<float>{ 0.5f });
        CHECK_EQ(getValues(surfaces.getYoungsModuli()), std::vector<float>{ 1.0e6f });
        CHECK_EQ(getValues(volumes.getPoissonsRatios()), std::vector<float>{ 0.45f });

        surfaces.setSurfaceStiffnesses(/*stretchStiffnesses=*/std::nullopt, /*shearStiffnesses=*/array::Array(2.0f));
        CHECK_EQ(getValues(std::get<1>(surfaces.getSurfaceStiffnesses())), std::vector<float>{ 2.0f });
        CHECK_THROWS_AS(surfaces.setSurfaceStiffnesses(), std::invalid_argument);

        CHECK_EQ(getFlags(physics_materials::SurfaceDeformableMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ true, false });
        CHECK_EQ(getFlags(physics_materials::VolumeDeformableMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ false, true });
        CHECK_EQ(getFlags(physics_materials::DeformableMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ true, true });
        CHECK_THROWS_AS(physics_materials::SurfaceDeformableMaterial(context, "/World/Volume"), std::runtime_error);
        CHECK_THROWS_AS(physics_materials::VolumeDeformableMaterial(context, "/World/Surface"), std::runtime_error);
    }

    TEST_CASE("PreviewSurfaceMaterial")
    {
        const auto context = test::makeTestContext();

        auto materials = visual_materials::PreviewSurfaceMaterial::define(context, g_kPaths);
        CHECK_EQ(materials.getShaders().paths(), std::vector<std::string>{ "/World/A/Shader", "/World/B/Shader" });
        CHECK_EQ(getConnections(context, g_kPaths, "outputs:surface"),
                 std::vector<std::vector<std::string>>{ { "/World/A/Shader.outputs:surface" },
                                                        { "/World/B/Shader.outputs:surface" } });

        materials.setInputValues("diffuseColor", array::Array(std::vector<float>{ 0.0f, 2.0f, 0.5f }));
        // Values outside the valid range are clipped.
        CHECK_EQ(getValues(std::get<array::Array>(materials.getInputValues("diffuseColor"))),
                 std::vector<float>{ 0.0f, 1.0f, 0.5f, 0.0f, 1.0f, 0.5f });
        CHECK_THROWS_AS(materials.setInputValues("invalid", array::Array(1.0f)), std::invalid_argument);
        CHECK_THROWS_AS(materials.setInputValues("metallic", std::string("texture.png")), std::invalid_argument);

        // Wrapping existing materials finds the connected shaders.
        CHECK_EQ(visual_materials::PreviewSurfaceMaterial(context, "/World/.*").getShaders().paths(),
                 materials.getShaders().paths());
        CHECK_EQ(getFlags(visual_materials::PreviewSurfaceMaterial::areOfType(context, g_kPaths)),
                 std::vector<bool>{ true, true });
        CHECK_EQ(getFlags(visual_materials::OmniPbrMaterial::areOfType(context, g_kPaths)),
                 std::vector<bool>{ false, false });
        CHECK_THROWS_AS(visual_materials::OmniPbrMaterial(context, g_kPaths), std::runtime_error);
    }

    TEST_CASE("OmniPbrMaterial | OmniGlassMaterial")
    {
        const auto context = test::makeTestContext();

        auto pbr = visual_materials::OmniPbrMaterial::define(context, "/World/Pbr");
        auto glass = visual_materials::OmniGlassMaterial::define(context, "/World/Glass");
        for (const char* output : { "outputs:mdl:surface", "outputs:mdl:volume", "outputs:mdl:displacement" })
        {
            CHECK_EQ(getConnections(context, { "/World/Pbr" }, output),
                     std::vector<std::vector<std::string>>{ { "/World/Pbr/Shader.outputs:out" } });
        }

        pbr.setInputValues("diffuse_texture", std::string("textures/albedo.png"));
        CHECK_EQ(std::get<std::vector<std::string>>(pbr.getInputValues("diffuse_texture")),
                 std::vector<std::string>{ "textures/albedo.png" });
        glass.setInputValues("thin_walled", array::Array(true));
        CHECK_EQ(getFlags(std::get<array::Array>(glass.getInputValues("thin_walled"))), std::vector<bool>{ true });

        CHECK_EQ(getFlags(visual_materials::OmniPbrMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ true, false });
        CHECK_EQ(getFlags(visual_materials::OmniGlassMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ false, true });
        CHECK_EQ(getFlags(visual_materials::VisualMaterial::areOfType(context, "/World/.*")),
                 std::vector<bool>{ true, true });
    }

    TEST_CASE("Visual materials (ovstage)")
    {
        const auto context = test::makeTestContext(test::Backend::eOvStage);
        CHECK_EQ(test::getThrownCode([&]() { visual_materials::OmniPbrMaterial::define(context, "/World/Pbr"); }),
                 interfaces::StatusCode::eNotSupported);
        CHECK_EQ(
            test::getThrownCode([&]() { visual_materials::PreviewSurfaceMaterial::define(context, "/World/Preview"); }),
            interfaces::StatusCode::eNotSupported);
    }

    TEST_CASE("NonVisualMaterial")
    {
        const auto context = test::makeTestContext();

        auto materials = non_visual_materials::NonVisualMaterial::define(
            context, g_kPaths, /*bases=*/std::string("aluminum"),
            /*coatings=*/std::vector<std::string>{ "paint", "none" },
            /*attributes=*/std::vector<std::string>{ "emissive", "single_sided" });
        CHECK_EQ(materials.getBases(), std::vector<std::string>{ "aluminum", "aluminum" });
        CHECK_EQ(materials.getCoatings(), std::vector<std::string>{ "paint", "none" });
        CHECK_EQ(materials.getAttributes(),
                 std::vector<std::vector<std::string>>(2, std::vector<std::string>{ "emissive", "single_sided" }));
        CHECK_THROWS_AS(materials.setBases(std::string("invalid")), std::invalid_argument);

        const array::Array ids = non_visual_materials::NonVisualMaterial::encodeMaterialIds(context, g_kPaths);
        // aluminum (1) + paint (1 << 8) + emissive | single_sided (5 << 11)
        CHECK_EQ(ids.flatten().get<std::vector<uint16_t>>(), std::vector<uint16_t>{ 10497, 10241 });
        const auto decoded = non_visual_materials::NonVisualMaterial::decodeMaterialIds(ids);
        CHECK_EQ(decoded[0], std::make_tuple(std::string("aluminum"), std::string("paint"),
                                             std::vector<std::string>{ "emissive", "single_sided" }));
        CHECK_THROWS_AS(non_visual_materials::NonVisualMaterial::decodeMaterialIds(array::Array(int64_t{ 70000 })),
                        std::invalid_argument);

        // Missing semantics read and encode as "none".
        isaacsim::client::stage::Stage(context).definePrim("/World/Plain", "Material");
        non_visual_materials::NonVisualMaterial plain(context, "/World/Plain");
        CHECK_EQ(plain.getBases(), std::vector<std::string>{ "none" });
        CHECK_EQ(plain.getAttributes(), std::vector<std::vector<std::string>>{ { "none" } });
        CHECK_EQ(non_visual_materials::NonVisualMaterial::encodeMaterialIds(context, "/World/Plain")
                     .flatten()
                     .get<std::vector<uint16_t>>(),
                 std::vector<uint16_t>{ 0 });
    }
}
