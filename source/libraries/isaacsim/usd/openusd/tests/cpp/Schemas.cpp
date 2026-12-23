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

#include <doctest/doctest.h>
#include <isaacsim/usd/openusd/Schemas.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <pxr/base/tf/errorMark.h>
#include <pxr/base/tf/token.h>
#include <pxr/base/tf/type.h>
#include <pxr/pxr.h>
#include <pxr/usd/usd/schemaRegistry.h>

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

using namespace isaacsim::usd::openusd;

TEST_SUITE("Schemas")
{

    TEST_CASE("Newton schemas")
    {
        SUBCASE("Check if schemas are registered")
        {
            // Core scene APIs
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonSceneAPI")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonXpbdSceneAPI")).IsUnknown());

            // Body / collision APIs
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonMassAPI")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonCollisionAPI")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonMaterialAPI")).IsUnknown());

            // Joint / articulation APIs
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonArticulationRootAPI"))
                    .IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonJointAPI")).IsUnknown());

            // Actuator (concrete typed schema) and control APIs
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonActuator")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonPDControlAPI")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("NewtonPIDControlAPI")).IsUnknown());
        }

        SUBCASE("Apply API")
        {
            const int64_t stageId = createStage();
            REQUIRE(isStageValid(stageId));

            definePrim(stageId, "/World");

            std::vector<std::string> schemas;
            schemas = getAppliedSchemas(stageId, "/World");
            CHECK_EQ(schemas, std::vector<std::string>{});
            CHECK_UNARY(applyApi(stageId, "/World", "NewtonSceneAPI"));
            schemas = getAppliedSchemas(stageId, "/World");
            CHECK_EQ(schemas, std::vector<std::string>{ "NewtonSceneAPI" });

            closeStage(stageId);
        }
    }

    TEST_CASE("PhysX schemas")
    {
        SUBCASE("Check if PhysxSchema APIs are registered")
        {
            // Scene-level physics config
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("PhysxSceneAPI")).IsUnknown());

            // Rigid body simulation
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("PhysxRigidBodyAPI")).IsUnknown());

            // Articulations (robot joints)
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("PhysxArticulationAPI")).IsUnknown());

            // Collision and joint APIs
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("PhysxCollisionAPI")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("PhysxJointAPI")).IsUnknown());
        }

        SUBCASE("Check if OmniUsdPhysicsDeformableSchema APIs are registered")
        {
            // Generic body and deformable body APIs
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("OmniPhysicsBodyAPI")).IsUnknown());
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("OmniPhysicsDeformableBodyAPI"))
                    .IsUnknown());

            // Simulation APIs
            CHECK_UNARY_FALSE(PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(
                                  PXR_NS::TfToken("OmniPhysicsVolumeDeformableSimAPI"))
                                  .IsUnknown());
            CHECK_UNARY_FALSE(PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(
                                  PXR_NS::TfToken("OmniPhysicsSurfaceDeformableSimAPI"))
                                  .IsUnknown());

            // Attachment (concrete typed schema)
            CHECK_UNARY_FALSE(
                PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("OmniPhysicsAttachment")).IsUnknown());
        }

        SUBCASE("Apply PhysxRigidBodyAPI")
        {
            const int64_t stageId = createStage();
            REQUIRE(isStageValid(stageId));

            definePrim(stageId, "/World");

            std::vector<std::string> schemas;
            schemas = getAppliedSchemas(stageId, "/World");
            CHECK_EQ(schemas, std::vector<std::string>{});
            CHECK_UNARY(applyApi(stageId, "/World", "PhysxRigidBodyAPI"));
            schemas = getAppliedSchemas(stageId, "/World");
            CHECK_EQ(schemas, std::vector<std::string>{ "PhysxRigidBodyAPI" });

            closeStage(stageId);
        }

        SUBCASE("Apply OmniPhysicsBodyAPI")
        {
            const int64_t stageId = createStage();
            REQUIRE(isStageValid(stageId));

            definePrim(stageId, "/World");

            std::vector<std::string> schemas;
            schemas = getAppliedSchemas(stageId, "/World");
            CHECK_EQ(schemas, std::vector<std::string>{});
            CHECK_UNARY(applyApi(stageId, "/World", "OmniPhysicsBodyAPI"));
            schemas = getAppliedSchemas(stageId, "/World");
            CHECK_EQ(schemas, std::vector<std::string>{ "OmniPhysicsBodyAPI" });

            closeStage(stageId);
        }
    }
}

TEST_CASE("Schema attribute inspection")
{
    auto attributes = getSchemaAttributes("Camera", { "MotionAPI" });
    auto focalLength = std::find_if(
        attributes.begin(), attributes.end(), [](const auto& attribute) { return attribute.name == "focalLength"; });
    REQUIRE(focalLength != attributes.end());
    CHECK(focalLength->typeName == "float");
    REQUIRE(focalLength->fallback.has_value());
    CHECK(std::get<isaacsim::common::array::Array>(*focalLength->fallback).flatten().get<std::vector<float>>()[0] ==
          50.0f);
    CHECK(std::any_of(attributes.begin(), attributes.end(),
                      [](const auto& attribute) { return attribute.name == "motion:blurScale"; }));
    auto clippingPlanes = std::find_if(
        attributes.begin(), attributes.end(), [](const auto& attribute) { return attribute.name == "clippingPlanes"; });
    REQUIRE(clippingPlanes != attributes.end());
    REQUIRE(clippingPlanes->fallback.has_value());
    CHECK(std::get<isaacsim::common::array::Array>(*clippingPlanes->fallback).shape().shape() ==
          std::vector<int64_t>{ 0, 4 });
    CHECK_THROWS_AS(getSchemaAttributes("MissingSchema"), std::invalid_argument);
    CHECK_THROWS_AS(getSchemaAttributes("Camera", { "Camera" }), std::invalid_argument);
    CHECK_THROWS_AS(getSchemaAttributes("Camera", { "CollectionAPI" }), std::invalid_argument);
    CHECK_NOTHROW(getSchemaAttributes("Xform", { "CollectionAPI:objects" }));
}

TEST_CASE("Declared attribute types list every schema's type, and a template matches whole instance segments")
{
    using Types = std::vector<std::string>;
    // A concrete schema's and an applied schema's declarations of one name, each type once.
    CHECK_EQ(getDeclaredAttributeTypes("radius"), Types{ "double", "float" });
    CHECK_EQ(getDeclaredAttributeTypes("clippingPlanes"), Types{ "float4_array" });
    // A multiple-apply template: one or more instance segments, none empty.
    CHECK_EQ(getDeclaredAttributeTypes("drive:a:physics:stiffness"), Types{ "float" });
    CHECK_EQ(getDeclaredAttributeTypes("drive:a:b:physics:stiffness"), Types{ "float" });
    CHECK_UNARY(getDeclaredAttributeTypes("drive::physics:stiffness").empty());
    CHECK_UNARY(getDeclaredAttributeTypes("drive:a::b:physics:stiffness").empty());
    CHECK_UNARY(getDeclaredAttributeTypes("drive::a:physics:stiffness").empty());
    CHECK_UNARY(getDeclaredAttributeTypes("drive:a:physics:stiffness:").empty());
    // A name no schema declares.
    CHECK_UNARY(getDeclaredAttributeTypes("custom:value").empty());
}

TEST_CASE("Registered API applicability can be checked before authoring")
{
    CHECK(canApplyApiSchema("Camera", "MotionAPI"));
    CHECK(canApplyApiSchema("Xform", "CollectionAPI:objects"));
    CHECK_FALSE(canApplyApiSchema("Camera", "ParticleFieldKernelConstantSurfletAPI"));
    CHECK_THROWS_AS(canApplyApiSchema("MissingSchema", "MotionAPI"), std::invalid_argument);
    CHECK_THROWS_AS(canApplyApiSchema("Camera", "Camera"), std::invalid_argument);
    CHECK_THROWS_AS(canApplyApiSchema("Camera", "CollectionAPI"), std::invalid_argument);
}

TEST_CASE("Bundled OVRTX schemas register independently of the renderer")
{
    const int64_t stage = createStage();
    REQUIRE(isStageValid(stage));
    for (const auto* name :
         { "OmniSensorAPI", "OmniLensDistortionOpenCvPinholeAPI", "OmniFiniteDomeLightAPI", "OmniLightShapingAPI",
           "PhotometricDomeLightAPI", "OmniProjectorAPI", "OmniRuntimeTexture", "OmniNuRecFieldAsset",
           "OmniPlaybackAPI", "SemanticsAPI", "OmniRtxSettingsRtAPI_1", "ParticleField" })
    {
        CAPTURE(name);
        CHECK_FALSE(PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken(name)).IsUnknown());
    }
    const auto attributes = getSchemaAttributes("DomeLight", { "OmniFiniteDomeLightAPI", "PhotometricDomeLightAPI" });
    const auto radius = std::find_if(attributes.begin(), attributes.end(),
                                     [](const auto& attribute) { return attribute.name == "omni:rtx:domeLight:radius"; });
    REQUIRE(radius != attributes.end());
    REQUIRE(radius->fallback.has_value());
    CHECK(std::get<isaacsim::common::array::Array>(*radius->fallback).flatten().get<std::vector<float>>() ==
          std::vector<float>{ 100 });
    CHECK(canApplyApiSchema("Camera", "OmniLensDistortionOpenCvPinholeAPI"));
    closeStage(stage);
}

TEST_CASE("Bundled schemas preserve host OpenUSD ParticleField definitions")
{
    PXR_NS::TfErrorMark errors;
    const int64_t stage = createStage();
    REQUIRE(isStageValid(stage));
    CHECK(PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("ParticleField")).GetTypeName() ==
          "UsdVolParticleField");
    CHECK(PXR_NS::UsdSchemaRegistry::GetTypeFromSchemaTypeName(PXR_NS::TfToken("ParticleField3DGaussianSplat"))
              .GetTypeName() == "UsdVolParticleField3DGaussianSplat");
    definePrim(stage, "/Particles", "ParticleField3DGaussianSplat");
    CHECK(hasApi(stage, "/Particles", "ParticleFieldKernelGaussianEllipsoidAPI"));
    const auto degree = getPrimAttributeValues(stage, { "/Particles" }, "radiance:sphericalHarmonicsDegree");
    CHECK(std::get<isaacsim::common::array::Array>(degree).flatten().get<std::vector<int32_t>>() ==
          std::vector<int32_t>{ 3 });
    CHECK(errors.IsClean());
    closeStage(stage);
}
