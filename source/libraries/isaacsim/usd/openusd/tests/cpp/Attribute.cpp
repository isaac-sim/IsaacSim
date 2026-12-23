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
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/usd/openusd/Usd.hpp>
#include <pxr/base/plug/registry.h>
#include <pxr/pxr.h>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace isaacsim::usd::openusd;
namespace array = isaacsim::common::array;

namespace
{

using Paths = std::vector<std::string>;

/// Prims whose `points`, `samples` and `value` differ in shape or kind from one prim to another, and whose `precise`
/// differs in element type only.
constexpr const char* g_kUnevenStage = R"usd(#usda 1.0
def Mesh "A" {
    point3f[] points = [(1, 2, 3), (4, 5, 6), (7, 8, 9)]
    int[] samples = [1, 2, 3]
}
def Mesh "B" {
    point3f[] points = [(10, 11, 12), (13, 14, 15)]
    int[] samples = [4, 5]
}
def Mesh "C" {
    point3f[] points = [(16, 17, 18), (19, 20, 21)]
}
def Points "P" {
    point3f[] points = [(22, 23, 24), (25, 26, 27)]
    int[] samples = [6, 7]
}
def Mesh "One" {
    point3f[] points = [(28, 29, 30)]
    int[] samples = [8]
}
def Mesh "Empty" {
    point3f[] points = []
    int[] samples = []
}
def Mesh "AlsoEmpty" {
    point3f[] points = []
}
def Xform "Scalar" {
    float value = 1
}
def Xform "Vector" {
    float3 value = (1, 2, 3)
}
def Xform "Text" {
    string value = "x"
}
def Xform "Tokens" {
    token[] value = ["x"]
}
def Xform "Single" {
    float3 precise = (1, 2, 3)
}
def Xform "Double" {
    double3 precise = (4, 5, 6)
}
)usd";

/// Check that @p read refuses its rows as incompatible, naming @p attribute and describing them as @p values.
template <class Read>
void checkRefused(const Read& read, const std::string& attribute, const std::string& values)
{
    try
    {
        read();
        FAIL_CHECK("A read of values of different shapes or kinds must fail");
    }
    catch (const isaacsim::common::interfaces::StatusError& error)
    {
        CHECK(isaacsim::common::interfaces::details::isIncompatibleRows(error.getStatus()));
        CHECK(std::get<std::string>(error.getStatus().details.at("attribute")) == attribute);
        CHECK(error.getStatus().message.find("The values of " + values + " at ") != std::string::npos);
    }
}

} // namespace

TEST_SUITE("Attribute")
{

    TEST_CASE("createPrimAttribute | removePrimAttribute")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/A", "Xform");

        SUBCASE("createPrimAttribute")
        {
            CHECK_UNARY(createPrimAttribute(stageId, "/World/A", "attr1", "float"));
            // Create attribute again, should be idempotent
            CHECK_UNARY(createPrimAttribute(stageId, "/World/A", "attr1", "float"));
            // Type conflict
            CHECK_THROWS_AS(createPrimAttribute(stageId, "/World/A", "attr1", "double"), std::invalid_argument);
            // Unknown type name
            CHECK_THROWS_AS(createPrimAttribute(stageId, "/World/A", "attr1", "nonExistentType"), std::invalid_argument);
        }

        SUBCASE("removePrimAttribute")
        {
            createPrimAttribute(stageId, "/World/A", "attr2", "float");
            CHECK_UNARY(removePrimAttribute(stageId, "/World/A", "attr2"));
            // Attribute is gone after removal (non-existent attribute)
            CHECK_THROWS_AS(
                removePrimAttribute(stageId, "/World/A", "attr2"), isaacsim::common::exceptions::AttributeNameError);
        }

        SUBCASE("Invalid prim path")
        {
            CHECK_THROWS_AS(createPrimAttribute(stageId, "/NonExistent", "attr3", "float"),
                            isaacsim::common::exceptions::PrimPathError);
            CHECK_THROWS_AS(
                removePrimAttribute(stageId, "/NonExistent", "attr3"), isaacsim::common::exceptions::PrimPathError);
        }

        closeStage(stageId);
    }

    TEST_CASE("getPrimPropertyMetadata | setPrimPropertyMetadata")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/Mesh", "Mesh");
        createPrimAttribute(stageId, "/World/Mesh", "normals", "normal3f[]");
        createPrimAttribute(stageId, "/World/Mesh", "elements", "int[]");
        setPrimRelationshipTargets(stageId, "/World/Mesh", "material:binding", { "/World/Material" });
        using Strings = std::vector<std::string>;
        const auto read = [stageId](const std::string& property, const std::string& key)
        { return getPrimPropertyMetadata(stageId, { "/World/Mesh" }, property, key); };

        SUBCASE("Token-valued attribute metadata round-trips as a token")
        {
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "" });
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/World/Mesh" }, "normals", "interpolation", Strings{ "faceVarying" }));
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "faceVarying" });
            CHECK_NE(exportStageToString(stageId).find("interpolation = \"faceVarying\""), std::string::npos);
        }

        SUBCASE("String-valued and relationship metadata")
        {
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/World/Mesh" }, "normals", "documentation", Strings{ "Shading normals" }));
            CHECK_EQ(std::get<Strings>(read("normals", "documentation")), Strings{ "Shading normals" });
            CHECK_UNARY(setPrimPropertyMetadata(stageId, { "/World/Mesh" }, "material:binding", "bindMaterialAs",
                                                Strings{ "strongerThanDescendants" }));
            CHECK_EQ(std::get<Strings>(read("material:binding", "bindMaterialAs")), Strings{ "strongerThanDescendants" });
        }

        SUBCASE("Numeric and token array metadata round-trip with the field's type")
        {
            // Unauthored numeric fields read as zeros, with one row per prim as attribute values do.
            CHECK_EQ(std::get<array::Array>(read("elements", "elementSize")).item<int32_t>(), 0);
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/World/Mesh" }, "elements", "elementSize", array::Array(std::vector<int32_t>{ 3 })));
            const auto elementSize = std::get<array::Array>(read("elements", "elementSize"));
            CHECK_EQ(elementSize.shape().shape(), std::vector<int64_t>{ 1, 1 });
            CHECK_EQ(elementSize.item<int32_t>(), 3);
            CHECK_NE(exportStageToString(stageId).find("elementSize = 3"), std::string::npos);
            // Values of another numeric type are converted to the field's type.
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/World/Mesh" }, "normals", "hidden", array::Array(std::vector<float>{ 1.0f })));
            CHECK_UNARY(std::get<array::Array>(read("normals", "hidden")).item<bool>());
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/World/Mesh" }, "normals", "allowedTokens", std::vector<Strings>{ { "low", "high" } }));
            CHECK_EQ(std::get<std::vector<Strings>>(read("normals", "allowedTokens")),
                     std::vector<Strings>{ { "low", "high" } });
        }

        SUBCASE("Unknown, inapplicable, unsupported and mistyped fields are rejected")
        {
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stageId, { "/World/Mesh" }, "normals", "unknownField", Strings{ "value" }),
                std::invalid_argument);
            CHECK_THROWS_AS(read("normals", "unknownField"), std::invalid_argument);
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stageId, { "/World/Mesh" }, "normals", "bindMaterialAs", Strings{ "value" }),
                std::invalid_argument);
            CHECK_THROWS_AS(read("normals", "customData"), std::invalid_argument);
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stageId, { "/World/Mesh" }, "elements", "elementSize", Strings{ "3" }),
                std::invalid_argument);
            CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { "/World/Mesh" }, "normals", "interpolation",
                                                    array::Array(std::vector<int32_t>{ 1 })),
                            std::invalid_argument);
        }

        SUBCASE("Batches are validated before any value is authored")
        {
            definePrim(stageId, "/World/Other", "Mesh");
            createPrimAttribute(stageId, "/World/Other", "normals", "normal3f[]");
            definePrim(stageId, "/World/Bare", "Xform");
            CHECK_UNARY(setPrimPropertyMetadata(stageId, { "/World/Mesh", "/World/Other" }, "normals", "interpolation",
                                                Strings{ "vertex", "uniform" }));
            CHECK_EQ(std::get<Strings>(getPrimPropertyMetadata(
                         stageId, { "/World/Other", "/World/Mesh" }, "normals", "interpolation")),
                     Strings{ "uniform", "vertex" });
            CHECK_THROWS_AS(setPrimPropertyMetadata(
                                stageId, { "/World/Mesh", "/World/Other" }, "normals", "interpolation", Strings{ "a" }),
                            std::invalid_argument);
            CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { "/World/Mesh", "/World/Bare" }, "normals",
                                                    "interpolation", Strings{ "constant", "constant" }),
                            isaacsim::common::exceptions::AttributeNameError);
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "vertex" });
        }

        SUBCASE("Missing prim or property")
        {
            CHECK_THROWS_AS(read("missingProperty", "interpolation"), isaacsim::common::exceptions::AttributeNameError);
            CHECK_THROWS_AS(setPrimPropertyMetadata(
                                stageId, { "/World/Mesh" }, "missingProperty", "interpolation", Strings{ "vertex" }),
                            isaacsim::common::exceptions::AttributeNameError);
            CHECK_THROWS_AS(getPrimPropertyMetadata(stageId, { "/NonExistent" }, "normals", "interpolation"),
                            isaacsim::common::exceptions::PrimPathError);
        }

        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeConnections | setPrimAttributeConnections")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/Material", "Material");
        definePrim(stageId, "/World/Material/Shader", "Shader");
        createPrimAttribute(stageId, "/World/Material/Shader", "outputs:out", "token");
        createPrimAttribute(stageId, "/World/Material", "outputs:mdl:surface", "token");

        SUBCASE("Round-trip and replace connections")
        {
            CHECK(getPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface").empty());
            CHECK_UNARY(setPrimAttributeConnections(
                stageId, "/World/Material", "outputs:mdl:surface", { "/World/Material/Shader.outputs:out" }));
            CHECK_EQ(getPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface"),
                     std::vector<std::string>{ "/World/Material/Shader.outputs:out" });
            // Setting replaces the previous sources
            CHECK_UNARY(setPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface",
                                                    { "/World/Material/Shader.outputs:out", "/Other.outputs:out" }));
            CHECK_EQ(getPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface"),
                     std::vector<std::string>{ "/World/Material/Shader.outputs:out", "/Other.outputs:out" });
            // An empty list removes the connections
            CHECK_UNARY(setPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface", {}));
            CHECK(getPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface").empty());
        }

        SUBCASE("Schema-defined attribute")
        {
            CHECK_UNARY(setPrimAttributeConnections(
                stageId, "/World/Material", "outputs:surface", { "/World/Material/Shader.outputs:out" }));
            CHECK_EQ(getPrimAttributeConnections(stageId, "/World/Material", "outputs:surface"),
                     std::vector<std::string>{ "/World/Material/Shader.outputs:out" });
        }

        SUBCASE("Missing attribute")
        {
            CHECK(getPrimAttributeConnections(stageId, "/World/Material", "nonExistent").empty());
            CHECK_THROWS_AS(setPrimAttributeConnections(
                                stageId, "/World/Material", "nonExistent", { "/World/Material/Shader.outputs:out" }),
                            isaacsim::common::exceptions::AttributeNameError);
        }

        SUBCASE("Invalid source path")
        {
            CHECK_THROWS_AS(
                setPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface", { "/World/Material" }),
                std::invalid_argument);
            CHECK_THROWS_AS(
                setPrimAttributeConnections(stageId, "/World/Material", "outputs:mdl:surface", { "Shader.outputs:out" }),
                std::invalid_argument);
        }

        SUBCASE("Invalid prim path")
        {
            CHECK_THROWS_AS(getPrimAttributeConnections(stageId, "/NonExistent", "outputs:surface"),
                            isaacsim::common::exceptions::PrimPathError);
            CHECK_THROWS_AS(setPrimAttributeConnections(stageId, "/NonExistent", "outputs:surface", {}),
                            isaacsim::common::exceptions::PrimPathError);
        }

        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeTypeName")
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.openusd", "attributes.usda");
        int64_t stageId = openStage(usdPath);

        // Non-array types
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Bool"), "bool");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Token"), "token");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:String"), "string");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Double3"), "double3");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Matrix4d"), "matrix4d");

        // Array types
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:FloatArray"), "float[]");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:StringArray"), "string[]");

        // Non-existent attribute
        CHECK_THROWS_AS(getPrimAttributeTypeName(stageId, "/Prim", "nonExistent"),
                        isaacsim::common::exceptions::AttributeNameError);

        // Non-existent prim
        CHECK_THROWS_AS(getPrimAttributeTypeName(stageId, "/NonExistent", "attribute:Float"),
                        isaacsim::common::exceptions::PrimPathError);

        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeNames")
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.openusd", "attributes.usda");
        int64_t stageId = openStage(usdPath);

        const auto names = getPrimAttributeNames(stageId, "/Prim");

        // attributes.usda defines 106 attributes on /Prim
        CHECK_EQ(names.size(), 106);

        // Spot-check a representative sample of types across all attribute types
        const auto contains = [&](const std::string& name)
        { return std::find(names.begin(), names.end(), name) != names.end(); };
        CHECK_UNARY(contains("attribute:Bool"));
        CHECK_UNARY(contains("attribute:Token"));
        CHECK_UNARY(contains("attribute:String"));
        CHECK_UNARY(contains("attribute:Double3"));
        CHECK_UNARY(contains("attribute:Matrix4d"));
        CHECK_UNARY(contains("attribute:FloatArray"));
        CHECK_UNARY(contains("attribute:StringArray"));

        // Non-existent prim
        CHECK_THROWS_AS(getPrimAttributeNames(stageId, "/NonExistent"), isaacsim::common::exceptions::PrimPathError);

        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeValues | setPrimAttributeValues")
    {
        int64_t stageId = createStage();

        for (const auto& primPath : { "/World/A", "/World/B" })
        {
            definePrim(stageId, primPath, "Xform");
            createPrimAttribute(stageId, primPath, "attribute:String", "string");
            createPrimAttribute(stageId, primPath, "attribute:Float", "float");
            createPrimAttribute(stageId, primPath, "attribute:Normal3dArray", "normal3d[]");
        }

        SUBCASE("String attribute")
        {
            // Single prim
            setPrimAttributeValues(stageId, { "/World/A" }, "attribute:String", std::vector<std::string>{ "hello" });
            auto result1 = getPrimAttributeValues(stageId, { "/World/A" }, "attribute:String");
            CHECK_EQ(std::get<std::vector<std::string>>(result1), std::vector<std::string>{ "hello" });
            // Multiple prims
            setPrimAttributeValues(
                stageId, { "/World/A", "/World/B" }, "attribute:String", std::vector<std::string>{ "foo", "bar" });
            auto result2 = getPrimAttributeValues(stageId, { "/World/A", "/World/B" }, "attribute:String");
            CHECK_EQ(std::get<std::vector<std::string>>(result2), std::vector<std::string>{ "foo", "bar" });
        }

        SUBCASE("Float attribute")
        {
            // Single prim: shape {1} - one scalar per prim; at(0) yields 0-dim scalar for writeNumericScalar
            setPrimAttributeValues(stageId, { "/World/A" }, "attribute:Float", array::Array(std::vector<float>{ 1.0f }));
            auto result1 = getPrimAttributeValues(stageId, { "/World/A" }, "attribute:Float");
            // Returned Array has shape {1, 1}: 1 prim × 1 scalar
            CHECK_EQ(std::get<array::Array>(result1).get<std::vector<std::vector<float>>>(),
                     (std::vector<std::vector<float>>{ { 1.0f } }));
            // Multiple prims: shape {2} - one scalar per prim
            setPrimAttributeValues(
                stageId, { "/World/A", "/World/B" }, "attribute:Float", array::Array(std::vector<float>{ 3.0f, 7.0f }));
            auto result2 = getPrimAttributeValues(stageId, { "/World/A", "/World/B" }, "attribute:Float");
            // Returned Array has shape {2, 1}: 2 prims × 1 scalar
            CHECK_EQ(std::get<array::Array>(result2).get<std::vector<std::vector<float>>>(),
                     (std::vector<std::vector<float>>{ { 3.0f }, { 7.0f } }));
        }

        SUBCASE("Normal3dArray attribute")
        {
            // 2 prims × 1 normal each: shape {2, 3}; at(i) yields shape {3} treated as 1 row of 3 doubles
            array::Array setVals = array::Array(std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 }, { 0.0, 0.0, 1.0 } });
            auto setResult =
                setPrimAttributeValues(stageId, { "/World/A", "/World/B" }, "attribute:Normal3dArray", setVals);
            CHECK_EQ(setResult, (std::vector<bool>{ true, true }));

            auto result = getPrimAttributeValues(stageId, { "/World/A", "/World/B" }, "attribute:Normal3dArray");
            // Returned Array has shape {2, 1, 3}: 2 prims × 1 normal × 3 components; slice per prim to get 2D
            auto arr = std::get<array::Array>(result);
            CHECK_EQ(arr.at(0).get<std::vector<std::vector<double>>>(),
                     (std::vector<std::vector<double>>{ { 1.0, 0.0, 0.0 } }));
            CHECK_EQ(arr.at(1).get<std::vector<std::vector<double>>>(),
                     (std::vector<std::vector<double>>{ { 0.0, 0.0, 1.0 } }));
        }

        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeValues refuses values of different shapes instead of broadcasting them")
    {
        const int64_t stageId = importStageFromString(g_kUnevenStage);
        REQUIRE(stageId >= 0);
        // The odd prim may come first, last or after several prims of one shape, and may hold one element or none,
        // which would broadcast to the shape of the first prim. Text beside numbers, or a string beside a string list,
        // cannot form one batch either.
        const std::pair<const char*, Paths> unevenReads[] = {
            { "points", { "/A", "/B" } },          { "points", { "/B", "/A" } },
            { "points", { "/B", "/C", "/A" } },    { "points", { "/B", "/One" } },
            { "points", { "/One", "/B" } },        { "points", { "/Empty", "/B" } },
            { "points", { "/B", "/Empty" } },      { "points", { "/Empty", "/One" } },
            { "samples", { "/A", "/B" } },         { "samples", { "/P", "/B", "/A" } },
            { "samples", { "/B", "/One" } },       { "samples", { "/One", "/B" } },
            { "samples", { "/Empty", "/One" } },   { "value", { "/Vector", "/Scalar" } },
            { "value", { "/Scalar", "/Vector" } }, { "value", { "/Text", "/Scalar" } },
            { "value", { "/Scalar", "/Text" } },   { "value", { "/Text", "/Tokens" } },
            { "value", { "/Tokens", "/Text" } },
        };
        for (const auto& [attribute, paths] : unevenReads)
        {
            std::string read = attribute;
            for (const auto& path : paths)
            {
                read += " " + path;
            }
            CAPTURE(read);
            checkRefused([&] { getPrimAttributeValues(stageId, paths, attribute); }, attribute,
                         "'" + std::string(attribute) + "'");
        }
        // Values of one shape, including empty arrays, read as one row per prim in path order, across prim types, and
        // each prim reads on its own.
        const auto same = std::get<array::Array>(getPrimAttributeValues(stageId, { "/B", "/P", "/C" }, "points"));
        CHECK(same.shape().shape() == std::vector<int64_t>{ 3, 2, 3 });
        CHECK(same.flatten().get<std::vector<float>>() ==
              std::vector<float>{ 10, 11, 12, 13, 14, 15, 22, 23, 24, 25, 26, 27, 16, 17, 18, 19, 20, 21 });
        const auto samples = std::get<array::Array>(getPrimAttributeValues(stageId, { "/P", "/B" }, "samples"));
        CHECK(samples.shape().shape() == std::vector<int64_t>{ 2, 2 });
        CHECK(samples.flatten().get<std::vector<int>>() == std::vector<int>{ 6, 7, 4, 5 });
        const auto single = std::get<array::Array>(getPrimAttributeValues(stageId, { "/A" }, "points"));
        CHECK(single.shape().shape() == std::vector<int64_t>{ 1, 3, 3 });
        CHECK(single.flatten().get<std::vector<float>>() == std::vector<float>{ 1, 2, 3, 4, 5, 6, 7, 8, 9 });
        CHECK(std::get<array::Array>(getPrimAttributeValues(stageId, { "/A", "/A" }, "points")).shape().shape() ==
              std::vector<int64_t>{ 2, 3, 3 });
        CHECK(std::get<array::Array>(getPrimAttributeValues(stageId, { "/Empty", "/AlsoEmpty" }, "points")).shape().shape() ==
              std::vector<int64_t>{ 2, 0, 3 });
        CHECK(std::get<std::vector<std::string>>(getPrimAttributeValues(stageId, { "/Text", "/Text" }, "value")) ==
              std::vector<std::string>{ "x", "x" });
        // Values of one shape and different element types, such as single and double precision vectors, are converted
        // to the first prim's type.
        const auto floats = std::get<array::Array>(getPrimAttributeValues(stageId, { "/Single", "/Double" }, "precise"));
        CHECK(floats.dtype() == array::Dtype::Float32());
        CHECK(floats.shape().shape() == std::vector<int64_t>{ 2, 3 });
        CHECK(floats.flatten().get<std::vector<float>>() == std::vector<float>{ 1, 2, 3, 4, 5, 6 });
        const auto doubles = std::get<array::Array>(getPrimAttributeValues(stageId, { "/Double", "/Single" }, "precise"));
        CHECK(doubles.dtype() == array::Dtype::Float64());
        CHECK(doubles.flatten().get<std::vector<double>>() == std::vector<double>{ 4, 5, 6, 1, 2, 3 });
        REQUIRE(closeStage(stageId));
    }

    TEST_CASE("getPrimPropertyMetadata refuses numeric arrays of different lengths instead of broadcasting them")
    {
        const int64_t stageId = importStageFromString(g_kUnevenStage);
        REQUIRE(stageId >= 0);
        // No field that OpenUSD registers holds an array of numbers, so the test registers one.
        PXR_NS::PlugRegistry::GetInstance().RegisterPlugins(
            isaacsim::common::test::resolveResourcePath("isaacsim.usd.openusd", "metadata/plugInfo.json"));
        const std::string key = "isaacsimTestWeights";
        using Floats = std::vector<std::vector<float>>;
        REQUIRE(setPrimPropertyMetadata(stageId, { "/A" }, "points", key, array::Array(Floats{ { 0.25f, 0.75f } })));
        REQUIRE(setPrimPropertyMetadata(stageId, { "/B" }, "points", key, array::Array(Floats{ { 0.5f, 0.25f, 0.25f } })));
        REQUIRE(setPrimPropertyMetadata(stageId, { "/C" }, "points", key, array::Array(Floats{ { 0.1f, 0.9f } })));
        REQUIRE(setPrimPropertyMetadata(stageId, { "/One" }, "points", key, array::Array(Floats{ { 1.0f } })));
        // A prim without the field reads an empty array, so it differs from a prim with one weight too.
        for (const Paths& paths : { Paths{ "/A", "/B" }, Paths{ "/B", "/A" }, Paths{ "/Empty", "/One" } })
        {
            CAPTURE(paths.front());
            checkRefused([&] { getPrimPropertyMetadata(stageId, paths, "points", key); }, "points",
                         "metadata '" + key + "' of 'points'");
        }
        const auto weights = std::get<array::Array>(getPrimPropertyMetadata(stageId, { "/C", "/A" }, "points", key));
        CHECK(weights.shape().shape() == std::vector<int64_t>{ 2, 2 });
        CHECK(weights.flatten().get<std::vector<float>>() == std::vector<float>{ 0.1f, 0.9f, 0.25f, 0.75f });
        CHECK(std::get<array::Array>(getPrimPropertyMetadata(stageId, { "/Empty", "/AlsoEmpty" }, "points", key))
                  .shape()
                  .shape() == std::vector<int64_t>{ 2, 0 });
        REQUIRE(closeStage(stageId));
    }

    TEST_CASE("getPrimAttributeValues stacks arrays as reading each prim on its own does")
    {
        const int64_t stageId = createStage();
        std::mt19937 random(20261125);
        std::uniform_int_distribution<int> lengths(0, 2);
        std::uniform_int_distribution<int> coordinates(-100, 100);
        constexpr size_t kPrimCount = 6;
        std::vector<std::string> prims;
        for (size_t prim = 0; prim < kPrimCount; ++prim)
        {
            prims.push_back("/P" + std::to_string(prim));
            definePrim(stageId, prims.back(), "Points");
            std::vector<std::vector<float>> points(static_cast<size_t>(lengths(random)));
            for (auto& point : points)
            {
                point = { static_cast<float>(coordinates(random)), static_cast<float>(coordinates(random)),
                          static_cast<float>(coordinates(random)) };
            }
            createPrimAttribute(stageId, prims.back(), "points", "point3f[]");
            const auto row = points.empty() ? array::Array(std::vector<float>{}).reshape(array::Shape({ 1, 0, 3 })) :
                                              array::Array(std::vector<std::vector<std::vector<float>>>{ points });
            REQUIRE(setPrimAttributeValues(stageId, { prims.back() }, "points", row) == std::vector<bool>{ true });
        }
        std::uniform_int_distribution<size_t> picks(0, kPrimCount - 1);
        std::uniform_int_distribution<size_t> counts(1, 4);
        for (int trial = 0; trial < 200; ++trial)
        {
            std::vector<std::string> paths(counts(random));
            for (auto& path : paths)
            {
                path = prims[picks(random)];
            }
            // Reference: read each prim on its own; the batch stacks the rows if they share one shape.
            std::vector<array::Array> rows;
            for (const auto& path : paths)
            {
                rows.push_back(std::get<array::Array>(getPrimAttributeValues(stageId, { path }, "points")).at(0));
            }
            const bool uniform = std::all_of(
                rows.begin(), rows.end(), [&](const array::Array& row) { return row.shape() == rows.front().shape(); });
            CAPTURE(trial);
            if (uniform)
            {
                const auto batch = std::get<array::Array>(getPrimAttributeValues(stageId, paths, "points"));
                REQUIRE(batch.shape()[0] == static_cast<int64_t>(paths.size()));
                for (size_t i = 0; i < paths.size(); ++i)
                {
                    CHECK(batch.at(static_cast<int64_t>(i)).shape() == rows[i].shape());
                    CHECK(batch.at(static_cast<int64_t>(i)).flatten().get<std::vector<float>>() ==
                          rows[i].flatten().get<std::vector<float>>());
                }
            }
            else
            {
                checkRefused([&] { getPrimAttributeValues(stageId, paths, "points"); }, "points", "'points'");
            }
        }
        REQUIRE(closeStage(stageId));
    }

    TEST_CASE("setPrimAttributeValues | a rejected batch writes no prim")
    {
        int64_t stageId = createStage();
        const std::vector<std::string> paths = { "/World/A", "/World/B" };
        for (const auto& primPath : paths)
        {
            definePrim(stageId, primPath, "Xform");
            createPrimAttribute(stageId, primPath, "attribute:String", "string");
            createPrimAttribute(stageId, primPath, "attribute:Float", "float");
        }
        setPrimAttributeValues(stageId, paths, "attribute:String", std::vector<std::string>{ "a", "b" });
        setPrimAttributeValues(stageId, paths, "attribute:Float", array::Array(std::vector<float>{ 1.0f, 2.0f }));
        const auto unchanged = [&]()
        {
            CHECK_EQ(std::get<std::vector<std::string>>(getPrimAttributeValues(stageId, paths, "attribute:String")),
                     std::vector<std::string>{ "a", "b" });
            CHECK_EQ(std::get<array::Array>(getPrimAttributeValues(stageId, paths, "attribute:Float"))
                         .get<std::vector<std::vector<float>>>(),
                     (std::vector<std::vector<float>>{ { 1.0f }, { 2.0f } }));
        };

        SUBCASE("Fewer string values than paths")
        {
            CHECK_THROWS_AS(setPrimAttributeValues(stageId, paths, "attribute:String", std::vector<std::string>{ "x" }),
                            std::invalid_argument);
            unchanged();
        }

        SUBCASE("More string values than paths")
        {
            CHECK_THROWS_AS(
                setPrimAttributeValues(stageId, paths, "attribute:String", std::vector<std::string>{ "x", "y", "z" }),
                std::invalid_argument);
            unchanged();
        }

        SUBCASE("Fewer array rows than paths")
        {
            CHECK_THROWS_AS(
                setPrimAttributeValues(stageId, paths, "attribute:Float", array::Array(std::vector<float>{ 9.0f })),
                std::invalid_argument);
            unchanged();
        }

        SUBCASE("A 0-D array is one value")
        {
            CHECK_THROWS_AS(
                setPrimAttributeValues(stageId, paths, "attribute:Float", array::Array(9.0f)), std::invalid_argument);
            unchanged();
            CHECK_EQ(setPrimAttributeValues(stageId, { "/World/A" }, "attribute:Float", array::Array(9.0f)),
                     std::vector<bool>{ true });
            CHECK_EQ(std::get<array::Array>(getPrimAttributeValues(stageId, { "/World/A" }, "attribute:Float"))
                         .get<std::vector<std::vector<float>>>(),
                     (std::vector<std::vector<float>>{ { 9.0f } }));
        }

        SUBCASE("A missing prim after a valid one")
        {
            CHECK_THROWS_AS(setPrimAttributeValues(stageId, { "/World/A", "/World/Missing" }, "attribute:String",
                                                   std::vector<std::string>{ "x", "y" }),
                            isaacsim::common::exceptions::PrimPathError);
            unchanged();
        }

        SUBCASE("A value that does not convert after a valid one")
        {
            // The attribute is a float on /World/A and a string on /World/C, so the second numeric value is rejected.
            definePrim(stageId, "/World/C", "Xform");
            createPrimAttribute(stageId, "/World/C", "attribute:Float", "string");
            CHECK_THROWS_AS(setPrimAttributeValues(stageId, { "/World/A", "/World/C" }, "attribute:Float",
                                                   array::Array(std::vector<float>{ 5.0f, 6.0f })),
                            std::invalid_argument);
            unchanged();
        }

        SUBCASE("A prim without the attribute after a valid one")
        {
            definePrim(stageId, "/World/C", "Xform");
            CHECK_THROWS_AS(setPrimAttributeValues(stageId, { "/World/A", "/World/C" }, "attribute:String",
                                                   std::vector<std::string>{ "x", "y" }),
                            isaacsim::common::exceptions::AttributeNameError);
            unchanged();
        }

        closeStage(stageId);
    }
}
