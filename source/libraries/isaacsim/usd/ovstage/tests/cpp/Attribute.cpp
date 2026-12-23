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
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/exceptions/Exceptions.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/Absence.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <IsaacSimTest.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <map>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::usd::ovstage;
namespace array = isaacsim::common::array;

TEST_SUITE("Attribute")
{

    TEST_CASE("getPrimAttributeConnections | setPrimAttributeConnections are not supported")
    {
        int64_t stageId = createStage();
        definePrim(stageId, "/World/Material", "Material");

        CHECK_THROWS_AS(getPrimAttributeConnections(stageId, "/World/Material", "outputs:surface"), std::logic_error);
        CHECK_THROWS_AS(setPrimAttributeConnections(
                            stageId, "/World/Material", "outputs:surface", { "/World/Material/Shader.outputs:out" }),
                        std::logic_error);

        closeStage(stageId);
    }

    TEST_CASE("getPrimPropertyMetadata | setPrimPropertyMetadata")
    {
        const int64_t stageId = importStageFromString(R"(#usda 1.0
def Mesh "Mesh"
{
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
    int[] faceVertexCounts = [3]
    int[] faceVertexIndices = [0, 1, 2]
    normal3f[] normals = [(0, 0, 1), (0, 0, 1), (0, 0, 1)] (
        interpolation = "faceVarying"
    )
}
)");
        REQUIRE_GE(stageId, 0);
        using Strings = std::vector<std::string>;
        const auto read = [stageId](const std::string& property, const std::string& key)
        { return getPrimPropertyMetadata(stageId, { "/Mesh" }, property, key); };
        const auto readText = [stageId](const std::string& attributeName)
        { return std::get<Strings>(getPrimAttributeValues(stageId, { "/Mesh" }, attributeName)); };

        SUBCASE("Interpolation reads and updates the populated renderer companion")
        {
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "faceVarying" });
            CHECK_UNARY(setPrimPropertyMetadata(stageId, { "/Mesh" }, "normals", "interpolation", Strings{ "vertex" }));
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "vertex" });
            CHECK_EQ(readText("normals:interpolation"), Strings{ "vertex" });
            CHECK_EQ(readText("normals:usd-metadata:interpolation"), Strings{ "vertex" });
        }

        SUBCASE("Text fields use the usd-metadata namespace and keep their stored type")
        {
            CHECK_EQ(std::get<Strings>(read("normals", "documentation")), Strings{ "" });
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh" }, "normals", "bindMaterialAs", Strings{ "weakerThanDescendants" }));
            CHECK_EQ(std::get<Strings>(read("normals", "bindMaterialAs")), Strings{ "weakerThanDescendants" });
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Mesh", "normals:usd-metadata:bindMaterialAs"), "token");
            createPrimAttribute(stageId, "/Mesh", "normals:usd-metadata:documentation", "string");
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh" }, "normals", "documentation", Strings{ "Shading normals" }));
            CHECK_EQ(std::get<Strings>(read("normals", "documentation")), Strings{ "Shading normals" });
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Mesh", "normals:usd-metadata:documentation"), "string");
        }

        SUBCASE("Numeric and token array fields are stored with the type of their values")
        {
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh" }, "normals", "elementSize", array::Array(std::vector<int32_t>{ 3 })));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Mesh", "normals:usd-metadata:elementSize"), "int");
            CHECK_EQ(std::get<array::Array>(read("normals", "elementSize")).item<int32_t>(), 3);
            CHECK_UNARY(setPrimPropertyMetadata(stageId, { "/Mesh" }, "normals", "weights",
                                                array::Array(std::vector<std::vector<float>>{ { 0.25f, 0.75f } })));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Mesh", "normals:usd-metadata:weights"), "float[]");
            CHECK_EQ(std::get<array::Array>(read("normals", "weights")).flatten().get<std::vector<float>>(),
                     std::vector<float>{ 0.25f, 0.75f });
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh" }, "normals", "allowedTokens", std::vector<Strings>{ { "low", "high" } }));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Mesh", "normals:usd-metadata:allowedTokens"), "token[]");
            CHECK_EQ(std::get<std::vector<Strings>>(read("normals", "allowedTokens")),
                     std::vector<Strings>{ { "low", "high" } });
        }

        SUBCASE("Numeric values are converted to the stored element type and layout")
        {
            definePrim(stageId, "/Other", "Mesh");
            createPrimAttribute(stageId, "/Other", "normals", "normal3f[]");
            // Integers of any width are stored as "int", and later values of another width are converted to it.
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh", "/Other" }, "normals", "elementSize", array::Array(std::vector<int64_t>{ 3, 3 })));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Mesh", "normals:usd-metadata:elementSize"), "int");
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh", "/Other" }, "normals", "elementSize", array::Array(std::vector<int64_t>{ 5, 6 })));
            CHECK_EQ(
                std::get<array::Array>(getPrimPropertyMetadata(stageId, { "/Mesh", "/Other" }, "normals", "elementSize"))
                    .flatten()
                    .get<std::vector<int32_t>>(),
                std::vector<int32_t>{ 5, 6 });
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh" }, "normals", "elementSize", array::Array(std::vector<double>{ 4.0 })));
            CHECK_EQ(std::get<array::Array>(read("normals", "elementSize")).item<int32_t>(), 4);
            // A stored scalar takes one value per prim, and a stored array one array per prim.
            CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { "/Mesh" }, "normals", "elementSize",
                                                    array::Array(std::vector<std::vector<int32_t>>{ { 1, 2 } })),
                            std::invalid_argument);
            CHECK_UNARY(setPrimPropertyMetadata(stageId, { "/Mesh" }, "normals", "weights",
                                                array::Array(std::vector<std::vector<float>>{ { 0.5f, 0.5f } })));
            CHECK_THROWS_AS(setPrimPropertyMetadata(
                                stageId, { "/Mesh" }, "normals", "weights", array::Array(std::vector<float>{ 1.0f })),
                            std::invalid_argument);
            CHECK_EQ(std::get<array::Array>(read("normals", "elementSize")).item<int32_t>(), 4);
        }

        SUBCASE("Values that do not match the stored type are rejected")
        {
            CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { "/Mesh" }, "normals", "interpolation",
                                                    array::Array(std::vector<int32_t>{ 1 })),
                            std::invalid_argument);
            CHECK_THROWS_AS(setPrimPropertyMetadata(
                                stageId, { "/Mesh" }, "normals", "interpolation", std::vector<Strings>{ { "vertex" } }),
                            std::invalid_argument);
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh" }, "normals", "elementSize", array::Array(std::vector<int32_t>{ 3 })));
            CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { "/Mesh" }, "normals", "elementSize", Strings{ "3" }),
                            std::invalid_argument);
            CHECK_THROWS_AS(setPrimPropertyMetadata(
                                stageId, { "/Mesh" }, "normals", "values", array::Array(std::vector<int16_t>{ 1 })),
                            std::invalid_argument);
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "faceVarying" });
        }

        SUBCASE("Batches publish once, after every prim is validated")
        {
            definePrim(stageId, "/Other", "Mesh");
            createPrimAttribute(stageId, "/Other", "normals", "normal3f[]");
            definePrim(stageId, "/Bare", "Xform");
            CHECK_UNARY(setPrimPropertyMetadata(
                stageId, { "/Mesh", "/Other" }, "normals", "interpolation", Strings{ "vertex", "uniform" }));
            CHECK_EQ(
                std::get<Strings>(getPrimPropertyMetadata(stageId, { "/Other", "/Mesh" }, "normals", "interpolation")),
                Strings{ "uniform", "vertex" });
            CHECK_EQ(
                std::get<Strings>(getPrimAttributeValues(stageId, { "/Other" }, "normals:usd-metadata:interpolation")),
                Strings{ "uniform" });
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stageId, { "/Mesh", "/Other" }, "normals", "interpolation", Strings{ "a" }),
                std::invalid_argument);
            CHECK_THROWS_AS(setPrimPropertyMetadata(stageId, { "/Mesh", "/Bare" }, "normals", "interpolation",
                                                    Strings{ "constant", "constant" }),
                            isaacsim::common::exceptions::AttributeNameError);
            CHECK_EQ(std::get<Strings>(read("normals", "interpolation")), Strings{ "vertex" });
        }

        SUBCASE("Missing prims and missing properties are rejected")
        {
            CHECK_THROWS_AS(read("missingProperty", "interpolation"), isaacsim::common::exceptions::AttributeNameError);
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stageId, { "/Mesh" }, "missingProperty", "interpolation", Strings{ "vertex" }),
                isaacsim::common::exceptions::AttributeNameError);
            CHECK_THROWS_AS(getPrimPropertyMetadata(stageId, { "/Missing" }, "normals", "interpolation"),
                            isaacsim::common::exceptions::PrimPathError);
        }

        closeStage(stageId);
    }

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

        SUBCASE("A created attribute declares its type and has no value until its first write")
        {
            REQUIRE(createPrimAttribute(stageId, "/World/A", "size", "float3"));
            CHECK_FALSE(hasPrimAttributeValue(stageId, "/World/A", "size"));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/World/A", "size"), "float3");
            // The value read reports absence: no rows, as for an attribute that does not exist.
            const auto absent = getPrimAttributeValues(stageId, { "/World/A" }, "size");
            REQUIRE(std::holds_alternative<std::vector<std::string>>(absent));
            CHECK(std::get<std::vector<std::string>>(absent).empty());
            CHECK(std::get<std::vector<std::string>>(getPrimAttributeValues(stageId, { "/World/A" }, "missing")).empty());
            // A value of another type is refused; the first value of the declared type takes it.
            CHECK_THROWS_AS(setPrimAttributeValues(stageId, { "/World/A" }, "size", std::vector<std::string>{ "text" }),
                            std::invalid_argument);
            REQUIRE(setPrimAttributeValues(
                        stageId, { "/World/A" }, "size",
                        array::Array(std::vector<double>{ 1.0, 2.0, 3.0 }).reshape(array::Shape{ 1, 3 })) ==
                    std::vector<bool>{ true });
            const auto stored = std::get<array::Array>(getPrimAttributeValues(stageId, { "/World/A" }, "size"));
            CHECK_EQ(stored.dtype(), array::Dtype::Float32());
            CHECK(stored.flatten().get<std::vector<float>>() == std::vector<float>{ 1.0f, 2.0f, 3.0f });
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/World/A", "size"), "float3");
            CHECK_UNARY(createPrimAttribute(stageId, "/World/A", "size", "float3"));
            CHECK_THROWS_AS(createPrimAttribute(stageId, "/World/A", "size", "double3"), std::invalid_argument);
        }

        SUBCASE("A declared string array keeps its type name")
        {
            REQUIRE(createPrimAttribute(stageId, "/World/A", "labels", "string[]"));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/World/A", "labels"), "string[]");
            REQUIRE(createPrimAttribute(stageId, "/World/A", "names", "token[]"));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/World/A", "names"), "token[]");
            REQUIRE(setPrimAttributeValues(
                        stageId, { "/World/A" }, "names", std::vector<std::vector<std::string>>{ { "a", "b" } }) ==
                    std::vector<bool>{ true });
            CHECK(std::get<std::vector<std::vector<std::string>>>(getPrimAttributeValues(
                      stageId, { "/World/A" }, "names")) == std::vector<std::vector<std::string>>{ { "a", "b" } });
        }

        SUBCASE("Attributes that cannot carry a type record are created with a zero value")
        {
            REQUIRE(createPrimAttribute(stageId, "/World/A", "normals:usd-metadata:count", "int"));
            CHECK(hasPrimAttributeValue(stageId, "/World/A", "normals:usd-metadata:count"));
        }

        SUBCASE("removePrimAttribute removes a declared attribute without a value")
        {
            REQUIRE(createPrimAttribute(stageId, "/World/A", "declared", "double"));
            CHECK_UNARY(removePrimAttribute(stageId, "/World/A", "declared"));
            CHECK_THROWS_AS(getPrimAttributeTypeName(stageId, "/World/A", "declared"),
                            isaacsim::common::exceptions::AttributeNameError);
            // The name can be declared again with another type.
            REQUIRE(createPrimAttribute(stageId, "/World/A", "declared", "int"));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/World/A", "declared"), "int");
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

    TEST_CASE("getPrimAttributeTypeName")
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "attributes.usda");
        int64_t stageId = openStage(usdPath);

        // Non-array types
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Bool"), "bool");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Token"), "token");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Double3"), "double3");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:Matrix4d"), "matrix4d");

        // Array types
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:FloatArray"), "float[]");
        // Strings loaded from a file are stored as untyped identifiers, indistinguishable from uint64 values; strings
        // authored at runtime keep their text semantic.
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:StringArray"), "uint64[]");
        createPrimAttribute(stageId, "/Prim", "attribute:RuntimeString", "string");
        setPrimAttributeValues(stageId, { "/Prim" }, "attribute:RuntimeString", std::vector<std::string>{ "text" });
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "attribute:RuntimeString"), "string");

        // Non-existent attribute
        CHECK_THROWS_AS(getPrimAttributeTypeName(stageId, "/Prim", "nonExistent"),
                        isaacsim::common::exceptions::AttributeNameError);

        // Non-existent prim
        CHECK_THROWS_AS(getPrimAttributeTypeName(stageId, "/NonExistent", "attribute:Float"),
                        isaacsim::common::exceptions::PrimPathError);

        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeTypeName names roles, precisions and kinds that share storage")
    {
        const int64_t stageId = importStageFromString(R"(#usda 1.0
def Xform "Prim" {
    uchar u = 1
    half3 h3 = (1, 2, 3)
    color3h c3h = (1, 2, 3)
    quath qh = (1, 0, 0, 0)
    timecode tc = 1
    frame4d f = ((1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1))
    texCoord2f st = (0, 1)
    point3f[] points = [(0, 0, 0)]
    pathExpression pe = "/a"
    bool b = 1
}
)");
        REQUIRE(stageId >= 0);
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "u"), "uchar");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "h3"), "half3");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "c3h"), "color3h");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "qh"), "quath");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "tc"), "timecode");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "f"), "frame4d");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "st"), "texCoord2f");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "points"), "point3f[]");
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "pe"), "pathExpression");
        // Creation accepts both array spellings and keeps the role and precision.
        CHECK_UNARY(createPrimAttribute(stageId, "/Prim", "colors", "color3h_array"));
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "colors"), "color3h[]");
        CHECK_UNARY(createPrimAttribute(stageId, "/Prim", "flag", "bool"));
        CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", "flag"), "bool");
        for (const std::string type : { "timecode", "frame4d", "pathExpression", "quath[]" })
        {
            CAPTURE(type);
            const std::string name = "created_" + type.substr(0, type.find('['));
            CHECK_UNARY(createPrimAttribute(stageId, "/Prim", name, type));
            CHECK_EQ(getPrimAttributeTypeName(stageId, "/Prim", name), type);
        }

        // Native bool and half values read and write as bool and float16 arrays.
        const auto flags = std::get<array::Array>(getPrimAttributeValues(stageId, { "/Prim" }, "b"));
        CHECK_EQ(flags.dtype(), array::Dtype::Bool());
        CHECK_UNARY(flags.toDtype(array::Dtype::UInt8()).get<std::vector<std::vector<uint8_t>>>().front().front());
        const auto halves = std::get<array::Array>(getPrimAttributeValues(stageId, { "/Prim" }, "h3"));
        CHECK_EQ(halves.dtype(), array::Dtype::Float16());
        CHECK_EQ(halves.reshape(array::Shape({ 3 })).get<std::vector<float>>(), std::vector<float>{ 1.f, 2.f, 3.f });
        CHECK_EQ(setPrimAttributeValues(
                     stageId, { "/Prim" }, "h3",
                     array::Array(std::vector<std::vector<float>>{ { 4.f, 5.f, 6.f } }, array::Dtype::Float16())),
                 std::vector<bool>{ true });
        CHECK_EQ(std::get<array::Array>(getPrimAttributeValues(stageId, { "/Prim" }, "h3"))
                     .reshape(array::Shape({ 3 }))
                     .get<std::vector<float>>(),
                 std::vector<float>{ 4.f, 5.f, 6.f });
        closeStage(stageId);
    }

    TEST_CASE("getPrimAttributeNames")
    {
        std::string usdPath = isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "attributes.usda");
        int64_t stageId = openStage(usdPath);

        const auto names = getPrimAttributeNames(stageId, "/Prim");

        // attributes.usda authors 106 attributes on /Prim; the list also holds populated ones, such as visibility.
        CHECK_EQ(std::count_if(names.begin(), names.end(),
                               [](const std::string& name) { return name.rfind("attribute:", 0) == 0; }),
                 106);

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
        CHECK_UNARY(contains("visibility"));
        // Hidden names, such as the derived usd-path, are not listed.
        CHECK_FALSE(contains("usd-path"));

        // Neither a relationship nor an attribute declared without a value, nor its type record, is listed.
        REQUIRE(setPrimRelationshipTargets(stageId, "/Prim", "test:target", { "/Prim" }));
        REQUIRE(createPrimAttribute(stageId, "/Prim", "test:declared", "double"));
        const auto later = getPrimAttributeNames(stageId, "/Prim");
        CHECK_EQ(later, names);

        // Non-existent prim, relative path, invalid path string, closed stage
        CHECK_THROWS_AS(getPrimAttributeNames(stageId, "/NonExistent"), isaacsim::common::exceptions::PrimPathError);
        CHECK_THROWS_AS(getPrimAttributeNames(stageId, "Prim"), isaacsim::common::exceptions::PrimPathError);
        CHECK_THROWS_AS(getPrimAttributeNames(stageId, "/Prim//Bad"), isaacsim::common::exceptions::PrimPathStringError);

        closeStage(stageId);
        CHECK_THROWS_AS(getPrimAttributeNames(stageId, "/Prim"), std::invalid_argument);
    }

    TEST_CASE("getPrimAttributeNames lists every value it holds and none of OVStage's storage of other data")
    {
        const int64_t stageId = importStageFromString(R"(#usda 1.0
def Mesh "Mesh"
{
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
    int[] faceVertexCounts = [3]
    int[] faceVertexIndices = [0, 1, 2]
    normal3f[] normals = [(0, 0, 1), (0, 0, 1), (0, 0, 1)] (
        interpolation = "faceVarying"
    )
    double B = 1
    double a = 2
    double a10 = 3
    double a2 = 4
}
)");
        REQUIRE_GE(stageId, 0);
        const auto names = getPrimAttributeNames(stageId, "/Mesh");
        const auto position = [&](const std::string& name)
        { return std::find(names.begin(), names.end(), name) - names.begin(); };
        const auto contains = [&](const std::string& name)
        { return std::find(names.begin(), names.end(), name) != names.end(); };

        // Byte order, not OpenUSD's dictionary order (a, a2, a10, B).
        REQUIRE(contains("B"));
        REQUIRE(contains("a"));
        REQUIRE(contains("a10"));
        REQUIRE(contains("a2"));
        CHECK_LT(position("B"), position("a"));
        CHECK_LT(position("a"), position("a10"));
        CHECK_LT(position("a10"), position("a2"));

        // Every listed name holds a value.
        for (const auto& name : names)
        {
            CAPTURE(name);
            CHECK_UNARY(hasPrimAttributeValue(stageId, "/Mesh", name));
        }

        // The populated interpolation companion is metadata, not an attribute.
        CHECK_UNARY(contains("normals"));
        CHECK_UNARY(hasPrimAttributeValue(stageId, "/Mesh", "normals:interpolation"));
        CHECK_FALSE(contains("normals:interpolation"));

        // Property metadata, stored in usd-metadata values and the interpolation companion, adds no name.
        using Strings = std::vector<std::string>;
        REQUIRE(setPrimPropertyMetadata(stageId, { "/Mesh" }, "a", "documentation", Strings{ "text" }));
        REQUIRE(setPrimPropertyMetadata(stageId, { "/Mesh" }, "a", "interpolation", Strings{ "vertex" }));
        REQUIRE(hasPrimAttributeValue(stageId, "/Mesh", "a:usd-metadata:documentation"));
        REQUIRE(hasPrimAttributeValue(stageId, "/Mesh", "a:interpolation"));
        CHECK_EQ(getPrimAttributeNames(stageId, "/Mesh"), names);

        // A value whose name ends in -type is listed unless it is a type record, a single token.
        REQUIRE(createPrimAttribute(stageId, "/Mesh", "sample-type", "double"));
        REQUIRE_EQ(setPrimAttributeValues(stageId, { "/Mesh" }, "sample-type", array::Array(std::vector<double>{ 1.0 })),
                   std::vector<bool>{ true });
        const auto withSample = getPrimAttributeNames(stageId, "/Mesh");
        CHECK_UNARY(std::find(withSample.begin(), withSample.end(), "sample-type") != withSample.end());
        // A token named <name>:interpolation is an attribute unless a value named <name> sits beside it.
        REQUIRE(createPrimAttribute(stageId, "/Mesh", "solo:interpolation", "token"));
        REQUIRE_EQ(setPrimAttributeValues(stageId, { "/Mesh" }, "solo:interpolation", Strings{ "vertex" }),
                   std::vector<bool>{ true });
        const auto withSolo = getPrimAttributeNames(stageId, "/Mesh");
        CHECK_UNARY(std::find(withSolo.begin(), withSolo.end(), "solo:interpolation") != withSolo.end());
        // A name with a usd- segment outside the metadata namespace is an attribute.
        REQUIRE(createPrimAttribute(stageId, "/Mesh", "example:usd-counter", "double"));
        REQUIRE_EQ(setPrimAttributeValues(
                       stageId, { "/Mesh" }, "example:usd-counter", array::Array(std::vector<double>{ 1.0 })),
                   std::vector<bool>{ true });
        // Interpolation metadata of a property without a value, declared only or removed, adds no name either.
        REQUIRE(createPrimAttribute(stageId, "/Mesh", "declared", "float[]"));
        REQUIRE(setPrimPropertyMetadata(stageId, { "/Mesh" }, "declared", "interpolation", Strings{ "vertex" }));
        REQUIRE(createPrimAttribute(stageId, "/Mesh", "removed", "double"));
        REQUIRE_EQ(setPrimAttributeValues(stageId, { "/Mesh" }, "removed", array::Array(std::vector<double>{ 1.0 })),
                   std::vector<bool>{ true });
        REQUIRE(setPrimPropertyMetadata(stageId, { "/Mesh" }, "removed", "interpolation", Strings{ "vertex" }));
        REQUIRE(removePrimAttribute(stageId, "/Mesh", "removed"));
        REQUIRE(hasPrimAttributeValue(stageId, "/Mesh", "declared:interpolation"));
        REQUIRE(hasPrimAttributeValue(stageId, "/Mesh", "removed:interpolation"));
        const auto latest = getPrimAttributeNames(stageId, "/Mesh");
        const auto listed = [&](const std::string& name)
        { return std::find(latest.begin(), latest.end(), name) != latest.end(); };
        CHECK_UNARY(listed("example:usd-counter"));
        CHECK_UNARY(listed("solo:interpolation"));
        CHECK_FALSE(listed("declared:interpolation"));
        CHECK_FALSE(listed("removed:interpolation"));
        CHECK_FALSE(listed("removed"));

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

    TEST_CASE("getPrimAttributeValues rejects missing rows instead of supplying zeros")
    {
        const auto stage = createStage();
        for (const auto& path : { "/A", "/B" })
        {
            definePrim(stage, path, "Xform");
            createPrimAttribute(stage, path, "value", "float");
        }
        setPrimAttributeValues(stage, { "/A", "/B" }, "value", array::Array(std::vector<float>{ 0, 0 }));
        CHECK(std::get<array::Array>(getPrimAttributeValues(stage, { "/A", "/B" }, "value")).size() == 2);
        removePrimAttribute(stage, "/B", "value");
        CHECK(std::get<std::vector<std::string>>(getPrimAttributeValues(stage, { "/A", "/B" }, "value")).empty());
        CHECK(std::get<std::vector<std::string>>(getPrimAttributeValues(stage, { "/B", "/A" }, "value")).empty());
        CHECK(std::get<array::Array>(getPrimAttributeValues(stage, { "/A", "/A" }, "value")).size() == 2);
        closeStage(stage);
    }

    TEST_CASE("getPrimAttributeValues refuses arrays of different lengths instead of padding them")
    {
        const auto stage = importStageFromString(R"usd(#usda 1.0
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
}
def Mesh "Empty" {
    point3f[] points = []
}
def Mesh "AlsoEmpty" {
    point3f[] points = []
}
)usd");
        REQUIRE(stage >= 0);
        using Paths = std::vector<std::string>;
        const auto refuses = [](const auto& read)
        {
            try
            {
                read();
                FAIL_CHECK("A read of arrays of different lengths must fail");
            }
            catch (const isaacsim::common::interfaces::StatusError& error)
            {
                CHECK(isaacsim::common::interfaces::details::isIncompatibleRows(error.getStatus()));
            }
        };
        // The odd prim may come first, last or after several prims of one length, and may hold one element or none.
        const std::pair<const char*, Paths> unevenReads[] = {
            { "points", { "/A", "/B" } },     { "points", { "/B", "/A" } },   { "points", { "/B", "/C", "/A" } },
            { "points", { "/B", "/One" } },   { "points", { "/One", "/B" } }, { "points", { "/Empty", "/B" } },
            { "points", { "/B", "/Empty" } }, { "samples", { "/A", "/B" } },  { "samples", { "/P", "/B", "/A" } },
        };
        for (const auto& [attribute, paths] : unevenReads)
        {
            std::string read = attribute;
            for (const auto& path : paths)
            {
                read += " " + path;
            }
            CAPTURE(read);
            refuses([&] { getPrimAttributeValues(stage, paths, attribute); });
        }
        // Arrays of one length, including empty ones, read as one row per prim in path order, across prim types, and
        // each prim reads on its own.
        const auto same = std::get<array::Array>(getPrimAttributeValues(stage, { "/B", "/P", "/C" }, "points"));
        CHECK(same.shape().shape() == std::vector<int64_t>{ 3, 2, 3 });
        CHECK(same.flatten().get<std::vector<float>>() ==
              std::vector<float>{ 10, 11, 12, 13, 14, 15, 22, 23, 24, 25, 26, 27, 16, 17, 18, 19, 20, 21 });
        const auto samples = std::get<array::Array>(getPrimAttributeValues(stage, { "/P", "/B" }, "samples"));
        CHECK(samples.shape().shape() == std::vector<int64_t>{ 2, 2, 1 });
        CHECK(samples.flatten().get<std::vector<int>>() == std::vector<int>{ 6, 7, 4, 5 });
        const auto single = std::get<array::Array>(getPrimAttributeValues(stage, { "/A" }, "points"));
        CHECK(single.shape().shape() == std::vector<int64_t>{ 1, 3, 3 });
        CHECK(single.flatten().get<std::vector<float>>() == std::vector<float>{ 1, 2, 3, 4, 5, 6, 7, 8, 9 });
        CHECK(std::get<array::Array>(getPrimAttributeValues(stage, { "/A", "/A" }, "points")).shape().shape() ==
              std::vector<int64_t>{ 2, 3, 3 });
        CHECK(std::get<array::Array>(getPrimAttributeValues(stage, { "/Empty", "/AlsoEmpty" }, "points")).shape().shape() ==
              std::vector<int64_t>{ 2, 0, 3 });

        // Numeric metadata fields are read as attributes, so they follow the same rule.
        using Floats = std::vector<std::vector<float>>;
        REQUIRE(setPrimPropertyMetadata(stage, { "/A" }, "points", "weights", array::Array(Floats{ { 0.25f, 0.75f } })));
        REQUIRE(setPrimPropertyMetadata(
            stage, { "/B" }, "points", "weights", array::Array(Floats{ { 0.5f, 0.25f, 0.25f } })));
        REQUIRE(setPrimPropertyMetadata(stage, { "/C" }, "points", "weights", array::Array(Floats{ { 0.1f, 0.9f } })));
        try
        {
            getPrimPropertyMetadata(stage, { "/A", "/B" }, "points", "weights");
            FAIL_CHECK("A read of metadata arrays of different lengths must fail");
        }
        catch (const isaacsim::common::interfaces::StatusError& error)
        {
            CHECK(isaacsim::common::interfaces::details::isIncompatibleRows(error.getStatus()));
            CHECK(error.getStatus().message.find("metadata 'weights' of 'points'") != std::string::npos);
            CHECK(std::get<std::string>(error.getStatus().details.at("attribute")) == "points");
        }
        CHECK(std::get<array::Array>(getPrimPropertyMetadata(stage, { "/C", "/A" }, "points", "weights"))
                  .flatten()
                  .get<std::vector<float>>() == std::vector<float>{ 0.1f, 0.9f, 0.25f, 0.75f });
        REQUIRE(closeStage(stage));
    }

    TEST_CASE("getPrimAttributeValues refuses prims whose values differ in type instead of reinterpreting them")
    {
        // Each type is stored on two prims, P<i> and Q<i>, and types of one layout share a name. Numeric types share
        // widths and arrays share byte sizes where they can, so a read that compared only lengths or bytes would
        // accept them. Roles such as points and colors share the layout of plain vectors, and OVStage stores imported
        // strings as tokens.
        struct Type
        {
            std::string name;
            std::string value;
            std::string layout;
        };
        const std::vector<Type> types = {
            { "float", "1.5", "float" },
            { "double", "2.5", "double" },
            { "half", "3.5", "half" },
            { "int", "7", "int" },
            { "bool", "true", "bool" },
            { "float3", "(1, 2, 3)", "float3" },
            { "color3f", "(0.5, 0.25, 1)", "float3" },
            { "double3", "(4, 5, 6)", "double3" },
            { "int3", "(7, 8, 9)", "int3" },
            { "float[]", "[1, 2, 3, 4, 5, 6]", "float[]" },
            { "float3[]", "[(1, 2, 3), (4, 5, 6)]", "float3[]" },
            { "point3f[]", "[(7, 8, 9), (10, 11, 12)]", "float3[]" },
            { "double3[]", "[(1, 2, 3)]", "double3[]" },
            { "double[]", "[1, 2, 3]", "double[]" },
            { "int[]", "[1, 2, 3, 4, 5, 6]", "int[]" },
            { "string", "\"x\"", "text" },
            { "token", "\"t\"", "text" },
            { "string[]", "[\"a\", \"b\"]", "text[]" },
            { "token[]", "[\"t\", \"u\"]", "text[]" },
        };
        std::string text = R"usd(#usda 1.0
def Xform "Without" {
}
)usd";
        for (size_t i = 0; i < types.size(); ++i)
        {
            for (const char* prefix : { "P", "Q" })
            {
                text += "def Xform \"" + std::string(prefix) + std::to_string(i) + "\" {\n    custom " + types[i].name +
                        " v = " + types[i].value + "\n}\n";
            }
        }
        const auto stage = importStageFromString(text);
        REQUIRE(stage >= 0);
        const auto p = [](size_t i) { return "/P" + std::to_string(i); };
        const auto q = [](size_t i) { return "/Q" + std::to_string(i); };

        // Prims that store one layout read together as each reads alone, one after the other.
        const auto readsAsAlone = [&](size_t i, size_t j)
        {
            CAPTURE(types[i].name);
            CAPTURE(types[j].name);
            const auto first = getPrimAttributeValues(stage, { p(i) }, "v");
            const auto second = getPrimAttributeValues(stage, { q(j) }, "v");
            const auto together = getPrimAttributeValues(stage, { p(i), q(j) }, "v");
            REQUIRE(first.index() == together.index());
            REQUIRE(second.index() == together.index());
            if (const auto* numeric = std::get_if<array::Array>(&together))
            {
                const auto& one = std::get<array::Array>(first);
                const auto& other = std::get<array::Array>(second);
                CHECK(numeric->dtype() == one.dtype());
                auto shape = one.shape().shape();
                shape.front() = 2;
                CHECK(numeric->shape().shape() == shape);
                std::vector<std::byte> expected(static_cast<const std::byte*>(one.data()),
                                                static_cast<const std::byte*>(one.data()) + one.nbytes());
                expected.insert(expected.end(), static_cast<const std::byte*>(other.data()),
                                static_cast<const std::byte*>(other.data()) + other.nbytes());
                CHECK(std::vector<std::byte>(static_cast<const std::byte*>(numeric->data()),
                                             static_cast<const std::byte*>(numeric->data()) + numeric->nbytes()) ==
                      expected);
                return;
            }
            std::visit(
                [&](const auto& rows)
                {
                    using Rows = std::decay_t<decltype(rows)>;
                    if constexpr (!std::is_same_v<Rows, array::Array>)
                    {
                        auto expected = std::get<Rows>(first);
                        const auto& next = std::get<Rows>(second);
                        expected.insert(expected.end(), next.begin(), next.end());
                        CHECK(rows == expected);
                    }
                },
                together);
        };
        // Every pair of different layouts is refused in either order, also after several prims of one layout.
        const auto refuses = [&](const std::vector<std::string>& paths, const std::string& attribute)
        {
            try
            {
                getPrimAttributeValues(stage, paths, attribute);
                FAIL_CHECK("A read of values of different types must fail");
            }
            catch (const isaacsim::common::interfaces::StatusError& error)
            {
                // Unlike arrays of different lengths, values of different types do not form rows of one attribute.
                CHECK(error.getStatus().code == isaacsim::common::interfaces::StatusCode::eInvalidArgument);
                CHECK_FALSE(isaacsim::common::interfaces::details::isIncompatibleRows(error.getStatus()));
                CHECK(std::get<std::string>(error.getStatus().details.at("attribute")) == attribute);
            }
        };
        for (size_t i = 0; i < types.size(); ++i)
        {
            for (size_t j = 0; j < types.size(); ++j)
            {
                if (types[i].layout == types[j].layout)
                {
                    readsAsAlone(i, j);
                    continue;
                }
                CAPTURE(types[i].name);
                CAPTURE(types[j].name);
                refuses({ p(i), p(j) }, "v");
                refuses({ p(i), q(i), p(j) }, "v");
            }
        }

        // Attributes created with a declared type keep it. Tokens, path expressions and 64-bit integers share an
        // element type, so only their semantics tell them apart; strings are stored as bytes.
        const std::vector<std::tuple<std::string, std::string, AttributeValues>> declared = {
            { "/P0", "token", std::vector<std::string>{ "t" } },
            { "/Q0", "pathExpression", std::vector<std::string>{ "/World" } },
            { "/P1", "string", std::vector<std::string>{ "s" } },
            { "/Q1", "uint64", array::Array(std::vector<uint64_t>{ 7 }) },
        };
        for (const auto& [path, type, value] : declared)
        {
            CAPTURE(type);
            REQUIRE(createPrimAttribute(stage, path, "w", type));
            REQUIRE(setPrimAttributeValues(stage, { path }, "w", value) == std::vector<bool>{ true });
            CHECK(getPrimAttributeValues(stage, { path }, "w").index() == value.index());
        }
        for (const auto& first : declared)
        {
            for (const auto& other : declared)
            {
                if (std::get<0>(first) != std::get<0>(other))
                {
                    CAPTURE(std::get<1>(first));
                    CAPTURE(std::get<1>(other));
                    refuses({ std::get<0>(first), std::get<0>(other) }, "w");
                }
            }
        }

        // A prim without the attribute makes the read empty, as it does for arrays of different lengths.
        CHECK(std::get<std::vector<std::string>>(getPrimAttributeValues(stage, { p(0), p(5), "/Without" }, "v")).empty());
        CHECK(std::get<std::vector<std::string>>(getPrimAttributeValues(stage, { "/Without", p(5), p(0) }, "v")).empty());

        REQUIRE(closeStage(stage));
    }

    // Known issue in native OVStage: a multi-prim ovstage_read_attributes() labels a population-published schema
    // fallback with the element type of another selected prim's stored value, or leaves its row out. The case fails
    // only on that exact outcome, so should_fail() reports any other one, such as the refusal a native fix gives values
    // of different types, as "Should have failed"; then check that refusal as the test above does, without
    // should_fail().
    TEST_CASE("getPrimAttributeValues refuses a stored value beside a schema fallback of another type" *
              doctest::should_fail())
    {
        const int64_t stage = importStageFromString(R"usd(#usda 1.0
def Xform "X" {
    int inputs:angle = 3
}
def DistantLight "L" {
}
)usd");
        if (stage < 0)
        {
            return;
        }
        // DistantLight declares float inputs:angle = 0.53, which population stores for /L.
        try
        {
            const auto values = getPrimAttributeValues(stage, { "/X", "/L" }, "inputs:angle");
            const auto* numeric = std::get_if<array::Array>(&values);
            if (numeric && numeric->dtype() == array::Dtype::Int32() &&
                numeric->flatten().get<std::vector<int32_t>>() == std::vector<int32_t>{ 3, 1057467924 })
            {
                FAIL_CHECK("OVStage returns /L's float 0.53 as int32 1057467924, its bits, instead of refusing the read");
            }
        }
        catch (const std::exception&)
        {
            // Any refusal is another outcome than the known one: the case passes, so should_fail() reports it.
        }
        closeStage(stage);
    }

    TEST_CASE("setPrimAttributeValues writes one array per prim, by the shape of the values")
    {
        const auto stage = importStageFromString(R"usd(#usda 1.0
def Mesh "A" {
    point3f[] points = [(1, 2, 3)]
    int[] samples = [1]
    texCoord2f[] uvs = [(1, 2)]
    quatf[] rotations = [(1, 0, 0, 0)]
    matrix4d[] frames = [((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))]
}
def Points "P" {
    point3f[] points = [(4, 5, 6)]
    int[] samples = [2]
    texCoord2f[] uvs = [(3, 4)]
    quatf[] rotations = [(1, 0, 0, 0)]
    matrix4d[] frames = [((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))]
}
def Mesh "B" {
    point3f[] points = [(7, 8, 9)]
    int[] samples = [3]
    texCoord2f[] uvs = [(5, 6)]
    quatf[] rotations = [(1, 0, 0, 0)]
    matrix4d[] frames = [((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))]
}
)usd");
        REQUIRE(stage >= 0);
        using Paths = std::vector<std::string>;
        const auto readPrim = [stage](const std::string& path, const std::string& attribute)
        { return std::get<array::Array>(getPrimAttributeValues(stage, { path }, attribute)); };
        const auto range = [](int64_t count)
        {
            std::vector<float> values(static_cast<size_t>(count));
            std::iota(values.begin(), values.end(), 10.0f);
            return array::Array(values);
        };

        SUBCASE("Every layout of whole elements stores each prim's row, in path order, across prim types")
        {
            const Paths paths{ "/B", "/A", "/P" };
            // Two points per prim, as (prims, points, 3) and flattened to (prims, 6); an int[] row as (prims, K) and
            // as its read shape (prims, K, 1); empty arrays; and elements of two, four and sixteen values, matrices
            // also as (prims, K, 4, 4).
            const std::tuple<const char*, std::vector<int64_t>, int64_t> layouts[] = {
                { "points", { 3, 2, 3 }, 6 },     { "points", { 3, 6 }, 6 },      { "points", { 3, 0, 3 }, 0 },
                { "samples", { 3, 4 }, 4 },       { "samples", { 3, 2, 1 }, 2 },  { "samples", { 3, 0 }, 0 },
                { "uvs", { 3, 2, 2 }, 4 },        { "uvs", { 3, 6 }, 6 },         { "rotations", { 3, 2, 4 }, 8 },
                { "frames", { 3, 1, 4, 4 }, 16 }, { "frames", { 3, 2, 16 }, 32 }, { "frames", { 3, 16 }, 16 },
            };
            for (const auto& [attribute, shape, rowSize] : layouts)
            {
                CAPTURE(attribute);
                CAPTURE(array::Shape(shape).toString());
                const auto values = range(3 * rowSize).reshape(array::Shape(shape));
                REQUIRE(setPrimAttributeValues(stage, paths, attribute, values) == std::vector<bool>{ true, true, true });
                for (size_t prim = 0; prim < paths.size(); ++prim)
                {
                    const auto stored = readPrim(paths[prim], attribute);
                    CHECK(stored.size() == static_cast<size_t>(rowSize));
                    CHECK(stored.flatten().get<std::vector<float>>() ==
                          values.at(static_cast<int64_t>(prim)).flatten().get<std::vector<float>>());
                }
            }
            // What a multi-prim read returns writes back unchanged.
            const auto read = std::get<array::Array>(getPrimAttributeValues(stage, paths, "points"));
            REQUIRE(setPrimAttributeValues(stage, { "/P", "/B", "/A" }, "points", read) ==
                    std::vector<bool>{ true, true, true });
            CHECK(std::get<array::Array>(getPrimAttributeValues(stage, { "/P", "/B", "/A" }, "points"))
                      .flatten()
                      .get<std::vector<float>>() == read.flatten().get<std::vector<float>>());
            // Broadcast values hold the same array for every prim.
            const auto shared = range(6).reshape(array::Shape{ 1, 2, 3 }).broadcastTo(array::Shape{ 3, 2, 3 });
            REQUIRE(setPrimAttributeValues(stage, paths, "points", shared) == std::vector<bool>{ true, true, true });
            for (const auto& path : paths)
            {
                CHECK(readPrim(path, "points").flatten().get<std::vector<float>>() ==
                      std::vector<float>{ 10, 11, 12, 13, 14, 15 });
            }
            // A 0-D value is one prim's array of one element.
            REQUIRE(setPrimAttributeValues(stage, { "/A" }, "samples", array::Array(int32_t{ 42 })) ==
                    std::vector<bool>{ true });
            CHECK(readPrim("/A", "samples").flatten().get<std::vector<int32_t>>() == std::vector<int32_t>{ 42 });
        }

        SUBCASE("Values that do not hold one row of whole elements per prim are refused, and nothing is written")
        {
            const Paths paths{ "/B", "/A" };
            REQUIRE(setPrimAttributeValues(stage, paths, "points", range(6).reshape(array::Shape{ 2, 1, 3 })) ==
                    std::vector<bool>{ true, true });
            REQUIRE(setPrimAttributeValues(stage, paths, "samples", range(2).reshape(array::Shape{ 2, 1 })) ==
                    std::vector<bool>{ true, true });
            // Rows that are not whole elements, or whose trailing axes are not one element even when their values
            // would divide into elements, more or fewer rows than prims, and flat values for several prims.
            const std::pair<const char*, std::vector<int64_t>> refused[] = {
                { "points", { 2, 5 } },     { "points", { 2, 4 } },
                { "points", { 2, 2, 2 } },  { "points", { 2, 1 } },
                { "points", { 2, 3, 2 } },  { "points", { 2, 6, 1 } },
                { "points", { 4, 3 } },     { "points", { 1, 6 } },
                { "points", { 6 } },        { "points", {} },
                { "samples", { 3, 2 } },    { "samples", { 4 } },
                { "samples", { 1, 4 } },    { "samples", {} },
                { "samples", { 2, 2, 2 } }, { "uvs", { 2, 3 } },
                { "uvs", { 2, 2, 3 } },     { "rotations", { 2, 2, 2 } },
                { "frames", { 2, 2, 8 } },  { "frames", { 2, 1, 2, 4 } },
            };
            const std::map<std::string, std::string> expected{
                { "points", "(2, K, 3) or (2, 3K)" },   { "samples", "(2, K)" },
                { "uvs", "(2, K, 2) or (2, 2K)" },      { "rotations", "(2, K, 4) or (2, 4K)" },
                { "frames", "(2, K, 16) or (2, 16K)" },
            };
            for (const auto& [attribute, shape] : refused)
            {
                const array::Shape valuesShape(shape);
                CAPTURE(attribute);
                CAPTURE(valuesShape.toString());
                const auto values = range(static_cast<int64_t>(valuesShape.size())).reshape(valuesShape);
                try
                {
                    setPrimAttributeValues(stage, paths, attribute, values);
                    FAIL_CHECK("A write of values that do not fit the prims must fail");
                }
                catch (const isaacsim::common::interfaces::StatusError& error)
                {
                    const auto& status = error.getStatus();
                    CHECK(status.code == isaacsim::common::interfaces::StatusCode::eInvalidArgument);
                    CHECK(status.message.find("'" + std::string(attribute) + "'") != std::string::npos);
                    CHECK(status.message.find(valuesShape.toString()) != std::string::npos);
                    CHECK(status.message.find(expected.at(attribute)) != std::string::npos);
                }
            }
            CHECK(
                std::get<array::Array>(getPrimAttributeValues(stage, paths, "points")).flatten().get<std::vector<float>>() ==
                std::vector<float>{ 10, 11, 12, 13, 14, 15 });
            CHECK(
                std::get<array::Array>(getPrimAttributeValues(stage, paths, "samples")).flatten().get<std::vector<float>>() ==
                std::vector<float>{ 10, 11 });
        }

        SUBCASE("Random layouts store each prim's row, and random misfits are refused")
        {
            // The reference splits the values by their first axis into rows of whole points, flat or of three values
            // per point; any other shape must be refused, including rows of pairs whose values would divide into
            // points.
            std::mt19937 random(20261125);
            const Paths prims{ "/A", "/P", "/B" };
            for (int round = 0; round < 200; ++round)
            {
                auto paths = prims;
                std::shuffle(paths.begin(), paths.end(), random);
                paths.resize(std::uniform_int_distribution<size_t>(1, prims.size())(random));
                const auto pathCount = static_cast<int64_t>(paths.size());
                const int64_t rowCount = std::uniform_int_distribution<int64_t>(1, 4)(random);
                const int64_t rowSize = std::uniform_int_distribution<int64_t>(0, 9)(random);
                const int64_t width =
                    std::array<int64_t, 3>{ 1, 2, 3 }[std::uniform_int_distribution<size_t>(0, 2)(random)];
                const auto shape = width == 1 || rowSize % width != 0 ? array::Shape{ rowCount, rowSize } :
                                                                        array::Shape{ rowCount, rowSize / width, width };
                const bool fits = rowCount == pathCount && rowSize % 3 == 0 && (shape.ndim() == 2 || width == 3);
                CAPTURE(round);
                CAPTURE(pathCount);
                CAPTURE(shape.toString());
                const auto values = range(rowCount * rowSize).reshape(shape);
                if (!fits)
                {
                    CHECK_THROWS_AS(setPrimAttributeValues(stage, paths, "points", values),
                                    isaacsim::common::interfaces::StatusError);
                    continue;
                }
                REQUIRE(setPrimAttributeValues(stage, paths, "points", values) == std::vector<bool>(paths.size(), true));
                for (size_t prim = 0; prim < paths.size(); ++prim)
                {
                    CHECK(readPrim(paths[prim], "points").flatten().get<std::vector<float>>() ==
                          values.at(static_cast<int64_t>(prim)).flatten().get<std::vector<float>>());
                }
            }
        }
        REQUIRE(closeStage(stage));
    }

    TEST_CASE("Numeric metadata keeps the arrayness it has on the stage")
    {
        const auto stage = createStage();
        for (const auto& path : { "/A", "/B", "/C", "/D" })
        {
            definePrim(stage, path, "Mesh");
            createPrimAttribute(stage, path, "normals", "normal3f[]");
        }
        using Floats = std::vector<std::vector<float>>;
        using Paths = std::vector<std::string>;
        const auto read = [stage](const Paths& paths, const std::string& key)
        { return getPrimPropertyMetadata(stage, paths, "normals", key); };
        const auto readNumbers = [&read](const Paths& paths, const std::string& key)
        { return std::get<array::Array>(read(paths, key)); };

        SUBCASE("A row of one element per prim is an array, and later prims keep the field an array")
        {
            REQUIRE(setPrimPropertyMetadata(stage, { "/A" }, "normals", "weights", array::Array(Floats{ { 0.5f } })));
            const auto one = readNumbers({ "/A" }, "weights");
            CHECK(one.shape().shape() == std::vector<int64_t>{ 1, 1, 1 });
            CHECK(one.flatten().get<std::vector<float>>() == std::vector<float>{ 0.5f });
            // Another prim's single row joins the array field.
            REQUIRE(setPrimPropertyMetadata(stage, { "/B" }, "normals", "weights", array::Array(Floats{ { 0.25f } })));
            CHECK(readNumbers({ "/B", "/A" }, "weights").flatten().get<std::vector<float>>() ==
                  std::vector<float>{ 0.25f, 0.5f });
            // What a read returns writes back to other prims, as (prims, 1, 1).
            REQUIRE(setPrimPropertyMetadata(
                stage, { "/C", "/D" }, "normals", "weights", readNumbers({ "/A", "/B" }, "weights")));
            const auto four = readNumbers({ "/A", "/B", "/C", "/D" }, "weights");
            CHECK(four.shape().shape() == std::vector<int64_t>{ 4, 1, 1 });
            CHECK(four.flatten().get<std::vector<float>>() == std::vector<float>{ 0.5f, 0.25f, 0.5f, 0.25f });
            // Beside a longer array it reads as an array of another length, not as values of another type.
            REQUIRE(
                setPrimPropertyMetadata(stage, { "/D" }, "normals", "weights", array::Array(Floats{ { 3.0f, 4.0f } })));
            try
            {
                read({ "/A", "/D" }, "weights");
                FAIL_CHECK("A read of metadata arrays of different lengths must fail");
            }
            catch (const isaacsim::common::interfaces::StatusError& error)
            {
                CHECK(isaacsim::common::interfaces::details::isIncompatibleRows(error.getStatus()));
            }
            // A new field written as read, (prims, K, 1), is an array too.
            REQUIRE(setPrimPropertyMetadata(
                stage, { "/A", "/B" }, "normals", "copied", readNumbers({ "/B", "/C" }, "weights")));
            CHECK(readNumbers({ "/B", "/A" }, "copied").shape().shape() == std::vector<int64_t>{ 2, 1, 1 });
        }

        SUBCASE("One value per prim is a scalar, and later prims keep the field a scalar")
        {
            REQUIRE(setPrimPropertyMetadata(
                stage, { "/A", "/B" }, "normals", "scale", array::Array(std::vector<float>{ 1.5f, 2.5f })));
            const auto scalars = readNumbers({ "/B", "/A" }, "scale");
            CHECK(scalars.shape().shape() == std::vector<int64_t>{ 2, 1 });
            CHECK(scalars.flatten().get<std::vector<float>>() == std::vector<float>{ 2.5f, 1.5f });
            // A row of one element, the shape a scalar field reads as, joins the scalar field.
            REQUIRE(setPrimPropertyMetadata(stage, { "/C" }, "normals", "scale", array::Array(Floats{ { 3.5f } })));
            REQUIRE(setPrimPropertyMetadata(stage, { "/D" }, "normals", "scale", readNumbers({ "/A" }, "scale")));
            const auto four = readNumbers({ "/A", "/B", "/C", "/D" }, "scale");
            CHECK(four.shape().shape() == std::vector<int64_t>{ 4, 1 });
            CHECK(four.flatten().get<std::vector<float>>() == std::vector<float>{ 1.5f, 2.5f, 3.5f, 1.5f });
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stage, { "/C" }, "normals", "scale", array::Array(Floats{ { 1.0f, 2.0f } })),
                std::invalid_argument);
        }

        SUBCASE("A field stored elsewhere on the stage refuses values of another kind")
        {
            using Strings = std::vector<std::string>;
            REQUIRE(setPrimPropertyMetadata(stage, { "/A" }, "normals", "label", Strings{ "a" }));
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stage, { "/B" }, "normals", "label", array::Array(std::vector<float>{ 1.0f })),
                std::invalid_argument);
            CHECK_THROWS_AS(setPrimPropertyMetadata(
                                stage, { "/B" }, "normals", "label", std::vector<Strings>{ Strings{ "a", "b" } }),
                            std::invalid_argument);
            REQUIRE(setPrimPropertyMetadata(stage, { "/B" }, "normals", "label", Strings{ "b" }));
            CHECK(std::get<Strings>(read({ "/B", "/A" }, "label")) == Strings{ "b", "a" });

            REQUIRE(setPrimPropertyMetadata(stage, { "/A" }, "normals", "count", array::Array(std::vector<int32_t>{ 3 })));
            CHECK_THROWS_AS(setPrimPropertyMetadata(stage, { "/B" }, "normals", "count", Strings{ "three" }),
                            std::invalid_argument);
            CHECK_THROWS_AS(
                setPrimPropertyMetadata(stage, { "/B" }, "normals", "count", std::vector<Strings>{ Strings{ "three" } }),
                std::invalid_argument);
            REQUIRE(setPrimPropertyMetadata(stage, { "/B" }, "normals", "count", array::Array(std::vector<int32_t>{ 4 })));
            CHECK(readNumbers({ "/A", "/B" }, "count").flatten().get<std::vector<int32_t>>() ==
                  std::vector<int32_t>{ 3, 4 });
        }

        SUBCASE("A field that only some prims store reads as an empty list")
        {
            REQUIRE(setPrimPropertyMetadata(stage, { "/A" }, "normals", "only", array::Array(Floats{ { 1.0f } })));
            CHECK(std::get<std::vector<std::string>>(read({ "/A", "/B" }, "only")).empty());
            CHECK(std::get<std::vector<std::string>>(read({ "/B", "/A" }, "only")).empty());
            REQUIRE(setPrimPropertyMetadata(stage, { "/A" }, "normals", "onlyText", std::vector<std::string>{ "a" }));
            CHECK(std::get<std::vector<std::string>>(read({ "/A", "/B" }, "onlyText")).empty());
            // A field no prim stores reads as empty strings.
            CHECK(std::get<std::vector<std::string>>(read({ "/A", "/B" }, "absent")) ==
                  std::vector<std::string>{ "", "" });
        }
        REQUIRE(closeStage(stage));
    }

    TEST_CASE("getPrimAttributeValues decodes OVStage asset IDs")
    {
        const std::string usdPath =
            isaacsim::common::test::resolveResourcePath("isaacsim.usd.ovstage", "attributes.usda");
        const int64_t stageId = openStage(usdPath);

        CHECK_EQ(std::get<std::vector<std::string>>(getPrimAttributeValues(stageId, { "/Prim" }, "attribute:Asset")),
                 std::vector<std::string>{ "./variant.usda" });
        CHECK_EQ(std::get<std::vector<std::vector<std::string>>>(
                     getPrimAttributeValues(stageId, { "/Prim" }, "attribute:AssetArray")),
                 (std::vector<std::vector<std::string>>{ { "./variant.usda" } }));

        closeStage(stageId);
    }
}

TEST_CASE("Author token and asset array rows")
{
    const auto stage = createStage();
    for (const auto& path : { "/A", "/B" })
    {
        definePrim(stage, path);
    }
    for (const auto& type : { "token[]", "asset[]" })
    {
        for (const auto& path : { "/A", "/B" })
        {
            createPrimAttribute(stage, path, "values", type);
        }
        const std::vector<std::vector<std::string>> rows{ { "/Coordinates", "/Counts" }, {} };
        CHECK(setPrimAttributeValues(stage, { "/A", "/B" }, "values", rows) == std::vector<bool>{ true, true });
        CHECK(std::get<std::vector<std::vector<std::string>>>(getPrimAttributeValues(stage, { "/A", "/B" }, "values")) ==
              rows);
        const std::vector<std::vector<std::string>> replacement{ {}, { "/replacement" } };
        CHECK(setPrimAttributeValues(stage, { "/A", "/B" }, "values", replacement) == std::vector<bool>{ true, true });
        CHECK(std::get<std::vector<std::vector<std::string>>>(getPrimAttributeValues(stage, { "/A", "/B" }, "values")) ==
              replacement);
        CHECK(createPrimAttribute(stage, "/A", "values", type));
        for (const auto& path : { "/A", "/B" })
        {
            removePrimAttribute(stage, path, "values");
        }
    }
    createPrimAttribute(stage, "/A", "scalar", "token");
    CHECK_THROWS_AS(
        setPrimAttributeValues(stage, { "/A" }, "scalar", std::vector<std::vector<std::string>>{ { "a", "b" } }),
        std::invalid_argument);
    closeStage(stage);
}

TEST_CASE("Numeric writes convert to the declared column type")
{
    const auto stage = createStage();
    const std::vector<std::string> paths{ "/A", "/B" };
    for (const auto& path : paths)
    {
        definePrim(stage, path);
    }
    for (const auto& type : { "float", "float[]", "float3", "float3[]" })
    {
        for (const auto& path : paths)
        {
            createPrimAttribute(stage, path, "value", type);
        }
        const int64_t width = std::string(type).find('3') == std::string::npos ? 1 : 3;
        const auto input = array::Array(std::vector<double>{ 1.25, 2.5 })
                               .reshape(array::Shape({ 2, 1 }))
                               .broadcastTo(array::Shape(std::vector<int64_t>{ 2, width }));
        REQUIRE(setPrimAttributeValues(stage, paths, "value", input) == std::vector<bool>{ true, true });
        const auto output = std::get<array::Array>(getPrimAttributeValues(stage, paths, "value"));
        CHECK(output.dtype() == array::Dtype::Float32());
        CHECK(output.flatten().get<std::vector<float>>() ==
              input.toDtype(array::Dtype::Float32()).flatten().get<std::vector<float>>());
        for (const auto& path : paths)
        {
            removePrimAttribute(stage, path, "value");
        }
    }
    closeStage(stage);
}

TEST_CASE("A batch write refuses a prim declared with a type the stored values do not share")
{
    // /A holds imported values, without type records; /B and /C declare types without values.
    const auto stage = importStageFromString(R"usd(#usda 1.0
def Xform "A"
{
    double d = 1
    float f = 1
    float3 c = (1, 2, 3)
    bool b = 1
    token t = "a"
    token[] ts = ["a", "b"]
}
def Xform "B" {}
def Xform "C" {}
)usd");
    REQUIRE(stage >= 0);
    // A declaration whose type is stored differently, or names another type in the same storage, such as a timecode
    // or a color, refuses the write, which leaves the declaration as it was.
    const std::vector<std::tuple<std::string, std::string,
                                 std::variant<array::Array, std::vector<std::string>, std::vector<std::vector<std::string>>>>>
        refused{
            { "f", "double", array::Array(std::vector<double>{ 2.0, 3.0 }) },
            { "d", "timecode", array::Array(std::vector<double>{ 2.0, 3.0 }) },
            { "c", "color3f", array::Array(std::vector<std::vector<float>>{ { 1, 1, 1 }, { 2, 2, 2 } }) },
            { "t", "string", std::vector<std::string>{ "a", "b" } },
            { "ts", "asset[]", std::vector<std::vector<std::string>>{ { "a" }, { "b" } } },
        };
    for (const auto& [name, type, values] : refused)
    {
        CAPTURE(name);
        REQUIRE(createPrimAttribute(stage, "/B", name, type));
        std::visit(
            [&](const auto& rows) {
                CHECK_THROWS_AS(setPrimAttributeValues(stage, { "/A", "/B" }, name, rows), std::invalid_argument);
            },
            values);
        CHECK_EQ(getPrimAttributeTypeName(stage, "/B", name), type);
        CHECK_FALSE(hasPrimAttributeValue(stage, "/B", name));
    }
    // A declaration of the stored type takes the write and keeps its type.
    REQUIRE(createPrimAttribute(stage, "/C", "d", "double"));
    REQUIRE(createPrimAttribute(stage, "/C", "b", "bool"));
    REQUIRE(setPrimAttributeValues(stage, { "/C", "/A" }, "d", array::Array(std::vector<double>{ 2.0, 3.0 })) ==
            std::vector<bool>{ true, true });
    REQUIRE(setPrimAttributeValues(
                stage, { "/A", "/C" }, "b", array::Array(std::vector<uint8_t>{ 0, 1 }, array::Dtype::Bool())) ==
            std::vector<bool>{ true, true });
    CHECK_EQ(getPrimAttributeTypeName(stage, "/C", "d"), "double");
    CHECK_EQ(getPrimAttributeTypeName(stage, "/C", "b"), "bool");
    closeStage(stage);
}

TEST_CASE("Attribute value presence includes empty values and populated defaults")
{
    const auto stage = importStageFromString(R"usd(#usda 1.0
def OmniLidar "Populated" (prepend apiSchemas = ["OmniSensorGenericLidarWpmAPI"]) {}
)usd");
    REQUIRE(stage >= 0);
    definePrim(stage, "/Authored", "OmniLidar");
    REQUIRE(applyApi(stage, "/Authored", "OmniSensorGenericLidarWpmAPI"));
    CHECK(hasPrimAttributeValue(stage, "/Populated", "omni:sensor:frameRate"));
    CHECK_FALSE(hasPrimAttributeValue(stage, "/Authored", "omni:sensor:frameRate"));
    CHECK_FALSE(hasPrimAttributeValue(stage, "/Authored", "missing"));
    // A created attribute has no value until its first write, which may be false, zero or empty.
    const std::tuple<const char*, const char*, AttributeValues> attributes[] = {
        { "falseValue", "bool", array::Array(std::vector<uint8_t>{ 0 }, array::Dtype::Bool()) },
        { "zeroValue", "float", array::Array(std::vector<float>{ 0.0f }) },
        { "emptyString", "string", std::vector<std::string>{ "" } },
        { "emptyNumbers", "float[]", array::zeros(array::Shape{ 1, 0 }, array::Dtype::Float32()) },
        { "emptyTokens", "token[]", std::vector<std::vector<std::string>>{ {} } },
    };
    for (const auto& [name, type, value] : attributes)
    {
        CAPTURE(name);
        REQUIRE(createPrimAttribute(stage, "/Authored", name, type));
        CHECK_FALSE(hasPrimAttributeValue(stage, "/Authored", name));
        CHECK(setPrimAttributeValues(stage, { "/Authored" }, name, value) == std::vector<bool>{ true });
        CHECK(hasPrimAttributeValue(stage, "/Authored", name));
        CHECK_EQ(getPrimAttributeTypeName(stage, "/Authored", name), type);
        REQUIRE(removePrimAttribute(stage, "/Authored", name));
        CHECK_FALSE(hasPrimAttributeValue(stage, "/Authored", name));
        CHECK_THROWS_AS(
            getPrimAttributeTypeName(stage, "/Authored", name), isaacsim::common::exceptions::AttributeNameError);
    }
    REQUIRE(setPrimRelationshipTargets(stage, "/Authored", "test:relationship", { "/Populated" }));
    CHECK_FALSE(hasPrimAttributeValue(stage, "/Authored", "test:relationship"));
    CHECK_THROWS_AS(hasPrimAttributeValue(stage, "/Missing", "missing"), isaacsim::common::exceptions::PrimPathError);
    REQUIRE(closeStage(stage));
}

TEST_CASE("Two threads author one stage at once, and each reads its own writes")
{
    // Each write reserves an ordinal and seals it; a later ordinal sealed first would hide an earlier write.
    const auto stage = importStageFromString(R"usd(#usda 1.0
def Xform "A"
{
    double weight = 0
}
def Xform "B"
{
    double weight = 0
}
)usd");
    REQUIRE(stage >= 0);
    constexpr int kWrites = 300;
    std::atomic<int> failures{ 0 };
    const auto author = [&](const std::string& path)
    {
        for (int value = 1; value <= kWrites; ++value)
        {
            const auto written = setPrimAttributeValues(
                stage, { path }, "weight", array::Array(std::vector<double>{ static_cast<double>(value) }));
            const auto read = std::get<array::Array>(getPrimAttributeValues(stage, { path }, "weight"));
            if (written != std::vector<bool>{ true } ||
                read.flatten().get<std::vector<double>>() != std::vector<double>{ static_cast<double>(value) })
            {
                ++failures;
            }
        }
    };
    std::thread first(author, "/A");
    std::thread second(author, "/B");
    first.join();
    second.join();
    CHECK_EQ(failures.load(), 0);
    REQUIRE(closeStage(stage));
}

TEST_CASE("Each kind of authoring call serializes with another thread's attribute writes, and reads its own write back")
{
    // One thread writes /A's weight while the other authors /B with one kind of call; each checks it reads its own
    // write back. An authoring call that reserved its ordinal outside the stage's authoring lock could be sealed after
    // a later one, so one of the two writes would be hidden or fail.
    const auto stage = importStageFromString(R"usd(#usda 1.0
def Xform "A"
{
    double weight = 0
}
def Xform "B"
{
    double weight = 0
}
)usd");
    REQUIRE(stage >= 0);
    createPrimAttribute(stage, "/B", "weight:usd-metadata:documentation", "string");
    const auto doubles = [](const array::Array& values) { return values.flatten().get<std::vector<double>>(); };
    const auto translation = [](double x) {
        return array::Array(std::vector<double>{ x, 0, 0 }).reshape(array::Shape({ 1, 3 }));
    };
    // One step of the kind under test, given the iteration; true when the call read its own write back.
    std::function<bool(int)> step;
    SUBCASE("definePrim and removePrim")
    {
        step = [&](int)
        {
            definePrim(stage, "/B/Child", "Xform");
            const bool defined = isPrimValid(stage, "/B/Child");
            return removePrim(stage, "/B/Child") && defined && !isPrimValid(stage, "/B/Child");
        };
    }
    SUBCASE("applyApi and removeApi")
    {
        step = [&](int)
        {
            const bool applied =
                applyApi(stage, "/B", "PhysicsRigidBodyAPI") && hasApi(stage, "/B", "PhysicsRigidBodyAPI");
            return applied && removeApi(stage, "/B", "PhysicsRigidBodyAPI") &&
                   !hasApi(stage, "/B", "PhysicsRigidBodyAPI");
        };
    }
    SUBCASE("createPrimAttribute and removePrimAttribute")
    {
        step = [&](int)
        {
            const bool created = createPrimAttribute(stage, "/B", "extra", "double") &&
                                 getPrimAttributeTypeName(stage, "/B", "extra") == "double";
            const auto listed = [&]
            {
                const auto names = getPrimAttributeNames(stage, "/B");
                return std::find(names.begin(), names.end(), "extra") != names.end();
            };
            // A declared attribute is listed once it holds a value.
            const bool written =
                setPrimAttributeValues(stage, { "/B" }, "extra", array::Array(std::vector<double>{ 1.0 })) ==
                    std::vector<bool>{ true } &&
                listed();
            const bool removed = removePrimAttribute(stage, "/B", "extra");
            return created && written && removed && !listed();
        };
    }
    SUBCASE("setPrimRelationshipTargets")
    {
        step = [&](int value)
        {
            const std::vector<std::string> targets{ value % 2 == 0 ? "/A" : "/B" };
            return setPrimRelationshipTargets(stage, "/B", "test:target", targets) &&
                   getPrimRelationshipTargets(stage, "/B", "test:target") == targets;
        };
    }
    SUBCASE("setPrimPropertyMetadata")
    {
        step = [&](int value)
        {
            const std::vector<std::string> text{ std::to_string(value) };
            return setPrimPropertyMetadata(stage, { "/B" }, "weight", "documentation", text) &&
                   std::get<std::vector<std::string>>(
                       getPrimPropertyMetadata(stage, { "/B" }, "weight", "documentation")) == text;
        };
    }
    SUBCASE("setXformLocalScales")
    {
        step = [&](int value)
        {
            const auto scales =
                array::Array(std::vector<double>{ static_cast<double>(value), 1, 1 }).reshape(array::Shape({ 1, 3 }));
            setXformLocalScales(stage, { "/B" }, scales);
            return doubles(getXformLocalScales(stage, { "/B" })) == doubles(scales);
        };
    }
    SUBCASE("setXformLocalPoses")
    {
        step = [&](int value)
        {
            setXformLocalPoses(stage, { "/B" }, translation(value));
            return doubles(std::get<0>(getXformLocalPoses(stage, { "/B" }))) == doubles(translation(value));
        };
    }
    SUBCASE("setXformWorldPoses")
    {
        step = [&](int value)
        {
            setXformWorldPoses(stage, { "/B" }, translation(value));
            return doubles(std::get<0>(getXformWorldPoses(stage, { "/B" }))) == doubles(translation(value));
        };
    }
    SUBCASE("setXformLocalMatrices")
    {
        step = [&](int value)
        {
            std::vector<double> matrix{ 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
            matrix[12] = value;
            const auto matrices = array::Array(matrix).reshape(array::Shape({ 1, 16 }));
            setXformLocalMatrices(stage, { "/B" }, matrices);
            return doubles(getXformLocalMatrices(stage, { "/B" })) == matrix;
        };
    }
    SUBCASE("setXformResetXformStacks")
    {
        step = [&](int value)
        {
            const std::vector<bool> resets{ value % 2 == 0 };
            setXformResetXformStacks(stage, { "/B" }, resets);
            return getXformResetXformStacks(stage, { "/B" }) == resets;
        };
    }
    REQUIRE(step);
    constexpr int kWrites = 1000;
    std::atomic<int> weightFailures{ 0 };
    std::atomic<int> kindFailures{ 0 };
    std::thread weights(
        [&]
        {
            for (int value = 1; value <= kWrites; ++value)
            {
                try
                {
                    const auto written = setPrimAttributeValues(
                        stage, { "/A" }, "weight", array::Array(std::vector<double>{ static_cast<double>(value) }));
                    const auto read = std::get<array::Array>(getPrimAttributeValues(stage, { "/A" }, "weight"));
                    if (written != std::vector<bool>{ true } ||
                        read.flatten().get<std::vector<double>>() != std::vector<double>{ static_cast<double>(value) })
                    {
                        ++weightFailures;
                    }
                }
                catch (const std::exception&)
                {
                    ++weightFailures;
                }
            }
        });
    std::thread kind(
        [&]
        {
            for (int value = 1; value <= kWrites; ++value)
            {
                try
                {
                    if (!step(value))
                    {
                        ++kindFailures;
                    }
                }
                catch (const std::exception&)
                {
                    ++kindFailures;
                }
            }
        });
    weights.join();
    kind.join();
    CHECK_EQ(weightFailures.load(), 0);
    CHECK_EQ(kindFailures.load(), 0);
    REQUIRE(closeStage(stage));
}

TEST_CASE("Two threads applying schemas to one prim keep each other's schemas")
{
    // applyApi() and removeApi() read the prim's applied schemas and write the edited list; a read outside the
    // stage's authoring scope could take the list from before the other thread's change and drop that change.
    const auto stage = importStageFromString("#usda 1.0\ndef Xform \"B\"\n{\n}\n");
    REQUIRE(stage >= 0);
    constexpr int kRounds = 500;
    std::atomic<int> lost{ 0 };
    const auto author = [&](const std::string& schema)
    {
        for (int round = 0; round < kRounds; ++round)
        {
            try
            {
                // removeApi() finds the schema only in the list as the stage holds it, so a schema the other thread's
                // write dropped is reported as not applied.
                if (!applyApi(stage, "/B", schema) || !removeApi(stage, "/B", schema))
                {
                    ++lost;
                }
            }
            catch (const std::exception&)
            {
                ++lost;
            }
        }
    };
    std::thread first(author, "PhysicsRigidBodyAPI");
    std::thread second(author, "PhysicsMassAPI");
    first.join();
    second.join();
    CHECK_EQ(lost.load(), 0);
    CHECK(getAppliedSchemas(stage, "/B").empty());
    REQUIRE(closeStage(stage));
}

TEST_CASE("An attribute author and a world state's exclusive publication of one stage keep each other's writes")
{
    // publishExclusive() reads the write floor and seals the next ordinal; an author that reserved an ordinal and had
    // not sealed it yet would collide with it, failing one of the two writes or hiding the author's.
    const auto stage = importStageFromString(R"usd(#usda 1.0
def Xform "A"
{
    double weight = 0
}
def Xform "B"
{
}
)usd");
    REQUIRE(stage >= 0);
    auto created = WorldState::create(stage);
    REQUIRE(created.hasValue());
    auto world = std::move(created.getValue());
    constexpr int kWrites = 400;
    std::atomic<int> authorFailures{ 0 };
    std::atomic<int> publicationFailures{ 0 };
    std::thread author(
        [&]
        {
            for (int value = 1; value <= kWrites; ++value)
            {
                try
                {
                    const auto written = setPrimAttributeValues(
                        stage, { "/A" }, "weight", array::Array(std::vector<double>{ static_cast<double>(value) }));
                    const auto read = std::get<array::Array>(getPrimAttributeValues(stage, { "/A" }, "weight"));
                    if (written != std::vector<bool>{ true } ||
                        read.flatten().get<std::vector<double>>() != std::vector<double>{ static_cast<double>(value) })
                    {
                        ++authorFailures;
                    }
                }
                catch (const std::exception&)
                {
                    ++authorFailures;
                }
            }
        });
    std::thread publisher(
        [&]
        {
            for (int value = 1; value <= kWrites; ++value)
            {
                const auto rows = isaacsim::common::interfaces::Values(isaacsim::common::interfaces::Values::ArrayList{
                    array::Array(std::vector<float>(3, static_cast<float>(value))).reshape(array::Shape({ 1, 3 })),
                    array::Array(std::vector<float>(2, static_cast<float>(value))).reshape(array::Shape({ 1, 2 })) });
                const auto published = world->publishExclusive(
                    [&](uint64_t ordinal)
                    { return world->write(isaacsim::common::interfaces::Query("/B"), "multi", rows, ordinal); },
                    SealedWrites::eWorldStateOnly);
                if (!published)
                {
                    ++publicationFailures;
                }
            }
        });
    author.join();
    publisher.join();
    CHECK_EQ(authorFailures.load(), 0);
    CHECK_EQ(publicationFailures.load(), 0);
    world.reset();
    REQUIRE(closeStage(stage));
}
