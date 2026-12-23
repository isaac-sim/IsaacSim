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
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

using namespace isaacsim::common::interfaces;

namespace
{

std::size_t countPaths(const Query& paths)
{
    const auto* list = details::QueryAccess::pathList(paths);
    return list ? list->size() : 1;
}

// Records the arguments and order of calls to check how the declarations resolve.
class RecordingPrim : public IPrim
{
public:
    std::optional<std::string> lastInstanceName;
    std::vector<std::string> calls;

    Result<std::vector<VariantSets>> getVariantSets(const Query& paths) const override
    {
        return std::vector<VariantSets>(countPaths(paths), VariantSets{ { "color", { "red", "blue" } } });
    }

    Result<std::vector<VariantSelection>> getVariantSelection(const Query& paths) const override
    {
        return std::vector<VariantSelection>(countPaths(paths), VariantSelection{ { "color", "red" } });
    }

    Result<void> setVariantSelection(const Query& /*paths*/, const VariantSelection& /*variants*/) override
    {
        calls.emplace_back("setVariantSelection");
        return {};
    }

    Result<std::vector<bool>> applyApi(const Query& paths,
                                       std::string_view /*schemaType*/,
                                       std::optional<std::string_view> instanceName = std::nullopt) override
    {
        lastInstanceName = instanceName;
        return std::vector<bool>(countPaths(paths), true);
    }

    Result<std::vector<bool>> removeApi(const Query& paths,
                                        std::string_view /*schemaType*/,
                                        std::optional<std::string_view> instanceName = std::nullopt) override
    {
        lastInstanceName = instanceName;
        return std::vector<bool>(countPaths(paths), true);
    }

    Result<std::vector<bool>> isA(const Query& paths, std::string_view schemaType) const override
    {
        return std::vector<bool>(countPaths(paths), schemaType == "Xformable");
    }

    Result<std::vector<bool>> hasApi(const Query& paths,
                                     std::string_view /*schemaType*/,
                                     std::optional<std::string_view> instanceName = std::nullopt) const override
    {
        return std::vector<bool>(countPaths(paths), instanceName.has_value());
    }

    Result<void> definePrim(const Query& /*paths*/, std::string_view /*typeName*/) override
    {
        calls.emplace_back("definePrim");
        return {};
    }

    Result<void> removePrim(const Query& /*paths*/) override
    {
        calls.emplace_back("removePrim");
        return {};
    }

    Result<void> movePrim(std::string_view /*from*/, std::string_view /*to*/) override
    {
        calls.emplace_back("movePrim");
        return {};
    }

    Result<void> createPrimAttribute(const Query& /*paths*/,
                                     std::string_view /*attribute*/,
                                     std::string_view /*typeName*/) override
    {
        calls.emplace_back("createPrimAttribute");
        return {};
    }

    Result<void> removePrimAttribute(const Query& /*paths*/, std::string_view /*attribute*/) override
    {
        calls.emplace_back("removePrimAttribute");
        return {};
    }

    Result<std::vector<AttributeConnections>> getPrimAttributeConnections(const Query& paths,
                                                                          std::string_view /*attribute*/) const override
    {
        return std::vector<AttributeConnections>(countPaths(paths), AttributeConnections{ "/Shader.outputs:out" });
    }

    Result<void> setPrimAttributeConnections(const Query& /*paths*/,
                                             std::string_view /*attribute*/,
                                             const std::vector<AttributeConnections>& /*sources*/) override
    {
        calls.emplace_back("setPrimAttributeConnections");
        return {};
    }
};

} // namespace

TEST_SUITE("IPrim")
{
    TEST_CASE("prim and attribute edits resolve through the interface")
    {
        RecordingPrim recorder;
        IPrim& interface = recorder;

        const std::vector<std::string> paths{ "/a", "/b" };
        CHECK(interface.setVariantSelection(paths, { { "color", "blue" } }).hasValue());
        CHECK(interface.definePrim("/World/box", "Cube").hasValue());
        CHECK(interface.movePrim("/World/box", "/World/crate").hasValue());
        CHECK(interface.createPrimAttribute("/World/crate", "mass", "float").hasValue());
        CHECK(interface.removePrimAttribute("/World/crate", "mass").hasValue());
        CHECK(interface.setPrimAttributeConnections("/World/crate", "outputs:surface", { { "/Shader.outputs:out" } })
                  .hasValue());
        CHECK(interface.removePrim("/World/crate").hasValue());
        CHECK_EQ(recorder.calls,
                 std::vector<std::string>{ "setVariantSelection", "definePrim", "movePrim", "createPrimAttribute",
                                           "removePrimAttribute", "setPrimAttributeConnections", "removePrim" });
    }

    TEST_CASE("API schema edits default to a single-apply schema and return one flag per path")
    {
        RecordingPrim recorder;
        IPrim& interface = recorder;

        const Result<std::vector<bool>> applied =
            interface.applyApi(std::vector<std::string>{ "/a", "/b", "/a" }, "PhysicsRigidBodyAPI");
        REQUIRE(applied.hasValue());
        CHECK_EQ(applied.getValue().size(), 3);
        CHECK_FALSE(recorder.lastInstanceName.has_value());

        CHECK(interface.removeApi("/a", "PhysicsLimitAPI", "rotX").hasValue());
        CHECK_EQ(recorder.lastInstanceName, std::optional<std::string>("rotX"));
    }

    TEST_CASE("schema queries return one flag per path and keep the instance name default")
    {
        RecordingPrim recorder;
        const IPrim& interface = recorder;

        const Result<std::vector<bool>> types = interface.isA(std::vector<std::string>{ "/a", "/b" }, "Xformable");
        REQUIRE(types.hasValue());
        CHECK_EQ(types.getValue(), std::vector<bool>{ true, true });
        const Result<std::vector<bool>> single = interface.hasApi("/a", "PhysicsRigidBodyAPI");
        REQUIRE(single.hasValue());
        CHECK_EQ(single.getValue(), std::vector<bool>{ false });
        const Result<std::vector<bool>> multiple = interface.hasApi("/a", "PhysicsLimitAPI", "rotX");
        REQUIRE(multiple.hasValue());
        CHECK_EQ(multiple.getValue(), std::vector<bool>{ true });
    }

    TEST_CASE("connection queries return one source list per path")
    {
        RecordingPrim recorder;
        const IPrim& interface = recorder;

        const Result<std::vector<AttributeConnections>> connections =
            interface.getPrimAttributeConnections(std::vector<std::string>{ "/a", "/b" }, "outputs:surface");
        REQUIRE(connections.hasValue());
        CHECK_EQ(connections.getValue(), std::vector<AttributeConnections>(2, { "/Shader.outputs:out" }));
    }

    TEST_CASE("property metadata is not supported by default")
    {
        RecordingPrim recorder;
        IPrim& interface = recorder;

        const Result<Values> metadata = interface.getPrimPropertyMetadata({ "/a", "/b" }, "normals", "interpolation");
        REQUIRE_FALSE(metadata.hasValue());
        CHECK_EQ(metadata.getError().code, StatusCode::eNotSupported);
        const Result<void> written = interface.setPrimPropertyMetadata(
            std::vector<std::string>{ "/a" }, "normals", "interpolation", std::string("vertex"));
        REQUIRE_FALSE(written.hasValue());
        CHECK_EQ(written.getError().code, StatusCode::eNotSupported);
    }

    TEST_CASE("schema inspection is not supported by default")
    {
        const RecordingPrim recorder;
        const auto attributes = recorder.getSchemaAttributes("Cube", {});
        REQUIRE_FALSE(attributes);
        CHECK_EQ(attributes.getError().code, StatusCode::eNotSupported);
        CHECK_FALSE(attributes.getError().message.empty());
        const auto applicable = recorder.canApplyApiSchema("Cube", "PhysicsRigidBodyAPI");
        REQUIRE_FALSE(applicable);
        CHECK_EQ(applicable.getError().code, StatusCode::eNotSupported);
        CHECK_FALSE(applicable.getError().message.empty());
    }

    TEST_CASE("variant queries return one entry per path")
    {
        RecordingPrim recorder;
        const IPrim& interface = recorder;

        const Result<std::vector<VariantSets>> sets = interface.getVariantSets(std::vector<std::string>{ "/a", "/b" });
        REQUIRE(sets.hasValue());
        CHECK_EQ(sets.getValue().size(), 2);
        CHECK_EQ(sets.getValue()[0].at("color").size(), 2);

        const Result<std::vector<VariantSelection>> selection = interface.getVariantSelection("/a");
        REQUIRE(selection.hasValue());
        CHECK_EQ(selection.getValue().at(0).at("color"), "red");
    }
}
