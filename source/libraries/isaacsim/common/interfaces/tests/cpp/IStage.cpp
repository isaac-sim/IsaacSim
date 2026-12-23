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
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IPrim.hpp>
#include <isaacsim/common/interfaces/IStage.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::common::interfaces;

// A stage declares only its own operations: data access and prim authoring are separate interfaces.
static_assert(!std::is_base_of_v<IData, IStage>);
static_assert(!std::is_base_of_v<IPrim, IStage>);
static_assert(std::has_virtual_destructor_v<IStage>);

namespace
{

std::size_t countPaths(const Query& paths)
{
    const auto* list = details::QueryAccess::pathList(paths);
    return list ? list->size() : 1;
}

// Records the arguments of the last call to check how the declarations resolve. A stage implementation provides data
// access and prim authoring by also implementing IData and IPrim.
class RecordingStage : public IData, public IPrim, public IStage
{
public:
    bool created = false;
    std::string lastSource;
    std::optional<std::string> lastAssetBaseUri;
    std::vector<std::string> calls;
    Parameter lastParameter;

    Result<Values> read(const Query& paths,
                        std::string_view /*attribute*/,
                        std::optional<Timestamp> /*time*/ = std::nullopt) const override
    {
        return Values(Values::StringList(countPaths(paths), "value"));
    }

    Result<void> write(const Query& /*paths*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       std::optional<Timestamp> /*time*/ = std::nullopt) override
    {
        return {};
    }

    Result<void> create() override
    {
        calls.emplace_back("create()");
        return create(StageSource(std::string()));
    }

    Result<void> create(const StageSource& source) override
    {
        if (created)
        {
            return Unexpected(Status{ StatusCode::ePreconditionFailed, "already created" });
        }
        created = true;
        const auto* path = std::get_if<std::string>(&source);
        const auto* usd = std::get_if<SerializedUsd>(&source);
        lastSource = path ? *path : usd->contents;
        lastAssetBaseUri = usd ? usd->assetBaseUri : std::nullopt;
        return {};
    }

    Result<void> close() override
    {
        if (!created)
        {
            return Unexpected(Status{ StatusCode::ePreconditionFailed, "not created" });
        }
        created = false;
        return {};
    }

    Result<void> save() const override
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "no source file" });
    }

    Result<void> save(const StageSink& sink) const override
    {
        if (const auto* text = std::get_if<std::reference_wrapper<std::string>>(&sink))
        {
            text->get() = "#usda 1.0";
        }
        return {};
    }

    Result<void> addReferenceToStage(std::string_view /*usdPath*/,
                                     const Query& /*paths*/,
                                     std::string_view /*typeName*/) override
    {
        calls.emplace_back("addReferenceToStage");
        return {};
    }

    Result<void> setParameter(std::string_view /*provider*/, std::string_view /*name*/, Parameter value) override
    {
        lastParameter = std::move(value);
        return {};
    }

    Result<Parameter> getParameter(std::string_view /*provider*/, std::string_view name) const override
    {
        if (name != "known")
        {
            return Unexpected(Status{ StatusCode::eNotFound, "missing" });
        }
        return lastParameter;
    }

    Result<std::vector<VariantSets>> getVariantSets(const Query& paths) const override
    {
        return std::vector<VariantSets>(countPaths(paths));
    }

    Result<std::vector<VariantSelection>> getVariantSelection(const Query& paths) const override
    {
        return std::vector<VariantSelection>(countPaths(paths));
    }

    Result<void> setVariantSelection(const Query& /*paths*/, const VariantSelection& /*variants*/) override
    {
        return {};
    }

    Result<std::vector<bool>> applyApi(const Query& paths,
                                       std::string_view /*schemaType*/,
                                       std::optional<std::string_view> /*instanceName*/ = std::nullopt) override
    {
        return std::vector<bool>(countPaths(paths), true);
    }

    Result<std::vector<bool>> removeApi(const Query& paths,
                                        std::string_view /*schemaType*/,
                                        std::optional<std::string_view> /*instanceName*/ = std::nullopt) override
    {
        return std::vector<bool>(countPaths(paths), true);
    }

    Result<std::vector<bool>> isA(const Query& paths, std::string_view /*schemaType*/) const override
    {
        return std::vector<bool>(countPaths(paths), true);
    }

    Result<std::vector<bool>> hasApi(const Query& paths,
                                     std::string_view /*schemaType*/,
                                     std::optional<std::string_view> /*instanceName*/ = std::nullopt) const override
    {
        return std::vector<bool>(countPaths(paths), false);
    }

    Result<void> definePrim(const Query& /*paths*/, std::string_view /*typeName*/) override
    {
        calls.emplace_back("definePrim");
        return {};
    }

    Result<void> removePrim(const Query& /*paths*/) override
    {
        return {};
    }

    Result<void> movePrim(std::string_view /*from*/, std::string_view /*to*/) override
    {
        return {};
    }

    Result<void> createPrimAttribute(const Query& /*paths*/,
                                     std::string_view /*attribute*/,
                                     std::string_view /*typeName*/) override
    {
        return {};
    }

    Result<void> removePrimAttribute(const Query& /*paths*/, std::string_view /*attribute*/) override
    {
        return {};
    }

    Result<std::vector<AttributeConnections>> getPrimAttributeConnections(const Query& paths,
                                                                          std::string_view /*attribute*/) const override
    {
        return std::vector<AttributeConnections>(countPaths(paths));
    }

    Result<void> setPrimAttributeConnections(const Query& /*paths*/,
                                             std::string_view /*attribute*/,
                                             const std::vector<AttributeConnections>& /*sources*/) override
    {
        return {};
    }
};

} // namespace

TEST_SUITE("IStage")
{
    TEST_CASE("create accepts a file or serialized USD and fails once created")
    {
        RecordingStage stage;
        IStage& interface = stage;

        CHECK(interface.create(SerializedUsd{ "#usda 1.0", std::string("/assets/scene.usda") }).hasValue());
        CHECK_EQ(stage.lastSource, "#usda 1.0");
        CHECK_EQ(stage.lastAssetBaseUri, std::optional<std::string>("/assets/scene.usda"));

        const Result<void> again = interface.create("/scene.usd");
        REQUIRE_FALSE(again.hasValue());
        CHECK_EQ(again.getError().code, StatusCode::ePreconditionFailed);
    }

    TEST_CASE("create without a source creates an empty stage once")
    {
        RecordingStage stage;
        IStage& interface = stage;

        CHECK(interface.create().hasValue());
        CHECK_EQ(stage.calls, std::vector<std::string>{ "create()" });
        CHECK(stage.lastSource.empty());
        CHECK_EQ(interface.create().getError().code, StatusCode::ePreconditionFailed);
    }

    TEST_CASE("finalize does nothing by default and can be called again")
    {
        RecordingStage stage;
        IStage& interface = stage;

        CHECK(interface.finalize().hasValue());
        CHECK(interface.finalize().hasValue());
        CHECK(stage.calls.empty());
    }

    TEST_CASE("close releases a created stage, which can be created again")
    {
        RecordingStage stage;
        IStage& interface = stage;

        CHECK_EQ(interface.close().getError().code, StatusCode::ePreconditionFailed);
        REQUIRE(interface.create().hasValue());
        CHECK(interface.close().hasValue());
        CHECK_EQ(interface.close().getError().code, StatusCode::ePreconditionFailed);
        CHECK(interface.create().hasValue());
    }

    TEST_CASE("a plain string sink is a file path, even an lvalue")
    {
        std::string text;
        const StageSink sink = text;
        CHECK_EQ(sink.index(), 0);
        CHECK_EQ(StageSink(std::ref(text)).index(), 1);
    }

    TEST_CASE("save accepts a file path or a referenced string")
    {
        RecordingStage stage;
        const IStage& interface = stage;

        CHECK_EQ(interface.save().getError().code, StatusCode::eNotSupported);
        CHECK(interface.save("/scene.usd").hasValue());

        std::string text;
        CHECK(interface.save(std::ref(text)).hasValue());
        CHECK_EQ(text, "#usda 1.0");
    }

    TEST_CASE("parameters round-trip and report missing names")
    {
        RecordingStage stage;
        IStage& interface = stage;

        REQUIRE(interface.setParameter("physics", "known", std::int64_t(4)).hasValue());
        const Result<Parameter> known = interface.getParameter("physics", "known");
        REQUIRE(known.hasValue());
        CHECK_EQ(std::get<std::int64_t>(known.getValue()), 4);
        CHECK_EQ(interface.getParameter("physics", "other").getError().code, StatusCode::eNotFound);

        REQUIRE(interface.setParameter("physics", "known", 4).hasValue());
        CHECK_EQ(std::get<std::int64_t>(interface.getParameter("physics", "known").getValue()), 4);
        REQUIRE(interface.setParameter("physics", "known", "tgs").hasValue());
        CHECK_EQ(std::get<std::string>(interface.getParameter("physics", "known").getValue()), "tgs");
        REQUIRE(interface.setParameter("physics", "known", 0.5).hasValue());
        CHECK_EQ(std::get<double>(interface.getParameter("physics", "known").getValue()), 0.5);
        REQUIRE(interface.setParameter("physics", "known", true).hasValue());
        CHECK(std::get<bool>(interface.getParameter("physics", "known").getValue()));
    }

    TEST_CASE("stage authoring goes through IPrim")
    {
        RecordingStage stage;
        IStage& interface = stage;

        CHECK(interface.addReferenceToStage("/robot.usd", "/World/robot", "Xform").hasValue());
        IPrim& primInterface = stage;
        CHECK(primInterface.definePrim("/World/box", "Cube").hasValue());
        CHECK_EQ(stage.calls, std::vector<std::string>{ "addReferenceToStage", "definePrim" });
    }

    TEST_CASE("stage data access goes through IData")
    {
        RecordingStage stage;
        const IData& interface = stage;

        const Result<Values> values = interface.read("/a", "radius");
        REQUIRE(values.hasValue());
        CHECK_EQ(values.getValue().getBatchSize(), 1);
    }
}
