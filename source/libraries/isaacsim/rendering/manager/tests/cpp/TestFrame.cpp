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

// Image import and pick request tests that need no renderer.

#include "Pick.hpp"
#include "RendererBackend.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/QueryAccess.hpp>
#include <isaacsim/rendering/manager/Frame.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <cmath>
#include <cstdint>
#include <future>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace manager = isaacsim::rendering::manager;
namespace registration = isaacsim::rendering::registration;
namespace details = isaacsim::rendering::manager::details;

/** @brief Simulation data held in memory, keyed by path and attribute. */
class Store final : public interfaces::IData
{
public:
    using interfaces::IData::read;
    using interfaces::IData::write;

    interfaces::Result<interfaces::Values> read(const interfaces::Query& query,
                                                std::string_view attribute,
                                                std::optional<interfaces::Timestamp>) const override
    {
        const auto* paths = interfaces::details::QueryAccess::pathList(query);
        REQUIRE(paths);
        REQUIRE(paths->size() == 1);
        const auto found = values.find({ paths->front(), std::string(attribute) });
        if (found == values.end())
        {
            return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "no value", {} });
        }
        return found->second;
    }

    interfaces::Result<void> write(const interfaces::Query& query,
                                   std::string_view attribute,
                                   interfaces::Values written,
                                   std::optional<interfaces::Timestamp>) override
    {
        const auto* paths = interfaces::details::QueryAccess::pathList(query);
        REQUIRE(paths);
        REQUIRE(paths->size() == 1);
        values.insert_or_assign({ paths->front(), std::string(attribute) }, std::move(written));
        return {};
    }

    std::map<std::pair<std::string, std::string>, interfaces::Values> values;
};

} // namespace

TEST_SUITE("Renderer picking")
{
    TEST_CASE("pick requests are validated and answers are parsed")
    {
        Store store;
        CHECK(manager::requestPick(store, "/Render/Product", { 0, 0, 0, 1, 1 }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK_FALSE(manager::requestPick(store, "/Render/Product", { 1, 0.5, 0, 0.5, 1 }));
        CHECK_FALSE(manager::requestPick(store, "/Render/Product", { 1, 0, 0, 1, 1.5 }));
        CHECK_FALSE(manager::requestPick(store, "/Render/Product", { uint64_t{ 1 } << 53, 0, 0, 1, 1 }));
        REQUIRE(manager::requestPick(store, "/Render/Product", { 3, 0.25, 0.5, 0.75, 1.0 }));
        const auto request = std::get<array::Array>(
            store.values.at({ "/Render/Product", std::string(manager::g_kPickRequestAttribute) }).getStorage());
        CHECK(request.shape() == array::Shape{ 1, 5 });
        CHECK(request.reshape({ 5 }).get<std::vector<double>>() == std::vector<double>{ 3, 0.25, 0.5, 0.75, 1.0 });

        CHECK(manager::readPick(store, "/Render/Product").getError().code == interfaces::StatusCode::eInvalidArgument);
        const auto writeAnswer = [&store](interfaces::Values value)
        { REQUIRE(store.write("/Render/Product", manager::g_kPickResultAttribute, std::move(value), std::nullopt)); };
        writeAnswer(
            interfaces::Values::StringList{ details::encodePickResult({ 3, { "/World/Cube", "/World/Ground" } }) });
        auto answer = manager::readPick(store, "/Render/Product");
        REQUIRE(answer);
        CHECK(answer.getValue().id == 3);
        CHECK(answer.getValue().paths == std::vector<std::string>{ "/World/Cube", "/World/Ground" });
        // A miss holds the id alone.
        writeAnswer(interfaces::Values::StringList{ details::encodePickResult({ 4, {} }) });
        CHECK(manager::readPick(store, "/Render/Product").getValue().id == 4);
        CHECK(manager::readPick(store, "/Render/Product").getValue().paths.empty());
        // Answers without a positive id, or not stored as one string, are malformed.
        for (const char* malformed : { "", "0", "x\n/World/Cube", "-1", "3x" })
        {
            writeAnswer(interfaces::Values::StringList{ malformed });
            CHECK(manager::readPick(store, "/Render/Product").getError().code == interfaces::StatusCode::eInvalidArgument);
        }
        writeAnswer(interfaces::Values::NestedStringList{ { "3" } });
        CHECK(manager::readPick(store, "/Render/Product").getError().code == interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("stored pick requests are decoded only when valid")
    {
        CHECK(details::decodePickRequest({ 2, 0.1, 0.2, 0.3, 0.4 })->id == 2);
        CHECK_FALSE(details::decodePickRequest({ 2, 0.1, 0.2, 0.3 }));
        CHECK_FALSE(details::decodePickRequest({ 0, 0, 0, 1, 1 }));
        CHECK_FALSE(details::decodePickRequest({ 1.5, 0, 0, 1, 1 }));
        CHECK_FALSE(details::decodePickRequest({ -1, 0, 0, 1, 1 }));
        CHECK_FALSE(details::decodePickRequest({ std::nan(""), 0, 0, 1, 1 }));
        CHECK_FALSE(details::decodePickRequest({ 1e300, 0, 0, 1, 1 }));
        CHECK_FALSE(details::decodePickRequest({ 1, 0.5, 0, 0.5, 1 }));
        CHECK_FALSE(details::decodePickRequest({ 1, 0, 0, 1, 2 }));
    }

    TEST_CASE("a frame that cannot be imported reports it and releases its image once")
    {
        std::vector<uint8_t> pixels(24, 1);
        int released = 0;
        auto image = std::make_shared<details::RenderedImage>();
        image->data = pixels.data();
        image->deviceType = 1;
        image->dtypeCode = 99;
        image->dtypeBits = 8;
        image->shape = { 2, 3, 4 };
        image->release = [&released] { ++released; };
        CHECK(details::importImage(std::move(image)).getError().code == interfaces::StatusCode::eNotSupported);
        CHECK(released == 1);
    }

    TEST_CASE("image import retains ownership while validating readiness")
    {
        std::vector<uint8_t> pixels(24, 1);
        int released = 0;
        auto image = std::make_shared<details::RenderedImage>();
        image->data = pixels.data();
        image->deviceType = 1;
        image->dtypeCode = 1;
        image->dtypeBits = 8;
        image->dtypeLanes = 1;
        image->shape = { 2, 3, 4 };
        image->release = [&released] { ++released; };
        SUBCASE("an absent future selects ordinary import")
        {
            {
                auto imported = details::importImage(std::move(image), {});
                REQUIRE(imported);
                CHECK(released == 0);
            }
            CHECK(released == 1);
        }
        SUBCASE("a lazy future is rejected before ownership transfer")
        {
            auto ready = std::async(std::launch::deferred, [] {}).share();
            CHECK_FALSE(details::importImage(std::move(image), std::move(ready)));
            CHECK(released == 1);
        }
    }

    TEST_CASE("viewport configurations are validated without a renderer")
    {
        manager::RendererConfig config;
        // A renderer needs a provider config that names its library; creating one loads nothing.
        CHECK(manager::makeRenderer(config).getError().code == interfaces::StatusCode::eInvalidArgument);
        config.providerConfig = std::make_shared<registration::ProviderConfig>("");
        CHECK(manager::makeRenderer(config).getError().code == interfaces::StatusCode::eInvalidArgument);
        config.providerConfig = std::make_shared<registration::ProviderConfig>("/missing/libovrtx-provider.so");
        CHECK(manager::makeRenderer(config));
        config.renderProducts = { "/Render/Product", "/Render/Product" };
        CHECK(manager::makeRenderer(config).getError().code == interfaces::StatusCode::eInvalidArgument);
        config.renderProducts = { "" };
        CHECK(manager::makeRenderer(config).getError().code == interfaces::StatusCode::eInvalidArgument);
        config.renderProducts = { "/Render/Product" };
        config.rate = { 0, 1 };
        CHECK(manager::makeRenderer(config).getError().code == interfaces::StatusCode::eInvalidArgument);
        config.rate = { 120, 4 };
        auto created = manager::makeRenderer(config);
        REQUIRE(created);
        CHECK(created.getValue()->getRate().numerator == 30);
        CHECK(created.getValue()->getRate().denominator == 1);
        CHECK(created.getValue()->getNextActivationTime().getValue() == 0);
        CHECK(dynamic_cast<interfaces::IViewParticipant*>(created.getValue().get()) == nullptr);
        CHECK(created.getValue()->executeNative({ 1, 1, 2, 0, interfaces::Duration{ 0 } }).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(created.getValue()->initializeNative({ { nullptr, 0 }, 1, 2 }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        // Closing a participant that never attached has nothing to release.
        CHECK(created.getValue()->close());
    }
}
