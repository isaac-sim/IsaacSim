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
#include <isaacsim/common/interfaces/ISimulationView.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>

#include <optional>
#include <string>
#include <string_view>
#include <vector>

using namespace isaacsim::common::interfaces;

namespace
{

Unexpected notSupported()
{
    return Unexpected(Status{ StatusCode::eNotSupported, "running view" });
}

// Activates three times at a fixed rate, then ends, recording the arguments of the last write.
// Prim edits are not supported, as on a view of a running simulation.
class RecordingSimulationView : public ISimulationView
{
public:
    Timestamp time = 0;
    int activations = 0;
    std::optional<Timestamp> lastTime;
    std::optional<Duration> lastAddedLatency;
    bool lastWriteHadOptions = false;

    Result<Values> read(const Query& /*paths*/,
                        std::string_view /*attribute*/,
                        std::optional<Timestamp> time = std::nullopt) const override
    {
        if (time)
        {
            return Unexpected(Status{ StatusCode::eNotSupported, "explicit time" });
        }
        return Values("value");
    }

    Result<void> write(const Query& /*paths*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       std::optional<Timestamp> time = std::nullopt) override
    {
        lastWriteHadOptions = false;
        lastTime = time;
        return {};
    }

    Result<void> write(const Query& /*paths*/,
                       std::string_view /*attribute*/,
                       Values /*values*/,
                       const WriteOptions& options) override
    {
        if (options.addedLatency && options.addedLatency->count() < 0)
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument, "negative latency" });
        }
        lastWriteHadOptions = true;
        lastAddedLatency = options.addedLatency;
        return {};
    }

    Result<bool> step() override
    {
        return step(Duration(10));
    }

    Result<bool> step(Duration dt) override
    {
        if (dt.count() <= 0)
        {
            return Unexpected(Status{ StatusCode::eInvalidArgument, "nonpositive duration" });
        }
        if (activations == 3)
        {
            return false;
        }
        time = activations++ ? time + dt.count() : 0;
        return true;
    }

    Timestamp getCurrentTime() const override
    {
        return time;
    }

    Result<std::vector<VariantSets>> getVariantSets(const Query& /*paths*/) const override
    {
        return notSupported();
    }

    Result<std::vector<VariantSelection>> getVariantSelection(const Query& /*paths*/) const override
    {
        return notSupported();
    }

    Result<void> setVariantSelection(const Query& /*paths*/, const VariantSelection& /*variants*/) override
    {
        return notSupported();
    }

    Result<std::vector<bool>> applyApi(const Query& /*paths*/,
                                       std::string_view /*schemaType*/,
                                       std::optional<std::string_view> /*instanceName*/ = std::nullopt) override
    {
        return notSupported();
    }

    Result<std::vector<bool>> removeApi(const Query& /*paths*/,
                                        std::string_view /*schemaType*/,
                                        std::optional<std::string_view> /*instanceName*/ = std::nullopt) override
    {
        return notSupported();
    }

    Result<std::vector<bool>> isA(const Query& /*paths*/, std::string_view /*schemaType*/) const override
    {
        return notSupported();
    }

    Result<std::vector<bool>> hasApi(const Query& /*paths*/,
                                     std::string_view /*schemaType*/,
                                     std::optional<std::string_view> /*instanceName*/ = std::nullopt) const override
    {
        return notSupported();
    }

    Result<void> definePrim(const Query& /*paths*/, std::string_view /*typeName*/) override
    {
        return notSupported();
    }

    Result<void> removePrim(const Query& /*paths*/) override
    {
        return notSupported();
    }

    Result<void> movePrim(std::string_view /*from*/, std::string_view /*to*/) override
    {
        return notSupported();
    }

    Result<void> createPrimAttribute(const Query& /*paths*/,
                                     std::string_view /*attribute*/,
                                     std::string_view /*typeName*/) override
    {
        return notSupported();
    }

    Result<void> removePrimAttribute(const Query& /*paths*/, std::string_view /*attribute*/) override
    {
        return notSupported();
    }

    Result<std::vector<AttributeConnections>> getPrimAttributeConnections(const Query& /*paths*/,
                                                                          std::string_view /*attribute*/) const override
    {
        return notSupported();
    }

    Result<void> setPrimAttributeConnections(const Query& /*paths*/,
                                             std::string_view /*attribute*/,
                                             const std::vector<AttributeConnections>& /*sources*/) override
    {
        return notSupported();
    }
};

} // namespace

TEST_SUITE("ISimulationView")
{
    TEST_CASE("step activates at time zero first and returns false once ended")
    {
        RecordingSimulationView view;
        ISimulationView& interface = view;

        REQUIRE(interface.step().getValue());
        CHECK_EQ(interface.getCurrentTime(), 0);
        REQUIRE(interface.step(Duration(25)).getValue());
        CHECK_EQ(interface.getCurrentTime(), 25);
        // A view without an output rate publishes at every activation.
        CHECK(interface.getOutputTime() == std::optional<Timestamp>{ 25 });
        REQUIRE(interface.step().getValue());
        CHECK_EQ(interface.getCurrentTime(), 35);

        CHECK_EQ(interface.step(Duration(0)).getError().code, StatusCode::eInvalidArgument);

        const Result<bool> ended = interface.step();
        REQUIRE(ended.hasValue());
        CHECK_FALSE(ended.getValue());
    }

    TEST_CASE("write resolves to the inherited overload or the options overload")
    {
        RecordingSimulationView view;
        ISimulationView& interface = view;

        CHECK(interface.write("/a", "force", Values("1")).hasValue());
        CHECK_FALSE(view.lastWriteHadOptions);
        CHECK_FALSE(view.lastTime.has_value());

        CHECK(interface.write("/a", "force", Values("1"), 5).hasValue());
        CHECK_EQ(view.lastTime, std::optional<Timestamp>(5));

        CHECK(interface.write("/a", "force", Values("1"), WriteOptions{ Duration(3) }).hasValue());
        CHECK(view.lastWriteHadOptions);
        CHECK_EQ(view.lastAddedLatency, std::optional<Duration>(3));

        CHECK(interface.write({ "/a" }, "force", Values("1"), WriteOptions{}).hasValue());
        CHECK(view.lastWriteHadOptions);
        CHECK_FALSE(view.lastAddedLatency.has_value());

        const Result<void> negative = interface.write("/a", "force", Values("1"), WriteOptions{ Duration(-1) });
        REQUIRE_FALSE(negative.hasValue());
        CHECK_EQ(negative.getError().code, StatusCode::eInvalidArgument);
    }

    TEST_CASE("view data access goes through IData")
    {
        RecordingSimulationView view;
        const IData& interface = view;

        CHECK(interface.read("/a", "force").hasValue());
        CHECK_EQ(interface.read("/a", "force", 0).getError().code, StatusCode::eNotSupported);
    }

    TEST_CASE("view prim edits go through IPrim")
    {
        RecordingSimulationView view;
        IPrim& interface = view;

        CHECK_EQ(interface.definePrim("/World/box", "Cube").getError().code, StatusCode::eNotSupported);
        CHECK_EQ(interface.applyApi("/World/box", "PhysicsRigidBodyAPI").getError().code, StatusCode::eNotSupported);
    }
}
