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
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/simulation/details/IWorldStore.hpp>
#include <isaacsim/simulation/details/OrdinalMapping.hpp>

#include <cstdint>
#include <limits>
// doctest prints std::string_view values with operator<<.
#include <ostream> // IWYU pragma: keep
#include <string>
#include <string_view>
#include <vector>

namespace interfaces = isaacsim::common::interfaces;
using isaacsim::simulation::details::IWorldStore;

namespace
{

/** @brief Store that implements only what a store must, and records the calls its convenience overloads make. */
class MinimalStore final : public IWorldStore
{
public:
    using IWorldStore::checkWrite;
    using IWorldStore::read;
    using IWorldStore::write;

    mutable std::vector<std::string> calls;

    interfaces::Result<interfaces::Values> read(const interfaces::Query& /*paths*/,
                                                std::string_view attribute,
                                                uint64_t ordinal) const override
    {
        calls.push_back("read " + std::string(attribute) + " " + std::to_string(ordinal));
        return interfaces::Values(interfaces::Values::StringList{ "/A" });
    }
    interfaces::Result<void> checkWrite(const interfaces::Query& /*paths*/,
                                        std::string_view attribute,
                                        const interfaces::Values& /*values*/) const override
    {
        calls.push_back("checkWrite " + std::string(attribute));
        return {};
    }
    interfaces::Result<void> write(const interfaces::Query& /*paths*/,
                                   std::string_view attribute,
                                   const interfaces::Values& /*values*/,
                                   uint64_t ordinal) override
    {
        calls.push_back("write " + std::string(attribute) + " " + std::to_string(ordinal));
        return {};
    }
    interfaces::Result<uint64_t> getWriteFloor() const override
    {
        return 0;
    }
    interfaces::Result<void> advanceWriteFloor(uint64_t /*ordinal*/) override
    {
        return {};
    }
    interfaces::Result<void> beginExclusiveUse() override
    {
        return {};
    }
    void endExclusiveUse() override
    {
    }
};

/** @brief Check that an optional capability fails as unsupported, with the message the interface documents. */
template <class Value>
void checkUnsupported(const interfaces::Result<Value>& result, const std::string& message)
{
    CAPTURE(message);
    REQUIRE_FALSE(result);
    CHECK(result.getError().code == interfaces::StatusCode::eNotSupported);
    CHECK(result.getError().message == message);
}

} // namespace

TEST_SUITE("Orchestration.WorldStore")
{
    TEST_CASE("A store that implements only the required operations reports every optional one unsupported")
    {
        MinimalStore store;
        const interfaces::Query paths(std::string("/A"));
        const interfaces::Values values(interfaces::Values::StringList{ "x" });
        const std::vector<interfaces::AttributeWrite> batch{ { paths, "label", values } };
        checkUnsupported(store.readAttributes(paths, { "label" }, 0), "Multi-attribute reads are unavailable");
        checkUnsupported(store.checkWriteBatch(batch), "Atomic attribute writes are unavailable");
        checkUnsupported(store.writeBatch(batch, 1), "Atomic attribute writes are unavailable");
        checkUnsupported(store.clone("/A", { "/B" }, 1), "Runtime cloning is unavailable");
        checkUnsupported(store.removePrims({ "/A" }, 1), "Runtime prim removal is unavailable");
        checkUnsupported(store.applyPopulation("robots"), "Stage population is unavailable");
        CHECK_FALSE(store.getNativeStage());
        // A store without readers outside the simulation keeps no time mapping.
        const auto mapping = isaacsim::simulation::details::OrdinalMapping::create(2);
        REQUIRE(mapping);
        store.recordTimeMapping(mapping.getValue());
        // A store whose attribute names are its storage names checks conflicts by the requested name.
        CHECK(store.getWriteAttributeName("label") == "label");
        // A store that keeps no record of native outputs cannot tell that nothing was removed.
        store.recordNativeOutput(1, {});
        CHECK(store.hasPresenceChangeSince(std::numeric_limits<uint64_t>::max()));
        CHECK(store.calls.empty());
    }

    TEST_CASE("The path overloads of a store forward to its query operations")
    {
        MinimalStore store;
        const interfaces::Values values(interfaces::Values::StringList{ "x" });
        CHECK(store.read(interfaces::Paths(std::string("/A")), "label", 3));
        CHECK(store.checkWrite(interfaces::Paths(std::vector<std::string>{ "/A" }), "label", values));
        CHECK(store.write(interfaces::Paths(std::string("/A")), "label", values, 4));
        CHECK(store.calls == std::vector<std::string>{ "read label 3", "checkWrite label", "write label 4" });
    }
}
