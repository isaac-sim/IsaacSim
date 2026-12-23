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
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace ovstage = isaacsim::usd::ovstage::details;
namespace interfaces = isaacsim::common::interfaces;

namespace
{

ovstage::RunCommand command(std::string name, std::string key = {}, bool force = false)
{
    ovstage::RunCommand made;
    made.payload = std::make_shared<int>(0);
    made.name = std::move(name);
    made.key = std::move(key);
    made.force = force;
    return made;
}

ovstage::RunCommandAppend append(ovstage::RunCommands& journal, ovstage::RunCommand made, uint64_t generation)
{
    std::shared_ptr<void> released;
    return journal.tryAppend(made, generation, released);
}

/** @brief A run access that serves a journal once one is set. */
struct JournalRunAccess final : isaacsim::usd::ovstage::IRunAccess
{
    interfaces::Result<void> writeInput(const interfaces::Query& /*paths*/,
                                        std::string_view /*attribute*/,
                                        const interfaces::Values& /*values*/,
                                        std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<void> writeInputBatch(const std::vector<interfaces::AttributeWrite>& /*writes*/,
                                             std::optional<interfaces::Timestamp> /*time*/) override
    {
        return {};
    }

    interfaces::Result<isaacsim::usd::ovstage::RunLease> acquire() override
    {
        return isaacsim::usd::ovstage::RunLease(nullptr, false);
    }

    std::shared_ptr<ovstage::RunCommands> runCommands() const override
    {
        return journal;
    }

    std::shared_ptr<ovstage::RunCommands> journal;
};

} // namespace

TEST_SUITE("usd ovstage run commands")
{
    TEST_CASE("a journal files nothing until bound, and only for the bound generation")
    {
        ovstage::RunCommands journal;
        const int owner = 0;
        CHECK(append(journal, command("a"), 0) == ovstage::RunCommandAppend::eUnbound);
        CHECK_FALSE(journal.binding().bound);
        REQUIRE(journal.bind(&owner, 3, 11, "physx"));
        const auto bound = journal.binding();
        CHECK(bound.open);
        CHECK(bound.bound);
        CHECK(bound.generation == 3);
        CHECK(bound.simulationId == 11);
        CHECK(bound.engine == "physx");
        CHECK(append(journal, command("a"), 2) == ovstage::RunCommandAppend::eStale);
        CHECK(append(journal, command("a"), 3) == ovstage::RunCommandAppend::eAppended);
        CHECK(journal.statistics().pending == 1);
        CHECK(journal.statistics().filed == 1);
    }

    TEST_CASE("a second binding is refused and a journal never rebinds after a detach")
    {
        ovstage::RunCommands journal;
        const int first = 0;
        const int second = 0;
        REQUIRE(journal.bind(&first, 1, 1, "physx"));
        CHECK_FALSE(journal.bind(&second, 2, 2, "newton"));
        CHECK(journal.binding().generation == 1);
        // Only the bound participant drains.
        CHECK(append(journal, command("a"), 1) == ovstage::RunCommandAppend::eAppended);
        CHECK(journal.drain(&second).empty());
        CHECK(journal.drain(&first).size() == 1);
        CHECK(append(journal, command("b"), 1) == ovstage::RunCommandAppend::eAppended);
        CHECK(journal.detach(&second).empty());
        CHECK(journal.detach(&first).size() == 1);
        CHECK(journal.statistics().droppedAtDetach == 1);
        CHECK_FALSE(journal.binding().bound);
        CHECK_FALSE(journal.binding().refused);
        CHECK(append(journal, command("c"), 1) == ovstage::RunCommandAppend::eUnbound);
        CHECK_FALSE(journal.bind(&second, 3, 3, "physx"));
        // Physics attached again but unbound: engine writes are refused for the run.
        CHECK(journal.binding().refused);
    }

    TEST_CASE("an attachment without a simulation refuses engine writes")
    {
        ovstage::RunCommands journal;
        journal.refuseBinding();
        CHECK(journal.binding().refused);
        CHECK_FALSE(journal.binding().bound);
    }

    TEST_CASE("closing counts each pending command once and keeps the payloads until released")
    {
        ovstage::RunCommands journal;
        const int owner = 0;
        REQUIRE(journal.bind(&owner, 1, 1, "physx"));
        auto kept = command("a", "k");
        std::weak_ptr<void> payload = kept.payload;
        CHECK(append(journal, std::move(kept), 1) == ovstage::RunCommandAppend::eAppended);
        CHECK(append(journal, command("b"), 1) == ovstage::RunCommandAppend::eAppended);
        journal.close();
        journal.close();
        CHECK_FALSE(journal.binding().open);
        CHECK(journal.statistics().droppedAtRunEnd == 2);
        CHECK(journal.statistics().pending == 0);
        CHECK(append(journal, command("c"), 1) == ovstage::RunCommandAppend::eClosed);
        CHECK(journal.drain(&owner).empty());
        CHECK_FALSE(payload.expired());
        auto retired = journal.releaseRetired();
        CHECK(retired.size() == 2);
        retired.clear();
        CHECK(payload.expired());
        // A detach after the run ended drops nothing more.
        CHECK(journal.detach(&owner).empty());
        CHECK(journal.statistics().droppedAtDetach == 0);
    }

    TEST_CASE("a superseded payload is handed to the filer, not destroyed under the journal's lock")
    {
        ovstage::RunCommands journal;
        const int owner = 0;
        REQUIRE(journal.bind(&owner, 1, 1, "physx"));
        auto first = command("a", "k");
        std::weak_ptr<void> payload = first.payload;
        CHECK(append(journal, std::move(first), 1) == ovstage::RunCommandAppend::eAppended);
        auto second = command("a", "k");
        std::shared_ptr<void> released;
        CHECK(journal.tryAppend(second, 1, released) == ovstage::RunCommandAppend::eAppended);
        CHECK((released.get() == payload.lock().get()));
        released.reset();
        CHECK(payload.expired());
        CHECK(journal.statistics().coalesced == 1);
        CHECK(journal.statistics().pending == 1);
        // Only the superseding command is drained.
        const auto drained = journal.drain(&owner);
        REQUIRE(drained.size() == 1);
        CHECK_UNARY(static_cast<bool>(drained.front().payload));
    }

    TEST_CASE("superseded entries are compacted while physics waits, keeping the order of the live commands")
    {
        ovstage::RunCommands journal;
        const int owner = 0;
        REQUIRE(journal.bind(&owner, 1, 1, "physx"));
        // Superseded entries before the force, so compaction moves it.
        for (int index = 0; index < 100; ++index)
        {
            CHECK(append(journal, command("b", "j"), 1) == ovstage::RunCommandAppend::eAppended);
        }
        CHECK(append(journal, command("a", "k"), 1) == ovstage::RunCommandAppend::eAppended);
        CHECK(append(journal, command("force", {}, true), 1) == ovstage::RunCommandAppend::eAppended);
        for (int index = 0; index < 10000; ++index)
        {
            CHECK(append(journal, command("b", "j"), 1) == ovstage::RunCommandAppend::eAppended);
            CHECK(append(journal, command("c", "i"), 1) == ovstage::RunCommandAppend::eAppended);
        }
        // The force still keeps the first command from being superseded across it.
        CHECK(append(journal, command("a", "k"), 1) == ovstage::RunCommandAppend::eAppended);
        CHECK(journal.heldEntries() < 64);
        CHECK(journal.statistics().pending == 6);
        std::vector<std::string> names;
        for (const auto& drained : journal.drain(&owner))
        {
            names.push_back(drained.name);
        }
        CHECK(names == std::vector<std::string>{ "b", "a", "force", "b", "c", "a" });
    }

    TEST_CASE("a later force supersedes a pending one across other writes, but not across a barrier, after compaction")
    {
        ovstage::RunCommands journal;
        const int owner = 0;
        REQUIRE(journal.bind(&owner, 1, 1, "physx"));
        // Superseded entries before the force and the barrier, so compaction moves them.
        for (int index = 0; index < 100; ++index)
        {
            CHECK(append(journal, command("b", "j"), 1) == ovstage::RunCommandAppend::eAppended);
        }
        CHECK(append(journal, command("f", "fk", true), 1) == ovstage::RunCommandAppend::eAppended);
        // Forces of another key, then state writes, between two forces of one key do not keep the first.
        for (int index = 0; index < 1000; ++index)
        {
            CHECK(append(journal, command("g", "gk", true), 1) == ovstage::RunCommandAppend::eAppended);
        }
        for (int index = 0; index < 1000; ++index)
        {
            CHECK(append(journal, command("b", "j"), 1) == ovstage::RunCommandAppend::eAppended);
        }
        CHECK(append(journal, command("f", "fk", true), 1) == ovstage::RunCommandAppend::eAppended);
        auto barrier = command("barrier");
        barrier.barrier = true;
        CHECK(append(journal, std::move(barrier), 1) == ovstage::RunCommandAppend::eAppended);
        for (int index = 0; index < 10000; ++index)
        {
            CHECK(append(journal, command("b", "j"), 1) == ovstage::RunCommandAppend::eAppended);
        }
        // The barrier keeps the pending force from being superseded across it.
        CHECK(append(journal, command("f", "fk", true), 1) == ovstage::RunCommandAppend::eAppended);
        CHECK(journal.heldEntries() < 64);
        std::vector<std::string> names;
        for (const auto& drained : journal.drain(&owner))
        {
            names.push_back(drained.name);
        }
        CHECK(names == std::vector<std::string>{ "b", "g", "b", "f", "barrier", "b", "f" });
    }

    TEST_CASE("failures are counted by name and code, and only the first of each is reported for a warning")
    {
        ovstage::RunCommands journal;
        CHECK(journal.recordFailure("a", 3, false));
        CHECK_FALSE(journal.recordFailure("a", 3, true));
        CHECK(journal.recordFailure("a", 4, false));
        const auto statistics = journal.statistics();
        CHECK(statistics.failed == 3);
        CHECK(statistics.failedPossiblyPartial == 1);
        CHECK(statistics.failures.at({ "a", 3 }) == 2);
    }

    TEST_CASE("a write racing the close is either filed and counted once, or refused as closed")
    {
        for (int round = 0; round < 50; ++round)
        {
            ovstage::RunCommands journal;
            const int owner = 0;
            REQUIRE(journal.bind(&owner, 1, 1, "physx"));
            uint64_t appended = 0;
            uint64_t closed = 0;
            std::thread filer(
                [&]
                {
                    for (int index = 0; index < 200; ++index)
                    {
                        const auto outcome = append(journal, command("a"), 1);
                        (outcome == ovstage::RunCommandAppend::eAppended ? appended : closed)++;
                    }
                });
            journal.close();
            filer.join();
            const auto statistics = journal.statistics();
            CHECK(appended + closed == 200);
            CHECK(statistics.droppedAtRunEnd == appended);
            CHECK(statistics.filed == appended);
        }
    }

    TEST_CASE("a stage's journal is the one its registered run access serves, and none without a registration")
    {
        const auto stageId = isaacsim::usd::ovstage::createStage();
        auto created = isaacsim::usd::ovstage::WorldState::create(stageId);
        REQUIRE(created);
        auto state = std::move(created.getValue());
        CHECK((ovstage::findRunCommands(stageId) == nullptr));
        auto access = std::make_shared<JournalRunAccess>();
        {
            auto registered = isaacsim::usd::ovstage::registerRunAccess(*state, access, nullptr);
            REQUIRE(registered);
            // Before the run's first start the access serves no journal.
            CHECK((ovstage::findRunCommands(stageId) == nullptr));
            access->journal = std::make_shared<ovstage::RunCommands>();
            CHECK((ovstage::findRunCommands(stageId) == access->journal));
        }
        CHECK((ovstage::findRunCommands(stageId) == nullptr));
        state.reset();
        isaacsim::usd::ovstage::closeStage(stageId);
    }
}
