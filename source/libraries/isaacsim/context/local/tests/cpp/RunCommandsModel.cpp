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

// The run's command journal with the commands that contexts file (coalescing keys and forces), against a brute-force
// reference: a model engine that takes every write live, in call order, except each one-step force that a later force
// of the same name and path list replaces with no barrier filed in between. The journal's drained commands, applied in
// order to another model engine, must leave the same state, for seeded sequences of aliases, batches, masked,
// partial-pose and force writes over views that share a body.

#include "../../src/RunCommandFiling.hpp"

#include <doctest/doctest.h>
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/Functions.hpp>
#include <isaacsim/common/array/Shape.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace array = isaacsim::common::array;
namespace interfaces = isaacsim::common::interfaces;
namespace local = isaacsim::context::local::details;
namespace ovstage = isaacsim::usd::ovstage::details;

namespace
{

constexpr int64_t g_kBodies = 4;

/** @brief A rigid body of the model engine, with an articulation's two DOF targets. */
struct Body
{
    std::array<float, 3> linear{};
    std::array<float, 3> angular{};
    std::array<float, 3> position{};
    std::array<float, 4> orientation{ 1.0f, 0.0f, 0.0f, 0.0f };
    std::array<float, 2> targets{};
    /// Accumulated one-step force and torque about the center of mass (the position).
    std::array<float, 3> force{};
    std::array<float, 3> torque{};
    /// Simulation disabled: the engine ignores the body's other writes until it is enabled again.
    bool disabled = false;

    bool operator==(const Body& other) const
    {
        return linear == other.linear && angular == other.angular && position == other.position &&
               orientation == other.orientation && targets == other.targets && force == other.force &&
               torque == other.torque && disabled == other.disabled;
    }
};

/** @brief The views of the model: two share body 1; one covers every body. */
const std::vector<std::vector<int64_t>> g_kViews{ { 0, 1 }, { 1, 2 }, { 3 }, { 0, 1, 2, 3 } };

std::vector<std::string> viewPaths(size_t view)
{
    std::vector<std::string> paths;
    for (const auto body : g_kViews[view])
    {
        paths.push_back("/World/Body" + std::to_string(body));
    }
    return paths;
}

/** @brief The model engine: applies each write at once, as a live setter would. */
struct Engine
{
    std::array<Body, g_kBodies> bodies{};

    static const float* rowOf(const array::Array& values, size_t row)
    {
        const auto width = values.shape()[1];
        return static_cast<const float*>(values.data()) + row * static_cast<size_t>(width);
    }

    void apply(const interfaces::AttributeWrite& write)
    {
        const auto& paths = *interfaces::details::QueryAccess::pathList(write.paths);
        const auto& values = std::get<array::Array>(write.values.getStorage());
        const auto width = values.shape()[1];
        for (size_t row = 0; row < paths.size(); ++row)
        {
            auto& body = bodies[static_cast<size_t>(std::stoi(paths[row].substr(std::string("/World/Body").size())))];
            const float* v = rowOf(values, row);
            const auto& name = write.attribute;
            if (name == "disable-simulations" || name == "physics:rigidBodyEnabled")
            {
                body.disabled = (v[0] != 0.0f) == (name == "disable-simulations");
                continue;
            }
            if (body.disabled)
            {
                continue;
            }
            if (name == "physics:velocity")
            {
                std::copy(v, v + 3, body.linear.begin());
            }
            else if (name == "physics:angularVelocity")
            {
                std::copy(v, v + 3, body.angular.begin());
            }
            else if (name == "velocities")
            {
                std::copy(v, v + 3, body.linear.begin());
                std::copy(v + 3, v + 6, body.angular.begin());
            }
            else if (name == "world-poses")
            {
                // A whole pose, or a position or orientation alone.
                if (width == 7 || width == 3)
                {
                    std::copy(v, v + 3, body.position.begin());
                }
                if (width == 7 || width == 4)
                {
                    std::copy(v + (width == 7 ? 3 : 0), v + width, body.orientation.begin());
                }
            }
            else if (name == "articulation:dof-position-targets")
            {
                std::copy(v, v + 2, body.targets.begin());
            }
            else if (name == "articulation:dof-position-targets:masked")
            {
                // Values, then flags: a flagged element is written, the others keep the engine's value.
                for (size_t dof = 0; dof < 2; ++dof)
                {
                    if (v[2 + dof] != 0.0f)
                    {
                        body.targets[dof] = v[dof];
                    }
                }
            }
            else if (name == "forces" || name == "rigid-body:forces" || name == "apply-forces" ||
                     name == "rigid-body:apply-forces")
            {
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    body.force[axis] += v[axis];
                }
            }
            else if (name == "wrenches")
            {
                // A force and torque applied at a world point: its moment uses the position at this point.
                const std::array<float, 3> arm{ v[6] - body.position[0], v[7] - body.position[1],
                                                v[8] - body.position[2] };
                const std::array<float, 3> moment{ arm[1] * v[2] - arm[2] * v[1], arm[2] * v[0] - arm[0] * v[2],
                                                   arm[0] * v[1] - arm[1] * v[0] };
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    body.force[axis] += v[axis];
                    body.torque[axis] += v[3 + axis] + moment[axis];
                }
            }
            else
            {
                FAIL("unknown attribute " << name);
            }
        }
    }

    void apply(const local::FiledWrite& write)
    {
        for (const auto& column : write.columns)
        {
            apply(column);
        }
    }
};

/** @brief Small integers, so that sums in any order are exact. */
array::Array integers(std::mt19937& random, int64_t rows, int64_t width)
{
    auto values = array::zeros(array::Shape({ rows, width }), array::Dtype::Float32());
    auto* data = static_cast<float*>(values.data());
    std::uniform_int_distribution<int> pick(-8, 8);
    for (int64_t index = 0; index < rows * width; ++index)
    {
        data[index] = static_cast<float>(pick(random));
    }
    return values;
}

/** @brief One random write: a single column or a batch, over one of the views. */
std::shared_ptr<local::FiledWrite> randomWrite(std::mt19937& random)
{
    auto write = std::make_shared<local::FiledWrite>();
    std::uniform_int_distribution<size_t> pickView(0, g_kViews.size() - 1);
    const auto column = [&](const std::string& attribute, int64_t width, size_t view)
    {
        const auto rows = static_cast<int64_t>(g_kViews[view].size());
        auto values = integers(random, rows, width);
        if (attribute == "articulation:dof-position-targets:masked")
        {
            auto* data = static_cast<float*>(values.data());
            for (int64_t row = 0; row < rows; ++row)
            {
                data[row * width + 2] = static_cast<float>(random() % 2);
                data[row * width + 3] = static_cast<float>(random() % 2);
            }
        }
        write->columns.push_back({ interfaces::Query(viewPaths(view)), attribute, interfaces::Values(values) });
    };
    // The same few views are picked often, so writes share keys.
    const size_t view = random() % 3 == 0 ? pickView(random) : random() % 2;
    switch (random() % 15)
    {
    case 12:
    case 13:
    {
        // Enabling or disabling the simulation of the view's bodies: a barrier, never coalesced.
        column(random() % 2 ? "disable-simulations" : "physics:rigidBodyEnabled", 1, view);
        auto* data = static_cast<float*>(std::get<array::Array>(write->columns.back().values.getStorage()).data());
        for (size_t row = 0; row < g_kViews[view].size(); ++row)
        {
            data[row] = static_cast<float>(random() % 4 == 0);
        }
        break;
    }
    case 0:
        column("physics:velocity", 3, view);
        break;
    case 1:
        column("physics:angularVelocity", 3, view);
        break;
    case 2:
        column("velocities", 6, view); // an alias of both velocity fields
        break;
    case 3:
        column("world-poses", 7, view);
        break;
    case 4:
        column("world-poses", 3, view); // a position alone
        break;
    case 5:
        column("world-poses", 4, view); // an orientation alone
        break;
    case 6:
        column("articulation:dof-position-targets", 2, view);
        break;
    case 7:
        column("articulation:dof-position-targets:masked", 4, view); // never coalesced
        break;
    case 8:
        column("forces", 3, view);
        break;
    case 9:
    {
        // Every name of the body's force at its center of mass.
        static const std::array<const char*, 4> s_kNames{ "forces", "rigid-body:forces", "apply-forces",
                                                          "rigid-body:apply-forces" };
        column(s_kNames[random() % s_kNames.size()], 3, view);
        break;
    }
    case 10:
        column("wrenches", 9, view); // a force at a point
        break;
    case 14:
        // A batch of forces of one name over one view, or over two views.
        write->batch = true;
        column("forces", 3, view);
        column("forces", 3, random() % 4 == 0 ? pickView(random) : view);
        break;
    default:
        // A batch of both velocity fields over one view, or over two views.
        write->batch = true;
        column("physics:velocity", 3, view);
        column("physics:angularVelocity", 3, random() % 4 == 0 ? pickView(random) : view);
        break;
    }
    return write;
}

/** @brief A deep copy, so each filing owns its values. */
std::shared_ptr<local::FiledWrite> copyOf(const local::FiledWrite& write)
{
    auto copy = std::make_shared<local::FiledWrite>(write);
    for (auto& column : copy->columns)
    {
        column.values = interfaces::Values(std::get<array::Array>(column.values.getStorage()).copy());
    }
    return copy;
}

/** @brief Files each write into a bound journal, then applies what one drain returns. */
struct Filed
{
    Engine engine;
    ovstage::RunCommandsStatistics statistics;
    size_t drained = 0;
};

Filed fileAndApply(const std::vector<std::shared_ptr<local::FiledWrite>>& writes)
{
    ovstage::RunCommands journal;
    const int owner = 0;
    REQUIRE(journal.bind(&owner, 7, 1, "model"));
    for (const auto& write : writes)
    {
        auto command = local::makeRunCommand(copyOf(*write));
        std::shared_ptr<void> released;
        REQUIRE(journal.tryAppend(command, 7, released) == ovstage::RunCommandAppend::eAppended);
    }
    Filed filed;
    const auto commands = journal.drain(&owner);
    for (const auto& command : commands)
    {
        filed.engine.apply(*static_cast<const local::FiledWrite*>(command.payload.get()));
    }
    filed.drained = commands.size();
    filed.statistics = journal.statistics();
    return filed;
}

Engine applyLive(const std::vector<std::shared_ptr<local::FiledWrite>>& writes)
{
    Engine engine;
    for (const auto& write : writes)
    {
        engine.apply(*write);
    }
    return engine;
}

/** @brief Whether every column of a filed write, single or batch, is a one-step force, by the engine model's names. */
bool isModelForce(const local::FiledWrite& write)
{
    return std::all_of(write.columns.begin(), write.columns.end(),
                       [](const auto& column)
                       {
                           const auto& name = column.attribute;
                           return name == "forces" || name == "rigid-body:forces" || name == "apply-forces" ||
                                  name == "rigid-body:apply-forces" || name == "wrenches";
                       });
}

/** @brief Whether two filed writes have one key: both single or both batches, with equal names, paths and shapes. */
bool sameModelKey(const local::FiledWrite& one, const local::FiledWrite& other)
{
    if (one.batch != other.batch || one.columns.size() != other.columns.size())
    {
        return false;
    }
    for (size_t index = 0; index < one.columns.size(); ++index)
    {
        const auto& first = one.columns[index];
        const auto& second = other.columns[index];
        if (first.attribute != second.attribute ||
            *interfaces::details::QueryAccess::pathList(first.paths) !=
                *interfaces::details::QueryAccess::pathList(second.paths) ||
            !(std::get<array::Array>(first.values.getStorage()).shape() ==
              std::get<array::Array>(second.values.getStorage()).shape()))
        {
            return false;
        }
    }
    return true;
}

bool isModelBarrier(const local::FiledWrite& write)
{
    return std::any_of(
        write.columns.begin(), write.columns.end(),
        [](const auto& column)
        { return column.attribute == "disable-simulations" || column.attribute == "physics:rigidBodyEnabled"; });
}

/**
 * @brief The contract by brute force: every write applied live, in call order, except a force, single or a batch of
 * forces, that a later one of the same names, path lists in order and shapes replaces, with no barrier filed between.
 */
Engine applyContract(const std::vector<std::shared_ptr<local::FiledWrite>>& writes)
{
    std::vector<std::shared_ptr<local::FiledWrite>> kept;
    for (size_t index = 0; index < writes.size(); ++index)
    {
        const auto& write = *writes[index];
        bool replaced = false;
        for (size_t later = index + 1; isModelForce(write) && later < writes.size(); ++later)
        {
            const auto& next = *writes[later];
            if (isModelBarrier(next))
            {
                break;
            }
            if (isModelForce(next) && sameModelKey(write, next))
            {
                replaced = true;
                break;
            }
        }
        if (!replaced)
        {
            kept.push_back(writes[index]);
        }
    }
    return applyLive(kept);
}

std::shared_ptr<local::FiledWrite> single(const std::string& attribute, size_t view, std::vector<float> row)
{
    auto write = std::make_shared<local::FiledWrite>();
    const auto rows = static_cast<int64_t>(g_kViews[view].size());
    const auto width = static_cast<int64_t>(row.size());
    auto values = array::zeros(array::Shape({ rows, width }), array::Dtype::Float32());
    for (int64_t index = 0; index < rows; ++index)
    {
        std::copy(row.begin(), row.end(), static_cast<float*>(values.data()) + index * width);
    }
    write->columns.push_back({ interfaces::Query(viewPaths(view)), attribute, interfaces::Values(values) });
    return write;
}

} // namespace

TEST_SUITE("context local run commands")
{
    TEST_CASE("the journal's drained commands leave the state of the contract's sequence, for seeded write sequences")
    {
        uint64_t coalesced = 0;
        uint64_t forcesReplaced = 0;
        for (uint32_t seed = 1; seed <= 400; ++seed)
        {
            CAPTURE(seed);
            std::mt19937 random(seed);
            std::vector<std::shared_ptr<local::FiledWrite>> writes;
            const size_t count = 1 + random() % 40;
            for (size_t index = 0; index < count; ++index)
            {
                writes.push_back(randomWrite(random));
            }
            const auto expected = applyContract(writes);
            const auto filed = fileAndApply(writes);
            for (size_t body = 0; body < static_cast<size_t>(g_kBodies); ++body)
            {
                CAPTURE(body);
                CHECK(filed.engine.bodies[body] == expected.bodies[body]);
            }
            CHECK(filed.statistics.filed == count);
            CHECK(filed.drained + filed.statistics.coalesced == count);
            coalesced += filed.statistics.coalesced;
            const auto live = applyLive(writes);
            for (size_t body = 0; body < static_cast<size_t>(g_kBodies); ++body)
            {
                forcesReplaced += live.bodies[body].force != expected.bodies[body].force ? 1 : 0;
            }
        }
        // The sequences do coalesce, and replace forces that the live sequence adds, so the comparison covers the rule
        // and not only the plain order.
        CHECK(coalesced > 300);
        CHECK(forcesReplaced > 100);
    }

    TEST_CASE("enabling or disabling a body's simulation is a barrier: no write, force or state, is superseded across it")
    {
        for (const auto* name : { "disable-simulations", "physics:rigidBodyEnabled" })
        {
            for (const float flag : { 0.0f, 1.0f })
            {
                CAPTURE(name);
                CAPTURE(flag);
                const std::vector<std::shared_ptr<local::FiledWrite>> writes{ single("physics:velocity", 0, { 1, 0, 0 }),
                                                                              single(name, 0, { flag }),
                                                                              single("physics:velocity", 0, { 2, 0, 0 }),
                                                                              single("forces", 0, { 1, 0, 0 }),
                                                                              single(name, 0, { 1.0f - flag }),
                                                                              single("forces", 0, { 2, 0, 0 }),
                                                                              single(name, 0, { flag }) };
                const auto filed = fileAndApply(writes);
                CHECK(filed.statistics.coalesced == 0);
                CHECK(filed.drained == writes.size());
                const auto live = applyLive(writes);
                CHECK(filed.engine.bodies[0] == live.bodies[0]);
                CHECK(filed.engine.bodies[1] == live.bodies[1]);
            }
        }
    }

    TEST_CASE("writes key their path lists by content: equal lists from separate queries share a key, others do not")
    {
        const auto command = local::makeRunCommand(single("physics:velocity", 0, { 1, 0, 0 }));
        const auto same = single("physics:velocity", 0, { 2, 0, 0 });
        const auto other = single("physics:velocity", 1, { 2, 0, 0 });
        CHECK(command.key == local::makeRunCommand(single("physics:velocity", 0, { 2, 0, 0 })).key);
        CHECK(command.key != local::makeRunCommand(single("physics:velocity", 1, { 2, 0, 0 })).key);
        // A key holds a digest of the lists, so the journal compares the lists themselves on a match.
        REQUIRE(command.sameKey);
        CHECK(command.sameKey(same.get()));
        CHECK_FALSE(command.sameKey(other.get()));
    }

    TEST_CASE("a same-key state write supersedes the pending one and moves after an alias filed in between")
    {
        const auto filed =
            fileAndApply({ single("physics:velocity", 0, { 1, 0, 0 }), single("velocities", 0, { 2, 0, 0, 0, 0, 0 }),
                           single("physics:velocity", 0, { 3, 0, 0 }) });
        CHECK(filed.statistics.coalesced == 1);
        CHECK(filed.drained == 2);
        CHECK(filed.engine.bodies[0].linear[0] == 3.0f);
    }

    TEST_CASE("a force filed between two same-key state writes keeps both")
    {
        const auto filed = fileAndApply({ single("world-poses", 0, { 1, 0, 0, 1, 0, 0, 0 }),
                                          single("wrenches", 0, { 0, 1, 0, 0, 0, 0, 2, 0, 0 }),
                                          single("world-poses", 0, { 5, 0, 0, 1, 0, 0, 0 }) });
        CHECK(filed.statistics.coalesced == 0);
        CHECK(filed.drained == 3);
        // The wrench's moment uses the pose filed before it: arm (1, 0, 0) and force (0, 1, 0).
        CHECK(filed.engine.bodies[0].torque[2] == 1.0f);
    }

    TEST_CASE("a later force of the same name and path list replaces the pending one, also across a state write")
    {
        const auto twice = fileAndApply({ single("forces", 0, { 1, 0, 0 }), single("forces", 0, { 2, 0, 0 }) });
        CHECK(twice.statistics.coalesced == 1);
        CHECK(twice.drained == 1);
        CHECK(twice.engine.bodies[0].force == std::array<float, 3>{ 2, 0, 0 });

        const auto across = fileAndApply({ single("forces", 0, { 1, 0, 0 }), single("physics:velocity", 0, { 1, 0, 0 }),
                                           single("forces", 0, { 2, 0, 0 }) });
        CHECK(across.statistics.coalesced == 1);
        CHECK(across.drained == 2);
        CHECK(across.engine.bodies[0].force == std::array<float, 3>{ 2, 0, 0 });

        // A force on other bodies filed in between does not keep the first: nothing reads a pending force.
        const auto otherBodies = fileAndApply(
            { single("forces", 0, { 1, 0, 0 }), single("forces", 2, { 5, 0, 0 }), single("forces", 0, { 2, 0, 0 }) });
        CHECK(otherBodies.statistics.coalesced == 1);
        CHECK(otherBodies.engine.bodies[0].force == std::array<float, 3>{ 2, 0, 0 });
        CHECK(otherBodies.engine.bodies[3].force == std::array<float, 3>{ 5, 0, 0 });

        // A force at a point is replaced as a whole, its moment too.
        const auto positioned = fileAndApply({ single("wrenches", 0, { 1, 0, 0, 0, 0, 0, 0, 1, 0 }),
                                               single("wrenches", 0, { 2, 0, 0, 0, 0, 0, 0, 0, 0 }) });
        CHECK(positioned.statistics.coalesced == 1);
        CHECK(positioned.drained == 1);
        CHECK(positioned.engine.bodies[0].force == std::array<float, 3>{ 2, 0, 0 });
        CHECK(positioned.engine.bodies[0].torque == std::array<float, 3>{ 0, 0, 0 });

        // Identical batches of forces replace each other, as identical batches of state do.
        auto batch = std::make_shared<local::FiledWrite>(*single("forces", 0, { 1, 0, 0 }));
        batch->batch = true;
        batch->columns.push_back(single("forces", 2, { 3, 0, 0 })->columns.front());
        auto later = copyOf(*batch);
        auto& laterValues = std::get<array::Array>(later->columns.front().values.getStorage());
        std::fill_n(static_cast<float*>(laterValues.data()), laterValues.size(), 4.0f);
        const auto batches = fileAndApply({ batch, later });
        CHECK(batches.statistics.coalesced == 1);
        CHECK(batches.engine.bodies[0].force[0] == 4.0f);
        CHECK(batches.engine.bodies[3].force[0] == 3.0f);
    }

    TEST_CASE("forces of different keys all apply and add up: other names, other path lists, other dtypes")
    {
        // The names of one engine field key by name, as aliases of state do.
        const auto aliases = fileAndApply({ single("forces", 0, { 1, 0, 0 }), single("apply-forces", 0, { 2, 0, 0 }) });
        CHECK(aliases.statistics.coalesced == 0);
        CHECK(aliases.engine.bodies[0].force == std::array<float, 3>{ 3, 0, 0 });

        // Selections that share body 1 only: both apply, so body 1 gets the sum.
        const auto overlap = fileAndApply({ single("forces", 0, { 1, 0, 0 }), single("forces", 1, { 2, 0, 0 }) });
        CHECK(overlap.statistics.coalesced == 0);
        CHECK(overlap.engine.bodies[0].force == std::array<float, 3>{ 1, 0, 0 });
        CHECK(overlap.engine.bodies[1].force == std::array<float, 3>{ 3, 0, 0 });
        CHECK(overlap.engine.bodies[2].force == std::array<float, 3>{ 2, 0, 0 });

        // The same bodies in another order are another path list.
        auto reversed = single("forces", 0, { 2, 0, 0 });
        auto paths = viewPaths(0);
        std::reverse(paths.begin(), paths.end());
        reversed->columns.front().paths = interfaces::Query(paths);
        CHECK(local::makeRunCommand(single("forces", 0, { 1, 0, 0 })).key != local::makeRunCommand(reversed).key);

        // The values' dtype is part of the key, as for state.
        auto wide = single("forces", 0, { 1, 0, 0 });
        wide->columns.front().values = interfaces::Values(array::zeros(array::Shape({ 2, 3 }), array::Dtype::Float64()));
        CHECK(local::makeRunCommand(single("forces", 0, { 1, 0, 0 })).key != local::makeRunCommand(copyOf(*wide)).key);
        CHECK(local::makeRunCommand(copyOf(*wide)).key == local::makeRunCommand(copyOf(*wide)).key);
    }

    TEST_CASE("an action whose values select bodies is never superseded by another selection of the same form")
    {
        for (const auto* name : { "wake-up", "rigid-body:wake-up", "put-to-sleep", "rigid-body:put-to-sleep" })
        {
            CAPTURE(name);
            const auto select = [name](int32_t body)
            {
                auto write = std::make_shared<local::FiledWrite>();
                write->columns.push_back({ interfaces::Query(viewPaths(0)), name,
                                           interfaces::Values(array::Array(std::vector<int32_t>{ body })) });
                return write;
            };
            CHECK(local::makeRunCommand(select(0)).key.empty());
            auto batch = select(0);
            batch->batch = true;
            CHECK(local::makeRunCommand(batch).key.empty());
            ovstage::RunCommands journal;
            const int owner = 0;
            REQUIRE(journal.bind(&owner, 7, 1, "model"));
            for (const int32_t body : { 0, 1 })
            {
                auto command = local::makeRunCommand(select(body));
                std::shared_ptr<void> released;
                REQUIRE(journal.tryAppend(command, 7, released) == ovstage::RunCommandAppend::eAppended);
            }
            CHECK(journal.statistics().coalesced == 0);
            CHECK(journal.drain(&owner).size() == 2);
        }
    }

    TEST_CASE(
        "every force form is a force command: a later one of the same key replaces it, and each blocks a state "
        "write's replacement across it")
    {
        const auto write = [&](const std::string& name, int64_t width)
        {
            auto filed = std::make_shared<local::FiledWrite>();
            filed->columns.push_back({ interfaces::Query(std::vector<std::string>{ "/Body0" }), name,
                                       interfaces::Values(array::Array(std::vector<float>(static_cast<size_t>(width), 1.f))
                                                              .reshape(array::Shape({ 1, width }))) });
            return local::makeRunCommand(std::move(filed));
        };
        for (const auto& [name, width] :
             std::vector<std::pair<std::string, int64_t>>{ { "forces", 3 },
                                                           { "rigid-body:forces", 3 },
                                                           { "apply-forces", 3 },
                                                           { "rigid-body:apply-forces", 3 },
                                                           { "wrenches", 9 },
                                                           { "rigid-body:wrenches", 9 },
                                                           { "link-wrenches", 9 },
                                                           { "articulation:link-wrenches", 9 },
                                                           { "apply-forces-and-torques-at-position", 9 },
                                                           { "rigid-body:apply-forces-and-torques-at-position", 9 },
                                                           { "articulation:apply-forces-and-torques-at-position", 9 } })
        {
            CAPTURE(name);
            const auto command = write(name, width);
            CHECK_UNARY(command.force);
            {
                // The same force twice: the later one replaces the pending one.
                ovstage::RunCommands journal;
                const int owner = 0;
                REQUIRE_UNARY(journal.bind(&owner, 1, 1, "physx"));
                std::shared_ptr<void> released;
                const auto append = [&](ovstage::RunCommand made) { return journal.tryAppend(made, 1, released); };
                CHECK(append(write(name, width)) == ovstage::RunCommandAppend::eAppended);
                CHECK(append(write(name, width)) == ovstage::RunCommandAppend::eAppended);
                CHECK(static_cast<bool>(released));
                CHECK(journal.statistics().coalesced == 1);
                CHECK(journal.drain(&owner).size() == 1);
            }
            // A state write, the force, and the same state write: the force keeps both state writes.
            ovstage::RunCommands journal;
            const int owner = 0;
            REQUIRE_UNARY(journal.bind(&owner, 1, 1, "physx"));
            std::shared_ptr<void> released;
            const auto append = [&](ovstage::RunCommand made) { return journal.tryAppend(made, 1, released); };
            CHECK(append(write("physics:velocity", 3)) == ovstage::RunCommandAppend::eAppended);
            CHECK(append(write(name, width)) == ovstage::RunCommandAppend::eAppended);
            CHECK(append(write("physics:velocity", 3)) == ovstage::RunCommandAppend::eAppended);
            CHECK(journal.statistics().coalesced == 0);
            CHECK(journal.drain(&owner).size() == 3);
        }
    }

    TEST_CASE("masked writes, positions alone and batches over other columns are not coalesced with other forms")
    {
        const auto masked = fileAndApply({ single("articulation:dof-position-targets:masked", 0, { 1, 0, 1, 0 }),
                                           single("articulation:dof-position-targets:masked", 0, { 2, 0, 1, 0 }) });
        CHECK(masked.statistics.coalesced == 0);
        const auto forms = fileAndApply({ single("world-poses", 0, { 1, 0, 0 }), single("world-poses", 0, { 1, 0, 0, 0 }),
                                          single("world-poses", 0, { 2, 0, 0 }) });
        // The positions share a key; the orientation alone does not.
        CHECK(forms.statistics.coalesced == 1);
        CHECK(forms.engine.bodies[0].position[0] == 2.0f);

        auto batch = std::make_shared<local::FiledWrite>(*single("physics:velocity", 0, { 1, 0, 0 }));
        batch->batch = true;
        batch->columns.push_back(single("physics:angularVelocity", 0, { 0, 1, 0 })->columns.front());
        auto other = std::make_shared<local::FiledWrite>(*batch);
        other->columns.back().attribute = "physics:velocity";
        const auto batches = fileAndApply({ batch, single("physics:velocity", 0, { 7, 0, 0 }), batch, other });
        // The second batch supersedes the first; the single write and the batch of other columns do not.
        CHECK(batches.statistics.coalesced == 1);
        CHECK(batches.drained == 3);
    }
}
