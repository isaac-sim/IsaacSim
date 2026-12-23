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
#include <isaacsim/physics/manager/EntityView.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

using namespace isaacsim::physics::manager;
using namespace isaacsim::physics::registration;

namespace
{

// Minimal subclass — the registry tests don't exercise the implementation callbacks.
class StubEntityView : public EntityView
{
public:
    explicit StubEntityView(std::vector<std::string> paths) : EntityView(std::move(paths))
    {
    }
};

EntityFactory makeStubEntityFactory()
{
    return [](const std::vector<std::string>& paths, const std::optional<EntityOptions>&) -> std::shared_ptr<EntityView>
    { return std::make_shared<StubEntityView>(paths); };
}

} // namespace

//=============================================================================
// TEST: getInstance is a singleton
//=============================================================================
TEST_CASE("TensorRegistry::getInstance is a singleton")
{
    TensorRegistry& firstRegistry = TensorRegistry::getInstance();
    TensorRegistry& secondRegistry = TensorRegistry::getInstance();
    REQUIRE(&firstRegistry == &secondRegistry);
}

//=============================================================================
// TEST: registerEntity / hasEntity / createEntity round-trip
//=============================================================================
TEST_CASE("TensorRegistry: entity registration round-trip")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    SUBCASE("Initial state — registry is empty")
    {
        REQUIRE_FALSE(registry.hasEntity("test", "articulation"));
        REQUIRE(registry.listEngines().empty());
    }

    SUBCASE("registerEntity makes the (engine, entity) addressable")
    {
        const bool first = registry.registerEntity("test", "articulation", makeStubEntityFactory());
        REQUIRE(first == true);
        REQUIRE(registry.hasEntity("test", "articulation"));
    }

    SUBCASE("Catalogs bound ownership until a dynamic factory replaces or extends them")
    {
        registry.registerEntity(
            "test", "rigid-body", makeStubEntityFactory(), std::unordered_set<std::string>{ "velocities" });
        REQUIRE(registry.mayExposeAttribute("test", "velocities"));
        REQUIRE_FALSE(registry.mayExposeAttribute("test", "color"));
        registry.registerEntity("test", "custom", makeStubEntityFactory());
        REQUIRE(registry.mayExposeAttribute("test", "color"));
        registry.unregisterEntity("test", "custom");
        REQUIRE_FALSE(registry.mayExposeAttribute("test", "color"));
        registry.registerEntity("test", "rigid-body", makeStubEntityFactory());
        REQUIRE(registry.mayExposeAttribute("test", "color"));
    }

    SUBCASE("Only catalogs list a name; a factory without one lists nothing")
    {
        registry.registerEntity(
            "test", "rigid-body", makeStubEntityFactory(), std::unordered_set<std::string>{ "velocities" });
        registry.registerEntity("test", "custom", makeStubEntityFactory());
        CHECK(registry.listsAttribute("test", "", "velocities"));
        CHECK(registry.listsAttribute("test", "rigid-body", "velocities"));
        CHECK_FALSE(registry.listsAttribute("test", "custom", "velocities"));
        // The uncataloged factory may expose any name but lists none.
        CHECK(registry.mayExposeAttribute("test", "color"));
        CHECK_FALSE(registry.listsAttribute("test", "", "color"));
        CHECK_FALSE(registry.listsAttribute("other", "", "velocities"));
    }

    SUBCASE("Per-entity catalogs answer for their own entity type only")
    {
        registry.registerEntity(
            "test", "rigid-body", makeStubEntityFactory(), std::unordered_set<std::string>{ "velocities" });
        registry.registerEntity(
            "test", "articulation", makeStubEntityFactory(), std::unordered_set<std::string>{ "dof-positions" });
        CHECK(registry.mayExposeAttribute("test", "rigid-body", "velocities"));
        CHECK_FALSE(registry.mayExposeAttribute("test", "rigid-body", "dof-positions"));
        CHECK(registry.mayExposeAttribute("test", "articulation", "dof-positions"));
        CHECK_FALSE(registry.mayExposeAttribute("test", "sdf-shape", "velocities"));
        CHECK_FALSE(registry.mayExposeAttribute("other", "rigid-body", "velocities"));
        // A factory without a catalog permits any name, for its own entity type only.
        registry.registerEntity("test", "custom", makeStubEntityFactory());
        CHECK(registry.mayExposeAttribute("test", "custom", "color"));
        CHECK_FALSE(registry.mayExposeAttribute("test", "rigid-body", "color"));
        registry.registerEntity("test", "rigid-body", makeStubEntityFactory());
        CHECK(registry.mayExposeAttribute("test", "rigid-body", "color"));
    }

    SUBCASE("createEntity dispatches to the registered factory")
    {
        registry.registerEntity("test", "articulation", makeStubEntityFactory());

        std::vector<std::string> paths{ "/World/robot_0", "/World/robot_1" };
        auto view = std::static_pointer_cast<EntityView>(registry.createEntity("test", "articulation", paths));
        REQUIRE(view.get() != nullptr);
        REQUIRE(view->getPrimPathPatterns().size() == 2);
        REQUIRE(view->getPrimPathPatterns()[0] == "/World/robot_0");
        REQUIRE(view->getPrimPathPatterns()[1] == "/World/robot_1");
    }

    SUBCASE("createEntity with missing engine throws std::out_of_range")
    {
        REQUIRE_THROWS_AS(registry.createEntity("nonexistent", "articulation", {}), std::out_of_range);
    }

    SUBCASE("createEntity with missing entity-name throws std::out_of_range")
    {
        registry.registerEntity("test", "articulation", makeStubEntityFactory());
        REQUIRE_THROWS_AS(registry.createEntity("test", "rigid-body", {}), std::out_of_range);
    }

    SUBCASE("re-registering the same (engine, entity) replaces the factory")
    {
        bool first = registry.registerEntity("test", "articulation", makeStubEntityFactory());
        REQUIRE(first == true); // `true` = first-time registration
        // Re-register with a DIFFERENT factory marker — the new one should
        // shadow the old. Use a factory that produces a distinguishable
        // view (zero paths regardless of input).
        EntityFactory replacement =
            [](const std::vector<std::string>& /*paths*/, const std::optional<EntityOptions>& /*options*/)
        { return std::make_shared<StubEntityView>(std::vector<std::string>{}); };
        bool second = registry.registerEntity("test", "articulation", replacement);
        REQUIRE(second == false); // `false` = replaced an existing entry

        std::vector<std::string> paths{ "/World/robot_0" };
        auto view = std::static_pointer_cast<EntityView>(registry.createEntity("test", "articulation", paths));
        REQUIRE(view.get() != nullptr);
        REQUIRE(view->getPrimPathPatterns().empty()); // replacement factory ignores input
    }
}

//=============================================================================
// TEST: createEntity option passthrough
//=============================================================================
TEST_CASE("TensorRegistry: createEntity forwards construction options")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    // Captured by the factory below so each subcase can inspect what createEntity handed it.
    auto observed = std::make_shared<std::optional<EntityOptions>>();
    registry.registerEntity("test", "rigid-contact",
                            [observed](const std::vector<std::string>& paths,
                                       const std::optional<EntityOptions>& options) -> std::shared_ptr<IEntityView>
                            {
                                *observed = options;
                                return std::make_shared<StubEntityView>(paths);
                            });

    SUBCASE("omitted options reach the factory as std::nullopt")
    {
        registry.createEntity("test", "rigid-contact", { "/World/Sensor" });
        REQUIRE_FALSE(observed->has_value());
    }

    SUBCASE("supplied options reach the factory unchanged")
    {
        EntityOptions options;
        options["filter-patterns"] = std::vector<std::string>{ "/World/Ground" };
        options["max-contact-data-count"] = int64_t{ 64 };

        registry.createEntity("test", "rigid-contact", { "/World/Sensor" }, options);

        REQUIRE(observed->has_value());
        REQUIRE(std::get<std::vector<std::string>>((**observed).at("filter-patterns")) ==
                std::vector<std::string>{ "/World/Ground" });
        REQUIRE(std::get<int64_t>((**observed).at("max-contact-data-count")) == 64);
    }
}

//=============================================================================
// TEST: per-engine isolation — registrations don't leak across engine names
//=============================================================================
TEST_CASE("TensorRegistry: per-engine isolation")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    registry.registerEntity("physx", "articulation", makeStubEntityFactory());
    registry.registerEntity("newton", "articulation", makeStubEntityFactory());
    registry.registerEntity("physx", "rigid-body", makeStubEntityFactory());

    REQUIRE(registry.hasEntity("physx", "articulation"));
    REQUIRE(registry.hasEntity("physx", "rigid-body"));
    REQUIRE(registry.hasEntity("newton", "articulation"));
    REQUIRE_FALSE(registry.hasEntity("newton", "rigid-body"));

    // Registering factories makes a simulation name addressable; it does not declare an engine.
    auto engines = registry.listSimulations();
    REQUIRE(engines.size() == 2);
    bool foundPhysx = false;
    bool foundNewton = false;
    for (const auto& engine : engines)
    {
        if (engine == "physx")
        {
            foundPhysx = true;
        }
        if (engine == "newton")
        {
            foundNewton = true;
        }
    }
    REQUIRE(foundPhysx);
    REQUIRE(foundNewton);
}

//=============================================================================
// TEST: listEntities reports exactly what was registered for a given engine
//=============================================================================
TEST_CASE("TensorRegistry: listEntities")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    REQUIRE(registry.listEntities("physx").empty());

    registry.registerEntity("physx", "articulation", makeStubEntityFactory());
    registry.registerEntity("physx", "rigid-body", makeStubEntityFactory());
    registry.registerEntity("physx", "rigid-contact", makeStubEntityFactory());

    auto entities = registry.listEntities("physx");
    REQUIRE(entities.size() == 3);

    bool foundArticulation = false;
    bool foundRigidBody = false;
    bool foundRigidContact = false;
    for (const auto& entityName : entities)
    {
        if (entityName == "articulation")
        {
            foundArticulation = true;
        }
        if (entityName == "rigid-body")
        {
            foundRigidBody = true;
        }
        if (entityName == "rigid-contact")
        {
            foundRigidContact = true;
        }
    }
    REQUIRE(foundArticulation);
    REQUIRE(foundRigidBody);
    REQUIRE(foundRigidContact);

    // A different engine has its own entity list.
    REQUIRE(registry.listEntities("newton").empty());
    // A non-registered engine returns an empty list, not an error.
    REQUIRE(registry.listEntities("nonexistent").empty());
}

//=============================================================================
// TEST: unregisterEntity
//=============================================================================
TEST_CASE("TensorRegistry: unregister")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    SUBCASE("unregisterEntity removes the (engine, entity) pair")
    {
        registry.registerEntity("test", "articulation", makeStubEntityFactory());
        REQUIRE(registry.hasEntity("test", "articulation"));

        bool removed = registry.unregisterEntity("test", "articulation");
        REQUIRE(removed == true);
        REQUIRE_FALSE(registry.hasEntity("test", "articulation"));
    }

    SUBCASE("unregisterEntity returns false for a missing entry")
    {
        bool removed = registry.unregisterEntity("nope", "articulation");
        REQUIRE(removed == false);
    }
}

//=============================================================================
// TEST: entity-type resolver registration and resolution
//=============================================================================
TEST_CASE("TensorRegistry: entity-type resolver round-trip")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    auto observedPaths = std::make_shared<std::vector<std::string>>();
    const EntityTypeResolver resolver = [observedPaths](const std::vector<std::string>& paths)
    {
        *observedPaths = paths;
        return std::vector<std::string>{ "articulation", "rigid-body" };
    };

    SUBCASE("resolveEntityTypes forwards the paths and returns the resolver's types")
    {
        REQUIRE(registry.registerEntityTypeResolver("test", resolver));
        const std::vector<std::string> paths{ "/World/robot_0", "/World/robot_1" };
        CHECK_EQ(registry.resolveEntityTypes("test", paths), std::vector<std::string>{ "articulation", "rigid-body" });
        CHECK_EQ(*observedPaths, paths);
    }

    SUBCASE("Per-path resolution is optional and follows the lifetime of the registration")
    {
        using Rows = std::vector<std::vector<std::string>>;
        const std::vector<std::string> paths{ "/B", "/A" };
        CHECK_FALSE(registry.resolveEntityTypesByPath("test", paths));
        REQUIRE(registry.registerEntityTypeResolver("test", resolver,
                                                    [&](const auto& input)
                                                    {
                                                        *observedPaths = input;
                                                        return Rows{ {}, { "rigid-body" } };
                                                    }));
        auto classified = registry.resolveEntityTypesByPath("test", paths);
        REQUIRE(classified);
        CHECK_EQ(*classified, Rows{ {}, { "rigid-body" } });
        CHECK_EQ(*observedPaths, paths);
        CHECK_FALSE(registry.registerEntityTypeResolver("test", resolver, [](const auto&) { return Rows{}; }));
        CHECK_THROWS_AS(registry.resolveEntityTypesByPath("test", paths), std::runtime_error);
        CHECK_FALSE(registry.registerEntityTypeResolver("test", resolver));
        CHECK_FALSE(registry.resolveEntityTypesByPath("test", paths));
    }

    SUBCASE("re-registering replaces the resolver")
    {
        registry.registerEntityTypeResolver("test", resolver);
        CHECK_FALSE(registry.registerEntityTypeResolver(
            "test", [](const std::vector<std::string>&) { return std::vector<std::string>{}; }));
        CHECK(registry.resolveEntityTypes("test", { "/World/robot_0" }).empty());
        CHECK(observedPaths->empty());
    }

    SUBCASE("resolvers are isolated per simulation name")
    {
        registry.registerEntityTypeResolver("test", resolver);
        registry.registerEntityTypeResolver(
            "other", [](const std::vector<std::string>&) { return std::vector<std::string>{ "rigid-contact" }; });
        CHECK_EQ(registry.resolveEntityTypes("other", { "/World/X" }), std::vector<std::string>{ "rigid-contact" });
        REQUIRE(registry.unregisterEntityTypeResolver("other"));
        CHECK_EQ(registry.resolveEntityTypes("test", { "/World/X" }),
                 std::vector<std::string>{ "articulation", "rigid-body" });
    }

    SUBCASE("the resolver is invoked outside the registry lock")
    {
        // Re-locks the registry mutex on the same thread, so this deadlocks if the resolver runs under the lock.
        registry.registerEntity("test", "rigid-body", makeStubEntityFactory());
        registry.registerEntityTypeResolver("test",
                                            [](const std::vector<std::string>&)
                                            {
                                                return TensorRegistry::getInstance().hasEntity("test", "rigid-body") ?
                                                           std::vector<std::string>{ "rigid-body" } :
                                                           std::vector<std::string>{};
                                            });
        CHECK_EQ(registry.resolveEntityTypes("test", { "/World/X" }), std::vector<std::string>{ "rigid-body" });
    }

    SUBCASE("unregisterEntityTypeResolver removes the resolver once")
    {
        registry.registerEntityTypeResolver("test", resolver);
        CHECK(registry.unregisterEntityTypeResolver("test"));
        CHECK_FALSE(registry.unregisterEntityTypeResolver("test"));
        CHECK_THROWS_AS(registry.resolveEntityTypes("test", { "/World/X" }), std::out_of_range);
    }

    SUBCASE("resolveEntityTypes without a resolver throws std::out_of_range")
    {
        // A factory alone does not make the simulation name resolvable.
        registry.registerEntity("test", "articulation", makeStubEntityFactory());
        CHECK_THROWS_AS(registry.resolveEntityTypes("test", { "/World/X" }), std::out_of_range);
    }

    SUBCASE("an empty resolver is rejected")
    {
        CHECK_THROWS_AS(registry.registerEntityTypeResolver("test", EntityTypeResolver{}), std::invalid_argument);
        CHECK_THROWS_AS(registry.resolveEntityTypes("test", { "/World/X" }), std::out_of_range);
    }

    SUBCASE("resolver exceptions propagate")
    {
        registry.registerEntityTypeResolver("test",
                                            [](const std::vector<std::string>&) -> std::vector<std::string>
                                            { throw std::runtime_error("resolver failed"); });
        CHECK_THROWS_AS(registry.resolveEntityTypes("test", { "/World/X" }), std::runtime_error);
    }

    SUBCASE("Schema rules registered with a resolver name a prim's entity types until it is replaced or removed")
    {
        using Types = std::vector<std::string>;
        CHECK(registry.entityTypesOfSchemas("test", { "PhysicsRigidBodyAPI" }).empty());
        registry.registerEntityTypeResolver("test", resolver, {},
                                            { { "rigid-body", { "PhysicsRigidBodyAPI" } },
                                              { "rigid-contact", { "PhysicsRigidBodyAPI", "PhysxContactReportAPI" } },
                                              { "empty", {} } });
        // Every schema of a rule must be applied; types come in rule order, and a rule without schemas never matches.
        CHECK_EQ(registry.entityTypesOfSchemas("test", { "PhysxContactReportAPI", "PhysicsRigidBodyAPI" }),
                 Types{ "rigid-body", "rigid-contact" });
        CHECK_EQ(registry.entityTypesOfSchemas("test", { "PhysicsRigidBodyAPI" }), Types{ "rigid-body" });
        CHECK(registry.entityTypesOfSchemas("test", { "PhysxContactReportAPI" }).empty());
        CHECK(registry.entityTypesOfSchemas("test", {}).empty());
        CHECK(registry.entityTypesOfSchemas("other", { "PhysicsRigidBodyAPI" }).empty());
        // A resolver registered without rules replaces them, and removing the resolver removes them.
        registry.registerEntityTypeResolver("test", resolver);
        CHECK(registry.entityTypesOfSchemas("test", { "PhysicsRigidBodyAPI" }).empty());
        registry.registerEntityTypeResolver("test", resolver, {}, { { "rigid-body", { "PhysicsRigidBodyAPI" } } });
        registry.unregisterEntityTypeResolver("test");
        CHECK(registry.entityTypesOfSchemas("test", { "PhysicsRigidBodyAPI" }).empty());
    }

    SUBCASE("Schema rules agree with a check of every rule against random applied schemas")
    {
        const std::vector<std::string> schemas{ "A", "B", "C", "D", "E" };
        std::mt19937 random(20261128);
        for (int trial = 0; trial < 200; ++trial)
        {
            std::vector<EntitySchemaRule> rules;
            const auto count = random() % 6;
            for (size_t index = 0; index < count; ++index)
            {
                EntitySchemaRule rule{ "type" + std::to_string(random() % 4), {} };
                for (const auto& schema : schemas)
                {
                    if (random() % 3 == 0)
                    {
                        rule.schemas.push_back(schema);
                    }
                }
                rules.push_back(std::move(rule));
            }
            std::vector<std::string> applied;
            for (const auto& schema : schemas)
            {
                if (random() % 2 == 0)
                {
                    applied.push_back(schema);
                }
            }
            std::shuffle(applied.begin(), applied.end(), random);
            registry.registerEntityTypeResolver("test", resolver, {}, rules);
            std::vector<std::string> expected;
            for (const auto& rule : rules)
            {
                bool all = !rule.schemas.empty();
                for (const auto& schema : rule.schemas)
                {
                    all = all && std::count(applied.begin(), applied.end(), schema) > 0;
                }
                if (all)
                {
                    expected.push_back(rule.entityType);
                }
            }
            CAPTURE(trial);
            CHECK_EQ(registry.entityTypesOfSchemas("test", applied), expected);
        }
    }

    registry.clearForTesting();
}

//=============================================================================
// TEST: clearForTesting resets the registry
//=============================================================================
TEST_CASE("TensorRegistry::clearForTesting wipes all state")
{
    TensorRegistry& registry = TensorRegistry::getInstance();

    registry.registerEntity("test", "articulation", makeStubEntityFactory());
    registry.registerEntityTypeResolver(
        "test", [](const std::vector<std::string>&) { return std::vector<std::string>{}; });
    registry.registerEngine("test");
    REQUIRE(registry.hasEntity("test", "articulation"));

    registry.clearForTesting();

    REQUIRE_FALSE(registry.hasEntity("test", "articulation"));
    REQUIRE_THROWS_AS(registry.resolveEntityTypes("test", {}), std::out_of_range);
    REQUIRE(registry.listEngines().empty());
}

//=============================================================================
// TEST: PhysicsManager::createEntity forwards to the registry
//=============================================================================
TEST_CASE("PhysicsManager::createEntity forwards paths and options")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    auto observedPaths = std::make_shared<std::vector<std::string>>();
    auto observedOptions = std::make_shared<std::optional<EntityOptions>>();
    registry.registerEntity(
        "test", "rigid-contact",
        [observedPaths, observedOptions](const std::vector<std::string>& paths,
                                         const std::optional<EntityOptions>& options) -> std::shared_ptr<IEntityView>
        {
            *observedPaths = paths;
            *observedOptions = options;
            return std::make_shared<StubEntityView>(paths);
        });

    isaacsim::physics::manager::PhysicsManager& manager = isaacsim::physics::manager::PhysicsManager::getInstance();

    SUBCASE("a single path is wrapped into a one-element list")
    {
        manager.createEntity("test", "rigid-contact", std::string("/World/Sensor"));
        REQUIRE(*observedPaths == std::vector<std::string>{ "/World/Sensor" });
        REQUIRE_FALSE(observedOptions->has_value());
    }

    SUBCASE("options reach the registered factory")
    {
        EntityOptions options;
        options["max-contact-data-count"] = int64_t{ 32 };
        manager.createEntity("test", "rigid-contact", std::vector<std::string>{ "/World/Sensor" }, options);
        REQUIRE(observedOptions->has_value());
        REQUIRE(std::get<int64_t>((**observedOptions).at("max-contact-data-count")) == 32);
    }
}

//=============================================================================
// TEST: PhysicsManager::resolveEntityTypes forwards to the registry
//=============================================================================
TEST_CASE("PhysicsManager::resolveEntityTypes forwards paths")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();

    auto observedPaths = std::make_shared<std::vector<std::string>>();
    registry.registerEntityTypeResolver("test",
                                        [observedPaths](const std::vector<std::string>& paths)
                                        {
                                            *observedPaths = paths;
                                            return std::vector<std::string>{ "rigid-body" };
                                        });

    isaacsim::physics::manager::PhysicsManager& manager = isaacsim::physics::manager::PhysicsManager::getInstance();

    SUBCASE("a single path is wrapped into a one-element list")
    {
        CHECK_EQ(
            manager.resolveEntityTypes("test", std::string("/World/Cube")), std::vector<std::string>{ "rigid-body" });
        CHECK_EQ(*observedPaths, std::vector<std::string>{ "/World/Cube" });
    }

    SUBCASE("a path list is forwarded as is")
    {
        const std::vector<std::string> paths{ "/World/Cube_0", "/World/Cube_1" };
        CHECK_EQ(manager.resolveEntityTypes("test", paths), std::vector<std::string>{ "rigid-body" });
        CHECK_EQ(*observedPaths, paths);
    }

    SUBCASE("an unknown simulation name throws std::out_of_range")
    {
        CHECK_THROWS_AS(manager.resolveEntityTypes("unknown", std::string("/World/Cube")), std::out_of_range);
    }

    registry.clearForTesting();
}

//=============================================================================
// TEST: replaced and removed factories are destroyed after the registry unlocks
//=============================================================================
namespace
{

// What the factory's captured guard saw when it was destroyed.
struct DestroyObservation
{
    int destroyedCount = 0;
    bool entityRegistered = false;
};

// Queries the registry from its destructor; this re-locks the registry mutex on the same thread, so it deadlocks
// if the registry destroys the factory while still holding the lock.
class RegistryQueryOnDestroy
{
public:
    explicit RegistryQueryOnDestroy(std::shared_ptr<DestroyObservation> observation)
        : m_observation(std::move(observation))
    {
    }

    RegistryQueryOnDestroy(const RegistryQueryOnDestroy&) = delete;
    RegistryQueryOnDestroy& operator=(const RegistryQueryOnDestroy&) = delete;

    ~RegistryQueryOnDestroy()
    {
        ++m_observation->destroyedCount;
        m_observation->entityRegistered = TensorRegistry::getInstance().hasEntity("test", "articulation");
    }

private:
    std::shared_ptr<DestroyObservation> m_observation;
};

EntityFactory makeFactoryQueryingOnDestroy(const std::shared_ptr<DestroyObservation>& observation)
{
    auto guard = std::make_shared<RegistryQueryOnDestroy>(observation);
    return [guard](const std::vector<std::string>& paths,
                   const std::optional<EntityOptions>&) -> std::shared_ptr<EntityView>
    { return std::make_shared<StubEntityView>(paths); };
}

EntityTypeResolver makeResolverQueryingOnDestroy(const std::shared_ptr<DestroyObservation>& observation)
{
    auto guard = std::make_shared<RegistryQueryOnDestroy>(observation);
    return [guard](const std::vector<std::string>&) { return std::vector<std::string>{}; };
}

// Clears the registry when the test case exits, including when a REQUIRE throws.
struct ClearRegistryOnExit
{
    ~ClearRegistryOnExit()
    {
        TensorRegistry::getInstance().clearForTesting();
    }
};

} // namespace

TEST_CASE("TensorRegistry: factories are destroyed outside the registry lock")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();
    const ClearRegistryOnExit clearOnExit;
    auto observation = std::make_shared<DestroyObservation>();
    registry.registerEntity("test", "articulation", makeFactoryQueryingOnDestroy(observation));
    REQUIRE_EQ(observation->destroyedCount, 0);

    SUBCASE("registerEntity replacing a factory")
    {
        registry.registerEntity("test", "articulation", makeStubEntityFactory());
        CHECK_EQ(observation->destroyedCount, 1);
        CHECK(observation->entityRegistered);
    }

    SUBCASE("unregisterEntity")
    {
        REQUIRE(registry.unregisterEntity("test", "articulation"));
        CHECK_EQ(observation->destroyedCount, 1);
        CHECK_FALSE(observation->entityRegistered);
    }

    SUBCASE("clearForTesting")
    {
        registry.clearForTesting();
        CHECK_EQ(observation->destroyedCount, 1);
        CHECK_FALSE(observation->entityRegistered);
    }
}

TEST_CASE("TensorRegistry: entity-type resolvers are destroyed outside the registry lock")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();
    const ClearRegistryOnExit clearOnExit;
    auto observation = std::make_shared<DestroyObservation>();
    registry.registerEntityTypeResolver("test", makeResolverQueryingOnDestroy(observation));
    REQUIRE_EQ(observation->destroyedCount, 0);

    SUBCASE("registerEntityTypeResolver replacing a resolver")
    {
        registry.registerEntityTypeResolver(
            "test", [](const std::vector<std::string>&) { return std::vector<std::string>{}; });
        CHECK_EQ(observation->destroyedCount, 1);
    }

    SUBCASE("unregisterEntityTypeResolver")
    {
        REQUIRE(registry.unregisterEntityTypeResolver("test"));
        CHECK_EQ(observation->destroyedCount, 1);
    }

    SUBCASE("clearForTesting")
    {
        registry.clearForTesting();
        CHECK_EQ(observation->destroyedCount, 1);
    }
}

//=============================================================================
// TEST: PhysicsManager::createEntity returns only EntityView instances
//=============================================================================
TEST_CASE("PhysicsManager::createEntity returns the factory's EntityView")
{
    TensorRegistry& registry = TensorRegistry::getInstance();
    registry.clearForTesting();
    const PhysicsManager& manager = PhysicsManager::getInstance();

    SUBCASE("an EntityView is returned with every path pattern")
    {
        registry.registerEntity("test", "articulation", makeStubEntityFactory());

        const std::shared_ptr<EntityView> view =
            manager.createEntity("test", "articulation", std::vector<std::string>{ "/World/a", "/World/b" });
        REQUIRE(static_cast<bool>(view));
        REQUIRE(view->getPrimPathPatterns() == std::vector<std::string>{ "/World/a", "/World/b" });
    }

    SUBCASE("a factory that returns no view yields an empty pointer")
    {
        registry.registerEntity(
            "test", "articulation",
            [](const std::vector<std::string>&, const std::optional<EntityOptions>&) -> std::shared_ptr<IEntityView>
            { return nullptr; });

        REQUIRE_FALSE(static_cast<bool>(manager.createEntity("test", "articulation", std::string("/World/a"))));
    }

    SUBCASE("a view that is not an EntityView is rejected")
    {
        class BareEntityView : public IEntityView
        {
        };
        registry.registerEntity(
            "test", "articulation",
            [](const std::vector<std::string>&, const std::optional<EntityOptions>&) -> std::shared_ptr<IEntityView>
            { return std::make_shared<BareEntityView>(); });

        REQUIRE_THROWS_WITH_AS(manager.createEntity("test", "articulation", std::string("/World/a")),
                               doctest::Contains("'articulation' factory of 'test' returned a view that is not an "
                                                 "EntityView"),
                               std::runtime_error);
    }

    registry.clearForTesting();
}
