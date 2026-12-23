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

#include "NoDestructor.hpp"

#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>

#include <algorithm>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

struct TensorRegistry::Implementation
{
    mutable std::mutex mutex;
    // (simulationName, entityName) -> factory
    struct Factory
    {
        EntityFactory create;
        std::optional<std::unordered_set<std::string>> attributes;
        /// The form that takes a simulation identifier, if the engine registered one.
        SimulationEntityFactory createFor;
    };
    std::unordered_map<std::string, std::unordered_map<std::string, Factory>> entityFactories;
    // simulationName -> entity-type resolvers
    struct Resolvers
    {
        EntityTypeResolver selection;
        PerPathEntityTypeResolver perPath;
        std::vector<EntitySchemaRule> schemaRules;
        /// The forms that take a simulation identifier, if the engine registered them.
        SimulationEntityTypeResolver selectionFor;
        SimulationPerPathEntityTypeResolver perPathFor;
    };
    std::unordered_map<std::string, Resolvers> entityTypeResolvers;
    // Declared engine names. An engine is a kind of simulator; the maps above are keyed by simulation name,
    // of which one engine may have several. Keeping them apart is what stops a live simulation from reading
    // as an engine, and an engine from implying a simulation exists.
    std::set<std::string> engines;
};

using isaacsim::physics::registration::details::NoDestructor;

TensorRegistry& TensorRegistry::getInstance()
{
    static TensorRegistry s_registry;
    return s_registry;
}

TensorRegistry::Implementation& TensorRegistry::_getImplementationStorage()
{
    // Process-lifetime singleton, intentionally never destroyed. The factory
    // maps hold std::function callbacks that capture Python objects
    // (nanobind::callable) from the language bindings, so this destructor has no
    // safe time to run: mid-process it would break live consumers, and at
    // process exit it runs after Py_Finalize(), where releasing those Python
    // references use-after-frees the finalized interpreter. NoDestructor
    // constructs the Implementation once, in place, and never destructs it.
    static NoDestructor<Implementation> s_implementation;
    return *s_implementation;
}

TensorRegistry::Implementation& TensorRegistry::_getImplementation()
{
    return _getImplementationStorage();
}

const TensorRegistry::Implementation& TensorRegistry::_getImplementation() const
{
    return _getImplementationStorage();
}

bool TensorRegistry::registerEntity(const std::string& simulationName, const std::string& entityName, EntityFactory factory)
{
    return registerEntity(simulationName, entityName, std::move(factory), std::nullopt);
}

bool TensorRegistry::registerEntity(const std::string& simulationName,
                                    const std::string& entityName,
                                    EntityFactory factory,
                                    std::optional<std::unordered_set<std::string>> attributes)
{
    if (!factory)
    {
        throw std::invalid_argument("registerEntity: factory must not be null (simulation='" + simulationName +
                                    "', entity='" + entityName + "')");
    }
    // Destroy a replaced factory after unlocking: releasing a Python-backed factory takes the GIL, and taking it
    // under the mutex deadlocks with a GIL-holding thread waiting for the mutex.
    Implementation::Factory replacedFactory;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    auto& simulationFactories = implementation.entityFactories[simulationName];
    const auto [factoryIterator, isNew] = simulationFactories.try_emplace(entityName);
    replacedFactory = std::move(factoryIterator->second);
    factoryIterator->second = { std::move(factory), std::move(attributes), /*createFor=*/{} };
    return isNew;
}

bool TensorRegistry::registerSimulationEntity(const std::string& simulationName,
                                              const std::string& entityName,
                                              SimulationEntityFactory factory,
                                              std::optional<std::unordered_set<std::string>> attributes)
{
    if (!factory)
    {
        throw std::invalid_argument("registerSimulationEntity: factory must not be null (simulation='" +
                                    simulationName + "', entity='" + entityName + "')");
    }
    EntityFactory byName = [simulationName, factory](
                               const std::vector<std::string>& paths, const std::optional<EntityOptions>& options)
    { return factory(getActiveSimulationId(simulationName), paths, options); };
    // Destroyed after unlocking; see registerEntity().
    Implementation::Factory replacedFactory;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    auto& simulationFactories = implementation.entityFactories[simulationName];
    const auto [factoryIterator, isNew] = simulationFactories.try_emplace(entityName);
    replacedFactory = std::move(factoryIterator->second);
    factoryIterator->second = { std::move(byName), std::move(attributes), std::move(factory) };
    return isNew;
}

std::shared_ptr<IEntityView> TensorRegistry::createEntity(SimulationId simulation,
                                                          const std::string& entityName,
                                                          const std::vector<std::string>& paths,
                                                          const std::optional<EntityOptions>& options) const
{
    const auto simulationName = getSimulationName(simulation);
    if (simulationName.empty())
    {
        throw std::out_of_range("createEntity: simulation " + std::to_string(simulation.id) + " is not registered");
    }
    Implementation::Factory factory;
    {
        const Implementation& implementation = _getImplementation();
        std::lock_guard<std::mutex> lockGuard(implementation.mutex);
        const auto simulationIterator = implementation.entityFactories.find(simulationName);
        if (simulationIterator == implementation.entityFactories.end() || !simulationIterator->second.count(entityName))
        {
            throw std::out_of_range("createEntity: entity '" + entityName + "' not registered for simulation '" +
                                    simulationName + "'");
        }
        factory = simulationIterator->second.at(entityName);
    }
    if (factory.createFor)
    {
        return factory.createFor(simulation, paths, options);
    }
    if (getActiveSimulationId(simulationName) != simulation)
    {
        throw UnscopedSimulationError("Simulation '" + simulationName +
                                      "' is not active and its engine has no views for an inactive simulation");
    }
    return factory.create(paths, options);
}

bool TensorRegistry::mayExposeAttribute(const std::string& simulationName, const std::string& attribute) const
{
    const auto& impl = _getImplementation();
    std::lock_guard lock(impl.mutex);
    const auto found = impl.entityFactories.find(simulationName);
    return found != impl.entityFactories.end() &&
           std::any_of(found->second.begin(), found->second.end(),
                       [&](const auto& entry)
                       { return !entry.second.attributes || entry.second.attributes->count(attribute); });
}

bool TensorRegistry::mayExposeAttribute(const std::string& simulationName,
                                        const std::string& entityName,
                                        const std::string& attribute) const
{
    const auto& impl = _getImplementation();
    std::lock_guard lock(impl.mutex);
    const auto found = impl.entityFactories.find(simulationName);
    if (found == impl.entityFactories.end())
    {
        return false;
    }
    const auto factory = found->second.find(entityName);
    return factory != found->second.end() &&
           (!factory->second.attributes || factory->second.attributes->count(attribute));
}

bool TensorRegistry::listsAttribute(const std::string& simulationName,
                                    const std::string& entityName,
                                    const std::string& attribute) const
{
    const auto& impl = _getImplementation();
    std::lock_guard lock(impl.mutex);
    const auto found = impl.entityFactories.find(simulationName);
    return found != impl.entityFactories.end() &&
           std::any_of(found->second.begin(), found->second.end(),
                       [&](const auto& entry)
                       {
                           return (entityName.empty() || entry.first == entityName) && entry.second.attributes &&
                                  entry.second.attributes->count(attribute);
                       });
}

bool TensorRegistry::unregisterEntity(const std::string& simulationName, const std::string& entityName)
{
    // Destroyed after unlocking; see registerEntity().
    Implementation::Factory removedFactory;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    auto simulationIterator = implementation.entityFactories.find(simulationName);
    if (simulationIterator == implementation.entityFactories.end())
    {
        return false;
    }
    auto factoryIterator = simulationIterator->second.find(entityName);
    if (factoryIterator == simulationIterator->second.end())
    {
        return false;
    }
    removedFactory = std::move(factoryIterator->second);
    simulationIterator->second.erase(factoryIterator);
    if (simulationIterator->second.empty())
    {
        implementation.entityFactories.erase(simulationIterator);
    }
    return true;
}

bool TensorRegistry::hasEntity(const std::string& simulationName, const std::string& entityName) const
{
    const Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    const auto simulationIterator = implementation.entityFactories.find(simulationName);
    if (simulationIterator == implementation.entityFactories.end())
    {
        return false;
    }
    return simulationIterator->second.find(entityName) != simulationIterator->second.end();
}

std::shared_ptr<IEntityView> TensorRegistry::createEntity(const std::string& simulationName,
                                                          const std::string& entityName,
                                                          const std::vector<std::string>& paths,
                                                          const std::optional<EntityOptions>& options) const
{
    EntityFactory factory;
    {
        const Implementation& implementation = _getImplementation();
        std::lock_guard<std::mutex> lockGuard(implementation.mutex);
        const auto simulationIterator = implementation.entityFactories.find(simulationName);
        if (simulationIterator == implementation.entityFactories.end())
        {
            throw std::out_of_range("createEntity: no factories registered for simulation '" + simulationName + "'");
        }
        const auto factoryIterator = simulationIterator->second.find(entityName);
        if (factoryIterator == simulationIterator->second.end())
        {
            throw std::out_of_range("createEntity: entity '" + entityName + "' not registered for simulation '" +
                                    simulationName + "'");
        }
        factory = factoryIterator->second.create;
    }
    return factory(paths, options);
}

bool TensorRegistry::registerEntityTypeResolver(const std::string& simulationName, EntityTypeResolver resolver)
{
    return registerEntityTypeResolver(simulationName, std::move(resolver), {}, {});
}

bool TensorRegistry::registerEntityTypeResolver(const std::string& simulationName,
                                                EntityTypeResolver resolver,
                                                PerPathEntityTypeResolver perPath)
{
    return registerEntityTypeResolver(simulationName, std::move(resolver), std::move(perPath), {});
}

bool TensorRegistry::registerEntityTypeResolver(const std::string& simulationName,
                                                EntityTypeResolver resolver,
                                                PerPathEntityTypeResolver perPath,
                                                std::vector<EntitySchemaRule> schemaRules)
{
    if (!resolver)
    {
        throw std::invalid_argument("registerEntityTypeResolver: resolver must not be null (simulation='" +
                                    simulationName + "')");
    }
    // Destroyed after unlocking; see registerEntity().
    Implementation::Resolvers replacedResolver;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    const auto [resolverIterator, isNew] = implementation.entityTypeResolvers.try_emplace(simulationName);
    replacedResolver = std::move(resolverIterator->second);
    resolverIterator->second = { std::move(resolver), std::move(perPath), std::move(schemaRules), /*selectionFor=*/{},
                                 /*perPathFor=*/{} };
    return isNew;
}

bool TensorRegistry::registerSimulationEntityTypeResolver(const std::string& simulationName,
                                                          SimulationEntityTypeResolver resolver,
                                                          SimulationPerPathEntityTypeResolver perPath,
                                                          std::vector<EntitySchemaRule> schemaRules)
{
    if (!resolver)
    {
        throw std::invalid_argument("registerSimulationEntityTypeResolver: resolver must not be null (simulation='" +
                                    simulationName + "')");
    }
    EntityTypeResolver byName = [simulationName, resolver](const std::vector<std::string>& paths)
    { return resolver(getActiveSimulationId(simulationName), paths); };
    PerPathEntityTypeResolver perPathByName;
    if (perPath)
    {
        perPathByName = [simulationName, perPath](const std::vector<std::string>& paths)
        { return perPath(getActiveSimulationId(simulationName), paths); };
    }
    // Destroyed after unlocking; see registerEntity().
    Implementation::Resolvers replacedResolver;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    const auto [resolverIterator, isNew] = implementation.entityTypeResolvers.try_emplace(simulationName);
    replacedResolver = std::move(resolverIterator->second);
    resolverIterator->second = { std::move(byName), std::move(perPathByName), std::move(schemaRules),
                                 std::move(resolver), std::move(perPath) };
    return isNew;
}

/** @brief A simulation's resolvers, copied under the lock, and whether it is its name's active simulation. */
struct TensorRegistry::SimulationResolvers
{
    std::string name;
    Implementation::Resolvers resolvers;
    bool active = false;
};

std::optional<TensorRegistry::SimulationResolvers> TensorRegistry::_resolversOf(SimulationId simulation) const
{
    SimulationResolvers found{ getSimulationName(simulation), {}, false };
    if (found.name.empty())
    {
        return std::nullopt;
    }
    {
        const auto& impl = _getImplementation();
        std::lock_guard lock(impl.mutex);
        const auto entry = impl.entityTypeResolvers.find(found.name);
        if (entry == impl.entityTypeResolvers.end())
        {
            return std::nullopt;
        }
        found.resolvers = entry->second;
    }
    found.active = getActiveSimulationId(found.name) == simulation;
    return found;
}

std::vector<std::string> TensorRegistry::resolveEntityTypes(SimulationId simulation,
                                                            const std::vector<std::string>& paths) const
{
    const auto found = _resolversOf(simulation);
    if (!found)
    {
        throw std::out_of_range("resolveEntityTypes: no entity-type resolver registered for simulation " +
                                std::to_string(simulation.id));
    }
    if (found->resolvers.selectionFor)
    {
        return found->resolvers.selectionFor(simulation, paths);
    }
    if (!found->active)
    {
        throw UnscopedSimulationError("Simulation '" + found->name +
                                      "' is not active and its engine resolves no entity types for an inactive "
                                      "simulation");
    }
    return found->resolvers.selection(paths);
}

std::optional<std::vector<std::vector<std::string>>> TensorRegistry::resolveEntityTypesByPath(
    SimulationId simulation, const std::vector<std::string>& paths) const
{
    const auto found = _resolversOf(simulation);
    if (!found)
    {
        return std::nullopt;
    }
    if (!found->resolvers.perPathFor)
    {
        return found->active ? resolveEntityTypesByPath(found->name, paths) : std::nullopt;
    }
    auto types = found->resolvers.perPathFor(simulation, paths);
    if (types.size() != paths.size())
    {
        throw std::runtime_error("resolveEntityTypesByPath: the resolver returned " + std::to_string(types.size()) +
                                 " rows for " + std::to_string(paths.size()) + " paths");
    }
    return types;
}

bool TensorRegistry::unregisterEntityTypeResolver(const std::string& simulationName)
{
    // Destroyed after unlocking; see registerEntity().
    Implementation::Resolvers removedResolver;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    const auto resolverIterator = implementation.entityTypeResolvers.find(simulationName);
    if (resolverIterator == implementation.entityTypeResolvers.end())
    {
        return false;
    }
    removedResolver = std::move(resolverIterator->second);
    implementation.entityTypeResolvers.erase(resolverIterator);
    return true;
}

std::vector<std::string> TensorRegistry::resolveEntityTypes(const std::string& simulationName,
                                                            const std::vector<std::string>& paths) const
{
    EntityTypeResolver resolver;
    {
        const Implementation& implementation = _getImplementation();
        std::lock_guard<std::mutex> lockGuard(implementation.mutex);
        const auto resolverIterator = implementation.entityTypeResolvers.find(simulationName);
        if (resolverIterator == implementation.entityTypeResolvers.end())
        {
            throw std::out_of_range("resolveEntityTypes: no entity-type resolver registered for simulation '" +
                                    simulationName + "'");
        }
        resolver = resolverIterator->second.selection;
    }
    // Invoked outside the lock so the resolver may call back into the registry.
    return resolver(paths);
}

std::vector<std::string> TensorRegistry::entityTypesOfSchemas(const std::string& simulationName,
                                                              const std::vector<std::string>& appliedSchemas) const
{
    const Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    const auto found = implementation.entityTypeResolvers.find(simulationName);
    if (found == implementation.entityTypeResolvers.end())
    {
        return {};
    }
    const auto applied = [&](const std::string& schema)
    { return std::find(appliedSchemas.begin(), appliedSchemas.end(), schema) != appliedSchemas.end(); };
    std::vector<std::string> entityTypes;
    for (const auto& rule : found->second.schemaRules)
    {
        if (!rule.schemas.empty() && std::all_of(rule.schemas.begin(), rule.schemas.end(), applied))
        {
            entityTypes.push_back(rule.entityType);
        }
    }
    return entityTypes;
}

std::optional<std::vector<std::vector<std::string>>> TensorRegistry::resolveEntityTypesByPath(
    const std::string& simulationName, const std::vector<std::string>& paths) const
{
    PerPathEntityTypeResolver resolve;
    {
        const auto& impl = _getImplementation();
        std::lock_guard lock(impl.mutex);
        const auto found = impl.entityTypeResolvers.find(simulationName);
        if (found == impl.entityTypeResolvers.end() || !found->second.perPath)
        {
            return std::nullopt;
        }
        resolve = found->second.perPath;
    }
    auto rows = resolve(paths);
    if (rows.size() != paths.size())
    {
        throw std::runtime_error("Engine returned an incorrect number of entity-type rows");
    }
    return rows;
}

bool TensorRegistry::registerEngine(const std::string& engine)
{
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    return implementation.engines.insert(engine).second;
}

std::vector<std::string> TensorRegistry::listEngines() const
{
    const Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    return std::vector<std::string>(implementation.engines.begin(), implementation.engines.end());
}

std::vector<std::string> TensorRegistry::listSimulations() const
{
    const Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    // Sorted so the order is stable across calls; the entity map alone is authoritative now that entity
    // factories are the only way to address a simulation.
    std::set<std::string> uniqueSimulationNames;
    for (const auto& simulationEntry : implementation.entityFactories)
    {
        uniqueSimulationNames.insert(simulationEntry.first);
    }
    return std::vector<std::string>(uniqueSimulationNames.begin(), uniqueSimulationNames.end());
}

std::vector<std::string> TensorRegistry::listEntities(const std::string& simulationName) const
{
    const Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    const auto simulationIterator = implementation.entityFactories.find(simulationName);
    if (simulationIterator == implementation.entityFactories.end())
    {
        return {};
    }
    std::vector<std::string> entityNames;
    entityNames.reserve(simulationIterator->second.size());
    for (const auto& factoryEntry : simulationIterator->second)
    {
        entityNames.push_back(factoryEntry.first);
    }
    return entityNames;
}

void TensorRegistry::clearForTesting()
{
    // Destroyed after unlocking; see registerEntity().
    decltype(Implementation::entityFactories) removedFactories;
    decltype(Implementation::entityTypeResolvers) removedResolvers;
    Implementation& implementation = _getImplementation();
    std::lock_guard<std::mutex> lockGuard(implementation.mutex);
    removedFactories.swap(implementation.entityFactories);
    removedResolvers.swap(implementation.entityTypeResolvers);
    implementation.engines.clear();
}

} // namespace registration
} // namespace physics
} // namespace isaacsim
