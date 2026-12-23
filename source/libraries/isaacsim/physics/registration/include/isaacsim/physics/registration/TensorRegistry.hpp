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

#pragma once

#include "IEntityView.hpp"
#include "Metadata.hpp"

#include <isaacsim/physics/registration/Export.h>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

/**
 * @brief Engine-defined construction arguments for an entity view, keyed by option name.
 *
 * Options carry construction arguments that paths do not, for example the contact filters and record capacity of a
 * rigid-contact view or the query-point count of a signed-distance-field view. Each engine documents the option names
 * it reads and ignores the rest; an option that an engine does not recognize is not an error.
 */
using EntityOptions = std::unordered_map<std::string, Metadata>;

/**
 * @brief Factory that creates an engine-specific entity view for a set of USD paths.
 *
 * @param[in] paths The USD paths or path patterns represented by the new entity view. The reference remains valid only
 *                  for the duration of the factory invocation.
 * @param[in] options Engine-defined construction arguments, or @c std::nullopt to use the engine's defaults. The
 *                    reference remains valid only for the duration of the factory invocation.
 * @return Shared ownership of the created entity view, or @c nullptr when the factory does not create a view.
 */
using EntityFactory = std::function<std::shared_ptr<IEntityView>(
    const std::vector<std::string>& paths, const std::optional<EntityOptions>& options)>;

/**
 * @brief Callback that reports the entity types able to wrap a set of USD paths.
 *
 * @param[in] paths The USD paths or path patterns to classify, as one selection. The reference remains valid only for
 *                  the duration of the callback invocation.
 * @return The entity-view type names, such as @c "articulation" or @c "rigid-body", whose view can wrap all of
 *         @p paths together; an empty vector if none can.
 */
using EntityTypeResolver = std::function<std::vector<std::string>(const std::vector<std::string>& paths)>;

/** @brief Resolve the candidate entity types separately for each explicit prim path, in input order. */
using PerPathEntityTypeResolver = std::function<std::vector<std::vector<std::string>>(const std::vector<std::string>&)>;

/**
 * @brief Factory that creates an entity view of one registered simulation, given by its identifier.
 * @details As EntityFactory, with the simulation the view must read and write. An engine registers one with
 * TensorRegistry::registerSimulationEntity() so that a caller bound to a simulation reaches it whichever simulation of
 * the name is active.
 */
using SimulationEntityFactory = std::function<std::shared_ptr<IEntityView>(
    SimulationId simulation, const std::vector<std::string>& paths, const std::optional<EntityOptions>& options)>;

/** @brief Entity-type resolver of one registered simulation, given by its identifier; see EntityTypeResolver. */
using SimulationEntityTypeResolver =
    std::function<std::vector<std::string>(SimulationId simulation, const std::vector<std::string>& paths)>;

/** @brief Per-path entity-type resolver of one registered simulation; see PerPathEntityTypeResolver. */
using SimulationPerPathEntityTypeResolver =
    std::function<std::vector<std::vector<std::string>>(SimulationId simulation, const std::vector<std::string>& paths)>;

/**
 * @brief Thrown by the forms of TensorRegistry that take a simulation identifier, for a simulation that is not
 * active and whose engine registered no factory or resolver that takes an identifier.
 */
class ISAACSIM_PHYSICS_REGISTRATION_API UnscopedSimulationError : public std::runtime_error
{
public:
    using std::runtime_error::runtime_error;
};

/**
 * @brief The API schemas that make a prim, by itself, an entity of one type, such as @c PhysicsRigidBodyAPI for
 * @c "rigid-body".
 * @details A rule describes the prim, not a selection: an articulation is the prim with @c PhysicsArticulationRootAPI,
 * although a resolver may also wrap a parent of one.
 */
struct EntitySchemaRule
{
    /** @brief Entity-view type name. */
    std::string entityType;
    /** @brief API schemas that a prim must all have applied. */
    std::vector<std::string> schemas;
};

/**
 * @brief Process-wide registry of engine-specific tensor-view factories.
 *
 * Entity factories are keyed by simulation name and entity name, and entity-type resolvers by simulation name. A
 * simulation name is an engine's default name or the name of an explicitly named simulation; the entity APIs take it
 * in their @c simulationName parameter. Engine declarations (@ref registerEngine) are tracked separately from factories
 * and resolvers. Registration, removal, lookup, and enumeration are safe to call concurrently.
 *
 * Replacing, unregistering, or clearing a factory or resolver does not cancel or wait for an operation that is
 * already invoking it. An in-flight invocation may retain the callback and its captured resources until the
 * invocation finishes.
 */
class ISAACSIM_PHYSICS_REGISTRATION_API TensorRegistry
{
public:
    /**
     * @brief Returns the process-wide tensor registry.
     *
     * @return A reference to the tensor registry singleton.
     */
    static TensorRegistry& getInstance();

    /**
     * @brief Registers or replaces an entity-view factory.
     *
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName The entity-view type name.
     * @param[in] factory The factory to register.
     * @return @c true if the key was newly registered; @c false if an existing factory was replaced.
     * @throws std::invalid_argument If @p factory is empty.
     */
    bool registerEntity(const std::string& simulationName, const std::string& entityName, EntityFactory factory);

    /**
     * @brief Register a factory with an optional catalog of all operation and metadata names its views can expose.
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName Entity-view type name.
     * @param[in] factory Factory to register.
     * @param[in] attributes Superset of names across selections. An omitted catalog permits any name.
     * @return True for a new registration and false for a replacement.
     * @throws std::invalid_argument If the factory is empty.
     */
    bool registerEntity(const std::string& simulationName,
                        const std::string& entityName,
                        EntityFactory factory,
                        std::optional<std::unordered_set<std::string>> attributes);

    /**
     * @brief Check whether any registered factory could expose a native attribute, without constructing a view.
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] attribute Native operation or metadata name.
     * @return False when every factory rules the name out. A factory without a catalog permits any name.
     */
    bool mayExposeAttribute(const std::string& simulationName, const std::string& attribute) const;

    /**
     * @brief Check whether one entity type of a simulation could expose a native attribute, without constructing a
     * view.
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName Entity-view type name.
     * @param[in] attribute Native operation or metadata name.
     * @return False when the simulation has no factory for @p entityName, or its catalog rules the name out; true when
     *         the catalog lists the name or the factory was registered without a catalog. A catalog covers every
     *         selection, including a single prim.
     */
    bool mayExposeAttribute(const std::string& simulationName,
                            const std::string& entityName,
                            const std::string& attribute) const;

    /**
     * @brief Check whether the catalog of one of a simulation's factories lists a native attribute.
     * @details Unlike mayExposeAttribute(), a factory registered without a catalog lists nothing, so a caller can tell
     * a name that the engine declares from one that it merely does not rule out.
     * @param[in] simulationName The simulation name that the factories are registered under.
     * @param[in] entityName Entity-view type name, or empty for any of the simulation's factories.
     * @param[in] attribute Native operation or metadata name.
     * @return True when a catalog of a matching factory lists the name.
     */
    bool listsAttribute(const std::string& simulationName,
                        const std::string& entityName,
                        const std::string& attribute) const;

    /**
     * @brief Removes an entity-view factory.
     *
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName The entity-view type name.
     * @return @c true if a factory was removed; @c false if no matching factory was registered.
     */
    bool unregisterEntity(const std::string& simulationName, const std::string& entityName);

    /**
     * @brief Reports whether an entity-view factory is registered.
     *
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName The entity-view type name.
     * @return @c true if a matching factory is registered; otherwise, @c false.
     */
    bool hasEntity(const std::string& simulationName, const std::string& entityName) const;

    /**
     * @brief Creates an entity view with a registered factory.
     *
     * Both names must match a registered key exactly. Exceptions raised by the factory propagate to the caller. The
     * factory may call other registry operations.
     *
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName The entity-view type name.
     * @param[in] paths The USD paths represented by the new entity view.
     * @param[in] options Engine-defined construction arguments, or @c std::nullopt to use the engine's defaults.
     * @return Shared ownership of the entity view returned by the registered factory, or @c nullptr if the factory
     *         returns an empty shared pointer.
     * @throws std::out_of_range If no matching factory is registered.
     */
    std::shared_ptr<IEntityView> createEntity(const std::string& simulationName,
                                              const std::string& entityName,
                                              const std::vector<std::string>& paths,
                                              const std::optional<EntityOptions>& options = std::nullopt) const;

    /**
     * @brief Registers or replaces an entity-view factory that takes the simulation to create the view for.
     * @details The name-based form, createEntity(const std::string&, ...), calls @p factory with the active simulation
     * of @p simulationName (getActiveSimulationId()), which is invalid when none is active; the identifier form calls
     * it with the given simulation.
     * @param[in] simulationName The simulation name that the factory is registered under.
     * @param[in] entityName The entity-view type name.
     * @param[in] factory The factory to register.
     * @param[in] attributes Superset of names across selections, as registerEntity() takes it.
     * @return True for a new registration and false for a replacement.
     * @throws std::invalid_argument If @p factory is empty.
     */
    bool registerSimulationEntity(const std::string& simulationName,
                                  const std::string& entityName,
                                  SimulationEntityFactory factory,
                                  std::optional<std::unordered_set<std::string>> attributes = std::nullopt);

    /**
     * @brief Creates an entity view of one registered simulation.
     * @details A factory registered with registerSimulationEntity() is called with @p simulation. A factory registered
     * with registerEntity() serves only the active simulation of its name.
     * @param[in] simulation The simulation the view reads and writes.
     * @param[in] entityName The entity-view type name.
     * @param[in] paths The USD paths represented by the new entity view.
     * @param[in] options Engine-defined construction arguments, or @c std::nullopt to use the engine's defaults.
     * @return The view, or @c nullptr if the factory returns none.
     * @throws std::out_of_range If @p simulation is not registered or its name has no matching factory.
     * @throws UnscopedSimulationError If @p simulation is not active and its factory does not take an identifier.
     */
    std::shared_ptr<IEntityView> createEntity(SimulationId simulation,
                                              const std::string& entityName,
                                              const std::vector<std::string>& paths,
                                              const std::optional<EntityOptions>& options = std::nullopt) const;

    /**
     * @brief Registers or replaces the entity-type resolvers of a simulation name, which take the simulation to
     * resolve for.
     * @details The name-based forms call them with the active simulation of @p simulationName, as
     * registerSimulationEntity() describes.
     * @param[in] simulationName The simulation name that the resolvers are registered under.
     * @param[in] resolver Resolver for one whole selection.
     * @param[in] perPath Resolver for distinct explicit paths, or empty for none.
     * @param[in] schemaRules The engine's schema rules, as registerEntityTypeResolver() takes them.
     * @return True if the simulation name had no resolver; false if an existing resolver was replaced.
     * @throws std::invalid_argument If @p resolver is empty.
     */
    bool registerSimulationEntityTypeResolver(const std::string& simulationName,
                                              SimulationEntityTypeResolver resolver,
                                              SimulationPerPathEntityTypeResolver perPath,
                                              std::vector<EntitySchemaRule> schemaRules);

    /**
     * @brief Reports the entity types able to wrap a set of USD paths in one registered simulation.
     * @param[in] simulation The simulation to resolve for.
     * @param[in] paths The USD paths or path patterns to classify, as one selection.
     * @return The entity-view type names; an empty vector if no type can wrap @p paths.
     * @throws std::out_of_range If @p simulation is not registered or its name has no resolver.
     * @throws UnscopedSimulationError If @p simulation is not active and its resolver does not take an identifier.
     */
    std::vector<std::string> resolveEntityTypes(SimulationId simulation, const std::vector<std::string>& paths) const;

    /**
     * @brief Resolves candidate entity types for each prim of one registered simulation; see the name-based form.
     * @param[in] simulation The simulation to resolve for.
     * @param[in] paths Distinct absolute prim paths in result order.
     * @return One list per path, or no value without a per-path resolver, or for a simulation that is not active
     * and whose per-path resolver does not take an identifier.
     * @throws std::runtime_error If the resolver returns an incorrect number of rows or the engine fails.
     */
    std::optional<std::vector<std::vector<std::string>>> resolveEntityTypesByPath(
        SimulationId simulation, const std::vector<std::string>& paths) const;

    /**
     * @brief Registers or replaces the entity-type resolver of a simulation name.
     *
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @param[in] resolver The resolver to register.
     * @return @c true if the simulation name had no resolver; @c false if an existing resolver was replaced.
     * @throws std::invalid_argument If @p resolver is empty.
     */
    bool registerEntityTypeResolver(const std::string& simulationName, EntityTypeResolver resolver);

    /**
     * @brief Register both the selection resolver and its per-path batch operation, without schema rules.
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @param[in] resolver Resolver for one whole selection.
     * @param[in] perPath Resolver for distinct explicit paths, returning the same candidates as individual lookups,
     *            or empty to register only @p resolver.
     * @return True for a new registration and false when replacing an existing one.
     * @throws std::invalid_argument If @p resolver is empty.
     */
    bool registerEntityTypeResolver(const std::string& simulationName,
                                    EntityTypeResolver resolver,
                                    PerPathEntityTypeResolver perPath);

    /**
     * @brief Register both the selection resolver and its per-path batch operation, with the engine's schema rules.
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @param[in] resolver Resolver for one whole selection.
     * @param[in] perPath Resolver for distinct explicit paths, returning the same candidates as individual lookups,
     *            or empty to register only @p resolver.
     * @param[in] schemaRules The engine's entity types and the API schemas that make a prim one of them, in the order
     *            entityTypesOfSchemas() reports them; empty if the engine does not select entities by schema.
     * @return True for a new registration and false when replacing an existing one.
     * @throws std::invalid_argument If @p resolver is empty.
     */
    bool registerEntityTypeResolver(const std::string& simulationName,
                                    EntityTypeResolver resolver,
                                    PerPathEntityTypeResolver perPath,
                                    std::vector<EntitySchemaRule> schemaRules);

    /**
     * @brief Removes the entity-type resolver of a simulation name.
     *
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @return @c true if a resolver was removed; @c false if none was registered.
     */
    bool unregisterEntityTypeResolver(const std::string& simulationName);

    /**
     * @brief Reports the entity types able to wrap a set of USD paths, with a registered resolver.
     *
     * The name must match a registered key exactly. Exceptions raised by the resolver propagate to the caller. The
     * resolver may call other registry operations.
     *
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @param[in] paths The USD paths or path patterns to classify, as one selection.
     * @return The entity-view type names returned by the resolver; an empty vector if no type can wrap @p paths.
     * @throws std::out_of_range If no resolver is registered under @p simulationName.
     */
    std::vector<std::string> resolveEntityTypes(const std::string& simulationName,
                                                const std::vector<std::string>& paths) const;

    /**
     * @brief Reports the entity types that a prim's applied API schemas make it, by the schema rules registered with
     * the simulation's resolver, without a stage.
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @param[in] appliedSchemas The prim's applied API schemas.
     * @return The entity types whose rule's schemas are all applied, in rule order; empty if none, or if the simulation
     *         has no resolver or no schema rules.
     */
    std::vector<std::string> entityTypesOfSchemas(const std::string& simulationName,
                                                  const std::vector<std::string>& appliedSchemas) const;

    /**
     * @brief Resolve candidate entity types for each prim in a single backend call where supported.
     * @param[in] simulationName The simulation name that the resolver is registered under.
     * @param[in] paths Distinct absolute prim paths in result order.
     * @return One list per path, including empty lists for missing prims, or no value without a per-path resolver.
     * @throws std::runtime_error If the resolver returns an incorrect number of rows or the engine fails.
     */
    std::optional<std::vector<std::vector<std::string>>> resolveEntityTypesByPath(
        const std::string& simulationName, const std::vector<std::string>& paths) const;

    /**
     * @brief Declares that a physics engine is available.
     *
     * A declaration states that this process can simulate with the engine. It stays listed after the engine's
     * simulations end and is removed only by @ref clearForTesting.
     *
     * @param[in] engine The physics engine name.
     * @return `true` for a new declaration; `false` if the engine was already declared.
     */
    bool registerEngine(const std::string& engine);

    /**
     * @brief Lists the declared physics engines.
     *
     * @return The declared engine names, sorted in ascending order.
     */
    std::vector<std::string> listEngines() const;

    /**
     * @brief Lists the simulation names that have registered factories.
     *
     * A simulation name is the key that @ref createEntity accepts in its @c simulationName parameter: an engine's
     * default name or the name of an explicitly named simulation. Only names with at least one registered factory are
     * listed.
     *
     * @return The registered simulation names, sorted in ascending order.
     */
    std::vector<std::string> listSimulations() const;

    /**
     * @brief Lists the registered entity-view types for a simulation name.
     *
     * @param[in] simulationName The simulation name to list.
     * @return The entity-view type names in unspecified order, or an empty vector if @p simulationName has none.
     */
    std::vector<std::string> listEntities(const std::string& simulationName) const;

    /**
     * @brief Removes all registered factories, resolvers, and engine declarations for test isolation.
     *
     * @warning Production code and physics engines must not call this function.
     */
    void clearForTesting();

private:
    TensorRegistry() = default;
    ~TensorRegistry() = default;
    TensorRegistry(const TensorRegistry&) = delete;
    TensorRegistry& operator=(const TensorRegistry&) = delete;

    struct Implementation;
    static Implementation& _getImplementationStorage();
    Implementation& _getImplementation();
    const Implementation& _getImplementation() const;
    struct SimulationResolvers;
    std::optional<SimulationResolvers> _resolversOf(SimulationId simulation) const;
};

} // namespace registration
} // namespace physics
} // namespace isaacsim
