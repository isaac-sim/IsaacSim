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

#include "RegistrationNanobindHelpers.hpp"

#include <isaacsim/common/array/Device.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/array/nanobind/DeviceCaster.hpp>
#include <isaacsim/common/array/nanobind/DtypeCaster.hpp>
#include <isaacsim/physics/registration/IEntityView.hpp>
#include <isaacsim/physics/registration/PhysicsEnums.hpp>
#include <isaacsim/physics/registration/TensorRegistry.hpp>
#include <isaacsim/physics/registration/TensorSpecification.hpp>
#include <isaacsim/physics/registration/TensorTypes.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/unordered_map.h>
#include <nanobind/stl/unordered_set.h>
#include <nanobind/stl/variant.h>
#include <nanobind/stl/vector.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

namespace nb = nanobind;

namespace isaacsim
{
namespace physics
{
namespace registration
{
namespace details
{

namespace array = isaacsim::common::array;

using registration::DofType;
using registration::EntityFactory;
using registration::EntityOptions;
using registration::EntityTypeResolver;
using registration::IEntityView;
using registration::ImplementationKind;
using registration::JointType;
using registration::TensorRegistry;
using registration::TensorSpecification;

namespace
{
// Adapt a Python entity factory to the C++ signature. The options map is handed over as a dict, or as None when
// the caller supplied none, so a factory that ignores options can declare a plain default argument.
EntityFactory wrapPythonEntityFactory(nb::callable factory)
{
    // The registry may copy or destroy the factory on threads without the GIL; share one GIL-safe holder.
    auto callable = std::make_shared<GilSafeCallable>(std::move(factory));
    return [callable](const std::vector<std::string>& paths,
                      const std::optional<EntityOptions>& options) -> std::shared_ptr<IEntityView>
    {
        nb::gil_scoped_acquire globalInterpreterLockAcquire;
        nb::object object = callable->function(paths, options);
        if (object.is_none())
        {
            return nullptr;
        }
        return nb::cast<std::shared_ptr<IEntityView>>(object);
    };
}

// Adapt a Python entity factory that takes the simulation identifier first.
registration::SimulationEntityFactory wrapPythonSimulationEntityFactory(nb::callable factory)
{
    auto callable = std::make_shared<GilSafeCallable>(std::move(factory));
    return [callable](registration::SimulationId simulation, const std::vector<std::string>& paths,
                      const std::optional<EntityOptions>& options) -> std::shared_ptr<IEntityView>
    {
        nb::gil_scoped_acquire globalInterpreterLockAcquire;
        nb::object object = callable->function(simulation.id, paths, options);
        if (object.is_none())
        {
            return nullptr;
        }
        return nb::cast<std::shared_ptr<IEntityView>>(object);
    };
}

// Adapt a Python entity-type resolver that takes the simulation identifier first.
registration::SimulationEntityTypeResolver wrapPythonSimulationEntityTypeResolver(nb::callable resolver)
{
    auto callable = std::make_shared<GilSafeCallable>(std::move(resolver));
    return [callable](registration::SimulationId simulation, const std::vector<std::string>& paths)
    {
        nb::gil_scoped_acquire globalInterpreterLockAcquire;
        nb::object result = callable->function(simulation.id, paths);
        try
        {
            return nb::cast<std::vector<std::string>>(result);
        }
        catch (const nb::cast_error&)
        {
            throw nb::type_error("entity-type resolver must return a list of str");
        }
    };
}

// Adapt a Python entity-type resolver to the C++ signature.
EntityTypeResolver wrapPythonEntityTypeResolver(nb::callable resolver)
{
    // Shared GIL-safe holder for the same reason as wrapPythonEntityFactory().
    auto callable = std::make_shared<GilSafeCallable>(std::move(resolver));
    return [callable](const std::vector<std::string>& paths) -> std::vector<std::string>
    {
        nb::gil_scoped_acquire globalInterpreterLockAcquire;
        nb::object result = callable->function(paths);
        try
        {
            return nb::cast<std::vector<std::string>>(result);
        }
        catch (const nb::cast_error&)
        {
            // nanobind reports a failed cast as a RuntimeError; a malformed return value is a TypeError.
            throw nb::type_error("entity-type resolver must return a list of str");
        }
    };
}
} // namespace

void bindTensors(nb::module_& module)
{
    nb::enum_<ImplementationKind>(module, "ImplementationKind", "Operation kinds implemented by an entity view.")
        .value("Get", ImplementationKind::eGet, "Read operation.")
        .value("Set", ImplementationKind::eSet, "Write operation.")
        .export_values();

    // Physics-domain enums shared by tensor backends.

    nb::enum_<JointType>(module, "JointType", "Joint types.")
        .value("Invalid", JointType::eInvalid, "Invalid or unknown joint type.")
        .value("Fixed", JointType::eFixed, "Fixed joint.")
        .value("Revolute", JointType::eRevolute, "Revolute joint.")
        .value("Prismatic", JointType::ePrismatic, "Prismatic joint.")
        .value("Spherical", JointType::eSpherical, "Spherical joint.")
        .export_values();

    nb::enum_<DofType>(module, "DofType", "Degree-of-freedom types.")
        .value("Invalid", DofType::eInvalid, "Invalid or unknown degree-of-freedom type.")
        .value("Rotation", DofType::eRotation, "Rotational degree of freedom.")
        .value("Translation", DofType::eTranslation, "Translational degree of freedom.")
        .export_values();

    // Float3 is registered once by the physics bindings (manager::Float3); the
    // tensor data plane's `Float3` aliases it, so it is not re-registered here.

    // ----- TensorSpecification ---------------------------------------------------

    nb::class_<TensorSpecification>(
        module, "TensorSpecification", "Describe a tensor operation's shape, type, placement, and capabilities.")
        .def(nb::init<>(), "Create a tensor specification with default capabilities.")
        .def(
            "__init__",
            [](TensorSpecification* self, array::Dtype dtype, std::vector<int64_t> shapeHint,
               std::optional<array::Device> device, bool supports, bool supportsIndexedRead, bool supportsIndexedWrite,
               bool supportsMaskedWrite, bool hasUniformRows)
            {
                new (self) TensorSpecification{};
                self->dtype = dtype;
                self->shapeHint = std::move(shapeHint);
                self->device = device;
                self->supports = supports;
                self->supportsIndexedRead = supportsIndexedRead;
                self->supportsIndexedWrite = supportsIndexedWrite;
                self->supportsMaskedWrite = supportsMaskedWrite;
                self->hasUniformRows = hasUniformRows;
            },
            nb::arg("dtype") = array::Dtype::Float32(), nb::arg("shape_hint") = std::vector<int64_t>{},
            nb::arg("device") = std::nullopt, nb::arg("supports") = true, nb::arg("supports_indexed_read") = false,
            nb::arg("supports_indexed_write") = false, nb::arg("supports_masked_write") = false,
            nb::arg("has_uniform_rows") = false, "Create a tensor specification from capability fields.")
        .def_rw("dtype", &TensorSpecification::dtype, "Required tensor element type.")
        .def_rw("shape_hint", &TensorSpecification::shapeHint,
                "Expected full tensor shape, including the entity dimension; -1 marks a dimension resolved at "
                "execution.")
        .def_rw("device", &TensorSpecification::device,
                "Preferred tensor device placement, or None to let the physics engine choose.")
        .def_rw("supports", &TensorSpecification::supports, "Whether the operation is supported.")
        .def_rw("supports_indexed_read", &TensorSpecification::supportsIndexedRead,
                "Whether the operation supports indexed reads.")
        .def_rw("supports_indexed_write", &TensorSpecification::supportsIndexedWrite,
                "Whether the operation supports indexed writes.")
        .def_rw("supports_masked_write", &TensorSpecification::supportsMaskedWrite,
                "Whether the operation supports masked writes.")
        .def_rw("has_uniform_rows", &TensorSpecification::hasUniformRows,
                "Whether each getter row preserves the shape and contents of the individual entity.")
        .def_rw("requires_host_data", &TensorSpecification::requiresHostData,
                "Whether the operation's tensor data, selector or query inputs, and output buffers must be in host "
                "memory, for reads and writes.");

    // ----- EntityView ---------------------------------------------------


    // Register-side base class engines implement; the concrete views deriving it
    // are bound in the manager module.
    nb::class_<IEntityView>(module, "IEntityView", "Base interface implemented by engine entity views.");

    nb::class_<TensorRegistry>(
        module, "TensorRegistry", "Process-wide registry that maps (simulation name, entity name) to view factories.")
        .def_static("instance", &TensorRegistry::getInstance, nb::rv_policy::reference,
                    "Return the process-wide tensor registry.")
        .def(
            "register_entity",
            [](TensorRegistry& self, const std::string& simulationName, const std::string& entityName,
               nb::callable factory, std::optional<std::unordered_set<std::string>> attributes, bool takesSimulationId)
            {
                if (takesSimulationId)
                {
                    return self.registerSimulationEntity(simulationName, entityName,
                                                         wrapPythonSimulationEntityFactory(std::move(factory)),
                                                         std::move(attributes));
                }
                return self.registerEntity(
                    simulationName, entityName, wrapPythonEntityFactory(std::move(factory)), std::move(attributes));
            },
            nb::arg("simulation_name"), nb::arg("entity_name"), nb::arg("factory"), nb::arg("attributes") = nb::none(),
            nb::arg("takes_simulation_id") = false,
            R"doc(Register or replace an entity-view factory.

Args:
    simulation_name: Simulation name that the factory is registered under: an engine's default name or the name of an
        explicitly named simulation.
    entity_name: Entity-view type name.
    factory: Callable invoked as ``factory(paths, options)`` with a list of USD path strings and a dict of
        engine-defined options or None. It must return an ``IEntityView`` or None. Exceptions it raises
        propagate to the caller that creates the entity.
    attributes: Optional set of all operation and metadata names this factory can expose across selections.
        Supply it to route unrelated attributes directly to the stage.
    takes_simulation_id: When True, the factory is invoked as ``factory(simulation_id, paths, options)`` with the
        identifier of the simulation the view must read and write: the active simulation of the name, or the
        simulation a physics participant bound for the engine writes of a run, also while another engine is selected.

Returns:
    True if the key was newly registered; False if an existing factory was replaced.)doc")
        .def(
            "register_entity_type_resolver",
            [](TensorRegistry& self, const std::string& simulationName, nb::callable resolver,
               const std::vector<std::pair<std::string, std::vector<std::string>>>& schemaRules, bool takesSimulationId)
            {
                std::vector<EntitySchemaRule> rules;
                rules.reserve(schemaRules.size());
                for (const auto& [entityType, schemas] : schemaRules)
                {
                    rules.push_back({ entityType, schemas });
                }
                if (takesSimulationId)
                {
                    return self.registerSimulationEntityTypeResolver(
                        simulationName, wrapPythonSimulationEntityTypeResolver(std::move(resolver)), {},
                        std::move(rules));
                }
                return self.registerEntityTypeResolver(
                    simulationName, wrapPythonEntityTypeResolver(std::move(resolver)), {}, std::move(rules));
            },
            nb::arg("simulation_name"), nb::arg("resolver"),
            nb::arg("schema_rules") = std::vector<std::pair<std::string, std::vector<std::string>>>{},
            nb::arg("takes_simulation_id") = false,
            R"doc(Register or replace the entity-type resolver of a simulation name.

Args:
    simulation_name: Simulation name that the resolver is registered under: an engine's default name or the name of an
        explicitly named simulation.
    resolver: Callable invoked as ``resolver(paths)`` with a list of USD path strings. It must return a list of the
        entity-view type names, such as ``"articulation"`` or ``"rigid-body"``, whose view can wrap all the paths
        together, or an empty list if none can. Exceptions it raises propagate to the caller that resolves the
        entity types.
    schema_rules: The engine's entity types, each with the API schemas that make a prim, by itself, one of them, as
        ``(entity_type, schemas)`` pairs, in the order the registry reports a prim's entity types. Empty if the engine
        does not select entities by schema. Contexts use them to tell which entity a prim is from its applied schemas.
    takes_simulation_id: When True, the resolver is invoked as ``resolver(simulation_id, paths)``, as
        ``register_entity`` invokes such a factory.

Returns:
    True if the simulation name had no resolver; False if an existing resolver was replaced.)doc")
        .def("unregister_entity_type_resolver", &TensorRegistry::unregisterEntityTypeResolver, nb::arg("simulation_name"),
             R"doc(Unregister the entity-type resolver of a simulation name.

Args:
    simulation_name: Simulation name that the resolver is registered under.

Returns:
    True if a resolver was removed; False if none was registered.)doc")
        .def("register_engine", &TensorRegistry::registerEngine, nb::arg("engine"),
             R"doc(Declare that a physics engine is available.

The declaration stays listed after the engine's simulations end and is removed only by ``clear_for_testing``.

Args:
    engine: Physics engine name.

Returns:
    True for a new declaration; False if the engine was already declared.)doc")
        .def("list_simulations", &TensorRegistry::listSimulations,
             R"doc(Return the simulation names that have registered factories.

Returns:
    Sorted simulation names. Each is a name that ``create_entity`` accepts as its simulation_name argument.)doc")
        .def("unregister_entity", &TensorRegistry::unregisterEntity, nb::arg("simulation_name"), nb::arg("entity_name"),
             R"doc(Unregister an entity-view factory.

Args:
    simulation_name: Simulation name that the factory is registered under.
    entity_name: Entity-view type name.

Returns:
    True if a factory was removed; False if no matching factory was registered.)doc")
        .def("may_expose_attribute",
             nb::overload_cast<const std::string&, const std::string&, const std::string&>(
                 &TensorRegistry::mayExposeAttribute, nb::const_),
             nb::arg("simulation_name"), nb::arg("entity_name"), nb::arg("attribute"),
             R"doc(Return whether one entity type of a simulation could expose a native attribute.

The answer comes from the attribute set given to ``register_entity`` for that entity type, without creating a view.

Args:
    simulation_name: Simulation name that the factory is registered under.
    entity_name: Entity-view type name.
    attribute: Native operation or metadata name.

Returns:
    False when the simulation has no factory for the entity type or its attribute set rules the name out; True
    otherwise, including when the factory was registered without an attribute set.)doc")
        .def("has_entity", &TensorRegistry::hasEntity, nb::arg("simulation_name"), nb::arg("entity_name"),
             R"doc(Return whether an entity-view factory is registered.

Args:
    simulation_name: Simulation name that the factory is registered under.
    entity_name: Entity-view type name.

Returns:
    True if a matching factory is registered; otherwise False.)doc")
        .def("list_engines", &TensorRegistry::listEngines,
             R"doc(Return the declared physics engine names.

Returns:
    Sorted engine names.)doc")
        .def("list_entities", &TensorRegistry::listEntities, nb::arg("simulation_name"),
             R"doc(Return the entity-view types registered for a simulation name.

Args:
    simulation_name: Simulation name to list.

Returns:
    Entity-view type names in unspecified order, or an empty list if none are registered.)doc")
        .def("clear_for_testing", &TensorRegistry::clearForTesting,
             "Remove all registered tensor factories, entity-type resolvers, and engine declarations.");

    module.def(
        "get_registry", []() -> TensorRegistry& { return TensorRegistry::getInstance(); }, nb::rv_policy::reference,
        "Return the process-wide tensor registry.");
    module.def(
        "register_entity",
        [](const std::string& simulationName, const std::string& entityName, nb::callable factory,
           std::optional<std::unordered_set<std::string>> attributes, bool takesSimulationId)
        {
            auto& registry = TensorRegistry::getInstance();
            if (takesSimulationId)
            {
                return registry.registerSimulationEntity(simulationName, entityName,
                                                         wrapPythonSimulationEntityFactory(std::move(factory)),
                                                         std::move(attributes));
            }
            return registry.registerEntity(
                simulationName, entityName, wrapPythonEntityFactory(std::move(factory)), std::move(attributes));
        },
        nb::arg("simulation_name"), nb::arg("entity_name"), nb::arg("factory"), nb::arg("attributes") = nb::none(),
        nb::arg("takes_simulation_id") = false,
        R"doc(Register or replace an entity-view factory in the process-wide registry.

Args:
    simulation_name: Simulation name that the factory is registered under: an engine's default name or the name of an
        explicitly named simulation.
    entity_name: Entity-view type name.
    factory: Callable invoked as ``factory(paths, options)`` with a list of USD path strings and a dict of
        engine-defined options or None. It must return an ``IEntityView`` or None. Exceptions it raises
        propagate to the caller that creates the entity.
    attributes: Optional set of all operation and metadata names this factory can expose across selections.
        Supply it to route unrelated attributes directly to the stage.
    takes_simulation_id: When True, the factory is invoked as ``factory(simulation_id, paths, options)`` with the
        identifier of the simulation the view must read and write: the active simulation of the name, or the
        simulation a physics participant bound for the engine writes of a run, also while another engine is selected.

Returns:
    True if the key was newly registered; False if an existing factory was replaced.)doc");
    // Creating views (the use side) is PhysicsManager.create_entity in the manager module, per the register/use split.
}

} // namespace details
} // namespace registration
} // namespace physics
} // namespace isaacsim
