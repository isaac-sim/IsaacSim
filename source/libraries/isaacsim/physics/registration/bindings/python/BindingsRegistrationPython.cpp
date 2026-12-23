// SPDX-FileCopyrightText: Copyright (c) 2018-2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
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

#include "NanobindHelpers.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/Types.hpp>
#include <isaacsim/physics/registration/simulator/ContactEvent.hpp>
#include <isaacsim/physics/registration/simulator/SceneQuery.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <nanobind/stl/bind_vector.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/trampoline.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace nb = nanobind;

// Tensor register API (compiled as a separate TU in this module).
namespace isaacsim
{
namespace physics
{
namespace registration
{
namespace details
{
void bindTensors(nb::module_& module);
}
} // namespace registration
} // namespace physics
} // namespace isaacsim

NB_MAKE_OPAQUE(isaacsim::physics::registration::ContactEventHeaderVector)
NB_MAKE_OPAQUE(isaacsim::physics::registration::ContactDataVector)
NB_MAKE_OPAQUE(isaacsim::physics::registration::FrictionAnchorsDataVector)

namespace
{

using isaacsim::physics::registration::details::GilSafeCallable;

/** @brief Build the native status of a failed Python engine call. */
isaacsim::common::interfaces::Unexpected executionError(std::string message)
{
    return isaacsim::common::interfaces::Unexpected(isaacsim::common::interfaces::Status{
        isaacsim::common::interfaces::StatusCode::eInternalError, std::move(message), {} });
}

/** @brief Name a Python object's type for a diagnostic; requires the GIL. */
std::string typeName(nb::handle object)
{
    return nb::str(nb::getattr(object.type(), "__name__")).c_str();
}

/** @brief Convert a Python engine failure to a native status naming the exception type. */
isaacsim::common::interfaces::Unexpected executionFailure(const nb::python_error& exception)
{
    std::string message = "Python physics execution failed";
    try
    {
        // Formatting a complete traceback can itself fail for C-API exceptions
        // without a traceback. Read the exception value while holding the GIL.
        message = typeName(exception.value()) + ": " + nb::str(exception.value()).c_str();
    }
    catch (const std::exception&)
    {
        // An exception's __str__ may itself raise; retain a usable native error.
    }
    return executionError(std::move(message));
}

/** @brief Drive a Python engine execution while retaining its bound methods safely. */
class PythonEngineExecution final : public isaacsim::physics::registration::EngineExecution
{
public:
    /**
     * @brief Retains the execution's bound methods.
     * @param[in] execution Python execution object.
     * @throws nb::python_error If a method is missing.
     * @throws nb::type_error If a method is not callable or supports_output_rate is not a bool.
     */
    explicit PythonEngineExecution(nb::object execution)
        : m_initialize(_method(execution, "initialize")),
          m_execute(_method(execution, "execute")),
          m_close(_method(execution, "close")),
          m_setHierarchyComputationModel(_optionalMethod(execution, "set_hierarchy_computation_model")),
          m_setPublishTransforms(_optionalMethod(execution, "set_publish_transforms")),
          m_lastOutputWroteWithoutRangeHistory(_optionalMethod(execution, "last_output_wrote_without_range_history")),
          m_lastOutputWrites(_optionalMethod(execution, "last_output_writes")),
          m_simulationId(_optionalMethod(execution, "simulation_id"))
    {
        nb::object capability = nb::getattr(execution, "supports_output_rate", nb::bool_(false));
        if (!nb::isinstance<nb::bool_>(capability))
        {
            throw nb::type_error("Python physics execution supports_output_rate must be a bool");
        }
        m_supportsOutputRate = nb::cast<bool>(capability);
    }

    isaacsim::common::interfaces::Result<void> initialize(
        const isaacsim::common::ovstage::NativeInitialization& initialization) override
    {
        nb::gil_scoped_acquire acquire;
        try
        {
            m_initialize.function(reinterpret_cast<uintptr_t>(initialization.stage.stage), initialization.stage.stageId,
                                  initialization.inputOrdinal, initialization.outputOrdinal);
            return {};
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }

    isaacsim::common::interfaces::Result<bool> execute(const isaacsim::common::ovstage::NativeActivation& activation) override
    {
        nb::gil_scoped_acquire acquire;
        try
        {
            nb::object outputOrdinal = activation.publishesOutput ? nb::cast(activation.outputOrdinal) : nb::none();
            nb::object wrote =
                m_execute.function(activation.time, activation.elapsed.count(), activation.inputOrdinal, outputOrdinal);
            if (!nb::isinstance<nb::bool_>(wrote))
            {
                return executionError("Python physics execute() must return bool, got " + typeName(wrote));
            }
            return nb::cast<bool>(wrote);
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }

    isaacsim::common::interfaces::Result<void> close() override
    {
        nb::gil_scoped_acquire acquire;
        try
        {
            m_close.function();
            return {};
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }

    isaacsim::common::interfaces::Result<void> setHierarchyComputationModel(
        isaacsim::physics::registration::HierarchyComputationModel model) override
    {
        if (!m_setHierarchyComputationModel)
        {
            return EngineExecution::setHierarchyComputationModel(model);
        }
        using Model = isaacsim::physics::registration::HierarchyComputationModel;
        const char* name = nullptr;
        switch (model)
        {
        case Model::eAuto:
            name = "auto";
            break;
        case Model::eCpu:
            name = "cpu";
            break;
        case Model::eGpu:
            name = "gpu";
            break;
        default:
            return EngineExecution::setHierarchyComputationModel(model);
        }
        nb::gil_scoped_acquire acquire;
        try
        {
            m_setHierarchyComputationModel->function(name);
            return {};
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }

    bool supportsOutputRate() const noexcept override
    {
        return m_supportsOutputRate;
    }

    isaacsim::physics::registration::SimulationId simulationId() const override
    {
        if (!m_simulationId)
        {
            return EngineExecution::simulationId();
        }
        nb::gil_scoped_acquire acquire;
        try
        {
            nb::object reported = m_simulationId->function();
            return reported.is_none() ? EngineExecution::simulationId() :
                                        isaacsim::physics::registration::SimulationId(nb::cast<size_t>(reported));
        }
        catch (const std::exception&)
        {
            return EngineExecution::simulationId();
        }
    }

    isaacsim::common::interfaces::Result<void> setPublishTransforms(bool enabled) override
    {
        if (!m_setPublishTransforms)
        {
            return EngineExecution::setPublishTransforms(enabled);
        }
        nb::gil_scoped_acquire acquire;
        try
        {
            m_setPublishTransforms->function(enabled);
            return {};
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }

    bool lastOutputWroteWithoutRangeHistory() const noexcept override
    {
        if (!m_lastOutputWroteWithoutRangeHistory)
        {
            return false;
        }
        // Only a Python False certifies the output; a failed or malformed report keeps the window uncertified, and is
        // reported through the unraisable hook so an engine does not lose certification silently.
        constexpr const char* kName = "last_output_wrote_without_range_history";
        nb::gil_scoped_acquire acquire;
        try
        {
            nb::object reported = m_lastOutputWroteWithoutRangeHistory->function();
            if (!nb::isinstance<nb::bool_>(reported))
            {
                isaacsim::physics::registration::details::discardMalformedReturnAsUnraisable(
                    kName, kName, nb::type_error(("expected bool, got " + typeName(reported)).c_str()));
                return true;
            }
            return nb::cast<bool>(reported);
        }
        catch (nb::python_error& error)
        {
            error.discard_as_unraisable(kName);
            return true;
        }
        catch (const std::exception& error)
        {
            isaacsim::physics::registration::details::discardMalformedReturnAsUnraisable(kName, kName, error);
            return true;
        }
        catch (...)
        {
            return true;
        }
    }

    isaacsim::common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept override
    {
        using Writes = isaacsim::common::ovstage::NativeOutputWrites;
        if (!m_lastOutputWrites)
        {
            return Writes::eExistingValues;
        }
        // A failed or malformed report counts as structure, the report that certifies least, and is reported through
        // the unraisable hook so an engine does not lose certification silently.
        constexpr const char* kName = "last_output_writes";
        nb::gil_scoped_acquire acquire;
        try
        {
            nb::object reported = m_lastOutputWrites->function();
            if (!nb::isinstance<nb::str>(reported))
            {
                isaacsim::physics::registration::details::discardMalformedReturnAsUnraisable(
                    kName, kName, nb::type_error(("expected str, got " + typeName(reported)).c_str()));
                return Writes::eStructure;
            }
            // The whole string, embedded NULs included; a string UTF-8 cannot encode raises, as an unknown name does.
            Py_ssize_t size = 0;
            const char* data = PyUnicode_AsUTF8AndSize(reported.ptr(), &size);
            if (!data)
            {
                throw nb::python_error();
            }
            const std::string_view name(data, static_cast<size_t>(size));
            const auto& names = isaacsim::common::ovstage::g_kNativeOutputWritesNames;
            for (size_t index = 0; index < names.size(); ++index)
            {
                // A Python execution writes the stage natively, never only through WorldState.
                if (names[index] == name && static_cast<Writes>(index) != Writes::eWorldStateOnly)
                {
                    return static_cast<Writes>(index);
                }
            }
            isaacsim::physics::registration::details::discardMalformedReturnAsUnraisable(
                kName, kName,
                nb::value_error(("expected 'existing_values', 'structure', 'none' or 'continued_transform_journal', got " +
                                 std::string(nb::repr(reported).c_str()))
                                    .c_str()),
                PyExc_ValueError);
            return Writes::eStructure;
        }
        catch (nb::python_error& error)
        {
            error.discard_as_unraisable(kName);
            return Writes::eStructure;
        }
        catch (const std::exception& error)
        {
            isaacsim::physics::registration::details::discardMalformedReturnAsUnraisable(kName, kName, error);
            return Writes::eStructure;
        }
        catch (...)
        {
            return Writes::eStructure;
        }
    }

private:
    static std::unique_ptr<GilSafeCallable> _optionalMethod(nb::handle execution, const char* name)
    {
        nb::object value = nb::getattr(execution, name, nb::none());
        if (value.is_none())
        {
            return nullptr;
        }
        if (!PyCallable_Check(value.ptr()))
        {
            throw nb::type_error(
                (std::string("Python physics execution attribute '") + name + "' is not callable").c_str());
        }
        return std::make_unique<GilSafeCallable>(nb::borrow<nb::callable>(value));
    }

    static nb::callable _method(nb::handle execution, const char* name)
    {
        nb::object value = nb::getattr(execution, name);
        if (!PyCallable_Check(value.ptr()))
        {
            throw nb::type_error(
                (std::string("Python physics execution attribute '") + name + "' is not callable").c_str());
        }
        return nb::borrow<nb::callable>(value);
    }

    GilSafeCallable m_initialize;
    GilSafeCallable m_execute;
    GilSafeCallable m_close;
    std::unique_ptr<GilSafeCallable> m_setHierarchyComputationModel;
    std::unique_ptr<GilSafeCallable> m_setPublishTransforms;
    std::unique_ptr<GilSafeCallable> m_lastOutputWroteWithoutRangeHistory;
    std::unique_ptr<GilSafeCallable> m_lastOutputWrites;
    std::unique_ptr<GilSafeCallable> m_simulationId;
    bool m_supportsOutputRate;
};

/** @brief Create engine executions from a Python factory, which the execution_factory getter returns. */
struct PythonExecutionFactory
{
    std::shared_ptr<GilSafeCallable> callable;

    isaacsim::common::interfaces::Result<std::shared_ptr<isaacsim::physics::registration::EngineExecution>> operator()() const
    {
        nb::gil_scoped_acquire acquire;
        try
        {
            return std::shared_ptr<isaacsim::physics::registration::EngineExecution>(
                std::make_shared<PythonEngineExecution>(callable->function()));
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }
};

/** @brief Adapt backend configuration overrides using the same execution bridge as registered factories. */
class PythonEngineConfig : public isaacsim::physics::registration::EngineConfig
{
public:
    NB_TRAMPOLINE(isaacsim::physics::registration::EngineConfig, 1);

    isaacsim::common::interfaces::Result<std::shared_ptr<isaacsim::physics::registration::EngineExecution>> createExecution(
        const std::string& engine) override
    {
        nb::gil_scoped_acquire acquire;
        try
        {
            // Without an override, the bound base method raises the documented TypeError.
            nb::object self = nb::find(static_cast<const isaacsim::physics::registration::EngineConfig&>(*this));
            if (!self.is_valid())
            {
                return executionError("EngineConfig has no Python instance");
            }
            nb::object execution = self.attr("create_execution")(engine);
            try
            {
                return std::shared_ptr<isaacsim::physics::registration::EngineExecution>(
                    std::make_shared<PythonEngineExecution>(execution));
            }
            catch (...)
            {
                // The factory transferred ownership before the bridge could validate all execution methods.
                // Preserve the setup error, but first give the backend a chance to release its registration.
                nb::object close = nb::getattr(execution, "close", nb::none());
                if (PyCallable_Check(close.ptr()))
                {
                    try
                    {
                        close();
                    }
                    catch (nb::python_error& closeError)
                    {
                        closeError.discard_as_unraisable("EngineConfig.create_execution rollback");
                    }
                }
                throw;
            }
        }
        catch (const nb::python_error& exception)
        {
            return executionFailure(exception);
        }
        catch (const nb::builtin_exception& exception)
        {
            return executionError(exception.what());
        }
    }
};

} // namespace

NB_MODULE(_bindings, module)
{
    using namespace isaacsim::physics::registration;

    module.doc() = "Register physics-engine simulations, callbacks, and tensor factories.";

    details::bindPythonSubscription(module);

    nb::class_<EngineConfig, PythonEngineConfig>(
        module, "EngineConfig", "Backend settings that create an owned physics execution.")
        .def(nb::init<>(), "Initialize the backend configuration base; subclasses implement create_execution(engine).")
        .def(
            "create_execution",
            [](EngineConfig&, const std::string&) -> nb::object
            { throw nb::type_error("EngineConfig subclasses must implement create_execution(engine)"); },
            nb::arg("engine"),
            R"doc(Create an execution for the named backend.

Args:
    engine: Requested backend name.

Returns:
    An object providing initialize, execute, and close methods. Its close method must release backend resources
    even before initialization; failures must retain resources needed to retry. Creation failures must roll back.
    An optional set_hierarchy_computation_model(model) method accepts "auto", "cpu", or "gpu" before initialize.
    Without that method only automatic hierarchy selection is supported.
    An optional set_publish_transforms(enabled) method receives whether the execution writes body transforms
    before initialize. Without that method publication cannot be disabled.
    An optional simulation_id() method returns the integer identifier of the simulation the execution registered,
    or None; a physics participant binds a run's engine writes to it, so writes during the run
    reach that simulation whichever engine is selected. Without it, or when it returns None or raises, engine writes
    during the participant's run are refused.
    An execution that updates OVStage population in execute must provide last_output_wrote_without_range_history(),
    which returns True after such an output. It must have no side effects, since it may also be asked between
    outputs. Anything but False is taken as True; a malformed value or an exception goes to sys.unraisablehook and
    does not fail the participant.
    An optional last_output_writes() method reports what the latest output of execute wrote: "existing_values",
    "structure", "none" or "continued_transform_journal", the last for an output that wrote only the transform
    journal, the transforms of the prims it lists and the world matrices derived from them, and listed the same prims
    as the output before it. An execution whose output may add or remove prims, give a prim an attribute's first
    value, or change a prim's type, applied schemas or parent must return "structure". It is asked after every
    execute that may publish output and does not fail, also one that returns False; the output of initialize always
    counts as "structure". Without the method every output counts as
    "existing_values". It must have no side effects. A value that is not a str (TypeError), another str (ValueError)
    or an exception counts as "structure", goes to sys.unraisablehook and does not fail the participant.

Raises:
    TypeError: If the subclass does not implement this method.)doc");

    nb::class_<Float3>(module, "Float3", "Store a three-component floating-point value.")
        .def(nb::init<>(), "Create a value initialized to zero.")
        .def(
            "__init__",
            [](Float3* self, float x, float y, float z) {
                new (self) Float3{ x, y, z };
            },
            nb::arg("x"), nb::arg("y"), nb::arg("z"), "Create a value from its three components.")
        .def_rw("x", &Float3::x, "First component.")
        .def_rw("y", &Float3::y, "Second component.")
        .def_rw("z", &Float3::z, "Third component.");

    nb::class_<Float4>(module, "Float4", "Store a four-component floating-point value.")
        .def(nb::init<>(), "Create a value initialized to zero.")
        .def(
            "__init__",
            [](Float4* self, float x, float y, float z, float w) {
                new (self) Float4{ x, y, z, w };
            },
            nb::arg("x"), nb::arg("y"), nb::arg("z"), nb::arg("w"), "Create a value from its four components.")
        .def_rw("x", &Float4::x, "First component.")
        .def_rw("y", &Float4::y, "Second component.")
        .def_rw("z", &Float4::z, "Third component.")
        .def_rw("w", &Float4::w, "Fourth component.");

    nb::class_<SimulationId>(module, "SimulationId", "A unique identifier for a physics simulation instance.")
        .def(nb::init<>(), "Create an invalid simulation identifier.")
        .def(nb::init<size_t>(), nb::arg("id"), "Create an identifier from an integer value.")
        .def(
            "__eq__", [](const SimulationId& left, const SimulationId& right) { return left == right; },
            nb::is_operator(), "Return whether two identifiers are equal.")
        .def(
            "__ne__", [](const SimulationId& left, const SimulationId& right) { return left != right; },
            nb::is_operator(), "Return whether two identifiers differ.")
        .def("__hash__", &SimulationId::computeHash, "Return a hash of the identifier.")
        .def(
            "__int__", [](const SimulationId& simulationId) { return simulationId.id; },
            "Return the identifier as an integer.")
        .def(
            "__index__", [](const SimulationId& simulationId) { return simulationId.id; },
            "Return the identifier for integer-index contexts.")
        .def_ro("id", &SimulationId::id, "Integer identifier value.");

    nb::class_<PhysicsStepContext>(module, "PhysicsStepContext", "Identify the scene and simulation for a step callback.")
        .def(nb::init<>(), "Create an empty step context.")
        .def_rw("scene_path", &PhysicsStepContext::scenePath, "Path of the simulated physics scene.")
        .def_rw("simulation_id", &PhysicsStepContext::simulationId, "Identifier of the simulation backend.");

    nb::enum_<ContactEventType>(module, "ContactEventType", "Lifecycle states reported for a contact pair.")
        .value("CONTACT_FOUND", ContactEventType::eContactFound, "A contact pair began touching.")
        .value("CONTACT_LOST", ContactEventType::eContactLost, "A contact pair stopped touching.")
        .value("CONTACT_PERSIST", ContactEventType::eContactPersist, "A contact pair remains touching.")
        .export_values();

    nb::class_<ContactEventHeader>(module, "ContactEventHeader", "Describe one pair of objects in a contact event.")
        .def(nb::init<>(), "Create an empty contact-event header.")
        .def_rw("type", &ContactEventHeader::type, "Lifecycle state of the contact pair.")
        .def_rw("stage_id", &ContactEventHeader::stageId, "Identifier of the stage containing the contact.")
        .def_rw("actor0", &ContactEventHeader::actor0, "First actor path identifier.")
        .def_rw("actor1", &ContactEventHeader::actor1, "Second actor path identifier.")
        .def_rw("collider0", &ContactEventHeader::collider0, "First collider path identifier.")
        .def_rw("collider1", &ContactEventHeader::collider1, "Second collider path identifier.")
        .def_rw(
            "contact_data_offset", &ContactEventHeader::contactDataOffset, "Offset of this pair's first contact point.")
        .def_rw("contact_data_count", &ContactEventHeader::contactDataCount, "Number of contact points for this pair.")
        .def_rw("friction_anchors_data_offset", &ContactEventHeader::frictionAnchorsDataOffset,
                "Offset of this pair's first friction anchor.")
        .def_rw("friction_anchor_data_count", &ContactEventHeader::frictionAnchorDataCount,
                "Number of friction anchors for this pair.")
        .def_rw("prototype_index0", &ContactEventHeader::prototypeIndex0,
                "First collider's point-instancer prototype index, or 0xFFFFFFFF if it is not instanced.")
        .def_rw("prototype_index1", &ContactEventHeader::prototypeIndex1,
                "Second collider's point-instancer prototype index, or 0xFFFFFFFF if it is not instanced.");

    nb::class_<ContactData>(module, "ContactData", "Describe one contact point.")
        .def(nb::init<>(), "Create empty contact-point data.")
        .def_rw("position", &ContactData::position, "World-space contact position.")
        .def_rw("normal", &ContactData::normal, "World-space contact normal.")
        .def_rw("separation", &ContactData::separation, "Signed separation distance.")
        .def_rw("impulse", &ContactData::impulse,
                "World-space contact impulse vector, in mass times scene length per second.");

    nb::class_<FrictionAnchor>(module, "FrictionAnchor", "Describe one friction anchor.")
        .def(nb::init<>(), "Create empty friction-anchor data.")
        .def_rw("position", &FrictionAnchor::position, "World-space anchor position.")
        .def_rw("impulse", &FrictionAnchor::impulse, "Friction impulse at the anchor.");

    nb::bind_vector<ContactEventHeaderVector>(
        module, "ContactEventHeaderVector", "Mutable sequence of contact-event headers.");
    nb::bind_vector<ContactDataVector>(module, "ContactDataVector", "Mutable sequence of contact points.");
    nb::bind_vector<FrictionAnchorsDataVector>(
        module, "FrictionAnchorsDataVector", "Mutable sequence of friction anchors.");

    // Bind scene-query vocabulary before the callback collections that reference it. Besides making
    // these shared types available from their owning registration module, the ordering gives generated Python stubs
    // valid local type names instead of unresolved C++ qualified names.
    nb::class_<SceneQueryHitObject>(module, "SceneQueryHitObject", "Identify the objects reported by a scene query.")
        .def(nb::init<>(), "Create an empty scene-query object hit.")
        .def_rw("collision", &SceneQueryHitObject::collision, "Path of the hit collision shape.")
        .def_rw("rigid_body", &SceneQueryHitObject::rigidBody, "Path of the hit rigid body.")
        .def_rw("prototype_index", &SceneQueryHitObject::prototypeIndex,
                "Point-instancer prototype index of the hit object, or 0xFFFFFFFF if it is not instanced.");

    nb::class_<SceneQueryHitLocation, SceneQueryHitObject>(
        module, "SceneQueryHitLocation", "Describe the location and material of a scene-query hit.")
        .def(nb::init<>(), "Create an empty located scene-query hit.")
        .def_rw("normal", &SceneQueryHitLocation::normal, "Surface normal at the hit.")
        .def_rw("position", &SceneQueryHitLocation::position, "World-space hit position.")
        .def_rw("distance", &SceneQueryHitLocation::distance, "Distance from the query origin.")
        .def_rw("face_index", &SceneQueryHitLocation::faceIndex, "Index of the hit mesh face.")
        .def_rw("material", &SceneQueryHitLocation::material, "Path of the hit physics material.");

    nb::class_<OverlapHit, SceneQueryHitObject>(module, "OverlapHit", "Describe an overlap query result.")
        .def(nb::init<>(), "Create an empty overlap hit.");
    nb::class_<RaycastHit, SceneQueryHitLocation>(module, "RaycastHit", "Describe a raycast query result.")
        .def(nb::init<>(), "Create an empty raycast hit.");
    nb::class_<SweepHit, SceneQueryHitLocation>(module, "SweepHit", "Describe a shape-sweep query result.")
        .def(nb::init<>(), "Create an empty shape-sweep hit.");

    nb::class_<SimulationFunctions>(
        module, "SimulationFunctions", "Callbacks that implement a physics simulation backend.")
        .def(nb::init<>(), "Create an empty simulation callback collection.")
        // Convert the opaque C++ ovstage pointer to an integer address for Python
        // backends (matching physics_manager.initialize's `ovstage: int` contract).
        // The default std::function caster would deliver a nanobind PyCapsule instead.
        .def_prop_rw(
            "initialize",
            [](SimulationFunctions& self) -> nb::object
            {
                if (!self.initialize)
                {
                    return nb::none();
                }
                return nb::cpp_function(
                    [attachFunction = self.initialize](uintptr_t ovstage, nb::object usdIdentifier) -> bool
                    {
                        const char* usdIdentifierCString = nullptr;
                        std::string usdIdentifierStorage;
                        if (!usdIdentifier.is_none())
                        {
                            usdIdentifierStorage = nb::cast<std::string>(usdIdentifier);
                            usdIdentifierCString = usdIdentifierStorage.c_str();
                        }
                        return attachFunction(reinterpret_cast<void*>(ovstage), usdIdentifierCString);
                    });
            },
            [](SimulationFunctions& self, nb::object pythonFunction)
            {
                if (pythonFunction.is_none())
                {
                    self.initialize = nullptr;
                    return;
                }
                // nb::borrow does not type-check; reject non-callables here rather than
                // failing inside the simulation step where the traceback is opaque.
                if (!nb::isinstance<nb::callable>(pythonFunction))
                {
                    throw nb::type_error("SimulationFunctions.initialize must be callable or None");
                }
                auto callback = std::make_shared<GilSafeCallable>(nb::borrow<nb::callable>(pythonFunction));
                self.initialize = [callback](void* ovstage, const char* usdIdentifier) -> bool
                {
                    nb::gil_scoped_acquire globalInterpreterLockAcquire;
                    nb::object usdIdentifierObject = usdIdentifier ? nb::cast(usdIdentifier) : nb::none();
                    // Let Python exceptions propagate to physics.manager's initialize try/catch
                    // so the traceback is logged; do not swallow them here.
                    return nb::cast<bool>(callback->function(reinterpret_cast<uintptr_t>(ovstage), usdIdentifierObject));
                };
            },
            nb::for_getter(nb::sig("def initialize(self, /) -> collections.abc.Callable[[int, str | None], bool] | None")),
            nb::for_setter(nb::sig(
                "def initialize(self, value: collections.abc.Callable[[int, str | None], bool] | None, /) -> None")),
            R"doc(Callback that initializes the simulation backend, or None.

The callable is invoked as ``initialize(ovstage, usd_identifier)``. ``ovstage`` is the integer address of a caller-owned
ovstage instance, or 0 when none is supplied. ``usd_identifier`` is a decimal USD StageCache identifier string, an empty
string, or None. The callable returns True on success and False on failure; exceptions it raises propagate to the
caller. When the call comes from ``physics.manager``'s ``initialize``, that function catches the exception, logs it,
rolls back, and reports False. Reading the property returns a callable with the same signature, or None.

Raises:
    TypeError: If the assigned value is neither callable nor None.)doc")
        .def_rw("close", &SimulationFunctions::close, "Callback that closes simulation resources.")
        .def_rw("get_attached_stage", &SimulationFunctions::getAttachedStage,
                "Callback that returns the attached stage identifier.")
        .def_rw("has_attached_stage", &SimulationFunctions::hasAttachedStage,
                "Callback that reports whether a stage is attached.")
        .def_rw("simulate_asynchronously", &SimulationFunctions::simulateAsynchronously,
                "Callback ``simulate_asynchronously(elapsed_time, current_time)`` that starts an asynchronous simulation step "
                "of elapsed_time seconds. Complete the step with fetch_results.")
        .def_rw("simulate", &SimulationFunctions::simulate,
                "Callback ``simulate(elapsed_time, current_time)`` that runs one synchronous simulation step of "
                "elapsed_time seconds to completion. Do not call fetch_results after it.")
        .def_rw("fetch_results", &SimulationFunctions::fetchResults,
                "Callback that blocks until a step started by simulate_asynchronously finishes and applies its results.")
        .def_rw("check_results", &SimulationFunctions::checkResults,
                "Callback that reports whether simulation results are ready.")
        .def_rw("publish_transforms_to_stage", &SimulationFunctions::publishTransformsToStage,
                "Callback that publishes simulated transforms to the stage.")
        .def_rw("flush_changes", &SimulationFunctions::flushChanges,
                "Callback that flushes pending stage changes to simulation.")
        .def_rw("pause_change_tracking", &SimulationFunctions::pauseChangeTracking,
                "Callback that pauses or resumes stage-change tracking.")
        .def_rw("is_change_tracking_paused", &SimulationFunctions::isChangeTrackingPaused,
                "Callback that reports whether stage-change tracking is paused.")
        .def_rw("subscribe_physics_contact_report_events", &SimulationFunctions::subscribePhysicsContactReportEvents,
                "Callback that subscribes to physics contact-report events.")
        .def_rw("unsubscribe_physics_contact_report_events", &SimulationFunctions::unsubscribePhysicsContactReportEvents,
                "Callback that unsubscribes from physics contact-report events.")
        .def_rw("get_simulation_time_steps_per_second", &SimulationFunctions::getSimulationTimeStepsPerSecond,
                "Callback that returns the configured simulation frequency.")
        .def_rw("get_simulation_timestamp", &SimulationFunctions::getSimulationTimestamp,
                "Callback that returns the current simulation timestamp.")
        .def_rw("get_simulation_step_count", &SimulationFunctions::getSimulationStepCount,
                "Callback that returns the current simulation step count.")
        .def_rw("subscribe_physics_on_step_events", &SimulationFunctions::subscribePhysicsOnStepEvents,
                "Callback that subscribes to simulation step events.")
        .def_rw("unsubscribe_physics_on_step_events", &SimulationFunctions::unsubscribePhysicsOnStepEvents,
                "Callback that unsubscribes from simulation step events.")
        .def_prop_rw(
            "is_capable_of_simulating",
            [](SimulationFunctions& self) -> nb::object
            {
                if (!self.isCapableOfSimulating)
                {
                    return nb::none();
                }
                return nb::cpp_function(
                    [capabilityFunction = self.isCapableOfSimulating](const std::vector<std::string>& schemaNames)
                    {
                        std::vector<const char*> schemaNamePointers;
                        schemaNamePointers.reserve(schemaNames.size());
                        for (const auto& schemaName : schemaNames)
                        {
                            schemaNamePointers.push_back(schemaName.c_str());
                        }
                        auto capabilityResults = std::make_unique<bool[]>(schemaNames.size());
                        const bool succeeded = capabilityFunction(
                            schemaNamePointers.data(), schemaNamePointers.size(), capabilityResults.get());
                        if (!succeeded)
                        {
                            return std::make_pair(false, std::vector<bool>{});
                        }
                        return std::make_pair(true, std::vector<bool>(capabilityResults.get(),
                                                                      capabilityResults.get() + schemaNames.size()));
                    });
            },
            [](SimulationFunctions& self, nb::object pythonFunction)
            {
                if (pythonFunction.is_none())
                {
                    self.isCapableOfSimulating = nullptr;
                    return;
                }
                // nb::borrow does not type-check; reject non-callables here like the initialize setter.
                if (!nb::isinstance<nb::callable>(pythonFunction))
                {
                    throw nb::type_error("SimulationFunctions.is_capable_of_simulating must be callable or None");
                }
                auto callback = std::make_shared<GilSafeCallable>(nb::borrow<nb::callable>(pythonFunction));
                self.isCapableOfSimulating = [callback](const char** schemaNames, size_t schemaNameCount,
                                                        bool* capabilityResults) -> bool
                {
                    // Entries the callback does not report (failure or a short list) read as unsupported.
                    std::fill(capabilityResults, capabilityResults + schemaNameCount, false);
                    nb::gil_scoped_acquire globalInterpreterLockAcquire;
                    try
                    {
                        nb::list pythonSchemaNames;
                        for (size_t schemaIndex = 0; schemaIndex < schemaNameCount; ++schemaIndex)
                        {
                            pythonSchemaNames.append(schemaNames[schemaIndex]);
                        }
                        const nb::object result = callback->function(pythonSchemaNames);
                        if (!nb::isinstance<nb::tuple>(result) || nb::len(result) != 2)
                        {
                            throw nb::type_error("expected a (bool, list[bool]) tuple");
                        }
                        const nb::tuple resultTuple = nb::borrow<nb::tuple>(result);
                        bool success = false;
                        if (!nb::try_cast<bool>(resultTuple[0], success))
                        {
                            throw nb::type_error("expected the success flag to be a bool");
                        }
                        if (!success)
                        {
                            return false;
                        }
                        if (!nb::isinstance<nb::list>(resultTuple[1]))
                        {
                            throw nb::type_error("expected the capabilities to be a list of bools");
                        }
                        const nb::list capabilities = nb::borrow<nb::list>(resultTuple[1]);
                        const size_t resultCount = std::min(capabilities.size(), schemaNameCount);
                        for (size_t resultIndex = 0; resultIndex < resultCount; ++resultIndex)
                        {
                            bool capable = false;
                            if (!nb::try_cast<bool>(capabilities[resultIndex], capable))
                            {
                                throw nb::type_error(
                                    ("capabilities[" + std::to_string(resultIndex) + "] is not a bool").c_str());
                            }
                            capabilityResults[resultIndex] = capable;
                        }
                        return true;
                    }
                    catch (nb::python_error& error)
                    {
                        // Drop entries already copied from a list whose later entry failed.
                        std::fill(capabilityResults, capabilityResults + schemaNameCount, false);
                        error.discard_as_unraisable("is_capable_of_simulating");
                        return false;
                    }
                    catch (const std::exception& error)
                    {
                        // A malformed return value (nb::cast_error, nb::type_error) fails like a raised exception.
                        std::fill(capabilityResults, capabilityResults + schemaNameCount, false);
                        isaacsim::physics::registration::details::discardMalformedReturnAsUnraisable(
                            "is_capable_of_simulating", "is_capable_of_simulating", error);
                        return false;
                    }
                };
            },
            nb::for_getter(nb::sig("def is_capable_of_simulating(self, /) -> "
                                   "collections.abc.Callable[[list[str]], tuple[bool, list[bool]]] | None")),
            nb::for_setter(nb::sig("def is_capable_of_simulating(self, value: "
                                   "collections.abc.Callable[[list[str]], tuple[bool, list[bool]]] | None, /) -> None")),
            R"doc(Callback that reports support for USD schema types, or None.

The callable is invoked as ``is_capable_of_simulating(schema_names)`` with a list of applied or typed schema names. It
returns a tuple ``(success, capabilities)``, where ``success`` is a bool and ``capabilities`` is a list of bools
aligned with ``schema_names``. Schema names without a matching entry (a shorter list) are reported as unsupported, and
extra entries are ignored. Python exceptions it raises, and return values of any other form, are reported as
unraisable (the latter as ``TypeError``) and treated as failure. Reading the property returns a callable with the same
signature, which returns ``(False, [])`` on failure, or None.

Raises:
    TypeError: If the assigned value is neither callable nor None.)doc");

    nb::class_<SceneQueryFunctions>(module, "SceneQueryFunctions", "Callbacks that implement physics scene queries.")
        .def(nb::init<>(), "Create an empty scene-query callback collection.")
        .def_rw("raycast_closest", &SceneQueryFunctions::raycastClosest, "Callback that returns the closest raycast hit.")
        .def_rw("raycast_all", &SceneQueryFunctions::raycastAll, "Callback that returns every raycast hit.")
        .def_rw("raycast_any", &SceneQueryFunctions::raycastAny, "Callback that reports whether a raycast hits.")
        .def_rw("sweep_sphere_closest", &SceneQueryFunctions::sweepSphereClosest,
                "Callback that returns the closest sphere-sweep hit.")
        .def_rw("sweep_sphere_all", &SceneQueryFunctions::sweepSphereAll, "Callback that returns every sphere-sweep hit.")
        .def_rw("sweep_sphere_any", &SceneQueryFunctions::sweepSphereAny,
                "Callback that reports whether a sphere sweep hits.")
        .def_rw("sweep_box_closest", &SceneQueryFunctions::sweepBoxClosest,
                "Callback that returns the closest box-sweep hit.")
        .def_rw("sweep_box_all", &SceneQueryFunctions::sweepBoxAll, "Callback that returns every box-sweep hit.")
        .def_rw("sweep_box_any", &SceneQueryFunctions::sweepBoxAny, "Callback that reports whether a box sweep hits.")
        .def_rw("overlap_sphere", &SceneQueryFunctions::overlapSphere,
                "Callback that returns overlapping shapes for a sphere.")
        .def_rw("overlap_sphere_any", &SceneQueryFunctions::overlapSphereAny,
                "Callback that reports whether a sphere overlaps a shape.")
        .def_rw("overlap_box", &SceneQueryFunctions::overlapBox, "Callback that returns overlapping shapes for a box.")
        .def_rw("overlap_box_any", &SceneQueryFunctions::overlapBoxAny,
                "Callback that reports whether a box overlaps a shape.");

    nb::class_<SimulationBackend>(
        module, "SimulationBackend", "Group the callback collections registered by a physics engine.")
        .def(nb::init<>(), "Create an empty physics simulation registration.")
        .def_prop_rw(
            "execution_factory",
            [](const SimulationBackend& self) -> std::optional<nb::callable>
            {
                if (!self.executionFactory)
                {
                    return std::nullopt;
                }
                if (const auto* factory = self.executionFactory.target<PythonExecutionFactory>())
                {
                    return factory->callable->function;
                }
                // AttributeError keeps hasattr() and introspection working on natively registered simulations.
                throw nb::attribute_error("The execution factory is implemented natively and has no Python callable");
            },
            [](SimulationBackend& self, std::optional<nb::callable> factory)
            {
                self.executionFactory = factory ? EngineExecutionFactory(PythonExecutionFactory{
                                                      std::make_shared<GilSafeCallable>(std::move(*factory)) }) :
                                                  EngineExecutionFactory{};
            },
            nb::arg("factory").none(),
            "Factory for an engine execution, or None when the engine cannot run as a participant. The execution "
            "implements initialize(stage_pointer, stage_id, input_ordinal, output_ordinal), "
            "execute(time_ns, elapsed_ns, input_ordinal, output_ordinal) -> bool, and close(). When output_ordinal is "
            "None, execute must step without publishing and return False. Initialization and close "
            "return None; execute returns a bool reporting whether output was written. Exceptions fail the "
            "participant. The stage is borrowed until close; write only at output_ordinal and leave sealing to the "
            "host.")
        .def_rw("simulation_functions", &SimulationBackend::simulationFunctions, "Simulation lifecycle callbacks.")
        .def_rw("scene_query_functions", &SimulationBackend::sceneQueryFunctions, "Physics scene-query callbacks.");

    nb::enum_<SimulationRegistryEventType>(
        module, "SimulationRegistryEventType", "Changes reported by the simulation registry.")
        .value("SIMULATION_REGISTERED", SimulationRegistryEventType::eSimulationRegistered,
               "A simulation backend was registered.")
        .value("SIMULATION_UNREGISTERED", SimulationRegistryEventType::eSimulationUnregistered,
               "A simulation backend was unregistered. Its identifier is no longer valid when the callback runs.")
        .value("SIMULATION_ACTIVATED", SimulationRegistryEventType::eSimulationActivated,
               "An activation request completed, even if the simulation was already active. Registration does not "
               "emit this event.")
        .value("SIMULATION_DEACTIVATED", SimulationRegistryEventType::eSimulationDeactivated,
               "A deactivation request completed, even if the simulation was already inactive.")
        .export_values();

    module.def(
        "register_simulation",
        [](const SimulationBackend& simulation, const std::string& name)
        {
            // Copied while the interpreter lock is held, as another Python thread may change the Python-owned
            // tables; the registry call runs without it, so the events it delivers do not hold it.
            const SimulationBackend copy = simulation;
            nb::gil_scoped_release release;
            return registerSimulation(copy, name);
        },
        nb::arg("simulation"), nb::arg("name"),
        R"doc(Register a physics simulation backend as active.

The registry copies the callback tables, so later changes to ``simulation`` do not affect the registration. Emits
``SIMULATION_REGISTERED`` on the calling thread. Registry calls may come from several threads.

Args:
    simulation: Callback tables of the backend.
    name: Name to register the simulation under.

Returns:
    Identifier assigned to the simulation.)doc");
    module.def("unregister_simulation", &unregisterSimulation, nb::arg("id"), nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Unregister a physics simulation backend.

Emits ``SIMULATION_UNREGISTERED``. An unknown identifier logs an error and does nothing.

Args:
    id: Identifier of the simulation to unregister.)doc");
    module.def(
        "get_simulation",
        [](const SimulationId& simulationId) -> std::optional<SimulationBackend>
        {
            // The entry keeps the tables alive while they are copied, also if another thread unregisters them.
            if (const auto entry = getSimulationEntry(simulationId))
            {
                return *entry->simulation;
            }
            return std::nullopt;
        },
        nb::arg("id"),
        R"doc(Return a copy of a registered simulation.

Args:
    id: Identifier of the simulation.

Returns:
    A copy of the registered callback tables, or None when the identifier is unknown.)doc");
    module.def("get_simulation_name", &getSimulationName, nb::arg("id"),
               R"doc(Return the registered name of a simulation.

Args:
    id: Identifier of the simulation.

Returns:
    The simulation name, or an empty string (with an error logged) when the identifier is unknown.)doc");
    module.def("get_simulation_count", &getSimulationCount,
               R"doc(Return the number of registered simulations.

Returns:
    Number of registered simulations.)doc");
    module.def("get_simulation_ids", &getSimulationIds,
               R"doc(Return the identifiers of all registered simulations.

Returns:
    Simulation identifiers in unspecified order.)doc");
    module.def("activate_simulation", &activateSimulation, nb::arg("id"), nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Activate a registered simulation.

Emits ``SIMULATION_ACTIVATED`` even if the simulation was already active. An unknown identifier logs an error and
does nothing.

Args:
    id: Identifier of the simulation.)doc");
    module.def("deactivate_simulation", &deactivateSimulation, nb::arg("id"), nb::call_guard<nb::gil_scoped_release>(),
               R"doc(Deactivate a registered simulation.

Emits ``SIMULATION_DEACTIVATED`` even if the simulation was already inactive. An unknown identifier logs an error and
does nothing.

Args:
    id: Identifier of the simulation.)doc");
    module.def("is_simulation_active", &isSimulationActive, nb::arg("id"),
               R"doc(Return whether a registered simulation is active.

Args:
    id: Identifier of the simulation.

Returns:
    True if the simulation is registered and active; otherwise False. An unknown identifier also logs an error.)doc");
    module.def("get_active_simulation_id", &getActiveSimulationId, nb::arg("name"),
               R"doc(Return the identifier of the active simulation registered under a name.

Args:
    name: Simulation name, matched exactly.

Returns:
    The simulation identifier, or ``k_invalid_simulation_id`` when no active simulation has that name.

Raises:
    RuntimeError: If more than one active simulation has that name.)doc");
    module.def(
        "subscribe_simulation_registry_events",
        [](std::function<void(SimulationRegistryEventType, const SimulationId&, const std::string&)> onEvent)
        {
            const SubscriptionId subscriptionId = subscribeSimulationRegistryEvents(std::move(onEvent));
            return details::PythonSubscription(subscriptionId, [](SubscriptionId idToUnsubscribe)
                                               { unsubscribeSimulationRegistryEvents(idToUnsubscribe); });
        },
        nb::arg("on_event"),
        R"doc(Subscribe to simulation registry events.

Args:
    on_event: Callable invoked as ``on_event(event_type, simulation_id, simulation_name)`` after each registry event, on
        the thread that made the change. Callbacks for changes made on different threads may run at the same time and in
        any order, and calls that changes already captured may still run after unsubscribing returns. Exceptions it
        raises are logged and do not propagate to the registry operation.

Returns:
    Subscription handle that unsubscribes when it is destroyed or its ``unsubscribe`` method is called.)doc");

    // Module-level constants
    module.attr("k_invalid_simulation_id") = g_kInvalidSimulationId;
    module.attr("k_invalid_subscription_id") = g_kInvalidSubscriptionId;

    // Tensor register API (entity/simulation-view factory registry + enums/types).
    details::bindTensors(module);
}
