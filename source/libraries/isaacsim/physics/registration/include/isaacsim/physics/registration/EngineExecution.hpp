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

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/physics/registration/simulator/Simulation.hpp>

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
namespace physics
{
namespace registration
{

/**
 * @brief Outcome of publishing engine output at an assigned ordinal.
 */
enum class PublicationResult
{
    /** @brief Publication failed; output may be partial and must not be sealed. */
    eFailed,
    /** @brief Publication succeeded without writing any value. */
    eNoOutput,
    /** @brief Publication succeeded and wrote values at the assigned ordinal. */
    eOutput,
};

/** @brief Selects the OVStage model used to derive physics body and descendant world transforms. */
enum class HierarchyComputationModel
{
    /** @brief Uses the engine's automatic hierarchy selection and fallback. */
    eAuto,
    /** @brief Requires CPU incremental hierarchy evaluation. */
    eCpu,
    /** @brief Requires GPU incremental hierarchy evaluation. */
    eGpu,
};

/**
 * @class EngineExecution
 * @brief Engine-owned execution of physics activations on a native OVStage stage.
 * @details A simulation host drives one execution: initialize() once before time zero, execute() once per activation,
 * then close(). Each execute() solves for the elapsed time and writes the engine's outputs, such as body transforms, at
 * the activation's output ordinal. The execution never advances the stage's write floor; the host seals output after
 * each call. It borrows the stage from initialize() until close() succeeds.
 */
class EngineExecution
{
public:
    /**
     * @brief Destroys the execution.
     */
    virtual ~EngineExecution() = default;

    /**
     * @brief Attaches the engine to the borrowed stage before time zero.
     * @details The engine reads the authored scene at the input ordinal and may write its initial state at the
     * output ordinal.
     *
     * @param[in] initialization Stage and ordinals of the initialization.
     *
     * @return Success, or the failure.
     */
    virtual common::interfaces::Result<void> initialize(const common::ovstage::NativeInitialization& initialization) = 0;

    /**
     * @brief Solves for the elapsed time and writes the engine's outputs when activation.publishesOutput is true.
     * @details When publishesOutput is false, the engine must step without writing to the stage and return false.
     *
     * @param[in] activation Ordinals and time of the activation.
     *
     * @return True if output was written at the output ordinal, false if none was, or the failure.
     */
    virtual common::interfaces::Result<bool> execute(const common::ovstage::NativeActivation& activation) = 0;

    /**
     * @brief Releases the borrowed stage.
     *
     * @return Success once the engine no longer uses the stage, or the failure; the host then keeps the stage.
     */
    virtual common::interfaces::Result<void> close() = 0;

    /**
     * @brief Indicates whether the engine steps without writing when the activation has no output time.
     * @return True when the participant may request a separate output rate.
     */
    virtual bool supportsOutputRate() const noexcept
    {
        return false;
    }

    /**
     * @brief Indicates whether the engine computes the physics output names during a run
     * (common::interfaces::details::isPhysicsOutputName()).
     * @details While such an engine is attached in the process of a run, the run refuses those names as input, and the
     * stage's publisher publishes them after each step.
     * @return False by default.
     */
    virtual bool producesPhysicsOutputs() const noexcept
    {
        return false;
    }

    /**
     * @brief Reports the registered simulation that this execution steps, for an execution that an EngineConfig
     * creates.
     * @details A physics participant binds the run's engine writes to this simulation when it attaches, so writes
     * during the run reach it whichever engine the process selects meanwhile. A participant of a loaded engine takes
     * the identifier from the registry instead. Without one, engine writes during the participant's run are refused.
     * @return The simulation's identifier, or g_kInvalidSimulationId by default.
     */
    virtual SimulationId simulationId() const
    {
        return g_kInvalidSimulationId;
    }

    /**
     * @brief Reports every attribute execute() and initialize() write, when the engine knows them.
     * @details See common::ovstage::IOrdinalParticipant::getNativeOutputs(): a host in another process sends on only
     * these attributes, so the list must name every attribute the engine writes. Derived values that the stage
     * computes from them, such as world matrices, are not written by the engine.
     *
     * @return The attributes, or no value to have every changed attribute read; no value by default.
     */
    virtual std::optional<std::vector<std::string>> getOutputs() const
    {
        return std::nullopt;
    }

    /**
     * @brief Reports what the output of the latest execute() wrote to the stage.
     * @details See common::ovstage::IOrdinalParticipant::lastOutputWrites(), which the physics participant forwards
     * to this; its host asks after each execute() of an activation with a scheduled output that does not fail, also
     * one that returned false, and not after initialize(), whose output it treats as writing structure. Only
     * common::ovstage::NativeOutputWrites::eNone or common::ovstage::NativeOutputWrites::eWorldStateOnly says that an
     * execute() made no native write a renderer reads. An engine whose output may add or remove
     * prims, give a prim an attribute's first value, or change a prim's type, applied schemas or parent must report
     * common::ovstage::NativeOutputWrites::eStructure; values of attributes whose names
     * common::ovstage::isNonSceneStoredName() recognizes never require it. Writes without range history are reported
     * through lastOutputWroteWithoutRangeHistory() as well, whatever this report says.
     * @return common::ovstage::NativeOutputWrites::eExistingValues by default.
     */
    virtual common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept
    {
        return common::ovstage::NativeOutputWrites::eExistingValues;
    }

    /**
     * @brief Reports whether the output of the latest execute() wrote values OVStage may keep no range history for,
     * such as an OVStage population update.
     * @details See common::ovstage::IOrdinalParticipant::lastOutputWroteWithoutRangeHistory(), which the physics
     * participant forwards to this after each execute() of an activation with a scheduled output that does not fail,
     * also one that returned false. An engine that updates population during a
     * run must return true for that output.
     * @return False by default.
     */
    virtual bool lastOutputWroteWithoutRangeHistory() const noexcept
    {
        return false;
    }

    /**
     * @brief Sets this execution's hierarchy computation model before initialization.
     * @details The default implementation accepts automatic selection and rejects explicit model requests.
     * An override must retain the choice for this execution without changing other executions or the physics device.
     * Explicit CPU or GPU requests must fail publication if evaluation cannot complete, rather than fall back.
     * @param[in] model Requested hierarchy computation model.
     * @return Success; StatusCode::eNotSupported for an unsupported explicit request;
     * StatusCode::eInvalidArgument for an unknown model; or the backend's failure.
     */
    virtual common::interfaces::Result<void> setHierarchyComputationModel(HierarchyComputationModel model)
    {
        using namespace common::interfaces;
        switch (model)
        {
        case HierarchyComputationModel::eAuto:
            return {};
        case HierarchyComputationModel::eCpu:
        case HierarchyComputationModel::eGpu:
            return Unexpected(Status{
                StatusCode::eNotSupported, "Physics execution does not support explicit hierarchy selection", {} });
        default:
            return Unexpected(Status{ StatusCode::eInvalidArgument, "Unknown hierarchy computation model", {} });
        }
    }

    /**
     * @brief Enables or disables writing body transforms to the stage before initialization.
     * @details The default implementation accepts enabling and rejects disabling. When an override disables
     * publication, initialize() and execute() still attach and solve but write no transform, execute() returns false,
     * and getOutputs() must not name the transform attributes. PhysicsParticipant still reports each step with a
     * scheduled output, so an in-process host keeps triggering reactive participants; without an output rate, every
     * step has one. Entity views keep reading the engine's state.
     * @param[in] enabled True to write transforms, the default; false to write none.
     * @return Success; StatusCode::eNotSupported when disabling is unsupported; or the backend's failure.
     */
    virtual common::interfaces::Result<void> setPublishTransforms(bool enabled)
    {
        using namespace common::interfaces;
        if (enabled)
        {
            return {};
        }
        return Unexpected(
            Status{ StatusCode::eNotSupported, "Physics execution cannot disable transform publication", {} });
    }
};

/**
 * @brief Creates one execution before it attaches to a stage.
 */
using EngineExecutionFactory = std::function<common::interfaces::Result<std::shared_ptr<EngineExecution>>()>;

/**
 * @brief Backend settings for an execution that owns its backend resources.
 * @details The returned execution shares its engine state with the backend's registered callbacks and entity views.
 * Its close() must release resources even when initialize() was never called. Failed creation must release anything
 * it allocated; failed close() must retain resources needed to retry. A configuration can create successive executions.
 */
class EngineConfig
{
public:
    /** @brief Destroys the configuration. */
    virtual ~EngineConfig() = default;

    /**
     * @brief Creates one configured execution for the requested backend.
     * @param[in] engine Name of the backend; reject a name this configuration does not support.
     * @return An execution that owns its backend resources, or a failure without retained resources.
     */
    virtual common::interfaces::Result<std::shared_ptr<EngineExecution>> createExecution(const std::string& engine) = 0;
};

} // namespace registration
} // namespace physics
} // namespace isaacsim
