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

#include "isaacsim/physics/manager/Export.h"

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace isaacsim
{
/// @cond INTERNAL
namespace usd
{
namespace ovstage
{
namespace details
{
class RunCommands;
} // namespace details
} // namespace ovstage
} // namespace usd
/// @endcond
namespace physics
{
namespace manager
{

/**
 * @brief Engine selection, rate, and world-transform evaluation and publication of a PhysicsParticipant.
 */
struct PhysicsConfig
{
    /**
     * @brief Name of the physics engine to select or configure.
     * @details A loaded engine is selected by a case-insensitive name match. With engineConfig set, the name is
     * passed to EngineConfig::createExecution() instead.
     */
    std::string engine = "physx";

    /**
     * @brief Exact physics frequency; 60 Hz by default.
     */
    common::interfaces::RationalRate rate{};

    /**
     * @brief Optional backend settings used to create an owned execution instead of selecting a loaded engine.
     * @details The participant releases the configured backend on close(), including before initialization, and a
     * closed configured participant cannot be initialized. Without settings, close() only detaches the selected
     * engine; its registration remains owned by its caller, and close() before initialization has no effect.
     */
    std::shared_ptr<registration::EngineConfig> engineConfig{};

    /**
     * @brief Hierarchy computation model for this participant's body and descendant world transforms.
     * @details Copied when makePhysics() creates the participant and applied before engine initialization.
     * Automatic selection preserves the engine's default behavior. Explicit CPU or GPU incremental evaluation
     * fails when unsupported or unsuccessful. The setting does not select the physics device.
     */
    registration::HierarchyComputationModel hierarchyComputationModel{ registration::HierarchyComputationModel::eAuto };

    /**
     * @brief Whether the engine writes body transforms to the stage.
     * @details Copied when makePhysics() creates the participant and applied before engine initialization. When
     * false, the engine writes no transform, including its initial state, so the stage keeps its authored poses and
     * the hierarchy computation model is not evaluated; entity views still read body state from the engine. A context
     * over the stage in the participant's process then takes rigid-body poses (`rigid-body:transforms`) for engine
     * data, as the run published none: outside a participant during a run, reads of them without a time come from the
     * engine, as reads of velocities do, and at an explicit time are refused with StatusCode::eNotSupported; writes
     * without a time are commands physics applies before its next step, as they are with publication on. An
     * engine that cannot disable publication fails initialization with StatusCode::eNotSupported. Each activation with
     * a scheduled output reports output, so an in-process host keeps triggering reactive participants; a host that the
     * participant joins from another process triggers them only on transferred output, so they stop.
     */
    bool publishTransforms = true;
};

/**
 * @class PhysicsParticipant
 * @brief Simulation participant that steps one selected or configured physics engine at a fixed rate.
 * @details Attach it to a simulation hosted on an OVStage stage. Before time zero the engine attaches to the stage
 * and publishes its initial state; each activation solves for the elapsed time, and each activation with a scheduled
 * output publishes the engine's outputs, such as body world transforms, at the activation's output ordinal. Without
 * an output rate, every activation has a scheduled output. With PhysicsConfig::publishTransforms off, the engine
 * writes no transforms at either point, but each step with a scheduled output still reports output. It has only the
 * native capability, so a host that is not backed by OVStage rejects it when it is attached.
 *
 * Other participants apply forces to, and read the state of, the engine's bodies through its entity views, for example
 * with isaacsim::client::prims::physics::RigidBody over isaacsim::context::physics::PhysicsContext, during their own
 * activations: activations run one at a time, so these calls never overlap a physics step. Engine writes that a
 * isaacsim::context::local::LocalContext over the stage takes during a run are commands: when the participant
 * attaches to the stage during a run, it binds the run's engine writes to the simulation its engine steps (the
 * registered engine's, or registration::EngineExecution::simulationId() of a configured execution), and it applies
 * the writes contexts filed, in filing order, on its own thread before each step and before it raises the engine
 * generation. An engine that reports no simulation leaves them refused for the run, as does any attachment after
 * the first one left, and close() drops and counts those still pending. A setter that applies a filed write must
 * change engine state only, never write the stage or use the run's access; one that throws fails that write only.
 * The forces the engine receives add up until the next integrating step, while a later filed force of the same key
 * replaces a pending one before it reaches the engine (see the isaacsim.context.local guide); the time-zero step does
 * not integrate. Attaching and releasing the engine triggers the physics manager's initialized and invalidated events,
 * which drop cached entity views.
 *
 * A participant is initialized once. The first engine failure is kept and returned by every later
 * initializeNative() or executeNative(), and the engine keeps the stage until close() succeeds. One loaded engine can
 * drive only one PhysicsParticipant at a time.
 */
class ISAACSIM_PHYSICS_MANAGER_API PhysicsParticipant final : public common::interfaces::IParticipant,
                                                              public common::ovstage::IOrdinalParticipant
{
public:
    /**
     * @brief Destroys the participant.
     * @details If the participant was created with backend settings and was never initialized, the destructor
     * closes the configured backend and logs a close failure. Otherwise the destructor does not close the engine;
     * call close() first.
     */
    ~PhysicsParticipant() override;
    PhysicsParticipant(const PhysicsParticipant&) = delete;
    PhysicsParticipant& operator=(const PhysicsParticipant&) = delete;

    /**
     * @brief Gets the physics frequency, reduced to lowest terms.
     *
     * @return The rate.
     */
    common::interfaces::RationalRate getRate() const;

    /**
     * @brief Gets the time of the next physics step at the configured rate.
     *
     * @return The time in nanoseconds.
     */
    common::interfaces::Result<common::interfaces::Timestamp> getNextActivationTime() const override;

    /**
     * @brief Detaches the engine from the stage.
     *
     * @return Success, or the engine's failure, after which the stage must stay open.
     */
    common::interfaces::Result<void> close() override;

    /**
     * @brief Attaches the engine to the stage and publishes its initial state, unless transform publication is off.
     *
     * @param[in] initialization Stage and ordinals of the initialization.
     *
     * @return Success; StatusCode::eInvalidArgument for a null stage or an output ordinal not after the input
     * ordinal; the kept failure, if an earlier call failed; StatusCode::ePreconditionFailed if initialization was
     * already attempted or the participant is closed; StatusCode::eNotSupported, which is kept, if the engine cannot
     * honor PhysicsConfig::hierarchyComputationModel or PhysicsConfig::publishTransforms; or the engine's failure,
     * which is kept.
     */
    common::interfaces::Result<void> initializeNative(const common::ovstage::NativeInitialization& initialization) override;

    /**
     * @brief Solves for the elapsed time and publishes the engine's outputs for one step, unless transform publication
     * is off.
     *
     * @param[in] activation Ordinals and time of the step; times must start at zero and follow the elapsed time.
     *
     * @return True if output was written, or for each scheduled output when PhysicsConfig::publishTransforms is off,
     * so that an in-process host triggers reactive participants (a host that the participant joins from another
     * process ignores this and triggers them only on transferred output); the kept failure, if an earlier call failed;
     * StatusCode::ePreconditionFailed before initialization or after close(); StatusCode::eInvalidArgument for
     * inconsistent coordinates; the engine's failure, which is kept; or the cadence's failure if the step time is
     * not on the configured rate, which is not kept and is returned after the step ran.
     */
    common::interfaces::Result<bool> executeNative(const common::ovstage::NativeActivation& activation) override;

    /**
     * @brief Names the engine's population, which a host applies to a stage populated from USD before
     * initialization.
     * @details An engine registers the OVStage population descriptions of the data it reads under its name with
     * isaacsim::usd::ovstage::registerPopulation(). A stage imported after that already holds the data; otherwise the
     * host populates it at the first start, which resets those attributes to their USD values and fails if the
     * engine registered nothing.
     *
     * @return PhysicsConfig::engine.
     */
    std::string getStagePopulation() const override;

    /** @brief Returns whether the selected engine supports a separate participant output rate. */
    bool supportsOutputRate() const noexcept override;

    /**
     * @brief Report the attributes the engine writes, as its execution reports them.
     * @return The engine execution's outputs, or no value when the engine does not report them.
     */
    std::optional<std::vector<std::string>> getNativeOutputs() const override;

    /**
     * @brief Forward what the engine's latest output wrote to the stage.
     * @details Also keeps the result for getCollectedOutputWrites().
     * @return The engine execution's EngineExecution::lastOutputWrites().
     */
    common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept override;

    /**
     * @brief Return the report that lastOutputWrites() last returned, without calling the engine.
     * @details A host collects the report after each activation that may publish output and does not fail, so between
     * activations, and after the simulation stops or the participant closes, this is the report of the latest such
     * activation. It is safe to call from any thread.
     * @return The last collected report, or common::ovstage::NativeOutputWrites::eNone when none was collected.
     */
    common::ovstage::NativeOutputWrites getCollectedOutputWrites() const noexcept;

    /**
     * @brief Forward whether the engine's latest output wrote values without range history.
     * @return The engine execution's EngineExecution::lastOutputWroteWithoutRangeHistory().
     */
    bool lastOutputWroteWithoutRangeHistory() const noexcept override;

private:
    friend ISAACSIM_PHYSICS_MANAGER_API common::interfaces::Result<std::shared_ptr<PhysicsParticipant>> makePhysics(
        const PhysicsConfig& config);
    class Impl;
    explicit PhysicsParticipant(std::unique_ptr<Impl> implementation);
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Creates a PhysicsParticipant for a selected or configured engine.
 *
 * @param[in] config Engine, rate, hierarchy model, and optional backend settings.
 *
 * @return The participant; StatusCode::eInvalidArgument for an empty engine name, a non-positive rate, a rate the
 * cadence cannot represent, an unknown hierarchy model, or a name shared by several loaded engines;
 * StatusCode::eNotFound if no loaded engine
 * has the name; StatusCode::eNotSupported if the engine cannot run as a participant; the failure the
 * engine's execution factory reports; or StatusCode::eInternalError if that factory throws or returns no execution.
 * With backend settings, no loaded engine is looked up and EngineConfig::createExecution() is the factory.
 */
ISAACSIM_PHYSICS_MANAGER_API common::interfaces::Result<std::shared_ptr<PhysicsParticipant>> makePhysics(
    const PhysicsConfig& config = {});

/// @cond INTERNAL
namespace details
{

/**
 * @brief Publishes engine state into a stage after physics' own outputs, for a PhysicsParticipant whose engine computes
 * the physics output names (registration::EngineExecution::producesPhysicsOutputs()).
 * @details The participant calls it on its own thread, inside its activations: afterInitialize() once its engine
 * attached, afterStep() after each successful step, and detach() when it closes, also when closing fails, or is
 * destroyed. It identifies itself with the same pointer in each call. A publisher must not wait for the stage's run,
 * its leases or another participant.
 */
class StagePublisher
{
public:
    virtual ~StagePublisher() = default;

    /**
     * @brief Called after the engine attached to the stage.
     * @param[in] participant Identity of the participant.
     * @param[in] initialization Stage and ordinals of the initialization; output is written at its output ordinal.
     * @return Success, also when nothing was published; a failure after the stage was changed, which the participant
     * keeps. Such a failure fails initializeNative() with the engine attached and the stage's physics outputs recorded;
     * closing the participant, as a host closes every participant whose initialization it attempted, clears both.
     */
    virtual common::interfaces::Result<void> afterInitialize(
        const void* participant, const common::ovstage::NativeInitialization& initialization) = 0;

    /**
     * @brief Called after each successful step.
     * @param[in] participant Identity of the participant.
     * @param[in] activation Ordinals and time of the step; output is written at its output ordinal, only when it
     * publishes output.
     * @return Whether anything was written; a failure after the stage was changed, which the participant keeps.
     */
    virtual common::interfaces::Result<bool> afterStep(const void* participant,
                                                       const common::ovstage::NativeActivation& activation) = 0;

    /**
     * @brief Called when the participant's engine detaches from the stage.
     * @param[in] participant Identity of the participant.
     */
    virtual void detach(const void* participant) = 0;
};

/**
 * @brief Sets the publisher that physics participants attached to a stage in this process call.
 * @details The registry keeps a weak reference, so the publisher's owners decide its lifetime; a participant calls it
 * only while it is alive.
 * @param[in] stageId Stage identifier.
 * @param[in] publisher The publisher, or an empty reference to remove it.
 */
ISAACSIM_PHYSICS_MANAGER_API void setStagePublisher(int64_t stageId, std::weak_ptr<StagePublisher> publisher);

/**
 * @brief Gets the publisher of a stage (setStagePublisher()), or null when it has none or it no longer exists.
 * @param[in] stageId Stage identifier.
 */
ISAACSIM_PHYSICS_MANAGER_API std::shared_ptr<StagePublisher> getStagePublisher(int64_t stageId);

/**
 * @brief Applies the engine writes that contexts filed during a run (the run's usd::ovstage::details::RunCommands) to
 * the engine, for the physics participant bound to the run's journal.
 * @details The bound participant calls beforeStep() on its own thread at every activation, before the engine steps:
 * at time zero, in steps without output and after a resume. The activation holds the run's exclusive use, so nothing
 * is filed meanwhile. Unlike a StagePublisher, it is called for every engine, whether or not it computes the physics
 * output names. An applier must not wait for the stage's run, its leases or another participant, and must not fail
 * the participant: the participant ignores anything it throws.
 */
class StageInputApplier
{
public:
    virtual ~StageInputApplier() = default;

    /**
     * @brief Applies the commands filed since the participant's last step, in filing order.
     * @param[in] participant Identity of the participant, which the journal is bound to.
     * @param[in] journal The run's journal.
     * @param[in] activation Ordinals and time of the step about to run.
     */
    virtual void beforeStep(const void* participant,
                            usd::ovstage::details::RunCommands& journal,
                            const common::ovstage::NativeActivation& activation) = 0;
};

/** @brief Creates the applier of a stage's filed engine writes, or returns null for none. */
using StageInputApplierFactory = std::function<std::shared_ptr<StageInputApplier>(int64_t stageId)>;

/**
 * @brief Sets the factory that creates the appliers of physics participants bound to a run's journal in this process.
 * @details A participant asks for its applier when it binds, and again at each activation until it has one, so a
 * factory set after physics bound is used from the next activation. Without a factory, nothing applies filed writes;
 * contexts file them only through a library that sets one.
 * @param[in] factory The factory, or an empty function to remove it.
 */
ISAACSIM_PHYSICS_MANAGER_API void setStageInputApplierFactory(StageInputApplierFactory factory);

/**
 * @brief Creates the applier of a stage's filed engine writes with the factory set by setStageInputApplierFactory().
 * @param[in] stageId Stage identifier.
 * @return The applier, or null without a factory or when it creates none.
 */
ISAACSIM_PHYSICS_MANAGER_API std::shared_ptr<StageInputApplier> makeStageInputApplier(int64_t stageId);

} // namespace details
/// @endcond

} // namespace manager
} // namespace physics
} // namespace isaacsim
