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
#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/physics/manager/PhysicsEvent.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/physics/registration/EngineExecution.hpp>
#include <isaacsim/physics/registration/Physics.hpp>
#include <isaacsim/physics/registration/simulator/Simulator.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace
{
namespace manager = isaacsim::physics::manager;
namespace registration = isaacsim::physics::registration;
namespace interfaces = isaacsim::common::interfaces;
using isaacsim::common::ovstage::NativeActivation;
using isaacsim::common::ovstage::NativeInitialization;
using isaacsim::common::ovstage::NativeOutputWrites;
using isaacsim::common::ovstage::NativeStage;

interfaces::Unexpected failure(interfaces::StatusCode code, const char* message)
{
    return interfaces::Unexpected(interfaces::Status{ code, message, {} });
}

/** @brief Registered engine whose execution records calls and fails on request. */
class Engine
{
public:
    class Execution final : public registration::EngineExecution
    {
    public:
        explicit Execution(Engine& owner) : m_owner(owner)
        {
        }

        interfaces::Result<void> setHierarchyComputationModel(registration::HierarchyComputationModel model) override
        {
            if (!m_owner.acceptsHierarchyModel)
            {
                return registration::EngineExecution::setHierarchyComputationModel(model);
            }
            CHECK(m_owner.initializations == 0);
            CHECK(m_owner.borrowed == nullptr);
            m_owner.hierarchyModels.push_back(model);
            return {};
        }

        interfaces::Result<void> setPublishTransforms(bool enabled) override
        {
            if (!m_owner.acceptsPublishTransforms)
            {
                return registration::EngineExecution::setPublishTransforms(enabled);
            }
            CHECK(m_owner.initializations == 0);
            CHECK(m_owner.borrowed == nullptr);
            m_owner.publishTransforms.push_back(enabled);
            return {};
        }

        bool lastOutputWroteWithoutRangeHistory() const noexcept override
        {
            return m_owner.unrecorded;
        }

        bool producesPhysicsOutputs() const noexcept override
        {
            return m_owner.producesOutputs;
        }

        NativeOutputWrites lastOutputWrites() const noexcept override
        {
            ++m_owner.reports;
            return m_owner.writes;
        }

        interfaces::Result<void> initialize(const NativeInitialization& initialization) override
        {
            if (m_owner.borrowed)
            {
                return failure(interfaces::StatusCode::ePreconditionFailed, "Already attached");
            }
            if (m_owner.initializeFails)
            {
                // The engine attached before failing, so it still owes close().
                m_owner.borrowed = initialization.stage.stage;
                m_owned = true;
                return failure(interfaces::StatusCode::eInternalError, "Attach failed");
            }
            ++m_owner.initializations;
            m_owner.borrowed = initialization.stage.stage;
            m_owner.initialization = initialization;
            m_owned = true;
            return {};
        }

        interfaces::Result<bool> execute(const NativeActivation& activation) override
        {
            m_owner.inputs.emplace_back(activation.inputStartOrdinal, activation.inputOrdinal);
            m_owner.stepGenerations.push_back(manager::details::engineGeneration());
            if (activation.elapsed.count())
            {
                m_owner.steps.push_back(activation.elapsed.count());
                if (m_owner.stepThrows)
                {
                    throw std::runtime_error("solver failure");
                }
            }
            m_owner.publications.emplace_back(activation.inputOrdinal, activation.outputOrdinal);
            if (m_owner.publishFails)
            {
                return failure(interfaces::StatusCode::eInternalError, "Publication failed");
            }
            return m_owner.writesOutput;
        }

        interfaces::Result<void> close() override
        {
            ++m_owner.closeCalls;
            if (!m_owned)
            {
                return {};
            }
            ++m_owner.closes;
            if (m_owner.closeFails)
            {
                return failure(interfaces::StatusCode::eInternalError, "Close failed");
            }
            m_owner.borrowed = nullptr;
            m_owned = false;
            return {};
        }

    private:
        Engine& m_owner;
        bool m_owned = false;
    };

    explicit Engine(const std::string& name)
    {
        registration::SimulationBackend simulation;
        simulation.executionFactory = [this]() -> interfaces::Result<std::shared_ptr<registration::EngineExecution>>
        {
            ++executionCreations;
            return std::shared_ptr<registration::EngineExecution>(std::make_shared<Execution>(*this));
        };
        id = registration::registerSimulation(simulation, name);
        registration::activateSimulation(id);
    }

    ~Engine()
    {
        registration::unregisterSimulation(id);
    }

    registration::SimulationId id;
    void* borrowed = nullptr;
    NativeInitialization initialization{};
    int initializations = 0;
    int executionCreations = 0;
    int closes = 0;
    int closeCalls = 0;
    bool acceptsHierarchyModel = false;
    bool acceptsPublishTransforms = false;
    bool closeFails = false;
    bool initializeFails = false;
    bool publishFails = false;
    bool writesOutput = true;
    // Whether the engine computes the physics output names, as PhysX does.
    bool producesOutputs = false;
    // Whether outputs report writing without range history, as an engine that updates population does.
    bool unrecorded = false;
    NativeOutputWrites writes = NativeOutputWrites::eExistingValues;
    mutable int reports = 0;
    bool stepThrows = false;
    std::vector<int64_t> steps;
    std::vector<std::pair<uint64_t, uint64_t>> publications;
    std::vector<std::pair<uint64_t, uint64_t>> inputs;
    std::vector<registration::HierarchyComputationModel> hierarchyModels;
    std::vector<bool> publishTransforms;
    /** @brief The engine generation at each step. */
    std::vector<uint64_t> stepGenerations;
};

/** @brief Stage publisher that records the participant's calls, with the engine generation at each, and fails on
 * request. */
class Publisher final : public manager::details::StagePublisher
{
public:
    struct Call
    {
        std::string kind;
        const void* participant = nullptr;
        uint64_t ordinal = 0;
        bool publishesOutput = false;
        uint64_t generation = 0;
    };

    interfaces::Result<void> afterInitialize(const void* participant, const NativeInitialization& initialization) override
    {
        calls.push_back(
            { "initialize", participant, initialization.outputOrdinal, true, manager::details::engineGeneration() });
        if (fails)
        {
            return failure(interfaces::StatusCode::eInternalError, "Publication failed");
        }
        return {};
    }

    interfaces::Result<bool> afterStep(const void* participant, const NativeActivation& activation) override
    {
        calls.push_back({ "step", participant, activation.outputOrdinal, activation.publishesOutput,
                          manager::details::engineGeneration() });
        if (fails)
        {
            return failure(interfaces::StatusCode::eInternalError, "Publication failed");
        }
        return writes;
    }

    void detach(const void* participant) override
    {
        calls.push_back({ "detach", participant, 0, false, manager::details::engineGeneration() });
    }

    std::vector<Call> calls;
    bool writes = false;
    bool fails = false;
};

NativeActivation activation(uint64_t start, uint64_t input, interfaces::Timestamp time, int64_t elapsed)
{
    return NativeActivation{ start, input, input + 1, time, interfaces::Duration{ elapsed } };
}

int g_stage = 0;

NativeInitialization initialization(uint64_t input = 1, int64_t stageId = 42)
{
    return NativeInitialization{ NativeStage{ &g_stage, stageId }, input, input + 1 };
}

/** @brief Applier that drains the journal before each step and records what it applied. */
class RecordingApplier final : public manager::details::StageInputApplier
{
public:
    void beforeStep(const void* participant,
                    isaacsim::usd::ovstage::details::RunCommands& journal,
                    const NativeActivation& /*activation*/) override
    {
        for (const auto& command : journal.drain(participant))
        {
            applied.push_back(command.name);
            generations.push_back(manager::details::engineGeneration());
        }
    }

    std::vector<std::string> applied;
    /** @brief The engine generation when each command was applied. */
    std::vector<uint64_t> generations;
};

/** @brief Installs a factory of recording appliers for the scope, and removes it after. */
struct ApplierScope
{
    ApplierScope()
    {
        manager::details::setStageInputApplierFactory(
            [this](int64_t stageId)
            {
                stages.push_back(stageId);
                return applier;
            });
    }
    ~ApplierScope()
    {
        manager::details::setStageInputApplierFactory({});
    }
    ApplierScope(const ApplierScope&) = delete;
    ApplierScope& operator=(const ApplierScope&) = delete;

    std::shared_ptr<RecordingApplier> applier = std::make_shared<RecordingApplier>();
    std::vector<int64_t> stages;
};

/** @brief A run access that serves a run's journal (usd::ovstage::IRunAccess::runCommands()). */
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
    std::shared_ptr<isaacsim::usd::ovstage::details::RunCommands> runCommands() const override
    {
        return journal;
    }

    std::shared_ptr<isaacsim::usd::ovstage::details::RunCommands> journal;
};

/** @brief A stage whose registered run access serves a run's journal for the scope. */
struct JournalScope
{
    JournalScope() : stage(isaacsim::usd::ovstage::createStage())
    {
        auto created = isaacsim::usd::ovstage::WorldState::create(stage);
        REQUIRE(created);
        state = std::move(created.getValue());
        access->journal = journal;
        auto registered = isaacsim::usd::ovstage::registerRunAccess(*state, access, nullptr);
        REQUIRE(registered);
        registration = std::move(registered.getValue());
    }
    ~JournalScope()
    {
        registration.reset();
        state.reset();
        isaacsim::usd::ovstage::closeStage(stage);
    }
    JournalScope(const JournalScope&) = delete;
    JournalScope& operator=(const JournalScope&) = delete;

    /** @brief Files a command for the journal's binding. */
    isaacsim::usd::ovstage::details::RunCommandAppend file(const std::string& name) const
    {
        isaacsim::usd::ovstage::details::RunCommand command;
        command.payload = std::make_shared<int>(0);
        command.name = name;
        std::shared_ptr<void> released;
        return journal->tryAppend(command, journal->binding().generation, released);
    }

    int64_t stage;
    std::shared_ptr<isaacsim::usd::ovstage::details::RunCommands> journal =
        std::make_shared<isaacsim::usd::ovstage::details::RunCommands>();
    std::shared_ptr<JournalRunAccess> access = std::make_shared<JournalRunAccess>();
    std::unique_ptr<isaacsim::usd::ovstage::WorldState> state;
    isaacsim::usd::ovstage::RunAccessRegistration registration;
};

} // namespace

TEST_SUITE("Physics participant")
{
    TEST_CASE("creates a configured execution without looking up a registered name")
    {
        class Config final : public registration::EngineConfig
        {
        public:
            explicit Config(Engine& engine) : m_engine(engine)
            {
            }

            interfaces::Result<std::shared_ptr<registration::EngineExecution>> createExecution(const std::string& name) override
            {
                ++creations;
                CHECK(name == "configured-backend");
                return std::shared_ptr<registration::EngineExecution>(std::make_shared<Engine::Execution>(m_engine));
            }

            int creations = 0;

        private:
            Engine& m_engine;
        };

        Engine engine("ConfiguredParticipantEngine");
        engine.acceptsHierarchyModel = true;
        manager::PhysicsConfig config;
        config.engine = "configured-backend";
        auto settings = std::make_shared<Config>(engine);
        config.engineConfig = settings;
        config.hierarchyComputationModel = registration::HierarchyComputationModel::eGpu;
        config.rate = { 0, 1 };
        CHECK_FALSE(manager::makePhysics(config));
        CHECK(settings->creations == 0);
        config.rate = { 60, 1 };
        auto created = manager::makePhysics(config);
        REQUIRE(created);
        CHECK(settings->creations == 1);
        auto physics = created.getValue();
        // The configured engine name selects the population a host applies to the stage before initialization.
        CHECK(physics->getStagePopulation() == "configured-backend");
        REQUIRE(physics->initializeNative(initialization()));
        // The execution does not report the registration it uses, so the participant names no engine of the stage.
        CHECK(manager::details::participantEngines(42).empty());
        CHECK(engine.hierarchyModels ==
              std::vector<registration::HierarchyComputationModel>{ registration::HierarchyComputationModel::eGpu });
        engine.closeFails = true;
        CHECK_FALSE(physics->close());
        CHECK(engine.borrowed == &g_stage);
        engine.closeFails = false;
        REQUIRE(physics->close());
        CHECK(engine.borrowed == nullptr);
        CHECK_FALSE(physics->initializeNative(initialization()));
        REQUIRE(physics->close());
        CHECK(engine.closes == 2);
    }

    TEST_CASE("names no engine for a configured execution, even one named as a registered engine is")
    {
        class Config final : public registration::EngineConfig
        {
        public:
            explicit Config(Engine& engine) : m_engine(engine)
            {
            }

            interfaces::Result<std::shared_ptr<registration::EngineExecution>> createExecution(const std::string&) override
            {
                return std::shared_ptr<registration::EngineExecution>(std::make_shared<Engine::Execution>(m_engine));
            }

        private:
            Engine& m_engine;
        };

        // The configured name matches this registration but for case; the execution still reports none it uses.
        Engine engine("CaseMatchedConfiguredEngine");
        manager::PhysicsConfig config;
        config.engine = "casematchedconfiguredengine";
        config.engineConfig = std::make_shared<Config>(engine);
        auto physics = manager::makePhysics(config).getValue();
        REQUIRE(physics->initializeNative(initialization(1, 4444)));
        CHECK(manager::details::participantEngines(4444).empty());
        REQUIRE(physics->close());
    }

    TEST_CASE("releases a configured execution that was never initialized")
    {
        /** @brief Execution that owns its backend from creation and counts releases. */
        class OwnedExecution final : public registration::EngineExecution
        {
        public:
            explicit OwnedExecution(int& closes, bool& closeFails) : m_closes(closes), m_closeFails(closeFails)
            {
            }

            interfaces::Result<void> initialize(const NativeInitialization&) override
            {
                return {};
            }

            interfaces::Result<bool> execute(const NativeActivation&) override
            {
                return true;
            }

            interfaces::Result<void> close() override
            {
                ++m_closes;
                if (m_closeFails)
                {
                    return failure(interfaces::StatusCode::eInternalError, "Close failed");
                }
                return {};
            }

        private:
            int& m_closes;
            bool& m_closeFails;
        };

        class Config final : public registration::EngineConfig
        {
        public:
            interfaces::Result<std::shared_ptr<registration::EngineExecution>> createExecution(const std::string&) override
            {
                return std::shared_ptr<registration::EngineExecution>(
                    std::make_shared<OwnedExecution>(closes, closeFails));
            }

            int closes = 0;
            bool closeFails = false;
        };

        auto& physicsManager = manager::PhysicsManager::getInstance();
        int invalidations = 0;
        const size_t callback =
            physicsManager.registerCallback([&invalidations](manager::SimulationEventPayload) { ++invalidations; },
                                            manager::PhysicsEvent::ePhysicsInvalidated);
        REQUIRE(callback != 0);

        manager::PhysicsConfig config;
        config.engine = "configured-backend";
        auto settings = std::make_shared<Config>();
        config.engineConfig = settings;

        SUBCASE("destruction releases the backend")
        {
            REQUIRE(manager::makePhysics(config));
            CHECK(settings->closes == 1);
        }
        SUBCASE("destruction reports a failed release without retrying")
        {
            settings->closeFails = true;
            REQUIRE(manager::makePhysics(config));
            CHECK(settings->closes == 1);
        }
        SUBCASE("close releases the backend once and prevents initialization")
        {
            auto created = manager::makePhysics(config);
            REQUIRE(created);
            auto physics = created.getValue();
            settings->closeFails = true;
            CHECK_FALSE(physics->close());
            settings->closeFails = false;
            REQUIRE(physics->close());
            CHECK(settings->closes == 2);
            auto initialized = physics->initializeNative(initialization());
            REQUIRE_FALSE(initialized);
            CHECK(initialized.getError().code == interfaces::StatusCode::ePreconditionFailed);
            REQUIRE(physics->close());
            physics.reset();
            CHECK(settings->closes == 2);
        }
        // The participant never attached, so entity views have nothing stale to drop.
        CHECK(invalidations == 0);
        CHECK(physicsManager.deregisterCallback(callback));
    }

    TEST_CASE("records that its stage's physics output names are computed only while its engine is attached")
    {
        namespace ovstage = isaacsim::usd::ovstage;
        Engine engine("PhysicsOutputsParticipantEngine");
        const int64_t stageId = 5151;
        const auto make = [] { return manager::makePhysics({ "PhysicsOutputsParticipantEngine", { 60, 1 } }); };
        SUBCASE("an engine that computes none never sets it")
        {
            auto physics = make().getValue();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
            REQUIRE(physics->close());
        }
        SUBCASE("close clears it, also when the engine fails to close")
        {
            engine.producesOutputs = true;
            auto physics = make().getValue();
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            CHECK(ovstage::details::hasPhysicsOutputs(stageId));
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(42));
            engine.closeFails = true;
            CHECK_FALSE(physics->close());
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
            engine.closeFails = false;
            REQUIRE(physics->close());
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
        }
        SUBCASE("destruction without close clears it")
        {
            engine.producesOutputs = true;
            auto physics = make().getValue();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            CHECK(ovstage::details::hasPhysicsOutputs(stageId));
            physics.reset();
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
        }
        SUBCASE("a failed initialization never sets it")
        {
            engine.producesOutputs = true;
            engine.initializeFails = true;
            auto physics = make().getValue();
            CHECK_FALSE(physics->initializeNative(initialization(1, stageId)));
            CHECK_FALSE(ovstage::details::hasPhysicsOutputs(stageId));
            engine.initializeFails = false;
            REQUIRE(physics->close());
        }
    }

    TEST_CASE("calls its stage's publisher after its engine attaches and steps, and raises the engine generation")
    {
        Engine engine("PublisherParticipantEngine");
        engine.writesOutput = false;
        const int64_t stageId = 5252;
        auto publisher = std::make_shared<Publisher>();
        manager::details::setStagePublisher(stageId, publisher);
        CHECK_UNARY(manager::details::getStagePublisher(stageId).get() == publisher.get());
        CHECK_FALSE(static_cast<bool>(manager::details::getStagePublisher(stageId + 2)));
        const auto make = [] { return manager::makePhysics({ "PublisherParticipantEngine", { 60, 1 } }).getValue(); };
        SUBCASE("an engine that computes no physics output names never calls it")
        {
            auto physics = make();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            CHECK_FALSE(physics->executeNative(activation(3, 2, 0, 0)).getValue());
            REQUIRE(physics->close());
            CHECK(publisher->calls.empty());
        }
        SUBCASE("each call follows the engine's, which the generation changed before")
        {
            engine.producesOutputs = true;
            auto physics = make();
            const auto beforeInitialization = manager::details::engineGeneration();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            REQUIRE_EQ(publisher->calls.size(), 1);
            const auto participant = publisher->calls[0].participant;
            CHECK_NE(participant, nullptr);
            CHECK_EQ(publisher->calls[0].kind, "initialize");
            CHECK_EQ(publisher->calls[0].ordinal, 2);
            CHECK_GT(publisher->calls[0].generation, beforeInitialization);

            // A step reports output when the publisher wrote, though the engine did not.
            publisher->writes = true;
            CHECK(physics->executeNative(activation(3, 2, 0, 0)).getValue());
            REQUIRE_EQ(publisher->calls.size(), 2);
            CHECK_EQ(publisher->calls[1].kind, "step");
            CHECK_EQ(publisher->calls[1].participant, participant);
            CHECK_EQ(publisher->calls[1].ordinal, 3);
            CHECK_GT(engine.stepGenerations.at(0), publisher->calls[0].generation);
            CHECK_EQ(publisher->calls[1].generation, engine.stepGenerations.at(0));

            // A step without a scheduled output still calls it, and still raises the generation.
            auto skipped = activation(5, 4, 16'666'667, 16'666'667);
            skipped.publishesOutput = false;
            publisher->writes = false;
            CHECK_FALSE(physics->executeNative(skipped).getValue());
            REQUIRE_EQ(publisher->calls.size(), 3);
            CHECK_FALSE(publisher->calls[2].publishesOutput);
            CHECK_GT(engine.stepGenerations.at(1), publisher->calls[1].generation);

            // Close raises the generation and detaches, also when the engine fails to close, and only once.
            engine.closeFails = true;
            CHECK_FALSE(physics->close());
            REQUIRE_EQ(publisher->calls.size(), 4);
            CHECK_EQ(publisher->calls[3].kind, "detach");
            CHECK_EQ(publisher->calls[3].participant, participant);
            CHECK_GT(publisher->calls[3].generation, publisher->calls[2].generation);
            engine.closeFails = false;
            REQUIRE(physics->close());
            CHECK_EQ(publisher->calls.size(), 4);
        }
        SUBCASE("destruction without close detaches")
        {
            engine.producesOutputs = true;
            auto physics = make();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            physics.reset();
            REQUIRE_EQ(publisher->calls.size(), 2);
            CHECK_EQ(publisher->calls[1].kind, "detach");
            CHECK_EQ(publisher->calls[1].participant, publisher->calls[0].participant);
        }
        SUBCASE("a publication failure is the participant's, and kept")
        {
            engine.producesOutputs = true;
            auto physics = make();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            publisher->fails = true;
            const auto failed = physics->executeNative(activation(3, 2, 0, 0));
            REQUIRE_FALSE(failed);
            publisher->fails = false;
            const auto kept = physics->executeNative(activation(4, 3, 16'666'667, 16'666'667));
            REQUIRE_FALSE(kept);
            CHECK_EQ(kept.getError().message, failed.getError().message);
            REQUIRE(physics->close());
        }
        SUBCASE("an initial publication failure fails initialization, and is kept")
        {
            engine.producesOutputs = true;
            publisher->fails = true;
            auto physics = make();
            const auto failed = physics->initializeNative(initialization(1, stageId));
            REQUIRE_FALSE(failed);
            CHECK_EQ(failed.getError().message, "Publication failed");
            CHECK_FALSE(physics->executeNative(activation(3, 2, 0, 0)));
            REQUIRE(physics->close());
        }
        SUBCASE("a publisher that no longer exists is not called, and one of another stage is not")
        {
            engine.producesOutputs = true;
            auto other = std::make_shared<Publisher>();
            manager::details::setStagePublisher(stageId + 1, other);
            const std::weak_ptr<Publisher> released = publisher;
            publisher.reset();
            auto physics = make();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            CHECK(released.expired());
            CHECK(other->calls.empty());
            REQUIRE(physics->close());
            CHECK_FALSE(static_cast<bool>(manager::details::getStagePublisher(stageId)));
            manager::details::setStagePublisher(stageId + 1, {});
            CHECK_FALSE(static_cast<bool>(manager::details::getStagePublisher(stageId + 1)));
        }
        manager::details::setStagePublisher(stageId, {});
    }

    TEST_CASE("selects one engine and follows the host's times and ordinals")
    {
        Engine selected("SelectedParticipantEngine"), unrelated("UnrelatedParticipantEngine");
        auto created = manager::makePhysics({ "selectedparticipantengine", { 120, 2 } });
        REQUIRE(created);
        auto physics = created.getValue();
        CHECK(physics->getRate().numerator == 60);
        CHECK(physics->getRate().denominator == 1);
        CHECK(physics->getNextActivationTime().getValue() == 0);
        REQUIRE(physics->initializeNative(initialization()));
        CHECK(selected.borrowed == &g_stage);
        CHECK(selected.initialization.stage.stageId == 42);
        CHECK(selected.initialization.outputOrdinal == 2);
        REQUIRE(physics->executeNative(activation(3, 2, 0, 0)));
        CHECK(selected.steps.empty());
        // The 60 Hz cadence rounds each step time to the nearest nanosecond.
        CHECK(physics->getNextActivationTime().getValue() == 16'666'667);
        REQUIRE(physics->executeNative(activation(4, 16, 16'666'667, 16'666'667)));
        CHECK(physics->getNextActivationTime().getValue() == 33'333'333);
        REQUIRE(physics->executeNative(activation(18, 999, 33'333'333, 16'666'666)));
        CHECK(manager::PhysicsManager::getInstance().getDataTimestamp("SelectedParticipantEngine") == 33'333'333);
        CHECK(selected.steps == std::vector<int64_t>{ 16'666'667, 16'666'666 });
        CHECK(selected.publications == std::vector<std::pair<uint64_t, uint64_t>>{ { 2, 3 }, { 16, 17 }, { 999, 1000 } });
        CHECK(selected.inputs == std::vector<std::pair<uint64_t, uint64_t>>{ { 3, 2 }, { 4, 16 }, { 18, 999 } });
        CHECK(unrelated.initializations == 0);
        REQUIRE(physics->close());
        REQUIRE(physics->close());
        CHECK(selected.closes == 1);
        CHECK(selected.borrowed == nullptr);
    }

    TEST_CASE("reports the data time only while a participant is attached")
    {
        auto& physicsManager = manager::PhysicsManager::getInstance();
        Engine engine("DataTimeParticipantEngine");
        physicsManager.setup(1.0f / 60.0f);
        const auto standalone = physicsManager.getDataTimestamp("DataTimeParticipantEngine");
        CHECK(standalone == 0);
        const auto run = [&](interfaces::Timestamp last)
        {
            auto physics = manager::makePhysics({ "DataTimeParticipantEngine", {} }).getValue();
            REQUIRE(physics->initializeNative(initialization()));
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == 0);
            REQUIRE(physics->executeNative(activation(3, 2, 0, 0)));
            REQUIRE(physics->executeNative(activation(4, 3, last, last)));
            CHECK(physicsManager.getDataTimestamp("datatimeparticipantengine") == last);
            return physics;
        };

        SUBCASE("a successful close clears it, and a second activation reports its own times")
        {
            auto first = run(10);
            REQUIRE(first->close());
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == standalone);
            auto second = run(20);
            REQUIRE(second->close());
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == standalone);
        }
        SUBCASE("a failed close keeps it while the engine stays attached, and destruction clears it")
        {
            auto physics = run(10);
            engine.closeFails = true;
            REQUIRE_FALSE(physics->close());
            CHECK(engine.borrowed == &g_stage);
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == 10);
            physics.reset();
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == standalone);
            engine.closeFails = false;
        }
        SUBCASE("releasing a replaced participant keeps the time of the one that took over")
        {
            auto replaced = run(10);
            engine.borrowed = nullptr;
            auto current = run(30);
            replaced.reset();
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == 30);
            REQUIRE(current->close());
            CHECK(physicsManager.getDataTimestamp("DataTimeParticipantEngine") == standalone);
        }
    }

    TEST_CASE("reports the standalone data time from the step count")
    {
        registration::SimulationBackend backend;
        backend.simulationFunctions.initialize = [](void*, const char*) { return true; };
        backend.simulationFunctions.close = [] { return true; };
        backend.simulationFunctions.simulate = [](float, float) {};
        const auto id = registration::registerSimulation(backend, "StandaloneDataTimeEngine");
        registration::activateSimulation(id);
        auto& physicsManager = manager::PhysicsManager::getInstance();
        constexpr float kStep = 1.0f / 60.0f;
        physicsManager.setup(kStep);
        REQUIRE(physicsManager.initialize(nullptr, 0));
        // 100 s of 1/60 s steps. Summing the float step 6000 times is about 6.9 ms off; the step count times the
        // float step is about 5.2 us off, from rounding 1/60 to a float once.
        constexpr int kSteps = 6000;
        constexpr int64_t kNominal = 100'000'000'000;
        constexpr int64_t kTolerance = 10'000;
        CHECK(physicsManager.step(kSteps) == kSteps);
        CHECK(std::llabs(physicsManager.getDataTimestamp("StandaloneDataTimeEngine") - kNominal) <= kTolerance);
        // Each call that resets the step count resets the time with it.
        SUBCASE("invalidate() resets it")
        {
            CHECK(physicsManager.invalidate());
            CHECK(physicsManager.getDataTimestamp("StandaloneDataTimeEngine") == 0);
        }
        SUBCASE("setup() resets it")
        {
            physicsManager.setup(kStep);
            CHECK(physicsManager.getDataTimestamp("StandaloneDataTimeEngine") == 0);
        }
        SUBCASE("initialize() resets it")
        {
            REQUIRE(physicsManager.initialize(nullptr, 0));
            CHECK(physicsManager.getDataTimestamp("StandaloneDataTimeEngine") == 0);
        }
        CHECK(physicsManager.invalidate());
        registration::unregisterSimulation(id);
    }

    TEST_CASE("reports the simulated time from the step count")
    {
        // The current time that each step passes the engine, which is the time before that step.
        std::vector<float> currentTimes;
        registration::SimulationBackend backend;
        backend.simulationFunctions.initialize = [](void*, const char*) { return true; };
        backend.simulationFunctions.close = [] { return true; };
        backend.simulationFunctions.simulate = [&currentTimes](float, float currentTime)
        { currentTimes.push_back(currentTime); };
        const auto id = registration::registerSimulation(backend, "SimulatedTimeEngine");
        registration::activateSimulation(id);
        auto& physicsManager = manager::PhysicsManager::getInstance();
        constexpr float kStep = 1.0f / 60.0f;
        physicsManager.setup(kStep);
        REQUIRE(physicsManager.initialize(nullptr, 0));
        // 100 s of 1/60 s steps. Summing the float step 6000 times is about 6.9 ms off, a relative error of 7e-5;
        // the step count times the float step rounds to within a float's precision of 100 s.
        constexpr int kSteps = 6000;
        CHECK(physicsManager.step(kSteps) == kSteps);
        CHECK(physicsManager.getSimulatedTime() == doctest::Approx(100.0).epsilon(1e-6));
        REQUIRE(currentTimes.size() == kSteps);
        CHECK(currentTimes.front() == 0.0f);
        CHECK(currentTimes.back() == doctest::Approx(100.0 - 1.0 / 60.0).epsilon(1e-6));
        CHECK(physicsManager.invalidate());
        CHECK(physicsManager.getSimulatedTime() == 0.0f);
        registration::unregisterSimulation(id);
    }

    TEST_CASE("reports written output separately from an empty step")
    {
        Engine engine("PublicationParticipantEngine");
        auto physics = manager::makePhysics({ "PublicationParticipantEngine", {} }).getValue();
        REQUIRE(physics->initializeNative(initialization()));
        engine.writesOutput = false;
        CHECK_FALSE(physics->executeNative(activation(3, 2, 0, 0)).getValue());
        engine.writesOutput = true;
        CHECK(physics->executeNative(activation(4, 3, 10, 10)).getValue());
        REQUIRE(physics->close());
    }

    TEST_CASE("forwards the engine's report of output written without range history")
    {
        Engine engine("UnrecordedParticipantEngine");
        auto physics = manager::makePhysics({ "UnrecordedParticipantEngine", {} }).getValue();
        REQUIRE(physics->initializeNative(initialization()));
        CHECK(physics->executeNative(activation(3, 2, 0, 0)).getValue());
        CHECK_FALSE(physics->lastOutputWroteWithoutRangeHistory());
        engine.unrecorded = true;
        CHECK(physics->executeNative(activation(4, 3, 10, 10)).getValue());
        CHECK(physics->lastOutputWroteWithoutRangeHistory());
        REQUIRE(physics->close());
    }

    TEST_CASE("forwards the engine's report of what its output wrote")
    {
        Engine engine("OutputWritesParticipantEngine");
        auto physics = manager::makePhysics({ "OutputWritesParticipantEngine", {} }).getValue();
        REQUIRE(physics->initializeNative(initialization()));
        // Nothing was collected yet.
        CHECK(physics->getCollectedOutputWrites() == NativeOutputWrites::eNone);
        uint64_t input = 2;
        interfaces::Timestamp time = 0;
        for (const auto writes :
             { NativeOutputWrites::eStructure, NativeOutputWrites::eNone, NativeOutputWrites::eWorldStateOnly,
               NativeOutputWrites::eContinuedTransformJournal, NativeOutputWrites::eExistingValues })
        {
            engine.writes = writes;
            CHECK(physics->executeNative(activation(input + 1, input, time, time ? 10 : 0)).getValue());
            CHECK(physics->lastOutputWrites() == writes);
            // The collected report is kept and read without asking the engine.
            const int reports = engine.reports;
            CHECK(physics->getCollectedOutputWrites() == writes);
            CHECK(engine.reports == reports);
            ++input;
            time += 10;
        }
        // The engine changes its report, but the participant keeps the one it collected.
        engine.writes = NativeOutputWrites::eStructure;
        REQUIRE(physics->close());
        CHECK(physics->getCollectedOutputWrites() == NativeOutputWrites::eExistingValues);
    }

    TEST_CASE("keeps hierarchy selection per participant and snapshots the configuration")
    {
        Engine cpu("CpuHierarchyParticipantEngine"), gpu("GpuHierarchyParticipantEngine");
        cpu.acceptsHierarchyModel = true;
        gpu.acceptsHierarchyModel = true;
        manager::PhysicsConfig config;
        CHECK(config.hierarchyComputationModel == registration::HierarchyComputationModel::eAuto);
        config.engine = "CpuHierarchyParticipantEngine";
        config.hierarchyComputationModel = registration::HierarchyComputationModel::eCpu;
        auto first = manager::makePhysics(config);
        REQUIRE(first);
        CHECK(first.getValue()->getStagePopulation() == "CpuHierarchyParticipantEngine");
        config.engine = "GpuHierarchyParticipantEngine";
        config.hierarchyComputationModel = registration::HierarchyComputationModel::eGpu;
        auto second = manager::makePhysics(config);
        REQUIRE(second);
        config.hierarchyComputationModel = registration::HierarchyComputationModel::eAuto;

        REQUIRE(first.getValue()->initializeNative(initialization()));
        REQUIRE(second.getValue()->initializeNative(initialization()));
        REQUIRE(first.getValue()->executeNative(activation(3, 2, 0, 0)));
        REQUIRE(first.getValue()->executeNative(activation(4, 3, 16'666'667, 16'666'667)));
        CHECK(cpu.hierarchyModels ==
              std::vector<registration::HierarchyComputationModel>{ registration::HierarchyComputationModel::eCpu });
        CHECK(gpu.hierarchyModels ==
              std::vector<registration::HierarchyComputationModel>{ registration::HierarchyComputationModel::eGpu });
        REQUIRE(first.getValue()->close());
        REQUIRE(second.getValue()->close());
    }

    TEST_CASE("rejects an unsupported explicit hierarchy request before attaching the engine")
    {
        Engine engine("UnsupportedHierarchyParticipantEngine");
        manager::PhysicsConfig config;
        config.engine = "UnsupportedHierarchyParticipantEngine";
        config.hierarchyComputationModel = registration::HierarchyComputationModel::eGpu;
        auto created = manager::makePhysics(config);
        REQUIRE(created);
        auto physics = created.getValue();
        const auto failed = physics->initializeNative(initialization());
        REQUIRE_FALSE(failed);
        CHECK(failed.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK(engine.initializations == 0);
        CHECK(engine.borrowed == nullptr);
        CHECK(physics->initializeNative(initialization()).getError().message == failed.getError().message);
        CHECK(physics->executeNative(activation(3, 2, 0, 0)).getError().message == failed.getError().message);
        REQUIRE(physics->close());
        CHECK(engine.closeCalls == 1);
    }

    TEST_CASE("passes the transform publication choice to the engine before attaching it")
    {
        Engine enabled("PublishingParticipantEngine"), disabled("SilentParticipantEngine");
        enabled.acceptsPublishTransforms = true;
        disabled.acceptsPublishTransforms = true;
        manager::PhysicsConfig config;
        CHECK(config.publishTransforms);
        config.engine = "PublishingParticipantEngine";
        auto first = manager::makePhysics(config);
        REQUIRE(first);
        config.engine = "SilentParticipantEngine";
        config.publishTransforms = false;
        auto second = manager::makePhysics(config);
        REQUIRE(second);
        // Each participant keeps its own copy of the choice.
        config.publishTransforms = true;

        REQUIRE(first.getValue()->initializeNative(initialization()));
        REQUIRE(second.getValue()->initializeNative(initialization()));
        CHECK(enabled.publishTransforms == std::vector<bool>{ true });
        CHECK(disabled.publishTransforms == std::vector<bool>{ false });
        REQUIRE(first.getValue()->close());
        REQUIRE(second.getValue()->close());
    }

    TEST_CASE("reports each step with a scheduled output as output when transform publication is off")
    {
        Engine silent("SilentStepParticipantEngine"), publishing("PublishingStepParticipantEngine");
        silent.acceptsPublishTransforms = true;
        publishing.acceptsPublishTransforms = true;
        silent.writesOutput = false;
        publishing.writesOutput = false;
        manager::PhysicsConfig config;
        config.engine = "SilentStepParticipantEngine";
        config.rate = { 60, 1 };
        config.publishTransforms = false;
        auto disabled = manager::makePhysics(config).getValue();
        config.engine = "PublishingStepParticipantEngine";
        config.publishTransforms = true;
        auto enabled = manager::makePhysics(config).getValue();
        REQUIRE(disabled->initializeNative(initialization()));
        REQUIRE(enabled->initializeNative(initialization()));

        // The engine writes nothing either way; only the participant without publication reports the step.
        CHECK(disabled->executeNative(activation(3, 2, 0, 0)).getValue());
        CHECK(disabled->executeNative(activation(4, 3, 16'666'667, 16'666'667)).getValue());
        CHECK(silent.publications.size() == 2);
        CHECK_FALSE(enabled->executeNative(activation(3, 2, 0, 0)).getValue());
        // A step between output-rate slots does not report output, even without publication.
        auto skipped = activation(5, 4, 33'333'333, 16'666'666);
        skipped.publishesOutput = false;
        const auto solved = silent.steps.size();
        CHECK_FALSE(disabled->executeNative(skipped).getValue());
        CHECK(silent.steps.size() == solved + 1);

        // An engine failure is reported, and kept for later steps.
        silent.stepThrows = true;
        const auto failed = disabled->executeNative(activation(6, 5, 50'000'000, 16'666'667));
        REQUIRE_FALSE(failed);
        silent.stepThrows = false;
        const auto kept = disabled->executeNative(activation(7, 6, 66'666'667, 16'666'667));
        REQUIRE_FALSE(kept);
        CHECK(kept.getError().message == failed.getError().message);
        REQUIRE(disabled->close());
        REQUIRE(enabled->close());
    }

    TEST_CASE("tells whether the participants attached to a stage publish transforms")
    {
        Engine silent("SilentStageParticipantEngine"), publishing("PublishingStageParticipantEngine");
        silent.acceptsPublishTransforms = true;
        publishing.acceptsPublishTransforms = true;
        CHECK(manager::details::publishesTransforms(42));
        manager::PhysicsConfig config;
        config.engine = "PublishingStageParticipantEngine";
        auto enabled = manager::makePhysics(config).getValue();
        REQUIRE(enabled->initializeNative(initialization()));
        CHECK(manager::details::publishesTransforms(42));
        config.engine = "SilentStageParticipantEngine";
        config.publishTransforms = false;
        auto disabled = manager::makePhysics(config).getValue();
        REQUIRE(disabled->initializeNative(initialization()));

        // One participant without publication is enough, through its steps, and only on its own stage.
        CHECK_FALSE(manager::details::publishesTransforms(42));
        CHECK(manager::details::publishesTransforms(7));
        REQUIRE(disabled->executeNative(activation(3, 2, 0, 0)));
        CHECK_FALSE(manager::details::publishesTransforms(42));
        REQUIRE(disabled->close());
        CHECK(manager::details::publishesTransforms(42));
        REQUIRE(enabled->close());
    }

    TEST_CASE("names the engines of the participants attached to each stage as registered, sorted and once each")
    {
        Engine alpha("AlphaNamedStageEngine"), beta("BetaNamedStageEngine");
        const auto attach = [](Engine& engine, const std::string& name, int64_t stageId)
        {
            manager::PhysicsConfig config;
            config.engine = name;
            auto physics = manager::makePhysics(config).getValue();
            // The test engine takes one stage at a time; each participant attaches as if the engine were its own.
            engine.borrowed = nullptr;
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            return physics;
        };
        CHECK(manager::details::participantEngines(4242).empty());
        // A participant names its engine in any case, and is reported by the name the engine registered; two of one
        // engine on a stage report it once.
        auto beta4242 = attach(beta, "betaNAMEDstageEngine", 4242);
        auto alpha4242 = attach(alpha, "AlphaNamedStageEngine", 4242);
        auto alphaAgain = attach(alpha, "ALPHANAMEDSTAGEENGINE", 4242);
        auto beta77 = attach(beta, "BetaNamedStageEngine", 77);
        const std::vector<std::string> both{ "AlphaNamedStageEngine", "BetaNamedStageEngine" };
        CHECK(manager::details::participantEngines(4242) == both);
        CHECK(manager::details::participantEngines(77) == std::vector<std::string>{ "BetaNamedStageEngine" });
        // A participant leaves its stage when it closes or, without a close, when it is destroyed.
        REQUIRE(beta4242->close());
        CHECK(manager::details::participantEngines(4242) == std::vector<std::string>{ "AlphaNamedStageEngine" });
        alpha4242.reset();
        CHECK(manager::details::participantEngines(4242) == std::vector<std::string>{ "AlphaNamedStageEngine" });
        alphaAgain.reset();
        CHECK(manager::details::participantEngines(4242).empty());
        CHECK(manager::details::participantEngines(77) == std::vector<std::string>{ "BetaNamedStageEngine" });
        REQUIRE(beta77->close());
        CHECK(manager::details::participantEngines(77).empty());
    }

    TEST_CASE("tells whether the active engine is that of a participant attached to a stage in this process")
    {
        class Config final : public registration::EngineConfig
        {
        public:
            explicit Config(Engine& engine) : m_engine(engine)
            {
            }

            interfaces::Result<std::shared_ptr<registration::EngineExecution>> createExecution(const std::string&) override
            {
                return std::shared_ptr<registration::EngineExecution>(std::make_shared<Engine::Execution>(m_engine));
            }

        private:
            Engine& m_engine;
        };

        Engine named("NamedInProcessEngine"), configured("ConfiguredInProcessEngine"), other("OtherInProcessEngine");
        auto& manager = manager::PhysicsManager::getInstance();
        REQUIRE(manager.switchPhysicsEngine("NamedInProcessEngine"));
        CHECK_FALSE(manager::details::simulatesInProcess(4545));
        // A participant of the active engine, named in another case, makes it simulate its stage, and only that one.
        manager::PhysicsConfig config;
        config.engine = "namedINPROCESSengine";
        auto physics = manager::makePhysics(config).getValue();
        REQUIRE(physics->initializeNative(initialization(1, 4545)));
        CHECK(manager::details::simulatesInProcess(4545));
        CHECK_FALSE(manager::details::simulatesInProcess(4646));
        // Another engine selected for the process is not the participant's.
        REQUIRE(manager.switchPhysicsEngine("OtherInProcessEngine"));
        CHECK_FALSE(manager::details::simulatesInProcess(4545));
        REQUIRE(manager.switchPhysicsEngine("NamedInProcessEngine"));
        REQUIRE(physics->close());
        CHECK_FALSE(manager::details::simulatesInProcess(4545));

        // A configured participant names no registration; its configured name does, in any case.
        manager::PhysicsConfig settings;
        settings.engine = "configuredinprocessengine";
        settings.engineConfig = std::make_shared<Config>(configured);
        auto owned = manager::makePhysics(settings).getValue();
        REQUIRE(owned->initializeNative(initialization(1, 4747)));
        CHECK_FALSE(manager::details::simulatesInProcess(4747));
        REQUIRE(manager.switchPhysicsEngine("ConfiguredInProcessEngine"));
        CHECK(manager::details::simulatesInProcess(4747));
        // With a participant on another stage, the records cannot tell which stage the configured engine simulates.
        named.borrowed = nullptr;
        config.engine = "NamedInProcessEngine";
        auto elsewhere = manager::makePhysics(config).getValue();
        REQUIRE(elsewhere->initializeNative(initialization(1, 4848)));
        CHECK_FALSE(manager::details::simulatesInProcess(4747));
        REQUIRE(elsewhere->close());
        CHECK(manager::details::simulatesInProcess(4747));
        // Several active engines are no single provider.
        registration::activateSimulation(other.id);
        CHECK_FALSE(manager::details::simulatesInProcess(4747));
        registration::deactivateSimulation(other.id);
        REQUIRE(owned->close());
        CHECK_FALSE(manager::details::simulatesInProcess(4747));

        // Participants of two engines on two stages, with both engines active: whichever the registry lists first,
        // neither stage is simulated by the single active engine.
        named.borrowed = nullptr;
        config.engine = "NamedInProcessEngine";
        auto first = manager::makePhysics(config).getValue();
        REQUIRE(first->initializeNative(initialization(1, 4949)));
        config.engine = "OtherInProcessEngine";
        auto second = manager::makePhysics(config).getValue();
        REQUIRE(second->initializeNative(initialization(1, 5050)));
        REQUIRE(manager.switchPhysicsEngine("NamedInProcessEngine"));
        CHECK(manager::details::simulatesInProcess(4949));
        registration::activateSimulation(other.id);
        CHECK_FALSE(manager::details::simulatesInProcess(4949));
        CHECK_FALSE(manager::details::simulatesInProcess(5050));
        REQUIRE(first->close());
        REQUIRE(second->close());
    }

    TEST_CASE("keeps the engine it was made with, though a registration of the same name in another case follows")
    {
        Engine engine("LaterCaseStageEngine");
        manager::PhysicsConfig config;
        config.engine = "latercasestageengine";
        auto physics = manager::makePhysics(config).getValue();
        const auto later = registration::registerSimulation(registration::SimulationBackend{}, "LATERCASESTAGEENGINE");
        REQUIRE(physics->initializeNative(initialization(1, 4343)));
        CHECK(manager::details::participantEngines(4343) == std::vector<std::string>{ "LaterCaseStageEngine" });
        REQUIRE(physics->close());
        registration::unregisterSimulation(later);
    }

    TEST_CASE("keeps the transform publication of each participant of one engine to its own stage")
    {
        auto& physicsManager = manager::PhysicsManager::getInstance();
        Engine engine("SharedStageParticipantEngine");
        engine.acceptsPublishTransforms = true;
        const auto attach = [&](bool publishes, int64_t stageId)
        {
            manager::PhysicsConfig config;
            config.engine = "SharedStageParticipantEngine";
            config.publishTransforms = publishes;
            auto physics = manager::makePhysics(config).getValue();
            // The test engine takes one stage at a time; each participant attaches as if the engine were its own.
            engine.borrowed = nullptr;
            engine.initializations = 0;
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            return physics;
        };

        SUBCASE("participants on two stages keep their own setting, whichever reported last")
        {
            auto silent = attach(false, 42);
            auto publishing = attach(true, 7);
            CHECK_FALSE(manager::details::publishesTransforms(42));
            CHECK(manager::details::publishesTransforms(7));
            REQUIRE(silent->executeNative(activation(3, 2, 0, 0)));
            REQUIRE(publishing->executeNative(activation(3, 2, 0, 0)));
            CHECK_FALSE(manager::details::publishesTransforms(42));
            CHECK(manager::details::publishesTransforms(7));
            REQUIRE(publishing->close());
            CHECK_FALSE(manager::details::publishesTransforms(42));
            REQUIRE(silent->close());
            CHECK(manager::details::publishesTransforms(42));
        }
        SUBCASE("destroying a participant without a successful close clears its stage")
        {
            auto silent = attach(false, 42);
            engine.closeFails = true;
            REQUIRE_FALSE(silent->close());
            CHECK_FALSE(manager::details::publishesTransforms(42));
            silent.reset();
            CHECK(manager::details::publishesTransforms(42));
            engine.closeFails = false;
        }
        SUBCASE("releasing a replaced participant keeps the setting and time of the one that took over")
        {
            auto silent = attach(false, 42);
            auto publishing = attach(true, 42);
            REQUIRE(publishing->executeNative(activation(3, 2, 0, 0)));
            REQUIRE(publishing->executeNative(activation(4, 3, 30, 30)));
            // Until it is released, the replaced participant still has publication off on the stage.
            CHECK_FALSE(manager::details::publishesTransforms(42));
            silent.reset();
            CHECK(manager::details::publishesTransforms(42));
            CHECK(physicsManager.getDataTimestamp("SharedStageParticipantEngine") == 30);
            auto replacing = attach(false, 42);
            publishing.reset();
            CHECK_FALSE(manager::details::publishesTransforms(42));
            CHECK(physicsManager.getDataTimestamp("SharedStageParticipantEngine") == 0);
            REQUIRE(replacing->close());
            CHECK(manager::details::publishesTransforms(42));
        }
    }

    TEST_CASE("keeps publishing by default on an engine without the publication hook")
    {
        Engine engine("DefaultPublicationParticipantEngine");
        auto physics = manager::makePhysics({ "DefaultPublicationParticipantEngine", {} }).getValue();
        REQUIRE(physics->initializeNative(initialization()));
        CHECK(engine.initializations == 1);
        REQUIRE(physics->close());
    }

    TEST_CASE("rejects disabled publication on an unsupporting engine before attaching it")
    {
        Engine engine("UnsupportedPublicationParticipantEngine");
        manager::PhysicsConfig config;
        config.engine = "UnsupportedPublicationParticipantEngine";
        config.publishTransforms = false;
        auto physics = manager::makePhysics(config).getValue();
        const auto failed = physics->initializeNative(initialization());
        REQUIRE_FALSE(failed);
        CHECK(failed.getError().code == interfaces::StatusCode::eNotSupported);
        CHECK(std::get<std::string>(failed.getError().details.at("engine")) == "UnsupportedPublicationParticipantEngine");
        CHECK(engine.initializations == 0);
        CHECK(engine.borrowed == nullptr);
        CHECK(physics->executeNative(activation(3, 2, 0, 0)).getError().message == failed.getError().message);
        REQUIRE(physics->close());
        CHECK(engine.closeCalls == 1);
    }

    TEST_CASE("rejects an invalid hierarchy enum before creating an execution")
    {
        Engine engine("InvalidHierarchyParticipantEngine");
        manager::PhysicsConfig config;
        config.engine = "InvalidHierarchyParticipantEngine";
        config.hierarchyComputationModel = static_cast<registration::HierarchyComputationModel>(-1);
        const auto created = manager::makePhysics(config);
        REQUIRE_FALSE(created);
        CHECK(created.getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(engine.executionCreations == 0);
        CHECK(engine.initializations == 0);
    }

    TEST_CASE("rejects invalid coordinates without calling the engine")
    {
        Engine engine("CoordinateParticipantEngine");
        auto physics = manager::makePhysics({ "CoordinateParticipantEngine", {} }).getValue();
        CHECK(physics->executeNative(activation(3, 2, 0, 0)).getError().code ==
              interfaces::StatusCode::ePreconditionFailed);
        CHECK(physics->initializeNative(NativeInitialization{ NativeStage{ &g_stage, 42 }, 2, 2 }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(physics->initializeNative(NativeInitialization{ NativeStage{}, 1, 2 }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
        CHECK(engine.initializations == 0);
        REQUIRE(physics->initializeNative(initialization()));
        CHECK(physics->initializeNative(initialization()).getError().code == interfaces::StatusCode::ePreconditionFailed);
        for (const auto& invalid : { NativeActivation{ 2, 1, 1, 0, interfaces::Duration{ 0 } },
                                     NativeActivation{ 2, 1, 2, 2, interfaces::Duration{ 2 } },
                                     NativeActivation{ 2, 1, 2, 0, interfaces::Duration{ -1 } } })
        {
            CHECK(physics->executeNative(invalid).getError().code == interfaces::StatusCode::eInvalidArgument);
        }
        CHECK(engine.publications.empty());
        REQUIRE(physics->executeNative(activation(3, 2, 0, 0)));
        // A later step must follow the previous one by exactly the elapsed time.
        CHECK(physics->executeNative(activation(4, 3, 5, 4)).getError().code == interfaces::StatusCode::eInvalidArgument);
        REQUIRE(physics->close());
    }

    TEST_CASE("keeps the first failure and retains the stage until close succeeds")
    {
        Engine engine("FailureParticipantEngine");
        auto physics = manager::makePhysics({ "FailureParticipantEngine", {} }).getValue();
        REQUIRE(physics->initializeNative(initialization()));
        REQUIRE(physics->executeNative(activation(3, 2, 0, 0)));
        std::string message;
        SUBCASE("solver exception")
        {
            engine.stepThrows = true;
            message = "Physics step threw: solver failure";
        }
        SUBCASE("publication rejection")
        {
            engine.publishFails = true;
            message = "Publication failed";
        }
        const auto failed = physics->executeNative(activation(4, 3, 10, 10));
        REQUIRE_FALSE(failed);
        CHECK(failed.getError().code == interfaces::StatusCode::eInternalError);
        CHECK(failed.getError().message == message);
        CHECK(std::get<std::string>(failed.getError().details.at("engine")) == "FailureParticipantEngine");
        const auto steps = engine.steps.size();
        CHECK(physics->executeNative(activation(4, 3, 10, 10)).getError().message == message);
        CHECK(engine.steps.size() == steps);
        engine.closeFails = true;
        // Close reports its own failure, so the owner can retry it.
        CHECK(physics->close().getError().message == "Close failed");
        CHECK(engine.borrowed == &g_stage);
        engine.closeFails = false;
        REQUIRE(physics->close());
        CHECK(engine.borrowed == nullptr);
    }

    TEST_CASE("offers only the native OVStage capability")
    {
        Engine engine("PlainHostParticipantEngine");
        auto physics = manager::makePhysics({ "PlainHostParticipantEngine", {} }).getValue();
        // Only the native capability is offered, so hosts without OVStage reject it at attachment.
        CHECK(dynamic_cast<interfaces::IViewParticipant*>(physics.get()) == nullptr);
        CHECK(dynamic_cast<isaacsim::common::ovstage::IOrdinalParticipant*>(physics.get()) != nullptr);
        REQUIRE(physics->close());
        CHECK(engine.closes == 0);
    }

    TEST_CASE("validates engine selection before attachment")
    {
        CHECK(manager::makePhysics({ "missing-participant-engine", {} }).getError().code ==
              interfaces::StatusCode::eNotFound);
        CHECK(manager::makePhysics({ "any", { 0, 1 } }).getError().code == interfaces::StatusCode::eInvalidArgument);
        CHECK(manager::makePhysics({ "", {} }).getError().code == interfaces::StatusCode::eInvalidArgument);
        {
            registration::SimulationBackend legacy;
            const auto id = registration::registerSimulation(legacy, "LegacyParticipantEngine");
            CHECK(manager::makePhysics({ "LegacyParticipantEngine", {} }).getError().code ==
                  interfaces::StatusCode::eNotSupported);
            registration::unregisterSimulation(id);
        }
        Engine engine("BorrowedParticipantEngine");
        int other = 0;
        engine.borrowed = &other;
        auto physics = manager::makePhysics({ "BorrowedParticipantEngine", {} }).getValue();
        CHECK(physics->initializeNative(initialization()).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(engine.initializations == 0);
        REQUIRE(physics->close());
        CHECK(engine.closes == 0);
    }

    TEST_CASE("keeps an initialization failure and can be initialized only once")
    {
        {
            Engine engine("InitializeFailureParticipantEngine");
            engine.initializeFails = true;
            auto physics = manager::makePhysics({ "InitializeFailureParticipantEngine", {} }).getValue();
            const auto failed = physics->initializeNative(initialization());
            REQUIRE_FALSE(failed);
            CHECK(failed.getError().message == "Attach failed");
            CHECK(physics->executeNative(activation(3, 2, 0, 0)).getError().message == "Attach failed");
            CHECK(physics->initializeNative(initialization()).getError().message == "Attach failed");
            // The engine attached before failing, so close() still releases it.
            REQUIRE(physics->close());
            CHECK(engine.closes == 1);
            CHECK(engine.borrowed == nullptr);
        }
        Engine engine("OnceParticipantEngine");
        auto physics = manager::makePhysics({ "OnceParticipantEngine", {} }).getValue();
        REQUIRE(physics->initializeNative(initialization()));
        REQUIRE(physics->close());
        CHECK(physics->initializeNative(initialization()).getError().code == interfaces::StatusCode::ePreconditionFailed);
        CHECK(engine.initializations == 1);
    }

    TEST_CASE("reports engine setup failures")
    {
        registration::SimulationBackend throwing;
        throwing.executionFactory = []() -> interfaces::Result<std::shared_ptr<registration::EngineExecution>>
        { throw std::runtime_error("factory exploded"); };
        const auto throwingId = registration::registerSimulation(throwing, "ThrowingParticipantEngine");
        const auto thrown = manager::makePhysics({ "ThrowingParticipantEngine", {} });
        CHECK(thrown.getError().code == interfaces::StatusCode::eInternalError);
        CHECK(thrown.getError().message == "Physics engine setup threw: factory exploded");
        registration::unregisterSimulation(throwingId);

        registration::SimulationBackend empty;
        empty.executionFactory = []() -> interfaces::Result<std::shared_ptr<registration::EngineExecution>>
        { return nullptr; };
        const auto emptyId = registration::registerSimulation(empty, "EmptyParticipantEngine");
        CHECK(manager::makePhysics({ "EmptyParticipantEngine", {} }).getError().code ==
              interfaces::StatusCode::eInternalError);
        registration::unregisterSimulation(emptyId);

        // Engine names compare case-insensitively, so these two make the name ambiguous.
        Engine first("DuplicateParticipantEngine"), second("duplicateparticipantengine");
        CHECK(manager::makePhysics({ "DuplicateParticipantEngine", {} }).getError().code ==
              interfaces::StatusCode::eInvalidArgument);
    }

    TEST_CASE("binds the run's journal at attach and applies its commands before the generation is raised for the step")
    {
        Engine engine("JournalParticipantEngine");
        bool publishes = true;
        // The hook runs at every step, whether the step publishes physics outputs or computes none.
        SUBCASE("an engine that computes no physics outputs")
        {
        }
        SUBCASE("an engine that publishes physics outputs")
        {
            engine.producesOutputs = true;
        }
        SUBCASE("a step outside the output schedule")
        {
            publishes = false;
            engine.writesOutput = false;
        }
        ApplierScope appliers;
        JournalScope run;
        const int64_t stageId = run.stage;
        auto physics = manager::makePhysics({ "JournalParticipantEngine", { 60, 1 } }).getValue();
        CHECK(run.file("early") == isaacsim::usd::ovstage::details::RunCommandAppend::eUnbound);
        REQUIRE(physics->initializeNative(initialization(1, stageId)));
        const auto binding = run.journal->binding();
        CHECK(binding.bound);
        CHECK_FALSE(binding.refused);
        CHECK(binding.simulationId == engine.id.id);
        CHECK(binding.engine == "JournalParticipantEngine");
        CHECK(appliers.stages == std::vector<int64_t>{ stageId });
        REQUIRE(run.file("a") == isaacsim::usd::ovstage::details::RunCommandAppend::eAppended);
        REQUIRE(run.file("b") == isaacsim::usd::ovstage::details::RunCommandAppend::eAppended);
        const auto before = manager::details::engineGeneration();
        auto step = activation(3, 2, 0, 0);
        step.publishesOutput = publishes;
        REQUIRE(physics->executeNative(step).hasValue());
        CHECK(appliers.applier->applied == std::vector<std::string>{ "a", "b" });
        // Applied before the generation is raised for the step, so readers cached before them miss after.
        CHECK(appliers.applier->generations == std::vector<uint64_t>{ before, before });
        REQUIRE(engine.stepGenerations.size() == 1);
        CHECK(engine.stepGenerations.back() > before);
        CHECK(run.journal->statistics().pending == 0);
        // A step with nothing filed applies nothing.
        REQUIRE(physics->executeNative(activation(4, 3, 10, 10)));
        CHECK(appliers.applier->applied.size() == 2);
        REQUIRE(physics->close());
    }

    TEST_CASE("without an applier factory a filed command stays pending, and a factory registered later applies it")
    {
        Engine engine("LateFactoryJournalEngine");
        JournalScope run;
        auto physics = manager::makePhysics({ "LateFactoryJournalEngine", { 60, 1 } }).getValue();
        REQUIRE(physics->initializeNative(initialization(1, run.stage)));
        // Binding does not need a factory: the hook looks the factory up again at each step.
        CHECK(run.journal->binding().bound);
        REQUIRE(run.file("a") == isaacsim::usd::ovstage::details::RunCommandAppend::eAppended);
        REQUIRE(physics->executeNative(activation(3, 2, 0, 0)));
        CHECK(run.journal->statistics().pending == 1);
        CHECK(run.journal->statistics().applied == 0);
        ApplierScope appliers;
        REQUIRE(physics->executeNative(activation(4, 3, 10, 10)));
        CHECK(appliers.applier->applied == std::vector<std::string>{ "a" });
        CHECK(run.journal->statistics().pending == 0);
        REQUIRE(physics->close());
    }

    TEST_CASE("a second attachment to the stage leaves the first bound, and applies nothing")
    {
        Engine first("FirstJournalEngine");
        Engine second("SecondJournalEngine");
        ApplierScope appliers;
        JournalScope run;
        const int64_t stageId = run.stage;
        auto bound = manager::makePhysics({ "FirstJournalEngine", { 60, 1 } }).getValue();
        auto other = manager::makePhysics({ "SecondJournalEngine", { 60, 1 } }).getValue();
        REQUIRE(bound->initializeNative(initialization(1, stageId)));
        const auto generation = run.journal->binding().generation;
        REQUIRE(other->initializeNative(initialization(1, stageId)));
        CHECK(run.journal->binding().generation == generation);
        CHECK(run.journal->binding().engine == "FirstJournalEngine");
        REQUIRE(run.file("a") == isaacsim::usd::ovstage::details::RunCommandAppend::eAppended);
        REQUIRE(other->executeNative(activation(3, 2, 0, 0)));
        CHECK(appliers.applier->applied.empty());
        REQUIRE(bound->executeNative(activation(3, 2, 0, 0)));
        CHECK(appliers.applier->applied == std::vector<std::string>{ "a" });
        // Closing the unbound one leaves the binding.
        REQUIRE(other->close());
        CHECK(run.journal->binding().bound);
        REQUIRE(bound->close());
    }

    TEST_CASE("detaching drops and counts pending commands, and a later attachment of the run refuses engine writes")
    {
        Engine engine("DetachJournalEngine");
        ApplierScope appliers;
        JournalScope run;
        const int64_t stageId = run.stage;
        auto physics = manager::makePhysics({ "DetachJournalEngine", { 60, 1 } }).getValue();
        REQUIRE(physics->initializeNative(initialization(1, stageId)));
        REQUIRE(run.file("a") == isaacsim::usd::ovstage::details::RunCommandAppend::eAppended);
        SUBCASE("an engine that computes no physics outputs")
        {
            REQUIRE(physics->close());
        }
        SUBCASE("an engine whose close fails")
        {
            engine.producesOutputs = true;
            engine.closeFails = true;
            CHECK_FALSE(physics->close());
            engine.closeFails = false;
            REQUIRE(physics->close());
        }
        SUBCASE("destruction without close")
        {
            physics.reset();
        }
        CHECK_FALSE(run.journal->binding().bound);
        CHECK_FALSE(run.journal->binding().refused);
        CHECK(run.journal->statistics().droppedAtDetach == 1);
        CHECK(appliers.applier->applied.empty());
        // A write after the detach takes the unattached route; physics attaching again in the same run does not rebind.
        CHECK(run.file("b") == isaacsim::usd::ovstage::details::RunCommandAppend::eUnbound);
        Engine later("LaterDetachJournalEngine");
        auto again = manager::makePhysics({ "LaterDetachJournalEngine", { 60, 1 } }).getValue();
        REQUIRE(again->initializeNative(initialization(1, stageId)));
        CHECK_FALSE(run.journal->binding().bound);
        CHECK(run.journal->binding().refused);
        REQUIRE(again->close());
    }

    TEST_CASE("a configured execution that reports no simulation refuses engine writes for the run")
    {
        class Config final : public registration::EngineConfig
        {
        public:
            explicit Config(Engine& engine) : m_engine(engine)
            {
            }

            interfaces::Result<std::shared_ptr<registration::EngineExecution>> createExecution(const std::string&) override
            {
                return std::shared_ptr<registration::EngineExecution>(std::make_shared<Engine::Execution>(m_engine));
            }

        private:
            Engine& m_engine;
        };

        Engine engine("UnidentifiedJournalEngine");
        ApplierScope appliers;
        JournalScope run;
        const int64_t stageId = run.stage;
        manager::PhysicsConfig config;
        config.engine = "configured-unidentified";
        config.engineConfig = std::make_shared<Config>(engine);
        config.rate = { 60, 1 };
        auto physics = manager::makePhysics(config).getValue();
        REQUIRE(physics->initializeNative(initialization(1, stageId)));
        CHECK_FALSE(run.journal->binding().bound);
        CHECK(run.journal->binding().refused);
        CHECK(appliers.stages.empty());
        REQUIRE(physics->close());
    }

    TEST_CASE("binds nothing without a run over the stage, or once the run's journal closed")
    {
        Engine engine("ClosedJournalEngine");
        const int64_t stageId = 6565;
        ApplierScope appliers;
        {
            auto physics = manager::makePhysics({ "ClosedJournalEngine", { 60, 1 } }).getValue();
            REQUIRE(physics->initializeNative(initialization(1, stageId)));
            REQUIRE(physics->executeNative(activation(3, 2, 0, 0)));
            REQUIRE(physics->close());
        }
        JournalScope run;
        run.journal->close();
        auto physics = manager::makePhysics({ "ClosedJournalEngine", { 60, 1 } }).getValue();
        REQUIRE(physics->initializeNative(initialization(1, run.stage)));
        CHECK_FALSE(run.journal->binding().bound);
        CHECK_FALSE(run.journal->binding().refused);
        CHECK(appliers.stages.empty());
        REQUIRE(physics->close());
    }
}
