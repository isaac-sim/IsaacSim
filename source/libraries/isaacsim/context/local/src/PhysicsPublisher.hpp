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
#include <isaacsim/context/local/details/PublishSet.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace usd
{
namespace ovstage
{
class WorldState;
} // namespace ovstage
} // namespace usd
namespace context
{
namespace physics
{
class PhysicsContext;
namespace details
{
class PreparedRead;
} // namespace details
} // namespace physics
namespace local
{
namespace details
{

/**
 * @brief Publishes the engine state of a stage's PublishSet into the stage at each output of the physics participant
 * attached to it in this process.
 * @details One per stage (sharePhysicsPublisher()). It binds to a participant at the participant's first call while the
 * stage has a local run that publishes into it (usd::ovstage::RunPublication::eStage), until the participant detaches
 * or the run changes; an engine read not on the CPU leaves the attachment inert. A publication samples the engine
 * generation, reads each group, and stores every row at the output ordinal with one WorldState::writeAttributes().
 * When the stage refuses the rows before storing any, each pair it refuses on its own is left out for the attachment
 * and the rest is stored. A group whose engine read fails is left out of the publication, and any other store failure
 * skips it; a store failure after the stage changed blocks the stage's publication and fails the step. Only a
 * publication that stored everything it read is recorded in the set. Calls are serialized by m_mutex, held for a whole
 * publication on the participant's thread.
 */
class PhysicsPublisher final : public ::isaacsim::physics::manager::details::StagePublisher
{
public:
    /**
     * @brief Creates the publisher of a stage, not yet registered.
     * @param[in] stageId Stage identifier.
     */
    explicit PhysicsPublisher(int64_t stageId);

    ~PhysicsPublisher() override;

    PhysicsPublisher(const PhysicsPublisher&) = delete;
    PhysicsPublisher& operator=(const PhysicsPublisher&) = delete;

    PublishSet& getSet() noexcept
    {
        return m_set;
    }

    /** @copydoc isaacsim::physics::manager::details::StagePublisher::afterInitialize */
    common::interfaces::Result<void> afterInitialize(const void* participant,
                                                     const common::ovstage::NativeInitialization& initialization) override;

    /** @copydoc isaacsim::physics::manager::details::StagePublisher::afterStep */
    common::interfaces::Result<bool> afterStep(const void* participant,
                                               const common::ovstage::NativeActivation& activation) override;

    /** @copydoc isaacsim::physics::manager::details::StagePublisher::detach */
    void detach(const void* participant) override;

private:
    using Reads = std::vector<std::pair<PublishSet::Group, std::unique_ptr<physics::details::PreparedRead>>>;

    struct Attachment
    {
        const void* participant = nullptr;
        /** @brief usd::ovstage::runInputId() at bind. */
        uint64_t run = 0;
        uint64_t id = 0;
        bool inert = false;
        /** @brief Created at the first publication; holds the stage open until detach. */
        std::unique_ptr<usd::ovstage::WorldState> state;
        /** @brief DOF count of each articulation, by prim. */
        std::map<std::string, int64_t> dofCounts;
        /** @brief (field, prim) pairs the stage refuses on their own. */
        std::set<std::pair<std::string, std::string>> excluded;
        /** @brief The read of each group of the last publication, which keeps its views and rows. */
        Reads reads;
    };

    /**
     * @brief Binds to @p participant if allowed; whether it may publish.
     * @param[out] released A replaced attachment, for the caller to destroy outside the lock.
     */
    bool _bind(const void* participant, std::optional<Attachment>& released);
    /**
     * @param[in] time The engine's data time after the output, which the participant reports.
     * @param[out] dropped The reads of groups that left the set, for the caller to destroy outside the lock.
     */
    common::interfaces::Result<bool> _publish(uint64_t ordinal, int64_t time, Reads& dropped);
    /** @brief Drops the attachment and returns it, so the caller destroys its world state outside the lock. */
    std::optional<Attachment> _unbind();

    const int64_t m_stageId;
    const std::shared_ptr<physics::PhysicsContext> m_physics;
    PublishSet m_set;
    std::mutex m_mutex;
    std::optional<Attachment> m_attachment;
};

/**
 * @brief Gets the publisher of a stage, creating it and registering it with the physics manager if no local context
 * holds one.
 * @param[in] stageId Stage identifier.
 * @return The publisher, which publishes while some holder keeps it.
 */
std::shared_ptr<PhysicsPublisher> sharePhysicsPublisher(int64_t stageId);

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
