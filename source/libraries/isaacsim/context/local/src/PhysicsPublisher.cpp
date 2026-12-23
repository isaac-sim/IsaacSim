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

#include "PhysicsPublisher.hpp"

#include "PublishedColumns.hpp"

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/array/Dtype.hpp>
#include <isaacsim/common/interfaces/Query.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/interfaces/details/PhysicsFields.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/PhysicsManager.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <variant>
#include <vector>

namespace isaacsim
{
namespace context
{
namespace local
{
namespace details
{

namespace
{

namespace array = ::isaacsim::common::array;
namespace interfaces = ::isaacsim::common::interfaces;
namespace manager = ::isaacsim::physics::manager;
namespace runs = ::isaacsim::usd::ovstage;

/**
 * @brief Whether the stage refuses a row as it will each time: a prim it lacks, or a value or declared type its
 * attribute cannot take.
 */
bool refusesAlways(const interfaces::Status& status)
{
    return status.code == interfaces::StatusCode::eInvalidArgument ||
           status.code == interfaces::StatusCode::eNotSupported || status.code == interfaces::StatusCode::eNotFound;
}

uint64_t nextAttachment()
{
    static std::atomic<uint64_t> s_attachments{ 0 };
    return ++s_attachments;
}

} // namespace

PhysicsPublisher::PhysicsPublisher(int64_t stageId)
    : m_stageId(stageId), m_physics(physics::makePhysicsContext(stageId))
{
}

PhysicsPublisher::~PhysicsPublisher() = default;

interfaces::Result<void> PhysicsPublisher::afterInitialize(const void* participant,
                                                           const common::ovstage::NativeInitialization& initialization)
{
    std::optional<Attachment> released;
    Reads dropped;
    std::lock_guard lock(m_mutex);
    if (!_bind(participant, released))
    {
        return {};
    }
    // The participant reports its engine's data time as zero once initialized.
    auto published = _publish(initialization.outputOrdinal, 0, dropped);
    if (!published)
    {
        return interfaces::Unexpected(std::move(published.getError()));
    }
    return {};
}

interfaces::Result<bool> PhysicsPublisher::afterStep(const void* participant,
                                                     const common::ovstage::NativeActivation& activation)
{
    std::optional<Attachment> released;
    Reads dropped;
    std::lock_guard lock(m_mutex);
    // Bound and nothing to publish: skip the run lookups of _bind().
    if (!activation.publishesOutput || (m_attachment && m_attachment->participant == participant && m_set.empty()))
    {
        return false;
    }
    if (!_bind(participant, released))
    {
        return false;
    }
    return _publish(activation.outputOrdinal, activation.time, dropped);
}

void PhysicsPublisher::detach(const void* participant)
{
    std::optional<Attachment> released;
    {
        std::lock_guard lock(m_mutex);
        if (m_attachment && m_attachment->participant == participant)
        {
            released = _unbind();
        }
    }
}

std::optional<PhysicsPublisher::Attachment> PhysicsPublisher::_unbind()
{
    m_set.detach(m_attachment->id);
    auto released = std::move(m_attachment);
    m_attachment.reset();
    return released;
}

bool PhysicsPublisher::_bind(const void* participant, std::optional<Attachment>& released)
{
    const auto run = runs::runInputId(m_stageId);
    if (m_attachment)
    {
        if (m_attachment->participant != participant)
        {
            return false;
        }
        if (m_attachment->run == run)
        {
            return !m_attachment->inert;
        }
        // The participant's run took the stage again, as a run that resumes does: a new attachment.
        released = _unbind();
    }
    // Only a run in this process that publishes into the stage reads what is published here.
    if (run == 0 || runs::lookupRunAccess(m_stageId).publication != runs::RunPublication::eStage)
    {
        return false;
    }
    Attachment attachment;
    attachment.participant = participant;
    attachment.run = run;
    attachment.id = nextAttachment();
    m_set.attach(attachment.id);
    m_attachment.emplace(std::move(attachment));
    return true;
}

interfaces::Result<bool> PhysicsPublisher::_publish(uint64_t ordinal, int64_t time, Reads& dropped)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "PhysicsPublisher.publish");

    auto& attachment = *m_attachment;
    const auto groups = m_set.snapshot();
    if (groups.empty())
    {
        return false;
    }
    // Sampled before the engine reads, so any engine change after it makes this publication stale.
    const auto generation = manager::details::engineGeneration();
    // A group keeps its read, and the views and rows it resolved, while it stays in the set.
    Reads reads;
    for (const auto& group : groups)
    {
        const auto kept = std::find_if(attachment.reads.begin(), attachment.reads.end(),
                                       [&group](const auto& read)
                                       { return read.first.paths == group.paths && read.first.fields == group.fields; });
        reads.push_back(kept != attachment.reads.end() ?
                            std::move(*kept) :
                            std::make_pair(group, std::make_unique<physics::details::PreparedRead>(
                                                      m_physics, group.paths, group.fields)));
    }
    dropped = std::exchange(attachment.reads, std::move(reads));
    // The rows of one group, split by width, or nothing when the group cannot be read now.
    const auto readGroup = [&](size_t groupIndex) -> std::optional<std::vector<PublishedColumn>>
    {
        const auto& group = groups[groupIndex];
        if (std::any_of(group.fields.begin(), group.fields.end(), interfaces::details::isDofOutputName))
        {
            // Read for each articulation alone, since a view of several reports the widest one's count for each.
            for (const auto& path : group.paths)
            {
                if (attachment.dofCounts.count(path) != 0)
                {
                    continue;
                }
                const auto count = m_physics->read(interfaces::Query(path), "articulation:num-dofs");
                const auto* numeric = count ? std::get_if<array::Array>(&count.getValue().getStorage()) : nullptr;
                if (!numeric || numeric->size() != 1)
                {
                    return std::nullopt;
                }
                attachment.dofCounts.emplace(
                    path, numeric->toDtype(array::Dtype::Int64()).flatten().get<std::vector<int64_t>>().front());
            }
        }
        const auto values = attachment.reads[groupIndex].second->read();
        if (!values)
        {
            return std::nullopt;
        }
        std::vector<PublishedColumn> groupColumns;
        for (size_t index = 0; index < group.fields.size(); ++index)
        {
            const auto& field = group.fields[index];
            const auto* data = std::get_if<array::Array>(&values.getValue()[index].getStorage());
            if (!data || !data->device().isCpu())
            {
                // Only the CPU engine's state is published. In-tree, participant-attached PhysX scenes serve CPU
                // tensors; GPU tensors come only from user configuration, and no test reaches this branch.
                attachment.inert = true;
                return std::nullopt;
            }
            if (data->ndim() != 2 || data->shape()[0] != static_cast<int64_t>(group.paths.size()))
            {
                return std::nullopt;
            }
            auto packed = packField(field, group.paths, *data, attachment.dofCounts, attachment.excluded);
            std::move(packed.begin(), packed.end(), std::back_inserter(groupColumns));
        }
        return groupColumns;
    };
    // A group that cannot be read now is left out of this publication; the others are published.
    std::vector<PublishedColumn> columns;
    for (size_t groupIndex = 0; groupIndex < groups.size(); ++groupIndex)
    {
        auto groupColumns = readGroup(groupIndex);
        if (attachment.inert)
        {
            // This attachment stays as it is.
            m_set.detach(attachment.id);
            return false;
        }
        if (groupColumns)
        {
            std::move(groupColumns->begin(), groupColumns->end(), std::back_inserter(columns));
        }
    }
    if (columns.empty())
    {
        return false;
    }
    if (!attachment.state)
    {
        auto created = runs::WorldState::create(m_stageId);
        if (!created || !created.getValue()->holdStageOpen())
        {
            return false;
        }
        attachment.state = std::move(created.getValue());
    }
    std::vector<runs::AttributeWrite> writes;
    for (const auto& column : columns)
    {
        writes.push_back({ column.paths, column.field, column.toValues() });
    }
    auto stored = attachment.state->writeAttributes(writes, ordinal);
    if (!stored && stored.getError().details.count("mutation_started") == 0 && refusesAlways(stored.getError()))
    {
        // writeAttributes() validates every row before it stores any, so nothing is stored. Leave out, for the
        // attachment, each pair the stage refuses on its own, and store the rest; a refusal no row alone gets skips
        // the publication.
        std::vector<PublishedColumn> kept;
        bool excluded = false;
        writes.clear();
        for (const auto& column : columns)
        {
            std::vector<bool> dropped(column.paths.size(), false);
            for (size_t row = 0; row < column.paths.size(); ++row)
            {
                const auto single = column.row(row);
                const auto alone = attachment.state->checkWrite(single.paths, column.field, single.toValues());
                if (!alone && !refusesAlways(alone.getError()))
                {
                    return false;
                }
                if (!alone)
                {
                    dropped[row] = true;
                    excluded = true;
                    attachment.excluded.insert({ column.field, column.paths[row] });
                }
            }
            auto rest = column.without(dropped);
            if (!rest.paths.empty())
            {
                writes.push_back({ rest.paths, rest.field, rest.toValues() });
                kept.push_back(std::move(rest));
            }
        }
        if (!excluded || writes.empty())
        {
            return false;
        }
        columns = std::move(kept);
        stored = attachment.state->writeAttributes(writes, ordinal);
    }
    if (!stored)
    {
        if (stored.getError().details.count("mutation_started") == 0)
        {
            return false;
        }
        // Part of the publication is stored: the stage must not seal it.
        attachment.state->blockPublication();
        return interfaces::Unexpected(std::move(stored.getError()));
    }
    std::vector<PublishSet::Group> written;
    for (auto& column : columns)
    {
        written.push_back({ std::move(column.paths), { column.field } });
    }
    m_set.published(attachment.id, written, generation, ordinal, time);
    return true;
}

std::shared_ptr<PhysicsPublisher> sharePhysicsPublisher(int64_t stageId)
{
    // The manager's registry holds the publishers; this lock makes finding or creating one atomic.
    static auto* s_mutex = new std::mutex();
    std::lock_guard lock(*s_mutex);
    if (auto existing = std::dynamic_pointer_cast<PhysicsPublisher>(manager::details::getStagePublisher(stageId)))
    {
        return existing;
    }
    auto created = std::make_shared<PhysicsPublisher>(stageId);
    manager::details::setStagePublisher(stageId, created);
    return created;
}

std::shared_ptr<PublishSet> findPublishSet(int64_t stageId)
{
    const auto publisher = std::dynamic_pointer_cast<PhysicsPublisher>(manager::details::getStagePublisher(stageId));
    return publisher ? std::shared_ptr<PublishSet>(publisher, &publisher->getSet()) : nullptr;
}

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
