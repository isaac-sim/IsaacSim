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

// Applies the engine writes that contexts filed during a run, on the physics participant's thread before each step, and
// authors a simulation owner's untimed writes before its first start as host code's.

#include "RunCommandFiling.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/context/physics/PhysicsContext.hpp>
#include <isaacsim/physics/manager/PhysicsParticipant.hpp>
#include <isaacsim/usd/ovstage/RunAccess.hpp>
#include <isaacsim/usd/ovstage/RunCommands.hpp>

#include <cstdint>
#include <exception>
#include <memory>
#include <string>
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

namespace interfaces = common::interfaces;
namespace runs = ::isaacsim::usd::ovstage::details;

const common::logging::Logger g_kLogger("isaacsim.context.local");

/**
 * @brief Applies a stage's filed engine writes in filing order, through the context's physics data access bound to the
 * simulation the run's physics attachment steps.
 */
class CommandApplier final : public ::isaacsim::physics::manager::details::StageInputApplier
{
public:
    explicit CommandApplier(int64_t stageId) : m_engine(context::physics::makePhysicsContext(stageId))
    {
    }

    void beforeStep(const void* participant,
                    runs::RunCommands& journal,
                    const common::ovstage::NativeActivation& /*activation*/) override
    {
        auto commands = journal.drain(participant);
        if (commands.empty())
        {
            return;
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.context.local");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "CommandApplier.beforeStep");
        const auto binding = journal.binding();
        const context::physics::EngineProvider provider{ binding.engine, binding.simulationId };
        uint64_t applied = 0;
        uint64_t stale = 0;
        for (const auto& command : commands)
        {
            if (!binding.bound || command.generation != binding.generation)
            {
                if (stale++ == 0)
                {
                    ISAACSIM_LOG_WARN(g_kLogger,
                                      "Physics on stage is not the attachment that engine writes were prepared for; "
                                      "they are dropped");
                }
                continue;
            }
            auto& write = *static_cast<FiledWrite*>(command.payload.get());
            interfaces::Result<void> result;
            try
            {
                const auto& first = write.columns.front();
                result = write.batch ? m_engine->commitBatch(provider, write.columns) :
                                       m_engine->commitWrite(provider, first.paths, first.attribute, first.values);
            }
            catch (const std::exception& error)
            {
                result = interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInternalError,
                                        std::string("Applying a filed write threw: ") + error.what() });
            }
            catch (...)
            {
                result = interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInternalError, "Applying a filed write threw" });
            }
            if (result)
            {
                ++applied;
                continue;
            }
            // A batch has no per-row outcome: the engine may have applied some of its rows.
            const auto& error = result.getError();
            if (journal.recordFailure(command.name, static_cast<int>(error.code), write.batch))
            {
                ISAACSIM_LOG_WARN(g_kLogger, "A write of '{}' filed during the run failed when physics applied it: {}",
                                  command.name, error.message);
            }
        }
        journal.recordApplied(applied, stale);
        // The commands' payloads are destroyed here, after the engine access of each commit was released.
    }

private:
    std::shared_ptr<context::physics::PhysicsContext> m_engine;
};

/**
 * @brief Registers the applier factory while this library is loaded, so physics participants in the process apply the
 * writes that its contexts file.
 */
struct ApplierRegistrar
{
    ApplierRegistrar()
    {
        ::isaacsim::physics::manager::details::setStageInputApplierFactory(
            [](int64_t stageId) { return std::make_shared<CommandApplier>(stageId); });
    }
    ~ApplierRegistrar()
    {
        // A participant that asks during static destruction finds no factory.
        ::isaacsim::physics::manager::details::setStageInputApplierFactory({});
    }
    ApplierRegistrar(const ApplierRegistrar&) = delete;
    ApplierRegistrar& operator=(const ApplierRegistrar&) = delete;
};

const ApplierRegistrar g_kRegistrar;

} // namespace

} // namespace details
} // namespace local
} // namespace context
} // namespace isaacsim
