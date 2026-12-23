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

#include "isaacsim/rendering/manager/StageRenderer.hpp"

#include "Pick.hpp"
#include "isaacsim/rendering/manager/Frame.hpp"
#include "isaacsim/rendering/manager/Renderer.hpp"

#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/usd/ovstage/Usd.hpp>
#include <isaacsim/usd/ovstage/WorldState.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace manager
{

namespace interfaces = common::interfaces;

namespace
{

interfaces::Unexpected error(interfaces::StatusCode code, std::string message)
{
    return interfaces::Unexpected(interfaces::Status{ code, std::move(message), {} });
}

} // namespace

class StageRenderer::Impl
{
public:
    // Serializes rendering, picks and closing.
    mutable std::mutex mutex;
    // Holds the stage open and seals each publication. Declared first, so the renderer is destroyed while it holds.
    std::unique_ptr<usd::ovstage::WorldState> world;
    std::shared_ptr<Renderer> renderer;
    // Read without the lock, so reading it never waits for a render.
    std::atomic<uint64_t> captureId{ 0 };
    // Time of the previous frame, and when it was rendered, for the default time of the next one.
    std::optional<interfaces::Timestamp> time;
    std::chrono::steady_clock::time_point renderedAt;
    bool closed = false;
};

StageRenderer::StageRenderer(std::unique_ptr<Impl> implementation) : m_impl(std::move(implementation))
{
}

StageRenderer::~StageRenderer()
{
    static_cast<void>(close());
}

interfaces::Result<void> StageRenderer::render(std::optional<interfaces::Timestamp> time)
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->closed)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Stage renderer is closed");
    }
    const auto now = std::chrono::steady_clock::now();
    interfaces::Timestamp frameTime = 0;
    if (time)
    {
        frameTime = *time;
    }
    else if (m_impl->time)
    {
        // At least one nanosecond, so that frames rendered within one clock tick still have increasing times.
        const auto passed = std::max<interfaces::Timestamp>(
            std::chrono::duration_cast<interfaces::Duration>(now - m_impl->renderedAt).count(), 1);
        if (passed > std::numeric_limits<interfaces::Timestamp>::max() - *m_impl->time)
        {
            return error(interfaces::StatusCode::eOutOfRange, "Stage renderer frame time would overflow");
        }
        frameTime = *m_impl->time + passed;
    }
    if (m_impl->time ? frameTime <= *m_impl->time : frameTime != 0)
    {
        return error(
            interfaces::StatusCode::eInvalidArgument, "Stage renderer frame times must start at zero and increase");
    }
    const interfaces::Duration elapsed{ m_impl->time ? frameTime - *m_impl->time : 0 };
    uint64_t output = 0;
    bool framesPublished = false;
    auto published = m_impl->world->publishExclusive(
        [&](uint64_t outputOrdinal) -> interfaces::Result<void>
        {
            output = outputOrdinal;
            common::ovstage::NativeActivation activation;
            // No input start: the stage renderer runs outside a simulation, so nothing guarantees that the ordinals
            // after its previous step hold only its own outputs. publishExclusive() seals the output ordinal with rows
            // other writers staged, and authoring the stage is not serialized with rendering, so a renderer library
            // must not skip any of them.
            activation.inputStartOrdinal = 0;
            activation.inputOrdinal = outputOrdinal - 1;
            activation.outputOrdinal = outputOrdinal;
            activation.time = frameTime;
            activation.elapsed = elapsed;
            activation.triggered = true;
            auto executed = m_impl->renderer->executeNative(activation);
            if (!executed)
            {
                return interfaces::Unexpected(executed.getError());
            }
            framesPublished = executed.getValue();
            // The renderer has accepted the frame time even if sealing then fails, so the next frame follows it.
            m_impl->time = frameTime;
            m_impl->renderedAt = now;
            return {};
        });
    if (!published)
    {
        return published;
    }
    // A render of disabled products with no pick to answer publishes nothing, so the latest publication keeps its
    // ordinal.
    if (framesPublished)
    {
        m_impl->captureId = output;
    }
    return {};
}

uint64_t StageRenderer::getCaptureId() const
{
    return m_impl->captureId;
}

interfaces::Result<void> StageRenderer::requestPick(const std::string& product, const PickRequest& request)
{
    auto encoded = details::encodePickRequest(request);
    if (!encoded)
    {
        return interfaces::Unexpected(encoded.getError());
    }
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->closed)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Stage renderer is closed");
    }
    const interfaces::Values values(std::move(encoded.getValue()));
    return m_impl->world->publishExclusive(
        [&](uint64_t outputOrdinal)
        { return m_impl->world->write(interfaces::Paths{ product }, g_kPickRequestAttribute, values, outputOrdinal); });
}

interfaces::Result<PickResult> StageRenderer::readPick(const std::string& product) const
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->closed)
    {
        return error(interfaces::StatusCode::ePreconditionFailed, "Stage renderer is closed");
    }
    auto floor = m_impl->world->getWriteFloor();
    if (!floor)
    {
        return interfaces::Unexpected(floor.getError());
    }
    auto answer = m_impl->world->read(interfaces::Paths{ product }, g_kPickResultAttribute, floor.getValue());
    if (!answer)
    {
        return interfaces::Unexpected(answer.getError());
    }
    return details::decodeStoredPickResult(answer.getValue());
}

const std::shared_ptr<Renderer>& StageRenderer::getRenderer() const noexcept
{
    return m_impl->renderer;
}

interfaces::Result<void> StageRenderer::close()
{
    std::lock_guard<std::mutex> lock(m_impl->mutex);
    if (m_impl->closed)
    {
        return {};
    }
    auto closed = m_impl->renderer->close();
    if (!closed)
    {
        return closed;
    }
    m_impl->closed = true;
    m_impl->world.reset();
    return {};
}

interfaces::Result<std::shared_ptr<StageRenderer>> makeStageRenderer(int64_t stageId, const RendererConfig& config)
{
    auto renderer = makeRenderer(config);
    if (!renderer)
    {
        return interfaces::Unexpected(renderer.getError());
    }
    if (!usd::ovstage::isStageValid(stageId))
    {
        return error(interfaces::StatusCode::eInvalidArgument, "Stage renderer needs an open OVStage stage");
    }
    auto world = usd::ovstage::WorldState::create(stageId);
    if (!world)
    {
        return interfaces::Unexpected(world.getError());
    }
    // The renderer uses the native stage until close(); keep its owner from closing it meanwhile.
    if (auto held = world.getValue()->holdStageOpen(); !held)
    {
        return interfaces::Unexpected(held.getError());
    }
    auto implementation = std::make_unique<StageRenderer::Impl>();
    implementation->world = std::move(world.getValue());
    implementation->renderer = std::move(renderer.getValue());
    const common::ovstage::NativeStage stage{ usd::ovstage::getStagePtr(stageId), stageId };
    auto* impl = implementation.get();
    // Initialization attaches the renderer and, as for a reactive participant, renders nothing.
    auto initialized = impl->world->publishExclusive(
        [&](uint64_t outputOrdinal) -> interfaces::Result<void> {
            return impl->renderer->initializeNative({ stage, outputOrdinal - 1, outputOrdinal, true });
        });
    if (!initialized)
    {
        // A failed initialization may still hold the stage until close() succeeds; report a close failure with it.
        auto status = initialized.getError();
        if (auto closed = impl->renderer->close(); !closed)
        {
            status.details.insert_or_assign("close", closed.getError().message);
        }
        return interfaces::Unexpected(std::move(status));
    }
    return std::shared_ptr<StageRenderer>(new StageRenderer(std::move(implementation)));
}

} // namespace manager
} // namespace rendering
} // namespace isaacsim
