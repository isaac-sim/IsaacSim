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

#include "isaacsim/rendering/manager/Export.h"
#include "isaacsim/rendering/manager/Frame.hpp"
#include "isaacsim/rendering/manager/Renderer.hpp"

#include <isaacsim/common/interfaces/Types.hpp>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace isaacsim
{
namespace rendering
{
namespace manager
{

/**
 * @class StageRenderer
 * @brief Renders an application-stepped OVStage stage when the application asks, without a simulation schedule.
 * @details The direct counterpart of the Renderer participant: it drives a Renderer itself, so it renders with any
 * renderer library, publishes the same frames, and answers the same picks. Each render() takes exclusive use of the
 * stage, renders it as of the latest sealed ordinal, and publishes the frames at the next ordinal, so readers such as
 * viewports read them as they read a participant's. Rendering fails while a simulation schedule owns the stage; attach
 * a Renderer participant to that simulation instead.
 *
 * The stage stays open until close() returns. The renderer is created and attached when the StageRenderer is made, so
 * a missing library or a stage it cannot render fails then. Like the participant, it keeps the first failure of a
 * render and returns it from every later render(); make a new StageRenderer to render again. All methods are
 * thread-safe.
 */
class ISAACSIM_RENDERING_MANAGER_API StageRenderer final
{
public:
    /** @brief Closes the renderer; see close(). */
    ~StageRenderer();
    /** @brief Copying is disabled. */
    StageRenderer(const StageRenderer&) = delete;
    /** @brief Copy assignment is disabled. */
    StageRenderer& operator=(const StageRenderer&) = delete;

    /**
     * @brief Renders the stage as of its latest sealed ordinal and publishes the frames at the next ordinal.
     * @param[in] time Time of the frame in nanoseconds, zero for the first frame and increasing after it; by default
     * the first frame is at zero and each later one follows the previous by the time that passed between the calls.
     * @return Success; StatusCode::eInvalidArgument for a time that does not increase; StatusCode::eOutOfRange when
     * the default time would overflow; StatusCode::ePreconditionFailed after close(); the failure of taking exclusive
     * use of the stage, such as while a simulation that has stepped owns it; or the renderer's failure, which it keeps
     * and returns from every later render().
     */
    common::interfaces::Result<void> render(std::optional<common::interfaces::Timestamp> time = std::nullopt);

    /**
     * @brief Writes a pick request of a product.
     * @details The next render() of the product answers the latest request; a request with an already answered id is
     * ignored. The request takes exclusive use of the stage and publishes at the next ordinal, as render() does.
     * @param[in] product RenderProduct path the renderer renders.
     * @param[in] request Region and identifier of the request.
     * @return Success; StatusCode::eInvalidArgument for an invalid region or identifier;
     * StatusCode::ePreconditionFailed after close(); or the failure of taking exclusive use or writing.
     */
    common::interfaces::Result<void> requestPick(const std::string& product, const PickRequest& request);

    /**
     * @brief Reads the answer to the latest answered pick request of a product.
     * @param[in] product RenderProduct path the renderer renders.
     * @return The answer; StatusCode::ePreconditionFailed after close(); or the read's failure, such as before the
     * first answer.
     */
    common::interfaces::Result<PickResult> readPick(const std::string& product) const;

    /** @brief Returns the ordinal of the latest publication of frames or pick answers, or zero before the first. */
    uint64_t getCaptureId() const;

    /**
     * @brief Returns the participant this renderer drives, for products, settings and selection outlines.
     * @details Do not attach it to a simulation; this StageRenderer initializes and activates it.
     */
    const std::shared_ptr<Renderer>& getRenderer() const noexcept;

    /**
     * @brief Closes the renderer and releases the stage; later calls have no effect.
     * @return Success, or the renderer's failure, after which the stage stays held open.
     */
    common::interfaces::Result<void> close();

private:
    friend ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<std::shared_ptr<StageRenderer>> makeStageRenderer(
        int64_t stageId, const RendererConfig& config);
    class Impl;
    explicit StageRenderer(std::unique_ptr<Impl> implementation);
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Creates a StageRenderer for an open OVStage stage, and creates and attaches its renderer.
 * @param[in] stageId Identifier of the stage in isaacsim::usd::ovstage.
 * @param[in] config Renderer library, render products, and frame memory; the rate must be valid but does not pace
 * rendering.
 * @return The renderer; the failure of makeRenderer() for the configuration; StatusCode::eInvalidArgument for a stage
 * that is not open; the failure of holding the stage open; the failure of taking exclusive use of the stage, such as
 * while a simulation that has stepped owns it; or the failure of attaching the renderer.
 */
ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<std::shared_ptr<StageRenderer>> makeStageRenderer(
    int64_t stageId, const RendererConfig& config);

} // namespace manager
} // namespace rendering
} // namespace isaacsim
