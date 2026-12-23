// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "AsyncPresentation.hpp"

#include <isaacsim/common/frames/Frame.hpp>

#include <cstdint>
#include <exception>
#include <future>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{

/** @brief Publish one rendered output or its error at the requested ordinal.
 * World supplies getStageId(), write(), and cancelArrays(), as required by common::frames::publishFrame().
 */
template <class World>
common::interfaces::Result<void> publishRenderedVar(World& world,
                                                    RenderedVar& var,
                                                    std::unique_ptr<AsyncPresentation>& asynchronous,
                                                    bool native,
                                                    uint64_t inputOrdinal,
                                                    uint64_t outputOrdinal,
                                                    common::interfaces::Timestamp frameTime)
{
    if (!var.image && !var.native)
    {
        return common::frames::publishFrameError(
            world, var.path, var.product, var.error, world.getStageId(), inputOrdinal, outputOrdinal, frameTime);
    }
    // An image exported by the renderer library needs no CUDA copy, but its pixels still need producer readiness.
    std::shared_ptr<const common::frames::NativeImage> image = std::move(var.native);
    std::shared_future<void> ready;
    if (var.image && var.image->waitUntilReady)
    {
        if (!asynchronous)
        {
            asynchronous = std::make_unique<AsyncPresentation>();
        }
        auto queued = asynchronous->enqueue(var.product, var.path, var.image, native && !image);
        if (queued)
        {
            ready = std::move(queued->ready);
            if (!image)
            {
                image = std::move(queued->native);
            }
        }
        else
        {
            // Only optional native export may be skipped. Waiting for this producer does not depend on
            // worker progress, which can require the renderer lock held by the publishing thread.
            std::promise<void> producer;
            ready = producer.get_future().share();
            std::string failure;
            try
            {
                var.image->waitUntilReady();
                producer.set_value();
            }
            catch (const std::exception& exception)
            {
                producer.set_exception(std::current_exception());
                failure = std::string("Frame readiness failed: ") + exception.what();
            }
            catch (...)
            {
                producer.set_exception(std::current_exception());
                failure = "Frame readiness failed: unknown error";
            }
            if (!failure.empty())
            {
                // Array quarantine retains a mapping whose producer completion is unknown, including
                // when import validation fails. Never unmap it just to publish an error without pixels.
                (void)importImage(std::move(var.image), std::move(ready));
                return common::frames::publishFrameError(
                    world, var.path, var.product, failure, world.getStageId(), inputOrdinal, outputOrdinal, frameTime);
            }
        }
    }
    // Without CPU readback, the native image alone carries the frame.
    auto imported = var.image ?
                        importImage(std::move(var.image), std::move(ready)) :
                        common::interfaces::Result<common::array::Array>(common::array::Array(std::vector<uint8_t>{}));
    const auto values = common::frames::frameValues(
        imported ? imported.getValue() : common::array::Array(std::vector<uint8_t>{}), world.getStageId(), inputOrdinal,
        outputOrdinal, frameTime, imported ? std::string{} : imported.getError().message, std::move(image));
    return common::frames::publishFrame(world, var.path, var.product, values, outputOrdinal);
}

} // namespace details
} // namespace manager
} // namespace rendering
} // namespace isaacsim
