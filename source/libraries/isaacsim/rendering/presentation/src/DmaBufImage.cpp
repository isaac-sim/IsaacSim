// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/rendering/presentation/Completion.hpp>
#include <isaacsim/rendering/presentation/DmaBufImage.hpp>
#include <nlohmann/json_fwd.hpp>

#include <atomic>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#if defined(__linux__)
#    include <unistd.h>
#endif

namespace isaacsim
{
namespace rendering
{
namespace presentation
{
DmaBufImage::~DmaBufImage()
{
    waitUntilReady();
#if defined(__linux__)
    if (descriptor >= 0)
    {
        ::close(descriptor);
    }
#endif
}

nlohmann::json DmaBufImage::describe() const
{
    if (!waitUntilReady())
    {
        return nullptr;
    }
    return { { "handle",
               { { "nativePixmap",
                   { { "planes",
                       nlohmann::json::array(
                           { { { "fd", descriptor }, { "stride", stride }, { "offset", offset }, { "size", size } } }) },
                     { "modifier", std::to_string(modifier) },
                     { "supportsZeroCopyWebGpuImport", false } } } } },
             { "codedSize", { { "width", width }, { "height", height } } },
             { "pixelFormat", "rgba" } };
}

void DmaBufImage::retire() const
{
    reusable = false;
}

void DmaBufImage::setCompletion(std::shared_ptr<Completion> completion) const
{
    std::atomic_store(&m_completion, std::move(completion));
}

bool DmaBufImage::isReadyInProducerContext() const
{
    const auto completion = std::atomic_load(&m_completion);
    return !completion || completion->isReadyInProducerContext();
}

bool DmaBufImage::waitUntilReady() const
{
    const auto completion = std::atomic_load(&m_completion);
    const bool ready = !completion || completion->wait();
    if (!ready)
    {
        reusable = false;
    }
    return ready;
}

void DmaBufImage::waitForRendering() const
{
    if (!waitUntilReady())
    {
        throw std::runtime_error("GPU rendering did not complete");
    }
}
}
}
}
