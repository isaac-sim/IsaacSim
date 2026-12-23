// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "RendererBackend.hpp"

#include <isaacsim/common/frames/Frame.hpp>

#include <functional>
#include <memory>
#include <optional>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{
/** @brief Bounded CPU readiness/copy worker; publications keep their original capture identity. */
class AsyncPresentation
{
public:
    struct Publication
    {
        std::shared_future<void> ready;
        std::shared_ptr<const common::frames::NativeImage> native;
    };

    /** @brief Optional worker-side export operations; empty callbacks use the GPU bridge. */
    struct ExportOperations
    {
        std::function<std::shared_ptr<const common::frames::NativeImage>(
            const std::string&, const std::string&, const std::shared_ptr<RenderedImage>&)>
            copy;
        std::function<void(const std::string&)> removeProduct;
    };

    AsyncPresentation();
    explicit AsyncPresentation(ExportOperations operations);
    ~AsyncPresentation();
    /** @brief Queue a retained source without waiting; null requires synchronous pixel readiness instead. */
    std::optional<Publication> enqueue(const std::string& product,
                                       const std::string& renderVar,
                                       std::shared_ptr<RenderedImage> source,
                                       bool native);
    /** @brief Retire exports for a removed/disabled product without waiting on the calling thread. */
    void removeProduct(const std::string& product);

private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};
}
}
}
}
