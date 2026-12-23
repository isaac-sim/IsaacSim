// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "RendererBackend.hpp"

#include <isaacsim/common/frames/Frame.hpp>

#include <memory>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{
/** @brief Optional CUDA-to-DMA-BUF bridge; all calls belong to one owning worker thread. */
class GpuPresentation
{
public:
    /** @brief Create a bridge whose callers CPU-confirm source readiness before copying. */
    GpuPresentation();
    ~GpuPresentation();
    /** @brief Whether this CUDA tensor has an exportable packed RGBA8 image layout. */
    static bool supports(const RenderedImage& pixels);
    /** @brief Queue an RGBA8 CUDA copy to an immutable native image, or return null when unavailable.
     * Describing the image waits for its producer event. The image retains the source mapping until completion;
     * every copy polls all pools to release completed mappings, including undescribed publications.
     * Pool reuse requires both completion and released consumer references. Shutdown drains pending copies.
     * The returned image remains importable after this bridge is destroyed.
     */
    std::shared_ptr<const common::frames::NativeImage> copy(const std::string& product,
                                                            const std::string& renderVar,
                                                            const std::shared_ptr<RenderedImage>& pixels);
    /** @brief Release a removed product's export pool on the render worker; retained descriptors remain valid. */
    void removeProduct(const std::string& product);

private:
    class Impl;
    std::unique_ptr<Impl> m_impl;
};
}
}
}
}
