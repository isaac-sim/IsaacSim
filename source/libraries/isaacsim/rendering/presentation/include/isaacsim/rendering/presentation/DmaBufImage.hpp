// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/rendering/presentation/Completion.hpp>
#include <isaacsim/rendering/presentation/Export.h>

#include <atomic>
#include <cstdint>
#include <memory>

namespace isaacsim
{
namespace rendering
{
namespace presentation
{
/** @brief Retained RGBA8 DMA-BUF image with shared completion and consumer retirement. */
class ISAACSIM_RENDERING_PRESENTATION_API DmaBufImage final : public common::frames::NativeImage
{
public:
    /** @brief Create an empty image with no descriptor and no completion. */
    DmaBufImage() = default;
    /** @brief Wait for producer work and close the owned Linux descriptor. */
    ~DmaBufImage() override;
    /** @brief Copying is disabled; the image owns its descriptor. */
    DmaBufImage(const DmaBufImage&) = delete;
    /** @brief Copy assignment is disabled; the image owns its descriptor. */
    DmaBufImage& operator=(const DmaBufImage&) = delete;

    /** @brief Owned OS descriptor; descriptor transfer to another process requires an OS transport. */
    int descriptor = -1;
    /** @brief Published image width, in pixels. */
    uint32_t width = 0;
    /** @brief Published image height, in pixels. */
    uint32_t height = 0;
    /** @brief Byte distance between rows. */
    uint32_t stride = 0;
    /** @brief Byte offset of the first pixel within the allocation. */
    uint32_t offset = 0;
    /** @brief Allocation size, in bytes. */
    uint64_t size = 0;
    /** @brief DRM memory-layout modifier. */
    uint64_t modifier = 0;
    /** @brief Whether an allocation may be reused after its last consumer releases it. */
    mutable std::atomic<bool> reusable{ true };

    /** @brief Wait for completion and describe the borrowed descriptor, or return null on producer failure. */
    nlohmann::json describe() const override;
    /** @brief Prevent reuse when consumer completion cannot be established. */
    void retire() const override;
    /** @brief Install completion before publishing or reusing an allocation.
     * @param[in] completion Producer completion; null means the image is already ready.
     * @pre The caller has exclusive use of the allocation and its previous GPU work has completed.
     */
    void setCompletion(std::shared_ptr<Completion> completion) const;
    /** @brief Poll completion with the producer's required context current.
     * @return True when producer completion succeeded, or no completion was installed.
     */
    bool isReadyInProducerContext() const;
    /** @brief Wait for producer completion; failed images become ineligible for reuse.
     * @return Whether producer completion succeeded.
     */
    bool waitUntilReady() const;
    /** @brief Wait for rendering or report producer failure to a rendering caller.
     * @throws std::runtime_error if producer completion fails.
     */
    void waitForRendering() const;

private:
    mutable std::shared_ptr<Completion> m_completion;
};
}
}
}
