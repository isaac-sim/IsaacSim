// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/rendering/presentation/Export.h>

#include <condition_variable>
#include <memory>
#include <mutex>

namespace isaacsim
{
namespace rendering
{
namespace presentation
{
/** @brief A publication whose optional native image is resolved by a producer worker. */
class ISAACSIM_RENDERING_PRESENTATION_API DeferredImage final : public common::frames::NativeImage
{
public:
    /** @brief Wait until resolution, then describe the image or return null when export is unavailable. */
    nlohmann::json describe() const override;
    /** @brief Retire the resolved image, including when resolution has not happened yet. */
    void retire() const override;
    /** @brief Resolve the publication and wake descriptor readers.
     * @param[in] image Resolved image, or null when native export is unavailable.
     * @pre Called once by the producer, including on failure and shutdown.
     */
    void complete(std::shared_ptr<const common::frames::NativeImage> image);

private:
    mutable std::mutex m_mutex;
    mutable std::condition_variable m_changed;
    std::shared_ptr<const common::frames::NativeImage> m_image;
    bool m_complete = false;
    mutable bool m_retired = false;
};
}
}
}
