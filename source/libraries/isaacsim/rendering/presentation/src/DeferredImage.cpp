// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/rendering/presentation/DeferredImage.hpp>
#include <nlohmann/json_fwd.hpp>

#include <memory>
#include <mutex>
#include <utility>

namespace isaacsim
{
namespace rendering
{
namespace presentation
{
nlohmann::json DeferredImage::describe() const
{
    std::shared_ptr<const common::frames::NativeImage> image;
    {
        std::unique_lock<std::mutex> lock(m_mutex);
        m_changed.wait(lock, [&] { return m_complete; });
        image = m_image;
    }
    return image ? image->describe() : nlohmann::json(nullptr);
}

void DeferredImage::retire() const
{
    std::lock_guard<std::mutex> lock(m_mutex);
    m_retired = true;
    if (m_image)
    {
        m_image->retire();
    }
}

void DeferredImage::complete(std::shared_ptr<const common::frames::NativeImage> image)
{
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        if (m_retired && image)
        {
            image->retire();
        }
        m_image = std::move(image);
        m_complete = true;
    }
    m_changed.notify_all();
}
}
}
}
