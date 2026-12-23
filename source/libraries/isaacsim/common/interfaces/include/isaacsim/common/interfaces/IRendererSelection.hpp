// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <isaacsim/common/interfaces/Types.hpp>

#include <string>
#include <vector>

namespace isaacsim
{
namespace common
{
namespace interfaces
{

/**
 * @brief Optional renderer capability for shared selection outlines.
 * @details Selection is presentation state shared by the renderer's views; it does not author scene attributes.
 * Implementations accept calls from any thread and apply updates on their rendering thread. The host must request
 * a presentation frame when paused. A replacement renderer starts with an empty selection; its owner restores it.
 */
class IRendererSelection
{
public:
    /** @brief Destroy the selection capability. */
    virtual ~IRendererSelection() = default;

    /**
     * @brief Return whether this renderer implements selection outlines.
     * @return True when selection outlines are supported.
     */
    virtual bool supportsSelectionOutline() const
    {
        return false;
    }

    /**
     * @brief Replace the selected prim paths for subsequent rendered frames.
     * @param[in] paths Absolute prim paths; duplicates have no effect and an empty list clears selection.
     * @return Success when queued, eInvalidArgument for invalid paths, or eNotSupported for an unsupported renderer.
     */
    virtual Result<void> setSelectionOutline(const std::vector<std::string>& /* paths */)
    {
        return Unexpected(Status{ StatusCode::eNotSupported, "Renderer does not support selection outlines", {} });
    }
};

} // namespace interfaces
} // namespace common
} // namespace isaacsim
