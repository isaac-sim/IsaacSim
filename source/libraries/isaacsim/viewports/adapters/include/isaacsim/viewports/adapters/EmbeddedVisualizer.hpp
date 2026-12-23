// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <isaacsim/viewports/adapters/Export.h>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
namespace isaacsim
{
namespace viewports
{
namespace adapters
{
/** @brief Embed an independently owned loopback HTTP viewer with optional scene updates. */
class ISAACSIM_VIEWPORTS_ADAPTERS_API EmbeddedVisualizer final : public visualizers::VisualizerBackend
{
public:
    /** @brief Receives each complete scene, keyed by object identifier. */
    using SceneWriter = std::function<void(const manager::Metadata&)>;
    /**
     * @brief Accept an explicit http://127.0.0.1 URL without credentials and optional owned cleanup.
     * @param[in] url http://127.0.0.1 URL with an optional port and no control characters or backslashes.
     * @param[in] replaceScene Writer that receives each complete scene, or empty when the viewer takes no updates.
     * @param[in] close Cleanup run once by the first close().
     * @throws std::invalid_argument If @p url is not an allowed loopback URL.
     */
    EmbeddedVisualizer(std::string url, SceneWriter replaceScene = {}, std::function<void()> close = {});
    /** @brief Release the writer and cleanup without running them; close() is not called. */
    ~EmbeddedVisualizer() override;
    /** @return Object with `type` `"embedded"`, the `url`, and whether the viewer takes `scene_updates`. */
    manager::Metadata describe() const override;
    /**
     * @brief Forward the complete scene to the writer; does nothing after close().
     * @param[in] objects Complete scene objects.
     * @throws std::invalid_argument If there is no writer and @p objects is not empty.
     */
    void replaceScene(const manager::Metadata& objects) override;
    /** @brief Ignore demand; the embedded viewer renders on its own. */
    void setDemand(bool visible, uint32_t width, uint32_t height) override;
    /** @brief Drop the writer and run the cleanup once; later calls do nothing. Errors from the cleanup propagate. */
    void close() override;

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
