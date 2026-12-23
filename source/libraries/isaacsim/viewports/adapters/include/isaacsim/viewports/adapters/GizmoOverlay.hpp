// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/viewports/adapters/Export.h>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/visualizers/VisualizerManager.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace isaacsim
{
namespace viewports
{
namespace adapters
{
/** @brief Portable translation handles composed using calibration from the displayed capture.
 * Screen-space objects use normalized coordinates; world-space objects require a captured camera.
 * Dragging preserves the initial clip-depth plane. This presenter does not claim depth occlusion.
 */
class ISAACSIM_VIEWPORTS_ADAPTERS_API GizmoOverlay final : public visualizers::VisualizerBackend
{
public:
    /**
     * @brief Borrow the authoring manager; overlay lifetime never keeps the manager alive.
     * @param[in] visualizers Manager that owns the scene.
     * @param[in] scene Visualizer name.
     * @param[in] owner Session identifier used for edits.
     * @throws std::invalid_argument If @p visualizers is null, or @p scene or @p owner is empty.
     */
    GizmoOverlay(std::shared_ptr<visualizers::VisualizerManager> visualizers,
                 std::string scene,
                 std::string owner = "debug");
    /**
     * @brief Cancel an unfinished edit, as cancel() does, discarding any exception it throws.
     * @details Nothing is logged, so an error from VisualizerManager::cancelEdit() is lost; call cancel() or close()
     * first to observe it.
     */
    ~GizmoOverlay() override;
    /** @return Object with `type` `"overlay"`, `depth_occlusion` false and `interaction` `"translation"`. */
    manager::Metadata describe() const override;
    /** @brief Ignore scene updates; compose() reads the scene from the visualizer manager. */
    void replaceScene(const manager::Metadata& objects) override;
    /** @brief Ignore demand; the overlay draws only into images passed to compose(). */
    void setDemand(bool visible, uint32_t width, uint32_t height) override;
    /** @brief Cancel an unfinished edit, as cancel() does. */
    void close() override;
    /**
     * @brief Draw into an owned RGBA8 copy without changing the retained source image.
     * @param[in] frame Frame that supplies the camera.
     * @param[in] pixels CPU uint8 array of shape (height, width, 4), with each dimension in [1, 16384].
     * @return Copy of @p pixels with the handles drawn.
     * @throws std::invalid_argument If @p pixels has another shape, type or device, or manager::validateFrame()
     *         rejects @p frame.
     * @throws std::runtime_error If the visualizer manager has been released.
     * @throws manager::ResourceNotFound If the scene is not registered.
     */
    common::array::Array compose(const manager::ViewportFrame& frame, const common::array::Array& pixels);
    /**
     * @brief Consume normalized down/move/up/cancel input, returning whether navigation should ignore it.
     * @details Errors from VisualizerManager::beginEdit(), updateEdit() and commitEdit() propagate.
     * "down" within 12 pixels of a handle drawn by the last compose() begins an edit; "move" updates its preview;
     * "up" commits it; "cancel" cancels it.
     * @param[in] event "down", "move", "up" or "cancel".
     * @param[in] x Normalized horizontal coordinate.
     * @param[in] y Normalized vertical coordinate.
     * @return True when an edit is active or was started, ended or canceled by this event.
     * @throws std::invalid_argument If @p event is not one of the four events, a coordinate is not finite, or a
     *         world-space drag has no captured camera or cannot be unprojected.
     * @throws std::runtime_error If the visualizer manager has been released.
     */
    bool pointer(const std::string& event, double x, double y);
    /** @brief Cancel an unfinished preview without writing scene properties. */
    void cancel();
    /**
     * @brief Describe projected, hittable objects from the last displayed capture.
     * @return Object mapping each object drawn by the last compose() to its normalized `position` and its scene
     *         `object`.
     */
    manager::Metadata getHandles() const;

private:
    class State;
    std::unique_ptr<State> m_state;
};
}
}
}
