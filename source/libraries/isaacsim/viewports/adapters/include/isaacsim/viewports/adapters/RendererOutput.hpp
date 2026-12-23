// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/interfaces/IData.hpp>
#include <isaacsim/viewports/adapters/Export.h>
#include <isaacsim/viewports/manager/Frame.hpp>
#include <isaacsim/viewports/manager/ViewportManager.hpp>

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>

namespace isaacsim
{
namespace viewports
{
namespace adapters
{
/**
 * @brief Borrowed image subscription; closing it never stops the independently owned simulation.
 * @details Subclassing outside this module is not supported: the shared state of derived outputs is private to it.
 */
class ISAACSIM_VIEWPORTS_ADAPTERS_API RendererOutput : public manager::ViewportConnection
{
public:
    /** @brief Returns the newest frame, or std::nullopt when none is available. */
    using FrameReader = std::function<std::optional<manager::ViewportFrame>()>;
    /** @brief Receives visibility, width and height in pixels. */
    using DemandWriter = std::function<void(bool, uint32_t, uint32_t)>;
    /**
     * @brief Serialize reading and optional demand authoring for a declared memory domain.
     * @param[in] read Reader of the newest frame; an empty reader reports no frame.
     * @param[in] demand Writer that receives demand, or empty when the producer ignores it.
     * @param[in] memory Memory domain that describe() reports before the first frame, such as "cpu" or "cuda". It is
     *            not validated; each frame read replaces it with the frame's own domain.
     */
    RendererOutput(FrameReader read, DemandWriter demand = {}, std::string memory = "cpu");
    /** @brief Release the reader and demand writer without calling them; close() is not called. */
    ~RendererOutput() override;
    /** @return Object with `type` `"image"`, the `memory` domain, and whether demand can `resize` output. */
    manager::Metadata describe() const override;
    /**
     * @brief Read the newest frame through the reader, serialized with close() and demand.
     * @return The frame, or std::nullopt after close() or when the reader has none. Errors from the reader propagate.
     */
    std::optional<manager::ViewportFrame> readFrame() override;
    /**
     * @brief Forward demand to the demand writer; does nothing after close() or without a writer.
     * @param[in] visible Whether any viewport is visible.
     * @param[in] width Width in pixels, in [1, 8192].
     * @param[in] height Height in pixels, in [1, 8192].
     * @throws std::invalid_argument If a dimension is outside [1, 8192].
     */
    void setDemand(bool visible, uint32_t width, uint32_t height) override;
    /** @brief Stop reading and, when a demand writer exists, send it one hidden demand. Idempotent. */
    void close() override;
    /** @brief Whether close() has taken effect; never waits for a running read or demand callback. */
    [[nodiscard]] bool isClosed() const;
    /**
     * @brief Describe an opt-in backend preview.
     * @param[in] sourceName Render variable source name, such as "DepthSD" or "NormalSD".
     * @param[in] sourceType Render variable source type.
     * @return Object with `data_type` and `description` for raw depth, distance and normal outputs, or an empty
     *         object when frames are displayed unmodified.
     */
    static manager::Metadata describePreview(const std::string& sourceName, const std::string& sourceType = "raw");
    /**
     * @brief Convert a retained frame for display without modifying its raw pixels.
     * @param[in] frame Frame to convert.
     * @param[in] sourceName Render variable source name.
     * @param[in] sourceType Render variable source type.
     * @return CPU pixels; depth, distance and normal previews are float32 arrays of shape (height, width, 3).
     * @throws std::invalid_argument If the pixel shape does not match the preview.
     * @throws std::runtime_error If the frame has no pixel array.
     */
    static common::array::Array previewPixels(const manager::ViewportFrame& frame,
                                              const std::string& sourceName,
                                              const std::string& sourceType = "raw");

protected:
    /** @brief Lock, closed flag, last demand size, memory domain, reader and demand writer; defined in the source. */
    class State;
    /** @brief State that the module's derived outputs share; never null. */
    std::unique_ptr<State> m_state;
};
/** @brief Consume renderer-independent frames using only a simulation data context. */
class ISAACSIM_VIEWPORTS_ADAPTERS_API ContextOutput : public RendererOutput
{
public:
    /** @brief Close the output, as close() does, releasing the borrowed context. */
    ~ContextOutput() override;
    /**
     * @brief Borrow data access and an output identity; never create or stop a renderer.
     * @param[in] context Simulation data context.
     * @param[in] renderVar Absolute render variable prim path.
     * @param[in] product Absolute render product prim path.
     * @throws std::invalid_argument If @p context is null, or @p renderVar or @p product is empty.
     * @throws common::interfaces::StatusError If the render variable's sourceName or the product's resolution cannot
     *         be read.
     */
    ContextOutput(std::shared_ptr<common::interfaces::IData> context, std::string renderVar, std::string product);
    /**
     * @brief Read the frame of the newest publication of the RenderVar, serialized with close() and selectRenderVar().
     * @details The frame is retained, so later reads return it without reading the payload again until the context
     * publishes another identity.
     * @return The frame, or std::nullopt after close(), before the first publication, when its payload is no longer
     *         retained, or when the context advanced between the reads of the identity and the payload.
     * @throws common::interfaces::StatusError If the context rejects a read for another reason, or the payload carries
     *         a render error that the producer reported, with the producer's message.
     * @throws std::invalid_argument If the publication metadata, timestamps or payload are malformed.
     */
    std::optional<manager::ViewportFrame> readFrame() override;
    /**
     * @brief Read another RenderVar of the same product from the next read on; waits for a running read.
     * @details The caller validates @p renderVar; this does not read the context. The retained frame is dropped,
     * since every RenderVar of a product publishes at the same ordinals.
     * @param[in] renderVar Absolute render variable prim path.
     * @throws std::invalid_argument If @p renderVar is empty.
     */
    void selectRenderVar(std::string renderVar);
    /** @brief Stop reading, drop the retained frame and release the borrowed context. Idempotent. */
    void close() override;

private:
    class State;
    std::unique_ptr<State> m_contextState;
};
/** @brief Attach camera calibration resolved for the exact retained capture identity. */
class ISAACSIM_VIEWPORTS_ADAPTERS_API CameraOutput final : public RendererOutput
{
public:
    /** @brief Returns the calibration of a frame's capture, or std::nullopt when it has none. */
    using CameraReader = std::function<std::optional<manager::CameraSnapshot>(const manager::ViewportFrame&)>;
    /**
     * @brief Own a borrowed subscription and a capture-specific camera reader.
     * @param[in] output Subscription that supplies frames, demand and picking; close() also closes it.
     * @param[in] camera Reader that returns the calibration of each frame.
     * @throws std::invalid_argument If @p output or @p camera is empty.
     */
    CameraOutput(std::shared_ptr<manager::ViewportConnection> output, CameraReader camera);
    /** @brief Release the wrapped output and camera reader without closing the wrapped output. */
    ~CameraOutput() override;
    /**
     * @brief Read the wrapped output's frame and attach the camera that the reader returns for it.
     * @return The frame with its camera, or std::nullopt after close() or when the wrapped output has none.
     * @throws std::invalid_argument If manager::validateFrame() rejects the frame with its camera attached.
     *         Errors from the wrapped output and the camera reader propagate.
     */
    std::optional<manager::ViewportFrame> readFrame() override;
    /** @return The wrapped output's picking capabilities, or none after close(). */
    manager::Metadata pickingCapabilities() const override;
    /**
     * @brief Forward a pick request to the wrapped output.
     * @param[in] request Pick request.
     * @return The wrapped output's result.
     * @throws std::runtime_error If this output is closed. Errors from the wrapped output propagate.
     */
    manager::Metadata pick(const manager::Metadata& request) override;
    /**
     * @brief Stop reading, send the hidden demand, then close the wrapped output, also when the demand fails.
     * @details Idempotent. An error from the hidden demand propagates after the wrapped output is closed; if closing
     * the wrapped output then fails too, that error propagates instead.
     */
    void close() override;

private:
    class State;
    std::unique_ptr<State> m_cameraState;
};
}
}
}
