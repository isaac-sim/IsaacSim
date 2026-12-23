// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#pragma once

#include <isaacsim/common/array/Array.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>

#include <cstdint>
#include <functional>
#include <future>
#include <memory>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{

/**
 * @brief Maximum number of dimensions of a rendered image; a frame descriptor holds no more.
 */
constexpr size_t g_kMaxImageDimensions = 4;

/**
 * @brief Rendered memory of one RenderVar, released when the last reference goes away.
 * @details The layout follows DLPack without depending on a DLPack header, so renderer backends and frame consumers
 * can use different DLPack header versions.
 */
struct RenderedImage
{
    RenderedImage() = default;
    RenderedImage(const RenderedImage&) = delete;
    RenderedImage& operator=(const RenderedImage&) = delete;

    ~RenderedImage()
    {
        if (release)
        {
            release();
        }
    }

    // Optional CPU-side producer wait, resolved by the asynchronous publication worker.
    std::function<void()> waitUntilReady{};
    void* data = nullptr;
    uint64_t byteOffset = 0;
    int32_t deviceType = 0;
    int32_t deviceId = 0;
    uint8_t dtypeCode = 0;
    uint8_t dtypeBits = 0;
    uint16_t dtypeLanes = 1;
    std::vector<int64_t> shape{};
    // Element strides; empty for a C-contiguous layout.
    std::vector<int64_t> strides{};
    // Returns the memory to the renderer; called once from the destructor, on any thread.
    std::function<void()> release{};
};

/** @brief Import a retained native image as a read-only array without copying pixels. */
common::interfaces::Result<common::array::Array> importImage(std::shared_ptr<RenderedImage> image,
                                                             std::shared_future<void> ready = {});

/**
 * @brief Rendered memory of one RenderVar prim.
 */
struct RenderedVar
{
    std::string product;
    std::string path;
    // Null when a native image replaces CPU readback.
    std::shared_ptr<RenderedImage> image;
    // DMA-BUF image the renderer library exported itself, or null.
    std::shared_ptr<const common::frames::NativeImage> native{};
    // Why an output with neither pixels nor a native image could not be read, published as its error row.
    std::string error{};
};

/**
 * @brief A pick region of one RenderProduct, in normalized top-left-origin coordinates.
 */
struct PickRegion
{
    std::string product;
    double left = 0.0;
    double top = 0.0;
    double right = 1.0;
    double bottom = 1.0;
};

/**
 * @brief Prims hit by the pick of one RenderProduct, nearest first.
 */
struct PickHits
{
    std::string product;
    std::vector<std::string> paths;
};

/**
 * @brief Everything one render produced.
 */
struct RenderOutput
{
    std::vector<RenderedVar> vars;
    std::vector<PickHits> picks;
    // RenderVars, as (product, RenderVar path), in the newest frame the library returned for each product, including
    // outputs that held no image. A product the step produced no frame for has none. A vector, since Result needs a
    // nothrow move, which std::set does not guarantee.
    std::vector<std::pair<std::string, std::string>> returned;
    // Products the step produced a frame for, whether or not the frame held a RenderVar.
    std::vector<std::string> framed;
};

/**
 * @brief A renderer backend that renders committed states of an attached OVStage stage.
 * @details Calls are serialized by the Renderer; only the release callbacks of rendered images run on other
 * threads.
 */
class RendererBackend
{
public:
    virtual ~RendererBackend() = default;

    /** @brief Set the desired selection on the render thread, before rendering its next frame. */
    virtual void setSelectionOutline(const std::vector<std::string>& paths) = 0;

    /**
     * @brief Attaches a retained native stage, an ovstage_instance_t pointer with shared lifetime.
     */
    virtual common::interfaces::Result<void> attach(std::shared_ptr<void> stage) = 0;

    /**
     * @brief Set where the inputs of the next render start, which a backend may declare to its library before the
     * stage update.
     * @details A declaration states that the ordinals after the previous render and below the start hold only the
     * renderer participant's own outputs, so it assumes the host seals no other writer's rows at those output
     * ordinals, as the simulation guarantees during a run. Pass zero otherwise.
     * @param[in] inputStartOrdinal Inclusive first ordinal of input changes since the renderer participant's previous
     * output, common::ovstage::NativeActivation::inputStartOrdinal; zero when the render has none, as at
     * initialization.
     */
    virtual void setInputWindow(uint64_t inputStartOrdinal)
    {
        static_cast<void>(inputStartOrdinal);
    }

    /**
     * @brief Renders the products as of a sealed ordinal, advancing renderer time by a non-negative delta.
     * @details When the library exports DMA-BUF images, RGBA8 outputs of nativeProducts carry one. Without
     * cpuReadback, such outputs skip pixel mapping, and the library may skip their host pixels; outputs without a
     * native image are mapped, and one that the library does not map while it may skip host pixels, including after it
     * rejected an export selection, carries an error instead.
     */
    virtual common::interfaces::Result<RenderOutput> render(const std::vector<std::string>& products,
                                                            double deltaSeconds,
                                                            uint64_t ordinal,
                                                            const std::vector<PickRegion>& picks,
                                                            const std::set<std::string>& nativeProducts,
                                                            bool cpuReadback) = 0;

    /**
     * @brief Detaches the stage; rendered images stay valid until released.
     */
    virtual common::interfaces::Result<void> detach() = 0;

    /**
     * @brief Replaces the library settings, applying them to an attached renderer between renders; thread-safe.
     * @param[in] config Settings that name the current library path, however it is spelled.
     * @return Success, or the failure, which keeps the current settings.
     */
    virtual common::interfaces::Result<void> configure(std::shared_ptr<const registration::ProviderConfig> config) = 0;

    /**
     * @brief Whether the library presents CPU frames natively; loads it if needed. Thread-safe.
     * @details True for a library with its own DMA-BUF output table, and for a provider built from the renderer
     * source without one, whose frames then present host pixels; an attached renderer answers with the output it
     * selected when it was attached.
     * @return The answer, or the failure to load the library.
     */
    virtual common::interfaces::Result<bool> exportsDmaBuf() = 0;
};

/**
 * @brief Creates the OVRTX renderer backend; the GPU renderer itself is created by attach().
 * @param[in] device Memory that frames are published in.
 * @param[in] gpuPresentation Whether products present natively; attach() then selects CUDA frame storage for a library
 *     that neither offers a DMA-BUF output table nor is a provider built from the renderer source, so presentation can
 *     copy CUDA frames instead.
 * @param[in] config The renderer library and its settings; required, since makeRenderer() rejects null.
 */
std::unique_ptr<RendererBackend> createRendererBackend(FrameDevice device,
                                                       bool gpuPresentation,
                                                       std::shared_ptr<const registration::ProviderConfig> config);

#if defined(__linux__)
/** @brief CPU-wait a retained SDK CUDA event without enqueueing a GPU dependency. */
void waitForCudaImage(uintptr_t event);
#endif

} // namespace details
} // namespace manager
} // namespace rendering
} // namespace isaacsim
