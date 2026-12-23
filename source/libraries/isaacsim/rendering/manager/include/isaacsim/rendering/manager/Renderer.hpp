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

#include "isaacsim/rendering/manager/Export.h"

#include <isaacsim/common/interfaces/IParticipant.hpp>
#include <isaacsim/common/interfaces/IRendererSelection.hpp>
#include <isaacsim/common/ovstage/IOrdinalParticipant.hpp>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>

#include <memory>
#include <string>
#include <vector>

namespace isaacsim
{
namespace rendering
{
namespace manager
{

/**
 * @brief Memory that rendered frames are published in.
 */
enum class FrameDevice
{
    /**
     * @brief Host memory.
     */
    eCpu,

    /**
     * @brief Memory of the rendering CUDA device; managed Array access enforces producer readiness.
     */
    eCuda,
};

/**
 * @brief Renderer library, rate, render products, and frame memory of a Renderer participant.
 */
struct RendererConfig
{
    /**
     * @brief Exact frame rate; 60 Hz by default.
     */
    common::interfaces::RationalRate rate{};

    /**
     * @brief Paths of the RenderProduct prims to render, each listed once; may be empty when products are added at
     *        runtime with Renderer::addProduct().
     */
    std::vector<std::string> renderProducts{};

    /**
     * @brief Memory that frames are published in, unless gpuPresentation needs CUDA frames.
     */
    FrameDevice device = FrameDevice::eCpu;

    /** @brief Publish RGBA8 outputs with a DMA-BUF image for local desktop presentation on Linux, when supported.
     * @details A renderer library that exports DMA-BUF images itself, through the
     * ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1 extension or the renderer source's ovrtx.raster.dma_buf_output.v2
     * extension, supplies them in either frame memory. A library built from the renderer source, which answers
     * ovrtx.raster.provider, has no CUDA output: without a DMA-BUF extension, such as OpenGL and Vulkan outside Linux,
     * it keeps device and publishes host pixels, which needs CPU frame storage, since such a library cannot map its
     * frames to CUDA. For any other library, such as the RTX renderer, the participant
     * copies CUDA frames into DMA-BUF images, so it stores frames in CUDA memory regardless of device. The library is
     * loaded when the participant is initialized, so this choice is made then; getConfig() keeps the configured device.
     * The publication keeps its pixels for image/video consumers. Unsupported formats, platforms, or unavailable
     * interop publish the pixels without a native image.
     */
    bool gpuPresentation = false;

    /** @brief Publish pixels beside native images, for browser display, recording and screenshots; true by default.
     * @details Disabling this skips pixel readback of outputs that the renderer library exported as DMA-BUF images:
     * their frames carry an empty pixel array and the native image. When every product of a render presents natively,
     * a library with the ISAACSIM_RENDERING_DMA_BUF_OUTPUT_V1 extension is also told that the render needs no host
     * pixels (ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY), so it may skip producing them; the renderer source's extension is
     * only told to export, and keeps them. Outputs without such an image, including images copied from CUDA frames and
     * outputs whose export failed, still publish pixels; an output whose host pixels the library skipped publishes an
     * error row for that frame instead, as does one rendered after the library rejected an export selection.
     * makeRenderer() rejects disabling it without gpuPresentation.
     */
    bool cpuReadback = true;

    /**
     * @brief Inputs of explicit prims, beyond the transforms of the physics bodies, that the renderer reads from the
     *        host when it runs in a process that joins another's simulation, such as light or material inputs, or the
     *        visibility, that the host's run changes; see Renderer::getNativeInputs().
     * @details makeRenderer() rejects an input with no prims, a prim path that is not absolute, and an attribute name
     * that is empty, contains `*` or starts with `_` or `usd-`.
     */
    std::vector<common::ovstage::NativeInput> inputs{};

    /**
     * @brief The renderer library and its settings, such as the RTX renderer's
     * isaacsim::rendering::full::rtx::RtxConfig; required.
     */
    std::shared_ptr<const registration::ProviderConfig> providerConfig{};
};

/**
 * @class Renderer
 * @brief Simulation participant that renders RenderProducts at a fixed rate or on producer publications.
 * @details Attach it to a simulation hosted on an OVStage stage. Before time zero the renderer attaches to the stage
 * and, in fixed-rate mode, renders the initial state. Reactive mode waits for a producer publication, including
 * a publication at time zero; the unconditional bootstrap activation alone does not render. Each render reads the
 * stage as of its input ordinal, including camera and scene changes written by other participants, and publishes
 * one frame per RenderVar at its output ordinal.
 *
 * Frames are published as product-qualified multi-array attributes on their RenderVars, with separately readable
 * publication metadata. Context reads return retained pixel arrays that remain valid across later renders and
 * renderer shutdown. Native OVRTX image resources remain owned by the producer process.
 *
 * A pick request written to a RenderProduct's g_kPickRequestAttribute is answered in the product's
 * g_kPickResultAttribute once the renderer returns its hits, normally at the next rendered frame; see requestPick() and
 * readPick(). Reactive attachment requires a selected producer publication to render and service pending picks.
 * Owner writes and unselected producers do not trigger it. A request with an invalid region is answered with no hits.
 *
 * The renderer comes from the library that RendererConfig::providerConfig names, which implements the OVRTX C ABI. It
 * is loaded when first needed and stays loaded. Renderers of different libraries render in one process, each library
 * with its own renderer system.
 *
 * A host that is not backed by OVStage rejects this native-only participant when it is attached.
 * A participant is initialized once, keeps its first renderer failure, and keeps the stage until close() succeeds.
 */
class ISAACSIM_RENDERING_MANAGER_API Renderer final : public common::interfaces::IParticipant,
                                                      public common::interfaces::IRendererSelection,
                                                      public common::ovstage::IOrdinalParticipant
{
public:
    /** @brief Release retained arrays and detach a renderer that was not closed. */
    ~Renderer() override;
    /** @brief Allow the host to schedule rendering from selected producer publications. */
    bool supportsReactiveActivation() const noexcept override;
    /**
     * @brief Report the inputs a renderer in a process that joins another's simulation reads from the host before each
     * frame: the local transforms (`omni:xform`, `omni:resetXformStack`) of the physics bodies of its stage, listed at
     * initialization (isaacsim::usd::ovstage::readPhysicsBodyPaths()), then RendererConfig::inputs.
     * @details Kinematic bodies are listed; bodies with `physics:rigidBodyEnabled` false are not, as physics never
     * writes their transforms. Flags that are not one boolean per body, or cannot be read, leave every body listed,
     * with a warning. The bodies are resolved once: bodies that the host spawns later are not read. Static prims,
     * render-product cameras included, are not read. A renderer in the host's process ignores these.
     * @return The inputs; before initialization, only RendererConfig::inputs.
     */
    std::vector<common::ovstage::NativeInput> getNativeInputs() const override;
    /** @brief Enable or suspend a registered product at the next render; thread-safe.
     * @param[in] product Registered RenderProduct path.
     * @param[in] enabled True to render the product, false to suspend it.
     * @throws std::invalid_argument If the product is not registered.
     */
    void setProductEnabled(const std::string& product, bool enabled);
    /** @brief Enable or disable native texture export for a product at the next render; thread-safe.
     * @details This does not alter rendering. With RendererConfig::cpuReadback disabled, outputs the renderer library
     * exports skip pixel readback while export is enabled. Export needs CUDA frame storage,
     * RendererConfig::gpuPresentation, or a renderer library that exports DMA-BUF images; for a participant with
     * neither of the first two, enabling loads the library to check. A library that
     * offers its DMA-BUF output only once its renderer system is initialized is reported as not exporting until a
     * renderer of it was created, such as by initializing this participant. An initialized participant answers with
     * the output it selected when it was initialized; a retry can succeed only before initialization or after
     * re-initialization. A library built from the renderer source without DMA-BUF export, such as OpenGL and Vulkan
     * outside Linux, passes this check; its frames then publish pixels without native images.
     * @param[in] product Registered RenderProduct path.
     * @param[in] enabled True to export native textures, false to stop exporting them.
     * @throws std::invalid_argument If the product is not registered, or when enabling export on a participant that
     * cannot export: CPU frames without gpuPresentation, from a library that exports no DMA-BUF images or does not
     * load.
     */
    void setProductGpuPresentation(const std::string& product, bool enabled);
    /** @brief Register an existing runtime product, initially disabled; thread-safe and idempotent.
     * @param[in] product Absolute RenderProduct path.
     * @throws std::invalid_argument If the path is not absolute or contains a NUL character.
     */
    void addProduct(const std::string& product);
    /** @brief Unregister a product; release its retained output on the next render or close.
     * @details Removal does not trigger a reactive renderer. Publish a selected trigger to retire resources before
     * close. Vulkan and OpenGL release their resources for the product at the next step that renders another
     * product; after the last product is removed, no step runs and they stay until then or until close.
     * @param[in] product RenderProduct path; an unregistered path is accepted.
     */
    void removeProduct(const std::string& product);

    /** @brief Return whether the library draws renderer-owned selection outlines, as its settings report. */
    bool supportsSelectionOutline() const override;
    /**
     * @brief Queue a replacement selection for the next render; thread-safe, including before initialization.
     * @param[in] paths Absolute prim paths; an empty list clears selection.
     * @return Success when queued, eNotSupported when the library draws no selection outlines, or eInvalidArgument
     *         for invalid paths.
     */
    common::interfaces::Result<void> setSelectionOutline(const std::vector<std::string>& paths) override;
    /** @brief Copying is disabled. */
    Renderer(const Renderer&) = delete;
    /** @brief Copy assignment is disabled. */
    Renderer& operator=(const Renderer&) = delete;

    /**
     * @brief Gets the frame rate, reduced to lowest terms.
     *
     * @return The rate.
     */
    common::interfaces::RationalRate getRate() const;

    /**
     * @brief Gets the configuration, with the rate reduced to lowest terms.
     *
     * @return The configuration.
     */
    const RendererConfig& getConfig() const;

    /**
     * @brief Replaces the settings of the renderer library; thread-safe.
     * @details An attached renderer applies them before its next render, waiting for a render in progress; otherwise
     * they are applied when the renderer is created. getConfig() keeps the configuration the participant was created
     * with.
     * @param[in] config Settings of the current settings' type that name their library: the same name, with absolute
     * paths resolved, or another name of the loaded file the renderer uses, as the platform loader finds it. Settings
     * of another type are rejected, since they would not reset what the current settings set. Nothing is loaded to
     * check.
     * @return Success; StatusCode::eInvalidArgument for null settings, settings of another type, or another library;
     * or the library's failure, which keeps the current settings.
     */
    common::interfaces::Result<void> setProviderConfig(std::shared_ptr<const registration::ProviderConfig> config);

    /** @brief Returns the settings of the renderer library last set; thread-safe. */
    std::shared_ptr<const registration::ProviderConfig> getProviderConfig() const;

    /** @brief Return the currently registered render products, including disabled products. */
    std::vector<std::string> getRenderProducts() const;

    /**
     * @brief Gets the time of the next frame at the configured rate.
     *
     * @return The time in nanoseconds.
     */
    common::interfaces::Result<common::interfaces::Timestamp> getNextActivationTime() const override;

    /**
     * @brief Detaches the renderer from the stage; published frames stay readable while referenced.
     *
     * @return Success, or the renderer's failure, after which the stage must stay open.
     */
    common::interfaces::Result<void> close() override;

    /**
     * @brief Attach the renderer and, for fixed-rate scheduling, publish the initial frame.
     *
     * @param[in] initialization Stage and ordinals of the initialization.
     *
     * @return Success; StatusCode::eInvalidArgument for invalid ordinals; StatusCode::ePreconditionFailed if
     * initialization was already attempted; or the renderer's failure, which is kept.
     */
    common::interfaces::Result<void> initializeNative(const common::ovstage::NativeInitialization& initialization) override;

    /**
     * @brief Renders the stage as of the input ordinal, answers a pending pick, and publishes the frames.
     * @details While run access is registered on the stage (isaacsim::usd::ovstage::runInputId() is nonzero), the
     * renderer declares the activation's input start to a library that offers ovrtx.raster.input_window.v1, which
     * assumes the host sealed no other writer's rows at the renderer's earlier output ordinals, as the simulation
     * guarantees during a run. A host that drives this method directly declares nothing unless it registered run
     * access on the stage; a host that did must seal no other writer's rows at the renderer's output ordinals.
     *
     * @param[in] activation Ordinals and time of the frame; times must start at zero and follow the elapsed time.
     *
     * @return True if frames, output errors or pick answers were published; false for an activation without output.
     * StatusCode::eInvalidArgument for inconsistent coordinates;
     * StatusCode::ePreconditionFailed before initialization; or the renderer's failure.
     */
    common::interfaces::Result<bool> executeNative(const common::ovstage::NativeActivation& activation) override;

    /**
     * @brief Reports that each output wrote only through the participant's isaacsim::usd::ovstage::WorldState: frames,
     * output errors and pick answers.
     * @details The renderer reads the stage and makes no native write to it, so a simulation does not count its
     * outputs as scene changes that another renderer of the stage must read.
     * @return common::ovstage::NativeOutputWrites::eWorldStateOnly.
     */
    common::ovstage::NativeOutputWrites lastOutputWrites() const noexcept override;

private:
    friend ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<std::shared_ptr<Renderer>> makeRenderer(
        const RendererConfig& config);
    class Impl;
    explicit Renderer(std::unique_ptr<Impl> implementation);
    std::unique_ptr<Impl> m_impl;
};

/**
 * @brief Creates a Renderer participant.
 * @details The renderer is created when the participant is initialized, so creation needs neither a GPU nor the
 * renderer library.
 *
 * @param[in] config Renderer library, rate, render products, and frame memory.
 *
 * @return The participant; or StatusCode::eInvalidArgument for a non-positive rate, a repeated or empty product path,
 * a missing provider config or library name, or cpuReadback disabled without gpuPresentation. An empty product list
 * is accepted and creates a renderer that waits for Renderer::addProduct().
 */
ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<std::shared_ptr<Renderer>> makeRenderer(
    const RendererConfig& config);

/**
 * @brief Registers the USD schemas of a renderer library with the process before the first stage reads them.
 * @details Renderer libraries define USD schemas for their settings. Call this before the first OVStage stage of the
 * process is created or populated; a later call has no effect, and the renderer then logs that its schemas are missing
 * and uses no schema fallback values. The Python module of each renderer library calls it when imported.
 *
 * @param[in] library Names and opens the renderer library.
 * @return Success; StatusCode::eInvalidArgument if the library is not named; or StatusCode::eNotFound if it cannot be
 * loaded.
 */
ISAACSIM_RENDERING_MANAGER_API common::interfaces::Result<void> registerRendererSchemas(
    const registration::ProviderConfig& library);

/**
 * @brief Releases the renderer systems that the process keeps once a Renderer has created a renderer.
 * @details Renderers cannot be torn down reliably during process exit, so call this before the process exits, after
 * every Renderer is closed and its frames are released. It also destroys the renderers that closed Renderers
 * left idle for the next one. Renderers initialized afterwards fail with
 * StatusCode::ePreconditionFailed, since the system cannot be started again in the same process. This holds even
 * when no renderer was created yet: only the shutdown step is skipped then, so an early call still disables
 * renderers of every library for the rest of the process. Calling it again has no effect. The Python module calls it
 * when the interpreter exits.
 */
ISAACSIM_RENDERING_MANAGER_API void releaseRendererSystem();

} // namespace manager
} // namespace rendering
} // namespace isaacsim
