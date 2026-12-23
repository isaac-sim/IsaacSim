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

// The OpenGL renderer behind the shared provider core. The core reads and validates the stage and calls these
// functions on its renderer (src/provider/renderer_interface.h and the headers it names in the patched renderer
// source). The core hands renderers the scene as a SceneReadContext (ovr_set_scene_inputs) and keeps no values in its
// own private stage, while lite.gl's GL renderer reads an OVStage instance. So the renderer keeps its own private
// stage, a SceneMirror that it fills from the context, and lite.gl renders that stage at the mirror's private ordinals.
//
// A render at a core ordinal that no refresh published mirrors the complete snapshot first; transform and material
// refreshes write only what changed and refresh lite.gl's resident scene in place. publishedOrdinal maps the core
// ordinal of the last update to the private ordinal that holds it.
//
// Physics journals and transform-only steps take the core's direct publication: after a render, DirectBindings binds
// lite.gl's resident meshes and lights to the core's transform graph, and a publication sends their worlds to lite.gl
// without touching the private stage. Its transform rows then lag lite.gl's resident scene, so the next mirror update
// compares the whole scene and brings lite.gl back to the stage it wrote. Effects lite.gl does not draw (global
// illumination, reflections, area shadows, wireframe, mesh edges, debug lines and selection outlines) keep the values
// the core sets, so reads return them, and change nothing in the image.

#include "DirectScene.hpp"
#include "SceneMirror.hpp"
#include "Worker.hpp"
#include "details/LiteGl.h"
#include "details/TextureExport.hpp"
#include "details/gl/GlLog.h"

#include <gl_core/gl_log.h>
#include <isaacsim/rendering/presentation/DmaBufImage.hpp>
#include <ovr/area_shadows.h>
#include <ovr/backend.h>
#include <ovr/debug_lines.h>
#include <ovr/filterable_area_shadows.h>
#include <ovr/frame.h>
#include <ovr/gi_visibility_reuse.h>
#include <ovr/host_byte_storage.h>
#include <ovr/indirect_lighting.h>
#include <ovr/interop/dma_buf.h>
#include <ovr/render_effects.h>
#include <provider/debug_lines.h>
#include <provider/frame_storage.h>
#include <provider/lighting/camera_exposure.h>
#include <provider/materials/material_session.h>
#include <provider/render_output.h>
#include <provider/render_settings.h>
#include <provider/renderer_interface.h>
#include <provider/scene/renderer_updates.h>
#include <provider/selection_metadata.h>
#include <provider/selection_state.h>
#include <provider/source/scene_read_context.h>
#include <provider/source/scene_reader_context.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#if defined(__linux__)
#    include <sys/ioctl.h>
#    include <sys/mman.h>

#    include <unistd.h>

#    include <linux/dma-buf.h>
#endif

namespace
{
using isaacsim::rendering::lite::gl::adapter::DirectBindings;
using isaacsim::rendering::lite::gl::adapter::MirrorUpdate;
using isaacsim::rendering::lite::gl::adapter::RefreshScope;
using isaacsim::rendering::lite::gl::adapter::SceneMirror;
using isaacsim::rendering::lite::gl::adapter::Worker;
using isaacsim::rendering::presentation::DmaBufImage;

/** @brief Format modifier of a linear DMA-BUF allocation (DRM_FORMAT_MOD_LINEAR). */
constexpr uint64_t g_kDrmModifierLinear = 0;
/** @brief DRM_FORMAT_ABGR8888: RGBA8 bytes in memory order on little endian. */
constexpr uint32_t g_kDrmFormatAbgr8888 = 0x34324241;

std::mutex g_errorMutex;
std::string g_error;

/** @brief Record the last error, which ovgl_get_last_error() reports. */
void setError(std::string message)
{
    std::lock_guard<std::mutex> lock(g_errorMutex);
    g_error = std::move(message);
}

/** @brief A failed result whose message is @p message. */
ovgl_result_t fail(std::string message)
{
    setError(std::move(message));
    return { 1 };
}

/** @brief The message of lite.gl's last error; read it on the thread that made the failing call. */
std::string liteGlError(const char* operation)
{
    const ovx_string_t error = liteGlGetLastError();
    return std::string(operation) + ": " + std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
}

/** @brief Color storage of a frame lite.gl exported as a DMA-BUF image, with the host pixels rendered beside it. */
class DmaBufColorStorage final : public ovr::ColorStorage, public ovr::DmaBufColor
{
public:
    DmaBufColorStorage(std::shared_ptr<const DmaBufImage> image, std::vector<uint8_t> pixels)
        : m_image(std::move(image)), m_pixels(std::move(pixels))
    {
    }

    bool wait(uint64_t timeoutNs) const override
    {
        static_cast<void>(timeoutNs);
        if (!m_image->waitUntilReady())
        {
            throw std::runtime_error("Rendering the exported lite.gl image failed");
        }
        return true;
    }

    void copyToHost(std::span<uint8_t> destination) const override
    {
        const uint64_t rowBytes = uint64_t{ m_image->width } * 4;
        if (destination.size() != rowBytes * m_image->height)
        {
            throw std::invalid_argument("The destination does not match the exported lite.gl image");
        }
        wait(UINT64_MAX);
        if (m_pixels.size() == destination.size())
        {
            std::memcpy(destination.data(), m_pixels.data(), destination.size());
            return;
        }
#if defined(__linux__)
        // Without host pixels, read a linear allocation through the descriptor.
        if (m_image->modifier != g_kDrmModifierLinear)
        {
            throw std::runtime_error("A tiled lite.gl image without host pixels cannot be copied");
        }
        void* mapped = mmap(nullptr, m_image->size, PROT_READ, MAP_SHARED, m_image->descriptor, 0);
        if (mapped == MAP_FAILED)
        {
            throw std::runtime_error("Could not map the exported lite.gl image");
        }
        dma_buf_sync sync{ DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ };
        static_cast<void>(ioctl(m_image->descriptor, DMA_BUF_IOCTL_SYNC, &sync));
        for (uint32_t row = 0; row < m_image->height; ++row)
        {
            std::memcpy(destination.data() + row * rowBytes,
                        static_cast<const uint8_t*>(mapped) + m_image->offset + uint64_t{ row } * m_image->stride,
                        rowBytes);
        }
        sync.flags = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
        static_cast<void>(ioctl(m_image->descriptor, DMA_BUF_IOCTL_SYNC, &sync));
        munmap(mapped, m_image->size);
#else
        throw std::runtime_error("A lite.gl image without host pixels cannot be copied");
#endif
    }

    ovr::ExportedDmaBuf exportDmaBuf() const override
    {
        wait(UINT64_MAX);
        return exportDmaBufDeferred();
    }

    ovr::ExportedDmaBuf exportDmaBufDeferred() const override
    {
        if (m_image->offset != 0)
        {
            throw std::runtime_error("The exported lite.gl image has a nonzero offset");
        }
        ovr::ExportedDmaBuf exported;
#if defined(__linux__)
        // The caller owns and closes the descriptor; the image keeps its own.
        exported.fd = ::dup(m_image->descriptor);
        if (exported.fd < 0)
        {
            throw std::runtime_error("Could not duplicate the exported lite.gl image descriptor");
        }
#else
        throw std::runtime_error("DMA-BUF images are exported only on Linux");
#endif
        exported.width = m_image->width;
        exported.height = m_image->height;
        exported.rowPitchBytes = m_image->stride;
        exported.drmFormat = g_kDrmFormatAbgr8888;
        exported.modifier = m_image->modifier;
        exported.allocationBytes = m_image->size;
        return exported;
    }

    void abandonDmaBuf() override
    {
        m_image->retire();
    }

private:
    std::shared_ptr<const DmaBufImage> m_image;
    std::vector<uint8_t> m_pixels;
};
} // namespace

/** @brief The renderer the provider core drives: lite.gl's GL renderer on its own thread, and the settings it keeps. */
struct ovgl_renderer
{
    /** @brief Runs every GL call; destroyed last, so pending calls finish before the renderer goes away. */
    std::unique_ptr<Worker> worker = std::make_unique<Worker>();
    /** @brief The private stage lite.gl reads; written on the worker only. */
    SceneMirror mirror;
    LiteGlRenderer* gl = nullptr;
    bool dmaBufOutput = false;
    bool largeScene = false;
    ovr::provider::SceneInputs sceneInputs{};
    std::optional<ovstage_ordinal_t> viewportReadOrdinal;
    /** @brief The core ordinal the mirror holds; a render at any other core ordinal mirrors the scene first. */
    std::optional<ovstage_ordinal_t> publishedOrdinal;
    /** @brief The private ordinal that holds publishedOrdinal's scene. */
    ovstage_ordinal_t publishedPrivateOrdinal = 0;
    /** @brief The source ordinal of the scene inputs the mirror last took a complete update from. */
    std::optional<ovstage_ordinal_t> syncedSourceOrdinal;
    /** @brief lite.gl's resident scene bound to the core's transform graph; seeded after renders. */
    DirectBindings direct;
    /** @brief The core's transform graph and visibility for the current step, borrowed from ovr_set_direct_scene. */
    const ovr::scene::TransformState* directTransforms = nullptr;
    const ovr::scene::VisibilityState* directVisibility = nullptr;
    std::span<const uint32_t> directChanged;
    bool directChangedComplete = false;
    /** @brief Whether a direct publication left lite.gl's resident transforms ahead of the private stage's rows. */
    bool directDiverged = false;
    /** @brief The source ordinals of the latest and the previous step's scene inputs. */
    std::optional<ovstage_ordinal_t> currentSourceOrdinal;
    std::optional<ovstage_ordinal_t> previousSourceOrdinal;
    std::vector<ovgl_pick_result_t> picks;
    ovr::RenderEffects renderEffects{};
    bool strictTransformPrecision = false;
    ovr::IndirectLightingOptions indirectLighting{};
    bool screenReflections = false;
    ovr::AreaShadowOptions areaShadows{};
    ovr::FilterableAreaShadowSettings filterableAreaShadows{};
    ovr::GiVisibilityReuseSettings giVisibilityReuse{};
    ovr::Wireframe wireframe{};
    OvrMeshEdgeSettings meshEdges{};
    std::vector<ovr::DebugLine> debugLines;

    /** @brief Run @p call with the GL renderer on the worker; a nonzero lite.gl status fails with its message. */
    template <class Call>
    ovgl_result_t onWorker(const char* operation, Call&& call)
    {
        try
        {
            return worker->run(
                [&]() -> ovgl_result_t
                {
                    const LiteGlResult result = call(gl);
                    return result.status == 0 ? ovgl_result_t{ 0 } : fail(liteGlError(operation));
                });
        }
        catch (const std::exception& error)
        {
            return fail(std::string(operation) + ": " + error.what());
        }
    }
};

namespace
{
/**
 * @brief Bring lite.gl's resident scene to a mirror update; call on the worker.
 * @details A change lite.gl reads only when it builds its scene invalidates it. Other changes refresh materials and
 * transforms in place; a refresh lite.gl cannot apply also invalidates the scene, so the next render rebuilds it from
 * the mirror, which already holds the update.
 */
LiteGlResult applyUpdate(ovgl_renderer_t* renderer, LiteGlRenderer* gl, const MirrorUpdate& update)
{
    if (!update.written)
    {
        if (!renderer->directDiverged)
        {
            return { 0 };
        }
        // Direct publications moved lite.gl's resident scene past the stage rows; re-read them at the same ordinal.
        renderer->directDiverged = false;
        renderer->direct.reset();
        return liteGlRefreshTransforms(gl, update.ordinal).status == 0 ? LiteGlResult{ 0 } : liteGlInvalidateScene(gl);
    }
    // The resident scene moves to a new ordinal, and may change its meshes: seed the bindings again after a render.
    renderer->directDiverged = false;
    renderer->direct.reset();
    if (!update.geometry)
    {
        // A shader input re-resolves every mesh's material; a displayColor change only the meshes it belongs to.
        bool materials = true;
        if (update.materials)
        {
            materials = liteGlRefreshMaterials(gl, update.ordinal).status == 0;
        }
        else if (!update.colorPaths.empty())
        {
            std::vector<const char*> paths;
            paths.reserve(update.colorPaths.size());
            for (const auto& path : update.colorPaths)
            {
                paths.push_back(path.c_str());
            }
            materials = liteGlRefreshMeshMaterials(gl, update.ordinal, paths.data(), paths.size()).status == 0;
        }
        if (materials && liteGlRefreshTransforms(gl, update.ordinal).status == 0)
        {
            return { 0 };
        }
    }
    return liteGlInvalidateScene(gl);
}

/** @brief The scene inputs the core bound for this call; throws when it bound none. */
const ovr::source::SceneReadContext& sceneContext(const ovgl_renderer_t* renderer, const char* operation)
{
    if (!renderer->sceneInputs.context)
    {
        throw std::runtime_error(std::string(operation) +
                                 ": the provider core bound no scene inputs (ovr_set_scene_inputs), so lite.gl cannot "
                                 "read the scene");
    }
    return *renderer->sceneInputs.context;
}

/** @brief Record that the mirror holds the scene of the bound inputs at the core's @p ordinal. */
void publish(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal, ovstage_ordinal_t privateOrdinal)
{
    renderer->publishedOrdinal = ordinal;
    renderer->publishedPrivateOrdinal = privateOrdinal;
    if (renderer->sceneInputs.context)
    {
        renderer->syncedSourceOrdinal = renderer->sceneInputs.context->readOrdinal();
    }
}

/**
 * @brief After a failure, forget what the mirror published and revoke direct publication.
 * @details lite.gl's resident scene may no longer match the core's step, so the next render mirrors the complete scene
 * and seeds the direct bindings again.
 */
void forget(ovgl_renderer_t* renderer);

/** @brief Forget what the mirror published, so the next render mirrors the complete scene. */
void unpublish(ovgl_renderer_t* renderer)
{
    renderer->publishedOrdinal.reset();
    renderer->syncedSourceOrdinal.reset();
}

void forget(ovgl_renderer_t* renderer)
{
    unpublish(renderer);
    renderer->direct.reset();
}

/**
 * @brief Mirror the complete scene unless a refresh already published the core's @p ordinal; call on the worker.
 * @details The core refreshes transforms and materials after a delta and calls no refresh after a full update, so a
 * render at an ordinal no refresh published mirrors the complete snapshot, as the core's renderer contract asks. A
 * failed mirror write leaves the private stage in a state the mirror cannot describe, so the mirror starts over in a
 * new stage.
 * @param[out] privateOrdinal The private ordinal lite.gl renders.
 */
LiteGlResult prepareScene(ovgl_renderer_t* renderer,
                          LiteGlRenderer* gl,
                          const char* operation,
                          ovstage_ordinal_t ordinal,
                          ovstage_ordinal_t* privateOrdinal)
{
    if (renderer->publishedOrdinal == ordinal)
    {
        // The core renders a published ordinal again only when its scene did not change.
        publish(renderer, ordinal, renderer->publishedPrivateOrdinal);
        *privateOrdinal = renderer->publishedPrivateOrdinal;
        return { 0 };
    }
    const auto& context = sceneContext(renderer, operation);
    unpublish(renderer);
    // A failed write left rows the mirror cannot describe: start over in a new stage. A failed read wrote nothing.
    const auto recreate = [&]
    {
        renderer->direct.reset();
        renderer->directDiverged = false;
        ovstage_instance_t* previous = renderer->mirror.recreate();
        const LiteGlResult attached = liteGlAttachOvstage(gl, renderer->mirror.getStage());
        SceneMirror::destroyInstance(previous);
        return attached;
    };
    if (renderer->mirror.isUndescribed())
    {
        const LiteGlResult attached = recreate();
        if (attached.status != 0)
        {
            return attached;
        }
    }
    MirrorUpdate update;
    try
    {
        update = renderer->mirror.mirrorScene(context);
    }
    catch (const std::exception& error)
    {
        if (!renderer->mirror.isUndescribed())
        {
            throw;
        }
        setError(error.what());
        const LiteGlResult attached = recreate();
        if (attached.status != 0)
        {
            return attached;
        }
        update = renderer->mirror.mirrorScene(context);
    }
    const LiteGlResult applied = applyUpdate(renderer, gl, update);
    if (applied.status != 0)
    {
        return applied;
    }
    publish(renderer, ordinal, update.ordinal);
    *privateOrdinal = update.ordinal;
    return { 0 };
}

/**
 * @brief Apply one core step's changes to the mirror and lite.gl in place; call on the worker.
 * @details Valid only while the mirror holds the scene of the step before: the core reports changes since its previous
 * step, so a step the mirror missed, such as one that changed the scene without rendering, needs a complete mirror.
 */
LiteGlResult refreshScene(ovgl_renderer_t* renderer,
                          LiteGlRenderer* gl,
                          const char* operation,
                          ovstage_ordinal_t ordinal,
                          const char* const* paths,
                          size_t count,
                          RefreshScope scope)
{
    const auto& context = sceneContext(renderer, operation);
    const auto synced = renderer->syncedSourceOrdinal;
    // After direct publications the stage's transform rows lag, and the steps they published may have carried
    // values the mirror has not compared: compare the whole scene instead.
    if (!renderer->publishedOrdinal || !synced || renderer->directDiverged ||
        (synced != renderer->currentSourceOrdinal && synced != renderer->previousSourceOrdinal))
    {
        forget(renderer);
        throw std::runtime_error(std::string(operation) +
                                 ": the mirror lacks the previous step's scene; the next render mirrors it whole");
    }
    MirrorUpdate update;
    try
    {
        update = renderer->mirror.refresh(context, paths, count, scope);
    }
    catch (...)
    {
        forget(renderer);
        throw;
    }
    if (update.rebuild)
    {
        forget(renderer);
        throw std::runtime_error(std::string(operation) + ": " + update.reason + "; the next render mirrors the scene");
    }
    const LiteGlResult applied = applyUpdate(renderer, gl, update);
    if (applied.status != 0)
    {
        forget(renderer);
        return applied;
    }
    publish(renderer, ordinal, update.ordinal);
    return { 0 };
}

/** @brief Bind lite.gl's resident scene to the core's transform graph after a render at @p privateOrdinal, if needed.
 */
void seedDirect(ovgl_renderer_t* renderer, LiteGlRenderer* gl, ovstage_ordinal_t privateOrdinal)
{
    const auto* transforms = renderer->directTransforms;
    if (!transforms || renderer->directDiverged ||
        (renderer->direct.isReady(transforms->generation()) && renderer->direct.getPrivateOrdinal() == privateOrdinal))
    {
        return;
    }
    static_cast<void>(renderer->direct.seed(gl, *transforms, renderer->mirror, privateOrdinal));
}

/** @brief Whether @p renderer has a live GL renderer; fails the call otherwise. */
bool live(const ovgl_renderer_t* renderer, ovgl_result_t* result)
{
    if (renderer && renderer->gl)
    {
        return true;
    }
    *result = fail("The lite.gl renderer is not created");
    return false;
}
} // namespace

// Backend identity. The provider core offers its Vulkan-only extension tables, such as vulkan_output.v1, for neither;
// its DMA-BUF output tables are offered for every backend on Linux.

namespace ovr
{
const char* backendName(BackendKind kind) noexcept
{
    switch (kind)
    {
    case BackendKind::Vulkan:
        return "vulkan";
    case BackendKind::Metal:
        return "metal";
    default:
        return "opengl";
    }
}

BackendKind defaultBackend() noexcept
{
    return BackendKind::Default;
}
} // namespace ovr

// Names that the OVRTX C ABI and the provider core declare with C linkage keep their snake_case.
// NOLINTBEGIN(readability-identifier-naming)
extern "C"
{
    // Lifecycle and errors.

    ovx_string_t ovgl_get_last_error()
    {
        // The core copies the message before it makes another renderer call.
        std::lock_guard<std::mutex> lock(g_errorMutex);
        return { g_error.c_str(), g_error.size() };
    }

    ovgl_result_t ovgl_create_renderer(const ovgl_renderer_desc_t* desc, ovgl_renderer_t** out)
    {
        if (!desc || !out)
        {
            return fail("ovgl_create_renderer: the description and output must not be null");
        }
        *out = nullptr;
        auto renderer = std::make_unique<ovgl_renderer>();
        LiteGlRendererDesc description{};
        description.gpuDeviceId = desc->gpu_device_id;
        description.samplesPerPixel = desc->samples_per_pixel;
        description.maxBounces = desc->max_bounces;
        description.name = desc->name;
        // lite.gl reads its own private stage, which the renderer fills from the core's scene inputs.
        const auto result = renderer->onWorker(
            "ovgl_create_renderer",
            [&](LiteGlRenderer*&)
            {
                const std::string name = std::string(desc->name ? desc->name : "isaacsim.rendering.lite.gl") + ".mirror";
                renderer->mirror.create(name.c_str());
                const LiteGlResult created = liteGlCreateRenderer(&description, &renderer->gl);
                if (created.status != 0)
                {
                    return created;
                }
                return liteGlAttachOvstage(renderer->gl, renderer->mirror.getStage());
            });
        if (result.status != 0)
        {
            if (renderer->gl)
            {
                renderer->worker->run([&] { static_cast<void>(liteGlDestroyRenderer(renderer->gl)); });
                renderer->gl = nullptr;
            }
            renderer->worker->run([&] { renderer->mirror.destroy(); });
            return result;
        }
        *out = renderer.release();
        return { 0 };
    }

    ovgl_result_t ovgl_destroy_renderer(ovgl_renderer_t* renderer)
    {
        if (!renderer)
        {
            return { 0 };
        }
        ovgl_result_t result{ 0 };
        if (renderer->gl)
        {
            result = renderer->onWorker(
                "ovgl_destroy_renderer", [](LiteGlRenderer* gl) { return liteGlDestroyRenderer(gl); });
            renderer->gl = nullptr;
        }
        // The stage outlives the GL renderer that reads it.
        renderer->worker->run([&] { renderer->mirror.destroy(); });
        delete renderer;
        return result;
    }

    ovgl_result_t ovgl_attach_ovstage(ovgl_renderer_t* renderer, ovstage_instance_t* stage)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        if (!stage)
        {
            return fail("ovgl_attach_ovstage: the stage must not be null");
        }
        // The core's stage holds no scene values. lite.gl stays on its private stage, whose values the next render
        // rewrites from the scene inputs, deleting rows the new scene lacks.
        renderer->viewportReadOrdinal.reset();
        unpublish(renderer);
        renderer->currentSourceOrdinal.reset();
        renderer->previousSourceOrdinal.reset();
        return renderer->onWorker("ovgl_attach_ovstage",
                                  [&](LiteGlRenderer* gl)
                                  {
                                      renderer->mirror.reset();
                                      renderer->direct.reset();
                                      renderer->directDiverged = false;
                                      // A renderer the core resets follows the process's current switches.
                                      liteGlReloadEnvironmentSwitches(gl);
                                      return liteGlInvalidateScene(gl);
                                  });
    }

    // Cameras and products.

    ovgl_result_t ovgl_set_camera(ovgl_renderer_t* renderer, const ovgl_camera_t* camera)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        if (!camera)
        {
            return fail("ovgl_set_camera: the camera must not be null");
        }
        LiteGlCamera converted{};
        std::copy(std::begin(camera->eye), std::end(camera->eye), converted.eye);
        std::copy(std::begin(camera->target), std::end(camera->target), converted.target);
        std::copy(std::begin(camera->up), std::end(camera->up), converted.up);
        converted.fovYRad = camera->fov_y_rad;
        converted.imageWidth = camera->image_width;
        converted.imageHeight = camera->image_height;
        return renderer->onWorker("ovgl_set_camera", [&](LiteGlRenderer* gl) { return liteGlSetCamera(gl, &converted); });
    }

    ovgl_result_t ovgl_set_projection(ovgl_renderer_t* renderer, const ovgl_projection_t* projection)
    {
        // lite.gl draws every camera as a perspective one with its own clipping range and no lens shift, as it did
        // before it shared the provider core; the core still sets a projection for each product.
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        if (!projection)
        {
            return fail("ovgl_set_projection: the projection must not be null");
        }
        return { 0 };
    }

    // Rendering.

    ovgl_result_t ovr_render_frame(ovgl_renderer_t* renderer,
                                   ovstage_ordinal_t ordinal,
                                   ovrtx_ovgl_detail::FrameBuffer* output,
                                   int width,
                                   int height,
                                   const char*)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        if (!output || width <= 0 || height <= 0 || output->size() != static_cast<size_t>(width) * height * 4)
        {
            return fail("ovr_render_frame: the frame does not match the requested size");
        }
        std::shared_ptr<const DmaBufImage> image;
        result = renderer->onWorker(
            "ovr_render_frame",
            [&](LiteGlRenderer* gl)
            {
                ovstage_ordinal_t privateOrdinal = 0;
                const LiteGlResult prepared = prepareScene(renderer, gl, "ovr_render_frame", ordinal, &privateOrdinal);
                if (prepared.status != 0)
                {
                    return prepared;
                }
                ::setTextureExport(gl, renderer->dmaBufOutput);
                const LiteGlResult rendered = liteGlRenderFrame(gl, privateOrdinal, output->data(), width, height);
                if (rendered.status == 0 && renderer->dmaBufOutput)
                {
                    image = ::exportNativeTexture(gl);
                }
                if (rendered.status == 0)
                {
                    seedDirect(renderer, gl, privateOrdinal);
                }
                return rendered;
            });
        if (result.status != 0)
        {
            forget(renderer);
            return result;
        }
        // Host pixels are complete; an exported image presents the same frame without a copy. A linear image is read
        // back through its descriptor, so only a tiled one keeps a copy of the pixels for host reads of its lease.
        std::vector<uint8_t> pixels;
        if (image && image->modifier != g_kDrmModifierLinear)
        {
            pixels.assign(output->data(), output->data() + output->size());
        }
        output->gpu = image ? ovr::ColorBuffer(std::make_shared<DmaBufColorStorage>(image, std::move(pixels))) :
                              ovr::ColorBuffer{};
        output->hostReady = true;
        return { 0 };
    }

    ovgl_result_t ovr_render_depth_frame(
        ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal, int width, int height, const char*)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        result = renderer->onWorker("ovr_render_depth_frame",
                                    [&](LiteGlRenderer* gl)
                                    {
                                        ovstage_ordinal_t privateOrdinal = 0;
                                        const LiteGlResult prepared = prepareScene(
                                            renderer, gl, "ovr_render_depth_frame", ordinal, &privateOrdinal);
                                        if (prepared.status != 0)
                                        {
                                            return prepared;
                                        }
                                        ::setTextureExport(gl, false);
                                        const LiteGlResult rendered =
                                            liteGlRenderFrame(gl, privateOrdinal, nullptr, width, height);
                                        if (rendered.status == 0)
                                        {
                                            seedDirect(renderer, gl, privateOrdinal);
                                        }
                                        return rendered;
                                    });
        if (result.status != 0)
        {
            forget(renderer);
        }
        return result;
    }

    void ovr_set_dma_buf_output(ovgl_renderer_t* renderer, bool enabled)
    {
        if (renderer)
        {
            renderer->dmaBufOutput = enabled;
        }
    }

    void ovr_set_large_scene(ovgl_renderer_t* renderer, bool enabled)
    {
        if (renderer)
        {
            renderer->largeScene = enabled;
        }
    }

    ovgl_result_t ovgl_set_depth_capture(ovgl_renderer_t* renderer, int enabled)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        return renderer->onWorker(
            "ovgl_set_depth_capture", [&](LiteGlRenderer* gl) { return liteGlSetDepthCapture(gl, enabled); });
    }

    ovgl_result_t ovgl_get_depth_view(ovgl_renderer_t* renderer, const float** depth, int* width, int* height)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        return renderer->onWorker(
            "ovgl_get_depth_view", [&](LiteGlRenderer* gl) { return liteGlGetDepthView(gl, depth, width, height); });
    }

    ovgl_result_t ovgl_set_ao_settings(
        ovgl_renderer_t* renderer, int enabled, float radius, float bias, float intensity, float strength)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        return renderer->onWorker("ovgl_set_ao_settings", [&](LiteGlRenderer* gl)
                                  { return liteGlSetAoSettings(gl, enabled, radius, bias, intensity, strength); });
    }

    ovgl_result_t ovgl_get_ao_settings(
        ovgl_renderer_t* renderer, int* enabled, float* radius, float* bias, float* intensity, float* strength)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        return renderer->onWorker("ovgl_get_ao_settings", [&](LiteGlRenderer* gl)
                                  { return liteGlGetAoSettings(gl, enabled, radius, bias, intensity, strength); });
    }

    /** @brief Draw lite.gl's ground grid over each frame; lite.gl's settings table sets it (Extensions.cpp). */
    ovgl_result_t lite_gl_set_grid_overlay(ovgl_renderer_t* renderer, int enabled)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        return renderer->onWorker(
            "lite_gl_set_grid_overlay", [&](LiteGlRenderer* gl) { return liteGlSetGridOverlay(gl, enabled); });
    }

    // Scene refreshes. Each writes the step's changes into the private stage and refreshes lite.gl at that private
    // ordinal; a refresh that cannot apply the changes in place fails and leaves the next render to mirror the scene.

    ovgl_result_t ovgl_refresh_transforms(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        // Every mirrored world is compared. Without paths the change may also be in light inputs or instancer poses,
        // which the core sends here when partial refreshes are disabled, so every light and instancer is compared.
        return renderer->onWorker("ovgl_refresh_transforms",
                                  [&](LiteGlRenderer* gl)
                                  {
                                      return refreshScene(renderer, gl, "ovgl_refresh_transforms", ordinal, nullptr, 0,
                                                          RefreshScope::eLightsAndInstancers);
                                  });
    }

    ovgl_result_t ovgl_refresh_mesh_transforms(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal)
    {
        return ovgl_refresh_transforms(renderer, ordinal);
    }

    ovgl_result_t ovgl_refresh_transforms_partial(ovgl_renderer_t* renderer,
                                                  ovstage_ordinal_t ordinal,
                                                  const char* const* paths,
                                                  size_t count)
    {
        // The paths are the prims the step changed: their other changed values, such as light inputs, are written
        // too. Worlds are compared for every mirrored prim, since a prim's world follows its ancestors.
        if (!paths && count)
        {
            return fail("ovgl_refresh_transforms_partial: the paths must not be null");
        }
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        return renderer->onWorker("ovgl_refresh_transforms_partial",
                                  [&](LiteGlRenderer* gl) {
                                      return refreshScene(renderer, gl, "ovgl_refresh_transforms_partial", ordinal,
                                                          paths, count, RefreshScope::ePaths);
                                  });
    }

    ovgl_result_t ovgl_refresh_transforms_bounded(ovgl_renderer_t* renderer,
                                                  ovstage_ordinal_t ordinal,
                                                  const char* const* paths,
                                                  size_t count)
    {
        return ovgl_refresh_transforms_partial(renderer, ordinal, paths, count);
    }

    ovgl_result_t ovgl_refresh_materials(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal)
    {
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        // Compares every mirrored shader, material and node graph. A failure makes the core skip the transform
        // refresh, so the next render mirrors the scene.
        return renderer->onWorker("ovgl_refresh_materials",
                                  [&](LiteGlRenderer* gl) {
                                      return refreshScene(renderer, gl, "ovgl_refresh_materials", ordinal, nullptr, 0,
                                                          RefreshScope::eMaterials);
                                  });
    }

    bool ovgl_is_scene_light(ovgl_renderer_t* renderer, const char* path)
    {
        if (!renderer || !renderer->gl || !path)
        {
            return false;
        }
        return renderer->worker->run(
            [&]
            {
                const int32_t count = liteGlGetLightCount(renderer->gl);
                for (int32_t index = 0; index < count; ++index)
                {
                    const char* light = nullptr;
                    if (liteGlGetLightPath(renderer->gl, index, &light).status == 0 && light &&
                        std::strcmp(light, path) == 0)
                    {
                        return true;
                    }
                }
                return false;
            });
    }

    // Selection. lite.gl picks the nearest surface at a point; it draws no selection outline.

    ovgl_result_t ovgl_pick_rect_gpu(ovgl_renderer_t* renderer,
                                     double left,
                                     double top,
                                     double right,
                                     double bottom,
                                     const ovgl_pick_result_t** hits,
                                     size_t* count)
    {
        if (hits)
        {
            *hits = nullptr;
        }
        if (count)
        {
            *count = 0;
        }
        ovgl_result_t result;
        if (!live(renderer, &result))
        {
            return result;
        }
        if (!hits || !count || !std::isfinite(left) || !std::isfinite(top) || !std::isfinite(right) ||
            !std::isfinite(bottom) || left < 0 || top < 0 || right > 1 || bottom > 1 || left > right || top > bottom)
        {
            return fail("ovgl_pick_rect_gpu: the selection rectangle must be ordered and inside [0,1]");
        }
        renderer->picks.clear();
        if (left == right || top == bottom)
        {
            return { 0 };
        }
        // The surface under the rectangle's center, in normalized device coordinates.
        const double x = 0.5 * (left + right);
        const double y = 0.5 * (top + bottom);
        LiteGlPickResult hit{};
        result = renderer->onWorker(
            "ovgl_pick_rect_gpu", [&](LiteGlRenderer* gl) { return liteGlPick(gl, 2 * x - 1, 1 - 2 * y, &hit); });
        if (result.status != 0 || !hit.hit)
        {
            return result;
        }
        ovgl_pick_result_t converted{};
        converted.hit = hit.hit;
        std::copy(std::begin(hit.worldPos), std::end(hit.worldPos), converted.world_pos);
        converted.distance = hit.distance;
        std::memcpy(converted.path, hit.path, sizeof(converted.path));
        converted.path[sizeof(converted.path) - 1] = '\0';
        renderer->picks.push_back(converted);
        *hits = renderer->picks.data();
        *count = renderer->picks.size();
        return { 0 };
    }

    int ovr_set_selection(ovgl_renderer*, const ovr::ProviderSelection*)
    {
        return 0;
    }

    uint64_t ovr_selection_geometry_id(const ovgl_renderer*, size_t)
    {
        // lite.gl reports no geometry identity for a hit.
        return 0;
    }

    // Point clouds, which lite.gl does not draw.

    ovgl_result_t ovgl_set_point_cloud(ovgl_renderer_t*, int32_t, const ovgl_point_cloud_t*)
    {
        return { 0 };
    }

    ovgl_result_t ovgl_set_point_cloud_visible(ovgl_renderer_t*, int32_t, int)
    {
        return { 0 };
    }

    ovgl_result_t ovgl_clear_point_clouds(ovgl_renderer_t*)
    {
        return { 0 };
    }

    // Preparation, materials and scene inputs. lite.gl prepares nothing ahead of a render and compiles no materials in
    // the background; it reads its private stage, which the renderer fills from the core's scene inputs.

    ovr_backend_preparation* ovr_prepare_backend(ovgl_renderer_t*, int, int) noexcept
    {
        return nullptr;
    }

    bool ovr_needs_backend_preparation(const ovgl_renderer_t*) noexcept
    {
        return false;
    }

    bool ovr_backend_preparation_matches(const ovr_backend_preparation*, int, int) noexcept
    {
        return false;
    }

    void ovr_release_backend_preparation(ovr_backend_preparation*) noexcept
    {
    }

    bool ovr_materials_pending(const ovgl_renderer_t*)
    {
        return false;
    }

    ovr::provider::SceneInputs ovr_set_scene_inputs(ovgl_renderer_t* renderer, ovr::provider::SceneInputs inputs)
    {
        if (!renderer)
        {
            return {};
        }
        // The core binds its scene inputs once per step: their source ordinals tell refreshes which step came before.
        if (inputs.context && inputs.context->readOrdinal() != renderer->currentSourceOrdinal)
        {
            renderer->previousSourceOrdinal = renderer->currentSourceOrdinal;
            renderer->currentSourceOrdinal = inputs.context->readOrdinal();
        }
        return std::exchange(renderer->sceneInputs, inputs);
    }

    void ovr_set_viewport_read_ordinal(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal)
    {
        if (renderer)
        {
            renderer->viewportReadOrdinal = ordinal;
        }
    }

    // Direct publication. lite.gl publishes no retained transform records or prototype-local consumers: revision 0 and
    // refused visits keep those paths on the mirror.

    int ovr_visit_scene_transforms(
        ovgl_renderer_t*,
        void (*)(void*, const char*, const double*, const float*, const float*, const float*, const float*, bool),
        void*)
    {
        return 0;
    }

    bool ovr_visit_world_consumers(ovgl_renderer_t* renderer, void (*visit)(void*, const char*), void* user)
    {
        return renderer && renderer->direct.visitConsumers(visit, user);
    }

    uint64_t ovr_world_consumer_revision(ovgl_renderer_t* renderer)
    {
        return renderer ? renderer->direct.getRevision() : 0;
    }

    uint64_t ovr_prototype_local_consumer_revision(ovgl_renderer_t*)
    {
        return 0;
    }

    bool ovr_visit_prototype_local_consumers(ovgl_renderer_t*, void (*)(void*, const char*), void*)
    {
        return false;
    }

    uint64_t ovr_retained_world_consumer_revision(ovgl_renderer_t*)
    {
        return 0;
    }

    bool ovr_visit_retained_world_consumers(ovgl_renderer_t*, void (*)(void*, const char*), void*)
    {
        return false;
    }

    void ovr_set_direct_scene(ovgl_renderer_t* renderer,
                              const ovr::scene::TransformState* transforms,
                              const ovr::scene::VisibilityState* visibility,
                              const uint32_t* changedNodes,
                              size_t changedCount,
                              bool changesComplete)
    {
        if (!renderer)
        {
            return;
        }
        renderer->directTransforms = transforms;
        renderer->directVisibility = visibility;
        renderer->directChanged =
            changedNodes ? std::span<const uint32_t>(changedNodes, changedCount) : std::span<const uint32_t>{};
        renderer->directChangedComplete = changesComplete && (changedNodes || !changedCount);
        renderer->direct.noteVisibility(transforms, visibility);
    }

    bool ovr_direct_scene_ready(ovgl_renderer_t* renderer, uint64_t generation)
    {
        return renderer && renderer->gl && renderer->direct.isReady(generation);
    }

    int ovr_publish_direct_scene(ovgl_renderer_t* renderer, ovstage_ordinal_t ordinal, bool)
    {
        if (!renderer || !renderer->gl || !renderer->directTransforms || !renderer->directVisibility)
        {
            setError("ovr_publish_direct_scene: no direct scene is set");
            return 1;
        }
        // lite.gl recomputes bounds with every transform update, so the bounds flag needs no work.
        const auto result = renderer->onWorker(
            "ovr_publish_direct_scene",
            [&](LiteGlRenderer* gl)
            {
                renderer->direct.publish(gl, *renderer->directTransforms, *renderer->directVisibility,
                                         renderer->directChanged, renderer->directChangedComplete, renderer->mirror);
                renderer->directDiverged = true;
                renderer->publishedOrdinal = ordinal;
                renderer->publishedPrivateOrdinal = renderer->direct.getPrivateOrdinal();
                return LiteGlResult{ 0 };
            });
        if (result.status != 0)
        {
            // The resident scene may hold part of the update: rebuild it from the mirror at the next render.
            renderer->direct.reset();
            unpublish(renderer);
            static_cast<void>(renderer->worker->run([&] { return liteGlInvalidateScene(renderer->gl); }));
            if (std::getenv("ISAACSIM_LITE_GL_PROFILE"))
            {
                std::fprintf(stderr, "LITEGLDIRECT publication-failed reason=%s\n", ovgl_get_last_error().ptr);
            }
            return 1;
        }
        return 0;
    }

    bool ovr_direct_lights_ready(ovgl_renderer_t* renderer, const ovr::scene::TransformState* transforms)
    {
        return renderer && transforms && renderer->direct.lightsReady(*transforms, renderer->mirror);
    }

    // Settings lite.gl keeps but does not draw.

    void ovr_set_render_effects(ovgl_renderer* renderer, const ovr::RenderEffects& effects)
    {
        if (renderer)
        {
            renderer->renderEffects = effects;
        }
    }

    ovr::RenderEffects ovr_get_render_effects(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->renderEffects : ovr::RenderEffects{};
    }

    void ovr_set_transform_precision(ovgl_renderer* renderer, bool strict)
    {
        if (renderer)
        {
            renderer->strictTransformPrecision = strict;
        }
    }

    bool ovr_get_transform_precision(const ovgl_renderer* renderer)
    {
        return renderer && renderer->strictTransformPrecision;
    }

    void ovr_set_indirect_lighting(ovgl_renderer* renderer, const ovr::IndirectLightingOptions& options)
    {
        if (renderer)
        {
            renderer->indirectLighting = options;
        }
    }

    ovr::IndirectLightingOptions ovr_get_indirect_lighting(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->indirectLighting : ovr::IndirectLightingOptions{};
    }

    void ovr_set_screen_reflections(ovgl_renderer* renderer, bool enabled)
    {
        if (renderer)
        {
            renderer->screenReflections = enabled;
        }
    }

    bool ovr_get_screen_reflections(const ovgl_renderer* renderer)
    {
        return renderer && renderer->screenReflections;
    }

    void ovr_set_area_shadows(ovgl_renderer* renderer, const ovr::AreaShadowOptions& options)
    {
        if (renderer)
        {
            renderer->areaShadows = options;
        }
    }

    ovr::AreaShadowOptions ovr_get_area_shadows(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->areaShadows : ovr::AreaShadowOptions{};
    }

    void ovr_set_filterable_area_shadows(ovgl_renderer* renderer, const ovr::FilterableAreaShadowSettings& settings)
    {
        if (renderer)
        {
            renderer->filterableAreaShadows = settings;
        }
    }

    ovr::FilterableAreaShadowSettings ovr_get_filterable_area_shadows(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->filterableAreaShadows : ovr::FilterableAreaShadowSettings{};
    }

    void ovr_set_gi_visibility_reuse(ovgl_renderer* renderer, const ovr::GiVisibilityReuseSettings& settings)
    {
        if (renderer)
        {
            renderer->giVisibilityReuse = settings;
        }
    }

    ovr::GiVisibilityReuseSettings ovr_get_gi_visibility_reuse(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->giVisibilityReuse : ovr::GiVisibilityReuseSettings{};
    }

    void ovr_set_wireframe(ovgl_renderer* renderer, const ovr::Wireframe& settings)
    {
        if (renderer)
        {
            renderer->wireframe = settings;
        }
    }

    ovr::Wireframe ovr_get_wireframe(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->wireframe : ovr::Wireframe{};
    }

    void ovr_set_mesh_edges(ovgl_renderer* renderer, const OvrMeshEdgeSettings& settings)
    {
        if (renderer)
        {
            renderer->meshEdges = settings;
        }
    }

    OvrMeshEdgeSettings ovr_get_mesh_edges(const ovgl_renderer* renderer)
    {
        return renderer ? renderer->meshEdges : OvrMeshEdgeSettings{};
    }

    void ovr_replace_debug_lines(ovgl_renderer* renderer, std::vector<ovr::DebugLine>&& lines)
    {
        if (renderer)
        {
            renderer->debugLines = std::move(lines);
        }
    }

    uint32_t ovr_debug_line_count(const ovgl_renderer* renderer)
    {
        return renderer ? static_cast<uint32_t>(renderer->debugLines.size()) : 0;
    }

    // Logging: lite.gl's GL log is the one the core configures.

    void gl_log_set_threshold(int threshold)
    {
        liteGlLogSetThreshold(threshold);
    }

    void gl_log_set_hook(gl_log_hook_fn fn, void* user)
    {
        liteGlLogSetHook(fn, user);
    }
} // extern "C"
// NOLINTEND(readability-identifier-naming)

ovgl_result_t ovr_retain_render_products(ovgl_renderer_t*, std::span<const std::string_view>)
{
    // lite.gl keeps no per-product resources.
    return { 0 };
}

std::shared_ptr<ovr::ImmutableByteAllocator> ovr_scene_byte_allocator(ovgl_renderer_t*)
{
    // The core copies scene bytes into its own vectors.
    return nullptr;
}

void ovr_release_material_session(ovgl_renderer*)
{
}

namespace ovr::lighting
{
ovgl_result_t setExposure(ovgl_renderer_t* renderer, float linearScale)
{
    // lite.gl shades without camera exposure; the scale is validated as the core expects.
    if (!renderer || !std::isfinite(linearScale) || linearScale <= 0)
    {
        return fail("Invalid camera exposure scale");
    }
    return { 0 };
}
} // namespace ovr::lighting
