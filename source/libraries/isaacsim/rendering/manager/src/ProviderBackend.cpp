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

// This translation unit is the only one that includes OVRTX headers, which carry their own DLPack header version.

#include "DmaBufOutputTable.hpp"
#include "InputWindow.hpp"
#include "RendererBackend.hpp"

#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/interfaces/Types.hpp>
#include <isaacsim/common/logging/Logging.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/manager/Renderer.hpp>
#include <isaacsim/rendering/presentation/DmaBufImage.hpp>
#include <isaacsim/rendering/registration/DmaBufOutput.h>
#include <isaacsim/rendering/registration/ProviderConfig.hpp>
#include <ovrtx/ovrtx.h>

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <ratio>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <typeinfo>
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

namespace interfaces = common::interfaces;
namespace system = common::system;

namespace
{

bool isProfilingEnabled()
{
    static const bool s_kEnabled = std::getenv("OVRTX_PROFILE") != nullptr;
    return s_kEnabled;
}

double getCurrentTimeMilliseconds()
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// The renderer library is named by the participant's ProviderConfig and is loaded when a renderer first needs it, so
// that this module loads without any renderer library.
// Members are named after the ovrtx_ entry points they hold, which ISAACSIM_OVRTX_DECLARE pastes together.
// NOLINTBEGIN(readability-identifier-naming)
#define ISAACSIM_OVRTX_FUNCTIONS(X)                                                                                    \
    X(attach_ovstage)                                                                                                  \
    X(create_renderer)                                                                                                 \
    X(destroy_renderer)                                                                                                \
    X(destroy_results)                                                                                                 \
    X(detach_ovstage)                                                                                                  \
    X(enqueue_pick_query)                                                                                              \
    X(fetch_results)                                                                                                   \
    X(get_last_error)                                                                                                  \
    X(get_last_op_error)                                                                                               \
    X(get_path_dictionary)                                                                                             \
    X(initialize)                                                                                                      \
    X(map_render_var_output)                                                                                           \
    X(register_schema_paths)                                                                                           \
    X(set_selection_group_styles)                                                                                      \
    X(set_selection_outline_group_strings)                                                                             \
    X(shutdown)                                                                                                        \
    X(step_with_stage)                                                                                                 \
    X(unmap_render_var_output)                                                                                         \
    X(update_from_stage)                                                                                               \
    X(wait_op)

/** @brief The OVRTX entry points this module uses. */
struct Api
{
#define ISAACSIM_OVRTX_DECLARE(name) decltype(&::ovrtx_##name) name = nullptr;
    ISAACSIM_OVRTX_FUNCTIONS(ISAACSIM_OVRTX_DECLARE)
#undef ISAACSIM_OVRTX_DECLARE
    // Optional: a library without extensions renders without library settings.
    decltype(&::ovrtx_query_extension) query_extension = nullptr;
};
// NOLINTEND(readability-identifier-naming)

/**
 * @brief The OVRTX system reference held for one renderer library.
 * @details Destroying the last renderer otherwise shuts the system down, and initializing it again in the same process
 * is not reliable, so later viewports would fail to create their renderer. Shutting the system down during process
 * exit is not reliable either, so the reference is released explicitly by releaseRendererSystem().
 */
struct System
{
    std::mutex mutex;
    bool retained = false;
    bool released = false;
    // A detached renderer kept for the next attach. Creating a renderer and attaching it to a new stage costs several
    // hundred milliseconds, which a world that replaces another, such as after a reset, would otherwise pay each time.
    ovrtx_renderer_t* idle = nullptr;
    // Settings of the type last applied to the idle renderer; only settings of that type set every setting it holds.
    // Holding them keeps their type identity exact and valid. They are released outside this lock.
    std::shared_ptr<const registration::ProviderConfig> idleSettings;
};

/**
 * @brief One library that implements the OVRTX C ABI, with its entry points and system reference.
 * @details The ovrtx distribution's renderer and other providers, such as Vulkan, can serve renderers in one
 * process; each keeps its own system.
 */
struct Provider
{
    Api api;
    System system;
    // The loader's handle, which identifies the library however a configuration spelled its path. A library that
    // forwards some entry points to another one keeps its own identity.
    const void* handle = nullptr;
    // What the library answered for its DMA-BUF output, guarded by the registry lock. A library may answer only once
    // its system is initialized; attach() asks again once a renderer exists.
    DmaBufOutputDiscovery dmaBufOutput;
};

/** @brief The renderer libraries loaded in this process. */
struct Providers
{
    std::mutex mutex;
    std::vector<std::unique_ptr<Provider>> loaded;
    // Set by releaseRendererSystem(); libraries loaded afterwards cannot start a renderer system either.
    bool released = false;
};

Providers& providers()
{
    // Leaked: renderers released during static destruction may still use their provider.
    static auto* s_providers = new Providers();
    return *s_providers;
}

/**
 * @brief Add what a library answered for its DMA-BUF output, and select the output its renderers use now.
 * @details Takes the registry lock and runs no library code under it, so the caller asks the library first.
 */
DmaBufOutputTable selectDmaBufOutput(Provider& provider, const DmaBufOutputDiscovery& found)
{
    std::lock_guard<std::mutex> lock(providers().mutex);
    provider.dmaBufOutput.merge(found);
    return DmaBufOutputTable::select(provider.dmaBufOutput);
}

/** @brief An absolute path's canonical form; a file name, or a path that cannot be resolved, as given. */
std::filesystem::path resolvedPath(const std::filesystem::path& path)
{
    if (!path.is_absolute())
    {
        return path;
    }
    std::error_code error;
    auto resolved = std::filesystem::weakly_canonical(path, error);
    return error ? path : resolved;
}

/**
 * @brief Load the renderer library a configuration names; once loaded it stays loaded for the rest of the process.
 * @details Each call opens the library through the configuration, so the library that renders is the one
 * ProviderConfig::openLibrary() opens, and a failed load is not remembered. Opening a loaded library returns it again;
 * every configuration that opens one file, however it names it, shares its entry points and system. The library opens
 * outside the registry lock, so its initializers and a derived openLibrary() can use other renderers and
 * registerRendererSchemas(), but not the renderer that is loading it.
 * @param[in] config Names and opens the library.
 * @return The loaded library's entry points and system.
 */
interfaces::Result<Provider*> loadProvider(const registration::ProviderConfig& config)
{
    const std::string& library = config.getLibrary();
    if (library.empty())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInvalidArgument, "The renderer library is not named", {} });
    }
    system::SharedLibrary loaded = config.openLibrary();
    if (!loaded.isLoaded())
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eNotFound,
                                "The renderer library " + library + " was not found (" + loaded.getError() + ")",
                                {} });
    }
    // Library code, so it runs before the registry lock.
    const auto query = reinterpret_cast<decltype(&::ovrtx_query_extension)>(loaded.getSymbol("ovrtx_query_extension"));
    const auto dmaBufOutput = discoverDmaBufOutput(query);
    auto& registry = providers();
    std::lock_guard<std::mutex> lock(registry.mutex);
    for (const auto& existing : registry.loaded)
    {
        if (existing->handle == loaded.getNativeHandle())
        {
            // The library is already kept loaded; this reference is released. It may offer its DMA-BUF output only
            // once its system is initialized.
            existing->dmaBufOutput.merge(dmaBufOutput);
            return existing.get();
        }
    }
    // Never unload the renderer, even when it lacks an entry point: its initializers may have started threads and
    // registered exit handlers, and loaded entry points stay valid for the rest of the process.
    loaded.keepLoaded();
    auto provider = std::make_unique<Provider>();
    provider->handle = loaded.getNativeHandle();
#define ISAACSIM_OVRTX_LOAD(name)                                                                                      \
    provider->api.name = reinterpret_cast<decltype(provider->api.name)>(loaded.getSymbol("ovrtx_" #name));             \
    if (!provider->api.name)                                                                                           \
        return interfaces::Unexpected(                                                                                 \
            interfaces::Status{ interfaces::StatusCode::eNotFound, "The renderer library lacks ovrtx_" #name, {} });
    ISAACSIM_OVRTX_FUNCTIONS(ISAACSIM_OVRTX_LOAD)
#undef ISAACSIM_OVRTX_LOAD
    provider->api.query_extension = query;
    provider->dmaBufOutput = dmaBufOutput;
    provider->system.released = registry.released;
    registry.loaded.push_back(std::move(provider));
    return registry.loaded.back().get();
}

// Linux publications use a CPU worker to wait for the SDK event, avoiding GPU queue dependencies.
// Other platforms retain the SDK's legacy-default-stream readiness contract for CUDA image consumers.
#if defined(__linux__)
constexpr uintptr_t g_kCudaMappingStream = 0;
#else
constexpr uintptr_t g_kCudaMappingStream = 1;
#endif
// Releasing a mapping retains the SDK's legacy-default-stream completion contract, independently
// of how producer readiness was established on map. Custom nonblocking readers must finish first.
constexpr uintptr_t g_kCudaUnmappingStream = 1;

std::string_view view(const ovx_string_t& text)
{
    return text.ptr ? std::string_view(text.ptr, text.length) : std::string_view();
}

interfaces::Unexpected failure(const std::string& operation, std::string_view message)
{
    std::string text = "OVRTX " + operation + " failed";
    if (!message.empty())
    {
        text.append(": ").append(message);
    }
    return interfaces::Unexpected(interfaces::Status{ interfaces::StatusCode::eInternalError, std::move(text), {} });
}

/** @brief A failure described by the calling thread's last OVRTX error in a renderer library. */
interfaces::Unexpected lastFailureOf(const Api& api, const std::string& operation)
{
    return failure(operation, view(api.get_last_error()));
}

/**
 * @brief Whether a configuration names a library that is loaded, and which; loads nothing.
 * @details An absolute path is resolved first, since the Windows loader compares paths as spelled.
 * @return The loader's handle of the loaded library, or nullptr if no loaded library has that name.
 */
const void* loadedHandle(const registration::ProviderConfig& config)
{
    const auto loaded = system::SharedLibrary::findLoaded(resolvedPath(config.getLibrary()));
    return loaded.isLoaded() ? loaded.getNativeHandle() : nullptr;
}

/**
 * @brief Whether a replacement names the library of the current settings, without loading anything.
 * @details Equal names match, with absolute paths resolved. Other names match when they name the same loaded file:
 * the attached renderer's library, or, before attaching, the file the current settings name.
 * @param[in] current Current settings.
 * @param[in] replacement Replacement settings.
 * @param[in] attached Handle of the attached renderer's library, or nullptr before attaching.
 */
bool isSameLibrary(const registration::ProviderConfig& current,
                   const registration::ProviderConfig& replacement,
                   const void* attached)
{
    if (resolvedPath(current.getLibrary()) == resolvedPath(replacement.getLibrary()))
    {
        return true;
    }
    const void* library = attached ? attached : loadedHandle(current);
    return library != nullptr && loadedHandle(replacement) == library;
}

/** @brief The extensions of one renderer's library, offered to its settings while they apply. */
class Extensions final : public registration::ProviderExtensions
{
public:
    Extensions(const Api& api, ovrtx_renderer_t* renderer) : m_api(api), m_renderer(renderer)
    {
    }

    const void* queryExtension(const char* name) const override
    {
        const void* table = nullptr;
        if (!name || !m_api.query_extension || m_api.query_extension(name, &table).status != OVRTX_API_SUCCESS)
        {
            return nullptr;
        }
        return table;
    }

    void* getRenderer() const override
    {
        return m_renderer;
    }

    std::string getLastError() const override
    {
        return std::string(view(m_api.get_last_error()));
    }

private:
    const Api& m_api;
    ovrtx_renderer_t* m_renderer;
};

/** @brief Apply library settings to a renderer that no other call uses meanwhile. */
interfaces::Result<void> applySettings(const registration::ProviderConfig& config,
                                       const Api& api,
                                       ovrtx_renderer_t* renderer)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ProviderBackend.applySettings");
    // A settings type that throws fails like one that returns a failure, so callers can restore the current settings.
    try
    {
        return config.apply(Extensions{ api, renderer });
    }
    catch (const std::exception& error)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::eInternalError, std::string("Renderer settings threw: ") + error.what(), {} });
    }
    catch (...)
    {
        return interfaces::Unexpected(
            interfaces::Status{ interfaces::StatusCode::eInternalError, "Renderer settings threw an exception", {} });
    }
}

/** @brief Keep a renderer that detached cleanly for the next attach, or destroy it. */
void retireRenderer(Provider& provider,
                    ovrtx_renderer_t* renderer,
                    bool reusable,
                    std::shared_ptr<const registration::ProviderConfig> settings);

/** @brief An OVRTX renderer shared with the rendered images that must be unmapped through it. */
class Handle
{
public:
    Handle() = default;
    Handle(const Handle&) = delete;
    Handle& operator=(const Handle&) = delete;

    ~Handle()
    {
        if (attached)
        {
            provider->api.detach_ovstage(renderer);
        }
        if (renderer)
        {
            retireRenderer(*provider, renderer, detached, settings);
        }
    }

    std::mutex mutex;
    // The renderer library that created the renderer; loaded providers live for the rest of the process.
    Provider* provider = nullptr;
    // SDK mappings may retain stage listeners after detach. Release this owner only after every mapped image has been
    // unmapped and the destructor has retired the renderer. The renderer keeps whatever stage state it still needs, so
    // a renderer kept idle may outlive the stage (ovrtx.h: ovrtx_attach_ovstage, ovrtx_detach_ovstage).
    std::shared_ptr<void> stage;
    ovrtx_renderer_t* renderer = nullptr;
    // Settings of the type applied to the renderer; replacements must have the same type.
    std::shared_ptr<const registration::ProviderConfig> settings;
    bool attached = false;
    // Set when detach succeeded, so the renderer holds no stage and another stage can attach to it.
    bool detached = false;
};

/** @brief Destroys a step result when rendering returns, whether it succeeded or not. */
class StepResult
{
public:
    StepResult(const Api& api, ovrtx_renderer_t* renderer, ovrtx_step_result_handle_t handle)
        : m_api(api), m_renderer(renderer), m_handle(handle)
    {
    }
    StepResult(const StepResult&) = delete;
    StepResult& operator=(const StepResult&) = delete;

    ~StepResult()
    {
        m_api.destroy_results(m_renderer, m_handle);
    }

private:
    const Api& m_api;
    ovrtx_renderer_t* m_renderer;
    ovrtx_step_result_handle_t m_handle;
};

void retireRenderer(Provider& provider,
                    ovrtx_renderer_t* renderer,
                    bool reusable,
                    std::shared_ptr<const registration::ProviderConfig> settings)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
    auto& system = provider.system;
    // Destroy under the system lock too, so releaseRendererSystem() cannot shut the system down meanwhile.
    std::lock_guard<std::mutex> lock(system.mutex);
    if (reusable && !system.released && !system.idle)
    {
        system.idle = renderer;
        system.idleSettings = std::move(settings);
        return;
    }
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ProviderBackend.retireRenderer.destroy_renderer");
    provider.api.destroy_renderer(renderer);
}

/**
 * @brief Create a renderer while the process holds its system reference.
 * @details The system lock is held across creation, so a concurrent release cannot shut the system down in between.
 */
interfaces::Result<void> createRenderer(Provider& provider,
                                        const registration::ProviderConfig& settings,
                                        ovrtx_renderer_t** renderer)
{
    // Settings released here are destroyed after the system lock, since their destructor is library code.
    std::shared_ptr<const registration::ProviderConfig> released;
    const Api& api = provider.api;
    auto& system = provider.system;
    std::lock_guard<std::mutex> lock(system.mutex);
    if (system.released)
    {
        return interfaces::Unexpected(interfaces::Status{
            interfaces::StatusCode::ePreconditionFailed, "The renderer system of this process was released", {} });
    }
    const ovrtx_config_t config{ nullptr, 0 };
    if (!system.retained)
    {
        if (api.initialize(&config).status != OVRTX_API_SUCCESS)
        {
            return lastFailureOf(api, "system initialization");
        }
        system.retained = true;
    }
    if (system.idle)
    {
        // Settings of another type do not set what the idle renderer's settings set, so it cannot be taken over.
        released = std::exchange(system.idleSettings, nullptr);
        if (released && typeid(*released) == typeid(settings))
        {
            *renderer = std::exchange(system.idle, nullptr);
            return {};
        }
        api.destroy_renderer(std::exchange(system.idle, nullptr));
    }
    if (api.create_renderer(&config, renderer).status != OVRTX_API_SUCCESS)
    {
        return lastFailureOf(api, "renderer creation");
    }
    return {};
}

std::string primPathToString(path_dictionary_instance_t& dictionary, ovx_primpath_t primPath)
{
    std::vector<ovx_token_t> tokenBuffer(64);
    ovx_token_t* tokens = nullptr;
    size_t tokenCount = 0;
    size_t processed = 0;
    if (path_dictionary_get_tokens_from_paths(
            &dictionary, &primPath, 1, tokenBuffer.data(), tokenBuffer.size(), &tokens, &tokenCount, &processed)
                .status != OVX_API_SUCCESS ||
        processed != 1)
    {
        return {};
    }
    std::string path;
    for (size_t index = 0; index < tokenCount; ++index)
    {
        ovx_string_t name{};
        if (path_dictionary_get_strings_from_tokens(&dictionary, &tokens[index], 1, &name).status == OVX_API_SUCCESS &&
            name.ptr)
        {
            path.append("/").append(name.ptr, name.length);
        }
    }
    return path.empty() ? std::string("/") : path;
}

bool isPickHit(const ovrtx_render_product_render_var_output_t& var)
{
    return view(var.render_var_path) == OVRTX_RENDER_VAR_PICK_HIT || view(var.source_name) == OVRTX_RENDER_VAR_PICK_HIT;
}

/** @brief Reads a scalar uint32 parameter of a mapped output, if present. */
std::optional<uint32_t> uint32Param(const ovrtx_render_var_output_t& mapped, std::string_view name)
{
    for (size_t index = 0; index < mapped.num_params; ++index)
    {
        const auto& param = mapped.params[index];
        if (view(param.name) == name && param.dl.data && param.dl.dtype.code == kDLUInt && param.dl.dtype.bits == 32)
        {
            return *reinterpret_cast<const uint32_t*>(static_cast<const char*>(param.dl.data) + param.dl.byte_offset);
        }
    }
    return std::nullopt;
}

/** @brief An image output mapped or exported while the renderer lock is held, before images take ownership. */
struct MappedImage
{
    std::string product;
    std::string path;
    // False when a native image replaces CPU readback.
    bool mapped = false;
    ovrtx_render_var_output_map_handle_t map = OVRTX_INVALID_RENDER_VAR_OUTPUT_MAP_HANDLE;
    DLTensor tensor{};
    uintptr_t readyEvent = 0;
    // DMA-BUF output lease, or a null lease.
    isaacsim_dma_buf_output_v1 native = noLease();
    // Whether the library failed to map the output, rather than a mapped output failing its checks.
    bool refused = false;
    // Why the output has neither pixels nor a native image, or empty.
    std::string error{};
};

class ProviderBackend final : public RendererBackend
{
public:
    ProviderBackend(FrameDevice device, bool gpuPresentation, std::shared_ptr<const registration::ProviderConfig> config)
        : m_device(device), m_gpuPresentation(gpuPresentation), m_config(std::move(config))
    {
    }

    void setSelectionOutline(const std::vector<std::string>& paths) override
    {
        m_selection = paths;
    }

    void setInputWindow(uint64_t inputStartOrdinal) override
    {
        m_inputWindow.set(inputStartOrdinal);
    }

    interfaces::Result<void> attach(std::shared_ptr<void> stage) override
    {
        if (m_handle)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "Renderer is attached", {} });
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
        // Settings replaced meanwhile apply to the renderer before it is published.
        std::lock_guard<std::mutex> configLock(m_configMutex);
        auto provider = loadProvider(*m_config);
        if (!provider)
        {
            return interfaces::Unexpected(provider.getError());
        }
        m_provider = provider.getValue();
        auto handle = std::make_shared<Handle>();
        handle->stage = std::move(stage);
        handle->provider = m_provider;
        {
            ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ProviderBackend.attach.create_renderer");
            handle->settings = m_config;
            auto created = createRenderer(*m_provider, *handle->settings, &handle->renderer);
            if (!created)
            {
                return created;
            }
        }
        // A library may offer its DMA-BUF output, or a preferred table, only once its system is initialized, so it is
        // asked again now. This attachment keeps the output selected now.
        m_dmaBufOutput = selectDmaBufOutput(*m_provider, discoverDmaBufOutput(_api().query_extension));
        m_inputWindow.attach(_api().query_extension);
        // The renderer may be taken over from a closed world, which left its own selection.
        m_nativeOutput.reset();
        m_hostPixelsMayBeSkipped = false;
        m_selectionRejected = false;
        // The library is known only now. Without its own DMA-BUF output, native presentation copies CUDA frames, so
        // frames are stored in CUDA memory from the first render on. A provider built from the renderer source has
        // no CUDA output; without a DMA-BUF table it gets one that leases nothing, so it presents host pixels.
        if (m_gpuPresentation && !m_dmaBufOutput)
        {
            m_device = FrameDevice::eCuda;
        }
        // The handle destroys a renderer whose settings failed, since another configuration could not undo them.
        auto applied = applySettings(*m_config, _api(), handle->renderer);
        if (!applied)
        {
            return applied;
        }
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ProviderBackend.attach.attach_ovstage");
        if (_api().attach_ovstage(handle->renderer, static_cast<ovstage_instance_t*>(handle->stage.get())).status !=
            OVRTX_API_SUCCESS)
        {
            return _lastFailure("stage attachment");
        }
        handle->attached = true;
        m_handle = std::move(handle);
        m_appliedSelection.clear();
        m_selectionStyleConfigured = false;
        return {};
    }

    interfaces::Result<RenderOutput> render(const std::vector<std::string>& products,
                                            double deltaSeconds,
                                            uint64_t ordinal,
                                            const std::vector<PickRegion>& picks,
                                            const std::set<std::string>& nativeProducts,
                                            bool cpuReadback) override
    {
        if (!m_handle)
        {
            return interfaces::Unexpected(
                interfaces::Status{ interfaces::StatusCode::ePreconditionFailed, "Renderer is not attached", {} });
        }
        RenderOutput rendered;
        std::vector<MappedImage> images;
        {
            std::lock_guard<std::mutex> lock(m_handle->mutex);
            auto stepped = _step(products, deltaSeconds, ordinal, picks, nativeProducts, cpuReadback, rendered, images);
            if (!stepped)
            {
                // No image owns these mappings and leases yet, so they are returned here, still under the renderer
                // lock.
                for (const auto& image : images)
                {
                    if (image.mapped)
                    {
                        _unmap(m_handle->renderer, image.map);
                    }
                    if (image.native.lease)
                    {
                        m_dmaBufOutput.release(image.native.lease);
                    }
                }
                return interfaces::Unexpected(stepped.getError());
            }
        }
        // Wrap the mappings and leases only now: releasing an image takes the renderer lock.
        for (auto& mapped : images)
        {
            auto pixels = mapped.mapped ? _wrap(mapped) : nullptr;
            auto native = _wrapNative(mapped);
            rendered.vars.push_back({ std::move(mapped.product), std::move(mapped.path), std::move(pixels),
                                      std::move(native), std::move(mapped.error) });
        }
        return rendered;
    }

    interfaces::Result<void> detach() override
    {
        if (!m_handle)
        {
            return {};
        }
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ProviderBackend.detach");
        std::lock_guard<std::mutex> configLock(m_configMutex);
        {
            std::lock_guard<std::mutex> lock(m_handle->mutex);
            if (m_handle->attached)
            {
                if (_api().detach_ovstage(m_handle->renderer).status != OVRTX_API_SUCCESS)
                {
                    return _lastFailure("stage detachment");
                }
                m_handle->attached = false;
                m_handle->detached = true;
            }
        }
        // Published images retain both the renderer and the native stage through their final unmap.
        // Detach still happens now, allowing another renderer to attach to the same open stage.
        m_handle.reset();
        m_inputWindow.reset();
        return {};
    }

    interfaces::Result<void> configure(std::shared_ptr<const registration::ProviderConfig> config) override
    {
        if (!config)
        {
            return interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eInvalidArgument, "Renderer settings must not be null", {} });
        }
        std::shared_ptr<const registration::ProviderConfig> replaced;
        {
            std::lock_guard<std::mutex> configLock(m_configMutex);
            // Settings of another type do not set what the current ones set, which would then silently remain.
            if (typeid(*config) != typeid(*m_config))
            {
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                        "Renderer settings must have the type of the current ones",
                                        {} });
            }
            const bool same = isSameLibrary(*m_config, *config, m_handle ? m_handle->provider->handle : nullptr);
            if (!same)
            {
                return interfaces::Unexpected(
                    interfaces::Status{ interfaces::StatusCode::eInvalidArgument,
                                        "Renderer settings must name the library the renderer uses",
                                        {} });
            }
            if (m_handle)
            {
                // Waits for a render in progress; rendering takes only the renderer lock, never this one.
                std::lock_guard<std::mutex> lock(m_handle->mutex);
                auto applied = applySettings(*config, _api(), m_handle->renderer);
                if (!applied)
                {
                    // Settings that failed may have changed some of what they set; the current ones set it all again.
                    auto restored = applySettings(*m_config, _api(), m_handle->renderer);
                    if (!restored)
                    {
                        auto status = applied.getError();
                        status.message += "; restoring the current settings also failed: " + restored.getError().message;
                        return interfaces::Unexpected(std::move(status));
                    }
                    return applied;
                }
            }
            replaced = std::exchange(m_config, std::move(config));
        }
        // Released after the lock, outside the renderer's critical section.
        return {};
    }

    interfaces::Result<bool> exportsDmaBuf() override
    {
        std::lock_guard<std::mutex> configLock(m_configMutex);
        // An attached renderer answers with the output it uses.
        if (m_handle)
        {
            return static_cast<bool>(m_dmaBufOutput);
        }
        // Loading asks the library again, so a library that offers its output only once its system is initialized
        // answers after any renderer of it was created.
        auto provider = loadProvider(*m_config);
        if (!provider)
        {
            return interfaces::Unexpected(provider.getError());
        }
        // Loading merged what the library answers now.
        return static_cast<bool>(selectDmaBufOutput(*provider.getValue(), {}));
    }

private:
    bool _cuda() const
    {
        return m_device == FrameDevice::eCuda;
    }

    /** @brief The entry points of the attached renderer's library. */
    const Api& _api() const
    {
        return m_provider->api;
    }

    interfaces::Unexpected _lastFailure(const std::string& operation) const
    {
        return lastFailureOf(_api(), operation);
    }

    void _unmap(ovrtx_renderer_t* renderer, ovrtx_render_var_output_map_handle_t map) const
    {
        _api().unmap_render_var_output(renderer, map, ovrtx_cuda_sync_t{ _cuda() ? g_kCudaUnmappingStream : 0, 0 });
    }

    /**
     * @brief Select the export of the next step's outputs, only while a product presents natively.
     * @param[in] mode ISAACSIM_DMA_BUF_OUTPUT_DISABLED, _EXPORT, or _EXPORT_ONLY when no output of the step needs host
     *     pixels.
     */
    void _selectNativeOutput(ovrtx_renderer_t* renderer, int mode)
    {
        if (!m_dmaBufOutput || m_nativeOutput == mode)
        {
            return;
        }
        std::string refusal;
        if (m_dmaBufOutput.setEnabled(renderer, mode, refusal).status != OVRTX_API_SUCCESS)
        {
            // Native images are optional: this step exports nothing and the next one asks again. What the library
            // still selects is unknown, so it may be skipping host pixels.
            if (!m_selectionRejected)
            {
                const std::string_view reason = refusal.empty() ? view(_api().get_last_error()) : refusal;
                static const common::logging::Logger s_kLogger("isaacsim.rendering.manager");
                s_kLogger.log(common::logging::LogLevel::eWarning,
                              "The renderer library rejected its DMA-BUF output selection, so frames carry no native "
                              "images until it accepts one; further rejections of this attachment are not logged" +
                                  (reason.empty() ? std::string() : ": " + std::string(reason)));
                m_selectionRejected = true;
            }
            m_nativeOutput.reset();
            m_hostPixelsMayBeSkipped = true;
            return;
        }
        m_nativeOutput = mode;
        m_hostPixelsMayBeSkipped = mode == ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY;
    }

    /** @brief Lease an RGBA8 output as a DMA-BUF image, or return a null lease when it cannot be exported. */
    isaacsim_dma_buf_output_v1 _acquireNative(ovrtx_renderer_t* renderer, ovrtx_render_var_output_handle_t output)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "ProviderBackend._step.acquire_native");
        const auto& extension = m_dmaBufOutput;
        isaacsim_dma_buf_output_v1 native = noLease();
        // Outputs that are not RGBA8 color are refused here and keep CPU readback.
        if (extension.acquire(renderer, output, ovrtx_timeout_infinite, native).status != OVRTX_API_SUCCESS ||
            !native.lease)
        {
            return noLease();
        }
        if (native.fd < 0 || native.drm_format != ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT || native.width == 0 ||
            native.height == 0 || native.row_pitch_bytes < uint64_t{ native.width } * 4 ||
            native.allocation_bytes < uint64_t{ native.row_pitch_bytes } * native.height)
        {
            extension.release(native.lease);
            return noLease();
        }
        return native;
    }

    /** @brief Render one step and map or export its outputs; the caller holds the renderer lock. */
    interfaces::Result<void> _step(const std::vector<std::string>& products,
                                   double deltaSeconds,
                                   uint64_t ordinal,
                                   const std::vector<PickRegion>& picks,
                                   const std::set<std::string>& nativeProducts,
                                   bool cpuReadback,
                                   RenderOutput& rendered,
                                   std::vector<MappedImage>& images)
    {
        ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
        ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ProviderBackend._step");

        const bool profile = isProfilingEnabled();
        const double started = profile ? getCurrentTimeMilliseconds() : 0.0;
        ovrtx_renderer_t* renderer = m_handle->renderer;
        {
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ProviderBackend._step.stage_update");
            for (const auto& pick : picks)
            {
                const ovrtx_pick_query_desc_t query{ { pick.product.data(), pick.product.size() },
                                                     static_cast<float>(pick.left),
                                                     static_cast<float>(pick.top),
                                                     static_cast<float>(pick.right),
                                                     static_cast<float>(pick.bottom),
                                                     0 };
                if (_api().enqueue_pick_query(renderer, &query).status != OVRTX_API_SUCCESS)
                {
                    return _lastFailure("pick query");
                }
            }
            if (m_inputWindow.update(renderer, ordinal, _api().update_from_stage).status != OVRTX_API_SUCCESS)
            {
                return _lastFailure("stage update");
            }
        }
        const double enqueued = profile ? getCurrentTimeMilliseconds() : 0.0;
        auto selected = _applySelection();
        if (!selected)
        {
            return selected;
        }
        // Allocations are chosen when the step is submitted, so this applies to the frames rendered below.
        // The library may skip host pixels of the whole step, so only a step whose every product presents natively,
        // without CPU readback, lets it.
        const auto presents = [&](const std::string& product) { return nativeProducts.count(product) != 0; };
        const bool native = std::any_of(products.begin(), products.end(), presents);
        const bool exportOnly = !cpuReadback && std::all_of(products.begin(), products.end(), presents);
        const int mode = !native    ? ISAACSIM_DMA_BUF_OUTPUT_DISABLED :
                         exportOnly ? ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY :
                                      ISAACSIM_DMA_BUF_OUTPUT_EXPORT;
        _selectNativeOutput(renderer, mode);

        std::vector<ovx_string_t> productStrings;
        productStrings.reserve(products.size());
        for (const auto& product : products)
        {
            productStrings.push_back({ product.data(), product.size() });
        }
        ovrtx_step_result_handle_t stepHandle = OVRTX_INVALID_STEP_RESULT_HANDLE;
        const auto stepped = [&]
        {
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ProviderBackend._step.submit");
            return _api().step_with_stage(
                renderer, { productStrings.data(), productStrings.size() }, deltaSeconds, ordinal, &stepHandle);
        }();
        if (stepped.status != OVRTX_API_SUCCESS)
        {
            return _lastFailure("render step");
        }
        StepResult result{ _api(), renderer, stepHandle };
        const double submitted = profile ? getCurrentTimeMilliseconds() : 0.0;
        {
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ProviderBackend._step.wait");
            ovrtx_op_wait_result_t waited{};
            if (_api().wait_op(renderer, stepped.op_index, ovrtx_timeout_infinite, &waited).status != OVRTX_API_SUCCESS)
            {
                return _lastFailure("render step");
            }
            // Earlier operations of this step, such as the stage update, report their failures here.
            if (waited.num_error_ops > 0 && waited.error_op_ids)
            {
                return failure("render step", view(_api().get_last_op_error(waited.error_op_ids[0])));
            }
        }
        const double completed = profile ? getCurrentTimeMilliseconds() : 0.0;
        ovrtx_render_product_set_outputs_t outputs{};
        {
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ProviderBackend._step.fetch");
            if (_api().fetch_results(renderer, stepHandle, ovrtx_timeout_infinite, &outputs).status != OVRTX_API_SUCCESS)
            {
                return _lastFailure("result fetch");
            }
            if (outputs.status == OVRTX_EVENT_FAILURE)
            {
                return failure("render step", view(outputs.error_message));
            }
        }
        const double fetched = profile ? getCurrentTimeMilliseconds() : 0.0;

        {
            ISAACSIM_PROFILE_REGION(
                s_kCategory, OVPC_INSTRUMENT_NVTX | OVPC_INSTRUMENT_RECORD, "ProviderBackend._step.map");
            for (size_t productIndex = 0; productIndex < outputs.output_count; ++productIndex)
            {
                const auto& product = outputs.outputs[productIndex];
                const std::string productPath(view(product.render_product_path));
                if (product.output_frame_count > 0)
                {
                    rendered.framed.push_back(productPath);
                }
                for (size_t frameIndex = 0; frameIndex < product.output_frame_count; ++frameIndex)
                {
                    const auto& frame = product.output_frames[frameIndex];
                    // A step can produce several frames of a product; images are published from the newest one only.
                    const bool newest = frameIndex + 1 == product.output_frame_count;
                    for (size_t varIndex = 0; varIndex < frame.render_var_count; ++varIndex)
                    {
                        const auto& var = frame.output_render_vars[varIndex];
                        if (isPickHit(var))
                        {
                            auto hits = _readPickHits(renderer, var.output_handle);
                            if (!hits)
                            {
                                return interfaces::Unexpected(hits.getError());
                            }
                            rendered.picks.push_back({ productPath, std::move(hits.getValue()) });
                        }
                        else if (newest)
                        {
                            rendered.returned.emplace_back(productPath, std::string(view(var.render_var_path)));
                            MappedImage image{ productPath, std::string(view(var.render_var_path)) };
                            const bool exported = m_nativeOutput.value_or(ISAACSIM_DMA_BUF_OUTPUT_DISABLED) !=
                                                      ISAACSIM_DMA_BUF_OUTPUT_DISABLED &&
                                                  nativeProducts.count(productPath) != 0;
                            if (exported)
                            {
                                image.native = _acquireNative(renderer, var.output_handle);
                            }
                            // Pixels are still read when export fails, so the frame is never empty.
                            if (cpuReadback || !image.native.lease)
                            {
                                auto mapped = _mapImage(renderer, var.output_handle, image);
                                if (!mapped && m_hostPixelsMayBeSkipped && image.refused)
                                {
                                    // The library may have skipped the host pixels of an output it did not export, so
                                    // only this output fails.
                                    image.error = mapped.getError().message;
                                }
                                else if (!mapped)
                                {
                                    // render() releases its lease, if any.
                                    images.push_back(std::move(image));
                                    return mapped;
                                }
                            }
                            if (image.mapped || image.native.lease || !image.error.empty())
                            {
                                images.push_back(std::move(image));
                            }
                        }
                    }
                }
            }
        }
        if (profile)
        {
            const double mapped = getCurrentTimeMilliseconds();
            // CPU wall times include existing blocking calls, not independent GPU timings. Enqueue includes picks;
            // mapping includes output traversal and pick reads. No extra synchronization is introduced.
            std::fprintf(stderr,
                         "OVRTXPROF products=%zu device=%s stage_enqueue_cpu_ms=%.3f selection_submit_cpu_ms=%.3f "
                         "wait_cpu_ms=%.3f fetch_cpu_ms=%.3f map_cpu_ms=%.3f total_cpu_ms=%.3f\n",
                         products.size(), _cuda() ? "cuda" : "cpu", enqueued - started, submitted - enqueued,
                         completed - submitted, fetched - completed, mapped - fetched, mapped - started);
        }
        return {};
    }

    /** @brief Map an image output's pixels into the image, unless the output holds no image. */
    interfaces::Result<void> _mapImage(ovrtx_renderer_t* renderer,
                                       ovrtx_render_var_output_handle_t output,
                                       MappedImage& image)
    {
        const ovrtx_map_output_description_t description{ _cuda() ? OVRTX_MAP_DEVICE_TYPE_CUDA : OVRTX_MAP_DEVICE_TYPE_CPU,
                                                          _cuda() ? g_kCudaMappingStream : 0 };
        ovrtx_render_var_output_t mapped{};
        if (_api().map_render_var_output(renderer, output, &description, ovrtx_timeout_infinite, &mapped).status !=
            OVRTX_API_SUCCESS)
        {
            image.refused = true;
            return _lastFailure("output mapping");
        }
        const auto fail = [&](interfaces::Unexpected error)
        {
            _unmap(renderer, mapped.map_handle);
            return error;
        };
        if (mapped.status == OVRTX_EVENT_FAILURE)
        {
            image.refused = true;
            return fail(failure("output mapping", view(mapped.error_message)));
        }
        if (mapped.num_tensors == 0 || !mapped.tensors[0].dl)
        {
            _unmap(renderer, mapped.map_handle);
            return {};
        }
        const DLTensor& tensor = *mapped.tensors[0].dl;
        if (tensor.device.device_type != kDLCPU && tensor.device.device_type != kDLCUDA)
        {
            return fail(interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eNotSupported, "OVRTX output is not in host or CUDA memory", {} }));
        }
        if (tensor.ndim < 0 || static_cast<size_t>(tensor.ndim) > g_kMaxImageDimensions)
        {
            return fail(interfaces::Unexpected(interfaces::Status{
                interfaces::StatusCode::eNotSupported, "OVRTX output has more dimensions than a frame describes", {} }));
        }
        image.mapped = true;
        image.map = mapped.map_handle;
        image.tensor = tensor;
        image.readyEvent = mapped.cuda_sync.wait_event;
        return {};
    }

    /** @brief Hand a mapping to an image that unmaps it, from any thread, when its last reference goes away. */
    std::shared_ptr<RenderedImage> _wrap(const MappedImage& mapped) const
    {
        auto image = std::make_shared<RenderedImage>();
        const DLTensor& tensor = mapped.tensor;
        image->data = tensor.data;
        image->byteOffset = tensor.byte_offset;
        image->deviceType = static_cast<int32_t>(tensor.device.device_type);
        image->deviceId = tensor.device.device_id;
        image->dtypeCode = tensor.dtype.code;
        image->dtypeBits = tensor.dtype.bits;
        image->dtypeLanes = tensor.dtype.lanes;
        image->shape.assign(tensor.shape, tensor.shape + tensor.ndim);
        if (tensor.strides)
        {
            image->strides.assign(tensor.strides, tensor.strides + tensor.ndim);
        }
#if defined(__linux__)
        if (_cuda())
        {
            image->waitUntilReady = [event = mapped.readyEvent]() { waitForCudaImage(event); };
        }
#endif
        image->release = [handle = m_handle, map = mapped.map, stream = _cuda() ? g_kCudaUnmappingStream : 0]()
        {
            std::lock_guard<std::mutex> lock(handle->mutex);
            handle->provider->api.unmap_render_var_output(handle->renderer, map, ovrtx_cuda_sync_t{ stream, 0 });
        };
        return image;
    }

    /** @brief Hand a lease to a native image that releases it, from any thread, when its last reference goes away. */
    std::shared_ptr<const common::frames::NativeImage> _wrapNative(const MappedImage& mapped) const
    {
        if (!mapped.native.lease)
        {
            return nullptr;
        }
        /** @brief Describes the leased allocation through its borrowed descriptor until the lease is released. */
        struct LeasedImage
        {
            LeasedImage() = default;
            LeasedImage(const LeasedImage&) = delete;
            LeasedImage& operator=(const LeasedImage&) = delete;

            ~LeasedImage()
            {
                // The lease owns the descriptor. Releasing it takes no renderer, so it needs no renderer lock.
                image.descriptor = -1;
                // A consumer that disappeared without confirming its GPU reads may still be reading.
                if (!image.reusable)
                {
                    static_cast<void>(extension.abandon(lease));
                }
                extension.release(lease);
            }

            presentation::DmaBufImage image;
            // Keeps the renderer alive until the lease is released.
            std::shared_ptr<Handle> handle;
            // The output that made the lease.
            DmaBufOutputTable extension;
            void* lease = nullptr;
        };
        auto leased = std::make_shared<LeasedImage>();
        leased->handle = m_handle;
        leased->extension = m_dmaBufOutput;
        // The library completed production before acquire() returned, so the image needs no completion.
        leased->lease = mapped.native.lease;
        leased->image.descriptor = mapped.native.fd;
        leased->image.width = mapped.native.width;
        leased->image.height = mapped.native.height;
        leased->image.stride = mapped.native.row_pitch_bytes;
        leased->image.size = mapped.native.allocation_bytes;
        leased->image.modifier = mapped.native.modifier;
        return std::shared_ptr<const common::frames::NativeImage>(leased, &leased->image);
    }

    interfaces::Result<std::vector<std::string>> _readPickHits(ovrtx_renderer_t* renderer,
                                                               ovrtx_render_var_output_handle_t output)
    {
        const ovrtx_map_output_description_t description{ OVRTX_MAP_DEVICE_TYPE_CPU, 0 };
        ovrtx_render_var_output_t mapped{};
        if (_api().map_render_var_output(renderer, output, &description, ovrtx_timeout_infinite, &mapped).status !=
            OVRTX_API_SUCCESS)
        {
            return _lastFailure("pick result mapping");
        }
        class Unmap
        {
        public:
            Unmap(const Api& api, ovrtx_renderer_t* renderer, ovrtx_render_var_output_map_handle_t map)
                : m_api(api), m_renderer(renderer), m_map(map)
            {
            }
            ~Unmap()
            {
                m_api.unmap_render_var_output(m_renderer, m_map, ovrtx_cuda_sync_t{ 0, 0 });
            }

        private:
            const Api& m_api;
            ovrtx_renderer_t* m_renderer;
            ovrtx_render_var_output_map_handle_t m_map;
        } unmap{ _api(), renderer, mapped.map_handle };
        if (mapped.status == OVRTX_EVENT_FAILURE)
        {
            return failure("pick result mapping", view(mapped.error_message));
        }
        if (uint32Param(mapped, "magic") != OVRTX_PICK_HIT_MAGIC ||
            uint32Param(mapped, "version") != OVRTX_PICK_HIT_VERSION)
        {
            return failure("pick result mapping", "unexpected pick result layout");
        }

        const uint64_t hitCount = uint32Param(mapped, "hitCount").value_or(0);
        const DLTensor* primPaths = nullptr;
        for (size_t index = 0; index < mapped.num_tensors; ++index)
        {
            const auto& tensor = mapped.tensors[index];
            if (tensor.name && view(*tensor.name) == "primPath")
            {
                primPaths = tensor.dl;
            }
        }
        std::vector<std::string> paths;
        if (!primPaths || hitCount == 0)
        {
            return paths;
        }
        const bool contiguous =
            !primPaths->strides || primPaths->ndim <= 1 ||
            (primPaths->ndim == 2 && primPaths->strides[1] == 1 && primPaths->strides[0] == primPaths->shape[1]);
        if (primPaths->device.device_type != kDLCPU || primPaths->dtype.bits != 8 * sizeof(ovx_primpath_t) ||
            primPaths->dtype.lanes != 1 || !contiguous ||
            (primPaths->ndim == 1 && primPaths->strides && primPaths->strides[0] != 1))
        {
            return failure("pick result mapping", "unexpected prim path layout");
        }
        int64_t available = 1;
        for (int32_t axis = 0; axis < primPaths->ndim; ++axis)
        {
            available *= primPaths->shape[axis];
        }
        const uint64_t count = std::min<uint64_t>(hitCount, static_cast<uint64_t>(std::max<int64_t>(available, 0)));
        path_dictionary_instance_t dictionary{};
        if (_api().get_path_dictionary(renderer, &dictionary).status != OVRTX_API_SUCCESS)
        {
            return _lastFailure("path dictionary lookup");
        }
        const auto* ids =
            reinterpret_cast<const ovx_primpath_t*>(static_cast<const char*>(primPaths->data) + primPaths->byte_offset);
        for (uint64_t hit = 0; hit < count; ++hit)
        {
            auto path = primPathToString(dictionary, ids[hit]);
            if (!path.empty() && std::find(paths.begin(), paths.end(), path) == paths.end())
            {
                paths.push_back(std::move(path));
            }
        }
        return paths;
    }

    /** @brief Update renderer-only membership after stage synchronization, under the renderer lock. */
    interfaces::Result<void> _applySelection()
    {
        if (m_selection == m_appliedSelection)
        {
            return {};
        }
        auto* renderer = m_handle->renderer;
        if (!m_selectionStyleConfigured)
        {
            const uint8_t group = 1;
            // An outline width of 0 keeps the renderer's configured width.
            const ovrtx_selection_group_style_t style{ { 1.0f, 0.6f, 0.0f, 1.0f },
                                                       { 0.0f, 0.0f, 0.0f, 0.0f },
                                                       /*outline_width=*/0.0f };
            const auto styled = _api().set_selection_group_styles(renderer, &group, &style, 1);
            if (styled.status != OVRTX_API_SUCCESS)
            {
                return _lastFailure("selection style");
            }
            m_selectionStyleConfigured = true;
        }
        std::vector<ovx_string_t> paths;
        std::vector<uint8_t> groups;
        for (const auto& path : m_appliedSelection)
        {
            if (!std::binary_search(m_selection.begin(), m_selection.end(), path))
            {
                paths.push_back({ path.data(), path.size() });
                groups.push_back(0);
            }
        }
        for (const auto& path : m_selection)
        {
            if (!std::binary_search(m_appliedSelection.begin(), m_appliedSelection.end(), path))
            {
                paths.push_back({ path.data(), path.size() });
                groups.push_back(1);
            }
        }
        const auto selected =
            _api().set_selection_outline_group_strings(renderer, paths.data(), paths.size(), groups.data());
        if (selected.status != OVRTX_API_SUCCESS)
        {
            return _lastFailure("selection membership");
        }
        // The render step waits for these stream-ordered operations and checks their errors.
        m_appliedSelection = m_selection;
        return {};
    }

    // Frame storage; attach() selects CUDA for native presentation when the library exports no DMA-BUF images.
    FrameDevice m_device;
    bool m_gpuPresentation;
    // Guards the settings, and the handle against attach and detach while other threads apply settings. Taken before
    // the renderer lock.
    std::mutex m_configMutex;
    // The renderer library and its settings; makeRenderer() requires them.
    std::shared_ptr<const registration::ProviderConfig> m_config;
    Provider* m_provider = nullptr;
    std::shared_ptr<Handle> m_handle;
    std::vector<std::string> m_selection;
    std::vector<std::string> m_appliedSelection;
    bool m_selectionStyleConfigured = false;
    // The DMA-BUF output selected when the renderer was attached, or none.
    DmaBufOutputTable m_dmaBufOutput;
    // Where the next step's inputs start, declared to the attached library before its standard stage update.
    InputWindow m_inputWindow;
    // The export selected for the renderer's outputs, or empty until the first render selects it, since a renderer
    // taken over from a closed world keeps its last selection.
    std::optional<int> m_nativeOutput;
    // Whether the library may skip host pixels: it accepted ISAACSIM_DMA_BUF_OUTPUT_EXPORT_ONLY last, or rejected a
    // selection, after which its selection is unknown. Outputs that cannot be mapped then fail alone.
    bool m_hostPixelsMayBeSkipped = false;
    // Whether a rejected selection was logged for this attachment.
    bool m_selectionRejected = false;
};

} // namespace

std::unique_ptr<RendererBackend> createRendererBackend(FrameDevice device,
                                                       bool gpuPresentation,
                                                       std::shared_ptr<const registration::ProviderConfig> config)
{
    return std::make_unique<ProviderBackend>(device, gpuPresentation, std::move(config));
}

} // namespace details

void releaseRendererSystem()
{
    // Settings released here are destroyed after the locks, since their destructor is library code.
    std::vector<std::shared_ptr<const registration::ProviderConfig>> released;
    auto& registry = details::providers();
    std::lock_guard<std::mutex> registryLock(registry.mutex);
    registry.released = true;
    for (auto& provider : registry.loaded)
    {
        auto& system = provider->system;
        std::lock_guard<std::mutex> lock(system.mutex);
        if (system.idle)
        {
            provider->api.destroy_renderer(std::exchange(system.idle, nullptr));
        }
        released.push_back(std::exchange(system.idleSettings, nullptr));
        if (system.retained && !system.released)
        {
            static_cast<void>(provider->api.shutdown());
        }
        system.released = true;
    }
}

common::interfaces::Result<void> registerRendererSchemas(const registration::ProviderConfig& library)
{
    auto provider = details::loadProvider(library);
    if (!provider)
    {
        return common::interfaces::Unexpected(provider.getError());
    }
    // Always succeeds; a registration after USD loaded only logs a warning.
    const ovrtx_config_t schemas{ nullptr, 0 };
    static_cast<void>(provider.getValue()->api.register_schema_paths(&schemas));
    return {};
}

} // namespace manager
} // namespace rendering
} // namespace isaacsim
