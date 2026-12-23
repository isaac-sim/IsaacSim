// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#include "GpuPresentation.hpp"

#include "RendererBackend.hpp"

#include <isaacsim/common/cuda/CudaRuntime.hpp>
#include <isaacsim/common/frames/Frame.hpp>
#include <isaacsim/common/profiling/Profiling.hpp>
#include <isaacsim/common/system/SharedLibrary.hpp>
#include <isaacsim/rendering/presentation/Completion.hpp>
#include <isaacsim/rendering/presentation/DmaBufImage.hpp>
#include <isaacsim/rendering/registration/DmaBufOutput.h>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#if defined(__linux__)
#    include <EGL/egl.h>
#    include <EGL/eglext.h>
#    include <GL/glcorearb.h>

#    include <cuda.h>
#    include <cudaEGL.h>
#    include <fcntl.h>
#    include <unistd.h>
#endif

namespace isaacsim
{
namespace rendering
{
namespace manager
{
namespace details
{
#if defined(__linux__)
namespace
{

void check(bool success, std::string_view operation)
{
    if (!success)
    {
        throw std::runtime_error(std::string("OVRTX GPU presentation: ").append(operation));
    }
}

/** @brief Resolve EGL only when native presentation first needs it. */
class Egl
{
public:
    Egl()
    {
        m_library = common::system::SharedLibrary::open("libEGL.so.1");
        check(m_library.isLoaded(), "EGL is unavailable: " + m_library.getError());
#    define LOAD_EGL(member, symbol)                                                                                   \
        member = reinterpret_cast<decltype(member)>(m_library.getSymbol(symbol));                                      \
        check(member != nullptr, symbol)
        LOAD_EGL(getProcAddress, "eglGetProcAddress");
        LOAD_EGL(getCurrentDisplay, "eglGetCurrentDisplay");
        LOAD_EGL(getCurrentContext, "eglGetCurrentContext");
        LOAD_EGL(getCurrentSurface, "eglGetCurrentSurface");
        LOAD_EGL(queryApi, "eglQueryAPI");
        LOAD_EGL(bindApi, "eglBindAPI");
        LOAD_EGL(makeCurrent, "eglMakeCurrent");
        LOAD_EGL(initialize, "eglInitialize");
        LOAD_EGL(chooseConfig, "eglChooseConfig");
        LOAD_EGL(createContext, "eglCreateContext");
        LOAD_EGL(createPbufferSurface, "eglCreatePbufferSurface");
        LOAD_EGL(destroyContext, "eglDestroyContext");
        LOAD_EGL(destroySurface, "eglDestroySurface");
#    undef LOAD_EGL
        // Initialized displays are shared process resources. Keep their entry points loaded
        // for the process lifetime, including after the last presentation bridge closes.
        m_library.keepLoaded();
    }
    Egl(const Egl&) = delete;
    Egl& operator=(const Egl&) = delete;

    template <class Function>
    Function loadGraphics(const char* name) const
    {
        const auto function = reinterpret_cast<Function>(getProcAddress(name));
        check(function != nullptr, name);
        return function;
    }

    decltype(&eglGetProcAddress) getProcAddress = nullptr;
    decltype(&eglGetCurrentDisplay) getCurrentDisplay = nullptr;
    decltype(&eglGetCurrentContext) getCurrentContext = nullptr;
    decltype(&eglGetCurrentSurface) getCurrentSurface = nullptr;
    decltype(&eglQueryAPI) queryApi = nullptr;
    decltype(&eglBindAPI) bindApi = nullptr;
    decltype(&eglMakeCurrent) makeCurrent = nullptr;
    decltype(&eglInitialize) initialize = nullptr;
    decltype(&eglChooseConfig) chooseConfig = nullptr;
    decltype(&eglCreateContext) createContext = nullptr;
    decltype(&eglCreatePbufferSurface) createPbufferSurface = nullptr;
    decltype(&eglDestroyContext) destroyContext = nullptr;
    decltype(&eglDestroySurface) destroySurface = nullptr;

private:
    common::system::SharedLibrary m_library;
};

const Egl& eglApi()
{
    static const Egl s_kApi;
    return s_kApi;
}

/** @brief Typed CUDA driver entry points, resolved through the process-wide driver so CPU-only hosts need no driver. */
class Cuda
{
public:
    Cuda()
    {
        const auto& runtime = common::cuda::CudaRuntime::getInstance(/*throwIfInvalid=*/false);
        check(runtime.isLoaded(), "CUDA driver is unavailable");
#    define LOAD_CUDA(member, symbol) member = _load<decltype(member)>(runtime, symbol)
        LOAD_CUDA(getPointerAttribute, "cuPointerGetAttribute");
        LOAD_CUDA(retainPrimaryContext, "cuDevicePrimaryCtxRetain");
        LOAD_CUDA(releasePrimaryContext, "cuDevicePrimaryCtxRelease_v2");
        LOAD_CUDA(pushContext, "cuCtxPushCurrent_v2");
        LOAD_CUDA(popContext, "cuCtxPopCurrent_v2");
        LOAD_CUDA(registerImage, "cuGraphicsEGLRegisterImage");
        LOAD_CUDA(unregisterResource, "cuGraphicsUnregisterResource");
        LOAD_CUDA(getFrame, "cuGraphicsResourceGetMappedEglFrame");
        LOAD_CUDA(copy2D, "cuMemcpy2DAsync_v2");
        LOAD_CUDA(createStream, "cuStreamCreate");
        LOAD_CUDA(destroyStream, "cuStreamDestroy_v2");
        LOAD_CUDA(synchronize, "cuStreamSynchronize");
        LOAD_CUDA(createEvent, "cuEventCreate");
        LOAD_CUDA(recordEvent, "cuEventRecord");
        LOAD_CUDA(queryEvent, "cuEventQuery");
        LOAD_CUDA(waitEvent, "cuEventSynchronize");
        LOAD_CUDA(destroyEvent, "cuEventDestroy_v2");
#    undef LOAD_CUDA
    }
    decltype(&cuPointerGetAttribute) getPointerAttribute = nullptr;
    decltype(&cuDevicePrimaryCtxRetain) retainPrimaryContext = nullptr;
    decltype(&cuDevicePrimaryCtxRelease) releasePrimaryContext = nullptr;
    decltype(&cuCtxPushCurrent) pushContext = nullptr;
    decltype(&cuCtxPopCurrent) popContext = nullptr;
    decltype(&cuGraphicsEGLRegisterImage) registerImage = nullptr;
    decltype(&cuGraphicsUnregisterResource) unregisterResource = nullptr;
    decltype(&cuGraphicsResourceGetMappedEglFrame) getFrame = nullptr;
    decltype(&cuMemcpy2DAsync) copy2D = nullptr;
    decltype(&cuStreamCreate) createStream = nullptr;
    decltype(&cuStreamDestroy) destroyStream = nullptr;
    decltype(&cuStreamSynchronize) synchronize = nullptr;
    decltype(&cuEventCreate) createEvent = nullptr;
    decltype(&cuEventRecord) recordEvent = nullptr;
    decltype(&cuEventQuery) queryEvent = nullptr;
    decltype(&cuEventSynchronize) waitEvent = nullptr;
    decltype(&cuEventDestroy) destroyEvent = nullptr;

private:
    template <class Function>
    static Function _load(const common::cuda::CudaRuntime& runtime, const char* name)
    {
        const auto function = runtime.getFunction<Function>(name);
        check(function != nullptr, name);
        return function;
    }
};

/** @brief Keep the CUDA driver and primary context alive independently of the renderer and broker threads. */
class PrimaryContext
{
public:
    PrimaryContext(std::shared_ptr<Cuda> api, int ordinal) : m_cuda(std::move(api)), m_device(ordinal)
    {
        check(m_cuda->retainPrimaryContext(&m_context, m_device) == CUDA_SUCCESS && m_context,
              "cannot retain the source CUDA device");
    }
    ~PrimaryContext()
    {
        m_cuda->releasePrimaryContext(m_device);
    }
    Cuda& getCuda() const
    {
        return *m_cuda;
    }
    CUcontext getContext() const
    {
        return m_context;
    }

private:
    std::shared_ptr<Cuda> m_cuda;
    int m_device;
    CUcontext m_context = nullptr;
};

/** @brief CUDA-only context binding for event waits on consumer threads; never changes EGL state. */
class CudaContextScope
{
public:
    explicit CudaContextScope(const PrimaryContext& owner) : m_cuda(owner.getCuda())
    {
        check(m_cuda.pushContext(owner.getContext()) == CUDA_SUCCESS, "cannot bind the completion CUDA context");
    }
    ~CudaContextScope()
    {
        CUcontext ignored = nullptr;
        m_cuda.popContext(&ignored);
    }

private:
    Cuda& m_cuda;
};

/** @brief Backend event resource; shared Completion owns waiting and retained source lifetime. */
class CopyEvent
{
public:
    explicit CopyEvent(std::shared_ptr<PrimaryContext> owner) : m_owner(std::move(owner))
    {
        check(m_owner->getCuda().createEvent(&m_event, CU_EVENT_DISABLE_TIMING | CU_EVENT_BLOCKING_SYNC) == CUDA_SUCCESS,
              "cannot create the image completion event");
    }
    ~CopyEvent()
    {
        try
        {
            CudaContextScope current(*m_owner);
            m_owner->getCuda().destroyEvent(m_event);
        }
        catch (...)
        {
            // A lost device reclaims its resources; destruction must remain noexcept.
        }
    }
    CopyEvent(const CopyEvent&) = delete;
    CopyEvent& operator=(const CopyEvent&) = delete;

    void record(CUstream stream)
    {
        check(m_owner->getCuda().recordEvent(m_event, stream) == CUDA_SUCCESS, "cannot record image completion");
    }
    bool isReadyInCurrentContext() const
    {
        // Pool polling runs on the copy worker with this bridge's CUDA context already current.
        const auto status = m_owner->getCuda().queryEvent(m_event);
        if (status == CUDA_ERROR_NOT_READY)
        {
            return false;
        }
        check(status == CUDA_SUCCESS, "image completion query failed");
        return true;
    }
    bool wait() const
    {
        CudaContextScope current(*m_owner);
        return m_owner->getCuda().waitEvent(m_event) == CUDA_SUCCESS;
    }

private:
    std::shared_ptr<PrimaryContext> m_owner;
    CUevent m_event = nullptr;
};

/** @brief Restore a caller's EGL and CUDA bindings even if optional presentation fails. */
class CurrentContext
{
public:
    CurrentContext(const Egl& egl, Cuda& cuda, CUcontext context, EGLDisplay display, EGLSurface surface, EGLContext eglContext)
        : m_egl(egl),
          m_cuda(cuda),
          m_display(egl.getCurrentDisplay()),
          m_context(egl.getCurrentContext()),
          m_draw(egl.getCurrentSurface(EGL_DRAW)),
          m_read(egl.getCurrentSurface(EGL_READ)),
          m_activeDisplay(display),
          m_api(egl.queryApi())
    {
        check(cuda.pushContext(context) == CUDA_SUCCESS, "cannot bind the source CUDA context");
        if (!egl.bindApi(EGL_OPENGL_API) || !egl.makeCurrent(display, surface, surface, eglContext))
        {
            egl.bindApi(m_api);
            CUcontext ignored = nullptr;
            cuda.popContext(&ignored);
            check(false, "cannot bind the export EGL context");
        }
    }
    ~CurrentContext()
    {
        m_egl.makeCurrent(m_activeDisplay, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        m_egl.bindApi(m_api);
        if (m_display != EGL_NO_DISPLAY)
        {
            m_egl.makeCurrent(m_display, m_draw, m_read, m_context);
        }
        CUcontext ignored = nullptr;
        m_cuda.popContext(&ignored);
    }

private:
    const Egl& m_egl;
    Cuda& m_cuda;
    EGLDisplay m_display;
    EGLContext m_context;
    EGLSurface m_draw, m_read;
    EGLDisplay m_activeDisplay;
    EGLenum m_api;
};
}

class GpuPresentation::Impl
{
public:
    struct Slot
    {
        GLuint texture = 0;
        EGLImageKHR eglImage = EGL_NO_IMAGE_KHR;
        CUgraphicsResource cudaImage = nullptr;
        CUarray array = nullptr;
        std::shared_ptr<presentation::DmaBufImage> image;
        std::shared_ptr<CopyEvent> event;
    };

    ~Impl()
    {
        // The owning bridge confirms completion before allowing this destructor to run.
        if (m_context != EGL_NO_CONTEXT && m_sourceContext)
        {
            try
            {
                for (auto& [key, slots] : m_pools)
                {
                    for (auto& slot : slots)
                    {
                        _destroy(slot);
                    }
                }
            }
            catch (...)
            {
                // Device loss must not terminate renderer shutdown.
            }
        }
        if (m_copyStream && m_primaryContext)
        {
            try
            {
                CudaContextScope current(*m_primaryContext);
                m_cuda->destroyStream(m_copyStream);
            }
            catch (...)
            {
            }
        }
        if (m_context != EGL_NO_CONTEXT)
        {
            m_egl.destroyContext(m_display, m_context);
        }
        if (m_surface != EGL_NO_SURFACE)
        {
            m_egl.destroySurface(m_display, m_surface);
        }
        // EGL displays are shared process resources (OpenGL may use the same device). Do not terminate one here.
    }

    bool finish() noexcept
    {
        if (m_copyCompletionFailed)
        {
            return false;
        }
        // Event waits require only CUDA, even if another client invalidated the EGL context.
        for (auto& [key, slots] : m_pools)
        {
            for (auto& slot : slots)
            {
                if (!slot.image->waitUntilReady())
                {
                    return false;
                }
            }
        }
        return true;
    }

    void removeProduct(const std::string& product)
    {
        if (!m_sourceContext || m_context == EGL_NO_CONTEXT)
        {
            return;
        }
        for (auto iterator = m_pools.begin(); iterator != m_pools.end();)
        {
            if (iterator->first.first == product)
            {
                for (auto& slot : iterator->second)
                {
                    _destroy(slot);
                }
                iterator = m_pools.erase(iterator);
            }
            else
            {
                ++iterator;
            }
        }
    }

    std::shared_ptr<const common::frames::NativeImage> copy(const std::string& product,
                                                            const std::string& renderVar,
                                                            const std::shared_ptr<RenderedImage>& source)
    {
        const auto& pixels = *source;
        if (!GpuPresentation::supports(pixels))
        {
            return {};
        }
        const auto width = static_cast<uint32_t>(pixels.shape[1]);
        const auto height = static_cast<uint32_t>(pixels.shape[0]);
        const size_t pitch = pixels.strides.empty() ? size_t(width) * 4 : static_cast<size_t>(pixels.strides[0]);
        const auto pointer = reinterpret_cast<CUdeviceptr>(pixels.data) + pixels.byteOffset;
        if (!m_sourceContext)
        {
            // Vulkan/VMM-backed OVRTX CUDA mappings need not report an owning CUDA context.
            // Consume the completed source through the device's retained primary context.
            auto owner = std::make_shared<PrimaryContext>(m_cuda, pixels.deviceId);
            _initialize(pixels.deviceId);
            m_primaryContext = std::move(owner);
            m_sourceContext = m_primaryContext->getContext();
            m_sourceDevice = pixels.deviceId;
        }
        check(pixels.deviceId == m_sourceDevice, "source CUDA device changed");
        CudaContextScope current(*m_primaryContext);
        if (!m_copyStream)
        {
            check(m_cuda->createStream(&m_copyStream, CU_STREAM_NON_BLOCKING) == CUDA_SUCCESS,
                  "cannot create copy stream");
        }
        int pointerDevice = -1;
        check(m_cuda->getPointerAttribute(&pointerDevice, CU_POINTER_ATTRIBUTE_DEVICE_ORDINAL, pointer) == CUDA_SUCCESS &&
                  pointerDevice == pixels.deviceId,
              "CUDA image device does not match its published device");
        // Poll every pool, including leased images and entries after the first reusable slot. A broker may
        // never describe intermediate publications, but completed copies must release their SDK mappings.
        for (auto& [key, pendingSlots] : m_pools)
        {
            for (auto& pending : pendingSlots)
            {
                pending.image->isReadyInProducerContext();
            }
        }
        auto& slots = m_pools[{ product, renderVar }];
        // Each output has a bounded pool. One output resizing cannot evict another output's reusable textures.
        for (auto iterator = slots.begin(); iterator != slots.end();)
        {
            if (!iterator->image->reusable || (iterator->image.use_count() == 1 &&
                                               (iterator->image->width != width || iterator->image->height != height)))
            {
                _destroy(*iterator);
                iterator = slots.erase(iterator);
            }
            else
            {
                ++iterator;
            }
        }
        auto available = std::find_if(slots.begin(), slots.end(),
                                      [width, height](const Slot& slot)
                                      {
                                          return slot.image.use_count() == 1 && slot.image->reusable &&
                                                 slot.image->width == width && slot.image->height == height &&
                                                 slot.image->isReadyInProducerContext();
                                      });
        if (available == slots.end())
        {
            // Slow or disconnected consumers cannot force unbounded GPU allocations.
            if (slots.size() >= s_kMaxTextureSlots)
            {
                return {};
            }
            slots.push_back(_create(width, height));
            available = std::prev(slots.end());
        }
        auto& slot = *available;
        // Exclusive ownership and successful completion above make this slot's event safe to record again.
        const auto event = slot.event;
        try
        {
            CUDA_MEMCPY2D copy{};
            copy.srcMemoryType = CU_MEMORYTYPE_DEVICE;
            copy.srcDevice = pointer;
            copy.srcPitch = pitch;
            copy.dstMemoryType = CU_MEMORYTYPE_ARRAY;
            copy.dstArray = slot.array;
            copy.WidthInBytes = size_t(width) * 4;
            copy.Height = height;
            // The worker has CPU-confirmed source readiness. Its nonblocking copy stream keeps
            // presentation dependencies off physics streams.
            check(m_cuda->copy2D(&copy, m_copyStream) == CUDA_SUCCESS, "device image copy failed");
            // Electron imports have no acquire fence. Its broker waits this event when describing the image,
            // allowing the simulation to prepare its next frame while the copy and preceding render finish.
            event->record(m_copyStream);
            slot.image->setCompletion(std::make_shared<presentation::Completion>(
                [event] { return event->wait(); }, [event] { return event->isReadyInCurrentContext(); }, source));
        }
        catch (...)
        {
            slot.image->retire();
            if (m_cuda->synchronize(m_copyStream) != CUDA_SUCCESS)
            {
                // The event may not have been recorded. Retain both endpoints and their contexts when
                // stream synchronization cannot establish that the submitted copy stopped using them.
                m_failedSource = source;
                m_copyCompletionFailed = true;
            }
            throw;
        }
        return slot.image;
    }

private:
    void _initialize(int device)
    {
        const auto queryDevices = m_egl.loadGraphics<PFNEGLQUERYDEVICESEXTPROC>("eglQueryDevicesEXT");
        const auto queryDevice = m_egl.loadGraphics<PFNEGLQUERYDEVICEATTRIBEXTPROC>("eglQueryDeviceAttribEXT");
        const auto platformDisplay = m_egl.loadGraphics<PFNEGLGETPLATFORMDISPLAYEXTPROC>("eglGetPlatformDisplayEXT");
        EGLint count = 0;
        check(queryDevices(0, nullptr, &count) && count > 0, "no EGL devices");
        std::vector<EGLDeviceEXT> devices(static_cast<size_t>(count));
        check(queryDevices(count, devices.data(), &count), "cannot enumerate EGL devices");
        EGLDisplay selectedDisplay = EGL_NO_DISPLAY;
        for (int index = 0; index < count; ++index)
        {
            EGLAttrib ordinal = -1;
            if (queryDevice(devices[index], EGL_CUDA_DEVICE_NV, &ordinal) && ordinal == device)
            {
                selectedDisplay = platformDisplay(EGL_PLATFORM_DEVICE_EXT, devices[index], nullptr);
                break;
            }
        }
        check(selectedDisplay != EGL_NO_DISPLAY && m_egl.initialize(selectedDisplay, nullptr, nullptr),
              "no EGL device matches the CUDA output");
        m_createImage = m_egl.loadGraphics<PFNEGLCREATEIMAGEKHRPROC>("eglCreateImageKHR");
        m_destroyImage = m_egl.loadGraphics<PFNEGLDESTROYIMAGEKHRPROC>("eglDestroyImageKHR");
        m_queryImage = m_egl.loadGraphics<PFNEGLEXPORTDMABUFIMAGEQUERYMESAPROC>("eglExportDMABUFImageQueryMESA");
        m_exportImage = m_egl.loadGraphics<PFNEGLEXPORTDMABUFIMAGEMESAPROC>("eglExportDMABUFImageMESA");
        m_generateTextures = m_egl.loadGraphics<PFNGLGENTEXTURESPROC>("glGenTextures");
        m_deleteTextures = m_egl.loadGraphics<PFNGLDELETETEXTURESPROC>("glDeleteTextures");
        m_bindTexture = m_egl.loadGraphics<PFNGLBINDTEXTUREPROC>("glBindTexture");
        m_textureParameter = m_egl.loadGraphics<PFNGLTEXPARAMETERIPROC>("glTexParameteri");
        m_textureImage = m_egl.loadGraphics<PFNGLTEXIMAGE2DPROC>("glTexImage2D");
        m_getError = m_egl.loadGraphics<PFNGLGETERRORPROC>("glGetError");
        m_finish = m_egl.loadGraphics<PFNGLFINISHPROC>("glFinish");

        const EGLenum previousApi = m_egl.queryApi();
        check(m_egl.bindApi(EGL_OPENGL_API), "OpenGL EGL API is unavailable");
        EGLContext selectedContext = EGL_NO_CONTEXT;
        EGLSurface selectedSurface = EGL_NO_SURFACE;
        try
        {
            const EGLint attributes[] = { EGL_SURFACE_TYPE,
                                          EGL_PBUFFER_BIT,
                                          EGL_RENDERABLE_TYPE,
                                          EGL_OPENGL_BIT,
                                          EGL_RED_SIZE,
                                          8,
                                          EGL_GREEN_SIZE,
                                          8,
                                          EGL_BLUE_SIZE,
                                          8,
                                          EGL_ALPHA_SIZE,
                                          8,
                                          EGL_NONE };
            EGLConfig config = nullptr;
            EGLint configs = 0;
            check(m_egl.chooseConfig(selectedDisplay, attributes, &config, 1, &configs) && configs == 1,
                  "cannot choose an export EGL configuration");
            const EGLint contextAttributes[] = { EGL_CONTEXT_MAJOR_VERSION, 3, EGL_CONTEXT_MINOR_VERSION, 3, EGL_NONE };
            selectedContext = m_egl.createContext(selectedDisplay, config, EGL_NO_CONTEXT, contextAttributes);
            const EGLint surfaceAttributes[] = { EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE };
            selectedSurface = m_egl.createPbufferSurface(selectedDisplay, config, surfaceAttributes);
            check(selectedContext != EGL_NO_CONTEXT && selectedSurface != EGL_NO_SURFACE,
                  "cannot create the export EGL context");
        }
        catch (...)
        {
            if (selectedContext != EGL_NO_CONTEXT)
            {
                m_egl.destroyContext(selectedDisplay, selectedContext);
            }
            if (selectedSurface != EGL_NO_SURFACE)
            {
                m_egl.destroySurface(selectedDisplay, selectedSurface);
            }
            m_egl.bindApi(previousApi);
            throw;
        }
        m_egl.bindApi(previousApi);
        m_display = selectedDisplay;
        m_context = selectedContext;
        m_surface = selectedSurface;
    }

    Slot _create(uint32_t width, uint32_t height)
    {
        CurrentContext current(m_egl, *m_cuda, m_sourceContext, m_display, m_surface, m_context);
        Slot slot;
        slot.image = std::make_shared<presentation::DmaBufImage>();
        try
        {
            m_generateTextures(1, &slot.texture);
            m_bindTexture(GL_TEXTURE_2D, slot.texture);
            m_textureParameter(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
            m_textureParameter(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
            m_textureImage(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
            m_bindTexture(GL_TEXTURE_2D, 0);
            check(m_getError() == GL_NO_ERROR, "cannot allocate an RGBA export texture");
            const EGLint attributes[] = { EGL_IMAGE_PRESERVED_KHR, EGL_TRUE, EGL_NONE };
            slot.eglImage = m_createImage(m_display, m_context, EGL_GL_TEXTURE_2D_KHR,
                                          reinterpret_cast<EGLClientBuffer>(uintptr_t(slot.texture)), attributes);
            check(slot.eglImage != EGL_NO_IMAGE_KHR, "cannot create a shareable EGL image");
            EGLint format = 0, planes = 0, stride = 0, offset = 0;
            EGLuint64KHR modifier = 0;
            check(m_queryImage(m_display, slot.eglImage, &format, &planes, &modifier) && planes == 1 &&
                      format == ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT,
                  "export texture is not single-plane RGBA8");
            check(m_exportImage(m_display, slot.eglImage, &slot.image->descriptor, &stride, &offset) &&
                      slot.image->descriptor >= 0 && stride > 0 && offset >= 0,
                  "DMA-BUF export is unavailable");
            check(fcntl(slot.image->descriptor, F_SETFD, FD_CLOEXEC) == 0, "cannot protect the DMA-BUF descriptor");
            const auto bytes = lseek(slot.image->descriptor, 0, SEEK_END);
            check(bytes > 0 && uint64_t(bytes) >= uint64_t(offset) + uint64_t(stride) * height,
                  "invalid DMA-BUF allocation size");
            slot.image->width = width;
            slot.image->height = height;
            slot.image->stride = stride;
            slot.image->offset = offset;
            slot.image->size = bytes;
            slot.image->modifier = modifier;
            // Finish allocation once before registering with CUDA. EGL registrations stay accessible without
            // per-frame map/unmap; describing a frame waits its CUDA event before any graphics consumer reads it.
            m_finish();
            // Do not use WRITE_DISCARD: importers retain this exact exported allocation across pool reuse.
            check(m_cuda->registerImage(&slot.cudaImage, slot.eglImage, CU_GRAPHICS_REGISTER_FLAGS_NONE) == CUDA_SUCCESS,
                  "CUDA/EGL image registration failed");
            // CUDA names this packed format ABGR; its byte order is RGBA.
            CUeglFrame frame{};
            check(m_cuda->getFrame(&frame, slot.cudaImage, 0, 0) == CUDA_SUCCESS &&
                      frame.frameType == CU_EGL_FRAME_TYPE_ARRAY && frame.planeCount == 1 && frame.width == width &&
                      frame.height == height && frame.numChannels == 4 && frame.cuFormat == CU_AD_FORMAT_UNSIGNED_INT8 &&
                      frame.eglColorFormat == CU_EGL_COLOR_FORMAT_ABGR && frame.frame.pArray[0],
                  "CUDA/EGL image is not a single-plane RGBA8 array");
            slot.array = frame.frame.pArray[0];
            slot.event = std::make_shared<CopyEvent>(m_primaryContext);
            return slot;
        }
        catch (...)
        {
            _destroy(slot);
            throw;
        }
    }

    void _destroy(Slot& slot)
    {
        check(slot.image->waitUntilReady(), "cannot release an export texture after failed copy completion");
        CurrentContext current(m_egl, *m_cuda, m_sourceContext, m_display, m_surface, m_context);
        if (slot.cudaImage)
        {
            m_cuda->unregisterResource(slot.cudaImage);
        }
        if (slot.eglImage != EGL_NO_IMAGE_KHR)
        {
            m_destroyImage(m_display, slot.eglImage);
        }
        if (slot.texture)
        {
            m_deleteTextures(1, &slot.texture);
        }
    }

    static constexpr size_t s_kMaxTextureSlots = 16;

    const Egl& m_egl = eglApi();
    std::shared_ptr<Cuda> m_cuda = std::make_shared<Cuda>();
    std::shared_ptr<PrimaryContext> m_primaryContext;
    CUcontext m_sourceContext = nullptr;
    int m_sourceDevice = -1;
    CUstream m_copyStream = nullptr;
    bool m_copyCompletionFailed = false;
    std::shared_ptr<RenderedImage> m_failedSource;
    EGLDisplay m_display = EGL_NO_DISPLAY;
    EGLSurface m_surface = EGL_NO_SURFACE;
    EGLContext m_context = EGL_NO_CONTEXT;
    std::map<std::pair<std::string, std::string>, std::vector<Slot>> m_pools;
    PFNEGLCREATEIMAGEKHRPROC m_createImage = nullptr;
    PFNEGLDESTROYIMAGEKHRPROC m_destroyImage = nullptr;
    PFNEGLEXPORTDMABUFIMAGEQUERYMESAPROC m_queryImage = nullptr;
    PFNEGLEXPORTDMABUFIMAGEMESAPROC m_exportImage = nullptr;
    PFNGLGENTEXTURESPROC m_generateTextures = nullptr;
    PFNGLDELETETEXTURESPROC m_deleteTextures = nullptr;
    PFNGLBINDTEXTUREPROC m_bindTexture = nullptr;
    PFNGLTEXPARAMETERIPROC m_textureParameter = nullptr;
    PFNGLTEXIMAGE2DPROC m_textureImage = nullptr;
    PFNGLGETERRORPROC m_getError = nullptr;
    PFNGLFINISHPROC m_finish = nullptr;
};
#else
class GpuPresentation::Impl
{
public:
    std::shared_ptr<const common::frames::NativeImage> copy(const std::string&,
                                                            const std::string&,
                                                            const std::shared_ptr<RenderedImage>&)
    {
        return {};
    }
    void removeProduct(const std::string&)
    {
    }
    bool finish() noexcept
    {
        return true;
    }
};
#endif

#if defined(__linux__)
void waitForCudaImage(uintptr_t event)
{
    // ovrtx_cuda_sync_t explicitly defines wait_event == 0 as "none". Mapping is synchronous except
    // for the optional returned event, so this case needs no further producer synchronization.
    if (!event)
    {
        return;
    }
    // Late Array retirement can still wait on SDK events during static teardown, so this is never destroyed.
    // The driver library itself stays loaded until process exit.
    static const Cuda& s_cuda = *new Cuda();
    // The event identifies its context; the retained SDK mapping keeps that context/event alive.
    check(s_cuda.waitEvent(reinterpret_cast<CUevent>(event)) == CUDA_SUCCESS, "source image CPU wait failed");
}
#endif

bool GpuPresentation::supports(const RenderedImage& pixels)
{
    if (pixels.deviceType != 2 || pixels.dtypeCode != 1 || pixels.dtypeBits != 8 || pixels.dtypeLanes != 1 ||
        pixels.shape.size() != 3 || pixels.shape[2] != 4 || pixels.shape[0] <= 0 || pixels.shape[1] <= 0 ||
        pixels.shape[0] > std::numeric_limits<int>::max() || pixels.shape[1] > std::numeric_limits<int>::max() / 4)
    {
        return false;
    }
    return pixels.strides.empty() || (pixels.strides.size() == 3 && pixels.strides[2] == 1 && pixels.strides[1] == 4 &&
                                      pixels.strides[0] >= pixels.shape[1] * 4);
}

GpuPresentation::GpuPresentation() = default;
GpuPresentation::~GpuPresentation()
{
    if (m_impl && !m_impl->finish())
    {
        // Unknown GPU completion is not permission to free either side of a copy. Preserve the source,
        // destination, driver and contexts for process lifetime rather than risking use-after-free.
        m_impl.release();
    }
}

std::shared_ptr<const common::frames::NativeImage> GpuPresentation::copy(const std::string& product,
                                                                         const std::string& renderVar,
                                                                         const std::shared_ptr<RenderedImage>& pixels)
{
    ISAACSIM_PROFILE_CATEGORY(s_kCategory, "isaacsim.rendering.manager");
    ISAACSIM_PROFILE_REGION(s_kCategory, OVPC_INSTRUMENT_NVTX, "GpuPresentation.copy");

    if (!m_impl)
    {
        m_impl = std::make_unique<Impl>();
    }
    return m_impl->copy(product, renderVar, pixels);
}

void GpuPresentation::removeProduct(const std::string& product)
{
    if (m_impl)
    {
        m_impl->removeProduct(product);
    }
}
}
}
}
}
