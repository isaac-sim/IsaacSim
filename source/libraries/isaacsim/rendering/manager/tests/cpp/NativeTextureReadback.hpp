// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <isaacsim/rendering/registration/DmaBufOutput.h>

#if defined(__linux__)
#    include <EGL/egl.h>
#    include <EGL/eglext.h>
#    include <GL/glcorearb.h>
#    include <nlohmann/json.hpp>

#    include <cstdint>
#    include <memory>
#    include <stdexcept>
#    include <string>
#    include <vector>

namespace native_texture_test
{
/** @brief Import exported DMA-BUFs into a separate OpenGL context and read actual consumer-visible pixels. */
class TextureReader
{
public:
    explicit TextureReader(int cudaDevice)
        : m_previousDisplay(eglGetCurrentDisplay()),
          m_previousContext(eglGetCurrentContext()),
          m_previousDraw(eglGetCurrentSurface(EGL_DRAW)),
          m_previousRead(eglGetCurrentSurface(EGL_READ)),
          m_previousApi(eglQueryAPI())
    {
        try
        {
            auto queryDevices = load<PFNEGLQUERYDEVICESEXTPROC>("eglQueryDevicesEXT");
            auto queryDevice = load<PFNEGLQUERYDEVICEATTRIBEXTPROC>("eglQueryDeviceAttribEXT");
            auto platformDisplay = load<PFNEGLGETPLATFORMDISPLAYEXTPROC>("eglGetPlatformDisplayEXT");
            EGLint count = 0;
            _require(queryDevices(0, nullptr, &count) && count > 0, "enumerate EGL devices");
            std::vector<EGLDeviceEXT> devices(static_cast<size_t>(count));
            _require(queryDevices(count, devices.data(), &count), "read EGL devices");
            for (const auto device : devices)
            {
                EGLAttrib ordinal = -1;
                if (queryDevice(device, EGL_CUDA_DEVICE_NV, &ordinal) && ordinal == cudaDevice)
                {
                    m_display = platformDisplay(EGL_PLATFORM_DEVICE_EXT, device, nullptr);
                    break;
                }
            }
            _require(m_display != EGL_NO_DISPLAY && eglInitialize(m_display, nullptr, nullptr), "initialize EGL display");
            _require(eglBindAPI(EGL_OPENGL_API), "bind OpenGL");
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
            EGLConfig configuration = nullptr;
            _require(
                eglChooseConfig(m_display, attributes, &configuration, 1, &count) && count == 1, "choose EGL config");
            m_context = eglCreateContext(m_display, configuration, EGL_NO_CONTEXT, nullptr);
            const EGLint surfaceAttributes[] = { EGL_WIDTH, 1, EGL_HEIGHT, 1, EGL_NONE };
            m_surface = eglCreatePbufferSurface(m_display, configuration, surfaceAttributes);
            _require(m_context != EGL_NO_CONTEXT && m_surface != EGL_NO_SURFACE, "create consumer EGL context");
            _bind();
#    define LOAD_READER(member, symbol) member = load<decltype(member)>(symbol)
            LOAD_READER(m_createImage, "eglCreateImageKHR");
            LOAD_READER(m_destroyImage, "eglDestroyImageKHR");
            LOAD_READER(m_generateTextures, "glGenTextures");
            LOAD_READER(m_deleteTextures, "glDeleteTextures");
            LOAD_READER(m_bindTexture, "glBindTexture");
            LOAD_READER(m_targetImage, "glEGLImageTargetTexture2DOES");
            LOAD_READER(m_generateFramebuffers, "glGenFramebuffers");
            LOAD_READER(m_deleteFramebuffers, "glDeleteFramebuffers");
            LOAD_READER(m_bindFramebuffer, "glBindFramebuffer");
            LOAD_READER(m_framebufferTexture, "glFramebufferTexture2D");
            LOAD_READER(m_checkFramebuffer, "glCheckFramebufferStatus");
            LOAD_READER(m_readBuffer, "glReadBuffer");
            LOAD_READER(m_pixelStore, "glPixelStorei");
            LOAD_READER(m_readPixels, "glReadPixels");
            LOAD_READER(m_getError, "glGetError");
#    undef LOAD_READER
        }
        catch (...)
        {
            _close();
            throw;
        }
    }
    ~TextureReader()
    {
        _close();
    }
    TextureReader(const TextureReader&) = delete;
    TextureReader& operator=(const TextureReader&) = delete;

    /** @brief A cached imported texture, independent of the producer's NativeImage lease. */
    class Image
    {
    public:
        Image(TextureReader& reader, const nlohmann::json& description) : m_reader(reader)
        {
            m_width = description.at("codedSize").at("width").get<int>();
            m_height = description.at("codedSize").at("height").get<int>();
            const auto& pixmap = description.at("handle").at("nativePixmap");
            const auto& plane = pixmap.at("planes").at(0);
            const auto modifier = std::stoull(pixmap.at("modifier").get<std::string>());
            const EGLint attributes[] = { EGL_WIDTH,
                                          m_width,
                                          EGL_HEIGHT,
                                          m_height,
                                          EGL_LINUX_DRM_FOURCC_EXT,
                                          ISAACSIM_DMA_BUF_OUTPUT_DRM_FORMAT,
                                          EGL_DMA_BUF_PLANE0_FD_EXT,
                                          plane.at("fd").get<int>(),
                                          EGL_DMA_BUF_PLANE0_OFFSET_EXT,
                                          plane.at("offset").get<int>(),
                                          EGL_DMA_BUF_PLANE0_PITCH_EXT,
                                          plane.at("stride").get<int>(),
                                          EGL_DMA_BUF_PLANE0_MODIFIER_LO_EXT,
                                          static_cast<EGLint>(modifier & 0xffffffffu),
                                          EGL_DMA_BUF_PLANE0_MODIFIER_HI_EXT,
                                          static_cast<EGLint>(modifier >> 32),
                                          EGL_NONE };
            try
            {
                m_reader._bind();
                m_image = m_reader.m_createImage(
                    m_reader.m_display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attributes);
                _require(m_image != EGL_NO_IMAGE_KHR, "import native DMA-BUF");
                m_reader.m_generateTextures(1, &m_texture);
                m_reader.m_bindTexture(GL_TEXTURE_2D, m_texture);
                m_reader.m_targetImage(GL_TEXTURE_2D, m_image);
                m_reader.m_generateFramebuffers(1, &m_framebuffer);
                m_reader.m_bindFramebuffer(GL_FRAMEBUFFER, m_framebuffer);
                m_reader.m_framebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, m_texture, 0);
                _require(m_reader.m_checkFramebuffer(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE,
                         "imported texture is not readable");
                _require(m_reader.m_getError() == GL_NO_ERROR, "create imported texture reader");
            }
            catch (...)
            {
                _close();
                throw;
            }
        }
        ~Image()
        {
            _close();
        }
        Image(const Image&) = delete;
        Image& operator=(const Image&) = delete;

        std::vector<uint8_t> read()
        {
            m_reader._bind();
            m_reader.m_bindFramebuffer(GL_FRAMEBUFFER, m_framebuffer);
            m_reader.m_readBuffer(GL_COLOR_ATTACHMENT0);
            m_reader.m_pixelStore(GL_PACK_ALIGNMENT, 1);
            std::vector<uint8_t> pixels(static_cast<size_t>(m_width) * m_height * 4);
            m_reader.m_readPixels(0, 0, m_width, m_height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
            _require(m_reader.m_getError() == GL_NO_ERROR, "read imported RGBA pixels");
            return pixels;
        }

    private:
        void _close() noexcept
        {
            if (!eglMakeCurrent(m_reader.m_display, m_reader.m_surface, m_reader.m_surface, m_reader.m_context))
            {
                return;
            }
            if (m_framebuffer)
            {
                m_reader.m_deleteFramebuffers(1, &m_framebuffer);
            }
            if (m_texture)
            {
                m_reader.m_deleteTextures(1, &m_texture);
            }
            if (m_image != EGL_NO_IMAGE_KHR)
            {
                m_reader.m_destroyImage(m_reader.m_display, m_image);
            }
        }
        TextureReader& m_reader;
        EGLImageKHR m_image = EGL_NO_IMAGE_KHR;
        GLuint m_texture = 0;
        GLuint m_framebuffer = 0;
        int m_width = 0;
        int m_height = 0;
    };

private:
    static void _require(bool success, const char* operation)
    {
        if (!success)
        {
            throw std::runtime_error(std::string("Native texture test: ") + operation);
        }
    }
    template <class Function>
    static Function load(const char* name)
    {
        const auto function = reinterpret_cast<Function>(eglGetProcAddress(name));
        _require(function != nullptr, name);
        return function;
    }
    void _bind()
    {
        _require(eglBindAPI(EGL_OPENGL_API) && eglMakeCurrent(m_display, m_surface, m_surface, m_context),
                 "bind consumer context");
    }
    void _close() noexcept
    {
        if (m_previousDisplay != EGL_NO_DISPLAY)
        {
            eglMakeCurrent(m_previousDisplay, m_previousDraw, m_previousRead, m_previousContext);
        }
        else if (m_display != EGL_NO_DISPLAY)
        {
            eglMakeCurrent(m_display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        }
        if (m_context != EGL_NO_CONTEXT)
        {
            eglDestroyContext(m_display, m_context);
        }
        if (m_surface != EGL_NO_SURFACE)
        {
            eglDestroySurface(m_display, m_surface);
        }
        eglBindAPI(m_previousApi);
        // EGL displays are shared by OVRTX/OpenGL in this process; do not terminate one here.
    }

    EGLDisplay m_display = EGL_NO_DISPLAY;
    EGLContext m_context = EGL_NO_CONTEXT;
    EGLSurface m_surface = EGL_NO_SURFACE;
    EGLDisplay m_previousDisplay;
    EGLContext m_previousContext;
    EGLSurface m_previousDraw;
    EGLSurface m_previousRead;
    EGLenum m_previousApi;
    PFNEGLCREATEIMAGEKHRPROC m_createImage = nullptr;
    PFNEGLDESTROYIMAGEKHRPROC m_destroyImage = nullptr;
    PFNGLGENTEXTURESPROC m_generateTextures = nullptr;
    PFNGLDELETETEXTURESPROC m_deleteTextures = nullptr;
    PFNGLBINDTEXTUREPROC m_bindTexture = nullptr;
    void (*m_targetImage)(GLenum, void*) = nullptr;
    PFNGLGENFRAMEBUFFERSPROC m_generateFramebuffers = nullptr;
    PFNGLDELETEFRAMEBUFFERSPROC m_deleteFramebuffers = nullptr;
    PFNGLBINDFRAMEBUFFERPROC m_bindFramebuffer = nullptr;
    PFNGLFRAMEBUFFERTEXTURE2DPROC m_framebufferTexture = nullptr;
    PFNGLCHECKFRAMEBUFFERSTATUSPROC m_checkFramebuffer = nullptr;
    PFNGLREADBUFFERPROC m_readBuffer = nullptr;
    PFNGLPIXELSTOREIPROC m_pixelStore = nullptr;
    PFNGLREADPIXELSPROC m_readPixels = nullptr;
    PFNGLGETERRORPROC m_getError = nullptr;
};
}
#endif
