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

/*
 * EglHeadless.c — Headless EGL context via NVIDIA GPU device.
 *
 * Uses EGL_EXT_device_enumeration + EGL_EXT_platform_device to create
 * an OpenGL ES 3.1 context backed by an NVIDIA GPU, without X11.
 * The pbuffer surface acts as the default framebuffer for glReadPixels.
 */

#include "EglHeadless.h"

#include "GlLog.h"

#include <EGL/egl.h>
#include <EGL/eglext.h>

#include <stdint.h>
#ifdef _WIN32
#    include <EGL/eglext_angle.h> /* EGL_PLATFORM_ANGLE_* tokens (ANGLE provides EGL on Windows) */
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef EGL_EXT_platform_device
#    define EGL_PLATFORM_DEVICE_EXT 0x313F
#endif

/* ISAACSIM_LITE_GL_FORCE_SOFTWARE skips hardware EGL devices (Linux) or ANGLE backends
 * (Windows) so the software fallback can be exercised on a machine that has a
 * GPU. A real GPU-less host degrades automatically and needs no variable; this
 * is a test switch, documented only as such. Selection runs once per process,
 * so the variable must be set before the first context is created. `skipped`
 * names what the log line says is skipped. */
static int forceSoftwareRequested(const char* skipped)
{
    const char* value = getenv("ISAACSIM_LITE_GL_FORCE_SOFTWARE");
    const int requested = (value && *value && *value != '0');
    if (requested)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless",
                  "ISAACSIM_LITE_GL_FORCE_SOFTWARE set -- skipping hardware %s (QA)", skipped);
    }
    return requested;
}

/* ---- foreign (GLX) context suspend/restore; see egl_headless.h ------------
 * GLX is reached through dlopen/dlsym, never linked: this file must keep
 * building and running on hosts with no GLX at all (pure-EGL containers,
 * Windows/ANGLE). Everything below compiles to a
 * pair of no-ops off Linux. */
/* Which API actually backs this context. EGL is the default and the only one
 * off Linux; GLX is the fallback for a process that already uses GLX, where EGL
 * make-current is refused outright (see egl_headless.h). Everything below
 * dispatches on it, so lite.gl itself never has to know which one it got. */
enum
{
    ISAACSIM_LITE_GL_CTX_EGL = 0,
    ISAACSIM_LITE_GL_CTX_GLX = 1
};

struct EglHeadless
{
    int backend;
    EGLDisplay display;
    EGLContext context;
    EGLSurface surface;
    EGLConfig config;
    int width;
    int height;
    /* 1 when the context came up on a SOFTWARE rasteriser (Mesa llvmpipe, or
     * ANGLE D3D11 WARP/SwiftShader) because no GPU path was available or
     * ISAACSIM_LITE_GL_FORCE_SOFTWARE was set. Here it only skips 4x MSAA; see
     * liteGlEglHeadlessIsSoftware. Stays 0 for a GLX-backed context. */
    int softwareRendering;
    /* GLES version actually granted (see the ladder in liteGlEglHeadlessCreate).
     * minor < 1 means no compute/tessellation/geometry. 0 until a context is
     * created, and left 0 on the non-EGL backends. */
    int glesMajor;
    int glesMinor;
    /* GLX backend only (opaque: Display*, GLXContext, GLXFBConfig are pointers
     * and GLXPbuffer is an XID, so no X11/GLX headers are needed here -- this
     * file must still compile on hosts with no X11 development packages). */
    void* glxDpy;
    void* glxCtx;
    void* glxCfg;
    unsigned long glxPbuf;
    /* 1 once another EGL client terminated the display while this context was
     * not current, and a newer context or surface reuses one of its handles
     * (see markReusedHandlesLost). Its handles then name that newer object, so
     * no EGL call may use them. */
    int lost;
    /* Next EGL context in g_liveContexts. */
    struct EglHeadless* nextLive;
};

#if defined(__linux__)
#    include <dlfcn.h>
#    include <pthread.h>

typedef void* (*GlxGetCtxFn)(void);
typedef void* (*GlxGetDpyFn)(void);
typedef unsigned long (*GlxGetDrawFn)(void);
typedef int (*GlxMakeCurrentFn)(void*, unsigned long, void*);

static int g_glxProbed = 0;
static GlxGetCtxFn g_glXGetCurrentContext = NULL;
static GlxGetDpyFn g_glXGetCurrentDisplay = NULL;
static GlxGetDrawFn g_glXGetCurrentDrawable = NULL;
static GlxMakeCurrentFn g_glXMakeCurrent = NULL;

/* Thread-local: a suspend on one thread must not be restored by another. */
static __thread void* g_tSavedGlxCtx = NULL;
static __thread void* g_tSavedGlxDpy = NULL;
static __thread unsigned long g_tSavedGlxDraw = 0;

/* Guards the one-time probe below. This is NOT covered by the "lite.gl serializes
 * owned-context create/destroy" contract further down: liteGlGlxProbe runs from
 * liteGlEglHeadlessSuspendForeign, which liteGlRenderFrame calls on the RENDER
 * thread every frame, while an embedder can reach the same code from its UI
 * thread. */
static pthread_mutex_t g_glxProbeMu = PTHREAD_MUTEX_INITIALIZER;

/* POSIX specifies that dlsym can return function symbols, while ISO C does not
 * define a direct conversion from void* to a function pointer. Copying the
 * representation avoids a non-portable cast and keeps strict builds clean. */
#    define LITE_GL_LOAD_FUNCTION(destination, handle, symbolName)                                                     \
        do                                                                                                             \
        {                                                                                                              \
            void* loadedSymbol = dlsym((handle), (symbolName));                                                        \
            _Static_assert(                                                                                            \
                sizeof(destination) == sizeof(loadedSymbol), "Function and data pointers must have equal size");       \
            memcpy(&(destination), &loadedSymbol, sizeof(destination));                                                \
        } while (0)

static void liteGlGlxProbe(void)
{
    /* The published flag must be set only AFTER the pointers are stored. The
     * previous spelling set it first, so a second thread arriving mid-probe took
     * the early return, read NULL pointers, and concluded "GLX not loaded --
     * nothing to suspend". That silently skips the foreign-context suspend this
     * whole file exists to perform, and the symptom is a viewport that fails
     * make-current rather than an obvious crash. */
    pthread_mutex_lock(&g_glxProbeMu);
    if (g_glxProbed)
    {
        pthread_mutex_unlock(&g_glxProbeMu);
        return;
    }
    /* RTLD_NOLOAD: only bind if the host process ALREADY uses GLX. A process
     * that does not must not have libGLX pulled in as a side effect of lite.gl
     * rendering -- that would hand a headless box a dependency it never had. */
    void* h = dlopen("libGLX.so.0", RTLD_LAZY | RTLD_NOLOAD);
    if (!h)
    {
        h = dlopen("libGL.so.1", RTLD_LAZY | RTLD_NOLOAD);
    }
    if (h)
    {
        LITE_GL_LOAD_FUNCTION(g_glXGetCurrentContext, h, "glXGetCurrentContext");
        LITE_GL_LOAD_FUNCTION(g_glXGetCurrentDisplay, h, "glXGetCurrentDisplay");
        LITE_GL_LOAD_FUNCTION(g_glXGetCurrentDrawable, h, "glXGetCurrentDrawable");
        LITE_GL_LOAD_FUNCTION(g_glXMakeCurrent, h, "glXMakeCurrent");
    }
    /* Published last: everything a reader needs is stored by now. A process with
     * no GLX still marks itself probed so the dlopen is attempted only once. */
    g_glxProbed = 1;
    pthread_mutex_unlock(&g_glxProbeMu);
}

/* Why a suspend did not fire, for the make-current failure message. Callers
 * only ever print this when EGL has already failed, so it costs nothing on the
 * happy path and turns an opaque EGL_BAD_ACCESS into a first-line diagnosis. */
const char* liteGlEglHeadlessForeignState(void)
{
    liteGlGlxProbe();
    if (!g_glXGetCurrentContext || !g_glXMakeCurrent)
    {
        return "GLX not loaded in this process (nothing to suspend)";
    }
    if (g_tSavedGlxCtx)
    {
        return "a foreign GLX context IS suspended by us";
    }
    if (!g_glXGetCurrentContext())
    {
        return "GLX is loaded but no GLX context is current ON THIS THREAD "
               "(it may be current on another thread, which blocks EGL "
               "process-wide and cannot be released from here)";
    }
    return "a GLX context is current on this thread and was NOT suspended";
}

int liteGlEglHeadlessSuspendForeign(void)
{
    liteGlGlxProbe();
    if (!g_glXGetCurrentContext || !g_glXMakeCurrent)
    {
        return 0;
    }
    void* ctx = g_glXGetCurrentContext();
    if (!ctx)
    {
        return 0; /* nothing foreign current: no-op */
    }
    void* dpy = g_glXGetCurrentDisplay ? g_glXGetCurrentDisplay() : NULL;
    unsigned long draw = g_glXGetCurrentDrawable ? g_glXGetCurrentDrawable() : 0;
    if (!dpy)
    {
        return 0; /* cannot restore it -> do not take it */
    }
    if (!g_glXMakeCurrent(dpy, 0, NULL))
    {
        return 0;
    }
    g_tSavedGlxCtx = ctx;
    g_tSavedGlxDpy = dpy;
    g_tSavedGlxDraw = draw;
    liteGlLog(ISAACSIM_LITE_GL_LOG_VERBOSE, "egl_headless", "suspended foreign GLX context %p (drawable %lu)", ctx, draw);
    return 1;
}

/* ---- GLX-backed context (the fallback for a GLX-using process) -------------
 * A GLES 3.2 context created through GLX_ARB_create_context +
 * GLX_EXT_create_context_es2_profile is the SAME renderer lite.gl gets from EGL
 * (measured: "OpenGL ES 3.2 NVIDIA 595.71.05" from both), so the GLES shaders
 * compile unchanged -- this is a context-creation swap, not a GL-flavour
 * change. Unlike EGL it coexists with a host GLX context on another thread,
 * which is exactly the robot-ovui case: omni.ui's GLFW window holds GLX on the
 * UI thread while lite.gl renders on a backend thread. Verified on a worker thread
 * with omni.ui initialized on the main thread.
 *
 * lite.gl renders into its own FBOs and reads back from resolveFbo, never from
 * the default framebuffer, so the pbuffer here exists only to satisfy
 * glXMakeContextCurrent -- its size is irrelevant to output. */
#    define LITE_GL_GLX_RENDER_TYPE 0x8011
#    define LITE_GL_GLX_RGBA_BIT 0x0001
#    define LITE_GL_GLX_DRAWABLE_TYPE 0x8010
#    define LITE_GL_GLX_PBUFFER_BIT 0x0004
#    define LITE_GL_GLX_DOUBLEBUFFER 5
#    define LITE_GL_GLX_RED_SIZE 8
#    define LITE_GL_GLX_GREEN_SIZE 9
#    define LITE_GL_GLX_BLUE_SIZE 10
#    define LITE_GL_GLX_ALPHA_SIZE 11
#    define LITE_GL_GLX_DEPTH_SIZE 12
#    define LITE_GL_GLX_PBUFFER_WIDTH 0x8041
#    define LITE_GL_GLX_PBUFFER_HEIGHT 0x8042
#    define LITE_GL_GLX_CTX_MAJOR_ARB 0x2091
#    define LITE_GL_GLX_CTX_MINOR_ARB 0x2092
#    define LITE_GL_GLX_CTX_PROFILE_ARB 0x9126
#    define LITE_GL_GLX_CTX_ES_PROFILE 0x0004

typedef void* (*XOpenDisplayFn)(const char*);
typedef int (*XDefaultScreenFn)(void*);
typedef int (*XFreeFn)(void*);
typedef const char* (*GlxQueryExtFn)(void*, int);
typedef void* (*GlxGetProcFn)(const char*);
typedef void** (*GlxChooseFbconfigFn)(void*, int, const int*, int*);
typedef unsigned long (*GlxCreatePbufferFn)(void*, void*, const int*);
typedef void (*GlxDestroyPbufferFn)(void*, unsigned long);
typedef int (*GlxMakeContextCurrentFn)(void*, unsigned long, unsigned long, void*);
typedef void (*GlxDestroyContextFn)(void*, void*);
typedef void* (*GlxCreateCtxAttribsFn)(void*, void*, void*, int, const int*);

static int g_glxBeProbed = 0;
static int g_glxBeOk = 0;
static XOpenDisplayFn g_xOpenDisplay = NULL;
static XDefaultScreenFn g_xDefaultScreen = NULL;
static XFreeFn g_xFree = NULL;
static GlxQueryExtFn g_glXQueryExtensionsString = NULL;
static GlxGetProcFn g_glXGetProcAddress = NULL;
static GlxChooseFbconfigFn g_glXChooseFBConfig = NULL;
static GlxCreatePbufferFn g_glXCreatePbuffer = NULL;
static GlxDestroyPbufferFn g_glXDestroyPbuffer = NULL;
static GlxMakeContextCurrentFn g_glXMakeContextCurrent = NULL;
static GlxDestroyContextFn g_glXDestroyContext = NULL;
static GlxCreateCtxAttribsFn g_glXCreateContextAttribsARB = NULL;

static void liteGlGlxBackendProbe(void)
{
    /* Same publish-last discipline as liteGlGlxProbe(). Callers may reach
     * liteGlEglHeadlessCreate without the renderer's owned-context lock, so this
     * initializer provides its own serialization. */
    pthread_mutex_lock(&g_glxProbeMu);
    if (g_glxBeProbed)
    {
        pthread_mutex_unlock(&g_glxProbeMu);
        return;
    }
    /* RTLD_NOLOAD like liteGlGlxProbe(): this fallback only exists for processes that
     * ALREADY use GLX. A pure-EGL host must not gain an X11/GLX dependency. */
    void* gh = dlopen("libGLX.so.0", RTLD_LAZY | RTLD_NOLOAD);
    if (!gh)
    {
        gh = dlopen("libGL.so.1", RTLD_LAZY | RTLD_NOLOAD);
    }
    void* xh = dlopen("libX11.so.6", RTLD_LAZY | RTLD_NOLOAD);
    if (!gh || !xh)
    {
        g_glxBeProbed = 1;
        pthread_mutex_unlock(&g_glxProbeMu);
        return;
    }
    LITE_GL_LOAD_FUNCTION(g_xOpenDisplay, xh, "XOpenDisplay");
    LITE_GL_LOAD_FUNCTION(g_xDefaultScreen, xh, "XDefaultScreen");
    LITE_GL_LOAD_FUNCTION(g_xFree, xh, "XFree");
    LITE_GL_LOAD_FUNCTION(g_glXQueryExtensionsString, gh, "glXQueryExtensionsString");
    LITE_GL_LOAD_FUNCTION(g_glXGetProcAddress, gh, "glXGetProcAddress");
    LITE_GL_LOAD_FUNCTION(g_glXChooseFBConfig, gh, "glXChooseFBConfig");
    LITE_GL_LOAD_FUNCTION(g_glXCreatePbuffer, gh, "glXCreatePbuffer");
    LITE_GL_LOAD_FUNCTION(g_glXDestroyPbuffer, gh, "glXDestroyPbuffer");
    LITE_GL_LOAD_FUNCTION(g_glXMakeContextCurrent, gh, "glXMakeContextCurrent");
    LITE_GL_LOAD_FUNCTION(g_glXDestroyContext, gh, "glXDestroyContext");
    g_glxBeOk = g_xOpenDisplay && g_xDefaultScreen && g_glXQueryExtensionsString && g_glXGetProcAddress &&
                g_glXChooseFBConfig && g_glXCreatePbuffer && g_glXMakeContextCurrent;
    g_glxBeProbed = 1; /* published last, after g_glxBeOk is final */
    pthread_mutex_unlock(&g_glxProbeMu);
}

static int liteGlGlxBackendMakeCurrent(EglHeadless* ctx)
{
    if (!g_glXMakeContextCurrent)
    {
        return 0;
    }
    return g_glXMakeContextCurrent(ctx->glxDpy, ctx->glxPbuf, ctx->glxPbuf, ctx->glxCtx) ? 1 : 0;
}

/* Returns a filled-in GLX-backed context, or NULL (leaving `ctx` untouched). */
static int liteGlGlxBackendInit(EglHeadless* ctx, int width, int height)
{
    liteGlGlxBackendProbe();
    if (!g_glxBeOk)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_VERBOSE, "glx_headless",
                  "GLX fallback unavailable (libGLX/libX11 not already loaded)");
        return 0;
    }
    void* dpy = g_xOpenDisplay(NULL);
    if (!dpy)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless", "XOpenDisplay failed (no DISPLAY?)");
        return 0;
    }
    const int screen = g_xDefaultScreen(dpy);
    const char* exts = g_glXQueryExtensionsString(dpy, screen);
    if (!exts || !strstr(exts, "GLX_ARB_create_context") || !strstr(exts, "GLX_EXT_create_context_es2_profile"))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless",
                  "driver lacks GLX_ARB_create_context + "
                  "GLX_EXT_create_context_es2_profile; cannot make a GLES context");
        return 0;
    }
    if (!g_glXCreateContextAttribsARB)
    {
        void* createContextAttribs = g_glXGetProcAddress("glXCreateContextAttribsARB");
        _Static_assert(sizeof(g_glXCreateContextAttribsARB) == sizeof(createContextAttribs),
                       "Function and data pointers must have equal size");
        memcpy(&g_glXCreateContextAttribsARB, &createContextAttribs, sizeof(g_glXCreateContextAttribsARB));
    }
    if (!g_glXCreateContextAttribsARB)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless", "glXCreateContextAttribsARB missing");
        return 0;
    }
    const int cfgAttribs[] = { LITE_GL_GLX_RENDER_TYPE,
                               LITE_GL_GLX_RGBA_BIT,
                               LITE_GL_GLX_DRAWABLE_TYPE,
                               LITE_GL_GLX_PBUFFER_BIT,
                               LITE_GL_GLX_RED_SIZE,
                               8,
                               LITE_GL_GLX_GREEN_SIZE,
                               8,
                               LITE_GL_GLX_BLUE_SIZE,
                               8,
                               LITE_GL_GLX_ALPHA_SIZE,
                               8,
                               LITE_GL_GLX_DEPTH_SIZE,
                               24,
                               LITE_GL_GLX_DOUBLEBUFFER,
                               0,
                               0 };
    int nconfigs = 0;
    void** cfgs = g_glXChooseFBConfig(dpy, screen, cfgAttribs, &nconfigs);
    if (!cfgs || nconfigs <= 0)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless", "glXChooseFBConfig found no pbuffer config");
        return 0;
    }
    void* cfg = cfgs[0];
    if (g_xFree)
    {
        g_xFree(cfgs);
    }

    const int w = width > 0 ? width : 256, h = height > 0 ? height : 256;
    const int pbAttribs[] = { LITE_GL_GLX_PBUFFER_WIDTH, w, LITE_GL_GLX_PBUFFER_HEIGHT, h, 0 };
    unsigned long pbuf = g_glXCreatePbuffer(dpy, cfg, pbAttribs);
    if (!pbuf)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless", "glXCreatePbuffer failed");
        return 0;
    }
    /* 3.2 then 3.1, mirroring the EGL path's fallback. */
    void* gctx = NULL;
    for (int minor = 2; minor >= 1 && !gctx; --minor)
    {
        const int ctxAttribs[] = {
            LITE_GL_GLX_CTX_MAJOR_ARB,  3, LITE_GL_GLX_CTX_MINOR_ARB, minor, LITE_GL_GLX_CTX_PROFILE_ARB,
            LITE_GL_GLX_CTX_ES_PROFILE, 0
        };
        gctx = g_glXCreateContextAttribsARB(dpy, cfg, NULL, 1, ctxAttribs);
    }
    if (!gctx)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless", "glXCreateContextAttribsARB(GLES 3.2/3.1) failed");
        if (g_glXDestroyPbuffer)
        {
            g_glXDestroyPbuffer(dpy, pbuf);
        }
        return 0;
    }
    ctx->backend = ISAACSIM_LITE_GL_CTX_GLX;
    ctx->glxDpy = dpy;
    ctx->glxCfg = cfg;
    ctx->glxPbuf = pbuf;
    ctx->glxCtx = gctx;
    ctx->width = w;
    ctx->height = h;
    if (!liteGlGlxBackendMakeCurrent(ctx))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "glx_headless", "glXMakeContextCurrent failed");
        g_glXDestroyContext(dpy, gctx);
        if (g_glXDestroyPbuffer)
        {
            g_glXDestroyPbuffer(dpy, pbuf);
        }
        ctx->backend = ISAACSIM_LITE_GL_CTX_EGL;
        return 0;
    }
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "glx_headless",
              "GLES context via GLX created (%dx%d) -- EGL is unusable in this "
              "process because it already holds a GLX context",
              w, h);
    return 1;
}

void liteGlEglHeadlessRestoreForeign(void)
{
    if (!g_tSavedGlxCtx)
    {
        return;
    }
    /* Drop our EGL context first: leaving both bound lets glvnd dispatch a
     * later GL call to whichever it thinks is current, which is exactly the
     * ambiguity this pairing exists to remove. */
    EGLDisplay cur = eglGetCurrentDisplay();
    if (cur != EGL_NO_DISPLAY)
    {
        eglMakeCurrent(cur, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
    }
    if (!g_glXMakeCurrent(g_tSavedGlxDpy, g_tSavedGlxDraw, g_tSavedGlxCtx))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "failed to restore foreign GLX context %p", g_tSavedGlxCtx);
    }
    g_tSavedGlxCtx = NULL;
    g_tSavedGlxDpy = NULL;
    g_tSavedGlxDraw = 0;
}
#else
int liteGlEglHeadlessSuspendForeign(void)
{
    return 0;
}
void liteGlEglHeadlessRestoreForeign(void)
{
}
const char* liteGlEglHeadlessForeignState(void)
{
    return "GLX suspend is Linux-only";
}
/* No GLX off Linux: the EGL/ANGLE (Windows) and CGL (macOS) paths have no such
 * coexistence problem, so the fallback is compiled out entirely. */
static int liteGlGlxBackendInit(EglHeadless* c, int w, int h)
{
    (void)c;
    (void)w;
    (void)h;
    return 0;
}
static int liteGlGlxBackendMakeCurrent(EglHeadless* c)
{
    (void)c;
    return 0;
}
#endif


/* Linux EGL device displays are process resources shared with OVRTX and other
 * clients. A lite.gl reference count cannot establish exclusive ownership:
 * eglTerminate would invalidate their contexts too. lite.gl never terminates
 * those displays, while destroying every owned context, surface and image
 * normally, but another client can: NVIDIA's GLX library initializes and
 * terminates the per-device display while the RTX renderer runs. Creation
 * initializes the shared display again. A context that was current when the
 * display was terminated survives; one that was not is lost, and on NVIDIA a
 * newer context or surface can reuse its handles (see g_liveContexts).
 * Retain the existing ANGLE lifetime on Windows. lite.gl serializes complete
 * owned-context create/destroy operations here. */
static EGLDisplay g_sharedDisplay = EGL_NO_DISPLAY;
#if !defined(__linux__)
static unsigned int g_sharedDisplayReferences = 0;
#endif
/* Contexts that reuse the shared display skip device selection, so they inherit its tier. */
static int g_sharedDisplaySoftware = 0;

#if defined(__linux__)
/* EGL contexts this library holds. A terminated display destroys the contexts
 * that were not current, and NVIDIA's driver then hands their handle values to
 * new contexts and surfaces, so destroying the lost context would destroy the
 * new one. liteGlEglHeadlessCreate and liteGlEglHeadlessResize mark the holder of a
 * handle they reuse lost. Reuse by another EGL client of the display is not
 * detected: a context that was not current when the display was terminated can
 * then name that client's object. The renderer keeps each context current on
 * its own worker thread, so its contexts survive termination. */
static pthread_mutex_t g_liveContextsMu = PTHREAD_MUTEX_INITIALIZER;
static EglHeadless* g_liveContexts = NULL;

/* Mark every other live context whose context or surface handle on @p owner's
 * display is @p context or @p surface lost: EGL just gave that handle to @p owner. */
static void markReusedHandlesLost(const EglHeadless* owner, EGLContext context, EGLSurface surface)
{
    int lostCount = 0;
    pthread_mutex_lock(&g_liveContextsMu);
    for (EglHeadless* other = g_liveContexts; other; other = other->nextLive)
    {
        if (other != owner && !other->lost && other->display == owner->display &&
            (other->context == context || other->surface == surface))
        {
            other->lost = 1;
            ++lostCount;
        }
    }
    pthread_mutex_unlock(&g_liveContextsMu);
    /* Log after unlocking: the log hook can call into the host. */
    if (lostCount > 0)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "egl_headless",
                  "%d context(s) lost when another EGL client terminated their display can no longer be used", lostCount);
    }
}

static void trackContext(EglHeadless* ctx)
{
    markReusedHandlesLost(ctx, ctx->context, ctx->surface);
    pthread_mutex_lock(&g_liveContextsMu);
    ctx->nextLive = g_liveContexts;
    g_liveContexts = ctx;
    pthread_mutex_unlock(&g_liveContextsMu);
}

static void untrackContext(EglHeadless* ctx)
{
    pthread_mutex_lock(&g_liveContextsMu);
    for (EglHeadless** link = &g_liveContexts; *link; link = &(*link)->nextLive)
    {
        if (*link == ctx)
        {
            *link = ctx->nextLive;
            break;
        }
    }
    pthread_mutex_unlock(&g_liveContextsMu);
}

static int contextLost(const EglHeadless* ctx)
{
    pthread_mutex_lock(&g_liveContextsMu);
    const int lost = ctx->lost;
    pthread_mutex_unlock(&g_liveContextsMu);
    return lost;
}

static void setSurface(EglHeadless* ctx, EGLSurface surface)
{
    pthread_mutex_lock(&g_liveContextsMu);
    ctx->surface = surface;
    pthread_mutex_unlock(&g_liveContextsMu);
}
#else
/* lite.gl terminates the ANGLE display only after its last context is destroyed;
 * termination by another ANGLE client in the process is not handled. */
static void markReusedHandlesLost(const EglHeadless* owner, EGLContext context, EGLSurface surface)
{
    (void)owner;
    (void)context;
    (void)surface;
}
static void trackContext(EglHeadless* ctx)
{
    (void)ctx;
}
static void untrackContext(EglHeadless* ctx)
{
    (void)ctx;
}
static int contextLost(const EglHeadless* ctx)
{
    (void)ctx;
    return 0;
}
static void setSurface(EglHeadless* ctx, EGLSurface surface)
{
    ctx->surface = surface;
}
#endif

static void retainDisplay(EGLDisplay display, int software)
{
    if (g_sharedDisplay == EGL_NO_DISPLAY)
    {
        g_sharedDisplay = display;
        g_sharedDisplaySoftware = software;
    }
#if !defined(__linux__)
    ++g_sharedDisplayReferences;
#endif
}

static void releaseDisplayOwnership(EGLDisplay display)
{
#if defined(__linux__)
    /* Even a probe may receive a display already used by another client. All initialized probe
     * displays remain alive until process exit, retaining driver state on each probed GPU. */
    (void)display;
#else
    if (display == g_sharedDisplay && g_sharedDisplayReferences > 0)
    {
        --g_sharedDisplayReferences;
        if (g_sharedDisplayReferences > 0)
        {
            return;
        }
    }
    eglTerminate(display);
    if (display == g_sharedDisplay)
    {
        g_sharedDisplay = EGL_NO_DISPLAY;
        g_sharedDisplaySoftware = 0;
    }
#endif
}

EglHeadless* liteGlEglHeadlessCreate(int width, int height)
{
    EglHeadless* ctx = (EglHeadless*)calloc(1, sizeof(EglHeadless));
    if (!ctx)
    {
        return NULL;
    }
    ctx->width = width;
    ctx->height = height;
    int displayInitialized = 0;
    int displayRetained = 0;
    EGLint initializedMajor = 0;
    EGLint initializedMinor = 0;

    if (g_sharedDisplay != EGL_NO_DISPLAY)
    {
        /* EGL gives every client in the process the same per-device display, and another client can
         * terminate it: NVIDIA's GLX library initializes and terminates it while the RTX renderer runs.
         * eglInitialize leaves an initialized display unchanged and initializes a terminated one again. */
        if (!eglInitialize(g_sharedDisplay, &initializedMajor, &initializedMinor))
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "eglInitialize of the shared display failed (0x%x)",
                      eglGetError());
            free(ctx);
            return NULL;
        }
        ctx->display = g_sharedDisplay;
        displayInitialized = 1;
        ctx->softwareRendering = g_sharedDisplaySoftware;
        retainDisplay(ctx->display, ctx->softwareRendering);
        displayRetained = 1;
    }

    if (!displayInitialized)
    {
#ifdef _WIN32
        /* Windows has no native EGL/GLES; ANGLE (libEGL.dll/libGLESv2.dll) provides it.
         * ANGLE builds ship different backends -- vcpkg's is D3D, Chrome/Edge's may be
         * Vulkan -- and requesting one the build lacks fails getPlatformDisplay with
         * EGL_BAD_ATTRIBUTE (0x3004). ANGLE has no device-enumeration / EGL_PLATFORM_
         * DEVICE_EXT path, so select the display via platform attributes, and try
         * candidates in preference order, keeping the first that both yields a display
         * and eglInitializes.
         *
         * The order is HARDWARE-FIRST, THEN SOFTWARE, and both halves are load-bearing:
         * the editors ship to arbitrary machines, so a host with an NVIDIA GPU and a
         * Vulkan ICD must get the fast path (GLES 3.1 + EXT_tessellation_shader +
         * EXT_geometry_shader), and a host with no discrete GPU, no Vulkan runtime, or
         * no GPU at all -- a VM, an RDP session, a stock laptop with only a basic
         * display adapter -- must still open the viewport instead of failing to create
         * a context. Selection is entirely at runtime; there is deliberately no env var
         * for it, because an end user cannot be expected to know one.
         *
         * The software tiers, in order -- and the order is by FEATURE LEVEL, not by
         * speed, because a faster backend that cannot compile the shaders renders
         * nothing at all:
         *   Vulkan SwiftShader   SwiftShader is a complete software Vulkan ICD, so
         *                        ANGLE gives it the same GLES 3.1 + EXT_tessellation
         *                        _shader/EXT_geometry_shader it gives a real Vulkan
         *                        driver. The shaders are built at "#version 310 es"
         *                        with those extensions REQUIRED (shaders_gles.h,
         *                        LITE_GL_GLES31_EXT), so this tier runs the full
         *                        pipeline unmodified -- just slowly. It ships with
         *                        the ANGLE distribution as vk_swiftshader.dll +
         *                        vk_swiftshader_icd.json, both staged beside lite.gl.
         *   D3D11 WARP           Microsoft's software D3D11 rasteriser: in every
         *                        Windows 10+ install, no driver and no GPU needed,
         *                        and faster than SwiftShader. But ANGLE's D3D11
         *                        backend tops out at a GLES 3.0 context on it
         *                        (measured on this box: "Microsoft Basic Render
         *                        Driver ... Direct3D11 vs_5_0 ps_5_0" -> GL_VERSION
         *                        "OpenGL ES 3.0"), where "#version 310 es" is
         *                        rejected and gpuCreateMaterialPipeline fails.
         *                        Kept as the last resort so a host that somehow has
         *                        no working Vulkan loader at all still gets a
         *                        context, but it is BELOW SwiftShader deliberately.
         * A DEVICE_TYPE the ANGLE build does not implement simply fails
         * getPlatformDisplay with EGL_BAD_ATTRIBUTE and costs one loop iteration, so
         * listing a tier that is absent is harmless.
         *
         * ctx->softwareRendering records which half won, so callers can report the
         * tier and scale their own expectations (see liteGlEglHeadlessIsSoftware). */
        {
            PFNEGLGETPLATFORMDISPLAYEXTPROC getPlatformDisplay =
                (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
            if (!getPlatformDisplay)
            {
                liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "ANGLE eglGetPlatformDisplayEXT unavailable");
                free(ctx);
                return NULL;
            }
            static const struct
            {
                EGLint type;
                EGLint deviceType;
                const char* name;
                int software;
            } s_kAngleBackends[] = {
                { EGL_PLATFORM_ANGLE_TYPE_VULKAN_ANGLE, EGL_PLATFORM_ANGLE_DEVICE_TYPE_HARDWARE_ANGLE, "Vulkan", 0 },
                { EGL_PLATFORM_ANGLE_TYPE_D3D11_ANGLE, EGL_PLATFORM_ANGLE_DEVICE_TYPE_HARDWARE_ANGLE, "D3D11", 0 },
                { EGL_PLATFORM_ANGLE_TYPE_D3D9_ANGLE, EGL_PLATFORM_ANGLE_DEVICE_TYPE_HARDWARE_ANGLE, "D3D9", 0 },
                { EGL_PLATFORM_ANGLE_TYPE_VULKAN_ANGLE, EGL_PLATFORM_ANGLE_DEVICE_TYPE_SWIFTSHADER_ANGLE,
                  "Vulkan-SwiftShader", 1 },
                { EGL_PLATFORM_ANGLE_TYPE_D3D11_ANGLE, EGL_PLATFORM_ANGLE_DEVICE_TYPE_D3D_WARP_ANGLE, "D3D11-WARP", 1 },
            };
            const int backendCount = (int)(sizeof(s_kAngleBackends) / sizeof(s_kAngleBackends[0]));
            EGLint lastError = EGL_SUCCESS;
            /* QA-ONLY: skip the hardware tiers (see forceSoftwareRequested). A
             * fallback nobody can run is a fallback that silently rots: without a
             * way to force the lower tier on a GPU host, "runs everywhere" would
             * never actually be tested. */
            const int wantSoftwareOnly = forceSoftwareRequested("backends");
            for (int bi = 0; bi < backendCount; ++bi)
            {
                if (wantSoftwareOnly && !s_kAngleBackends[bi].software)
                {
                    continue;
                }
                EGLint displayAttributes[] = { EGL_PLATFORM_ANGLE_TYPE_ANGLE, s_kAngleBackends[bi].type,
                                               EGL_PLATFORM_ANGLE_DEVICE_TYPE_ANGLE, s_kAngleBackends[bi].deviceType,
                                               EGL_NONE };
                EGLDisplay d = getPlatformDisplay(EGL_PLATFORM_ANGLE_ANGLE, EGL_DEFAULT_DISPLAY, displayAttributes);
                if (d == EGL_NO_DISPLAY)
                {
                    lastError = eglGetError();
                    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless",
                              "ANGLE %s getPlatformDisplay unavailable (0x%x)", s_kAngleBackends[bi].name, lastError);
                    continue;
                }
                EGLint maj = 0, min = 0;
                if (eglInitialize(d, &maj, &min))
                {
                    ctx->display = d;
                    ctx->softwareRendering = s_kAngleBackends[bi].software;
                    displayInitialized = 1;
                    initializedMajor = maj;
                    initializedMinor = min;
                    /* test_publications.py and test_mesh_batching.py match "SOFTWARE rendering" to detect this. */
                    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "ANGLE %s backend selected (EGL %d.%d)%s",
                              s_kAngleBackends[bi].name, maj, min,
                              s_kAngleBackends[bi].software ? " -- SOFTWARE rendering: no GPU/Vulkan found, expect"
                                                              " reduced performance" :
                                                              "");
                    break;
                }
                lastError = eglGetError();
                liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "ANGLE %s eglInitialize failed (0x%x)",
                          s_kAngleBackends[bi].name, lastError);
                releaseDisplayOwnership(d);
            }
            if (!displayInitialized)
            {
                liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless",
                          "no usable ANGLE backend (tried hardware Vulkan/D3D11/D3D9 then "
                          "software D3D11-WARP/SwiftShader); last EGL error 0x%x",
                          lastError);
                free(ctx);
                return NULL;
            }
        }
#else
        /* Check client extensions for device enumeration */
        const char* clientExts = eglQueryString(EGL_NO_DISPLAY, EGL_EXTENSIONS);
        if (!clientExts || !strstr(clientExts, "EGL_EXT_device_enumeration") ||
            !strstr(clientExts, "EGL_EXT_platform_device"))
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "required EGL extensions not available");
            free(ctx);
            return NULL;
        }

        /* Load extension functions */
        PFNEGLQUERYDEVICESEXTPROC eglQueryDevicesEXT = (PFNEGLQUERYDEVICESEXTPROC)eglGetProcAddress("eglQueryDevicesEXT");
        PFNEGLGETPLATFORMDISPLAYEXTPROC eglGetPlatformDisplayEXT =
            (PFNEGLGETPLATFORMDISPLAYEXTPROC)eglGetProcAddress("eglGetPlatformDisplayEXT");
        PFNEGLQUERYDEVICESTRINGEXTPROC eglQueryDeviceStringEXT =
            (PFNEGLQUERYDEVICESTRINGEXTPROC)eglGetProcAddress("eglQueryDeviceStringEXT");

        if (!eglQueryDevicesEXT || !eglGetPlatformDisplayEXT)
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "failed to load EGL extension functions");
            free(ctx);
            return NULL;
        }

        /* Enumerate EGL devices */
        EGLDeviceEXT devices[16];
        EGLint numDevices = 0;
        if (!eglQueryDevicesEXT(16, devices, &numDevices) || numDevices == 0)
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "no EGL devices found");
            free(ctx);
            return NULL;
        }

        liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "found %d EGL device(s)", numDevices);

        /* Preference: an NVIDIA device, then any other hardware device, then
         * Mesa's EGL_MESA_device_software (llvmpipe). Mesa lists its software
         * device first, so taking the first non-NVIDIA device would put a CPU
         * rasteriser ahead of an Intel/AMD GPU. A host with no usable GPU -- no
         * driver, or device nodes hidden from a container -- still enumerates the
         * software device, which runs the full GLES 3.2 pipeline on the CPU.
         * ISAACSIM_LITE_GL_FORCE_SOFTWARE skips the hardware devices (see forceSoftwareRequested). */
        const int wantSoftwareOnly = forceSoftwareRequested("devices");
        EGLDeviceEXT nvidiaDevice = EGL_NO_DEVICE_EXT;
        EGLDeviceEXT hardwareDevice = EGL_NO_DEVICE_EXT;
        EGLDeviceEXT softwareFallback = EGL_NO_DEVICE_EXT;

        for (EGLint i = 0; i < numDevices; i++)
        {
            const char* exts = eglQueryDeviceStringEXT ? eglQueryDeviceStringEXT(devices[i], EGL_EXTENSIONS) : NULL;
            liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "device %d extensions: %s", i, exts ? exts : "(none)");
            const int softwareDevice = (exts && strstr(exts, "EGL_MESA_device_software")) ? 1 : 0;
            if (wantSoftwareOnly && !softwareDevice)
            {
                continue;
            }

            /* Try to get a display from this device to check the renderer */
            EGLDisplay testDpy = eglGetPlatformDisplayEXT(EGL_PLATFORM_DEVICE_EXT, devices[i], NULL);
            if (testDpy != EGL_NO_DISPLAY)
            {
                EGLint major, minor;
                if (eglInitialize(testDpy, &major, &minor))
                {
                    /* Bind OpenGL ES API before querying configs */
                    eglBindAPI(EGL_OPENGL_ES_API);

                    /* Check if this device supports GLES rendering */
                    EGLint configAttribs[] = { EGL_SURFACE_TYPE,
                                               EGL_PBUFFER_BIT,
                                               EGL_RENDERABLE_TYPE,
                                               EGL_OPENGL_ES3_BIT,
                                               EGL_RED_SIZE,
                                               8,
                                               EGL_GREEN_SIZE,
                                               8,
                                               EGL_BLUE_SIZE,
                                               8,
                                               EGL_ALPHA_SIZE,
                                               8,
                                               EGL_DEPTH_SIZE,
                                               24,
                                               EGL_NONE };

                    EGLConfig config;
                    EGLint numConfigs;
                    if (eglChooseConfig(testDpy, configAttribs, &config, 1, &numConfigs) && numConfigs > 0)
                    {
                        const char* vendor = eglQueryString(testDpy, EGL_VENDOR);
                        liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "device %d vendor: %s", i,
                                  vendor ? vendor : "(unknown)");

                        if (vendor && strstr(vendor, "NVIDIA"))
                        {
                            nvidiaDevice = devices[i];
                            /* Keep the selected display initialized. Calling
                             * eglTerminate here invalidates contexts owned by an
                             * existing EglHeadless using the same per-device
                             * EGLDisplay on NVIDIA's implementation. */
                            ctx->display = testDpy;
                            displayInitialized = 1;
                            initializedMajor = major;
                            initializedMinor = minor;
                            break;
                        }
                        if (softwareDevice && softwareFallback == EGL_NO_DEVICE_EXT)
                        {
                            softwareFallback = devices[i];
                        }
                        else if (!softwareDevice && hardwareDevice == EGL_NO_DEVICE_EXT)
                        {
                            hardwareDevice = devices[i];
                        }
                    }
                    releaseDisplayOwnership(testDpy);
                }
            }
        }

        EGLDeviceEXT chosen = (nvidiaDevice != EGL_NO_DEVICE_EXT)   ? nvidiaDevice :
                              (hardwareDevice != EGL_NO_DEVICE_EXT) ? hardwareDevice :
                                                                      softwareFallback;
        if (chosen == EGL_NO_DEVICE_EXT)
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless",
                      wantSoftwareOnly ?
                          "no Mesa software EGL device found (ISAACSIM_LITE_GL_FORCE_SOFTWARE is set; is libegl-mesa0 "
                          "installed?)" :
                          "no suitable EGL device found");
            free(ctx);
            return NULL;
        }
        if (chosen == softwareFallback)
        {
            ctx->softwareRendering = 1;
            /* test_publications.py and test_mesh_batching.py match "SOFTWARE rendering" to detect this. */
            liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless",
                      "Mesa software device selected -- SOFTWARE rendering: %s",
                      wantSoftwareOnly ? "forced by ISAACSIM_LITE_GL_FORCE_SOFTWARE" :
                                         "no usable hardware EGL device, expect reduced performance");
        }

        /* Create display from chosen device */
        if (!displayInitialized)
        {
            ctx->display = eglGetPlatformDisplayEXT(EGL_PLATFORM_DEVICE_EXT, chosen, NULL);
        }
        if (ctx->display == EGL_NO_DISPLAY)
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "eglGetPlatformDisplay failed");
            free(ctx);
            return NULL;
        }
#endif /* !_WIN32 */
    }

    EGLint major = initializedMajor;
    EGLint minor = initializedMinor;
    if (!displayInitialized)
    {
        if (!eglInitialize(ctx->display, &major, &minor))
        {
            liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "eglInitialize failed (0x%x)", eglGetError());
            free(ctx);
            return NULL;
        }
    }
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "EGL %d.%d initialized", major, minor);

    eglBindAPI(EGL_OPENGL_ES_API);

    /* Choose config — request 4x MSAA for smoother curve silhouettes.
     * If the driver can't satisfy the multisample request we fall back
     * to a 1-sample config below. */
    EGLint msaaAttribs[] = { EGL_SURFACE_TYPE,
                             EGL_PBUFFER_BIT,
                             EGL_RENDERABLE_TYPE,
                             EGL_OPENGL_ES3_BIT,
                             EGL_RED_SIZE,
                             8,
                             EGL_GREEN_SIZE,
                             8,
                             EGL_BLUE_SIZE,
                             8,
                             EGL_ALPHA_SIZE,
                             8,
                             EGL_DEPTH_SIZE,
                             24,
                             EGL_SAMPLE_BUFFERS,
                             1,
                             EGL_SAMPLES,
                             4,
                             EGL_NONE };
    EGLint plainAttribs[] = { EGL_SURFACE_TYPE,
                              EGL_PBUFFER_BIT,
                              EGL_RENDERABLE_TYPE,
                              EGL_OPENGL_ES3_BIT,
                              EGL_RED_SIZE,
                              8,
                              EGL_GREEN_SIZE,
                              8,
                              EGL_BLUE_SIZE,
                              8,
                              EGL_ALPHA_SIZE,
                              8,
                              EGL_DEPTH_SIZE,
                              24,
                              EGL_NONE };

    EGLConfig config;
    EGLint numConfigs = 0;
    /* Don't ask a software rasteriser for 4x MSAA. It will happily provide it,
     * and then shade every pixel four times on the CPU -- measured on this box
     * with SwiftShader, that is most of a ~10 s frame. Smooth silhouettes are
     * exactly the sort of quality the reduced tier is supposed to trade away to
     * stay usable, so the software path takes the 1-sample config directly
     * rather than falling back to it only when MSAA is unavailable. */
    if (!ctx->softwareRendering && eglChooseConfig(ctx->display, msaaAttribs, &config, 1, &numConfigs) && numConfigs > 0)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "4x MSAA enabled");
    }
    else if (!eglChooseConfig(ctx->display, plainAttribs, &config, 1, &numConfigs) || numConfigs == 0)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "eglChooseConfig failed");
        releaseDisplayOwnership(ctx->display);
        free(ctx);
        return NULL;
    }

    ctx->config = config;

    /* Create pbuffer surface */
    EGLint pbufAttribs[] = { EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE };
    ctx->surface = eglCreatePbufferSurface(ctx->display, config, pbufAttribs);
    if (ctx->surface == EGL_NO_SURFACE)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "eglCreatePbufferSurface failed (0x%x)", eglGetError());
        releaseDisplayOwnership(ctx->display);
        free(ctx);
        return NULL;
    }

    /* Create an OpenGL ES 3.2 context (tessellation + geometry shaders are core in
     * 3.2, required by the curve tube renderer). Some backends -- notably ANGLE's
     * Vulkan backend on Windows -- cap at GLES 3.1 but expose those capabilities as
     * the EXT_tessellation_shader / EXT_geometry_shader extensions, so fall back to
     * a 3.1 context there (the shaders are compiled to match under LITE_GL_GLES31_EXT).
     *
     * 3.0 is the last rung, and it is what makes the software tier reachable:
     * ANGLE's D3D11 backend on WARP advertises no ES 3.1, so a 3.2/3.1-only
     * ladder ends at eglCreateContext -> EGL_BAD_MATCH (0x3009) and the editor
     * cannot open at all on a GPU-less host. A 3.0 context loses compute
     * shaders and the tessellation/geometry path the curve tube renderer uses;
     * that is the "reduced feature set" the tier is for, and it beats no
     * viewport. The achieved version is logged and kept on the context so
     * callers can branch on it rather than rediscover it from GL_VERSION. */
    static const struct
    {
        EGLint major, minor;
    } s_kGlesLadder[] = {
        { 3, 2 },
        { 3, 1 },
        { 3, 0 },
    };
    for (size_t li = 0; li < sizeof(s_kGlesLadder) / sizeof(s_kGlesLadder[0]); ++li)
    {
        EGLint ctxAttribs[] = { EGL_CONTEXT_MAJOR_VERSION, s_kGlesLadder[li].major, EGL_CONTEXT_MINOR_VERSION,
                                s_kGlesLadder[li].minor, EGL_NONE };
        ctx->context = eglCreateContext(ctx->display, config, EGL_NO_CONTEXT, ctxAttribs);
        if (ctx->context != EGL_NO_CONTEXT)
        {
            ctx->glesMajor = s_kGlesLadder[li].major;
            ctx->glesMinor = s_kGlesLadder[li].minor;
            liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "GLES %d.%d context created%s",
                      s_kGlesLadder[li].major, s_kGlesLadder[li].minor,
                      s_kGlesLadder[li].minor < 1 ? " -- no compute/tessellation/geometry (reduced feature set)" : "");
            break;
        }
    }
    if (ctx->context == EGL_NO_CONTEXT)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "eglCreateContext failed for GLES 3.2/3.1/3.0 (0x%x)",
                  eglGetError());
        eglDestroySurface(ctx->display, ctx->surface);
        releaseDisplayOwnership(ctx->display);
        free(ctx);
        return NULL;
    }

    /* If some other library (e.g. omni.ui's GLFW) already has a GL context
     * current, eglMakeCurrent below fails with EGL_BAD_ACCESS. eglReleaseThread
     * covers the case where that context is an EGL one; a GLX one needs
     * liteGlEglHeadlessSuspendForeign (see egl_headless.h -- omni.ui's is GLX, and
     * eglReleaseThread alone provably could not help it). The caller pairs the
     * suspend with liteGlEglHeadlessRestoreForeign once it is done rendering. */
    eglReleaseThread();
    (void)liteGlEglHeadlessSuspendForeign();
    eglBindAPI(EGL_OPENGL_ES_API);

    liteGlLog(ISAACSIM_LITE_GL_LOG_VERBOSE, "egl_headless", "pre-makeCurrent: display=%p surface=%p context=%p api=0x%x",
              (void*)ctx->display, (void*)ctx->surface, (void*)ctx->context, (unsigned)eglQueryAPI());

    /* Make current */
    EGLBoolean mcOk = eglMakeCurrent(ctx->display, ctx->surface, ctx->surface, ctx->context);
    EGLint mcErr = eglGetError();
    if (!mcOk)
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless",
                  "eglMakeCurrent failed (rv=%d, err=0x%x); foreign-GL state: %s", (int)mcOk, (unsigned)mcErr,
                  liteGlEglHeadlessForeignState());
        eglDestroyContext(ctx->display, ctx->context);
        eglDestroySurface(ctx->display, ctx->surface);
        releaseDisplayOwnership(ctx->display);
        /* EGL is unusable in this process. That is not fatal: a GLES context
         * obtained through GLX is the same renderer and DOES coexist with the
         * host's GLX context (see liteGlGlxBackendInit). Reuse the same allocation
         * so the caller still gets one opaque handle. */
        memset(ctx, 0, sizeof(*ctx));
        ctx->width = width;
        ctx->height = height;
        if (liteGlGlxBackendInit(ctx, width, height))
        {
            return ctx;
        }
        free(ctx);
        return NULL;
    }

    if (!displayRetained)
    {
        retainDisplay(ctx->display, ctx->softwareRendering);
    }
    trackContext(ctx);
    liteGlLog(ISAACSIM_LITE_GL_LOG_INFO, "egl_headless", "context created (%dx%d)", width, height);
    return ctx;
}

void liteGlEglHeadlessDestroy(EglHeadless* ctx)
{
    if (!ctx)
    {
        return;
    }
    if (ctx->backend == ISAACSIM_LITE_GL_CTX_GLX)
    {
#if defined(__linux__)
        if (g_glXMakeContextCurrent)
        {
            g_glXMakeContextCurrent(ctx->glxDpy, 0, 0, NULL);
        }
        if (g_glXDestroyContext && ctx->glxCtx)
        {
            g_glXDestroyContext(ctx->glxDpy, ctx->glxCtx);
        }
        if (g_glXDestroyPbuffer && ctx->glxPbuf)
        {
            g_glXDestroyPbuffer(ctx->glxDpy, ctx->glxPbuf);
        }
        /* The Display* is NOT closed: the host (omni.ui/GLFW) owns X connections
         * in this process, and XCloseDisplay on a connection we opened while
         * theirs is live has been a reliable way to take Xlib down with us. One
         * leaked connection per renderer teardown is the cheaper trade. */
#endif
        free(ctx);
        return;
    }
    untrackContext(ctx);
    if (!ctx->lost)
    {
        eglMakeCurrent(ctx->display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        eglDestroyContext(ctx->display, ctx->context);
        eglDestroySurface(ctx->display, ctx->surface);
    }
    releaseDisplayOwnership(ctx->display);
    free(ctx);
}

int liteGlEglHeadlessIsSoftware(const EglHeadless* ctx)
{
    return ctx ? ctx->softwareRendering : 0;
}

int liteGlEglHeadlessMakeCurrent(EglHeadless* ctx)
{
    if (!ctx)
    {
        return 0;
    }
    /* A GLX-backed context must NOT suspend GLX -- GLX is what it runs on. */
    if (ctx->backend == ISAACSIM_LITE_GL_CTX_GLX)
    {
        return liteGlGlxBackendMakeCurrent(ctx);
    }
    /* Same reason as in create: a foreign GLX context current anywhere in the
     * process makes this call fail with EGL_BAD_ACCESS. No-op unless one is. */
    if (contextLost(ctx))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "egl_headless",
                  "make_current of a context lost when another EGL client terminated its display");
        return 0;
    }
    (void)liteGlEglHeadlessSuspendForeign();
    if (!eglMakeCurrent(ctx->display, ctx->surface, ctx->surface, ctx->context))
    {
        EGLint err = eglGetError();
        /* EGL_NOT_INITIALIZED (0x3001) on NVIDIA means another EGL client terminated the shared display while
         * this context was not current, which loses the context (see g_sharedDisplay); Mesa reports that case
         * as EGL_BAD_DISPLAY. liteGlDestroyRenderer then skips GL cleanup, so it is a warning, and while
         * rendering it explains why the frame fails. */
        liteGlLog(err == EGL_NOT_INITIALIZED ? ISAACSIM_LITE_GL_LOG_WARN : ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless",
                  "make_current failed (0x%x); foreign-GL state: %s", err, liteGlEglHeadlessForeignState());
        return 0;
    }
    return 1;
}

void liteGlEglHeadlessReleaseCurrent(EglHeadless* ctx)
{
    if (!ctx)
    {
        return;
    }
    if (ctx->backend == ISAACSIM_LITE_GL_CTX_GLX)
    {
#if defined(__linux__)
        if (g_glXMakeContextCurrent)
        {
            g_glXMakeContextCurrent(ctx->glxDpy, 0, 0, NULL);
        }
#endif
        return;
    }
    eglMakeCurrent(ctx->display, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
}

int liteGlEglHeadlessHasCurrent(void)
{
    return liteGlEglHeadlessCurrentContextId() != 0;
}

uintptr_t liteGlEglHeadlessCurrentContextId(void)
{
    /* lite.gl uses this for has_current() and for pinning an adopted context, so it
     * must see a GLX-backed context too -- eglGetCurrentContext() is NULL then. */
    uintptr_t id = (uintptr_t)eglGetCurrentContext();
#if defined(__linux__)
    if (!id)
    {
        liteGlGlxProbe();
        if (g_glXGetCurrentContext)
        {
            id = (uintptr_t)g_glXGetCurrentContext();
        }
    }
#endif
    return id;
}

int liteGlEglHeadlessResize(EglHeadless* ctx, int width, int height)
{
    if (!ctx || width <= 0 || height <= 0)
    {
        return 0;
    }
    if (width == ctx->width && height == ctx->height)
    {
        return 1;
    }
    if (ctx->backend == ISAACSIM_LITE_GL_CTX_GLX)
    {
#if defined(__linux__)
        /* lite.gl draws into its own FBOs and reads back from resolveFbo, so the
         * pbuffer is never a render target -- resizing it would change nothing
         * observable. Record the new size and keep the context current. */
        ctx->width = width;
        ctx->height = height;
        return liteGlGlxBackendMakeCurrent(ctx);
#else
        return 0;
#endif
    }

    if (contextLost(ctx))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_WARN, "egl_headless",
                  "resize of a context lost when another EGL client terminated its display");
        return 0;
    }
    EGLint pbufAttribs[] = { EGL_WIDTH, width, EGL_HEIGHT, height, EGL_NONE };
    EGLSurface newSurface = eglCreatePbufferSurface(ctx->display, ctx->config, pbufAttribs);
    if (newSurface == EGL_NO_SURFACE)
    {
        liteGlLog(
            ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "resize eglCreatePbufferSurface failed (0x%x)", eglGetError());
        return 0;
    }
    markReusedHandlesLost(ctx, EGL_NO_CONTEXT, newSurface);
    if (!eglMakeCurrent(ctx->display, newSurface, newSurface, ctx->context))
    {
        liteGlLog(ISAACSIM_LITE_GL_LOG_ERROR, "egl_headless", "resize eglMakeCurrent failed (0x%x)", eglGetError());
        eglDestroySurface(ctx->display, newSurface);
        return 0;
    }
    eglDestroySurface(ctx->display, ctx->surface);
    setSurface(ctx, newSurface);
    ctx->width = width;
    ctx->height = height;
    return 1;
}
