// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "GlApi.h"

#if defined(_WIN32)

#    include <SDL3/SDL.h>

#    include <stdio.h>

#    define LITE_GL_DEFINE_GL_FUNCTION(name, type) type lite_gl_gl##name = NULL;
LITE_GL_GL_FUNCTIONS(LITE_GL_DEFINE_GL_FUNCTION)
#    undef LITE_GL_DEFINE_GL_FUNCTION

int liteGlGlLoad(void)
{
    static SDL_InitState initState;
    int loaded = 1;

    if (!SDL_ShouldInit(&initState))
    {
        return 1;
    }

#    define LITE_GL_LOAD_GL_FUNCTION(name, type)                                                                       \
        lite_gl_gl##name = (type)SDL_GL_GetProcAddress("gl" #name);                                                    \
        if (!lite_gl_gl##name)                                                                                         \
        {                                                                                                              \
            fprintf(stderr, "[lite.gl] SDL could not load gl%s: %s\n", #name, SDL_GetError());                         \
            loaded = 0;                                                                                                \
        }
    LITE_GL_GL_FUNCTIONS(LITE_GL_LOAD_GL_FUNCTION)
#    undef LITE_GL_LOAD_GL_FUNCTION
    SDL_SetInitialized(&initState, loaded != 0);
    return loaded;
}

#endif

#if defined(__linux__)
#    include <EGL/egl.h>

#    include <pthread.h>

#    define LITE_GL_DEFINE_GL_FUNCTION(name, type) type lite_gl_gl##name = NULL;
LITE_GL_GL_FUNCTIONS(LITE_GL_DEFINE_GL_FUNCTION)
#    undef LITE_GL_DEFINE_GL_FUNCTION

static pthread_once_t g_loadOnce = PTHREAD_ONCE_INIT;
static int g_functionsLoaded = 0;

static void loadFunctions(void)
{
    // Resolve through the context provider. Linking against the build environment's
    // Mesa GLES library can otherwise mix its dispatch table with an NVIDIA EGL
    // context; even glGetString then returns an invalid address.
    g_functionsLoaded = 1;
#    define LITE_GL_LOAD_GL_FUNCTION(name, type)                                                                       \
        lite_gl_gl##name = (type)eglGetProcAddress("gl" #name);                                                        \
        if (!lite_gl_gl##name)                                                                                         \
        {                                                                                                              \
            g_functionsLoaded = 0;                                                                                     \
        }
    LITE_GL_GL_FUNCTIONS(LITE_GL_LOAD_GL_FUNCTION)
#    undef LITE_GL_LOAD_GL_FUNCTION
}

int liteGlGlLoad(void)
{
    pthread_once(&g_loadOnce, loadFunctions);
    return g_functionsLoaded;
}
#endif
