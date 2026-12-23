// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "EglHeadless.h"

#include <SDL3/SDL.h>

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

struct EglHeadless
{
    SDL_Window* window;
    SDL_GLContext context;
    int width;
    int height;
};

EglHeadless* liteGlEglHeadlessCreate(int width, int height)
{
    EglHeadless* ctx = NULL;
    if (width <= 0 || height <= 0)
    {
        return NULL;
    }
    if (!SDL_InitSubSystem(SDL_INIT_VIDEO))
    {
        fprintf(stderr, "[lite.gl] SDL video initialization failed: %s\n", SDL_GetError());
        return NULL;
    }
    if (!SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 4) || !SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 1) ||
        !SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE) ||
        !SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 0) || !SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24))
    {
        fprintf(stderr, "[lite.gl] SDL OpenGL attribute setup failed: %s\n", SDL_GetError());
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        return NULL;
    }

    ctx = (EglHeadless*)calloc(1, sizeof(EglHeadless));
    if (!ctx)
    {
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        return NULL;
    }
    ctx->window = SDL_CreateWindow("lite.gl offscreen context", width, height, SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN);
    if (!ctx->window)
    {
        fprintf(stderr, "[lite.gl] SDL OpenGL window creation failed: %s\n", SDL_GetError());
        liteGlEglHeadlessDestroy(ctx);
        return NULL;
    }
    ctx->context = SDL_GL_CreateContext(ctx->window);
    if (!ctx->context)
    {
        fprintf(stderr, "[lite.gl] SDL OpenGL context creation failed: %s\n", SDL_GetError());
        liteGlEglHeadlessDestroy(ctx);
        return NULL;
    }
    if (!SDL_GL_MakeCurrent(ctx->window, ctx->context))
    {
        fprintf(stderr, "[lite.gl] SDL could not make the OpenGL context current: %s\n", SDL_GetError());
        liteGlEglHeadlessDestroy(ctx);
        return NULL;
    }
    ctx->width = width;
    ctx->height = height;
    return ctx;
}

void liteGlEglHeadlessDestroy(EglHeadless* ctx)
{
    if (!ctx)
    {
        return;
    }
    if (ctx->context && SDL_GL_GetCurrentContext() == ctx->context)
    {
        (void)SDL_GL_MakeCurrent(ctx->window, NULL);
    }
    SDL_GL_DestroyContext(ctx->context);
    SDL_DestroyWindow(ctx->window);
    free(ctx);
    SDL_QuitSubSystem(SDL_INIT_VIDEO);
}

int liteGlEglHeadlessResize(EglHeadless* ctx, int width, int height)
{
    if (!ctx || width <= 0 || height <= 0)
    {
        return 0;
    }
    ctx->width = width;
    ctx->height = height;
    return liteGlEglHeadlessMakeCurrent(ctx);
}

int liteGlEglHeadlessIsSoftware(const EglHeadless* ctx)
{
    (void)ctx;
    return 0;
}

int liteGlEglHeadlessMakeCurrent(EglHeadless* ctx)
{
    return ctx && SDL_GL_MakeCurrent(ctx->window, ctx->context) ? 1 : 0;
}

void liteGlEglHeadlessReleaseCurrent(EglHeadless* ctx)
{
    if (ctx && SDL_GL_GetCurrentContext() == ctx->context)
    {
        (void)SDL_GL_MakeCurrent(ctx->window, NULL);
    }
}

int liteGlEglHeadlessHasCurrent(void)
{
    return SDL_GL_GetCurrentContext() != NULL ? 1 : 0;
}

uintptr_t liteGlEglHeadlessCurrentContextId(void)
{
    return (uintptr_t)SDL_GL_GetCurrentContext();
}

int liteGlEglHeadlessSuspendForeign(void)
{
    return 0;
}

void liteGlEglHeadlessRestoreForeign(void)
{
}

const char* liteGlEglHeadlessForeignState(void)
{
    return "foreign GL context suspension is not required by the SDL Windows backend";
}
