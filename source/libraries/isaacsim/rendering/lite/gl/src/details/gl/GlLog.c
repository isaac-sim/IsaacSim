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

/* Leveled stderr sink for the OpenGL layer. */
#include "GlLog.h"

#include <stdarg.h>
#include <stdio.h>

/* Plain (non-atomic) globals: gl runs its GL work on one thread per
 * context, and the threshold/hook are configured before chatter starts
 * (renderer create). Matches the process-global carb threshold shape. */
static int g_glLogThreshold = ISAACSIM_LITE_GL_LOG_VERBOSE;
static GlLogHookFn g_glLogHook = 0;
static void* g_glLogHookUser = 0;

void liteGlLogSetThreshold(int threshold)
{
    g_glLogThreshold = threshold;
}

int liteGlLogGetThreshold(void)
{
    return g_glLogThreshold;
}

void liteGlLogSetHook(GlLogHookFn fn, void* user)
{
    /* Order matters for a racing reader: clear the fn first on removal. */
    if (!fn)
    {
        g_glLogHook = 0;
        g_glLogHookUser = 0;
        return;
    }
    g_glLogHookUser = user;
    g_glLogHook = fn;
}

void liteGlLog(int level, const char* channel, const char* fmt, ...)
{
    char line[4096];
    int prefixLen;
    va_list args;
    const int wantStderr = level >= g_glLogThreshold;
    const GlLogHookFn hook = g_glLogHook;

    if (!wantStderr && !hook)
    {
        return;
    }
    if (!channel)
    {
        channel = "gl";
    }
    prefixLen = snprintf(line, sizeof(line), "%s: ", channel);
    if (prefixLen < 0 || (size_t)prefixLen >= sizeof(line))
    {
        prefixLen = 0;
    }
    va_start(args, fmt);
    vsnprintf(line + prefixLen, sizeof(line) - (size_t)prefixLen, fmt ? fmt : "", args);
    va_end(args);
    if (wantStderr)
    {
        fprintf(stderr, "%s\n", line);
        fflush(stderr);
    }
    if (hook)
    {
        hook(g_glLogHookUser, level, channel, line);
    }
}
