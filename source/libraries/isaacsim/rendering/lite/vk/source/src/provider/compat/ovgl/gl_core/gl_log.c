/* SPDX-License-Identifier: Apache-2.0
 * gl_log.c — leveled stderr sink for gl_core (see gl_log.h). */
#include "gl_log.h"

#include <stdarg.h>
#include <stdio.h>

/* Plain (non-atomic) globals: gl_core runs its GL work on one thread per
 * context, and the threshold/hook are configured before chatter starts
 * (renderer create). Matches the process-global carb threshold shape. */
static int            g_gl_log_threshold = GL_LOG_VERBOSE;
static gl_log_hook_fn g_gl_log_hook = 0;
static void*          g_gl_log_hook_user = 0;

void gl_log_set_threshold(int threshold)
{
    g_gl_log_threshold = threshold;
}

int gl_log_get_threshold(void)
{
    return g_gl_log_threshold;
}

void gl_log_set_hook(gl_log_hook_fn fn, void* user)
{
    /* Order matters for a racing reader: clear the fn first on removal. */
    if (!fn) {
        g_gl_log_hook = 0;
        g_gl_log_hook_user = 0;
        return;
    }
    g_gl_log_hook_user = user;
    g_gl_log_hook = fn;
}

void gl_log(int level, const char* channel, const char* fmt, ...)
{
    char line[4096];
    int prefix_len;
    va_list args;
    const int want_stderr = level >= g_gl_log_threshold;
    const gl_log_hook_fn hook = g_gl_log_hook;

    if (!want_stderr && !hook)
        return;
    if (!channel)
        channel = "gl_core";
    prefix_len = snprintf(line, sizeof(line), "%s: ", channel);
    if (prefix_len < 0 || (size_t)prefix_len >= sizeof(line))
        prefix_len = 0;
    va_start(args, fmt);
    vsnprintf(line + prefix_len, sizeof(line) - (size_t)prefix_len,
              fmt ? fmt : "", args);
    va_end(args);
    if (want_stderr) {
        /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
        fprintf(stderr, "%s\n", line);
        fflush(stderr);
    }
    if (hook)
        hook(g_gl_log_hook_user, level, channel, line);
}
