/* SPDX-License-Identifier: Apache-2.0
 * gl_log.h — tiny leveled stderr sink for the gl_core layer.
 *
 * gl_core historically wrote unconditional `fprintf(stderr, ...)` lines
 * ("egl_headless: ...", "gpu_gles: ...", "cgl_headless: ..."). Consumers that
 * carry a log-level contract (libovrtx_ovgl's RendererConfig(log_level=...))
 * need sub-error chatter suppressible; standalone ovgl consumers (ovgl tests,
 * the blender-parity harness, ovgl_scene smoke) must keep the exact historical
 * stderr bytes. So:
 *
 *   - the process-global threshold DEFAULTS TO GL_LOG_VERBOSE (everything
 *     prints, byte-identical to the historical fprintf output);
 *   - a consumer that owns a log-level contract lowers/raises it via
 *     gl_log_set_threshold();
 *   - an optional hook receives EVERY line regardless of the stderr
 *     threshold, so a log-callback owner can route sub-error traffic to its
 *     callback while stderr stays quiet (carb-like routing).
 *
 * Levels use plain int in the ABI so cross-TU C prototypes stay exact.
 */
#ifndef GL_LOG_H
#define GL_LOG_H

#ifdef __cplusplus
extern "C" {
#endif

enum {
    GL_LOG_VERBOSE = 0, /* debug echo (NU_OPENGL_DEBUG_MODE, makeCurrent dump) */
    GL_LOG_INFO    = 1, /* device discovery, GL_VERSION, uploads, HDR loading */
    GL_LOG_WARN    = 2, /* recoverable (light truncation, RGBA8 fallback)     */
    GL_LOG_ERROR   = 3, /* precedes a failure return                          */
    GL_LOG_FATAL   = 4
};

/* Process-global stderr threshold: a line prints iff level >= threshold.
 * Default GL_LOG_VERBOSE (historical behavior). */
void gl_log_set_threshold(int threshold);
int  gl_log_get_threshold(void);

/* Optional process-global hook. Receives every line (regardless of the
 * stderr threshold) as (user, level, channel, full_line) where full_line is
 * "channel: message" without a trailing newline, valid only for the duration
 * of the call. Pass fn = NULL to remove. */
typedef void (*gl_log_hook_fn)(void* user, int level, const char* channel,
                               const char* line);
void gl_log_set_hook(gl_log_hook_fn fn, void* user);

/* Emit one line. stderr output is "channel: message\n" — byte-identical to
 * the historical fprintf(stderr, "channel: " fmt "\n", ...) lines. */
void gl_log(int level, const char* channel, const char* fmt, ...)
#if defined(__GNUC__) || defined(__clang__)
    __attribute__((format(printf, 3, 4)))
#endif
    ;

#ifdef __cplusplus
}
#endif

#endif /* GL_LOG_H */
