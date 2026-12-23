// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

#pragma once
// OVRTX public ABI, result lifetimes and raster output mappings.
// Derived from the Apache-2.0 Kit ovrtx-gl ABI at 9109cccafe9db6962996da361f0fde8709ca59ac.
// Maintained here as ordinary C++; no implementation inclusion or source rewriting.
#include "python_dlpack.h"
#include "api/error.h"
#include "provider/source/token_or_string.h"
#include "api/state.h"
#include <chrono>
#include "frame_storage.h"
#include "cuda_mapping.h"
#include <ovr/extensions.h>
#include <ovr/backend.h>
#include <ovr/interop/opaque_fd.h>
#include <ovr/interop/dma_buf.h>
#if defined(__linux__)
#include <unistd.h>
#endif
// SPDX-License-Identifier: Apache-2.0
#include <ovrtx/ovrtx.h>
#include <ovrtx/ovrtx_types.h>
#include <ovrtx/ovrtx_logging.h>
// Dictionary helpers use the authoritative OVStage SDK's OVX types on both
// sides of the private backend seam (query paths, tokens and pick-hit IDs).
#include <ovx/path_dictionary/path_dictionary_utils.h>

// API modules implement deprecated entry points as well as their replacements.
// Their declarations are authoritative; implementation warnings add no value.
#if defined(__GNUC__) || defined(__clang__)
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif

#include "provider/attachment_registry.h"
#include "backend_interface.h"
#include "render_output.h"
#include "selection_metadata.h"
#include "render_settings.h"
#include "debug_lines.h"
#include "sensor_cadence.h"
#include "schema_paths.h"
#include "pre_usd_environment.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <type_traits>
#include <vector>

namespace ovr::provider::api {

/* C ABI callers can populate enum storage with arbitrary bits. Validation
 * must inspect the underlying representation: evaluating an out-of-range
 * value as the C++ enum is itself undefined behaviour under UBSan. */
template <typename Enum>
using EnumStorage = typename std::underlying_type<Enum>::type;

template <typename Enum>
EnumStorage<Enum> enum_representation(const Enum* value) {
    static_assert(sizeof(Enum) == sizeof(EnumStorage<Enum>),
                  "enum storage must match its underlying type");
    EnumStorage<Enum> raw{};
    std::memcpy(&raw, value, sizeof(raw));
    return raw;
}

template <typename Integer>
bool nonnegative_and_below(Integer value, Integer upper) {
    if constexpr (std::is_signed<Integer>::value) {
        return value >= 0 && value < upper;
    }
    return value < upper;
}

using namespace ovr::provider::api;

constexpr size_t kMaxPortablePrimCount = 1u << 20;
constexpr size_t kMaxPortableConfigEntries =
    static_cast<size_t>(OVRTX_CONFIG_BOOL_COUNT) +
    static_cast<size_t>(OVRTX_CONFIG_STRING_COUNT) +
    static_cast<size_t>(OVRTX_CONFIG_INT64_COUNT);
constexpr char kSyntheticRenderProduct[] = "/Render/Product";

// 0.5: OVRTX_CONFIG_SUPPRESS_DEPRECATION_WARNINGS gates the RUNTIME warnings
// only (compile-time OVRTX_DEPRECATED diagnostics are out of our hands).
// Process-global and sticky-true, matching the header's create_renderer scope
// applied to warn-once state that outlives any single renderer.
extern std::atomic<bool> g_suppress_deprecation_warnings;

// Warn-once (per process, per function) for the 19 OVRTX_DEPRECATED entry
// points. Delivery is stderr by contract (P2.5); std::once_flag keeps it to
// exactly one line per function no matter how many renderers exist.
void warn_deprecated_once(std::once_flag& flag, const char* fn, const char* replacement) noexcept;
#define OVRTX_OVGL_WARN_DEPRECATED(fn, replacement)      \
    do {                                                 \
        static std::once_flag ovrtx_ovgl_dep_once;       \
        warn_deprecated_once(ovrtx_ovgl_dep_once, (fn), (replacement)); \
    } while (0)

// Official attached-mode rejection for the renderer-owned write/map/bind/read
// families. The message shape was recorded verbatim from the official 0.4
// wheel by the parity oracle (blender_parity_ovrtx04.py qualification, P3.5).
void set_attached_mode_error(const char* fn) noexcept;

struct PrivateStructuralAttribute {
    const char* name;
    size_t length;
};

// These are the only ovstage built-ins backed by structural columns. The other
// usd-* built-ins (path/parent/children/active) are derived at read/query time
// and therefore cannot collide with an ordinary backing column write.
constexpr PrivateStructuralAttribute kPrivateStructuralAttributes[] = {
    {"usd-prim-type", sizeof("usd-prim-type") - 1},
    {"usd-schemas", sizeof("usd-schemas") - 1},
};

const char* find_private_structural_attribute(const std::string& attribute) noexcept;

void set_private_structural_attribute_error(const char* operation,
                                            const char* attribute) noexcept;

bool validate_string_repr(const ovx_string_t& value,
                          const char* operation,
                          const char* field,
                          bool allow_empty,
                          bool require_c_compatible);

std::string sv(const ovx_string_t& s);

// Attribute-name translation (OVRTX input name -> official OVStage column).
std::string translate_attr(const std::string& in);

bool dtype_element_bytes(const DLDataType& dtype, size_t* out);

bool dtype_is(const DLDataType& dtype, uint8_t code, uint8_t bits, uint16_t lanes);

bool dtype_equal(const DLDataType& lhs, const DLDataType& rhs);

struct PortableConfig {
    bool sync_mode = false;
    // Apply to the provider diagnostic sink before renderer creation. An
    // absent value preserves the process default verbosity.
    std::string log_level;
    // Official string-override semantics (CRenderApiImpl.cpp:502/838): cached
    // at initialize, applied when the FIRST renderer is created; renderer-time
    // values win over the init-time cache; later values are unused while the
    // system persists. The portable sink mirrors gl_core log lines into the
    // file (banner at open, so the file is never empty).
    std::string log_file_path;
    // Selection outlines use frame-owned GPU masks and composition with
    // per-group outline/fill styles, configured width and fill mode.
    // 0.5 contract flip: enabled by DEFAULT (0.4 defaulted to disabled).
    // Visually inert until a prim gets a non-zero selection group.
    bool selection_outline_enabled = true;
    int64_t selection_outline_width = 2;   // official default; clamped 0..15
    int64_t selection_fill_mode = 1;       // OVRTX_SELECTION_FILL_MODE_GLOBAL
    int64_t motion_bvh = OVRTX_MOTION_BVH_DISABLE;
    int64_t aftermath_mode = OVRTX_AFTERMATH_AUTO;
    std::string sensors_allowed_deprecation_base;
    // 0.5: runtime deprecation-warning suppression (compile-time unaffected).
    bool suppress_deprecation_warnings = false;
};

bool valid_log_level(const std::string& value);

bool parse_portable_config(const ovrtx_config_t* config,
                           const char* operation,
                           PortableConfig* out);

bool compatible_config(const PortableConfig& lhs, const PortableConfig& rhs);

// Validate the subset this CPU-only adapter can consume. The backend assumes a
// compact host tensor, so reject unsupported devices and layouts before doing
// any pointer arithmetic or host dereference.
bool validate_cpu_tensor(const DLTensor& t, const char* operation, size_t* out_bytes);

const uint8_t* tensor_base(const DLTensor& t);

uint8_t* tensor_base(DLTensor& t);

// ── xform composition (row-major, translation in the last row) ───────────────
void compose_mat4x4(const uint8_t* src, double m[16]);

void compose_pos_rot_scale(const uint8_t* src, double m[16]);

void compose_pos_rot3x3(const uint8_t* src, double m[16]);

}  // namespace

// ── Renderer state ───────────────────────────────────────────────────────────

namespace ovr::provider::api {
// Attached-mode gate for the renderer-owned write/map/bind/read families.
bool attached_reject(ovrtx_renderer_t* instance, const char* fn) noexcept;

}
namespace ovr::provider::api {

// Schema-known renderer-settings columns (the omni:rtx namespace): the
// official runtime exposes them on schema prims even when unauthored, so the
// EXISTING_ONLY / MUST_EXIST prim modes treat them as existing whenever the
// PRIM exists. They live as ordinary columns on the backend stage.
bool schema_settings_attr(const std::string& in_attr);

// Resolve a binding_desc_or_handle: a non-zero binding_handle selects a
// stored persistent binding, materialized into `local` with string views into
// `storage` (both must outlive every use of the returned pointer). Returns
// nullptr with the thread error set for an unknown handle.
const ovrtx_binding_desc_t* resolve_binding_desc(
    ovrtx_renderer_t* instance, const ovrtx_binding_desc_or_handle_t* binding,
    const char* fn, ovrtx_binding_desc_t* local,
    std::vector<ovx_string_t>* storage);

// The renderer's path dictionary (the backend's process-shared instance),
// cast to this TU's byte-identical official header type.
path_dictionary_instance_t* renderer_path_dictionary(ovrtx_renderer_t* instance);

// Resolve a dictionary prim-path id back to its "/a/b" string. Returns false
// for ids the renderer's dictionary does not know.
bool path_id_to_string(ovrtx_renderer_t* instance, uint64_t id, std::string* out);

// Intern a prim path string into the renderer's path dictionary; pick hits
// report these ids and the caller resolves them via ovrtx_get_path_dictionary
// (or ovrtx.Renderer.resolve_prim_path_id). 0 = unresolvable.
uint64_t intern_path_id(ovrtx_renderer_t* instance, const char* path);

}  // namespace

namespace ovr::provider::api {
extern std::mutex g_lifecycle_mutex;
extern size_t g_init_refcount;
extern size_t g_renderer_count;
extern ovr::provider::AttachmentRegistry g_attachment_registry;
extern bool g_system_config_valid;
extern PortableConfig g_system_config;
// Process-global log callback (0.4 contract: tied to initialize/shutdown, not
// to a renderer). gl_core log lines are forwarded across the seam (extra E3)
// and delivered here filtered by the registered severity + channel rules.
// Guarded by its own mutex: delivery can fire while be_create runs UNDER
// g_lifecycle_mutex, so the callback state must not share that lock (lock
// order everywhere: lifecycle -> log).
extern std::mutex g_log_mutex;
extern ovx_log_callback_t g_log_callback;
extern void* g_log_user_data;
// Numeric OVX level scale: -2 verbose/debug, -1 info, 0 warn, 1 error, 2 fatal.
extern int g_log_default_threshold;
// (channel prefix, threshold) rules parsed from the RUST_LOG-style filter;
// longest matching prefix wins (official grammar, ovrtx.h set_log_callback).
extern std::vector<std::pair<std::string, int>> g_log_channel_rules;
// Log-file sink (official OVRTX_CONFIG_LOG_FILE_PATH semantics,
// CRenderApiImpl.cpp:502/838): the init-time value is cached (first non-empty
// wins for the load cycle) and the sink opens when the FIRST renderer is
// created — a renderer-time value wins over the cache; later values are
// silently unused while a sink is open. Guarded by g_log_mutex.
extern FILE* g_log_file;
extern std::string g_init_log_file_path;

int log_level_value(const std::string& level);

// gl_core -> ovrtx severity scale (seam levels: 0 verbose, 1 info, 2 warn,
// 3 error, 4 fatal).
int gl_severity_value(int gl_level);

// Seam forwarder: deliver one gl_core line to the registered process-global
// callback, honoring the default severity threshold and per-channel rules.
// Serialized by g_log_mutex per the official "callbacks are serialized"
// guarantee. NOTE: official callback delivery semantics (channel naming,
// message shape) are unmeasured; the honest gl_core channel names
// ("egl_headless", "gpu_gles", "cgl_headless") and the full stderr line text
// are delivered as-is.
void deliver_gl_log_line(void* /*user*/, int severity, const char* channel,
                         const char* line) noexcept;

/* A status object is caller-owned and can be presented to a null or different
 * renderer while it is outstanding. Per-renderer maps alone cannot recognize
 * that cross-instance alias before an invalid-query cleanup overwrites it. */
extern std::map<const ovrtx_op_status_t*, ovrtx_renderer_t*> g_active_status_owners;

void clear_system_config_if_unused();

// Open the log-file sink for the first renderer creation (no-op while a sink
// is already open — official "applied when the first renderer is created").
// The banner line guarantees the file is never empty. Caller holds
// g_lifecycle_mutex; the log mutex nests inside (lock order lifecycle -> log).
bool open_log_file_sink(const std::string& renderer_value, const char* operation);
}

