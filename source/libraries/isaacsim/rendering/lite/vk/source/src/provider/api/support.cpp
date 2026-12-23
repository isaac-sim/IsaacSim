// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "support.h"

namespace ovr::provider::api {
PortableConfig g_system_config;
ovx_log_callback_t g_log_callback = nullptr;
std::atomic<bool> g_suppress_deprecation_warnings{false};
std::mutex g_lifecycle_mutex;
size_t g_init_refcount = 0;
size_t g_renderer_count = 0;
ovr::provider::AttachmentRegistry g_attachment_registry;
bool g_system_config_valid = false;
std::mutex g_log_mutex;
void* g_log_user_data = nullptr;
int g_log_default_threshold = static_cast<int>(OVX_LOG_INFO);
std::vector<std::pair<std::string, int>> g_log_channel_rules;
FILE* g_log_file = nullptr;
std::string g_init_log_file_path;
std::map<const ovrtx_op_status_t*, ovrtx_renderer_t*> g_active_status_owners;

void warn_deprecated_once(std::once_flag& flag, const char* fn, const char* replacement) noexcept {
    if (g_suppress_deprecation_warnings.load(std::memory_order_relaxed)) return;
    try {
        std::call_once(flag, [&]() {
            /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
            std::fprintf(stderr, "[ovrtx] deprecated: %s — %s\n", fn, replacement);
            std::fflush(stderr);
        });
    } catch (...) {
        // Never let diagnostics break the API call itself.
    }
}

void set_attached_mode_error(const char* fn) noexcept {
    std::string& error = g_err; // never touch g_err in a handler (see error.h)
    try {
        error.assign(fn);
        error.append(" is not supported while attached to an ovstage in borrow mode; use ovstage/ovpopulation");
    } catch (...) {
        error.clear();
    }
}

const char* find_private_structural_attribute(const std::string& attribute) noexcept {
    for (const PrivateStructuralAttribute& candidate : kPrivateStructuralAttributes) {
        if (attribute.size() == candidate.length &&
            std::memcmp(attribute.data(), candidate.name, candidate.length) == 0)
            return candidate.name;
    }
    return nullptr;
}

void set_private_structural_attribute_error(const char* operation,
                                            const char* attribute) noexcept {
    std::string& error = g_err; // never touch g_err in a handler (see error.h)
    try {
        error.assign(operation ? operation : "ovrtx");
        error.append(": attribute '");
        error.append(attribute ? attribute : "");
        error.append("' is unsupported because it is private ovstage metadata");
    } catch (...) {
        error.clear();
    }
}

bool validate_string_repr(const ovx_string_t& value,
                          const char* operation,
                          const char* field,
                          bool allow_empty,
                          bool require_c_compatible) {
    if (!value.ptr && value.length != 0) {
        set_err(std::string(operation) + ": " + field +
                " has a null pointer with a non-zero length");
        return false;
    }
    if (!allow_empty && value.length == 0) {
        set_err(std::string(operation) + ": " + field + " is empty");
        return false;
    }
    if (require_c_compatible && value.ptr &&
        std::memchr(value.ptr, '\0', value.length) != nullptr) {
        set_err(std::string(operation) + ": " + field + " contains an embedded null byte");
        return false;
    }
    return true;
}

std::string sv(const ovx_string_t& s) {
    if (!s.ptr || s.length == 0) return std::string();
    return std::string(s.ptr, s.length);
}

std::string translate_attr(const std::string& in) {
    return in;
}

bool dtype_element_bytes(const DLDataType& dtype, size_t* out) {
    if (!out || dtype.bits == 0 || dtype.lanes == 0) return false;
    const size_t bits = static_cast<size_t>(dtype.bits);
    const size_t lanes = static_cast<size_t>(dtype.lanes);
    if (bits > std::numeric_limits<size_t>::max() / lanes) return false;
    const size_t total_bits = bits * lanes;
    if (total_bits > std::numeric_limits<size_t>::max() - 7) return false;
    *out = (total_bits + 7) / 8;
    return *out != 0;
}

bool dtype_is(const DLDataType& dtype, uint8_t code, uint8_t bits, uint16_t lanes) {
    return dtype.code == code && dtype.bits == bits && dtype.lanes == lanes;
}

bool dtype_equal(const DLDataType& lhs, const DLDataType& rhs) {
    return dtype_is(lhs, rhs.code, rhs.bits, rhs.lanes);
}

bool valid_log_level(const std::string& value) {
    return value == "verbose" || value == "debug" || value == "info" ||
           value == "warn" || value == "warning" || value == "error" ||
           value == "fatal";
}

bool parse_portable_config(const ovrtx_config_t* config,
                           const char* operation,
                           PortableConfig* out) {
    if (!config || !out) {
        set_err(std::string(operation) + ": config is null");
        return false;
    }
    *out = PortableConfig{};
    if (config->entry_count > kMaxPortableConfigEntries) {
        set_err(std::string(operation) + ": too many config entries");
        return false;
    }
    if (config->entry_count != 0 && !config->entries) {
        set_err(std::string(operation) + ": config entries are null");
        return false;
    }

    // Pre-scan for the suppression opt-in so it also gates the warn-once
    // lines emitted while parsing the REST of this same config (entry order
    // must not decide whether a no-op key warns). Sticky-true by design.
    for (size_t i = 0; i < config->entry_count; ++i) {
        const ovrtx_config_entry_t& entry = config->entries[i];
        if (enum_representation(&entry.key_type) == OVRTX_CONFIG_KEY_TYPE_BOOL &&
            enum_representation(&entry.key.bool_key) ==
                OVRTX_CONFIG_SUPPRESS_DEPRECATION_WARNINGS &&
            entry.value.bool_value) {
            g_suppress_deprecation_warnings.store(true, std::memory_order_relaxed);
        }
    }

    std::array<bool, OVRTX_CONFIG_BOOL_COUNT> seen_bool{};
    std::array<bool, OVRTX_CONFIG_STRING_COUNT> seen_string{};
    std::array<bool, OVRTX_CONFIG_INT64_COUNT> seen_int64{};
    for (size_t i = 0; i < config->entry_count; ++i) {
        const ovrtx_config_entry_t& entry = config->entries[i];
        const EnumStorage<ovrtx_config_key_type_t> key_type =
            enum_representation(&entry.key_type);
        switch (key_type) {
        case OVRTX_CONFIG_KEY_TYPE_BOOL: {
            const EnumStorage<ovrtx_config_bool_t> key_raw =
                enum_representation(&entry.key.bool_key);
            if (!nonnegative_and_below(
                    key_raw,
                    static_cast<EnumStorage<ovrtx_config_bool_t>>(
                        OVRTX_CONFIG_BOOL_COUNT))) {
                set_err(std::string(operation) + ": invalid boolean config key");
                return false;
            }
            const int key = static_cast<int>(key_raw);
            if (seen_bool[static_cast<size_t>(key)]) {
                set_err(std::string(operation) + ": duplicate boolean config key");
                return false;
            }
            seen_bool[static_cast<size_t>(key)] = true;
            switch (key) {
            case OVRTX_CONFIG_SYNC_MODE:
                // The portable adapter always completes work synchronously. An
                // async-mode caller may still observe immediate completion.
                out->sync_mode = entry.value.bool_value;
                break;
            case OVRTX_CONFIG_ENABLE_PROFILING:
                if (entry.value.bool_value) {
                    set_err(std::string(operation) +
                            ": profiling is not supported by the ovgl backend");
                    return false;
                }
                break;
            case OVRTX_CONFIG_READ_GPU_TRANSFORMS:
                if (entry.value.bool_value) {
                    set_err(std::string(operation) +
                            ": GPU transform reads are not supported by the ovgl backend");
                    return false;
                }
                break;
            case OVRTX_CONFIG_KEEP_SYSTEM_ALIVE:
                // OVRTX 0.5 defaults this to true for RTX's shared
                // RendererWrapperSystem. OVGL has no equivalent process-wide
                // GPU object: all state is owned by the renderer instance, so
                // either value is valid and has identical observable behavior.
                break;
            case OVRTX_CONFIG_DEPRECATED_4:
                set_err(std::string(operation) +
                        ": retired boolean config key 4 is not supported");
                return false;
            case OVRTX_CONFIG_SELECTION_OUTLINE_ENABLED:
                // CONTRACT-BACKLOG round: accepted — the CPU edge-highlight
                // outline pass is implemented (backend selection overlay).
                out->selection_outline_enabled = entry.value.bool_value;
                break;
            case OVRTX_CONFIG_ENABLE_GEOMETRY_STREAMING:
            case OVRTX_CONFIG_ENABLE_GEOMETRY_STREAMING_LOD:
                if (entry.value.bool_value) {
                    set_err(std::string(operation) +
                            ": geometry streaming is not supported by the ovgl backend");
                    return false;
                }
                break;
            case OVRTX_CONFIG_ENABLE_SPG:
                // There are no Sensor Processing Graphs in this backend; both
                // the default (enabled) and an explicit disable are no-ops.
                break;
            case OVRTX_CONFIG_SUPPRESS_DEPRECATION_WARNINGS:
                // 0.5: gates the runtime warn-once lines only; compile-time
                // OVRTX_DEPRECATED diagnostics are unaffected (header contract).
                out->suppress_deprecation_warnings = entry.value.bool_value;
                break;
            default:
                set_err(std::string(operation) + ": invalid boolean config key");
                return false;
            }
            break;
        }
        case OVRTX_CONFIG_KEY_TYPE_STRING: {
            const EnumStorage<ovrtx_config_string_t> key_raw =
                enum_representation(&entry.key.string_key);
            if (!nonnegative_and_below(
                    key_raw,
                    static_cast<EnumStorage<ovrtx_config_string_t>>(
                        OVRTX_CONFIG_STRING_COUNT))) {
                set_err(std::string(operation) + ": invalid string config key");
                return false;
            }
            const int key = static_cast<int>(key_raw);
            if (seen_string[static_cast<size_t>(key)]) {
                set_err(std::string(operation) + ": duplicate string config key");
                return false;
            }
            seen_string[static_cast<size_t>(key)] = true;
            if (!validate_string_repr(entry.value.string_value, operation,
                                      "config string", true, false)) {
                return false;
            }
            // String configuration overrides, per the official
            // CRenderApiImpl.cpp ConfigSettings semantics: each known key is
            // parsed individually (the old blanket rejection is gone).
            switch (key) {
            case OVRTX_CONFIG_LOG_LEVEL: {
                const std::string value = sv(entry.value.string_value);
                if (!value.empty() && !valid_log_level(value)) {
                    set_err(std::string(operation) + ": invalid log level '" + value + "'");
                    return false;
                }
                out->log_level = value;
                break;
            }
            case OVRTX_CONFIG_LOG_FILE_PATH:
                if (!validate_string_repr(entry.value.string_value, operation,
                                          "log file path", true, true)) {
                    return false;
                }
                out->log_file_path = sv(entry.value.string_value);
                break;
            case OVRTX_CONFIG_BINARY_PACKAGE_ROOT_PATH:
                if (!validate_string_repr(entry.value.string_value, operation,
                                          "binary package root", true, true)) return false;
                break;
            case OVRTX_CONFIG_ACTIVE_CUDA_GPUS:
                // The portable ovgl build is deliberately CUDA-free; a request
                // for specific CUDA devices cannot be honored — fail loudly
                // instead of silently rendering on the GL device.
                if (entry.value.string_value.length != 0) {
                    set_err(std::string(operation) +
                            ": CUDA device selection is not supported by the ovgl backend");
                    return false;
                }
                break;
            case OVRTX_CONFIG_DATASTORE_CACHE: {
                // 0.5: UJITSO datastore cache selection. This backend has no
                // UJITSO — the cache is a pure derived-data accelerator, so a
                // WELL-FORMED value is a warn-once no-op (results identical),
                // while a malformed value is rejected like the official engine.
                const std::string value = sv(entry.value.string_value);
                if (!value.empty()) {
                    const bool known_protocol =
                        value.rfind("grpcdns://", 0) == 0 ||
                        value.rfind("grpcdns_notls://", 0) == 0 ||
                        value.rfind("local://", 0) == 0;
                    if (!known_protocol) {
                        set_err(std::string(operation) +
                                ": invalid datastore cache '" + value +
                                "' (expected grpcdns://, grpcdns_notls://, or local://)");
                        return false;
                    }
                    static std::once_flag datastore_once;
                    warn_deprecated_once(datastore_once, "OVRTX_CONFIG_DATASTORE_CACHE",
                                         "the ovgl backend has no UJITSO datastore; the "
                                         "cache configuration is a documented no-op here");
                }
                break;
            }
            case OVRTX_CONFIG_SENSORS_ALLOWED_DEPRECATION_BASE:
                if (!validate_string_repr(entry.value.string_value, operation,
                                          "sensor deprecation base", true, true)) {
                    return false;
                }
                // This backend has no versioned RTX sensor plug-ins to admit,
                // but retains the value for init/create compatibility checks.
                out->sensors_allowed_deprecation_base =
                    sv(entry.value.string_value);
                break;
            default:
                set_err(std::string(operation) + ": invalid string config key");
                return false;
            }
            break;
        }
        case OVRTX_CONFIG_KEY_TYPE_INT64: {
            // Official create-renderer behavior: unknown int64 keys are
            // rejected. In particular the private attach-mode key (not part of
            // the public ovrtx_config_int64_t surface) is NOT recognized here.
            const EnumStorage<ovrtx_config_int64_t> key_raw =
                enum_representation(&entry.key.int64_key);
            const int key = key_raw <= static_cast<EnumStorage<ovrtx_config_int64_t>>(
                                           std::numeric_limits<int>::max())
                                ? static_cast<int>(key_raw)
                                : -1;
            const bool known = key == OVRTX_CONFIG_SELECTION_OUTLINE_WIDTH ||
                               key == OVRTX_CONFIG_SELECTION_FILL_MODE ||
                               key == OVRTX_CONFIG_MOTION_BVH ||
                               key == OVRTX_CONFIG_INT64_DEPRECATED_4 ||
                               key == OVRTX_CONFIG_TEXTURE_STREAMING_MODE ||
                               key == OVRTX_CONFIG_AFTERMATH_MODE;
            if (!known) {
                set_err(std::string(operation) + ": invalid int64 config key");
                return false;
            }
            if (seen_int64[static_cast<size_t>(key)]) {
                set_err(std::string(operation) + ": duplicate int64 config key");
                return false;
            }
            seen_int64[static_cast<size_t>(key)] = true;
            const int64_t value = entry.value.int_value;
            switch (key) {
            case OVRTX_CONFIG_SELECTION_OUTLINE_WIDTH:
                // Official contract: out-of-range values are clamped (0..15).
                out->selection_outline_width = value < 0 ? 0 : (value > 15 ? 15 : value);
                break;
            case OVRTX_CONFIG_SELECTION_FILL_MODE: {
                // Official contract: out-of-range values are clamped.
                const int64_t lo = static_cast<int64_t>(OVRTX_SELECTION_FILL_MODE_EDGE_ONLY);
                const int64_t hi = static_cast<int64_t>(OVRTX_SELECTION_FILL_MODE_GROUP_FILL_COLOR);
                out->selection_fill_mode = value < lo ? lo : (value > hi ? hi : value);
                break;
            }
            case OVRTX_CONFIG_MOTION_BVH:
                if (value < OVRTX_MOTION_BVH_DISABLE || value > OVRTX_MOTION_BVH_AUTO) {
                    set_err(std::string(operation) + ": invalid motion BVH mode");
                    return false;
                }
                out->motion_bvh = value;
                if (value != OVRTX_MOTION_BVH_DISABLE) {
                    // Parsed, mapped to a no-op: a single-pass rasterizer has
                    // no motion BVH. Log once so the caller knows.
                    static std::once_flag motion_bvh_once;
                    warn_deprecated_once(motion_bvh_once, "OVRTX_CONFIG_MOTION_BVH",
                                         "motion BVH is not applicable to the ovgl "
                                         "rasterizer; ENABLE/AUTO map to a no-op");
                }
                break;
            case OVRTX_CONFIG_INT64_DEPRECATED_4:
                set_err(std::string(operation) +
                        ": retired int64 config key 4 is not supported");
                return false;
            case OVRTX_CONFIG_TEXTURE_STREAMING_MODE:
                // 0.5 contract: invalid values fail renderer creation. Valid
                // modes are all satisfied here — every texture is loaded fully
                // resident up front, which IS the DISABLE behavior and a
                // quality superset of both streaming modes.
                if (value < OVRTX_TEXTURE_STREAMING_DISABLE ||
                    value > OVRTX_TEXTURE_STREAMING_ASYNCHRONOUS) {
                    set_err(std::string(operation) + ": invalid texture streaming mode");
                    return false;
                }
                if (value != OVRTX_TEXTURE_STREAMING_DISABLE) {
                    static std::once_flag texture_streaming_once;
                    warn_deprecated_once(texture_streaming_once,
                                         "OVRTX_CONFIG_TEXTURE_STREAMING_MODE",
                                         "the ovgl backend keeps every texture fully "
                                         "resident; streaming modes map to a no-op");
                }
                break;
            case OVRTX_CONFIG_AFTERMATH_MODE:
                if (value < OVRTX_AFTERMATH_DISABLE || value > OVRTX_AFTERMATH_AUTO) {
                    set_err(std::string(operation) + ": invalid Aftermath mode");
                    return false;
                }
                // The OpenGL backend owns no RTX GPU crash-dump integration.
                // Valid modes are accepted because they cannot change its
                // rendering behavior; invalid enum values still fail closed.
                out->aftermath_mode = value;
                break;
            default:
                set_err(std::string(operation) + ": invalid int64 config key");
                return false;
            }
            break;
        }
        case OVRTX_CONFIG_KEY_TYPE_UINT64:
        case OVRTX_CONFIG_KEY_TYPE_DOUBLE:
        case OVRTX_CONFIG_KEY_TYPE_BLOB:
            set_err(std::string(operation) +
                    ": reserved config value types are not supported");
            return false;
        default:
            set_err(std::string(operation) + ": invalid config key type");
            return false;
        }
    }
    return true;
}

bool compatible_config(const PortableConfig& lhs, const PortableConfig& rhs) {
    return lhs.sync_mode == rhs.sync_mode &&
           lhs.aftermath_mode == rhs.aftermath_mode &&
           lhs.sensors_allowed_deprecation_base ==
               rhs.sensors_allowed_deprecation_base;
}

bool validate_cpu_tensor(const DLTensor& t, const char* operation, size_t* out_bytes) {
    if (t.device.device_type != kDLCPU) {
        set_err(std::string(operation) + ": only compact CPU tensors are supported by the ovgl backend");
        return false;
    }
    if (t.ndim < 0 || (t.ndim > 0 && !t.shape)) {
        set_err(std::string(operation) + ": invalid tensor shape");
        return false;
    }

    size_t element_bytes = 0;
    if (!dtype_element_bytes(t.dtype, &element_bytes)) {
        set_err(std::string(operation) + ": invalid tensor dtype");
        return false;
    }

    size_t element_count = 1;
    size_t expected_stride = 1;
    for (int i = t.ndim - 1; i >= 0; --i) {
        if (t.shape[i] < 0) {
            set_err(std::string(operation) + ": negative tensor dimension");
            return false;
        }
        const size_t dim = static_cast<size_t>(t.shape[i]);
        if (t.strides && dim > 1 && t.strides[i] != static_cast<int64_t>(expected_stride)) {
            set_err(std::string(operation) + ": strided tensors are not supported by the ovgl backend");
            return false;
        }
        if (dim != 0 && expected_stride > std::numeric_limits<size_t>::max() / dim) {
            set_err(std::string(operation) + ": tensor shape overflows host storage");
            return false;
        }
        expected_stride *= dim;
        if (dim != 0 && element_count > std::numeric_limits<size_t>::max() / dim) {
            set_err(std::string(operation) + ": tensor shape overflows host storage");
            return false;
        }
        element_count *= dim;
    }
    if (element_count > std::numeric_limits<size_t>::max() / element_bytes) {
        set_err(std::string(operation) + ": tensor byte size overflows host storage");
        return false;
    }
    const size_t bytes = element_count * element_bytes;
    if (bytes > 0 && !t.data) {
        set_err(std::string(operation) + ": tensor data is null");
        return false;
    }
    if (t.data) {
        const uintptr_t address = reinterpret_cast<uintptr_t>(t.data);
        if (t.byte_offset > std::numeric_limits<uintptr_t>::max() - address) {
            set_err(std::string(operation) + ": tensor byte offset overflows its address");
            return false;
        }
        const uintptr_t base = address + static_cast<uintptr_t>(t.byte_offset);
        if (bytes > std::numeric_limits<uintptr_t>::max() - base) {
            set_err(std::string(operation) + ": tensor byte range overflows its address");
            return false;
        }
    }
    if (out_bytes) *out_bytes = bytes;
    return true;
}

const uint8_t* tensor_base(const DLTensor& t) {
    if (!t.data) return nullptr;
    return static_cast<const uint8_t*>(t.data) + t.byte_offset;
}

uint8_t* tensor_base(DLTensor& t) {
    if (!t.data) return nullptr;
    return static_cast<uint8_t*>(t.data) + t.byte_offset;
}

void compose_mat4x4(const uint8_t* src, double m[16]) {
    std::memcpy(m, src, 16 * sizeof(double));
}

void compose_pos_rot_scale(const uint8_t* src, double m[16]) {
    ovrtx_xform_pos3d_rot4f_scale3f_t storage{};
    std::memcpy(&storage, src, sizeof(storage));
    const ovrtx_xform_pos3d_rot4f_scale3f_t* x = &storage;
    const double qx = x->rot_quat_xyzw[0], qy = x->rot_quat_xyzw[1];
    const double qz = x->rot_quat_xyzw[2], qw = x->rot_quat_xyzw[3];
    const double sx = x->scale[0], sy = x->scale[1], sz = x->scale[2];
    m[0]  = sx * (1 - 2 * (qy * qy + qz * qz));
    m[1]  = sx * 2 * (qx * qy + qw * qz);
    m[2]  = sx * 2 * (qx * qz - qw * qy);
    m[3]  = 0;
    m[4]  = sy * 2 * (qx * qy - qw * qz);
    m[5]  = sy * (1 - 2 * (qx * qx + qz * qz));
    m[6]  = sy * 2 * (qy * qz + qw * qx);
    m[7]  = 0;
    m[8]  = sz * 2 * (qx * qz + qw * qy);
    m[9]  = sz * 2 * (qy * qz - qw * qx);
    m[10] = sz * (1 - 2 * (qx * qx + qy * qy));
    m[11] = 0;
    m[12] = x->position[0];
    m[13] = x->position[1];
    m[14] = x->position[2];
    m[15] = 1;
}

void compose_pos_rot3x3(const uint8_t* src, double m[16]) {
    ovrtx_xform_pos3d_rot3x3f_t storage{};
    std::memcpy(&storage, src, sizeof(storage));
    const ovrtx_xform_pos3d_rot3x3f_t* x = &storage;
    m[0]  = x->rot_matrix[0]; m[1]  = x->rot_matrix[1]; m[2]  = x->rot_matrix[2]; m[3]  = 0;
    m[4]  = x->rot_matrix[3]; m[5]  = x->rot_matrix[4]; m[6]  = x->rot_matrix[5]; m[7]  = 0;
    m[8]  = x->rot_matrix[6]; m[9]  = x->rot_matrix[7]; m[10] = x->rot_matrix[8]; m[11] = 0;
    m[12] = x->position[0];   m[13] = x->position[1];   m[14] = x->position[2];   m[15] = 1;
}

bool attached_reject(ovrtx_renderer_t* instance, const char* fn) noexcept {
    if (instance && instance->attached) {
        set_attached_mode_error(fn);
        return true;
    }
    return false;
}

bool schema_settings_attr(const std::string& in_attr) {
    return in_attr.rfind("omni:rtx:", 0) == 0;
}

const ovrtx_binding_desc_t* resolve_binding_desc(
    ovrtx_renderer_t* instance, const ovrtx_binding_desc_or_handle_t* binding,
    const char* fn, ovrtx_binding_desc_t* local,
    std::vector<ovx_string_t>* storage) {
    if (binding->binding_handle == ovrtx_attribute_binding_handle_t{})
        return &binding->binding_desc;
    auto it = instance->bindings.find(binding->binding_handle);
    if (it == instance->bindings.end()) {
        set_err(std::string(fn) + ": invalid attribute binding handle");
        return nullptr;
    }
    const StoredBinding& sb = it->second;
    storage->clear();
    storage->reserve(sb.paths.size());
    for (const std::string& p : sb.paths) storage->push_back(ovx_of(p));
    *local = ovrtx_binding_desc_t{};
    local->prim_list.prim_paths = storage->empty() ? nullptr : storage->data();
    local->prim_list.num_paths = storage->size();
    local->prims_list_handle = {};
    local->attribute_name.token = {};
    local->attribute_name.string = ovx_of(sb.attr);
    local->attribute_type = sb.type;
    local->prim_mode = sb.prim_mode;
    local->flags = sb.flags;
    return local;
}

path_dictionary_instance_t* renderer_path_dictionary(ovrtx_renderer_t* instance) {
    void* raw = nullptr;
    if (!instance || !instance->be || be_get_path_dictionary(instance->be, &raw) != 0)
        return nullptr;
    return static_cast<path_dictionary_instance_t*>(raw);
}

bool path_id_to_string(ovrtx_renderer_t* instance, uint64_t id, std::string* out) {
    path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
    if (!dict || !dict->vtable || !out || id == 0) return false;
    ovx_primpath_t path = static_cast<ovx_primpath_t>(id);
    std::vector<ovx_token_t> token_buf(64);
    ovx_token_t* per_path = nullptr;
    size_t per_path_count = 0;
    size_t processed = 0;
    for (;;) {
        if (dict->vtable->get_tokens_from_paths(dict->context, &path, 1, token_buf.data(),
                                                token_buf.size(), &per_path, &per_path_count,
                                                &processed).status != OVX_API_SUCCESS)
            return false;
        if (processed >= 1) break;
        token_buf.resize(token_buf.size() * 2);
    }
    std::string s;
    for (size_t i = 0; i < per_path_count; ++i) {
        ovx_string_t component{};
        if (dict->vtable->get_strings_from_tokens(dict->context, &per_path[i], 1,
                                                  &component).status != OVX_API_SUCCESS)
            return false;
        s.push_back('/');
        s.append(component.ptr ? component.ptr : "", component.ptr ? component.length : 0);
    }
    if (s.empty()) return false;
    *out = std::move(s);
    return true;
}

uint64_t intern_path_id(ovrtx_renderer_t* instance, const char* path) {
    path_dictionary_instance_t* dict = renderer_path_dictionary(instance);
    if (!dict || !dict->vtable || !path || !path[0]) return 0;
    ovx_string_t view;
    view.ptr = path;
    view.length = std::strlen(path);
    ovx_primpath_t handle{};
    if (dict->vtable->create_paths_from_strings(dict->context, &view, 1, &handle)
                .status != OVX_API_SUCCESS)
        return 0;
    return handle.raw_id;
}

int log_level_value(const std::string& level) {
    if (level == "verbose" || level == "debug") return -2;
    if (level == "info") return -1;
    if (level == "warn" || level == "warning") return 0;
    if (level == "error") return 1;
    return 2;  // "fatal" (names validated by valid_log_level before this)
}

int gl_severity_value(int gl_level) {
    switch (gl_level) {
    case 0: return -2;
    case 1: return -1;
    case 2: return 0;
    case 3: return 1;
    default: return 2;
    }
}

void deliver_gl_log_line(void* /*user*/, int severity, const char* channel,
                         const char* line) noexcept {
    try {
        std::lock_guard<std::mutex> lock(g_log_mutex);
        // Mirror every forwarded line into the log-file sink (carb-file-log
        // shape: the file receives the full stream, independent of the
        // callback's severity threshold).
        if (g_log_file && line) {
            /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
            std::fprintf(g_log_file, "[%s] %s\n",
                         channel && channel[0] ? channel : "ovrtx", line);
            std::fflush(g_log_file);
        }
        if (!g_log_callback || !line) return;
        const int value = gl_severity_value(severity);
        int threshold = g_log_default_threshold;
        size_t best = 0;
        const std::string chan(channel ? channel : "");
        for (const auto& rule : g_log_channel_rules) {
            if (rule.first.size() >= best && chan.rfind(rule.first, 0) == 0) {
                best = rule.first.size();
                threshold = rule.second;
            }
        }
        if (value < threshold) return;
        static uint64_t sequence = 0; // Protected by g_log_mutex.
        ovx_log_message_t message{};
        message.thisSize = sizeof(message);
        message.severity = static_cast<ovx_log_severity_t>(value);
        message.libraryName = {"ovrtx", 5};
        const char* log_channel = channel && channel[0] ? channel : "ovrtx";
        message.channel = {log_channel, std::strlen(log_channel)};
        message.timestampNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        message.elapsedTimeNs = std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        message.sequenceNumber = ++sequence;
        message.message = {line, std::strlen(line)};
        g_log_callback(&message, g_log_user_data);

    } catch (...) {
        // Log delivery must never break the GL path that emitted the line.
    }
}

void clear_system_config_if_unused() {
    if (g_init_refcount == 0 && g_renderer_count == 0) {
        g_system_config = PortableConfig{};
        g_system_config_valid = false;
        // The log callback's lifetime is tied to initialize/shutdown.
        be_set_log_forwarder(nullptr, nullptr);
        std::lock_guard<std::mutex> lock(g_log_mutex);
        g_log_callback = nullptr;
        g_log_user_data = nullptr;
        g_log_default_threshold = static_cast<int>(OVX_LOG_INFO);
        g_log_channel_rules.clear();
        if (g_log_file) {
            std::fclose(g_log_file);
            g_log_file = nullptr;
        }
        g_init_log_file_path.clear();
    }
}

bool open_log_file_sink(const std::string& renderer_value, const char* operation) {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    if (g_log_file) return true;
    const std::string& path =
        !renderer_value.empty() ? renderer_value : g_init_log_file_path;
    if (path.empty()) return true;
    FILE* f = std::fopen(path.c_str(), "w");
    if (!f) {
        set_err(std::string(operation) + ": cannot open log file '" + path + "'");
        return false;
    }
    /* logging: allow printf - Carb-free OpenGL provider diagnostics have no internal logging dependency. */
    std::fprintf(f, "[ovrtx] ovrtx_ovgl %d.%d.%d log file opened via "
                    "OVRTX_CONFIG_LOG_FILE_PATH\n",
                 OVRTX_VERSION_MAJOR, OVRTX_VERSION_MINOR, OVRTX_VERSION_PATCH);
    std::fflush(f);
    g_log_file = f;
    return true;
}
} // namespace ovr::provider::api
