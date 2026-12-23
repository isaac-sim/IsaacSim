// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "scene_sync.h"

namespace ovr::provider::stage {

bool validate_source_admission_row(SourceAdmissionValidation* validation,
                                   const std::string& attr,
                                   const void* data, size_t nbytes, DLDataType dtype,
                                   ovstage_attribute_semantic_t semantic, bool is_array) {
    if (!validation) {
        set_be_err("source admission: null validation state");
        return false;
    }
    const auto& path = validation->path;
    const size_t element_bytes = dl_elem_bytes(dtype);
    if (!element_bytes || nbytes % element_bytes) {
        set_be_err("source admission: payload for " + path + "." + attr +
                   " does not divide by its element size");
        return false;
    }
    if (nbytes && !data) {
        set_be_err("source admission: null payload for " + path + "." + attr);
        return false;
    }
    if (attr != "omni:resetXformStack" &&
        attr != "omni:fabric:resetXformStack") return true;

    const unsigned side = attr == "omni:resetXformStack" ? 0 : 1;
    SourceValidationRow current{
        SourceColumnLayout{dtype.code, dtype.bits, dtype.lanes, semantic,
                           is_array, is_array ? 0 : nbytes / element_bytes},
        static_cast<const uint8_t*>(data), nbytes};
    auto& aliases = validation->reset_aliases;
    const auto& opposite = aliases[1 - side];
    if (opposite && (opposite->layout != current.layout ||
                     opposite->nbytes != current.nbytes ||
                     (nbytes && std::memcmp(opposite->data, current.data, nbytes)))) {
        set_be_err("source admission: conflicting reset aliases for " + path);
        return false;
    }
    if (!aliases[side]) aliases[side] = current;
    return true;
}

bool clear_mirror_write_slot(MirrorWriteSlot* cache, const char* operation) {
    // Even failed retirement must revoke the old layout proof immediately.
    cache->invalidateIdentity();
    if (cache->unusable) {
        set_be_err(std::string(operation) + ": prior retirement is unproven");
        return false;
    }
    if (cache->query != OVSTAGE_INVALID_QUERY_HANDLE) {
        if (!inst_complete(cache->owner,
                ovstage_release_query(cache->owner, cache->query), operation)) {
            cache->unusable = true;
            return false;
        }
        cache->query = OVSTAGE_INVALID_QUERY_HANDLE;
    }
    if (cache->path_list != OVX_INVALID_PRIMPATH_LIST) {
        if (path_dictionary_release_path_list_reference(
                cache->dictionary, cache->path_list).status != OVX_API_SUCCESS) {
            cache->unusable = true;
            set_be_err(std::string(operation) + ": path-list release failed");
            return false;
        }
        cache->path_list = OVX_INVALID_PRIMPATH_LIST;
    }
    cache->owner = nullptr;
    cache->dictionary = nullptr;
    cache->paths.clear();

    return true;
}

bool mirror_write_local_transform(be_ctx* be, ovstage_ordinal_t ord,
                                  const std::string& path,
                                  const uint8_t* bytes, size_t nbytes) {
    constexpr DLDataType kMatrix4d{kDLFloat, 64, 16};
    if (!mirror_write_column(be, ord, path, kLocalMatrixAttribute,
                             bytes, nbytes, kMatrix4d,
                             OVSTAGE_SEMANTIC_MATRIX, false))
        return false;
    be->note(path, kLocalMatrixAttribute);

    if (!be->has_attr(path, kWorldMatrixAttribute)) {
        if (!mirror_write_column(be, ord, path, kWorldMatrixAttribute,
                                 bytes, nbytes, kMatrix4d,
                                 OVSTAGE_SEMANTIC_MATRIX, false))
            return false;
        be->note(path, kWorldMatrixAttribute);
    }
    return true;
}

bool mirror_delete_prim(be_ctx* be, ovstage_ordinal_t ord, const std::string& path) {
    if (be->ext && !is_viewport_light_path(path)) {
        be->prims.erase(path);
        be->attrs.erase(path);
        be->local_write_ordinals.erase(path);
        return true;
    }
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("mirror: no path dictionary"); return false; }
    ovx_string_t ps = to_ovx(path);
    ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(dict, &ps, 1, &plist).status
            != OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
        set_be_err("mirror: delete path list(" + path + ")");
        return false;
    }
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    ovstage_api_status_t qe = ovstage_query_from_path_list(be->stage, plist, &qh);
    path_dictionary_release_path_list_reference(dict, plist);
    if (qe != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
        set_be_err("mirror: delete query(" + path + ")");
        return false;
    }
    const bool ok =
        inst_complete(be->stage, ovstage_delete_attributes(be->stage, qh, nullptr, 0, ord),
                      "mirror delete " + path);
    const bool rel_ok =
        inst_complete(be->stage, ovstage_release_query(be->stage, qh), "mirror delete release");
    if (!ok || !rel_ok) return false;
    // The old incarnation's world column no longer exists. A later local
    // recreation must seed it again before the public hierarchy computes.
    be->prims.erase(path);
    be->attrs.erase(path);
    be->local_write_ordinals.erase(path);
    return true;
}

bool ensure_viewport_lights(be_ctx* be, ovstage_ordinal_t ordinal) {
    if (!be || !be->stage) return false;
    if (!be->viewport_lights_enabled || !be->viewport_lights_dirty) return true;
    auto* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("viewport lights: missing path dictionary"); return false; }
    const ovx_string_t type = to_ovx_view("DistantLight");
    ovx_token_t token = OVX_INVALID_TOKEN;
    if (path_dictionary_create_tokens_from_strings(dict, &type, 1, &token).status != OVX_API_SUCCESS ||
        token == OVX_INVALID_TOKEN) {
        set_be_err("viewport lights: cannot intern DistantLight"); return false;
    }
    for (size_t index = 0; index < 2; ++index) {
        const std::string path = ovgl::detail::kViewportLightPaths[index];
        // A population collision may carry arbitrary transforms or attributes.
        // Remove its row before re-establishing the complete native contract.
        if (be->viewport_lights_clear_existing && !mirror_delete_prim(be, ordinal, path)) return false;
        auto write = [&](const char* name, const void* value, size_t bytes, DLDataType dtype,
                         ovstage_attribute_semantic_t semantic = OVSTAGE_SEMANTIC_NONE) {
            if (!mirror_write_column(be, ordinal, path, name, value, bytes, dtype, semantic, false)) return false;
            be->note(path, name);
            return true;
        };
        constexpr double radians = 3.14159265358979323846 / 180.0;
        const double azimuth = (index == 0 ? -45.0 : 45.0) * radians;
        const double elevation = (index == 0 ? 30.0 : 15.0) * radians;
        const double sa = std::sin(azimuth), ca = std::cos(azimuth);
        const double se = std::sin(elevation), ce = std::cos(elevation);
        const double xform[16] = { ca, 0, -sa, 0,
                                 -sa*se, ce, -ca*se, 0,
                                  sa*ce, se, ca*ce, 0,
                                  0, 0, 0, 1 };
        const float keyColor[3] = {1.0f, .82f, .62f}, fillColor[3] = {.7f, .8f, 1.0f};
        const float intensity = index == 0 ? 6.0f : .36f;
        const float diffuse = 1.0f, specular = index == 0 ? 1.0f : 0.0f, angle = .53f;
        const uint8_t cameraRelative = 1, shadow = index == 0 ? 1 : 0, reset = 1;
        if (!write("usd-prim-type", &token, sizeof(token), {kDLUInt, 64, 1}) ||
            !mirror_write_local_transform(be, ordinal, path, reinterpret_cast<const uint8_t*>(xform), sizeof(xform)) ||
            !write("omni:resetXformStack", &reset, sizeof(reset), {kDLUInt, 8, 1}) ||
            !write("ovrtx:cameraRelative", &cameraRelative, sizeof(cameraRelative), {kDLUInt, 8, 1}) ||
            !write("inputs:color", index == 0 ? keyColor : fillColor, sizeof(keyColor), {kDLFloat, 32, 3}) ||
            !write("inputs:intensity", &intensity, sizeof(intensity), {kDLFloat, 32, 1}) ||
            !write("inputs:angle", &angle, sizeof(angle), {kDLFloat, 32, 1}) ||
            !write("inputs:diffuse", &diffuse, sizeof(diffuse), {kDLFloat, 32, 1}) ||
            !write("inputs:specular", &specular, sizeof(specular), {kDLFloat, 32, 1}) ||
            !write("inputs:shadow:enable", &shadow, sizeof(shadow), {kDLUInt, 8, 1})) return false;
    }
    be->viewport_lights_dirty = false;
    be->viewport_lights_clear_existing = false;
    return true;
}

bool mirror_delete_columns(be_ctx* be, ovstage_ordinal_t ord, const std::string& path,
                           const std::vector<std::string>& attrs) {
    if (attrs.empty()) return true;
    if (be->ext && !is_viewport_light_path(path)) {
        return true;
    }
    path_dictionary_instance_t* dict = ovstage_get_path_dictionary(be->stage);
    if (!dict) { set_be_err("mirror: no path dictionary"); return false; }
    ovx_string_t ps = to_ovx(path);
    ovx_primpath_list_t plist = OVX_INVALID_PRIMPATH_LIST;
    if (path_dictionary_create_path_list_from_strings(dict, &ps, 1, &plist).status
            != OVX_API_SUCCESS || plist == OVX_INVALID_PRIMPATH_LIST) {
        set_be_err("mirror: delete-column path list(" + path + ")");
        return false;
    }
    ovstage_query_handle_t qh = OVSTAGE_INVALID_QUERY_HANDLE;
    ovstage_api_status_t qe = ovstage_query_from_path_list(be->stage, plist, &qh);
    path_dictionary_release_path_list_reference(dict, plist);
    if (qe != OVSTAGE_OK || qh == OVSTAGE_INVALID_QUERY_HANDLE) {
        set_be_err("mirror: delete-column query(" + path + ")");
        return false;
    }
    std::vector<ovr::source::TokenOrString> names(attrs.size());
    for (size_t i = 0; i < attrs.size(); ++i) names[i] = ovr::source::stringName(attrs[i]);
    const bool ok = inst_complete(
        be->stage,
        ovstage_delete_attributes(be->stage, qh, names.data(), names.size(), ord),
        "mirror delete columns on " + path);
    const bool rel_ok = inst_complete(
        be->stage, ovstage_release_query(be->stage, qh), "mirror delete-column release");
    return ok && rel_ok;
}

bool pulled_scalar_f32(const PulledScene& scene, const std::string& prim,
                       const std::string& attr, float* out) {
    auto p = scene.find(prim);
    if (p == scene.end()) return false;
    auto a = p->second.find(attr);
    if (a == p->second.end() || a->second.deleted || a->second.bytes.size() < sizeof(float))
        return false;
    std::memcpy(out, a->second.bytes.data(), sizeof(float));
    return true;
}

const PulledColumn* pulled_live_column(const PulledScene& scene,
                                       const std::string& prim,
                                       const char* attr) {
    auto p = scene.find(prim);
    if (p == scene.end()) return nullptr;
    auto a = p->second.find(attr);
    if (a == p->second.end() || a->second.deleted) return nullptr;
    return &a->second;
}

bool pulled_float_scalar(const ovr::source::ColumnValueView& column, double* out) {
    if (!out || column.is_array || column.dtype.code != kDLFloat ||
        column.dtype.lanes != 1)
        return false;
    if (column.dtype.bits == 64 && column.bytes().size() >= sizeof(double)) {
        std::memcpy(out, column.bytes().data(), sizeof(double));
        return std::isfinite(*out);
    }
    if (column.dtype.bits == 32 && column.bytes().size() >= sizeof(float)) {
        float value = 0.0f;
        std::memcpy(&value, column.bytes().data(), sizeof(float));
        *out = static_cast<double>(value);
        return std::isfinite(*out);
    }
    return false;
}

bool pulled_uint32_scalar(const ovr::source::ColumnValueView& column, uint32_t* out) {
    if (!out || column.is_array || column.dtype.code != kDLUInt ||
        column.dtype.bits != 32 ||
        column.dtype.lanes != 1 || column.bytes().size() < sizeof(uint32_t))
        return false;
    std::memcpy(out, column.bytes().data(), sizeof(uint32_t));
    return true;
}

bool pulled_int32_scalar(const ovr::source::ColumnValueView& column, int32_t* out) {
    if (!out || column.is_array || column.dtype.code != kDLInt ||
        column.dtype.bits != 32 ||
        column.dtype.lanes != 1 || column.bytes().size() < sizeof(int32_t))
        return false;
    std::memcpy(out, column.bytes().data(), sizeof(int32_t));
    return true;
}

bool pulled_frame_limit(const ovr::source::ColumnValueView& column, uint64_t* out) {
    uint32_t value = 0;
    int32_t signed_value = 0;
    if (!out) return false;
    if (pulled_uint32_scalar(column, &value))
        *out = value ? value : ovrtx_ovgl_cadence::kUnlimitedFrames;
    else if (pulled_int32_scalar(column, &signed_value))
        *out = signed_value >= 0 ? static_cast<uint64_t>(signed_value)
                                 : ovrtx_ovgl_cadence::kUnlimitedFrames;
    else
        return false;
    return true;
}

bool pulled_bool_scalar(const ovr::source::ColumnValueView& column, bool* out) {
    if (!out || column.is_array || column.dtype.bits != 8 ||
        column.dtype.lanes != 1 || column.bytes().size() < sizeof(uint8_t) ||
        (column.dtype.code != kDLBool && column.dtype.code != kDLUInt))
        return false;
    const uint8_t value = column.bytes()[0];
    if (value > 1) return false;
    *out = value != 0;
    return true;
}

bool pulled_rational_f64(const ovr::source::ColumnValueView& column,
                         ovrtx_ovgl_cadence::Rational* out) {
    if (!out || column.is_array || column.dtype.code != kDLFloat ||
        column.dtype.bits != 64 || column.dtype.lanes != 2 ||
        column.bytes().size() < 2 * sizeof(double))
        return false;
    double values[2] = {0.0, 0.0};
    std::memcpy(values, column.bytes().data(), sizeof(values));
    if (!std::isfinite(values[0]) || !std::isfinite(values[1]) || values[1] == 0.0)
        return false;
    out->numerator = values[0];
    out->denominator = values[1];
    double value = 0.0;
    return ovrtx_ovgl_cadence::rational_value(*out, &value);
}

bool pulled_float_scalar(const PulledColumn& column, double* out) {
    return pulled_float_scalar(ovr::source::ColumnValueView(column), out);
}

bool pulled_uint32_scalar(const PulledColumn& column, uint32_t* out) {
    return pulled_uint32_scalar(ovr::source::ColumnValueView(column), out);
}

bool pulled_bool_scalar(const PulledColumn& column, bool* out) {
    return pulled_bool_scalar(ovr::source::ColumnValueView(column), out);
}

bool pulled_rational_f64(const PulledColumn& column, ovrtx_ovgl_cadence::Rational* out) {
    return pulled_rational_f64(ovr::source::ColumnValueView(column), out);
}

double pulled_meters_per_unit(const ovr::source::SceneReadContext& source) {
    if (!source.containsSnapshotPrim("/")) return kUsdFallbackMetersPerUnit;
    const auto* column = source.snapshotColumn("/", "usd-metadata:metersPerUnit");
    if (!column || column->deleted || column->bytes.size() < sizeof(double)) return kUsdFallbackMetersPerUnit;
    double mpu = 0.0;
    std::memcpy(&mpu, column->bytes.data(), sizeof(double));
    return (std::isfinite(mpu) && mpu > 0.0) ? mpu : kUsdFallbackMetersPerUnit;
}

int be_sem_of(ovstage_attribute_semantic_t s) {
    switch (s) {
    case OVSTAGE_SEMANTIC_TOKEN_ID: return BE_SEM_TOKEN_ID;
    case OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID: return BE_SEM_PATH_ID;
    case OVSTAGE_SEMANTIC_CONNECTION_PATH_ID: return BE_SEM_CONNECTION_ID;
    case OVSTAGE_SEMANTIC_MATRIX: return BE_SEM_MATRIX;
    case OVSTAGE_SEMANTIC_ASSET_PATH_ID: return BE_SEM_ASSET;
    case OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING: return BE_SEM_PATH_EXPRESSION_ID;
    case OVSTAGE_SEMANTIC_STRING: return BE_SEM_STRING_BYTES;
    case OVSTAGE_SEMANTIC_POINT: return BE_SEM_POINT;
    case OVSTAGE_SEMANTIC_VECTOR: return BE_SEM_VECTOR;
    case OVSTAGE_SEMANTIC_NORMAL: return BE_SEM_NORMAL;
    case OVSTAGE_SEMANTIC_COLOR: return BE_SEM_COLOR;
    case OVSTAGE_SEMANTIC_QUATERNION: return BE_SEM_QUATERNION;
    case OVSTAGE_SEMANTIC_TEXTURE_COORDINATE: return BE_SEM_TEXTURE_COORDINATE;
    case OVSTAGE_SEMANTIC_TIME_CODE: return BE_SEM_TIME_CODE;
    case OVSTAGE_SEMANTIC_FRAME: return BE_SEM_FRAME;
    default: return BE_SEM_NONE;
    }
}

ovstage_attribute_semantic_t ovstage_sem_of(int be_sem) {
    switch (be_sem) {
    case BE_SEM_TOKEN_ID: return OVSTAGE_SEMANTIC_TOKEN_ID;
    case BE_SEM_PATH_ID: return OVSTAGE_SEMANTIC_RELATIONSHIP_PATH_ID;
    case BE_SEM_CONNECTION_ID: return OVSTAGE_SEMANTIC_CONNECTION_PATH_ID;
    case BE_SEM_MATRIX: return OVSTAGE_SEMANTIC_MATRIX;
    case BE_SEM_STRING_BYTES: return OVSTAGE_SEMANTIC_STRING;
    case BE_SEM_ASSET: return OVSTAGE_SEMANTIC_ASSET_PATH_ID;
    case BE_SEM_PATH_EXPRESSION_ID: return OVSTAGE_SEMANTIC_PATH_EXPRESSION_STRING;
    case BE_SEM_POINT: return OVSTAGE_SEMANTIC_POINT;
    case BE_SEM_VECTOR: return OVSTAGE_SEMANTIC_VECTOR;
    case BE_SEM_NORMAL: return OVSTAGE_SEMANTIC_NORMAL;
    case BE_SEM_COLOR: return OVSTAGE_SEMANTIC_COLOR;
    case BE_SEM_QUATERNION: return OVSTAGE_SEMANTIC_QUATERNION;
    case BE_SEM_TEXTURE_COORDINATE: return OVSTAGE_SEMANTIC_TEXTURE_COORDINATE;
    case BE_SEM_TIME_CODE: return OVSTAGE_SEMANTIC_TIME_CODE;
    case BE_SEM_FRAME: return OVSTAGE_SEMANTIC_FRAME;
    default: return OVSTAGE_SEMANTIC_NONE;
    }
}

bool prim_is_pickable(be_ctx* be, const std::string& path) {
    auto it = be->pickable_state.find(path);
    return it == be->pickable_state.end() || it->second;
}

bool sample_pick_rect(be_ctx* be, float l, float t, float r, float b,
                      std::vector<PickHitBE>* out, std::string* err) {
    out->clear();
    if (!be || !be->renderer) {
        *err = "Selection requires a renderer";
        return false;
    }
    const ovgl_pick_result_t* hits = nullptr;
    size_t hit_count = 0;
    if (ovgl_pick_rect_gpu(be->renderer, l, t, r, b, &hits, &hit_count).status != 0) {
        const ovx_string_t error = ovgl_get_last_error();
        *err = "GPU selection failed: " +
               std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0);
        return false;
    }
    out->reserve(hit_count);
    std::unordered_set<std::string> seen;
    for (size_t i = 0; i < hit_count; ++i) {
        if (!hits[i].hit) continue;
        const std::string path(hits[i].path);
        if (path.empty() || !prim_is_pickable(be, path) || !seen.insert(path).second)
            continue;
        PickHitBE hit;
        hit.path = path;
        hit.geometry_id = ovr_selection_geometry_id(be->renderer, i);
        std::copy_n(hits[i].world_pos, 3, hit.pos);
        out->push_back(std::move(hit));
    }
    return true;
}

bool publish_selection(be_ctx* be) {
    if (!be->sel_dirty) return true;
    ovr::ProviderSelection state;
    state.enabled = be->sel_enabled;
    state.width = uint32_t(be->sel_width);
    state.fillMode = uint32_t(be->sel_fill_mode);
    for (const auto& [path, group] : be->sel_groups) state.groups.emplace(path, group);
    for (const auto& [group, value] : be->sel_styles) {
        if (!group) continue;
        ovr::SelectionStyle style;
        style.group = group;
        std::copy_n(value.outline, 4, style.outline.begin());
        std::copy_n(value.fill, 4, style.fill.begin());
        state.styles.push_back(style);
    }
    if (ovr_set_selection(be->renderer, &state)) {
        const auto error = ovgl_get_last_error();
        set_be_err("Selection state: " + std::string(error.ptr ? error.ptr : "", error.ptr ? error.length : 0));
        return false;
    }
    be->sel_dirty = false;
    return true;
}

} // namespace ovr::provider::stage
