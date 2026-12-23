// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include <string_view>
#include <unordered_set>
#include "scene_sync.h"
#include "provider/source/transform_input.h"
#include "provider/source/scene_attributes.h"

namespace ovr::provider::stage {

bool is_transform_column(const std::string& attr) {
    return attr == "worldMatrix" || attr == "localMatrix" ||
           attr == "omni:xform" || attr == "xformOpOrder" ||
           attr == "omni:fabric:localMatrix" ||
           attr == "omni:fabric:worldMatrix" ||
           attr.rfind("xformOp:", 0) == 0;
}

bool path_is_ancestor_or_self(const std::string& ancestor,
                              const std::string& path) {
    return ancestor == path ||
           (!ancestor.empty() && ancestor != "/" &&
            path.size() > ancestor.size() &&
            path.compare(0, ancestor.size(), ancestor) == 0 &&
            path[ancestor.size()] == '/');
}

std::optional<std::vector<std::string>> transform_change_roots(
        const PulledScene& delta, size_t limit) {
    // Count the limit against minimal roots: a population update writes
    // world columns for every descendant of a moving prim (factory: 6,069
    // changed prims below ~250 animated roots), which says nothing about how
    // many subtrees the window touches. Descendants of a root already kept
    // are skipped; names sorting between "/a" and "/a/" (e.g. "/a-b") mean a
    // subtree is not always contiguous, so look ancestors up by prefix.
    std::vector<std::string> roots;
    std::unordered_set<std::string_view> kept;
    const auto below_kept = [&](const std::string& path) {
        for (size_t slash = path.rfind('/'); slash != std::string::npos && slash > 0;
             slash = path.rfind('/', slash - 1))
            if (kept.count(std::string_view(path.data(), slash))) return true;
        return false;
    };
    for (const auto& [path, columns] : delta) {
        bool transform = false;
        for (const auto& [attribute, column] : columns) {
            // Deletions and structure (including resetXformStack, reparenting
            // proxies, visibility/purpose) are outside a subtree value bound.
            if (column.deleted) return std::nullopt;
            if (is_transform_column(attribute) ||
                ovr::source::transformSceneAttribute(attribute)) {
                transform = true;
                continue;
            }
            for (const char* field : ovr::source::sceneStructureAttributes)
                if (attribute == field) return std::nullopt;
        }
        if (!transform) continue;
        if (path.empty() || path == "/" || path[0] != '/') return std::nullopt;
        if (below_kept(path)) continue;
        if (roots.size() == limit) return std::nullopt;
        roots.push_back(path);
        // Keys view the delta's own strings, which outlive this call.
        kept.insert(std::string_view(path));
    }
    return roots;
}

bool transform_window_affects_lights(
    const ovr::source::SceneReadContext& source,
    path_dictionary_instance_t* dictionary,
    const std::map<std::string, std::vector<std::string>>& changes) {
    if (!dictionary || !source.hasCompleteSnapshot()) return true;
    std::vector<std::string> changed_paths;
    for (const auto& changed : changes) {
        if (std::any_of(changed.second.begin(), changed.second.end(), is_transform_column))
            changed_paths.push_back(changed.first);
    }
    if (changed_paths.empty()) return false;

    return !source.visitSnapshotPrimsWhile([&](const auto& path, auto, const auto* columns) {
        // Population bookkeeping can carry an invalid type sentinel.
        if (path.rfind("/__ovstage_", 0) == 0) return true;
        std::optional<ovr::source::ColumnValueView> type_column;
        if (columns) {
            const auto found = columns->find("usd-prim-type");
            if (found != columns->end()) type_column = ovr::source::ColumnValueView(found->second);
        } else type_column = source.snapshotValue(path, "usd-prim-type");
        if (!type_column || type_column->deleted) return true;
        if (type_column->bytes().size() != sizeof(uint64_t)) return false;
        std::string type;
        if (!dict_token_string(dictionary, load_u64_at(type_column->bytes().data()), &type)) return false;
        if (type != "DistantLight" && type != "RectLight" &&
            type != "SphereLight" && type != "DomeLight") return true;
        return std::none_of(changed_paths.begin(), changed_paths.end(),
            [&](const auto& changed) { return path_is_ancestor_or_self(changed, path); });
    });
}

bool partial_refresh_enabled() {
    static const bool on = [] {
        const char* e = std::getenv("OVGL_PARTIAL_REFRESH");
        return !(e && e[0] == '0');
    }();
    return on;
}

void refresh_transforms_for_delta(ovgl_renderer_t* renderer,
                                  ovstage_ordinal_t render_ordinal,
                                  const PulledScene& delta, bool bounded) {
    if (!partial_refresh_enabled()) {
        (void)ovgl_refresh_transforms(renderer, render_ordinal);
        return;
    }
    std::vector<const char*> paths;
    paths.reserve(delta.size());
    for (const auto& prim : delta) paths.push_back(prim.first.c_str());
    /* An empty delta is the classifier asserting nothing moved in this window
     * (both lanes reach the fast path that way when the ordinal did not
     * advance): refresh nothing, publish the ordinal. */
    (void)(bounded ? ovgl_refresh_transforms_bounded : ovgl_refresh_transforms_partial)(
        renderer, render_ordinal, paths.empty() ? nullptr : paths.data(), paths.size());
}

int refresh_transforms_for_changed_paths(
        ovgl_renderer_t* renderer, ovstage_ordinal_t render_ordinal,
        const std::map<std::string, std::vector<std::string>>& changes, bool bounded) {
    if (!partial_refresh_enabled())
        return ovgl_refresh_transforms(renderer, render_ordinal).status;
    std::vector<const char*> paths;
    paths.reserve(changes.size());
    for (const auto& changed : changes) paths.push_back(changed.first.c_str());
    return (bounded ? ovgl_refresh_transforms_bounded : ovgl_refresh_transforms_partial)(
        renderer, render_ordinal, paths.empty() ? nullptr : paths.data(), paths.size()).status;
}

const PulledColumn* pick_local_authority(
        const PulledColumns& cols) {
    return pick_local_authority_at(map_lookup(cols));
}

const PulledColumn* pick_local_authority(const AuthorityView& cols) {
    return pick_local_authority_at([&cols](const char* name) { return cols.find(name); });
}

const PulledColumn* pick_world_authority(
        const PulledColumns& cols) {
    return pick_world_authority_at(map_lookup(cols));
}

const PulledColumn* pick_world_authority(const AuthorityView& cols) {
    return pick_world_authority_at([&cols](const char* name) { return cols.find(name); });
}

bool reuse_authority_lookups() {
    static const bool enabled = [] {
        const char* setting = std::getenv("OVR_REUSE_AUTHORITY_LOOKUPS");
        return !setting || std::strcmp(setting, "0") != 0;
    }();
    return enabled;
}

const PulledColumn* newer_world_authority(const PulledColumn* local,
        const PulledColumn* world, bool native_proxy) {
    return ovr::source::worldAuthority(local, world, native_proxy);
}

const PulledColumn* pick_newer_world_authority(const PulledColumns& cols,
                                              bool native_proxy) {
    return pick_newer_world_authority_in(cols, native_proxy);
}

const PulledColumn* pick_newer_world_authority(const AuthorityView& cols,
                                               bool native_proxy) {
    return pick_newer_world_authority_in(cols, native_proxy);
}

const PulledColumn* matching_reset_world(
        const PulledColumns& cols,
        const PulledColumn* local, const PulledColumn* world) {
    return ovr::source::matchingResetWorld(map_lookup(cols), local, world);
}

const PulledColumn* matching_reset_world(const PulledColumns& cols,
                                          const PulledColumn* local) {
    return matching_reset_world(cols, local, pick_world_authority(cols));
}

bool finite_affine_matrix(const PulledColumn* column, WorldMatrix* out) {
    if (!column || column->deleted || column->is_array ||
        column->semantic != OVSTAGE_SEMANTIC_MATRIX ||
        column->dtype.code != kDLFloat || column->dtype.bits != 64 ||
        column->dtype.lanes != 16 || column->bytes.size() != sizeof(*out)) return false;
    std::memcpy(out->data(), column->bytes.data(), sizeof(*out));
    for (double v : *out) if (!std::isfinite(v)) return false;
    return (*out)[3] == 0 && (*out)[7] == 0 && (*out)[11] == 0 && (*out)[15] == 1;
}

bool known_reset_value(const PulledColumns& columns, bool* value) {
    return ovr::source::knownReset(map_lookup(columns), value);
}

OvrTransformPair ovr_select_transforms(const PulledColumns& columns) {
    return ovr::source::selectTransforms(map_lookup(columns));
}

OvrTransformPair ovr_selected_transforms(const PulledColumns& columns,
                                        const OvrTransformSelections* selections) {
    if (selections) {
        const auto found = selections->find(&columns);
        if (found != selections->end()) return found->second;
    }
    return ovr_select_transforms(columns);
}

bool nonreset_world_pair(const PulledColumns& columns,
                         const PulledColumn* local, const PulledColumn* world) {
    bool reset = true;
    WorldMatrix a{}, b{};
    return local && world && local->ordinal >= world->ordinal &&
           known_reset_value(columns, &reset) && !reset &&
           finite_affine_matrix(local, &a) && finite_affine_matrix(world, &b);
}

bool nonreset_world_pair(const PulledColumns& columns) {
    return nonreset_world_pair(columns, pick_local_authority(columns), pick_world_authority(columns));
}

WorldMatrix world_identity() {
    WorldMatrix m{};
    m[0] = m[5] = m[10] = m[15] = 1;
    return m;
}

WorldMatrix world_product(const WorldMatrix& a, const WorldMatrix& b) {
    WorldMatrix out{};
    for (size_t r = 0; r < 4; ++r)
        for (size_t c = 0; c < 4; ++c)
            for (size_t k = 0; k < 4; ++k) out[r*4+c] += a[r*4+k] * b[k*4+c];
    return out;
}

bool world_close(const WorldMatrix& a, const WorldMatrix& b) {
    for (size_t i = 0; i < a.size(); ++i)
        if (!std::isfinite(a[i]) || !std::isfinite(b[i]) ||
            std::abs(a[i] - b[i]) > 1e-10 * (1.0 + std::max(std::abs(a[i]), std::abs(b[i]))))
            return false;
    return true;
}

bool inverse_parent_world(const WorldMatrix& matrix, WorldMatrix* inverse) {
    double rows[4][8]{};
    double norm = 0;
    for (size_t r = 0; r < 4; ++r) {
        double sum = 0;
        for (size_t c = 0; c < 4; ++c) { rows[r][c] = matrix[r*4+c]; sum += std::abs(rows[r][c]); }
        norm = std::max(norm, sum);
        rows[r][r+4] = 1;
    }
    for (size_t c = 0; c < 4; ++c) {
        size_t pivot = c;
        for (size_t r = c+1; r < 4; ++r)
            if (std::abs(rows[r][c]) > std::abs(rows[pivot][c])) pivot = r;
        if (rows[pivot][c] == 0 || !std::isfinite(rows[pivot][c])) return false;
        if (pivot != c) for (size_t k = 0; k < 8; ++k) std::swap(rows[pivot][k], rows[c][k]);
        const double scale = rows[c][c];
        for (size_t k = 0; k < 8; ++k) rows[c][k] /= scale;
        for (size_t r = 0; r < 4; ++r) if (r != c) {
            const double factor = rows[r][c];
            for (size_t k = 0; k < 8; ++k) rows[r][k] -= factor * rows[c][k];
        }
    }
    double inverse_norm = 0;
    for (size_t r = 0; r < 4; ++r) {
        double sum = 0;
        for (size_t c = 0; c < 4; ++c) {
            const double v = rows[r][c+4];
            if (!std::isfinite(v)) return false;
            (*inverse)[r*4+c] = v; sum += std::abs(v);
        }
        inverse_norm = std::max(inverse_norm, sum);
    }
    // This is an admission bound, not an alternative singular-matrix policy.
    return std::isfinite(norm * inverse_norm) && norm * inverse_norm <= 1e12 &&
           world_close(world_product(matrix, *inverse), world_identity());
}

bool read_source_parents(ovstage_instance_t* stage, ovstage_ordinal_t ordinal,
                         const std::vector<std::string>& paths, SourceParents* parents, MirrorWriteSlot* cache,
                         std::span<const ovx_primpath_t> path_ids) {
    const char* proof_map_setting = std::getenv("OVR_SORTED_PROOF_MAPS");
    const bool sorted_proof_maps = !proof_map_setting || std::strcmp(proof_map_setting, "0") != 0;
    return read_source_parents_to(stage, ordinal, paths,
        [&](size_t i, std::string_view value) {
            std::string parent(value);
            if (sorted_proof_maps) parents->insert_or_assign(parents->end(), paths[i], std::move(parent));
            else (*parents)[paths[i]] = std::move(parent);
        }, cache, path_ids);
}

bool is_transform_authority_column(const std::string& name) {
    return name == "localMatrix" || name == "omni:fabric:localMatrix" ||
           name == "omni:xform" || name == "worldMatrix" ||
           name == "omni:fabric:worldMatrix";
}

bool transform_authority_changed(
        const PulledColumns& before,
        const PulledColumns& changes,
        bool complete_snapshot, bool native_proxy) {
    // Range reads contain only changed columns, so the new authority set is
    // `changes` laid over `before`. A full snapshot already carries the
    // complete set. Either way this is a LOOKUP, not a merge: see AuthorityView
    // for what materializing it used to cost.
    const char* selection_setting = std::getenv("OVR_AUTHORITY_SELECTION_CACHE");
    if (!selection_setting || std::strcmp(selection_setting, "0") != 0) {
        if (!complete_snapshot && std::none_of(changes.begin(), changes.end(),
                [](const auto& entry) { return is_transform_authority_column(entry.first); }))
            return false; // This partial overlay cannot change transform selection.
        // Read each spelling once from each map. Fixed string keys avoid
        // allocating temporary strings for the longer Fabric names. A missing
        // delta entry reuses the exact old pointer; a tombstone overrides it.
        static const std::string names[] = {
            "localMatrix", "omni:fabric:localMatrix", "omni:xform",
            "omni:fabric:worldMatrix", "worldMatrix"};
        const PulledColumn* old_local = nullptr;
        const PulledColumn* new_local = nullptr;
        const PulledColumn* old_world = nullptr;
        const PulledColumn* new_world = nullptr;
        for (size_t i = 0; i < std::size(names); ++i) {
            const auto old = before.find(names[i]);
            const auto change = changes.find(names[i]);
            const PulledColumn* old_value = old == before.end() ? nullptr : &old->second;
            const PulledColumn* new_value = change != changes.end() ? &change->second
                : complete_snapshot ? nullptr : old_value;
            auto select = [](const PulledColumn* value, const PulledColumn*& best) {
                if (value && !value->deleted && (!best || value->ordinal >= best->ordinal))
                    best = value;
            };
            select(old_value, i < 3 ? old_local : old_world);
            select(new_value, i < 3 ? new_local : new_world);
        }
        old_world = newer_world_authority(old_local, old_world, native_proxy);
        new_world = newer_world_authority(new_local, new_world, native_proxy);
        if (bool(old_world) != bool(new_world)) return true;
        const PulledColumn* old_value = old_world ? old_world : old_local;
        const PulledColumn* new_value = new_world ? new_world : new_local;
        if (!old_value || !new_value) return bool(old_value) != bool(new_value);
        return !pulled_columns_equal(*old_value, *new_value);
    }
    const AuthorityView after = complete_snapshot ? AuthorityView(changes)
                                                  : AuthorityView(before, changes);
    const bool reuse = reuse_authority_lookups();
    const PulledColumn* old_local = reuse ? pick_local_authority(before) : nullptr;
    const PulledColumn* new_local = reuse ? pick_local_authority(after) : nullptr;
    const PulledColumn* old_world = reuse
        ? newer_world_authority(old_local, pick_world_authority(before), native_proxy)
        : pick_newer_world_authority(before, native_proxy);
    const PulledColumn* new_world = reuse
        ? newer_world_authority(new_local, pick_world_authority(after), native_proxy)
        : pick_newer_world_authority(after, native_proxy);
    // Local and world matrices are different input spaces even when their
    // bytes match. Keep the existing selector's ordinal and tie semantics.
    if (bool(old_world) != bool(new_world)) return true;
    const PulledColumn* old_value = old_world ? old_world : reuse ? old_local : pick_local_authority(before);
    const PulledColumn* new_value = new_world ? new_world : reuse ? new_local : pick_local_authority(after);
    if (!old_value || !new_value) return bool(old_value) != bool(new_value);
    return !pulled_columns_equal(*old_value, *new_value);
}

bool can_refresh_reset_xform_stack(const PulledColumns& columns, const std::string& attribute, bool native_proxy) {
    return can_refresh_reset_xform_stack(ovr::source::SnapshotRecordColumns(columns), attribute, native_proxy);
}

bool can_refresh_reset_xform_stack(
        const ovr::source::SnapshotRecordColumns& columns,
        const std::string& attribute, bool native_proxy) {
    if ((attribute != "omni:resetXformStack" &&
         attribute != "omni:fabric:resetXformStack"))
        return false;
    const auto reset = columns.find(attribute.c_str());
    if (!reset) return false;
    const auto& flag = *reset;
    if (flag.deleted || flag.is_array || flag.semantic != OVSTAGE_SEMANTIC_NONE ||
        (flag.dtype.code != kDLBool && flag.dtype.code != kDLUInt) ||
        flag.dtype.bits != 8 || flag.dtype.lanes != 1 ||
        ovr::source::columnBytes(flag).size() != 1 || ovr::source::columnBytes(flag)[0] > 1)
        return false;
    const auto selected = ovr::source::selectTransforms([&](const char* name) { return columns.find(name); });
    auto local = ovr::source::worldAuthority(selected.first, selected.second, native_proxy);
    if (!local) local = selected.first;
    if (!local || local->deleted || local->is_array || local->semantic != OVSTAGE_SEMANTIC_MATRIX ||
        local->dtype.code != kDLFloat || local->dtype.bits != 64 ||
        local->dtype.lanes != 16 || ovr::source::columnBytes(*local).size() != 16 * sizeof(double))
        return false;
    for (size_t component = 0; component < 16; ++component) {
        double value;
        std::memcpy(&value, ovr::source::columnBytes(*local).data() + component * sizeof(double), sizeof(value));
        if (!std::isfinite(value)) return false;
    }
    return true;
}

} // namespace ovr::provider::stage
