// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0

#include "direct_scene.h"
#include "transform_decode.h"
#include "frame_layout.h"
#include "visibility_dependencies.h"
#include "provider/source/visibility_input.h"
#include "provider/source/snapshot_records.h"
#include "provider/source/snapshot_column_read.h"
#include "provider/scene/transform_builder.h"

extern "C" {

bool direct_scene_enabled() {
    const char* setting = std::getenv("OVR_DIRECT_SCENE");
    return !setting || std::strcmp(setting, "0") != 0;
}


// Retain only ordered path/query identities; payloads never enter this cache.
bool prepare_source_path_query(ovstage_instance_t* stage, const std::vector<std::string>& paths,
                               MirrorWriteSlot& cache, const SourceQueryIdentity& identity) {
    auto* dictionary = ovstage_get_path_dictionary(stage);
    if (!dictionary) return false;
    if (cache.unusable) return false;
    if (!cache.matchesPaths(stage, dictionary, paths, identity)) {
        if (!clear_mirror_write_slot(&cache, "replace source read query")) return false;
        cache.owner = stage;
        cache.dictionary = dictionary;
        cache.paths = paths;
        std::vector<ovx_string_t> names;
        names.reserve(cache.paths.size());
        for (const auto& path : cache.paths) names.push_back(to_ovx(path));
        if (path_dictionary_create_path_list_from_strings(cache.dictionary, names.data(),
                names.size(), &cache.path_list).status != OVX_API_SUCCESS ||
            cache.path_list == OVX_INVALID_PRIMPATH_LIST) {
            (void)clear_mirror_write_slot(&cache, "failed source read list");
            return false;
        }
    }
    if (cache.query == OVSTAGE_INVALID_QUERY_HANDLE &&
        (ovstage_query_from_path_list(cache.owner, cache.path_list, &cache.query) != OVSTAGE_OK ||
         cache.query == OVSTAGE_INVALID_QUERY_HANDLE)) {
        (void)clear_mirror_write_slot(&cache, "failed source read query");
        return false;
    }
    // Generic verification with identical names need not discard a retained
    // proof. Any replacement cleared it before touching the native handles.
    if (identity && cache.identity != identity) cache.identity = identity;
    return true;
}

// Derived parents have no change stream: poll complete latest values and
// compare them anew before releasing the public read groups.
bool validate_parent_read(be_ctx* be, ovstage_ordinal_t ordinal) {
    const auto& binding = be->direct_bindings;
    auto& cache = be->direct_parent_paths;
    if (binding.paths.empty()) return !cache.unusable;
    if (!prepare_source_path_query(be->ext, binding.paths, cache, binding.path_identity)) return false;
    ParentReadValidation parents(binding.source_rows, binding.parent_ids, binding.source_ids);
    // Borrow the slot's query; its existing owner-aware reset/detach lifecycle
    // retires it. The generic decoder validates transport and row mappings.
    PullQuery query{cache.owner, cache.query, binding.paths.size()};
    PulledScene unused;
    std::set<std::string> attributes{"usd-parent"};
    return pull_scene(cache.owner, ordinal, &unused, nullptr, &attributes, true,
                      &query, &parents, false) && parents.complete();
}

// Qualification only: compare fresh native world values against the existing
// renderer interpretation. Derived values can change at a fixed payload ordinal.
bool verify_native_worlds(be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source,
                          const ovr::scene::TransformState& expected) {
    std::vector<std::string> paths;
    if (expected.worldOnly()) paths = be->native_world_paths.paths;
    else ovr::source::visitSnapshotRecords(source, [&](const std::string& path, const auto& columns) {
        const auto selected = ovr::source::selectTransforms([&](const char* name) { return columns.find(name); });
        if (selected.first || selected.second) paths.push_back(path);
    });
    if (paths.empty()) return true;
    auto& cache = be->native_world_paths;
    if (!prepare_source_path_query(be->ext, paths, cache)) return false;
    PullQuery query{cache.owner, cache.query, paths.size()};
    PulledScene actual;
    std::set<std::string> attributes{"omni:fabric:worldMatrix"};
    if (!pull_scene(cache.owner, ordinal, &actual, nullptr, &attributes, true, &query, nullptr, false))
        return false;
    double maximum = 0;
    for (const auto& path : paths) {
        const auto prim = actual.find(path);
        const auto* reference = expected.world(path);
        if (!reference || prim == actual.end() || !prim->second.count("omni:fabric:worldMatrix")) {
            set_be_err("Native world missing: " + path); return false;
        }
        const auto& column = prim->second.at("omni:fabric:worldMatrix");
        if (column.deleted || column.is_array || column.semantic != OVSTAGE_SEMANTIC_MATRIX ||
            column.dtype.code != kDLFloat || column.dtype.bits != 64 || column.dtype.lanes != 16 ||
            column.bytes.size() != sizeof(ovr::scene::Transform)) {
            set_be_err("Native world format refused: " + path); return false;
        }
        ovr::scene::Transform native;
        std::memcpy(native.data(), column.bytes.data(), sizeof(native));
        for (size_t i = 0; i < native.size(); ++i) {
            const double relative = std::abs(native[i] - (*reference)[i]) /
                (1 + std::max(std::abs(native[i]), std::abs((*reference)[i])));
            if (!std::isfinite(relative) || relative > 1e-10) {
                std::fprintf(stderr, "OVRNATIVEWORLD ordinal=%llu path=%s component=%zu native=%.17g renderer=%.17g\n",
                    static_cast<unsigned long long>(ordinal), path.c_str(), i, native[i], (*reference)[i]);
                set_be_err("Native world differs from renderer: " + path); return false;
            }
            maximum = std::max(maximum, relative);
        }
    }
    std::fprintf(stderr, "OVRNATIVEWORLD ordinal=%llu compared=%zu max-relative=%.17g mode=%s\n",
        static_cast<unsigned long long>(ordinal), paths.size(), maximum, expected.worldOnly()?"consumers":"hierarchy");
    return true;
}



void read_world_rows(PullQuery query, const WorldReadLayout& layout,
                    std::vector<ovr::scene::TransformEdit>& edits,
                    ovstage_ordinal_t ordinal) {
    // Nothing commits until all selected identities and payloads are checked.
    WorldRead read(layout, edits);
    PulledScene unused;
    std::set<std::string> attributes{kWorldMatrixAttribute};
    if (!pull_scene(query.owner, ordinal, &unused, nullptr, &attributes, true,
                    &query, &read, false) || !read.complete())
        throw std::runtime_error("Current consumer worlds unavailable or incomplete: " + g_be_err);
}

void read_consumer_worlds(PullQuery query, WorldConsumerBindings& binding,
                         ovstage_ordinal_t ordinal) {
#ifdef OVR_BUILD_NATIVE_FABRIC_READER
    const char* native = std::getenv("OVR_NATIVE_FABRIC_WORLD_READ");
    if (native && std::strcmp(native, "1") == 0) {
        if (!binding.fabric_reader) binding.fabric_reader = std::make_unique<FabricWorldReader>(binding.paths);
        if (binding.fabric_reader->read(query.owner, ordinal, binding.edits)) return;
    }
#endif
    read_world_rows(query, binding.layout, binding.edits, ordinal);
}

PreparedDirectTransforms prepare_consumer_worlds(be_ctx* be, ovstage_ordinal_t ordinal,
        const ovr::source::SceneReadContext& source, const char* const* products, size_t product_count,
        bool prefetched, bool selective_window,
        const std::map<std::string, std::vector<std::string>>& changes) {
    auto* dictionary = ovstage_get_path_dictionary(be->ext);
    const auto revision = ovr_world_consumer_revision(be->renderer);
    if (!dictionary || !revision || source.sourceStage() != be->ext || !source.hasCompleteSnapshot())
        throw std::runtime_error("World consumer coverage unavailable");
    std::set<std::string> cameras;
    for (size_t i=0;i<product_count;++i) {
        DerivedProduct product;
        std::string error;
        if (derive_render_product(source, products[i], "attached stage", &product, &error))
            cameras.insert(product.camera_path);
    }
    auto& binding = be->world_consumers;
    auto& cache = be->native_world_paths;
    const bool rebind = binding.owner != be->ext || binding.dictionary != dictionary ||
        binding.generation != be->direct_transforms.generation() ||
        binding.renderer_revision != revision || binding.cameras != cameras;
    if (rebind) {
        ovr::detail::WallProfile wall("world-bindings", ordinal);
        WorldConsumerBindings next;
        next.owner = be->ext;
        next.dictionary = dictionary;
        next.generation = be->direct_transforms.generation();
        next.renderer_revision = revision;
        next.cameras = cameras;
        auto required = cameras;
        const auto visit = [](void* user, const char* path) {
            if (!path || !*path) throw std::runtime_error("Missing world consumer path");
            static_cast<std::set<std::string>*>(user)->insert(path);
        };
        if (!ovr_visit_world_consumers(be->renderer, visit, &required))
            throw std::runtime_error("World consumer coverage unavailable");
        if (required.empty()) throw std::runtime_error("Empty world consumer set");
        wall.mark("consumers");
        next.paths.assign(required.begin(), required.end());
        next.path_identity = makeSourceQueryIdentity();
        std::vector<ovr::scene::TransformState::NodeId> consumers;
        consumers.reserve(next.paths.size());
        for (const auto& path : next.paths) {
            const auto node = be->direct_transforms.id(path);
            if (!source.containsSnapshotPrim(path) ||
                node == ovr::scene::TransformState::noParent)
                throw std::runtime_error("World consumer membership changed: " + path);
            ovr::scene::TransformEdit edit;
            edit.id = node;
            edit.authority = ovr::scene::Authority::World;
            next.edits.push_back(edit);
            consumers.push_back(node);
        }
        wall.mark("records");
        if (!prepare_source_path_query(be->ext, next.paths, cache, next.path_identity))
            throw std::runtime_error("World consumer query failed");
        wall.mark("query");
        std::vector<ovx_primpath_t> ids(next.paths.size());
        size_t count = 0;
        if (dictionary->vtable->get_paths_from_path_list(dictionary->context, cache.path_list,
                0, ids.size(), ids.data(), &count).status != OVX_API_SUCCESS ||
            count != ids.size())
            throw std::runtime_error("World consumer identities unavailable");
        next.layout = WorldReadLayout(std::move(ids));
        wall.mark("layout");
        next.selection = ovr::source::WorldSelection(be->direct_transforms, consumers);
        binding = std::move(next);
    }
    const char* profile = std::getenv("OVR_PROFILE_WORLD_READS");
    const bool profile_reads = profile && std::strcmp(profile, "1") == 0;
    if (selective_window && !rebind) {
        auto& roots = binding.changed_nodes;
        roots.clear();
        for (const auto& [path, attributes] : changes) {
            // Extent/simulation metadata does not change world transforms.
            // Unsupported attributes already refuse direct-scene admission.
            const bool transform = std::any_of(attributes.begin(), attributes.end(),
                [](const std::string& attribute) {
                    return is_transform_authority_column(attribute) ||
                        attribute == "omni:resetXformStack" || attribute == "omni:fabric:resetXformStack";
                });
            if (transform) roots.push_back(be->direct_transforms.id(path));
        }
        const auto rows = binding.selection.select(be->direct_transforms, roots);
        if (!binding.selected_path_identity ||
            !std::equal(rows.begin(), rows.end(), binding.selected_rows.begin(), binding.selected_rows.end())) {
            // A failed partial rebuild must force a complete retry, even when
            // selected_rows was already assigned before a later allocation.
            binding.selected_path_identity.reset();
            binding.selected_rows.assign(rows.begin(), rows.end());
            binding.selected_paths.clear();
            binding.selected_edits.clear();
            std::vector<ovx_primpath_t> ids;
            ids.reserve(rows.size());
            for (const auto row : rows) {
                binding.selected_paths.push_back(binding.paths[row]);
                binding.selected_edits.push_back(binding.edits[row]);
                ids.push_back(binding.layout.id(row));
            }
            binding.selected_layout = WorldReadLayout(std::move(ids));
            binding.selected_path_identity = makeSourceQueryIdentity();
        }
        if (!rows.empty()) {
            auto& selected_cache = be->selected_world_paths;
            if (!prepare_source_path_query(be->ext, binding.selected_paths, selected_cache,
                                            binding.selected_path_identity))
                throw std::runtime_error("Selected consumer query failed");
            read_world_rows({selected_cache.owner, selected_cache.query, rows.size()},
                binding.selected_layout, binding.selected_edits, ordinal);
        }
        if (profile_reads) std::fprintf(stderr,
            "OVRWORLDREAD ordinal=%llu mode=selected consumers=%zu read=%zu roots=%zu visited=%zu\n",
            static_cast<unsigned long long>(ordinal), binding.paths.size(), rows.size(),
            roots.size(), binding.selection.visitedCount());
        return PreparedDirectTransforms(ovr::scene::TransformTransaction::prepareWorlds(
            be->direct_transforms, be->direct_workspace, be->direct_transforms.generation(), binding.selected_edits));
    }
    // Verification and full-mirror reads share this query slot and may have
    // replaced it, so validate the slot even when the bindings remain current.
    if (!prepare_source_path_query(be->ext, binding.paths, cache, binding.path_identity))
        throw std::runtime_error("World consumer query failed");
    PullQuery query{cache.owner, cache.query, binding.paths.size()};
    // Matrices are scratch until the complete public read succeeds. A failed
    // or partial read never reaches the transform transaction; the next read
    // starts with fresh completeness tracking and overwrites every value.
    if (!prefetched || rebind) read_consumer_worlds(query, binding, ordinal);
    if (profile_reads) std::fprintf(stderr,
        "OVRWORLDREAD ordinal=%llu mode=full consumers=%zu read=%zu rebind=%u\n",
        static_cast<unsigned long long>(ordinal), binding.paths.size(), binding.paths.size(), unsigned(rebind));
    return PreparedDirectTransforms(ovr::scene::TransformTransaction::prepareWorlds(
        be->direct_transforms, be->direct_workspace, be->direct_transforms.generation(), binding.edits));
}

// Source identities for the committed transform graph (membership rows,
// expected parent tokens, dictionary ids). Bound once per graph generation;
// a full rebuild binds right after commit so the first trusted change does
// not pay it (DSX: ~1.3 s of binding plus the one-time complete validation).
void bind_direct_source(be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source) {
    const auto& state = be->direct_transforms;
    auto& binding = be->direct_bindings;
    auto* dictionary = ovstage_get_path_dictionary(be->ext);
    if (!dictionary || source.sourceStage() != be->ext || !source.hasCompleteSnapshot() ||
        source.snapshotPrimCount() != state.size())
        throw std::runtime_error("Transform membership changed; rebuild required");
    const bool bound_structure = binding.owner == be->ext && binding.dictionary == dictionary &&
        binding.generation == state.generation();
    if (!bound_structure) {
        ovr::detail::WallProfile wall("source-bindings", ordinal);
        DirectSourceBindings next;
        next.owner = be->ext;
        next.dictionary = dictionary;
        next.generation = state.generation();
        next.paths.reserve(state.size());
        next.nodes.reserve(state.size());
        next.parent_names.reserve(state.size());
        std::vector<std::string> by_id(state.size());
        std::vector<ovx_primpath_t> snapshot_ids;
        source.snapshotPrimPaths(next.paths, snapshot_ids);
        for (const auto& path : next.paths) {
            const auto id = state.id(path);
            if (id == ovr::scene::TransformState::noParent)
                throw std::runtime_error("Transform membership changed; rebuild required");
            by_id[id] = path;
            next.nodes.push_back(id);
        }
        next.path_identity = makeSourceQueryIdentity();
        // Intern expected parent identities once. Tokens are dictionary-lifetime
        // values; no borrowed hierarchy strings survive the result lease.
        for (const auto id : next.nodes) {
            const auto parent = state.parent(id);
            next.parent_names.push_back(parent == ovr::scene::TransformState::noParent ? "/" : by_id[parent]);
        }
        wall.mark("records");
        std::vector<ovx_string_t> names;
        names.reserve(state.size());
        for (const auto& path : next.parent_names) names.push_back(to_ovx(path));
        next.parent_tokens.resize(names.size());
        if (!names.empty() && path_dictionary_create_tokens_from_strings(dictionary, names.data(),
                names.size(), next.parent_tokens.data()).status != OVX_API_SUCCESS)
            throw std::runtime_error("Parent identity binding failed");
        for (const auto token : next.parent_tokens)
            if (token == OVX_INVALID_TOKEN) throw std::runtime_error("Invalid parent identity binding");
        wall.mark("parent-tokens");
        auto& ids = next.source_ids;
        const bool acquired_ids = snapshot_ids.size() == next.paths.size();
        ids = std::move(snapshot_ids);
        ids.resize(next.paths.size());
        // The initial public parent query already owns this exact ordered path
        // list. Recover its dictionary identities instead of tokenizing every
        // source and parent path again. A missing cache keeps the portable path.
        const auto& cached = be->direct_parent_paths;
        size_t count = 0;
        const bool reused = acquired_ids || (!cached.unusable && cached.owner == be->ext &&
            cached.dictionary == dictionary && cached.path_list != OVX_INVALID_PRIMPATH_LIST &&
            cached.paths == next.paths &&
            dictionary->vtable->get_paths_from_path_list(dictionary->context, cached.path_list,
                0, ids.size(), ids.data(), &count).status == OVX_API_SUCCESS && count == ids.size());
        if (!reused) {
            names.clear();
            for (const auto& path : next.paths) names.push_back(to_ovx(path));
            if (!names.empty() && dictionary->vtable->create_paths_from_strings(dictionary->context,
                    names.data(), names.size(), ids.data()).status != OVX_API_SUCCESS)
                throw std::runtime_error("Source path binding failed");
        }
        wall.mark("source-identities");
        std::vector<ovx_primpath_t> by_node(state.size());
        next.source_rows.reserve(ids.size());
        for (size_t i = 0; i < ids.size(); ++i) {
            if (!ids[i].raw_id || !next.source_rows.emplace(ids[i], i).second)
                throw std::runtime_error("Invalid parent/source path binding");
            by_node[next.nodes[i]] = ids[i];
        }
        next.parent_ids.resize(ids.size());
        for (size_t i = 0; i < ids.size(); ++i) {
            const auto parent = state.parent(next.nodes[i]);
            // Topology comes from the validated public hierarchy, never from
            // slash-separated names. Parentless roots emit no derived row.
            next.parent_ids[i] = parent == ovr::scene::TransformState::noParent ? ovx_primpath_t{} : by_node[parent];
            if (parent != ovr::scene::TransformState::noParent && !next.parent_ids[i].raw_id)
                throw std::runtime_error("Invalid parent path binding");
        }
        wall.mark("parent-identities");
        binding = std::move(next);
    }
}

void validate_direct_source(be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source,
                            bool owned_structure) {
    const auto& state = be->direct_transforms;
    auto& binding = be->direct_bindings;
    auto* dictionary = ovstage_get_path_dictionary(be->ext);
    if (!dictionary || source.sourceStage() != be->ext || !source.hasCompleteSnapshot() ||
        source.snapshotPrimCount() != state.size())
        throw std::runtime_error("Transform membership changed; rebuild required");
    const bool bound_structure = binding.owner == be->ext && binding.dictionary == dictionary &&
        binding.generation == state.generation();
    bind_direct_source(be, ordinal, source);
    // The exclusive producer attests that the entire window contains only
    // existing-prim transform values. With the same owner and graph generation,
    // both retained membership and parent bindings are already validated.
    // New bindings and ordinary updates still validate the complete source.
    if (owned_structure && bound_structure && !std::getenv("OVR_VERIFY_OWNED_STRUCTURE")) return;
    // Preserve complete membership validation, including equal-size replacements.
    if (const auto* numeric = source.numericSnapshot()) {
        for (const auto id : binding.source_ids)
            if (!numeric->contains_prim(id))
                throw std::runtime_error("Transform membership changed; rebuild required");
    } else {
        size_t row = 0;
        source.visitSnapshotPrims([&](const std::string& path, auto, auto*) {
            if (row >= binding.paths.size() || path != binding.paths[row++])
                throw std::runtime_error("Transform membership changed; rebuild required");
        });
    }
    // Parents are live stage state at this sealed ordinal, independent of
    // which snapshot view the caller interprets.
    if (binding.parents_validated_ordinal == ordinal) return;
    const char* parent_read = std::getenv("OVR_PARENT_READ");
    const bool force_hierarchy = parent_read && std::strcmp(parent_read, "0") == 0;
    if (!force_hierarchy && !binding.use_hierarchy_parent_read) {
        if (validate_parent_read(be, ordinal)) {
            binding.parents_validated_ordinal = ordinal;
            return;
        }
        // Retire this incomplete source for the current structure. Never
        // accept a transform without validating every parent below.
        binding.use_hierarchy_parent_read = true;
    }
    if (!read_source_parents_to<true>(be->ext, ordinal, binding.paths,
            [&](size_t i, const ovr::source::TokenOrString* parent) {
                bool same = false;
                if (!parent) same = state.parent(binding.nodes[i]) == ovr::scene::TransformState::noParent;
                else if (!ovr::source::namesString(*parent)) same = parent->token == binding.parent_tokens[i];
                else same = parent->string.ptr &&
                    std::string_view(parent->string.ptr, parent->string.length) == binding.parent_names[i];
                if (!same) {
                    throw std::runtime_error("Parent changed; rebuild required");
                }
            }, &be->direct_parent_paths))
        throw std::runtime_error("Native parent validation failed: " + g_be_err);
    binding.parents_validated_ordinal = ordinal;
}

PreparedDirectTransforms rebuild_snapshot_transforms(be_ctx* be,
        const ovr::source::SceneReadContext& source, const ovr::source::NativeInstances& instances) {
    if (source.sourceStage() != be->ext) throw std::invalid_argument("Transform rebuild source mismatch");
    ovr::detail::WallProfile profile("transform-rebuild", source.readOrdinal());
    std::vector<std::string> paths;
    std::vector<ovx_primpath_t> ids;
    source.snapshotPrimPaths(paths, ids);
    profile.mark("membership");
    ovr::scene::TransformBuilder builder(be->direct_transforms, paths);
    profile.mark("graph-storage");
    std::optional<ovr::source::NumericTransformInputs> numeric;
    if (source.numericSnapshot()) numeric.emplace(source);
    if (!read_source_parents_to(be->ext, source.readOrdinal(), paths, [&](size_t row, std::string_view parent) {
        const auto& path = paths[row];
        ovr::scene::TransformValue input;
        if (numeric) numeric->decode(path, ids.at(row), instances.is_proxy(path), input);
        else ovr::source::decodeSnapshotTransform(source, path, instances.is_proxy(path), input);
        builder.set(row, parent, input);
    }, &be->direct_parent_paths, ids))
        throw std::runtime_error("Native parent/input read failed: " + g_be_err);
    profile.mark("parents-and-inputs");
    auto prepared = std::move(builder).finish();
    profile.mark("compose");
    return PreparedDirectTransforms(std::move(prepared));
}

} // extern "C"

// C++ linkage, as direct_scene.h declares it.
std::optional<PreparedDirectTransforms> prepare_direct_transforms(
        be_ctx* be, ovstage_ordinal_t ordinal, const ovr::source::SceneReadContext& source,
        const std::map<std::string, std::vector<std::string>>& changes,
        const ovr::source::NativeInstances& instances, bool full,
        const SourcePathIds* source_path_ids, bool owned_structure) {
    // Transform interpretation is required even when the incremental bypass
    // is disabled: canonical SDK worlds do not resolve renderer aliases such
    // as localMatrix/worldMatrix. Keep that correctness state, but drop bypass
    // admission provenance across intervening material/resource edits.
    if (!direct_scene_enabled()) {
        be->direct_layouts.clear();
        be->direct_layout_pool.clear();
        be->direct_layout_owner = nullptr;
        be->direct_layout_dictionary = nullptr;
        be->transform_updates.reset();
    }
    ovr::detail::WallProfile profile("transform-prepare", ordinal);
    try {
        if (source.sourceStage() != be->ext || source.readOrdinal() != ordinal || !source.hasCompleteSnapshot())
            throw std::invalid_argument("Transform preparation requires matching complete snapshot");
        const bool rebuild = full || !be->direct_transforms_valid || be->direct_transforms.worldOnly();

        if (!rebuild) {
            validate_direct_source(be, ordinal, source, owned_structure);
            profile.mark("source-validation");
            auto& edits = be->direct_edits;
            edits.clear();
            edits.reserve(changes.size());
            std::optional<ovr::source::NumericTransformInputs> numeric;
            for (const auto& [path, attributes] : changes) {
                bool write = false;
                for (const auto& attribute : attributes)
                    write |= is_transform_authority_column(attribute) ||
                        attribute == "omni:resetXformStack" || attribute == "omni:fabric:resetXformStack";
                if (!write) continue;
                ovr::scene::TransformEdit edit;
                edit.id = be->direct_transforms.id(path);
                if (edit.id == ovr::scene::TransformState::noParent)
                    throw std::runtime_error("Changed transform missing from source");
                if (source.numericSnapshot()) {
                    const auto columns = source.numericRecord(path);
                    if (!columns) throw std::runtime_error("Changed transform missing from source");
                    if (!numeric) numeric.emplace(source);
                    numeric->decode(path, *columns, instances.is_proxy(path), edit);
                } else {
                    const auto* columns = source.snapshotColumns(path);
                    if (!columns) throw std::runtime_error("Changed transform missing from source");
                    decode_direct_transform(path, *columns, instances, edit);
                }
                edits.push_back(edit);
            }
            profile.mark("edits");
            auto update = ovr::scene::TransformTransaction::prepare(be->direct_transforms,
                be->direct_workspace, be->direct_bindings.generation, edits);
            profile.mark("compose");

            return PreparedDirectTransforms(std::move(update), true);
        }
        if (source_path_ids && source_path_ids->owner == be->ext)
            return rebuild_snapshot_transforms(be, source.withSourceIdentities(*source_path_ids), instances);
        return rebuild_snapshot_transforms(be, source, instances);

    } catch (const std::exception& error) {
        std::fprintf(stderr, "OVRDIRECT refused ordinal=%llu reason=%s\n",
            static_cast<unsigned long long>(ordinal), error.what());
        be->direct_transforms_valid = false;
        return {};
    }
}

extern "C" {
ovr::scene::VisibilityState prepare_direct_visibility(be_ctx* be,
        const ovr::source::SceneReadContext& source, const ovr::scene::TransformState& transforms) {
    ovr::detail::WallProfile profile("visibility-prepare", transforms.generation());
    if (source.sourceStage() != be->ext) throw std::invalid_argument("Visibility source mismatch");
    auto next = be->direct_visibility.prepare(transforms.size(), transforms.generation(), [&](const auto& accept) {
        ovr::source::visitSnapshotVisibility(source, transforms, accept);
        profile.mark("populate");
    });
    profile.mark("resolve");
    return next;
}

bool compare_direct_transforms(be_ctx* be, ovstage_ordinal_t ordinal,
        std::optional<PreparedDirectTransforms>& candidate, std::optional<ovr::scene::VisibilityState>& visibility) {
    if (!candidate) return true;
    if (be->direct_bypass_active || !std::getenv("OVR_VERIFY_DIRECT_SCENE")) {
        candidate->commit(be->direct_transforms);
        if (visibility) be->direct_visibility = std::move(*visibility);
        be->direct_transforms_valid = true;
        return true;
    }
    struct Compare {
        const ovr::scene::TransformState& state;
        size_t compared = 0, missing = 0, mismatched = 0, bounds = 0, bad_bounds = 0;
        double max_relative = 0;
    } compare{candidate->view()};
    const auto visit = [](void* user, const char* path, const double* actual,
            const float* local_lo, const float* local_hi, const float* actual_lo, const float* actual_hi, bool compare_bounds) {
        auto& c = *static_cast<Compare*>(user);
        const auto* expected = c.state.world(path);
        if (!expected) { ++c.missing; return; }
        ++c.compared;
        bool mismatch = false;
        for (size_t i = 0; i < 16; ++i) {
            const double relative = std::abs((*expected)[i] - actual[i]) /
                (1 + std::max(std::abs((*expected)[i]), std::abs(actual[i])));
            c.max_relative = std::max(c.max_relative, relative);
            if (!std::isfinite(relative) || relative > 1e-10) {
                mismatch = true;
                if (c.mismatched < 2) std::fprintf(stderr,
                    "OVRDIRECT difference path=%s component=%zu expected=%.17g actual=%.17g\n",
                    path, i, (*expected)[i], actual[i]);
            }
        }
        c.mismatched += mismatch;
        if (compare_bounds) {
            ++c.bounds;
            const auto bounds = ovr::scene::transformedBounds(local_lo, local_hi, *expected);
            bool bad = false;
            for (size_t i = 0; i < 3; ++i)
                bad |= bounds.min[i] != actual_lo[i] || bounds.max[i] != actual_hi[i];
            c.bad_bounds += bad;
            if (bad && c.bad_bounds <= 2) std::fprintf(stderr, "OVRDIRECT bounds-difference path=%s\n", path);
        }
    };
    const int ready = ovr_visit_scene_transforms(be->renderer, visit, &compare);
    std::fprintf(stderr, "OVRDIRECT ordinal=%llu ready=%d nodes=%zu compared=%zu missing=%zu mismatched=%zu bounds=%zu bad-bounds=%zu max-relative=%.17g\n",
        static_cast<unsigned long long>(ordinal), ready, candidate->view().size(), compare.compared,
        compare.missing, compare.mismatched, compare.bounds, compare.bad_bounds, compare.max_relative);
    if (!ready || compare.missing || compare.mismatched || compare.bad_bounds) {
        be->direct_transforms_valid = false;
        return false;
    }
    candidate->commit(be->direct_transforms);
    if (visibility) be->direct_visibility = std::move(*visibility);
    be->direct_transforms_valid = true;
    return true;
}


} // extern "C"

// C++ linkage, as direct_scene.h declares it.
be_ctx::DirectLayout direct_layout(const ovr::source::ColumnValueView& c) {
    return {c.dtype.code,c.dtype.bits,c.dtype.lanes,c.semantic,c.is_array,c.bytes().size()};
}

extern "C" {
bool resolved_native_xform_metadata(const ovr::source::SnapshotRecordColumns& columns,
                                    const std::string& attribute) {
    if (attribute != "xformOpOrder" && attribute.rfind("xformOp:", 0) != 0) return false;
    // Only a complete native CPU-hierarchy window may use this rule. Its
    // canonical matrices already include the authored op stack; retain the
    // authored columns as metadata instead of reinterpreting the entire scene.
    for (const char* name : {"omni:fabric:localMatrix", "omni:fabric:worldMatrix"}) {
        const auto found = columns.find(name);
        if (!found) return false;
        const auto& c = *found;
        if (c.deleted || c.is_array || c.dtype.code != kDLFloat || c.dtype.bits != 64 ||
            c.dtype.lanes != 16 || c.semantic != OVSTAGE_SEMANTIC_MATRIX ||
            ovr::source::columnBytes(c).size() != 16 * sizeof(double)) return false;
    }
    return true;
}

static bool admitted_runtime_control(const be_ctx* be, std::optional<ovr::source::ColumnValueView> column,
        const std::string& path, const std::string& attr,
        const char* const* products, size_t product_count) {
    if (!column || column->deleted) return false;
    if (attr == "resolution") {
        for (size_t i = 0; i < product_count; ++i)
            if (path == products[i]) return true;
    }
    // Any existing prim can acquire its first runtime transform. This changes
    // transform authority, not geometry/material membership. A canonical local
    // must already exist; normal transform preparation validates hierarchy and
    // resolves affected consumers (including descendants) before publication.
    if (attr == "omni:xform" && be->has_attr(path, kLocalMatrixAttribute)) {
        const auto prior = be->direct_layouts.find(path);
        if (prior != be->direct_layouts.end() && prior->second.count(attr)) return false;
        const auto& value = *column;
        if (value.is_array || value.dtype.code != kDLFloat ||
            value.dtype.bits != 64 || value.dtype.lanes != 16 ||
            value.semantic != OVSTAGE_SEMANTIC_MATRIX ||
            ovr::source::columnBytes(value).size() != 16 * sizeof(double)) return false;
        std::array<double,16> matrix;
        std::memcpy(matrix.data(),ovr::source::columnBytes(value).data(),sizeof(matrix));
        return ovr::scene::finiteMatrix(matrix);
    }
    return false;
}

bool admit_direct_changes(be_ctx* be, const ovr::source::SceneReadContext& source,
        const std::map<std::string,std::vector<std::string>>& changes,
        path_dictionary_instance_t* dictionary, bool resolved_native,
        const char* const* products, size_t product_count) {
    if (source.sourceStage() != be->ext || !source.hasCompleteSnapshot() ||
        be->direct_layout_owner != be->ext || be->direct_layout_dictionary != dictionary ||
        source.snapshotPrimCount() != be->direct_layouts.size()) return false;
    const char* setting = std::getenv("OVR_CACHED_SCENE_ADMISSION");
    const bool reference = setting && std::strcmp(setting, "0") == 0;
    const auto refuse = [](const std::string& path, const std::string& attribute, const char* reason) {
        if (std::getenv("OVR_PROFILE_SOURCE_ADMISSION"))
            std::fprintf(stderr,"OVRDIRECTADMISSION path=%s attribute=%s reason=%s\n",
                         path.c_str(),attribute.c_str(),reason);
        return false;
    };
    using Kind = be_ctx::DirectEditKind;
    ovr::source::SnapshotRecordReader records(source);
    for (const auto& [path, attrs] : changes) {
        const auto old = be->direct_layouts.find(path);
        if (old == be->direct_layouts.end()) return false;
        bool accepted = false;
        const bool found = records.visit(path, [&](const ovr::source::SnapshotRecordColumns& columns) {
            accepted = [&] {
                bool matrix = false;
                for (const auto& attr : attrs) {
                    const auto next = columns.find(attr.c_str());
                    if (admitted_runtime_control(be, next, path, attr, products, product_count)) continue;
                    const auto prior = old->second.find(attr);
                    if (prior == old->second.end()) return refuse(path,attr,"new-attribute");
                    if (!next || next->deleted) return refuse(path,attr,"deleted-attribute");
                    if (prior->second.layout != direct_layout(*next)) return refuse(path,attr,"layout");
                    if (reference) {
                        const bool bounds = (attr == "extent" || attr == "_worldExtent") &&
                            is_parameter_metadata_refreshable_column(columns, dictionary, attr);
                        if (!is_transform_authority_column(attr) && !is_simulation_only_column(attr) && !bounds &&
                            attr != "omni:resetXformStack" && attr != "omni:fabric:resetXformStack" &&
                            !(resolved_native && resolved_native_xform_metadata(columns, attr))) return false;
                        matrix |= is_transform_authority_column(attr);
                    } else {
                        if (prior->second.kind == Kind::Unsupported &&
                            !(resolved_native && resolved_native_xform_metadata(columns, attr)))
                            return refuse(path,attr,"kind");
                        matrix |= prior->second.kind == Kind::Matrix;
                    }
                }
                // Check canonical metadata once per changed prim. New local
                // authority still requires full preparation before publication.
                // A native instance proxy has no local of its own: the direct
                // decode takes its world, as it selects proxy world authority.
                if (matrix && !be->has_attr(path, kLocalMatrixAttribute) &&
                    !(be->attached_native_instances_valid && be->attached_native_instances.is_proxy(path)))
                    return refuse(path,kLocalMatrixAttribute,"missing-canonical-local");
                return true;
            }();
        });
        if (!found || !accepted) return false;
    }
    return true;
}




}
