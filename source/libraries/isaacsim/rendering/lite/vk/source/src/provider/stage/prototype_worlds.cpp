// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "prototype_worlds.h"
#include "transform_decode.h"
#include "provider/source/snapshot_records.h"

namespace {
ovr::scene::Transform current_world(const std::string& path, const PulledColumn& value) {
    ovr::scene::Transform result;
    if (value.deleted || value.is_array || value.dtype.code != kDLFloat ||
        value.dtype.bits != 64 || value.dtype.lanes != 16 ||
        (value.semantic != OVSTAGE_SEMANTIC_MATRIX && value.semantic != OVSTAGE_SEMANTIC_NONE) ||
        value.bytes.size() != sizeof(result))
        throw std::runtime_error("Unsupported current world: " + path);
    std::memcpy(result.data(), value.bytes.data(), sizeof(result));
    if (!ovr::scene::finiteMatrix(result))
        throw std::runtime_error("Non-finite current world: " + path);
    return result;
}
}

bool prototype_world_value_changes(const ovr::source::SceneReadContext& source,
        const std::map<std::string, std::vector<std::string>>& changes) {
    if (changes.empty()) return true;
    ovr::source::SnapshotRecordReader records(source);
    for (const auto& [path, attributes] : changes) {
        bool accepted = true;
        const bool found = records.visit(path, [&](const ovr::source::SnapshotRecordColumns& columns) {
            for (const auto& attribute : attributes) {
                const auto column = columns.find(attribute.c_str());
                if (!column || column->deleted) { accepted = false; break; }
                if (attribute == "positions" || attribute == "orientations" || attribute == "orientationsf" || attribute == "scales" ||
                    attribute == "omni:xform" || attribute == "omni:fabric:localMatrix" || attribute == "omni:fabric:worldMatrix" ||
                    attribute == "omni:resetXformStack" || attribute == "omni:fabric:resetXformStack" ||
                    is_simulation_only_column(attribute) ||
                    resolved_native_xform_metadata(columns, attribute)) continue;
                accepted = false;
                break;
            }
        });
        if (!found || !accepted) return false;
    }
    return true;
}

template<class Snapshot>
static PreparedDirectTransforms prepare_prototype_worlds_impl(be_ctx* be,
        ovstage_ordinal_t ordinal, Snapshot& scene, PulledScene& delta,
        std::map<std::string, std::vector<std::string>>& changes, bool& inputs_changed,
        const ovr::source::NativeInstances& instances,
        const char* const* products, size_t product_count) {
    inputs_changed = false;
    const ovr::source::SceneReadContext source(be->ext, ordinal, scene);
    ovr::detail::WallProfile profile("prototype-worlds", ordinal);
    auto* dictionary = ovstage_get_path_dictionary(be->ext);
    const auto local_revision = ovr_prototype_local_consumer_revision(be->renderer);
    const auto consumer_revision = ovr_retained_world_consumer_revision(be->renderer);
    if (!dictionary || !local_revision || !consumer_revision ||
        !source.hasCompleteSnapshot() || source.snapshotPrimCount() != be->direct_transforms.size())
        throw PrototypeWorldFallback("Prototype world membership unavailable");
    std::set<std::string> cameras;
    for (size_t i = 0; i < product_count; ++i) {
        DerivedProduct product;
        std::string error;
        if (!derive_render_product(source, products[i], "attached stage", &product, &error))
            throw std::runtime_error(error);
        cameras.insert(product.camera_path);
    }
    auto& binding = be->prototype_worlds;
    const bool rebind = binding.snapshot != &scene || binding.owner != be->ext || binding.dictionary != dictionary ||
        binding.generation != be->direct_transforms.generation() ||
        binding.local_revision != local_revision || binding.consumer_revision != consumer_revision ||
        binding.cameras != cameras;
    if (rebind) {
        PrototypeWorldBindings next;
        next.snapshot = &scene;
        next.owner = be->ext;
        next.dictionary = dictionary;
        next.generation = be->direct_transforms.generation();
        next.local_revision = local_revision;
        next.consumer_revision = consumer_revision;
        next.cameras = cameras;
        const auto visit = [](void* user, const char* path) {
            if (!path || !*path) throw std::runtime_error("Empty transform dependency");
            static_cast<std::set<std::string>*>(user)->insert(path);
        };
        auto required_worlds = cameras;
        std::set<std::string> required_locals;
        if (!ovr_visit_retained_world_consumers(be->renderer, visit, &required_worlds) ||
            !ovr_visit_prototype_local_consumers(be->renderer, visit, &required_locals))
            throw PrototypeWorldFallback("Prototype transform dependencies unavailable");
        for (const auto& path : required_worlds) {
            if (!source.snapshotColumn(path, kWorldMatrixAttribute))
                throw PrototypeWorldFallback("Consumer has no native world: " + path);
        }
        ovr::source::visitSnapshotRecords(source, [&](const std::string& path, const ovr::source::SnapshotRecordColumns& columns) {
            const auto node = be->direct_transforms.id(path);
            if (node == ovr::scene::TransformState::noParent)
                throw PrototypeWorldFallback("Transform membership changed: " + path);
            const auto world = columns.find(kWorldMatrixAttribute);
            if (world) {
                next.world_paths.push_back(path);
                next.world_columns.push_back(source.snapshotColumn(path, kWorldMatrixAttribute));
                ovr::scene::TransformEdit edit;
                edit.id = node;
                edit.authority = ovr::scene::Authority::World;
                next.world_edits.push_back(edit);
            }
            if (required_locals.count(path)) {
                next.local_paths.push_back(path);
                ovr::scene::TransformEdit input;
                input.id = node;
                next.local_inputs.push_back(input);
                next.local_edits.push_back({node, ovr::scene::identity()});
            }
        });
        // Missing intermediate namespace prims retain the existing reader's
        // identity-local default; they do not acquire fictitious graph nodes.
        binding = std::move(next);
    }
    profile.mark("bindings");
    for (size_t i = 0; i < binding.world_edits.size(); ++i)
        binding.world_edits[i].value = current_world(binding.world_paths[i], *binding.world_columns[i]);
    // Population may change local matrices at ordinal zero without a range
    // record. Read only prototype inputs freshly; ordinary consumers need no
    // local data. Absence here is current absence, never a retained default.
    std::set<std::string> attributes{ovr::source::prototypeTransformAttributes.begin(),
                                     ovr::source::prototypeTransformAttributes.end()};
    PulledScene current_inputs;
    if (!binding.local_paths.empty()) {
        auto& cache = be->prototype_input_paths;
        if (!prepare_source_path_query(be->ext, binding.local_paths, cache))
            throw std::runtime_error("Prototype input query failed");
        PullQuery query{cache.owner, cache.query, binding.local_paths.size()};
        if (!pull_scene(cache.owner, ordinal, &current_inputs, nullptr, &attributes,
                        true, &query, nullptr, false))
            throw std::runtime_error("Current prototype inputs unavailable: " + g_be_err);
    }
    profile.mark("local-read");
    const PulledColumns empty;
    for (const auto& path : binding.local_paths) {
        if (!source.snapshotColumn(path, kWorldMatrixAttribute)) continue;
        const auto current = current_inputs.find(path);
        if (current == current_inputs.end() || !current->second.count(kWorldMatrixAttribute) ||
            current->second.at(kWorldMatrixAttribute).deleted)
            throw std::runtime_error("Incomplete current prototype world: " + path);
    }
    // Feed actual input changes through normal scene refresh, including reset
    // values read by prototype composition. This also observes compensated
    // parent/local motion where the prototype's absolute world did not change.
    ovr::source::SnapshotRecordReader records(source);
    for (const auto& path : binding.local_paths) {
        if (!records.visit(path, [&](const ovr::source::SnapshotRecordColumns& retained) {
            const auto prim = current_inputs.find(path);
            const auto& current = prim == current_inputs.end() ? empty : prim->second;
            const auto old_at = [&](const char* name) { return retained.find(name); };
            const auto old_selection = ovr::source::selectTransforms(old_at);
            const auto new_selection = ovr::source::selectTransforms(map_lookup(current));
            const auto old_world = ovr::source::worldAuthority(old_selection.first, old_selection.second, false);
            const auto* new_world = ovr::source::worldAuthority(new_selection.first, new_selection.second, false);
            const auto old_value = old_world ? old_world : old_selection.first;
            const auto* new_value = new_world ? new_world : new_selection.first;
            const bool authority_changed = bool(old_world) != bool(new_world) ||
                bool(old_value) != bool(new_value) ||
                (old_value && new_value && !ovr::source::equalColumnValue(*old_value, *new_value));
            bool old_reset = false, new_reset = false;
            if (!ovr::source::knownReset(old_at, &old_reset) || !known_reset_value(current, &new_reset))
                throw std::runtime_error("Unsupported current prototype reset: " + path);
            // Latest reads can materialize optional default columns absent from
            // initial discovery. Retain them without inventing a renderer change:
            // only selected transform authority and effective reset affect locals.
            const bool refresh_required = authority_changed || old_reset != new_reset;
            for (const auto& name : attributes) {
                const auto old = retained.find(name.c_str());
                const auto value = current.find(name);
                const bool missing = value == current.end() || value->second.deleted;
                if (missing && !old) continue;
                const bool different = missing || !old ||
                    !ovr::source::equalColumnValue(*old, value->second) ||
                    (authority_changed && is_transform_authority_column(name));
                if (different && refresh_required) {
                    inputs_changed = true;
                    auto& names = changes[path];
                    if (std::find(names.begin(), names.end(), name) == names.end()) names.push_back(name);
                    if (missing) {
                        PulledColumn removed;
                        removed.dtype = old->dtype;
                        removed.semantic = old->semantic;
                        removed.is_array = old->is_array;
                        removed.recorded = old->recorded;
                        removed.deleted = true;
                        removed.ordinal = ordinal;
                        delta[path][name] = std::move(removed);
                    } else delta[path][name] = value->second;
                }
            }
        })) throw PrototypeWorldFallback("Prototype input membership changed: " + path);
    }
    binding.parent_paths.clear();
    for (size_t i = 0; i < binding.local_inputs.size(); ++i) {
        auto& input = binding.local_inputs[i];
        input.value = ovr::scene::identity();
        const auto current = current_inputs.find(binding.local_paths[i]);
        decode_direct_transform(binding.local_paths[i],
            current == current_inputs.end() ? empty : current->second, instances, input);
        if (input.authority == ovr::scene::Authority::World && !input.reset)
            binding.parent_paths.push_back(binding.local_paths[i]);
    }
    profile.mark("inputs");
    bool bindings_changed = false;
    if constexpr (std::is_same_v<Snapshot, ovr::source::NumericSnapshotRead>) {
        if (!scene.refreshPrototypeInputs(be->ext, ordinal, binding.local_paths, current_inputs, bindings_changed))
            throw std::runtime_error("Numeric prototype input publication unavailable");
    } else {
        for (const auto& path : binding.local_paths) {
            auto& retained = scene.at(path);
            const auto prim = current_inputs.find(path);
            const auto& current = prim == current_inputs.end() ? empty : prim->second;
            for (const auto& name : attributes) {
                const auto old = retained.find(name);
                const auto value = current.find(name);
                const bool missing = value == current.end() || value->second.deleted;
                if (missing && old == retained.end()) continue;
                bindings_changed |= missing || old == retained.end();
                if (missing) retained.erase(name);
                else retained[name] = value->second;
            }
        }
    }
    if (bindings_changed) {
        be->prototype_worlds.invalidate();
        be->world_snapshot.destinations.invalidate();
        be->transform_updates.reset();
    }
    const ovr::source::SceneReadContext published_source(be->ext, ordinal, scene);
    profile.mark("retain");
    SourceParents parents;
    if (!read_source_parents(be->ext, ordinal, binding.parent_paths, &parents, &be->direct_parent_paths))
        throw std::runtime_error("Prototype current parents unavailable: " + g_be_err);
    profile.mark("parents");
    for (size_t i = 0; i < binding.local_inputs.size(); ++i) {
        const auto& input = binding.local_inputs[i];
        auto& local = binding.local_edits[i].value;
        local = input.authority == ovr::scene::Authority::Identity ? ovr::scene::identity() : input.value;
        if (input.authority == ovr::scene::Authority::World && !input.reset) {
            const auto& parent = parents.at(binding.local_paths[i]);
            if (!parent.empty() && parent != "/") {
                if (parent == binding.local_paths[i]) throw std::runtime_error("Self-parented prototype");
                const auto* parent_column = published_source.snapshotColumn(parent, kWorldMatrixAttribute);
                if (!parent_column)
                    throw PrototypeWorldFallback("Prototype parent has no native world: " + parent);
                const auto parent_world = current_world(parent, *parent_column);
                ovr::scene::Transform inverse;
                try { inverse = ovr::scene::inverse(parent_world); }
                catch (const std::runtime_error& error) {
                    // Finite singular parents can still be interpreted by the
                    // ordinary collector using the SDK's current local value.
                    throw PrototypeWorldFallback(std::string("Prototype parent backsolve unavailable: ") + error.what());
                }
                local = ovr::scene::product(input.value, inverse);
            }
        }
        if (!ovr::scene::finiteMatrix(local))
            throw std::runtime_error("Non-finite prototype local: " + binding.local_paths[i]);
    }
    profile.mark("locals");
    auto result = PreparedDirectTransforms(ovr::scene::TransformTransaction::prepareWorldsAndLocals(
        be->direct_transforms, be->direct_workspace, be->direct_transforms.generation(),
        binding.world_edits, binding.local_edits));
    result.source_membership_validated = true;
    profile.mark("publish");
    if ((rebind && profile.enabled()) || std::getenv("OVR_PROFILE_WORLD_READS")) std::fprintf(stderr,
        "OVRPROTOTYPEWORLDS ordinal=%llu worlds=%zu locals=%zu parents=%zu rebind=%u\n",
        static_cast<unsigned long long>(ordinal), binding.world_edits.size(),
        binding.local_edits.size(), binding.parent_paths.size(), unsigned(rebind));
    return result;
}

PreparedDirectTransforms prepare_prototype_worlds(be_ctx* be,
        ovstage_ordinal_t ordinal, PulledScene& scene, PulledScene& delta,
        std::map<std::string, std::vector<std::string>>& changes, bool& inputs_changed,
        const ovr::source::NativeInstances& instances, const char* const* products, size_t product_count) {
    return prepare_prototype_worlds_impl(be, ordinal, scene, delta, changes, inputs_changed,
                                         instances, products, product_count);
}

PreparedDirectTransforms prepare_prototype_worlds(be_ctx* be,
        ovstage_ordinal_t ordinal, ovr::source::NumericSnapshotRead& scene, PulledScene& delta,
        std::map<std::string, std::vector<std::string>>& changes, bool& inputs_changed,
        const ovr::source::NativeInstances& instances, const char* const* products, size_t product_count) {
    return prepare_prototype_worlds_impl(be, ordinal, scene, delta, changes, inputs_changed,
                                         instances, products, product_count);
}
