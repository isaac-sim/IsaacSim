// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.

// SPDX-License-Identifier: Apache-2.0
#include "fabric_changes.h"
#include "core/wall_profile.h"
#include <cstddef>
#include <vector>
#include <ovstage/native_fabric_access.h>
#include <unordered_map>
#include <omni/fabric/core/interface/IFabric.h>
#include <omni/fabric/core/interface/IPath.h>
#include <omni/fabric/core/interface/IToken.h>
#include <omni/fabric/stage/interface/IChangeTrackingConfig.h>
#include <omni/fabric/stage/interface/IPrimBucketList.h>
#include <omni/fabric/stage/interface/IStageReaderWriter.h>

namespace ovr::source {
using namespace omni::fabric;
struct FabricChanges::Impl {
    ovstage_instance_t* owner{};
    const ovstage_native_fabric_access_v1_t* access{};
    StageReaderWriterId stage = kInvalidStageReaderWriterId;
    FabricId fabric = kInvalidFabricId;
    ListenerId listener = kInvalidListenerId;
    uint64_t topology{}, capturedTopology{};
    ovstage_ordinal_t capturedOrdinal{};
    bool anchored{}, captured{}, configured{};
    bool sourceRegistrationPending{};

    template<class T> static bool compatible(const void* table, uint32_t major, uint32_t minor) {
        constexpr auto expected = T::getInterfaceDesc().version;
        return table && major == expected.major && minor >= expected.minor;
    }
    // getAsString returns omni::string, whose destructor needs the producer's
    // Carbonite allocator for non-inline strings. This standalone consumer must
    // not acquire a second framework just to free a borrowed API result.
    // Prim buckets contain absolute prim paths: assemble their borrowed name
    // tokens using caller-owned STL storage. Unsupported paths re-anchor through
    // the ordinary public reader instead of guessing a path identity.
    using PathTextCache = std::unordered_map<Path, std::string>;
    const std::string* primPathText(const IPath* paths, const IToken* tokens,
                                    Path path, PathTextCache& cache) {
        if (const auto found = cache.find(path); found != cache.end())
            return &found->second;
        const Path original = path;
        std::vector<std::string> names;
        for (size_t depth = 0; depth < 4096; ++depth) {
            bool root = false;
            if (!paths->isAbsoluteRootPaths({&path, 1}, {&root, 1})) return nullptr;
            if (root) {
                std::string text;
                for (auto name = names.rbegin(); name != names.rend(); ++name) {
                    text += '/'; text += *name;
                }
                if (text.empty()) text = "/";
                return &cache.emplace(original, std::move(text)).first->second;
            }
            Token name;
            if (!paths->getNameTokens({&path, 1}, {&name, 1})) return nullptr;
            const char* value = tokens->getText(name);
            if (!value || !*value || std::string(value).find_first_of("/.{}[]") != std::string::npos)
                return nullptr;
            names.emplace_back(value);
            Path parent;
            if (!paths->getParentPaths(fabric, {&path, 1}, {&parent, 1}) ||
                parent.isNull() || parent == path) return nullptr;
            path = parent;
        }
        return nullptr;
    }
    bool view(const ovstage_native_fabric_view_v1_t& v, ChangedCells* cells, bool* full) {
        if (v.struct_size < sizeof(v) || v.version != OVSTAGE_NATIVE_FABRIC_ACCESS_VERSION) return false;
#define CHECK(Type, field) \
        if (!compatible<Type>(v.field, v.field##_major, v.field##_minor)) return false
        CHECK(IStageReaderWriter, stage_reader_writer);
        CHECK(IChangeTrackerConfig, change_tracker_config);
        CHECK(IPrimBucketList, prim_bucket_list);
        CHECK(IFabric, fabric);
        CHECK(IPath, path);
        CHECK(IToken, token);
#undef CHECK
        const auto* srw = static_cast<const IStageReaderWriter*>(v.stage_reader_writer);
        const auto* config = static_cast<const IChangeTrackerConfig*>(v.change_tracker_config);
        const auto* buckets = static_cast<const IPrimBucketList*>(v.prim_bucket_list);
        const auto* fabricApi = static_cast<const IFabric*>(v.fabric);
        const auto* paths = static_cast<const IPath*>(v.path);
        const auto* tokens = static_cast<const IToken*>(v.token);
        if (listener == kInvalidListenerId) {
            if (!cells) return false;
            const FabricId nextFabric{v.fabric_id};
            const char* wildcard = "*";
            Token all;
            if (!tokens->registerStringTokens(nextFabric, {&wildcard, 1}, {&all, 1})) return false;
            stage = StageReaderWriterId{v.stage_reader_writer_id};
            fabric = nextFabric;
            listener = config->createListener();
            if (listener == kInvalidListenerId) return false;
            config->attributeEnable(stage, all, listener);
            config->enablePrimCreateTracking(stage, listener);
            config->enablePrimBucketMoveTracking(stage, listener);
            config->enableAttributeRemovalTracking(stage, listener);
            config->setCompactChangeListsEnabled(stage, listener, true);
            configured = true;
            anchored = false;
            sourceRegistrationPending = access->struct_size >=
                offsetof(ovstage_native_fabric_access_v1_t, register_source_change_listener) +
                    sizeof(access->register_source_change_listener) &&
                access->register_source_change_listener;
        }
        if (!configured) return false;
        if (stage.id != v.stage_reader_writer_id || fabric.id != v.fabric_id) return false;
        const auto now = fabricApi->getCounter(fabric, Counter::eBucketTopology);
        capturedTopology = now;
        *full = !anchored || now != topology;
        if (*full) return true;
        const auto changes = srw->getChanges(stage, listener);
        struct Release { const IPrimBucketList* api; PrimBucketListId id;
            ~Release() { api->release(id); } } release{buckets, changes};
        // Fabric paths are weak handles. Reuse decoded text only inside this
        // protected view; a later snapshot may recycle a path identity.
        PathTextCache pathText;
        for (size_t bucket = 0; bucket < buckets->getBucketCount(changes); ++bucket) {
            if (buckets->getAddedPrims(changes, bucket).addedIndices.elementCount) {
                *full = true; cells->clear(); return true;
            }
            const auto row = buckets->getChanges(changes, bucket);
            if (row.changedAttributes.elementCount != row.changedIndices.elementCount) return false;
            for (size_t column = 0; column < row.changedIndices.elementCount; ++column) {
                const auto& indices = row.changedIndices.ptr[column];
                const size_t count = indices.allIndicesChanged ? row.pathArray.elementCount : indices.changedIndices.elementCount;
                if (!count) continue;
                const char* name = tokens->getText(row.changedAttributes.ptr[column].name);
                if (!name || !*name) return false;
                for (size_t i = 0; i < count; ++i) {
                    const auto index = indices.allIndicesChanged ? i : indices.changedIndices.ptr[i];
                    if (index >= row.pathArray.elementCount) return false;
                    const auto* path = primPathText(paths, tokens, row.pathArray.ptr[index], pathText);
                    if (!path) return false;
                    (*cells)[*path].insert(name);
                }
            }
        }
        return true;
    }
    bool visit(ovstage_ordinal_t ordinal, ChangedCells* cells, bool* full) {
        ovr::detail::WallProfile wall("fabric-capture-visit", ordinal);
        if (!access) return false;
        struct Request { Impl* self; ChangedCells* cells; bool* full; } request{this, cells, full};
        const auto callback = [](void* user, const ovstage_native_fabric_view_v1_t* v) noexcept {
            auto& r = *static_cast<Request*>(user);
            try {
                ovr::detail::WallProfile callbackWall("fabric-capture-callback", 0);
                if (!v || !r.self->view(*v, r.cells, r.full)) return OVSTAGE_ERROR_NOT_SUPPORTED;
                // view has copied every needed identity and released borrowed
                // bucket lists. Consume only this protected window. New writes
                // remain in the listener for the next capture.
                const auto* srw = static_cast<const IStageReaderWriter*>(v->stage_reader_writer);
                srw->popChanges(r.self->stage, r.self->listener);
                return OVSTAGE_OK;
            }
            catch (...) { return OVSTAGE_ERROR_INTERNAL; }
        };
        return access->visit_latest(owner, ordinal, callback, &request) == OVSTAGE_OK;
    }
};

FabricChanges::FabricChanges(ovstage_instance_t* owner) : impl_(std::make_unique<Impl>()) {
    impl_->owner = owner;
    const void* extension{};
    if (owner && ovstage_query_extension(owner, OVSTAGE_NATIVE_FABRIC_ACCESS_NAME, &extension) == OVSTAGE_OK && extension) {
        const auto* access = static_cast<const ovstage_native_fabric_access_v1_t*>(extension);
        if (access->struct_size >= offsetof(ovstage_native_fabric_access_v1_t, register_source_change_listener) &&
            access->version == OVSTAGE_NATIVE_FABRIC_ACCESS_VERSION &&
            access->visit_latest && access->detach_listener) impl_->access = access;
    }
}
FabricChanges::~FabricChanges() { (void)close(); }
bool FabricChanges::available() const { return impl_->access != nullptr; }
bool FabricChanges::capture(ovstage_ordinal_t ordinal, ChangedCells& cells, bool& full) {
    cells.clear(); full = true; impl_->captured = false;
    if (!impl_->visit(ordinal, &cells, &full)) {
        cells.clear(); impl_->anchored = false; return false;
    }
    if (impl_->sourceRegistrationPending) {
        // The first native visit starts with a full anchor. Registration is a
        // separate sealed operation: if a writer advanced the stage between
        // these calls, it fails and the ordinary public reader reconciles.
        if (impl_->access->register_source_change_listener(
                impl_->owner, ordinal, impl_->stage.id, impl_->listener.id) != OVSTAGE_OK) {
            cells.clear(); impl_->anchored = false; return false;
        }
        impl_->sourceRegistrationPending = false;
        full = true;
    }
    // Until publication succeeds, consumed changes are not represented by an
    // admitted scene. A retry must take a full snapshot, even at the same ordinal.
    impl_->anchored = false;
    impl_->capturedOrdinal = ordinal;
    impl_->captured = true;
    return true;
}
bool FabricChanges::acknowledge(ovstage_ordinal_t ordinal) {
    const bool valid = impl_->captured && ordinal == impl_->capturedOrdinal;
    impl_->captured = false;
    impl_->anchored = valid;
    if (valid) impl_->topology = impl_->capturedTopology;
    return valid;
}
bool FabricChanges::close() {
    if (impl_->listener == kInvalidListenerId) return true;
    if (!impl_->access || impl_->access->detach_listener(impl_->owner, impl_->stage.id, impl_->listener.id) != OVSTAGE_OK)
        return false;
    impl_->listener = kInvalidListenerId;
    impl_->configured = false;
    impl_->sourceRegistrationPending = false;
    impl_->anchored = impl_->captured = false;
    return true;
}
}
